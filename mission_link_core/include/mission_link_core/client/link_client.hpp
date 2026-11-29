// Copyright 2026 Danial Zaidi
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef MISSION_LINK_CORE__CLIENT__LINK_CLIENT_HPP_
#define MISSION_LINK_CORE__CLIENT__LINK_CLIENT_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "mission_link/v1/mission_link.pb.h"
#include "mission_link_core/client/backoff.hpp"
#include "mission_link_core/protocol/frame.hpp"
#include "mission_link_core/transport/transport.hpp"
#include "mission_link_core/util/logging.hpp"
#include "mission_link_core/util/status.hpp"
#include "mission_link_core/util/time.hpp"

namespace mission_link::client
{

/// Delivery semantics of a channel.
enum class Reliability
{
  /// Latest-data-wins. Never retransmitted; under back-pressure the oldest
  /// queued sample is dropped. Right for high-rate streams (LiDAR, camera,
  /// IMU) where a fresh sample supersedes a stale one.
  kBestEffort,
  /// At-least-once delivery with server-side de-duplication (= effectively
  /// exactly-once while the client process lives). Frames are kept until the
  /// server ACKs them and are retransmitted on timeout or after reconnect.
  /// Right for low-rate, high-value data (GNSS fixes, mission events).
  kReliable,
};

const char * to_string(Reliability r) noexcept;

using ChannelId = uint16_t;

struct ChannelOptions
{
  std::string name;      // logical name, e.g. "imu"
  std::string topic;     // informational (sent in HELLO)
  std::string ros_type;  // informational (sent in HELLO)
  Reliability reliability{Reliability::kBestEffort};
  /// Higher value = scheduled first. Equal priorities are served round-robin.
  int priority{0};
  /// Bounded send queue. When full, the oldest entry is dropped.
  std::size_t queue_depth{10};
  /// Entries older than this are discarded instead of sent (0 = never).
  std::chrono::milliseconds max_age{0};
};

enum class LinkState { kDisconnected, kConnecting, kHandshaking, kConnected, kStopped };

const char * to_string(LinkState s) noexcept;

struct LinkClientConfig
{
  std::string robot_id;
  std::chrono::milliseconds connect_timeout{2000};
  std::chrono::milliseconds handshake_timeout{3000};
  std::chrono::milliseconds heartbeat_interval{1000};
  /// The link is declared dead if nothing is received for this long.
  std::chrono::milliseconds liveness_timeout{3500};
  /// Reliable frames not ACKed within this time are retransmitted.
  std::chrono::milliseconds ack_timeout{2000};
  /// On stop(), keep sending queued data for up to this long.
  std::chrono::milliseconds shutdown_flush_timeout{1000};
  /// Maximum reliable frames in flight (sent but un-ACKed): flow control.
  std::size_t max_unacked{1024};
  uint32_t max_payload_size{protocol::kDefaultMaxPayloadSize};
  /// Do not hand a new frame to the transport while more than this many
  /// bytes are still unsent below us (0 = no limit). Bounds head-of-line
  /// blocking: a high-priority frame never waits behind a deep kernel FIFO
  /// of large low-priority frames on a slow link.
  std::size_t max_unsent_bytes{16 * 1024};
  /// DATA payloads larger than this are sent as FRAGMENT frames (if the
  /// server supports them), so higher-priority frames can be interleaved
  /// between fragments instead of waiting for the whole frame (0 = never).
  std::size_t fragment_size{16 * 1024};
  BackoffPolicy backoff;

  Status validate() const;
};

enum class PublishResult
{
  kQueued,
  kQueuedDroppedOldest,  // queued, but the oldest queued entry was evicted
  kRejectedTooLarge,
  kRejectedNotRunning,
  kRejectedInvalidChannel,
  kRejectedSerialization,
};

const char * to_string(PublishResult r) noexcept;

struct PublishOutcome
{
  PublishResult result{PublishResult::kRejectedNotRunning};
  uint64_t sequence{0};
  std::size_t frame_bytes{0};

  bool accepted() const noexcept
  {
    return result == PublishResult::kQueued || result == PublishResult::kQueuedDroppedOldest;
  }
};

struct ChannelStats
{
  std::string name;
  uint64_t published{0};
  uint64_t sent{0};
  uint64_t bytes_sent{0};
  uint64_t acked{0};
  uint64_t retransmitted{0};
  uint64_t dropped_overflow{0};
  uint64_t dropped_stale{0};
  uint64_t rejected{0};
  std::size_t queued{0};
};

struct LinkStats
{
  LinkState state{LinkState::kDisconnected};
  std::string endpoint;
  uint64_t session_id{0};
  uint64_t connect_attempts{0};
  uint64_t connections{0};
  uint64_t frames_sent{0};
  uint64_t bytes_sent{0};
  uint64_t frames_received{0};
  uint64_t decode_errors{0};
  std::size_t unacked{0};
  double rtt_ms{-1.0};           // last heartbeat round-trip, -1 if unknown
  double rtt_smoothed_ms{-1.0};  // EWMA (alpha = 1/8, as in TCP SRTT)
  std::string last_error;
};

/// Robot-side endpoint of the Mission Link protocol.
///
/// Threading model: publish() is thread-safe and non-blocking — it serialises
/// the message on the caller's thread, appends it to the channel's bounded
/// queue and wakes the I/O thread. A single internal I/O thread owns the
/// transport and runs an event loop that multiplexes connection management,
/// handshake, prioritised transmission, ACK processing, retransmission and
/// heartbeats. ROS executor threads therefore never block on the network.
class LinkClient
{
public:
  using StateCallback = std::function<void (LinkState)>;

  LinkClient(LinkClientConfig config, transport::TransportPtr transport, Logger logger = {});
  ~LinkClient();

  LinkClient(const LinkClient &) = delete;
  LinkClient & operator=(const LinkClient &) = delete;

  /// Registers a channel. Must be called before start(). Throws
  /// std::logic_error after start() and std::invalid_argument on bad options.
  ChannelId add_channel(const ChannelOptions & options);

  /// Optional state-change observer (called on the I/O thread). Set before start().
  void set_state_callback(StateCallback callback);

  void start();
  /// Flushes (bounded by shutdown_flush_timeout), says GOODBYE and joins.
  void stop();

  /// Thread-safe. Sets data.channel_id and enqueues the message.
  PublishOutcome publish(ChannelId channel, v1::SensorData & data);

  LinkState state() const noexcept {return state_.load();}
  LinkStats link_stats() const;
  std::vector<ChannelStats> channel_stats() const;
  uint64_t session_id() const noexcept {return session_id_;}

private:
  struct OutFrame
  {
    std::vector<uint8_t> bytes;
    uint64_t sequence{0};
    ChannelId channel{0};
    bool reliable{false};
    bool is_data{false};
    bool fragment{false};       // a FRAGMENT unit of a larger DATA frame
    bool last_fragment{false};  // completes the logical frame
    SteadyClock::time_point enqueued{};
  };
  using OutFramePtr = std::shared_ptr<const OutFrame>;

  struct Channel
  {
    ChannelOptions options;
    std::deque<OutFramePtr> queue;  // guarded by queue_mutex_
    std::atomic<uint64_t> published{0};
    std::atomic<uint64_t> sent{0};
    std::atomic<uint64_t> bytes_sent{0};
    std::atomic<uint64_t> acked{0};
    std::atomic<uint64_t> retransmitted{0};
    std::atomic<uint64_t> dropped_overflow{0};
    std::atomic<uint64_t> dropped_stale{0};
    std::atomic<uint64_t> rejected{0};
  };

  struct PriorityGroup
  {
    int priority{0};
    std::vector<ChannelId> channels;
    std::size_t cursor{0};  // round-robin position
  };

  /// A large frame whose fragments are being sent (may be preempted by
  /// higher-priority frames between fragments).
  struct Partial
  {
    OutFramePtr frame;
    int priority{0};
    uint32_t offset{0};  // next payload byte to send
  };

  struct Unacked
  {
    OutFramePtr frame;
    SteadyClock::time_point last_sent{};
    uint32_t attempts{0};
    bool queued_for_retransmit{false};
  };

  // --- I/O thread -------------------------------------------------------
  void run();
  void set_state(LinkState s);
  bool try_connect();
  void disconnect(const std::string & reason);
  void on_connected();
  void service_connection(bool stopping);
  bool handle_readable();
  void update_decode_error_count();
  void handle_frame(const protocol::Frame & frame);
  bool flush_writes();
  OutFramePtr next_frame();
  OutFramePtr pop_queued_above(SteadyClock::time_point now, int min_priority, int & priority);
  OutFramePtr start_frame(OutFramePtr frame, int priority);
  OutFramePtr next_fragment(std::size_t partial_index);
  bool is_partially_sent(uint64_t sequence) const;
  void on_frame_write_started(const OutFramePtr & frame);
  void check_timers(SteadyClock::time_point now);
  void enqueue_control(protocol::MessageType type, const google::protobuf::MessageLite & msg);
  bool has_pending_data() const;
  void record_error(const std::string & message);
  void log(LogLevel level, const std::string & message) const;

  LinkClientConfig config_;
  transport::TransportPtr transport_;
  Logger logger_;
  const uint64_t session_id_;

  std::vector<std::unique_ptr<Channel>> channels_;
  std::vector<PriorityGroup> priority_groups_;
  mutable std::mutex queue_mutex_;

  std::atomic<LinkState> state_{LinkState::kDisconnected};
  std::atomic<bool> running_{false};
  std::atomic<bool> stop_requested_{false};
  std::atomic<uint64_t> next_sequence_{1};
  StateCallback state_callback_;
  std::thread io_thread_;

  // Owned exclusively by the I/O thread.
  ExponentialBackoff backoff_;
  protocol::FrameDecoder decoder_;
  std::deque<OutFramePtr> control_queue_;
  std::deque<uint64_t> retransmit_queue_;
  std::map<uint64_t, Unacked> unacked_;
  OutFramePtr current_write_;
  std::size_t current_offset_{0};
  bool closing_{false};  // GOODBYE queued: send control frames only
  bool backlogged_{false};  // transport backlog above max_unsent_bytes
  bool server_supports_fragments_{false};
  std::size_t effective_max_unacked_{0};  // min(config, server dedup window)
  std::vector<Partial> partials_;
  SteadyClock::time_point next_connect_attempt_{};
  SteadyClock::time_point handshake_deadline_{};
  SteadyClock::time_point last_rx_{};
  // Last time the transport accepted bytes. With the unsent-bytes cap this
  // only happens while the peer keeps ACKing, so it also proves liveness when
  // a large frame delays the server's heartbeat echo on a slow uplink.
  SteadyClock::time_point last_tx_progress_{};
  SteadyClock::time_point next_heartbeat_{};
  SteadyClock::time_point next_retransmit_scan_{};
  std::vector<uint8_t> read_buffer_;

  // Statistics (written by I/O thread, read by any thread).
  std::atomic<uint64_t> connect_attempts_{0};
  std::atomic<uint64_t> connections_{0};
  std::atomic<uint64_t> frames_sent_{0};
  std::atomic<uint64_t> bytes_sent_{0};
  std::atomic<uint64_t> frames_received_{0};
  std::atomic<uint64_t> decode_errors_{0};   // malformed protobuf payloads
  std::atomic<uint64_t> framing_errors_{0};  // CRC / header errors
  std::atomic<std::size_t> unacked_count_{0};
  std::atomic<double> rtt_ms_{-1.0};
  std::atomic<double> rtt_smoothed_ms_{-1.0};
  mutable std::mutex error_mutex_;
  std::string last_error_;
};

}  // namespace mission_link::client

#endif  // MISSION_LINK_CORE__CLIENT__LINK_CLIENT_HPP_
