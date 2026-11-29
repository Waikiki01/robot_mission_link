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

#ifndef MISSION_LINK_SERVER__MISSION_SERVER_HPP_
#define MISSION_LINK_SERVER__MISSION_SERVER_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "mission_link/v1/mission_link.pb.h"
#include "mission_link_core/protocol/frame.hpp"
#include "mission_link_core/transport/socket_utils.hpp"
#include "mission_link_core/util/logging.hpp"
#include "mission_link_core/util/status.hpp"
#include "mission_link_core/util/time.hpp"

namespace mission_link::server
{

struct ServerConfig
{
  std::string bind_address{"0.0.0.0"};
  uint16_t port{9750};  // 0 = ephemeral (tests)
  std::string server_id{"mission-planner"};
  std::size_t max_clients{64};
  /// A robot that sends nothing (not even heartbeats) for this long is dropped.
  std::chrono::milliseconds client_timeout{5000};
  /// A connection must complete HELLO within this time.
  std::chrono::milliseconds handshake_timeout{3000};
  uint32_t max_payload_size{protocol::kDefaultMaxPayloadSize};
  /// Per-connection outbound buffer cap; a peer that stops reading is dropped.
  std::size_t max_outbound_bytes{4u * 1024u * 1024u};
  /// Reliable sequence numbers remembered per session for de-duplication.
  std::size_t dedup_window{65536};
  /// Sessions remembered after disconnect (for resume + de-duplication).
  std::size_t max_sessions{1024};
  /// Disconnected sessions are forgotten after this long. A robot that comes
  /// back later starts a new de-duplication window.
  std::chrono::seconds session_ttl{600};

  Status validate() const;
};

struct SessionInfo
{
  std::string robot_id;
  uint64_t session_id{0};
  std::string peer;
  std::string client_version;
  std::vector<v1::ChannelInfo> channels;

  /// Channel metadata for an id, or nullptr if the robot never declared it.
  const v1::ChannelInfo * channel(uint32_t id) const noexcept;
};

struct DataEvent
{
  const SessionInfo & session;
  const v1::ChannelInfo * channel;  // may be nullptr for undeclared ids
  uint64_t sequence;
  bool reliable;
  std::size_t wire_bytes;
  int64_t receive_time_ns;
  const v1::SensorData & data;
};

/// Application hook. All callbacks run on the server thread; keep them fast.
class ServerObserver
{
public:
  virtual ~ServerObserver() = default;
  virtual void on_session_opened(const SessionInfo & /*session*/, bool /*resumed*/) {}
  virtual void on_session_closed(const SessionInfo & /*session*/, const std::string & /*why*/) {}
  virtual void on_data(const DataEvent & /*event*/) {}
  virtual void on_duplicate(
    const SessionInfo & /*session*/, uint32_t /*channel_id*/, uint64_t /*sequence*/) {}
  /// Called at least every ~100 ms; useful for periodic reporting.
  virtual void on_tick(SteadyClock::time_point /*now*/) {}
};

struct ServerStats
{
  uint64_t connections_accepted{0};
  uint64_t connections_rejected{0};
  uint64_t active_connections{0};
  uint64_t frames_received{0};
  uint64_t bytes_received{0};
  uint64_t data_messages{0};
  uint64_t duplicates{0};
  uint64_t acks_sent{0};
  uint64_t malformed_payloads{0};
  uint64_t framing_errors{0};
  uint64_t protocol_errors{0};
};

/// Mission Planner side of the Mission Link protocol.
///
/// Single-threaded, non-blocking event loop (poll) serving many robots:
/// handshake + session management, frame validation, ACKs for reliable
/// frames with per-session de-duplication, heartbeat echo for RTT, idle
/// timeouts, and outbound back-pressure limits. Application logic plugs in
/// through ServerObserver.
class MissionServer
{
public:
  explicit MissionServer(ServerConfig config, Logger logger = {});
  ~MissionServer();

  MissionServer(const MissionServer &) = delete;
  MissionServer & operator=(const MissionServer &) = delete;

  /// Not owned; must outlive run(). Set before run().
  void set_observer(ServerObserver * observer) {observer_ = observer;}

  /// Binds and listens. Returns an error (e.g. port in use) without throwing.
  Status start();
  /// Actual listening port (useful with port 0).
  uint16_t port() const noexcept {return bound_port_;}

  /// Serves until stop() is called. Must be called after a successful start().
  void run();
  /// Thread-safe and async-signal-safe.
  void stop() noexcept;

  ServerStats stats() const;

private:
  struct Session;
  struct Connection;

  void accept_connections();
  void handle_readable(Connection & conn);
  void handle_frame(Connection & conn, const protocol::Frame & frame);
  void handle_hello(Connection & conn, const protocol::Frame & frame);
  void handle_data(Connection & conn, const protocol::Frame & frame);
  void handle_heartbeat(Connection & conn, const protocol::Frame & frame);
  void handle_fragment(Connection & conn, const protocol::Frame & frame);
  void flush_acks(Connection & conn);
  void flush_writes(Connection & conn);
  void queue_frame(
    Connection & conn, protocol::MessageType type,
    const google::protobuf::MessageLite & msg);
  void close_connection(Connection & conn, const std::string & reason, bool graceful);
  void check_timeouts(SteadyClock::time_point now);
  void reap_closed_connections();
  void evict_old_sessions();
  void log(LogLevel level, const std::string & message) const;

  ServerConfig config_;
  Logger logger_;
  ServerObserver * observer_{nullptr};

  transport::UniqueFd listen_fd_;
  transport::WakePipe wake_;
  uint16_t bound_port_{0};
  std::atomic<bool> stop_requested_{false};
  // accept() failed for lack of file descriptors: stop polling the listen
  // socket until then, instead of spinning on a permanently-readable fd.
  SteadyClock::time_point accept_paused_until_{};
  SteadyClock::time_point next_session_sweep_{};

  std::vector<std::unique_ptr<Connection>> connections_;
  std::unordered_map<uint64_t, std::unique_ptr<Session>> sessions_;
  std::vector<uint8_t> read_buffer_;

  std::atomic<uint64_t> connections_accepted_{0};
  std::atomic<uint64_t> connections_rejected_{0};
  std::atomic<uint64_t> active_connections_{0};
  std::atomic<uint64_t> frames_received_{0};
  std::atomic<uint64_t> bytes_received_{0};
  std::atomic<uint64_t> data_messages_{0};
  std::atomic<uint64_t> duplicates_{0};
  std::atomic<uint64_t> acks_sent_{0};
  std::atomic<uint64_t> malformed_payloads_{0};
  std::atomic<uint64_t> framing_errors_{0};
  std::atomic<uint64_t> protocol_errors_{0};
};

}  // namespace mission_link::server

#endif  // MISSION_LINK_SERVER__MISSION_SERVER_HPP_
