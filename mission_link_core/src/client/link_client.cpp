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

#include "mission_link_core/client/link_client.hpp"

#include <algorithm>
#include <limits>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "mission_link_core/protocol/codec.hpp"
#include "mission_link_core/transport/socket_utils.hpp"
#include "mission_link_core/version.hpp"

namespace mission_link::client
{
namespace
{

using std::chrono::milliseconds;
using protocol::MessageType;

constexpr std::size_t kReadChunk = 64 * 1024;
constexpr int kMaxReadsPerWakeup = 32;
constexpr int kMaxFramesPerFlush = 512;
constexpr milliseconds kMaxIdleWait{200};
constexpr milliseconds kGoodbyeFlushTimeout{250};

uint64_t make_session_id()
{
  std::random_device rd;
  uint64_t id = 0;
  do {
    id = (static_cast<uint64_t>(rd()) << 32) ^ static_cast<uint64_t>(rd()) ^
      static_cast<uint64_t>(wall_time_ns());
  } while (id == 0);
  return id;
}

bool is_power_of_two(uint64_t v) {return v != 0 && (v & (v - 1)) == 0;}

double to_ms(SteadyClock::duration d)
{
  return std::chrono::duration<double, std::milli>(d).count();
}

}  // namespace

const char * to_string(Reliability r) noexcept
{
  return r == Reliability::kReliable ? "reliable" : "best_effort";
}

const char * to_string(LinkState s) noexcept
{
  switch (s) {
    case LinkState::kDisconnected: return "DISCONNECTED";
    case LinkState::kConnecting: return "CONNECTING";
    case LinkState::kHandshaking: return "HANDSHAKING";
    case LinkState::kConnected: return "CONNECTED";
    case LinkState::kStopped: return "STOPPED";
  }
  return "UNKNOWN";
}

const char * to_string(PublishResult r) noexcept
{
  switch (r) {
    case PublishResult::kQueued: return "queued";
    case PublishResult::kQueuedDroppedOldest: return "queued (dropped oldest)";
    case PublishResult::kRejectedTooLarge: return "rejected: message too large";
    case PublishResult::kRejectedNotRunning: return "rejected: link not running";
    case PublishResult::kRejectedInvalidChannel: return "rejected: invalid channel";
    case PublishResult::kRejectedSerialization: return "rejected: serialization failed";
  }
  return "unknown";
}

Status LinkClientConfig::validate() const
{
  if (robot_id.empty() || robot_id.size() > 128) {
    return Status::error("robot_id must be 1..128 characters");
  }
  if (connect_timeout.count() <= 0 || handshake_timeout.count() <= 0) {
    return Status::error("connect/handshake timeouts must be > 0");
  }
  if (heartbeat_interval.count() <= 0) {
    return Status::error("heartbeat_interval must be > 0");
  }
  if (liveness_timeout <= heartbeat_interval) {
    return Status::error("liveness_timeout must be greater than heartbeat_interval");
  }
  if (ack_timeout.count() <= 0) {
    return Status::error("ack_timeout must be > 0");
  }
  if (shutdown_flush_timeout.count() < 0) {
    return Status::error("shutdown_flush_timeout must be >= 0");
  }
  if (max_unacked == 0) {
    return Status::error("max_unacked must be > 0");
  }
  if (max_payload_size < 1024 || max_payload_size > 256u * 1024u * 1024u) {
    return Status::error("max_payload_size must be within [1 KiB, 256 MiB]");
  }
  if (backoff.initial.count() <= 0 || backoff.max < backoff.initial ||
    backoff.multiplier < 1.0 || backoff.jitter < 0.0 || backoff.jitter >= 1.0)
  {
    return Status::error("invalid back-off policy");
  }
  return Status::ok();
}

LinkClient::LinkClient(
  LinkClientConfig config, transport::TransportPtr transport, Logger logger)
: config_(std::move(config)),
  transport_(std::move(transport)),
  logger_(std::move(logger)),
  session_id_(make_session_id()),
  backoff_(config_.backoff),
  decoder_(config_.max_payload_size)
{
  if (!transport_) {
    throw std::invalid_argument("LinkClient requires a transport");
  }
  if (auto st = config_.validate(); !st) {
    throw std::invalid_argument("invalid LinkClientConfig: " + st.message());
  }
}

LinkClient::~LinkClient() {stop();}

ChannelId LinkClient::add_channel(const ChannelOptions & options)
{
  if (running_.load() || io_thread_.joinable()) {
    throw std::logic_error("LinkClient::add_channel() must be called before start()");
  }
  if (options.name.empty()) {
    throw std::invalid_argument("channel name must not be empty");
  }
  if (options.queue_depth == 0) {
    throw std::invalid_argument("channel '" + options.name + "': queue_depth must be >= 1");
  }
  if (options.max_age.count() < 0) {
    throw std::invalid_argument("channel '" + options.name + "': max_age must be >= 0");
  }
  if (channels_.size() >= 0xFFFF) {
    throw std::length_error("too many channels");
  }
  for (const auto & ch : channels_) {
    if (ch->options.name == options.name) {
      throw std::invalid_argument("duplicate channel name '" + options.name + "'");
    }
  }
  auto ch = std::make_unique<Channel>();
  ch->options = options;
  channels_.push_back(std::move(ch));
  return static_cast<ChannelId>(channels_.size() - 1);
}

void LinkClient::set_state_callback(StateCallback callback)
{
  state_callback_ = std::move(callback);
}

void LinkClient::start()
{
  if (running_.load() || io_thread_.joinable()) {
    return;
  }
  // Group channels by priority (descending) for the scheduler.
  priority_groups_.clear();
  for (ChannelId id = 0; id < channels_.size(); ++id) {
    const int prio = channels_[id]->options.priority;
    auto it = std::find_if(
      priority_groups_.begin(), priority_groups_.end(),
      [prio](const PriorityGroup & g) {return g.priority == prio;});
    if (it == priority_groups_.end()) {
      priority_groups_.push_back(PriorityGroup{prio, {}, 0});
      it = std::prev(priority_groups_.end());
    }
    it->channels.push_back(id);
  }
  std::sort(
    priority_groups_.begin(), priority_groups_.end(),
    [](const PriorityGroup & a, const PriorityGroup & b) {return a.priority > b.priority;});

  stop_requested_ = false;
  running_ = true;
  io_thread_ = std::thread(&LinkClient::run, this);
}

void LinkClient::stop()
{
  if (!io_thread_.joinable()) {
    return;
  }
  running_ = false;
  stop_requested_ = true;
  transport_->interrupt();
  io_thread_.join();
}

PublishOutcome LinkClient::publish(ChannelId channel, v1::SensorData & data)
{
  PublishOutcome outcome;
  if (!running_.load(std::memory_order_acquire)) {
    outcome.result = PublishResult::kRejectedNotRunning;
    return outcome;
  }
  if (channel >= channels_.size()) {
    outcome.result = PublishResult::kRejectedInvalidChannel;
    return outcome;
  }
  Channel & ch = *channels_[channel];
  data.set_channel_id(channel);

  const bool reliable = ch.options.reliability == Reliability::kReliable;
  const uint64_t seq = next_sequence_.fetch_add(1, std::memory_order_relaxed);
  auto bytes = protocol::encode_message(
    MessageType::kData, reliable ? protocol::flags::kAckRequired : 0, seq, data,
    config_.max_payload_size);
  if (!bytes) {
    ch.rejected.fetch_add(1, std::memory_order_relaxed);
    outcome.result = data.ByteSizeLong() > config_.max_payload_size ?
      PublishResult::kRejectedTooLarge : PublishResult::kRejectedSerialization;
    return outcome;
  }

  auto frame = std::make_shared<OutFrame>();
  frame->bytes = std::move(*bytes);
  frame->sequence = seq;
  frame->channel = channel;
  frame->reliable = reliable;
  frame->is_data = true;
  frame->enqueued = SteadyClock::now();
  outcome.frame_bytes = frame->bytes.size();
  outcome.sequence = seq;

  bool dropped = false;
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (ch.queue.size() >= ch.options.queue_depth) {
      ch.queue.pop_front();
      dropped = true;
    }
    ch.queue.push_back(std::move(frame));
  }
  if (dropped) {
    ch.dropped_overflow.fetch_add(1, std::memory_order_relaxed);
  }
  ch.published.fetch_add(1, std::memory_order_relaxed);
  transport_->interrupt();

  outcome.result = dropped ? PublishResult::kQueuedDroppedOldest : PublishResult::kQueued;
  return outcome;
}

LinkStats LinkClient::link_stats() const
{
  LinkStats s;
  s.state = state_.load();
  s.endpoint = transport_->endpoint();
  s.session_id = session_id_;
  s.connect_attempts = connect_attempts_.load();
  s.connections = connections_.load();
  s.frames_sent = frames_sent_.load();
  s.bytes_sent = bytes_sent_.load();
  s.frames_received = frames_received_.load();
  s.decode_errors = decode_errors_.load() + framing_errors_.load();
  s.unacked = unacked_count_.load();
  s.rtt_ms = rtt_ms_.load();
  s.rtt_smoothed_ms = rtt_smoothed_ms_.load();
  {
    std::lock_guard<std::mutex> lock(error_mutex_);
    s.last_error = last_error_;
  }
  return s;
}

std::vector<ChannelStats> LinkClient::channel_stats() const
{
  std::vector<ChannelStats> out;
  out.reserve(channels_.size());
  std::lock_guard<std::mutex> lock(queue_mutex_);
  for (const auto & ch : channels_) {
    ChannelStats s;
    s.name = ch->options.name;
    s.published = ch->published.load();
    s.sent = ch->sent.load();
    s.bytes_sent = ch->bytes_sent.load();
    s.acked = ch->acked.load();
    s.retransmitted = ch->retransmitted.load();
    s.dropped_overflow = ch->dropped_overflow.load();
    s.dropped_stale = ch->dropped_stale.load();
    s.rejected = ch->rejected.load();
    s.queued = ch->queue.size();
    out.push_back(std::move(s));
  }
  return out;
}

// ---------------------------------------------------------------------------
// I/O thread
// ---------------------------------------------------------------------------

void LinkClient::log(LogLevel level, const std::string & message) const
{
  if (logger_) {
    logger_(level, message);
  }
}

void LinkClient::record_error(const std::string & message)
{
  std::lock_guard<std::mutex> lock(error_mutex_);
  last_error_ = message;
}

void LinkClient::set_state(LinkState s)
{
  const LinkState prev = state_.exchange(s);
  if (prev != s && state_callback_) {
    state_callback_(s);
  }
}

void LinkClient::run()
{
  read_buffer_.resize(kReadChunk);
  next_connect_attempt_ = SteadyClock::now();
  log(
    LogLevel::kInfo, "Mission link started: robot_id='" + config_.robot_id + "' server=" +
    transport_->endpoint() + " session=" + std::to_string(session_id_) + " channels=" +
    std::to_string(channels_.size()));

  bool stopping = false;
  SteadyClock::time_point flush_deadline{};

  while (true) {
    const auto now = SteadyClock::now();
    if (stop_requested_.load() && !stopping) {
      stopping = true;
      flush_deadline = now + config_.shutdown_flush_timeout;
    }
    if (stopping) {
      const bool connected = state_.load() == LinkState::kConnected;
      const bool drained = !has_pending_data() && unacked_.empty();
      if (!connected || drained || now >= flush_deadline) {
        break;
      }
    }

    if (!transport_->is_open()) {
      if (now < next_connect_attempt_) {
        const auto wait = std::min(
          std::chrono::duration_cast<milliseconds>(next_connect_attempt_ - now), kMaxIdleWait);
        (void)transport_->wait(false, wait);
        continue;
      }
      if (!try_connect()) {
        continue;
      }
    }
    service_connection(stopping);
  }

  // Graceful close: tell the server we are leaving so it can release the
  // session immediately instead of waiting for its liveness timeout.
  if (transport_->is_open() && state_.load() == LinkState::kConnected) {
    closing_ = true;
    v1::Goodbye bye;
    bye.set_reason("client shutdown");
    enqueue_control(MessageType::kGoodbye, bye);
    const auto deadline = SteadyClock::now() + kGoodbyeFlushTimeout;
    while (transport_->is_open() && (current_write_ || !control_queue_.empty()) &&
      SteadyClock::now() < deadline)
    {
      if (!flush_writes()) {
        break;
      }
      if (current_write_ || !control_queue_.empty()) {
        (void)transport_->wait(true, milliseconds(20));
      }
    }
  }
  transport_->close();

  std::size_t abandoned = 0;
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    for (auto & ch : channels_) {
      abandoned += ch->queue.size();
      ch->queue.clear();
    }
  }
  std::ostringstream msg;
  msg << "Mission link stopped (" << unacked_.size() << " reliable frame(s) un-ACKed, " <<
    abandoned << " queued frame(s) discarded)";
  log(unacked_.empty() && abandoned == 0 ? LogLevel::kInfo : LogLevel::kWarn, msg.str());
  set_state(LinkState::kStopped);
}

bool LinkClient::try_connect()
{
  set_state(LinkState::kConnecting);
  connect_attempts_.fetch_add(1);
  const Status st = transport_->connect(config_.connect_timeout);
  const auto now = SteadyClock::now();
  if (!st) {
    const auto delay = backoff_.next_delay();
    next_connect_attempt_ = now + delay;
    record_error(st.message());
    // Log the 1st, 2nd, 4th, 8th... consecutive failure to avoid log floods
    // during a long outage while still showing that we keep trying.
    if (is_power_of_two(backoff_.attempts())) {
      log(
        LogLevel::kWarn, "Cannot reach Mission Planner server " + transport_->endpoint() +
        " (attempt " + std::to_string(backoff_.attempts()) + "): " + st.message() +
        "; retrying in " + std::to_string(delay.count()) + " ms");
    }
    set_state(LinkState::kDisconnected);
    return false;
  }

  decoder_.reset();
  control_queue_.clear();
  retransmit_queue_.clear();
  for (auto & entry : unacked_) {
    entry.second.queued_for_retransmit = false;
  }
  current_write_.reset();
  current_offset_ = 0;
  partials_.clear();
  server_supports_fragments_ = false;
  effective_max_unacked_ = config_.max_unacked;
  closing_ = false;
  last_rx_ = now;
  last_tx_progress_ = now;
  handshake_deadline_ = now + config_.handshake_timeout;
  set_state(LinkState::kHandshaking);

  v1::Hello hello;
  hello.set_robot_id(config_.robot_id);
  hello.set_session_id(session_id_);
  hello.set_client_version(kVersionString);
  for (ChannelId id = 0; id < channels_.size(); ++id) {
    const auto & opt = channels_[id]->options;
    auto * info = hello.add_channels();
    info->set_id(id);
    info->set_name(opt.name);
    info->set_topic(opt.topic);
    info->set_ros_type(opt.ros_type);
    info->set_reliable(opt.reliability == Reliability::kReliable);
    info->set_priority(opt.priority);
  }
  enqueue_control(MessageType::kHello, hello);
  log(LogLevel::kDebug, "TCP connected to " + transport_->endpoint() + ", sending HELLO");
  return true;
}

void LinkClient::disconnect(const std::string & reason)
{
  const LinkState prev = state_.load();
  transport_->close();
  record_error(reason);
  if (prev == LinkState::kConnected || prev == LinkState::kHandshaking) {
    log(
      LogLevel::kWarn, "Link to " + transport_->endpoint() + " lost: " + reason + " (" +
      std::to_string(unacked_.size()) + " reliable frame(s) pending retransmission)");
  }
  // A partially written frame (or partially fragmented one) is abandoned; if
  // it was reliable it is still in unacked_ and is retransmitted whole on the
  // next session.
  current_write_.reset();
  current_offset_ = 0;
  partials_.clear();
  control_queue_.clear();
  retransmit_queue_.clear();
  for (auto & entry : unacked_) {
    entry.second.queued_for_retransmit = false;
  }
  next_connect_attempt_ = SteadyClock::now() + backoff_.next_delay();
  set_state(LinkState::kDisconnected);
}

void LinkClient::on_connected()
{
  const auto now = SteadyClock::now();
  backoff_.reset();
  connections_.fetch_add(1);
  next_heartbeat_ = now;  // measure RTT immediately
  next_retransmit_scan_ = now + config_.ack_timeout;
  // Everything that was in flight when the previous connection died is
  // retransmitted in sequence order; the server de-duplicates.
  for (auto & [seq, entry] : unacked_) {
    retransmit_queue_.push_back(seq);
    entry.queued_for_retransmit = true;
  }
  set_state(LinkState::kConnected);
}

bool LinkClient::has_pending_data() const
{
  if (current_write_ || !control_queue_.empty() || !retransmit_queue_.empty()) {
    return true;
  }
  std::lock_guard<std::mutex> lock(queue_mutex_);
  return std::any_of(
    channels_.begin(), channels_.end(),
    [](const std::unique_ptr<Channel> & ch) {return !ch->queue.empty();});
}

void LinkClient::service_connection(bool stopping)
{
  auto now = SteadyClock::now();
  check_timers(now);
  if (!transport_->is_open()) {
    return;
  }
  if (!flush_writes()) {
    return;
  }

  // Sleep until the next timer, socket activity, or a publish() wake-up.
  now = SteadyClock::now();
  SteadyClock::time_point wake = now + (stopping ? milliseconds(20) : kMaxIdleWait);
  wake = std::min(wake, std::max(last_rx_, last_tx_progress_) + config_.liveness_timeout);
  if (state_.load() == LinkState::kHandshaking) {
    wake = std::min(wake, handshake_deadline_);
  } else if (state_.load() == LinkState::kConnected) {
    wake = std::min(wake, next_heartbeat_);
    if (!unacked_.empty()) {
      wake = std::min(wake, next_retransmit_scan_);
    }
  }
  const auto timeout = std::max(
    milliseconds(0), std::chrono::duration_cast<milliseconds>(wake - now));

  const transport::WaitResult ready =
    transport_->wait(current_write_ != nullptr || backlogged_, timeout);
  if (ready.readable) {
    if (!handle_readable()) {
      return;
    }
  }
  if (ready.error && transport_->is_open()) {
    disconnect("socket error");
  }
}

void LinkClient::check_timers(SteadyClock::time_point now)
{
  const LinkState st = state_.load();
  if (st == LinkState::kHandshaking && now >= handshake_deadline_) {
    disconnect("handshake timed out");
    return;
  }
  // Dead = nothing received AND nothing accepted for sending. A congested but
  // healthy uplink keeps making write progress; a dead peer stops ACKing,
  // writes stall, and this fires (TCP_USER_TIMEOUT bounds a stuck write too).
  const auto last_alive = std::max(last_rx_, last_tx_progress_);
  if (now - last_alive >= config_.liveness_timeout) {
    disconnect(
      "no traffic from server for " + std::to_string(static_cast<int64_t>(to_ms(now - last_rx_))) +
      " ms (liveness timeout)");
    return;
  }
  if (st != LinkState::kConnected) {
    return;
  }
  if (now >= next_heartbeat_) {
    v1::Heartbeat hb;
    hb.set_sent_time_ns(wall_time_ns());
    enqueue_control(MessageType::kHeartbeat, hb);
    next_heartbeat_ = now + config_.heartbeat_interval;
  }
  if (now >= next_retransmit_scan_) {
    for (auto & [seq, entry] : unacked_) {
      if (!entry.queued_for_retransmit && now - entry.last_sent >= config_.ack_timeout &&
        !is_partially_sent(seq))
      {
        retransmit_queue_.push_back(seq);
        entry.queued_for_retransmit = true;
      }
    }
    next_retransmit_scan_ = now + std::max(milliseconds(50), config_.ack_timeout / 4);
  }
}

void LinkClient::enqueue_control(MessageType type, const google::protobuf::MessageLite & msg)
{
  auto bytes = protocol::encode_message(type, 0, 0, msg, config_.max_payload_size);
  if (!bytes) {
    log(LogLevel::kError, std::string("failed to encode ") + protocol::to_string(type));
    return;
  }
  auto frame = std::make_shared<OutFrame>();
  frame->bytes = std::move(*bytes);
  control_queue_.push_back(std::move(frame));
}

LinkClient::OutFramePtr LinkClient::next_frame()
{
  if (!control_queue_.empty()) {
    auto f = std::move(control_queue_.front());
    control_queue_.pop_front();
    return f;
  }
  if (state_.load() != LinkState::kConnected || closing_) {
    return nullptr;  // no data before HELLO_ACK or after GOODBYE
  }
  // Retransmissions first: they are the oldest reliable data.
  while (!retransmit_queue_.empty()) {
    const uint64_t seq = retransmit_queue_.front();
    retransmit_queue_.pop_front();
    auto it = unacked_.find(seq);
    if (it == unacked_.end() || is_partially_sent(seq)) {
      continue;  // ACKed meanwhile, or still being fragmented
    }
    it->second.queued_for_retransmit = false;
    const OutFramePtr & f = it->second.frame;
    return start_frame(f, channels_[f->channel]->options.priority);
  }

  // Preemption: a queued frame is started only if its priority is strictly
  // higher than every frame already in progress; otherwise the
  // highest-priority partial frame continues with its next fragment.
  std::size_t best = partials_.size();
  for (std::size_t i = 0; i < partials_.size(); ++i) {
    if (best == partials_.size() || partials_[i].priority > partials_[best].priority) {
      best = i;
    }
  }
  const int threshold =
    best < partials_.size() ? partials_[best].priority : std::numeric_limits<int>::min();
  int priority = 0;
  if (OutFramePtr f = pop_queued_above(SteadyClock::now(), threshold, priority)) {
    return start_frame(std::move(f), priority);
  }
  return best < partials_.size() ? next_fragment(best) : nullptr;
}

LinkClient::OutFramePtr LinkClient::pop_queued_above(
  SteadyClock::time_point now, int min_priority, int & priority)
{
  const bool window_open = unacked_.size() < effective_max_unacked_;
  std::lock_guard<std::mutex> lock(queue_mutex_);
  for (auto & group : priority_groups_) {  // sorted by descending priority
    if (group.priority <= min_priority) {
      break;
    }
    const std::size_t n = group.channels.size();
    for (std::size_t i = 0; i < n; ++i) {
      const std::size_t idx = (group.cursor + i) % n;
      Channel & ch = *channels_[group.channels[idx]];
      if (ch.options.reliability == Reliability::kReliable && !window_open) {
        continue;  // flow control: wait for ACKs
      }
      while (!ch.queue.empty()) {
        OutFramePtr f = std::move(ch.queue.front());
        ch.queue.pop_front();
        if (ch.options.max_age.count() > 0 && now - f->enqueued > ch.options.max_age) {
          ch.dropped_stale.fetch_add(1, std::memory_order_relaxed);
          continue;
        }
        group.cursor = (idx + 1) % n;
        priority = group.priority;
        return f;
      }
    }
  }
  return nullptr;
}

LinkClient::OutFramePtr LinkClient::start_frame(OutFramePtr frame, int priority)
{
  on_frame_write_started(frame);
  const std::size_t payload = frame->bytes.size() - protocol::kHeaderSize;
  if (!server_supports_fragments_ || config_.fragment_size == 0 ||
    payload <= config_.fragment_size)
  {
    return frame;
  }
  partials_.push_back(Partial{std::move(frame), priority, 0});
  return next_fragment(partials_.size() - 1);
}

LinkClient::OutFramePtr LinkClient::next_fragment(std::size_t index)
{
  Partial & p = partials_[index];
  const auto total = static_cast<uint32_t>(p.frame->bytes.size() - protocol::kHeaderSize);
  const auto length = static_cast<uint32_t>(
    std::min<std::size_t>(config_.fragment_size, total - p.offset));
  auto unit = std::make_shared<OutFrame>();
  unit->bytes = protocol::encode_fragment(p.frame->bytes, p.offset, length);
  unit->sequence = p.frame->sequence;
  unit->channel = p.frame->channel;
  unit->reliable = p.frame->reliable;
  unit->is_data = true;
  unit->fragment = true;
  p.offset += length;
  unit->last_fragment = p.offset == total;
  if (unit->last_fragment) {
    partials_.erase(partials_.begin() + static_cast<std::ptrdiff_t>(index));
  }
  return unit;
}

bool LinkClient::is_partially_sent(uint64_t sequence) const
{
  return std::any_of(
    partials_.begin(), partials_.end(),
    [sequence](const Partial & p) {return p.frame->sequence == sequence;});
}

void LinkClient::on_frame_write_started(const OutFramePtr & frame)
{
  if (!frame->is_data || !frame->reliable) {
    return;
  }
  const auto now = SteadyClock::now();
  auto [it, inserted] = unacked_.try_emplace(frame->sequence);
  Unacked & entry = it->second;
  if (inserted) {
    entry.frame = frame;
  } else {
    channels_[frame->channel]->retransmitted.fetch_add(1, std::memory_order_relaxed);
  }
  entry.last_sent = now;
  ++entry.attempts;
  unacked_count_.store(unacked_.size());
}

bool LinkClient::flush_writes()
{
  backlogged_ = false;
  for (int frames = 0; frames < kMaxFramesPerFlush; ) {
    if (!current_write_) {
      // Keep the backlog here, where it is prioritised, not in the kernel.
      if (config_.max_unsent_bytes > 0 &&
        transport_->unsent_bytes() > config_.max_unsent_bytes)
      {
        backlogged_ = true;
        return true;
      }
      current_write_ = next_frame();
      current_offset_ = 0;
      if (!current_write_) {
        return true;
      }
    }
    const auto & bytes = current_write_->bytes;
    const transport::IoResult r =
      transport_->write_some(bytes.data() + current_offset_, bytes.size() - current_offset_);
    switch (r.code) {
      case transport::IoResult::Code::kOk:
        current_offset_ += r.bytes;
        // Only data counts: if heartbeats did, an idle link to a hung server
        // (kernel still ACKing) would never be declared dead.
        if (r.bytes > 0 && current_write_->is_data) {
          last_tx_progress_ = SteadyClock::now();
        }
        if (current_offset_ == bytes.size()) {
          const OutFrame & unit = *current_write_;
          const bool frame_complete = !unit.fragment || unit.last_fragment;
          bytes_sent_.fetch_add(bytes.size(), std::memory_order_relaxed);
          if (frame_complete) {
            frames_sent_.fetch_add(1, std::memory_order_relaxed);
          }
          if (unit.is_data) {
            Channel & ch = *channels_[unit.channel];
            ch.bytes_sent.fetch_add(bytes.size(), std::memory_order_relaxed);
            if (frame_complete) {
              ch.sent.fetch_add(1, std::memory_order_relaxed);
            }
            if (unit.fragment && unit.last_fragment && unit.reliable) {
              // The ACK timer starts when the last byte left, not the first.
              auto it = unacked_.find(unit.sequence);
              if (it != unacked_.end()) {
                it->second.last_sent = SteadyClock::now();
              }
            }
          }
          current_write_.reset();
          current_offset_ = 0;
          ++frames;
        }
        break;
      case transport::IoResult::Code::kWouldBlock:
        return true;  // socket buffer full; wait for POLLOUT
      case transport::IoResult::Code::kClosed:
        disconnect("connection closed by server");
        return false;
      case transport::IoResult::Code::kError:
        disconnect("write failed: " + transport::errno_string(r.error));
        return false;
    }
  }
  return true;
}

bool LinkClient::handle_readable()
{
  bool closed = false;
  std::string error;
  for (int i = 0; i < kMaxReadsPerWakeup; ++i) {
    const transport::IoResult r = transport_->read_some(read_buffer_.data(), read_buffer_.size());
    if (r.code == transport::IoResult::Code::kOk) {
      decoder_.feed(read_buffer_.data(), r.bytes);
      last_rx_ = SteadyClock::now();
      if (r.bytes < read_buffer_.size()) {
        break;
      }
      continue;
    }
    if (r.code == transport::IoResult::Code::kClosed) {
      closed = true;
    } else if (r.code == transport::IoResult::Code::kError) {
      error = "read failed: " + transport::errno_string(r.error);
    }
    break;
  }

  // Process everything received before acting on a close, so a final ACK or
  // GOODBYE is not lost.
  while (auto frame = decoder_.next()) {
    frames_received_.fetch_add(1, std::memory_order_relaxed);
    handle_frame(*frame);
    if (!transport_->is_open()) {
      return false;
    }
  }
  update_decode_error_count();

  if (!error.empty()) {
    disconnect(error);
    return false;
  }
  if (closed) {
    disconnect("connection closed by server");
    return false;
  }
  return true;
}

void LinkClient::update_decode_error_count()
{
  const auto & ds = decoder_.stats();
  framing_errors_.store(ds.crc_errors + ds.header_crc_errors + ds.bad_version + ds.bad_type +
      ds.oversize_frames);
}

void LinkClient::handle_frame(const protocol::Frame & frame)
{
  switch (frame.header.type) {
    case MessageType::kHelloAck: {
        v1::HelloAck ack;
        if (!protocol::decode_payload(frame, ack)) {
          decode_errors_.fetch_add(1);
          disconnect("malformed HELLO_ACK");
          return;
        }
        if (state_.load() != LinkState::kHandshaking) {
          log(LogLevel::kWarn, "unexpected HELLO_ACK ignored");
          return;
        }
        if (!ack.accepted()) {
          log(LogLevel::kError, "Server rejected session: " + ack.reason());
          disconnect("session rejected: " + ack.reason());
          return;
        }
        server_supports_fragments_ = ack.supports_fragments();
        effective_max_unacked_ = config_.max_unacked;
        if (ack.dedup_window() > 0 && ack.dedup_window() < effective_max_unacked_) {
          effective_max_unacked_ = ack.dedup_window();
          log(
            LogLevel::kWarn, "Server de-duplication window (" +
            std::to_string(ack.dedup_window()) + ") is smaller than max_unacked; "
            "limiting reliable frames in flight to it");
        }
        on_connected();
        log(
          LogLevel::kInfo, "Connected to Mission Planner server '" + ack.server_id() + "' at " +
          transport_->endpoint() + (ack.session_resumed() ? " (session resumed" : " (new session") +
          ", " + std::to_string(unacked_.size()) + " frame(s) to retransmit)");
        return;
      }
    case MessageType::kAck: {
        v1::Ack ack;
        if (!protocol::decode_payload(frame, ack)) {
          decode_errors_.fetch_add(1);
          return;
        }
        for (const uint64_t seq : ack.sequences()) {
          auto it = unacked_.find(seq);
          if (it != unacked_.end()) {
            channels_[it->second.frame->channel]->acked.fetch_add(1, std::memory_order_relaxed);
            unacked_.erase(it);
          }
        }
        unacked_count_.store(unacked_.size());
        return;
      }
    case MessageType::kHeartbeat: {
        v1::Heartbeat hb;
        if (!protocol::decode_payload(frame, hb)) {
          decode_errors_.fetch_add(1);
          return;
        }
        if (hb.echo_time_ns() > 0) {
          const double rtt = static_cast<double>(wall_time_ns() - hb.echo_time_ns()) / 1e6;
          if (rtt >= 0.0) {
            rtt_ms_.store(rtt);
            const double prev = rtt_smoothed_ms_.load();
            rtt_smoothed_ms_.store(prev < 0.0 ? rtt : prev + (rtt - prev) / 8.0);
          }
        }
        return;
      }
    case MessageType::kGoodbye: {
        v1::Goodbye bye;
        (void)protocol::decode_payload(frame, bye);
        disconnect("server closed the session: " + bye.reason());
        return;
      }
    case MessageType::kHello:
    case MessageType::kData:
    case MessageType::kFragment:
      log(
        LogLevel::kWarn, std::string("protocol violation: server sent ") +
        protocol::to_string(frame.header.type));
      return;
  }
}

}  // namespace mission_link::client
