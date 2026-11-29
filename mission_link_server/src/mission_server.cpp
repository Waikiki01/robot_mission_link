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

#include "mission_link_server/mission_server.hpp"

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstring>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "mission_link_core/protocol/codec.hpp"

namespace mission_link::server
{

using protocol::MessageType;
using std::chrono::milliseconds;

namespace
{
constexpr std::size_t kReadChunk = 64 * 1024;
constexpr int kMaxReadsPerWakeup = 32;
constexpr int kPollTimeoutMs = 100;
constexpr std::size_t kMaxRobotIdLength = 128;
constexpr int kMaxChannels = 1024;
constexpr std::size_t kMaxConcurrentReassemblies = 16;

bool is_valid_robot_id(const std::string & id)
{
  if (id.empty() || id.size() > kMaxRobotIdLength) {
    return false;
  }
  return std::all_of(
    id.begin(), id.end(), [](unsigned char c) {
      return std::isalnum(c) || c == '_' || c == '-' || c == '.' || c == '/';
    });
}

}  // namespace

// ---------------------------------------------------------------------------
// Internal state
// ---------------------------------------------------------------------------

struct MissionServer::Session
{
  SessionInfo info;
  std::unordered_set<uint64_t> seen;
  std::deque<uint64_t> seen_order;
  Connection * active{nullptr};
  SteadyClock::time_point last_active{};

  /// Returns true if `seq` was already delivered (duplicate).
  bool check_and_remember(uint64_t seq, std::size_t window)
  {
    if (!seen.insert(seq).second) {
      return true;
    }
    seen_order.push_back(seq);
    while (seen_order.size() > window) {
      seen.erase(seen_order.front());
      seen_order.pop_front();
    }
    return false;
  }
};

struct MissionServer::Connection
{
  transport::UniqueFd fd;
  std::string peer;
  protocol::FrameDecoder decoder;
  std::deque<std::vector<uint8_t>> outbound;
  std::size_t outbound_offset{0};
  std::size_t outbound_bytes{0};
  std::vector<uint64_t> pending_acks;
  /// DATA frames being reassembled from FRAGMENTs, keyed by sequence.
  struct Reassembly
  {
    uint16_t flags{0};
    uint32_t total{0};
    std::vector<uint8_t> payload;
  };
  std::unordered_map<uint64_t, Reassembly> reassembly;
  std::size_t reassembly_bytes{0};
  Session * session{nullptr};
  SteadyClock::time_point accepted_at{};
  SteadyClock::time_point last_rx{};
  bool closing{false};   // flush outbound, then close
  bool closed{false};
  std::string close_reason;

  explicit Connection(uint32_t max_payload)
  : decoder(max_payload) {}
};

const v1::ChannelInfo * SessionInfo::channel(uint32_t id) const noexcept
{
  if (id < channels.size() && channels[id].id() == id) {
    return &channels[id];
  }
  for (const auto & ch : channels) {
    if (ch.id() == id) {
      return &ch;
    }
  }
  return nullptr;
}

Status ServerConfig::validate() const
{
  if (max_clients == 0) {
    return Status::error("max_clients must be > 0");
  }
  if (client_timeout.count() <= 0 || handshake_timeout.count() <= 0) {
    return Status::error("timeouts must be > 0");
  }
  if (max_payload_size < 1024) {
    return Status::error("max_payload_size must be >= 1 KiB");
  }
  if (dedup_window == 0 || max_sessions == 0) {
    return Status::error("dedup_window and max_sessions must be > 0");
  }
  return Status::ok();
}

MissionServer::MissionServer(ServerConfig config, Logger logger)
: config_(std::move(config)), logger_(std::move(logger))
{
  if (auto st = config_.validate(); !st) {
    throw std::invalid_argument("invalid ServerConfig: " + st.message());
  }
  read_buffer_.resize(kReadChunk);
}

MissionServer::~MissionServer() = default;

void MissionServer::log(LogLevel level, const std::string & message) const
{
  if (logger_) {
    logger_(level, message);
  }
}

Status MissionServer::start()
{
  addrinfo hints{};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  hints.ai_flags = AI_PASSIVE | AI_NUMERICSERV;
  addrinfo * res = nullptr;
  const std::string port = std::to_string(config_.port);
  const char * host = config_.bind_address.empty() ? nullptr : config_.bind_address.c_str();
  if (int rc = ::getaddrinfo(host, port.c_str(), &hints, &res); rc != 0) {
    return Status::error(
      "cannot resolve bind address '" + config_.bind_address + "': " + ::gai_strerror(rc));
  }
  std::unique_ptr<addrinfo, decltype(& ::freeaddrinfo)> list(res, &::freeaddrinfo);

  std::string last_error = "no usable address";
  for (const addrinfo * ai = list.get(); ai != nullptr; ai = ai->ai_next) {
    transport::UniqueFd fd(::socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol));
    if (!fd.valid()) {
      last_error = "socket(): " + transport::errno_string(errno);
      continue;
    }
    transport::set_cloexec(fd.get());
    const int one = 1;
    ::setsockopt(fd.get(), SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    if (::bind(fd.get(), ai->ai_addr, ai->ai_addrlen) != 0) {
      last_error = "bind(" + transport::sockaddr_to_string(ai->ai_addr, ai->ai_addrlen) +
        "): " + transport::errno_string(errno);
      continue;
    }
    if (::listen(fd.get(), 64) != 0) {
      last_error = "listen(): " + transport::errno_string(errno);
      continue;
    }
    if (auto st = transport::set_nonblocking(fd.get()); !st) {
      return st;
    }
    sockaddr_storage bound{};
    socklen_t len = sizeof(bound);
    ::getsockname(fd.get(), reinterpret_cast<sockaddr *>(&bound), &len);
    bound_port_ = bound.ss_family == AF_INET6 ?
      ntohs(reinterpret_cast<sockaddr_in6 *>(&bound)->sin6_port) :
      ntohs(reinterpret_cast<sockaddr_in *>(&bound)->sin_port);
    listen_fd_ = std::move(fd);
    log(
      LogLevel::kInfo, "Mission Planner server '" + config_.server_id + "' listening on " +
      transport::sockaddr_to_string(reinterpret_cast<sockaddr *>(&bound), len));
    return Status::ok();
  }
  return Status::error(last_error);
}

void MissionServer::stop() noexcept
{
  stop_requested_.store(true);
  wake_.notify();
}

ServerStats MissionServer::stats() const
{
  ServerStats s;
  s.connections_accepted = connections_accepted_.load();
  s.connections_rejected = connections_rejected_.load();
  s.active_connections = active_connections_.load();
  s.frames_received = frames_received_.load();
  s.bytes_received = bytes_received_.load();
  s.data_messages = data_messages_.load();
  s.duplicates = duplicates_.load();
  s.acks_sent = acks_sent_.load();
  s.malformed_payloads = malformed_payloads_.load();
  s.framing_errors = framing_errors_.load();
  s.protocol_errors = protocol_errors_.load();
  return s;
}

// ---------------------------------------------------------------------------
// Event loop
// ---------------------------------------------------------------------------

void MissionServer::run()
{
  if (!listen_fd_.valid()) {
    log(LogLevel::kError, "MissionServer::run() called before a successful start()");
    return;
  }
  std::vector<pollfd> fds;
  while (!stop_requested_.load()) {
    fds.clear();
    fds.push_back({wake_.read_fd(), POLLIN, 0});
    const bool accepting = SteadyClock::now() >= accept_paused_until_;
    fds.push_back({accepting ? listen_fd_.get() : -1, POLLIN, 0});  // fd -1 is ignored
    for (const auto & conn : connections_) {
      decltype(pollfd::events) events = POLLIN;
      if (!conn->outbound.empty()) {
        events |= POLLOUT;
      }
      fds.push_back({conn->fd.get(), events, 0});
    }

    const int n = ::poll(fds.data(), static_cast<nfds_t>(fds.size()), kPollTimeoutMs);
    if (n < 0 && errno != EINTR) {
      log(LogLevel::kError, "poll() failed: " + transport::errno_string(errno));
      break;
    }
    if (n > 0) {
      if (fds[0].revents & POLLIN) {
        wake_.drain();
      }
      if (fds[1].revents & POLLIN) {
        accept_connections();
      }
      // connections_ may have grown in accept_connections(); only the first
      // (fds.size() - 2) entries have poll results.
      const std::size_t polled = fds.size() - 2;
      for (std::size_t i = 0; i < polled; ++i) {
        Connection & conn = *connections_[i];
        const auto ev = fds[i + 2].revents;
        if (conn.closed) {
          continue;
        }
        if (ev & (POLLIN | POLLHUP | POLLERR)) {
          handle_readable(conn);
        }
        if (!conn.closed && (ev & POLLNVAL)) {
          close_connection(conn, "invalid socket", false);
        }
      }
    }

    const auto now = SteadyClock::now();
    for (auto & conn : connections_) {
      if (!conn->closed) {
        flush_acks(*conn);
        flush_writes(*conn);
      }
    }
    check_timeouts(now);
    reap_closed_connections();
    if (observer_) {
      observer_->on_tick(now);
    }
  }

  // Graceful shutdown: tell every robot, then close.
  for (auto & conn : connections_) {
    if (!conn->closed && conn->session) {
      v1::Goodbye bye;
      bye.set_reason("server shutting down");
      queue_frame(*conn, MessageType::kGoodbye, bye);
      flush_writes(*conn);
    }
    if (!conn->closed) {
      close_connection(*conn, "server shutdown", false);
    }
  }
  reap_closed_connections();
  log(LogLevel::kInfo, "Mission Planner server stopped");
}

void MissionServer::accept_connections()
{
  while (true) {
    sockaddr_storage addr{};
    socklen_t len = sizeof(addr);
    const int raw = ::accept(listen_fd_.get(), reinterpret_cast<sockaddr *>(&addr), &len);
    if (raw < 0) {
      if (errno == EINTR) {
        continue;
      }
      if (errno == EMFILE || errno == ENFILE || errno == ENOBUFS || errno == ENOMEM) {
        // Out of resources: the pending connection stays in the backlog and
        // the listen fd stays readable. Back off rather than busy-loop.
        accept_paused_until_ = SteadyClock::now() + milliseconds(500);
        log(LogLevel::kError, "accept() failed: " + transport::errno_string(errno) +
          "; pausing new connections for 500 ms");
      } else if (errno != EAGAIN && errno != EWOULDBLOCK) {
        log(LogLevel::kWarn, "accept() failed: " + transport::errno_string(errno));
      }
      return;
    }
    transport::UniqueFd fd(raw);
    const std::string peer = transport::sockaddr_to_string(
      reinterpret_cast<sockaddr *>(&addr), len);
    if (connections_.size() >= config_.max_clients) {
      connections_rejected_.fetch_add(1);
      log(LogLevel::kWarn, "Rejecting " + peer + ": max_clients reached");
      continue;  // fd closes on scope exit
    }
    transport::set_cloexec(fd.get());
    if (auto st = transport::set_nonblocking(fd.get()); !st) {
      log(LogLevel::kWarn, "Rejecting " + peer + ": " + st.message());
      continue;
    }
    transport::TcpTuning tuning;
    transport::apply_tcp_tuning(fd.get(), tuning);

    auto conn = std::make_unique<Connection>(config_.max_payload_size);
    conn->fd = std::move(fd);
    conn->peer = peer;
    conn->accepted_at = conn->last_rx = SteadyClock::now();
    connections_.push_back(std::move(conn));
    connections_accepted_.fetch_add(1);
    active_connections_.store(connections_.size());
    log(LogLevel::kDebug, "Accepted TCP connection from " + peer);
  }
}

void MissionServer::handle_readable(Connection & conn)
{
  bool eof = false;
  std::string error;
  for (int i = 0; i < kMaxReadsPerWakeup; ++i) {
    const ssize_t n = ::recv(conn.fd.get(), read_buffer_.data(), read_buffer_.size(), 0);
    if (n > 0) {
      bytes_received_.fetch_add(static_cast<uint64_t>(n));
      conn.decoder.feed(read_buffer_.data(), static_cast<std::size_t>(n));
      conn.last_rx = SteadyClock::now();
      if (static_cast<std::size_t>(n) < read_buffer_.size()) {
        break;
      }
      continue;
    }
    if (n == 0) {
      eof = true;
    } else if (errno == EINTR) {
      continue;
    } else if (errno != EAGAIN && errno != EWOULDBLOCK) {
      error = transport::errno_string(errno);
    }
    break;
  }

  const auto before = conn.decoder.stats();
  while (!conn.closed) {
    auto frame = conn.decoder.next();
    if (!frame) {
      break;
    }
    frames_received_.fetch_add(1);
    handle_frame(conn, *frame);
  }
  const auto & after = conn.decoder.stats();
  const uint64_t new_errors =
    (after.crc_errors - before.crc_errors) +
    (after.header_crc_errors - before.header_crc_errors) +
    (after.bad_version - before.bad_version) +
    (after.bad_type - before.bad_type) + (after.oversize_frames - before.oversize_frames);
  if (new_errors > 0) {
    framing_errors_.fetch_add(new_errors);
    log(
      LogLevel::kWarn,
        "Discarded " + std::to_string(new_errors) + " corrupt frame header(s) from " +
      conn.peer);
  }

  if (!conn.closed && !error.empty()) {
    close_connection(conn, "read error: " + error, false);
  } else if (!conn.closed && eof) {
    close_connection(conn, "connection closed by robot", false);
  }
}

void MissionServer::handle_frame(Connection & conn, const protocol::Frame & frame)
{
  if (conn.session == nullptr && frame.header.type != MessageType::kHello) {
    protocol_errors_.fetch_add(1);
    close_connection(
      conn, std::string("protocol violation: ") + protocol::to_string(frame.header.type) +
      " before HELLO", false);
    return;
  }
  switch (frame.header.type) {
    case MessageType::kHello:
      handle_hello(conn, frame);
      return;
    case MessageType::kData:
      handle_data(conn, frame);
      return;
    case MessageType::kFragment:
      handle_fragment(conn, frame);
      return;
    case MessageType::kHeartbeat:
      handle_heartbeat(conn, frame);
      return;
    case MessageType::kGoodbye: {
        v1::Goodbye bye;
        (void)protocol::decode_payload(frame, bye);
        close_connection(conn, "robot said goodbye (" + bye.reason() + ")", true);
        return;
      }
    case MessageType::kHelloAck:
    case MessageType::kAck:
      protocol_errors_.fetch_add(1);
      close_connection(
        conn, std::string("protocol violation: robot sent ") +
        protocol::to_string(frame.header.type), false);
      return;
  }
}

void MissionServer::handle_hello(Connection & conn, const protocol::Frame & frame)
{
  v1::Hello hello;
  v1::HelloAck reply;
  reply.set_server_id(config_.server_id);

  auto reject = [&](const std::string & reason) {
      protocol_errors_.fetch_add(1);
      reply.set_accepted(false);
      reply.set_reason(reason);
      queue_frame(conn, MessageType::kHelloAck, reply);
      conn.closing = true;
      conn.close_reason = "HELLO rejected: " + reason;
    };

  if (conn.session != nullptr) {
    reject("duplicate HELLO on an established connection");
    return;
  }
  if (!protocol::decode_payload(frame, hello)) {
    malformed_payloads_.fetch_add(1);
    reject("malformed HELLO");
    return;
  }
  if (!is_valid_robot_id(hello.robot_id())) {
    reject("invalid robot_id (1-128 chars of [A-Za-z0-9_./-])");
    return;
  }
  if (hello.session_id() == 0) {
    reject("session_id must be non-zero");
    return;
  }
  if (hello.channels_size() > kMaxChannels) {
    reject("too many channels");
    return;
  }

  bool resumed = false;
  auto it = sessions_.find(hello.session_id());
  if (it != sessions_.end()) {
    if (it->second->info.robot_id != hello.robot_id()) {
      reject("session_id already owned by a different robot");
      return;
    }
    resumed = true;
    if (it->second->active != nullptr && it->second->active != &conn) {
      // The robot reconnected before we noticed the old link died.
      close_connection(*it->second->active, "superseded by a new connection", false);
    }
  } else {
    evict_old_sessions();
    it = sessions_.emplace(hello.session_id(), std::make_unique<Session>()).first;
  }

  Session & session = *it->second;
  session.info.robot_id = hello.robot_id();
  session.info.session_id = hello.session_id();
  session.info.peer = conn.peer;
  session.info.client_version = hello.client_version();
  session.info.channels.assign(hello.channels().begin(), hello.channels().end());
  session.active = &conn;
  session.last_active = SteadyClock::now();
  conn.session = &session;

  reply.set_accepted(true);
  reply.set_supports_fragments(true);
  reply.set_dedup_window(static_cast<uint32_t>(config_.dedup_window));
  reply.set_session_resumed(resumed);
  queue_frame(conn, MessageType::kHelloAck, reply);

  log(
    LogLevel::kInfo, "Robot '" + session.info.robot_id + "' connected from " + conn.peer +
    (resumed ? " (resumed session " : " (new session ") +
    std::to_string(session.info.session_id) + ", " +
    std::to_string(session.info.channels.size()) + " channels, client v" +
    session.info.client_version + ")");
  if (observer_) {
    observer_->on_session_opened(session.info, resumed);
  }
}

void MissionServer::handle_data(Connection & conn, const protocol::Frame & frame)
{
  Session & session = *conn.session;
  session.last_active = SteadyClock::now();
  const bool reliable = frame.header.ack_required();
  const uint64_t seq = frame.header.sequence;

  v1::SensorData data;
  if (!protocol::decode_payload(frame, data)) {
    // CRC passed, so this is a schema mismatch, not line noise. ACK it anyway
    // so a poison message cannot block the robot's reliable window forever.
    malformed_payloads_.fetch_add(1);
    if (reliable) {
      conn.pending_acks.push_back(seq);
    }
    log(
      LogLevel::kWarn, "Malformed SensorData #" + std::to_string(seq) + " from '" +
      session.info.robot_id + "'");
    return;
  }
  if (reliable) {
    conn.pending_acks.push_back(seq);
    if (session.check_and_remember(seq, config_.dedup_window)) {
      duplicates_.fetch_add(1);
      if (observer_) {
        observer_->on_duplicate(session.info, data.channel_id(), seq);
      }
      return;
    }
  }
  data_messages_.fetch_add(1);
  if (observer_) {
    const DataEvent event{
      session.info, session.info.channel(data.channel_id()), seq, reliable,
      protocol::kHeaderSize + frame.payload.size(), wall_time_ns(), data};
    observer_->on_data(event);
  }
}

void MissionServer::handle_fragment(Connection & conn, const protocol::Frame & frame)
{
  protocol::FragmentHeader fh;
  auto violation = [&](const std::string & why) {
      protocol_errors_.fetch_add(1);
      close_connection(conn, "protocol violation: FRAGMENT " + why, false);
    };
  if (!protocol::parse_fragment(frame, fh)) {
    violation("header malformed or out of range");
    return;
  }
  if (fh.total_size > config_.max_payload_size) {
    violation("total size exceeds max_payload_size");
    return;
  }
  const uint64_t seq = frame.header.sequence;
  const std::size_t length = frame.payload.size() - protocol::FragmentHeader::kSize;
  auto it = conn.reassembly.find(seq);
  if (it == conn.reassembly.end()) {
    if (fh.offset != 0) {
      violation("does not start at offset 0");
      return;
    }
    // Bound concurrent reassemblies and their memory per connection.
    if (conn.reassembly.size() >= kMaxConcurrentReassemblies ||
      conn.reassembly_bytes + fh.total_size > 4ull * config_.max_payload_size)
    {
      violation("too many concurrent reassemblies");
      return;
    }
    it = conn.reassembly.emplace(seq, Connection::Reassembly{}).first;
    it->second.flags = frame.header.flags;
    it->second.total = fh.total_size;
    it->second.payload.reserve(fh.total_size);
    conn.reassembly_bytes += fh.total_size;
  }
  auto & r = it->second;
  if (fh.offset != r.payload.size() || fh.total_size != r.total ||
    frame.header.flags != r.flags)
  {
    violation("out of order or inconsistent with earlier fragments");
    return;
  }
  const uint8_t * data = frame.payload.data() + protocol::FragmentHeader::kSize;
  r.payload.insert(r.payload.end(), data, data + length);
  if (r.payload.size() < r.total) {
    return;
  }
  protocol::Frame whole;
  whole.header = frame.header;
  whole.header.type = MessageType::kData;
  whole.header.payload_size = r.total;
  whole.payload = std::move(r.payload);
  conn.reassembly_bytes -= r.total;
  conn.reassembly.erase(it);
  handle_data(conn, whole);
}

void MissionServer::handle_heartbeat(Connection & conn, const protocol::Frame & frame)
{
  v1::Heartbeat in;
  if (!protocol::decode_payload(frame, in)) {
    malformed_payloads_.fetch_add(1);
    return;
  }
  v1::Heartbeat echo;
  echo.set_sent_time_ns(wall_time_ns());
  echo.set_echo_time_ns(in.sent_time_ns());
  queue_frame(conn, MessageType::kHeartbeat, echo);
}

void MissionServer::flush_acks(Connection & conn)
{
  if (conn.pending_acks.empty()) {
    return;
  }
  // One batched ACK frame per loop iteration instead of one per data frame.
  v1::Ack ack;
  ack.mutable_sequences()->Reserve(static_cast<int>(conn.pending_acks.size()));
  for (uint64_t seq : conn.pending_acks) {
    ack.add_sequences(seq);
  }
  acks_sent_.fetch_add(conn.pending_acks.size());
  conn.pending_acks.clear();
  queue_frame(conn, MessageType::kAck, ack);
}

void MissionServer::queue_frame(
  Connection & conn, MessageType type, const google::protobuf::MessageLite & msg)
{
  auto bytes = protocol::encode_message(type, 0, 0, msg, config_.max_payload_size);
  if (!bytes) {
    log(LogLevel::kError, std::string("failed to encode ") + protocol::to_string(type));
    return;
  }
  conn.outbound_bytes += bytes->size();
  conn.outbound.push_back(std::move(*bytes));
  if (conn.outbound_bytes > config_.max_outbound_bytes) {
    close_connection(conn, "robot is not reading (outbound buffer limit exceeded)", false);
  }
}

void MissionServer::flush_writes(Connection & conn)
{
  while (!conn.closed && !conn.outbound.empty()) {
    const auto & buf = conn.outbound.front();
    const ssize_t n = ::send(
      conn.fd.get(), buf.data() + conn.outbound_offset, buf.size() - conn.outbound_offset,
      transport::send_flags());
    if (n < 0) {
      if (errno == EINTR) {
        continue;
      }
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        return;
      }
      close_connection(conn, "write error: " + transport::errno_string(errno), false);
      return;
    }
    conn.outbound_offset += static_cast<std::size_t>(n);
    if (conn.outbound_offset == buf.size()) {
      conn.outbound_bytes -= buf.size();
      conn.outbound.pop_front();
      conn.outbound_offset = 0;
    }
  }
  if (!conn.closed && conn.closing && conn.outbound.empty()) {
    close_connection(conn, conn.close_reason, true);
  }
}

void MissionServer::close_connection(Connection & conn, const std::string & reason, bool graceful)
{
  if (conn.closed) {
    return;
  }
  conn.closed = true;
  conn.close_reason = reason;
  conn.fd.reset();
  if (conn.session != nullptr) {
    Session & session = *conn.session;
    if (session.active == &conn) {
      session.active = nullptr;
    }
    session.last_active = SteadyClock::now();
    log(
      graceful ? LogLevel::kInfo : LogLevel::kWarn,
      "Robot '" + session.info.robot_id + "' (" + conn.peer + ") disconnected: " + reason);
    if (observer_) {
      observer_->on_session_closed(session.info, reason);
    }
  } else {
    log(LogLevel::kWarn, "Connection from " + conn.peer + " closed before HELLO: " + reason);
  }
}

void MissionServer::check_timeouts(SteadyClock::time_point now)
{
  if (now >= next_session_sweep_) {
    next_session_sweep_ = now + std::chrono::seconds(1);
    for (auto it = sessions_.begin(); it != sessions_.end(); ) {
      const Session & s = *it->second;
      it = (s.active == nullptr && now - s.last_active > config_.session_ttl) ?
        sessions_.erase(it) : std::next(it);
    }
  }
  for (auto & conn : connections_) {
    if (conn->closed) {
      continue;
    }
    if (conn->session == nullptr && now - conn->accepted_at > config_.handshake_timeout) {
      close_connection(*conn, "no HELLO within handshake timeout", false);
    } else if (now - conn->last_rx > config_.client_timeout) {
      close_connection(
        *conn, "silent for " +
        std::to_string(
          std::chrono::duration_cast<milliseconds>(now - conn->last_rx).count()) +
        " ms (client timeout)", false);
    }
  }
}

void MissionServer::reap_closed_connections()
{
  const auto before = connections_.size();
  connections_.erase(
    std::remove_if(
      connections_.begin(), connections_.end(),
      [](const std::unique_ptr<Connection> & c) {return c->closed;}),
    connections_.end());
  if (connections_.size() != before) {
    active_connections_.store(connections_.size());
  }
}

void MissionServer::evict_old_sessions()
{
  while (sessions_.size() >= config_.max_sessions) {
    auto oldest = sessions_.end();
    for (auto it = sessions_.begin(); it != sessions_.end(); ++it) {
      if (it->second->active == nullptr &&
        (oldest == sessions_.end() || it->second->last_active < oldest->second->last_active))
      {
        oldest = it;
      }
    }
    if (oldest == sessions_.end()) {
      return;  // all sessions are live; max_clients bounds this case
    }
    sessions_.erase(oldest);
  }
}

}  // namespace mission_link::server
