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

// Behavioural tests of LinkClient against a scripted, in-process fake server.
// The fake server speaks the wire protocol directly (raw sockets + the
// FrameDecoder) so each test controls exactly when HELLO_ACKs, ACKs and
// disconnects happen.

#include <gtest/gtest.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "mission_link_core/client/link_client.hpp"
#include "mission_link_core/protocol/codec.hpp"
#include "mission_link_core/transport/tcp_transport.hpp"

namespace ml = mission_link;
using ml::client::ChannelOptions;
using ml::client::LinkClient;
using ml::client::LinkClientConfig;
using ml::client::LinkState;
using ml::client::Reliability;
using ml::protocol::Frame;
using ml::protocol::MessageType;
using std::chrono::milliseconds;

namespace
{

class FakeServer
{
public:
  explicit FakeServer(int recv_buffer_bytes = 0)
  {
    listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    if (recv_buffer_bytes > 0) {  // inherited by accepted sockets
      ::setsockopt(
        listen_fd_, SOL_SOCKET, SO_RCVBUF, &recv_buffer_bytes, sizeof(recv_buffer_bytes));
    }
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = 0;
    EXPECT_EQ(::bind(listen_fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)), 0);
    EXPECT_EQ(::listen(listen_fd_, 4), 0);
    socklen_t len = sizeof(addr);
    ::getsockname(listen_fd_, reinterpret_cast<sockaddr *>(&addr), &len);
    port_ = ntohs(addr.sin_port);
  }
  ~FakeServer()
  {
    drop();
    ::close(listen_fd_);
  }

  uint16_t port() const {return port_;}

  bool accept(milliseconds timeout = milliseconds(3000))
  {
    pollfd p{listen_fd_, POLLIN, 0};
    if (::poll(&p, 1, static_cast<int>(timeout.count())) <= 0) {
      return false;
    }
    drop();
    conn_fd_ = ::accept(listen_fd_, nullptr, nullptr);
    decoder_.reset();
    return conn_fd_ >= 0;
  }

  void drop()
  {
    if (conn_fd_ >= 0) {
      ::close(conn_fd_);
      conn_fd_ = -1;
    }
  }

  std::optional<Frame> read_frame(milliseconds timeout = milliseconds(3000))
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (true) {
      if (auto f = decoder_.next()) {
        return f;
      }
      const auto left = std::chrono::duration_cast<milliseconds>(
        deadline - std::chrono::steady_clock::now()).count();
      if (left <= 0 || conn_fd_ < 0) {
        return std::nullopt;
      }
      pollfd p{conn_fd_, POLLIN, 0};
      if (::poll(&p, 1, static_cast<int>(left)) <= 0) {
        continue;
      }
      uint8_t buf[65536];
      const ssize_t n = ::recv(conn_fd_, buf, sizeof(buf), 0);
      if (n <= 0) {
        return std::nullopt;
      }
      decoder_.feed(buf, static_cast<std::size_t>(n));
    }
  }

  /// Reads frames until one of  arrives (others are discarded).
  std::optional<Frame> read_until(MessageType type, milliseconds timeout = milliseconds(3000))
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      auto f = read_frame(std::chrono::duration_cast<milliseconds>(
            deadline - std::chrono::steady_clock::now()));
      if (!f) {
        return std::nullopt;
      }
      if (f->header.type == type) {
        return f;
      }
    }
    return std::nullopt;
  }

  void send(MessageType type, const google::protobuf::MessageLite & msg)
  {
    auto bytes = ml::protocol::encode_message(type, 0, 0, msg);
    ASSERT_TRUE(bytes.has_value());
    ASSERT_EQ(::send(conn_fd_, bytes->data(), bytes->size(), MSG_NOSIGNAL),
      static_cast<ssize_t>(bytes->size()));
  }

  /// Completes the handshake; returns the client's HELLO.
  ml::v1::Hello handshake(bool resumed = false, bool fragments = false)
  {
    auto f = read_until(MessageType::kHello);
    EXPECT_TRUE(f.has_value());
    ml::v1::Hello hello;
    if (f) {
      EXPECT_TRUE(ml::protocol::decode_payload(*f, hello));
    }
    reply_hello(resumed, fragments);
    return hello;
  }

  void reply_hello(bool resumed = false, bool fragments = false)
  {
    ml::v1::HelloAck ack;
    ack.set_accepted(true);
    ack.set_server_id("fake");
    ack.set_session_resumed(resumed);
    ack.set_supports_fragments(fragments);
    send(MessageType::kHelloAck, ack);
  }

  void ack(uint64_t seq)
  {
    ml::v1::Ack a;
    a.add_sequences(seq);
    send(MessageType::kAck, a);
  }

private:
  int listen_fd_{-1};
  int conn_fd_{-1};
  uint16_t port_{0};
  ml::protocol::FrameDecoder decoder_;
};

LinkClientConfig fast_config()
{
  LinkClientConfig c;
  c.robot_id = "test_robot";
  c.connect_timeout = milliseconds(500);
  c.handshake_timeout = milliseconds(1000);
  c.heartbeat_interval = milliseconds(100);
  c.liveness_timeout = milliseconds(5000);
  c.ack_timeout = milliseconds(200);
  c.shutdown_flush_timeout = milliseconds(200);
  c.backoff.initial = milliseconds(20);
  c.backoff.max = milliseconds(100);
  return c;
}

std::unique_ptr<LinkClient> make_client(uint16_t port, LinkClientConfig cfg = fast_config())
{
  ml::transport::TcpTransportOptions opt;
  opt.host = "127.0.0.1";
  opt.port = port;
  return std::make_unique<LinkClient>(
    std::move(cfg), std::make_unique<ml::transport::TcpTransport>(opt));
}

ml::v1::SensorData imu_sample(double z)
{
  ml::v1::SensorData d;
  d.mutable_imu()->mutable_linear_acceleration()->set_z(z);
  return d;
}

template<typename Pred>
bool wait_for(Pred pred, milliseconds timeout = milliseconds(3000))
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (pred()) {
      return true;
    }
    std::this_thread::sleep_for(milliseconds(5));
  }
  return pred();
}

}  // namespace

TEST(LinkClient, RejectsInvalidConfiguration)
{
  LinkClientConfig bad = fast_config();
  bad.robot_id = "";
  EXPECT_THROW(make_client(1, bad), std::invalid_argument);
  bad = fast_config();
  bad.liveness_timeout = bad.heartbeat_interval;
  EXPECT_THROW(make_client(1, bad), std::invalid_argument);
}

TEST(LinkClient, RejectsBadChannelsAndLateRegistration)
{
  auto client = make_client(1);
  EXPECT_THROW(client->add_channel(ChannelOptions{}), std::invalid_argument);
  ChannelOptions ch;
  ch.name = "imu";
  ch.queue_depth = 0;
  EXPECT_THROW(client->add_channel(ch), std::invalid_argument);
  ch.queue_depth = 1;
  client->add_channel(ch);
  EXPECT_THROW(client->add_channel(ch), std::invalid_argument);  // duplicate
  client->start();
  ChannelOptions late;
  late.name = "late";
  EXPECT_THROW(client->add_channel(late), std::logic_error);
  client->stop();
}

TEST(LinkClient, HandshakeThenBestEffortDelivery)
{
  FakeServer server;
  auto client = make_client(server.port());
  ChannelOptions ch;
  ch.name = "imu";
  ch.topic = "/imu/data";
  ch.queue_depth = 100;
  const auto id = client->add_channel(ch);
  client->start();

  ASSERT_TRUE(server.accept());
  const auto hello = server.handshake();
  EXPECT_EQ(hello.robot_id(), "test_robot");
  ASSERT_EQ(hello.channels_size(), 1);
  EXPECT_EQ(hello.channels(0).topic(), "/imu/data");
  EXPECT_NE(hello.session_id(), 0u);
  ASSERT_TRUE(wait_for([&] {return client->state() == LinkState::kConnected;}));

  for (int i = 0; i < 10; ++i) {
    auto d = imu_sample(i);
    EXPECT_TRUE(client->publish(id, d).accepted());
  }
  uint64_t last_seq = 0;
  for (int i = 0; i < 10; ++i) {
    auto f = server.read_until(MessageType::kData);
    ASSERT_TRUE(f.has_value());
    EXPECT_FALSE(f->header.ack_required());
    EXPECT_GT(f->header.sequence, last_seq);
    last_seq = f->header.sequence;
    ml::v1::SensorData d;
    ASSERT_TRUE(ml::protocol::decode_payload(*f, d));
    EXPECT_EQ(d.channel_id(), id);
    EXPECT_DOUBLE_EQ(d.imu().linear_acceleration().z(), i);
  }
  client->stop();
  EXPECT_EQ(client->state(), LinkState::kStopped);
  EXPECT_EQ(client->channel_stats()[0].sent, 10u);
}

TEST(LinkClient, NoDataIsSentBeforeHandshakeCompletes)
{
  FakeServer server;
  auto client = make_client(server.port());
  ChannelOptions ch;
  ch.name = "imu";
  const auto id = client->add_channel(ch);
  client->start();
  ASSERT_TRUE(server.accept());
  auto d = imu_sample(1);
  client->publish(id, d);
  auto first = server.read_frame();
  ASSERT_TRUE(first.has_value());
  EXPECT_EQ(first->header.type, MessageType::kHello);
  EXPECT_FALSE(server.read_frame(milliseconds(150)).has_value());  // data held back
  server.reply_hello();
  EXPECT_TRUE(server.read_until(MessageType::kData).has_value());  // released after HELLO_ACK
  client->stop();
}

TEST(LinkClient, ReliableFrameIsRetransmittedUntilAcked)
{
  FakeServer server;
  auto client = make_client(server.port());
  ChannelOptions ch;
  ch.name = "gnss";
  ch.reliability = Reliability::kReliable;
  const auto id = client->add_channel(ch);
  client->start();
  ASSERT_TRUE(server.accept());
  server.handshake();
  ASSERT_TRUE(wait_for([&] {return client->state() == LinkState::kConnected;}));

  auto d = imu_sample(3);
  const auto outcome = client->publish(id, d);
  ASSERT_TRUE(outcome.accepted());

  auto first = server.read_until(MessageType::kData);
  ASSERT_TRUE(first.has_value());
  EXPECT_TRUE(first->header.ack_required());
  EXPECT_EQ(first->header.sequence, outcome.sequence);
  // Withhold the ACK: the client must retransmit after ack_timeout.
  auto second = server.read_until(MessageType::kData, milliseconds(2000));
  ASSERT_TRUE(second.has_value());
  EXPECT_EQ(second->header.sequence, outcome.sequence);
  server.ack(outcome.sequence);

  ASSERT_TRUE(wait_for([&] {return client->channel_stats()[0].acked == 1;}));
  EXPECT_GE(client->channel_stats()[0].retransmitted, 1u);
  EXPECT_EQ(client->link_stats().unacked, 0u);
  client->stop();
}

TEST(LinkClient, ReconnectsAndRetransmitsUnackedFramesInSameSession)
{
  FakeServer server;
  auto cfg = fast_config();
  cfg.ack_timeout = milliseconds(10000);  // force recovery via reconnect, not timeout
  auto client = make_client(server.port(), cfg);
  ChannelOptions ch;
  ch.name = "gnss";
  ch.reliability = Reliability::kReliable;
  const auto id = client->add_channel(ch);
  client->start();

  ASSERT_TRUE(server.accept());
  const auto hello1 = server.handshake();
  ASSERT_TRUE(wait_for([&] {return client->state() == LinkState::kConnected;}));
  auto d = imu_sample(5);
  const auto outcome = client->publish(id, d);
  auto f1 = server.read_until(MessageType::kData);
  ASSERT_TRUE(f1.has_value());

  server.drop();  // connection dies before the ACK is sent

  ASSERT_TRUE(server.accept());
  const auto hello2 = server.handshake(true);
  EXPECT_EQ(hello1.session_id(), hello2.session_id());
  auto f2 = server.read_until(MessageType::kData);
  ASSERT_TRUE(f2.has_value());
  EXPECT_EQ(f2->header.sequence, outcome.sequence);
  server.ack(outcome.sequence);
  ASSERT_TRUE(wait_for([&] {return client->link_stats().unacked == 0;}));
  EXPECT_GE(client->link_stats().connections, 2u);
  client->stop();
}

TEST(LinkClient, HigherPriorityChannelsAreSentFirst)
{
  FakeServer server;
  auto client = make_client(server.port());
  ChannelOptions low;
  low.name = "lidar";
  low.priority = 0;
  low.queue_depth = 10;
  ChannelOptions high = low;
  high.name = "gnss";
  high.priority = 10;
  const auto low_id = client->add_channel(low);
  const auto high_id = client->add_channel(high);
  client->start();
  ASSERT_TRUE(server.accept());

  // Queue while the handshake is pending so both queues are full when the
  // scheduler starts.
  for (int i = 0; i < 5; ++i) {
    auto a = imu_sample(i);
    client->publish(low_id, a);
  }
  for (int i = 0; i < 5; ++i) {
    auto b = imu_sample(i);
    client->publish(high_id, b);
  }
  server.handshake();
  std::vector<uint32_t> order;
  for (int i = 0; i < 10; ++i) {
    auto f = server.read_until(MessageType::kData);
    ASSERT_TRUE(f.has_value());
    ml::v1::SensorData d;
    ASSERT_TRUE(ml::protocol::decode_payload(*f, d));
    order.push_back(d.channel_id());
  }
  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(order[i], high_id) << "position " << i;
    EXPECT_EQ(order[i + 5], low_id) << "position " << i + 5;
  }
  client->stop();
}

TEST(LinkClient, BoundedQueueDropsOldestWhileDisconnected)
{
  FakeServer server;
  auto client = make_client(server.port());
  ChannelOptions ch;
  ch.name = "lidar";
  ch.queue_depth = 3;
  const auto id = client->add_channel(ch);
  client->start();
  ASSERT_TRUE(server.accept());  // connected but handshake not answered yet

  std::vector<uint64_t> seqs;
  for (int i = 0; i < 10; ++i) {
    auto d = imu_sample(i);
    seqs.push_back(client->publish(id, d).sequence);
  }
  server.handshake();
  for (int i = 0; i < 3; ++i) {
    auto f = server.read_until(MessageType::kData);
    ASSERT_TRUE(f.has_value());
    EXPECT_EQ(f->header.sequence, seqs[7 + i]);  // only the 3 newest survive
  }
  const auto stats = client->channel_stats()[0];
  EXPECT_EQ(stats.dropped_overflow, 7u);
  client->stop();
}

TEST(LinkClient, StaleFramesAreDiscarded)
{
  FakeServer server;
  auto client = make_client(server.port());
  ChannelOptions ch;
  ch.name = "camera";
  ch.max_age = milliseconds(50);
  const auto id = client->add_channel(ch);
  client->start();
  ASSERT_TRUE(server.accept());
  auto d = imu_sample(1);
  client->publish(id, d);
  std::this_thread::sleep_for(milliseconds(120));
  server.handshake();
  EXPECT_FALSE(server.read_until(MessageType::kData, milliseconds(200)).has_value());
  EXPECT_TRUE(wait_for([&] {return client->channel_stats()[0].dropped_stale == 1;}));
  client->stop();
}

TEST(LinkClient, HeartbeatEchoProducesRttAndSilentServerTriggersReconnect)
{
  FakeServer server;
  auto cfg = fast_config();
  cfg.liveness_timeout = milliseconds(400);
  auto client = make_client(server.port(), cfg);
  ChannelOptions ch;
  ch.name = "imu";
  client->add_channel(ch);
  client->start();
  ASSERT_TRUE(server.accept());
  server.handshake();

  auto hb = server.read_until(MessageType::kHeartbeat);
  ASSERT_TRUE(hb.has_value());
  ml::v1::Heartbeat in;
  ASSERT_TRUE(ml::protocol::decode_payload(*hb, in));
  ml::v1::Heartbeat echo;
  echo.set_sent_time_ns(1);
  echo.set_echo_time_ns(in.sent_time_ns());
  server.send(MessageType::kHeartbeat, echo);
  ASSERT_TRUE(wait_for([&] {return client->link_stats().rtt_ms >= 0.0;}));

  // Now go silent: the client must detect the dead link and reconnect.
  ASSERT_TRUE(server.accept(milliseconds(3000)));
  EXPECT_GE(client->link_stats().connect_attempts, 2u);
  client->stop();
}

TEST(LinkClient, KeepsRetryingWhileServerIsDown)
{
  uint16_t port = 0;
  {
    FakeServer probe;  // grab a free port, then release it
    port = probe.port();
  }
  auto client = make_client(port);
  ChannelOptions ch;
  ch.name = "imu";
  client->add_channel(ch);
  client->start();
  ASSERT_TRUE(wait_for([&] {return client->link_stats().connect_attempts >= 3;}));
  EXPECT_NE(client->state(), LinkState::kConnected);
  EXPECT_FALSE(client->link_stats().last_error.empty());
  client->stop();
}

TEST(LinkClient, PublishAfterStopIsRejected)
{
  auto client = make_client(1);
  ChannelOptions ch;
  ch.name = "imu";
  const auto id = client->add_channel(ch);
  auto d = imu_sample(1);
  EXPECT_EQ(client->publish(id, d).result, ml::client::PublishResult::kRejectedNotRunning);
  client->start();
  EXPECT_EQ(
    client->publish(99, d).result, ml::client::PublishResult::kRejectedInvalidChannel);
  client->stop();
  EXPECT_EQ(client->publish(id, d).result, ml::client::PublishResult::kRejectedNotRunning);
}

TEST(LinkClient, LargeFramesAreNotFragmentedUnlessServerSupportsIt)
{
  FakeServer server;
  auto cfg = fast_config();
  cfg.fragment_size = 1024;
  auto client = make_client(server.port(), cfg);
  ChannelOptions ch;
  ch.name = "lidar";
  client->add_channel(ch);
  client->start();
  ASSERT_TRUE(server.accept());
  server.handshake(false, /*fragments=*/ false);
  ASSERT_TRUE(wait_for([&] {return client->state() == LinkState::kConnected;}));
  ml::v1::SensorData d;
  d.mutable_point_cloud()->set_points(std::string(10000, 'x'));
  client->publish(0, d);
  auto f = server.read_until(MessageType::kData);
  ASSERT_TRUE(f.has_value());  // one whole DATA frame, no FRAGMENTs
  client->stop();
}

TEST(LinkClient, HighPriorityFrameOvertakesLargeFrameInProgress)
{
  // The fake server reads nothing for a while, with tiny socket buffers: the
  // 2 MB LiDAR frame can only be partly sent. A GNSS fix published meanwhile
  // must be interleaved between fragments, not wait for the whole frame.
  FakeServer server(4096);
  auto cfg = fast_config();
  cfg.fragment_size = 4096;
  cfg.max_unsent_bytes = 8192;
  auto client = make_client(server.port(), cfg);
  ChannelOptions lidar;
  lidar.name = "lidar";
  lidar.priority = 0;
  ChannelOptions gnss;
  gnss.name = "gnss";
  gnss.priority = 10;
  gnss.reliability = Reliability::kReliable;
  const auto lidar_id = client->add_channel(lidar);
  const auto gnss_id = client->add_channel(gnss);
  client->start();
  ASSERT_TRUE(server.accept());
  server.handshake(false, /*fragments=*/ true);
  ASSERT_TRUE(wait_for([&] {return client->state() == LinkState::kConnected;}));

  const std::string cloud(2 * 1024 * 1024, '\x42');
  ml::v1::SensorData big;
  big.mutable_point_cloud()->set_points(cloud);
  const auto big_seq = client->publish(lidar_id, big).sequence;
  std::this_thread::sleep_for(milliseconds(200));  // transfer stalls mid-frame
  auto fix = imu_sample(1.0);
  const auto fix_seq = client->publish(gnss_id, fix).sequence;

  // Drain everything; reassemble the LiDAR frame and note where GNSS landed.
  std::vector<uint8_t> reassembled;
  int position = 0;
  int gnss_position = -1;
  int lidar_done_position = -1;
  uint32_t total = 0;
  while (lidar_done_position < 0 || gnss_position < 0) {
    auto f = server.read_frame(milliseconds(5000));
    ASSERT_TRUE(f.has_value()) << "stream ended early";
    ++position;
    if (f->header.type == MessageType::kData && f->header.sequence == fix_seq) {
      gnss_position = position;
      EXPECT_TRUE(f->header.ack_required());
    } else if (f->header.type == MessageType::kFragment) {
      ASSERT_EQ(f->header.sequence, big_seq);
      ml::protocol::FragmentHeader fh;
      ASSERT_TRUE(ml::protocol::parse_fragment(*f, fh));
      ASSERT_EQ(fh.offset, reassembled.size()) << "fragments must arrive in order";
      total = fh.total_size;
      reassembled.insert(
        reassembled.end(), f->payload.begin() + ml::protocol::FragmentHeader::kSize,
        f->payload.end());
      if (reassembled.size() == total) {
        lidar_done_position = position;
      }
    }
  }
  EXPECT_LT(gnss_position, lidar_done_position) << "GNSS waited for the whole LiDAR frame";
  ml::v1::SensorData decoded;
  ASSERT_TRUE(decoded.ParseFromArray(reassembled.data(), static_cast<int>(reassembled.size())));
  EXPECT_EQ(decoded.point_cloud().points(), cloud);
  client->stop();
}

TEST(LinkClient, HungServerIsDetectedEvenWhileStreamingData)
{
  // Write progress counts as liveness only while the peer keeps accepting
  // bytes. A server that stops reading fills its tiny receive buffer, writes
  // stall, and the liveness timeout must still fire.
  FakeServer server(4096);
  auto cfg = fast_config();
  cfg.liveness_timeout = milliseconds(800);
  cfg.heartbeat_interval = milliseconds(200);
  auto client = make_client(server.port(), cfg);
  ChannelOptions ch;
  ch.name = "lidar";
  ch.queue_depth = 4;
  client->add_channel(ch);
  client->start();
  ASSERT_TRUE(server.accept());
  server.handshake();
  ASSERT_TRUE(wait_for([&] {return client->state() == LinkState::kConnected;}));

  std::atomic<bool> streaming{true};
  std::thread producer([&] {
      while (streaming) {
        ml::v1::SensorData d;
        d.mutable_point_cloud()->set_points(std::string(64 * 1024, 'p'));
        client->publish(0, d);
        std::this_thread::sleep_for(milliseconds(20));
      }
    });
  // The fake server never reads again and never echoes heartbeats.
  EXPECT_TRUE(
    wait_for(
      [&] {
        return client->link_stats().last_error.find("liveness") != std::string::npos;
      }, milliseconds(5000)));
  streaming = false;
  producer.join();
  client->stop();
}
