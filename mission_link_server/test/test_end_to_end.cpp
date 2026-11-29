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

// End-to-end tests: the real LinkClient talking to the real MissionServer
// over loopback TCP, plus raw-socket clients for adversarial input.

#include <gtest/gtest.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "mission_link_core/client/link_client.hpp"
#include "mission_link_core/protocol/codec.hpp"
#include "mission_link_core/transport/tcp_transport.hpp"
#include "mission_link_server/mission_server.hpp"

namespace ml = mission_link;
using ml::client::ChannelOptions;
using ml::client::LinkClient;
using ml::client::LinkClientConfig;
using ml::client::LinkState;
using ml::client::Reliability;
using ml::protocol::MessageType;
using std::chrono::milliseconds;

namespace
{

template<typename Pred>
bool wait_for(Pred pred, milliseconds timeout = milliseconds(5000))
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

class RecordingObserver : public ml::server::ServerObserver
{
public:
  void on_session_opened(const ml::server::SessionInfo & s, bool resumed) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++sessions_opened;
    resumed_count += resumed ? 1 : 0;
    robots.insert(s.robot_id);
  }
  void on_session_closed(const ml::server::SessionInfo &, const std::string &) override
  {
    ++sessions_closed;
  }
  void on_data(const ml::server::DataEvent & ev) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const std::string topic = ev.channel ? ev.channel->topic() : "?";
    per_topic[ev.session.robot_id + topic]++;
    sequences.push_back(ev.sequence);
    if (ev.data.has_point_cloud()) {
      last_cloud_bytes = ev.data.point_cloud().points().size();
    }
    ++total;
  }
  void on_duplicate(const ml::server::SessionInfo &, uint32_t, uint64_t) override
  {
    ++duplicates;
  }

  int count(const std::string & key)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return per_topic[key];
  }
  std::vector<uint64_t> seqs()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return sequences;
  }

  std::atomic<int> sessions_opened{0};
  std::atomic<int> sessions_closed{0};
  std::atomic<int> resumed_count{0};
  std::atomic<int> total{0};
  std::atomic<int> duplicates{0};
  std::atomic<std::size_t> last_cloud_bytes{0};
  std::set<std::string> robots;

private:
  std::mutex mutex_;
  std::map<std::string, int> per_topic;
  std::vector<uint64_t> sequences;
};

class ServerHarness
{
public:
  explicit ServerHarness(uint16_t port = 0, ml::server::ServerConfig cfg = {})
  {
    cfg.bind_address = "127.0.0.1";
    cfg.port = port;
    server_ = std::make_unique<ml::server::MissionServer>(cfg);
    server_->set_observer(&observer);
    const auto st = server_->start();
    EXPECT_TRUE(st.is_ok()) << st.message();
    thread_ = std::thread([this] {server_->run();});
  }
  ~ServerHarness() {shutdown();}

  void shutdown()
  {
    if (thread_.joinable()) {
      server_->stop();
      thread_.join();
    }
  }

  uint16_t port() const {return server_->port();}
  ml::server::MissionServer & server() {return *server_;}

  RecordingObserver observer;

private:
  std::unique_ptr<ml::server::MissionServer> server_;
  std::thread thread_;
};

std::unique_ptr<LinkClient> make_client(uint16_t port, const std::string & robot = "robot_1")
{
  LinkClientConfig c;
  c.robot_id = robot;
  c.connect_timeout = milliseconds(500);
  c.heartbeat_interval = milliseconds(200);
  c.liveness_timeout = milliseconds(2000);
  c.ack_timeout = milliseconds(500);
  c.backoff.initial = milliseconds(20);
  c.backoff.max = milliseconds(200);
  ml::transport::TcpTransportOptions opt;
  opt.host = "127.0.0.1";
  opt.port = port;
  return std::make_unique<LinkClient>(c, std::make_unique<ml::transport::TcpTransport>(opt));
}

ml::v1::SensorData gnss_sample(double lat)
{
  ml::v1::SensorData d;
  d.set_capture_time_ns(ml::wall_time_ns());
  auto * g = d.mutable_gnss();
  g->set_status(ml::v1::GnssFix::STATUS_FIX);
  g->set_latitude_deg(lat);
  g->set_longitude_deg(114.18);
  return d;
}

/// Minimal raw protocol client for adversarial tests.
class RawClient
{
public:
  explicit RawClient(uint16_t port)
  {
    fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(port);
    connected_ = ::connect(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) == 0;
  }
  ~RawClient() {::close(fd_);}

  bool connected() const {return connected_;}

  void send_bytes(const std::vector<uint8_t> & b)
  {
    ASSERT_EQ(::send(fd_, b.data(), b.size(), MSG_NOSIGNAL), static_cast<ssize_t>(b.size()));
  }

  void send(
    MessageType type, const google::protobuf::MessageLite & m, uint64_t seq = 0,
    uint16_t flags = 0)
  {
    send_bytes(*ml::protocol::encode_message(type, flags, seq, m));
  }

  void hello(const std::string & robot_id, uint64_t session_id)
  {
    ml::v1::Hello h;
    h.set_robot_id(robot_id);
    h.set_session_id(session_id);
    send(MessageType::kHello, h);
  }

  std::optional<ml::protocol::Frame> read_frame(milliseconds timeout = milliseconds(2000))
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (true) {
      if (auto f = decoder_.next()) {
        return f;
      }
      const auto left = std::chrono::duration_cast<milliseconds>(
        deadline - std::chrono::steady_clock::now()).count();
      if (left <= 0) {
        return std::nullopt;
      }
      pollfd p{fd_, POLLIN, 0};
      if (::poll(&p, 1, static_cast<int>(left)) <= 0) {
        continue;
      }
      uint8_t buf[4096];
      const ssize_t n = ::recv(fd_, buf, sizeof(buf), 0);
      if (n <= 0) {
        eof_ = true;
        return std::nullopt;
      }
      decoder_.feed(buf, static_cast<std::size_t>(n));
    }
  }

  /// True once the server has closed the connection.
  bool wait_closed(milliseconds timeout = milliseconds(3000))
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!eof_ && std::chrono::steady_clock::now() < deadline) {
      read_frame(milliseconds(50));
    }
    return eof_;
  }

private:
  int fd_{-1};
  bool connected_{false};
  bool eof_{false};
  ml::protocol::FrameDecoder decoder_;
};

}  // namespace

TEST(EndToEnd, DeliversAllChannelsAndAcknowledgesReliableData)
{
  ServerHarness h;
  auto client = make_client(h.port());
  ChannelOptions imu;
  imu.name = "imu";
  imu.topic = "/imu/data";
  imu.queue_depth = 200;
  ChannelOptions gnss;
  gnss.name = "gnss";
  gnss.topic = "/ublox_node/fix";
  gnss.reliability = Reliability::kReliable;
  gnss.queue_depth = 200;
  gnss.priority = 10;
  const auto imu_id = client->add_channel(imu);
  const auto gnss_id = client->add_channel(gnss);
  client->start();
  ASSERT_TRUE(wait_for([&] {return client->state() == LinkState::kConnected;}));

  for (int i = 0; i < 50; ++i) {
    auto a = gnss_sample(22.3 + i * 1e-5);
    ASSERT_TRUE(client->publish(gnss_id, a).accepted());
    ml::v1::SensorData b;
    b.mutable_imu()->mutable_linear_acceleration()->set_z(9.81);
    ASSERT_TRUE(client->publish(imu_id, b).accepted());
  }
  ASSERT_TRUE(wait_for([&] {return h.observer.total == 100;}));
  EXPECT_EQ(h.observer.count("robot_1/imu/data"), 50);
  EXPECT_EQ(h.observer.count("robot_1/ublox_node/fix"), 50);
  ASSERT_TRUE(wait_for([&] {return client->channel_stats()[gnss_id].acked == 50;}));
  EXPECT_EQ(client->link_stats().unacked, 0u);
  EXPECT_EQ(h.observer.duplicates, 0);
  // Heartbeats are echoed, so the client knows the round-trip time.
  EXPECT_TRUE(wait_for([&] {return client->link_stats().rtt_ms >= 0.0;}));
  client->stop();
  EXPECT_TRUE(wait_for([&] {return h.observer.sessions_closed == 1;}));
}

TEST(EndToEnd, ReliableDataSurvivesServerRestart)
{
  auto first = std::make_unique<ServerHarness>();
  const uint16_t port = first->port();
  auto client = make_client(port);
  ChannelOptions gnss;
  gnss.name = "gnss";
  gnss.topic = "/fix";
  gnss.reliability = Reliability::kReliable;
  gnss.queue_depth = 1000;
  const auto id = client->add_channel(gnss);
  client->start();
  ASSERT_TRUE(wait_for([&] {return client->state() == LinkState::kConnected;}));

  for (int i = 0; i < 20; ++i) {
    auto d = gnss_sample(i);
    client->publish(id, d);
  }
  ASSERT_TRUE(wait_for([&] {return client->channel_stats()[0].acked == 20;}));
  first.reset();  // server goes down

  ASSERT_TRUE(wait_for([&] {return client->state() != LinkState::kConnected;}));
  std::set<uint64_t> published_while_down;
  for (int i = 0; i < 30; ++i) {
    auto d = gnss_sample(100 + i);
    published_while_down.insert(client->publish(id, d).sequence);
  }

  ServerHarness second(port);  // server comes back on the same port
  ASSERT_TRUE(wait_for([&] {return second.observer.total == 30;}, milliseconds(8000)));
  const auto got = second.observer.seqs();
  EXPECT_EQ(std::set<uint64_t>(got.begin(), got.end()), published_while_down);
  ASSERT_TRUE(wait_for([&] {return client->link_stats().unacked == 0;}));
  EXPECT_EQ(client->channel_stats()[0].dropped_overflow, 0u);
  client->stop();
}

TEST(EndToEnd, DuplicateReliableFramesAreDeliveredOnceButAckedEveryTime)
{
  ServerHarness h;
  RawClient raw(h.port());
  ASSERT_TRUE(raw.connected());
  raw.hello("dup_robot", 77);
  auto ack = raw.read_frame();
  ASSERT_TRUE(ack && ack->header.type == MessageType::kHelloAck);

  const auto data = gnss_sample(1.0);
  for (int i = 0; i < 3; ++i) {
    raw.send(MessageType::kData, data, 500, ml::protocol::flags::kAckRequired);
  }
  int acks = 0;
  while (auto f = raw.read_frame(milliseconds(500))) {
    if (f->header.type == MessageType::kAck) {
      ml::v1::Ack a;
      ASSERT_TRUE(ml::protocol::decode_payload(*f, a));
      for (auto seq : a.sequences()) {
        EXPECT_EQ(seq, 500u);
        ++acks;
      }
    }
    if (acks == 3) {
      break;
    }
  }
  EXPECT_EQ(acks, 3);
  EXPECT_EQ(h.observer.total, 1);
  EXPECT_EQ(h.observer.duplicates, 2);
}

TEST(EndToEnd, DataBeforeHelloIsAProtocolViolation)
{
  ServerHarness h;
  RawClient raw(h.port());
  raw.send(MessageType::kData, gnss_sample(1.0), 1);
  EXPECT_TRUE(raw.wait_closed());
  EXPECT_EQ(h.server().stats().protocol_errors, 1u);
  EXPECT_EQ(h.observer.total, 0);
}

TEST(EndToEnd, InvalidRobotIdIsRejected)
{
  ServerHarness h;
  RawClient raw(h.port());
  raw.hello("bad robot id!", 5);
  auto f = raw.read_frame();
  ASSERT_TRUE(f.has_value());
  ASSERT_EQ(f->header.type, MessageType::kHelloAck);
  ml::v1::HelloAck ack;
  ASSERT_TRUE(ml::protocol::decode_payload(*f, ack));
  EXPECT_FALSE(ack.accepted());
  EXPECT_FALSE(ack.reason().empty());
  EXPECT_TRUE(raw.wait_closed());
}

TEST(EndToEnd, GarbageIsSkippedAndTheSessionStillWorks)
{
  ServerHarness h;
  RawClient raw(h.port());
  std::mt19937 rng(9);
  std::vector<uint8_t> noise(5000);
  for (auto & b : noise) {
    b = static_cast<uint8_t>(rng());
  }
  raw.send_bytes(noise);
  raw.hello("noisy_robot", 42);
  auto f = raw.read_frame();
  ASSERT_TRUE(f.has_value());
  EXPECT_EQ(f->header.type, MessageType::kHelloAck);
  raw.send(MessageType::kData, gnss_sample(2.0), 1);
  EXPECT_TRUE(wait_for([&] {return h.observer.total == 1;}));
}

TEST(EndToEnd, SilentRobotIsDroppedAfterClientTimeout)
{
  ml::server::ServerConfig cfg;
  cfg.client_timeout = milliseconds(300);
  ServerHarness h(0, cfg);
  RawClient raw(h.port());
  raw.hello("quiet_robot", 9);
  ASSERT_TRUE(raw.read_frame().has_value());
  EXPECT_TRUE(raw.wait_closed(milliseconds(2000)));
  EXPECT_TRUE(wait_for([&] {return h.observer.sessions_closed == 1;}));
}

TEST(EndToEnd, ServesManyRobotsConcurrently)
{
  ServerHarness h;
  constexpr int kRobots = 6;
  constexpr int kMessages = 200;
  std::vector<std::unique_ptr<LinkClient>> clients;
  for (int r = 0; r < kRobots; ++r) {
    clients.push_back(make_client(h.port(), "robot_" + std::to_string(r)));
    ChannelOptions ch;
    ch.name = "gnss";
    ch.topic = "/fix";
    ch.reliability = Reliability::kReliable;
    ch.queue_depth = kMessages;
    clients.back()->add_channel(ch);
    clients.back()->start();
  }
  std::vector<std::thread> publishers;
  for (auto & c : clients) {
    publishers.emplace_back(
      [&c] {
        wait_for([&] {return c->state() == LinkState::kConnected;});
        for (int i = 0; i < kMessages; ++i) {
          auto d = gnss_sample(i);
          c->publish(0, d);
        }
      });
  }
  for (auto & t : publishers) {
    t.join();
  }
  ASSERT_TRUE(wait_for([&] {return h.observer.total == kRobots * kMessages;}, milliseconds(10000)));
  for (int r = 0; r < kRobots; ++r) {
    EXPECT_EQ(h.observer.count("robot_" + std::to_string(r) + "/fix"), kMessages);
  }
  EXPECT_EQ(static_cast<int>(h.observer.robots.size()), kRobots);
  for (auto & c : clients) {
    c->stop();
  }
}

TEST(EndToEnd, LargePayloadsAreTransferredIntact)
{
  ServerHarness h;
  auto client = make_client(h.port());
  ChannelOptions lidar;
  lidar.name = "lidar";
  lidar.queue_depth = 4;
  client->add_channel(lidar);
  client->start();
  ASSERT_TRUE(wait_for([&] {return client->state() == LinkState::kConnected;}));
  ml::v1::SensorData d;
  auto * pc = d.mutable_point_cloud();
  pc->set_point_count(250000);
  pc->set_points(std::string(250000 * 16, '\x5a'));  // 4 MB frame -> ~245 fragments
  ASSERT_TRUE(client->publish(0, d).accepted());
  ASSERT_TRUE(wait_for([&] {return h.observer.total == 1;}));
  EXPECT_EQ(h.observer.last_cloud_bytes.load(), 250000u * 16u);
  EXPECT_EQ(h.server().stats().protocol_errors, 0u);
  client->stop();
}

TEST(EndToEnd, HelloAckAdvertisesFragmentsAndDedupWindow)
{
  ServerHarness h;
  RawClient raw(h.port());
  raw.hello("caps_robot", 11);
  auto f = raw.read_frame();
  ASSERT_TRUE(f.has_value());
  ml::v1::HelloAck ack;
  ASSERT_TRUE(ml::protocol::decode_payload(*f, ack));
  EXPECT_TRUE(ack.supports_fragments());
  EXPECT_EQ(ack.dedup_window(), 65536u);
}

TEST(EndToEnd, FragmentThatDoesNotStartAtZeroIsAProtocolViolation)
{
  ServerHarness h;
  RawClient raw(h.port());
  raw.hello("frag_robot", 12);
  ASSERT_TRUE(raw.read_frame().has_value());
  const auto data = *ml::protocol::encode_message(MessageType::kData, 0, 5, gnss_sample(1.0));
  raw.send_bytes(ml::protocol::encode_fragment(data, 4, 8));  // skips bytes 0..3
  EXPECT_TRUE(raw.wait_closed());
  EXPECT_EQ(h.server().stats().protocol_errors, 1u);
  EXPECT_EQ(h.observer.total, 0);
}

TEST(EndToEnd, FragmentsFromRawClientAreReassembledAndAcked)
{
  ServerHarness h;
  RawClient raw(h.port());
  raw.hello("frag_robot", 13);
  ASSERT_TRUE(raw.read_frame().has_value());
  const auto data = *ml::protocol::encode_message(
    MessageType::kData, ml::protocol::flags::kAckRequired, 9, gnss_sample(22.3));
  const auto total = static_cast<uint32_t>(data.size() - ml::protocol::kHeaderSize);
  for (uint32_t off = 0; off < total; off += 7) {
    raw.send_bytes(ml::protocol::encode_fragment(data, off, std::min<uint32_t>(7, total - off)));
  }
  auto ack = raw.read_frame();
  ASSERT_TRUE(ack.has_value());
  EXPECT_EQ(ack->header.type, MessageType::kAck);
  EXPECT_TRUE(wait_for([&] {return h.observer.total == 1;}));
}
