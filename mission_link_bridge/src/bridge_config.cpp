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

#include "mission_link_bridge/bridge_config.hpp"

#include <algorithm>
#include <cctype>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "rcl_interfaces/msg/parameter_descriptor.hpp"

namespace mission_link::bridge
{
namespace
{

using std::chrono::milliseconds;

rcl_interfaces::msg::ParameterDescriptor describe(const std::string & text)
{
  rcl_interfaces::msg::ParameterDescriptor d;
  d.description = text;
  d.read_only = true;  // the link is configured once at start-up
  return d;
}

[[noreturn]] void fail(const std::string & param, const std::string & why)
{
  throw std::invalid_argument("parameter '" + param + "': " + why);
}

int64_t positive_ms(
  rclcpp::Node & node, const std::string & name, int64_t def,
  const std::string & text)
{
  const int64_t v = node.declare_parameter<int64_t>(name, def, describe(text));
  if (v <= 0) {
    fail(name, "must be > 0 ms");
  }
  return v;
}

bool is_valid_ros_type(const std::string & type)
{
  // pkg/msg/Type
  const auto first = type.find('/');
  const auto last = type.rfind('/');
  return first != std::string::npos && last != first && first > 0 && last + 1 < type.size() &&
         type.substr(first, last - first + 1) == "/msg/";
}

ChannelSpec load_channel(rclcpp::Node & node, const std::string & name)
{
  ChannelSpec spec;
  spec.name = name;
  const std::string p = name + ".";

  spec.topic = node.declare_parameter<std::string>(
    p + "topic", "", describe("ROS topic to bridge"));
  if (spec.topic.empty()) {
    fail(p + "topic", "required for every entry in 'channels'");
  }
  spec.type = node.declare_parameter<std::string>(
    p + "type", kAutoType,
    describe("ROS message type, e.g. sensor_msgs/msg/Imu, or 'auto' to detect from the graph"));
  if (spec.type != kAutoType && !is_valid_ros_type(spec.type)) {
    fail(p + "type", "'" + spec.type + "' is not of the form <package>/msg/<Type> or 'auto'");
  }

  const auto reliability = node.declare_parameter<std::string>(
    p + "reliability", "best_effort",
    describe("best_effort (latest wins, may drop) | reliable (ACKed, retransmitted)"));
  if (reliability == "reliable") {
    spec.reliability = client::Reliability::kReliable;
  } else if (reliability == "best_effort") {
    spec.reliability = client::Reliability::kBestEffort;
  } else {
    fail(p + "reliability", "must be 'reliable' or 'best_effort'");
  }

  spec.priority = static_cast<int>(node.declare_parameter<int64_t>(
    p + "priority", 0, describe("Scheduling priority; higher is sent first")));

  const int64_t depth = node.declare_parameter<int64_t>(
    p + "queue_depth", 10, describe("Bounded send queue length (oldest dropped when full)"));
  if (depth < 1 || depth > 100000) {
    fail(p + "queue_depth", "must be within 1..100000");
  }
  spec.queue_depth = static_cast<std::size_t>(depth);

  const int64_t max_age = node.declare_parameter<int64_t>(
    p + "max_age_ms", 0, describe("Discard queued data older than this (0 = never)"));
  if (max_age < 0) {
    fail(p + "max_age_ms", "must be >= 0");
  }
  spec.max_age = milliseconds(max_age);

  spec.max_rate_hz = node.declare_parameter<double>(
    p + "max_rate_hz", 0.0, describe("Forward at most this many messages/s (0 = all)"));
  if (spec.max_rate_hz < 0.0) {
    fail(p + "max_rate_hz", "must be >= 0");
  }

  spec.qos_profile = node.declare_parameter<std::string>(
    p + "qos", "auto",
    describe(
      "auto (match the publishers' reliability) | sensor_data | reliable | system_default"));
  if (spec.qos_profile != "auto" && spec.qos_profile != "sensor_data" &&
    spec.qos_profile != "reliable" && spec.qos_profile != "system_default")
  {
    fail(p + "qos", "must be auto, sensor_data, reliable or system_default");
  }
  const int64_t qos_depth = node.declare_parameter<int64_t>(
    p + "qos_depth", 10, describe("Subscription history depth"));
  if (qos_depth < 1 || qos_depth > 10000) {
    fail(p + "qos_depth", "must be within 1..10000");
  }
  spec.qos_depth = static_cast<int>(qos_depth);

  const auto encoding = node.declare_parameter<std::string>(
    p + "encoding", "native",
    describe("native (typed conversion) | raw (forward CDR bytes unchanged)"));
  if (encoding != "native" && encoding != "raw") {
    fail(p + "encoding", "must be 'native' or 'raw'");
  }
  spec.force_raw = encoding == "raw";
  return spec;
}

}  // namespace

BridgeConfig declare_and_load_config(rclcpp::Node & node)
{
  BridgeConfig cfg;

  cfg.link.robot_id = node.declare_parameter<std::string>(
    "robot_id", "robot", describe("Unique robot identifier sent to the server"));
  const bool id_ok = !cfg.link.robot_id.empty() && cfg.link.robot_id.size() <= 128 &&
    std::all_of(
    cfg.link.robot_id.begin(), cfg.link.robot_id.end(), [](unsigned char c) {
      return std::isalnum(c) || c == '_' || c == '-' || c == '.' || c == '/';
    });
  if (!id_ok) {
    fail("robot_id", "must be 1-128 characters of [A-Za-z0-9_./-]");
  }

  cfg.protocol = node.declare_parameter<std::string>(
    "server.protocol", "tcp", describe("Transport protocol (currently: tcp)"));
  if (cfg.protocol != "tcp") {
    fail("server.protocol", "unsupported transport '" + cfg.protocol + "' (supported: tcp)");
  }
  cfg.host = node.declare_parameter<std::string>(
    "server.host", "127.0.0.1", describe("Mission Planner server host name or IP"));
  if (cfg.host.empty()) {
    fail("server.host", "must not be empty");
  }
  const int64_t port = node.declare_parameter<int64_t>(
    "server.port", 9750, describe("Mission Planner server TCP port"));
  if (port < 1 || port > 65535) {
    fail("server.port", "must be within 1..65535");
  }
  cfg.port = static_cast<uint16_t>(port);
  cfg.link.connect_timeout = milliseconds(
    positive_ms(node, "server.connect_timeout_ms", 2000, "TCP connect timeout"));

  cfg.link.handshake_timeout = milliseconds(
    positive_ms(node, "link.handshake_timeout_ms", 3000, "HELLO/HELLO_ACK timeout"));
  cfg.link.heartbeat_interval = milliseconds(
    positive_ms(node, "link.heartbeat_interval_ms", 1000, "Heartbeat period"));
  cfg.link.liveness_timeout = milliseconds(
    positive_ms(
      node, "link.liveness_timeout_ms", 3500,
      "Reconnect if nothing is received from the server for this long"));
  cfg.link.ack_timeout = milliseconds(
    positive_ms(node, "link.ack_timeout_ms", 2000, "Retransmit un-ACKed reliable data after"));
  cfg.link.shutdown_flush_timeout = milliseconds(
    positive_ms(node, "link.shutdown_flush_ms", 1000, "Max time to flush queues on shutdown"));
  cfg.link.backoff.initial = milliseconds(
    positive_ms(node, "link.backoff_initial_ms", 250, "First reconnect delay"));
  cfg.link.backoff.max = milliseconds(
    positive_ms(node, "link.backoff_max_ms", 5000, "Maximum reconnect delay"));
  const int64_t max_unacked = node.declare_parameter<int64_t>(
    "link.max_unacked", 1024, describe("Reliable frames in flight before back-pressure"));
  if (max_unacked < 1) {
    fail("link.max_unacked", "must be >= 1");
  }
  cfg.link.max_unacked = static_cast<std::size_t>(max_unacked);
  const int64_t max_payload = node.declare_parameter<int64_t>(
    "link.max_payload_bytes", 16 * 1024 * 1024, describe("Largest allowed frame payload"));
  if (max_payload < 1024 || max_payload > 256LL * 1024 * 1024) {
    fail("link.max_payload_bytes", "must be within 1 KiB..256 MiB");
  }
  cfg.link.max_payload_size = static_cast<uint32_t>(max_payload);
  const int64_t max_unsent = node.declare_parameter<int64_t>(
    "link.max_unsent_bytes", 16 * 1024,
    describe(
      "Max bytes queued in the kernel below the priority scheduler (0 = unlimited). "
      "Small values minimise head-of-line blocking on slow links"));
  if (max_unsent < 0 || max_unsent > 64LL * 1024 * 1024) {
    fail("link.max_unsent_bytes", "must be within 0..64 MiB");
  }
  cfg.link.max_unsent_bytes = static_cast<std::size_t>(max_unsent);
  const int64_t fragment = node.declare_parameter<int64_t>(
    "link.fragment_bytes", 16 * 1024,
    describe(
      "Split larger frames into fragments so higher-priority data can overtake them "
      "(0 = never fragment)"));
  if (fragment != 0 && (fragment < 512 || fragment > 16LL * 1024 * 1024)) {
    fail("link.fragment_bytes", "must be 0 or within 512 B..16 MiB");
  }
  cfg.link.fragment_size = static_cast<std::size_t>(fragment);

  cfg.tcp.no_delay = node.declare_parameter<bool>(
    "tcp.no_delay", true, describe("Disable Nagle's algorithm (lower latency)"));
  cfg.tcp.keepalive = node.declare_parameter<bool>(
    "tcp.keepalive", true, describe("Enable TCP keep-alive probes"));
  cfg.tcp.user_timeout_ms = static_cast<int>(node.declare_parameter<int64_t>(
    "tcp.user_timeout_ms", 10000, describe("Linux TCP_USER_TIMEOUT (0 = kernel default)")));
  cfg.tcp.send_buffer_bytes = static_cast<int>(node.declare_parameter<int64_t>(
    "tcp.send_buffer_bytes", 0, describe("SO_SNDBUF (0 = kernel default)")));
  // The kernel must wake us exactly when the backlog drains below our limit.
  cfg.tcp.notsent_lowat_bytes = static_cast<int>(cfg.link.max_unsent_bytes);

  if (auto st = cfg.link.validate(); !st) {
    throw std::invalid_argument("invalid link configuration: " + st.message());
  }

  const int64_t tx_period = node.declare_parameter<int64_t>(
    "log.tx_period_ms", 1000,
    describe("Per-channel period of 'TX' log lines (0 = disabled)"));
  if (tx_period < 0) {
    fail("log.tx_period_ms", "must be >= 0");
  }
  cfg.tx_log_period = milliseconds(tx_period);
  cfg.stats_period_s = node.declare_parameter<double>(
    "log.stats_period_s", 5.0, describe("Statistics table period in seconds (0 = disabled)"));
  if (cfg.stats_period_s < 0.0) {
    fail("log.stats_period_s", "must be >= 0");
  }

  const auto names = node.declare_parameter<std::vector<std::string>>(
    "channels", std::vector<std::string>{},
    describe("Names of the channels to bridge; each needs a <name>.topic parameter"));
  if (names.empty()) {
    fail("channels", "at least one channel must be configured");
  }
  std::set<std::string> seen_names;
  std::set<std::string> seen_topics;
  for (const auto & name : names) {
    if (name.empty() || !seen_names.insert(name).second) {
      fail("channels", "channel names must be non-empty and unique ('" + name + "')");
    }
    auto spec = load_channel(node, name);
    if (!seen_topics.insert(spec.topic).second) {
      fail(name + ".topic", "topic '" + spec.topic + "' is bridged by more than one channel");
    }
    cfg.channels.push_back(std::move(spec));
  }
  return cfg;
}

rclcpp::QoS make_subscription_qos(
  const ChannelSpec & spec, const std::vector<rclcpp::TopicEndpointInfo> & publishers)
{
  const auto depth = static_cast<std::size_t>(spec.qos_depth);
  if (spec.qos_profile == "auto") {
    // Reliable only if every current publisher offers reliable delivery
    // (e.g. ros2 bag play, most drivers); otherwise best-effort, which is
    // compatible with any publisher.
    const bool all_reliable = !publishers.empty() &&
      std::all_of(
      publishers.begin(), publishers.end(), [](const rclcpp::TopicEndpointInfo & info) {
        return info.qos_profile().reliability() == rclcpp::ReliabilityPolicy::Reliable;
      });
    auto qos = rclcpp::QoS(rclcpp::KeepLast(depth));
    return all_reliable ? qos.reliable() : qos.best_effort();
  }
  if (spec.qos_profile == "reliable") {
    return rclcpp::QoS(rclcpp::KeepLast(depth)).reliable();
  }
  if (spec.qos_profile == "system_default") {
    return rclcpp::QoS(rclcpp::KeepLast(depth));
  }
  return rclcpp::QoS(rclcpp::KeepLast(depth)).best_effort();
}

}  // namespace mission_link::bridge
