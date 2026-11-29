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

#include "mission_link_bridge/sensor_bridge_node.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "mission_link_bridge/rate_limiter.hpp"
#include "mission_link_core/protocol/codec.hpp"
#include "mission_link_core/transport/tcp_transport.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace mission_link::bridge
{
namespace
{

using std::chrono::milliseconds;
using std::chrono::steady_clock;

int64_t steady_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    steady_clock::now().time_since_epoch()).count();
}

/// Returns true at most once per `period_ns` across threads.
bool throttle(std::atomic<int64_t> & last_ns, int64_t period_ns)
{
  const int64_t now = steady_ns();
  int64_t last = last_ns.load(std::memory_order_relaxed);
  if (last != 0 && now - last < period_ns) {
    return false;
  }
  return last_ns.compare_exchange_strong(last, now, std::memory_order_relaxed);
}

}  // namespace

// ---------------------------------------------------------------------------
// Per-channel runtime state: the ChannelSink adapters deliver into.
// ---------------------------------------------------------------------------

class SensorBridgeNode::ChannelRuntime final : public ChannelSink
{
public:
  ChannelRuntime(
    ChannelSpec spec, client::ChannelId id, std::shared_ptr<client::LinkClient> link,
    rclcpp::Logger logger, std::chrono::milliseconds tx_log_period)
  : spec_(std::move(spec)), id_(id), link_(std::move(link)), logger_(std::move(logger)),
    tx_log_period_ns_(std::chrono::duration_cast<std::chrono::nanoseconds>(tx_log_period).count()),
    limiter_(spec_.max_rate_hz) {}

  bool admit() override
  {
    received_.fetch_add(1, std::memory_order_relaxed);
    if (!limiter_.allow(steady_ns())) {
      rate_limited_.fetch_add(1, std::memory_order_relaxed);
      return false;
    }
    return true;
  }

  void deliver(v1::SensorData && data) override
  {
    const auto outcome = link_->publish(id_, data);
    if (!outcome.accepted()) {
      publish_failures_.fetch_add(1, std::memory_order_relaxed);
      if (throttle(last_error_log_ns_, 5'000'000'000LL)) {
        RCLCPP_WARN(
          logger_, "[%s] message not sent: %s", spec_.name.c_str(),
          client::to_string(outcome.result));
      }
      return;
    }
    if (tx_log_period_ns_ > 0 && throttle(last_tx_log_ns_, tx_log_period_ns_)) {
      RCLCPP_INFO(
        logger_, "TX #%-7" PRIu64 " %-22s %-10s %8zu B%s | %s", outcome.sequence,
        spec_.topic.c_str(), protocol::payload_name(data), outcome.frame_bytes,
        outcome.result == client::PublishResult::kQueuedDroppedOldest ? " (q-drop)" : "",
        protocol::describe(data).c_str());
    }
  }

  void reject(const std::string & reason) override
  {
    conversion_errors_.fetch_add(1, std::memory_order_relaxed);
    if (throttle(last_error_log_ns_, 5'000'000'000LL)) {
      RCLCPP_WARN(
        logger_, "[%s] invalid message on %s dropped: %s", spec_.name.c_str(),
        spec_.topic.c_str(), reason.c_str());
    }
  }

  const ChannelSpec & spec() const {return spec_;}
  client::ChannelId id() const {return id_;}

  ChannelSpec spec_;
  client::ChannelId id_;
  std::string resolved_type;
  std::string resolved_topic;
  bool failed{false};
  rclcpp::CallbackGroup::SharedPtr callback_group;
  std::unique_ptr<TopicAdapter> adapter;
  rclcpp::SubscriptionBase::SharedPtr subscription;

  std::atomic<uint64_t> received_{0};
  std::atomic<uint64_t> rate_limited_{0};
  std::atomic<uint64_t> conversion_errors_{0};
  std::atomic<uint64_t> publish_failures_{0};

private:
  // No reference back to the node: callbacks may outlive it briefly.
  std::shared_ptr<client::LinkClient> link_;
  rclcpp::Logger logger_;
  int64_t tx_log_period_ns_;
  RateLimiter limiter_;
  std::atomic<int64_t> last_tx_log_ns_{0};
  std::atomic<int64_t> last_error_log_ns_{0};
};

// ---------------------------------------------------------------------------
// Node
// ---------------------------------------------------------------------------

SensorBridgeNode::SensorBridgeNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("mission_link_bridge", options),
  registry_(make_default_registry())
{
  config_ = declare_and_load_config(*this);

  // --- transmission layer (owns all networking) ---------------------------
  transport::TcpTransportOptions tcp;
  tcp.host = config_.host;
  tcp.port = config_.port;
  tcp.tuning = config_.tcp;
  auto logger = get_logger();
  link_ = std::make_shared<client::LinkClient>(
    config_.link, std::make_unique<transport::TcpTransport>(tcp),
    [logger](LogLevel level, const std::string & msg) {
      switch (level) {
        case LogLevel::kDebug: RCLCPP_DEBUG(logger, "%s", msg.c_str()); break;
        case LogLevel::kInfo: RCLCPP_INFO(logger, "%s", msg.c_str()); break;
        case LogLevel::kWarn: RCLCPP_WARN(logger, "%s", msg.c_str()); break;
        case LogLevel::kError: RCLCPP_ERROR(logger, "%s", msg.c_str()); break;
      }
    });

  for (const auto & spec : config_.channels) {
    client::ChannelOptions opt;
    opt.name = spec.name;
    opt.topic = spec.topic;
    opt.ros_type = spec.type;
    opt.reliability = spec.reliability;
    opt.priority = spec.priority;
    opt.queue_depth = spec.queue_depth;
    opt.max_age = spec.max_age;
    const auto id = link_->add_channel(opt);
    auto rt = std::make_shared<ChannelRuntime>(
      spec, id, link_, get_logger(), config_.tx_log_period);
    rt->resolved_topic = get_node_topics_interface()->resolve_topic_name(spec.topic);
    rt->callback_group = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    channels_.push_back(std::move(rt));
  }
  last_snapshot_.resize(channels_.size());

  link_->start();

  // --- subscriptions --------------------------------------------------------
  // Channels with an explicit type and a fixed QoS subscribe immediately.
  // Type or QoS "auto" needs to see a publisher first; resolve_pending_channels()
  // polls the graph once per second until then.
  for (auto & ch : channels_) {
    if (ch->spec().type != kAutoType && ch->spec().qos_profile != "auto") {
      subscribe_channel(ch, ch->spec().type, true);
    } else {
      RCLCPP_INFO(
        get_logger(), "[%s] waiting for a publisher on %s (auto-detecting %s)",
        ch->spec().name.c_str(), ch->resolved_topic.c_str(),
        ch->spec().type == kAutoType ? "type + QoS" : "QoS");
    }
  }
  resolve_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {resolve_pending_channels();});
  resolve_pending_channels();

  if (config_.stats_period_s > 0.0) {
    last_report_ = steady_clock::now();
    stats_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(config_.stats_period_s)),
      [this] {report_statistics();});
  }

  diagnostics_ = std::make_unique<diagnostic_updater::Updater>(this);
  diagnostics_->setHardwareID(config_.link.robot_id);
  diagnostics_->add("Mission link", this, &SensorBridgeNode::produce_diagnostics);

  RCLCPP_INFO(
    get_logger(), "Bridging %zu channel(s) for robot '%s' to tcp://%s:%u",
    channels_.size(), config_.link.robot_id.c_str(), config_.host.c_str(), config_.port);
}

SensorBridgeNode::~SensorBridgeNode()
{
  // Stop producing before tearing down the link so it can flush cleanly.
  resolve_timer_.reset();
  stats_timer_.reset();
  diagnostics_.reset();
  for (auto & ch : channels_) {
    ch->subscription.reset();
  }
  if (link_) {
    link_->stop();
  }
}

client::LinkState SensorBridgeNode::link_state() const {return link_->state();}

void SensorBridgeNode::subscribe_channel(
  const std::shared_ptr<ChannelRuntime> & channel, const std::string & ros_type,
  bool at_startup)
{
  ChannelRuntime & ch = *channel;
  const ChannelSpec & spec = ch.spec();
  try {
    const bool native = !spec.force_raw && registry_.supports(ros_type);
    ch.adapter = native ? registry_.create(ros_type, *this, spec.name + ".") :
      std::make_unique<GenericAdapter>();
    SubscriptionContext ctx;
    ctx.topic = spec.topic;
    ctx.ros_type = ros_type;
    ctx.qos = make_subscription_qos(spec, get_publishers_info_by_topic(ch.resolved_topic));
    ctx.callback_group = ch.callback_group;
    ctx.sink = channel;
    ch.subscription = ch.adapter->subscribe(*this, ctx);
    ch.resolved_type = ros_type;
    char rate_note[48] = "";
    if (spec.max_rate_hz > 0.0) {
      std::snprintf(rate_note, sizeof(rate_note), ", max %.1f Hz", spec.max_rate_hz);
    }
    RCLCPP_INFO(
      get_logger(), "[%s] subscribed %s [%s] (%s QoS) -> %s adapter, %s, prio %d, queue %zu%s",
      spec.name.c_str(), ch.resolved_topic.c_str(), ros_type.c_str(),
      ctx.qos.reliability() == rclcpp::ReliabilityPolicy::Reliable ? "reliable" : "best-effort",
      native ? "native" : "raw-CDR", client::to_string(spec.reliability), spec.priority,
      spec.queue_depth, rate_note);
  } catch (const std::invalid_argument & e) {
    if (at_startup) {
      throw;  // configuration error (bad adapter parameter): fail fast
    }
    // Resolved later (publisher appeared at runtime): never take the whole
    // bridge down; disable just this channel, loudly.
    ch.failed = true;
    ch.adapter.reset();
    RCLCPP_ERROR(
      get_logger(), "[%s] configuration error, channel disabled: %s", spec.name.c_str(),
      e.what());
  } catch (const std::exception & e) {
    ch.failed = true;
    ch.adapter.reset();
    RCLCPP_ERROR(
      get_logger(), "[%s] cannot subscribe to %s [%s]: %s. Channel disabled; other channels "
      "continue.", spec.name.c_str(), spec.topic.c_str(), ros_type.c_str(), e.what());
  }
}

void SensorBridgeNode::resolve_pending_channels()
{
  bool pending = false;
  std::map<std::string, std::vector<std::string>> graph;
  for (auto & ch : channels_) {
    if (ch->subscription || ch->failed) {
      continue;
    }
    if (graph.empty()) {
      graph = get_topic_names_and_types();
    }
    auto it = graph.find(ch->resolved_topic);
    if (it == graph.end() || it->second.empty() ||
      count_publishers(ch->resolved_topic) == 0)
    {
      pending = true;
      continue;
    }
    std::string type = ch->spec().type;
    if (type == kAutoType) {
      type = it->second.front();
      if (it->second.size() > 1) {
        RCLCPP_WARN(
          get_logger(), "[%s] %s has multiple types; using %s", ch->spec().name.c_str(),
          ch->resolved_topic.c_str(), type.c_str());
      }
    } else if (std::find(it->second.begin(), it->second.end(), type) == it->second.end()) {
      RCLCPP_WARN(
        get_logger(), "[%s] configured type %s does not match %s's type %s; subscribing anyway",
        ch->spec().name.c_str(), type.c_str(), ch->resolved_topic.c_str(),
        it->second.front().c_str());
    }
    subscribe_channel(ch, type, false);
  }
  if (!pending && resolve_timer_) {
    resolve_timer_->cancel();
  }
}

void SensorBridgeNode::report_statistics()
{
  const auto now = steady_clock::now();
  const double dt = std::max(1e-3, std::chrono::duration<double>(now - last_report_).count());
  last_report_ = now;

  const auto link = link_->link_stats();
  const auto stats = link_->channel_stats();
  char line[256];
  std::ostringstream out;
  std::snprintf(
    line, sizeof(line),
    "Mission link %s %s | session %" PRIu64 " | rtt %.2f ms | tx %.1f KiB/s | unacked %zu | "
    "connections %" PRIu64,
    client::to_string(link.state), link.endpoint.c_str(), link.session_id, link.rtt_smoothed_ms,
    static_cast<double>(link.bytes_sent - last_link_bytes_) / 1024.0 / dt, link.unacked,
    link.connections);
  out << line;
  if (link.state != client::LinkState::kConnected && !link.last_error.empty()) {
    out << " | last error: " << link.last_error;
  }
  last_link_bytes_ = link.bytes_sent;

  std::snprintf(
    line, sizeof(line), "\n  %-8s %-24s %-28s %7s %7s %8s %6s %6s %6s %5s %4s %5s",
    "CHANNEL", "TOPIC", "TYPE", "RX/s", "TX/s", "KiB/s", "RLIM", "QDROP", "STALE", "ERR",
    "RTX", "QUEUE");
  out << line;
  for (std::size_t i = 0; i < channels_.size(); ++i) {
    const auto & ch = *channels_[i];
    const auto & s = stats[ch.id()];
    auto & prev = last_snapshot_[i];
    const uint64_t received = ch.received_.load();
    std::string type = ch.failed ? "<failed>" :
      ch.resolved_type.empty() ? "<waiting for topic>" : ch.resolved_type;
    std::snprintf(
      line, sizeof(line),
      "\n  %-8s %-24s %-28s %7.1f %7.1f %8.1f %6" PRIu64 " %6" PRIu64 " %6" PRIu64 " %5" PRIu64
      " %4" PRIu64 " %5zu",
      ch.spec().name.c_str(), ch.spec().topic.c_str(), type.c_str(),
      static_cast<double>(received - prev.received) / dt,
      static_cast<double>(s.sent - prev.sent) / dt,
      static_cast<double>(s.bytes_sent - prev.bytes) / 1024.0 / dt, ch.rate_limited_.load(),
      s.dropped_overflow, s.dropped_stale, ch.conversion_errors_.load() + s.rejected,
      s.retransmitted, s.queued);
    out << line;
    prev = {received, s.sent, s.bytes_sent};
  }
  RCLCPP_INFO(get_logger(), "%s", out.str().c_str());
}

void SensorBridgeNode::produce_diagnostics(diagnostic_updater::DiagnosticStatusWrapper & status)
{
  using diagnostic_msgs::msg::DiagnosticStatus;
  const auto link = link_->link_stats();
  switch (link.state) {
    case client::LinkState::kConnected:
      status.summary(DiagnosticStatus::OK, "Connected to Mission Planner");
      break;
    case client::LinkState::kConnecting:
    case client::LinkState::kHandshaking:
      status.summary(DiagnosticStatus::WARN, "Connecting to Mission Planner");
      break;
    default:
      status.summary(DiagnosticStatus::ERROR, "Disconnected: " + link.last_error);
      break;
  }
  status.add("endpoint", link.endpoint);
  status.add("state", client::to_string(link.state));
  status.add("session_id", link.session_id);
  status.add("rtt_ms", link.rtt_smoothed_ms);
  status.add("connections", link.connections);
  status.add("frames_sent", link.frames_sent);
  status.add("bytes_sent", link.bytes_sent);
  status.add("unacked_reliable_frames", link.unacked);
  status.add("decode_errors", link.decode_errors);
  const auto stats = link_->channel_stats();
  for (const auto & ch : channels_) {
    const auto & s = stats[ch->id()];
    status.add(
      ch->spec().name + ".sent/dropped/queued",
      std::to_string(s.sent) + "/" + std::to_string(s.dropped_overflow + s.dropped_stale) + "/" +
      std::to_string(s.queued));
  }
}

}  // namespace mission_link::bridge

RCLCPP_COMPONENTS_REGISTER_NODE(mission_link::bridge::SensorBridgeNode)
