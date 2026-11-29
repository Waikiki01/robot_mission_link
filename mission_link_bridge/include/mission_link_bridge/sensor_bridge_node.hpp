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

#ifndef MISSION_LINK_BRIDGE__SENSOR_BRIDGE_NODE_HPP_
#define MISSION_LINK_BRIDGE__SENSOR_BRIDGE_NODE_HPP_

#include <memory>
#include <string>
#include <vector>

#include "diagnostic_updater/diagnostic_updater.hpp"
#include "mission_link_bridge/bridge_config.hpp"
#include "mission_link_bridge/topic_adapter.hpp"
#include "mission_link_core/client/link_client.hpp"
#include "rclcpp/rclcpp.hpp"

namespace mission_link::bridge
{

/// ROS 2 node bridging robot sensor topics to the Mission Planner server.
///
/// Responsibilities are deliberately narrow — it is glue:
///   * parameters -> validated BridgeConfig,
///   * one TopicAdapter + subscription per configured channel (with type
///     auto-detection for channels configured as type "auto"),
///   * per-channel rate limiting and statistics,
///   * handing converted messages to the LinkClient (the separate
///     transmission class that owns all networking),
///   * terminal reporting ("TX" lines, periodic stats) and /diagnostics.
///
/// Each channel has its own callback group so that slow conversions (JPEG
/// encoding, voxelisation) run in parallel under a MultiThreadedExecutor and
/// never delay high-rate IMU callbacks.
class SensorBridgeNode : public rclcpp::Node
{
public:
  explicit SensorBridgeNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~SensorBridgeNode() override;

  /// Current link state (for tests / tooling).
  client::LinkState link_state() const;

private:
  class ChannelRuntime;

  /// `at_startup`: configuration errors propagate (fail fast). Later (from
  /// the graph-resolution timer) they disable only the affected channel.
  void subscribe_channel(
    const std::shared_ptr<ChannelRuntime> & channel, const std::string & ros_type,
    bool at_startup);
  void resolve_pending_channels();
  void report_statistics();
  void produce_diagnostics(diagnostic_updater::DiagnosticStatusWrapper & status);

  BridgeConfig config_;
  AdapterRegistry registry_;
  // Shared with subscription callbacks (via ChannelRuntime) so a callback
  // racing with node destruction keeps what it uses alive.
  std::shared_ptr<client::LinkClient> link_;
  std::vector<std::shared_ptr<ChannelRuntime>> channels_;
  rclcpp::TimerBase::SharedPtr resolve_timer_;
  rclcpp::TimerBase::SharedPtr stats_timer_;
  std::unique_ptr<diagnostic_updater::Updater> diagnostics_;

  // Previous counters for rate computation in report_statistics().
  struct Snapshot
  {
    uint64_t received{0};
    uint64_t sent{0};
    uint64_t bytes{0};
  };
  std::vector<Snapshot> last_snapshot_;
  uint64_t last_link_bytes_{0};
  std::chrono::steady_clock::time_point last_report_;
};

}  // namespace mission_link::bridge

#endif  // MISSION_LINK_BRIDGE__SENSOR_BRIDGE_NODE_HPP_
