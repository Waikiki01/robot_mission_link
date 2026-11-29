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

#ifndef MISSION_LINK_BRIDGE__BRIDGE_CONFIG_HPP_
#define MISSION_LINK_BRIDGE__BRIDGE_CONFIG_HPP_

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

#include "mission_link_core/client/link_client.hpp"
#include "mission_link_core/transport/socket_utils.hpp"
#include "rclcpp/rclcpp.hpp"

namespace mission_link::bridge
{

/// Type value meaning "detect the message type from the ROS graph".
inline constexpr const char * kAutoType = "auto";

struct ChannelSpec
{
  std::string name;
  std::string topic;
  std::string type{kAutoType};
  client::Reliability reliability{client::Reliability::kBestEffort};
  int priority{0};
  std::size_t queue_depth{10};
  std::chrono::milliseconds max_age{0};
  double max_rate_hz{0.0};          // 0 = forward every message
  std::string qos_profile{"auto"};  // auto | sensor_data | reliable | system_default
  int qos_depth{10};
  bool force_raw{false};            // bypass native adapters, forward CDR bytes
};

struct BridgeConfig
{
  std::string protocol{"tcp"};
  std::string host{"127.0.0.1"};
  uint16_t port{9750};
  transport::TcpTuning tcp;
  client::LinkClientConfig link;
  std::chrono::milliseconds tx_log_period{1000};
  double stats_period_s{5.0};
  std::vector<ChannelSpec> channels;
};

/// Declares every bridge parameter on `node` (with descriptions), reads and
/// validates them. Throws std::invalid_argument with an actionable message
/// on any misconfiguration, so the node fails fast at start-up instead of
/// misbehaving later.
BridgeConfig declare_and_load_config(rclcpp::Node & node);

/// Subscription QoS for a channel.
///
/// "auto" (default) matches the current publishers: reliable when all of
/// them are reliable, best-effort otherwise. This matters for large
/// messages: a best-effort subscription downgrades the DDS link to
/// best-effort, and a multi-MB PointCloud2/Image split into many UDP
/// fragments is then lost whenever a single fragment is. "sensor_data"
/// (always best-effort) is compatible with every publisher.
rclcpp::QoS make_subscription_qos(
  const ChannelSpec & spec, const std::vector<rclcpp::TopicEndpointInfo> & publishers = {});

}  // namespace mission_link::bridge

#endif  // MISSION_LINK_BRIDGE__BRIDGE_CONFIG_HPP_
