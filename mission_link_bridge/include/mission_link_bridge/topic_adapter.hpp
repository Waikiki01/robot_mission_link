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

#ifndef MISSION_LINK_BRIDGE__TOPIC_ADAPTER_HPP_
#define MISSION_LINK_BRIDGE__TOPIC_ADAPTER_HPP_

#include <functional>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "mission_link/v1/mission_link.pb.h"
#include "mission_link_core/util/time.hpp"
#include "rclcpp/rclcpp.hpp"

namespace mission_link::bridge
{

/// Where an adapter hands converted data. Implemented by the bridge node per
/// channel (rate limiting, statistics, forwarding to the LinkClient).
/// Methods are called concurrently from executor threads.
class ChannelSink
{
public:
  virtual ~ChannelSink() = default;
  /// Called first for every ROS message; returning false drops it before any
  /// conversion work is done (e.g. rate limiting).
  virtual bool admit() = 0;
  virtual void deliver(v1::SensorData && data) = 0;
  virtual void reject(const std::string & reason) = 0;
};

struct SubscriptionContext
{
  std::string topic;
  std::string ros_type;
  rclcpp::QoS qos{rclcpp::SensorDataQoS()};
  rclcpp::CallbackGroup::SharedPtr callback_group;
  /// Shared with every callback, so a callback still running while the node
  /// is being torn down (e.g. component unload) never touches freed memory.
  std::shared_ptr<ChannelSink> sink;
};

/// Turns one ROS topic into a stream of SensorData messages.
///
/// To support a new message type: implement a converter, then register a
/// factory for its type name in make_default_registry() (or in your own
/// registry). Nothing else in the node or the link changes.
class TopicAdapter
{
public:
  virtual ~TopicAdapter() = default;
  virtual rclcpp::SubscriptionBase::SharedPtr subscribe(
    rclcpp::Node & node, const SubscriptionContext & context) = 0;
};

/// Adapter for a statically known message type and a conversion function.
template<typename MsgT>
class TypedAdapter final : public TopicAdapter
{
public:
  using ConvertFn = std::function<bool (const MsgT &, v1::SensorData &, std::string &)>;

  explicit TypedAdapter(ConvertFn convert)
  : convert_(std::move(convert)) {}

  rclcpp::SubscriptionBase::SharedPtr subscribe(
    rclcpp::Node & node, const SubscriptionContext & ctx) override
  {
    rclcpp::SubscriptionOptions options;
    options.callback_group = ctx.callback_group;
    std::shared_ptr<ChannelSink> sink = ctx.sink;
    ConvertFn convert = convert_;
    return node.create_subscription<MsgT>(
      ctx.topic, ctx.qos,
      [sink, convert](typename MsgT::ConstSharedPtr msg) {
        if (!sink->admit()) {
          return;
        }
        // A malformed or hostile message must cost one dropped sample, never
        // an exception escaping into (and terminating) the executor.
        try {
          v1::SensorData data;
          data.set_capture_time_ns(wall_time_ns());
          std::string error;
          if (convert(*msg, data, error)) {
            sink->deliver(std::move(data));
          } else {
            sink->reject(error);
          }
        } catch (const std::exception & e) {
          sink->reject(std::string("conversion threw: ") + e.what());
        }
      },
      options);
  }

private:
  ConvertFn convert_;
};

/// Fallback for any ROS type without a native mapping: forwards the
/// CDR-serialised bytes (RawRosMessage) using a generic subscription, so new
/// sensors are bridged with zero code changes.
class GenericAdapter final : public TopicAdapter
{
public:
  rclcpp::SubscriptionBase::SharedPtr subscribe(
    rclcpp::Node & node, const SubscriptionContext & context) override;
};

class AdapterRegistry
{
public:
  /// Receives the node (to declare type-specific parameters) and the
  /// channel's parameter prefix, e.g. "lidar.".
  using Factory = std::function<std::unique_ptr<TopicAdapter>(
        rclcpp::Node &, const std::string & param_prefix)>;

  void add(const std::string & ros_type, Factory factory);
  bool supports(const std::string & ros_type) const;
  /// Native adapter for `ros_type`, or a GenericAdapter if none is registered.
  std::unique_ptr<TopicAdapter> create(
    const std::string & ros_type, rclcpp::Node & node, const std::string & param_prefix) const;
  std::vector<std::string> types() const;

private:
  std::map<std::string, Factory> factories_;
};

/// Registry with the built-in adapters: Imu, NavSatFix, PointCloud2, Image,
/// CompressedImage and Odometry.
AdapterRegistry make_default_registry();

}  // namespace mission_link::bridge

#endif  // MISSION_LINK_BRIDGE__TOPIC_ADAPTER_HPP_
