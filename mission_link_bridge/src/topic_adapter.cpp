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

#include "mission_link_bridge/topic_adapter.hpp"

#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "mission_link_bridge/conversions.hpp"
#include "mission_link_bridge/image_converter.hpp"
#include "mission_link_bridge/point_cloud_converter.hpp"
#include "rcl_interfaces/msg/integer_range.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"

namespace mission_link::bridge
{
namespace
{

rcl_interfaces::msg::ParameterDescriptor describe(const std::string & text)
{
  rcl_interfaces::msg::ParameterDescriptor d;
  d.description = text;
  d.read_only = true;
  return d;
}

template<typename T>
T non_negative(int64_t value, const std::string & name)
{
  if (value < 0 || static_cast<uint64_t>(value) > std::numeric_limits<T>::max()) {
    throw std::invalid_argument("parameter " + name + " is out of range");
  }
  return static_cast<T>(value);
}

}  // namespace

rclcpp::SubscriptionBase::SharedPtr GenericAdapter::subscribe(
  rclcpp::Node & node, const SubscriptionContext & ctx)
{
  rclcpp::SubscriptionOptions options;
  options.callback_group = ctx.callback_group;
  std::shared_ptr<ChannelSink> sink = ctx.sink;
  const std::string type = ctx.ros_type;
  // Throws if the type's typesupport library is not installed; the node
  // reports that clearly and keeps the other channels running.
  return node.create_generic_subscription(
    ctx.topic, ctx.ros_type, ctx.qos,
    [sink, type](std::shared_ptr<const rclcpp::SerializedMessage> msg) {
      if (!sink->admit()) {
        return;
      }
      try {
        v1::SensorData data;
        data.set_capture_time_ns(wall_time_ns());
        auto * raw = data.mutable_raw();
        raw->set_ros_type(type);
        raw->set_serialization_format("cdr");
        const auto & rcl = msg->get_rcl_serialized_message();
        raw->set_data(rcl.buffer, rcl.buffer_length);
        sink->deliver(std::move(data));
      } catch (const std::exception & e) {
        sink->reject(std::string("raw forwarding threw: ") + e.what());
      }
    },
    options);
}

void AdapterRegistry::add(const std::string & ros_type, Factory factory)
{
  factories_[ros_type] = std::move(factory);
}

bool AdapterRegistry::supports(const std::string & ros_type) const
{
  return factories_.count(ros_type) > 0;
}

std::unique_ptr<TopicAdapter> AdapterRegistry::create(
  const std::string & ros_type, rclcpp::Node & node, const std::string & param_prefix) const
{
  auto it = factories_.find(ros_type);
  if (it == factories_.end()) {
    return std::make_unique<GenericAdapter>();
  }
  return it->second(node, param_prefix);
}

std::vector<std::string> AdapterRegistry::types() const
{
  std::vector<std::string> out;
  for (const auto & kv : factories_) {
    out.push_back(kv.first);
  }
  return out;
}

AdapterRegistry make_default_registry()
{
  AdapterRegistry r;

  r.add(
    "sensor_msgs/msg/Imu", [](rclcpp::Node &, const std::string &) {
      return std::make_unique<TypedAdapter<sensor_msgs::msg::Imu>>(&convert_imu);
    });

  r.add(
    "sensor_msgs/msg/NavSatFix", [](rclcpp::Node &, const std::string &) {
      return std::make_unique<TypedAdapter<sensor_msgs::msg::NavSatFix>>(&convert_nav_sat_fix);
    });

  r.add(
    "nav_msgs/msg/Odometry", [](rclcpp::Node &, const std::string &) {
      return std::make_unique<TypedAdapter<nav_msgs::msg::Odometry>>(&convert_odometry);
    });

  r.add(
    "sensor_msgs/msg/CompressedImage", [](rclcpp::Node &, const std::string &) {
      return std::make_unique<TypedAdapter<sensor_msgs::msg::CompressedImage>>(
        &convert_compressed_image);
    });

  r.add(
    "sensor_msgs/msg/PointCloud2", [](rclcpp::Node & node, const std::string & prefix) {
      PointCloudOptions o;
      o.voxel_size = static_cast<float>(node.declare_parameter<double>(
        prefix + "voxel_size", o.voxel_size,
        describe("Voxel-grid leaf size in metres (0 = no down-sampling)")));
      o.max_points = non_negative<uint32_t>(
        node.declare_parameter<int64_t>(
          prefix + "max_points", o.max_points,
          describe("Max transmitted points per scan (0 = unlimited)")),
        prefix + "max_points");
      o.min_range = static_cast<float>(node.declare_parameter<double>(
        prefix + "min_range", o.min_range, describe("Minimum point range in metres")));
      o.max_range = static_cast<float>(node.declare_parameter<double>(
        prefix + "max_range", o.max_range, describe("Maximum point range in metres")));
      auto converter = std::make_shared<PointCloudConverter>(o);
      return std::make_unique<TypedAdapter<sensor_msgs::msg::PointCloud2>>(
        [converter](const sensor_msgs::msg::PointCloud2 & in, v1::SensorData & out,
        std::string & err) {return converter->convert(in, out, err);});
    });

  r.add(
    "sensor_msgs/msg/Image", [](rclcpp::Node & node, const std::string & prefix) {
      ImageOptions o;
      const auto format = node.declare_parameter<std::string>(
        prefix + "image_format", "jpeg", describe("jpeg | png | raw | metadata"));
      if (!ImageOptions::parse_format(format, o.format)) {
        throw std::invalid_argument(
          "parameter " + prefix + "image_format: unknown value '" + format + "'");
      }
      o.jpeg_quality = static_cast<int>(node.declare_parameter<int64_t>(
        prefix + "jpeg_quality", o.jpeg_quality, describe("JPEG quality 1..100")));
      o.png_compression = static_cast<int>(node.declare_parameter<int64_t>(
        prefix + "png_compression", o.png_compression, describe("PNG compression 0..9")));
      o.max_width = non_negative<uint32_t>(
        node.declare_parameter<int64_t>(
          prefix + "max_width", o.max_width,
          describe("Downscale images wider than this (0 = keep size)")),
        prefix + "max_width");
      auto converter = std::make_shared<ImageConverter>(o);
      return std::make_unique<TypedAdapter<sensor_msgs::msg::Image>>(
        [converter](const sensor_msgs::msg::Image & in, v1::SensorData & out,
        std::string & err) {return converter->convert(in, out, err);});
    });

  return r;
}

}  // namespace mission_link::bridge
