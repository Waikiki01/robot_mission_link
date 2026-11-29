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

#ifndef MISSION_LINK_BRIDGE__CONVERSIONS_HPP_
#define MISSION_LINK_BRIDGE__CONVERSIONS_HPP_

#include <cstdint>
#include <string>

#include "builtin_interfaces/msg/time.hpp"
#include "mission_link/v1/mission_link.pb.h"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "std_msgs/msg/header.hpp"

/// Pure ROS -> wire-schema conversions for the lightweight message types.
///
/// Every converter validates its input and returns false with a reason in
/// `error` instead of forwarding garbage (NaN accelerations, impossible
/// coordinates, ...) to the Mission Planner. They have no node dependency, so
/// they are unit-tested in isolation.
namespace mission_link::bridge
{

int64_t to_nanoseconds(const builtin_interfaces::msg::Time & t) noexcept;
void convert_header(const std_msgs::msg::Header & in, v1::Header & out);

bool convert_imu(const sensor_msgs::msg::Imu & in, v1::SensorData & out, std::string & error);

bool convert_nav_sat_fix(
  const sensor_msgs::msg::NavSatFix & in, v1::SensorData & out, std::string & error);

bool convert_odometry(
  const nav_msgs::msg::Odometry & in, v1::SensorData & out, std::string & error);

bool convert_compressed_image(
  const sensor_msgs::msg::CompressedImage & in, v1::SensorData & out, std::string & error);

}  // namespace mission_link::bridge

#endif  // MISSION_LINK_BRIDGE__CONVERSIONS_HPP_
