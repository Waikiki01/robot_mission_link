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

#include "mission_link_bridge/conversions.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <string>

namespace mission_link::bridge
{
namespace
{

bool finite(const geometry_msgs::msg::Vector3 & v)
{
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool finite(const geometry_msgs::msg::Quaternion & q)
{
  return std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w);
}

void copy(const geometry_msgs::msg::Vector3 & in, v1::Vector3 & out)
{
  out.set_x(in.x);
  out.set_y(in.y);
  out.set_z(in.z);
}

void copy(const geometry_msgs::msg::Point & in, v1::Vector3 & out)
{
  out.set_x(in.x);
  out.set_y(in.y);
  out.set_z(in.z);
}

void copy(const geometry_msgs::msg::Quaternion & in, v1::Quaternion & out)
{
  out.set_x(in.x);
  out.set_y(in.y);
  out.set_z(in.z);
  out.set_w(in.w);
}

template<std::size_t N>
void copy(const std::array<double, N> & in, google::protobuf::RepeatedField<double> & out)
{
  out.Reserve(static_cast<int>(N));
  for (double v : in) {
    out.Add(v);
  }
}

}  // namespace

int64_t to_nanoseconds(const builtin_interfaces::msg::Time & t) noexcept
{
  return static_cast<int64_t>(t.sec) * 1000000000LL + static_cast<int64_t>(t.nanosec);
}

void convert_header(const std_msgs::msg::Header & in, v1::Header & out)
{
  out.set_stamp_ns(to_nanoseconds(in.stamp));
  out.set_frame_id(in.frame_id);
}

bool convert_imu(const sensor_msgs::msg::Imu & in, v1::SensorData & out, std::string & error)
{
  if (!finite(in.angular_velocity) || !finite(in.linear_acceleration)) {
    error = "non-finite angular velocity or linear acceleration";
    return false;
  }
  // Orientation may legitimately be absent (covariance[0] == -1) but must
  // never be NaN when it is claimed to be valid.
  const bool orientation_provided = in.orientation_covariance[0] != -1.0;
  if (orientation_provided && !finite(in.orientation)) {
    error = "non-finite orientation";
    return false;
  }
  auto & imu = *out.mutable_imu();
  convert_header(in.header, *imu.mutable_header());
  copy(in.orientation, *imu.mutable_orientation());
  copy(in.angular_velocity, *imu.mutable_angular_velocity());
  copy(in.linear_acceleration, *imu.mutable_linear_acceleration());
  copy(in.orientation_covariance, *imu.mutable_orientation_covariance());
  copy(in.angular_velocity_covariance, *imu.mutable_angular_velocity_covariance());
  copy(in.linear_acceleration_covariance, *imu.mutable_linear_acceleration_covariance());
  return true;
}

bool convert_nav_sat_fix(
  const sensor_msgs::msg::NavSatFix & in, v1::SensorData & out, std::string & error)
{
  using sensor_msgs::msg::NavSatStatus;
  v1::GnssFix::Status status = v1::GnssFix::STATUS_NO_FIX;
  switch (in.status.status) {
    case NavSatStatus::STATUS_NO_FIX: status = v1::GnssFix::STATUS_NO_FIX; break;
    case NavSatStatus::STATUS_FIX: status = v1::GnssFix::STATUS_FIX; break;
    case NavSatStatus::STATUS_SBAS_FIX: status = v1::GnssFix::STATUS_SBAS_FIX; break;
    case NavSatStatus::STATUS_GBAS_FIX: status = v1::GnssFix::STATUS_GBAS_FIX; break;
    default:
      error = "unknown NavSatStatus " + std::to_string(in.status.status);
      return false;
  }
  // A fix must carry a plausible position. NO_FIX messages are forwarded
  // as-is: "the robot has no GNSS" is valuable information for a planner.
  if (status != v1::GnssFix::STATUS_NO_FIX) {
    if (!std::isfinite(in.latitude) || !std::isfinite(in.longitude) ||
      std::abs(in.latitude) > 90.0 || std::abs(in.longitude) > 180.0)
    {
      error = "fix reported with invalid coordinates";
      return false;
    }
  }
  auto & gnss = *out.mutable_gnss();
  convert_header(in.header, *gnss.mutable_header());
  gnss.set_status(status);
  gnss.set_service(in.status.service);
  gnss.set_latitude_deg(in.latitude);
  gnss.set_longitude_deg(in.longitude);
  gnss.set_altitude_m(in.altitude);
  copy(in.position_covariance, *gnss.mutable_position_covariance());
  gnss.set_position_covariance_type(in.position_covariance_type);
  return true;
}

bool convert_odometry(
  const nav_msgs::msg::Odometry & in, v1::SensorData & out, std::string & error)
{
  const auto & p = in.pose.pose.position;
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
    !finite(in.pose.pose.orientation) || !finite(in.twist.twist.linear) ||
    !finite(in.twist.twist.angular))
  {
    error = "non-finite pose or twist";
    return false;
  }
  auto & odom = *out.mutable_odometry();
  convert_header(in.header, *odom.mutable_header());
  odom.set_child_frame_id(in.child_frame_id);
  copy(p, *odom.mutable_position());
  copy(in.pose.pose.orientation, *odom.mutable_orientation());
  copy(in.twist.twist.linear, *odom.mutable_linear_velocity());
  copy(in.twist.twist.angular, *odom.mutable_angular_velocity());
  return true;
}

bool convert_compressed_image(
  const sensor_msgs::msg::CompressedImage & in, v1::SensorData & out, std::string & error)
{
  if (in.data.empty()) {
    error = "empty compressed image";
    return false;
  }
  std::string fmt = in.format;
  std::transform(
    fmt.begin(), fmt.end(), fmt.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});

  auto & img = *out.mutable_image();
  convert_header(in.header, *img.mutable_header());
  if (fmt.find("jpeg") != std::string::npos || fmt.find("jpg") != std::string::npos) {
    img.set_format(v1::Image::FORMAT_JPEG);
  } else if (fmt.find("png") != std::string::npos) {
    img.set_format(v1::Image::FORMAT_PNG);
  } else {
    error = "unsupported compressed image format '" + in.format + "'";
    return false;
  }
  img.set_source_encoding(in.format);
  img.set_source_size_bytes(static_cast<uint32_t>(in.data.size()));
  img.set_data(in.data.data(), in.data.size());
  return true;
}

}  // namespace mission_link::bridge
