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

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>

#include "mission_link_bridge/conversions.hpp"

namespace mb = mission_link::bridge;
namespace v1 = mission_link::v1;

TEST(Conversions, TimeToNanoseconds)
{
  builtin_interfaces::msg::Time t;
  t.sec = 1556265600;  // 2019-04-26
  t.nanosec = 123456789;
  EXPECT_EQ(mb::to_nanoseconds(t), 1556265600123456789LL);
}

TEST(Conversions, ImuIsCopiedFieldByField)
{
  sensor_msgs::msg::Imu imu;
  imu.header.frame_id = "imu";
  imu.header.stamp.sec = 10;
  imu.orientation.w = 1.0;
  imu.angular_velocity.z = 0.25;
  imu.linear_acceleration.z = 9.81;
  imu.linear_acceleration_covariance[4] = 0.5;
  v1::SensorData out;
  std::string err;
  ASSERT_TRUE(mb::convert_imu(imu, out, err)) << err;
  ASSERT_TRUE(out.has_imu());
  EXPECT_EQ(out.imu().header().frame_id(), "imu");
  EXPECT_EQ(out.imu().header().stamp_ns(), 10000000000LL);
  EXPECT_DOUBLE_EQ(out.imu().orientation().w(), 1.0);
  EXPECT_DOUBLE_EQ(out.imu().angular_velocity().z(), 0.25);
  EXPECT_DOUBLE_EQ(out.imu().linear_acceleration().z(), 9.81);
  ASSERT_EQ(out.imu().linear_acceleration_covariance_size(), 9);
  EXPECT_DOUBLE_EQ(out.imu().linear_acceleration_covariance(4), 0.5);
}

TEST(Conversions, ImuWithNanIsRejected)
{
  sensor_msgs::msg::Imu imu;
  imu.linear_acceleration.x = std::numeric_limits<double>::quiet_NaN();
  v1::SensorData out;
  std::string err;
  EXPECT_FALSE(mb::convert_imu(imu, out, err));
  EXPECT_FALSE(err.empty());
}

TEST(Conversions, ImuWithoutOrientationMayHaveNanOrientation)
{
  sensor_msgs::msg::Imu imu;
  imu.orientation_covariance[0] = -1.0;  // "orientation not provided"
  imu.orientation.x = std::numeric_limits<double>::quiet_NaN();
  v1::SensorData out;
  std::string err;
  EXPECT_TRUE(mb::convert_imu(imu, out, err)) << err;
}

TEST(Conversions, NavSatFixValid)
{
  sensor_msgs::msg::NavSatFix fix;
  fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
  fix.latitude = 22.3045;
  fix.longitude = 114.1895;
  fix.altitude = 8.0;
  fix.position_covariance[0] = 4.0;
  v1::SensorData out;
  std::string err;
  ASSERT_TRUE(mb::convert_nav_sat_fix(fix, out, err)) << err;
  EXPECT_EQ(out.gnss().status(), v1::GnssFix::STATUS_FIX);
  EXPECT_DOUBLE_EQ(out.gnss().latitude_deg(), 22.3045);
  EXPECT_DOUBLE_EQ(out.gnss().longitude_deg(), 114.1895);
  EXPECT_EQ(out.gnss().position_covariance_size(), 9);
}

TEST(Conversions, NavSatFixWithImpossibleCoordinatesIsRejected)
{
  sensor_msgs::msg::NavSatFix fix;
  fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
  fix.latitude = 95.0;
  v1::SensorData out;
  std::string err;
  EXPECT_FALSE(mb::convert_nav_sat_fix(fix, out, err));
}

TEST(Conversions, NavSatNoFixIsForwardedEvenWithNan)
{
  sensor_msgs::msg::NavSatFix fix;
  fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
  fix.latitude = std::numeric_limits<double>::quiet_NaN();
  v1::SensorData out;
  std::string err;
  ASSERT_TRUE(mb::convert_nav_sat_fix(fix, out, err)) << err;
  EXPECT_EQ(out.gnss().status(), v1::GnssFix::STATUS_NO_FIX);
}

TEST(Conversions, NavSatUnknownStatusIsRejected)
{
  sensor_msgs::msg::NavSatFix fix;
  fix.status.status = 42;
  v1::SensorData out;
  std::string err;
  EXPECT_FALSE(mb::convert_nav_sat_fix(fix, out, err));
}

TEST(Conversions, Odometry)
{
  nav_msgs::msg::Odometry odom;
  odom.child_frame_id = "base_link";
  odom.pose.pose.position.x = 1.5;
  odom.pose.pose.orientation.w = 1.0;
  odom.twist.twist.linear.x = 2.0;
  v1::SensorData out;
  std::string err;
  ASSERT_TRUE(mb::convert_odometry(odom, out, err)) << err;
  EXPECT_EQ(out.odometry().child_frame_id(), "base_link");
  EXPECT_DOUBLE_EQ(out.odometry().position().x(), 1.5);
  EXPECT_DOUBLE_EQ(out.odometry().linear_velocity().x(), 2.0);

  odom.twist.twist.angular.z = std::numeric_limits<double>::infinity();
  v1::SensorData bad;
  EXPECT_FALSE(mb::convert_odometry(odom, bad, err));
}

TEST(Conversions, CompressedImagePassThrough)
{
  sensor_msgs::msg::CompressedImage img;
  img.format = "bgr8; jpeg compressed bgr8";
  img.data = {0xFF, 0xD8, 0xFF, 0xE0};
  v1::SensorData out;
  std::string err;
  ASSERT_TRUE(mb::convert_compressed_image(img, out, err)) << err;
  EXPECT_EQ(out.image().format(), v1::Image::FORMAT_JPEG);
  EXPECT_EQ(out.image().data().size(), 4u);

  img.format = "tiff";
  v1::SensorData bad;
  EXPECT_FALSE(mb::convert_compressed_image(img, bad, err));
  img.data.clear();
  img.format = "png";
  EXPECT_FALSE(mb::convert_compressed_image(img, bad, err));
}
