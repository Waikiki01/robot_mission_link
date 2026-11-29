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
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "mission_link_bridge/point_cloud_converter.hpp"
#include "mission_link_core/protocol/byte_order.hpp"

namespace mb = mission_link::bridge;
namespace v1 = mission_link::v1;
using sensor_msgs::msg::PointField;

namespace
{

struct Pt
{
  float x, y, z, i;
};

/// Builds a cloud with a padded 32-byte layout (like velodyne_pointcloud).
sensor_msgs::msg::PointCloud2 make_cloud(const std::vector<Pt> & pts)
{
  sensor_msgs::msg::PointCloud2 c;
  c.height = 1;
  c.width = static_cast<uint32_t>(pts.size());
  c.point_step = 32;
  c.row_step = c.point_step * c.width;
  auto field = [](const char * name, uint32_t off, uint8_t type) {
      PointField f;
      f.name = name;
      f.offset = off;
      f.datatype = type;
      f.count = 1;
      return f;
    };
  c.fields = {field("x", 0, PointField::FLOAT32), field("y", 4, PointField::FLOAT32),
    field("z", 8, PointField::FLOAT32), field("intensity", 16, PointField::FLOAT32)};
  c.data.resize(c.row_step);
  for (std::size_t k = 0; k < pts.size(); ++k) {
    uint8_t * d = c.data.data() + k * 32;
    std::memcpy(d, &pts[k].x, 4);
    std::memcpy(d + 4, &pts[k].y, 4);
    std::memcpy(d + 8, &pts[k].z, 4);
    std::memcpy(d + 16, &pts[k].i, 4);
  }
  return c;
}

std::vector<Pt> decode(const v1::PointCloud & pc)
{
  std::vector<Pt> out(pc.point_count());
  const auto * p = reinterpret_cast<const uint8_t *>(pc.points().data());
  for (std::size_t k = 0; k < out.size(); ++k) {
    out[k] = {mission_link::protocol::load_le_f32(p + 16 * k),
      mission_link::protocol::load_le_f32(p + 16 * k + 4),
      mission_link::protocol::load_le_f32(p + 16 * k + 8),
      mission_link::protocol::load_le_f32(p + 16 * k + 12)};
  }
  return out;
}

mb::PointCloudOptions no_filtering()
{
  mb::PointCloudOptions o;
  o.voxel_size = 0.0f;
  o.max_points = 0;
  o.min_range = 0.0f;
  o.max_range = 1000.0f;
  return o;
}

}  // namespace

TEST(PointCloudConverter, PassThroughPreservesPointsAndPadding)
{
  mb::PointCloudConverter conv(no_filtering());
  const auto cloud = make_cloud({{1, 2, 3, 10}, {4, 5, 6, 20}});
  v1::SensorData out;
  std::string err;
  ASSERT_TRUE(conv.convert(cloud, out, err)) << err;
  const auto & pc = out.point_cloud();
  EXPECT_EQ(pc.layout(), v1::PointCloud::LAYOUT_XYZI_F32);
  EXPECT_EQ(pc.source_point_count(), 2u);
  ASSERT_EQ(pc.point_count(), 2u);
  EXPECT_EQ(pc.points().size(), 32u);
  const auto pts = decode(pc);
  EXPECT_FLOAT_EQ(pts[1].x, 4);
  EXPECT_FLOAT_EQ(pts[1].z, 6);
  EXPECT_FLOAT_EQ(pts[1].i, 20);
  EXPECT_DOUBLE_EQ(pc.min_bound().x(), 1);
  EXPECT_DOUBLE_EQ(pc.max_bound().z(), 6);
}

TEST(PointCloudConverter, DropsNonFinitePointsAndAppliesRangeGate)
{
  auto o = no_filtering();
  o.min_range = 1.0f;
  o.max_range = 50.0f;
  mb::PointCloudConverter conv(o);
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const auto cloud = make_cloud(
    {{nan, 0, 0, 1}, {0.1f, 0, 0, 1}, {10, 0, 0, 1}, {100, 0, 0, 1}});
  v1::SensorData out;
  std::string err;
  ASSERT_TRUE(conv.convert(cloud, out, err)) << err;
  ASSERT_EQ(out.point_cloud().point_count(), 1u);
  EXPECT_FLOAT_EQ(decode(out.point_cloud())[0].x, 10);
}

TEST(PointCloudConverter, VoxelGridOutputsCentroids)
{
  auto o = no_filtering();
  o.voxel_size = 1.0f;
  mb::PointCloudConverter conv(o);
  // Three points in voxel (2,0,0) and one in voxel (5,0,0).
  const auto cloud = make_cloud(
    {{2.1f, 0.5f, 0.5f, 10}, {2.5f, 0.5f, 0.5f, 20}, {2.9f, 0.5f, 0.5f, 30},
      {5.5f, 0.5f, 0.5f, 40}});
  v1::SensorData out;
  std::string err;
  ASSERT_TRUE(conv.convert(cloud, out, err)) << err;
  ASSERT_EQ(out.point_cloud().point_count(), 2u);
  const auto pts = decode(out.point_cloud());
  EXPECT_NEAR(pts[0].x, 2.5f, 1e-5);
  EXPECT_NEAR(pts[0].i, 20.0f, 1e-5);
  EXPECT_NEAR(pts[1].x, 5.5f, 1e-5);
  EXPECT_FLOAT_EQ(out.point_cloud().voxel_size_m(), 1.0f);
}

TEST(PointCloudConverter, NegativeCoordinatesLandInDistinctVoxels)
{
  auto o = no_filtering();
  o.voxel_size = 1.0f;
  mb::PointCloudConverter conv(o);
  const auto cloud = make_cloud({{-0.5f, 0, 0, 0}, {0.5f, 0, 0, 0}});
  v1::SensorData out;
  std::string err;
  ASSERT_TRUE(conv.convert(cloud, out, err)) << err;
  EXPECT_EQ(out.point_cloud().point_count(), 2u);
}

TEST(PointCloudConverter, MaxPointsCapsOutput)
{
  auto o = no_filtering();
  o.max_points = 100;
  mb::PointCloudConverter conv(o);
  std::vector<Pt> pts;
  for (int k = 0; k < 1000; ++k) {
    pts.push_back({static_cast<float>(k) * 0.1f + 1.0f, 0, 0, 0});
  }
  v1::SensorData out;
  std::string err;
  ASSERT_TRUE(conv.convert(make_cloud(pts), out, err)) << err;
  EXPECT_LE(out.point_cloud().point_count(), 100u);
  EXPECT_GE(out.point_cloud().point_count(), 90u);
}

TEST(PointCloudConverter, SupportsFloat64CoordinatesAndIntegerIntensity)
{
  sensor_msgs::msg::PointCloud2 c;
  c.height = 1;
  c.width = 1;
  c.point_step = 26;
  c.row_step = 26;
  auto field = [](const char * name, uint32_t off, uint8_t type) {
      PointField f;
      f.name = name;
      f.offset = off;
      f.datatype = type;
      f.count = 1;
      return f;
    };
  c.fields = {field("x", 0, PointField::FLOAT64), field("y", 8, PointField::FLOAT64),
    field("z", 16, PointField::FLOAT64), field("intensity", 24, PointField::UINT16)};
  c.data.resize(26);
  const double xyz[3] = {3.0, 4.0, 0.0};
  const uint16_t intensity = 77;
  std::memcpy(c.data.data(), xyz, 24);
  std::memcpy(c.data.data() + 24, &intensity, 2);
  mb::PointCloudConverter conv(no_filtering());
  v1::SensorData out;
  std::string err;
  ASSERT_TRUE(conv.convert(c, out, err)) << err;
  const auto pts = decode(out.point_cloud());
  ASSERT_EQ(pts.size(), 1u);
  EXPECT_FLOAT_EQ(pts[0].y, 4.0f);
  EXPECT_FLOAT_EQ(pts[0].i, 77.0f);
}

TEST(PointCloudConverter, RejectsTruncatedBuffer)
{
  auto cloud = make_cloud({{1, 1, 1, 1}, {2, 2, 2, 2}});
  cloud.data.resize(40);
  mb::PointCloudConverter conv;
  v1::SensorData out;
  std::string err;
  EXPECT_FALSE(conv.convert(cloud, out, err));
  EXPECT_NE(err.find("truncated"), std::string::npos);
}

TEST(PointCloudConverter, RejectsFieldOutsidePointStep)
{
  auto cloud = make_cloud({{1, 1, 1, 1}});
  cloud.fields[2].offset = 30;  // z would read past the 32-byte point
  mb::PointCloudConverter conv;
  v1::SensorData out;
  std::string err;
  EXPECT_FALSE(conv.convert(cloud, out, err));
}

TEST(PointCloudConverter, RejectsMissingCoordinatesAndWrongEndianness)
{
  mb::PointCloudConverter conv;
  v1::SensorData out;
  std::string err;
  auto cloud = make_cloud({{1, 1, 1, 1}});
  cloud.fields.erase(cloud.fields.begin() + 1);  // drop y
  EXPECT_FALSE(conv.convert(cloud, out, err));

  auto be = make_cloud({{1, 1, 1, 1}});
  be.is_bigendian = true;
  EXPECT_FALSE(conv.convert(be, out, err));
}

TEST(PointCloudConverter, RejectsOverlappingCoordinateFields)
{
  auto cloud = make_cloud({{1, 1, 1, 1}});
  cloud.fields[1].offset = 0;  // y aliases x
  mb::PointCloudConverter conv;
  v1::SensorData out;
  std::string err;
  EXPECT_FALSE(conv.convert(cloud, out, err));
  EXPECT_NE(err.find("overlap"), std::string::npos);
}

TEST(PointCloudConverter, CloudWithoutIntensityIsAccepted)
{
  auto cloud = make_cloud({{1, 1, 1, 9}});
  cloud.fields.pop_back();
  mb::PointCloudConverter conv(no_filtering());
  v1::SensorData out;
  std::string err;
  ASSERT_TRUE(conv.convert(cloud, out, err)) << err;
  EXPECT_FLOAT_EQ(decode(out.point_cloud())[0].i, 0.0f);
}

TEST(PointCloudConverter, InvalidOptionsThrow)
{
  mb::PointCloudOptions o;
  o.min_range = 10.0f;
  o.max_range = 5.0f;
  EXPECT_THROW(mb::PointCloudConverter{o}, std::invalid_argument);
}
