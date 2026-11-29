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

#ifndef MISSION_LINK_BRIDGE__POINT_CLOUD_CONVERTER_HPP_
#define MISSION_LINK_BRIDGE__POINT_CLOUD_CONVERTER_HPP_

#include <cstdint>
#include <string>

#include "mission_link/v1/mission_link.pb.h"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace mission_link::bridge
{

struct PointCloudOptions
{
  /// Voxel-grid edge length in metres (centroid per voxel); 0 disables.
  float voxel_size{0.2f};
  /// Hard cap on transmitted points (uniform decimation after voxelisation);
  /// 0 = unlimited.
  uint32_t max_points{60000};
  /// Range gate in metres (sensor origin). Removes self-hits and far noise.
  float min_range{0.5f};
  float max_range{120.0f};
};

/// Converts sensor_msgs/PointCloud2 into the compact XYZI float32 wire
/// layout, with range filtering and voxel-grid down-sampling.
///
/// A 32-beam LiDAR produces ~1 MB per scan (~10 MB/s at 10 Hz), far more
/// than a typical robot-to-cloud uplink. A 0.2 m voxel grid typically
/// shrinks this by ~5-10x while keeping the scene geometry a mission
/// planner needs (obstacles, free space).
///
/// Input handling is defensive: arbitrary field layouts (any offsets,
/// padding, row_step), FLOAT32/FLOAT64 coordinates, any numeric intensity
/// type, NaN/Inf points, and truncated or inconsistent buffers are detected.
class PointCloudConverter
{
public:
  explicit PointCloudConverter(PointCloudOptions options = {});

  bool convert(
    const sensor_msgs::msg::PointCloud2 & in, v1::SensorData & out, std::string & error) const;

  const PointCloudOptions & options() const noexcept {return options_;}

private:
  PointCloudOptions options_;
};

}  // namespace mission_link::bridge

#endif  // MISSION_LINK_BRIDGE__POINT_CLOUD_CONVERTER_HPP_
