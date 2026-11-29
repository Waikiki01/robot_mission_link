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

#include "mission_link_bridge/point_cloud_converter.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "mission_link_bridge/conversions.hpp"
#include "mission_link_core/protocol/byte_order.hpp"

namespace mission_link::bridge
{
namespace
{

using sensor_msgs::msg::PointField;

constexpr std::size_t kOutPointBytes = 16;  // x, y, z, intensity as float32

std::size_t datatype_size(uint8_t datatype)
{
  switch (datatype) {
    case PointField::INT8:
    case PointField::UINT8: return 1;
    case PointField::INT16:
    case PointField::UINT16: return 2;
    case PointField::INT32:
    case PointField::UINT32:
    case PointField::FLOAT32: return 4;
    case PointField::FLOAT64: return 8;
    default: return 0;
  }
}

/// A validated accessor for one scalar field of a point.
struct FieldReader
{
  uint32_t offset{0};
  uint8_t datatype{0};

  float read(const uint8_t * point) const
  {
    const uint8_t * p = point + offset;
    switch (datatype) {
      case PointField::FLOAT32: {float v; std::memcpy(&v, p, 4); return v;}
      case PointField::FLOAT64: {double v; std::memcpy(&v, p, 8); return static_cast<float>(v);}
      case PointField::UINT8: return static_cast<float>(*p);
      case PointField::INT8: return static_cast<float>(static_cast<int8_t>(*p));
      case PointField::UINT16: {uint16_t v; std::memcpy(&v, p, 2); return static_cast<float>(v);}
      case PointField::INT16: {int16_t v; std::memcpy(&v, p, 2); return static_cast<float>(v);}
      case PointField::UINT32: {uint32_t v; std::memcpy(&v, p, 4); return static_cast<float>(v);}
      case PointField::INT32: {int32_t v; std::memcpy(&v, p, 4); return static_cast<float>(v);}
      default: return 0.0f;
    }
  }
};

std::optional<FieldReader> find_field(
  const sensor_msgs::msg::PointCloud2 & cloud, const std::vector<std::string> & names,
  bool float_only, std::string & error)
{
  for (const auto & f : cloud.fields) {
    if (std::find(names.begin(), names.end(), f.name) == names.end()) {
      continue;
    }
    const std::size_t size = datatype_size(f.datatype);
    if (size == 0) {
      error = "field '" + f.name + "' has unknown datatype " + std::to_string(f.datatype);
      return std::nullopt;
    }
    if (float_only && f.datatype != PointField::FLOAT32 && f.datatype != PointField::FLOAT64) {
      error = "field '" + f.name + "' must be FLOAT32 or FLOAT64";
      return std::nullopt;
    }
    if (static_cast<std::size_t>(f.offset) + size > cloud.point_step) {
      error = "field '" + f.name + "' exceeds point_step";
      return std::nullopt;
    }
    return FieldReader{f.offset, f.datatype};
  }
  return std::nullopt;
}

bool host_is_big_endian()
{
  const uint16_t probe = 0x0102;
  uint8_t first;
  std::memcpy(&first, &probe, 1);
  return first == 0x01;
}

struct VoxelAccumulator
{
  double x{0}, y{0}, z{0}, i{0};
  uint32_t n{0};
};

}  // namespace

PointCloudConverter::PointCloudConverter(PointCloudOptions options)
: options_(options)
{
  if (!(options_.voxel_size >= 0.0f) || !(options_.min_range >= 0.0f) ||
    !(options_.max_range > options_.min_range))
  {
    throw std::invalid_argument(
            "PointCloudOptions: require voxel_size >= 0 and 0 <= min_range < max_range");
  }
}

bool PointCloudConverter::convert(
  const sensor_msgs::msg::PointCloud2 & in, v1::SensorData & out, std::string & error) const
{
  // ---- structural validation ------------------------------------------------
  if (in.is_bigendian != host_is_big_endian()) {
    error = "point cloud endianness differs from host (byte-swapping not supported)";
    return false;
  }
  if (in.point_step == 0 && static_cast<uint64_t>(in.width) * in.height > 0) {
    error = "point_step is 0";
    return false;
  }
  const uint64_t row_bytes = static_cast<uint64_t>(in.width) * in.point_step;
  if (row_bytes > in.row_step) {
    error = "row_step smaller than width * point_step";
    return false;
  }
  if (static_cast<uint64_t>(in.row_step) * in.height > in.data.size()) {
    error = "data buffer shorter than row_step * height (truncated message)";
    return false;
  }
  auto fx = find_field(in, {"x"}, true, error);
  auto fy = find_field(in, {"y"}, true, error);
  auto fz = find_field(in, {"z"}, true, error);
  if (!fx || !fy || !fz) {
    if (error.empty()) {
      error = "point cloud lacks x/y/z fields";
    }
    return false;
  }
  // x, y and z must be distinct fields. Overlapping offsets (e.g. all at 0
  // with point_step 4) are never produced by a real driver and would let a
  // tiny message expand into a huge allocation.
  if (fx->offset == fy->offset || fx->offset == fz->offset || fy->offset == fz->offset) {
    error = "x, y and z fields overlap";
    return false;
  }
  std::string intensity_error;
  const auto fi = find_field(in, {"intensity", "i", "reflectivity"}, false, intensity_error);

  // ---- filter + voxelise ----------------------------------------------------
  const float min_r2 = options_.min_range * options_.min_range;
  const float max_r2 = options_.max_range * options_.max_range;
  const bool voxelize = options_.voxel_size > 0.0f;
  const double inv_leaf = voxelize ? 1.0 / static_cast<double>(options_.voxel_size) : 0.0;
  const uint64_t source_points = static_cast<uint64_t>(in.width) * in.height;

  // Reserve conservatively: the vector grows on demand for genuinely large
  // clouds, but a lying width/height cannot trigger a huge up-front allocation.
  constexpr uint64_t kMaxReserve = 1u << 20;
  std::vector<VoxelAccumulator> points;
  points.reserve(std::min<uint64_t>(voxelize ? source_points / 4 : source_points, kMaxReserve));
  std::unordered_map<uint64_t, uint32_t> voxel_index;
  if (voxelize) {
    voxel_index.reserve(std::min<uint64_t>(source_points / 4 + 1, kMaxReserve));
  }

  for (uint32_t row = 0; row < in.height; ++row) {
    const uint8_t * row_ptr = in.data.data() + static_cast<std::size_t>(row) * in.row_step;
    for (uint32_t col = 0; col < in.width; ++col) {
      const uint8_t * pt = row_ptr + static_cast<std::size_t>(col) * in.point_step;
      const float x = fx->read(pt);
      const float y = fy->read(pt);
      const float z = fz->read(pt);
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }
      const float r2 = x * x + y * y + z * z;
      if (r2 < min_r2 || r2 > max_r2) {
        continue;
      }
      const float intensity = fi ? fi->read(pt) : 0.0f;

      if (!voxelize) {
        points.push_back({x, y, z, intensity, 1});
        continue;
      }
      // 21 bits per axis -> unique key for +/-1M voxels per axis.
      const auto vx = static_cast<int64_t>(std::floor(x * inv_leaf));
      const auto vy = static_cast<int64_t>(std::floor(y * inv_leaf));
      const auto vz = static_cast<int64_t>(std::floor(z * inv_leaf));
      const uint64_t key = (static_cast<uint64_t>(vx) & 0x1FFFFFu) |
        ((static_cast<uint64_t>(vy) & 0x1FFFFFu) << 21) |
        ((static_cast<uint64_t>(vz) & 0x1FFFFFu) << 42);
      auto [it, inserted] = voxel_index.try_emplace(key, static_cast<uint32_t>(points.size()));
      if (inserted) {
        points.push_back({});
      }
      auto & acc = points[it->second];
      acc.x += x;
      acc.y += y;
      acc.z += z;
      acc.i += intensity;
      ++acc.n;
    }
  }

  // ---- decimate to max_points ----------------------------------------------
  std::size_t stride = 1;
  if (options_.max_points > 0 && points.size() > options_.max_points) {
    stride = (points.size() + options_.max_points - 1) / options_.max_points;
  }
  const std::size_t out_count = (points.size() + stride - 1) / stride;

  // ---- encode -----------------------------------------------------------------
  auto & pc = *out.mutable_point_cloud();
  convert_header(in.header, *pc.mutable_header());
  pc.set_layout(v1::PointCloud::LAYOUT_XYZI_F32);
  pc.set_source_point_count(static_cast<uint32_t>(source_points));
  pc.set_voxel_size_m(options_.voxel_size);

  std::string * buffer = pc.mutable_points();
  buffer->resize(out_count * kOutPointBytes);
  auto * dst = reinterpret_cast<uint8_t *>(buffer->data());

  float lo[3] = {std::numeric_limits<float>::max(), std::numeric_limits<float>::max(),
    std::numeric_limits<float>::max()};
  float hi[3] = {std::numeric_limits<float>::lowest(), std::numeric_limits<float>::lowest(),
    std::numeric_limits<float>::lowest()};
  std::size_t written = 0;
  for (std::size_t k = 0; k < points.size(); k += stride) {
    const auto & a = points[k];
    const double n = static_cast<double>(a.n);
    const float p[4] = {static_cast<float>(a.x / n), static_cast<float>(a.y / n),
      static_cast<float>(a.z / n), static_cast<float>(a.i / n)};
    for (int axis = 0; axis < 3; ++axis) {
      lo[axis] = std::min(lo[axis], p[axis]);
      hi[axis] = std::max(hi[axis], p[axis]);
    }
    for (int c = 0; c < 4; ++c) {
      protocol::store_le_f32(dst + written * kOutPointBytes + 4 * static_cast<std::size_t>(c),
          p[c]);
    }
    ++written;
  }
  pc.set_point_count(static_cast<uint32_t>(written));
  if (written > 0) {
    pc.mutable_min_bound()->set_x(lo[0]);
    pc.mutable_min_bound()->set_y(lo[1]);
    pc.mutable_min_bound()->set_z(lo[2]);
    pc.mutable_max_bound()->set_x(hi[0]);
    pc.mutable_max_bound()->set_y(hi[1]);
    pc.mutable_max_bound()->set_z(hi[2]);
  }
  return true;
}

}  // namespace mission_link::bridge
