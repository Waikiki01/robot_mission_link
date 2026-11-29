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

#include "mission_link_core/protocol/codec.hpp"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>

namespace mission_link::protocol
{
namespace
{

std::string format(const char * fmt, ...) __attribute__((format(printf, 1, 2)));

std::string format(const char * fmt, ...)
{
  char buf[512];
  va_list args;
  va_start(args, fmt);
  const int n = std::vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  if (n < 0) {
    return {};
  }
  return std::string(buf, static_cast<std::size_t>(std::min<int>(n, sizeof(buf) - 1)));
}

const char * gnss_status_name(v1::GnssFix::Status status)
{
  switch (status) {
    case v1::GnssFix::STATUS_NO_FIX: return "NO_FIX";
    case v1::GnssFix::STATUS_FIX: return "FIX";
    case v1::GnssFix::STATUS_SBAS_FIX: return "SBAS_FIX";
    case v1::GnssFix::STATUS_GBAS_FIX: return "GBAS_FIX";
    default: return "?";
  }
}

const char * image_format_name(v1::Image::Format f)
{
  switch (f) {
    case v1::Image::FORMAT_RAW: return "raw";
    case v1::Image::FORMAT_JPEG: return "jpeg";
    case v1::Image::FORMAT_PNG: return "png";
    case v1::Image::FORMAT_METADATA_ONLY: return "metadata-only";
    default: return "unspecified";
  }
}

std::string human_bytes(std::size_t bytes)
{
  if (bytes >= 1024 * 1024) {
    return format("%.2f MiB", static_cast<double>(bytes) / (1024.0 * 1024.0));
  }
  if (bytes >= 1024) {
    return format("%.1f KiB", static_cast<double>(bytes) / 1024.0);
  }
  return format("%zu B", bytes);
}

}  // namespace

std::optional<std::vector<uint8_t>> encode_message(
  MessageType type, uint16_t flags, uint64_t sequence,
  const google::protobuf::MessageLite & message, uint32_t max_payload_size)
{
  const std::size_t payload_size = message.ByteSizeLong();
  if (payload_size > max_payload_size ||
    payload_size > static_cast<std::size_t>(std::numeric_limits<int>::max()))
  {
    return std::nullopt;
  }
  std::vector<uint8_t> out(kHeaderSize + payload_size);
  if (!message.SerializeToArray(out.data() + kHeaderSize, static_cast<int>(payload_size))) {
    return std::nullopt;
  }
  seal_frame(out.data(), type, flags, sequence, static_cast<uint32_t>(payload_size));
  return out;
}

bool decode_payload(const Frame & frame, google::protobuf::MessageLite & out)
{
  if (frame.payload.size() > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
    return false;
  }
  return out.ParseFromArray(frame.payload.data(), static_cast<int>(frame.payload.size()));
}

const char * payload_name(const v1::SensorData & data) noexcept
{
  switch (data.payload_case()) {
    case v1::SensorData::kImu: return "Imu";
    case v1::SensorData::kGnss: return "GnssFix";
    case v1::SensorData::kPointCloud: return "PointCloud";
    case v1::SensorData::kImage: return "Image";
    case v1::SensorData::kOdometry: return "Odometry";
    case v1::SensorData::kRaw: return "RawRos";
    case v1::SensorData::PAYLOAD_NOT_SET: break;
  }
  return "Empty";
}

std::string describe(const v1::SensorData & data)
{
  switch (data.payload_case()) {
    case v1::SensorData::kImu: {
        const auto & m = data.imu();
        const auto & q = m.orientation();
        const auto & w = m.angular_velocity();
        const auto & a = m.linear_acceleration();
        return format(
          "q=[%.3f %.3f %.3f %.3f] gyro=[%+.3f %+.3f %+.3f] rad/s acc=[%+.2f %+.2f %+.2f] m/s2",
          q.x(), q.y(), q.z(), q.w(), w.x(), w.y(), w.z(), a.x(), a.y(), a.z());
      }
    case v1::SensorData::kGnss: {
        const auto & m = data.gnss();
        const double sigma_h = m.position_covariance_size() >= 1 && m.position_covariance(0) > 0 ?
          std::sqrt(m.position_covariance(0)) : -1.0;
        char sigma[32] = "n/a";
        if (sigma_h >= 0.0) {
          std::snprintf(sigma, sizeof(sigma), "%.2fm", sigma_h);
        }
        return format(
          "%s lat=%.7f lon=%.7f alt=%.2fm sigma_e=%s", gnss_status_name(m.status()),
          m.latitude_deg(), m.longitude_deg(), m.altitude_m(), sigma);
      }
    case v1::SensorData::kPointCloud: {
        const auto & m = data.point_cloud();
        return format(
          "%u -> %u pts (voxel %.2fm) bbox=[%.1f %.1f %.1f]..[%.1f %.1f %.1f] %s",
          m.source_point_count(), m.point_count(), static_cast<double>(m.voxel_size_m()),
          m.min_bound().x(), m.min_bound().y(), m.min_bound().z(),
          m.max_bound().x(), m.max_bound().y(), m.max_bound().z(),
          human_bytes(m.points().size()).c_str());
      }
    case v1::SensorData::kImage: {
        const auto & m = data.image();
        return format(
          "%ux%u %s -> %ux%u %s %s (src %s)", m.source_width(), m.source_height(),
          m.source_encoding().c_str(), m.width(), m.height(), image_format_name(m.format()),
          human_bytes(m.data().size()).c_str(), human_bytes(m.source_size_bytes()).c_str());
      }
    case v1::SensorData::kOdometry: {
        const auto & m = data.odometry();
        return format(
          "pos=[%.2f %.2f %.2f] vel=[%+.2f %+.2f %+.2f] child=%s",
          m.position().x(), m.position().y(), m.position().z(),
          m.linear_velocity().x(), m.linear_velocity().y(), m.linear_velocity().z(),
          m.child_frame_id().c_str());
      }
    case v1::SensorData::kRaw: {
        const auto & m = data.raw();
        return format(
          "%s (%s) %s", m.ros_type().c_str(), m.serialization_format().c_str(),
          human_bytes(m.data().size()).c_str());
      }
    case v1::SensorData::PAYLOAD_NOT_SET:
      break;
  }
  return "<empty payload>";
}

}  // namespace mission_link::protocol
