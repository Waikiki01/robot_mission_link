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

#ifndef MISSION_LINK_BRIDGE__IMAGE_CONVERTER_HPP_
#define MISSION_LINK_BRIDGE__IMAGE_CONVERTER_HPP_

#include <cstdint>
#include <string>

#include "mission_link/v1/mission_link.pb.h"
#include "sensor_msgs/msg/image.hpp"

namespace mission_link::bridge
{

struct ImageOptions
{
  enum class Format { kJpeg, kPng, kRaw, kMetadataOnly };

  Format format{Format::kJpeg};
  int jpeg_quality{75};    // 1..100
  int png_compression{3};  // 0..9
  /// Downscale (keeping aspect ratio) when wider than this; 0 = keep size.
  /// Ignored for kRaw, which is always forwarded untouched.
  uint32_t max_width{0};

  static bool parse_format(const std::string & text, Format & out);
};

/// Converts sensor_msgs/Image for transmission: JPEG/PNG compression with
/// optional downscaling (a raw 1920x1200 BGR frame is 6.9 MB; as a 960 px
/// JPEG it is ~60-120 kB), untouched raw pass-through, or metadata only.
///
/// Supports mono8/16, rgb8/bgr8, rgba8/bgra8, Bayer (rggb/bggr/gbrg/grbg 8)
/// and YUV422 (uyvy/yuyv). Buffer sizes are validated before any access.
class ImageConverter
{
public:
  explicit ImageConverter(ImageOptions options = {});

  bool convert(const sensor_msgs::msg::Image & in, v1::SensorData & out, std::string & error) const;

  const ImageOptions & options() const noexcept {return options_;}

private:
  ImageOptions options_;
};

}  // namespace mission_link::bridge

#endif  // MISSION_LINK_BRIDGE__IMAGE_CONVERTER_HPP_
