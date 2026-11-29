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

#include "mission_link_bridge/image_converter.hpp"

#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#include "opencv2/core.hpp"
#include "opencv2/imgcodecs.hpp"
#include "opencv2/imgproc.hpp"

#include "mission_link_bridge/conversions.hpp"
#include "sensor_msgs/image_encodings.hpp"

namespace mission_link::bridge
{
namespace
{

namespace enc = sensor_msgs::image_encodings;

struct EncodingInfo
{
  int cv_type{-1};
  int to_bgr{-1};  // cv::COLOR_* code converting to BGR, -1 = already BGR/gray
  bool sixteen_bit{false};
};

bool lookup_encoding(const std::string & e, EncodingInfo & info)
{
  if (e == enc::MONO8 || e == enc::TYPE_8UC1) {
    info = {CV_8UC1, -1, false};
  } else if (e == enc::MONO16 || e == enc::TYPE_16UC1) {
    info = {CV_16UC1, -1, true};
  } else if (e == enc::BGR8 || e == enc::TYPE_8UC3) {
    info = {CV_8UC3, -1, false};
  } else if (e == enc::RGB8) {
    info = {CV_8UC3, cv::COLOR_RGB2BGR, false};
  } else if (e == enc::BGRA8) {
    info = {CV_8UC4, cv::COLOR_BGRA2BGR, false};
  } else if (e == enc::RGBA8) {
    info = {CV_8UC4, cv::COLOR_RGBA2BGR, false};
    // OpenCV names Bayer patterns by the 2nd row; this mapping matches cv_bridge.
  } else if (e == enc::BAYER_RGGB8) {
    info = {CV_8UC1, cv::COLOR_BayerBG2BGR, false};
  } else if (e == enc::BAYER_BGGR8) {
    info = {CV_8UC1, cv::COLOR_BayerRG2BGR, false};
  } else if (e == enc::BAYER_GBRG8) {
    info = {CV_8UC1, cv::COLOR_BayerGR2BGR, false};
  } else if (e == enc::BAYER_GRBG8) {
    info = {CV_8UC1, cv::COLOR_BayerGB2BGR, false};
  } else if (e == enc::YUV422 || e == "uyvy") {
    info = {CV_8UC2, cv::COLOR_YUV2BGR_UYVY, false};
  } else if (e == enc::YUV422_YUY2 || e == "yuyv") {
    info = {CV_8UC2, cv::COLOR_YUV2BGR_YUY2, false};
  } else {
    return false;
  }
  return true;
}

bool host_is_big_endian()
{
  const uint16_t probe = 0x0102;
  uint8_t first;
  std::memcpy(&first, &probe, 1);
  return first == 0x01;
}

}  // namespace

bool ImageOptions::parse_format(const std::string & text, Format & out)
{
  if (text == "jpeg" || text == "jpg") {
    out = Format::kJpeg;
  } else if (text == "png") {
    out = Format::kPng;
  } else if (text == "raw") {
    out = Format::kRaw;
  } else if (text == "metadata" || text == "metadata_only") {
    out = Format::kMetadataOnly;
  } else {
    return false;
  }
  return true;
}

ImageConverter::ImageConverter(ImageOptions options)
: options_(options)
{
  if (options_.jpeg_quality < 1 || options_.jpeg_quality > 100) {
    throw std::invalid_argument("ImageOptions: jpeg_quality must be within 1..100");
  }
  if (options_.png_compression < 0 || options_.png_compression > 9) {
    throw std::invalid_argument("ImageOptions: png_compression must be within 0..9");
  }
}

bool ImageConverter::convert(
  const sensor_msgs::msg::Image & in, v1::SensorData & out, std::string & error) const
{
  if (in.width == 0 || in.height == 0) {
    error = "image has zero width or height";
    return false;
  }
  if (static_cast<uint64_t>(in.step) * in.height > in.data.size()) {
    error = "image data shorter than step * height (truncated message)";
    return false;
  }

  auto & img = *out.mutable_image();
  convert_header(in.header, *img.mutable_header());
  img.set_source_encoding(in.encoding);
  img.set_source_width(in.width);
  img.set_source_height(in.height);
  img.set_source_size_bytes(static_cast<uint32_t>(in.data.size()));

  if (options_.format == ImageOptions::Format::kMetadataOnly) {
    img.set_format(v1::Image::FORMAT_METADATA_ONLY);
    return true;
  }
  if (options_.format == ImageOptions::Format::kRaw) {
    img.set_format(v1::Image::FORMAT_RAW);
    img.set_width(in.width);
    img.set_height(in.height);
    img.set_raw_encoding(in.encoding);
    img.set_raw_step(in.step);
    img.set_data(in.data.data(), static_cast<std::size_t>(in.step) * in.height);
    return true;
  }

  EncodingInfo info;
  if (!lookup_encoding(in.encoding, info)) {
    error = "unsupported image encoding '" + in.encoding + "' for compression";
    return false;
  }
  const std::size_t elem = CV_ELEM_SIZE(info.cv_type);
  if (static_cast<uint64_t>(in.width) * elem > in.step) {
    error = "image step smaller than width * bytes_per_pixel";
    return false;
  }
  if (info.sixteen_bit && in.is_bigendian != host_is_big_endian()) {
    error = "16-bit image endianness differs from host";
    return false;
  }

  try {
    // Zero-copy view of the ROS buffer; never written to.
    const cv::Mat src(
      static_cast<int>(in.height), static_cast<int>(in.width), info.cv_type,
      const_cast<uint8_t *>(in.data.data()), in.step);
    cv::Mat work;
    if (info.to_bgr >= 0) {
      cv::cvtColor(src, work, info.to_bgr);
    } else {
      work = src;
    }
    const bool jpeg = options_.format == ImageOptions::Format::kJpeg;
    if (jpeg && info.sixteen_bit) {
      work.convertTo(work, CV_8U, 1.0 / 256.0);  // JPEG is 8-bit only
    }
    if (options_.max_width > 0 && static_cast<uint32_t>(work.cols) > options_.max_width) {
      const double scale = static_cast<double>(options_.max_width) / work.cols;
      cv::Mat resized;
      cv::resize(work, resized, cv::Size(), scale, scale, cv::INTER_AREA);
      work = resized;
    }

    std::vector<uint8_t> encoded;
    const std::vector<int> params = jpeg ?
      std::vector<int>{cv::IMWRITE_JPEG_QUALITY, options_.jpeg_quality} :
    std::vector<int>{cv::IMWRITE_PNG_COMPRESSION, options_.png_compression};
    if (!cv::imencode(jpeg ? ".jpg" : ".png", work, encoded, params)) {
      error = "image encoding failed";
      return false;
    }
    img.set_format(jpeg ? v1::Image::FORMAT_JPEG : v1::Image::FORMAT_PNG);
    img.set_width(static_cast<uint32_t>(work.cols));
    img.set_height(static_cast<uint32_t>(work.rows));
    img.set_data(encoded.data(), encoded.size());
  } catch (const cv::Exception & e) {
    error = std::string("OpenCV: ") + e.what();
    return false;
  }
  return true;
}

}  // namespace mission_link::bridge
