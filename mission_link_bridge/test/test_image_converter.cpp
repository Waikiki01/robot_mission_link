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

#include <cstring>
#include <string>
#include <vector>

#include "opencv2/core.hpp"
#include "opencv2/imgcodecs.hpp"

#include "mission_link_bridge/image_converter.hpp"

namespace mb = mission_link::bridge;
namespace v1 = mission_link::v1;

namespace
{

sensor_msgs::msg::Image make_image(
  uint32_t w, uint32_t h, const std::string & encoding,
  uint32_t bytes_per_pixel)
{
  sensor_msgs::msg::Image img;
  img.width = w;
  img.height = h;
  img.encoding = encoding;
  img.step = w * bytes_per_pixel + 8;  // row padding must be honoured
  img.data.resize(static_cast<std::size_t>(img.step) * h);
  for (std::size_t k = 0; k < img.data.size(); ++k) {
    img.data[k] = static_cast<uint8_t>(k * 7);
  }
  return img;
}

cv::Mat decode(const v1::Image & img)
{
  const std::vector<uint8_t> buf(img.data().begin(), img.data().end());
  return cv::imdecode(buf, cv::IMREAD_UNCHANGED);
}

}  // namespace

TEST(ImageConverter, JpegFromBgr8)
{
  mb::ImageConverter conv;
  v1::SensorData out;
  std::string err;
  ASSERT_TRUE(conv.convert(make_image(64, 48, "bgr8", 3), out, err)) << err;
  const auto & img = out.image();
  EXPECT_EQ(img.format(), v1::Image::FORMAT_JPEG);
  EXPECT_EQ(img.width(), 64u);
  EXPECT_EQ(img.height(), 48u);
  EXPECT_EQ(img.source_encoding(), "bgr8");
  const cv::Mat decoded = decode(img);
  EXPECT_EQ(decoded.cols, 64);
  EXPECT_EQ(decoded.rows, 48);
}

TEST(ImageConverter, DownscalesKeepingAspectRatio)
{
  mb::ImageOptions o;
  o.max_width = 32;
  mb::ImageConverter conv(o);
  v1::SensorData out;
  std::string err;
  ASSERT_TRUE(conv.convert(make_image(128, 80, "rgb8", 3), out, err)) << err;
  EXPECT_EQ(out.image().width(), 32u);
  EXPECT_EQ(out.image().height(), 20u);
  EXPECT_EQ(out.image().source_width(), 128u);
}

TEST(ImageConverter, Mono16ToPngIsLossless)
{
  mb::ImageOptions o;
  o.format = mb::ImageOptions::Format::kPng;
  mb::ImageConverter conv(o);
  auto img = make_image(16, 8, "mono16", 2);
  v1::SensorData out;
  std::string err;
  ASSERT_TRUE(conv.convert(img, out, err)) << err;
  const cv::Mat decoded = decode(out.image());
  ASSERT_EQ(decoded.type(), CV_16UC1);
  uint16_t first;
  std::memcpy(&first, img.data.data(), 2);
  EXPECT_EQ(decoded.at<uint16_t>(0, 0), first);
}

TEST(ImageConverter, BayerAndYuvAreDemosaiced)
{
  mb::ImageConverter conv;
  v1::SensorData out;
  std::string err;
  ASSERT_TRUE(conv.convert(make_image(32, 32, "bayer_rggb8", 1), out, err)) << err;
  ASSERT_TRUE(conv.convert(make_image(32, 32, "yuv422", 2), out, err)) << err;
  EXPECT_EQ(decode(out.image()).channels(), 3);
}

TEST(ImageConverter, RawIsForwardedUntouched)
{
  mb::ImageOptions o;
  o.format = mb::ImageOptions::Format::kRaw;
  mb::ImageConverter conv(o);
  const auto img = make_image(10, 4, "mono8", 1);
  v1::SensorData out;
  std::string err;
  ASSERT_TRUE(conv.convert(img, out, err)) << err;
  EXPECT_EQ(out.image().format(), v1::Image::FORMAT_RAW);
  EXPECT_EQ(out.image().raw_step(), img.step);
  EXPECT_EQ(out.image().data().size(), img.data.size());
}

TEST(ImageConverter, MetadataOnlyCarriesNoPixels)
{
  mb::ImageOptions o;
  o.format = mb::ImageOptions::Format::kMetadataOnly;
  mb::ImageConverter conv(o);
  v1::SensorData out;
  std::string err;
  ASSERT_TRUE(conv.convert(make_image(1920, 1200, "bgr8", 3), out, err)) << err;
  EXPECT_EQ(out.image().format(), v1::Image::FORMAT_METADATA_ONLY);
  EXPECT_TRUE(out.image().data().empty());
  EXPECT_EQ(out.image().source_width(), 1920u);
}

TEST(ImageConverter, RejectsMalformedImages)
{
  mb::ImageConverter conv;
  v1::SensorData out;
  std::string err;
  auto truncated = make_image(64, 48, "bgr8", 3);
  truncated.data.resize(100);
  EXPECT_FALSE(conv.convert(truncated, out, err));

  auto narrow_step = make_image(64, 48, "bgr8", 3);
  narrow_step.step = 10;
  EXPECT_FALSE(conv.convert(narrow_step, out, err));

  EXPECT_FALSE(conv.convert(make_image(8, 8, "32FC7", 4), out, err));
  EXPECT_FALSE(conv.convert(make_image(0, 8, "bgr8", 3), out, err));
}

TEST(ImageConverter, OptionValidation)
{
  mb::ImageOptions o;
  o.jpeg_quality = 0;
  EXPECT_THROW(mb::ImageConverter{o}, std::invalid_argument);
  mb::ImageOptions::Format f;
  EXPECT_TRUE(mb::ImageOptions::parse_format("png", f));
  EXPECT_EQ(f, mb::ImageOptions::Format::kPng);
  EXPECT_FALSE(mb::ImageOptions::parse_format("gif", f));
}
