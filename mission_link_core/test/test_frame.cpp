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

#include <cstdint>
#include <random>
#include <string>
#include <vector>

#include "mission_link/v1/mission_link.pb.h"
#include "mission_link_core/protocol/byte_order.hpp"
#include "mission_link_core/protocol/codec.hpp"
#include "mission_link_core/protocol/crc32.hpp"
#include "mission_link_core/protocol/frame.hpp"

namespace ml = mission_link;
using ml::protocol::Frame;
using ml::protocol::FrameDecoder;
using ml::protocol::MessageType;

namespace
{

std::vector<uint8_t> make_frame(uint64_t seq, const std::string & payload, uint16_t flags = 0)
{
  return ml::protocol::encode_frame(
    MessageType::kData, flags, seq, reinterpret_cast<const uint8_t *>(payload.data()),
    payload.size());
}

std::string payload_of(const Frame & f)
{
  return std::string(f.payload.begin(), f.payload.end());
}

}  // namespace

TEST(Frame, HeaderLayoutIsLittleEndianAndStable)
{
  const auto bytes = make_frame(0x0102030405060708ull, "abc", ml::protocol::flags::kAckRequired);
  ASSERT_EQ(bytes.size(), ml::protocol::kHeaderSize + 3);
  // "MLNK" magic on the wire.
  EXPECT_EQ(bytes[0], 'M');
  EXPECT_EQ(bytes[1], 'L');
  EXPECT_EQ(bytes[2], 'N');
  EXPECT_EQ(bytes[3], 'K');
  EXPECT_EQ(bytes[4], ml::protocol::kProtocolVersion);
  EXPECT_EQ(bytes[5], static_cast<uint8_t>(MessageType::kData));
  EXPECT_EQ(ml::protocol::load_le16(&bytes[6]), ml::protocol::flags::kAckRequired);
  EXPECT_EQ(bytes[8], 0x08);  // least significant byte first
  EXPECT_EQ(ml::protocol::load_le64(&bytes[8]), 0x0102030405060708ull);
  EXPECT_EQ(ml::protocol::load_le32(&bytes[16]), 3u);
}

TEST(FrameDecoder, RoundTripSingleFrame)
{
  FrameDecoder dec;
  const auto bytes = make_frame(42, "hello", ml::protocol::flags::kAckRequired);
  dec.feed(bytes.data(), bytes.size());
  auto f = dec.next();
  ASSERT_TRUE(f.has_value());
  EXPECT_EQ(f->header.sequence, 42u);
  EXPECT_EQ(f->header.type, MessageType::kData);
  EXPECT_TRUE(f->header.ack_required());
  EXPECT_EQ(payload_of(*f), "hello");
  EXPECT_FALSE(dec.next().has_value());
  EXPECT_EQ(dec.buffered_bytes(), 0u);
}

TEST(FrameDecoder, EmptyPayload)
{
  FrameDecoder dec;
  const auto bytes = make_frame(1, "");
  dec.feed(bytes.data(), bytes.size());
  auto f = dec.next();
  ASSERT_TRUE(f.has_value());
  EXPECT_TRUE(f->payload.empty());
}

TEST(FrameDecoder, ByteByByteFeeding)
{
  FrameDecoder dec;
  std::vector<uint8_t> stream;
  for (uint64_t i = 0; i < 20; ++i) {
    const auto b = make_frame(i, "payload-" + std::to_string(i));
    stream.insert(stream.end(), b.begin(), b.end());
  }
  std::vector<Frame> out;
  for (uint8_t byte : stream) {
    dec.feed(&byte, 1);
    while (auto f = dec.next()) {
      out.push_back(std::move(*f));
    }
  }
  ASSERT_EQ(out.size(), 20u);
  for (uint64_t i = 0; i < 20; ++i) {
    EXPECT_EQ(out[i].header.sequence, i);
    EXPECT_EQ(payload_of(out[i]), "payload-" + std::to_string(i));
  }
  EXPECT_EQ(dec.stats().bytes_discarded, 0u);
}

TEST(FrameDecoder, ResynchronisesAfterGarbage)
{
  FrameDecoder dec;
  std::vector<uint8_t> stream = {0x00, 0x11, 'M', 'L', 0x22, 0x33};  // includes a partial magic
  const auto good = make_frame(7, "ok");
  stream.insert(stream.end(), good.begin(), good.end());
  dec.feed(stream.data(), stream.size());
  auto f = dec.next();
  ASSERT_TRUE(f.has_value());
  EXPECT_EQ(f->header.sequence, 7u);
  EXPECT_EQ(dec.stats().bytes_discarded, 6u);
}

TEST(FrameDecoder, SkipsCorruptedFrameAndRecovers)
{
  FrameDecoder dec;
  auto bad = make_frame(1, "corrupt me");
  bad[ml::protocol::kHeaderSize + 2] ^= 0xFF;  // flip payload bits -> CRC mismatch
  const auto good = make_frame(2, "fine");
  std::vector<uint8_t> stream(bad);
  stream.insert(stream.end(), good.begin(), good.end());
  dec.feed(stream.data(), stream.size());
  auto f = dec.next();
  ASSERT_TRUE(f.has_value());
  EXPECT_EQ(f->header.sequence, 2u);
  EXPECT_EQ(payload_of(*f), "fine");
  EXPECT_EQ(dec.stats().crc_errors, 1u);
}

TEST(FrameDecoder, CorruptedHeaderSequenceIsDetected)
{
  FrameDecoder dec;
  auto bad = make_frame(1, "x");
  bad[9] ^= 0x01;  // sequence is covered by the header CRC
  dec.feed(bad.data(), bad.size());
  EXPECT_FALSE(dec.next().has_value());
  EXPECT_EQ(dec.stats().header_crc_errors, 1u);
}

TEST(FrameDecoder, CorruptedLengthFieldDoesNotStallTheStream)
{
  // A bit flip that inflates payload_size must be rejected at once (header
  // CRC), not after waiting for megabytes that will never arrive.
  FrameDecoder dec;
  auto bad = make_frame(1, "abc");
  bad[18] ^= 0x10;  // payload_size += 1 MiB
  const auto good = make_frame(2, "next");
  std::vector<uint8_t> stream(bad);
  stream.insert(stream.end(), good.begin(), good.end());
  dec.feed(stream.data(), stream.size());
  auto f = dec.next();
  ASSERT_TRUE(f.has_value());
  EXPECT_EQ(f->header.sequence, 2u);
  EXPECT_EQ(dec.stats().header_crc_errors, 1u);
}

TEST(Fragment, EncodeAndParseRoundTrip)
{
  const auto data = make_frame(77, "0123456789", ml::protocol::flags::kAckRequired);
  const auto frag = ml::protocol::encode_fragment(data, 4, 3);
  FrameDecoder dec;
  dec.feed(frag.data(), frag.size());
  auto f = dec.next();
  ASSERT_TRUE(f.has_value());
  EXPECT_EQ(f->header.type, MessageType::kFragment);
  EXPECT_EQ(f->header.sequence, 77u);
  EXPECT_TRUE(f->header.ack_required());
  ml::protocol::FragmentHeader fh;
  ASSERT_TRUE(ml::protocol::parse_fragment(*f, fh));
  EXPECT_EQ(fh.total_size, 10u);
  EXPECT_EQ(fh.offset, 4u);
  EXPECT_EQ(
    std::string(f->payload.begin() + ml::protocol::FragmentHeader::kSize, f->payload.end()),
    "456");
  EXPECT_THROW(ml::protocol::encode_fragment(data, 8, 5), std::out_of_range);
}

TEST(FrameDecoder, RejectsOversizedLengthWithoutWaitingForIt)
{
  FrameDecoder dec(1024);
  auto bad = make_frame(1, std::string(2000, 'a'));
  const auto good = make_frame(2, "small");
  std::vector<uint8_t> stream(bad.begin(), bad.begin() + ml::protocol::kHeaderSize);
  stream.insert(stream.end(), good.begin(), good.end());
  dec.feed(stream.data(), stream.size());
  auto f = dec.next();
  ASSERT_TRUE(f.has_value());
  EXPECT_EQ(f->header.sequence, 2u);
  EXPECT_GE(dec.stats().oversize_frames, 1u);
}

TEST(FrameDecoder, RejectsUnknownVersionAndType)
{
  FrameDecoder dec;
  // Re-seal the header CRC so the version/type checks themselves are tested.
  auto reseal = [](std::vector<uint8_t> & f) {
      ml::protocol::store_le32(&f[24], ml::protocol::crc32(f.data(), 24));
    };
  auto v = make_frame(1, "v");
  v[4] = 99;
  reseal(v);
  auto t = make_frame(2, "t");
  t[5] = 200;
  reseal(t);
  const auto good = make_frame(3, "g");
  std::vector<uint8_t> stream(v);
  stream.insert(stream.end(), t.begin(), t.end());
  stream.insert(stream.end(), good.begin(), good.end());
  dec.feed(stream.data(), stream.size());
  auto f = dec.next();
  ASSERT_TRUE(f.has_value());
  EXPECT_EQ(f->header.sequence, 3u);
  EXPECT_EQ(dec.stats().bad_version, 1u);
  EXPECT_EQ(dec.stats().bad_type, 1u);
}

TEST(FrameDecoder, RandomNoiseNeverCrashesAndValidFramesSurvive)
{
  std::mt19937 rng(1234);
  FrameDecoder dec(64 * 1024);
  std::vector<uint8_t> stream;
  int expected = 0;
  for (int i = 0; i < 300; ++i) {
    if (rng() % 3 == 0) {
      const std::size_t n = rng() % 200;
      for (std::size_t k = 0; k < n; ++k) {
        stream.push_back(static_cast<uint8_t>(rng()));
      }
    } else {
      const auto f = make_frame(static_cast<uint64_t>(i), std::string(rng() % 300, 'z'));
      stream.insert(stream.end(), f.begin(), f.end());
      ++expected;
    }
  }
  int got = 0;
  std::size_t pos = 0;
  while (pos < stream.size()) {
    const std::size_t n = std::min<std::size_t>(1 + rng() % 977, stream.size() - pos);
    dec.feed(stream.data() + pos, n);
    pos += n;
    while (dec.next()) {
      ++got;
    }
  }
  // Noise can (very rarely) swallow an adjacent frame by faking a header;
  // the decoder must recover and keep nearly everything.
  EXPECT_GE(got, expected - 2);
  EXPECT_LE(got, expected);
}

TEST(Codec, EncodesProtobufIntoVerifiedFrame)
{
  ml::v1::SensorData data;
  data.set_channel_id(3);
  data.set_capture_time_ns(123456789);
  auto * imu = data.mutable_imu();
  imu->mutable_linear_acceleration()->set_z(9.81);

  auto bytes = ml::protocol::encode_message(MessageType::kData, 0, 99, data);
  ASSERT_TRUE(bytes.has_value());
  FrameDecoder dec;
  dec.feed(bytes->data(), bytes->size());
  auto f = dec.next();
  ASSERT_TRUE(f.has_value());

  ml::v1::SensorData decoded;
  ASSERT_TRUE(ml::protocol::decode_payload(*f, decoded));
  EXPECT_EQ(decoded.channel_id(), 3u);
  EXPECT_EQ(decoded.capture_time_ns(), 123456789);
  EXPECT_DOUBLE_EQ(decoded.imu().linear_acceleration().z(), 9.81);
  EXPECT_STREQ(ml::protocol::payload_name(decoded), "Imu");
  EXPECT_NE(ml::protocol::describe(decoded).find("+9.81"), std::string::npos);
}

TEST(Codec, RejectsPayloadAboveLimit)
{
  ml::v1::SensorData data;
  data.mutable_raw()->set_data(std::string(4096, 'x'));
  EXPECT_FALSE(ml::protocol::encode_message(MessageType::kData, 0, 1, data, 1024).has_value());
}
