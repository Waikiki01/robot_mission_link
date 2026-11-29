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

#include "mission_link_core/protocol/frame.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <stdexcept>
#include <utility>

#include "mission_link_core/protocol/byte_order.hpp"
#include "mission_link_core/protocol/crc32.hpp"

namespace mission_link::protocol
{
namespace
{

constexpr std::size_t kPayloadCrcOffset = 20;
constexpr std::size_t kHeaderCrcOffset = 24;
constexpr std::array<uint8_t, 4> kMagicBytes{0x4D, 0x4C, 0x4E, 0x4B};  // "MLNK"
// Compact the receive buffer once this many consumed bytes accumulate.
constexpr std::size_t kCompactThreshold = 64 * 1024;

}  // namespace

const char * to_string(MessageType type) noexcept
{
  switch (type) {
    case MessageType::kHello: return "HELLO";
    case MessageType::kHelloAck: return "HELLO_ACK";
    case MessageType::kData: return "DATA";
    case MessageType::kAck: return "ACK";
    case MessageType::kHeartbeat: return "HEARTBEAT";
    case MessageType::kGoodbye: return "GOODBYE";
    case MessageType::kFragment: return "FRAGMENT";
  }
  return "UNKNOWN";
}

bool is_known_message_type(uint8_t raw) noexcept
{
  return raw >= static_cast<uint8_t>(MessageType::kHello) &&
         raw <= static_cast<uint8_t>(MessageType::kFragment);
}

void seal_frame(
  uint8_t * out, MessageType type, uint16_t flags, uint64_t sequence,
  uint32_t payload_size) noexcept
{
  store_le32(out + 0, kMagic);
  out[4] = kProtocolVersion;
  out[5] = static_cast<uint8_t>(type);
  store_le16(out + 6, flags);
  store_le64(out + 8, sequence);
  store_le32(out + 16, payload_size);

  store_le32(out + kPayloadCrcOffset, crc32(out + kHeaderSize, payload_size));
  store_le32(out + kHeaderCrcOffset, crc32(out, kHeaderCrcOffset));
}

std::vector<uint8_t> encode_frame(
  MessageType type, uint16_t flags, uint64_t sequence,
  const uint8_t * payload, std::size_t payload_size)
{
  if (payload_size > UINT32_MAX) {
    throw std::length_error("mission_link frame payload exceeds 4 GiB");
  }
  std::vector<uint8_t> out(kHeaderSize + payload_size);
  if (payload_size > 0) {
    std::memcpy(out.data() + kHeaderSize, payload, payload_size);
  }
  seal_frame(out.data(), type, flags, sequence, static_cast<uint32_t>(payload_size));
  return out;
}

std::vector<uint8_t> encode_fragment(
  const std::vector<uint8_t> & data_frame, uint32_t offset, uint32_t length)
{
  const uint32_t total = load_le32(data_frame.data() + 16);
  if (data_frame.size() < kHeaderSize + total || static_cast<uint64_t>(offset) + length > total) {
    throw std::out_of_range("encode_fragment: range outside the DATA payload");
  }
  std::vector<uint8_t> out(kHeaderSize + FragmentHeader::kSize + length);
  uint8_t * body = out.data() + kHeaderSize;
  store_le32(body, total);
  store_le32(body + 4, offset);
  std::memcpy(body + FragmentHeader::kSize, data_frame.data() + kHeaderSize + offset, length);
  seal_frame(
    out.data(), MessageType::kFragment, load_le16(data_frame.data() + 6),
    load_le64(data_frame.data() + 8),
    static_cast<uint32_t>(FragmentHeader::kSize + length));
  return out;
}

bool parse_fragment(const Frame & frame, FragmentHeader & header)
{
  if (frame.payload.size() < FragmentHeader::kSize) {
    return false;
  }
  header.total_size = load_le32(frame.payload.data());
  header.offset = load_le32(frame.payload.data() + 4);
  const uint64_t length = frame.payload.size() - FragmentHeader::kSize;
  return length > 0 && static_cast<uint64_t>(header.offset) + length <= header.total_size;
}

FrameDecoder::FrameDecoder(uint32_t max_payload_size)
: max_payload_size_(max_payload_size)
{
  buffer_.reserve(64 * 1024);
}

void FrameDecoder::feed(const uint8_t * data, std::size_t size)
{
  if (size == 0) {
    return;
  }
  compact();
  buffer_.insert(buffer_.end(), data, data + size);
}

void FrameDecoder::reset()
{
  buffer_.clear();
  read_pos_ = 0;
}

void FrameDecoder::discard(std::size_t n) noexcept
{
  read_pos_ += n;
  stats_.bytes_discarded += n;
}

void FrameDecoder::compact()
{
  if (read_pos_ == 0) {
    return;
  }
  if (read_pos_ == buffer_.size()) {
    buffer_.clear();
    read_pos_ = 0;
  } else if (read_pos_ >= kCompactThreshold || read_pos_ * 2 >= buffer_.size()) {
    buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(read_pos_));
    read_pos_ = 0;
  }
}

std::optional<Frame> FrameDecoder::next()
{
  while (true) {
    const std::size_t available = buffer_.size() - read_pos_;
    if (available < kMagicBytes.size()) {
      return std::nullopt;
    }
    const uint8_t * p = buffer_.data() + read_pos_;

    // 1. Synchronise on the magic word.
    if (load_le32(p) != kMagic) {
      const auto * end = buffer_.data() + buffer_.size();
      const auto * hit = std::search(p + 1, end, kMagicBytes.begin(), kMagicBytes.end());
      if (hit == end) {
        // Keep the last 3 bytes: they may be the start of a split magic word.
        discard(available - (kMagicBytes.size() - 1));
        return std::nullopt;
      }
      discard(static_cast<std::size_t>(hit - p));
      continue;
    }
    if (available < kHeaderSize) {
      return std::nullopt;
    }

    // 2. Header integrity first: never wait for a payload whose length field
    //    may itself be corrupt.
    if (crc32(p, kHeaderCrcOffset) != load_le32(p + kHeaderCrcOffset)) {
      ++stats_.header_crc_errors;
      discard(1);
      continue;
    }

    // 3. Validate header fields before trusting payload_size.
    FrameHeader header;
    header.version = p[4];
    const uint8_t raw_type = p[5];
    header.flags = load_le16(p + 6);
    header.sequence = load_le64(p + 8);
    header.payload_size = load_le32(p + 16);
    header.payload_crc = load_le32(p + kPayloadCrcOffset);

    if (header.version != kProtocolVersion) {
      ++stats_.bad_version;
      discard(1);
      continue;
    }
    if (!is_known_message_type(raw_type)) {
      ++stats_.bad_type;
      discard(1);
      continue;
    }
    if (header.payload_size > max_payload_size_) {
      ++stats_.oversize_frames;
      discard(1);
      continue;
    }
    header.type = static_cast<MessageType>(raw_type);

    const std::size_t frame_size = kHeaderSize + header.payload_size;
    if (available < frame_size) {
      return std::nullopt;  // wait for the rest of the frame
    }

    // 4. Payload integrity.
    if (crc32(p + kHeaderSize, header.payload_size) != header.payload_crc) {
      ++stats_.crc_errors;
      discard(1);
      continue;
    }

    Frame frame;
    frame.header = header;
    frame.payload.assign(p + kHeaderSize, p + frame_size);
    read_pos_ += frame_size;
    ++stats_.frames;
    return frame;
  }
}

}  // namespace mission_link::protocol
