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

#ifndef MISSION_LINK_CORE__PROTOCOL__FRAME_HPP_
#define MISSION_LINK_CORE__PROTOCOL__FRAME_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

/// Mission Link framing layer.
///
/// A TCP connection is a byte stream; this layer turns it into a sequence of
/// self-delimiting, integrity-checked frames:
///
///   offset size field
///   ------ ---- ----------------------------------------------------------
///        0    4 magic          0x4B4E4C4D ("MLNK" as bytes on the wire)
///        4    1 version        protocol version (currently 1)
///        5    1 type           MessageType
///        6    2 flags          bit 0: ACK_REQUIRED
///        8    8 sequence       per-session, monotonically increasing
///       16    4 payload_size   bytes following the header
///       20    4 payload_crc    CRC-32 of the payload
///       24    4 header_crc     CRC-32 of header bytes [0, 24)
///       28    N payload        protobuf message selected by `type`
///
/// All integers are little-endian. The header has its own CRC so a corrupted
/// payload_size is rejected immediately, instead of stalling the stream while
/// the decoder waits for up to max_payload_size bytes that will never form a
/// valid frame. Magic + CRCs let the decoder re-synchronise on the next frame
/// boundary instead of tearing down the session.
namespace mission_link::protocol
{

inline constexpr uint32_t kMagic = 0x4B4E4C4Du;
inline constexpr uint8_t kProtocolVersion = 1;
inline constexpr std::size_t kHeaderSize = 28;
inline constexpr uint32_t kDefaultMaxPayloadSize = 16u * 1024u * 1024u;

enum class MessageType : uint8_t
{
  kHello = 1,
  kHelloAck = 2,
  kData = 3,
  kAck = 4,
  kHeartbeat = 5,
  kGoodbye = 6,
  /// One piece of a large DATA frame (see FragmentHeader). Lets the sender
  /// interleave higher-priority frames between fragments.
  kFragment = 7,
};

namespace flags
{
/// Receiver must acknowledge this frame's sequence number with an ACK frame.
inline constexpr uint16_t kAckRequired = 0x0001;
}  // namespace flags

/// Prefix of every FRAGMENT payload (8 bytes, little-endian), followed by
/// the fragment bytes. The frame header's sequence and flags are those of the
/// logical DATA frame. Fragments of one frame are sent in order; fragments of
/// different frames may interleave.
struct FragmentHeader
{
  static constexpr std::size_t kSize = 8;
  uint32_t total_size{0};  // payload size of the reassembled DATA frame
  uint32_t offset{0};      // position of this fragment within it
};

const char * to_string(MessageType type) noexcept;
bool is_known_message_type(uint8_t raw) noexcept;

struct FrameHeader
{
  uint8_t version{kProtocolVersion};
  MessageType type{MessageType::kData};
  uint16_t flags{0};
  uint64_t sequence{0};
  uint32_t payload_size{0};
  uint32_t payload_crc{0};

  bool ack_required() const noexcept {return (flags & flags::kAckRequired) != 0;}
};

struct Frame
{
  FrameHeader header;
  std::vector<uint8_t> payload;
};

/// Writes the header for `payload` into `out[0, kHeaderSize)` and computes the
/// CRC. `out` must hold kHeaderSize + payload_size bytes with the payload
/// already in place at offset kHeaderSize (avoids copying large payloads).
void seal_frame(
  uint8_t * out, MessageType type, uint16_t flags, uint64_t sequence,
  uint32_t payload_size) noexcept;

/// Allocates and returns a complete encoded frame.
std::vector<uint8_t> encode_frame(
  MessageType type, uint16_t flags, uint64_t sequence,
  const uint8_t * payload, std::size_t payload_size);

/// Builds the FRAGMENT frame carrying bytes [offset, offset + length) of a
/// sealed DATA frame's payload (`data_frame` = header + payload).
std::vector<uint8_t> encode_fragment(
  const std::vector<uint8_t> & data_frame, uint32_t offset, uint32_t length);

/// Parses the FragmentHeader of a FRAGMENT frame. False if the payload is too
/// short or the fragment does not fit inside total_size.
bool parse_fragment(const Frame & frame, FragmentHeader & header);

/// Incremental, allocation-conscious stream decoder.
///
/// Feed arbitrary chunks as they arrive from the socket and pull complete,
/// verified frames with next(). Malformed input (bad magic, unsupported
/// version, oversized length, CRC mismatch) is skipped byte-by-byte until the
/// next valid frame boundary; it is counted but never throws.
class FrameDecoder
{
public:
  struct Stats
  {
    uint64_t frames{0};
    uint64_t bytes_discarded{0};
    uint64_t crc_errors{0};         // payload CRC mismatches
    uint64_t header_crc_errors{0};
    uint64_t oversize_frames{0};
    uint64_t bad_version{0};
    uint64_t bad_type{0};
  };

  explicit FrameDecoder(uint32_t max_payload_size = kDefaultMaxPayloadSize);

  void feed(const uint8_t * data, std::size_t size);
  std::optional<Frame> next();

  void reset();
  std::size_t buffered_bytes() const noexcept {return buffer_.size() - read_pos_;}
  const Stats & stats() const noexcept {return stats_;}

private:
  void discard(std::size_t n) noexcept;
  void compact();

  uint32_t max_payload_size_;
  std::vector<uint8_t> buffer_;
  std::size_t read_pos_{0};
  Stats stats_;
};

}  // namespace mission_link::protocol

#endif  // MISSION_LINK_CORE__PROTOCOL__FRAME_HPP_
