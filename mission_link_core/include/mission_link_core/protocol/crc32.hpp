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

#ifndef MISSION_LINK_CORE__PROTOCOL__CRC32_HPP_
#define MISSION_LINK_CORE__PROTOCOL__CRC32_HPP_

#include <cstddef>
#include <cstdint>

namespace mission_link::protocol
{

/// Incremental CRC-32 (IEEE 802.3, reflected polynomial 0xEDB88320).
///
/// Bit-compatible with zlib's crc32(), Python's zlib.crc32() and Go's
/// hash/crc32.ChecksumIEEE, so a server written in any language can verify
/// frames with its standard library. Implemented with slicing-by-8 (~1-2 GB/s)
/// so checksumming full LiDAR frames stays negligible.
class Crc32
{
public:
  void update(const void * data, std::size_t size) noexcept;
  uint32_t value() const noexcept {return ~state_;}
  void reset() noexcept {state_ = 0xFFFFFFFFu;}

private:
  uint32_t state_{0xFFFFFFFFu};
};

/// One-shot convenience wrapper.
uint32_t crc32(const void * data, std::size_t size) noexcept;

}  // namespace mission_link::protocol

#endif  // MISSION_LINK_CORE__PROTOCOL__CRC32_HPP_
