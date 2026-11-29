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

#ifndef MISSION_LINK_CORE__PROTOCOL__BYTE_ORDER_HPP_
#define MISSION_LINK_CORE__PROTOCOL__BYTE_ORDER_HPP_

#include <cstdint>
#include <cstring>

/// Explicit little-endian encoding helpers.
///
/// The wire format is defined as little-endian regardless of host byte order.
/// Using shifts (rather than memcpy of host integers) makes the encoding
/// correct on any architecture; compilers lower these to a single load/store
/// on little-endian targets (x86-64, AArch64).
namespace mission_link::protocol
{

inline void store_le16(uint8_t * p, uint16_t v) noexcept
{
  p[0] = static_cast<uint8_t>(v);
  p[1] = static_cast<uint8_t>(v >> 8);
}

inline void store_le32(uint8_t * p, uint32_t v) noexcept
{
  for (int i = 0; i < 4; ++i) {
    p[i] = static_cast<uint8_t>(v >> (8 * i));
  }
}

inline void store_le64(uint8_t * p, uint64_t v) noexcept
{
  for (int i = 0; i < 8; ++i) {
    p[i] = static_cast<uint8_t>(v >> (8 * i));
  }
}

inline uint16_t load_le16(const uint8_t * p) noexcept
{
  return static_cast<uint16_t>(p[0] | (p[1] << 8));
}

inline uint32_t load_le32(const uint8_t * p) noexcept
{
  uint32_t v = 0;
  for (int i = 3; i >= 0; --i) {
    v = (v << 8) | p[i];
  }
  return v;
}

inline uint64_t load_le64(const uint8_t * p) noexcept
{
  uint64_t v = 0;
  for (int i = 7; i >= 0; --i) {
    v = (v << 8) | p[i];
  }
  return v;
}

inline void store_le_f32(uint8_t * p, float f) noexcept
{
  static_assert(sizeof(float) == 4, "IEEE-754 binary32 required");
  uint32_t bits;
  std::memcpy(&bits, &f, sizeof(bits));
  store_le32(p, bits);
}

inline float load_le_f32(const uint8_t * p) noexcept
{
  const uint32_t bits = load_le32(p);
  float f;
  std::memcpy(&f, &bits, sizeof(f));
  return f;
}

}  // namespace mission_link::protocol

#endif  // MISSION_LINK_CORE__PROTOCOL__BYTE_ORDER_HPP_
