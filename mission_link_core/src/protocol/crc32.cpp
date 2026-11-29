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

#include "mission_link_core/protocol/crc32.hpp"

#include <array>

#include "mission_link_core/protocol/byte_order.hpp"

namespace mission_link::protocol
{
namespace
{

using Table = std::array<std::array<uint32_t, 256>, 8>;

constexpr Table make_tables()
{
  Table t{};
  for (uint32_t i = 0; i < 256; ++i) {
    uint32_t c = i;
    for (int k = 0; k < 8; ++k) {
      c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
    }
    t[0][i] = c;
  }
  for (uint32_t i = 0; i < 256; ++i) {
    for (std::size_t s = 1; s < 8; ++s) {
      t[s][i] = (t[s - 1][i] >> 8) ^ t[0][t[s - 1][i] & 0xFFu];
    }
  }
  return t;
}

constexpr Table kTables = make_tables();

}  // namespace

void Crc32::update(const void * data, std::size_t size) noexcept
{
  const auto * p = static_cast<const uint8_t *>(data);
  uint32_t c = state_;

  // Slicing-by-8: process 8 bytes per iteration. load_le32 keeps this correct
  // on big-endian hosts as well.
  while (size >= 8) {
    const uint32_t lo = load_le32(p) ^ c;
    const uint32_t hi = load_le32(p + 4);
    c = kTables[7][lo & 0xFFu] ^ kTables[6][(lo >> 8) & 0xFFu] ^
      kTables[5][(lo >> 16) & 0xFFu] ^ kTables[4][lo >> 24] ^
      kTables[3][hi & 0xFFu] ^ kTables[2][(hi >> 8) & 0xFFu] ^
      kTables[1][(hi >> 16) & 0xFFu] ^ kTables[0][hi >> 24];
    p += 8;
    size -= 8;
  }
  while (size-- > 0) {
    c = kTables[0][(c ^ *p++) & 0xFFu] ^ (c >> 8);
  }
  state_ = c;
}

uint32_t crc32(const void * data, std::size_t size) noexcept
{
  Crc32 crc;
  crc.update(data, size);
  return crc.value();
}

}  // namespace mission_link::protocol
