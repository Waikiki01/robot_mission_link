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

#include "mission_link_core/protocol/crc32.hpp"

namespace
{

// Bit-by-bit reference implementation used as an oracle.
uint32_t reference_crc32(const uint8_t * data, std::size_t size)
{
  uint32_t crc = 0xFFFFFFFFu;
  for (std::size_t i = 0; i < size; ++i) {
    crc ^= data[i];
    for (int k = 0; k < 8; ++k) {
      crc = (crc & 1u) ? (crc >> 1) ^ 0xEDB88320u : crc >> 1;
    }
  }
  return ~crc;
}

}  // namespace

using mission_link::protocol::Crc32;
using mission_link::protocol::crc32;

TEST(Crc32, KnownCheckValue)
{
  const std::string input = "123456789";
  EXPECT_EQ(crc32(input.data(), input.size()), 0xCBF43926u);  // standard check value
}

TEST(Crc32, EmptyInput)
{
  EXPECT_EQ(crc32(nullptr, 0), 0u);
}

TEST(Crc32, MatchesReferenceForAllLengthsAndAlignments)
{
  std::mt19937 rng(42);
  std::vector<uint8_t> buf(4096 + 16);
  for (auto & b : buf) {
    b = static_cast<uint8_t>(rng());
  }
  for (std::size_t offset = 0; offset < 8; ++offset) {
    for (std::size_t len : {0u, 1u, 7u, 8u, 9u, 15u, 16u, 63u, 1000u, 4096u}) {
      EXPECT_EQ(crc32(buf.data() + offset, len), reference_crc32(buf.data() + offset, len))
        << "offset=" << offset << " len=" << len;
    }
  }
}

TEST(Crc32, IncrementalEqualsOneShot)
{
  std::vector<uint8_t> buf(10007);
  for (std::size_t i = 0; i < buf.size(); ++i) {
    buf[i] = static_cast<uint8_t>(i * 31u + 7u);
  }
  Crc32 crc;
  std::size_t pos = 0;
  for (std::size_t chunk = 1; pos < buf.size(); chunk = chunk * 3 + 1) {
    const std::size_t n = std::min(chunk, buf.size() - pos);
    crc.update(buf.data() + pos, n);
    pos += n;
  }
  EXPECT_EQ(crc.value(), crc32(buf.data(), buf.size()));
}
