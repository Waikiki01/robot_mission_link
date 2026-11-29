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

#include "mission_link_bridge/rate_limiter.hpp"

using mission_link::bridge::RateLimiter;

TEST(RateLimiter, DisabledAllowsEverything)
{
  RateLimiter r(0.0);
  EXPECT_FALSE(r.enabled());
  for (int i = 0; i < 100; ++i) {
    EXPECT_TRUE(r.allow(i));
  }
}

TEST(RateLimiter, LongRunRateMatchesLimit)
{
  RateLimiter r(10.0);  // 100 ms period
  int accepted = 0;
  // 100 Hz input for ten seconds.
  for (int64_t t = 0; t < 10'000'000'000; t += 10'000'000) {
    accepted += r.allow(t) ? 1 : 0;
  }
  EXPECT_GE(accepted, 100);
  EXPECT_LE(accepted, 101);
}

TEST(RateLimiter, JitteredSourceAtTheLimitKeepsEverySample)
{
  RateLimiter r(10.0);
  // A 10 Hz source with +/-3 ms arrival jitter must not lose samples.
  int accepted = 0;
  for (int i = 0; i < 100; ++i) {
    const int64_t jitter = (i % 2 == 0) ? 3'000'000 : -3'000'000;
    accepted += r.allow(static_cast<int64_t>(i) * 100'000'000 + jitter) ? 1 : 0;
  }
  EXPECT_EQ(accepted, 100);
}

TEST(RateLimiter, NoBurstAfterIdleGap)
{
  RateLimiter r(10.0);
  EXPECT_TRUE(r.allow(0));
  // Silence for 5 s, then a 1 kHz burst: only the first sample passes
  // immediately, the next one a period (minus tolerance) later.
  EXPECT_TRUE(r.allow(5'000'000'000));
  int accepted = 0;
  for (int64_t t = 5'001'000'000; t < 5'050'000'000; t += 1'000'000) {
    accepted += r.allow(t) ? 1 : 0;
  }
  EXPECT_EQ(accepted, 0);
}
