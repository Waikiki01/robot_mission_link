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

#include <chrono>

#include "mission_link_core/client/backoff.hpp"

using mission_link::client::BackoffPolicy;
using mission_link::client::ExponentialBackoff;
using std::chrono::milliseconds;

TEST(ExponentialBackoff, GrowsGeometricallyAndCaps)
{
  BackoffPolicy p;
  p.initial = milliseconds(100);
  p.max = milliseconds(1000);
  p.multiplier = 2.0;
  p.jitter = 0.0;
  ExponentialBackoff b(p, 1);
  EXPECT_EQ(b.next_delay(), milliseconds(100));
  EXPECT_EQ(b.next_delay(), milliseconds(200));
  EXPECT_EQ(b.next_delay(), milliseconds(400));
  EXPECT_EQ(b.next_delay(), milliseconds(800));
  EXPECT_EQ(b.next_delay(), milliseconds(1000));
  EXPECT_EQ(b.next_delay(), milliseconds(1000));
  EXPECT_EQ(b.attempts(), 6u);
}

TEST(ExponentialBackoff, ResetRestartsSchedule)
{
  BackoffPolicy p;
  p.initial = milliseconds(50);
  p.jitter = 0.0;
  ExponentialBackoff b(p, 1);
  b.next_delay();
  b.next_delay();
  b.reset();
  EXPECT_EQ(b.attempts(), 0u);
  EXPECT_EQ(b.next_delay(), milliseconds(50));
}

TEST(ExponentialBackoff, JitterStaysWithinBounds)
{
  BackoffPolicy p;
  p.initial = milliseconds(1000);
  p.max = milliseconds(1000);
  p.jitter = 0.2;
  ExponentialBackoff b(p, 7);
  for (int i = 0; i < 1000; ++i) {
    const auto d = b.next_delay();
    EXPECT_GE(d, milliseconds(800));
    EXPECT_LE(d, milliseconds(1200));
  }
}
