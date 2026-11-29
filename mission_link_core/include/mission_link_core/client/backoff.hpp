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

#ifndef MISSION_LINK_CORE__CLIENT__BACKOFF_HPP_
#define MISSION_LINK_CORE__CLIENT__BACKOFF_HPP_

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <random>

namespace mission_link::client
{

struct BackoffPolicy
{
  std::chrono::milliseconds initial{250};
  std::chrono::milliseconds max{5000};
  double multiplier{2.0};
  double jitter{0.2};  // +/- fraction applied to every delay
};

/// Exponential back-off with jitter for reconnection attempts.
///
/// Jitter prevents a fleet of robots from reconnecting in lock-step after a
/// server restart (thundering herd).
class ExponentialBackoff
{
public:
  explicit ExponentialBackoff(BackoffPolicy policy, uint64_t seed = std::random_device{}())
  : policy_(policy), rng_(seed) {reset();}

  void reset() noexcept
  {
    current_ = policy_.initial;
    attempts_ = 0;
  }

  /// Returns the delay before the next attempt and advances the schedule.
  std::chrono::milliseconds next_delay()
  {
    ++attempts_;
    const double base = static_cast<double>(current_.count());
    std::uniform_real_distribution<double> dist(1.0 - policy_.jitter, 1.0 + policy_.jitter);
    const auto delay = std::chrono::milliseconds(static_cast<int64_t>(base * dist(rng_)));
    const auto grown = static_cast<int64_t>(base * policy_.multiplier);
    current_ = std::min(policy_.max, std::chrono::milliseconds(std::max<int64_t>(grown, 1)));
    return std::max(std::chrono::milliseconds(1), delay);
  }

  uint32_t attempts() const noexcept {return attempts_;}

private:
  BackoffPolicy policy_;
  std::mt19937_64 rng_;
  std::chrono::milliseconds current_{0};
  uint32_t attempts_{0};
};

}  // namespace mission_link::client

#endif  // MISSION_LINK_CORE__CLIENT__BACKOFF_HPP_
