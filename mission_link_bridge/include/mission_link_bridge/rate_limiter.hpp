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

#ifndef MISSION_LINK_BRIDGE__RATE_LIMITER_HPP_
#define MISSION_LINK_BRIDGE__RATE_LIMITER_HPP_

#include <atomic>
#include <cstdint>

namespace mission_link::bridge
{

/// Lock-free message rate limiter (thread-safe).
///
/// Keeps an ideal emission schedule (t0, t0 + T, t0 + 2T, ...) and accepts a
/// message once its slot is due, with a 10 % early-arrival tolerance. Because
/// the schedule advances by exactly one period per accepted message, the
/// long-run rate never exceeds the limit, while sensor timing jitter does not
/// cause a 10 Hz stream limited to 10 Hz to lose samples. After an idle gap
/// the schedule restarts from "now" so no burst is released.
class RateLimiter
{
public:
  /// max_rate_hz <= 0 disables limiting.
  explicit RateLimiter(double max_rate_hz)
  : period_ns_(max_rate_hz > 0.0 ? static_cast<int64_t>(1e9 / max_rate_hz) : 0),
    tolerance_ns_(period_ns_ / 10) {}

  bool enabled() const noexcept {return period_ns_ > 0;}

  /// `now_ns` must come from a monotonic clock.
  bool allow(int64_t now_ns) noexcept
  {
    if (period_ns_ == 0) {
      return true;
    }
    int64_t due = next_due_ns_.load(std::memory_order_relaxed);
    while (true) {
      if (due != kUnset && now_ns < due - tolerance_ns_) {
        return false;
      }
      const int64_t on_schedule = due == kUnset ? now_ns + period_ns_ : due + period_ns_;
      const int64_t after_gap = now_ns + period_ns_ - tolerance_ns_;
      const int64_t next = on_schedule > after_gap ? on_schedule : after_gap;
      if (next_due_ns_.compare_exchange_weak(due, next, std::memory_order_relaxed)) {
        return true;
      }
    }
  }

private:
  static constexpr int64_t kUnset = INT64_MIN;
  int64_t period_ns_;
  int64_t tolerance_ns_;
  std::atomic<int64_t> next_due_ns_{kUnset};
};

}  // namespace mission_link::bridge

#endif  // MISSION_LINK_BRIDGE__RATE_LIMITER_HPP_
