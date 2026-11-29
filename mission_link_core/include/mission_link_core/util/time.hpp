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

#ifndef MISSION_LINK_CORE__UTIL__TIME_HPP_
#define MISSION_LINK_CORE__UTIL__TIME_HPP_

#include <chrono>
#include <cstdint>

namespace mission_link
{

/// Monotonic clock used for all timeouts, deadlines and rate computations.
using SteadyClock = std::chrono::steady_clock;

/// Wall-clock nanoseconds since the Unix epoch. Only used for timestamps that
/// cross the wire (capture time, heartbeat RTT); never for timeouts.
inline int64_t wall_time_ns() noexcept
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

}  // namespace mission_link

#endif  // MISSION_LINK_CORE__UTIL__TIME_HPP_
