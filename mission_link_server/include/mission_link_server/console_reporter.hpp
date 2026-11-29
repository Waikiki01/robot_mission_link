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

#ifndef MISSION_LINK_SERVER__CONSOLE_REPORTER_HPP_
#define MISSION_LINK_SERVER__CONSOLE_REPORTER_HPP_

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <map>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "mission_link_server/mission_server.hpp"

namespace mission_link::server
{

struct ReporterOptions
{
  /// Max printed RX lines per channel per second; 0 prints every message.
  double print_rate_hz{2.0};
  /// Period of the statistics table; 0 disables it.
  std::chrono::milliseconds stats_interval{5000};
  bool color{true};
};

/// Presents received data on the terminal: one throttled line per message
/// per channel plus a periodic per-channel statistics table (rate,
/// bandwidth, end-to-end latency percentiles, duplicates).
class ConsoleReporter : public ServerObserver
{
public:
  ConsoleReporter(ReporterOptions options, const MissionServer & server, std::FILE * out = stdout);

  void on_session_opened(const SessionInfo & session, bool resumed) override;
  void on_session_closed(const SessionInfo & session, const std::string & why) override;
  void on_data(const DataEvent & event) override;
  void on_duplicate(
    const SessionInfo & session, uint32_t channel_id, uint64_t sequence) override;
  void on_tick(SteadyClock::time_point now) override;

  /// Prints the statistics table immediately.
  void print_stats();

private:
  struct ChannelStats
  {
    std::string robot;
    std::string name;
    std::string topic;
    std::string type;
    uint64_t total_messages{0};
    uint64_t window_messages{0};
    uint64_t window_bytes{0};
    uint64_t window_duplicates{0};
    std::vector<double> window_latency_ms;
    SteadyClock::time_point last_print{};
    uint64_t suppressed{0};
    uint32_t idle_windows{0};
  };
  using Key = std::pair<uint64_t, uint32_t>;  // (session_id, channel_id)

  const char * color(const char * code) const {return options_.color ? code : "";}
  void print_stats_locked(SteadyClock::time_point now);

  ReporterOptions options_;
  const MissionServer & server_;
  std::FILE * out_;
  std::mutex mutex_;
  std::map<Key, ChannelStats> channels_;
  std::map<uint64_t, std::string> connected_;  // session_id -> robot_id
  SteadyClock::time_point window_start_;
  SteadyClock::time_point next_stats_;
  uint64_t window_start_bytes_{0};
};

}  // namespace mission_link::server

#endif  // MISSION_LINK_SERVER__CONSOLE_REPORTER_HPP_
