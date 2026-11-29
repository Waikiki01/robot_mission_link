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

#include "mission_link_server/console_reporter.hpp"

#include <algorithm>
#include <cinttypes>
#include <ctime>
#include <string>
#include <utility>
#include <vector>

#include "mission_link_core/protocol/codec.hpp"

namespace mission_link::server
{
namespace
{

constexpr const char * kReset = "\033[0m";
constexpr const char * kBold = "\033[1m";
constexpr const char * kDim = "\033[2m";
constexpr const char * kGreen = "\033[32m";
constexpr const char * kYellow = "\033[33m";
constexpr const char * kCyan = "\033[36m";
constexpr const char * kMagenta = "\033[35m";
constexpr const char * kRed = "\033[31m";

std::string wall_clock_string(int64_t ns)
{
  const std::time_t secs = static_cast<std::time_t>(ns / 1000000000);
  const int ms = static_cast<int>((ns / 1000000) % 1000);
  std::tm tm{};
  ::localtime_r(&secs, &tm);
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%02d:%02d:%02d.%03d", tm.tm_hour, tm.tm_min, tm.tm_sec, ms);
  return buf;
}

double percentile(std::vector<double> & v, double p)
{
  if (v.empty()) {
    return -1.0;
  }
  const auto idx = static_cast<std::size_t>(p * static_cast<double>(v.size() - 1));
  std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(idx), v.end());
  return v[idx];
}

}  // namespace

ConsoleReporter::ConsoleReporter(
  ReporterOptions options, const MissionServer & server, std::FILE * out)
: options_(options), server_(server), out_(out)
{
  window_start_ = SteadyClock::now();
  next_stats_ = window_start_ + options_.stats_interval;
}

void ConsoleReporter::on_session_opened(const SessionInfo & session, bool resumed)
{
  std::lock_guard<std::mutex> lock(mutex_);
  connected_[session.session_id] = session.robot_id;
  std::fprintf(
    out_, "%s%s+++ robot '%s' %s from %s (session %" PRIu64 ", client v%s)%s\n",
    color(kBold), color(kGreen), session.robot_id.c_str(),
    resumed ? "RECONNECTED" : "CONNECTED", session.peer.c_str(), session.session_id,
    session.client_version.c_str(), color(kReset));
  for (const auto & ch : session.channels) {
    std::fprintf(
      out_, "    channel %-2u %-10s %-26s %-34s %-11s prio=%d\n", ch.id(), ch.name().c_str(),
      ch.topic().c_str(), ch.ros_type().c_str(), ch.reliable() ? "reliable" : "best_effort",
      ch.priority());
  }
  std::fflush(out_);
}

void ConsoleReporter::on_session_closed(const SessionInfo & session, const std::string & why)
{
  std::lock_guard<std::mutex> lock(mutex_);
  connected_.erase(session.session_id);
  std::fprintf(
    out_, "%s%s--- robot '%s' DISCONNECTED: %s%s\n", color(kBold), color(kYellow),
    session.robot_id.c_str(), why.c_str(), color(kReset));
  std::fflush(out_);
}

void ConsoleReporter::on_duplicate(
  const SessionInfo & session, uint32_t channel_id, uint64_t sequence)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto it = channels_.find(Key{session.session_id, channel_id});
  if (it != channels_.end()) {
    ++it->second.window_duplicates;
  }
  std::fprintf(
    out_, "%s    duplicate #%" PRIu64 " from '%s' suppressed (already delivered)%s\n",
    color(kDim), sequence, session.robot_id.c_str(), color(kReset));
}

void ConsoleReporter::on_data(const DataEvent & ev)
{
  std::lock_guard<std::mutex> lock(mutex_);
  // Undeclared channel ids share one row, so a misbehaving robot cannot grow
  // this table without bound.
  constexpr uint32_t kUndeclared = 0xFFFFFFFFu;
  const Key key{ev.session.session_id, ev.channel ? ev.data.channel_id() : kUndeclared};
  auto & st = channels_[key];
  if (st.total_messages == 0) {
    st.robot = ev.session.robot_id;
    st.name = ev.channel ? ev.channel->name() : "ch" + std::to_string(ev.data.channel_id());
    st.topic = ev.channel ? ev.channel->topic() : "?";
  }
  st.type = protocol::payload_name(ev.data);
  ++st.total_messages;
  ++st.window_messages;
  st.window_bytes += ev.wire_bytes;

  double latency_ms = -1.0;
  if (ev.data.capture_time_ns() > 0) {
    latency_ms = static_cast<double>(ev.receive_time_ns - ev.data.capture_time_ns()) / 1e6;
    st.window_latency_ms.push_back(latency_ms);
  }

  const auto now = SteadyClock::now();
  const bool due = options_.print_rate_hz <= 0.0 || st.total_messages == 1 ||
    now - st.last_print >= std::chrono::duration<double>(1.0 / options_.print_rate_hz);
  if (!due) {
    ++st.suppressed;
    return;
  }
  st.last_print = now;
  char suppressed[48] = "";
  if (st.suppressed > 0) {
    std::snprintf(suppressed, sizeof(suppressed), " (+%" PRIu64 " more)", st.suppressed);
    st.suppressed = 0;
  }
  std::fprintf(
    out_,
    "%s%s%s %sRX%s %-14s #%-7" PRIu64 " %s%-22s%s %-10s %s%8zu B%s  lat %6.2f ms %s| %s%s\n",
    color(kDim), wall_clock_string(ev.receive_time_ns).c_str(), color(kReset),
    color(ev.reliable ? kMagenta : kGreen), color(kReset), st.robot.c_str(), ev.sequence,
    color(kCyan), st.topic.c_str(), color(kReset), st.type.c_str(), color(kDim),
    ev.wire_bytes, color(kReset), latency_ms, ev.reliable ? "[R] " : "",
    protocol::describe(ev.data).c_str(), suppressed);
}

void ConsoleReporter::on_tick(SteadyClock::time_point now)
{
  if (options_.stats_interval.count() <= 0 || now < next_stats_) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  print_stats_locked(now);
  next_stats_ = now + options_.stats_interval;
}

void ConsoleReporter::print_stats()
{
  std::lock_guard<std::mutex> lock(mutex_);
  print_stats_locked(SteadyClock::now());
}

void ConsoleReporter::print_stats_locked(SteadyClock::time_point now)
{
  const double window_s = std::max(
    1e-3, std::chrono::duration<double>(now - window_start_).count());
  const ServerStats s = server_.stats();
  const double rx_kib_s =
    static_cast<double>(s.bytes_received - window_start_bytes_) / 1024.0 / window_s;

  std::fprintf(
    out_,
    "%s%s==== Mission Planner stats | window %.1f s | robots online %zu | rx %.1f KiB/s | "
    "msgs %" PRIu64 " dup %" PRIu64 " malformed %" PRIu64 " framing-err %" PRIu64 " ====%s\n",
    color(kBold), color(kCyan), window_s, connected_.size(), rx_kib_s, s.data_messages,
    s.duplicates, s.malformed_payloads, s.framing_errors, color(kReset));
  std::fprintf(
    out_, "%s%-14s %-10s %-24s %-10s %8s %9s %22s %5s %9s%s\n", color(kBold), "ROBOT",
    "CHANNEL", "TOPIC", "TYPE", "RATE Hz", "KiB/s", "LATENCY p50/p95/max ms", "DUP",
    "TOTAL", color(kReset));
  for (auto & [key, st] : channels_) {
    const double p50 = percentile(st.window_latency_ms, 0.50);
    const double p95 = percentile(st.window_latency_ms, 0.95);
    const double mx = st.window_latency_ms.empty() ? -1.0 :
      *std::max_element(st.window_latency_ms.begin(), st.window_latency_ms.end());
    char lat[40];
    if (p50 < 0.0) {
      std::snprintf(lat, sizeof(lat), "-");
    } else {
      std::snprintf(lat, sizeof(lat), "%.2f/%.2f/%.2f", p50, p95, mx);
    }
    const bool stale = st.window_messages == 0;
    std::fprintf(
      out_, "%s%-14s %-10s %-24s %-10s %8.1f %9.1f %22s %5" PRIu64 " %9" PRIu64 "%s\n",
      stale ? color(kRed) : "", st.robot.c_str(), st.name.c_str(), st.topic.c_str(),
      st.type.c_str(), static_cast<double>(st.window_messages) / window_s,
      static_cast<double>(st.window_bytes) / 1024.0 / window_s, lat, st.window_duplicates,
      st.total_messages, stale ? color(kReset) : "");
    st.window_messages = 0;
    st.window_bytes = 0;
    st.window_duplicates = 0;
    st.window_latency_ms.clear();
  }
  // Forget rows of robots that have left and were idle for a whole window.
  for (auto it = channels_.begin(); it != channels_.end(); ) {
    const bool gone = connected_.count(it->first.first) == 0;
    it = (gone && it->second.window_messages == 0 && it->second.idle_windows++ > 0) ?
      channels_.erase(it) : std::next(it);
  }
  std::fflush(out_);
  window_start_ = now;
  window_start_bytes_ = s.bytes_received;
}

}  // namespace mission_link::server
