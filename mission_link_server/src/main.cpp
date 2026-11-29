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

// mission_planner_server: reference Mission Planner endpoint. Accepts robot
// connections, acknowledges reliable data and prints everything it receives.

#include <unistd.h>

#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <string>

#include "mission_link_core/version.hpp"
#include "mission_link_server/console_reporter.hpp"
#include "mission_link_server/mission_server.hpp"

namespace
{

mission_link::server::MissionServer * g_server = nullptr;

void handle_signal(int signo)
{
  (void)signo;
  if (g_server != nullptr) {
    g_server->stop();  // async-signal-safe (atomic store + pipe write)
  }
}

void print_usage(const char * argv0)
{
  std::printf(
    "Mission Planner reference server (mission_link v%s)\n\n"
    "Usage: %s [options]\n\n"
    "  --bind ADDR            listen address (default 0.0.0.0; use :: for IPv6)\n"
    "  --port N               TCP port (default 9750)\n"
    "  --id NAME              server id reported to robots (default mission-planner)\n"
    "  --print-rate HZ        max RX lines per channel per second, 0 = every message (default 2)\n"
    "  --stats-interval SEC   statistics table period, 0 = off (default 5)\n"
    "  --client-timeout-ms N  drop robots silent for N ms (default 5000)\n"
    "  --max-clients N        concurrent robot connections (default 64)\n"
    "  --no-color             disable ANSI colours (auto-disabled when not a TTY)\n"
    "  --verbose              debug logging\n"
    "  -h, --help             show this help\n",
    mission_link::kVersionString, argv0);
}

bool parse_number(const char * text, double & out)
{
  char * end = nullptr;
  out = std::strtod(text, &end);
  return end != text && *end == '\0';
}

}  // namespace

int main(int argc, char ** argv)
{
  // Line-buffered stdout so output appears immediately when piped/launched.
  std::setvbuf(stdout, nullptr, _IOLBF, 0);

  mission_link::server::ServerConfig config;
  mission_link::server::ReporterOptions reporter;
  reporter.color = ::isatty(STDOUT_FILENO) != 0;
  bool verbose = false;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--ros-args") {
      break;  // tolerate being started by launch_ros
    }
    auto value = [&](double & out) {
        if (i + 1 >= argc || !parse_number(argv[i + 1], out)) {
          std::fprintf(stderr, "error: %s expects a number\n", arg.c_str());
          std::exit(EXIT_FAILURE);
        }
        ++i;
      };
    double num = 0.0;
    if (arg == "-h" || arg == "--help") {
      print_usage(argv[0]);
      return EXIT_SUCCESS;
    } else if (arg == "--bind" && i + 1 < argc) {
      config.bind_address = argv[++i];
    } else if (arg == "--id" && i + 1 < argc) {
      config.server_id = argv[++i];
    } else if (arg == "--port") {
      value(num);
      if (num < 0 || num > 65535) {
        std::fprintf(stderr, "error: --port must be within 0..65535\n");
        return EXIT_FAILURE;
      }
      config.port = static_cast<uint16_t>(num);
    } else if (arg == "--print-rate") {
      value(num);
      reporter.print_rate_hz = num;
    } else if (arg == "--stats-interval") {
      value(num);
      reporter.stats_interval = std::chrono::milliseconds(static_cast<int64_t>(num * 1000.0));
    } else if (arg == "--client-timeout-ms") {
      value(num);
      config.client_timeout = std::chrono::milliseconds(static_cast<int64_t>(num));
    } else if (arg == "--max-clients") {
      value(num);
      config.max_clients = static_cast<std::size_t>(num);
    } else if (arg == "--no-color") {
      reporter.color = false;
    } else if (arg == "--verbose") {
      verbose = true;
    } else {
      std::fprintf(stderr, "error: unknown or incomplete option '%s'\n\n", arg.c_str());
      print_usage(argv[0]);
      return EXIT_FAILURE;
    }
  }

  try {
    mission_link::server::MissionServer server(
      config, mission_link::make_stderr_logger(
        verbose ? mission_link::LogLevel::kDebug : mission_link::LogLevel::kInfo));
    if (auto st = server.start(); !st) {
      std::fprintf(stderr, "[ERROR] failed to start server: %s\n", st.message().c_str());
      return EXIT_FAILURE;
    }
    mission_link::server::ConsoleReporter console(reporter, server);
    server.set_observer(&console);

    g_server = &server;
    struct sigaction sa{};
    sa.sa_handler = handle_signal;
    sigemptyset(&sa.sa_mask);
    ::sigaction(SIGINT, &sa, nullptr);
    ::sigaction(SIGTERM, &sa, nullptr);
    std::signal(SIGPIPE, SIG_IGN);

    server.run();
    console.print_stats();
    g_server = nullptr;
  } catch (const std::exception & e) {
    std::fprintf(stderr, "[ERROR] %s\n", e.what());
    return EXIT_FAILURE;
  }
  return EXIT_SUCCESS;
}
