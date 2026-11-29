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

#include "mission_link_core/util/logging.hpp"

#include <cstdio>
#include <memory>
#include <mutex>
#include <string>

namespace mission_link
{

const char * to_string(LogLevel level) noexcept
{
  switch (level) {
    case LogLevel::kDebug: return "DEBUG";
    case LogLevel::kInfo: return "INFO";
    case LogLevel::kWarn: return "WARN";
    case LogLevel::kError: return "ERROR";
  }
  return "?";
}

Logger make_stderr_logger(LogLevel min_level)
{
  auto mutex = std::make_shared<std::mutex>();
  return [min_level, mutex](LogLevel level, const std::string & message) {
           if (static_cast<int>(level) < static_cast<int>(min_level)) {
             return;
           }
           std::lock_guard<std::mutex> lock(*mutex);
           std::fprintf(stderr, "[%s] %s\n", to_string(level), message.c_str());
         };
}

}  // namespace mission_link
