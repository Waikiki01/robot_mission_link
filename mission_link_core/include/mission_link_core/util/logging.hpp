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

#ifndef MISSION_LINK_CORE__UTIL__LOGGING_HPP_
#define MISSION_LINK_CORE__UTIL__LOGGING_HPP_

#include <functional>
#include <string>

namespace mission_link
{

enum class LogLevel { kDebug, kInfo, kWarn, kError };

/// Logging sink injected into the core library. Keeps the library free of any
/// ROS dependency: the ROS bridge forwards to rclcpp logging, the server to
/// stderr. Must be thread-safe; it is called from the link I/O thread.
using Logger = std::function<void (LogLevel, const std::string &)>;

/// Logger writing "[level] message" lines to stderr.
Logger make_stderr_logger(LogLevel min_level = LogLevel::kInfo);

const char * to_string(LogLevel level) noexcept;

}  // namespace mission_link

#endif  // MISSION_LINK_CORE__UTIL__LOGGING_HPP_
