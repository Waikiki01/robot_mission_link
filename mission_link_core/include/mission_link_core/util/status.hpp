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

#ifndef MISSION_LINK_CORE__UTIL__STATUS_HPP_
#define MISSION_LINK_CORE__UTIL__STATUS_HPP_

#include <string>
#include <utility>

namespace mission_link
{

/// Lightweight success/error result used on hot and I/O paths where
/// exceptions would be inappropriate (e.g. an expected connection refusal).
class [[nodiscard]] Status
{
public:
  static Status ok() {return Status{};}
  static Status error(std::string message) {return Status{std::move(message)};}

  bool is_ok() const noexcept {return !failed_;}
  explicit operator bool() const noexcept {return is_ok();}
  const std::string & message() const noexcept {return message_;}

private:
  Status() = default;
  explicit Status(std::string message)
  : failed_(true), message_(std::move(message)) {}

  bool failed_{false};
  std::string message_;
};

}  // namespace mission_link

#endif  // MISSION_LINK_CORE__UTIL__STATUS_HPP_
