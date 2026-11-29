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

#ifndef MISSION_LINK_CORE__TRANSPORT__SOCKET_UTILS_HPP_
#define MISSION_LINK_CORE__TRANSPORT__SOCKET_UTILS_HPP_

#include <sys/socket.h>

#include <cstdint>
#include <string>

#include "mission_link_core/util/status.hpp"

/// Thin POSIX socket helpers shared by the client transport and the server.
namespace mission_link::transport
{

/// RAII owner of a file descriptor (move-only).
class UniqueFd
{
public:
  UniqueFd() = default;
  explicit UniqueFd(int fd) noexcept
  : fd_(fd) {}
  ~UniqueFd() {reset();}

  UniqueFd(const UniqueFd &) = delete;
  UniqueFd & operator=(const UniqueFd &) = delete;
  UniqueFd(UniqueFd && other) noexcept
  : fd_(other.release()) {}
  UniqueFd & operator=(UniqueFd && other) noexcept
  {
    if (this != &other) {
      reset(other.release());
    }
    return *this;
  }

  int get() const noexcept {return fd_;}
  bool valid() const noexcept {return fd_ >= 0;}
  int release() noexcept
  {
    const int fd = fd_;
    fd_ = -1;
    return fd;
  }
  void reset(int fd = -1) noexcept;

private:
  int fd_{-1};
};

/// Self-pipe used to wake a thread blocked in poll() from another thread.
class WakePipe
{
public:
  WakePipe();
  int read_fd() const noexcept {return read_.get();}
  void notify() noexcept;
  void drain() noexcept;

private:
  UniqueFd read_;
  UniqueFd write_;
};

std::string errno_string(int err);

Status set_nonblocking(int fd);
void set_cloexec(int fd) noexcept;

struct TcpTuning
{
  bool no_delay{true};          // disable Nagle: latency over throughput
  bool keepalive{true};
  int keepalive_idle_s{5};
  int keepalive_interval_s{2};
  int keepalive_count{3};
  int user_timeout_ms{10000};   // Linux: fail writes stuck un-ACKed this long
  int send_buffer_bytes{0};     // 0 = kernel default
  int recv_buffer_bytes{0};
  /// Linux TCP_NOTSENT_LOWAT: report the socket writable only while fewer
  /// than this many bytes are queued but not yet sent (0 = kernel default).
  /// Keeps the backlog in the application, where it can be prioritised,
  /// instead of in the kernel's FIFO send buffer. Must not exceed
  /// LinkClientConfig::max_unsent_bytes.
  int notsent_lowat_bytes{16 * 1024};
};

/// Applies best-effort socket options; unsupported options are ignored.
void apply_tcp_tuning(int fd, const TcpTuning & tuning) noexcept;

/// Disables SIGPIPE on platforms without MSG_NOSIGNAL.
void suppress_sigpipe(int fd) noexcept;

/// send() flags that never raise SIGPIPE.
int send_flags() noexcept;

std::string sockaddr_to_string(const sockaddr * addr, socklen_t len);

}  // namespace mission_link::transport

#endif  // MISSION_LINK_CORE__TRANSPORT__SOCKET_UTILS_HPP_
