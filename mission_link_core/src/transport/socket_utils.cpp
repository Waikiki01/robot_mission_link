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

#include "mission_link_core/transport/socket_utils.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <string>

namespace mission_link::transport
{

void UniqueFd::reset(int fd) noexcept
{
  if (fd_ >= 0) {
    ::close(fd_);
  }
  fd_ = fd;
}

WakePipe::WakePipe()
{
  int fds[2];
  if (::pipe(fds) != 0) {
    throw std::runtime_error("mission_link: pipe() failed: " + errno_string(errno));
  }
  read_.reset(fds[0]);
  write_.reset(fds[1]);
  for (int fd : fds) {
    set_cloexec(fd);
    (void)set_nonblocking(fd);
  }
}

void WakePipe::notify() noexcept
{
  const uint8_t byte = 1;
  // A full pipe already guarantees a pending wake-up, so EAGAIN is fine.
  [[maybe_unused]] const ssize_t n = ::write(write_.get(), &byte, 1);
}

void WakePipe::drain() noexcept
{
  uint8_t buf[64];
  while (::read(read_.get(), buf, sizeof(buf)) > 0) {
  }
}

std::string errno_string(int err)
{
  char buf[256];
  // GNU strerror_r may return a pointer to a static string instead of buf.
#if defined(__GLIBC__) && defined(_GNU_SOURCE)
  const char * msg = ::strerror_r(err, buf, sizeof(buf));
  return std::string(msg) + " (errno " + std::to_string(err) + ")";
#else
  if (::strerror_r(err, buf, sizeof(buf)) != 0) {
    return "errno " + std::to_string(err);
  }
  return std::string(buf) + " (errno " + std::to_string(err) + ")";
#endif
}

Status set_nonblocking(int fd)
{
  const int fl = ::fcntl(fd, F_GETFL, 0);
  if (fl < 0 || ::fcntl(fd, F_SETFL, fl | O_NONBLOCK) < 0) {
    return Status::error("fcntl(O_NONBLOCK) failed: " + errno_string(errno));
  }
  return Status::ok();
}

void set_cloexec(int fd) noexcept
{
  const int fl = ::fcntl(fd, F_GETFD, 0);
  if (fl >= 0) {
    ::fcntl(fd, F_SETFD, fl | FD_CLOEXEC);
  }
}

namespace
{
void set_int_opt(int fd, int level, int name, int value) noexcept
{
  ::setsockopt(fd, level, name, &value, sizeof(value));
}
}  // namespace

void apply_tcp_tuning(int fd, const TcpTuning & t) noexcept
{
  set_int_opt(fd, IPPROTO_TCP, TCP_NODELAY, t.no_delay ? 1 : 0);
  set_int_opt(fd, SOL_SOCKET, SO_KEEPALIVE, t.keepalive ? 1 : 0);
  if (t.keepalive) {
#ifdef TCP_KEEPIDLE
    set_int_opt(fd, IPPROTO_TCP, TCP_KEEPIDLE, t.keepalive_idle_s);
#endif
#ifdef TCP_KEEPINTVL
    set_int_opt(fd, IPPROTO_TCP, TCP_KEEPINTVL, t.keepalive_interval_s);
#endif
#ifdef TCP_KEEPCNT
    set_int_opt(fd, IPPROTO_TCP, TCP_KEEPCNT, t.keepalive_count);
#endif
  }
#ifdef TCP_USER_TIMEOUT
  if (t.user_timeout_ms > 0) {
    set_int_opt(fd, IPPROTO_TCP, TCP_USER_TIMEOUT, t.user_timeout_ms);
  }
#endif
#ifdef TCP_NOTSENT_LOWAT
  if (t.notsent_lowat_bytes > 0) {
    set_int_opt(fd, IPPROTO_TCP, TCP_NOTSENT_LOWAT, t.notsent_lowat_bytes);
  }
#endif
  if (t.send_buffer_bytes > 0) {
    set_int_opt(fd, SOL_SOCKET, SO_SNDBUF, t.send_buffer_bytes);
  }
  if (t.recv_buffer_bytes > 0) {
    set_int_opt(fd, SOL_SOCKET, SO_RCVBUF, t.recv_buffer_bytes);
  }
  suppress_sigpipe(fd);
}

void suppress_sigpipe(int fd) noexcept
{
#ifdef SO_NOSIGPIPE
  set_int_opt(fd, SOL_SOCKET, SO_NOSIGPIPE, 1);
#else
  (void)fd;
#endif
}

int send_flags() noexcept
{
#ifdef MSG_NOSIGNAL
  return MSG_NOSIGNAL;
#else
  return 0;
#endif
}

std::string sockaddr_to_string(const sockaddr * addr, socklen_t len)
{
  char host[INET6_ADDRSTRLEN] = {0};
  if (addr == nullptr || len == 0) {
    return "?";
  }
  if (addr->sa_family == AF_INET) {
    const auto * in = reinterpret_cast<const sockaddr_in *>(addr);
    ::inet_ntop(AF_INET, &in->sin_addr, host, sizeof(host));
    return std::string(host) + ":" + std::to_string(ntohs(in->sin_port));
  }
  if (addr->sa_family == AF_INET6) {
    const auto * in6 = reinterpret_cast<const sockaddr_in6 *>(addr);
    ::inet_ntop(AF_INET6, &in6->sin6_addr, host, sizeof(host));
    return "[" + std::string(host) + "]:" + std::to_string(ntohs(in6->sin6_port));
  }
  return "<family " + std::to_string(addr->sa_family) + ">";
}

}  // namespace mission_link::transport
