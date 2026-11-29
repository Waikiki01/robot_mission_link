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

#include "mission_link_core/transport/tcp_transport.hpp"

#include <netdb.h>
#include <poll.h>
#include <sys/ioctl.h>
#ifdef __linux__
#include <linux/sockios.h>
#endif
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <memory>
#include <string>
#include <utility>

namespace mission_link::transport
{
namespace
{

int remaining_ms(std::chrono::steady_clock::time_point deadline)
{
  const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
    deadline - std::chrono::steady_clock::now()).count();
  return static_cast<int>(std::max<int64_t>(0, left));
}

struct AddrInfoDeleter
{
  void operator()(addrinfo * ai) const noexcept {::freeaddrinfo(ai);}
};

}  // namespace

TcpTransport::TcpTransport(TcpTransportOptions options)
: options_(std::move(options))
{
}

TcpTransport::~TcpTransport() {close();}

std::string TcpTransport::endpoint() const
{
  const bool v6_literal = options_.host.find(':') != std::string::npos;
  return "tcp://" + (v6_literal ? "[" + options_.host + "]" : options_.host) + ":" +
         std::to_string(options_.port);
}

void TcpTransport::close() noexcept
{
  if (socket_.valid()) {
    ::shutdown(socket_.get(), SHUT_RDWR);
    socket_.reset();
  }
}

Status TcpTransport::connect(std::chrono::milliseconds timeout)
{
  close();
  const auto deadline = std::chrono::steady_clock::now() + timeout;

  addrinfo hints{};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  hints.ai_flags = AI_ADDRCONFIG;
  addrinfo * raw = nullptr;
  const std::string port = std::to_string(options_.port);
  // Note: getaddrinfo() is blocking; for literal IPs (the common robot case)
  // it returns immediately. Hostnames rely on the system resolver timeout.
  const int rc = ::getaddrinfo(options_.host.c_str(), port.c_str(), &hints, &raw);
  if (rc != 0) {
    return Status::error("cannot resolve '" + options_.host + "': " + ::gai_strerror(rc));
  }
  std::unique_ptr<addrinfo, AddrInfoDeleter> list(raw);

  Status last = Status::error("no addresses for '" + options_.host + "'");
  for (const addrinfo * ai = list.get(); ai != nullptr; ai = ai->ai_next) {
    last = connect_one(ai, deadline);
    if (last) {
      return last;
    }
  }
  return last;
}

Status TcpTransport::connect_one(
  const addrinfo * ai, std::chrono::steady_clock::time_point deadline)
{
  UniqueFd fd(::socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol));
  if (!fd.valid()) {
    return Status::error("socket() failed: " + errno_string(errno));
  }
  set_cloexec(fd.get());
  if (auto st = set_nonblocking(fd.get()); !st) {
    return st;
  }
  const std::string peer = sockaddr_to_string(ai->ai_addr, ai->ai_addrlen);

  if (::connect(fd.get(), ai->ai_addr, ai->ai_addrlen) != 0) {
    if (errno != EINPROGRESS) {
      return Status::error("connect(" + peer + ") failed: " + errno_string(errno));
    }
    // Wait for the asynchronous connect to complete, honouring the deadline.
    while (true) {
      pollfd pfd{fd.get(), POLLOUT, 0};
      const int n = ::poll(&pfd, 1, remaining_ms(deadline));
      if (n < 0 && errno == EINTR) {
        continue;
      }
      if (n < 0) {
        return Status::error("poll() during connect failed: " + errno_string(errno));
      }
      if (n == 0) {
        return Status::error("connect(" + peer + ") timed out");
      }
      break;
    }
    int so_error = 0;
    socklen_t len = sizeof(so_error);
    if (::getsockopt(fd.get(), SOL_SOCKET, SO_ERROR, &so_error, &len) != 0) {
      so_error = errno;
    }
    if (so_error != 0) {
      return Status::error("connect(" + peer + ") failed: " + errno_string(so_error));
    }
  }

  apply_tcp_tuning(fd.get(), options_.tuning);
  socket_ = std::move(fd);
  return Status::ok();
}

std::size_t TcpTransport::unsent_bytes() const noexcept
{
#ifdef SIOCOUTQNSD
  int n = 0;
  if (socket_.valid() && ::ioctl(socket_.get(), SIOCOUTQNSD, &n) == 0 && n > 0) {
    return static_cast<std::size_t>(n);
  }
#endif
  return 0;
}

IoResult TcpTransport::read_some(uint8_t * buffer, std::size_t size)
{
  if (!socket_.valid()) {
    return IoResult::closed();
  }
  while (true) {
    const ssize_t n = ::recv(socket_.get(), buffer, size, 0);
    if (n > 0) {
      return IoResult::ok(static_cast<std::size_t>(n));
    }
    if (n == 0) {
      return IoResult::closed();
    }
    if (errno == EINTR) {
      continue;
    }
    if (errno == EAGAIN || errno == EWOULDBLOCK) {
      return IoResult::would_block();
    }
    return IoResult::failure(errno);
  }
}

IoResult TcpTransport::write_some(const uint8_t * data, std::size_t size)
{
  if (!socket_.valid()) {
    return IoResult::closed();
  }
  while (true) {
    const ssize_t n = ::send(socket_.get(), data, size, send_flags());
    if (n >= 0) {
      return IoResult::ok(static_cast<std::size_t>(n));
    }
    if (errno == EINTR) {
      continue;
    }
    if (errno == EAGAIN || errno == EWOULDBLOCK) {
      return IoResult::would_block();
    }
    if (errno == EPIPE || errno == ECONNRESET) {
      return IoResult::closed();
    }
    return IoResult::failure(errno);
  }
}

WaitResult TcpTransport::wait(bool want_write, std::chrono::milliseconds timeout)
{
  pollfd fds[2];
  nfds_t count = 0;
  fds[count++] = {wake_.read_fd(), POLLIN, 0};
  if (socket_.valid()) {
    fds[count++] = {socket_.get(),
      static_cast<decltype(pollfd::events)>(POLLIN | (want_write ? POLLOUT : 0)), 0};
  }

  WaitResult result;
  const int n = ::poll(fds, count, static_cast<int>(std::max<int64_t>(0, timeout.count())));
  if (n <= 0) {
    return result;  // timeout or EINTR: caller simply re-evaluates its timers
  }
  if (fds[0].revents & POLLIN) {
    wake_.drain();
    result.interrupted = true;
  }
  if (count == 2) {
    const auto ev = fds[1].revents;
    // POLLHUP is reported as readable: recv() then drains remaining data and
    // reports the orderly shutdown, so no received bytes are lost.
    result.readable = (ev & (POLLIN | POLLHUP)) != 0;
    result.writable = (ev & POLLOUT) != 0;
    result.error = (ev & (POLLERR | POLLNVAL)) != 0;
  }
  return result;
}

}  // namespace mission_link::transport
