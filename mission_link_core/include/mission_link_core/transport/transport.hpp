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

#ifndef MISSION_LINK_CORE__TRANSPORT__TRANSPORT_HPP_
#define MISSION_LINK_CORE__TRANSPORT__TRANSPORT_HPP_

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include "mission_link_core/util/status.hpp"

namespace mission_link::transport
{

/// Outcome of a single non-blocking read or write.
struct IoResult
{
  enum class Code { kOk, kWouldBlock, kClosed, kError };

  Code code{Code::kOk};
  std::size_t bytes{0};
  int error{0};  // errno for kError

  static IoResult ok(std::size_t n) {return {Code::kOk, n, 0};}
  static IoResult would_block() {return {Code::kWouldBlock, 0, 0};}
  static IoResult closed() {return {Code::kClosed, 0, 0};}
  static IoResult failure(int err) {return {Code::kError, 0, err};}
};

/// Readiness reported by Transport::wait().
struct WaitResult
{
  bool readable{false};
  bool writable{false};
  bool error{false};        // the connection is broken
  bool interrupted{false};  // interrupt() was called
};

/// A connection-oriented, reliable, ordered byte stream to the server.
///
/// The link client is written against this interface only, so new transports
/// (TLS, Unix domain sockets, QUIC streams, a serial radio, ...) can be added
/// without touching the session / reliability logic. Implementations must be
/// non-blocking: read_some()/write_some() never block, and wait() is the only
/// call that sleeps. interrupt() is the only method that may be called from a
/// thread other than the I/O thread.
class Transport
{
public:
  virtual ~Transport() = default;

  /// (Re)establishes the connection, blocking for at most `timeout`.
  virtual Status connect(std::chrono::milliseconds timeout) = 0;
  virtual void close() noexcept = 0;
  virtual bool is_open() const noexcept = 0;

  virtual IoResult read_some(uint8_t * buffer, std::size_t size) = 0;
  virtual IoResult write_some(const uint8_t * data, std::size_t size) = 0;

  /// Sleeps until the connection becomes readable (always polled when open),
  /// writable (only if `want_write`), broken, interrupted, or `timeout`
  /// elapses. Also usable while closed, as an interruptible sleep.
  virtual WaitResult wait(bool want_write, std::chrono::milliseconds timeout) = 0;

  /// Wakes a concurrent or the next wait(). Thread-safe, async-signal-safe.
  virtual void interrupt() noexcept = 0;

  /// Bytes accepted by write_some() but not yet sent on the wire, or 0 if
  /// the transport cannot tell. Lets the link client keep its backlog in its
  /// own priority queues rather than in an opaque FIFO below it.
  virtual std::size_t unsent_bytes() const noexcept {return 0;}

  /// Human-readable endpoint, e.g. "tcp://127.0.0.1:9750".
  virtual std::string endpoint() const = 0;
};

using TransportPtr = std::unique_ptr<Transport>;

}  // namespace mission_link::transport

#endif  // MISSION_LINK_CORE__TRANSPORT__TRANSPORT_HPP_
