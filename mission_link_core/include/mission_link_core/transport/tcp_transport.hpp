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

#ifndef MISSION_LINK_CORE__TRANSPORT__TCP_TRANSPORT_HPP_
#define MISSION_LINK_CORE__TRANSPORT__TCP_TRANSPORT_HPP_

#include <netdb.h>

#include <chrono>
#include <cstdint>
#include <string>

#include "mission_link_core/transport/socket_utils.hpp"
#include "mission_link_core/transport/transport.hpp"

namespace mission_link::transport
{

struct TcpTransportOptions
{
  std::string host{"127.0.0.1"};  // IPv4/IPv6 literal or DNS name
  uint16_t port{9750};
  TcpTuning tuning;
};

/// Non-blocking TCP client transport (IPv4 + IPv6, DNS resolution, connect
/// timeout, keep-alive and TCP_USER_TIMEOUT for fast dead-peer detection).
class TcpTransport final : public Transport
{
public:
  explicit TcpTransport(TcpTransportOptions options);
  ~TcpTransport() override;

  Status connect(std::chrono::milliseconds timeout) override;
  void close() noexcept override;
  bool is_open() const noexcept override {return socket_.valid();}

  IoResult read_some(uint8_t * buffer, std::size_t size) override;
  IoResult write_some(const uint8_t * data, std::size_t size) override;
  WaitResult wait(bool want_write, std::chrono::milliseconds timeout) override;
  void interrupt() noexcept override {wake_.notify();}
  std::size_t unsent_bytes() const noexcept override;

  std::string endpoint() const override;

private:
  Status connect_one(
    const addrinfo * ai,
    std::chrono::steady_clock::time_point deadline);

  TcpTransportOptions options_;
  UniqueFd socket_;
  WakePipe wake_;
};

}  // namespace mission_link::transport

#endif  // MISSION_LINK_CORE__TRANSPORT__TCP_TRANSPORT_HPP_
