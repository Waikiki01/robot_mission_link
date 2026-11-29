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

#ifndef MISSION_LINK_CORE__PROTOCOL__CODEC_HPP_
#define MISSION_LINK_CORE__PROTOCOL__CODEC_HPP_

#include <google/protobuf/message_lite.h>

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "mission_link/v1/mission_link.pb.h"
#include "mission_link_core/protocol/frame.hpp"

/// Glue between the framing layer and the protobuf schema.
namespace mission_link::protocol
{

/// Serialises `message` directly into a sealed frame buffer (single
/// allocation, no intermediate copy). Returns std::nullopt if the message
/// cannot be serialised or exceeds `max_payload_size`.
std::optional<std::vector<uint8_t>> encode_message(
  MessageType type, uint16_t flags, uint64_t sequence,
  const google::protobuf::MessageLite & message,
  uint32_t max_payload_size = kDefaultMaxPayloadSize);

/// Parses a frame payload into `out`. Returns false on malformed input.
bool decode_payload(const Frame & frame, google::protobuf::MessageLite & out);

/// Name of the populated payload in a SensorData ("imu", "point_cloud", ...).
const char * payload_name(const v1::SensorData & data) noexcept;

/// One-line, human-readable summary of a SensorData payload, shared by the
/// robot-side TX log and the server-side RX log so both print identically.
std::string describe(const v1::SensorData & data);

}  // namespace mission_link::protocol

#endif  // MISSION_LINK_CORE__PROTOCOL__CODEC_HPP_
