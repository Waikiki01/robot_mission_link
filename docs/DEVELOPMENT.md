# Development: testing, extending, multi-architecture

## 1. Testing

```bash
colcon test && colcon test-result --verbose
```

| Suite | Package | What it proves |
|---|---|---|
| `test_crc32` | core | Matches the standard check value and a bit-wise reference for all lengths and alignments; incremental equals one-shot. |
| `test_frame` | core | Little-endian layout; byte-by-byte reassembly; resync after garbage; payload and header CRC corruption; **a corrupted length field doesn't stall the stream**; oversize rejection; random-noise fuzzing; fragment encode/parse; protobuf codec. |
| `test_backoff` | core | Exponential growth, cap, reset, jitter bounds. |
| `test_link_client` | core | Uses a scripted fake server: handshake gating, best-effort delivery, retransmit until ACK, reconnect + retransmit in the same session, priority order, drop-oldest, staleness, heartbeat RTT, liveness reconnect, retry while down, API misuse, **a high-priority frame overtakes a 2 MB frame mid-transfer** (bit-exact reassembly), no fragmentation without server support, **a hung server is detected even while streaming**. |
| `test_end_to_end` | server | Real client ↔ real server: all channels + ACKs, **no loss and no duplicates across a server restart**, duplicate suppression, protocol violations, invalid robot IDs, garbage input, idle timeout, 6 concurrent robots, 4 MB fragmented frames (intact), fragment reassembly and violations, advertised capabilities. |
| `test_conversions`, `test_point_cloud_converter`, `test_image_converter`, `test_rate_limiter`, `test_bridge_config` | bridge | Field mapping and validation per type; padded/FLOAT64/integer-intensity clouds; voxel centroids; truncation, overlapping fields and endianness; every image encoding; jitter-tolerant rate limiting; parameter validation. |
| `test_bridge_integration.launch.py` | bridge | **Full system** via `launch_testing`: simulator → bridge → TCP → server. Asserts the server prints every HK stream *and* a raw-CDR channel of an arbitrary type. After shutdown it asserts every process exited 0 on SIGINT (no escalation), the link flushed, and there were zero framing errors. |
| ament linters | all | `cpplint`, `uncrustify` (ROS 2 style), `copyright`, `lint_cmake`, `xmllint`, `flake8`, `pep257`. |

Sanitizers: build with `-DMISSION_LINK_SANITIZE=ON` (ASan + UBSan) or
`-DCMAKE_CXX_FLAGS=-fsanitize=thread` (TSan). The core and server suites run
clean under all three.

Beyond the automated suite, the system was validated by playing the complete
`HK-Data20190426-2` bag end-to-end (server totals: GNSS, SPAN, odometry and
INS 261/261 each, LiDAR 2 607/2 607, IMU 26 102/26 103, camera at its 5 Hz
cap, 0 duplicates or errors), by a server-kill/restart test during
playback (no reliable data lost or duplicated), by constrained-link runs at 2
and 1 Mbit/s ([PERFORMANCE.md](PERFORMANCE.md#2-constrained-uplinks-measured)), and by an
independent code review. Its findings (slow-link false disconnects, exceptions
escaping callbacks, unsafe component unload, `EMFILE` busy-loop, unbounded
session memory, stalls on a corrupted length field) are all fixed and covered
by tests.

CMake options: `-DMISSION_LINK_WERROR=ON` (warnings are errors, used in CI)
and `-DMISSION_LINK_SANITIZE=ON` (ASan + UBSan).

## 2. Extending the system

**Add a sensor type** (e.g. `sensor_msgs/msg/LaserScan`):

1. Add a `LaserScan` message and a `oneof` entry to `mission_link.proto`. This
   is additive, so it's backward-compatible.
2. Write `bool convert_laser_scan(const LaserScan&, v1::SensorData&, std::string& err)`.
3. Register it in `make_default_registry()`:
   ```cpp
   r.add("sensor_msgs/msg/LaserScan", [](rclcpp::Node &, const std::string &) {
     return std::make_unique<TypedAdapter<sensor_msgs::msg::LaserScan>>(&convert_laser_scan);
   });
   ```
4. Add a channel in YAML. Nothing in the node, link or server changes.

Even without steps 1–3, any topic can be bridged right away as raw CDR
(`encoding: raw` or any unregistered type).

**Add a topic**: append a name to `channels` and give it a `topic`. That's
configuration only.

**Add a transport** (TLS, QUIC, Unix socket, serial radio): implement
`mission_link::transport::Transport` (connect, non-blocking read/write, wait,
interrupt) and select it via `server.protocol`. The session, reliability and
scheduling logic is transport-agnostic.

**Add server-side logic**: implement `ServerObserver` (`on_data`,
`on_session_opened`, …) and attach it to `MissionServer`, the same way the
`ConsoleReporter` is attached.

**Compose with other nodes**: the bridge is an `rclcpp_components` component
(`mission_link::bridge::SensorBridgeNode`). It can be loaded into a container
next to drivers for zero-copy intra-process communication.

## 3. Multi-architecture support

- **Wire format.** All integers and point coordinates are serialised with
  explicit little-endian shifts, never `memcpy` of host integers. Protobuf is
  architecture-neutral. Point clouds and 16-bit images from a source with
  different endianness are detected and rejected explicitly.
- **Code.** C++17 and POSIX only. No inline assembly or intrinsics. CRC
  slicing-by-8 is written portably. Fixed-width integer types are used
  throughout. `MSG_NOSIGNAL`, `TCP_USER_TIMEOUT` and the keep-alive options
  are feature-tested with `#ifdef`.
- **Build.** Dependencies are available as Ubuntu/ROS packages on amd64 and
  arm64. `protoc` runs at build time on the build host (cross-compiling only
  needs `Protobuf_PROTOC_EXECUTABLE` pointed at a host `protoc`).
- **Docker.** `docker buildx build --platform linux/amd64,linux/arm64 .`
  produces native images for x86-64 PCs and ARM robot computers (Jetson,
  Raspberry Pi 5).
- **CI.** [`ci.yml`](../.github/workflows/ci.yml) builds and tests on
  `ubuntu-24.04` (x86-64) and `ubuntu-24.04-arm` (AArch64) runners, runs the
  sanitizer job, and builds the multi-arch image.
