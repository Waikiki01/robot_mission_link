# robot_mission_link

**A modular, reliable robot-to-Mission-Planner communication stack for ROS 2 Jazzy (C++17).**

A ROS 2 node subscribes to a robot's sensor topics, here the
[UrbanLoco](https://github.com/weisongwen/UrbanLoco) Hong Kong dataset (IMU,
GNSS, 32-beam LiDAR, camera). It validates and compacts each message, then
streams it to a Mission Planner server over **Mission Link**, a small,
versioned protocol: **TCP + CRC-checked binary framing + Protocol Buffers**.
A reference server prints everything it receives in the terminal.

```
 ros2 bag play ──► mission_link_bridge ══ TCP / Mission Link ══► mission_planner_server
 (UrbanLoco HK)    (ROS 2 node, C++)                              (prints RX data + stats)
```

**Highlights**

- **Clear separation of concerns.** Subscription, conversion and transmission
  are separate layers. Networking lives in its own ROS-free library
  (`LinkClient`), reused unchanged by the server and the tests.
- **Reliability where it matters.** Each channel has a delivery class:
  `reliable` (ACK + retransmit + server-side de-duplication, survives
  reconnects) for GNSS/INS, and `best_effort` (bounded, drop-oldest, max-age)
  for high-rate IMU/LiDAR/camera.
- **Real-time behaviour under congestion, measured.** ROS callbacks never
  block on the network. Strict-priority scheduling, a capped kernel backlog
  and **fragmentation with preemption** let a GNSS fix overtake a 240 KB LiDAR
  scan that is already being sent. On an emulated 2 Mbit/s uplink, GNSS
  latency dropped from **4.2 s worst-case to 0.29 s** ([§5.4](#54-constrained-uplinks-measured)).
- **Connection management.** Non-blocking connect with timeout, exponential
  back-off with jitter, heartbeats with RTT measurement, liveness detection,
  TCP keep-alive and `TCP_USER_TIMEOUT`, and a graceful GOODBYE.
- **Defensive input handling.** Every sensor message is validated (NaN,
  impossible coordinates, truncated buffers, field layouts). Network input is
  CRC-checked (separate header and payload CRCs), size-bounded and
  re-synchronised. Configuration is validated at startup with actionable
  errors.
- **Extensible.** A new message type is one converter plus one registry line.
  Unknown types are forwarded automatically as raw CDR. New transports
  implement one interface.
- **Multi-architecture.** Endian-explicit wire format and a dependency-light
  build. Multi-arch Docker image (amd64 + arm64). The CI matrix runs on x86-64
  and AArch64 runners.
- **Validated on the complete real dataset** (`HK-Data20190426-2`, all 261 s
  and 33 149 messages: every GNSS, odometry, INS and LiDAR message delivered)
  and with 92 unit,
  end-to-end and launch-integration tests plus the ROS 2 linters (332 checks
  in total). Clean under ASan, UBSan and TSan, and revised after an
  independent code review.

---

## Contents

1. [Dataset](#1-dataset)
2. [Quick start](#2-quick-start)
3. [Software architecture](#3-software-architecture)
4. [Communication protocol and message format](#4-communication-protocol-and-message-format)
5. [Data handling and transmission](#5-data-handling-and-transmission)
6. [Error handling, validation and connection management](#6-error-handling-validation-and-connection-management)
7. [Building and running](#7-building-and-running)
8. [Configuration](#8-configuration)
9. [Testing](#9-testing)
10. [Extending the system](#10-extending-the-system)
11. [Multi-architecture support](#11-multi-architecture-support)
12. [Design decisions and trade-offs](#12-design-decisions-and-trade-offs)
13. [Repository layout](#13-repository-layout)

---

## 1. Dataset

| | |
|---|---|
| **Name** | **UrbanLoco — Dataset 1: `HK-Data20190426-2`** (Whampoa, Hong Kong, 2019-04-26) |
| **File** | `20190331WH_0.db3` + `metadata.yaml` (rosbag2, sqlite3 storage, 41.6 GB, 261 s, 33 149 messages) |
| **Repository** | <https://github.com/weisongwen/UrbanLoco> |
| **Download** | [Dropbox](https://www.dropbox.com/scl/fo/zrsmoddbq96t4go1wbxwp/AJw_DGVXng06DmLx9j9iQMs?rlkey=rk11n8tt62ejbg8mbixrm6quz&e=1&st=j7sy3izj&dl=0) · [Baidu](https://pan.baidu.com/s/1-5d8xM1tzfsSSueTiU6-MQ?pwd=sufc) (links from the UrbanLoco README) |

Topics bridged, configured in [`urbanloco_hk.yaml`](mission_link_bridge/config/urbanloco_hk.yaml).
They come from the bag's own `metadata.yaml`, which **differs from the
UrbanLoco README**. The README lists `/ublox_node/fix`, but this bag records
GNSS as `/navsat/fix` and `/novatel/pvafix`, and the camera is 2448×2048
rather than 1920×1200. A config written from the README alone would never
have delivered GNSS.

| Topic | Sensor | Rate | Channel | Class | Priority |
|---|---|---|---|---|---|
| `/navsat/fix` | GNSS receiver (`NavSatFix`) | 1 Hz | `gnss` | reliable | 100 |
| `/novatel/pvafix` | NovAtel SPAN-CPT RTK/INS (`NavSatFix`) | 1 Hz | `span_fix` | reliable | 95 |
| `/navsat/odom` | Odometry (`nav_msgs/Odometry`) | 1 Hz | `odom` | reliable | 90 |
| `/novatel_data/inspvax` | SPAN-CPT INS (`novatel_oem7_msgs/INSPVAX`) | 1 Hz | `ins` | reliable (raw CDR) | 85 |
| `/imu/data` | Xsens MTi-10 | 100 Hz | `imu` | best-effort | 50 |
| `/velodyne_points` | Velodyne HDL-32E | 10 Hz | `lidar` | best-effort, voxel 0.2 m | 10 |
| `/camera/image_color` | 2448×2048 bgr8 camera | 10 Hz → 5 Hz | `camera` | best-effort, JPEG ≤ 960 px | 5 |

The NovAtel topics (`inspvax`, `inscov`, `bestpos`, `corrimudata`) use
`novatel_oem7_msgs`. Install `ros-jazzy-novatel-oem7-msgs` so `ros2 bag play`
can publish them (the Docker image includes it). Without it, they are skipped
and every other topic still works.

The bag files are not included in this repository. Without the dataset you
can run the whole pipeline with `hk_sensor_simulator`. It publishes the same
topics, types, rates and camera resolution with synthetic data, and the CI
integration test uses it.

---

## 2. Quick start

```bash
# Native (ROS 2 Jazzy, Ubuntu 24.04)
mkdir -p ~/mission_link_ws/src && cd ~/mission_link_ws/src
git clone https://github.com/Waikiki01/robot_mission_link.git
cd .. && rosdep install --from-paths src --ignore-src -y
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# Terminal 1: the Mission Planner server (local only)
ros2 run mission_link_server mission_planner_server

# Terminal 2: the robot-side bridge
ros2 launch mission_link_bridge bridge.launch.py

# Terminal 3: the data
ros2 bag play /path/to/HK-Data20190426-2
#   ...or, without the dataset:
ros2 run mission_link_bridge hk_sensor_simulator
```

Or start everything with one command: `ros2 launch mission_link_bridge demo.launch.py bag:=/path/to/bag`
(or `simulate:=true`). With Docker: `docker compose --profile sim up`.
See [§7](#7-building-and-running).

---

## 3. Software architecture

### 3.1 Packages

The colcon workspace has three packages with strictly one-directional
dependencies:

| Package | Depends on | Responsibility |
|---|---|---|
| **`mission_link_core`** | protobuf only (**no ROS**) | Wire schema, framing + CRC, `Transport` interface + TCP implementation, `LinkClient` (session, queues, scheduler, reliability, reconnection). |
| **`mission_link_server`** | `mission_link_core` (**no ROS**) | `MissionServer`: poll-based multi-robot server with sessions, ACKs, de-duplication, timeouts and an observer hook. `ConsoleReporter` and the `mission_planner_server` executable. |
| **`mission_link_bridge`** | core + `rclcpp` | `SensorBridgeNode` (ROS 2 component), topic adapters and converters, parameter validation, diagnostics, launch files, UrbanLoco config, HK simulator. |

Because the core and server packages are ROS-free, the communication stack is
reusable outside ROS (e.g. linked into a mission-planner backend) and testable
in milliseconds without a ROS graph.

### 3.2 Component view

```mermaid
flowchart LR
  subgraph ROS2["mission_link_bridge (ROS 2 node)"]
    direction TB
    SUB["Subscriptions<br/>(1 callback group / channel)"]
    REG["AdapterRegistry<br/>Imu · NavSatFix · PointCloud2 · Image<br/>CompressedImage · Odometry · Generic(raw CDR)"]
    SINK["ChannelRuntime (ChannelSink)<br/>rate limit · stats · TX log"]
    CFG["BridgeConfig<br/>(validated parameters)"]
    DIAG["/diagnostics"]
    SUB --> REG --> SINK
    CFG -.-> SUB
  end

  subgraph CORE["mission_link_core (no ROS)"]
    direction TB
    LC["LinkClient — the separate transmission class<br/>bounded per-channel queues · priority scheduler<br/>ACK/retransmit · heartbeat · back-off"]
    CODEC["codec + FrameEncoder/Decoder<br/>protobuf · CRC-32 · resync"]
    TR["Transport (interface)<br/>└ TcpTransport (non-blocking)"]
    LC --> CODEC --> TR
  end

  subgraph SRV["mission_link_server (no ROS)"]
    MS["MissionServer<br/>poll() loop · sessions · ACK · dedup"]
    OBS["ServerObserver<br/>└ ConsoleReporter (terminal)"]
    MS --> OBS
  end

  SINK -- "publish(channel, SensorData)<br/>(non-blocking)" --> LC
  TR == "TCP :9750" ==> MS
  SINK -.-> DIAG
```

### 3.3 Key classes

| Class | Layer | Responsibility |
|---|---|---|
| `SensorBridgeNode` | ROS | Glue only. Loads config, creates one adapter and subscription per channel (with graph-based type and QoS auto-detection), forwards to `LinkClient`, reports stats and diagnostics. |
| `TopicAdapter` / `TypedAdapter<Msg>` / `GenericAdapter` | ROS | Turn one topic into a stream of `SensorData`. Typed adapters call a pure converter; the generic one forwards CDR bytes for any type. |
| `AdapterRegistry` | ROS | Maps a ROS type name to an adapter factory. The extension point for new sensors. |
| `PointCloudConverter`, `ImageConverter`, `convert_*()` | ROS | Pure, unit-tested conversion and validation. No node dependency. |
| `RateLimiter` | ROS | Lock-free per-channel rate cap that tolerates jitter. |
| **`LinkClient`** | core | **The transmission class.** Thread-safe `publish()`, plus an I/O thread that owns all networking. |
| `Transport` / `TcpTransport` | core | Byte-stream abstraction. TCP with timeouts, keep-alive and `TCP_USER_TIMEOUT`, IPv4/IPv6/DNS. |
| `FrameDecoder`, `encode_message()` | core | Framing, CRC-32 (slicing-by-8), stream re-synchronisation. |
| `MissionServer` | server | Multi-robot endpoint: handshake, sessions, ACKs, de-duplication, heartbeat echo, timeouts, back-pressure. |
| `ConsoleReporter` | server | Terminal presentation (RX lines + statistics table) via the `ServerObserver` hook. |

### 3.4 Threading model

```
 ROS executor threads (MultiThreadedExecutor, 1 callback group per channel)
   imu cb ─┐   lidar cb ─┐   camera cb ─┐      ← convert + serialise in parallel
           ▼             ▼              ▼
      LinkClient::publish()  — mutex-protected O(1) push to a bounded deque, wake I/O thread
                                   │
 LinkClient I/O thread (1)         ▼
   poll(socket, wake-pipe) → handshake → schedule by priority → non-blocking write
                           → read ACK / HEARTBEAT → retransmit timers → reconnect
```

- Executor threads **never touch the socket**. The worst a callback can do is
  briefly take the queue mutex (an O(1) push).
- The I/O thread is a single-owner event loop with no socket locks. A partial
  write is resumed on `POLLOUT`, so a full socket buffer never blocks reading
  ACKs or sending heartbeats.
- The server is a single-threaded `poll()` loop. That is ample for a fleet of
  robots on one link each, and it avoids locking entirely.

---

## 4. Communication protocol and message format

Full specification: **[docs/PROTOCOL.md](docs/PROTOCOL.md)**.

### 4.1 Why TCP + custom framing + Protocol Buffers

| Option | Verdict | Reason |
|---|---|---|
| **TCP + framing + protobuf** ✅ | chosen | Reliable ordered stream from the kernel, with no broker or extra runtime. Protobuf adds compact binary encoding, a typed schema shared with the server, backward-compatible evolution, and code generation for every major language. Builds anywhere `protoc` exists. |
| MQTT | rejected here | Needs a broker (another moving part on the server side). QoS 1/2 duplicates what we need, but with less control over priority and back-pressure. A good choice when a broker is already part of the infrastructure. |
| gRPC streaming | rejected here | HTTP/2 and a large dependency tree that is awkward to cross-compile for ARM robots. Flow-control and priority behaviour under a congested uplink are opaque. |
| ZeroMQ | rejected here | No built-in delivery guarantees across reconnects and silent drops at the high-water mark. We would rebuild ACKs on top anyway. |
| DDS / ROS 2 over WAN | rejected | Discovery and multicast are unsuitable over NAT and cellular. Exposes the whole ROS graph. |
| JSON | rejected | 3–10× larger and slow to (de)serialise for 100 Hz IMU and 400 kB point clouds. Raw binary blobs need base64. |

The protocol keeps TCP's simplicity but doesn't trust it blindly:

- A CRC-32 over each frame catches corruption that TCP's 16-bit checksum and
  middleboxes miss. The magic word allows re-synchronisation.
- Application-level ACKs matter because TCP ACKs only prove the peer's
  *kernel* got the bytes. If the connection dies, anything in flight is lost
  unless the application retransmits it.
- Heartbeats with RTT detect dead peers in seconds, where the default TCP
  timeout takes minutes.

### 4.2 Frame format

28-byte little-endian header and protobuf payload (full spec in [docs/PROTOCOL.md](docs/PROTOCOL.md)):

| Offset | Size | Field |
|---|---|---|
| 0 | 4 | magic `"MLNK"` |
| 4 | 1 | version (1) |
| 5 | 1 | type: HELLO, HELLO_ACK, DATA, ACK, HEARTBEAT, GOODBYE, FRAGMENT |
| 6 | 2 | flags (bit 0 = ACK_REQUIRED) |
| 8 | 8 | sequence number |
| 16 | 4 | payload size (≤ 16 MiB) |
| 20 | 4 | payload CRC-32 (zlib-compatible) |
| 24 | 4 | **header CRC-32**, verified before trusting the payload size, so a corrupted length can't stall the stream |

Large DATA frames are sent as `FRAGMENT`s (16 KiB by default) when the server
advertises support in `HELLO_ACK`, so higher-priority frames can overtake them
([§5.4](#54-constrained-uplinks-measured)).

### 4.3 Payload schema (`mission_link.v1`)

`SensorData { channel_id, capture_time_ns, oneof payload }`. The payload types:

| ROS type | Wire message | Encoding |
|---|---|---|
| `sensor_msgs/Imu` | `ImuSample` | Orientation, rates, acceleration, all 3 covariances. |
| `sensor_msgs/NavSatFix` | `GnssFix` | Status, service, lat/lon/alt, covariance + type. |
| `sensor_msgs/PointCloud2` | `PointCloud` | Packed little-endian `float32 [x,y,z,intensity]` after range gate + voxel grid; source count + bounding box. |
| `sensor_msgs/Image` | `Image` | JPEG / PNG (optionally downscaled), raw, or metadata only. |
| `sensor_msgs/CompressedImage` | `Image` | Passed through (no re-encoding). |
| `nav_msgs/Odometry` | `Odometry` | Pose + twist. |
| **any other type** | `RawRosMessage` | ROS 2 CDR bytes + type name. Lossless, decodable by any ROS-aware consumer. |

Each payload carries the original ROS header stamp (`stamp_ns`, `frame_id`)
**and** `capture_time_ns`, the robot's wall-clock time at reception. The
server uses the latter to report end-to-end latency.

---

## 5. Data handling and transmission

### 5.1 Pipeline

```
ROS msg ─► admit()          rate limiter (per channel, lock-free)          → drop early, before any work
        ─► convert()        validate + compact (voxel / JPEG / copy)       → reject invalid with reason
        ─► publish()        serialise into one buffer, assign sequence,    → bounded queue, drop-oldest
                            push to the channel queue
        ─► I/O thread       strict priority, round-robin among equals,     → reliable: window ≤ max_unacked
                            skip stale (max_age); large frames split into
                            fragments; higher priority preempts between
                            fragments; ≤ 16 KiB queued in the kernel
        ─► server           header CRC → payload CRC → reassemble → decode → (reliable) ACK + dedup → deliver
```

### 5.2 Delivery classes and back-pressure

| | `reliable` (GNSS, odometry, INS) | `best_effort` (IMU, LiDAR, camera) |
|---|---|---|
| Guarantee | At-least-once on the wire, exactly-once at the server, across reconnects (while the server keeps the session) | Latest data wins |
| On congestion | Flow control: at most `max_unacked` frames in flight (and never more than the server's advertised de-dup window) | Oldest queued sample dropped; samples older than `max_age_ms` discarded |
| On disconnect | Buffered (GNSS: 600 entries = 10 min) and **retransmitted after reconnect** | Small queue keeps only the freshest samples |
| Typical queue | 600 | IMU 200 (2 s) · LiDAR 2 · camera 2 |

Strict priority (GNSS 100 > SPAN 95 > odometry 90 > INS 85 > IMU 50 > LiDAR 10
> camera 5) means a saturated uplink sheds camera and LiDAR first. Fairness
among equal priorities is round-robin.

### 5.3 Subscription QoS: why `qos: auto` is the default

A best-effort subscription to a reliable publisher silently downgrades the
DDS link to best-effort. A multi-MB `PointCloud2` or `Image` travels as
hundreds of UDP fragments, and losing **any** fragment loses the whole
message. Measured at full HK resolution: a best-effort subscription received
**LiDAR at ~5 Hz and the camera at ~1.6 Hz instead of 10 Hz**. Under
`qos: auto`, each channel waits until a publisher appears and then matches
its reliability (reliable for `ros2 bag play` and most drivers, best-effort
otherwise). The same run then reaches the **full 10 Hz** on both streams.

History depth matters too. In a full playback of the bag, DDS sometimes
delivers the ~2 MB LiDAR scans in bursts. With a 2-deep subscription queue
(plus a 10 Hz rate cap that dropped the second scan of each burst), only
**67 % of the scans** reached the server in some stretches of the drive.
With `qos_depth: 10` and no cap on an already-10 Hz sensor, **2 446 of 2 447
scans** arrive over the whole recording.

### 5.4 Constrained uplinks (measured)

A robot's uplink (LTE, mesh radio, Wi-Fi at range) is often far below the
sensor data rate. To test this, [`tools/link_emulator.py`](tools/link_emulator.py)
is a TCP proxy with a bandwidth cap and delay (no root, no `tc`). I played
the real bag through it at **2 Mbit/s, 40 ms**, about a tenth of what the
compressed streams need, and measured end-to-end latency at the server:

| GNSS `/navsat/fix` latency (2 Mbit/s, 40 ms link) | p50 | p95 | max |
|---|---|---|---|
| Initial design: priority queue only | 1.2–2.0 s | 3.1–3.6 s | **4.2 s** |
| + cap on bytes queued in the kernel | 0.62 s | 0.69 s | 0.72 s |
| **+ fragmentation with preemption (final)** | **0.27 s** | **0.27 s** | **0.29 s** |

The cause was **head-of-line blocking**. Priority scheduling only orders
frames inside the application. Once a frame is handed to the kernel, it
joins a FIFO send buffer that can hold several 240 KB LiDAR scans, and a
240 KB frame takes ~1 s to send at 2 Mbit/s. The fix has two parts:

1. **Keep the backlog where it can be prioritised.** A new frame is handed
   to the socket only while fewer than `max_unsent_bytes` (16 KiB) are
   unsent (`SIOCOUTQNSD`), and `TCP_NOTSENT_LOWAT` wakes the I/O thread
   exactly when the kernel drains below that.
2. **Fragmentation with preemption.** Frames above 16 KiB are split, and a
   higher-priority frame is sent between fragments, like HTTP/2 stream
   interleaving. GNSS then waits for at most about one fragment.

With the final design, IMU and all position data keep their full rate on the
2 Mbit/s link, while LiDAR and camera degrade, which is the intended
priority order. On a 1 Mbit/s link GNSS stays at ~0.5 s. On an unconstrained
link fragmentation costs nothing measurable (GNSS 0.1 ms, LiDAR 10 Hz).

The same weakness also caused **false disconnects**. An independent review
reproduced it: a 400 KB frame on a 100 KB/s link delayed the heartbeat echo
past the liveness timeout, giving 4 reconnects in 20 s. Two fixes now prevent
it. Heartbeats wait at most one fragment, and data bytes the peer is still
accepting count as proof of liveness. A hung server is still detected: its
receive buffer fills, writes stall, and the timeout fires (covered by a test).

### 5.5 Bandwidth reduction (real dataset)

Measured on `HK-Data20190426-2` (first 180 s of the recording, all topics):

| Stream | Raw ROS size | Transmitted | Notes |
|---|---|---|---|
| LiDAR HDL-32E, 10 Hz | ~1.8 MB/scan (56 839 pts) | ~245 KB/scan (~15 k pts) | Voxel 0.2 m + 1–80 m range gate, 16 B/point |
| Camera 2448×2048 bgr8, 10 Hz | 14.3 MB/frame | ~55 KB/frame at 5 Hz | Downscaled to 960×803, JPEG q70, 5 Hz cap |
| IMU, 100 Hz | — | ~375 B/sample on the wire | Includes all three covariance matrices |
| GNSS / odometry, 1 Hz | — | ~160 B/message | Reliable (ACKed) |

The total uplink drops from **~160 MB/s raw to ~2.6 MB/s, about 60× less**.
LiDAR dominates the remainder. Raise `voxel_size` or lower `max_rate_hz` for
tighter links.

End-to-end latency on an unconstrained link (ROS callback → server receive,
including conversion): GNSS and odometry ~0.1–0.2 ms, IMU p50 0.15 ms,
LiDAR p50 ~3 ms (voxelisation), camera p50 ~5.5 ms (resize + JPEG of a 14 MB
frame).

### 5.6 Terminal output

Real output from playing `HK-Data20190426-2` (first 180 s).

**Server** (one line per channel per `--print-rate` interval, plus a stats table):

```
+++ robot 'hk_vehicle_01' CONNECTED from 127.0.0.1:60012 (session 13699219984064953024, client v1.0.0)
23:28:30.335 RX hk_vehicle_01  #1       /imu/data              Imu             379 B  lat   0.20 ms | q=[-0.011 -0.004 -0.912 0.410] gyro=[-0.009 +0.010 -0.007] rad/s acc=[-0.00 -0.08 +9.93] m/s2
23:28:30.435 RX hk_vehicle_01  #11      /velodyne_points       PointCloud   246510 B  lat   6.07 ms | 56839 -> 15398 pts (voxel 0.20m) bbox=[-69.3 -38.5 -4.0]..[79.7 60.9 11.4] 240.6 KiB
23:28:30.520 RX hk_vehicle_01  #21      /camera/image_color    Image         56159 B  lat  11.09 ms | 2448x2048 bgr8 -> 960x803 jpeg 54.8 KiB (src 14.34 MiB)
23:28:30.523 RX hk_vehicle_01  #23      /navsat/odom           Odometry        169 B  lat   0.13 ms [R] | pos=[-88.75 400.46 0.64] vel=[-0.02 +0.11 +0.01] child=base_link
23:28:30.991 RX hk_vehicle_01  #77      /navsat/fix            GnssFix         165 B  lat   0.13 ms [R] | GBAS_FIX lat=22.3051008 lon=114.1894415 alt=5.70m sigma_e=1.28m
==== Mission Planner stats | window 7.4 s | robots online 1 | rx 2542.1 KiB/s | msgs 5032 dup 0 malformed 0 framing-err 0 ====
ROBOT          CHANNEL    TOPIC                    TYPE        RATE Hz     KiB/s LATENCY p50/p95/max ms   DUP     TOTAL
hk_vehicle_01  gnss       /navsat/fix              GnssFix         1.0       0.1         0.15/0.18/0.18     0        43
hk_vehicle_01  span_fix   /novatel/pvafix          GnssFix         1.0       0.1         0.15/0.20/0.76     0        43
hk_vehicle_01  odom       /navsat/odom             Odometry        1.0       0.2         0.15/0.21/0.37     0        43
hk_vehicle_01  imu        /imu/data                Imu            95.2      34.9         0.15/0.80/1.78     0      4287
hk_vehicle_01  lidar      /velodyne_points         PointCloud      9.1    2241.3         3.13/4.25/4.84     0       405
hk_vehicle_01  camera     /camera/image_color      Image           4.8     265.4         5.44/7.32/7.96     0       211
```

`[R]` marks reliable (ACKed) frames. `lat` is the end-to-end latency.

**Bridge** (what is being sent, plus a per-channel table every 5 s):

```
TX #11      /velodyne_points       PointCloud   246510 B | 56839 -> 15398 pts (voxel 0.20m) bbox=[-69.3 -38.5 -4.0]..[79.7 60.9 11.4] 240.6 KiB
TX #21      /camera/image_color    Image         56159 B | 2448x2048 bgr8 -> 960x803 jpeg 54.8 KiB (src 14.34 MiB)
Mission link CONNECTED tcp://127.0.0.1:9750 | session 13699219984064953024 | rtt 0.14 ms | tx 2618.6 KiB/s | unacked 0 | connections 1
  CHANNEL  TOPIC                    TYPE                            RX/s    TX/s    KiB/s   RLIM  QDROP  STALE   ERR  RTX QUEUE
  gnss     /navsat/fix              sensor_msgs/msg/NavSatFix        1.0     1.0      0.2      0      0      0     0    0     0
  span_fix /novatel/pvafix          sensor_msgs/msg/NavSatFix        1.0     1.0      0.2      0      0      0     0    0     0
  odom     /navsat/odom             nav_msgs/msg/Odometry            1.0     1.0      0.2      0      0      0     0    0     0
  imu      /imu/data                sensor_msgs/msg/Imu            100.0   100.0     37.0      0      0      0     0    0     0
  lidar    /velodyne_points         sensor_msgs/msg/PointCloud2     10.0     9.4   2306.4      5      0      0     0    0     0
```

Columns: `RLIM` = dropped by the rate cap (camera 10 → 5 Hz), `QDROP` / `STALE`
= dropped by back-pressure / age, `ERR` = invalid input, `RTX` = reliable
retransmissions.

---

## 6. Error handling, validation and connection management

| Concern | Handling |
|---|---|
| Server not running / unreachable | Non-blocking connect with timeout. Exponential back-off (250 ms → 5 s, ±20 % jitter against thundering herds). Failure logs are rate-limited (attempts 1, 2, 4, 8, …). |
| Connection drop mid-stream | Detected via read/write errors, `POLLERR`, `TCP_USER_TIMEOUT` and the liveness timeout. Partial frames and reassemblies are abandoned. Reliable frames are retransmitted in the same session after reconnecting. |
| Slow uplink vs. liveness | Heartbeats wait at most one fragment. Data bytes the peer keeps accepting also count as proof of life, so congestion is never mistaken for a dead link, while a hung server (receive buffer full, writes stalled) is still detected. |
| Half-open TCP | Liveness timeout on the robot and client timeout on the server. The server lets a new connection supersede the stale one for the same session. |
| Duplicates after retransmit | Per-session de-duplication window on the server, advertised in HELLO_ACK. The robot never has more reliable frames in flight than the window. ACKs are idempotent. |
| Corrupted bytes on the wire | Separate header and payload CRC-32s. The decoder discards one byte, re-synchronises on the magic word, and counts the error. A corrupted length field is rejected immediately instead of stalling the stream. |
| Oversized or malicious frames | 16 MiB payload cap. Fragment reassembly is bounded (in-order only, ≤ 16 concurrent, size-capped). Bounded per-connection outbound buffer. `max_clients` limit. |
| Server resource exhaustion | `accept()` failing with EMFILE/ENFILE pauses accepting for 500 ms instead of spinning. Disconnected sessions expire after `session_ttl` (10 min), and departed robots' console rows are dropped, so memory stays bounded for a long-running fleet server. |
| Protocol violations | DATA before HELLO, out-of-order fragments, or an unknown frame type closes the connection. An invalid `robot_id` or session gets HELLO_ACK `accepted=false` with a reason. |
| Invalid sensor data | Converters reject non-finite IMU values, impossible GNSS fixes, truncated or inconsistent point clouds (including overlapping x/y/z fields) and images, unsupported encodings, and endianness mismatches. Allocations are capped. Any exception during conversion drops that one message, never the node. Rejections are logged (throttled) and counted per channel. |
| Unknown or missing message type | Unknown types go to the raw-CDR generic adapter. A type that isn't installed disables that channel with a clear error; the other channels continue. |
| Misconfiguration | Every parameter is declared with a description and range-checked at startup (`parameter 'imu.queue_depth': must be within 1..100000`). Adapter parameters discovered later, when a publisher appears, disable only that channel instead of crashing the bridge. |
| Shutdown / component unload | Ctrl-C stops subscriptions, flushes queues (≤ `shutdown_flush_ms`), sends GOODBYE and joins the I/O thread. Callbacks share ownership of their channel state and the link, so unloading the component while a callback runs is safe. |
| Observability | Terminal statistics on both sides, `/diagnostics` (OK / WARN / ERROR with link and channel counters), and the RTT. |

---

## 7. Building and running

### 7.1 Native build (Ubuntu 24.04 + ROS 2 Jazzy)

```bash
mkdir -p ~/mission_link_ws/src && cd ~/mission_link_ws/src
git clone https://github.com/Waikiki01/robot_mission_link.git
cd ~/mission_link_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y     # protobuf, OpenCV, diagnostics, ...
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

CMake options: `-DMISSION_LINK_WERROR=ON` (warnings are errors, used in CI)
and `-DMISSION_LINK_SANITIZE=ON` (ASan + UBSan).

### 7.2 Run with the UrbanLoco bag (three terminals)

```bash
# 1) Local Mission Planner server — prints everything it receives
ros2 run mission_link_server mission_planner_server            # --help for options

# 2) Robot-side bridge via launch file
ros2 launch mission_link_bridge bridge.launch.py               # server_host:=… server_port:=… robot_id:=…

# 3) Play the dataset
ros2 bag play ~/datasets/HK-Data20190426-2
```

One-command alternative:

```bash
ros2 launch mission_link_bridge demo.launch.py bag:=$HOME/datasets/HK-Data20190426-2
ros2 launch mission_link_bridge demo.launch.py simulate:=true      # no dataset needed
```

### 7.3 Docker

```bash
docker build -t robot_mission_link .                                  # build
docker build --build-arg RUN_TESTS=true -t robot_mission_link .       # build + run all tests

docker compose up mission_planner bridge          # server + bridge; play a bag on the host
docker compose --profile sim up                   # + HK simulator
BAG=$HOME/datasets/HK-Data20190426-2 docker compose --profile bag up   # + bag playback
```

The image is multi-stage: dependencies are installed by `rosdep` from the
`package.xml` files (a cached layer), then the build, then a runtime image
running as a non-root user. Compose uses host networking and IPC, so DDS works
between containers and with a bag played on the host.

### 7.4 Demo video checklist

1. **Build and test:** `colcon build` then `colcon test && colcon test-result --verbose`
   (or `docker build --build-arg RUN_TESTS=true .`).
2. **Launch:** terminal 1 `ros2 run mission_link_server mission_planner_server`,
   terminal 2 `ros2 launch mission_link_bridge bridge.launch.py`.
3. **Play the bag:** terminal 3 `ros2 bag play <HK-Data20190426-2>`. The bridge
   shows `TX …` lines and its stats table.
4. **Server output:** terminal 1 shows the robot connecting, `RX …` lines per
   sensor and the statistics table.
5. *(Optional, shows robustness)* Ctrl-C the server while the bag plays, then
   restart it. The bridge logs the lost link, backs off, reconnects, and
   delivers the GNSS fixes buffered during the outage.
6. *(Optional, shows real-time behaviour)* Run the bridge through the link
   emulator ([§7.5](#75-emulating-a-slow-uplink)) and point at the server's
   latency column: GNSS stays at ~0.27 s while LiDAR degrades.

### 7.5 Emulating a slow uplink

```bash
python3 tools/link_emulator.py --listen 9751 --target 9750 --mbps 2 --delay-ms 40
ros2 launch mission_link_bridge bridge.launch.py server_port:=9751
```

---

## 8. Configuration

All parameters are declared with descriptions (`ros2 param describe /mission_link_bridge <name>`).
See [`urbanloco_hk.yaml`](mission_link_bridge/config/urbanloco_hk.yaml) for a commented example.

| Parameter | Default | Description |
|---|---|---|
| `robot_id` | `robot` | Identifier sent to the server (`[A-Za-z0-9_./-]`, ≤ 128). |
| `server.host` / `server.port` | `127.0.0.1` / `9750` | Server endpoint (IPv4, IPv6 or DNS). |
| `server.protocol` | `tcp` | Transport selector (extension point). |
| `server.connect_timeout_ms` | 2000 | TCP connect timeout. |
| `link.heartbeat_interval_ms` / `link.liveness_timeout_ms` | 1000 / 3500 | Heartbeat period / dead-link detection. |
| `link.ack_timeout_ms` | 2000 | Retransmit un-ACKed reliable frames after this. |
| `link.max_unacked` | 1024 | Reliable frames in flight (flow control). |
| `link.backoff_initial_ms` / `link.backoff_max_ms` | 250 / 5000 | Reconnect back-off. |
| `link.max_payload_bytes` | 16 MiB | Largest frame. |
| `link.max_unsent_bytes` | 16384 | Max bytes queued in the kernel below the scheduler (also sets `TCP_NOTSENT_LOWAT`). Bounds head-of-line blocking ([§5.4](#54-constrained-uplinks-measured)). |
| `link.fragment_bytes` | 16384 | Frames above this are fragmented so higher priorities can preempt them (0 = never). |
| `link.shutdown_flush_ms` | 1000 | Flush budget on shutdown. |
| `tcp.no_delay`, `tcp.keepalive`, `tcp.user_timeout_ms` | true, true, 10000 | Socket tuning. |
| `log.tx_period_ms` / `log.stats_period_s` | 1000 / 5.0 | Terminal reporting. |
| `channels` | — | List of channel names. Each has the parameters below. |
| `<ch>.topic` | — | **Required.** ROS topic. |
| `<ch>.type` | `auto` | ROS type, or `auto` to detect from the graph. |
| `<ch>.reliability` | `best_effort` | `best_effort` or `reliable`. |
| `<ch>.priority` | 0 | Higher is sent first. |
| `<ch>.queue_depth` | 10 | Bounded send queue. |
| `<ch>.max_age_ms` | 0 | Discard stale queued samples (0 = never). |
| `<ch>.max_rate_hz` | 0 | Rate cap (0 = forward all). |
| `<ch>.qos` / `<ch>.qos_depth` | `auto` / 10 | Subscription QoS: `auto` matches the publishers' reliability ([§5.3](#53-subscription-qos-why-qos-auto-is-the-default)); `sensor_data`, `reliable`, `system_default`. |
| `<ch>.encoding` | `native` | `native` (typed conversion) or `raw` (CDR passthrough). |
| `<lidar>.voxel_size`, `max_points`, `min_range`, `max_range` | 0.2, 60000, 0.5, 120 | PointCloud2 reduction. |
| `<camera>.image_format`, `jpeg_quality`, `png_compression`, `max_width` | jpeg, 75, 3, 0 | Image encoding. |

Server: `mission_planner_server --bind ADDR --port N --print-rate HZ --stats-interval SEC --client-timeout-ms N --max-clients N --no-color --verbose`.

---

## 9. Testing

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
and 1 Mbit/s ([§5.4](#54-constrained-uplinks-measured)), and by an
independent code review. Its findings (slow-link false disconnects, exceptions
escaping callbacks, unsafe component unload, `EMFILE` busy-loop, unbounded
session memory, stalls on a corrupted length field) are all fixed and covered
by tests.

---

## 10. Extending the system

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

---

## 11. Multi-architecture support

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
- **CI.** [`ci.yml`](.github/workflows/ci.yml) builds and tests on
  `ubuntu-24.04` (x86-64) and `ubuntu-24.04-arm` (AArch64) runners, runs the
  sanitizer job, and builds the multi-arch image.

---

## 12. Design decisions and trade-offs

- **Networking in a ROS-free library.** It keeps the node simple, lets the
  server and any non-ROS backend reuse the exact same protocol code, and
  makes the hard part (reliability under failures) testable deterministically
  in milliseconds.
- **One I/O thread with a non-blocking event loop**, rather than blocking
  sends on executor threads. Network stalls cannot propagate into ROS
  callbacks, and no socket locking is needed.
- **Serialisation on the publishing thread.** Encoding cost is spread across
  executor threads. The I/O thread only moves bytes.
- **Per-channel reliability classes** instead of one global policy.
  Retransmitting a 400 kB LiDAR scan that is already outdated is worse than
  dropping it. A missing GNSS fix is worse than a late one.
- **Strict priority + bounded queues + max-age** give predictable degradation
  on a slow link: the lowest-value data is shed first and memory stays bounded.
- **Lossy reduction is on by default for LiDAR and camera.** It's
  configurable (`voxel_size: 0`, `image_format: raw`) when a high-bandwidth
  link is available.
- **Wall-clock capture time** on the wire alongside the sensor stamp, so the
  server can measure latency even during bag playback with old stamps.
- **Application-level preemption over a single TCP connection**, rather than
  one connection per priority. A single connection keeps ordering,
  congestion control and session state simple. Fragments plus a small
  kernel backlog give most of the latency benefit of separate streams
  (QUIC-style) without their operational cost.

**Limitations and future work**

- Reliable delivery is guaranteed while the bridge process lives and within
  its bounded buffers. Surviving a robot reboot would need a disk-backed
  outbox. The `Transport` and queue boundaries are where that would plug in.
- There is no authentication or encryption yet. The next step is a
  `TlsTransport` (mutual TLS, robot identity from the client certificate)
  behind the existing `Transport` interface.
- Network buffers outside the robot (e.g. bufferbloat in an LTE modem) can
  still add latency the robot can't see. The natural next step is adaptive
  rate control: estimate available bandwidth from ACK timing and adjust
  JPEG quality, voxel size or rate caps to stay just below it. Link-level
  compression (zstd for raw or PNG payloads) fits the same place.
- Latency is measured against the robot's wall clock. Across machines this
  needs NTP or PTP synchronisation, or a heartbeat-RTT-based clock-offset
  estimate.
- A server → robot command channel (mission uploads) would reuse the same
  framing with new message types.

---

## 13. Repository layout

```
robot_mission_link/
├── mission_link_core/                 # ROS-free protocol library
│   ├── proto/mission_link/v1/mission_link.proto
│   ├── include/mission_link_core/{client,protocol,transport,util}/
│   ├── src/…
│   └── test/ (crc32, frame, backoff, link_client)
├── mission_link_server/               # ROS-free reference Mission Planner server
│   ├── include/mission_link_server/{mission_server,console_reporter}.hpp
│   ├── src/{mission_server,console_reporter,main}.cpp
│   └── test/test_end_to_end.cpp
├── mission_link_bridge/               # ROS 2 node, adapters, launch, config, simulator
│   ├── include/mission_link_bridge/…
│   ├── src/{sensor_bridge_node,topic_adapter,conversions,point_cloud_converter,
│   │        image_converter,bridge_config,sensor_bridge_main,hk_sensor_simulator}.cpp
│   ├── config/urbanloco_hk.yaml
│   ├── launch/{bridge,demo}.launch.py
│   └── test/ (unit tests + test_bridge_integration.launch.py)
├── tools/link_emulator.py             # bandwidth/delay-limited TCP proxy for slow-link tests
├── docs/PROTOCOL.md
├── docker/entrypoint.sh
├── Dockerfile · docker-compose.yml · .dockerignore
└── .github/workflows/ci.yml
```

License: Apache-2.0.
