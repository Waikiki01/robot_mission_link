# robot_mission_link

**A modular, reliable robot-to-Mission-Planner communication stack for ROS 2 Jazzy (C++17).**

A ROS 2 node subscribes to a robot's sensor topics, here the
[UrbanLoco](https://github.com/weisongwen/UrbanLoco) Hong Kong dataset (GNSS,
INS, IMU, 32-beam LiDAR, camera). It validates and compacts each message, then
a separate transmission class streams it to a Mission Planner server over
**Mission Link**, a small protocol: **TCP + CRC-checked binary framing +
Protocol Buffers**. A local server prints everything it receives.

![Architecture: ROS 2 topics feed the bridge node, which hands messages to LinkClient; LinkClient sends them over TCP to the Mission Planner server, which returns ACKs and heartbeat echoes](docs/architecture.svg)

### For reviewers

| Assignment item | Where |
|---|---|
| Dataset name and link | [§1 Dataset](#1-dataset) |
| Build, run, launch file, Dockerfile | [§2 Build and run](#2-build-and-run) |
| Overall software architecture | [§3 Software architecture](#3-software-architecture) |
| Communication protocol and message format | [§4 Protocol and message format](#4-communication-protocol-and-message-format) · full spec: [docs/PROTOCOL.md](docs/PROTOCOL.md) |
| Data handling and transmission approach | [§5 Data handling](#5-data-handling-and-transmission) · measurements: [docs/PERFORMANCE.md](docs/PERFORMANCE.md) |
| Error handling, validation, connection management | [§6](#6-error-handling-and-connection-management) · full list: [docs/ERROR_HANDLING.md](docs/ERROR_HANDLING.md) |
| Tests | [§7 Testing and validation](#7-testing-and-validation) |

**Highlights**

- **Separate layers.** Subscription, conversion and transmission are
  independent. All networking lives in `LinkClient`, a ROS-free library that
  the server and the tests reuse.
- **Reliability where it matters.** GNSS, odometry and INS are *reliable*
  (ACKed, retransmitted, de-duplicated, survive reconnects). IMU, LiDAR and
  camera are *best-effort* (fresh data wins, stale data is dropped).
- **Real-time under congestion, measured.** Priorities, a capped kernel
  backlog and fragmentation let a GNSS fix overtake a 240 KB LiDAR scan. On
  an emulated 2 Mbit/s uplink, GNSS worst-case latency went from **4.2 s to
  0.29 s**.
- **Validated on the complete dataset.** All 261 s and 33 149 messages played
  end-to-end: every GNSS, odometry, INS and LiDAR message delivered, zero
  errors. 332 automated checks, clean under ASan/UBSan/TSan, CI on x86-64 and
  ARM.

---

## 1. Dataset

| | |
|---|---|
| **Name** | **UrbanLoco, Dataset 1: `HK-Data20190426-2`** (Whampoa, Hong Kong, 2019-04-26) |
| **File** | `20190331WH_0.db3` + `metadata.yaml` (rosbag2, sqlite3, 41.6 GB, 261 s, 33 149 messages) |
| **Repository** | <https://github.com/weisongwen/UrbanLoco> |
| **Download** | [Dropbox](https://www.dropbox.com/scl/fo/zrsmoddbq96t4go1wbxwp/AJw_DGVXng06DmLx9j9iQMs?rlkey=rk11n8tt62ejbg8mbixrm6quz&e=1&st=j7sy3izj&dl=0) · [Baidu](https://pan.baidu.com/s/1-5d8xM1tzfsSSueTiU6-MQ?pwd=sufc) (links from the UrbanLoco README) |

Bridged topics, configured in [`urbanloco_hk.yaml`](mission_link_bridge/config/urbanloco_hk.yaml).
They are taken from the bag's own `metadata.yaml`, which differs from the
UrbanLoco README (GNSS is `/navsat/fix`, not `/ublox_node/fix`; the camera is
2448×2048).

| Topic | Sensor | Rate | Class | Priority |
|---|---|---|---|---|
| `/navsat/fix` | GNSS receiver | 1 Hz | reliable | 100 |
| `/novatel/pvafix` | NovAtel SPAN-CPT RTK/INS fix | 1 Hz | reliable | 95 |
| `/navsat/odom` | Odometry | 1 Hz | reliable | 90 |
| `/novatel_data/inspvax` | SPAN-CPT INS (vendor type, forwarded as raw CDR) | 1 Hz | reliable | 85 |
| `/imu/data` | Xsens MTi-10 IMU | 100 Hz | best-effort | 50 |
| `/velodyne_points` | Velodyne HDL-32E LiDAR | 10 Hz | best-effort | 10 |
| `/camera/image_color` | 2448×2048 camera | 10 Hz → 5 Hz | best-effort | 5 |

The NovAtel topics need `ros-jazzy-novatel-oem7-msgs` for `ros2 bag play` to
publish them (the Docker image includes it). Without the dataset,
`hk_sensor_simulator` publishes the same topics with synthetic data.

---

## 2. Build and run

```bash
# Build (Ubuntu 24.04 + ROS 2 Jazzy)
mkdir -p ~/mission_link_ws/src && cd ~/mission_link_ws/src
git clone https://github.com/Waikiki01/robot_mission_link.git
cd ~/mission_link_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test && colcon test-result --verbose      # 332 checks

# Run (three terminals, each sourced as above)
ros2 run mission_link_server mission_planner_server        # 1) local server
ros2 launch mission_link_bridge bridge.launch.py           # 2) bridge, via launch file
ros2 bag play ~/datasets/HK-Data20190426-2                 # 3) the dataset
```

Without the dataset, run `ros2 run mission_link_bridge hk_sensor_simulator`
instead of step 3. `ros2 launch mission_link_bridge demo.launch.py bag:=<path>`
(or `simulate:=true`) starts everything at once.

**Docker** (multi-stage, multi-arch: amd64 + arm64):

```bash
docker build -t robot_mission_link .                               # build
docker build --build-arg RUN_TESTS=true -t robot_mission_link .    # build + run all tests
docker compose --profile sim up                                    # server + bridge + simulator
BAG=$HOME/datasets/HK-Data20190426-2 docker compose --profile bag up
```

All parameters: [docs/CONFIGURATION.md](docs/CONFIGURATION.md).

---

## 3. Software architecture

Three packages with one-directional dependencies:

| Package | Depends on | Responsibility |
|---|---|---|
| **`mission_link_core`** | protobuf only (**no ROS**) | Message schema, framing + CRC, TCP transport, and **`LinkClient`**, the transmission class (queues, priorities, ACKs, reconnection). |
| **`mission_link_server`** | core (**no ROS**) | `mission_planner_server`: multi-robot server with sessions, ACKs, de-duplication, timeouts, and terminal output. |
| **`mission_link_bridge`** | core + `rclcpp` | `SensorBridgeNode`: subscribes to topics, converts and validates data, launch files, config, simulator. |

Key classes:

| Class | Role |
|---|---|
| `SensorBridgeNode` | ROS 2 node. One subscription per configured channel; detects each topic's type and QoS from the ROS graph; forwards to `LinkClient`. |
| `AdapterRegistry` / `TypedAdapter` | Maps a ROS type to a converter. Unknown types fall back to raw CDR, so any topic can be bridged. |
| `PointCloudConverter`, `ImageConverter` | Validate and compact LiDAR (voxel grid) and camera (JPEG) data. |
| **`LinkClient`** | **The separate transmission class.** Thread-safe `publish()`; its own I/O thread owns the socket. |
| `MissionServer` | Server endpoint: handshake, ACKs, de-duplication, heartbeat echo. |

**Threading.** ROS callbacks convert data in parallel (one callback group per
channel) and hand it to `LinkClient::publish()`, which only pushes onto a
bounded queue. A single I/O thread does all networking with non-blocking
`poll()`, so a slow or broken network can never block a ROS callback.

---

## 4. Communication protocol and message format

Full specification: **[docs/PROTOCOL.md](docs/PROTOCOL.md)**.

**Why TCP + custom framing + Protocol Buffers**

| Option | Verdict | Reason |
|---|---|---|
| **TCP + framing + protobuf** | **chosen** | Reliable ordered delivery from the kernel, no broker. Protobuf gives compact binary encoding, a typed schema any language can use, and backward-compatible evolution. |
| MQTT | rejected | Needs a broker; less control over priority and back-pressure on a slow link. |
| gRPC | rejected | Heavy dependencies, awkward to cross-compile for ARM; opaque flow control under congestion. |
| ZeroMQ | rejected | No delivery guarantee across reconnects; ACKs would have to be rebuilt anyway. |
| DDS / ROS 2 over WAN | rejected | Discovery breaks across NAT and cellular; exposes the whole ROS graph. |
| JSON | rejected | 3–10× larger and slower for 100 Hz IMU and large point clouds. |

On top of TCP, the protocol adds CRC-32 checksums (catching corruption TCP's
16-bit checksum misses), application-level ACKs (TCP ACKs only prove the
peer's *kernel* got the bytes), and heartbeats (dead links detected in
seconds, not minutes).

**Frame format.** Each message is a 28-byte little-endian header followed by
a protobuf payload:

| Offset | Size | Field |
|---|---|---|
| 0 | 4 | magic `"MLNK"` |
| 4 | 1 | version (1) |
| 5 | 1 | type: HELLO, HELLO_ACK, DATA, ACK, HEARTBEAT, GOODBYE, FRAGMENT |
| 6 | 2 | flags (bit 0 = ACK_REQUIRED) |
| 8 | 8 | sequence number |
| 16 | 4 | payload size (≤ 16 MiB) |
| 20 | 4 | payload CRC-32 |
| 24 | 4 | header CRC-32 (checked before trusting the size field) |

**Payload** (`mission_link.v1.SensorData`): `channel_id`, `capture_time_ns`
and one of:

| ROS type | Wire message | Content |
|---|---|---|
| `sensor_msgs/Imu` | `ImuSample` | Orientation, angular velocity, acceleration, covariances |
| `sensor_msgs/NavSatFix` | `GnssFix` | Status, lat/lon/alt, covariance |
| `nav_msgs/Odometry` | `Odometry` | Pose + twist |
| `sensor_msgs/PointCloud2` | `PointCloud` | Packed `float32 [x,y,z,intensity]` after voxel down-sampling |
| `sensor_msgs/Image` / `CompressedImage` | `Image` | JPEG (downscaled), PNG, raw, or pass-through |
| any other type | `RawRosMessage` | Original ROS 2 CDR bytes + type name (lossless) |

---

## 5. Data handling and transmission

```
ROS msg → rate limit → validate + compact → serialise into the channel's bounded queue
        → I/O thread: highest priority first, stale data skipped, large frames fragmented
        → TCP → server: check CRCs → reassemble → ACK reliable frames, drop duplicates → print
```

**Two delivery classes**

| | `reliable` (GNSS, odometry, INS) | `best_effort` (IMU, LiDAR, camera) |
|---|---|---|
| Guarantee | Delivered exactly once at the server, also across reconnects | Freshest data wins |
| Slow network | Up to 1 024 frames in flight awaiting ACK | Oldest queued sample dropped |
| Server down | Buffered (10 min of GNSS) and **re-sent after reconnect** | Old samples discarded as stale |

ACKs are batched and asynchronous: the robot never waits for one before
sending the next frame (sliding window), and re-sends a frame if no ACK
arrives within 2 s.

**Bandwidth** (real dataset): the uplink drops from ~160 MB/s raw to
**~2.6 MB/s**.

| Stream | Raw | Sent |
|---|---|---|
| LiDAR, 10 Hz | ~1.8 MB/scan | ~245 KB (voxel 0.2 m) |
| Camera, 10 Hz | 14.3 MB/frame | ~55 KB JPEG at 5 Hz |
| IMU, 100 Hz / GNSS, 1 Hz | — | ~375 B / ~160 B per message |

**Slow links.** On an emulated 2 Mbit/s, 40 ms uplink, a priority queue alone
left GNSS waiting behind LiDAR scans in the kernel's send buffer (up to
4.2 s). Capping the kernel backlog (`TCP_NOTSENT_LOWAT`) and fragmenting large
frames so urgent data can overtake them brought GNSS to **0.29 s worst case**
at full rate. Details, plus two DDS subscription pitfalls found during
full-bag playback: [docs/PERFORMANCE.md](docs/PERFORMANCE.md).

**Terminal output** (real run). Server, showing what it receives:

```
+++ robot 'hk_vehicle_01' CONNECTED from 127.0.0.1:60012 (session 13699219984064953024, client v1.0.0)
RX hk_vehicle_01  #77   /navsat/fix        GnssFix       165 B  lat 0.13 ms [R] | GBAS_FIX lat=22.3051008 lon=114.1894415 alt=5.70m
RX hk_vehicle_01  #11   /velodyne_points   PointCloud 246510 B  lat 6.07 ms | 56839 -> 15398 pts (voxel 0.20m)
RX hk_vehicle_01  #21   /camera/image_color Image      56159 B  lat 11.09 ms | 2448x2048 bgr8 -> 960x803 jpeg 54.8 KiB
==== Mission Planner stats | window 5.0 s | robots online 1 | msgs 29104 dup 0 malformed 0 framing-err 0 ====
ROBOT          CHANNEL    TOPIC              TYPE        RATE Hz   LATENCY p50/p95/max ms   DUP   TOTAL
hk_vehicle_01  gnss       /navsat/fix        GnssFix         1.0       0.15/0.18/0.18     0     245
hk_vehicle_01  imu        /imu/data          Imu           100.0       0.15/0.80/1.78     0   24497
hk_vehicle_01  lidar      /velodyne_points   PointCloud     10.0       2.05/2.28/2.39     0    2447
```

Bridge, showing what it sends (`TX` lines and a per-channel table):

```
TX #11      /velodyne_points       PointCloud   246510 B | 56839 -> 15398 pts (voxel 0.20m)
Mission link CONNECTED tcp://127.0.0.1:9750 | rtt 0.14 ms | tx 2618.6 KiB/s | unacked 0 | connections 1
  CHANNEL  TOPIC              RX/s    TX/s   RLIM  QDROP  STALE  ERR  RTX  QUEUE
  gnss     /navsat/fix         1.0     1.0      0      0      0    0    0      0
  lidar    /velodyne_points   10.0    10.0      0      0      0    0    0      0
```

`[R]` = reliable frame, acknowledged by the server. `lat` = end-to-end latency.

---

## 6. Error handling and connection management

- **Server unreachable or link lost:** connect timeout, exponential back-off
  with jitter, automatic reconnect; reliable data is buffered and re-sent.
- **Dead or hung peer:** heartbeats with RTT, liveness timeout,
  `TCP_USER_TIMEOUT`, keep-alive. Congestion is not mistaken for a dead link.
- **Duplicates:** the server de-duplicates retransmitted frames per session.
- **Corrupted or malicious input:** separate header and payload CRCs,
  re-synchronisation, size limits, bounded fragment reassembly; protocol
  violations close the connection.
- **Invalid sensor data:** NaN values, impossible coordinates, truncated or
  inconsistent point clouds and images are rejected per message, never
  crashing the node.
- **Misconfiguration:** every parameter is validated at startup with a clear
  error message.
- **Clean shutdown:** queues flushed, GOODBYE sent on Ctrl-C.

Full list: [docs/ERROR_HANDLING.md](docs/ERROR_HANDLING.md).

---

## 7. Testing and validation

- **332 automated checks** (`colcon test`): unit tests for framing, CRC and
  converters; client/server end-to-end tests (including a server restart
  with no loss or duplicates, 6 concurrent robots, corrupted input); a
  full-system launch test; the ROS 2 linters.
- **Sanitizers:** clean under AddressSanitizer, UBSan and ThreadSanitizer.
- **CI:** build and test on x86-64 and ARM (AArch64), plus a multi-arch
  Docker build ([`ci.yml`](.github/workflows/ci.yml)).
- **Complete real dataset:** GNSS, SPAN, odometry and INS **261/261** each,
  LiDAR **2 607/2 607**, IMU 26 102/26 103, camera at its 5 Hz cap, zero
  duplicates or errors.
- **Failure tests:** server killed and restarted during playback (buffered
  GNSS delivered); 2 and 1 Mbit/s constrained links; an independent code
  review, whose findings are fixed and covered by tests.

Full test list, how to add a sensor or transport, and multi-architecture
notes: [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md).

---

## 8. Design decisions and limitations

- **Networking in a ROS-free library.** The node stays simple, the server
  reuses the same code, and reliability logic is testable in milliseconds.
- **One non-blocking I/O thread** instead of sending from ROS callbacks:
  network stalls never reach the robot's software.
- **Per-channel delivery classes.** Re-sending an outdated LiDAR scan is
  worse than dropping it; a missing GNSS fix is worse than a late one.
- **Strict priorities and bounded queues** give predictable degradation on a
  slow link, with bounded memory.
- **Extensible by design.** New topic: configuration only. New message type:
  one converter + one registry line. New transport (e.g. TLS): implement one
  interface.

**Limitations and next steps:** no encryption or authentication yet (a TLS
transport fits behind the existing interface); buffered reliable data does not
survive a robot reboot (would need a disk-backed queue); adaptive bitrate
(adjusting JPEG quality or LiDAR density to the measured link) is a natural
next step.

---

## 9. Repository layout

```
robot_mission_link/
├── mission_link_core/      # ROS-free protocol library: schema, framing, transport, LinkClient
├── mission_link_server/    # Mission Planner server (mission_planner_server)
├── mission_link_bridge/    # ROS 2 node, launch files, config, HK simulator
├── docs/                   # PROTOCOL · PERFORMANCE · ERROR_HANDLING · CONFIGURATION · DEVELOPMENT
├── tools/link_emulator.py  # bandwidth/delay-limited proxy for slow-link tests
├── Dockerfile · docker-compose.yml
└── .github/workflows/ci.yml
```

License: Apache-2.0.
