# Performance and real-time behaviour

Measurements behind the summary in the [README](../README.md#5-data-handling-and-transmission).
All numbers come from playing the real `HK-Data20190426-2` bag on one laptop
(WSL2, Ubuntu 24.04, ROS 2 Jazzy).

## 1. Subscription QoS: why `qos: auto` is the default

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

## 2. Constrained uplinks (measured)

A robot's uplink (LTE, mesh radio, Wi-Fi at range) is often far below the
sensor data rate. To test this, [`tools/link_emulator.py`](../tools/link_emulator.py)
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

To reproduce:

```bash
python3 tools/link_emulator.py --listen 9751 --target 9750 --mbps 2 --delay-ms 40
ros2 launch mission_link_bridge bridge.launch.py server_port:=9751
```

## 3. Bandwidth reduction (real dataset)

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
