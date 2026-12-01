# Mission Link wire protocol — version 1

Mission Link is the application protocol between a robot (the
`mission_link_bridge` ROS 2 node) and a Mission Planner server. It runs on top
of any reliable, ordered byte stream; the reference transport is TCP.

* Schema: [`mission_link_core/proto/mission_link/v1/mission_link.proto`](../mission_link_core/proto/mission_link/v1/mission_link.proto)
* Framing code: [`frame.hpp`](../mission_link_core/include/mission_link_core/protocol/frame.hpp) / [`frame.cpp`](../mission_link_core/src/protocol/frame.cpp)

## 1. Framing

Every message is one **frame**: a fixed 28-byte header followed by a protobuf
payload. All integers are **little-endian**, independent of the host CPU.

```
 0                   1                   2                   3
 0 1 2 3 4 5 6 7 8 9 0 1 2 3 4 5 6 7 8 9 0 1 2 3 4 5 6 7 8 9 0 1
+---------------------------------------------------------------+
|                 magic = "MLNK" (0x4B4E4C4D LE)                |  0
+---------------+---------------+-------------------------------+
|  version = 1  |     type      |             flags             |  4
+---------------+---------------+-------------------------------+
|                                                               |  8
+                        sequence (u64)                         +
|                                                               |
+---------------------------------------------------------------+
|                      payload_size (u32)                       | 16
+---------------------------------------------------------------+
|                payload_crc (CRC-32 of the payload)            | 20
+---------------------------------------------------------------+
|              header_crc (CRC-32 of header bytes 0..23)        | 24
+---------------------------------------------------------------+
|                    payload (payload_size bytes)               | 28
```

| Field          | Meaning |
|----------------|---------|
| `magic`        | Frame boundary marker; lets a receiver re-synchronise after corruption. |
| `version`      | Protocol version. Receivers drop frames with an unknown version. |
| `type`         | `1 HELLO`, `2 HELLO_ACK`, `3 DATA`, `4 ACK`, `5 HEARTBEAT`, `6 GOODBYE`, `7 FRAGMENT`. |
| `flags`        | bit 0 `ACK_REQUIRED`: the receiver must acknowledge `sequence`. Other bits reserved (0). |
| `sequence`     | Robot-assigned and unique per session for `DATA`/`FRAGMENT`; 0 for control frames. Numbers are assigned when data is published, so after priority scheduling they arrive **out of order**: they identify frames, they do not order them. |
| `payload_size` | Bounded by the receiver's limit (default 16 MiB) *before* any allocation. |
| `payload_crc`  | CRC-32 (zlib / Python `zlib.crc32` polynomial) of the payload. |
| `header_crc`   | CRC-32 of header bytes 0–23. Checked **before** waiting for the payload, so a corrupted `payload_size` can never stall the stream while the decoder waits for megabytes that will not arrive. |

**Decoder behaviour.** If a header's magic, header CRC, version, type or size
is invalid, or the payload CRC doesn't match, the decoder discards **one
byte** and searches for the next magic word. It never throws or allocates
based on an unverified length. A corrupted frame costs that frame, not the
session.

## 2. Messages

| Type        | Direction       | Payload       | Purpose |
|-------------|-----------------|---------------|---------|
| `HELLO`     | robot → server  | `Hello`       | First frame of every connection: `robot_id`, `session_id`, client version, channel table. |
| `HELLO_ACK` | server → robot  | `HelloAck`    | Accept/reject (with reason); `session_resumed` if the server knew `session_id`. |
| `DATA`      | robot → server  | `SensorData`  | One sensor sample: `channel_id`, `capture_time_ns`, and one of `imu`, `gnss`, `point_cloud`, `image`, `odometry`, `raw`. |
| `ACK`       | server → robot  | `Ack`         | Batch of acknowledged sequence numbers (only for `ACK_REQUIRED` frames). |
| `HEARTBEAT` | both            | `Heartbeat`   | Robot sends `sent_time_ns`; server echoes it in `echo_time_ns` → RTT. |
| `GOODBYE`   | both            | `Goodbye`     | Graceful close with a reason. |
| `FRAGMENT`  | robot → server  | raw bytes     | One piece of a large `DATA` frame (§4.1). Only sent if `HelloAck.supports_fragments`. |

Robots send `channel_id`, not topic strings, in each `DATA` frame. The
server maps the ID to the topic, type and reliability class using the
channel table from `HELLO`. This saves 10–30 bytes on every 100 Hz IMU sample.

`HelloAck` also carries `supports_fragments` and `dedup_window`. The robot
keeps fewer reliable frames in flight than the server's de-duplication
window, so a retransmission can never fall outside the window and be
delivered twice.

## 3. Session lifecycle

```
Robot (LinkClient)                                   Mission Planner server
       │──── TCP connect (timeout, back-off on failure) ───►│
       │──── HELLO {robot_id, session_id, channels[]} ─────►│
       │◄─── HELLO_ACK {accepted, session_resumed,  ────────│
       │                supports_fragments, dedup_window}   │
       │     (retransmit every un-ACKed reliable frame)     │
       │                                                    │
       │  ┌─ streaming ──────────────────────────────────┐  │
       │──── DATA seq=n          (best-effort) ────────────►│
       │──── DATA seq=n+1        [ACK_REQUIRED] ───────────►│
       │──── FRAGMENT seq=n+2    (pieces of a large frame) ►│
       │◄─── ACK [n+1, …]        (batched) ─────────────────│
       │──── HEARTBEAT {sent_time} ────────────────────────►│
       │◄─── HEARTBEAT {echo_time}  → RTT ──────────────────│
       │  └──────────────────────────────────────────────┘  │
       │                                                    │
       │──── GOODBYE {"client shutdown"} ──────────────────►│
```

Rules:

1. The robot sends nothing but `HELLO` until it receives `HELLO_ACK`. A server
   receiving any other frame first closes the connection (protocol violation).
2. `session_id` is a random, non-zero 64-bit value that lasts for the robot
   process's lifetime and is reused across reconnects. It scopes de-duplication.
3. A server receiving `HELLO` for a `session_id` that already has a live
   connection closes the old one ("superseded"). This handles half-open TCP
   connections.
4. **Liveness.** The robot reconnects if it receives nothing for
   `liveness_timeout` (default 3.5 s, > 3 heartbeats). The server drops a
   robot after `client_timeout` (default 5 s) of silence.

## 4. Delivery semantics

| Class         | Wire                          | Robot behaviour | Server behaviour |
|---------------|-------------------------------|-----------------|------------------|
| `best_effort` | `flags = 0`                   | Bounded queue, drop-oldest; optional `max_age` expiry; never retransmitted. | Deliver. |
| `reliable`    | `flags = ACK_REQUIRED`        | Kept until ACKed. Retransmitted after `ack_timeout` and after every reconnect. At most `max_unacked` frames in flight (flow control). | ACK every copy. Deliver only the first copy, using a per-session window of 65 536 sequence numbers. |

Result: reliable data is delivered **at least once on the wire and exactly
once to the application**, provided that the robot process keeps running,
its bounded buffer isn't exceeded, and the server keeps the session (a server
restart, or session expiry after `session_ttl`, default 10 min, resets the
de-duplication window). A frame is ACKed even if its payload fails protobuf
parsing (the CRC passed, so it's a schema mismatch, not line noise). That
way a "poison" message can't block the reliable window forever.

### 4.1 Fragmentation and preemption

Large `DATA` frames (default > 16 KiB, e.g. a 240 KB LiDAR scan) are sent as
`FRAGMENT` frames, each carrying an 8-byte prefix `[u32 total_size,
u32 offset]` followed by the bytes. The header's `sequence` and `flags` are
those of the logical `DATA` frame.

- Fragments of one frame are sent **in order**. Fragments of different frames
  may interleave: before each fragment, the robot sends any queued frame of
  **strictly higher** priority first.
- The server reassembles per connection and treats the result exactly like a
  `DATA` frame (ACK, de-duplication, delivery). A fragment that doesn't start
  at offset 0, is out of order, exceeds `max_payload_size`, or exceeds 16
  concurrent reassemblies is a protocol violation.
- Partial reassemblies are discarded on disconnect. Reliable frames are then
  retransmitted (and re-fragmented) on the next connection.

Together with a cap on bytes queued in the kernel below the scheduler (Linux
`TCP_NOTSENT_LOWAT` + `SIOCOUTQNSD`), this bounds how long a high-priority
frame can wait behind low-priority data to about one fragment, instead of
one whole frame plus a deep kernel FIFO.

## 5. Versioning and evolution

* Additive schema changes (new optional fields, new `oneof` payloads) are
  backward-compatible by protobuf's rules and need no version bump.
* Breaking changes require a new package (`mission_link.v2`) **and** a new
  header `version`. A server can serve both versions side by side by
  dispatching on the header byte.

## 6. Writing a server in another language

The framing is simple enough to reimplement in a few dozen lines. A minimal
Python reader:

```python
import socket, struct, zlib
from mission_link.v1 import mission_link_pb2 as ml   # protoc --python_out

HDR = struct.Struct('<IBBHQIII')  # magic, ver, type, flags, seq, size, payload_crc, header_crc

def read_frame(sock_file):
    hdr = sock_file.read(28)
    magic, ver, typ, flags, seq, size, payload_crc, header_crc = HDR.unpack(hdr)
    assert magic == 0x4B4E4C4D and ver == 1 and zlib.crc32(hdr[:24]) == header_crc
    payload = sock_file.read(size)
    assert zlib.crc32(payload) == payload_crc
    return typ, flags, seq, payload
```
