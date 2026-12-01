# Error handling, validation and connection management

Full list behind the summary in the [README](../README.md#6-error-handling-and-connection-management).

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
