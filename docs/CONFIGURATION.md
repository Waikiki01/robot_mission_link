# Configuration reference

All parameters are declared with descriptions (`ros2 param describe /mission_link_bridge <name>`).
See [`urbanloco_hk.yaml`](../mission_link_bridge/config/urbanloco_hk.yaml) for a commented example.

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
| `link.max_unsent_bytes` | 16384 | Max bytes queued in the kernel below the scheduler (also sets `TCP_NOTSENT_LOWAT`). Bounds head-of-line blocking ([PERFORMANCE.md](PERFORMANCE.md#2-constrained-uplinks-measured)). |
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
| `<ch>.qos` / `<ch>.qos_depth` | `auto` / 10 | Subscription QoS: `auto` matches the publishers' reliability ([PERFORMANCE.md](PERFORMANCE.md#1-subscription-qos-why-qos-auto-is-the-default)); `sensor_data`, `reliable`, `system_default`. |
| `<ch>.encoding` | `native` | `native` (typed conversion) or `raw` (CDR passthrough). |
| `<lidar>.voxel_size`, `max_points`, `min_range`, `max_range` | 0.2, 60000, 0.5, 120 | PointCloud2 reduction. |
| `<camera>.image_format`, `jpeg_quality`, `png_compression`, `max_width` | jpeg, 75, 3, 0 | Image encoding. |

Server: `mission_planner_server --bind ADDR --port N --print-rate HZ --stats-interval SEC --client-timeout-ms N --max-clients N --no-color --verbose`.
