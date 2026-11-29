#!/usr/bin/env python3
# Copyright 2026 Danial Zaidi
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
Constrained-uplink emulator: a TCP proxy with a bandwidth cap and delay.

Sits between the bridge and the server to reproduce a slow robot uplink
(LTE, mesh radio, Wi-Fi at range) without root privileges (no `tc`):

    bridge --> :9751 [link_emulator, e.g. 2 Mbit/s, 40 ms] --> :9750 server

    python3 tools/link_emulator.py --listen 9751 --target 9750 --mbps 2 --delay-ms 40
    ros2 launch mission_link_bridge bridge.launch.py server_port:=9751

The robot->server direction is rate-limited by reading from the robot only as
fast as the emulated link drains, so TCP back-pressure reaches the robot's
socket exactly as on a real bottleneck. Small socket buffers model a
bottleneck queue instead of hiding congestion in large kernel buffers.
"""

import argparse
import asyncio
import socket
import time

CHUNK = 4096


async def pump(reader, writer, rate_bps, delay_s, label):
    """Copy reader->writer at <= rate_bps bytes/s, delaying each chunk."""
    tokens = 0.0
    last = time.monotonic()
    # Bytes "on the wire" = bandwidth x delay (the pipe itself, no extra
    # buffering), so queueing happens only at the sender, as on a real link.
    in_flight = max(2, int(rate_bps * delay_s / CHUNK) + 1) if rate_bps > 0 else 64
    queue = asyncio.Queue(maxsize=in_flight)

    async def deliver():
        while True:
            due, data = await queue.get()
            if data is None:
                break
            wait = due - time.monotonic()
            if wait > 0:
                await asyncio.sleep(wait)
            writer.write(data)
            await writer.drain()

    sender = asyncio.ensure_future(deliver())
    try:
        while True:
            if rate_bps > 0:
                now = time.monotonic()
                tokens = min(tokens + (now - last) * rate_bps, CHUNK * 4)
                last = now
                if tokens < CHUNK:
                    await asyncio.sleep((CHUNK - tokens) / rate_bps)
                    continue
            data = await reader.read(CHUNK)
            if not data:
                break
            tokens -= len(data)
            await queue.put((time.monotonic() + delay_s, data))
    except (ConnectionError, asyncio.CancelledError):
        pass
    finally:
        await queue.put((0, None))
        await asyncio.gather(sender, return_exceptions=True)
        writer.close()


def shrink_buffers(writer, size):
    sock = writer.get_extra_info('socket')
    if sock is not None:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, size)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, size)


async def handle(client_reader, client_writer, args):
    try:
        server_reader, server_writer = await asyncio.open_connection(
            args.target_host, args.target, limit=CHUNK)
    except OSError as e:
        print(f'[link_emulator] upstream connect failed: {e}', flush=True)
        client_writer.close()
        return
    shrink_buffers(client_writer, args.buffer_bytes)
    shrink_buffers(server_writer, args.buffer_bytes)
    peer = client_writer.get_extra_info('peername')
    print(f'[link_emulator] {peer} <-> {args.target_host}:{args.target} '
          f'({args.mbps} Mbit/s up, {args.delay_ms} ms one-way)', flush=True)
    rate = args.mbps * 1e6 / 8
    delay = args.delay_ms / 1000.0
    await asyncio.gather(
        pump(client_reader, server_writer, rate, delay, 'up'),
        pump(server_reader, client_writer, 0, delay, 'down'))


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('--listen', type=int, default=9751)
    parser.add_argument('--target', type=int, default=9750)
    parser.add_argument('--target-host', default='127.0.0.1')
    parser.add_argument('--mbps', type=float, default=2.0,
                        help='robot->server bandwidth (0 = unlimited)')
    parser.add_argument('--delay-ms', type=float, default=40.0)
    parser.add_argument('--buffer-bytes', type=int, default=16 * 1024,
                        help='proxy socket buffers (bottleneck queue size)')
    args = parser.parse_args()

    async def serve():
        # limit=CHUNK: asyncio's StreamReader would otherwise read ahead up
        # to ~128 KiB, a hidden queue that the bandwidth cap never sees.
        server = await asyncio.start_server(
            lambda r, w: handle(r, w, args), '127.0.0.1', args.listen, limit=CHUNK)
        print(f'[link_emulator] listening on 127.0.0.1:{args.listen}', flush=True)
        async with server:
            await server.serve_forever()

    try:
        asyncio.run(serve())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
