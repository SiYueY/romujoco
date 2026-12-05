"""Exercise real bounded HTTP/WS consumers against the formal SDK API."""
import argparse
import asyncio
import json
import pathlib
import socket
import struct
import tempfile
import time

import websockets
from websockets.exceptions import InvalidStatus

from web_test_driver import WebTestHost


async def exercise(args):
    if args.output.exists():
        args.output = pathlib.Path(tempfile.mkdtemp(prefix=args.output.name + "-", dir=args.output.parent))
    else:
        args.output.mkdir(parents=True)
    with WebTestHost(args.host, args.model, args.assets, args.output) as host:
        evidence = {}
        connections = []
        async def connect(identity=None):
            identity = host.page() if identity is None else identity
            channel = await websockets.connect(f"ws://127.0.0.1:{host.port}/state?{host.query(identity)}&sid=network-{identity['epoch']}",
                                               origin=host.origin, max_size=2*1024*1024, max_queue=4)
            connections.append(channel)
            return channel, identity
        async def binary(channel):
            while True:
                item = await asyncio.wait_for(channel.recv(), 3)
                if isinstance(item, bytes):
                    assert item[:4] == b"MJWS"
                    return item
        records = []
        idle = []
        tasks = []
        async def healthy(channel, record):
            try:
                async for message in channel:
                    if isinstance(message, bytes):
                        record["frames"] += 1
                        record["time"] = struct.unpack_from("<d", message, 24)[0]
                        await channel.send("state_ack")
                    else:
                        record["roster"] = message
            except websockets.ConnectionClosed:
                record["closed"] = True
        try:
            # Two independent healthy consumers and two stalled ACKs.
            for _ in range(2):
                channel, identity = await connect()
                record = {"frames": 0, "time": 0, "roster": "", "closed": False}
                records.append(record)
                tasks.append(asyncio.create_task(healthy(channel, record)))
            slow, slow_identity = await connect()
            stalled = await binary(slow)
            invalid, _ = await connect()
            await binary(invalid)
            try:
                await connect()
                raise AssertionError("Fifth viewer accepted")
            except InvalidStatus as error:
                assert error.response.status_code == 503
            # Input protocol failure isolates just one connection.
            await invalid.send(b"invalid binary input")
            try:
                await binary(invalid)
                raise AssertionError("Invalid binary input accepted")
            except websockets.ConnectionClosed:
                pass
            # An in-flight immutable frame remains unchanged while latest moves.
            start = time.monotonic()
            count = 0
            while time.monotonic() - start < 5.5:
                assert host.command("step")["ok"]
                count += 1
                await asyncio.sleep(.008)
            assert struct.unpack_from("<d", stalled, 24)[0] == 0
            try:
                await asyncio.wait_for(binary(slow), 2)
                raise AssertionError("No-ACK consumer survived the deadline or received history")
            except websockets.ConnectionClosed:
                pass
            await asyncio.sleep(.15)
            assert all(record["frames"] > 100 and not record["closed"] for record in records), records
            assert all("viewers=2;" in record["roster"] for record in records), records
            assert host.get("/status?" + host.query(slow_identity))[0] == 409
            # A reconnect has a new page epoch, stable model generation, and
            # must not reload/disconnect either healthy viewer.
            reconnected, identity = await connect()
            assert identity["generation"] == slow_identity["generation"] and identity["epoch"] != slow_identity["epoch"]
            await binary(reconnected)
            await reconnected.send("state_ack")
            await reconnected.close()
            assert all(not record["closed"] for record in records)
            oversized, _ = await connect()
            await binary(oversized)
            await oversized.send("x" * 1025)
            try:
                await binary(oversized)
                raise AssertionError("Oversize WS message accepted")
            except websockets.ConnectionClosed:
                pass
            header = socket.create_connection(("127.0.0.1", host.port), timeout=3)
            try:
                header.sendall(f"GET / HTTP/1.1\r\nHost: 127.0.0.1:{host.port}\r\nX-Oversize: ".encode() + b"x" * 8192 + b"\r\n\r\n")
                try:
                    rejected = header.recv(1024)
                except ConnectionResetError:
                    rejected = b""
                assert not rejected or b"431" in rejected or b"400" in rejected, rejected[:100]
            finally:
                header.close()
            assert all(not record["closed"] for record in records)
            evidence.update(publications=count, healthy=records, no_ack_deadline_seconds=time.monotonic()-start)
            # Close all upgraded connections before independently filling the
            # total TCP cap with silent HTTP sockets. No app route can bypass it.
            for connection in connections:
                await connection.close()
            await asyncio.gather(*tasks)
            await asyncio.sleep(.1)
            for _ in range(40):
                channel = socket.create_connection(("127.0.0.1", host.port), timeout=3)
                channel.settimeout(.1)
                idle.append(channel)
            await asyncio.sleep(.15)
            accepted = 0
            for channel in idle:
                try:
                    item = channel.recv(1)
                    assert not item
                except socket.timeout:
                    accepted += 1
                except ConnectionResetError:
                    pass
            assert accepted == 32, accepted
            evidence["silent_tcp_cap"] = accepted
            before = time.monotonic()
            assert host.command("stop")["state"] == 3
            assert host.process.wait(timeout=3) == 0
            evidence["stop_with_32_idle_seconds"] = time.monotonic() - before
            assert evidence["stop_with_32_idle_seconds"] < 2
            for channel in idle:
                channel.close()
            (args.output / "result.json").write_text(json.dumps(evidence, indent=2) + "\n")
            print("Formal Web ACK/slow/invalid/fanout/reconnect/roster/TCP bounds/stop PASS", evidence)
        finally:
            for channel in idle:
                channel.close()
            for connection in connections:
                await connection.close()
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for name in ("host", "model", "assets", "output"):
        parser.add_argument("--" + name, type=pathlib.Path, required=True)
    asyncio.run(exercise(parser.parse_args()))
