"""Real G1 shared-model transfers, bounded memory and progressing HTTP deadline."""
import argparse
import asyncio
import json
import pathlib
import socket
import tempfile
import time

import websockets

from web_test_driver import WebTestHost


def rss(pid):
    for line in pathlib.Path(f"/proc/{pid}/status").read_text().splitlines():
        if line.startswith("VmRSS:"):
            return int(line.split()[1]) * 1024
    raise AssertionError("Host RSS unavailable")


async def exercise(args):
    if args.output.exists():
        args.output = pathlib.Path(tempfile.mkdtemp(prefix=args.output.name + "-", dir=args.output.parent))
    else:
        args.output.mkdir(parents=True)
    with WebTestHost(args.host, args.model, args.assets, args.output) as host:
        identity = host.page()
        code, body = host.get("/model?total_bytes&" + host.query(identity))
        model_bytes = json.loads(body)["total_bytes"]
        assert code == 200 and model_bytes > 64 * 1024 * 1024
        holds = []
        frames = 0
        async def healthy():
            nonlocal frames
            async with websockets.connect(f"ws://127.0.0.1:{host.port}/state?{host.query(identity)}&sid=resources", origin=host.origin) as channel:
                async for message in channel:
                    if isinstance(message, bytes):
                        frames += 1
                        await channel.send("state_ack")
        task = asyncio.create_task(healthy())
        await asyncio.sleep(.1)
        baseline = rss(host.process.pid)
        started = time.monotonic()
        try:
            for index in range(24):
                channel = socket.socket()
                channel.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024 * 1024 if index == 0 else 4096)
                channel.settimeout(3)
                channel.connect(("127.0.0.1", host.port))
                channel.sendall(f"GET /model?{host.query(identity)} HTTP/1.1\r\nHost: 127.0.0.1:{host.port}\r\n\r\n".encode())
                assert b"200 OK" in channel.recv(256)
                holds.append(channel)
            code, _ = host.get("/model?" + host.query(identity))
            assert code == 503, "25th pending model transfer accepted"
            peak = rss(host.process.pid)
            assert peak - baseline < 16 * 1024 * 1024, ("Per-request MJB copies or unbounded pending bytes", baseline, peak)
            # Read one response steadily at about 1 MiB/s. It makes progress
            # frequently enough to avoid the upstream 10s idle timeout, yet
            # cannot finish 80MB before the SDK's absolute 30s deadline.
            progressing = holds[0]
            progressing.setblocking(False)
            received = 0
            eof_at = None
            next_read = time.monotonic()
            publications = 0
            while time.monotonic() - started < 36:
                assert host.command("publish")["ok"]
                publications += 1
                if time.monotonic() >= next_read:
                    try:
                        data = progressing.recv(1024 * 1024)
                        if not data:
                            eof_at = time.monotonic() - started
                            break
                        received += len(data)
                    except BlockingIOError:
                        pass
                    except ConnectionResetError:
                        eof_at = time.monotonic() - started
                        break
                    # At 31s drain already accepted TCP bytes quickly. A FIN
                    # can sit behind those bytes after the server's 30s close;
                    # that kernel backlog is not an active SDK transfer.
                    next_read = time.monotonic() if time.monotonic() - started >= 31 else next_read + 1
                await asyncio.sleep(.03)
            assert eof_at is not None and 29 <= eof_at <= 35 and received < model_bytes, (eof_at, received)
            if task.done():
                task.result()  # Surface the actual transport/dependency failure.
            assert frames > 300 and not task.done(), ("Healthy viewer stalled", frames)
            # All aborted/expired transfers have released their slots.
            after = host.page()
            assert host.get("/model?total_bytes&" + host.query(after))[0] == 200
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
            assert host.command("stop")["state"] == 3 and host.process.wait(timeout=5) == 0
            evidence = {"model_bytes": model_bytes, "pending_transfers": 24, "overflow_status": code,
                        "rss_before": baseline, "rss_with_24_shared_transfers": peak,
                        "progressing_close_seconds": eof_at, "progressing_bytes_read": received,
                        "publications": publications, "healthy_frames": frames}
            (args.output / "result.json").write_text(json.dumps(evidence, indent=2) + "\n")
            print("Formal Web shared G1 blob/HTTP capacity/RSS/progress deadline/healthy isolation PASS", evidence)
        finally:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
            for channel in holds:
                channel.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for name in ("host", "model", "assets", "output"):
        parser.add_argument("--" + name, type=pathlib.Path, required=True)
    asyncio.run(exercise(parser.parse_args()))
