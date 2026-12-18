"""S05: actual POST intent, writer boundary/Stepper and connection cancellation."""
import argparse
import asyncio
import http.client
import json
import pathlib
import tempfile

import websockets
from websockets.exceptions import InvalidStatus

from web_test_driver import WebTestHost


async def exercise(args):
    if args.output.exists():
        args.output = pathlib.Path(tempfile.mkdtemp(prefix=args.output.name + "-", dir=args.output.parent))
    else:
        args.output.mkdir(parents=True)
    with WebTestHost(args.host, args.model, args.assets, args.output) as host:
        connections, tasks = [], []
        boundaries = []
        def headers(identity):
            return {"Origin": host.origin, **{"X-RoMuJoCo-" + key.title(): str(identity[key]) for key in ("generation", "epoch", "ticket", "sid")}}
        async def request(path, method="POST", supplied=None, body=b""):
            def blocking():
                client = http.client.HTTPConnection("127.0.0.1", host.port, timeout=5)
                try:
                    client.request(method, path, body=body, headers=supplied or {})
                    response = client.getresponse()
                    return response.status, response.read()
                finally:
                    client.close()
            return await asyncio.to_thread(blocking)
        async def post(identity, command, expected=202):
            result = await request("/control/" + command, supplied=headers(identity))
            assert result[0] == expected, (command, result)
        def boundary():
            result = host.command("boundary")
            boundaries.append(result)
            assert result["ok"] and result["pre_steps"] == result["advances"]
            return result
        async def connect():
            identity = host.page()
            identity["sid"] = "control-" + identity["epoch"]
            channel = await websockets.connect(f"ws://127.0.0.1:{host.port}/state?{host.query(identity)}", origin=host.origin)
            connections.append(channel)
            roster = []
            async def pump():
                try:
                    async for message in channel:
                        if isinstance(message, bytes):
                            assert message[:4] == b"MJWS"
                            await channel.send("state_ack")
                        else:
                            roster.append(message)
                except websockets.ConnectionClosed:
                    pass
            tasks.append(asyncio.create_task(pump()))
            for _ in range(100):
                code, body = host.get("/status?" + host.query(identity))
                if code == 200 and json.loads(body)["ready"]:
                    await channel.send("request_control")
                    await channel.send("release_control")
                    await asyncio.sleep(.02)
                    assert roster and all("role=spectator;" in item for item in roster), roster
                    return channel, identity
                await asyncio.sleep(.01)
            raise AssertionError("No initial valid payload/ACK readiness")
        async def close(channel):
            await channel.close()
            await asyncio.sleep(.05)
        try:
            unready = host.page()
            unready["sid"] = "unconnected"
            assert not json.loads(host.get("/status?" + host.query(unready))[1])["ready"]
            await post(unready, "step", 409)
            alpha_socket, alpha = await connect()
            beta_socket, beta = await connect()
            # Refused requests cannot mutate the mailbox or global diagnostics.
            for bad_headers in ({}, {**headers(alpha), "Origin": "http://evil.example"},
                                {**headers(alpha), "Host": "evil.example"},
                                {key: value for key, value in headers(alpha).items() if key != "Origin"}):
                assert (await request("/control/run", supplied=bad_headers))[0] == 403
            for key in ("Generation", "Epoch", "Ticket", "Sid"):
                bad = headers(alpha); bad["X-RoMuJoCo-" + key] = "stale"
                assert (await request("/control/step", supplied=bad))[0] == 409
            await post(alpha, "unknown", 400)
            assert (await request("/control/step", supplied=headers(alpha), body=b"x"))[0] == 400
            assert (await request("/control/run", supplied={**headers(alpha), "Transfer-Encoding": "chunked"}))[0] == 400
            for path in ("/ui", "/drop", "/../CMakeLists.txt", "/%2e%2e/CMakeLists.txt"):
                assert (await request(path, method="GET"))[0] == 404
            assert not host.command("status")["has_error"]
            for origin in (None, "http://evil.example"):
                try:
                    rejected = await websockets.connect(f"ws://127.0.0.1:{host.port}/state?{host.query(unready)}", origin=origin)
                    await rejected.close()
                    raise AssertionError("Untrusted WS origin accepted")
                except InvalidStatus as error:
                    assert error.response.status_code == 403
            # Latest-wins levels are claimed atomically with at most one event.
            await post(alpha, "run"); await post(beta, "pause")
            value = boundary()
            assert value["claimed_run"] == 2 and value["claimed_event"] == 0 and value["time"] == 0 and value["paused"]
            await post(alpha, "pause"); await post(beta, "run")
            value = boundary()
            assert value["claimed_run"] == 1 and value["advances"] == 1 and not value["paused"] and value["time"] == .002
            await post(alpha, "reset")
            value = boundary()
            assert value["claimed_event"] == 2 and value["time"] == 0 and not value["paused"] and value["advances"] == 1
            await post(alpha, "step"); await post(alpha, "step"); await post(alpha, "reset"); await post(alpha, "step")
            sequence = [boundary() for _ in range(4)]
            assert [item["claimed_event"] for item in sequence] == [1, 1, 2, 1]
            assert [item["time"] for item in sequence] == [.002, .004, 0, .002]
            assert all(item["paused"] for item in sequence)
            # FIFO capacity is independent of the latest run slot. One boundary
            # consumes just one event, and a discrete step suppresses normal step.
            before = sequence[-1]
            for _ in range(32):
                await post(alpha, "step")
            await post(alpha, "step", 429)
            await post(beta, "pause"); await post(alpha, "run")
            queued = [boundary() for _ in range(32)]
            assert queued[0]["claimed_run"] == 1 and all(item["claimed_event"] == 1 and item["paused"] for item in queued)
            assert queued[-1]["advances"] - before["advances"] == 32
            assert abs(queued[-1]["time"] - before["time"] - 32 * .002) < 1e-12
            value = boundary()
            assert value["claimed_event"] == 0 and value["advances"] == queued[-1]["advances"]
            # Disconnect clears only the source epoch's unclaimed FIFO entries;
            # clearing the latest slot must not restore an older run intent.
            await post(alpha, "run"); await post(beta, "pause")
            await post(alpha, "reset"); await post(beta, "step"); await post(alpha, "step"); await post(beta, "reset")
            await close(beta_socket)
            cancelled = [boundary() for _ in range(3)]
            assert [item["claimed_event"] for item in cancelled] == [2, 1, 0]
            assert all(item["claimed_run"] == 0 for item in cancelled)
            await post(beta, "run", 409)
            # Claim is the linearization point within this same boundary. A
            # concurrent network close cancels the queued reset, not the step
            # already claimed by the application writer.
            await post(alpha, "step"); await post(alpha, "reset")
            claimed = host.command("claim_boundary")
            assert claimed["claimed_event"] == 1
            await close(alpha_socket)
            finished = host.command("finish_boundary")
            assert finished["advances"] == claimed["advances"] + 1
            assert boundary()["claimed_event"] == 0
            gamma_socket, gamma = await connect()
            await post(gamma, "step"); await post(gamma, "run")
            assert host.command("restart")["ok"]
            value = boundary()
            assert value["claimed_event"] == 0 and value["claimed_run"] == 0
            await post(gamma, "step", 409)
            delta_socket, delta = await connect()
            await post(delta, "pause"); await post(delta, "reset")
            value = boundary()
            assert value["claimed_run"] == 2 and value["claimed_event"] == 2 and value["time"] == 0 and value["paused"]
            assert not value["has_error"]
            await post(delta, "step"); await post(delta, "run")
            stopped = host.command("stop_check")
            assert stopped["ok"] and stopped["state"] == 3 and stopped["paused"] and host.process.wait(timeout=5) == 0
            (args.output / "result.json").write_text(json.dumps({"fixture": "S05", "boundaries": boundaries, "claimed": claimed, "finished": finished,
                                                               "security_and_cancellation": "PASS"}, indent=2) + "\n")
            print("Formal S05 actual boundary ordering/latest/FIFO/capacity/claim/cancel/security PASS", len(boundaries), "boundaries")
        finally:
            for channel in connections:
                await channel.close()
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for name in ("host", "model", "assets", "output"):
        parser.add_argument("--" + name, type=pathlib.Path, required=True)
    asyncio.run(exercise(parser.parse_args()))
