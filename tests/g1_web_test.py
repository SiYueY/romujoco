"""Actual G1 SDK example, Chrome controls, 30/60Hz and observed capture-to-ACK."""
import argparse
import asyncio
import base64
import http.client
import json
import pathlib
import signal
import socket
import statistics
import struct
import subprocess
import tempfile
import time
import urllib.parse

import websockets

from web_browser_driver import Chrome


def fields(line):
    return {key: float(value) for key, value in (item.split("=", 1) for item in line.split() if "=" in item)}


async def exercise(args):
    asyncio.get_running_loop().add_signal_handler(signal.SIGTERM, asyncio.current_task().cancel)
    if args.output.exists():
        args.output = pathlib.Path(tempfile.mkdtemp(prefix=args.output.name + "-", dir=args.output.parent))
    else:
        args.output.mkdir(parents=True)
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        port = listener.getsockname()[1]
    origin = f"http://127.0.0.1:{port}"
    output = args.output / "example.log"
    log = output.open("w")
    command = [str(args.example.resolve()), str(args.model.resolve()), "--port", str(port), "--rate", str(args.rate), "--seconds", "180", "--trace"]
    if args.assets:
        command += ["--assets", str(args.assets.resolve())]
    process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, cwd=args.output)
    def entries(prefix):
        return [fields(line) for line in output.read_text().splitlines() if line.startswith(prefix)]
    def get(path, method="GET", headers=None):
        client = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
        try:
            client.request(method, path, body=b"" if method == "POST" else None, headers=headers or {})
            response = client.getresponse()
            return response.status, response.read()
        finally:
            client.close()
    try:
        deadline = time.monotonic() + 40
        while "G1 web ready " not in output.read_text():
            assert process.poll() is None and time.monotonic() < deadline, output.read_text()
            await asyncio.sleep(.05)
        assert get("/", headers={"Host": "evil.example"})[0] == 403
        assert get("/control/run", method="POST", headers={"Origin": "http://evil.example"})[0] == 403
        assert get("/drop")[0] == 404
        mappings = pathlib.Path(f"/proc/{process.pid}/maps").read_text()
        forbidden_libraries = ["libssl", "libcrypto", "libuv", "libpython", "libz.so", "libuSockets"]
        if not args.graphics_enabled:
            forbidden_libraries += ["libGL", "libEGL", "libglfw"]
        for forbidden in forbidden_libraries:
            assert forbidden not in mappings, ("Web-only runtime dependency leaked", forbidden)
        (args.output / "process-maps.txt").write_text(mappings)
        async with Chrome(args.output / "browser") as browser:
            await browser.call("Performance.enable")
            before = time.monotonic()
            metrics = await browser.call("Performance.getMetrics")
            after = time.monotonic()
            browser_now = next(item["value"] for item in metrics["metrics"] if item["name"] == "Timestamp")
            clock_offset = (before + after) / 2 - browser_now
            clock_uncertainty = (after - before) / 2
            await browser.call("Page.navigate", {"url": origin})
            deadline = time.monotonic() + 150
            while time.monotonic() < deadline:
                ready = await browser.evaluate("!!document.querySelector('#romujoco-step') && !document.querySelector('#romujoco-step').disabled")
                if ready:
                    break
                assert process.poll() is None and not browser.exceptions
                await asyncio.sleep(.05)
            else:
                raise AssertionError("G1 example browser not ready")
            assert entries("G1 web capture ")[-1]["time"] == 0
            for _ in range(60):
                await browser.evaluate("document.readyState")
                if any("Roster says spectator; settling" in line for line in browser.console):
                    break
                await asyncio.sleep(.05)
            else:
                raise AssertionError("Official native client remained in remote-UI claiming/retry state")
            ui_requests = sum(urllib.parse.urlparse(url).path == "/ui" for url in browser.requests)
            async def click(identifier, event=None, run=None):
                controls_before = len(entries("G1 web control "))
                point = await browser.evaluate("(()=>{let b=document.getElementById(" + json.dumps(identifier) + ");let r=b.getBoundingClientRect();return {x:r.x+r.width/2,y:r.y+r.height/2,disabled:b.disabled};})()")
                assert not point["disabled"]
                for kind in ("mouseMoved", "mousePressed", "mouseReleased"):
                    await browser.call("Input.dispatchMouseEvent", {"type": kind, "x": point["x"], "y": point["y"], "button": "left", "clickCount": 1})
                for _ in range(100):
                    controls = entries("G1 web control ")
                    if len(controls) > controls_before:
                        value = controls[-1]
                        assert event is None or value["event"] == event
                        assert run is None or value["run"] == run
                        return value
                    await browser.evaluate("document.readyState")
                    await asyncio.sleep(.02)
                raise AssertionError("Example did not consume actual button control")
            one = await click("romujoco-step", event=1)
            two = await click("romujoco-step", event=1)
            assert one["time"] == .002 and two["time"] == .004 and two["steps"] == 2
            reset = await click("romujoco-reset", event=2)
            assert reset["time"] == 0 and reset["paused"] == 1
            await click("romujoco-run", run=1)
            start = time.monotonic()
            while time.monotonic() - start < 6:
                assert process.poll() is None
                await browser.evaluate("document.readyState")
                await asyncio.sleep(.05)
            end = time.monotonic()
            assert sum(urllib.parse.urlparse(url).path == "/ui" for url in browser.requests) == ui_requests, "Spectator kept reconnecting unavailable native UI"
            captures = [item for item in entries("G1 web capture ") if start + .5 <= item["begin_wall"] <= end - .1]
            observed_rate = (len(captures) - 1) / (captures[-1]["begin_wall"] - captures[0]["begin_wall"])
            assert abs(observed_rate / args.rate - 1) < .1, observed_rate
            by_time = {item["time"]: item for item in captures}
            latencies = []
            for frame in browser.frames:
                data = base64.b64decode(frame["payload"])
                physics_time = struct.unpack_from("<d", data, 24)[0]
                if physics_time not in by_time:
                    continue
                ack = next((stamp for stamp in browser.acks if stamp >= frame["timestamp"]), None)
                if ack is not None:
                    delay = ack + clock_offset - by_time[physics_time]["begin_wall"]
                    assert delay >= -clock_uncertainty - .002 and delay < 5, delay
                    latencies.append(max(0, delay) * 1000)
            assert len(latencies) >= 30, ("Insufficient official client ACKs", len(latencies))
            screenshot = await browser.call("Page.captureScreenshot", {"format": "png"})
            (args.output / "g1-example.png").write_bytes(base64.b64decode(screenshot["data"]))
            assert not browser.exceptions, browser.exceptions
            paused = await click("romujoco-pause", run=2)
            await asyncio.sleep(.15)
            assert entries("G1 web capture ")[-1]["time"] == paused["time"]
            await click("romujoco-run", run=1)
            last_time = entries("G1 web capture ")[-1]["time"]
        # Real browser closure leaves controller/physics running. Observe a fresh
        # protocol consumer afterwards, without restarting the example/owner.
        await asyncio.sleep(.25)
        assert process.poll() is None
        _, html = get("/")
        import re
        match = re.search(rb'window.romujocoSession = \{generation:"([^"]+)",epoch:(\d+),ticket:"([^"]+)"\}', html)
        assert match
        identity = {"generation": match[1].decode(), "epoch": match[2].decode(), "ticket": match[3].decode(), "sid": "after-browser"}
        async with websockets.connect(f"ws://127.0.0.1:{port}/state?{urllib.parse.urlencode(identity)}", origin=origin) as connection:
            async for message in connection:
                if isinstance(message, bytes):
                    assert struct.unpack_from("<d", message, 24)[0] > last_time
                    await connection.send("state_ack")
                    break
        process.terminate()  # Application SIGTERM handler calls stop/join.
        assert process.wait(timeout=10) == 0, output.read_text()
        summary = entries("G1 web summary ")[-1]
        assert summary["steps"] > 1000 and summary["resets"] == 1 and summary["rate"] == args.rate
        evidence = {"rate": args.rate, "observed_publication_hz": observed_rate, "official_ack_samples": len(latencies),
                    "capture_to_ack_ms": {"median": statistics.median(latencies), "p95": sorted(latencies)[int(.95*(len(latencies)-1))], "max": max(latencies)},
                    "clock_calibration_uncertainty_ms": 1000*clock_uncertainty, "summary": summary, "browser_close_kept_physics": True, "graphics_components_enabled": args.graphics_enabled}
        (args.output / "result.json").write_text(json.dumps(evidence, indent=2) + "\n")
        print("Actual shared-controller G1 Web example/Chrome controls/cadence/latency/close PASS", evidence)
    finally:
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=10)
        log.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for name in ("example", "model", "output"):
        parser.add_argument("--" + name, type=pathlib.Path, required=True)
    parser.add_argument("--assets", type=pathlib.Path)
    parser.add_argument("--graphics-enabled", action="store_true")
    parser.add_argument("--rate", type=int, choices=(30, 60), default=30)
    asyncio.run(exercise(parser.parse_args()))
