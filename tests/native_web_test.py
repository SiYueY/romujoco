"""Real Native UI edits + official browser using one authoritative owner."""
import argparse
import asyncio
import base64
import http.client
import json
import os
import pathlib
import struct
import tempfile
import time

import websockets

from web_browser_driver import Chrome, CdpError
from web_test_driver import WebTestHost


async def exercise(args):
    if args.output.exists():
        args.output = pathlib.Path(tempfile.mkdtemp(prefix=args.output.name + "-", dir=args.output.parent))
    else:
        args.output.mkdir(parents=True)
    environment = os.environ.copy()
    if args.retain_mesa_driver:
        environment["LD_PRELOAD"] = "/usr/lib/x86_64-linux-gnu/dri/swrast_dri.so"
    with WebTestHost(args.host, args.model, args.assets, args.output, environment=environment) as host:
        assert host.initial["native_active"] and not host.initial["timer_restored"]
        async with Chrome(args.output / "browser") as browser:
            await browser.call("Page.navigate", {"url": host.origin})
            async def ready(previous=None, generation_changed=True):
                deadline = time.monotonic() + 60
                while time.monotonic() < deadline:
                    try:
                        identity = await browser.evaluate("window.romujocoSession")
                    except CdpError as error:
                        if error.error.get("code") != -32000 or "navigated" not in error.error.get("message", ""):
                            raise
                        await asyncio.sleep(.05)
                        continue
                    changed = previous is None or (identity and (identity["generation"] != previous["generation"] if generation_changed else identity["epoch"] != previous["epoch"]))
                    if identity and changed:
                        code, body = host.get("/status?" + host.query(identity))
                        if code == 200 and json.loads(body)["ready"]:
                            identity["sid"] = await browser.evaluate("Module.session_id")
                            return identity
                    assert not browser.exceptions
                    await asyncio.sleep(.05)
                raise AssertionError("Native+Web browser did not reach ready")
            async def post(identity, command):
                def blocking():
                    client = http.client.HTTPConnection("127.0.0.1", host.port, timeout=5)
                    try:
                        headers = {"Origin": host.origin, **{"X-RoMuJoCo-" + key.title(): str(identity[key]) for key in ("generation", "epoch", "ticket", "sid")}}
                        client.request("POST", "/control/" + command, body=b"", headers=headers)
                        response = client.getresponse()
                        return response.status, response.read()
                    finally:
                        client.close()
                code, body = await asyncio.to_thread(blocking)
                assert code == 202, (code, body)
            identity = await ready()
            first = host.command("step")
            second = host.command("step")
            assert first["time"] == .002 and second["time"] == .004 and second["force"] == 7 and second["force_cleared"]
            # Actual Backspace events traverse the official Native UI, Sync,
            # explicit forward/timing resync, and the unchanged Web model.
            reset = host.command("native_reset")
            assert reset["reset_changed"] and not reset["model_changed"] and reset["time"] == 0
            same_time_reset = host.command("native_reset")
            assert same_time_reset["reset_changed"] and same_time_reset["time"] == 0 and not same_time_reset["model_changed"]
            current = await browser.evaluate("window.romujocoSession")
            assert current["generation"] == identity["generation"]
            previous_identity = identity
            await browser.call("Page.reload")
            identity = await ready(previous_identity, generation_changed=False)
            assert identity["generation"] == previous_identity["generation"] and host.command("status")["native_active"]
            await post(identity, "step")
            stepped = host.command("boundary")
            assert stepped["time"] == .002 and stepped["paused"] and stepped["force"] == 7
            await post(identity, "reset")
            reset_from_web = host.command("boundary")
            assert reset_from_web["time"] == 0 and reset_from_web["paused"]
            # Queue old commands, then edit Native timestep via actual keyboard
            # and pointer events. Native model_changed must invalidate first.
            await post(identity, "step")
            await post(identity, "run")
            edited = host.command("native_timestep")
            assert edited["model_changed"] and edited["reset_changed"] and edited["timestep"] == .004 and edited["restarts"] == 1
            unchanged_steps = edited["advances"]
            cleared = host.command("boundary")
            assert cleared["advances"] == unchanged_steps and cleared["paused"]
            renewed = await ready(identity)
            assert renewed["generation"] != identity["generation"]
            assert host.get("/status?" + host.query(identity))[0] == 409
            await post(renewed, "step")
            after = host.command("boundary")
            assert after["time"] == .004 and after["force"] == 7
            # Healthy real browser keeps its session when just Native closes.
            downloads = [url for url in browser.requests if "/model?" in url]
            transferred = host.command("native_close")
            assert not transferred["native_active"] and transferred["timer_restored"] and transferred["state"] == 0
            continued = host.command("step")
            assert continued["time"] == .008 and continued["timer_restored"]
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                await browser.evaluate("document.readyState")
                matching = [event for event in browser.frames if struct.unpack_from("<d", base64.b64decode(event["payload"]), 24)[0] == continued["time"]]
                if matching and any(ack >= matching[-1]["timestamp"] for ack in browser.acks):
                    break
                await asyncio.sleep(.02)
            else:
                raise AssertionError("Web did not apply/ACK new state after Native writer handoff")
            assert renewed["generation"] == (await browser.evaluate("window.romujocoSession"))["generation"]
            assert downloads == [url for url in browser.requests if "/model?" in url]
            shot = await browser.call("Page.captureScreenshot", {"format": "png"})
            (args.output / "continued-web.png").write_bytes(base64.b64decode(shot["data"]))
            assert not browser.exceptions, browser.exceptions
            assert host.command("stop")["state"] == 3 and host.process.wait(timeout=5) == 0
        evidence = {"native_reset": reset, "native_timestep": edited, "old_commands_cleared": cleared,
                    "writer_handoff": transferred, "web_continued": continued}
        # Complementary close order: Web stop must leave Native + physics alive.
    (args.output / "web-first").mkdir()
    with WebTestHost(args.host, args.model, args.assets, args.output / "web-first", environment=environment) as host:
        stopped = host.command("web_stop")
        assert stopped["state"] == 3 and stopped["native_active"] and not stopped["timer_restored"]
        step = host.command("step")
        assert step["time"] > 0 and step["native_active"] and step["state"] == 3
        closed = host.command("native_close")
        assert closed["timer_restored"] and not closed["native_active"]
        headless = host.command("step")
        assert headless["time"] > step["time"]
        assert host.command("stop")["state"] == 3 and host.process.wait(timeout=5) == 0
        evidence["web_first_stop"] = {"stopped": stopped, "native_continued": step, "headless_continued": headless}
    (args.output / "result.json").write_text(json.dumps(evidence, indent=2) + "\n")
    print("Actual Native UI + official Chrome/single writer/model restart/force/timing/both close orders PASS", evidence)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for name in ("host", "model", "assets", "output"):
        parser.add_argument("--" + name, type=pathlib.Path, required=True)
    parser.add_argument("--retain-mesa-driver", action="store_true")
    args = parser.parse_args()
    asyncio.run(exercise(args))
