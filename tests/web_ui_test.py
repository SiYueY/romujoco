"""Click actual official page controls and execute them at SDK writer boundaries."""
import argparse
import asyncio
import base64
import json
import pathlib
import signal
import tempfile
import time

from web_browser_driver import Chrome, CdpError
from web_test_driver import WebTestHost


async def exercise(args):
    asyncio.get_running_loop().add_signal_handler(signal.SIGTERM, asyncio.current_task().cancel)
    if args.output.exists():
        args.output = pathlib.Path(tempfile.mkdtemp(prefix=args.output.name + "-", dir=args.output.parent))
    else:
        args.output.mkdir(parents=True)
    with WebTestHost(args.host, args.model, args.assets, args.output) as host:
        async with Chrome(args.output / "browser") as browser:
            async def ready(previous=None):
                deadline = time.monotonic() + 150
                while time.monotonic() < deadline:
                    try:
                        state = await browser.evaluate("({session:window.romujocoSession,buttons:[...document.querySelectorAll('#romujoco-controls button')].map(b=>({text:b.textContent,disabled:b.disabled})),status:document.getElementById('romujoco-status')?.textContent})")
                    except CdpError as error:
                        if error.error.get("code") != -32000 or "navigated" not in error.error.get("message", ""):
                            raise
                        await asyncio.sleep(.05)
                        continue
                    if state.get("session") and (previous is None or state["session"]["generation"] != previous["generation"]):
                        if len(state["buttons"]) == 4 and not any(button["disabled"] for button in state["buttons"]):
                            assert [button["text"] for button in state["buttons"]] == ["Run", "Pause", "Single step", "Reset"]
                            return state["session"]
                    assert not browser.exceptions, browser.exceptions
                    assert host.command("publish")["ok"]
                    await asyncio.sleep(.05)
                raise AssertionError("Page did not become ready")
            async def click(command):
                prior = len(browser.responses)
                point = await browser.evaluate("(()=>{let b=document.querySelector('[data-command=" + command + "]');let r=b.getBoundingClientRect();return {x:r.x+r.width/2,y:r.y+r.height/2,disabled:b.disabled};})()")
                assert not point["disabled"]
                for kind in ("mouseMoved", "mousePressed", "mouseReleased"):
                    await browser.call("Input.dispatchMouseEvent", {"type": kind, "x": point["x"], "y": point["y"], "button": "left", "clickCount": 1})
                for _ in range(100):
                    await browser.evaluate("document.readyState")
                    submitted = [response for response in browser.responses[prior:] if response["url"].endswith("/control/" + command)]
                    if submitted:
                        assert submitted[-1]["status"] == 202, submitted
                        return
                    await asyncio.sleep(.02)
                raise AssertionError("Actual button POST was not accepted")
            await browser.call("Page.navigate", {"url": host.origin})
            identity = await ready()
            assert "Request control" in await browser.evaluate("document.querySelector('#romujoco-controls small').textContent")
            values = []
            for _ in range(2):
                await click("step")
                before = host.command("status")
                value = host.command("boundary")
                assert value["advances"] == before["advances"] + 1 and value["paused"]
                values.append(value)
            assert [value["time"] for value in values] == [.002, .004]
            await click("reset")
            value = host.command("boundary")
            assert value["time"] == 0 and value["paused"]
            await click("run")
            running = host.command("boundary")
            assert running["time"] == .002 and not running["paused"]
            ordinary = host.command("boundary")
            assert ordinary["time"] == .004
            await click("pause")
            paused = host.command("boundary")
            assert paused["time"] == ordinary["time"] and paused["paused"]
            screenshot = await browser.call("Page.captureScreenshot", {"format": "png"})
            (args.output / "browser-controls.png").write_bytes(base64.b64decode(screenshot["data"]))
            # Rebuild through the public API; the old page must reload and only
            # re-enable controls after its new model/first valid ACK is ready.
            assert host.command("restart")["ok"]
            renewed = await ready(identity)
            assert renewed["generation"] != identity["generation"]
            assert not browser.exceptions, browser.exceptions
            assert host.command("stop")["state"] == 3 and host.process.wait(timeout=5) == 0
            evidence = {"buttons": "actual Chrome mouse clicks", "steps": values, "running": running, "paused": paused,
                        "old_generation": identity["generation"], "new_generation": renewed["generation"], "reload_ready": True}
            (args.output / "result.json").write_text(json.dumps(evidence, indent=2) + "\n")
            print("Formal official page four controls/actual writer stepping/generation reload/readiness PASS", evidence)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for name in ("host", "model", "assets", "output"):
        parser.add_argument("--" + name, type=pathlib.Path, required=True)
    asyncio.run(exercise(parser.parse_args()))
