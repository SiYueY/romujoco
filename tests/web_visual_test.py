"""Observe actual raster transitions; ACK is not a GPU presentation fence."""
import argparse
import asyncio
import base64
import io
import json
import pathlib
import tempfile
import time

from PIL import Image

from web_browser_driver import Chrome, CdpError
from web_test_driver import WebTestHost


async def exercise(args):
    if args.output.exists():
        args.output = pathlib.Path(tempfile.mkdtemp(prefix=args.output.name + "-", dir=args.output.parent))
    else:
        args.output.mkdir(parents=True)
    with WebTestHost(args.host, args.model, args.assets, args.output) as host:
        async with Chrome(args.output / "browser") as browser:
            await browser.call("Page.navigate", {"url": host.origin})
            async def screenshot():
                value = await browser.call("Page.captureScreenshot", {"format": "png"})
                encoded = base64.b64decode(value["data"])
                image = Image.open(io.BytesIO(encoded)).convert("RGB").crop((150, 150, 874, 450)).resize((181, 75))
                green = sum(green > 60 and green > 1.5 * red and green > 1.3 * blue for red, green, blue in image.getdata())
                return green, encoded
            deadline = time.monotonic() + 60
            while time.monotonic() < deadline:
                try:
                    green, initial = await screenshot()
                except CdpError as error:
                    if error.error.get("code") != -32000 or not any(text in error.error.get("message", "") for text in ("Not attached to an active page", "navigated")):
                        raise
                    await asyncio.sleep(.05)
                    continue
                if green > 50:
                    break
                assert not browser.exceptions
                await asyncio.sleep(.05)
            else:
                raise AssertionError("Actual S05 green sphere not rendered")
            (args.output / "before.png").write_bytes(initial)
            observations = []
            for index in range(6):
                start = time.monotonic()
                state = host.command("jump")  # Same model/generation, explicit qpos/forward/publish.
                assert state["ok"] and state["time"] == 0
                visible = state["qpos0"] == 0
                deadline = start + 2
                while time.monotonic() < deadline:
                    green, encoded = await screenshot()
                    if (visible and green > 50) or (not visible and green < 20):
                        observed = time.monotonic() - start
                        break
                    await asyncio.sleep(.01)
                else:
                    raise AssertionError(("No actual visual state transition", state, green))
                (args.output / f"transition-{index}.png").write_bytes(encoded)
                observations.append({"qpos0": state["qpos0"], "green_pixels": green, "observed_upper_bound_ms": observed * 1000})
            assert not browser.exceptions, browser.exceptions
            assert host.command("stop")["state"] == 3 and host.process.wait(timeout=5) == 0
            evidence = {"fixture": "S05", "observations": observations,
                        "semantics": "capture call through first changed actual raster screenshot; includes CDP sampling/readback and test overhead"}
            (args.output / "result.json").write_text(json.dumps(evidence, indent=2) + "\n")
            print("Actual WASM visual state transitions/observed latency upper bounds PASS", evidence)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for name in ("host", "model", "assets", "output"):
        parser.add_argument("--" + name, type=pathlib.Path, required=True)
    asyncio.run(exercise(parser.parse_args()))
