"""Two actual official WASM renderers use one formal SDK Simulation owner."""
import argparse
import asyncio
import base64
import collections
import json
import pathlib
import signal
import struct
import tempfile
import time
import urllib.parse

from PIL import Image

from web_browser_driver import Chrome, CdpError
from web_test_driver import WebTestHost


async def exercise(args):
    asyncio.get_running_loop().add_signal_handler(signal.SIGTERM, asyncio.current_task().cancel)
    if args.output.exists():
        args.output = pathlib.Path(tempfile.mkdtemp(prefix=args.output.name + "-", dir=args.output.parent))
    else:
        args.output.mkdir(parents=True)
    with WebTestHost(args.host, args.model, args.assets, args.output) as host:
        async with Chrome(args.output / "one") as one, Chrome(args.output / "two") as two:
            async def ready(browser, previous=None):
                deadline = time.monotonic() + 150
                while time.monotonic() < deadline:
                    try:
                        identity = await browser.evaluate("window.romujocoSession")
                    except CdpError as error:
                        if error.error.get("code") != -32000 or "navigated" not in error.error.get("message", ""):
                            raise
                        await asyncio.sleep(.05)
                        continue
                    if identity and (previous is None or identity["epoch"] != previous["epoch"]):
                        code, body = host.get("/status?" + host.query(identity))
                        if code == 200 and json.loads(body)["ready"]:
                            return identity
                    assert not browser.exceptions, browser.exceptions
                    assert host.command("publish")["ok"]
                    await asyncio.sleep(.05)
                raise AssertionError("Official renderer did not load model/ACK")
            await one.call("Page.navigate", {"url": host.origin})
            first = await ready(one)
            await two.call("Page.navigate", {"url": host.origin})
            second = await ready(two)
            assert first["generation"] == second["generation"] and first["epoch"] != second["epoch"]
            # Drain all previously captured notifications before publishing one
            # new frame. Both clients must ACK exactly the same immutable bytes.
            for browser in (one, two):
                await browser.evaluate("document.readyState")
            native = host.command("step")
            assert native["ok"]
            payloads = []
            for browser in (one, two):
                deadline = time.monotonic() + 10
                while time.monotonic() < deadline:
                    await browser.evaluate("document.readyState")
                    matching = [(event, base64.b64decode(event["payload"])) for event in browser.frames]
                    matching = [(event, data) for event, data in matching
                                if len(data) >= 32 and struct.unpack_from("<d", data, 24)[0] == native["time"]]
                    if matching and any(ack >= matching[-1][0]["timestamp"] for ack in browser.acks):
                        payloads.append(matching[-1][1])
                        break
                    await asyncio.sleep(.03)
                else:
                    raise AssertionError("Official renderer did not ACK the newly published physics time")
            assert payloads[0] == payloads[1] and payloads[0][:4] == b"MJWS"
            screenshots = []
            for browser in (one, two):
                result = await browser.call("Page.captureScreenshot", {"format": "png"})
                path = browser.output / "browser.png"
                path.write_bytes(base64.b64decode(result["data"]))
                image = Image.open(path).convert("RGB")
                colors = len(collections.Counter(image.crop((100, 100, min(924, image.width), min(650, image.height))).getdata()))
                assert colors > 1000, ("No convincing real model raster", colors)
                screenshots.append({"colors": colors, "acks": len(browser.acks)})
                assert not browser.exceptions, browser.exceptions
            for browser in (one, two):
                model_queries = [urllib.parse.parse_qs(urllib.parse.urlparse(url).query, keep_blank_values=True)
                                 for url in browser.requests if urllib.parse.urlparse(url).path == "/model"]
                assert any("total_bytes" in query for query in model_queries)
                assert any("offset_bytes" in query and "size_bytes" in query for query in model_queries), model_queries
                assert not any("chunked fetch failed" in line for line in browser.console), browser.console
            # Reconnecting one actual renderer must not change the model
            # generation or make the healthy second renderer refetch its MJB.
            old_downloads = [url for url in two.requests if urllib.parse.urlparse(url).path == "/model"]
            await one.call("Page.reload")
            renewed = await ready(one, first)
            assert renewed["generation"] == first["generation"] and renewed["epoch"] != first["epoch"]
            assert host.command("step")["ok"]
            await asyncio.sleep(.15)
            await two.evaluate("document.readyState")
            assert old_downloads == [url for url in two.requests if urllib.parse.urlparse(url).path == "/model"]
            code, body = host.get("/status?" + host.query(second))
            assert code == 200 and json.loads(body)["ready"]
            before_stop = time.monotonic()
            assert host.command("stop")["state"] == 3 and host.process.wait(timeout=5) == 0
            evidence = {"same_model_generation": first["generation"], "distinct_epochs": [first["epoch"], second["epoch"], renewed["epoch"]],
                        "identical_fanout_bytes": len(payloads[0]), "screenshots": screenshots,
                        "stop_with_two_renderers_seconds": time.monotonic() - before_stop}
            (args.output / "result.json").write_text(json.dumps(evidence, indent=2) + "\n")
            print("Two real official Chrome renderers/ACK/fanout/isolated reload/stop PASS", evidence)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for name in ("host", "model", "assets", "output"):
        parser.add_argument("--" + name, type=pathlib.Path, required=True)
    asyncio.run(exercise(parser.parse_args()))
