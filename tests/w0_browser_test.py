"""Run the current uWS probe and unmodified official WASM client in real Chrome."""
import argparse
import asyncio
import base64
import collections
import json
import os
import pathlib
import socket
import signal
import shutil
import subprocess
import tempfile
import time
import urllib.request
import urllib.parse

import websockets
from PIL import Image


def available_port():
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        return listener.getsockname()[1]


async def main(args):
    output = args.output.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    if output.exists():
        output = pathlib.Path(tempfile.mkdtemp(prefix=output.name+"-", dir=output.parent))
    else:
        output.mkdir()
    print("W0 browser evidence:", output, flush=True)
    host_log = (output / "host.log").open("w")
    chrome_log = (output / "chrome.log").open("w")
    port = available_port()
    url = f"http://127.0.0.1:{port}"
    host_command = [str(args.host.resolve()), str(args.model.resolve()), str(args.assets.resolve()), str(port), "240", str(args.rate)]
    host = subprocess.Popen(host_command,
                            stdout=host_log, stderr=subprocess.STDOUT, cwd=output)
    chrome = None
    profile = None
    events, requests, console = [], [], []
    asyncio.get_running_loop().add_signal_handler(signal.SIGTERM, asyncio.current_task().cancel)
    try:
        deadline = time.monotonic() + 40
        while "W0 ready" not in (output / "host.log").read_text():
            if host.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError("Host startup failed; see host.log")
            await asyncio.sleep(.1)
        profile = tempfile.mkdtemp(prefix="romujoco-w0-chrome-")
        chrome = subprocess.Popen(["google-chrome", "--headless=new", "--no-sandbox", "--disable-dev-shm-usage",
                                   "--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader",
                                   "--remote-debugging-port=0", "--window-size=1024,768", "--user-data-dir=" + profile,
                                   "about:blank"], stdout=chrome_log, stderr=subprocess.STDOUT, start_new_session=True)
        devtools = pathlib.Path(profile) / "DevToolsActivePort"
        deadline = time.monotonic() + 15
        while not devtools.exists():
            if chrome.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError("Chrome startup failed")
            await asyncio.sleep(.1)
        debug_port = devtools.read_text().splitlines()[0]
        tabs = json.load(urllib.request.urlopen(f"http://127.0.0.1:{debug_port}/json/list", timeout=3))
        endpoint = next(tab["webSocketDebuggerUrl"] for tab in tabs if tab["type"] == "page")
        # CDP can queue network notifications while long-running protocol
        # experiments execute. Keep that local test channel bounded without a
        # spurious ping timeout caused by a temporarily full notification queue.
        async with websockets.connect(endpoint, max_size=32*1024*1024, max_queue=1024, ping_interval=None) as channel:
            serial = 0

            async def call(method, params=None):
                nonlocal serial
                serial += 1
                request_id = serial
                await channel.send(json.dumps({"id": request_id, "method": method, "params": params or {}}))
                while True:
                    message = json.loads(await asyncio.wait_for(channel.recv(), timeout=30))
                    if message.get("id") == request_id:
                        if "error" in message:
                            raise RuntimeError(message["error"])
                        return message.get("result", {})
                    method_name = message.get("method", "")
                    if method_name == "Fetch.requestPaused":
                        # Deliberately fail only the total-size request to
                        # exercise the original page's single-fetch fallback.
                        await channel.send(json.dumps({"id": 1000000+serial, "method": "Fetch.failRequest",
                                                       "params": {"requestId": message["params"]["requestId"], "errorReason": "Failed"}}))
                    elif method_name == "Network.requestWillBeSent":
                        requests.append(message["params"]["request"]["url"])
                    elif method_name == "Runtime.consoleAPICalled":
                        console.append(" ".join(str(item.get("value", item.get("description", ""))) for item in message["params"]["args"]))
                    elif method_name == "Runtime.exceptionThrown":
                        events.append(message)

            await call("Page.enable")
            await call("Runtime.enable")
            await call("Network.enable")
            if args.fallback:
                await call("Fetch.enable", {"patterns": [{"urlPattern": "*model?total_bytes*", "requestStage": "Request"}]})
            await call("Page.navigate", {"url": url})
            deadline = time.monotonic() + 150
            while True:
                status = json.load(urllib.request.urlopen(url + "/probe", timeout=3))
                if status["acks"] >= 4:
                    break
                if host.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError("Official browser did not render/ACK; see console/network evidence")
                await call("Runtime.evaluate", {"expression": "document.readyState"})
                await asyncio.sleep(.2)
            canvas = await call("Runtime.evaluate", {"expression": "({width:Module.canvas.width,height:Module.canvas.height,buttons:[...document.querySelectorAll('button')].map(x=>x.textContent)})", "returnByValue": True})
            if args.controls:
                assert canvas["result"]["value"]["buttons"] == ["Run", "Pause", "Single step", "Reset"], canvas

                async def click(identifier):
                    result = await call("Runtime.evaluate", {"expression": "(()=>{let b=document.getElementById("+json.dumps(identifier)+");let r=b.getBoundingClientRect();return {x:r.x+r.width/2,y:r.y+r.height/2,disabled:b.disabled};})()", "returnByValue": True})
                    point = result["result"]["value"]
                    assert not point["disabled"], (identifier, point)
                    for kind in ("mouseMoved", "mousePressed", "mouseReleased"):
                        await call("Input.dispatchMouseEvent", {"type": kind, "x": point["x"], "y": point["y"], "button": "left", "clickCount": 1})

                async def wait_status(predicate):
                    deadline = time.monotonic()+10
                    while time.monotonic()<deadline:
                        value = json.load(urllib.request.urlopen(url+"/probe", timeout=3))
                        if predicate(value):
                            return value
                        await call("Runtime.evaluate", {"expression": "document.readyState"})
                        await asyncio.sleep(.05)
                    raise RuntimeError("Control execution timeout")

                await click("romujoco-step")
                one = await wait_status(lambda x: x["executed"] == 1 and x["time"] > 0)
                await click("romujoco-step")
                two = await wait_status(lambda x: x["executed"] == 2 and x["time"] > one["time"])
                assert abs(one["time"]-one["timestep"]) < 1e-9 and abs(two["time"]-2*two["timestep"]) < 1e-9, (one,two)
                await click("romujoco-reset")
                await wait_status(lambda x: x["executed"] == 3 and x["time"] == 0 and x["paused"])
                await click("romujoco-run")
                await wait_status(lambda x: x["time"] > 0 and not x["paused"])
                await click("romujoco-pause")
                stable = await wait_status(lambda x: x["paused"])
                await asyncio.sleep(.15)
                assert json.load(urllib.request.urlopen(url+"/probe", timeout=3))["time"] == stable["time"]
                await click("romujoco-reset")
                status = await wait_status(lambda x: x["executed"] == 4 and x["time"] == 0)
            if args.mechanics:
                from w0_mechanics import exercise
                identity = await call("Runtime.evaluate", {"expression": "({...window.romujocoSession,sid:Module.session_id})", "returnByValue": True})
                await exercise(url, identity["result"]["value"], host.pid, output, call, host_command)
                status = json.load(urllib.request.urlopen(url+"/probe", timeout=3))
            screenshot = await call("Page.captureScreenshot", {"format": "png"})
            (output / "browser.png").write_bytes(base64.b64decode(screenshot["data"]))
            image = Image.open(output / "browser.png").convert("RGB")
            colors = len(collections.Counter(image.crop((100, 100, min(924, image.width), min(650, image.height))).getdata()))
            assert colors > 1000, ("No convincing 3D raster", colors)
            assert not events, events
            assert canvas["result"]["value"]["width"] >= 640, canvas
            if args.fallback:
                assert status["chunks"] == 0 and any(urllib.parse.urlparse(item).path == "/model" and "offset_bytes" not in item and "total_bytes" not in item for item in requests), requests
            else:
                assert status["chunks"] >= (status["model_bytes"] + 64*1024*1024-1)//(64*1024*1024), status
            (output / "result.json").write_text(json.dumps({"status": status, "canvas": canvas["result"]["value"],
                                                           "central_colors": colors, "fallback": args.fallback, "controls": args.controls}, indent=2)+"\n")
            print("Official real Chrome 3D/ACK PASS", status, "colors", colors, "fallback", args.fallback, flush=True)
            # Ask the browser to finish its child processes/profile writes
            # before TemporaryDirectory cleanup, rather than killing only
            # the browser parent while GPU/utility children still flush.
            await channel.send(json.dumps({"id": serial+1, "method": "Browser.close"}))
        chrome.wait(timeout=10)
        chrome = None
    finally:
        (output / "console.txt").write_text("\n".join(console))
        (output / "requests.json").write_text(json.dumps(requests, indent=2))
        (output / "exceptions.json").write_text(json.dumps(events, indent=2))
        if chrome and chrome.poll() is None:
            os.killpg(chrome.pid, signal.SIGTERM)
            chrome.wait(timeout=10)
        if host.poll() is None:
            try:
                urllib.request.urlopen(urllib.request.Request(url+"/stop", data=b"", method="POST", headers={"Origin":url}), timeout=3).read()
                host.wait(timeout=10)
            finally:
                if host.poll() is None:
                    host.terminate()
                    host.wait(timeout=10)
        host_log.close()
        chrome_log.close()
        if profile:
            for attempt in range(10):
                try:
                    shutil.rmtree(profile)
                    break
                except OSError:
                    if attempt == 9:
                        raise
                    await asyncio.sleep(.1)
    assert host.returncode == 0, "Host failed clean close/join"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", type=pathlib.Path, required=True)
    parser.add_argument("--model", type=pathlib.Path, required=True)
    parser.add_argument("--assets", type=pathlib.Path, required=True)
    parser.add_argument("--output", type=pathlib.Path, required=True)
    parser.add_argument("--fallback", action="store_true")
    parser.add_argument("--controls", action="store_true")
    parser.add_argument("--mechanics", action="store_true")
    parser.add_argument("--rate", type=int, choices=(30,60), default=60)
    asyncio.run(main(parser.parse_args()))
