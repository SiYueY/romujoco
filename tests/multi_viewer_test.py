"""Run the real G1 multi_viewer example; close its actual Native X11 window."""
import argparse
import asyncio
import base64
import ctypes
import json
import os
import pathlib
import re
import signal
import socket
import struct
import subprocess
import tempfile
import time

from web_browser_driver import Chrome


def close_native_window(output):
    # This test runs inside its own xvfb-run display, never the user's desktop.
    tree = subprocess.check_output(["xwininfo", "-root", "-tree"], text=True)
    (output / "native-window-tree.txt").write_text(tree)
    matches = [int(line.split()[0], 16) for line in tree.splitlines()
               if re.match(r'\s*0x[0-9a-fA-F]+\s+"', line) and any(name in line.lower() for name in ("mujoco", "native + web"))]
    assert len(matches) == 1, tree
    class Data(ctypes.Union):
        _fields_ = [("longs", ctypes.c_long * 5), ("bytes", ctypes.c_char * 20)]
    class ClientMessage(ctypes.Structure):
        _fields_ = [("type", ctypes.c_int), ("serial", ctypes.c_ulong), ("send_event", ctypes.c_int),
                    ("display", ctypes.c_void_p), ("window", ctypes.c_ulong), ("message_type", ctypes.c_ulong),
                    ("format", ctypes.c_int), ("data", Data)]
    class Event(ctypes.Union):
        _fields_ = [("client", ClientMessage), ("padding", ctypes.c_long * 24)]
    x11 = ctypes.CDLL("libX11.so.6")
    x11.XOpenDisplay.argtypes = [ctypes.c_char_p]; x11.XOpenDisplay.restype = ctypes.c_void_p
    x11.XInternAtom.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]; x11.XInternAtom.restype = ctypes.c_ulong
    x11.XSendEvent.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.c_int, ctypes.c_long, ctypes.POINTER(Event)]
    x11.XFlush.argtypes = [ctypes.c_void_p]; x11.XCloseDisplay.argtypes = [ctypes.c_void_p]
    display = x11.XOpenDisplay(None)
    assert display
    try:
        event = Event(); event.client.type = 33; event.client.display = display; event.client.window = matches[0]
        event.client.message_type = x11.XInternAtom(display, b"WM_PROTOCOLS", 0); event.client.format = 32
        event.client.data.longs[0] = x11.XInternAtom(display, b"WM_DELETE_WINDOW", 0)
        assert x11.XSendEvent(display, matches[0], 0, 0, ctypes.byref(event))
        x11.XFlush(display)
    finally:
        x11.XCloseDisplay(display)


async def exercise(args):
    asyncio.get_running_loop().add_signal_handler(signal.SIGTERM, asyncio.current_task().cancel)
    if args.output.exists():
        args.output = pathlib.Path(tempfile.mkdtemp(prefix=args.output.name + "-", dir=args.output.parent))
    else:
        args.output.mkdir(parents=True)
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0)); port = listener.getsockname()[1]
    origin = f"http://127.0.0.1:{port}"
    log_path = args.output / "example.log"
    log = log_path.open("w")
    environment = os.environ.copy()
    if args.retain_mesa_driver:
        environment["LD_PRELOAD"] = "/usr/lib/x86_64-linux-gnu/dri/swrast_dri.so"
    command = [str(args.example.resolve()), str(args.model.resolve()), "--port", str(port), "--seconds", "180"]
    if args.assets:
        command += ["--assets", str(args.assets.resolve())]
    process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, env=environment, cwd=args.output)
    try:
        deadline = time.monotonic() + 40
        while "G1 multi Native ready" not in log_path.read_text():
            assert process.poll() is None and time.monotonic() < deadline, log_path.read_text()
            await asyncio.sleep(.05)
        async with Chrome(args.output / "browser") as browser:
            await browser.call("Page.navigate", {"url": origin})
            deadline = time.monotonic() + 120
            while not await browser.evaluate("!!document.querySelector('#romujoco-step') && !document.querySelector('#romujoco-step').disabled"):
                assert time.monotonic() < deadline and process.poll() is None and not browser.exceptions
                await asyncio.sleep(.05)
            identity = await browser.evaluate("window.romujocoSession")
            async def click(identifier):
                point = await browser.evaluate("(()=>{let b=document.getElementById(" + json.dumps(identifier) + ");let r=b.getBoundingClientRect();return {x:r.x+r.width/2,y:r.y+r.height/2,disabled:b.disabled};})()")
                assert not point["disabled"]
                for kind in ("mouseMoved", "mousePressed", "mouseReleased"):
                    await browser.call("Input.dispatchMouseEvent", {"type": kind, "x": point["x"], "y": point["y"], "button": "left", "clickCount": 1})
            def times():
                return [struct.unpack_from("<d", base64.b64decode(frame["payload"]), 24)[0] for frame in browser.frames]
            async def wait_time(predicate):
                start = len(browser.frames)
                # Full-engine TSan plus software rasterization is deliberately
                # slower than an ordinary run. Preserve the exact physics-time
                # assertion while allowing the bounded instrumentation budget.
                deadline = time.monotonic() + 30
                while time.monotonic() < deadline:
                    await browser.evaluate("document.readyState")
                    values = times()[start:]
                    if values and predicate(values[-1]): return values[-1]
                    assert process.poll() is None and not browser.exceptions
                    await asyncio.sleep(.03)
                raise AssertionError(("No expected actual physics state", times()[-5:]))
            await click("romujoco-step"); assert await wait_time(lambda value: value == .002) == .002
            await click("romujoco-step"); assert await wait_time(lambda value: value == .004) == .004
            await click("romujoco-reset"); assert await wait_time(lambda value: value == 0) == 0
            await click("romujoco-run"); progressed = await wait_time(lambda value: value > .25)
            shot = await browser.call("Page.captureScreenshot", {"format": "png"})
            (args.output / "g1-multi-web.png").write_bytes(base64.b64decode(shot["data"]))
            close_native_window(args.output)
            deadline = time.monotonic() + 10
            while "Native closed; continuing Web" not in log_path.read_text():
                assert process.poll() is None and time.monotonic() < deadline, log_path.read_text()
                await browser.evaluate("document.readyState")
                await asyncio.sleep(.05)
            continued = await wait_time(lambda value: value > progressed)
            assert (await browser.evaluate("window.romujocoSession"))["generation"] == identity["generation"]
            assert not browser.exceptions
        # Closing the remaining browser also leaves the current application
        # writer alive until application shutdown, with one unchanged model.
        await asyncio.sleep(.15)
        assert process.poll() is None
        process.terminate()
        assert process.wait(timeout=10) == 0, log_path.read_text()
        summary = next(line for line in log_path.read_text().splitlines() if line.startswith("G1 multi summary "))
        assert "native_syncs=0" not in summary and "steps=0 " not in summary
        evidence = {"actual_g1_native_and_web": True, "before_native_close_time": progressed,
                    "after_native_close_time": continued, "same_web_generation": identity["generation"], "summary": summary}
        (args.output / "result.json").write_text(json.dumps(evidence, indent=2) + "\n")
        print("Actual G1 multi_viewer/Chrome controls/Native WM close/quiescent handoff/continued Web PASS", evidence)
    finally:
        if process.poll() is None:
            process.terminate()
            try: process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                process.kill(); process.wait(timeout=10)
        log.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for name in ("example", "model", "output"):
        parser.add_argument("--" + name, type=pathlib.Path, required=True)
    parser.add_argument("--assets", type=pathlib.Path)
    parser.add_argument("--retain-mesa-driver", action="store_true")
    asyncio.run(exercise(parser.parse_args()))
