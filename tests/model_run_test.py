"""Independent CLI and actual browser user workflows."""
import asyncio
import pathlib
import re
import signal
import socket
import subprocess
import sys
import tempfile
import time

tool = pathlib.Path(sys.argv[1]).resolve()
mode = sys.argv[2]


def fixture(root):
    path = root / "keyed.xml"
    path.write_text('<mujoco><option timestep=".002" gravity="0 0 0"/>'
                    '<worldbody><body><joint name="slide" type="slide" range="1 2" '
                    'limited="true"/><geom size=".1"/></body></worldbody>'
                    '<keyframe><key name="home" qpos="1.5"/></keyframe></mujoco>')
    return path


def headless(root):
    model = fixture(root)
    for arguments, good in [
        (["--steps", "5"], False),
        (["--keyframe", "missing", "--steps", "5"], False),
        (["--keyframe", "home", "--steps", "5"], True),
    ]:
        result = subprocess.run([str(tool), str(model), *arguments],
                                text=True, capture_output=True, timeout=10)
        assert (result.returncode == 0) == good, result
        if good:
            assert "summary steps=5 resets=0 time=0.01" in result.stdout, result
        else:
            assert "error:" in result.stderr or "Unknown keyframe" in result.stderr, result
    print("Actual generic headless invalid/default/named keyframe paths PASS")


async def browser(root):
    from web_browser_driver import Chrome, CdpError
    model = fixture(root)
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        port = listener.getsockname()[1]
    log_path = root / "runner.log"
    with log_path.open("w") as log:
        p = subprocess.Popen([str(tool), str(model), "--keyframe", "home",
                              "--mode", "web", "--port", str(port), "--seconds", "30"],
                             stdout=log, stderr=subprocess.STDOUT)
        async def wait_for(predicate, seconds=15):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                assert p.poll() is None, log_path.read_text()
                if predicate():
                    return
                await asyncio.sleep(.05)
            raise AssertionError(log_path.read_text())

        try:
            await wait_for(lambda: "ready url=" in log_path.read_text())
            async with Chrome(root / "browser") as client:
                await client.call("Page.navigate", {"url": f"http://127.0.0.1:{port}/"})
                for _ in range(180):
                    try:
                        ready = await client.evaluate(
                            "[...document.querySelectorAll('#romujoco-controls button')].filter(x=>!x.disabled).length")
                        if ready == 4:
                            break
                    except CdpError:
                        pass
                    await asyncio.sleep(.05)
                else:
                    raise AssertionError("Generic Web buttons not ready")

                async def click(command, expected):
                    before = log_path.read_text().count("control ")
                    point = await client.evaluate(
                        "(()=>{let b=document.querySelector('[data-command=" + command +
                        "]');let r=b.getBoundingClientRect();return {x:r.x+r.width/2,y:r.y+r.height/2,disabled:b.disabled};})()")
                    assert not point["disabled"], point
                    for kind in ("mouseMoved", "mousePressed", "mouseReleased"):
                        await client.call("Input.dispatchMouseEvent", {
                            "type": kind, "x": point["x"], "y": point["y"],
                            "button": "left", "clickCount": 1})
                    await wait_for(lambda: log_path.read_text().count("control ") > before)
                    assert expected in log_path.read_text().splitlines()[-1], log_path.read_text()
                    await asyncio.sleep(.12)

                await click("step", "event=1")
                await click("step", "event=1")
                await click("run", "run=1")
                await click("pause", "run=2")
                await click("reset", "event=2 time=0")
                await click("step", "event=1 time=0")
                assert not client.exceptions, client.exceptions
                p.send_signal(signal.SIGTERM)
                assert p.wait(timeout=8) == 0, log_path.read_text()
                s = log_path.read_text()
                result = re.search(r"summary steps=(\d+) resets=1 time=0\.002 paused=1", s)
                assert result and int(result[1]) >= 4, s
                print(s)
                print("Actual generic Chrome Run/Pause/Step/selected-keyframe Reset PASS")
        finally:
            if p.poll() is None:
                p.terminate()
                try:
                    p.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    p.kill()
                    p.wait()


with tempfile.TemporaryDirectory(prefix="romujoco-run-") as temporary:
    root = pathlib.Path(temporary)
    if mode == "headless":
        headless(root)
    elif mode == "browser":
        asyncio.run(browser(root))
    else:
        raise ValueError(mode)
