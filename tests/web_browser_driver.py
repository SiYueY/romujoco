"""Real isolated Chrome/CDP driver used only by formal Web acceptance tests."""
import asyncio
import json
import os
import pathlib
import shutil
import signal
import subprocess
import tempfile
import urllib.request

import websockets


class CdpError(RuntimeError):
    def __init__(self, error):
        super().__init__(error)
        self.error = error


class Chrome:
    def __init__(self, output):
        self.output = output
        output.mkdir()
        self.profile = tempfile.mkdtemp(prefix="romujoco-sdk-chrome-")
        self.log = (output / "chrome.log").open("w")
        self.process = None
        self.channel = None
        self.serial = 0
        self.requests, self.responses, self.frames, self.acks, self.exceptions, self.console = [], [], [], [], [], []

    async def __aenter__(self):
        try:
            self.process = subprocess.Popen(["google-chrome", "--headless=new", "--no-sandbox", "--disable-dev-shm-usage",
                                             "--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader",
                                             "--remote-debugging-port=0", "--window-size=1024,768", "--user-data-dir=" + self.profile,
                                             "about:blank"], stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)
            devtools = pathlib.Path(self.profile) / "DevToolsActivePort"
            for _ in range(150):
                if devtools.exists():
                    break
                assert self.process.poll() is None, "Chrome failed to start"
                await asyncio.sleep(.1)
            assert devtools.exists(), "Chrome debugging endpoint timeout"
            port = devtools.read_text().splitlines()[0]
            tabs = json.load(urllib.request.urlopen(f"http://127.0.0.1:{port}/json/list", timeout=3))
            endpoint = next(tab["webSocketDebuggerUrl"] for tab in tabs if tab["type"] == "page")
            self.channel = await websockets.connect(endpoint, max_size=32*1024*1024, max_queue=1024, ping_interval=None)
            for domain in ("Page", "Runtime", "Network"):
                await self.call(domain + ".enable")
            return self
        except BaseException:
            await self.__aexit__(None, None, None)
            raise

    async def call(self, method, params=None):
        self.serial += 1
        request_id = self.serial
        await self.channel.send(json.dumps({"id": request_id, "method": method, "params": params or {}}))
        while True:
            message = json.loads(await asyncio.wait_for(self.channel.recv(), 30))
            if message.get("id") == request_id:
                if "error" in message:
                    raise CdpError(message["error"])
                return message.get("result", {})
            kind, value = message.get("method"), message.get("params", {})
            if kind == "Network.requestWillBeSent":
                self.requests.append(value["request"]["url"])
            elif kind == "Network.responseReceived":
                self.responses.append(value["response"])
            elif kind == "Network.webSocketFrameReceived" and value["response"]["opcode"] == 2:
                self.frames.append({"payload": value["response"]["payloadData"], "timestamp": value["timestamp"]})
            elif kind == "Network.webSocketFrameSent" and value["response"]["payloadData"] == "state_ack":
                self.acks.append(value["timestamp"])
            elif kind == "Runtime.exceptionThrown":
                self.exceptions.append(value)
            elif kind == "Runtime.consoleAPICalled":
                self.console.append(" ".join(str(item.get("value", item.get("description", ""))) for item in value["args"]))

    async def evaluate(self, expression):
        result = await self.call("Runtime.evaluate", {"expression": expression, "returnByValue": True})
        assert "exceptionDetails" not in result, result
        return result["result"].get("value")

    async def __aexit__(self, *exception):
        if self.channel:
            try:
                self.serial += 1
                await self.channel.send(json.dumps({"id": self.serial, "method": "Browser.close"}))
                await asyncio.to_thread(self.process.wait, 10)
            except (Exception, asyncio.CancelledError):
                pass
            await self.channel.close()
        if self.process and self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGTERM)
            await asyncio.to_thread(self.process.wait, 10)
        self.log.close()
        (self.output / "network.json").write_text(json.dumps(self.requests, indent=2))
        (self.output / "frames.json").write_text(json.dumps({"received": self.frames, "acks": self.acks}, indent=2))
        (self.output / "console.txt").write_text("\n".join(self.console))
        (self.output / "exceptions.json").write_text(json.dumps(self.exceptions, indent=2))
        for attempt in range(10):
            try:
                shutil.rmtree(self.profile)
                break
            except OSError:
                if attempt == 9:
                    raise
                await asyncio.sleep(.1)
