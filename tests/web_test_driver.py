"""Test-only public SDK process/HTTP driver; owns every process it starts."""
import http.client
import json
import re
import socket
import subprocess
import urllib.parse


class WebTestHost:
    def __init__(self, executable, model, assets, output, mode="normal", environment=None):
        with socket.socket() as listener:
            listener.bind(("127.0.0.1", 0))
            self.port = listener.getsockname()[1]
        self.origin = f"http://127.0.0.1:{self.port}"
        self.log = (output / "host.log").open("w")
        self.process = subprocess.Popen([str(executable.resolve()), str(model.resolve()), str(assets.resolve()), str(self.port), mode],
                                        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self.log, text=True, bufsize=1, env=environment, cwd=output)
        try:
            self.initial = self.result()
        except BaseException:
            self.close()
            raise

    def result(self):
        line = self.process.stdout.readline()
        assert line.startswith("RESULT "), (line, self.process.poll())
        value = json.loads(line[7:])
        self.log.write(line)
        self.log.flush()
        return value

    def command(self, text):
        self.process.stdin.write(text + "\n")
        self.process.stdin.flush()
        return self.result()

    def get(self, path):
        client = http.client.HTTPConnection("127.0.0.1", self.port, timeout=30)
        try:
            client.request("GET", path)
            response = client.getresponse()
            return response.status, response.read()
        finally:
            client.close()

    def page(self):
        code, html = self.get("/")
        assert code == 200
        match = re.search(rb'window.romujocoSession = \{generation:"([^"]+)",epoch:(\d+),ticket:"([^"]+)"\}', html)
        assert match
        return {"generation": match[1].decode(), "epoch": match[2].decode(), "ticket": match[3].decode()}

    @staticmethod
    def query(identity):
        return urllib.parse.urlencode(identity)

    def close(self):
        if self.process.poll() is None:
            self.process.stdin.close()
            try:
                self.process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=10)
        self.process.stdout.close()
        if not self.process.stdin.closed:
            self.process.stdin.close()
        self.log.close()

    def __enter__(self):
        return self

    def __exit__(self, *exception):
        self.close()
