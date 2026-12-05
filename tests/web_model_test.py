"""Real formal SDK HTTP/MJB/official payload validation; no host probe routes."""
import argparse
import asyncio
import concurrent.futures
import hashlib
import http.client
import json
import pathlib
import re
import socket
import struct
import subprocess
import tempfile
import urllib.parse
import zlib

import websockets


async def exercise(args):
    if args.output.exists():
        args.output = pathlib.Path(tempfile.mkdtemp(prefix=args.output.name + "-", dir=args.output.parent))
    else:
        args.output.mkdir(parents=True)
    if args.mode == "reference":
        args.model = args.output / "model.xml"
        args.model.write_text('''<mujoco><compiler passthrough="textures"/><option gravity="0 0 0"/>
          <asset><texture name="image" type="2d" file="texture.png"/><material name="surface" texture="image"/></asset>
          <worldbody><body><joint type="slide"/><geom size=".1" material="surface"/></body></worldbody></mujoco>''')
        def png_chunk(tag, data):
            return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data))
        png = b"\x89PNG\r\n\x1a\n" + png_chunk(b"IHDR", struct.pack(">IIBBBBB", 4, 4, 8, 2, 0, 0, 0))
        png += png_chunk(b"IDAT", zlib.compress((b"\0" + b"\xff\x80\0" * 4) * 4)) + png_chunk(b"IEND", b"")
        (args.output / "texture.png").write_bytes(png)
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        port = listener.getsockname()[1]
    origin = f"http://127.0.0.1:{port}"
    log = (args.output / "host.log").open("w")
    host = subprocess.Popen([str(args.host.resolve()), str(args.model.resolve()), str(args.assets.resolve()), str(port), args.mode],
                            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log, text=True, bufsize=1)
    def result():
        line = host.stdout.readline()
        assert line.startswith("RESULT "), (line, host.poll())
        value = json.loads(line[7:])
        log.write(line)
        log.flush()
        return value
    def command(text):
        host.stdin.write(text + "\n")
        host.stdin.flush()
        return result()
    def get(path):
        client = http.client.HTTPConnection("127.0.0.1", port, timeout=30)
        try:
            client.request("GET", path)
            response = client.getresponse()
            return response.status, response.read()
        finally:
            client.close()
    def page():
        code, html = get("/")
        assert code == 200
        match = re.search(rb'window.romujocoSession = \{generation:"([^"]+)",epoch:(\d+),ticket:"([^"]+)"\}', html)
        assert match
        return {"generation": match[1].decode(), "epoch": match[2].decode(), "ticket": match[3].decode()}
    def query(identity):
        return urllib.parse.urlencode(identity)
    def download(identity):
        suffix = query(identity)
        code, body = get("/model?total_bytes&" + suffix)
        assert code == 200
        length = json.loads(body)["total_bytes"]
        parts = [(offset, min(64 * 1024 * 1024, length - offset)) for offset in range(0, length, 64 * 1024 * 1024)]
        def chunk(part):
            offset, size = part
            status, data = get(f"/model?{suffix}&offset_bytes={offset}&size_bytes={size}")
            assert status == 200 and len(data) == size
            return data
        with concurrent.futures.ThreadPoolExecutor(max_workers=6) as pool:
            chunked = b"".join(pool.map(chunk, parts))
        code, fallback = get("/model?" + suffix)
        assert code == 200 and chunked == fallback and len(chunked) == length
        for bad in ("offset_bytes=-1&size_bytes=1", "offset_bytes=0&size_bytes=0", "offset_bytes=0&size_bytes=67108865",
                    f"offset_bytes={length}&size_bytes=1", "offset_bytes=18446744073709551616&size_bytes=1", "offset_bytes=0", "size_bytes=1", "offset_bytes=&size_bytes=", "offset_bytes", "size_bytes"):
            assert get("/model?" + suffix + "&" + bad)[0] == 400, bad
        path = args.output / "downloaded.mjb"
        path.write_bytes(chunked)
        assert command("decode " + str(path.resolve()))["ok"]
        return {"bytes": length, "chunks": len(parts), "crc": zlib.crc32(chunked), "sha256": hashlib.sha256(chunked).hexdigest()}
    async def connect(identity):
        return await websockets.connect(f"ws://127.0.0.1:{port}/state?{query(identity)}&sid=model-test-{identity['epoch']}", origin=origin, max_size=2*1024*1024)
    async def frame(channel, model, native):
        while True:
            data = await asyncio.wait_for(channel.recv(), 10)
            if isinstance(data, bytes):
                break
        magic, version, blocks, crc = struct.unpack_from("<IHHI", data)
        assert magic == 0x53574a4d and version == 1 and crc == model["crc"]
        offset, physics, render = 12, None, None
        for _ in range(blocks):
            tag, size = struct.unpack_from("<II", data, offset)
            offset += 8
            block = data[offset:offset+size]
            assert len(block) == size
            if tag == 1:
                physics = block
            if tag == 2:
                render = block
            offset += size
        assert offset == len(data) and physics is not None and render
        spec, = struct.unpack_from("<i", physics)
        assert spec == 0x3fff, ("wrong native mjSTATE_INTEGRATION", spec)
        values = struct.unpack_from("<" + "d" * native["physics_values"], physics, 4)
        assert len(physics) == 4 + 8 * len(values) and values[0] == native["time"]
        await channel.send("state_ack")
        return len(data)
    evidence = {}
    try:
        initial = result()
        assert initial["ok"] and initial["state"] == 0 and not initial["has_error"]
        identity = page()
        model = download(identity)
        channel = await connect(identity)
        async with channel:
            evidence["payload_bytes"] = await frame(channel, model, initial)
            native = command("step")
            assert native["ok"] and native["time"] > 0
            await frame(channel, model, native)
            # An aborted partial model response must release its transfer slot.
            for _ in range(30):
                partial = socket.create_connection(("127.0.0.1", port), timeout=5)
                partial.sendall(f"GET /model?{query(identity)} HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\n\r\n".encode())
                partial.recv(256)
                partial.close()
            assert get("/model?total_bytes&" + query(identity))[0] == 200
            outstanding = None
            if model["bytes"] > 8 * 1024 * 1024:
                outstanding = socket.socket()
                outstanding.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4096)
                outstanding.settimeout(5)
                outstanding.connect(("127.0.0.1", port))
                outstanding.sendall(f"GET /model?{query(identity)} HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\n\r\n".encode())
                assert outstanding.recv(256)
            assert command("restart")["ok"]
            if outstanding:
                drained = 0
                try:
                    while True:
                        pending = outstanding.recv(65536)
                        if not pending:
                            break
                        drained += len(pending)
                except ConnectionResetError:
                    pass
                finally:
                    outstanding.close()
                assert drained < model["bytes"], "Invalidated HTTP sent the whole old model"
                evidence["old_http_bytes_drained"] = drained
            try:
                await asyncio.wait_for(channel.recv(), 5)
                raise AssertionError("Old WS remained open after restart")
            except websockets.ConnectionClosed:
                pass
        assert get("/model?" + query(identity))[0] == 409
        renewed = page()
        assert renewed["generation"] != identity["generation"]
        same = download(renewed)
        assert same == model, (same, model)
        if args.mode == "reference":
            texture = args.model.parent / "texture.png"
            saved = texture.read_bytes()
            texture.unlink()
            failed = command("restart")
            texture.write_bytes(saved)
        else:
            failed = command("bad")
        assert not failed["ok"] and failed["state"] == 1 and failed["has_error"]
        assert not command("publish")["ok"]
        local = command("step")
        assert not local["ok"] and local["time"] > native["time"]  # Physics continues; publication rejected.
        unavailable = page()
        assert get("/status?" + query(unavailable))[0] == 503
        assert get("/model?" + query(renewed))[0] == 409
        retry = command("restart")
        assert retry["ok"] and retry["state"] == 0 and not retry["has_error"]
        recovered = page()
        assert recovered["generation"] not in (identity["generation"], renewed["generation"], unavailable["generation"])
        assert download(recovered) == model
        assert command("change")["ok"]
        changed = page()
        changed_model = download(changed)
        assert changed_model["crc"] != model["crc"]
        async with await connect(changed) as channel:
            await frame(channel, changed_model, command("status"))
        assert command("stop")["state"] == 3
        assert host.wait(timeout=10) == 0
        evidence.update(model=model, changed=changed_model, initial=initial, failed=failed, recovered=True)
        (args.output / "result.json").write_text(json.dumps(evidence, indent=2) + "\n")
        print("Formal SDK model/chunks/fallback/abort/payload/generation/failure/retry PASS", evidence)
    finally:
        if host.poll() is None:
            host.stdin.close()
            try:
                host.wait(timeout=10)
            except subprocess.TimeoutExpired:
                host.kill()
                host.wait(timeout=10)
        log.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for name in ("host", "model", "assets", "output"):
        parser.add_argument("--" + name, type=pathlib.Path, required=True)
    parser.add_argument("--mode", choices=("normal", "reference"), default="normal")
    asyncio.run(exercise(parser.parse_args()))
