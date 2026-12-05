"""Actual uWS mechanics alongside the official real-browser renderer."""
import asyncio
import json
import pathlib
import re
import socket
import struct
import time
import urllib.error
import urllib.parse
import urllib.request

import websockets
from websockets.exceptions import InvalidStatus


async def exercise(url, browser, host_pid, output, browser_call, host_command):
    results = {}

    async def request(path, method="GET", headers=None):
        def blocking():
            actual_headers = {"Origin":url} if headers is None and method=="POST" else headers or {}
            req = urllib.request.Request(url+path, method=method, data=b"" if method=="POST" else None, headers=actual_headers)
            try:
                with urllib.request.urlopen(req, timeout=4) as response:
                    return response.status, response.read(), dict(response.headers)
            except urllib.error.HTTPError as error:
                return error.code, error.read(), dict(error.headers)
        return await asyncio.to_thread(blocking)

    async def probe():
        status, body, _ = await request("/probe")
        assert status == 200
        return json.loads(body)

    def query(page):
        return urllib.parse.urlencode({key: page[key] for key in ("generation", "epoch", "ticket")})

    def headers(page):
        return {"Origin": url, **{"X-RoMuJoCo-"+key.title(): str(page[key]) for key in ("generation", "epoch", "ticket", "sid")}}

    async def status(page):
        code, body, _ = await request("/status?"+query(page))
        return code, json.loads(body) if code in (200,503) and body.startswith(b"{") else body.decode()

    async def page():
        code, body, _ = await request("/")
        assert code == 200
        match = re.search(rb'window.romujocoSession = \{generation:(\d+),epoch:(\d+),ticket:"([a-f0-9]+)"\};', body)
        assert match, "No injected page identity"
        return {"generation": int(match[1]), "epoch": int(match[2]), "ticket": match[3].decode(), "sid": "probe-"+match[3].decode()}

    async def wait_for(predicate, timeout=5):
        deadline = time.monotonic()+timeout
        while time.monotonic()<deadline:
            value = await probe()
            if predicate(value):
                return value
            await asyncio.sleep(.03)
        raise RuntimeError("Mechanics state timeout: "+str(await probe()))

    async def connect(identity):
        return await websockets.connect(url.replace("http://", "ws://")+"/state?"+query(identity)+"&sid="+identity["sid"], origin=url, max_size=2*1024*1024)

    async def first_binary(connection):
        while True:
            message = await asyncio.wait_for(connection.recv(), 3)
            if isinstance(message, bytes):
                assert message[:4] == b"MJWS" and len(message)>32
                return message

    async def healthy(identity):
        connection = await connect(identity)
        record = {"frames": 0, "last_time": 0, "roster": ""}

        async def receive():
            try:
                async for message in connection:
                    if isinstance(message, bytes):
                        assert message[:4] == b"MJWS"
                        record["frames"] += 1
                        # Official first block is physics spec + integration state.
                        tag, length = struct.unpack_from("<II", message, 12)
                        assert tag == 1 and length >= 12
                        record["last_time"] = struct.unpack_from("<d", message, 24)[0]
                        await connection.send("state_ack")
                    else:
                        record["roster"] = message
            except websockets.ConnectionClosed:
                pass
        task = asyncio.create_task(receive())
        deadline = time.monotonic()+3
        while True:
            code, state = await status(identity)
            if code == 200 and state["ready"]:
                break
            assert time.monotonic()<deadline
            await asyncio.sleep(.03)
        return connection, task, record

    def rss():
        text = pathlib.Path(f"/proc/{host_pid}/status").read_text()
        return int(re.search(r"VmRSS:\s+(\d+)", text)[1])*1024

    primary_status = (await status(browser))[1]
    identity = await page()
    connection, receiver, record = await healthy(identity)
    try:
        before = await probe()
        slow_page = await page()
        slow = await connect(slow_page)
        try:
            await first_binary(slow)
            try:
                await asyncio.wait_for(slow.recv(), .3)
                raise AssertionError("No-ACK client received a second in-flight frame")
            except asyncio.TimeoutError:
                pass
            start = time.monotonic()
            await asyncio.wait_for(slow.wait_closed(), 6)
            assert slow.close_code == 4008
            results["no_ack_close_seconds_after_initial_wait"] = time.monotonic()-start
        finally:
            await slow.close()
        assert record["frames"] > 10
        current = await probe()
        assert current["ack_timeouts"] == before["ack_timeouts"]+1 and current["in_flight"]<=4
        assert (await status(browser))[1]["acks"] > primary_status["acks"]+2
        results["browser_and_contrast_progress_with_no_ack_peer"] = {"contrast_frames": record["frames"], "status": current}

        start = await probe(); start_wall = time.monotonic()
        await asyncio.sleep(2)
        end = await probe()
        results["capture_hz"] = (end["captures"]-start["captures"])/(time.monotonic()-start_wall)
        before_stall = await probe()
        await request("/probe/stall", "POST")
        after_stall = await probe()
        captures = after_stall["captures"]-before_stall["captures"]
        wakes = after_stall["wakeups"]-before_stall["wakeups"]
        assert captures >= 5 and wakes <= captures-2, (captures,wakes)
        results["coalesced_stall_wakeup"] = {"captures":captures,"scheduled_wakes":wakes}

        duplicate = await asyncio.create_subprocess_exec(*host_command,cwd=output,stdout=asyncio.subprocess.PIPE,stderr=asyncio.subprocess.STDOUT)
        try:
            message,_ = await asyncio.wait_for(duplicate.communicate(),20)
            assert duplicate.returncode != 0 and b"listen failed" in message, message
            (output/"listen-conflict.log").write_bytes(message)
        finally:
            if duplicate.returncode is None:
                duplicate.kill(); await duplicate.wait()
        results["exclusive_listener_start_failure_clean_join"] = "PASS"

        for key, value, expected in (("Origin", "https://invalid.example", 403), ("Host", "invalid.example", 403),
                                     ("X-RoMuJoCo-Generation", "0", 409), ("X-RoMuJoCo-Epoch", "0", 409),
                                     ("X-RoMuJoCo-Sid", "other-page", 409)):
            invalid = headers(identity); invalid[key] = value
            assert (await request("/control/step", "POST", invalid))[0] == expected, key
        missing = headers(identity); del missing["Origin"]
        assert (await request("/control/step", "POST", missing))[0] == 403
        assert (await request("/control/unknown", "POST", headers(identity)))[0] == 404
        malformed=headers(identity); malformed["Content-Length"]="1"
        def bad_body():
            try:
                urllib.request.urlopen(urllib.request.Request(url+"/control/step",data=b"x",headers=malformed),timeout=3)
            except urllib.error.HTTPError as error:
                return error.code
        assert await asyncio.to_thread(bad_body) == 400
        rejected = await page()
        address=url.replace("http://","ws://")+"/state?"+query(rejected)+"&sid="+rejected["sid"]
        try:
            forbidden=await websockets.connect(address,origin="https://invalid.example")
        except InvalidStatus as error:
            assert error.response.status_code == 403
        else:
            await forbidden.close(); raise AssertionError("Wrong WS Origin accepted")
        for tail in ("offset_bytes=-1&size_bytes=1", "offset_bytes=184467440737095516160&size_bytes=1", "offset_bytes=0&size_bytes=0"):
            assert (await request("/model?"+query(identity)+"&"+tail))[0] == 400
        assert (await request("/%2e%2e/etc/passwd"))[0] == 404
        assert (await request("/ui"))[0] == 404
        _, _, mime = await request("/romujoco-web.json")
        assert mime["Cross-Origin-Opener-Policy"] == "same-origin" and mime["Cross-Origin-Embedder-Policy"] == "require-corp"
        assert "Access-Control-Allow-Origin" not in mime
        await connection.send("request_control")
        await asyncio.sleep(.05)
        assert "role=spectator" in record["roster"]
        results["host_origin_epoch_sid_chunks_allowlist_spectator"] = "PASS"

        invalid_page = await page()
        invalid = await connect(invalid_page)
        await first_binary(invalid)
        await invalid.send(b"wrong protocol type")
        await asyncio.wait_for(invalid.wait_closed(), 2)
        assert invalid.close_code == 1003
        large_page = await page()
        large = await connect(large_page)
        await first_binary(large)
        await large.send("x"*2048)
        await asyncio.wait_for(large.wait_closed(), 2)
        # Fixed uWS refusePayloadLength calls forceClose/us_socket_close without
        # a WS close frame; the peer observes 1006, not a graceful 1009 frame.
        assert large.close_code == 1006, (large.close_code,large.close_reason)
        results["wrong_type_and_oversize_messages"] = "PASS"
        extras=[]
        try:
            for _ in range(2):
                extra=await connect(await page()); extras.append(extra); await first_binary(extra)
            assert (await probe())["clients"] == 4
            overflow=await connect(await page())
            await asyncio.wait_for(overflow.wait_closed(),2)
            assert overflow.close_code == 4008 and (await probe())["clients"] == 4
        finally:
            for extra in extras:
                await extra.close()
        await wait_for(lambda x: x["clients"] == 2)
        results["four_connection_cap"] = "PASS"

        await request("/probe/claim/pause", "POST")
        baseline = await probe()
        for intent in ("run", "pause"):
            assert (await request("/control/"+intent,"POST",headers(identity)))[0] == 202
        await request("/probe/claim/resume", "POST")
        await asyncio.sleep(.15)
        latest = await probe()
        assert latest["paused"] and latest["time"] == baseline["time"], "Run/Pause became a FIFO instead of latest-wins"
        await request("/probe/claim/pause", "POST")
        for intent in ("pause", "run"):
            assert (await request("/control/"+intent,"POST",headers(identity)))[0] == 202
        await request("/probe/claim/resume", "POST")
        await wait_for(lambda x: not x["paused"] and x["time"]>baseline["time"])
        assert (await request("/control/pause","POST",headers(identity)))[0] == 202
        await wait_for(lambda x: x["paused"])
        results["run_pause_single_latest_slot_both_orders"] = "PASS"

        # Freeze only the application's claim boundary. Publication and all I/O
        # continue, making queue-full/cancellation deterministic without mocks.
        await request("/probe/claim/pause", "POST")
        baseline = await probe()
        for event in ("reset", "step", "step"):
            assert (await request("/control/"+event,"POST",headers(identity)))[0] == 202
        for intent in ("run", "pause", "run"):
            assert (await request("/control/"+intent,"POST",headers(identity)))[0] == 202
        await request("/probe/claim/resume", "POST")
        ordered = await wait_for(lambda x: x["executed"] == baseline["executed"]+3 and x["queue"] == 0)
        assert abs(ordered["time"]-2*ordered["timestep"])<1e-9 and ordered["paused"], ordered
        results["fifo_reset_step_step_and_latest_run"] = ordered

        await request("/probe/claim/pause", "POST")
        for _ in range(30):
            assert (await request("/control/step","POST",headers(identity)))[0] == 202
        for event in ("reset", "step"):
            assert (await request("/control/"+event,"POST",headers(browser)))[0] == 202
        assert (await request("/control/step","POST",headers(identity)))[0] == 429
        assert (await probe())["queue"] == 32
        await connection.close(); await receiver
        assert (await status(identity))[0] == 409
        assert (await request("/control/step","POST",headers(identity)))[0] == 409
        remaining = await wait_for(lambda x: x["queue"] == 2)
        await request("/probe/claim/resume", "POST")
        cancelled = await wait_for(lambda x: x["queue"] == 0 and x["executed"] == remaining["executed"]+2)
        assert abs(cancelled["time"]-cancelled["timestep"])<1e-9 and cancelled["paused"]
        assert (await status(browser))[1]["epoch"] == browser["epoch"]
        results["queue_32_full_owner_cancel_other_owner_retained"] = cancelled

        replacement = await page()
        connection, receiver, record = await healthy(replacement)
        assert replacement["epoch"] != identity["epoch"] and replacement["generation"] == identity["generation"]
        assert (await probe())["crc32"] == before["crc32"]
        results["single_client_reconnect_keeps_other_epoch_and_model"] = "PASS"

        # The big compiled model is shared. Slow HTTP readers hold only views;
        # tryEnd/onWritable/abort, transfer cap and RSS are all observed live.
        assert before["model_bytes"]>64*1024*1024, "Run this mechanics test on fixed G1"
        initial_rss = rss()
        readers = []
        try:
            parsed = urllib.parse.urlparse(url)
            for _ in range(24):
                reader = socket.socket(); reader.settimeout(3); reader.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,1024)
                reader.connect((parsed.hostname,parsed.port))
                reader.sendall(("GET /model?"+query(replacement)+" HTTP/1.1\r\nHost: "+parsed.netloc+"\r\n\r\n").encode())
                readers.append(reader)
            full = await wait_for(lambda x: x["transfers"] == 24)
            peak_rss = rss()
            assert (await request("/model?"+query(replacement)))[0] == 503
            assert peak_rss-initial_rss < before["model_bytes"]//2, (initial_rss,peak_rss,before["model_bytes"])
            await asyncio.sleep(.3)
            assert (await status(browser))[1]["acks"] > primary_status["acks"]
            results["24_shared_large_model_transfers"] = {"before_rss":initial_rss,"peak_rss":peak_rss,"status":full}
        finally:
            for reader in readers:
                reader.close()
        await wait_for(lambda x: x["transfers"] == 0)
        results["http_abort_reclaims_all_transfers"] = "PASS"

        deadline_reader=socket.socket(); deadline_reader.settimeout(3); deadline_reader.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,1024)
        try:
            deadline_reader.connect((parsed.hostname,parsed.port))
            deadline_reader.sendall(("GET /model?"+query(replacement)+" HTTP/1.1\r\nHost: "+parsed.netloc+"\r\n\r\n").encode())
            observed=await wait_for(lambda x: x["transfers"] == 1)
            start=time.monotonic()
            expired=await wait_for(lambda x: x["transfers"] == 0 and x["http_aborts"] == observed["http_aborts"]+1,timeout=14)
            elapsed=time.monotonic()-start
            # Upstream HTTP_TIMEOUT_S=10 uses a four-second timeout sweep.
            assert 7 <= elapsed <= 14 and expired["http_timeouts"] == observed["http_timeouts"]
            results["native_http_idle_deadline"] = {"seconds":elapsed,"status":expired}
        finally:
            deadline_reader.close()

        # A progressing 1 MiB/s reader keeps the native idle timer refreshed but
        # must still be closed by the independent 30-second total deadline.
        progressive=socket.socket(); progressive.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,128*1024)
        progressive.connect((parsed.hostname,parsed.port))
        progressive.sendall(("GET /model?"+query(replacement)+" HTTP/1.1\r\nHost: "+parsed.netloc+"\r\n\r\n").encode())
        progressive.setblocking(False)
        progress={"bytes":0}
        async def read_slowly():
            while True:
                data=await asyncio.get_running_loop().sock_recv(progressive,65536)
                if not data:
                    return
                progress["bytes"]+=len(data)
                await asyncio.sleep(len(data)/(1024*1024))
        reader=asyncio.create_task(read_slowly())
        try:
            observed=await wait_for(lambda x: x["transfers"] == 1)
            start=time.monotonic()
            await asyncio.sleep(29.5)
            expired=await wait_for(lambda x: x["transfers"] == 0 and x["http_timeouts"] == observed["http_timeouts"]+1,timeout=3)
            elapsed=time.monotonic()-start
            assert 29 <= elapsed <= 33 and 10*1024*1024 < progress["bytes"] < before["model_bytes"]
            assert expired["http_writable"] > observed["http_writable"]
            results["progressing_http_30_second_total_deadline"]={"seconds":elapsed,"bytes_read":progress["bytes"],"status":expired}
        finally:
            reader.cancel(); await asyncio.gather(reader,return_exceptions=True); progressive.close()

        async def browser_ready(expected_generation):
            deadline = time.monotonic()+60
            while time.monotonic()<deadline:
                try:
                    response = await browser_call("Runtime.evaluate", {"expression":"window.romujocoSession && window.Module && Module.session_id ? ({...romujocoSession,sid:Module.session_id}) : null", "returnByValue":True})
                    identity = response.get("result",{}).get("value")
                    if identity and identity["generation"] == expected_generation:
                        code, state = await status(identity)
                        if code == 200 and state["ready"]:
                            return identity
                except RuntimeError:
                    pass  # Execution context can be replaced during real reload.
                await asyncio.sleep(.1)
            raise RuntimeError("Official browser did not recover model generation")

        # Queue unclaimed work and start an actual slow model transfer before
        # invalidating. The new generation intentionally retains the same CRC.
        await request("/probe/claim/pause", "POST")
        baseline = await probe()
        for _ in range(5):
            assert (await request("/control/step","POST",headers(replacement)))[0] == 202
        assert (await request("/control/reset","POST",headers(browser)))[0] == 202
        parsed = urllib.parse.urlparse(url)
        old_http = socket.socket(); old_http.settimeout(3); old_http.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,1024)
        old_http.connect((parsed.hostname,parsed.port))
        old_http.sendall(("GET /model?"+query(replacement)+" HTTP/1.1\r\nHost: "+parsed.netloc+"\r\n\r\n").encode())
        await wait_for(lambda x: x["transfers"] == 1)
        await request("/probe/rebuild/same", "POST")
        rebuilt = await wait_for(lambda x: x["generation"] == baseline["generation"]+1 and x["available"], timeout=15)
        await asyncio.wait_for(connection.wait_closed(), 3); await receiver
        old_http.close()
        assert connection.close_code == 4001 and rebuilt["transfers"] == 0 and rebuilt["queue"] == 0
        assert rebuilt["crc32"] == baseline["crc32"] and rebuilt["executed"] == baseline["executed"]
        assert (await request("/model?"+query(replacement)))[0] == 409
        assert (await request("/control/step","POST",headers(replacement)))[0] == 409
        browser = await browser_ready(rebuilt["generation"])
        replacement = await page()
        connection, receiver, record = await healthy(replacement)
        results["same_crc_new_generation_closes_http_ws_cancels_queue_browser_reload"] = rebuilt

        # A genuine native embedding failure on the private model copy leaves
        # no old bootstrap or publication. Existing local physics keeps running.
        await request("/probe/claim/resume", "POST")
        assert (await request("/control/run","POST",headers(replacement)))[0] == 202
        await wait_for(lambda x: not x["paused"])
        await request("/probe/claim/pause", "POST")
        baseline = await probe()
        for _ in range(3):
            assert (await request("/control/step","POST",headers(replacement)))[0] == 202
        await request("/probe/rebuild/fail", "POST")
        failed = await wait_for(lambda x: x["generation"] == baseline["generation"]+1 and not x["available"] and not x["rebuilding"] and x["model_bytes"] == 0,timeout=15)
        await connection.wait_closed(); await receiver
        unavailable_page = await page()
        code, diagnostic = await status(unavailable_page)
        assert code == 503 and diagnostic["diagnostic"] and "fixed fixture" not in diagnostic["diagnostic"], diagnostic
        assert (await request("/control/step","POST",headers(unavailable_page)))[0] == 503
        assert (await request("/model?"+query(unavailable_page)))[0] == 503
        await asyncio.sleep(.15)
        still_local = await probe()
        assert still_local["time"]>failed["time"] and still_local["executed"]==baseline["executed"] and still_local["queue"] == 0
        results["native_asset_failure_no_fallback_local_physics_continues"] = {"status":still_local,"diagnostic":diagnostic}
        await request("/probe/rebuild/retry", "POST")
        recovered = await wait_for(lambda x: x["generation"] == failed["generation"]+1 and x["available"],timeout=15)
        assert recovered["crc32"] == rebuilt["crc32"], "Failure changed the authoritative model"
        browser = await browser_ready(recovered["generation"])
        replacement = await page()
        connection, receiver, record = await healthy(replacement)
        await request("/probe/claim/resume", "POST")
        assert (await request("/control/pause","POST",headers(replacement)))[0] == 202
        await wait_for(lambda x: x["paused"])
        results["retry_after_failure_browser_recovered"] = recovered
        (output/"mechanics.json").write_text(json.dumps(results,indent=2)+"\n")
        return results
    finally:
        (output/"mechanics-partial.json").write_text(json.dumps(results,indent=2)+"\n")
        await connection.close()
        await receiver
        await request("/probe/claim/resume", "POST")
