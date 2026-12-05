"""Observe the formal SDK's actual 24-page capacity and 120s unused-ticket expiry."""
import argparse
import asyncio
import json
import pathlib
import tempfile
import time

from web_test_driver import WebTestHost


async def exercise(args):
    if args.output.exists():
        args.output = pathlib.Path(tempfile.mkdtemp(prefix=args.output.name + "-", dir=args.output.parent))
    else:
        args.output.mkdir(parents=True)
    with WebTestHost(args.host, args.model, args.assets, args.output) as host:
        first = host.page()
        for _ in range(23):
            host.page()
        assert host.get("/")[0] == 503
        assert host.get("/status?" + host.query(first))[0] == 200
        start = time.monotonic()
        print("Observed 24-page limit; waiting for real unused-ticket expiry", flush=True)
        await asyncio.sleep(121)
        assert host.get("/status?" + host.query(first))[0] == 409
        renewed = host.page()
        assert renewed["epoch"] != first["epoch"] and renewed["generation"] == first["generation"]
        assert host.command("status")["time"] == 0
        assert host.command("stop")["state"] == 3 and host.process.wait(timeout=5) == 0
        evidence = {"page_limit": 24, "expired_http": 409, "waited_seconds": time.monotonic() - start,
                    "old_epoch": first["epoch"], "new_epoch": renewed["epoch"], "no_implicit_physics": True}
        (args.output / "result.json").write_text(json.dumps(evidence, indent=2) + "\n")
        print("Formal page capacity/real 120s expiry/recovery PASS", evidence)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for name in ("host", "model", "assets", "output"):
        parser.add_argument("--" + name, type=pathlib.Path, required=True)
    asyncio.run(exercise(parser.parse_args()))
