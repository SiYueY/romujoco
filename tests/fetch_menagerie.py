"""Fetch/verify fixed V1 robot fixtures; Python is test tooling only."""
import argparse
import concurrent.futures
import hashlib
import json
import pathlib
import shutil
import urllib.request


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=pathlib.Path, required=True)
    parser.add_argument("--cache", type=pathlib.Path)
    parser.add_argument("--manifest", type=pathlib.Path,
                        default=pathlib.Path(__file__).parent / "fixtures/menagerie.json")
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text())

    def matches(path, record):
        if not path.is_file():
            return False
        data = path.read_bytes()
        blob = hashlib.sha1(b"blob " + str(len(data)).encode() + b"\0" + data).hexdigest()
        return blob == record["git_blob"] and hashlib.sha256(data).hexdigest() == record["sha256"]

    def fetch(record):
        relative = pathlib.PurePosixPath(record["path"])
        if relative.is_absolute() or ".." in relative.parts:
            raise ValueError("Invalid fixture manifest path")
        destination = args.output / relative
        if destination.exists():
            if not matches(destination, record):
                raise ValueError(f"Existing fixture differs; preserving it: {destination}")
            return
        destination.parent.mkdir(parents=True, exist_ok=True)
        cached = args.cache / relative if args.cache else None
        if cached and matches(cached, record):
            shutil.copyfile(cached, destination)
        else:
            url = (manifest["repository"].replace("https://github.com/", "https://raw.githubusercontent.com/") + "/"
                   + manifest["commit"] + "/" + record["path"])
            data = urllib.request.urlopen(url, timeout=60).read()
            if hashlib.sha256(data).hexdigest() != record["sha256"]:
                raise ValueError(f"Downloaded fixture hash mismatch: {relative}")
            # Exclusive creation preserves files another process may have added.
            with destination.open("xb") as stream:
                stream.write(data)
        if not matches(destination, record):
            raise ValueError(f"Fixture verification failed: {relative}")

    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
        list(pool.map(fetch, manifest["files"]))
    print(f"Verified {len(manifest['files'])} files at {manifest['commit']}")


if __name__ == "__main__":
    main()
