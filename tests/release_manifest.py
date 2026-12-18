"""Generate an immutable candidate SDK manifest from the actual build and archive."""
import argparse
import hashlib
import json
import pathlib
import platform
import shlex
import subprocess
import tarfile

def sha(data):
    return hashlib.sha256(data).hexdigest()

def command(args, **kwargs):
    return subprocess.check_output(args, text=True, **kwargs).strip()

def compile_identity(entry):
    args = shlex.split(entry["command"])
    compiler, flags = args[0], []
    it = iter(args[1:])
    for arg in it:
        if arg == "-o":
            next(it)
        elif arg != "-c" and arg != entry["file"]:
            flags.append(arg)
    macros = command([compiler, *flags, "-dM", "-E", "-x", "c++", "-"],
                     input="#include <string>\n", cwd=entry["directory"])
    defines = dict((x.split(maxsplit=2)[1], x.split(maxsplit=2)[2])
                   for x in macros.splitlines() if len(x.split(maxsplit=2)) == 3)
    return {"compiler": command([compiler, "--version"]).splitlines()[0],
            "target": command([compiler, "-dumpmachine"]),
            "flags": flags,
            "stdlib": {k: defines[k] for k in ("_GLIBCXX_USE_CXX11_ABI", "__GLIBCXX__", "__cplusplus")}}

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", required=True, type=pathlib.Path)
    parser.add_argument("--archive", required=True, type=pathlib.Path)
    parser.add_argument("--output", required=True, type=pathlib.Path)
    args = parser.parse_args()
    source = pathlib.Path(__file__).resolve().parent.parent
    def git(path, *args):
        return command(["git", "-C", path, *args])
    if git(source, "status", "--porcelain"):
        raise SystemExit("Release manifest requires a clean source checkout")
    cache = (args.build / "CMakeCache.txt").read_text()
    if "CMAKE_BUILD_TYPE:STRING=Release" not in cache:
        raise SystemExit("Only Release is distributable")
    identity_path = args.build / "build-identity.txt"
    if not identity_path.is_file():
        raise SystemExit("Missing completed build identity; use a clean isolated configure/build")
    identity = {}
    payload = []
    for line in identity_path.read_text().splitlines():
        key, value = line.split("=", 1)
        if key == "file":
            digest, path = value.split(" ", 1)
            file = pathlib.Path(path)
            if not file.is_file() or sha(file.read_bytes()) != digest:
                raise SystemExit(f"Build payload identity mismatch: {path}")
            payload.append({"name": file.name, "sha256": digest})
        else:
            identity[key] = value
    head = git(source, "rev-parse", "HEAD")
    if (identity.get("clean") != "true" or identity.get("source_head") != head
            or identity.get("configure_head") != head or len(payload) != 10):
        raise SystemExit("Build identity does not match clean release source")
    for dep in ("third_party/mujoco", "third_party/uWebSockets", "third_party/uWebSockets/uSockets"):
        if identity.get(dep) != git(source / dep, "rev-parse", "HEAD"):
            raise SystemExit(f"Build dependency identity mismatch: {dep}")
    commands = json.loads((args.build / "compile_commands.json").read_text())
    def unit(suffix):
        return next(x for x in commands if x["file"] == str(source / suffix))
    identities = {"core": compile_identity(unit("src/simulation.cpp")),
                  "viewer": compile_identity(unit("src/viewer/simulate_viewer.cpp"))}
    if identities["core"]["stdlib"] != identities["viewer"]["stdlib"]:
        raise SystemExit("Core/Viewer standard library ABI mismatch")
    if identities["core"]["stdlib"]["__cplusplus"] != "202002L":
        raise SystemExit("Expected actual C++20 compile mode")
    entries = []
    with tarfile.open(args.archive, "r:gz") as archive:
        for member in sorted(archive.getmembers(), key=lambda m: m.name):
            if member.isdir():
                continue
            item = {"path": member.name}
            if member.isfile():
                item.update(type="file", size=member.size, sha256=sha(archive.extractfile(member).read()))
            elif member.issym():
                item.update(type="symlink", target=member.linkname)
            else:
                raise SystemExit(f"Unexpected archive member type: {member.name}")
            entries.append(item)
    if len({x["path"] for x in entries}) != len(entries):
        raise SystemExit("Duplicate archive member")
    manifest = {
        "package": "romujoco", "version": "3.17.0", "platform": f"linux-{platform.machine()}",
        "source_head": git(source, "rev-parse", "HEAD"),
        "engine": {"mujoco": git(source / "third_party/mujoco", "rev-parse", "HEAD")},
        "transport": {
            "uWebSockets": git(source / "third_party/uWebSockets", "rev-parse", "HEAD"),
            "uSockets": git(source / "third_party/uWebSockets/uSockets", "rev-parse", "HEAD")},
        "compiler": identities["core"]["compiler"], "architecture": platform.machine(),
        "cxx_standard": "c++20", "build_type": "Release", "stdlib_abi": identities["core"]["stdlib"],
        "compile_identity": identities,
        "build_payload": payload,
        "archive": {"name": args.archive.name, "sha256": sha(args.archive.read_bytes())},
        "files": entries,
    }
    with args.output.open("x") as out:
        json.dump(manifest, out, indent=2)
        out.write("\n")
    print(f"{len(entries)} files/symlinks, {manifest['stdlib_abi']}, HEAD {manifest['source_head']}")
if __name__ == "__main__":
    main()
