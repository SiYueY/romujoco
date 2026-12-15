"""Analyze actual owned translation units; warnings are errors, never vendored TUs."""
import argparse
import concurrent.futures
import json
import pathlib
import re
import subprocess


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--build", type=pathlib.Path, required=True)
    p.add_argument("--tidy", required=True)
    p.add_argument("--jobs", type=int, default=4)
    args = p.parse_args()
    source = pathlib.Path(__file__).resolve().parent.parent
    build = args.build.resolve()
    entries = json.loads((build / "compile_commands.json").read_text())
    dirs = {"src", "tools", "example", "tests"}
    units = set()
    for entry in entries:
        path = pathlib.Path(entry["file"]).resolve()
        if path.is_relative_to(source) and path.relative_to(source).parts[0] in dirs:
            units.add(path)
    if not units:
        raise RuntimeError("No owned compile units found")
    header_filter = "^" + re.escape(str(source)) + "/(include/romujoco|src|tools|example|tests)/"

    independent = {source / name for name in (
        "example/quick_start/main.cpp", "tests/downstream/main.cpp",
        "tests/downstream/version_mismatch.cpp", "tests/glfw_baseline.cpp")}
    # Full test builds must not silently omit a new owned translation unit.
    if "BUILD_TESTING:BOOL=ON" in (build / "CMakeCache.txt").read_text():
        expected = {p for directory in dirs for p in (source / directory).rglob("*.cpp")}
        missing = expected - units - independent
        if missing:
            raise RuntimeError(f"Unclassified owned compile units: {sorted(map(str, missing))}")

    def analyze(path):
        command = [args.tidy, "-p", str(build), "--warnings-as-errors=*",
                   "--header-filter=" + header_filter, str(path)]
        if path not in units:
            command += ["--", "-std=c++20", "-I" + str(source / "include"),
                        "-I" + str(source / "third_party/mujoco/include")]
        result = subprocess.run(command, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True)
        return path, result

    errors = 0
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
        for path, result in pool.map(analyze, sorted(units | independent)):
            print(f"=== {path.relative_to(source)} exit={result.returncode}", flush=True)
            if result.returncode:
                print(result.stdout, flush=True)
                errors += 1
    print(f"{len(units)} build units + {len(independent - units)} independent units; {errors} failed", flush=True)
    return int(errors != 0)


if __name__ == "__main__":
    raise SystemExit(main())
