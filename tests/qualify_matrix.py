"""Run the fixed V1 Linux feature matrix; preserve every real command/result."""
import argparse
import json
import os
import pathlib
import subprocess
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=pathlib.Path, required=True,
                        help="New empty output root; existing runs are never overwritten")
    parser.add_argument("--wheel", type=pathlib.Path, required=True)
    parser.add_argument("--fixtures", type=pathlib.Path, required=True)
    parser.add_argument("--cache-build", type=pathlib.Path, required=True)
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    source = pathlib.Path(__file__).resolve().parent.parent
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    fixtures = args.fixtures.resolve()
    cache = args.cache_build.resolve()
    wheel = args.wheel.resolve()
    environment = dict(os.environ, LIBGL_ALWAYS_SOFTWARE="1", LP_NUM_THREADS="2")
    results = {"source_head": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=source, text=True).strip(),
               "release_gate": "NOT_EVALUATED: matrix results are evidence, not final release qualification",
               "upstream_diagnostics": {
                   "policy": "Known independently reproduced MuJoCo defects are non-gating; retain original FAIL evidence",
                   "known_issues": ["U-01", "U-02", "U-03"],
               },
               "configurations": {}}

    def save():
        (output / "results.json").write_text(json.dumps(results, indent=2) + "\n")

    def run(command, log):
        print("RUN", log.relative_to(output), flush=True)
        begin = time.monotonic()
        with log.open("w") as stream:
            stream.write(json.dumps([str(item) for item in command]) + "\n")
            stream.flush()
            completed = subprocess.run(command, cwd=source, env=environment, stdout=stream, stderr=subprocess.STDOUT)
        result = {"exit": completed.returncode, "seconds": time.monotonic() - begin,
                  "log": str(log.relative_to(output))}
        print("RESULT", result, flush=True)
        return result

    for fixture in ("menagerie", "bcr", "ebim"):
        result = run(["/usr/bin/python3", source / "tests/fetch_menagerie.py", "--manifest",
                      source / f"tests/fixtures/{fixture}.json", "--output", fixtures / fixture],
                     output / f"verify-{fixture}.log")
        if result["exit"]:
            results["fixture_failure"] = result
            save()
            return 1
    dependencies = ("lodepng", "marchingcubecpp", "qhull", "tinyxml2", "tinyobjloader", "ccd", "miniz")
    cached_sources = []
    for dependency in dependencies:
        directory = cache / "_deps" / f"{dependency}-src"
        if not directory.is_dir():
            raise ValueError(f"Missing verified dependency source cache: {directory}")
        cached_sources.append(f"-DFETCHCONTENT_SOURCE_DIR_{dependency.upper()}={directory}")
    # (Native, Web, Camera, LiDAR): separate build/install trees for every row.
    modes = {"core": (False, False, False, True), "lidar-off": (False, False, False, False),
             "native": (True, False, False, True), "web": (False, True, False, True),
             "camera": (False, False, True, True), "full": (True, True, True, True)}
    for mode, enabled in modes.items():
        for configuration in ("Debug", "Release"):
            name = f"{mode}-{configuration.lower()}"
            build = output / name
            build.mkdir()
            stages = results["configurations"][name] = {}
            command = ["cmake", "-S", source, "-B", build, f"-DCMAKE_BUILD_TYPE={configuration}",
                       "-DBUILD_TESTING=ON", "-DROMUJOCO_BUILD_W0_TESTS=OFF", "-DROMUJOCO_BUILD_EXAMPLES=ON",
                       "-DROMUJOCO_BUILD_MODEL_TOOLS=ON", f"-DROMUJOCO_WEB_WHEEL={wheel}",
                       "-DPython3_EXECUTABLE=/usr/bin/python3", f"-DROMUJOCO_MENAGERIE_DIRECTORY={fixtures / 'menagerie'}",
                       f"-DROMUJOCO_BCR_DIRECTORY={fixtures / 'bcr'}", f"-DROMUJOCO_EBIM_DIRECTORY={fixtures / 'ebim'}"]
            command += [f"-DROMUJOCO_BUILD_{feature}={'ON' if value else 'OFF'}" for feature, value in
                        zip(("NATIVE_VIEWER", "WEB_VIEWER", "CAMERA_CAPTURE", "LIDAR"), enabled)]
            command += cached_sources
            stages["configure"] = run(command, build / "configure.log")
            save()
            if stages["configure"]["exit"]:
                continue
            stages["build"] = run(["cmake", "--build", build, "--parallel", str(args.jobs)], build / "build.log")
            save()
            if stages["build"]["exit"]:
                continue
            stages["ctest"] = run(["ctest", "--test-dir", build, "--output-on-failure"], build / "ctest.log")
            save()
            # A failing test does not prevent independent install/consumer checks.
            stages["sdk"] = run(["cmake", f"-DROMUJOCO_BUILD={build}", f"-DOUTPUT_ROOT={build / 'sdk'}",
                                 f"-DEXPECT_VIEWER={'ON' if any(enabled[:3]) else 'OFF'}",
                                 f"-DG1_MODEL={fixtures / 'menagerie/unitree_g1/scene.xml'}",
                                 "-P", source / "tests/sdk_qualification.cmake"], build / "sdk.log")
            save()
    return int(any(stage["exit"] for row in results["configurations"].values() for stage in row.values()))


if __name__ == "__main__":
    raise SystemExit(main())
