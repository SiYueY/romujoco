"""Run the fixed Linux Debug/Release qualification; preserve every real command/result."""
import argparse
import json
import os
import pathlib
import subprocess
import sys
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=pathlib.Path, required=True,
                        help="New empty output root; existing runs are never overwritten")
    parser.add_argument("--wheel", type=pathlib.Path, required=True)
    parser.add_argument("--fixtures", type=pathlib.Path, required=True)
    parser.add_argument("--cache-build", type=pathlib.Path, required=True)
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--mfr3duo", type=pathlib.Path, required=True,
                        help="Fixed MFR3Duo entry for Group and camera integration qualification")
    args = parser.parse_args()
    source = pathlib.Path(__file__).resolve().parent.parent
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    fixtures = args.fixtures.resolve()
    cache = args.cache_build.resolve()
    wheel = args.wheel.resolve()
    if not args.mfr3duo.is_file():
        raise ValueError("Full qualification requires a real MFR3Duo model")
    environment = dict(os.environ, LIBGL_ALWAYS_SOFTWARE="1", LP_NUM_THREADS="2")
    results = {"source_head": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=source, text=True).strip(),
               "release_gate": "NOT_EVALUATED: test results are evidence, not final release qualification",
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
        result = run([sys.executable, source / "tests/fetch_menagerie.py", "--manifest",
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
    for configuration in ("Debug", "Release"):
        build = output / configuration.lower()
        build.mkdir()
        stages = results["configurations"][configuration.lower()] = {}
        command = ["cmake", "-S", source, "-B", build, f"-DCMAKE_BUILD_TYPE={configuration}",
                   "-DBUILD_TESTING=ON", f"-DROMUJOCO_WEB_WHEEL={wheel}",
                   f"-DPython3_EXECUTABLE={sys.executable}",
                   f"-DROMUJOCO_MENAGERIE_DIRECTORY={fixtures / 'menagerie'}",
                   f"-DROMUJOCO_BCR_DIRECTORY={fixtures / 'bcr'}",
                   f"-DROMUJOCO_EBIM_DIRECTORY={fixtures / 'ebim'}"] + cached_sources
        if args.mfr3duo:
            command.append(f"-DROMUJOCO_MFR3DUO_MODEL={args.mfr3duo.resolve()}")
        stages["configure"] = run(command, build / "configure.log")
        save()
        if stages["configure"]["exit"]:
            continue
        stages["build"] = run(["cmake", "--build", build, "--parallel", str(args.jobs)], build / "build.log")
        save()
        if stages["build"]["exit"]:
            continue
        inventory = json.loads(subprocess.check_output(
            ["ctest", "--test-dir", str(build), "--show-only=json-v1"], text=True))
        (build / "test-inventory.json").write_text(json.dumps(inventory, indent=2))
        names = {test["name"] for test in inventory["tests"]}
        required = {"group_robot_fr3", "group_robot_g1", "group_robot_duo", "abi_contract",
                    "abi_exports", "span_contract", "header_negative", "native_web", "native_ui",
                    "model_run_headless", "model_run_browser", "mixed_consumer"}
        if not required <= names:
            raise RuntimeError(f"Missing required qualification tests: {required - names}")
        stages["ctest"] = run(["ctest", "--test-dir", build, "--output-on-failure"], build / "ctest.log")
        save()
        if configuration == "Release":
            stages["sdk"] = run(["cmake", f"-DROMUJOCO_BUILD={build}", f"-DOUTPUT_ROOT={build / 'sdk'}",
                                 f"-DG1_MODEL={fixtures / 'menagerie/unitree_g1/scene.xml'}",
                                 "-P", source / "tests/sdk_qualification.cmake"], build / "sdk.log")
            save()
    return int(any(stage["exit"] for row in results["configurations"].values() for stage in row.values()))


if __name__ == "__main__":
    raise SystemExit(main())
