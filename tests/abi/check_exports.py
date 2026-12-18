"""Compare the installed or build SDK's exact GNU ELF public symbol allowlists."""
import pathlib
import subprocess
import sys

root = pathlib.Path(sys.argv[1])
for name in ("romujoco", "romujoco_viewer"):
    output = subprocess.check_output(
        ["nm", "-D", "-g", "--defined-only", "-P", root / f"lib{name}.so"], text=True
    )
    actual = {line.split()[0] for line in output.splitlines() if line.strip()}
    expected = set(pathlib.Path(__file__).with_name(f"{name}.symbols").read_text().splitlines())
    if actual != expected:
        raise SystemExit(f"{name}: unexpected={sorted(actual - expected)}, missing={sorted(expected - actual)}")
    print(f"{name}: {len(actual)} exact ELF symbols PASS")
