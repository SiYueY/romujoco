"""Exercise actual CLI processes and native parser/compiler diagnostics."""
import pathlib
import subprocess
import sys
import tempfile

tool, fixtures, loader = map(pathlib.Path, sys.argv[1:4])


def run(*args, success=True):
    result = subprocess.run([str(tool), *map(str, args)], capture_output=True, text=True)
    assert (result.returncode == 0) == success, (args, result.returncode, result.stdout, result.stderr)
    if not success:
        assert result.stderr, args
    return result


with tempfile.TemporaryDirectory(prefix="romujoco-cli-") as temporary:
    directory = pathlib.Path(temporary)
    subprocess.run([str(loader), str(directory)], check=True, capture_output=True)
    for filename in ("embedded.mjb", "archive.mjz", "archive.zip", "model.urdf"):
        run("inspect", directory / filename)
        run("validate", directory / filename)
    for filename in ("invalid.xml", "compile.xml", "missing.xml", "invalid.urdf",
                     "invalid.mjb", "invalid.mjz", "invalid.zip", "absent.xml", "reference.mjb"):
        run("validate", directory / filename, success=False)
    warning = run("validate", directory / "warning.xml")
    assert "warning:" in warning.stderr and "not rigid" in warning.stderr, warning
    package = directory / "package.xml"
    package.write_text('<mujoco><asset><mesh name="missing" file="package://robot/mesh.stl"/></asset></mujoco>')
    assert "unresolved package://" in run("validate", package, success=False).stderr
    outside = directory / "outside.xml"
    outside.write_text('<mujoco><compiler angle="radian"/><worldbody><body><joint name="outside" '
                       'type="slide" range="1 2" limited="true"/><geom size=".1"/></body></worldbody></mujoco>')
    assert '"outside" default qpos0' in run("validate", outside, success=False).stderr
    # Inspection remains useful for a compiled model that fails the extra default check.
    run("inspect", outside)
    keyed = directory / "keyed.xml"
    keyed.write_text('<mujoco><worldbody><body><joint name="slide" type="slide" range="1 2" '
                     'limited="true"/><geom size=".1"/></body></worldbody>'
                     '<keyframe><key name="home" qpos="1.5"/><key name="bad" qpos="0"/></keyframe></mujoco>')
    assert "--keyframe home" in run("validate", keyed, success=False).stderr
    run("validate", keyed, "--keyframe", "home")
    assert "Unknown keyframe" in run("validate", keyed, "--keyframe", "absent", success=False).stderr
    run("validate", keyed, "--keyframe", "bad", success=False)
    ball = directory / "ball.xml"
    ball.write_text('<mujoco><compiler angle="radian"/><worldbody><body><joint type="ball" '
                    'range="0 .2" limited="true"/><geom size=".1"/></body></worldbody></mujoco>')
    run("validate", ball)  # Scalar default check must not be applied to quaternions.
    empty = directory / "empty.xml"
    empty.write_text('<mujoco/>')
    assert "nq=0 nv=0 nu=0" in run("inspect", empty).stdout
    run("validate", empty)

layout = run("inspect", fixtures / "joint_actuator.xml").stdout
for expected in ('name="free" body=1 type=free qpos_adr=0 qpos_num=7 dof_adr=0 dof_num=6',
                 'name="ball" body=2 type=ball qpos_adr=7 qpos_num=4 dof_adr=6 dof_num=3',
                 'name="passive" ctrl_adr=0 ctrl_num=0',
                 'name="orientation" ctrl_adr=1 ctrl_num=3',
                 'name="pid" ctrl_adr=5 ctrl_num=3'):
    assert expected in layout, (expected, layout)
observation = run("inspect", fixtures / "observation.xml").stdout
assert 'name="position" type=' in observation and 'adr=1 dim=3' in observation
assert 'camera id=0 name="camera" body=1' in observation
run("validate", fixtures / "slide.xml")
run(success=False)
run("invalid", fixtures / "slide.xml", success=False)
run("inspect", fixtures / "slide.xml", "extra", success=False)
print("CLI native layouts, resources, XML/URDF/MJB/MJZ, warnings and failure exits PASS")
