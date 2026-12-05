"""Native conversion matrix, hermetic assets and no-overwrite transactions."""
import pathlib
import struct
import subprocess
import sys
import tempfile
import zlib

tool, loader = map(pathlib.Path, sys.argv[1:3])


def run(*args, success=True):
    result = subprocess.run([str(tool), *map(str, args)], capture_output=True, text=True)
    assert (result.returncode == 0) == success, (args, result.returncode, result.stdout, result.stderr)
    if not success:
        assert result.stderr
    return result


def png(path):
    def chunk(kind, data):
        return struct.pack('>I', len(data)) + kind + data + struct.pack('>I', zlib.crc32(kind + data))
    path.write_bytes(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', 2, 2, 8, 2, 0, 0, 0)) +
                     chunk(b'IDAT', zlib.compress((b'\0' + b'\xff\0\0' * 2) * 2)) + chunk(b'IEND', b''))


with tempfile.TemporaryDirectory(prefix="romujoco-convert-") as temporary:
    directory = pathlib.Path(temporary)
    subprocess.run([str(loader), str(directory)], check=True, capture_output=True)
    for source in ("model.urdf", "embedded.mjb", "archive.mjz", "archive.zip"):
        output = directory / (source + ".mjb")
        run("convert", directory / source, output)
        run("validate", output)
    urdf_xml = directory / "urdf.xml"
    run("convert", directory / "model.urdf", urdf_xml)
    assert 'nq=1 nv=1' in run("inspect", urdf_xml).stdout
    run("convert", directory / "embedded.mjb", directory / "binary.xml", success=False)
    assert not (directory / "binary.xml").exists()
    # Archive XML needs real target-directory resources; no custom extraction.
    archive_xml = directory / "archive.xml"
    run("convert", directory / "archive.mjz", archive_xml, success=False)
    assert not archive_xml.exists()
    png(directory / "texture.png")
    run("convert", directory / "archive.mjz", archive_xml)
    run("validate", archive_xml)
    mesh = directory / "tetra.obj"
    mesh.write_text('v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n')
    source = directory / "assets.xml"
    source.write_text('<mujoco><compiler passthrough="textures"/><asset>'
                      '<mesh name="tetra" file="tetra.obj"/>'
                      '<texture name="texture" type="2d" file="texture.png"/>'
                      '<material name="material" texture="texture"/></asset>'
                      '<worldbody><geom type="mesh" mesh="tetra" material="material"/></worldbody></mujoco>')
    xml = directory / "assets-copy.xml"
    report = run("convert", source, xml).stdout
    assert 'resource mesh' in report and 'resource texture' in report
    binary = directory / "assets.mjb"
    run("convert", source, binary)
    saved = binary.read_bytes()
    run("convert", source, binary, success=False)
    assert binary.read_bytes() == saved
    dangling = directory / "dangling.mjb"
    dangling.symlink_to(directory / "absent")
    run("convert", source, dangling, success=False)
    assert dangling.is_symlink() and not (directory / "absent").exists()
    run("convert", source, directory / "absent-dir" / "out.mjb", success=False)
    run("convert", source, directory / "out.unsupported", success=False)
    run("convert", directory / "invalid.xml", directory / "bad.xml", success=False)
    run("convert", directory / "compile.xml", directory / "compile-out.xml", success=False)
    # Competing writers: exactly one atomically publishes a complete output.
    race = directory / "race.mjb"
    writers = [subprocess.Popen([str(tool), "convert", str(source), str(race)],
                                stdout=subprocess.PIPE, stderr=subprocess.PIPE) for _ in range(8)]
    for writer in writers:
        writer.communicate(timeout=20)
    assert sum(writer.returncode == 0 for writer in writers) == 1
    run("validate", race)
    # MJB retains mesh AND texture without any source asset files.
    mesh.unlink()
    (directory / "texture.png").unlink()
    source.unlink()
    run("validate", binary)
    inspection = run("inspect", binary).stdout
    assert 'nmesh=1 ntex=1' in inspection
    run("convert", binary, directory / "binary-again.mjb")
    run("validate", directory / "binary-again.mjb")
    run("validate", xml, success=False)
    assert not list(directory.glob('*.tmp-*')), list(directory.iterdir())
print("Conversion matrix, archive/resource reload, hermetic MJB and atomic no-overwrite PASS")
