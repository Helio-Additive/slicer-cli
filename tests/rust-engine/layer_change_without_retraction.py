"""Record or check the layer change of a filament that does not retract there.

The job is the 25.6 mm cube with calib_base's X1C settings and
`filament_retract_when_changing_layer` 0. slicer_cli then makes no retraction
and no lift in change_layer (GCode.cpp change_layer, `if
(FILAMENT_CONFIG(retract_when_changing_layer) && ...)`); the timelapse block
that follows leaves the writer without a known position (GCode.cpp 4789-4790),
so the first travel of the layer goes in XY and then in Z
(GCodeWriter.cpp 724-733) and cannot climb on a slope.
Compared, from the second layer change on (the first layer starts with the
brim): the exit status, the number of layers, the number of travels with X, Y
and Z in one line and the number of `G1 Z` lines. Pass the CLI executable and
--record to regenerate the vectors from the pinned Bambu CLI (the recorded file
was written by a build of it limited to one worker).
"""
import argparse
import json
from pathlib import Path
import re
import subprocess
import tempfile
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[2]
PROJECT = ROOT / "tests/fixtures/calib_base.3mf"
MODEL = ROOT / "tests/rust-engine/fixtures/Cube_25.6.stl"
VECTORS = Path(__file__).with_name("data") / "layer_change_without_retraction.json"
CHANGES = {"filament_retract_when_changing_layer": ["0"]}
XYZ_TRAVEL = re.compile(r"G1 X\S+ Y\S+ Z")
Z_MOVE = re.compile(r"G1 Z")


def slice_job(binary, directory):
    with ZipFile(PROJECT) as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    settings.update(CHANGES)
    profile, output = directory / "settings.json", directory / "out.gcode"
    profile.write_text(json.dumps(settings))
    run = subprocess.run([str(binary), "--config", str(profile), "-o", str(output), str(MODEL)], cwd=directory,
                         capture_output=True, text=True)
    if run.returncode or not output.exists():
        return {"status": run.returncode, "layers": 0, "xyz_travels": None, "z_moves": None}
    lines = output.read_text().splitlines()
    idx = [i for i, l in enumerate(lines) if l.startswith("; CHANGE_LAYER")]
    body = lines[idx[1]:] if len(idx) > 1 else []
    return {"status": run.returncode, "layers": len(idx),
            "xyz_travels": sum(1 for l in body if XYZ_TRAVEL.match(l)),
            "z_moves": sum(1 for l in body if Z_MOVE.match(l))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        actual = slice_job(args.binary.resolve(), Path(tmp))
    if args.record:
        VECTORS.write_text(json.dumps(actual) + "\n")
        print(actual)
        return
    expected = json.loads(VECTORS.read_text())
    if actual == expected:
        print("equal:", actual)
        return
    print("DIFFERS", actual, expected)
    raise SystemExit(1)


if __name__ == "__main__":
    main()
