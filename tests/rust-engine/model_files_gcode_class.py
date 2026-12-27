"""Record or check model files exported by the port of the GCode class, against slicer_cli.

For a model file with a settings file the plate is built as the command line does for a project and exported with the
port of the GCode class (GCode.cpp `GCode::do_export`, `GCode::process_layer`), which is what a project takes. With
MODEL_FILES_GCODE_CLASS=0 the same call goes through `Print::process` and the first exporter of the port.
Both routes have to give slicer_cli's bytes.

Cases, on the single-diameter tee with calib_base's X1C settings:

- supports with reduce_crossing_wall: a SupportLayer keeps its islands in `support_islands` and its `lslices` are empty
  (SupportMaterial.cpp, TreeSupport.cpp), so AvoidCrossingPerimeters starts its boundary of a support layer from
  nothing (AvoidCrossingPerimeters.cpp 1111-1130). SUPPORT_LAYER_WITHOUT_SLICES; `=0` routes the travels around the
  support islands.
- a raft of three layers: the fill's layer number is `id() - object()->get_layer(0)->id()` (Fill.cpp 701, 914), so
  the raft's layers do not count. SLICED_OBJECT_FIRST_LAYER_ID; `=0` counts them and the infill of every layer turns.
- a prime tower turned by 17 degrees with a skirt: the wipe after a tower result appends the range
  `path.points.begin() + 1 .. end()` to the current position (GCode.cpp 478-481), and that overload leaves out one
  point equal to it (Polyline.hpp 89-96), not two. WIPE_PATH_APPEND_RANGE; `=0` loses the zero-length move at the
  head of the wipe where the tower's wipe path starts with its end three times.

Compared per case and route: the exit status, the number of G-code lines and the whole file's SHA-256. Pass
slicer_cli and --record to write the vectors (written by a build of it limited to one worker).

Usage: python3 model_files_gcode_class.py <slicer_cli-rust> [--record] [--case NAME]
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
from zipfile import ZipFile

from pin_vectors import pin_vectors

ROOT = Path(__file__).resolve().parents[2]
# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, model_files_gcode_class_pin_56a57d0.json from 56a57d0.
VECTORS = pin_vectors(Path(__file__).with_name("data") / "model_files_gcode_class.json")
TEE = ROOT / "tests/rust-engine/data/single_diameter_map_tee.stl"
SUPPORTS = {"brim_type": "no_brim", "enable_support": "1", "support_type": "normal(auto)"}
CASES = {
    "supports-avoid-crossing": dict(SUPPORTS, reduce_crossing_wall="1"),
    "raft-3": dict(SUPPORTS, raft_layers="3"),
    "tower-17-skirt": {"brim_type": "no_brim", "filament_colour": ["#00AE42", "#E28C00"], "filament_map": ["1", "1"],
                       "sparse_infill_filament": "2", "skirt_loops": "2", "wipe_tower_rotation_angle": "17"},
}
ROUTES = {"first exporter": {"MODEL_FILES_GCODE_CLASS": "0"}, "GCode class": {}}


def slice_job(binary, directory, changes, route):
    with ZipFile(ROOT / "tests/fixtures/calib_base.3mf") as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    settings.update(changes)
    (directory / "settings.json").write_text(json.dumps(settings))
    shutil.copyfile(TEE, directory / "tee.stl")
    run = subprocess.run([str(binary), "--config", "settings.json", "-o", "out.gcode", "tee.stl"], cwd=directory,
                         capture_output=True, text=True, env=dict(os.environ, **route))
    output = directory / "out.gcode"
    if not output.exists():
        return {"status": run.returncode}
    data = output.read_bytes()
    return {"status": run.returncode, "lines": data.count(b"\n"), "gcode": hashlib.sha256(data).hexdigest()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    parser.add_argument("--case", action="append", help="only these cases (record merges them into the file)")
    args = parser.parse_args()
    names = args.case or list(CASES)
    binary = args.binary.resolve()
    if args.record:
        recorded = json.loads(VECTORS.read_text()) if VECTORS.exists() else {}
        for name in names:
            with tempfile.TemporaryDirectory() as tmp:
                recorded[name] = slice_job(binary, Path(tmp), CASES[name], {})
        VECTORS.write_text(json.dumps(recorded, indent=1, sort_keys=True) + "\n")
        print({n: {k: v for k, v in recorded[n].items() if k != "gcode"} for n in names})
        return 0
    expected = json.loads(VECTORS.read_text())
    failed = False
    for name in names:
        want = expected[name]
        for route, environment in ROUTES.items():
            with tempfile.TemporaryDirectory() as tmp:
                got = slice_job(binary, Path(tmp), CASES[name], environment)
            differs = sorted(k for k in set(want) | set(got) if want.get(k) != got.get(k))
            if not differs:
                print(f"{name}, {route}: equal ({want.get('lines')} lines)")
                continue
            print(f"{name}, {route}: FAIL: differs in {differs}: want { {k: want.get(k) for k in differs} }, "
                  f"got { {k: got.get(k) for k in differs} }")
            failed = True
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
