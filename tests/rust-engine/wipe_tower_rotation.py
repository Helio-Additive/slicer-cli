"""Record or check prime towers turned by `wipe_tower_rotation_angle` against the pinned Bambu CLI (R1046).

WipeTowerIntegration::append_tcr moves every tower result onto the bed with `transform_wt_pt`,
`Eigen::Rotation2Df(alpha) * pt + m_wipe_tower_pos + m_rib_offset` (GCode.cpp 759-782), turns the tower's own G-code
by the same angle (post_process_wipe_tower_moves, GCode.cpp 401-437 / 1383-1462: each row of the product is
`fma(m(r, 1), y, m(r, 0) * x)`), puts the turned box into the change-filament template (997-998) and routes the
travel to the tower around the turned box (1206-1229). R1046 WIPE_TOWER_ROTATION; with WIPE_TOWER_ROTATION=0 the
tower is printed unturned and every case fails.

Jobs: calib_base's X1C settings with two filaments (the sparse infill, or the walls, on filament 2) and a prime tower;
the single-diameter tee (`--config settings.json -o out.gcode`), two Cube_25.6 with `--slice 1`, one cube. Compared
per case: the exit status, the number of G-code lines and the whole file's SHA-256. Keys in OPEN are known to differ
and are checked to keep differing, so a fix shows up (none now): at 90 degrees the two cubes' tower arcs go past the
bed in GCodeProcessor's arc interpolation and slicer_cli refuses the plate after writing it (the G-code check,
CLI_GCODE_PATH_OUTSIDE, exit 152) with the same G-code; R1047 PROCESSOR_ARC_INTERPOLATION and CLI_POST_SLICE_CHECKS. Pass the CLI executable and --record to regenerate the vectors
from the pinned Bambu CLI (they were written by a build of it limited to one worker, run twice with the same bytes).

Usage: python3 wipe_tower_rotation.py <slicer_cli-rust> [--record] [--case NAME]
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
from zipfile import ZipFile

from pin_vectors import pin_vectors

ROOT = Path(__file__).resolve().parents[2]
# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, wipe_tower_rotation_pin_56a57d0.json from 56a57d0.
VECTORS = pin_vectors(Path(__file__).with_name("data") / "wipe_tower_rotation.json")
TEE = ROOT / "tests/rust-engine/data/single_diameter_map_tee.stl"
CUBE = ROOT / "tests/rust-engine/fixtures/Cube_25.6.stl"
TWO_FILAMENTS = {"filament_colour": ["#00AE42", "#E28C00"], "filament_map": ["1", "1"], "sparse_infill_filament": "2",
                 "skirt_loops": "2"}
TEE_SKIRT = dict(TWO_FILAMENTS, brim_type="no_brim", model="tee")
CUBES_BRIM = dict(TWO_FILAMENTS, brim_width="3", model="cubes")
CUBE_WALLS_2 = dict(TWO_FILAMENTS, brim_type="no_brim", wall_filament="2", sparse_infill_filament="1", model="cube")
CASES = {
    "tee-skirt-17": dict(TEE_SKIRT, wipe_tower_rotation_angle="17"),
    "tee-skirt-30": dict(TEE_SKIRT, wipe_tower_rotation_angle="30"),
    "tee-skirt-45": dict(TEE_SKIRT, wipe_tower_rotation_angle="45"),
    "tee-skirt-90": dict(TEE_SKIRT, wipe_tower_rotation_angle="90"),
    "tee-skirt-135": dict(TEE_SKIRT, wipe_tower_rotation_angle="135"),
    "cubes-brim-30": dict(CUBES_BRIM, wipe_tower_rotation_angle="30"),
    "cubes-brim-90": dict(CUBES_BRIM, wipe_tower_rotation_angle="90"),
    "cube-walls-2-60": dict(CUBE_WALLS_2, wipe_tower_rotation_angle="60"),
}
OPEN = {}


def slice_job(binary, directory, changes):
    with ZipFile(ROOT / "tests/fixtures/calib_base.3mf") as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    changes = dict(changes)
    model = changes.pop("model")
    settings.update(changes)
    (directory / "settings.json").write_text(json.dumps(settings))
    if model == "tee":
        shutil.copyfile(TEE, directory / "tee.stl")
        args = ["--config", "settings.json", "-o", "out.gcode", "tee.stl"]
        output = directory / "out.gcode"
    elif model == "cube":
        shutil.copyfile(CUBE, directory / "cube.stl")
        args = ["--config", "settings.json", "-o", "out.gcode", "cube.stl"]
        output = directory / "out.gcode"
    else:
        for name in ("a.stl", "b.stl"):
            shutil.copyfile(CUBE, directory / name)
        args = ["--config", "settings.json", "--slice", "1", "--outputdir", "out", "a.stl", "b.stl"]
        output = directory / "out" / "plate_1.gcode"
    run = subprocess.run([str(binary)] + args, cwd=directory, capture_output=True, text=True)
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
    actual = {}
    for name in names:
        with tempfile.TemporaryDirectory() as tmp:
            actual[name] = slice_job(args.binary.resolve(), Path(tmp), CASES[name])
    if args.record:
        recorded = json.loads(VECTORS.read_text()) if VECTORS.exists() else {}
        recorded.update(actual)
        VECTORS.write_text(json.dumps(recorded, indent=1, sort_keys=True) + "\n")
        print({n: {k: v for k, v in r.items() if k != "gcode"} for n, r in actual.items()})
        return 0
    expected = json.loads(VECTORS.read_text())
    failed = False
    for name in names:
        want, got = expected[name], actual[name]
        differs = sorted(k for k in set(want) | set(got) if want.get(k) != got.get(k))
        open_keys = sorted(OPEN.get(name, []))
        if differs == open_keys:
            print(f"{name}: equal ({want.get('lines')} lines)" + (f", open: {', '.join(open_keys)}" if open_keys else ""))
            continue
        gone = sorted(set(open_keys) - set(differs))
        if gone:
            print(f"{name}: note: {gone} are equal now; take them out of OPEN")
        print(f"{name}: FAIL: differs in {differs}: want { {k: want.get(k) for k in differs} }, "
              f"got { {k: got.get(k) for k in differs} }")
        failed = True
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
