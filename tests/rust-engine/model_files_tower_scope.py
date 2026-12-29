"""Record or check where the prime tower of a model file is put.

A model file takes the tower place of its settings, and slicer_cli puts that
tower inside the plate before it slices (src/cli_load_slice_inputs.cpp
1399-1418, put_project_towers_inside_plate 137-183). The step runs inside the
plate's scope (src/cli_plate_scope.cpp 7-30), and the instances of a model file
are not members of a plate yet at that point: the scope holds no object. The
tower is therefore sized without the model: for the two filaments
project_load_tower_inside_plate falls back to (src/cli_project_load.cpp) and
for no height, so its least depth is the 5 mm of
WipeTower::get_limit_depth_by_height(0) (WipeTower.cpp 1716-1745), not the
depth the cube's height asks for. Job: the 25.6 mm cube on the synthetic
two-extruder settings of published_nozzle_map.py, printed with the first
filament, the prime tower on with the smooth time-lapse and a prime volume of
5 mm3; the tower's place is given in the settings, in the far corner of the
plate (case `corner`), at its far edge (`edge`) and well inside (`inside`,
not moved). Compared: the exit status, the CONFIG_BLOCK's `wipe_tower_x` and
`wipe_tower_y`, and the sentence of the `PrimeTowerMoved` event. Pass the CLI
executable and --record to regenerate the vectors from the pinned Bambu CLI.
"""
import argparse
import json
from pathlib import Path
import re
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
from published_nozzle_map import BASE, MODEL, on  # noqa: E402
from plate_filament_routing import PROFILE  # noqa: E402

VECTORS = Path(__file__).with_name("data") / "model_files_tower_scope.json"
CHANGES = dict(on("1"), enable_prime_tower="1", timelapse_type="1", filament_prime_volume=["5", "5"])
CASES = {
    "corner": dict(CHANGES, wipe_tower_x=["300"], wipe_tower_y=["302"]),
    "edge": dict(CHANGES, wipe_tower_x=["100"], wipe_tower_y=["302"]),
    "inside": dict(CHANGES, wipe_tower_x=["100"], wipe_tower_y=["150"]),
}


def slice_job(binary, directory, changes):
    settings = json.loads(PROFILE.read_text())
    settings.update(BASE)
    settings.update(changes)
    profile, output = directory / "settings.json", directory / "out.gcode"
    profile.write_text(json.dumps(settings))
    run = subprocess.run([str(binary), "--config", str(profile), "-o", str(output), str(MODEL)], cwd=directory,
                         capture_output=True, text=True)
    text = output.read_text() if run.returncode == 0 and output.exists() else ""
    place = {key: m.group(1) for key in ("wipe_tower_x", "wipe_tower_y")
             for m in [re.search(rf"^; {key} = (.*)$", text, re.M)] if m}
    moved = []
    for line in (run.stdout + run.stderr).splitlines():
        if '"PrimeTowerMoved"' in line:
            try:
                moved.append(json.loads(line[line.index("{"):])["message"])
            except (ValueError, KeyError):
                moved.append(line)
    return {"status": run.returncode, "place": place, "moved": moved}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    actual = {}
    for name, changes in CASES.items():
        with tempfile.TemporaryDirectory() as tmp:
            actual[name] = slice_job(args.binary.resolve(), Path(tmp), changes)
    if args.record:
        VECTORS.write_text(json.dumps(actual, indent=2) + "\n")
        print(actual)
        return
    expected = json.loads(VECTORS.read_text())
    bad = 0
    for name in CASES:
        if actual[name] == expected.get(name):
            print(name, "equal:", actual[name])
        else:
            print(name, "DIFFERS", actual[name], expected.get(name))
            bad = 1
    raise SystemExit(bad)


if __name__ == "__main__":
    main()
