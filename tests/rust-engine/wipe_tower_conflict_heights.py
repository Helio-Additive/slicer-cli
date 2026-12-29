"""Check the height of a prime tower's toolpath conflict at other layer heights (R1046 WIPE_TOWER_CONFLICT_BUCKET).

Print::process gives ConflictChecker the fake wipe tower's outer wall per Z (Print.cpp 2814-2818;
FakeWipeTower::getTrueExtrusionLayersFromWipeTower, Print.cpp 5855-5888: each layer's bottom is its Z less the
height of the layer below it, in float), as the first bucket of the queue (ConflictChecker.cpp 229-241). The queue
walks the buckets' bottom Zs together (LinesBucketQueue::getCurrBottomZ, ConflictChecker.cpp 111-131) and the
conflict's height is the bottom Z of the first layer whose lines meet (248-262), reported by the command line's
`toolpath_conflict` event (main.cpp 324-338) with the float promoted to a double. Jobs: calib_base's X1C settings
with two filaments (sparse infill on the second), no skirt or brim, the prime tower at 118/118: the single-diameter
tee at layer heights 0.12 (first layer 0.2 and 0.3) and 0.28 (first layer 0.3), where the tower meets the tee's
overhang, and Cube_25.6 at layer height 0.08 with the tower inside it (height 0). The expected events were recorded
from a slicer_cli build limited to one worker (run twice with the same result); the G-code of the last three jobs is
that program's byte for byte (tee-lh12 differs in a sparse infill line's order, not checked here). With
WIPE_TOWER_CONFLICT_BUCKET=0 the port finds no conflict there.

Usage: python3 wipe_tower_conflict_heights.py <slicer_cli-rust>
"""
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[2]
CUBE = ROOT / "tests/rust-engine/fixtures/Cube_25.6.stl"
TEE = ROOT / "tests/rust-engine/data/single_diameter_map_tee.stl"
BASE = {"filament_colour": ["#00AE42", "#E28C00"], "filament_map": ["1", "1"], "sparse_infill_filament": "2",
        "skirt_loops": "0", "brim_type": "no_brim", "wipe_tower_x": ["118"], "wipe_tower_y": ["118"]}
CASES = {
    "tee-lh12": ("tee.stl", {"layer_height": "0.12"}, 10.039999961853027, "10.040000"),
    "tee-lh12-first03": ("tee.stl", {"layer_height": "0.12", "initial_layer_print_height": "0.3"},
                         10.020000457763672, "10.020000"),
    "tee-lh28-first03": ("tee.stl", {"layer_height": "0.28", "initial_layer_print_height": "0.3"},
                         10.100000381469727, "10.100000"),
    "cube-lh08": ("cube.stl", {"layer_height": "0.08"}, 0.0, "0.000000"),
}


def main():
    binary = Path(sys.argv[1]).resolve()
    with ZipFile(ROOT / "tests/fixtures/calib_base.3mf") as project:
        base = json.loads(project.read("Metadata/project_settings.config"))
    failures = 0
    for name, (model, over, height, text) in CASES.items():
        settings = dict(base, **BASE, **over)
        obj = "tee.stl" if model == "tee.stl" else "a.stl"
        expected = {"event": "toolpath_conflict", "height": height, "involves_wipe_tower": True, "layer": -1,
                    "message": f"Toolpaths of 'WipeTower' and '{obj}' conflict at height {text}",
                    "object_a": "WipeTower", "object_b": obj, "tag": "ToolpathConflict"}
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            (tmp / "settings.json").write_text(json.dumps(settings))
            shutil.copyfile(TEE if model == "tee.stl" else CUBE, tmp / obj)
            run = subprocess.run([str(binary), "--config", "settings.json", "-o", "out.gcode", obj], cwd=tmp,
                                 capture_output=True, text=True)
            events = [json.loads(l[len("[[SLICER_EVENT]] "):]) for l in run.stdout.splitlines()
                      if l.startswith("[[SLICER_EVENT]] ")]
            events = [e for e in events if e.get("event") == "toolpath_conflict"]
            if run.returncode != 0 or events != [expected]:
                print(f"FAIL {name}: exit {run.returncode}, events {events}, want [{expected}]")
                failures += 1
            else:
                print(f"ok {name}: the tower's conflict at {text} as slicer_cli reports it")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
