"""Check the toolpath conflict check of Print::process against the pinned Bambu CLI (R1046 GCODE_PATH_CONFLICT_CHECK).

Print::process ends with ConflictChecker::find_inter_of_lines_in_diff_objs over every object at its first instance's
shift (Print.cpp 2803-2830, ConflictChecker.cpp 223-287) and keeps the first conflict; the slice mode then stops the
plate before any G-code (main.cpp 12177-12187): the `plate_error` event (tag GcodePathConflicts) with
Print::get_conflict_string (Print.hpp 1147-1155), the CLI_GCODE_PATH_CONFLICTS sentence and the conflict on stderr,
exit status 155 (-101). Job: two Cube_25.6 on calib_base's X1C settings with two raft layers, `--slice 1`: arranged
2 mm apart, their rafts meet. The engine's result is read through the CONFLICT_PROBE line (diagnostics only); with
GCODE_PATH_CONFLICT_CHECK=0 it is empty and the check fails; the command line's refusal is R1047's
CLI_GCODE_PATH_CONFLICT_REFUSAL (app_slice.rs, src/engine_cli.rs). Keys in OPEN are known to differ and are checked to
keep differing, so a fix shows up (none now).
Second job (`tower-tee`): the single-diameter tee with a prime tower placed on it (`-o`): the fake wipe tower's outer
wall meets the tee (Print.cpp 2814-2818, 5855-5888; ConflictChecker.cpp 229-241, 274-281: "WipeTower" first), and
slicer_cli writes the G-code, exits 0 and reports the `toolpath_conflict` event (main.cpp 324-338; R1047
CLI_TOOLPATH_CONFLICT_EVENT). With WIPE_TOWER_CONFLICT_BUCKET=0 the engine finds nothing there.
The expected values were recorded from a slicer_cli build limited to one worker.

Usage: python3 gcode_path_conflicts.py <slicer_cli-rust>
"""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[2]
CUBE = ROOT / "tests/rust-engine/fixtures/Cube_25.6.stl"
TEE = ROOT / "tests/rust-engine/data/single_diameter_map_tee.stl"
CONFLICT = "Found gcode path conflicts between object b.stl and a.stl"
SENTENCE = (" G-code conflicts detected after slicing. Please make sure the 3mf file can be successfully sliced in the "
            "latest Bambu Studio. If the file slices normally in Bambu Studio, try moving the wipe tower further from "
            "other models, as we use more conservative parameters for it during upload.")
TWO_FILAMENTS = {"filament_colour": ["#00AE42", "#E28C00"], "filament_map": ["1", "1"], "sparse_infill_filament": "2"}
CASES = {
    "rafts": {
        "settings": {"raft_layers": "2"},
        "expected": {
            "engine": 'Some(("b.stl", "a.stl", ',
            "status": 155,
            "stderr": f"Error: {SENTENCE} {CONFLICT}.",
            "event": {"event": "plate_error", "message": CONFLICT, "tag": "GcodePathConflicts"},
            "plate_written": False,
        },
        "open": [],
    },
    # R1047 CLI_NO_CHECK_FLAG: the same rafts job with `--no-check` (main.cpp 11888-11894: Print::set_no_check_flag;
    # Print.cpp 2810 skips the check): slicer_cli writes the plate, exits 0, and no conflict is found.
    "rafts-no-check": {
        "settings": {"raft_layers": "2"},
        "args": ["--no-check"],
        "expected": {
            "engine": "result None",
            "status": 0,
            "stderr": None,
            "event": None,
            "plate_written": True,
        },
        "open": [],
    },
    "tower-tee": {
        "settings": dict(TWO_FILAMENTS, skirt_loops="0", brim_type="no_brim", wipe_tower_x=["118"], wipe_tower_y=["118"]),
        "expected": {
            "engine": 'Some(("WipeTower", "tee.stl", 10.0))',
            "status": 0,
            "stderr": None,
            "event": {"event": "toolpath_conflict", "height": 10.0, "involves_wipe_tower": True, "layer": -1,
                      "message": "Toolpaths of 'WipeTower' and 'tee.stl' conflict at height 10.000000",
                      "object_a": "WipeTower", "object_b": "tee.stl", "tag": "ToolpathConflict"},
            "plate_written": True,
        },
        "open": [],
    },
}


def run_case(binary, name, case):
    with ZipFile(ROOT / "tests/fixtures/calib_base.3mf") as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    settings.update(case["settings"])
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        (tmp / "settings.json").write_text(json.dumps(settings))
        if name.startswith("rafts"):
            for model in ("a.stl", "b.stl"):
                shutil.copyfile(CUBE, tmp / model)
            args = ["--config", "settings.json", "--slice", "1"] + case.get("args", []) + ["a.stl", "b.stl"]
            output = tmp / "plate_1.gcode"
            kind = "plate_error"
        else:
            shutil.copyfile(TEE, tmp / "tee.stl")
            args = ["--config", "settings.json", "-o", "out.gcode", "tee.stl"]
            output = tmp / "out.gcode"
            kind = "toolpath_conflict"
        env = dict(os.environ, CONFLICT_PROBE="1")
        run = subprocess.run([str(binary)] + args, cwd=tmp, capture_output=True, text=True, env=env)
        probe = [l for l in run.stderr.splitlines() if l.startswith("CONFLICT_PROBE")]
        events = []
        for line in run.stdout.splitlines():
            if line.startswith("[[SLICER_EVENT]] "):
                event = json.loads(line[len("[[SLICER_EVENT]] "):])
                if event.get("event") == kind:
                    events.append(event)
        stderr = [l for l in run.stderr.splitlines() if l.startswith("Error:")]
        engine = case["expected"]["engine"]
        return {
            "engine": engine if probe and engine in probe[-1] else (probe[-1] if probe else None),
            "status": run.returncode,
            "stderr": stderr[-1] if stderr else None,
            "event": events[-1] if events else None,
            "plate_written": output.exists(),
        }


def main():
    binary = Path(sys.argv[1]).resolve()
    failed = False
    for name, case in CASES.items():
        expected, open_keys = case["expected"], sorted(case["open"])
        actual = run_case(binary, name, case)
        differs = sorted(k for k in expected if expected[k] != actual[k])
        if differs == open_keys:
            print(f"{name}: the conflict found as slicer_cli finds it" + (f"; open: {', '.join(open_keys)}" if open_keys else ""))
            continue
        gone = sorted(set(open_keys) - set(differs))
        if gone:
            print(f"{name}: note: {gone} are equal now; take them out of OPEN")
        print(f"{name}: FAIL: differs in {differs}: want { {k: expected[k] for k in differs} }, "
              f"got { {k: actual[k] for k in differs} }")
        failed = True
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
