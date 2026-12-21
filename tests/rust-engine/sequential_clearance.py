"""Check the clearance of a print by object on a 3MF project (R1047 SEQUENTIAL_CLEARANCE_LIVE).

Print::validate checks a sequential print's instances against each other (Print.cpp 1435-1440,
sequential_print_clearance_valid 777-1122: each instance's hull offset by the extruder clearance must not meet another)
and the command line refuses the plate with that sentence (main.cpp 11483-11494, 11546-11560: the validation_error
event, `Validation error: ...` on stderr, exit 1). The port's live validation did not make the check (its FIDELITY-NOTE:
no instance hulls on the live path); now it runs the pin's check (verified in print_clearance_native_parity) on the
job's Model as the pin applies it. Project (crates/libslic3r/tests/data/threemf_build_items): three copies of the
tagged painted cube at X 40, 105 and 170, print by object (loaded as three objects with
THREEMF_SEVERAL_PAINTED_OBJECTS, faithful since R1048). The expected event and exit status were recorded from a
slicer_cli build limited to one worker (run twice). With SEQUENTIAL_CLEARANCE_LIVE=0 the port slices the plate.

Usage: python3 sequential_clearance.py <slicer_cli-rust>
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DATA = os.path.join(ROOT, "crates/libslic3r/tests/data/threemf_build_items")
NAME = "three_painted_cubes_by_object_close.3mf"
MESSAGE = ("painted_cube_2 is too close to others, and collisions may be caused.\n"
           "painted_cube_3 is too close to others, and collisions may be caused.")
EVENT = {"event": "validation_error", "message": MESSAGE, "tag": "STRING_EXCEPT_OBJECT_COLLISION_IN_SEQ_PRINT"}


def main():
    binary = os.path.abspath(sys.argv[1])
    env = dict(os.environ)
    with tempfile.TemporaryDirectory() as tmp:
        shutil.copyfile(os.path.join(DATA, NAME), os.path.join(tmp, NAME))
        # --project-settings-as-saved: the project's own settings are what this test is about; the plain call loads a
        # project over the presets the program ships and keeps only what the maker changed (docs/cli-reference.md).
        run = subprocess.run([binary, "--project-settings-as-saved", "-o", "out.gcode", NAME], cwd=tmp, capture_output=True, text=True,
                             env=env)
        events = [json.loads(l[len("[[SLICER_EVENT]] "):]) for l in run.stdout.splitlines()
                  if l.startswith("[[SLICER_EVENT]] ")]
        events = [e for e in events if e.get("event") == "validation_error"]
        written = os.path.exists(os.path.join(tmp, "out.gcode"))
        if run.returncode != 1 or events != [EVENT] or written:
            print(f"FAIL {NAME}: exit {run.returncode}, events {events}, G-code written {written}; "
                  f"want exit 1, [{EVENT}], no G-code")
            return 1
    print(f"ok {NAME}: refused as slicer_cli refuses it (too close by object)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
