"""Check a 3MF of several unpainted objects with inline meshes, printed by object, against the pinned Bambu CLI
(R1048 THREEMF_SEVERAL_INLINE_OBJECTS, CLI_CLEARANCE_VIOLATION_EVENT).

bbs_3mf.cpp `_create_object_instance` (4696-4735) makes one ModelObject per build item, whether the meshes are inline or
in model parts, so three cubes 45 mm apart printed by object are a sequential print, which Print::validate refuses
(Print.cpp 1435-1440, `sequential_print_clearance_valid`): slicer_cli writes the `clearance_violation` event with the
collision hulls (main.cpp 11997-12033) and the `validation_error` event, and exits 1 without G-code. The port merged
inline items into one object and sliced the plate. Project: crates/libslic3r/tests/data/threemf_build_items/
three_cubes_by_object_inline.3mf; the expected events and exit status were recorded from a slicer_cli build limited to
one worker (data/threemf_inline_objects.json). With THREEMF_SEVERAL_INLINE_OBJECTS=0 the port slices the plate; with
CLI_CLEARANCE_VIOLATION_EVENT=0 the hulls are missing.

Usage: python3 threemf_inline_objects.py <slicer_cli-rust>
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
NAME = "three_cubes_by_object_inline.3mf"

def main():
    binary = os.path.abspath(sys.argv[1])
    want = json.load(open(os.path.join(ROOT, "tests/rust-engine/data/threemf_inline_objects.json")))
    with tempfile.TemporaryDirectory() as tmp:
        shutil.copyfile(os.path.join(ROOT, "crates/libslic3r/tests/data/threemf_build_items", NAME), os.path.join(tmp, NAME))
        # --project-settings-as-saved: the project's own settings are what this test is about; the plain call loads a
        # project over the presets the program ships and keeps only what the maker changed (docs/cli-reference.md).
        run = subprocess.run([binary, "--project-settings-as-saved", "-o", "out.gcode", NAME], cwd=tmp, capture_output=True, text=True)
        events = [json.loads(l.split("[[SLICER_EVENT]] ", 1)[1]) for l in run.stdout.splitlines()
                  if "[[SLICER_EVENT]] " in l and ('"clearance_violation"' in l or '"validation_error"' in l)]
        written = os.path.exists(os.path.join(tmp, "out.gcode"))
    problems = []
    if run.returncode != want["exit"]:
        problems.append(f"exit {run.returncode}")
    if events != want["events"]:
        problems.append(f"events {[e.get('event') for e in events]}")
    if written:
        problems.append("G-code written")
    print(f"{NAME}: " + ("refused as slicer_cli refuses it" if not problems else "DIFFERS " + "; ".join(problems)))
    return 1 if problems else 0

if __name__ == "__main__":
    sys.exit(main())
