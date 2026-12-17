"""Check the clearance of several model files printed by object (R1052 SEVERAL_FILES_CLEARANCE_HULLS).

Several model files given to `-o` are placed side by side on the bed without an arrangement (cli_model_load.cpp
280-378). Printed by object, Print::validate checks the instances against each other (Print.cpp 1435-1440,
sequential_print_clearance_valid 777-1122: each instance's convex hull, offset by the extruder clearance, must not
meet another's) and the command line refuses the plate: the clearance_violation event with the hulls (main.cpp
11997-12033), the validation_error event, exit 1, no G-code. The check reads each volume's convex hull
(ModelObject::convex_hull_2d), which the pin computes when it loads the volume (Model.hpp 1257-1272, Model.cpp
3531-3535); the Model the port made for several files had none, so every hull was empty and the plate was sliced.
Three copies of Cube_25.6.stl on calib_base's settings with `print_sequence` "by object": both events and the exit
status must be the ones recorded from a slicer_cli build limited to one worker (data/several_files_clearance.json).
With SEVERAL_FILES_CLEARANCE_HULLS=0 the port slices the plate.

Usage: python3 several_files_clearance.py <slicer_cli-rust>
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile
import zipfile

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
KINDS = ("clearance_violation", "validation_error")


def main():
    binary = os.path.abspath(sys.argv[1])
    data = json.load(open(os.path.join(ROOT, "tests/rust-engine/data/several_files_clearance.json")))
    with tempfile.TemporaryDirectory() as tmp:
        with zipfile.ZipFile(os.path.join(ROOT, "tests/fixtures/calib_base.3mf")) as archive:
            settings = json.loads(archive.read("Metadata/project_settings.config"))
        settings["print_sequence"] = "by object"
        with open(os.path.join(tmp, "settings.json"), "w") as out:
            json.dump(settings, out)
        for name in data["files"]:
            shutil.copyfile(os.path.join(ROOT, "tests/rust-engine/fixtures/Cube_25.6.stl"), os.path.join(tmp, name))
        run = subprocess.run([binary, "--config", "settings.json", "-o", "out.gcode"] + data["files"], cwd=tmp,
                             capture_output=True, text=True)
        events = [json.loads(line.split("[[SLICER_EVENT]] ", 1)[1]) for line in run.stdout.splitlines()
                  if "[[SLICER_EVENT]] " in line]
        events = [e for e in events if e.get("event") in KINDS]
        written = os.path.exists(os.path.join(tmp, "out.gcode"))
        problems = []
        if run.returncode != data["exit"]:
            problems.append(f"exit {run.returncode}, want {data['exit']}")
        if written:
            problems.append("G-code written")
        if events != data["events"]:
            problems.append(f"events {[(e.get('event'), str(e)[:160]) for e in events]}")
        if problems:
            print("FAIL three cubes by object to -o: " + "; ".join(problems))
            return 1
    print("ok three cubes by object to -o: refused as slicer_cli refuses them (clearance_violation, validation_error, exit 1)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
