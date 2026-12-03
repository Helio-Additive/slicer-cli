"""Check `--slice 1` with several model files against the pinned Bambu CLI.

slicer_cli arranges model files only with `--slice` (main.cpp 11181, arrange_on_bed 4471-4783), prints the
`arranged` event with each object's centre (4764-4776), and slices one PrintObject per file into one G-code with
the label-object block of the export (GCode.cpp 2580-2625 header, 3207-3210 and 3568-3582 M639, 4818-4835 layer
labels, 5843-5855 / 6004-6012 object labels; the instances ordered by chain_print_object_instances from the
wipe tower position, 5545-5563). Two and three copies of Cube_25.6.stl on calib_base's X1C settings (an outer
brim of 5 mm, so the brims of neighbouring cubes meet): the whole G-code's SHA-256 and the event must be the
recorded ones (data/several_model_files.json).

Usage: python3 several_model_files.py <slicer_cli-rust>
"""
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
import zipfile

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def main():
    binary = os.path.abspath(sys.argv[1])
    data = json.load(open(os.path.join(ROOT, "tests/rust-engine/data/several_model_files.json")))
    failures = 0
    with tempfile.TemporaryDirectory() as tmp:
        settings = os.path.join(tmp, "settings.json")
        with zipfile.ZipFile(os.path.join(ROOT, "tests/fixtures/calib_base.3mf")) as archive:
            with open(settings, "wb") as out:
                out.write(archive.read("Metadata/project_settings.config"))
        cube = os.path.join(ROOT, "tests/rust-engine/fixtures/Cube_25.6.stl")
        for case in data["cases"]:
            for name in case["files"]:
                shutil.copyfile(cube, os.path.join(tmp, name))
            # The slice mode writes <--outputdir>/plate_<N>.gcode as slicer_cli does (main.cpp 13310-13317); the
            # flag is opt-in until the mode's result.json is ported (CLI_SEVERAL_MODEL_FILES=1).
            gcode = os.path.join(tmp, "plate_1.gcode")
            run = subprocess.run([binary, "--config", "settings.json", "--slice", "1", "-o", "out.gcode"] + case["files"],
                                 cwd=tmp, capture_output=True, text=True,
                                 env=dict(os.environ, CLI_SEVERAL_MODEL_FILES="1"))
            label = "+".join(case["files"])
            if run.returncode != 0:
                print(f"{label}: exit {run.returncode}: {run.stderr[:300]}")
                failures += 1
                continue
            digest = hashlib.sha256(open(gcode, "rb").read()).hexdigest()
            events = [json.loads(line.split("[[SLICER_EVENT]] ", 1)[1]) for line in run.stdout.splitlines()
                      if "[[SLICER_EVENT]] " in line and '"ObjectsArranged"' in line]
            ok_hash = digest == case["sha256"]
            ok_event = events == [case["event"]]
            print(f"{label}: G-code {'equal' if ok_hash else 'DIFFERS ' + digest}, event {'equal' if ok_event else 'DIFFERS ' + str(events)}")
            failures += (not ok_hash) + (not ok_event)
            os.remove(gcode)
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
