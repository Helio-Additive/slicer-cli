"""Check that one model file given with `--slice 1` is not arranged (R1055 CLI_ONE_MODEL_FILE_NOT_ARRANGED).

The slice mode arranges model files only when more than one printable instance was loaded (main.cpp 11205-11209
`auto_arrange_model_files`, used at 11339). One file keeps the desktop's placement on load (11028-11036, the bed
centre): no `arranged` event on stdout, and result.json's object entry carries the box of that placement. The port
arranged the one file as it arranges several: it wrote an `arranged` event, and the box went through the plate
scope's `scene + (offset - local)`, its `y` and `depth` off in the last digits. One Cube_25.6.stl on calib_base's
settings with `print_sequence` "by object": no `arranged` event, and the object entry must be the one recorded from
a slicer_cli build limited to one worker (data/one_model_file_not_arranged.json), every digit. With
CLI_ONE_MODEL_FILE_NOT_ARRANGED=0 the port writes the event and the other box.

Usage: python3 one_model_file_not_arranged.py <slicer_cli-rust>
"""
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
    data = json.load(open(os.path.join(ROOT, "tests/rust-engine/data/one_model_file_not_arranged.json")))
    with tempfile.TemporaryDirectory() as tmp:
        with zipfile.ZipFile(os.path.join(ROOT, "tests/fixtures/calib_base.3mf")) as archive:
            settings = json.loads(archive.read("Metadata/project_settings.config"))
        settings["print_sequence"] = "by object"
        with open(os.path.join(tmp, "settings.json"), "w") as out:
            json.dump(settings, out)
        for name in data["files"]:
            shutil.copyfile(os.path.join(ROOT, "tests/rust-engine/fixtures/Cube_25.6.stl"), os.path.join(tmp, name))
        run = subprocess.run([binary, "--config", "settings.json", "--slice", "1"] + data["files"], cwd=tmp,
                             capture_output=True, text=True)
        events = [json.loads(line.split("[[SLICER_EVENT]] ", 1)[1]) for line in run.stdout.splitlines()
                  if "[[SLICER_EVENT]] " in line]
        arranged = [e for e in events if e.get("event") == "arranged"]
        problems = []
        if run.returncode != data["exit"]:
            problems.append(f"exit {run.returncode}, want {data['exit']}")
        if len(arranged) != data["arranged_events"]:
            problems.append(f"{len(arranged)} arranged event(s), want {data['arranged_events']}")
        try:
            result = json.load(open(os.path.join(tmp, "result.json")))
            objects = result["sliced_plates"][0]["objects"]
        except (OSError, KeyError, IndexError):
            objects = None
        if objects != data["objects"]:
            problems.append(f"result.json objects {str(objects)[:300]}")
        if problems:
            print("FAIL one cube with --slice 1: " + "; ".join(problems))
            return 1
    print("ok one cube with --slice 1: not arranged, as slicer_cli leaves it (no arranged event, the box of the "
          "placement on load in result.json)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
