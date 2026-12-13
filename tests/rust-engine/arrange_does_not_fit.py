"""Check the refusal of an arrangement that does not fit the bed (R1054 CLI_ARRANGE_FAILED_REFUSAL).

Several model files given with `--slice 1` are arranged on the plate (main.cpp 11339-11343 `arrange_on_bed`). When
a selected item does not land on the bed the command line refuses the plate (main.cpp 4731-4759): the outcome's
code CLI_OBJECT_ARRANGE_FAILED (-21, exit status 235) with the sentence that names the objects, the `plate_error`
event `ArrangeFailed`, "Error: " and the outcome's string on stderr at 11342 and again at 13410, and result.json
with that string and code. The port reported `Arranging failed: not all objects fit on the plate` with exit status
156 and no event. Twelve copies of Cube_25.6.stl on calib_base's settings with `print_sequence` "by object": the
event, the stderr lines, result.json's two values and the exit status must be the ones recorded from a slicer_cli
build limited to one worker (data/arrange_does_not_fit.json). With CLI_ARRANGE_FAILED_REFUSAL=0 the port exits 156.

Usage: python3 arrange_does_not_fit.py <slicer_cli-rust>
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
    data = json.load(open(os.path.join(ROOT, "tests/rust-engine/data/arrange_does_not_fit.json")))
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
        events = [e for e in events if e.get("event") == "plate_error"]
        errors = [line for line in run.stderr.splitlines() if line.startswith("Error: ")]
        problems = []
        if run.returncode != data["exit"]:
            problems.append(f"exit {run.returncode}, want {data['exit']}")
        if os.path.exists(os.path.join(tmp, "plate_1.gcode")):
            problems.append("G-code written")
        if events != data["events"]:
            problems.append(f"events {[str(e)[:200] for e in events]}")
        if errors != data["stderr_errors"]:
            problems.append(f"stderr {[e[:200] for e in errors]}")
        try:
            result = json.load(open(os.path.join(tmp, "result.json")))
        except OSError:
            result = {}
        for key in ("error_string", "return_code"):
            if result.get(key) != data[key]:
                problems.append(f"result.json {key} {str(result.get(key))[:200]}")
        if problems:
            print("FAIL twelve cubes by object with --slice 1: " + "; ".join(problems))
            return 1
    print("ok twelve cubes by object with --slice 1: refused as slicer_cli refuses them (plate_error ArrangeFailed, exit 235)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
