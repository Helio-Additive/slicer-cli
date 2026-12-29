"""Check `--no-check` against the pinned Bambu CLI (R1047 CLI_NO_CHECK_FLAG).

slicer_cli takes the official `no_check` option as `--no-check` (a coBool: bare or `=1` true, `=0` false, anything else
refused, cli_command_line.cpp 202-258) and hands it to Print::set_no_check_flag when given (main.cpp 11888-11894), which
skips the toolpath conflict check (Print.cpp 2810; gcode_path_conflicts.py case rafts-no-check) and the support
necessity check with its "Checking support necessity" status (PrintObject.cpp 1335). Job: two Cube_25.6 on
calib_base's settings, `--slice 1 --no-check`: the plate's SHA-256 and line count, the SliceProgress messages in order,
and the refusal of `--no-check=x`, all recorded from a slicer_cli build limited to one worker (data/no_check_flag.json
from slicer_cli of 7aff212, data/no_check_flag_pin_56a57d0.json from 56a57d0; pin_vectors.py picks).
With CLI_NO_CHECK_FLAG=0 the flag is refused by name and the check fails.

Usage: python3 no_check_flag.py <slicer_cli-rust>
       python3 no_check_flag.py <slicer_cli> --record
"""
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
import zipfile

from pin_vectors import pin_vectors

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

def main():
    binary = os.path.abspath(sys.argv[1])
    record = "--record" in sys.argv[2:]
    vectors = pin_vectors(os.path.join(ROOT, "tests/rust-engine/data/no_check_flag.json"))
    want = json.load(open(vectors))
    problems = []
    with tempfile.TemporaryDirectory() as tmp:
        with zipfile.ZipFile(os.path.join(ROOT, "tests/fixtures/calib_base.3mf")) as z:
            settings = json.loads(z.read("Metadata/project_settings.config"))
        settings["raft_layers"] = "0"
        with open(os.path.join(tmp, "settings.json"), "w") as f:
            json.dump(settings, f)
        for name in ("a.stl", "b.stl"):
            shutil.copyfile(os.path.join(ROOT, "tests/rust-engine/fixtures/Cube_25.6.stl"), os.path.join(tmp, name))
        run = subprocess.run([binary, "--config", "settings.json", "--slice", "1", "--no-check", "--outputdir", "out",
                              "a.stl", "b.stl"], cwd=tmp, capture_output=True, text=True)
        if run.returncode != 0:
            problems.append(f"exit {run.returncode}: {run.stderr[-300:]}")
        plate = os.path.join(tmp, "out", "plate_1.gcode")
        data = open(plate, "rb").read() if os.path.exists(plate) else b""
        got = (hashlib.sha256(data).hexdigest(), data.count(b"\n"))
        if got != (want["sha256"], want["lines"]):
            problems.append(f"plate sha256 / lines {got}")
        progress = [json.loads(l.split("[[SLICER_EVENT]] ", 1)[1])["message"] for l in run.stdout.splitlines()
                    if '"tag":"SliceProgress"' in l and "[[SLICER_EVENT]] " in l]
        if progress != want["progress"]:
            problems.append(f"progress {progress}")
        bad = subprocess.run([binary, "--no-check=x", "a.stl"], cwd=tmp, capture_output=True, text=True)
        lines = [l for l in bad.stderr.splitlines() if l.startswith("Error:")]
        if record:
            if run.returncode != 0 or bad.returncode != 1 or len(lines) != 1:
                sys.exit(f"no-check: nothing recorded: exit {run.returncode} and {bad.returncode}, {lines}")
            want.update({"sha256": got[0], "lines": got[1], "progress": progress, "refusal": lines[0]})
            with open(vectors, "w") as f:
                json.dump(want, f, indent=1)
                f.write("\n")
            print("no-check: recorded")
            return 0
        if bad.returncode != 1 or lines != [want["refusal"]]:
            problems.append(f"refusal exit {bad.returncode} {lines}")
    print("no-check: " + ("equal" if not problems else "DIFFERS " + "; ".join(problems)))
    return 1 if problems else 0

if __name__ == "__main__":
    sys.exit(main())
