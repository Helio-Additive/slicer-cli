"""Check the travel acceleration before an unlift (R1048 UNLIFT_TRAVEL_ACCEL).

GCode::unretract is GCodeWriter::unlift then GCodeWriter::unretract (GCode.hpp); unlift writes the Z line through
`_travel_to_z` (GCodeWriter.cpp 851-860), which begins with `set_travel_acceleration()` (765-780, the regular travel
acceleration). After a short travel to an outer wall, which takes travel_short_distance_acceleration (GCode.cpp
8269-8283), slicer_cli therefore writes `M204 S<travel acceleration>` between the travel and the `G1 Z` that restores
the layer's height; the port wrote the Z line without it.

Job: the single-diameter tee (tests/rust-engine/data/single_diameter_map_tee.stl) on tests/fixtures/calib_base.3mf's
settings, no skirt, no brim, one wall (so each layer starts with a short travel to the outer wall). The whole G-code's
SHA-256 and line count are those of a slicer_cli build limited to one worker (run twice with the same bytes). Fails
with UNLIFT_TRAVEL_ACCEL=0.

Usage: python3 unlift_travel_acceleration.py <slicer_cli-rust>
"""
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
import zipfile

from pin_vectors import pin_value

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
TEE = os.path.join(ROOT, "tests/rust-engine/data/single_diameter_map_tee.stl")
PROJECT = os.path.join(ROOT, "tests/fixtures/calib_base.3mf")
BASE = {
    "skirt_loops": "0",
    "brim_type": "no_brim",
}
CASES = {
    "one-wall": ({"wall_loops": "1"},
                 pin_value(("596a71d149500c168c57e4e3c610b1a23e10a29c08dc454eb63eb5248e2b8d08", 6264),
                           ("21392b99af07a1545e9bc7f0b8895be289c058ca70ec70803879347b5f45cf60", 6260))),
}


def main():
    binary = os.path.abspath(sys.argv[1])
    with zipfile.ZipFile(PROJECT) as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    failures = 0
    for name, (over, want) in CASES.items():
        with tempfile.TemporaryDirectory() as tmp:
            job = dict(settings)
            job.update(BASE)
            job.update(over)
            with open(os.path.join(tmp, "settings.json"), "w") as fh:
                json.dump(job, fh)
            shutil.copyfile(TEE, os.path.join(tmp, "tee.stl"))
            run = subprocess.run([binary, "--config", "settings.json", "-o", "out.gcode", "tee.stl"], cwd=tmp,
                                 capture_output=True, text=True)
            out = os.path.join(tmp, "out.gcode")
            if run.returncode != 0 or not os.path.exists(out):
                print(f"FAIL {name}: exit {run.returncode}: {(run.stdout + run.stderr)[-300:]}")
                failures += 1
                continue
            data = open(out, "rb").read()
            got = (hashlib.sha256(data).hexdigest(), data.count(b"\n"))
            if got != want:
                print(f"FAIL {name}: sha256 / lines {got}, want {want}")
                failures += 1
            else:
                print(f"ok {name}: slicer_cli's G-code byte for byte")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
