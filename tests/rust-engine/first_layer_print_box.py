"""Check the start G-code's first-layer box (R1048 FIRST_LAYER_BBOX_INSTANCE_BOXES).

GCode.cpp 1965-1984 (first_layer_projection) merges every PrintInstance's get_bounding_box(), which is
ModelObject::instance_bounding_box(*model_instance, false) (Print.cpp 5836-5838, Model.cpp 1789-1797: the model parts'
meshes through the instance and volume matrices, in doubles), with the first layer's convex hull; GCode.cpp 2975-2996
hands its min and size to the placeholder parser (`first_layer_print_min`, `first_layer_print_size`), which the X1's
start G-code prints in its bed-mesh line (`G29 A X.. Y.. I.. J..`). The port took the live mesh's box, which is
placed by the scaled shift: for the tee centred at 128 its min X was 117.99999 where the pin's is 118, and with the
prime tower at 130/118 the box's width printed as 36.2211 where slicer_cli prints 36.221.

Job: the single-diameter tee (tests/rust-engine/data/single_diameter_map_tee.stl) on tests/fixtures/calib_base.3mf's
settings with a second filament for the sparse infill, no skirt, no brim, the prime tower at 130/118. The whole G-code's
SHA-256 and line count are those of a slicer_cli build limited to one worker (run twice with the same bytes). Fails
with FIRST_LAYER_BBOX_INSTANCE_BOXES=0.

Usage: python3 first_layer_print_box.py <slicer_cli-rust>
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
    "filament_colour": ["#00AE42", "#E28C00"],
    "filament_map": ["1", "1"],
    "sparse_infill_filament": "2",
    "skirt_loops": "0",
    "brim_type": "no_brim",
}
CASES = {
    "tower-130-118": ({"wipe_tower_x": ["130"], "wipe_tower_y": ["118"]},
                      pin_value(("7d5d0a422ffd79bb12b4f576fed6a61d05f6ed0849636e6330b33a84a118ce16", 21133),
                                ("32e5c1adef054e5c5a74a91eecda2f8f86728580f64aec851d28a876d01368da", 21130))),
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
