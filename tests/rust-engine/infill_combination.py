"""Check the combination of sparse infill over several layers on the live path (R1050 COMBINE_INFILL_LIVE).

With `infill_combination` the pin's PrintObject::combine_infill (PrintObject.cpp 5724-5832) groups consecutive
layers up to the sparse-infill nozzle diameter, intersects their sparse infill, removes it (with a clearance) from
every layer of the group, keeps the void below and gives the uppermost layer the intersection with the group's
thickness, which Fill.cpp prints as one thicker layer. The live object never combined.

Jobs on tests/fixtures/calib_base.3mf's settings with no skirt and no brim: the single-diameter tee
(tests/rust-engine/data/single_diameter_map_tee.stl) with infill_combination; with layer height 0.12 mm (three
layers a group); with gyroid sparse infill (the smaller clearance); Cube_25.6 with a modifier part of four walls and
60% infill (crates/libslic3r-rs/tests/data/threemf_build_items/cube_modifier.3mf, two regions). The whole G-code's
SHA-256 and line count are those of a slicer_cli build limited to one worker (run twice with the same bytes). Every
case fails with COMBINE_INFILL_LIVE=0.

Usage: python3 infill_combination.py <slicer_cli-rust>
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
TEE = os.path.join(ROOT, "tests/rust-engine/data/single_diameter_map_tee.stl")
MODIFIER = os.path.join(ROOT, "crates/libslic3r-rs/tests/data/threemf_build_items/cube_modifier.3mf")
PROJECT = os.path.join(ROOT, "tests/fixtures/calib_base.3mf")
BASE = {
    "skirt_loops": "0",
    "brim_type": "no_brim",
}
CASES = {
    "tee": (TEE, "tee.stl", {"infill_combination": "1"},
            ("c3579dce2d4c7586084fc51aa649afd0dae066a472489ca0f5f59b651319481a", 6240)),
    "tee-layer-height-0.12": (TEE, "tee.stl", {"infill_combination": "1", "layer_height": "0.12"},
                              ("42e37415063fde07044ea0ff864ebf65a41fd6934c90381fe0cd8872802da683", 8877)),
    "tee-gyroid": (TEE, "tee.stl", {"infill_combination": "1", "sparse_infill_pattern": "gyroid"},
                   ("3be9a319e3618c3b7f6b13bcc1d8f940ae88c8264d5e64a00508ac2c4cc4dc9b", 6344)),
    "modifier-two-regions": (MODIFIER, "model.3mf", {"infill_combination": "1"},
                             ("24f87288831022cdd9b5cf09a9a78f3d2f519db9be411563f44aa73f428cf9c7", 18045)),
}


def main():
    binary = os.path.abspath(sys.argv[1])
    with zipfile.ZipFile(PROJECT) as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    failures = 0
    for name, (model, model_name, over, want) in CASES.items():
        with tempfile.TemporaryDirectory() as tmp:
            job = dict(settings)
            job.update(BASE)
            job.update(over)
            with open(os.path.join(tmp, "settings.json"), "w") as fh:
                json.dump(job, fh)
            shutil.copyfile(model, os.path.join(tmp, model_name))
            run = subprocess.run([binary, "--config", "settings.json", "-o", "out.gcode", model_name], cwd=tmp,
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
