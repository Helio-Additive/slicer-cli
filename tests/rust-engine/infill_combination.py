"""Check the combination of sparse infill over several layers on the live path (R1050 COMBINE_INFILL_LIVE).

With `infill_combination` the pin's PrintObject::combine_infill (PrintObject.cpp 5724-5832) groups consecutive
layers up to the sparse-infill nozzle diameter, intersects their sparse infill, removes it (with a clearance) from
every layer of the group, keeps the void below and gives the uppermost layer the intersection with the group's
thickness, which Fill.cpp prints as one thicker layer. The live object never combined.

Jobs on tests/fixtures/calib_base.3mf's settings with no skirt and no brim: the single-diameter tee
(tests/rust-engine/data/single_diameter_map_tee.stl) with infill_combination; with layer height 0.12 mm (three
layers a group); with gyroid sparse infill (the smaller clearance); Cube_25.6 with a modifier part of four walls and
60% infill (crates/libslic3r/tests/data/threemf_build_items/cube_modifier.3mf, two regions). The whole G-code's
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

from pin_vectors import pin_value

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
TEE = os.path.join(ROOT, "tests/rust-engine/data/single_diameter_map_tee.stl")
MODIFIER = os.path.join(ROOT, "crates/libslic3r/tests/data/threemf_build_items/cube_modifier.3mf")
PROJECT = os.path.join(ROOT, "tests/fixtures/calib_base.3mf")
BASE = {
    "skirt_loops": "0",
    "brim_type": "no_brim",
}
CASES = {
    "tee": (TEE, "tee.stl", {"infill_combination": "1"},
            pin_value(("b6368d4016d99f70f633677bb904c411e3c7617fb5cbb95537998d43df5e27df", 6244),
                      ("dfcec9650be63159cca3fec84673fd3bbecd8204ee5ceee7130b146212e282d4", 6240))),
    "tee-layer-height-0.12": (TEE, "tee.stl", {"infill_combination": "1", "layer_height": "0.12"},
                              pin_value(("3cdafafeaf21f69c041c57c11f7f94479b60ff7d25b7d1a8bd46e01f11cf510e", 8881),
                                        ("6186049de8dde2522fd1f5a5eebc8b3d92b0c845de0e3d6d11c84dcd99ec24fb", 8877))),
    "tee-gyroid": (TEE, "tee.stl", {"infill_combination": "1", "sparse_infill_pattern": "gyroid"},
                   pin_value(("26420d3c9990a7526a7a241bdbe1f2a0d2014ad74a4c6031fdf1f6bf41e384fa", 6348),
                             ("4bbbff72acaceb4ed5e6424262737e71d8e0d8d2af00b78ea1dc6c67c3cd264b", 6344))),
    "modifier-two-regions": (MODIFIER, "model.3mf", {"infill_combination": "1"},
                             pin_value(("afcbe38a067dfa42fc36b25c0301939fc7dfff967d428a0443dd93067d4de006", 18052),
                                       ("6a7078563b4778cb3978f628e89ccdb624359947e715706c7f050bce9dad84e3", 18045))),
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
            # --project-settings-as-saved: the project's own settings are what this test is about; the plain call loads a
            # project over the presets the program ships and keeps only what the maker changed (docs/cli-reference.md).
            run = subprocess.run([binary, "--project-settings-as-saved", "--config", "settings.json", "-o", "out.gcode", model_name],
                                 cwd=tmp,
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
