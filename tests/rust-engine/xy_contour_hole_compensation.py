"""Check the XY contour and hole size compensation on the live slicing path (R1050 XY_CONTOUR_HOLE_COMPENSATION_LIVE).

The pin compensates every layer's region slices in the make_slices loop of PrintObject::slice_volumes
(PrintObjectSlice.cpp 2272-2383): `_shrink_contour_holes` (2415-2447) offsets contours and holes separately, first
by the positive values, then by the negative ones; a layer of several regions is grown through the merged layer and
trimmed by its shrunk merge; the first layer's lslices are its compensated slices before the Elephant foot, which
then trims them. The port applied no XY compensation at all.

Jobs on tests/fixtures/calib_base.3mf's settings with no skirt and no brim: the single-diameter tee
(tests/rust-engine/data/single_diameter_map_tee.stl) with contour +0.05 mm, and with contour -0.05 mm plus an
Elephant foot of 0.15 mm; the Benchy (tests/rust-engine/fixtures/3DBenchy.stl) with hole -0.1 mm, and with contour
+0.04 mm and hole -0.06 mm; Cube_25.6 with a modifier part of four walls
(crates/libslic3r-rs/tests/data/threemf_build_items/cube_modifier.3mf, two regions) with contour -0.05 mm, hole
+0.05 mm and the Elephant foot. The whole G-code's SHA-256 and line count are those of a slicer_cli build limited to
one worker (run twice with the same bytes). Every case fails with XY_CONTOUR_HOLE_COMPENSATION_LIVE=0.

Usage: python3 xy_contour_hole_compensation.py <slicer_cli-rust>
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
BENCHY = os.path.join(ROOT, "tests/rust-engine/fixtures/3DBenchy.stl")
MODIFIER = os.path.join(ROOT, "crates/libslic3r-rs/tests/data/threemf_build_items/cube_modifier.3mf")
PROJECT = os.path.join(ROOT, "tests/fixtures/calib_base.3mf")
BASE = {
    "skirt_loops": "0",
    "brim_type": "no_brim",
}
CASES = {
    "tee-contour": (TEE, "tee.stl", {"xy_contour_compensation": "0.05"},
                    ("99d11fcf228c842ebb9303dcf2aa45c55a9859f670fd85a6c61f9b5b40251621", 6654)),
    "tee-contour-shrink-elephant": (TEE, "tee.stl",
                                    {"xy_contour_compensation": "-0.05", "elefant_foot_compensation": "0.15"},
                                    ("9510dbf907c30607695bd83f7531916db5c073d854f645e64f4cf4761356f662", 6619)),
    "benchy-hole-grow": (BENCHY, "benchy.stl", {"xy_hole_compensation": "-0.1"},
                         ("be1ab8628b333d95ecd0428ccc55a4ec69c83b8ef2a983ec7031a7f74046445c", 111211)),
    "benchy-contour-and-hole": (BENCHY, "benchy.stl",
                                {"xy_contour_compensation": "0.04", "xy_hole_compensation": "-0.06"},
                                ("fc4bc9d704b162ee1bdd6d5fbf21d59b6c23b1087d133e85dccab7be71e6a1c9", 112939)),
    "modifier-two-regions-elephant": (MODIFIER, "model.3mf",
                                      {"xy_contour_compensation": "-0.05", "xy_hole_compensation": "0.05",
                                       "elefant_foot_compensation": "0.15"},
                                      ("b8f0412ab531ca8f88a2ce82c281dad9507487edd7b385fee90d626d8df0b2d2", 22667)),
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
