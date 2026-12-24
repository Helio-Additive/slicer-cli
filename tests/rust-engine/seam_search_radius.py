"""Check the seam placer's visibility search radius (R1048 SEAM_SEARCH_RADIUS_DOUBLE).

SeamPlacer.cpp 617-625 (compute_global_occlusion) sizes the area each perimeter point averages the mesh samples'
visibility over: `float search_radius = sqrt(search_area / PI);`, where PI is libslic3r.h's `static constexpr double`,
so the quotient and the root are taken in double and rounded to float once. The port divided by a float PI and took a
float root, one ulp off on some meshes; every sample weight (`mesh_samples_radius - distance`, SeamPlacer.cpp 319-320)
moved by an ulp with it, the candidates' visibility too, and with aligned seams the seam string chosen by
align_seam_points (SeamPlacer.cpp 1239-1383) started at another corner of the tee's stem on the first layer.

Jobs: the single-diameter tee (tests/rust-engine/data/single_diameter_map_tee.stl) on tests/fixtures/calib_base.3mf's
settings (aligned seams) with a second filament for the sparse infill, no skirt, no brim, layer height 0.12, without a
prime tower and with one at 200/200. The whole G-code's SHA-256 and line count are those of a slicer_cli build limited
to one worker (run twice with the same bytes). Fails with SEAM_SEARCH_RADIUS_DOUBLE=0.

Usage: python3 seam_search_radius.py <slicer_cli-rust>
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
    "layer_height": "0.12",
}
CASES = {
    "no-tower": ({"enable_prime_tower": "0"},
                 pin_value(("b13c5c2a56c0f9fc1d34b0197d18b38f168e091833677cef32f78af1b1554015", 22032),
                           ("eeff4e6cff4c07bdc7d1ebcbe5472456231f6a357a9e692fcb45d14deaa257f3", 22028))),
    "tower-200": ({"wipe_tower_x": ["200"], "wipe_tower_y": ["200"]},
                  pin_value(("ecc85e4554dafb656c35c796cdfc0798dce4acb58db4e83d8503ee1b577cb0af", 35681),
                            ("2b78b642e1889524c2ded564b33c629c3aa2fb35950ffd9c04dbc24e4b74275e", 35677))),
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
