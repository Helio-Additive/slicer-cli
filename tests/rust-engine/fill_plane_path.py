"""Check that a plane path sparse infill is laid by FillPlanePath (R1048 FILL_PLANE_PATH_PIN).

Fill::new_from_type makes ipOctagramSpiral a FillOctagramSpiral (FillPlanePath.hpp 80-89), which does not override
Fill::fill_surface (FillBase.cpp 99-113): one single-width polyline per island from FillPlanePath::_fill_surface_single
(FillPlanePath.cpp 69-157), aligned to the object's bounding box (84-94), connected with the surface's anchors
(123-126), sorted with the other fills (the base `no_sort()` false). fill/mod.rs folds the plane path patterns into
Concentric, and the port filled them as concentric loops (1,559 sparse infill moves on the tee where slicer_cli has
164; 1,559 against 718 for the Hilbert curve).

Job: the single-diameter tee (tests/rust-engine/data/single_diameter_map_tee.stl) on tests/fixtures/calib_base.3mf's
settings, no skirt, no brim, octagramspiral and hilbertcurve sparse infill. For the octagram spiral the whole G-code's
SHA-256 and line count, for the Hilbert curve (not equal yet: 99.94 % in order, a few coordinates a unit off) the number
of extruding moves under `; FEATURE: Sparse infill`, are those of a slicer_cli build limited to one worker (run twice
with the same bytes). Both fail with FILL_PLANE_PATH_PIN=0.

Usage: python3 fill_plane_path.py <slicer_cli-rust>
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
BASE = {"skirt_loops": "0", "brim_type": "no_brim"}
CASES = {
    "octagram": ({"sparse_infill_pattern": "octagramspiral"},
                 ("sha", pin_value(("86662af4c36aabc6e33ad8b12d3334e54a51153daa6e65b213876e1dfba8c842", 6441),
                                   ("f696ac176eb9b70fe5611b4257402441e4119ea6489cdd71ffad2c061e7e80b7", 6437)))),
    "hilbert": ({"sparse_infill_pattern": "hilbertcurve"}, ("moves", 718)),
}


def sparse_infill_moves(path):
    count, on = 0, False
    with open(path) as fh:
        for line in fh:
            if line.startswith("; FEATURE:"):
                on = line.strip() == "; FEATURE: Sparse infill"
                continue
            if line.startswith("; CHANGE_LAYER") or line.startswith("; LAYER_CHANGE"):
                on = False
                continue
            if on and line.startswith("G1") and " E" in line and "E-" not in line:
                count += 1
    return count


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
            kind, value = want
            if kind == "sha":
                data = open(out, "rb").read()
                got = (hashlib.sha256(data).hexdigest(), data.count(b"\n"))
                if got != value:
                    print(f"FAIL {name}: sha256 / lines {got}, want {value}")
                    failures += 1
                else:
                    print(f"ok {name}: slicer_cli's G-code byte for byte")
                continue
            got = sparse_infill_moves(out)
            if got != value:
                print(f"FAIL {name}: {got} sparse infill moves, slicer_cli has {value}")
                failures += 1
            else:
                print(f"ok {name}: {got} sparse infill moves as slicer_cli")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
