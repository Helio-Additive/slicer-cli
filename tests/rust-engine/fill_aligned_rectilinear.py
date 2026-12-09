"""Check the aligned rectilinear fill (R1048 FILL_ALIGNED_RECTILINEAR).

Fill::new_from_type makes ipAlignedRectilinear a FillAlignedRectilinear (FillBase.cpp 45), which overrides
`_layer_angle` to 0 (FillRectilinear.hpp 36-44): its lines keep the same direction on every layer, where a rectilinear
fill turns them a quarter on every other layer (FillBase.hpp `_layer_angle`, FillBase.cpp 233). The port folded the
pattern into rectilinear and turned the lines of the odd layers.

Jobs: the single-diameter tee (tests/rust-engine/data/single_diameter_map_tee.stl) on tests/fixtures/calib_base.3mf's
settings, no skirt, no brim, with alignedrectilinear as the top surface pattern, the internal solid infill pattern and
the sparse infill pattern in turn. The whole G-code's SHA-256 and line count are those of a slicer_cli build limited to
one worker (run twice with the same bytes). Each fails with FILL_ALIGNED_RECTILINEAR=0.

Usage: python3 fill_aligned_rectilinear.py <slicer_cli-rust>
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
PROJECT = os.path.join(ROOT, "tests/fixtures/calib_base.3mf")
BASE = {
    "skirt_loops": "0",
    "brim_type": "no_brim",
}
CASES = {
    "top": ({"top_surface_pattern": "alignedrectilinear"},
            ("2c65377334b76d5d8035b9ab2e385d0fcbcbe27805e34cfaa8627754938650b7", 6639)),
    "internal-solid": ({"internal_solid_infill_pattern": "alignedrectilinear"},
                       ("c68d0dcb74941156d968bd91ef8a88122eef091e5fbca067e6a4ecd9144e7f87", 6650)),
    "sparse": ({"sparse_infill_pattern": "alignedrectilinear"},
               ("b5f943df8229e42779a9cb1f05e1cbebdb7cfde3672069f5342c0a16c9fa7459", 6613)),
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
