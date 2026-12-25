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

from pin_vectors import pin_value

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
TEE = os.path.join(ROOT, "tests/rust-engine/data/single_diameter_map_tee.stl")
PROJECT = os.path.join(ROOT, "tests/fixtures/calib_base.3mf")
BASE = {
    "skirt_loops": "0",
    "brim_type": "no_brim",
}
CASES = {
    "top": ({"top_surface_pattern": "alignedrectilinear"},
            pin_value(("0e2fb9ec44fb3dc892f8c6a02a4a34cf2bc8d2390d2995e986f9d22d15617718", 6643),
                      ("bd72466e55b514c2182f29b23a546479cfe36254b25b3653b173d092763438a3", 6639))),
    "internal-solid": ({"internal_solid_infill_pattern": "alignedrectilinear"},
                       pin_value(("bf65e038a70e70b32810db498240d9e1dadfd6a0bf43177d516daf1b0d38eafe", 6654),
                                 ("410a2f23d663d622579b2ce7b2746b31788cffff87b83a0424a9f7cf6f58242a", 6650))),
    "sparse": ({"sparse_infill_pattern": "alignedrectilinear"},
               pin_value(("cafa39c5b08f2a1ed78109bf3ad0d578597d36f94635fb73d740f158a15dd071", 6617),
                         ("496bbfd3ef737005f13d304287c4f78927c00d544b82a1cbc110824fa5b717cc", 6613))),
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
