"""Check the anchors of a concentric and of a line sparse infill (R1048 FILL_ANCHOR_CONCENTRIC_PIN, FILL_ANCHOR_LINE_PIN).

Layer::generate_sparse_infill_polylines_for_anchoring (Fill.cpp 869-978) lays the lower layer's sparse infill with the
region's own filler; for ipConcentric that is FillConcentric::fill_surface (FillBase.cpp 99-113, FillConcentric.cpp
18-64, `params.use_arachne` false): the loops split at the point nearest the last one and clipped by `loop_clipping`,
not connected again; for ipLine FillLine's (FillBase.cpp 44 and 99-113, FillLine.cpp 10-120), not connected either.
A floating vertical shell above reads them, offset by half the infill width, as
`lower_sparse_polys` (Fill.cpp 728-765), which decide where FillFloatingConcentric starts its loops. The port laid them
with a generic helper (a line infill as a rectilinear one) and connected them, so the tee's floating shell loop
started one vertex further on.

Jobs: the single-diameter tee (tests/rust-engine/data/single_diameter_map_tee.stl) on tests/fixtures/calib_base.3mf's
settings, no skirt, no brim, concentric sparse infill at the default density and at 35 %, and line sparse infill. The
whole G-code's SHA-256 and line count are those of a slicer_cli build limited to one worker (run twice with the same
bytes). The concentric cases fail with FILL_ANCHOR_CONCENTRIC_PIN=0, the line case with FILL_ANCHOR_LINE_PIN=0.

Usage: python3 fill_anchor_patterns.py <slicer_cli-rust>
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
    "concentric": ({"sparse_infill_pattern": "concentric"},
               pin_value(("8f42350df900f68bd95f33eb853ea7be8b072f9ced92ffe2d3ec87bcbd208bb5", 6554),
                         ("2da17f18df7adcf80160fb0dab944953b15f70b9702cf31bbbf9757eb3425563", 6550))),
    "concentric-35": ({"sparse_infill_pattern": "concentric", "sparse_infill_density": "35%"},
                  pin_value(("cef9161e895045318bbd6358907cc1b4de29aeaf33ea7825a5e28021e0d89743", 6950),
                            ("ab59667ce319ee0cf0b4aa515f1f1b6f3e3fb2a1dda844f58ab759949c83ef2a", 6946))),
    "line": ({"sparse_infill_pattern": "line"},
             pin_value(("b06bd6743805c87cdc0611ed5a30daf132affac587efade25d1cd8a2cf58c30c", 6469),
                       ("17f7ca40957a452c402363abb4ffacee9560712db1944d3dace75c3f4316c7d8", 6465))),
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
