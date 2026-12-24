"""Check which seam candidates get a visibility (R1048 SEAM_OCCLUSION_ALIGNED_NEAREST).

SeamPlacer.cpp 1505-1519 (SeamPlacer::init) gathers the seam enforcers and blockers for every seam position, but
computes the global occlusion and the candidates' visibility only for aligned and nearest seams; with rear (`back`) and
random seams every candidate keeps the visibility 0 that gather_seam_candidates gives it, so the comparator
(SeamPlacer.cpp 681-712) decides a rear seam between two corners of the same Y by the angle penalty alone. The port had
the two conditions the other way round, and on the tee's crossbar its rear seam went to the left corner where
slicer_cli takes the right one.

Job: the single-diameter tee (tests/rust-engine/data/single_diameter_map_tee.stl) on tests/fixtures/calib_base.3mf's
settings with a second filament for the sparse infill, no skirt, no brim, layer height 0.12, the prime tower at
200/200, seam position back. The whole G-code's SHA-256 and line count are those of a slicer_cli build limited to one
worker (run twice with the same bytes). Fails with SEAM_OCCLUSION_ALIGNED_NEAREST=0.

Usage: python3 seam_visibility_rear.py <slicer_cli-rust>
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
    "wipe_tower_x": ["200"],
    "wipe_tower_y": ["200"],
}
CASES = {
    "back": ({"seam_position": "back"},
             pin_value(("aa40a91f9e41eb55fed895a95e8468a19ee43f08e5e395ba9aba2fc5a0647f71", 35689),
                       ("cf88a1bc8a9af597881694fe26d243fa2bb08828003845ff7e8e9adbffc5f9cc", 35686))),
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
