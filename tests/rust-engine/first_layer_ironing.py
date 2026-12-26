"""Check the first layer's ironing on the live path (R1050 PATH_TOUCHES_BED_PIN).

`_extrude` takes the first layer's speed, acceleration and flow ratio for a path that touches the bed,
GCode.hpp 716-718 `m_layer->print_z - path.height <= EPSILON` (GCode.cpp 7641-7642, 7686-7689, 7823-7828), and
keeps the acceleration after it only then (6948-6953). With `ironing_type` solid the first layer is ironed; an
ironing path's height is `ironing_flow` percent of the layer (Fill.cpp 1086, 1194), so it does not touch the bed and
prints at the ironing speed and the default acceleration. The port gave every path of the first layer the first
layer's values.

Jobs on tests/fixtures/calib_base.3mf's settings with no skirt and no brim and solid ironing: the single-diameter
tee (tests/rust-engine/data/single_diameter_map_tee.stl), Cube_25.6 (tests/rust-engine/fixtures/Cube_25.6.stl),
the tee with 30% ironing flow. The whole G-code's SHA-256 and line count are those of a slicer_cli build limited to
one worker (run twice with the same bytes). Every case fails with PATH_TOUCHES_BED_PIN=0.

Usage: python3 first_layer_ironing.py <slicer_cli-rust>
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
CUBE = os.path.join(ROOT, "tests/rust-engine/fixtures/Cube_25.6.stl")
PROJECT = os.path.join(ROOT, "tests/fixtures/calib_base.3mf")
BASE = {
    "skirt_loops": "0",
    "brim_type": "no_brim",
}
CASES = {
    "tee": (TEE, "tee.stl", {"ironing_type": "solid"},
            pin_value(("84cac56e49197a4eaa0c3cee45db9f68d2a56d5a738f02d677a39fa3b5944b8a", 9158),
                      ("a85a1fa7d3fec6577e9403ae1ecce61bd2103fcec144149c08d29e242fc6510c", 9154))),
    "cube": (CUBE, "cube.stl", {"ironing_type": "solid"},
             pin_value(("f25b0f58b98b261c17f7e915e8781dae5be10d8a7435b7140e775e0e478550a3", 17565),
                       ("aaf9bfd0fbf6e4f037366f4aedadf1b9c8854852b76d1cc1128b8a3a6bb64ac6", 17561))),
    "tee-ironing-flow-30": (TEE, "tee.stl", {"ironing_type": "solid", "ironing_flow": "30%"},
                            pin_value(("9f89daf8291a1cf35ec03b53330705fa87aa4de4e2055517f63a88883f2cf022", 9158),
                                      ("0d9bad8a6f40b10cea90df72bddb90d081c9a68ed5b5cfcfd87ef75c417b7c89", 9154))),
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
