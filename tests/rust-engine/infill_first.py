"""Check `is_infill_first` on the live export (R1052 IS_INFILL_FIRST_LIVE).

GCode::process_layer reads `print.config().is_infill_first` (GCode.cpp 5946) and, off the first layer, prints an
island's infill before its walls (5958-5977: `extrude_infill(print, by_region_specific, false)`, then
`extrude_perimeters(print, by_region_specific)`); the first layer keeps the walls first (5956-5957). The port's
export had the setting hard-coded off.

Jobs on tests/fixtures/calib_base.3mf's settings with `is_infill_first` on and no skirt and no brim unless the case
says so: the single-diameter tee (tests/rust-engine/data/single_diameter_map_tee.stl) and Cube_25.6
(tests/rust-engine/fixtures/Cube_25.6.stl), each also with `reduce_crossing_wall`; the tee with gyroid infill, with
Arachne walls, with normal(auto) supports, with two skirt loops and an outer brim, and with ironing on every solid
surface: the ironing is its own call after the walls (6000 `extrude_infill(print, by_region_specific, true)`;
R1052 INFILL_FIRST_IRONING_AFTER_WALLS). The whole G-code's SHA-256 and line count are those of a slicer_cli build
limited to one worker (run twice with the same bytes). Every case fails with IS_INFILL_FIRST_LIVE=0, and
`tee-ironing` with INFILL_FIRST_IRONING_AFTER_WALLS=0.

`tee-tower-flush-infill` (R1053 PASS_WITHOUT_EXTRUSIONS_NO_INSTANCE): two filaments, the sparse infill with the
second, a prime tower and `flush_into_infill`. On the layer where every sparse infill collection of the tool the
layer starts with is flushed into by the next tool, that tool's pass has nothing binned for it and walks no instance
(GCode.cpp 5542-5543, 5788, 5826-5843): only `; PURGING FINISHED`, no `; OBJECT_ID` line. It fails with that gate
`=0`.

Usage: python3 infill_first.py <slicer_cli-rust>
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
CUBE = os.path.join(ROOT, "tests/rust-engine/fixtures/Cube_25.6.stl")
PROJECT = os.path.join(ROOT, "tests/fixtures/calib_base.3mf")
BASE = {
    "is_infill_first": "1",
    "skirt_loops": "0",
    "brim_type": "no_brim",
}
CASES = {
    "tee": (TEE, "tee.stl", {},
            ("8eba0d5b92640f81e97a0580cc69cc3b4a91db74d447eebaeb143326f7d027cc", 6632)),
    "tee-avoid-crossing": (TEE, "tee.stl", {"reduce_crossing_wall": "1"},
                           ("1ef68428b8d1a27fad2a2909f60ff50ef7c90743daa1997931c2d5ac36cbc48d", 6329)),
    "cube": (CUBE, "cube.stl", {},
             ("0a9cf1b8cd38e6abf6ccaccd4c6b4c23038bc8e04284022969a93d35b99a4b18", 14482)),
    "cube-avoid-crossing": (CUBE, "cube.stl", {"reduce_crossing_wall": "1"},
                            ("7fa86eaadde266ef2c9d23a2f97443c3d7128264739fc7d8975069c726596c1e", 13845)),
    "tee-gyroid": (TEE, "tee.stl", {"sparse_infill_pattern": "gyroid"},
                   ("02ec179836aaf1ac6b00301eac9bfd0124a3e5bdf1565faf1252e26914ab940f", 6876)),
    "tee-arachne": (TEE, "tee.stl", {"wall_generator": "arachne"},
                    ("3fad72818260c080cefbafa304b93fd569ff8b011e379742dcb5420b56a7088c", 6797)),
    "tee-supports": (TEE, "tee.stl", {"enable_support": "1", "support_type": "normal(auto)"},
                     ("73f184755603bbbe9f69649eaaac05985fb39ec2f6342b5b4460c687d2cbd4dd", 9633)),
    "tee-skirt-brim": (TEE, "tee.stl", {"skirt_loops": "2", "brim_type": "outer_only", "brim_width": "3"},
                       ("77cb642e87e5eb961f642decb91e67b099908967feadbf86c279b7109a294c45", 6934)),
    "tee-ironing": (TEE, "tee.stl", {"ironing_type": "solid"},
                    ("3c94bb1b692da257f67f4ef9d772915e2143b731488888bd0ff3bb7c0fbe50b0", 9148)),
    "tee-tower-flush-infill": (TEE, "tee.stl",
                               {"filament_colour": ["#00AE42", "#E28C00"], "filament_map": ["1", "1"],
                                "sparse_infill_filament": "2", "wipe_tower_x": ["200"], "wipe_tower_y": ["200"],
                                "flush_into_infill": "1"},
                               ("ba4ebc5310c44ca73396e887814241bc6ffc11289612445816dd266a01f3847f", 12071)),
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
