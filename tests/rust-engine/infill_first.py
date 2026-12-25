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

from pin_vectors import pin_value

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
            pin_value(("c4861ed1dc539164857a511e0294f0fcabd93b7a02ca6a3b90dc708e0299dd32", 6636),
                      ("6c425365e507bb812adeb3633ff9d03c19b507a0b5b2a4e46d97116b525c8eab", 6632))),
    "tee-avoid-crossing": (TEE, "tee.stl", {"reduce_crossing_wall": "1"},
                           pin_value(("0327058180934203caecd559a7af63766dfccff48b625a989bcab1b3466416a5", 6333),
                                     ("db2a89e70e1cde14b28bbf885640c5eb876056ec7048295829ff5b27e2a7004a", 6329))),
    "cube": (CUBE, "cube.stl", {},
             pin_value(("116b9eede43dad5e105add07a78e9f3d70c7bb732de7076a9b2cf63822373744", 14486),
                       ("856fcb00acedd80e9460d749178a779eef53abdfaefa89ba678c68763df885fc", 14482))),
    "cube-avoid-crossing": (CUBE, "cube.stl", {"reduce_crossing_wall": "1"},
                            pin_value(("89ed90dcbb13b7e1fa064825625ccb8547c1fe9096184afc2e3362eea96ccc8e", 13849),
                                      ("ba8d2ab41a37c4c2ecd45bc62d3e9cb1693e360590650ef49780df6d2b6b4613", 13845))),
    "tee-gyroid": (TEE, "tee.stl", {"sparse_infill_pattern": "gyroid"},
                   pin_value(("7a41f57c3b567578e14b15a1422bc1a38a94b49514e01d53298d0d65cb2872a2", 6880),
                             ("52f5a60c5322fa71fe094ae206e92b7176df6ea352b7268dd8872a0fe31d9086", 6876))),
    "tee-arachne": (TEE, "tee.stl", {"wall_generator": "arachne"},
                    pin_value(("0c3c60577accda8cc4506545ba5eb16d085511a89c2c94eb499f8a6bf035ad9b", 6801),
                              ("00366744b6decf2d2e085d9814458890d851a3ad18e8a7567050f8d56b1dc7af", 6797))),
    "tee-supports": (TEE, "tee.stl", {"enable_support": "1", "support_type": "normal(auto)"},
                     pin_value(("6b2bc5c0e9022f6d3a6c78f187525bcf7acd44dd9efa8760c7f1c54d95ab928d", 9637),
                               ("f60106f3a7969e5bc9cbaafd1918eb8c7b756b19b08a4d84d485c51ca7b3ca70", 9633))),
    "tee-skirt-brim": (TEE, "tee.stl", {"skirt_loops": "2", "brim_type": "outer_only", "brim_width": "3"},
                       pin_value(("6735197da186844cbad726d2d6c43ed104f3d8e0ea68b19dd9df004c7d04e2e8", 6938),
                                 ("7f8ca6dc8528c441e35e01b045ba6e8c5f9a210f0ddcc94839c68f663bae7fc8", 6934))),
    "tee-ironing": (TEE, "tee.stl", {"ironing_type": "solid"},
                    pin_value(("b6636427e5bfd9e9bef4f486c379be6de922a600f45e3773db975a06de57ff6b", 9152),
                              ("49aecc526243a5ef82aaed4d1602cdd2d7e102aadcc818fb2f97b892d905052d", 9148))),
    "tee-tower-flush-infill": (TEE, "tee.stl",
                               {"filament_colour": ["#00AE42", "#E28C00"], "filament_map": ["1", "1"],
                                "sparse_infill_filament": "2", "wipe_tower_x": ["200"], "wipe_tower_y": ["200"],
                                "flush_into_infill": "1"},
                               pin_value(("f6ceca3f19dec0721f47d5952af023c262adc987971026150adee93f2683593c", 12075),
                                         ("bb7c667a5b4ad642b15fd35e0402b691ebddaee9d801515da221b2ff33668e78", 12071))),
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
