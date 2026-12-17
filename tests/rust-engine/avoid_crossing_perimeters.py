"""Check `reduce_crossing_wall` on the live travels (R1051 AVOID_CROSSING_PERIMETERS_LIVE).

GCode::travel_to (GCode.cpp 8198-8340) asks AvoidCrossingPerimeters::travel_to (AvoidCrossingPerimeters.cpp
1366-1448) for a path around the layer's boundaries when a travel is longer than retraction_minimum_travel, decides
on the retraction again for that path, drops the wipe the planner found unnecessary (8236), plans once more after a
wipe moved the nozzle (8243-8251) and writes the path point by point (8311-8334). The planner is initialised per
object layer (5837-5840), takes the external boundaries for the first travel to an object copy (5867-5872) and for
the skirt and the brim (5763-5785, 5928-5934), and `max_travel_detour_distance` bounds the detour as a length or as
a percentage of the direct travel (AvoidCrossingPerimeters.cpp 1424-1432). The port's live travels were straight.

Jobs on tests/fixtures/calib_base.3mf's settings with `reduce_crossing_wall` on: the single-diameter tee
(tests/rust-engine/data/single_diameter_map_tee.stl) and Cube_25.6 (tests/rust-engine/fixtures/Cube_25.6.stl) with
no skirt and no brim, the tee with a detour limit of 2 mm and of 50%, with two skirt loops, with an outer brim, and
the tee with two filaments and a prime tower (R1052 TOWER_TRAVELS_AVOID_CROSSING): WipeTowerIntegration::append_tcr's
travels are GCode::travel_to calls, the one to the tower on the external boundaries (GCode.cpp 793
`use_external_mp_once`), the first after a filament change straight (1182 `disable_once`), the first travel back to
the object on the external boundaries again (1376). The whole G-code's SHA-256 and line count are those of a
slicer_cli build limited to one worker (run twice with the same bytes). Every case fails with
AVOID_CROSSING_PERIMETERS_LIVE=0, and `tee-tower` with TOWER_TRAVELS_AVOID_CROSSING=0.

`tee-tower-supports` (R1053 ACP_INIT_LAYER_EVERY_PASS): the tower job with normal(auto) supports. The planner is
initialised for every instance of every extruder's pass (GCode.cpp 5829-5840), which clears its boundaries
(AvoidCrossingPerimeters.cpp 1452-1455): the pass that starts with the supports builds the inner boundary from the
support layer (default spacing and the layer below, 503-506, 1130-1133), not from the object layer an earlier pass
of the layer travelled on. It fails with that gate `=0`.

`tee-tower-supports-filament-2` (R1054 IS_OBJ_OVERRIDDABLE_FLUSH_FLAGS): that job with `support_filament` 2 (the
interface on any filament, `flush_into_support` on, `flush_into_infill` off). The object's sparse infill does not
make a layer overridable when the object flushes into neither its infill nor itself (ToolOrdering.cpp 3874-3883),
and a base-only support layer of a set filament does not either (3886-3900), so only the layers with an interface
run the `print_wipe_extrusions` round (GCode.cpp 5826-5828). It fails with that gate `=0`.

`tees-tower-supports-slice` (R1055 ACP_INIT_LAYER_AFTER_PASS_TOWER): the tee twice (`--slice 1`, two model files)
with the tower and normal(auto) supports. An extruder's tool change and tower visit come before its pass's instance
loop (GCode.cpp 5700-5790), and the planner is initialised for the pass's first instance after them (5837-5840), so
the boundaries a tower travel built are cleared and the instance's supports build theirs from the support layer. It
fails with that gate `=0`.

`tees-tower-supports-filament-2-slice` (R1055 SEVERAL_OBJECTS_MIXED_SUPPORTS): that job with `support_filament` 2
and the interface on any filament. Several objects whose supports have one filament set and the other "don't care"
share the tool loop as one object's do (GCode.cpp 5367-5401); without it the print was written with one tool. It
fails with that gate `=0`, and with ACP_INIT_LAYER_AFTER_PASS_TOWER `=0`.

Usage: python3 avoid_crossing_perimeters.py <slicer_cli-rust>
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
    "reduce_crossing_wall": "1",
    "skirt_loops": "0",
    "brim_type": "no_brim",
}
CASES = {
    "tee": (TEE, "tee.stl", {},
            ("d67bd49cf25ae55134f60c21d40528dd704469cd68f1ab401988168f5804417b", 6752)),
    "cube": (CUBE, "cube.stl", {},
             ("dfcf0b837791e45e34bfbc635089cf18ac7c716a1ec02f93bd38e8df7fa244fb", 14468)),
    "tee-detour-2mm": (TEE, "tee.stl", {"max_travel_detour_distance": "2"},
                       ("0bca583b15289b1c4356dbe50e13b29091d1478e8334d8e648a2329abd5fd366", 6674)),
    "tee-detour-50-percent": (TEE, "tee.stl", {"max_travel_detour_distance": "50%"},
                              ("d8f1dffcfc0fde5bd8e7e705a5ffede7724062b2af556bd1e174e510a51e06d4", 6674)),
    "tee-skirt": (TEE, "tee.stl", {"skirt_loops": "2"},
                  ("026c8a050556aa45deea9c87422a1c3ecef96f98f9fbde05df73db4c97b03fda", 6803)),
    "tee-brim": (TEE, "tee.stl", {"brim_type": "outer_only", "brim_width": "3"},
                 ("e9b9d49111affc6b864d06d7979c459560db34e7149b6ac3b437141de099ca5f", 6971)),
    "tee-tower": (TEE, "tee.stl", {"filament_colour": ["#00AE42", "#E28C00"], "filament_map": ["1", "1"],
                                   "sparse_infill_filament": "2", "wipe_tower_x": ["200"], "wipe_tower_y": ["200"]},
                  ("f3436e406deed0ef38cd7e8cc1d1ec7d61ae2c52336c690899dbd31dd32cc6ff", 21286)),
    "tee-tower-supports": (TEE, "tee.stl", {"filament_colour": ["#00AE42", "#E28C00"], "filament_map": ["1", "1"],
                                            "sparse_infill_filament": "2", "wipe_tower_x": ["200"],
                                            "wipe_tower_y": ["200"], "enable_support": "1",
                                            "support_type": "normal(auto)"},
                           ("a7fa4f3e09b811045d2d7557dcc4302259639ddfc7337529a1351377571105e0", 24464)),
    "tee-tower-supports-filament-2": (TEE, "tee.stl", {"filament_colour": ["#00AE42", "#E28C00"],
                                                       "filament_map": ["1", "1"], "sparse_infill_filament": "2",
                                                       "wipe_tower_x": ["200"], "wipe_tower_y": ["200"],
                                                       "enable_support": "1", "support_type": "normal(auto)",
                                                       "support_filament": "2"},
                                      ("1aa6e0b65363df588c8f7e512e66271d5e4a89455c753ecf0ee104b6e03651a4", 25146)),
    # a tuple of names: the model once per name, `--slice 1`
    "tees-tower-supports-slice": (TEE, ("tee.stl", "tee2.stl"), {"filament_colour": ["#00AE42", "#E28C00"],
                                                                 "filament_map": ["1", "1"],
                                                                 "sparse_infill_filament": "2",
                                                                 "wipe_tower_x": ["200"], "wipe_tower_y": ["200"],
                                                                 "enable_support": "1",
                                                                 "support_type": "normal(auto)"},
                                  ("225b52ad92dca9c3025142ad826a33eb4a4bd183d6b94c0bd5524ba4ea50ca30", 32909)),
    "tees-tower-supports-filament-2-slice": (TEE, ("tee.stl", "tee2.stl"),
                                             {"filament_colour": ["#00AE42", "#E28C00"], "filament_map": ["1", "1"],
                                              "sparse_infill_filament": "2", "wipe_tower_x": ["200"],
                                              "wipe_tower_y": ["200"], "enable_support": "1",
                                              "support_type": "normal(auto)", "support_filament": "2"},
                                             ("313e2e76c19b21741d7db058ba963065ca859de12dd70d244e9f7e3d9a60e05e",
                                              33636)),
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
            if isinstance(model_name, tuple):
                for one in model_name:
                    shutil.copyfile(model, os.path.join(tmp, one))
                args, out_name = ["--config", "settings.json", "--slice", "1", *model_name], "plate_1.gcode"
            else:
                shutil.copyfile(model, os.path.join(tmp, model_name))
                args, out_name = ["--config", "settings.json", "-o", "out.gcode", model_name], "out.gcode"
            run = subprocess.run([binary, *args], cwd=tmp, capture_output=True, text=True)
            out = os.path.join(tmp, out_name)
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
