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

from pin_vectors import pin_value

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
            pin_value(("00450e19306d81d0d775995ac1f151a0f94625cfacda9995633feb13db3dd737", 6756),
                      ("3bab7e23a5683a0e7692c27e523731143b148df660f91701cc075e52384ec6c8", 6752))),
    "cube": (CUBE, "cube.stl", {},
             pin_value(("01bc27529eaab7ec47283ffa7460bb8ae709527349e2aefef1e7bb468061582a", 14472),
                       ("7b2b737128594c5cd89f5fb4abb2433097c2d145eee26c248376430aa998c113", 14468))),
    "tee-detour-2mm": (TEE, "tee.stl", {"max_travel_detour_distance": "2"},
                       pin_value(("8641a8e7130038f3c1282d5c20ecb86a22a4a525df8cd4320033cfeba9ff463d", 6678),
                                 ("3dfe1b31f7523e750f3f0412764e62a42f8b28b596a5924b9fab27a5b97b2e63", 6674))),
    "tee-detour-50-percent": (TEE, "tee.stl", {"max_travel_detour_distance": "50%"},
                              pin_value(("ad93f6a4d8e05bcdda00bc1d31100ab32530ab1f2ead841341a23933d00bec79", 6678),
                                        ("b6d46f333b8039b978afd99e75c7bae196909d118fd782726b76807558165c5a", 6674))),
    "tee-skirt": (TEE, "tee.stl", {"skirt_loops": "2"},
                  pin_value(("02bfdae7c0e06b5786296314999145b6dcf559ce8462666135fb1afdf6fb96e6", 6807),
                            ("666ab3217c39e760204231d35f4173b1218d43904cafe148f3eed6becaabe824", 6803))),
    "tee-brim": (TEE, "tee.stl", {"brim_type": "outer_only", "brim_width": "3"},
                 pin_value(("c441d11d63aaea565f4ae1896b72f1103fabc13ec8a6d0b194ed286aaf67fe7b", 6975),
                           ("5bca8ed24e904b0f313cd40f636ad3b84b7567e6d41de854dab168b4d5316331", 6971))),
    "tee-tower": (TEE, "tee.stl", {"filament_colour": ["#00AE42", "#E28C00"], "filament_map": ["1", "1"],
                                   "sparse_infill_filament": "2", "wipe_tower_x": ["200"], "wipe_tower_y": ["200"]},
                  pin_value(("61324b6a658cc7b1e0b4d57e01fdb47e6b628333f917ddd0c718234fd94a98aa", 21290),
                            ("9f48d50ff39f121463d52879af7518bca54078479e92e954bb91bc8e01333a2c", 21286))),
    "tee-tower-supports": (TEE, "tee.stl", {"filament_colour": ["#00AE42", "#E28C00"], "filament_map": ["1", "1"],
                                            "sparse_infill_filament": "2", "wipe_tower_x": ["200"],
                                            "wipe_tower_y": ["200"], "enable_support": "1",
                                            "support_type": "normal(auto)"},
                           pin_value(("bd86bb7a2d0739d2d4e9c1dac3c5302a86f1d4eed9ce8ac60de0e7d7adb953b9", 24468),
                                     ("a0431857aeddff31a340d2584c43b8d03b7539f1ad255a3e918b85dec07bc34b", 24464))),
    "tee-tower-supports-filament-2": (TEE, "tee.stl", {"filament_colour": ["#00AE42", "#E28C00"],
                                                       "filament_map": ["1", "1"], "sparse_infill_filament": "2",
                                                       "wipe_tower_x": ["200"], "wipe_tower_y": ["200"],
                                                       "enable_support": "1", "support_type": "normal(auto)",
                                                       "support_filament": "2"},
                                      pin_value(("ba57ac3eec5fb5963003593aed9935da4924e76604125d9aefc3d12ba75e5a5e", 25150),
                                                ("c44958598772322861513fc1ad36fa73c60a43810a20d9ba367762859a7233d8", 25146))),
    # a tuple of names: the model once per name, `--slice 1`
    "tees-tower-supports-slice": (TEE, ("tee.stl", "tee2.stl"), {"filament_colour": ["#00AE42", "#E28C00"],
                                                                 "filament_map": ["1", "1"],
                                                                 "sparse_infill_filament": "2",
                                                                 "wipe_tower_x": ["200"], "wipe_tower_y": ["200"],
                                                                 "enable_support": "1",
                                                                 "support_type": "normal(auto)"},
                                  pin_value(("aaf647b82722e93b9569067816bfd775e79c493cc4e42476c03ccb283d5f094e", 32913),
                                            ("928dcaa27584d58c656097aefd301431d7d2da14fdbb8d4ed02137043aeaaca3", 32909))),
    "tees-tower-supports-filament-2-slice": (TEE, ("tee.stl", "tee2.stl"),
                                             {"filament_colour": ["#00AE42", "#E28C00"], "filament_map": ["1", "1"],
                                              "sparse_infill_filament": "2", "wipe_tower_x": ["200"],
                                              "wipe_tower_y": ["200"], "enable_support": "1",
                                              "support_type": "normal(auto)", "support_filament": "2"},
                                             pin_value(("392160c72f906ae07471856db2ef1954fed987a7480b689cc2e97e3dfe9b5151", 33640),
                                                       ("44709551d8c00a845a26603f04e0fdfb685a777154e49d447b53a3f67959fea4", 33636))),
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
