"""Exercise the root CLI's external nozzle-map provenance and plate precedence.

Use the pinned Bambu CLI with --record to regenerate the expected results.
main.cpp 784–791, 848–879, 1023–1107 and 10493–10518.
"""
import argparse
import json
from pathlib import Path
import re
import subprocess
import tempfile

from plate_filament_routing import HARDWARE, PROFILE, ROOT, TWO_MATERIALS, VARIANTS, project

VECTORS = Path(__file__).with_name("data") / "explicit_nozzle_mapping.json"
MAPS = re.compile(r"^; (filament_(?:map(?:_2|_mode)?|nozzle_map|volume_map)) = (.*)$", re.M)


def slice_case(binary, directory, model_kind, plate_mode, value):
    directory.mkdir()
    model, profile, output = (directory / name for name in ("part.3mf", "settings.json", "part.gcode"))
    materials = dict(TWO_MATERIALS, filament_printable=["3", "3"],
                     filament_extruder_variant=VARIANTS * 2, filament_self_index=["1", "1", "2", "2"])
    if model_kind == "stl":
        model = ROOT / "tests/rust-engine/fixtures/Cube_25.6.stl"
    else:
        project(model, plate_mode, "1 2", None, materials)
    settings = json.loads(PROFILE.read_text())
    settings.update(HARDWARE)
    settings.update(materials)
    settings.update(filament_map_mode="Manual", enable_prime_tower="0", wall_filament="1",
                    sparse_infill_filament="1", solid_infill_filament="2", change_filament_gcode="",
                    machine_start_gcode="; START", machine_end_gcode="; END",
                    filament_start_gcode=["", ""],
                    filament_end_gcode=["; HEAD {current_filament_id} {current_extruder_id} {layer_num}"])
    settings.pop("filament_nozzle_map")
    if value is not None:
        settings["filament_nozzle_map"] = value
    profile.write_text(json.dumps(settings))
    external = ["--config", profile] if model_kind != "embedded" else []
    # --project-settings-as-saved: the project's own settings are what this test is about; the plain call loads a
    # project over the presets the program ships and keeps only what the maker changed (docs/cli-reference.md).
    run = subprocess.run([binary, "--project-settings-as-saved", "--verbose", *external, "-o", output, model],
                         cwd=directory, capture_output=True, text=True, check=True)
    log = run.stdout + run.stderr
    # The projects of this test name four variant rows over lists of two values. slicer_cli logs the row it cannot
    # find once per project (PrintConfig.cpp 9857) and slices on; every other error line fails the test.
    errors = [line for line in log.splitlines()
              if "[error]" in line and "update_values_to_printer_extruders] could not found extruder_type" not in line]
    assert not errors, (directory.name, errors)
    result = {"messages": [row for row in log.splitlines() if row.startswith("Nozzle-map ")]}
    if model_kind != "embedded":
        gcode = output.read_text()
        result["config"] = dict(MAPS.findall(gcode))
        result["heads"] = re.findall(r"^; HEAD .*$", gcode, re.M)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    auto = "Auto For Flush"
    cases = [("cross", "3mf", auto, ["0", "1"]), ("uniform", "3mf", auto, ["1", "1"]),
             ("short", "3mf", auto, ["0"]), ("numeric-string", "3mf", auto, "0,+1"),
             ("external-absent", "3mf", auto, None), ("embedded-only", "embedded", auto, None),
             ("plate-manual", "3mf", "Manual", ["1", "0"]), ("stl", "stl", auto, "0,+1")]
    with tempfile.TemporaryDirectory() as tmp:
        actual = {name: slice_case(args.binary.resolve(), Path(tmp) / name, kind, mode, value)
                  for name, kind, mode, value in cases}
    if args.record:
        assert all(len(case["messages"]) == 2 for case in actual.values())
        VECTORS.write_text(json.dumps(actual, indent=2) + "\n")
    else:
        expected = json.loads(VECTORS.read_text())
        for name, result in actual.items():
            assert result == expected[name], (name, result, expected[name])


if __name__ == "__main__":
    main()
