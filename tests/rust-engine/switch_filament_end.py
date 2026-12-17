"""Check the no-tower filament-end sequences against the pinned Bambu CLI.

Run with the native executable and --record to regenerate the vectors.
GCode.cpp 8685–8706 uses the *departing* filament at the current layer.
GCodeWriter.cpp 1081–1090 initializes its physical extruder from nozzle 0.
"""
import argparse
import json
from pathlib import Path
import subprocess
import tempfile

from plate_filament_routing import HARDWARE, PROFILE, TWO_MATERIALS, VARIANTS, project

VECTORS = Path(__file__).with_name("data") / "switch_filament_end.json"
MARK = "; ENDROW"
FIELDS = ("f{current_filament_id} e{current_extruder_id} n{current_nozzle_id} "
          "l{layer_num} g{current_extruder} d{nozzle_diameter_at_nozzle_id[current_nozzle_id]} "
          "type{nozzle_volume_types[current_nozzle_id]}")


def slice_case(binary, root, name, slots, end_rows):
    directory = root / name
    directory.mkdir()
    model, settings, out = (directory / n for n in ("part.3mf", "settings.json", "part.gcode"))
    materials = dict(TWO_MATERIALS, filament_printable=["3", "3"],
                     filament_extruder_variant=[VARIANTS[int(s) - 1] for s in slots.split()])
    project(model, "Manual", slots, None, materials)
    profile = json.loads(PROFILE.read_text())
    profile.update(HARDWARE)
    profile.update(materials)
    profile.update(enable_prime_tower="0", filament_map_mode="Manual", wall_filament="1",
                   sparse_infill_filament="1", solid_infill_filament="2",
                   filament_start_gcode=["", ""], filament_end_gcode=end_rows,
                   change_filament_gcode="", machine_start_gcode="; START", machine_end_gcode="; END")
    settings.write_text(json.dumps(profile))
    run = subprocess.run([binary, "--config", settings, "-o", out, model], cwd=directory,
                         text=True, capture_output=True, check=True)
    assert "[error]" not in run.stderr, (name, run.stderr)
    return [line for line in out.read_text().splitlines() if line.startswith(MARK)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    indexed = [f"{MARK} s{i} {FIELDS}" for i in range(2)]
    cases = [
        ("forward", "1 2", indexed),
        ("inverted", "2 1", indexed),
        ("first-row-fallback", "2 1", [f"{MARK} {FIELDS}"]),
        ("empty-multiline", "1 2", ["", f"{MARK} {FIELDS}\n{MARK} second l{{layer_num}}\n"]),
        ("empty", "2 1", ["", ""]),
    ]
    with tempfile.TemporaryDirectory() as tmp:
        actual = {name: slice_case(args.binary.resolve(), Path(tmp), name, slots, rows)
                  for name, slots, rows in cases}
    if args.record:
        assert all(len(rows) > 1 for name, rows in actual.items() if name != "empty")
        assert not actual["empty"]
        VECTORS.write_text(json.dumps(actual, indent=2) + "\n")
    else:
        expected = json.loads(VECTORS.read_text())
        for name, rows in actual.items():
            assert rows == expected[name], (name, rows, expected[name])


if __name__ == "__main__":
    main()
