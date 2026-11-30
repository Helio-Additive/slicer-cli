"""Record or check the filament maps a two-extruder job that prints with one filament publishes.

slicer_cli groups the filaments the print uses on a printer with two extruders
(ToolOrdering.cpp 2789-2812 and 3530-3543, get_recommended_filament_maps), also when
the settings declare several filaments and every region prints with one of them, and
writes the result back (ToolOrdering.cpp 3601-3614, Print.cpp 3241-3290
update_filament_maps_to_config): filament_map, filament_map_2, filament_nozzle_map and
filament_volume_map in the CONFIG_BLOCK. Jobs: the 25.6 mm cube on synthetic
two-extruder settings that declare two filaments, with the logical and physical
extruders swapped and the settings' nozzle map in physical ids, printed with the first
or the second filament, and with the extruders not swapped, printed with the second.
Compared: the exit status and the four map lines. Pass the CLI executable and
--record to regenerate the vectors from the pinned Bambu CLI.
"""
import argparse
import json
from pathlib import Path
import re
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
from plate_filament_routing import HARDWARE, PROFILE, ROOT, TWO_MATERIALS  # noqa: E402

MODEL = ROOT / "tests/rust-engine/fixtures/Cube_25.6.stl"
VECTORS = Path(__file__).with_name("data") / "published_nozzle_map.json"
KEYS = ["filament_map", "filament_map_2", "filament_nozzle_map", "filament_volume_map"]
BASE = dict(HARDWARE, **TWO_MATERIALS, enable_prime_tower="0", filament_map_mode="Auto For Flush",
            extruder_max_nozzle_count=["1", "1"])


def on(filament):
    return {"wall_filament": filament, "sparse_infill_filament": filament, "solid_infill_filament": filament}


SWAPPED = {"filament_map": ["1", "1"], "filament_nozzle_map": ["1", "0"], "physical_extruder_map": ["1", "0"]}
CASES = {
    "swapped-first": dict(SWAPPED, **on("1")),
    "swapped-second": dict(SWAPPED, **on("2")),
    "second": on("2"),
}


def slice_case(binary, directory, changes):
    directory.mkdir()
    settings = json.loads(PROFILE.read_text())
    settings.update(BASE)
    settings.update(changes)
    profile, output = directory / "settings.json", directory / "out.gcode"
    profile.write_text(json.dumps(settings))
    run = subprocess.run([str(binary), "--config", str(profile), "-o", str(output), str(MODEL)], cwd=directory,
                         capture_output=True, text=True)
    text = output.read_text() if run.returncode == 0 and output.exists() else ""
    maps = {key: m.group(1) for key in KEYS for m in [re.search(rf"^; {key} = (.*)$", text, re.M)] if m}
    return {"status": run.returncode, "maps": maps}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        actual = {name: slice_case(args.binary.resolve(), Path(tmp) / name, change) for name, change in CASES.items()}
    if args.record:
        VECTORS.write_text(json.dumps(actual, indent=2) + "\n")
    else:
        expected = json.loads(VECTORS.read_text())
        for name, result in actual.items():
            assert result == expected[name], (name, result, expected[name])


if __name__ == "__main__":
    main()
