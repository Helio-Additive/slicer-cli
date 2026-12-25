"""Record or check the nozzle inventory a settings-file run slices with.

extruder_nozzle_stats (how many nozzles of each flow type each extruder holds)
is read as the file states it, extruder_nozzle_stats_new first; a file without
it gets the printer's extruder_max_nozzle_count nozzles of the
nozzle_volume_type flow per extruder, and the per-slot nozzle keys are derived
from the counts when the file's are not consistent (main.cpp 10069-10187;
BambuStudio.cpp 3804-3825, 4536-4559, 7170-7191). Pass the CLI executable and
--record to regenerate the vectors from the pinned Bambu CLI.
"""
import argparse
import json
from pathlib import Path
import re
import subprocess
import tempfile

from plate_filament_routing import HARDWARE, PROFILE, ROOT, TWO_MATERIALS, VARIANTS, project

MODEL = ROOT / "tests/rust-engine/fixtures/Cube_25.6.stl"
VECTORS = Path(__file__).with_name("data") / "settings_nozzle_stats.json"
KEYS = ("extruder_nozzle_stats", "extruder_nozzle_count", "extruder_nozzle_volume_type",
        "extruder_nozzle_diameter", "extruder_nozzle_slot")
ROWS = re.compile(r"^; (" + "|".join(KEYS) + r") = (.*)$", re.M)
STATS = ("extruder_nozzle_stats", "extruder_nozzle_stats_new")

# The two-nozzle hardware of plate_filament_routing.py over the cube settings,
# whose extruder_max_nozzle_count lists one extruder and whose stats one.
CASES = {
    "absent": ({}, STATS),
    "carried-one": ({}, ()),
    "carried-two": ({"extruder_nozzle_stats": ["Standard#1", "High Flow#1"]}, ()),
    "carried-new": ({"extruder_nozzle_stats": ["Standard#1", "Standard#1"],
                     "extruder_nozzle_stats_new": ["High Flow#1", "Standard#1"]}, ()),
    "one-extruder": ({"nozzle_diameter": ["0.4"], "extruder_max_nozzle_count": ["1"]}, STATS),
    # A two-nozzle project (plate_filament_routing.project) with the file over it.
    "project-file-stats": ({}, ()),
    "project-file-absent": ({}, STATS),
}


def slice_case(binary, directory, changes, drop):
    directory.mkdir()
    settings = json.loads(PROFILE.read_text())
    settings.update(HARDWARE)
    settings.update(TWO_MATERIALS, filament_printable=["3", "3"], filament_extruder_variant=VARIANTS * 2,
                    filament_self_index=["1", "1", "2", "2"], filament_map_mode="Manual",
                    enable_prime_tower="0", filament_start_gcode=["", ""],
                    filament_end_gcode=["", ""], change_filament_gcode="")
    if changes.get("nozzle_diameter") == ["0.4"]:
        for key in HARDWARE:
            if isinstance(HARDWARE[key], list):
                settings[key] = HARDWARE[key][:1]
        settings.update(filament_map=["1", "1"], filament_nozzle_map=["0", "0"])
    settings.update(changes)
    for key in drop:
        settings.pop(key, None)
    profile, output = directory / "settings.json", directory / "cube.gcode"
    profile.write_text(json.dumps(settings))
    model = MODEL
    if directory.name.startswith("project-"):
        model = directory / "cube.3mf"
        project(model, "Manual", "1 2", None, {key: settings[key] for key in (
            "filament_printable", "filament_extruder_variant", "filament_self_index")})
    # --project-settings-as-saved: the project's own settings are what this test is about; the plain call loads a
    # project over the presets the program ships and keeps only what the maker changed (docs/cli-reference.md).
    run = subprocess.run([binary, "--project-settings-as-saved", "--config", profile, "-o", output, model],
                         cwd=directory, capture_output=True, text=True)
    if run.returncode:
        return {"status": run.returncode}
    return {"status": 0, "config": dict(ROWS.findall(output.read_text()))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        actual = {name: slice_case(args.binary.resolve(), Path(tmp) / name, *case)
                  for name, case in CASES.items()}
    if args.record:
        VECTORS.write_text(json.dumps(actual, indent=2) + "\n")
    else:
        expected = json.loads(VECTORS.read_text())
        for name, result in actual.items():
            assert result == expected[name], (name, result, expected[name])


if __name__ == "__main__":
    main()
