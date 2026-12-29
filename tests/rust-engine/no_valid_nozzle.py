"""Record or check the refusal of a two-extruder job whose nozzles do not suit the print.

slicer_cli groups the filaments of a printer with two extruders and one nozzle each
(ToolOrdering.cpp 3536-3543, get_recommended_filament_maps). The grouping takes the
per-slot nozzle list (MultiNozzleUtils.cpp build_nozzle_list_from_extruder_nozzles)
and marks every nozzle whose diameter is not the printer's as not installed
(ToolOrdering.cpp 1921-1944); with none installed, FilamentGroup.cpp 1029 throws
"No valid nozzle found. Please check nozzle count." out of Print::process, and
slicer_cli reports it (main.cpp 12324-12330): the slicing_error event of phase
process, the sentence and a hint on stderr, exit 1, no G-code. Jobs: the 25.6 mm
cube on synthetic two-extruder settings (0.4 and 0.6 mm nozzles, Auto For Flush,
one nozzle per extruder), with and without the nozzle inventory, and with one
filament printing and the settings' nozzle map kept (Manual: the throw comes from the
statistics' flush grouping, ToolOrdering.cpp 3622 and 2774-2776).
Compared: the exit status, the slicing_error event line, the stderr lines and
whether a G-code file was written. Pass the CLI executable and --record to
regenerate the vectors from the pinned Bambu CLI.
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
from plate_filament_routing import HARDWARE, PROFILE, ROOT, TWO_MATERIALS  # noqa: E402

MODEL = ROOT / "tests/rust-engine/fixtures/Cube_25.6.stl"
VECTORS = Path(__file__).with_name("data") / "no_valid_nozzle.json"
MATERIALS = dict(TWO_MATERIALS, enable_prime_tower="0", wall_filament="1", sparse_infill_filament="2",
                 solid_infill_filament="2")
# case: (settings changed, keys removed)
CASES = {
    "stats-absent": (dict(HARDWARE, **MATERIALS, filament_map_mode="Auto For Flush",
                          extruder_max_nozzle_count=["1", "1"]), ("extruder_nozzle_stats", "filament_nozzle_map")),
    "stats-present": (dict(HARDWARE, **MATERIALS, filament_map_mode="Auto For Flush",
                           extruder_max_nozzle_count=["1", "1"], extruder_nozzle_stats=["Standard#1", "High Flow#1"]),
                      ("filament_nozzle_map",)),
    # One filament prints, the settings keep their nozzle map: the front end takes Manual
    # (main.cpp 1085-1100) and the grouping keeps the map, then the statistics group the filaments
    # once more for flush (ToolOrdering.cpp 3622, 2774-2776), which throws.
    "manual-one-filament": (dict(HARDWARE, **TWO_MATERIALS, enable_prime_tower="0", wall_filament="1",
                                 sparse_infill_filament="1", solid_infill_filament="1",
                                 filament_map_mode="Auto For Flush", extruder_max_nozzle_count=["1", "1"],
                                 extruder_nozzle_stats=["Standard#1", "High Flow#1"]), ()),
}
HINT = ("Slicing RuntimeError:", "This may indicate missing or incomplete configuration.", "Try using BambuStudio config")


def slice_case(binary, directory, changes, removed):
    directory.mkdir()
    settings = json.loads(PROFILE.read_text())
    settings.update(changes)
    for key in removed:
        settings.pop(key, None)
    profile, output = directory / "settings.json", directory / "out.gcode"
    profile.write_text(json.dumps(settings))
    run = subprocess.run([str(binary), "--config", str(profile), "-o", str(output), str(MODEL)], cwd=directory,
                         capture_output=True, text=True)
    events = [line for line in run.stdout.splitlines() if '"event":"slicing_error"' in line]
    stderr = [line for line in run.stderr.splitlines() if line.startswith(HINT)]
    return {"status": run.returncode, "events": events, "stderr": stderr, "gcode": output.exists()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        actual = {name: slice_case(args.binary.resolve(), Path(tmp) / name, *case) for name, case in CASES.items()}
    if args.record:
        VECTORS.write_text(json.dumps(actual, indent=2) + "\n")
    else:
        expected = json.loads(VECTORS.read_text())
        for name, result in actual.items():
            assert result == expected[name], (name, result, expected[name])


if __name__ == "__main__":
    main()
