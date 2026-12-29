"""Record or check the result events slicer_cli prints after the export (main.cpp 313-380
`emit_gcode_result_diagnostics`) that the port prints too.

timelapse_warning (main.cpp 364-369): GCodeProcessorResult::timelapse_warning_code, set by GCode::_do_export from the
print's configuration (GCode.cpp 2089-2099): +1 an i3 printer in spiral vase mode, +2 an i3 printer printing by
object, +4 a smooth timelapse without a prime tower (the tower as Print::apply left it: a one-filament job has none).
Jobs: the 25.6 mm cube with the calibration project's settings (X1C, CoreXY): smooth timelapse with the tower off
(fires, 4), smooth timelapse with the tower on in the settings of this one-filament job (fires, 4: the tower is
normalized off), the traditional timelapse (does not fire). Compared: the exit status and the timelapse_warning event
lines.

filament_unprintable (main.cpp 345-357): GCodeProcessorResult::filament_printable_reuslt, set by GCode::_do_export
(GCode.cpp 2117-2127): the first layer's filaments whose first-layer bed temperature on curr_bed_type is 0. Print::validate
refuses a filament whose other-layers temperature is 0 (Print.cpp 1806-1825), so the event needs a first-layer
temperature of 0 under a non-zero one. Job: the cube on the Cool Plate with cool_plate_temp_initial_layer 0 and
cool_plate_temp 35 (fires, filament 0, "cool_plate"); the jobs above do not fire it.

slice_warning (main.cpp 314-323): GCodeProcessorResult::warnings of update_slice_warnings (GCodeProcessor.cpp
6509-6563, from finalize, 2885): the traditional timelapse unsupported (an i3 printer without a generated wipe tower,
GCode.cpp 2101-2106: 10018003 and 1000C003) and the timelapse warning code's bits (10014001, 10014002, 10018004).
Jobs: the smooth timelapse jobs above (10018004); the calibration settings with printer_structure i3 and the
traditional timelapse (no tower: 10018003, 1000C003); the same in spiral vase mode (refused by both); the same
printing by object (adds 10014002 and timelapse code 2).

validation_error (main.cpp 470-490, 12045-12048): a plate Print::validate refuses (Print.cpp 1806-1829: the Cool Plate
with cool_plate_temp 0) exits 1 with the event printed once.

warning (cli_engine_events.cpp 494-507): what a step of the print adds. Job: gyroid infill at 10000 mm/s2 on a printer that
handles its hotends as extruders (GCode.cpp 2199-2203, 7568-7572: PrintStateBase::SlicingInfillHighAccelNoise).

Pass the CLI executable and --record to regenerate the vectors from the pinned Bambu CLI.
"""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[2]
PROJECT = ROOT / "tests/fixtures/calib_base.3mf"
MODEL = ROOT / "tests/rust-engine/fixtures/Cube_25.6.stl"
VECTORS = Path(__file__).with_name("data") / "result_events.json"
KINDS = ('"event":"slice_warning"', '"event":"timelapse_warning"', '"event":"filament_unprintable"', '"event":"validation_error"',
         '"event":"warning","level"')
CASES = {
    "smooth-no-tower": {"timelapse_type": "1", "enable_prime_tower": "0"},
    "smooth-tower-one-filament": {"timelapse_type": "1", "enable_prime_tower": "1"},
    "traditional": {"timelapse_type": "0"},
    "first-layer-bed-zero": {"curr_bed_type": "Cool Plate", "cool_plate_temp_initial_layer": ["0"], "cool_plate_temp": ["35"]},
    "refused-plate-bed-zero": {"curr_bed_type": "Cool Plate", "cool_plate_temp_initial_layer": ["0"], "cool_plate_temp": ["0"]},
    "i3-traditional": {"printer_structure": "i3", "timelapse_type": "0"},
    "i3-spiral": {"printer_structure": "i3", "timelapse_type": "0", "spiral_mode": "1"},
    # R1038: print_sequence "by object" reaches the live configuration (PRINT_SEQUENCE_LOAD_PIN): 10014002 and
    # timelapse code 2 besides the unsupported traditional timelapse.
    "i3-by-object": {"printer_structure": "i3", "timelapse_type": "0", "print_sequence": "by object"},
    "noisy-infill": {"handle_hotend_as_extruder": "1", "sparse_infill_pattern": "gyroid", "sparse_infill_acceleration": ["10000"]},
}
# The warning came with the pin 7aff212.
if os.environ.get("PIN_7AFF212_GCODE") == "0":
    del CASES["noisy-infill"]


def slice_case(binary, directory, changes):
    directory.mkdir()
    with ZipFile(PROJECT) as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    settings.update(changes)
    profile, output, model = directory / "settings.json", directory / "out.gcode", directory / MODEL.name
    profile.write_text(json.dumps(settings))
    shutil.copyfile(MODEL, model)
    run = subprocess.run([str(binary), "--config", str(profile), "-o", str(output), str(model)], cwd=directory,
                         capture_output=True, text=True)
    events = [line for line in run.stdout.splitlines() if any(kind in line for kind in KINDS)]
    return {"status": run.returncode, "events": events}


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
