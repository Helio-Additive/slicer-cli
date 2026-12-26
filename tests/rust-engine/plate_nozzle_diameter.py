"""Record or check a plate with one nozzle diameter in multi-diameter mode.

At Bambu Studio 02.09.02.65 (7aff212) a plate whose filaments all print with one nozzle diameter while
multi_nozzle_diameter_mode is on is no longer refused: upstream dropped the check (BambuStudio.cpp 5066-5086 of
02.09.01.70 has none at 7aff212) and so did slicer_cli (src/cli_plate_print.cpp 848-850). The job goes on to the
slice, where the mode's rule lookup (PrintConfig.cpp 166-420, 10989-11017) answers for the printer: the calibration
project's printer has no multi-diameter rule set, so the two calls with the mode on end with a slicing_error and
exit 1, and the call with the mode off slices.
At 02.09.01.70 (56a57d0) slicer_cli refused such a plate (main.cpp 11941-11970): the config_refused event (tag
PlateSingleNozzleDiameter, the plate, the diameter, the sentence and its detail) on stdout, `Error: <sentence>
<detail>` on stderr, exit 1, no G-code. The plate's filaments are main.cpp's arrange_plate_extruders, their
diameters filament_diameter_map's (cli_nozzle_diameter.cpp: a semicolon list does not count).
Jobs: the 25.6 mm cube with the calibration project's settings, mode on, the filament's diameter 0.6; mode off;
mode on with the listed entry "0.4;0.6". Compared: the exit status, the config_refused and slicing_error event
lines, the `Error:` lines on stderr and whether a G-code file was written.
The vectors are the pin's the program answers for: data/plate_nozzle_diameter.json is recorded from slicer_cli of
7aff212, data/plate_nozzle_diameter_pin_56a57d0.json from slicer_cli of 56a57d0, and PIN_7AFF212_CLI=0 (the gate
that gives slicer_cli-rust the front end of 56a57d0) picks the second (pin_vectors.py). Pass the CLI executable and
--record to regenerate the picked file from that pin's Bambu CLI.
"""
import argparse
import json
from pathlib import Path
import subprocess
import tempfile
from zipfile import ZipFile

from pin_vectors import pin_vectors

ROOT = Path(__file__).resolve().parents[2]
PROJECT = ROOT / "tests/fixtures/calib_base.3mf"
MODEL = ROOT / "tests/rust-engine/fixtures/Cube_25.6.stl"
VECTORS = pin_vectors(Path(__file__).with_name("data") / "plate_nozzle_diameter.json", gate="PIN_7AFF212_CLI")
CASES = {
    "one-diameter": {"multi_nozzle_diameter_mode": "1", "filament_diameter_map": ["0.6"]},
    "mode-off": {"multi_nozzle_diameter_mode": "0", "filament_diameter_map": ["0.6"]},
    # R1036: a listed entry ("0.4;0.6") is split by the settings file's load (main.cpp 795-826: escape_strings_cstyle
    # leaves ';' unquoted, set_deserialize splits there), so filament 1 has 0.4 and the plate is refused.
    "listed-diameters": {"multi_nozzle_diameter_mode": "1", "filament_diameter_map": ["0.4;0.6"]},
}


def slice_case(binary, directory, changes):
    directory.mkdir()
    with ZipFile(PROJECT) as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    settings.update(changes)
    profile, output = directory / "settings.json", directory / "out.gcode"
    profile.write_text(json.dumps(settings))
    run = subprocess.run([str(binary), "--config", str(profile), "-o", str(output), str(MODEL)], cwd=directory,
                         capture_output=True, text=True)
    events = [line for line in run.stdout.splitlines()
              if '"event":"config_refused"' in line or '"event":"slicing_error"' in line]
    errors = [line for line in run.stderr.splitlines() if line.startswith("Error:")]
    return {"status": run.returncode, "events": events, "errors": errors, "gcode": output.exists()}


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
