"""Record or check the refusal of a plate with one nozzle diameter in multi-diameter mode.

slicer_cli (Bambu build, main.cpp 11941-11970; BambuStudio.cpp 5066-5086 at
v02.09.01.70) refuses a plate whose filaments all print with one nozzle diameter
when multi_nozzle_diameter_mode is on: the config_refused event (tag
PlateSingleNozzleDiameter, the plate, the diameter, the sentence and its detail) on
stdout, `Error: <sentence> <detail>` on stderr, exit 1, no G-code. The plate's
filaments are main.cpp's arrange_plate_extruders, their diameters
filament_diameter_map's (cli_nozzle_diameter.cpp: a semicolon list does not count).
Jobs: the 25.6 mm cube with the calibration project's settings, mode on, the
filament's diameter 0.6 (refused); mode off (not refused); mode on with the listed entry "0.4;0.6" (refused, 0.4). Compared: the exit status, the config_refused event lines,
the `Error:` lines on stderr and whether a G-code file was written. Pass the CLI
executable and --record to regenerate the vectors from the pinned Bambu CLI.
"""
import argparse
import json
from pathlib import Path
import subprocess
import tempfile
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[2]
PROJECT = ROOT / "tests/fixtures/calib_base.3mf"
MODEL = ROOT / "tests/rust-engine/fixtures/Cube_25.6.stl"
VECTORS = Path(__file__).with_name("data") / "plate_nozzle_diameter.json"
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
    events = [line for line in run.stdout.splitlines() if '"event":"config_refused"' in line]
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
