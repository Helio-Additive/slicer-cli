"""Record or check the plate a settings-file run takes from its printer preset.

A settings file that states no curr_bed_type, with no --curr-bed-type, slices on
the plate the desktop app selects for the printer preset the settings belong to,
and the run reports it (main.cpp 6231-6253, 9701-9736 and 9806-9821;
desktop_presets.cpp 26-70 and 435-500). Pass the CLI executable and --record to
regenerate the vectors from the pinned Bambu CLI.
"""
import argparse
import json
from pathlib import Path
import re
import subprocess
import tempfile
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[2]
PROJECT = ROOT / "tests/fixtures/calib_base.3mf"
MODEL = ROOT / "tests/rust-engine/fixtures/Cube_25.6.stl"
VECTORS = Path(__file__).with_name("data") / "printer_default_plate.json"
BED = re.compile(r"^(; curr_bed_type = .*|M1[49]0 S\d+.*)$", re.M)

# The project's own settings (Bambu Lab X1 Carbon 0.4 nozzle), with the plate
# type removed unless a case states one.
CASES = {
    "stated-preset": {},
    "variant-only": {"printer_settings_id": ""},
    "unknown-preset": {"printer_settings_id": "My X1 Carbon"},
    "stated-plate": {"curr_bed_type": "High Temp Plate"},
    "other-maker": {"printer_model": "Prusa MK3S", "printer_settings_id": "Prusa MK3S 0.4 nozzle"},
    "unknown-model": {"printer_model": "Example printer", "printer_settings_id": "Example printer 0.4 nozzle"},
    # The project's geometry without its settings (main.cpp 8274-8277, 9716-9717).
    "geometry-3mf": {},
}


def slice_case(binary, directory, changes):
    directory.mkdir()
    with ZipFile(PROJECT) as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    settings.pop("curr_bed_type")
    settings.update(changes)
    profile, output = directory / "settings.json", directory / "cube.gcode"
    profile.write_text(json.dumps(settings))
    model = MODEL
    if directory.name == "geometry-3mf":
        model = directory / "cube.3mf"
        with ZipFile(PROJECT) as src, ZipFile(model, "w") as dst:
            for entry in src.infolist():
                if not entry.filename.startswith("Metadata/"):
                    dst.writestr(entry, src.read(entry))
    run = subprocess.run([binary, "--config", profile, "-o", output, model], cwd=directory,
                         capture_output=True, text=True)
    events = [json.loads(line.split(" ", 1)[1]) for line in run.stdout.splitlines()
              if line.startswith("[[SLICER_EVENT]] ") and '"PrinterDefaultPlate"' in line]
    lines = BED.findall(output.read_text())[:3] if run.returncode == 0 else []
    return {"status": run.returncode, "events": events, "gcode": lines}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        actual = {name: slice_case(args.binary.resolve(), Path(tmp) / name, changes)
                  for name, changes in CASES.items()}
    if args.record:
        VECTORS.write_text(json.dumps(actual, indent=2) + "\n")
    else:
        expected = json.loads(VECTORS.read_text())
        for name, result in actual.items():
            assert result == expected[name], (name, result, expected[name])


if __name__ == "__main__":
    main()
