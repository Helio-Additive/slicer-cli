"""Record or check what a settings file's filament overrides do to the G-code.

slicer_cli hands the print every filament override of an extruder retraction key
(PrintApply.cpp 229-246 print_config_diffs -> PrintConfig.cpp 10601-10635
compute_filament_override_value; the keys are PrintConfig.cpp 7604-7620): one row per
filament, a nil row keeping the printer's value. A key the settings file lacks comes
from set_default_config (main.cpp 1111-1376), so a file without filament_wipe prints
without wipes. Jobs: the 25.6 mm cube with the calibration project's X1C settings as
the settings file, without filament_wipe / filament_z_hop / filament_retraction_speed,
with a filament wipe distance and retract-before-wipe, and with
filament_retract_when_changing_layer off. Compared: the exit status, the number of
lines and the SHA-256 of the G-code without its M73 lines, and the wipe and retraction
counts. Pass the CLI executable and --record to regenerate the vectors from the pinned
Bambu CLI.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile
from zipfile import ZipFile

from pin_vectors import pin_vectors

ROOT = Path(__file__).resolve().parents[2]
PROJECT = ROOT / "tests/fixtures/calib_base.3mf"
MODEL = ROOT / "tests/rust-engine/fixtures/Cube_25.6.stl"
# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, filament_overrides_pin_56a57d0.json from 56a57d0.
VECTORS = pin_vectors(Path(__file__).with_name("data") / "filament_overrides.json")
# case: (settings changed, keys removed)
CASES = {
    "without-overrides": ({}, ("filament_wipe", "filament_z_hop", "filament_retraction_speed")),
    "wipe-distance": ({"filament_wipe_distance": ["3"], "filament_retract_before_wipe": ["50%"]}, ()),
    # No retraction at the layer change: the position is unclear after the timelapse block (GCode.cpp
    # 4789-4790), so every first travel, the brim's included, goes in XY and then in Z.
    "no-layer-change-retraction": ({"filament_retract_when_changing_layer": ["0"]}, ()),
}


def slice_case(binary, directory, changes, removed):
    directory.mkdir()
    with ZipFile(PROJECT) as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    settings.update(changes)
    for key in removed:
        settings.pop(key, None)
    profile, output = directory / "settings.json", directory / "out.gcode"
    profile.write_text(json.dumps(settings))
    run = subprocess.run([str(binary), "--config", str(profile), "-o", str(output), str(MODEL)], cwd=directory,
                         capture_output=True, text=True)
    if run.returncode or not output.exists():
        return {"status": run.returncode}
    lines = [line for line in output.read_text().splitlines() if not line.startswith("M73")]
    return {"status": 0, "lines": len(lines), "sha256": hashlib.sha256("\n".join(lines).encode()).hexdigest(),
            "wipes": sum(line.startswith("; WIPE_START") for line in lines),
            "retractions": sum(line.startswith("G1 E-") for line in lines)}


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
