"""Record or check the prime tower setting of a job that prints with one filament.

slicer_cli turns the prime tower off when there is no actual multi-material
printing (main.cpp 10535-10583): a project of one filament, or of several of
one colour all mapped to one extruder; the CONFIG_BLOCK then says
`enable_prime_tower = 0`. Jobs: the calibration cube project (one filament,
enable_prime_tower 1 in its settings), the same with the smooth timelapse and
with the wrapping detection (still off), two filaments of one colour on one
extruder (off) and of two colours (on). Compared: the exit status and the CONFIG_BLOCK
lines of enable_prime_tower, independent_support_layer_height and filament_nozzle_map
(the nozzle each filament was grouped to, written back by the slice, Print.cpp
3241-3262: 0 on this one-nozzle printer whatever the project saved), the start
G-code's G29 bed-mesh area and the CONFIG_BLOCK's keys. Pass the CLI
executable and --record to regenerate the vectors from the pinned Bambu CLI.
"""
import argparse
import json
from pathlib import Path
import re
import subprocess
import tempfile
from zipfile import ZipFile

from pin_vectors import pin_vectors

ROOT = Path(__file__).resolve().parents[2]
PROJECT = ROOT / "tests/fixtures/calib_base.3mf"
# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, single_filament_prime_tower_pin_56a57d0.json from 56a57d0.
VECTORS = pin_vectors(Path(__file__).with_name("data") / "single_filament_prime_tower.json")
KEYS = ["enable_prime_tower", "independent_support_layer_height", "filament_nozzle_map"]
CASES = {
    "one-filament": {},
    "smooth-timelapse": {"timelapse_type": "1"},
    "wrapping-detection": {"enable_wrapping_detection": "1"},
    "two-filaments-one-colour": {"filament_colour": ["#00AE42", "#00AE42"], "filament_map": ["1", "1"]},
    "two-filaments-two-colours": {"filament_colour": ["#00AE42", "#E28C00"], "filament_map": ["1", "1"]},
}


def slice_case(binary, directory, changes):
    directory.mkdir()
    model, output = directory / "cube.3mf", directory / "cube.gcode"
    with ZipFile(PROJECT) as src, ZipFile(model, "w") as dst:
        for entry in src.infolist():
            data = src.read(entry)
            if entry.filename == "Metadata/project_settings.config":
                settings = json.loads(data)
                settings.update(changes)
                data = json.dumps(settings, indent=4).encode()
            dst.writestr(entry, data)
    # --project-settings-as-saved: the project's own settings are what this test is about; the plain call loads a
    # project over the presets the program ships and keeps only what the maker changed (docs/cli-reference.md).
    run = subprocess.run([binary, "--project-settings-as-saved", "-o", output, model], cwd=directory,
                         capture_output=True, text=True)
    text = output.read_text() if run.returncode == 0 and output.exists() else ""
    config = {key: m.group(1) for key in KEYS for m in [re.search(rf"^; {key} = (.*)$", text, re.M)] if m}
    # The start G-code's bed-mesh area (first_layer_print_min/size: the objects and the first layer's
    # hull, the skirt's outer edge included, GCode.cpp 1965-1984, Print.cpp 3013-3015) and the
    # CONFIG_BLOCK's keys.
    mesh = re.findall(r"^\s*(G29 A .*)$", text, re.M)
    block = text[text.find("; CONFIG_BLOCK_START"):text.find("; CONFIG_BLOCK_END")].splitlines()
    return {"status": run.returncode, "config": config, "bed_mesh": mesh, "config_block_keys": sorted(l.split(" = ")[0] for l in block if " = " in l)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        actual = {name: slice_case(args.binary.resolve(), Path(tmp) / name, changes) for name, changes in CASES.items()}
    if args.record:
        VECTORS.write_text(json.dumps(actual, indent=2) + "\n")
    else:
        expected = json.loads(VECTORS.read_text())
        for name, result in actual.items():
            assert result == expected[name], (name, result, expected[name])


if __name__ == "__main__":
    main()
