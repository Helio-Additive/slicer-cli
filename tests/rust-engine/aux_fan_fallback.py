"""Record or check the optional auxiliary fan's settings of a settings-file run.

slicer_cli reads a settings file with ConfigBase::load_from_json, which lets the
optional auxiliary fan's four keys fall back to the standard fan's when the file
sets the standard key and not the optional one (Config.cpp 43-48, 1111-1131),
copies an old file's close_fan_the_first_x_layers to
close_additional_fan_first_x_layers (1088-1106), and adds the new keys to
different_settings_to_system wherever it names the old ones. Jobs: the 25.6 mm
cube with the calibration project's X1C settings as the settings file (no
optional fan keys), the same with optional_cooling_fan_speed set (kept), and
with the old key close_fan_the_first_x_layers in place of the new one.
Compared: the exit status and the CONFIG_BLOCK lines of the keys involved.
Pass the CLI executable and --record to regenerate the vectors from the pinned
Bambu CLI.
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
VECTORS = Path(__file__).with_name("data") / "aux_fan_fallback.json"
KEYS = ["additional_cooling_fan_speed", "optional_cooling_fan_speed", "close_additional_fan_first_x_layers",
        "close_optional_fan_first_x_layers", "first_x_layer_fan_speed", "first_x_layer_optional_fan_speed",
        "additional_fan_full_speed_layer", "optional_fan_full_speed_layer", "close_fan_the_first_x_layers",
        "different_settings_to_system"]


def legacy(settings):
    settings["close_fan_the_first_x_layers"] = settings.pop("close_additional_fan_first_x_layers", ["2"])
    settings["different_settings_to_system"] = ["close_fan_the_first_x_layers;additional_cooling_fan_speed", "", ""]


CASES = {
    "standard-keys-only": lambda s: None,
    "optional-set": lambda s: s.update({"optional_cooling_fan_speed": ["35"]}),
    "old-close-fan-key": legacy,
}


def slice_case(binary, directory, change):
    directory.mkdir()
    with ZipFile(PROJECT) as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    change(settings)
    profile, output = directory / "settings.json", directory / "cube.gcode"
    profile.write_text(json.dumps(settings))
    run = subprocess.run([binary, "--config", profile, "-o", output, MODEL], cwd=directory, capture_output=True, text=True)
    text = output.read_text() if run.returncode == 0 and output.exists() else ""
    config = {key: m.group(1) for key in KEYS for m in [re.search(rf"^; {key} = (.*)$", text, re.M)] if m}
    return {"status": run.returncode, "config": config}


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
