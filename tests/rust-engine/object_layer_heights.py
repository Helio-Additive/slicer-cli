"""Record or check the layers of a 3MF object with its own layer height or height ranges.

PrintObject::slice() lays an object's layers from its layer height profile
(PrintObjectSlice.cpp 1099-1109): update_layer_height_profile builds it from the
object's height ranges over the object's own layer height (PrintObject.cpp
3925-3967, Slicing.cpp layer_height_profile_from_ranges), and
generate_object_layers turns it into layers (Slicing.cpp 723-779). A range that
states no layer height keeps the object's, and the run says so
(cli_layer_ranges.cpp, main.cpp 11678-11702, event RangeLayerHeightFilled).
Each case is the calibration cube project with an object setting, a
Metadata/layer_config_ranges.xml or a Metadata/layer_heights_profile.txt added.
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
VECTORS = Path(__file__).with_name("data") / "object_layer_heights.json"
Z_HEIGHT = re.compile(r"^; Z_HEIGHT: (.*)$", re.M)
EXTRUDER = '<metadata key="extruder" value="1"/>'


def ranges(body):
    return ('<?xml version="1.0" encoding="utf-8"?>\n<objects><object id="1">'
            '<range min_z="3" max_z="6">' + body + '</range></object></objects>\n')


OBJECT_HEIGHT = '<metadata key="layer_height" value="0.3"/>'
RANGE_HEIGHT = ranges('<option opt_key="layer_height">0.1</option>')
RANGE_WALLS = ranges('<option opt_key="wall_loops">4</option>')

# A variable layer height profile (Metadata/layer_heights_profile.txt, bbs_3mf.cpp
# 175): pairs of Z and layer height up to the object's top (the cube is 25.6 mm).
PROFILE = "object_id=1|0;0.2;10;0.12;25.6;0.24\n"
# One height outside the nozzle's window: the profile is reset (PrintObject.cpp 3945-3955).
PROFILE_OUT_OF_RANGE = "object_id=1|0;0.2;10;0.5;25.6;0.2\n"

# name: (object metadata, layer_config_ranges.xml, layer_heights_profile.txt)
CASES = {
    "object-height": (OBJECT_HEIGHT, None, None),
    "range-height": (OBJECT_HEIGHT, RANGE_HEIGHT, None),
    "range-height-no-object-height": ("", RANGE_HEIGHT, None),
    "range-settings-only": (OBJECT_HEIGHT, RANGE_WALLS, None),
    "range-settings-only-no-object-height": ("", RANGE_WALLS, None),
    "variable-profile": ("", None, PROFILE),
    "variable-profile-over-object-height": (OBJECT_HEIGHT, None, PROFILE),
    "variable-profile-out-of-range": (OBJECT_HEIGHT, None, PROFILE_OUT_OF_RANGE),
}


def slice_case(binary, directory, object_meta, layer_ranges, profile):
    directory.mkdir()
    model, output = directory / "cube.3mf", directory / "cube.gcode"
    with ZipFile(PROJECT) as src, ZipFile(model, "w") as dst:
        for entry in src.infolist():
            data = src.read(entry)
            if entry.filename == "Metadata/model_settings.config" and object_meta:
                data = data.decode().replace(EXTRUDER, EXTRUDER + object_meta, 1).encode()
            dst.writestr(entry, data)
        if layer_ranges:
            dst.writestr("Metadata/layer_config_ranges.xml", layer_ranges)
        if profile:
            dst.writestr("Metadata/layer_heights_profile.txt", profile)
    run = subprocess.run([binary, "-o", output, model], cwd=directory, capture_output=True, text=True)
    events = [json.loads(line.split(" ", 1)[1]) for line in run.stdout.splitlines()
              if line.startswith("[[SLICER_EVENT]] ") and '"RangeLayerHeightFilled"' in line]
    heights = Z_HEIGHT.findall(output.read_text()) if run.returncode == 0 else []
    return {"status": run.returncode, "events": events, "layers": len(heights), "z_height": heights}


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
            assert result == expected[name], (name, result["layers"], expected[name]["layers"],
                                              result["events"], expected[name]["events"])


if __name__ == "__main__":
    main()
