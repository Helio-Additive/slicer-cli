"""Record or check the filament_map_limited and gcode_check events.

slicer_cli prints {"event":"filament_map_limited","limit_filament_maps":[...],...} (main.cpp 371-379) when the
export's GCodeProcessorResult carries limit_filament_maps: GCode.cpp 2129-2139 runs
GCodeProcessor::check_multi_extruder_gcode_valid (GCodeProcessor.cpp 1785-1963) whenever the print has a nozzle
grouping, between processing the G-code and finalize; bit i of a filament's entry says extruder i cannot print it
(an extruder's unprintable area or printable height, a physically unprintable filament type). Jobs: the 25.6 mm cube
with the calibration project's settings (X1C, one filament: [0]); the tee with the H2D settings of
single_diameter_map.py (two extruders, eight filaments, sparse infill on filament 2); calib_base.3mf with the same H2D settings and its
cube moved to x 12.8 mm, into the strip the second extruder cannot reach (extruder_printable_area 25..350): filament 1
gets bit 1 ([2, 0, ...]); calib_base.3mf on the H2D settings with the first extruder's printable height lowered to
20 mm (under the 25.6 mm cube): the gcode_check event (main.cpp 270-310: error_code 2, the height error of filament 0)
and bit 0 ([1, 0, ...]). Compared: the exit status and
the gcode_check and filament_map_limited event lines. Pass the CLI executable and --record to regenerate the vectors from the pinned
Bambu CLI.
"""
import argparse
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
from zipfile import ZIP_DEFLATED, ZipFile

ROOT = Path(__file__).resolve().parents[2]
DATA = Path(__file__).with_name("data")
VECTORS = DATA / "filament_map_limited.json"


def calib_settings():
    with ZipFile(ROOT / "tests/fixtures/calib_base.3mf") as project:
        return json.loads(project.read("Metadata/project_settings.config"))


CASES = {
    "x1c-cube": (calib_settings, {}, ROOT / "tests/rust-engine/fixtures/Cube_25.6.stl"),
    "h2d-tee": (lambda: json.loads((DATA / "single_diameter_map_settings.json").read_text()), {"sparse_infill_filament": "2"},
                DATA / "single_diameter_map_tee.stl"),    "h2d-edge-3mf": (lambda: json.loads((DATA / "single_diameter_map_settings.json").read_text()), {}, None),
    "h2d-low-extruder-height": (lambda: json.loads((DATA / "single_diameter_map_settings.json").read_text()),
                                {"extruder_printable_height": ["20", "325"]}, ROOT / "tests/fixtures/calib_base.3mf"),
}


def edge_project(directory):
    """calib_base.3mf with its object's build transform moved to x 12.8 mm, y 160 mm."""
    target = directory / "edge.3mf"
    with ZipFile(ROOT / "tests/fixtures/calib_base.3mf") as source, ZipFile(target, "w", ZIP_DEFLATED) as out:
        for item in source.infolist():
            data = source.read(item.filename)
            if item.filename == "3D/3dmodel.model":
                old = b'transform="1 0 0 0 1 0 0 0 1 127.999992 127.999992 12.8000002"'
                assert old in data
                data = data.replace(old, b'transform="1 0 0 0 1 0 0 0 1 12.8 160 12.8000002"')
            out.writestr(item, data)
    return target


def slice_case(binary, directory, settings_of, changes, model_file):
    directory.mkdir()
    settings = settings_of()
    settings.update(changes)
    profile, output = directory / "settings.json", directory / "out.gcode"
    profile.write_text(json.dumps(settings))
    if model_file is None:
        model = edge_project(directory)
    else:
        model = directory / model_file.name
        shutil.copyfile(model_file, model)
    run = subprocess.run([str(binary), "--config", str(profile), "-o", str(output), str(model)], cwd=directory,
                         capture_output=True, text=True)
    events = [line for line in run.stdout.splitlines()
              if '"event":"filament_map_limited"' in line or '"event":"gcode_check"' in line]
    return {"status": run.returncode, "events": events}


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
