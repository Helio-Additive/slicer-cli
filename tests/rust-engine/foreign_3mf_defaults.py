"""Record or check how a 3MF from another program is sliced.

The importer reads a 3MF's project settings only when 3D/3dmodel.model names
BambuStudio as its generator (`<metadata name="Application">BambuStudio-<version>`,
bbs_3mf.cpp 4576-4581); any other file is another vendor's, `dont_load_config`
is set (2261-2271) and Metadata/project_settings.config is not read (2322-2325).
slicer_cli then slices with the full print config's defaults and reports
FlatThreeMfConfigFallback (main.cpp 9411-9431). Jobs: the painted cube test
model (no Application metadata) and the calibration cube project with its
Application metadata removed. Compared: the exit status, the fallback event
(without its two directories), the number of layers and some CONFIG_BLOCK lines.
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

from pin_vectors import pin_vectors

ROOT = Path(__file__).resolve().parents[2]
# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, foreign_3mf_defaults_pin_56a57d0.json from 56a57d0.
VECTORS = pin_vectors(Path(__file__).with_name("data") / "foreign_3mf_defaults.json")
PAINTED = ROOT / "crates/libslic3r/tests/data/painted_cube.3mf"
CALIB = ROOT / "tests/fixtures/calib_base.3mf"
KEYS = ["filament_colour", "printer_model", "wall_generator", "skirt_loops", "curr_bed_type", "layer_height",
        "initial_layer_print_height", "sparse_infill_density", "wall_loops", "nozzle_diameter"]
APPLICATION = re.compile(rb'\s*<metadata name="Application">[^<]*</metadata>')


def job(name, directory):
    if name == "painted-cube":
        return PAINTED
    model = directory / "calib_foreign.3mf"
    with ZipFile(CALIB) as src, ZipFile(model, "w") as dst:
        for entry in src.infolist():
            data = src.read(entry)
            if entry.filename == "3D/3dmodel.model":
                data = APPLICATION.sub(b"", data)
            dst.writestr(entry, data)
    return model


def slice_job(binary, directory, name):
    directory.mkdir()
    output = directory / "out.gcode"
    # --project-settings-as-saved: the project's own settings are what this test is about; the plain call loads a
    # project over the presets the program ships and keeps only what the maker changed (docs/cli-reference.md).
    run = subprocess.run([binary, "--project-settings-as-saved", "-o", output, job(name, directory)], cwd=directory,
                         capture_output=True, text=True)
    events = []
    for line in run.stdout.splitlines():
        if line.startswith("[[SLICER_EVENT]] ") and '"FlatThreeMfConfigFallback"' in line:
            event = json.loads(line.split(" ", 1)[1])
            event.pop("exe_dir", None)
            event.pop("profiles_dir", None)
            events.append(event)
    text = output.read_text() if run.returncode == 0 and output.exists() else ""
    config = {key: m.group(1) for key in KEYS for m in [re.search(rf"^; {key} = (.*)$", text, re.M)] if m}
    layers = len(re.findall(r"^; CHANGE_LAYER", text, re.M))
    return {"status": run.returncode, "events": events, "layers": layers, "config": config}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        actual = {name: slice_job(args.binary.resolve(), Path(tmp) / name, name) for name in ["painted-cube", "calib-foreign"]}
    if args.record:
        VECTORS.write_text(json.dumps(actual, indent=2) + "\n")
    else:
        expected = json.loads(VECTORS.read_text())
        for name, result in actual.items():
            assert result == expected[name], (name, result, expected[name])


if __name__ == "__main__":
    main()
