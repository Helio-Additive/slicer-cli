"""Record or check a painted cube that slicer_cli slices in two colours.

The job is a 20 mm cube whose -X face is painted with the second filament
(`paint_color` attributes, the geometry of crates/libslic3r-rs/tests/data/painted_cube.3mf),
written as a BambuStudio project (the `Application` metadata the importer asks
for before it reads the project settings, bbs_3mf.cpp 2261-2271, 4576-4581)
with the eight-filament X1 Carbon settings of the Majora fixture, placed at
(+110, +110) away from the bed's excluded corner. Two of the eight filaments
print, with a prime tower: the tool ordering gets every filament of the print
and the layers' own two (ToolOrdering.cpp 2815-2823, 2863; ToolOrderUtils.cpp
1141-1146).
Compared: the exit status, the number of layers, and per layer the features
in order and the tool change lines. Pass the CLI executable and --record to
regenerate the vectors from the pinned Bambu CLI.
"""
import argparse
import json
from pathlib import Path
import re
import subprocess
import tempfile
from zipfile import ZIP_DEFLATED, ZipFile

ROOT = Path(__file__).resolve().parents[2]
GEOMETRY = ROOT / "crates/libslic3r-rs/tests/data/painted_cube.3mf"
SETTINGS = ROOT / "tests/rust-engine/fixtures/28_MAJORASMASK_FULLCOLOUR_Makerworld_1plate_multicol.3mf"
VECTORS = Path(__file__).with_name("data") / "painted_cube_two_colours.json"

MODEL_HEAD = '<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
PROJECT_HEAD = ('<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"'
                ' xmlns:BambuStudio="http://schemas.bambulab.com/package/2021">\n'
                ' <metadata name="Application">BambuStudio-02.05.01.52</metadata>\n'
                ' <metadata name="BambuStudio:3mfVersion">1</metadata>')
TOOL = re.compile(r"(M620 S\d+A|T\d+)\s*$")


def project(path):
    """The painted cube as a BambuStudio project with the Majora fixture's settings."""
    with ZipFile(GEOMETRY) as geometry, ZipFile(SETTINGS) as settings, ZipFile(path, "w", ZIP_DEFLATED) as out:
        for item in geometry.infolist():
            data = geometry.read(item.filename)
            if item.filename == "3D/3dmodel.model":
                text = data.decode()
                assert MODEL_HEAD in text and '<item objectid="1"/>' in text
                text = text.replace(MODEL_HEAD, PROJECT_HEAD)
                text = text.replace('<item objectid="1"/>', '<item objectid="1" transform="1 0 0 0 1 0 0 0 1 110 110 0" printable="1"/>')
                data = text.encode()
            elif item.filename == "Metadata/project_settings.config":
                data = settings.read("Metadata/project_settings.config")
            out.writestr(item.filename, data)


def slice_job(binary, directory):
    model, output = directory / "painted_cube_x1c.3mf", directory / "out.gcode"
    project(model)
    run = subprocess.run([str(binary), "-o", str(output), str(model)], cwd=directory, capture_output=True, text=True)
    if run.returncode or not output.exists():
        return {"status": run.returncode, "layers": []}
    lines = output.read_text().splitlines()
    idx = [i for i, l in enumerate(lines) if l.startswith("; CHANGE_LAYER")]
    layers = []
    for a, b in zip(idx, idx[1:] + [len(lines)]):
        block = lines[a:b]
        layers.append({"features": [l.split(":", 1)[1].strip() for l in block if l.startswith("; FEATURE:")],
                       "tools": [l.strip() for l in block if TOOL.match(l)]})
    return {"status": run.returncode, "layers": layers}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        actual = slice_job(args.binary.resolve(), Path(tmp))
    if args.record:
        VECTORS.write_text(json.dumps(actual, indent=1) + "\n")
        print("status", actual["status"], "layers", len(actual["layers"]), "tool changes",
              sum(1 for l in actual["layers"] for t in l["tools"] if t.startswith("T")))
        return
    expected = json.loads(VECTORS.read_text())
    if actual == expected:
        print(f"equal: status {actual['status']}, {len(actual['layers'])} layers")
        return
    print("DIFFERS status", actual["status"], expected["status"], "layers", len(actual["layers"]), len(expected["layers"]))
    for i, (a, e) in enumerate(zip(actual["layers"], expected["layers"])):
        if a != e:
            print("first differing layer", i, a, e)
            break
    raise SystemExit(1)


if __name__ == "__main__":
    main()
