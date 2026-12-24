"""Record or check a 3MF that keeps its mesh in a model part (the 3MF production extension).

slicer_cli's `--slice 1 --export-3mf` writes each object's mesh into 3D/Objects/object_N.model and gives the main
3D/3dmodel.model an object with a `<component p:path="/3D/Objects/object_N.model" objectid=...>` (bbs_3mf.cpp
_add_model_file_to_archive); its loader reads the parts back (_extract_model_from_archive). Job:
data/production_parts_cube.3mf, the 25.6 mm cube with the calibration project's settings exported that way by the
one-worker slicer_cli, sliced with `-o out.gcode` (no other flag). Compared: the exit status and the SHA-256 of the
whole G-code. Pass the CLI executable and --record to regenerate the vectors from the pinned Bambu CLI.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile

from pin_vectors import pin_vectors

DATA = Path(__file__).with_name("data")
PROJECT = DATA / "production_parts_cube.3mf"
# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, production_3mf_pin_56a57d0.json from 56a57d0.
VECTORS = pin_vectors(DATA / "production_3mf.json")


def slice_case(binary, directory):
    directory.mkdir()
    model, output = directory / "model.3mf", directory / "out.gcode"
    shutil.copyfile(PROJECT, model)
    # --project-settings-as-saved: the project's own settings are what this test is about; the plain call loads a
    # project over the presets the program ships and keeps only what the maker changed (docs/cli-reference.md).
    run = subprocess.run([str(binary), "--project-settings-as-saved", "-o", str(output), str(model)], cwd=directory,
                         capture_output=True, text=True)
    digest = hashlib.sha256(output.read_bytes()).hexdigest() if output.exists() else None
    return {"status": run.returncode, "gcode": digest}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        actual = {"cube": slice_case(args.binary.resolve(), Path(tmp) / "cube")}
    if args.record:
        VECTORS.write_text(json.dumps(actual, indent=2) + "\n")
    else:
        expected = json.loads(VECTORS.read_text())
        for name, result in actual.items():
            assert result == expected[name], (name, result, expected[name])


if __name__ == "__main__":
    main()
