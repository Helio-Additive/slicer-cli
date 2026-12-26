"""Record or check the skirt around several objects against the pinned Bambu CLI.

Two copies of Cube_25.6.stl on calib_base's X1C settings with `brim_type` no_brim and `skirt_loops` 2, sliced
with `--slice 1` (main.cpp: the files arranged on the plate, one PrintObject per file): the skirt goes around
both objects (Print.cpp 2893-2918, each object's points moved by its instance's shift; R1034
SKIRT_SEVERAL_OBJECTS_PIN; each loop split at the nozzle's position in print coordinates, SKIRT_SPLIT_PRINT_FRAME,
GCode.cpp 5761 / 6684). Compared: the exit status, the number of G-code lines, the skirt's extruding moves of
the first layer in order (each coordinate to 0.01 mm), the first layer's box (`G29 A`) and the whole file's
SHA-256. Keys in OPEN are known to differ and are checked to keep differing, so a fix shows up. Pass the CLI
executable and --record to regenerate the vectors from the pinned Bambu CLI (the recorded file was written by a
build of it limited to one worker).
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
from zipfile import ZipFile

from pin_vectors import pin_vectors

ROOT = Path(__file__).resolve().parents[2]
# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, skirt_several_objects_pin_56a57d0.json from 56a57d0.
VECTORS = pin_vectors(Path(__file__).with_name("data") / "skirt_several_objects.json")
CHANGES = {"brim_type": "no_brim", "skirt_loops": "2"}
# None (R1034): the loops are split and clipped in print coordinates as the pin's (SKIRT_SPLIT_PRINT_FRAME,
# SKIRT_CLIP_PRINT_FRAME), so the whole file is slicer_cli's.
OPEN = []
EXTRUDE = re.compile(r"G[123] .*E\.?\d")
NUMBER = re.compile(r"([XY])(-?[\d.]+)")


def slice_job(binary, directory):
    with ZipFile(ROOT / "tests/fixtures/calib_base.3mf") as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    settings.update(CHANGES)
    (directory / "settings.json").write_text(json.dumps(settings))
    for name in ("a.stl", "b.stl"):
        shutil.copyfile(ROOT / "tests/rust-engine/fixtures/Cube_25.6.stl", directory / name)
    env = dict(os.environ, CLI_SEVERAL_MODEL_FILES="1")
    run = subprocess.run([str(binary), "--config", "settings.json", "--slice", "1", "--outputdir", "out",
                          "a.stl", "b.stl"], cwd=directory, capture_output=True, text=True, env=env)
    output = directory / "out" / "plate_1.gcode"
    if run.returncode or not output.exists():
        return {"status": run.returncode}
    data = output.read_bytes()
    lines = [l for l in output.read_text().splitlines() if not l.startswith("M73")]
    idx = [i for i, l in enumerate(lines) if l.startswith("; CHANGE_LAYER")]
    first = lines[idx[0]:idx[1] if len(idx) > 1 else len(lines)]
    feature, skirt = None, []
    for line in first:
        if line.startswith("; FEATURE:"):
            feature = line.split(":", 1)[1].strip()
        elif feature == "Skirt" and EXTRUDE.match(line):
            skirt.append(" ".join(f"{a}{float(v):.2f}" for a, v in NUMBER.findall(line)))
    return {"status": run.returncode, "lines": data.count(b"\n"), "skirt_moves": skirt,
            "bed_mesh": [l.strip() for l in lines[:idx[0]] if l.strip().startswith("G29 A")],
            "gcode": hashlib.sha256(data).hexdigest()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        actual = slice_job(args.binary.resolve(), Path(tmp))
    if args.record:
        VECTORS.write_text(json.dumps(actual, indent=1) + "\n")
        print({k: (len(v) if isinstance(v, list) else v) for k, v in actual.items()})
        return
    expected = json.loads(VECTORS.read_text())
    differs = sorted(key for key in set(actual) | set(expected) if actual.get(key) != expected.get(key))
    if differs == sorted(OPEN):
        print(f"equal: {len(expected.get('skirt_moves', []))} skirt moves" + (f", open: {', '.join(OPEN)}" if OPEN else ""))
        return
    gone = sorted(set(OPEN) - set(differs))
    if gone:
        print(f"note: {gone} are equal now; take them out of OPEN")
    print(f"DIFFERS: {sorted(set(differs) - set(OPEN))}")
    raise SystemExit(1)


if __name__ == "__main__":
    main()
