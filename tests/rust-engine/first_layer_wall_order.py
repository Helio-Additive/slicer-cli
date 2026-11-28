"""Record or check the wall order of the first two layers of small jobs.

With classic walls slicer_cli prints the outer wall before the inner one on an
object's first layer when the object has an outer_only brim of a width above
zero, whatever wall_sequence says (PerimeterGenerator.cpp 1270-1277); other
brim types, a zero width, the layers above and Arachne walls (PerimeterGenerator.cpp
1703-1708) keep wall_sequence's order.
Each job slices a generated 20 x 20 x 5 mm block with calib_base's X1C settings
and the job's changes. Compared per job: the exit status, the features of the
first and of the second layer in order, and the extruding moves of the first
layer's wall blocks. Pass the CLI executable and --record to regenerate the
vectors from the pinned Bambu CLI (the recorded file was written by a build of
it limited to one worker, whose output does not vary between runs); --jobs
limits the check to some jobs.
"""
import argparse
import json
from pathlib import Path
import re
import struct
import subprocess
import tempfile
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[2]
PROJECT = ROOT / "tests/fixtures/calib_base.3mf"
VECTORS = Path(__file__).with_name("data") / "first_layer_wall_order.json"

# name: settings changes
CASES = {
    "outer-only-brim": {"brim_type": "outer_only", "brim_width": "3"},
    "outer-only-zero-width": {"brim_type": "outer_only", "brim_width": "0"},
    "outer-and-inner-brim": {"brim_type": "outer_and_inner", "brim_width": "3"},
    "inner-only-brim": {"brim_type": "inner_only", "brim_width": "3"},
    "no-brim": {"brim_type": "no_brim", "brim_width": "3"},
    "auto-brim": {"brim_type": "auto_brim"},
    "outer-only-brim-arachne": {"brim_type": "outer_only", "brim_width": "3", "wall_generator": "arachne"},
    "outer-first-sequence": {"brim_type": "no_brim", "wall_sequence": "outer wall/inner wall"},
}

EXTRUDE = re.compile(r"G1 X\S+ Y\S+ E\.?\d")


def block_stl(path, size=20.0, height=5.0):
    """Binary STL of an axis-aligned block."""
    v = [(0, 0, 0), (size, 0, 0), (size, size, 0), (0, size, 0), (0, 0, height), (size, 0, height),
         (size, size, height), (0, size, height)]
    tris = [(v[a], v[b], v[c]) for a, b, c in [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4),
                                               (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]]
    with open(path, "wb") as f:
        f.write(b"\0" * 80 + struct.pack("<I", len(tris)))
        for t in tris:
            f.write(struct.pack("<3f", 0, 0, 0))
            for p in t:
                f.write(struct.pack("<3f", *p))
            f.write(b"\0\0")


def layers(lines):
    idx = [i for i, l in enumerate(lines) if l.startswith("; CHANGE_LAYER")]
    return [lines[a:b] for a, b in zip(idx, idx[1:] + [len(lines)])]


def features(layer):
    return [l.split(":", 1)[1].strip() for l in layer if l.startswith("; FEATURE:")]


def wall_moves(layer):
    """The extruding moves of the wall blocks, each with its feature."""
    out, feature = [], None
    for l in layer:
        if l.startswith("; FEATURE:"):
            feature = l.split(":", 1)[1].strip()
        elif feature in ("Outer wall", "Inner wall") and EXTRUDE.match(l):
            out.append(feature + ": " + l.strip())
    return out


def slice_case(binary, directory, changes):
    directory.mkdir()
    with ZipFile(PROJECT) as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    settings.update(changes)
    profile, output, model = directory / "settings.json", directory / "out.gcode", directory / "block.stl"
    profile.write_text(json.dumps(settings))
    block_stl(model)
    run = subprocess.run([str(binary), "--config", str(profile), "-o", str(output), str(model)], cwd=directory,
                         capture_output=True, text=True)
    if run.returncode or not output.exists():
        return {"status": run.returncode, "layer0_features": [], "layer1_features": [], "layer0_walls": []}
    ls = layers(output.read_text().splitlines())
    # The brim itself is another test's subject (live_brim.py): its block is left out of the order.
    return {"status": run.returncode,
            "layer0_features": [f for f in features(ls[0]) if f != "Brim"],
            "layer1_features": features(ls[1]),
            "layer0_walls": wall_moves(ls[0])}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    parser.add_argument("--jobs", help="comma-separated job names (default: all)")
    args = parser.parse_args()
    jobs = args.jobs.split(",") if args.jobs else list(CASES)
    with tempfile.TemporaryDirectory() as tmp:
        actual = {name: slice_case(args.binary.resolve(), Path(tmp) / name, CASES[name]) for name in jobs}
    if args.record:
        VECTORS.write_text(json.dumps(actual, indent=1) + "\n")
        for name, r in actual.items():
            print(name, r["status"], r["layer0_features"], r["layer1_features"], len(r["layer0_walls"]))
    else:
        expected = json.loads(VECTORS.read_text())
        bad = [name for name in actual if actual[name] != expected[name]]
        for name in bad:
            a, e = actual[name], expected[name]
            print("DIFFERS", name, "status", a["status"], e["status"], "layer 0", a["layer0_features"], e["layer0_features"],
                  "layer 1", a["layer1_features"] == e["layer1_features"], "walls", a["layer0_walls"] == e["layer0_walls"])
        print(f"{len(actual) - len(bad)} of {len(actual)} jobs equal")
        raise SystemExit(1 if bad else 0)


if __name__ == "__main__":
    main()
