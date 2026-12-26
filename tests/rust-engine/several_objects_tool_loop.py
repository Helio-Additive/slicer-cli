"""Record or check several objects printed extruder by extruder against the pinned Bambu CLI.

Two copies of Cube_25.6.stl on calib_base's X1C settings with two filaments, the sparse infill on filament 2 and
a prime tower, sliced with `--slice 1` (main.cpp: one PrintObject per file). The tool ordering collects both
objects' filaments into one LayerTools per print_z (ToolOrdering.cpp 305-347), the tower is planned over both
(ToolOrdering.cpp 457-469), and GCode::process_layer prints each extruder's pass over every instance with
extrusions of it: the tower's visit, the skirt on the first layer, then per instance `; OBJECT_ID`, its label,
`set_origin`, its brim before its first island, its islands (GCode.cpp 5698-6010); the label of the instance
printed last ends right after a tool change's retract (GCode.cpp 881-882 / 947). R1038
SEVERAL_OBJECTS_TOOL_LOOP, SKIRT_SEVERAL_OBJECTS_BRIM. Cases: `tower-brim` (an outer brim of 3 mm, 2 skirt
loops), `tower-skirt` (no brim, 2 skirt loops), `three-tower-brim` (three cubes), `no-tower` (no prime tower,
every change through GCode::set_extruder), `walls2-tower` (the walls on filament 2), `heights-tower-brim` and
`heights-no-tower` (the second object a 25.6 x 25.6 x 10.2 mm box: the tool ordering's layers are every object's
print_z, ToolOrdering.cpp 557-575 / 814-827, and the layers above the box print the cube alone, its labels around
each tool change; R1039 SEVERAL_OBJECTS_HEIGHTS). Compared per case: the exit status, the number of G-code lines,
the number of T commands and of `; OBJECT_ID` lines, and the whole file's SHA-256. Keys in OPEN are known to
differ and are checked to keep differing, so a fix shows up. Pass the CLI executable and --record to regenerate
the vectors from the pinned Bambu CLI (the recorded files were written by a build of it limited to one worker).
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile
from zipfile import ZipFile

from pin_vectors import pin_vectors

ROOT = Path(__file__).resolve().parents[2]
# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, several_objects_tool_loop_pin_56a57d0.json from 56a57d0.
VECTORS = pin_vectors(Path(__file__).with_name("data") / "several_objects_tool_loop.json")
TWO_FILAMENTS = {"filament_colour": ["#00AE42", "#E28C00"], "filament_map": ["1", "1"], "sparse_infill_filament": "2",
                 "skirt_loops": "2"}
CASES = {
    "tower-brim": dict(TWO_FILAMENTS, brim_width="3"),
    "tower-skirt": dict(TWO_FILAMENTS, brim_type="no_brim"),
    # Three cubes (`c.stl` too).
    "three-tower-brim": dict(TWO_FILAMENTS, brim_width="3", objects=3),
    # No prime tower: every change is GCode::set_extruder, whose retract is followed by the pending end label
    # (GCode.cpp 8680-8683).
    "no-tower": dict(TWO_FILAMENTS, brim_type="no_brim", enable_prime_tower="0"),
    # The walls on filament 2, the sparse infill on filament 1: on the first layer above the tower's last one the
    # forced Height tag is written once (GCode.cpp 7900-7904; R1038 HEIGHT_TAG_FORCE_ONCE).
    "walls2-tower": dict(TWO_FILAMENTS, wall_filament="2", sparse_infill_filament="1", brim_type="no_brim"),
    "heights-tower-brim": dict(TWO_FILAMENTS, brim_width="3", short_box=10.2),
    "heights-no-tower": dict(TWO_FILAMENTS, brim_type="no_brim", enable_prime_tower="0", short_box=10.2),
}
OPEN = {}


def write_box(path, sx, sy, sz):
    """A binary STL of an axis-aligned box from the origin (12 facets)."""
    v = [(0, 0, 0), (sx, 0, 0), (sx, sy, 0), (0, sy, 0), (0, 0, sz), (sx, 0, sz), (sx, sy, sz), (0, sy, sz)]
    faces = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5), (2, 3, 7),
             (2, 7, 6), (3, 0, 4), (3, 4, 7)]
    out = bytearray(b"box".ljust(80, b" ") + struct.pack("<I", len(faces)))
    for face in faces:
        a, b, c = (v[i] for i in face)
        e = [b[k] - a[k] for k in range(3)]
        f = [c[k] - a[k] for k in range(3)]
        n = [e[1] * f[2] - e[2] * f[1], e[2] * f[0] - e[0] * f[2], e[0] * f[1] - e[1] * f[0]]
        length = sum(x * x for x in n) ** 0.5
        out += struct.pack("<12fH", *(x / length for x in n), *a, *b, *c, 0)
    path.write_bytes(bytes(out))

def slice_job(binary, directory, changes):
    with ZipFile(ROOT / "tests/fixtures/calib_base.3mf") as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    changes = dict(changes)
    names = ["a.stl", "b.stl", "c.stl"][:changes.pop("objects", 2)]
    short_box = changes.pop("short_box", None)
    settings.update(changes)
    (directory / "settings.json").write_text(json.dumps(settings))
    for name in names:
        shutil.copyfile(ROOT / "tests/rust-engine/fixtures/Cube_25.6.stl", directory / name)
    if short_box is not None:
        write_box(directory / names[1], 25.6, 25.6, short_box)
    run = subprocess.run([str(binary), "--config", "settings.json", "--slice", "1", "--outputdir", "out"] + names,
                         cwd=directory, capture_output=True, text=True)
    output = directory / "out" / "plate_1.gcode"
    if run.returncode or not output.exists():
        return {"status": run.returncode}
    data = output.read_bytes()
    lines = output.read_text().splitlines()
    return {"status": run.returncode, "lines": data.count(b"\n"),
            "tool_changes": sum(1 for l in lines if l[:1] == "T" and l[1:2].isdigit()),
            "object_ids": sum(1 for l in lines if l.startswith("; OBJECT_ID:")),
            "gcode": hashlib.sha256(data).hexdigest()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    parser.add_argument("--case", action="append", help="only these cases (record merges them into the file)")
    args = parser.parse_args()
    names = args.case or list(CASES)
    actual = {}
    for name in names:
        with tempfile.TemporaryDirectory() as tmp:
            actual[name] = slice_job(args.binary.resolve(), Path(tmp), CASES[name])
    if args.record:
        recorded = json.loads(VECTORS.read_text()) if VECTORS.exists() else {}
        recorded.update(actual)
        VECTORS.write_text(json.dumps(recorded, indent=1, sort_keys=True) + "\n")
        print({n: {k: v for k, v in r.items() if k != "gcode"} for n, r in actual.items()})
        return
    expected = json.loads(VECTORS.read_text())
    failed = False
    for name in names:
        want, got = expected[name], actual[name]
        differs = sorted(k for k in set(want) | set(got) if want.get(k) != got.get(k))
        open_keys = sorted(OPEN.get(name, []))
        if differs == open_keys:
            print(f"{name}: equal ({want.get('lines')} lines, {want.get('tool_changes')} tool changes)"
                  + (f", open: {', '.join(open_keys)}" if open_keys else ""))
            continue
        gone = sorted(set(open_keys) - set(differs))
        if gone:
            print(f"{name}: note: {gone} are equal now; take them out of OPEN")
        print(f"{name}: DIFFERS: {sorted(set(differs) - set(open_keys))}")
        failed = True
    if failed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
