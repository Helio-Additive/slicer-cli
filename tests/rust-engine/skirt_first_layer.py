"""Record or check how a skirt is printed on a profile with wipe and lift.

The job is a 6 mm pillar under a 20 x 20 x 2 mm slab, sliced with calib_base's
X1C settings, no brim, two skirt loops, once without supports and once with
tree(auto) supports (whose first layer the skirt goes around, Print.cpp
2903-2909), and once with a 3 mm outer brim (which the skirt goes around too,
Print.cpp 2752-2760, 2925-2926). slicer_cli prints the skirt's loops first on the first layer
(GCode.cpp process_layer), each through extrude_loop: `_extrude` travels to
the loop, lowers the nozzle and unretracts before the first one (GCode.cpp
7611-7635), and the travel to the object after the last one wipes, retracts
and lifts.
Compared per case: the exit status, the number of layers, the number of the
skirt's extruding moves, the feedrate lines of the first layer, and the kinds
of the first layer's lines up to the first feature after the skirt (the G-code
word and the letters of its arguments, e.g. `G1 XYE`, `G1 Z`, `G1 EF`; a wipe
move as `G1 XYE-`; comments in full), so that a missing lowering, unretraction,
wipe or lift shows whatever the coordinates are. Since R1033 also the skirt's
extruding moves in full (key skirt_lines; the last point of a clipped loop is
clipped in print coordinates, GCode.cpp 5761 `set_origin(0., 0.)` and
Polyline::clip_end's truncation, Polyline.cpp 67) and the SHA-256 of the whole
file (key gcode). Case tower (R1033): two filaments, the sparse infill on the
second, the prime tower on: the skirt also goes around the tower's first-layer
corners (Print.cpp 2922-2923, first_layer_wipe_tower_corners 3082-3104); key
skirt_tower_side holds the convex hull's corners of the skirt's moves on the
tower's side of the bed (X > 140 mm). Also
compared (R1032): the start G-code's bed-mesh line (`G29 A ... I.. J..`),
whose area is the first layer's box (GCode.cpp first_layer_projection), which
takes the skirt's m_skirt_convex_hull (Print.cpp 3013-3015).
Pass the CLI executable and --record to regenerate the vectors from the pinned
Bambu CLI (the recorded file was written by a build of it limited to one
worker); --jobs limits the check to some cases.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import tempfile
from zipfile import ZipFile

from tree_support_paths import PROJECT, SPEED, TEE, boxes_stl

from pin_vectors import pin_vectors

# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, skirt_first_layer_pin_56a57d0.json from 56a57d0.
VECTORS = pin_vectors(Path(__file__).with_name("data") / "skirt_first_layer.json")
CASES = {
    "plain": {"brim_type": "no_brim", "enable_support": "0", "skirt_loops": "2"},
    "tree-auto": {"brim_type": "no_brim", "enable_support": "1", "skirt_loops": "2"},
    # Around a brim: the hull also takes the brim's area (Print.cpp 2752-2760, 2925-2926).
    "brim": {"brim_type": "outer_only", "brim_width": "3", "enable_support": "0", "skirt_loops": "2"},
    # Around the prime tower too (Print.cpp 2922-2923).
    "tower": {"brim_type": "no_brim", "enable_support": "0", "skirt_loops": "2", "enable_prime_tower": "1",
              "filament_colour": ["#00AE42", "#E28C00"], "filament_map": ["1", "1"], "sparse_infill_filament": "2"},
    # With a brim too (R1034): the tower, the skirt, then the object's brim (GCode.cpp 5925-5937).
    "tower-brim": {"brim_type": "outer_only", "brim_width": "3", "enable_support": "0", "skirt_loops": "2",
                   "enable_prime_tower": "1", "filament_colour": ["#00AE42", "#E28C00"], "filament_map": ["1", "1"],
                   "sparse_infill_filament": "2"},
}
# Known to differ from slicer_cli, by case (none since R1029: the wipe between the skirt and the brim
# follows the skirt loop's start, print.rs LIVE_BRIM_WIPE_PATH_FRAME).
# tower (R1033): the skirt's loops (skirt_tower_side) are the pin's. R1034: the whole file is slicer_cli's: on the
# first layer the tower is primed before the skirt (SKIRT_AFTER_FIRST_TOOL_CHANGE, GCode.cpp process_layer: the tool
# change of the layer's first extruder, then its skirt loops), the tower's G-code moved by its rib offset too
# (WIPE_TOWER_RIB_OFFSET_PIN, GCode.cpp 759-779) with its arcs (TOWER_XFORM_ARCS, 1403-1404), the analyzer tags
# forced for every extruder of a tower layer (TOWER_ROLE_EVERY_EXTRUDER, 5755-5757), the space before a template
# comment kept where the F word goes (EDITOR_F_WORD_TAIL_PIN, GCodeEditor.cpp 646-664) and the tool change's travel
# points from the job's Model (GCODE_TRAVEL_POINTS_LIVE_MODEL, GCode.cpp 195-215).
OPEN = {}
EXTRUDE = re.compile(r"G[123] .*E\.?\d")


def kind(line):
    """The G-code word and the letters of its arguments; a comment in full."""
    text = line.strip()
    if not text or text.startswith(";"):
        return text
    words = text.split(";")[0].split()
    letters = "".join(w[0] for w in words[1:])
    if any(w.startswith("E-") for w in words[1:]):
        letters += "-"
    return f"{words[0]} {letters}".strip()


def convex_hull(points):
    """Andrew's monotone chain, counter-clockwise, collinear points dropped."""
    points = sorted(set(points))

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in points:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(points):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def slice_job(binary, directory, changes):
    directory.mkdir()
    with ZipFile(PROJECT) as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    settings.update(changes)
    profile, output, model = directory / "settings.json", directory / "out.gcode", directory / "tee.stl"
    profile.write_text(json.dumps(settings))
    boxes_stl(model, TEE)
    run = subprocess.run([str(binary), "--config", str(profile), "-o", str(output), str(model)], cwd=directory,
                         capture_output=True, text=True)
    if run.returncode or not output.exists():
        return {"status": run.returncode, "layers": 0, "skirt_moves": 0, "speeds": [], "kinds": [], "bed_mesh": [],
                "skirt_lines": [], "gcode": "", "skirt_tower_side": []}
    data = output.read_bytes()
    lines = [l for l in output.read_text().splitlines() if not l.startswith("M73")]
    idx = [i for i, l in enumerate(lines) if l.startswith("; CHANGE_LAYER")]
    first = lines[idx[0]:idx[1] if len(idx) > 1 else len(lines)]
    skirt_moves, feature, features_seen, kinds, skirt_lines = 0, None, 0, [], []
    for line in first:
        if line.startswith("; FEATURE:"):
            feature = line.split(":", 1)[1].strip()
            features_seen += 1
        elif feature == "Skirt" and EXTRUDE.match(line):
            skirt_moves += 1
            skirt_lines.append(line.strip())
        # Up to the tag of the first feature after the skirt's (one tag for all its loops).
        if features_seen < 2 or (features_seen == 2 and line.startswith("; FEATURE:")):
            kinds.append(kind(line))
    return {"status": run.returncode, "layers": len(idx), "skirt_moves": skirt_moves,
            "speeds": [l.strip() for l in first if SPEED.match(l)], "kinds": kinds,
            "bed_mesh": [l.strip() for l in lines[:idx[0]] if l.strip().startswith("G29 A")],
            "skirt_lines": skirt_lines, "gcode": hashlib.sha256(data).hexdigest(),
            "skirt_tower_side": [f"X{x:g} Y{y:g}" for x, y in convex_hull(
                [(float(l.split()[1][1:]), float(l.split()[2][1:])) for l in skirt_lines
                 if l.split()[1].startswith("X") and l.split()[2].startswith("Y")]) if x > 140]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    parser.add_argument("--jobs", help="comma-separated case names (default: all)")
    args = parser.parse_args()
    jobs = args.jobs.split(",") if args.jobs else list(CASES)
    with tempfile.TemporaryDirectory() as tmp:
        actual = {name: slice_job(args.binary.resolve(), Path(tmp) / name, CASES[name]) for name in jobs}
    if args.record:
        VECTORS.write_text(json.dumps(actual) + "\n")
        for name, r in actual.items():
            print(name, "status", r["status"], "layers", r["layers"], "skirt moves", r["skirt_moves"],
                  "line kinds", len(r["kinds"]), "speeds", r["speeds"][:3])
        return
    expected = json.loads(VECTORS.read_text())
    bad = []
    for name in jobs:
        a, e = actual[name], expected[name]
        differing = [key for key in ("status", "layers", "skirt_moves", "speeds", "kinds", "bed_mesh", "skirt_lines", "gcode",
                                 "skirt_tower_side")
                     if a[key] != e[key] and key not in OPEN.get(name, [])]
        closed = [key for key in OPEN.get(name, []) if a[key] == e[key]]
        if closed:
            print(f"note: {name} {closed} are equal now; take them out of OPEN")
        if differing:
            first = next((i for i, (x, y) in enumerate(zip(a["kinds"], e["kinds"])) if x != y),
                         min(len(a["kinds"]), len(e["kinds"])))
            bad.append(f"{name}: {differing} differ; skirt moves {a['skirt_moves']} / {e['skirt_moves']}; "
                       f"first differing line kind {first}: {a['kinds'][first:first + 1]} / {e['kinds'][first:first + 1]}")
        else:
            print(f"{name}: equal: {a['layers']} layers, {a['skirt_moves']} skirt moves, {len(a['kinds'])} line kinds")
    for line in bad:
        print("DIFFERS", line)
    raise SystemExit(1 if bad else 0)


if __name__ == "__main__":
    main()
