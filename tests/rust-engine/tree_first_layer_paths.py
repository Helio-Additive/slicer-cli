"""Record or check the first layer of the tree supports' styles tree_strong and tree_hybrid.

The job is the pillar under a slab of tree_support_paths.py (calib_base's X1C
settings, supports on, no brim) with `support_style` tree_strong or
tree_hybrid. On the first layer the generator fills each base area with the
concentric filler and a sheath (TreeSupport.cpp 3373-3382,
SupportCommon.cpp fill_expolygons_with_sheath_generate_paths), and the
concentric filler steps its loops by `coord_t min_spacing = scale_(spacing)`
(FillConcentric.cpp 22), a truncation, not a rounding. Compared per case: the
exit status, the sorted XY end points of every move of the first layer's
Support feature (travels, extrusions, arcs), which do not depend on the
direction the export prints a path in, and those moves in the order printed
(R1032): process_layer hands `support->chained_path_from(m_last_pos, role)`
to GCode::extrude_support (GCode.cpp 5908 / 6286), a second chaining that
turns several closed concentric paths around; and the feedrate lines of the
Support feature on every layer (R1032): a support loop of a cooldown area
(overhang degree 10, TreeSupport.cpp 3416-3420) gets no ";_EXTRUDE_SET_SPEED"
(GCode.cpp 7930-7936), so the layer-time slowdown leaves it at the support
speed. Pass
the CLI executable and --record to regenerate the vectors from the pinned Bambu
CLI (the recorded file was written by a build of it limited to one worker).
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys
import tempfile
from zipfile import ZipFile

from pin_vectors import pin_vectors

sys.path.insert(0, str(Path(__file__).resolve().parent))
import tree_support_paths as tee  # noqa: E402

# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, tree_first_layer_paths_pin_56a57d0.json from 56a57d0.
VECTORS = pin_vectors(Path(__file__).with_name("data") / "tree_first_layer_paths.json")
CASES = {
    "tree-slim": {"support_style": "tree_slim"},
    "tree-strong": {"support_style": "tree_strong"},
    "tree-hybrid": {"support_style": "tree_hybrid"},
}
MOVE = re.compile(r"G[0-3] ")
XY = re.compile(r"X(-?[\d.]+) Y(-?[\d.]+)")
FEEDRATE = re.compile(r"G1 F[\d.]+$")


def slice_case(binary, directory, changes):
    with ZipFile(tee.PROJECT) as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    settings.update(tee.CHANGES)
    settings.update(changes)
    profile, model, output = directory / "settings.json", directory / "tee.stl", directory / "out.gcode"
    profile.write_text(json.dumps(settings))
    tee.boxes_stl(model, tee.TEE)
    run = subprocess.run([str(binary), "--config", str(profile), "-o", str(output), str(model)], cwd=directory,
                         capture_output=True, text=True)
    if run.returncode or not output.exists():
        return {"status": run.returncode}
    z, feature, points, moves, feedrates = None, None, [], [], []
    for line in output.read_text().splitlines():
        if line.startswith("; Z_HEIGHT:"):
            z = line.split(":", 1)[1].strip()
        elif line.startswith("; FEATURE:"):
            feature = line.split(":", 1)[1].strip()
        elif feature == "Support" and FEEDRATE.match(line):
            feedrates.append(f"{z} {line}")
        if z == "0.2" and feature == "Support" and MOVE.match(line):
            moves.append(line)
            m = XY.search(line)
            if m:
                points.append([m.group(1), m.group(2)])
    points.sort()
    return {"status": run.returncode, "first_layer_support_points": len(points),
            "first_layer_support_points_sha256": hashlib.sha256(json.dumps(points).encode()).hexdigest(),
            "first_layer_support_moves": len(moves),
            "first_layer_support_moves_sha256": hashlib.sha256("\n".join(moves).encode()).hexdigest(),
            "support_feedrates": len(feedrates),
            "support_feedrates_sha256": hashlib.sha256("\n".join(feedrates).encode()).hexdigest()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    actual = {}
    for name, changes in CASES.items():
        with tempfile.TemporaryDirectory() as tmp:
            actual[name] = slice_case(args.binary.resolve(), Path(tmp), changes)
    if args.record:
        VECTORS.write_text(json.dumps(actual, indent=1) + "\n")
        print(actual)
        return
    expected = json.loads(VECTORS.read_text())
    failed = False
    for name in CASES:
        a, e = actual.get(name, {}), expected.get(name, {})
        differs = [key for key in sorted(set(a) | set(e)) if a.get(key) != e.get(key)]
        if not differs:
            print(f"{name}: equal ({e.get('first_layer_support_points')} points)")
            continue
        failed = True
        for key in differs:
            print(f"{name}: DIFFERS in {key}")
    if failed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
