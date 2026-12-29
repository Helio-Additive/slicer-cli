"""Record or check the toolpaths and lifts of supports.

The job is a 6 mm pillar under a 20 x 20 x 2 mm slab ("tee"), sliced with
calib_base's X1C settings, supports on and no brim, once per case: tree(auto)
(which slicer_cli makes with the organic tree support), normal(auto) with the
default and the snug style, and tree(auto) with the slim and the strong style.
slicer_cli picks the generator by the support type (PrintObject.cpp 5920-5934:
TreeSupport for a tree type, PrintObjectSupportMaterial otherwise), simplifies
the support toolpaths in their own step (posSimplifySupportPath, PrintObject.cpp
1412-1427: with arc fitting the support paths are fitted, Layer.cpp 622-686),
adds each support layer's islands to the region a travel lifts over in a spiral
(REGISTER_SUPPORTS_FOR_LIFT, PrintObject.cpp 1280, 1308-1322; GCode.cpp
8371-8425, 8445, 8490), wipes after a tree support path forward along the
path instead of back over it (GCode.cpp 6932-6947), keeps the support paths
of the generator's cooldown areas (overhang degree 10, SupportCommon.cpp
2743-2747) out of the layer-time slowdown (GCode.cpp 7930-7936), cools a layer
that holds supports only together with the next object layer (GCode.cpp 6399,
3891), and writes a layer's height with six significant digits (GCode.cpp
5005-5006).
Compared per case and layer: the support features in order, the extruding
moves inside them, the wipe moves inside them, the feedrate lines inside them
(each list as its length and the SHA-256 of its lines), the number of spiral
lifts inside them, the number of spiral lifts of the whole layer (a travel
along X or Y over an overhang lifts in a spiral too, GCode.cpp 8372-8374, and
a travel between a layer's supports sees that layer's own overhangs, GCode.cpp
8376-8384), the layer's LAYER_HEIGHT comments and the number of G-code lines
between the last comment and the layer's first support feature (the travel to
the first support path, the lowering and the unretraction: one travel, as
`_extrude` writes it only when the nozzle is not at the path's first point,
GCode.cpp 7611; a nested collection's paths are chained and its loops split
from the position the nozzle really left, GCode.cpp 7039-7042, 7068-7069,
6679-6684). The layers listed in
OPEN are known to differ and are not compared (a differing layer outside OPEN
fails the check; a layer of OPEN that has become equal is reported). Pass the
CLI executable and --record to regenerate the vectors from the pinned Bambu CLI
(the recorded file was written by a build of it limited to one worker); --jobs
limits the check to some cases.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import struct
import subprocess
import tempfile
from zipfile import ZipFile

from pin_vectors import pin_vectors

ROOT = Path(__file__).resolve().parents[2]
PROJECT = ROOT / "tests/fixtures/calib_base.3mf"
# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, tree_support_paths_pin_56a57d0.json from 56a57d0.
VECTORS = pin_vectors(Path(__file__).with_name("data") / "tree_support_paths.json")

# (x0, y0, x1, y1, z0, z1)
TEE = [(7, 7, 13, 13, 0, 10), (0, 0, 20, 20, 10, 12)]
CHANGES = {"brim_type": "no_brim", "enable_support": "1"}
# case: the settings changed beside CHANGES
CASES = {
    "tree-auto": {},
    "normal-auto": {"support_type": "normal(auto)"},
    "normal-snug": {"support_type": "normal(auto)", "support_style": "snug"},
    "tree-slim": {"support_style": "tree_slim"},
    "tree-strong": {"support_style": "tree_strong"},
}

# Layers (index = CHANGE_LAYER count - 1) that still differ from slicer_cli, by case and by what differs.
# R1032: none (the slim and strong styles' first layer prints its closed support paths in the pin's
# direction since the export chains them from m_last_pos twice, GCode.cpp 5908 / 6286).
OPEN = {}

SUPPORT = ("Support", "Support interface", "Support transition")
EXTRUDE = re.compile(r"G[123] .*E\.?\d")
WIPE = re.compile(r"G[123] .*E-")
SPEED = re.compile(r"G1 F[\d.]+\s*$")
SLOPE = re.compile(r"G1 X\S+ Y\S+ Z\S+ F30000")


def boxes_stl(path, boxes):
    """Binary STL of axis-aligned boxes."""
    tris = []
    for (x0, y0, x1, y1, z0, z1) in boxes:
        v = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0), (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
        for a, b, c in [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5),
                        (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]:
            tris.append((v[a], v[b], v[c]))
    with open(path, "wb") as f:
        f.write(b"\0" * 80 + struct.pack("<I", len(tris)))
        for t in tris:
            f.write(struct.pack("<3f", 0, 0, 0))
            for p in t:
                f.write(struct.pack("<3f", *p))
            f.write(b"\0\0")


def digest(lines):
    """The number of lines and the SHA-256 of their text, so the vectors stay small."""
    return [len(lines), hashlib.sha256("\n".join(lines).encode()).hexdigest()]


def slice_job(binary, directory, changes):
    directory.mkdir()
    with ZipFile(PROJECT) as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    settings.update(CHANGES)
    settings.update(changes)
    profile, output, model = directory / "settings.json", directory / "out.gcode", directory / "tee.stl"
    profile.write_text(json.dumps(settings))
    boxes_stl(model, TEE)
    run = subprocess.run([str(binary), "--config", str(profile), "-o", str(output), str(model)], cwd=directory,
                         capture_output=True, text=True)
    if run.returncode or not output.exists():
        return {"status": run.returncode, "layers": []}
    lines = output.read_text().splitlines()
    idx = [i for i, l in enumerate(lines) if l.startswith("; CHANGE_LAYER")]
    layers = []
    for a, b in zip(idx, idx[1:] + [len(lines)]):
        feature, features, moves, wipes, speeds, spirals, heights, lifts, lead = None, [], [], [], [], 0, [], 0, 0
        for n, l in enumerate(lines[a:b], a):
            if l.strip() == "G17":
                lifts += 1
            if l.startswith("; LAYER_HEIGHT:") and feature is None:
                heights.append(l.strip())
            if l.startswith("; FEATURE:"):
                feature = l.split(":", 1)[1].strip()
                if feature in SUPPORT:
                    if not features:
                        k = n
                        while k > a and lines[k - 1].strip() and not lines[k - 1].startswith(";"):
                            k -= 1
                        lead = n - k
                    features.append(feature)
            elif feature in SUPPORT:
                if WIPE.match(l):
                    wipes.append(l.strip())
                elif EXTRUDE.match(l):
                    moves.append(l.strip())
                elif SPEED.match(l):
                    speeds.append(l.strip())
                elif l.strip() == "G17":
                    spirals += 1
        layers.append({"features": features, "moves": digest(moves), "wipes": digest(wipes), "speeds": digest(speeds),
                       "spirals": spirals, "heights": heights, "lifts": lifts, "lead": lead})
    return {"status": run.returncode, "layers": layers}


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
            print(name, "status", r["status"], "layers", len(r["layers"]), "support layers",
                  sum(1 for l in r["layers"] if l["features"]), "moves", sum(l["moves"][0] for l in r["layers"]),
                  "wipe moves", sum(l["wipes"][0] for l in r["layers"]), "spiral lifts", sum(l["spirals"] for l in r["layers"]))
        return
    expected = json.loads(VECTORS.read_text())
    bad = []
    for name in jobs:
        a, e, open_layers = actual[name], expected[name], OPEN.get(name, {})
        if a["status"] != e["status"] or len(a["layers"]) != len(e["layers"]):
            bad.append(f"{name}: status {a['status']} / {e['status']}, layers {len(a['layers'])} / {len(e['layers'])}")
            continue
        for key in ("features", "moves", "wipes", "speeds", "spirals", "heights", "lifts", "lead"):
            differing = [i for i, (x, y) in enumerate(zip(a["layers"], e["layers"])) if x[key] != y[key]]
            unexpected = [i for i in differing if i not in open_layers.get(key, [])]
            closed = [i for i in open_layers.get(key, []) if i not in differing]
            if unexpected:
                bad.append(f"{name} {key}: {len(differing)} layers differ, outside the open list: {unexpected[:12]}")
            if closed:
                print(f"note: {name} {key} of layers {closed} are equal now; take them out of OPEN")
        if not any(line.startswith(name) for line in bad):
            print(f"{name}: equal apart from its open layers: {len(a['layers'])} layers, "
                  f"{sum(l['moves'][0] for l in a['layers'])} support moves, {sum(l['wipes'][0] for l in a['layers'])} wipe moves")
    for line in bad:
        print("DIFFERS", line)
    raise SystemExit(1 if bad else 0)


if __name__ == "__main__":
    main()
