"""Record or check the toolpaths and lifts of a tree support.

The job is a 6 mm pillar under a 20 x 20 x 2 mm slab ("tee"), sliced with
calib_base's X1C settings, supports on (tree(auto), which slicer_cli makes with
the organic tree support) and no brim. slicer_cli simplifies the support
toolpaths in their own step (posSimplifySupportPath, PrintObject.cpp 1412-1427:
with arc fitting the support paths are fitted, Layer.cpp 622-686), adds each
support layer's islands to the region a travel lifts over in a spiral
(REGISTER_SUPPORTS_FOR_LIFT, PrintObject.cpp 1280, 1308-1322; GCode.cpp
8371-8425, 8445, 8490), wipes after a tree support path forward along the
path instead of back over it (GCode.cpp 6932-6947), and keeps the support paths
of the generator's cooldown areas (overhang degree 10, SupportCommon.cpp
2743-2747) out of the layer-time slowdown (GCode.cpp 7930-7936), so their
feedrate lines stay at the support speed.
slicer_cli-rust makes tree supports through that support step unless
TREE_SUPPORT_ORGANIC_PIN=0. Compared per layer: the support features in order, the
extruding moves inside them, the wipe moves inside them, the feedrate lines
inside them (each list as its length and the SHA-256 of its lines) and the
number of spiral lifts inside them. The
layers listed in OPEN are known to differ and are not compared (a differing
layer outside OPEN fails the check; a layer of OPEN that has become equal is
reported). Pass the CLI executable and --record to regenerate the vectors from
the pinned Bambu CLI (the recorded file was written by a build of it limited
to one worker).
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

ROOT = Path(__file__).resolve().parents[2]
PROJECT = ROOT / "tests/fixtures/calib_base.3mf"
VECTORS = Path(__file__).with_name("data") / "tree_support_paths.json"

# (x0, y0, x1, y1, z0, z1)
TEE = [(7, 7, 13, 13, 0, 10), (0, 0, 20, 20, 10, 12)]
CHANGES = {"brim_type": "no_brim", "enable_support": "1"}

# Layers (index = CHANGE_LAYER count - 1) that still differ from slicer_cli, by what differs.
# Layers 1 and 46: slicer_cli lifts in a spiral on travels where slicer_cli-rust slopes; layer 1's
# slowed feedrate follows its lifts' time.
OPEN = {"speeds": [1], "spirals": [1, 46]}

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


def slice_job(binary, directory):
    with ZipFile(PROJECT) as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    settings.update(CHANGES)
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
        feature, features, moves, wipes, speeds, spirals = None, [], [], [], [], 0
        for l in lines[a:b]:
            if l.startswith("; FEATURE:"):
                feature = l.split(":", 1)[1].strip()
                if feature in SUPPORT:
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
                       "spirals": spirals})
    return {"status": run.returncode, "layers": layers}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        actual = slice_job(args.binary.resolve(), Path(tmp))
    if args.record:
        VECTORS.write_text(json.dumps(actual) + "\n")
        print("status", actual["status"], "layers", len(actual["layers"]), "support layers",
              sum(1 for l in actual["layers"] if l["features"]), "moves", sum(l["moves"][0] for l in actual["layers"]),
              "wipe moves", sum(l["wipes"][0] for l in actual["layers"]),
              "spiral lifts", sum(l["spirals"] for l in actual["layers"]))
        return
    expected = json.loads(VECTORS.read_text())
    bad = []
    if actual["status"] != expected["status"] or len(actual["layers"]) != len(expected["layers"]):
        bad.append(f"status {actual['status']} / {expected['status']}, layers {len(actual['layers'])} / {len(expected['layers'])}")
    else:
        for key in ("features", "moves", "wipes", "speeds", "spirals"):
            differing = [i for i, (a, e) in enumerate(zip(actual["layers"], expected["layers"])) if a[key] != e[key]]
            unexpected = [i for i in differing if i not in OPEN.get(key, [])]
            closed = [i for i in OPEN.get(key, []) if i not in differing]
            if unexpected:
                bad.append(f"{key}: {len(differing)} layers differ, outside the open list: {unexpected[:12]}")
            if closed:
                print(f"note: {key} of layers {closed} are equal now; take them out of OPEN")
    for line in bad:
        print("DIFFERS", line)
    if not bad:
        print(f"equal apart from the open layers {OPEN}: {len(actual['layers'])} layers, "
              f"{sum(l['moves'][0] for l in actual['layers'])} support moves, "
              f"{sum(l['wipes'][0] for l in actual['layers'])} wipe moves")
    raise SystemExit(1 if bad else 0)


if __name__ == "__main__":
    main()
