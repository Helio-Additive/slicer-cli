"""Record or check the brim of small jobs.

slicer_cli makes the brim with Brim.cpp's make_brim in the psSkirtBrim step
(Print.cpp 2749-2760), the brim width of auto_brim from the volumes, the
filaments and the print speeds (Model::setExtruderParams / setPrintSpeedTable,
filled before process(), main.cpp 11869-11886), and the G-code prints each
object's brim before the object on the first layer (GCode.cpp 5925-5937).
Each job slices a generated STL with calib_base's X1C settings and a brim
setting, or the calib_base project itself with the brim setting written into
its project settings. Compared per job: the exit status, the number of "; FEATURE: Brim"
blocks, every G-code line inside them, and the features of the first layer in
order. Pass the CLI executable and --record to regenerate the vectors from the
pinned Bambu CLI; --jobs limits the check to some jobs.
"""
import argparse
import json
import math
from pathlib import Path
import re
import struct
import subprocess
import tempfile
from zipfile import ZipFile

from pin_vectors import pin_vectors

ROOT = Path(__file__).resolve().parents[2]
PROJECT = ROOT / "tests/fixtures/calib_base.3mf"
# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, live_brim_pin_56a57d0.json from 56a57d0.
VECTORS = pin_vectors(Path(__file__).with_name("data") / "live_brim.json")


def stl(path, boxes):
    """Binary STL of axis-aligned boxes (x0, y0, x1, y1, height[, z0]); a box with a hole is 4 boxes."""
    tris = []
    for box in boxes:
        x0, y0, x1, y1, h = box[:5]
        z0 = box[5] if len(box) > 5 else 0
        v = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0), (x0, y0, z0 + h), (x1, y0, z0 + h), (x1, y1, z0 + h), (x0, y1, z0 + h)]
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


def ring(size, hole, h):
    """A square of side `size` with a centred square hole of side `hole`, as four boxes that share faces."""
    a, b = (size - hole) / 2, (size + hole) / 2
    return [(0, 0, size, a, h), (0, b, size, size, h), (0, a, a, b, h), (b, a, size, b, h)]


MODELS = {
    "tall": [(0, 0, 6, 6, 60)],
    "block": [(0, 0, 20, 20, 5)],
    "ring": ring(30, 16, 5),
    # A pillar under a wide slab: the slab overhangs, so supports stand on the bed beside the pillar.
    "tee": [(7, 7, 13, 13, 10), (0, 0, 20, 20, 2, 10)],
}

# name: (model, settings changes, extra model copies)
CASES = {
    "auto-tall-box": ("tall", {"brim_type": "auto_brim"}, 1),
    "auto-block": ("block", {"brim_type": "auto_brim"}, 1),
    "outer-only": ("block", {"brim_type": "outer_only", "brim_width": "3"}, 1),
    "outer-only-gap": ("block", {"brim_type": "outer_only", "brim_width": "3", "brim_object_gap": "0.5"}, 1),
    "inner-only-ring": ("ring", {"brim_type": "inner_only", "brim_width": "3"}, 1),
    "outer-and-inner-ring": ("ring", {"brim_type": "outer_and_inner", "brim_width": "3"}, 1),
    "no-brim": ("block", {"brim_type": "no_brim", "brim_width": "3"}, 1),
    "outer-only-two-objects": ("block", {"brim_type": "outer_only", "brim_width": "3"}, 2),
    # The calibration cube project itself, with the brim setting written into its project settings.
    "project-outer-only": ("project", {"brim_type": "outer_only", "brim_width": "3"}, 1),
    "project-auto": ("project", {"brim_type": "auto_brim"}, 1),
    # Supports on the bed: the pin's brim around the support islands (Brim.cpp, supportBrimMap).
    "outer-only-support": ("tee", {"brim_type": "outer_only", "brim_width": "3", "enable_support": "1"}, 1),
}


def first_layer(lines):
    """Lines of the first printed layer: from the first "; CHANGE_LAYER" to the second."""
    idx = [i for i, l in enumerate(lines) if l.startswith("; CHANGE_LAYER")]
    if not idx:
        return []
    end = idx[1] if len(idx) > 1 else len(lines)
    return lines[idx[0]:end]


def slice_case(binary, directory, model, changes, copies):
    directory.mkdir()
    with ZipFile(PROJECT) as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    settings.update(changes)
    profile, output = directory / "settings.json", directory / "out.gcode"
    profile.write_text(json.dumps(settings))
    models = []
    if model == "project":
        m = directory / "project.3mf"
        with ZipFile(PROJECT) as src, ZipFile(m, "w") as dst:
            for entry in src.infolist():
                data = src.read(entry)
                if entry.filename == "Metadata/project_settings.config":
                    data = json.dumps(settings, indent=4).encode()
                dst.writestr(entry, data)
        # --project-settings-as-saved: the project's own settings are what this test is about; the plain call loads a
        # project over the presets the program ships and keeps only what the maker changed (docs/cli-reference.md).
        command = [str(binary), "--project-settings-as-saved", "-o", str(output), str(m)]
    else:
        for i in range(copies):
            m = directory / f"{model}_{i}.stl"
            stl(m, MODELS[model])
            models.append(str(m))
        command = [str(binary), "--config", str(profile), "-o", str(output)] + models
    run = subprocess.run(command, cwd=directory, capture_output=True, text=True)
    if run.returncode or not output.exists():
        return {"status": run.returncode, "brim": [], "layer0_features": [], "brim_blocks": 0}
    lines = output.read_text().splitlines()
    brim, inside = [], False
    for l in lines:
        if l.startswith("; FEATURE:"):
            inside = l.strip() == "; FEATURE: Brim"
            if inside:
                brim.append(l)
            continue
        if inside:
            if l.startswith(";LAYER_CHANGE") or l.startswith("; CHANGE_LAYER"):
                inside = False
                continue
            brim.append(l)
    layer0 = first_layer(lines)
    features = [l.split(":", 1)[1].strip() for l in layer0 if l.startswith("; FEATURE:")]
    return {"status": run.returncode, "brim_blocks": sum(1 for l in lines if l.strip() == "; FEATURE: Brim"),
            "layer0_features": features, "brim": brim}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    parser.add_argument("--jobs", help="comma-separated job names (default: all)")
    args = parser.parse_args()
    jobs = args.jobs.split(",") if args.jobs else list(CASES)
    with tempfile.TemporaryDirectory() as tmp:
        actual = {name: slice_case(args.binary.resolve(), Path(tmp) / name, *CASES[name]) for name in jobs}
    if args.record:
        # Only the jobs run are re-recorded; the others keep their vectors.
        recorded = json.loads(VECTORS.read_text()) if VECTORS.exists() else {}
        recorded.update(actual)
        actual = {name: recorded[name] for name in CASES if name in recorded}
        VECTORS.write_text(json.dumps(actual, indent=1) + "\n")
        for name, r in actual.items():
            print(name, r["status"], r["brim_blocks"], len(r["brim"]), r["layer0_features"][:6])
    else:
        expected = json.loads(VECTORS.read_text())
        bad = [name for name in actual if actual[name] != expected[name]]
        for name in bad:
            a, e = actual[name], expected[name]
            first = next((i for i, (x, y) in enumerate(zip(a["brim"], e["brim"])) if x != y), min(len(a["brim"]), len(e["brim"])))
            print("DIFFERS", name, "status", a["status"], e["status"], "blocks", a["brim_blocks"], e["brim_blocks"],
                  "lines", len(a["brim"]), len(e["brim"]), "first brim line", first,
                  a["brim"][first:first + 1], e["brim"][first:first + 1], "layer0", a["layer0_features"] == e["layer0_features"])
        raise SystemExit(1 if bad else 0)


if __name__ == "__main__":
    main()
