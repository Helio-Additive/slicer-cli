"""Record or check the tree supports of a 3MF project.

The tree support types run on the pin's Print, which holds the project's Model
(PrintObject.cpp 5920-5934 picks TreeSupport for a tree type); slicer_cli-rust
hands its support step the project's Model as it does for a model file. The
job is the calibration cube project with its cube replaced by a 6 mm pillar
under a 20 x 20 x 2 mm slab (the slab overhangs), supports on with
tree(auto), no brim. Compared: the exit status and, per layer, the support
features' extruding moves (their number and the SHA-256 of their lines).
Pass the CLI executable and --record to regenerate the vectors from the pinned
Bambu CLI.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import tempfile
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[2]
PROJECT = ROOT / "tests/fixtures/calib_base.3mf"
VECTORS = Path(__file__).with_name("data") / "threemf_tree_support.json"
# (x0, y0, x1, y1, z0, z1), centred on the origin as a project stores its meshes; the build item puts
# the bottom on the bed.
BOXES = [(-3, -3, 3, 3, -6, 4), (-10, -10, 10, 10, 4, 6)]
SETTINGS = {"enable_support": "1", "support_type": "tree(auto)", "brim_type": "no_brim"}


def mesh_xml():
    vertices, triangles = [], []
    for x0, y0, x1, y1, z0, z1 in BOXES:
        base = len(vertices)
        vertices += [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0), (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
        for a, b, c in [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5),
                        (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]:
            triangles.append((base + a, base + b, base + c))
    v = "".join(f'     <vertex x="{x}" y="{y}" z="{z}"/>\n' for x, y, z in vertices)
    t = "".join(f'     <triangle v1="{a}" v2="{b}" v3="{c}"/>\n' for a, b, c in triangles)
    return f"    <vertices>\n{v}    </vertices>\n    <triangles>\n{t}    </triangles>\n"


def project(path):
    with ZipFile(PROJECT) as src, ZipFile(path, "w") as dst:
        for entry in src.infolist():
            data = src.read(entry)
            if entry.filename == "3D/3dmodel.model":
                text = data.decode()
                text = re.sub(r"    <vertices>.*?</triangles>\n", mesh_xml(), text, flags=re.S)
                text = text.replace("127.999992 127.999992 12.8000002", "127.999992 127.999992 6")
                data = text.encode()
            elif entry.filename == "Metadata/project_settings.config":
                settings = json.loads(data)
                settings.update(SETTINGS)
                data = json.dumps(settings, indent=4).encode()
            dst.writestr(entry, data)


def slice_job(binary, directory):
    directory.mkdir()
    model, output = directory / "tee.3mf", directory / "out.gcode"
    project(model)
    # --project-settings-as-saved: the project's own settings are what this test is about; the plain call loads a
    # project over the presets the program ships and keeps only what the maker changed (docs/cli-reference.md).
    run = subprocess.run([binary, "--project-settings-as-saved", "-o", output, model], cwd=directory,
                         capture_output=True, text=True)
    text = output.read_text() if run.returncode == 0 and output.exists() else ""
    layers = []
    for block in text.split("; CHANGE_LAYER")[1:]:
        lines, inside = [], False
        for line in block.splitlines():
            if line.startswith("; FEATURE:"):
                inside = "Support" in line
            elif inside and line.startswith("G1 ") and " E" in line and "E-" not in line:
                lines.append(line)
        layers.append([len(lines), hashlib.sha256("\n".join(lines).encode()).hexdigest()[:16]])
    return {"status": run.returncode, "layers": layers}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        actual = slice_job(args.binary.resolve(), Path(tmp) / "tee")
    if args.record:
        VECTORS.write_text(json.dumps(actual) + "\n")
    else:
        expected = json.loads(VECTORS.read_text())
        if actual != expected:
            bad = [i for i, (a, e) in enumerate(zip(actual["layers"], expected["layers"])) if a != e]
            raise SystemExit(f"status {actual['status']} / {expected['status']}, layers {len(actual['layers'])} / "
                             f"{len(expected['layers'])}, differing layers {bad[:10]} ({len(bad)})")


if __name__ == "__main__":
    main()
