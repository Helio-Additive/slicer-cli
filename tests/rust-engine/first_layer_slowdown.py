"""Record or check the feedrates of a first layer shorter than the layer time.

The job is a 6 mm pillar under a 20 x 20 x 2 mm slab, sliced with calib_base's
X1C settings, no brim and no supports. The pillar's first layer takes less
than the filament's slow_down_layer_time, and slicer_cli slows it down as any
other layer: the cooling takes `cooling_slow_down_enabled` from
slow_down_for_layer_cooling on every layer (GCodeEditor.cpp 117); only the z
smoothing of the outer walls leaves the first layer out (GCodeEditor.cpp 94,
227). So the first layer's walls and bottom surface are written with the
slowed feedrate, and its wipe sets its own feedrate again.
Compared: the exit status, the number of layers, and per layer the feedrate
lines (`G1 F<n>`) in order, in full for the first three layers and as their
number and SHA-256 for the others. Pass the CLI executable and --record to
regenerate the vectors from the pinned Bambu CLI (the recorded file was written
by a build of it limited to one worker).
"""
import argparse
import json
from pathlib import Path
import subprocess
import tempfile
from zipfile import ZipFile

from tree_support_paths import PROJECT, SPEED, TEE, boxes_stl, digest

VECTORS = Path(__file__).with_name("data") / "first_layer_slowdown.json"
CHANGES = {"brim_type": "no_brim", "enable_support": "0"}
IN_FULL = 3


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
    for n, (a, b) in enumerate(zip(idx, idx[1:] + [len(lines)])):
        speeds = [l.strip() for l in lines[a:b] if SPEED.match(l)]
        layers.append(speeds if n < IN_FULL else digest(speeds))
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
        print("status", actual["status"], "layers", len(actual["layers"]), "first layer", actual["layers"][:1])
        return
    expected = json.loads(VECTORS.read_text())
    if actual == expected:
        print(f"equal: status {actual['status']}, {len(actual['layers'])} layers, first layer {actual['layers'][:1]}")
        return
    differing = [i for i, (x, y) in enumerate(zip(actual["layers"], expected["layers"])) if x != y]
    print("DIFFERS status", actual["status"], expected["status"], "layers", len(actual["layers"]), len(expected["layers"]),
          "differing layers", differing[:12], "first layer", actual["layers"][:1], expected["layers"][:1])
    raise SystemExit(1)


if __name__ == "__main__":
    main()
