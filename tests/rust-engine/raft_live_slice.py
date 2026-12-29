"""Record or check the layers of an object printed on a raft.

The job is the pillar under a slab of tree_support_paths.py (calib_base's X1C
settings, supports on, no brim) with `raft_layers` 2 or 3, under tree(auto)
and normal(auto) supports. The pin lays the object above the raft: its layers
are numbered from `raft_layers` and placed at `hi + object_print_z_min`
(PrintObjectSlice.cpp 37-60 new_layers, Slicing.cpp
SlicingParameters::create_from_config: the first object layer is a regular
layer when there is a raft), and the support generators print the raft below
it. Compared per case: the exit status, the number of layers, every layer's
`; Z_HEIGHT`, the number of support feature blocks of each kind and the number
of feature blocks of every kind (the first object layer above the raft detects
no overhang, PerimeterGenerator.cpp 351 and 667 `layer_id > raft_layers`) and
the line widths of the walls of that layer (not the first layer's: its regions
carry the layer's id, LayerRegion.cpp 28 `m_layer->id() == 0`) and the
extruding moves of its outer wall (no Elephant foot compensation above a raft,
PrintObjectSlice.cpp 2277-2280), and the SHA-256 of that layer's lines less
M73, and the number of spiral lifts (`G17`; the lift's overhangs are detected
from the object layer above `raft_layers + 1`, PrintObject.cpp 1293-1300), and
the SHA-256 of the whole G-code: the first object layer is not a first layer
(its own speeds and accelerations, the bridge speed for its bottom surface over
the raft gap, GCode.hpp 713, GCode.cpp 7752-7779) while the raft's base layer
is one, and every raft layer is cooled on its own (GCode.cpp 4941-4949, 6399
`cooling_buffer_flush = object_layer || raft_layer || last_layer`), so with two
raft layers, and with three (the filler's layer id less the object's first\nlayer's, Fill.cpp 701 and 914), the port's file is slicer_cli's byte for byte;
so is it on a gapless raft, whose first object layer's bottom surface prints at
internal_solid_infill_speed (GCode.cpp 7777-7778). The
keys listed in OPEN are printed, not asserted, until the port matches them. Pass the
CLI executable and --record to regenerate the vectors from the pinned Bambu CLI
(the recorded file was written by a build of it limited to one worker).
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from zipfile import ZipFile

from pin_vectors import pin_vectors

sys.path.insert(0, str(Path(__file__).resolve().parent))
import tree_support_paths as tee  # noqa: E402

# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, raft_live_slice_pin_56a57d0.json from 56a57d0.
VECTORS = pin_vectors(Path(__file__).with_name("data") / "raft_live_slice.json")
CASES = {
    "tree-raft2": {"raft_layers": "2"},
    "tree-raft3": {"raft_layers": "3"},
    "normal-raft2": {"support_type": "normal(auto)", "raft_layers": "2"},
    "normal-raft3": {"support_type": "normal(auto)", "raft_layers": "3"},
    # A gapless raft (raft_contact_distance 0): the first object layer's bottom surface is off the bed and does not
    # bridge a gap, so it prints at internal_solid_infill_speed (GCode.cpp 7777-7778; set apart from the wall speed).
    "normal-raft2-gapless": {"support_type": "normal(auto)", "raft_layers": "2", "raft_contact_distance": "0",
                             "internal_solid_infill_speed": "100"},
}
# Keys printed, not asserted, until the port matches them: none since R1031 (the filler's layer id counts from
# the object's first layer, Fill.cpp 701 and 914, so the third raft layer no longer turns the slab's solid infill
# by 90 degrees).
OPEN = {}
# Run again with an environment for the port, compared with the record of the named case.
OPT_IN = {}


def slice_case(binary, directory, changes, env=None):
    with ZipFile(tee.PROJECT) as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    settings.update(tee.CHANGES)
    settings.update(changes)
    profile, model, output = directory / "settings.json", directory / "tee.stl", directory / "out.gcode"
    profile.write_text(json.dumps(settings))
    tee.boxes_stl(model, tee.TEE)
    run = subprocess.run([str(binary), "--config", str(profile), "-o", str(output), str(model)], cwd=directory,
                         capture_output=True, text=True, env=dict(os.environ, **(env or {})))
    if run.returncode or not output.exists():
        return {"status": run.returncode}
    lines = output.read_text().splitlines()
    features, every = {}, {}
    for line in lines:
        if line.startswith("; FEATURE:"):
            kind = line.split(":", 1)[1].strip()
            every[kind] = every.get(kind, 0) + 1
            if kind.startswith("Support"):
                features[kind] = features.get(kind, 0) + 1
    base_walls, base_outer, z, base_z, feature = [], [], None, None, None
    for line in lines:
        if line.startswith("; Z_HEIGHT:"):
            z = line.split(":", 1)[1].strip()
        elif line.startswith("; FEATURE:"):
            feature = line.split(":", 1)[1].strip()
            if base_z is None and feature in ("Inner wall", "Outer wall"):
                base_z = z
        elif line.startswith("; LINE_WIDTH:") and z == base_z and feature in ("Inner wall", "Outer wall"):
            base_walls.append([feature, line.split(":", 1)[1].strip()])
        elif line.startswith("G1 X") and " E" in line and z == base_z and feature == "Outer wall":
            base_outer.append(line.split(" E")[0])
    base_layer, z = [], None
    for line in lines:
        if line.startswith("; Z_HEIGHT:"):
            z = line.split(":", 1)[1].strip()
        if z == base_z and not line.startswith("M73"):
            base_layer.append(line)
    return {"status": run.returncode,
            "gcode": hashlib.sha256(output.read_bytes()).hexdigest(),
            "object_base_layer": hashlib.sha256("\n".join(base_layer).encode()).hexdigest(),
            "object_base_wall_widths": base_walls,
            "object_base_outer_wall": base_outer,
            "layers": sum(1 for l in lines if l.startswith("; CHANGE_LAYER")),
            "spiral_lifts": sum(1 for l in lines if l.startswith("G17")),
            "z_heights": [l.split(":", 1)[1].strip() for l in lines if l.startswith("; Z_HEIGHT:")],
            "support_features": dict(sorted(features.items())),
            "features": dict(sorted(every.items()))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    actual = {}
    for name, changes in CASES.items():
        with tempfile.TemporaryDirectory() as tmp:
            actual[name] = slice_case(args.binary.resolve(), Path(tmp), changes)
    if not args.record:
        for name, (case, env) in OPT_IN.items():
            with tempfile.TemporaryDirectory() as tmp:
                actual[name] = slice_case(args.binary.resolve(), Path(tmp), CASES[case], env)
    if args.record:
        VECTORS.write_text(json.dumps(actual, indent=1) + "\n")
        print({k: (v.get("status"), v.get("layers")) for k, v in actual.items()})
        return
    expected = json.loads(VECTORS.read_text())
    failed = False
    for name in list(CASES) + list(OPT_IN):
        a, e = actual.get(name, {}), expected.get(OPT_IN[name][0] if name in OPT_IN else name, {})
        differs = [key for key in sorted(set(a) | set(e)) if a.get(key) != e.get(key)]
        open_keys = [key for key in differs if key in OPEN.get(name, [])]
        closed = [key for key in differs if key not in OPEN.get(name, [])]
        for key in open_keys:
            print(f"{name}: OPEN, differs in {key}")
        if not closed:
            print(f"{name}: equal ({e.get('layers')} layers)" + (" except the OPEN keys" if open_keys else ""))
            continue
        failed = True
        for key in closed:
            print(f"{name}: DIFFERS in {key}")
    if failed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
