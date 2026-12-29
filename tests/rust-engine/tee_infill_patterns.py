"""Record or check the pillar under a slab without supports, sliced with one sparse infill pattern per case.

The job is the tee of tree_support_paths.py (calib_base's X1C settings, no
brim) with `enable_support` 0 and the case's `sparse_infill_pattern`. Compared
per case: the exit status, the number of lines and the SHA-256 of the whole
G-code file. honeycomb (R1032): the internal bridge above the sparse infill
takes its angle from the lower layer's sparse infill lines
(generate_sparse_infill_polylines_for_anchoring, Fill.cpp 912 / 971 runs the
region's own filler, FillHoneycomb), so anchors laid by another generator turn
the bridge. 3dhoneycomb (R1032): Fill3DHoneycomb through Fill::fill_surface
with the layer's print_z and the region's density (Fill3DHoneycomb.cpp
190-296), for the sparse infill and its anchors. lightning (R1033): the object's
FillLightning::Generator (PrintObject.cpp 2865-2952 builds it in
bridge_over_infill on the fill surfaces grown under the bridges, Generator.cpp
66-230) handed to the sparse infill and its anchors (Fill.cpp 723 / 921).
supportcubic and adaptivecubic (R1034): the object's octrees
(PrintObject::prepare_adaptive_infill_data, PrintObject.cpp 1430-1465: the
mesh rotated into the octree's frame and the internal bridges triangulated,
built in bridge_over_infill, 2958-2966) handed to FillAdaptive::Filler for the
sparse infill and its anchors (Fill.cpp 705 / 918), whose paths stay
reversible, and no lower sparse lines for the floating vertical shell above
such an infill (Fill.cpp 748-754). Pass the CLI executable and --record to regenerate the vectors from
the pinned Bambu CLI (the recorded file was written by a build of it limited to
one worker).
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from zipfile import ZipFile

from pin_vectors import pin_vectors

sys.path.insert(0, str(Path(__file__).resolve().parent))
import tree_support_paths as tee  # noqa: E402

# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, tee_infill_patterns_pin_56a57d0.json from 56a57d0.
VECTORS = pin_vectors(Path(__file__).with_name("data") / "tee_infill_patterns.json")
CASES = {
    "honeycomb": {"sparse_infill_pattern": "honeycomb"},
    "3dhoneycomb": {"sparse_infill_pattern": "3dhoneycomb"},
    "lightning": {"sparse_infill_pattern": "lightning"},
    "lightning-40": {"sparse_infill_pattern": "lightning", "sparse_infill_density": "40%"},
    "supportcubic": {"sparse_infill_pattern": "supportcubic"},
    "adaptivecubic": {"sparse_infill_pattern": "adaptivecubic"},
}
# Keys a case is known to differ in still (case -> keys); checked to keep differing so a fix shows up.
OPEN = {}


def slice_case(binary, directory, changes):
    with ZipFile(tee.PROJECT) as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    settings.update(tee.CHANGES)
    settings.update({"enable_support": "0"})
    settings.update(changes)
    profile, model, output = directory / "settings.json", directory / "tee.stl", directory / "out.gcode"
    profile.write_text(json.dumps(settings))
    tee.boxes_stl(model, tee.TEE)
    run = subprocess.run([str(binary), "--config", str(profile), "-o", str(output), str(model)], cwd=directory,
                         capture_output=True, text=True)
    if run.returncode or not output.exists():
        return {"status": run.returncode}
    data = output.read_bytes()
    return {"status": run.returncode, "lines": data.count(b"\n"), "gcode": hashlib.sha256(data).hexdigest()}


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
        differs = sorted(key for key in set(a) | set(e) if a.get(key) != e.get(key))
        open_keys = sorted(OPEN.get(name, ()))
        if differs == open_keys:
            print(f"{name}: equal ({e.get('lines')} lines)" + (f", open: {', '.join(open_keys)}" if open_keys else ""))
            continue
        failed = True
        for key in differs:
            if key not in open_keys:
                print(f"{name}: DIFFERS in {key}")
        for key in open_keys:
            if key not in differs:
                print(f"{name}: {key} is equal now: remove it from OPEN")
    if failed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
