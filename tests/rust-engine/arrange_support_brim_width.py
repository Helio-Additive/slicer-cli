"""Record or check where `--slice 1` places two model files with supports against the pinned Bambu CLI.

main.cpp's arrange_on_bed (4471-4783) builds each instance's item with get_instance_arrange_poly
(ModelArrange.cpp 158-181): the object's supports widen it (6 mm for normal(auto) / normal(manual),
max(24, raft_first_layer_expansion) and has_tree_support for the tree types, 0 without supports), and the item
carries the instance's height (R1040 CLI_ARRANGE_SUPPORT_BRIM_WIDTH); the slice takes the tower position the arrangement
clamped (main.cpp 4621-4636, CLI_ARRANGE_TOWER_POSITION), the arrangement reading the front end's config before
the per-filament vectors are widened (11341 before 11596, CLI_ARRANGE_FRONT_END_CONFIG). The job is support_filament_passes.py's
pillar under a slab with two filaments and both support filaments set, as two model files (a.stl, b.stl).
Compared per case: the exit status, the `arranged` event's objects and the first layer's extrusion extent in X and
Y. Keys in OPEN are known to differ and are checked to keep differing, so a fix shows up. Pass the CLI executable
and --record to regenerate the vectors from the pinned Bambu CLI (the recorded file was written by a build of it
limited to one worker).
"""
import argparse
import json
from pathlib import Path
import re
import subprocess
import tempfile
from zipfile import ZipFile

from tree_support_paths import CHANGES, PROJECT, TEE, boxes_stl
from support_filament_passes import TWO

VECTORS = Path(__file__).with_name("data") / "arrange_support_brim_width.json"
CASES = {
    "normal-auto": dict(TWO, support_type="normal(auto)"),
    "normal-manual": dict(TWO, support_type="normal(manual)"),
    "tree-auto": dict(TWO),
    "tree-raft-expansion-30": dict(TWO, raft_first_layer_expansion="30"),
    "no-support": dict(TWO, enable_support="0"),
}
# None: the placement and the tower position are slicer_cli's in every case.
OPEN = {}
EXTRUDE = re.compile(r"G1 .*E\.?\d")
NUMBER = re.compile(r"([XY])(-?[\d.]+)")


def slice_job(binary, directory, changes):
    directory.mkdir()
    with ZipFile(PROJECT) as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    settings.update(CHANGES)
    settings.update(changes)
    (directory / "settings.json").write_text(json.dumps(settings))
    boxes_stl(directory / "a.stl", TEE)
    boxes_stl(directory / "b.stl", TEE)
    run = subprocess.run([str(binary), "--config", "settings.json", "--slice", "1", "--outputdir", "out", "a.stl", "b.stl"],
                         cwd=directory, capture_output=True, text=True)
    result = {"status": run.returncode}
    for line in (run.stdout + run.stderr).splitlines():
        if line.startswith("[[SLICER_EVENT]]") and '"event":"arranged"' in line:
            result["arranged"] = json.loads(line.split(" ", 1)[1])["objects"]
    output = directory / "out" / "plate_1.gcode"
    if output.exists():
        layer, extent = 0, {}
        for line in output.read_text().splitlines():
            if line.startswith("; CHANGE_LAYER"):
                layer += 1
                if layer > 1:
                    break
            elif layer == 1 and EXTRUDE.match(line):
                for axis, value in NUMBER.findall(line):
                    lo, hi = extent.get(axis, (value, value))
                    extent[axis] = (min(lo, value, key=float), max(hi, value, key=float))
        result["first_layer_min"] = {a: extent[a][0] for a in sorted(extent)}
        result["first_layer_max"] = {a: extent[a][1] for a in sorted(extent)}
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    got = {}
    with tempfile.TemporaryDirectory() as tmp:
        for name, changes in CASES.items():
            got[name] = slice_job(args.binary.resolve(), Path(tmp) / name, changes)
    if args.record:
        VECTORS.write_text(json.dumps(got, indent=1, sort_keys=True) + "\n")
        return 0
    expected = json.loads(VECTORS.read_text())
    failures = 0
    for name in CASES:
        for key in sorted(set(expected[name]) | set(got[name])):
            same = expected[name].get(key) == got[name].get(key)
            if same == (key in OPEN.get(name, ())):
                failures += 1
                print(f"FAIL {name} {key}: want {expected[name].get(key)!r}, got {got[name].get(key)!r}"
                      + (" (listed as open; it matches now)" if same else ""))
    print(f"{len(CASES) - 0} cases, {failures} failures")
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
