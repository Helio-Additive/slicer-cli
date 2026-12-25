"""Record or check several objects with supports printed extruder by extruder against the pinned Bambu CLI.

Two copies of tree_support_paths.py's tee (a.stl and b.stl) on support_filament_passes.py's settings with normal(auto)
supports, the support base on filament 1 and the interface on filament 2, sliced with `--slice 1` (main.cpp: one
PrintObject per file; the arrangement keeps the supports' brim width apart, ModelArrange.cpp 158-176). The tool
ordering collects both objects' filaments and their support layers' filaments into one LayerTools per print_z
(ToolOrdering.cpp 305-347, 557-603, 1112-1194) and GCode::process_layer prints each instance's supports in the
support and interface filaments' passes (GCode.cpp 5262-5300, 5876-5912; R1039 SEVERAL_OBJECTS_SUPPORTS). The
start G-code's bed-mesh area holds both objects' first-layer islands, each moved by its own instance's shift
(Print.cpp 3061-3080; R1040 FIRST_LAYER_HULL_SEVERAL_OBJECTS), and a travel between the objects lifts in a spiral
where it crosses either object's overhangs (GCode.cpp 8384-8436; R1040 OVERHANGS_PRINT_FRAME). Cases: `tower` (the
prime tower on, the supports at the objects' layers) and `own-support-layers` (no prime tower: the support layers
keep their own heights and those between the object layers get layer tools of their own, for both objects; R1040
SEVERAL_OBJECTS_OWN_SUPPORT_LAYERS), and `dontcare-tower`, `dontcare-no-tower`, `dontcare-normal-tower` (both support
filaments "don't care", the sparse infill on filament 2: a tool change flushes into the objects' supports in their order
and the wipe pass goes over every instance before `; PURGING FINISHED`; R1041 SEVERAL_OBJECTS_DONTCARE_SUPPORTS,
WIPING_SUPPORT_VOLUME_DOUBLE). Compared per case: the exit status, the number of G-code lines, the number of
T commands, of `; OBJECT_ID` lines and of spiral lifts (`G17`), the start G-code's `G29 A` line, the config block's
`; wipe_tower_y` line (the tower position the arrangement clamps, main.cpp 4621-4634) and the SHA-256 of the
file without that line and without the tower's own moves (lines whose Y lies past 200 mm), and of the whole file.
Keys in OPEN are known to differ and are checked to keep differing, so a fix shows up. Pass the CLI executable and
--record to regenerate the vectors from the pinned Bambu CLI (the recorded file was written by a build of it
limited to one worker); --jobs limits the check to some cases.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import tempfile
from zipfile import ZipFile

from tree_support_paths import CHANGES, PROJECT, TEE, boxes_stl

from pin_vectors import pin_vectors

# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, several_objects_supports_pin_56a57d0.json from 56a57d0.
VECTORS = pin_vectors(Path(__file__).with_name("data") / "several_objects_supports.json")
TWO = {"enable_prime_tower": "1", "filament_colour": ["#00AE42", "#E28C00"], "filament_map": ["1", "1"],
       "support_filament": "1", "support_interface_filament": "2", "support_type": "normal(auto)"}
# The supports on "don't care" filaments (both 0), the sparse infill on filament 2, two skirt loops and the tower: a
# tool change flushes into the objects' supports in their order (WipingExtrusions::mark_wiping_extrusions per object,
# ToolOrdering.cpp 4045-4090, the volume taken in double), and each extruder's instances are walked twice, the wipe
# pass over all of them, then `; PURGING FINISHED`, then the rest (GCode.cpp 5822-5830). R1041
# SEVERAL_OBJECTS_DONTCARE_SUPPORTS, WIPING_SUPPORT_VOLUME_DOUBLE.
DONTCARE = {"enable_prime_tower": "1", "filament_colour": ["#00AE42", "#E28C00"], "filament_map": ["1", "1"],
            "sparse_infill_filament": "2", "skirt_loops": "2"}
CASES = {
    "tower": dict(TWO),
    "own-support-layers": dict(TWO, enable_prime_tower="0"),
    "dontcare-tower": dict(DONTCARE),
    # Without the tower: every change through GCode::set_extruder, the supports at their own heights.
    "dontcare-no-tower": dict(DONTCARE, enable_prime_tower="0"),
    "dontcare-normal-tower": dict(DONTCARE, support_type="normal(auto)"),
    # With a 3 mm outer brim: the skirt goes around both objects, their supports and the brims (Print.cpp 2893-2935;
    # R1041 SKIRT_SEVERAL_OBJECTS_SUPPORTS), the supports' first-layer islands each by its object's shift (R1043).
    "dontcare-brim-tower": dict(DONTCARE, brim_type="outer_only", brim_width="3"),
    # Printed by object (no tower: Print::apply turns it off for a print by object of several objects): each object
    # through its own ToolOrdering with its supports (ByObjectPrintData.cpp 86-208), and a travel's lift asks the
    # overhangs of every object's layers in the window, the other object's too (GCode.cpp 8376-8436). R1042
    # BY_OBJECT_SEVERAL_FILAMENTS, BY_OBJECT_OVERHANG_WINDOW.
    "dontcare-by-object": dict(DONTCARE, enable_prime_tower="0", print_sequence="by object"),
    # The same with normal(auto) supports: their layers keep heights of their own, each with layer tools whose "don't
    # care" tool is the layer's first (ToolOrdering.cpp 305-347, 383-445; GCode.cpp 5367-5401). R1042
    # DONTCARE_OWN_LAYERS_PASSES.
    "dontcare-normal-by-object": dict(DONTCARE, enable_prime_tower="0", print_sequence="by object",
                                      support_type="normal(auto)"),
}
# The tower's position (main.cpp 4621-4634, R1040 CLI_ARRANGE_TOWER_POSITION) and with it the bed-mesh area and the
# tower's moves are slicer_cli's now.
# The bed-mesh area of `dontcare-brim-tower` and the skirt around it take each object's first support layer's islands
# moved by that object's shift (Print.cpp 3061-3080; R1043 SKIRT_SUPPORT_ISLANDS_OBJECT_SHIFT).
OPEN = {}
TOWER_MOVE = re.compile(r"^G1 .*Y(2\d\d\.\d*)")


def slice_job(binary, directory, changes):
    directory.mkdir()
    with ZipFile(PROJECT) as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    settings.update(CHANGES)
    settings.update(changes)
    (directory / "settings.json").write_text(json.dumps(settings))
    boxes_stl(directory / "a.stl", TEE)
    boxes_stl(directory / "b.stl", TEE)
    run = subprocess.run([str(binary), "--config", "settings.json", "--slice", "1", "a.stl", "b.stl"], cwd=directory,
                         capture_output=True, text=True)
    output = directory / "plate_1.gcode"
    if run.returncode or not output.exists():
        return {"status": run.returncode}
    data = output.read_bytes()
    lines = output.read_text().splitlines()
    tower_y = [line for line in lines if line.startswith("; wipe_tower_y")]
    g29 = [line.strip() for line in lines if line.strip().startswith("G29 A")]
    kept = "\n".join(line for line in lines if not line.startswith("; wipe_tower_y") and not TOWER_MOVE.match(line))
    return {"status": run.returncode, "lines": data.count(b"\n"),
            "tool_changes": sum(1 for line in lines if re.fullmatch(r"T\d+", line.strip())),
            "object_ids": sum(1 for line in lines if line.startswith("; OBJECT_ID")),
            "spiral_lifts": sum(1 for line in lines if line.strip() == "G17"),
            "g29": g29, "wipe_tower_y": tower_y,
            "gcode_without_tower": hashlib.sha256(kept.encode()).hexdigest(),
            "gcode": hashlib.sha256(data).hexdigest()}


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
        VECTORS.write_text(json.dumps(actual, indent=1) + "\n")
        for name, r in actual.items():
            print(name, r)
        return
    expected = json.loads(VECTORS.read_text())
    bad = []
    for name in jobs:
        a, e = actual[name], expected[name]
        differs = sorted(key for key in set(a) | set(e) if a.get(key) != e.get(key))
        open_keys = sorted(OPEN.get(name, []))
        gone = sorted(set(open_keys) - set(differs))
        if gone:
            print(f"note: {name} {gone} are equal now; take them out of OPEN")
        new = [k for k in differs if k not in open_keys]
        if not new:
            print(f"{name}: equal but OPEN {open_keys}: {e.get('lines')} lines, {e.get('tool_changes')} tool changes, "
                  f"{e.get('spiral_lifts')} spiral lifts")
        else:
            bad.append(f"{name}: {new} differ: " + ", ".join(f"{k} {a.get(k)} / {e.get(k)}" for k in new
                                                               if not str(k).startswith("gcode")))
    for line in bad:
        print("DIFFERS", line)
    raise SystemExit(1 if bad else 0)


if __name__ == "__main__":
    main()
