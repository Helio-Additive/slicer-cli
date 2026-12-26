"""Record or check supports printed with two filaments against the pinned Bambu CLI.

The job is tree_support_paths.py's 6 mm pillar under a 20 x 20 x 2 mm slab, sliced with calib_base's X1C
settings, two filaments, the prime tower on, the support base on filament 1 (`support_filament` 1) and the
support interface on filament 2 (`support_interface_filament` 2), once with normal(auto) and once with tree(auto)
supports. ToolOrdering::collect_extruders gives each support layer's base and interface filament to the layer's
tools (ToolOrdering.cpp 1112-1194), so the interface layers change to filament 2 and back, and
GCode::process_layer prints the base in filament 1's pass and the interface in filament 2's, each after its tool
change and the pass's `; OBJECT_ID` line (GCode.cpp 5262-5422, 5895-5912; R1035 SUPPORT_FILAMENT_PASSES, with
TOWER_ROLE_SINGLE_TOOL_LAYER for the layer above the last tool change, GCode.cpp 5755-5757). Compared per case:
the exit status, the number of G-code lines, the tool changes with the Z of their layer, the support interface
moves (each coordinate to 0.01 mm) and the whole file's SHA-256. Keys in OPEN are known to differ and are checked
to keep differing, so a fix shows up. Pass the CLI executable and --record to regenerate the vectors from the
pinned Bambu CLI (the recorded file was written by a build of it limited to one worker); --jobs limits the check
to some cases.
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

# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, support_filament_passes_pin_56a57d0.json from 56a57d0.
VECTORS = pin_vectors(Path(__file__).with_name("data") / "support_filament_passes.json")
TWO = {"enable_prime_tower": "1", "filament_colour": ["#00AE42", "#E28C00"], "filament_map": ["1", "1"],
       "support_filament": "1", "support_interface_filament": "2"}
# The supports on "don't care" filaments (both 0), the sparse infill on filament 2 and two skirt loops: a tool change
# flushes into the supports (WipingExtrusions::mark_wiping_extrusions with flush_into_support, ToolOrdering.cpp
# 4045-4090), which the new filament prints in its wipe pass (GCode.cpp 5292-5306, 5893-5904); otherwise the layer's
# first filament prints them (5366-5401). R1035 SUPPORT_DONTCARE_PASSES; with a 3 mm outer brim the skirt and the
# brim follow the first tool change too (SKIRT_AFTER_FIRST_TOOL_CHANGE_SUPPORT_BRIM, GCode.cpp 5876-5937).
DONTCARE = {"enable_prime_tower": "1", "filament_colour": ["#00AE42", "#E28C00"], "filament_map": ["1", "1"],
            "sparse_infill_filament": "2", "skirt_loops": "2"}
CASES = {
    "normal-auto": dict(TWO, support_type="normal(auto)"),
    "tree-auto": dict(TWO),
    "dontcare-skirt": dict(DONTCARE),
    "dontcare-skirt-brim": dict(DONTCARE, brim_type="outer_only", brim_width="3"),
    # R1036 SUPPORT_SOLUBLE_ARMS: filament 2 a support filament, or soluble: on a layer that starts with it the
    # "don't care" supports go to the layer's first filament that is not (GCode.cpp 5367-5375).
    "dontcare-support-filament": dict(DONTCARE, filament_is_support=["0", "1"]),
    "dontcare-soluble": dict(DONTCARE, filament_soluble=["0", "1"]),
    # R1037 SET_INITIAL_EXTRUDER_PIN: filament 1 (the support base's) a support filament: the start G-code loads the
    # first filament that is not one (filament 2, GCode.cpp 2840-2863, 3216), and GCode::set_extruder changes to the
    # first layer's filament 1 right after the preamble (GCode.cpp 3276-3282, 8617-8988).
    "set-first-filament-support": dict(TWO, support_type="normal(auto)", filament_is_support=["1", "0"]),
    # R1037 SET_EXTRUDER_MULTI_PIN: the "don't care" job without the prime tower: every tool change is
    # GCode::set_extruder (GCode.cpp 8617-8988: change_filament_gcode with the flush in place, the M104 of a shared
    # extruder without a tower, 8928-8933) and the processor's M73 E countdown (GCodeProcessor.cpp 601, 1119).
    "no-tower-dontcare": dict(DONTCARE, enable_prime_tower="0"),
    # R1038 SUPPORT_OWN_LAYERS_PASSES: the normal(auto) job with both support filaments set, without the prime
    # tower: the support layers keep their own heights, each one off the object's print_z gets layer tools of its
    # own (ToolOrdering.cpp 305-347, 1112-1194), and an object layer after it changes back (GCode.cpp 5713-5719).
    "no-tower-normal-auto": dict(TWO, support_type="normal(auto)", enable_prime_tower="0"),
    # R1042 DONTCARE_OWN_LAYERS_PASSES: "don't care" normal(auto) supports without the tower keep their own heights;
    # a support layer between two object layers gets layer tools of its own (ToolOrdering.cpp 305-347, 1112-1194),
    # its "don't care" tool the layer's last filament (383-445).
    "no-tower-dontcare-normal-auto": dict(DONTCARE, support_type="normal(auto)", enable_prime_tower="0"),
    # R1039 FILAMENT_OWN_RETRACTION: the "don't care" job without the tower and without
    # single_extruder_multi_material: each filament's Extruder keeps its own retraction (GCodeWriter.cpp 78,
    # Extruder.cpp 100-148), so after GCode::set_extruder the new filament retracts for its first travel.
    "no-tower-dontcare-semm-off": dict(DONTCARE, enable_prime_tower="0", single_extruder_multi_material="0"),
    # R1040 OOZE_PREVENTION_STANDBY and SKIRT_OTHER_LAYERS: the same with ooze prevention: with two filaments the
    # skirt is infinite (Print::has_infinite_skirt, Print.cpp 742-745) and printed on every object layer by the
    # layer's first extruder after its tool change (GCode.cpp 4530-4566, 5760-5786), and each tool change moves to the
    # nearest standby point around the skirt and sets the standby temperature first, the new filament's temperature
    # after (init_ooze_prevention, OozePrevention::pre_toolchange / post_toolchange, GCode.cpp 2266-2298, 332-376,
    # 8710-8713, 8983-8985).
    "no-tower-dontcare-ooze-skirt": dict(DONTCARE, enable_prime_tower="0", single_extruder_multi_material="0",
                                         ooze_prevention="1"),
    # R1040 SKIRT_OTHER_LAYERS without ooze prevention: a skirt three layers high (`skirt_height` 3, GCode.cpp
    # 4546-4547), and an infinite one from the draft shield (Print.cpp 744 `draft_shield == dsEnabled`).
    "no-tower-dontcare-skirt-height-3": dict(DONTCARE, enable_prime_tower="0", single_extruder_multi_material="0",
                                             skirt_height="3"),
    "no-tower-dontcare-draft-shield": dict(DONTCARE, enable_prime_tower="0", single_extruder_multi_material="0",
                                           draft_shield="enabled"),
}
# None (R1035): every file is slicer_cli's.
OPEN = {}
EXTRUDE = re.compile(r"G[123] .*E\.?\d")
NUMBER = re.compile(r"([XY])(-?[\d.]+)")


def slice_job(binary, directory, changes):
    directory.mkdir()
    with ZipFile(PROJECT) as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    settings.update(CHANGES)
    settings.update(changes)
    (directory / "settings.json").write_text(json.dumps(settings))
    boxes_stl(directory / "tee.stl", TEE)
    run = subprocess.run([str(binary), "--config", "settings.json", "-o", "out.gcode", "tee.stl"], cwd=directory,
                         capture_output=True, text=True)
    output = directory / "out.gcode"
    if run.returncode or not output.exists():
        return {"status": run.returncode}
    data = output.read_bytes()
    z, feature, tool_changes, interface = None, None, [], []
    for line in output.read_text().splitlines():
        if line.startswith("; Z_HEIGHT:"):
            z = line.split(":", 1)[1].strip()
        elif line.startswith("; FEATURE:"):
            feature = line.split(":", 1)[1].strip()
        elif re.fullmatch(r"T\d+", line.strip()) and z is not None:
            tool_changes.append(f"{z} {line.strip()}")
        elif feature == "Support interface" and EXTRUDE.match(line):
            interface.append(f"{z} " + " ".join(f"{a}{float(v):.2f}" for a, v in NUMBER.findall(line)))
    return {"status": run.returncode, "lines": data.count(b"\n"), "tool_changes": tool_changes,
            "interface_moves": interface, "gcode": hashlib.sha256(data).hexdigest()}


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
            print(name, {k: (len(v) if isinstance(v, list) else v) for k, v in r.items()})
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
        if differs == open_keys:
            print(f"{name}: equal: {e.get('lines')} lines, {len(e.get('tool_changes', []))} tool changes, "
                  f"{len(e.get('interface_moves', []))} interface moves")
        else:
            bad.append(f"{name}: {[k for k in differs if k not in open_keys]} differ; tool changes "
                       f"{a.get('tool_changes', [])[:4]} / {e.get('tool_changes', [])[:4]}")
    for line in bad:
        print("DIFFERS", line)
    raise SystemExit(1 if bad else 0)


if __name__ == "__main__":
    main()
