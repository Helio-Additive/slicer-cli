"""Record or check printing by object (several objects one after the other) against the pinned Bambu CLI.

Two or three copies of Cube_25.6.stl on calib_base's X1C settings with `print_sequence` "by object", sliced with
`--slice 1` (main.cpp: one PrintObject per file). With more than one object and no prime tower the export prints
every object through its own `process_layers`, in the model's object order (GCode.cpp 3366-3477,
sort_object_instances_by_model_order 2421-2450, Print.cpp 1011-1018), the layer count summed over the objects
(GCode.cpp 2503-2521). Between two objects it writes straight to the file: the pending end label, the remaining
objects, the power-loss recovery closed, the retraction with its wipe (no cooling marker), the move to
`m_max_layer_z + z_hop`, the travel to the next object's origin, the first layer's temperatures without waiting and
`printing_by_object_gcode`, and the cooling buffer starts again from there (GCodeEditor::reset); with
`skirt_per_object` each object without a brim prints its own skirt. R1041 BY_OBJECT_EXPORT; with several
filaments each object's own tool ordering, R1042 BY_OBJECT_SEVERAL_FILAMENTS. Compared per case: the exit status, the number of G-code lines, the header's layer count, every
`; layer num/total_layer_count` line, the objects' order, the part-fan lines, the text between the objects and
the whole file's SHA-256. Keys in OPEN are known to differ and are checked to keep differing, so a fix shows up.
Pass the CLI executable and --record to regenerate the vectors from the pinned Bambu CLI (the recorded file was
written by a build of it limited to one worker).
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[2]
VECTORS = Path(__file__).with_name("data") / "by_object_export.json"
BY_OBJECT = {"print_sequence": "by object"}
CASES = {
    "two-cubes": dict(BY_OBJECT),
    "three-cubes": dict(BY_OBJECT, objects=3),
    # No brim and two skirt loops: each object prints its own skirt (`skirt_per_object`, Print.cpp 3017-3058) on its
    # first layer before its `; OBJECT_ID` line, split where the move to it ended (GCode.cpp 5794-5821).
    "two-cubes-skirt-no-brim": dict(BY_OBJECT, brim_type="no_brim", skirt_loops="2"),
    # R1042 BY_OBJECT_SEVERAL_FILAMENTS: the sparse infill on filament 2 (two filaments, one extruder): every object
    # prints its layers in the tools of its own ToolOrdering (ByObjectPrintData.cpp 86-208, ToolOrdering.cpp 478-553),
    # the next object starting with the filament the previous one ended with, the tool changes GCode::set_extruder's;
    # with the prime tower enabled the same G-code, as Print::apply turns the tower off for a print by object of
    # several objects (PrintConfig.cpp 8813-8846 normalize_fdm_2).
    "two-cubes-sparse-2": dict(BY_OBJECT, sparse_infill_filament="2", filament_colour=["#00AE42", "#E28C00"],
                               filament_map=["1", "1"], brim_type="no_brim", skirt_loops="2", enable_prime_tower="0"),
    "two-cubes-sparse-2-tower": dict(BY_OBJECT, sparse_infill_filament="2", filament_colour=["#00AE42", "#E28C00"],
                                     filament_map=["1", "1"], brim_type="no_brim", skirt_loops="2",
                                     enable_prime_tower="1"),
    # No top shell and no skirt: the first object ends on filament 2 and the second starts on filament 1, so the tool
    # change comes before the move to the second object (GCode.cpp 3393-3406, `set_extruder(.., true)` with the first
    # layer's height, written straight to the file).
    "two-cubes-sparse-2-tool-change": dict(BY_OBJECT, sparse_infill_filament="2",
                                           filament_colour=["#00AE42", "#E28C00"], filament_map=["1", "1"],
                                           brim_type="no_brim", skirt_loops="0", top_shell_layers="0",
                                           enable_prime_tower="0"),
    # Flush into the objects' infill: a ToolOrdering of one object has no print config, so collect_extruders asks
    # `is_obj_overriddable_and_mark` (ToolOrdering.cpp 1002-1008, 2658-2667) and the sparse infill's filament is not
    # one of the layer's tools; process_layer prints it with the layer's last tool (R1043 BY_OBJECT_OBJ_OVERRIDABLE).
    "two-cubes-sparse-2-flush-into-infill": dict(BY_OBJECT, sparse_infill_filament="2",
                                                 filament_colour=["#00AE42", "#E28C00"], filament_map=["1", "1"],
                                                 brim_type="no_brim", skirt_loops="2", enable_prime_tower="0",
                                                 flush_into_infill="1"),
    # R1043 BY_OBJECT_EXTRUDER_GROUPS: the H2D (two extruders, one nozzle each) settings of single_diameter_map.py,
    # the sparse infill on filament 2: the filaments of both objects are grouped onto the extruders once
    # (ByObjectPrintData.cpp 113-145) and the maps go to the config (182-203); each object's layers are ordered with
    # that grouping. Traditional timelapse without the farthest point and without the z-direction wall smoothing.
    "h2d-two-cubes-sparse-2": dict(BY_OBJECT, base="single_diameter_map_settings.json", sparse_infill_filament="2",
                                   timelapse_type="0", farthest_point_timelapse="0",
                                   z_direction_outwall_speed_continuous="0"),
}
# None (R1042 CLI_ARRANGE_EXCLUDE_SCALED_TRUNC: the excluded region's corners scaled by truncation as main.cpp scales
# them, which placed the second cube one scaled unit off): every file is slicer_cli's but the H2D one's.
OPEN = {
    # The traditional timelapse of a printer of several extruders without a tower goes at the end of the layer
    # (GCode.cpp 5037-5040, 6373-6394); the port writes it at the layer change.
    "h2d-two-cubes-sparse-2": ["between", "gcode", "lines"],
}


def between_objects(lines):
    """The lines from the end label of every object but the last up to the next object's first layer change: from
    the last end label before each power-loss close (`M1003 S0`) that a layer change follows."""
    blocks = []
    for m, line in enumerate(lines):
        if line != "M1003 S0":
            continue
        k = m
        while k > 0 and not lines[k].startswith("; stop printing object"):
            k -= 1
        j = m
        while j < len(lines) and lines[j] != "; CHANGE_LAYER":
            j += 1
        if j < len(lines):
            blocks.append("\n".join(lines[k:j]))
    return blocks


def slice_job(binary, directory, changes):
    changes = dict(changes)
    base = changes.pop("base", None)
    if base:
        settings = json.loads((Path(__file__).with_name("data") / base).read_text())
    else:
        with ZipFile(ROOT / "tests/fixtures/calib_base.3mf") as project:
            settings = json.loads(project.read("Metadata/project_settings.config"))
    names = ["a.stl", "b.stl", "c.stl"][:changes.pop("objects", 2)]
    settings.update(changes)
    (directory / "settings.json").write_text(json.dumps(settings))
    for name in names:
        shutil.copyfile(ROOT / "tests/rust-engine/fixtures/Cube_25.6.stl", directory / name)
    run = subprocess.run([str(binary), "--config", "settings.json", "--slice", "1", "--outputdir", "out"] + names,
                         cwd=directory, capture_output=True, text=True)
    output = directory / "out" / "plate_1.gcode"
    if run.returncode or not output.exists():
        return {"status": run.returncode}
    data = output.read_bytes()
    lines = output.read_text().splitlines()
    order = []
    for line in lines:
        if line.startswith("; start printing object, unique label id:"):
            label = int(line.rsplit(":", 1)[1])
            if not order or order[-1] != label:
                order.append(label)
    layer_nums = "\n".join(line for line in lines if line.startswith("; layer num/total_layer_count"))
    return {"status": run.returncode, "lines": data.count(b"\n"),
            "layer_count": [line for line in lines if line.startswith("; total layer number")],
            "layer_nums": hashlib.sha256(layer_nums.encode()).hexdigest(),
            "object_order": order,
            "fans": hashlib.sha256("\n".join(line for line in lines if line.startswith("M106")).encode()).hexdigest(),
            "between": between_objects(lines),
            "gcode": hashlib.sha256(data).hexdigest()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    parser.add_argument("--jobs", help="comma-separated case names (default: all)")
    args = parser.parse_args()
    jobs = args.jobs.split(",") if args.jobs else list(CASES)
    with tempfile.TemporaryDirectory() as tmp:
        actual = {}
        for name in jobs:
            (Path(tmp) / name).mkdir()
            actual[name] = slice_job(args.binary.resolve(), Path(tmp) / name, CASES[name])
    if args.record:
        VECTORS.write_text(json.dumps(actual, indent=1) + "\n")
        for name, r in actual.items():
            print(name, {k: v for k, v in r.items() if k != "between"})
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
            print(f"{name}: equal but OPEN {open_keys}: {e.get('lines')} lines, objects {e.get('object_order')}")
        else:
            bad.append(f"{name}: {new} differ: " + ", ".join(f"{k} {a.get(k)} / {e.get(k)}" for k in new
                                                               if k in ("status", "lines", "layer_count", "object_order")))
    for line in bad:
        print("DIFFERS", line)
    raise SystemExit(1 if bad else 0)


if __name__ == "__main__":
    main()
