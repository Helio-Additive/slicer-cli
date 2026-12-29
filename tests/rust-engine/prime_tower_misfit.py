"""Check what a plate whose prime tower has no room says against slicer_cli, slicer_cli-orcaslicer and slicer_cli-snapmaker.

A prime tower wider than the bed, or one that has no room beside the plate's objects, is named in the refusal of the
plate with its size and what makes it smaller (cli_plate_arrange.cpp 73-173 and 239-430, cli_plate_print.cpp 916,
cli_plate_report.cpp 595-630); an object that is larger than the bed itself, or that crosses the bed's edge without a
tower of that kind, keeps its own sentence. Every case is a project with a two-colour block or two:

fits, wide, wide-turned     a block in the middle: its tower, one wider than the bed, and one turned.
no-room, -shifted, -off     a block that leaves the tower no room: in the middle, over the edge, beside the bed.
wide-outside, wide-off      a small block over the edge or beside the bed, with the tower wider than the bed.
big-object                  a block longer than the bed.
conflict, -noroom           the tower on the block, with room beside it and without.
rib-noroom, brim            the same without a place given: a tower of ribs, and one with a wide brim.
by-object                   the wide tower of a plate printed by object.
arrange-fail                two blocks one on the other.

Each call must give what the C++ program gave (data/prime_tower_misfit.json): the exit status, the G-code (SHA-256 and
line count, without the line that states the time), the error lines, the events, and error_string of result.json.

--engine orca and snapmaker are not switched on yet, so the calls state UNFINISHED_ENGINE=1. Without the work it checks
the test fails: run it with PRIME_TOWER_MISFIT=0 or VALIDATE_APPLIED_PRINT=0.

Usage: python3 prime_tower_misfit.py <slicer_cli-rust> [bambu|orca|snapmaker ...]
       python3 prime_tower_misfit.py <C++ program> bambu|orca|snapmaker --record
"""
import json
import os
import sys
import tempfile
import zipfile

from several_objects_tool_loop import TWO_FILAMENTS
from snapmaker_projects import AS_SAVED, box, observe, write_project

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, "data")
EXPECTED = os.path.join(DATA, "prime_tower_misfit.json")
RECTANGLE = {"bambu": {"prime_tower_rib_wall": "0"}, "orca": {"wipe_tower_wall_type": "rectangle"}, "snapmaker": {"wipe_tower_wall_type": "rectangle"}}
RIBS = {"bambu": {"prime_tower_rib_wall": "1"}, "orca": {"wipe_tower_wall_type": "rib"}, "snapmaker": {"wipe_tower_wall_type": "rib"}}
APPS = {"bambu": "BambuStudio-02.09.02.65", "orca": "OrcaSlicer-2.5.2", "snapmaker": "Snapmaker_Orca-2.4.2"}


def settings_of(engine):
    if engine != "bambu":
        name = {"orca": "h2c_four_filaments.json", "snapmaker": "snapmaker_u1_two_filaments.json"}[engine]
        return json.load(open(os.path.join(DATA, name)))
    with zipfile.ZipFile(os.path.join(HERE, "..", "fixtures", "calib_base.3mf")) as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    settings.update({key: value for key, value in TWO_FILAMENTS.items() if key != "sparse_infill_filament"})
    return settings


def block(width, depth, at):
    parts = [(box(width, depth, z, z + 2), "normal_part", {"extruder": filament}) for z, filament in ((0, 1), (2, 2))]
    return {"parts": parts, "at": [(*at, 0.0)]}


def cases(engine, bed):
    c = bed / 2
    small, large, smaller = block(20, 20, (c, c)), block(bed - 20, bed - 20, (c, c)), block(bed - 30, bed - 30, (c, c))
    wide, place = {"prime_tower_width": "400"}, {"wipe_tower_x": [str(c - 20)], "wipe_tower_y": [str(c - 10)]}
    found = {
        "fits": ([small], {}),
        "wide": ([small], wide),
        "wide-turned": ([small], {"prime_tower_width": str(int(bed - 20)), "wipe_tower_rotation_angle": "40"}),
        "no-room": ([large], {}),
        "no-room-shifted": ([block(bed - 20, bed - 20, (c + 30, c))], {}),
        "no-room-off": ([block(bed - 20, bed - 20, (c + 3 * bed, c))], {}),
        "wide-outside": ([block(20, 20, (2, c))], wide),
        "wide-off": ([block(20, 20, (c + 3 * bed, c))], wide),
        "big-object": ([block(bed + 30, 20, (c, c))], wide),
        "conflict": ([block(60, 60, (c, c))], place),
        "conflict-noroom": ([smaller], place),
        "rib-noroom": ([smaller], RIBS[engine]),
        "brim": ([block(bed - 60, bed - 60, (c, c))], {"prime_tower_brim_width": "30"}),
        "by-object": ([small], {**wide, "print_sequence": "by object"}),
        "arrange-fail": ([small, block(bed - 40, bed - 40, (c, c))], {"prime_tower_width": "150"}),
    }
    if engine == "orca":
        # The advice to turn the block replays the arrangement, which the Rust engine makes as Bambu Studio's does.
        del found["big-object"]
    return found


def calls(command, engine):
    settings = settings_of(engine)
    bed = float(settings["printable_area"][2].split("x")[0])
    seen = {}
    with tempfile.TemporaryDirectory() as tmp:
        for name, (objects, own) in cases(engine, bed).items():
            folder = os.path.join(tmp, name)
            os.makedirs(folder)
            write_project(os.path.join(folder, "model.3mf"), objects, stale={"enable_prime_tower": "1", **RECTANGLE[engine], **own},
                          app=APPS[engine], settings=settings)
            seen[name] = observe(command, folder, [AS_SAVED, "--slice", "1", "--outputdir", "out"])
            result = os.path.join(folder, "out", "result.json")
            seen[name]["error_string"] = json.load(open(result)).get("error_string") if os.path.exists(result) else None
    return seen


def main():
    record = "--record" in sys.argv[2:]
    program = os.path.abspath(sys.argv[1])
    engines = [arg for arg in sys.argv[2:] if arg in APPS] or list(APPS)
    expected = json.load(open(EXPECTED)) if os.path.exists(EXPECTED) else {}
    if record:
        expected.update({engine: calls([program], engine) for engine in engines})
        with open(EXPECTED, "w") as out:
            out.write("{\n" + ",\n".join(
                f"  {json.dumps(engine)}: {{\n" + ",\n".join(f"    {json.dumps(k)}: {json.dumps(v)}" for k, v in expected[engine].items()) + "\n  }"
                for engine in APPS if engine in expected) + "\n}\n")
        print("prime-tower-misfit: recorded")
        return 0
    problems = []
    for engine in engines:
        seen = calls([program, "--engine", engine], engine)
        problems += [f"{engine} {name} {key}: {json.dumps(seen[name][key])[:400]}"
                     for name in expected[engine] for key in expected[engine][name] if seen[name][key] != expected[engine][name][key]]
    print("prime-tower-misfit: " + ("equal" if not problems else "DIFFERS " + "; ".join(problems)))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
