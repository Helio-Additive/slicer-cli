"""Check the order of an island's walls and infill when an object has several regions (R1045 ISLAND_WALLS_BEFORE_INFILL).

GCode::process_layer prints an island with `extrude_perimeters(print, by_region_specific)`, the walls of every region,
and then `extrude_infill(print, by_region_specific, false)`, the infill of every region (GCode.cpp 5973-6000,
6959-7008). The project is slicer_cli's own `--export-3mf` of a Cube_25.6 with a modifier part (wall_loops 4, 60 %
sparse infill; crates/libslic3r-rs/tests/data/threemf_build_items/cube_modifier.3mf); the sequence of `; CHANGE_LAYER`
and `; FEATURE:` lines must be that of a slicer_cli build limited to one worker (tests/rust-engine/data/
island_walls_before_infill.json). With ISLAND_WALLS_BEFORE_INFILL=0 the port prints walls and infill region by region
and the check fails.

Usage: python3 island_walls_before_infill.py <slicer_cli-rust>
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DATA = os.path.join(ROOT, "crates/libslic3r-rs/tests/data/threemf_build_items")
WANT = os.path.join(ROOT, "tests/rust-engine/data/island_walls_before_infill.json")


def sequence(path):
    out = []
    with open(path) as f:
        for line in f:
            if line.startswith("; FEATURE:") or line.startswith("; CHANGE_LAYER"):
                line = line.strip()
                if out and out[-1][0] == line:
                    out[-1][1] += 1
                else:
                    out.append([line, 1])
    return out


def main():
    binary = os.path.abspath(sys.argv[1])
    want = json.load(open(WANT))["sequence"]
    with tempfile.TemporaryDirectory() as tmp:
        shutil.copyfile(os.path.join(DATA, "cube_modifier.3mf"), os.path.join(tmp, "cube_modifier.3mf"))
        run = subprocess.run([binary, "-o", "out.gcode", "cube_modifier.3mf"], cwd=tmp, capture_output=True, text=True)
        out = os.path.join(tmp, "out.gcode")
        if run.returncode != 0 or not os.path.exists(out):
            print(f"FAIL cube_modifier.3mf: exit {run.returncode}: {(run.stdout + run.stderr)[-300:]}")
            return 1
        got = sequence(out)
    if got != want:
        for i, (g, w) in enumerate(zip(got, want)):
            if g != w:
                print(f"FAIL cube_modifier.3mf: feature run {i}: {g}, want {w}")
                break
        else:
            print(f"FAIL cube_modifier.3mf: {len(got)} feature runs, want {len(want)}")
        return 1
    print(f"ok cube_modifier.3mf: {len(got)} feature runs as slicer_cli prints them")
    return 0


if __name__ == "__main__":
    sys.exit(main())
