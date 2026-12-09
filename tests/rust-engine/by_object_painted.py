"""Check painted objects printed without a tower (R1047 BY_OBJECT_PAINTED, PAINTED_NO_TOWER_TOOL_CHANGES,
PAINTED_NO_TOWER_FLUSH_ORDER, SEAM_UNDEFINED_LAST_POS, PAINTED_SEVERAL_OBJECTS_TOOL_LOOP, TIMELAPSE_Z_RESTORE_IN_LABELS).

A sequential print (Print.hpp `is_sequential_print()`: by object and more than one object) gives every object its own
ToolOrdering (ByObjectPrintData::build, ByObjectPrintData.cpp 86-208; ToolOrdering(object, last_filament_id),
ToolOrdering.cpp 501-553), whose layers' tools come from the object's regions, the painted ones included
(ToolOrdering.cpp 939-1017). The export prints the objects one after the other (GCode.cpp 3366-3477), each layer one
extruder's pass after the other with the instance's labels around each pass (GCode.cpp 5698-6010), and the processor
counts every tool change for its `M73 E` countdown (GCodeProcessor.cpp 601, 1119). The port refused painted objects
there and printed them together, layer by layer (BY_OBJECT_PAINTED=0, PAINTED_NO_TOWER_TOOL_CHANGES=0).
Without a tower ToolOrdering still orders each layer's filaments for the minimum flush (ToolOrdering.cpp 478-497,
3510-3608); the port planned that order only with a tower, so every layer started again from the first region's
filament (PAINTED_NO_TOWER_FLUSH_ORDER=0). The first wall's seam is picked nearest `GCode::m_last_pos`, which before the
first move is the bed's (0, 0) seen from the object (GCode.cpp 6446-6456 moves it with every origin change); the port
took the object frame's (0, 0) and started at another corner (SEAM_UNDEFINED_LAST_POS=0). Several painted objects
printed layer by layer share one LayerTools per print_z (ToolOrdering.cpp 305-347, 557-603) and each layer is printed
one extruder's pass over every instance after the other (GCode.cpp 5698-6010); the port printed each object's layer on
its own with the first object's tool plan (PAINTED_SEVERAL_OBJECTS_TOOL_LOOP=0). With a prime tower the tool changes
flush into the sparse infill of every object of the layer (WipingExtrusions::mark_wiping_extrusions walks the print's
objects in id order, ToolOrdering.cpp 3906-4040; ensure_perimeters_infills_order 4053-4108) and the export prints each
extruder's flushed fills over every instance before `; PURGING FINISHED` (GCode.cpp 5822-5830); the port flushed into
one object only (PAINTED_SEVERAL_OBJECTS_WIPE_INTO_INFILL=0). With the time-lapse on, the `G1 Z`
that takes the head back after the time-lapse block is part of the block the layer's object labels wrap (GCode.cpp
4793-4802, 4834-4837); the port wrote it after the end label (TIMELAPSE_Z_RESTORE_IN_LABELS=0).

Projects (crates/libslic3r-rs/tests/data/threemf_build_items): two copies of the tagged painted cube (two filaments
painted of eight) at X 40 and 170, print by object, without and with enable_prime_tower (a sequential print has no
tower); they load as two objects with worker B's THREEMF_SEVERAL_PAINTED_OBJECTS (faithful since R1048). And
one painted cube at X 40 without a tower (by layer), and two at X 70 and 130 by layer without a tower, without and with
the time-lapse (timelapse_type 1), and the same two with a prime tower (also loaded as two objects). The whole G-code's SHA-256 and line count are those of a slicer_cli
build limited to one worker (run twice with the same bytes).

Usage: python3 by_object_painted.py <slicer_cli-rust>
"""
import hashlib
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DATA = os.path.join(ROOT, "crates/libslic3r-rs/tests/data/threemf_build_items")
CASES = {
    "two_painted_cubes_by_object.3mf": ("d0d19666c191e332a1e7cf25174d70a9be7c6465349525a4f97b60dcbfda2157", 44420),
    "two_painted_cubes_by_object_tower.3mf": ("9277317b9bdb4f3a381da520f7dc79ec67148848ad13e18b26d8d8f3aa3da4ce", 44420),
    "one_painted_cube_no_tower.3mf": ("b3ebd154b9b955459e022e84b719275b3b79e2636f53103024c9460dca8ed9b1", 22123),
    "two_painted_cubes_no_tower.3mf": ("f293fdd87432b25f18419e13f991d046114fb30a5655cbd9cb8ebfb2c42875f3", 32946),
    "two_painted_cubes_no_tower_timelapse.3mf": ("513077d5eac82bf1a76d9430ea9622e653f7301efa48c3056b91e1ba9e6f56f4", 33686),
    "two_painted_cubes_tower.3mf": ("1aecc8a4b68091ab46ab4cd4fdb285b5a96775fcee7dd93e7a93fb030bcc3d36", 41211),
}


def main():
    binary = os.path.abspath(sys.argv[1])
    env = dict(os.environ)
    failures = 0
    for name, want in CASES.items():
        with tempfile.TemporaryDirectory() as tmp:
            shutil.copyfile(os.path.join(DATA, name), os.path.join(tmp, name))
            run = subprocess.run([binary, "-o", "out.gcode", name], cwd=tmp, capture_output=True, text=True, env=env)
            out = os.path.join(tmp, "out.gcode")
            if run.returncode != 0 or not os.path.exists(out):
                print(f"FAIL {name}: exit {run.returncode}: {(run.stdout + run.stderr)[-300:]}")
                failures += 1
                continue
            data = open(out, "rb").read()
            got = (hashlib.sha256(data).hexdigest(), data.count(b"\n"))
            if got != want:
                print(f"FAIL {name}: sha256 / lines {got}, want {want}")
                failures += 1
            else:
                print(f"ok {name}: slicer_cli's G-code byte for byte")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
