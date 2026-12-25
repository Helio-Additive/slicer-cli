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

Projects (crates/libslic3r/tests/data/threemf_build_items): two copies of the tagged painted cube (two filaments
painted of eight) at X 40 and 170, print by object, without and with enable_prime_tower (a sequential print has no
tower); they load as two objects with THREEMF_SEVERAL_PAINTED_OBJECTS (faithful since R1048). And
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

from pin_vectors import pin_value

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DATA = os.path.join(ROOT, "crates/libslic3r/tests/data/threemf_build_items")
CASES = {
    "two_painted_cubes_by_object.3mf": pin_value(("a42b4b350a9375f4cd8a68f36328a0c840d4c3623e9d23b628d52d85ed41a24f", 44296),
                                                 ("262c15896639f2a9e4f6068cc5874ecf96c4668baa3ce3723ee9bd80c994bcb2", 44420)),
    "two_painted_cubes_by_object_tower.3mf": pin_value(("25f537725cf6d7ccf1bf8dd46dbe331b90996fd9e959d47a6a8242e77499efb6", 44296),
                                                       ("6c87de14fc3a054ee6a0248abc36c14f4511f0e29a707b19a3cbb8b5ddefe2ca", 44420)),
    "one_painted_cube_no_tower.3mf": pin_value(("a23beef45fd40aae4f3d97c16e459dfd7516631b973ea1147ad0f2e4faf8c8de", 22063),
                                               ("7e20fda8036be5d1eec026acce9c4a2ddcf16c688e84ec83e1e39087b3610a7b", 22123)),
    "two_painted_cubes_no_tower.3mf": pin_value(("5c565c6c2880ee47c702450f168c4766327a67d3e783181056c2f4e79068e766", 32886),
                                                ("7f321e942a7db7c01742eb5e3e956debb88ee5997ff1a254ec12e4648c77cafd", 32946)),
    "two_painted_cubes_no_tower_timelapse.3mf": pin_value(("9de198f99927411dcbe4b495bf342f510e06d210c24a3f607f13d06483c205cb", 33626),
                                                          ("92f2f64c3decfeb07894de99ed35d8bc8c26447c4235d9a2250d93558afbce78", 33686)),
    "two_painted_cubes_tower.3mf": pin_value(("5b826efe1cfdb57e5736bed5feedb3808785ffa69a27fc5498fabec6ad5b1ee4", 41150),
                                             ("784ba841f0e25814ca42f2bb74f7bd4ceb838809641b8ea109fecf441ebdd910", 41211)),
}


def main():
    binary = os.path.abspath(sys.argv[1])
    env = dict(os.environ)
    failures = 0
    for name, want in CASES.items():
        with tempfile.TemporaryDirectory() as tmp:
            shutil.copyfile(os.path.join(DATA, name), os.path.join(tmp, name))
            # --project-settings-as-saved: the project's own settings are what this test is about; the plain call loads a
            # project over the presets the program ships and keeps only what the maker changed (docs/cli-reference.md).
            run = subprocess.run([binary, "--project-settings-as-saved", "-o", "out.gcode", name], cwd=tmp, capture_output=True,
                                 text=True, env=env)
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
