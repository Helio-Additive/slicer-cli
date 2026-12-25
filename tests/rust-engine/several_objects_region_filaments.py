"""Check two objects whose regions print on other filaments (R1045 SEVERAL_OBJECTS_REGION_FILAMENTS).

ToolOrdering::collect_extruders asks each object's regions for their own filaments (ToolOrdering.cpp 939-1017,
557-603) and GCode::process_layer prints each extruder's pass over the instances that have extrusions of it
(GCode.cpp 5479-5537), with the prime tower between the passes. The project is slicer_cli's own two-filament
`--export-3mf` of two Cube_25.6 with the second object on filament 2
(crates/libslic3r/tests/data/threemf_build_items/two_objects_two_filaments.3mf). The port takes such a project with
THREEMF_OBJECT_FILAMENT (faithful since R1045; =0 refuses it); the whole G-code's SHA-256 and line count are those of a
slicer_cli build limited to one worker. With SEVERAL_OBJECTS_REGION_FILAMENTS=0 every object
prints with one region configuration's filament and the check fails.

Usage: python3 several_objects_region_filaments.py <slicer_cli-rust>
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
    "two_objects_two_filaments.3mf": pin_value(("6ebeaf05ad65ca06593b13b863a0858509fd25cb9ce8dccec82a62e0b01d2b7d", 61172),
                                               ("6477752b5681326e51beddefc1f1ac0c6551ec2ca600bddb83e83401556e89f1", 61164)),
}


def main():
    binary = os.path.abspath(sys.argv[1])
    env = dict(os.environ)
    failures = 0
    for name, (sha, lines) in CASES.items():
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
            if got != (sha, lines):
                print(f"FAIL {name}: sha256 / lines {got}, want {(sha, lines)}")
                failures += 1
            else:
                print(f"ok {name}: slicer_cli's G-code byte for byte")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
