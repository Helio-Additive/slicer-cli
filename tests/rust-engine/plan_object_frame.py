"""Check objects with a modifier part sliced in the object's own frame (R1046 PLAN_OBJECT_FRAME).

The pin slices every volume of an object through `trafo_centered()`: the instance matrix with its XY translation
dropped (PrintApply.cpp 151-152) and `- unscale(m_center_offset)` pretranslated (Print.hpp `trafo_centered`,
PrintObject.cpp 88), so a modifier part splits the regions in the frame the object's own part is sliced in. The port
sliced a ModelGeometryRegions plan's volumes in the world frame less the slice centre, which differs by a scaled unit
at an instance offset like 28.99999. Projects: slicer_cli's `--export-3mf` of Cube_25.6 with a modifier part moved to
Y 28.99999 (cube_modifier_y29.3mf) and of that cube beside a plain cube (two_objects_one_with_modifier.3mf), in
crates/libslic3r/tests/data/threemf_build_items. The whole G-code's SHA-256 and line count are those of a
slicer_cli build limited to one worker (run twice with the same bytes). With PLAN_OBJECT_FRAME=0 both differ.

Usage: python3 plan_object_frame.py <slicer_cli-rust>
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
    "cube_modifier_y29.3mf": pin_value(("636979fa6b31ecb1021ceddbb86cc8960ad09c76e29fc415b660aa3bafd4f5b2", 23109),
                                       ("c81424a6dbdcea8fef273ae215b50e691f68c8932841d074c06194d3f403b9b1", 23101)),
    "two_objects_one_with_modifier.3mf": pin_value(("31a2e7329a653bb61861da1cd69947a3831056819d63703a93e8b1c94d50a84a", 34862),
                                                   ("7610276aba1c8a2bc9485af0fcd3c79311ca9fb8663a4c0014d7aa581cab13a5", 34855)),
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
