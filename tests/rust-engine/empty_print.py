"""Check that a Print without objects gets no brim and no skirt (R1047 EMPTY_PRINT_PIN).

The pin's Print holds a PrintObject only for a ModelObject with a printable instance (PrintApply.cpp 147-148,
`print_objects_from_model_object`). On a Print without objects `has_brim()` is false (Print.cpp 752-755, an `any_of`
over no objects), so make_brim is not called (Print.cpp 2753), and `_make_skirt` collects fewer than three points and
returns (Print.cpp 2881-2930). The port reaches such a Print when THREEMF_UNPRINTABLE_ITEMS=0 keeps the live object of a
build whose only item is unprintable (one_object_unprintable.3mf in crates/libslic3r/tests/data/threemf_build_items,
brim_width 3 and skirt_loops 2): the brim's and the skirt's faithful Print has no objects. With EMPTY_PRINT_PIN=0 the
brim indexes the empty region list (`brim_flow`, `m_print_regions.front()`) and the program panics (exit 101).

The default arm (THREEMF_UNPRINTABLE_ITEMS on) refuses the file as slicer_cli does; threemf_several_objects.py checks
that.

Usage: python3 empty_print.py <slicer_cli-rust>
"""
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DATA = os.path.join(ROOT, "crates/libslic3r/tests/data/threemf_build_items")
NAME = "one_object_unprintable.3mf"


def main():
    binary = os.path.abspath(sys.argv[1])
    env = dict(os.environ)
    env["THREEMF_UNPRINTABLE_ITEMS"] = "0"
    # The arm exists on the path a project took before it was loaded as a Model: PROJECT_MODEL_PATH=0.
    env["PROJECT_MODEL_PATH"] = "0"
    failures = 0
    with tempfile.TemporaryDirectory() as tmp:
        shutil.copyfile(os.path.join(DATA, NAME), os.path.join(tmp, NAME))
        # --project-settings-as-saved: the project's own settings are what this test is about; the plain call loads a
        # project over the presets the program ships and keeps only what the maker changed (docs/cli-reference.md).
        run = subprocess.run([binary, "--project-settings-as-saved", "-o", "out.gcode", NAME], cwd=tmp, capture_output=True, text=True,
                             env=env)
        out = os.path.join(tmp, "out.gcode")
        if run.returncode != 0 or not os.path.exists(out):
            print(f"FAIL {NAME}: exit {run.returncode}: {(run.stdout + run.stderr)[-300:]}")
            return 1
        text = open(out, encoding="utf-8", errors="replace").read()
        for feature in ("; FEATURE: Brim", "; FEATURE: Skirt"):
            if feature in text:
                print(f"FAIL {NAME}: '{feature}' printed on a Print without objects")
                failures += 1
        if "; FEATURE: Outer wall" not in text:
            print(f"FAIL {NAME}: the live object was not printed")
            failures += 1
    if not failures:
        print(f"ok {NAME} (THREEMF_UNPRINTABLE_ITEMS=0): no brim and no skirt on a Print without objects")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
