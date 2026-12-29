"""Check the refusal of an arrangement that does not fit the bed (R1054 CLI_ARRANGE_FAILED_REFUSAL).

Several model files given with `--slice 1` are arranged on the plate (main.cpp 11339-11343 `arrange_on_bed`). When
a selected item does not land on the bed the command line refuses the plate (main.cpp 4731-4759): the outcome's
code CLI_OBJECT_ARRANGE_FAILED (-21, exit status 235) with the sentence that names the objects, the `plate_error`
event `ArrangeFailed`, "Error: " and the outcome's string on stderr at 11342 and again at 13410, and result.json
with that string and code. The port reported `Arranging failed: not all objects fit on the plate` with exit status
156 and no event. Twelve copies of Cube_25.6.stl on calib_base's settings with `print_sequence` "by object": the
event, the stderr lines, result.json's two values and the exit status must be the ones recorded from a slicer_cli
build limited to one worker (data/arrange_does_not_fit.json). With CLI_ARRANGE_FAILED_REFUSAL=0 the port exits 156.

R1055 CLI_OBJECT_LARGER_THAN_BED_REFUSAL and CLI_BED_FIT_ADVICE: before it arranges, the command line refuses an
instance taller than the printable height (src/cli_plate_arrange.cpp:846-862) with CLI_NO_SUITABLE_OBJECTS (-50, exit
status 206) and the `plate_error` event `ObjectLargerThanBed`. One wider than the bed goes through the arrangement; when
that fails, the refusal names the turn about Z that fits it at full size and the flags that turn it (523-583,
src/cli_bed_fit.cpp), or is that of the object larger than the bed when no turn does. Cube_25.6.stl with a box 300 mm
wide (exit status 235, turned 36 degrees), 300 mm tall and 400 mm wide, the same settings: the values recorded from the
one-worker slicer_cli (the key `larger_than_bed` of the data file). With CLI_BED_FIT_ADVICE=0 the first is refused with
exit status 206 and no refusal says what to do.

Usage: python3 arrange_does_not_fit.py <slicer_cli-rust>
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile
import zipfile

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def write_box(path, sx, sy, sz):
    """An ASCII STL of a box with one corner at the origin."""
    v = [(0, 0, 0), (sx, 0, 0), (sx, sy, 0), (0, sy, 0), (0, 0, sz), (sx, 0, sz), (sx, sy, sz), (0, sy, sz)]
    faces = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5), (2, 3, 7),
             (2, 7, 6), (3, 0, 4), (3, 4, 7)]
    with open(path, "w") as out:
        out.write("solid box\n")
        for face in faces:
            out.write(" facet normal 0 0 0\n  outer loop\n")
            for i in face:
                out.write("   vertex %g %g %g\n" % v[i])
            out.write("  endloop\n endfacet\n")
        out.write("endsolid box\n")


def check(binary, settings, data, label, boxes):
    """Run the files of `data` with --slice 1 and compare what the callers read; returns the problems."""
    cube = os.path.join(ROOT, "tests/rust-engine/fixtures/Cube_25.6.stl")
    with tempfile.TemporaryDirectory() as tmp:
        with open(os.path.join(tmp, "settings.json"), "w") as out:
            json.dump(settings, out)
        for name in data["files"]:
            if name in boxes:
                write_box(os.path.join(tmp, name), *boxes[name])
            else:
                shutil.copyfile(cube, os.path.join(tmp, name))
        run = subprocess.run([binary, "--config", "settings.json", "--slice", "1"] + data["files"], cwd=tmp,
                             capture_output=True, text=True)
        events = [json.loads(line.split("[[SLICER_EVENT]] ", 1)[1]) for line in run.stdout.splitlines()
                  if "[[SLICER_EVENT]] " in line]
        events = [e for e in events if e.get("event") == "plate_error"]
        errors = [line for line in run.stderr.splitlines() if line.startswith("Error: ")]
        problems = []
        if run.returncode != data["exit"]:
            problems.append(f"exit {run.returncode}, want {data['exit']}")
        if os.path.exists(os.path.join(tmp, "plate_1.gcode")):
            problems.append("G-code written")
        if events != data["events"]:
            problems.append(f"events {[str(e)[:200] for e in events]}")
        if errors != data["stderr_errors"]:
            problems.append(f"stderr {[e[:200] for e in errors]}")
        try:
            result = json.load(open(os.path.join(tmp, "result.json")))
        except OSError:
            result = {}
        for key in ("error_string", "return_code"):
            if result.get(key) != data[key]:
                problems.append(f"result.json {key} {str(result.get(key))[:200]}")
    if problems:
        print(f"FAIL {label}: " + "; ".join(problems))
    return problems


def main():
    binary = os.path.abspath(sys.argv[1])
    data = json.load(open(os.path.join(ROOT, "tests/rust-engine/data/arrange_does_not_fit.json")))
    with zipfile.ZipFile(os.path.join(ROOT, "tests/fixtures/calib_base.3mf")) as archive:
        settings = json.loads(archive.read("Metadata/project_settings.config"))
    settings["print_sequence"] = "by object"
    failed = 0
    if check(binary, settings, data, "twelve cubes by object with --slice 1", {}):
        failed += 1
    for case in data["larger_than_bed"]:
        size = " x ".join(str(v) for v in case["box_size_mm"])
        if check(binary, settings, case, f"a cube and a box of {size} mm with --slice 1",
                 {case["box"]: case["box_size_mm"]}):
            failed += 1
    if failed:
        return 1
    print("ok twelve cubes by object with --slice 1: refused as slicer_cli refuses them (plate_error ArrangeFailed, "
          "exit 235); a cube with a box larger than the bed: refused as slicer_cli refuses it, with the turn that fits it "
          "or the reason none does")
    return 0


if __name__ == "__main__":
    sys.exit(main())
