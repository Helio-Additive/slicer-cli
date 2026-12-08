"""Check a 3MF project of several objects against the pinned Bambu CLI (#55 step 2).

bbs_3mf.cpp `_load_model_from_file` makes one ModelObject per build item, so slicer_cli slices a project of several
objects as several PrintObjects (labelled, ordered and sliced each in its own frame). The port slices such a project
the same way when its meshes are in model parts (the production extension) and every object is a plain one (R1041
THREEMF_SEVERAL_OBJECTS; before, it refused the project). The projects are slicer_cli's own `--slice 1 --export-3mf`
of two Cube_25.6 and of a cube and the support pillar under a slab (crates/libslic3r-rs/tests/data/threemf_build_items),
sliced with their own settings; the whole G-code's SHA-256 and line count are those of a slicer_cli build limited to
one worker. Objects with settings
of their own slice with them (#55 step 3, R1043 THREEMF_OBJECT_OWN_SETTINGS), and so does a part with settings of
its own (R1044 THREEMF_OBJECT_PARTS); a part's own filament is dropped on an object of one volume (R1045
THREEMF_PART_EXTRUDER_LOAD; the project is cubes.3mf with that one metadata line added), and two objects may share
one mesh. A build item that is not printable stays out of the print (R1045 THREEMF_UNPRINTABLE_ITEMS; projects
edited from slicer_cli's exports by that one attribute). The two cubes with a
settings file (`--config`) keep the project's keys the file does not state, as main.cpp loads it over the project.

Usage: python3 threemf_several_objects.py <slicer_cli-rust>
"""
import hashlib
import os
import shutil
import subprocess
import sys
import tempfile
import zipfile

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DATA = os.path.join(ROOT, "crates/libslic3r-rs/tests/data/threemf_build_items")
CASES = {
    "cubes.3mf": ("448bff8f428d057c58dd9b9c9ca9670846fdf152cf52b196f75757d6f332cd55", 26718),
    "cube_tee.3mf": ("3357ad53c433c6f646e8b439305fcab3a69d2078cdcd3f8ae1668b328a328bd8", 20507),
    # R1044: slicer_cli's export of two cubes on filaments 1 and 2 with one filament_settings_id: the object's extruder 2
    # is past the project's filaments, so bbs_3mf.cpp 2676-2685 makes it filament 1 on load.
    "two_objects_extruder_past_filaments.3mf": ("cf5bc90ae19643e9cd978cbedcd2edd062eaab1e0a04bbe3583087b78216e6d8", 26457),
    # R1045: cubes.3mf with `extruder` 2 on the first object's only part: bbs_3mf.cpp 2686-2688 erases a part's extruder
    # when its object has one volume, so slicer_cli slices it as cubes.3mf (THREEMF_PART_EXTRUDER_LOAD).
    "two_objects_part_extruder_one_volume.3mf": ("448bff8f428d057c58dd9b9c9ca9670846fdf152cf52b196f75757d6f332cd55", 26718),
    # R1045: slicer_cli's export of one cube with `--clone-objects 2`: the second object's component names the first's
    # mesh (bbs_3mf.cpp `_generate_volumes_new`, 5682-5697 and 5762-5765, a volume on a shared mesh).
    "two_objects_shared_mesh.3mf": ("522b4a47840fcb5e6c356f1e3bc1da2b8e6cb7258c99c58e514927859c82a143", 26457),
    # R1045: cubes.3mf with the first build item `printable="0"`, and slicer_cli's export of three cubes with the middle
    # one so: bbs_3mf.cpp 4535-4537 gives the instance that flag, PrintApply.cpp 147-148 no PrintObject
    # (THREEMF_UNPRINTABLE_ITEMS).
    "two_objects_first_unprintable.3mf": ("32ba21b75633f1500f85e996e350696f3e4ad3f7e4a6317761d2c6b42fbf9a21", 14906),
    "three_objects_middle_unprintable.3mf": ("0e80014c03be22d855f6fd009eb6a3ff204932609bcbb35b2babd0c04146e040", 26475),
    # R1046: slicer_cli's export of a cube with a modifier part (one object of two volumes): bbs_3mf.cpp 2639-2659 keeps
    # the part's offset in its volume, so the PrintObject's centre is taken in the object's frame
    # (THREEMF_FRAME_ALL_VOLUMES).
    "cube_modifier.3mf": ("23ca7b694a07cfd15d27dd6389a59e4beda33602339de7af7fee9cfdf5e74819", 23102),
}


def main():
    binary = os.path.abspath(sys.argv[1])
    failures = 0
    for name, (sha, lines) in CASES.items():
        with tempfile.TemporaryDirectory() as tmp:
            shutil.copyfile(os.path.join(DATA, name), os.path.join(tmp, name))
            run = subprocess.run([binary, "-o", "out.gcode", name], cwd=tmp, capture_output=True, text=True)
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
    # The two cubes with a settings file (`--config`, which lacks the project's extruder_nozzle_stats_new): main.cpp
    # loads it over the project's config, so the project's key stays (R1042 THREEMF_CONFIG_OVER_PROJECT).
    with tempfile.TemporaryDirectory() as tmp:
        shutil.copyfile(os.path.join(DATA, "cubes.3mf"), os.path.join(tmp, "cubes.3mf"))
        shutil.copyfile(os.path.join(DATA, "cubes_settings.json"), os.path.join(tmp, "settings.json"))
        run = subprocess.run([binary, "--config", "settings.json", "-o", "out.gcode", "cubes.3mf"], cwd=tmp,
                             capture_output=True, text=True)
        out = os.path.join(tmp, "out.gcode")
        data = open(out, "rb").read() if os.path.exists(out) else b""
        got = (hashlib.sha256(data).hexdigest(), data.count(b"\n"))
        if run.returncode != 0 or got != ("448bff8f428d057c58dd9b9c9ca9670846fdf152cf52b196f75757d6f332cd55", 26718):
            print(f"FAIL cubes.3mf --config: exit {run.returncode}, sha256 / lines {got}")
            failures += 1
    # R1045 THREEMF_UNPRINTABLE_ITEMS: slicer_cli's export of one cube with its only build item `printable="0"`: the pin
    # applies a Print without objects and its export throws (GCode.cpp 2812-2814), reported as main.cpp 12304-12309
    # reports it: the slicing_error event on stdout, the sentence and the hint on stderr, exit 1, no G-code.
    with tempfile.TemporaryDirectory() as tmp:
        shutil.copyfile(os.path.join(DATA, "one_object_unprintable.3mf"), os.path.join(tmp, "one.3mf"))
        run = subprocess.run([binary, "-o", "out.gcode", "one.3mf"], cwd=tmp, capture_output=True, text=True)
        events = [line for line in run.stdout.splitlines() if '"slicing_error"' in line]
        want_event = ('[[SLICER_EVENT]] {"event":"slicing_error","kind":"N6Slic3r12SlicingErrorE",'
                      '"message":"No object can be printed. Maybe too small","phase":"export_gcode"}')
        want_err = ["", "\u274c G-code export failed (N6Slic3r12SlicingErrorE): No object can be printed. Maybe too small", "",
                    "Slicing succeeded, but export needs additional configuration."]
        err = [line for line in run.stderr.splitlines() if not line.startswith("  Engine resources: ")]
        if run.returncode != 1 or events != [want_event] or err != want_err or os.path.exists(os.path.join(tmp, "out.gcode")):
            print(f"FAIL one_object_unprintable.3mf: exit {run.returncode}, events {events}, stderr {err}")
            failures += 1
    # Objects with settings of their own (R1043 THREEMF_OBJECT_OWN_SETTINGS): the two cubes with wall_loops 4 on a.stl,
    # and with wall_loops 1 and a 40% sparse infill on b.stl, each object sliced with its own region and object configs
    # (PrintApply.cpp 2214-2291).
    def edited(tmp, name, obj, extra, part=False):
        path = os.path.join(tmp, name)
        with zipfile.ZipFile(os.path.join(DATA, "cubes.3mf")) as src, zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as dst:
            for info in src.infolist():
                data = src.read(info.filename)
                if info.filename == "Metadata/model_settings.config":
                    text = data.decode()
                    if part:
                        key = '<metadata key="name" value="' + obj + '"/>\n      <metadata key="matrix"'
                        data = text.replace(key, '<metadata key="name" value="' + obj + '"/>\n      ' + extra + '\n      <metadata key="matrix"', 1).encode()
                    else:
                        key = '<metadata key="name" value="' + obj + '"/>\n    <metadata key="extruder" value="1"/>'
                        data = text.replace(key, key + "\n    " + extra, 1).encode()
                dst.writestr(info, data)
        return name
    own_cases = [
        ("own-a.3mf", "a.stl", '<metadata key="wall_loops" value="4"/>', ("ff0a27eb547603467f7ca01a8ed0825ce7ad3f7198f5c7dabcc04f432178dee4", 27159)),
        ("own-b.3mf", "b.stl", '<metadata key="wall_loops" value="1"/>\n    <metadata key="sparse_infill_density" value="40%"/>',
         ("7f71bc29d48b04fae2255b12250848bc4fe5fcadf7ea1012ec6b3009127c85d7", 31809)),
    ]
    for name, obj, extra, want in own_cases:
        with tempfile.TemporaryDirectory() as tmp:
            edited(tmp, name, obj, extra)
            run = subprocess.run([binary, "-o", "out.gcode", name], cwd=tmp, capture_output=True, text=True)
            out = os.path.join(tmp, "out.gcode")
            data = open(out, "rb").read() if os.path.exists(out) else b""
            got = (hashlib.sha256(data).hexdigest(), data.count(b"\n"))
            if run.returncode != 0 or got != want:
                print(f"FAIL {name}: exit {run.returncode}, sha256 / lines {got}, want {want}")
                failures += 1
    # A part with a setting of its own (R1044 THREEMF_OBJECT_PARTS): the object slices with a ModelGeometryRegions plan
    # of its own (PrintApply.cpp 1045-1091, PrintObjectSlice.cpp 645-690).
    with tempfile.TemporaryDirectory() as tmp:
        edited(tmp, "part.3mf", "a.stl", '<metadata key="wall_loops" value="4"/>', part=True)
        run = subprocess.run([binary, "-o", "out.gcode", "part.3mf"], cwd=tmp, capture_output=True, text=True)
        out = os.path.join(tmp, "out.gcode")
        data = open(out, "rb").read() if os.path.exists(out) else b""
        got = (hashlib.sha256(data).hexdigest(), data.count(b"\n"))
        if run.returncode != 0 or got != ("ff0a27eb547603467f7ca01a8ed0825ce7ad3f7198f5c7dabcc04f432178dee4", 27159):
            print(f"FAIL part.3mf: exit {run.returncode}, sha256 / lines {got}")
            failures += 1
    print(f"{len(CASES) + 4} projects, {failures} failures")
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
