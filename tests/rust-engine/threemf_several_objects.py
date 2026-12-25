"""Check a 3MF project of several objects against the pinned Bambu CLI (#55 step 2).

bbs_3mf.cpp `_load_model_from_file` makes one ModelObject per build item, so slicer_cli slices a project of several
objects as several PrintObjects (labelled, ordered and sliced each in its own frame). The port slices such a project
the same way when its meshes are in model parts (the production extension) and every object is a plain one (R1041
THREEMF_SEVERAL_OBJECTS; before, it refused the project). The projects are slicer_cli's own `--slice 1 --export-3mf`
of two Cube_25.6 and of a cube and the support pillar under a slab (crates/libslic3r/tests/data/threemf_build_items),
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

from pin_vectors import pin_value

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DATA = os.path.join(ROOT, "crates/libslic3r/tests/data/threemf_build_items")
CASES = {
    "cubes.3mf": pin_value(("5f3ffb1c0f3744560bcd901101c01063c14faecc507d0b4f929a9ab0a6e24a89", 26725), ("53034efac0b216700e06ab6da00ad516a0f61e10234c0c28c0b975e6ed982862", 26718)),
    "cube_tee.3mf": pin_value(("e97c403ac6e09f171a1f5d4e0fb718c94442abc94fa7f82b8496cab6167a20a7", 20514), ("e7a85b93a4ce2544db73faee30295ae0d40312eb8d4aba368450828bfa61e062", 20507)),
    # R1044: slicer_cli's export of two cubes on filaments 1 and 2 with one filament_settings_id: the object's extruder 2
    # is past the project's filaments, so bbs_3mf.cpp 2676-2685 makes it filament 1 on load.
    "two_objects_extruder_past_filaments.3mf": pin_value(("a2f5ab14195fc017642d98d8b9ecdea3d2d0b30c5253fe30fbe7406f71f020c0", 26464), ("0ed222b9e90606519a50b907339129a3917cb3827589a89eda568cb25117ea62", 26457)),
    # R1045: cubes.3mf with `extruder` 2 on the first object's only part: bbs_3mf.cpp 2686-2688 erases a part's extruder
    # when its object has one volume, so slicer_cli slices it as cubes.3mf (THREEMF_PART_EXTRUDER_LOAD).
    "two_objects_part_extruder_one_volume.3mf": pin_value(("5f3ffb1c0f3744560bcd901101c01063c14faecc507d0b4f929a9ab0a6e24a89", 26725), ("53034efac0b216700e06ab6da00ad516a0f61e10234c0c28c0b975e6ed982862", 26718)),
    # R1045: slicer_cli's export of one cube with `--clone-objects 2`: the second object's component names the first's
    # mesh (bbs_3mf.cpp `_generate_volumes_new`, 5682-5697 and 5762-5765, a volume on a shared mesh).
    "two_objects_shared_mesh.3mf": pin_value(("0c2d32ba25c125c3042407eccd7d9fa162c78dd415eee20e770f0742896a3836", 26464), ("27e7532ef363c080fd8f0fdf651e89a9e7049df04e4d4adecc690185dfa27f0e", 26457)),
    # R1045: cubes.3mf with the first build item `printable="0"`, and slicer_cli's export of three cubes with the middle
    # one so: bbs_3mf.cpp 4535-4537 gives the instance that flag, PrintApply.cpp 147-148 no PrintObject
    # (THREEMF_UNPRINTABLE_ITEMS).
    "two_objects_first_unprintable.3mf": pin_value(("1907343e44979715eb3011193a1c2f8356406bd67cedf47ab3d30363892abe10", 14913), ("ec7f258b82f9969b365a4396a3f4f0fc7f28133f88378a9beb176f3f3e795bbb", 14906)),
    "three_objects_middle_unprintable.3mf": pin_value(("19624153f3e89c5e98e1c7e0bcba6cc544ac2f15c9592ac75aa51d68b008c03c", 26482), ("433c0cf3001e8a49a3d6c3cc7b6edc8395099a02ccd313ac0f47b4b90719d79c", 26475)),
    # R1046: slicer_cli's export of a cube with a modifier part (one object of two volumes): bbs_3mf.cpp 2639-2659 keeps
    # the part's offset in its volume, so the PrintObject's centre is taken in the object's frame
    # (THREEMF_FRAME_ALL_VOLUMES).
    "cube_modifier.3mf": pin_value(("e3fc9f11ed7929a6a3fefce40573e9ee0f1e121ecb5833b85afd16e443c5db15", 23109), ("88226186ab2ae19e54d870c875a8de6fea89cac3ca6086af1ad39ad220cd136a", 23102)),
}


def main():
    binary = os.path.abspath(sys.argv[1])
    failures = 0
    for name, (sha, lines) in CASES.items():
        with tempfile.TemporaryDirectory() as tmp:
            shutil.copyfile(os.path.join(DATA, name), os.path.join(tmp, name))
            # --project-settings-as-saved: the project's own settings are what this test is about; the plain call loads a
            # project over the presets the program ships and keeps only what the maker changed (docs/cli-reference.md).
            run = subprocess.run([binary, "--project-settings-as-saved", "-o", "out.gcode", name], cwd=tmp, capture_output=True,
                                 text=True)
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
        run = subprocess.run([binary, "--project-settings-as-saved", "--config", "settings.json", "-o", "out.gcode",
                              "cubes.3mf"], cwd=tmp, capture_output=True, text=True)
        out = os.path.join(tmp, "out.gcode")
        data = open(out, "rb").read() if os.path.exists(out) else b""
        got = (hashlib.sha256(data).hexdigest(), data.count(b"\n"))
        if run.returncode != 0 or got != pin_value(("5f3ffb1c0f3744560bcd901101c01063c14faecc507d0b4f929a9ab0a6e24a89", 26725), ("53034efac0b216700e06ab6da00ad516a0f61e10234c0c28c0b975e6ed982862", 26718)):
            print(f"FAIL cubes.3mf --config: exit {run.returncode}, sha256 / lines {got}")
            failures += 1
    # R1045 THREEMF_UNPRINTABLE_ITEMS: slicer_cli's export of one cube with its only build item `printable="0"`: the pin
    # applies a Print without objects and its export throws (GCode.cpp 2812-2814), reported as main.cpp 12304-12309
    # reports it: the slicing_error event on stdout, the sentence and the hint on stderr, exit 1, no G-code.
    with tempfile.TemporaryDirectory() as tmp:
        shutil.copyfile(os.path.join(DATA, "one_object_unprintable.3mf"), os.path.join(tmp, "one.3mf"))
        run = subprocess.run([binary, "--project-settings-as-saved", "-o", "out.gcode", "one.3mf"], cwd=tmp,
                             capture_output=True, text=True)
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
        ("own-a.3mf", "a.stl", '<metadata key="wall_loops" value="4"/>', pin_value(("26845fcdc27238be80b07569c5bc3dd80ad9f951a3426427847d611e6b9ce90b", 27166), ("943c4d215018544517a0535fa25e909f13d89180b16e349bb68b350170c6f1ee", 27159))),
        ("own-b.3mf", "b.stl", '<metadata key="wall_loops" value="1"/>\n    <metadata key="sparse_infill_density" value="40%"/>',
         pin_value(("424084db96c3c3aef2d2671a6c7d7f992c18269d67214212b7ce3e615dc35a2e", 31816), ("5fb42357552c280db7791220c193fd2792f694d67652e572c728e6218fbdcdff", 31809))),
    ]
    for name, obj, extra, want in own_cases:
        with tempfile.TemporaryDirectory() as tmp:
            edited(tmp, name, obj, extra)
            run = subprocess.run([binary, "--project-settings-as-saved", "-o", "out.gcode", name], cwd=tmp, capture_output=True,
                                 text=True)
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
        run = subprocess.run([binary, "--project-settings-as-saved", "-o", "out.gcode", "part.3mf"], cwd=tmp,
                             capture_output=True, text=True)
        out = os.path.join(tmp, "out.gcode")
        data = open(out, "rb").read() if os.path.exists(out) else b""
        got = (hashlib.sha256(data).hexdigest(), data.count(b"\n"))
        if run.returncode != 0 or got != pin_value(("26845fcdc27238be80b07569c5bc3dd80ad9f951a3426427847d611e6b9ce90b", 27166), ("943c4d215018544517a0535fa25e909f13d89180b16e349bb68b350170c6f1ee", 27159)):
            print(f"FAIL part.3mf: exit {run.returncode}, sha256 / lines {got}")
            failures += 1
    print(f"{len(CASES) + 4} projects, {failures} failures")
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
