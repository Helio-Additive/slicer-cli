#!/usr/bin/env python3
"""One project through each engine, against the C++ program of the same name.

The projects are made here (snapmaker_projects.write_project) with the settings of tests/fixtures/calib_base.3mf, and are
printed with the settings they were saved with, so that no presets are needed:

former   two filaments and a prime tower in a project that has the prime volume under its former name, which every filament
         then has (Bambu Studio's PrintConfig.cpp 8306-8494 `handle_legacy`; gate SETTINGS_FORMER_NAMES_DROPPED).
parts    parts with a fuzzy skin each of its own, which take their random numbers in the order Snapmaker Orca's
         `unordered_map` has them in (FuzzySkin.cpp 164-203; gate FUZZY_REGIONS_UNORDERED_MAP).
turned   an object that uses the mesh of an earlier one, turned: OrcaSlicer turns the shift of the mesh to its centre with it
         (bbs_3mf.cpp 5377-5383; gate SHARED_MESH_SHIFT_BY_COMPONENT), the other two do not.
cut      a custom G-code with a condition on `long_retraction_when_cut`, which is a truth value in all three
         (`ConfigOptionBools::get_at`).
marked   triangles with a `face_property`, which the sliced project has again (bbs_3mf.cpp 5783-5787 and 8234-8244), and layers
         with one filament, both and the other, which slice_info.config lists as an `unordered_map` has them (9362; gate
         LAYER_FILAMENT_MAP_ORDER).
flag     "former" with a flag for the setting the project has under its former name: the flag's value stands.

Each is written as a sliced project too. "turned" has an object in the assembly view, whose matrix OrcaSlicer and Snapmaker
Orca write as they read it (Model.hpp 1452 and 1307; gate ASSEMBLED_INSTANCE_AS_READ), and one with a part of its own there, which they take for the whole object
(bbs_3mf.cpp 5027-5056 and 4522-4570; gate ASSEMBLED_PARTS_BY_ENGINE). And OrcaSlicer's settings have the
filament switcher off (OrcaSlicer.cpp 1379-1382).

data/projects_by_engine.json has what the C++ programs gave on one worker: the exit status, every G-code (SHA-256 and line
count), the settings files and the meshes in the sliced project (SHA-256), its lists of the layers' filaments and the error lines. --record writes it, never from the Rust engine:

    python3 tests/rust-engine/projects_by_engine.py <C++ program> --record <engine>

Usage: python3 tests/rust-engine/projects_by_engine.py <slicer_cli-rust>
"""
import glob
import hashlib
import json
import os
import re
import subprocess
import sys
import tempfile
import zipfile

from benchy_settings import Fuzz, gcode_of
from snapmaker_projects import ROOT, box, write_project

DATA = os.path.join(ROOT, "tests/rust-engine/data/projects_by_engine.json")
ENGINES = ("bambu", "orca", "snapmaker")
PART = "normal_part"


def projects(settings):
    middle, first, second = [(128, 128, 0.0)], {"extruder": 1}, {"extruder": 2}
    two = {"filament_colour": ["#00AE42", "#E28C00"], "filament_map": ["1", "1"], "filament_type": ["PLA"] * 2,
           "filament_ids": ["GFA00"] * 2, "filament_settings_id": ["Bambu PLA Basic @BBL X1C"] * 2,
           "filament_diameter": ["1.75"] * 2, "flush_volumes_matrix": ["0", "280", "280", "0"],
           "flush_volumes_vector": ["140"] * 4, "enable_prime_tower": "1"}
    layers = [{"parts": [(box(16, 16, 0, 1), PART, first), (box(16, 16, 1, 2), PART, second)], "at": middle}]
    marked = [{"parts": [(box(16, 16, 0, 1), PART, first), (box(8, 16, 1, 2, -4), PART, first), (box(8, 16, 1, 2, 4), PART, second),
                         (box(16, 16, 2, 3), PART, second)], "at": middle,
               "paint": {(0, 1): ' face_property="3"', (0, 4): ' face_property="2 1.5"', (3, 2): ' face_property="7"'}}]
    fuzzy = [{"extruder": 1, "fuzzy_skin": kind, "fuzzy_skin_thickness": thickness, "fuzzy_skin_point_distance": distance}
             for kind, thickness, distance in (("external", "0.32", "0.8"), ("external", "0.12", "0.4"), ("none", "0.32", "0.8"),
                                               ("all", "0.22", "0.6"), ("allwalls", "0.17", "0.5"), ("external", "0.27", "0.3"))]
    condition = "{if long_retraction_when_cut && retraction_distance_when_cut > 2};CUT LONG{else};CUT{endif}\n"
    former = dict(settings={k: v for k, v in settings.items() if not k.startswith("filament_prime_volume")},
                  stale={**two, "prime_volume": "45"}, objects=layers)
    return {
        "former": former,
        "flag": dict(former, flags=["--filament-prime-volume=56.25"]),
        "parts": dict(changed={"wall_generator": "arachne"}, objects=[
            {"parts": [(box(10, 12, 0, 2, 10 * i), PART, own) for i, own in enumerate(fuzzy)], "at": [(100, 128, 0.0)]}]),
        "turned": dict(objects=[
            {"parts": [(box(12, 8, 0, 2, 9, 4), PART, first)], "at": [(90, 128, 0.0)],
             "assembled": "1 0 0 0 1 0 0 0 1 90 128 10", "assembled_parts": [(0, "1 0 0 0 1 0 0 0 1 1 2 3")]},
            {"parts": [(box(6, 6, 0, 1), PART, first)], "at": [(150, 128, 0.0)],
             "assembled": "0.71606199999999998 0 0 0 0.71606199999999998 0 0 2.71023e-08 0.85927399999999998 128 128 30",
             "uses": [(1, "0 1 0 -1 0 0 0 0 1 14 3 0", PART, first)]}]),
        "cut": dict(changed={"change_filament_gcode": condition + settings["change_filament_gcode"]}, stale=two, objects=layers),
        "marked": dict(stale=two, objects=marked),
    }


def observe(command, engine, folder, flags):
    out = os.path.join(folder, "out")
    os.makedirs(out)
    env = dict(os.environ, TMPDIR=folder)
    if "rust" in os.path.basename(command[0]):
        # The fuzzy skin of the C++ programs' answers has the seed of `std::mt19937` and one worker.
        env.update(UNFINISHED_ENGINE="1", LIGHTNING_INTERSECTION_START="0", FUZZY_SKIN_SEED="5489", RAYON_NUM_THREADS="1")
    run = subprocess.run([*command, "--project-settings-as-saved", "--slice", "0", "--outputdir", out,
                          "--export-3mf", "sliced.3mf", *flags, "model.3mf"],
                         cwd=folder, capture_output=True, text=True, errors="replace", env=env)
    plates = {}
    for path in sorted(glob.glob(os.path.join(out, "*.gcode"))):
        data = gcode_of(engine, path)
        plates[os.path.basename(path)] = [data.count(b"\n"), hashlib.sha256(data).hexdigest()]
    saved, archive = {}, os.path.join(out, "sliced.3mf")
    if os.path.exists(archive):
        with zipfile.ZipFile(archive) as sliced:
            for name in ("project_settings.config", "model_settings.config"):
                # Bambu Studio gives each part a random number.
                text = re.sub(rb' uuid="[0-9a-f-]*"', b"", sliced.read("Metadata/" + name))
                saved[name] = hashlib.sha256(text).hexdigest()
            meshes = b"".join(sliced.read(name) for name in sliced.namelist() if name.startswith("3D/Objects/") and name.endswith(".model"))
            saved["meshes"] = hashlib.sha256(re.sub(rb' p:UUID="[0-9a-f-]*"', b"", meshes)).hexdigest()
            saved["layer filaments"] = re.findall(r"<layer_filament_list (.*) />", sliced.read("Metadata/slice_info.config").decode())
    return {"exit": run.returncode, "plates": plates, "saved": saved, "text": Fuzz.sentence(run.stdout + "\n" + run.stderr).replace(folder, "")}


def main():
    program, record = os.path.abspath(sys.argv[1]), sys.argv[3] if sys.argv[2:3] == ["--record"] else None
    with zipfile.ZipFile(os.path.join(ROOT, "tests/fixtures/calib_base.3mf")) as base:
        settings = json.loads(base.read("Metadata/project_settings.config"))
    known = json.load(open(DATA)) if os.path.exists(DATA) else {}
    failed = count = 0
    with tempfile.TemporaryDirectory() as tmp:
        for engine in [record] if record else ENGINES:
            # Snapmaker Orca does not know all that the custom G-code of a Bambu printer names.
            own = dict(settings)
            if engine == "snapmaker":
                own.update((key, [""] * len(v) if isinstance(v, list) else "") for key, v in settings.items() if key.endswith("_gcode"))
            for name, project in projects(own).items():
                flags = project.pop("flags", [])
                folder = os.path.join(tmp, f"{engine}-{name}")
                os.makedirs(folder)
                write_project(os.path.join(folder, "model.3mf"), app="BambuStudio-02.05.01.52", **{"settings": own, **project})
                seen = observe([program] if record else [program, "--engine", engine], engine, folder, flags)
                if record:
                    known.setdefault(engine, {})[name] = seen
                    print(engine, name, seen["exit"], seen["plates"], seen["text"][:200])
                    continue
                count += 1
                if seen != known[engine][name]:
                    failed += 1
                    print(f"FAIL {engine} {name}\n  C++  {known[engine][name]}\n  Rust {seen}")
    if record:
        with open(DATA, "w") as f:
            json.dump(known, f, indent=1, sort_keys=True)
            f.write("\n")
        return 0
    print(f"{count - failed} of {count} projects as the C++ programs")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
