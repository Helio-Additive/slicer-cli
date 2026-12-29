"""Check where the settings of a run come from against the three C++ programs.

Presets by name (--printer-preset, --process-preset, --filament-preset, --list-presets), a person's own presets
(--user-presets), settings files (--machine, --process, --filament, --config, --load-settings, --load-filaments), a project
moved to another printer, the filaments of the objects (--load-filament-ids, --replace-filament, --old-to-new-filament-map), the
filament map, percent line widths, --downward-check, --export-settings and --estimate-mode, over model files, a 3MF of geometry
alone and projects, for the Bambu Studio, OrcaSlicer and Snapmaker Orca engines.

Each call must give what the C++ program gave (data/settings_files_and_presets.json): the exit status, the G-code (SHA-256 and
line count, without the line that states the time), the error lines, the tags of the events, what --list-presets and
--export-settings wrote, and what an exported project says of its plate and which files it holds.

The presets are those of references/<engine>/resources, which the submodules bring.

Usage: python3 settings_files_and_presets.py <slicer_cli-rust>
       python3 settings_files_and_presets.py --record <bambu program> <orca program> <snapmaker program>
"""
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import zipfile

from snapmaker_projects import observe

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
EXPECTED = os.path.join(ROOT, "tests/rust-engine/data/settings_files_and_presets.json")
CUBE = os.path.join(ROOT, "tests/rust-engine/fixtures/Cube_25.6.stl")
SLICE = ["--slice", "1", "--outputdir", "out"]
EXPORT = ["--export-3mf", "exported.3mf"]
SETTINGS = ["--export-settings", "settings.json"]

# The engine's name, its submodule, a project of it, and a printer with a process and two filaments that suit it.
ENGINES = {
    "bambu": ("BambuStudio", "calib_base.3mf", "Bambu Lab X1 Carbon 0.4 nozzle", "0.16mm Optimal @BBL X1C",
              ["Bambu PLA Basic @BBL X1C", "Bambu PETG HF @BBL X1C"]),
    "orca": ("OrcaSlicer", "calib_base_orca.3mf", "Bambu Lab X1 Carbon 0.4 nozzle", "0.16mm Optimal @BBL X1C",
             ["Bambu PLA Basic @BBL X1C", "Bambu PETG HF @BBL X1C"]),
    "snapmaker": ("SnapmakerOrca", "calib_base_snapmaker.3mf", "Bambu Lab X1 Carbon 0.4 nozzle", "0.16mm Optimal @BBL X1C",
                  ["Bambu PLA Basic @BBL X1C", "Bambu PETG HF @BBL X1C"]),
}


def calls(printer, process, filaments, profiles):
    """The calls of one engine: name -> (model, flags)."""
    pla, petg = filaments
    machine_file = f"{profiles}/BBL/machine/{printer}.json"
    process_file = f"{profiles}/BBL/process/{process}.json"
    filament_files = [f"{profiles}/BBL/filament/{name}.json" for name in filaments]
    named = ["--printer-preset", printer]
    two = named + ["--filament-preset", pla, "--filament-preset", petg]
    files = ["--load-settings", f"{machine_file};{process_file}"]
    cube, twice, project, geometry = ["cube.stl"], ["cube.stl", "cube.stl"], ["project.3mf"], ["painted.3mf"]
    return {
        # Presets by name.
        "named-printer": (cube, named + SLICE),
        "named-all": (cube, two[:4] + ["--process-preset", process] + SLICE),
        "named-close": (cube, ["--printer-preset", "Bambu Lab X1 Carbon"] + SLICE),
        "named-other-filament": (cube, named + ["--filament-preset", "Bambu PLA"] + SLICE),
        "named-without-printer": (cube, ["--process-preset", process] + SLICE),
        "user-preset": (cube, ["--user-presets", "mine.json", "--printer-preset", "Mine"] + SLICE),
        "user-preset-no-parent": (cube, ["--user-presets", "orphan.json", "--printer-preset", "Orphan"] + SLICE),
        "user-preset-is-result-json": (cube, ["--user-presets", "result.json", "--printer-preset", "No such printer", "--slice", "1", "--outputdir", "."]),
        # Settings files.
        "one-file-each": (cube, ["--machine", machine_file, "--process", process_file, "--filament", filament_files[0]] + SLICE),
        "merged": (cube, files + ["--load-filaments", ";".join(filament_files)] + SLICE),
        "merged-colours": (cube, files + ["--load-filaments", ";".join(filament_files), "--filament-colour", "#112233;#FFEEDD"] + SLICE),
        "merged-wrong-kind": (cube, ["--load-settings", filament_files[0]] + SLICE),
        "merged-missing": (cube, ["--load-settings", "nowhere.json"] + SLICE),
        # The filaments of the objects.
        "infill-of-its-own": (cube, two + ["--sparse-infill-filament", "2"] + SLICE),
        "ids": (twice, two + ["--load-filament-ids", "1,2"] + SLICE),
        "ids-out-of-range": (twice, two + ["--load-filament-ids", "1,3"] + SLICE),
        "replace": (cube, two + ["--replace-filament", "1:2"] + SLICE),
        "replace-adds-filaments": (cube, named + ["--replace-filament", "1:3"] + SLICE),
        "replace-undefined": (cube, two + ["--replace-filament", "2:3"] + SLICE),
        "filament-map": (cube, two + ["--filament-map", "1,1"] + SLICE),
        "filament-map-off-the-printer": (cube, two + ["--filament-map", "1,2"] + SLICE),
        # Over a project.
        "project-moved": (project, named + SLICE),
        "project-merged": (project, files + SLICE),
        "project-remapped-without-filaments": (project, ["--old-to-new-filament-map", "2,1"] + SLICE),
        "project-percent-widths": (["percent.3mf"], SLICE),
        "project-downward": (project, ["--downward-check", "--downward-settings", machine_file] + SLICE),
        "stl-downward": (cube, named + ["--downward-check"] + SLICE),
        # A 3MF of geometry alone, painted in two filaments.
        "geometry": (geometry, named + SLICE),
        "geometry-two": (geometry, two + SLICE),
        "geometry-merged": (geometry, files + ["--load-filaments", ";".join(filament_files)] + SLICE),
        "geometry-ids": (geometry + cube, two + ["--load-filament-ids", "1,2"] + SLICE),
        "geometry-replace": (geometry, two + ["--replace-filament", "1:2"] + SLICE),
        "geometry-config": (geometry, ["--config", "walls.json"] + SLICE),
        "geometry-exported": (geometry, two + EXPORT + SLICE),
        "other-app-mixed": (["mixed.3mf"], named + ["--allow-substitution"] + SLICE),
        # No settings at all: the engine's own.
        "cube-alone": (cube, SLICE),
        "geometry-alone": (geometry, SLICE),
        "unusable-value": (cube, ["--config", "pattern.json"] + SLICE),
        "in-meters": (["tiny.stl"], named + SLICE),
        # --export-settings and --export-3mf.
        "settings-of-cube": (cube, named + SETTINGS),
        "settings-of-project": (project, SETTINGS),
        "settings-before-slice": (project, SETTINGS + SLICE),
        "settings-after-slice": (project, SLICE + SETTINGS),
        "settings-to-stdout": (project, ["--export-settings", "-"]),
        "settings-over-input": (project, ["--export-settings", "project.3mf"]),
        "settings-over-settings-file": (cube, ["--config", "walls.json", "--export-settings", "walls.json"]),
        "exported-with-map": (cube, ["--printer-preset", "Bambu Lab H2D 0.4 nozzle", "--filament-map", "2"] + EXPORT + SLICE),
        "exported-after-move": (project, ["--printer-preset", "Bambu Lab A1 0.4 nozzle"] + EXPORT + SETTINGS + SLICE),
        "timelapse-tower": (project, ["--enable-timelapse", "--timelapse-type", "1", "--enable-prime-tower=1"] + SLICE),
        "estimate-alone": (project, ["--estimate-mode"] + SLICE),
        "estimate": (project, ["--estimate-mode", "--load-settings", f"{profiles}/BBL/machine/Bambu Lab H2C 0.4 nozzle.json;{profiles}/BBL/process/0.20mm Standard @BBL H2C.json",
                               "--load-filaments", f"{profiles}/BBL/filament/Bambu PLA Basic @BBL H2C.json"] + EXPORT + SLICE),
    }


def two_filaments(source, target):
    """The project with a second filament, which its object prints in."""
    with zipfile.ZipFile(source) as old, zipfile.ZipFile(target, "w", zipfile.ZIP_DEFLATED) as new:
        for name in old.namelist():
            data = old.read(name)
            if name == "Metadata/project_settings.config":
                settings = json.loads(data)
                # The printer has four extruders: a list with one value has it for the one filament.
                settings = {key: value * 2 if isinstance(value, list) and len(value) == 1 else value for key, value in settings.items()}
                nozzles = len(settings["nozzle_diameter"])
                settings.update({"filament_colour": ["#26A69A", "#FF0000"], "flush_volumes_matrix": ["0", "200", "200", "0"] * nozzles})
                data = json.dumps(settings, indent=4).encode()
            elif name == "Metadata/model_settings.config":
                data = re.sub(rb'(key="extruder" value=)"\d+"', rb'\1"2"', data)
            new.writestr(name, data)


def write_tiny_cube(path):
    """A cube of 20 mm saved in meters."""
    corners = [(x, y, z) for z in (0, 0.02) for y in (0, 0.02) for x in (0, 0.02)]
    faces = [(0, 2, 1), (1, 2, 3), (4, 5, 6), (5, 7, 6), (0, 1, 4), (1, 5, 4), (2, 6, 3), (3, 6, 7), (0, 4, 2), (2, 4, 6), (1, 3, 5), (3, 7, 5)]
    with open(path, "w") as out:
        out.write("solid cube\n")
        for face in faces:
            out.write("facet normal 0 0 0\nouter loop\n")
            out.writelines("vertex %g %g %g\n" % corners[corner] for corner in face)
            out.write("endloop\nendfacet\n")
        out.write("endsolid cube\n")


def write_mixed(target):
    """Another app's project with two filaments and a mix of them."""
    source = os.path.join(ROOT, "tests/fixtures", ENGINES["snapmaker"][1])
    two_filaments(source, target + ".two")
    with zipfile.ZipFile(target + ".two") as old, zipfile.ZipFile(target, "w", zipfile.ZIP_DEFLATED) as new:
        for name in old.namelist():
            data = old.read(name)
            if name == "Metadata/project_settings.config":
                data = json.dumps(dict(json.loads(data), mixed_filament_definitions="1,2,1,1,30"), indent=4).encode()
            new.writestr(name, data)


def written(folder):
    """What the call wrote beside the G-code: the exported settings, and the plate and the files of the exported project."""
    out = {}
    settings = os.path.join(folder, "settings.json")
    if os.path.exists(settings):
        document = json.dumps(json.load(open(settings)), sort_keys=True)
        out["settings"] = {"sha256": hashlib.sha256(document.encode()).hexdigest(), "length": len(document)}
    project = os.path.join(folder, "out/exported.3mf")
    if os.path.exists(project):
        with zipfile.ZipFile(project) as file:
            # Pictures need a display.
            plate = [list(pair) for pair in re.findall(r'key="(filament_\w+|\w*model_id)" value="([^"]*)"', (file.read("Metadata/model_settings.config") + file.read("Metadata/slice_info.config")).decode())]
            document = json.dumps(json.loads(file.read("Metadata/project_settings.config")), sort_keys=True)
            out["project"] = {"files": sorted(name for name in file.namelist() if not name.endswith(".png")), "plate": plate, "settings": hashlib.sha256(document.encode()).hexdigest()}
    return out


def write_inputs(folder, engine, printer):
    """The files the calls name."""
    shutil.copyfile(CUBE, os.path.join(folder, "cube.stl"))
    source = os.path.join(ROOT, "tests/fixtures", ENGINES[engine][1])
    shutil.copyfile(source, os.path.join(folder, "project.3mf"))
    with zipfile.ZipFile(source) as old, zipfile.ZipFile(os.path.join(folder, "percent.3mf"), "w", zipfile.ZIP_DEFLATED) as new:
        for name in old.namelist():
            data = old.read(name)
            if name == "Metadata/project_settings.config":
                settings = json.loads(data)
                settings.update({"line_width": "110%", "outer_wall_line_width": "105%"})
                data = json.dumps(settings, indent=4).encode()
            new.writestr(name, data)
    if engine == "snapmaker":
        two_filaments(source, os.path.join(folder, "two.3mf"))
    shutil.copyfile(os.path.join(ROOT, "crates/libslic3r/tests/data/painted_cube.3mf"), os.path.join(folder, "painted.3mf"))
    write_tiny_cube(os.path.join(folder, "tiny.stl"))
    write_mixed(os.path.join(folder, "mixed.3mf"))
    for file, settings in (("walls", {"wall_loops": "4"}), ("pattern", {"sparse_infill_pattern": "nonsense"})):
        with open(os.path.join(folder, file + ".json"), "w") as out:
            json.dump(settings, out)
    for file, name, parent in (("mine", "Mine", printer), ("result", "Mine", printer), ("orphan", "Orphan", "No such printer")):
        with open(os.path.join(folder, file + ".json"), "w") as out:
            json.dump({"type": "machine", "from": "User", "name": name, "inherits": parent, "version": "2.0.0.0",
                       "instantiation": "true", "printer_settings_id": name, "retraction_length": ["1.1"]}, out)


def listed(command, flags):
    """--list-presets: the exit status and the document."""
    run = subprocess.run(command + flags, capture_output=True, text=True, errors="replace", env=dict(os.environ, UNFINISHED_ENGINE="1"))
    document = json.dumps(json.loads(run.stdout[run.stdout.index("{"):]), sort_keys=True)
    return {"exit": run.returncode, "sha256": hashlib.sha256(document.encode()).hexdigest(), "length": len(document)}


def main():
    record = sys.argv[1] == "--record"
    seen = {}
    with tempfile.TemporaryDirectory() as tmp:
        tmp = os.path.realpath(tmp)
        for number, (engine, (source, _, printer, process, filaments)) in enumerate(ENGINES.items()):
            package = os.path.join(tmp, engine)
            os.makedirs(package)
            resources = os.path.join(ROOT, "references", source, "resources")
            if not os.path.isdir(os.path.join(resources, "profiles")):
                sys.exit(f"settings-files-and-presets: no presets in references/{source}/resources")
            if engine == "snapmaker":
                # Its package holds the resources of its own app in a folder of its own.
                subprocess.run(["cmake", "-DSOURCE=" + os.path.join(ROOT, "references", source),
                                "-DDEST=" + os.path.join(package, "resources/snapmaker"),
                                "-P", os.path.join(ROOT, "cmake/snapmaker_resources.cmake")], check=True, capture_output=True)
                profiles = os.path.join(package, "resources/snapmaker/profiles")
            elif engine == "orca":
                # The package has its files in folders of their own, beside those of Bambu Studio, and not all of them.
                os.makedirs(os.path.join(package, "resources/orca"))
                for part in ("shaders", "info", "flush", "filament_mixing", "printers"):
                    os.symlink(os.path.join(resources, part), os.path.join(package, "resources/orca", part))
                profiles = os.path.join(package, "resources/profiles-orca")
                os.symlink(os.path.join(resources, "profiles"), profiles)
            else:
                os.symlink(resources, os.path.join(package, "resources"))
                profiles = os.path.join(package, "resources/profiles")
            if record:
                command = [os.path.abspath(sys.argv[2 + number])]
            else:
                command = [shutil.copy2(sys.argv[1], os.path.join(package, "slicer_cli-rust")), "--engine", engine]
            for name, flags in (("list", []), ("list-of-printer", ["--printer", printer]), ("list-of-no-printer", ["--printer", "Bambu"])):
                seen[f"{engine} {name}"] = listed(command, ["--list-presets"] + flags)
            of_engine = calls(printer, process, filaments, profiles)
            if engine == "snapmaker":
                # A printer with fewer extruders than the project has filaments: the filaments after them go.
                of_engine["project-moved-to-fewer-extruders"] = (["two.3mf"], ["--printer-preset", "Snapmaker A350 (0.4 nozzle)"] + SLICE)
            for name, (models, flags) in of_engine.items():
                folder = os.path.join(tmp, f"{engine}-{name}")
                os.makedirs(folder)
                write_inputs(folder, engine, printer)
                one = observe(command, folder, models[1:] + flags, model=models[0])
                one.update(written(folder))
                one["errors"] = [line.replace(profiles, "profiles").replace(folder, "") for line in one["errors"]]
                seen[f"{engine} {name}"] = one
    if record:
        with open(EXPECTED, "w") as out:
            out.write("{\n" + ",\n".join("  " + json.dumps(k) + ": " + json.dumps(v) for k, v in seen.items()) + "\n}\n")
        print("settings-files-and-presets: recorded")
        return 0
    expected = json.load(open(EXPECTED))
    problems = [f"{name} {key}: {json.dumps(seen[name].get(key))[:400]}"
                for name in expected for key in expected[name] if seen[name].get(key) != expected[name][key]]
    print("settings-files-and-presets: " + ("equal" if not problems else "DIFFERS " + "; ".join(problems)))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
