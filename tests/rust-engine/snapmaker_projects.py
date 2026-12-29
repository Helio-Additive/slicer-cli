"""Check projects of Snapmaker Orca against slicer_cli-snapmaker.

The projects are made here: a few meshes, the settings slicer_cli-snapmaker 2.4.2 saved for a Snapmaker U1 with two
filaments (data/snapmaker_u1_two_filaments.json), and on top of them what each case is about:

parts     an object of two overlapping parts, a modifier and a negative part, with height ranges and three instances
          (PrintApply.cpp, PrintObjectSlice.cpp, Brim.cpp of Snapmaker Orca, one print object for each rotation).
settings  settings the maker changed, settings an older preset had and settings of one object and one part. The plain
          call takes the shipped presets and keeps what the maker changed (src/cli_load_project_archive.cpp); with
          --project-settings-as-saved the file's settings are the run's.
plates    two plates, the first with a bed type and a print order of its own, through --slice and --outputdir. The file
          states one place of the prime tower: as saved, the second plate's is the engine's default (PrintApply.cpp
          278-291 sees no change of a value neither list has).
newer     a project of a later version of the app (Snapmaker_Orca.cpp 1431-1437).
printer   a printer the engine has no profile for: refused by name (src/cli_printer_catalog.cpp 209-219).
heights   variable layer heights, of one object beyond what the nozzle prints: those are taken back.
painted   a colour-painted and a fuzzy-skin-painted object with an XY compensation, which the slicing leaves out with a
          warning (PrintObjectSlice.cpp 5322-5369). The fuzzy skin is on the top only, as its walls are random.
tree-brim a brim beside the lowest layer of a slim tree: the brim keeps out of the support's slices (Brim.cpp 1067-1090),
          which SupportLayer::lslices holds and support_islands does not.
waits     G-code of the printer's own at each layer change, in a layer that is slowed down: a wait given in milliseconds counts
          for the layer's time, and a line with a mark of the cooling and no speed stays (CoolingBuffer.cpp 706-716, 1238-1251).
no-gap    two filaments and a prime tower without gaps in its wall: the tool change starts with a travel to the tower
          (GCode.cpp 1016-1021).
supported two instances with supports whose travels go around the walls: the second one takes the boundary the first had
          (GCode.cpp 7054-7059).
wide...   an object wider than the bed: the refusal names the turn that fits it at full size (src/cli_bed_fit.cpp).

The expectations of a slim tree come from a build of the C++ that breaks the ties between equal branches by their place
and not by their address, as those differ from run to run.

Each call must give what slicer_cli-snapmaker gave (data/snapmaker_projects.json): the exit status, every G-code
(SHA-256 and line count, without the line that states the time), the error lines and the tags of the events.

--engine snapmaker is not switched on yet, so the calls state UNFINISHED_ENGINE=1. The program runs from a folder of
its own, with Snapmaker Orca's profiles beside it as a package has them (cmake/snapmaker_resources.cmake, which needs
the submodules of references/SnapmakerOrca). The expectations are those of
2.4.3 (4e2cec3).

Without the work it checks the test fails: SNAPMAKER_PROJECT_LOAD=0 loads the projects as Bambu Studio's are,
PROCESS_FLOW_EXCEPTIONS=0 names a flow that cannot be made in the port's own words, SLICING_STEP_WARNINGS=0 drops the warnings of
the slicing.

Usage: python3 snapmaker_projects.py <slicer_cli-rust>
       python3 snapmaker_projects.py <slicer_cli-snapmaker> --record
"""
import hashlib
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import zipfile

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DATA = os.path.join(ROOT, "tests/rust-engine/data/snapmaker_projects.json")
SETTINGS = os.path.join(ROOT, "tests/rust-engine/data/snapmaker_u1_two_filaments.json")
CORE = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
# The plates of a project stand side by side in its scene: the U1's bed is 270 mm, and a fifth of it lies between two.
PLATE_STRIDE = 324.0


def prism(sides, radius, z0, z1, cx=0.0, cy=0.0):
    ring = [(cx + radius * math.cos(2 * math.pi * i / sides), cy + radius * math.sin(2 * math.pi * i / sides))
            for i in range(sides)]
    vertices = [(x, y, z0) for x, y in ring] + [(x, y, z1) for x, y in ring]
    faces = []
    for i in range(1, sides - 1):
        faces += [(0, i + 1, i), (sides, sides + i, sides + i + 1)]
    for i in range(sides):
        j = (i + 1) % sides
        faces += [(i, j, sides + j), (i, sides + j, sides + i)]
    return vertices, faces


def box(width, depth, z0, z1, cx=0.0, cy=0.0):
    ring = [(cx - width / 2, cy - depth / 2), (cx + width / 2, cy - depth / 2),
            (cx + width / 2, cy + depth / 2), (cx - width / 2, cy + depth / 2)]
    vertices = [(x, y, z0) for x, y in ring] + [(x, y, z1) for x, y in ring]
    faces = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7)]
    for i in range(4):
        j = (i + 1) % 4
        faces += [(i, j, 4 + j), (i, 4 + j, 4 + i)]
    return vertices, faces


def metadata(values):
    return "".join(f'<metadata key="{k}" value="{v}"/>' for k, v in values.items())


def write_project(path, objects, changed=None, stale=None, plates=None, app="Snapmaker_Orca-2.4.2", settings=None):
    """objects: {settings, parts: [(mesh, subtype, settings)], at: [(x, y, rotation)], ranges: [(z0, z1, settings)],
    uses: [(number of a mesh of an earlier object, its transform here, subtype, settings)],
    assembled: the transform of its first instance in the assembly view, assembled_parts: [(part, its transform there)],
    profile: [z, height, ...] of a variable layer height, paint: {(part, triangle): the painting's attribute}}.
    changed: what the maker changed, listed as such in the file; stale: what an older preset had.
    plates: [(settings, [(object, instance)])], without it one plate with everything.
    app: the program that saved the file, with its version; settings: the file's, without them the U1's."""
    settings = dict(settings) if settings else json.load(open(SETTINGS))
    settings.update(stale or {})
    settings.update(changed or {})
    settings["different_settings_to_system"] = [";".join(changed or {})] + [""] * (len(settings["filament_colour"]) + 1)
    model, items, config, ranges, profiles, assembled, ids, next_id = "", "", "", "", "", "", {}, 0
    for o, obj in enumerate(objects):
        components, parts = "", ""
        for p, ((vertices, faces), subtype, own) in enumerate(obj["parts"]):
            next_id += 1
            model += f'<object id="{next_id}" type="model"><mesh><vertices>'
            model += "".join('<vertex x="%.9g" y="%.9g" z="%.9g"/>' % v for v in vertices) + "</vertices><triangles>"
            paint = [obj.get("paint", {}).get((p, i), "") for i in range(len(faces))]
            model += "".join('<triangle v1="%d" v2="%d" v3="%d"%s/>' % (*f, a) for f, a in zip(faces, paint))
            model += "</triangles></mesh></object>"
            components += f'<component objectid="{next_id}" transform="1 0 0 0 1 0 0 0 1 0 0 0"/>'
            parts += f'<part id="{next_id}" subtype="{subtype}">' + metadata(
                {"name": f"part {next_id}", "matrix": "1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1", **own}) + "</part>"
        for number, transform, subtype, own in obj.get("uses", []):
            components += f'<component objectid="{number}" transform="{transform}"/>'
            parts += f'<part id="{number}" subtype="{subtype}">' + metadata(
                {"name": f"part {number} again", "matrix": "1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1", **own}) + "</part>"
        next_id += 1
        model += f'<object id="{next_id}" type="model"><components>{components}</components></object>'
        config += f'<object id="{next_id}">' + metadata({"name": f"object {o}", "extruder": 1, **obj.get("settings", {})})
        config += parts + "</object>"
        for i, (x, y, turn) in enumerate(obj["at"]):
            cos, sin = math.cos(turn), math.sin(turn)
            ids[o, i] = (next_id, i, 50 + 7 * len(ids))
            items += (f'<item objectid="{next_id}" transform="{cos:.9g} {sin:.9g} 0 {-sin:.9g} {cos:.9g} 0 0 0 1 '
                      f'{x} {y} 0" printable="1"/>')
        if obj.get("assembled"):
            assembled += f'<assemble_item object_id="{next_id}" instance_id="0" transform="{obj["assembled"]}" offset="0 0 0"/>'
            assembled += "".join(f'<assemble_item object_id="{next_id}" volume_id="{part}" transform="{transform}"/>'
                                 for part, transform in obj.get("assembled_parts", []))
        if obj.get("profile"):
            profiles += f"object_id={o + 1}|" + ";".join("%f" % value for value in obj["profile"]) + "\n"
        if obj.get("ranges"):
            ranges += f'<object id="{o + 1}">' + "".join(
                f'<range min_z="{z0}" max_z="{z1}">'
                + "".join(f'<option opt_key="{k}">{v}</option>' for k, v in own.items()) + "</range>"
                for z0, z1, own in obj["ranges"]) + "</object>"
    for number, (own, members) in enumerate(plates or [({}, list(ids))], 1):
        config += "<plate>" + metadata({"plater_id": number, "plater_name": "", "locked": "false", **own})
        for member in members:
            config += "<model_instance>" + metadata(
                dict(zip(("object_id", "instance_id", "identify_id"), ids[member]))) + "</model_instance>"
        config += "</plate>"
    if assembled:
        config += f"<assemble>{assembled}</assemble>"
    head = '<?xml version="1.0" encoding="UTF-8"?>\n'
    files = {
        "[Content_Types].xml": head + '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
        '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
        '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>',
        "_rels/.rels": head + '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
        '<Relationship Target="/3D/3dmodel.model" Id="rel-1" '
        'Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>',
        "3D/3dmodel.model": head + f'<model unit="millimeter" xml:lang="en-US" xmlns="{CORE}">'
        f'<metadata name="Application">{app}</metadata><metadata name="{app.split("-")[0]}:3mfVersion">1</metadata>'
        f"<resources>{model}</resources><build>{items}</build></model>",
        "Metadata/project_settings.config": json.dumps(settings, indent=1),
        "Metadata/model_settings.config": f"{head}<config>{config}</config>",
    }
    if profiles:
        files["Metadata/layer_heights_profile.txt"] = profiles
    if ranges:
        files["Metadata/layer_config_ranges.xml"] = f"{head}<objects>{ranges}</objects>"
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as out:
        for name, text in files.items():
            out.writestr(zipfile.ZipInfo(name, (2026, 1, 1, 0, 0, 0)), text)


def projects():
    part, modifier, negative = "normal_part", "modifier_part", "negative_part"
    first, second = {"extruder": 1}, {"extruder": 2}
    left, right = box(20, 20, 0, 8, -5), prism(40, 11, 0, 8, 6, 2)
    two = [{"parts": [(left, part, first), (right, part, second)], "at": [(130, 130, 0.0)]}]
    one = [{"parts": [(box(30, 30, 0, 6), part, first)], "at": [(130, 130, 0.0)]}]
    changed = {"wall_loops": "3", "brim_type": "outer_only", "brim_width": "4"}
    stale = {"layer_height": "0.24", "inner_wall_speed": ["77"], "top_shell_layers": "6"}
    return {
        "parts": dict(objects=[{
            "parts": [(left, part, first), (prism(9, 5, 3, 9, -5), negative, {}), (right, part, second),
                      (box(5, 30, 0, 4, 8), modifier, {"wall_loops": 3})],
            "ranges": [(1, 3, {"wall_loops": 4, "layer_height": 0.16, "extruder": 0})],
            "at": [(90, 120, 0.0), (170, 120, 0.4), (90, 200, 0.0)]}]),
        "settings": dict(changed=changed, stale=stale, objects=[
            {"parts": [(left, part, first), (right, part, {**second, "wall_loops": 4})], "at": [(110, 130, 0.0)],
             "settings": {"sparse_infill_density": "40%"}},
            {"parts": [(prism(17, 9, 0, 5), part, second)], "at": [(190, 170, 0.0)]}]),
        "plates": dict(
            objects=[{"parts": [(left, part, first), (right, part, second)],
                      "at": [(130, 130, 0.0), (100 + PLATE_STRIDE, 130, 0.0)]},
                     {"parts": [(prism(17, 9, 0, 5), part, first)], "at": [(190 + PLATE_STRIDE, 190, 0.0)]}],
            stale={"wipe_tower_x": ["30"], "wipe_tower_y": ["210"]},
            plates=[({"curr_bed_type": "Cool Plate", "print_sequence": "by object"}, [(0, 0)]), ({}, [(0, 1), (1, 0)])]),
        "newer": dict(objects=one, app="Snapmaker_Orca-2.5.0"),
        "printer": dict(objects=two, stale={"printer_model": "No Such Printer"}),
        "heights": dict(objects=[
            {"parts": [(right, part, first)], "at": [(100, 130, 0.0)], "profile": [0, 0.2, 0.2, 0.2, 3, 0.12, 5, 0.28, 8, 0.28]},
            {"parts": [(left, part, first)], "at": [(170, 130, 0.0)], "profile": [0, 0.2, 0.2, 0.2, 4, 0.5, 8, 0.5]}]),
        "painted": dict(objects=[
            {"parts": [(left, part, first)], "at": [(100, 130, 0.0)], "settings": {"xy_contour_compensation": "0.1"},
             "paint": {(0, 4): ' paint_color="8"', (0, 5): ' paint_color="8"'}},
            {"parts": [(left, part, first)], "at": [(170, 130, 0.0)], "settings": {"xy_hole_compensation": "0.1"},
             "paint": {(0, 2): ' paint_fuzzy_skin="4"', (0, 3): ' paint_fuzzy_skin="4"'}}]),
        "tree-brim": dict(objects=[{"parts": [(box(8, 8, 0, 8), part, first), (box(30, 30, 8, 10), part, first)],
                                    "at": [(130, 130, 0.0)]}],
                          changed={"enable_support": "1", "support_type": "tree(auto)", "support_style": "tree_slim",
                                   "brim_type": "outer_only", "brim_width": "12"}),
        "waits": dict(objects=one, stale={
            "layer_change_gcode": ";AFTER_LAYER_CHANGE\nG4 P1500\nG1 X5;_EXTRUDE_SET_SPEED\nG1 X6 ; at F ;_EXTRUDE_SET_SPEED",
            "slow_down_layer_time": ["30", "30"]}),
        "no-gap": dict(objects=two, stale={"wipe_tower_wall_gap": "0"}),
        "supported": dict(objects=[{"parts": [(box(10, 10, 0, 5), part, first), (prism(24, 18, 5, 8), part, first)],
                                    "at": [(90, 130, 0.0), (170, 130, 0.0)]}],
                          stale={"reduce_crossing_wall": "1", "enable_support": "1", "support_type": "normal(auto)"}),
        "wide": dict(objects=[{"parts": [(box(300, 20, 0, 1), part, first)], "at": [(135, 135, 0.0)]}]),
        "wide-two": dict(objects=[{"parts": [(box(300, 20, 0, 1), part, first), (box(20, 20, 1, 2), part, second)],
                                   "at": [(135, 135, 0.0)]}]),
        "wide-and-more": dict(objects=[
            {"parts": [(box(300, 20, 0, 1), part, first)], "at": [(135, 135, 0.0)]},
            {"parts": [(box(40, 40, 0, 1), part, first)], "at": [(60, 60, 0.0), (200, 200, 0.0)]}]),
    }


AS_SAVED = "--project-settings-as-saved"
CALLS = {
    "parts": [[], [AS_SAVED]],
    "settings": [[], [AS_SAVED]],
    "plates": [["--slice", "0", "--outputdir", "out"], ["--slice", "2", "--outputdir", "out", AS_SAVED]],
    "newer": [[], ["--slice", "1", "--outputdir", "out"]],
    "printer": [[], ["--slice", "1", "--outputdir", "out"]],
    "heights": [["--slice", "1", "--outputdir", "out"]],
    "painted": [["--slice", "1", "--outputdir", "out"]],
    "tree-brim": [[]],
    "waits": [[AS_SAVED]],
    "no-gap": [[AS_SAVED]],
    "supported": [[AS_SAVED]],
    "wide": [["--slice", "1", "--outputdir", "out"]],
    "wide-two": [["--slice", "1", "--outputdir", "out"]],
    "wide-and-more": [["--slice", "1", "--outputdir", "out"]],
}


def observe(command, folder, flags, model="model.3mf"):
    """One call and what it left: only what does not depend on the machine or the time."""
    os.makedirs(os.path.join(folder, "out"))
    output = [] if "--outputdir" in flags else ["--output", "out/model.gcode"]
    run = subprocess.run(command + flags + output + [model], cwd=folder, capture_output=True, text=True,
                         errors="replace", env=dict(os.environ, UNFINISHED_ENGINE="1", TMPDIR=folder))
    seen = {"exit": run.returncode, "gcode": {}, "errors": [], "events": []}
    for name in sorted(os.listdir(os.path.join(folder, "out"))):
        if name.endswith(".gcode"):
            lines = [line for line in open(os.path.join(folder, "out", name), "rb").read().split(b"\n")
                     if not line.startswith(b"; generated by ")]
            seen["gcode"][name] = [hashlib.sha256(b"\n".join(lines)).hexdigest(), len(lines)]
    seen["errors"] = [line for line in run.stderr.splitlines() if line.startswith("Error:")]
    for line in run.stdout.splitlines():
        if "[[SLICER_EVENT]] " in line:
            event = json.loads(line.split("[[SLICER_EVENT]] ", 1)[1])
            if event.get("event") not in ("engine_log", "progress"):
                seen["events"].append([event.get("event"), event.get("tag")])
    return seen


def main():
    record = "--record" in sys.argv[2:]
    program = os.path.abspath(sys.argv[1])
    seen = {}
    with tempfile.TemporaryDirectory() as tmp:
        if record:
            command = [program]
        else:
            package = os.path.join(tmp, "package")
            subprocess.run(["cmake", "-DSOURCE=" + os.path.join(ROOT, "references/SnapmakerOrca"),
                            "-DDEST=" + os.path.join(package, "resources/snapmaker"),
                            "-P", os.path.join(ROOT, "cmake/snapmaker_resources.cmake")], check=True, capture_output=True)
            command = [shutil.copy2(program, os.path.join(package, "slicer_cli-rust")), "--engine", "snapmaker"]
        for name, project in projects().items():
            for flags in CALLS[name]:
                folder = os.path.join(tmp, f"{name}-{len(seen)}")
                os.makedirs(folder)
                write_project(os.path.join(folder, "model.3mf"), **project)
                seen[" ".join([name] + flags)] = observe(command, folder, flags)
    if record:
        with open(DATA, "w") as out:
            out.write("{\n" + ",\n".join("  " + json.dumps(k) + ": " + json.dumps(v) for k, v in seen.items()) + "\n}\n")
        print("snapmaker-projects: recorded")
        return 0
    problems = []
    for call, expected in json.load(open(DATA)).items():
        got = seen.get(call, {})
        problems += [f"{call} {key}: {json.dumps(got.get(key))[:400]}" for key in expected if got.get(key) != expected[key]]
    print("snapmaker-projects: " + ("equal" if not problems else "DIFFERS " + "; ".join(problems)))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
