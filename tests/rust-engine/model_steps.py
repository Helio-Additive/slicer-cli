"""What a run does with its models and plates before it slices, against the C++ programs.

The transforms, --arrange, --orient, --repetitions, --clone-objects, --skip-objects, --plate, the simplify flags, OrcaSlicer's
--ground-* flags, model files after a project, OBJ and AMF files, --load-assemble-list, --import-positions, --load-custom-gcodes,
the calibrations and the layout commands. data/model_steps.json has what slicer_cli, slicer_cli-orcaslicer and
slicer_cli-snapmaker gave: the exit status, the error lines, a hash of the events, of each G-code and of the layout document, and
result.json's code, sentence and objects.

Usage: python3 model_steps.py <slicer_cli-rust>
       python3 model_steps.py <folder with the three C++ programs> --record
"""
import hashlib
import json
import math
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import zipfile
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
EXPECTED = os.path.join(ROOT, "tests/rust-engine/data/model_steps.json")
ENGINES = {"bambu": ("slicer_cli", "calib_base.3mf"), "orca": ("slicer_cli-orcaslicer", "calib_base_orca.3mf"), "snapmaker": ("slicer_cli-snapmaker", "calib_base_snapmaker.3mf")}
NAMED = "00000002-b1ec-4553-aec9-835e5b724bb4"
SET, SLICE, EVERY = ["--config", "settings.json"], ["--slice", "1", "--outputdir", "out"], ["--slice", "0", "--outputdir", "out"]
FILE = SET + ["-o", "out/a.gcode"]
KEEP = ["painted.3mf"] + SLICE + ["--simplify-ratio", "70", "--simplify-keep-paint"]
CALLS = {
    "scale-rotate": FILE + ["--scale", "1.5", "--rotate", "30", "wedge.stl"],
    "rotate-order": SET + SLICE + ["--rotate-x", "90", "--rotate-y", "20", "--ensure-on-bed", "wedge.stl"],
    "scale-zero": SET + SLICE + ["--scale", "0", "wedge.stl"],
    "convert-unit": SET + SLICE + ["--convert-unit", "small.stl"],
    "orient": SET + SLICE + ["--orient", "1", "wedge.stl"],
    "assemble": SET + SLICE + ["--assemble", "wedge.stl", "block.stl"],
    "arrange-off": SET + SLICE + ["--arrange", "0", "wedge.stl", "block.stl"],
    "arrange-turned": SET + SLICE + ["--arrange", "1", "--allow-rotations", "wedge.stl", "block.stl", "ball.stl"],
    "arrange-without-slice": FILE + ["--arrange", "1", "wedge.stl"],
    "timelapse-cali": SET + SLICE + ["--arrange", "1", "--enable-timelapse", "--avoid-extrusion-cali-region", "wedge.stl", "block.stl"],
    "repetitions": SET + SLICE + ["--repetitions", "3", "wedge.stl"],
    "repetitions-every-plate": ["project.3mf"] + EVERY + ["--repetitions", "2"],
    "clone-objects": SET + SLICE + ["--clone-objects", "2,1", "wedge.stl", "block.stl"],
    "skip-unknown": ["project.3mf"] + SLICE + ["--skip-objects", "9999"],
    "plate": ["project.3mf", "-o", "out/a.gcode", "--plate", "1"],
    "plate-and-slice": ["project.3mf"] + SLICE + ["--plate", "1"],
    "simplify-ratio": SET + SLICE + ["--simplify-ratio", "60", "ball.stl"],
    "simplify-count": FILE + ["--simplify-triangles", "80", "ball.stl"],
    "simplify-level": SET + SLICE + ["--simplify", "low", "ball.stl", "wedge.stl"],
    "simplify-two-ways": SET + SLICE + ["--simplify", "low", "--simplify-ratio", "5", "ball.stl"],
    "simplify-unknown-object": SET + SLICE + ["--simplify", "low", "--simplify-objects", "77", "ball.stl"],
    "obj": SET + SLICE + ["wedge.obj"],
    "amf": FILE + ["wedge.amf"],
    "project-transformed": ["project.3mf"] + SLICE + ["--rotate", "45"],
    "project-and-model": ["project.3mf", "wedge.stl"] + SLICE,
    "assemble-list": SET + EVERY + ["--load-assemble-list", "list.json"],
    "assemble-list-placed": SET + ["--slice", "2", "--outputdir", "out", "--load-assemble-list", "placed.json"],
    "assemble-list-without-slice": FILE + ["--load-assemble-list", "list.json"],
    "assemble-list-missing-part": SET + EVERY + ["--load-assemble-list", "missing.json"],
    "custom-gcodes": FILE + ["--load-custom-gcodes", "gcodes.json", "block.stl"],
    "temp-tower": FILE + ["--calib-mode", "temp_tower", "--calib-start", "230", "--calib-end", "210", "--calib-step", "5", "block.stl"],
    "pressure-line": SET + SLICE + ["--calib-mode", "pressure_advance_line", "--calib-no-numbers", "block.stl"],
    "pressure-pattern": ["project.3mf"] + SLICE + ["--calib-mode", "pressure_advance_pattern"],
    "pressure-pattern-stl": FILE + ["--calib-mode", "pressure_advance_pattern", "block.stl"],
    "calibration-unknown": SET + SLICE + ["--calib-mode", "nothing", "block.stl"],
    "layout": ["--layout", "arrange.json"],
    "layout-without-objects": ["--layout", "layout.json"],
    "layout-plan": ["--layout-plan", "layout.json"],
    "layout-both": ["--layout-plan", "--layout", "layout.json"],
    "layout-slice": ["--layout", "layout.json"] + SLICE,
    "layout-capabilities": ["layout", "capabilities", "--json"],
    "no-model": SET + SLICE,
}
OF_ENGINE = {
    "bambu": {"import-positions": ["named.3mf"] + EVERY + ["--import-positions", "positions.json"], "import-positions-missing": ["project.3mf"] + EVERY + ["--import-positions", "no.json"],
              "simplify-painted": KEEP},
    "orca": {
        "ground-largest-face": FILE + ["--rotate-x", "20", "--ground-largest-face", "wedge.stl"], "ground-face-normal": SET + SLICE + ["--ground-face-normal", "0,-1,0", "wedge.stl"],
        "ground-face-wrong": SET + SLICE + ["--ground-face-normal", "x", "wedge.stl"], "align-to-y-axis": SET + SLICE + ["--arrange", "1", "--align-to-y-axis", "wedge.stl", "block.stl"],
        "simplify-painted": KEEP,
    },
    "snapmaker": {"simplify-keep-paint": SET + SLICE + ["--simplify", "low", "--simplify-keep-paint", "ball.stl"]},
}


def prism(outline, height):
    """The triangles of an upright prism over a convex outline."""
    low, high = [(x, y, 0.0) for x, y in outline], [(x, y, height) for x, y in outline]
    faces = []
    for i in range(1, len(outline) - 1):
        faces += [(low[0], low[i + 1], low[i]), (high[0], high[i], high[i + 1])]
    for i in range(len(outline)):
        k = (i + 1) % len(outline)
        faces += [(low[i], low[k], high[k]), (low[i], high[k], high[i])]
    return faces


def ball(radius, rows, columns):
    at = lambda row, column: tuple(round(v, 4) for v in (
        radius * math.sin(math.pi * row / rows) * math.cos(2 * math.pi * (column % columns) / columns),
        radius * math.sin(math.pi * row / rows) * math.sin(2 * math.pi * (column % columns) / columns), radius - radius * math.cos(math.pi * row / rows)))
    faces = []
    for row in range(rows):
        for column in range(columns):
            a, b, c, d = at(row, column), at(row, column + 1), at(row + 1, column + 1), at(row + 1, column)
            faces += ([] if row == 0 else [(a, c, b)] if row < rows - 1 else [(a, d, b)]) + ([(a, d, c)] if row < rows - 1 else [])
    return faces


def write_models(folder):
    wedge = prism([(0, 0), (30, 0), (0, 18)], 12.0)
    for name, faces in {"wedge": wedge, "block": prism([(0, 0), (16, 0), (16, 22), (0, 22)], 6.0), "small": prism([(0, 0), (1, 0), (1, 0.8), (0, 0.8)], 0.5), "ball": ball(9.0, 12, 20)}.items():
        with open(os.path.join(folder, name + ".stl"), "wb") as out:
            out.write(b"\0" * 80 + struct.pack("<I", len(faces)))
            for face in faces:
                out.write(struct.pack("<12fH", 0, 0, 0, *(v for corner in face for v in corner), 0))
    corners = sorted({corner for face in wedge for corner in face})
    number = {corner: i for i, corner in enumerate(corners)}
    with open(os.path.join(folder, "wedge.obj"), "w") as out:
        out.writelines("v %g %g %g\n" % corner for corner in corners)
        out.writelines("f %d %d %d\n" % tuple(number[corner] + 1 for corner in face) for face in wedge)
    with open(os.path.join(folder, "wedge.amf"), "w") as out:
        out.write('<?xml version="1.0"?>\n<amf unit="millimeter"><object id="0"><mesh><vertices>')
        out.writelines("<vertex><coordinates><x>%g</x><y>%g</y><z>%g</z></coordinates></vertex>" % corner for corner in corners)
        out.write("</vertices><volume>")
        out.writelines("<triangle><v1>%d</v1><v2>%d</v2><v3>%d</v3></triangle>" % tuple(number[corner] for corner in face) for face in wedge)
        out.write("</volume></mesh></object></amf>\n")


def painted_ball(bottom):
    """The ball as a 3MF mesh that starts at the height `bottom`: seams painted on one side and supports on the lower half."""
    faces = ball(9.0, 12, 20)
    corners = sorted({corner for face in faces for corner in face})
    number = {corner: i for i, corner in enumerate(corners)}
    lines = ['<vertex x="%g" y="%g" z="%.7g"/>' % (corner[0], corner[1], corner[2] + bottom) for corner in corners] + ["</vertices><triangles>"]
    for face in faces:
        x, z = (sum(corner[axis] for corner in face) / 3 for axis in (0, 2))
        paint = (' paint_seam="%s"' % ("4" if x > 4 else "48083") if x > 0 else "") + (' paint_supports="4"' if z < 6 else "")
        lines.append('<triangle v1="%d" v2="%d" v3="%d"%s/>' % (*(number[corner] for corner in face), paint))
    return "<mesh><vertices>" + "".join(lines) + "</triangles></mesh>"


def write_inputs(folder, engine, project):
    write_models(folder)
    source = os.path.join(ROOT, "tests/fixtures", project)
    shutil.copyfile(source, os.path.join(folder, "project.3mf"))
    with zipfile.ZipFile(source) as archive:
        settings = archive.read("Metadata/project_settings.config")
        # The positions file names an object by the id its build item has.
        with zipfile.ZipFile(os.path.join(folder, "named.3mf"), "w", zipfile.ZIP_DEFLATED) as named:
            for name in archive.namelist():
                content = archive.read(name)
                if name == "3D/3dmodel.model" and b"p:UUID" not in content:
                    content = content.replace(b"<model ", b'<model xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06" ', 1)
                    content = content.replace(b"<item ", b'<item p:UUID="' + NAMED.encode() + b'" ', 1)
                named.writestr(name, content)
        with zipfile.ZipFile(os.path.join(folder, "painted.3mf"), "w", zipfile.ZIP_DEFLATED) as painted:
            for name in archive.namelist():
                content = archive.read(name)
                heights = [float(z) for z in re.findall(rb'<vertex [^>]*z="([^"]*)"', content)] if name.endswith(".model") else []
                if heights:
                    content = re.sub(rb"<mesh>.*?</mesh>", painted_ball(min(heights)).encode(), content, flags=re.S)
                painted.writestr(name, content)
    with open(os.path.join(folder, "settings.json"), "wb") as out:
        out.write(settings)
    part = lambda path, count, **more: {"path": path, "count": count, "filaments": [1], **more}
    documents = {
        "list": {"plates": [{"plate_name": "first", "need_arrange": True, "objects": [part("wedge.stl", 1), part("block.stl", 2)]},
                            {"plate_name": "second", "need_arrange": True, "objects": [part("ball.stl", 1)], "plate_params": {"layer_height": "0.24", "wall_loops": "4"}}]},
        "placed": {"plates": [{"plate_name": "placed", "need_arrange": False, "objects": [part("block.stl", 2, pos_x=[60, 110], pos_y=[60, 100], pos_z=[0])]}]},
        "missing": {"plates": [{"plate_name": "p", "need_arrange": True, "objects": [part("nothing.stl", 1)]}]},
        "gcodes": {"mode": "SingleExtruder", "gcodes": [{"print_z": 2.0, "type": "Custom", "extruder": 1, "color": "", "extra": "; hello\nG4 P1"}, {"print_z": 3.0, "type": "PausePrint", "extruder": 1, "color": "", "extra": "M400 U1"}]},
        "positions": {"type": "bbs_arrange_config", "plate_count": 1, "plates": [{"plate_index": 0, "objects": [{"uuid": NAMED, "instances": [
            {"instance_index": 0, "position_x": 88.5, "position_y": 83.75, "rotation_z": 0.6, "arrange_order": 0, "printable": True}]}], "prime_tower": {"enabled": False, "position_x": 40.0, "position_y": 130.0}}]},
        "machine": {"type": "machine", "name": "Test printer", "from": "system", "instantiation": "true", "printable_area": ["0x0", "200x0", "200x180", "0x180"], "printable_height": "200", "nozzle_diameter": ["0.4"],
                    "extruder_clearance_radius": "40", "extruder_clearance_max_radius": "40", "extruder_clearance_height_to_rod": "30", "extruder_clearance_height_to_lid": "90"},
        "arrange": {"profilesDir": ".", "profiles": {"machine": "machine.json"}, "spacingMm": 6, "objects": [{"stl": "wedge.stl"}, {"stl": "block.stl"}, {"stl": "ball.stl"}]},
        "layout": {"schemaVersion": 1, "engine": engine, "profilesDir": ".", "profiles": {"machine": "machine.json"}, "models": [
            {"id": "a", "path": "wedge.stl"}, {"id": "b", "path": "block.stl"}, {"id": "c", "path": "ball.stl"}]},
    }
    for name, document in documents.items():
        with open(os.path.join(folder, name + ".json"), "w") as out:
            json.dump(document, out)


def digest(lines):
    return hashlib.sha256("\n".join(lines).encode()).hexdigest()[:16]


def observe(command, engine, project, words):
    with tempfile.TemporaryDirectory() as folder:
        folder = os.path.realpath(folder)
        os.makedirs(os.path.join(folder, "out"))
        os.makedirs(os.path.join(folder, "tmp"))
        write_inputs(folder, engine, project)
        done = subprocess.run(command + words, cwd=folder, capture_output=True, text=True, errors="replace", stdin=subprocess.DEVNULL, env=dict(os.environ, UNFINISHED_ENGINE="1", TMPDIR=os.path.join(folder, "tmp")))
        plain = lambda text: text.replace(folder, "FOLDER")
        seen = {"exit": done.returncode, "errors": [plain(line) for line in done.stderr.splitlines() if line.startswith("Error:")], "events": [], "files": {}}
        events, rest = [], []
        for line in done.stdout.splitlines():
            if line.startswith("[[SLICER_EVENT]] "):
                event = json.loads(line.split(" ", 1)[1])
                if event["event"] not in ("engine_log", "progress"):
                    seen["events"].append(event.get("tag") or event["event"])
                    events.append(json.dumps({key: value for key, value in event.items() if "time" not in key}, sort_keys=True))
            else:
                rest.append(line)
        seen["events"].append(digest([plain(line) for line in events]))
        if "layout" in " ".join(words) and "{" in "".join(rest):
            text = "\n".join(rest)
            document = json.loads(text[text.index("{"):])
            seen["document"] = {key: value for key, value in document.items() if not re.search("engine|time|version|revision|commit", key, re.I)}
        for name in sorted(os.listdir(os.path.join(folder, "out"))):
            content = open(os.path.join(folder, "out", name), encoding="utf-8", errors="replace").read()
            if name == "result.json":
                result = json.loads(content)
                plates = [[plate.get("id"), plate.get("triangle_count"), digest([json.dumps(plate.get("objects"), sort_keys=True)])] for plate in result.get("sliced_plates", [])]
                seen["files"][name] = [result["return_code"], plain(result["error_string"]), plates]
            else:
                lines = [line for line in content.split("\n") if not line.startswith("; generated by ")]
                seen["files"][name] = [digest(lines), len(lines)]
        return seen


def main():
    record = "--record" in sys.argv[2:]
    given = os.path.abspath(sys.argv[1])
    jobs = []
    for engine, (program, project) in ENGINES.items():
        command = [os.path.join(given, program)] if record else [given, "--engine", engine]
        jobs += [(f"{engine} {name}", command, engine, project, words) for name, words in {**CALLS, **OF_ENGINE[engine]}.items()]
    with ThreadPoolExecutor(3) as pool:
        seen = dict(zip([job[0] for job in jobs], pool.map(lambda job: observe(*job[1:]), jobs)))
    if record:
        with open(EXPECTED, "w") as out:
            out.write("{\n" + ",\n".join("  " + json.dumps(name) + ": " + json.dumps(value) for name, value in seen.items()) + "\n}\n")
        print("model-steps: recorded")
        return 0
    expected = json.load(open(EXPECTED))
    problems = [f"{name} {key}: {json.dumps(seen[name].get(key))[:500]}, the C++ {json.dumps(expected[name][key])[:500]}"
                for name in expected for key in expected[name] if seen[name].get(key) != expected[name][key]]
    print(f"model-steps: {len(expected)} calls equal" if not problems else "model-steps: DIFFERS\n" + "\n".join(problems))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
