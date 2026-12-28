"""What a run of slicer_cli-rust writes beside its G-code and result.json, against the three C++ programs.

The exported project (--export-3mf) member by member with its plate pictures, the object STL files (--export-stl, --export-stls),
the slicing data (--export-slicedata, --load-slicedata), the statistics of the OrcaSlicer engine (--export-statistics), what goes
into the project (--makerlab-*, --metadata-*, --min-save), the pictures a project comes with, what the steps of a run on its models
and plates leave in these files (the transforms, --arrange, --orient, --repetitions, --clone-objects, --skip-objects,
--load-assemble-list, model files after a project, the calibrations), and the calls that are refused: src/cli_slice_export.cpp,
cli_plate_report.cpp, cli_plate_pictures.cpp and the export steps of cli_run_steps.cpp and cli_plate_print.cpp.

data/run_outputs.json.gz holds what slicer_cli, slicer_cli-orcaslicer and slicer_cli-snapmaker gave for the projects of tests/fixtures:
the exit status, the error lines, the events, result.json without its times, and the hash of every file and of every member. A
picture is kept as the mean colours of 16 x 16 fields, which another graphics driver meets within a few steps. On a system
without OpenGL the pictures are not compared.

Usage: python3 run_outputs.py <slicer_cli-rust>
       python3 run_outputs.py <folder with the three C++ programs and their resources> --record
"""
import gzip
import hashlib
import json
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import zipfile
import zlib
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
EXPECTED = os.path.join(ROOT, "tests/rust-engine/data/run_outputs.json.gz")
PROGRAMS = {"bambu": "slicer_cli", "orca": "slicer_cli-orcaslicer", "snapmaker": "slicer_cli-snapmaker"}
PROJECTS = {"bambu": "calib_base.3mf", "orca": "calib_base_orca.3mf", "snapmaker": "calib_base_snapmaker.3mf"}
FIELDS = 16
# A step of a colour, of 255, that the mean of a field may differ by.
NEAR = 4

SLICE = ["--slice", "1", "--outputdir", "out"]
PROJECT = [*SLICE, "--export-3mf", "p.3mf"]
CUSTOM_GCODES = """<?xml version="1.0" encoding="utf-8"?>
<custom_gcodes_per_layer>
<plate>
<plate_info id="1"/>
<layer top_z="4" type="4" extruder="1" color="" extra="M117 between" gcode="M117 between"/>
<layer top_z="8" type="1" extruder="1" color="" extra="Look here" gcode="M400 U1"/>
<mode value="SingleExtruder"/>
</plate>
</custom_gcodes_per_layer>"""
ASSEMBLY = {"plates": [{"plate_name": "First & <plate>", "need_arrange": True, "objects": [{"path": "cube.stl", "count": 2, "filaments": [1]}]},
                      {"plate_name": "", "need_arrange": True, "objects": [{"path": "cube.stl", "count": 1, "filaments": [1]}]}]}
FILE, PLAIN = ["cube.stl", "--config", "settings.json"], [*PROJECT, "--no-plate-pictures"]
LIST = ["--load-assemble-list", "list.json", "--config", "settings.json"]
# A project of two plates, which the next run opens.
PLATES = [*LIST, "--slice", "0", "--outputdir", "out", "--export-3mf", "p.3mf"]
AGAIN = ["--outputdir", "again", "--export-3mf", "p.3mf"]
CALLS = {
    "project": [["base.3mf", *PROJECT]],
    "no-pictures": [["base.3mf", *PROJECT, "--no-plate-pictures"]],
    "model-file": [["cube.stl", "--config", "settings.json", *PROJECT]],
    "metadata": [["base.3mf", *PROJECT, "--no-plate-pictures", "--makerlab-name=Maker", "--makerlab-version=1.2", "--metadata-name=A;B", "--metadata-value=x y;<z>&"]],
    # The pictures the project comes with are kept, whatever a plate lacks is drawn.
    "pictures-kept": [["base.3mf", *PROJECT], ["out/p.3mf", "--slice", "1", "--outputdir", "again", "--export-3mf", "p.3mf"]],
    "stl": [["base.3mf", "--export-stl", "--outputdir", "out"]],
    "stls-after-the-slice": [["base.3mf", *SLICE, "--export-stls", "parts"]],
    "stl-and-project": [["base.3mf", *PROJECT, "--no-plate-pictures", "--export-stl"]],
    "skip-modified-gcodes": [["custom.3mf", *PROJECT, "--no-plate-pictures", "--skip-modified-gcodes"]],
    "custom-gcodes": [["custom.3mf", *PROJECT, "--no-plate-pictures"]],
    "slicing-data": [["base.3mf", *SLICE, "--export-slicedata", "data"], ["base.3mf", "--slice", "1", "--outputdir", "again", "--load-slicedata", "data"]],
    "slicing-data-both-ways": [["base.3mf", *SLICE, "--export-slicedata", "data", "--load-slicedata", "data"]],
    "no-slicing-data": [["base.3mf", *SLICE, "--load-slicedata", "nowhere"]],
    "one-file-twice": [["base.3mf", *SLICE, "--export-3mf", "plate_1.gcode"]],
    # What the steps of a run leave in its files.
    "arranged": [["cube.stl", *FILE, *PROJECT, "--arrange", "1", "--export-stls", "parts"]],
    "turned": [["cube.stl", *FILE, *PLAIN, "--rotate", "30", "--scale", "0.7", "--export-stl", "--export-slicedata", "data"]],
    "oriented": [[*FILE, *PLAIN, "--rotate-x", "20", "--orient", "1"]],
    "repeated": [[*FILE, *PLAIN, "--repetitions", "3", "--export-stls", "parts", "--export-slicedata", "data"]],
    "cloned": [["cube.stl", *FILE, *PLAIN, "--clone-objects", "2,1"]],
    "simplified": [["base.3mf", *PROJECT, "--simplify-ratio", "50"]],
    "model-after-the-project": [["base.3mf", "cube.stl", *PLAIN, "--export-stls", "parts"]],
    "plates-as-they-were": [PLATES, ["out/p.3mf", "--slice", "0", *AGAIN, "--rotate", "360", "--scale", "1", "--orient", "0"]],
    "plates-turned": [PLATES, ["out/p.3mf", "--slice", "0", *AGAIN, "--rotate", "45"]],
    "plates-arranged": [PLATES, ["out/p.3mf", "--slice", "0", *AGAIN, "--arrange", "1"]],
    "one-plate-turned": [PLATES, ["out/p.3mf", "--slice", "2", *AGAIN, "--rotate", "45"]],
    "object-skipped": [PLATES, ["out/p.3mf", "--slice", "0", *AGAIN, "--skip-objects", "FIRST_ID", "--export-stl"]],
    "temperature-tower": [[*FILE, *PLAIN, "--calib-mode", "temp_tower", "--calib-start", "230", "--calib-end", "210", "--calib-step", "5"]],
    "pressure-pattern": [["base.3mf", *PLAIN, "--calib-mode", "pressure_advance_pattern", "--export-stl", "--export-slicedata", "data"]],
    "pressure-pattern-clash": [["base.3mf", *SLICE, "--calib-mode", "pressure_advance_pattern", "--export-3mf", "plate_1.gcode"]],
    "slicing-data-arranged": [[*FILE, *SLICE, "--export-slicedata", "data"], [*FILE, "--slice", "1", "--outputdir", "again", "--load-slicedata", "data", "--arrange", "1"]],
    "slicing-data-repeated": [[*FILE, *SLICE, "--export-slicedata", "data"], [*FILE, "--slice", "1", "--outputdir", "again", "--load-slicedata", "data", "--repetitions", "2"]],
    "without-models": [PLATES, ["out/p.3mf", "--slice", "0", *AGAIN, "--min-save"]],
    "stls-of-arranged": [["cube.stl", *FILE, "--arrange", "1", "--rotate", "20", "--export-stls", "parts", "--outputdir", "out"]],
    "stls-of-clones": [["base.3mf", "--clone-objects", "3", "--export-stls", "parts", "--outputdir", "out"]],
    "stls-of-repeated": [[*FILE, "--repetitions", "2", "--export-stls", "parts", "--outputdir", "out"]],
    "failed-step-and-one-file-twice": [["base.3mf", *SLICE, "--scale", "0", "--export-3mf", "plate_1.gcode"]],
    "assembled-and-one-file-twice": [[*LIST, "--slice", "0", "--outputdir", "out", "--export-3mf", "plate_2.gcode"]],
    "folder-that-is-not-there": [["base.3mf", *SLICE, "--no-plate-pictures", "--export-3mf", "no/such/p.3mf"]],
}
ONLY = {
    "bambu": {"no-useless-pick": [["base.3mf", *PROJECT, "--skip-useless-pick"]]},
    "orca": {"statistics": [["base.3mf", *SLICE, "--export-statistics"]],
             "statistics-repeated": [[*FILE, *SLICE, "--export-statistics", "--repetitions", "2"]]},
    "snapmaker": {},
}


def picture(data):
    """The size of an RGBA PNG and the mean colours of its fields."""
    width, height = struct.unpack(">II", data[16:24])
    at, packed = 8, b""
    while at < len(data):
        size = struct.unpack(">I", data[at:at + 4])[0]
        if data[at + 4:at + 8] == b"IDAT":
            packed += data[at + 8:at + 8 + size]
        at += 12 + size
    rows, stride = zlib.decompress(packed), width * 4 + 1
    means = []
    for y in range(FIELDS):
        lines = [rows[line * stride + 1:(line + 1) * stride] for line in range(y * height // FIELDS, (y + 1) * height // FIELDS)]
        for x in range(FIELDS):
            first, last = x * width // FIELDS * 4, (x + 1) * width // FIELDS * 4
            for part in range(4):
                values = [sum(line[first + part:last:4]) for line in lines]
                means.append(round(sum(values) / (len(lines) * (last - first) / 4)))
    return [width, height, means]


def fingerprint(name, data):
    if name.endswith(".png"):
        return picture(data)
    if name.endswith(".md5"):
        return "of the G-code"
    if not name.endswith((".stl", ".3mf")):
        text = data.decode(errors="replace")
        text = re.sub(r'(?i)(uuid)="[0-9a-f-]{36}"', r'\1=""', text)
        text = re.sub(r'(<metadata name="(?:Creation|Modification)Date">)[^<]*', r"\1", text)
        text = re.sub(r"(slicer_cli_\w+-)\w{6,}", r"\1", text)
        if name.endswith("model_settings.config"):
            # The C++ writes the objects in the order of their addresses.
            objects = r"(?:  <object .*?</object>\n)+"
            text = re.sub(objects, lambda found: "".join(sorted(re.findall(r"  <object .*?</object>\n", found[0], re.S))), text, count=1, flags=re.S)
        if name.endswith("custom_gcode_per_layer.xml"):
            # A pressure advance pattern states no extruder, and the C++ writes what the memory held.
            text = re.sub(r'(type="4" extruder)="\d+"', r"\1", text)
        data = "\n".join(line for line in text.splitlines() if not line.startswith("; generated by")).encode()
    return hashlib.sha256(data).hexdigest()[:16]


def without_times(value):
    if isinstance(value, dict):
        kept = {key: item for key, item in value.items() if not re.search(r"time.*ms|_ms$|^(prepare|export|sliced)_time|^seconds$|^renderer$", key)}
        return {key: without_times(item) for key, item in kept.items()}
    return [without_times(item) for item in value] if isinstance(value, list) else value


def observe(command, engine, runs):
    seen = []
    with tempfile.TemporaryDirectory() as made:
        folder = os.path.realpath(made)
        temporary = os.path.join(folder, "tmp")
        os.makedirs(temporary)
        project = os.path.join(ROOT, "tests/fixtures", PROJECTS[engine])
        shutil.copyfile(project, os.path.join(folder, "base.3mf"))
        shutil.copyfile(os.path.join(ROOT, "tests/rust-engine/fixtures/Cube_25.6.stl"), os.path.join(folder, "cube.stl"))
        with zipfile.ZipFile(project) as archive, open(os.path.join(folder, "settings.json"), "wb") as out:
            out.write(archive.read("Metadata/project_settings.config"))
        with zipfile.ZipFile(project) as archive, zipfile.ZipFile(os.path.join(folder, "custom.3mf"), "w", zipfile.ZIP_DEFLATED) as out:
            for name in archive.namelist():
                out.writestr(name, archive.read(name))
            out.writestr("Metadata/custom_gcode_per_layer.xml", CUSTOM_GCODES)
        with open(os.path.join(folder, "list.json"), "w") as out:
            json.dump(ASSEMBLY, out)
        before = set(files_of(folder))
        for words in runs:
            if "FIRST_ID" in words:
                with zipfile.ZipFile(os.path.join(folder, words[0])) as archive:
                    first = re.search(rb'key="identify_id" value="(\d+)"', archive.read("Metadata/model_settings.config"))[1].decode()
                words = [first if word == "FIRST_ID" else word for word in words]
            done = subprocess.run(command + words, cwd=folder, capture_output=True, stdin=subprocess.DEVNULL,
                                  env=dict(os.environ, UNFINISHED_ENGINE="1", TMPDIR=temporary))
            clean = lambda text: re.sub(r"(slicer_cli_\w+-)\w{6,}", r"\1", text.replace(temporary, "TMP").replace(folder, "FOLDER"))
            events = [json.loads(line.split("[[SLICER_EVENT]]", 1)[1]) for line in done.stdout.decode(errors="replace").splitlines() if "[[SLICER_EVENT]]" in line]
            events = [json.loads(clean(json.dumps(without_times(event)))) for event in events if event.get("event") in ("export", "export_note", "exported_3mf", "model_loaded", "output_error", "progress") and event.get("percent") in (None, 94, 97, 100)]
            errors = [clean(line) for line in done.stderr.decode(errors="replace").splitlines() if line.startswith("Error")]
            seen.append({"exit": done.returncode, "errors": errors, "events": events, "files": {}})
        for path in files_of(folder):
            if path in before or path.startswith("tmp" + os.sep):
                continue
            name = path.replace(os.sep, "/")
            with open(os.path.join(folder, path), "rb") as opened:
                data = opened.read()
            if name.endswith("result.json"):
                seen[-1]["files"][name] = json.loads(clean(json.dumps(without_times(json.loads(data)))))
            elif data[:4] == b"PK\x03\x04":
                with zipfile.ZipFile(os.path.join(folder, path)) as archive:
                    seen[-1]["files"][name] = [[member, fingerprint(member, archive.read(member).replace(temporary.encode(), b"TMP"))] for member in archive.namelist()]
            else:
                seen[-1]["files"][name] = fingerprint(name, data)
    return seen


def files_of(folder):
    return sorted(os.path.relpath(os.path.join(path, name), folder) for path, _, names in os.walk(folder) for name in names)


def differences(where, want, got):
    """The places where the answers part, a picture's colours by more than a graphics driver's own."""
    if isinstance(want, dict) and isinstance(got, dict):
        return [found for key in sorted({*want, *got}) for found in differences(f"{where} {key}", want.get(key), got.get(key))]
    if isinstance(want, list) and isinstance(got, list) and len(want) == len(got):
        if want and all(isinstance(value, int) for value in want + got) and len(want) == FIELDS * FIELDS * 4:
            far = max(abs(a - b) for a, b in zip(want, got))
            return [f"{where}: colours differ by {far}"] if far > NEAR else []
        return [found for index, (a, b) in enumerate(zip(want, got)) for found in differences(f"{where}[{a[0] if isinstance(a, list) and a else index}]", a, b)]
    return [] if want == got else [f"{where}: {json.dumps(got)[:200]} instead of {json.dumps(want)[:200]}"]


def answers(command, engine, names=None):
    calls = {**CALLS, **ONLY[engine]}
    names = names or list(calls)
    with ThreadPoolExecutor(3) as pool:
        return dict(zip(names, pool.map(lambda name: observe(command, engine, calls[name]), names)))


def main():
    program = os.path.abspath(sys.argv[1])
    if "--record" in sys.argv[2:]:
        recorded = {engine: answers([os.path.join(program, name)], engine) for engine, name in PROGRAMS.items()}
        with open(EXPECTED, "wb") as out, gzip.GzipFile(filename="", mode="wb", fileobj=out, mtime=0) as packed:
            packed.write(json.dumps(recorded, separators=(",", ":")).encode())
        print("run-outputs: recorded", {engine: len(recorded[engine]) for engine in recorded})
        return 0
    expected, problems, without_opengl = json.loads(gzip.open(EXPECTED).read()), [], False
    for engine, want in expected.items():
        for name, got in answers([program, "--engine", engine], engine, list(want)).items():
            if any(event.get("tag") == "PlatePicturesNotDrawn" for run in got for event in run["events"]):
                without_opengl = True
                continue
            problems += differences(f"{engine} {name}", want[name], got)
    note = " (no OpenGL here: the calls that draw pictures were not compared)" if without_opengl else ""
    print("run-outputs: " + ("equal" if not problems else "DIFFERS\n  " + "\n  ".join(problems[:40])) + note)
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
