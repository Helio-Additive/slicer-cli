"""Check projects of Bambu Studio at the edge of what prints against slicer_cli.

The projects are made here (snapmaker_projects.write_project) with the settings of tests/fixtures/calib_base.3mf:

gap       an object with nothing between two of its layers. The walls of the first layer above are overhang all around,
          so the seam placer takes the points of all walls of the island (SeamPlacer.cpp 394-399); the slice mode then
          refuses the plate for the empty layers (GCode.cpp 1995-2030).
stealth   two filaments with the printer's silent mode on. The line of the estimated time is written once for each mode
          and counted once (GCodeProcessor.cpp 701-721), so what is inserted later goes in one line early.
copies    an object with three instances: a print object tells its steps once (PrintObject.cpp `m_print->set_status`),
          and the export tells every layer (GCode.cpp 3888).
supports  two instances with normal supports, which start without the ones of the instance before
          (PrintObject.cpp 1334).
flat      an object too flat for one layer: the slicing tells its steps and fails (PrintObjectSlice.cpp 1098-1148).
heights   variable layer heights, of one object beyond what the nozzle prints: those are taken back, with a warning of the
          slicing step (PrintObjectSlice.cpp 1099-1105).
painted   a colour-painted and a fuzzy-skin-painted object with an XY compensation and a filament that shrinks, which the
          slicing leaves out with warnings (PrintObjectSlice.cpp 2187-2233). The fuzzy skin is on the top only, as its walls
          are random.
wide...   an object wider than the bed over its edge: the refusal names the turn about Z that fits it at full size, and
          the flags that turn it when a run with them passes (src/cli_bed_fit.cpp): --rotate for one object with one part
          and one copy, --arrange 1 --allow-rotations when the arrangement places the whole plate. A long one fits with
          no turn.

Each call must give what a slicer_cli build limited to one worker gave (data/project_edge_cases.json): the exit status,
every G-code (SHA-256 and line count), the error lines, the events in their order, and the settings result.json says the
presets replaced, which name for a plate that fails only what it would have printed with (cli_plate_print.cpp 461-485).

Without the work it checks the test fails: SEAM_ISLAND_WITHOUT_OUTER_WALL=0, PROCESSOR_UNCOUNTED_LINES=0,
PROGRESS_OF_PRINT_OBJECTS=0, EXPORT_LAYER_STATUS=0, REPLACED_SETTINGS_OF_FAILED_PLATE=0, CLI_BED_FIT_ADVICE=0 or SLICING_STEP_WARNINGS=0.

Usage: python3 project_edge_cases.py <slicer_cli-rust>
       python3 project_edge_cases.py <slicer_cli> --record
"""
import hashlib
import json
import os
import subprocess
import sys
import tempfile
import zipfile

from pin_vectors import pin_vectors
from snapmaker_projects import ROOT, box, write_project

# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, project_edge_cases_pin_56a57d0.json from 56a57d0.
DATA = str(pin_vectors(os.path.join(ROOT, "tests/rust-engine/data/project_edge_cases.json")))
AS_SAVED = "--project-settings-as-saved"
SLICE = ["--slice", "1", "--outputdir", "out"]
CALLS = {
    "gap": [[AS_SAVED], SLICE],
    "stealth": [SLICE + [AS_SAVED]],
    "copies": [SLICE],
    "supports": [SLICE, SLICE + [AS_SAVED]],
    "flat": [SLICE],
    "heights": [SLICE],
    "painted": [SLICE + [AS_SAVED]],
    "wide": [SLICE],
    "wide-turned": [SLICE],
    "wide-parts": [SLICE],
    "wide-and-more": [SLICE],
    "long": [SLICE],
}


def projects():
    part, first, second = "normal_part", {"extruder": 1}, {"extruder": 2}
    middle = [(128, 128, 0.0)]
    variants = ["Direct Drive Standard", "Direct Drive High Flow"]
    two_filaments = {
        "silent_mode": "1", "filament_colour": ["#00AE42", "#E28C00"], "filament_map": ["1", "1"], "filament_type": ["PLA"] * 2,
        "filament_ids": ["GFA00"] * 2, "filament_settings_id": ["Bambu PLA Basic @BBL X1C"] * 2, "filament_diameter": ["1.75"] * 2,
        "filament_self_index": ["1", "1", "2", "2"], "filament_extruder_variant": variants * 2}
    supports = {"enable_support": "1", "support_type": "normal(auto)", "support_style": "default"}
    return {
        "gap": dict(objects=[{"parts": [(box(20, 20, 0, 2), part, first), (box(20, 20, 3, 5), part, first)], "at": middle}]),
        "stealth": dict(stale=two_filaments, objects=[
            {"parts": [(box(14, 20, 0, 4, -7), part, first), (box(14, 20, 0, 4, 7), part, second)], "at": middle}]),
        "copies": dict(objects=[{"parts": [(box(12, 12, 0, 2), part, first)],
                                 "at": [(100, 128, 0.0), (128, 128, 0.0), (156, 128, 0.0)]}]),
        "supports": dict(changed=supports, objects=[
            {"parts": [(box(8, 8, 0, 8), part, first), (box(24, 10, 8, 10), part, first)],
             "at": [(70, 70, 0.0), (190, 190, 0.0)]}]),
        "flat": dict(objects=[{"parts": [(box(20, 20, 0, 0.05), part, first)], "at": middle}]),
        "heights": dict(objects=[
            {"parts": [(box(12, 12, 0, 4), part, first)], "at": [(100, 128, 0.0)], "profile": [0, 0.2, 0.2, 0.2, 2, 0.12, 3, 0.28, 4, 0.28]},
            {"parts": [(box(12, 12, 0, 4), part, first)], "at": [(150, 128, 0.0)], "profile": [0, 0.2, 0.2, 0.2, 2, 0.5, 4, 0.5]}]),
        "painted": dict(stale={**two_filaments, "filament_shrink": ["98%", "100%"]}, objects=[
            {"parts": [(box(12, 12, 0, 4), part, first)], "at": [(100, 128, 0.0)], "settings": {"xy_contour_compensation": "0.1"},
             "paint": {(0, 4): ' paint_color="8"', (0, 5): ' paint_color="8"'}},
            {"parts": [(box(12, 12, 0, 4), part, first)], "at": [(150, 128, 0.0)], "settings": {"xy_hole_compensation": "0.1"},
             "paint": {(0, 2): ' paint_fuzzy_skin="4"', (0, 3): ' paint_fuzzy_skin="4"'}}]),
        "wide": dict(objects=[{"parts": [(box(290, 20, 0, 1), part, first)], "at": middle}]),
        "wide-turned": dict(objects=[{"parts": [(box(300, 16, 0, 1), part, first)], "at": [(120, 130, 0.123)]}]),
        "wide-parts": dict(objects=[
            {"parts": [(box(280, 20, 0, 1), part, first), (box(20, 20, 1, 2), part, first)], "at": middle}]),
        "wide-and-more": dict(objects=[
            {"parts": [(box(300, 20, 0, 1), part, first)], "at": middle},
            {"parts": [(box(90, 90, 0, 1), part, first)], "at": [(60, 60, 0.0), (190, 190, 0.0)]}]),
        "long": dict(objects=[{"parts": [(box(400, 20, 0, 1), part, first)], "at": middle}]),
    }


def observe(program, folder, flags):
    """One call and what it left: only what does not depend on the machine or the time."""
    os.makedirs(os.path.join(folder, "out"))
    output = [] if "--outputdir" in flags else ["--output", "out/model.gcode"]
    run = subprocess.run([program] + flags + output + ["model.3mf"], cwd=folder, capture_output=True, text=True,
                         errors="replace", env=dict(os.environ, TMPDIR=folder))
    seen = {"exit": run.returncode, "gcode": {}, "events": []}
    for name in sorted(os.listdir(os.path.join(folder, "out"))):
        if name.endswith(".gcode"):
            data = open(os.path.join(folder, "out", name), "rb").read()
            seen["gcode"][name] = [hashlib.sha256(data).hexdigest(), data.count(b"\n")]
    seen["errors"] = [line for line in run.stderr.splitlines() if line.startswith("Error:")]
    for line in run.stdout.splitlines():
        if "[[SLICER_EVENT]] " in line:
            event = json.loads(line.split("[[SLICER_EVENT]] ", 1)[1])
            if event.get("event") == "progress":
                seen["events"].append(f"{event['plate_percent']} {event['message']}")
            elif event.get("event") != "engine_log":
                seen["events"].append(f"{event.get('event')} {event.get('tag')}")
    result = os.path.join(folder, "out/result.json")
    if os.path.exists(result):
        result = json.load(open(result))
        seen["result"] = {key: result.get(key) for key in ("return_code", "error_string", "settings_replaced_by_presets")}
    return seen


def main():
    program = os.path.abspath(sys.argv[1])
    with zipfile.ZipFile(os.path.join(ROOT, "tests/fixtures/calib_base.3mf")) as base:
        settings = json.loads(base.read("Metadata/project_settings.config"))
    seen = {}
    with tempfile.TemporaryDirectory() as tmp:
        for name, project in projects().items():
            for flags in CALLS[name]:
                folder = os.path.join(tmp, f"{name}-{len(seen)}")
                os.makedirs(folder)
                write_project(os.path.join(folder, "model.3mf"), app="BambuStudio-02.05.01.52", settings=settings, **project)
                seen[" ".join([name] + flags)] = observe(program, folder, flags)
    if "--record" in sys.argv[2:]:
        with open(DATA, "w") as out:
            out.write("{\n" + ",\n".join("  " + json.dumps(k) + ": " + json.dumps(v) for k, v in seen.items()) + "\n}\n")
        print("project-edge-cases: recorded")
        return 0
    problems = []
    for call, expected in json.load(open(DATA)).items():
        got = seen.get(call, {})
        problems += [f"{call} {key}: {json.dumps(got.get(key))[:400]}" for key in expected if got.get(key) != expected[key]]
    print("project-edge-cases: " + ("equal" if not problems else "DIFFERS " + "; ".join(problems)))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
