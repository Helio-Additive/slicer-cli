"""Record or check what the steps of a print tell on the way: the events of `--slice 1` but the engine's log, the exit status and
the warnings of result.json. The lines of the export, one for each layer, are left out.

Jobs, each a model with the calibration project's settings:
- `bridge-without-flow` (Bambu Studio): bridge_flow 0. The walls refuse it (PerimeterGenerator.cpp 862-903: Flow::mm3_per_mm()
  throws), so no line about the infill is told. With ZERO_WIDTH_THROWS=0 the infill refuses it, two lines later.
- `empty-layers` (OrcaSlicer): holes grown by 1 mm take whole layers of the Benchy away. The step psSkirtBrim collects the layers
  before the export does (Print.cpp 3745), and each of them tells the empty layers (GCode.cpp 2470-2486). The plate is refused
  (exit status 156), and result.json lists the warning about floating regions still (cli_result_json.cpp 311-318).
- `z-contouring` (OrcaSlicer): zaa_enabled. PrintObject::contour_z (PrintObject.cpp 873-917) tells every layer it has done.

Usage: step_events.py <program> [--engine bambu|orca] [--record]. A Rust program runs the jobs of both engines, a C++ program
(limited to one worker) records those of the engine named.
"""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[2]
PROJECT = ROOT / "tests/fixtures/calib_base.3mf"
FIXTURES = ROOT / "tests/rust-engine/fixtures"
VECTORS = Path(__file__).with_name("data") / "step_events.json"
CASES = {
    "bridge-without-flow": ("bambu", ["Cube_25.6.stl"], {"bridge_flow": "0"}),
    "empty-layers": ("orca", ["3DBenchy.stl"], {"xy_hole_compensation": "1"}),
    "z-contouring": ("orca", ["Cube_25.6.stl"], {"zaa_enabled": "1"}),
}


def slice_case(command, directory, models, changes):
    directory.mkdir()
    with ZipFile(PROJECT) as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    settings.update(changes)
    (directory / "settings.json").write_text(json.dumps(settings))
    names = [f"{at}.stl" for at in range(len(models))]
    for name, model in zip(names, models):
        shutil.copyfile(FIXTURES / model, directory / name)
    run = subprocess.run([*command, "--config", "settings.json", "--slice", "1", "--outputdir", "out", *names], cwd=directory,
                         capture_output=True, text=True, errors="replace", env=dict(os.environ, UNFINISHED_ENGINE="1"))
    events = [json.loads(line.split(" ", 1)[1]) for line in run.stdout.splitlines() if line.startswith("[[SLICER_EVENT]] ")]
    events = [json.dumps(event, sort_keys=True) for event in events if event.get("event") != "engine_log"
              and not event.get("message", "").startswith("Generating G-code: layer")]
    result = json.loads((directory / "out/result.json").read_text())
    return {"status": run.returncode, "events": events, "warnings": result.get("warnings")}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("program", type=Path)
    parser.add_argument("--engine", choices=["bambu", "orca"])
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    program = args.program.resolve()
    expected = json.loads(VECTORS.read_text()) if VECTORS.exists() else {}
    failed = False
    with tempfile.TemporaryDirectory() as tmp:
        for name, (engine, models, changes) in CASES.items():
            if args.engine not in (None, engine):
                continue
            command = [str(program)] if args.record else [str(program), "--engine", engine]
            actual = slice_case(command, Path(tmp) / name, models, changes)
            if args.record:
                expected[name] = actual
                continue
            differs = [key for key in actual if actual[key] != expected[name][key]]
            print(f"{name}: " + (f"FAIL: differs in {differs}" if differs else f"{len(actual['events'])} events as recorded"))
            failed = failed or bool(differs)
    if args.record:
        VECTORS.write_text(json.dumps(expected, indent=1, sort_keys=True) + "\n")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
