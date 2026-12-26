"""Record or check an object with its own layer heights on a raft.

PrintObjectSlice.cpp 1099-1109 lays an object's layers on its slicing parameters
(PrintObject::update_layer_height_profile, PrintObject.cpp 3925-3968: the height
ranges of the object over the raft's parameters, Slicing.cpp create_from_config),
so the object starts on top of the raft, its first layer a regular one. The live
path laid only an object without height ranges on the raft (gate LIVE_RAFT_SLICE);
gate RAFT_OWN_LAYER_HEIGHTS lays the rest. Job: tests/fixtures/calib_base.3mf with
a height range from 3 to 6 mm (as scoped_geometry.py writes it) on two raft layers,
sliced with the project's own settings and `raft_layers` 2.
Case `walls-in-band`: the range changes the walls (the live 3MF path slices such an
object before the print's process); case `height-in-band`: the range changes the
layer height only, so the tree support of the raft runs with variable layer heights
(the Hybrid style). Compared: the exit status, the layers' Z_HEIGHT tags and the
SHA-256 of the whole G-code. Pass the CLI executable and --record to regenerate the
vectors from the pinned Bambu CLI (the recorded file was written by a build of it
limited to one worker).
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile
from zipfile import ZipFile

from pin_vectors import pin_vectors

ROOT = Path(__file__).resolve().parents[2]
# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, raft_own_layer_heights_pin_56a57d0.json from 56a57d0.
VECTORS = pin_vectors(Path(__file__).with_name("data") / "raft_own_layer_heights.json")
FIXTURE = ROOT / "tests/fixtures/calib_base.3mf"
CASES = {
    "walls-in-band": {"layer_height": "0.2", "wall_loops": "5"},
    "height-in-band": {"layer_height": "0.12"},
}
# Keys not compared: none. (R1036 left `height-in-band`'s gcode open; R1037 gate
# TREE_VARIABLE_LAYER_HEIGHTS_PIN sets PrintObject::has_variable_layer_heights as Print::validate
# does, Print.cpp 1519-1532, so the default tree style is Hybrid and the raft is the hybrid one.)
OPEN = {}


def make_project(path, options):
    with ZipFile(FIXTURE) as source, ZipFile(path, "w") as dest:
        for info in source.infolist():
            dest.writestr(info, source.read(info))
        body = "".join(f'<option opt_key="{key}">{value}</option>' for key, value in options.items())
        dest.writestr("Metadata/layer_config_ranges.xml",
                      f'<objects><object id="1"><range min_z="3" max_z="6">{body}</range></object></objects>')


def slice_case(binary, work, name, options):
    model, output = work / (name + ".3mf"), work / (name + ".gcode")
    make_project(model, options)
    # --project-settings-as-saved: the project's own settings are what this test is about; the plain call loads a
    # project over the presets the program ships and keeps only what the maker changed (docs/cli-reference.md).
    run = subprocess.run([str(binary), "--project-settings-as-saved", "--config", str(work / "settings.json"),
                          "-o", str(output), str(model)],
                         cwd=work, capture_output=True, text=True)
    if run.returncode or not output.exists():
        return {"status": run.returncode, "z_heights": [], "gcode": ""}
    lines = output.read_text().splitlines()
    return {"status": 0,
            "z_heights": [l.split(":", 1)[1].strip() for l in lines if l.startswith("; Z_HEIGHT:")],
            "gcode": hashlib.sha256(output.read_bytes()).hexdigest()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    actual = {}
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        with ZipFile(FIXTURE) as project:
            settings = json.loads(project.read("Metadata/project_settings.config"))
        settings["raft_layers"] = "2"
        (work / "settings.json").write_text(json.dumps(settings))
        for name, options in CASES.items():
            actual[name] = slice_case(args.binary.resolve(), work, name, options)
    if args.record:
        VECTORS.write_text(json.dumps(actual) + "\n")
        print({name: {k: v for k, v in case.items() if k != "z_heights"} for name, case in actual.items()})
        return
    expected = json.loads(VECTORS.read_text())
    bad = 0
    for name in CASES:
        got = {k: v for k, v in actual[name].items() if k not in OPEN.get(name, [])}
        want = {k: v for k, v in expected.get(name, {}).items() if k not in OPEN.get(name, [])}
        if got == want:
            print(name, "equal:", len(actual[name]["z_heights"]), "layers")
        else:
            got, want = actual[name], expected.get(name, {})
            first = next((i for i, (a, b) in enumerate(zip(got["z_heights"], want.get("z_heights", []))) if a != b), None)
            print(name, "DIFFERS: status", got["status"], "layers", len(got["z_heights"]), "of",
                  len(want.get("z_heights", [])), "first Z difference at layer", first,
                  "gcode equal" if got["gcode"] == want.get("gcode") else "gcode differs")
            bad = 1
    raise SystemExit(bad)


if __name__ == "__main__":
    main()
