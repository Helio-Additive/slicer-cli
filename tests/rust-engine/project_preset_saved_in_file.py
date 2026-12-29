"""Check a Bambu Studio project whose filament preset is saved in the file against slicer_cli.

A project can name a filament preset that no program ships: the maker's own, saved in the file with the name of the
system preset it inherits (`inherits_group`). slicer_cli loads such a project over the presets it ships all the same
(cli_load_project_archive.cpp 250-383), and from `config = std::move(rebased)` (373) the run's configuration is the
one built from the presets: the two bed temperatures the command line lays under every file's settings
(cli_load_slice_inputs.cpp 1247 `set_default_config`, cli_filament_config.cpp 281-290) went with the configuration it
replaced, and the lookup of the three preset names that follows (1017-1049) does not find the filament's and adds
nothing. The settings block of the G-code then has no `bed_temperature` line. With `--project-settings-as-saved` the
file's settings stay on the command line's defaults and the block states both, with the temperatures of the plate in
use (cli_plate_print.cpp 355-376).

The project is made here from tests/fixtures/calib_base.3mf: its filament preset gets a name of its own and is
saved in the file (`Metadata/filament_settings_1.config`), and the preset it had becomes the one it inherits. Both calls must give what a slicer_cli build limited to one worker gave
(data/project_preset_saved_in_file.json): the exit status, the G-code (SHA-256 and line count), the bed temperature
lines of the settings block and the event of the load.

Without the work it checks the test fails: `PROJECT_REBASE_DROPS_CLI_DEFAULTS=0` states the two bed temperatures in
the plain call too.

Usage: python3 project_preset_saved_in_file.py <slicer_cli-rust>
       python3 project_preset_saved_in_file.py <slicer_cli> --record
"""
import hashlib
import json
import os
import subprocess
import sys
import tempfile
import zipfile

from pin_vectors import pin_vectors

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, project_preset_saved_in_file_pin_56a57d0.json from 56a57d0.
DATA = str(pin_vectors(os.path.join(ROOT, "tests/rust-engine/data/project_preset_saved_in_file.json")))
EVENT_TAGS = ("ProjectRebasedOnSystemPresets", "ProjectPresetRebaseSkipped")


def write_project(path):
    with zipfile.ZipFile(os.path.join(ROOT, "tests/fixtures/calib_base.3mf")) as src, \
            zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as dst:
        for entry in src.infolist():
            data = src.read(entry)
            if entry.filename == "Metadata/project_settings.config":
                settings = json.loads(data)
                parents = settings["filament_settings_id"]
                assert len(parents) == 1 and "inherits_group" not in settings
                own = f"{parents[0]}(own.3mf)"
                settings["filament_settings_id"] = [own]
                # The process, the filaments, the printer.
                settings["inherits_group"] = ["", parents[0], ""]
                data = json.dumps(settings, indent=4).encode()
                # The preset itself, as Bambu Studio saves a filament preset of the project.
                preset = {"filament_settings_id": [own], "from": "project", "inherits": parents[0], "name": own,
                          "version": settings["version"]}
                dst.writestr("Metadata/filament_settings_1.config", json.dumps(preset, indent=4))
            dst.writestr(entry, data)


def observe(binary, tmp, saved):
    """One call and what it left: only what does not depend on the machine or the time."""
    out = os.path.join(tmp, f"{'saved' if saved else 'presets'}.gcode")
    flags = ["--project-settings-as-saved"] if saved else []
    run = subprocess.run([binary] + flags + ["--output", out, "own_filament.3mf"], cwd=tmp, capture_output=True,
                         text=True, env=dict(os.environ, TMPDIR=tmp))
    seen = {"exit": run.returncode, "gcode": None, "bed_temperature_lines": [],
            "errors": [l for l in run.stderr.splitlines() if l.startswith("Error:")]}
    if os.path.exists(out):
        data = open(out, "rb").read()
        seen["gcode"] = [hashlib.sha256(data).hexdigest(), data.count(b"\n")]
        seen["bed_temperature_lines"] = [l for l in data.decode(errors="replace").splitlines()
                                         if l.startswith("; bed_temperature")]
    events = [json.loads(l.split("[[SLICER_EVENT]] ", 1)[1]) for l in run.stdout.splitlines() if "[[SLICER_EVENT]] " in l]
    seen["load"] = [[e.get("tag"), e.get("replaced_settings")] for e in events if e.get("tag") in EVENT_TAGS]
    return seen


def main():
    binary = os.path.abspath(sys.argv[1])
    record = "--record" in sys.argv[2:]
    seen = {}
    with tempfile.TemporaryDirectory() as tmp:
        write_project(os.path.join(tmp, "own_filament.3mf"))
        for saved in (False, True):
            seen["saved" if saved else "presets"] = observe(binary, tmp, saved)
    if record:
        with open(DATA, "w") as out:
            out.write("{\n" + ",\n".join("  " + json.dumps(k) + ": " + json.dumps(v) for k, v in seen.items()) + "\n}\n")
        print("project-preset-saved-in-file: recorded")
        return 0
    want = json.load(open(DATA))
    problems = []
    for call, expected in want.items():
        got = seen.get(call, {})
        for key in expected:
            if got.get(key) != expected[key]:
                problems.append(f"{call} {key}: {json.dumps(got.get(key))[:400]}")
    print("project-preset-saved-in-file: " + ("equal" if not problems else "DIFFERS " + "; ".join(problems)))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
