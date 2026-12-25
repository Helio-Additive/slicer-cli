"""Check what slicer_cli for Bambu Studio 02.09.02.65 says of a project's own settings against slicer_cli.

Three things its front end does since 7aff212:
- `settings_replaced_by_presets` of result.json leaves out a setting with one value per nozzle variant when the values
  of the variants the print used are the file's (src/cli_project_load.cpp 71-131 `narrowed_file_value_printed`, with the
  file's lists of variants, src/cli_load_project_archive.cpp 391-397);
- a filament colour that is not #RRGGBB or #RRGGBBAA refuses a run that loads every plate, and only that one: the call
  without a plate, not `--slice 0` on a file of one plate, which loads that plate by its number
  (src/cli_load_project_archive.cpp 1277-1291, src/cli_slice_run.cpp 170-172, CLIUtils.cpp 491-507);
- filament_extruder_variant and filament_self_index that do not hold one entry per filament refuse the project
  (1292-1325, PrintConfig.cpp 10935-10950).

The projects are made here from tests/fixtures/calib_base.3mf (one filament, two nozzle variants, printed with the
first). Every call must give what a slicer_cli build limited to one worker gave (data/project_settings_of_file.json):
the exit status, the `Error:` lines, the load event, whether there is a G-code (SHA-256 and line count) and
result.json's outcome.

Without the work it checks the test fails; with PIN_7AFF212_CLI=0 the answers are those of slicer_cli for 02.09.01.70
(data/project_settings_of_file_pin_56a57d0.json).

Usage: python3 project_settings_of_file.py <slicer_cli-rust>
       python3 project_settings_of_file.py <slicer_cli> --record
"""
import hashlib
import json
import os
import subprocess
import sys
import tempfile
import zipfile

from pin_vectors import pin_value, pin_vectors

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, project_settings_of_file_pin_56a57d0.json from 56a57d0.
DATA = str(pin_vectors(os.path.join(ROOT, "tests/rust-engine/data/project_settings_of_file.json")))
EVENT_TAGS = ("ProjectRebasedOnSystemPresets", "ProjectPresetRebaseSkipped")

# The first entries are the presets' values, which print; the others belong to the variant the print does not use.
OTHER_VARIANT = {
    "outer_wall_speed": ["200", "111"],            # a process setting
    "long_retractions_when_ec": ["0", "1"],        # a filament setting
    "nozzle_temperature": ["220", "231"],          # a filament setting
    "retraction_length": ["0.8", "0.7"],           # a printer setting, one value per variant
    "machine_max_speed_e": ["30", "30", "44", "44"],  # a printer setting, two values per variant
}
PROJECTS = {
    "as-is": {},
    "other-variant": OTHER_VARIANT,
    # The same with a value of the variant that prints: replaced by the preset, and reported.
    "used-variant": dict(OTHER_VARIANT, outer_wall_speed=["99", "350"], nozzle_temperature=["233", "220"],
                         retraction_length=["0.6", "0.8"], machine_max_speed_e=["29", "30", "30", "30"]),
    # The variants in the other order: the first position is not the one that prints.
    "swapped-variants": dict(print_extruder_variant=["Direct Drive High Flow", "Direct Drive Standard"],
                             outer_wall_speed=["350", "200"], inner_wall_speed=["300", "17"]),
    "colour-name": {"filament_colour": ["Black"]},
    "colour-empty": {"filament_colour": [""]},
    "colour-alpha": {"filament_colour": ["#11aaFF80"]},
    "variant-missing": {"filament_extruder_variant": ["Direct Drive Standard"]},
    "self-index-missing": {"filament_self_index": ["1"]},
}
CALLS = {
    "other-variant": ("slice-1", "slice-0"),
    "used-variant": ("slice-1",),
    "swapped-variants": ("slice-1",),
    "as-is": ("slice-1", "slice-1-saved"),
    "colour-name": ("plain", "slice-0", "slice-1", "slice-0-saved"),
    "colour-empty": ("slice-0", "slice-1"),
    "colour-alpha": ("slice-0",),
    "variant-missing": ("plain", "slice-1", "slice-1-saved"),
    # slicer_cli for 02.09.01.70 reads past the end of the one-entry list (Print.cpp 3552 there), so only the refusal of
    # 02.09.02.65 has an answer to compare.
    "self-index-missing": pin_value(("slice-1",), ()),
}
RESULT_KEYS = ("return_code", "error_string", "plate_index", "settings_replaced_by_presets")


def write_project(path, changes):
    with zipfile.ZipFile(os.path.join(ROOT, "tests/fixtures/calib_base.3mf")) as src, \
            zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as dst:
        for entry in src.infolist():
            data = src.read(entry)
            if entry.filename == "Metadata/project_settings.config":
                data = json.dumps(dict(json.loads(data), **changes), indent=4).encode()
            dst.writestr(entry, data)


def observe(binary, tmp, project, call):
    """One call and what it left: only what does not depend on the machine or the time."""
    out = os.path.join(tmp, f"{project}-{call}")
    os.mkdir(out)
    flags = ["--project-settings-as-saved"] if call.endswith("-saved") else []
    if call.startswith("slice-"):
        flags += ["--slice", call.split("-")[1], "--outputdir", out]
    else:
        flags += ["--output", os.path.join(out, "plate_1.gcode")]
    run = subprocess.run([binary] + flags + [f"{project}.3mf"], cwd=tmp, capture_output=True, text=True,
                         env=dict(os.environ, TMPDIR=tmp))
    seen = {"exit": run.returncode, "errors": [l for l in run.stderr.splitlines() if l.startswith("Error:")], "gcode": None}
    gcode = os.path.join(out, "plate_1.gcode")
    if os.path.exists(gcode):
        data = open(gcode, "rb").read()
        seen["gcode"] = [hashlib.sha256(data).hexdigest(), data.count(b"\n")]
    events = [json.loads(l.split("[[SLICER_EVENT]] ", 1)[1]) for l in run.stdout.splitlines() if "[[SLICER_EVENT]] " in l]
    seen["load"] = [[e.get("tag"), e.get("replaced_settings")] for e in events if e.get("tag") in EVENT_TAGS]
    if os.path.exists(os.path.join(out, "result.json")):
        result = json.load(open(os.path.join(out, "result.json")))
        seen["result"] = {key: result.get(key) for key in RESULT_KEYS}
    return seen


def main():
    binary = os.path.abspath(sys.argv[1])
    record = "--record" in sys.argv[2:]
    seen = {}
    with tempfile.TemporaryDirectory() as tmp:
        for project, changes in PROJECTS.items():
            write_project(os.path.join(tmp, f"{project}.3mf"), changes)
            for call in CALLS[project]:
                seen[f"{project} {call}"] = observe(binary, tmp, project, call)
    if record:
        with open(DATA, "w") as out:
            out.write("{\n" + ",\n".join("  " + json.dumps(k) + ": " + json.dumps(v) for k, v in seen.items()) + "\n}\n")
        print("project-settings-of-file: recorded")
        return 0
    want = json.load(open(DATA))
    problems = []
    for call, expected in want.items():
        got = seen.get(call, {})
        for key in expected:
            if got.get(key) != expected[key]:
                problems.append(f"{call} {key}: {json.dumps(got.get(key))[:400]}")
    print("project-settings-of-file: " + ("equal" if not problems else "DIFFERS\n  " + "\n  ".join(problems)))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
