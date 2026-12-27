"""Check the print settings as flags against slicer_cli.

slicer_cli takes every print setting of its engine as a flag of the setting's name with dashes (cli_command_line.cpp
677-795): numbers, percentages, lists in one flag or in several, names, yes-or-no settings without a value. What is given
together is normalized as the engine does it (a vase has one wall and no infill), and the lists the job's extruder count
fills up keep what the flags said. A value the engine does not take, a value out of its range, a setting the engine keeps
off its command line and --post-process are refused.

The cube is sliced with the settings of tests/fixtures/calib_base.3mf. Each call must give what slicer_cli gave
(data/setting_flags.json): the exit status, the G-code (SHA-256 and line count, without the line that states the time), the
error lines and the tags of the events.

Without the work it checks the test fails: CLI_SETTING_FLAGS=0 refuses the flags.

Usage: python3 setting_flags.py <slicer_cli-rust>
       python3 setting_flags.py <slicer_cli> --record
"""
import json
import os
import shutil
import sys
import tempfile
import zipfile

from snapmaker_projects import observe

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
EXPECTED = os.path.join(ROOT, "tests/rust-engine/data/setting_flags.json")
CALLS = {
    "numbers": ["--brim-type", "outer_only", "--brim-width", "3.25", "--outer-wall-speed=47.125", "--skirt-loops=2"],
    "percentages": ["--sparse-infill-density=22%", "--infill-wall-overlap", "31%", "--small-perimeter-speed=35%"],
    "names": ["--seam-position=back", "--sparse-infill-pattern", "gyroid", "--top-surface-pattern=concentric"],
    "without-a-value": ["--detect-thin-wall", "--enable-support", "--support-type=tree(auto)"],
    "off": ["--enable-arc-fitting=0", "--reduce-crossing-wall=0"],
    "list": ["--nozzle-temperature=214", "--filament-max-volumetric-speed", "9.5", "--fan-min-speed=33"],
    "repeated-list": ["--nozzle-temperature=214", "--nozzle-temperature=209"],
    "text": ["--layer-change-gcode=; layer [layer_num]\\nG4 P0"],
    "vase": ["--spiral-mode", "--wall-loops=1", "--top-shell-layers=0", "--sparse-infill-density=0%"],
    "vase-with-the-rest": ["--spiral-mode"],
    "no-number": ["--brim-width=wide"],
    "no-name": ["--seam-position=nowhere"],
    "out-of-range": ["--sparse-infill-density=130%"],
    "kept-off": ["--host-type=octoprint"],
    "scripts": ["--post-process=touch.sh"],
}


def main():
    record = "--record" in sys.argv[2:]
    program = os.path.abspath(sys.argv[1])
    seen = {}
    with tempfile.TemporaryDirectory() as tmp:
        for name, flags in CALLS.items():
            folder = os.path.join(tmp, name)
            os.makedirs(folder)
            with zipfile.ZipFile(os.path.join(ROOT, "tests/fixtures/calib_base.3mf")) as archive:
                with open(os.path.join(folder, "settings.json"), "wb") as out:
                    out.write(archive.read("Metadata/project_settings.config"))
            shutil.copyfile(os.path.join(ROOT, "tests/rust-engine/fixtures/Cube_25.6.stl"), os.path.join(folder, "cube.stl"))
            seen[name] = observe([program], folder, ["--config", "settings.json"] + flags, model="cube.stl")
    if record:
        with open(EXPECTED, "w") as out:
            out.write("{\n" + ",\n".join("  " + json.dumps(k) + ": " + json.dumps(v) for k, v in seen.items()) + "\n}\n")
        print("setting-flags: recorded")
        return 0
    expected = json.load(open(EXPECTED))
    problems = [f"{name} {key}: {json.dumps(seen[name][key])[:400]}"
                for name in expected for key in expected[name] if seen[name][key] != expected[name][key]]
    print("setting-flags: " + ("equal" if not problems else "DIFFERS " + "; ".join(problems)))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
