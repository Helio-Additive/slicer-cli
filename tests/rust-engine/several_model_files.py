"""Check the slice mode with several model files against the pinned Bambu CLI.

slicer_cli arranges model files only with `--slice` (main.cpp 11181, arrange_on_bed 4471-4783), prints the
`arranged` event with each object's centre (4764-4776), and slices one PrintObject per file into
`<--outputdir>/plate_1.gcode` (13310-13317) with the label-object block of the export (GCode.cpp 2580-2625
header, 3207-3210 and 3568-3582 M639, 4818-4835 layer labels, 5843-5855 / 6004-6012 object labels; the instances
ordered by chain_print_object_instances from the wipe tower position, 5545-5563), then writes result.json
(write_result_json 3301-3497, record_plate_statistics 5097-5190). `--slice 0` slices every plate (model files
make one) and reports plate 0; `--slice 2` is refused (13178-13195: result.json, a line on stderr, the
PlateOutOfRange event, CLI_INVALID_PARAMS), as are `--slice 3` with two files and `--slice 2` with three. Every call's
stderr starts with the resources line (main.cpp 13579-13590, configure_engine_resources 2951-2961). Two and three copies of Cube_25.6.stl on calib_base's X1C settings
(an outer brim of 5 mm, so the brims of neighbouring cubes meet): the whole G-code's SHA-256, the event and
result.json and, in order, the events of the kinds the port prints (model_loaded, cli_model_load.cpp 269-271;
config_unknown_keys and config_substituted, main.cpp 214-238; every progress line, the engine's Print::set_status
lines included) must be the recorded ones
(data/several_model_files.json from slicer_cli of 7aff212, data/several_model_files_pin_56a57d0.json from 56a57d0;
pin_vectors.py picks), less the machine's times and the
`settings_replaced_by_presets` keys, and for 56a57d0 the `settings_replaced_values` keys, that its build did not
write yet.

Usage: python3 several_model_files.py <slicer_cli-rust>
       python3 several_model_files.py <slicer_cli> --record   (the cases' answers; their inputs stay as written)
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

from pin_vectors import pin_value, pin_vectors

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
TIMES = {"prepare_time", "export_time", "sliced_time"}
# The event kinds compared in order: every progress line (main.cpp's own, 13195-13198, 12238-12239, 13416-13420,
# and the engine's Print::set_status lines, main.cpp 11842-11865) and the load / settings / arrangement events.
KINDS = ("UnrecognizedConfigKeys", "ModelFileLoaded", "ObjectsArranged", "PlateOutOfRange",
         "ForwardCompatibilitySubstitution", "SliceProgress")
# Keys left out of the comparison: the build recorded for 56a57d0 wrote neither, the one for 7aff212 writes the second.
NEWER = {"settings_replaced_by_presets"} | pin_value(set(), {"settings_replaced_values"})


def text_lines(path):
    """result.json's lines, the times masked, without the keys above (each is one line: nothing was replaced here)."""
    return [re.sub(r'("(prepare_time|export_time|sliced_time)": )\d+', r'\1T', line)
            for line in open(path).read().splitlines() if not any(f'"{key}"' in line for key in NEWER)]


def comparable(value):
    if isinstance(value, dict):
        return {k: comparable(v) for k, v in value.items() if k not in TIMES and k not in NEWER}
    if isinstance(value, list):
        return [comparable(v) for v in value]
    return value


def main():
    binary = os.path.abspath(sys.argv[1])
    record = "--record" in sys.argv[2:]
    vectors = pin_vectors(os.path.join(ROOT, "tests/rust-engine/data/several_model_files.json"))
    data = json.load(open(vectors))
    failures = 0
    with tempfile.TemporaryDirectory() as tmp:
        settings = os.path.join(tmp, "settings.json")
        with zipfile.ZipFile(os.path.join(ROOT, "tests/fixtures/calib_base.3mf")) as archive:
            with open(settings, "wb") as out:
                out.write(archive.read("Metadata/project_settings.config"))
        cube = os.path.join(ROOT, "tests/rust-engine/fixtures/Cube_25.6.stl")
        base_settings = json.load(open(settings))
        for case in data["cases"]:
            changed = dict(base_settings, **case.get("settings_changes", {}))
            with open(settings, "w") as out:
                json.dump(changed, out)
            for name in case["files"]:
                shutil.copyfile(cube, os.path.join(tmp, name))
            outdir = os.path.join(tmp, "out")
            shutil.rmtree(outdir, ignore_errors=True)
            run = subprocess.run([binary, "--config", "settings.json", "--slice", str(case["slice"]), "--outputdir", "out"]
                                 + case["files"], cwd=tmp, capture_output=True, text=True)
            label = f"--slice {case['slice']} " + "+".join(case["files"])
            want_exit = case.get("exit", 0)
            problems = []
            if run.returncode != want_exit:
                problems.append(f"exit {run.returncode}, want {want_exit}: {run.stderr[:300]}")
            if "sha256" in case:
                gcode = os.path.join(outdir, "plate_1.gcode")
                digest = hashlib.sha256(open(gcode, "rb").read()).hexdigest() if os.path.exists(gcode) else "missing"
                if digest != case["sha256"]:
                    problems.append(f"G-code {digest}")
            tag = case["event"]["tag"]
            events = [json.loads(line.split("[[SLICER_EVENT]] ", 1)[1]) for line in run.stdout.splitlines()
                      if "[[SLICER_EVENT]] " in line and f'"{tag}"' in line]
            if events != [case["event"]]:
                problems.append(f"event {events}")
            # The event kinds the port prints, in order (data/several_model_files.json "events").
            ported = []
            for line in run.stdout.splitlines():
                if "[[SLICER_EVENT]] " not in line:
                    continue
                e = json.loads(line.split("[[SLICER_EVENT]] ", 1)[1])
                if e.get("tag") in KINDS:
                    ported.append(e)
            if ported != case["events"]:
                problems.append(f"events {[(e.get('tag'), e.get('message')) for e in ported]}")
            prefix = data.get("stderr_first_line_prefix")
            if prefix is not None and not (run.stderr.splitlines() or [""])[0].startswith(prefix):
                problems.append(f"stderr's first line {run.stderr[:120]!r}, want {prefix!r}...")
            if "stderr_line" in case and case["stderr_line"] not in run.stderr.splitlines():
                problems.append(f"stderr {run.stderr[:300]!r}")
            result_path = os.path.join(outdir, "result.json")
            result = json.load(open(result_path)) if os.path.exists(result_path) else None
            if record:
                # The answers of this call replace the case's; what the case asks for (files, slice, settings, the
                # exit status and the stderr line it names) must still hold, or nothing is written.
                kept = [p for p in problems if p.startswith(("exit ", "stderr"))]
                if kept or len(events) != 1 or result is None:
                    sys.exit(f"{label}: nothing recorded: {kept}, {len(events)} events with the tag, result.json {result is not None}")
                if "sha256" in case:
                    case["sha256"] = digest
                case["event"], case["events"], case["result"] = events[0], ported, result
                if "result_text" in case:
                    case["result_text"] = text_lines(result_path)
                continue
            if result is None or comparable(result) != comparable(case["result"]):
                problems.append(f"result.json {json.dumps(comparable(result))[:400] if result else 'missing'}")
            elif "result_text" in case:
                # nlohmann's dump(4) byte for byte (write_result_json; its numbers by Grisu2), the times masked.
                lines = text_lines(result_path)
                if lines != case["result_text"]:
                    first = next((i for i, (a, b) in enumerate(zip(lines, case["result_text"])) if a != b), len(lines))
                    problems.append(f"result.json text at line {first + 1}")
            print(f"{label}: " + ("equal" if not problems else "DIFFERS " + "; ".join(problems)))
            failures += bool(problems)
    if record:
        with open(vectors, "w") as out:
            json.dump(data, out, indent=2)
            out.write("\n")
        print("several-model-files: recorded")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
