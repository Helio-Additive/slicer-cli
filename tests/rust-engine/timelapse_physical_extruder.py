"""Record or check the extruder ids the time-lapse G-code is given.

slicer_cli hands the time-lapse template `most_used_physical_extruder_id` and
`curr_physical_extruder_id`: the print's most used extruder
(ToolOrdering.cpp 1436-1470: the extruder that prints on the most layers, of
equals the higher one) and the printing filament's extruder (Extruder.cpp
22-26), each through `physical_extruder_map` (GCode.cpp 4768-4769). Jobs: the
25.6 mm cube on the synthetic two-extruder settings of published_nozzle_map.py
(logical and physical extruders swapped or not, printed with the first or the
second filament), with a time-lapse template that writes both ids in a comment.
Compared per job: the exit status and the template's lines with how often each
is written. Pass the CLI executable and --record to regenerate the vectors from
the pinned Bambu CLI (the recorded file was written by a build of it limited to
one worker).
"""
import argparse
import collections
import json
from pathlib import Path
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
from published_nozzle_map import BASE, CASES, MODEL  # noqa: E402
from plate_filament_routing import PROFILE  # noqa: E402

VECTORS = Path(__file__).with_name("data") / "timelapse_physical_extruder.json"
TEMPLATE = "; TL most={most_used_physical_extruder_id} curr={curr_physical_extruder_id}\n"


def slice_case(binary, directory, changes):
    directory.mkdir()
    settings = json.loads(PROFILE.read_text())
    settings.update(BASE)
    settings.update(changes)
    settings["time_lapse_gcode"] = TEMPLATE
    profile, output = directory / "settings.json", directory / "out.gcode"
    profile.write_text(json.dumps(settings))
    run = subprocess.run([str(binary), "--config", str(profile), "-o", str(output), str(MODEL)], cwd=directory,
                         capture_output=True, text=True)
    text = output.read_text() if run.returncode == 0 and output.exists() else ""
    start = text.find("; CHANGE_LAYER")
    lines = collections.Counter(l.strip() for l in text[max(start, 0):].splitlines() if l.startswith("; TL most="))
    return {"status": run.returncode, "lines": dict(sorted(lines.items()))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        actual = {name: slice_case(args.binary.resolve(), Path(tmp) / name, change) for name, change in CASES.items()}
    if args.record:
        VECTORS.write_text(json.dumps(actual, indent=1) + "\n")
        print(actual)
        return
    expected = json.loads(VECTORS.read_text())
    bad = [name for name in actual if actual[name] != expected[name]]
    for name in actual:
        print("DIFFERS" if name in bad else "equal:", name, actual[name], "" if name not in bad else expected[name])
    raise SystemExit(1 if bad else 0)


if __name__ == "__main__":
    main()
