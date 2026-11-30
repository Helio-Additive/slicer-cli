"""Record or check the prime tower of a print that changes no tool.

With the smooth time-lapse a print has a prime tower although it prints with
one filament (`Print::has_wipe_tower()`, Print.cpp 3655-3669: `enable_prime_tower`
and `enable_timelapse_print()`), and every layer gets a tower layer
(ToolOrdering.cpp 1238-1244). slicer_cli then visits the tower on every layer
before the object: the wall on its own first (GCode.cpp 1508-1512), then the
layer's finish (GCode.cpp 5698-5726), and writes the object's id after the
visit (GCode.cpp 5843). Job: the 25.6 mm cube on the synthetic two-extruder
settings of published_nozzle_map.py (two declared filaments, printed with the
first), `enable_prime_tower` 1 and `timelapse_type` 1.
Compared: the exit status, the number of layers, the number of prime tower
features and of tower visits, and per layer the order of the tower visits (T)
and the object id lines (O), counted by pattern. Pass the CLI executable and
--record to regenerate the vectors from the pinned Bambu CLI (the recorded file
was written by a build of it limited to one worker).
"""
import argparse
import collections
import json
from pathlib import Path
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
from published_nozzle_map import BASE, MODEL, on  # noqa: E402
from plate_filament_routing import PROFILE  # noqa: E402

VECTORS = Path(__file__).with_name("data") / "tower_without_tool_change.json"
CHANGES = dict(on("1"), enable_prime_tower="1", timelapse_type="1")


def slice_job(binary, directory):
    settings = json.loads(PROFILE.read_text())
    settings.update(BASE)
    settings.update(CHANGES)
    profile, output = directory / "settings.json", directory / "out.gcode"
    profile.write_text(json.dumps(settings))
    run = subprocess.run([str(binary), "--config", str(profile), "-o", str(output), str(MODEL)], cwd=directory,
                         capture_output=True, text=True)
    if run.returncode or not output.exists():
        return {"status": run.returncode, "layers": 0, "prime_tower_features": 0, "tower_visits": 0, "orders": {}}
    lines = output.read_text().splitlines()
    idx = [i for i, l in enumerate(lines) if l.startswith("; CHANGE_LAYER")]
    orders = collections.Counter()
    for a, b in zip(idx, idx[1:] + [len(lines)]):
        orders["".join("T" if l.startswith("; WIPE_TOWER_START") else "O" for l in lines[a:b]
                       if l.startswith("; WIPE_TOWER_START") or l.startswith("; OBJECT_ID"))] += 1
    return {"status": run.returncode, "layers": len(idx),
            "prime_tower_features": sum(1 for l in lines if l.strip() == "; FEATURE: Prime tower"),
            "tower_visits": sum(1 for l in lines if l.startswith("; WIPE_TOWER_START")),
            "orders": dict(sorted(orders.items()))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        actual = slice_job(args.binary.resolve(), Path(tmp))
    if args.record:
        VECTORS.write_text(json.dumps(actual) + "\n")
        print(actual)
        return
    expected = json.loads(VECTORS.read_text())
    if actual == expected:
        print("equal:", actual)
        return
    print("DIFFERS", actual, expected)
    raise SystemExit(1)


if __name__ == "__main__":
    main()
