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
and the object id lines (O), counted by pattern; since R1036 also the SHA-256 of
the whole G-code less its picture (key `gcode`). Case `position` writes the tower's position
(`wipe_tower_x` 15, `wipe_tower_y` 220, the pin's defaults, PrintConfig.cpp
7054-7062) into the settings; case `default` leaves them to the defaults. The
first layer's tower exits run at the C++ GCode's origin 0 (gate
TOWER_WIPE_ORIGIN_ZERO), the defaults come from the def table (gate
CONFIG_STRUCT_DEFAULTS_PIN). Pass the CLI executable and --record to regenerate
the vectors from the pinned Bambu CLI (the recorded file was written by a build
of it limited to one worker).
"""
import hashlib
import argparse
import collections
import json
from pathlib import Path
import re
import subprocess
import sys
import tempfile

from pin_vectors import pin_vectors

sys.path.insert(0, str(Path(__file__).resolve().parent))
from published_nozzle_map import BASE, MODEL, on  # noqa: E402
from plate_filament_routing import PROFILE  # noqa: E402

# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, tower_without_tool_change_pin_56a57d0.json from 56a57d0.
VECTORS = pin_vectors(Path(__file__).with_name("data") / "tower_without_tool_change.json")
CHANGES = dict(on("1"), enable_prime_tower="1", timelapse_type="1")
CASES = {"default": CHANGES, "position": dict(CHANGES, wipe_tower_x=["15"], wipe_tower_y=["220"])}
# The picture slicer_cli writes into the G-code of a printer that is not a Bambu Lab one (the block from
# "; THUMBNAIL_BLOCK_START" to "; THUMBNAIL_BLOCK_END" and the empty line before it) is drawn with OpenGL, so its
# bytes are the machine's; it is left out of the hash. slicer_cli-rust writes no picture yet.
THUMBNAIL = re.compile(rb"\n; THUMBNAIL_BLOCK_START\n(?:; [^\n]*\n)*?; THUMBNAIL_BLOCK_END\n")


def slice_job(binary, directory, changes):
    settings = json.loads(PROFILE.read_text())
    settings.update(BASE)
    settings.update(changes)
    profile, output = directory / "settings.json", directory / "out.gcode"
    profile.write_text(json.dumps(settings))
    run = subprocess.run([str(binary), "--config", str(profile), "-o", str(output), str(MODEL)], cwd=directory,
                         capture_output=True, text=True)
    if run.returncode or not output.exists():
        return {"status": run.returncode, "layers": 0, "prime_tower_features": 0, "tower_visits": 0, "orders": {},
                "gcode": ""}
    lines = output.read_text().splitlines()
    idx = [i for i, l in enumerate(lines) if l.startswith("; CHANGE_LAYER")]
    orders = collections.Counter()
    for a, b in zip(idx, idx[1:] + [len(lines)]):
        orders["".join("T" if l.startswith("; WIPE_TOWER_START") else "O" for l in lines[a:b]
                       if l.startswith("; WIPE_TOWER_START") or l.startswith("; OBJECT_ID"))] += 1
    return {"status": run.returncode, "layers": len(idx),
            "prime_tower_features": sum(1 for l in lines if l.strip() == "; FEATURE: Prime tower"),
            "tower_visits": sum(1 for l in lines if l.startswith("; WIPE_TOWER_START")),
            "orders": dict(sorted(orders.items())),
            "gcode": hashlib.sha256(THUMBNAIL.sub(b"", output.read_bytes())).hexdigest()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    actual = {}
    for name, changes in CASES.items():
        with tempfile.TemporaryDirectory() as tmp:
            actual[name] = slice_job(args.binary.resolve(), Path(tmp), changes)
    if args.record:
        VECTORS.write_text(json.dumps(actual) + "\n")
        print(actual)
        return
    expected = json.loads(VECTORS.read_text())
    bad = 0
    for name in CASES:
        if actual[name] == expected.get(name):
            print(name, "equal:", {k: v for k, v in actual[name].items() if k != "gcode"})
        else:
            print(name, "DIFFERS", actual[name], expected.get(name))
            bad = 1
    raise SystemExit(bad)


if __name__ == "__main__":
    main()
