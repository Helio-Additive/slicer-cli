"""Record or check branches of GCode::set_extruder against the pinned Bambu CLI.

Job: data/single_diameter_map_tee.stl (a tee) with the H2D settings of single_diameter_map.py
(data/single_diameter_map_settings.json: eight filaments, the sparse infill on filament 2, which the grouping puts on
the other extruder), the prime tower off, so every tool change is GCode::set_extruder (GCode.cpp 8617-8988).
Case `h2d-no-tower`: a change to another extruder, or to a filament of another nozzle, flushes from what the G-code
processor's nozzle status holds in the new nozzle (GCode.cpp 8754-8776 `switch_to_nozzle`: nothing for an empty
nozzle), not from the old filament (R1039 NOZZLE_STATUS_FLUSH); the flush shows in the change G-code's purge and in
the processor's filament totals. Compared per case: the exit status, the header's total filament length / volume /
weight lines, the T commands in order and every `G1 E<value> F<value>` line that extrudes more than 2 mm (the change
G-code's purges; retractions and their restores are 2 mm or less here). Keys in OPEN
are known to differ and are checked to keep differing, so a fix shows up. Pass the CLI executable and --record to
regenerate the vectors from the pinned Bambu CLI (the recorded file was written by a build of it limited to one
worker).
"""
import argparse
import json
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

DATA = Path(__file__).with_name("data")
SETTINGS = DATA / "single_diameter_map_settings.json"
TEE = DATA / "single_diameter_map_tee.stl"
VECTORS = DATA / "set_extruder_branches.json"
CASES = {
    "h2d-no-tower": {"enable_prime_tower": "0", "sparse_infill_filament": "2"},
}
TOTALS = ("; total filament length [mm] :", "; total filament volume [cm^3] :", "; total filament weight [g] :")
PURGE = re.compile(r"^G1 E-?[0-9.]+ F[0-9.]+$")
OPEN = {}


def slice_case(binary, directory, changes):
    directory.mkdir()
    settings = json.loads(SETTINGS.read_text())
    settings.update(changes)
    (directory / "settings.json").write_text(json.dumps(settings))
    shutil.copyfile(TEE, directory / "tee.stl")
    run = subprocess.run([str(binary), "--config", "settings.json", "-o", "out.gcode", "tee.stl"], cwd=directory,
                         capture_output=True, text=True)
    output = directory / "out.gcode"
    if run.returncode or not output.exists():
        return {"status": run.returncode}
    lines = output.read_text(errors="replace").splitlines()
    return {"status": run.returncode,
            "totals": [l for l in lines if l.startswith(TOTALS)],
            "tool_changes": [l for l in lines if l[:1] == "T" and l[1:2].isdigit()],
            "purges": [l for l in lines if PURGE.match(l) and float(l.split()[1][1:]) > 2.0]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        actual = {name: slice_case(args.binary.resolve(), Path(tmp) / name, c) for name, c in CASES.items()}
    if args.record:
        VECTORS.write_text(json.dumps(actual, indent=1) + "\n")
        print({n: {k: (len(v) if isinstance(v, list) else v) for k, v in r.items()} for n, r in actual.items()})
        return
    expected = json.loads(VECTORS.read_text())
    bad = False
    for name, got in actual.items():
        want = expected[name]
        differs = sorted(k for k in set(want) | set(got) if want.get(k) != got.get(k))
        open_keys = sorted(OPEN.get(name, []))
        if differs == open_keys:
            print(f"{name}: equal ({len(want.get('tool_changes', []))} tool changes, {len(want.get('purges', []))} purge moves)")
        else:
            print(f"{name}: DIFFERS: {sorted(set(differs) - set(open_keys))}")
            bad = True
    raise SystemExit(1 if bad else 0)


if __name__ == "__main__":
    main()
