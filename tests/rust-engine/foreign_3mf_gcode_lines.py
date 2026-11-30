"""Record or check two kinds of G-code lines of a job on the full print config's defaults.

The job is crates/libslic3r-rs/tests/data/painted_cube.3mf as slicer_cli slices
it: another program's 3MF, so the settings are the defaults (no machine G-code,
no layer change G-code, deretraction_speed 0).
Compared:
- the feedrates of the unretractions (`G1 E<positive> F<n>`): the unretract
  speed is the rounded deretraction_speed, or the rounded retraction_speed when
  that is not above zero (Extruder.cpp 206-215), so F1800 and never F0;
- how often the lines a layer change would add appear (`M991`, the layer
  progress comments, `M106 P2 S0`): without a layer_change_gcode slicer_cli
  writes none of its own at a layer change (GCode.cpp 5074-5099).
Pass the CLI executable and --record to regenerate the vectors from the pinned
Bambu CLI.
"""
import argparse
import json
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
MODEL = ROOT / "crates/libslic3r-rs/tests/data/painted_cube.3mf"
VECTORS = Path(__file__).with_name("data") / "foreign_3mf_gcode_lines.json"

UNRETRACT = re.compile(r"G1 E\.?\d[\d.]* F([\d.]+)\s*$")
KINDS = {
    "M991": re.compile(r"M991 "),
    "layer num": re.compile(r"; layer num/total_layer_count"),
    "update layer progress": re.compile(r"; update layer progress"),
    "M106 P2 S0": re.compile(r"M106 P2 S0\s*$"),
}


def slice_job(binary, directory):
    output = directory / "out.gcode"
    run = subprocess.run([str(binary), "-o", str(output), str(MODEL)], cwd=directory, capture_output=True, text=True)
    if run.returncode or not output.exists():
        return {"status": run.returncode, "unretract_feedrates": [], "layer_change_lines": {}}
    lines = output.read_text().splitlines()
    start = next((i for i, l in enumerate(lines) if l.startswith("; CHANGE_LAYER")), 0)
    body = lines[start:]
    feedrates = sorted({m.group(1) for l in body for m in [UNRETRACT.match(l)] if m})
    counts = {name: sum(1 for l in body if rx.match(l)) for name, rx in KINDS.items()}
    return {"status": run.returncode, "unretract_feedrates": feedrates, "layer_change_lines": counts}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        actual = slice_job(args.binary.resolve(), Path(tmp))
    if args.record:
        VECTORS.write_text(json.dumps(actual, indent=1) + "\n")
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
