"""Record or check some kinds of G-code lines of a job on the full print config's defaults.

The job is crates/libslic3r-rs/tests/data/painted_cube.3mf as slicer_cli slices
it: another program's 3MF, so the settings are the defaults (no machine G-code,
no layer change G-code, deretraction_speed 0).
Compared:
- the feedrates of the unretractions (`G1 E<positive> F<n>`): the unretract
  speed is the rounded deretraction_speed, or the rounded retraction_speed when
  that is not above zero (Extruder.cpp 206-215), so F1800 and never F0;
- how often the lines a layer change would add appear (`M991`, the layer
  progress comments, `M106 P2 S0`): without a layer_change_gcode slicer_cli
  writes none of its own at a layer change (GCode.cpp 5074-5099);
- the `M204` line of the machine limits: P from
  machine_max_acceleration_extruding, T from it too for the legacy Marlin
  flavor (GCode.cpp 4147-4156);
- the distinct lines between the machine limits and the start G-code, and
  between the `;VT` line and the first `G90`: the part fan of the first layers
  (GCode.cpp 2875-2882) and, as the start G-code sets no temperature, the bed
  and nozzle temperatures of the first layer (GCode.cpp 3185-3190, 3248,
  4195-4259), and the same lines in order, each as often as it is written:
  slicer_cli writes a nozzle line for each extruder of the print, a painted
  volume's included (`print.extruders()`, GCode.cpp 4248), so two here;
- the skirt's extrusion lines: the hull of the first layer's islands, offset
  with round joints and simplified, one loop split at the point nearest the
  nozzle (Print.cpp 2869-3011, GCode.cpp 6677-6684);
- the extruding moves of the sparse infill (their number and SHA-256): the
  defaults' pattern is cubic, whose paths may be reversed when the fills are
  chained (only a grid's may not, Fill.cpp 832-833, FillBase.cpp 172-175), so
  a path is entered at the end nearer the nozzle;
- the whole body, from the first layer change to the end (its number of lines
  and SHA-256): slicer_cli-rust writes slicer_cli's body byte for byte on this
  job; the last line pair to fall into place was a thick bridge's
  `; LAYER_HEIGHT: 0.4` before the fan line of its `;_OVERHANG_FAN_START`
  (GCode.cpp 7900-7904 before 7914-7922);
- how many spiral lifts (`G17`) and arcs (`G2` / `G3`) the body has: none, as
  the eager lift of a retraction (the last one before the end G-code here) has
  the same Z window as the lazy one (GCodeWriter.cpp 541-556) and the
  defaults' window is empty;
- how many `G1 Z` lines and how many travels with X, Y and Z the body has:
  retract_lift_below is 0 on the defaults, so no travel lifts
  (GCodeWriter.cpp 487-498), and with an empty time_lapse_gcode the position
  is unknown after each layer change, so the first travel of a layer is split
  into its XY and Z parts (GCode.cpp 4789-4790, GCodeWriter.cpp 724-733).
Pass the CLI executable and --record to regenerate the vectors from the pinned
Bambu CLI.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
MODEL = ROOT / "crates/libslic3r-rs/tests/data/painted_cube.3mf"
VECTORS = Path(__file__).with_name("data") / "foreign_3mf_gcode_lines.json"

UNRETRACT = re.compile(r"G1 E\.?\d[\d.]* F([\d.]+)\s*$")
SKIRT_LINE = re.compile(r"G1 X\S+ Y\S+ E")
Z_MOVE = re.compile(r"G1 Z")
XYZ_TRAVEL = re.compile(r"G1 X\S+ Y\S+ Z")
ARC = re.compile(r"G[23] ")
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
        return {"status": run.returncode, "unretract_feedrates": [], "layer_change_lines": {}, "m204": [],
                "before_start_gcode": None, "after_start_gcode": None, "before_start_gcode_lines": None,
                "after_start_gcode_lines": None, "skirt": [], "z_moves": None,
                "xyz_travels": None, "spiral_lifts": None, "arcs": None, "sparse_infill": None, "body": None}
    lines = output.read_text().splitlines()
    start = next((i for i, l in enumerate(lines) if l.startswith("; CHANGE_LAYER")), 0)
    body = lines[start:]
    feedrates = sorted({m.group(1) for l in body for m in [UNRETRACT.match(l)] if m})
    counts = {name: sum(1 for l in body if rx.match(l)) for name, rx in KINDS.items()}
    head = lines[:start]
    skirt, in_skirt = [], False
    sparse, in_sparse = [], False
    for line in body:
        if line.startswith("; FEATURE:"):
            in_skirt = line.strip() == "; FEATURE: Skirt"
            in_sparse = line.strip() == "; FEATURE: Sparse infill"
        elif line.startswith("; CHANGE_LAYER"):
            in_skirt = in_sparse = False
        elif in_skirt and SKIRT_LINE.match(line):
            skirt.append(line.strip())
        elif in_sparse and SKIRT_LINE.match(line):
            sparse.append(line.strip())

    def between(first, last):
        a = next((i for i, l in enumerate(head) if l.startswith(first)), None)
        b = next((i for i, l in enumerate(head) if l.startswith(last) and a is not None and i > a), None)
        return sorted({l.strip() for l in head[a + 1:b]}) if a is not None and b is not None else None

    def lines_between(first, last):
        a = next((i for i, l in enumerate(head) if l.startswith(first)), None)
        b = next((i for i, l in enumerate(head) if l.startswith(last) and a is not None and i > a), None)
        return [l.strip() for l in head[a + 1:b]] if a is not None and b is not None else None

    return {"status": run.returncode, "unretract_feedrates": feedrates, "layer_change_lines": counts,
            "m204": [l.strip() for l in head if l.startswith("M204 P")],
            "before_start_gcode": between("M205 ", "; FEATURE: Custom"),
            "after_start_gcode": between(";VT", "G90"),
            "before_start_gcode_lines": lines_between("M205 ", "; FEATURE: Custom"),
            "after_start_gcode_lines": lines_between(";VT", "G90"),
            "skirt": skirt,
            "z_moves": sum(1 for l in body if Z_MOVE.match(l)),
            "xyz_travels": sum(1 for l in body if XYZ_TRAVEL.match(l)),
            "spiral_lifts": sum(1 for l in body if l.strip() == "G17"),
            "sparse_infill": [len(sparse), hashlib.sha256("\n".join(sparse).encode()).hexdigest()],
            "body": [len(body), hashlib.sha256("\n".join(body).encode()).hexdigest()],
            "arcs": sum(1 for l in body if ARC.match(l))}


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
