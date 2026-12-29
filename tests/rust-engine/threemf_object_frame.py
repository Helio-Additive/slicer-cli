"""Record or check the first layer of 3MF projects, which shows the frame the object is sliced in.

The pin's importer centres every volume's mesh on its bounding box
(bbs_3mf.cpp 5752-5753, ModelVolume::center_geometry_after_creation, Model.cpp
3513-3529) and moves a single volume's offset into the instances (bbs_3mf.cpp
2637-2657); the object is sliced in that frame (PrintApply.cpp 148-152) and the
G-code adds `shift = new_scale(offset) + center_offset` (PrintApply.cpp 150,
PrintObject.cpp 94, 114). One scaled unit off that frame shows in the fifth
decimal of E and in one-unit coordinates of the first layer. Jobs: the
calibration cube project (unpainted) and the painted cube written as a
BambuStudio project with the Majora fixture's settings (painted_cube_two_colours.py).
Compared: the exit status, every line of the first layer and the start G-code's
G29 bed-mesh line. Pass the CLI
executable and --record to regenerate the vectors from the pinned Bambu CLI.
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import tempfile

from pin_vectors import pin_vectors

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
import painted_cube_two_colours  # noqa: E402

# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, threemf_object_frame_pin_56a57d0.json from 56a57d0.
VECTORS = pin_vectors(HERE / "data" / "threemf_object_frame.json")


def model(name, directory):
    if name == "calib-base":
        return ROOT / "tests/fixtures/calib_base.3mf"
    path = directory / "painted_cube.3mf"
    painted_cube_two_colours.project(path)
    return path


def slice_job(binary, directory, name):
    directory.mkdir()
    output = directory / "out.gcode"
    run = subprocess.run([binary, "-o", output, model(name, directory)], cwd=directory, capture_output=True, text=True)
    lines = output.read_text().splitlines() if run.returncode == 0 and output.exists() else []
    changes = [i for i, line in enumerate(lines) if line.startswith("; CHANGE_LAYER")]
    first = lines[changes[0]:changes[1]] if len(changes) > 1 else []
    # The start G-code's bed-mesh area: the objects' boxes and the first layer's hull (its islands
    # without skirt or brim, the prime tower's corners; Print.cpp 3082-3103, 3229-3236), the doubles
    # printed as the placeholder parser prints them (GCode.cpp 2988-2994).
    mesh = [line.strip() for line in lines if line.strip().startswith("G29 A ")]
    return {"status": run.returncode, "first_layer": first, "bed_mesh": mesh}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        actual = {name: slice_job(args.binary.resolve(), Path(tmp) / name, name) for name in ["calib-base", "painted-cube"]}
    if args.record:
        VECTORS.write_text(json.dumps(actual, indent=1) + "\n")
    else:
        expected = json.loads(VECTORS.read_text())
        for name, result in actual.items():
            if result != expected[name]:
                if result["bed_mesh"] != expected[name]["bed_mesh"]:
                    raise SystemExit(f"{name}: bed mesh {result['bed_mesh']} / {expected[name]['bed_mesh']}")
                a, e = result["first_layer"], expected[name]["first_layer"]
                first = next((i for i, (x, y) in enumerate(zip(a, e)) if x != y), min(len(a), len(e)))
                raise SystemExit(f"{name}: status {result['status']} / {expected[name]['status']}, "
                                 f"{len(a)} / {len(e)} lines, first difference at {first}: "
                                 f"{a[first:first + 1]} / {e[first:first + 1]}")


if __name__ == "__main__":
    main()
