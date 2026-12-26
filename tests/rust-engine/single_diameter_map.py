"""Record or check the per-filament diameter selections of a printer with one configured nozzle diameter.

Print::apply normalizes its copy of the config with DynamicPrintConfig::normalize_fdm_1 (PrintApply.cpp 1323-1325;
PrintConfig.cpp 8802-8808): when has_multiple_configured_nozzle_diameters is false (the mode off, or every
configured diameter equal: the H2D's 0.4 / 0.4) every filament_diameter_map entry is emptied, so the slice sees no
selection and slicer_cli slices with the machine's retraction. The plate refusal of main.cpp 11941-11970 reads the
front end's own config, which keeps the map. Job: data/single_diameter_map_tee.stl (a tee) with the H2D settings of the h2d-over-calib
identical job (data/single_diameter_map_settings.json; sparse infill on filament 2), multi_nozzle_diameter_mode on
and the map 0.4 / 0.8; the same with a short filament_self_index and with one naming filament 9 (the pin's
throwing inputs, repaired by the front end). Compared: the exit status, the config block's filament_diameter_map, filament_self_index,
multi_nozzle_diameter_mode and retraction_length lines, the slicing_error / config_refused events, whether a
G-code file was written and its SHA-256 (R1037: the whole file, so the prime tower's out-wall-only blocks carry the
writer's capped width in their LINE_WIDTH tag, WipeTower.cpp 708-722, 8215-8228; gate TOWER_OUT_WALL_WIDTH_TAG). Pass the CLI executable and --record to regenerate the vectors from the pinned Bambu CLI.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import shutil
import tempfile

from pin_vectors import pin_vectors

ROOT = Path(__file__).resolve().parents[2]
SETTINGS = Path(__file__).with_name("data") / "single_diameter_map_settings.json"
# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, single_diameter_map_pin_56a57d0.json from 56a57d0.
VECTORS = pin_vectors(Path(__file__).with_name("data") / "single_diameter_map.json")
TEE = Path(__file__).with_name("data") / "single_diameter_map_tee.stl"
KEYS = ("; filament_diameter_map =", "; filament_self_index =", "; multi_nozzle_diameter_mode =", "; retraction_length =")
CASES = {
    "two-diameters-one-nozzle": {"multi_nozzle_diameter_mode": "1", "sparse_infill_filament": "2",
                                 "filament_diameter_map": ["0.4", "0.8", "0.4", "0.4", "0.4", "0.4", "0.4", "0.4"]},
    # R1037: the inputs on which the pin's apply_multi_nozzle_retraction_length throws a ConfigurationError
    # (PrintConfig.cpp 10559-10566): slicer_cli's front end repairs filament_self_index first (main.cpp 1137-1160,
    # 1772-1790), so both slice; the config block holds the repaired list.
    "short-self-index": {"multi_nozzle_diameter_mode": "1", "sparse_infill_filament": "2",
                         "filament_diameter_map": ["0.4", "0.8", "0.4", "0.4", "0.4", "0.4", "0.4", "0.4"],
                         "filament_self_index": ["1", "2"]},
    "self-index-past-map": {"multi_nozzle_diameter_mode": "1", "sparse_infill_filament": "2",
                            "filament_diameter_map": ["0.4", "0.8", "0.4", "0.4", "0.4", "0.4", "0.4", "0.4"],
                            "filament_self_index": ["1", "9", "3", "4", "5", "6", "7", "8"]},
}


def slice_case(binary, directory, changes):
    directory.mkdir()
    settings = json.loads(SETTINGS.read_text())
    settings.update(changes)
    profile, output, model = directory / "settings.json", directory / "out.gcode", directory / "tee.stl"
    profile.write_text(json.dumps(settings))
    shutil.copyfile(TEE, model)
    run = subprocess.run([str(binary), "--config", str(profile), "-o", str(output), str(model)], cwd=directory,
                         capture_output=True, text=True)
    events = [line for line in run.stdout.splitlines()
              if '"event":"config_refused"' in line or '"event":"slicing_error"' in line]
    lines = []
    if output.exists():
        lines = [line for line in output.read_text(errors="replace").splitlines() if line.startswith(KEYS)]
    digest = hashlib.sha256(output.read_bytes()).hexdigest() if output.exists() else None
    return {"status": run.returncode, "events": events, "config": lines, "gcode": output.exists(), "sha256": digest}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        actual = {name: slice_case(args.binary.resolve(), Path(tmp) / name, change) for name, change in CASES.items()}
    if args.record:
        VECTORS.write_text(json.dumps(actual, indent=2) + "\n")
    else:
        expected = json.loads(VECTORS.read_text())
        for name, result in actual.items():
            assert result == expected[name], (name, result, expected[name])


if __name__ == "__main__":
    main()
