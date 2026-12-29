"""Check a model file on a printer with two nozzles, with each type of nozzle, against slicer_cli.

- The type of the nozzle a filament prints with reaches the custom G-code (`nozzle_volume_types`, GCode.cpp 134-163) and
  the pre-cooling: TPU285 and E3D High Flow nozzles (PrintConfig.hpp 382-390) are types of their own, not
  "TPU High Flow".
- result.json names the nozzle of each filament for a model file as it does for a project (src/cli_plate_report.cpp
  152-183: `filament_maps`, `filament_map_mode`, each filament's `extruder`).
- result.json notes a print that used a TPU285 nozzle (`upward_compatibility_taint`; src/cli_plate_print.cpp 1271-1278,
  src/cli_result_json.cpp 400-409, slicer_cli for Bambu Studio 02.09.02.65).
- In multi-diameter mode an extruder takes the diameter its installed nozzles share (src/cli_plate_settings.cpp 524-530,
  slicer_cli for 02.09.02.65; PresetBundle.cpp 3945-3982).

Job: data/single_diameter_map_tee.stl with the H2D settings of data/single_diameter_map_settings.json, sparse infill on
filament 2, by `--slice 1`. Each case must give what a slicer_cli build limited to one worker gave
(data/nozzle_types_of_model_file.json): the exit status, the `Error:` lines, the G-code (SHA-256 and line count) and
result.json without its times and paths (and, for 56a57d0, without a key its build did not write yet).

Usage: python3 nozzle_types_of_model_file.py <slicer_cli-rust>
       python3 nozzle_types_of_model_file.py <slicer_cli> --record
"""
import hashlib
import json
import subprocess
import sys
import tempfile
from pathlib import Path

from pin_vectors import pin_value, pin_vectors

HERE = Path(__file__).parent
# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, nozzle_types_of_model_file_pin_56a57d0.json from 56a57d0.
VECTORS = pin_vectors(HERE / "data" / "nozzle_types_of_model_file.json")
SETTINGS = HERE / "data" / "single_diameter_map_settings.json"
TEE = HERE / "data" / "single_diameter_map_tee.stl"
FILAMENTS = 8


def right_nozzle(kind, value):
    """The right extruder holds a nozzle of this type, and every filament is one for it."""
    return {
        "nozzle_volume_type": ["Standard", kind], "default_nozzle_volume_type": ["Standard", kind],
        "extruder_nozzle_volume_type": ["Standard", kind], "extruder_nozzle_stats": ["Standard#1", f"{kind}#1"],
        "filament_extruder_variant": [f"Direct Drive {kind}"] * FILAMENTS, "filament_volume_map": [str(value)] * FILAMENTS,
        "filament_type": ["TPU"] * FILAMENTS,
    }


CASES = {
    "standard": {},
    "tpu-high-flow": right_nozzle("TPU High Flow", 3),
    "tpu285": right_nozzle("TPU285", 4),
    "e3d-high-flow": right_nozzle("E3D High Flow", 5),
}
# slicer_cli for 02.09.01.70 refuses a plate on one diameter in this mode (plate_nozzle_diameter.py).
CASES.update(pin_value({
    "installed-diameters": {"multi_nozzle_diameter_mode": "1", "nozzle_diameter": ["0.4", "0.8"],
                            "filament_diameter_map": ["0.4"] * FILAMENTS},
}, {}))
# The build recorded for 56a57d0 did not write `settings_replaced_values` yet.
LEFT_OUT = ("prepare_time", "export_time", "sliced_time", "gcode_file") + pin_value((), ("settings_replaced_values",))


def observe(binary, directory, changes):
    settings = json.loads(SETTINGS.read_text())
    if changes.get("extruder_nozzle_stats", ["", ""])[1].startswith("TPU285"):
        # The printer's own lists name the TPU nozzle it is sold with.
        settings = json.loads(json.dumps(settings).replace("Direct Drive TPU High Flow", "Direct Drive TPU285"))
    settings.update({"sparse_infill_filament": "2"}, **changes)
    (directory / "settings.json").write_text(json.dumps(settings))
    (directory / "tee.stl").write_bytes(TEE.read_bytes())
    run = subprocess.run([binary, "--config", "settings.json", "--slice", "1", "--outputdir", "out", "tee.stl"],
                         cwd=directory, capture_output=True, text=True)
    seen = {"exit": run.returncode, "errors": [l for l in run.stderr.splitlines() if l.startswith("Error:")]}
    gcode, result = directory / "out" / "plate_1.gcode", directory / "out" / "result.json"
    data = gcode.read_bytes() if gcode.exists() else b""
    seen["gcode"] = [hashlib.sha256(data).hexdigest(), data.count(b"\n")]

    def without_times(value):
        if isinstance(value, dict):
            return {k: without_times(v) for k, v in value.items() if k not in LEFT_OUT}
        return [without_times(v) for v in value] if isinstance(value, list) else value
    seen["result"] = without_times(json.loads(result.read_text())) if result.exists() else None
    return seen


def main():
    binary = str(Path(sys.argv[1]).resolve())
    seen = {}
    for name, changes in CASES.items():
        with tempfile.TemporaryDirectory() as tmp:
            seen[name] = observe(binary, Path(tmp), changes)
    if "--record" in sys.argv[2:]:
        VECTORS.write_text("{\n" + ",\n".join(f"  {json.dumps(k)}: {json.dumps(v)}" for k, v in seen.items()) + "\n}\n")
        print("nozzle-types-of-model-file: recorded")
        return 0
    failures = 0
    for name, want in json.loads(VECTORS.read_text()).items():
        wrong = [key for key in want if seen[name][key] != want[key]]
        failures += bool(wrong)
        print(f"{name}: " + ("equal" if not wrong else f"DIFFERS in {', '.join(wrong)}"))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
