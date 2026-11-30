"""Record or check the CONFIG_BLOCK of a 3MF that another program wrote, sliced on the defaults.

slicer_cli lays every run's settings over set_default_config (main.cpp 1111-1376, Bambu
build): FullPrintConfig::defaults() and beside them the preset ids (print_settings_id,
filament_settings_id, printer_settings_id), printer_technology and the filament options
it initialises when they are missing (the filament retraction overrides take their
definition's default, PrintConfig.cpp filament_extruder_override_keys). A 3MF from
another program is read without its settings (bbs_3mf.cpp 2261-2271), so its CONFIG_BLOCK
is that base. Job: crates/libslic3r-rs/tests/data/painted_cube.3mf with no settings.
Compared: the exit status, the CONFIG_BLOCK's line count and SHA-256, and its lines of
the keys set_default_config adds. Pass the CLI executable and --record to regenerate the
vectors from the pinned Bambu CLI.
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
VECTORS = Path(__file__).with_name("data") / "default_config_keys.json"
ADDED = re.compile(r"^; (filament_(deretraction_speed|long_retractions_when_cut|retract_before_wipe|retract_restart_extra|"
                   r"retract_when_changing_layer|retraction_distances_when_cut|retraction_length|retraction_minimum_travel|"
                   r"retraction_speed|settings_id|wipe|wipe_distance|z_hop)|print_settings_id|printer_settings_id|"
                   r"printer_technology) = ")


def slice_job(binary, directory):
    directory.mkdir()
    output = directory / "out.gcode"
    run = subprocess.run([str(binary), "-o", str(output), str(MODEL)], cwd=directory, capture_output=True, text=True)
    text = output.read_text() if run.returncode == 0 and output.exists() else ""
    m = re.search(r"; CONFIG_BLOCK_START\n(.*?); CONFIG_BLOCK_END", text, re.S)
    lines = m.group(1).splitlines() if m else []
    return {"status": run.returncode, "lines": len(lines),
            "sha256": hashlib.sha256("\n".join(lines).encode()).hexdigest(),
            "added": [line for line in lines if ADDED.match(line)]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        actual = slice_job(args.binary.resolve(), Path(tmp) / "job")
    if args.record:
        VECTORS.write_text(json.dumps(actual, indent=2) + "\n")
    else:
        expected = json.loads(VECTORS.read_text())
        assert actual == expected, (actual, expected)


if __name__ == "__main__":
    main()
