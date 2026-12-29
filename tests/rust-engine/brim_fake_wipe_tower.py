"""Check the brim of an object under a prime tower placed on it against the pinned Bambu CLI (R1048 BRIM_FAKE_WIPE_TOWER).

Print::process makes the wipe tower before the brim (Print.cpp 2700-2760; the fake tower's outer wall, Print.cpp 4396),
and make_brim keeps that outer wall, at the tower's position, out of the brim (Brim.cpp 1096-1104). Job: the
single-diameter tee on calib_base's X1C settings with two filaments, the brim left at the project's auto, and the prime
tower at (118, 118), on the tee: slicer_cli prints no brim and writes the G-code with the `toolpath_conflict` event. The
port's live brim was built from a Print without the tower and printed the tee's brim under it. With
BRIM_FAKE_WIPE_TOWER=0 the brim is back. The expected values were recorded from a slicer_cli build limited to one worker
(data/brim_fake_wipe_tower.json).

Usage: python3 brim_fake_wipe_tower.py <slicer_cli-rust>
"""
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[2]
TEE = ROOT / "tests/rust-engine/data/single_diameter_map_tee.stl"
SETTINGS = {"filament_colour": ["#00AE42", "#E28C00"], "filament_map": ["1", "1"], "sparse_infill_filament": "2",
            "wipe_tower_x": ["118"], "wipe_tower_y": ["118"]}


def first_layer(lines):
    """Lines of the first printed layer: from the first "; CHANGE_LAYER" to the second."""
    idx = [i for i, l in enumerate(lines) if l.startswith("; CHANGE_LAYER")]
    if not idx:
        return []
    return lines[idx[0]:idx[1] if len(idx) > 1 else len(lines)]


def run(binary):
    with ZipFile(ROOT / "tests/fixtures/calib_base.3mf") as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    settings.update(SETTINGS)
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        (tmp / "settings.json").write_text(json.dumps(settings))
        shutil.copyfile(TEE, tmp / "tee.stl")
        done = subprocess.run([str(binary), "--config", "settings.json", "-o", "out.gcode", "tee.stl"], cwd=tmp,
                              capture_output=True, text=True)
        lines = (tmp / "out.gcode").read_text().splitlines() if (tmp / "out.gcode").exists() else []
    events = [json.loads(l[len("[[SLICER_EVENT]] "):]) for l in done.stdout.splitlines()
              if l.startswith("[[SLICER_EVENT]] ")]
    return {
        "status": done.returncode,
        "brim_blocks": sum(1 for l in lines if l.strip() == "; FEATURE: Brim"),
        "layer0_features": [l.split(":", 1)[1].strip() for l in first_layer(lines) if l.startswith("; FEATURE:")],
        "toolpath_conflict": [e for e in events if e.get("event") == "toolpath_conflict"],
    }


def main():
    if len(sys.argv) == 3 and sys.argv[2] == "--record":
        print(json.dumps(run(Path(sys.argv[1]).resolve()), indent=2, sort_keys=True))
        return 0
    expected = json.loads((ROOT / "tests/rust-engine/data/brim_fake_wipe_tower.json").read_text())
    actual = run(Path(sys.argv[1]).resolve())
    differs = sorted(k for k in expected if expected[k] != actual[k])
    if not differs:
        print("tee-tower-brim: no brim under the tower, as slicer_cli prints it")
        return 0
    print(f"tee-tower-brim: FAIL: differs in {differs}: want { {k: expected[k] for k in differs} }, "
          f"got { {k: actual[k] for k in differs} }")
    return 1


if __name__ == "__main__":
    sys.exit(main())
