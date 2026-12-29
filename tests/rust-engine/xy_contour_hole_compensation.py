"""Check the XY contour and hole size compensation on the live slicing path (R1050 XY_CONTOUR_HOLE_COMPENSATION_LIVE).

The pin compensates every layer's region slices in the make_slices loop of PrintObject::slice_volumes
(PrintObjectSlice.cpp 2272-2383): `_shrink_contour_holes` (2415-2447) offsets contours and holes separately, first
by the positive values, then by the negative ones; a layer of several regions is grown through the merged layer and
trimmed by its shrunk merge; the first layer's lslices are its compensated slices before the Elephant foot, which
then trims them. The port applied no XY compensation at all.

Jobs on tests/fixtures/calib_base.3mf's settings with no skirt and no brim: the single-diameter tee
(tests/rust-engine/data/single_diameter_map_tee.stl) with contour +0.05 mm, and with contour -0.05 mm plus an
Elephant foot of 0.15 mm; the Benchy (tests/rust-engine/fixtures/3DBenchy.stl) with hole -0.1 mm, and with contour
+0.04 mm and hole -0.06 mm; Cube_25.6 with a modifier part of four walls
(crates/libslic3r/tests/data/threemf_build_items/cube_modifier.3mf, two regions) with contour -0.05 mm, hole
+0.05 mm and the Elephant foot. The whole G-code's SHA-256 and line count are those of a slicer_cli build limited to
one worker (run twice with the same bytes). Every case fails with XY_CONTOUR_HOLE_COMPENSATION_LIVE=0.

Usage: python3 xy_contour_hole_compensation.py <slicer_cli-rust>
"""
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
import zipfile

from pin_vectors import pin_value

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
TEE = os.path.join(ROOT, "tests/rust-engine/data/single_diameter_map_tee.stl")
BENCHY = os.path.join(ROOT, "tests/rust-engine/fixtures/3DBenchy.stl")
MODIFIER = os.path.join(ROOT, "crates/libslic3r/tests/data/threemf_build_items/cube_modifier.3mf")
PROJECT = os.path.join(ROOT, "tests/fixtures/calib_base.3mf")
BASE = {
    "skirt_loops": "0",
    "brim_type": "no_brim",
}
CASES = {
    "tee-contour": (TEE, "tee.stl", {"xy_contour_compensation": "0.05"},
                    pin_value(("23ddda700cd7f4382b15bb39fbe2993d2e5b5ca794bb594ab91273045750bd55", 6658),
                              ("42f06e9f43ece077c6656432961a0e38bd1c0cf55ea2be478da0b0b37017669e", 6654))),
    "tee-contour-shrink-elephant": (TEE, "tee.stl",
                                    {"xy_contour_compensation": "-0.05", "elefant_foot_compensation": "0.15"},
                                    pin_value(("d6bde8f7afa70233825b9d53c54ea993be13df7af5b6f0d78086bb2e9ec7e791", 6623),
                                              ("b5c1ae1fc3359de5b334cd4e81b5c2b457d4ca71207f9b3e72782955c98bf2ba", 6619))),
    "benchy-hole-grow": (BENCHY, "benchy.stl", {"xy_hole_compensation": "-0.1"},
                         pin_value(("08de727c7fd4968115ce3116a537de27108ac925e1ecc7666660ed5e162c2294", 111215),
                                   ("043d1c82ce680338ac348ec6daf7bd657a389ba2c332f9792e55cbc981f2e24b", 111211))),
    "benchy-contour-and-hole": (BENCHY, "benchy.stl",
                                {"xy_contour_compensation": "0.04", "xy_hole_compensation": "-0.06"},
                                pin_value(("0558ee385bf2aaf2249c66336f7f10456cb4819d61cabc1c682ae2734b5e325e", 112944),
                                          ("92ae702a6693a62748987f175843be9192b9ad7db376436ce0fce2349e27d097", 112939))),
    "modifier-two-regions-elephant": (MODIFIER, "model.3mf",
                                      {"xy_contour_compensation": "-0.05", "xy_hole_compensation": "0.05",
                                       "elefant_foot_compensation": "0.15"},
                                      pin_value(("fe0f6cd6e7af168706cc045ef66e4294ca72e53edfc5c1812f4f11ec8223c0d5", 22674),
                                                ("00a5c63ea739984e29785c3d90f3bb76f5300dc1a452058c3e57810932701bb9", 22667))),
}


def main():
    binary = os.path.abspath(sys.argv[1])
    with zipfile.ZipFile(PROJECT) as project:
        settings = json.loads(project.read("Metadata/project_settings.config"))
    failures = 0
    for name, (model, model_name, over, want) in CASES.items():
        with tempfile.TemporaryDirectory() as tmp:
            job = dict(settings)
            job.update(BASE)
            job.update(over)
            with open(os.path.join(tmp, "settings.json"), "w") as fh:
                json.dump(job, fh)
            shutil.copyfile(model, os.path.join(tmp, model_name))
            # --project-settings-as-saved: the project's own settings are what this test is about; the plain call loads a
            # project over the presets the program ships and keeps only what the maker changed (docs/cli-reference.md).
            run = subprocess.run([binary, "--project-settings-as-saved", "--config", "settings.json", "-o", "out.gcode", model_name],
                                 cwd=tmp,
                                 capture_output=True, text=True)
            out = os.path.join(tmp, "out.gcode")
            if run.returncode != 0 or not os.path.exists(out):
                print(f"FAIL {name}: exit {run.returncode}: {(run.stdout + run.stderr)[-300:]}")
                failures += 1
                continue
            data = open(out, "rb").read()
            got = (hashlib.sha256(data).hexdigest(), data.count(b"\n"))
            if got != want:
                print(f"FAIL {name}: sha256 / lines {got}, want {want}")
                failures += 1
            else:
                print(f"ok {name}: slicer_cli's G-code byte for byte")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
