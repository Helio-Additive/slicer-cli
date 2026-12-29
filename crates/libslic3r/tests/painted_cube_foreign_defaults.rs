//! The painted cube as `slicer_cli` slices it (R1024).
//!
//! `tests/data/painted_cube.3mf` carries two-filament project settings and multi-material paint,
//! but its `3D/3dmodel.model` names no `BambuStudio-<version>` Application. The pin then takes the
//! file as another program's (bbs_3mf.cpp 4576-4581, 2261-2271), leaves its
//! `Metadata/project_settings.config` unread (2322-2325) and `slicer_cli` slices on the full print
//! config's defaults (main.cpp 9411-9431): one filament, so `PrintApply.cpp` 1017
//! (`is_mm_painted = num_extruders > 1 && ...`) does not read the paint.
//!
//! Expected values are those of `slicer_cli`'s G-code for the file: the header's filament list,
//! the config block's per-filament arrays and layer count, no tool change, and the number of
//! `; FEATURE:` blocks of each kind. Gates `THREEMF_FOREIGN_VENDOR_DEFAULTS` and
//! `MM_PAINT_NEEDS_TWO_FILAMENTS`; with either at 0 the test fails.

use std::collections::BTreeMap;
use std::path::PathBuf;

#[test]
fn painted_cube_from_another_program_slices_in_one_colour() {
    let manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let fixture = manifest.join("tests/data/painted_cube.3mf");
    let out = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("painted_cube_foreign_defaults.gcode");

    libslic3r::app_slice::slice_3mf_to_gcode(&fixture, None, &out).expect("painted cube should slice");
    let gcode = std::fs::read_to_string(&out).expect("read gcode");

    for line in [
        "; total layer number: 100",
        "; filament: 1",
        "; filament_colour = #00AE42",
        "; filament_diameter = 1.75",
        "; skirt_loops = 1",
        "; wall_generator = arachne",
    ] {
        assert!(gcode.lines().any(|l| l == line), "slicer_cli writes {line:?}");
    }
    assert_eq!(gcode.lines().filter(|l| l.starts_with("T1")).count(), 0, "no tool change in one colour");

    let mut features: BTreeMap<&str, usize> = BTreeMap::new();
    for line in gcode.lines() {
        if let Some(name) = line.strip_prefix("; FEATURE: ") {
            *features.entry(name).or_default() += 1;
        }
    }
    let expected: BTreeMap<&str, usize> = [
        ("Bottom surface", 1),
        ("Bridge", 1),
        ("Custom", 2),
        ("Floating vertical shell", 1),
        ("Inner wall", 99),
        ("Internal solid infill", 4),
        ("Outer wall", 100),
        ("Skirt", 1),
        ("Sparse infill", 93),
        ("Top surface", 1),
    ]
    .into_iter()
    .collect();
    assert_eq!(features, expected, "feature blocks as slicer_cli writes them");
}
