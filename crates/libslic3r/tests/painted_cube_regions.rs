//! A painted object has a painting region for every filament of the job (R1028).
//!
//! `tests/data/painted_cube_tagged.3mf` is `painted_cube.3mf`'s cube as a Bambu Studio project
//! (Application `BambuStudio-02.05.01.52`) with eight filaments, two of them painted. The pin's
//! Print::apply gives a painted object a painting region for every filament (PrintApply.cpp
//! 2132-2139: `painting_extruders` = 1..num_extruders), so MultiMaterialSegmentation always finds
//! a region of the colour it asks about (its `assert(out.num_regions > 0)`,
//! MultiMaterialSegmentation.cpp 1572, multi_material_segmentation.rs 4230). This test runs with
//! the engine's debug assertions on: with `PAINTED_REGIONS_EVERY_FILAMENT=0` the port's region list
//! holds the painted filaments only and the assertion fires.
//!
//! Expected: the one-worker slicer_cli's G-code for the file (29,820 lines, 616,677 bytes, its
//! FNV-1a 64 hash), which `target/parity-tools/identical_jobs.sh` holds as `painted-cube`.

use std::path::PathBuf;

fn fnv1a64(bytes: &[u8]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for &b in bytes {
        h ^= u64::from(b);
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    h
}

#[test]
fn painted_cube_with_eight_filaments_slices_as_slicer_cli() {
    let manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let fixture = manifest.join("tests/data/painted_cube_tagged.3mf");
    let out = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("painted_cube_regions.gcode");

    libslic3r::app_slice::slice_3mf_to_gcode(&fixture, None, &out).expect("painted cube should slice");
    let gcode = std::fs::read(&out).expect("read gcode");
    let text = String::from_utf8_lossy(&gcode);
    assert!(text.lines().any(|l| l == "; total layer number: 67"), "slicer_cli prints 67 layers");
    assert_eq!(text.lines().count(), 29_820, "slicer_cli's line count");
    assert_eq!(gcode.len(), 616_677, "slicer_cli's byte count");
    assert_eq!(fnv1a64(&gcode), 0x0424_d91f_ebf2_f50a, "slicer_cli's G-code");
}
