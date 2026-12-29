//! End-to-end multicolour smoke: slice the painted-cube 3MF fixture through
//! the full Tier-1 chain (paint decode → painted regions → MMU segmentation →
//! apply → slice → gcode) and assert the multi-material plumbing held.
//!
//! The fixture (tests/data/painted_cube.3mf) is a 20mm cube whose +X face is
//! painted extruder 1 (`paint_color="4"`) and -X face extruder 2 (`"8"`), with
//! an embedded 2-filament BambuStudio project_settings.config (classic walls).
//!
//! Toolchange emission (campaign layers 5-6) is not wired yet, so the gcode is
//! single-tool — this test guards the segmentation pipeline, the `; filament: N`
//! header, and that fill/walls survive the multi-region split.
//!
//! R1024: the fixture's model file names no `BambuStudio-` Application, so the pin reads it as
//! another program's file, without its settings (bbs_3mf.cpp 2261-2271, 2322-2325), and
//! `slicer_cli` slices it in one colour; `painted_cube_foreign_defaults.rs` holds that arm. This
//! test keeps to the embedded two-filament settings by setting `THREEMF_FOREIGN_VENDOR_DEFAULTS=0`,
//! as a guard of the segmentation pipeline; it is not a comparison with `slicer_cli`.

use std::path::PathBuf;

#[test]
fn painted_cube_slices_end_to_end() {
    // The only test of this binary: set before the first gate is read.
    std::env::set_var("THREEMF_FOREIGN_VENDOR_DEFAULTS", "0");
    // R1047: this arm prints without a prime tower; with PAINTED_NO_TOWER_FLUSH_ORDER the tool plan runs ToolOrdering's
    // filament grouping as the pin does on every print (ToolOrdering.cpp 3536-3543), and the embedded settings carry no
    // nozzle count for it ("No valid nozzle found", FilamentGroup.cpp 1029). The guard keeps the earlier arm.
    std::env::set_var("PAINTED_NO_TOWER_FLUSH_ORDER", "0");
    let manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let fixture = manifest.join("tests/data/painted_cube.3mf");
    let out = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("painted_cube.gcode");

    libslic3r::app_slice::slice_3mf_to_gcode(&fixture, None, &out)
        .expect("painted cube should slice");

    let gcode = std::fs::read_to_string(&out).expect("read gcode");
    let count = |tag: &str| gcode.matches(tag).count();

    // 2-filament config must surface in the header. With HEADER_USED_FILAMENTS_PIN (R943) the
    // header lists the used filaments, 1-based, as GCode.cpp:2646-2655 writes
    // `print.get_slice_used_filaments(false)`; with it =0, the earlier filament count.
    let expected = if libslic3r::faithful_gate("HEADER_USED_FILAMENTS_PIN") {
        "; filament: 1,2\n"
    } else {
        "; filament: 2\n"
    };
    assert!(gcode.contains(expected), "expected {expected:?} header");
    // The multi-region split must not break walls/fill.
    assert!(count("; FEATURE: Outer wall") > 0, "outer walls missing");
    assert!(
        count("; FEATURE: Sparse infill") > 0 || count("; FEATURE: Internal solid infill") > 0,
        "fill missing after painted split"
    );
    assert!(gcode.len() > 100_000, "suspiciously small gcode");

    // Toolchange emission (campaign layers 5-6, Tier-1 bare T-commands): the
    // two painted faces force per-layer tool alternation. The start-gcode
    // template carries a couple of its own T lines, so require clearly more
    // than that — one change per painted layer band at minimum.
    // R1037 SET_EXTRUDER_MULTI_PIN: without a tower the change is GCode::set_extruder (GCode.cpp 8617-8988), whose
    // T line is the template's `T[next_extruder]` (or a bare `T1` the function adds, 8921-8926), not the
    // `T1 ; tool change` of the earlier fallback; both are counted.
    let toolchanges = gcode
        .lines()
        .filter(|l| l.trim_end() == "T1" || (l.starts_with("T1") && l.contains("tool change")))
        .count();
    assert!(
        toolchanges >= 10,
        "expected per-layer T1 toolchanges from the painted split, got {toolchanges}"
    );

    // CONFIG_BLOCK must echo FULL per-filament arrays on multi-material
    // prints — BambuStudio's gcode preview indexes filament_colour /
    // nozzle_temperature by tool id and CRASHES on a 1-element echo next to
    // T1 in the body (observed: loading the Majora rust gcode killed
    // BambuStudio). coStrings join with ';', numeric vectors with ','.
    assert!(
        gcode.contains("; filament_colour = #00AE42;#E28C00"),
        "filament_colour must echo both filaments ;-joined"
    );
    assert!(
        gcode.contains("; filament_diameter = 1.75,1.75"),
        "filament_diameter must echo both filaments ,-joined"
    );
}
