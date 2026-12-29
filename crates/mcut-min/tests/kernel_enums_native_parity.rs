//! kernel.h's status / location enumerations, kernel.cpp's `to_string` overloads and preproc.cpp's
//! `convert` overloads against the libmcut.a the engine links (tests/data/kernel_enums/gen.cpp).

use mcut_min::kernel::*;
use mcut_min::preproc::{convert_frag_location, convert_patch_location, convert_status};

#[test]
fn kernel_enums_native_parity() {
    let text = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/kernel_enums/vectors.txt")).expect("vectors");
    let mut want: Vec<String> = Vec::new();
    for v in [status_t::SUCCESS, status_t::INVALID_SRC_MESH, status_t::INVALID_CUT_MESH, status_t::INVALID_MESH_INTERSECTION, status_t::GENERAL_POSITION_VIOLATION, status_t::DETECTED_FLOATING_POLYGON] {
        want.push(format!("S {} {} {}", v as i32, to_string_status(v), convert_status(v)));
    }
    for v in [cm_patch_location_t::INSIDE, cm_patch_location_t::OUTSIDE, cm_patch_location_t::UNDEFINED] {
        want.push(format!("P {} {} {}", v as i32, to_string_patch_location(v), convert_patch_location(v)));
    }
    for v in [sm_frag_location_t::ABOVE, sm_frag_location_t::BELOW, sm_frag_location_t::UNDEFINED] {
        want.push(format!("F {} {} {}", v as i32, to_string_frag_location(v), convert_frag_location(v)));
    }
    for v in [cm_patch_winding_order_t::DEFAULT, cm_patch_winding_order_t::REVERSE] {
        want.push(format!("W {} {}", v as i32, to_string_winding_order(v)));
    }
    let got: Vec<&str> = text.lines().collect();
    assert_eq!(got.len(), want.len());
    for (g, w) in got.iter().zip(want.iter()) {
        assert_eq!(*g, w.as_str());
    }
}
