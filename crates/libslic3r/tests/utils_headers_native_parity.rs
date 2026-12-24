//! utils.rs header_slic3r_generated / header_gcodeviewer_generated against the pin's (utils.cpp 1148-1156, the
//! app names and SLIC3R_VERSION of the slicer_cli build; tests/data/utils_headers/gen.cpp).
mod pin_vectors;

use libslic3r::utils::{header_gcodeviewer_generated, header_slic3r_generated};

#[test]
fn utils_headers_match_the_pin() {
    let text = pin_vectors::read_pin_vectors("utils_headers/vectors.txt");
    let mut rows = 0;
    for row in text.lines() {
        let (tag, want) = row.split_once(' ').expect("tag");
        let got = if tag == "S" { header_slic3r_generated() } else { header_gcodeviewer_generated() };
        assert_eq!(got, want, "{tag}");
        rows += 1;
    }
    assert_eq!(rows, 2);
}
