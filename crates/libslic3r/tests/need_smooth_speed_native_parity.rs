//! GCode.cpp's `need_smooth_speed` (7205-7211: this path's smooth_speed exceeds the other's by more than
//! smooth_speed_step, 10) against the C++ at the pin on 2,000 pairs, half of them within a few ulps of the step.
//!
//! `tests/data/need_smooth_speed/vectors.txt` is the output of `gen.cpp` beside it.

use libslic3r::extrusion_entity::{ExtrusionPath, ExtrusionRole};
use libslic3r::g_code::need_smooth_speed;

#[test]
fn need_smooth_speed_native_parity() {
    let path = format!("{}/tests/data/need_smooth_speed/vectors.txt", env!("CARGO_MANIFEST_DIR"));
    let text = std::fs::read_to_string(&path).expect("vectors");
    let d = |s: &str| f64::from_bits(u64::from_str_radix(s, 16).expect("double"));
    let mut cases = 0;
    for (n, line) in text.lines().enumerate() {
        let t: Vec<&str> = line.split_ascii_whitespace().collect();
        assert_eq!(t.len(), 3, "line {n}");
        let mut other = ExtrusionPath::new(ExtrusionRole::Perimeter);
        let mut this = ExtrusionPath::new(ExtrusionRole::Perimeter);
        other.smooth_speed = d(t[0]);
        this.smooth_speed = d(t[1]);
        assert_eq!(need_smooth_speed(&other, &this), t[2] == "1", "line {n}");
        cases += 1;
    }
    assert_eq!(cases, 2000);
}
