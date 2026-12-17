//! PrintObject.cpp's `zero_gap_threshold_rad` (658-663: `support_threshold_angle + 1` when positive, else 0, at most
//! 89 degrees, through Geometry::deg2rad) against the C++ at the pin for every angle from -10 to 120.
//!
//! `tests/data/zero_gap_threshold/vectors.txt` is the output of `gen.cpp` beside it. Doubles bit-equal.

use libslic3r::config::ConfigOptionInt;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_object::faithful::zero_gap_threshold_rad;

#[test]
fn zero_gap_threshold_native_parity() {
    let path = format!("{}/tests/data/zero_gap_threshold/vectors.txt", env!("CARGO_MANIFEST_DIR"));
    let text = std::fs::read_to_string(&path).expect("vectors");
    let mut cases = 0;
    for line in text.lines() {
        let (angle, bits) = line.split_once(' ').expect("two fields");
        let angle: i32 = angle.parse().expect("angle");
        let want = u64::from_str_radix(bits, 16).expect("double");
        let mut config = DynamicPrintConfig::new();
        config.set_key_value("support_threshold_angle", Box::new(ConfigOptionInt::with_value(angle)));
        assert_eq!(zero_gap_threshold_rad(&config).to_bits(), want, "angle {angle}");
        cases += 1;
    }
    assert_eq!(cases, 131);
}
