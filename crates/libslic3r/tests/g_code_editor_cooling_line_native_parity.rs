//! GCodeEditor.hpp 71-103 `CoolingLine`: the three `adjustable` overloads (here `adjustable_legacy(bool)`,
//! `adjustable()`, `adjustable_with_features(AdjustableFeatureType)`), `total_time`, `total_length` and `total_time_max`
//! against the pin.
//!
//! The vectors (`tests/data/g_code_editor_cooling_line/vectors.txt`, 1,800 lines: type flags, the line's float fields as
//! bits, the feature set, the bool argument, then the pin's results) come from
//! `tests/data/g_code_editor_cooling_line/gen.cpp`, which builds the pin's own CoolingLine. Every result must be equal.

use libslic3r::gcode::g_code_editor::{AdjustableFeatureType, CoolingLine};

fn f(hex: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(hex, 16).unwrap())
}

#[test]
fn cooling_line_methods_match_pin() {
    let text = include_str!(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/g_code_editor_cooling_line/vectors.txt"));
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut adjustable_counts = [0usize; 3];
    for line in text.lines() {
        let t: Vec<&str> = line.split_whitespace().collect();
        let mut l = CoolingLine::new(t[0].parse().unwrap(), 0, 0);
        l.time = f(t[1]);
        l.time_max = f(t[2]);
        l.adjustable_time = f(t[3]);
        l.adjustable_time_max = f(t[4]);
        l.non_adjustable_time = f(t[5]);
        l.adjustable_length = f(t[6]);
        l.non_adjustable_length = f(t[7]);
        let feat: u32 = t[8].parse().unwrap();
        let features = match feat {
            0 => AdjustableFeatureType::NONE,
            1 => AdjustableFeatureType::EXTERNAL_PERIMETERS,
            2 => AdjustableFeatureType::FIRST_INTERNAL_PERIMETERS,
            _ => AdjustableFeatureType::EXTERNAL_PERIMETERS | AdjustableFeatureType::FIRST_INTERNAL_PERIMETERS,
        };
        let ext = t[9] == "1";
        let got = (
            l.adjustable_legacy(ext) as i32,
            l.adjustable() as i32,
            l.adjustable_with_features(features) as i32,
            l.total_time().to_bits(),
            l.total_length().to_bits(),
            l.total_time_max().to_bits(),
        );
        let want = (
            t[10].parse::<i32>().unwrap(),
            t[11].parse::<i32>().unwrap(),
            t[12].parse::<i32>().unwrap(),
            u32::from_str_radix(t[13], 16).unwrap(),
            u32::from_str_radix(t[14], 16).unwrap(),
            u32::from_str_radix(t[15], 16).unwrap(),
        );
        for (k, v) in [want.0, want.1, want.2].into_iter().enumerate() {
            adjustable_counts[k] += v as usize;
        }
        if got != want {
            if bad < 5 {
                eprintln!("case {}: {:?} vs pin {:?}", cases, got, want);
            }
            bad += 1;
        }
        cases += 1;
    }
    eprintln!("CoolingLine: {} cases (adjustable true: {:?}), {} differ", cases, adjustable_counts, bad);
    assert_eq!(cases, 1800);
    assert!(adjustable_counts.iter().all(|&c| c > 100));
    assert_eq!(bad, 0);
}
