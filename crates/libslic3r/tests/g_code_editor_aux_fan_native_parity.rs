//! GCodeEditor.cpp 360-375 `calc_aux_fan_speed` against the pin.
//!
//! The vectors (`tests/data/g_code_editor_aux_fan/vectors.txt`, 6,000 cases: layer id, target speed, initial-layer
//! speed, initial layers, full-speed layer, result) come from `tests/data/g_code_editor_aux_fan/gen.cpp`, which
//! includes the pin's GCodeEditor.cpp and calls its static function. Every result must be equal.

use libslic3r::gcode::g_code_editor::calc_aux_fan_speed;

#[test]
fn calc_aux_fan_speed_matches_pin() {
    let text = include_str!(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/g_code_editor_aux_fan/vectors.txt"));
    let mut cases = 0usize;
    let mut bad = 0usize;
    let mut ramped = 0usize;
    for line in text.lines() {
        let v: Vec<i64> = line.split_whitespace().map(|t| t.parse().unwrap()).collect();
        let (layer_id, target, initial, initial_layers, full_speed_layer, want) =
            (v[0] as usize, v[1] as i32, v[2] as i32, v[3] as i32, v[4] as i32, v[5] as i32);
        let got = calc_aux_fan_speed(layer_id, target, initial, initial_layers, full_speed_layer);
        if (layer_id as i32) >= initial_layers && (layer_id as i32) + 1 < full_speed_layer && full_speed_layer > initial_layers {
            ramped += 1;
        }
        if got != want {
            if bad < 5 {
                eprintln!("case {}: {:?} -> {} (pin {})", cases, &v[..5], got, want);
            }
            bad += 1;
        }
        cases += 1;
    }
    eprintln!("calc_aux_fan_speed: {} cases ({} on the ramp), {} differ", cases, ramped, bad);
    assert_eq!(cases, 6000);
    assert!(ramped > 1000);
    assert_eq!(bad, 0);
}
