//! Two file-static helpers of Model.cpp against the pin (R1048): auto_extruder_id (Model.cpp:919-926) and
//! get_real_filament_id (:4182-4189, over CONST_FILAMENTS, :58-91).
//!
//! `tests/data/model_static_helpers/vectors.txt` is the output of `gen.cpp` beside it, which compiles the
//! pin's Model.cpp into itself and links the engine's libslic3r.
use libslic3r::model::{auto_extruder_id, get_real_filament_id};

fn text(s: &str) -> String {
    if s == "-" {
        return String::new();
    }
    let bytes: Vec<u8> = (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect();
    String::from_utf8(bytes).unwrap()
}

#[test]
fn model_static_helpers_match_the_pin() {
    let vectors = std::fs::read_to_string(format!(
        "{}/tests/data/model_static_helpers/vectors.txt",
        env!("CARGO_MANIFEST_DIR")
    ))
    .expect("vectors");
    let (mut ext, mut fil) = (0, 0);
    for line in vectors.lines() {
        let t: Vec<&str> = line.split(' ').collect();
        match t[0] {
            "ext" => {
                let max_extruders: u32 = t[1].parse().unwrap();
                let mut cntr: u32 = t[2].parse().unwrap();
                let out = auto_extruder_id(max_extruders, &mut cntr);
                assert_eq!((out.to_string(), cntr.to_string()), (t[4].to_string(), t[5].to_string()), "{line}");
                ext += 1;
            }
            "fil" => {
                let mut result = String::from("unchanged");
                get_real_filament_id(t[1].parse().unwrap(), &mut result);
                assert_eq!(result, text(t[2]), "{line}");
                fil += 1;
            }
            other => panic!("unknown line kind {other}"),
        }
    }
    assert_eq!((ext, fil), (708, 256));
}
