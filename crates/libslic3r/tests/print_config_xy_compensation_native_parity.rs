//! R1051 OBJECT_CONFIG_XY_COMPENSATION_PIN / REGION_CONFIG_INFILL_COMBINATION: the settings loader's
//! `PrintObjectConfig::set_deserialize` and `PrintRegionConfig::set_deserialize` against the pin for
//! `xy_hole_compensation`, `xy_contour_compensation` (PrintConfig.hpp:1106-1107), `infill_combination`
//! (PrintConfig.hpp:1214) and the key the pin does not have, `xy_size_compensation`.
//!
//! `tests/data/print_config_xy_compensation/vectors.txt` is the output of `gen.cpp` beside it: the pin's
//! ConfigBase::set_deserialize_nothrow on a DynamicPrintConfig (Config.cpp:606-622) for one to three calls, then
//! StaticPrintConfig::apply into fresh structs. The same calls on the port's DynamicPrintConfig must end the same
//! way (set / refused / threw), and the live structs must hold the pin's values bit for bit.
use libslic3r::config::{ConfigBase, ConfigSubstitutionContext, ForwardCompatibilitySubstitutionRule};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_config::PrintObjectConfig;
use libslic3r::region_config::PrintRegionConfig;

fn unhex(s: &str) -> String {
    if s == "-" {
        return String::new();
    }
    let bytes: Vec<u8> = (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect();
    String::from_utf8(bytes).unwrap()
}

/// A C `%a` double.
fn hexf(s: &str) -> f64 {
    match s {
        "inf" => return f64::INFINITY,
        "-inf" => return f64::NEG_INFINITY,
        "nan" | "-nan" => return f64::NAN,
        _ => {}
    }
    let (neg, s) = match s.strip_prefix('-') {
        Some(rest) => (true, rest),
        None => (false, s),
    };
    let s = s.strip_prefix("0x").expect("hex float");
    let (mantissa, exponent) = s.split_once('p').expect("exponent");
    let (int_part, frac_part) = mantissa.split_once('.').unwrap_or((mantissa, ""));
    let mut value = u64::from_str_radix(int_part, 16).unwrap() as f64;
    let mut scale = 1.0 / 16.0;
    for c in frac_part.chars() {
        value += c.to_digit(16).unwrap() as f64 * scale;
        scale /= 16.0;
    }
    let value = value * 2f64.powi(exponent.parse::<i32>().unwrap());
    if neg { -value } else { value }
}

fn same(a: f64, b: f64) -> bool {
    (a.is_nan() && b.is_nan()) || a.to_bits() == b.to_bits()
}

#[test]
fn print_config_xy_compensation_native_parity() {
    let path = format!("{}/tests/data/print_config_xy_compensation/vectors.txt", env!("CARGO_MANIFEST_DIR"));
    let text = std::fs::read_to_string(path).expect("vectors");
    let mut cases = 0usize;
    let mut failures: Vec<String> = Vec::new();
    for line in text.lines() {
        let mut t = line.split(' ');
        assert_eq!(t.next(), Some("C"), "{line}");
        let n: usize = t.next().unwrap().parse().unwrap();
        let steps: Vec<(String, String)> =
            (0..n).map(|_| (t.next().unwrap().to_string(), unhex(t.next().unwrap()))).collect();
        assert_eq!(t.next(), Some("|"), "{line}");
        let outcome = t.next().unwrap();
        let (hole, contour) = (hexf(t.next().unwrap()), hexf(t.next().unwrap()));
        let combination = t.next().unwrap() == "1";

        // The live structs, as the settings loader fills them (app_slice.rs load_bambustudio_settings).
        let mut object = PrintObjectConfig::default();
        let mut region = PrintRegionConfig::default();
        // The port's DynamicPrintConfig through the same ConfigBase call as the pin's.
        let mut dynamic = DynamicPrintConfig::default();
        let mut ctxt = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::Enable);
        let mut got = String::new();
        for (key, value) in &steps {
            object.set_deserialize(key, value);
            region.set_deserialize(key, value);
            got.push(match dynamic.set_deserialize_nothrow(key, value, &mut ctxt, false) {
                Ok(true) => 'T',
                Ok(false) => 'F',
                Err(_) => 'X',
            });
        }
        cases += 1;
        if got != outcome
            || !same(object.xy_hole_compensation, hole)
            || !same(object.xy_contour_compensation, contour)
            || region.infill_combination != combination
        {
            failures.push(format!(
                "{steps:?}: outcome {got} (pin {outcome}), hole {:?} (pin {hole:?}), contour {:?} (pin {contour:?}), \
                 infill_combination {} (pin {combination})",
                object.xy_hole_compensation, object.xy_contour_compensation, region.infill_combination
            ));
        }
    }
    assert!(cases >= 800, "only {cases} cases");
    assert!(failures.is_empty(), "{} of {cases} cases differ:\n{}", failures.len(), failures[..failures.len().min(20)].join("\n"));
    eprintln!("print_config_xy_compensation: {cases} cases");
}
