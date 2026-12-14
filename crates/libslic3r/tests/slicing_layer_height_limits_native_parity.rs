//! Slicing.cpp's layer height limits of a nozzle against the C++ at the pin: the inline
//! `min_layer_height_from_nozzle` / `max_layer_height_from_nozzle` over a PrintConfig (Slicing.cpp 31-45) and
//! `Slicing::min_layer_height_from_nozzle` / `Slicing::max_layer_height_from_nozzle` over a DynamicPrintConfig whose
//! three vectors are nullable floats (48-61), for one to three nozzles, heights 0 (the defaults' arm) or 0.001 to
//! 1.2 mm, every nozzle index.
//!
//! `tests/data/slicing_layer_height_limits/vectors.txt.gz` is the output of `gen.cpp` beside it; the header of gen.cpp
//! describes the lines. Doubles bit-equal.

use libslic3r::config::{ConfigOptionFloats, ConfigOptionFloatsNullable};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::slicing::{max_layer_height_from_nozzle, min_layer_height_from_nozzle, Slicing};
use std::io::Read;

fn d(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("double"))
}

#[test]
fn slicing_layer_height_limits_native_parity() {
    let path = format!("{}/tests/data/slicing_layer_height_limits/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(&path).expect("vectors")).read_to_string(&mut text).expect("gzip");
    let mut cases = 0;
    for (line_no, line) in text.lines().enumerate() {
        let t: Vec<&str> = line.split_ascii_whitespace().collect();
        let n: usize = t[0].parse().expect("count");
        let values = |k: usize| -> Vec<f64> { t[1 + k * n..1 + (k + 1) * n].iter().map(|s| d(s)).collect() };
        let (mins, maxs, nozzles) = (values(0), values(1), values(2));
        // PrintConfig: the plain float vectors.
        let mut pc = DynamicPrintConfig::new();
        pc.set_key_value("min_layer_height", Box::new(ConfigOptionFloats::from_values(mins.clone())));
        pc.set_key_value("max_layer_height", Box::new(ConfigOptionFloats::from_values(maxs.clone())));
        pc.set_key_value("nozzle_diameter", Box::new(ConfigOptionFloats::from_values(nozzles.clone())));
        // DynamicPrintConfig: nullable float vectors, as opt_float_nullable reads them.
        let mut dc = DynamicPrintConfig::new();
        dc.set_key_value("min_layer_height", Box::new(ConfigOptionFloatsNullable::from_values(mins)));
        dc.set_key_value("max_layer_height", Box::new(ConfigOptionFloatsNullable::from_values(maxs)));
        dc.set_key_value("nozzle_diameter", Box::new(ConfigOptionFloatsNullable::from_values(nozzles)));
        let mut k = 1 + 3 * n;
        for idx in 1..=n as i32 {
            let want: Vec<u64> = t[k..k + 4].iter().map(|s| d(s).to_bits()).collect();
            let got = [
                min_layer_height_from_nozzle(&pc, idx).to_bits(),
                max_layer_height_from_nozzle(&pc, idx).to_bits(),
                Slicing::min_layer_height_from_nozzle(&dc, idx).to_bits(),
                Slicing::max_layer_height_from_nozzle(&dc, idx).to_bits(),
            ];
            assert_eq!(got.to_vec(), want, "line {line_no} nozzle {idx}");
            k += 4;
        }
        assert_eq!(k, t.len(), "line {line_no}: tokens left");
        cases += 1;
    }
    assert_eq!(cases, 1000);
}
