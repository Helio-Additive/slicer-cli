//! Slicing.cpp / Slicing.hpp against the pin: `SlicingParameters::object_print_z_height`, `to_base_layer_height`,
//! `to_layer_height_limit`, `equal_layering`, `smooth_height_profile`, `adjust_layer_height_profile` (the four
//! actions), `generate_object_layers`, `adjust_layer_series_to_align_object_height`, `check_object_layers_fixed`
//! and `custom_layer_heights_within_limits`.
//!
//! `tests/data/slicing/vectors.txt.gz` is the output of `gen.cpp` beside it, which links the engine's libslic3r and
//! calls the pin's functions on 400 generated slicing parameters (with and without a raft, grid subdivision 1-3,
//! multiplier 1-2) and layer height profiles of 2 to 8 points within the parameters' limits; the header comment
//! there says how it is built. Every double is compared by its bits.

use libslic3r::slicing::{
    adjust_layer_height_profile, adjust_layer_series_to_align_object_height, check_object_layers_fixed,
    custom_layer_heights_within_limits, equal_layering, generate_object_layers, smooth_height_profile,
    HeightProfileSmoothingParams, LayerHeightEditActionType, SlicingParams,
};
use std::io::Read;

fn read_vectors() -> String {
    let path = format!("{}/tests/data/slicing/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let file = std::fs::File::open(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    text
}

struct Tokens<'a>(std::str::SplitWhitespace<'a>);

impl<'a> Tokens<'a> {
    fn new(line: &'a str, tag: &str) -> Self {
        let mut it = line.split_whitespace();
        assert_eq!(it.next(), Some(tag), "line {line:.40}");
        Tokens(it)
    }
    fn word(&mut self) -> &'a str {
        self.0.next().expect("token")
    }
    fn f(&mut self) -> f64 {
        f64::from_bits(u64::from_str_radix(self.word(), 16).expect("hex"))
    }
    fn i(&mut self) -> i64 {
        self.word().parse().expect("int")
    }
    fn b(&mut self) -> bool {
        self.i() != 0
    }
    fn vec(&mut self) -> Vec<f64> {
        let n = self.i() as usize;
        (0..n).map(|_| self.f()).collect()
    }
}

fn params(t: &mut Tokens) -> SlicingParams {
    let mut p = SlicingParams::zero_initialized();
    p.valid = true;
    p.base_raft_layers = t.i() as usize;
    p.interface_raft_layers = t.i() as usize;
    p.base_raft_layer_height = t.f();
    p.interface_raft_layer_height = t.f();
    p.contact_raft_layer_height = t.f();
    p.layer_height = t.f();
    p.layer_grid_subdivision = t.i() as i32;
    p.layer_grid_multiplier = t.i() as i32;
    p.single_diameter_layering = t.b();
    p.min_layer_height = t.f();
    p.max_layer_height = t.f();
    p.max_suport_layer_height = t.f();
    p.first_print_layer_height = t.f();
    p.first_object_layer_height = t.f();
    p.first_object_layer_bridging = t.b();
    p.soluble_interface = t.b();
    p.gap_raft_object = t.f();
    p.gap_object_support = t.f();
    p.gap_support_object = t.f();
    p.raft_base_top_z = t.f();
    p.raft_interface_top_z = t.f();
    p.raft_contact_top_z = t.f();
    p.object_print_z_min = t.f();
    p.object_print_z_max = t.f();
    p
}

fn bits(v: &[f64]) -> Vec<u64> {
    v.iter().map(|x| x.to_bits()).collect()
}

#[test]
fn slicing_matches_the_pin() {
    let text = read_vectors();
    let mut lines = text.lines();
    let mut cases = 0usize;
    let mut counts = [0usize; 10];
    let mut bad = [0usize; 10];
    let names = ["helpers", "equal_layering", "smooth_height_profile", "adjust_layer_height_profile",
        "generate_object_layers", "adjust_layer_series_to_align_object_height", "check_object_layers_fixed",
        "custom_layer_heights_within_limits", "", ""];
    while let Some(line) = lines.next() {
        let p = params(&mut Tokens::new(line, "P"));
        cases += 1;
        // H h object_print_z_height to_base_layer_height(h) to_layer_height_limit(h)
        let mut t = Tokens::new(lines.next().unwrap(), "H");
        let h = t.f();
        counts[0] += 1;
        if p.object_print_z_height().to_bits() != t.f().to_bits()
            || p.to_base_layer_height(h).to_bits() != t.f().to_bits()
            || p.to_layer_height_limit(h).to_bits() != t.f().to_bits()
        {
            bad[0] += 1;
        }
        let q = params(&mut Tokens::new(lines.next().unwrap(), "P"));
        let mut t = Tokens::new(lines.next().unwrap(), "E");
        counts[1] += 1;
        if equal_layering(&p, &q) != t.b() {
            bad[1] += 1;
        }
        let profile = Tokens::new(lines.next().unwrap(), "R").vec();
        // S radius keep_min result
        let mut t = Tokens::new(lines.next().unwrap(), "S");
        let sp = HeightProfileSmoothingParams::with_params(t.i() as u32, t.b());
        counts[2] += 1;
        if bits(&smooth_height_profile(&profile, &p, &sp)) != bits(&t.vec()) {
            bad[2] += 1;
        }
        for action in [LayerHeightEditActionType::Increase, LayerHeightEditActionType::Decrease,
            LayerHeightEditActionType::Reduce, LayerHeightEditActionType::Smooth]
        {
            let mut t = Tokens::new(lines.next().unwrap(), "A");
            assert_eq!(t.i(), action as i64);
            let (z, delta, band) = (t.f(), t.f(), t.f());
            let mut lp = profile.clone();
            adjust_layer_height_profile(&p, &mut lp, z, delta, band, action);
            counts[3] += 1;
            if bits(&lp) != bits(&t.vec()) {
                bad[3] += 1;
            }
        }
        let mut t = Tokens::new(lines.next().unwrap(), "G");
        let expected_layers = t.vec();
        // The precise-z flag is not in the file: the generator picked it at random, so take whichever arm matches.
        let plain = generate_object_layers(&p, &profile, false);
        let precise = generate_object_layers(&p, &profile, true);
        counts[4] += 1;
        let layers = if bits(&plain) == bits(&expected_layers) {
            plain
        } else if bits(&precise) == bits(&expected_layers) {
            precise
        } else {
            bad[4] += 1;
            expected_layers.clone()
        };
        // L object_print_z_max ok series
        let mut t = Tokens::new(lines.next().unwrap(), "L");
        let mut moved = p.clone();
        moved.object_print_z_max = t.f();
        let ok = t.b();
        let mut series = layers.clone();
        let got_ok = if series.len() >= 2 { adjust_layer_series_to_align_object_height(&moved, &mut series) } else { false };
        counts[5] += 1;
        if got_ok != ok || bits(&series) != bits(&t.vec()) {
            bad[5] += 1;
        }
        // C fixed profile
        let mut t = Tokens::new(lines.next().unwrap(), "C");
        let fixed_expected = t.b();
        let fixed = t.vec();
        counts[6] += 1;
        if check_object_layers_fixed(&p, &fixed) != fixed_expected {
            bad[6] += 1;
        }
        // W result profile ranges (lo hi layer_height)*
        let mut t = Tokens::new(lines.next().unwrap(), "W");
        let within = t.b();
        let use_profile = t.vec();
        let desc = t.vec();
        let mut ranges = libslic3r::model::TLayerConfigRanges::new();
        for r in desc.chunks(3) {
            let mut config = libslic3r::model::ModelConfig::default();
            config.set_key_value("layer_height", Box::new(libslic3r::config::ConfigOptionFloat::with_value(r[2])));
            ranges.insert((ordered_float::OrderedFloat(r[0]), ordered_float::OrderedFloat(r[1])), config);
        }
        counts[7] += 1;
        if custom_layer_heights_within_limits(&p, &use_profile, &ranges) != within {
            bad[7] += 1;
        }
    }
    assert_eq!(cases, 400);
    for i in 0..8 {
        println!("{}: {} of {} equal", names[i], counts[i] - bad[i], counts[i]);
    }
    assert_eq!(bad, [0; 10], "cases differing per function: {bad:?}");
}
