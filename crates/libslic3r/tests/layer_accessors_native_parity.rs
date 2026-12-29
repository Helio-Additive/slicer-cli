//! Layer.hpp's `Layer::id`, `Layer::set_id`, `Layer::bottom_z` (158-169: `print_z - height`) and `zs_from_layers`
//! (411-418: each layer's slice_z as a float) against the C++ at the pin, on 300 lists of 0 to 5 layers.
//!
//! `tests/data/layer_accessors/vectors.txt` is the output of `gen.cpp` beside it; the header of gen.cpp describes the
//! lines. Doubles and floats bit-equal.

use libslic3r::layer::{zs_from_layers, Layer};

#[test]
fn layer_accessors_native_parity() {
    let path = format!("{}/tests/data/layer_accessors/vectors.txt", env!("CARGO_MANIFEST_DIR"));
    let text = std::fs::read_to_string(&path).expect("vectors");
    let d = |s: &str| f64::from_bits(u64::from_str_radix(s, 16).expect("double"));
    let mut cases = 0;
    for (n, line) in text.lines().enumerate() {
        let t: Vec<&str> = line.split_ascii_whitespace().collect();
        let count: usize = t[0].parse().expect("count");
        let mut k = 1;
        let mut layers: Vec<Layer> = Vec::with_capacity(count);
        for i in 0..count {
            let id: usize = t[k].parse().expect("id");
            let (height, print_z, slice_z) = (d(t[k + 1]), d(t[k + 2]), d(t[k + 3]));
            let new_id: usize = t[k + 4].parse().expect("new id");
            assert_eq!(t[k + 5], "|");
            let mut layer = Layer::new(id, 0, height, print_z, slice_z);
            assert_eq!(layer.id(), t[k + 6].parse::<usize>().expect("id()"), "line {n} layer {i}: id");
            layer.set_id(new_id);
            assert_eq!(layer.id(), t[k + 7].parse::<usize>().expect("id() after"), "line {n} layer {i}: set_id");
            assert_eq!(layer.bottom_z().to_bits(), d(t[k + 8]).to_bits(), "line {n} layer {i}: bottom_z");
            layers.push(layer);
            k += 9;
        }
        assert_eq!(t[k], "|", "line {n}");
        k += 1;
        let want: Vec<u32> = t[k..].iter().map(|s| u32::from_str_radix(s, 16).expect("float")).collect();
        let got: Vec<u32> = zs_from_layers(&layers).iter().map(|f| f.to_bits()).collect();
        assert_eq!(got, want, "line {n}: zs_from_layers");
        cases += 1;
    }
    assert_eq!(cases, 300);
}
