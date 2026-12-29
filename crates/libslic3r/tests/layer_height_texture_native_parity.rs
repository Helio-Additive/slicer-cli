//! Slicing.cpp's `generate_layer_height_texture` (887-985: the layer height colour texture, RGBA cells of the 0th and
//! the 2nd level of detail, and the cell count) against the C++ at the pin on 120 random slicing parameters and layer
//! lists, textures of 4 to 24 rows and columns, with and without the 2nd level.
//!
//! `tests/data/layer_height_texture/vectors.txt.gz` is the output of `gen.cpp` beside it; the header of gen.cpp
//! describes the lines. The cell count and every byte equal.

use libslic3r::slicing::{generate_layer_height_texture, SlicingParams};
use std::io::Read;

#[test]
fn layer_height_texture_native_parity() {
    let path = format!("{}/tests/data/layer_height_texture/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(&path).expect("vectors")).read_to_string(&mut text).expect("gzip");
    let d = |s: &str| f64::from_bits(u64::from_str_radix(s, 16).expect("double"));
    let (mut cases, mut with_lod2) = (0, 0);
    for (n, line) in text.lines().enumerate() {
        let (head, tail) = line.split_once(" | ").expect("separator");
        let t: Vec<&str> = head.split_ascii_whitespace().collect();
        let rows: i32 = t[0].parse().expect("rows");
        let cols: i32 = t[1].parse().expect("cols");
        let lod2 = t[2] == "1";
        with_lod2 += lod2 as usize;
        let mut sp = SlicingParams::default();
        sp.layer_height = d(t[3]);
        sp.min_layer_height = d(t[4]);
        sp.max_layer_height = d(t[5]);
        sp.object_print_z_min = d(t[6]);
        sp.object_print_z_max = d(t[7]);
        let count: usize = t[8].parse().expect("count");
        let layers: Vec<f64> = t[9..9 + count].iter().map(|s| d(s)).collect();
        assert_eq!(9 + count, t.len(), "line {n}: tokens");
        let (ncells, hex) = tail.split_once(' ').expect("cells and bytes");
        let want: Vec<u8> = (0..hex.len() / 2).map(|i| u8::from_str_radix(&hex[2 * i..2 * i + 2], 16).expect("byte")).collect();
        let mut data = vec![0u8; (rows * cols * if lod2 { 5 } else { 4 }) as usize];
        let got_cells = generate_layer_height_texture(&sp, &layers, &mut data, rows, cols, lod2);
        assert_eq!(got_cells, ncells.parse::<i32>().expect("ncells"), "line {n}: cell count");
        let first_bad = data.iter().zip(&want).position(|(a, b)| a != b);
        assert_eq!(data.len(), want.len(), "line {n}: buffer size");
        assert!(first_bad.is_none(), "line {n}: byte {:?} differs ({} vs {})", first_bad, data[first_bad.unwrap_or(0)], want[first_bad.unwrap_or(0)]);
        cases += 1;
    }
    assert_eq!(cases, 240);
    assert!(with_lod2 >= 15, "too few cases with the 2nd level: {with_lod2}");
}
