//! Print.cpp's `convex_outline_gap` (3749-3761: the smallest distance between a vertex of one polygon and an edge of
//! the other, both ways, `unscale_(sqrt(d2))`) against the C++ at the pin on 2,000 pairs of polygons of 1 to 7 points,
//! near each other or apart.
//!
//! `tests/data/convex_outline_gap/vectors.txt.gz` is the output of `gen.cpp` beside it. Doubles bit-equal.

use libslic3r::geometry::{Point, Polygon};
use libslic3r::print::faithful::convex_outline_gap;
use std::io::Read;

fn read_polygon(t: &[&str], k: &mut usize) -> Polygon {
    let count: usize = t[*k].parse().expect("count");
    let pts: Vec<Point> = (0..count)
        .map(|i| Point::new(t[*k + 1 + 2 * i].parse().expect("x"), t[*k + 2 + 2 * i].parse().expect("y")))
        .collect();
    *k += 1 + 2 * count;
    Polygon::from_points(pts)
}

#[test]
fn convex_outline_gap_native_parity() {
    let path = format!("{}/tests/data/convex_outline_gap/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(&path).expect("vectors")).read_to_string(&mut text).expect("gzip");
    let mut cases = 0;
    for (n, line) in text.lines().enumerate() {
        let t: Vec<&str> = line.split_ascii_whitespace().collect();
        assert_eq!(t[0], "G");
        let mut k = 1;
        let a = read_polygon(&t, &mut k);
        let b = read_polygon(&t, &mut k);
        let want = u64::from_str_radix(t[k], 16).expect("double");
        assert_eq!(k + 1, t.len(), "line {n}: tokens");
        assert_eq!(convex_outline_gap(&a, &b).to_bits(), want, "line {n}");
        cases += 1;
    }
    assert_eq!(cases, 2000);
}
