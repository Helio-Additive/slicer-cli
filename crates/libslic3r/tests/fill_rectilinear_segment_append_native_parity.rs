//! FillRectilinear.cpp's `polygon_segment_append` (84-97: the polygon's points from seg1 up to, not including, seg2,
//! wrapping around the end) and `polygon_segment_append_reversed` (103-117: the points between seg1 and seg2 walked
//! backward) against the C++ at the pin, appended to an output that may already hold points.
//!
//! `tests/data/fill_rectilinear_segment_append/vectors.txt.gz` is the output of `gen.cpp` beside it; the header of
//! gen.cpp describes the lines.

use libslic3r::fill::fill_rectilinear::{polygon_segment_append, polygon_segment_append_reversed};
use libslic3r::geometry::{Point, Polygon};
use std::io::Read;

/// `<n> <x y>*` from `t[*k..]`.
fn read_points(t: &[i64], k: &mut usize) -> Vec<Point> {
    let count = t[*k] as usize;
    let pts = (0..count).map(|i| Point::new(t[*k + 1 + 2 * i], t[*k + 2 + 2 * i])).collect();
    *k += 1 + 2 * count;
    pts
}

#[test]
fn fill_rectilinear_segment_append_native_parity() {
    let path = format!("{}/tests/data/fill_rectilinear_segment_append/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(&path).expect("vectors")).read_to_string(&mut text).expect("gzip");
    let mut cases = 0;
    for (n, line) in text.lines().enumerate() {
        let (head, tail) = line.split_once(" |").expect("separator");
        let a: Vec<i64> = head.split_ascii_whitespace().map(|s| s.parse().expect("integer")).collect();
        let b: Vec<i64> = tail.split_ascii_whitespace().map(|s| s.parse().expect("integer")).collect();
        let (reversed, seg1, seg2) = (a[0] == 1, a[1] as usize, a[2] as usize);
        let mut k = 3;
        let polygon = Polygon::from_points(read_points(&a, &mut k));
        let mut out = read_points(&a, &mut k);
        assert_eq!(k, a.len(), "line {n}: tokens left before the separator");
        let mut kb = 0;
        let want = read_points(&b, &mut kb);
        assert_eq!(kb, b.len(), "line {n}: tokens left after the separator");
        if reversed {
            polygon_segment_append_reversed(&mut out, &polygon, seg1, seg2);
        } else {
            polygon_segment_append(&mut out, &polygon, seg1, seg2);
        }
        assert_eq!(out, want, "line {n}: reversed {reversed} seg1 {seg1} seg2 {seg2}");
        cases += 1;
    }
    assert_eq!(cases, 2000);
}
