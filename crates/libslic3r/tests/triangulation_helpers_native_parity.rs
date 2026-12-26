//! Triangulation.cpp's helpers in `namespace priv` (38-66) against the pin's
//! (tests/data/triangulation_helpers/gen.cpp): `has_bidirectional_constrained`, `is_unique` and
//! `has_self_intersection` on 400 generated point and half-edge sets.

use std::io::Read;

use libslic3r::geometry::Point;
use libslic3r::triangulation::{has_bidirectional_constrained, has_self_intersection, is_unique};

#[test]
fn triangulation_helpers_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/triangulation_helpers/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut cases = 0usize;
    for line in text.lines() {
        let mut t = line.split(' ');
        let mut next = || t.next().expect("token");
        assert_eq!(next(), "p");
        let n: usize = next().parse().unwrap();
        let points: Vec<Point> = (0..n)
            .map(|_| {
                let x: i64 = next().parse().unwrap();
                let y: i64 = next().parse().unwrap();
                Point::new(x, y)
            })
            .collect();
        assert_eq!(next(), "e");
        let m: usize = next().parse().unwrap();
        let he: Vec<(u32, u32)> = (0..m).map(|_| (next().parse().unwrap(), next().parse().unwrap())).collect();
        assert_eq!(next(), "b");
        let b = next() == "1";
        assert_eq!(next(), "u");
        let u = next() == "1";
        assert_eq!(next(), "s");
        let s = next() == "1";
        assert_eq!(has_bidirectional_constrained(&he), b, "case {cases}: has_bidirectional_constrained");
        assert_eq!(is_unique(&points), u, "case {cases}: is_unique");
        assert_eq!(has_self_intersection(&points, &he), s, "case {cases}: has_self_intersection: {line}");
        cases += 1;
    }
    assert_eq!(cases, 400);
}
