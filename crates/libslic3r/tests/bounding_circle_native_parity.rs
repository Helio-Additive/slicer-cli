//! Native parity of libnest2d's placers::boundingCircle / minimizeCircle (nfpplacer.hpp:407-463;
//! arrange::nfpplacer::bounding_circle, over crate::nlopt's subplex) against vectors the pin wrote
//! (tests/data/bounding_circle/gen.cpp): the centre and the radius, bit for bit.
use libslic3r::arrange::nfpplacer::bounding_circle;
use libslic3r::geometry::{ExPolygon, Point, Polygon};
use std::io::Read;

#[test]
fn bounding_circle_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/bounding_circle/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let t: Vec<i64> = lhs.split_ascii_whitespace().skip(1).map(|s| s.parse().unwrap()).collect();
        let n = t[0] as usize;
        let pts: Vec<Point> = (0..n).map(|k| Point::new(t[1 + 2 * k], t[2 + 2 * k])).collect();
        let c = bounding_circle(&ExPolygon::new(Polygon::from_points(pts)));
        let got = format!("{} {} {:016x}", c.center().x, c.center().y, c.radius().to_bits());
        cases += 1;
        if got != rhs.trim() {
            bad += 1;
            if first.len() < 4 {
                first.push(format!("{} | got {got}", row.chars().take(160).collect::<String>()));
            }
        }
    }
    eprintln!("boundingCircle: {cases} cases, {bad} mismatches");
    assert_eq!(cases, 2000);
    assert!(first.is_empty(), "{bad} mismatches:\n{}", first.join("\n"));
}
