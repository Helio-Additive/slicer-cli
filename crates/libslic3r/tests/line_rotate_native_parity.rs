//! `Line::rotate(double angle, const Point &center)` (Line.hpp 161, geometry/line.rs `LineRotate`) against the pin
//! (tests/data/line_rotate/gen.cpp): 5,000 lines at three magnitudes, random centres, quarter-turn and random angles.
use libslic3r::geometry::{Line, LineRotate, Point};
use std::io::Read;

#[test]
fn line_rotate_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/line_rotate/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        cases += 1;
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let t: Vec<&str> = lhs.split_ascii_whitespace().skip(1).collect();
        let v: Vec<i64> = t[..6].iter().map(|s| s.parse().unwrap()).collect();
        let angle = f64::from_bits(u64::from_str_radix(t[6], 16).unwrap());
        let mut l = Line::new(Point::new(v[0], v[1]), Point::new(v[2], v[3]));
        let center = Point::new(v[4], v[5]);
        LineRotate::rotate(&mut l, (angle, &center));
        let got = format!("{} {} {} {}", l.a.x, l.a.y, l.b.x, l.b.y);
        if got != rhs.trim() {
            bad += 1;
            if first.len() < 4 {
                first.push(format!("case {cases}: want {} got {got}", rhs.trim()));
            }
        }
    }
    eprintln!("Line::rotate(angle, center): {cases} cases, {bad} differing");
    assert_eq!(cases, 5000);
    assert!(first.is_empty(), "{bad} differing:\n{}", first.join("\n"));
}
