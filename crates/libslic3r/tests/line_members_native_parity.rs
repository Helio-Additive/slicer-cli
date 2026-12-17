//! geometry/line.rs Line::scale, Line::translate, Line::reverse and Line::intersection (line_alg::intersection of
//! Line.hpp 123-148 in double) against the pin (tests/data/line_members/gen.cpp): 4,000 lines at three magnitudes,
//! integer and fractional scale factors, collinear and vertical second lines.
use libslic3r::geometry::{Line, Point};
use std::io::Read;

#[test]
fn line_members_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/line_members/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut hits, mut bad) = (0usize, 0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        cases += 1;
        let (lhs, rhs) = row.split_once(" ->").expect("arrow");
        let t: Vec<&str> = lhs.split_ascii_whitespace().skip(1).collect();
        let v: Vec<i64> = t[..8].iter().map(|s| s.parse().unwrap()).collect();
        let f = f64::from_bits(u64::from_str_radix(t[8], 16).unwrap());
        let tr = Point::new(t[9].parse().unwrap(), t[10].parse().unwrap());
        let l = Line::new(Point::new(v[0], v[1]), Point::new(v[2], v[3]));
        let m = Line::new(Point::new(v[4], v[5]), Point::new(v[6], v[7]));
        let ls = l.scale(f);
        let lt = l.translate(tr);
        let lr = l.reverse();
        let ip = l.intersection(&m);
        hits += ip.is_some() as usize;
        let (hit, ix, iy) = match ip {
            Some(p) => (1, p.x, p.y),
            None => (0, 0, 0),
        };
        let got = format!(
            "{} {} {} {} {} {} {} {} {} {} {} {} {} {} {}",
            ls.a.x, ls.a.y, ls.b.x, ls.b.y, lt.a.x, lt.a.y, lt.b.x, lt.b.y, lr.a.x, lr.a.y, lr.b.x, lr.b.y, hit, ix, iy
        );
        if got != rhs.trim() {
            bad += 1;
            if first.len() < 4 {
                first.push(format!("case {cases} (f {f}): want {} got {got}", rhs.trim()));
            }
        }
    }
    eprintln!("Line members: {cases} cases ({hits} intersect), {bad} differing");
    assert_eq!(cases, 4000);
    assert!(first.is_empty(), "{bad} differing:\n{}", first.join("\n"));
}
