//! Native parity of the Line member overloads distance_to_squared(point), distance_to_squared(point,
//! closest_point) and distance_to_infinite_squared(point, closest_point) (Line.hpp:167-170) under their
//! C++ names (trait LineMemberDistances), against vectors the pin's code wrote
//! (tests/data/line_member_distances/gen.cpp): the distances bit-equal and the closest points equal.
use libslic3r::geometry::LineMemberDistances;
use libslic3r::geometry::{Line, Point};
use std::io::Read;

fn hexf(s: &str) -> f64 {
    let (neg, body) = match s.strip_prefix('-') {
        Some(b) => (true, b),
        None => (false, s),
    };
    let body = body.strip_prefix("0x").expect("hex float");
    let (mant, exp) = body.split_once('p').expect("exponent");
    let (int_part, frac_part) = mant.split_once('.').unwrap_or((mant, ""));
    let mut v = u64::from_str_radix(int_part, 16).unwrap() as f64;
    let mut scale = 1.0 / 16.0;
    for c in frac_part.chars() {
        v += c.to_digit(16).unwrap() as f64 * scale;
        scale /= 16.0;
    }
    let v = v * 2f64.powi(exp.parse::<i32>().unwrap());
    if neg {
        -v
    } else {
        v
    }
}

#[test]
fn line_member_distances_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/line_member_distances/vectors.txt.gz", env!("CARGO_MANIFEST_DIR")))
        .expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    for line in text.lines() {
        let (lhs, rhs) = line.split_once(" -> ").expect("arrow");
        let v: Vec<i64> = lhs.split_ascii_whitespace().map(|t| t.parse().unwrap()).collect();
        let w: Vec<&str> = rhs.split_ascii_whitespace().collect();
        let l = Line::new(Point::new(v[0], v[1]), Point::new(v[2], v[3]));
        let p = Point::new(v[4], v[5]);
        let d2 = LineMemberDistances::distance_to_squared(&l, &p, None);
        let mut cl = Point::new(0, 0);
        let d2c = LineMemberDistances::distance_to_squared(&l, &p, Some(&mut cl));
        let mut ci = Point::new(0, 0);
        let di2 = LineMemberDistances::distance_to_infinite_squared(&l, &p, &mut ci);
        let ok = d2.to_bits() == hexf(w[0]).to_bits()
            && d2c.to_bits() == hexf(w[1]).to_bits()
            && cl == Point::new(w[2].parse().unwrap(), w[3].parse().unwrap())
            && di2.to_bits() == hexf(w[4]).to_bits()
            && ci == Point::new(w[5].parse().unwrap(), w[6].parse().unwrap());
        cases += 1;
        if !ok {
            bad += 1;
            if first.len() < 3 {
                first.push(format!("{line} | got {d2:?} {d2c:?} {cl:?} {di2:?} {ci:?}"));
            }
        }
    }
    eprintln!("Line member distances: {cases} cases, {bad} mismatches");
    assert_eq!(cases, 20_000);
    assert!(first.is_empty(), "{}", first.join("\n"));
}
