//! Native parity of MultiPoint.cpp's get_extents_rotated (441-470, both overloads: Points and a
//! MultiPoint) under the C++ name, against vectors the pin's code wrote
//! (tests/data/multi_point_extents_rotated/gen.cpp).
use libslic3r::geometry::{BoundingBox, Point, Polyline};
use libslic3r::multi_point::get_extents_rotated;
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

fn bb(v: &mut Vec<i64>, b: &BoundingBox) {
    v.extend([b.is_defined() as i64, b.min.x, b.min.y, b.max.x, b.max.y]);
}

#[test]
fn multi_point_get_extents_rotated_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/multi_point_extents_rotated/vectors.txt.gz", env!("CARGO_MANIFEST_DIR")))
        .expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let n: usize = t[0].parse().unwrap();
        let pts: Vec<Point> = (0..n).map(|k| Point::new(t[1 + 2 * k].parse().unwrap(), t[2 + 2 * k].parse().unwrap())).collect();
        let angle = hexf(t[1 + 2 * n]);
        let mut got = Vec::new();
        bb(&mut got, &get_extents_rotated(&pts, angle));
        bb(&mut got, &get_extents_rotated(&Polyline::from_points(pts.clone()), angle));
        let want: Vec<i64> = rhs.split_ascii_whitespace().map(|x| x.parse().unwrap()).collect();
        cases += 1;
        if got != want {
            bad += 1;
            if first.len() < 3 {
                first.push(format!("{} | got {got:?}", row.chars().take(140).collect::<String>()));
            }
        }
    }
    eprintln!("MultiPoint get_extents_rotated: {cases} cases, {bad} mismatches");
    assert_eq!(cases, 5000);
    assert!(first.is_empty(), "{}", first.join("\n"));
}
