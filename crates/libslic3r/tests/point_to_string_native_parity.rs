//! geometry/point.rs `to_string` (Point.hpp 138-141, the four overloads) and `get_extents` of Points and of
//! VecOfPoints with IncludeBoundary false and true (Point.cpp 251-270) against the pin
//! (tests/data/point_to_string/gen.cpp): 3,000 points of each type (integers up to 2e9, doubles from 1e-3 to 1e12,
//! eighths) and 3,000 sets of 0 to 3 point lists (empty, repeated, vertical and general).
use libslic3r::geometry::{get_extents_points as get_extents, point_to_string as to_string};
use libslic3r::geometry::{BoundingBox, Point, Point3, Point3F, PointF};
use std::io::Read;

fn hb(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).unwrap())
}

fn pb(out: &mut String, bb: &BoundingBox) {
    out.push_str(&format!(" {} {} {} {} {}", bb.is_defined() as i32, bb.min.x, bb.min.y, bb.max.x, bb.max.y));
}

#[test]
fn point_to_string_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/point_to_string/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut rows, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    let mut got_r = String::new();
    for row in text.lines() {
        rows += 1;
        let (tag, rest) = row.split_at(2);
        match tag {
            "T " => {
                let t: Vec<&str> = rest.split(' ').collect();
                let i = |k: usize| -> i64 { t[k].parse().unwrap() };
                let a = Point::new(i(0), i(1));
                let b = PointF::new(hb(t[2]), hb(t[3]));
                let d = Point3::new(i(4), i(5), i(6));
                let e = Point3F::new(hb(t[7]), hb(t[8]), hb(t[9]));
                got_r = format!("{}|{}|{}|{}", to_string(&a), to_string(&b), to_string(&d), to_string(&e));
                continue;
            }
            "R " => {
                if got_r != rest {
                    bad += 1;
                    if first.len() < 4 {
                        first.push(format!("to_string: want {rest} got {got_r}"));
                    }
                }
            }
            _ => {
                let (lhs, rhs) = rest.split_once(" ->").expect("arrow");
                let t: Vec<i64> = lhs.split_ascii_whitespace().map(|s| s.parse().unwrap()).collect();
                let n = t[0] as usize;
                let mut at = 1usize;
                let mut vp: Vec<Vec<Point>> = Vec::new();
                for _ in 0..n {
                    let m = t[at] as usize;
                    vp.push((0..m).map(|k| Point::new(t[at + 1 + 2 * k], t[at + 2 + 2 * k])).collect());
                    at += 1 + 2 * m;
                }
                let firstp: Vec<Point> = vp.first().cloned().unwrap_or_default();
                let mut got = String::new();
                pb(&mut got, &get_extents(&firstp, false));
                pb(&mut got, &get_extents(&firstp, true));
                pb(&mut got, &get_extents(&vp, false));
                pb(&mut got, &get_extents(&vp, true));
                if got.trim() != rhs.trim() {
                    bad += 1;
                    if first.len() < 4 {
                        first.push(format!("get_extents: want {} got {}", rhs.trim(), got.trim()));
                    }
                }
            }
        }
    }
    eprintln!("Point to_string / get_extents: {rows} rows, {bad} differing");
    assert_eq!(rows, 9000);
    assert!(first.is_empty(), "{bad} differing:\n{}", first.join("\n"));
}
