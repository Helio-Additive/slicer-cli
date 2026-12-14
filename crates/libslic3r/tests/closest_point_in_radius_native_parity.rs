//! Native parity of ClosestPointInRadiusLookup (geometry/point.rs, Point.hpp:378-509) over point
//! indices against vectors the pin wrote (tests/data/closest_point_in_radius/gen.cpp): insert,
//! erase of present and absent values, find (value and squared distance) and find_all (values and
//! squared distances in the pin's order), with values the accessor maps to no point.
use libslic3r::geometry::{ClosestPointInRadiusLookup, Point};
use std::io::Read;

#[test]
fn closest_point_in_radius_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/closest_point_in_radius/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut lookups, mut queries, mut found, mut bad) = (0usize, 0usize, 0usize, 0usize);
    let mut first = Vec::new();
    let lines: Vec<&str> = text.lines().collect();
    let mut li = 0usize;
    while li < lines.len() {
        let row = lines[li];
        li += 1;
        lookups += 1;
        let (lhs, rhs) = row.split_once(" ->").expect("arrow");
        let t: Vec<i64> = lhs.split_ascii_whitespace().skip(1).map(|s| s.parse().unwrap()).collect();
        let radius = t[0];
        let n = t[1] as usize;
        let pts: Vec<Point> = (0..n).map(|k| Point::new(t[2 + 2 * k], t[3 + 2 * k])).collect();
        let accessor = |i: &usize| if i % 11 == 10 { None } else { Some(pts[*i]) };
        let mut lookup = ClosestPointInRadiusLookup::new(radius, accessor);
        for i in 0..n {
            lookup.insert(i);
        }
        let mut got = String::new();
        for e in rhs.split_ascii_whitespace() {
            let v: usize = e.split_once(':').unwrap().0.parse().unwrap();
            got.push_str(&format!(" {}:{}", v, lookup.erase(&v) as i32));
        }
        if got.trim() != rhs.trim() {
            bad += 1;
            if first.len() < 4 {
                first.push(format!("lookup {lookups} erase:\n want {}\n got  {}", rhs.trim(), got.trim()));
            }
        }
        while li < lines.len() && lines[li].starts_with('Q') {
            let row = lines[li];
            li += 1;
            queries += 1;
            let (lhs, rhs) = row.split_once(" ->").expect("arrow");
            let t: Vec<i64> = lhs.split_ascii_whitespace().skip(1).map(|s| s.parse().unwrap()).collect();
            let pt = Point::new(t[0], t[1]);
            let f = lookup.find(&pt);
            let all = lookup.find_all(&pt);
            let mut got = match f {
                Some((v, d2)) => {
                    found += 1;
                    format!("{} {:016x}", v, d2.to_bits())
                }
                None => format!("-1 {:016x}", f64::MAX.to_bits()),
            };
            got.push_str(&format!(" | {}", all.len()));
            for (v, d2) in &all {
                got.push_str(&format!(" {} {:016x}", v, d2.to_bits()));
            }
            if got.trim() != rhs.trim() {
                bad += 1;
                if first.len() < 4 {
                    first.push(format!("lookup {lookups} query:\n want {}\n got  {}", rhs.trim(), got.trim()));
                }
            }
        }
    }
    eprintln!("ClosestPointInRadiusLookup: {lookups} lookups, {queries} queries, {found} found, {bad} mismatches");
    assert_eq!((lookups, queries), (200, 6000));
    assert!(first.is_empty(), "{bad} mismatches:\n{}", first.join("\n"));
}
