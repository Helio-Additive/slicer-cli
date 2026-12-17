//! Native parity of Point.hpp's turn90_ccw (:272), has_duplicate_successive_points (:331-337),
//! has_duplicate_successive_points_closed (:341-344) and both apply overloads (:603-619, a value and an
//! optional, for double and int) against vectors the pin's code wrote (tests/data/point_small_helpers).
use libslic3r::geometry::{has_duplicate_successive_points, has_duplicate_successive_points_closed, point_apply, turn90_ccw, MinMax, Point};
use std::io::Read;

fn hb(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).unwrap())
}

fn hx(v: f64) -> String {
    format!("{:016x}", v.to_bits())
}

#[test]
fn point_small_helpers_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/point_small_helpers/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut counts = std::collections::BTreeMap::<String, usize>::new();
    let (mut bad, mut first) = (0usize, Vec::new());
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        *counts.entry(t[0].to_string()).or_default() += 1;
        let got = match t[0] {
            "D" => {
                let n: usize = t[1].parse().unwrap();
                let pts: Vec<Point> = (0..n).map(|k| Point::new(t[2 + 2 * k].parse().unwrap(), t[3 + 2 * k].parse().unwrap())).collect();
                format!("{} {}", has_duplicate_successive_points(&pts) as i32, has_duplicate_successive_points_closed(&pts) as i32)
            }
            "T" => {
                let q = turn90_ccw(Point::new(t[1].parse().unwrap(), t[2].parse().unwrap()));
                format!("{} {}", q.x, q.y)
            }
            "A" => {
                let (v, lim, has) = (hb(t[1]), MinMax { min: hb(t[2]), max: hb(t[3]) }, t[4] == "1");
                let mut v1 = v;
                let r1 = point_apply(&mut v1, &lim);
                let mut o = if has { Some(v) } else { None };
                let r2 = point_apply(&mut o, &lim);
                format!("{} {} | {} {} {}", r1 as i32, hx(v1), r2 as i32, o.is_some() as i32, hx(o.unwrap_or(0.0)))
            }
            "I" => {
                let v: i32 = t[1].parse().unwrap();
                let lim = MinMax { min: t[2].parse::<i32>().unwrap(), max: t[3].parse::<i32>().unwrap() };
                let has = t[4] == "1";
                let mut v1 = v;
                let r1 = point_apply(&mut v1, &lim);
                let mut o = if has { Some(v) } else { None };
                let r2 = point_apply(&mut o, &lim);
                format!("{} {} | {} {} {}", r1 as i32, v1, r2 as i32, o.is_some() as i32, o.unwrap_or(0))
            }
            k => panic!("tag {k}"),
        };
        if got != rhs {
            bad += 1;
            if first.len() < 4 {
                first.push(format!("{row} | got {got}"));
            }
        }
    }
    eprintln!("Point helpers: {counts:?}, {bad} mismatches");
    assert_eq!(counts.values().sum::<usize>(), 12000);
    assert!(first.is_empty(), "{}", first.join("\n"));
}
