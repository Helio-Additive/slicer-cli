//! geometry/circle.rs against Geometry/Circle.hpp / Circle.cpp of the pin (tests/data/geometry_circle/gen.cpp):
//! circle_center of 1,500 triangles (collinear ones included), CircleSq / Circle from two and three points (invalid,
//! valid, contains, contains with epsilon, inflated, make_invalid), and over 1,500 noisy point sets on circles
//! circle_center_taubin_newton and circle_taubin_newton of Vec2ds, smallest_enclosing_circle2_welzl and
//! smallest_enclosing_circle_welzl of Points and circle_center_taubin_newton of Points (R1036), doubles bit for bit
//! (a NaN compared as NaN). The taubin-newton fits are also counted apart (TAUBIN_NEWTON_FMA_PIN in geometry/circle.rs).
use libslic3r::geometry::{circle_center, circle_center_taubin_newton, circle_taubin_newton, smallest_enclosing_circle2_welzl, smallest_enclosing_circle_welzl, Circle, CircleSq};
use libslic3r::geometry::{Point, PointF as Vec2d};
use std::io::Read;

fn hb(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).unwrap())
}
fn b(v: f64) -> String {
    if v.is_nan() {
        "nan".to_string()
    } else {
        format!("{:016x}", v.to_bits())
    }
}
fn pv(out: &mut String, v: &Vec2d) {
    out.push_str(&format!(" {} {}", b(v.x), b(v.y)));
}
fn norm(s: &str) -> String {
    s.split_ascii_whitespace()
        .map(|t| if t.len() == 16 && u64::from_str_radix(t, 16).map(|u| f64::from_bits(u).is_nan()).unwrap_or(false) { "nan".to_string() } else { t.to_string() })
        .collect::<Vec<_>>()
        .join(" ")
}

#[test]
fn geometry_circle_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/geometry_circle/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut rows, mut bad, mut taubin_differing) = (0usize, 0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        rows += 1;
        let (lhs, rhs) = row.split_once(" ->").expect("arrow");
        let t: Vec<&str> = lhs.split_ascii_whitespace().skip(1).collect();
        let mut got = String::new();
        if row.starts_with('C') {
            let v: Vec<f64> = t.iter().map(|s| hb(s)).collect();
            let (a, bb, d, p) = (Vec2d::new(v[0], v[1]), Vec2d::new(v[2], v[3]), Vec2d::new(v[4], v[5]), Vec2d::new(v[6], v[7]));
            let (eps, ie) = (v[8], v[9]);
            pv(&mut got, &circle_center(a, bb, d, eps));
            for s in [CircleSq::from_two_points(a, bb), CircleSq::from_three_points(a, bb, d, eps)].iter() {
                got.push_str(&format!(" {} {} {} {}", s.invalid() as i32, s.valid() as i32, s.contains(p) as i32, s.contains_eps(p, ie * ie) as i32));
                if s.valid() {
                    let si = s.inflated(ie);
                    pv(&mut got, &si.center);
                    got.push_str(&format!(" {}", b(si.radius2)));
                }
            }
            for s in [Circle::from_two_points(a, bb), Circle::from_three_points(a, bb, d, eps)].iter() {
                got.push_str(&format!(" {} {} {} {}", s.invalid() as i32, s.valid() as i32, s.contains(p) as i32, s.contains_eps(p, ie) as i32));
                if s.valid() {
                    let si = s.inflated(ie);
                    pv(&mut got, &si.center);
                    got.push_str(&format!(" {}", b(si.radius)));
                }
            }
            got.push_str(&format!(" {} {}", b(CircleSq::make_invalid().radius2), b(Circle::make_invalid().radius)));
        } else {
            let cycles: usize = t[0].parse().unwrap();
            let v: Vec<f64> = t[1..].iter().map(|s| hb(s)).collect();
            let pts2: Vec<Vec2d> = (0..v.len() / 2).map(|k| Vec2d::new(v[2 * k], v[2 * k + 1])).collect();
            let pts: Vec<Point> = pts2.iter().map(|q| Point::new((q.x * 1000.0).round() as i64, (q.y * 1000.0).round() as i64)).collect();
            pv(&mut got, &circle_center_taubin_newton(&pts2, cycles));
            let ct = circle_taubin_newton(&pts2, cycles);
            pv(&mut got, &ct.center);
            got.push_str(&format!(" {}", b(ct.radius)));
            let w2 = smallest_enclosing_circle2_welzl(&pts, 10.0);
            pv(&mut got, &w2.center);
            got.push_str(&format!(" {}", b(w2.radius2)));
            let w = smallest_enclosing_circle_welzl(&pts);
            pv(&mut got, &w.center);
            got.push_str(&format!(" {}", b(w.radius)));
            // the Points overload (Circle.cpp:11-18 through the hpp container overload), R1036
            let pc: Point = circle_center_taubin_newton(&pts, cycles);
            got.push_str(&format!(" {} {}", pc.x, pc.y));
        }
        // the taubin-newton fits (the first 5 values of an F row) are counted apart, then asserted with the rest
        // (faithful gate TAUBIN_NEWTON_FMA_PIN, R1036)
        if row.starts_with('F') {
            let g: Vec<&str> = got.split_ascii_whitespace().collect();
            let w = norm(rhs.trim());
            let w: Vec<&str> = w.split_ascii_whitespace().collect();
            if g[..5] != w[..5] {
                taubin_differing += 1;
            }
        }
        let (got, want) = (got.trim().to_string(), norm(rhs.trim()));
        if got != want {
            bad += 1;
            if first.len() < 4 {
                first.push(format!("row {rows}:\n want {want}\n got  {got}"));
            }
        }
    }
    eprintln!("Geometry/Circle: {rows} rows, {bad} differing (taubin-newton fits differing: {taubin_differing} of 1500)");
    assert_eq!(rows, 3000);
    assert!(first.is_empty(), "{bad} differing:\n{}", first.join("\n"));
}
