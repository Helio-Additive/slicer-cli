//! foot_pt and Polyline::new_scale (geometry/polyline.rs) and Geometry's contains(ExPolygons, Point)
//! (geometry/geometry.rs) against the pin (tests/data/polyline_foot_pt/gen.cpp): 3,000 cases of each.
use libslic3r::geometry::geometry::contains;
use libslic3r::geometry::{foot_pt, ExPolygon, Point, Polygon, Polyline, Vec2d};
use std::io::Read;

#[test]
fn polyline_foot_pt_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/polyline_foot_pt/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        cases += 1;
        let (lhs, rhs) = row.split_once(" ->").expect("arrow");
        let tag = &lhs[..1];
        let t: Vec<&str> = lhs.split_ascii_whitespace().skip(1).collect();
        let ti = |k: usize| -> i64 { t[k].parse().unwrap() };
        let got = match tag {
            "F" => {
                let n = ti(0) as usize;
                let pl: Vec<Point> = (0..n).map(|k| Point::new(ti(1 + 2 * k), ti(2 + 2 * k))).collect();
                let pt = Point::new(ti(1 + 2 * n), ti(2 + 2 * n));
                let (i, p) = foot_pt(&pl, &pt);
                format!("{} {} {}", i, p.x, p.y)
            }
            "N" => {
                let m = ti(0) as usize;
                let hb = |s: &str| f64::from_bits(u64::from_str_radix(s, 16).unwrap());
                let v: Vec<Vec2d> = (0..m).map(|k| Vec2d::new(hb(t[1 + 2 * k]), hb(t[2 + 2 * k]))).collect();
                let ns = Polyline::new_scale(&v);
                ns.points.iter().map(|p| format!("{} {}", p.x, p.y)).collect::<Vec<_>>().join(" ")
            }
            _ => {
                let ne = ti(0) as usize;
                let mut at = 1usize;
                let mut ring = |at: &mut usize| -> Polygon {
                    let n = ti(*at) as usize;
                    let p = Polygon::from_points((0..n).map(|k| Point::new(ti(*at + 1 + 2 * k), ti(*at + 2 + 2 * k))).collect());
                    *at += 1 + 2 * n;
                    p
                };
                let mut ex: Vec<ExPolygon> = Vec::new();
                for _ in 0..ne {
                    let contour = ring(&mut at);
                    let nh = ti(at) as usize;
                    at += 1;
                    let holes = (0..nh).map(|_| ring(&mut at)).collect();
                    ex.push(ExPolygon { contour, holes });
                }
                let q = Point::new(ti(at), ti(at + 1));
                format!("{}", contains(&ex, &q) as i32)
            }
        };
        if got.trim() != rhs.trim() {
            bad += 1;
            if first.len() < 4 {
                first.push(format!("row {cases} ({tag}): want {} got {}", rhs.trim(), got.trim()));
            }
        }
    }
    eprintln!("foot_pt / new_scale / contains: {cases} rows, {bad} differing");
    assert_eq!(cases, 9000);
    assert!(first.is_empty(), "{bad} differing:\n{}", first.join("\n"));
}
