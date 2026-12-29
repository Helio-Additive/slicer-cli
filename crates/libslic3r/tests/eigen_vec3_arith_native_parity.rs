//! geometry/point.rs `Point3F::dot`, `Point3F::cross`, `Point3F::length_squared` / `length` / `normalize`,
//! `PointF::dot` and `PointF::cross` (the engine's ports of `Vec3d::dot`, `Vec3d::cross`, `squaredNorm`, `norm`,
//! `normalized`, `Vec2d::dot` and Point.hpp's `cross2`) against Eigen 5.0.1 compiled with the engine's flags
//! (tests/data/eigen_vec3_arith/gen.cpp): 5,000 pairs over twenty decades, near-parallel pairs, zeros; bit for bit.
use libslic3r::geometry::{PointF, Point3F};
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).unwrap())
}
fn d(v: f64) -> String {
    if v.is_nan() { "nan".into() } else { format!("{:016x}", v.to_bits()) }
}
fn norm(s: &str) -> String {
    if hd(s).is_nan() { "nan".into() } else { s.to_string() }
}

#[test]
fn eigen_vec3_arith_matches_eigen() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/eigen_vec3_arith/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let names = ["dot", "cross", "squaredNorm", "norm", "normalized", "dot2", "cross2"];
    let widths = [1usize, 3, 1, 1, 3, 1, 1];
    let mut bad = [0usize; 7];
    let mut rows = 0usize;
    for line in text.lines() {
        rows += 1;
        let (lhs, rhs) = line.split_once(" ->").unwrap();
        let v: Vec<f64> = lhs.split_ascii_whitespace().skip(1).map(hd).collect();
        let a = Point3F { x: v[0], y: v[1], z: v[2] };
        let b = Point3F { x: v[3], y: v[4], z: v[5] };
        let a2 = PointF::new(v[0], v[1]);
        let b2 = PointF::new(v[3], v[4]);
        let c = a.cross(&b);
        let n = a.normalize();
        let got: Vec<Vec<String>> = vec![
            vec![d(a.dot(&b))],
            vec![d(c.x), d(c.y), d(c.z)],
            vec![d(a.length_squared())],
            vec![d(a.length())],
            vec![d(n.x), d(n.y), d(n.z)],
            vec![d(a2.dot(&b2))],
            vec![d(a2.cross(&b2))],
        ];
        let want: Vec<String> = rhs.split_ascii_whitespace().map(norm).collect();
        let mut at = 0;
        for k in 0..7 {
            if got[k][..] != want[at..at + widths[k]] {
                bad[k] += 1;
            }
            at += widths[k];
        }
    }
    for k in 0..7 {
        eprintln!("{}: {} of {rows} equal", names[k], rows - bad[k]);
    }
    assert_eq!(rows, 5000);
    assert_eq!(bad, [0; 7], "Point3F / PointF arithmetic differs from Eigen");
}
