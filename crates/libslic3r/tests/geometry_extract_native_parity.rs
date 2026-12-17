//! Geometry.cpp's extract_rotation and its static helpers extract_rotation_matrix, extract_rotation_scale,
//! extract_scale and contains_skew (geometry/geometry.rs) against the pin (tests/data/geometry_extract/gen.cpp):
//! 2,000 assembled transforms (rotations, uniform and non-uniform scales, mirrors) and general matrices with skew,
//! every matrix and angle bit for bit.
use nalgebra::Matrix4;
use libslic3r::geometry::geometry::{contains_skew, extract_rotation, extract_rotation_matrix, extract_rotation_scale, extract_scale};
use std::io::Read;

fn m4(out: &mut String, m: &Matrix4<f64>) {
    for r in 0..4 {
        for c in 0..4 {
            out.push_str(&format!(" {:016x}", m[(r, c)].to_bits()));
        }
    }
}

#[test]
fn geometry_extract_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/geometry_extract/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        cases += 1;
        let (lhs, rhs) = row.split_once(" ->").expect("arrow");
        let v: Vec<f64> = lhs.split_ascii_whitespace().skip(1).map(|s| f64::from_bits(u64::from_str_radix(s, 16).unwrap())).collect();
        let mut t = Matrix4::<f64>::zeros();
        for r in 0..4 {
            for c in 0..4 {
                t[(r, c)] = v[4 * r + c];
            }
        }
        let mut got = String::new();
        m4(&mut got, &extract_rotation_matrix(&t));
        let (rot, sc) = extract_rotation_scale(&t);
        m4(&mut got, &rot);
        m4(&mut got, &sc);
        m4(&mut got, &extract_scale(&t));
        let er = extract_rotation(&t);
        got.push_str(&format!(" {} {:016x} {:016x} {:016x}", contains_skew(&t) as i32, er.x.to_bits(), er.y.to_bits(), er.z.to_bits()));
        if got.trim() != rhs.trim() {
            bad += 1;
            if first.len() < 3 {
                let g: Vec<&str> = got.split_ascii_whitespace().collect();
                let w: Vec<&str> = rhs.split_ascii_whitespace().collect();
                let k = g.iter().zip(w.iter()).position(|(a, b)| a != b).unwrap_or(0);
                first.push(format!("case {cases}: first differing field {k}: want {} got {}", w.get(k).unwrap_or(&"?"), g.get(k).unwrap_or(&"?")));
            }
        }
    }
    eprintln!("Geometry extract_*: {cases} cases, {bad} differing");
    assert_eq!(cases, 2000);
    assert!(first.is_empty(), "{bad} differing:\n{}", first.join("\n"));
}
