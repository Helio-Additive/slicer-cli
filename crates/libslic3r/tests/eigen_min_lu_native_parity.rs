//! crates/eigen-min against Eigen 5.0.1 as the pin's libslic3r calls it (tests/data/eigen_min_lu/gen.cpp, built with
//! the engine's flags): `Matrix3d::inverse()`, `Matrix3f::inverse()` (lu/inverse_impl.rs), `Matrix3d::determinant()`,
//! `Matrix3f::determinant()` (lu/determinant.rs), `Transform3d::inverse()` of an affine transform
//! (geometry/transform.rs) and `m.inverse() * m1` (core/product_evaluators.rs `mat3_mul`), on 1,500 matrices
//! (well-conditioned, rotations times scalings with mirrors, near-singular, integer-valued, singular), every value
//! bit for bit (a NaN compared as NaN).
use eigen_min::core::product_evaluators::mat3_mul;
use eigen_min::geometry::transform::transform3d_affine_inverse;
use eigen_min::lu::determinant::determinant3;
use eigen_min::lu::inverse_impl::compute_inverse_size3;
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).unwrap())
}
fn d(v: f64) -> String {
    if v.is_nan() {
        "nan".into()
    } else {
        format!("{:016x}", v.to_bits())
    }
}
fn f(v: f32) -> String {
    if v.is_nan() {
        "nan".into()
    } else {
        format!("{:08x}", v.to_bits())
    }
}
fn norm(tok: &str) -> String {
    let nan = match tok.len() {
        16 => u64::from_str_radix(tok, 16).map(|u| f64::from_bits(u).is_nan()).unwrap_or(false),
        8 => u32::from_str_radix(tok, 16).map(|u| f32::from_bits(u).is_nan()).unwrap_or(false),
        _ => false,
    };
    if nan {
        "nan".into()
    } else {
        tok.to_string()
    }
}

#[test]
fn eigen_min_lu_matches_eigen() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/eigen_min_lu/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let names = ["inverse3d", "inverse3f", "determinant3d", "determinant3f", "transform3d_inverse", "inverse_times"];
    let mut bad = [0usize; 6];
    let mut rows = 0usize;
    let mut shown = 0usize;
    for line in text.lines() {
        rows += 1;
        let (lhs, rhs) = line.split_once(" ->").expect("arrow");
        let t: Vec<&str> = lhs.split_ascii_whitespace().skip(2).collect();
        let v: Vec<f64> = t.iter().map(|s| hd(s)).collect();
        let mut m = [[0f64; 3]; 3];
        let mut m1 = [[0f64; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] = v[3 * i + j];
                m1[i][j] = v[9 + 3 * i + j];
            }
        }
        let tr = [v[18], v[19], v[20]];
        let mf = m.map(|r| r.map(|x| x as f32));
        let want: Vec<String> = rhs.split_ascii_whitespace().map(norm).collect();
        let mut got: Vec<Vec<String>> = vec![Vec::new(); 6];
        let inv = compute_inverse_size3(&m);
        got[0] = inv.iter().flatten().map(|&x| d(x)).collect();
        let invf = compute_inverse_size3(&mf);
        got[1] = invf.iter().flatten().map(|&x| f(x)).collect();
        got[2] = vec![d(determinant3(&m))];
        got[3] = vec![f(determinant3(&mf))];
        let t34 = [[m[0][0], m[0][1], m[0][2], tr[0]], [m[1][0], m[1][1], m[1][2], tr[1]], [m[2][0], m[2][1], m[2][2], tr[2]]];
        got[4] = transform3d_affine_inverse(&t34).iter().flatten().map(|&x| d(x)).collect();
        got[5] = mat3_mul(&inv, &m1).iter().flatten().map(|&x| d(x)).collect();
        let mut at = 0;
        for (k, g) in got.iter().enumerate() {
            let w = &want[at..at + g.len()];
            at += g.len();
            if g.as_slice() != w {
                bad[k] += 1;
                if shown < 6 {
                    shown += 1;
                    eprintln!("row {rows} {}: got {g:?} want {w:?}", names[k]);
                }
            }
        }
        assert_eq!(at, want.len(), "row {rows}: field count");
    }
    for k in 0..6 {
        eprintln!("{}: {} of {rows} equal", names[k], rows - bad[k]);
    }
    assert_eq!(rows, 1500);
    assert_eq!(bad, [0; 6], "eigen-min differs from Eigen");
}
