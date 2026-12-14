//! crates/eigen-min lu/partial_piv_lu.rs against Eigen 5.0.1 (tests/data/eigen_min_partial_piv_lu/gen.cpp, built
//! with the engine's flags): the inverse of the dynamic-size 3x3 block of a Transform3d, as TriangleSelector.cpp 349
//! and 399 compute it (`trafo.matrix().block(0, 0, 3, 3).inverse()`, PartialPivLU), and the float normal matrix
//! those lines make of it (`.transpose().cast<float>()`), on 1,500 transforms (rotations times scalings with
//! mirrors, general, near-singular, integer-valued, singular, pivoting on every column), bit for bit (NaN as NaN).
use eigen_min::lu::partial_piv_lu::PartialPivLu;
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
fn eigen_min_partial_piv_lu_matches_eigen() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/eigen_min_partial_piv_lu/vectors.txt.gz"))
        .expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut rows, mut bad_inv, mut bad_nm, mut shown) = (0usize, 0usize, 0usize, 0usize);
    for line in text.lines() {
        rows += 1;
        let (lhs, rhs) = line.split_once(" ->").expect("arrow");
        let v: Vec<f64> = lhs.split_ascii_whitespace().skip(1).map(hd).collect();
        // the block, column-major as MatrixXd stores it
        let mut cm = [0f64; 9];
        for i in 0..3 {
            for j in 0..3 {
                cm[i + 3 * j] = v[3 * i + j];
            }
        }
        let inv = PartialPivLu::new(3, &cm).inverse();
        let got_inv: Vec<String> = (0..3).flat_map(|i| (0..3).map(move |j| (i, j))).map(|(i, j)| d(inv[i + 3 * j])).collect();
        // `.transpose().cast<float>()`, row by row: nm(i, j) = inv(j, i)
        let got_nm: Vec<String> =
            (0..3).flat_map(|i| (0..3).map(move |j| (i, j))).map(|(i, j)| f(inv[j + 3 * i] as f32)).collect();
        let want: Vec<String> = rhs.split_ascii_whitespace().map(norm).collect();
        if got_inv[..] != want[..9] {
            bad_inv += 1;
            if shown < 6 {
                shown += 1;
                eprintln!("row {rows} inverse: got {got_inv:?} want {:?}", &want[..9]);
            }
        }
        if got_nm[..] != want[9..] {
            bad_nm += 1;
        }
    }
    eprintln!("PartialPivLU inverse: {} of {rows} equal; normal matrix: {} of {rows} equal", rows - bad_inv, rows - bad_nm);
    assert_eq!(rows, 1500);
    assert_eq!((bad_inv, bad_nm), (0, 0), "eigen-min PartialPivLU differs from Eigen");
}
