//! eigen-min eigenvalues/self_adjoint_eigen_solver.rs `SelfAdjointEigenSolver3::compute` (Eigen 5.0.1
//! SelfAdjointEigenSolver<Matrix3d> with eigenvectors, the 3x3 tridiagonalization, makeGivens, the QR steps) against
//! Eigen compiled with the engine's flags (tests/data/eigen_self_adjoint/gen.cpp): 6,000 symmetric matrices
//! (covariances, mixed scales, diagonal, repeated eigenvalues, zero rows and the zero matrix), info, eigenvalues and
//! eigenvectors bit for bit.
use eigen_min::eigenvalues::self_adjoint_eigen_solver::{ComputationInfo, SelfAdjointEigenSolver3};
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn eigen_self_adjoint_matches_eigen() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/eigen_self_adjoint/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut val_bad, mut vec_bad) = (0usize, 0usize, 0usize);
    let mut first: Option<usize> = None;
    for row in text.lines() {
        let t: Vec<&str> = row.split_ascii_whitespace().collect();
        assert_eq!((t[0], t[10]), ("M", "->"));
        let mut m = [[0.0f64; 3]; 3];
        for r in 0..3 {
            for c in 0..3 {
                m[r][c] = hd(t[1 + 3 * r + c]);
            }
        }
        let info_ok = t[11] == "0";
        let want_val: Vec<u64> = (0..3).map(|k| hd(t[12 + k]).to_bits()).collect();
        let want_vec: Vec<u64> = (0..9).map(|k| hd(t[15 + k]).to_bits()).collect();
        cases += 1;
        let s = SelfAdjointEigenSolver3::compute(&m);
        let got_val: Vec<u64> = s.eigenvalues.iter().map(|v| v.to_bits()).collect();
        let got_vec: Vec<u64> = s.eigenvectors.iter().flat_map(|r| r.iter().map(|v| v.to_bits())).collect();
        if got_val != want_val || (s.info == ComputationInfo::Success) != info_ok {
            val_bad += 1;
            first.get_or_insert(cases);
        }
        if got_vec != want_vec {
            vec_bad += 1;
            first.get_or_insert(cases);
        }
    }
    eprintln!("SelfAdjointEigenSolver<Matrix3d>: eigenvalues {} of {cases}, eigenvectors {} of {cases} (first difference {:?})", cases - val_bad, cases - vec_bad, first);
    assert_eq!(cases, 6000);
    assert_eq!((val_bad, vec_bad), (0, 0));
}
