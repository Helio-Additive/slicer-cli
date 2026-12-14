//! eigen-min geometry/rotation_2d.rs (`Rotation2Df`, `Rotation2Dd`: `toRotationMatrix()` and the product with a
//! 2-vector) against Eigen 5.0.1 compiled with the engine's flags (tests/data/eigen_rotation2d/gen.cpp), as
//! GCode.cpp 409 / 763 / 1424, Print.cpp 3097 / 3964 / 4075, PrintExtents.cpp 146 and TriangleMesh.cpp write them:
//! 4,000 float cases (the matrix, `R * v`, `R * v + t`) and 4,000 double cases (the matrix, `R * v`), bit for bit.
use eigen_min::geometry::rotation_2d::{Rotation2Dd, Rotation2Df};
use std::io::Read;

fn hf(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).expect("hex"))
}

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn eigen_rotation2d_matches_eigen() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/eigen_rotation2d/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut nf, mut nd, mut bad_f, mut bad_d) = (0usize, 0usize, 0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let t: Vec<&str> = row.split_ascii_whitespace().collect();
        if t[0] == "F" {
            let (a, v, tr) = (hf(t[1]), [hf(t[2]), hf(t[3])], [hf(t[4]), hf(t[5])]);
            let r = Rotation2Df::new(a);
            assert_eq!(r.angle().to_bits(), a.to_bits());
            let m = r.to_rotation_matrix();
            let p = r.mul_vec(&v);
            let got: Vec<u32> = [m[0][0], m[0][1], m[1][0], m[1][1], p[0], p[1], p[0] + tr[0], p[1] + tr[1]].iter().map(|x| x.to_bits()).collect();
            let want: Vec<u32> = t[6..14].iter().map(|x| hf(x).to_bits()).collect();
            nf += 1;
            if got != want {
                bad_f += 1;
                first.get_or_insert(format!("line {}: got {:x?} want {:x?}", ln + 1, got, want));
            }
        } else {
            assert_eq!(t[0], "D");
            let (a, v) = (hd(t[1]), [hd(t[2]), hd(t[3])]);
            let r = Rotation2Dd::new(a);
            let m = r.to_rotation_matrix();
            let p = r.mul_vec(&v);
            let got: Vec<u64> = [m[0][0], m[0][1], m[1][0], m[1][1], p[0], p[1]].iter().map(|x| x.to_bits()).collect();
            let want: Vec<u64> = t[4..10].iter().map(|x| hd(x).to_bits()).collect();
            nd += 1;
            if got != want {
                bad_d += 1;
                first.get_or_insert(format!("line {}: got {:x?} want {:x?}", ln + 1, got, want));
            }
        }
    }
    eprintln!("eigen_rotation2d: float {nf} cases, {bad_f} differ; double {nd} cases, {bad_d} differ");
    assert_eq!((nf, nd), (4000, 4000));
    assert_eq!((bad_f, bad_d), (0, 0), "{}", first.unwrap_or_default());
}
