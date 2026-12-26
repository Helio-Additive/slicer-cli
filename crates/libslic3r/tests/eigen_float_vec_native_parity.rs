//! crates/eigen-min core/dot.rs float kernels (`dot3f`, `squared_norm3f`, `norm3f`, `normalized3f`, `dot2f`,
//! `squared_norm2f`, `norm2f`) against Eigen 5.0.1 compiled with the engine's flags (tests/data/eigen_float_vec/gen.cpp:
//! the Vec3f / Vec2f reductions SeamPlacer.cpp and GCodeProcessor.cpp evaluate), 5,000 pairs, bit for bit. Also counts
//! nalgebra's own `dot` / `norm` on the same inputs: its norms equal Eigen's, its Vector3f dot does not.
use eigen_min::core::dot::{dot2f, dot3f, norm2f, norm3f, normalized3f, squared_norm2f, squared_norm3f};
use std::io::Read;

fn hf(s: &str) -> u32 {
    u32::from_str_radix(s, 16).unwrap()
}
fn norm_bits(u: u32) -> u32 {
    if f32::from_bits(u).is_nan() { 0x7fc0_0000 } else { u }
}

#[test]
fn eigen_float_vec_matches_eigen() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/eigen_float_vec/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let names = ["squaredNorm3", "norm3", "dot3", "normalized3", "(a-b).norm3", "squaredNorm2", "norm2", "dot2", "(a-b).norm2"];
    let widths = [1usize, 1, 1, 3, 1, 1, 1, 1, 1];
    let mut bad = [0usize; 9];
    let (mut rows, mut nalgebra_dot3_bad, mut nalgebra_norm3_bad, mut nalgebra_dn3_bad) = (0usize, 0usize, 0usize, 0usize);
    for line in text.lines() {
        rows += 1;
        let (lhs, rhs) = line.split_once(" ->").unwrap();
        let v: Vec<f32> = lhs.split_ascii_whitespace().skip(1).map(|s| f32::from_bits(hf(s))).collect();
        let (a, b) = ([v[0], v[1], v[2]], [v[3], v[4], v[5]]);
        let d = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
        let (a2, b2, d2) = ([a[0], a[1]], [b[0], b[1]], [a[0] - b[0], a[1] - b[1]]);
        let z = normalized3f(&a);
        let got: Vec<Vec<u32>> = vec![
            vec![squared_norm3f(&a).to_bits()],
            vec![norm3f(&a).to_bits()],
            vec![dot3f(&a, &b).to_bits()],
            z.iter().map(|x| x.to_bits()).collect(),
            vec![norm3f(&d).to_bits()],
            vec![squared_norm2f(&a2).to_bits()],
            vec![norm2f(&a2).to_bits()],
            vec![dot2f(&a2, &b2).to_bits()],
            vec![norm2f(&d2).to_bits()],
        ];
        let want: Vec<u32> = rhs.split_ascii_whitespace().map(hf).map(norm_bits).collect();
        let mut at = 0;
        for k in 0..9 {
            let g: Vec<u32> = got[k].iter().map(|u| norm_bits(*u)).collect();
            if g[..] != want[at..at + widths[k]] {
                bad[k] += 1;
            }
            at += widths[k];
        }
        let na = nalgebra::Vector3::new(a[0], a[1], a[2]);
        let nb = nalgebra::Vector3::new(b[0], b[1], b[2]);
        if norm_bits(na.dot(&nb).to_bits()) != want[2] {
            nalgebra_dot3_bad += 1;
        }
        if norm_bits(na.norm().to_bits()) != want[1] {
            nalgebra_norm3_bad += 1;
        }
        if norm_bits((na - nb).norm().to_bits()) != want[6] {
            nalgebra_dn3_bad += 1;
        }
    }
    for k in 0..9 {
        eprintln!("{}: {} of {rows} equal", names[k], rows - bad[k]);
    }
    eprintln!(
        "nalgebra: dot3 {} of {rows}, norm3 {} of {rows}, (a-b).norm3 {} of {rows} equal",
        rows - nalgebra_dot3_bad,
        rows - nalgebra_norm3_bad,
        rows - nalgebra_dn3_bad
    );
    assert_eq!(rows, 5000);
    assert_eq!(bad, [0; 9], "eigen-min float kernels differ from Eigen");
    assert_eq!((nalgebra_norm3_bad, nalgebra_dn3_bad), (0, 0), "nalgebra's Vector3f norm differs from Eigen's");
}
