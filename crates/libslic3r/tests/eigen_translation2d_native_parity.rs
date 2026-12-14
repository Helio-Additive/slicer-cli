//! eigen-min geometry/translation.rs (`Eigen::Translation2d` times `Eigen::Rotation2Dd` into a Transform2d, and that
//! transform applied to a point) against Eigen 5.0.1 compiled with the engine's flags as PrintExtents.cpp 144-158
//! writes it (tests/data/eigen_translation2d/gen.cpp): the linear part, the translation and `trafo * p` bit for bit.
//! It also counts where the engine's print_extents.rs apply_trafo (`cos * x - sin * y + tx`, not yet called)
//! differs.
use eigen_min::geometry::rotation_2d::Rotation2Dd;
use eigen_min::geometry::translation::Translation2d;
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}
fn hf(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn eigen_translation2d_matches_eigen() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/eigen_translation2d/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad, mut engine_differs) = (0usize, 0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let t: Vec<&str> = row.split_ascii_whitespace().collect();
        let (x, y, a) = (hd(t[0]), hd(t[1]), hd(t[2]));
        let p = [hf(t[3]) as f64, hf(t[4]) as f64];
        let tr = Translation2d::new(x, y).mul_rotation(&Rotation2Dd::new(a));
        let q = tr.mul_vec(&p);
        let got: Vec<u64> = [tr.linear[0][0], tr.linear[0][1], tr.linear[1][0], tr.linear[1][1], tr.translation[0], tr.translation[1], q[0], q[1]]
            .iter()
            .map(|v| v.to_bits())
            .collect();
        let want: Vec<u64> = t[5..13].iter().map(|s| hd(s).to_bits()).collect();
        // print_extents.rs apply_trafo: cos_a * x - sin_a * y + translation.x, sin_a * x + cos_a * y + translation.y
        let (s, c) = (a.sin(), a.cos());
        let eng = [c * p[0] - s * p[1] + x, s * p[0] + c * p[1] + y];
        if eng[0].to_bits() != want[6] || eng[1].to_bits() != want[7] {
            engine_differs += 1;
        }
        cases += 1;
        if got != want {
            bad += 1;
            first.get_or_insert(format!("line {}: got {:x?} want {:x?}", ln + 1, got, want));
        }
    }
    eprintln!("eigen translation2d: {cases} cases, {bad} differ; print_extents.rs apply_trafo differs in {engine_differs}");
    assert_eq!(cases, 4000);
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
