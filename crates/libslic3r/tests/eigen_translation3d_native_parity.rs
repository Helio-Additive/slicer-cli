//! eigen-min geometry/translation.rs (`Eigen::Translation3d` and `Transform3d * Translation3d`, through
//! geometry/transform.rs translate) against Eigen 5.0.1 compiled with the engine's flags as CutUtils.cpp 85-86 composes
//! it (tests/data/eigen_translation3d/gen.cpp): the 4x4 product bit for bit.
use eigen_min::geometry::translation::{transform3d_mul_translation, Translation3d};
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn eigen_translation3d_matches_eigen() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/eigen_translation3d/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let t: Vec<&str> = row.split_ascii_whitespace().collect();
        let m: [[f64; 4]; 4] = std::array::from_fn(|r| std::array::from_fn(|k| hd(t[4 * r + k])));
        let tr = Translation3d::new(hd(t[16]), hd(t[17]), hd(t[18]));
        let p = transform3d_mul_translation(&m, &tr);
        let got: Vec<u64> = p.iter().flat_map(|r| r.iter().map(|v| v.to_bits())).collect();
        let want: Vec<u64> = t[19..35].iter().map(|s| hd(s).to_bits()).collect();
        cases += 1;
        if got != want {
            bad += 1;
            first.get_or_insert(format!("line {}: got {:x?} want {:x?}", ln + 1, got, want));
        }
    }
    eprintln!("eigen translation3d: {cases} cases, {bad} differ");
    assert_eq!(cases, 4000);
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
