//! eigen-min core/cwise_nullary_op.rs (`Eigen::Vector3d::UnitX()` / `UnitY()` / `UnitZ()`) and its use at Model.cpp
//! 4594, `Eigen::AngleAxisd(rotation, Eigen::Vector3d::UnitZ()).toRotationMatrix()` through geometry/angle_axis.rs,
//! against Eigen 5.0.1 compiled with the engine's flags (tests/data/eigen_unit_z/gen.cpp), bit for bit.
use eigen_min::core::cwise_nullary_op::{unit_x, unit_y, unit_z};
use eigen_min::geometry::angle_axis::AngleAxisd;
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn eigen_unit_z_matches_eigen() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/eigen_unit_z/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let t: Vec<&str> = row.split_ascii_whitespace().collect();
        let r = hd(t[0]);
        let m = AngleAxisd::new(r, unit_z()).to_rotation_matrix();
        let mut got: Vec<u64> = Vec::new();
        for u in [unit_x(), unit_y(), unit_z()] {
            got.extend(u.iter().map(|v| v.to_bits()));
        }
        got.extend(m.iter().flat_map(|row| row.iter().map(|v| v.to_bits())));
        let want: Vec<u64> = t[1..].iter().map(|s| hd(s).to_bits()).collect();
        cases += 1;
        if got != want {
            bad += 1;
            first.get_or_insert(format!("line {}: got {:x?} want {:x?}", ln + 1, got, want));
        }
    }
    eprintln!("eigen UnitZ: {cases} cases, {bad} differ");
    assert_eq!(cases, 3000);
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
