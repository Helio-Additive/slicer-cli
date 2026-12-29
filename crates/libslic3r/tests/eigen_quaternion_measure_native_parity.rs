//! eigen-min geometry/quaternion.rs as Measure.cpp 703-706 uses `Eigen::Quaternion<double>`: `FromTwoVectors(normal,
//! UnitZ)` (set_from_two_vectors), `inverse()` and the product with a vector (mul_vec, `_transformVector`), against
//! Eigen 5.0.1 compiled with the engine's flags (tests/data/eigen_quaternion_measure/gen.cpp), bit for bit.
use eigen_min::geometry::quaternion::Quaterniond;
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn eigen_quaternion_measure_matches_eigen() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/eigen_quaternion_measure/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let t: Vec<&str> = row.split_ascii_whitespace().collect();
        let n = [hd(t[0]), hd(t[1]), hd(t[2])];
        let p = [hd(t[3]), hd(t[4]), hd(t[5])];
        let q = Quaterniond::set_from_two_vectors(&n, &eigen_min::core::cwise_nullary_op::unit_z());
        let qi = q.inverse();
        let r = q.mul_vec(&p);
        let b = qi.mul_vec(&r);
        let got: Vec<u64> = [q.x, q.y, q.z, q.w, qi.x, qi.y, qi.z, qi.w, r[0], r[1], r[2], b[0], b[1], b[2]].iter().map(|v| v.to_bits()).collect();
        let want: Vec<u64> = t[6..20].iter().map(|s| hd(s).to_bits()).collect();
        cases += 1;
        if got != want {
            bad += 1;
            first.get_or_insert(format!("line {}: got {:x?}\nwant {:x?}", ln + 1, got, want));
        }
    }
    eprintln!("eigen quaternion (Measure): {cases} cases, {bad} differ");
    assert_eq!(cases, 4000);
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
