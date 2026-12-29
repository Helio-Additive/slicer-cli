//! eigen-min as Emboss.cpp 1959-1961 uses `Eigen::AngleAxis` (AngleAxis<double>): `view_rot.matrix()` (angle_axis.rs
//! to_rotation_matrix), `.inverse()` (lu/inverse_impl.rs compute_inverse_size3) times a vector
//! (core/product_evaluators.rs mat3_mul_vec) and `normalize()` (core/dot.rs normalized3), against Eigen 5.0.1 compiled
//! with the engine's flags (tests/data/eigen_angleaxis_emboss/gen.cpp), bit for bit.
use eigen_min::core::dot::normalized3;
use eigen_min::core::product_evaluators::mat3_mul_vec;
use eigen_min::geometry::angle_axis::AngleAxisd;
use eigen_min::lu::inverse_impl::compute_inverse_size3;
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn eigen_angleaxis_emboss_matches_eigen() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/eigen_angleaxis_emboss/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let t: Vec<&str> = row.split_ascii_whitespace().collect();
        let angle = hd(t[0]);
        let axis = [hd(t[1]), hd(t[2]), hd(t[3])];
        let up = [hd(t[4]), hd(t[5]), hd(t[6])];
        let m = AngleAxisd::new(angle, axis).to_rotation_matrix();
        let w = normalized3(&mat3_mul_vec(&compute_inverse_size3(&m), &up));
        let got: Vec<u64> = m.iter().flat_map(|r| r.iter().map(|v| v.to_bits())).chain(w.iter().map(|v| v.to_bits())).collect();
        let want: Vec<u64> = t[7..19].iter().map(|s| hd(s).to_bits()).collect();
        cases += 1;
        if got != want {
            bad += 1;
            first.get_or_insert(format!("line {}: got {:x?}\nwant {:x?}", ln + 1, got, want));
        }
    }
    eprintln!("eigen AngleAxis (Emboss): {cases} cases, {bad} differ");
    assert_eq!(cases, 4000);
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
