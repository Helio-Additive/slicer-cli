//! CGAL 5.4's `SDF_calculation::remove_outliers_and_calculate_sdf_value` against CGAL on the
//! (distance, weight) lists of tests/data/sdf_outliers/gen.cpp, bit for bit.

use std::io::Read;

use cgal_min::surface_mesh_segmentation::internal::sdf_calculation::remove_outliers_and_calculate_sdf_value;

fn hexf(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn sdf_outliers_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/sdf_outliers/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut n_cases = 0usize;
    for line in text.lines() {
        let t: Vec<&str> = line.split(' ').collect();
        assert_eq!(t[0], "R");
        let n: usize = t[1].parse().unwrap();
        let mut rd: Vec<(f64, f64)> = (0..n).map(|k| (hexf(t[2 + 2 * k]), hexf(t[3 + 2 * k]))).collect();
        let r = remove_outliers_and_calculate_sdf_value(&mut rd);
        assert_eq!(format!("{:x}", r.to_bits()), t[3 + 2 * n], "{line}");
        n_cases += 1;
    }
    eprintln!("sdf_outliers_native_parity: {n_cases} lists, all equal");
    assert_eq!(n_cases, 6000);
}
