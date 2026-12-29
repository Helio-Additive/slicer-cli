//! eigen-min core/vectorwise_op.rs (`colwise().sum()` / `colwise().mean()` of a column-major MatrixXd, through
//! core/redux.rs redux_sum_f64_from, and `rowwise() - mean`) against Eigen 5.0.1 compiled with the engine's flags as
//! TextureToColor/ColorUtils.cpp 1181-1182 writes it (tests/data/eigen_colwise_mean/gen.cpp), bit for bit.
use eigen_min::core::vectorwise_op::{colwise_mean_xd, colwise_sum_xd, rowwise_sub_xd};
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn eigen_colwise_mean_matches_eigen() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/eigen_colwise_mean/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let t: Vec<&str> = row.split_ascii_whitespace().collect();
        let n: usize = t[0].parse().unwrap();
        let data: Vec<f64> = t[1..1 + 3 * n].iter().map(|s| hd(s)).collect();
        let s = colwise_sum_xd(&data, n, 3);
        let m = colwise_mean_xd(&data, n, 3);
        let c = rowwise_sub_xd(&data, n, 3, &m);
        let got: Vec<u64> = s.iter().chain(m.iter()).chain(c.iter()).map(|v| v.to_bits()).collect();
        let want: Vec<u64> = t[1 + 3 * n..].iter().map(|x| hd(x).to_bits()).collect();
        cases += 1;
        if got != want {
            bad += 1;
            first.get_or_insert(format!("line {} (n {n}): got {:x?} want {:x?}", ln + 1, got, want));
        }
    }
    eprintln!("eigen colwise mean: {cases} cases, {bad} differ");
    assert_eq!(cases, 3000);
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
