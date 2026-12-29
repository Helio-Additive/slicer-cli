//! eigen-min core/cwise_nullary_op.rs dynamic-size constructors (`VectorXf::Zero`, `MatrixXf::Zero`,
//! `VectorXf::Ones`, `VectorXi::LinSpaced`) against Eigen 5.0.1 compiled with the engine's flags as Orient.cpp uses them
//! (tests/data/eigen_dynamic_nullary/gen.cpp): every coefficient.
use eigen_min::core::cwise_nullary_op::{matrix_xf_zero, vector_xf_ones, vector_xf_zero, vector_xi_lin_spaced};
use std::io::Read;

#[test]
fn eigen_dynamic_nullary_matches_eigen() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/eigen_dynamic_nullary/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut counts = std::collections::BTreeMap::<String, (usize, usize)>::new();
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let t: Vec<&str> = row.split_ascii_whitespace().collect();
        let fbits = |v: &[f32]| -> Vec<String> { v.iter().map(|x| format!("{:08x}", x.to_bits())).collect() };
        let (got, want): (Vec<String>, Vec<String>) = match t[0] {
            "Z" => (fbits(&vector_xf_zero(t[1].parse().unwrap())), t[2..].iter().map(|s| s.to_string()).collect()),
            "M" => (fbits(&matrix_xf_zero(t[1].parse().unwrap(), t[2].parse().unwrap())), t[3..].iter().map(|s| s.to_string()).collect()),
            "O" => (fbits(&vector_xf_ones(t[1].parse().unwrap())), t[2..].iter().map(|s| s.to_string()).collect()),
            _ => (
                vector_xi_lin_spaced(t[1].parse().unwrap(), t[2].parse().unwrap(), t[3].parse().unwrap()).iter().map(|x| x.to_string()).collect(),
                t[4..].iter().map(|s| s.to_string()).collect(),
            ),
        };
        let e = counts.entry(t[0].to_string()).or_default();
        e.0 += 1;
        if got != want {
            e.1 += 1;
            first.get_or_insert(format!("line {}: got {:?} want {:?}", ln + 1, got, want));
        }
    }
    eprintln!("eigen dynamic nullary: {counts:?}");
    assert_eq!(counts.values().map(|c| c.0).sum::<usize>(), 4000);
    assert!(counts.values().all(|c| c.1 == 0), "{}", first.unwrap_or_default());
}
