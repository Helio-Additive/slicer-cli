//! eigen-min geometry/hyperplane.rs (`Eigen::Hyperplane` 3-d and 2-d) and geometry/parametrized_line.rs
//! (`Eigen::ParametrizedLine` 3-d) against Eigen 5.0.1 compiled with the engine's flags as Measure.cpp uses them
//! (tests/data/eigen_hyperplane/gen.cpp): every value bit for bit, per method.
use eigen_min::geometry::hyperplane::{Hyperplane2d, Hyperplane3d};
use eigen_min::geometry::parametrized_line::ParametrizedLine3d;
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn eigen_hyperplane_and_parametrized_line_match_eigen() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/eigen_hyperplane/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let names = ["offset", "signed", "abs", "proj", "proj", "proj", "dir", "dir", "dir", "lproj", "lproj", "lproj", "ldist", "lparam", "lpt", "lpt", "lpt", "pointAt", "pointAt", "pointAt"];
    let names2 = ["n1", "n1", "off1", "n2", "n2", "off2", "inter", "inter"];
    let mut bad = std::collections::BTreeMap::<&str, usize>::new();
    let (mut np, mut nl) = (0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let t: Vec<&str> = row.split_ascii_whitespace().collect();
        let v = |o: usize| -> [f64; 3] { [hd(t[o]), hd(t[o + 1]), hd(t[o + 2])] };
        let (got, want, nm): (Vec<f64>, Vec<f64>, &[&str]) = if t[0] == "P" {
            np += 1;
            let (n, e, p, a, b) = (v(1), v(4), v(7), v(10), v(13));
            let h = Hyperplane3d::new(&n, &e);
            let l = ParametrizedLine3d::through(&a, &b);
            let q = h.projection(&p);
            let lp = l.projection(&p);
            let ip = l.intersection_point(&h);
            let at = l.point_at(0.37);
            let got = vec![
                h.offset,
                h.signed_distance(&p),
                h.abs_distance(&p),
                q[0], q[1], q[2],
                l.direction[0], l.direction[1], l.direction[2],
                lp[0], lp[1], lp[2],
                l.distance(&p),
                l.intersection_parameter(&h),
                ip[0], ip[1], ip[2],
                at[0], at[1], at[2],
            ];
            (got, t[16..36].iter().map(|s| hd(s)).collect(), &names)
        } else {
            nl += 1;
            let w = |o: usize| -> [f64; 2] { [hd(t[o]), hd(t[o + 1])] };
            let (h1, h2) = (Hyperplane2d::through(&w(1), &w(3)), Hyperplane2d::through(&w(5), &w(7)));
            let x = h1.intersection(&h2);
            let got = vec![h1.normal[0], h1.normal[1], h1.offset, h2.normal[0], h2.normal[1], h2.offset, x[0], x[1]];
            (got, t[9..17].iter().map(|s| hd(s)).collect(), &names2)
        };
        for k in 0..got.len() {
            if got[k].to_bits() != want[k].to_bits() {
                *bad.entry(nm[k]).or_default() += 1;
                first.get_or_insert(format!("line {} {}: {} got {:016x} want {:016x}", ln + 1, t[0], nm[k], got[k].to_bits(), want[k].to_bits()));
            }
        }
    }
    eprintln!("eigen hyperplane: {np} plane / line cases, {nl} 2-d line pairs; differences {bad:?}");
    assert_eq!(np + nl, 8000);
    assert!(bad.is_empty(), "{}", first.unwrap_or_default());
}
