//! eigen-min core/redux.rs (`maxCoeff()` / `minCoeff()`: max_coeff2/3, min_coeff2/3, max_coeff_i64, min_coeff_i64)
//! and core/visitor.rs (`maxCoeff(&index)` / `minCoeff(&index)`) against Eigen 5.0.1 on the pin's Point.hpp types
//! compiled with the engine's flags (tests/data/eigen_coeff_redux/gen.cpp), as FillAdaptive.cpp 492 / 1305 / 1489,
//! AABBTreeIndirect.hpp 140, MeshRaycast.cpp 33, MeshDiagnostics.cpp 118 and Measure.cpp 72 call them: values and
//! indices bit for bit on vectors with signed zeros, NaNs, infinities and repeats.
use eigen_min::core::redux::{max_coeff2, max_coeff3, max_coeff_i64, min_coeff2, min_coeff3, min_coeff_i64};
use eigen_min::core::visitor::{max_coeff_index, min_coeff_index};
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}
fn hf(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).expect("hex"))
}
fn hi(s: &str) -> i64 {
    u64::from_str_radix(s, 16).expect("hex") as i64
}

#[test]
fn eigen_coeff_redux_matches_eigen() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/eigen_coeff_redux/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut counts = std::collections::BTreeMap::<&str, (usize, usize)>::new();
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let t: Vec<&str> = row.split_ascii_whitespace().collect();
        let tag = t[0];
        let d = |x: f64| format!("{:016x}", x.to_bits());
        let f = |x: f32| format!("{:08x}", x.to_bits());
        let i = |x: i64| format!("{:016x}", x as u64);
        let got: Vec<String> = match tag {
            "D2" => {
                let a = [hd(t[1]), hd(t[2])];
                let (mx, ix) = max_coeff_index(&a);
                let (mn, im) = min_coeff_index(&a);
                vec![d(max_coeff2(&a)), d(min_coeff2(&a)), d(mx), ix.to_string(), d(mn), im.to_string()]
            }
            "D3" => {
                let a = [hd(t[1]), hd(t[2]), hd(t[3])];
                let (mx, ix) = max_coeff_index(&a);
                let (mn, im) = min_coeff_index(&a);
                vec![d(max_coeff3(&a)), d(min_coeff3(&a)), d(mx), ix.to_string(), d(mn), im.to_string()]
            }
            "F2" => {
                let a = [hf(t[1]), hf(t[2])];
                let (mx, ix) = max_coeff_index(&a);
                let (mn, im) = min_coeff_index(&a);
                vec![f(max_coeff2(&a)), f(min_coeff2(&a)), f(mx), ix.to_string(), f(mn), im.to_string()]
            }
            "F3" => {
                let a = [hf(t[1]), hf(t[2]), hf(t[3])];
                let (mx, ix) = max_coeff_index(&a);
                let (mn, im) = min_coeff_index(&a);
                vec![f(max_coeff3(&a)), f(min_coeff3(&a)), f(mx), ix.to_string(), f(mn), im.to_string()]
            }
            "I2" => {
                let a = [hi(t[1]), hi(t[2])];
                let (mx, ix) = max_coeff_index(&a);
                let (mn, im) = min_coeff_index(&a);
                vec![i(max_coeff_i64(&a)), i(min_coeff_i64(&a)), i(mx), ix.to_string(), i(mn), im.to_string()]
            }
            "I3" => {
                let a = [hi(t[1]), hi(t[2]), hi(t[3])];
                let (mx, ix) = max_coeff_index(&a);
                let (mn, im) = min_coeff_index(&a);
                vec![i(max_coeff_i64(&a)), i(min_coeff_i64(&a)), i(mx), ix.to_string(), i(mn), im.to_string()]
            }
            _ => panic!("tag {tag}"),
        };
        let n: usize = tag[1..].parse().unwrap();
        let want: Vec<String> = t[1 + n..].iter().map(|s| s.to_string()).collect();
        let e = counts.entry(tag).or_default();
        e.0 += 1;
        if got != want {
            e.1 += 1;
            first.get_or_insert(format!("line {}: {tag}\n got {:?}\nwant {:?}", ln + 1, got, want));
        }
    }
    eprintln!("eigen coeff redux: {counts:?}");
    assert_eq!(counts.values().map(|c| c.0).sum::<usize>(), 18000);
    assert!(counts.values().all(|c| c.1 == 0), "{}", first.unwrap_or_default());
}
