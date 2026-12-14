//! eigen-min geometry/aligned_box.rs (`Eigen::AlignedBox` as AABBTreeIndirect.hpp uses it: AlignedBox<float, 3>,
//! AlignedBox<double, 3>, AlignedBox<coord_t, 2>) against Eigen 5.0.1 compiled with the engine's flags
//! (tests/data/eigen_aligned_box/gen.cpp): extend(point), extend(box), diagonal(), contains(point), contains(box),
//! intersects(box) and squaredExteriorDistance(point), bit for bit, on boxes and points with signed zeros and NaNs.
use eigen_min::geometry::aligned_box::{AlignedBox, BoxScalar};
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

fn run<S: BoxScalar, const N: usize>(t: &[&str], parse: fn(&str) -> S, show: fn(S) -> String) -> Vec<String> {
    let v = |o: usize| -> [S; N] { std::array::from_fn(|k| parse(t[1 + o * N + k])) };
    let (mn, mx, p, mn2, mx2) = (v(0), v(1), v(2), v(3), v(4));
    let b = AlignedBox::new(mn, mx);
    let c = AlignedBox::new(mn2, mx2);
    let mut e1 = b;
    e1.extend_point(&p);
    let mut e2 = b;
    e2.extend_box(&c);
    let mut out: Vec<String> = Vec::new();
    for a in [e1.min, e1.max, e2.min, e2.max, b.diagonal()] {
        out.extend(a.iter().map(|&x| show(x)));
    }
    out.push((b.contains_point(&p) as i32).to_string());
    out.push((b.contains_box(&c) as i32).to_string());
    out.push((b.intersects(&c) as i32).to_string());
    out.push(show(b.squared_exterior_distance(&p)));
    out
}

#[test]
fn eigen_aligned_box_matches_eigen() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/eigen_aligned_box/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut counts = std::collections::BTreeMap::<&str, (usize, usize)>::new();
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let t: Vec<&str> = row.split_ascii_whitespace().collect();
        let tag = t[0];
        let (got, n) = match tag {
            "F3" => (run::<f32, 3>(&t, hf, |x| format!("{:08x}", x.to_bits())), 3),
            "D3" => (run::<f64, 3>(&t, hd, |x| format!("{:016x}", x.to_bits())), 3),
            "I2" => (run::<i64, 2>(&t, hi, |x| format!("{:016x}", x as u64)), 2),
            _ => panic!("tag {tag}"),
        };
        let want: Vec<String> = t[1 + 5 * n..].iter().map(|s| s.to_string()).collect();
        let e = counts.entry(tag).or_default();
        e.0 += 1;
        if got != want {
            e.1 += 1;
            first.get_or_insert(format!("line {}: {tag}\n got {:?}\nwant {:?}", ln + 1, got, want));
        }
    }
    eprintln!("eigen aligned box: {counts:?}");
    assert_eq!(counts.values().map(|c| c.0).sum::<usize>(), 12000);
    assert!(counts.values().all(|c| c.1 == 0), "{}", first.unwrap_or_default());
}
