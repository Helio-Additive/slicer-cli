//! qhull-min geom_r.rs `qh_getangle` and geom2_r.rs `qh_crossproduct` against qhull 2020.2 as the engine links it
//! (tests/data/angle/gen.cpp, libqhullstatic_r): 4,000 inner products (dimension 2 to 9, 'Rn' in one in four) and
//! 3,000 cross products of random vectors with zeros, signed zeros and exact cancellations, bit for bit.
use qhull_min::geom2_r::qh_crossproduct;
use qhull_min::geom_r::qh_getangle;
use qhull_min::libqhull_r::QhT;
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn angle_matches_qhull() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/angle/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut na, mut nc, mut bad) = (0usize, 0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let (lhs, rhs) = row.split_once(" =").expect("=");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let got = if t[0] == "A" {
            let dim: usize = t[1].parse().unwrap();
            let mut qh = QhT::qh_zero();
            qh.hull_dim = dim as i32;
            qh.RANDOMdist = t[2] == "1";
            qh.last_random = t[3].parse().unwrap();
            qh.RANDOMfactor = hd(t[4]);
            let a: Vec<f64> = (0..dim).map(|k| hd(t[5 + k])).collect();
            let b: Vec<f64> = (0..dim).map(|k| hd(t[5 + dim + k])).collect();
            let ang = qh_getangle(&mut qh, &a, &b);
            na += 1;
            format!(" {:016x} {}", ang.to_bits(), qh.last_random)
        } else {
            let a = [hd(t[1]), hd(t[2]), hd(t[3])];
            let b = [hd(t[4]), hd(t[5]), hd(t[6])];
            let mut r = [0.0; 3];
            qh_crossproduct(3, &a, &b, &mut r);
            nc += 1;
            r.iter().map(|v| format!(" {:016x}", v.to_bits())).collect()
        };
        if got != rhs {
            bad += 1;
            first.get_or_insert(format!("line {}: got{got} want{rhs}", ln + 1));
        }
    }
    eprintln!("angle: {na} inner products, {nc} cross products, {bad} differ");
    assert_eq!((na, nc), (4000, 3000));
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
