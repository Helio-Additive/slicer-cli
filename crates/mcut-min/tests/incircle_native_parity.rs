//! shewchuk.c's adaptive `incircle` against the libmcut.a the engine links, bit for bit, on the
//! points of tests/data/incircle/gen.cpp (cocircular, ulp-nudged, repeated and collinear cases).

use std::io::Read;

fn hexf(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn incircle_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/incircle/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut n, mut zeros) = (0usize, 0usize);
    for line in text.lines() {
        let t: Vec<&str> = line.split(' ').collect();
        assert_eq!(t[0], "ic");
        let p = |k: usize| [hexf(t[1 + 2 * k]), hexf(t[2 + 2 * k])];
        let r = mcut_min::shewchuk::incircle(&p(0), &p(1), &p(2), &p(3));
        assert_eq!(format!("{:x}", r.to_bits()), t[9], "{line}");
        if r == 0.0 {
            zeros += 1;
        }
        n += 1;
    }
    eprintln!("incircle_native_parity: {n} cases ({zeros} exactly cocircular), all equal");
    assert_eq!(n, 16000);
}
