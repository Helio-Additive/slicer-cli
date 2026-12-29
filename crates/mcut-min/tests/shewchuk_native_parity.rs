//! mcut's shewchuk.c `orient2d` / `orient3d` (from the libmcut.a the engine links) against
//! mcut-min's: the returned double bit for bit on random, exactly and nearly degenerate, grid,
//! tiny and huge inputs. Vectors from tests/data/shewchuk/gen.cpp.

use std::io::Read;

use mcut_min::shewchuk::{orient2d, orient3d};

fn hexf(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn shewchuk_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/shewchuk/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut n2, mut n3, mut zero2, mut zero3, mut bad) = (0usize, 0usize, 0usize, 0usize, Vec::new());
    for (ln, line) in text.lines().enumerate() {
        let f: Vec<&str> = line.split_whitespace().collect();
        let v: Vec<f64> = f[1..].iter().map(|s| hexf(s)).collect();
        if f[0] == "o2" {
            let got = orient2d(&[v[0], v[1]], &[v[2], v[3]], &[v[4], v[5]]);
            if got.to_bits() != v[6].to_bits() {
                bad.push((ln, got, v[6]));
            }
            n2 += 1;
            zero2 += (v[6] == 0.0) as usize;
        } else {
            let got = orient3d(&[v[0], v[1], v[2]], &[v[3], v[4], v[5]], &[v[6], v[7], v[8]], &[v[9], v[10], v[11]]);
            if got.to_bits() != v[12].to_bits() {
                bad.push((ln, got, v[12]));
            }
            n3 += 1;
            zero3 += (v[12] == 0.0) as usize;
        }
    }
    eprintln!("shewchuk: orient2d {n2} cases ({zero2} zero), orient3d {n3} cases ({zero3} zero), {} differ", bad.len());
    for b in bad.iter().take(10) {
        eprintln!("  line {}: got {:e} want {:e}", b.0, b.1, b.2);
    }
    assert!(bad.is_empty());
    assert!(n2 > 1000 && n3 > 1000);
}
