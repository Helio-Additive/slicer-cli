//! orient.rs `AutoOrienter::argsort` (Orient.cpp 405-424) against the pin's (tests/data/orient_argsort/gen.cpp):
//! 600 random float vectors of 0 to 300 entries, two in three with many equal values, "ascend" and "descend", the
//! index order equal (ties in libc++ std::sort's order).
use nalgebra::DVector;
use libslic3r::orient::AutoOrienter;
use std::io::Read;

#[test]
fn orient_argsort_matches_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/orient_argsort/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad, mut unstable_differs) = (0usize, 0usize, 0usize);
    for row in text.lines() {
        let t: Vec<&str> = row.split_ascii_whitespace().collect();
        let n: usize = t[1].parse().unwrap();
        let v: Vec<f32> = t[2..2 + n].iter().map(|s| f32::from_bits(u32::from_str_radix(s, 16).unwrap())).collect();
        assert_eq!(t[2 + n], "->");
        let want: Vec<i32> = t[3 + n..].iter().map(|s| s.parse().unwrap()).collect();
        let order = if t[0] == "A" { "ascend" } else { "descend" };
        cases += 1;
        let got = AutoOrienter::argsort(&DVector::from_vec(v.clone()), order);
        if got != want {
            bad += 1;
        }
        // What Rust's own unstable sort would give (the earlier arm), to show the ties matter.
        let mut ind: Vec<i32> = (0..n as i32).collect();
        if order == "ascend" {
            ind.sort_unstable_by(|&i, &j| v[i as usize].partial_cmp(&v[j as usize]).unwrap());
        } else {
            ind.sort_unstable_by(|&i, &j| v[j as usize].partial_cmp(&v[i as usize]).unwrap());
        }
        unstable_differs += (ind != want) as usize;
    }
    eprintln!("argsort: {} of {cases} equal (sort_unstable_by would differ in {unstable_differs})", cases - bad);
    assert_eq!(cases, 1200);
    assert!(unstable_differs > 0);
    assert_eq!(bad, 0);
}
