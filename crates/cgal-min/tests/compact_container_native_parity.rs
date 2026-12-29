//! CGAL 5.4's `Compact_container` against cgal-min's port: after every insertion or erasure of 40
//! fixed-seed runs, the capacity and the iteration order of the elements, on the vectors
//! `tests/data/compact_container/gen.cpp` printed.

use std::io::Read;

use cgal_min::compact_container::Compact_container;

#[test]
fn compact_container_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/compact_container/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut runs, mut ops) = (0usize, 0usize);
    let mut cc: Compact_container<i32> = Compact_container::new();
    let mut seq = 0i32;
    for line in text.lines() {
        let t: Vec<&str> = line.split(' ').collect();
        if t[0] == "run" {
            cc = Compact_container::new();
            seq = 0;
            runs += 1;
            continue;
        }
        if t[0] == "i" {
            cc.insert(seq);
            seq += 1;
        } else {
            let k: usize = t[0][1..].parse().unwrap();
            let x = cc.iter().nth(k).expect("k-th element");
            cc.erase(x);
        }
        let capacity: usize = t[1].parse().unwrap();
        assert_eq!(cc.capacity(), capacity, "run {runs} op {ops}: capacity");
        let want: Vec<i32> = t[2..].iter().map(|x| x.parse().unwrap()).collect();
        let got: Vec<i32> = cc.iter().map(|x| *cc.get(x)).collect();
        assert_eq!(got, want, "run {runs} op {ops}: order");
        ops += 1;
    }
    eprintln!("Compact_container {runs} runs, {ops} operations");
    assert_eq!(runs, 40);
}
