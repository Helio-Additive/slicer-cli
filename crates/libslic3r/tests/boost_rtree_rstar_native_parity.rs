//! The R*-tree of boost_rtree_rstar.rs (`bgi::rtree<std::pair<Box, unsigned>, bgi::rstar<16, 4>>`,
//! Arrange.cpp 76-77) against the pin's boost (tests/data/boost_rtree_rstar/gen.cpp): trees of 1 to 300
//! boxes (200 of them 17 to 60, the plates arrange sees) inserted one at a time; `bounds()`, the values a
//! query covering everything returns (the leaf order the insertions, reinsertions and splits leave) and the
//! values twelve `intersects` queries per tree return, in order.
use libslic3r::boost_rtree_rstar::{RBox, RStarTree};
use std::io::Read;

fn pr(out: &mut String, r: &[(RBox, u32)]) {
    out.push_str(&format!(" {}", r.len()));
    for e in r {
        out.push_str(&format!(" {}", e.1));
    }
}

#[test]
fn boost_rtree_rstar_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/boost_rtree_rstar/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut trees, mut queries, mut bad) = (0usize, 0usize, 0usize);
    let mut first = Vec::new();
    let mut tree: RStarTree<u32> = RStarTree::new();
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" ->").expect("arrow");
        let t: Vec<i64> = lhs.split_ascii_whitespace().skip(1).map(|s| s.parse().unwrap()).collect();
        let mut got = String::new();
        if row.starts_with('T') {
            trees += 1;
            let n = t[0] as usize;
            tree.clear();
            for i in 0..n {
                let b = RBox::new([t[1 + 4 * i] as i32, t[2 + 4 * i] as i32], [t[3 + 4 * i] as i32, t[4 + 4 * i] as i32]);
                tree.insert(b, i as u32);
            }
            let bb = tree.bounds();
            got.push_str(&format!(" {} {} {} {}", bb.min[0], bb.min[1], bb.max[0], bb.max[1]));
            let everything = RBox::new([-(1 << 30), -(1 << 30)], [1 << 30, 1 << 30]);
            pr(&mut got, &tree.query_intersects(&everything));
        } else {
            queries += 1;
            let q = RBox::new([t[0] as i32, t[1] as i32], [t[2] as i32, t[3] as i32]);
            pr(&mut got, &tree.query_intersects(&q));
        }
        if got.trim() != rhs.trim() {
            bad += 1;
            if first.len() < 3 {
                first.push(format!("tree {trees} ({}):\n want {}\n got  {}", if row.starts_with('T') { "all" } else { "query" }, &rhs.trim()[..rhs.trim().len().min(500)], &got.trim()[..got.trim().len().min(500)]));
            }
        }
    }
    eprintln!("boost rtree rstar<16,4>: {trees} trees, {queries} queries, {bad} differing");
    assert_eq!((trees, queries), (400, 4800));
    assert!(first.is_empty(), "{bad} differing:\n{}", first.join("\n"));
}
