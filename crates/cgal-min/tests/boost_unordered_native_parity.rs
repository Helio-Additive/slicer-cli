//! Boost 1.90's `boost::unordered_set<Face_index>` and `boost::unordered_map<Edge_index, Face_set>`
//! (the tables CGAL 5.4's corefinement iterates, Corefinement/intersection_impl.h 196-197) against
//! cgal-min's model on the vectors of tests/data/boost_unordered/gen.cpp: after every batch of
//! insert / operator[] / erase(key) / erase(begin()) the bucket count, the size and the order of
//! iteration (for the map, each set's order too) are equal.

use std::io::Read;

use cgal_min::boost::unordered::{Boost_unordered_map, Boost_unordered_set};
use cgal_min::surface_mesh::{SM_Edge_index, SM_Face_index};

fn set_order(s: &Boost_unordered_set<SM_Face_index>) -> Vec<u32> {
    s.in_order().into_iter().map(|f| f.idx()).collect()
}

#[test]
fn boost_unordered_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/boost_unordered/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut sets, mut maps, mut checks, mut ops) = (0usize, 0usize, 0usize, 0usize);
    for line in text.lines() {
        let mut t = line.split(' ');
        let kind = t.next().unwrap();
        let case: usize = t.next().unwrap().parse().unwrap();
        if kind == "set" {
            sets += 1;
            let mut s = Boost_unordered_set::<SM_Face_index>::new();
            while let Some(op) = t.next() {
                match op {
                    "i" => {
                        s.insert(SM_Face_index::new(t.next().unwrap().parse().unwrap()));
                        ops += 1;
                    }
                    "e" => {
                        s.erase(&SM_Face_index::new(t.next().unwrap().parse().unwrap()));
                        ops += 1;
                    }
                    "b" => {
                        t.next();
                        s.erase_begin();
                        ops += 1;
                    }
                    "it" => {
                        let bc: usize = t.next().unwrap().parse().unwrap();
                        let n: usize = t.next().unwrap().parse().unwrap();
                        let mut want = Vec::new();
                        for tok in t.by_ref() {
                            if tok == ";" {
                                break;
                            }
                            want.push(tok.parse::<u32>().unwrap());
                        }
                        assert_eq!((s.bucket_count(), s.len()), (bc, n), "set case {case}: bucket count / size");
                        assert_eq!(set_order(&s), want, "set case {case}: order");
                        checks += 1;
                    }
                    other => panic!("op {other}"),
                }
            }
        } else {
            assert_eq!(kind, "map");
            maps += 1;
            let mut m = Boost_unordered_map::<SM_Edge_index, Boost_unordered_set<SM_Face_index>>::new();
            let edge = |e: u32| SM_Edge_index::new(e);
            while let Some(op) = t.next() {
                match op {
                    "i" => {
                        let e: u32 = t.next().unwrap().parse().unwrap();
                        let f: u32 = t.next().unwrap().parse().unwrap();
                        m.entry_or_default(edge(e)).insert(SM_Face_index::new(f));
                        ops += 1;
                    }
                    "f" => {
                        let e: u32 = t.next().unwrap().parse().unwrap();
                        let f: u32 = t.next().unwrap().parse().unwrap();
                        if let Some(s) = m.get_mut(&edge(e)) {
                            s.erase(&SM_Face_index::new(f));
                        }
                        ops += 1;
                    }
                    "e" => {
                        let e: u32 = t.next().unwrap().parse().unwrap();
                        t.next();
                        m.erase(&edge(e));
                        ops += 1;
                    }
                    "it" => {
                        let bc: usize = t.next().unwrap().parse().unwrap();
                        let n: usize = t.next().unwrap().parse().unwrap();
                        let mut want = Vec::new();
                        for tok in t.by_ref() {
                            if tok == ";" {
                                break;
                            }
                            want.push(tok.to_string());
                        }
                        assert_eq!((m.bucket_count(), m.len()), (bc, n), "map case {case}: bucket count / size");
                        let got: Vec<String> = m
                            .iter()
                            .map(|(k, s)| {
                                let mut x = format!("{}:{}", k.idx(), s.len());
                                for f in set_order(s) {
                                    x += &format!(",{f}");
                                }
                                x
                            })
                            .collect();
                        assert_eq!(got, want, "map case {case}: order");
                        checks += 1;
                    }
                    other => panic!("op {other}"),
                }
            }
        }
    }
    assert_eq!((sets, maps), (48, 48));
    eprintln!("boost_unordered: {sets} sets, {maps} maps, {ops} operations, {checks} orders equal");
}
