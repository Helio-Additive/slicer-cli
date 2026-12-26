//! CGAL 5.4's `box_self_intersection_d` and `box_intersection_d` (Box_intersection_d, sequential)
//! against cgal-min's on the vectors of tests/data/box_intersection_d/gen.cpp: the pairs in the order
//! CGAL reports them and the order the call leaves the caller's ranges in.

use std::io::Read;
use std::ops::ControlFlow;

use cgal_min::box_intersection_d::box_d::{Box_d, Box_with_info_d};
use cgal_min::box_intersection_d::{box_intersection_d, box_self_intersection_d, Boxes_by_index, Setting, Topology};

fn run<const D: usize>(t: &mut dyn Iterator<Item = &str>, self_: bool, closed: bool, bipartite: bool, cutoff: isize, n1: usize, n2: usize) -> (Vec<(i32, i32)>, Vec<i32>) {
    let mut hex = || f64::from_bits(u64::from_str_radix(t.next().unwrap(), 16).unwrap());
    let boxes: Vec<Box_with_info_d<i32, D>> = (0..n1 + n2)
        .map(|i| {
            let mut lo = [0.0; D];
            let mut hi = [0.0; D];
            for x in lo.iter_mut() {
                *x = hex();
            }
            for x in hi.iter_mut() {
                *x = hex();
            }
            Box_with_info_d::new(Box_d::new(lo, hi), i as i32, i)
        })
        .collect();
    let traits = Boxes_by_index { boxes: &boxes };
    let mut r1: Vec<usize> = (0..n1).collect();
    let mut r2: Vec<usize> = (n1..n1 + n2).collect();
    let mut pairs = Vec::new();
    let mut cb = |a: usize, b: usize| {
        pairs.push((boxes[a].info(), boxes[b].info()));
        ControlFlow::Continue(())
    };
    let topology = if closed { Topology::CLOSED } else { Topology::HALF_OPEN };
    let setting = if bipartite { Setting::BIPARTITE } else { Setting::COMPLETE };
    if self_ {
        let _ = box_self_intersection_d(&mut r1, &mut cb, &traits, cutoff, topology);
    } else {
        let _ = box_intersection_d(&mut r1, &mut r2, &mut cb, &traits, cutoff, topology, setting);
    }
    let after: Vec<i32> = r1.iter().chain(r2.iter()).map(|&b| boxes[b].info()).collect();
    (pairs, after)
}

#[test]
fn box_intersection_d_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/box_intersection_d/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut cases, mut total_pairs, mut boxes) = (0usize, 0usize, 0usize);
    for line in text.lines() {
        let mut t = line.split(' ');
        assert_eq!(t.next(), Some("case"));
        let k: usize = t.next().unwrap().parse().unwrap();
        let _family: usize = t.next().unwrap().parse().unwrap();
        let d: usize = t.next().unwrap().parse().unwrap();
        let self_ = t.next().unwrap() == "s";
        let closed = t.next().unwrap() == "1";
        let bipartite = t.next().unwrap() == "1";
        let cutoff: isize = t.next().unwrap().parse().unwrap();
        let n1: usize = t.next().unwrap().parse().unwrap();
        let n2: usize = t.next().unwrap().parse().unwrap();
        let (pairs, after) = match d {
            1 => run::<1>(&mut t, self_, closed, bipartite, cutoff, n1, n2),
            2 => run::<2>(&mut t, self_, closed, bipartite, cutoff, n1, n2),
            3 => run::<3>(&mut t, self_, closed, bipartite, cutoff, n1, n2),
            _ => unreachable!(),
        };
        assert_eq!(t.next(), Some("pairs"));
        let m: usize = t.next().unwrap().parse().unwrap();
        let want: Vec<(i32, i32)> = (0..m).map(|_| (t.next().unwrap().parse().unwrap(), t.next().unwrap().parse().unwrap())).collect();
        assert_eq!(t.next(), Some("after"));
        let want_after: Vec<i32> = t.map(|x| x.parse().unwrap()).collect();
        assert_eq!(pairs.len(), want.len(), "case {k}: pair count (D {d}, self {self_}, n {n1}+{n2}, cutoff {cutoff})");
        if let Some(i) = (0..want.len()).find(|&i| pairs[i] != want[i]) {
            panic!("case {k}: first pair that differs is #{i}: {:?} for CGAL's {:?}", pairs[i], want[i]);
        }
        assert_eq!(after, want_after, "case {k}: order of the ranges after the call");
        total_pairs += m;
        boxes += n1 + n2;
        cases += 1;
    }
    eprintln!("box_intersection_d: {cases} cases, {boxes} boxes, {total_pairs} pairs in CGAL's order");
    assert_eq!(cases, 195);
}
