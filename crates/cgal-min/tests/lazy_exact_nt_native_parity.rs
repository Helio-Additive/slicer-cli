//! CGAL 5.4's `Lazy_exact_nt<Gmpq>` (`Epeck::FT`) against cgal-min's port: the same expression DAGs
//! as `tests/data/lazy_exact_nt/gen.cpp` builds, `to_double` of the nodes the generator asked
//! between the operations (bit for bit), and at the end every node's interval bounds and
//! `to_double`.

use std::io::Read;

use cgal_min::lazy_exact_nt::{to_double, Lazy_exact_nt};

fn h(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).unwrap())
}

#[test]
fn lazy_exact_nt_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/lazy_exact_nt/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut cases, mut asked, mut nodes) = (0usize, 0usize, 0usize);
    for line in text.lines() {
        let mut t = line.split(' ');
        assert_eq!(t.next(), Some("case"));
        let nleaves: usize = t.next().unwrap().parse().unwrap();
        let mut n: Vec<Lazy_exact_nt> = (0..nleaves).map(|_| Lazy_exact_nt::from_f64(h(t.next().unwrap()))).collect();
        loop {
            match t.next().unwrap() {
                "o" => {
                    let op: u32 = t.next().unwrap().parse().unwrap();
                    let i: usize = t.next().unwrap().parse().unwrap();
                    let j: usize = t.next().unwrap().parse().unwrap();
                    let r = match op {
                        0 => n[i].add(&n[j]),
                        1 => n[i].sub(&n[j]),
                        2 => n[i].mul(&n[j]),
                        3 => n[i].div(&n[j]),
                        _ => n[i].opposite(),
                    };
                    n.push(r);
                }
                "d" => {
                    let k: usize = t.next().unwrap().parse().unwrap();
                    let want = t.next().unwrap();
                    let got = to_double(&n[k]);
                    assert_eq!(format!("{:x}", got.to_bits()), want, "case {cases}: to_double of node {k}");
                    asked += 1;
                }
                "a" => break,
                x => panic!("token {x}"),
            }
        }
        for (k, x) in n.iter().enumerate() {
            let a = x.approx();
            let (wi, ws) = (t.next().unwrap(), t.next().unwrap());
            assert_eq!((format!("{:x}", a.inf().to_bits()), format!("{:x}", a.sup().to_bits())), (wi.to_string(), ws.to_string()), "case {cases}: approx of node {k}");
        }
        assert_eq!(t.next(), Some("f"));
        for (k, x) in n.iter().enumerate() {
            let want = t.next().unwrap();
            assert_eq!(format!("{:x}", to_double(x).to_bits()), want, "case {cases}: final to_double of node {k}");
        }
        nodes += n.len();
        cases += 1;
    }
    eprintln!("lazy_exact_nt {cases} DAGs, {nodes} nodes, {asked} to_double asked between operations");
    assert_eq!(cases, 300);
}
