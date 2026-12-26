//! The iteration order of libc++'s unordered containers as `libcxx_hash_table` reproduces it,
//! against the engine's libc++ (tests/data/libcxx_hash_table/gen.cpp): `std::unordered_set` of
//! mcut's `cdt::edge_t`, `std::unordered_map<edge_t, unsigned short>` and
//! `std::unordered_set<std::uint32_t>` after insert, `operator[]`, erase and copy assignment.

use std::io::Read;

use mcut_min::cdt::utils::{edge_t, hash_edge_t};
use mcut_min::libcxx_hash_table::libcxx_hash_table;

fn eh(e: &edge_t) -> usize {
    hash_edge_t(e) as usize
}

fn uh(x: &u32) -> usize {
    *x as usize
}

fn set_tail(s: &libcxx_hash_table<edge_t, ()>) -> String {
    let mut out = format!(" | {} {}", s.bucket_count(), s.len());
    for e in s.keys() {
        out += &format!(" {} {}", e.v1(), e.v2());
    }
    out
}

#[test]
fn libcxx_hash_table_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/libcxx_hash_table/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut a = libcxx_hash_table::<edge_t, ()>::new(eh);
    let mut b = libcxx_hash_table::<edge_t, ()>::new(eh);
    let mut m = libcxx_hash_table::<edge_t, u16>::new(eh);
    let mut u = libcxx_hash_table::<u32, ()>::new(uh);
    let (mut cases, mut ops) = (0usize, 0usize);
    for line in text.lines() {
        let t: Vec<&str> = line.split(' ').collect();
        let e = || edge_t::new(t[1].parse().unwrap(), t[2].parse().unwrap());
        let got = match t[0] {
            "C" => {
                a = libcxx_hash_table::new(eh);
                b = libcxx_hash_table::new(eh);
                m = libcxx_hash_table::new(eh);
                u = libcxx_hash_table::new(uh);
                cases += 1;
                continue;
            }
            "IA" => {
                let ins = a.insert(&e(), ());
                format!("IA {} {} {}{}", t[1], t[2], ins as i32, set_tail(&a))
            }
            "IB" => {
                let ins = b.insert(&e(), ());
                format!("IB {} {} {}{}", t[1], t[2], ins as i32, set_tail(&b))
            }
            "EA" => {
                let er = a.erase(&e());
                format!("EA {} {} {}{}", t[1], t[2], er as i32, set_tail(&a))
            }
            "AB" => {
                a.assign_from(&b);
                format!("AB{}", set_tail(&a))
            }
            "BA" => {
                b.assign_from(&a);
                format!("BA{}", set_tail(&b))
            }
            "M" | "EM" => {
                let x = if t[0] == "M" {
                    let v = m.entry(&e());
                    *v += 1;
                    *v as u32
                } else {
                    m.erase(&e()) as u32
                };
                let mut s = format!("{} {} {} {} | {} {}", t[0], t[1], t[2], x, m.bucket_count(), m.len());
                for (k, v) in m.items() {
                    s += &format!(" {} {} {}", k.v1(), k.v2(), v);
                }
                s
            }
            "U" => {
                let k: u32 = t[1].parse().unwrap();
                // the generator inserted (3 in 4) or erased; its printed flag says which succeeded,
                // so replay by the presence before and after
                let before = u.count(&k);
                let flag: i32 = t[2].parse().unwrap();
                let after_len: usize = t[5].parse().unwrap();
                let ins = if after_len > u.len() || (flag == 0 && before == 1 && after_len == u.len()) {
                    // an insert (successful, or of a key already there)
                    u.insert(&k, ()) as i32
                } else {
                    u.erase(&k) as i32
                };
                let mut s = format!("U {} {} | {} {}", k, ins, u.bucket_count(), u.len());
                for x in u.keys() {
                    s += &format!(" {}", x);
                }
                s
            }
            other => panic!("unknown tag {other}"),
        };
        assert_eq!(got, line, "case {cases}");
        ops += 1;
    }
    eprintln!("libcxx_hash_table_native_parity: {cases} cases, {ops} operations, every iteration order equal");
    assert_eq!(cases, 300);
}
