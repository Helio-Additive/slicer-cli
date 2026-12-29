//! mcut's cdt.h helpers (`find_duplicates`, `remove_duplicates_and_remap_edges`, `remove_at`,
//! `remap_edges`, `get_vertex_to_triangles_map`) against the engine's compiler instantiating them
//! for double (tests/data/cdt_helpers/gen.cpp).

use std::io::Read;

use mcut_min::cdt::cdt::*;
use mcut_min::cdt::utils::{edge_t, triangle_t};

fn hexf(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn cdt_helpers_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/cdt_helpers/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut dups, mut maps, mut removed) = (0usize, 0usize, 0usize);
    for line in text.lines() {
        let t: Vec<&str> = line.split(' ').collect();
        match t[0] {
            "D" => {
                let n: usize = t[1].parse().unwrap();
                let mut v: Vec<[f64; 2]> = (0..n).map(|k| [hexf(t[2 + 2 * k]), hexf(t[3 + 2 * k])]).collect();
                let ne: usize = t[2 + 2 * n].parse().unwrap();
                let mut e: Vec<edge_t> = (0..ne).map(|k| edge_t::new(t[3 + 2 * n + 2 * k].parse().unwrap(), t[4 + 2 * n + 2 * k].parse().unwrap())).collect();
                let head = t[..3 + 2 * n + 2 * ne].join(" ");
                let di = remove_duplicates_and_remap_edges(&mut v, &mut e);
                let mut got = format!("{} | {}", head, di.mapping.len());
                for m in &di.mapping {
                    got += &format!(" {}", m);
                }
                got += &format!(" {}", di.duplicates.len());
                for m in &di.duplicates {
                    got += &format!(" {}", m);
                }
                got += &format!(" {}", v.len());
                for p in &v {
                    got += &format!(" {:x} {:x}", p[0].to_bits(), p[1].to_bits());
                }
                for x in &e {
                    got += &format!(" {} {}", x.v1(), x.v2());
                }
                assert_eq!(got, line);
                removed += di.duplicates.len();
                dups += 1;
            }
            "V" => {
                let nv: u32 = t[1].parse().unwrap();
                let nt: usize = t[2].parse().unwrap();
                let ts: Vec<triangle_t> = (0..nt)
                    .map(|k| triangle_t::make([t[3 + 3 * k].parse().unwrap(), t[4 + 3 * k].parse().unwrap(), t[5 + 3 * k].parse().unwrap()], [0, 0, 0]))
                    .collect();
                let m = get_vertex_to_triangles_map(&ts, nv);
                let mut got = t[..3 + 3 * nt].join(" ") + " |";
                for l in &m {
                    got += &format!(" {}", l.len());
                    for x in l {
                        got += &format!(" {}", x);
                    }
                }
                assert_eq!(got, line);
                maps += 1;
            }
            other => panic!("unknown tag {other}"),
        }
    }
    eprintln!("cdt_helpers_native_parity: {dups} point sets ({removed} duplicates removed), {maps} triangle maps, all equal");
    assert_eq!(dups, 1500);
}
