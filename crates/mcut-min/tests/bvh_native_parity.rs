//! mcut's oriented-implicit BVH (bvh.cpp with USE_OIBVH) against the libmcut.a the engine links:
//! the index helpers, `expandBits`, `morton3D`, `build_oibvh` (every node box, the leaf order, the
//! face boxes, also a second build into the arrays of the first) and `intersectOIBVHs` (the whole
//! candidate map) on the meshes of tests/data/bvh/gen.cpp.

use std::collections::BTreeMap;
use std::io::Read;

use mcut_min::bvh::*;
use mcut_min::hmesh::*;
use mcut_min::math::bounding_box_t;

fn hexf(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

fn box_line(b: &bounding_box_t) -> String {
    format!(
        "BB {:x} {:x} {:x} {:x} {:x} {:x}",
        b.m_minimum[0].to_bits(),
        b.m_minimum[1].to_bits(),
        b.m_minimum[2].to_bits(),
        b.m_maximum[0].to_bits(),
        b.m_maximum[1].to_bits(),
        b.m_maximum[2].to_bits()
    )
}

fn bvh_lines(aabbs: &[bounding_box_t], leaves: &[fd_t], fboxes: &[bounding_box_t]) -> Vec<String> {
    let mut out = vec![format!("BA {}", aabbs.len())];
    out.extend(aabbs.iter().map(box_line));
    let mut s = format!("BL {}", leaves.len());
    for f in leaves {
        s += &format!(" {}", f.0);
    }
    out.push(s);
    out.push(format!("BF {}", fboxes.len()));
    out.extend(fboxes.iter().map(box_line));
    out
}

struct Cursor<'a> {
    lines: Vec<&'a str>,
    i: usize,
}

impl<'a> Cursor<'a> {
    fn next(&mut self) -> &'a str {
        let l = self.lines[self.i];
        self.i += 1;
        l
    }
    fn expect_lines(&mut self, want: &[String], what: &str) {
        for (j, w) in want.iter().enumerate() {
            let got = self.next();
            assert_eq!(w.as_str(), got, "{what}: line {j}");
        }
    }
    fn read_mesh(&mut self) -> hmesh_t {
        let t: Vec<&str> = self.next().split(' ').collect();
        assert_eq!(t[0], "M");
        let (nv, nf, nr): (usize, usize, usize) = (t[1].parse().unwrap(), t[2].parse().unwrap(), t[3].parse().unwrap());
        let mut m = hmesh_t::new();
        for _ in 0..nv {
            let t: Vec<&str> = self.next().split(' ').collect();
            m.add_vertex(&[hexf(t[1]), hexf(t[2]), hexf(t[3])]);
        }
        for _ in 0..nf {
            let t: Vec<&str> = self.next().split(' ').collect();
            let k: usize = t[1].parse().unwrap();
            let vi: Vec<vertex_descriptor_t> = (0..k).map(|j| vertex_descriptor_t(t[2 + j].parse().unwrap())).collect();
            assert_ne!(m.add_face(&vi), hmesh_t::null_face());
        }
        for _ in 0..nr {
            let t: Vec<&str> = self.next().split(' ').collect();
            m.remove_vertex(vertex_descriptor_t(t[1].parse().unwrap()));
        }
        m
    }
}

#[test]
fn bvh_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/bvh/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut cur = Cursor { lines: text.lines().collect(), i: 0 };

    let (mut helpers, mut mortons, mut cases, mut pairs_total, mut rebuilds, mut nodes) = (0usize, 0usize, 0usize, 0usize, 0usize, 0usize);
    while cur.i < cur.lines.len() {
        let line = cur.next();
        let t: Vec<&str> = line.split(' ').collect();
        match t[0] {
            "H" => {
                let tt: i32 = t[1].parse().unwrap();
                let ll = get_leaf_level_from_real_leaf_count(tt);
                let rl = get_rightmost_real_leaf(ll, tt);
                let got = format!(
                    "H {} {} {} {} {} {} {} {} {} {}",
                    tt,
                    next_power_of_two(tt),
                    is_power_of_two(tt) as i32,
                    ilog2(tt as u32),
                    get_level_from_implicit_idx(tt),
                    flp2(tt as u32),
                    get_ostensibly_implicit_bvh_size(tt),
                    ll,
                    rl,
                    get_level_leftmost_node(ll)
                );
                assert_eq!(got, line);
                helpers += 1;
            }
            "HL" => {
                let tt: i32 = t[1].parse().unwrap();
                let lev: i32 = t[2].parse().unwrap();
                let ll = get_leaf_level_from_real_leaf_count(tt);
                let rl = get_rightmost_real_leaf(ll, tt);
                let rr = get_level_rightmost_real_node(rl, ll, lev);
                let lm = get_level_leftmost_node(lev);
                let mut got = format!("HL {} {} {} {}", tt, lev, rr, lm);
                let mut node = lm;
                while node <= rr + 1 && node <= lm + 8 {
                    got += &format!(
                        " {}:{}:{}:{}",
                        node,
                        is_real_implicit_tree_node_id(node, tt) as i32,
                        get_node_ancestor(node, lev, if lev > 0 { lev - 1 } else { 0 }),
                        get_node_mem_index(node, lm, 0, rr)
                    );
                    node += 1;
                }
                assert_eq!(got, line);
                helpers += 1;
            }
            "MO" => {
                let f = |s: &str| f32::from_bits(u32::from_str_radix(s, 16).unwrap());
                let got = morton3D(f(t[1]), f(t[2]), f(t[3]));
                assert_eq!(got.to_string(), t[4], "{line}");
                mortons += 1;
            }
            "EB" => {
                assert_eq!(expandBits(t[1].parse().unwrap()).to_string(), t[2], "{line}");
            }
            "C" => {
                let eps = hexf(t[2]);
                let rebuild = t[3] == "1";
                let ha = cur.read_mesh();
                let hb = cur.read_mesh();
                let (mut aabb_a, mut fb_a, mut aabb_b, mut fb_b) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
                let (mut leaf_a, mut leaf_b) = (Vec::new(), Vec::new());
                build_oibvh(&ha, &mut aabb_a, &mut leaf_a, &mut fb_a, 0.0);
                build_oibvh(&hb, &mut aabb_b, &mut leaf_b, &mut fb_b, eps);
                cur.expect_lines(&bvh_lines(&aabb_a, &leaf_a, &fb_a), &format!("case {} bvh A", t[1]));
                cur.expect_lines(&bvh_lines(&aabb_b, &leaf_b, &fb_b), &format!("case {} bvh B", t[1]));
                nodes += aabb_a.len() + aabb_b.len();
                let mut pairs: BTreeMap<fd_t, Vec<fd_t>> = BTreeMap::new();
                intersectOIBVHs(&mut pairs, &aabb_a, &leaf_a, &aabb_b, &leaf_b);
                let mut want = vec![format!("X {}", pairs.len())];
                for (k, v) in &pairs {
                    let mut s = format!("XM {} {}", k.0, v.len());
                    for f in v {
                        s += &format!(" {}", f.0);
                    }
                    want.push(s);
                    pairs_total += v.len();
                }
                cur.expect_lines(&want, &format!("case {} intersectOIBVHs", t[1]));
                if rebuild {
                    build_oibvh(&ha, &mut aabb_b, &mut leaf_b, &mut fb_b, eps);
                    cur.expect_lines(&bvh_lines(&aabb_b, &leaf_b, &fb_b), &format!("case {} rebuild", t[1]));
                    rebuilds += 1;
                }
                cases += 1;
            }
            other => panic!("unknown tag {other}"),
        }
    }
    eprintln!(
        "bvh_native_parity: {helpers} helper lines, {mortons} morton3D, {cases} cases ({nodes} BVH nodes, {pairs_total} candidate entries, {rebuilds} rebuilds into used arrays), all equal"
    );
    assert_eq!(cases, 200);
}
