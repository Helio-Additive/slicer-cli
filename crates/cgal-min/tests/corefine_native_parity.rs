//! CGAL 5.4's `Polygon_mesh_processing::corefine(tm1, tm2, np1, np2)` against cgal-min's on the
//! vectors of tests/data/corefine/gen.cpp, with the named parameters libslic3r passes: the defaults
//! (CutSurface.cpp 4089; `throw_on_self_intersection(true)` where an input self-intersects: the throw),
//! CutSurface.cpp 1418-1422's (a visitor and an edge-is-constrained map on the first mesh, no throw,
//! the second mesh `do_not_modify`), and the mirror (the first mesh `do_not_modify`, the map on the
//! second): every call the user visitor receives, then both meshes after the call (every halfedge's
//! next, prev, target and face, every vertex's halfedge and point, every face's halfedge) and the
//! edge map of every edge, all equal.

use std::io::Read;

use cgal_min::polygon_mesh_processing::internal::corefinement::intersection_type::Intersection_type;
use cgal_min::polygon_mesh_processing::corefinement::{corefine, parameters};
use cgal_min::polygon_mesh_processing::internal::corefinement::visitor::{Default_visitor, User_visitor};
use cgal_min::polygon_mesh_processing::polygon_soup_to_polygon_mesh::polygon_soup_to_polygon_mesh;
use cgal_min::surface_mesh::{Point_3, SM_Face_index, SM_Halfedge_index, SM_Vertex_index, Surface_mesh};

use std::cell::RefCell;
use std::rc::Rc;

type Log = Rc<RefCell<Vec<String>>>;

fn push(log: &Log, s: String) {
    log.borrow_mut().extend(s.split(' ').map(|t| t.to_string()));
}

struct Rec_uv(Log);
impl User_visitor for Rec_uv {
    fn intersection_point_detected(&mut self, node_id: usize, sdim: Intersection_type, h1: SM_Halfedge_index, h2: SM_Halfedge_index, tm1: usize, tm2: usize, tc: bool, sc: bool) {
        push(&self.0, format!("ip {} {} {} {} {} {} {} {}", node_id, sdim as i32, h1.idx(), h2.idx(), tm1, tm2, tc as i32, sc as i32));
    }
    fn before_edge_split(&mut self, h: SM_Halfedge_index, tm: usize) {
        push(&self.0, format!("bs {} {}", h.idx(), tm));
    }
    fn edge_split(&mut self, h: SM_Halfedge_index, tm: usize) {
        push(&self.0, format!("es {} {}", h.idx(), tm));
    }
    fn after_edge_split(&mut self) {
        push(&self.0, "as".to_string());
    }
    fn new_vertex_added(&mut self, node_id: usize, v: SM_Vertex_index, tm: usize) {
        push(&self.0, format!("nv {} {} {}", node_id, v.idx(), tm));
    }
    fn add_retriangulation_edge(&mut self, h: SM_Halfedge_index, tm: usize) {
        push(&self.0, format!("re {} {}", h.idx(), tm));
    }
    fn before_subface_creations(&mut self, f: SM_Face_index, tm: usize) {
        push(&self.0, format!("bc {} {}", f.idx(), tm));
    }
    fn before_subface_created(&mut self, tm: usize) {
        push(&self.0, format!("bf {}", tm));
    }
    fn after_subface_created(&mut self, f: SM_Face_index, tm: usize) {
        push(&self.0, format!("af {} {}", f.idx(), tm));
    }
    fn after_subface_creations(&mut self, tm: usize) {
        push(&self.0, format!("ac {}", tm));
    }
}

fn dump_mesh(log: &Log, tm: &Surface_mesh) {
    let (nv, nh, nf) = (tm.num_vertices(), tm.num_halfedges(), tm.num_faces());
    let mut s = format!("mesh {nv} {nh} {nf}");
    for i in 0..nh {
        let h = SM_Halfedge_index::new(i);
        s += &format!(" {} {} {} {}", tm.next(h).idx(), tm.prev(h).idx(), tm.target(h).idx(), tm.face(h).idx());
    }
    for i in 0..nv {
        let v = SM_Vertex_index::new(i);
        let p = tm.point(v);
        s += &format!(" {} {:x} {:x} {:x}", tm.halfedge_v(v).idx(), p[0].to_bits(), p[1].to_bits(), p[2].to_bits());
    }
    for i in 0..nf {
        s += &format!(" {}", tm.halfedge_f(SM_Face_index::new(i)).idx());
    }
    push(log, s);
}

/// the generator's case count
const CASES: usize = 156;

#[test]
fn corefine_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/corefine/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut cases, mut variants, mut si_cases, mut marked, mut multi_block) = (0usize, [0usize; 3], 0usize, 0usize, 0usize);
    for line in text.lines() {
        let mut t = line.split(' ');
        assert_eq!(t.next(), Some("case"));
        let case: usize = t.next().unwrap().parse().unwrap();
        let tm1_lt_tm2 = t.next() == Some("1");
        let variant: usize = t.next().unwrap().parse().unwrap();
        let self_int = t.next() == Some("1");
        let mut meshes = Vec::new();
        for _ in 0..2 {
            let np: usize = t.next().unwrap().parse().unwrap();
            let points: Vec<Point_3> = (0..np)
                .map(|_| {
                    let mut c = [0.0; 3];
                    for x in c.iter_mut() {
                        *x = f64::from_bits(u64::from_str_radix(t.next().unwrap(), 16).unwrap());
                    }
                    c
                })
                .collect();
            let nf: usize = t.next().unwrap().parse().unwrap();
            let polygons: Vec<Vec<usize>> = (0..nf)
                .map(|_| {
                    let n: usize = t.next().unwrap().parse().unwrap();
                    (0..n).map(|_| t.next().unwrap().parse().unwrap()).collect()
                })
                .collect();
            let mut m = Surface_mesh::new();
            polygon_soup_to_polygon_mesh(&points, &polygons, &mut m);
            meshes.push(m);
        }
        assert_eq!(t.next(), Some("boxes"));
        let o1 = t.next() == Some("1");
        let o2 = t.next() == Some("1");
        assert_eq!(t.next(), Some("cb"));
        let ngroups: usize = t.next().unwrap().parse().unwrap();
        let mut ranks_queue = std::collections::VecDeque::new();
        for _ in 0..ngroups {
            let n: usize = t.next().unwrap().parse().unwrap();
            let r: Vec<usize> = (0..n).map(|_| t.next().unwrap().parse().unwrap()).collect();
            multi_block += (n > 1) as usize;
            ranks_queue.push_back(r);
        }
        let want: Vec<&str> = t.collect();
        assert_eq!(want.last(), Some(&"end"));
        let want = &want[..want.len() - 1];

        let log: Log = Rc::new(RefCell::new(Vec::new()));
        let (mut tm2, mut tm1) = (meshes.pop().unwrap(), meshes.pop().unwrap());
        // the named parameter lists of the generator's three calls
        let res = match variant {
            0 => {
                // `corefine(tm1, tm2)` / `corefine(tm1, tm2, throw_on_self_intersection(true), all_default())`
                let np1 = if self_int { parameters::throw_on_self_intersection(true) } else { parameters::all_default() };
                corefine(&mut tm1, &mut tm2, np1, parameters::all_default(), Default_visitor, tm1_lt_tm2, [o1, o2], ranks_queue.clone()).map(|(_, m)| m)
            }
            1 => {
                // `visitor(uv).edge_is_constrained_map(ecm1).throw_on_self_intersection(false)`, `do_not_modify(true)`
                let np1 = parameters::edge_is_constrained_map(vec![false; tm1.num_edges() as usize]).throw_on_self_intersection(false);
                let np2 = parameters::do_not_modify(true);
                corefine(&mut tm1, &mut tm2, np1, np2, Rec_uv(log.clone()), tm1_lt_tm2, [o1, o2], ranks_queue.clone()).map(|(_, m)| m)
            }
            _ => {
                // `visitor(uv).throw_on_self_intersection(false).do_not_modify(true)`, `edge_is_constrained_map(ecm2)`
                let np1 = parameters::throw_on_self_intersection(false).do_not_modify(true);
                let np2 = parameters::edge_is_constrained_map(vec![false; tm2.num_edges() as usize]);
                corefine(&mut tm1, &mut tm2, np1, np2, Rec_uv(log.clone()), tm1_lt_tm2, [o1, o2], ranks_queue.clone()).map(|(_, m)| m)
            }
        };
        match res {
            Err(_) => {
                push(&log, "si".to_string());
                si_cases += 1;
            }
            Ok(marks) => {
                dump_mesh(&log, &tm1);
                dump_mesh(&log, &tm2);
                if variant != 0 {
                    let (tm, map) = if variant == 1 { (&tm1, &marks[0]) } else { (&tm2, &marks[1]) };
                    let map = map.as_ref().expect("the edge map");
                    let ne = tm.num_edges();
                    let mut s = format!("ecm {ne}");
                    for i in 0..ne {
                        let b = map.get(i as usize).copied().unwrap_or(false);
                        marked += b as usize;
                        s += &format!(" {}", b as i32);
                    }
                    push(&log, s);
                }
            }
        }
        let got = log.borrow();
        for (j, w) in want.iter().enumerate() {
            assert!(j < got.len(), "case {case}: the port stops at token {j} of {} (want {w})", want.len());
            assert_eq!(got[j], *w, "case {case}: token {j} (want {:?}, got {:?})", &want[j.saturating_sub(60)..(j + 20).min(want.len())], &got[j.saturating_sub(60)..(j + 20).min(got.len())]);
        }
        assert_eq!(got.len(), want.len(), "case {case}: token count");
        cases += 1;
        variants[variant] += 1;
    }
    assert_eq!(cases, CASES);
    eprintln!("corefine: {cases} mesh pairs (defaults {}, of which {si_cases} throw; CutSurface's do_not_modify on the second mesh {}; on the first {}), {marked} constrained edges, {multi_block} triangulations of several face blocks: every visitor call, both meshes and the edge maps equal", variants[0], variants[1], variants[2]);
}
