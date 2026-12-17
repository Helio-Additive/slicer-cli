//! CGAL 5.4's `Corefinement::Surface_intersection_visitor_for_corefinement` driven by
//! `Intersection_of_triangle_meshes` as `corefine()` drives it, against cgal-min's, on the vectors of
//! tests/data/corefinement_triangulate/gen.cpp: every call to the output builder and to the user's
//! visitor through the whole of `finalize` (intersection points, vertex ids, polylines, edge splits,
//! then the triangulation of the intersected faces over `Constrained_Delaunay_triangulation_2<
//! Projection_traits_3<Epeck>>`: the new vertices inside faces, the retriangulation edges, the
//! subfaces, the intersection edges), then both meshes at the output builder's call, after
//! `nodes.finalize` (every halfedge's next, prev, target and face, every vertex's halfedge and point,
//! every face's halfedge), all equal.

use std::io::Read;

use cgal_min::polygon_mesh_processing::internal::corefinement::intersection_impl::Intersection_of_triangle_meshes;
use cgal_min::polygon_mesh_processing::internal::corefinement::intersection_type::Intersection_type;
use cgal_min::polygon_mesh_processing::internal::corefinement::visitor::{Output_builder, Surface_intersection_visitor_for_corefinement, User_visitor};
use cgal_min::polygon_mesh_processing::polygon_soup_to_polygon_mesh::polygon_soup_to_polygon_mesh;
use cgal_min::surface_mesh::{Point_3, SM_Face_index, SM_Halfedge_index, SM_Vertex_index, Surface_mesh};

use std::cell::RefCell;
use std::rc::Rc;

type Log = Rc<RefCell<Vec<String>>>;

fn push(log: &Log, s: String) {
    log.borrow_mut().extend(s.split(' ').map(|t| t.to_string()));
}

struct Rec_ob(Log);
impl Output_builder for Rec_ob {
    fn set_vertex_id(&mut self, v: SM_Vertex_index, node_id: usize, tm: usize) {
        push(&self.0, format!("sv {} {} {}", v.idx(), node_id, tm));
    }
    fn start_new_polyline(&mut self, i: usize, j: usize) {
        push(&self.0, format!("sp {i} {j}"));
    }
    fn add_node_to_polyline(&mut self, i: usize) {
        push(&self.0, format!("ap {i}"));
    }
    fn set_edge_per_polyline(&mut self, tm: usize, p: (usize, usize), h: SM_Halfedge_index) {
        push(&self.0, format!("ep {} {} {} {}", tm, p.0, p.1, h.idx()));
    }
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
const CASES: usize = 192;

#[test]
fn corefinement_triangulate_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/corefinement_triangulate/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut cases, mut splits, mut new_vertices, mut retri_edges, mut subfaces, mut faces, mut blocks_checked) = (0usize, 0usize, 0usize, 0usize, 0usize, 0usize, 0usize);
    for line in text.lines() {
        let mut t = line.split(' ');
        assert_eq!(t.next(), Some("case"));
        let case: usize = t.next().unwrap().parse().unwrap();
        let tm1_lt_tm2 = t.next() == Some("1");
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
        let want: Vec<&str> = t.collect();
        assert_eq!(want.last(), Some(&"end"));
        let want = &want[..want.len() - 1];
        // the generator's address ranks of each CDT's face blocks (` ba n r0 .. r(n-1)` after
        // each `bc`): the visitor's input, dropped from the calls compared
        let mut kept: Vec<&str> = Vec::new();
        let mut ranks_queue = std::collections::VecDeque::new();
        let mut j = 0;
        while j < want.len() {
            if want[j] == "ba" {
                let n: usize = want[j + 1].parse().unwrap();
                let ranks: Vec<usize> = (0..n).map(|k| want[j + 2 + k].parse().unwrap()).collect();
                blocks_checked += (n > 1) as usize;
                ranks_queue.push_back(ranks);
                j += 2 + n;
            } else {
                kept.push(want[j]);
                j += 1;
            }
        }
        let want = &kept[..];

        let log: Log = Rc::new(RefCell::new(Vec::new()));
        let mut visitor = Surface_intersection_visitor_for_corefinement::new(Rec_uv(log.clone()), Rec_ob(log.clone()), tm1_lt_tm2);
        visitor.cdt_face_block_ranks = ranks_queue;
        let (mut tm2, mut tm1) = (meshes.pop().unwrap(), meshes.pop().unwrap());
        let (res, mut nodes, mut visitor) = {
            let mut functor = Intersection_of_triangle_meshes::new(&tm1, &tm2, tm1_lt_tm2, visitor);
            functor.face_boxes_below_edge_boxes = [o1, o2];
            let res = functor.run(true, true);
            (res, functor.nodes, functor.visitor)
        };
        if res.is_ok() {
            visitor.finalize_split(&mut nodes, &mut tm1, &mut tm2);
            visitor.finalize_triangulate(&mut nodes, &mut tm1, &mut tm2);
            dump_mesh(&log, &tm1);
            dump_mesh(&log, &tm2);
        } else {
            push(&log, "si".to_string());
        }
        let got = log.borrow();
        for (j, w) in want.iter().enumerate() {
            assert!(j < got.len(), "case {case}: the port stops at token {j} of {} (want {w})", want.len());
            assert_eq!(got[j], *w, "case {case}: token {j} (want {:?}, got {:?})", &want[j.saturating_sub(60)..(j + 20).min(want.len())], &got[j.saturating_sub(60)..(j + 20).min(got.len())]);
        }
        assert_eq!(got.len(), want.len(), "case {case}: token count");
        cases += 1;
        splits += got.iter().filter(|s| *s == "bs").count();
        new_vertices += got.iter().filter(|s| *s == "nv").count();
        retri_edges += got.iter().filter(|s| *s == "re").count();
        subfaces += got.iter().filter(|s| *s == "af").count();
        faces += got.iter().filter(|s| *s == "bc").count();
    }
    assert_eq!(cases, CASES);
    eprintln!("corefinement_triangulate: {cases} mesh pairs, {splits} edges split, {new_vertices} new vertices, {faces} faces triangulated into {subfaces} new faces with {retri_edges} new edges ({blocks_checked} triangulations of several face blocks, their address order from the vectors): every call and both meshes after finalize equal");
}
