//! CGAL 5.4's `PMP::clip(tm, clipper, np_tm, np_c)` with `throw_on_self_intersection(false)` on
//! both lists (CutSurface.cpp 2577-2589; clip.h: the intersection written into `tm` itself with
//! `use_bool_op_to_clip_surface(true)`) against cgal-min's, on the vectors of
//! tests/data/clip/gen.cpp: open height fields and closed meshes clipped by closed meshes; per
//! case the returned bool and `tm` after the call (every halfedge's next / prev / target / face,
//! every vertex's halfedge, point bits and removed flag, every face's halfedge and removed flag,
//! every edge's removed flag) equal. The allocator's orders come from the generator's allocation log.

use std::collections::VecDeque;
use std::io::Read;

use cgal_min::polygon_mesh_processing::clip::clip;
use cgal_min::polygon_mesh_processing::corefinement::{parameters, Allocator_orders};
use cgal_min::polygon_mesh_processing::internal::corefinement::visitor::Default_visitor;
use cgal_min::polygon_mesh_processing::polygon_soup_to_polygon_mesh::polygon_soup_to_polygon_mesh;
use cgal_min::surface_mesh::{Point_3, SM_Edge_index, SM_Face_index, SM_Halfedge_index, SM_Vertex_index, Surface_mesh};

/// the generator's case count
const CASES: usize = 160;

fn dump_state(tm: &Surface_mesh) -> Vec<String> {
    let (nv, nh, nf) = (tm.num_vertices(), tm.num_halfedges(), tm.num_faces());
    let mut s = vec!["mesh".to_string(), nv.to_string(), nh.to_string(), nf.to_string()];
    for i in 0..nh {
        let h = SM_Halfedge_index::new(i);
        s.push(tm.next(h).idx().to_string());
        s.push(tm.prev(h).idx().to_string());
        s.push(tm.target(h).idx().to_string());
        s.push(tm.face(h).idx().to_string());
    }
    for i in 0..nv {
        let v = SM_Vertex_index::new(i);
        let p = tm.point(v);
        s.push(tm.halfedge_v(v).idx().to_string());
        for c in p {
            s.push(format!("{:x}", c.to_bits()));
        }
        s.push((tm.is_removed_v(v) as i32).to_string());
    }
    for i in 0..nf {
        let f = SM_Face_index::new(i);
        s.push(tm.halfedge_f(f).idx().to_string());
        s.push((tm.is_removed_f(f) as i32).to_string());
    }
    for i in 0..nh / 2 {
        s.push((tm.is_removed_e(SM_Edge_index::new(i)) as i32).to_string());
    }
    s
}

#[test]
fn clip_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/clip/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut cases, mut faces, mut removed) = (0usize, 0usize, 0usize);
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
        assert_eq!(t.next(), Some("cb"));
        let ngroups: usize = t.next().unwrap().parse().unwrap();
        let mut ranks_queue = VecDeque::new();
        for _ in 0..ngroups {
            let n: usize = t.next().unwrap().parse().unwrap();
            ranks_queue.push_back((0..n).map(|_| t.next().unwrap().parse().unwrap()).collect::<Vec<usize>>());
        }
        let want: Vec<&str> = t.collect();
        assert_eq!(want.last(), Some(&"end"));
        let want = &want[..want.len() - 1];

        let (mut tm2, mut tm1) = (meshes.pop().unwrap(), meshes.pop().unwrap());
        let orders = Allocator_orders { tm1_lt_tm2, face_boxes_below_edge_boxes: [o1, o2], cdt_face_block_ranks: ranks_queue };
        let res = clip(&mut tm1, &mut tm2, parameters::throw_on_self_intersection(false), parameters::throw_on_self_intersection(false), Default_visitor, orders);
        let got: Vec<String> = match res {
            Err(_) => vec!["ex".to_string()],
            Ok((b, _, _)) => {
                let mut g = vec!["res".to_string(), (b as i32).to_string()];
                g.extend(dump_state(&tm1));
                g
            }
        };
        for (j, w) in want.iter().enumerate() {
            assert!(j < got.len(), "case {case}: the port stops at token {j} of {} (want {w})", want.len());
            assert_eq!(got[j], *w, "case {case}: token {j} (want {:?}, got {:?})", &want[j.saturating_sub(20)..(j + 10).min(want.len())], &got[j.saturating_sub(20)..(j + 10).min(got.len())]);
        }
        assert_eq!(got.len(), want.len(), "case {case}: token count");
        faces += tm1.number_of_faces() as usize;
        removed += tm1.number_of_removed_faces() as usize;
        cases += 1;
    }
    assert_eq!(cases, CASES);
    eprintln!("clip: {cases} cases equal ({faces} faces kept, {removed} removed): every result and clipped mesh equal");
}
