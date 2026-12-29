//! CGAL 5.4's `PMP::corefine_and_compute_union / _intersection / _difference(tm1, tm2, out, p, p)`
//! with `p = throw_on_self_intersection(true)` (MeshBoolean.cpp 256-272: the output a third mesh)
//! against cgal-min's, on the vectors of tests/data/corefine_and_compute/gen.cpp: per case the
//! returned bool and the whole output mesh (every halfedge's next / prev / target / face, every
//! vertex's halfedge and point bits, every face's halfedge), or the throw of a self-intersecting
//! input, equal. The allocator's orders (the meshes' address order, the box vectors of both filter
//! calls, each corefinement CDT's face block ranks) come from the generator's allocation log.
//! Pairs that do not meet, an open mesh beside a closed one, and components without intersection
//! edges take the output builder's `Side_of_triangle_mesh` over the exact kernel.

use std::collections::VecDeque;
use std::io::Read;

use cgal_min::polygon_mesh_processing::corefinement::{corefine_and_compute_difference, corefine_and_compute_intersection, corefine_and_compute_union, parameters, Allocator_orders, Corefinement_error};
use cgal_min::polygon_mesh_processing::polygon_soup_to_polygon_mesh::polygon_soup_to_polygon_mesh;
use cgal_min::surface_mesh::{Point_3, SM_Face_index, SM_Halfedge_index, SM_Vertex_index, Surface_mesh};

/// the generator's case count
const CASES: usize = 312;

fn dump_mesh(tm: &Surface_mesh) -> Vec<String> {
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
    }
    for i in 0..nf {
        s.push(tm.halfedge_f(SM_Face_index::new(i)).idx().to_string());
    }
    s
}

#[test]
fn corefine_and_compute_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/corefine_and_compute/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut cases, mut equal, mut throws, mut faces) = (0usize, 0usize, 0usize, 0usize);
    let mut per_op = [0usize; 3];
    for line in text.lines() {
        let mut t = line.split(' ');
        assert_eq!(t.next(), Some("case"));
        let case: usize = t.next().unwrap().parse().unwrap();
        let tm1_lt_tm2 = t.next() == Some("1");
        let op: usize = t.next().unwrap().parse().unwrap();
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
        let mut out = Surface_mesh::new();
        let orders = Allocator_orders { tm1_lt_tm2, face_boxes_below_edge_boxes: [o1, o2], cdt_face_block_ranks: ranks_queue };
        let p = || parameters::throw_on_self_intersection(true);
        let res = match op {
            0 => corefine_and_compute_union(&mut tm1, &mut tm2, &mut out, p(), p(), orders),
            1 => corefine_and_compute_intersection(&mut tm1, &mut tm2, &mut out, p(), p(), orders),
            _ => corefine_and_compute_difference(&mut tm1, &mut tm2, &mut out, p(), p(), orders),
        };
        cases += 1;
        let got: Vec<String> = match res {
            Err(Corefinement_error::Self_intersection(_)) => vec!["si".to_string()],
            Ok(b) => {
                let mut g = vec!["res".to_string(), (b as i32).to_string()];
                g.extend(dump_mesh(&out));
                g
            }
        };
        for (j, w) in want.iter().enumerate() {
            assert!(j < got.len(), "case {case} (op {op}): the port stops at token {j} of {} (want {w})", want.len());
            assert_eq!(got[j], *w, "case {case} (op {op}): token {j} (want {:?}, got {:?})", &want[j.saturating_sub(20)..(j + 10).min(want.len())], &got[j.saturating_sub(20)..(j + 10).min(got.len())]);
        }
        assert_eq!(got.len(), want.len(), "case {case}: token count");
        if want.first() == Some(&"si") {
            throws += 1;
        } else {
            faces += out.number_of_faces() as usize;
            per_op[op] += 1;
        }
        equal += 1;
    }
    assert_eq!(cases, CASES);
    assert_eq!(equal, CASES);
    eprintln!("corefine_and_compute: {cases} cases: {equal} equal (union {}, intersection {}, difference {}, {throws} throws; {faces} output faces), every result and output mesh equal", per_op[0], per_op[1], per_op[2]);
}
