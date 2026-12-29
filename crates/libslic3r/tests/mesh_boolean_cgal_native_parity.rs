//! MeshBoolean.cpp 256-298 and 406-458, the CGAL booleans of namespace `cgal` (`minus`, `plus`,
//! `intersect` on TriangleMesh and on indexed_triangle_set: `_mesh_boolean_do`,
//! `triangle_mesh_to_cgal`, `_cgal_do` with `_cgal_diff` / `_cgal_union` / `_cgal_intersection`,
//! `cgal_to_triangle_mesh` / `cgal_to_indexed_triangle_set`) against the pin's
//! (tests/data/mesh_boolean_cgal/gen.cpp includes MeshBoolean.cpp), on cgal-min's
//! `corefine_and_compute_*` (verified against CGAL 5.4 in crates/cgal-min): the resulting mesh
//! (vertex float bits, triangles) or the failure ("CGAL mesh boolean operation failed.") equal.
//!
//! The corefinement's allocator orders (MeshBoolean's FIDELITY-NOTE): the first pass runs each
//! call with the orders the pin's process had (the box vectors and the triangulations' face blocks
//! from the generator's allocation log; `A.m` above `B.m`, as `_mesh_boolean_do`'s two locals lie
//! in the compiled code: with `A` below `B` case 72 differs) and requires every case equal; the second pass runs the trait's
//! default bodies (`default_allocator_orders`) and reports how many results are the same.

use std::cell::RefCell;
use std::collections::VecDeque;
use std::io::Read;

use cgal_min::polygon_mesh_processing::corefinement::{corefine_and_compute_difference, corefine_and_compute_intersection, corefine_and_compute_union, parameters, Allocator_orders};
use libslic3r::mesh_boolean::cgal::{corefinement_error_text, intersect, intersect_its, minus, minus_its, plus, plus_its, CgalMeshBooleanKernel, EpicMesh};
use libslic3r::model::ModelMesh;
use libslic3r::normal_utils::indexed_triangle_set;
use libslic3r::texture_to_color::cgal_utils::{SM_Face_index, SM_Halfedge_index};
use libslic3r::triangle_mesh::{Vec3f, Vec3i};

/// The kernel with cgal-min's corefinement, run with the orders recorded for the call (`None`:
/// the trait's default bodies, `default_allocator_orders`); the members MeshBoolean's booleans do
/// not reach are not called by this test.
struct CgalMin {
    orders: RefCell<Option<Allocator_orders>>,
}

macro_rules! not_reached {
    () => {
        unreachable!("not reached by MeshBoolean's minus / plus / intersect")
    };
}

impl CgalMeshBooleanKernel for CgalMin {
    fn corefine_and_compute_difference(&self, a: &mut EpicMesh, b: &mut EpicMesh, r: &mut EpicMesh) -> Result<bool, String> {
        let p = || parameters::throw_on_self_intersection(true);
        match self.orders.borrow_mut().take() {
            Some(o) => corefine_and_compute_difference(a, b, r, p(), p(), o).map_err(corefinement_error_text),
            None => {
                let d = CgalMinDefaults;
                d.corefine_and_compute_difference(a, b, r)
            }
        }
    }
    fn corefine_and_compute_union(&self, a: &mut EpicMesh, b: &mut EpicMesh, r: &mut EpicMesh) -> Result<bool, String> {
        let p = || parameters::throw_on_self_intersection(true);
        match self.orders.borrow_mut().take() {
            Some(o) => corefine_and_compute_union(a, b, r, p(), p(), o).map_err(corefinement_error_text),
            None => CgalMinDefaults.corefine_and_compute_union(a, b, r),
        }
    }
    fn corefine_and_compute_intersection(&self, a: &mut EpicMesh, b: &mut EpicMesh, r: &mut EpicMesh) -> Result<bool, String> {
        let p = || parameters::throw_on_self_intersection(true);
        match self.orders.borrow_mut().take() {
            Some(o) => corefine_and_compute_intersection(a, b, r, p(), p(), o).map_err(corefinement_error_text),
            None => CgalMinDefaults.corefine_and_compute_intersection(a, b, r),
        }
    }
    fn sdf_values(&self, _mesh: &EpicMesh) -> Vec<f64> {
        not_reached!()
    }
    fn segmentation_from_sdf_values(&self, _mesh: &EpicMesh, _sdf: &[f64], _segment_ids: &mut Vec<usize>, _number_of_clusters: usize, _smoothing_lambda: f64) -> usize {
        not_reached!()
    }
    fn copy_selected_faces(&self, _mesh: &EpicMesh, _segment_ids: &[usize], _id: usize, _out: &mut EpicMesh) {
        not_reached!()
    }
    fn triangulate_hole(&self, _mesh: &mut EpicMesh, _border_halfedge: SM_Halfedge_index, _patch_faces: &mut Vec<SM_Face_index>) {
        not_reached!()
    }
    fn join(&self, _mesh: &mut EpicMesh, _other: &EpicMesh) {
        not_reached!()
    }
}

/// The trait's default bodies for the three booleans
struct CgalMinDefaults;

impl CgalMeshBooleanKernel for CgalMinDefaults {
    fn sdf_values(&self, _mesh: &EpicMesh) -> Vec<f64> {
        not_reached!()
    }
    fn segmentation_from_sdf_values(&self, _mesh: &EpicMesh, _sdf: &[f64], _segment_ids: &mut Vec<usize>, _number_of_clusters: usize, _smoothing_lambda: f64) -> usize {
        not_reached!()
    }
    fn copy_selected_faces(&self, _mesh: &EpicMesh, _segment_ids: &[usize], _id: usize, _out: &mut EpicMesh) {
        not_reached!()
    }
    fn triangulate_hole(&self, _mesh: &mut EpicMesh, _border_halfedge: SM_Halfedge_index, _patch_faces: &mut Vec<SM_Face_index>) {
        not_reached!()
    }
    fn join(&self, _mesh: &mut EpicMesh, _other: &EpicMesh) {
        not_reached!()
    }
}

fn f(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).unwrap())
}

fn read_its<'a>(t: &mut impl Iterator<Item = &'a str>) -> indexed_triangle_set {
    let mut its = indexed_triangle_set::default();
    let nv: usize = t.next().unwrap().parse().unwrap();
    for _ in 0..nv {
        let (x, y, z) = (f(t.next().unwrap()), f(t.next().unwrap()), f(t.next().unwrap()));
        its.vertices.push(Vec3f::new(x, y, z));
    }
    let nf: usize = t.next().unwrap().parse().unwrap();
    for _ in 0..nf {
        let (a, b, c): (i32, i32, i32) = (t.next().unwrap().parse().unwrap(), t.next().unwrap().parse().unwrap(), t.next().unwrap().parse().unwrap());
        its.indices.push(Vec3i::new(a, b, c));
    }
    its
}

fn its_tokens(its: &indexed_triangle_set) -> Vec<String> {
    let mut g = vec![its.vertices.len().to_string()];
    for v in &its.vertices {
        for c in [v.x, v.y, v.z] {
            g.push(format!("{:x}", c.to_bits()));
        }
    }
    g.push(its.indices.len().to_string());
    for t in &its.indices {
        for k in 0..3 {
            g.push(t[k].to_string());
        }
    }
    g
}

/// One call of the case: `fail`, or `res` and the resulting mesh
fn run(kernel: &CgalMin, op: usize, ov: usize, a: &indexed_triangle_set, b: &indexed_triangle_set) -> Vec<String> {
    let (res, out) = if ov == 0 {
        let mut ta = ModelMesh::from_its(a.clone());
        let tb = ModelMesh::from_its(b.clone());
        let r = match op {
            0 => minus(kernel, &mut ta, &tb),
            1 => plus(kernel, &mut ta, &tb),
            _ => intersect(kernel, &mut ta, &tb),
        };
        (r, ta.its.clone())
    } else {
        let mut ra = a.clone();
        let r = match op {
            0 => minus_its(kernel, &mut ra, b),
            1 => plus_its(kernel, &mut ra, b),
            _ => intersect_its(kernel, &mut ra, b),
        };
        (r, ra)
    };
    match res {
        Err(e) => {
            assert_eq!(e.0, "CGAL mesh boolean operation failed.");
            vec!["fail".to_string()]
        }
        Ok(()) => {
            let mut g = vec!["res".to_string()];
            g.extend(its_tokens(&out));
            g
        }
    }
}

#[test]
fn mesh_boolean_cgal_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/mesh_boolean_cgal/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut cases, mut fails, mut faces, mut same_with_defaults) = (0usize, 0usize, 0usize, 0usize);
    let mut per = [[0usize; 2]; 3];
    for line in text.lines() {
        let mut t = line.split(' ');
        assert_eq!(t.next(), Some("case"));
        let case: usize = t.next().unwrap().parse().unwrap();
        let op: usize = t.next().unwrap().parse().unwrap();
        let ov: usize = t.next().unwrap().parse().unwrap();
        let a = read_its(&mut t);
        let b = read_its(&mut t);
        assert_eq!(t.next(), Some("boxes"));
        let o1 = t.next() == Some("1");
        let o2 = t.next() == Some("1");
        assert_eq!(t.next(), Some("cb"));
        let ngroups: usize = t.next().unwrap().parse().unwrap();
        let mut ranks = VecDeque::new();
        for _ in 0..ngroups {
            let n: usize = t.next().unwrap().parse().unwrap();
            ranks.push_back((0..n).map(|_| t.next().unwrap().parse().unwrap()).collect::<Vec<usize>>());
        }
        let want: Vec<&str> = t.collect();
        assert_eq!(want.last(), Some(&"end"));
        let want = &want[..want.len() - 1];

        let kernel = CgalMin { orders: RefCell::new(Some(Allocator_orders { tm1_lt_tm2: false, face_boxes_below_edge_boxes: [o1, o2], cdt_face_block_ranks: ranks })) };
        let got = run(&kernel, op, ov, &a, &b);
        for (j, w) in want.iter().enumerate() {
            assert!(j < got.len(), "case {case} (op {op}, overload {ov}): the port stops at token {j} of {} (want {w})", want.len());
            assert_eq!(got[j], *w, "case {case} (op {op}, overload {ov}): token {j} (want {:?}, got {:?})", &want[j.saturating_sub(12)..(j + 6).min(want.len())], &got[j.saturating_sub(12)..(j + 6).min(got.len())]);
        }
        assert_eq!(got.len(), want.len(), "case {case}: token count");
        if want.first() == Some(&"fail") {
            fails += 1;
        } else {
            per[op][ov] += 1;
            faces += want[1 + 1 + 3 * want[1].parse::<usize>().unwrap()].parse::<usize>().unwrap();
        }

        // the trait's default bodies (default_allocator_orders)
        let defaults = CgalMin { orders: RefCell::new(None) };
        if run(&defaults, op, ov, &a, &b) == got {
            same_with_defaults += 1;
        }
        cases += 1;
    }
    assert_eq!(cases, 432);
    eprintln!(
        "MeshBoolean cgal booleans: {cases} cases equal with the recorded orders (minus {}+{}, plus {}+{}, intersect {}+{} on TriangleMesh+its; {fails} failures; {faces} result triangles); with the default orders {same_with_defaults} of {cases} give the same result",
        per[0][0], per[0][1], per[1][0], per[1][1], per[2][0], per[2][1]
    );
}
