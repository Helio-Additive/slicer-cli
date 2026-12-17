//! The CGAL arm of CSGMesh/PerformCSGMeshBooleans.hpp on cgal-min (R1052) against the pin's header
//! compiled over `csg::CSGPart`: tests/data/perform_csg_mesh_booleans_cgal/gen.cpp runs, over lists
//! of one to four parts (cubes, spheres and cylinders with a float transform: identity, a turn with
//! a move and a scale, a mirror; operations Union / Difference / Intersection; Push ... Pop groups;
//! parts without a mesh or with an empty one; every eighth part crosses itself, so its boolean
//! fails), `csg::get_cgalmesh` (20-42) of every part,
//! `csg::check_csgmesh_booleans(range)` (263-320) and `csg::perform_csgmesh_booleans(range)`
//! (363-369: `perform_csgmesh_booleans_cgal` 162-208 with `detail_cgal::get_cgalptrs` 100-112 and
//! `detail_cgal::perform_csg` 76-97, i.e. `MeshBoolean::cgal::plus / minus / intersect` on
//! CGALMesh). Every part's Surface_mesh (the points' doubles, the faces' vertices), the check's
//! reason and part name and the result's Surface_mesh, or the failure, must be the pin's.
//!
//! The corefinement's allocator orders (MeshBoolean's FIDELITY-NOTE): the generator records, per
//! boolean call, whether `A.m` lay below `B.m`, the box vectors' order of both filter calls and
//! each corefinement CDT's face block ranks; the kernel of this test hands each call of the port
//! the orders of the pin's call of the same number and requires the same operation there. (The
//! orders are the process's: two runs of the generator record different orders and results.)

use std::cell::RefCell;
use std::collections::VecDeque;
use std::fmt::Write as _;
use std::io::Read;

use cgal_min::polygon_mesh_processing::corefinement::{corefine_and_compute_difference, corefine_and_compute_intersection, corefine_and_compute_union, parameters, Allocator_orders};
use libslic3r::csg_mesh::csg_mesh::{CSGPart, CSGStackOp, CSGType, MeshPtr};
use libslic3r::csg_mesh::perform_csg_mesh_booleans::{check_csgmesh_booleans, get_cgalmesh, perform_csgmesh_booleans, BooleanFailReason};
use libslic3r::geometry::Transform3D;
use libslic3r::mesh_boolean::cgal::{corefinement_error_text, CGALMesh, CgalMeshBooleanKernel, EpicMesh};
use libslic3r::model::ModelMesh;
use libslic3r::normal_utils::indexed_triangle_set;
use libslic3r::texture_to_color::cgal_utils::{SM_Face_index, SM_Halfedge_index};
use libslic3r::triangle_mesh::{Vec3f, Vec3i};

/// One boolean call of the pin: the operation (0 plus, 1 minus, 2 intersect), its orders, whether
/// it ended in RuntimeError
struct Recorded {
    op: usize,
    orders: Allocator_orders,
    failed: bool,
}

/// cgal-min's corefinement, each call run with the orders the pin's call of the same number had
struct CgalMin {
    calls: RefCell<VecDeque<Recorded>>,
    /// per call of the port: did it succeed
    done: RefCell<Vec<bool>>,
}

impl CgalMin {
    fn next(&self, op: usize) -> (Allocator_orders, bool) {
        let r = self.calls.borrow_mut().pop_front().expect("the port makes a boolean call the pin did not make");
        assert_eq!(r.op, op, "the port's boolean call is not the pin's operation");
        (r.orders, r.failed)
    }
    fn note(&self, failed: bool, r: Result<bool, String>) -> Result<bool, String> {
        let ok = matches!(r, Ok(true));
        assert_eq!(!ok, failed, "the port's boolean call ends as the pin's does not ({r:?})");
        self.done.borrow_mut().push(ok);
        r
    }
}

macro_rules! not_reached {
    () => {
        unreachable!("not reached by PerformCSGMeshBooleans.hpp")
    };
}

impl CgalMeshBooleanKernel for CgalMin {
    fn corefine_and_compute_difference(&self, a: &mut EpicMesh, b: &mut EpicMesh, r: &mut EpicMesh) -> Result<bool, String> {
        let p = || parameters::throw_on_self_intersection(true);
        let (o, failed) = self.next(1);
        self.note(failed, corefine_and_compute_difference(a, b, r, p(), p(), o).map_err(corefinement_error_text))
    }
    fn corefine_and_compute_union(&self, a: &mut EpicMesh, b: &mut EpicMesh, r: &mut EpicMesh) -> Result<bool, String> {
        let p = || parameters::throw_on_self_intersection(true);
        let (o, failed) = self.next(0);
        self.note(failed, corefine_and_compute_union(a, b, r, p(), p(), o).map_err(corefinement_error_text))
    }
    fn corefine_and_compute_intersection(&self, a: &mut EpicMesh, b: &mut EpicMesh, r: &mut EpicMesh) -> Result<bool, String> {
        let p = || parameters::throw_on_self_intersection(true);
        let (o, failed) = self.next(2);
        self.note(failed, corefine_and_compute_intersection(a, b, r, p(), p(), o).map_err(corefinement_error_text))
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

fn hf(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).expect("hex"))
}

/// the generator's `Hashed::emit`: FNV-1a of the block's text and its line count
fn hashed(out: &mut String, tag: &str, text: &str) {
    let mut h: u64 = 1469598103934665603;
    let mut lines = 0usize;
    for c in text.bytes() {
        h = (h ^ c as u64).wrapping_mul(1099511628211);
        lines += (c == b'\n') as usize;
    }
    writeln!(out, "S# {tag} {h:016x} {lines}").unwrap();
}

fn read_its(lines: &[&str], i: &mut usize) -> indexed_triangle_set {
    let t: Vec<usize> = lines[*i].split(' ').skip(1).map(|t| t.parse().unwrap()).collect();
    *i += 1;
    let mut its = indexed_triangle_set::default();
    for _ in 0..t[0] {
        let f: Vec<&str> = lines[*i].split(' ').collect();
        assert_eq!(f[0], "V");
        its.vertices.push(Vec3f::new(hf(f[1]), hf(f[2]), hf(f[3])));
        *i += 1;
    }
    for _ in 0..t[1] {
        let f: Vec<&str> = lines[*i].split(' ').collect();
        assert_eq!(f[0], "I");
        its.indices.push(Vec3i::new(f[1].parse().unwrap(), f[2].parse().unwrap(), f[3].parse().unwrap()));
        *i += 1;
    }
    its
}

/// the generator's `hash_cgal`: the Surface_mesh as it is
fn hash_cgal(out: &mut String, m: Option<&CGALMesh>) {
    let Some(m) = m else {
        writeln!(out, "A null").unwrap();
        return;
    };
    let sm = &m.m;
    writeln!(out, "A {} {} {}", sm.number_of_vertices(), sm.number_of_edges(), sm.number_of_faces()).unwrap();
    let mut t = String::new();
    for v in sm.vertices() {
        let p = sm.point(v);
        writeln!(t, "v {} {:016x} {:016x} {:016x}", v.0, p[0].to_bits(), p[1].to_bits(), p[2].to_bits()).unwrap();
    }
    for f in sm.faces() {
        write!(t, "f {}", f.0).unwrap();
        for v in sm.vertices_around_face(sm.halfedge_f(f)) {
            write!(t, " {}", v.0).unwrap();
        }
        writeln!(t).unwrap();
    }
    hashed(out, "cgal", &t);
}

fn reason_number(r: BooleanFailReason) -> i32 {
    match r {
        BooleanFailReason::Ok => 0,
        BooleanFailReason::MeshEmpty => 1,
        BooleanFailReason::NotBoundAVolume => 2,
        BooleanFailReason::SelfIntersect => 3,
        BooleanFailReason::NoIntersection => 4,
    }
}

#[test]
fn perform_csg_mesh_booleans_cgal_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/perform_csg_mesh_booleans_cgal/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let lines: Vec<&str> = text.lines().collect();
    let (mut cases, mut parts_seen, mut mirrored, mut without_mesh, mut groups, mut failing, mut results, mut failed_cases) = (0usize, 0usize, 0usize, 0usize, 0usize, 0usize, 0usize, 0usize);
    let mut calls_per_op = [0usize; 3];
    let (mut a_below_b, mut cdt_groups) = (0usize, 0usize);
    let mut i = 0usize;
    while i < lines.len() {
        let head: Vec<&str> = lines[i].split(' ').collect();
        assert_eq!(head[0], "C", "line {i}: {}", lines[i]);
        let c: usize = head[1].parse().unwrap();
        let n: usize = head[2].parse().unwrap();
        i += 1;
        let mut parts: Vec<CSGPart> = Vec::new();
        for _ in 0..n {
            let p: Vec<&str> = lines[i].split(' ').collect();
            assert_eq!(p[0], "P");
            let operation = match p[1] {
                "0" => CSGType::Union,
                "1" => CSGType::Difference,
                _ => CSGType::Intersection,
            };
            let stack_operation = match p[2] {
                "0" => CSGStackOp::Push,
                "1" => CSGStackOp::Continue,
                _ => CSGStackOp::Pop,
            };
            let has_mesh = p[3] == "1";
            let name = p[4].to_string();
            i += 1;
            let t: Vec<f32> = lines[i].split(' ').skip(1).map(hf).collect();
            assert_eq!(t.len(), 12);
            i += 1;
            let its = read_its(&lines, &mut i);
            // the rows of the Transform3f into the crate's column-major f64 matrix
            let mut transform = Transform3D::identity();
            for r in 0..3 {
                for k in 0..4 {
                    transform.matrix[k * 4 + r] = t[r * 4 + k] as f64;
                }
            }
            let linear = |r: usize, k: usize| t[r * 4 + k] as f64;
            let det = linear(0, 0) * (linear(1, 1) * linear(2, 2) - linear(1, 2) * linear(2, 1)) - linear(0, 1) * (linear(1, 0) * linear(2, 2) - linear(1, 2) * linear(2, 0))
                + linear(0, 2) * (linear(1, 0) * linear(2, 1) - linear(1, 1) * linear(2, 0));
            mirrored += (det < 0.0 && has_mesh) as usize;
            without_mesh += !has_mesh as usize;
            groups += (stack_operation == CSGStackOp::Push) as usize;
            let mesh = if has_mesh { MeshPtr::from_owned(ModelMesh::from_its(its).to_triangle_mesh()) } else { MeshPtr::new() };
            parts.push(CSGPart::with_all_fields(mesh, operation, transform, stack_operation, name));
            parts_seen += 1;
        }
        let start = i;
        while !lines[i].starts_with("E ") {
            i += 1;
        }
        // the pin's boolean calls ("O" lines) apart from what is compared
        let mut recorded: VecDeque<Recorded> = VecDeque::new();
        let mut want: Vec<&str> = Vec::new();
        for l in &lines[start..i] {
            if let Some(rest) = l.strip_prefix("O ") {
                let t: Vec<usize> = rest.split(' ').map(|t| t.parse().unwrap()).collect();
                let mut ranks = VecDeque::new();
                let mut k = 6;
                for _ in 0..t[5] {
                    let n = t[k];
                    ranks.push_back(t[k + 1..k + 1 + n].to_vec());
                    k += 1 + n;
                }
                assert_eq!(k, t.len(), "case {c}: an O line's length");
                calls_per_op[t[0]] += 1;
                a_below_b += t[1];
                cdt_groups += t[5];
                recorded.push_back(Recorded { op: t[0], orders: Allocator_orders { tm1_lt_tm2: t[1] == 1, face_boxes_below_edge_boxes: [t[2] == 1, t[3] == 1], cdt_face_block_ranks: ranks }, failed: t[4] == 1 });
            } else {
                want.push(l);
            }
        }
        i += 1;
        let pin_calls = recorded.len();

        let mut out = String::new();
        for (k, part) in parts.iter().enumerate() {
            let m = get_cgalmesh(part);
            writeln!(out, "G {k}").unwrap();
            hash_cgal(&mut out, m.as_deref());
        }
        let (reason, name) = check_csgmesh_booleans(&parts, false);
        writeln!(out, "L {} {}", reason_number(reason), if name.is_empty() { "-" } else { &name }).unwrap();
        failing += (reason != BooleanFailReason::Ok) as usize;
        let kernel = CgalMin { calls: RefCell::new(recorded), done: RefCell::new(Vec::new()) };
        match perform_csgmesh_booleans(&kernel, &parts) {
            Err(e) => {
                assert_eq!(e.0, "CGAL mesh boolean operation failed.");
                writeln!(out, "R fail").unwrap();
                failed_cases += 1;
            }
            Ok(result) => {
                writeln!(out, "R").unwrap();
                hash_cgal(&mut out, result.as_deref());
                results += result.as_deref().is_some_and(|m| m.m.number_of_faces() > 0) as usize;
            }
        }
        assert!(kernel.calls.borrow().is_empty(), "case {c}: the pin made {} more boolean calls than the port", kernel.calls.borrow().len());
        assert_eq!(kernel.done.borrow().len(), pin_calls, "case {c}: boolean calls");

        let got: Vec<&str> = out.lines().collect();
        for (k, (g, w)) in got.iter().zip(want.iter()).enumerate() {
            assert_eq!(g, w, "case {c}, line {k} of its output");
        }
        assert_eq!(got.len(), want.len(), "case {c}: line count");
        cases += 1;
    }
    let calls: usize = calls_per_op.iter().sum();
    assert!(cases >= 120 && parts_seen >= 250 && mirrored >= 50 && without_mesh >= 8 && groups >= 8 && results >= 60 && calls >= 250 && failed_cases >= 8, "{cases} {parts_seen} {mirrored} {without_mesh} {groups} {failing} {results} {calls} {failed_cases}");
    assert!(calls_per_op.iter().all(|&n| n >= 20), "{calls_per_op:?}");
    println!(
        "perform_csg_mesh_booleans_cgal_native_parity: {cases} cases equal ({parts_seen} parts, {mirrored} mirrored, {without_mesh} without a mesh, {groups} Push..Pop groups, {failing} cases with a failing part; {calls} boolean calls: plus {}, minus {}, intersect {}, {a_below_b} with A below B, {cdt_groups} retriangulations with recorded face blocks; {failed_cases} cases end in the RuntimeError, {results} results with faces)",
        calls_per_op[0], calls_per_op[1], calls_per_op[2]
    );
}
