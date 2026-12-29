//! CSGMesh/PerformCSGMeshBooleans.hpp on mcut-min and cgal-min (R1051) against the pin's header
//! compiled over `csg::CSGPart`, linking the engine's libslic3r and libmcut.a:
//! tests/data/perform_csg_mesh_booleans/gen.cpp runs, over lists of one to six parts (cubes,
//! spheres and cylinders with a float transform: identity, a turn with a move and a scale, a
//! mirror; operations Union / Difference / Intersection; Push ... Pop groups; parts without a mesh
//! or with an empty one), `csg::get_mcutmesh` (47-70) of every part,
//! `csg::check_csgmesh_booleans(range, true)` and `csg::check_csgmesh_booleans(range)` (263-360,
//! the mcut and the CGAL arm, the latter through `get_cgalmesh` 20-42) and
//! `csg::perform_csgmesh_booleans_mcut(range)` (372-378: the stack machine 212-259 with
//! `detail_mcut::get_mcutptrs` 144-156 and `detail_mcut::perform_csg` 120-141, i.e.
//! `MeshBoolean::mcut::do_boolean`). Every part's McutMesh (its float transform bit for bit, the
//! faces flipped for a mirror), both checks' reason and part name and the result's McutMesh
//! arrays must be the pin's.

use std::fmt::Write as _;
use std::io::Read;

use libslic3r::csg_mesh::csg_mesh::{CSGPart, CSGStackOp, CSGType, MeshPtr};
use libslic3r::csg_mesh::perform_csg_mesh_booleans::{check_csgmesh_booleans, get_mcutmesh, perform_csgmesh_booleans_mcut, BooleanFailReason};
use libslic3r::geometry::Transform3D;
use libslic3r::mesh_boolean::mcut::{McutMesh, McutMinApi};
use libslic3r::model::ModelMesh;
use libslic3r::normal_utils::indexed_triangle_set;
use libslic3r::triangle_mesh::{Vec3f, Vec3i};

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

fn hash_mcut(out: &mut String, m: Option<&McutMesh>) {
    let Some(m) = m else {
        writeln!(out, "A null").unwrap();
        return;
    };
    writeln!(out, "A {} {} {}", m.vertex_coords_array.len(), m.face_indices_array.len(), m.face_sizes_array.len()).unwrap();
    let mut t = String::new();
    for d in m.vertex_coords_array.iter() {
        writeln!(t, "{:016x}", d.to_bits()).unwrap();
    }
    for i in m.face_indices_array.iter() {
        writeln!(t, "{i}").unwrap();
    }
    for s in m.face_sizes_array.iter() {
        writeln!(t, "{s}").unwrap();
    }
    hashed(out, "mcut", &t);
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
fn perform_csg_mesh_booleans_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/perform_csg_mesh_booleans/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    // mcut's own banner and kernel prints go to the same stdout
    let lines: Vec<&str> = text.lines().filter(|l| !l.starts_with("NOTE: MCUT") && !l.starts_with("[mcut-kernel]")).collect();
    let api = McutMinApi;
    let (mut cases, mut parts_seen, mut mirrored, mut without_mesh, mut groups, mut failing, mut results) = (0usize, 0usize, 0usize, 0usize, 0usize, 0usize, 0usize);
    let mut i = 0usize;
    while i < lines.len() {
        let head: Vec<&str> = lines[i].split(' ').collect();
        assert_eq!(head[0], "C", "line {i}: {} (a case the library did not finish?)", lines[i]);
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
        let want: Vec<&str> = lines[start..i].to_vec();
        i += 1;

        let mut out = String::new();
        for (k, part) in parts.iter().enumerate() {
            let m = get_mcutmesh(part);
            writeln!(out, "G {k}").unwrap();
            hash_mcut(&mut out, m.as_deref());
        }
        let (reason, name) = check_csgmesh_booleans(&parts, true);
        writeln!(out, "K {} {}", reason_number(reason), if name.is_empty() { "-" } else { &name }).unwrap();
        failing += (reason != BooleanFailReason::Ok) as usize;
        let (reason, name) = check_csgmesh_booleans(&parts, false);
        writeln!(out, "L {} {}", reason_number(reason), if name.is_empty() { "-" } else { &name }).unwrap();
        let result = perform_csgmesh_booleans_mcut(&api, &parts);
        writeln!(out, "R").unwrap();
        hash_mcut(&mut out, result.as_deref());
        results += result.as_deref().is_some_and(|m| !m.vertex_coords_array.is_empty()) as usize;

        let got: Vec<&str> = out.lines().collect();
        assert_eq!(got.len(), want.len(), "case {c}: line count");
        for (k, (g, w)) in got.iter().zip(want.iter()).enumerate() {
            assert_eq!(g, w, "case {c}, line {k} of its output");
        }
        cases += 1;
    }
    assert!(cases >= 140 && parts_seen >= 400 && mirrored >= 60 && without_mesh >= 20 && groups >= 20 && failing >= 10 && results >= 100, "{cases} {parts_seen} {mirrored} {without_mesh} {groups} {failing} {results}");
    println!(
        "perform_csg_mesh_booleans_native_parity: {cases} cases equal ({parts_seen} parts, {mirrored} mirrored, {without_mesh} without a mesh, {groups} Push..Pop groups, {failing} cases with a failing part, {results} results with a mesh)"
    );
}
