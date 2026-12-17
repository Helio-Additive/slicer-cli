//! MeshBoolean.cpp's mcut namespace on mcut-min (`mesh_boolean::mcut::McutMinApi`, R1050) against
//! the engine's own compiled functions, which link the engine's libmcut.a:
//! tests/data/mesh_boolean_mcut/gen.cpp drives `mcut::make_boolean` (949-988), `mcut::do_boolean`
//! (853-947) and `mcut::do_boolean_single` (652-851) over cubes, spheres and cylinders, turned
//! and moved, sources of several parts, cut meshes with a part away from the source, meshes apart
//! and empty sources, with the four operations; then the backend-neutral `MeshBoolean::make_boolean`
//! (992-1001: mcut in this build) and `openmeshcraft::make_boolean` / `openmeshcraft::is_enabled`
//! (488-510, the build without OpenMeshCraft). Per case the return value, every progress value
//! (bit for bit), the failure callbacks and the result (make_boolean's meshes, or the McutMesh
//! arrays, hashed) must be the engine's.

use std::cell::{Cell, RefCell};
use std::fmt::Write as _;
use std::io::Read;

use libslic3r::mesh_boolean::mcut::{do_boolean, do_boolean_single, make_boolean, triangle_mesh_to_mcut_its, McutMesh, McutMinApi};
use libslic3r::mesh_boolean::openmeshcraft;
use libslic3r::model::ModelMesh as TriangleMesh;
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

fn hash_its(out: &mut String, its: &indexed_triangle_set) {
    writeln!(out, "M {} {}", its.vertices.len(), its.indices.len()).unwrap();
    let mut t = String::new();
    for v in its.vertices.iter() {
        writeln!(t, "{:08x} {:08x} {:08x}", v[0].to_bits(), v[1].to_bits(), v[2].to_bits()).unwrap();
    }
    for f in its.indices.iter() {
        writeln!(t, "{} {} {}", f[0], f[1], f[2]).unwrap();
    }
    hashed(out, "its", &t);
}

fn hash_mcut(out: &mut String, m: &McutMesh) {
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

#[test]
fn mesh_boolean_mcut_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/mesh_boolean_mcut/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    // mcut's own banner and kernel prints go to the same stdout
    let lines: Vec<&str> = text.lines().filter(|l| !l.starts_with("NOTE: MCUT") && !l.starts_with("[mcut-kernel]")).collect();
    let api = McutMinApi;
    let mut cases = [0usize; 5];
    let mut succeeded = 0usize;
    let mut i = 0usize;
    while i < lines.len() {
        let head: Vec<&str> = lines[i].split(' ').collect();
        assert_eq!(head[0], "C", "line {i}: {}", lines[i]);
        let c: usize = head[1].parse().unwrap();
        let mode: usize = head[2].parse().unwrap();
        let op = head[3];
        i += 1;
        let a = read_its(&lines, &mut i);
        let b = read_its(&lines, &mut i);
        let start = i;
        while !lines[i].starts_with("E ") {
            i += 1;
        }
        let want: Vec<&str> = lines[start..i].to_vec();
        i += 1;

        let progress: RefCell<Vec<f32>> = RefCell::new(Vec::new());
        let failed = Cell::new(0i32);
        let progress_cb = |p: f32| progress.borrow_mut().push(p);
        let failed_cb = || failed.set(failed.get() + 1);
        let mut tail = String::new();
        if mode == 0 || mode == 3 || mode == 4 {
            let mut dst: Vec<TriangleMesh> = Vec::new();
            let (sm, cm) = (TriangleMesh::from_its(a), TriangleMesh::from_its(b));
            match mode {
                0 => make_boolean(&api, &sm, &cm, &mut dst, op, None, Some(&progress_cb), Some(&failed_cb)),
                3 => libslic3r::mesh_boolean::make_boolean(&api, &sm, &cm, &mut dst, op, None, Some(&progress_cb), Some(&failed_cb)),
                _ => {
                    openmeshcraft::make_boolean(&sm, &cm, &mut dst, op, None, Some(&progress_cb), Some(&failed_cb));
                    writeln!(tail, "O {}", openmeshcraft::is_enabled() as i32).unwrap();
                }
            }
            writeln!(tail, "D {}", dst.len()).unwrap();
            for m in dst.iter() {
                hash_its(&mut tail, &m.its);
            }
            succeeded += !dst.is_empty() as usize;
        } else {
            let mut src = *triangle_mesh_to_mcut_its(&a);
            let cut = *triangle_mesh_to_mcut_its(&b);
            let ret = if mode == 1 {
                do_boolean_single(&api, &mut src, &cut, op, None, Some(&progress_cb))
            } else {
                do_boolean(&api, &mut src, &cut, op, None, Some(&progress_cb), Some(&failed_cb))
            };
            writeln!(tail, "R {}", ret as i32).unwrap();
            hash_mcut(&mut tail, &src);
            succeeded += ret as usize;
        }
        let mut got = String::new();
        write!(got, "P {}", progress.borrow().len()).unwrap();
        for p in progress.borrow().iter() {
            write!(got, " {:08x}", p.to_bits()).unwrap();
        }
        writeln!(got, "\nF {}", failed.get()).unwrap();
        got.push_str(&tail);
        let got_lines: Vec<&str> = got.lines().collect();
        assert_eq!(got_lines, want, "case {c} (mode {mode}, {op})");
        cases[mode] += 1;
    }
    eprintln!(
        "mesh_boolean_mcut_native_parity: {} mcut::make_boolean, {} do_boolean_single, {} do_boolean, {} MeshBoolean::make_boolean, {} openmeshcraft::make_boolean cases equal ({succeeded} with a result)",
        cases[0], cases[1], cases[2], cases[3], cases[4]
    );
    assert_eq!(cases, [50, 50, 50, 30, 30]);
}
