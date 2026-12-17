//! mesh_boolean.rs's non-CGAL conversions against the engine's compiled MeshBoolean.cpp
//! (tests/data/mesh_boolean_conversions/gen.cpp): triangle_mesh_to_eigen, eigen_to_triangle_mesh,
//! mcut::triangle_mesh_to_mcut (both overloads), mcut::empty, mcut::mcut_to_triangle_mesh and
//! mcut::merge_mcut_meshes, bit for bit.
use libslic3r::geometry::geometry::Transform3d;
use libslic3r::mesh_boolean::mcut::{empty, mcut_to_triangle_mesh, merge_mcut_meshes, triangle_mesh_to_mcut, triangle_mesh_to_mcut_its, McutMesh};
use libslic3r::mesh_boolean::{eigen_to_triangle_mesh, triangle_mesh_to_eigen, EigenMesh};
use libslic3r::model::ModelMesh as TriangleMesh;
use libslic3r::normal_utils::indexed_triangle_set;
use libslic3r::triangle_mesh::{Vec3f, Vec3i};
use std::io::Read;

fn hf(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).expect("hex"))
}
fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

struct Rows<'a> {
    rows: Vec<&'a str>,
    at: usize,
}

impl<'a> Rows<'a> {
    fn next(&mut self) -> Vec<&'a str> {
        let t = self.rows[self.at].split_ascii_whitespace().collect();
        self.at += 1;
        t
    }
    fn its(&mut self, tag: &str) -> indexed_triangle_set {
        let h = self.next();
        assert_eq!(h[0], tag);
        let (nv, nf): (usize, usize) = (h[1].parse().unwrap(), h[2].parse().unwrap());
        let mut its = indexed_triangle_set::default();
        for _ in 0..nv {
            let t = self.next();
            its.vertices.push(Vec3f::new(hf(t[1]), hf(t[2]), hf(t[3])));
        }
        for _ in 0..nf {
            let t = self.next();
            its.indices.push(Vec3i::new(t[1].parse().unwrap(), t[2].parse().unwrap(), t[3].parse().unwrap()));
        }
        its
    }
    fn mcut(&mut self, tag: &str) -> (McutMesh, bool) {
        let h = self.next();
        assert_eq!(h[0], tag);
        let s = self.next();
        let x = self.next();
        let d = self.next();
        let m = McutMesh {
            face_sizes_array: s[1..].iter().map(|v| v.parse().unwrap()).collect(),
            face_indices_array: x[1..].iter().map(|v| v.parse().unwrap()).collect(),
            vertex_coords_array: d[1..].iter().map(|v| hd(v)).collect(),
        };
        (m, h[4] == "1")
    }
}

fn same_its(a: &indexed_triangle_set, b: &indexed_triangle_set) -> bool {
    a.indices == b.indices
        && a.vertices.len() == b.vertices.len()
        && a.vertices.iter().zip(&b.vertices).all(|(p, q)| (0..3).all(|k| p[k].to_bits() == q[k].to_bits()))
}

fn same_mcut(a: &McutMesh, b: &McutMesh) -> bool {
    a.face_sizes_array == b.face_sizes_array
        && a.face_indices_array == b.face_indices_array
        && a.vertex_coords_array.len() == b.vertex_coords_array.len()
        && a.vertex_coords_array.iter().zip(&b.vertex_coords_array).all(|(p, q)| p.to_bits() == q.to_bits())
}

#[test]
fn mesh_boolean_conversions_match_the_engine() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/mesh_boolean_conversions/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut r = Rows { rows: text.lines().collect(), at: 0 };
    let (mut to_eigen, mut to_mesh, mut to_mcut, mut from_mcut, mut merged) = (0usize, 0usize, 0usize, 0usize, 0usize);
    let mut bad: Vec<String> = Vec::new();
    for c in 0..150 {
        let its = r.its("E");
        let ev = r.next();
        let ef = r.next();
        let (v, f) = triangle_mesh_to_eigen(&TriangleMesh::from_its(its));
        let want_v: Vec<f64> = ev[3..].iter().map(|s| hd(s)).collect();
        let want_f: Vec<i32> = ef[3..].iter().map(|s| s.parse().unwrap()).collect();
        let got_v: Vec<f64> = (0..v.nrows()).flat_map(|i| (0..3).map(move |k| (i, k))).map(|(i, k)| v[(i, k)]).collect();
        let got_f: Vec<i32> = (0..f.nrows()).flat_map(|i| (0..3).map(move |k| (i, k))).map(|(i, k)| f[(i, k)]).collect();
        to_eigen += 1;
        if v.nrows().to_string() != ev[1] || got_v.iter().zip(&want_v).any(|(a, b)| a.to_bits() != b.to_bits()) || got_v.len() != want_v.len() || got_f != want_f {
            bad.push(format!("triangle_mesh_to_eigen {c}"));
        }
    }
    for c in 0..150 {
        let t = r.next();
        assert_eq!(t[0], "T");
        let (nv, nf): (usize, usize) = (t[1].parse().unwrap(), t[2].parse().unwrap());
        let vals: Vec<f64> = t[3..3 + 3 * nv].iter().map(|s| hd(s)).collect();
        let idx: Vec<i32> = t[3 + 3 * nv..3 + 3 * nv + 3 * nf].iter().map(|s| s.parse().unwrap()).collect();
        let em: EigenMesh = (
            nalgebra::DMatrix::<f64>::from_fn(nv, 3, |i, k| vals[3 * i + k]),
            nalgebra::DMatrix::<i32>::from_fn(nf, 3, |i, k| idx[3 * i + k]),
        );
        let want = r.its("TR");
        to_mesh += 1;
        if !same_its(&eigen_to_triangle_mesh(&em).its, &want) {
            bad.push(format!("eigen_to_triangle_mesh {c}"));
        }
    }
    for c in 0..150 {
        let a = r.its("U");
        let b = r.its("UB");
        let m = r.next();
        assert_eq!(m[0], "M");
        let mut t = Transform3d::identity();
        for row in 0..3 {
            for k in 0..4 {
                t[(row, k)] = hd(m[1 + 4 * row + k]);
            }
        }
        let (want_ma, want_ma_empty) = r.mcut("MA");
        let (want_mb, _) = r.mcut("MB");
        let want_mt = r.its("MT");
        let (want_mm, _) = r.mcut("MM");
        let mut ma = McutMesh::default();
        triangle_mesh_to_mcut(&TriangleMesh::from_its(a), &mut ma, &t);
        let mb = triangle_mesh_to_mcut_its(&b);
        to_mcut += 2;
        if !same_mcut(&ma, &want_ma) || empty(&ma) != want_ma_empty {
            bad.push(format!("triangle_mesh_to_mcut {c}"));
        }
        if !same_mcut(&mb, &want_mb) {
            bad.push(format!("triangle_mesh_to_mcut(its) {c}"));
        }
        from_mcut += 1;
        if !same_its(&mcut_to_triangle_mesh(&ma).its, &want_mt) {
            bad.push(format!("mcut_to_triangle_mesh {c}"));
        }
        merge_mcut_meshes(&mut ma, &mb);
        merged += 1;
        if !same_mcut(&ma, &want_mm) {
            bad.push(format!("merge_mcut_meshes {c}"));
        }
    }
    let (me, me_empty) = r.mcut("ME");
    assert!(me_empty && empty(&me) && empty(&McutMesh::default()));
    eprintln!(
        "triangle_mesh_to_eigen {to_eigen}, eigen_to_triangle_mesh {to_mesh}, triangle_mesh_to_mcut {to_mcut}, \
         mcut_to_triangle_mesh {from_mcut}, merge_mcut_meshes {merged}; {} differences {:?}",
        bad.len(),
        &bad[..bad.len().min(6)]
    );
    assert!(bad.is_empty());
}
