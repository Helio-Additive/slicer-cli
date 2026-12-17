//! MeshBoolean.cpp 131-159 `triangle_mesh_to_cgal(const TriangleMesh&, _EpicMesh&)` (the soup
//! oriented, made a Surface_mesh, oriented to bound a volume; an open mesh throws "Mesh not
//! watertight") and 486-492 `does_bound_a_volume(const CGALMesh&)` against the pin's
//! (tests/data/mesh_boolean_bound_a_volume/gen.cpp), through the kernel trait's default bodies, which
//! run crates/cgal-min (orient_polygon_soup, polygon_soup_to_polygon_mesh, orient_to_bound_a_volume,
//! does_bound_a_volume, each verified there against CGAL 5.4): the Surface_mesh after the conversion
//! (every halfedge's next, prev, target and face, every vertex's halfedge and point, every face's
//! halfedge) and the answer equal, and the throw for the open meshes.

use std::io::Read;

use libslic3r::mesh_boolean::cgal::{does_bound_a_volume, triangle_mesh_to_cgal_oriented, CGALMesh, CgalMeshBooleanKernel, EpicMesh};
use libslic3r::normal_utils::indexed_triangle_set;
use libslic3r::texture_to_color::cgal_utils::{SM_Face_index, SM_Halfedge_index, SM_Vertex_index};
use libslic3r::triangle_mesh::{ModelMesh, Vec3f, Vec3i};

/// The kernel with cgal-min's default bodies; the members the two functions do not reach are not
/// called by this test.
struct CgalMin;

impl CgalMeshBooleanKernel for CgalMin {
    fn corefine_and_compute_difference(&self, _a: &mut EpicMesh, _b: &mut EpicMesh, _r: &mut EpicMesh) -> Result<bool, String> {
        unreachable!("not reached by triangle_mesh_to_cgal / does_bound_a_volume")
    }
    fn corefine_and_compute_union(&self, _a: &mut EpicMesh, _b: &mut EpicMesh, _r: &mut EpicMesh) -> Result<bool, String> {
        unreachable!("not reached by triangle_mesh_to_cgal / does_bound_a_volume")
    }
    fn corefine_and_compute_intersection(&self, _a: &mut EpicMesh, _b: &mut EpicMesh, _r: &mut EpicMesh) -> Result<bool, String> {
        unreachable!("not reached by triangle_mesh_to_cgal / does_bound_a_volume")
    }
    fn sdf_values(&self, _mesh: &EpicMesh) -> Vec<f64> {
        unreachable!("not reached by triangle_mesh_to_cgal / does_bound_a_volume")
    }
    fn segmentation_from_sdf_values(&self, _mesh: &EpicMesh, _sdf: &[f64], _segment_ids: &mut Vec<usize>, _number_of_clusters: usize, _smoothing_lambda: f64) -> usize {
        unreachable!("not reached by triangle_mesh_to_cgal / does_bound_a_volume")
    }
    fn copy_selected_faces(&self, _mesh: &EpicMesh, _segment_ids: &[usize], _id: usize, _out: &mut EpicMesh) {
        unreachable!("not reached by triangle_mesh_to_cgal / does_bound_a_volume")
    }
    fn triangulate_hole(&self, _mesh: &mut EpicMesh, _border_halfedge: SM_Halfedge_index, _patch_faces: &mut Vec<SM_Face_index>) {
        unreachable!("not reached by triangle_mesh_to_cgal / does_bound_a_volume")
    }
    fn join(&self, _mesh: &mut EpicMesh, _other: &EpicMesh) {
        unreachable!("not reached by triangle_mesh_to_cgal / does_bound_a_volume")
    }
}

fn f(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).unwrap())
}

#[test]
fn mesh_boolean_bound_a_volume_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/mesh_boolean_bound_a_volume/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut cases, mut open, mut volumes) = (0usize, 0usize, 0usize);
    for line in text.lines() {
        let mut t = line.split(' ');
        let mut next = || t.next().expect("token");
        assert_eq!(next(), "v");
        let nv: usize = next().parse().unwrap();
        let mut its = indexed_triangle_set::default();
        for _ in 0..nv {
            let (x, y, z) = (f(next()), f(next()), f(next()));
            its.vertices.push(Vec3f::new(x, y, z));
        }
        assert_eq!(next(), "f");
        let nf: usize = next().parse().unwrap();
        for _ in 0..nf {
            let (a, b, c): (i32, i32, i32) = (next().parse().unwrap(), next().parse().unwrap(), next().parse().unwrap());
            its.indices.push(Vec3i::new(a, b, c));
        }
        let want: Vec<&str> = t.collect();
        let mesh = ModelMesh::from_its(its);
        let mut out = EpicMesh::new();
        let res = triangle_mesh_to_cgal_oriented(&CgalMin, &mesh, &mut out);
        let mut got: Vec<String> = Vec::new();
        match res {
            Err(e) => {
                assert_eq!(e.0, "Mesh not watertight");
                got.push("nw".into());
                open += 1;
            }
            Ok(()) => {
                let m = &out;
                got.push("mesh".into());
                for x in [m.number_of_vertices(), m.number_of_halfedges(), m.number_of_faces()] {
                    got.push(x.to_string());
                }
                for i in 0..m.number_of_halfedges() {
                    let h = SM_Halfedge_index::new(i);
                    for x in [m.next(h).idx(), m.prev(h).idx(), m.target(h).idx(), m.face(h).idx()] {
                        got.push(x.to_string());
                    }
                }
                for i in 0..m.number_of_vertices() {
                    let v = SM_Vertex_index::new(i);
                    let p = m.point(v);
                    got.push(m.halfedge_v(v).idx().to_string());
                    got.extend(p.iter().map(|c| format!("{:x}", c.to_bits())));
                }
                for i in 0..m.number_of_faces() {
                    got.push(m.halfedge_f(SM_Face_index::new(i)).idx().to_string());
                }
                let cm = CGALMesh { m: out.clone() };
                let b = does_bound_a_volume(&CgalMin, &cm);
                volumes += b as usize;
                got.push("dbv".into());
                got.push((b as i32).to_string());
            }
        }
        for (j, w) in want.iter().enumerate() {
            assert!(j < got.len(), "case {cases}: the port stops at token {j}");
            assert_eq!(got[j], *w, "case {cases}: token {j}");
        }
        assert_eq!(got.len(), want.len(), "case {cases}: token count");
        cases += 1;
    }
    assert_eq!(cases, 240);
    eprintln!("MeshBoolean triangle_mesh_to_cgal / does_bound_a_volume: {cases} meshes ({open} open: the throw), {volumes} bound a volume; every mesh and answer equal");
}
