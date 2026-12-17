//! MeshBoolean.cpp 460-465 `MeshBoolean::cgal::does_self_intersect(const TriangleMesh&)` against the
//! pin's (tests/data/mesh_boolean_self_intersect/gen.cpp): the mesh into a Surface_mesh by
//! add_vertex / add_face (163-180), then `PMP::does_self_intersect`, which the kernel trait's default
//! body runs on crates/cgal-min (verified there against CGAL 5.4); and the `CGALMesh` overload (299)
//! on `triangle_mesh_to_cgal(M)` (MeshBoolean.hpp:53-56) of the same mesh.

use std::io::Read;

use libslic3r::mesh_boolean::cgal::{does_self_intersect, does_self_intersect_cgal, triangle_mesh_to_cgal_mesh, CgalMeshBooleanKernel, EpicMesh};
use libslic3r::normal_utils::indexed_triangle_set;
use libslic3r::texture_to_color::cgal_utils::{SM_Face_index, SM_Halfedge_index};
use libslic3r::triangle_mesh::{ModelMesh, Vec3f, Vec3i};

/// The kernel with cgal-min's default bodies; the members `does_self_intersect` does not reach
/// are not called by this test.
struct CgalMin;

impl CgalMeshBooleanKernel for CgalMin {
    fn orient_to_bound_a_volume(&self, _mesh: &mut EpicMesh) {
        unreachable!("not reached by does_self_intersect")
    }
    fn corefine_and_compute_difference(&self, _a: &mut EpicMesh, _b: &mut EpicMesh, _r: &mut EpicMesh) -> Result<bool, String> {
        unreachable!("not reached by does_self_intersect")
    }
    fn corefine_and_compute_union(&self, _a: &mut EpicMesh, _b: &mut EpicMesh, _r: &mut EpicMesh) -> Result<bool, String> {
        unreachable!("not reached by does_self_intersect")
    }
    fn corefine_and_compute_intersection(&self, _a: &mut EpicMesh, _b: &mut EpicMesh, _r: &mut EpicMesh) -> Result<bool, String> {
        unreachable!("not reached by does_self_intersect")
    }
    fn does_bound_a_volume(&self, _mesh: &EpicMesh) -> bool {
        unreachable!("not reached by does_self_intersect")
    }
    fn sdf_values(&self, _mesh: &EpicMesh) -> Vec<f64> {
        unreachable!("not reached by does_self_intersect")
    }
    fn segmentation_from_sdf_values(&self, _mesh: &EpicMesh, _sdf: &[f64], _segment_ids: &mut Vec<usize>, _number_of_clusters: usize, _smoothing_lambda: f64) -> usize {
        unreachable!("not reached by does_self_intersect")
    }
    fn copy_selected_faces(&self, _mesh: &EpicMesh, _segment_ids: &[usize], _id: usize, _out: &mut EpicMesh) {
        unreachable!("not reached by does_self_intersect")
    }
    fn triangulate_hole(&self, _mesh: &mut EpicMesh, _border_halfedge: SM_Halfedge_index, _patch_faces: &mut Vec<SM_Face_index>) {
        unreachable!("not reached by does_self_intersect")
    }
    fn join(&self, _mesh: &mut EpicMesh, _other: &EpicMesh) {
        unreachable!("not reached by does_self_intersect")
    }
}

fn f(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).unwrap())
}

#[test]
fn mesh_boolean_does_self_intersect_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/mesh_boolean_self_intersect/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut cases, mut positives) = (0usize, 0usize);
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
        assert_eq!(next(), "si");
        let want = next() == "1";
        let mesh = ModelMesh::from_its(its);
        assert_eq!(does_self_intersect(&CgalMin, &mesh), want, "case {cases}: {line}");
        // MeshBoolean.cpp:299 `does_self_intersect(const CGALMesh &mesh)` on `triangle_mesh_to_cgal(M)`
        // (MeshBoolean.hpp:53-56, the same add_vertex / add_face conversion)
        let cgalm = triangle_mesh_to_cgal_mesh(&mesh);
        assert_eq!(does_self_intersect_cgal(&CgalMin, &cgalm), want, "case {cases} (CGALMesh overload)");
        positives += want as usize;
        cases += 1;
    }
    eprintln!("MeshBoolean does_self_intersect {cases} meshes, {positives} self-intersecting");
    assert_eq!(cases, 240);
}
