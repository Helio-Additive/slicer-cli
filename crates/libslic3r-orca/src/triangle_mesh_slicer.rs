//! What OrcaSlicer's TriangleMeshSlicer.cpp adds to Bambu Studio's.

use libslic3r::libslic3r::scaling_factor;
use libslic3r::normal_utils::indexed_triangle_set;

type Vec3d = [f64; 3];

fn sub(a: &Vec3d, b: &Vec3d) -> Vec3d {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// `Vec3d::cross()`
fn cross(a: &Vec3d, b: &Vec3d) -> Vec3d {
    let difference_of_products = |i: usize, j: usize| a[i].mul_add(b[j], -(a[j] * b[i]));
    [difference_of_products(1, 2), difference_of_products(2, 0), difference_of_products(0, 1)]
}

/// `Vec3d::dot()` of the engine's Eigen: the first two products in one vector register, then the third.
fn dot(a: &Vec3d, b: &Vec3d) -> f64 {
    a[2].mul_add(b[2], a[0] * b[0] + a[1] * b[1])
}

struct FacePlane {
    origin: Vec3d,
    normal: Vec3d,
    valid: bool,
}

/// TriangleMeshSlicer.cpp:169-239 `CoplanarEdges coplanar_edges(const indexed_triangle_set &mesh, const std::vector<Vec3i32>
/// &face_edge_ids, const Transform3d &trafo)`: for every edge of the mesh whether the two triangles at it lie in one plane.
/// `trafo` is the matrix of the transformation, row after row.
pub fn coplanar_edges(mesh: &indexed_triangle_set, face_edge_ids: &[libslic3r::triangle_mesh::Vec3i], trafo: &[f64; 16]) -> Vec<bool> {
    // Orca: Edge IDs are dense but may include boundary edges referenced by just one face.
    let num_edges = face_edge_ids.iter().flat_map(|edge_ids| (0..3).map(|i| edge_ids[i] + 1)).max().unwrap_or(0).max(0) as usize;

    let mut coplanar = vec![false; num_edges];
    let mut first_face = vec![(0usize, 0usize); num_edges];
    let mut has_first_face = vec![false; num_edges];
    let transformed_vertex = |vertex_idx: i32| -> Vec3d {
        let v = &mesh.vertices[vertex_idx as usize];
        let v = [f64::from(v.x), f64::from(v.y), f64::from(v.z)];
        std::array::from_fn(|r| {
            let m = &trafo[4 * r..4 * r + 4];
            m[2].mul_add(v[2], m[1].mul_add(v[1], m[0] * v[0])) + m[3]
        })
    };
    let face_plane = |face_idx: usize| -> FacePlane {
        let face = &mesh.indices[face_idx];
        let a = transformed_vertex(face[0]);
        let b = transformed_vertex(face[1]);
        let c = transformed_vertex(face[2]);
        let mut normal = cross(&sub(&b, &a), &sub(&c, &a));
        let normal_length = (normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]).sqrt();
        let valid = normal_length > 0.;
        if valid {
            normal = normal.map(|v| v / normal_length);
        }
        FacePlane { origin: a, normal, valid }
    };
    // Orca: Compute planes lazily. The single-plane slicer masks most faces, so eagerly calculating
    // every plane would defeat part of that optimization.
    let face_planes: Vec<std::cell::OnceCell<FacePlane>> = (0..face_edge_ids.len()).map(|_| std::cell::OnceCell::new()).collect();
    let plane_distance_tolerance = scaling_factor();
    for (face_idx, edge_ids) in face_edge_ids.iter().enumerate() {
        for edge_idx in 0..3 {
            let Ok(edge_id) = usize::try_from(edge_ids[edge_idx]) else { continue };
            if !has_first_face[edge_id] {
                has_first_face[edge_id] = true;
                first_face[edge_id] = (face_idx, edge_idx);
                continue;
            }
            let (first_face_idx, first_face_edge) = first_face[edge_id];
            let first_plane = face_planes[first_face_idx].get_or_init(|| face_plane(first_face_idx));
            let second_plane = face_planes[face_idx].get_or_init(|| face_plane(face_idx));
            let first_opposite = transformed_vertex(mesh.indices[first_face_idx][(first_face_edge + 2) % 3]);
            let second_opposite = transformed_vertex(mesh.indices[face_idx][(edge_idx + 2) % 3]);
            // Orca: A shared edge guarantees that the planes intersect, but not that they coincide.
            // Check both opposite vertices against the neighboring plane using one coord_t as the
            // distance tolerance. The normal dot product only preserves face orientation; it does
            // not classify a shallow angle as coplanar.
            coplanar[edge_id] = first_plane.valid
                && second_plane.valid
                && dot(&first_plane.normal, &second_plane.normal) > 0.
                && dot(&first_plane.normal, &sub(&second_opposite, &first_plane.origin)).abs() <= plane_distance_tolerance
                && dot(&second_plane.normal, &sub(&first_opposite, &second_plane.origin)).abs() <= plane_distance_tolerance;
        }
    }
    coplanar
}
