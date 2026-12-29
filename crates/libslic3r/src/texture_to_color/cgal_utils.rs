//! Port of `TextureToColor/CgalUtils.hpp`: conversion between `TriMesh` and the halfedge mesh the
//! tex2color algorithms work on, and the test whether a `TriMesh` can be one. With it, what the
//! units of the directory use of CGAL itself, written out from the CGAL source (version 6.1.1).
//!
//! C++ Reference:
//! - src/libslic3r/TextureToColor/CgalUtils.hpp
//! - CGAL/Surface_mesh/Surface_mesh.h, CGAL/boost/graph/Euler_operations.h (`add_face`),
//!   CGAL/boost/graph/helpers.h, CGAL/boost/graph/iterator.h
//! - CGAL/Kernel/function_objects.h, CGAL/Cartesian/function_objects.h,
//!   CGAL/constructions/kernel_ftC3.h (the kernel's constructions)
//! - CGAL/AABB_tree.h, CGAL/AABB_traits_3.h, CGAL/AABB_tree/internal/AABB_node.h,
//!   CGAL/AABB_tree/internal/AABB_traversal_traits.h,
//!   CGAL/Filtered_kernel/internal/Static_filters/Do_intersect_3.h (`Tree`)
//! - CGAL/Polygon_mesh_processing/compute_normal.h, border.h, CGAL/centroid.h
//!
//! FIDELITY-NOTE: `CGALMesh` is `CGAL::Surface_mesh<Kernel::Point_3>` in C++ (CgalUtils.hpp:18).
//! The crate has no port of CGAL, so `CGALMesh` here is a stand-in that holds the connectivity
//! arrays of `Surface_mesh` (`vconn_`, `hconn_`, `fconn_`, `vpoint_`) and the members the ported
//! units call, each following the CGAL source named at it: building (`add_vertex`, `add_edge`,
//! `add_face`, which is `CGAL::Euler::add_face`), walking (`halfedge`, `next`, `opposite`, the
//! circulators) and the validity tests. Missing: removal of elements, the free lists and garbage
//! collection (`is_removed` is always false and the iterators visit every index) and property maps
//! other than the vertex point. The indices a mesh built by `trimesh_to_cgal` gives its vertices,
//! halfedges and faces are those of CGAL: `tests/texture_to_color_cgal_utils_native_parity.rs`
//! compares the whole connectivity, the kernel's constructions and the closest points of the
//! tree with CGAL.
//!
//! FIDELITY-NOTE: of CGAL's algorithms over a mesh the file has `PMP::compute_face_normal`,
//! `PMP::extract_boundary_cycles`, `CGAL::centroid` of points, `CGAL::is_closed` and the AABB
//! tree's `closest_point` (`Tree`, with one deviation named there). The others the units call are
//! the trait `PolygonMeshProcessing`, which the crate does not implement.
//!
//! FIDELITY-NOTE: `is_mesh_halfedge_compatible` keeps its sets in `std::unordered_set` and starts
//! the walk around a vertex at `*set.begin()` (CgalUtils.hpp:104). The answer does not depend on
//! which face that is (the faces around the vertex are reached from any of them or from none), so
//! the sets are `HashSet` and the first face is the smallest.
//!
//! Nothing in the slicing path calls this unit.

#![allow(non_camel_case_types)]

use std::collections::{BTreeMap, HashMap, HashSet, VecDeque};

use crate::texture_to_color::tri_mesh::{TriFace, TriMesh};
use crate::triangle_mesh::Vec2f;
use crate::triangle_set_sampling::{Vec3f, Vec3i};

// `Surface_mesh` and its index types live in the `cgal-min` crate (R1037); re-exported under the
// names this unit and its callers use.
pub use cgal_min::surface_mesh::{Point_3, SM_Edge_index, SM_Face_index, SM_Halfedge_index, SM_Vertex_index, Surface_mesh as CGALMesh, Vector_3};

// CGAL's kernel functions, AABB tree and mesh algorithms this unit used to hold live in the
// `cgal-min` crate (R1037); re-exported under the names this unit and its callers use.
pub use cgal_min::aabb_tree::{do_intersect_sphere_bbox, Tree};
pub use cgal_min::boost::graph::helpers::is_closed;
pub use cgal_min::centroid::centroid;
pub use cgal_min::kernel::function_objects::{compare_distance_3, construct_projected_point_3, coplanar_orientation_3, do_intersect_triangle_3_ray_3, orientation_3, squared_distance};
pub use cgal_min::polygon_mesh_processing::border::extract_boundary_cycles;
pub use cgal_min::polygon_mesh_processing::compute_normal::compute_face_normal;
// libc++'s `std::nth_element`, which `AABB_traits::Split_primitives` orders the faces with.
pub use cgal_min::libcxx_nth_element::libcxx_nth_element;

/// CgalUtils.hpp:20-29
pub fn trimesh_to_cgal(mesh: &TriMesh) -> CGALMesh {
    let mut cm = CGALMesh::new();
    let mut vmap = vec![SM_Vertex_index::null(); mesh.vertices.len()];
    for i in 0..mesh.vertices.len() {
        vmap[i] = cm.add_vertex([mesh.vertices[i].x as f64, mesh.vertices[i].y as f64, mesh.vertices[i].z as f64]);
    }
    for f in mesh.indices.iter() {
        cm.add_face(vmap[f[0] as usize], vmap[f[1] as usize], vmap[f[2] as usize]);
    }
    cm
}

/// CgalUtils.hpp:31-50
pub fn cgal_to_trimesh(cm: &CGALMesh) -> TriMesh {
    let mut mesh = TriMesh::default();
    let mut vmap: BTreeMap<SM_Vertex_index, usize> = BTreeMap::new();
    let mut idx: usize = 0;
    for v in cm.vertices() {
        if !cm.is_valid_v(v) || cm.is_removed_v(v) {
            continue;
        }
        let p = cm.point(v);
        mesh.vertices.push(Vec3f::new(p[0] as f32, p[1] as f32, p[2] as f32));
        vmap.insert(v, idx);
        idx += 1;
    }
    for f in cm.faces() {
        if !cm.is_valid_f(f) || cm.is_removed_f(f) {
            continue;
        }
        let h = cm.halfedge_f(f);
        let v0 = cm.target(h);
        let v1 = cm.target(cm.next(h));
        let v2 = cm.target(cm.next(cm.next(h)));
        // vmap[v]: a vertex that is not in the map is added with 0
        let i0 = *vmap.entry(v0).or_insert(0) as i32;
        let i1 = *vmap.entry(v1).or_insert(0) as i32;
        let i2 = *vmap.entry(v2).or_insert(0) as i32;
        mesh.indices.push(Vec3i::new(i0, i1, i2));
    }
    mesh
}

/// CgalUtils.hpp:52-137: whether the faces can be the faces of a halfedge mesh: no face with a
/// vertex twice or out of range, no directed edge twice, and the faces around every vertex one fan.
pub fn is_mesh_halfedge_compatible(mesh: &TriMesh) -> bool {
    let nv = mesh.vertices.len();
    let mut vtx_to_adj_faces: Vec<HashSet<usize>> = vec![HashSet::new(); nv];
    let mut edge_id: usize = 0;
    let mut edge_to_faces: Vec<HashSet<usize>> = Vec::new();
    let mut vtx_to_prev_vtxs: Vec<HashSet<usize>> = vec![HashSet::new(); nv];
    let mut vtx_to_next_vtxs: Vec<HashSet<usize>> = vec![HashSet::new(); nv];
    let mut vtx_vtx_to_edge: Vec<HashMap<usize, usize>> = vec![HashMap::new(); nv];

    for fid in 0..mesh.indices.len() {
        let face: &TriFace = &mesh.indices[fid];
        if face[0] == face[1] || face[1] == face[2] || face[2] == face[0] {
            return false;
        }
        for i in 0..3usize {
            // static_cast<std::size_t>(face[i]): a negative index is a huge one
            if (face[i] as i64 as usize) >= nv {
                return false;
            }
            vtx_to_adj_faces[face[i] as usize].insert(fid);

            let prev_vtx = face[(i + 2) % 3] as i64 as usize;
            let next_vtx = face[(i + 1) % 3] as i64 as usize;

            if vtx_to_prev_vtxs[face[i] as usize].contains(&prev_vtx) {
                return false;
            }
            vtx_to_prev_vtxs[face[i] as usize].insert(prev_vtx);

            if vtx_to_next_vtxs[face[i] as usize].contains(&next_vtx) {
                return false;
            }
            vtx_to_next_vtxs[face[i] as usize].insert(next_vtx);
        }

        for i in 0..3usize {
            let va = face[i] as usize;
            let vb = face[(i + 1) % 3] as usize;
            if !vtx_vtx_to_edge[va].contains_key(&vb) {
                vtx_vtx_to_edge[va].insert(vb, edge_id);
                vtx_vtx_to_edge[vb].insert(va, edge_id);
                edge_id += 1;
                edge_to_faces.push(HashSet::new());
            }
            let eid = vtx_vtx_to_edge[va][&vb];
            edge_to_faces[eid].insert(fid);
        }
    }

    for vid in 0..nv {
        if vtx_to_adj_faces[vid].is_empty() {
            continue;
        }
        let mut visited_faces: HashSet<usize> = HashSet::new();
        let mut face_queue: VecDeque<usize> = VecDeque::new();
        // *(vtx_to_adj_faces[vid].begin()): see the FIDELITY-NOTE of the file
        let first = *vtx_to_adj_faces[vid].iter().min().expect("not empty");
        face_queue.push_back(first);
        visited_faces.insert(first);
        while let Some(fid) = face_queue.pop_front() {
            let face: &TriFace = &mesh.indices[fid];
            for i in 0..3usize {
                if face[i] as usize != vid {
                    continue;
                }
                let v_next = face[(i + 1) % 3] as usize;
                let v_prev = face[(i + 2) % 3] as usize;
                for nbr in [v_next, v_prev] {
                    let eid = vtx_vtx_to_edge[vid][&nbr];
                    for &adj_fid in edge_to_faces[eid].iter() {
                        if !visited_faces.contains(&adj_fid) && vtx_to_adj_faces[vid].contains(&adj_fid) {
                            visited_faces.insert(adj_fid);
                            face_queue.push_back(adj_fid);
                        }
                    }
                }
                break;
            }
        }

        for fid in vtx_to_adj_faces[vid].iter() {
            if !visited_faces.contains(fid) {
                return false;
            }
        }
    }

    true
}

/// CgalUtils.hpp:139-142, `convert_trimesh_to_cgal(mesh, cgal_mesh)`
pub fn convert_trimesh_to_cgal(mesh: &TriMesh, cgal_mesh: &mut CGALMesh) -> bool {
    *cgal_mesh = trimesh_to_cgal(mesh);
    cgal_mesh.number_of_faces() as usize > 0 || mesh.indices.is_empty()
}

/// CgalUtils.hpp:143-167, `convert_trimesh_to_cgal(mesh, vertex_uvs, cgal_mesh, cgal_vertex_uvs)`: forwards to
/// [`with_uvs::convert_trimesh_to_cgal`].
pub fn convert_trimesh_to_cgal_with_uvs(
    mesh: &TriMesh,
    vertex_uvs: &[Vec2f],
    cgal_mesh: &mut CGALMesh,
    cgal_vertex_uvs: &mut Vec<Vec2f>,
) -> bool {
    with_uvs::convert_trimesh_to_cgal(mesh, vertex_uvs, cgal_mesh, cgal_vertex_uvs)
}

/// The second overload of `convert_trimesh_to_cgal` (CgalUtils.hpp:143-167, with the UVs), in a
/// module named after what it takes, as triangulation.rs does for its overloads, so the checklist
/// finds the C++ name; `convert_trimesh_to_cgal_with_uvs` forwards to it.
pub mod with_uvs {
    use super::{CGALMesh, SM_Vertex_index, TriMesh, Vec2f};

    /// CgalUtils.hpp:143-167 `convert_trimesh_to_cgal(mesh, vertex_uvs, cgal_mesh, cgal_vertex_uvs)`
    pub fn convert_trimesh_to_cgal(
        mesh: &TriMesh,
        vertex_uvs: &[Vec2f],
        cgal_mesh: &mut CGALMesh,
        cgal_vertex_uvs: &mut Vec<Vec2f>,
    ) -> bool {
        cgal_mesh.clear();
        let mut vmap = vec![SM_Vertex_index::null(); mesh.vertices.len()];
        cgal_vertex_uvs.clear();

        for i in 0..mesh.vertices.len() {
            vmap[i] = cgal_mesh.add_vertex([mesh.vertices[i].x as f64, mesh.vertices[i].y as f64, mesh.vertices[i].z as f64]);
        }

        cgal_vertex_uvs.resize(cgal_mesh.num_vertices() as usize, Vec2f::new(0.0, 0.0));
        for i in 0..mesh.vertices.len() {
            if i < vertex_uvs.len() {
                cgal_vertex_uvs[vmap[i].idx() as usize] = vertex_uvs[i];
            } else {
                cgal_vertex_uvs[vmap[i].idx() as usize] = Vec2f::new(0.0, 0.0);
            }
        }

        for f in mesh.indices.iter() {
            cgal_mesh.add_face(vmap[f[0] as usize], vmap[f[1] as usize], vmap[f[2] as usize]);
        }

        true
    }
}



/// The algorithms of CGAL's Polygon Mesh Processing package that ColorUtils.cpp and Repair.hpp
/// call and the crate has no port of. The functions that call them (`remesh_mesh`,
/// `check_and_repair_self_intersect`, `CloseBoundariesAndRepairManifoldness`, `RepairMesh` and
/// what calls those) take an implementation of this trait and are ports of everything around
/// the calls.
///
/// FIDELITY-NOTE: the crate implements this trait nowhere, so those functions cannot be run by
/// it yet; `does_self_intersect`, `repair_polygon_soup`, `orient_polygon_soup`,
/// `polygon_soup_to_polygon_mesh`, `duplicate_non_manifold_vertices` and `stitch_borders` have
/// default bodies (cgal-min). An
/// implementation has to leave the mesh as CGAL would, removed elements and free lists included
/// (`CGALMesh` is cgal-min's port of CGAL 5.4's `Surface_mesh`, with its removal and garbage).
pub trait PolygonMeshProcessing {
    /// `PMP::does_self_intersect(mesh)`. Default: cgal-min's port (R1040,
    /// polygon_mesh_processing/self_intersections.rs, verified against CGAL 5.4).
    fn does_self_intersect(&self, mesh: &CGALMesh) -> bool {
        cgal_min::polygon_mesh_processing::self_intersections::does_self_intersect(mesh)
    }
    /// `PMP::experimental::remove_self_intersections(mesh)`
    fn remove_self_intersections(&self, mesh: &mut CGALMesh) -> bool;
    /// `PMP::isotropic_remeshing(mesh.faces(), target_edge_length, mesh,
    /// number_of_iterations(..).protect_constraints(..).edge_is_constrained_map(..)
    /// .vertex_is_constrained_map(..).collapse_constraints(..))`. The maps are indexed by the
    /// edge and by the vertex.
    #[allow(clippy::too_many_arguments)]
    fn isotropic_remeshing(
        &self,
        mesh: &mut CGALMesh,
        target_edge_length: f64,
        number_of_iterations: usize,
        protect_constraints: bool,
        edge_is_constrained_map: &[bool],
        vertex_is_constrained_map: &[bool],
        collapse_constraints: bool,
    );
    /// `PMP::repair_polygon_soup(points, polygons)`. Default: cgal-min's port (R1039,
    /// polygon_mesh_processing/repair_polygon_soup.rs, verified against CGAL 5.4).
    fn repair_polygon_soup(&self, points: &mut Vec<Point_3>, polygons: &mut Vec<Vec<usize>>) {
        cgal_min::polygon_mesh_processing::repair_polygon_soup::repair_polygon_soup(points, polygons)
    }
    /// `PMP::orient_polygon_soup(points, polygons)`. Default: cgal-min's port (R1037,
    /// polygon_mesh_processing/orient_polygon_soup.rs, verified against CGAL 5.4).
    fn orient_polygon_soup(&self, points: &mut Vec<Point_3>, polygons: &mut Vec<Vec<usize>>) -> bool {
        cgal_min::polygon_mesh_processing::orient_polygon_soup::orient_polygon_soup(points, polygons)
    }
    /// `PMP::polygon_soup_to_polygon_mesh(points, polygons, out)`. Default: cgal-min's port (R1037,
    /// polygon_mesh_processing/polygon_soup_to_polygon_mesh.rs, verified against CGAL 5.4).
    fn polygon_soup_to_polygon_mesh(&self, points: &[Point_3], polygons: &[Vec<usize>], out: &mut CGALMesh) {
        cgal_min::polygon_mesh_processing::polygon_soup_to_polygon_mesh::polygon_soup_to_polygon_mesh(points, polygons, out)
    }
    /// `PMP::remove_degenerate_faces(mesh)`. Default: cgal-min's port (R1045,
    /// polygon_mesh_processing/repair_degeneracies.rs, verified against CGAL 5.4), with the default
    /// named parameters as Repair.hpp 100 and 178 call it.
    fn remove_degenerate_faces(&self, mesh: &mut CGALMesh) -> bool {
        cgal_min::polygon_mesh_processing::repair_degeneracies::remove_degenerate_faces(mesh, &cgal_min::polygon_mesh_processing::repair_degeneracies::Remove_degenerate_parameters::default())
    }
    /// `PMP::stitch_borders(mesh)`. Default: cgal-min's port (R1040,
    /// polygon_mesh_processing/stitch_borders.rs, verified against CGAL 5.4; it leaves the removed
    /// edges and vertices in the mesh as CGAL does).
    fn stitch_borders(&self, mesh: &mut CGALMesh) -> usize {
        cgal_min::polygon_mesh_processing::stitch_borders::stitch_borders(mesh)
    }
    /// `PMP::duplicate_non_manifold_vertices(mesh)`. Default: cgal-min's port (R1037,
    /// polygon_mesh_processing/manifoldness.rs, verified against CGAL 5.4).
    fn duplicate_non_manifold_vertices(&self, mesh: &mut CGALMesh) -> usize {
        cgal_min::polygon_mesh_processing::manifoldness::duplicate_non_manifold_vertices(mesh)
    }
    /// `PMP::triangulate_hole(mesh, border_halfedge, std::back_inserter(patch_faces))` (Repair.hpp
    /// 97). Default: cgal-min's port of the default call (R1046,
    /// polygon_mesh_processing/triangulate_hole.rs: the Delaunay search space, then the search over
    /// all triangles; verified against CGAL 5.4). FIDELITY-NOTE: the Delaunay triangulation's cell
    /// blocks are taken at increasing addresses.
    fn triangulate_hole(&self, mesh: &mut CGALMesh, border_halfedge: SM_Halfedge_index, patch_faces: &mut Vec<SM_Face_index>) {
        cgal_min::polygon_mesh_processing::triangulate_hole::triangulate_hole(mesh, border_halfedge, patch_faces)
    }
}
