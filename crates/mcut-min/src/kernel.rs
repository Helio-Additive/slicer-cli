//! mcut's source/kernel.cpp and include/mcut/internal/kernel.h, as far as ported: the connected
//! components of a half-edge mesh. The kernel's `dispatch` (kernel.cpp 1558-10696, one function
//! in 33 timed stages) is not ported yet.

use std::collections::VecDeque;

use crate::hmesh::{ed_t, fd_t, hd_t, hmesh_t, vd_t};
use crate::math::{dot_product, normalize, sub3, Vec3};

/// kernel.cpp 216-225, `dfs_cc(u, mesh, visited, connected_component_id)`: the recursive search
/// (kept, though `find_connected_components` no longer calls it)
pub fn dfs_cc(u: vd_t, mesh: &hmesh_t, visited: &mut Vec<i32>, connected_component_id: i32) {
    let verts = mesh.get_vertices_around_vertex(u);
    for v in verts.iter() {
        if visited[v.idx()] == -1 {
            visited[v.idx()] = connected_component_id;
            dfs_cc(*v, mesh, visited, connected_component_id);
        }
    }
}

/// kernel.cpp 227-366, `find_connected_components(scheduler, fccmap, mesh, cc_to_vertex_count,
/// cc_to_face_count)`: a breadth-first search from each unvisited vertex in array order (a
/// neighbour is queued again while it is unvisited), then each face mapped to its first vertex's
/// component. `cc_to_vertex_count` is appended to and `cc_to_face_count` resized, as in the
/// library; the two `parallel_for`s are one block each (no helper thread). Vertices and faces are
/// indexed by descriptor, so the mesh must have no removed element.
pub fn find_connected_components(fccmap: &mut Vec<i32>, mesh: &hmesh_t, cc_to_vertex_count: &mut Vec<i32>, cc_to_face_count: &mut Vec<i32>) -> i32 {
    let mut visited: Vec<i32> = vec![-1; mesh.number_of_vertices().max(0) as usize]; // if vertex does not exist, then its not visited
    let mut connected_component_id: i32 = -1;
    let mut queued: Vec<bool> = vec![false; mesh.number_of_vertices().max(0) as usize];
    let mut queue: VecDeque<vd_t> = VecDeque::new(); // .. to discover all vertices of current connected component
    let mut vertices_of_v: Vec<vd_t> = Vec::new();
    let mut vertices_of_u: Vec<vd_t> = Vec::new();

    let mut u = mesh.vertices_begin(true);
    while u != mesh.vertices_end() {
        let ud = u.deref();
        if visited[ud.idx()] == -1 {
            connected_component_id += 1;
            visited[ud.idx()] = connected_component_id;
            queued[ud.idx()] = true;
            cc_to_vertex_count.push(1); // each discovered cc has at least one vertex

            vertices_of_u.clear();
            mesh.get_vertices_around_vertex_into(&mut vertices_of_u, ud);
            for vou in vertices_of_u.iter() {
                queue.push_back(*vou);
                queued[vou.idx()] = true;
            }

            while let Some(v) = queue.pop_front() {
                if visited[v.idx()] == -1 {
                    // v not yet associated with a cc
                    visited[v.idx()] = connected_component_id;
                    cc_to_vertex_count[connected_component_id as usize] += 1;

                    vertices_of_v.clear();
                    mesh.get_vertices_around_vertex_into(&mut vertices_of_v, v);
                    for vov in vertices_of_v.iter() {
                        if visited[vov.idx()] == -1 || !queued[vov.idx()] {
                            queue.push_back(*vov);
                            queued[vov.idx()] = true;
                        }
                    }
                }
            }
        }
        u.inc();
    }

    fccmap.clear();
    fccmap.resize(mesh.number_of_faces().max(0) as usize, 0);

    let num_connected_components = connected_component_id + 1; // number of CCs
    cc_to_face_count.resize(num_connected_components as usize, 0);
    for it in cc_to_face_count.iter_mut() {
        *it = 0;
    }

    let mut f = mesh.faces_begin(true);
    while f != mesh.faces_end() {
        let fd = f.deref();
        let vertices = mesh.get_vertices_around_face(fd, 0);
        let face_cc_id = visited[vertices[0].idx()];
        // all vertices belong to the same conn comp
        fccmap[fd.idx()] = face_cc_id;
        cc_to_face_count[face_cc_id as usize] += 1;
        f.inc();
    }

    num_connected_components
}

/// kernel.cpp 134-137, `m0_is_intersection_point(ps_vd, ps_vtx_cnt)`
pub fn m0_is_intersection_point(ps_vd: vd_t, ps_vtx_cnt: i32) -> bool {
    (ps_vd.0 as i32) >= ps_vtx_cnt
}

/// kernel.cpp 140-143, `ps_is_cutmesh_vertex(ps_vd, sm_vtx_cnt)`
pub fn ps_is_cutmesh_vertex(ps_vd: vd_t, sm_vtx_cnt: i32) -> bool {
    (ps_vd.0 as i32) >= sm_vtx_cnt
}

/// kernel.cpp 145-148, `ps_is_cutmesh_face(ps_fd, sm_face_count)`
pub fn ps_is_cutmesh_face(ps_fd: fd_t, sm_face_count: i32) -> bool {
    (ps_fd.0 as i32) >= sm_face_count
}

/// kernel.cpp 1127-1130, `is_virtual_face(face)`
pub fn is_virtual_face(face: fd_t) -> bool {
    face == hmesh_t::null_face()
}

/// kernel.cpp 1136-1171, `have_same_coordinate(bin_vertices_sorted, coordinate_index)`: whether two
/// of the vertices share the given coordinate
pub fn have_same_coordinate(bin_vertices_sorted: &[(vd_t, Vec3)], coordinate_index: i32) -> bool {
    let mut is_duplicate = false;
    for (ii, i) in bin_vertices_sorted.iter().enumerate() {
        let vertex_i_coordinate = i.1[coordinate_index as usize];
        for (jj, j) in bin_vertices_sorted.iter().enumerate() {
            if jj == ii {
                continue; // same vertex, skip
            }
            let vertex_j_coordinate = j.1[coordinate_index as usize];
            let vertex_i_coordinate_is_duplicate = vertex_i_coordinate == vertex_j_coordinate;
            if vertex_i_coordinate_is_duplicate {
                is_duplicate = true;
                break;
            }
        }
        if is_duplicate {
            break;
        }
    }
    is_duplicate
}

/// kernel.cpp 1173-1176, `m0_is_polygon_boundary_halfedge(h, m0_num_cutpath_halfedges)`
pub fn m0_is_polygon_boundary_halfedge(h: hd_t, m0_num_cutpath_halfedges: u32) -> bool {
    h.0 >= m0_num_cutpath_halfedges
}

/// kernel.cpp 1178-1181, `m0_is_polygon_boundary_edge(e, m0_num_cutpath_edges)`
pub fn m0_is_polygon_boundary_edge(e: ed_t, m0_num_cutpath_edges: u32) -> bool {
    e.0 >= m0_num_cutpath_edges
}

/// kernel.cpp 1399-1407, `ps_get_ivtx_registry_entry_faces(ps, ivtx_registry_entry)`: the entry's
/// face and the faces of the edge's two halfedges
pub fn ps_get_ivtx_registry_entry_faces(ps: &hmesh_t, ivtx_registry_entry: &(ed_t, fd_t)) -> Vec<fd_t> {
    let h0 = ps.halfedge_of_edge(ivtx_registry_entry.0, 0);
    let h1 = ps.halfedge_of_edge(ivtx_registry_entry.0, 1);
    let h0_face = ps.face(h0);
    let h1_face = ps.face(h1);
    vec![ivtx_registry_entry.1, h0_face, h1_face]
}

/// kernel.cpp 1484-1516, `mesh_is_closed(mesh)`: every halfedge not removed has a face (the
/// `parallel_find_if` arm is `#if 0`)
pub fn mesh_is_closed(mesh: &hmesh_t) -> bool {
    let mut all_halfedges_incident_to_face = true;
    let mut iter = mesh.halfedges_begin(true);
    while iter != mesh.halfedges_end() {
        let f = mesh.face(iter.deref());
        if f == hmesh_t::null_face() {
            all_halfedges_incident_to_face = false;
            break;
        }
        iter.inc();
    }
    all_halfedges_incident_to_face
}

/// kernel.cpp 1518-1556, `linear_projection_sort(points)`: the points ordered by their projection
/// on the unit vector from the second point to the first (libc++'s `std::sort` on the projection)
pub fn linear_projection_sort(points: &[(vd_t, Vec3)]) -> Vec<vd_t> {
    let origin = &points[0];
    let dst = &points[1];
    let orig_to_dst_vec = normalize(&sub3(&origin.1, &dst.1));
    let mut point_projections: Vec<(vd_t, f64)> = Vec::new();
    for i in points.iter() {
        let orig_to_point_vec = sub3(&origin.1, &i.1);
        point_projections.push((i.0, dot_product(&orig_to_point_vec, &orig_to_dst_vec)));
    }
    libcxx_sort::libcxx_sort(&mut point_projections, |a: &(vd_t, f64), b: &(vd_t, f64)| a.1 < b.1);
    point_projections.iter().map(|p| p.0).collect()
}

/// kernel.h 38-76, `status_t` (an `enum class` of int)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum status_t {
    SUCCESS = 0,
    INVALID_SRC_MESH = -1,
    INVALID_CUT_MESH = -2,
    INVALID_MESH_INTERSECTION = -3,
    GENERAL_POSITION_VIOLATION = -4,
    DETECTED_FLOATING_POLYGON = -5,
}

/// kernel.h 78-82, `cm_patch_location_t`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum cm_patch_location_t {
    INSIDE,
    OUTSIDE,
    UNDEFINED,
}

/// kernel.h 87-91, `sm_frag_location_t`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum sm_frag_location_t {
    ABOVE,
    BELOW,
    UNDEFINED,
}

/// kernel.h 96-99, `cm_patch_winding_order_t`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum cm_patch_winding_order_t {
    DEFAULT,
    REVERSE,
}

/// kernel.cpp 56-71, `to_string(sm_frag_location_t)`
pub fn to_string_frag_location(v: sm_frag_location_t) -> &'static str {
    match v {
        sm_frag_location_t::ABOVE => "a",
        sm_frag_location_t::BELOW => "b",
        sm_frag_location_t::UNDEFINED => "u",
    }
}

/// kernel.cpp 73-88, `to_string(cm_patch_location_t)`
pub fn to_string_patch_location(v: cm_patch_location_t) -> &'static str {
    match v {
        cm_patch_location_t::INSIDE => "i",
        cm_patch_location_t::OUTSIDE => "o",
        cm_patch_location_t::UNDEFINED => "u",
    }
}

/// kernel.cpp 90-117, `to_string(status_t)`
pub fn to_string_status(v: status_t) -> &'static str {
    match v {
        status_t::SUCCESS => "SUCCESS",
        status_t::INVALID_SRC_MESH => "INVALID_SRC_MESH",
        status_t::INVALID_CUT_MESH => "INVALID_CUT_MESH",
        status_t::INVALID_MESH_INTERSECTION => "INVALID_MESH_INTERSECTION",
        status_t::GENERAL_POSITION_VIOLATION => "GENERAL_POSITION_VIOLATION",
        status_t::DETECTED_FLOATING_POLYGON => "DETECTED_FLOATING_POLYGON",
    }
}

/// kernel.cpp 119-131, `to_string(cm_patch_winding_order_t)`
pub fn to_string_winding_order(v: cm_patch_winding_order_t) -> &'static str {
    match v {
        cm_patch_winding_order_t::DEFAULT => "def",
        cm_patch_winding_order_t::REVERSE => "rev",
    }
}

/// kernel.cpp 366-381, `mark_seam_vertices(mesh_seam_vertices, mesh, ps_num_vertices,
/// m1_num_vertices_after_srcmesh_partitioning)`: the flags `resize`d (old flags kept) to the vertex
/// count, then each vertex flagged whether its index lies in [ps_num_vertices, m1_num...)
pub fn mark_seam_vertices(mesh_seam_vertices: &mut Vec<bool>, mesh: &hmesh_t, ps_num_vertices: i32, m1_num_vertices_after_srcmesh_partitioning: i32) {
    mesh_seam_vertices.resize(mesh.number_of_vertices().max(0) as usize, false);
    let mut i = mesh.vertices_begin(true);
    while i != mesh.vertices_end() {
        let idx = i.deref().0 as i32;
        mesh_seam_vertices[i.deref().idx()] = idx >= ps_num_vertices && idx < m1_num_vertices_after_srcmesh_partitioning;
        i.inc();
    }
}
