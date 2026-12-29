//! mcut's source/preproc.cpp, as far as ported: the user's arrays into a half-edge mesh, the
//! input mesh check, the floating-polygon partitioning, `preproc` through its kernel loop and the
//! connected components it stores.
//!
//! Every `context_ptr->dbg_cb(...)` reports through [`context_debug_t::dbg_cb`], the context's
//! debug members: nothing in the engine's use (the callback logs only for a context created with
//! `MC_DEBUG`, frontend.h 809, and MeshBoolean.cpp creates its context with flags 0,
//! MeshBoolean.cpp 656), the library's messages for a context created with `MC_DEBUG`.

use crate::frontend::context_debug_t;
use crate::hmesh::{hmesh_t, vertex_descriptor_t, fd_t, vd_t};
use crate::kernel::find_connected_components;
use crate::math::{compwise_max, compwise_min, coplaner, length, sub3, Vec3};

pub use crate::mcut::{MC_DISPATCH_VERTEX_ARRAY_DOUBLE, MC_DISPATCH_VERTEX_ARRAY_FLOAT};

/// The vertex array a caller hands `client_input_arrays_to_hmesh` (`const void*` read as floats or
/// doubles by the dispatch flags).
#[derive(Debug, Clone, Copy)]
pub enum vertex_array_t<'a> {
    Float(&'a [f32]),
    Double(&'a [f64]),
}

/// preproc.cpp 21-318, `client_input_arrays_to_hmesh(context, flags, mesh, bboxDiagonal,
/// pVertices, pFaceIndices, pFaceSizes, numVertices, numFaces, perturbation)`, the
/// `MCUT_WITH_COMPUTE_HELPER_THREADPOOL` arm with one block: the vertices (plus the perturbation),
/// the bounding box diagonal, the inclusive partial sums of the face sizes, then every face read
/// and checked (size >= 3, indices in range, no index twice; the first error stops the reading),
/// then, only if none failed, every face added in order (false at the first refused face, which
/// leaves the faces before it in the mesh).
#[allow(clippy::too_many_arguments)]
pub fn client_input_arrays_to_hmesh(
    context_ptr: &mut context_debug_t,
    dispatch_flags: u32,
    halfedge_mesh: &mut hmesh_t,
    bbox_diagonal: &mut f64,
    p_vertices: vertex_array_t,
    p_face_indices: &[u32],
    p_face_sizes: Option<&[u32]>,
    num_vertices: u32,
    num_faces: u32,
    perturbation: Option<&Vec3>,
) -> bool {
    use crate::mcut::{MC_DEBUG_SEVERITY_HIGH, MC_DEBUG_SEVERITY_NOTIFICATION, MC_DEBUG_SOURCE_API, MC_DEBUG_TYPE_ERROR, MC_DEBUG_TYPE_OTHER};
    context_ptr.dbg_cb(MC_DEBUG_SOURCE_API, MC_DEBUG_TYPE_OTHER, 0, MC_DEBUG_SEVERITY_NOTIFICATION, "construct halfedge mesh");

    // minor optimization
    halfedge_mesh.reserve_for_additional_elements(num_vertices);

    let px = |i: usize| -> f64 { perturbation.map(|p| p[i]).unwrap_or(0.0) };
    if dispatch_flags & MC_DISPATCH_VERTEX_ARRAY_FLOAT != 0 {
        if let vertex_array_t::Float(vptr) = p_vertices {
            for i in 0..num_vertices as usize {
                let (x, y, z) = (vptr[i * 3], vptr[i * 3 + 1], vptr[i * 3 + 2]);
                halfedge_mesh.add_vertex_xyz(x as f64 + px(0), y as f64 + px(1), z as f64 + px(2));
            }
        }
    } else if dispatch_flags & MC_DISPATCH_VERTEX_ARRAY_DOUBLE != 0 {
        if let vertex_array_t::Double(vptr) = p_vertices {
            for i in 0..num_vertices as usize {
                let (x, y, z) = (vptr[i * 3], vptr[i * 3 + 1], vptr[i * 3 + 2]);
                halfedge_mesh.add_vertex_xyz(x + px(0), y + px(1), z + px(2));
            }
        }
    }

    // compute the mesh bounding box while we are at it (for numerical perturbation)
    let mut bbox_min: Vec3 = [1e10; 3];
    let mut bbox_max: Vec3 = [-1e10; 3];
    {
        let mut i = halfedge_mesh.vertices_begin(true);
        while i != halfedge_mesh.vertices_end() {
            let coords = *halfedge_mesh.vertex(i.deref());
            bbox_min = compwise_min(&bbox_min, &coords);
            bbox_max = compwise_max(&bbox_max, &coords);
            i.inc();
        }
    }
    *bbox_diagonal = length(&sub3(&bbox_max, &bbox_min));

    let assume_triangle_mesh = p_face_sizes.is_none();

    // init partial sums vec
    let mut partial_sums: Vec<u32> = vec![3; num_faces as usize];
    if let Some(sizes) = p_face_sizes {
        for f in 0..num_faces as usize {
            partial_sums[f] = sizes[f];
        }
    }
    // parallel_partial_sum with one block: std::partial_sum (tpool.h 538-640)
    for f in 1..partial_sums.len() {
        partial_sums[f] = partial_sums[f].wrapping_add(partial_sums[f - 1]);
    }

    // 0 = ok; 1 = invalid face size; 2 invalid vertex index
    let mut atm_result = 0i32;
    let mut faces: Vec<Vec<vd_t>> = vec![Vec::new(); num_faces as usize];
    // fn_create_faces over the one block (preproc.cpp 123-185)
    for face_id in 0..num_faces as usize {
        let face_vertex_count: i32 = if assume_triangle_mesh { 3 } else { p_face_sizes.unwrap()[face_id] as i32 };
        if face_vertex_count < 3 {
            if atm_result == 0 {
                // first thread to detect error (preproc.cpp 133-144)
                atm_result = 1;
                context_ptr.dbg_cb(MC_DEBUG_SOURCE_API, MC_DEBUG_TYPE_ERROR, 0, MC_DEBUG_SEVERITY_HIGH, &format!("invalid face-size for face - {} (size = {})", face_id as u32, face_vertex_count));
            }
            break;
        }
        let face_vertices = &mut faces[face_id];
        face_vertices.resize(face_vertex_count as usize, vertex_descriptor_t::default());
        let face_base_offset = partial_sums[face_id] as i32 - face_vertex_count;
        let mut stop = false;
        for j in 0..face_vertex_count {
            let idx = p_face_indices[(face_base_offset + j) as usize];
            if idx >= num_vertices {
                if atm_result == 0 {
                    // first thread to detect error (preproc.cpp 154-165)
                    atm_result = 2;
                    context_ptr.dbg_cb(MC_DEBUG_SOURCE_API, MC_DEBUG_TYPE_ERROR, 0, MC_DEBUG_SEVERITY_HIGH, &format!("vertex index out of range in face - {}", face_id as u32));
                }
                stop = true;
                break;
            }
            let descr = vertex_descriptor_t(idx);
            let is_duplicate = face_vertices.contains(&descr);
            if is_duplicate {
                if atm_result == 0 {
                    // first thread to detect error (preproc.cpp 173-184)
                    atm_result = 2;
                    context_ptr.dbg_cb(MC_DEBUG_SOURCE_API, MC_DEBUG_TYPE_ERROR, 0, MC_DEBUG_SEVERITY_HIGH, &format!("duplicate vertex index in face f{}", face_id as u32));
                }
                stop = true;
                break;
            }
            face_vertices[j as usize] = descr;
        }
        // the inner `break` leaves only the index loop: the face loop goes on (preproc.cpp 149-180)
        let _ = stop;
    }

    // no worker futures; the master's block is added last (preproc.cpp 210-249)
    if atm_result != 0 {
        return false;
    }
    for face_id in 0..num_faces as usize {
        let fd = halfedge_mesh.add_face(&faces[face_id]);
        if fd == hmesh_t::null_face() {
            // preproc.cpp 215-221
            context_ptr.dbg_cb(MC_DEBUG_SOURCE_API, MC_DEBUG_TYPE_ERROR, 0, MC_DEBUG_SEVERITY_HIGH, &format!("invalid face f{} (potentially contains non-manifold edge)", face_id as u32));
            return false;
        }
    }
    true
}

/// preproc.cpp 320-349, `is_coplanar(m, f, fv_count)`: each run of four consecutive vertices of
/// a face of more than three passes `coplaner`
pub fn is_coplanar(m: &hmesh_t, f: fd_t, fv_count: &mut i32) -> bool {
    let vertices = m.get_vertices_around_face(f, 0);
    *fv_count = vertices.len() as i32;
    if *fv_count > 3 {
        for i in 0..(*fv_count - 3) {
            let j = (i + 1) % *fv_count;
            let k = (i + 2) % *fv_count;
            let l = (i + 3) % *fv_count;
            let are_coplaner = coplaner(
                m.vertex(vertices[i as usize]),
                m.vertex(vertices[j as usize]),
                m.vertex(vertices[k as usize]),
                m.vertex(vertices[l as usize]),
            );
            if !are_coplaner {
                return false;
            }
        }
    }
    true
}

/// preproc.cpp 353-419, `check_input_mesh(context, m)`: at least three vertices and one face,
/// exactly one connected component; a face whose vertices are not coplanar is only reported
pub fn check_input_mesh(context_ptr: &mut context_debug_t, m: &hmesh_t) -> bool {
    use crate::mcut::{MC_DEBUG_SEVERITY_HIGH, MC_DEBUG_SEVERITY_NOTIFICATION, MC_DEBUG_SOURCE_API, MC_DEBUG_TYPE_ERROR, MC_DEBUG_TYPE_OTHER};
    if m.number_of_vertices() < 3 {
        context_ptr.dbg_cb(MC_DEBUG_SOURCE_API, MC_DEBUG_TYPE_ERROR, 0, MC_DEBUG_SEVERITY_HIGH, &format!("Invalid vertex count (V={})", m.number_of_vertices()));
        return false;
    }
    if m.number_of_faces() < 1 {
        context_ptr.dbg_cb(MC_DEBUG_SOURCE_API, MC_DEBUG_TYPE_ERROR, 0, MC_DEBUG_SEVERITY_HIGH, &format!("Invalid face count (F={})", m.number_of_faces()));
        return false;
    }
    let mut fccmap: Vec<i32> = Vec::new();
    let mut cc_to_vertex_count: Vec<i32> = Vec::new();
    let mut cc_to_face_count: Vec<i32> = Vec::new();
    let n = find_connected_components(&mut fccmap, m, &mut cc_to_vertex_count, &mut cc_to_face_count);
    if n != 1 {
        context_ptr.dbg_cb(MC_DEBUG_SOURCE_API, MC_DEBUG_TYPE_ERROR, 0, MC_DEBUG_SEVERITY_HIGH, &format!("Detected multiple connected components in mesh (N={})", n));
        return false;
    }
    // check that the vertices of each face are co-planar (only a notification: no need to
    // return false, simply warn, preproc.cpp 397-415)
    let mut f = m.faces_begin(true);
    while f != m.faces_end() {
        let mut fv_count = 0;
        let face_is_coplanar = is_coplanar(m, f.deref(), &mut fv_count);
        if !face_is_coplanar {
            context_ptr.dbg_cb(MC_DEBUG_SOURCE_API, MC_DEBUG_TYPE_OTHER, 0, MC_DEBUG_SEVERITY_NOTIFICATION, &format!("Vertices ({}) on face f{} are not coplanar", fv_count, f.deref().0));
        }
        f.inc();
    }
    true
}

/// preproc.cpp 421-439, `convert(status_t)` (the C++ warns on stderr for an unknown value; every
/// value of the Rust enum is handled or falls to the same default)
pub fn convert_status(v: crate::kernel::status_t) -> crate::mcut::McResult {
    use crate::kernel::status_t;
    match v {
        status_t::SUCCESS => crate::mcut::MC_NO_ERROR,
        status_t::GENERAL_POSITION_VIOLATION | status_t::INVALID_MESH_INTERSECTION => crate::mcut::MC_INVALID_OPERATION,
        status_t::INVALID_CUT_MESH | status_t::INVALID_SRC_MESH => crate::mcut::MC_INVALID_VALUE,
        status_t::DETECTED_FLOATING_POLYGON => {
            eprintln!("[MCUT]: warning - unknown conversion (McResult={})", v as i32);
            crate::mcut::MC_RESULT_MAX_ENUM
        }
    }
}

/// preproc.cpp 441-458, `convert(cm_patch_location_t)`
pub fn convert_patch_location(v: crate::kernel::cm_patch_location_t) -> crate::mcut::McPatchLocation {
    use crate::kernel::cm_patch_location_t;
    match v {
        cm_patch_location_t::INSIDE => crate::mcut::MC_PATCH_LOCATION_INSIDE,
        cm_patch_location_t::OUTSIDE => crate::mcut::MC_PATCH_LOCATION_OUTSIDE,
        cm_patch_location_t::UNDEFINED => crate::mcut::MC_PATCH_LOCATION_UNDEFINED,
    }
}

/// preproc.cpp 460-477, `convert(sm_frag_location_t)`
pub fn convert_frag_location(v: crate::kernel::sm_frag_location_t) -> crate::mcut::McFragmentLocation {
    use crate::kernel::sm_frag_location_t;
    match v {
        sm_frag_location_t::ABOVE => crate::mcut::MC_FRAGMENT_LOCATION_ABOVE,
        sm_frag_location_t::BELOW => crate::mcut::MC_FRAGMENT_LOCATION_BELOW,
        sm_frag_location_t::UNDEFINED => crate::mcut::MC_FRAGMENT_LOCATION_UNDEFINED,
    }
}

/// libc++'s `std::priority_queue<T, std::vector<T>, Compare>` (<queue>, <__algorithm/*heap*.h>):
/// `push` is `push_back` + `__sift_up`; `pop` is `__pop_heap` (Floyd's sift-down to a leaf, the
/// last element into the hole, `__sift_up`) + `pop_back`. The order of equal keys is libc++'s.
struct libcxx_priority_queue<T: Copy, F: FnMut(&T, &T) -> bool> {
    c: Vec<T>,
    comp: F,
}

impl<T: Copy, F: FnMut(&T, &T) -> bool> libcxx_priority_queue<T, F> {
    fn new(comp: F) -> Self {
        libcxx_priority_queue { c: Vec::new(), comp }
    }

    /// `__sift_up(first, first + len, comp, len)`
    fn sift_up(v: &mut [T], len: usize, comp: &mut F) {
        if len > 1 {
            let mut l = (len - 2) / 2;
            let mut ptr = l;
            let mut last = len - 1;
            if comp(&v[ptr], &v[last]) {
                let t = v[last];
                loop {
                    v[last] = v[ptr];
                    last = ptr;
                    if l == 0 {
                        break;
                    }
                    l = (l - 1) / 2;
                    ptr = l;
                    if !comp(&v[ptr], &t) {
                        break;
                    }
                }
                v[last] = t;
            }
        }
    }

    /// `__floyd_sift_down(first, comp, len)`: the hole moved to a leaf along the larger children
    fn floyd_sift_down(v: &mut [T], len: usize, comp: &mut F) -> usize {
        let mut hole = 0usize;
        let mut child_i = 0usize;
        let mut child = 0usize;
        loop {
            child_i += child + 1;
            child = 2 * child + 1;
            if child + 1 < len && comp(&v[child_i], &v[child_i + 1]) {
                // right-child exists and is greater than left-child
                child_i += 1;
                child += 1;
            }
            v[hole] = v[child_i];
            hole = child_i;
            if child > (len - 2) / 2 {
                return hole;
            }
        }
    }

    fn push(&mut self, x: T) {
        self.c.push(x);
        let n = self.c.len();
        Self::sift_up(&mut self.c, n, &mut self.comp);
    }

    fn top(&self) -> T {
        self.c[0]
    }

    fn pop(&mut self) {
        let len = self.c.len();
        if len > 1 {
            let top = self.c[0];
            let mut hole = Self::floyd_sift_down(&mut self.c, len, &mut self.comp);
            let last = len - 1;
            if hole == last {
                self.c[hole] = top;
            } else {
                self.c[hole] = self.c[last];
                hole += 1;
                self.c[last] = top;
                Self::sift_up(&mut self.c, hole, &mut self.comp);
            }
        }
        self.c.pop();
    }

    fn is_empty(&self) -> bool {
        self.c.is_empty()
    }
}

/// preproc.cpp 479-1274, `resolve_floating_polygons(source_hmesh_modified, cut_hmesh_modified,
/// detected_floating_polygons, source_hmesh_face_count_prev, source_hmesh, cut_hmesh,
/// source_hmesh_child_to_usermesh_birth_face, cut_hmesh_child_to_usermesh_birth_face,
/// source_hmesh_new_poly_partition_vertices, cut_hmesh_new_poly_partition_vertices)`: each
/// floating polygon's face (or, when that input face was partitioned before, the child face that
/// holds it, unless a child already crosses it) is cut in two along the segment between the
/// midpoints of the farthest pair of polygon edges (a libc++ priority queue) that keeps general
/// position, through the face's two crossed edges (libc++ `std::sort` by distance), the
/// neighbours across those edges re-added with the new vertices. `Err` is the C++'s
/// `std::logic_error` when no segment keeps general position.
#[allow(clippy::too_many_arguments)]
pub fn resolve_floating_polygons(
    source_hmesh_modified: &mut bool,
    cut_hmesh_modified: &mut bool,
    detected_floating_polygons: &std::collections::BTreeMap<fd_t, Vec<crate::kernel::floating_polygon_info_t>>,
    source_hmesh_face_count_prev: i32,
    source_hmesh: &mut hmesh_t,
    cut_hmesh: &mut hmesh_t,
    source_hmesh_child_to_usermesh_birth_face: &mut crate::libcxx_hash_table::libcxx_hash_table<fd_t, fd_t>,
    cut_hmesh_child_to_usermesh_birth_face: &mut crate::libcxx_hash_table::libcxx_hash_table<fd_t, fd_t>,
    source_hmesh_new_poly_partition_vertices: &mut crate::libcxx_hash_table::libcxx_hash_table<vd_t, Vec3>,
    cut_hmesh_new_poly_partition_vertices: &mut crate::libcxx_hash_table::libcxx_hash_table<vd_t, Vec3>,
) -> Result<(), crate::kernel::kernel_exception_t> {
    use crate::hmesh::{face_descriptor_t, hd_t};
    use crate::libcxx_hash_table::libcxx_hash_table;
    use crate::math::{
        add3, collinear_pred, compute_point_in_polygon_test_2d, compute_segment_intersection, project_to_2d, squared_length, Vec2,
    };
    for (parent_face_raw, fps) in detected_floating_polygons.iter() {
        let parent_face_raw = *parent_face_raw;
        // NOTE: this boolean needs to be evaluated with "source_hmesh_face_count_prev"
        let parent_face_from_source_hmesh = parent_face_raw.0 < source_hmesh_face_count_prev as u32;
        *source_hmesh_modified = *source_hmesh_modified || parent_face_from_source_hmesh;
        *cut_hmesh_modified = *cut_hmesh_modified || !parent_face_from_source_hmesh;
        let parent_face = if parent_face_from_source_hmesh { parent_face_raw } else { face_descriptor_t(parent_face_raw.0.wrapping_sub(source_hmesh_face_count_prev as u32)) };

        for fpi in fps.iter() {
            let (parent_face_hmesh_ptr, child_to_client_birth_face, new_poly_partition_vertices): (
                &mut hmesh_t,
                &mut libcxx_hash_table<fd_t, fd_t>,
                &mut libcxx_hash_table<vd_t, Vec3>,
            ) = if parent_face_from_source_hmesh {
                (&mut *source_hmesh, &mut *source_hmesh_child_to_usermesh_birth_face, &mut *source_hmesh_new_poly_partition_vertices)
            } else {
                (&mut *cut_hmesh, &mut *cut_hmesh_child_to_usermesh_birth_face, &mut *cut_hmesh_new_poly_partition_vertices)
            };

            let floating_poly_vertex_count = fpi.polygon_vertices.len();
            let floating_poly_edge_count = floating_poly_vertex_count; // num edges is same as num verts
            let mut floating_poly_vertices_2d: Vec<Vec2> = Vec::new();
            project_to_2d(&mut floating_poly_vertices_2d, &fpi.polygon_vertices, &fpi.polygon_normal, fpi.polygon_normal_largest_component);

            let mut origin_face = parent_face;
            let origin_to_birth_face = child_to_client_birth_face.get(&origin_face).copied();
            let client_hmesh_birth_face_is_partitioned_atleast_once = origin_to_birth_face.is_some();
            let client_hmesh_birth_face;
            let mut do_partition_current_face = true;

            if client_hmesh_birth_face_is_partitioned_atleast_once {
                client_hmesh_birth_face = origin_to_birth_face.expect("found");
                let mut faces_from_partitioned_birth_face: Vec<fd_t> = Vec::new();
                for (child, birth) in child_to_client_birth_face.items() {
                    if birth == client_hmesh_birth_face {
                        // matching client birth face ?
                        faces_from_partitioned_birth_face.push(child);
                    }
                }
                let mut have_face_intersecting_fp = false;
                let mut face_containing_floating_poly = hmesh_t::null_face();
                for face in faces_from_partitioned_birth_face.iter().copied() {
                    let face_vertex_descriptors = parent_face_hmesh_ptr.get_vertices_around_face(face, 0);
                    let face_vertex_coords_3d: Vec<Vec3> = face_vertex_descriptors.iter().map(|v| *parent_face_hmesh_ptr.vertex(*v)).collect();
                    let mut face_vertex_coords_2d: Vec<Vec2> = Vec::new();
                    project_to_2d(&mut face_vertex_coords_2d, &face_vertex_coords_3d, &fpi.polygon_normal, fpi.polygon_normal_largest_component);
                    let face_edge_count = face_vertex_descriptors.len(); // num edges == num verts
                    let face_vertex_count = face_edge_count;
                    for edge_iter in 0..face_edge_count {
                        let face_edge_v0 = face_vertex_coords_2d[edge_iter];
                        let face_edge_v1 = face_vertex_coords_2d[(edge_iter + 1) % face_vertex_count];
                        let mut have_face_edge_intersecting_fp = false;
                        for fp_face_edge_iter in 0..floating_poly_edge_count {
                            let fp_edge_v0 = floating_poly_vertices_2d[fp_face_edge_iter];
                            let fp_edge_v1 = floating_poly_vertices_2d[(fp_face_edge_iter + 1) % floating_poly_vertex_count];
                            let (mut u1, mut u2) = (0.0, 0.0); // unused
                            let mut u3: Vec2 = [0.0, 0.0]; // unused
                            let res = compute_segment_intersection(&face_edge_v0, &face_edge_v1, &fp_edge_v0, &fp_edge_v1, &mut u3, &mut u1, &mut u2);
                            if res == b'1' {
                                // implies a propery segment-segment intersection
                                have_face_edge_intersecting_fp = true;
                                break;
                            }
                        }
                        if !have_face_edge_intersecting_fp && face_containing_floating_poly == hmesh_t::null_face() {
                            for fp_vert in floating_poly_vertices_2d.iter() {
                                let ret = compute_point_in_polygon_test_2d(fp_vert, &face_vertex_coords_2d);
                                if ret == b'i' {
                                    // check if strictly interior
                                    face_containing_floating_poly = face;
                                    break;
                                }
                            }
                        }
                        if have_face_edge_intersecting_fp {
                            have_face_intersecting_fp = true;
                            break;
                        }
                    }
                    if have_face_intersecting_fp {
                        break; // done
                    }
                }
                do_partition_current_face = !have_face_intersecting_fp;
                if do_partition_current_face {
                    origin_face = face_containing_floating_poly;
                }
            } else {
                client_hmesh_birth_face = origin_face;
            }

            if !do_partition_current_face {
                continue; // got to next floating polygon
            }

            let origin_face_halfedges: Vec<hd_t> = parent_face_hmesh_ptr.get_halfedges_around_face(origin_face).clone();
            let origin_face_vertices_3d: Vec<Vec3> = origin_face_halfedges
                .iter()
                .map(|h| {
                    let src = parent_face_hmesh_ptr.source(*h); // NOTE: we use source so that edge iterators/indices match with internal mesh storage
                    *parent_face_hmesh_ptr.vertex(src)
                })
                .collect();
            let mut origin_face_vertices_2d: Vec<Vec2> = Vec::new();
            project_to_2d(&mut origin_face_vertices_2d, &origin_face_vertices_3d, &fpi.polygon_normal, fpi.polygon_normal_largest_component);

            let fp_get_edge_midpoint = |edge_idx: i32| -> Vec2 {
                let e0 = floating_poly_vertices_2d[edge_idx as usize];
                let e1 = floating_poly_vertices_2d[(edge_idx as usize + 1) % floating_poly_vertex_count];
                [(e0[0] + e1[0]) / 2.0, (e0[1] + e1[1]) / 2.0]
            };
            let fp_get_midpoint_distance = |edge_pair: (i32, i32)| -> f64 {
                let m0 = fp_get_edge_midpoint(edge_pair.0);
                let m1 = fp_get_edge_midpoint(edge_pair.1);
                squared_length(&[m1[0] - m0[0], m1[1] - m0[1]])
            };
            let mut fp_edge_pair_priority_queue = libcxx_priority_queue::new(|a: &(i32, i32), b: &(i32, i32)| fp_get_midpoint_distance(*a) < fp_get_midpoint_distance(*b));
            for i in 0..floating_poly_edge_count as i32 {
                for j in i + 1..floating_poly_edge_count as i32 {
                    fp_edge_pair_priority_queue.push((i, j));
                }
            }

            let any_point_is_on_line = |seg_start: &Vec2, seg_end: &Vec2, poly_verts: &[Vec2]| -> bool {
                let mut pred_result: f64 = 3735928559.0; // 0xdeadbeef
                for it in poly_verts.iter() {
                    let are_collinear = collinear_pred(seg_start, seg_end, it, &mut pred_result);
                    let epsilon = 1e-6;
                    if are_collinear || (!are_collinear && epsilon > pred_result.abs()) {
                        return true;
                    }
                }
                false
            };

            let mut have_segment_on_fp = false; // the current pair of floating polygon edges worked!
            let mut fp_segment: (Vec2, Vec2) = ([0.0; 2], [0.0; 2]);
            while !fp_edge_pair_priority_queue.is_empty() && !have_segment_on_fp {
                let fp_edge_pair_cur = fp_edge_pair_priority_queue.top();
                fp_edge_pair_priority_queue.pop();
                let fp_edge0_midpoint = fp_get_edge_midpoint(fp_edge_pair_cur.0);
                let fp_edge1_midpoint = fp_get_edge_midpoint(fp_edge_pair_cur.1);
                let have_gp_on_fp = !any_point_is_on_line(&fp_edge0_midpoint, &fp_edge1_midpoint, &floating_poly_vertices_2d);
                let have_gp_on_origin_face = !any_point_is_on_line(&fp_edge0_midpoint, &fp_edge1_midpoint, &origin_face_vertices_2d);
                let have_gp = have_gp_on_fp && have_gp_on_origin_face;
                if have_gp {
                    have_segment_on_fp = true;
                    fp_segment = (fp_edge1_midpoint, fp_edge0_midpoint);
                }
            }

            if !have_segment_on_fp {
                return Err(crate::kernel::kernel_exception_t("Floating-polygon partitioning step could not find a usable fpSegment"));
            }

            let origin_face_vertex_count = origin_face_vertices_3d.len();
            let origin_face_edge_count = origin_face_vertex_count;
            let mut origin_face_intersected_edge_info: Vec<(i32, (Vec2, f64))> = Vec::new();
            for orig_face_edge_iter in 0..origin_face_edge_count {
                let v0 = origin_face_vertices_2d[orig_face_edge_iter];
                let v1 = origin_face_vertices_2d[(orig_face_edge_iter + 1) % origin_face_vertex_count];
                let garbage_val: f64 = 3735928559.0; // 0xdeadbeef
                let mut intersection_point: Vec2 = [garbage_val, garbage_val];
                let mut orig_face_edge_param: f64 = 0.0;
                let mut fp_edge_param: f64 = 0.0;
                let intersection_result = compute_segment_intersection(&v0, &v1, &fp_segment.0, &fp_segment.1, &mut intersection_point, &mut orig_face_edge_param, &mut fp_edge_param);
                if (intersection_point[0] != garbage_val && intersection_point[1] != garbage_val) && intersection_result == b'0' {
                    origin_face_intersected_edge_info.push((orig_face_edge_iter as i32, (intersection_point, orig_face_edge_param)));
                }
            }

            let fp_segment_mid_point: Vec2 = [(fp_segment.0[0] + fp_segment.1[0]) * 0.5, (fp_segment.0[1] + fp_segment.1[1]) * 0.5];
            let dist_of = |a: &(i32, (Vec2, f64))| -> f64 {
                let mut d = f64::MAX; // bias toward points inside polygon
                let on_edge = 0.0 <= a.1 .1 && 1.0 >= a.1 .1;
                if on_edge {
                    d = squared_length(&[a.1 .0[0] - fp_segment_mid_point[0], a.1 .0[1] - fp_segment_mid_point[1]]);
                }
                d
            };
            libcxx_sort::libcxx_sort(&mut origin_face_intersected_edge_info, |a, b| dist_of(a) < dist_of(b));

            let mut replaced_input_mesh_faces: Vec<fd_t> = vec![origin_face];

            // the two crossed edges (originFaceIntersectedEdgeInfo[0] and [1])
            let mut edge_data = Vec::new();
            for k in 0..2 {
                let info = origin_face_intersected_edge_info[k];
                let orig_face_edge_idx = info.0;
                let int_point_eqn_param = info.1 .1;
                let halfedge_idx = orig_face_edge_idx;
                let orig_face_edge_halfedge = origin_face_halfedges[halfedge_idx as usize];
                let orig_face_edge_descr = parent_face_hmesh_ptr.edge(orig_face_edge_halfedge);
                let src_descr = parent_face_hmesh_ptr.source(orig_face_edge_halfedge);
                let tgt_descr = parent_face_hmesh_ptr.target(orig_face_edge_halfedge);
                let src = *parent_face_hmesh_ptr.vertex(src_descr);
                let tgt = *parent_face_hmesh_ptr.vertex(tgt_descr);
                let vec = sub3(&tgt, &src);
                // vec3 operator* then operator+ (separate inlined operators: no contraction)
                let int_point_3d = add3(&src, &[vec[0] * int_point_eqn_param, vec[1] * int_point_eqn_param, vec[2] * int_point_eqn_param]);
                let opp = parent_face_hmesh_ptr.opposite(orig_face_edge_halfedge);
                let opp_face = parent_face_hmesh_ptr.face(opp);
                if opp_face != hmesh_t::null_face() {
                    // exists
                    if !replaced_input_mesh_faces.contains(&opp_face) {
                        replaced_input_mesh_faces.push(opp_face);
                    }
                }
                edge_data.push((orig_face_edge_halfedge, orig_face_edge_descr, src_descr, tgt_descr, int_point_3d));
            }
            let (orig_face_edge0_halfedge, orig_face_edge0_descr, e0_src, e0_tgt, e0_int_point) = edge_data[0];
            let (orig_face_edge1_halfedge, orig_face_edge1_descr, e1_src, e1_tgt, e1_int_point) = edge_data[1];

            let mut replaced_neighbour_to_old_halfedges: libcxx_hash_table<fd_t, Vec<hd_t>> = libcxx_hash_table::new(|f: &fd_t| f.0 as usize);
            for f in replaced_input_mesh_faces.iter().copied() {
                if f == origin_face {
                    continue;
                }
                *replaced_neighbour_to_old_halfedges.entry(&f) = parent_face_hmesh_ptr.get_halfedges_around_face(f).clone();
            }

            let e0_int_descr = parent_face_hmesh_ptr.add_vertex(&e0_int_point);
            *new_poly_partition_vertices.entry(&e0_int_descr) = e0_int_point;
            let e1_int_descr = parent_face_hmesh_ptr.add_vertex(&e1_int_point);
            *new_poly_partition_vertices.entry(&e1_int_descr) = e1_int_point;

            let int_point_halfedge_descr = parent_face_hmesh_ptr.add_edge(e0_int_descr, e1_int_descr);
            let e0_first_new = parent_face_hmesh_ptr.add_edge(e0_src, e0_int_descr); // o --> x
            let e0_second_new = parent_face_hmesh_ptr.add_edge(e0_int_descr, e0_tgt); // x --> o
            let e1_first_new = parent_face_hmesh_ptr.add_edge(e1_src, e1_int_descr); // o--> x
            let e1_second_new = parent_face_hmesh_ptr.add_edge(e1_int_descr, e1_tgt); // x --> o

            let mut replaced_neighbour_to_new_halfedges: libcxx_hash_table<fd_t, Vec<hd_t>> = libcxx_hash_table::new(|f: &fd_t| f.0 as usize);
            for (face, old_halfedges) in replaced_neighbour_to_old_halfedges.items() {
                for old_halfedge in old_halfedges.iter().copied() {
                    let old_halfedge_edge = parent_face_hmesh_ptr.edge(old_halfedge);
                    if old_halfedge_edge == orig_face_edge0_descr {
                        let a = parent_face_hmesh_ptr.opposite(e0_second_new);
                        replaced_neighbour_to_new_halfedges.entry(&face).push(a);
                        let b = parent_face_hmesh_ptr.opposite(e0_first_new);
                        replaced_neighbour_to_new_halfedges.entry(&face).push(b);
                    } else if old_halfedge_edge == orig_face_edge1_descr {
                        let a = parent_face_hmesh_ptr.opposite(e1_second_new);
                        replaced_neighbour_to_new_halfedges.entry(&face).push(a);
                        let b = parent_face_hmesh_ptr.opposite(e1_first_new);
                        replaced_neighbour_to_new_halfedges.entry(&face).push(b);
                    } else {
                        replaced_neighbour_to_new_halfedges.entry(&face).push(old_halfedge); // maintain unpartitioned halfedge
                    }
                }
                parent_face_hmesh_ptr.remove_face(face);
                let new_hs = replaced_neighbour_to_new_halfedges.entry(&face).clone();
                let face_vertices: Vec<vd_t> = new_hs.iter().map(|h| parent_face_hmesh_ptr.target(*h)).collect();
                parent_face_hmesh_ptr.add_face(&face_vertices);
            }

            parent_face_hmesh_ptr.remove_face(origin_face); // one free slot

            let mut orig_face_i_halfedges: std::collections::VecDeque<hd_t> = std::collections::VecDeque::new();
            orig_face_i_halfedges.push_back(int_point_halfedge_descr);
            let opp_ip = parent_face_hmesh_ptr.opposite(int_point_halfedge_descr);
            orig_face_i_halfedges.push_back(opp_ip);

            let mut orig_face_boundary_halfedges: Vec<hd_t> = vec![e0_first_new, e0_second_new, e1_first_new, e1_second_new];
            for h in origin_face_halfedges.iter().copied() {
                if h != orig_face_edge0_halfedge && h != orig_face_edge1_halfedge {
                    // if its not one of the replaced/partitioned halfedges
                    orig_face_boundary_halfedges.push(h);
                }
            }

            loop {
                // each iteration will trace a child polygon
                let mut child_poly_he_next = orig_face_i_halfedges.pop_front().expect("queued"); // start
                let mut orig_face_child_poly: Vec<hd_t> = Vec::new();
                let first_halfedge = child_poly_he_next;
                let first_halfedge_src = parent_face_hmesh_ptr.source(first_halfedge);
                loop {
                    let child_poly_he_cur = child_poly_he_next;
                    orig_face_child_poly.push(child_poly_he_cur);
                    let cur_tgt = parent_face_hmesh_ptr.target(child_poly_he_cur);
                    child_poly_he_next = hmesh_t::null_halfedge();
                    if cur_tgt != first_halfedge_src {
                        let pm = &*parent_face_hmesh_ptr;
                        child_poly_he_next = *orig_face_boundary_halfedges.iter().find(|h| pm.source(**h) == cur_tgt).expect("MCUT_ASSERT: a connecting boundary halfedge");
                    }
                    if child_poly_he_next == hmesh_t::null_halfedge() {
                        break;
                    }
                }
                let child_vertices: Vec<vd_t> = orig_face_child_poly.iter().map(|h| parent_face_hmesh_ptr.target(*h)).collect();
                let fdescr = parent_face_hmesh_ptr.add_face(&child_vertices);
                *child_to_client_birth_face.entry(&fdescr) = client_hmesh_birth_face;
                if orig_face_i_halfedges.is_empty() {
                    break;
                }
            }

            parent_face_hmesh_ptr.remove_edge(orig_face_edge0_descr, true);
            parent_face_hmesh_ptr.remove_edge(orig_face_edge1_descr, true);
        }
    }
    Ok(())
}

/// What `preproc`'s loop leaves for its output conversion (preproc.cpp 1720-2255,
/// [`store_connected_components`]): the kernel's output and the (possibly partitioned) input
/// meshes with their maps
#[derive(Debug, Clone)]
pub struct preproc_state_t {
    pub kernel_output: crate::kernel::output_t,
    pub source_hmesh: hmesh_t,
    pub cut_hmesh: hmesh_t,
    pub source_hmesh_child_to_usermesh_birth_face: crate::libcxx_hash_table::libcxx_hash_table<fd_t, fd_t>,
    pub cut_hmesh_child_to_usermesh_birth_face: crate::libcxx_hash_table::libcxx_hash_table<fd_t, fd_t>,
    pub source_hmesh_new_poly_partition_vertices: crate::libcxx_hash_table::libcxx_hash_table<vd_t, Vec3>,
    pub cut_hmesh_new_poly_partition_vertices: crate::libcxx_hash_table::libcxx_hash_table<vd_t, Vec3>,
    pub source_hmesh_face_count_prev: u32,
    pub perturbation: Vec3,
    /// how many times the kernel ran (`kernel_invocation_counter + 1` of the last pass)
    pub kernel_invocations: i32,
    /// preproc.cpp 1679-1680, "Mesh BVHs do not overlap.": `preproc` returned from inside its
    /// loop, before the output conversion, so the context gets no connected component (not the
    /// input ones either)
    pub mesh_bvhs_do_not_overlap: bool,
}

/// The context values `preproc` reads (frontend.h 520-521: the defaults of a new context)
pub const GENERAL_POSITION_ENFORCEMENT_CONSTANT: f64 = 1e-4;

/// libc++'s `std::default_random_engine`, which is `std::minstd_rand` (libc++'s
/// <__random/default_random_engine.h>; libstdc++'s is minstd_rand0): x = 48271 x mod 2^31 - 1
fn minstd_rand_next(x: &mut u32) -> u32 {
    *x = ((*x as u64 * 48271) % 2147483647) as u32;
    *x
}

/// libc++'s `std::uniform_real_distribution<double>(a, b)(g)` for `std::mt19937`:
/// `(b - a) * generate_canonical<double, 53>(g) + a` (one expression: fused), the canonical value
/// from two draws, low word first (`_Sp += draw * 2^32`, fused)
fn uniform_real(g: &mut crate::cdt::triangulate::mt19937, a: f64, b: f64) -> f64 {
    let rp = 4294967296.0f64; // max - min + 1
    let mut base = rp;
    let mut sp = g.next_u32() as f64;
    sp = (g.next_u32() as f64).mul_add(base, sp);
    base *= rp;
    let canonical = sp / base;
    (b - a).mul_add(canonical, a)
}

/// preproc.cpp 1276-1719, `preproc(context, dispatchFlags, ...)` through the kernel loop: both
/// input meshes built and checked, the kernel's flags from the dispatch flags, the source BVH,
/// then the loop: a general-position violation perturbs the cut mesh (`std::default_random_engine
/// (1)` seeding `std::mt19937`, `uniform_real_distribution(-1, 1)` times the relative constant:
/// thread_local in the library, so fresh for each context, as MeshBoolean.cpp creates one per
/// boolean), floating polygons are partitioned (`resolve_floating_polygons`, BVHs rebuilt), the
/// BVHs traversed when rebuilt (no candidate pair: done), and the kernel run, until it neither
/// violates general position (when enforced) nor finds floating polygons. The output conversion
/// after the loop is [`store_connected_components`]. `Err` is the McResult `mcDispatch` returns for the
/// exception: invalid arrays or connectivity MC_INVALID_VALUE, an unfinished kernel
/// MC_INVALID_OPERATION, a kernel exception or a partitioning failure MC_RESULT_MAX_ENUM (the
/// kernel's exception is rethrown sliced to `std::exception`, preproc.cpp 1703).
#[allow(clippy::too_many_arguments)]
pub fn preproc(
    context_ptr: &mut context_debug_t,
    dispatch_flags: u32,
    p_src_mesh_vertices: vertex_array_t,
    p_src_mesh_face_indices: &[u32],
    p_src_mesh_face_sizes: Option<&[u32]>,
    num_src_mesh_vertices: u32,
    num_src_mesh_faces: u32,
    p_cut_mesh_vertices: vertex_array_t,
    p_cut_mesh_face_indices: &[u32],
    p_cut_mesh_face_sizes: Option<&[u32]>,
    num_cut_mesh_vertices: u32,
    num_cut_mesh_faces: u32,
) -> Result<preproc_state_t, crate::mcut::McResult> {
    use crate::bvh::{build_oibvh, intersectOIBVHs};
    use crate::kernel::{input_t, output_t, status_t};
    use crate::libcxx_hash_table::libcxx_hash_table;
    use crate::math::bounding_box_t;
    use crate::mcut::*;
    use std::collections::BTreeMap;

    let mut source_hmesh = hmesh_t::new();
    let mut source_hmesh_aabb_diag = 0.0;
    if !client_input_arrays_to_hmesh(
        context_ptr,
        dispatch_flags,
        &mut source_hmesh,
        &mut source_hmesh_aabb_diag,
        p_src_mesh_vertices,
        p_src_mesh_face_indices,
        p_src_mesh_face_sizes,
        num_src_mesh_vertices,
        num_src_mesh_faces,
        None,
    ) {
        return Err(MC_INVALID_VALUE); // "invalid source-mesh arrays"
    }
    if !check_input_mesh(context_ptr, &source_hmesh) {
        return Err(MC_INVALID_VALUE); // "invalid source-mesh connectivity"
    }

    // the kernel's flags. `verbose` (preproc.cpp 1312) tests the TYPE bitfield against
    // MC_DEBUG_SOURCE_KERNEL (bit 1, which in the type bitfield is DEPRECATED_BEHAVIOR's): as the
    // library. With it the library's kernel writes `.off` files of its meshes into the working
    // directory (`dump_mesh`); the port's kernel does not (kernel.rs, `dispatch`).
    let verbose = (context_ptr.get_flags() & MC_DEBUG) != 0 && (context_ptr.dbg_callback_bitfield_type & MC_DEBUG_SOURCE_KERNEL) != 0;
    let require_looped_cutpaths = dispatch_flags & MC_DISPATCH_REQUIRE_THROUGH_CUTS != 0;
    let populate_vertex_maps = dispatch_flags & MC_DISPATCH_INCLUDE_VERTEX_MAP != 0;
    let populate_face_maps = dispatch_flags & MC_DISPATCH_INCLUDE_FACE_MAP != 0;
    let dispatch_filtering_enabled = dispatch_flags & MC_DISPATCH_FILTER_ALL != 0; // any
    let keep: [bool; 12] = if dispatch_filtering_enabled {
        [
            dispatch_flags & MC_DISPATCH_FILTER_FRAGMENT_LOCATION_BELOW != 0,
            dispatch_flags & MC_DISPATCH_FILTER_FRAGMENT_LOCATION_ABOVE != 0,
            dispatch_flags & MC_DISPATCH_FILTER_FRAGMENT_SEALING_OUTSIDE != 0,
            dispatch_flags & MC_DISPATCH_FILTER_FRAGMENT_SEALING_INSIDE != 0,
            dispatch_flags & MC_DISPATCH_FILTER_FRAGMENT_SEALING_NONE != 0,
            dispatch_flags & MC_DISPATCH_FILTER_FRAGMENT_LOCATION_UNDEFINED != 0,
            dispatch_flags & MC_DISPATCH_FILTER_PATCH_INSIDE != 0,
            dispatch_flags & MC_DISPATCH_FILTER_PATCH_OUTSIDE != 0,
            dispatch_flags & MC_DISPATCH_FILTER_SEAM_SRCMESH != 0,
            dispatch_flags & MC_DISPATCH_FILTER_SEAM_CUTMESH != 0,
            false,
            false,
        ]
    } else {
        // compute all possible types of connected components
        [true, true, true, true, true, true, true, true, true, true, false, false]
    };
    let enforce_general_position = dispatch_flags & MC_DISPATCH_ENFORCE_GENERAL_POSITION != 0 || dispatch_flags & MC_DISPATCH_ENFORCE_GENERAL_POSITION_ABSOLUTE != 0;

    // Construct BVHs (preproc.cpp 1359-1377: both messages before the loop)
    context_ptr.dbg_cb(MC_DEBUG_SOURCE_API, MC_DEBUG_TYPE_OTHER, 0, MC_DEBUG_SEVERITY_NOTIFICATION, "Build source-mesh BVH");
    let mut source_hmesh_bvh_aabb_array: Vec<bounding_box_t> = Vec::new();
    let mut source_hmesh_bvh_leafdata_array: Vec<fd_t> = Vec::new();
    let mut source_hmesh_face_aabb_array: Vec<bounding_box_t> = Vec::new();
    build_oibvh(&source_hmesh, &mut source_hmesh_bvh_aabb_array, &mut source_hmesh_bvh_leafdata_array, &mut source_hmesh_face_aabb_array, 0.0);
    context_ptr.dbg_cb(MC_DEBUG_SOURCE_API, MC_DEBUG_TYPE_OTHER, 0, MC_DEBUG_SEVERITY_NOTIFICATION, "Build cut-mesh BVH");

    let hf = |f: &fd_t| f.0 as usize;
    let hv = |v: &vd_t| v.0 as usize;
    let mut source_hmesh_child_to_usermesh_birth_face: libcxx_hash_table<fd_t, fd_t> = libcxx_hash_table::new(hf);
    let mut cut_hmesh_child_to_usermesh_birth_face: libcxx_hash_table<fd_t, fd_t> = libcxx_hash_table::new(hf);
    let mut source_hmesh_new_poly_partition_vertices: libcxx_hash_table<vd_t, Vec3> = libcxx_hash_table::new(hv);
    let mut cut_hmesh_new_poly_partition_vertices: libcxx_hash_table<vd_t, Vec3> = libcxx_hash_table::new(hv);

    let source_hmesh_face_count = num_src_mesh_faces;
    let mut source_hmesh_face_count_prev = source_hmesh_face_count;
    let mut kernel_output = output_t::default();
    let mut cut_hmesh = hmesh_t::new();
    let mut cut_hmesh_aabb_diag = 0.0;
    let mut cut_hmesh_bvh_aabb_array: Vec<bounding_box_t> = Vec::new();
    let mut cut_hmesh_bvh_leafdata_array: Vec<fd_t> = Vec::new();
    let mut cut_hmesh_face_face_aabb_array: Vec<bounding_box_t> = Vec::new();
    let mut source_or_cut_hmesh_bvh_rebuilt = true;
    let mut ps_face_to_potentially_intersecting_others: BTreeMap<fd_t, Vec<fd_t>> = BTreeMap::new();
    kernel_output.status = status_t::SUCCESS;
    let mut cut_mesh_perturbation_count: i32 = 0;
    let mut kernel_invocation_counter: i32 = -1;
    let mut relative_perturbation_constant = 0.0;
    let mut perturbation: Vec3 = [0.0, 0.0, 0.0];
    // the thread_local random state (preproc.cpp 1503-1505), made on first use
    let mut rng: Option<crate::cdt::triangulate::mt19937> = None;

    loop {
        kernel_invocation_counter += 1;
        let general_position_assumption_was_violated = kernel_output.status == status_t::GENERAL_POSITION_VIOLATION;
        let floating_polygon_was_detected = kernel_output.status == status_t::DETECTED_FLOATING_POLYGON;
        kernel_output.status = status_t::SUCCESS;

        if general_position_assumption_was_violated {
            // i.e. do we need to perturb the cut-mesh?
            context_ptr.dbg_cb(MC_DEBUG_SOURCE_KERNEL, MC_DEBUG_TYPE_OTHER, 0, MC_DEBUG_SEVERITY_HIGH, "general position assumption violated!");
            if cut_mesh_perturbation_count as f64 == GENERAL_POSITION_ENFORCEMENT_CONSTANT {
                context_ptr.dbg_cb(MC_DEBUG_SOURCE_KERNEL, MC_DEBUG_TYPE_OTHER, 0, MC_DEBUG_SEVERITY_HIGH, &kernel_output.logger.get_reason_for_failure());
                return Err(MC_INVALID_OPERATION); // "max perturbation iteratons reached"
            }
            let g = rng.get_or_insert_with(|| {
                let mut random_engine: u32 = 1; // std::default_random_engine random_engine(1)
                crate::cdt::triangulate::mt19937::new(minstd_rand_next(&mut random_engine))
            });
            for p in perturbation.iter_mut() {
                *p = uniform_real(g, -1.0, 1.0) * relative_perturbation_constant;
            }
            cut_mesh_perturbation_count += 1;
        }

        if (cut_mesh_perturbation_count == 0 || general_position_assumption_was_violated) && !floating_polygon_was_detected {
            cut_hmesh.reset();
            if !client_input_arrays_to_hmesh(
                context_ptr,
                dispatch_flags,
                &mut cut_hmesh,
                &mut cut_hmesh_aabb_diag,
                p_cut_mesh_vertices,
                p_cut_mesh_face_indices,
                p_cut_mesh_face_sizes,
                num_cut_mesh_vertices,
                num_cut_mesh_faces,
                if cut_mesh_perturbation_count == 0 { None } else { Some(&perturbation) },
            ) {
                return Err(MC_INVALID_VALUE); // "invalid cut-mesh arrays"
            }
            let mut perturbation_scalar = cut_hmesh_aabb_diag;
            if dispatch_flags & MC_DISPATCH_ENFORCE_GENERAL_POSITION_ABSOLUTE != 0 {
                perturbation_scalar = 1.0;
            }
            relative_perturbation_constant = perturbation_scalar * GENERAL_POSITION_ENFORCEMENT_CONSTANT;
            if cut_mesh_perturbation_count == 0 {
                // i.e. first time we are invoking kernel intersect function
                cut_hmesh_bvh_aabb_array.clear();
                cut_hmesh_bvh_leafdata_array.clear();
                build_oibvh(&cut_hmesh, &mut cut_hmesh_bvh_aabb_array, &mut cut_hmesh_bvh_leafdata_array, &mut cut_hmesh_face_face_aabb_array, relative_perturbation_constant);
                source_or_cut_hmesh_bvh_rebuilt = true;
            }
        }

        if floating_polygon_was_detected {
            let mut source_hmesh_modified = false;
            let mut cut_hmesh_modified = false;
            if resolve_floating_polygons(
                &mut source_hmesh_modified,
                &mut cut_hmesh_modified,
                &kernel_output.detected_floating_polygons,
                source_hmesh_face_count_prev as i32,
                &mut source_hmesh,
                &mut cut_hmesh,
                &mut source_hmesh_child_to_usermesh_birth_face,
                &mut cut_hmesh_child_to_usermesh_birth_face,
                &mut source_hmesh_new_poly_partition_vertices,
                &mut cut_hmesh_new_poly_partition_vertices,
            )
            .is_err()
            {
                return Err(MC_RESULT_MAX_ENUM); // std::logic_error
            }
            if source_hmesh_modified {
                source_hmesh_bvh_aabb_array.clear();
                source_hmesh_bvh_leafdata_array.clear();
                build_oibvh(&source_hmesh, &mut source_hmesh_bvh_aabb_array, &mut source_hmesh_bvh_leafdata_array, &mut source_hmesh_face_aabb_array, 0.0);
            }
            if cut_hmesh_modified {
                cut_hmesh_bvh_aabb_array.clear();
                cut_hmesh_bvh_leafdata_array.clear();
                build_oibvh(&cut_hmesh, &mut cut_hmesh_bvh_aabb_array, &mut cut_hmesh_bvh_leafdata_array, &mut cut_hmesh_face_face_aabb_array, relative_perturbation_constant);
            }
            source_or_cut_hmesh_bvh_rebuilt = source_hmesh_modified || cut_hmesh_modified;
            kernel_output.detected_floating_polygons.clear();
        }

        context_ptr.dbg_cb(MC_DEBUG_SOURCE_API, MC_DEBUG_TYPE_OTHER, 0, MC_DEBUG_SEVERITY_NOTIFICATION, "Check source-mesh for defects");
        if !check_input_mesh(context_ptr, &source_hmesh) {
            return Err(MC_INVALID_VALUE); // "invalid source-mesh connectivity"
        }
        context_ptr.dbg_cb(MC_DEBUG_SOURCE_API, MC_DEBUG_TYPE_OTHER, 0, MC_DEBUG_SEVERITY_NOTIFICATION, "Check cut-mesh for defects");
        if !check_input_mesh(context_ptr, &cut_hmesh) {
            return Err(MC_INVALID_VALUE); // "invalid cut-mesh connectivity"
        }

        if source_or_cut_hmesh_bvh_rebuilt {
            source_or_cut_hmesh_bvh_rebuilt = false;
            // Evaluate BVHs to find polygon pairs that will be tested for intersection
            context_ptr.dbg_cb(MC_DEBUG_SOURCE_API, MC_DEBUG_TYPE_OTHER, 0, MC_DEBUG_SEVERITY_NOTIFICATION, "Find potentially-intersecting polygons");
            ps_face_to_potentially_intersecting_others.clear();
            intersectOIBVHs(
                &mut ps_face_to_potentially_intersecting_others,
                &source_hmesh_bvh_aabb_array,
                &source_hmesh_bvh_leafdata_array,
                &cut_hmesh_bvh_aabb_array,
                &cut_hmesh_bvh_leafdata_array,
            );
            context_ptr.dbg_cb(
                MC_DEBUG_SOURCE_API,
                MC_DEBUG_TYPE_OTHER,
                0,
                MC_DEBUG_SEVERITY_NOTIFICATION,
                &format!("Polygon-pairs found = {}", ps_face_to_potentially_intersecting_others.len()),
            );
            if ps_face_to_potentially_intersecting_others.is_empty() {
                if general_position_assumption_was_violated && cut_mesh_perturbation_count > 0 {
                    kernel_output.status = status_t::GENERAL_POSITION_VIOLATION;
                    // `continue` goes to the do-while condition
                    if enforce_general_position {
                        continue;
                    }
                    break;
                } else {
                    context_ptr.dbg_cb(MC_DEBUG_SOURCE_API, MC_DEBUG_TYPE_OTHER, 0, MC_DEBUG_SEVERITY_NOTIFICATION, "Mesh BVHs do not overlap.");
                    // return: we are done (mcDispatch succeeds with no connected component)
                    return Ok(preproc_state_t {
                        kernel_output,
                        source_hmesh,
                        cut_hmesh,
                        source_hmesh_child_to_usermesh_birth_face,
                        cut_hmesh_child_to_usermesh_birth_face,
                        source_hmesh_new_poly_partition_vertices,
                        cut_hmesh_new_poly_partition_vertices,
                        source_hmesh_face_count_prev,
                        perturbation,
                        kernel_invocations: kernel_invocation_counter,
                        mesh_bvhs_do_not_overlap: true,
                    });
                }
            }
        }

        source_hmesh_face_count_prev = source_hmesh.number_of_faces() as u32;
        let mut kernel_input = input_t::new(
            &source_hmesh,
            &cut_hmesh,
            &ps_face_to_potentially_intersecting_others,
            &source_hmesh_face_aabb_array,
            &cut_hmesh_face_face_aabb_array,
        );
        kernel_input.verbose = verbose;
        kernel_input.require_looped_cutpaths = require_looped_cutpaths;
        kernel_input.populate_vertex_maps = populate_vertex_maps;
        kernel_input.populate_face_maps = populate_face_maps;
        kernel_input.keep_fragments_below_cutmesh = keep[0];
        kernel_input.keep_fragments_above_cutmesh = keep[1];
        kernel_input.keep_fragments_sealed_outside = keep[2];
        kernel_input.keep_fragments_sealed_inside = keep[3];
        kernel_input.keep_unsealed_fragments = keep[4];
        kernel_input.keep_fragments_partially_cut = keep[5];
        kernel_input.keep_inside_patches = keep[6];
        kernel_input.keep_outside_patches = keep[7];
        kernel_input.keep_srcmesh_seam = keep[8];
        kernel_input.keep_cutmesh_seam = keep[9];
        kernel_input.keep_fragments_sealed_outside_exhaustive = keep[10];
        kernel_input.keep_fragments_sealed_inside_exhaustive = keep[11];
        kernel_input.enforce_general_position = enforce_general_position;
        kernel_input.general_position_enforcement_count = if cut_mesh_perturbation_count > 0 { cut_mesh_perturbation_count - 1 } else { 0 };
        context_ptr.dbg_cb(MC_DEBUG_SOURCE_KERNEL, MC_DEBUG_TYPE_OTHER, 0, MC_DEBUG_SEVERITY_NOTIFICATION, "dispatch kernel");
        if crate::kernel::dispatch(&mut kernel_output, &kernel_input).is_err() {
            // "fatal kernel exception caught", rethrown as std::exception
            return Err(MC_RESULT_MAX_ENUM);
        }
        let go_on = (kernel_output.status == status_t::GENERAL_POSITION_VIOLATION && enforce_general_position) || kernel_output.status == status_t::DETECTED_FLOATING_POLYGON;
        if !go_on {
            break;
        }
    }

    if convert_status(kernel_output.status) != MC_NO_ERROR {
        context_ptr.dbg_cb(
            MC_DEBUG_SOURCE_KERNEL,
            MC_DEBUG_TYPE_ERROR,
            0,
            MC_DEBUG_SEVERITY_HIGH,
            &format!("{} : {}", crate::kernel::to_string_status(kernel_output.status), kernel_output.logger.get_reason_for_failure()),
        );
        return Err(MC_INVALID_OPERATION); // "incomplete kernel execution"
    }
    Ok(preproc_state_t {
        kernel_output,
        source_hmesh,
        cut_hmesh,
        source_hmesh_child_to_usermesh_birth_face,
        cut_hmesh_child_to_usermesh_birth_face,
        source_hmesh_new_poly_partition_vertices,
        cut_hmesh_new_poly_partition_vertices,
        source_hmesh_face_count_prev,
        perturbation,
        kernel_invocations: kernel_invocation_counter + 1,
        mesh_bvhs_do_not_overlap: false,
    })
}

/// frontend.h's `connected_component_t` with the members of its subclasses (`fragment_cc_t`,
/// `patch_cc_t`, `seam_cc_t`, `input_cc_t`) that the data queries read (not the user handle and the
/// query caches, which the query functions return instead)
#[derive(Debug, Clone)]
pub struct connected_component_t {
    /// `McConnectedComponentType`
    pub type_: u32,
    /// fragments: `McFragmentLocation`
    pub fragment_location: crate::mcut::McFragmentLocation,
    /// fragments and patches: `McPatchLocation`
    pub patch_location: crate::mcut::McPatchLocation,
    /// fragments: `McFragmentSealType` (MC_FRAGMENT_SEAL_TYPE_COMPLETE 1, _NONE 4)
    pub src_mesh_seal_type: u32,
    /// seams and inputs: `McSeamOrigin` / `McInputOrigin` (source mesh 1, cut mesh 2)
    pub origin: u32,
    pub kernel_hmesh_data: std::rc::Rc<crate::kernel::output_mesh_info_t>,
    pub internal_sourcemesh_vertex_count: i32,
    pub client_sourcemesh_vertex_count: u32,
    pub internal_sourcemesh_face_count: i32,
    pub client_sourcemesh_face_count: u32,
    pub perturbation_vector: Vec3,
    pub source_hmesh_child_to_usermesh_birth_face: std::rc::Rc<crate::libcxx_hash_table::libcxx_hash_table<fd_t, fd_t>>,
    pub cut_hmesh_child_to_usermesh_birth_face: std::rc::Rc<crate::libcxx_hash_table::libcxx_hash_table<fd_t, fd_t>>,
    pub source_hmesh_new_poly_partition_vertices: std::rc::Rc<crate::libcxx_hash_table::libcxx_hash_table<vd_t, Vec3>>,
    pub cut_hmesh_new_poly_partition_vertices: std::rc::Rc<crate::libcxx_hash_table::libcxx_hash_table<vd_t, Vec3>>,
}

/// preproc.cpp 1720-2254: the cut mesh's face partition maps offset past the source mesh, then the
/// connected components in the context's list, each pushed to its front, so
/// the list `mcGetConnectedComponents` walks is the reverse of this order of creation: the sealed
/// fragments (by fragment location, patch location, order), the unsealed fragments, the inside
/// then outside patches of the default winding, the seamed source and cut meshes (when they have
/// faces), then the cut mesh and the source mesh as input components (with their vertex and face
/// maps when asked)
pub fn store_connected_components(state: &preproc_state_t, dispatch_flags: u32, num_src_mesh_vertices: u32, num_src_mesh_faces: u32) -> Vec<connected_component_t> {
    use crate::kernel::{cm_patch_winding_order_t, output_mesh_data_maps_t, output_mesh_info_t};
    use crate::libcxx_hash_table::libcxx_hash_table;
    use crate::mcut::*;
    if state.mesh_bvhs_do_not_overlap {
        // preproc.cpp 1680, `return; // we are done`: lines 1720-2254 never run
        return Vec::new();
    }
    use std::rc::Rc;
    // "create face partition maps" (1720-1734): the cut mesh's maps offset past the source mesh
    let sv0 = state.source_hmesh.number_of_vertices() as u32;
    let sf0 = state.source_hmesh.number_of_faces() as u32;
    let mut cut_birth_offsetted: libcxx_hash_table<fd_t, fd_t> = libcxx_hash_table::new(|f: &fd_t| f.0 as usize);
    cut_birth_offsetted.reserve(state.cut_hmesh_child_to_usermesh_birth_face.len());
    for (k, v) in state.cut_hmesh_child_to_usermesh_birth_face.items() {
        let offsetted_descr = crate::hmesh::face_descriptor_t(k.0.wrapping_add(sf0));
        *cut_birth_offsetted.entry(&offsetted_descr) = crate::hmesh::face_descriptor_t(v.0.wrapping_add(state.source_hmesh_face_count_prev)); // apply offset
    }
    let mut cut_partition_offsetted: libcxx_hash_table<vd_t, Vec3> = libcxx_hash_table::new(|v: &vd_t| v.0 as usize);
    cut_partition_offsetted.reserve(state.cut_hmesh_new_poly_partition_vertices.len());
    for (k, v) in state.cut_hmesh_new_poly_partition_vertices.items() {
        *cut_partition_offsetted.entry(&vertex_descriptor_t(k.0.wrapping_add(sv0))) = v; // apply offset
    }
    let source_birth = Rc::new(state.source_hmesh_child_to_usermesh_birth_face.clone());
    let cut_birth = Rc::new(cut_birth_offsetted);
    let source_partition = Rc::new(state.source_hmesh_new_poly_partition_vertices.clone());
    let cut_partition = Rc::new(cut_partition_offsetted);
    let populate_vertex_maps = dispatch_flags & MC_DISPATCH_INCLUDE_VERTEX_MAP != 0;
    let populate_face_maps = dispatch_flags & MC_DISPATCH_INCLUDE_FACE_MAP != 0;
    let mut connected_components: std::collections::VecDeque<connected_component_t> = std::collections::VecDeque::new();
    let make = |type_: u32, frag: u32, patch: u32, seal: u32, origin: u32, omi: Rc<output_mesh_info_t>| connected_component_t {
        type_,
        fragment_location: frag,
        patch_location: patch,
        src_mesh_seal_type: seal,
        origin,
        kernel_hmesh_data: omi,
        internal_sourcemesh_vertex_count: state.source_hmesh.number_of_vertices(),
        client_sourcemesh_vertex_count: num_src_mesh_vertices,
        internal_sourcemesh_face_count: state.source_hmesh.number_of_faces(),
        client_sourcemesh_face_count: num_src_mesh_faces,
        perturbation_vector: state.perturbation,
        source_hmesh_child_to_usermesh_birth_face: source_birth.clone(),
        cut_hmesh_child_to_usermesh_birth_face: cut_birth.clone(),
        source_hmesh_new_poly_partition_vertices: source_partition.clone(),
        cut_hmesh_new_poly_partition_vertices: cut_partition.clone(),
    };
    let out = &state.kernel_output;
    // "store sealed-fragment connected components"
    for (frag_loc, by_patch) in out.connected_components.iter() {
        for (patch_loc, v) in by_patch.iter() {
            for omi in v.iter() {
                connected_components.push_front(make(MC_CONNECTED_COMPONENT_TYPE_FRAGMENT, convert_frag_location(*frag_loc), convert_patch_location(*patch_loc), 1 << 0, 0, omi.clone()));
            }
        }
    }
    // "store unsealed connected components"
    for (frag_loc, v) in out.unsealed_cc.iter() {
        for omi in v.iter() {
            connected_components.push_front(make(MC_CONNECTED_COMPONENT_TYPE_FRAGMENT, convert_frag_location(*frag_loc), MC_PATCH_LOCATION_UNDEFINED, 1 << 2, 0, omi.clone()));
        }
    }
    // "store interior patches" / exterior: the default winding (`operator[]`)
    let none: Vec<Rc<output_mesh_info_t>> = Vec::new();
    for omi in out.inside_patches.get(&cm_patch_winding_order_t::DEFAULT).unwrap_or(&none).iter() {
        connected_components.push_front(make(MC_CONNECTED_COMPONENT_TYPE_PATCH, 0, MC_PATCH_LOCATION_INSIDE, 0, 0, omi.clone()));
    }
    for omi in out.outside_patches.get(&cm_patch_winding_order_t::DEFAULT).unwrap_or(&none).iter() {
        connected_components.push_front(make(MC_CONNECTED_COMPONENT_TYPE_PATCH, 0, MC_PATCH_LOCATION_OUTSIDE, 0, 0, omi.clone()));
    }
    // seams
    if let Some(omi) = &out.seamed_src_mesh {
        if omi.mesh.number_of_faces() > 0 {
            connected_components.push_front(make(MC_CONNECTED_COMPONENT_TYPE_SEAM, 0, 0, 0, 1 << 0, omi.clone()));
        }
    }
    if let Some(omi) = &out.seamed_cut_mesh {
        if omi.mesh.number_of_faces() > 0 {
            connected_components.push_front(make(MC_CONNECTED_COMPONENT_TYPE_SEAM, 0, 0, 0, 1 << 1, omi.clone()));
        }
    }
    // the input meshes: the cut mesh (maps offset like the kernel's), then the source mesh
    let input_omi = |mesh: &hmesh_t, voff: u32, foff: u32| {
        let mut data_maps = output_mesh_data_maps_t::default();
        if populate_vertex_maps {
            data_maps.vertex_map = vec![vd_t::default(); mesh.number_of_vertices() as usize];
            let mut i = mesh.vertices_begin(true);
            while i != mesh.vertices_end() {
                let d = i.deref();
                data_maps.vertex_map[d.idx()] = vertex_descriptor_t(d.0 + voff);
                i.inc();
            }
        }
        if populate_face_maps {
            data_maps.face_map = vec![fd_t::default(); mesh.number_of_faces() as usize];
            let mut i = mesh.faces_begin(true);
            while i != mesh.faces_end() {
                let d = i.deref();
                data_maps.face_map[d.idx()] = crate::hmesh::face_descriptor_t(d.0 + foff);
                i.inc();
            }
        }
        // empty seam vertices: an input connected component has no polygon intersection points
        Rc::new(output_mesh_info_t { mesh: Rc::new(mesh.clone()), seam_vertices: Vec::new(), data_maps })
    };
    let sv = state.source_hmesh.number_of_vertices() as u32;
    let sf = state.source_hmesh.number_of_faces() as u32;
    connected_components.push_front(make(MC_CONNECTED_COMPONENT_TYPE_INPUT, 0, 0, 0, 1 << 1, input_omi(&state.cut_hmesh, sv, sf)));
    connected_components.push_front(make(MC_CONNECTED_COMPONENT_TYPE_INPUT, 0, 0, 0, 1 << 0, input_omi(&state.source_hmesh, 0, 0)));
    connected_components.into_iter().collect()
}
