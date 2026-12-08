//! mcut's source/preproc.cpp, as far as ported: the user's arrays into a half-edge mesh and the
//! input mesh check.
//!
//! Every `context_ptr->dbg_cb(...)` here is a no-op in the engine's use: the callback logs only for
//! a context created with `MC_DEBUG` (frontend.h 809), and MeshBoolean.cpp creates its context
//! with flags 0 (MeshBoolean.cpp 656). They are cited, not ported.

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
pub fn client_input_arrays_to_hmesh(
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
    // dbg_cb(API, OTHER, NOTIFICATION, "construct halfedge mesh") (preproc.cpp 35)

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
                atm_result = 1; // dbg_cb(API, ERROR, HIGH, "invalid face-size for face - ...")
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
                    atm_result = 2; // dbg_cb(API, ERROR, HIGH, "vertex index out of range in face - ...")
                }
                stop = true;
                break;
            }
            let descr = vertex_descriptor_t(idx);
            let is_duplicate = face_vertices.contains(&descr);
            if is_duplicate {
                if atm_result == 0 {
                    atm_result = 2; // dbg_cb(API, ERROR, HIGH, "duplicate vertex index in face f...")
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
            // dbg_cb(API, ERROR, HIGH, "invalid face f... (potentially contains non-manifold edge)")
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
pub fn check_input_mesh(m: &hmesh_t) -> bool {
    if m.number_of_vertices() < 3 {
        return false; // dbg_cb(API, ERROR, HIGH, "Invalid vertex count (V=...)")
    }
    if m.number_of_faces() < 1 {
        return false; // dbg_cb(API, ERROR, HIGH, "Invalid face count (F=...)")
    }
    let mut fccmap: Vec<i32> = Vec::new();
    let mut cc_to_vertex_count: Vec<i32> = Vec::new();
    let mut cc_to_face_count: Vec<i32> = Vec::new();
    let n = find_connected_components(&mut fccmap, m, &mut cc_to_vertex_count, &mut cc_to_face_count);
    if n != 1 {
        return false; // dbg_cb(API, ERROR, HIGH, "Detected multiple connected components in mesh (N=...)")
    }
    // check that the vertices of each face are co-planar (only a notification)
    let mut f = m.faces_begin(true);
    while f != m.faces_end() {
        let mut fv_count = 0;
        let _face_is_coplanar = is_coplanar(m, f.deref(), &mut fv_count);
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
