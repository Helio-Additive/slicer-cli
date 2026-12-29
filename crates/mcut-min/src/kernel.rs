//! mcut's source/kernel.cpp and include/mcut/internal/kernel.h: the connected components of a
//! half-edge mesh, the kernel's input and output types, `extract_connected_components`, and the
//! kernel's `dispatch` (kernel.cpp 1558-10696, one function in 33 timed stages) as the methods of
//! [`dispatch_t`], which holds `dispatch`'s locals between the stages, chained by [`dispatch`].

use std::collections::{BTreeMap, VecDeque};
use std::rc::Rc;

use crate::hmesh::{ed_t, fd_t, hd_t, hmesh_t, vd_t, write_off};
use crate::libcxx_hash_table::libcxx_hash_table;
use crate::math::{
    bounding_box_t, compute_point_in_polygon_test, compute_polygon_plane_coefficients, compute_segment_plane_intersection, compute_segment_plane_intersection_type, dot_product,
    intersect_bounding_boxes, normalize, sign, squared_length, sub3, Sign_t, Vec3,
};
use crate::utils::{logger_t, make_pair, pair};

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

/// kernel.cpp 1412-1481, `update_neighouring_ps_iface_m0_edge_list(src_vertex, tgt_vertex, ps,
/// sm_face, cs_face, m0_ivtx_to_intersection_registry_entry, ps_iface_to_m0_edge_list,
/// m0_cutpath_edges)`: each face around `sm_face` or `cs_face` (in that order, with repeats) that
/// is in both vertices' registry faces gets the newest cut-path edge, unless its list holds it
#[allow(clippy::too_many_arguments)]
pub fn update_neighouring_ps_iface_m0_edge_list(
    src_vertex: vd_t,
    tgt_vertex: vd_t,
    ps: &hmesh_t,
    sm_face: fd_t,
    cs_face: fd_t,
    m0_ivtx_to_intersection_registry_entry: &[(ed_t, fd_t)],
    ps_iface_to_m0_edge_list: &mut libcxx_hash_table<fd_t, Vec<ed_t>>,
    m0_cutpath_edges: &[ed_t],
) {
    let ps_vtx_cnt = ps.number_of_vertices();
    let mut neighbouring_ifaces: Vec<fd_t> = Vec::new();
    for neigh_face in [sm_face, cs_face] {
        let faces_around_face = ps.get_faces_around_face(neigh_face, None);
        neighbouring_ifaces.extend_from_slice(&faces_around_face);
    }

    let src_vertex_ipair = &m0_ivtx_to_intersection_registry_entry[(src_vertex.0 as usize).wrapping_sub(ps_vtx_cnt as usize)];
    let src_registry = ps_get_ivtx_registry_entry_faces(ps, src_vertex_ipair);

    let tgt_vertex_ipair = &m0_ivtx_to_intersection_registry_entry[(tgt_vertex.0 as usize).wrapping_sub(ps_vtx_cnt as usize)];
    let tgt_registry = ps_get_ivtx_registry_entry_faces(ps, tgt_vertex_ipair);

    // for each face that is a neighbour to either sm-face or cm-face
    for iface in neighbouring_ifaces.iter().copied() {
        let in_src_reg = src_registry.contains(&iface);
        let in_tgt_reg = tgt_registry.contains(&iface);

        if in_src_reg && in_tgt_reg {
            let mut iface_associated_with_some_edges = true;
            if ps_iface_to_m0_edge_list.get(&iface).is_none() {
                // insert
                ps_iface_to_m0_edge_list.insert(&iface, Vec::new());
                iface_associated_with_some_edges = false;
            }
            let iface_m0_edge_list = ps_iface_to_m0_edge_list.get_mut(&iface).expect("inserted");
            let back = *m0_cutpath_edges.last().expect("a cut-path edge");

            let mut associate_iface_with_edge = true;
            if iface_associated_with_some_edges {
                let edge_already_associated_with_iface = iface_m0_edge_list.contains(&back);
                associate_iface_with_edge = !edge_already_associated_with_iface;
            }

            if associate_iface_with_edge {
                iface_m0_edge_list.push(back);
            }
        }
    }
}

const AT_MISSING: kernel_exception_t = kernel_exception_t("unordered_map::at: key not found");
const AT_RANGE: kernel_exception_t = kernel_exception_t("vector");

/// kernel.cpp 1184-1397, `resolve_intersection_point_descriptor(ps, m0, m1, m0_h, m0_h_tgt,
/// m1_h_tgt, m0_h_is_ox, m0_h_to_ply, ivtx_to_incoming_hlist, m0_sm_ihe_to_flag,
/// m0_ivtx_to_intersection_registry_entry, m0_to_m1_ihe, m0_to_ps_vtx, ps_vtx_cnt, sm_vtx_cnt,
/// sm_face_count, m0_num_cutpath_halfedges)`: the m1 instance of an intersection point for a
/// halfedge into it: the original one when no processed source-mesh halfedge comes into the point
/// across the cut path, the instance of a processed halfedge on the same side, or a new copy of
/// the point. Each `SAFE_ACCESS` (`.at()`) miss is the kernel's exception
#[allow(clippy::too_many_arguments)]
pub fn resolve_intersection_point_descriptor(
    ps: &hmesh_t,
    m0: &hmesh_t,
    m1: &mut hmesh_t,
    m0_h: hd_t,
    m0_h_tgt: vd_t,
    m1_h_tgt: vd_t,
    m0_h_is_ox: bool,
    m0_h_to_ply: &[Vec<i32>],
    ivtx_to_incoming_hlist: &libcxx_hash_table<vd_t, Vec<hd_t>>,
    m0_sm_ihe_to_flag: &libcxx_hash_table<hd_t, bool>,
    m0_ivtx_to_intersection_registry_entry: &[(ed_t, fd_t)],
    m0_to_m1_ihe: &libcxx_hash_table<hd_t, hd_t>,
    m0_to_ps_vtx: &[vd_t],
    ps_vtx_cnt: i32,
    sm_vtx_cnt: i32,
    sm_face_count: i32,
    m0_num_cutpath_halfedges: u32,
) -> Result<vd_t, kernel_exception_t> {
    let mut resolved_inst = m1_h_tgt;
    let incoming = ivtx_to_incoming_hlist.get(&m0_h_tgt).ok_or(AT_MISSING)?;
    let mut halfedges_across_cut_path: Vec<hd_t> = incoming.clone();
    let mut k = 0usize;
    while k < halfedges_across_cut_path.len() {
        let h = halfedges_across_cut_path[k];
        let s = m0.source(h);
        let t = m0.target(h);
        let s_is_ivtx = m0_is_intersection_point(s, ps_vtx_cnt);
        let t_is_ivtx = m0_is_intersection_point(t, ps_vtx_cnt);
        let is_ox_cs_h = !s_is_ivtx && ps_is_cutmesh_vertex(*m0_to_ps_vtx.get(s.idx()).ok_or(AT_RANGE)?, sm_vtx_cnt);
        let is_xo_cs_h = !t_is_ivtx && ps_is_cutmesh_vertex(*m0_to_ps_vtx.get(t.idx()).ok_or(AT_RANGE)?, sm_vtx_cnt);
        let mut is_strictly_cs_h = is_ox_cs_h || is_xo_cs_h; // check if halfedge is used only by a cut-surface polygon
        let is_xx = s_is_ivtx && t_is_ivtx;
        if !is_strictly_cs_h && is_xx {
            let is_boundary_halfedge = m0_is_polygon_boundary_halfedge(h, m0_num_cutpath_halfedges);
            let oh_is_exterior = is_boundary_halfedge; // lays on exterior of ps polygon
            if oh_is_exterior {
                let s_ps_e = m0_ivtx_to_intersection_registry_entry.get((s.0 as usize).wrapping_sub(ps_vtx_cnt as usize)).ok_or(AT_RANGE)?.0;
                let s_ps_h0 = ps.halfedge_of_edge(s_ps_e, 0); // could alternatively use t_ps_e since both he's are part of same edge
                let mut incident_face = ps.face(s_ps_h0);
                if incident_face == hmesh_t::null_face() {
                    let s_ps_h1 = ps.halfedge_of_edge(s_ps_e, 1);
                    incident_face = ps.face(s_ps_h1);
                }
                is_strictly_cs_h = ps_is_cutmesh_face(incident_face, sm_face_count);
            }
        }
        // short-circuit order of the C++ condition
        let remove = is_strictly_cs_h || m0_h_to_ply.get(h.idx()).ok_or(AT_RANGE)?.is_empty() || !*m0_sm_ihe_to_flag.get(&h).ok_or(AT_MISSING)?;
        if remove {
            halfedges_across_cut_path.remove(k);
        } else {
            k += 1; // next
        }
    }

    if halfedges_across_cut_path.is_empty() {
        return Ok(resolved_inst); // return the original descriptor
    }

    let mut halfedges_on_same_side: Vec<hd_t> = Vec::new();
    if m0_h_is_ox {
        let opp = m0.opposite(m0_h);
        if !m0_h_to_ply.get(opp.idx()).ok_or(AT_RANGE)?.is_empty() {
            // was the opposite halfedge used to trace a polygon
            let prv_opp = m0.prev(opp);
            if *m0_sm_ihe_to_flag.get(&prv_opp).ok_or(AT_MISSING)? {
                // is halfedge processed
                halfedges_on_same_side.push(prv_opp);
                let p = halfedges_across_cut_path.iter().position(|x| *x == prv_opp).expect("erase(find): the halfedge is in the list");
                halfedges_across_cut_path.remove(p);
            }
        }
    } else if m0_h_to_ply.get(m0_h.idx()).ok_or(AT_RANGE)?.is_empty() {
        // edge-case when src-mesh is not watertight (e.g. test 21)
        let h = halfedges_across_cut_path[0];
        let h_proc = *m0_to_m1_ihe.get(&h).ok_or(AT_MISSING)?;
        let h_tgt = m1.target(h_proc);
        let p = *m1.vertex(h_tgt);
        // resolved_inst = tgt_copy: the copy is made, but halfedges_on_same_side stays empty, so
        // the final else below makes another copy and overwrites resolved_inst (as the C++ does)
        let _tgt_copy = m1.add_vertex(&p); // make a copy
    } else {
        // then halfedge is either xx or xo (see the conditions with which function is called)
        let nxt = m0.next(m0_h);
        let opp_nxt = m0.opposite(nxt);
        if !m0_h_to_ply.get(opp_nxt.idx()).ok_or(AT_RANGE)?.is_empty() && *m0_sm_ihe_to_flag.get(&opp_nxt).ok_or(AT_MISSING)? {
            let nxt_src = m0_h_tgt; // i.e. m0.source(nxt);
            let nxt_tgt = m0.target(nxt);
            let nxt_src_is_itvx = m0_is_intersection_point(nxt_src, ps_vtx_cnt);
            let nxt_tgt_is_itvx = m0_is_intersection_point(nxt_tgt, ps_vtx_cnt);
            let nxt_is_xx = nxt_src_is_itvx && nxt_tgt_is_itvx;
            let mut on_same_side = true;
            if nxt_is_xx {
                let is_boundary_halfedge = m0_is_polygon_boundary_halfedge(nxt, m0_num_cutpath_halfedges);
                let nxt_is_exterior = is_boundary_halfedge; // lays on exterior of ps polygon
                on_same_side = nxt_is_exterior;
            }
            if on_same_side {
                halfedges_on_same_side.push(opp_nxt);
                let p = halfedges_across_cut_path.iter().position(|x| *x == opp_nxt).expect("erase(find): the halfedge is in the list");
                halfedges_across_cut_path.remove(p);
            }
        }
    }

    if !halfedges_on_same_side.is_empty() {
        // do we already have a halfedge on the [same side] which is tranformed...?
        let ss_h = halfedges_on_same_side[0]; // we can retrieve any one
        let ss_h_proc = *m0_to_m1_ihe.get(&ss_h).ok_or(AT_MISSING)?; // m1 version
        resolved_inst = m1.target(ss_h_proc); // update reference
    } else {
        // do we already have a halfedge on the [other side] which is tranformed...?
        let h = halfedges_across_cut_path[0];
        let h_proc = *m0_to_m1_ihe.get(&h).ok_or(AT_MISSING)?;
        let h_tgt = m1.target(h_proc);
        let vertex = *m1.vertex(h_tgt);
        let tgt_copy = m1.add_vertex(&vertex); // make a copy
        resolved_inst = tgt_copy;
    }
    Ok(resolved_inst)
}

/// kernel.cpp 358-364, `connected_component_info_t`
#[derive(Debug, Clone)]
pub struct connected_component_info_t {
    pub location: sm_frag_location_t,
    pub seam_vertices: Vec<vd_t>,
    pub data_maps: output_mesh_data_maps_t,
}

impl Default for connected_component_info_t {
    fn default() -> Self {
        connected_component_info_t { location: sm_frag_location_t::UNDEFINED, seam_vertices: Vec::new(), data_maps: output_mesh_data_maps_t::default() }
    }
}

/// kernel.cpp 384-1125, `extract_connected_components(scheduler, connected_components, in,
/// traced_polygons_base_offset, mX_traced_polygons, sm_polygons_below_cs, sm_polygons_above_cs,
/// mesh_vertex_to_seam_flag, m1_to_m0_sm_ovtx_colored, m1_to_m0_cm_ovtx_colored,
/// m1_to_m0_face_colored, m0_to_ps_vtx, m0_to_ps_face, ps_to_sm_vtx, ps_to_sm_face, ps_to_cm_vtx,
/// ps_to_cm_face, sm_vtx_cnt, sm_face_count, popuplate_vertex_maps, popuplate_face_maps,
/// keep_fragments_below_cutmesh, keep_fragments_above_cutmesh, keep_fragments_partially_cut)`
/// (threadpool arms, one block each): the traced polygons added to a copy of `in` as faces, its
/// connected components found, each component's vertices copied in face order (with its seam
/// vertices and its location from the below / above polygon lists), the kept components' faces
/// remapped, and each kept component saved (with the vertex and face maps when asked) unless its
/// last saved instance has as many faces. Returns the mesh with the polygons
#[allow(clippy::too_many_arguments)]
pub fn extract_connected_components(
    connected_components: &mut BTreeMap<usize, Vec<(Rc<hmesh_t>, connected_component_info_t)>>,
    in_: &hmesh_t,
    traced_polygons_base_offset: i32,
    m_x_traced_polygons: &[Vec<hd_t>],
    sm_polygons_below_cs: &[i32],
    sm_polygons_above_cs: &[i32],
    mesh_vertex_to_seam_flag: &[bool],
    m1_to_m0_sm_ovtx_colored: &[vd_t],
    m1_to_m0_cm_ovtx_colored: &libcxx_hash_table<vd_t, vd_t>,
    m1_to_m0_face_colored: &libcxx_hash_table<i32, i32>,
    m0_to_ps_vtx: &[vd_t],
    m0_to_ps_face: &libcxx_hash_table<i32, fd_t>,
    ps_to_sm_vtx: &[vd_t],
    ps_to_sm_face: &[fd_t],
    ps_to_cm_vtx: &[vd_t],
    ps_to_cm_face: &[fd_t],
    sm_vtx_cnt: i32,
    sm_face_count: i32,
    popuplate_vertex_maps: bool,
    popuplate_face_maps: bool,
    keep_fragments_below_cutmesh: bool,
    keep_fragments_above_cutmesh: bool,
    keep_fragments_partially_cut: bool,
) -> Result<hmesh_t, kernel_exception_t> {
    const MAP_AT: kernel_exception_t = kernel_exception_t("map::at: key not found");
    // the auxilliary halfedge mesh containing vertices and edges referenced by the traced polygons
    let mut mesh = in_.clone(); // copy
    mesh.reserve_for_additional_elements((m_x_traced_polygons.len() / 2) as u32);

    // "Extract CC: Insert polygons" (fn_compute_inserted_faces over one block, then merge_local_faces)
    let faces_local: Vec<Vec<vd_t>> = m_x_traced_polygons.iter().map(|p| p.iter().map(|h| mesh.target(*h)).collect()).collect();
    for f in faces_local.iter() {
        mesh.add_face(f);
    }

    let mut ccid_to_mesh: BTreeMap<usize, hmesh_t> = BTreeMap::new();
    let mut ccid_to_cs_descriptor: BTreeMap<usize, sm_frag_location_t> = BTreeMap::new();
    let mut ccid_to_mx_to_cc_vertex: BTreeMap<usize, libcxx_hash_table<vd_t, vd_t>> = BTreeMap::new();
    let mut ccid_to_cc_to_mx_vertex: BTreeMap<usize, Vec<vd_t>> = BTreeMap::new();
    let mut cc_to_seam_vertices: BTreeMap<usize, Vec<vd_t>> = BTreeMap::new();
    let mut fccmap: Vec<i32> = Vec::new();

    // "Extract CC: find connected components"
    let mut cc_to_vertex_count: Vec<i32> = Vec::new();
    let mut cc_to_face_count: Vec<i32> = Vec::new();
    find_connected_components(&mut fccmap, &mesh, &mut cc_to_vertex_count, &mut cc_to_face_count);

    // "Extract CC: Map vertices"
    let mut face_iter = mesh.faces_begin(true);
    while face_iter != mesh.faces_end() {
        let fd = face_iter.deref();
        face_iter.inc();
        let face_cc_id = *fccmap.get(fd.idx()).ok_or(AT_RANGE)? as usize; // get connected component of face
        let cc_mesh = ccid_to_mesh.entry(face_cc_id).or_insert_with(hmesh_t::new);
        let mx_to_cc_vertex = ccid_to_mx_to_cc_vertex.entry(face_cc_id).or_insert_with(|| libcxx_hash_table::new(hash_vd));
        let cc_to_mx_vertex = ccid_to_cc_to_mx_vertex.entry(face_cc_id).or_default();
        let cc_seam_vertices = cc_to_seam_vertices.entry(face_cc_id).or_default();

        let cc_is_below_cs = sm_polygons_below_cs.binary_search(&(fd.0 as i32)).is_ok();
        if cc_is_below_cs {
            match ccid_to_cs_descriptor.get_mut(&face_cc_id) {
                None => {
                    ccid_to_cs_descriptor.insert(face_cc_id, sm_frag_location_t::BELOW);
                }
                Some(l) => {
                    if *l == sm_frag_location_t::ABOVE {
                        *l = sm_frag_location_t::UNDEFINED;
                    }
                }
            }
        }
        let cc_is_above_cs = sm_polygons_above_cs.binary_search(&(fd.0 as i32)).is_ok();
        if cc_is_above_cs {
            match ccid_to_cs_descriptor.get_mut(&face_cc_id) {
                None => {
                    ccid_to_cs_descriptor.insert(face_cc_id, sm_frag_location_t::ABOVE);
                }
                Some(l) => {
                    if *l == sm_frag_location_t::BELOW {
                        *l = sm_frag_location_t::UNDEFINED; // polygon classed as both above and below cs
                    }
                }
            }
        }

        let vertices_around_face = mesh.get_vertices_around_face(fd, 0); // order according to "halfedges_on_face" (targets)
        for face_vertex in vertices_around_face.iter().copied() {
            if mx_to_cc_vertex.get(&face_vertex).is_none() {
                let cc_descriptor = cc_mesh.add_vertex(mesh.vertex(face_vertex));
                mx_to_cc_vertex.insert(&face_vertex, cc_descriptor);
                if popuplate_vertex_maps {
                    cc_to_mx_vertex.push(face_vertex);
                }
                let is_seam_vertex = face_vertex.idx() < mesh_vertex_to_seam_flag.len() && mesh_vertex_to_seam_flag[face_vertex.idx()];
                if is_seam_vertex {
                    cc_seam_vertices.push(cc_descriptor);
                }
            }
        }
    }

    let mut ccid_to_keep_flag: BTreeMap<usize, bool> = BTreeMap::new();
    for cc_id in ccid_to_mesh.keys().copied() {
        let fiter = ccid_to_cs_descriptor.get(&cc_id);
        let is_seam = fiter.is_none(); // Seams have no notion of "location"
        let keep = is_seam || {
            let l = *fiter.expect("located");
            (keep_fragments_above_cutmesh && l == sm_frag_location_t::ABOVE)
                || (keep_fragments_below_cutmesh && l == sm_frag_location_t::BELOW)
                || (keep_fragments_partially_cut && l == sm_frag_location_t::UNDEFINED)
        };
        ccid_to_keep_flag.insert(cc_id, keep);
    }

    let mut ccid_to_cc_to_mx_face: BTreeMap<usize, Vec<fd_t>> = BTreeMap::new();
    for cc_id in ccid_to_mesh.keys().copied() {
        let user_wants_cc = *ccid_to_keep_flag.get(&cc_id).ok_or(MAP_AT)?;
        if !user_wants_cc {
            continue;
        }
        ccid_to_cc_to_mx_face.insert(cc_id, Vec::new());
    }

    // "Extract CC: Map faces" (fn_compute_remapped_cc_faces over one block, then merge)
    let mut remapped_faces_local: Vec<Vec<vd_t>> = Vec::new();
    let mut local_remapped_face_to_cc_id: Vec<i32> = Vec::new();
    let mut local_remapped_face_to_mx_face: Vec<fd_t> = Vec::new();
    let mut face_iter = mesh.faces_begin(true);
    while face_iter != mesh.faces_end() {
        let fd = face_iter.deref();
        face_iter.inc();
        let cc_id = fccmap[fd.idx()] as usize; // the connected component which contains the current face
        let user_wants_cc = *ccid_to_keep_flag.get(&cc_id).ok_or(MAP_AT)?;
        if !user_wants_cc {
            continue;
        }
        local_remapped_face_to_cc_id.push(cc_id as i32);
        local_remapped_face_to_mx_face.push(fd);
        let mx_to_cc_vertex = ccid_to_mx_to_cc_vertex.get(&cc_id).ok_or(MAP_AT)?;
        let mut remapped_face: Vec<vd_t> = Vec::new(); // using remapped cc descriptors
        for v in mesh.get_vertices_around_face(fd, 0).iter() {
            remapped_face.push(*mx_to_cc_vertex.get(v).ok_or(AT_MISSING)?);
        }
        remapped_faces_local.push(remapped_face);
    }
    for (idx, remapped_face) in remapped_faces_local.iter().enumerate() {
        let remapped_face_cc_id = *local_remapped_face_to_cc_id.get(idx).ok_or(AT_RANGE)? as u32 as usize;
        let cc_mesh = ccid_to_mesh.get_mut(&remapped_face_cc_id).ok_or(MAP_AT)?;
        cc_mesh.add_face(remapped_face); // insert the face
        if popuplate_face_maps {
            let cc_to_mx_face = ccid_to_cc_to_mx_face.get_mut(&remapped_face_cc_id).ok_or(MAP_AT)?;
            cc_to_mx_face.push(local_remapped_face_to_mx_face[idx]);
        }
    }

    // "Extract CC: save CCs with location properties"
    for (cc_id, cc) in ccid_to_mesh.iter() {
        let cc_id = *cc_id;
        let user_wants_cc = *ccid_to_keep_flag.get(&cc_id).ok_or(MAP_AT)?;
        if !user_wants_cc {
            continue;
        }
        let proceed_to_save_mesh = match connected_components.get(&cc_id) {
            None => true,
            Some(v) => v.last().expect("an instance").0.number_of_faces() != cc.number_of_faces(),
        };
        if proceed_to_save_mesh {
            let mut location = sm_frag_location_t::UNDEFINED;
            if !sm_polygons_below_cs.is_empty() && !sm_polygons_above_cs.is_empty() {
                location = *ccid_to_cs_descriptor.get(&cc_id).ok_or(MAP_AT)?;
            }
            let mut ccinfo = connected_component_info_t { location, ..Default::default() };
            ccinfo.seam_vertices = std::mem::take(cc_to_seam_vertices.get_mut(&cc_id).ok_or(MAP_AT)?);
            let cc_to_mx_vertex = ccid_to_cc_to_mx_vertex.get(&cc_id).ok_or(MAP_AT)?;
            if popuplate_vertex_maps {
                ccinfo.data_maps.vertex_map = vec![vd_t::default(); cc.number_of_vertices() as usize];
                let mut i = cc.vertices_begin(true);
                while i != cc.vertices_end() {
                    let cc_descr = i.deref();
                    i.inc();
                    let mx_descr = *cc_to_mx_vertex.get(cc_descr.idx()).ok_or(AT_RANGE)?;
                    let is_m1_sm_overtex = mx_descr.idx() < m1_to_m0_sm_ovtx_colored.len();
                    let mut m0_descr = hmesh_t::null_vertex(); // NOTE: two cut-mesh "m1" original vertices may map to one "m0" vertex
                    if is_m1_sm_overtex {
                        m0_descr = m1_to_m0_sm_ovtx_colored[mx_descr.idx()];
                    } else if !m1_to_m0_cm_ovtx_colored.is_empty() {
                        // are we in the stitching stage..? (calling with "m1")
                        if let Some(v) = m1_to_m0_cm_ovtx_colored.get(&mx_descr) {
                            m0_descr = *v;
                        }
                    }
                    if m0_descr == hmesh_t::null_vertex() {
                        // if still not found, then we are strictly "mX" polygons is "m0" polygons
                        m0_descr = mx_descr;
                    }
                    let vertex_is_in_input_mesh_or_is_intersection_point = m0_descr != hmesh_t::null_vertex();
                    if vertex_is_in_input_mesh_or_is_intersection_point {
                        let vertex_is_in_input_mesh = (m0_descr.0 as i32) < (m0_to_ps_vtx.len() as i32);
                        let mut input_mesh_descr = hmesh_t::null_vertex(); // i.e. source-mesh or cut-mesh
                        if vertex_is_in_input_mesh {
                            let ps_descr = *m0_to_ps_vtx.get(m0_descr.idx()).ok_or(AT_RANGE)?;
                            let is_cutmesh_vtx = ps_is_cutmesh_vertex(ps_descr, sm_vtx_cnt);
                            if is_cutmesh_vtx {
                                input_mesh_descr = *ps_to_cm_vtx.get(ps_descr.idx()).ok_or(AT_RANGE)?;
                                input_mesh_descr = crate::hmesh::vertex_descriptor_t(input_mesh_descr.0.wrapping_add(sm_vtx_cnt as u32));
                            } else {
                                // source-mesh vertex
                                input_mesh_descr = *ps_to_sm_vtx.get(ps_descr.idx()).ok_or(AT_RANGE)?;
                            }
                        }
                        ccinfo.data_maps.vertex_map[cc_descr.idx()] = input_mesh_descr;
                    }
                }
            }
            if popuplate_face_maps {
                let cc_to_mx_face = ccid_to_cc_to_mx_face.get(&cc_id).ok_or(MAP_AT)?;
                ccinfo.data_maps.face_map = vec![fd_t::default(); cc.number_of_faces() as usize];
                let mut f = cc.faces_begin(true);
                while f != cc.faces_end() {
                    let cc_descr = f.deref();
                    f.inc();
                    let mx_descr = *cc_to_mx_face.get(cc_descr.idx()).ok_or(AT_RANGE)?;
                    let offsetted_mx_descr = traced_polygons_base_offset + mx_descr.0 as i32; // global traced polygon index
                    let m0_descr = if !m1_to_m0_face_colored.is_empty() {
                        // are we calling from during the patch stitching phase..?
                        *m1_to_m0_face_colored.get(&offsetted_mx_descr).ok_or(AT_MISSING)?
                    } else {
                        offsetted_mx_descr
                    };
                    let ps_descr = *m0_to_ps_face.get(&m0_descr).ok_or(AT_MISSING)?; // every traced polygon can be mapped back to an input mesh polygon
                    let from_cutmesh_face = ps_is_cutmesh_face(ps_descr, sm_face_count);
                    let input_mesh_descr = if from_cutmesh_face {
                        let d = *ps_to_cm_face.get(ps_descr.idx()).ok_or(AT_RANGE)?;
                        crate::hmesh::face_descriptor_t(d.0.wrapping_add(sm_face_count as u32))
                    } else {
                        *ps_to_sm_face.get(ps_descr.idx()).ok_or(AT_RANGE)?
                    };
                    ccinfo.data_maps.face_map[cc_descr.idx()] = input_mesh_descr;
                }
            }
            connected_components.entry(cc_id).or_default().push((Rc::new(cc.clone()), ccinfo));
        }
    }
    Ok(mesh)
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
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum cm_patch_location_t {
    INSIDE,
    OUTSIDE,
    UNDEFINED,
}

/// kernel.h 87-91, `sm_frag_location_t`
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum sm_frag_location_t {
    ABOVE,
    BELOW,
    UNDEFINED,
}

/// kernel.h 96-99, `cm_patch_winding_order_t`
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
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

/// libc++'s `std::hash<edge_descriptor_t>` (hmesh.h 616-620): `std::hash<unsigned int>`, the
/// value as `size_t`
/// kernel.cpp 150-178, `dump_mesh(mesh, fbasename)`: the mesh as `<fbasename>.off` in the working
/// directory (the four loops before the write have empty bodies; MCUT_ASSERT is compiled out).
pub fn dump_mesh(mesh: &hmesh_t, fbasename: &str) {
    let name = format!("{fbasename}.off");

    write_off(&name, mesh);
}

pub fn hash_ed(e: &ed_t) -> usize {
    e.0 as usize
}

/// libc++'s `std::hash<face_descriptor_t>` (hmesh.h 632-636)
pub fn hash_fd(f: &fd_t) -> usize {
    f.0 as usize
}

/// libc++'s `std::hash<vertex_descriptor_t>` (hmesh.h 608-612)
pub fn hash_vd(v: &vd_t) -> usize {
    v.0 as usize
}

/// kernel.h 101-105, `floating_polygon_info_t`
#[derive(Debug, Clone, PartialEq)]
pub struct floating_polygon_info_t {
    pub polygon_normal: Vec3,
    pub polygon_normal_largest_component: i32,
    pub polygon_vertices: Vec<Vec3>,
}

impl Default for floating_polygon_info_t {
    fn default() -> Self {
        floating_polygon_info_t { polygon_normal: [0.0; 3], polygon_normal_largest_component: -1, polygon_vertices: Vec::new() }
    }
}

/// kernel.h 107-147, `input_t`: the meshes, the BVH traversal's candidate pairs and the face
/// boxes (USE_OIBVH), and the dispatch options. The engine builds libmcut.a with
/// MCUT_WITH_COMPUTE_HELPER_THREADPOOL; its `scheduler` has no helper thread (MeshBoolean.cpp
/// 655 creates the context with flags 0), so every `parallel_for` of the kernel is one block run
/// by the calling thread (tpool.h 340-458) and the scheduler is not carried here.
#[derive(Debug, Clone)]
pub struct input_t<'a> {
    pub src_mesh: &'a hmesh_t,
    pub cut_mesh: &'a hmesh_t,
    pub ps_face_to_potentially_intersecting_others: &'a BTreeMap<fd_t, Vec<fd_t>>,
    pub source_hmesh_face_aabb_array_ptr: &'a [bounding_box_t],
    pub cut_hmesh_face_aabb_array_ptr: &'a [bounding_box_t],
    pub verbose: bool,
    pub require_looped_cutpaths: bool,
    pub populate_vertex_maps: bool,
    pub populate_face_maps: bool,
    pub enforce_general_position: bool,
    pub general_position_enforcement_count: i32,
    pub keep_srcmesh_seam: bool,
    pub keep_cutmesh_seam: bool,
    pub keep_unsealed_fragments: bool,
    pub keep_inside_patches: bool,
    pub keep_outside_patches: bool,
    pub keep_fragments_below_cutmesh: bool,
    pub keep_fragments_above_cutmesh: bool,
    pub keep_fragments_partially_cut: bool,
    pub keep_fragments_sealed_inside: bool,
    pub keep_fragments_sealed_outside: bool,
    pub keep_fragments_sealed_inside_exhaustive: bool,
    pub keep_fragments_sealed_outside_exhaustive: bool,
}

impl<'a> input_t<'a> {
    /// kernel.h 107-147 with the members' default initialisers (`verbose = true`, the rest false
    /// or 0)
    pub fn new(
        src_mesh: &'a hmesh_t,
        cut_mesh: &'a hmesh_t,
        ps_face_to_potentially_intersecting_others: &'a BTreeMap<fd_t, Vec<fd_t>>,
        source_hmesh_face_aabb_array_ptr: &'a [bounding_box_t],
        cut_hmesh_face_aabb_array_ptr: &'a [bounding_box_t],
    ) -> Self {
        input_t {
            src_mesh,
            cut_mesh,
            ps_face_to_potentially_intersecting_others,
            source_hmesh_face_aabb_array_ptr,
            cut_hmesh_face_aabb_array_ptr,
            verbose: true,
            require_looped_cutpaths: false,
            populate_vertex_maps: false,
            populate_face_maps: false,
            enforce_general_position: false,
            general_position_enforcement_count: 0,
            keep_srcmesh_seam: false,
            keep_cutmesh_seam: false,
            keep_unsealed_fragments: false,
            keep_inside_patches: false,
            keep_outside_patches: false,
            keep_fragments_below_cutmesh: false,
            keep_fragments_above_cutmesh: false,
            keep_fragments_partially_cut: false,
            keep_fragments_sealed_inside: false,
            keep_fragments_sealed_outside: false,
            keep_fragments_sealed_inside_exhaustive: false,
            keep_fragments_sealed_outside_exhaustive: false,
        }
    }
}

/// kernel.h 149-152, `output_mesh_data_maps_t`
#[derive(Debug, Clone, Default)]
pub struct output_mesh_data_maps_t {
    pub vertex_map: Vec<vd_t>,
    pub face_map: Vec<fd_t>,
}

/// kernel.h 154-158, `output_mesh_info_t`
#[derive(Debug, Clone, Default)]
pub struct output_mesh_info_t {
    pub mesh: Rc<hmesh_t>,
    pub seam_vertices: Vec<vd_t>,
    pub data_maps: output_mesh_data_maps_t,
}

/// kernel.h 160-187, `output_t` (`status` is a `std::atomic` in the threadpool build: one
/// thread reads and writes it here)
#[derive(Debug, Clone)]
pub struct output_t {
    pub status: status_t,
    pub logger: logger_t,
    pub connected_components: BTreeMap<sm_frag_location_t, BTreeMap<cm_patch_location_t, Vec<Rc<output_mesh_info_t>>>>,
    pub unsealed_cc: BTreeMap<sm_frag_location_t, Vec<Rc<output_mesh_info_t>>>,
    pub inside_patches: BTreeMap<cm_patch_winding_order_t, Vec<Rc<output_mesh_info_t>>>,
    pub outside_patches: BTreeMap<cm_patch_winding_order_t, Vec<Rc<output_mesh_info_t>>>,
    pub seamed_src_mesh: Option<Rc<output_mesh_info_t>>,
    pub seamed_cut_mesh: Option<Rc<output_mesh_info_t>>,
    pub detected_floating_polygons: BTreeMap<fd_t, Vec<floating_polygon_info_t>>,
}

impl Default for output_t {
    /// kernel.h 160-187 (the non-threadpool initialiser `status = SUCCESS`; the threadpool build
    /// stores SUCCESS at the start of `dispatch`, kernel.cpp 1569-1571)
    fn default() -> Self {
        output_t {
            status: status_t::SUCCESS,
            logger: logger_t::new(),
            connected_components: BTreeMap::new(),
            unsealed_cc: BTreeMap::new(),
            inside_patches: BTreeMap::new(),
            outside_patches: BTreeMap::new(),
            seamed_src_mesh: None,
            seamed_cut_mesh: None,
            detected_floating_polygons: BTreeMap::new(),
        }
    }
}

/// The locals of kernel.cpp's `dispatch(output, input)` (1558-10696) that live from one timed
/// stage to the next, named as there, and the stages as methods in their order. A stage returns
/// false (or `Ok(false)`) where `dispatch` returns, and `Err` where it throws (`SAFE_ACCESS` is
/// `.at()`). Ported and compared with the engine's libmcut.a stage by stage
/// (tests/kernel_dispatch_native_parity.rs, every call's dump equal): every timed stage from the
/// start (1558) to the output (10696). Not ported: the exhaustive-sealing arms of the stitching
/// (10503-10535; preproc never sets those flags, preproc.cpp 1349-1350: `Err`). With
/// `input.verbose` the kernel writes its meshes as `.off` files into the working directory
/// (`dump_mesh` at 1577-1578, 1752, 3236, 3575, 6313, 6363, 7736, 9148, 10678); the engine's
/// context is created without MC_DEBUG, so `input.verbose` is false there.
#[derive(Debug, Clone)]
pub struct dispatch_t<'a> {
    pub input: &'a input_t<'a>,
    pub sm_vtx_cnt: i32,
    pub sm_face_count: i32,
    pub cs_face_count: i32,
    pub cs_vtx_count: i32,
    pub sm_is_watertight: bool,
    pub cm_is_watertight: bool,
    pub ps: hmesh_t,
    pub ps_to_sm_vtx: Vec<vd_t>,
    pub ps_to_sm_face: Vec<fd_t>,
    pub ps_to_cm_vtx: Vec<vd_t>,
    pub ps_to_cm_face: Vec<fd_t>,
    pub ps_vtx_cnt: i32,
    pub m0: hmesh_t,
    pub m0_to_ps_vtx: Vec<vd_t>,
    pub ps_to_m0_vtx: Vec<vd_t>,
    pub ps_edge_face_intersection_pairs: libcxx_hash_table<ed_t, Vec<fd_t>>,
    pub ps_edge_to_bbox: libcxx_hash_table<ed_t, bounding_box_t>,
    pub ps_tested_face_to_plane_normal: libcxx_hash_table<fd_t, Vec3>,
    pub ps_tested_face_to_plane_normal_d_param: libcxx_hash_table<fd_t, f64>,
    pub ps_tested_face_to_plane_normal_max_comp: libcxx_hash_table<fd_t, i32>,
    pub ps_tested_face_to_vertices: libcxx_hash_table<fd_t, Vec<Vec3>>,
    pub m0_ivtx_to_intersection_registry_entry: Vec<(ed_t, fd_t)>,
    pub cm_border_reentrant_ivtx_list: Vec<vd_t>,
    pub ps_intersecting_edges: libcxx_hash_table<ed_t, Vec<vd_t>>,
    pub cutpath_edge_creation_info: BTreeMap<pair<fd_t>, Vec<vd_t>>,
    pub ps_iface_to_ivtx_list: libcxx_hash_table<fd_t, Vec<vd_t>>,
    pub partial_cut_detected: bool,
    pub ps_iface_to_m0_edge_list: libcxx_hash_table<fd_t, Vec<ed_t>>,
    pub m0_cutpath_edges: Vec<ed_t>,
    pub ivtx_to_incoming_hlist: libcxx_hash_table<vd_t, Vec<hd_t>>,
    pub m0_num_cutpath_edges: u32,
    pub m0_num_cutpath_halfedges: u32,
    pub m0_ivtx_to_cutpath_edges: libcxx_hash_table<vd_t, Vec<ed_t>>,
    pub m0_cutpath_sequences: Vec<Vec<ed_t>>,
    pub m0_ivtx_to_cutpath_sequence: libcxx_hash_table<vd_t, i32>,
    pub m0_edge_to_cutpath_sequence: libcxx_hash_table<ed_t, i32>,
    pub num_explicit_cutpath_sequences: i32,
    pub m0_cutpath_sequence_to_properties: BTreeMap<i32, (bool, bool, bool)>,
    pub num_explicit_linear_cutpaths: i32,
    pub num_explicit_circular_cutpaths: i32,
    pub explicit_cutpaths_making_holes: Vec<i32>,
    pub explicit_cutpaths_severing_srcmesh: Vec<i32>,
    pub ps_edge_to_vertices: libcxx_hash_table<ed_t, Vec<(vd_t, Vec3)>>,
    pub ps_edge_to_sorted_descriptors: libcxx_hash_table<ed_t, Vec<vd_t>>,
    pub ps_to_m0_edges: BTreeMap<ed_t, Vec<ed_t>>,
    pub ps_to_m0_non_intersecting_edge: libcxx_hash_table<ed_t, ed_t>,
    pub m0_polygons: Vec<traced_polygon_t>,
    pub m0_sm_cutpath_adjacent_polygons: Vec<i32>,
    pub m0_cm_cutpath_adjacent_polygons: Vec<i32>,
    pub traced_sm_polygon_count: i32,
    pub m0_to_ps_face: libcxx_hash_table<i32, fd_t>,
    pub m0_vertex_to_seam_flag: Vec<bool>,
    pub m0_h_to_ply: Vec<Vec<i32>>,
    pub known_exterior_cm_polygons: libcxx_hash_table<i32, i32>,
    pub sm_polygons_below_cs: Vec<i32>,
    pub sm_polygons_above_cs: Vec<i32>,
    pub m0_sm_ihe_to_flag: libcxx_hash_table<hd_t, bool>,
    pub m1: hmesh_t,
    pub m0_to_m1_vtx: Vec<vd_t>,
    pub m1_to_m0_ovtx: Vec<vd_t>,
    pub m0_to_m1_he: libcxx_hash_table<hd_t, hd_t>,
    pub m0_to_m1_ihe: libcxx_hash_table<hd_t, hd_t>,
    pub m1_ivtx_to_h: libcxx_hash_table<vd_t, Vec<(vd_t, hd_t)>>,
    pub m1_num_vertices_after_srcmesh_partitioning: i32,
    pub m1_polygons: Vec<traced_polygon_t>,
    pub m0_to_m1_face: libcxx_hash_table<i32, i32>,
    pub m1_to_m0_face: libcxx_hash_table<i32, i32>,
    pub m1_vertex_to_seam_flag: Vec<bool>,
    pub patch_discovery_seeds: Vec<(i32, i32)>,
    pub primary_interior_ihalfedge_pool: Vec<(i32, i32)>,
    pub patches: BTreeMap<i32, Vec<i32>>,
    pub m0_cm_poly_to_patch_idx: libcxx_hash_table<i32, i32>,
    pub patch_to_seed_interior_ihalfedge_idx: BTreeMap<i32, i32>,
    pub patch_to_seed_poly_idx: BTreeMap<i32, i32>,
    /// `std::map<char, hmesh_t>`: 'A' a copy of m1, 'B' m1 moved
    pub color_to_m1: BTreeMap<u8, hmesh_t>,
    pub color_to_patch: BTreeMap<u8, Vec<i32>>,
    pub global_cm_poly_stitch_counter: i32,
    pub total_ccw_patch_count: i32,
    pub graph_patch_to_adj_list: libcxx_hash_table<i32, Vec<i32>>,
    pub sm_interior_cs_border_vertices: Vec<vd_t>,
    pub patch_color_label_to_location: BTreeMap<u8, cm_patch_location_t>,
    pub traced_polygon_count: i32,
    pub color_to_cw_patch: BTreeMap<u8, Vec<i32>>,
    pub patch_to_opposite: BTreeMap<i32, i32>,
    pub color_to_m1_polygons: BTreeMap<u8, Vec<traced_polygon_t>>,
    pub color_to_m0_to_m1_he_instances: BTreeMap<u8, libcxx_hash_table<hd_t, BTreeMap<i32, hd_t>>>,
    pub color_to_m0_to_m1_face: BTreeMap<u8, libcxx_hash_table<i32, i32>>,
    pub color_to_m1_to_m0_face: BTreeMap<u8, libcxx_hash_table<i32, i32>>,
    pub colour_to_m1_to_m0_cm_ovtx: BTreeMap<u8, libcxx_hash_table<vd_t, vd_t>>,
    pub color_to_m1_to_m0_sm_ovtx: BTreeMap<u8, Vec<vd_t>>,
    /// the colours whose `color_to_separated_connected_ccsponents` entry stitching inserted
    /// (`operator[]`, an empty map: filled only by the exhaustive arms, not ported)
    pub color_to_separated_connected_ccsponents_keys: Vec<u8>,
}

/// libc++'s `std::hash<halfedge_descriptor_t>` (hmesh.h 624-628)
pub fn hash_hd(h: &hd_t) -> usize {
    h.0 as usize
}

/// kernel.cpp 1483, `traced_polygon_t`
pub type traced_polygon_t = Vec<hd_t>;

/// A C++ exception thrown inside the kernel: `SAFE_ACCESS` is `.at()` (utils.h 94-97), which
/// throws `std::out_of_range` on a missing key; preproc's caller turns it into
/// MC_RESULT_MAX_ENUM (frontend.h 57-77)
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct kernel_exception_t(pub &'static str);

/// libc++'s `std::hash<int>`: the value as `size_t`
pub fn hash_int(k: &i32) -> usize {
    *k as isize as usize
}

/// libc++'s `std::partition` on a vector (`__partition` with bidirectional iterators,
/// <algorithm>): the predicate is called once per element, in this order
fn libcxx_partition<T: Copy, F: FnMut(&T) -> bool>(v: &mut [T], mut pred: F) -> usize {
    let mut first = 0usize;
    let mut last = v.len();
    loop {
        loop {
            if first == last {
                return first;
            }
            if !pred(&v[first]) {
                break;
            }
            first += 1;
        }
        loop {
            last -= 1;
            if first == last {
                return first;
            }
            if pred(&v[last]) {
                break;
            }
        }
        v.swap(first, last);
        first += 1;
    }
}

/// The block result of kernel.cpp 4899-5394's `fn_trace_polygons` (`OutputStorageTypesTuple`)
struct trace_polygons_block_t {
    m0_polygons: Vec<traced_polygon_t>,
    m0_sm_cutpath_adjacent_polygons: Vec<i32>,
    m0_cm_cutpath_adjacent_polygons: Vec<i32>,
    traced_sm_polygon_count: i32,
    m0_to_ps_face: libcxx_hash_table<i32, fd_t>,
}

/// The block result of kernel.cpp 4450-4598's `fn_compute_polygon_boundary_edges`
/// (`OutputStorageTypesTuple`): the edges as local indices (halfedge `2 e` / `2 e + 1`)
struct polygon_boundary_edges_block_t {
    ps_to_m0_non_intersecting_edge: libcxx_hash_table<ed_t, ed_t>,
    ps_iface_to_m0_edge_list: libcxx_hash_table<fd_t, Vec<ed_t>>,
    ivtx_to_incoming_hlist: libcxx_hash_table<vd_t, Vec<hd_t>>,
    edges: Vec<(vd_t, vd_t)>,
}

/// The block result of kernel.cpp 2408-2633's `fn_compute_intersection_points`
/// (`OutputStorageTypesTuple`; an early return gives the empty tuple)
#[derive(Default)]
struct intersection_points_block_t {
    m0_ivtx_to_intersection_registry_entry: Vec<(ed_t, fd_t)>,
    cm_border_reentrant_ivtx_list: Vec<vd_t>,
    ps_intersecting_edges: Option<libcxx_hash_table<ed_t, Vec<vd_t>>>,
    cutpath_edge_creation_info: BTreeMap<pair<fd_t>, Vec<vd_t>>,
    ps_iface_to_ivtx_list: Option<libcxx_hash_table<fd_t, Vec<vd_t>>>,
    partial_cut_detected: bool,
    intersection_points: Vec<Vec3>,
}

/// `std::lower_bound` on a sorted list of descriptors
fn lower_bound_fd(v: &[fd_t], x: fd_t) -> usize {
    v.partition_point(|e| *e < x)
}

impl<'a> dispatch_t<'a> {
    /// kernel.cpp 1558-1584: `lmsg()` (the engine's libmcut.a is built without
    /// LICENSE_PURCHASED, so every call prints its note on stdout, kernel.cpp 39-43), the
    /// logger reset, the status stored as SUCCESS, and the element counts
    pub fn new(output: &mut output_t, input: &'a input_t<'a>) -> Self {
        println!("NOTE: MCUT is copyrighted and may not be sold or included in commercial products without a license.");
        let lg = &mut output.logger;
        lg.reset();
        lg.set_verbose(input.verbose);
        output.status = status_t::SUCCESS;
        let sm = input.src_mesh;
        let cs = input.cut_mesh;

        if input.verbose {
            dump_mesh(sm, "src-mesh");
            dump_mesh(cs, "cut-mesh");
        }

        dispatch_t {
            input,
            sm_vtx_cnt: sm.number_of_vertices(),
            sm_face_count: sm.number_of_faces(),
            cs_face_count: cs.number_of_faces(),
            cs_vtx_count: cs.number_of_vertices(),
            sm_is_watertight: false,
            cm_is_watertight: false,
            ps: hmesh_t::new(),
            ps_to_sm_vtx: Vec::new(),
            ps_to_sm_face: Vec::new(),
            ps_to_cm_vtx: Vec::new(),
            ps_to_cm_face: Vec::new(),
            ps_vtx_cnt: 0,
            m0: hmesh_t::new(),
            m0_to_ps_vtx: Vec::new(),
            ps_to_m0_vtx: Vec::new(),
            ps_edge_face_intersection_pairs: libcxx_hash_table::new(hash_ed),
            ps_edge_to_bbox: libcxx_hash_table::new(hash_ed),
            ps_tested_face_to_plane_normal: libcxx_hash_table::new(hash_fd),
            ps_tested_face_to_plane_normal_d_param: libcxx_hash_table::new(hash_fd),
            ps_tested_face_to_plane_normal_max_comp: libcxx_hash_table::new(hash_fd),
            ps_tested_face_to_vertices: libcxx_hash_table::new(hash_fd),
            m0_ivtx_to_intersection_registry_entry: Vec::new(),
            cm_border_reentrant_ivtx_list: Vec::new(),
            ps_intersecting_edges: libcxx_hash_table::new(hash_ed),
            cutpath_edge_creation_info: BTreeMap::new(),
            ps_iface_to_ivtx_list: libcxx_hash_table::new(hash_fd),
            partial_cut_detected: false,
            ps_iface_to_m0_edge_list: libcxx_hash_table::new(hash_fd),
            m0_cutpath_edges: Vec::new(),
            ivtx_to_incoming_hlist: libcxx_hash_table::new(hash_vd),
            m0_num_cutpath_edges: 0,
            m0_num_cutpath_halfedges: 0,
            m0_ivtx_to_cutpath_edges: libcxx_hash_table::new(hash_vd),
            m0_cutpath_sequences: Vec::new(),
            m0_ivtx_to_cutpath_sequence: libcxx_hash_table::new(hash_vd),
            m0_edge_to_cutpath_sequence: libcxx_hash_table::new(hash_ed),
            num_explicit_cutpath_sequences: 0,
            m0_cutpath_sequence_to_properties: BTreeMap::new(),
            num_explicit_linear_cutpaths: 0,
            num_explicit_circular_cutpaths: 0,
            explicit_cutpaths_making_holes: Vec::new(),
            explicit_cutpaths_severing_srcmesh: Vec::new(),
            ps_edge_to_vertices: libcxx_hash_table::new(hash_ed),
            ps_edge_to_sorted_descriptors: libcxx_hash_table::new(hash_ed),
            ps_to_m0_edges: BTreeMap::new(),
            ps_to_m0_non_intersecting_edge: libcxx_hash_table::new(hash_ed),
            m0_polygons: Vec::new(),
            m0_sm_cutpath_adjacent_polygons: Vec::new(),
            m0_cm_cutpath_adjacent_polygons: Vec::new(),
            traced_sm_polygon_count: 0,
            m0_to_ps_face: libcxx_hash_table::new(hash_int),
            m0_vertex_to_seam_flag: Vec::new(),
            m0_h_to_ply: Vec::new(),
            known_exterior_cm_polygons: libcxx_hash_table::new(hash_int),
            sm_polygons_below_cs: Vec::new(),
            sm_polygons_above_cs: Vec::new(),
            m0_sm_ihe_to_flag: libcxx_hash_table::new(hash_hd),
            m1: hmesh_t::new(),
            m0_to_m1_vtx: Vec::new(),
            m1_to_m0_ovtx: Vec::new(),
            m0_to_m1_he: libcxx_hash_table::new(hash_hd),
            m0_to_m1_ihe: libcxx_hash_table::new(hash_hd),
            m1_ivtx_to_h: libcxx_hash_table::new(hash_vd),
            m1_num_vertices_after_srcmesh_partitioning: 0,
            m1_polygons: Vec::new(),
            m0_to_m1_face: libcxx_hash_table::new(hash_int),
            m1_to_m0_face: libcxx_hash_table::new(hash_int),
            m1_vertex_to_seam_flag: Vec::new(),
            patch_discovery_seeds: Vec::new(),
            primary_interior_ihalfedge_pool: Vec::new(),
            patches: BTreeMap::new(),
            m0_cm_poly_to_patch_idx: libcxx_hash_table::new(hash_int),
            patch_to_seed_interior_ihalfedge_idx: BTreeMap::new(),
            patch_to_seed_poly_idx: BTreeMap::new(),
            color_to_m1: BTreeMap::new(),
            color_to_patch: BTreeMap::new(),
            global_cm_poly_stitch_counter: 0,
            total_ccw_patch_count: 0,
            graph_patch_to_adj_list: libcxx_hash_table::new(hash_int),
            sm_interior_cs_border_vertices: Vec::new(),
            patch_color_label_to_location: BTreeMap::new(),
            traced_polygon_count: 0,
            color_to_cw_patch: BTreeMap::new(),
            patch_to_opposite: BTreeMap::new(),
            color_to_m1_polygons: BTreeMap::new(),
            color_to_m0_to_m1_he_instances: BTreeMap::new(),
            color_to_m0_to_m1_face: BTreeMap::new(),
            color_to_m1_to_m0_face: BTreeMap::new(),
            colour_to_m1_to_m0_cm_ovtx: BTreeMap::new(),
            color_to_m1_to_m0_sm_ovtx: BTreeMap::new(),
            color_to_separated_connected_ccsponents_keys: Vec::new(),
        }
    }

    /// kernel.cpp 1586-1602: "Check source mesh is closed", "Check cut mesh is closed"
    pub fn check_meshes_closed(&mut self) {
        self.sm_is_watertight = mesh_is_closed(self.input.src_mesh);
        self.cm_is_watertight = mesh_is_closed(self.input.cut_mesh);
    }

    /// kernel.cpp 1604-1757: "Create ps", the polygon soup: a copy of the source mesh with the
    /// cut mesh's vertices and faces added (the cut mesh's vertex indices offset by the source
    /// mesh's vertex count; the threadpool arm's one block collects every face's vertices first
    /// and then adds the faces in order), with the maps from ps to each input mesh
    pub fn create_ps(&mut self) {
        let sm = self.input.src_mesh;
        let cs = self.input.cut_mesh;
        let sm_vtx_cnt = self.sm_vtx_cnt;
        self.ps = sm.clone(); // copy
        self.ps.reserve_for_additional_elements(cs.number_of_vertices() as u32); // hint

        self.ps_to_sm_vtx = vec![vd_t::default(); sm_vtx_cnt as usize + cs.number_of_vertices() as usize];
        {
            let mut v = sm.vertices_begin(true);
            while v != sm.vertices_end() {
                let d = v.deref();
                self.ps_to_sm_vtx[d.idx()] = d;
                v.inc();
            }
        }
        self.ps_to_sm_face = vec![fd_t::default(); sm.number_of_faces() as usize + cs.number_of_faces() as usize];
        {
            let mut f = sm.faces_begin(true);
            while f != sm.faces_end() {
                let d = f.deref();
                self.ps_to_sm_face[d.idx()] = d;
                f.inc();
            }
        }
        self.ps_to_cm_vtx = vec![vd_t::default(); sm_vtx_cnt as usize + cs.number_of_vertices() as usize];

        // merge cm vertices
        {
            let mut i = cs.vertices_begin(true);
            while i != cs.vertices_end() {
                let v = self.ps.add_vertex(cs.vertex(i.deref()));
                self.ps_to_cm_vtx[v.idx()] = i.deref();
                i.inc();
            }
        }

        self.ps_to_cm_face = vec![fd_t::default(); self.sm_face_count as usize + self.cs_face_count as usize];

        // merge cm faces (fn_remap_ps_faces over one block, then add_faces(master_thread_res))
        let mut result: Vec<(fd_t, Vec<vd_t>)> = Vec::new();
        {
            let mut i = cs.faces_begin(true);
            while i != cs.faces_end() {
                let mut remapped_face_vertices = Vec::new();
                cs.get_vertices_around_face_into(&mut remapped_face_vertices, i.deref(), sm_vtx_cnt as u32);
                result.push((i.deref(), remapped_face_vertices));
                i.inc();
            }
        }
        for p in &result {
            let f = self.ps.add_face(&p.1);
            self.ps_to_cm_face[f.idx()] = p.0;
        }

        if self.input.verbose {
            dump_mesh(&self.ps, "polygon-soup");
        }

        self.ps_vtx_cnt = self.ps.number_of_vertices();
    }

    /// kernel.cpp 1764-1788: "Create m0", the auxiliary mesh with ps's vertices
    pub fn create_m0(&mut self) {
        self.m0 = hmesh_t::new();
        self.m0_to_ps_vtx = Vec::new();
        self.ps_to_m0_vtx = vec![vd_t::default(); self.sm_vtx_cnt as usize + self.input.cut_mesh.number_of_vertices() as usize];
        let ps = &self.ps;
        let mut i = ps.vertices_begin(true);
        while i != ps.vertices_end() {
            let v = self.m0.add_vertex(ps.vertex(i.deref()));
            self.m0_to_ps_vtx.push(i.deref());
            self.ps_to_m0_vtx[i.deref().idx()] = v;
            i.inc();
        }
    }

    /// kernel.cpp 1790-1998: "Prepare edge-to-face pairs", the threadpool arm
    /// (`fn_compute_ps_edge_to_faces_map` over the one block; its map is moved into
    /// `ps_edge_face_intersection_pairs`, keeping its order): each edge of a candidate face gets
    /// the sorted union of the candidate partner lists of the faces it borders
    pub fn prepare_edge_to_face_pairs(&mut self) {
        let ps = &self.ps;
        let mut local: libcxx_hash_table<ed_t, Vec<fd_t>> = libcxx_hash_table::new(hash_ed);
        for (intersecting_edge_face, others) in self.input.ps_face_to_potentially_intersecting_others.iter() {
            let halfedges = ps.get_halfedges_around_face(*intersecting_edge_face);
            for h in halfedges.iter() {
                let edge = ps.edge(*h);
                let edge_ifaces = local.entry(&edge);
                if edge_ifaces.is_empty() {
                    *edge_ifaces = others.clone();
                    if edge_ifaces.len() > 1 {
                        edge_ifaces.sort(); // alows us to do binary search (std::lower_bound)
                    }
                } else {
                    for iface in others.iter() {
                        let fiter = lower_bound_fd(edge_ifaces, *iface);
                        let exists = fiter != edge_ifaces.len() && edge_ifaces[fiter] == *iface;
                        if !exists {
                            edge_ifaces.insert(fiter, *iface); // insert and maintain sorted order
                        }
                    }
                }
            }
        }
        self.ps_edge_face_intersection_pairs = local;
    }

    /// kernel.cpp 2000-2064: "Build edge bounding boxes", the threadpool arm
    /// (`fn_compute_ps_edge_bbox` over the one block, its map moved into `ps_edge_to_bbox`)
    pub fn build_edge_bounding_boxes(&mut self) {
        let ps = &self.ps;
        let mut local: libcxx_hash_table<ed_t, bounding_box_t> = libcxx_hash_table::new(hash_ed);
        for edge in self.ps_edge_face_intersection_pairs.keys() {
            let v0 = ps.vertex_of_edge(edge, 0);
            let v1 = ps.vertex_of_edge(edge, 1);
            let edge_bbox = local.entry(&edge);
            edge_bbox.expand(ps.vertex(v0));
            edge_bbox.expand(ps.vertex(v1));
        }
        self.ps_edge_to_bbox = local;
    }

    /// kernel.cpp 2066-2175: "Cull redundant edge-face pairs" (threadpool arm, one block): a
    /// partner face whose box does not meet the edge's box is erased from the edge's list; then
    /// the edge boxes are cleared and m0 reserves room for one element per edge
    pub fn cull_redundant_edge_face_pairs(&mut self) {
        let sm_face_count = self.sm_face_count;
        for edge in self.ps_edge_face_intersection_pairs.keys() {
            let edge_bbox = *self.ps_edge_to_bbox.entry(&edge);
            let edge_ifaces = self.ps_edge_face_intersection_pairs.get_mut(&edge).expect("an edge of the map");
            let mut k = 0usize;
            while k < edge_ifaces.len() {
                let f = edge_ifaces[k];
                let is_sm_face = (f.0 as usize) < (sm_face_count as usize);
                let iface_bbox = if is_sm_face {
                    &self.input.source_hmesh_face_aabb_array_ptr[f.idx()]
                } else {
                    &self.input.cut_hmesh_face_aabb_array_ptr[f.idx() - sm_face_count as usize]
                };
                let intersect = intersect_bounding_boxes(&edge_bbox, iface_bbox);
                if !intersect {
                    edge_ifaces.remove(k); // NOTE: "erase" return iterator to next after
                } else {
                    k += 1;
                }
            }
        }
        self.ps_edge_to_bbox.clear();
        self.m0.reserve_for_additional_elements(self.ps_edge_face_intersection_pairs.len() as u32);
    }

    /// kernel.cpp 2177-2345: "Compute intersecting face properties" (threadpool arm, one block:
    /// the block's four maps are copy-assigned into the empty ones by `std::tie(...) =
    /// partial_res`): each candidate face's vertices, plane normal, d parameter and largest
    /// normal component. A face with a zero normal stops the kernel (INVALID_SRC_MESH /
    /// INVALID_CUT_MESH, the face's index in its own mesh; `tmp_local > sm_face_count` as the
    /// pin writes it)
    pub fn compute_intersecting_face_properties(&mut self, output: &mut output_t) -> bool {
        let ps = &self.ps;
        let mut normal_local: libcxx_hash_table<fd_t, Vec3> = libcxx_hash_table::new(hash_fd);
        let mut d_param_local: libcxx_hash_table<fd_t, f64> = libcxx_hash_table::new(hash_fd);
        let mut max_comp_local: libcxx_hash_table<fd_t, i32> = libcxx_hash_table::new(hash_fd);
        let mut vertices_local: libcxx_hash_table<fd_t, Vec<Vec3>> = libcxx_hash_table::new(hash_fd);
        let mut potentially_intersecting_face_with_zero_area: i32 = -1;
        let mut tested_face_descriptors_tmp: Vec<vd_t> = Vec::new();
        for (tested_face, _) in self.input.ps_face_to_potentially_intersecting_others.iter() {
            ps.get_vertices_around_face_into(&mut tested_face_descriptors_tmp, *tested_face, 0);
            let tested_face_vertices = vertices_local.entry(tested_face); // insert and get reference
            for it in tested_face_descriptors_tmp.iter() {
                tested_face_vertices.push(*ps.vertex(*it));
            }
            let tested_face_vertices = tested_face_vertices.clone();
            let mut tested_face_plane_normal = *normal_local.entry(tested_face);
            let mut tested_face_plane_param_d = *d_param_local.entry(tested_face);
            max_comp_local.entry(tested_face);
            let tested_face_plane_normal_max_comp =
                compute_polygon_plane_coefficients(&mut tested_face_plane_normal, &mut tested_face_plane_param_d, &tested_face_vertices, tested_face_vertices.len() as i32);
            *normal_local.entry(tested_face) = tested_face_plane_normal;
            *d_param_local.entry(tested_face) = tested_face_plane_param_d;
            *max_comp_local.entry(tested_face) = tested_face_plane_normal_max_comp;
            if squared_length(&tested_face_plane_normal) == 0.0 {
                potentially_intersecting_face_with_zero_area = tested_face.0 as i32;
            }
        }
        self.ps_tested_face_to_plane_normal.assign_from(&normal_local);
        self.ps_tested_face_to_plane_normal_d_param.assign_from(&d_param_local);
        self.ps_tested_face_to_plane_normal_max_comp.assign_from(&max_comp_local);
        self.ps_tested_face_to_vertices.assign_from(&vertices_local);

        let tmp_local = potentially_intersecting_face_with_zero_area;
        if tmp_local >= 0 {
            let is_cutmesh_face = tmp_local > self.sm_face_count;
            let msh_name = if is_cutmesh_face { "cut-mesh" } else { "source-mesh" };
            let bad_face_desr = if is_cutmesh_face { tmp_local - self.sm_face_count } else { tmp_local } as u32;
            output.logger.set_reason_for_failure(&format!("face f{} of {} is degenerate (has zero area)", bad_face_desr, msh_name));
            output.status = if is_cutmesh_face { status_t::INVALID_CUT_MESH } else { status_t::INVALID_SRC_MESH };
            return false; // stop there was a runtime error
        }
        true
    }

    /// kernel.cpp 2408-2633, `fn_compute_intersection_points` over the one block: each edge of
    /// the map against each of its partner faces (exact segment-plane classification; an edge
    /// end on the plane inside or on the polygon, or a crossing on the polygon's border, is a
    /// general-position violation and ends the block), and for a crossing inside the polygon the
    /// intersection point, its registry entry, and the edge, cut-path and face lists
    fn fn_compute_intersection_points(&self, output: &mut output_t) -> intersection_points_block_t {
        let ps = &self.ps;
        let input = self.input;
        let sm_face_count = self.sm_face_count;
        let sm_vtx_cnt = self.sm_vtx_cnt;
        let mut ps_intersecting_edges_local: libcxx_hash_table<ed_t, Vec<vd_t>> = libcxx_hash_table::new(hash_ed);
        let mut ps_iface_to_ivtx_list_local: libcxx_hash_table<fd_t, Vec<vd_t>> = libcxx_hash_table::new(hash_fd);
        let mut r = intersection_points_block_t::default();

        let current_status_is_okay = output.status == status_t::SUCCESS;
        if !current_status_is_okay {
            return intersection_points_block_t::default(); // immediately
        }

        for (tested_edge, tested_faces) in self.ps_edge_face_intersection_pairs.items() {
            let tested_edge_h0 = ps.halfedge_of_edge(tested_edge, 0);
            let tested_edge_h1 = ps.halfedge_of_edge(tested_edge, 1);

            let tested_edge_h0_source_descr = ps.source(tested_edge_h0);
            let tested_edge_h0_source_vertex = *ps.vertex(tested_edge_h0_source_descr);
            let tested_edge_h0_target_descr = ps.target(tested_edge_h0);
            let tested_edge_h0_target_vertex = *ps.vertex(tested_edge_h0_target_descr);

            let tested_edge_h0_face = ps.face(tested_edge_h0);
            let tested_edge_h1_face = ps.face(tested_edge_h1);
            let tested_edge_face = if tested_edge_h0_face != hmesh_t::null_face() { tested_edge_h0_face } else { tested_edge_h1_face };
            let tested_edge_belongs_to_cm = ps_is_cutmesh_face(tested_edge_face, sm_face_count);

            for tested_face in tested_faces.iter().copied() {
                let tested_face_vertices = self.ps_tested_face_to_vertices.get(&tested_face).expect("a tested face");
                let tested_face_plane_normal = *self.ps_tested_face_to_plane_normal.get(&tested_face).expect("a tested face");
                let tested_face_plane_param_d = *self.ps_tested_face_to_plane_normal_d_param.get(&tested_face).expect("a tested face");
                let tested_face_plane_normal_max_comp = *self.ps_tested_face_to_plane_normal_max_comp.get(&tested_face).expect("a tested face");

                let mut intersection_point: Vec3 = [0.0, 0.0, 0.0]; // the intersection point to be computed

                let segment_intersection_type = compute_segment_plane_intersection_type(
                    // exact**
                    &tested_edge_h0_source_vertex,
                    &tested_edge_h0_target_vertex,
                    tested_face_vertices,
                    &tested_face_plane_normal,
                    tested_face_plane_normal_max_comp,
                );

                let have_plane_intersection = segment_intersection_type != b'0'; // any intersection !

                if have_plane_intersection {
                    if segment_intersection_type != b'1' {
                        let mut violated_gp = false;
                        let mut points_touching_plane: Vec<&Vec3> = Vec::new();

                        if segment_intersection_type == b'q' || segment_intersection_type == b'r' {
                            points_touching_plane.push(if segment_intersection_type == b'q' { &tested_edge_h0_source_vertex } else { &tested_edge_h0_target_vertex });
                        } else {
                            points_touching_plane.push(&tested_edge_h0_source_vertex);
                            points_touching_plane.push(&tested_edge_h0_target_vertex);
                        }

                        for point in points_touching_plane.iter() {
                            let result = compute_point_in_polygon_test(point, tested_face_vertices, &tested_face_plane_normal, tested_face_plane_normal_max_comp);
                            if result == b'i' || (result == b'v' || result == b'e') {
                                violated_gp = true;
                                break;
                            }
                        }

                        if violated_gp {
                            let exchanged = output.status == status_t::SUCCESS;
                            if exchanged {
                                output.status = status_t::GENERAL_POSITION_VIOLATION;
                            }
                            if !input.enforce_general_position && exchanged {
                                // std::to_string(char) prints the character's code
                                output
                                    .logger
                                    .set_reason_for_failure(&format!("invalid compute_segment_plane_intersection_type result ('{}')", segment_intersection_type as i8 as i32));
                            }
                            return intersection_points_block_t::default(); // stop immediately and do not complete the current job
                        } else {
                            continue;
                        }
                    }

                    compute_segment_plane_intersection(
                        &mut intersection_point,
                        &tested_face_plane_normal,
                        tested_face_plane_param_d,
                        &tested_edge_h0_source_vertex,
                        &tested_edge_h0_target_vertex,
                    );

                    let in_poly_test_intersection_type = compute_point_in_polygon_test(&intersection_point, tested_face_vertices, &tested_face_plane_normal, tested_face_plane_normal_max_comp);

                    if in_poly_test_intersection_type == b'v' || in_poly_test_intersection_type == b'e' {
                        let exchanged = output.status == status_t::SUCCESS;
                        if exchanged {
                            output.status = status_t::GENERAL_POSITION_VIOLATION;
                        }
                        if !input.enforce_general_position && exchanged {
                            output.logger.set_reason_for_failure(&format!("invalid point-in-polygon test result ('{}')", in_poly_test_intersection_type as i8 as i32));
                        }
                        return intersection_points_block_t::default(); // stop immediately and do not complete the current job
                    }

                    let have_point_in_polygon = in_poly_test_intersection_type == b'i';

                    if have_point_in_polygon {
                        let face_pqr = tested_edge_face;
                        let face_pqs = if tested_edge_face == tested_edge_h0_face { tested_edge_h1_face } else { hmesh_t::null_face() };

                        let new_vertex_descr = crate::hmesh::vertex_descriptor_t(r.intersection_points.len() as u32);
                        r.intersection_points.push(intersection_point); /*m0.add_vertex(intersection_point)*/

                        r.m0_ivtx_to_intersection_registry_entry.push((tested_edge, tested_face));

                        ps_intersecting_edges_local.entry(&tested_edge).push(new_vertex_descr);

                        if tested_edge_belongs_to_cm {
                            r.cutpath_edge_creation_info.entry(make_pair(tested_face, face_pqr)).or_default().push(new_vertex_descr);
                            if face_pqs != hmesh_t::null_face() {
                                r.cutpath_edge_creation_info.entry(make_pair(tested_face, face_pqs)).or_default().push(new_vertex_descr);
                            }
                        } else {
                            r.cutpath_edge_creation_info.entry(make_pair(tested_edge_face, tested_face)).or_default().push(new_vertex_descr);
                            let tested_edge_face_other = if tested_edge_face == tested_edge_h0_face { tested_edge_h1_face } else { tested_edge_h0_face };

                            if tested_edge_face_other != hmesh_t::null_face() {
                                r.cutpath_edge_creation_info.entry(make_pair(tested_edge_face_other, tested_face)).or_default().push(new_vertex_descr);
                            }
                        }

                        if tested_edge_belongs_to_cm {
                            let is_border_reentrant_ivertex = ps.is_border_edge(tested_edge); // ps.is_border(ps.edge(halfedge_pq));

                            if is_border_reentrant_ivertex {
                                r.cm_border_reentrant_ivtx_list.push(new_vertex_descr);
                            }
                        }

                        ps_iface_to_ivtx_list_local.entry(&tested_face).push(new_vertex_descr);
                        if tested_edge_h0_face != hmesh_t::null_face() {
                            ps_iface_to_ivtx_list_local.entry(&tested_edge_h0_face).push(new_vertex_descr);
                        }
                        if tested_edge_h1_face != hmesh_t::null_face() {
                            ps_iface_to_ivtx_list_local.entry(&tested_edge_h1_face).push(new_vertex_descr);
                        }

                        if !r.partial_cut_detected {
                            // keep checking until (locally) true
                            let is_cs_edge = ps_is_cutmesh_vertex(tested_edge_h0_source_descr, sm_vtx_cnt);
                            let is_border = tested_edge_h0_face == hmesh_t::null_face() || tested_edge_h1_face == hmesh_t::null_face();
                            r.partial_cut_detected = is_cs_edge && is_border;
                        }
                    } // if (have_point_in_polygon)
                } // if (have_plane_intersection) {
            }
        }
        r.ps_intersecting_edges = Some(ps_intersecting_edges_local);
        r.ps_iface_to_ivtx_list = Some(ps_iface_to_ivtx_list_local);
        r
    }

    /// kernel.cpp 2347-3206: "Calculate intersection points (edge-to-face)" (threadpool arm, one
    /// block, so no future): the block's result copy-assigned into the stage's containers
    /// (`std::tie(...) = partial_res`), its points added to m0 after ps's vertices, the
    /// descriptors offset by ps's vertex count; a violation ends the kernel, and so does finding
    /// no intersection point (SUCCESS, or GENERAL_POSITION_VIOLATION after a perturbation)
    pub fn calculate_intersection_points(&mut self, output: &mut output_t) -> bool {
        let partial_res = self.fn_compute_intersection_points(output);
        let ps_vtx_cnt = self.ps_vtx_cnt as u32;

        self.m0_ivtx_to_intersection_registry_entry = partial_res.m0_ivtx_to_intersection_registry_entry.clone();
        self.cm_border_reentrant_ivtx_list = partial_res.cm_border_reentrant_ivtx_list.clone();
        match &partial_res.ps_intersecting_edges {
            Some(t) => self.ps_intersecting_edges.assign_from(t),
            None => self.ps_intersecting_edges.assign_from(&libcxx_hash_table::new(hash_ed)),
        }
        self.cutpath_edge_creation_info = partial_res.cutpath_edge_creation_info.clone();
        match &partial_res.ps_iface_to_ivtx_list {
            Some(t) => self.ps_iface_to_ivtx_list.assign_from(t),
            None => self.ps_iface_to_ivtx_list.assign_from(&libcxx_hash_table::new(hash_fd)),
        }
        self.partial_cut_detected = partial_res.partial_cut_detected;
        let intersection_points = partial_res.intersection_points.clone();

        for i in intersection_points.iter() {
            self.m0.add_vertex(i);
        }

        for v in self.cm_border_reentrant_ivtx_list.iter_mut() {
            v.0 = v.0.wrapping_add(ps_vtx_cnt);
        }

        for k in self.ps_intersecting_edges.keys() {
            for j in self.ps_intersecting_edges.get_mut(&k).expect("a key").iter_mut() {
                j.0 = j.0.wrapping_add(ps_vtx_cnt);
            }
        }

        for k in self.ps_iface_to_ivtx_list.keys() {
            for j in self.ps_iface_to_ivtx_list.get_mut(&k).expect("a key").iter_mut() {
                j.0 = j.0.wrapping_add(ps_vtx_cnt);
            }
        }

        for v in self.cutpath_edge_creation_info.values_mut() {
            for j in v.iter_mut() {
                j.0 = j.0.wrapping_add(ps_vtx_cnt);
            }
        }

        // futures.empty(): only the master thread
        let status_is_okay = output.status == status_t::SUCCESS;
        if !status_is_okay {
            return false;
        }

        if self.m0_ivtx_to_intersection_registry_entry.is_empty() {
            output.logger.set_reason_for_failure("no face intersection found");
            if self.input.enforce_general_position && self.input.general_position_enforcement_count > 0 {
                output.status = status_t::GENERAL_POSITION_VIOLATION;
            } else {
                output.status = status_t::SUCCESS;
            }
            return false;
        }
        true
    }
    /// kernel.cpp 3206-3254 (the checks after "Calculate intersection points": a partial cut
    /// ends the kernel with SUCCESS when looped cut paths are required) and 3303-3583: "Create
    /// edges with intersection points": for each pair of intersecting faces in key order, two
    /// intersection points make one cut-path edge (and the faces around both faces that share
    /// both points' registries get it); more points are ordered along their line
    /// (`linear_projection_sort`) and joined where the segment's midpoint is inside exactly two
    /// shared faces
    pub fn create_edges_with_intersection_points(&mut self, output: &mut output_t) -> bool {
        if self.input.verbose {
            dump_mesh(&self.m0, "m0.v"); // containing only vertices (polygon soup vertices and newly computed intersection points)
        }

        if self.partial_cut_detected && self.input.require_looped_cutpaths {
            output.status = status_t::SUCCESS;
            return false;
        }

        let ps = &self.ps;
        let ps_vtx_cnt = self.ps_vtx_cnt;
        for (pr, intersection_test_ivtx_list) in self.cutpath_edge_creation_info.iter() {
            let sm_face = pr.0;
            let cm_face = pr.1;
            let new_ivertices_count = intersection_test_ivtx_list.len() as u32;

            if new_ivertices_count == 2 {
                // one edge
                let first_new_ivertex = intersection_test_ivtx_list[0];
                let second_new_ivertex = *intersection_test_ivtx_list.last().expect("two points");

                let cutpath_edge_exists = self.m0.halfedge(first_new_ivertex, second_new_ivertex, true) != hmesh_t::null_halfedge();

                if !cutpath_edge_exists {
                    let h = self.m0.add_edge(first_new_ivertex, second_new_ivertex);
                    self.m0_cutpath_edges.push(self.m0.edge(h));
                    let back = *self.m0_cutpath_edges.last().expect("pushed");
                    self.ps_iface_to_m0_edge_list.entry(&sm_face).push(back);
                    self.ps_iface_to_m0_edge_list.entry(&cm_face).push(back);

                    update_neighouring_ps_iface_m0_edge_list(
                        first_new_ivertex,
                        second_new_ivertex,
                        ps,
                        sm_face,
                        cm_face,
                        &self.m0_ivtx_to_intersection_registry_entry,
                        &mut self.ps_iface_to_m0_edge_list,
                        &self.m0_cutpath_edges,
                    );

                    self.ivtx_to_incoming_hlist.entry(&second_new_ivertex).push(h);
                    let oh = self.m0.opposite(h);
                    self.ivtx_to_incoming_hlist.entry(&first_new_ivertex).push(oh);
                }
            } else if new_ivertices_count > 2 {
                // create N edges (N >= 1)
                let mut ivertex_coords: Vec<(vd_t, Vec3)> = Vec::new();
                for v in 0..new_ivertices_count as usize {
                    let new_ivertex_descr = intersection_test_ivtx_list[v];
                    ivertex_coords.push((new_ivertex_descr, *self.m0.vertex(new_ivertex_descr)));
                }

                let sorted_descriptors = linear_projection_sort(&ivertex_coords);

                for k in 1..sorted_descriptors.len() {
                    let src_vertex = sorted_descriptors[k - 1];
                    let tgt_vertex = sorted_descriptors[k];
                    let cutpath_edge_exists = self.m0.halfedge(src_vertex, tgt_vertex, true) != hmesh_t::null_halfedge();
                    if !cutpath_edge_exists {
                        let src_vertex_faces = ps_get_ivtx_registry_entry_faces(
                            ps,
                            &self.m0_ivtx_to_intersection_registry_entry[(src_vertex.0 as usize).wrapping_sub(ps_vtx_cnt as usize)],
                        );
                        let tgt_vertex_faces = ps_get_ivtx_registry_entry_faces(
                            ps,
                            &self.m0_ivtx_to_intersection_registry_entry[(tgt_vertex.0 as usize).wrapping_sub(ps_vtx_cnt as usize)],
                        );

                        let shared_faces: Vec<fd_t> = src_vertex_faces.iter().copied().filter(|f| !is_virtual_face(*f) && tgt_vertex_faces.contains(f)).collect();

                        let src_vertex_coords = *self.m0.vertex(src_vertex);
                        let tgt_vertex_coords = *self.m0.vertex(tgt_vertex);
                        // vec3 operator+ then operator* (no product to contract)
                        let midpoint: Vec3 = [
                            (tgt_vertex_coords[0] + src_vertex_coords[0]) * 0.5,
                            (tgt_vertex_coords[1] + src_vertex_coords[1]) * 0.5,
                            (tgt_vertex_coords[2] + src_vertex_coords[2]) * 0.5,
                        ];

                        let mut shared_faces_containing_edge: Vec<i32> = Vec::new();
                        for (idx, shared_face) in shared_faces.iter().enumerate() {
                            let shared_face_plane_normal = self.ps_tested_face_to_plane_normal.get(shared_face).expect("SAFE_ACCESS");
                            let shared_face_normal_max_comp = *self.ps_tested_face_to_plane_normal_max_comp.get(shared_face).expect("SAFE_ACCESS");
                            let shared_face_vertices = self.ps_tested_face_to_vertices.get(shared_face).expect("SAFE_ACCESS");
                            let in_poly_test_intersection_type = compute_point_in_polygon_test(&midpoint, shared_face_vertices, shared_face_plane_normal, shared_face_normal_max_comp);
                            if in_poly_test_intersection_type == b'i' {
                                shared_faces_containing_edge.push(idx as i32);
                            }
                        }

                        if shared_faces_containing_edge.len() == 2 {
                            let h = self.m0.add_edge(src_vertex, tgt_vertex); // insert segment!
                            self.m0_cutpath_edges.push(self.m0.edge(h));
                            let back = *self.m0_cutpath_edges.last().expect("pushed");
                            for i in shared_faces_containing_edge.iter() {
                                let shared_face = shared_faces[*i as usize];
                                self.ps_iface_to_m0_edge_list.entry(&shared_face).push(back);
                            }
                            self.ivtx_to_incoming_hlist.entry(&tgt_vertex).push(h);
                            let oh = self.m0.opposite(h);
                            self.ivtx_to_incoming_hlist.entry(&src_vertex).push(oh);
                        }
                    }
                }
            }
        }

        if self.input.verbose {
            dump_mesh(&self.m0, "m0.v.e"); // containing only vertices & edges
        }

        self.m0_num_cutpath_edges = self.m0_cutpath_edges.len() as u32;
        self.m0_num_cutpath_halfedges = self.m0_num_cutpath_edges * 2;
        true
    }
    /// kernel.cpp 3585-3791: "Find cut-paths": each cut-path edge listed under both its
    /// vertices; then, while an edge is unmapped, a sequence starts at the first unmapped vertex
    /// (libc++ order) with one edge, else at the first unmapped vertex, and follows the edges
    /// until it meets a mapped vertex or an end; the edge list and the edge map are cleared
    pub fn find_cut_paths(&mut self) {
        let m0 = &self.m0;
        for edge in self.m0_cutpath_edges.iter().copied() {
            let vertex0 = m0.vertex_of_edge(edge, 0);
            let vertex1 = m0.vertex_of_edge(edge, 1);
            self.m0_ivtx_to_cutpath_edges.entry(&vertex0).push(edge);
            self.m0_ivtx_to_cutpath_edges.entry(&vertex1).push(edge);
        }

        loop {
            // an iteration will build a cut-path sequence
            let cur_cutpath_sequence_index = self.m0_cutpath_sequences.len() as i32;
            let order = self.m0_ivtx_to_cutpath_edges.keys();
            let mut found = order.iter().copied().find(|v| {
                let is_mapped = self.m0_ivtx_to_cutpath_sequence.get(v).is_some();
                let is_connected_to_one_edge = self.m0_ivtx_to_cutpath_edges.get(v).expect("a key").len() == 1;
                !is_mapped && is_connected_to_one_edge
            });
            if found.is_none() {
                // we could not find any intersection point from above
                found = order.iter().copied().find(|v| self.m0_ivtx_to_cutpath_sequence.get(v).is_none());
            }
            let first_vertex_of_sequence = match found {
                Some(v) => v,
                None => break, // done (found all implicit cut paths)
            };

            self.m0_cutpath_sequences.push(Vec::new());
            let cutpath_edges_connected_to_first_vertex = self.m0_ivtx_to_cutpath_edges.get(&first_vertex_of_sequence).expect("a key").clone();
            let first_edge = *cutpath_edges_connected_to_first_vertex
                .iter()
                .find(|e| self.m0_edge_to_cutpath_sequence.get(e).is_none())
                .expect("an unmapped incident edge");

            let mut next_vertex = first_vertex_of_sequence; // ... initial intersection point
            let mut next_edge = first_edge;
            loop {
                // an iteration will add an edge to the current cut-path sequence
                let current_vertex = next_vertex;
                let current_edge = next_edge;
                self.m0_cutpath_sequences.last_mut().expect("pushed").push(current_edge);
                *self.m0_ivtx_to_cutpath_sequence.entry(&current_vertex) = cur_cutpath_sequence_index;
                *self.m0_edge_to_cutpath_sequence.entry(&current_edge) = cur_cutpath_sequence_index;

                next_edge = hmesh_t::null_edge();

                let current_edge_vertex0 = m0.vertex_of_edge(current_edge, 0);
                let current_edge_vertex1 = m0.vertex_of_edge(current_edge, 1);
                next_vertex = if current_vertex == current_edge_vertex0 { current_edge_vertex1 } else { current_edge_vertex0 };

                let reached_end_of_sequence = self.m0_ivtx_to_cutpath_sequence.get(&next_vertex).is_some();
                if !reached_end_of_sequence {
                    let cutpath_edges_connected_to_next_vertex = self.m0_ivtx_to_cutpath_edges.get(&next_vertex).expect("a cut-path vertex");
                    let current_edge_is_terminal = cutpath_edges_connected_to_next_vertex.len() == 1;
                    if !current_edge_is_terminal {
                        let edge0 = cutpath_edges_connected_to_next_vertex[0];
                        let edge1 = *cutpath_edges_connected_to_next_vertex.last().expect("two edges");
                        let other_edge = if current_edge == edge0 { edge1 } else { edge0 };
                        let other_edge_is_already_mapped = self.m0_edge_to_cutpath_sequence.get(&other_edge).is_some();
                        if !other_edge_is_already_mapped {
                            next_edge = other_edge; // set sext edge
                        } else {
                            *self.m0_ivtx_to_cutpath_sequence.entry(&next_vertex) = cur_cutpath_sequence_index;
                        }
                    } else {
                        *self.m0_ivtx_to_cutpath_sequence.entry(&next_vertex) = cur_cutpath_sequence_index;
                    }
                }
                if next_edge == hmesh_t::null_edge() {
                    break;
                }
            }
            if self.m0_edge_to_cutpath_sequence.len() == self.m0_cutpath_edges.len() {
                break;
            }
        }

        self.m0_cutpath_edges.clear(); // free
        self.m0_edge_to_cutpath_sequence.clear(); // free
        self.num_explicit_cutpath_sequences = self.m0_cutpath_sequences.len() as i32;
    }
    /// kernel.cpp 3792-4008: "Infer cutpath info": the intersection points on a border edge of
    /// ps are terminal; a sequence whose first edge has a terminal vertex is linear, else circular
    /// (a hole); a linear one is a hole when both its terminal points come from cut-mesh faces and
    /// severs the source mesh when both come from source-mesh faces; then the counts and the
    /// lists of holes and severing paths in index order
    pub fn infer_cutpath_info(&mut self) {
        let ps = &self.ps;
        let m0 = &self.m0;
        let ps_vtx_cnt = self.ps_vtx_cnt;
        let sm_face_count = self.sm_face_count;
        // the registry iterator as its index
        let mut m0_cutpath_terminal_vertices: BTreeMap<vd_t, usize> = BTreeMap::new();
        for (k, iter) in self.m0_ivtx_to_intersection_registry_entry.iter().enumerate() {
            let ivtx = crate::hmesh::vertex_descriptor_t((k as u32).wrapping_add(ps_vtx_cnt as u32));
            let edge_of_ivtx_ps_he = iter.0;
            if ps.is_border_edge(edge_of_ivtx_ps_he) {
                m0_cutpath_terminal_vertices.insert(ivtx, k);
            }
        }

        let registry = &self.m0_ivtx_to_intersection_registry_entry;
        let face_of_terminal = |v: vd_t, terminals: &BTreeMap<vd_t, usize>| -> Option<fd_t> {
            let e = registry[*terminals.get(&v)?].0;
            let h0 = ps.halfedge_of_edge(e, 0);
            let mut f = ps.face(h0);
            if f == hmesh_t::null_face() {
                let h1 = ps.opposite(h0);
                f = ps.face(h1);
            }
            Some(f)
        };

        for (cutpath_index, cutpath) in self.m0_cutpath_sequences.iter().enumerate() {
            // cutpath_is_hole = false, cutpath_is_srcmesh_severing = true, then set below
            let cutpath_is_hole;
            let mut cutpath_is_srcmesh_severing = true;

            let first_edge = cutpath[0];
            let first_edge_vertex0 = m0.vertex_of_edge(first_edge, 0);
            let first_edge_vertex1 = m0.vertex_of_edge(first_edge, 1);
            let first_edge_vertex0_is_terminal = m0_cutpath_terminal_vertices.contains_key(&first_edge_vertex0);
            let mut first_edge_is_terminal = first_edge_vertex0_is_terminal;
            if !first_edge_vertex0_is_terminal {
                first_edge_is_terminal = m0_cutpath_terminal_vertices.contains_key(&first_edge_vertex1);
            }
            let cutpath_is_linear = first_edge_is_terminal;
            let cutpath_is_circular = !cutpath_is_linear;

            if cutpath_is_circular {
                cutpath_is_hole = true;
            } else {
                let first_edge_terminal_vertex = if first_edge_vertex0_is_terminal { first_edge_vertex0 } else { first_edge_vertex1 };
                let ps_face_of_first_edge_terminal_vertex_he = face_of_terminal(first_edge_terminal_vertex, &m0_cutpath_terminal_vertices).expect("the first edge's terminal vertex");
                let first_vtx_is_from_src_mesh = !ps_is_cutmesh_face(ps_face_of_first_edge_terminal_vertex_he, sm_face_count);

                let last_edge = *cutpath.last().expect("an edge");
                let last_edge_vertex0 = m0.vertex_of_edge(last_edge, 0);
                let last_edge_vertex1 = m0.vertex_of_edge(last_edge, 1);
                let last_edge_vertex0_is_terminal = m0_cutpath_terminal_vertices.contains_key(&last_edge_vertex0);
                let last_edge_terminal_vertex = if last_edge == first_edge {
                    // sequence has one edge
                    if first_edge_terminal_vertex == last_edge_vertex0 {
                        last_edge_vertex1
                    } else {
                        last_edge_vertex0
                    }
                } else if last_edge_vertex0_is_terminal {
                    last_edge_vertex0
                } else {
                    last_edge_vertex1
                };
                let last_vtx_is_from_src_mesh = match face_of_terminal(last_edge_terminal_vertex, &m0_cutpath_terminal_vertices) {
                    Some(ps_face_of_last_edge_terminal_vertex_he) => !ps_is_cutmesh_face(ps_face_of_last_edge_terminal_vertex_he, sm_face_count),
                    // FIDELITY-NOTE: the pin reads `find_iter->second->first` with
                    // `find_iter == end()` here (kernel.cpp 3947-3949; the MCUT_ASSERT before it is
                    // compiled out): undefined behaviour, a read of the stack beside the map. In
                    // the one case measured against the engine's libmcut (a box of quads cut by a
                    // one-cell sheet, tests/data/debug_messages case 415; no other in about 6,000
                    // sheet cuts) the library goes on as if the vertex came from the source mesh
                    // and returns the same components as the port does with `true`.
                    None => true,
                };

                cutpath_is_hole = !last_vtx_is_from_src_mesh && !first_vtx_is_from_src_mesh;
                cutpath_is_srcmesh_severing = first_vtx_is_from_src_mesh && last_vtx_is_from_src_mesh;
            }
            self.m0_cutpath_sequence_to_properties.insert(cutpath_index as i32, (cutpath_is_linear, cutpath_is_hole, cutpath_is_srcmesh_severing));
        }

        for (explicit_cutpath_index, properties) in self.m0_cutpath_sequence_to_properties.iter() {
            let (is_linear, is_hole, is_srcmesh_severing) = *properties;
            if is_linear {
                self.num_explicit_linear_cutpaths += 1;
            } else {
                self.num_explicit_circular_cutpaths += 1;
            }
            if is_hole {
                self.explicit_cutpaths_making_holes.push(*explicit_cutpath_index);
            }
            if is_srcmesh_severing {
                self.explicit_cutpaths_severing_srcmesh.push(*explicit_cutpath_index);
            }
        }
    }
    /// kernel.cpp 4030-4240: "Detect floating polygons": a circular hole-making cut path whose
    /// intersection points all come from the same face is a floating polygon of that face; its
    /// vertices are walked from the first vertex of a libc++ map of the path's vertices to their
    /// edges, with the face's normal and largest component. Any floating polygon ends the kernel
    /// (DETECTED_FLOATING_POLYGON: the front end partitions the faces); else the properties and
    /// the vertex-to-edges map are cleared
    pub fn detect_floating_polygons(&mut self, output: &mut output_t) -> bool {
        let m0 = &self.m0;
        let ps_vtx_cnt = self.ps_vtx_cnt;
        for cutpath_idx in self.explicit_cutpaths_making_holes.iter().copied() {
            let properties = self.m0_cutpath_sequence_to_properties.get(&cutpath_idx).expect("SAFE_ACCESS");
            let is_linear = properties.0;
            let is_circular = !is_linear;
            if !is_circular {
                continue;
            }
            let cutpath_sequence = &self.m0_cutpath_sequences[cutpath_idx as usize];

            let mut is_floating_polygon = true;
            let mut shared_registry_entry_intersected_face = hmesh_t::null_face();
            let mut vertex_prev = hmesh_t::null_vertex();
            for cp_edge in cutpath_sequence.iter().copied() {
                let mut v = m0.vertex_of_edge(cp_edge, 0);
                if vertex_prev != hmesh_t::null_vertex() && v == vertex_prev {
                    v = m0.vertex_of_edge(cp_edge, 1);
                }
                let entry_face = self.m0_ivtx_to_intersection_registry_entry[(v.0 as usize).wrapping_sub(ps_vtx_cnt as usize)].1;
                if shared_registry_entry_intersected_face == hmesh_t::null_face() {
                    shared_registry_entry_intersected_face = entry_face; // set to initial value
                } else {
                    is_floating_polygon = shared_registry_entry_intersected_face == entry_face;
                }
                if !is_floating_polygon {
                    break;
                }
                vertex_prev = v;
            }

            if is_floating_polygon {
                let mut fpi = floating_polygon_info_t::default();
                fpi.polygon_vertices.clear();

                let mut ivtx_to_cp_edges: libcxx_hash_table<vd_t, Vec<ed_t>> = libcxx_hash_table::new(hash_vd);
                for cp_edge in cutpath_sequence.iter().copied() {
                    let v0 = m0.vertex_of_edge(cp_edge, 0);
                    let v1 = m0.vertex_of_edge(cp_edge, 1);
                    ivtx_to_cp_edges.entry(&v0).push(cp_edge);
                    ivtx_to_cp_edges.entry(&v1).push(cp_edge);
                }

                // cbegin(); None is cend()
                let mut next: Option<vd_t> = ivtx_to_cp_edges.keys().first().copied();
                let mut prev_edge = hmesh_t::null_edge();
                loop {
                    let cur_vertex = next.expect("not cend()");
                    next = None;
                    fpi.polygon_vertices.push(*m0.vertex(cur_vertex)); // save coords
                    if prev_edge == hmesh_t::null_edge() || fpi.polygon_vertices.len() < cutpath_sequence.len() {
                        let evec = ivtx_to_cp_edges.get(&cur_vertex).expect("SAFE_ACCESS");
                        let edge = *evec.iter().find(|e| **e != prev_edge).expect("an edge");
                        let mut next_vertex = m0.vertex_of_edge(edge, 0);
                        if next_vertex == cur_vertex {
                            next_vertex = m0.vertex_of_edge(edge, 1);
                        }
                        prev_edge = edge;
                        next = if ivtx_to_cp_edges.get(&next_vertex).is_some() { Some(next_vertex) } else { None };
                    }
                    if next.is_none() {
                        break;
                    }
                }
                fpi.polygon_normal = *self.ps_tested_face_to_plane_normal.get(&shared_registry_entry_intersected_face).expect("SAFE_ACCESS"); // used for 2d project
                fpi.polygon_normal_largest_component = *self.ps_tested_face_to_plane_normal_max_comp.get(&shared_registry_entry_intersected_face).expect("SAFE_ACCESS");
                output.detected_floating_polygons.entry(shared_registry_entry_intersected_face).or_default().push(fpi);
            }
        }

        if !output.detected_floating_polygons.is_empty() {
            output.status = status_t::DETECTED_FLOATING_POLYGON;
            return false; // abort, so that the front-end can partition ps-faces containing floating polygon
        }

        self.m0_cutpath_sequence_to_properties.clear();
        self.m0_ivtx_to_cutpath_edges.clear(); // free
        true
    }
    /// kernel.cpp 4246-4440: "Create polygon-exterior edges (w/ > 3 vertices)": a ps edge with
    /// more than one intersection point gets its two ends and its points sorted along it
    /// (`linear_projection_sort`) and joined by m0 edges in that order, each listed for the edge's
    /// faces and in the incoming lists of the intersection points
    pub fn create_polygon_exterior_edges_many_vertices(&mut self) {
        let ps = &self.ps;
        for (ps_edge, ivertices) in self.ps_intersecting_edges.items() {
            if ivertices.len() > 1 {
                // intersection points on edge is more than 1 i.e. edge has more than three vertices
                let ps_v0 = ps.vertex_of_edge(ps_edge, 0);
                let ps_v1 = ps.vertex_of_edge(ps_edge, 1);
                let m0_v0 = self.ps_to_m0_vtx[ps_v0.idx()];
                let m0_v1 = self.ps_to_m0_vtx[ps_v1.idx()];
                let mut vertices_on_ps_edge = vec![m0_v0, m0_v1];
                vertices_on_ps_edge.extend_from_slice(&ivertices);
                self.ps_edge_to_vertices.insert(&ps_edge, Vec::new());
                for it in vertices_on_ps_edge.iter().copied() {
                    let vertex_coordinates = *self.m0.vertex(it); // get the coordinates (for sorting)
                    self.ps_edge_to_vertices.get_mut(&ps_edge).expect("SAFE_ACCESS").push((it, vertex_coordinates));
                }
            }
        }

        for (e, incident_vertices) in self.ps_edge_to_vertices.items() {
            *self.ps_edge_to_sorted_descriptors.entry(&e) = linear_projection_sort(&incident_vertices);
        }

        for (ps_edge, coincident_sorted_vertices) in self.ps_edge_to_sorted_descriptors.items() {
            for k in 1..coincident_sorted_vertices.len() {
                let src_vertex = coincident_sorted_vertices[k - 1];
                let tgt_vertex = coincident_sorted_vertices[k];
                let h = self.m0.add_edge(src_vertex, tgt_vertex); // create edge!
                let new_edge = self.m0.edge(h);
                self.ps_to_m0_edges.entry(ps_edge).or_default().push(new_edge);
                if k - 1 == 0 {
                    // first iteration
                    self.ivtx_to_incoming_hlist.entry(&tgt_vertex).push(h);
                } else if k == coincident_sorted_vertices.len() - 1 {
                    // last iterator
                    let oh = self.m0.opposite(h);
                    self.ivtx_to_incoming_hlist.entry(&src_vertex).push(oh);
                } else {
                    self.ivtx_to_incoming_hlist.entry(&tgt_vertex).push(h);
                    let oh = self.m0.opposite(h);
                    self.ivtx_to_incoming_hlist.entry(&src_vertex).push(oh);
                }

                for i in 0..2 {
                    // for each halfedge of edge
                    let ps_edge_h = ps.halfedge_of_edge(ps_edge, i);
                    if ps_edge_h != hmesh_t::null_halfedge() {
                        let f = ps.face(ps_edge_h);
                        if f != hmesh_t::null_face() {
                            // ps_edge could be on the border!
                            self.ps_iface_to_m0_edge_list.entry(&f).push(new_edge);
                        }
                    }
                }
            }
        }
    }

    /// kernel.cpp 4450-4598, `fn_compute_polygon_boundary_edges` over the one block (ps's edges
    /// in order, those of the previous stage skipped): an edge without intersection point is one
    /// m0 edge (listed for its faces that intersect), an edge with one point two edges, in the
    /// local numbering the merge resolves
    fn fn_compute_polygon_boundary_edges(&self) -> polygon_boundary_edges_block_t {
        let ps = &self.ps;
        let ps_vtx_cnt = self.ps_vtx_cnt;
        let mut ps_to_m0_non_intersecting_edge_local: libcxx_hash_table<ed_t, ed_t> = libcxx_hash_table::new(hash_ed);
        let mut ps_iface_to_m0_edge_list_local: libcxx_hash_table<fd_t, Vec<ed_t>> = libcxx_hash_table::new(hash_fd);
        let mut ivtx_to_incoming_hlist_local: libcxx_hash_table<vd_t, Vec<hd_t>> = libcxx_hash_table::new(hash_vd);
        let mut edges_local: Vec<(vd_t, vd_t)> = Vec::new();
        let ed = crate::hmesh::edge_descriptor_t;
        let hd = crate::hmesh::halfedge_descriptor_t;

        let mut iter_ps_edge = ps.edges_begin(true);
        while iter_ps_edge != ps.edges_end() {
            let ps_edge = iter_ps_edge.deref(); // edge handle
            iter_ps_edge.inc();
            if self.ps_edge_to_vertices.get(&ps_edge).is_some() {
                continue; // the case of more than 3 vertices (handled above)
            }
            let ps_v0 = ps.vertex_of_edge(ps_edge, 0);
            let ps_v1 = ps.vertex_of_edge(ps_edge, 1);
            let mut vertices_on_ps_edge = vec![ps_v0, ps_v1];
            if let Some(iv) = self.ps_intersecting_edges.get(&ps_edge) {
                vertices_on_ps_edge.extend_from_slice(iv);
            }

            if vertices_on_ps_edge.len() == 2 {
                edges_local.push((*vertices_on_ps_edge.last().expect("two"), vertices_on_ps_edge[0]));
                let edge = ed((edges_local.len() - 1) as u32);
                *ps_to_m0_non_intersecting_edge_local.entry(&ps_edge) = edge;
                for i in 0..2 {
                    let ps_edge_h = ps.halfedge_of_edge(ps_edge, i);
                    if ps_edge_h != hmesh_t::null_halfedge() {
                        let f = ps.face(ps_edge_h);
                        let is_intersecting_ps_face = f != hmesh_t::null_face() && self.ps_iface_to_m0_edge_list.get(&f).is_some();
                        if is_intersecting_ps_face {
                            ps_iface_to_m0_edge_list_local.entry(&f).push(edge);
                        }
                    }
                }
            } else {
                let first = vertices_on_ps_edge[0];
                let second = vertices_on_ps_edge[1];
                let third = vertices_on_ps_edge[2];
                let m0_h0_edge_local;
                let m0_h1_edge_local;
                if !m0_is_intersection_point(first, ps_vtx_cnt) {
                    // o-->...
                    if m0_is_intersection_point(second, ps_vtx_cnt) {
                        edges_local.push((first, second));
                        m0_h0_edge_local = ed((edges_local.len() - 1) as u32);
                        let h0 = hd(m0_h0_edge_local.0 * 2); // mimmick halfedge descriptor
                        ivtx_to_incoming_hlist_local.entry(&second).push(h0);
                        edges_local.push((second, third));
                        m0_h1_edge_local = ed((edges_local.len() - 1) as u32);
                        let h1 = hd(m0_h1_edge_local.0 * 2);
                        let h1_opp_local = hd(h1.0 + 1);
                        ivtx_to_incoming_hlist_local.entry(&second).push(h1_opp_local);
                    } else {
                        edges_local.push((first, third));
                        m0_h0_edge_local = ed((edges_local.len() - 1) as u32);
                        let h0 = hd(m0_h0_edge_local.0 * 2);
                        ivtx_to_incoming_hlist_local.entry(&third).push(h0);
                        edges_local.push((third, second));
                        m0_h1_edge_local = ed((edges_local.len() - 1) as u32);
                        let h1 = hd(m0_h1_edge_local.0 * 2);
                        let h1_opp_local = hd(h1.0 + 1);
                        ivtx_to_incoming_hlist_local.entry(&third).push(h1_opp_local);
                    }
                } else {
                    edges_local.push((second, first));
                    m0_h0_edge_local = ed((edges_local.len() - 1) as u32);
                    let h0 = hd(m0_h0_edge_local.0 * 2);
                    ivtx_to_incoming_hlist_local.entry(&first).push(h0);
                    edges_local.push((first, third));
                    m0_h1_edge_local = ed((edges_local.len() - 1) as u32);
                    let h1 = hd(m0_h1_edge_local.0 * 2);
                    let h1_opp_local = hd(h1.0 + 1);
                    ivtx_to_incoming_hlist_local.entry(&first).push(h1_opp_local);
                }
                for i in 0..2 {
                    let ps_edge_h = ps.halfedge_of_edge(ps_edge, i);
                    if ps_edge_h != hmesh_t::null_halfedge() {
                        let f = ps.face(ps_edge_h);
                        if f != hmesh_t::null_face() {
                            ps_iface_to_m0_edge_list_local.entry(&f).push(m0_h0_edge_local);
                            ps_iface_to_m0_edge_list_local.entry(&f).push(m0_h1_edge_local);
                        }
                    }
                }
            }
        }
        polygon_boundary_edges_block_t {
            ps_to_m0_non_intersecting_edge: ps_to_m0_non_intersecting_edge_local,
            ps_iface_to_m0_edge_list: ps_iface_to_m0_edge_list_local,
            ivtx_to_incoming_hlist: ivtx_to_incoming_hlist_local,
            edges: edges_local,
        }
    }

    /// kernel.cpp 4442-4863: "Create polygon-exterior edges (2 or 3 vertices)" (threadpool arm,
    /// one block): the block's edges added to m0 in order (`merge_local_m0_edges`, 4643-4690),
    /// then its three maps merged in their libc++ order with the local edges resolved; then
    /// `ps_intersecting_edges` and `ps_edge_to_vertices` are cleared
    pub fn create_polygon_exterior_edges_few_vertices(&mut self) {
        let partial_res = self.fn_compute_polygon_boundary_edges();
        let mut emap: Vec<ed_t> = vec![ed_t::default(); partial_res.edges.len()];
        for (local_edge_idx, it) in partial_res.edges.iter().enumerate() {
            let h = self.m0.add_edge(it.0, it.1);
            emap[local_edge_idx] = self.m0.edge(h);
        }
        // `const std::unordered_map<ed_t, ed_t> ..._MASTER_THREAD_LOCAL = std::get<0>(partial_res)`
        // is a copy (4623): the merge walks the copy's order
        let ps_to_m0_non_intersecting_edge_master_thread_local = libcxx_hash_table::copy_construct(&partial_res.ps_to_m0_non_intersecting_edge);
        for (k, v) in ps_to_m0_non_intersecting_edge_master_thread_local.items() {
            *self.ps_to_m0_non_intersecting_edge.entry(&k) = emap[v.idx()];
        }
        for (k, v) in partial_res.ps_iface_to_m0_edge_list.items() {
            for i in v.iter() {
                self.ps_iface_to_m0_edge_list.entry(&k).push(emap[i.idx()]);
            }
        }
        for (k, v) in partial_res.ivtx_to_incoming_hlist.items() {
            for he_local in v.iter() {
                let he_edge_local = he_local.0 / 2;
                let h = self.m0.halfedge_of_edge(emap[he_edge_local as usize], (he_local.0 % 2) as i32);
                self.ivtx_to_incoming_hlist.entry(&k).push(h);
            }
        }
        self.ps_intersecting_edges.clear();
        self.ps_edge_to_vertices.clear(); // free
    }
    /// the candidate choice of kernel.cpp 5317-5341 and 5379-5390 (the C++ looks up
    /// `current_halfedge` where it names the prime candidate; kept)
    fn choose_prime_candidate(&self, candidates: &[hd_t], mut prime_candidate: hd_t, current_halfedge: hd_t, incident_halfedges: &[hd_t], exterior_halfedge_count: i32) -> hd_t {
        if candidates.len() == 2 {
            let current_pos = incident_halfedges.iter().position(|h| *h == current_halfedge).unwrap_or(incident_halfedges.len());
            let current_halfedge_is_exterior = (current_pos as i64) < exterior_halfedge_count as i64;
            if current_halfedge_is_exterior {
                let prime_pos = incident_halfedges.iter().position(|h| *h == current_halfedge).unwrap_or(incident_halfedges.len());
                let prime_candidate_is_exterior = (prime_pos as i64) < exterior_halfedge_count as i64;
                if prime_candidate_is_exterior {
                    prime_candidate = *candidates.last().expect("two"); // select correct interior halfedge
                }
            } else {
                // interior
                let prime_candidate_is_opposite = self.m0.opposite(current_halfedge) == prime_candidate;
                if prime_candidate_is_opposite {
                    prime_candidate = *candidates.last().expect("two"); // select correct non-opposite halfedge
                }
            }
        }
        prime_candidate
    }

    /// kernel.cpp 4911-5394, `fn_trace_polygons` over the one block (ps's faces in order): a face
    /// without cut-path edges is retraced on m0's edges; an intersecting face's m0 edges are
    /// partitioned into exterior and interior ones (libc++'s `std::partition`), the exterior ones
    /// walked from a first counter-clockwise halfedge, and the child polygons traced over the
    /// exterior halfedges and both halfedges of each interior edge
    fn fn_trace_polygons(&self) -> Result<trace_polygons_block_t, kernel_exception_t> {
        let ps = &self.ps;
        let m0 = &self.m0;
        let ps_vtx_cnt = self.ps_vtx_cnt;
        let sm_face_count = self.sm_face_count;
        let registry = &self.m0_ivtx_to_intersection_registry_entry;
        let reg = |v: vd_t| -> &(ed_t, fd_t) { &registry[(v.0 as usize).wrapping_sub(ps_vtx_cnt as usize)] };

        let num_elems = ps.number_of_faces() as usize;
        let mut m0_polygons_local: Vec<traced_polygon_t> = Vec::new();
        let mut m0_sm_cutpath_adjacent_polygons_local: Vec<i32> = Vec::new();
        let mut m0_cm_cutpath_adjacent_polygons_local: Vec<i32> = Vec::new();
        let mut traced_sm_polygon_count_local: i32 = 0;
        let mut m0_to_ps_face_local: libcxx_hash_table<i32, fd_t> = libcxx_hash_table::new(hash_int);
        m0_to_ps_face_local.reserve(num_elems);

        let mut ps_face_iter = ps.faces_begin(true);
        while ps_face_iter != ps.faces_end() {
            let ps_face = ps_face_iter.deref();
            ps_face_iter.inc();
            let ps_iface_m0_edge_list = self.ps_iface_to_m0_edge_list.get(&ps_face);
            let is_intersecting_ps_face = ps_iface_m0_edge_list.is_some();
            let is_from_cut_mesh = ps_is_cutmesh_face(ps_face, sm_face_count);
            let mut child_polygons: Vec<traced_polygon_t> = Vec::new(); // new polygons traced on current face

            if !is_intersecting_ps_face {
                // non-intersecting face
                let mut retraced_poly: traced_polygon_t = Vec::new();
                let halfedges_around_face = ps.get_halfedges_around_face(ps_face).clone();
                for hbegin in halfedges_around_face.iter().copied() {
                    let ps_h_src = ps.source(hbegin);
                    let ps_h_tgt = ps.target(hbegin);
                    let m0_h_src = *self.ps_to_m0_vtx.get(ps_h_src.idx()).ok_or(kernel_exception_t("vector"))?;
                    let m0_h_tgt = *self.ps_to_m0_vtx.get(ps_h_tgt.idx()).ok_or(kernel_exception_t("vector"))?;
                    let ps_edge = ps.edge(hbegin);
                    let m0_edge = *self.ps_to_m0_non_intersecting_edge.get(&ps_edge).ok_or(kernel_exception_t("unordered_map::at: key not found"))?;
                    let m0_edge_h0 = m0.halfedge_of_edge(m0_edge, 0);
                    let m0_edge_h1 = m0.halfedge_of_edge(m0_edge, 1);
                    if m0.source(m0_edge_h0) == m0_h_src && m0.target(m0_edge_h0) == m0_h_tgt {
                        retraced_poly.push(m0_edge_h0);
                    } else {
                        retraced_poly.push(m0_edge_h1);
                    }
                }
                let poly_idx = (m0_polygons_local.len() + child_polygons.len()) as i32;
                *m0_to_ps_face_local.entry(&poly_idx) = ps_face;
                child_polygons.push(retraced_poly);
            } else {
                let ps_iface_m0_edge_list = ps_iface_m0_edge_list.expect("intersecting");
                // the thread_local vertex lists (ps_coincident_vertices_tmp, coincident_vertices)
                // are filled but not read in this arm; the find of ps_iface_to_ivtx_list is
                // MCUT_ASSERTed only
                let mut incident_edges: Vec<ed_t> = ps_iface_m0_edge_list.clone(); // COPY because "incident_edges" will be modified later
                let mut incident_boundary_edge_count: i32 = 0;
                libcxx_partition(&mut incident_edges, |e| {
                    let v0 = m0.vertex_of_edge(*e, 0);
                    let v1 = m0.vertex_of_edge(*e, 1);
                    let v0_is_ivtx = m0_is_intersection_point(v0, ps_vtx_cnt);
                    let v1_is_ivtx = m0_is_intersection_point(v1, ps_vtx_cnt);
                    let is_ambiguious_boundary_edge_case = v0_is_ivtx && v1_is_ivtx;
                    let mut is_valid_ambiguious_boundary_edge = false;
                    if is_ambiguious_boundary_edge_case {
                        let v0_ps_edge = reg(v0).0;
                        let v1_ps_edge = reg(v1).0;
                        is_valid_ambiguious_boundary_edge = v0_ps_edge == v1_ps_edge;
                    }
                    let is_boundary_edge = !is_ambiguious_boundary_edge_case || is_valid_ambiguious_boundary_edge;
                    if is_boundary_edge {
                        incident_boundary_edge_count += 1; // count
                    }
                    is_boundary_edge
                });
                let nb = incident_boundary_edge_count as usize;

                let mut incident_halfedges: Vec<hd_t> = Vec::new();
                let mut first_boundary_halfedge = hmesh_t::null_halfedge();
                for edge in incident_edges[..nb].iter().copied() {
                    for edge_he_iter in 0..2 {
                        let m0_edge_he = m0.halfedge_of_edge(edge, edge_he_iter);
                        let m0_edge_he_src = m0.source(m0_edge_he);
                        let m0_edge_he_tgt = m0.target(m0_edge_he);
                        let m0_edge_he_src_is_ivertex = m0_is_intersection_point(m0_edge_he_src, ps_vtx_cnt);
                        let m0_edge_he_tgt_is_ivertex = m0_is_intersection_point(m0_edge_he_tgt, ps_vtx_cnt);

                        if !m0_edge_he_src_is_ivertex && !m0_edge_he_tgt_is_ivertex {
                            // o-->o (unmodified original edge)
                            let ps_he_src = *self.m0_to_ps_vtx.get(m0_edge_he_src.idx()).ok_or(kernel_exception_t("vector"))?;
                            let ps_he_tgt = *self.m0_to_ps_vtx.get(m0_edge_he_tgt.idx()).ok_or(kernel_exception_t("vector"))?;
                            let ps_he = ps.halfedge(ps_he_src, ps_he_tgt, false);
                            if ps_he == hmesh_t::null_halfedge() {
                                continue;
                            }
                            if ps.face(ps_he) == ps_face {
                                first_boundary_halfedge = m0_edge_he;
                                break;
                            }
                        } else {
                            // x-->x OR o-->x OR x-->o
                            let is_ox = !m0_edge_he_src_is_ivertex && m0_edge_he_tgt_is_ivertex;
                            if is_ox {
                                let tgt_ps_e = reg(m0_edge_he_tgt).0;
                                let mut tgt_ps_h = ps.halfedge_of_edge(tgt_ps_e, 0);
                                if ps.face(tgt_ps_h) != ps_face {
                                    tgt_ps_h = ps.opposite(tgt_ps_h);
                                }
                                let m0_edge_he_src_as_ps_vertex = *self.m0_to_ps_vtx.get(m0_edge_he_src.idx()).ok_or(kernel_exception_t("vector"))?;
                                if m0_edge_he_src_as_ps_vertex == ps.source(tgt_ps_h) {
                                    // is counter clock-wise halfedge
                                    first_boundary_halfedge = m0_edge_he;
                                    break;
                                }
                            } else {
                                // x-->x OR x-->o
                                let is_xx = m0_edge_he_src_is_ivertex && m0_edge_he_tgt_is_ivertex;
                                if is_xx {
                                    // exterior interior-iedge
                                    let src_ps_edge = reg(m0_edge_he_src).0;
                                    let tgt_ps_edge = reg(m0_edge_he_tgt).0;
                                    let is_exterior_ih = src_ps_edge == tgt_ps_edge;
                                    if !is_exterior_ih {
                                        continue; // interior ihalfedges cannot be used as the first exterior ihalfedge
                                    }
                                    let mut ps_halfedge_of_face = ps.halfedge_of_edge(tgt_ps_edge, 0); // tgt_ps_h;
                                    if ps.face(ps_halfedge_of_face) != ps_face {
                                        ps_halfedge_of_face = ps.opposite(ps_halfedge_of_face);
                                    }
                                    let incident_ps_edge = ps.edge(ps_halfedge_of_face);
                                    let sorted_m0_edges = self.ps_to_m0_edges.get(&incident_ps_edge).expect("MCUT_ASSERT: a polygon-exterior interior ihalfedge");
                                    let mut halfedge_sequence: Vec<hd_t> = Vec::new();
                                    let first_e = sorted_m0_edges[0];
                                    let mut first_he = m0.halfedge_of_edge(first_e, 0);
                                    let mut first_he_src = m0.source(first_he);
                                    if m0_is_intersection_point(first_he_src, ps_vtx_cnt) {
                                        first_he = m0.halfedge_of_edge(first_e, 1);
                                        first_he_src = m0.source(first_he);
                                    }
                                    halfedge_sequence.push(first_he);
                                    for e in sorted_m0_edges[1..].iter().copied() {
                                        let h0 = m0.halfedge_of_edge(e, 0);
                                        if m0.source(h0) == m0.target(*halfedge_sequence.last().expect("one")) {
                                            halfedge_sequence.push(h0);
                                        } else {
                                            let h1 = m0.halfedge_of_edge(e, 1);
                                            halfedge_sequence.push(h1);
                                        }
                                    }
                                    let first_he_src_as_ps_vertex = *self.m0_to_ps_vtx.get(first_he_src.idx()).ok_or(kernel_exception_t("vector"))?; // first he of sequence
                                    if first_he_src_as_ps_vertex != ps.source(ps_halfedge_of_face) {
                                        for he in halfedge_sequence.iter_mut() {
                                            *he = m0.opposite(*he);
                                        } // flip seq
                                    }
                                    let matching_he = *halfedge_sequence
                                        .iter()
                                        .find(|he| m0.source(**he) == m0_edge_he_src && m0.target(**he) == m0_edge_he_tgt)
                                        .expect("MCUT_ASSERT: a matching halfedge");
                                    first_boundary_halfedge = matching_he;
                                    break;
                                }
                            }
                        }
                    }
                    if first_boundary_halfedge != hmesh_t::null_halfedge() {
                        break; // done
                    }
                }

                let mut next_exterior_halfedge = first_boundary_halfedge;
                let mut walked_edges: Vec<ed_t> = Vec::new(); // the unordered_map<ed_t, bool>'s keys (only looked up)
                loop {
                    let current_exterior_halfedge = next_exterior_halfedge;
                    incident_halfedges.push(current_exterior_halfedge);
                    let ce = m0.edge(current_exterior_halfedge);
                    if !walked_edges.contains(&ce) {
                        walked_edges.push(ce);
                    }
                    let current_tgt = m0.target(current_exterior_halfedge);
                    next_exterior_halfedge = hmesh_t::null_halfedge(); // reset
                    for edge in incident_edges[..nb].iter().copied() {
                        let edge_walked = walked_edges.contains(&edge);
                        if edge_walked {
                            continue; // skip edge is walked already
                        }
                        let v0 = m0.vertex_of_edge(edge, 0);
                        let v1 = m0.vertex_of_edge(edge, 1);
                        if v0 == current_tgt || v1 == current_tgt {
                            // check if connected to current (i.e. they share one vertex)
                            let v0_is_ivtx = m0_is_intersection_point(v0, ps_vtx_cnt);
                            let v1_is_ivtx = m0_is_intersection_point(v1, ps_vtx_cnt);
                            let is_ambiguious_boundary_edge_case = v0_is_ivtx && v1_is_ivtx;
                            let mut is_valid_ambiguious_boundary_edge = false;
                            if is_ambiguious_boundary_edge_case {
                                let v0_ps_edge = reg(v0).0;
                                let v1_ps_edge = reg(v1).0;
                                is_valid_ambiguious_boundary_edge = v0_ps_edge == v1_ps_edge; // see also above when gathering exterior incident edges
                            }
                            if !is_ambiguious_boundary_edge_case || is_valid_ambiguious_boundary_edge {
                                let h0 = m0.halfedge_of_edge(edge, 0);
                                let h1 = m0.halfedge_of_edge(edge, 1);
                                next_exterior_halfedge = h0;
                                if m0.source(h0) != current_tgt {
                                    // h0 is facing the opposite dir
                                    next_exterior_halfedge = h1;
                                }
                                break; // found
                            }
                        }
                    }
                    if next_exterior_halfedge == hmesh_t::null_halfedge() {
                        break;
                    }
                }

                let exterior_halfedge_count = incident_halfedges.len() as i32;

                for edge in incident_edges[nb..].iter().copied() {
                    // start from polygon interior edges offset
                    let h0 = m0.halfedge_of_edge(edge, 0);
                    let h1 = m0.halfedge_of_edge(edge, 1);
                    incident_halfedges.push(h0);
                    incident_halfedges.push(h1);
                }

                let mut incident_halfedges_to_be_walked: Vec<hd_t> = incident_halfedges.clone(); // copy

                loop {
                    // each iteration traces a child polygon
                    let mut child_polygon: traced_polygon_t = Vec::new();
                    let mut next_halfedge = incident_halfedges_to_be_walked[0];
                    let mut is_valid_polygon = false;
                    loop {
                        // each iteration walks a halfedge to incremetally trace a child polygon
                        let current_halfedge = next_halfedge;
                        child_polygon.push(current_halfedge);
                        let current_halfedge_target = m0.target(current_halfedge);
                        // next_halfedge = null_halfedge() (reset): set below on every path that reads it
                        {
                            let find_iter = incident_halfedges_to_be_walked.iter().position(|h| *h == current_halfedge).expect("MCUT_ASSERT: a halfedge to walk");
                            incident_halfedges_to_be_walked.remove(find_iter); // remove
                        }

                        if child_polygon.len() >= 3 {
                            // minimum halfedge count to constitute a valid polygon (triangle)
                            if m0.source(child_polygon[0]) == m0.target(*child_polygon.last().expect("three")) {
                                if current_halfedge != m0.opposite(child_polygon[0]) {
                                    is_valid_polygon = true;
                                    break;
                                } else {
                                    // ... if the current halfedge is the opposite of the first halfedge in list
                                    let premptive_candidate_halfedges: Vec<hd_t> =
                                        incident_halfedges_to_be_walked.iter().copied().filter(|h| m0.source(*h) == current_halfedge_target).collect();
                                    let prime_candidate = self.choose_prime_candidate(
                                        &premptive_candidate_halfedges,
                                        hmesh_t::null_halfedge(),
                                        current_halfedge,
                                        &incident_halfedges,
                                        exterior_halfedge_count,
                                    );
                                    let premptive_next = prime_candidate;
                                    if child_polygon.contains(&premptive_next) {
                                        is_valid_polygon = true;
                                        break;
                                    }
                                }
                            }
                        }

                        let candidate_halfedges: Vec<hd_t> = incident_halfedges_to_be_walked.iter().copied().filter(|h| m0.source(*h) == current_halfedge_target).collect();
                        let mut prime_candidate = hmesh_t::null_halfedge();
                        if !candidate_halfedges.is_empty() {
                            prime_candidate = candidate_halfedges[0]; // assuming: candidate_halfedges.size() == 1
                        }
                        prime_candidate = self.choose_prime_candidate(&candidate_halfedges, prime_candidate, current_halfedge, &incident_halfedges, exterior_halfedge_count);
                        next_halfedge = prime_candidate;
                        if next_halfedge == hmesh_t::null_halfedge() {
                            break;
                        }
                    }

                    if is_valid_polygon {
                        let poly_idx = (m0_polygons_local.len() + child_polygons.len()) as i32;
                        if ps_is_cutmesh_face(ps_face, sm_face_count) {
                            m0_cm_cutpath_adjacent_polygons_local.push(poly_idx);
                        } else {
                            m0_sm_cutpath_adjacent_polygons_local.push(poly_idx);
                        }
                        *m0_to_ps_face_local.entry(&poly_idx) = ps_face;
                        child_polygons.push(child_polygon);
                    }
                    if incident_halfedges_to_be_walked.is_empty() {
                        break;
                    }
                }
            }

            let nchild = child_polygons.len() as i32;
            m0_polygons_local.extend(child_polygons);
            if !is_from_cut_mesh {
                traced_sm_polygon_count_local += nchild;
            }
        }
        Ok(trace_polygons_block_t {
            m0_polygons: m0_polygons_local,
            m0_sm_cutpath_adjacent_polygons: m0_sm_cutpath_adjacent_polygons_local,
            m0_cm_cutpath_adjacent_polygons: m0_cm_cutpath_adjacent_polygons_local,
            traced_sm_polygon_count: traced_sm_polygon_count_local,
            m0_to_ps_face: m0_to_ps_face_local,
        })
    }

    /// kernel.cpp 4864-6212: "Clip polygons" (threadpool arm, one block: `fn_trace_polygons`, then
    /// `merge_local_traced_faces` of the master's result at offset 0, 5409-5503), then the four
    /// clears. A missing key in a `SAFE_ACCESS` is the kernel's exception
    pub fn clip_polygons(&mut self) -> Result<(), kernel_exception_t> {
        let partial_res = self.fn_trace_polygons()?;
        // merge_local_traced_faces
        let base_offset = self.m0_polygons.len() as i32;
        self.m0_polygons.extend(partial_res.m0_polygons.iter().cloned());
        for local_polygon_idx in partial_res.m0_sm_cutpath_adjacent_polygons.iter() {
            self.m0_sm_cutpath_adjacent_polygons.push(local_polygon_idx + base_offset);
        }
        for local_polygon_idx in partial_res.m0_cm_cutpath_adjacent_polygons.iter() {
            self.m0_cm_cutpath_adjacent_polygons.push(local_polygon_idx + base_offset);
        }
        self.traced_sm_polygon_count += partial_res.traced_sm_polygon_count;
        for (local_polygon_idx, f) in partial_res.m0_to_ps_face.items() {
            *self.m0_to_ps_face.entry(&(local_polygon_idx + base_offset)) = f;
        }

        self.ps_iface_to_m0_edge_list.clear(); // free
        self.ps_to_m0_edges.clear(); // free
        self.ps_to_m0_non_intersecting_edge.clear(); // free
        self.ps_iface_to_ivtx_list.clear(); // free
        Ok(())
    }
    /// kernel.cpp 6239-6394: "Mark seam edges *", then the seamed source mesh (all cut paths
    /// circular, or linear and severing, or a closed cut mesh) and the seamed cut mesh (a closed
    /// source mesh or all cut paths circular) when asked, each `extract_connected_components` of
    /// m0's traced polygons of that mesh; then the kernel returns when no fragment or patch is
    /// asked for. Returns whether the kernel goes on
    pub fn mark_seam_edges(&mut self, output: &mut output_t) -> Result<bool, kernel_exception_t> {
        let mut flags = Vec::new();
        mark_seam_vertices(&mut flags, &self.m0, self.ps_vtx_cnt, i32::MAX); // the default argument (kernel.cpp 372)
        self.m0_vertex_to_seam_flag = flags;
        let input = self.input;
        let all_cutpaths_are_circular = self.num_explicit_circular_cutpaths == self.num_explicit_cutpath_sequences;
        let no_vtx_map: libcxx_hash_table<vd_t, vd_t> = libcxx_hash_table::new(hash_vd);
        let no_face_map: libcxx_hash_table<i32, i32> = libcxx_hash_table::new(hash_int); // _1
        let tsm = self.traced_sm_polygon_count as usize;
        if input.keep_srcmesh_seam {
            let all_cutpaths_linear_and_without_making_holes =
                self.num_explicit_circular_cutpaths == 0 && self.explicit_cutpaths_severing_srcmesh.len() as i32 == self.num_explicit_linear_cutpaths;
            if self.cm_is_watertight || (all_cutpaths_are_circular || all_cutpaths_linear_and_without_making_holes) {
                let mut separated_src_mesh_fragments: BTreeMap<usize, Vec<(Rc<hmesh_t>, connected_component_info_t)>> = BTreeMap::new();
                extract_connected_components(
                    &mut separated_src_mesh_fragments,
                    &self.m0,
                    0, // no offset because traced source-mesh polygons start from the beginning of "m0_polygons"
                    &self.m0_polygons[..tsm],
                    &[],
                    &[],
                    &self.m0_vertex_to_seam_flag,
                    &[],
                    &no_vtx_map,
                    &no_face_map,
                    &self.m0_to_ps_vtx,
                    &self.m0_to_ps_face,
                    &self.ps_to_sm_vtx,
                    &self.ps_to_sm_face,
                    &self.ps_to_cm_vtx,
                    &self.ps_to_cm_face,
                    self.sm_vtx_cnt,
                    self.sm_face_count,
                    input.populate_vertex_maps,
                    input.populate_face_maps,
                    false,
                    false,
                    false,
                )?;
                let (mesh, info) = separated_src_mesh_fragments.into_iter().next().expect("one cc").1.into_iter().next().expect("one instance");
                if input.verbose {
                    dump_mesh(&mesh, "src-mesh-traced-poly");
                }
                output.seamed_src_mesh = Some(Rc::new(output_mesh_info_t { mesh, seam_vertices: info.seam_vertices, data_maps: info.data_maps }));
            }
        }
        if input.keep_cutmesh_seam && (self.sm_is_watertight || all_cutpaths_are_circular) {
            let mut separated_cut_mesh_fragments: BTreeMap<usize, Vec<(Rc<hmesh_t>, connected_component_info_t)>> = BTreeMap::new();
            extract_connected_components(
                &mut separated_cut_mesh_fragments,
                &self.m0,
                self.traced_sm_polygon_count, // offset to start of traced cut-mesh polygons in "m0_polygons".
                &self.m0_polygons[tsm..],
                &[],
                &[],
                &self.m0_vertex_to_seam_flag,
                &[],
                &no_vtx_map,
                &no_face_map,
                &self.m0_to_ps_vtx,
                &self.m0_to_ps_face,
                &self.ps_to_sm_vtx,
                &self.ps_to_sm_face,
                &self.ps_to_cm_vtx,
                &self.ps_to_cm_face,
                self.sm_vtx_cnt,
                self.sm_face_count,
                input.populate_vertex_maps,
                input.populate_face_maps,
                false,
                false,
                false,
            )?;
            if separated_cut_mesh_fragments.len() == 1 {
                // usual case
                let (mesh, info) = separated_cut_mesh_fragments.into_iter().next().expect("one cc").1.into_iter().next().expect("one instance");
                if input.verbose {
                    dump_mesh(&mesh, "cut-mesh-traced-poly");
                }
                output.seamed_cut_mesh = Some(Rc::new(output_mesh_info_t { mesh, seam_vertices: info.seam_vertices, data_maps: info.data_maps }));
            }
        }
        if !(input.keep_fragments_below_cutmesh
            || input.keep_fragments_above_cutmesh
            || input.keep_fragments_partially_cut
            || input.keep_unsealed_fragments
            || input.keep_fragments_sealed_inside
            || input.keep_fragments_sealed_outside
            || input.keep_fragments_sealed_inside_exhaustive
            || input.keep_fragments_sealed_outside_exhaustive
            || input.keep_inside_patches
            || input.keep_outside_patches)
        {
            return Ok(false);
        }
        Ok(true)
    }

    /// kernel.cpp 6396-6452: "Map halfedges to polygons": for each m0 halfedge the traced
    /// polygons that use it, in polygon order
    pub fn map_halfedges_to_polygons(&mut self) {
        self.m0_h_to_ply = vec![Vec::new(); self.m0.number_of_halfedges() as usize];
        for (traced_polygon_index, traced_polygon) in self.m0_polygons.iter().enumerate() {
            for traced_polygon_halfedge in traced_polygon.iter() {
                self.m0_h_to_ply[traced_polygon_halfedge.idx()].push(traced_polygon_index as i32);
            }
        }
    }

    /// the tested face of an intersection point's registry entry (kernel.cpp 6551-6574 and
    /// 6730-6753): the first source-mesh face when the entry's edge is from the cut mesh, else the
    /// first cut-mesh face
    fn registry_tested_face(&self, ipair: &(ed_t, fd_t)) -> fd_t {
        let ps = &self.ps;
        let sm_face_count = self.sm_face_count;
        let registry_entry_faces = ps_get_ivtx_registry_entry_faces(ps, ipair);
        let registry_entry_edge_v0 = ps.vertex_of_edge(ipair.0, 0);
        let registry_entry_edge_is_from_cutmesh = ps_is_cutmesh_vertex(registry_entry_edge_v0, self.sm_vtx_cnt);
        let tested_face = if registry_entry_edge_is_from_cutmesh {
            registry_entry_faces.iter().copied().find(|f| !ps_is_cutmesh_face(*f, sm_face_count) && *f != hmesh_t::null_face())
        } else {
            registry_entry_faces.iter().copied().find(|f| ps_is_cutmesh_face(*f, sm_face_count) && *f != hmesh_t::null_face())
        };
        tested_face.expect("MCUT_ASSERT: a face of the other mesh in the registry entry")
    }

    /// kernel.cpp 6456-6643: "Find exterior cut-mesh polygons": when a cut path makes a hole,
    /// each cut-mesh polygon next to a cut path is exterior at its first halfedge into an
    /// intersection point of a hole-making path (o-->x, or a boundary x-->x) that points against
    /// the tested face's normal; then `m0_ivtx_to_cutpath_sequence` is cleared
    pub fn find_exterior_cut_mesh_polygons(&mut self) -> Result<(), kernel_exception_t> {
        let ps_vtx_cnt = self.ps_vtx_cnt;
        let registry = &self.m0_ivtx_to_intersection_registry_entry;
        let reg = |v: vd_t| -> &(ed_t, fd_t) { &registry[(v.0 as usize).wrapping_sub(ps_vtx_cnt as usize)] };
        if !self.explicit_cutpaths_making_holes.is_empty() {
            // atleast one cut-path makes a hole to be sealed later
            for cs_poly_idx in self.m0_cm_cutpath_adjacent_polygons.iter().copied() {
                if self.known_exterior_cm_polygons.get(&cs_poly_idx).is_some() {
                    continue; // we have already tagged the polygon as being exterior!
                }
                let cs_poly = self.m0_polygons.get(cs_poly_idx as usize).ok_or(kernel_exception_t("vector"))?;
                for (he_idx, cs_poly_he) in cs_poly.iter().copied().enumerate() {
                    let cs_poly_he_src = self.m0.source(cs_poly_he);
                    let cs_poly_he_tgt = self.m0.target(cs_poly_he);
                    let tgt_is_ivertex = m0_is_intersection_point(cs_poly_he_tgt, ps_vtx_cnt);
                    let src_is_ivertex = m0_is_intersection_point(cs_poly_he_src, ps_vtx_cnt);
                    if !tgt_is_ivertex {
                        continue; // either class-0 or class-2
                    }
                    let tgt_explicit_cutpath_sequence_idx = *self.m0_ivtx_to_cutpath_sequence.get(&cs_poly_he_tgt).ok_or(kernel_exception_t("unordered_map::at: key not found"))?;
                    let cutpath_makes_a_hole = self.explicit_cutpaths_making_holes.contains(&tgt_explicit_cutpath_sequence_idx);
                    if !cutpath_makes_a_hole {
                        continue;
                    }
                    let is_ox = !src_is_ivertex && tgt_is_ivertex;
                    let mut is_boundary_ih = false; // i.e. is and intersecting halfedge
                    let cs_poly_he_tgt_ipair = *reg(cs_poly_he_tgt);
                    if src_is_ivertex && tgt_is_ivertex {
                        let cs_poly_he_src_ipair = reg(cs_poly_he_src);
                        is_boundary_ih = cs_poly_he_src_ipair.0 == cs_poly_he_tgt_ipair.0;
                    }
                    if !(is_ox || is_boundary_ih) {
                        continue; // is interior-ihalfedge
                    }
                    let tested_face = self.registry_tested_face(&cs_poly_he_tgt_ipair);
                    let polygon_normal = *self.ps_tested_face_to_plane_normal.get(&tested_face).ok_or(kernel_exception_t("unordered_map::at: key not found"))?;
                    let cs_poly_he_vector = sub3(self.m0.vertex(cs_poly_he_tgt), self.m0.vertex(cs_poly_he_src));
                    let scalar_prod = dot_product(&polygon_normal, &cs_poly_he_vector);
                    if sign(scalar_prod) == Sign_t::ON_NEGATIVE_SIDE {
                        // the current halfedge passed the sign test
                        *self.known_exterior_cm_polygons.entry(&cs_poly_idx) = he_idx as i32;
                        break; // done, we now know "cs_poly_idx" as an exterior polygon
                    }
                }
            }
        }
        self.m0_ivtx_to_cutpath_sequence.clear(); // free
        Ok(())
    }

    /// kernel.cpp 6645-6836: "Find source mesh polygon above and below cm": a source-mesh polygon
    /// next to a cut path with a halfedge into an intersection point (o-->x or a cut-path
    /// halfedge) pointing against the tested face's normal is above; the source-mesh polygon
    /// across its next halfedge is below; both lists sorted
    pub fn find_source_mesh_polygons_above_below(&mut self) -> Result<(), kernel_exception_t> {
        let ps_vtx_cnt = self.ps_vtx_cnt;
        let m0_num_cutpath_halfedges = self.m0_num_cutpath_halfedges;
        let traced_sm_polygon_count = self.traced_sm_polygon_count;
        for sm_poly_idx in self.m0_sm_cutpath_adjacent_polygons.iter().copied() {
            let sm_poly = self.m0_polygons.get(sm_poly_idx as usize).ok_or(kernel_exception_t("vector"))?;
            for (sm_poly_he_idx, sm_poly_he) in sm_poly.iter().copied().enumerate() {
                // we want class-1 ihalfedges : o-->x
                let sm_poly_he_src = self.m0.source(sm_poly_he);
                let sm_poly_he_tgt = self.m0.target(sm_poly_he);
                let tgt_is_ivertex = m0_is_intersection_point(sm_poly_he_tgt, ps_vtx_cnt);
                let src_is_ivertex = m0_is_intersection_point(sm_poly_he_src, ps_vtx_cnt);
                if !tgt_is_ivertex {
                    continue; // either class-0 (o-->o) or class-2 (x-->o)
                }
                let is_ox = !src_is_ivertex && tgt_is_ivertex;
                let is_boundary_halfedge = m0_is_polygon_boundary_halfedge(sm_poly_he, m0_num_cutpath_halfedges);
                let is_boundary_ih = is_boundary_halfedge;
                let sm_poly_he_tgt_ipair = *self
                    .m0_ivtx_to_intersection_registry_entry
                    .get((sm_poly_he_tgt.0 as usize).wrapping_sub(ps_vtx_cnt as usize))
                    .ok_or(kernel_exception_t("vector"))?;
                if !(is_ox || is_boundary_ih) {
                    continue;
                }
                let tested_face = self.registry_tested_face(&sm_poly_he_tgt_ipair);
                let polygon_normal = *self.ps_tested_face_to_plane_normal.get(&tested_face).ok_or(kernel_exception_t("unordered_map::at: key not found"))?;
                let sm_poly_he_vector = sub3(self.m0.vertex(sm_poly_he_tgt), self.m0.vertex(sm_poly_he_src));
                let scalar_prod = dot_product(&polygon_normal, &sm_poly_he_vector);
                if sign(scalar_prod) == Sign_t::ON_NEGATIVE_SIDE {
                    let cur_poly_already_marked_as_above = self.sm_polygons_above_cs.contains(&sm_poly_idx);
                    if !cur_poly_already_marked_as_above {
                        self.sm_polygons_above_cs.push(sm_poly_idx);
                    }
                    let sm_poly_next_he_idx = crate::frontend::wrap_integer(sm_poly_he_idx as i32 + 1, 0, sm_poly.len() as i32 - 1);
                    let sm_poly_next_he = *sm_poly.get(sm_poly_next_he_idx as usize).ok_or(kernel_exception_t("vector"))?;
                    let opp_of_sm_poly_next_he = self.m0.opposite(sm_poly_next_he);
                    let coincident_polys = self.m0_h_to_ply.get(opp_of_sm_poly_next_he.idx()).ok_or(kernel_exception_t("vector"))?; // coincident polygons (one cs and one sm)
                    let coincident_sm_poly_idx = *coincident_polys.iter().find(|e| **e < traced_sm_polygon_count).expect("MCUT_ASSERT: a source-mesh polygon");
                    // (the C++ looks for the current polygon in the below list)
                    let neigh_poly_already_marked_as_below = self.sm_polygons_below_cs.contains(&sm_poly_idx);
                    if !neigh_poly_already_marked_as_below {
                        self.sm_polygons_below_cs.push(coincident_sm_poly_idx);
                    }
                }
            }
        }
        self.sm_polygons_below_cs.sort();
        self.sm_polygons_above_cs.sort();
        Ok(())
    }
    /// kernel.cpp 6852-6976: "Map source mesh ihalfedges to bool": both halfedges of each edge
    /// in the incoming lists (libc++ order) that touches an intersection point and is not a
    /// cut-mesh edge get the flag false when a traced polygon uses them
    pub fn map_source_mesh_ihalfedges_to_bool(&mut self) -> Result<(), kernel_exception_t> {
        let m0 = &self.m0;
        let ps_vtx_cnt = self.ps_vtx_cnt;
        let sm_vtx_cnt = self.sm_vtx_cnt;
        for (_, hs) in self.ivtx_to_incoming_hlist.items() {
            for halfedge in hs.iter().copied() {
                let edge = m0.edge(halfedge);
                let v0 = m0.vertex_of_edge(edge, 0);
                let v1 = m0.vertex_of_edge(edge, 1);
                let v0_is_ivtx = m0_is_intersection_point(v0, ps_vtx_cnt);
                let v1_is_ivtx = m0_is_intersection_point(v1, ps_vtx_cnt);
                if !v0_is_ivtx && !v1_is_ivtx {
                    // o-->o
                    continue;
                }
                if v0_is_ivtx && !v1_is_ivtx {
                    // x-->o
                    let ps_v1 = *self.m0_to_ps_vtx.get(v1.idx()).ok_or(kernel_exception_t("vector"))?;
                    if ps_is_cutmesh_vertex(ps_v1, sm_vtx_cnt) {
                        // is it a cut-mesh vertex..?
                        continue;
                    }
                }
                if !v0_is_ivtx && v1_is_ivtx {
                    // o-->x
                    let ps_v0 = *self.m0_to_ps_vtx.get(v0.idx()).ok_or(kernel_exception_t("vector"))?;
                    if ps_is_cutmesh_vertex(ps_v0, sm_vtx_cnt) {
                        continue; // is a cut-mesh edge
                    }
                }
                for i in 0..2 {
                    let h = m0.halfedge_of_edge(edge, i);
                    let used = !self.m0_h_to_ply.get(h.idx()).ok_or(kernel_exception_t("vector"))?.is_empty();
                    if used && self.m0_sm_ihe_to_flag.get(&h).is_none() {
                        // check if used to trace polygon
                        *self.m0_sm_ihe_to_flag.entry(&h) = false;
                    }
                }
            }
        }
        Ok(())
    }

    /// kernel.cpp 6982-7016: "Create m1": m0's vertices copied, with the maps both ways
    pub fn create_m1(&mut self) {
        let nv = self.m0.number_of_vertices();
        self.m1 = hmesh_t::new();
        // m1.reserve_for_additional_elements(m0.number_of_vertices() + m0.number_of_vertices() * 0.25)
        self.m1.reserve_for_additional_elements((nv as f64 + nv as f64 * 0.25) as u32);
        self.m0_to_m1_vtx = vec![vd_t::default(); nv as usize];
        self.m1_to_m0_ovtx = vec![vd_t::default(); nv as usize];
        let mut v = self.m0.vertices_begin(true);
        while v != self.m0.vertices_end() {
            let d = v.deref();
            let m1_vd = self.m1.add_vertex(self.m0.vertex(d));
            self.m0_to_m1_vtx[d.idx()] = m1_vd;
            self.m1_to_m0_ovtx[m1_vd.idx()] = d;
            v.inc();
        }
    }

    /// kernel.cpp 7018-7061: "Map m0 to m1 halfedges": each m0 edge between two original
    /// vertices added to m1, its halfedges mapped by direction (the map reserved for twice m0's
    /// edges)
    pub fn map_m0_to_m1_halfedges(&mut self) -> Result<(), kernel_exception_t> {
        let ps_vtx_cnt = self.ps_vtx_cnt;
        self.m0_to_m1_he.reserve(self.m0.number_of_edges() as usize * 2);
        let mut e = self.m0.edges_begin(true);
        while e != self.m0.edges_end() {
            let m0_edge = e.deref();
            e.inc();
            let m0_v0 = self.m0.vertex_of_edge(m0_edge, 0);
            let m0_v1 = self.m0.vertex_of_edge(m0_edge, 1);
            if !(m0_is_intersection_point(m0_v0, ps_vtx_cnt) || m0_is_intersection_point(m0_v1, ps_vtx_cnt)) {
                // not coincident to an intersection vertex (i.e. is class-0 edge)
                let m1_v0 = *self.m0_to_m1_vtx.get(m0_v0.idx()).ok_or(kernel_exception_t("vector"))?;
                let m1_v1 = *self.m0_to_m1_vtx.get(m0_v1.idx()).ok_or(kernel_exception_t("vector"))?;
                let m1_halfedge = self.m1.add_edge(m1_v0, m1_v1); // add m1
                let m0_h0 = self.m0.halfedge_of_edge(m0_edge, 0);
                let m0_h0_src = self.m0.source(m0_h0);
                let m0_h1 = self.m0.halfedge_of_edge(m0_edge, 1);
                let m1_halfedge_src = self.m1.source(m1_halfedge);
                let m1_opp = self.m1.opposite(m1_halfedge);
                if *self.m0_to_m1_vtx.get(m0_h0_src.idx()).ok_or(kernel_exception_t("vector"))? == m1_halfedge_src {
                    // i.e. "is the m0_h0 equivalent to m1_halfedge?"
                    self.m0_to_m1_he.insert(&m0_h0, m1_halfedge);
                    self.m0_to_m1_he.insert(&m0_h1, m1_opp);
                } else {
                    self.m0_to_m1_he.insert(&m0_h1, m1_halfedge);
                    self.m0_to_m1_he.insert(&m0_h0, m1_opp);
                }
            }
        }
        Ok(())
    }

    /// kernel.cpp 7063-7095: "m0 source mesh set next": each traced source-mesh polygon's
    /// halfedges linked in order
    pub fn m0_source_mesh_set_next(&mut self) {
        for traced_sm_polygon in self.m0_polygons[..self.traced_sm_polygon_count as usize].iter() {
            let n = traced_sm_polygon.len();
            for i in 0..n {
                let cur = traced_sm_polygon[i];
                let next = traced_sm_polygon[(i + 1) % n];
                self.m0.set_next(cur, next); // update state
            }
        }
    }
    /// kernel.cpp 7149-7202, `check_if_halfedge_is_transformed`: an untransformed o-->x halfedge
    /// of a traced polygon whose preceding halfedge is o-->o, or x-->o in a polygon with one
    /// original vertex
    fn check_if_halfedge_is_transformed(&self, m0_ihe: hd_t, is_transformed: bool) -> Result<bool, kernel_exception_t> {
        let m0 = &self.m0;
        let ps_vtx_cnt = self.ps_vtx_cnt;
        let m0_ihe_src_vertex = m0.source(m0_ihe);
        let src_is_ivertex = m0_is_intersection_point(m0_ihe_src_vertex, ps_vtx_cnt);
        if src_is_ivertex {
            return Ok(false); // has to be original vertex
        }
        if is_transformed {
            return Ok(false); // cannot have been transformed already.
        }
        let m0_ihe_tgt_vertex = m0.target(m0_ihe);
        let tgt_is_ivertex = m0_is_intersection_point(m0_ihe_tgt_vertex, ps_vtx_cnt);
        if tgt_is_ivertex {
            // tgt is an intersection point
            let incident_polys = self.m0_h_to_ply.get(m0_ihe.idx()).ok_or(AT_RANGE)?;
            let is_incident_to_traced_polygon = !incident_polys.is_empty();
            if is_incident_to_traced_polygon {
                let incident_poly_idx = incident_polys[0];
                let incident_poly = self.m0_polygons.get(incident_poly_idx as usize).ok_or(AT_RANGE)?;
                let he_index = incident_poly.iter().position(|h| *h == m0_ihe).expect("MCUT_ASSERT: the polygon has the halfedge") as i32;
                let preceeding_he_idx = crate::frontend::wrap_integer(he_index - 1, 0, incident_poly.len() as i32 - 1);
                let preceeding_he = *incident_poly.get(preceeding_he_idx as usize).ok_or(AT_RANGE)?;
                let preceeding_he_src = m0.source(preceeding_he);
                let preceeding_he_tgt = m0.target(preceeding_he);
                let preceeding_he_src_is_ivertex = m0_is_intersection_point(preceeding_he_src, ps_vtx_cnt);
                let preceeding_he_tgt_is_ivertex = m0_is_intersection_point(preceeding_he_tgt, ps_vtx_cnt);
                let preceeding_he_is_class0 = !preceeding_he_src_is_ivertex && !preceeding_he_tgt_is_ivertex; // o-->o
                let preceeding_he_is_class2 = preceeding_he_src_is_ivertex && !preceeding_he_tgt_is_ivertex; // x-->o
                let overtices_in_poly = incident_poly.iter().filter(|e| !m0_is_intersection_point(m0.target(**e), ps_vtx_cnt)).count() as i32;
                return Ok(preceeding_he_is_class0 || (preceeding_he_is_class2 && overtices_in_poly == 1));
            }
        }
        Ok(false)
    }

    /// the `std::find_if` of `check_if_halfedge_is_transformed` over `m0_sm_ihe_to_flag` (libc++
    /// order): the key found, or None for end()
    fn find_untransformed_class1(&self) -> Result<Option<hd_t>, kernel_exception_t> {
        for (h, flag) in self.m0_sm_ihe_to_flag.items() {
            if self.check_if_halfedge_is_transformed(h, flag)? {
                return Ok(Some(h));
            }
        }
        Ok(None)
    }

    /// the second `std::find_if` (kernel.cpp 7509-7552): an untransformed polygon-exterior x-->x
    /// halfedge used to trace a source-mesh polygon
    fn find_untransformed_class3(&self) -> Option<hd_t> {
        let m0 = &self.m0;
        let ps_vtx_cnt = self.ps_vtx_cnt;
        for (m0_ihe, is_transformed) in self.m0_sm_ihe_to_flag.items() {
            if is_transformed {
                continue; // we want only the transformed intersection halfedges
            }
            let src_is_ivertex = m0_is_intersection_point(m0.source(m0_ihe), ps_vtx_cnt);
            let tgt_is_ivertex = m0_is_intersection_point(m0.target(m0_ihe), ps_vtx_cnt);
            if !(src_is_ivertex && tgt_is_ivertex) {
                continue; // we want only class-3 intersection halfedges (x-->x)
            }
            let is_boundary_halfedge = m0_is_polygon_boundary_halfedge(m0_ihe, self.m0_num_cutpath_halfedges);
            if is_boundary_halfedge {
                // m0_h_to_ply.cbegin() + m0_ihe (no bounds check)
                let is_used_to_trace_src_mesh_polygon = self.m0_h_to_ply[m0_ihe.idx()][0] < self.traced_sm_polygon_count;
                if is_used_to_trace_src_mesh_polygon {
                    return Some(m0_ihe);
                }
            }
        }
        None
    }

    /// kernel.cpp 7096-7575: "Source mesh partitioning": from an untransformed class-1 (o-->x)
    /// halfedge (else a polygon-exterior x-->x one), each sequence of intersection halfedges along
    /// m0's next links is copied into m1 with each intersection point's instance resolved
    /// (`resolve_intersection_point_descriptor`), exterior halfedges recorded in `m1_ivtx_to_h`,
    /// and x-->o halfedges whose opposite traced an unprocessed polygon queued; then
    /// `ivtx_to_incoming_hlist` is cleared
    pub fn source_mesh_partitioning(&mut self) -> Result<(), kernel_exception_t> {
        let ps_vtx_cnt = self.ps_vtx_cnt;
        let sm_vtx_cnt = self.sm_vtx_cnt;
        let sm_face_count = self.sm_face_count;
        let m0_num_cutpath_halfedges = self.m0_num_cutpath_halfedges;

        let mut m0_1st_sm_ihe_fiter = self.find_untransformed_class1()?;
        let mut m0_ox_hlist: Vec<hd_t> = Vec::new();
        loop {
            let first = m0_1st_sm_ihe_fiter.expect("MCUT_ASSERT: a halfedge to start walking from");
            m0_ox_hlist.push(first); // add to queue
            loop {
                let seq_init_ihe = m0_ox_hlist.pop().expect("queued"); // remove "seq_init_ihe" from queue
                let mut m0_nxt_h = seq_init_ihe;
                loop {
                    // process ih sequence starting from "seq_init_ihe"
                    let m0_cur_h = m0_nxt_h; // current
                    m0_nxt_h = self.m0.next(m0_cur_h); // next
                    let m0_cur_h_src = self.m0.source(m0_cur_h);
                    let m0_cur_h_tgt = self.m0.target(m0_cur_h);
                    let m0_cur_h_src_is_ivtx = m0_is_intersection_point(m0_cur_h_src, ps_vtx_cnt);
                    let m0_cur_h_tgt_is_ivtx = m0_is_intersection_point(m0_cur_h_tgt, ps_vtx_cnt);
                    let m0_cur_h_is_ox = !m0_cur_h_src_is_ivtx && m0_cur_h_tgt_is_ivtx; // o-->x

                    let mut m1_cur_h_src = *self.m0_to_m1_vtx.get(m0_cur_h_src.idx()).ok_or(AT_RANGE)?; // from m0 to m1 descriptor
                    let mut m1_cur_h_tgt = *self.m0_to_m1_vtx.get(m0_cur_h_tgt.idx()).ok_or(AT_RANGE)?; // from m0 to m1 descriptor

                    if m0_cur_h_tgt_is_ivtx {
                        // tgt vertex of current halfedge is an intersection point
                        let m1_nxt_h = self.m0_to_m1_ihe.get(&m0_nxt_h).copied();
                        if let Some(m1_nxt_h) = m1_nxt_h {
                            m1_cur_h_tgt = self.m1.source(m1_nxt_h);
                        } else {
                            m1_cur_h_tgt = resolve_intersection_point_descriptor(
                                &self.ps,
                                &self.m0,
                                &mut self.m1,
                                m0_cur_h,
                                m0_cur_h_tgt,
                                m1_cur_h_tgt,
                                m0_cur_h_is_ox,
                                &self.m0_h_to_ply,
                                &self.ivtx_to_incoming_hlist,
                                &self.m0_sm_ihe_to_flag,
                                &self.m0_ivtx_to_intersection_registry_entry,
                                &self.m0_to_m1_ihe,
                                &self.m0_to_ps_vtx,
                                ps_vtx_cnt,
                                sm_vtx_cnt,
                                sm_face_count,
                                m0_num_cutpath_halfedges,
                            )?;
                        }
                    }

                    if m0_cur_h_src_is_ivtx {
                        // src vertex of current halfedge is an intersection point
                        if m0_cur_h == seq_init_ihe {
                            // is it the first halfedge of the current SCBS?
                            let opp = self.m0.opposite(m0_cur_h); // NOTE: m0_cur_h_src == target(opp)
                            m1_cur_h_src = resolve_intersection_point_descriptor(
                                &self.ps,
                                &self.m0,
                                &mut self.m1,
                                opp,
                                m0_cur_h_src,
                                m1_cur_h_src,
                                m0_cur_h_is_ox,
                                &self.m0_h_to_ply,
                                &self.ivtx_to_incoming_hlist,
                                &self.m0_sm_ihe_to_flag,
                                &self.m0_ivtx_to_intersection_registry_entry,
                                &self.m0_to_m1_ihe,
                                &self.m0_to_ps_vtx,
                                ps_vtx_cnt,
                                sm_vtx_cnt,
                                sm_face_count,
                                m0_num_cutpath_halfedges,
                            )?;
                        } else {
                            // current halfedge is not the first halfedge of the current SCBS
                            let m0_prv_h = self.m0.prev(m0_cur_h);
                            let m1_prv_h = *self.m0_to_m1_ihe.get(&m0_prv_h).ok_or(AT_MISSING)?;
                            let m1_prv_h_tgt = self.m1.target(m1_prv_h);
                            m1_cur_h_src = m1_prv_h_tgt;
                        }
                    }

                    let is_boundary_halfedge = m0_is_polygon_boundary_halfedge(m0_cur_h, m0_num_cutpath_halfedges);
                    let m0_cur_h_is_exterior = is_boundary_halfedge;
                    let opp = self.m0.opposite(m0_cur_h);
                    let opp_used_for_tracing = !self.m0_h_to_ply.get(opp.idx()).ok_or(AT_RANGE)?.is_empty();

                    if !m0_cur_h_is_exterior || (m0_cur_h_is_exterior && self.m0_to_m1_ihe.get(&m0_cur_h).is_none()) {
                        let m1_cur_h = self.m1.add_edge(m1_cur_h_src, m1_cur_h_tgt);
                        if m0_cur_h_is_exterior {
                            // is the current halfedge an exterior halfedge..?
                            if self.m1_ivtx_to_h.get(&m1_cur_h_src).is_none() {
                                self.m1_ivtx_to_h.insert(&m1_cur_h_src, Vec::new());
                            }
                            self.m1_ivtx_to_h.get_mut(&m1_cur_h_src).expect("inserted").push((m1_cur_h_tgt, m1_cur_h)); // record connection and save connecting halfedge
                            let m1_opp = self.m1.opposite(m1_cur_h);
                            if self.m1_ivtx_to_h.get(&m1_cur_h_tgt).is_none() {
                                self.m1_ivtx_to_h.insert(&m1_cur_h_tgt, Vec::new());
                            }
                            self.m1_ivtx_to_h.get_mut(&m1_cur_h_tgt).expect("inserted").push((m1_cur_h_src, m1_opp)); // record that it is connected to src (by the opp he of m1_cur_h)
                        }
                        self.m0_to_m1_ihe.insert(&m0_cur_h, m1_cur_h);
                        if m0_cur_h_is_exterior && opp_used_for_tracing {
                            let m1_opp = self.m1.opposite(m1_cur_h);
                            self.m0_to_m1_ihe.insert(&opp, m1_opp);
                        }
                    }

                    let m0_cur_h_is_xo = m0_cur_h_src_is_ivtx && !m0_cur_h_tgt_is_ivtx;
                    // short-circuit order of the C++ condition
                    if m0_cur_h_is_xo && opp_used_for_tracing && !*self.m0_sm_ihe_to_flag.get(&opp).ok_or(AT_MISSING)? {
                        let nxt = self.m0.next(m0_cur_h);
                        let nxt_is_ih = m0_is_intersection_point(self.m0.target(nxt), ps_vtx_cnt); // check if is last halfedge
                        if (nxt_is_ih && nxt == seq_init_ihe) || !nxt_is_ih {
                            m0_ox_hlist.push(opp);
                        }
                    }

                    *self.m0_sm_ihe_to_flag.get_mut(&m0_cur_h).ok_or(AT_MISSING)? = true; // mark as "processed"

                    let nxt_touches_ivtx = m0_is_intersection_point(self.m0.source(m0_nxt_h), ps_vtx_cnt) || m0_is_intersection_point(self.m0.target(m0_nxt_h), ps_vtx_cnt);
                    if !(nxt_touches_ivtx && !*self.m0_sm_ihe_to_flag.get(&m0_nxt_h).ok_or(AT_MISSING)?) {
                        break;
                    }
                }
                if m0_ox_hlist.is_empty() {
                    break;
                }
            }

            m0_1st_sm_ihe_fiter = self.find_untransformed_class1()?;
            let class1_ihalfedge_found = m0_1st_sm_ihe_fiter.is_some();
            if !class1_ihalfedge_found {
                // The above search failed to find an untransformed class-1 halfedge.
                m0_1st_sm_ihe_fiter = self.find_untransformed_class3();
            }
            if m0_1st_sm_ihe_fiter.is_none() {
                break;
            }
        }
        self.ivtx_to_incoming_hlist.clear(); // free
        Ok(())
    }
    /// kernel.cpp 7576-7670: the clears after the partitioning, then "Update traced polygons":
    /// each traced source-mesh polygon in m1's halfedges (intersection halfedges through
    /// `m0_to_m1_ihe`, the others through `m0_to_m1_he`), the face maps one to one; then
    /// `m0_to_m1_he` is cleared
    pub fn update_traced_polygons(&mut self) -> Result<(), kernel_exception_t> {
        self.m0_sm_ihe_to_flag.clear(); // free
        // m0_ox_hlist.clear() (a local of the partitioning here)
        self.m1_ivtx_to_h.clear(); // free
        self.m1_num_vertices_after_srcmesh_partitioning = self.m1.number_of_vertices();
        let ps_vtx_cnt = self.ps_vtx_cnt;
        let n = self.traced_sm_polygon_count as usize;
        self.m1_polygons = vec![Vec::new(); n]; // resize to match
        for polygon_index in 0..n {
            let m0_sm_polygon = &self.m0_polygons[polygon_index]; // m0 version (unpartitioned)
            let mut m1_sm_polygon: traced_polygon_t = vec![hd_t::default(); m0_sm_polygon.len()]; // resize to match
            for (halfedge_index, m0_he) in m0_sm_polygon.iter().copied().enumerate() {
                let m0_he_src_is_ivertex = m0_is_intersection_point(self.m0.source(m0_he), ps_vtx_cnt);
                let m0_he_tgt_is_ivertex = m0_is_intersection_point(self.m0.target(m0_he), ps_vtx_cnt);
                let is_ihalfedge = m0_he_src_is_ivertex || m0_he_tgt_is_ivertex;
                let m1_he = if is_ihalfedge {
                    // its an intersection halfedge
                    *self.m0_to_m1_ihe.get(&m0_he).ok_or(AT_MISSING)? // m1 version
                } else {
                    *self.m0_to_m1_he.get(&m0_he).ok_or(AT_MISSING)? // m1 version
                };
                m1_sm_polygon[halfedge_index] = m1_he;
            }
            self.m1_polygons[polygon_index] = m1_sm_polygon;
            let pi = polygon_index as i32;
            *self.m0_to_m1_face.entry(&pi) = pi; // one to one mapping because we are only dealing with source-mesh traced polygons
            *self.m1_to_m0_face.entry(&pi) = pi;
        }
        self.m0_to_m1_he.clear();
        Ok(())
    }

    /// kernel.cpp 7676-7808: "Mark seam edges" (m1's intersection-point instances), the unsealed
    /// / partially cut fragments when asked (`extract_connected_components` of m1's traced
    /// polygons), then the returns: holes that cannot be filled (the C++ prints its note on stdout)
    /// or nothing left to keep. Returns whether the kernel goes on
    pub fn mark_seam_edges_m1(&mut self, output: &mut output_t) -> Result<bool, kernel_exception_t> {
        let mut flags = Vec::new();
        mark_seam_vertices(&mut flags, &self.m1, self.ps_vtx_cnt, self.m1_num_vertices_after_srcmesh_partitioning);
        self.m1_vertex_to_seam_flag = flags;
        let input = self.input;
        if input.keep_unsealed_fragments || input.keep_fragments_partially_cut {
            // kernel.cpp 7690-7790: the unsealed fragments
            let mut unsealed_connected_components: BTreeMap<usize, Vec<(Rc<hmesh_t>, connected_component_info_t)>> = BTreeMap::new();
            let no_vtx_map: libcxx_hash_table<vd_t, vd_t> = libcxx_hash_table::new(hash_vd);
            extract_connected_components(
                &mut unsealed_connected_components,
                &self.m1,
                0,
                &self.m1_polygons,
                &self.sm_polygons_below_cs,
                &self.sm_polygons_above_cs,
                &self.m1_vertex_to_seam_flag,
                &self.m1_to_m0_ovtx,
                &no_vtx_map, // ... because data is only available during "m1" stitching stage (later)
                &self.m1_to_m0_face,
                &self.m0_to_ps_vtx,
                &self.m0_to_ps_face,
                &self.ps_to_sm_vtx,
                &self.ps_to_sm_face,
                &self.ps_to_cm_vtx,
                &self.ps_to_cm_face,
                self.sm_vtx_cnt,
                self.sm_face_count,
                input.populate_vertex_maps,
                input.populate_face_maps,
                input.keep_fragments_below_cutmesh,
                input.keep_fragments_above_cutmesh,
                input.keep_fragments_partially_cut,
            )?;
            for (cc_id, mesh_data) in unsealed_connected_components.into_iter() {
                let cc_id = cc_id as i32;
                let (mesh, info) = mesh_data.into_iter().next().expect("one instance");
                if input.verbose {
                    dump_mesh(&mesh, &format!("fragment.unsealed.{}.{}", cc_id, to_string_frag_location(info.location)));
                }
                let location = info.location;
                let omi = output_mesh_info_t { mesh, seam_vertices: info.seam_vertices, data_maps: info.data_maps };
                output.unsealed_cc.entry(location).or_default().push(Rc::new(omi));
            }
        }
        let proceed_to_fill_holes = self.explicit_cutpaths_making_holes.len() == self.m0_cutpath_sequences.len();
        if !proceed_to_fill_holes {
            println!("[mcut-kernel]: detected a configuration that does not permit filling holes. input-mesh verification advised.");
            return Ok(false); // done
        }
        if !(input.keep_fragments_below_cutmesh
            || input.keep_fragments_above_cutmesh
            || input.keep_fragments_sealed_inside
            || input.keep_fragments_sealed_outside
            || input.keep_fragments_sealed_inside_exhaustive
            || input.keep_fragments_sealed_outside_exhaustive
            || input.keep_inside_patches
            || input.keep_outside_patches)
        {
            return Ok(false);
        }
        Ok(true)
    }

    /// kernel.cpp 7809-7871: "Find primary halfedges for patch identification": for both
    /// halfedges of each hole-making cut path's first edge, its cut-mesh polygon and its index
    /// there; the pool is a copy; then the cut-path sequences are cleared
    pub fn find_primary_halfedges(&mut self) -> Result<(), kernel_exception_t> {
        let traced_sm_polygon_count = self.traced_sm_polygon_count;
        for ecpmh_idx in self.explicit_cutpaths_making_holes.iter().copied() {
            let m0_explicit_cutpath_sequence = self.m0_cutpath_sequences.get(ecpmh_idx as usize).ok_or(AT_RANGE)?;
            let edge = m0_explicit_cutpath_sequence[0];
            for i in 0..2 {
                // for each halfedge of current edge
                let h = self.m0.halfedge_of_edge(edge, i);
                let h_polygons = self.m0_h_to_ply.get(h.idx()).ok_or(AT_RANGE)?;
                let h_polygon_idx = *h_polygons.iter().find(|e| **e >= traced_sm_polygon_count).expect("MCUT_ASSERT: a cut-mesh polygon"); // match cutmesh polygon!
                let h_polygon = self.m0_polygons.get(h_polygon_idx as usize).ok_or(AT_RANGE)?;
                let h_idx = h_polygon.iter().position(|e| *e == h).expect("MCUT_ASSERT: the polygon has the halfedge") as i32;
                self.patch_discovery_seeds.push((h_polygon_idx, h_idx)); // save
            }
        }
        self.primary_interior_ihalfedge_pool = self.patch_discovery_seeds.clone(); // copy because it gets modify
        self.m0_cutpath_sequences.clear(); // free, no longer needed.
        Ok(())
    }
    /// kernel.cpp 7878-8258: "Build patch graphs": m1 copied to colour 'A' and moved to 'B';
    /// patches grown breadth-first over the cut-mesh polygons from the last seed of the pool whose
    /// polygon has no patch (`parallel_find_in_map_by_key` over one block is a find), across
    /// polygon-boundary halfedges; adjacent patches from the seed pairs; the red set from patch 0
    /// over two-walks of the adjacency matrix (`matrix_t<int>` squared), the rest blue in the
    /// adjacency map's libc++ order; then the pool is cleared
    pub fn build_patch_graphs(&mut self) -> Result<(), kernel_exception_t> {
        let m0_num_cutpath_halfedges = self.m0_num_cutpath_halfedges;
        self.m0_cm_poly_to_patch_idx.reserve(self.cs_face_count.max(0) as usize);
        let m1_copy = self.m1.clone();
        self.color_to_m1.entry(b'A').or_insert(m1_copy);
        let m1_moved = std::mem::replace(&mut self.m1, hmesh_t::new()); // "m1" becomes NULL after this
        self.color_to_m1.entry(b'B').or_insert(m1_moved);
        self.color_to_patch.insert(b'A', Vec::new());
        self.color_to_patch.insert(b'B', Vec::new());
        self.global_cm_poly_stitch_counter = 0;
        self.total_ccw_patch_count = 0;
        let mut patch_poly_enqueued: Vec<bool> = vec![false; self.m0_polygons.len()];
        let mut flood_fill_queue: VecDeque<i32> = VecDeque::new(); // for building patch using BFS

        loop {
            let graph_cur_patch_idx = self.patches.len() as i32;
            let mut graph_interior_ihalfedge_pool: (i32, i32, i32) = (-1, 0, 0);
            while let Some(&(potential_seed_poly_idx, potential_seed_poly_he_idx)) = self.primary_interior_ihalfedge_pool.last() {
                // while seeds are not found
                let poly_patch_is_known = self.m0_cm_poly_to_patch_idx.get(&potential_seed_poly_idx).is_some();
                self.primary_interior_ihalfedge_pool.pop();
                if !poly_patch_is_known {
                    graph_interior_ihalfedge_pool = (graph_cur_patch_idx, potential_seed_poly_idx, potential_seed_poly_he_idx);
                    break; // start patch discovery with the current seed
                }
            }
            if graph_interior_ihalfedge_pool.0 == -1 {
                break; // done
            }
            self.patch_to_seed_interior_ihalfedge_idx.insert(graph_cur_patch_idx, graph_interior_ihalfedge_pool.2);
            self.patch_to_seed_poly_idx.insert(graph_cur_patch_idx, graph_interior_ihalfedge_pool.1);
            let mut patch: Vec<i32> = self.patches.remove(&graph_cur_patch_idx).unwrap_or_default();
            flood_fill_queue.push_back(graph_interior_ihalfedge_pool.1); // first polygon
            patch_poly_enqueued[graph_interior_ihalfedge_pool.1 as usize] = true;
            loop {
                // each interation adds a polygon to the patch
                let graph_patch_poly_idx = flood_fill_queue.pop_front().expect("queued");
                patch.push(graph_patch_poly_idx);
                *self.m0_cm_poly_to_patch_idx.entry(&graph_patch_poly_idx) = graph_cur_patch_idx;
                let graph_patch_poly = self.m0_polygons.get(graph_patch_poly_idx as usize).ok_or(AT_RANGE)?;
                for poly_he in graph_patch_poly.iter().copied() {
                    let is_boundary_halfedge = m0_is_polygon_boundary_halfedge(poly_he, m0_num_cutpath_halfedges);
                    if is_boundary_halfedge {
                        let poly_he_opp = self.m0.opposite(poly_he);
                        let find_iter = &self.m0_h_to_ply[poly_he_opp.idx()]; // m0_h_to_ply.cbegin() + poly_he_opp
                        if !find_iter.is_empty() {
                            let incident_poly = find_iter[0];
                            let poly_already_queued = patch_poly_enqueued[incident_poly as usize];
                            if !poly_already_queued {
                                flood_fill_queue.push_back(incident_poly); // add adjacent polygon to bfs-queue
                                patch_poly_enqueued[incident_poly as usize] = true;
                            }
                        }
                    }
                }
                if flood_fill_queue.is_empty() {
                    break;
                }
            }
            self.patches.insert(graph_cur_patch_idx, patch);
            if self.primary_interior_ihalfedge_pool.is_empty() {
                break;
            }
        }

        self.total_ccw_patch_count = self.patches.len() as i32;

        let mut i = 0usize;
        while i < self.patch_discovery_seeds.len() {
            let cur_cm_traced_poly = self.patch_discovery_seeds[i].0;
            let cur_patch_idx = *self.m0_cm_poly_to_patch_idx.get(&cur_cm_traced_poly).ok_or(AT_MISSING)?;
            let nxt_cm_traced_poly = self.patch_discovery_seeds[i + 1].0;
            let nxt_patch_idx = *self.m0_cm_poly_to_patch_idx.get(&nxt_cm_traced_poly).ok_or(AT_MISSING)?;
            self.graph_patch_to_adj_list.entry(&cur_patch_idx).push(nxt_patch_idx);
            self.graph_patch_to_adj_list.entry(&nxt_patch_idx).push(cur_patch_idx);
            i += 2;
        }

        // matrix_t<int> scs_adj_matrix(n, n), then scs_adj_matrix * scs_adj_matrix (math.h 266-279)
        let n = self.patches.len();
        let mut scs_adj_matrix = vec![0i32; n * n];
        for (row_id, adj) in self.graph_patch_to_adj_list.items() {
            for col_id in adj.iter().copied() {
                if row_id == col_id {
                    continue;
                }
                scs_adj_matrix[row_id as usize * n + col_id as usize] = 1; // mark adjacent
            }
        }
        let mut scs_adj_matrix_sqrd = vec![0i32; n * n];
        for r in 0..n {
            for c in 0..n {
                for k in 0..n {
                    scs_adj_matrix_sqrd[r * n + c] = scs_adj_matrix_sqrd[r * n + c].wrapping_add(scs_adj_matrix[r * n + k].wrapping_mul(scs_adj_matrix[k * n + c]));
                }
            }
        }

        let mut graph_patch_coloring_queue: VecDeque<i32> = VecDeque::new();
        graph_patch_coloring_queue.push_back(0);
        let mut red_nodes: Vec<i32> = self.color_to_patch.remove(&b'A').unwrap_or_default();
        loop {
            // color the current node/patch of the red set
            let graph_cur_colored_patch_idx = *graph_patch_coloring_queue.front().expect("queued");
            red_nodes.push(graph_cur_colored_patch_idx);
            let row_id = graph_cur_colored_patch_idx;
            for col_id in 0..n as i32 {
                if row_id == col_id {
                    continue; // we dont care about two-walks from a node back to itself
                }
                let entry = scs_adj_matrix_sqrd[row_id as usize * n + col_id as usize] as u32;
                if entry > 0 {
                    // two-walk exists
                    let graph_next_colored_patch_idx = col_id;
                    if !red_nodes.contains(&graph_next_colored_patch_idx) && !graph_patch_coloring_queue.contains(&graph_next_colored_patch_idx) {
                        graph_patch_coloring_queue.push_back(graph_next_colored_patch_idx);
                    }
                }
            }
            graph_patch_coloring_queue.pop_front(); // rm graph_cur_colored_patch_idx
            if graph_patch_coloring_queue.is_empty() {
                break;
            }
        }
        let mut blue_nodes: Vec<i32> = self.color_to_patch.remove(&b'B').unwrap_or_default(); // i.e. blue patches
        for k in self.graph_patch_to_adj_list.keys() {
            let is_red = red_nodes.contains(&k);
            if !is_red {
                blue_nodes.push(k);
            }
        }
        self.color_to_patch.insert(b'A', red_nodes);
        self.color_to_patch.insert(b'B', blue_nodes);

        self.primary_interior_ihalfedge_pool.clear();
        Ok(())
    }
    /// kernel.cpp 8261-8533: "Find non-duplicated cut-mesh vertices": for a partial cut, from each
    /// re-entrant intersection point (a queue) the cut-mesh border is walked inside the source
    /// mesh, polygon to polygon, and every vertex on it until the next intersection point is kept
    /// from duplication; then the re-entrant list is cleared. Polygon iterators are indices
    /// (`m0_polygons.len()` is `cend()`)
    pub fn find_non_duplicated_cut_mesh_vertices(&mut self) -> Result<(), kernel_exception_t> {
        let ps_vtx_cnt = self.ps_vtx_cnt;
        let npolys = self.m0_polygons.len();
        if self.partial_cut_detected {
            let m0 = &self.m0;
            let m0_h_to_ply = &self.m0_h_to_ply;
            let m0_polygons = &self.m0_polygons;
            let mut reentrant_ivertex_queue: VecDeque<vd_t> = self.cm_border_reentrant_ivtx_list.iter().copied().collect();
            loop {
                let mut next_cs_border_he = hmesh_t::null_halfedge();
                let mut next_cs_border_he_idx: i32 = -1;
                // std::find_if over the traced cut-mesh polygons; the lambda keeps
                // next_cs_border_he (a captured reference) across polygons
                let mut next_cs_border_he_poly_find_iter = npolys;
                for p in self.traced_sm_polygon_count as usize..npolys {
                    let cs_poly = &m0_polygons[p];
                    for (k, cs_poly_he) in cs_poly.iter().copied().enumerate() {
                        let tgt = m0.target(cs_poly_he);
                        let tgt_is_ivertex = m0_is_intersection_point(tgt, ps_vtx_cnt);
                        if tgt_is_ivertex {
                            //..-->x
                            continue;
                        }
                        let is_on_cs_border = m0_h_to_ply.get(m0.opposite(cs_poly_he).idx()).ok_or(AT_RANGE)?.is_empty();
                        if is_on_cs_border {
                            let src = m0.source(cs_poly_he);
                            let src_is_reentrant = reentrant_ivertex_queue.contains(&src);
                            if src_is_reentrant {
                                next_cs_border_he = cs_poly_he;
                                next_cs_border_he_idx = k as i32;
                                break;
                            }
                        }
                    }
                    if next_cs_border_he != hmesh_t::null_halfedge() {
                        next_cs_border_he_poly_find_iter = p;
                        break;
                    }
                }

                reentrant_ivertex_queue.pop_front(); // rm current_reentrant_ivertex

                if next_cs_border_he_poly_find_iter != npolys {
                    while next_cs_border_he != hmesh_t::null_halfedge() {
                        let current_cs_border_he = next_cs_border_he;
                        let current_cs_border_he_poly_find_iter = next_cs_border_he_poly_find_iter;
                        let current_cs_border_he_idx = next_cs_border_he_idx;
                        next_cs_border_he = hmesh_t::null_halfedge();
                        next_cs_border_he_idx = -1;
                        next_cs_border_he_poly_find_iter = npolys;

                        let current_cs_border_he_tgt = m0.target(current_cs_border_he);
                        self.sm_interior_cs_border_vertices.push(current_cs_border_he_tgt);

                        if m0_is_intersection_point(current_cs_border_he_tgt, ps_vtx_cnt) {
                            break; // done (finished walking along cut-mesh interior border)
                        }

                        let mut next_he_poly_iter = current_cs_border_he_poly_find_iter;
                        let mut next_he_idx = crate::frontend::wrap_integer(current_cs_border_he_idx + 1, 0, m0_polygons[next_he_poly_iter].len() as i32 - 1);
                        let mut next_he = *m0_polygons[next_he_poly_iter].get(next_he_idx as usize).ok_or(AT_RANGE)?;

                        loop {
                            let cur_he = next_he;
                            next_he = hmesh_t::null_halfedge();
                            let cur_he_idx = next_he_idx;
                            next_he_idx = -1;
                            let cur_he_poly_iter = next_he_poly_iter;
                            next_he_poly_iter = npolys;

                            let opp_of_cur_he = m0.opposite(cur_he);
                            let opp_of_cur_he_is_border = m0_h_to_ply.get(opp_of_cur_he.idx()).ok_or(AT_RANGE)?.is_empty();
                            if opp_of_cur_he_is_border {
                                // found!
                                next_cs_border_he = cur_he;
                                next_cs_border_he_idx = cur_he_idx;
                                next_cs_border_he_poly_find_iter = cur_he_poly_iter;
                            } else {
                                let opp_of_cur_he_poly_idx = m0_h_to_ply.get(opp_of_cur_he.idx()).ok_or(AT_RANGE)?[0]; // NOTE: class-2 or class-1 ihalfedges are incident to only one polygon
                                let opp_of_cur_he_poly_iter = opp_of_cur_he_poly_idx as usize;
                                let opp_of_cur_he_poly = &m0_polygons[opp_of_cur_he_poly_iter];
                                let opp_of_cur_he_idx = opp_of_cur_he_poly.iter().position(|h| *h == opp_of_cur_he).expect("MCUT_ASSERT: the polygon has the halfedge") as i32;
                                let next_of_opp_of_cur_he_idx = crate::frontend::wrap_integer(opp_of_cur_he_idx + 1, 0, opp_of_cur_he_poly.len() as i32 - 1);
                                let next_of_opp_of_cur_he = *opp_of_cur_he_poly.get(next_of_opp_of_cur_he_idx as usize).ok_or(AT_RANGE)?; // in the polygon of opp_of_next_he_poly
                                let opp_of_next_of_opp_of_cur_he = m0.opposite(next_of_opp_of_cur_he);
                                let opp_of_next_of_opp_of_cur_he_is_border = m0_h_to_ply.get(opp_of_next_of_opp_of_cur_he.idx()).ok_or(AT_RANGE)?.is_empty();
                                if opp_of_next_of_opp_of_cur_he_is_border {
                                    // found!
                                    next_cs_border_he = next_of_opp_of_cur_he;
                                    next_cs_border_he_idx = next_of_opp_of_cur_he_idx;
                                    next_cs_border_he_poly_find_iter = opp_of_cur_he_poly_iter;
                                } else {
                                    let poly_idx = m0_h_to_ply.get(opp_of_next_of_opp_of_cur_he.idx()).ok_or(AT_RANGE)?[0]; // NOTE: class-2 or class-1 ihalfedges are incident to only one polygon
                                    next_he_poly_iter = poly_idx as usize;
                                    let poly = &m0_polygons[next_he_poly_iter];
                                    let idx = poly.iter().position(|h| *h == opp_of_next_of_opp_of_cur_he).expect("MCUT_ASSERT: the polygon has the halfedge") as i32;
                                    next_he_idx = crate::frontend::wrap_integer(idx + 1, 0, poly.len() as i32 - 1);
                                    next_he = poly[next_he_idx as usize];
                                }
                            }
                            if next_cs_border_he != hmesh_t::null_halfedge() {
                                break;
                            }
                        }
                    }
                }
                if reentrant_ivertex_queue.is_empty() {
                    break;
                }
            }
        }
        self.cm_border_reentrant_ivtx_list.clear(); // free
        Ok(())
    }
    /// the colour whose patch list holds `patch_idx` (the `std::find_if` over `color_to_patch`
    /// of kernel.cpp 8546-8552 / 8563-8569)
    fn color_of_patch(&self, patch_idx: i32) -> u8 {
        *self.color_to_patch.iter().find(|(_, v)| v.contains(&patch_idx)).expect("MCUT_ASSERT: a colour holds the patch").0
    }

    /// kernel.cpp 8536-8690: "Infer patch color to location": without a known exterior cut-mesh
    /// polygon the colour of the first patch is INSIDE; else the colour of the patch of the first
    /// known exterior polygon (libc++ order) is OUTSIDE; the other colour the opposite; then the
    /// known exterior polygons are cleared
    pub fn infer_patch_color_to_location(&mut self) -> Result<(), kernel_exception_t> {
        if self.known_exterior_cm_polygons.is_empty() {
            let patch_idx = *self.patches.keys().next().expect("a patch");
            let color_label = self.color_of_patch(patch_idx);
            self.patch_color_label_to_location.entry(color_label).or_insert(cm_patch_location_t::INSIDE);
            self.patch_color_label_to_location.entry(if color_label == b'A' { b'B' } else { b'A' }).or_insert(cm_patch_location_t::OUTSIDE);
        } else {
            let known_exterior_cm_polygon = self.known_exterior_cm_polygons.keys()[0];
            let patch_idx = *self.m0_cm_poly_to_patch_idx.get(&known_exterior_cm_polygon).ok_or(AT_MISSING)?;
            let color_label = self.color_of_patch(patch_idx);
            self.patch_color_label_to_location.entry(color_label).or_insert(cm_patch_location_t::OUTSIDE);
            self.patch_color_label_to_location.entry(if color_label == b'A' { b'B' } else { b'A' }).or_insert(cm_patch_location_t::INSIDE);
        }
        self.known_exterior_cm_polygons.clear();
        Ok(())
    }

    /// kernel.cpp 8696-8899: "Create reversed patches": for each colour (key order) and each of
    /// its patches, a reversed patch (index `patches.size()`) of the patch's polygons reversed
    /// (opposite halfedges in reverse order), appended to `m0_polygons`, mapped in `m0_h_to_ply`,
    /// `m0_cm_poly_to_patch_idx` and `m0_to_ps_face`
    pub fn create_reversed_patches(&mut self) -> Result<(), kernel_exception_t> {
        self.traced_polygon_count = self.m0_polygons.len() as i32; // does not include the reversed cut-mesh polygons
        let colors: Vec<(u8, Vec<i32>)> = self.color_to_patch.iter().map(|(k, v)| (*k, v.clone())).collect();
        for (color, ccw_patches) in colors.iter() {
            self.color_to_cw_patch.insert(*color, Vec::new());
            for patch_idx in ccw_patches.iter().copied() {
                let patch = self.patches.get(&patch_idx).ok_or(kernel_exception_t("map::at: key not found"))?.clone();
                let cw_patch_idx = self.patches.len() as i32; // index of reversed version
                self.patch_to_opposite.insert(patch_idx, cw_patch_idx);
                self.patch_to_opposite.insert(cw_patch_idx, patch_idx);
                self.patches.insert(cw_patch_idx, Vec::new());
                self.color_to_cw_patch.get_mut(color).expect("inserted").push(cw_patch_idx);

                let initial_patch_size = patch.len();
                for ccw_patch_iter in 0..initial_patch_size {
                    let ccw_patch_poly_idx = patch[ccw_patch_iter];
                    let cw_poly_idx = self.m0_polygons.len() as i32;
                    let patch_poly = self.m0_polygons.get(ccw_patch_poly_idx as usize).ok_or(AT_RANGE)?.clone();
                    {
                        let mut tmp: traced_polygon_t = Vec::with_capacity(patch_poly.len());
                        for patch_poly_he in patch_poly.iter().copied() {
                            let patch_poly_he_opp = self.m0.opposite(patch_poly_he);
                            tmp.push(patch_poly_he_opp);
                            self.m0_h_to_ply[patch_poly_he_opp.idx()].push(cw_poly_idx); // m0_h_to_ply.begin() + patch_poly_he_opp
                        }
                        let cw_poly: traced_polygon_t = tmp.iter().rev().copied().collect();
                        self.m0_polygons.push(cw_poly); // save the new polygon!
                    }
                    self.patches.get_mut(&cw_patch_idx).expect("inserted").push(cw_poly_idx);
                    *self.m0_cm_poly_to_patch_idx.entry(&cw_poly_idx) = cw_patch_idx;
                    if self.m0_to_ps_face.count(&cw_poly_idx) == 0 {
                        let f = *self.m0_to_ps_face.get(&ccw_patch_poly_idx).ok_or(AT_MISSING)?;
                        *self.m0_to_ps_face.entry(&cw_poly_idx) = f;
                    }
                }
            }
        }
        Ok(())
    }

    /// kernel.cpp 8901-8945: "merge opposite color to path data structures": each colour's
    /// reversed patches appended to its patch list (the verbose loop prints nothing)
    pub fn merge_opposite_color_patches(&mut self) -> Result<(), kernel_exception_t> {
        for (color_value, colored_cw_patches) in self.color_to_cw_patch.iter() {
            let colored_patches = self.color_to_patch.get_mut(color_value).ok_or(kernel_exception_t("map::at: key not found"))?;
            colored_patches.extend_from_slice(colored_cw_patches); // merge
        }
        Ok(())
    }
    /// kernel.cpp 8946-9280: "Save patches" and the return when no fragment is kept: each kept
    /// patch (by its colour's location) becomes a mesh of its polygons' vertices in first-use
    /// order (intersection points are its seam vertices) and its polygons (`fn_remap_face_vertices`
    /// over one block), with the vertex and face maps when asked, saved by winding order in
    /// `output.inside_patches` / `outside_patches`. Returns whether the kernel goes on
    pub fn save_patches(&mut self, output: &mut output_t) -> Result<bool, kernel_exception_t> {
        const MAP_AT: kernel_exception_t = kernel_exception_t("map::at: key not found");
        let input = self.input;
        let ps_vtx_cnt = self.ps_vtx_cnt;
        let colors: Vec<(u8, Vec<i32>)> = self.color_to_patch.iter().map(|(k, v)| (*k, v.clone())).collect();
        for (color_id, patches) in colors.iter() {
            for cur_patch_idx in patches.iter().copied() {
                let patch_location = *self.patch_color_label_to_location.get(color_id).ok_or(MAP_AT)?;
                if (patch_location == cm_patch_location_t::INSIDE && !input.keep_inside_patches) || (patch_location == cm_patch_location_t::OUTSIDE && !input.keep_outside_patches) {
                    continue;
                }
                let mut patch_mesh = hmesh_t::new();
                patch_mesh.reserve_for_additional_elements(self.cs_face_count as u32);
                let mut m0_to_patch_mesh_vertex: libcxx_hash_table<vd_t, vd_t> = libcxx_hash_table::new(hash_vd);
                m0_to_patch_mesh_vertex.reserve(self.m0.number_of_vertices() as usize);
                let is_ccw_patch = (cur_patch_idx % self.total_ccw_patch_count) == cur_patch_idx;
                let patch_descriptor = if is_ccw_patch { cm_patch_winding_order_t::DEFAULT } else { cm_patch_winding_order_t::REVERSE };
                let patch = self.patches.get(&cur_patch_idx).ok_or(MAP_AT)?.clone();
                let mut seam_vertices: Vec<vd_t> = Vec::new(); // vertices along cutpath
                let mut patch_to_m0_vertex: libcxx_hash_table<vd_t, vd_t> = libcxx_hash_table::new(hash_vd);
                patch_to_m0_vertex.reserve(self.cs_face_count as usize);
                for patch_poly_idx in patch.iter().copied() {
                    let patch_poly = self.m0_polygons.get(patch_poly_idx as usize).ok_or(AT_RANGE)?;
                    for he in patch_poly.iter().copied() {
                        let m0_vertex = self.m0.target(he);
                        let vertex_already_mapped = m0_to_patch_mesh_vertex.get(&m0_vertex).is_some();
                        if !vertex_already_mapped {
                            let patch_mesh_vertex = patch_mesh.add_vertex(self.m0.vertex(m0_vertex));
                            m0_to_patch_mesh_vertex.insert(&m0_vertex, patch_mesh_vertex);
                            patch_to_m0_vertex.insert(&patch_mesh_vertex, m0_vertex);
                            if m0_is_intersection_point(m0_vertex, ps_vtx_cnt) {
                                seam_vertices.push(patch_mesh_vertex); // seam vertices are intersection points
                            }
                        }
                    }
                }
                let mut patch_to_m0_face: libcxx_hash_table<fd_t, i32> = libcxx_hash_table::new(hash_fd);
                patch_to_m0_face.reserve(patch.len());
                // fn_remap_face_vertices over one block, then add_face_and_save_mapping
                let mut partial_res: Vec<(i32, Vec<vd_t>)> = Vec::new();
                for patch_poly_idx in patch.iter().copied() {
                    let patch_poly = self.m0_polygons.get(patch_poly_idx as usize).ok_or(AT_RANGE)?;
                    let mut remapped_poly_vertices: Vec<vd_t> = Vec::new();
                    for he in patch_poly.iter().copied() {
                        let m0_vertex = self.m0.target(he);
                        remapped_poly_vertices.push(*m0_to_patch_mesh_vertex.get(&m0_vertex).ok_or(AT_MISSING)?);
                    }
                    partial_res.push((patch_poly_idx, remapped_poly_vertices));
                }
                for (patch_poly_idx, remapped_poly_vertices) in partial_res.iter() {
                    let f = patch_mesh.add_face(remapped_poly_vertices);
                    patch_to_m0_face.insert(&f, *patch_poly_idx);
                }

                if input.verbose {
                    dump_mesh(&patch_mesh, &format!("patch{}.{}.{}", cur_patch_idx, to_string_patch_location(patch_location), to_string_winding_order(patch_descriptor)));
                }

                let mut data_maps = output_mesh_data_maps_t::default();
                if input.populate_vertex_maps {
                    data_maps.vertex_map = vec![vd_t::default(); patch_mesh.number_of_vertices() as usize];
                    let mut v = patch_mesh.vertices_begin(true);
                    while v != patch_mesh.vertices_end() {
                        let d = v.deref();
                        v.inc();
                        let as_m0_descr = *patch_to_m0_vertex.get(&d).ok_or(AT_MISSING)?;
                        let mut as_cm_descr = hmesh_t::null_vertex();
                        if (as_m0_descr.0 as i32) < (self.m0_to_ps_vtx.len() as i32) {
                            let as_ps_descr = as_m0_descr;
                            as_cm_descr = *self.ps_to_cm_vtx.get(as_ps_descr.idx()).ok_or(AT_RANGE)?;
                            as_cm_descr = crate::hmesh::vertex_descriptor_t(as_cm_descr.0.wrapping_add(self.sm_vtx_cnt as u32));
                        }
                        data_maps.vertex_map[d.idx()] = as_cm_descr;
                    }
                }
                if input.populate_face_maps {
                    data_maps.face_map = vec![fd_t::default(); patch_mesh.number_of_faces() as usize];
                    let mut f = patch_mesh.faces_begin(true);
                    while f != patch_mesh.faces_end() {
                        let d = f.deref();
                        f.inc();
                        let as_m0_descr = *patch_to_m0_face.get(&d).ok_or(AT_MISSING)?;
                        let as_ps_descr = *self.m0_to_ps_face.get(&as_m0_descr).ok_or(AT_MISSING)?;
                        let as_cm_descr = *self.ps_to_cm_face.get(as_ps_descr.idx()).ok_or(AT_RANGE)?;
                        data_maps.face_map[d.idx()] = crate::hmesh::face_descriptor_t(as_cm_descr.0.wrapping_add(self.sm_face_count as u32));
                    }
                }
                let omi = Rc::new(output_mesh_info_t { mesh: Rc::new(patch_mesh), seam_vertices, data_maps });
                if patch_location == cm_patch_location_t::INSIDE {
                    output.inside_patches.entry(patch_descriptor).or_default().push(omi);
                } else {
                    output.outside_patches.entry(patch_descriptor).or_default().push(omi);
                }
            }
        }
        if !(input.keep_fragments_below_cutmesh
            || input.keep_fragments_above_cutmesh
            || input.keep_fragments_partially_cut
            || input.keep_fragments_sealed_inside
            || input.keep_fragments_sealed_outside
            || input.keep_fragments_sealed_inside_exhaustive
            || input.keep_fragments_sealed_outside_exhaustive)
        {
            return Ok(false);
        }
        Ok(true)
    }

    /// kernel.cpp 9281-9396: "Create reversed-patch seed variables": each reversed patch's seed
    /// is the reversed polygon across its opposite patch's seed halfedge, at that halfedge's
    /// opposite; then the reversed-patch lists and the opposite map are cleared
    pub fn create_reversed_patch_seed_variables(&mut self) -> Result<(), kernel_exception_t> {
        const MAP_AT: kernel_exception_t = kernel_exception_t("map::at: key not found");
        let traced_polygon_count = self.traced_polygon_count;
        for (_, colored_cw_patches) in self.color_to_cw_patch.iter() {
            for cw_patch_idx in colored_cw_patches.iter().copied() {
                let ccw_patch_idx = *self.patch_to_opposite.get(&cw_patch_idx).ok_or(MAP_AT)?; // opposite patch
                let ccw_patch_seed_interior_ihalfedge_idx = *self.patch_to_seed_interior_ihalfedge_idx.get(&ccw_patch_idx).ok_or(MAP_AT)?;
                let ccw_patch_seed_poly_idx = *self.patch_to_seed_poly_idx.get(&ccw_patch_idx).ok_or(MAP_AT)?;
                let ccw_patch_seed_poly = self.m0_polygons.get(ccw_patch_seed_poly_idx as usize).ok_or(AT_RANGE)?;
                let ccw_patch_seed_interior_ihalfedge = *ccw_patch_seed_poly.get(ccw_patch_seed_interior_ihalfedge_idx as usize).ok_or(AT_RANGE)?;
                let ccw_patch_seed_interior_ihalfedge_opp = self.m0.opposite(ccw_patch_seed_interior_ihalfedge);
                let coincident_polys = self.m0_h_to_ply.get(ccw_patch_seed_interior_ihalfedge_opp.idx()).ok_or(AT_RANGE)?;
                let cw_patch_seed_poly_idx = *coincident_polys.iter().find(|e| **e >= traced_polygon_count).expect("MCUT_ASSERT: a reversed polygon");
                let cw_patch_seed_poly = self.m0_polygons.get(cw_patch_seed_poly_idx as usize).ok_or(AT_RANGE)?;
                let opposite_patch_seed_interior_ihalfedge_idx =
                    cw_patch_seed_poly.iter().position(|h| *h == ccw_patch_seed_interior_ihalfedge_opp).expect("MCUT_ASSERT: the polygon has the halfedge") as i32;
                self.patch_to_seed_interior_ihalfedge_idx.insert(cw_patch_idx, opposite_patch_seed_interior_ihalfedge_idx);
                self.patch_to_seed_poly_idx.insert(cw_patch_idx, cw_patch_seed_poly_idx);
            }
        }
        self.color_to_cw_patch.clear(); // free
        self.patch_to_opposite.clear(); // free
        Ok(())
    }
    /// a transformed instance of an m0 halfedge for a patch (`m0_to_m1_he_instances.find(h)` then
    /// `->second.find(patch)`), or the null halfedge
    fn he_instance(m: &libcxx_hash_table<hd_t, BTreeMap<i32, hd_t>>, h: hd_t, patch: i32) -> hd_t {
        match m.get(&h) {
            Some(per_patch) => per_patch.get(&patch).copied().unwrap_or_else(hmesh_t::null_halfedge),
            None => hmesh_t::null_halfedge(),
        }
    }

    /// kernel.cpp 9396-10552: "Stitching": the colour maps set up (copies for 'A', the moved
    /// originals for 'B': `std::make_pair` copies, `std::move` moves), then for each kept colour
    /// each of its patches is stitched polygon by polygon into that colour's copy of m1,
    /// breadth-first from the patch's seed (halfedge instances per patch, duplicated cut-mesh
    /// vertices where no neighbour is transformed). The exhaustive arms' extract_connected_components
    /// (10503-10535) are not ported: `Err` for `keep_fragments_sealed_*_exhaustive`, which preproc
    /// never sets (preproc.cpp 1349-1350)
    pub fn stitching(&mut self) -> Result<(), kernel_exception_t> {
        const MAP_AT: kernel_exception_t = kernel_exception_t("map::at: key not found");
        let input = self.input;
        if input.keep_fragments_sealed_inside_exhaustive || input.keep_fragments_sealed_outside_exhaustive {
            return Err(kernel_exception_t("exhaustive sealed fragments need extract_connected_components (kernel.cpp 384-1125), not ported"));
        }
        let ps_vtx_cnt = self.ps_vtx_cnt;
        let traced_sm_polygon_count = self.traced_sm_polygon_count;
        let traced_polygon_count = self.traced_polygon_count;
        let total_ccw_patch_count = self.total_ccw_patch_count;

        // emplace(make_pair('A', m)) copies m; emplace(make_pair('B', std::move(m))) moves it
        let m0_to_m1_face_a = libcxx_hash_table::copy_construct(&self.m0_to_m1_face);
        self.color_to_m0_to_m1_face.entry(b'A').or_insert(m0_to_m1_face_a);
        let m0_to_m1_face_b = std::mem::replace(&mut self.m0_to_m1_face, libcxx_hash_table::new(hash_int));
        self.color_to_m0_to_m1_face.entry(b'B').or_insert(m0_to_m1_face_b);
        let m1_to_m0_face_a = libcxx_hash_table::copy_construct(&self.m1_to_m0_face);
        self.color_to_m1_to_m0_face.entry(b'A').or_insert(m1_to_m0_face_a);
        let m1_to_m0_face_b = std::mem::replace(&mut self.m1_to_m0_face, libcxx_hash_table::new(hash_int));
        self.color_to_m1_to_m0_face.entry(b'B').or_insert(m1_to_m0_face_b);
        let m1_to_m0_ovtx_a = self.m1_to_m0_ovtx.clone();
        self.color_to_m1_to_m0_sm_ovtx.entry(b'A').or_insert(m1_to_m0_ovtx_a);
        let m1_to_m0_ovtx_b = std::mem::take(&mut self.m1_to_m0_ovtx);
        self.color_to_m1_to_m0_sm_ovtx.entry(b'B').or_insert(m1_to_m0_ovtx_b);

        let mut patch_poly_stitching_queue: VecDeque<(hd_t, i32, i32)> = VecDeque::new();
        let mut m0_poly_already_enqueued: Vec<bool> = vec![false; self.m0_polygons.len() - traced_sm_polygon_count as usize];

        let colors: Vec<(u8, Vec<i32>)> = self.color_to_patch.iter().map(|(k, v)| (*k, v.clone())).collect();
        for (color_id, color_patches) in colors.iter() {
            let color_id = *color_id;
            let location = *self.patch_color_label_to_location.get(&color_id).ok_or(MAP_AT)?;
            if (location == cm_patch_location_t::INSIDE && !(input.keep_fragments_sealed_inside || input.keep_fragments_sealed_inside_exhaustive))
                || (location == cm_patch_location_t::OUTSIDE && !(input.keep_fragments_sealed_outside || input.keep_fragments_sealed_outside_exhaustive))
            {
                continue; // skip stitching of exterior/ interior patches as user desires.
            }

            let mut m1_colored = self.color_to_m1.remove(&color_id).ok_or(MAP_AT)?;
            m1_colored.reserve_for_additional_elements(self.cs_vtx_count as u32);
            self.color_to_m0_to_m1_he_instances.entry(color_id).or_insert_with(|| libcxx_hash_table::new(hash_hd));
            let mut m0_to_m1_he_instances = self.color_to_m0_to_m1_he_instances.remove(&color_id).expect("inserted");
            m0_to_m1_he_instances.reserve(self.m0.number_of_halfedges() as usize);
            self.color_to_m1_polygons.entry(color_id).or_insert_with(|| self.m1_polygons.clone()); // copy!
            let mut m1_polygons_colored = self.color_to_m1_polygons.remove(&color_id).expect("inserted");
            if !self.color_to_separated_connected_ccsponents_keys.contains(&color_id) {
                self.color_to_separated_connected_ccsponents_keys.push(color_id); // insert
            }
            let mut m0_to_m1_face_colored = self.color_to_m0_to_m1_face.remove(&color_id).ok_or(MAP_AT)?;
            m0_to_m1_face_colored.reserve(self.m0_polygons.len());
            let mut m1_to_m0_face_colored = self.color_to_m1_to_m0_face.remove(&color_id).ok_or(MAP_AT)?;
            m1_to_m0_face_colored.reserve(self.m0_polygons.len());
            // m1_to_m0_sm_ovtx_colored.reserve(sm_vtx_cnt): capacity only
            let mut m1_to_m0_cm_ovtx_colored = self.colour_to_m1_to_m0_cm_ovtx.remove(&color_id).unwrap_or_else(|| libcxx_hash_table::new(hash_vd));

            let m0 = &self.m0;
            let reg = |v: vd_t| -> Result<&(ed_t, fd_t), kernel_exception_t> {
                self.m0_ivtx_to_intersection_registry_entry.get((v.0 as usize).wrapping_sub(ps_vtx_cnt as usize)).ok_or(AT_RANGE)
            };

            for cur_patch_idx in color_patches.iter().copied() {
                let is_ccw_patch = (cur_patch_idx % total_ccw_patch_count) == cur_patch_idx;
                let m0_patch_seed_poly_idx = *self.patch_to_seed_poly_idx.get(&cur_patch_idx).ok_or(MAP_AT)?;
                let m0_patch_seed_poly = self.m0_polygons.get(m0_patch_seed_poly_idx as usize).ok_or(AT_RANGE)?;
                let m0_patch_seed_poly_he_idx = *self.patch_to_seed_interior_ihalfedge_idx.get(&cur_patch_idx).ok_or(MAP_AT)?;
                let m0_patch_seed_poly_he = *m0_patch_seed_poly.get(m0_patch_seed_poly_he_idx as usize).ok_or(AT_RANGE)?;
                let m0_patch_seed_poly_he_opp = m0.opposite(m0_patch_seed_poly_he);
                let m1_seed_interior_ihe_opp = *self.m0_to_m1_ihe.get(&m0_patch_seed_poly_he_opp).ok_or(AT_MISSING)?;
                let m1_seed_interior_ihe_opp_opp = m1_colored.opposite(m1_seed_interior_ihe_opp); // i.e. m1 instance of m0_patch_seed_poly_he_opp

                patch_poly_stitching_queue.clear();
                for b in m0_poly_already_enqueued.iter_mut() {
                    *b = false;
                }
                patch_poly_stitching_queue.push_back((m1_seed_interior_ihe_opp_opp, m0_patch_seed_poly_idx, m0_patch_seed_poly_he_idx));

                loop {
                    let (m1_cur_patch_cur_poly_1st_he, m0_cur_patch_cur_poly_idx, m0_cur_patch_cur_poly_1st_he_idx) = *patch_poly_stitching_queue.front().expect("queued");
                    m0_poly_already_enqueued[(m0_cur_patch_cur_poly_idx - traced_sm_polygon_count) as usize] = true;
                    let m0_cur_patch_cur_poly = self.m0_polygons.get(m0_cur_patch_cur_poly_idx as usize).ok_or(AT_RANGE)?;
                    let m0_cur_patch_cur_poly_1st_he = *m0_cur_patch_cur_poly.get(m0_cur_patch_cur_poly_1st_he_idx as usize).ok_or(AT_RANGE)?;

                    let mut m1_poly: traced_polygon_t = vec![m1_cur_patch_cur_poly_1st_he]; // stitched/"m1" version of polygon
                    m1_polygons_colored.push(Vec::new());
                    let m1_cur_patch_cur_poly_idx = (m1_polygons_colored.len() - 1) as i32;
                    *m0_to_m1_face_colored.entry(&m0_cur_patch_cur_poly_idx) = m1_cur_patch_cur_poly_idx;
                    *m1_to_m0_face_colored.entry(&m1_cur_patch_cur_poly_idx) = m0_cur_patch_cur_poly_idx;

                    let n = m0_cur_patch_cur_poly.len() as i32;
                    let mut transformed_he_counter: i32 = 1;
                    loop {
                        // for each remaining halfedge of current polygon being stitched
                        let m0_cur_patch_cur_poly_cur_he_idx = crate::frontend::wrap_integer(m0_cur_patch_cur_poly_1st_he_idx + transformed_he_counter, 0, n - 1);
                        let m0_cur_patch_cur_poly_cur_he = *m0_cur_patch_cur_poly.get(m0_cur_patch_cur_poly_cur_he_idx as usize).ok_or(AT_RANGE)?; // current untransformed
                        let m0_cur_patch_cur_poly_cur_he_opp = m0.opposite(m0_cur_patch_cur_poly_cur_he);
                        let m0_cur_patch_cur_poly_cur_he_tgt = m0.target(m0_cur_patch_cur_poly_cur_he);
                        let m0_cur_patch_cur_poly_cur_he_src = m0.source(m0_cur_patch_cur_poly_cur_he);
                        let src_is_ivertex = m0_is_intersection_point(m0_cur_patch_cur_poly_cur_he_src, ps_vtx_cnt);
                        let tgt_is_ivertex = m0_is_intersection_point(m0_cur_patch_cur_poly_cur_he_tgt, ps_vtx_cnt);
                        let cur_is_last_to_be_transformed = (transformed_he_counter + 1) == n; // i.e. current he is last one to be transform
                        let m1_cur_patch_cur_poly_prev_he_idx = transformed_he_counter - 1; // note: transformed_he_counter is init to 1
                        let m1_cur_patch_cur_poly_prev_he = *m1_poly.get(m1_cur_patch_cur_poly_prev_he_idx as usize).ok_or(AT_RANGE)?; // previously transformed
                        let m1_cur_patch_cur_poly_prev_he_tgt = m1_colored.target(m1_cur_patch_cur_poly_prev_he); // transformed target of previous
                        let m1_cs_cur_patch_polygon_he_src = m1_cur_patch_cur_poly_prev_he_tgt; // known from previous halfedge
                        let mut m1_cs_cur_patch_polygon_he_tgt = m0_cur_patch_cur_poly_cur_he_tgt;
                        let mut m1_cur_patch_cur_poly_cur_he = hmesh_t::null_halfedge();

                        if cur_is_last_to_be_transformed {
                            m1_cs_cur_patch_polygon_he_tgt = m1_colored.source(m1_poly[0]);
                            if src_is_ivertex && tgt_is_ivertex {
                                // class 3 : // x-->x
                                let src_ps_edge = reg(m0_cur_patch_cur_poly_cur_he_src)?.0;
                                let tgt_ps_edge = reg(m0_cur_patch_cur_poly_cur_he_tgt)?.0;
                                let is_valid_ambiguious_interior_edge = src_ps_edge != tgt_ps_edge;
                                if is_valid_ambiguious_interior_edge {
                                    let opp = *self.m0_to_m1_ihe.get(&m0_cur_patch_cur_poly_cur_he_opp).ok_or(AT_MISSING)?;
                                    m1_cur_patch_cur_poly_cur_he = m1_colored.opposite(opp);
                                }
                            }
                        } else if !src_is_ivertex && tgt_is_ivertex {
                            // class 1 : o-->x
                            let m1_cs_cur_patch_polygon_he_opp = Self::he_instance(&m0_to_m1_he_instances, m0_cur_patch_cur_poly_cur_he_opp, cur_patch_idx);
                            let opp_is_transformed = m1_cs_cur_patch_polygon_he_opp != hmesh_t::null_halfedge();
                            if opp_is_transformed {
                                m1_cs_cur_patch_polygon_he_tgt = m1_colored.source(m1_cs_cur_patch_polygon_he_opp);
                            } else {
                                let m0_next_cs_polygon_he_index = crate::frontend::wrap_integer(m0_cur_patch_cur_poly_cur_he_idx + 1, 0, n - 1);
                                let m0_cs_next_patch_polygon_he = *m0_cur_patch_cur_poly.get(m0_next_cs_polygon_he_index as usize).ok_or(AT_RANGE)?; // next untransformed
                                let m0_cs_next_patch_polygon_he_opp = m0.opposite(m0_cs_next_patch_polygon_he);
                                let m1_cs_next_patch_polygon_he_opp = *self.m0_to_m1_ihe.get(&m0_cs_next_patch_polygon_he_opp).ok_or(AT_MISSING)?;
                                let m1_cs_next_patch_polygon_he_opp_opp = m1_colored.opposite(m1_cs_next_patch_polygon_he_opp);
                                m1_cs_cur_patch_polygon_he_tgt = m1_colored.source(m1_cs_next_patch_polygon_he_opp_opp);
                            }
                        } else if src_is_ivertex && tgt_is_ivertex {
                            // class 3 : // x-->x
                            let src_ps_edge = reg(m0_cur_patch_cur_poly_cur_he_src)?.0;
                            let tgt_ps_edge = reg(m0_cur_patch_cur_poly_cur_he_tgt)?.0;
                            let is_valid_ambiguious_interior_edge = src_ps_edge != tgt_ps_edge;
                            if is_valid_ambiguious_interior_edge {
                                let opp = *self.m0_to_m1_ihe.get(&m0_cur_patch_cur_poly_cur_he_opp).ok_or(AT_MISSING)?;
                                let opp_opp = m1_colored.opposite(opp);
                                m1_cur_patch_cur_poly_cur_he = opp_opp;
                                m1_cs_cur_patch_polygon_he_tgt = m1_colored.target(opp_opp);
                            } else {
                                // its an exterior x-->x halfedge
                                let m0_next_cs_polygon_he_index = crate::frontend::wrap_integer(m0_cur_patch_cur_poly_cur_he_idx + 1, 0, n - 1);
                                let m0_cs_next_patch_polygon_he = m0_cur_patch_cur_poly[m0_next_cs_polygon_he_index as usize]; // next untransformed
                                let m0_cs_next_patch_polygon_he_opp = m0.opposite(m0_cs_next_patch_polygon_he);
                                let m1_cs_next_patch_polygon_he_opp = *self.m0_to_m1_ihe.get(&m0_cs_next_patch_polygon_he_opp).ok_or(AT_MISSING)?;
                                let m1_cs_next_patch_polygon_he_opp_opp = m1_colored.opposite(m1_cs_next_patch_polygon_he_opp);
                                m1_cs_cur_patch_polygon_he_tgt = m1_colored.source(m1_cs_next_patch_polygon_he_opp_opp);
                            }
                        } else {
                            // class 0 or 2 i.e. o-->o or x-->o
                            if cur_is_last_to_be_transformed {
                                m1_cs_cur_patch_polygon_he_tgt = m1_colored.source(m1_poly[0]);
                            } else {
                                let opposite_patch_is_transformed = !is_ccw_patch; // ... since ccw patches are always transformed before their cw counterparts
                                if opposite_patch_is_transformed {
                                    let m1_cs_cur_patch_polygon_he_opp = Self::he_instance(&m0_to_m1_he_instances, m0_cur_patch_cur_poly_cur_he_opp, cur_patch_idx);
                                    let opp_is_transformed = m1_cs_cur_patch_polygon_he_opp != hmesh_t::null_halfedge();
                                    if opp_is_transformed {
                                        m1_cs_cur_patch_polygon_he_tgt = m1_colored.source(m1_cs_cur_patch_polygon_he_opp);
                                    } else {
                                        let m0_next_cs_polygon_he_index = crate::frontend::wrap_integer(m0_cur_patch_cur_poly_cur_he_idx + 1, 0, n - 1);
                                        let m0_cs_next_patch_polygon_he = m0_cur_patch_cur_poly[m0_next_cs_polygon_he_index as usize]; // next untransformed
                                        let m1_cs_next_patch_polygon_he = Self::he_instance(&m0_to_m1_he_instances, m0_cs_next_patch_polygon_he, cur_patch_idx);
                                        let next_is_transformed = m1_cs_next_patch_polygon_he != hmesh_t::null_halfedge();
                                        if next_is_transformed {
                                            m1_cs_cur_patch_polygon_he_tgt = m1_colored.source(m1_cs_next_patch_polygon_he);
                                        } else {
                                            let mut found_transformed_neigh_he = false;
                                            let m0_incoming_halfedges = m0.get_halfedges_around_vertex(m0_cur_patch_cur_poly_cur_he_tgt).clone();
                                            for m0_incoming_halfedge in m0_incoming_halfedges.iter().copied() {
                                                let m1_incoming_halfedge = Self::he_instance(&m0_to_m1_he_instances, m0_incoming_halfedge, cur_patch_idx);
                                                if m1_incoming_halfedge != hmesh_t::null_halfedge() {
                                                    m1_cs_cur_patch_polygon_he_tgt = m1_colored.target(m1_incoming_halfedge);
                                                    found_transformed_neigh_he = true;
                                                }
                                                if !found_transformed_neigh_he {
                                                    // the C++ looks up m0_incoming_halfedge again (not its opposite)
                                                    let m1_incoming_halfedge_opp = Self::he_instance(&m0_to_m1_he_instances, m0_incoming_halfedge, cur_patch_idx);
                                                    if m1_incoming_halfedge_opp != hmesh_t::null_halfedge() {
                                                        m1_cs_cur_patch_polygon_he_tgt = m1_colored.source(m1_incoming_halfedge_opp); // Note: using "m1.source" not "m1.target"
                                                        found_transformed_neigh_he = true;
                                                    }
                                                }
                                                if found_transformed_neigh_he {
                                                    break; // done
                                                }
                                            }
                                            if !found_transformed_neigh_he {
                                                let is_sm_interior_cs_boundary_vertex = self.sm_interior_cs_border_vertices.contains(&m0_cur_patch_cur_poly_cur_he_tgt);
                                                if !is_sm_interior_cs_boundary_vertex {
                                                    let p = *m0.vertex(m0_cur_patch_cur_poly_cur_he_tgt);
                                                    let m0_poly_he_tgt_dupl = m1_colored.add_vertex(&p);
                                                    m1_cs_cur_patch_polygon_he_tgt = m0_poly_he_tgt_dupl;
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }

                        if m1_cur_patch_cur_poly_cur_he == hmesh_t::null_halfedge() {
                            let e = m1_colored.edge_between(m1_cs_cur_patch_polygon_he_src, m1_cs_cur_patch_polygon_he_tgt, true);
                            if e != hmesh_t::null_edge() {
                                // if edge already exists
                                let h0 = m1_colored.halfedge_of_edge(e, 0);
                                if m1_colored.source(h0) == m1_cs_cur_patch_polygon_he_src {
                                    m1_cur_patch_cur_poly_cur_he = h0;
                                } else {
                                    m1_cur_patch_cur_poly_cur_he = m1_colored.halfedge_of_edge(e, 1);
                                }
                            } else {
                                m1_cur_patch_cur_poly_cur_he = m1_colored.add_edge(m1_cs_cur_patch_polygon_he_src, m1_cs_cur_patch_polygon_he_tgt);
                            }
                        }

                        m1_poly.push(m1_cur_patch_cur_poly_cur_he);
                        if m0_to_m1_he_instances.get(&m0_cur_patch_cur_poly_cur_he).is_none() {
                            m0_to_m1_he_instances.insert(&m0_cur_patch_cur_poly_cur_he, BTreeMap::new());
                        }
                        m0_to_m1_he_instances.get_mut(&m0_cur_patch_cur_poly_cur_he).expect("inserted").entry(cur_patch_idx).or_insert(m1_cur_patch_cur_poly_cur_he);
                        transformed_he_counter += 1; // next halfedge in m0_cur_patch_cur_poly
                        if transformed_he_counter == n {
                            break;
                        }
                    }
                    *m1_polygons_colored.last_mut().expect("pushed") = m1_poly;

                    patch_poly_stitching_queue.pop_front();

                    let mut patch_poly_stitching_queue_tmp: VecDeque<(hd_t, i32, i32)> = VecDeque::new();
                    for m0_cur_patch_cur_poly_cur_he in m0_cur_patch_cur_poly.iter().copied() {
                        if m0_cur_patch_cur_poly_cur_he == m0_cur_patch_cur_poly_1st_he {
                            continue; // 1
                        }
                        let src = m0.source(m0_cur_patch_cur_poly_cur_he);
                        let tgt = m0.target(m0_cur_patch_cur_poly_cur_he);
                        let is_ambiguious_interior_edge_case = m0_is_intersection_point(src, ps_vtx_cnt) && m0_is_intersection_point(tgt, ps_vtx_cnt);
                        if is_ambiguious_interior_edge_case {
                            let src_ps_edge = reg(src)?.0;
                            let tgt_ps_edge = reg(tgt)?.0;
                            let is_valid_ambiguious_interior_edge = src_ps_edge != tgt_ps_edge;
                            if is_valid_ambiguious_interior_edge {
                                continue; // 2
                            }
                        }
                        let m0_cur_patch_cur_poly_cur_he_opp = m0.opposite(m0_cur_patch_cur_poly_cur_he);
                        if let Some(patch_to_m1_he) = m0_to_m1_he_instances.get(&m0_cur_patch_cur_poly_cur_he_opp) {
                            if patch_to_m1_he.contains_key(&cur_patch_idx) {
                                continue; // 3
                            }
                        }
                        let patch_to_m1_he = m0_to_m1_he_instances.get(&m0_cur_patch_cur_poly_cur_he).ok_or(AT_MISSING)?;
                        let m1_cur_polygon_he = *patch_to_m1_he.get(&cur_patch_idx).ok_or(MAP_AT)?;
                        let m1_next_poly_seed_he = m1_colored.opposite(m1_cur_polygon_he);
                        let m0_poly_he_opp_coincident_polys = self.m0_h_to_ply.get(m0_cur_patch_cur_poly_cur_he_opp.idx()).ok_or(AT_RANGE)?.clone();
                        let mut find_iter: Option<i32> = None;
                        for poly_idx in m0_poly_he_opp_coincident_polys.iter().copied() {
                            let has_patch_winding_orientation = if is_ccw_patch { poly_idx < traced_polygon_count } else { poly_idx >= traced_polygon_count };
                            // short-circuit: the at() only when the orientation matches
                            if has_patch_winding_orientation && *self.m0_cm_poly_to_patch_idx.get(&poly_idx).ok_or(AT_MISSING)? == cur_patch_idx {
                                find_iter = Some(poly_idx);
                                break;
                            }
                        }
                        let m0_next_poly_idx = match find_iter {
                            None => continue, // opp_is_border_halfedge
                            Some(p) => p,
                        };
                        let next_poly = &self.m0_polygons[m0_next_poly_idx as usize];
                        let m0_next_poly_he_idx = next_poly.iter().position(|h| *h == m0_cur_patch_cur_poly_cur_he_opp).unwrap_or(next_poly.len()) as i32;
                        let poly_is_already_in_tmp_queue = patch_poly_stitching_queue_tmp.iter().rev().any(|e| e.1 == m0_next_poly_idx);
                        if !poly_is_already_in_tmp_queue {
                            let k = (m0_next_poly_idx - traced_sm_polygon_count) as usize;
                            let poly_is_already_in_maqueued = m0_poly_already_enqueued[k];
                            if !poly_is_already_in_maqueued {
                                patch_poly_stitching_queue_tmp.push_back((m1_next_poly_seed_he, m0_next_poly_idx, m0_next_poly_he_idx));
                                m0_poly_already_enqueued[k] = true;
                            }
                        }
                        let m0_cur_poly_cur_he_tgt = m0.target(m0_cur_patch_cur_poly_cur_he);
                        let tgt_is_original_vtx = !m0_is_intersection_point(m0_cur_poly_cur_he_tgt, ps_vtx_cnt);
                        if tgt_is_original_vtx {
                            let m1_cur_poly_cur_he_tgt = m1_colored.target(m1_cur_polygon_he);
                            if m1_to_m0_cm_ovtx_colored.count(&m1_cur_poly_cur_he_tgt) == 0 {
                                *m1_to_m0_cm_ovtx_colored.entry(&m1_cur_poly_cur_he_tgt) = m0_cur_poly_cur_he_tgt;
                            }
                        }
                    }
                    while let Some(elem) = patch_poly_stitching_queue_tmp.pop_front() {
                        patch_poly_stitching_queue.push_back(elem); // add
                    }
                    // (the exhaustive arms' extract_connected_components: Err above)
                    self.global_cm_poly_stitch_counter += 1;
                    if patch_poly_stitching_queue.is_empty() {
                        break;
                    }
                }
            }

            self.color_to_m1.insert(color_id, m1_colored);
            self.color_to_m0_to_m1_he_instances.insert(color_id, m0_to_m1_he_instances);
            self.color_to_m1_polygons.insert(color_id, m1_polygons_colored);
            self.color_to_m0_to_m1_face.insert(color_id, m0_to_m1_face_colored);
            self.color_to_m1_to_m0_face.insert(color_id, m1_to_m0_face_colored);
            self.colour_to_m1_to_m0_cm_ovtx.insert(color_id, m1_to_m0_cm_ovtx_colored);
        }
        Ok(())
    }
    /// kernel.cpp 10552-10696: the clears after the stitching; for fully sealed fragments (not the
    /// exhaustive ones), each stitched colour's sealed components (`extract_connected_components`
    /// on that colour's m1 and stitched polygons); then every component saved in
    /// `output.connected_components` by its location and its colour's patch location
    pub fn save_connected_components(&mut self, output: &mut output_t) -> Result<(), kernel_exception_t> {
        const MAP_AT: kernel_exception_t = kernel_exception_t("map::at: key not found");
        let input = self.input;
        self.m0_cm_poly_to_patch_idx.clear();
        self.m0_polygons.clear();
        self.m0_h_to_ply.clear();
        self.m0_to_m1_ihe.clear();
        self.m1_polygons.clear();
        self.patches.clear();
        self.patch_to_seed_interior_ihalfedge_idx.clear();
        self.patch_to_seed_poly_idx.clear();
        self.color_to_patch.clear();
        self.sm_interior_cs_border_vertices.clear();
        self.color_to_m0_to_m1_he_instances.clear();

        let mut color_to_separated_connected_ccsponents: BTreeMap<u8, BTreeMap<usize, Vec<(Rc<hmesh_t>, connected_component_info_t)>>> = BTreeMap::new();
        for c in self.color_to_separated_connected_ccsponents_keys.iter() {
            color_to_separated_connected_ccsponents.insert(*c, BTreeMap::new());
        }

        let user_wants_fully_sealed_fragments_any = input.keep_fragments_sealed_inside || input.keep_fragments_sealed_outside;
        let user_wants_even_partially_sealed_fragments_any = input.keep_fragments_sealed_inside_exhaustive || input.keep_fragments_sealed_outside_exhaustive;
        if user_wants_fully_sealed_fragments_any && !user_wants_even_partially_sealed_fragments_any {
            for (color_label, separated_sealed_ccs) in color_to_separated_connected_ccsponents.iter_mut() {
                let m1_colored = self.color_to_m1.get(color_label).ok_or(MAP_AT)?;
                let m1_polygons_colored = self.color_to_m1_polygons.get(color_label).ok_or(MAP_AT)?;
                let m1_to_m0_sm_ovtx_colored = self.color_to_m1_to_m0_sm_ovtx.get(color_label).ok_or(MAP_AT)?;
                let m1_to_m0_cm_ovtx_colored = self.colour_to_m1_to_m0_cm_ovtx.get(color_label).ok_or(MAP_AT)?;
                let m1_to_m0_face_colored = self.color_to_m1_to_m0_face.get(color_label).ok_or(MAP_AT)?;
                extract_connected_components(
                    separated_sealed_ccs,
                    m1_colored,
                    0,
                    m1_polygons_colored,
                    &self.sm_polygons_below_cs,
                    &self.sm_polygons_above_cs,
                    &self.m1_vertex_to_seam_flag,
                    m1_to_m0_sm_ovtx_colored,
                    m1_to_m0_cm_ovtx_colored,
                    m1_to_m0_face_colored,
                    &self.m0_to_ps_vtx,
                    &self.m0_to_ps_face,
                    &self.ps_to_sm_vtx,
                    &self.ps_to_sm_face,
                    &self.ps_to_cm_vtx,
                    &self.ps_to_cm_face,
                    self.sm_vtx_cnt,
                    self.sm_face_count,
                    input.populate_vertex_maps,
                    input.populate_face_maps,
                    input.keep_fragments_below_cutmesh,
                    input.keep_fragments_above_cutmesh,
                    input.keep_fragments_partially_cut,
                )?;
            }
        }

        self.sm_polygons_below_cs.clear(); // free
        self.sm_polygons_above_cs.clear();
        self.m1_vertex_to_seam_flag.clear();
        self.color_to_m1.clear();
        self.color_to_m1_polygons.clear();

        let mut idx = 0;
        for (color_label, separated_sealed_ccs) in color_to_separated_connected_ccsponents.into_iter() {
            let patch_location = *self.patch_color_label_to_location.get(&color_label).ok_or(MAP_AT)?;
            for (_, cc_instances) in separated_sealed_ccs.into_iter() {
                for (mesh, info) in cc_instances.into_iter() {
                    if self.input.verbose {
                        // const int idx = (int)std::distance(cc_instances.begin(), cc_instance_iter);
                        dump_mesh(&mesh, &format!("cc{}.{}.{}", idx, to_string_frag_location(info.location), to_string_patch_location(patch_location)));
                        idx += 1;
                    }
                    let omi = output_mesh_info_t { mesh, seam_vertices: info.seam_vertices, data_maps: info.data_maps };
                    output.connected_components.entry(info.location).or_default().entry(patch_location).or_default().push(Rc::new(omi));
                }
            }
        }
        self.patch_color_label_to_location.clear(); // free
        Ok(())
    }
}

/// kernel.cpp 1558-10696, `dispatch(output, input)`: the stages of [`dispatch_t`] in their order;
/// `Err` where the kernel throws (a `SAFE_ACCESS` miss), or for the exhaustive sealing flags,
/// whose arms are not ported (preproc never sets them, preproc.cpp 1349-1350). `output.status` is the kernel's
/// status on return.
pub fn dispatch(output: &mut output_t, input: &input_t) -> Result<(), kernel_exception_t> {
    let mut d = dispatch_t::new(output, input);
    d.check_meshes_closed();
    d.create_ps();
    d.create_m0();
    d.prepare_edge_to_face_pairs();
    d.build_edge_bounding_boxes();
    d.cull_redundant_edge_face_pairs();
    if !d.compute_intersecting_face_properties(output) {
        return Ok(());
    }
    if !d.calculate_intersection_points(output) {
        return Ok(());
    }
    if !d.create_edges_with_intersection_points(output) {
        return Ok(());
    }
    d.find_cut_paths();
    d.infer_cutpath_info();
    if !d.detect_floating_polygons(output) {
        return Ok(());
    }
    d.create_polygon_exterior_edges_many_vertices();
    d.create_polygon_exterior_edges_few_vertices();
    d.clip_polygons()?;
    if !d.mark_seam_edges(output)? {
        return Ok(());
    }
    d.map_halfedges_to_polygons();
    d.find_exterior_cut_mesh_polygons()?;
    d.find_source_mesh_polygons_above_below()?;
    d.map_source_mesh_ihalfedges_to_bool()?;
    d.create_m1();
    d.map_m0_to_m1_halfedges()?;
    d.m0_source_mesh_set_next();
    d.source_mesh_partitioning()?;
    d.update_traced_polygons()?;
    if !d.mark_seam_edges_m1(output)? {
        return Ok(());
    }
    d.find_primary_halfedges()?;
    d.build_patch_graphs()?;
    d.find_non_duplicated_cut_mesh_vertices()?;
    d.infer_patch_color_to_location()?;
    d.create_reversed_patches()?;
    d.merge_opposite_color_patches()?;
    if !d.save_patches(output)? {
        return Ok(());
    }
    d.create_reversed_patch_seed_variables()?;
    d.stitching()?;
    d.save_connected_components(output)
}
