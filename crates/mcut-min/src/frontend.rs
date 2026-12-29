//! mcut's source/frontend.cpp, as far as ported: `triangulate_face` (the triangulation of one face
//! of a connected component that `mcGetConnectedComponentData(..FACE_TRIANGULATION..)` returns).
//!
//! The `context_uptr->dbg_cb(...)` calls report through [`context_debug_t::dbg_cb`]: nothing for a
//! context made with flags 0, as MeshBoolean.cpp's (frontend.h 809), the library's messages for
//! one made with `MC_DEBUG`.

use std::collections::{BTreeMap, HashSet};

use crate::cdt::cdt::{check_topology, find_duplicates};
use crate::cdt::triangulate::{triangulator_t, vertex_insertion_order_t};
use crate::cdt::utils::{ccw, cw, edge_t, get_opposite_neighbour_from_vertex, NULL_NEIGHBOUR};
use crate::hmesh::{face_descriptor_t, halfedge_descriptor_t, hmesh_t, vertex_descriptor_t};
use crate::math::{compute_polygon_plane_coefficients, compute_segment_intersection, length, project_to_2d, sign, squared_length, Sign_t, Vec2, Vec3};

/// utils.h 102-111, `wrap_integer(x, lo, hi)`
pub fn wrap_integer(mut x: i32, lo: i32, hi: i32) -> i32 {
    let range_size = hi - lo + 1;
    if x < lo {
        x += range_size * ((lo - x) / range_size + 1);
    }
    lo + (x - lo) % range_size
}

fn sub2(a: &Vec2, b: &Vec2) -> Vec2 {
    [a[0] - b[0], a[1] - b[1]]
}

fn add2(a: &Vec2, b: &Vec2) -> Vec2 {
    [a[0] + b[0], a[1] + b[1]]
}

fn mul2(a: &Vec2, s: f64) -> Vec2 {
    [a[0] * s, a[1] * s]
}

/// math.h 479-483, `normalize(vec2)`: `v / length(v)`
fn normalize2(v: &Vec2) -> Vec2 {
    let l = length(v);
    [v[0] / l, v[1] / l]
}

/// frontend.cpp 950-1761, `triangulate_face(cc_face_triangulation, context, cc_face_vcount,
/// cc_face_vertices, cc, cc_face_iter)`: the face projected to 2D (reversed when the projection
/// flips it), duplicate points nudged apart, a constrained Delaunay triangulation of its boundary,
/// then its triangles appended (as face-vertex indices) in the order of a flood fill from the
/// triangle at the first fixed edge (or the edge shared with the first neighbouring face), each
/// oriented to agree with the neighbouring faces ("wot", the winding-order test mesh).
///
/// The CDT's `std::runtime_error`s, which the C++ lets out of the function, are returned as `Err`.
pub fn triangulate_face(
    cc_face_triangulation: &mut Vec<u32>,
    context_uptr: &mut context_debug_t,
    cc_face_vcount: u32,
    cc_face_vertices: &[vertex_descriptor_t],
    cc: &hmesh_t,
    cc_face_iter: face_descriptor_t,
) -> Result<(), &'static str> {
    use crate::mcut::{MC_DEBUG_SEVERITY_HIGH, MC_DEBUG_SEVERITY_NOTIFICATION, MC_DEBUG_SOURCE_KERNEL, MC_DEBUG_TYPE_ERROR, MC_DEBUG_TYPE_OTHER};
    let n = cc_face_vcount as usize;
    let mut cc_face_vcoords3d: Vec<Vec3> = vec![[0.0; 3]; n];
    let mut cc_face_vcoords2d: Vec<Vec2> = Vec::new(); // resized by project_to_2d(...)
    let mut cc_face_edges: Vec<edge_t> = Vec::new();
    let mut cc_face_vtx_to_is_used_flag: Vec<bool> = vec![false; n];

    for i in 0..n {
        cc_face_vcoords2d.clear();
        cc_face_vcoords3d[i] = *cc.vertex(cc_face_vertices[i]);
    }

    let mut face_to_cdt_vmap: Vec<u32> = (0..cc_face_vcount).collect();
    {
        let mut cc_face_normal_vector: Vec3 = [0.0; 3];
        let mut cc_face_plane_eq_dparam = 0.0f64;
        let largest_component_of_normal = compute_polygon_plane_coefficients(&mut cc_face_normal_vector, &mut cc_face_plane_eq_dparam, &cc_face_vcoords3d, cc_face_vcount as i32);
        project_to_2d(&mut cc_face_vcoords2d, &cc_face_vcoords3d, &cc_face_normal_vector, largest_component_of_normal);

        // the projection may flip the winding order: test with the signed area
        let mut signed_area = 0.0f64;
        for i in 0..(cc_face_vcount - 2) as usize {
            let cur = cc_face_vcoords2d[i];
            let nxt = cc_face_vcoords2d[(i + 1) % n];
            let nxtnxt = cc_face_vcoords2d[(i + 2) % n];
            signed_area += crate::math::orient2d(&cur, &nxt, &nxtnxt);
        }
        let winding_order_flipped_due_to_projection = signed_area < 0.0;
        if winding_order_flipped_due_to_projection {
            cc_face_vcoords2d.reverse();
            for i in 0..cc_face_vcount as i32 {
                face_to_cdt_vmap[i as usize] = wrap_integer(-(i + 1), 0, cc_face_vcount as i32 - 1) as u32;
            }
        }
    }

    // the winding-order test mesh: the neighbouring faces (frontend.cpp 1060-1130)
    let mut wot = hmesh_t::new();
    let mut cc_to_wot_vmap: BTreeMap<vertex_descriptor_t, vertex_descriptor_t> = BTreeMap::new();
    let mut cc_seed_halfedge = hmesh_t::null_halfedge();
    let mut wot_traversed_neighbours: HashSet<face_descriptor_t> = HashSet::new();
    let cc_face_halfedges: Vec<halfedge_descriptor_t> = cc.get_halfedges_around_face(cc_face_iter).clone();
    for h in cc_face_halfedges.iter() {
        let opph = cc.opposite(*h);
        let neigh = cc.face(opph);
        let neighbour_exists = neigh != hmesh_t::null_face();
        if neighbour_exists && !wot_traversed_neighbours.contains(&neigh) {
            if cc_seed_halfedge == hmesh_t::null_halfedge() {
                cc_seed_halfedge = *h; // set once based on first neighbour
            }
            let vertices_around_neighbour = cc.get_vertices_around_face(neigh, 0);
            let mut remapped_descrs: Vec<vertex_descriptor_t> = Vec::new(); // from CC to WOT
            for v in vertices_around_neighbour.iter() {
                let w = match cc_to_wot_vmap.get(v) {
                    Some(w) => *w,
                    None => {
                        let neigh_vertex_coords = *cc.vertex(*v);
                        let woe_vdescr = wot.add_vertex(&neigh_vertex_coords);
                        cc_to_wot_vmap.insert(*v, woe_vdescr);
                        woe_vdescr
                    }
                };
                remapped_descrs.push(w);
            }
            let _nfd = wot.add_face(&remapped_descrs);
        }
        wot_traversed_neighbours.insert(neigh);
    }

    // the face's own vertices in "wot" (frontend.cpp 1132-1152)
    let mut cdt_to_wot_vmap: BTreeMap<u32, vertex_descriptor_t> = BTreeMap::new();
    let mut wot_to_cdt_vmap: BTreeMap<vertex_descriptor_t, u32> = BTreeMap::new();
    for i in 0..cc_face_vcount {
        let cc_face_vertex_descr = cc_face_vertices[i as usize];
        let w = match cc_to_wot_vmap.get(&cc_face_vertex_descr) {
            Some(w) => *w,
            None => {
                let coords = cc_face_vcoords3d[i as usize];
                let vd = wot.add_vertex(&coords);
                cc_to_wot_vmap.insert(cc_face_vertex_descr, vd);
                vd
            }
        };
        cdt_to_wot_vmap.insert(i, w);
        wot_to_cdt_vmap.insert(w, i);
    }

    // duplicate points (frontend.cpp 1155-1400)
    let duplicates_info_pre = find_duplicates(&cc_face_vcoords2d);
    let have_duplicates = !duplicates_info_pre.duplicates.is_empty();
    if have_duplicates {
        for dup in duplicates_info_pre.duplicates.iter() {
            let perturbed_dvertex_id = *dup as u32 as i32;
            let prev_vtx_id = wrap_integer(perturbed_dvertex_id - 1, 0, cc_face_vcount as i32 - 1) as u32;
            let next_vtx_id = wrap_integer(perturbed_dvertex_id + 1, 0, cc_face_vcount as i32 - 1) as u32;
            let other_dvertex_id = duplicates_info_pre.mapping[perturbed_dvertex_id as usize] as u32 as i32;

            let perturbed_dvertex_coords = cc_face_vcoords2d[perturbed_dvertex_id as usize];
            let prev_vtx_coords = cc_face_vcoords2d[prev_vtx_id as usize];
            let next_vtx_coords = cc_face_vcoords2d[next_vtx_id as usize];

            let to_prev = sub2(&prev_vtx_coords, &perturbed_dvertex_coords);
            let to_next = sub2(&next_vtx_coords, &perturbed_dvertex_coords);

            let same_as_prev = other_dvertex_id as u32 == prev_vtx_id;
            let same_as_next = next_vtx_id == other_dvertex_id as u32;
            let have_adjacent_duplicates = same_as_prev || same_as_next;

            if have_adjacent_duplicates {
                let shiftby = if same_as_prev { to_next } else { to_prev };
                cc_face_vcoords2d[perturbed_dvertex_id as usize] = add2(&perturbed_dvertex_coords, &mul2(&shiftby, 0.5));
            } else {
                // case of partial cut
                let orient2d_res = crate::math::orient2d(&perturbed_dvertex_coords, &next_vtx_coords, &prev_vtx_coords);
                let orient2d_sgn = sign(orient2d_res);
                let to_prev_sqr_len = squared_length(&to_prev);
                let to_next_sqr_len = squared_length(&to_next);
                let flip: i32 = if orient2d_sgn == Sign_t::ON_NEGATIVE_SIDE { -1 } else { 1 };
                let mut perturbation_vector = mul2(&[(to_prev[0] + to_next[0]) / 2.0, (to_prev[1] + to_next[1]) / 2.0], flip as f64);

                let errbound: f64 = 1e-2;
                let incident_edges_are_parallel = orient2d_res.abs() <= errbound.abs();
                if incident_edges_are_parallel {
                    let mut edge_vec: Vec2 = [-to_prev[0], -to_prev[1]];
                    if to_prev_sqr_len > to_next_sqr_len {
                        edge_vec = to_next; // pick shortest (NOTE: "to_next" is already in CCW dir)
                    }
                    let edge_vec_rotated90: Vec2 = [-edge_vec[1], edge_vec[0]];
                    perturbation_vector = edge_vec_rotated90;
                }

                let perturbation_dir = normalize2(&perturbation_vector);

                let mut largest_sqrd_length = -1.0f64;
                for i in 0..n {
                    let a = cc_face_vcoords2d[i];
                    for j in 0..n {
                        if i == j {
                            continue; // skip -> comparison is redundant
                        }
                        let b = cc_face_vcoords2d[j];
                        let sqrd_length = squared_length(&sub2(&b, &a));
                        // std::max(sqrd_length, largest): (largest < sqrd_length) ? sqrd_length : largest
                        largest_sqrd_length = if sqrd_length < largest_sqrd_length { largest_sqrd_length } else { sqrd_length };
                    }
                }

                let shift_len = largest_sqrd_length.sqrt();
                let shift = mul2(&perturbation_dir, shift_len);

                let mut intersection_point_on_edge = add2(&perturbed_dvertex_coords, &shift); // some location potentially outside of polygon
                {
                    let seg_start = perturbed_dvertex_coords;
                    let seg_end = add2(&perturbed_dvertex_coords, &shift);
                    let mut segment_min_tval = 1.0f64;
                    for i in 0..cc_face_vcount {
                        let edge_start_idx = i;
                        let edge_end_idx = (i + 1) % cc_face_vcount;
                        if (edge_start_idx == perturbed_dvertex_id as u32 || edge_end_idx == perturbed_dvertex_id as u32)
                            || (edge_start_idx == other_dvertex_id as u32 || edge_end_idx == other_dvertex_id as u32)
                        {
                            continue; // impossible to properly intersect incident edges
                        }
                        let edge_start_coords = cc_face_vcoords2d[edge_start_idx as usize];
                        let edge_end_coords = cc_face_vcoords2d[edge_end_idx as usize];
                        let mut segment_tval = 0.0f64; // parameter along segment
                        let mut edge_tval = 0.0f64; // parameter along current edge
                        let mut ipoint: Vec2 = [0.0; 2]; // intersection point between segment and current edge
                        let result = compute_segment_intersection(&seg_start, &seg_end, &edge_start_coords, &edge_end_coords, &mut ipoint, &mut segment_tval, &mut edge_tval);
                        if result == b'1' && segment_min_tval > segment_tval {
                            // we have an clear intersection point
                            segment_min_tval = segment_tval;
                            intersection_point_on_edge = ipoint;
                        } else if result == b'e' || result == b'v' {
                            let sqr_dist_to_edge_start = squared_length(&sub2(&edge_start_coords, &seg_start));
                            let sqr_dist_to_edge_end = squared_length(&sub2(&edge_end_coords, &seg_start));
                            let mut sqr_dist_to_closest = sqr_dist_to_edge_start;
                            let mut ipoint_closest = edge_start_coords;
                            if sqr_dist_to_edge_start > sqr_dist_to_edge_end {
                                sqr_dist_to_closest = sqr_dist_to_edge_end;
                                ipoint_closest = edge_end_coords;
                            }
                            segment_tval = sqr_dist_to_closest.sqrt() / shift_len;
                            if segment_min_tval > segment_tval {
                                segment_min_tval = segment_tval;
                                intersection_point_on_edge = ipoint_closest; // closest point
                            }
                        }
                    }
                }

                let revised_perturbation_vector = sub2(&intersection_point_on_edge, &perturbed_dvertex_coords);
                let revised_perturbation_len = length(&revised_perturbation_vector);
                let scale = errbound * revised_perturbation_len;
                let displacement = mul2(&perturbation_dir, scale);
                cc_face_vcoords2d[perturbed_dvertex_id as usize] = add2(&perturbed_dvertex_coords, &displacement);
            }
        }
    }

    for i in 0..cc_face_vcount {
        cc_face_edges.push(edge_t::new(i, (i + 1) % cc_face_vcount));
    }

    let duplicates_info_post = find_duplicates(&cc_face_vcoords2d);
    if !duplicates_info_post.duplicates.is_empty() {
        // This should not happen! (frontend.cpp 1486-1492)
        context_uptr.dbg_cb(MC_DEBUG_SOURCE_KERNEL, MC_DEBUG_TYPE_ERROR, 0, MC_DEBUG_SEVERITY_HIGH, &format!("face f{} has duplicate vertices that could not be resolved (bug)", cc_face_iter.0));
        return Ok(()); // skip to next face (will leave a hole in the output)
    }

    let mut cdt = triangulator_t::new(vertex_insertion_order_t::AS_GIVEN);
    cdt.insert_vertices(&cc_face_vcoords2d)?; // potentially perturbed (if duplicates exist)
    cdt.insert_edges(&cc_face_edges)?;
    cdt.erase_outer_triangles(); // do the constrained delaunay triangulation

    if !check_topology(&cdt) {
        // frontend.cpp 1504-1511
        context_uptr.dbg_cb(MC_DEBUG_SOURCE_KERNEL, MC_DEBUG_TYPE_OTHER, 0, MC_DEBUG_SEVERITY_NOTIFICATION, &format!("triangulation on face f{} has invalid topology", cc_face_iter.0));
        return Ok(());
    }
    if cdt.triangles.is_empty() {
        // frontend.cpp 1514-1520
        context_uptr.dbg_cb(MC_DEBUG_SOURCE_KERNEL, MC_DEBUG_TYPE_OTHER, 0, MC_DEBUG_SEVERITY_NOTIFICATION, &format!("triangulation on face f{} produced zero faces", cc_face_iter.0));
        return Ok(());
    }

    let cc_face_triangle_count = cdt.triangles.len() as u32;
    let mut vertex_to_triangle_map: Vec<Vec<u32>> = vec![Vec::new(); n];
    for i in 0..cc_face_triangle_count {
        let triangle = cdt.triangles[i as usize];
        for j in 0..3 {
            let cdt_vertex_id = triangle.vertices[j];
            let cc_face_vertex_id = face_to_cdt_vmap[cdt_vertex_id as usize];
            vertex_to_triangle_map[cc_face_vertex_id as usize].push(i);
        }
    }

    let fixed_edges = cdt.fixed_edges.keys(); // libc++'s iteration order
    let mut fixed_edge = fixed_edges[0];
    let have_seed_halfedge = cc_seed_halfedge != hmesh_t::null_halfedge();
    if have_seed_halfedge {
        let cc_seed_halfedge_src = cc.source(cc_seed_halfedge);
        let cc_seed_halfedge_tgt = cc.target(cc_seed_halfedge);
        let woe_src = cc_to_wot_vmap[&cc_seed_halfedge_src];
        let cdt_src = wot_to_cdt_vmap[&woe_src];
        let woe_tgt = cc_to_wot_vmap[&cc_seed_halfedge_tgt];
        let cdt_tgt = wot_to_cdt_vmap[&woe_tgt];
        fixed_edge = *fixed_edges
            .iter()
            .find(|e| (e.v1() == cdt_src && e.v2() == cdt_tgt) || (e.v2() == cdt_src && e.v1() == cdt_tgt))
            .expect("frontend.cpp 1567: the seed halfedge's edge is fixed");
    }
    let fixed_edge_vtx0_id = fixed_edge.v1();
    let fixed_edge_vtx1_id = fixed_edge.v2();

    let fixed_edge_vtx0_tris = &vertex_to_triangle_map[fixed_edge_vtx0_id as usize];
    let fixed_edge_vtx1_tris = &vertex_to_triangle_map[fixed_edge_vtx1_id as usize];
    let mut fix_edge_seed_triangle = NULL_NEIGHBOUR;
    for it in fixed_edge_vtx0_tris.iter() {
        if *it == NULL_NEIGHBOUR {
            continue;
        }
        if fixed_edge_vtx1_tris.contains(it) {
            fix_edge_seed_triangle = *it; // found
            break;
        }
    }

    let mut seeds: Vec<u32> = vec![fix_edge_seed_triangle];
    let mut traversed: HashSet<u32> = HashSet::new();
    while let Some(curr_triangle_id) = seeds.pop() {
        traversed.insert(curr_triangle_id); // those we have walked
        let triangle = cdt.triangles[curr_triangle_id as usize];
        let triangle_vertex_count = 3usize;
        let mut remapped_triangle: Vec<vertex_descriptor_t> = vec![hmesh_t::null_vertex(); triangle_vertex_count];
        for i in 0..triangle_vertex_count {
            let cdt_vertex_id = triangle.vertices[i];
            let cc_face_vertex_id = face_to_cdt_vmap[cdt_vertex_id as usize];
            cc_face_vtx_to_is_used_flag[cc_face_vertex_id as usize] = true;
            remapped_triangle[i] = *cdt_to_wot_vmap.entry(cc_face_vertex_id).or_default();
            cc_face_triangulation.push(cc_face_vertex_id);
        }
        let is_insertible = wot.is_insertable(&remapped_triangle);
        if !is_insertible {
            // CDT somehow produce a triangle with reversed winding-order (i.e. CW)
            remapped_triangle.swap(0, 2);
            let nn = cc_face_triangulation.len();
            cc_face_triangulation.swap(nn - 1, nn - 3); // reverse last added triangle's indices
        }
        let fd = wot.add_face(&remapped_triangle); // keep track of added triangles from CDT
        if fd == hmesh_t::null_face() {
            cc_face_triangulation.pop();
            cc_face_triangulation.pop();
            cc_face_triangulation.pop();
            // frontend.cpp 1706-1711
            let msg = format!("triangulation on face f{} produced invalid triangles that could not be stored", cc_face_iter.0);
            context_uptr.dbg_cb(MC_DEBUG_SOURCE_KERNEL, MC_DEBUG_TYPE_OTHER, 0, MC_DEBUG_SEVERITY_HIGH, &msg);
        }
        for i in 0..triangle_vertex_count as u32 {
            let next = triangle.vertices[ccw(i) as usize];
            let prev = triangle.vertices[cw(i) as usize];
            let query_edge = edge_t::new(next, prev);
            if cdt.fixed_edges.count(&query_edge) != 0 {
                continue; // current edge is fixed edge so there is no neighbour
            }
            let neighbour_index = triangle.neighbors[get_opposite_neighbour_from_vertex(i).expect("i < 3") as usize];
            if neighbour_index != NULL_NEIGHBOUR && !traversed.contains(&neighbour_index) {
                seeds.push(neighbour_index);
            }
        }
    }
    // Final sanity check (frontend.cpp 1744-1752)
    for i in 0..cc_face_vcount {
        if !cc_face_vtx_to_is_used_flag[i as usize] {
            context_uptr.dbg_cb(MC_DEBUG_SOURCE_KERNEL, MC_DEBUG_TYPE_OTHER, 0, MC_DEBUG_SEVERITY_HIGH, &format!("triangulation on face f{} did not use vertex v{}", cc_face_iter.0, i));
        }
    }
    Ok(())
}

/// frontend.cpp 1906-1960, `get_connected_component_data_impl_detail`'s
/// MC_CONNECTED_COMPONENT_DATA_VERTEX_DOUBLE case (threadpool arm, one block): the component's
/// vertex coordinates in vertex order
pub fn connected_component_data_vertex_double(cc: &crate::kernel::output_mesh_info_t) -> Vec<f64> {
    let mesh = &cc.mesh;
    let mut out = Vec::with_capacity(mesh.number_of_vertices() as usize * 3);
    let mut v = mesh.vertices_begin(true);
    while v != mesh.vertices_end() {
        let coords = mesh.vertex(v.deref());
        out.extend_from_slice(coords);
        v.inc();
    }
    out
}

/// frontend.cpp 1763-1795, `map_internal_inputmesh_face_idx_to_user_inputmesh_face_idx(idx, cc)`:
/// an internal input-mesh face to the user's face (through the birth-face maps of partitioned
/// faces; cut-mesh faces offset by the user's source-mesh face count)
pub fn map_internal_inputmesh_face_idx_to_user_inputmesh_face_idx(internal_inputmesh_face_idx: u32, cc: &crate::preproc::connected_component_t) -> u32 {
    let user_inputmesh_face_idx;
    let internal_input_mesh_face_idx_is_for_src_mesh = internal_inputmesh_face_idx < cc.internal_sourcemesh_face_count as u32;
    if internal_input_mesh_face_idx_is_for_src_mesh {
        user_inputmesh_face_idx = match cc.source_hmesh_child_to_usermesh_birth_face.get(&face_descriptor_t(internal_inputmesh_face_idx)) {
            Some(f) => f.0,
            None => internal_inputmesh_face_idx,
        };
    } else {
        let unoffsetted_descr = match cc.cut_hmesh_child_to_usermesh_birth_face.get(&face_descriptor_t(internal_inputmesh_face_idx)) {
            Some(f) => f.0.wrapping_sub(cc.internal_sourcemesh_face_count as u32),
            None => internal_inputmesh_face_idx.wrapping_sub(cc.internal_sourcemesh_face_count as u32),
        };
        user_inputmesh_face_idx = unoffsetted_descr.wrapping_add(cc.client_sourcemesh_face_count);
    }
    user_inputmesh_face_idx
}

/// frontend.cpp 2773-2919, the MC_CONNECTED_COMPONENT_DATA_VERTEX_MAP case (threadpool arm, one
/// block) into the caller's buffer: intersection points and partition vertices `UINT32_MAX`,
/// cut-mesh vertices offset by the user's source-mesh vertex count; `Err` without a map
pub fn connected_component_data_vertex_map(cc: &crate::preproc::connected_component_t, out: &mut [u32]) -> Result<(), &'static str> {
    let vertex_map = &cc.kernel_hmesh_data.data_maps.vertex_map;
    if vertex_map.is_empty() {
        return Err("vertex map not available");
    }
    if out.len() > vertex_map.len() {
        return Err("out of bounds memory access");
    }
    let elems_to_copy = out.len();
    for (elem_offset, internal) in vertex_map.iter().enumerate() {
        if elem_offset >= elems_to_copy {
            break;
        }
        let internal_input_mesh_vertex_idx = internal.0;
        let mut client_input_mesh_vertex_idx = u32::MAX;
        let internal_input_mesh_vertex_is_intersection_point = internal_input_mesh_vertex_idx == u32::MAX;
        if !internal_input_mesh_vertex_is_intersection_point {
            let internal_input_mesh_vertex_is_for_source_mesh = internal_input_mesh_vertex_idx < cc.internal_sourcemesh_vertex_count as u32;
            let vertex_exists_due_to_face_partitioning = if internal_input_mesh_vertex_is_for_source_mesh {
                cc.source_hmesh_new_poly_partition_vertices.get(&vertex_descriptor_t(internal_input_mesh_vertex_idx)).is_some()
            } else {
                cc.cut_hmesh_new_poly_partition_vertices.get(&vertex_descriptor_t(internal_input_mesh_vertex_idx)).is_some()
            };
            if !vertex_exists_due_to_face_partitioning {
                if !internal_input_mesh_vertex_is_for_source_mesh {
                    let without_offset = internal_input_mesh_vertex_idx.wrapping_sub(cc.internal_sourcemesh_vertex_count as u32);
                    client_input_mesh_vertex_idx = without_offset.wrapping_add(cc.client_sourcemesh_vertex_count);
                } else {
                    client_input_mesh_vertex_idx = internal_input_mesh_vertex_idx;
                }
            }
        }
        out[elem_offset] = client_input_mesh_vertex_idx;
    }
    Ok(())
}

/// frontend.cpp 2921-2997, the MC_CONNECTED_COMPONENT_DATA_FACE_MAP case (threadpool arm, one
/// block) into the caller's buffer. The threadpool arm stops one element early (`(elem_offset + 1)
/// >= elems_to_copy`, frontend.cpp 2945): the buffer's last element is never written, as in the
/// library. `Err` without a map
pub fn connected_component_data_face_map(cc: &crate::preproc::connected_component_t, out: &mut [u32]) -> Result<(), &'static str> {
    let face_map = &cc.kernel_hmesh_data.data_maps.face_map;
    if face_map.is_empty() {
        return Err("face map not available");
    }
    if out.len() > face_map.len() {
        return Err("out of bounds memory access");
    }
    let elems_to_copy = out.len();
    for (elem_offset, internal) in face_map.iter().enumerate() {
        if elem_offset + 1 >= elems_to_copy {
            break;
        }
        out[elem_offset] = map_internal_inputmesh_face_idx_to_user_inputmesh_face_idx(internal.0, cc);
    }
    Ok(())
}

/// frontend.cpp 2999-3168, the MC_CONNECTED_COMPONENT_DATA_FACE_TRIANGULATION case (threadpool
/// arm, one block): each face's vertices, a triangle as it is, a larger face through
/// `triangulate_face` with its local indices mapped back; with a face map, each triangle's user
/// face too (`cdt_face_map_cache`, which MC_CONNECTED_COMPONENT_DATA_FACE_TRIANGULATION_MAP,
/// 3307-3367, returns). Returns the index cache and the face map cache
pub fn connected_component_data_face_triangulation_and_map(context_uptr: &mut context_debug_t, cc: &crate::preproc::connected_component_t) -> Result<(Vec<u32>, Vec<u32>), &'static str> {
    let mesh = &cc.kernel_hmesh_data.mesh;
    let face_map = &cc.kernel_hmesh_data.data_maps.face_map;
    let user_requested_cdt_face_maps = !face_map.is_empty();
    let mut cdt_index_cache_local: Vec<u32> = Vec::new();
    let mut cdt_face_map_cache_local: Vec<u32> = Vec::new();
    let mut cc_face_vertices: Vec<vertex_descriptor_t> = Vec::new();
    let mut cc_face_triangulation: Vec<u32> = Vec::new();
    let mut f = mesh.faces_begin(true);
    while f != mesh.faces_end() {
        let fd = f.deref();
        f.inc();
        mesh.get_vertices_around_face_into(&mut cc_face_vertices, fd, 0);
        let cc_face_vcount = cc_face_vertices.len() as u32;
        if cc_face_vcount == 3 {
            for v in cc_face_vertices.iter() {
                cdt_index_cache_local.push(v.0);
            }
            if user_requested_cdt_face_maps {
                let internal_inputmesh_face_idx = face_map[fd.idx()].0;
                cdt_face_map_cache_local.push(map_internal_inputmesh_face_idx_to_user_inputmesh_face_idx(internal_inputmesh_face_idx, cc));
            }
        } else {
            cc_face_triangulation.clear();
            triangulate_face(&mut cc_face_triangulation, context_uptr, cc_face_vcount, &cc_face_vertices, mesh, fd)?;
            for (i, local_idx) in cc_face_triangulation.iter().enumerate() {
                cdt_index_cache_local.push(cc_face_vertices[*local_idx as usize].0);
                if user_requested_cdt_face_maps && i % 3 == 0 {
                    let internal_inputmesh_face_idx = face_map[fd.idx()].0;
                    cdt_face_map_cache_local.push(map_internal_inputmesh_face_idx_to_user_inputmesh_face_idx(internal_inputmesh_face_idx, cc));
                }
            }
        }
    }
    Ok((cdt_index_cache_local, cdt_face_map_cache_local))
}

/// frontend.cpp 2999-3168, the MC_CONNECTED_COMPONENT_DATA_FACE_TRIANGULATION case without face
/// maps (MeshBoolean.cpp asks for none): see [`connected_component_data_face_triangulation_and_map`]
pub fn connected_component_data_face_triangulation(context_uptr: &mut context_debug_t, cc: &crate::kernel::output_mesh_info_t) -> Result<Vec<u32>, &'static str> {
    let mesh = &cc.mesh;
    let mut cdt_index_cache_local: Vec<u32> = Vec::new();
    let mut cc_face_vertices: Vec<vertex_descriptor_t> = Vec::new();
    let mut cc_face_triangulation: Vec<u32> = Vec::new();
    let mut f = mesh.faces_begin(true);
    while f != mesh.faces_end() {
        let fd = f.deref();
        f.inc();
        mesh.get_vertices_around_face_into(&mut cc_face_vertices, fd, 0);
        let cc_face_vcount = cc_face_vertices.len() as u32;
        if cc_face_vcount == 3 {
            for v in cc_face_vertices.iter() {
                cdt_index_cache_local.push(v.0);
            }
        } else {
            cc_face_triangulation.clear();
            triangulate_face(&mut cc_face_triangulation, context_uptr, cc_face_vcount, &cc_face_vertices, mesh, fd)?;
            for local_idx in cc_face_triangulation.iter() {
                cdt_index_cache_local.push(cc_face_vertices[*local_idx as usize].0);
            }
        }
    }
    Ok(cdt_index_cache_local)
}

// =============================================================================================
// frontend.h's process objects (contexts, events, the connected components a context holds) and
// frontend.cpp's `*_impl` functions behind the `mc*` entry points MeshBoolean.cpp calls
// (mcut.rs holds the entry points). The library runs each enqueued command on a manager thread
// and `mcDispatch` / `mcGet*` wait for its event at once (mcut.cpp 525-575, 705-726, 777-800):
// here the command runs on the caller's thread before the event is waited on, which is the same
// sequence for a caller that never enqueues without waiting, as MeshBoolean.cpp.
// =============================================================================================

/// A C++ exception the library's entry points catch (frontend.h 57-77,
/// `CATCH_POSSIBLE_EXCEPTIONS`): each kind becomes its McResult.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum api_exception_t {
    /// `std::invalid_argument`: MC_INVALID_VALUE
    invalid_argument(String),
    /// `std::runtime_error`: MC_INVALID_OPERATION
    runtime_error(String),
    /// `std::logic_error` (and `std::out_of_range` from `.at()`): MC_RESULT_MAX_ENUM
    logic_error(String),
}

impl api_exception_t {
    /// frontend.h 57-77: the McResult of the exception
    pub fn result(&self) -> crate::mcut::McResult {
        use crate::mcut::*;
        match self {
            api_exception_t::invalid_argument(_) => MC_INVALID_VALUE,
            api_exception_t::runtime_error(_) => MC_INVALID_OPERATION,
            api_exception_t::logic_error(_) => MC_RESULT_MAX_ENUM,
        }
    }
    /// `e.what()`
    pub fn what(&self) -> &str {
        match self {
            api_exception_t::invalid_argument(s) | api_exception_t::runtime_error(s) | api_exception_t::logic_error(s) => s,
        }
    }
}

/// mcut.h 1114, `pfn_mcDebugOutput_CALLBACK`: source, type, id, severity, length, message, user
/// parameter (the user pointer as an integer)
pub type pfn_mcDebugOutput_CALLBACK = fn(crate::mcut::McDebugSource, crate::mcut::McDebugType, u32, crate::mcut::McDebugSeverity, usize, &str, usize);

/// mcut.h 462-463, `McConnectedComponentFaceWindingOrder`
pub const MC_CONNECTED_COMPONENT_FACE_WINDING_ORDER_AS_GIVEN: u32 = 1 << 0;
/// mcut.h 463
pub const MC_CONNECTED_COMPONENT_FACE_WINDING_ORDER_REVERSED: u32 = 1 << 1;

/// frontend.h 195-240, `connected_component_t`'s handle and query caches around the data its
/// subclasses carry ([`crate::preproc::connected_component_t`])
#[derive(Debug, Clone)]
pub struct context_connected_component_t {
    /// frontend.h 201, `m_user_handle`
    pub m_user_handle: crate::mcut::McConnectedComponent,
    /// the members of `fragment_cc_t` / `patch_cc_t` / `seam_cc_t` / `input_cc_t` and the base's
    /// kernel data and maps
    pub data: crate::preproc::connected_component_t,
    /// frontend.h 233-238: the FACE_TRIANGULATION caches
    pub cdt_index_cache: Vec<u32>,
    pub cdt_index_cache_initialized: bool,
    pub cdt_face_map_cache: Vec<u32>,
    pub cdt_face_map_cache_initialized: bool,
    /// frontend.h 238-255 (`MCUT_WITH_COMPUTE_HELPER_THREADPOOL`): the FACE_SIZE and
    /// FACE_ADJACENT_FACE_SIZE caches the FACE and FACE_ADJACENT_FACE queries fill
    pub face_sizes_cache: Vec<u32>,
    pub face_sizes_cache_initialized: bool,
    pub face_adjacent_faces_size_cache: Vec<u32>,
    pub face_adjacent_faces_size_cache_initialized: bool,
}

/// frontend.h 456-800, `context_t`: the members the entry points MeshBoolean.cpp calls read or
/// write (no manager or helper threads: see the top of this section)
#[derive(Debug, Clone)]
pub struct context_t {
    /// frontend.h 576
    pub m_user_handle: crate::mcut::McContext,
    /// frontend.h 479
    pub m_flags: crate::mcut::McFlags,
    /// frontend.h 483 (MC_CONNECTED_COMPONENT_FACE_WINDING_ORDER_AS_GIVEN, 522)
    pub m_connected_component_winding_order: u32,
    /// frontend.h 588, `connected_components`: a list, its front first
    pub connected_components: Vec<context_connected_component_t>,
    /// frontend.h 771-843: the debug members and `dbg_cb`
    pub dbg: context_debug_t,
}

impl context_t {
    /// frontend.h 517-530, the constructor's members as far as ported: the handle, the flags,
    /// the default winding order, no connected component, the debug members at their defaults
    pub fn new(m_user_handle: crate::mcut::McContext, flags: crate::mcut::McFlags) -> Self {
        context_t {
            m_user_handle,
            m_flags: flags,
            m_connected_component_winding_order: MC_CONNECTED_COMPONENT_FACE_WINDING_ORDER_AS_GIVEN,
            connected_components: Vec::new(),
            dbg: context_debug_t::new(flags),
        }
    }

    /// frontend.h 542-545, `get_flags()`
    pub fn get_flags(&self) -> crate::mcut::McFlags {
        self.m_flags
    }

    /// frontend.h 786-791, `set_debug_callback_data(cb, data_ptr)`
    pub fn set_debug_callback_data(&mut self, cb: Option<pfn_mcDebugOutput_CALLBACK>, data_ptr: usize) {
        self.dbg.set_debug_callback_data(cb, data_ptr);
    }

    /// frontend.h 803-843, `dbg_cb(source, type, id, severity, message)`
    pub fn dbg_cb(&mut self, source: crate::mcut::McDebugSource, type_: crate::mcut::McDebugType, id: u32, severity: crate::mcut::McDebugSeverity, message: &str) {
        self.dbg.dbg_cb(source, type_, id, severity, message);
    }
}

/// frontend.h 793-798, `context_t::debug_log_msg_t`: one message of the context's internal log
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct debug_log_msg_t {
    pub source: crate::mcut::McDebugSource,
    pub type_: crate::mcut::McDebugType,
    pub severity: crate::mcut::McDebugSeverity,
    pub str: String,
}

/// frontend.h 771-843: `context_t`'s debug members with `set_debug_callback_data` and `dbg_cb`,
/// as a struct of their own (`context_t::dbg`): the functions that report (`preproc`,
/// `client_input_arrays_to_hmesh`, `check_input_mesh`, `triangulate_face`) take it as their
/// `context_ptr` / `context_uptr`, so the context's connected components can be borrowed beside
/// it. `m_flags` is the context's creation flags again (set once, frontend.h 520).
///
/// The callback is called while the thread's contexts are borrowed: a callback that calls back
/// into the `mc*` entry points panics (MeshBoolean.cpp's `mcDebugOutput` only logs).
#[derive(Debug, Clone)]
pub struct context_debug_t {
    /// frontend.h 479, `m_flags` (the context creation flags)
    pub m_flags: crate::mcut::McFlags,
    /// frontend.h 773-775, `debugCallback`, `debugCallbackUserParam`
    pub debug_callback: Option<pfn_mcDebugOutput_CALLBACK>,
    pub debug_callback_user_param: usize,
    /// frontend.h 779-783 (0 at creation, 524-526)
    pub dbg_callback_bitfield_source: u32,
    pub dbg_callback_bitfield_type: u32,
    pub dbg_callback_bitfield_severity: u32,
    /// frontend.h 784, `dbgCallbackAllowAsyncCalls = true` (nothing in the library changes it)
    pub dbg_callback_allow_async_calls: bool,
    /// frontend.h 800, `m_debug_logs`: the messages logged while no callback is set
    pub m_debug_logs: Vec<debug_log_msg_t>,
}

impl context_debug_t {
    /// The members as `context_t`'s constructor leaves them (frontend.h 517-530, 773-784)
    pub fn new(flags: crate::mcut::McFlags) -> Self {
        context_debug_t {
            m_flags: flags,
            debug_callback: None,
            debug_callback_user_param: 0,
            dbg_callback_bitfield_source: 0,
            dbg_callback_bitfield_type: 0,
            dbg_callback_bitfield_severity: 0,
            dbg_callback_allow_async_calls: true,
            m_debug_logs: Vec::new(),
        }
    }

    /// frontend.h 542-545, `get_flags()`
    pub fn get_flags(&self) -> crate::mcut::McFlags {
        self.m_flags
    }

    /// frontend.h 786-791, `set_debug_callback_data(cb, data_ptr)`
    pub fn set_debug_callback_data(&mut self, cb: Option<pfn_mcDebugOutput_CALLBACK>, data_ptr: usize) {
        self.debug_callback = cb;
        self.debug_callback_user_param = data_ptr;
    }

    /// frontend.h 803-843, `dbg_cb(source, type, id, severity, message)`: only a context created
    /// with MC_DEBUG reports; a message whose source, type and severity each have a bit of the
    /// bitfields `mcDebugMessageControl` set goes to the user's callback, or, without a callback,
    /// to the internal log (the mutex is not taken: `dbgCallbackAllowAsyncCalls` is true)
    pub fn dbg_cb(&mut self, source: crate::mcut::McDebugSource, type_: crate::mcut::McDebugType, id: u32, severity: crate::mcut::McDebugSeverity, message: &str) {
        if self.m_flags & crate::mcut::MC_DEBUG != 0 {
            // information logged only during debug mode
            // can we log this type of message? (based on user preferences via mcDebugMessageControl)
            let can_log = (source & self.dbg_callback_bitfield_source) != 0 && (type_ & self.dbg_callback_bitfield_type) != 0 && (severity & self.dbg_callback_bitfield_severity) != 0;
            if can_log {
                if let Some(debug_callback) = self.debug_callback {
                    // user gave us a callback function pointer
                    debug_callback(source, type_, id, severity, message.len(), message, self.debug_callback_user_param);
                } else {
                    // write to the internal log
                    self.m_debug_logs.push(debug_log_msg_t { source, type_, severity, str: message.to_string() });
                }
            }
        }
    }
}

/// frontend.h 300-440, `event_t`: its handle and the status its command finished with
#[derive(Debug, Clone, Copy)]
pub struct event_t {
    pub m_user_handle: usize,
    pub m_runtime_exec_status: crate::mcut::McResult,
}

/// frontend.cpp 17-24: the process's objects (`g_objects_counter` with its once-flag, `g_events`,
/// `g_contexts`). Kept per thread: a handle is only an identity (its value never reaches a
/// result) and a context is used on the thread that made it, as MeshBoolean.cpp does.
#[derive(Debug, Default)]
pub struct globals_t {
    pub g_objects_counter: usize,
    pub g_objects_counter_initialized: bool,
    pub g_events: Vec<event_t>,
    pub g_contexts: Vec<context_t>,
}

thread_local! {
    static GLOBALS: std::cell::RefCell<globals_t> = std::cell::RefCell::new(globals_t::default());
}

/// `g_objects_counter.fetch_add(1)` (the counter starts at 0xDECAF, frontend.cpp 42)
fn next_object_handle(g: &mut globals_t) -> usize {
    if !g.g_objects_counter_initialized {
        g.g_objects_counter_initialized = true;
        g.g_objects_counter = 0xDECAF;
    }
    let h = g.g_objects_counter;
    g.g_objects_counter += 1;
    h
}

/// `g_contexts.find_first_if(handle)`
fn find_context(g: &mut globals_t, handle: crate::mcut::McContext) -> Option<&mut context_t> {
    g.g_contexts.iter_mut().find(|c| c.m_user_handle == handle)
}

/// frontend.h 627-761, `prepare_and_submit_API_task` for a command with an empty wait list, run
/// at once: the event (a handle from the counter, pushed to the front of `g_events`), the command
/// in a `try` whose exception becomes the event's status (731-751: a message with no status set is
/// MC_INVALID_VALUE; the library prints it to stderr as `operator()(...) -> <what> (EventID=<p>)`).
fn prepare_and_submit_api_task(api_fn: impl FnOnce(&mut globals_t) -> Result<(), api_exception_t>) -> crate::mcut::McEvent {
    let handle = GLOBALS.with(|g| {
        let mut g = g.borrow_mut();
        let handle = next_object_handle(&mut g);
        g.g_events.insert(0, event_t { m_user_handle: handle, m_runtime_exec_status: crate::mcut::MC_NO_ERROR });
        handle
    });
    let status = GLOBALS.with(|g| {
        let mut g = g.borrow_mut();
        match api_fn(&mut g) {
            Ok(()) => crate::mcut::MC_NO_ERROR,
            Err(e) => {
                eprintln!("operator()(...) -> {} (EventID={:#x})", e.what(), handle);
                e.result()
            }
        }
    });
    GLOBALS.with(|g| {
        if let Some(ev) = g.borrow_mut().g_events.iter_mut().find(|e| e.m_user_handle == handle) {
            ev.m_runtime_exec_status = status;
        }
    });
    crate::mcut::McEvent(handle)
}

/// frontend.cpp 545-572, `wait_for_events_impl(n, events, status)`: the status of the first
/// failed event (an unknown handle throws "null event object")
pub fn wait_for_events_impl(p_event_wait_list: &[crate::mcut::McEvent], runtime_status_from_all_preceding_events: &mut crate::mcut::McResult) -> Result<(), api_exception_t> {
    for event_handle in p_event_wait_list {
        let status = GLOBALS.with(|g| g.borrow().g_events.iter().find(|e| e.m_user_handle == event_handle.0).map(|e| e.m_runtime_exec_status));
        match status {
            None => return Err(api_exception_t::invalid_argument("null event object".into())),
            Some(s) => {
                *runtime_status_from_all_preceding_events = s;
                if s != crate::mcut::MC_NO_ERROR {
                    break;
                }
            }
        }
    }
    Ok(())
}

/// frontend.cpp 3409-3429, `release_event_impl` for each event of `release_events_impl`
pub fn release_events_impl(p_events: &[crate::mcut::McEvent]) -> Result<(), api_exception_t> {
    for event_handle in p_events {
        let found = GLOBALS.with(|g| {
            let mut g = g.borrow_mut();
            let n = g.g_events.len();
            g.g_events.retain(|e| e.m_user_handle != event_handle.0);
            n != g.g_events.len()
        });
        if !found {
            return Err(api_exception_t::invalid_argument("invalid event handle".into()));
        }
    }
    Ok(())
}

/// frontend.cpp 33-53, `create_context_impl(pOutContext, flags, helperThreadCount)`: a new context
/// at the front of `g_contexts`, its handle from the object counter
pub fn create_context_impl(p_out_context: &mut crate::mcut::McContext, flags: crate::mcut::McFlags, _helper_thread_count: u32) {
    let handle = GLOBALS.with(|g| {
        let mut g = g.borrow_mut();
        let handle = crate::mcut::McContext(next_object_handle(&mut g));
        g.g_contexts.insert(
            0,
            context_t::new(handle, flags),
        );
        handle
    });
    *p_out_context = handle;
}

/// frontend.cpp 55-76, `debug_message_callback_impl(context, cb, userParam)`
pub fn debug_message_callback_impl(context_handle: crate::mcut::McContext, cb: pfn_mcDebugOutput_CALLBACK, user_param: usize) -> Result<(), api_exception_t> {
    GLOBALS.with(|g| {
        let mut g = g.borrow_mut();
        let context_ptr = find_context(&mut g, context_handle).ok_or_else(|| api_exception_t::invalid_argument("invalid context".into()))?;
        // set callback function ptr, and user pointer (frontend.h 786-791)
        context_ptr.set_debug_callback_data(Some(cb), user_param);
        Ok(())
    })
}

/// frontend.cpp 78-134, `get_debug_message_log_impl(context, count, bufSize, sources, types,
/// severities, lengths, messageLog, numFetched)`: the first messages of the context's internal log
/// (at most `count`, and only while their text fits `bufSize` bytes together), their texts one
/// after the other in `messageLog` without separators; a null `messageLog` is itself reported
/// through `dbg_cb` and fetches nothing. The log keeps its messages. `None` is a null pointer; an
/// output slice shorter than what the library would write panics (the C++ overruns the buffer).
#[allow(clippy::too_many_arguments)]
pub fn get_debug_message_log_impl(
    context: crate::mcut::McContext,
    count: u32,
    buf_size: crate::mcut::McSize,
    mut sources: Option<&mut [crate::mcut::McDebugSource]>,
    mut types: Option<&mut [crate::mcut::McDebugType]>,
    mut severities: Option<&mut [crate::mcut::McDebugSeverity]>,
    mut lengths: Option<&mut [crate::mcut::McSize]>,
    message_log: Option<&mut [u8]>,
    num_fetched: &mut u32,
) -> Result<(), api_exception_t> {
    use crate::mcut::*;
    GLOBALS.with(|g| {
        let mut g = g.borrow_mut();
        let context_ptr = find_context(&mut g, context).ok_or_else(|| api_exception_t::invalid_argument("invalid context".into()))?;
        *num_fetched = 0;
        let Some(message_log) = message_log else {
            context_ptr.dbg_cb(MC_DEBUG_SOURCE_API, MC_DEBUG_TYPE_OTHER, 0, MC_DEBUG_SEVERITY_NOTIFICATION, "output messageLog is NULL. Return.");
            return Ok(());
        };
        let mut message_log_offset: McSize = 0;
        let n = count.min(context_ptr.dbg.m_debug_logs.len() as u32);
        // for internal message
        *num_fetched = 0;
        while *num_fetched < n {
            let k = *num_fetched as usize;
            let cur_dbg_msg = &context_ptr.dbg.m_debug_logs[k];
            let msg_length = cur_dbg_msg.str.len() as McSize;
            let new_length_of_actual_message_log = message_log_offset + msg_length;
            if new_length_of_actual_message_log > buf_size {
                break; // stop
            }
            if let Some(sources) = sources.as_deref_mut() {
                sources[k] = cur_dbg_msg.source;
            }
            if let Some(types) = types.as_deref_mut() {
                types[k] = cur_dbg_msg.type_;
            }
            if let Some(severities) = severities.as_deref_mut() {
                severities[k] = cur_dbg_msg.severity;
            }
            if let Some(lengths) = lengths.as_deref_mut() {
                lengths[k] = msg_length;
            }
            // copy into output array
            message_log[message_log_offset..message_log_offset + msg_length].copy_from_slice(cur_dbg_msg.str.as_bytes());
            message_log_offset = new_length_of_actual_message_log;
            *num_fetched += 1;
        }
        Ok(())
    })
}

/// frontend.cpp 138-162, `trailing_zeroes(v)`: the exponent of the float of v's lowest set bit
pub fn trailing_zeroes(v: u32) -> i32 {
    let f = (v & v.wrapping_neg()) as f32; // cast the least significant bit in v to a float
    ((f.to_bits() >> 23) as i32) - 0x7f
}

/// frontend.cpp 164-168, `set_bit(v, pos)` (an `int` result)
pub fn set_bit(v: u32, pos: u32) -> i32 {
    (v | (1u32 << pos)) as i32
}

/// frontend.cpp 170-174, `clear_bit(v, pos)` (`~(1UL << pos)` in 64 bits, an `int` result)
pub fn clear_bit(v: u32, pos: u32) -> i32 {
    ((v as u64) & !(1u64 << pos)) as u32 as i32
}

/// frontend.cpp 176-239, `debug_message_control_impl(context, source, type, severity, enabled)`
pub fn debug_message_control_impl(
    context_handle: crate::mcut::McContext,
    source_bitfield_param: crate::mcut::McDebugSource,
    type_bitfield_param: crate::mcut::McDebugType,
    severity_bitfield_param: crate::mcut::McDebugSeverity,
    enabled: bool,
) -> Result<(), api_exception_t> {
    use crate::mcut::*;
    GLOBALS.with(|g| {
        let mut g = g.borrow_mut();
        let context_ptr = find_context(&mut g, context_handle).ok_or_else(|| api_exception_t::invalid_argument("invalid context".into()))?;
        // Debug "source" flag: for each possible "source" flag
        for i in [MC_DEBUG_SOURCE_API, MC_DEBUG_SOURCE_KERNEL] {
            if source_bitfield_param & i != 0 {
                let n = trailing_zeroes(MC_DEBUG_SOURCE_ALL & i);
                context_ptr.dbg.dbg_callback_bitfield_source =
                    if enabled { set_bit(context_ptr.dbg.dbg_callback_bitfield_source, n as u32) } else { clear_bit(context_ptr.dbg.dbg_callback_bitfield_source, n as u32) } as u32;
            }
        }
        // Debug "type" flag
        for i in [MC_DEBUG_TYPE_DEPRECATED_BEHAVIOR, MC_DEBUG_TYPE_ERROR, MC_DEBUG_TYPE_OTHER] {
            if type_bitfield_param & i != 0 {
                let n = trailing_zeroes(MC_DEBUG_TYPE_ALL & i);
                context_ptr.dbg.dbg_callback_bitfield_type =
                    if enabled { set_bit(context_ptr.dbg.dbg_callback_bitfield_type, n as u32) } else { clear_bit(context_ptr.dbg.dbg_callback_bitfield_type, n as u32) } as u32;
            }
        }
        // Debug "severity" flag
        for i in [MC_DEBUG_SEVERITY_HIGH, MC_DEBUG_SEVERITY_LOW, MC_DEBUG_SEVERITY_MEDIUM, MC_DEBUG_SEVERITY_NOTIFICATION] {
            if severity_bitfield_param & i != 0 {
                let n = trailing_zeroes(MC_DEBUG_SEVERITY_ALL & i);
                context_ptr.dbg.dbg_callback_bitfield_severity =
                    if enabled { set_bit(context_ptr.dbg.dbg_callback_bitfield_severity, n as u32) } else { clear_bit(context_ptr.dbg.dbg_callback_bitfield_severity, n as u32) } as u32;
            }
        }
        Ok(())
    })
}

/// The arrays of one input mesh as `mcDispatch` takes them (`const McVoid*` vertices read by the
/// dispatch flags, `const uint32_t*` face indices and sizes; `None` is a null pointer), with the
/// counts
#[derive(Debug, Clone, Copy)]
pub struct dispatch_mesh_t<'a> {
    pub p_mesh_vertices: Option<crate::preproc::vertex_array_t<'a>>,
    pub p_mesh_face_indices: Option<&'a [u32]>,
    pub p_mesh_face_sizes: Option<&'a [u32]>,
    pub num_mesh_vertices: u32,
    pub num_mesh_faces: u32,
}

/// frontend.cpp 590-643, `dispatch_impl(context, flags, src..., cut..., 0, nullptr, &event)`: the
/// context looked up ("invalid context"), then the command (`preproc`, preproc.cpp 1276-2255) run
/// as the event's task: the connected components it makes go to the front of the context's list
/// (each pushed to the front in turn). Returns the event.
pub fn dispatch_impl(context_handle: crate::mcut::McContext, dispatch_flags: crate::mcut::McFlags, src: &dispatch_mesh_t, cut: &dispatch_mesh_t) -> Result<crate::mcut::McEvent, api_exception_t> {
    GLOBALS.with(|g| {
        let mut g = g.borrow_mut();
        find_context(&mut g, context_handle).map(|_| ()).ok_or_else(|| api_exception_t::invalid_argument("invalid context".into()))
    })?;
    let event = prepare_and_submit_api_task(|g| {
        let context_ptr = &mut find_context(g, context_handle).ok_or_else(|| api_exception_t::invalid_argument("invalid context".into()))?.dbg;
        let state = crate::preproc::preproc(
            context_ptr,
            dispatch_flags,
            src.p_mesh_vertices.expect("checked by mcEnqueueDispatch"),
            src.p_mesh_face_indices.expect("checked by mcEnqueueDispatch"),
            src.p_mesh_face_sizes,
            src.num_mesh_vertices,
            src.num_mesh_faces,
            cut.p_mesh_vertices.expect("checked by mcEnqueueDispatch"),
            cut.p_mesh_face_indices.expect("checked by mcEnqueueDispatch"),
            cut.p_mesh_face_sizes,
            cut.num_mesh_vertices,
            cut.num_mesh_faces,
        )
        .map_err(|code| match code {
            crate::mcut::MC_INVALID_VALUE => api_exception_t::invalid_argument("invalid input mesh".into()),
            crate::mcut::MC_INVALID_OPERATION => api_exception_t::runtime_error("incomplete kernel execution".into()),
            _ => api_exception_t::logic_error("kernel exception".into()),
        })?;
        let ccs = crate::preproc::store_connected_components(&state, dispatch_flags, src.num_mesh_vertices, src.num_mesh_faces);
        // each component's handle from the counter in the order preproc creates them (the list
        // holds them in reverse), each pushed to the front of the context's list
        let n = ccs.len();
        let handles: Vec<usize> = (0..n).map(|_| next_object_handle(g)).collect();
        let context = find_context(g, context_handle).ok_or_else(|| api_exception_t::invalid_argument("invalid context".into()))?;
        let mut front: Vec<context_connected_component_t> = ccs
            .into_iter()
            .enumerate()
            .map(|(i, data)| context_connected_component_t {
                m_user_handle: crate::mcut::McConnectedComponent(handles[n - 1 - i]),
                data,
                cdt_index_cache: Vec::new(),
                cdt_index_cache_initialized: false,
                cdt_face_map_cache: Vec::new(),
                cdt_face_map_cache_initialized: false,
                face_sizes_cache: Vec::new(),
                face_sizes_cache_initialized: false,
                face_adjacent_faces_size_cache: Vec::new(),
                face_adjacent_faces_size_cache_initialized: false,
            })
            .collect();
        front.append(&mut context.connected_components);
        context.connected_components = front;
        Ok(())
    });
    Ok(event)
}

/// frontend.cpp 878-931, `get_connected_components_impl(context, type, numEntries, pConnComps,
/// numConnComps, 0, nullptr, &event)`: counts (`pConnComps` null) or lists, in the context's list
/// order, the components whose type has a bit of `connected_component_type`, at most `num_entries`
pub fn get_connected_components_impl(
    context_handle: crate::mcut::McContext,
    connected_component_type: crate::mcut::McConnectedComponentType,
    num_entries: u32,
    mut p_conn_comps: Option<&mut [crate::mcut::McConnectedComponent]>,
    mut num_conn_comps: Option<&mut u32>,
) -> Result<crate::mcut::McEvent, api_exception_t> {
    GLOBALS.with(|g| {
        let mut g = g.borrow_mut();
        find_context(&mut g, context_handle).map(|_| ()).ok_or_else(|| api_exception_t::invalid_argument("invalid context".into()))
    })?;
    let event = prepare_and_submit_api_task(|g| {
        let Some(context) = find_context(g, context_handle) else { return Ok(()) };
        if let Some(n) = num_conn_comps.as_deref_mut() {
            *n = 0; // reset
        }
        let mut valid_cc_counter: u32 = 0;
        for cc_ptr in context.connected_components.iter() {
            let is_valid = (cc_ptr.data.type_ & connected_component_type) != 0;
            if is_valid {
                match p_conn_comps.as_deref_mut() {
                    // query number
                    None => {
                        if let Some(n) = num_conn_comps.as_deref_mut() {
                            *n += 1;
                        }
                    }
                    // populate pConnComps (the `return` of the for_each lambda goes on with the next)
                    Some(out) => {
                        if valid_cc_counter == num_entries {
                            continue;
                        }
                        out[valid_cc_counter as usize] = cc_ptr.m_user_handle;
                        valid_cc_counter += 1;
                    }
                }
            }
        }
        Ok(())
    });
    Ok(event)
}

/// The caller's buffer of `mcGetConnectedComponentData` as bytes (`McVoid* pMem`): the queries
/// copy native-endian values into it, `memcpy` style
fn write_u32s(p_mem: &mut [u8], src: &[u32], bytes: usize) {
    for (k, chunk) in p_mem[..bytes].chunks_mut(4).enumerate() {
        let b = src[k].to_ne_bytes();
        chunk.copy_from_slice(&b[..chunk.len()]);
    }
}

/// `*(casted_ptr + k) = v` for a `uint32_t*` client pointer: the library writes the element
/// whatever the `bytes` the caller passed (where it overruns the caller's buffer the C++ is
/// undefined: the port writes only what the caller's slice holds)
fn put_u32(p_mem: &mut [u8], k: usize, v: u32) {
    if let Some(chunk) = p_mem.get_mut(k * 4..k * 4 + 4) {
        chunk.copy_from_slice(&v.to_ne_bytes());
    }
}

/// frontend.cpp 2232-2263 / 2501-2532 (the threadpool arms, one block): fill a size cache of a
/// connected component, `cache[k]` for face descriptor `k` (the cache resized to the face count
/// unless the FACE / FACE_ADJACENT_FACE query sized it before the recursive call)
fn fill_face_size_cache(mesh: &crate::hmesh::hmesh_t, cache: &mut Vec<u32>, adjacent_faces: bool) {
    let face_count = mesh.number_of_faces() as usize;
    let cache_allocated_prior = !cache.is_empty();
    if !cache_allocated_prior {
        cache.resize(face_count, 0);
    }
    for (face_offset, fs) in cache.iter_mut().enumerate() {
        let descr = crate::hmesh::face_descriptor_t(face_offset as u32);
        *fs = if adjacent_faces { mesh.get_num_faces_around_face(descr, None) } else { mesh.get_num_vertices_around_face(descr) };
    }
}

/// frontend.cpp 1797-3367, `get_connected_component_data_impl_detail(context, cc, flags, bytes,
/// pMem, pNumBytes)`, every query (the `MCUT_WITH_COMPUTE_HELPER_THREADPOOL` arms, which the
/// engine's libmcut is built with, as one block: the pool has no helper threads).
/// `compute_only` is the recursive call of FACE_TRIANGULATION_MAP (3337-3348), whose `pMem` is the
/// face-map cache: the triangulation is computed and cached, nothing copied. The recursive
/// FACE_SIZE / FACE_ADJACENT_FACE_SIZE calls of FACE / FACE_ADJACENT_FACE (2084-2097, 2385-2401)
/// are `fill_face_size_cache`. `Err(None)` is not returned any more (kept for the signature).
fn get_connected_component_data_impl_detail(
    context: &mut context_t,
    conn_comp_id: crate::mcut::McConnectedComponent,
    flags: crate::mcut::McFlags,
    bytes: crate::mcut::McSize,
    p_mem: Option<&mut [u8]>,
    p_num_bytes: Option<&mut crate::mcut::McSize>,
    compute_only: bool,
) -> Result<(), Option<api_exception_t>> {
    use crate::mcut::*;
    let ia = |s: &str| Some(api_exception_t::invalid_argument(s.to_string()));
    let winding = context.m_connected_component_winding_order;
    let Some(cc_index) = context.connected_components.iter().position(|c| c.m_user_handle == conn_comp_id) else {
        return Err(ia("invalid connected component"));
    };
    match flags {
        MC_CONNECTED_COMPONENT_DATA_VERTEX_DOUBLE => {
            let cc_uptr = &context.connected_components[cc_index];
            let allocated_bytes = cc_uptr.data.kernel_hmesh_data.mesh.number_of_vertices() as usize * 8 * 3;
            match p_mem {
                None => *p_num_bytes.expect("pNumBytes") = allocated_bytes,
                Some(p_mem) => {
                    if bytes > allocated_bytes {
                        return Err(ia("out of bounds memory access"));
                    }
                    // an element is a component
                    let nelems = (bytes / 8) as i64;
                    if nelems % 3 != 0 {
                        return Err(ia("invalid number of bytes"));
                    }
                    let num_vertices_to_copy = (nelems / 3) as usize;
                    let coords = connected_component_data_vertex_double(&cc_uptr.data.kernel_hmesh_data);
                    // the threadpool arm stops at the vertex the caller asked for (1936-1938)
                    for (k, d) in coords.iter().take(num_vertices_to_copy * 3).enumerate() {
                        p_mem[k * 8..k * 8 + 8].copy_from_slice(&d.to_ne_bytes());
                    }
                }
            }
        }
        MC_CONNECTED_COMPONENT_DATA_TYPE | MC_CONNECTED_COMPONENT_DATA_FRAGMENT_LOCATION | MC_CONNECTED_COMPONENT_DATA_PATCH_LOCATION | MC_CONNECTED_COMPONENT_DATA_FRAGMENT_SEAL_TYPE | MC_CONNECTED_COMPONENT_DATA_ORIGIN => {
            // frontend.cpp 2603-2712: one 4-byte value each
            let d = &context.connected_components[cc_index].data;
            let value = match flags {
                MC_CONNECTED_COMPONENT_DATA_TYPE => d.type_,
                MC_CONNECTED_COMPONENT_DATA_FRAGMENT_LOCATION => {
                    if d.type_ != MC_CONNECTED_COMPONENT_TYPE_FRAGMENT {
                        return Err(ia("invalid client pointer type"));
                    }
                    d.fragment_location
                }
                MC_CONNECTED_COMPONENT_DATA_PATCH_LOCATION => {
                    if d.type_ != MC_CONNECTED_COMPONENT_TYPE_FRAGMENT && d.type_ != MC_CONNECTED_COMPONENT_TYPE_PATCH {
                        return Err(ia("connected component must be a patch or a fragment"));
                    }
                    d.patch_location
                }
                MC_CONNECTED_COMPONENT_DATA_FRAGMENT_SEAL_TYPE => {
                    if d.type_ != MC_CONNECTED_COMPONENT_TYPE_FRAGMENT {
                        return Err(ia("invalid client pointer type"));
                    }
                    d.src_mesh_seal_type
                }
                _ => {
                    if d.type_ != MC_CONNECTED_COMPONENT_TYPE_SEAM && d.type_ != MC_CONNECTED_COMPONENT_TYPE_INPUT {
                        return Err(ia("invalid connected component type"));
                    }
                    d.origin
                }
            };
            match p_mem {
                None => *p_num_bytes.expect("pNumBytes") = 4,
                Some(p_mem) => {
                    if bytes > 4 {
                        return Err(ia("out of bounds memory access"));
                    }
                    if bytes % 4 != 0 {
                        return Err(ia("invalid number of bytes"));
                    }
                    write_u32s(p_mem, &[value], bytes);
                }
            }
        }
        MC_CONNECTED_COMPONENT_DATA_VERTEX_MAP | MC_CONNECTED_COMPONENT_DATA_FACE_MAP => {
            // frontend.cpp 2773-2997
            let cc_uptr = &context.connected_components[cc_index];
            let is_vertex = flags == MC_CONNECTED_COMPONENT_DATA_VERTEX_MAP;
            let map_size = if is_vertex { cc_uptr.data.kernel_hmesh_data.data_maps.vertex_map.len() } else { cc_uptr.data.kernel_hmesh_data.data_maps.face_map.len() };
            if map_size == 0 {
                return Err(ia(if is_vertex { "vertex map not available" } else { "face map not available" })); // user probably forgot to set the dispatch flag
            }
            match p_mem {
                None => *p_num_bytes.expect("pNumBytes") = map_size * 4,
                Some(p_mem) => {
                    if bytes > map_size * 4 {
                        return Err(ia("out of bounds memory access"));
                    }
                    if bytes % 4 != 0 {
                        return Err(ia("invalid number of bytes"));
                    }
                    let elems_to_copy = bytes / 4;
                    // the elements the library leaves unwritten keep the caller's values
                    let mut buf: Vec<u32> = p_mem[..bytes].chunks(4).map(|c| u32::from_ne_bytes([c[0], c[1], c[2], c[3]])).collect();
                    let r = if is_vertex { connected_component_data_vertex_map(&cc_uptr.data, &mut buf[..elems_to_copy]) } else { connected_component_data_face_map(&cc_uptr.data, &mut buf[..elems_to_copy]) };
                    r.map_err(|s| ia(s))?;
                    write_u32s(p_mem, &buf, bytes);
                }
            }
        }
        MC_CONNECTED_COMPONENT_DATA_FACE_TRIANGULATION => {
            // frontend.cpp 2999-3305
            let context_uptr = &mut context.dbg;
            let cc_uptr = &mut context.connected_components[cc_index];
            let user_requested_cdt_face_maps = !cc_uptr.data.kernel_hmesh_data.data_maps.face_map.is_empty();
            if !cc_uptr.cdt_index_cache_initialized {
                // compute triangulation if not yet available (the CDT's throws are runtime_errors)
                let (index_cache, face_map_cache) = connected_component_data_face_triangulation_and_map(context_uptr, &cc_uptr.data).map_err(|s| Some(api_exception_t::runtime_error(s.to_string())))?;
                cc_uptr.cdt_index_cache = index_cache;
                cc_uptr.cdt_index_cache_initialized = true;
                if user_requested_cdt_face_maps {
                    cc_uptr.cdt_face_map_cache = face_map_cache;
                    cc_uptr.cdt_face_map_cache_initialized = true;
                }
            }
            // `pMem != cc_uptr->cdt_face_map_cache.data()` (3279): the recursive call copies nothing
            let proceed_and_copy_to_output_ptr = !user_requested_cdt_face_maps || !compute_only;
            if proceed_and_copy_to_output_ptr {
                let num_triangulation_indices = cc_uptr.cdt_index_cache.len() as u32;
                match p_mem {
                    None => *p_num_bytes.expect("pNumBytes") = num_triangulation_indices as usize * 4,
                    Some(p_mem) => {
                        if bytes > num_triangulation_indices as usize * 4 {
                            return Err(ia("out of bounds memory access"));
                        }
                        if bytes % 4 != 0 || (bytes / 4) % 3 != 0 {
                            return Err(ia("invalid number of bytes"));
                        }
                        let flip_winding_order = winding == MC_CONNECTED_COMPONENT_FACE_WINDING_ORDER_REVERSED;
                        if flip_winding_order {
                            let n = cc_uptr.cdt_index_cache.len();
                            for i in 0..n {
                                let k = n - 1 - i;
                                p_mem[k * 4..k * 4 + 4].copy_from_slice(&cc_uptr.cdt_index_cache[i].to_ne_bytes());
                            }
                        } else {
                            write_u32s(p_mem, &cc_uptr.cdt_index_cache, bytes);
                        }
                    }
                }
            }
        }
        MC_CONNECTED_COMPONENT_DATA_FACE_TRIANGULATION_MAP => {
            // frontend.cpp 3307-3367
            let face_map_size = context.connected_components[cc_index].data.kernel_hmesh_data.data_maps.face_map.len();
            if face_map_size == 0 {
                return Err(ia("face map not available")); // user probably forgot to set the dispatch flag
            }
            if !context.connected_components[cc_index].cdt_face_map_cache_initialized {
                // recursive Internal API call to compute CDT and populate caches
                get_connected_component_data_impl_detail(context, conn_comp_id, MC_CONNECTED_COMPONENT_DATA_FACE_TRIANGULATION, 4, None, None, true)?;
            }
            let cc_uptr = &context.connected_components[cc_index];
            let triangulated_face_map_size = cc_uptr.cdt_face_map_cache.len();
            match p_mem {
                None => *p_num_bytes.expect("pNumBytes") = triangulated_face_map_size * 4,
                Some(p_mem) => {
                    if bytes > triangulated_face_map_size * 4 {
                        return Err(ia("out of bounds memory access"));
                    }
                    if bytes % 4 != 0 {
                        return Err(ia("invalid number of bytes"));
                    }
                    write_u32s(p_mem, &cc_uptr.cdt_face_map_cache, bytes);
                }
            }
        }
        MC_CONNECTED_COMPONENT_DATA_VERTEX_FLOAT => {
            // frontend.cpp 1829-1905
            let cc_uptr = &context.connected_components[cc_index];
            let mesh = &cc_uptr.data.kernel_hmesh_data.mesh;
            let allocated_bytes = mesh.number_of_vertices() as usize * 4 * 3;
            match p_mem {
                None => *p_num_bytes.expect("pNumBytes") = allocated_bytes,
                Some(p_mem) => {
                    if bytes > allocated_bytes {
                        return Err(ia("out of bounds memory access"));
                    }
                    // an element is a component
                    let nelems = bytes / 4;
                    if nelems % 3 != 0 {
                        return Err(ia("invalid number of bytes"));
                    }
                    let num_vertices_to_copy = nelems / 3;
                    let mut elem_offset = 0usize;
                    let mut v = mesh.vertices_begin(true);
                    while v != mesh.vertices_end() {
                        if (elem_offset + 1) / 3 == num_vertices_to_copy {
                            break; // reach what the user asked for
                        }
                        let coords = mesh.vertex(v.deref());
                        // for each component of coordinate
                        for c in coords.iter() {
                            let val = *c as f32;
                            if let Some(chunk) = p_mem.get_mut(elem_offset * 4..elem_offset * 4 + 4) {
                                chunk.copy_from_slice(&val.to_ne_bytes());
                            }
                            elem_offset += 1;
                        }
                        v.inc();
                    }
                }
            }
        }
        MC_CONNECTED_COMPONENT_DATA_DISPATCH_PERTURBATION_VECTOR => {
            // frontend.cpp 1983-1999. `sizeof(vec3)` is 32, not 24: vec3_ derives from vec2_,
            // which has a virtual destructor (math.h 68, 157-238), so the object is the vtable
            // pointer and three doubles. The three doubles are written whatever `bytes` is.
            const SIZEOF_VEC3: usize = 32;
            let pv = context.connected_components[cc_index].data.perturbation_vector;
            match p_mem {
                None => *p_num_bytes.expect("pNumBytes") = SIZEOF_VEC3,
                Some(p_mem) => {
                    if bytes > SIZEOF_VEC3 {
                        return Err(ia("out of bounds memory access"));
                    }
                    if bytes % SIZEOF_VEC3 != 0 {
                        return Err(ia("invalid number of bytes"));
                    }
                    for (k, d) in pv.iter().enumerate() {
                        if let Some(chunk) = p_mem.get_mut(k * 8..k * 8 + 8) {
                            chunk.copy_from_slice(&d.to_ne_bytes());
                        }
                    }
                }
            }
        }
        MC_CONNECTED_COMPONENT_DATA_FACE => {
            // frontend.cpp 2000-2215
            let cc_uptr = &mut context.connected_components[cc_index];
            let mesh = cc_uptr.data.kernel_hmesh_data.mesh.clone();
            match p_mem {
                None => {
                    // querying for number of bytes
                    let mut num_indices: u32 = 0;
                    let mut f = mesh.faces_begin(true);
                    while f != mesh.faces_end() {
                        num_indices = num_indices.wrapping_add(mesh.get_num_vertices_around_face(f.deref()));
                        f.inc();
                    }
                    *p_num_bytes.expect("pNumBytes") = num_indices as usize * 4;
                }
                Some(p_mem) => {
                    // querying for data to copy back to user pointer
                    if bytes % 4 != 0 {
                        return Err(ia("invalid number of bytes"));
                    }
                    let num_indices_to_copy = (bytes / 4) as u32;
                    let nfaces = mesh.number_of_faces() as usize;
                    // step 1: the face sizes (the recursive FACE_SIZE call fills the cache)
                    if !cc_uptr.face_sizes_cache_initialized {
                        cc_uptr.face_sizes_cache.resize(nfaces, 0);
                        fill_face_size_cache(&mesh, &mut cc_uptr.face_sizes_cache, false);
                        cc_uptr.face_sizes_cache_initialized = true;
                    }
                    // step 2: inclusive prefix sum (parallel_partial_sum with one block)
                    let mut partial_sum_vec = cc_uptr.face_sizes_cache.clone(); // copy
                    for k in 1..partial_sum_vec.len() {
                        partial_sum_vec[k] = partial_sum_vec[k].wrapping_add(partial_sum_vec[k - 1]);
                    }
                    let flip_winding_order = winding == MC_CONNECTED_COMPONENT_FACE_WINDING_ORDER_REVERSED;
                    // step 3: the one block starts at the first face (SAFE_ACCESS: `.at()`)
                    let oor = || Some(api_exception_t::logic_error("vector".to_string()));
                    let base_face_vertex_count = *cc_uptr.face_sizes_cache.first().ok_or_else(oor)?;
                    let partial_sum_vec_val = *partial_sum_vec.first().ok_or_else(oor)?;
                    let mut index_arr_offset = partial_sum_vec_val.wrapping_sub(base_face_vertex_count);
                    let mut vertices_around_face: Vec<crate::hmesh::vertex_descriptor_t> = Vec::with_capacity(3);
                    let mut f = mesh.faces_begin(true);
                    while f != mesh.faces_end() {
                        vertices_around_face.clear();
                        mesh.get_vertices_around_face_into(&mut vertices_around_face, f.deref(), 0);
                        let num_vertices_around_face = vertices_around_face.len() as u32;
                        if flip_winding_order {
                            // for each vertex in face
                            for i in (0..num_vertices_around_face as i32).rev() {
                                put_u32(p_mem, index_arr_offset as usize, vertices_around_face[i as usize].0);
                                index_arr_offset = index_arr_offset.wrapping_add(1);
                                if index_arr_offset == num_indices_to_copy {
                                    break;
                                }
                            }
                        } else {
                            for i in 0..num_vertices_around_face {
                                put_u32(p_mem, index_arr_offset as usize, vertices_around_face[i as usize].0);
                                index_arr_offset = index_arr_offset.wrapping_add(1);
                                if index_arr_offset == num_indices_to_copy {
                                    break;
                                }
                            }
                        }
                        f.inc();
                    }
                }
            }
        }
        MC_CONNECTED_COMPONENT_DATA_FACE_SIZE | MC_CONNECTED_COMPONENT_DATA_FACE_ADJACENT_FACE_SIZE => {
            // frontend.cpp 2216-2298 / 2467-2546 (non-triangulated faces only)
            let adjacent = flags == MC_CONNECTED_COMPONENT_DATA_FACE_ADJACENT_FACE_SIZE;
            let cc_uptr = &mut context.connected_components[cc_index];
            let mesh = cc_uptr.data.kernel_hmesh_data.mesh.clone();
            let face_count = mesh.number_of_faces() as usize;
            match p_mem {
                None => *p_num_bytes.expect("pNumBytes") = face_count * 4, // each face has a size value
                Some(p_mem) => {
                    if bytes > face_count * 4 {
                        return Err(ia("out of bounds memory access"));
                    }
                    if bytes % 4 != 0 {
                        return Err(ia("invalid number of bytes"));
                    }
                    let (cache, initialized) = if adjacent {
                        (&mut cc_uptr.face_adjacent_faces_size_cache, &mut cc_uptr.face_adjacent_faces_size_cache_initialized)
                    } else {
                        (&mut cc_uptr.face_sizes_cache, &mut cc_uptr.face_sizes_cache_initialized)
                    };
                    if !*initialized {
                        fill_face_size_cache(&mesh, cache, adjacent);
                        *initialized = true;
                    }
                    // copy to user pointer: `memcpy(casted_ptr, &cache[0], sizeof(uint32_t) * face_count)`
                    for k in 0..face_count {
                        put_u32(p_mem, k, cache[k]);
                    }
                }
            }
        }
        MC_CONNECTED_COMPONENT_DATA_FACE_ADJACENT_FACE => {
            // frontend.cpp 2299-2466
            let cc_uptr = &mut context.connected_components[cc_index];
            let mesh = cc_uptr.data.kernel_hmesh_data.mesh.clone();
            match p_mem {
                None => {
                    let mut num_face_adjacent_face_indices: u32 = 0;
                    let mut f = mesh.faces_begin(true);
                    while f != mesh.faces_end() {
                        num_face_adjacent_face_indices = num_face_adjacent_face_indices.wrapping_add(mesh.get_num_faces_around_face(f.deref(), None));
                        f.inc();
                    }
                    *p_num_bytes.expect("pNumBytes") = num_face_adjacent_face_indices as usize * 4;
                }
                Some(p_mem) => {
                    if bytes % 4 != 0 {
                        return Err(ia("invalid number of bytes"));
                    }
                    let nfaces = mesh.number_of_faces() as usize;
                    // step 1 (the recursive FACE_ADJACENT_FACE_SIZE call fills the cache)
                    if !cc_uptr.face_adjacent_faces_size_cache_initialized {
                        cc_uptr.face_adjacent_faces_size_cache.resize(nfaces, 0);
                        fill_face_size_cache(&mesh, &mut cc_uptr.face_adjacent_faces_size_cache, true);
                        cc_uptr.face_adjacent_faces_size_cache_initialized = true;
                    }
                    // step 2
                    let mut partial_sum_vec = cc_uptr.face_adjacent_faces_size_cache.clone(); // copy
                    for k in 1..partial_sum_vec.len() {
                        partial_sum_vec[k] = partial_sum_vec[k].wrapping_add(partial_sum_vec[k - 1]);
                    }
                    // step 3: one block from the first face
                    let oor = || Some(api_exception_t::logic_error("vector".to_string()));
                    let base_face_adjface_count = *cc_uptr.face_adjacent_faces_size_cache.first().ok_or_else(oor)?;
                    let partial_sum_vec_val = *partial_sum_vec.first().ok_or_else(oor)?;
                    let mut index_arr_offset = partial_sum_vec_val.wrapping_sub(base_face_adjface_count);
                    let mut faces_around_face: Vec<crate::hmesh::face_descriptor_t> = Vec::with_capacity(3);
                    let mut f = mesh.faces_begin(true);
                    while f != mesh.faces_end() {
                        faces_around_face.clear();
                        mesh.get_faces_around_face_into(&mut faces_around_face, f.deref(), None);
                        for fa in faces_around_face.iter() {
                            put_u32(p_mem, index_arr_offset as usize, fa.0);
                            index_arr_offset = index_arr_offset.wrapping_add(1);
                        }
                        f.inc();
                    }
                }
            }
        }
        MC_CONNECTED_COMPONENT_DATA_EDGE => {
            // frontend.cpp 2547-2602
            let mesh = &context.connected_components[cc_index].data.kernel_hmesh_data.mesh;
            let full = mesh.number_of_edges() as usize * 2 * 4; // each edge has two indices
            match p_mem {
                None => *p_num_bytes.expect("pNumBytes") = full,
                Some(p_mem) => {
                    if bytes > full {
                        return Err(ia("out of bounds memory access"));
                    }
                    if bytes % 8 != 0 {
                        return Err(ia("invalid number of bytes"));
                    }
                    let mut elem_offset = 0usize; // two (vertex) indices per edge
                    let mut e = mesh.edges_begin(true);
                    while e != mesh.edges_end() {
                        put_u32(p_mem, elem_offset, mesh.vertex_of_edge(e.deref(), 0).0);
                        elem_offset += 1;
                        put_u32(p_mem, elem_offset, mesh.vertex_of_edge(e.deref(), 1).0);
                        elem_offset += 1;
                        e.inc();
                    }
                }
            }
        }
        MC_CONNECTED_COMPONENT_DATA_SEAM_VERTEX => {
            // frontend.cpp 2714-2772
            let d = &context.connected_components[cc_index].data;
            if d.type_ == MC_CONNECTED_COMPONENT_TYPE_INPUT {
                return Err(ia("cannot query seam vertices on input connected component"));
            }
            let seam_vertices = &d.kernel_hmesh_data.seam_vertices;
            let seam_vertex_count = seam_vertices.len();
            match p_mem {
                None => *p_num_bytes.expect("pNumBytes") = seam_vertex_count * 4,
                Some(p_mem) => {
                    if bytes > seam_vertex_count * 4 {
                        return Err(ia("out of bounds memory access"));
                    }
                    if bytes % 4 != 0 {
                        return Err(ia("invalid number of bytes"));
                    }
                    let elems_to_copy = bytes / 4;
                    let mut elem_offset = 0usize;
                    for sv in seam_vertices.iter() {
                        put_u32(p_mem, elem_offset, sv.0);
                        elem_offset += 1;
                        if elem_offset == elems_to_copy {
                            break;
                        }
                    }
                }
            }
        }
        _ => return Err(ia("invalid enum flag")),
    }
    Ok(())
}

/// What `get_connected_component_data_impl` panics with should the detail function ever answer
/// `Err(None)`; it does not: every query of frontend.cpp 1797-3367 is ported
pub const QUERY_NOT_PORTED: &str = "connected-component query not ported";

/// frontend.cpp 3369-3407, `get_connected_component_data_impl(context, cc, flags, bytes, pMem,
/// pNumBytes, 0, nullptr, &event)`: the context looked up ("invalid context"), then the query as
/// the event's task.
pub fn get_connected_component_data_impl(
    context_handle: crate::mcut::McContext,
    conn_comp_id: crate::mcut::McConnectedComponent,
    flags: crate::mcut::McFlags,
    bytes: crate::mcut::McSize,
    p_mem: Option<&mut [u8]>,
    p_num_bytes: Option<&mut crate::mcut::McSize>,
) -> Result<crate::mcut::McEvent, api_exception_t> {
    GLOBALS.with(|g| {
        let mut g = g.borrow_mut();
        find_context(&mut g, context_handle).map(|_| ()).ok_or_else(|| api_exception_t::invalid_argument("invalid context".into()))
    })?;
    let event = prepare_and_submit_api_task(|g| {
        let Some(context) = find_context(g, context_handle) else { return Ok(()) };
        match get_connected_component_data_impl_detail(context, conn_comp_id, flags, bytes, p_mem, p_num_bytes, false) {
            Ok(()) => Ok(()),
            Err(Some(e)) => Err(e),
            Err(None) => panic!("{QUERY_NOT_PORTED}: {flags:#x}"),
        }
    });
    Ok(event)
}

/// frontend.cpp 3431-3460, `release_connected_components_impl(context, numConnComps, pConnComps)`:
/// all of them (0, null) or the listed ones ("invalid connected component handle" for one the
/// context does not hold)
pub fn release_connected_components_impl(context_handle: crate::mcut::McContext, num_conn_comps: u32, p_conn_comps: Option<&[crate::mcut::McConnectedComponent]>) -> Result<(), api_exception_t> {
    GLOBALS.with(|g| {
        let mut g = g.borrow_mut();
        let context_ptr = find_context(&mut g, context_handle).ok_or_else(|| api_exception_t::invalid_argument("invalid context".into()))?;
        let free_all = num_conn_comps == 0 && p_conn_comps.is_none();
        if free_all {
            context_ptr.connected_components.clear();
        } else {
            let list = p_conn_comps.unwrap_or(&[]);
            for i in 0..num_conn_comps as i32 {
                let conn_comp_id = list[i as usize];
                // report error if cc is not valid
                if !context_ptr.connected_components.iter().any(|c| c.m_user_handle == conn_comp_id) {
                    return Err(api_exception_t::invalid_argument("invalid connected component handle".into()));
                }
                context_ptr.connected_components.retain(|c| c.m_user_handle != conn_comp_id);
            }
        }
        Ok(())
    })
}

/// frontend.cpp 3462-3471, `release_context_impl(context)`
pub fn release_context_impl(context_handle: crate::mcut::McContext) -> Result<(), api_exception_t> {
    GLOBALS.with(|g| {
        let mut g = g.borrow_mut();
        if find_context(&mut g, context_handle).is_none() {
            return Err(api_exception_t::invalid_argument("invalid context handle".into()));
        }
        g.g_contexts.retain(|c| c.m_user_handle != context_handle);
        Ok(())
    })
}

/// How many contexts the calling thread holds (for tests: a released context is gone)
pub fn context_count() -> usize {
    GLOBALS.with(|g| g.borrow().g_contexts.len())
}
