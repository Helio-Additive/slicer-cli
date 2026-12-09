//! mcut's source/frontend.cpp, as far as ported: `triangulate_face` (the triangulation of one face
//! of a connected component that `mcGetConnectedComponentData(..FACE_TRIANGULATION..)` returns).
//!
//! The `context_uptr->dbg_cb(...)` calls are no-ops for a context made with flags 0, as
//! MeshBoolean.cpp's (frontend.h 809); they are cited, not ported.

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
pub fn triangulate_face(cc_face_triangulation: &mut Vec<u32>, cc_face_vcount: u32, cc_face_vertices: &[vertex_descriptor_t], cc: &hmesh_t, cc_face_iter: face_descriptor_t) -> Result<(), &'static str> {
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
        // dbg_cb(KERNEL, ERROR, HIGH, "face f.. has duplicate vertices that could not be resolved (bug)")
        return Ok(()); // skip to next face (will leave a hole in the output)
    }

    let mut cdt = triangulator_t::new(vertex_insertion_order_t::AS_GIVEN);
    cdt.insert_vertices(&cc_face_vcoords2d)?; // potentially perturbed (if duplicates exist)
    cdt.insert_edges(&cc_face_edges)?;
    cdt.erase_outer_triangles(); // do the constrained delaunay triangulation

    if !check_topology(&cdt) {
        // dbg_cb(KERNEL, OTHER, NOTIFICATION, "triangulation on face f.. has invalid topology")
        return Ok(());
    }
    if cdt.triangles.is_empty() {
        // dbg_cb(KERNEL, OTHER, NOTIFICATION, "triangulation on face f.. produced zero faces")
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
            // dbg_cb(KERNEL, OTHER, HIGH, "triangulation on face f.. produced invalid triangles that could not be stored")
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
    // dbg_cb(KERNEL, OTHER, HIGH, "triangulation on face f.. did not use vertex v..") for unused ones
    let _ = cc_face_vtx_to_is_used_flag;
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
pub fn connected_component_data_face_triangulation_and_map(cc: &crate::preproc::connected_component_t) -> Result<(Vec<u32>, Vec<u32>), &'static str> {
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
            triangulate_face(&mut cc_face_triangulation, cc_face_vcount, &cc_face_vertices, mesh, fd)?;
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
pub fn connected_component_data_face_triangulation(cc: &crate::kernel::output_mesh_info_t) -> Result<Vec<u32>, &'static str> {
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
            triangulate_face(&mut cc_face_triangulation, cc_face_vcount, &cc_face_vertices, mesh, fd)?;
            for local_idx in cc_face_triangulation.iter() {
                cdt_index_cache_local.push(cc_face_vertices[*local_idx as usize].0);
            }
        }
    }
    Ok(cdt_index_cache_local)
}
