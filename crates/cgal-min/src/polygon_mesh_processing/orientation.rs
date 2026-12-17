//! CGAL/Polygon_mesh_processing/orientation.h (CGAL 5.4): what is ported so far of the orientation
//! functions: `is_outward_oriented` (with its `internal` form at a vertex of maximal z),
//! `reverse_orientation` and `reverse_face_orientations` (all faces, or a face range), and
//! `orient_to_bound_a_volume` and `does_bound_a_volume` with the two arms of
//! `volume_connected_components` they run (the nesting of the components by
//! [`crate::side_of_triangle_mesh`]). The rest of `volume_connected_components` (self-intersection
//! tests, volume ids and error codes for the caller) is OPEN.

use std::collections::BTreeSet;

use crate::exact_predicates_inexact_constructions_kernel::{compare_slope_3, orientation_2, orientation_3, Point_2};
use crate::polygon_mesh_processing::connected_components::connected_components;
use crate::r#enum::Bounded_side;
use crate::side_of_triangle_mesh::Side_of_triangle_mesh;
use crate::r#enum::{Sign::NEGATIVE, COLLINEAR, LEFT_TURN, SMALLER};
use crate::surface_mesh::{SM_Face_index, SM_Halfedge_index, SM_Vertex_index, Surface_mesh};

pub mod internal {
    use super::*;

    /// orientation.h:44-60 `Compare_vertex_points_z_3::operator()(v1, v2)`: `compare_z(p1, p2) ==
    /// SMALLER`
    pub fn compare_vertex_points_z_3(pmesh: &Surface_mesh, v1: SM_Vertex_index, v2: SM_Vertex_index) -> bool {
        pmesh.point(v1)[2] < pmesh.point(v2)[2]
    }

    /// `Projection_traits_xy_3<Epick>::Orientation_2`: `orientation_2` of the points' x and y
    fn orientation_xy(p: &[f64; 3], q: &[f64; 3], r: &[f64; 3]) -> crate::r#enum::Orientation {
        orientation_2(&Point_2::new(p[0], p[1]), &Point_2::new(q[0], q[1]), &Point_2::new(r[0], r[1]))
    }

    /// orientation.h:63-140 `internal::is_outward_oriented(v_max, pmesh, np)`: among the incoming
    /// edges of `v_max` the one of minimal slope, then the xy orientations of its two triangles (and
    /// `orientation_3` when they agree on neither side)
    pub fn is_outward_oriented(v_max: SM_Vertex_index, pmesh: &Surface_mesh) -> bool {
        debug_assert!(pmesh.halfedge_v(v_max) != Surface_mesh::null_halfedge());
        //among the incoming edges of `v_max`, find one edge `e` with the minimal slope
        let mut min_slope_he = pmesh.halfedge_v(v_max);
        for he in pmesh.halfedges_around_target(pmesh.halfedge_v(v_max)) {
            if compare_slope_3(&pmesh.point(pmesh.source(he)), &pmesh.point(v_max), &pmesh.point(pmesh.source(min_slope_he)), &pmesh.point(v_max)) == SMALLER {
                min_slope_he = he;
            }
        }

        // We compute the orientations of the two triangles incident to the edge
        // of `min_slope_he` projected in the xy-plane. We can conclude using
        // the 2D orientation of the 3D triangle that is the top one along the z-axis
        // in the neighborhood of `min_slope_he`.
        let p1 = pmesh.point(pmesh.source(min_slope_he));
        let p2 = pmesh.point(pmesh.target(min_slope_he));
        let p3 = pmesh.point(pmesh.target(pmesh.next(min_slope_he)));
        let p4 = pmesh.point(pmesh.target(pmesh.next(pmesh.opposite(min_slope_he))));

        let p1p2p3_2d = orientation_xy(&p1, &p2, &p3);
        let p2p1p4_2d = orientation_xy(&p2, &p1, &p4);

        debug_assert!(p1p2p3_2d != COLLINEAR || p2p1p4_2d != COLLINEAR); // no self-intersection

        if p1p2p3_2d == COLLINEAR {
            return p2p1p4_2d == LEFT_TURN;
        }
        if p2p1p4_2d == COLLINEAR {
            return p1p2p3_2d == LEFT_TURN;
        }

        // if the local dihedral angle is strictly larger that PI/2, we can conclude with any of two triangles
        if p1p2p3_2d == p2p1p4_2d {
            return p1p2p3_2d == LEFT_TURN;
        }

        // if p1p2p3_2d is left turn, then it must be the top face so that the orientation is outward oriented
        if p1p2p3_2d == LEFT_TURN {
            return orientation_3(&p1, &p2, &p3, &p4) == NEGATIVE;
        }

        // same test with the other face
        debug_assert!(p2p1p4_2d == LEFT_TURN);
        orientation_3(&p2, &p1, &p4, &p3) == NEGATIVE
    }
}

/// orientation.h:184-233 `is_outward_oriented(tm, np)`: at the non-isolated vertex of maximal z
/// (the first of them in vertex order)
pub fn is_outward_oriented(tm: &Surface_mesh) -> bool {
    if tm.faces().next().is_none() {
        return true;
    }
    //find the vertex with maximal z coordinate
    let mut vit = tm.vertices();
    let mut v_max = vit.next().expect("a vertex");
    for v in vit {
        // skip isolated vertices
        if tm.halfedge_v(v) == Surface_mesh::null_halfedge() {
            continue;
        }
        if internal::compare_vertex_points_z_3(tm, v_max, v) {
            v_max = v;
        }
    }
    // only isolated vertices
    if tm.halfedge_v(v_max) == Surface_mesh::null_halfedge() {
        return true;
    }
    internal::is_outward_oriented(v_max, tm)
}

/// orientation.h:244-271 `reverse_orientation(first, pmesh)`: reverses the cycle of `first`
pub fn reverse_orientation(mut first: SM_Halfedge_index, pmesh: &Surface_mesh) {
    if first == SM_Halfedge_index::null() {
        return;
    }
    let last = first;
    let mut prev = first;
    let start = first;
    first = pmesh.next(first);
    let mut new_v = pmesh.target(start);
    while first != last {
        let tmp_v = pmesh.target(first);
        pmesh.set_target(first, new_v);
        pmesh.set_halfedge_v(new_v, first);
        new_v = tmp_v;
        let n = pmesh.next(first);
        pmesh.set_next(first, prev);
        prev = first;
        first = n;
    }
    pmesh.set_target(start, new_v);
    pmesh.set_halfedge_v(new_v, start);
    pmesh.set_next(start, prev);
}

/// orientation.h:277-298 `reverse_face_orientations(pmesh)`
pub fn reverse_face_orientations(pmesh: &Surface_mesh) {
    for fd in pmesh.faces() {
        reverse_orientation(pmesh.halfedge_f(fd), pmesh);
    }
    // Note: A border edge is now parallel to its opposite edge.
    // We scan all border edges for this property. If it holds, we
    // reorient the associated hole and search again until no border
    // edge with that property exists any longer. Then, all holes are
    // reoriented.
    let halfedges: Vec<SM_Halfedge_index> = pmesh.halfedges().collect();
    for h in halfedges {
        if pmesh.is_border_h(h) && pmesh.target(h) == pmesh.target(pmesh.opposite(h)) {
            reverse_orientation(h, pmesh);
        }
    }
}

/// orientation.h:339-366 `reverse_face_orientations(face_range, pmesh)`: each border cycle reversed
/// once
pub fn reverse_face_orientations_range(face_range: &[SM_Face_index], pmesh: &Surface_mesh) {
    for &fd in face_range {
        reverse_orientation(pmesh.halfedge_f(fd), pmesh);
    }

    // Note: A border edge is now parallel to its opposite edge.
    // We scan all border edges for this property. If it holds, we
    // reorient the associated hole and search again until no border
    // edge with that property exists any longer. Then, all holes are
    // reoriented.
    for &fd in face_range {
        for hd in pmesh.halfedges_around_face(pmesh.halfedge_f(fd)) {
            let ohd = pmesh.opposite(hd);
            if pmesh.is_border_h(ohd) && pmesh.target(hd) == pmesh.target(ohd) {
                reverse_orientation(ohd, pmesh);
            }
        }
    }
}

/// `dynamic_bitset::find_next(i)` (`find_first()` with `from = 0`)
fn find_from(bits: &[bool], from: usize) -> Option<usize> {
    (from..bits.len()).find(|&i| bits[i])
}

/// orientation.h:488-492 `enum Volume_error_code`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Volume_error_code {
    VALID_VOLUME,
    SURFACE_WITH_SELF_INTERSECTIONS,
    VOLUME_INTERSECTION,
    INCOMPATIBLE_ORIENTATION,
}

/// The two arms of `volume_connected_components` libslic3r reaches, by their named parameters
/// (both with `do_orientation_tests(true)` and no self-intersection tests)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Volume_connected_components_arm {
    /// `i_used_for_volume_orientation(true)`: `orient_to_bound_a_volume` (orientation.h 1381-1389)
    i_used_for_volume_orientation,
    /// `i_used_as_a_predicate(true)`: `does_bound_a_volume` (orientation.h 1272-1289)
    i_used_as_a_predicate,
}

/// orientation.h:814-1270 `volume_connected_components(tm, volume_id_map, np)` in the two arms
/// libslic3r reaches: the components, the orientation of each at its vertex of maximal z, the
/// nesting levels level by level; then for the volume orientation the early return at 1033-1040
/// with `nesting_levels` and `is_cc_outward_oriented` copied out, and for the predicate the
/// classification of the volumes, 0 at the first inconsistency, else 1. An empty mesh (no
/// component) skips both and returns 0 (`next_volume_id`), copying nothing (as in C++). The arm of
/// neither flag (volume ids and error codes for the caller) is OPEN.
#[allow(unused_assignments)]
fn volume_connected_components(tm: &Surface_mesh, arm: Volume_connected_components_arm, face_cc: &mut Vec<usize>, nesting_levels_out: &mut Vec<usize>, is_cc_outward_oriented_out: &mut Vec<bool>) -> usize {
    let used_as_a_predicate = arm == Volume_connected_components_arm::i_used_as_a_predicate;
    // set the connected component id of each face
    let nb_cc = connected_components(tm, face_cc);

    // contains for each CC the CC that are in its bounded side
    let mut nested_cc_per_cc: Vec<Vec<usize>> = vec![Vec::new(); nb_cc];

    let mut is_cc_outward_oriented: Vec<bool> = Vec::new();
    let mut nesting_levels: Vec<usize> = vec![0; nb_cc]; // indicates for each CC its nesting level

    let mut cc_handled = vec![false; nb_cc];
    let mut cc_volume_ids: Vec<usize> = vec![usize::MAX; nb_cc];
    let mut error_codes: Vec<Volume_error_code> = Vec::new();
    let mut next_volume_id = 0usize;
    let is_involved_in_self_intersection = vec![false; nb_cc];

    // Handle self-intersecting connected components: do_self_intersection_tests is false, so
    // si_faces stays empty
    let self_intersecting_cc: BTreeSet<(usize, usize)> = BTreeSet::new(); // due to self-intersections
    let sorted = |a: usize, b: usize| if a < b { (a, b) } else { (b, a) };

    if !cc_handled.iter().all(|&b| b) {
        // extract a vertex with max z coordinate for each connected component
        let mut xtrm_vertices: Vec<SM_Vertex_index> = vec![Surface_mesh::null_vertex(); nb_cc];
        for vd in tm.vertices() {
            let mut h = tm.halfedge_v(vd);
            if tm.is_border_h(h) {
                h = tm.opposite(h);
            }
            let cc_id = face_cc[tm.face(h).idx() as usize];
            if cc_handled[cc_id] {
                continue;
            }
            if xtrm_vertices[cc_id] == Surface_mesh::null_vertex() || tm.point(vd)[2] > tm.point(xtrm_vertices[cc_id])[2] {
                xtrm_vertices[cc_id] = vd;
            }
        }

        // fill orientation vector for each surface CC
        is_cc_outward_oriented.resize(nb_cc, false);
        for cc_id in 0..nb_cc {
            if cc_handled[cc_id] {
                continue;
            }
            is_cc_outward_oriented[cc_id] = internal::is_outward_oriented(xtrm_vertices[cc_id], tm);
        }

        //collect faces per CC
        let mut faces_per_cc: Vec<Vec<SM_Face_index>> = vec![Vec::new(); nb_cc];
        let mut nb_faces_per_cc: Vec<usize> = vec![0; nb_cc];
        for fd in tm.faces() {
            nb_faces_per_cc[face_cc[fd.idx() as usize]] += 1;
        }
        for i in 0..nb_cc {
            if !cc_handled[i] {
                faces_per_cc[i].reserve(nb_faces_per_cc[i]);
            }
        }
        for fd in tm.faces() {
            faces_per_cc[face_cc[fd.idx() as usize]].push(fd);
        }

        // init the main loop
        let mut nested_cc_per_cc_shared: Vec<Vec<usize>> = vec![Vec::new(); nb_cc];
        let mut level_k_nestings: Vec<Vec<bool>> = vec![cc_handled.iter().map(|&b| !b).collect()];

        // the following loop is exploring the nesting level by level (0 -> max_level)
        let mut k = 0usize;
        while !level_k_nestings.is_empty() {
            let mut level_k_plus_1_nestings: Vec<Vec<bool>> = Vec::new();
            for mut cc_to_handle in level_k_nestings.iter().cloned() {
                debug_assert!(cc_to_handle.iter().any(|&b| b));
                while cc_to_handle.iter().any(|&b| b) {
                    //extract a vertex with max z amongst all components
                    let mut xtrm_cc_id = find_from(&cc_to_handle, 0).unwrap();
                    let mut id = find_from(&cc_to_handle, xtrm_cc_id + 1);
                    while let Some(i) = id {
                        if tm.point(xtrm_vertices[i])[2] > tm.point(xtrm_vertices[xtrm_cc_id])[2] {
                            xtrm_cc_id = i;
                        }
                        id = find_from(&cc_to_handle, i + 1);
                    }
                    cc_to_handle[xtrm_cc_id] = false;
                    nesting_levels[xtrm_cc_id] = k;

                    // collect id inside xtrm_cc_id CC
                    let side_of_cc = Side_of_triangle_mesh::from_faces(&faces_per_cc[xtrm_cc_id], tm);

                    let mut cc_intersecting: Vec<usize> = Vec::new(); // contains id of CC intersecting xtrm_cc_id

                    let mut nested_cc_to_handle = vec![false; nb_cc];
                    let mut id = find_from(&cc_to_handle, 0);
                    while let Some(i) = id {
                        if self_intersecting_cc.contains(&sorted(xtrm_cc_id, i)) {
                            cc_intersecting.push(i);
                        } else if side_of_cc.bounded_side(&tm.point(xtrm_vertices[i])) == Bounded_side::ON_BOUNDED_SIDE {
                            nested_cc_per_cc[xtrm_cc_id].push(i);
                            // mark nested CC as handle and collect them for the handling of the next level
                            nested_cc_to_handle[i] = true;
                            cc_to_handle[i] = false;
                        }
                        id = find_from(&cc_to_handle, i + 1);
                    }

                    //for each CC intersecting xtrm_cc_id, find the CCs included in both
                    for &i in &cc_intersecting {
                        let side_of_cc = Side_of_triangle_mesh::from_faces(&faces_per_cc[i], tm);
                        for &ncc_id in &nested_cc_per_cc[xtrm_cc_id] {
                            if self_intersecting_cc.contains(&sorted(ncc_id, i)) {
                                continue;
                            }
                            if side_of_cc.bounded_side(&tm.point(xtrm_vertices[ncc_id])) == Bounded_side::ON_BOUNDED_SIDE {
                                nested_cc_per_cc_shared[i].push(ncc_id);
                            }
                        }
                    }

                    if nested_cc_per_cc[xtrm_cc_id].is_empty() {
                        continue;
                    }
                    level_k_plus_1_nestings.push(nested_cc_to_handle);
                }
            }
            k += 1;
            level_k_nestings = level_k_plus_1_nestings;
        }

        // early return for orient_to_bound_a_volume
        if arm == Volume_connected_components_arm::i_used_for_volume_orientation {
            *nesting_levels_out = nesting_levels;
            *is_cc_outward_oriented_out = is_cc_outward_oriented;
            return 0;
        }

        // detect inconsistencies of the orientation at the level 0
        // and check if all CC at level 0 are in the same volume
        let mut ref_cc_id = nb_cc;
        let mut first_level = 0usize; // used to know if even or odd nesting is the top level
        for cc_id in 0..nb_cc {
            if cc_handled[cc_id] {
                continue;
            }
            if nesting_levels[cc_id] == 0 {
                if ref_cc_id == nb_cc {
                    ref_cc_id = cc_id;
                } else if is_cc_outward_oriented[cc_id] != is_cc_outward_oriented[ref_cc_id] {
                    debug_assert!(used_as_a_predicate);
                    return 0;
                }
            }
        }

        if !cc_handled.iter().all(|&b| b) && !is_cc_outward_oriented[ref_cc_id] {
            // all level 0 CC are in the same volume
            for cc_id in 0..nb_cc {
                if cc_handled[cc_id] {
                    continue;
                }
                if nesting_levels[cc_id] == 0 {
                    cc_handled[cc_id] = true;
                    cc_volume_ids[cc_id] = next_volume_id;
                }
            }
            next_volume_id += 1;
            error_codes.push(Volume_error_code::VALID_VOLUME);
            first_level = 1;
        }

        // apply volume classification using level 0 nesting
        let mut cc_id = 0usize;
        while !cc_handled.iter().all(|&b| b) && cc_id < nb_cc {
            let this = cc_id;
            cc_id += 1;
            if cc_handled[this] {
                continue;
            }
            if nesting_levels[this] % 2 != first_level {
                continue; // we look for outer boundaries of volume only
            }
            cc_handled[this] = true;
            cc_volume_ids[this] = next_volume_id;
            next_volume_id += 1;

            //if the CC is involved in a self-intersection all nested CC are put in a separate volumes
            if is_involved_in_self_intersection[this] {
                error_codes.push(Volume_error_code::VOLUME_INTERSECTION);
                for &ncc_id in &nested_cc_per_cc[this] {
                    cc_handled[ncc_id] = true;
                    cc_volume_ids[ncc_id] = next_volume_id;
                    next_volume_id += 1;
                    error_codes.push(Volume_error_code::VOLUME_INTERSECTION);
                }
                continue;
            } else if !is_cc_outward_oriented[this] {
                // invalid orientation, all children are marked as incorrectly oriented
                debug_assert!(used_as_a_predicate);
                return 0;
            } else {
                error_codes.push(Volume_error_code::VALID_VOLUME);
            }

            for &ncc_id in &nested_cc_per_cc[this] {
                if nesting_levels[ncc_id] == nesting_levels[this] + 1 {
                    cc_handled[ncc_id] = true;
                    if is_cc_outward_oriented[this] == is_cc_outward_oriented[ncc_id] {
                        // the surface component has an incorrect orientation wrt to its parent:
                        // we dump it and all included surface components as independant volumes.
                        cc_volume_ids[ncc_id] = next_volume_id;
                        next_volume_id += 1;
                        error_codes.push(Volume_error_code::INCOMPATIBLE_ORIENTATION);
                        debug_assert!(used_as_a_predicate);
                        return 0;
                    }
                    if is_involved_in_self_intersection[ncc_id] {
                        cc_volume_ids[ncc_id] = next_volume_id;
                        next_volume_id += 1;
                        error_codes.push(Volume_error_code::VOLUME_INTERSECTION);
                        for &nncc_id in &nested_cc_per_cc[ncc_id] {
                            if cc_handled[nncc_id] {
                                error_codes[cc_volume_ids[nncc_id]] = Volume_error_code::VOLUME_INTERSECTION;
                                continue;
                            }
                            cc_handled[nncc_id] = true;
                            cc_volume_ids[nncc_id] = next_volume_id;
                            next_volume_id += 1;
                            error_codes.push(Volume_error_code::VOLUME_INTERSECTION);
                        }
                        continue;
                    }
                    cc_volume_ids[ncc_id] = cc_volume_ids[this];
                }
            }
        }

        debug_assert!(used_as_a_predicate);
        *is_cc_outward_oriented_out = is_cc_outward_oriented;
        return 1;
    }
    let _ = (&cc_volume_ids, &error_codes);
    next_volume_id
}

/// orientation.h:1272-1295 `does_bound_a_volume(tm, np)` with the default named parameters
pub fn does_bound_a_volume(tm: &Surface_mesh) -> bool {
    debug_assert!(crate::boost::graph::helpers::is_closed(tm));
    let mut face_cc: Vec<usize> = vec![usize::MAX; tm.num_faces() as usize];
    let (mut nesting_levels, mut is_cc_outward_oriented) = (Vec::new(), Vec::new());
    let res = volume_connected_components(tm, Volume_connected_components_arm::i_used_as_a_predicate, &mut face_cc, &mut nesting_levels, &mut is_cc_outward_oriented);
    debug_assert!(res == 0 || res == 1);
    res != 0
}

/// orientation.h:1352-1415 `orient_to_bound_a_volume(tm, np)` with the default named parameters
/// (`outward_orientation(true)`)
pub fn orient_to_bound_a_volume(tm: &Surface_mesh) {
    let orient_outward = true;
    let mut face_cc: Vec<usize> = vec![usize::MAX; tm.num_faces() as usize];
    let mut nesting_levels: Vec<usize> = Vec::new();
    let mut is_cc_outward_oriented: Vec<bool> = Vec::new();

    volume_connected_components(tm, Volume_connected_components_arm::i_used_for_volume_orientation, &mut face_cc, &mut nesting_levels, &mut is_cc_outward_oriented);

    if nesting_levels.is_empty() {
        //case 1 cc: nesting_levels is empty only for a mesh without faces, where C++ reads
        //is_cc_outward_oriented[0] of an empty vector; reversing no face changes nothing either way
        if let Some(&o) = is_cc_outward_oriented.first() {
            if orient_outward != o {
                let faces: Vec<SM_Face_index> = tm.faces().collect();
                reverse_face_orientations_range(&faces, tm);
            }
        }
        return;
    }
    let nb_cc = nesting_levels.len();
    let mut cc_to_reverse = vec![false; nb_cc];
    for i in 0..nb_cc {
        if ((nesting_levels[i] % 2 == 0) == orient_outward) != is_cc_outward_oriented[i] {
            cc_to_reverse[i] = true;
        }
    }

    let faces_to_reverse: Vec<SM_Face_index> = tm.faces().filter(|f| cc_to_reverse[face_cc[f.idx() as usize]]).collect();

    reverse_face_orientations_range(&faces_to_reverse, tm);
}
