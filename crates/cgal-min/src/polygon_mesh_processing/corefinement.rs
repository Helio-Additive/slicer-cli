//! CGAL/Polygon_mesh_processing/corefinement.h (CGAL 5.4): `corefine(tm1, tm2, np1, np2)`
//! (corefinement.h 320-410) with the named parameters libslic3r passes (CutSurface.cpp 1418-1422:
//! `visitor`, `edge_is_constrained_map`, `throw_on_self_intersection(false)` on the first mesh,
//! `do_not_modify(true)` on the second; 4089: the defaults). The vertex point maps are the meshes'
//! points; no non-manifold feature map is passed (`set_non_manifold_feature_map_*` of a default
//! parameter does nothing).
//!
//! Three inputs no C++ call site states and the Rust caller must give, all the allocator's: the
//! meshes' address order (`tm1_lt_tm2`: the corefinement keys its per-mesh maps by address), per
//! filter call whether the face boxes' vector lies below the edge boxes' (`face_boxes_below_edge_boxes`,
//! the R1042 FIDELITY-NOTE of intersection_impl.rs; MeshBoolean's and CutSurface's calls default to
//! `[true, true]`, the face boxes first), and the address ranks of each triangulation's face
//! blocks (`cdt_face_block_ranks`, face_graph_utils.rs; empty: increasing addresses).

use super::internal::corefinement::intersection_impl::{Intersection_of_triangle_meshes, Self_intersection_exception};
use super::internal::corefinement::visitor::{No_extra_output_from_corefinement, Surface_intersection_visitor_for_corefinement, User_visitor};
use crate::surface_mesh::Surface_mesh;

/// The named parameters `corefine` reads from one mesh's list
#[derive(Debug, Clone, Default)]
pub struct Corefine_parameters {
    /// `edge_is_constrained_map`: a `bool` per edge (grown with the mesh, new edges false), or
    /// `None` for the default `No_mark`
    pub edge_is_constrained_map: Option<Vec<bool>>,
    /// `throw_on_self_intersection` (read from the first list only; default false)
    pub throw_on_self_intersection: bool,
    /// `do_not_modify` (default false)
    pub do_not_modify: bool,
}

impl Corefine_parameters {
    /// Named_function_parameters.h `.edge_is_constrained_map(ecm)`
    pub fn edge_is_constrained_map(mut self, ecm: Vec<bool>) -> Self {
        self.edge_is_constrained_map = Some(ecm);
        self
    }
    /// Named_function_parameters.h `.throw_on_self_intersection(b)`
    pub fn throw_on_self_intersection(mut self, b: bool) -> Self {
        self.throw_on_self_intersection = b;
        self
    }
    /// Named_function_parameters.h `.do_not_modify(b)`
    pub fn do_not_modify(mut self, b: bool) -> Self {
        self.do_not_modify = b;
        self
    }
}

/// `CGAL::parameters` (Named_function_parameters.h): the named parameters `corefine` reads, each
/// starting a parameter list (`CGAL::parameters::all_default()` is `Corefine_parameters::default()`).
/// The `visitor` parameter is `corefine`'s `uv` argument.
pub mod parameters {
    use super::Corefine_parameters;

    /// `CGAL::parameters::edge_is_constrained_map(ecm)`
    pub fn edge_is_constrained_map(ecm: Vec<bool>) -> Corefine_parameters {
        Corefine_parameters::default().edge_is_constrained_map(ecm)
    }
    /// `CGAL::parameters::throw_on_self_intersection(b)`
    pub fn throw_on_self_intersection(b: bool) -> Corefine_parameters {
        Corefine_parameters::default().throw_on_self_intersection(b)
    }
    /// `CGAL::parameters::do_not_modify(b)`
    pub fn do_not_modify(b: bool) -> Corefine_parameters {
        Corefine_parameters::default().do_not_modify(b)
    }
    /// `CGAL::parameters::all_default()`
    pub fn all_default() -> Corefine_parameters {
        Corefine_parameters::default()
    }
}

/// face_graph_utils.h 46-58 `mark_all_edges(tm, ecm)`: every edge marked; nothing for `No_mark`
pub fn mark_all_edges(tm: &Surface_mesh, ecm: &mut Option<Vec<bool>>) {
    if let Some(v) = ecm.as_mut() {
        for e in tm.edges() {
            let i = e.idx() as usize;
            if v.len() <= i {
                v.resize(i + 1, false);
            }
            v[i] = true;
        }
    }
}

/// corefinement.h 320-410 `corefine(tm1, tm2, np1, np2)`: the intersection polylines of `tm1` and
/// `tm2` made edges of both meshes (of the one that may be modified), with the user's visitor `uv`.
/// Returns the visitor and both edge-is-constrained maps; `Err` where C++ throws
/// `Self_intersection_exception`. corefinement.h 371-376 (`&tm1 == &tm2`: every edge marked, nothing
/// else) is [`corefine_same_mesh`]: two `&mut` of one mesh cannot exist here.
pub fn corefine<UV: User_visitor>(
    tm1: &mut Surface_mesh,
    tm2: &mut Surface_mesh,
    np1: Corefine_parameters,
    np2: Corefine_parameters,
    uv: UV,
    tm1_lt_tm2: bool,
    face_boxes_below_edge_boxes: [bool; 2],
    cdt_face_block_ranks: std::collections::VecDeque<Vec<usize>>,
) -> Result<(UV, [Option<Vec<bool>>; 2]), Self_intersection_exception> {
    let mut const_mesh: Option<usize> = None;
    if np1.do_not_modify {
        if np2.do_not_modify {
            return Ok((uv, [np1.edge_is_constrained_map, np2.edge_is_constrained_map]));
        }
        const_mesh = Some(0);
    } else if np2.do_not_modify {
        const_mesh = Some(1);
    }

    let throw_on_self_intersection = np1.throw_on_self_intersection;

    // surface intersection algorithm call
    let mut visitor = Surface_intersection_visitor_for_corefinement::new(uv, No_extra_output_from_corefinement, tm1_lt_tm2);
    visitor.const_mesh = const_mesh;
    visitor.marks_on_edges = [np1.edge_is_constrained_map, np2.edge_is_constrained_map];
    visitor.cdt_face_block_ranks = cdt_face_block_ranks;
    let (mut nodes, mut visitor) = {
        let mut functor = Intersection_of_triangle_meshes::new(tm1, tm2, tm1_lt_tm2, visitor);
        functor.face_boxes_below_edge_boxes = face_boxes_below_edge_boxes;
        functor.run(throw_on_self_intersection, true)?;
        (functor.nodes, functor.visitor)
    };
    // the functor's last call, visitor.finalize(nodes, tm1, tm2, vpm1, vpm2) (intersection_impl.h
    // 1683), with the meshes mutable
    visitor.finalize_split(&mut nodes, tm1, tm2);
    visitor.finalize_triangulate(&mut nodes, tm1, tm2);
    let marks = std::mem::take(&mut visitor.marks_on_edges);
    Ok((visitor.user_visitor, marks))
}

/// corefinement.h 371-376, `corefine(tm, tm, np1, np2)`: `mark_all_edges(tm1, ecm1)` and
/// `mark_all_edges(tm2, ecm2)`, both of the one mesh
pub fn corefine_same_mesh(tm: &Surface_mesh, ecm1: &mut Option<Vec<bool>>, ecm2: &mut Option<Vec<bool>>) {
    mark_all_edges(tm, ecm1);
    mark_all_edges(tm, ecm2);
}
