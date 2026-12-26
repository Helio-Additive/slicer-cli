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

pub use super::internal::corefinement::face_graph_output_builder::Boolean_operation_type;
use super::internal::corefinement::face_graph_output_builder::Face_graph_output_builder;

/// Why a boolean operation returned no result: CGAL's `Self_intersection_exception`
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Corefinement_error {
    Self_intersection(Self_intersection_exception),
}

/// corefinement.h:177-412 `corefine_and_compute_boolean_operations(tm1, tm2, output, np1, np2,
/// nps_out)` for output meshes other than `tm1` and `tm2` (`output[op]`, `Some` where requested;
/// in Rust a third `&mut` mesh cannot be one of the first two, so the in-place operations and
/// the `&tm1 == &tm2` case, 245-273, do not arise), with the default vertex point maps and face
/// indices, the edge-is-constrained maps of `np1` / `np2` and `out_edge_mark_maps` (`None`:
/// `No_mark`), the user visitor `uv` and `throw_on_self_intersection` of `np1`. The allocator's
/// inputs as for [`corefine`]. Returns, per operation, whether it is valid
/// (`ob.union_is_valid()`, ...), the visitor and the input edge maps.
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
pub fn corefine_and_compute_boolean_operations<UV: User_visitor>(
    tm1: &mut Surface_mesh,
    tm2: &mut Surface_mesh,
    output: &mut [Option<&mut Surface_mesh>; 4],
    np1: Corefine_parameters,
    np2: Corefine_parameters,
    out_edge_mark_maps: &mut [Option<Vec<bool>>; 4],
    uv: UV,
    tm1_lt_tm2: bool,
    face_boxes_below_edge_boxes: [bool; 2],
    cdt_face_block_ranks: std::collections::VecDeque<Vec<usize>>,
) -> Result<([bool; 4], UV, [Option<Vec<bool>>; 2]), Corefinement_error> {
    use super::internal::corefinement::face_graph_output_builder::{INTERSECTION, TM1_MINUS_TM2, TM2_MINUS_TM1, UNION};
    use crate::boost::graph::copy_face_graph::copy_face_graph;

    let throw_on_self_intersection = np1.throw_on_self_intersection;

    // handle case of empty meshes (isolated vertices are ignored)
    if tm1.number_of_faces() == 0 {
        if tm2.number_of_faces() == 0 {
            for out in output.iter_mut().flatten() {
                out.clear();
            }
            return Ok(([true; 4], uv, [np1.edge_is_constrained_map, np2.edge_is_constrained_map]));
        }
        // tm2 is not empty
        if let Some(out) = output[UNION as usize].as_deref_mut() {
            copy_face_graph(&*tm2, out);
        }
        if let Some(out) = output[INTERSECTION as usize].as_deref_mut() {
            out.clear();
        }
        if let Some(out) = output[TM1_MINUS_TM2 as usize].as_deref_mut() {
            out.clear();
        }
        if let Some(out) = output[TM2_MINUS_TM1 as usize].as_deref_mut() {
            copy_face_graph(&*tm2, out);
        }
        return Ok(([true; 4], uv, [np1.edge_is_constrained_map, np2.edge_is_constrained_map]));
    } else if tm2.number_of_faces() == 0 {
        // tm1 is not empty
        if let Some(out) = output[UNION as usize].as_deref_mut() {
            copy_face_graph(&*tm1, out);
        }
        if let Some(out) = output[INTERSECTION as usize].as_deref_mut() {
            out.clear();
        }
        if let Some(out) = output[TM2_MINUS_TM1 as usize].as_deref_mut() {
            out.clear();
        }
        if let Some(out) = output[TM1_MINUS_TM2 as usize].as_deref_mut() {
            copy_face_graph(&*tm1, out);
        }
        return Ok(([true; 4], uv, [np1.edge_is_constrained_map, np2.edge_is_constrained_map]));
    }

    let requested_output = [output[0].is_some(), output[1].is_some(), output[2].is_some(), output[3].is_some()];
    let ob = Face_graph_output_builder::new(tm1, tm2, requested_output);

    // surface intersection algorithm call
    let mut visitor = Surface_intersection_visitor_for_corefinement::new(uv, ob, tm1_lt_tm2);
    visitor.marks_on_edges = [np1.edge_is_constrained_map, np2.edge_is_constrained_map];
    visitor.cdt_face_block_ranks = cdt_face_block_ranks;
    let (mut nodes, mut visitor) = {
        let mut functor = Intersection_of_triangle_meshes::new(tm1, tm2, tm1_lt_tm2, visitor);
        functor.face_boxes_below_edge_boxes = face_boxes_below_edge_boxes;
        functor.run(throw_on_self_intersection, true).map_err(Corefinement_error::Self_intersection)?;
        (functor.nodes, functor.visitor)
    };
    // visitor.finalize(nodes, tm1, tm2, vpm1, vpm2) (intersection_impl.h 1683): steps 0-2, the
    // nodes, then output_builder(nodes, input_with_coplanar_faces, is_node_of_degree_one,
    // mesh_to_node_id_to_vertex) (Visitor.h 1413-1419)
    visitor.finalize_split(&mut nodes, tm1, tm2);
    visitor.finalize_triangulate(&mut nodes, tm1, tm2);
    {
        let v = &mut visitor;
        v.output_builder.call(&nodes, v.input_with_coplanar_faces, &v.is_node_of_degree_one, tm1, tm2, &mut v.marks_on_edges, output, out_edge_mark_maps, &mut v.user_visitor);
    }
    let ob = &visitor.output_builder;
    let valid = [ob.is_valid(Boolean_operation_type::UNION), ob.is_valid(Boolean_operation_type::INTERSECTION), ob.is_valid(Boolean_operation_type::TM1_MINUS_TM2), ob.is_valid(Boolean_operation_type::TM2_MINUS_TM1)];
    let marks = std::mem::take(&mut visitor.marks_on_edges);
    Ok((valid, visitor.user_visitor, marks))
}

/// The allocator's inputs of one boolean operation (see [`corefine`]): the meshes' address order,
/// the box vectors' order of the two filter calls, the CDT face block ranks
#[derive(Debug, Clone)]
pub struct Allocator_orders {
    pub tm1_lt_tm2: bool,
    pub face_boxes_below_edge_boxes: [bool; 2],
    pub cdt_face_block_ranks: std::collections::VecDeque<Vec<usize>>,
}

impl Default for Allocator_orders {
    /// The orders used where no measurement is given: `tm1` below `tm2`, the face boxes first,
    /// each triangulation's face blocks at increasing addresses
    fn default() -> Self {
        Allocator_orders { tm1_lt_tm2: true, face_boxes_below_edge_boxes: [true, true], cdt_face_block_ranks: std::collections::VecDeque::new() }
    }
}

fn corefine_and_compute_one(op: Boolean_operation_type, tm1: &mut Surface_mesh, tm2: &mut Surface_mesh, tm_out: &mut Surface_mesh, np1: Corefine_parameters, np2: Corefine_parameters, orders: Allocator_orders) -> Result<bool, Corefinement_error> {
    let mut output: [Option<&mut Surface_mesh>; 4] = [None, None, None, None];
    let i = op as usize;
    output[i] = Some(tm_out);
    let mut out_marks: [Option<Vec<bool>>; 4] = [None, None, None, None];
    let (valid, _, _) = corefine_and_compute_boolean_operations(tm1, tm2, &mut output, np1, np2, &mut out_marks, super::internal::corefinement::visitor::Default_visitor, orders.tm1_lt_tm2, orders.face_boxes_below_edge_boxes, orders.cdt_face_block_ranks)?;
    Ok(valid[i])
}

/// corefinement.h:556-578 `corefine_and_compute_union(tm1, tm2, tm_out, np1, np2, np_out)` with
/// the default output parameters and visitor
pub fn corefine_and_compute_union(tm1: &mut Surface_mesh, tm2: &mut Surface_mesh, tm_out: &mut Surface_mesh, np1: Corefine_parameters, np2: Corefine_parameters, orders: Allocator_orders) -> Result<bool, Corefinement_error> {
    corefine_and_compute_one(Boolean_operation_type::UNION, tm1, tm2, tm_out, np1, np2, orders)
}

/// corefinement.h:588-610 `corefine_and_compute_intersection(tm1, tm2, tm_out, np1, np2, np_out)`
pub fn corefine_and_compute_intersection(tm1: &mut Surface_mesh, tm2: &mut Surface_mesh, tm_out: &mut Surface_mesh, np1: Corefine_parameters, np2: Corefine_parameters, orders: Allocator_orders) -> Result<bool, Corefinement_error> {
    corefine_and_compute_one(Boolean_operation_type::INTERSECTION, tm1, tm2, tm_out, np1, np2, orders)
}

/// corefinement.h:620-643 `corefine_and_compute_difference(tm1, tm2, tm_out, np1, np2, np_out)`
pub fn corefine_and_compute_difference(tm1: &mut Surface_mesh, tm2: &mut Surface_mesh, tm_out: &mut Surface_mesh, np1: Corefine_parameters, np2: Corefine_parameters, orders: Allocator_orders) -> Result<bool, Corefinement_error> {
    corefine_and_compute_one(Boolean_operation_type::TM1_MINUS_TM2, tm1, tm2, tm_out, np1, np2, orders)
}
