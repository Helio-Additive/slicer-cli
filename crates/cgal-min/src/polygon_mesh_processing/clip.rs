//! CGAL/Polygon_mesh_processing/clip.h (CGAL 5.4): `clip(tm, clipper, np_tm, np_c)` as
//! CutSurface.cpp 2577-2589 calls it (`np_tm = visitor(v).throw_on_self_intersection(false)`,
//! `np_c = throw_on_self_intersection(false)`: no `do_not_modify`, no `clip_volume`), i.e.
//! clip.h 590-612's last line, `corefine_and_compute_intersection(tm, clipper, tm,
//! np_tm.use_bool_op_to_clip_surface(true), np_c)`: the intersection written into `tm` itself by
//! Face_graph_output_builder's in-place branch with the clipping of a surface
//! (face_graph_output_builder.rs). `do_not_modify` on the clipper (clip.h 600-605,
//! `generic_clip_impl`) and `clip_volume` are not ported: the parameters here cannot ask for them.

use super::corefinement::{Allocator_orders, Corefine_parameters, Corefinement_error};
use super::internal::corefinement::face_graph_output_builder::{Face_graph_output_builder, INTERSECTION};
use super::internal::corefinement::intersection_impl::Intersection_of_triangle_meshes;
use super::internal::corefinement::visitor::{Surface_intersection_visitor_for_corefinement, User_visitor};
use crate::surface_mesh::Surface_mesh;

/// clip.h 590-612 `clip(tm, clipper, np_tm, np_c)` with `np_tm`'s visitor `uv` and edge map, the
/// allocator's orders as for `corefine`: whether the output is manifold
/// (`ob.intersection_is_valid()`), the visitor and the two edge-is-constrained maps
#[allow(clippy::type_complexity)]
pub fn clip<UV: User_visitor>(tm: &mut Surface_mesh, clipper: &mut Surface_mesh, np_tm: Corefine_parameters, np_c: Corefine_parameters, uv: UV, orders: Allocator_orders) -> Result<(bool, UV, [Option<Vec<bool>>; 2]), Corefinement_error> {
    debug_assert!(!np_c.do_not_modify, "clip with do_not_modify (generic_clip_impl) is not ported");
    // corefine_and_compute_intersection(tm, clipper, tm, np_tm.use_bool_op_to_clip_surface(true),
    // np_c) = corefine_and_compute_boolean_operations with output[INTERSECTION] = &tm
    // (corefinement.h 177-412)
    let throw_on_self_intersection = np_tm.throw_on_self_intersection;

    // handle case of empty meshes (isolated vertices are ignored)
    if tm.number_of_faces() == 0 || clipper.number_of_faces() == 0 {
        // output[INTERSECTION] is tm: cleared in each of the three cases
        tm.clear();
        return Ok((true, uv, [np_tm.edge_is_constrained_map, np_c.edge_is_constrained_map]));
    }

    let mut ob = Face_graph_output_builder::new(tm, clipper, [false, true, false, false]);
    ob.inplace_tm1 = Some(INTERSECTION as usize);
    // special case used for clipping open meshes (use_compact_clipper defaults to true)
    ob.setup_for_clipping_a_surface(true);

    let mut visitor = Surface_intersection_visitor_for_corefinement::new(uv, ob, orders.tm1_lt_tm2);
    visitor.marks_on_edges = [np_tm.edge_is_constrained_map, np_c.edge_is_constrained_map];
    visitor.cdt_face_block_ranks = orders.cdt_face_block_ranks;
    let (mut nodes, mut visitor) = {
        let mut functor = Intersection_of_triangle_meshes::new(tm, clipper, orders.tm1_lt_tm2, visitor);
        functor.face_boxes_below_edge_boxes = orders.face_boxes_below_edge_boxes;
        functor.run(throw_on_self_intersection, true).map_err(Corefinement_error::Self_intersection)?;
        (functor.nodes, functor.visitor)
    };
    visitor.finalize_split(&mut nodes, tm, clipper);
    visitor.finalize_triangulate(&mut nodes, tm, clipper);
    {
        let v = &mut visitor;
        let mut outputs: [Option<&mut Surface_mesh>; 4] = [None, None, None, None];
        let mut out_marks: [Option<Vec<bool>>; 4] = [None, None, None, None];
        v.output_builder.call(&nodes, v.input_with_coplanar_faces, &v.is_node_of_degree_one, tm, clipper, &mut v.marks_on_edges, &mut outputs, &mut out_marks, &mut v.user_visitor);
    }
    let valid = visitor.output_builder.is_valid(super::internal::corefinement::face_graph_output_builder::Boolean_operation_type::INTERSECTION);
    let marks = std::mem::take(&mut visitor.marks_on_edges);
    Ok((valid, visitor.user_visitor, marks))
}
