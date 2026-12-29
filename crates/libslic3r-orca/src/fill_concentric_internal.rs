//! Fill/FillConcentricInternal.cpp

use crate::fill_base::{Fill, FillParams};
use crate::fill_concentric::wall_tool_paths_params;
use crate::variable_width::variable_width;
use libslic3r::arachne::utils::extrusion_line::to_thick_polyline;
use libslic3r::arachne::wall_tool_paths::WallToolPaths;
use libslic3r::extrusion_entity::{ExtrusionEntityCollection, ExtrusionEntityType};
use libslic3r::geometry::{Point, Polygons, ThickPolylines};
use libslic3r::shortest_path::reorder_by_shortest_traverse;
use libslic3r::Result;
use libslic3r_snapmaker::fill_concentric::{all_extrusions, clip_and_keep_valid};

/// FillConcentricInternal.cpp:30-117 `FillConcentricInternal::fill_surface_extrusion`
pub(crate) fn fill_surface_extrusion(this: &Fill, params: &FillParams, out: &mut Vec<ExtrusionEntityType>) -> Result<()> {
    let mut thick_polylines_out = ThickPolylines::new();

    for expolygon in &this.no_overlap_expolygons {
        // no rotation is supported for this infill pattern
        let bbox_size = expolygon.contour.bounding_box().size();
        let min_spacing = params.flow.scaled_spacing();

        let loops_count = bbox_size.x.max(bbox_size.y) / min_spacing + 1;
        let polygons: Polygons = expolygon.to_polygons();

        let input_params = wall_tool_paths_params(this, |_| 0.4);
        let mut wall_tool_paths = WallToolPaths::new(polygons, min_spacing, min_spacing, loops_count as usize, 0, params.layer_height, input_params);

        // Split paths using a nearest neighbor search.
        let firts_poly_idx = thick_polylines_out.len();
        let last_pos = Point::new(0, 0);
        for extrusion in &all_extrusions(&mut wall_tool_paths) {
            let mut thick_polyline = to_thick_polyline(extrusion);
            if extrusion.is_closed
                && thick_polyline.points.first() == thick_polyline.points.last()
                && thick_polyline.widths.first() == thick_polyline.widths.last()
            {
                thick_polyline.points.pop();
                let nearest_idx = last_pos.nearest_point_index(&thick_polyline.points) as usize;
                thick_polyline.points.rotate_left(nearest_idx);
                thick_polyline.widths.rotate_left(2 * nearest_idx);
                let front = thick_polyline.points[0];
                thick_polyline.points.push(front);
            }
            thick_polylines_out.push(thick_polyline);
        }

        clip_and_keep_valid(&mut thick_polylines_out, firts_poly_idx, this.base.loop_clipping);

        reorder_by_shortest_traverse(&mut thick_polylines_out);
    }

    let mut coll_nosort = ExtrusionEntityCollection::new();
    coll_nosort.no_sort = this.no_sort(); //can be sorted inside the pass

    if !thick_polylines_out.is_empty() {
        let new_flow = params.flow.with_spacing(this.base.spacing)?;
        variable_width(&thick_polylines_out, params.extrusion_role, &new_flow, &mut coll_nosort.entities);
    }

    if !coll_nosort.entities.is_empty() {
        out.push(ExtrusionEntityType::Collection(Box::new(coll_nosort)));
    }
    Ok(())
}
