//! Fill/FillHoneycomb.cpp. The corners of the hexagons are rounded before the lines are clipped, and the lines are not
//! simplified.

use crate::clipper_utils::*;
use crate::fill_base::{join_cut_outlines, multiline_fill, Fill, FillParams};
use crate::fill_corner_smoothing::smooth_polyline_corners;
use crate::fill_rectilinear::rotate_around;
use libslic3r::geometry::{align_to_grid_point, ExPolygon, Point, Polyline, Polylines};
use libslic3r::Coord;

/// FillHoneycomb.cpp:19-94 `FillHoneycomb::_fill_surface_single`
pub(crate) fn fill_surface_single(this: &Fill, params: &FillParams, direction: (f32, Point), expolygon: ExPolygon, polylines_out: &mut Polylines) {
    // hexagons math (the C++ keeps it in a cache by density and spacing)
    let min_spacing = this.scaled_spacing() as Coord * params.multiline as Coord;
    let distance = (min_spacing as f32 / params.density) as Coord;
    let hex_side = (distance as f64 / (3f64.sqrt() / 2.)) as Coord;
    let hex_width = distance * 2; // $m->{hex_width} == $m->{hex_side} * sqrt(3);
    let hex_height = hex_side * 2;
    let pattern_height = hex_height + hex_side;
    let y_short = (distance as f64 * 3f64.sqrt() / 3.) as Coord;
    let x_offset = min_spacing / 2;
    let y_offset = (x_offset as f64 * 3f64.sqrt() / 3.) as Coord;
    let hex_center = Point::new(hex_width / 2, hex_side);

    let mut all_polylines = Polylines::new();
    {
        // adjust actual bounding box to the nearest multiple of our hex pattern
        // and align it so that it matches across layers

        // rotate bounding box according to infill direction
        let mut bb_polygon = expolygon.contour.bounding_box().polygon();
        rotate_around(&mut bb_polygon.points, direction.0 as f64, hex_center);
        let mut bounding_box = bb_polygon.bounding_box();

        // extend bounding box so that our pattern will be aligned with other layers
        // $bounding_box->[X1] and [Y1] represent the displacement between new bounding box offset and old one
        // The infill is not aligned to the object bounding box, but to a world coordinate system. Supposedly good enough.
        bounding_box.merge_point(align_to_grid_point(bounding_box.min, Point::new(hex_width, pattern_height)));

        let mut x = bounding_box.min.x;
        while x <= bounding_box.max.x {
            let mut p = Polyline::new();
            let mut ax = [x + x_offset, x + distance - x_offset];
            for _ in 0..2 {
                p.points.reverse(); // turn first half upside down
                let mut y = bounding_box.min.y;
                while y <= bounding_box.max.y {
                    p.points.push(Point::new(ax[1], y + y_offset));
                    p.points.push(Point::new(ax[0], y + y_short - y_offset));
                    p.points.push(Point::new(ax[0], y + y_short + hex_side + y_offset));
                    p.points.push(Point::new(ax[1], y + y_short + hex_side + y_short - y_offset));
                    p.points.push(Point::new(ax[1], y + y_short + hex_side + y_short + hex_side + y_offset));
                    y += y_short + hex_side + y_short + hex_side;
                }
                ax[0] += distance;
                ax[1] += distance;
                ax.swap(0, 1); // draw symmetrical pattern
                x += distance;
            }
            rotate_around(&mut p.points, -direction.0 as f64, hex_center);
            // Orca: round the corners of the honeycomb cells. Done before the clipping, so that the
            // curves are cut by the region boundary just like the sharp path would be.
            smooth_polyline_corners(&mut p, params.corner_smoothing(), 0., None);
            all_polylines.push(p);
        }
    }
    // Apply multiline offset if needed
    multiline_fill(&mut all_polylines, params, this.base.spacing as f32);

    let mut all_polylines = intersection_pl(all_polylines.as_slice(), &expolygon);
    join_cut_outlines(&mut all_polylines, params);
    Fill::chain_or_connect_infill(all_polylines, &expolygon, polylines_out, this.base.spacing, params);
}
