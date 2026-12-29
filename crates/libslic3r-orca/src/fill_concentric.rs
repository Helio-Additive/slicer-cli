//! Fill/FillConcentric.cpp. Several lines along a loop, rounded corners and the order of the loops are OrcaSlicer's own.

use crate::clipper_utils::*;
use crate::fill_base::{multiline_fill, Fill, FillParams};
use crate::fill_corner_smoothing::smooth_polygons_corners;
use crate::infill_pattern::SurfaceFillOrder;
use libslic3r::arachne::utils::extrusion_line::to_thick_polyline;
use libslic3r::arachne::wall_tool_paths::{WallToolPaths, WallToolPathsParams};
use libslic3r::clipper_utils::cpp::union_pt_chained_outside_in;
use libslic3r::fill::fill_base::Fill as SharedFill;
use libslic3r::fill::fill_concentric::to_thick_polylines;
use libslic3r::geometry::polygon::contains_polygon;
use libslic3r::geometry::{ExPolygon, Point, Polygons, Polylines, ThickPolylines};
use libslic3r::shortest_path::reorder_by_shortest_traverse;
use libslic3r::{Coord, Result};
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::fill_concentric::{all_extrusions, clip_and_keep_valid, start_at_index};
use libslic3r_snapmaker::libslic3r::{scale_, unscale_};

/// ExPolygon.cpp:115-125 `bool ExPolygon::contains(const Point &point, bool border_result) const`, the border counted in.
pub(crate) fn ex_polygon_contains(this: &ExPolygon, point: &Point) -> bool {
    contains_polygon(&this.contour, point, true) && !this.holes.iter().any(|hole| contains_polygon(hole, point, false))
}

/// FillConcentric.cpp:27-113 `FillConcentric::_fill_surface_single(..., Polylines &)`
pub(crate) fn fill_surface_single(this: &mut Fill, params: &FillParams, _direction: (f32, Point), expolygon: ExPolygon, polylines_out: &mut Polylines) {
    // no rotation is supported for this infill pattern
    let bounding_box = expolygon.contour.bounding_box();

    let min_spacing = (this.scaled_spacing() * params.multiline as f64) as Coord;
    let mut distance = (min_spacing as f32 / params.density) as Coord;
    // A non-positive step never shrinks the region, so the inset loop below would not end.
    if min_spacing <= 0 || distance <= 0 {
        return;
    }

    if params.density > 0.9999f32 && !params.dont_adjust {
        distance = SharedFill::_adjust_solid_spacing(bounding_box.size().x, distance);
        this.base.spacing = unscale_(distance as f64);
    }

    // Contract surface polygon by half line width to avoid excesive overlap with perimeter
    let contracted = offset_ex(&expolygon, -(scale_(0.5 * (params.multiline - 1) as f64 * this.base.spacing) as f32));

    let mut loops: Polygons = to_polygons(contracted.as_slice());

    let mut last = contracted.clone();
    while !last.is_empty() {
        last = offset2_ex(last.as_slice(), -(distance + min_spacing / 2) as f32, (min_spacing / 2) as f32);
        loops.extend(to_polygons(last.as_slice()));
    }

    // Orca: round the corners of the loops. Unlike the other patterns these are never clipped to the
    // fill region - they are its offsets - so a corner may only be rounded where the curve replacing it
    // stays inside. Rounding cuts toward the inside of the turn, which around a hole, at a concave
    // feature or across a thin region is outside the fill and would put the extrusion over a wall.
    // The reach is capped at half the distance between two loops as well: a loop is as long as the
    // object, and a corner cut by half of its side would swallow the neighbouring loops.
    let corner_stays_inside = |from: [f64; 2], to: [f64; 2]| {
        // The straight chord between the ends of the curve is the deepest the curve can cut.
        [0.25, 0.5, 0.75].into_iter().all(|t| {
            let sample = [from[0] + t * (to[0] - from[0]), from[1] + t * (to[1] - from[1])];
            let point = Point::new(sample[0] as Coord, sample[1] as Coord);
            contracted.iter().any(|region| ex_polygon_contains(region, &point))
        })
    };
    smooth_polygons_corners(&mut loops, params.corner_smoothing(), 0.5 * distance as f64, Some(Box::new(corner_stays_inside)));

    // generate paths from the outermost to the innermost, to avoid
    // adhesion problems of the first central tiny loops
    let mut loops = union_pt_chained_outside_in(&loops);

    // Orca: an outward fill order prints the innermost loops first instead.
    if params.fill_order == SurfaceFillOrder::Outward {
        loops.reverse();
    }

    // split paths using a nearest neighbor search
    let path_first = polylines_out.len();
    let mut last_pos = Point::new(0, 0);
    for loop_ in &loops {
        let polyline = loop_.split_at_index(last_pos.nearest_point_index(&loop_.points));
        last_pos = polyline.last_point();
        polylines_out.push(polyline);
    }

    // Apply multiline offset if needed
    multiline_fill(polylines_out, params, this.base.spacing as f32);

    // clip the paths to prevent the extruder from getting exactly on the first point of the loop
    // Keep valid paths only.
    let clipped = polylines_out.split_off(path_first.min(polylines_out.len()));
    polylines_out.extend(clipped.into_iter().filter_map(|mut polyline| {
        polyline.clip_end(this.base.loop_clipping as f64);
        polyline.is_valid().then_some(polyline)
    }));
    //TODO: return ExtrusionLoop objects to get better chained paths,
    // otherwise the outermost loop starts at the closest point to (0, 0).
    // We want the loops to be split inside the G-code generator to get optimum path planning.
}

/// The parameters that the concentric fills share (FillConcentric.cpp:134-141, FillConcentricInternal.cpp:47-54,
/// FillSpiralInset.cpp): all but the length of a transition.
pub(crate) fn wall_tool_paths_params(this: &Fill, wall_transition_length: impl Fn(f64) -> f32) -> WallToolPathsParams {
    let print_config = this.print_config.expect("the concentric fills read the print configuration");
    let min_nozzle_diameter = print_config.floats("nozzle_diameter").iter().copied().fold(f64::INFINITY, f64::min);
    WallToolPathsParams {
        // WallToolPaths.hpp:33-38, the defaults of the two
        min_length_factor: 0.5,
        is_top_or_bottom_layer: false,
        min_bead_width: (0.85 * min_nozzle_diameter) as f32,
        min_feature_size: (0.25 * min_nozzle_diameter) as f32,
        wall_transition_length: wall_transition_length(min_nozzle_diameter),
        wall_transition_angle: 10.,
        wall_transition_filter_deviation: (0.25 * min_nozzle_diameter) as f32,
        wall_distribution_count: 1,
        ..Default::default()
    }
}

/// FillConcentric.cpp:115-201 `FillConcentric::_fill_surface_single(..., ThickPolylines &)`
pub(crate) fn fill_surface_single_arachne(this: &mut Fill, params: &FillParams, expolygon: ExPolygon, thick_polylines_out: &mut ThickPolylines) -> Result<()> {
    // no rotation is supported for this infill pattern
    let bbox_size = expolygon.contour.bounding_box().size();
    let min_spacing = this.scaled_spacing() as Coord;
    if min_spacing <= 0 {
        return Ok(());
    }

    if params.density > 0.9999f32 && !params.dont_adjust {
        let loops_count = bbox_size.x.max(bbox_size.y) / min_spacing + 1;
        let polygons: Polygons = offset(&expolygon, min_spacing as f32 / 2.);

        let input_params = wall_tool_paths_params(this, |min_nozzle_diameter| (1.0 * min_nozzle_diameter) as f32);
        let mut wall_tool_paths = WallToolPaths::new(polygons, min_spacing, min_spacing, loops_count as usize, 0, params.layer_height, input_params);
        let mut all_extrusions = all_extrusions(&mut wall_tool_paths);

        // Orca: a forced fill order prints the loops in strictly monotonic depth order so
        // that surfaces broken up by holes or slots cannot hop outward and back inward.
        let forced_fill_order = params.fill_order != SurfaceFillOrder::Default;
        if forced_fill_order {
            let outward = params.fill_order == SurfaceFillOrder::Outward;
            all_extrusions.sort_by(|a, b| if outward { b.inset_idx.cmp(&a.inset_idx) } else { a.inset_idx.cmp(&b.inset_idx) });
        }

        // Split paths using a nearest neighbor search.
        let firts_poly_idx = thick_polylines_out.len();
        let mut last_pos = Point::new(0, 0);
        for extrusion in &all_extrusions {
            let mut thick_polyline = to_thick_polyline(extrusion);
            if extrusion.is_closed {
                let nearest = last_pos.nearest_point_index(&thick_polyline.points);
                start_at_index(&mut thick_polyline, nearest);
            }
            last_pos = thick_polyline.points[thick_polyline.points.len() - 1];
            thick_polylines_out.push(thick_polyline);
        }

        clip_and_keep_valid(thick_polylines_out, firts_poly_idx, this.base.loop_clipping);

        if !forced_fill_order {
            reorder_by_shortest_traverse(thick_polylines_out);
        }
    } else {
        let mut polylines = Polylines::new();
        fill_surface_single(this, params, (0., Point::new(0, 0)), expolygon, &mut polylines);
        thick_polylines_out.extend(to_thick_polylines(polylines, min_spacing as f64));
    }
    Ok(())
}
