//! Fill/FillConcentric.cpp. The file compiled is the one of this repository's override layer
//! (`libslic3r/snapmaker/libslic3r/Fill/FillConcentric.cpp`), which gives the two members of `WallToolPathsParams` that the
//! engine leaves unset OrcaSlicer's default values.

use crate::clipper_utils::*;
use crate::config_access::ConfigAccess;
use crate::fill_base::{Fill, FillParams};
use crate::libslic3r::unscale_;
use libslic3r::arachne::utils::extrusion_line::{to_thick_polyline, ExtrusionLine};
use libslic3r::arachne::wall_tool_paths::{WallToolPaths, WallToolPathsParams};
use libslic3r::clipper_utils::cpp::union_pt_chained_outside_in;
use libslic3r::fill::fill_base::Fill as SharedFill;
use libslic3r::fill::fill_concentric::to_thick_polylines;
use libslic3r::geometry::{ExPolygon, Point, Polygons, Polylines, ThickPolyline, ThickPolylines};
use libslic3r::shortest_path::reorder_by_shortest_traverse;
use libslic3r::Result;

/// FillConcentric.cpp:12-65 `FillConcentric::_fill_surface_single(..., Polylines &)`
pub(crate) fn fill_surface_single(this: &mut Fill, params: &FillParams, _direction: (f32, Point), expolygon: ExPolygon, polylines_out: &mut Polylines) {
    // no rotation is supported for this infill pattern
    let bounding_box = expolygon.contour.bounding_box();

    let min_spacing = this.scaled_spacing() as i64;
    let mut distance = (min_spacing as f32 / params.density) as i64;

    if params.density > 0.9999f32 && !params.dont_adjust {
        distance = SharedFill::_adjust_solid_spacing(bounding_box.max.x - bounding_box.min.x, distance);
        this.base.spacing = unscale_(distance as f64);
    }

    let mut loops: Polygons = expolygon.to_polygons();
    let mut last = vec![expolygon];
    while !last.is_empty() {
        last = offset2_ex(last.as_slice(), -(distance + min_spacing / 2) as f32, (min_spacing / 2) as f32);
        loops.extend(to_polygons(last.as_slice()));
    }

    // generate paths from the outermost to the innermost, to avoid
    // adhesion problems of the first central tiny loops
    let loops = union_pt_chained_outside_in(&loops);

    // split paths using a nearest neighbor search
    let mut last_pos = Point::new(0, 0);
    for loop_ in &loops {
        let mut polyline = loop_.split_at_index(last_pos.nearest_point_index(&loop_.points));
        last_pos = polyline.last_point();
        // clip the paths to prevent the extruder from getting exactly on the first point of the loop
        // Keep valid paths only.
        polyline.clip_end(this.base.loop_clipping as f64);
        if polyline.is_valid() {
            polylines_out.push(polyline);
        }
    }
    //TODO: return ExtrusionLoop objects to get better chained paths,
    // otherwise the outermost loop starts at the closest point to (0, 0).
    // We want the loops to be split inside the G-code generator to get optimum path planning.
}

/// The widest parameters the concentric fills share (FillConcentric.cpp:84-96, FillConcentricInternal.cpp:34-47): all but the
/// length of a transition.
pub(crate) fn wall_tool_paths_params(this: &Fill, wall_transition_length: impl Fn(f64) -> f32) -> WallToolPathsParams {
    let print_config = this.print_config.expect("the concentric fills read the print configuration");
    let min_nozzle_diameter = print_config.floats("nozzle_diameter").iter().copied().fold(f64::INFINITY, f64::min);
    WallToolPathsParams {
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

/// `ThickPolyline::start_at_index(int index)`, Polyline.cpp:626-637. Make this closed ThickPolyline starting in the specified
/// index. On open ThickPolyline make no effect.
fn start_at_index(this: &mut ThickPolyline, index: i32) {
    if index != 0 && index + 1 != this.points.len() as i32 && this.points.first() == this.points.last() && this.widths.first() == this.widths.last() {
        this.points.pop();
        this.points.rotate_left(index as usize);
        this.widths.rotate_left(2 * index as usize);
        let front = this.points[0];
        this.points.push(front);
    }
}

/// The extrusions of every inset, in their order.
pub(crate) fn all_extrusions(wall_tool_paths: &mut WallToolPaths) -> Vec<ExtrusionLine> {
    wall_tool_paths.get_tool_paths().iter().flatten().filter(|extrusion| !extrusion.is_empty()).cloned().collect()
}

/// Clip the paths to prevent the extruder from getting exactly on the first point of the loop. Keep valid paths only.
pub(crate) fn clip_and_keep_valid(thick_polylines_out: &mut ThickPolylines, first: usize, loop_clipping: i64) {
    let clipped = thick_polylines_out.split_off(first);
    thick_polylines_out.extend(clipped.into_iter().filter_map(|mut polyline| {
        polyline.clip_end(loop_clipping as f64);
        polyline.is_valid().then_some(polyline)
    }));
}

/// FillConcentric.cpp:67-155 `FillConcentric::_fill_surface_single(..., ThickPolylines &)`
pub(crate) fn fill_surface_single_arachne(this: &mut Fill, params: &FillParams, expolygon: ExPolygon, thick_polylines_out: &mut ThickPolylines) -> Result<()> {
    // no rotation is supported for this infill pattern
    let bounding_box = expolygon.contour.bounding_box();
    let bbox_size = Point::new(bounding_box.max.x - bounding_box.min.x, bounding_box.max.y - bounding_box.min.y);
    let min_spacing = this.scaled_spacing() as i64;

    if params.density > 0.9999f32 && !params.dont_adjust {
        let loops_count = bbox_size.x.max(bbox_size.y) / min_spacing + 1;
        let polygons: Polygons = offset(&expolygon, min_spacing as f32 / 2.);

        let input_params = wall_tool_paths_params(this, |min_nozzle_diameter| (1.0 * min_nozzle_diameter) as f32);
        let mut wall_tool_paths = WallToolPaths::new(polygons, min_spacing, min_spacing, loops_count as usize, 0, params.layer_height, input_params);

        // Split paths using a nearest neighbor search.
        let firts_poly_idx = thick_polylines_out.len();
        let mut last_pos = Point::new(0, 0);
        for extrusion in &all_extrusions(&mut wall_tool_paths) {
            let mut thick_polyline = to_thick_polyline(extrusion);
            if extrusion.is_closed {
                let nearest = last_pos.nearest_point_index(&thick_polyline.points);
                start_at_index(&mut thick_polyline, nearest);
            }
            last_pos = thick_polyline.points[thick_polyline.points.len() - 1];
            thick_polylines_out.push(thick_polyline);
        }

        clip_and_keep_valid(thick_polylines_out, firts_poly_idx, this.base.loop_clipping);

        reorder_by_shortest_traverse(thick_polylines_out);
    } else {
        let mut polylines = Polylines::new();
        fill_surface_single(this, params, (0., Point::new(0, 0)), expolygon, &mut polylines);
        thick_polylines_out.extend(to_thick_polylines(polylines, min_spacing as f64));
    }
    Ok(())
}
