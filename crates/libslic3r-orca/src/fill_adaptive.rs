//! Fill/FillAdaptive.cpp. The octree and the lines in it are the shared crate's; every region has the line spacing of its own
//! settings, and the octrees of the bodies of an object are separate.

mod multiline_paths;

use crate::clipper_utils::*;
use crate::fill_base::{join_cut_outlines, multiline_fill, Fill, FillParams};
use crate::infill_pattern::{is_octree_infill_pattern, InfillPattern};
use libslic3r::fill::fill_adaptive::{connect_lines_using_hooks, make_cubes_properties as cubes_of_spacing, CubeProperties, Filler};
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::geometry::{ExPolygon, Line, Polylines};
use libslic3r::print_object::PrintObject;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::fill_adaptive::max_nozzle_diameter;
use libslic3r_snapmaker::libslic3r::scale_;

/// FillAdaptive.cpp:1844-1957 `Filler::_fill_surface_single`
pub(crate) fn fill_surface_single(this: &Fill, params: &FillParams, thickness_layers: usize, expolygon: ExPolygon, polylines_out: &mut Polylines) {
    let octree = this.adapt_fill_octree.expect("assert (this->adapt_fill_octree)");
    let spacing = this.base.spacing;
    let mut all_polylines = Filler { z: this.base.z, spacing, adapt_fill_octree: Some(octree) }.lines_of_octree(octree);

    if params.multiline > 1 {
        let d1 = scale_(spacing) * params.multiline as f64;
        let mut cover = expolygon.bounding_box();
        cover.offset((4.0 * d1).trunc());
        // Rotate the family the paths run along with the layer, like the other multiline patterns.
        let sweep = (this.base.layer_id / thickness_layers.max(1) % 3) as i32;
        // Line ends overlap the walls they stop on by half a line, so that they bond.
        let lines: Vec<Line> = all_polylines.iter().map(|line| Line::new(line.points[0], line.points[1])).collect();
        let paths = multiline_paths::multiline_paths(&lines, d1, 0.5 * scale_(spacing), sweep, &cover);
        if !paths.is_empty() {
            all_polylines = paths;
        }
    }

    // Apply multiline offset if needed
    multiline_fill(&mut all_polylines, params, spacing as f32);

    // Crop all polylines
    let mut all_polylines = intersection_pl(all_polylines.as_slice(), &expolygon);
    join_cut_outlines(&mut all_polylines, params);

    if params.multiline != 1 {
        // if multiline is > 1 infill is ready to connect
        Fill::chain_or_connect_infill(all_polylines, &expolygon, polylines_out, spacing, params);
        return;
    }

    // After intersection_pl some polylines with only one line are split into more lines
    for polyline in &mut all_polylines {
        // FIXME assert that all the points are collinear and in between the start and end point.
        if polyline.points.len() > 2 {
            let last = polyline.points.len() - 1;
            polyline.points.drain(1..last);
        }
    }

    let hook_length = scale_(params.anchor_length as f64);
    let hook_length_max = scale_(params.anchor_length_max as f64);
    let all_polylines_with_hooks =
        if all_polylines.len() > 1 { connect_lines_using_hooks(all_polylines, &expolygon, spacing, hook_length, hook_length_max) } else { all_polylines };

    Fill::chain_or_connect_infill(all_polylines_with_hooks, &expolygon, polylines_out, spacing, params);
}

/// FillAdaptive.cpp:1969-1998
pub(crate) fn make_cubes_properties(max_cube_edge_length: f64, line_spacing: f64) -> Vec<CubeProperties> {
    let mut cubes_properties = cubes_of_spacing(max_cube_edge_length, line_spacing);
    // Orca: Ensure at least 2 levels so build_octree() will insert triangles.
    // Fixes scenario where adaptive fill is disconnected from walls on low densities
    if let [only] = cubes_properties[..] {
        let edge_length = only.edge_length * 2.0;
        cubes_properties.push(CubeProperties {
            edge_length,
            height: edge_length * 3f64.sqrt(),
            diagonal_length: edge_length * 2f64.sqrt(),
            line_z_distance: edge_length / 3f64.sqrt(),
            line_xy_distance: edge_length / 6f64.sqrt(),
        });
    }
    cubes_properties
}

/// FillAdaptive.cpp:304-323 `adaptive_fill_line_spacing`: the line spacing of the adaptive or support cubic infill of each
/// region of the object, zero for a region that generates no such infill.
pub fn adaptive_fill_line_spacing(print_object: &PrintObject) -> Vec<f64> {
    let max_nozzle_diameter = max_nozzle_diameter(print_object);
    let default_infill_extrusion_width = Flow::auto_extrusion_width(FlowRole::Infill, max_nozzle_diameter as f32 as f64);
    (0..print_object.num_printing_regions())
        .map(|region_id| {
            let Some(region) = print_object.printing_region(region_id) else { return 0. };
            let config = region.config().engine_options.get();
            let has_fill_surfaces =
                || print_object.layers().iter().any(|layer| layer.regions().get(region_id).is_some_and(|layerm| !layerm.fill_surfaces.surfaces.is_empty()));
            if config.float("sparse_infill_density") <= 0.
                || !is_octree_infill_pattern(InfillPattern::from_int(config.int("sparse_infill_pattern")))
                || !has_fill_surfaces()
            {
                return 0.;
            }
            let mut extrusion_width = config.float_or_percent("sparse_infill_line_width").get_abs_value(max_nozzle_diameter);
            if extrusion_width == 0. {
                extrusion_width = default_infill_extrusion_width;
            }
            extrusion_width / ((config.float("sparse_infill_density") / 100.) * 0.333333333f32 as f64) * config.int("fill_multiline") as f64
        })
        .collect()
}
