//! Support/SupportSpotsGenerator.cpp: how far the walls of each layer curl up, for
//! `slowdown_for_curled_perimeters`.
//!
//! FIDELITY-NOTE: the rest of the file, the search for spots that need a support, is called by PrusaSlicer's automatic
//! painting alone and has no caller in the engine.

use crate::aabb_tree_lines::{Linef32, LinesDistancer, LinesDistancer32};
use crate::gcode::extrusion_processor::{estimate_curvatures, estimate_points_properties, to_unscaled_linesf, to_vec2f};
use crate::print::region_config;
use crate::print_config::flow_variant::{get_config_idx, ConfigFlowDomain};
use crate::config_access::ConfigAccess;
use libslic3r::extrusion_entity::{ExtrusionEntity, ExtrusionEntityType, ExtrusionRole};
use libslic3r::extrusion_entity_collection::ExtrusionEntityCollection;
use libslic3r::flow::FlowRole;
use libslic3r::geometry::{Line, Point, Vec2d};
use libslic3r::layer::Layer;
use libslic3r::libslic3r::scaling_factor;
use libslic3r::print::Print;
use libslic3r::Result;

/// SupportSpotsGenerator.hpp:34-50, the members of `Params` that `estimate_malformations` reads.
const BRIDGE_DISTANCE: f32 = 16.0; // mm
const MALFORMATION_DISTANCE_FACTORS: (f32, f32) = (0.2, 1.1);
const MAX_CURLED_HEIGHT_FACTOR: f32 = 10.0;
/// controls the spread of the area where slow down for curled overhangs is applied
const CURLED_DISTANCE_EXPANSION: f32 = 1.0;
const CURLING_TOLERANCE_LIMIT: f32 = 0.1;

/// PrintObject.cpp:684-707 `void PrintObject::estimate_curled_extrusions()` of every object (Print.cpp:2538-2546).
pub fn estimate_curled_extrusions(print: &mut Print) -> Result<()> {
    let process_idx = get_config_idx(print.config().engine_options.get(), ConfigFlowDomain::Process, 0);
    if !(0..print.num_print_regions()).any(|i| region_config(print.get_print_region(i)).bool_at("enable_overhang_speed", process_idx)) {
        return Ok(());
    }
    for object in print.objects_mut().iter_mut().filter(|object| !object.loaded_slicing) {
        estimate_malformations(object.layers_mut())?;
    }
    Ok(())
}

/// SupportSpotsGenerator.cpp:102-139 `float estimate_curled_up_height(...)`
pub fn estimate_curled_up_height(distance: f32, curvature: f32, layer_height: f32, flow_width: f32, prev_line_curled_height: f32) -> f32 {
    let mut curled_up_height = 0.0_f32;
    if (distance.abs() as f64) < 3.0 * flow_width as f64 {
        curled_up_height = (-layer_height).mul_add(0.75, prev_line_curled_height).max(0.0);
    }

    if distance > MALFORMATION_DISTANCE_FACTORS.0 * flow_width && distance < MALFORMATION_DISTANCE_FACTORS.1 * flow_width {
        // imagine the extrusion profile. The part that has been glued (melted) with the previous layer will be called anchored section
        // and the rest will be called curling section
        let curling_section = distance;

        // after extruding, the curling (floating) part of the extrusion starts to shrink back to the rounded shape of the nozzle
        // The anchored part not, because the melted material holds to the previous layer well.
        // We can assume for simplicity perfect equalization of layer height and raising part width, from which:
        let swelling_radius = (layer_height + curling_section) / 2.0;
        curled_up_height += ((swelling_radius - layer_height) / 2.0).max(0.0);

        // On convex turns, there is larger tension on the floating edge of the extrusion then on the middle section.
        // The tension is caused by the shrinking tendency of the filament, and on outer edge of convex trun, the expansion is greater and
        // thus shrinking force is greater. This tension will cause the curling section to curle up
        if curvature as f64 > 0.01 {
            let radius = (1.0 / curvature as f64) as f32;
            let curling_t = (radius / 100.0).sqrt();
            let b = curling_t * flow_width;
            let a = curling_section;
            let c = a.mul_add(a, -(b * b)).max(0.0).sqrt();

            curled_up_height += c;
        }
        curled_up_height = curled_up_height.min(MAX_CURLED_HEIGHT_FACTOR * layer_height);
    }

    curled_up_height
}

/// The walls of `ExtrusionEntityCollection::flatten()` with the role erExternalPerimeter, in its order.
fn external_perimeters<'a>(collection: &'a ExtrusionEntityCollection, out: &mut Vec<&'a dyn ExtrusionEntity>) {
    for entity in &collection.entities {
        let entity: &dyn ExtrusionEntity = match entity {
            ExtrusionEntityType::Collection(inner) => {
                external_perimeters(inner, out);
                continue;
            }
            ExtrusionEntityType::Path(path) => path,
            ExtrusionEntityType::MultiPath(multi_path) => multi_path,
            ExtrusionEntityType::Loop(extrusion_loop) => extrusion_loop,
        };
        if entity.role() == ExtrusionRole::ExternalPerimeter {
            out.push(entity);
        }
    }
}

/// SupportSpotsGenerator.cpp:141-215 `void estimate_malformations(LayerPtrs &layers, const Params &params)`
pub fn estimate_malformations(layers: &mut [Layer]) -> Result<()> {
    let mut prev_layer_lines = LinesDistancer32::new(Vec::new());
    let mut prev_curled_up_heights: Vec<f32> = Vec::new();

    for layer_idx in 0..layers.len() {
        let l = &layers[layer_idx];
        let boundary_lines = if l.lower_layer_id.is_some() { to_unscaled_linesf(&layers[layer_idx - 1].lslices) } else { Vec::new() };
        let prev_layer_boundary = LinesDistancer::new(boundary_lines);
        let mut current_layer_lines: Vec<Linef32> = Vec::new();
        let mut curled_up_heights: Vec<f32> = Vec::new();
        for layer_region in l.regions() {
            let mut extrusions = Vec::new();
            external_perimeters(&layer_region.perimeters, &mut extrusions);
            if extrusions.is_empty() {
                continue;
            }
            // get_flow_width(), SupportSpotsGenerator.cpp:89-100
            let flow_width = layer_region.flow(FlowRole::ExternalPerimeter, l.height)?.width() as f32;
            for extrusion in extrusions {
                let mut extrusion_pts: Vec<Point> = Vec::new();
                extrusion.collect_points(&mut extrusion_pts);
                let mut annotated_points = estimate_points_properties::<false>(&extrusion_pts, &prev_layer_lines, flow_width, BRIDGE_DISTANCE, -1.0);
                estimate_curvatures(&mut annotated_points, extrusion_pts.first() == extrusion_pts.last());
                for i in 0..annotated_points.len() {
                    let a = &annotated_points[i.saturating_sub(1)];
                    let b = &annotated_points[i];
                    let line_out = Linef32 { a: to_vec2f(a.position), b: to_vec2f(b.position) };

                    let middle = [0, 1].map(|k| 0.5 * (line_out.a[k] + line_out.b[k]));
                    let (middle_distance, bottom_line_idx) = prev_layer_lines.distance_from_lines_extra(middle);
                    let bottom_line_curled_up_height = bottom_line_idx.map_or(0.0, |idx| prev_curled_up_heights[idx]);

                    // correctify the distance sign using slice polygons
                    let boundary_distance = prev_layer_boundary.distance_from_lines::<true>(Vec2d::new(middle[0] as f64, middle[1] as f64));
                    let sign = if boundary_distance + ((0.5 * flow_width) as f64) < 0.0 { -1.0 } else { 1.0 };

                    curled_up_heights.push(estimate_curled_up_height(
                        middle_distance * sign * CURLED_DISTANCE_EXPANSION,
                        (0.5 * (a.curvature + b.curvature) as f64) as f32,
                        l.height as f32,
                        flow_width,
                        bottom_line_curled_up_height,
                    ));
                    current_layer_lines.push(line_out);
                }
            }
        }

        let new_scale = |p: [f32; 2]| Point::new((p[0] as f64 / scaling_factor()) as i64, (p[1] as f64 / scaling_factor()) as i64);
        layers[layer_idx].curled_lines = current_layer_lines
            .iter()
            .zip(&curled_up_heights)
            .filter(|(_, &height)| height > CURLING_TOLERANCE_LIMIT)
            .map(|(line, &height)| (Line::new(new_scale(line.a), new_scale(line.b)), height))
            .collect();

        prev_layer_lines = LinesDistancer32::new(current_layer_lines);
        prev_curled_up_heights = curled_up_heights;
    }
    Ok(())
}
