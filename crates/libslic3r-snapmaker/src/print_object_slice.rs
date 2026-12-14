//! PrintObjectSlice.cpp.

use crate::clipper_utils::{diff_ex, intersection_ex, offset_ex, to_polygons, union_ex};
use crate::config_access::ConfigAccess;
use libslic3r::elephant_foot_compensation::elephant_foot_compensation_expolygons_with_flow;
use libslic3r::flow::FlowRole;
use libslic3r::geometry::{ExPolygons, Point, Polygons};
use libslic3r::layer::Layer;
use libslic3r::libslic3r::{scaled_epsilon, scaling_factor};
use libslic3r::print_object::PrintObject;
use libslic3r::print_object_slice::shrink_contour_holes as _shrink_contour_holes;
use libslic3r::shortest_path::chain_points;
use libslic3r::surface::{to_expolygons, SurfaceType};
use libslic3r::Result;

/// PrintObjectSlice.cpp:5333-5477, the end of `void PrintObject::slice_volumes()` ("Slicing volumes - make_slices in
/// parallel"): the XY contour and hole size compensation, the Elephant foot compensation of the first
/// `elefant_foot_compensation_layers` layers, and `Layer::make_slices()`. `mm_painted` is
/// `num_extruders > 1 && this->is_mm_painted()`.
pub fn make_slices_compensated(this: &mut PrintObject, mm_painted: bool) -> Result<()> {
    let m_config = this.config().engine_options.get().clone();
    // Compensation value, scaled. Only applying the negative scaling here, as the positive scaling has already been applied during slicing.
    let xy_hole_scaled = if mm_painted { 0. } else { (m_config.float("xy_hole_compensation") / scaling_factor()) as f32 };
    let xy_contour_scaled = if mm_painted { 0. } else { (m_config.float("xy_contour_compensation") / scaling_factor()) as f32 };
    let elephant_foot_compensation_scaled = if m_config.int("raft_layers") == 0 {
        // Only enable Elephant foot compensation if printing directly on the print bed.
        (m_config.float("elefant_foot_compensation") / scaling_factor()) as f32
    } else {
        0.
    };
    let elefant_foot_compensation_layers = m_config.int("elefant_foot_compensation_layers");
    // `static const float eps` of the C++: the value of the first object sliced by the process.
    let eps = (m_config.float("slice_closing_radius") / scaling_factor() * 1.5) as f32;

    // The uncompensated slices of each layer in case the Elephant foot compensation is applied.
    let uncompensated: Vec<Option<ExPolygons>> = this.parallel_for_layers(|layer_id, layer| {
        // Apply size compensation and perform clipping of multi-part objects.
        let elfoot = if elephant_foot_compensation_scaled > 0. && (layer_id as i32) < elefant_foot_compensation_layers {
            (elephant_foot_compensation_scaled / elefant_foot_compensation_layers as f32).mul_add(-(layer_id as f32), elephant_foot_compensation_scaled)
        } else {
            0.
        };
        let uncompensated = if layer.regions().len() == 1 {
            compensate_single_region(layer, xy_contour_scaled, xy_hole_scaled, elfoot)?
        } else {
            compensate_regions(layer, xy_contour_scaled, xy_hole_scaled, elfoot, eps)?
        };
        // Merge all regions' slices to get islands, chain them by a shortest path.
        layer.make_slices();
        Ok(uncompensated)
    })?;

    if elephant_foot_compensation_scaled > 0. {
        // The Elephant foot has been compensated, therefore the elefant_foot_compensation_layers layer's lslices are shrank with the Elephant foot compensation value.
        // Store the uncompensated value there.
        //BBS: sort the lslices_elfoot_uncompensated according to shortest path before saving
        //Otherwise the travel of the layer layer would be mess.
        let n = (elefant_foot_compensation_layers.max(0) as usize).min(uncompensated.len());
        for (layer, expolygons_uncompensated) in this.layers_mut().iter_mut().zip(uncompensated).take(n) {
            let mut expolygons_uncompensated = expolygons_uncompensated.unwrap_or_default();
            let ordering_points: Vec<Point> = expolygons_uncompensated.iter().map(|ex| ex.contour.first_point()).collect();
            let order = chain_points(&ordering_points, None);
            layer.lslices = order.into_iter().map(|i| std::mem::take(&mut expolygons_uncompensated[i])).collect();
        }
    }
    Ok(())
}

/// PrintObjectSlice.cpp:5364-5398: optimized version for a single region layer, growing or shrinking.
fn compensate_single_region(layer: &mut Layer, xy_contour_scaled: f32, xy_hole_scaled: f32, elfoot: f32) -> Result<Option<ExPolygons>> {
    let xy_compensation = |mut expolygons: ExPolygons| {
        if xy_contour_scaled > 0. || xy_hole_scaled > 0. {
            expolygons = _shrink_contour_holes(0f32.max(xy_contour_scaled) as f64, 0f32.max(xy_hole_scaled) as f64, &expolygons);
        }
        if xy_contour_scaled < 0. || xy_hole_scaled < 0. {
            expolygons = _shrink_contour_holes(0f32.min(xy_contour_scaled) as f64, 0f32.min(xy_hole_scaled) as f64, &expolygons);
        }
        expolygons
    };
    let height = layer.height;
    let layerm = &mut layer.regions_mut()[0];
    if elfoot > 0. {
        // Apply the elephant foot compensation and store the original layer slices without the Elephant foot compensation applied.
        let expolygons_to_compensate = xy_compensation(to_expolygons(&layerm.slices.surfaces));
        let flow = layerm.flow(FlowRole::ExternalPerimeter, height)?;
        // unscale<double>(elfoot)
        let compensated = elephant_foot_compensation_expolygons_with_flow(&expolygons_to_compensate, &flow, elfoot as f64 * scaling_factor());
        layerm.slices.set(&union_ex(&compensated[..]), SurfaceType::Internal);
        return Ok(Some(expolygons_to_compensate));
    }
    // Apply the XY contour and hole size compensation.
    if xy_contour_scaled != 0. || xy_hole_scaled != 0. {
        let expolygons = xy_compensation(to_expolygons(&layerm.slices.surfaces));
        layerm.slices.set(&expolygons, SurfaceType::Internal);
    }
    Ok(None)
}

/// PrintObjectSlice.cpp:5399-5452: a layer of several regions.
fn compensate_regions(layer: &mut Layer, xy_contour_scaled: f32, xy_hole_scaled: f32, elfoot: f32, eps: f32) -> Result<Option<ExPolygons>> {
    let mut uncompensated = None;
    let max_growth = xy_hole_scaled.max(xy_contour_scaled);
    let min_growth = xy_hole_scaled.min(xy_contour_scaled);
    if max_growth > 0. {
        //BBS: merge polygons because region can cut "holes".
        //Then, cut them to give them again later to their region
        let merged = layer.merged_f32(scaled_epsilon() as f32);
        let merged_poly_for_holes_growing =
            _shrink_contour_holes(0f32.max(xy_contour_scaled) as f64, 0f32.max(xy_hole_scaled) as f64, &union_ex(&merged[..]));

        // BBS: clipping regions, priority is given to the first regions.
        let mut processed = Polygons::new();
        let regions = layer.regions_mut();
        let n_regions = regions.len();
        for (region_id, layerm) in regions.iter_mut().enumerate() {
            let slices = to_expolygons(&layerm.slices.surfaces);
            let mut slices = intersection_ex(&offset_ex(&slices[..], max_growth)[..], &merged_poly_for_holes_growing[..]);

            //BBS: Trim by the slices of already processed regions.
            if region_id > 0 {
                slices = diff_ex(&to_polygons(&slices)[..], &processed[..]);
            }
            if region_id + 1 < n_regions {
                // Collect the already processed regions to trim the to be processed regions.
                processed.extend(to_polygons(&slices));
            }
            layerm.slices.set(&slices, SurfaceType::Internal);
        }
    }
    if min_growth < 0. || elfoot > 0. {
        // Apply the negative XY compensation. (the ones that is <0)
        let mut trimming;
        if elfoot > 0. {
            let expolygons_to_compensate = offset_ex(&layer.merged_f32(eps)[..], -eps);
            let flow = layer.regions()[0].flow(FlowRole::ExternalPerimeter, layer.height)?;
            trimming = elephant_foot_compensation_expolygons_with_flow(&expolygons_to_compensate, &flow, elfoot as f64 * scaling_factor());
            uncompensated = Some(expolygons_to_compensate);
        } else {
            trimming = layer.merged_f32(scaled_epsilon() as f32);
        }
        if min_growth < 0. {
            trimming = _shrink_contour_holes(0f32.min(xy_contour_scaled) as f64, 0f32.min(xy_hole_scaled) as f64, &trimming);
        }
        //BBS: trim surfaces
        let trimming = to_polygons(&trimming);
        for layerm in layer.regions_mut() {
            // BBS: split trimming result by region
            let contour_exp = to_expolygons(&layerm.slices.surfaces);
            layerm.slices.set(&intersection_ex(&contour_exp[..], &trimming[..]), SurfaceType::Internal);
        }
    }
    Ok(uncompensated)
}
