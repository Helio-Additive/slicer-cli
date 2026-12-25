//! Layer.cpp.

use crate::clipper_utils::offset_ex;
use crate::config_access::ConfigAccess;
use crate::layer_region::{self, PerimeterOutput};
use crate::print_config::enums::InfillPattern;
use libslic3r::clipper_utils::cpp::{IntersectionEx, CLIPPER_SAFETY_OFFSET};
use libslic3r::clipper_utils::ApplySafetyOffset;
use libslic3r::config::{ConfigEnum, ConfigOption};
use libslic3r::flow::FlowRole;
use libslic3r::geometry::ExPolygons;
use libslic3r::layer::Layer;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::surface::{to_expolygons, Surface, SurfaceType};
use libslic3r::surface_collection::SurfaceCollection;
use libslic3r::Result;

/// Layer.cpp:15-37 `SurfaceCollection split_fill_surfaces_by_region(const SurfaceCollection &fill_surfaces, const
/// SurfaceCollection &region_slices)`. The walls leave only stInternal, so the loop over the types of surfaces has one
/// pass that does anything.
fn split_fill_surfaces_by_region(fill_surfaces: &[Surface], region_slices: &SurfaceCollection) -> SurfaceCollection {
    let mut out = SurfaceCollection::new();
    if fill_surfaces.is_empty() || region_slices.surfaces.is_empty() {
        return out;
    }
    debug_assert!(fill_surfaces.iter().all(|s| s.surface_type == SurfaceType::Internal));

    let slices = to_expolygons(&region_slices.surfaces);
    let clipped = fill_surfaces.intersection_ex(slices.as_slice(), ApplySafetyOffset::Yes);
    if !clipped.is_empty() {
        out.append_expolygons(clipped, SurfaceType::Internal);
    }
    out
}

/// Layer.cpp:39-50 `SliceMergeKey slice_merge_key(const Surface &surface)`
fn slice_merge_key(surface: &Surface) -> (i32, f64, usize, f64, usize) {
    (surface.surface_type as i32, surface.thickness, surface.thickness_layers, surface.bridge_angle.unwrap_or(-1.), surface.extra_perimeters)
}

/// The options Layer.cpp:181-216 compares.
const PERIMETER_OPTIONS: [&str; 29] = [
    "wall_filament",
    "wall_loops",
    "wall_sequence",
    "is_infill_first",
    "inner_wall_speed",
    "outer_wall_speed",
    "small_perimeter_speed",
    "gap_infill_speed",
    "filter_out_gap_fill",
    "detect_overhang_wall",
    "overhang_reverse",
    "overhang_reverse_threshold",
    "wall_direction",
    "inner_wall_line_width",
    "outer_wall_line_width",
    "detect_thin_wall",
    "infill_wall_overlap",
    "top_bottom_infill_wall_overlap",
    "seam_slope_type",
    "seam_slope_conditional",
    "scarf_angle_threshold",
    "scarf_overhang_threshold",
    "scarf_joint_speed",
    "scarf_joint_flow_ratio",
    "seam_slope_start_height",
    "seam_slope_entire_loop",
    "seam_slope_min_length",
    "seam_slope_steps",
    "seam_slope_inner_walls",
];

/// Layer.cpp:179-217 `bool Layer::is_perimeter_compatible(const PrintRegion& a, const PrintRegion& b)`
pub fn is_perimeter_compatible(config: &DynamicPrintConfig, other_config: &DynamicPrintConfig) -> bool {
    let equal = |key: &str| -> bool {
        let (a, b): (&dyn ConfigOption, &dyn ConfigOption) = (config.member(key), other_config.member(key));
        a.operator_eq(b).unwrap_or_else(|e| panic!("option {key}: {e}"))
    };
    PERIMETER_OPTIONS.iter().all(|key| equal(key))
}

/// Layer.cpp:218-304 `void Layer::make_perimeters()`. Here the perimeters are created cummulatively for all layer regions
/// sharing the same parameters influencing the perimeters. The perimeter paths and the thin fills
/// (ExtrusionEntityCollection) are assigned to the first compatible layer region. The resulting fill surface is split back
/// among the originating regions.
///
/// `object_layers` are the layers of the object before this step, given only where [`reads_object_layers`] says so.
pub fn make_perimeters(this: &mut Layer, object_layers: Option<&[Layer]>) -> Result<()> {
    // keep track of regions whose perimeters we have already generated
    let mut done = vec![false; this.regions().len()];

    let clear = |this: &mut Layer, i: usize| {
        let layerm = &mut this.regions_mut()[i];
        layerm.perimeters.entities.clear();
        layerm.perimeter_islands.clear();
        layerm.fills.entities.clear();
        layerm.thin_fills.entities.clear();
    };

    for region_id in 0..this.regions().len() {
        if this.regions()[region_id].slices.surfaces.is_empty() {
            clear(this, region_id);
            continue;
        }
        if done[region_id] {
            continue;
        }
        done[region_id] = true;

        // find compatible regions
        let mut layerms = vec![region_id];
        clear(this, region_id);
        for it in region_id + 1..this.regions().len() {
            if !this.regions()[it].slices.surfaces.is_empty() {
                let config = |i: usize| this.regions()[i].region().config().engine_options.get();
                if is_perimeter_compatible(config(region_id), config(it)) {
                    clear(this, it);
                    layerms.push(it);
                    done[it] = true;
                }
            }
        }

        if layerms.len() == 1 {
            // optimization
            let output = layer_region::make_perimeters(this, region_id, &this.regions()[region_id].slices.surfaces, &layerms, object_layers)?;
            let PerimeterOutput { walls, fill_surfaces, fill_no_overlap } = output;
            let layerm = &mut this.regions_mut()[region_id];
            walls.store(layerm);
            layerm.fill_surfaces.surfaces = fill_surfaces;
            layerm.fill_no_overlap_expolygons.extend(fill_no_overlap);
            layerm.fill_expolygons = to_expolygons(&layerm.fill_surfaces.surfaces);
        } else {
            let mut new_slices = SurfaceCollection::new();
            // Use the region with highest infill rate, as the make_perimeters() function below decides on the gap fill based on the infill existence.
            let mut layerm_config = layerms[0];
            {
                // Keep surface typing intact when compatible regions are merged for perimeter generation.
                let density = |i: usize| this.regions()[i].region().config().engine_options.get().float("sparse_infill_density");
                let mut slices: Vec<Surface> = Vec::new();
                for &layerm in &layerms {
                    slices.extend(this.regions()[layerm].slices.surfaces.iter().cloned());
                    if density(layerm) > density(layerm_config) {
                        layerm_config = layerm;
                    }
                }
                // `std::map<SliceMergeKey, Surfaces>`: the groups in the order of their keys.
                slices.sort_by(|a, b| slice_merge_key(a).partial_cmp(&slice_merge_key(b)).expect("no NaN in a surface"));
                // merge the surfaces assigned to each group
                for group in slices.chunk_by(|a, b| slice_merge_key(a) == slice_merge_key(b)) {
                    new_slices.append_expolygons_templ(offset_ex(group, CLIPPER_SAFETY_OFFSET), &group[0]);
                }
            }

            // make perimeters
            let PerimeterOutput { walls, fill_surfaces, fill_no_overlap } =
                layer_region::make_perimeters(this, layerm_config, &new_slices.surfaces, &layerms, object_layers)?;
            walls.store(&mut this.regions_mut()[layerm_config]);

            // assign fill_surfaces to each layer
            if !fill_surfaces.is_empty() {
                for &l in &layerms {
                    let l = &mut this.regions_mut()[l];
                    // Separate the fill surfaces.
                    let split_fill_surfaces = split_fill_surfaces_by_region(&fill_surfaces, &l.slices);
                    l.fill_expolygons = to_expolygons(&split_fill_surfaces.surfaces);
                    l.fill_surfaces = split_fill_surfaces;
                    //BBS: Separate fill_no_overlap
                    let no_overlap: ExPolygons = l.slices.surfaces.as_slice().intersection_ex(fill_no_overlap.as_slice(), ApplySafetyOffset::Yes);
                    l.fill_no_overlap_expolygons = no_overlap;
                }
            }
        }
    }
    Ok(())
}

/// Whether [`make_perimeters`] reads the layer above through its object: `upper_slices_same_region`, which the wall
/// generators read with `interface_shells`.
pub fn reads_object_layers(object_config: &DynamicPrintConfig) -> bool {
    object_config.boolean("interface_shells")
}

/// Layer.cpp:420-467 `coordf_t Layer::get_sparse_infill_max_void_area()`
pub fn get_sparse_infill_max_void_area(this: &Layer) -> Result<f64> {
    let mut max_void_area = 0f64;
    for layerm in this.regions() {
        let flow = layerm.flow(FlowRole::Infill, this.height)?;
        let config = layerm.region().config().engine_options.get();
        let density = config.float("sparse_infill_density") as f32;
        let pattern = <InfillPattern as ConfigEnum>::from_int(config.int("sparse_infill_pattern"));
        if density == 0. {
            return Ok(-1.);
        }

        //BBS: rough estimation and need to be optimized
        let spacing = (flow.scaled_spacing() as f32 * (100. - density) / density) as f64;
        max_void_area = max_void_area.max(match pattern {
            InfillPattern::IpGrid | InfillPattern::IpLateralLattice | InfillPattern::IpHoneycomb | InfillPattern::IpLightning => 4.0 * spacing * spacing,
            InfillPattern::IpCubic | InfillPattern::IpAdaptiveCubic | InfillPattern::IpTriangles | InfillPattern::IpStars | InfillPattern::IpSupportCubic => {
                4.5 * spacing * spacing
            }
            _ => spacing * spacing,
        });
    }
    Ok(max_void_area)
}
