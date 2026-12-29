//! Layer.cpp: the walls of a layer.

use crate::gcode::pellet_g_code::is_pellet_printer;
use crate::clipper_utils::{diff_ex_safety, intersection_ex, offset_ex, to_polygons, union_ex};
use crate::layer_region;
use crate::print::get_extruder_id;
use libslic3r::clipper_utils::cpp::CLIPPER_SAFETY_OFFSET;
use libslic3r::config::ConfigOption;
use libslic3r::geometry::{ExPolygons, Polygons};
use libslic3r::layer::Layer;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::surface::{to_expolygons, Surface};
use libslic3r::surface_collection::SurfaceCollection;
use libslic3r::Result;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::layer_region::PerimeterOutput;

/// The options `is_perimeter_compatible` compares as a whole.
const PERIMETER_OPTIONS: [&str; 30] = [
    "outer_wall_filament_id",
    "inner_wall_filament_id",
    "wall_loops",
    "wall_sequence",
    "is_infill_first",
    "filter_out_gap_fill",
    "detect_overhang_wall",
    "unsupported_wall_last",
    "overhang_reverse",
    "overhang_reverse_threshold",
    "wall_direction",
    "detect_thin_wall",
    "infill_wall_overlap",
    "top_bottom_infill_wall_overlap",
    // Orca: these flags directly change the effective wall count produced by the perimeter
    // generator. If two regions disagree on any of them, merging their slices into one shared make_perimeters
    // call would silently use the first region's flag for both.
    "only_one_wall_first_layer",
    "only_one_wall_top",
    "min_width_top_surface",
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
    // `opt_serialize`
    "inner_wall_line_width",
    "outer_wall_line_width",
];

const SINGLE_PATH_OPTIONS: [&str; 3] = ["single_path_mode", "single_path_wall_ribs", "single_path_wall_rib_max_length"];

/// The speeds it compares for the extruder of the outer wall.
const PERIMETER_SPEEDS: [&str; 5] = ["inner_wall_speed", "outer_wall_speed", "small_perimeter_speed", "small_support_perimeter_speed", "gap_infill_speed"];

/// Layer.cpp:157-200 `bool Layer::is_perimeter_compatible(const Print& print, const PrintRegion& a, const PrintRegion& b)`
pub fn is_perimeter_compatible(print_config: &DynamicPrintConfig, config: &DynamicPrintConfig, other_config: &DynamicPrintConfig) -> bool {
    let equal = |key: &str| -> bool {
        let (a, b): (&dyn ConfigOption, &dyn ConfigOption) = (config.member(key), other_config.member(key));
        a.operator_eq(b).unwrap_or_else(|e| panic!("option {key}: {e}"))
    };
    let extruder = get_extruder_id(print_config, config.int("outer_wall_filament_id") as u32);
    PERIMETER_OPTIONS.iter().all(|key| equal(key))
        && PERIMETER_SPEEDS.iter().all(|key| {
            let (a, b) = (config.member(key), other_config.member(key));
            vector_item(a, extruder, key) == vector_item(b, extruder, key)
        })
        // Pellet printers (GingerSlicer): the ribs join the walls of one region.
        && (!is_pellet_printer(print_config) || SINGLE_PATH_OPTIONS.iter().all(|key| equal(key)))
}

/// `ConfigOptionVector::get_at(i)`, serialized: the speeds are numbers or numbers and percents.
fn vector_item(option: &dyn ConfigOption, i: usize, key: &str) -> String {
    let serialized = option.serialize().unwrap_or_else(|e| panic!("option {key}: {e}"));
    let mut values = serialized.split(',');
    let first = values.clone().next().unwrap_or_default();
    values.nth(i).unwrap_or(first).to_owned()
}

/// Layer.cpp:202-315 `void Layer::make_perimeters()`. Here the perimeters are created cummulatively for all layer regions
/// sharing the same parameters influencing the perimeters. The perimeter paths and the thin fills
/// (ExtrusionEntityCollection) are assigned to the first compatible layer region. The resulting fill surface is split back
/// among the originating regions.
///
/// `object_layers` are the layers of the object before this step, given only where the engine says that it reads them.
pub fn make_perimeters(this: &mut Layer, object_layers: Option<&[Layer]>) -> Result<()> {
    // keep track of regions whose perimeters we have already generated
    let mut done = vec![false; this.regions().len()];

    let clear_generated_extrusions = |this: &mut Layer, i: usize| {
        let layerm = &mut this.regions_mut()[i];
        layerm.perimeters.entities.clear();
        layerm.perimeter_islands.clear();
        layerm.fills.entities.clear();
        layerm.thin_fills.entities.clear();
    };

    for region_id in 0..this.regions().len() {
        if this.regions()[region_id].slices.surfaces.is_empty() {
            clear_generated_extrusions(this, region_id);
            continue;
        }
        if done[region_id] {
            continue;
        }
        done[region_id] = true;

        // find compatible regions
        let mut layerms = vec![region_id];
        for it in region_id + 1..this.regions().len() {
            if this.regions()[it].slices.surfaces.is_empty() {
                continue;
            }
            let config = |i: usize| this.regions()[i].region().config().engine_options.get();
            // Per-part gradient tags a region with its owning ModelVolume; merging two
            // differently-tagged regions would collapse volumes that need independent
            // gradient runs. Both tags are invalid unless per-part gradient is on, so
            // this is a no-op for every other configuration. (Layer.cpp:238-243)
            if this.regions()[region_id].region().gradient_volume_id() != this.regions()[it].region().gradient_volume_id() {
                continue;
            }
            let print_config = this.regions()[region_id].print_config().engine_options.get();
            if is_perimeter_compatible(print_config, config(region_id), config(it)) {
                clear_generated_extrusions(this, it);
                layerms.push(it);
                done[it] = true;
            }
        }

        // Orca: Unlike the compatible regions above, the initiating region has not
        // been cleared yet and may contain paths from a previous incompatible run.
        clear_generated_extrusions(this, region_id);
        if layerms.len() == 1 {
            // optimization
            let output = layer_region::make_perimeters(this, region_id, &this.regions()[region_id].slices.surfaces, &layerms, object_layers)?;
            let PerimeterOutput { walls, fill_surfaces, fill_no_overlap } = output;
            let layerm = &mut this.regions_mut()[region_id];
            walls.store(layerm);
            layerm.fill_surfaces.surfaces = fill_surfaces;
            layerm.fill_no_overlap_expolygons.extend(fill_no_overlap);
            layerm.fill_expolygons = to_expolygons(&layerm.fill_surfaces.surfaces);
            continue;
        }

        let mut new_slices = SurfaceCollection::new();
        // Use the region with highest infill rate, as the make_perimeters() function below decides on the gap fill based on the infill existence.
        let mut layerm_config = layerms[0];
        {
            let density = |i: usize| this.regions()[i].region().config().engine_options.get().float("sparse_infill_density");
            // group slices (surfaces) according to number of extra perimeters
            let mut slices: Vec<Surface> = Vec::new(); // `std::map<unsigned short, Surfaces>`: the groups in the order of their keys
            for &layerm in &layerms {
                slices.extend(this.regions()[layerm].slices.surfaces.iter().cloned());
                if density(layerm) > density(layerm_config) {
                    layerm_config = layerm;
                }
            }
            slices.sort_by_key(|surface| surface.extra_perimeters);
            // merge the surfaces assigned to each group
            for group in slices.chunk_by(|a, b| a.extra_perimeters == b.extra_perimeters) {
                new_slices.append_expolygons_templ(offset_ex(group, CLIPPER_SAFETY_OFFSET), &group[0]);
            }
        }

        // make perimeters
        let PerimeterOutput { walls, fill_surfaces, fill_no_overlap } =
            layer_region::make_perimeters(this, layerm_config, &new_slices.surfaces, &layerms, object_layers)?;
        walls.store(&mut this.regions_mut()[layerm_config]);

        // assign fill_surfaces to each layer
        if fill_surfaces.is_empty() {
            continue;
        }
        for &l in &layerms {
            let l = &mut this.regions_mut()[l];
            // Separate the fill surfaces.
            let expp = intersection_ex(fill_surfaces.as_slice(), l.slices.surfaces.as_slice());
            l.fill_expolygons = expp.clone();
            l.fill_surfaces.set_expolygons_templ(expp, &fill_surfaces[0]);
            //BBS: Separate fill_no_overlap
            l.fill_no_overlap_expolygons = intersection_ex(l.slices.surfaces.as_slice(), fill_no_overlap.as_slice());
        }

        // When counterbore hole bridging (chbFilled) is active, process_no_bridge may
        // create fill surfaces that extend beyond all region slices (e.g. by clearing
        // holes in the bridge expolygon). These "extra" fills are lost during the
        // intersection-based splitting above. Recover them and assign to the first
        // merged region so the sacrificial bridge layer is not broken.
        if this.regions()[layerm_config].region().config().engine_options.get().int("counterbore_hole_bridging") != 0 {
            let mut all_region_slices_p = Polygons::new();
            for &l in &layerms {
                all_region_slices_p.extend(to_polygons(&to_expolygons(&this.regions()[l].slices.surfaces)));
            }
            let extra_fill: ExPolygons = diff_ex_safety(fill_surfaces.as_slice(), all_region_slices_p.as_slice());
            if !extra_fill.is_empty() {
                let front = &mut this.regions_mut()[layerms[0]];
                front.fill_expolygons.extend(extra_fill.iter().cloned());
                front.fill_expolygons = union_ex(front.fill_expolygons.as_slice());
                front.fill_surfaces.append_expolygons_templ(extra_fill, &fill_surfaces[0]);
            }
        }
    }
    Ok(())
}
