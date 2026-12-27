//! Support/TreeSupportCommon.hpp. What OrcaSlicer does as Bambu Studio is `libslic3r::support::tree_support_common`.

use super::support_parameters::number_of_support_interface_bottom_layers;
use crate::extruder::cpp_clamp;
use crate::flow::{support_material_flow, support_material_interface_flow};
use crate::print_config::enums::SupportMaterialInterfacePattern as Pattern;
use crate::print_region;
use libslic3r::flow::{FlowResult, FlowRole};
use libslic3r::libslic3r::{scaling_factor, EPSILON};
use libslic3r::print::faithful as pf;
use libslic3r::slicing::SlicingParams;
use libslic3r::support::tree_support_common::{SupportMaterialInterfacePattern, TreeSupportMeshGroupSettings, TreeSupportSettings};
use libslic3r::Coord;
use libslic3r_snapmaker::config_access::ConfigAccess;
use std::f64::consts::PI as M_PI;

/// `scaled<double>(v)`
fn scaled(v: f64) -> f64 {
    v / scaling_factor()
}

/// `scaled<coord_t>(v)`
fn scaled_coord(v: f64) -> Coord {
    scaled(v) as Coord
}

/// TreeSupportCommon.hpp:41-105 `explicit TreeSupportMeshGroupSettings(const PrintObject &print_object)`.
/// `print_object.print()` is `print`; a flow that cannot be made is the `Err`.
pub fn tree_support_mesh_group_settings(print_object: &pf::PrintObject, print: &pf::Print) -> FlowResult<TreeSupportMeshGroupSettings> {
    let mut this = TreeSupportMeshGroupSettings::default();
    let print_config = print.config();
    let config = print_object.config();
    let slicing_params = print_object.slicing_parameters();
    let layer_height = config.float("layer_height");

    // Calculate maximum external perimeter width over all printing regions, taking into account the default layer height.
    let mut external_perimeter_width = 0.;
    for region_id in 0..print_object.num_printing_regions() {
        let region = print_object.printing_region(region_id);
        let region = region.borrow();
        let width = print_region::flow_of(print_config, config, region.config(), FlowRole::ExternalPerimeter, layer_height, false)
            .map_err(libslic3r::flow::FlowError::InvalidArgument)?
            .width() as f32 as f64; // `float Flow::width()`
        if external_perimeter_width < width {
            external_perimeter_width = width;
        }
    }

    this.layer_height = scaled_coord(layer_height);
    this.resolution = scaled_coord(print_config.float("resolution"));
    // Arache feature
    this.min_feature_size = scaled_coord(config.float("min_feature_size"));
    // +1 makes the threshold inclusive
    this.support_angle = 0.5 * M_PI - ((config.int("support_threshold_angle") + 1) as f64 * M_PI / 180.).clamp(0., 0.5 * M_PI);
    this.support_line_width = support_material_flow(print_object, print, layer_height as f32)?.scaled_width();
    this.support_roof_line_width = support_material_interface_flow(print_object, print, layer_height as f32)?.scaled_width();
    let bottom_interface_layers = number_of_support_interface_bottom_layers(config);
    this.support_bottom_enable = bottom_interface_layers > 0;
    this.support_bottom_height = if this.support_bottom_enable { bottom_interface_layers as Coord * this.layer_height } else { 0 };
    this.support_material_buildplate_only = config.boolean("support_on_build_plate_only");
    this.support_xy_distance = scaled_coord(config.float("support_object_xy_distance"));
    this.support_xy_distance_1st_layer = scaled_coord(config.float("support_object_first_layer_gap"));
    // Separation of interfaces, it is likely smaller than support_xy_distance.
    this.support_xy_distance_overhang = this.support_xy_distance.min(scaled_coord(0.5 * external_perimeter_width));
    this.support_top_distance = scaled_coord(slicing_params.gap_support_object);
    this.support_bottom_distance = scaled_coord(slicing_params.gap_object_support);
    let support_interface_top_layers = config.int("support_interface_top_layers");
    this.support_roof_enable = support_interface_top_layers > 0;
    this.support_roof_layers = support_interface_top_layers as Coord;
    this.support_floor_enable = bottom_interface_layers > 0;
    this.support_floor_layers = bottom_interface_layers as Coord;
    this.support_roof_pattern = roof_pattern(config.int("support_interface_pattern"));
    this.support_line_spacing = scaled_coord(config.float("support_base_pattern_spacing"));
    this.support_wall_count = config.int("tree_support_wall_count").max(1); // at least 1 wall for organic tree support
    this.support_roof_line_distance = scaled_coord(config.float("support_interface_spacing")) + this.support_roof_line_width;
    this.support_tree_branch_distance = scaled_coord(config.float("tree_support_branch_distance_organic"));
    this.support_tree_angle = (config.float("tree_support_branch_angle_organic") * M_PI / 180.).clamp(0., 0.5 * M_PI - EPSILON);
    this.support_tree_angle_slow = cpp_clamp(config.float("tree_support_angle_slow") * M_PI / 180., 0., this.support_tree_angle - EPSILON);
    this.support_tree_branch_diameter = scaled_coord(config.float("tree_support_branch_diameter_organic"));
    this.support_tree_branch_diameter_angle = (config.float("tree_support_branch_diameter_angle") * M_PI / 180.).clamp(0., 0.5 * M_PI - EPSILON);
    this.support_tree_top_rate = config.float("tree_support_top_rate"); // percent
    this.support_tree_tip_diameter = scaled_coord(config.float("tree_support_tip_diameter")).max(0).min(this.support_tree_branch_diameter);
    // TreeSupportCommon.hpp:152 `double minimum_roof_area { scaled<double>(scaled<double>(1.)) };`: no option sets it.
    this.minimum_roof_area = scaled(scaled(1.));
    Ok(this)
}

/// The value of OrcaSlicer's `enum SupportMaterialInterfacePattern` (PrintConfig.hpp:373-375) as the shared crate's, which
/// counts otherwise. The tree supports carry it along and do not read it; `smipSpiralInset` has no counterpart.
fn roof_pattern(pattern: i32) -> SupportMaterialInterfacePattern {
    match pattern {
        p if p == Pattern::SmipRectilinear as i32 => SupportMaterialInterfacePattern::smipRectilinear,
        p if p == Pattern::SmipConcentric as i32 => SupportMaterialInterfacePattern::smipConcentric,
        p if p == Pattern::SmipRectilinearInterlaced as i32 => SupportMaterialInterfacePattern::smipRectilinearInterlaced,
        p if p == Pattern::SmipGrid as i32 => SupportMaterialInterfacePattern::smipGrid,
        _ => SupportMaterialInterfacePattern::smipAuto,
    }
}

/// TreeSupportCommon.hpp:278-372 `explicit TreeSupportSettings(const TreeSupportMeshGroupSettings &mesh_group_settings,
/// const SlicingParameters &slicing_params)`, with `support_pattern(mesh_group_settings.support_pattern)`.
pub fn tree_support_settings(mesh_group_settings: &TreeSupportMeshGroupSettings, slicing_params: &SlicingParams, support_base_pattern: i32) -> TreeSupportSettings {
    let mut this = TreeSupportSettings::new(mesh_group_settings, slicing_params);
    this.support_pattern = support_base_pattern;
    this
}

/// TreeSupportCommon.hpp:609 `inline double tiny_area_threshold() { return sqr(scaled<double>(0.001)); }`
pub fn tiny_area_threshold() -> f64 {
    let side = scaled(0.001);
    side * side
}
