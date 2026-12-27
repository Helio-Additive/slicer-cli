//! Support/TreeSupportCommon.hpp of Snapmaker Orca: the settings of the organic tree support. The structs are the
//! shared crate's (`libslic3r::support::tree_support_common`); Snapmaker Orca fills them from other options than
//! Bambu Studio and leaves out its multi-diameter rules, so the constructors are ported here.

use crate::config_access::ConfigAccess;
use crate::flow::{support_material_flow, support_material_interface_flow};
use crate::print_region;
use libslic3r::flow::{FlowResult, FlowRole};
use libslic3r::print::faithful as pf;
use libslic3r::slicing::SlicingParams;
use libslic3r::support::tree_support_common::{SupportMaterialInterfacePattern, TreeSupportMeshGroupSettings, TreeSupportSettings};
use libslic3r::{Coord, CoordF};
use std::f64::consts::PI as M_PI;

const EPSILON: f64 = 1e-4;

// `scaled<coord_t>(v)`: `coord_t(v / SCALING_FACTOR)`.
fn scaled_coord(v: CoordF) -> Coord {
    (v / libslic3r::libslic3r::scaling_factor()) as Coord
}

// `scaled<double>(v)`.
fn scaled_f64(v: CoordF) -> CoordF {
    v / libslic3r::libslic3r::scaling_factor()
}

// `std::clamp<double>(v, lo, hi)`
fn clamp_f64(v: f64, lo: f64, hi: f64) -> f64 {
    if v < lo {
        lo
    } else if hi < v {
        hi
    } else {
        v
    }
}

/// TreeSupportCommon.hpp:38-100 `explicit TreeSupportMeshGroupSettings(const PrintObject &print_object)`.
/// `print_object.print()` is `print`; a flow that cannot be made is the `Err`.
pub fn tree_support_mesh_group_settings(print_object: &pf::PrintObject, print: &pf::Print) -> FlowResult<TreeSupportMeshGroupSettings> {
    let mut this = TreeSupportMeshGroupSettings::default();
    let print_config = print.config();
    let config = print_object.config();
    let slicing_params = print_object.slicing_parameters();

    // Calculate maximum external perimeter width over all printing regions, taking into account the default layer height.
    let mut external_perimeter_width: CoordF = 0.;
    for region_id in 0..print_object.num_printing_regions() {
        let region = print_object.printing_region(region_id);
        let region = region.borrow();
        let width = print_region::flow_of(print_config, config, region.config(), FlowRole::ExternalPerimeter, config.float("layer_height"), false)
            .map_err(libslic3r::flow::FlowError::InvalidArgument)?
            .width() as f32 as f64; // `float Flow::width()`
        // std::max<coordf_t>
        if external_perimeter_width < width {
            external_perimeter_width = width;
        }
    }

    this.layer_height = scaled_coord(config.float("layer_height"));
    this.resolution = scaled_coord(print_config.float("resolution"));
    // Arache feature
    this.min_feature_size = scaled_coord(config.float("min_feature_size"));
    // +1 makes the threshold inclusive
    this.support_angle = 0.5 * M_PI - clamp_f64((config.int("support_threshold_angle") + 1) as f64 * M_PI / 180., 0., 0.5 * M_PI);
    this.support_line_width = support_material_flow(print_object, print, config.float("layer_height") as f32)?.scaled_width();
    this.support_roof_line_width = support_material_interface_flow(print_object, print, config.float("layer_height") as f32)?.scaled_width();
    //FIXME add it to SlicingParameters and reuse in both tree and normal supports?
    let support_interface_top_layers = config.int("support_interface_top_layers");
    let support_interface_bottom_layers = config.int("support_interface_bottom_layers");
    this.support_bottom_enable = support_interface_top_layers > 0 && support_interface_bottom_layers != 0;
    this.support_bottom_height = if this.support_bottom_enable {
        (if support_interface_bottom_layers > 0 { support_interface_bottom_layers } else { support_interface_top_layers }) as Coord * this.layer_height
    } else {
        0
    };
    this.support_material_buildplate_only = config.boolean("support_on_build_plate_only");
    this.support_xy_distance = scaled_coord(config.float("support_object_xy_distance"));
    this.support_xy_distance_1st_layer = scaled_coord(config.float("support_object_first_layer_gap"));
    // Separation of interfaces, it is likely smaller than support_xy_distance.
    this.support_xy_distance_overhang = std::cmp::min(this.support_xy_distance, scaled_coord(0.5 * external_perimeter_width));
    this.support_top_distance = scaled_coord(slicing_params.gap_support_object);
    this.support_bottom_distance = scaled_coord(slicing_params.gap_object_support);
    this.support_roof_enable = support_interface_top_layers > 0;
    this.support_roof_layers = support_interface_top_layers as Coord;
    this.support_floor_enable = support_interface_bottom_layers > 0;
    this.support_floor_layers = support_interface_bottom_layers as Coord;
    this.support_roof_pattern = SupportMaterialInterfacePattern::from_i32(config.int("support_interface_pattern"));
    // this->support_pattern = config.support_base_pattern; kept by tree_support_settings(), the shared struct has no
    // such member.
    this.support_line_spacing = scaled_coord(config.float("support_base_pattern_spacing"));
    // at least 1 wall for organic tree support
    this.support_wall_count = std::cmp::max(1, config.int("tree_support_wall_count"));
    this.support_roof_line_distance = scaled_coord(config.float("support_interface_spacing")) + this.support_roof_line_width;
    this.support_tree_branch_distance = scaled_coord(config.float("tree_support_branch_distance_organic"));
    this.support_tree_angle = clamp_f64(config.float("tree_support_branch_angle_organic") * M_PI / 180., 0., 0.5 * M_PI - EPSILON);
    this.support_tree_angle_slow = clamp_f64(config.float("tree_support_angle_slow") * M_PI / 180., 0., this.support_tree_angle - EPSILON);
    this.support_tree_branch_diameter = scaled_coord(config.float("tree_support_branch_diameter_organic"));
    this.support_tree_branch_diameter_angle =
        clamp_f64(config.float("tree_support_branch_diameter_angle") * M_PI / 180., 0., 0.5 * M_PI - EPSILON);
    // percent
    this.support_tree_top_rate = config.float("tree_support_top_rate");
    this.minimum_roof_area = scaled_f64(scaled_f64(config.float("support_interface_min_area")));
    // std::clamp(scaled<coord_t>(config.tree_support_tip_diameter.value), (coord_t)0, this->support_tree_branch_diameter)
    {
        let v = scaled_coord(config.float("tree_support_tip_diameter"));
        let hi = this.support_tree_branch_diameter;
        this.support_tree_tip_diameter = if v < 0 {
            0
        } else if hi < v {
            hi
        } else {
            v
        };
    }
    // Snapmaker: Load support transition configuration
    // this->transition_config = SupportTransitionConfig::from_config(config); the organic support does not read it.
    Ok(this)
}

/// TreeSupportCommon.hpp:278-362 `explicit TreeSupportSettings(const TreeSupportMeshGroupSettings& mesh_group_settings,
/// const SlicingParameters &slicing_params)`. The member initialisers are Bambu Studio's but for two: Snapmaker Orca
/// keeps no `angle`/`angle_slow` members (the maximum move distances read the mesh group's angles, which is the same
/// value) and sets `support_pattern(mesh_group_settings.support_pattern)`, which is `config.support_base_pattern`.
pub fn tree_support_settings(
    mesh_group_settings: &TreeSupportMeshGroupSettings,
    slicing_params: &SlicingParams,
    support_base_pattern: i32,
) -> TreeSupportSettings {
    let mut this = TreeSupportSettings::new(mesh_group_settings, slicing_params);
    this.support_pattern = support_base_pattern;
    this
}
