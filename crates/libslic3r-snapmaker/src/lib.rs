//! Only what Snapmaker Orca's `libslic3r` does differently from Bambu Studio's and OrcaSlicer's.
//! What the three share is the `libslic3r` crate; this one answers its [`Engine`] trait from
//! Snapmaker Orca's source at the pin (`references/SnapmakerOrca`). See README.md.
//!
//! Not a slicer yet: the identity, the unit of a coordinate, the option table and the static
//! configuration classes are what is ported. With this engine installed the shared code does what
//! Bambu Studio does everywhere else, so `slicer_cli-rust --engine snapmaker` refuses to slice.

pub mod aabb_tree_lines;
pub mod brim;
pub mod c_str;
pub mod clipper_utils;
pub mod config;
pub mod config_access;
pub mod extruder;
pub mod extrusion_entity;
pub mod extrusion_line;
pub mod fill;
pub mod fill_3d_honeycomb;
pub mod fill_adaptive;
pub mod fill_base;
pub mod fill_concentric;
pub mod fill_concentric_internal;
pub mod fill_cross_hatch;
pub mod fill_gyroid;
pub mod fill_honeycomb;
pub mod fill_lightning;
pub mod fill_line;
pub mod fill_plane_path;
pub mod fill_rectilinear;
pub mod fill_tpms_d;
pub mod fill_tpms_fk;
pub mod flow;
pub mod front_end;
pub mod fuzzy_skin;
pub mod g_code;
pub mod g_code_writer;
pub mod gcode;
pub mod infill_pattern;
pub mod layer;
pub mod layer_region;
pub mod layer_region_surfaces;
pub mod libslic3r;
pub mod libslic3r_version;
pub mod line_split;
pub mod model;
pub mod perimeter_generator;
pub mod perimeter_generator_arachne;
pub mod perimeter_generator_extra;
pub mod placeholder_parser;
pub mod print;
pub mod print_apply;
pub mod print_config;
pub mod print_object;
pub mod print_object_bridge_over_infill;
pub mod print_object_slice;
pub mod print_region;
pub mod region_expansion;
pub mod shared_settings;
pub mod shortest_path;
pub mod slicing;
pub mod support;
pub mod variable_width;

use ::libslic3r::config::{CfgResult, ConfigDef, ConfigOption, ConfigOptionDef};
use ::libslic3r::engine::{AlreadyInstalled, Engine, OptionOf};
use ::libslic3r::print_config::config_def::{self, DynamicPrintConfig, PrintConfigDef, StaticPrintConfigClass};
use std::collections::BTreeMap;

/// Snapmaker Orca's answers to what the shared code asks its engine.
pub struct SnapmakerOrca;

impl Engine for SnapmakerOrca {
    fn slic3r_app_name(&self) -> &'static str {
        libslic3r_version::SLIC3R_APP_NAME
    }

    fn slic3r_app_key(&self) -> &'static str {
        libslic3r_version::SLIC3R_APP_KEY
    }

    fn slic3r_version(&self) -> &'static str {
        libslic3r_version::SLIC3R_VERSION
    }

    fn slic3r_app_full_name(&self) -> &'static str {
        libslic3r_version::SLIC3R_APP_FULL_NAME
    }

    fn gcodeviewer_app_name(&self) -> &'static str {
        libslic3r_version::GCODEVIEWER_APP_NAME
    }

    fn gcodeviewer_app_key(&self) -> &'static str {
        libslic3r_version::GCODEVIEWER_APP_KEY
    }

    fn scaling_factor(&self) -> f64 {
        libslic3r::SCALING_FACTOR
    }

    /// Point.hpp:186.
    fn point_rounds_half_away(&self) -> bool {
        true
    }

    /// deps_src/eigen, 3.3.7.
    fn eigen_3_3(&self) -> bool {
        true
    }

    /// deps_src/clipper/clipper.cpp:4.
    fn clipper_lib(&self) -> ::libslic3r::engine::ClipperLib {
        ::libslic3r::engine::ClipperLib::V6_4_2
    }

    fn print_config_def(&self, def: &mut PrintConfigDef) {
        print_config::print_config_def(def)
    }

    fn static_print_config_classes(&self) -> &'static [StaticPrintConfigClass] {
        print_config::classes::STATIC_PRINT_CONFIG_CLASSES
    }

    fn new_static_member(&self, cls: &str) -> Option<Box<dyn ConfigOption>> {
        print_config::classes::new_static_member(cls)
    }

    fn set_static_default(&self, opt: &mut dyn ConfigOption, def: &ConfigOptionDef) {
        config_def::set_static_default(opt, def)
    }

    fn get_abs_value(&self, option: &OptionOf<'_>, def: Option<&'static ConfigDef>, opt_key: &str) -> CfgResult<f64> {
        config::get_abs_value(option, def, opt_key)
    }

    fn handle_legacy(&self, opt_key: &mut String, value: &mut String) {
        print_config::handle_legacy(opt_key, value)
    }

    fn handle_legacy_composite(&self, config: &mut DynamicPrintConfig) -> CfgResult<()> {
        print_config::handle_legacy_composite(config)
    }

    fn load_from_json_array(&self, optdef: Option<&ConfigOptionDef>, values: &[::libslic3r::config::JsonValue]) -> ::libslic3r::config::JsonArray {
        config::load_from_json_array(optdef, values)
    }

    fn load_from_json_key(&self, key: &str) -> ::libslic3r::config::JsonKey {
        config::load_from_json_key(key)
    }

    /// Config.cpp:786-803 and 972-1003 do not.
    fn config_base_converts_fan_settings(&self) -> bool {
        false
    }

    /// Config.hpp:662-665.
    fn config_option_floats_reads_empty_as_zero(&self) -> bool {
        true
    }

    /// Config.hpp:674-677.
    fn config_option_vector_skips_nil(&self) -> bool {
        true
    }

    fn gcode_file_headers(&self) -> Vec<String> {
        config::gcode_file_headers()
    }

    fn gcode_file_thumbnails(&self, lines: &[&[u8]]) -> Option<Vec<(String, String)>> {
        Some(config::gcode_file_thumbnails(lines))
    }

    fn normalize_fdm(&self, this: &mut DynamicPrintConfig) -> CfgResult<()> {
        print_config::normalize_fdm(this, 0)
    }

    fn normalize_fdm_1(&self, this: &mut DynamicPrintConfig) -> CfgResult<()> {
        print_config::normalize_fdm_1(this)
    }

    fn normalize_fdm_2(
        &self,
        this: &mut DynamicPrintConfig,
        num_objects: i32,
        used_filaments: i32,
        ori_values: Option<&mut ::libslic3r::config::DynamicConfig>,
    ) -> CfgResult<Vec<String>> {
        let _ = ori_values;
        print_config::normalize_fdm_2(this, num_objects, used_filaments)
    }

    fn set_num_extruders(&self, this: &mut DynamicPrintConfig, num_extruders: u32) -> CfgResult<()> {
        print_config::set_num_extruders(this, num_extruders)
    }

    fn set_num_filaments(&self, this: &mut DynamicPrintConfig, num_filaments: u32) -> CfgResult<()> {
        print_config::set_num_filaments(this, num_filaments)
    }

    fn validate(&self, config: &DynamicPrintConfig, under_cli: bool) -> CfgResult<BTreeMap<String, String>> {
        print_config::validate_dynamic_print_config(config, under_cli)
    }

    fn model_uses_scarf_seam(&self, model: &::libslic3r::model::Model, config: &::libslic3r::print_config::config_def::DynamicPrintConfig) -> bool {
        print_apply::model_uses_scarf_seam(model, config)
    }

    fn object_config_from_model_object(
        &self,
        default_object_config: &DynamicPrintConfig,
        object: &::libslic3r::model::ModelObject,
        num_extruders: usize,
        variant_index: &mut Vec<i32>,
    ) -> DynamicPrintConfig {
        let _ = variant_index;
        print_apply::object_config_from_model_object(default_object_config, object, num_extruders)
    }

    fn region_config_from_model_volume(
        &self,
        default_or_parent_region_config: &DynamicPrintConfig,
        layer_range_config: Option<&DynamicPrintConfig>,
        volume: &::libslic3r::model::ModelVolume,
        object: &::libslic3r::model::ModelObject,
        model: Option<&::libslic3r::model::Model>,
        num_extruders: usize,
        variant_index: &mut Vec<i32>,
    ) -> DynamicPrintConfig {
        let _ = variant_index;
        print_apply::region_config_from_model_volume(default_or_parent_region_config, layer_range_config, volume, object, model, num_extruders)
    }

    fn mm_paint_applies_to_parent_region(
        &self,
        layer_range: &::libslic3r::print::faithful::LayerRangeRegions,
        parent_region_id: i32,
        object: &::libslic3r::model::ModelObject,
    ) -> bool {
        print_apply::mm_paint_applies_to_parent_region(layer_range, parent_region_id, object)
    }

    fn placeholder_parser(&self, this: &mut ::libslic3r::placeholder_parser::PlaceholderParser<'_>) {
        placeholder_parser::placeholder_parser(this)
    }

    fn placeholder_parser_opts_equal(
        &self,
        config_old: &::libslic3r::config::DynamicConfig,
        config_new: &::libslic3r::config::DynamicConfig,
        opt_key: &str,
    ) -> CfgResult<bool> {
        placeholder_parser::opts_equal(config_old, config_new, opt_key)
    }

    fn process_macro(
        &self,
        templ: &str,
        context: ::libslic3r::placeholder_parser::MacroContext<'_>,
    ) -> Result<String, ::libslic3r::placeholder_parser::PlaceholderParserException> {
        placeholder_parser::process_macro(templ, context)
    }

    /// GCodeReader.cpp:115-137.
    fn g_code_reader_follows_relative_xyz(&self) -> bool {
        true
    }

    fn print_region_flow(
        &self,
        print_config: &::libslic3r::print_config::PrintConfig,
        object_config: &::libslic3r::print_config::PrintObjectConfig,
        region_config: &::libslic3r::region_config::PrintRegionConfig,
        role: ::libslic3r::flow::FlowRole,
        layer_height: f64,
        first_layer: bool,
    ) -> Result<::libslic3r::flow::Flow, String> {
        print_region::flow(print_config, object_config, region_config, role, layer_height, first_layer)
    }

    fn layer_region_bridging_flow(
        &self,
        this: &::libslic3r::layer::LayerRegion,
        role: ::libslic3r::flow::FlowRole,
        thick_bridge: bool,
        layer_height: f64,
    ) -> ::libslic3r::Result<::libslic3r::flow::Flow> {
        layer_region::bridging_flow(this, role, thick_bridge, layer_height)
    }

    fn make_slices_compensated(&self) -> Option<fn(&mut ::libslic3r::print_object::PrintObject, bool) -> ::libslic3r::Result<()>> {
        Some(print_object_slice::make_slices_compensated)
    }

    fn config_before_print_apply(&self) -> Option<fn(&mut DynamicPrintConfig, &::libslic3r::engine::FrontEndJob<'_>) -> Result<(), String>> {
        Some(front_end::config_before_print_apply)
    }

    fn front_end_disables_unused_prime_tower(&self) -> bool {
        false
    }

    fn layer_make_perimeters(&self, this: &mut ::libslic3r::layer::Layer, object_layers: Option<&[::libslic3r::layer::Layer]>) -> ::libslic3r::Result<()> {
        layer::make_perimeters(this, object_layers)
    }

    fn make_perimeters_reads_object_layers(&self, config: &::libslic3r::print_config::PrintObjectConfig) -> bool {
        layer::reads_object_layers(config.engine_options.get())
    }

    /// BeadingStrategyFactory.cpp:33-35: handles a special case when there is just one external perimeter. Because big
    /// differences in bead width for inner and other perimeters cause issues with current beading strategies.
    fn beading_strategy_optimal_width(&self, preferred_bead_width_outer: ::libslic3r::Coord, preferred_bead_width_inner: ::libslic3r::Coord, max_bead_count: ::libslic3r::Coord) -> ::libslic3r::Coord {
        if max_bead_count <= 2 { preferred_bead_width_outer } else { preferred_bead_width_inner }
    }

    /// ExtrusionLine.cpp:43-211.
    fn extrusion_line_simplify(&self, this: &mut ::libslic3r::arachne::utils::extrusion_line::ExtrusionLine, smallest_line_segment_squared: ::libslic3r::Coord, allowed_error_distance_squared: ::libslic3r::Coord, maximum_extrusion_area_deviation: ::libslic3r::Coord) {
        extrusion_line::simplify(this, smallest_line_segment_squared, allowed_error_distance_squared, maximum_extrusion_area_deviation)
    }

    /// PrintObject.cpp:406-543.
    fn print_object_prepare_infill(&self, this: &mut ::libslic3r::print_object::PrintObject) -> ::libslic3r::Result<()> {
        print_object::prepare_infill(this)
    }

    /// PrintObject.cpp:545-572.
    fn print_object_infill(&self, this: &mut ::libslic3r::print_object::PrintObject) -> ::libslic3r::Result<()> {
        fill::print_object_infill(this)
    }

    /// PrintObject.cpp:574-594.
    fn print_object_ironing(&self, this: &mut ::libslic3r::print_object::PrintObject) -> ::libslic3r::Result<()> {
        fill::print_object_ironing(this)
    }

    /// Brim.cpp:1707-1771.
    fn make_brim(
        &self,
        print: &mut ::libslic3r::print::faithful::Print,
        islands_area: &mut ::libslic3r::geometry::Polygons,
        brim_map: &mut std::collections::BTreeMap<::libslic3r::object_id::ObjectID, ::libslic3r::extrusion_entity_collection::ExtrusionEntityCollection>,
        support_brim_map: &mut std::collections::BTreeMap<::libslic3r::object_id::ObjectID, ::libslic3r::extrusion_entity_collection::ExtrusionEntityCollection>,
        obj_print_vec: &[(::libslic3r::object_id::ObjectID, u32)],
        print_extruders: &[u32],
        extruder_params: &std::collections::BTreeMap<usize, ::libslic3r::model::ExtruderParams>,
        print_speed_map: &::libslic3r::model::GlobalSpeedMap,
    ) -> ::libslic3r::flow::FlowResult<()> {
        brim::make_brim(print, islands_area, brim_map, support_brim_map, obj_print_vec, print_extruders, extruder_params, print_speed_map)
    }

    /// ShortestPath.cpp:1951: `polylines = out`, so the shortened order counts.
    fn improve_ordering_by_two_exchanges_with_segment_flipping(&self, polylines: &mut ::libslic3r::geometry::Polylines, out: ::libslic3r::geometry::Polylines) {
        *polylines = out;
    }

    /// ShortestPath.cpp:19-42.
    fn extrusion_entity_has_endpoints(&self, entity: &::libslic3r::extrusion_entity::ExtrusionEntityType) -> bool {
        shortest_path::extrusion_entity_has_endpoints(entity)
    }

    /// Slicing.cpp:62-181. The compensation of the filament's shrinkage (Print.cpp:3674-3688) is 1: the slice does not scale the
    /// mesh yet.
    fn slicing_parameters_create_from_config(
        &self,
        print_config: &::libslic3r::print_config::config_def::DynamicPrintConfig,
        object_config: &::libslic3r::print_config::config_def::DynamicPrintConfig,
        object_height: f64,
        object_extruders: &[u32],
        layer_grid_subdivision: i32,
        layer_grid_multiplier: i32,
        single_diameter_layering_nozzle: f64,
    ) -> ::libslic3r::slicing::SlicingParams {
        let _ = (layer_grid_subdivision, layer_grid_multiplier, single_diameter_layering_nozzle);
        slicing::create_from_config(print_config, object_config, object_height, object_extruders, [1., 1., 1.])
    }

    /// Slicing.cpp:185-260.
    fn layer_height_profile_from_ranges(&self, slicing_params: &::libslic3r::slicing::SlicingParams, layer_config_ranges: &::libslic3r::model::TLayerConfigRanges) -> Vec<f64> {
        slicing::layer_height_profile_from_ranges(slicing_params, layer_config_ranges)
    }

    /// Slicing.cpp:746-807.
    fn generate_object_layers(&self, slicing_params: &::libslic3r::slicing::SlicingParams, layer_height_profile: &[f64], is_precise_z_height: bool) -> Vec<f64> {
        slicing::generate_object_layers(slicing_params, layer_height_profile, is_precise_z_height)
    }

    /// PrintObject.cpp:3860-3968.
    fn update_layer_height_profile(
        &self,
        model_object: &::libslic3r::model::ModelObject,
        slicing_parameters: &::libslic3r::slicing::SlicingParams,
        layer_height_profile: &mut Vec<f64>,
        out_nozzle_range_reset: &mut bool,
    ) -> bool {
        let _ = out_nozzle_range_reset;
        print_object::update_layer_height_profile(model_object, slicing_parameters, layer_height_profile)
    }

    /// PrintObject.cpp:4425-4436.
    fn print_object_generate_support_material(
        &self,
        this: &mut ::libslic3r::print::faithful::PrintObject,
        idx: usize,
        print: &::libslic3r::print::faithful::Print,
        fill_factory: &dyn ::libslic3r::support::support_common::SupportFillFactory,
    ) -> ::libslic3r::Result<()> {
        support::generate_support_material(this, idx, print, fill_factory)
    }

    /// Support/SupportMaterial.cpp:2940-3041.
    fn trim_support_layers_by_object(
        &self,
        this: &::libslic3r::support::support_material::material::PrintObjectSupportMaterial<'_>,
        object: &::libslic3r::print::faithful::PrintObject,
        support_layers: &::libslic3r::support::support_layer::SupportGeneratorLayersPtr,
        gap_extra_above: f64,
        gap_extra_below: f64,
        gap_xy: f64,
        layer_storage: &mut ::libslic3r::support::support_layer::SupportGeneratorLayerStorage,
    ) {
        support::support_material::trim_support_layers_by_object(this, object, support_layers, gap_extra_above, gap_extra_below, gap_xy, layer_storage)
    }

    /// Print.cpp:2736-2779.
        fn export_gcode(&self, print: &::libslic3r::print::Print, output_path: &std::path::Path) -> ::libslic3r::Result<()> {
        print::export_gcode(print, output_path)
    }

    fn keeps_own_options(&self) -> bool {
        true
    }

    fn shared_settings(&self, config: &::libslic3r::print_config::config_def::DynamicPrintConfig) -> Vec<(&'static str, String)> {
        shared_settings::shared_settings(config)
    }
}

/// The value a program installs.
pub static ENGINE: SnapmakerOrca = SnapmakerOrca;

/// Makes this process slice as Snapmaker Orca. A program calls it once, before it uses `libslic3r`.
pub fn install() -> Result<(), AlreadyInstalled> {
    ::libslic3r::engine::install(&ENGINE)
}
