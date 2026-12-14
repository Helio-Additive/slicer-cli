//! Only what Bambu Studio's `libslic3r` does differently from OrcaSlicer's and Snapmaker Orca's.
//! What the three share is the `libslic3r` crate; this one answers its [`Engine`] trait from
//! Bambu Studio's source at the pin (`references/BambuStudio`). See README.md.

pub mod libslic3r;
pub mod libslic3r_version;

use ::libslic3r::config::{CfgResult, ConfigDef, ConfigOption, ConfigOptionDef};
use ::libslic3r::engine::{AlreadyInstalled, Engine, OptionOf};
use ::libslic3r::print_config::config_def::{self, DynamicPrintConfig, PrintConfigDef, StaticPrintConfigClass};
use std::collections::BTreeMap;

/// Bambu Studio's answers to what the shared code asks its engine.
pub struct BambuStudio;

impl Engine for BambuStudio {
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

    /// Point.hpp:179.
    fn point_rounds_half_away(&self) -> bool {
        false
    }

    /// src/clipper/clipper.cpp:4.
    fn clipper_lib(&self) -> ::libslic3r::engine::ClipperLib {
        ::libslic3r::engine::ClipperLib::V6_2_9
    }

    fn print_config_def(&self, _def: &mut PrintConfigDef) {
        // The table the shared code builds is Bambu Studio's already.
    }

    fn static_print_config_classes(&self) -> &'static [StaticPrintConfigClass] {
        config_def::STATIC_PRINT_CONFIG_CLASSES
    }

    fn new_static_member(&self, cls: &str) -> Option<Box<dyn ConfigOption>> {
        config_def::new_static_enum_member(cls)
    }

    fn set_static_default(&self, opt: &mut dyn ConfigOption, def: &ConfigOptionDef) {
        config_def::set_static_default(opt, def)
    }

    fn get_abs_value(&self, option: &OptionOf<'_>, def: Option<&'static ConfigDef>, opt_key: &str) -> CfgResult<f64> {
        ::libslic3r::config::get_abs_value(option, def, opt_key)
    }

    fn handle_legacy(&self, opt_key: &mut String, value: &mut String) {
        config_def::handle_legacy(opt_key, value)
    }

    /// Not in Bambu Studio.
    fn handle_legacy_composite(&self, _config: &mut DynamicPrintConfig) -> CfgResult<()> {
        Ok(())
    }

    fn load_from_json_array(&self, optdef: Option<&ConfigOptionDef>, values: &[::libslic3r::config::JsonValue]) -> ::libslic3r::config::JsonArray {
        ::libslic3r::config::load_from_json_array(optdef, values)
    }

    fn load_from_json_key(&self, key: &str) -> ::libslic3r::config::JsonKey {
        ::libslic3r::config::load_from_json_key(key)
    }

    /// Config.cpp:836-854, 1088-1142.
    fn config_base_converts_fan_settings(&self) -> bool {
        true
    }

    /// Config.hpp:918-939.
    fn config_option_floats_reads_empty_as_zero(&self) -> bool {
        false
    }

    /// Config.hpp:930.
    fn config_option_vector_skips_nil(&self) -> bool {
        false
    }

    /// Config.cpp:1483-1484.
    fn gcode_file_headers(&self) -> Vec<String> {
        vec![format!("; {}", self.slic3r_app_name())]
    }

    /// Config.cpp:1471-1580 does not read them.
    fn gcode_file_thumbnails(&self, _lines: &[&[u8]]) -> Option<Vec<(String, String)>> {
        None
    }

    fn normalize_fdm(&self, this: &mut DynamicPrintConfig) -> CfgResult<()> {
        this.normalize_fdm_bambu()
    }

    fn normalize_fdm_1(&self, this: &mut DynamicPrintConfig) -> CfgResult<()> {
        this.normalize_fdm_1_bambu()
    }

    fn normalize_fdm_2(
        &self,
        this: &mut DynamicPrintConfig,
        num_objects: i32,
        used_filaments: i32,
        ori_values: Option<&mut ::libslic3r::config::DynamicConfig>,
    ) -> CfgResult<Vec<String>> {
        this.normalize_fdm_2_bambu(num_objects, used_filaments, ori_values)
    }

    fn set_num_extruders(&self, this: &mut DynamicPrintConfig, num_extruders: u32) -> CfgResult<()> {
        this.set_num_extruders_bambu(num_extruders)
    }

    fn set_num_filaments(&self, this: &mut DynamicPrintConfig, num_filaments: u32) -> CfgResult<()> {
        this.set_num_filaments_bambu(num_filaments)
    }

    fn validate(&self, config: &DynamicPrintConfig, under_cli: bool) -> CfgResult<BTreeMap<String, String>> {
        config_def::validate_dynamic_print_config(config, under_cli)
    }

    fn model_uses_scarf_seam(&self, model: &::libslic3r::model::Model, config: &::libslic3r::print_config::config_def::DynamicPrintConfig) -> bool {
        ::libslic3r::print_apply::model_uses_scarf_seam(model, config)
    }

    fn object_config_from_model_object(
        &self,
        default_object_config: &DynamicPrintConfig,
        object: &::libslic3r::model::ModelObject,
        num_extruders: usize,
        variant_index: &mut Vec<i32>,
    ) -> DynamicPrintConfig {
        ::libslic3r::print_apply::object_config_from_model_object_bambu(default_object_config, object, num_extruders, variant_index)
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
        ::libslic3r::print_apply::region_config_from_model_volume_bambu(
            default_or_parent_region_config,
            layer_range_config,
            volume,
            object,
            model,
            num_extruders,
            variant_index,
        )
    }

    fn mm_paint_applies_to_parent_region(
        &self,
        layer_range: &::libslic3r::print::faithful::LayerRangeRegions,
        parent_region_id: i32,
        object: &::libslic3r::model::ModelObject,
    ) -> bool {
        // PrintApply.cpp:1128-1140: the region of every part and modifier.
        let _ = (layer_range, parent_region_id, object);
        true
    }

    fn placeholder_parser(&self, this: &mut ::libslic3r::placeholder_parser::PlaceholderParser<'_>) {
        ::libslic3r::placeholder_parser::placeholder_parser(this)
    }

    fn placeholder_parser_opts_equal(
        &self,
        config_old: &::libslic3r::config::DynamicConfig,
        config_new: &::libslic3r::config::DynamicConfig,
        opt_key: &str,
    ) -> CfgResult<bool> {
        ::libslic3r::placeholder_parser::opts_equal(config_old, config_new, opt_key)
    }

    fn process_macro(
        &self,
        templ: &str,
        context: ::libslic3r::placeholder_parser::MacroContext<'_>,
    ) -> Result<String, ::libslic3r::placeholder_parser::PlaceholderParserException> {
        ::libslic3r::placeholder_parser::process_macro(templ, context)
    }

    /// GCodeReader.cpp:110-123: it does not.
    fn g_code_reader_follows_relative_xyz(&self) -> bool {
        false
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
        ::libslic3r::print_region::print_region_flow_bambu(print_config, object_config, region_config, role, layer_height, first_layer)
    }

    fn layer_region_bridging_flow(
        &self,
        this: &::libslic3r::layer::LayerRegion,
        role: ::libslic3r::flow::FlowRole,
        thick_bridge: bool,
        layer_height: f64,
    ) -> ::libslic3r::Result<::libslic3r::flow::Flow> {
        this.bridging_flow_bambu(role, thick_bridge, layer_height)
    }

    fn make_slices_compensated(&self) -> Option<fn(&mut ::libslic3r::print_object::PrintObject, bool) -> ::libslic3r::Result<()>> {
        None
    }

    fn layer_make_perimeters(&self, this: &mut ::libslic3r::layer::Layer, object_layers: Option<&[::libslic3r::layer::Layer]>) -> ::libslic3r::Result<()> {
        this.make_perimeters_in_object_bambu(object_layers)
    }

    fn make_perimeters_reads_object_layers(&self, config: &::libslic3r::print_config::PrintObjectConfig) -> bool {
        false
    }

    fn beading_strategy_optimal_width(&self, preferred_bead_width_outer: ::libslic3r::Coord, preferred_bead_width_inner: ::libslic3r::Coord, max_bead_count: ::libslic3r::Coord) -> ::libslic3r::Coord {
        let _ = (preferred_bead_width_outer, max_bead_count);
            preferred_bead_width_inner
    }

    fn extrusion_line_simplify(&self, this: &mut ::libslic3r::arachne::utils::extrusion_line::ExtrusionLine, smallest_line_segment_squared: ::libslic3r::Coord, allowed_error_distance_squared: ::libslic3r::Coord, maximum_extrusion_area_deviation: ::libslic3r::Coord) {
        this.simplify_bambu(smallest_line_segment_squared, allowed_error_distance_squared, maximum_extrusion_area_deviation)
    }

    fn print_object_prepare_infill(&self, this: &mut ::libslic3r::print_object::PrintObject) -> ::libslic3r::Result<()> {
        this.prepare_infill_bambu()
    }

    fn export_gcode(&self, print: &::libslic3r::print::Print, output_path: &std::path::Path) -> ::libslic3r::Result<()> {
        print.export_gcode_bambu(output_path)
    }

    fn keeps_own_options(&self) -> bool {
        false
    }

    fn shared_settings(&self, config: &::libslic3r::print_config::config_def::DynamicPrintConfig) -> Vec<(&'static str, String)> {
        let _ = config;
        Vec::new()
    }
}

/// The value a program installs.
pub static ENGINE: BambuStudio = BambuStudio;

/// Makes this process slice as Bambu Studio. A program calls it once, before it uses `libslic3r`.
pub fn install() -> Result<(), AlreadyInstalled> {
    ::libslic3r::engine::install(&ENGINE)
}
