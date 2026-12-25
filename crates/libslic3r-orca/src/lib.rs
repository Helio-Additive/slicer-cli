//! Only what OrcaSlicer's `libslic3r` does differently from Bambu Studio's and Snapmaker Orca's.
//! What the three share is the `libslic3r` crate; this one answers its [`Engine`] trait from
//! OrcaSlicer's source at the pin (`references/OrcaSlicer`). See README.md.
//!
//! Not a slicer yet: the identity, the unit of a coordinate, the option table and the static
//! configuration classes are what is ported. With this engine installed the shared code does what
//! Bambu Studio does everywhere else, so `slicer_cli-rust --engine orca` refuses to slice.

pub mod config;
pub mod libslic3r;
pub mod libslic3r_version;
pub mod model;
pub mod print_config;

use ::libslic3r::config::{CfgResult, ConfigDef, ConfigOption, ConfigOptionDef};
use ::libslic3r::engine::{AlreadyInstalled, Engine, OptionOf};
use ::libslic3r::print_config::config_def::{DynamicPrintConfig, PrintConfigDef, StaticPrintConfigClass};
use std::collections::BTreeMap;

/// What the shared code asked and OrcaSlicer's source has not been ported for. `slicer_cli-rust` refuses
/// `--engine orca` before it gets here; a run forced with `UNFINISHED_ENGINE=1` stops, rather than going on
/// as another engine would.
fn not_ported(what: &str) -> ! {
    panic!("libslic3r-orca: OrcaSlicer's {what} is not ported yet")
}

/// OrcaSlicer's answers to what the shared code asks its engine.
pub struct OrcaSlicer;

impl Engine for OrcaSlicer {
    fn slic3r_app_name(&self) -> &'static str {
        libslic3r_version::SLIC3R_APP_NAME
    }

    fn slic3r_app_key(&self) -> &'static str {
        libslic3r_version::SLIC3R_APP_KEY
    }

    fn slic3r_version(&self) -> &'static str {
        libslic3r_version::SLIC3R_VERSION
    }

    fn app_version(&self) -> &'static str {
        libslic3r_version::SOFTFEVER_VERSION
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

    fn coord_t_is_int32(&self) -> bool {
        // libslic3r.h:48 `using coord_t = int64_t;`
        false
    }

    fn voronoi_issues_of_parabolic_edges_and_planarity(&self) -> bool {
        // Voronoi.cpp:165-181, 227-241
        true
    }

    fn voronoi_copy_to_local_sets_modified(&self) -> bool {
        // Voronoi.cpp:157-158
        true
    }

    fn edge_grid_clamps_line_to_grid(&self) -> bool {
        // EdgeGrid.hpp:184-203: the end points as they are
        false
    }

    fn lightning_intersection_start_carries_over(&self, _realign_depth: i32) -> bool {
        not_ported("Fill/Lightning/TreeNode.cpp:175, the start of the uninitialised intersection_pt in the OrcaSlicer build")
    }

    fn tree_support_mesh_group_settings(
        &self,
        _print_object: &::libslic3r::print::faithful::PrintObject,
        _print: &::libslic3r::print::faithful::Print,
    ) -> ::libslic3r::flow::FlowResult<::libslic3r::support::tree_support_common::TreeSupportMeshGroupSettings> {
        not_ported("Support/TreeSupportCommon.hpp, TreeSupportMeshGroupSettings(const PrintObject&)")
    }

    fn tree_support_polygons_strictly_simple(&self) -> bool {
        not_ported("Support/TreeSupportCommon.hpp, polygons_strictly_simple")
    }

    fn tree_model_volumes_adds_machine_borders(&self) -> bool {
        not_ported("Support/TreeModelVolumes.cpp, the constructor")
    }

    fn tree_support_increase_bp_foot(
        &self,
        _config: &::libslic3r::support::tree_support_common::TreeSupportSettings,
        _layer_idx: ::libslic3r::support::tree_support_common::LayerIndex,
        _current_elem: &mut ::libslic3r::support::tree_support_3d::SupportElementState,
        _radius: &mut ::libslic3r::Coord,
        _valid_with_radius: &dyn Fn(::libslic3r::Coord, &::libslic3r::support::tree_support_3d::SupportElementState, ::libslic3r::Coord) -> bool,
    ) {
        not_ported("Support/TreeSupport3D.cpp increase_single_area()")
    }

    #[allow(clippy::too_many_arguments)]
    fn tree_support_bp_foot_extra_speed(
        &self,
        _volumes: &::libslic3r::support::tree_model_volumes::TreeModelVolumes,
        _config: &::libslic3r::support::tree_support_common::TreeSupportSettings,
        _layer_idx: ::libslic3r::support::tree_support_common::LayerIndex,
        _elem: &::libslic3r::support::tree_support_3d::SupportElementState,
        _parent: &::libslic3r::support::tree_support_3d::SupportElementState,
        _ceiled_parent_radius: ::libslic3r::Coord,
        _extra_speed: &mut ::libslic3r::Coord,
        _extra_slow_speed: &mut ::libslic3r::Coord,
    ) {
        not_ported("Support/TreeSupport3D.cpp increase_areas_one_layer()")
    }

    fn tree_support_merge_reach(
        &self,
        _config: &::libslic3r::support::tree_support_common::TreeSupportSettings,
        _bigger_radius: ::libslic3r::Coord,
        _real_radius_delta: ::libslic3r::Coord,
    ) -> ::libslic3r::Coord {
        not_ported("Support/TreeSupport3D.cpp merge_influence_areas_two_elements()")
    }

    fn triangle_mesh_slicer_removes_short_backtracks(&self) -> bool {
        not_ported("TriangleMeshSlicer.cpp make_expolygons()")
    }

    /// Point.hpp:187.
    fn point_rounds_half_away(&self) -> bool {
        true
    }

    /// The Eigen of the system; there is none in deps_src.
    fn eigen_3_3(&self) -> bool {
        false
    }

    /// deps_src/clipper2.
    fn clipper_lib(&self) -> ::libslic3r::engine::ClipperLib {
        ::libslic3r::engine::ClipperLib::Clipper2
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
        print_config::set_static_default(opt, def)
    }

    fn get_abs_value(&self, option: &OptionOf<'_>, def: Option<&'static ConfigDef>, opt_key: &str) -> CfgResult<f64> {
        config::get_abs_value(option, def, opt_key)
    }

    fn handle_legacy(&self, opt_key: &mut String, value: &mut String) {
        let _ = (opt_key, value);
        not_ported("PrintConfig.cpp PrintConfigDef::handle_legacy()")
    }

    fn handle_legacy_composite(&self, config: &mut DynamicPrintConfig) -> CfgResult<()> {
        let _ = config;
        not_ported("PrintConfig.cpp:10046 PrintConfigDef::handle_legacy_composite()")
    }

    fn load_from_json_array(&self, optdef: Option<&ConfigOptionDef>, values: &[::libslic3r::config::JsonValue]) -> ::libslic3r::config::JsonArray {
        let _ = (optdef, values);
        not_ported("Config.cpp ConfigBase::load_from_json()")
    }

    fn load_from_json_key(&self, key: &str) -> ::libslic3r::config::JsonKey {
        let _ = key;
        not_ported("Config.cpp ConfigBase::load_from_json()")
    }

    /// OrcaSlicer has the spelling that cli_snapmaker.cpp converts from.
    fn convert_flow_type_spelling(
        &self,
        _config: &mut ::libslic3r::print_config::config_def::DynamicPrintConfig,
        _context: &mut ::libslic3r::config::ConfigSubstitutionContext,
    ) -> Vec<::libslic3r::engine::FlowTypeConversion> {
        Vec::new()
    }

    fn config_base_converts_fan_settings(&self) -> bool {
        not_ported("Config.cpp ConfigBase::load_from_json()")
    }

    fn front_end_names(&self) -> ::libslic3r::engine::FrontEndNames {
        ::libslic3r::engine::FrontEndNames { app: "OrcaSlicer", engine: "orcaslicer" }
    }

    fn plate_times(&self, _stat: &::libslic3r::gcode::g_code_processor::PrintEstimatedStatistics) -> ::libslic3r::app_slice::plate_report::PlateTimes {
        not_ported("cli_plate_report.cpp record_plate_statistics()")
    }

    fn slicing_status_percents(&self) -> &'static [usize] {
        not_ported("PrintObjectSlice.cpp PrintObject::slice()")
    }

    fn with_spacing_exception(&self) -> (&'static str, &'static str) {
        // Flow.cpp:166-167
        (
            ::libslic3r::app_slice::ExportSlicingError::INVALID_ARGUMENT,
            "Invalid spacing supplied to Flow::with_spacing(), check your layer height and extrusion width.",
        )
    }

    fn front_end_sets_filament_defaults(&self) -> bool {
        false
    }

    fn engine_profiles_dir(&self, exe_dir: &std::path::Path) -> Option<std::path::PathBuf> {
        // cli_printer_catalog.cpp:91-102 `orca_profiles_dir`
        let places = [
            "../references/OrcaSlicer/resources/profiles",
            "../../references/OrcaSlicer/resources/profiles",
            "../resources/profiles-orca",
            "resources/profiles-orca",
        ];
        ::libslic3r::model_arrange::first_directory(exe_dir, &places)
    }

    fn engine_resources_root(&self, exe_dir: &std::path::Path) -> Option<std::path::PathBuf> {
        // cli_preset_staging.cpp:205-215
        let places = [
            "../references/OrcaSlicer/resources/info",
            "../../references/OrcaSlicer/resources/info",
            "../resources/orca/info",
            "resources/orca/info",
        ];
        ::libslic3r::model_arrange::first_directory(exe_dir, &places)?.parent().map(std::path::Path::to_path_buf)
    }

    fn desktop_bed_type(&self, _printer: &::libslic3r::desktop_presets::PickedPrinter<'_>) -> (i32, String) {
        not_ported("desktop_presets.cpp desktop_bed_type()")
    }

    fn slice_warning_sentence(&self, _key: &str, _config: &DynamicPrintConfig, _used_extruders: &[usize]) -> String {
        not_ported("cli_engine_events.cpp slice_warning_sentence()")
    }

    /// Config.hpp:937-940.
    fn config_option_floats_reads_empty_as_zero(&self) -> bool {
        true
    }

    /// Config.hpp:948-949.
    fn config_option_vector_skips_nil(&self) -> bool {
        false
    }

    /// Config.cpp:1417-1420.
    fn gcode_file_headers(&self) -> Vec<String> {
        vec!["; OrcaSlicer".to_string(), format!("; generated by {}", self.slic3r_app_name())]
    }

    /// Config.cpp:1407-1519 does not read them.
    fn gcode_file_thumbnails(&self, _lines: &[&[u8]]) -> Option<Vec<(String, String)>> {
        None
    }

    fn normalize_fdm(&self, this: &mut DynamicPrintConfig) -> CfgResult<()> {
        let _ = this;
        not_ported("PrintConfig.cpp:10350 DynamicPrintConfig::normalize_fdm()")
    }

    fn normalize_fdm_1(&self, this: &mut DynamicPrintConfig) -> CfgResult<()> {
        let _ = this;
        not_ported("PrintConfig.cpp:10428 DynamicPrintConfig::normalize_fdm_1()")
    }

    fn normalize_fdm_2(
        &self,
        this: &mut DynamicPrintConfig,
        num_objects: i32,
        used_filaments: i32,
        ori_values: Option<&mut ::libslic3r::config::DynamicConfig>,
    ) -> CfgResult<Vec<String>> {
        let _ = (this, num_objects, used_filaments, ori_values);
        not_ported("PrintConfig.cpp:10480 DynamicPrintConfig::normalize_fdm_2()")
    }

    fn set_num_extruders(&self, this: &mut DynamicPrintConfig, num_extruders: u32) -> CfgResult<()> {
        let _ = (this, num_extruders);
        not_ported("PrintConfig.cpp:10636 DynamicPrintConfig::set_num_extruders()")
    }

    fn set_num_filaments(&self, this: &mut DynamicPrintConfig, num_filaments: u32) -> CfgResult<()> {
        let _ = (this, num_filaments);
        not_ported("PrintConfig.cpp:10656 DynamicPrintConfig::set_num_filaments()")
    }

    fn validate(&self, config: &DynamicPrintConfig, under_cli: bool) -> CfgResult<BTreeMap<String, String>> {
        let _ = (config, under_cli);
        not_ported("PrintConfig.cpp:12417 validate()")
    }

    fn model_uses_scarf_seam(&self, model: &::libslic3r::model::Model, config: &::libslic3r::print_config::config_def::DynamicPrintConfig) -> bool {
        let _ = (model, config);
        not_ported("Print::apply()` (PrintApply.cpp), the part that raises `has_scarf_joint_seam`: whether an object, a part, a")
    }

    fn object_config_from_model_object(
        &self,
        default_object_config: &DynamicPrintConfig,
        object: &::libslic3r::model::ModelObject,
        num_extruders: usize,
        variant_index: &mut Vec<i32>,
    ) -> DynamicPrintConfig {
        let _ = (default_object_config, object, num_extruders, variant_index);
        not_ported("PrintObject.cpp object_config_from_model_object()")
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
        let _ = (default_or_parent_region_config, layer_range_config, volume, object, model, num_extruders, variant_index);
        not_ported("PrintObject.cpp region_config_from_model_volume()")
    }

    fn mm_paint_applies_to_parent_region(
        &self,
        layer_range: &::libslic3r::print::faithful::LayerRangeRegions,
        parent_region_id: i32,
        object: &::libslic3r::model::ModelObject,
    ) -> bool {
        // PrintApply.cpp:1216-1229: the region of every part and modifier.
        let _ = (layer_range, parent_region_id, object);
        true
    }

    fn placeholder_parser(&self, this: &mut ::libslic3r::placeholder_parser::PlaceholderParser<'_>) {
        let _ = this;
        not_ported("PlaceholderParser.cpp PlaceholderParser::PlaceholderParser()")
    }

    fn placeholder_parser_opts_equal(
        &self,
        config_old: &::libslic3r::config::DynamicConfig,
        config_new: &::libslic3r::config::DynamicConfig,
        opt_key: &str,
    ) -> CfgResult<bool> {
        let _ = (config_old, config_new, opt_key);
        not_ported("PlaceholderParser.cpp opts_equal()")
    }

    fn process_macro(
        &self,
        templ: &str,
        context: ::libslic3r::placeholder_parser::MacroContext<'_>,
    ) -> Result<String, ::libslic3r::placeholder_parser::PlaceholderParserException> {
        let _ = (templ, context);
        not_ported("PlaceholderParser.cpp process_macro()")
    }

    /// GCodeReader.cpp: `update_coordinates` does not.
    fn g_code_reader_follows_relative_xyz(&self) -> bool {
        false
    }

    /// GCodeProcessor.cpp:4297-4300: none.
    fn g_code_processor_last_z_commands(&self) -> &'static [&'static str] {
        &[]
    }

    /// Model.cpp:1724-1726.
    fn raw_indexed_triangle_set_offsets_volumes(&self) -> bool {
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
        let _ = (print_config, object_config, region_config, role, layer_height, first_layer);
        not_ported("PrintRegion.cpp PrintRegion::flow()")
    }

    fn layer_region_flow(
        &self,
        this: &::libslic3r::layer::LayerRegion,
        role: ::libslic3r::flow::FlowRole,
        layer_height: f64,
    ) -> ::libslic3r::Result<::libslic3r::flow::Flow> {
        let _ = (this, role, layer_height);
        not_ported("LayerRegion.cpp LayerRegion::flow()")
    }

    fn layer_region_bridging_flow(
        &self,
        this: &::libslic3r::layer::LayerRegion,
        role: ::libslic3r::flow::FlowRole,
        thick_bridge: bool,
        layer_height: f64,
    ) -> ::libslic3r::Result<::libslic3r::flow::Flow> {
        let _ = (this, role, thick_bridge, layer_height);
        not_ported("LayerRegion.cpp LayerRegion::bridging_flow()")
    }

    fn painted_objects_read_the_model(&self) -> bool {
        true
    }

    /// A mixed filament of OrcaSlicer is one of the filaments of the project (`filament_is_mixed`).
    fn num_total_filaments(&self, num_extruders: usize, config: &::libslic3r::print_config::config_def::DynamicPrintConfig) -> usize {
        let _ = config;
        num_extruders
    }

    fn max_filament_id_of_project(&self, project: &::libslic3r::print_config::config_def::DynamicPrintConfig) -> i32 {
        ::libslic3r::format::bbs_3mf::max_filament_id_by_settings_id(project)
    }

    fn append_mixed_component_extruders(
        &self,
        painting_extruders: &mut Vec<u32>,
        num_extruders: usize,
        config: &::libslic3r::print_config::config_def::DynamicPrintConfig,
    ) {
        let _ = (painting_extruders, num_extruders, config);
    }

    /// PrintObjectSlice.cpp:503-516
    fn overlap_carving(&self, _config: &DynamicPrintConfig) -> ::libslic3r::print_object_slice::OverlapCarving {
        ::libslic3r::print_object_slice::OverlapCarving::LastListed
    }

    fn painted_regions_of_every_filament(&self) -> bool {
        false
    }

    fn apply_mm_segmentation(&self) -> Option<fn(&mut ::libslic3r::print_object::PrintObject) -> ::libslic3r::Result<()>> {
        not_ported("PrintObjectSlice.cpp apply_mm_segmentation()")
    }

    fn apply_conical_overhang(&self) -> Option<fn(&mut ::libslic3r::print_object::PrintObject) -> ::libslic3r::Result<()>> {
        not_ported("PrintObjectSlice.cpp PrintObject::apply_conical_overhang()")
    }

    fn apply_mixed_region_surface_offsets(&self) -> Option<fn(&mut ::libslic3r::print_object::PrintObject) -> ::libslic3r::Result<()>> {
        None
    }

    fn apply_fuzzy_skin_segmentation(&self) -> Option<fn(&mut ::libslic3r::print_object::PrintObject) -> ::libslic3r::Result<()>> {
        not_ported("PrintObjectSlice.cpp apply_fuzzy_skin_segmentation()")
    }

    fn limit_region_config(&self, _config: &mut ::libslic3r::region_config::PrintRegionConfig) {
        not_ported("PrintObject.cpp region_config_from_model_volume()")
    }

    fn spread_dots_lines(&self, polygons: &::libslic3r::geometry::ExPolygon, spacing: f64) -> ::libslic3r::Result<Vec<::libslic3r::geometry::Polyline>> {
        let _ = (polygons, spacing);
        not_ported("Feature/Interlocking/VoxelUtils.cpp spreadDotsArea()")
    }

    fn make_slices_compensated(&self) -> Option<fn(&mut ::libslic3r::print_object::PrintObject, bool) -> ::libslic3r::Result<()>> {
        not_ported("PrintObjectSlice.cpp PrintObject::slice_volumes()")
    }

    fn config_before_print_apply(&self) -> Option<fn(&mut DynamicPrintConfig, &::libslic3r::engine::FrontEndJob<'_>) -> Result<(), String>> {
        not_ported("PrintApply.cpp Print::apply()")
    }

    fn front_end_filament_switcher_off(&self) -> bool {
        true
    }

    fn slices_project_from_model(&self) -> bool {
        false
    }

    fn finishes_applied_print(&self) -> bool {
        true
    }

    /// Format/bbs_3mf.cpp 4172-4188, 1980-1990, 2088-2095, 4682-4712, 4044. The version that the tag `OrcaSlicer` states
    /// (4184-4188) is not read yet.
    fn project_reader(&self) -> &'static ::libslic3r::engine::ProjectReader {
        const READER: ::libslic3r::engine::ProjectReader = ::libslic3r::engine::ProjectReader {
            applications: &["BambuStudio-", "OrcaSlicer-"],
            settings_of_every_file: true,
            other_layers_end_below_int_max: false,
            centers_text_parts: true,
            ..::libslic3r::engine::ProjectReader::BAMBU_STUDIO
        };
        &READER
    }

    /// Not ported yet: the load of src/cli_load_project_archive.cpp for this engine.
    fn load_project_settings(&self) -> Option<::libslic3r::engine::LoadProjectSettings> {
        None
    }

    fn front_end_unbound_gcode_placeholders(&self) -> &'static [(&'static str, &'static str)] {
        &[]
    }

    fn support_need_check(&self) -> Option<::libslic3r::support::support_need::SupportNeedCheck> {
        not_ported("PrintObject.cpp PrintObject::is_support_necessary()")
    }

    fn check_applied_plate(&self) -> Option<fn(&::libslic3r::app_slice::plate_checks::AppliedPlate<'_>) -> Result<(), ::libslic3r::app_slice::plate_checks::PlateRefusal>> {
        not_ported("cli_plate_print.cpp slice_plate() after Print::apply()")
    }

    fn model_default_filament(&self) -> i32 {
        1
    }

    /// bbs_3mf.cpp `_load_model_from_file`: only an `extruder` of 0, or above the number of filaments, is the default.
    fn front_end_takes_filament_one_as_default(&self) -> bool {
        false
    }

    fn front_end_maps_filaments_to_nozzles(&self) -> bool {
        false
    }

    fn filament_has_extruder_variants(&self) -> bool {
        true
    }

    fn filament_slots_can_be_mixed(&self) -> bool {
        true
    }

    fn filaments_select_nozzle_diameter(&self) -> bool {
        false
    }

    fn front_end_disables_unused_prime_tower(&self) -> bool {
        not_ported("cli_plate_settings.cpp disable_unused_prime_tower()")
    }

    fn front_end_states_filament_volume_in_cm3(&self) -> bool {
        false
    }

    fn front_end_puts_towers_inside_plate(&self) -> bool {
        false
    }

    /// BuildVolume.hpp:62 at f92a7c0: the constructor takes the extruders' areas and heights.
    fn front_end_checks_extruder_areas(&self) -> bool {
        true
    }

    fn volume_print_state(
        &self,
        vol: &::libslic3r::model::ModelVolume,
        matrix: &::libslic3r::geometry::geometry::Transform3d,
        build_volume: &::libslic3r::build_volume::BuildVolume,
    ) -> ::libslic3r::build_volume::ObjectState {
        model::volume_print_state(vol, matrix, build_volume)
    }

    fn layer_make_perimeters(&self, this: &mut ::libslic3r::layer::Layer, object_layers: Option<&[::libslic3r::layer::Layer]>) -> ::libslic3r::Result<()> {
        not_ported("Layer.cpp Layer::make_perimeters()")
    }

    fn make_perimeters_reads_object_layers(&self, config: &::libslic3r::print_config::PrintObjectConfig) -> bool {
        false
    }

    fn beading_strategy_optimal_width(&self, preferred_bead_width_outer: ::libslic3r::Coord, preferred_bead_width_inner: ::libslic3r::Coord, max_bead_count: ::libslic3r::Coord) -> ::libslic3r::Coord {
        if max_bead_count <= 2 { preferred_bead_width_outer } else { preferred_bead_width_inner }
    }

    fn extrusion_line_simplify(&self, this: &mut ::libslic3r::arachne::utils::extrusion_line::ExtrusionLine, smallest_line_segment_squared: ::libslic3r::Coord, allowed_error_distance_squared: ::libslic3r::Coord, maximum_extrusion_area_deviation: ::libslic3r::Coord) {
        let _ = (this, smallest_line_segment_squared, allowed_error_distance_squared, maximum_extrusion_area_deviation);
        not_ported("ExtrusionLine.cpp simplify()")
    }

    fn print_object_prepare_infill(&self, this: &mut ::libslic3r::print_object::PrintObject) -> ::libslic3r::Result<()> {
        let _ = this;
        not_ported("PrintObject.cpp prepare_infill()")
    }

    fn print_object_infill(&self, this: &mut ::libslic3r::print_object::PrintObject) -> ::libslic3r::Result<()> {
        let _ = this;
        not_ported("PrintObject.cpp infill()")
    }

    fn print_object_ironing(&self, this: &mut ::libslic3r::print_object::PrintObject) -> ::libslic3r::Result<()> {
        let _ = this;
        not_ported("PrintObject.cpp ironing()")
    }

    fn print_validate(
        &self,
        this: &::libslic3r::print::Print,
        warnings: Option<&mut Vec<::libslic3r::print_base::StringObjectException>>,
    ) -> ::libslic3r::print_base::StringObjectException {
        let _ = (this, warnings);
        not_ported("Print.cpp Print::validate()")
    }

    fn print_by_object_collisions(
        &self,
        model: &::libslic3r::model::Model,
        config: &::libslic3r::print_config::config_def::DynamicPrintConfig,
        several_objects: bool,
    ) -> (Vec<::libslic3r::geometry::Polygon>, Vec<(::libslic3r::geometry::Polygon, f32)>) {
        let _ = (model, config, several_objects);
        not_ported("Print.cpp Print::sequential_print_clearance_valid()")
    }

    fn print_extruders(&self, print: &::libslic3r::print::faithful::Print, conside_custom_gcode: bool) -> Vec<u32> {
        let _ = (print, conside_custom_gcode);
        not_ported("Print.cpp Print::extruders()")
    }

    fn print_estimate_curled_extrusions(&self, this: &mut ::libslic3r::print::Print) -> ::libslic3r::Result<()> {
        let _ = this;
        not_ported("PrintObject.cpp PrintObject::estimate_curled_extrusions()")
    }

    fn print_process_wipe_tower(&self, this: &mut ::libslic3r::print::Print) -> ::libslic3r::Result<()> {
        let _ = this;
        not_ported("Print.cpp process() psWipeTower")
    }

    fn print_process_skirt_brim(&self, this: &mut ::libslic3r::print::Print) -> ::libslic3r::Result<()> {
        let _ = this;
        not_ported("Print.cpp process() psSkirtBrim")
    }

    fn print_object_has_brim(&self, config: &DynamicPrintConfig, object: &::libslic3r::model::ModelObject) -> bool {
        let _ = (config, object);
        not_ported("Print.hpp PrintObject::has_brim()")
    }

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
        let _ = (print, islands_area, brim_map, support_brim_map, obj_print_vec, print_extruders, extruder_params, print_speed_map);
        not_ported("Brim.cpp make_brim()")
    }

    fn improve_ordering_by_two_exchanges_with_segment_flipping(&self, polylines: &mut ::libslic3r::geometry::Polylines, out: ::libslic3r::geometry::Polylines) {
        let _ = (polylines, out);
        not_ported("ShortestPath.cpp improve_ordering_by_two_exchanges_with_segment_flipping()")
    }

    fn extrusion_entity_has_endpoints(&self, entity: &::libslic3r::extrusion_entity::ExtrusionEntityType) -> bool {
        let _ = entity;
        not_ported("ShortestPath.cpp extrusion_entity_has_endpoints()")
    }

    fn slicing_parameters_create_from_config(
        &self,
        print_config: &::libslic3r::print_config::config_def::DynamicPrintConfig,
        object_config: &::libslic3r::print_config::config_def::DynamicPrintConfig,
        object_height: f64,
        object_extruders: &[u32],
        layer_grid_subdivision: i32,
        layer_grid_multiplier: i32,
        single_diameter_layering_nozzle: f64,
        object_shrinkage_compensation: &::libslic3r::geometry::geometry::Vec3d,
    ) -> ::libslic3r::slicing::SlicingParams {
        let _ = (print_config, object_config, object_height, object_extruders, layer_grid_subdivision, layer_grid_multiplier, single_diameter_layering_nozzle, object_shrinkage_compensation);
        not_ported("Slicing.cpp SlicingParameters::create_from_config()")
    }

    fn filaments_compensate_shrinkage(&self, full_config: &::libslic3r::print_config::config_def::DynamicPrintConfig) -> bool {
        let _ = full_config;
        not_ported("Print.cpp Print::shrinkage_compensation()")
    }

    fn print_shrinkage_compensation(&self, print: &::libslic3r::print::faithful::Print) -> ::libslic3r::geometry::geometry::Vec3d {
        let _ = print;
        not_ported("Print.cpp Print::shrinkage_compensation()")
    }

    fn layer_height_profile_from_ranges(&self, slicing_params: &::libslic3r::slicing::SlicingParams, layer_config_ranges: &::libslic3r::model::TLayerConfigRanges) -> Vec<f64> {
        let _ = (slicing_params, layer_config_ranges);
        not_ported("Slicing.cpp layer_height_profile_from_ranges()")
    }

    fn generate_object_layers(&self, slicing_params: &::libslic3r::slicing::SlicingParams, layer_height_profile: &[f64], is_precise_z_height: bool) -> Vec<f64> {
        let _ = (slicing_params, layer_height_profile, is_precise_z_height);
        not_ported("Slicing.cpp generate_object_layers()")
    }

    fn update_layer_height_profile(
        &self,
        model_object: &::libslic3r::model::ModelObject,
        slicing_parameters: &::libslic3r::slicing::SlicingParams,
        layer_height_profile: &mut Vec<f64>,
        out_nozzle_range_reset: &mut bool,
        print_object: Option<(&::libslic3r::print::faithful::Print, &::libslic3r::print::faithful::PrintObject)>,
    ) -> bool {
        let _ = (model_object, slicing_parameters, layer_height_profile, out_nozzle_range_reset, print_object);
        not_ported("PrintObject.cpp update_layer_height_profile()")
    }

    fn filaments_may_change_layer_heights(&self, config: &::libslic3r::print_config::config_def::DynamicPrintConfig) -> bool {
        let _ = config;
        false
    }

    fn print_object_generate_support_material(
        &self,
        this: &mut ::libslic3r::print::faithful::PrintObject,
        idx: usize,
        print: &::libslic3r::print::faithful::Print,
        fill_factory: &dyn ::libslic3r::support::support_common::SupportFillFactory,
    ) -> ::libslic3r::Result<()> {
        let _ = (this, idx, print, fill_factory);
        not_ported("PrintObject.cpp _generate_support_material()")
    }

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
        let _ = (this, object, support_layers, gap_extra_above, gap_extra_below, gap_xy, layer_storage);
        not_ported("SupportMaterial.cpp trim_support_layers_by_object()")
    }

    fn support_layer_live_islands(&self, support_layer: &::libslic3r::print::faithful::SupportLayer) -> ::libslic3r::geometry::ExPolygons {
        let _ = support_layer;
        not_ported("GCode.cpp needs_retraction() of a support layer")
    }

    fn detect_overhangs_for_lift_registers_supports(&self) -> bool {
        // PrintObject.cpp:930-960: the overhangs of the object layers alone; no support layer is added.
        false
    }

    fn lightning_distance_field_overhang_areas(&self, current_overhang: &[::libslic3r::geometry::Polygon], cell_size: ::libslic3r::Coord) -> ::libslic3r::geometry::ExPolygons {
        let _ = (current_overhang, cell_size);
        not_ported("Fill/Lightning/DistanceField.cpp:60, offset2_ex(union_ex(current_overhang)) with Clipper")
    }

    fn export_gcode(&self, print: &::libslic3r::print::Print, output_path: &std::path::Path) -> ::libslic3r::Result<()> {
        let _ = (print, output_path);
        not_ported("Print.cpp export_gcode()")
    }

    fn keeps_own_options(&self) -> bool {
        true
    }

    fn shared_settings(&self, config: &::libslic3r::print_config::config_def::DynamicPrintConfig) -> Vec<(&'static str, String)> {
        let _ = (config);
        not_ported("The fields of those three structs for which the engine has the option in another form, or under another name: the")
    }

    /// This crate follows OrcaSlicer from before those changes of Bambu Studio: none is in.
    fn pin_7aff212(&self, gate: &'static str) -> bool {
        let _ = gate;
        false
    }
}

/// The value a program installs.
pub static ENGINE: OrcaSlicer = OrcaSlicer;

/// Makes this process slice as OrcaSlicer. A program calls it once, before it uses `libslic3r`.
pub fn install() -> Result<(), AlreadyInstalled> {
    ::libslic3r::engine::install(&ENGINE)
}
