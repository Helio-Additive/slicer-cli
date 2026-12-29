//! Only what Bambu Studio's `libslic3r` does differently from OrcaSlicer's and Snapmaker Orca's.
//! What the three share is the `libslic3r` crate; this one answers its [`Engine`] trait from
//! Bambu Studio's source at the pin (`references/BambuStudio`). See README.md.

pub mod libslic3r;
pub mod cli_config_def;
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
        if ::libslic3r::pin_7aff212_gate("PIN_7AFF212_VERSION") {
            libslic3r_version::SLIC3R_VERSION
        } else {
            libslic3r_version::SLIC3R_VERSION_PIN_56A57D0
        }
    }

    fn app_version(&self) -> &'static str {
        // Bambu Studio writes SLIC3R_VERSION about itself: the one of the pin the gate PIN_7AFF212_VERSION names.
        self.slic3r_version()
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
        // libslic3r.h:40 `using coord_t = int32_t;`
        true
    }

    fn voronoi_issues_of_parabolic_edges_and_planarity(&self) -> bool {
        // Voronoi.cpp:164-168: the planarity check is commented out.
        false
    }

    fn medial_axis_closes_invalid_input(&self) -> bool {
        // MedialAxis.cpp:449-452: no second try.
        false
    }

    fn voronoi_copy_to_local_sets_modified(&self) -> bool {
        // Voronoi.cpp:356-357: at the end of the repair by rotation.
        false
    }

    fn edge_grid_clamps_line_to_grid(&self) -> bool {
        // EdgeGrid.hpp:291-366: the end points as they are
        false
    }

    /// TreeNode.cpp:156-188. The reference build keeps the visitor in registers.
    fn lightning_intersection_starts_from_the_stack(&self) -> bool {
        false
    }

    /// Support/TreeSupportCommon.hpp:30-130.
    fn tree_support_mesh_group_settings(
        &self,
        print_object: &::libslic3r::print::faithful::PrintObject,
        print: &::libslic3r::print::faithful::Print,
    ) -> ::libslic3r::flow::FlowResult<::libslic3r::support::tree_support_common::TreeSupportMeshGroupSettings> {
        ::libslic3r::support::tree_support_common::TreeSupportMeshGroupSettings::new(print_object, print)
    }

    /// Polygon.cpp:658-677 hands the decimated contour to SimplifyPolygons, which is strictly simple
    /// (clipper.hpp:558-566).
    fn tree_support_polygons_strictly_simple(&self) -> bool {
        true
    }

    /// TreeModelVolumes.cpp:68-87 and 130-133.
    fn tree_model_volumes_adds_machine_borders(&self) -> bool {
        true
    }

    /// TreeSupport3D.cpp:1668-1674: Bambu Studio leaves the plate foot to the slices
    /// (`append_organic_plate_foot_slices`), the branch does not grow here.
    fn tree_support_increase_bp_foot(
        &self,
        _config: &::libslic3r::support::tree_support_common::TreeSupportSettings,
        _layer_idx: ::libslic3r::support::tree_support_common::LayerIndex,
        _current_elem: &mut ::libslic3r::support::tree_support_3d::SupportElementState,
        _radius: &mut ::libslic3r::Coord,
        _valid_with_radius: &dyn Fn(::libslic3r::Coord, &::libslic3r::support::tree_support_3d::SupportElementState, ::libslic3r::Coord) -> bool,
    ) {
    }

    /// TreeSupport3D.cpp:1791-1820: no growth towards `bp_radius` is added to the speeds.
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
    }

    /// TreeSupport3D.cpp:2083-2108.
    fn tree_support_merge_reach(
        &self,
        config: &::libslic3r::support::tree_support_common::TreeSupportSettings,
        bigger_radius: ::libslic3r::Coord,
        real_radius_delta: ::libslic3r::Coord,
    ) -> ::libslic3r::Coord {
        ::libslic3r::support::tree_support_3d::merge_reach(config, bigger_radius, real_radius_delta)
    }

    /// TriangleMeshSlicer.cpp:1933-1934.
    fn triangle_mesh_slicer_removes_short_backtracks(&self) -> bool {
        true
    }

    fn triangle_mesh_slicer_coplanar_edges(&self) -> Option<::libslic3r::engine::CoplanarEdges> {
        None
    }

    fn triangle_mesh_slicer_sorts_lines(&self) -> bool {
        false
    }

    /// Point.hpp:179.
    fn point_rounds_half_away(&self) -> bool {
        false
    }

    /// The Eigen of the system (docs/building.md), not src/eigen.
    fn eigen_3_3(&self) -> bool {
        false
    }

    /// src/clipper/clipper.cpp:4.
    fn clipper_lib(&self) -> ::libslic3r::engine::ClipperLib {
        ::libslic3r::engine::ClipperLib::V6_2_9
    }

    fn clipper_utils(&self) -> Option<&'static dyn ::libslic3r::clipper_utils::cpp::Clipper2Utils> {
        None
    }

    fn config_option_bool_reads_first_of_list(&self) -> bool {
        false
    }

    fn config_option_points_refuse_volumes(&self) -> bool {
        false
    }

    fn cli_config_defs(&self) -> ::libslic3r::cli_config_def::CliConfigDefs {
        cli_config_def::cli_config_defs()
    }

    fn print_config_def(&self, _def: &mut PrintConfigDef) {
        // The table the shared code builds is Bambu Studio's already.
    }

    fn static_print_config_classes(&self) -> &'static [StaticPrintConfigClass] {
        if ::libslic3r::pin_7aff212_gate("PIN_7AFF212_CONFIG") {
            config_def::static_print_config_classes_pin_7aff212()
        } else {
            config_def::STATIC_PRINT_CONFIG_CLASSES
        }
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

    /// PrintConfig.hpp:740-741 (7aff212): `{ this->normalize_legacy_print_extruder_id(key_values); }`
    fn handle_legacy_composite_key_values(
        &self,
        config: &mut DynamicPrintConfig,
        key_values: &std::collections::BTreeMap<String, String>,
    ) -> CfgResult<()> {
        if ::libslic3r::pin_7aff212_gate("PIN_7AFF212_CONFIG") {
            config.normalize_legacy_print_extruder_id(key_values)?;
        }
        Ok(())
    }

    fn load_from_json_array(&self, optdef: Option<&ConfigOptionDef>, values: &[::libslic3r::config::JsonValue]) -> ::libslic3r::config::JsonArray {
        ::libslic3r::config::load_from_json_array(optdef, values)
    }

    fn load_from_json_key(&self, key: &str) -> ::libslic3r::config::JsonKey {
        ::libslic3r::config::load_from_json_key(key)
    }

    /// Bambu Studio has the spelling that cli_snapmaker.cpp converts from.
    fn convert_flow_type_spelling(
        &self,
        _config: &mut ::libslic3r::print_config::config_def::DynamicPrintConfig,
        _context: &mut ::libslic3r::config::ConfigSubstitutionContext,
    ) -> Vec<::libslic3r::engine::FlowTypeConversion> {
        Vec::new()
    }

    /// Config.cpp:836-854, 1088-1142.
    fn config_base_converts_fan_settings(&self) -> bool {
        true
    }

    /// Config.hpp:307-340, 959-970 compares them with `==`.
    fn config_compares_floats_approximately(&self) -> bool {
        false
    }

    /// Config.cpp:104-110 does not.
    fn config_quotes_semicolons(&self) -> bool {
        false
    }

    fn front_end_names(&self) -> ::libslic3r::engine::FrontEndNames {
        ::libslic3r::engine::FrontEndNames { app: "BambuStudio", engine: "bambustudio" }
    }

    fn plate_report_names_nozzles(&self) -> bool {
        true
    }

    fn plate_report_names_rack_nozzles(&self) -> bool {
        true
    }

    fn front_end_lists_classed_warnings(&self) -> bool {
        false
    }

    fn print_slices_objects_first(&self) -> bool {
        false
    }

    fn slicing_status_percents(&self) -> &'static [usize] {
        &[5, 10, 10, 12, 14]
    }

    fn with_spacing_exception(&self) -> (&'static str, &'static str) {
        ::libslic3r::flow::with_spacing_exception_bambu()
    }

    fn front_end_sets_filament_defaults(&self) -> bool {
        true
    }

    fn engine_profiles_dir(&self, exe_dir: &std::path::Path) -> Option<std::path::PathBuf> {
        ::libslic3r::model_arrange::engine_profiles_dir_bambu(exe_dir)
    }

    fn engine_resources_root(&self, exe_dir: &std::path::Path) -> Option<std::path::PathBuf> {
        ::libslic3r::model_arrange::engine_resources_root_bambu(exe_dir)
    }

    fn desktop_bed_type(&self, printer: &::libslic3r::desktop_presets::PickedPrinter<'_>) -> (i32, String) {
        ::libslic3r::desktop_presets::desktop_bed_type_bambu(printer)
    }

    fn add_validation_advice(
        &self, _validation: &::libslic3r::print_base::StringObjectException, _config: &DynamicPrintConfig,
        _applied: &dyn Fn() -> Option<::libslic3r::print::faithful::Print>, _tower_misfit: &::libslic3r::app_slice::PrimeTowerMisfit, _message: &mut String,
    ) {
    }

    fn bed_temp_key(&self, bed_type: i32) -> String {
        ::libslic3r::print_config::config_def::get_bed_temp_key(::libslic3r::print_config::enums::BedType::from_i32(bed_type))
    }

    fn slice_warning_sentence(&self, key: &str, _config: &DynamicPrintConfig, _used_extruders: &[usize]) -> String {
        ::libslic3r::app_slice::engine_events::slice_warning_sentence_bambu(key)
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

    fn painted_region_filament_keys(&self) -> &'static [&'static str] {
        &["wall_filament", "solid_infill_filament", "sparse_infill_filament"]
    }

    fn region_extruder(&self, m_config: &::libslic3r::print_config::config_def::DynamicPrintConfig, role: ::libslic3r::flow::FlowRole) -> Result<u32, String> {
        ::libslic3r::print_region::extruder_of_config(m_config, role)
    }

    fn paint_is_projected_in_the_frame_of_the_slices(&self) -> bool {
        false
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

    /// GCodeProcessor.cpp:3233: the photo head's `M9711`.
    fn g_code_processor_last_z_commands(&self) -> &'static [&'static str] {
        &["M9711 "]
    }

    /// Model.cpp:1720-1733: it does not.
    fn raw_indexed_triangle_set_offsets_volumes(&self) -> bool {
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

    fn layer_region_flow(
        &self,
        this: &::libslic3r::layer::LayerRegion,
        role: ::libslic3r::flow::FlowRole,
        layer_height: f64,
    ) -> ::libslic3r::Result<::libslic3r::flow::Flow> {
        this.flow_bambu(role, layer_height)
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

    fn painted_objects_read_the_model(&self) -> bool {
        false
    }

    fn seam_placer_reads_exact_paint(&self) -> bool {
        false
    }

    fn has_precise_seam_modifiers(&self) -> bool {
        false
    }

    /// A mixed filament of Bambu Studio is one of the filaments of the project (`filament_is_mixed`).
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

    fn part_boxes_in_place(&self) -> bool {
        false
    }

    fn overlap_carving(&self, config: &DynamicPrintConfig) -> ::libslic3r::print_object_slice::OverlapCarving {
        ::libslic3r::print_object_slice::OverlapCarving::Volumes { order_independent: config.opt_bool("enable_order_independent_overlap_carving") }
    }

    fn painted_regions_of_every_filament(&self) -> bool {
        true
    }

    fn apply_mm_segmentation(&self) -> Option<fn(&mut ::libslic3r::print_object::PrintObject) -> ::libslic3r::Result<()>> {
        None
    }

    fn apply_conical_overhang(&self) -> Option<fn(&mut ::libslic3r::print_object::PrintObject) -> ::libslic3r::Result<()>> {
        None
    }

    fn apply_mixed_region_surface_offsets(&self) -> Option<fn(&mut ::libslic3r::print_object::PrintObject) -> ::libslic3r::Result<()>> {
        None
    }

    fn apply_fuzzy_skin_segmentation(&self) -> Option<fn(&mut ::libslic3r::print_object::PrintObject) -> ::libslic3r::Result<bool>> {
        None
    }

    fn warns_of_xy_compensation_with_fuzzy_paint(&self, _applies: bool) -> bool {
        true
    }

    fn limit_region_config(&self, _config: &mut ::libslic3r::region_config::PrintRegionConfig) {
    }

    fn spread_dots_lines(&self, polygons: &::libslic3r::geometry::ExPolygon, spacing: f64) -> ::libslic3r::Result<Vec<::libslic3r::geometry::Polyline>> {
        Ok(::libslic3r::interlocking::voxel_utils::spread_dots_lines_bambu(polygons, spacing))
    }

    fn make_slices_compensated(&self) -> Option<fn(&mut ::libslic3r::print_object::PrintObject, bool) -> ::libslic3r::Result<()>> {
        None
    }

    fn config_before_print_apply(&self) -> Option<fn(&mut DynamicPrintConfig, &::libslic3r::engine::FrontEndJob<'_>) -> Result<::libslic3r::engine::PrintApplySettings, String>> {
        None
    }

    fn variant_index_keys(&self, key: &str) -> Option<(&'static str, &'static str)> {
        use ::libslic3r::print_config::config_def::{
            filament_options_with_variant, print_options_with_variant, printer_options_with_variant_1, printer_options_with_variant_2,
        };
        if print_options_with_variant.contains(key) {
            Some(("print_extruder_id", "print_extruder_variant"))
        } else if filament_options_with_variant.contains(key) {
            Some(("filament_self_index", "filament_extruder_variant"))
        } else if printer_options_with_variant_1.contains(key) || printer_options_with_variant_2.contains(key) {
            Some(("printer_extruder_id", "printer_extruder_variant"))
        } else {
            None
        }
    }

    fn front_end_filament_switcher_off(&self) -> bool {
        true
    }

    fn front_end_settles_flags(
        &self, config: &::libslic3r::print_config::config_def::DynamicPrintConfig, flags: &mut std::collections::BTreeMap<String, String>,
    ) -> Result<(), ::libslic3r::app_slice::plate_checks::PlateRefusal> {
        let _ = (config, flags);
        Ok(())
    }

    fn slices_project_from_model(&self) -> bool {
        true
    }

    fn finishes_applied_print(&self) -> bool {
        true
    }

    fn project_reader(&self) -> &'static ::libslic3r::engine::ProjectReader {
        &::libslic3r::engine::ProjectReader::BAMBU_STUDIO
    }

    fn cached_data_format(&self) -> &'static ::libslic3r::print::cached_data::CachedDataFormat {
        &::libslic3r::print::cached_data::CachedDataFormat::BAMBU_STUDIO
    }

    fn project_writer(&self) -> &'static ::libslic3r::engine::ProjectWriter {
        &::libslic3r::engine::ProjectWriter::BAMBU_STUDIO
    }

    fn load_project_settings(&self) -> Option<::libslic3r::engine::LoadProjectSettings> {
        None
    }

    fn front_end_unbound_gcode_placeholders(&self) -> &'static [(&'static str, &'static str)] {
        &[]
    }

    fn support_need_check(&self) -> Option<::libslic3r::support::support_need::SupportNeedCheck> {
        // SUPPORT_NEED_CHECK (faithful): PrintObject.cpp 1335-1356, an object printed without supports is checked for
        // regions that nothing holds. `=0`: no check, as before.
        ::libslic3r::faithful_gate("SUPPORT_NEED_CHECK").then_some(::libslic3r::support::support_need::is_support_necessary as ::libslic3r::support::support_need::SupportNeedCheck)
    }

    fn check_applied_plate(&self) -> Option<fn(&::libslic3r::app_slice::plate_checks::AppliedPlate<'_>) -> Result<(), ::libslic3r::app_slice::plate_checks::PlateRefusal>> {
        Some(::libslic3r::app_slice::plate_checks::warn_filaments_of_plate)
    }

    fn model_default_filament(&self) -> i32 {
        1
    }

    fn front_end_takes_filament_one_as_default(&self) -> bool {
        true
    }

    fn front_end_maps_filaments_to_nozzles(&self) -> bool {
        true
    }

    fn last_filament(&self) -> i32 {
        i32::from(::libslic3r::triangle_selector::EnforcerBlockerType::extruder_max().0)
    }

    fn front_end_filament_map_rules(&self) -> Option<::libslic3r::app_slice::FilamentMapRules> {
        Some(::libslic3r::app_slice::FilamentMapRules {
            bambu_lab_printers_only: false,
            rack_from_flags: true,
            as_print_apply_reads: false,
            plate_map_is_reported: false,
            plate_filaments: ::libslic3r::app_slice::plate_filaments,
            plate_refusal: |_, _, _| None,
        })
    }

    fn filament_has_extruder_variants(&self) -> bool {
        true
    }

    fn filament_slots_can_be_mixed(&self) -> bool {
        true
    }

    fn filaments_select_nozzle_diameter(&self) -> bool {
        true
    }

    fn filament_group_knows_nozzle_capacity(&self) -> bool {
        true
    }

    fn layers_without_nozzle_keep_their_filaments(&self) -> bool {
        false
    }

    /// ToolOrderUtils.cpp:1728-1732.
    fn nozzles_after_the_last_used_ascend(&self) -> bool {
        true
    }

    fn front_end_trims_filaments_for_switch(&self) -> Option<::libslic3r::engine::TrimFilamentsForSwitch> {
        None
    }

    fn front_end_disables_unused_prime_tower(&self) -> bool {
        true
    }

    fn front_end_states_filament_volume_in_cm3(&self) -> bool {
        true
    }

    fn front_end_puts_towers_inside_plate(&self) -> bool {
        true
    }

    /// BuildVolume.hpp:59 at 56a57d0: the constructor takes the extruders' areas and heights.
    fn front_end_prime_tower_box(&self, model: &::libslic3r::model::Model, config: &DynamicPrintConfig, plate_index: usize, bed: &::libslic3r::app_slice::TowerBed) -> Option<::libslic3r::app_slice::PrimeTowerBox> {
        ::libslic3r::app_slice::bambu_prime_tower_box(model, config, plate_index, bed)
    }

    fn front_end_checks_extruder_areas(&self) -> bool {
        true
    }

    fn volume_print_state(
        &self,
        vol: &::libslic3r::model::ModelVolume,
        matrix: &::libslic3r::geometry::geometry::Transform3d,
        build_volume: &::libslic3r::build_volume::BuildVolume,
    ) -> ::libslic3r::build_volume::ObjectState {
        ::libslic3r::model::volume_print_state_bambu(vol, matrix, build_volume)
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

    /// WallToolPaths.cpp, `simplify`.
    fn wall_tool_paths_simplify_tolerances(&self) -> ::libslic3r::arachne::wall_tool_paths::SimplifyTolerances {
        ::libslic3r::arachne::wall_tool_paths::SimplifyTolerances::of_bambu()
    }

    fn region_order_lets_odd_lines_wait(&self) -> bool {
        true
    }

    /// WideningBeadingStrategy.cpp, `compute`.
    fn widening_beading_strategy_makes_one_bead(&self, strategy: &::libslic3r::arachne::beading_strategy::widening_beading_strategy::WideningBeadingStrategy, thickness: ::libslic3r::Coord, _bead_count: ::libslic3r::Coord) -> bool {
        use ::libslic3r::arachne::beading_strategy::beading_strategy::BeadingStrategy;
        thickness < strategy.optimal_width()
    }

    fn invalid_voronoi_diagram_has_no_walls(&self) -> bool {
        false
    }

    fn extrusion_line_simplify(&self, this: &mut ::libslic3r::arachne::utils::extrusion_line::ExtrusionLine, smallest_line_segment_squared: ::libslic3r::Coord, allowed_error_distance_squared: ::libslic3r::Coord, maximum_extrusion_area_deviation: ::libslic3r::Coord) {
        this.simplify_bambu(smallest_line_segment_squared, allowed_error_distance_squared, maximum_extrusion_area_deviation)
    }

    fn print_object_prepare_infill(&self, this: &mut ::libslic3r::print_object::PrintObject) -> ::libslic3r::Result<()> {
        this.prepare_infill_bambu()
    }

    fn print_object_infill(&self, this: &mut ::libslic3r::print_object::PrintObject) -> ::libslic3r::Result<()> {
        this.infill_bambu()
    }

    fn ids_of_a_model_file(&self) -> (usize, usize) {
        (18, 25)
    }

    fn texture_displacement_layers(&self) -> usize {
        0
    }

    fn orient_rules(&self) -> ::libslic3r::orient::OrientRules {
        ::libslic3r::orient::OrientRules::AREA_PARAMS
    }

    fn simplify_keeps_link_condition(&self) -> bool {
        true
    }

    fn refusal_names_allow_rotations(&self) -> bool {
        false
    }

    fn belt(&self, _print_config: &::libslic3r::print_config::config_def::DynamicPrintConfig) -> Option<&'static dyn ::libslic3r::engine::Belt> {
        None
    }

    fn height_ranges_follow_shrinkage(&self) -> bool {
        false
    }

    /// PrintObject.cpp:4002
    fn model_object_max_z(&self, object: &::libslic3r::model::ModelObject) -> f64 {
        object.bounding_box().max.z
    }

    fn object_slice_z_offset(&self, _region_configs: &[::libslic3r::print_config::config_def::DynamicPrintConfig]) -> Option<f64> {
        None
    }

    fn print_object_ironing(&self, this: &mut ::libslic3r::print_object::PrintObject) -> ::libslic3r::Result<()> {
        this.ironing_bambu()
    }

    fn print_validate(
        &self,
        this: &::libslic3r::print::Print,
        warnings: Option<&mut Vec<::libslic3r::print_base::StringObjectException>>,
    ) -> ::libslic3r::print_base::StringObjectException {
        this.validate_bambu(warnings)
    }

    fn print_by_object_collisions(
        &self,
        model: &::libslic3r::model::Model,
        config: &::libslic3r::print_config::config_def::DynamicPrintConfig,
        several_objects: bool,
    ) -> (Vec<::libslic3r::geometry::Polygon>, Vec<(::libslic3r::geometry::Polygon, f32)>) {
        ::libslic3r::print::by_object_collisions_bambu(model, config, several_objects)
    }

    fn layered_print_has_collisions(&self) -> bool {
        false
    }

    fn print_extruders(&self, print: &::libslic3r::print::faithful::Print, conside_custom_gcode: bool) -> Vec<u32> {
        print.extruders_bambu(conside_custom_gcode)
    }

    fn print_estimate_curled_extrusions(&self, _this: &mut ::libslic3r::print::Print) -> ::libslic3r::Result<()> {
        Ok(())
    }

    fn print_contour_z(&self, _this: &mut ::libslic3r::print::Print) -> ::libslic3r::Result<()> {
        Ok(())
    }

    fn print_process_wipe_tower(&self, this: &mut ::libslic3r::print::Print) -> ::libslic3r::Result<()> {
        this.process_wipe_tower_bambu()
    }

    fn print_process_skirt_brim(&self, _this: &mut ::libslic3r::print::Print) -> ::libslic3r::Result<()> {
        Ok(())
    }

    fn print_object_has_brim(&self, config: &DynamicPrintConfig, _: &::libslic3r::model::ModelObject) -> bool {
        ::libslic3r::print::print_object_has_brim_bambu(config)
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
        ::libslic3r::brim::loops::make_brim_map(print, None, islands_area, brim_map, support_brim_map, obj_print_vec, print_extruders, extruder_params, print_speed_map)
    }

    fn improve_ordering_by_two_exchanges_with_segment_flipping(&self, polylines: &mut ::libslic3r::geometry::Polylines, out: ::libslic3r::geometry::Polylines) {
        ::libslic3r::shortest_path::improve_ordering_by_two_exchanges_with_segment_flipping_bambu(polylines, out)
    }

    fn extrusion_entity_has_endpoints(&self, entity: &::libslic3r::extrusion_entity::ExtrusionEntityType) -> bool {
        ::libslic3r::shortest_path::extrusion_entity_has_endpoints_bambu(entity)
    }

    fn chain_segments_exact(&self) -> Option<::libslic3r::engine::ChainSegments> {
        None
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
        _object_shrinkage_compensation: &::libslic3r::geometry::geometry::Vec3d,
    ) -> ::libslic3r::slicing::SlicingParams {
        // Slicing.hpp 46-48: `int raft_filament_id = 0, double preset_nozzle_diameter = 0.`
        ::libslic3r::slicing::SlicingParams::create_from_config_bambu(
            print_config,
            object_config,
            object_height,
            object_extruders,
            layer_grid_subdivision,
            layer_grid_multiplier,
            single_diameter_layering_nozzle,
            0,
            0.,
        )
    }

    /// Slicing.cpp 63-73 (7aff212): `create_from_config` with `raft_filament_id` and `preset_nozzle_diameter`.
    fn slicing_parameters_create_from_config_with_raft(
        &self,
        print_config: &::libslic3r::print_config::config_def::DynamicPrintConfig,
        object_config: &::libslic3r::print_config::config_def::DynamicPrintConfig,
        object_height: f64,
        object_extruders: &[u32],
        layer_grid_subdivision: i32,
        layer_grid_multiplier: i32,
        single_diameter_layering_nozzle: f64,
        _object_shrinkage_compensation: &::libslic3r::geometry::geometry::Vec3d,
        raft_filament_id: i32,
        preset_nozzle_diameter: f64,
    ) -> ::libslic3r::slicing::SlicingParams {
        ::libslic3r::slicing::SlicingParams::create_from_config_bambu(
            print_config,
            object_config,
            object_height,
            object_extruders,
            layer_grid_subdivision,
            layer_grid_multiplier,
            single_diameter_layering_nozzle,
            raft_filament_id,
            preset_nozzle_diameter,
        )
    }

    /// Bambu Studio has no such compensation: PrintObject::slice_volumes() resizes the slices (`filament_shrink`).
    fn filaments_compensate_shrinkage(&self, _full_config: &::libslic3r::print_config::config_def::DynamicPrintConfig) -> bool {
        false
    }

    fn print_shrinkage_compensation(&self, _print: &::libslic3r::print::faithful::Print) -> ::libslic3r::geometry::geometry::Vec3d {
        ::libslic3r::geometry::geometry::Vec3d::new(1., 1., 1.)
    }

    fn layer_height_profile_from_ranges(&self, slicing_params: &::libslic3r::slicing::SlicingParams, layer_config_ranges: &::libslic3r::model::TLayerConfigRanges) -> Vec<f64> {
        ::libslic3r::slicing::layer_height_profile_from_ranges_bambu(slicing_params, layer_config_ranges)
    }

    fn generate_object_layers(&self, slicing_params: &::libslic3r::slicing::SlicingParams, layer_height_profile: &[f64], is_precise_z_height: bool) -> Vec<f64> {
        ::libslic3r::slicing::generate_object_layers_bambu(slicing_params, layer_height_profile, is_precise_z_height)
    }

    fn update_layer_height_profile(
        &self,
        model_object: &::libslic3r::model::ModelObject,
        slicing_parameters: &::libslic3r::slicing::SlicingParams,
        layer_height_profile: &mut Vec<f64>,
        out_nozzle_range_reset: &mut bool,
        print_object: Option<(&::libslic3r::print::faithful::Print, &::libslic3r::print::faithful::PrintObject)>,
    ) -> bool {
        let _ = print_object;
        ::libslic3r::print::faithful::PrintObject::update_layer_height_profile_bambu(model_object, slicing_parameters, layer_height_profile, out_nozzle_range_reset)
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
        ::libslic3r::support::tree_support_3d::generate_support_material_bambu(this, idx, print, fill_factory)
    }

    /// LayerRegion.cpp `LayerRegion::simplify_path()`
    fn path_is_fitted_with_arcs(&self, print_config: &::libslic3r::print_config::PrintConfig, _role: ::libslic3r::extrusion_entity::ExtrusionRole) -> bool {
        print_config.arc_fitting_enabled
    }

    fn tree_support_rules(&self) -> ::libslic3r::engine::TreeSupportRules {
        ::libslic3r::engine::TreeSupportRules::default()
    }

    fn support_material_rules(&self) -> ::libslic3r::engine::SupportMaterialRules {
        ::libslic3r::engine::SupportMaterialRules { layer_count_bias: 0., grid_pixel_of_rounded_resolution: false, enforcers_reach_the_model: true, arch_costs_of_each_call: false }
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
        this.trim_support_layers_by_object_bambu(object, support_layers, gap_extra_above, gap_extra_below, gap_xy, layer_storage)
    }

    fn support_layer_live_islands(&self, support_layer: &::libslic3r::print::faithful::SupportLayer) -> ::libslic3r::geometry::ExPolygons {
        // GCode.cpp:8453-8462: `support_layer->support_islands`
        support_layer.support_islands.clone()
    }

    fn detect_overhangs_for_lift_registers_supports(&self) -> bool {
        // PrintObject.cpp:1280 `#define REGISTER_SUPPORTS_FOR_LIFT`, read at 1308-1322
        true
    }

    fn detect_overhangs_for_lift_line_width(&self, object: &::libslic3r::print_object::PrintObject) -> f64 {
        // PrintObject.cpp:1289-1291; one nozzle diameter leaves the width as it is
        object.config.line_width as f32 as f64
    }

    fn refines_zero_gap_contacts(&self) -> bool {
        // PrintObject.cpp:932-957
        true
    }

    fn rounded_extrusion_diameter(&self, area: f32) -> f32 {
        // Flow.cpp:207
        (area as f64 / std::f64::consts::PI).sqrt() as f32
    }

    fn lightning_distance_field_box_holds_samples(&self) -> bool {
        false
    }

    fn lightning_tree_rng_seed(&self, _root: &::libslic3r::geometry::Point) -> Option<u64> {
        None
    }

    fn lightning_distance_field_overhang_areas(&self, current_overhang: &[::libslic3r::geometry::Polygon], cell_size: ::libslic3r::Coord) -> ::libslic3r::geometry::ExPolygons {
        // Fill/Lightning/DistanceField.cpp:47-48: Clipper2
        ::libslic3r::fill::lightning::distance_field::distance_field_overhang_areas(current_overhang, cell_size)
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

    fn arrange(
        &self, items: &mut ::libslic3r::arrange::ArrangePolygons, excludes: &::libslic3r::arrange::ArrangePolygons, bed: &::libslic3r::geometry::Points,
        params: &::libslic3r::arrange::ArrangeParams,
    ) {
        ::libslic3r::arrange::arrange_bambu(items, excludes, bed, params);
    }

    fn arrange_update_params_and_items(
        &self, config: &::libslic3r::print_config::config_def::DynamicPrintConfig, selected: &mut ::libslic3r::arrange::ArrangePolygons,
        unselected: &mut ::libslic3r::arrange::ArrangePolygons, params: &mut ::libslic3r::arrange::ArrangeParams,
    ) -> ::libslic3r::geometry::Points {
        ::libslic3r::arrange::update_params_and_items_bambu(config, selected, unselected, params)
    }

    fn arrange_bed_shrink(&self, _is_seq_print: bool) -> f32 {
        0.0
    }

    fn extruder_clearance_radius_key(&self) -> &'static str {
        "extruder_clearance_max_radius"
    }

    fn get_instance_arrange_poly(
        &self, object: &::libslic3r::model::ModelObject, instance: &::libslic3r::model::ModelInstance,
        config: &::libslic3r::print_config::config_def::DynamicPrintConfig,
    ) -> ::libslic3r::arrange::ArrangePolygon {
        ::libslic3r::model_arrange::get_instance_arrange_poly_bambu(object, instance, config)
    }

    fn apply_arrange_result(&self, object: &mut ::libslic3r::model::ModelObject, instance: usize, offs: &::libslic3r::geometry::geometry::Vec2d, rotation: f64) {
        ::libslic3r::model::ModelInstance::apply_arrange_result(object, instance, offs, rotation);
    }

    fn front_end_arrange_tower(
        &self, _model: &::libslic3r::model::Model, _config: &::libslic3r::print_config::config_def::DynamicPrintConfig, _plate_index: usize,
        _sliced_filaments: usize, _plate_box: &::libslic3r::bounding_box::BoundingBoxf3, _exclude_boxes: &[::libslic3r::bounding_box::BoundingBoxf],
    ) -> Option<::libslic3r::app_slice::ArrangeTower> {
        None
    }

    fn front_end_project_towers(
        &self, _job: &::libslic3r::app_slice::cli_plate_plan::ProjectTowers<'_>, _config: &mut ::libslic3r::print_config::config_def::DynamicPrintConfig,
    ) -> Option<Vec<(usize, ::libslic3r::app_slice::cli_plate_plan::PlacedTower)>> {
        None
    }

    fn front_end_assemble_tower(
        &self, _global_model: &::libslic3r::model::Model, _config: &mut ::libslic3r::print_config::config_def::DynamicPrintConfig, _plate_index: usize,
        _filaments: usize, _plate_size: (i32, i32),
    ) -> Option<::libslic3r::app_slice::cli_plate_plan::PlacedTower> {
        None
    }

    /// Model.cpp:4287-4289
    fn obj_vertex_colors_leave_unpainted(&self, corners: [i32; 3], _first_extruder_id: Option<u8>) -> bool {
        corners.iter().all(|&filament| filament <= 1)
    }

    /// Model.cpp:4370
    fn obj_face_color_leaves_unpainted(&self, filament_id: i32, _first_extruder_id: Option<u8>) -> bool {
        filament_id < 1
    }

    fn front_end_assemble_tower_inside_plate(
        &self, _model: &::libslic3r::model::Model, _config: &mut ::libslic3r::print_config::config_def::DynamicPrintConfig, _plate_index: usize,
    ) -> bool {
        false
    }

    fn front_end_keeps_empty_plates_between(&self) -> bool {
        // PartPlate.cpp 6837-6858
        false
    }

    fn conflict_check_copies(&self) -> ::libslic3r::engine::ConflictCheckCopies {
        // ConflictChecker.cpp 223-252: `objs.size() <= 1 && !wtdptr` leaves the check out, then every instance gets its buckets
        ::libslic3r::engine::ConflictCheckCopies::AllOfSeveralObjects
    }

    fn conflict_check_skips_own_layer_heights(&self) -> bool {
        // Print.cpp 2802: the condition is commented out
        false
    }

    /// ConflictChecker.cpp 299-301
    fn conflict_check_overlapping_lines(&self) -> bool {
        true
    }

    fn shared_objects_have_same_layer_heights(&self) -> bool {
        // Print.cpp 2220-2262
        true
    }
    fn object_heights_of_every_vertex(&self) -> bool {
        // Model.cpp 3009-3035
        false
    }
    fn tree_support_errors_are_printed(&self) -> bool {
        // TreeSupportCommon.hpp 632-634
        false
    }

    fn tree_support_coverage_is_checked(&self) -> bool {
        // PrintObject.cpp 6230 `warn_uncovered_overhangs`
        true
    }

    fn stl_binary_by_facet_count(&self) -> bool {
        // admesh/stlinit.cpp 81-93
        ::libslic3r::pin_7aff212_gate("PIN_7AFF212_STL_BINARY")
    }

    fn stl_nearby_check_needs_tolerance(&self) -> bool {
        // admesh/connect.cpp 482-505
        false
    }

    fn split_keeps_other_volumes(&self) -> bool {
        // Model.cpp 2720-2837
        false
    }

    fn assembled_instance_takes_plate_scale(&self) -> bool {
        // Model.cpp 3992-4000
        true
    }

    fn mesh_stats_count_non_manifold_edges(&self) -> bool {
        // TriangleMesh.cpp 46-77
        true
    }

    /// This crate follows pin `7aff212`: every change is in, behind its gate.
    fn pin_7aff212(&self, gate: &'static str) -> bool {
        ::libslic3r::pin_7aff212_gate(gate)
    }
}

/// The value a program installs.
pub static ENGINE: BambuStudio = BambuStudio;

/// Makes this process slice as Bambu Studio. A program calls it once, before it uses `libslic3r`.
pub fn install() -> Result<(), AlreadyInstalled> {
    ::libslic3r::engine::install(&ENGINE)
}
