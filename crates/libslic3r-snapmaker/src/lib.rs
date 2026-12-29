//! Only what Snapmaker Orca's `libslic3r` does differently from Bambu Studio's and OrcaSlicer's.
//! What the three share is the `libslic3r` crate; this one answers its [`Engine`] trait from
//! Snapmaker Orca's source at the pin (`references/SnapmakerOrca`). See README.md.
//!
//! Not a slicer yet: the identity, the unit of a coordinate, the option table and the static
//! configuration classes are what is ported. With this engine installed the shared code does what
//! Bambu Studio does everywhere else, so `slicer_cli-rust --engine snapmaker` refuses to slice.

/// The gates of the move from Snapmaker Orca 2.4.1 (pin `bac6fd5`) to 2.4.2 (pin `e8f1aa0`), every one a
/// [`faithful_gate`](::libslic3r::faithful_gate): with all of them `0` the port writes the G-code of 2.4.1.
///
/// A struct field or a table entry the new pin added is declared without a gate; the gate is on its use.
pub const PIN_E8F1AA0_GATES: &[&str] = &[
    // version.inc 13: Snapmaker_VERSION "2.4.2".
    "PIN_E8F1AA0_VERSION",
    // PrintConfig.cpp, PrintConfig.hpp: the options, the class members and the flow variants the pin added, the defaults
    // and the labels it changed, and the check of wipe_tower_filament without nozzle diameters.
    "PIN_E8F1AA0_CONFIG",
    // LayerRegion.cpp 710-1042: the top, bottom and bridge surfaces grow by an offset of external_infill_margin instead
    // of waves; 1073-1082: a small sparse area is made solid before that step. PrintObject.cpp 1685-1694 reads the same
    // margin for a value no step uses.
    "PIN_E8F1AA0_EXTERNAL_SURFACES",
    // GCode.cpp 427-430, 9045-9061: what is left of a retraction after a wipe is retracted then, not before the wipe;
    // 8784-8790: the acceleration of a short travel to an outer wall; 800-805, 1513-1514, 9262-9264: next_wipe_x and
    // next_wipe_y in change_filament_gcode; 1602-1611, 1669-1674, 1681-1682: a tool change the prime tower has not
    // planned is made without it; 1708-1712: no unloading over the tower at the end; 3523-3526: the count of layers
    // written; 6332-6335, 6773-6793, 7006-7009: a brim is printed by the filament of its object's first walls.
    "PIN_E8F1AA0_GCODE",
    // GCode.cpp 8164-8212, GCode/ExtrusionProcessor.cpp: overhang_totally_speed, the overlaps the overhang speeds are
    // for, none for bridges, and overhanging walls split every 2 mm.
    "PIN_E8F1AA0_OVERHANG_SPEED",
    // GCode.cpp 8357-8374: overhang_threshold_participating_cooling. GCode/CoolingBuffer.cpp: cooling_slowdown_logic,
    // cooling_perimeter_transition_distance and when a fan speed is written.
    "PIN_E8F1AA0_COOLING",
    // Fill.cpp 1206-1215, FillBase.cpp 425-429: the lines of a solid layer below a top surface go in the top surface's order;
    // FillHoneycomb.cpp 34-38: no infill for a honeycomb without a distance between its lines.
    "PIN_E8F1AA0_FILL",
    // PerimeterGenerator.cpp 575, 1076, 2124: external_infill_margin instead of fixed widths.
    "PIN_E8F1AA0_INFILL_MARGIN",
    // PrintObject.cpp 2983-2987: a bridge over sparse infill stays inside its own region on a layer of several regions.
    "PIN_E8F1AA0_BRIDGE_REGION",
    // PrintObjectSlice.cpp 430-484: enable_overlap_area_carving, which part keeps the area two parts share.
    "PIN_E8F1AA0_SLICES_TO_REGIONS",
    // TreeSupport.cpp 1817-1825: a base pattern spacing of 0 takes the flow's spacing on every layer.
    "PIN_E8F1AA0_SUPPORT",
    // The presets and tables of Snapmaker's printers come from the submodule Profiles, apart from the program's resources.
    "PIN_E8F1AA0_RESOURCES",
    // PrintObjectSlice.cpp: the heights of the passes of a mixed layer, and the rows that carry the dominant filament.
    "PIN_E8F1AA0_LOCAL_Z",
    // PrintObjectSlice.cpp 4381-4395: paint of the same mix keeps its virtual filament. MultiMaterialSegmentation.cpp
    // 1439-1448: the projected top and bottom areas are joined in the order of the layers they come from.
    "PIN_E8F1AA0_MM_SEGMENTATION",
];

/// The gates of the move from Snapmaker Orca 2.4.2 (pin `e8f1aa0`) to 2.4.3 (pin `4e2cec3`), every one a
/// [`faithful_gate`](::libslic3r::faithful_gate): with all of them `0` the port writes the G-code of 2.4.2. The rest of what
/// 2.4.3 changed in `libslic3r` makes the export faster and leaves its output as it was.
pub const PIN_4E2CEC3_GATES: &[&str] = &[
    // version.inc 13: Snapmaker_VERSION "2.4.3".
    "PIN_4E2CEC3_VERSION",
    // GCode.cpp 1016-1021: without gaps in the tower's walls the nozzle goes back to the tower after a tool change;
    // 1048-1052: it does so directly where the way around the tower would leave the bed.
    // GCode/WipeTower2.cpp 3329-3342: a tool change without a block in the tower is not joined by a travel to its neighbour.
    "PIN_4E2CEC3_WIPE_TOWER",
    // GCode/CoolingBuffer.cpp 711-714: the time of a G4 with P counts; 1238-1251: a marked line without an F word stays.
    "PIN_4E2CEC3_COOLING",
    // GCode.cpp 7054-7059: the travels around the walls of a layer keep the boundary of the first instance or filament.
    "PIN_4E2CEC3_AVOID_CROSSING",
];

/// Whether the change of Snapmaker Orca 2.4.3 that the gate `PIN_4E2CEC3_<area>` stands for is on. Asked once per call
/// site.
#[macro_export]
macro_rules! pin_4e2cec3 {
    ($area:literal) => {{
        static G: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        *G.get_or_init(|| $crate::pin_4e2cec3_gate(concat!("PIN_4E2CEC3_", $area)))
    }};
}

/// The gate `gate`, which must be one of [`PIN_4E2CEC3_GATES`]. 2.4.3 comes after 2.4.2, so its changes are off where
/// those of 2.4.2 are.
pub fn pin_4e2cec3_gate(gate: &'static str) -> bool {
    debug_assert!(PIN_4E2CEC3_GATES.contains(&gate), "{gate} is not in PIN_4E2CEC3_GATES");
    ::libslic3r::faithful_gate(gate) && ::libslic3r::faithful_gate("PIN_E8F1AA0_CONFIG")
}

/// Whether the change of Snapmaker Orca 2.4.2 that the gate `PIN_E8F1AA0_<area>` stands for is on. Asked once per call
/// site.
#[macro_export]
macro_rules! pin_e8f1aa0 {
    ($area:literal) => {{
        static G: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        *G.get_or_init(|| $crate::pin_e8f1aa0_gate(concat!("PIN_E8F1AA0_", $area)))
    }};
}

/// The gate `gate`, which must be one of [`PIN_E8F1AA0_GATES`]. The other changes read options 2.4.2 added, so they are
/// off where `PIN_E8F1AA0_CONFIG` is.
pub fn pin_e8f1aa0_gate(gate: &'static str) -> bool {
    debug_assert!(PIN_E8F1AA0_GATES.contains(&gate), "{gate} is not in PIN_E8F1AA0_GATES");
    ::libslic3r::faithful_gate(gate) && ::libslic3r::faithful_gate("PIN_E8F1AA0_CONFIG")
}

pub mod aabb_tree_lines;
pub mod arrange;
pub mod bbs_3mf;
pub mod brim;
pub mod c_str;
pub mod calib;
pub mod cli_config_def;
pub mod clipper_utils;
pub mod config;
pub use ::libslic3r::config_access;
pub mod extruder;
pub mod extrusion_entity;
pub mod extrusion_line;
pub mod filament_hot_bed_nozzle_rules;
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
pub mod flush_vol_calc;
pub mod front_end;
pub mod fuzzy_skin;
pub mod g_code;
pub mod g_code_writer;
pub mod gcode;
pub mod high_flow_compat;
pub mod infill_pattern;
pub mod interlocking_generator;
pub mod layer;
pub mod layer_region;
pub mod layer_region_surfaces;
pub mod libslic3r;
pub mod libslic3r_version;
pub mod line_split;
pub mod local_z_order_optimizer;
pub mod minimum_spanning_tree;
pub mod mixed_filament;
pub mod model;
pub mod multi_material_segmentation;
pub mod perimeter_generator;
pub mod perimeter_generator_arachne;
pub mod perimeter_generator_extra;
pub mod placeholder_parser;
pub mod preset;
pub mod preset_bundle;
pub mod preset_list;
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

    fn app_version(&self) -> &'static str {
        libslic3r_version::snapmaker_version()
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
        // libslic3r.h:43 `using coord_t = int64_t;`
        false
    }

    fn voronoi_issues_of_parabolic_edges_and_planarity(&self) -> bool {
        // Voronoi.cpp:165-181, 227-241
        true
    }

    fn medial_axis_closes_invalid_input(&self) -> bool {
        // MedialAxis.cpp:453-464
        true
    }

    fn voronoi_copy_to_local_sets_modified(&self) -> bool {
        // Voronoi.cpp:157-158
        true
    }

    fn edge_grid_clamps_line_to_grid(&self) -> bool {
        // EdgeGrid.hpp:173-192: the end points are clamped into the grid
        true
    }

    /// TreeNode.cpp:156-188, called from Node::realign (TreeNode.cpp:190-228). The reference build has the visitor on the
    /// stack: `Visitor::operator()` is a function of its own there.
    fn lightning_intersection_starts_from_the_stack(&self) -> bool {
        true
    }

    /// Support/TreeSupportCommon.hpp:38-100.
    fn tree_support_mesh_group_settings(
        &self,
        print_object: &::libslic3r::print::faithful::PrintObject,
        print: &::libslic3r::print::faithful::Print,
    ) -> ::libslic3r::flow::FlowResult<::libslic3r::support::tree_support_common::TreeSupportMeshGroupSettings> {
        support::tree_support_common::tree_support_mesh_group_settings(print_object, print)
    }

    /// TreeSupportCommon.hpp:600 `static constexpr const bool polygons_strictly_simple = false;`, passed to every
    /// polygons_simplify() of TreeSupport3D.cpp and TreeModelVolumes.cpp (Polygon.cpp:709-728).
    fn tree_support_polygons_strictly_simple(&self) -> bool {
        false
    }

    /// TreeModelVolumes.cpp:66-68 and 113-115: the layer outlines are the object's alone.
    fn tree_model_volumes_adds_machine_borders(&self) -> bool {
        false
    }

    fn tree_support_increase_bp_foot(
        &self,
        config: &::libslic3r::support::tree_support_common::TreeSupportSettings,
        layer_idx: ::libslic3r::support::tree_support_common::LayerIndex,
        current_elem: &mut ::libslic3r::support::tree_support_3d::SupportElementState,
        radius: &mut ::libslic3r::Coord,
        valid_with_radius: &dyn Fn(::libslic3r::Coord, &::libslic3r::support::tree_support_3d::SupportElementState, ::libslic3r::Coord) -> bool,
    ) {
        support::tree_support_3d::increase_bp_foot(config, layer_idx, current_elem, radius, valid_with_radius)
    }

    #[allow(clippy::too_many_arguments)]
    fn tree_support_bp_foot_extra_speed(
        &self,
        volumes: &::libslic3r::support::tree_model_volumes::TreeModelVolumes,
        config: &::libslic3r::support::tree_support_common::TreeSupportSettings,
        layer_idx: ::libslic3r::support::tree_support_common::LayerIndex,
        elem: &::libslic3r::support::tree_support_3d::SupportElementState,
        parent: &::libslic3r::support::tree_support_3d::SupportElementState,
        ceiled_parent_radius: ::libslic3r::Coord,
        extra_speed: &mut ::libslic3r::Coord,
        extra_slow_speed: &mut ::libslic3r::Coord,
    ) {
        support::tree_support_3d::bp_foot_extra_speed(
            volumes,
            config,
            layer_idx,
            elem,
            parent,
            ceiled_parent_radius,
            extra_speed,
            extra_slow_speed,
        )
    }

    /// TreeSupport3D.cpp:2105-2108 and 2161: the reach is the difference of the radii.
    fn tree_support_merge_reach(
        &self,
        _config: &::libslic3r::support::tree_support_common::TreeSupportSettings,
        _bigger_radius: ::libslic3r::Coord,
        real_radius_delta: ::libslic3r::Coord,
    ) -> ::libslic3r::Coord {
        real_radius_delta
    }

    /// TriangleMeshSlicer.cpp:1818-1823: the united loops go to `offset2_ex` as they are.
    fn triangle_mesh_slicer_removes_short_backtracks(&self) -> bool {
        false
    }

    fn triangle_mesh_slicer_coplanar_edges(&self) -> Option<::libslic3r::engine::CoplanarEdges> {
        None
    }

    fn triangle_mesh_slicer_sorts_lines(&self) -> bool {
        false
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

    fn print_config_def(&self, def: &mut PrintConfigDef) {
        print_config::print_config_def(def)
    }

    fn static_print_config_classes(&self) -> &'static [StaticPrintConfigClass] {
        print_config::static_print_config_classes()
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

    fn convert_flow_type_spelling(
        &self,
        config: &mut ::libslic3r::print_config::config_def::DynamicPrintConfig,
        context: &mut ::libslic3r::config::ConfigSubstitutionContext,
    ) -> Vec<::libslic3r::engine::FlowTypeConversion> {
        front_end::convert_flow_type_spelling(config, context)
    }

    /// Config.cpp:786-803 and 972-1003 do not.
    fn config_base_converts_fan_settings(&self) -> bool {
        false
    }

    /// Config.hpp compares them with `==`.
    fn config_compares_floats_approximately(&self) -> bool {
        false
    }

    /// Config.cpp does not.
    fn config_quotes_semicolons(&self) -> bool {
        false
    }

    fn front_end_names(&self) -> ::libslic3r::engine::FrontEndNames {
        ::libslic3r::engine::FrontEndNames { app: "Snapmaker Orca", engine: "snapmaker" }
    }

    fn plate_report_names_nozzles(&self) -> bool {
        false
    }

    fn plate_report_names_rack_nozzles(&self) -> bool {
        false
    }

    fn front_end_lists_classed_warnings(&self) -> bool {
        false
    }

    fn print_slices_objects_first(&self) -> bool {
        false
    }

    fn slicing_status_percents(&self) -> &'static [usize] {
        &[5]
    }

    fn with_spacing_exception(&self) -> (&'static str, &'static str) {
        // Flow.cpp:141-142
        (
            ::libslic3r::app_slice::ExportSlicingError::INVALID_ARGUMENT,
            "Invalid spacing supplied to Flow::with_spacing(), check your layer height and extrusion width",
        )
    }

    fn front_end_sets_filament_defaults(&self) -> bool {
        false
    }

    fn engine_profiles_dir(&self, exe_dir: &std::path::Path) -> Option<std::path::PathBuf> {
        front_end::snapmaker_profiles_dir(exe_dir)
    }

    fn engine_resources_root(&self, exe_dir: &std::path::Path) -> Option<std::path::PathBuf> {
        front_end::snapmaker_resources_root(exe_dir)
    }

    fn desktop_bed_type(&self, printer: &::libslic3r::desktop_presets::PickedPrinter<'_>) -> (i32, String) {
        front_end::desktop_bed_type(printer)
    }

    fn add_validation_advice(
        &self, _validation: &::libslic3r::print_base::StringObjectException, _config: &DynamicPrintConfig,
        _applied: &dyn Fn() -> Option<::libslic3r::print::faithful::Print>, _tower_misfit: &::libslic3r::app_slice::PrimeTowerMisfit, _message: &mut String,
    ) {
    }

    fn bed_temp_key(&self, bed_type: i32) -> String {
        g_code::do_export::get_bed_temp_key(bed_type).to_owned()
    }

    fn slice_warning_sentence(&self, key: &str, config: &DynamicPrintConfig, used_extruders: &[usize]) -> String {
        front_end::slice_warning_sentence(key, config, used_extruders)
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

    fn painted_region_filament_keys(&self) -> &'static [&'static str] {
        &["wall_filament", "solid_infill_filament", "sparse_infill_filament"]
    }

    fn region_extruder(&self, m_config: &::libslic3r::print_config::config_def::DynamicPrintConfig, role: ::libslic3r::flow::FlowRole) -> Result<u32, String> {
        print_region::extruder(m_config, role)
    }

    fn paint_is_projected_in_the_frame_of_the_slices(&self) -> bool {
        false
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
        placeholder_parser::process_macro(templ, context, placeholder_parser::Language::Snapmaker)
    }

    /// GCodeReader.cpp:115-137.
    fn g_code_reader_follows_relative_xyz(&self) -> bool {
        true
    }

    /// GCodeProcessor.cpp:1967-1970: none.
    fn g_code_processor_last_z_commands(&self) -> &'static [&'static str] {
        &[]
    }

    /// Model.cpp:1719-1732: it does not.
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
        print_region::flow(print_config, object_config, region_config, role, layer_height, first_layer)
    }

    fn layer_region_flow(
        &self,
        this: &::libslic3r::layer::LayerRegion,
        role: ::libslic3r::flow::FlowRole,
        layer_height: f64,
    ) -> ::libslic3r::Result<::libslic3r::flow::Flow> {
        layer_region::flow(this, role, layer_height)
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

    fn painted_objects_read_the_model(&self) -> bool {
        true
    }

    fn seam_placer_reads_exact_paint(&self) -> bool {
        false
    }

    fn has_precise_seam_modifiers(&self) -> bool {
        false
    }

    fn num_total_filaments(&self, num_extruders: usize, config: &::libslic3r::print_config::config_def::DynamicPrintConfig) -> usize {
        mixed_filament::mixed_filament_manager(config).total_filaments(num_extruders)
    }

    fn max_filament_id_of_project(&self, project: &::libslic3r::print_config::config_def::DynamicPrintConfig) -> i32 {
        mixed_filament::max_supported_filament_id_from_project_config(project)
    }

    fn append_mixed_component_extruders(
        &self,
        painting_extruders: &mut Vec<u32>,
        num_extruders: usize,
        config: &::libslic3r::print_config::config_def::DynamicPrintConfig,
    ) {
        print_apply::append_mixed_component_extruders(painting_extruders, num_extruders, config)
    }

    fn part_boxes_in_place(&self) -> bool {
        false
    }

    /// PrintObjectSlice.cpp:430-484, with the setting `enable_overlap_area_carving`; 2.4.1 always took the smaller area.
    fn overlap_carving(&self, config: &DynamicPrintConfig) -> ::libslic3r::print_object_slice::OverlapCarving {
        if !pin_e8f1aa0!("SLICES_TO_REGIONS") || config.opt_bool("enable_overlap_area_carving") {
            ::libslic3r::print_object_slice::OverlapCarving::SmallerArea
        } else {
            ::libslic3r::print_object_slice::OverlapCarving::LastListed
        }
    }

    fn painted_regions_of_every_filament(&self) -> bool {
        false
    }

    fn apply_mm_segmentation(&self) -> Option<fn(&mut ::libslic3r::print_object::PrintObject) -> ::libslic3r::Result<()>> {
        Some(print_object_slice::apply_mm_segmentation)
    }

    fn apply_conical_overhang(&self) -> Option<fn(&mut ::libslic3r::print_object::PrintObject) -> ::libslic3r::Result<()>> {
        Some(print_object_slice::apply_conical_overhang)
    }

    fn apply_mixed_region_surface_offsets(&self) -> Option<fn(&mut ::libslic3r::print_object::PrintObject) -> ::libslic3r::Result<()>> {
        Some(print_object_slice::apply_mixed_region_surface_offsets)
    }

    fn apply_fuzzy_skin_segmentation(&self) -> Option<fn(&mut ::libslic3r::print_object::PrintObject) -> ::libslic3r::Result<bool>> {
        Some(print_object_slice::apply_fuzzy_skin_segmentation)
    }

    fn warns_of_xy_compensation_with_fuzzy_paint(&self, _applies: bool) -> bool {
        true
    }

    fn limit_region_config(&self, config: &mut ::libslic3r::region_config::PrintRegionConfig) {
        print_apply::limit_region_config(config)
    }

    fn spread_dots_lines(&self, polygons: &::libslic3r::geometry::ExPolygon, spacing: f64) -> ::libslic3r::Result<Vec<::libslic3r::geometry::Polyline>> {
        interlocking_generator::spread_dots_lines(polygons, spacing)
    }

    fn make_slices_compensated(&self) -> Option<fn(&mut ::libslic3r::print_object::PrintObject, bool) -> ::libslic3r::Result<()>> {
        Some(print_object_slice::finish_slices)
    }

    fn config_before_print_apply(&self) -> Option<fn(&mut DynamicPrintConfig, &::libslic3r::engine::FrontEndJob<'_>) -> Result<::libslic3r::engine::PrintApplySettings, String>> {
        Some(front_end::config_before_print_apply)
    }

    fn variant_index_keys(&self, _key: &str) -> Option<(&'static str, &'static str)> {
        None
    }

    fn front_end_filament_switcher_off(&self) -> bool {
        false
    }

    fn front_end_settles_flags(
        &self, config: &::libslic3r::print_config::config_def::DynamicPrintConfig, flags: &mut std::collections::BTreeMap<String, String>,
    ) -> Result<(), ::libslic3r::app_slice::plate_checks::PlateRefusal> {
        let _ = (config, flags);
        Ok(())
    }

    /// Gate SNAPMAKER_PROJECT_MODEL_PATH (`=0`: a project's parts are joined into one mesh and sliced as one part, as before).
    fn slices_project_from_model(&self) -> bool {
        ::libslic3r::faithful_gate("SNAPMAKER_PROJECT_MODEL_PATH")
    }

    fn finishes_applied_print(&self) -> bool {
        false
    }

    /// Format/bbs_3mf.cpp 3827-3837, 1813-1824, 1897-1903, 4243-4305, 2763-2775, 3706, 4849.
    fn project_reader(&self) -> &'static ::libslic3r::engine::ProjectReader {
        const READER: ::libslic3r::engine::ProjectReader = ::libslic3r::engine::ProjectReader {
            cover_thumbnail_schemas: &["http://schemas.bambulab.com/", "http://schemas.snapmaker.com/"],
            applications: &["BambuStudio-", "Snapmaker_Orca-"],
            version_metadata: None,
            settings_of_every_file: true,
            model_config_error_of_every_file: true,
            plate_filament_maps: false,
            other_layers_end_below_int_max: false,
            layer_heights_format_version: true,
            fuzzy_skin_attributes: &["paint_fuzzy_skin", "paint_fuzzy"],
            centers_text_parts: true,
            // bbs_3mf.cpp 4872-4877: the shift is added as it is.
            shared_mesh_shift_by_component: false,
            text_configurations: true,
            auto_drop: false,
            cad_recipe: false,
            merged_groups: true,
            // bbs_3mf.cpp 4522-4570
            assembled_parts: false,
            may_read_assembly: bbs_3mf::may_store_assembly,
            own_plate_setting: None,
        };
        &READER
    }

    /// Print.cpp:4452-4970
    fn cached_data_format(&self) -> &'static ::libslic3r::print::cached_data::CachedDataFormat {
        &::libslic3r::print::cached_data::CachedDataFormat {
            names_regions: false,
            empties_folder: true,
            states_degrees_and_patches: false,
            states_support_type: true,
            lines_in_space: false,
            roles: ::libslic3r::print::cached_data::CachedDataFormat::ORCA_ROLES,
            surface_types: ::libslic3r::print::cached_data::CachedDataFormat::ORCA_SURFACE_TYPES,
            loop_roles: ::libslic3r::print::cached_data::CachedDataFormat::ORCA_LOOP_ROLES,
            indent: "    ",
        }
    }

    fn project_writer(&self) -> &'static ::libslic3r::engine::ProjectWriter {
        &bbs_3mf::PROJECT_WRITER
    }

    /// Off (`SNAPMAKER_PROJECT_LOAD=0`), a project is loaded as Bambu Studio's are.
    fn load_project_settings(&self) -> Option<::libslic3r::engine::LoadProjectSettings> {
        ::libslic3r::faithful_gate("SNAPMAKER_PROJECT_LOAD").then_some(front_end::load_project_archive::load_project_settings)
    }

    fn front_end_unbound_gcode_placeholders(&self) -> &'static [(&'static str, &'static str)] {
        &[("nozzle_diameter_at_nozzle_id", "{nozzle_diameter[initial_extruder]}"), ("initial_nozzle_id", "{initial_extruder}")]
    }

    fn support_need_check(&self) -> Option<::libslic3r::support::support_need::SupportNeedCheck> {
        Some(support::is_support_necessary)
    }

    fn check_applied_plate(&self) -> Option<fn(&::libslic3r::app_slice::plate_checks::AppliedPlate<'_>) -> Result<(), ::libslic3r::app_slice::plate_checks::PlateRefusal>> {
        Some(front_end::applied_plate::check_applied_plate)
    }

    fn model_default_filament(&self) -> i32 {
        0
    }

    /// bbs_3mf.cpp `_load_model_from_file`: only an `extruder` of 0, or above the number of filaments, is the default.
    fn front_end_takes_filament_one_as_default(&self) -> bool {
        false
    }

    fn front_end_maps_filaments_to_nozzles(&self) -> bool {
        false
    }

    fn last_filament(&self) -> i32 {
        255
    }

    fn front_end_filament_map_rules(&self) -> Option<::libslic3r::app_slice::FilamentMapRules> {
        // cli_flag_support.cpp: a plate of Snapmaker Orca carries no map
        None
    }

    fn filament_has_extruder_variants(&self) -> bool {
        false
    }

    /// Its mixed filaments (MixedFilament.cpp) are not places in the list: they are numbered after the last one.
    fn filament_slots_can_be_mixed(&self) -> bool {
        false
    }

    fn filaments_select_nozzle_diameter(&self) -> bool {
        false
    }

    /// It has no FilamentGroup.cpp of this kind: nothing asks.
    fn filament_group_knows_nozzle_capacity(&self) -> bool {
        false
    }

    /// It has no `reorder_filaments_for_multi_nozzle_extruder`: nothing asks.
    fn layers_without_nozzle_keep_their_filaments(&self) -> bool {
        false
    }

    /// Nor does anything ask this.
    fn nozzles_after_the_last_used_ascend(&self) -> bool {
        false
    }

    /// Gate TRIM_FILAMENTS_FOR_SWITCH (`=0`: the project keeps all its filaments, as before).
    fn front_end_trims_filaments_for_switch(&self) -> Option<::libslic3r::engine::TrimFilamentsForSwitch> {
        ::libslic3r::faithful_gate("TRIM_FILAMENTS_FOR_SWITCH").then_some(front_end::trim_filaments_for_switch::trim_filaments_for_switch)
    }

    fn front_end_disables_unused_prime_tower(&self) -> bool {
        false
    }

    fn front_end_states_filament_volume_in_cm3(&self) -> bool {
        false
    }

    fn front_end_puts_towers_inside_plate(&self) -> bool {
        false
    }

    /// BuildVolume.hpp:36 at bac6fd5: the constructor takes one printable area.
    fn front_end_prime_tower_box(&self, model: &::libslic3r::model::Model, config: &DynamicPrintConfig, plate_index: usize, bed: &::libslic3r::app_slice::TowerBed) -> Option<::libslic3r::app_slice::PrimeTowerBox> {
        front_end::prime_tower_box(model, config, plate_index, bed.smooth_timelapse)
    }

    fn front_end_checks_extruder_areas(&self) -> bool {
        false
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

    fn ids_of_a_model_file(&self) -> (usize, usize) {
        (18, 25)
    }

    fn texture_displacement_layers(&self) -> usize {
        0
    }

    fn orient_rules(&self) -> ::libslic3r::orient::OrientRules {
        ::libslic3r::orient::OrientRules::DEFAULT_PARAMS
    }

    fn simplify_keeps_link_condition(&self) -> bool {
        false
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

    /// PrintObject.cpp:3333
    fn model_object_max_z(&self, object: &::libslic3r::model::ModelObject) -> f64 {
        model::max_z(object, |row, p| row[0] * p[0] + (row[1] * p[1] + row[2] * p[2]))
    }

    fn object_slice_z_offset(&self, _region_configs: &[::libslic3r::print_config::config_def::DynamicPrintConfig]) -> Option<f64> {
        None
    }

    /// PrintObject.cpp:574-594.
    fn print_object_ironing(&self, this: &mut ::libslic3r::print_object::PrintObject) -> ::libslic3r::Result<()> {
        fill::print_object_ironing(this)
    }

    /// Print.cpp:1606-2184.
    fn print_validate(
        &self,
        this: &::libslic3r::print::Print,
        warnings: Option<&mut Vec<::libslic3r::print_base::StringObjectException>>,
    ) -> ::libslic3r::print_base::StringObjectException {
        let mut warning = ::libslic3r::print_base::StringObjectException::default();
        let error = print::validate::validate(this, &mut warning);
        // The C++ hands back one warning.
        if let Some(warnings) = warnings.filter(|_| !warning.string.is_empty()) {
            warnings.push(warning);
        }
        error
    }

    /// Print.cpp:1617-1627. A single object is checked too.
    fn print_by_object_collisions(
        &self,
        model: &::libslic3r::model::Model,
        config: &::libslic3r::print_config::config_def::DynamicPrintConfig,
        several_objects: bool,
    ) -> (Vec<::libslic3r::geometry::Polygon>, Vec<(::libslic3r::geometry::Polygon, f32)>) {
        let _ = several_objects;
        let collisions = print::validate::by_object_collisions(model, config);
        (collisions.polygons, collisions.height_polygons)
    }

    /// Print.cpp:992-1035.
    fn layered_print_has_collisions(&self) -> bool {
        false
    }

    fn print_extruders(&self, print: &::libslic3r::print::faithful::Print, conside_custom_gcode: bool) -> Vec<u32> {
        print::applied::extruders(print, conside_custom_gcode)
    }

    /// Print.cpp:2538-2546
    fn print_estimate_curled_extrusions(&self, this: &mut ::libslic3r::print::Print) -> ::libslic3r::Result<()> {
        support::support_spots_generator::estimate_curled_extrusions(this)
    }

    fn print_contour_z(&self, _this: &mut ::libslic3r::print::Print) -> ::libslic3r::Result<()> {
        Ok(())
    }

    /// Print.cpp:2630-2645
    fn print_process_wipe_tower(&self, this: &mut ::libslic3r::print::Print) -> ::libslic3r::Result<()> {
        print::process_wipe_tower(this)
    }

    /// Print.cpp:2646-2727
    fn print_process_skirt_brim(&self, this: &mut ::libslic3r::print::Print) -> ::libslic3r::Result<()> {
        print::process_skirt_brim(this)
    }

    /// Brim.cpp:1707-1771.
    fn print_object_has_brim(&self, config: &DynamicPrintConfig, object: &::libslic3r::model::ModelObject) -> bool {
        print_object::object_has_brim(config, object)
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

    fn chain_segments_exact(&self) -> Option<::libslic3r::engine::ChainSegments> {
        None
    }

    /// Slicing.cpp:62-181.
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
        let _ = (layer_grid_subdivision, layer_grid_multiplier, single_diameter_layering_nozzle);
        slicing::create_from_config(print_config, object_config, object_height, object_extruders, object_shrinkage_compensation)
    }

    fn filaments_compensate_shrinkage(&self, full_config: &::libslic3r::print_config::config_def::DynamicPrintConfig) -> bool {
        print::applied::filaments_compensate_shrinkage(full_config)
    }

    /// Print.cpp:3683-3697.
    fn print_shrinkage_compensation(&self, print: &::libslic3r::print::faithful::Print) -> ::libslic3r::geometry::geometry::Vec3d {
        print::applied::shrinkage_compensation(print.config(), &print::applied::extruders(print, false))
    }

    /// Slicing.cpp:185-260.
    fn layer_height_profile_from_ranges(&self, slicing_params: &::libslic3r::slicing::SlicingParams, layer_config_ranges: &::libslic3r::model::TLayerConfigRanges) -> Vec<f64> {
        slicing::layer_height_profile_from_ranges(slicing_params, layer_config_ranges)
    }

    /// Slicing.cpp:746-807.
    fn generate_object_layers(&self, slicing_params: &::libslic3r::slicing::SlicingParams, layer_height_profile: &[f64], is_precise_z_height: bool) -> Vec<f64> {
        slicing::generate_object_layers(slicing_params, layer_height_profile, is_precise_z_height)
    }

    /// PrintObject.cpp:3873-3981.
    fn update_layer_height_profile(
        &self,
        model_object: &::libslic3r::model::ModelObject,
        slicing_parameters: &::libslic3r::slicing::SlicingParams,
        layer_height_profile: &mut Vec<f64>,
        out_nozzle_range_reset: &mut bool,
        print_object: Option<(&::libslic3r::print::faithful::Print, &::libslic3r::print::faithful::PrintObject)>,
    ) -> bool {
        let _ = out_nozzle_range_reset;
        print_object::update_layer_height_profile(model_object, slicing_parameters, layer_height_profile, print_object)
    }

    fn filaments_may_change_layer_heights(&self, config: &::libslic3r::print_config::config_def::DynamicPrintConfig) -> bool {
        print_object::may_change_layer_heights(config)
    }

    /// PrintObject.cpp:4438-4449.
    fn print_object_generate_support_material(
        &self,
        this: &mut ::libslic3r::print::faithful::PrintObject,
        idx: usize,
        print: &::libslic3r::print::faithful::Print,
        fill_factory: &dyn ::libslic3r::support::support_common::SupportFillFactory,
    ) -> ::libslic3r::Result<()> {
        // The support code makes Snapmaker Orca's own fillers (FillBase.cpp:41-79), not the ones it is handed.
        let _ = fill_factory;
        support::generate_support_material(this, idx, print, &support::support_common::FillFactory)
    }

    /// LayerRegion.cpp `LayerRegion::simplify_path()`
    fn path_is_fitted_with_arcs(&self, print_config: &::libslic3r::print_config::PrintConfig, _role: ::libslic3r::extrusion_entity::ExtrusionRole) -> bool {
        print_config.arc_fitting_enabled
    }

    /// Support/SupportMaterial.cpp:2940-3041.
    fn tree_support_rules(&self) -> ::libslic3r::engine::TreeSupportRules {
        ::libslic3r::engine::TreeSupportRules {
            lost_branches_are_marked: true,          // TreeSupport3D.cpp:1983-1986 and 2041-2043
            smallest_placeable_areas_are_kept: true, // TreeModelVolumes.hpp:59-72
            ..Default::default()
        }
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
        support::support_material::trim_support_layers_by_object(this, object, support_layers, gap_extra_above, gap_extra_below, gap_xy, layer_storage)
    }

    /// GCode.cpp:9004-9018: a support travel inside one of `support_islands`, or inside one of `base_areas` of a tree support
    /// layer (`support_type == stInnerTree`), is not retracted. Only TreeSupport.cpp's draw_circles() writes `base_areas`,
    /// and only on the layers of `add_tree_support_layer()` (stInnerTree), so the base areas of every layer are the ones
    /// the C++ reads.
    fn support_layer_live_islands(&self, support_layer: &::libslic3r::print::faithful::SupportLayer) -> ::libslic3r::geometry::ExPolygons {
        let mut islands = support_layer.support_islands.clone();
        islands.extend(support_layer.base_areas.iter().cloned());
        islands
    }

    fn detect_overhangs_for_lift_registers_supports(&self) -> bool {
        // PrintObject.cpp:605-635: the overhangs of the object layers alone; no support layer is added.
        false
    }

    fn detect_overhangs_for_lift_line_width(&self, object: &::libslic3r::print_object::PrintObject) -> f64 {
        // PrintObject.cpp:608-609
        use crate::config_access::ConfigAccess;
        let nozzle_diameter = object.print_config.engine_options.get().float_at("nozzle_diameter", 0);
        object.config.engine_options.get().float_or_percent("line_width").get_abs_value(nozzle_diameter)
    }

    fn refines_zero_gap_contacts(&self) -> bool {
        // No such step; `detect_surfaces_type()` decides (PrintObject.cpp).
        false
    }

    fn rounded_extrusion_diameter(&self, area: f32) -> f32 {
        // Flow.cpp:175
        (area as f64 / std::f64::consts::PI).sqrt() as f32
    }

    fn lightning_distance_field_box_holds_samples(&self) -> bool {
        false
    }

    fn lightning_tree_rng_seed(&self, _root: &::libslic3r::geometry::Point) -> Option<u64> {
        None
    }

    fn lightning_distance_field_overhang_areas(&self, current_overhang: &[::libslic3r::geometry::Polygon], cell_size: ::libslic3r::Coord) -> ::libslic3r::geometry::ExPolygons {
        // Fill/Lightning/DistanceField.cpp:46 `offset2_ex(union_ex(current_overhang), -m_cell_size / 2, m_cell_size / 2)`, with
        // Clipper; the deltas are floats.
        clipper_utils::offset2_ex(clipper_utils::union_ex_polygons(current_overhang).as_slice(), (-cell_size / 2) as f32, (cell_size / 2) as f32)
    }

    /// Print.cpp:2745-2788.
        fn export_gcode(&self, print: &::libslic3r::print::Print, output_path: &std::path::Path) -> ::libslic3r::Result<()> {
        print::export_gcode(print, output_path)
    }

    fn keeps_own_options(&self) -> bool {
        true
    }

    fn shared_settings(&self, config: &::libslic3r::print_config::config_def::DynamicPrintConfig) -> Vec<(&'static str, String)> {
        shared_settings::shared_settings(config)
    }

    fn arrange(
        &self, items: &mut ::libslic3r::arrange::ArrangePolygons, excludes: &::libslic3r::arrange::ArrangePolygons,
        bed: &::libslic3r::geometry::Points, params: &::libslic3r::arrange::ArrangeParams,
    ) {
        arrange::arrange(items, excludes, bed, params, arrange::RULES);
    }

    fn arrange_update_params_and_items(
        &self, config: &::libslic3r::print_config::config_def::DynamicPrintConfig, selected: &mut ::libslic3r::arrange::ArrangePolygons,
        unselected: &mut ::libslic3r::arrange::ArrangePolygons, params: &mut ::libslic3r::arrange::ArrangeParams,
    ) -> ::libslic3r::geometry::Points {
        arrange::update_params_and_items(config, &arrange::get_bed_shape(config), selected, unselected, params)
    }

    fn get_arrange_polys(&self, model: &::libslic3r::model::Model, instances: &mut Vec<(usize, usize)>) -> ::libslic3r::arrange::ArrangePolygons {
        arrange::get_arrange_polys(model, instances, print::volume_extruders, false)
    }

    fn arrange_update_params(&self, params: &mut ::libslic3r::arrange::ArrangeParams, config: &::libslic3r::print_config::config_def::DynamicPrintConfig, _selected: &::libslic3r::arrange::ArrangePolygons) {
        arrange::update_arrange_params(params, arrange::get_real_skirt_dist(config));
    }

    fn arrange_update_selected_items(&self, selected: &mut ::libslic3r::arrange::ArrangePolygons, config: &::libslic3r::print_config::config_def::DynamicPrintConfig, params: &mut ::libslic3r::arrange::ArrangeParams) {
        arrange::update_selected_items_inflation(selected, &arrange::get_bed_shape(config), params);
    }

    fn arrange_update_unselected_items(&self, unselected: &mut ::libslic3r::arrange::ArrangePolygons, _config: &::libslic3r::print_config::config_def::DynamicPrintConfig, params: &::libslic3r::arrange::ArrangeParams) {
        arrange::update_unselected_items_inflation(unselected, params, params.cleareance_radius, (params.bed_shrink_x, params.bed_shrink_y));
    }

    fn arrange_shrunk_bed(&self, config: &::libslic3r::print_config::config_def::DynamicPrintConfig, params: &::libslic3r::arrange::ArrangeParams) -> ::libslic3r::geometry::Points {
        arrange::get_shrink_bedpts(&arrange::get_bed_shape(config), params)
    }

    fn arrange_tells_packed_items(&self) -> bool {
        true
    }

    fn arrange_bed_shrink(&self, is_seq_print: bool) -> f32 {
        arrange::bed_shrink(is_seq_print)
    }

    fn extruder_clearance_radius_key(&self) -> &'static str {
        "extruder_clearance_radius"
    }

    fn get_instance_arrange_poly(
        &self, object: &::libslic3r::model::ModelObject, instance: &::libslic3r::model::ModelInstance,
        config: &::libslic3r::print_config::config_def::DynamicPrintConfig,
    ) -> ::libslic3r::arrange::ArrangePolygon {
        arrange::get_instance_arrange_poly(object, instance, config, print::volume_extruders, false)
    }

    fn apply_arrange_result(&self, object: &mut ::libslic3r::model::ModelObject, instance: usize, offs: &::libslic3r::geometry::geometry::Vec2d, rotation: f64) {
        arrange::apply_arrange_result(object, instance, offs, rotation);
    }

    fn front_end_arrange_tower(
        &self, model: &::libslic3r::model::Model, config: &::libslic3r::print_config::config_def::DynamicPrintConfig, _plate_index: usize,
        sliced_filaments: usize, plate_box: &::libslic3r::bounding_box::BoundingBoxf3, exclude_boxes: &[::libslic3r::bounding_box::BoundingBoxf],
    ) -> Option<::libslic3r::app_slice::ArrangeTower> {
        Some(front_end::arrange_tower(model, config, sliced_filaments, plate_box, exclude_boxes))
    }

    fn front_end_project_towers(
        &self, job: &::libslic3r::app_slice::cli_plate_plan::ProjectTowers<'_>, config: &mut ::libslic3r::print_config::config_def::DynamicPrintConfig,
    ) -> Option<Vec<(usize, ::libslic3r::app_slice::cli_plate_plan::PlacedTower)>> {
        Some(front_end::project_towers(job, config))
    }

    fn front_end_assemble_tower(
        &self, global_model: &::libslic3r::model::Model, config: &mut ::libslic3r::print_config::config_def::DynamicPrintConfig, plate_index: usize,
        filaments: usize, plate_size: (i32, i32),
    ) -> Option<::libslic3r::app_slice::cli_plate_plan::PlacedTower> {
        Some(front_end::assemble_tower(global_model, config, plate_index, filaments, plate_size))
    }

    /// Model.cpp:3365-3367
    fn obj_vertex_colors_leave_unpainted(&self, corners: [i32; 3], first_extruder_id: Option<u8>) -> bool {
        corners.iter().all(|&filament| first_extruder_id.is_some_and(|first| filament == i32::from(first)))
    }

    /// Model.cpp:3455
    fn obj_face_color_leaves_unpainted(&self, filament_id: i32, first_extruder_id: Option<u8>) -> bool {
        first_extruder_id.is_some_and(|first| filament_id == i32::from(first))
    }

    fn front_end_assemble_tower_inside_plate(
        &self, model: &::libslic3r::model::Model, config: &mut ::libslic3r::print_config::config_def::DynamicPrintConfig, plate_index: usize,
    ) -> bool {
        front_end::assemble_tower_inside_plate(model, config, plate_index);
        true
    }

    fn front_end_keeps_empty_plates_between(&self) -> bool {
        // PartPlate.cpp 6018-6037 of OrcaSlicer, the same here
        true
    }

    fn conflict_check_copies(&self) -> ::libslic3r::engine::ConflictCheckCopies {
        // ConflictChecker.cpp `find_inter_of_lines_in_diff_objs`: `obj->instances().front().shift`
        ::libslic3r::engine::ConflictCheckCopies::First
    }

    fn conflict_check_skips_own_layer_heights(&self) -> bool {
        // Print.cpp 2735-2743
        true
    }

    /// ConflictChecker.cpp 277-302: `line_intersect()` knows crossings only.
    fn conflict_check_overlapping_lines(&self) -> bool {
        false
    }

    fn shared_objects_have_same_layer_heights(&self) -> bool {
        // Print.cpp 2417-2458: neither is compared
        false
    }
    fn object_heights_of_every_vertex(&self) -> bool {
        // Model.cpp 1645-1673
        true
    }
    fn tree_support_errors_are_printed(&self) -> bool {
        // TreeSupportCommon.hpp 604-606
        true
    }

    fn tree_support_coverage_is_checked(&self) -> bool {
        // PrintObject.cpp has no such check
        false
    }

    fn stl_binary_by_facet_count(&self) -> bool {
        // admesh/stlinit.cpp 74-80: the bytes alone decide.
        false
    }

    fn stl_nearby_check_needs_tolerance(&self) -> bool {
        // admesh/connect.cpp 481-505
        false
    }

    fn split_keeps_other_volumes(&self) -> bool {
        // Model.cpp 2160-2382
        ::libslic3r::faithful_gate("SNAPMAKER_SPLIT_KEEPS_OTHER_VOLUMES")
    }

    fn assembled_instance_takes_plate_scale(&self) -> bool {
        // Model.hpp 1307
        !::libslic3r::faithful_gate("ASSEMBLED_INSTANCE_AS_READ")
    }

    fn mesh_stats_count_non_manifold_edges(&self) -> bool {
        // TriangleMesh.cpp 59-68 of OrcaSlicer, the same here
        !::libslic3r::faithful_gate("ORCA_MESH_STATS")
    }

    /// This crate follows Snapmaker Orca from before those changes of Bambu Studio: none is in.
    fn pin_7aff212(&self, gate: &'static str) -> bool {
        let _ = gate;
        false
    }
}

/// The value a program installs.
pub static ENGINE: SnapmakerOrca = SnapmakerOrca;

/// Makes this process slice as Snapmaker Orca. A program calls it once, before it uses `libslic3r`.
pub fn install() -> Result<(), AlreadyInstalled> {
    ::libslic3r::engine::install(&ENGINE)
}
