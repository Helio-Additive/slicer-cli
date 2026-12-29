//! Preset.cpp: the settings a preset of each kind holds, and a collection of presets as the load of a project uses it.

use crate::preset_list::{self, ListedPreset};
use crate::config_access::ConfigAccess;
use crate::preset_bundle::SystemPresets;
use crate::print_config::flow_variant::{flow_support_key, is_filament_flow_variant_option, ConfigFlowDomain, PROCESS_FLOW_VARIANT_OPTIONS};
use libslic3r::config::{CfgResult, ConfigBase, ConfigOption, ConfigOptionResolver, ConfigOptionString, ConfigOptionStrings};
use libslic3r::print_config::config_def::{print_config_def, static_print_config_defaults, DynamicPrintConfig};
use libslic3r::semver::Semver;
use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;
use std::rc::Rc;

/// Preset.cpp:928-996 `s_Preset_print_options`
#[rustfmt::skip]
const PRINT_OPTIONS: [&str; 334] = [
    "layer_height", "initial_layer_print_height", "wall_loops", "alternate_extra_wall", "slice_closing_radius", "spiral_mode", "spiral_mode_smooth",
    "spiral_mode_max_xy_smoothing", "spiral_starting_flow_ratio", "spiral_finishing_flow_ratio", "slicing_mode", "top_shell_layers",
    "top_shell_thickness", "top_surface_density", "bottom_surface_density", "bottom_shell_layers", "bottom_shell_thickness",
    "top_color_penetration_layers", "bottom_color_penetration_layers", "extra_perimeters_on_overhangs", "ensure_vertical_shell_thickness",
    "reduce_crossing_wall", "detect_thin_wall", "detect_overhang_wall", "overhang_reverse", "overhang_reverse_threshold",
    "overhang_reverse_internal_only", "wall_direction", "seam_position", "staggered_inner_seams", "wall_sequence", "is_infill_first",
    "sparse_infill_density", "fill_multiline", "sparse_infill_pattern", "lateral_lattice_angle_1", "lateral_lattice_angle_2",
    "infill_overhang_angle", "top_surface_pattern", "bottom_surface_pattern", "infill_direction", "solid_infill_direction",
    "counterbore_hole_bridging", "infill_shift_step", "sparse_infill_rotate_template", "solid_infill_rotate_template", "symmetric_infill_y_axis",
    "skeleton_infill_density", "infill_lock_depth", "skin_infill_depth", "skin_infill_density", "align_infill_direction_to_model",
    "extra_solid_infills", "minimum_sparse_infill_area", "reduce_infill_retraction", "internal_solid_infill_pattern", "gap_fill_target",
    "ironing_type", "ironing_pattern", "ironing_flow", "ironing_speed", "ironing_spacing", "ironing_angle", "ironing_inset", "support_ironing",
    "support_ironing_pattern", "support_ironing_flow", "support_ironing_spacing", "max_travel_detour_distance", "fuzzy_skin",
    "fuzzy_skin_thickness", "fuzzy_skin_point_distance", "fuzzy_skin_first_layer", "fuzzy_skin_noise_type", "fuzzy_skin_mode", "fuzzy_skin_scale",
    "fuzzy_skin_octaves", "fuzzy_skin_persistence", "max_volumetric_extrusion_rate_slope", "max_volumetric_extrusion_rate_slope_segment_length",
    "extrusion_rate_smoothing_external_perimeter_only", "inner_wall_speed", "outer_wall_speed", "sparse_infill_speed",
    "internal_solid_infill_speed", "top_surface_speed", "support_speed", "support_object_xy_distance", "support_object_first_layer_gap",
    "support_interface_speed", "bridge_speed", "internal_bridge_speed", "gap_infill_speed", "travel_speed", "travel_speed_z", "initial_layer_speed",
    "outer_wall_acceleration", "initial_layer_acceleration", "top_surface_acceleration", "default_acceleration", "skirt_type", "skirt_loops",
    "skirt_speed", "min_skirt_length", "skirt_distance", "skirt_start_angle", "skirt_height", "single_loop_draft_shield", "draft_shield",
    "brim_width", "brim_object_gap", "brim_type", "brim_ears_max_angle", "brim_ears_detection_length", "enable_support", "support_type",
    "support_threshold_angle", "support_threshold_overlap", "enforce_support_layers", "raft_layers", "raft_first_layer_density",
    "raft_first_layer_expansion", "raft_contact_distance", "raft_expansion", "support_base_pattern", "support_base_pattern_spacing",
    "support_expansion", "support_style", "independent_support_layer_height", "support_angle", "support_interface_top_layers",
    "support_interface_bottom_layers", "support_interface_pattern", "support_interface_spacing", "support_interface_loop_pattern",
    "support_interface_min_area", "support_top_z_distance", "support_on_build_plate_only", "support_critical_regions_only", "bridge_no_support",
    "thick_bridges", "thick_internal_bridges", "dont_filter_internal_bridges", "enable_extra_bridge_layer", "max_bridge_length", "print_sequence",
    "print_order", "support_remove_small_overhang", "filename_format", "wall_filament", "support_bottom_z_distance", "sparse_infill_filament",
    "solid_infill_filament", "support_filament", "support_interface_filament", "support_interface_not_for_body", "ooze_prevention",
    "standby_temperature_delta", "preheat_time", "delta_temperature", "preheat_steps", "interface_shells", "line_width", "initial_layer_line_width",
    "inner_wall_line_width", "outer_wall_line_width", "sparse_infill_line_width", "internal_solid_infill_line_width", "skin_infill_line_width",
    "skeleton_infill_line_width", "top_surface_line_width", "support_line_width", "infill_wall_overlap", "top_bottom_infill_wall_overlap",
    "external_infill_margin", "bridge_flow", "internal_bridge_flow", "elefant_foot_compensation", "elefant_foot_compensation_layers",
    "xy_contour_compensation", "xy_hole_compensation", "resolution", "enable_prime_tower", "prime_tower_width", "prime_tower_brim_width",
    "prime_volume", "prime_tower_brim_chamfer", "prime_tower_brim_chamfer_max_width", "enable_tower_interface_features",
    "enable_tower_interface_cooldown_during_tower", "wipe_tower_no_sparse_layers", "compatible_printers", "compatible_printers_condition",
    "inherits", "flush_into_infill", "flush_into_objects", "flush_into_support", "tree_support_branch_angle", "tree_support_angle_slow",
    "tree_support_wall_count", "tree_support_top_rate", "tree_support_branch_distance", "tree_support_tip_diameter", "tree_support_branch_diameter",
    "tree_support_branch_diameter_angle", "detect_narrow_internal_solid_infill", "gcode_add_line_number", "enable_arc_fitting", "precise_z_height",
    "infill_combination", "infill_combination_max_layer_height", "support_bottom_interface_spacing", "enable_overhang_speed",
    "slowdown_for_curled_perimeters", "overhang_1_4_speed", "overhang_2_4_speed", "overhang_3_4_speed", "overhang_4_4_speed",
    "overhang_totally_speed", "initial_layer_infill_speed", "only_one_wall_top", "timelapse_type", "wall_generator", "wall_transition_length",
    "wall_transition_filter_deviation", "wall_transition_angle", "wall_distribution_count", "min_feature_size", "min_bead_width", "post_process",
    "min_length_factor", "small_perimeter_speed", "small_perimeter_threshold", "bridge_angle", "internal_bridge_angle", "filter_out_gap_fill",
    "travel_acceleration", "first_layer_travel_acceleration", "travel_short_distance_acceleration", "inner_wall_acceleration",
    "min_width_top_surface", "default_jerk", "outer_wall_jerk", "inner_wall_jerk", "infill_jerk", "top_surface_jerk", "initial_layer_jerk",
    "travel_jerk", "first_layer_travel_jerk", "default_junction_deviation", "top_solid_infill_flow_ratio", "bottom_solid_infill_flow_ratio",
    "only_one_wall_first_layer", "print_flow_ratio", "seam_gap", "role_based_wipe_speed", "wipe_speed", "accel_to_decel_enable",
    "accel_to_decel_factor", "wipe_on_loops", "wipe_before_external_loop", "bridge_density", "internal_bridge_density", "precise_outer_wall",
    "bridge_acceleration", "sparse_infill_acceleration", "internal_solid_infill_acceleration", "tree_support_adaptive_layer_height",
    "tree_support_auto_brim", "tree_support_brim_width", "gcode_comments", "gcode_label_objects", "initial_layer_travel_speed", "exclude_object",
    "slow_down_layers", "infill_anchor", "infill_anchor_max", "initial_layer_min_bead_width", "make_overhang_printable",
    "make_overhang_printable_angle", "make_overhang_printable_hole_size", "notes", "wipe_tower_cone_angle", "wipe_tower_extra_spacing",
    "wipe_tower_max_purge_speed", "local_z_wipe_tower_purge_lines", "wipe_tower_wall_type", "wipe_tower_extra_rib_length", "wipe_tower_rib_width",
    "wipe_tower_fillet_wall", "wipe_tower_filament", "wiping_volumes_extruders", "wipe_tower_bridging", "wipe_tower_extra_flow",
    "single_extruder_multi_material_priming", "wipe_tower_rotation_angle", "wipe_tower_wall_gap", "prime_tower_enable_framework",
    "tree_support_branch_distance_organic", "tree_support_branch_diameter_organic", "tree_support_branch_angle_organic",
    "tree_support_transition_layers", "support_transition_perimeter", "support_transition_speed", "support_transition_flow_ratio",
    "hole_to_polyhole", "hole_to_polyhole_threshold", "hole_to_polyhole_twisted", "mmu_segmented_region_max_width",
    "mmu_segmented_region_interlocking_depth", "small_area_infill_flow_compensation", "small_area_infill_flow_compensation_model",
    "seam_slope_type", "seam_slope_conditional", "scarf_angle_threshold", "scarf_joint_speed", "scarf_joint_flow_ratio", "seam_slope_start_height",
    "seam_slope_entire_loop", "seam_slope_min_length", "seam_slope_steps", "seam_slope_inner_walls", "scarf_overhang_threshold",
    "interlocking_beam", "interlocking_orientation", "interlocking_beam_layer_count", "interlocking_depth", "interlocking_boundary_avoidance",
    "interlocking_beam_width", "dithering_local_z_mode", "dithering_local_z_whole_objects", "dithering_local_z_infill",
    "calib_flowrate_topinfill_special_order", "process_flow_support",
];

/// Preset.cpp:998-1035 `s_Preset_filament_options`
#[rustfmt::skip]
const FILAMENT_OPTIONS: [&str; 113] = [
    "default_filament_colour", "required_nozzle_HRC", "filament_diameter", "pellet_flow_coefficient", "filament_type", "filament_soluble",
    "filament_is_support", "filament_max_volumetric_speed", "filament_flow_ratio", "filament_density", "filament_adhesiveness_category",
    "filament_cost", "filament_minimal_purge_on_wipe_tower", "nozzle_temperature", "nozzle_temperature_initial_layer", "cool_plate_temp",
    "textured_cool_plate_temp", "eng_plate_temp", "hot_plate_temp", "textured_plate_temp", "cool_plate_temp_initial_layer",
    "textured_cool_plate_temp_initial_layer", "eng_plate_temp_initial_layer", "hot_plate_temp_initial_layer", "textured_plate_temp_initial_layer",
    "supertack_plate_temp_initial_layer", "supertack_plate_temp", "graphic_effect_plate_temp", "graphic_effect_plate_temp_initial_layer",
    "temperature_vitrification", "filament_is_high_temperature", "reduce_fan_stop_start_freq", "dont_slow_down_outer_wall",
    "slow_down_for_layer_cooling", "cooling_slowdown_logic", "cooling_perimeter_transition_distance", "fan_min_speed", "fan_max_speed",
    "enable_overhang_bridge_fan", "overhang_fan_speed", "overhang_fan_threshold", "overhang_threshold_participating_cooling",
    "close_fan_the_first_x_layers", "full_fan_speed_layer", "fan_cooling_layer_time", "slow_down_layer_time", "slow_down_min_speed",
    "filament_start_gcode", "filament_end_gcode", "activate_air_filtration", "during_print_exhaust_fan_speed", "complete_print_exhaust_fan_speed",
    "filament_retraction_length", "filament_z_hop", "filament_z_hop_types", "filament_retract_lift_above", "filament_retract_lift_below",
    "filament_retract_lift_enforce", "filament_retraction_speed", "filament_deretraction_speed", "filament_retract_restart_extra",
    "filament_retraction_minimum_travel", "filament_retract_when_changing_layer", "filament_wipe", "filament_retract_before_wipe",
    "filament_retract_length_toolchange", "filament_retract_restart_extra_toolchange", "filament_vendor", "compatible_prints",
    "compatible_prints_condition", "compatible_printers", "compatible_printers_condition", "inherits", "filament_wipe_distance",
    "additional_cooling_fan_speed", "nozzle_temperature_range_low", "nozzle_temperature_range_high", "enable_pressure_advance", "pressure_advance",
    "adaptive_pressure_advance", "adaptive_pressure_advance_model", "adaptive_pressure_advance_overhangs", "adaptive_pressure_advance_bridges",
    "chamber_temperature", "filament_shrink", "filament_shrinkage_compensation_z", "support_material_interface_fan_speed",
    "internal_bridge_fan_speed", "filament_notes", "ironing_fan_speed", "filament_loading_speed", "filament_loading_speed_start",
    "filament_unloading_speed", "filament_unloading_speed_start", "filament_toolchange_delay", "filament_cooling_moves",
    "filament_stamping_loading_speed", "filament_stamping_distance", "filament_cooling_initial_speed", "filament_cooling_final_speed",
    "filament_ramming_parameters", "filament_multitool_ramming", "filament_multitool_ramming_volume", "filament_multitool_ramming_flow",
    "activate_chamber_temp_control", "filament_long_retractions_when_cut", "filament_retraction_distances_when_cut", "idle_temperature",
    "filament_tower_ironing_area", "filament_tower_interface_pre_extrusion_dist", "filament_tower_interface_pre_extrusion_length",
    "filament_tower_interface_print_temp", "filament_flow_support",
];

/// Preset.cpp:1037-1046 `s_Preset_machine_limits_options`
#[rustfmt::skip]
const MACHINE_LIMITS_OPTIONS: [&str; 21] = [
    "machine_max_acceleration_extruding", "machine_max_acceleration_retracting", "machine_max_acceleration_travel", "machine_max_acceleration_x",
    "machine_max_acceleration_y", "machine_max_acceleration_z", "machine_max_acceleration_e", "machine_max_speed_x", "machine_max_speed_y",
    "machine_max_speed_z", "machine_max_speed_e", "machine_min_extruding_rate", "machine_min_travel_rate", "machine_max_jerk_x",
    "machine_max_jerk_y", "machine_max_jerk_z", "machine_max_jerk_e", "machine_max_junction_deviation", "resonance_avoidance",
    "min_resonance_avoidance_speed", "max_resonance_avoidance_speed",
];

/// Preset.cpp:1048-1070 `s_Preset_printer_options`
#[rustfmt::skip]
const PRINTER_OPTIONS: [&str; 92] = [
    "printer_technology", "printable_area", "bed_exclude_area", "bed_custom_texture", "bed_custom_model", "gcode_flavor", "fan_kickstart",
    "fan_speedup_time", "fan_speedup_overhangs", "single_extruder_multi_material", "manual_filament_change", "machine_start_gcode",
    "machine_end_gcode", "before_layer_change_gcode", "printing_by_object_gcode", "layer_change_gcode", "time_lapse_gcode", "change_filament_gcode",
    "change_extrusion_role_gcode", "printer_model", "printer_variant", "printable_height", "extruder_clearance_radius",
    "extruder_clearance_height_to_lid", "extruder_clearance_height_to_rod", "nozzle_height", "default_print_profile", "inherits", "silent_mode",
    "scan_first_layer", "machine_load_filament_time", "machine_unload_filament_time", "machine_tool_change_time", "tool_change_temprature_wait",
    "time_cost", "machine_pause_gcode", "template_custom_gcode", "nozzle_type", "nozzle_hrc", "auxiliary_fan", "nozzle_volume",
    "upward_compatible_machine", "z_hop_types", "z_hop_when_prime", "travel_slope", "retract_lift_enforce", "support_chamber_temp_control",
    "support_air_filtration", "printer_structure", "best_object_pos", "head_wrap_detect_zone", "host_type", "print_host", "printhost_apikey",
    "bbl_use_printhost", "print_host_webui", "printhost_cafile", "printhost_port", "printhost_authorization_type", "printhost_user",
    "printhost_password", "printhost_ssl_ignore_revoke", "thumbnails", "thumbnails_format", "use_firmware_retraction", "use_relative_e_distances",
    "printer_notes", "cooling_tube_retraction", "cooling_tube_length", "high_current_on_filament_swap", "parking_pos_retraction",
    "extra_loading_move", "purge_in_prime_tower", "enable_filament_ramming", "ramming_line_width_ratio", "enable_change_pressure_when_wiping",
    "ramming_pressure_advance_value", "z_offset", "disable_m73", "preferred_orientation", "emit_machine_limits_to_gcode", "pellet_modded_printer",
    "support_multi_bed_types", "default_bed_type", "bed_mesh_min", "bed_mesh_max", "bed_mesh_probe_distance", "adaptive_bed_mesh_margin",
    "enable_long_retraction_when_cut", "long_retractions_when_cut", "retraction_distances_when_cut", "printer_flow_support",
];

/// Preset.hpp:104-118 `enum Preset::Type`, the kinds of a filament printer.
#[derive(Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Debug)]
pub enum Type {
    Print,
    Filament,
    Printer,
}

/// Preset.cpp:1160 `const std::vector<std::string>& Preset::print_options()`
pub fn print_options() -> impl Iterator<Item = &'static str> {
    PRINT_OPTIONS.iter().copied()
}

/// Preset.cpp:1161 `const std::vector<std::string>& Preset::filament_options()`
pub fn filament_options() -> impl Iterator<Item = &'static str> {
    FILAMENT_OPTIONS.iter().copied()
}

/// Preset.cpp:1170-1179 `const std::vector<std::string>& Preset::printer_options()`
pub fn printer_options() -> impl Iterator<Item = &'static str> {
    PRINTER_OPTIONS.iter().chain(&MACHINE_LIMITS_OPTIONS).copied().chain(print_config_def().extruder_option_keys().iter().map(String::as_str))
}

/// `config.opt_string(key, true)` for a setting that holds text: its value, empty where the configuration has none.
pub fn string_mut<'a>(config: &'a mut DynamicPrintConfig, key: &str) -> CfgResult<&'a mut String> {
    let opt = config.option_mut(key, true)?.and_then(|opt| opt.as_any_mut().downcast_mut::<ConfigOptionString>());
    Ok(&mut opt.unwrap_or_else(|| panic!("option {key} holds no text")).value)
}

/// `config.option<ConfigOptionStrings>(key, true)->values`
pub fn strings_mut<'a>(config: &'a mut DynamicPrintConfig, key: &str) -> CfgResult<&'a mut Vec<String>> {
    let opt = config.option_mut(key, true)?.and_then(|opt| opt.as_any_mut().downcast_mut::<ConfigOptionStrings>());
    Ok(&mut opt.unwrap_or_else(|| panic!("option {key} holds no list of text")).values)
}

/// The text of `key`, empty where the configuration has none.
pub fn text(config: &DynamicPrintConfig, key: &str) -> String {
    config.option(key).and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionString>()).map(|opt| opt.value.clone()).unwrap_or_default()
}

/// Config.cpp:521-533 `t_config_option_keys ConfigBase::diff(const ConfigBase &other) const`
pub fn diff(this: &DynamicPrintConfig, other: &DynamicPrintConfig) -> CfgResult<Vec<String>> {
    let mut diff = Vec::new();
    for key in this.keys() {
        if let (Some(this_opt), Some(other_opt)) = (this.option(&key), other.option(&key)) {
            if differs(this_opt, other_opt)? {
                diff.push(key);
            }
        }
    }
    Ok(diff)
}

fn differs(a: &dyn ConfigOption, b: &dyn ConfigOption) -> CfgResult<bool> {
    Ok(a.r#type() != b.r#type() || a.operator_ne(b)?)
}

/// Preset.cpp:384-477 `void Preset::normalize(DynamicPrintConfig &config)`
pub fn normalize(config: &mut DynamicPrintConfig) -> CfgResult<()> {
    let count = |config: &DynamicPrintConfig, key: &str| config.option(key).and_then(|opt| opt.as_vector_base()).map(|vec| vec.size());
    let set_missing = |config: &mut DynamicPrintConfig, key: &str| {
        if let Some(default) = static_print_config_defaults("FullPrintConfig").option(key).filter(|_| !config.has(key)) {
            config.set_key_value(key, ConfigOption::clone(default));
        }
    };
    let defaults = static_print_config_defaults("FullPrintConfig");
    let single = config.option("single_extruder_multi_material").is_none_or(|opt| opt.get_bool().unwrap_or(false));
    // Loaded the FFF Printer settings. Verify, that all extruder dependent values have enough values.
    if single {
        if let Some(num_filaments) = count(config, "filament_diameter") {
            crate::print_config::set_num_filaments(config, num_filaments as u32)?;
        }
    } else if let Some(num_extruders) = count(config, "nozzle_diameter") {
        crate::print_config::set_num_extruders(config, num_extruders as u32)?;
    }

    if let Some(num_filaments) = count(config, "filament_diameter") {
        // This config contains single or multiple filament presets.
        let flow_support = count(config, flow_support_key(ConfigFlowDomain::Filament)).unwrap_or(0);
        let step_sizes = config.option("filament_flow_step_size").map(|_| config.ints("filament_flow_step_size"));
        let flow_variant_value_count = match step_sizes {
            // A standalone filament preset is declaration-driven.
            _ if num_filaments == 1 && flow_support > 0 => flow_support,
            Some(sizes) if sizes.len() == num_filaments => sizes.iter().map(|&size| size.max(1) as usize).sum(),
            _ => num_filaments,
        };
        for key in filament_options().filter(|key| !["compatible_prints", "compatible_printers", "filament_flow_support"].contains(key)) {
            set_missing(config, key);
            let expected_size = if is_filament_flow_variant_option(key) { flow_variant_value_count } else { num_filaments };
            enlarge(config, key, expected_size, defaults.option(key))?;
        }
        if config.option("filament_settings_id").is_some() {
            enlarge(config, "filament_settings_id", num_filaments, None)?;
        }
    } else if config.option("layer_height").is_some() {
        // Print config: ensure all expected options exist in the loaded profile.
        print_options().for_each(|key| set_missing(config, key));
        let flow_variant_count = count(config, flow_support_key(ConfigFlowDomain::Process)).unwrap_or(0).max(1);
        for key in PROCESS_FLOW_VARIANT_OPTIONS {
            enlarge(config, key, flow_variant_count, defaults.option(key))?;
        }
    } else if config.option("nozzle_diameter").is_some() {
        // Printer config: ensure all expected options exist in the loaded profile.
        printer_options().for_each(|key| set_missing(config, key));
    }
    libslic3r::print_config::config_def::handle_legacy_sla(config)
}

fn enlarge(config: &mut DynamicPrintConfig, key: &str, size: usize, fill: Option<&dyn ConfigOption>) -> CfgResult<()> {
    match config.option_mut(key, false)?.and_then(|opt| opt.as_vector_base_mut()) {
        Some(vec) if vec.size() < size => vec.resize(size, fill),
        _ => Ok(()),
    }
}

/// Preset.cpp:479-493 `std::string Preset::remove_invalid_keys(DynamicPrintConfig &config, const DynamicPrintConfig &default_config)`
pub fn remove_invalid_keys(config: &mut DynamicPrintConfig, default_config: &DynamicPrintConfig) {
    for key in config.keys() {
        if !default_config.has(&key) {
            config.erase(&key);
        }
    }
}

/// Preset.hpp:121-307 `class Preset`, what the load of a project asks of it.
#[derive(Clone)]
pub struct Preset {
    pub name: String,
    pub config: DynamicPrintConfig,
    pub filament_id: String,
    pub is_default: bool,
    /// One of the engine's own; it has a vendor then.
    pub is_system: bool,
    pub is_external: bool,
    pub is_project_embedded: bool,
}

impl Preset {
    /// `std::string& Preset::inherits()`
    pub fn inherits(&self) -> String {
        text(&self.config, "inherits")
    }

    /// What the lists ask of the printer or process that is edited.
    pub fn for_lists(&self) -> preset_list::EditedPreset<'_> {
        preset_list::EditedPreset { name: &self.name, is_system: self.is_system, config: &self.config }
    }

    /// Preset.hpp `Preset::compatible_printers_condition()`, `Preset::compatible_prints_condition()`
    pub fn condition(&self, key: &str) -> String {
        text(&self.config, key)
    }
}

/// Preset.hpp `class PresetCollection`. The engine's own presets are looked up by their names when they are asked for, not
/// loaded all at once: a name belongs to one preset of a kind.
pub struct PresetCollection {
    r#type: Type,
    system: Rc<SystemPresets>,
    /// `m_presets` without the default preset, as far as it was asked for.
    presets: BTreeMap<String, Preset>,
    default_preset: Preset,
    edited_preset: Preset,
    /// `m_idx_selected`; `None` is the default preset.
    selected: Option<String>,
    /// What the lists of presets show, with the compatibility as it was last updated.
    listed: Option<Vec<ListedPreset>>,
}

/// Preset.hpp: filaments sort by name like every preset.
pub(crate) const GENERIC_FIRST: bool = false;
/// Preset.cpp `update_library_profile_excluded_from`: whether a filament of the library supersedes another of it.
const LIBRARY_SUPERSEDES: bool = false;

impl PresetCollection {
    /// Preset.cpp:1181-1191 with the settings PresetBundle.cpp:240-297 adds to the default preset of a kind.
    pub fn new(r#type: Type, system: Rc<SystemPresets>) -> CfgResult<Self> {
        let config = default_config(r#type)?;
        let name = match r#type {
            Type::Print => "Default Setting",
            Type::Filament => "Default Filament",
            Type::Printer => "Default Printer",
        };
        let default_preset = Preset {
            name: name.to_owned(),
            config,
            filament_id: String::new(),
            is_default: true,
            is_system: false,
            is_external: false,
            is_project_embedded: false,
        };
        Ok(Self { r#type, system, presets: BTreeMap::new(), edited_preset: default_preset.clone(), default_preset, selected: None, listed: None })
    }

    /// The presets a person can pick, in the order of the collection: the engine's own and those of the person.
    pub fn list(&mut self) -> CfgResult<&mut Vec<ListedPreset>> {
        if self.listed.is_none() {
            let mut list = self.system.list(self.r#type);
            list.extend(self.presets.values().filter(|preset| !preset.is_system).map(|preset| ListedPreset::of_config(&preset.name, preset.is_system, &preset.config)));
            preset_list::sort(&mut list, GENERIC_FIRST && self.r#type == Type::Filament);
            preset_list::update_library_profile_excluded_from(&mut list, LIBRARY_SUPERSEDES);
            self.listed = Some(list);
        }
        Ok(self.listed.as_mut().expect("the list was made"))
    }

    /// The presets that are neither the engine's nor its default, in the order of the collection.
    pub fn own_presets(&self) -> impl Iterator<Item = &Preset> {
        self.presets.values().filter(|preset| !preset.is_system && !preset.is_default)
    }

    /// `Preset& PresetCollection::load_preset(path, name, config, select = false)`: a preset beside the engine's own.
    pub fn load_preset(&mut self, preset: Preset) {
        self.presets.insert(preset.name.clone(), preset);
        self.listed = None;
    }

    /// Preset.cpp `bool PresetCollection::select_preset_by_name(name, force = true)` of a preset made visible.
    pub fn select_preset_by_name(&mut self, name: &str) -> CfgResult<bool> {
        let found = self.find_preset_internal(name)?.is_some();
        if found {
            self.select_preset(name);
        }
        Ok(found)
    }

    pub fn default_preset(&self) -> &Preset {
        &self.default_preset
    }

    pub fn get_edited_preset(&self) -> &Preset {
        &self.edited_preset
    }

    pub fn get_edited_preset_mut(&mut self) -> &mut Preset {
        &mut self.edited_preset
    }

    pub fn get_selected_preset(&self) -> &Preset {
        self.selected.as_ref().map_or(&self.default_preset, |name| &self.presets[name])
    }

    pub fn get_selected_preset_name(&self) -> &str {
        &self.get_selected_preset().name
    }

    /// `find_preset_internal(name)` where the preset it finds has that name.
    fn find_preset_internal(&mut self, name: &str) -> CfgResult<Option<&Preset>> {
        if name == self.default_preset.name {
            return Ok(Some(&self.default_preset));
        }
        if !self.presets.contains_key(name) {
            let Some(preset) = self.system.load(self.r#type, name)? else { return Ok(None) };
            self.presets.insert(name.to_owned(), preset);
        }
        Ok(self.presets.get(name))
    }

    /// Preset.cpp:2778-2785 `Preset* PresetCollection::find_preset(name, first_visible_if_not_found = false, real)`: the
    /// edited preset where it is the one selected and `real` is not asked for.
    pub fn find_preset(&mut self, name: &str, real: bool) -> CfgResult<Option<&Preset>> {
        if !real && self.get_selected_preset().name == name {
            return Ok(Some(&self.edited_preset));
        }
        self.find_preset_internal(name)
    }

    /// Preset.cpp:2742-2748 `get_preset_name_renamed`
    pub fn get_preset_name_renamed(&self, old_name: &str) -> Option<String> {
        self.system.renamed(self.r#type, old_name)
    }

    /// desktop_presets.cpp:778-780 `preset_shipped_or_renamed`
    pub fn shipped_or_renamed(&mut self, name: &str) -> CfgResult<bool> {
        Ok(self.find_preset_internal(name)?.is_some() || self.get_preset_name_renamed(name).is_some())
    }

    /// Preset.cpp:3215-3232 `Preset& PresetCollection::select_preset(size_t idx)`
    fn select_preset(&mut self, name: &str) {
        self.selected = self.presets.contains_key(name).then(|| name.to_owned());
        self.edited_preset = self.get_selected_preset().clone();
    }

    /// Preset.cpp:2787-2811 `Preset* PresetCollection::find_preset2(const std::string& name, bool auto_match)`: the name of
    /// the preset it finds.
    pub fn find_preset2(&mut self, name: &str, auto_match: bool) -> CfgResult<Option<String>> {
        if self.find_preset_internal(name)?.is_some() {
            return Ok(Some(name.to_owned()));
        }
        if let Some(renamed) = self.get_preset_name_renamed(name) {
            if self.find_preset_internal(&renamed)?.is_some() {
                return Ok(Some(renamed));
            }
        }
        if auto_match && name.contains("Generic") {
            // One more try, find the most likely preset in OrcaFilamentLibrary
            return self.find_preset2(&generic_of_library(name), false);
        }
        Ok(None)
    }

    /// Preset.cpp:2699-2709 `const Preset *PresetCollection::get_preset_base(const Preset &child) const`: its name.
    fn get_preset_base(&mut self, child: &Preset) -> CfgResult<Option<String>> {
        let mut child = child.clone();
        loop {
            if child.is_system || child.is_default || child.inherits().is_empty() {
                return Ok(Some(child.name));
            }
            let Some(parent) = self.find_preset2(&child.inherits(), true)? else { return Ok(None) };
            let Some(parent) = self.find_preset_internal(&parent)?.cloned() else { return Ok(None) };
            child = parent;
        }
    }

    /// Preset.cpp:2644-2673 `const Preset* PresetCollection::get_selected_preset_parent() const`
    pub fn get_selected_preset_parent(&mut self) -> CfgResult<Option<Preset>> {
        let selected = self.get_selected_preset().clone();
        if self.get_preset_base(&selected)?.as_ref() == Some(&selected.name) {
            return Ok(Some(selected));
        }
        let inherits = self.edited_preset.inherits();
        if inherits.is_empty() {
            return Ok((!selected.is_external).then(|| self.default_preset.clone()));
        }
        if let Some(preset) = self.find_preset(&inherits, false)? {
            return Ok(Some(preset.clone()));
        }
        match self.get_preset_name_renamed(&inherits) {
            Some(renamed) => Ok(self.find_preset_internal(&renamed)?.cloned()),
            None => Ok(None),
        }
    }

    /// Preset.cpp:3182-3212 `dirty_options_without_option_list(edited, reference, option_ignore_list, false)`
    pub fn dirty_options_without_option_list(edited: &Preset, reference: &Preset, option_ignore_list: &[&str]) -> CfgResult<Vec<String>> {
        // Only compares options existing in both configs.
        let mut changed: BTreeSet<String> = diff(&reference.config, &edited.config)?.into_iter().collect();
        // Preset.cpp:2950-2962 `append_missing_nondefault_options`
        for key in edited.config.keys() {
            let Some(edited_opt) = edited.config.option(&key).filter(|_| !reference.config.has(&key)) else { continue };
            let default = print_config_def().get(&key).and_then(|def| def.default_value.as_deref());
            if default.map_or(Ok(true), |default| differs(edited_opt, default))? {
                changed.insert(key);
            }
        }
        // The "compatible_printers" option key is handled differently from the others:
        // It is not mandatory. If the key is missing, it means it is compatible with any printer.
        // If the key exists and it is empty, it means it is compatible with no printer.
        for key in ["compatible_prints", "compatible_printers"] {
            if reference.config.has(key) != edited.config.has(key) {
                changed.insert(key.to_owned());
            }
        }
        Ok(changed.into_iter().filter(|key| !option_ignore_list.contains(&key.as_str())).collect())
    }

    /// Preset.cpp:2086-2337 `PresetCollection::load_external_preset`: a preset of a project over the engine's own. `select`
    /// is `LoadAndSelect::Always`; without it the C++ is asked for `OnlyIfModified`, as no filament loaded before can be a
    /// modified one. Returns the name of the preset.
    ///
    /// `different_settings_list` always holds the keys of `ignore_settings_list`, so the values are always taken over.
    #[allow(clippy::too_many_arguments)]
    pub fn load_external_preset(
        &mut self,
        path: &str,
        original_name: &str,
        combined_config: &DynamicPrintConfig,
        different_settings_list: &BTreeSet<String>,
        select: bool,
        _file_version: &Semver,
        filament_id: &str,
    ) -> CfgResult<String> {
        // The name of the file, derived from the source file name.
        let name = Path::new(path).file_name().map_or(String::new(), |name| name.to_string_lossy().into_owned());
        // Load the preset over a default preset, so that the missing fields are filled in from the default preset.
        let mut cfg = self.default_preset.config.clone();
        // Ignore print connection info from project
        const CONNECTION: [&str; 7] =
            ["print_host", "print_host_webui", "printhost_apikey", "printhost_cafile", "printhost_user", "printhost_password", "printhost_port"];
        let keys: Vec<String> = cfg.keys().into_iter().filter(|key| !CONNECTION.contains(&key.as_str())).collect();
        cfg.apply_only(combined_config, &keys, true)?;
        let mut inherits = string_mut(&mut cfg, "inherits")?.clone();

        // Replace the old system preset's default value with the new system preset's default values.
        let mut found = self.find_preset_internal(original_name)?.map(|preset| preset.name.clone());
        if found.is_none() {
            // Try to match the original_name against the "renamed_from" profile names of loaded system profiles.
            found = self.get_preset_name_renamed(original_name).filter(|_| !original_name.is_empty());
        }
        let source = if !inherits.is_empty() { Some(inherits.clone()) } else { found.clone() };
        if let Some(source) = source {
            let only_system = inherits.is_empty();
            if let Some(source) = self.find_preset_internal(&source)?.filter(|preset| preset.is_system || !only_system) {
                for key in keys.iter().filter(|key| !different_settings_list.contains(*key)) {
                    let (Some(opt_src), Some(opt_dst)) = (source.config.option(key), cfg.option_mut(key, false)?) else { continue };
                    if opt_src.r#type() == opt_dst.r#type() && opt_src.operator_ne(opt_dst)? {
                        opt_dst.set(opt_src)?;
                    }
                }
            }
        }

        // Is there a preset already loaded with the name stored inside the config?
        let same = |this: &mut Self, name: &str, cfg: &DynamicPrintConfig| -> CfgResult<bool> {
            this.find_preset_internal(name)?.map_or(Ok(false), |preset| profile_print_params_same(&preset.config, cfg))
        };
        if let Some(existing) = &found {
            if same(self, existing, &cfg)? {
                // The preset exists and it matches the values stored inside config.
                if select {
                    self.select_preset(existing);
                }
                return Ok(existing.clone());
            }
        }
        if found.is_none() && !inherits.is_empty() {
            // Try to use a system profile as a base to select the system profile
            // and override its settings with the loaded ones.
            found = self.find_preset_internal(&inherits)?.map(|preset| preset.name.clone());
            if let Some(existing) = &found {
                if same(self, existing, &cfg)? {
                    if select {
                        self.select_preset(existing);
                    }
                    return Ok(existing.clone());
                }
            }
        }
        if let Some(existing) = &found {
            if select {
                // Select the existing preset and override it with new values, so that
                // the differences will be shown in the preset editor against the referenced profile.
                self.select_preset(existing);
                self.edited_preset.config.apply_only(&cfg, &keys, true)?;
                return Ok(existing.clone());
            }
            // The default preset is none of the collection's own.
            let preset = self.presets.get_mut(existing).unwrap_or(&mut self.default_preset);
            // For other filaments under AMS
            if preset.is_project_embedded {
                // Update the properties back to the preset
                preset.config.apply_only(&cfg, &keys, true)?;
                return Ok(existing.clone());
            }
            if inherits.is_empty() {
                // Update the "inherits" field.
                inherits = if preset.is_system { preset.name.clone() } else { preset.inherits() };
                *string_mut(&mut cfg, "inherits")? = inherits.clone();
            }
        }

        // The external preset does not match an internal preset, load the external preset.
        let mut new_name = String::new();
        for idx in 0.. {
            let base = if original_name.is_empty() { &inherits } else { original_name };
            let prefix = match (idx, base) {
                (0, base) => base.to_owned(),
                (idx, "") => idx.to_string(),
                (idx, base) => format!("{base}-{idx}"),
            };
            new_name = format!("{prefix}({name})");
            if self.find_preset_internal(&new_name)?.is_none() {
                // Unique profile name. Insert a new profile.
                break;
            }
            if same(self, &new_name, &cfg)? {
                // The preset exists and it matches the values stored inside config.
                if select {
                    self.select_preset(&new_name);
                }
                return Ok(new_name);
            }
            // Form another profile name.
        }
        // Insert a new profile.
        match self.r#type {
            Type::Print => *string_mut(&mut cfg, "print_settings_id")? = new_name.clone(),
            Type::Printer => *string_mut(&mut cfg, "printer_settings_id")? = new_name.clone(),
            Type::Filament => {
                let ids = strings_mut(&mut cfg, "filament_settings_id")?;
                ids.resize(ids.len().max(1), String::new());
                ids[0].clone_from(&new_name);
            }
        }
        let mut filament_id = filament_id.to_owned();
        if filament_id.is_empty() && !inherits.is_empty() {
            filament_id = self.find_preset(&inherits, true)?.map(|parent| parent.filament_id.clone()).unwrap_or_default();
        }
        let preset = Preset {
            name: new_name.clone(),
            config: cfg,
            filament_id,
            is_default: false,
            is_system: false,
            is_external: true,
            is_project_embedded: name.to_lowercase().ends_with(".3mf"),
        };
        self.presets.insert(new_name.clone(), preset);
        if select {
            self.select_preset(&new_name);
            // The edited copy was made before the filament's id and the origin were set.
            self.edited_preset.filament_id.clear();
            self.edited_preset.is_project_embedded = false;
        }
        Ok(new_name)
    }
}

/// Preset.cpp:2067-2081 `static bool profile_print_params_same(const DynamicPrintConfig &cfg_old, const DynamicPrintConfig &cfg_new)`
pub fn profile_print_params_same(cfg_old: &DynamicPrintConfig, cfg_new: &DynamicPrintConfig) -> CfgResult<bool> {
    // Following keys are used by the UI, not by the slicing core, therefore they are not important
    // when comparing profiles for equality. Ignore them.
    const IGNORED: [&str; 16] = [
        "compatible_prints",
        "compatible_prints_condition",
        "compatible_printers",
        "compatible_printers_condition",
        "inherits",
        "print_settings_id",
        "filament_settings_id",
        "sla_print_settings_id",
        "sla_material_settings_id",
        "printer_settings_id",
        "printer_model",
        "printer_variant",
        "default_print_profile",
        "default_filament_profile",
        "default_sla_print_profile",
        "default_sla_material_profile",
    ];
    Ok(diff(cfg_old, cfg_new)?.iter().all(|key| IGNORED.contains(&key.as_str())))
}

/// The configuration of a kind's default preset (PresetBundle.cpp:240-297).
pub(crate) fn default_config(r#type: Type) -> CfgResult<DynamicPrintConfig> {
    let mut config = DynamicPrintConfig::new();
    let keys: Vec<String> = match r#type {
        Type::Print => print_options().map(str::to_owned).collect(),
        Type::Filament => filament_options().map(str::to_owned).collect(),
        Type::Printer => printer_options().map(str::to_owned).collect(),
    };
    config.apply_only(static_print_config_defaults("FullPrintConfig"), &keys, false)?;
    match r#type {
        Type::Print => {
            config.option_mut("print_settings_id", true)?;
            string_mut(&mut config, "compatible_printers_condition")?;
        }
        Type::Filament => {
            *strings_mut(&mut config, "filament_settings_id")? = vec![String::new()];
            string_mut(&mut config, "compatible_printers_condition")?;
        }
        Type::Printer => {
            for key in ["printer_settings_id", "printer_model", "printer_variant", "thumbnails", "default_print_profile"] {
                config.option_mut(key, true)?;
            }
            strings_mut(&mut config, "default_filament_profile")?;
        }
    }
    string_mut(&mut config, "inherits")?;
    if r#type == Type::Filament {
        // Set all the nullable values to nils.
        config.null_nullables()?;
    }
    Ok(config)
}

/// Preset.cpp:2797-2800: `^(?:.*?\b(?:\w+_)?)(Generic)\b\s+([^@]+?)\s*(?:@.*)?$` replaced by "Generic $2 @System"; a name
/// the expression does not match stays as it is.
pub fn generic_of_library(name: &str) -> String {
    let is_word = |c: char| c.is_ascii_alphanumeric() || c == '_';
    for (at, word) in name.match_indices("Generic") {
        let before = name[..at].chars().next_back();
        let rest = &name[at + word.len()..];
        if before.is_some_and(|c| is_word(c) && c != '_') || !rest.starts_with(|c: char| c.is_ascii_whitespace()) {
            continue;
        }
        let material = rest.split('@').next().unwrap_or_default().trim();
        if !material.is_empty() {
            return format!("Generic {material} @System");
        }
    }
    name.to_owned()
}
