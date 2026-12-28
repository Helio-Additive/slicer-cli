//! Preset.cpp: the settings a preset of each kind holds, and a collection of presets as the load of a project uses it.

use crate::preset_bundle::SystemPresets;
use crate::print_config::variants::{
    update_non_diff_values_to_base_config, FILAMENT_DEV_OPTIONS, FILAMENT_OPTIONS_WITH_VARIANT, PRINTER_OPTIONS_WITH_VARIANT_1,
    PRINTER_OPTIONS_WITH_VARIANT_2, PRINT_OPTIONS_WITH_VARIANT,
};
use crate::print_config::{is_filament_extruder_override_key, set_num_extruders, set_num_filaments};
use libslic3r::config::{CfgResult, ConfigBase, ConfigOptionInt, ConfigOptionResolver, ConfigOptionString};
use libslic3r::placeholder_parser::PlaceholderParser;
use libslic3r::print_config::config_def::{print_config_def, static_print_config_defaults, DynamicPrintConfig};
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::preset_list::{self, ListedPreset};
use libslic3r_snapmaker::preset::{diff, generic_of_library, profile_print_params_same, string_mut, strings_mut, text, Type};
use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;
use std::rc::Rc;

/// Preset.cpp:1183-1522 `s_Preset_print_options`
#[rustfmt::skip]
const PRINT_OPTIONS: [&str; 408] = [
    // libslic3r/orcaslicer-pellet/patches/0001-flow-ramps.patch
    "pellet_ers_mode", "pellet_ers_travel_threshold_mm", "pellet_ers_ramp_profile", "pellet_ers_deceleration_slope", "pellet_ers_min_rate",
    "pellet_ers_rampup_flow", "pellet_ers_rampdown_flow", "pellet_ers_pressure_tau",
    "layer_height", "initial_layer_print_height", "wall_loops", "alternate_extra_wall", "slice_closing_radius", "spiral_mode", "spiral_mode_smooth",
    "spiral_mode_max_xy_smoothing", "spiral_starting_flow_ratio", "spiral_finishing_flow_ratio", "slicing_mode", "top_shell_layers",
    "top_shell_thickness", "top_color_penetration_layers", "top_surface_density", "bottom_surface_density", "bottom_shell_layers",
    "bottom_shell_thickness", "bottom_color_penetration_layers", "extra_perimeters_on_overhangs", "ensure_vertical_shell_thickness",
    "reduce_crossing_wall", "detect_thin_wall", "detect_overhang_wall", "unsupported_wall_last", "overhang_reverse", "overhang_reverse_threshold",
    "overhang_reverse_internal_only", "wall_direction", "seam_position", "staggered_inner_seams", "wall_sequence", "is_infill_first",
    "sparse_infill_density",
    // 0006-adaptive-layers.patch, 0004-single-path-infill.patch
    "pellet_adaptive_layer_height", "adaptive_layer_surface_step", "adaptive_layer_min_height", "single_path_mode", "single_path_wall_ribs",
    "single_path_wall_rib_max_length",
    "fill_multiline", "adaptive_infill_mode", "adaptive_infill_interior_density", "adaptive_infill_gradient",
    "gyroid_optimized", "sparse_infill_pattern", "sparse_infill_smooth_factor", "lateral_lattice_angle_1", "lateral_lattice_angle_2",
    "infill_overhang_angle", "lightning_overhang_angle", "lightning_prune_angle", "lightning_straightening_angle", "top_surface_pattern",
    "top_surface_expansion", "top_surface_expansion_margin", "top_surface_expansion_direction", "bottom_surface_pattern", "top_surface_fill_order",
    "bottom_surface_fill_order", "infill_direction", "solid_infill_direction", "top_layer_direction", "bottom_layer_direction",
    "counterbore_hole_bridging", "infill_shift_step", "sparse_infill_rotate_template", "solid_infill_rotate_template", "symmetric_infill_y_axis",
    "skeleton_infill_density", "infill_lock_depth", "skin_infill_depth", "skin_infill_density", "infill_complete_top",
    "align_infill_direction_to_model", "extra_solid_infills", "center_of_surface_pattern", "separated_infills", "minimum_sparse_infill_area",
    "reduce_infill_retraction", "internal_solid_infill_pattern", "gap_fill_target", "ironing_type", "ironing_pattern", "ironing_flow",
    "ironing_speed", "ironing_spacing", "ironing_angle", "ironing_angle_fixed", "ironing_inset", "support_ironing", "support_ironing_pattern",
    "support_ironing_flow", "support_ironing_spacing", "max_travel_detour_distance", "fuzzy_skin", "fuzzy_skin_thickness",
    "fuzzy_skin_point_distance", "fuzzy_skin_first_layer", "fuzzy_skin_noise_type", "fuzzy_skin_mode", "fuzzy_skin_scale", "fuzzy_skin_octaves",
    "fuzzy_skin_persistence", "fuzzy_skin_ripples_per_layer", "fuzzy_skin_ripple_offset", "fuzzy_skin_layers_between_ripple_offset",
    "max_volumetric_extrusion_rate_slope", "max_volumetric_extrusion_rate_slope_segment_length", "extrusion_rate_smoothing_external_perimeter_only",
    "inner_wall_speed", "outer_wall_speed", "sparse_infill_speed", "internal_solid_infill_speed", "top_surface_speed", "support_speed",
    "support_object_xy_distance", "support_object_first_layer_gap", "support_interface_speed", "bridge_speed", "internal_bridge_speed",
    "gap_infill_speed", "travel_speed", "travel_speed_z", "initial_layer_speed", "outer_wall_acceleration", "initial_layer_acceleration",
    "top_surface_acceleration", "default_acceleration", "skirt_type", "skirt_loops", "skirt_speed", "min_skirt_length", "skirt_distance",
    "skirt_start_angle", "skirt_height", "single_loop_draft_shield", "draft_shield", "brim_width", "leading_brim_length", "extra_brim_width",
    "brim_object_gap", "brim_flow_ratio", "brim_use_efc_outline", "combine_brims", "brim_type", "brim_ears_max_angle", "brim_ears_detection_length",
    "brim_ears_outer_only", "enable_support", "support_type", "support_threshold_angle", "support_threshold_overlap", "enforce_support_layers",
    "raft_layers", "raft_first_layer_density", "raft_first_layer_expansion", "raft_contact_distance", "raft_expansion", "support_base_pattern",
    "support_base_pattern_spacing", "support_expansion", "support_style", "print_extruder_id", "print_extruder_variant",
    "independent_support_layer_height", "support_angle", "support_interface_top_layers", "support_interface_bottom_layers",
    "support_interface_pattern", "support_interface_spacing", "support_interface_loop_pattern", "support_top_z_distance",
    "support_on_build_plate_only", "support_critical_regions_only", "bridge_no_support", "thick_bridges", "thick_internal_bridges",
    "dont_filter_internal_bridges", "enable_extra_bridge_layer", "max_bridge_length", "print_sequence", "print_order",
    "support_remove_small_overhang", "filename_format", "outer_wall_filament_id", "inner_wall_filament_id", "support_bottom_z_distance",
    "sparse_infill_filament_id", "internal_solid_filament_id", "top_surface_filament_id", "bottom_surface_filament_id", "support_filament",
    "support_interface_filament", "support_interface_not_for_body", "ooze_prevention", "standby_temperature_delta", "preheat_time", "preheat_steps",
    "interface_shells", "line_width", "initial_layer_line_width", "inner_wall_line_width", "outer_wall_line_width", "sparse_infill_line_width",
    "internal_solid_infill_line_width", "skin_infill_line_width", "skeleton_infill_line_width", "top_surface_line_width", "support_line_width",
    "infill_wall_overlap", "top_bottom_infill_wall_overlap", "bridge_flow", "bridge_line_width", "internal_bridge_flow", "elefant_foot_compensation",
    "elefant_foot_compensation_layers", "elefant_foot_layers_density", "xy_contour_compensation", "xy_hole_compensation", "resolution",
    "enable_prime_tower", "prime_tower_enable_framework", "prime_tower_width", "prime_tower_brim_width", "prime_tower_skip_points", "prime_volume",
    "prime_tower_infill_gap", "prime_tower_flat_ironing", "belt_purge_tower_width", "belt_purge_tower_object", "enable_tower_interface_features",
    "enable_tower_interface_cooldown_during_tower", "wipe_tower_no_sparse_layers", "wipe_tower_sparse_layers_combination", "compatible_printers",
    "compatible_printers_condition", "inherits", "flush_into_infill", "flush_into_objects", "flush_into_support", "enable_mixed_color_sublayer",
    "tree_support_branch_angle", "tree_support_angle_slow", "tree_support_wall_count", "tree_support_top_rate", "tree_support_branch_distance",
    "tree_support_tip_diameter", "tree_support_branch_diameter", "tree_support_branch_diameter_angle", "detect_narrow_internal_solid_infill",
    "gcode_add_line_number", "enable_arc_fitting", "precise_z_height", "infill_combination", "infill_combination_max_layer_height",
    "support_bottom_interface_spacing", "enable_overhang_speed", "slowdown_for_curled_perimeters", "overhang_1_4_speed", "overhang_2_4_speed",
    "overhang_3_4_speed", "overhang_4_4_speed", "initial_layer_infill_speed", "only_one_wall_top", "timelapse_type", "wall_generator",
    "wall_transition_length", "wall_transition_filter_deviation", "wall_transition_angle", "wall_distribution_count", "min_feature_size",
    "min_bead_width", "post_process", "slicing_pipeline_plugin", "plugins", "print_plugin_config_overrides", "process_change_extrusion_role_gcode",
    "min_length_factor", "wall_maximum_resolution", "wall_maximum_deviation", "small_perimeter_speed", "small_perimeter_threshold",
    "small_support_perimeter_speed", "small_support_perimeter_threshold", "bridge_angle", "internal_bridge_angle", "relative_bridge_angle",
    "filter_out_gap_fill", "travel_acceleration", "inner_wall_acceleration", "min_width_top_surface", "default_jerk", "outer_wall_jerk",
    "inner_wall_jerk", "infill_jerk", "top_surface_jerk", "initial_layer_jerk", "travel_jerk", "default_junction_deviation",
    "top_solid_infill_flow_ratio", "bottom_solid_infill_flow_ratio", "only_one_wall_first_layer", "print_flow_ratio", "seam_gap",
    "set_other_flow_ratios", "first_layer_flow_ratio", "outer_wall_flow_ratio", "inner_wall_flow_ratio", "overhang_flow_ratio",
    "sparse_infill_flow_ratio", "internal_solid_infill_flow_ratio", "gap_fill_flow_ratio", "support_flow_ratio", "support_interface_flow_ratio",
    "role_based_wipe_speed", "wipe_speed", "accel_to_decel_enable", "accel_to_decel_factor", "wipe_on_loops", "wipe_inward", "wipe_inward_distance",
    "wipe_before_external_loop", "bridge_density", "internal_bridge_density", "precise_outer_wall", "bridge_acceleration",
    "sparse_infill_acceleration", "internal_solid_infill_acceleration", "tree_support_auto_brim", "tree_support_brim_width", "gcode_comments",
    "high_precision_gcode", "gcode_label_objects", "initial_layer_travel_speed", "initial_layer_travel_acceleration", "initial_layer_travel_jerk",
    "exclude_object", "exclude_object_tolerance", "slow_down_layers", "infill_anchor", "infill_anchor_max", "initial_layer_min_bead_width",
    "make_overhang_printable", "make_overhang_printable_angle", "make_overhang_printable_hole_size", "notes", "wipe_tower_cone_angle",
    "wipe_tower_extra_spacing", "wipe_tower_max_purge_speed", "wipe_tower_wall_type", "wipe_tower_extra_rib_length", "wipe_tower_rib_width",
    "wipe_tower_fillet_wall", "wipe_tower_filament", "wiping_volumes_extruders", "wipe_tower_bridging", "wipe_tower_extra_flow",
    "single_extruder_multi_material_priming", "toolchange_ordering", "toolchange_cyclic_order", "toolchange_cyclic_first_layer",
    "wipe_tower_rotation_angle", "tree_support_branch_distance_organic", "tree_support_branch_diameter_organic", "tree_support_branch_angle_organic",
    "hole_to_polyhole", "hole_to_polyhole_threshold", "hole_to_polyhole_twisted", "hole_to_polyhole_max_edges", "mmu_segmented_region_max_width",
    "mmu_segmented_region_interlocking_depth", "small_area_infill_flow_compensation", "small_area_infill_flow_compensation_model",
    "enable_wrapping_detection", "seam_slope_type", "seam_slope_conditional", "scarf_angle_threshold", "scarf_joint_speed", "scarf_joint_flow_ratio",
    "seam_slope_start_height", "seam_slope_entire_loop", "seam_slope_min_length", "seam_slope_steps", "seam_slope_inner_walls",
    "scarf_overhang_threshold", "interlocking_beam", "interlocking_orientation", "interlocking_beam_layer_count", "interlocking_depth",
    "interlocking_boundary_avoidance", "interlocking_beam_width", "calib_flowrate_topinfill_special_order", "imex_parallel_mode",
    "imex_head_filament_map", "zaa_enabled", "zaa_minimize_perimeter_height", "zaa_dont_alternate_fill_direction", "zaa_min_z", "ironing_expansion",
];

/// Preset.cpp:1524-1587 `s_Preset_filament_options`
#[rustfmt::skip]
const FILAMENT_OPTIONS: [&str; 176] = [
    // libslic3r/orcaslicer-pellet/patches/0003-heating-zones-and-screw.patch, 0002-cooling-by-bead-size.patch
    "extruder_rotation_volume", "mixing_stepper_rotation_volume",
    "multi_zone_1_initial_layer", "multi_zone_1_temperature", "multi_zone_2_initial_layer", "multi_zone_2_temperature",
    "multi_zone_3_initial_layer", "multi_zone_3_temperature", "multi_zone_4_initial_layer", "multi_zone_4_temperature",
    "multi_zone_5_initial_layer", "multi_zone_5_temperature", "multi_zone_6_initial_layer", "multi_zone_6_temperature",
    "multi_zone_7_initial_layer", "multi_zone_7_temperature", "multi_zone_8_initial_layer", "multi_zone_8_temperature",
    "multi_zone_9_initial_layer", "multi_zone_9_temperature", "multi_zone_10_initial_layer", "multi_zone_10_temperature",
    "volume_based_cooling", "cooling_time_per_cross_section",
    "default_filament_colour", "required_nozzle_HRC", "filament_diameter", "pellet_flow_coefficient", "volumetric_speed_coefficients",
    "filament_type", "filament_soluble", "filament_is_support", "filament_printable", "filament_extruder_compatibility",
    "filament_max_volumetric_speed", "filament_adaptive_volumetric_speed", "filament_flow_ratio", "filament_density",
    "filament_adhesiveness_category", "filament_cost", "filament_minimal_purge_on_wipe_tower", "filament_tower_interface_pre_extrusion_dist",
    "filament_tower_interface_pre_extrusion_length", "filament_tower_ironing_area", "filament_tower_interface_purge_volume",
    "filament_tower_interface_print_temp", "nozzle_temperature", "nozzle_temperature_initial_layer", "cool_plate_temp", "textured_cool_plate_temp",
    "eng_plate_temp", "hot_plate_temp", "textured_plate_temp", "cool_plate_temp_initial_layer", "textured_cool_plate_temp_initial_layer",
    "eng_plate_temp_initial_layer", "hot_plate_temp_initial_layer", "textured_plate_temp_initial_layer", "supertack_plate_temp_initial_layer",
    "supertack_plate_temp", "temperature_vitrification", "reduce_fan_stop_start_freq", "dont_slow_down_outer_wall", "slow_down_for_layer_cooling",
    "fan_min_speed", "fan_max_speed", "enable_overhang_bridge_fan", "overhang_fan_speed", "overhang_fan_threshold", "close_fan_the_first_x_layers",
    "close_additional_fan_first_x_layers", "first_x_layer_fan_speed", "full_fan_speed_layer", "initial_layer_fan_speed",
    "additional_fan_full_speed_layer", "fan_cooling_layer_time", "slow_down_layer_time", "slow_down_min_speed", "filament_start_gcode",
    "filament_end_gcode", "filament_change_extrusion_role_gcode", "activate_air_filtration", "activate_air_filtration_during_print",
    "activate_air_filtration_on_completion", "during_print_exhaust_fan_speed", "complete_print_exhaust_fan_speed", "filament_deretraction_speed",
    "filament_retract_after_wipe", "filament_retract_before_wipe", "filament_retract_lift_above", "filament_retract_lift_below",
    "filament_retract_lift_enforce", "filament_retract_restart_extra", "filament_retract_when_changing_layer", "filament_retraction_length",
    "filament_retraction_minimum_travel", "filament_retraction_speed", "filament_retract_length_toolchange",
    "filament_retract_restart_extra_toolchange", "filament_wipe", "filament_z_hop", "filament_z_hop_types", "filament_vendor", "compatible_prints",
    "compatible_prints_condition", "compatible_printers", "compatible_printers_condition", "inherits", "filament_wipe_distance",
    "additional_cooling_fan_speed", "nozzle_temperature_range_low", "nozzle_temperature_range_high", "filament_extruder_variant",
    "enable_pressure_advance", "pressure_advance", "adaptive_pressure_advance", "adaptive_pressure_advance_model",
    "adaptive_pressure_advance_overhangs", "adaptive_pressure_advance_bridges", "chamber_temperature", "filament_shrink",
    "filament_shrinkage_compensation_z", "support_material_interface_fan_speed", "internal_bridge_fan_speed", "filament_notes", "ironing_fan_speed",
    "filament_ironing_flow", "filament_ironing_spacing", "filament_ironing_inset", "filament_ironing_speed", "filament_loading_speed",
    "filament_loading_speed_start", "filament_unloading_speed", "filament_unloading_speed_start", "filament_toolchange_delay",
    "filament_cooling_moves", "filament_stamping_loading_speed", "filament_stamping_distance", "filament_cooling_initial_speed",
    "filament_cooling_final_speed", "filament_ramming_parameters", "filament_multitool_ramming", "filament_multitool_ramming_volume",
    "filament_multitool_ramming_flow", "activate_chamber_temp_control", "chamber_minimal_temperature", "filament_long_retractions_when_cut",
    "filament_retraction_distances_when_cut", "idle_temperature", "filament_change_length", "filament_flush_volumetric_speed", "filament_flush_temp",
    "filament_flush_temp_fast", "filament_cooling_before_tower", "filament_ramming_volumetric_speed", "filament_ramming_volumetric_speed_nc",
    "filament_ramming_travel_time", "filament_ramming_travel_time_nc", "filament_pre_cooling_temperature", "filament_pre_cooling_temperature_nc",
    "filament_preheat_temperature_delta", "filament_retract_length_nc", "filament_change_length_nc", "filament_prime_volume",
    "filament_prime_volume_nc", "long_retractions_when_ec", "retraction_distances_when_ec", "filament_plugin_config_overrides",
    "filament_dev_ams_drying_ams_limitations", "filament_dev_ams_drying_temperature", "filament_dev_ams_drying_time",
    "filament_dev_ams_drying_heat_distortion_temperature", "filament_dev_chamber_drying_bed_temperature", "filament_dev_chamber_drying_time",
    "filament_dev_drying_softening_temperature", "filament_dev_drying_cooling_temperature",
];

/// Preset.cpp:1589-1602 `s_Preset_machine_limits_options`
#[rustfmt::skip]
const MACHINE_LIMITS_OPTIONS: [&str; 30] = [
    "machine_max_acceleration_extruding", "machine_max_acceleration_retracting", "machine_max_acceleration_travel", "machine_max_acceleration_x",
    "machine_max_acceleration_y", "machine_max_acceleration_z", "machine_max_acceleration_e", "machine_max_speed_x", "machine_max_speed_y",
    "machine_max_speed_z", "machine_max_speed_e", "machine_min_extruding_rate", "machine_min_travel_rate", "machine_max_jerk_x", "machine_max_jerk_y",
    "machine_max_jerk_z", "machine_max_jerk_e", "machine_max_junction_deviation", "machine_max_force_Y", "machine_bed_mass_Y",
    "machine_max_printed_mass", "resonance_avoidance", "min_resonance_avoidance_speed", "max_resonance_avoidance_speed", "input_shaping_emit",
    "input_shaping_type", "input_shaping_freq_x", "input_shaping_freq_y", "input_shaping_damp_x", "input_shaping_damp_y",
];

/// Preset.cpp:1604-1646 `s_Preset_printer_options`
#[rustfmt::skip]
const PRINTER_OPTIONS: [&str; 162] = [
    // libslic3r/orcaslicer-pellet/patches/0003-heating-zones-and-screw.patch
    "multi_zone", "multi_zone_number", "use_extruder_rotation_volume", "use_active_pellet_feeding", "active_feeder_motor_name",
    "printer_technology", "printable_area", "extruder_printable_area", "support_parallel_printheads", "parallel_printheads_count",
    "parallel_printheads_bed_exclude_areas", "bed_exclude_area", "bed_custom_texture", "bed_custom_model", "build_plate_tilt_x", "build_plate_tilt_y",
    "belt_printer", "belt_printer_infinite_y", "belt_slice_rotation", "belt_slice_rotation_angle", "gcode_remap_x", "gcode_remap_y", "gcode_remap_z",
    "belt_frame_tilt_decouple", "belt_frame_tilt_angle", "belt_support_floor_offset", "enable_belt_purge_tower", "bed_exclude_volumes",
    "bed_exclude_volume_mode", "extruder_bed_exclude_volumes", "gcode_flavor", "gcode_skip_config_block", "fan_kickstart", "part_cooling_fan_min_pwm",
    "fan_speedup_time", "fan_speedup_overhangs", "single_extruder_multi_material", "manual_filament_change", "file_start_gcode",
    "machine_start_gcode", "machine_end_gcode", "before_layer_change_gcode", "printing_by_object_gcode", "layer_change_gcode", "time_lapse_gcode",
    "wrapping_detection_gcode", "change_filament_gcode", "change_extrusion_role_gcode", "printer_model", "printer_variant", "printer_extruder_id",
    "printer_extruder_variant", "extruder_variant_list", "default_nozzle_volume_type", "printable_height", "extruder_printable_height",
    "extruder_clearance_radius", "extruder_clearance_height_to_lid", "extruder_clearance_height_to_rod", "extruder_clearance_dist_to_rod",
    "nozzle_height", "master_extruder_id", "default_print_profile", "inherits", "scan_first_layer", "enable_power_loss_recovery",
    "wrapping_detection_layers", "wrapping_exclude_area", "machine_load_filament_time", "machine_unload_filament_time", "machine_tool_change_time",
    "time_cost", "machine_pause_gcode", "template_custom_gcode", "nozzle_type", "nozzle_hrc", "auxiliary_fan", "fan_direction", "nozzle_volume",
    "upward_compatible_machine", "z_hop_types", "travel_slope", "retract_lift_enforce", "support_chamber_temp_control", "support_air_filtration",
    "support_cooling_filter", "cooling_filter_enabled", "printer_structure", "farthest_point_timelapse", "best_object_pos", "head_wrap_detect_zone",
    "host_type", "print_host", "printhost_apikey", "flashforge_serial_number", "bbl_use_printhost", "printer_agent", "print_host_webui",
    "printhost_cafile", "printhost_port", "printhost_authorization_type", "printhost_user", "printhost_password", "printhost_ssl_ignore_revoke",
    "thumbnails", "thumbnails_format", "use_relative_e_distances", "extruder_type", "use_firmware_retraction", "printer_notes", "grab_length",
    "support_object_skip_flush", "physical_extruder_map", "cooling_tube_retraction", "cooling_tube_length", "high_current_on_filament_swap",
    "parking_pos_retraction", "extra_loading_move", "wipe_tower_type", "purge_in_prime_tower", "enable_filament_ramming", "tool_change_on_wipe_tower",
    "wait_for_temp_on_wipe_tower", "z_offset", "disable_m73", "preferred_orientation", "emit_machine_limits_to_gcode", "pellet_modded_printer",
    "support_multi_bed_types", "use_3mf", "default_bed_type", "bed_mesh_min", "bed_mesh_max", "bed_mesh_probe_distance", "adaptive_bed_mesh_margin",
    "enable_long_retraction_when_cut", "long_retractions_when_cut", "retraction_distances_when_cut", "bed_temperature_formula",
    "nozzle_flush_dataset", "is_imex", "imex_firmware_managed_zones", "imex_gantry_count", "imex_tools_per_gantry", "imex_tool_layout",
    "imex_nozzle_clearance_x", "imex_nozzle_clearance_y", "imex_carriage_margin", "imex_viz_theme", "imex_mode_names", "imex_mode_active_tools",
    "imex_mode_gcodes", "extruder_max_nozzle_count", "group_algo_with_time", "enable_pre_heating", "hotend_heating_rate", "hotend_cooling_rate",
    "machine_hotend_change_time", "machine_prepare_compensation_time", "support_fast_purge_mode", "deretract_speed_extruder_change",
    "printer_plugin_config_overrides",
];

/// Preset.cpp:1736 `const std::vector<std::string>& Preset::print_options()`
pub fn print_options() -> impl Iterator<Item = &'static str> {
    PRINT_OPTIONS.iter().copied()
}

/// Preset.cpp:1737 `const std::vector<std::string>& Preset::filament_options()`
pub fn filament_options() -> impl Iterator<Item = &'static str> {
    FILAMENT_OPTIONS.iter().copied()
}

/// Preset.cpp:1746-1756 `const std::vector<std::string>& Preset::printer_options()`
pub fn printer_options() -> impl Iterator<Item = &'static str> {
    PRINTER_OPTIONS.iter().chain(&MACHINE_LIMITS_OPTIONS).copied().chain(print_config_def().extruder_option_keys().iter().map(String::as_str))
}

/// The number of values of a list, `None` where the configuration has no such setting.
fn count(config: &DynamicPrintConfig, key: &str) -> Option<usize> {
    config.option(key).and_then(|opt| opt.as_vector_base()).map(|vec| vec.size())
}

/// Preset.cpp:312-371 `void extend_default_config_length(DynamicPrintConfig& config, const bool set_nil_to_default, const DynamicPrintConfig& defaults)`
pub fn extend_default_config_length(config: &mut DynamicPrintConfig, set_nil_to_default: bool, defaults: &DynamicPrintConfig) -> CfgResult<()> {
    // Orca: use nozzle/extruder count as the default printer variant length
    // because non-BBL multi-extruder printers currently do not support extruder variant.
    // Use existing variant list if specified, so BBL's multi-variant profiles still works
    let machine_variant_length = count(config, "printer_extruder_variant").or_else(|| count(config, "nozzle_diameter")).unwrap_or(1);
    let filament_variant_length = count(config, "filament_extruder_variant").unwrap_or(1);
    let process_variant_length = count(config, "print_extruder_variant").unwrap_or(1);

    for key in config.keys() {
        let name = key.as_str();
        let length = if PRINT_OPTIONS_WITH_VARIANT.contains(name) {
            process_variant_length
        } else if FILAMENT_OPTIONS_WITH_VARIANT.contains(name) {
            filament_variant_length
        } else if PRINTER_OPTIONS_WITH_VARIANT_1.contains(name) {
            machine_variant_length
        } else if PRINTER_OPTIONS_WITH_VARIANT_2.contains(name) {
            machine_variant_length * 2
        } else {
            continue;
        };
        let own = config.option(&key).expect("a key of the configuration").clone();
        let opt_vec = config.option_mut(&key, false)?.and_then(|opt| opt.as_vector_base_mut()).expect("a setting of one value per variant");
        if set_nil_to_default && own.is_nil() && defaults.has(&key) && !is_filament_extruder_override_key(&key) {
            opt_vec.clear();
            opt_vec.resize(length, defaults.option(&key))?;
        } else {
            opt_vec.resize(length, Some(&*own))?;
        }
    }
    Ok(())
}

/// Preset.cpp:555-602 `void Preset::normalize(DynamicPrintConfig &config)`
pub fn normalize(config: &mut DynamicPrintConfig) -> CfgResult<()> {
    let mut n = 1;
    if config.option("single_extruder_multi_material").is_none_or(|opt| opt.get_bool().unwrap_or(false)) {
        if let Some(num_filaments) = count(config, "filament_diameter") {
            n = num_filaments;
            // Loaded the FFF Printer settings. Verify, that all extruder dependent values have enough values.
            set_num_filaments(config, n as u32)?;
        }
    } else if let Some(num_extruders) = count(config, "nozzle_diameter") {
        n = num_extruders;
        // Loaded the FFF Printer settings. Verify, that all extruder dependent values have enough values.
        set_num_extruders(config, n as u32)?;
    }

    if config.option("filament_diameter").is_some() {
        // This config contains single or multiple filament presets.
        // Ensure that the filament preset vector options contain the correct number of values.
        let defaults = static_print_config_defaults("FullPrintConfig");
        for key in filament_options() {
            if key == "compatible_prints"
                || key == "compatible_printers"
                || FILAMENT_OPTIONS_WITH_VARIANT.contains(key)
                || FILAMENT_DEV_OPTIONS.contains(key)
            {
                continue;
            }
            if let Some(opt) = config.option_mut(key, false)?.and_then(|opt| opt.as_vector_base_mut()) {
                opt.resize(n, defaults.option(key))?;
            }
        }
        // The following keys are mandatory for the UI, but they are not part of FullPrintConfig, therefore they are handled separately.
        if config.option("filament_settings_id").is_some() {
            strings_mut(config, "filament_settings_id")?.resize(n, String::new());
        }
    }
    libslic3r::print_config::config_def::handle_legacy_sla(config)
}

/// Preset.cpp:604-619 `std::string Preset::remove_invalid_keys(config, default_config, added)`: of the keys `added` states.
pub fn remove_invalid_keys(config: &mut DynamicPrintConfig, default_config: &DynamicPrintConfig, added: &DynamicPrintConfig) {
    for key in added.keys() {
        if !default_config.has(&key) {
            config.erase(&key);
        }
    }
}

/// Preset.hpp `class Preset`, what the load of a project asks of it.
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
    /// A preset of settings that belong to no collection, as `is_compatible_with_printer(preset_config, preset_type,
    /// printer_config, printer_name)` makes them (Preset.cpp:987-996).
    pub fn of_config(name: &str, config: DynamicPrintConfig) -> Self {
        Self {
            name: name.to_owned(),
            config,
            filament_id: String::new(),
            is_default: false,
            is_system: false,
            is_external: false,
            is_project_embedded: false,
        }
    }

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

/// Preset.cpp:940-983 `bool is_compatible_with_printer(const PresetWithVendorProfile &preset, const PresetWithVendorProfile &active_printer)`
/// for a process: only a filament of the library has printers it is excluded from.
pub fn is_compatible_with_printer(preset: &Preset, active_printer: &Preset) -> bool {
    let condition = preset.condition("compatible_printers_condition");
    let compatible_printers = if preset.config.has("compatible_printers") { preset.config.strings("compatible_printers") } else { &[] };
    if compatible_printers.is_empty() && !condition.is_empty() {
        let mut config = DynamicPrintConfig::new();
        config.set_key_value("printer_preset", Box::new(ConfigOptionString::with_value(active_printer.name.clone())));
        if let Some(num_extruders) = count(&active_printer.config, "nozzle_diameter") {
            config.set_key_value("num_extruders", Box::new(ConfigOptionInt::with_value(num_extruders as i32)));
        }
        // in case of an error, return "compatible with everything".
        return PlaceholderParser::evaluate_boolean_expression(&condition, &active_printer.config.base, Some(&config.base)).unwrap_or(true);
    }
    preset.is_default
        || active_printer.name.is_empty()
        || compatible_printers.is_empty()
        || compatible_printers.contains(&active_printer.name)
        || (!active_printer.is_system && compatible_printers.contains(&active_printer.inherits()))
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

/// Preset.hpp:1023-1029 `filament_preset_less`: generic filaments come first.
pub(crate) const GENERIC_FIRST: bool = true;
/// Preset.cpp `update_library_profile_excluded_from`: whether a filament of the library supersedes another of it.
const LIBRARY_SUPERSEDES: bool = true;

impl PresetCollection {
    /// Preset.cpp:1766-1776 with the settings PresetBundle.cpp:697-745 adds to the default preset of a kind.
    pub fn new(r#type: Type, system: Rc<SystemPresets>) -> CfgResult<Self> {
        let name = match r#type {
            Type::Print => "Default Setting",
            Type::Filament => "Default Filament",
            Type::Printer => "Default Printer",
        };
        let default_preset = Preset {
            name: name.to_owned(),
            config: default_config(r#type)?,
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

    /// Preset.hpp:895-896, Preset.cpp:4214-4229 `is_dirty(&this->get_edited_preset(), &this->get_selected_preset())`
    pub fn current_is_dirty(&self) -> CfgResult<bool> {
        const SKIPPED_IN_DIRTY: [&str; 3] = ["printer_settings_id", "print_settings_id", "filament_settings_id"];
        let (edited, reference) = (&self.edited_preset.config, &self.get_selected_preset().config);
        let optional = ["compatible_prints", "compatible_printers"].iter().any(|key| reference.has(key) != edited.has(key));
        Ok(optional || diff(reference, edited)?.iter().any(|key| !SKIPPED_IN_DIRTY.contains(&key.as_str())))
    }

    /// Preset.hpp:1048-1070 `find_preset_internal(name)` where the preset it finds has that name.
    fn find_preset_internal(&mut self, name: &str) -> CfgResult<Option<&Preset>> {
        if !self.presets.contains_key(name) {
            match self.system.load(self.r#type, name)? {
                Some(preset) => drop(self.presets.insert(name.to_owned(), preset)),
                None => return Ok((name == self.default_preset.name).then_some(&self.default_preset)),
            }
        }
        Ok(self.presets.get(name))
    }

    /// Preset.hpp:1072-1077 `find_preset_renamed(name)`
    fn find_preset_renamed(&mut self, name: &str) -> CfgResult<Option<&Preset>> {
        match self.system.renamed(self.r#type, name) {
            Some(renamed) => self.find_preset_internal(&renamed),
            None => Ok(None),
        }
    }

    /// Preset.cpp `get_preset_name_renamed`
    pub fn get_preset_name_renamed(&self, old_name: &str) -> Option<String> {
        self.system.renamed(self.r#type, old_name)
    }

    /// A preset of this name, or the one that had it before.
    fn find_or_renamed(&mut self, name: &str) -> CfgResult<Option<Preset>> {
        match self.find_preset_internal(name)?.cloned() {
            Some(preset) => Ok(Some(preset)),
            None => Ok(self.find_preset_renamed(name)?.cloned()),
        }
    }

    /// Preset.cpp:3903-3919 `Preset* PresetCollection::find_preset(name, first_visible_if_not_found = false, real)`: the edited
    /// preset where it is the one selected and `real` is not asked for. A renamed preset is followed to its present name.
    pub fn find_preset(&mut self, name: &str, real: bool) -> CfgResult<Option<Preset>> {
        let mut name = name.to_owned();
        loop {
            if let Some(preset) = self.find_preset_internal(&name)?.cloned() {
                let edited = !real && self.get_selected_preset().name == preset.name;
                return Ok(Some(if edited { self.edited_preset.clone() } else { preset }));
            }
            match self.system.renamed(self.r#type, &name) {
                Some(renamed) => name = renamed,
                None => return Ok(None),
            }
        }
    }

    /// Preset.cpp:4281-4303 `Preset& PresetCollection::select_preset(size_t idx)`
    fn select_preset(&mut self, name: &str) {
        self.selected = self.presets.contains_key(name).then(|| name.to_owned());
        self.edited_preset = self.get_selected_preset().clone();
    }

    /// Preset.cpp:3921-3942 `Preset* PresetCollection::find_preset2(const std::string& name, bool auto_match)`
    pub fn find_preset2(&mut self, name: &str, auto_match: bool) -> CfgResult<Option<Preset>> {
        let preset = self.find_preset(name, true)?;
        if preset.is_none() && auto_match && name.contains("Generic") {
            // Orca: one more try, find the most likely preset in OrcaFilamentLibrary
            return self.find_preset2(&generic_of_library(name), false);
        }
        Ok(preset)
    }

    /// Preset.cpp:3824-3833 `const Preset *PresetCollection::get_preset_base(const Preset &child) const`: its name.
    fn get_preset_base(&mut self, child: &Preset) -> CfgResult<Option<String>> {
        let mut child = child.clone();
        loop {
            if child.is_system || child.is_default || child.inherits().is_empty() {
                return Ok(Some(child.name));
            }
            let Some(parent) = self.find_preset2(&child.inherits(), true)? else { return Ok(None) };
            child = parent;
        }
    }

    /// Preset.cpp:3779-3803 `const Preset* PresetCollection::get_selected_preset_parent() const`
    pub fn get_selected_preset_parent(&mut self) -> CfgResult<Option<Preset>> {
        let selected = self.get_selected_preset().clone();
        if self.get_preset_base(&selected)?.as_ref() == Some(&selected.name) {
            return Ok(Some(selected));
        }
        let inherits = self.edited_preset.inherits();
        if inherits.is_empty() {
            return Ok((!selected.is_external).then(|| self.default_preset.clone()));
        }
        self.find_preset(&inherits, false)
    }

    /// Preset.cpp:4251-4278 `dirty_options_without_option_list(edited, reference, option_ignore_list, false)`
    pub fn dirty_options_without_option_list(edited: &Preset, reference: &Preset, option_ignore_list: &[&str]) -> CfgResult<Vec<String>> {
        // Only compares options existing in both configs.
        let mut changed = diff(&reference.config, &edited.config)?;
        // The "compatible_printers" option key is handled differently from the others:
        // It is not mandatory. If the key is missing, it means it is compatible with any printer.
        // If the key exists and it is empty, it means it is compatible with no printer.
        for key in ["compatible_prints", "compatible_printers"] {
            if reference.config.has(key) != edited.config.has(key) {
                changed.push(key.to_owned());
            }
        }
        changed.retain(|key| !option_ignore_list.contains(&key.as_str()));
        Ok(changed)
    }

    /// Preset.cpp:1090-1120 `DynamicPrintConfig Preset::load_external_config(type, default_config, project_config,
    /// different_settings_list, find_base, keys)` with the `find_base` of `load_external_preset` (3055-3071). `found` is the
    /// preset of the project's own name.
    fn load_external_config(
        &mut self,
        project_config: &DynamicPrintConfig,
        different_settings_list: &BTreeSet<String>,
        found: Option<&Preset>,
    ) -> CfgResult<(DynamicPrintConfig, Vec<String>)> {
        // Load the preset over a default preset, so that the missing fields are filled in from the default preset.
        let mut cfg = self.default_preset.config.clone();
        // SoftFever: ignore print connection info from project
        const CONNECTION: [&str; 7] =
            ["print_host", "print_host_webui", "printhost_apikey", "printhost_cafile", "printhost_user", "printhost_password", "printhost_port"];
        let cfg_keys: Vec<String> = cfg.keys().into_iter().filter(|key| !CONNECTION.contains(&key.as_str())).collect();
        cfg.apply_only(project_config, &cfg_keys, true)?;

        // add different settings check logic, replace the old system preset's default value with new system preset's default values
        let inherits = text(&cfg, "inherits");
        let base = if inherits.is_empty() { found.filter(|preset| preset.is_system).cloned() } else { self.find_or_renamed(&inherits)? };
        if let Some(base) = base.filter(|_| !different_settings_list.is_empty()) {
            // Preset.cpp:1064-1088 `get_extruder_names_and_keysets`
            let empty = BTreeSet::new();
            let (id, variant, key_set1, key_set2) = match self.r#type {
                Type::Print => ("print_extruder_id", "print_extruder_variant", &*PRINT_OPTIONS_WITH_VARIANT, &empty),
                Type::Printer => ("printer_extruder_id", "printer_extruder_variant", &*PRINTER_OPTIONS_WITH_VARIANT_1, &*PRINTER_OPTIONS_WITH_VARIANT_2),
                Type::Filament => ("", "filament_extruder_variant", &*FILAMENT_OPTIONS_WITH_VARIANT, &empty),
            };
            update_non_diff_values_to_base_config(&mut cfg, &base.config, &cfg_keys, different_settings_list, id, variant, key_set1, key_set2)?;
        }
        Ok((cfg, cfg_keys))
    }

    /// Preset.cpp:3028-3299 `PresetCollection::load_external_preset`: a preset of a project over the engine's own. `select` is
    /// `LoadAndSelect::Always`; without it the C++ is asked for `OnlyIfModified`, as no filament loaded before can be a modified
    /// one. Returns the name of the preset.
    pub fn load_external_preset(
        &mut self,
        path: &str,
        original_name: &str,
        combined_config: &DynamicPrintConfig,
        different_settings_list: &BTreeSet<String>,
        select: bool,
        filament_id: &str,
    ) -> CfgResult<String> {
        // The name of the file, derived from the source file name.
        let name = Path::new(path).file_name().map_or(String::new(), |name| name.to_string_lossy().into_owned());
        // Try to match the original_name against the "renamed_from" profile names of loaded system profiles.
        let mut found = self.find_or_renamed(original_name)?;
        let found_by_name = found.is_some();

        let (mut cfg, mut keys) = self.load_external_config(combined_config, different_settings_list, found.as_ref())?;
        // A project stores no filament compatible lists and a process's only as print_compatible_printers, so cfg fills a missing list from
        // the default or parent preset, which is not applied over an existing preset.
        if self.r#type == Type::Filament || (self.r#type == Type::Print && found_by_name && !combined_config.has("compatible_printers")) {
            keys.retain(|key| key != "compatible_printers" && key != "compatible_prints");
        }
        let mut inherits = string_mut(&mut cfg, "inherits")?.clone();

        // Is there a preset already loaded with the name stored inside the config?
        let same = |preset: &Preset, cfg: &DynamicPrintConfig| profile_print_params_same(&preset.config, cfg);
        let mut matches = found.as_ref().map_or(Ok(false), |preset| same(preset, &cfg))?;
        if !found_by_name && !inherits.is_empty() {
            // Try to use a system profile as a base to select the system profile
            // and override its settings with the loaded ones.
            found = self.find_or_renamed(&inherits)?;
            matches = found.as_ref().map_or(Ok(false), |preset| same(preset, &cfg))?;
        }
        if let Some(existing) = found {
            if matches {
                // The preset exists and it matches the values stored inside config.
                if select {
                    self.select_preset(&existing.name);
                }
                return Ok(existing.name);
            }
            if select {
                // Select the existing preset and override it with new values, so that
                // the differences will be shown in the preset editor against the referenced profile.
                self.select_preset(&existing.name);
                self.edited_preset.config.apply_only(&cfg, &keys, true)?;
                return Ok(existing.name);
            }
            // for other filaments under AMS
            if existing.is_project_embedded {
                // update the properties back to the preset
                self.presets.get_mut(&existing.name).expect("a preset of the project").config.apply_only(&cfg, &keys, true)?;
                return Ok(existing.name);
            }
            if inherits.is_empty() {
                // Update the "inherits" field.
                // There is a profile with the same name already loaded. Should we update the "inherits" field?
                inherits = if existing.is_system { existing.name.clone() } else { existing.inherits() };
                *string_mut(&mut cfg, "inherits")? = inherits.clone();
            }
            // The new preset built from cfg copies compatible_printers and compatible_prints from the filament the project names, since the
            // project does not store them.
            if self.r#type == Type::Filament && found_by_name {
                cfg.apply_only(&existing.config, &["compatible_printers", "compatible_prints"].map(str::to_owned), false)?;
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
            let Some(preset) = self.find_preset_internal(&new_name)? else {
                // Unique profile name. Insert a new profile.
                break;
            };
            if same(preset, &cfg)? {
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
            // Orca: resolve via find_preset2 so a renamed/removed-and-matched parent still yields its filament_id
            filament_id = self.find_preset2(&inherits, true)?.map(|parent| parent.filament_id).unwrap_or_default();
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

/// The configuration of a kind's default preset (PresetBundle.cpp:689-745).
pub fn default_config(r#type: Type) -> CfgResult<DynamicPrintConfig> {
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
        for key in config.keys() {
            if let Some(opt) = config.option_mut(&key, false)?.filter(|opt| is_filament_extruder_override_key(&key) && opt.nullable()) {
                opt.deserialize("nil", false)?;
            }
        }
    }
    Ok(config)
}
