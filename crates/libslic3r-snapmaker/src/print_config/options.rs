//! Snapmaker Orca's options where they are not Bambu Studio's: 253 of Bambu Studio's 741 are
//! gone, 412 changed, 218 added. Written by scripts/parity/engine_options.py from the table the
//! C++ engine builds (tests/data/print_config_def.txt.gz); do not edit. Line numbers are those of the
//! engine's PrintConfig.cpp at the pin.

use super::enums;
use libslic3r::config::*;
use libslic3r::geometry::Vec2d;
use libslic3r::print_config::config_def::PrintConfigDef;

fn strings(v: &[&str]) -> Vec<String> {
    v.iter().map(|s| s.to_string()).collect()
}

/// Bambu Studio's options Snapmaker Orca does not have.
pub const GONE: [&str; 253] = [
    "additional_fan_full_speed_layer", "ams_filament_load_time_ams", "ams_filament_load_time_ams_lite",
    "ams_filament_load_time_n3f_s", "ams_filament_unload_time_ams", "ams_filament_unload_time_ams_lite",
    "ams_filament_unload_time_n3f_s", "ams_nozzle_idx", "apply_scarf_seam_on_circles",
    "aux_fan_independent_control", "aux_fan_standard_side", "avoid_crossing_wall_includes_support",
    "bed_heat_soak_area", "bed_temperature_formula", "chamber_temperatures", "circle_compensation_manual_offset",
    "circle_compensation_speed", "close_additional_fan_first_x_layers", "close_optional_fan_first_x_layers",
    "conformal_hub_radius", "conformal_infill", "conformal_link_flip_layers", "conformal_link_keep_layers",
    "conformal_pole", "conformal_ray_count", "conformal_stagger", "cooling_filter_enabled", "counter_coef_1",
    "counter_coef_2", "counter_coef_3", "counter_limit_max", "counter_limit_min", "cross_part_color_penetration",
    "default_ams_type", "default_nozzle_volume_type", "default_wipe_tower_pos", "detect_floating_vertical_shell",
    "diameter_limit", "effect_plate_temp", "effect_plate_temp_initial_layer", "embedding_wall_into_infill",
    "enable_circle_compensation", "enable_filament_dynamic_map", "enable_height_slowdown",
    "enable_mixed_color_sublayer", "enable_order_independent_overlap_carving", "enable_pre_heating",
    "enable_support_ironing", "enable_wrapping_detection", "extruder_ams_count", "extruder_clearance_dist_to_rod",
    "extruder_clearance_max_radius", "extruder_max_nozzle_count", "extruder_nozzle_count",
    "extruder_nozzle_diameter", "extruder_nozzle_slot", "extruder_nozzle_stats", "extruder_nozzle_stats_new",
    "extruder_nozzle_volume_type", "extruder_printable_area", "extruder_printable_height", "extruder_type",
    "extruder_variant_list", "fan_direction", "farthest_point_timelapse", "filament_adaptive_volumetric_speed",
    "filament_bridge_speed", "filament_change_length", "filament_change_length_nc", "filament_colour_type",
    "filament_cooling_before_tower", "filament_dev_ams_drying_ams_limitations",
    "filament_dev_ams_drying_heat_distortion_temperature", "filament_dev_ams_drying_temperature",
    "filament_dev_ams_drying_time", "filament_dev_chamber_drying_bed_temperature",
    "filament_dev_chamber_drying_time", "filament_dev_drying_cooling_temperature",
    "filament_dev_drying_softening_temperature", "filament_dev_value_count", "filament_diameter_map",
    "filament_enable_overhang_speed", "filament_extruder_compatibility", "filament_extruder_variant",
    "filament_flush_temp", "filament_flush_temp_fast", "filament_flush_volumetric_speed",
    "filament_idle_travel_cooling_enabled", "filament_is_mixed", "filament_map", "filament_map_2",
    "filament_map_mode", "filament_metal_stickiness", "filament_mixed_components", "filament_mixed_gradient",
    "filament_mixed_gradient_curve", "filament_mixed_gradient_per_part", "filament_mixed_gradient_range",
    "filament_mixed_sublayer_ratios", "filament_multi_colour", "filament_nozzle_map", "filament_overhang_1_4_speed",
    "filament_overhang_2_4_speed", "filament_overhang_3_4_speed", "filament_overhang_4_4_speed",
    "filament_overhang_totally_speed", "filament_pre_cooling_temperature", "filament_pre_cooling_temperature_nc",
    "filament_pre_heating_enabled", "filament_preheat_temperature_delta", "filament_prime_tower_speed_factor_curve",
    "filament_prime_volume", "filament_prime_volume_nc", "filament_printable", "filament_ramming_travel_time",
    "filament_ramming_travel_time_nc", "filament_ramming_volumetric_speed", "filament_ramming_volumetric_speed_nc",
    "filament_retract_length_nc", "filament_scarf_gap", "filament_scarf_height", "filament_scarf_length",
    "filament_scarf_seam_type", "filament_self_index", "filament_tower_interface_purge_volume",
    "filament_velocity_adaptation_factor", "filament_volume_map", "fins_extrude_safe_temp",
    "first_x_layer_fan_speed", "first_x_layer_optional_fan_speed", "first_x_layer_part_fan_speed",
    "flush_multiplier_fast", "grab_length", "group_algo_with_time", "handle_hotend_as_extruder",
    "has_filament_switcher", "hole_coef_1", "hole_coef_2", "hole_coef_3", "hole_limit_max", "hole_limit_min",
    "hotend_cooling_rate", "hotend_cooling_rate_on_rack", "hotend_heating_rate", "impact_strength_z",
    "infill_instead_top_bottom_surfaces", "infill_rotate_step", "initial_layer_flow_ratio",
    "initial_layer_infill_line_width", "initial_layer_travel_acceleration", "internal_bridge_support_thickness",
    "ironing_direction", "locked_skeleton_infill_pattern", "locked_skin_infill_pattern", "long_retractions_when_ec",
    "machine_bed_mass_Y", "machine_hotend_change_time", "machine_max_force_Y", "machine_max_printed_mass",
    "machine_prepare_compensation_time", "machine_switch_extruder_time", "master_extruder_id",
    "min_temperature_when_ec", "modifier_ignore_infill", "monotonic_travel_into_wall", "multi_nozzle_diameter_mode",
    "no_slow_down_for_cooling_on_outwalls", "nozzle_flush_dataset", "optional_cooling_fan_speed",
    "optional_fan_full_speed_layer", "override_filament_scarf_seam_setting", "override_process_overhang_speed",
    "periodic_modifier", "periodic_modifier_apply_layers", "periodic_modifier_skip_layers", "physical_extruder_map",
    "pre_start_fan_time", "prime_tower_acceleration", "prime_tower_extra_rib_length", "prime_tower_feedrate_factor",
    "prime_tower_fillet_wall", "prime_tower_flat_ironing", "prime_tower_infill_gap", "prime_tower_ironing_speed",
    "prime_tower_lift_height", "prime_tower_lift_speed", "prime_tower_line_ironing", "prime_tower_line_width",
    "prime_tower_max_speed", "prime_tower_ramming_line_width", "prime_tower_rib_wall", "prime_tower_rib_width",
    "prime_tower_side_scrape", "prime_tower_side_scrape_along_length", "prime_tower_side_scrape_face",
    "prime_tower_side_scrape_height", "prime_tower_side_scrape_length", "prime_tower_side_scrape_point_spacing",
    "prime_tower_side_scrape_speed", "prime_tower_side_scrape_wall_gap", "prime_tower_skip_points",
    "prime_tower_tail_slowdown_volume", "prime_tower_tail_speed_factor", "prime_tower_wipe_distance",
    "prime_tower_wipe_speed", "prime_volume_mode", "print_extruder_id", "print_extruder_variant",
    "print_in_clockwise", "printer_extruder_id", "printer_extruder_variant", "printer_nozzle_diameter_mode",
    "process_notes", "process_nozzle_diameter_mode", "project_support_bottom_z_distance",
    "project_support_top_z_distance", "reduce_infill_retraction_mode", "retraction_distances_when_ec",
    "role_base_wipe_speed", "seam_embedded_headroom", "seam_placement_away_from_overhangs", "seam_slope_gap",
    "skirt_per_object", "slowdown_end_acc", "slowdown_end_height", "slowdown_end_speed", "slowdown_start_acc",
    "slowdown_start_height", "slowdown_start_speed", "smooth_coefficient", "smooth_speed_discontinuity_area",
    "sparse_infill_anchor", "sparse_infill_anchor_max", "sparse_infill_lattice_angle_1",
    "sparse_infill_lattice_angle_2", "sub_top_surface_pattern", "support_cooling_filter", "support_fast_purge_mode",
    "support_ironing_direction", "support_ironing_inset", "support_ironing_speed", "support_object_skip_flush",
    "sync_auxiliary_fan_to_second_fan", "thumbnail_size", "top_area_threshold", "top_one_wall_type",
    "top_z_overrides_xy_distance", "vertical_shell_speed", "volumetric_speed_coefficients",
    "wrapping_detection_gcode", "wrapping_detection_layers", "wrapping_exclude_area",
    "z_direction_outwall_speed_continuous",
];

/// Every option, in the order the engine defines them (`serialization_key_ordinal`), some twice.
pub const ORDER: [&str; 710] = [
    "printer_technology", "printable_area", "bed_exclude_area", "bed_custom_texture", "bed_custom_model",
    "elefant_foot_compensation", "elefant_foot_compensation_layers", "layer_height", "printable_height",
    "preferred_orientation", "preset_names", "bbl_use_printhost", "print_host", "print_host_webui",
    "printhost_apikey", "printhost_port", "printhost_cafile", "printhost_user", "printhost_password",
    "printhost_ssl_ignore_revoke", "preset_names", "printhost_authorization_type", "preset_name",
    "reduce_crossing_wall", "max_travel_detour_distance", "supertack_plate_temp", "cool_plate_temp",
    "textured_cool_plate_temp", "eng_plate_temp", "hot_plate_temp", "textured_plate_temp",
    "graphic_effect_plate_temp", "supertack_plate_temp_initial_layer", "cool_plate_temp_initial_layer",
    "textured_cool_plate_temp_initial_layer", "eng_plate_temp_initial_layer", "hot_plate_temp_initial_layer",
    "textured_plate_temp_initial_layer", "graphic_effect_plate_temp_initial_layer", "curr_bed_type",
    "default_bed_type", "first_layer_print_sequence", "other_layers_print_sequence",
    "other_layers_print_sequence_nums", "first_layer_sequence_choice", "other_layers_sequence_choice",
    "before_layer_change_gcode", "bottom_shell_layers", "bottom_shell_thickness", "bottom_color_penetration_layers",
    "gap_fill_target", "enable_overhang_bridge_fan", "overhang_fan_speed", "overhang_fan_threshold",
    "overhang_threshold_participating_cooling", "bridge_angle", "internal_bridge_angle", "bridge_density",
    "internal_bridge_density", "bridge_flow", "internal_bridge_flow", "top_solid_infill_flow_ratio",
    "bottom_solid_infill_flow_ratio", "precise_outer_wall", "only_one_wall_top", "min_width_top_surface",
    "only_one_wall_first_layer", "extra_perimeters_on_overhangs", "overhang_reverse",
    "overhang_reverse_internal_only", "counterbore_hole_bridging", "overhang_reverse_threshold",
    "enable_overhang_speed", "slowdown_for_curled_perimeters", "overhang_1_4_speed", "overhang_2_4_speed",
    "overhang_3_4_speed", "overhang_4_4_speed", "overhang_totally_speed", "bridge_speed", "internal_bridge_speed",
    "brim_width", "brim_type", "brim_object_gap", "brim_ears", "brim_ears_max_angle", "brim_ears_detection_length",
    "compatible_printers", "upward_compatible_machine", "compatible_printers_condition", "compatible_prints",
    "compatible_prints_condition", "compatible_machine_expression_group", "compatible_process_expression_group",
    "different_settings_to_system", "print_compatible_printers", "print_sequence", "print_order",
    "slow_down_for_layer_cooling", "cooling_slowdown_logic", "cooling_perimeter_transition_distance",
    "default_acceleration", "default_filament_profile", "default_print_profile", "activate_air_filtration",
    "during_print_exhaust_fan_speed", "complete_print_exhaust_fan_speed", "close_fan_the_first_x_layers",
    "bridge_no_support", "thick_bridges", "thick_internal_bridges", "enable_extra_bridge_layer",
    "dont_filter_internal_bridges", "max_bridge_length", "machine_end_gcode", "printing_by_object_gcode",
    "filament_end_gcode", "ensure_vertical_shell_thickness", "top_surface_pattern", "bottom_surface_pattern",
    "internal_solid_infill_pattern", "outer_wall_line_width", "outer_wall_speed", "small_perimeter_speed",
    "small_perimeter_threshold", "wall_sequence", "is_infill_first", "wall_direction", "extruder",
    "extruder_clearance_height_to_rod", "extruder_clearance_height_to_lid", "extruder_clearance_radius",
    "nozzle_height", "bed_mesh_min", "bed_mesh_max", "bed_mesh_probe_distance", "adaptive_bed_mesh_margin",
    "extruder_colour", "extruder_offset", "filament_flow_ratio", "print_flow_ratio", "enable_pressure_advance",
    "pressure_advance", "adaptive_pressure_advance", "adaptive_pressure_advance_model",
    "adaptive_pressure_advance_overhangs", "adaptive_pressure_advance_bridges", "line_width",
    "reduce_fan_stop_start_freq", "dont_slow_down_outer_wall", "fan_cooling_layer_time", "default_filament_colour",
    "filament_colour", "filament_multi_colors", "filament_colour_mode", "thumb0", "thumb1", "filament_notes",
    "required_nozzle_HRC", "filament_max_volumetric_speed", "machine_load_filament_time",
    "machine_unload_filament_time", "machine_tool_change_time", "tool_change_temprature_wait", "filament_diameter",
    "pellet_flow_coefficient", "filament_shrink", "filament_shrinkage_compensation_z", "filament_loading_speed",
    "filament_loading_speed_start", "filament_unloading_speed", "filament_unloading_speed_start",
    "filament_toolchange_delay", "filament_cooling_moves", "filament_stamping_loading_speed",
    "filament_stamping_distance", "filament_tower_interface_pre_extrusion_dist",
    "filament_tower_interface_pre_extrusion_length", "filament_tower_interface_print_temp",
    "filament_cooling_initial_speed", "filament_minimal_purge_on_wipe_tower", "filament_cooling_final_speed",
    "filament_ramming_parameters", "filament_multitool_ramming", "filament_multitool_ramming_volume",
    "filament_multitool_ramming_flow", "filament_density", "filament_type", "filament_soluble",
    "filament_is_support", "filament_is_high_temperature", "temperature_vitrification", "filament_cost",
    "filament_settings_id", "filament_ids", "filament_vendor", "infill_direction", "solid_infill_direction",
    "sparse_infill_density", "align_infill_direction_to_model", "extra_solid_infills", "fill_multiline",
    "sparse_infill_pattern", "lateral_lattice_angle_1", "lateral_lattice_angle_2", "infill_overhang_angle",
    "infill_anchor", "infill_anchor_max", "outer_wall_acceleration", "inner_wall_acceleration",
    "travel_acceleration", "travel_short_distance_acceleration", "top_surface_acceleration",
    "outer_wall_acceleration", "bridge_acceleration", "sparse_infill_acceleration",
    "internal_solid_infill_acceleration", "initial_layer_acceleration", "first_layer_travel_acceleration",
    "accel_to_decel_enable", "accel_to_decel_factor", "default_jerk", "default_junction_deviation",
    "outer_wall_jerk", "inner_wall_jerk", "top_surface_jerk", "infill_jerk", "initial_layer_jerk", "travel_jerk",
    "first_layer_travel_jerk", "initial_layer_line_width", "initial_layer_print_height", "initial_layer_speed",
    "initial_layer_infill_speed", "initial_layer_travel_speed", "slow_down_layers",
    "nozzle_temperature_initial_layer", "full_fan_speed_layer", "support_material_interface_fan_speed",
    "internal_bridge_fan_speed", "ironing_fan_speed", "fuzzy_skin", "fuzzy_skin_thickness",
    "fuzzy_skin_point_distance", "fuzzy_skin_first_layer", "fuzzy_skin_mode", "fuzzy_skin_noise_type",
    "fuzzy_skin_scale", "fuzzy_skin_octaves", "fuzzy_skin_persistence", "filter_out_gap_fill", "gap_infill_speed",
    "precise_z_height", "enable_arc_fitting", "gcode_add_line_number", "scan_first_layer", "nozzle_type",
    "nozzle_hrc", "printer_structure", "best_object_pos", "auxiliary_fan", "fan_speedup_time",
    "fan_speedup_overhangs", "fan_kickstart", "time_cost", "support_chamber_temp_control", "support_air_filtration",
    "gcode_flavor", "pellet_modded_printer", "support_multi_bed_types", "gcode_label_objects", "exclude_object",
    "gcode_comments", "infill_combination", "infill_shift_step", "sparse_infill_rotate_template",
    "solid_infill_rotate_template", "skeleton_infill_density", "skin_infill_density", "skin_infill_depth",
    "infill_lock_depth", "skin_infill_line_width", "skeleton_infill_line_width", "symmetric_infill_y_axis",
    "infill_combination_max_layer_height", "sparse_infill_filament", "sparse_infill_line_width",
    "infill_wall_overlap", "top_bottom_infill_wall_overlap", "external_infill_margin", "sparse_infill_speed",
    "inherits", "inherits_group", "interface_shells", "mmu_segmented_region_max_width",
    "mmu_segmented_region_interlocking_depth", "interlocking_beam", "interlocking_beam_width",
    "interlocking_orientation", "interlocking_beam_layer_count", "interlocking_depth",
    "interlocking_boundary_avoidance", "calib_flowrate_topinfill_special_order", "ironing_type", "ironing_pattern",
    "ironing_flow", "ironing_spacing", "ironing_inset", "ironing_speed", "ironing_angle", "layer_change_gcode",
    "time_lapse_gcode", "silent_mode", "emit_machine_limits_to_gcode", "machine_pause_gcode",
    "template_custom_gcode", "small_area_infill_flow_compensation", "small_area_infill_flow_compensation_model",
    "has_scarf_joint_seam", "machine_max_speed_x", "machine_max_acceleration_x", "machine_max_jerk_x",
    "machine_max_speed_y", "machine_max_acceleration_y", "machine_max_jerk_y", "machine_max_speed_z",
    "machine_max_acceleration_z", "machine_max_jerk_z", "machine_max_speed_e", "machine_max_acceleration_e",
    "machine_max_jerk_e", "machine_max_junction_deviation", "machine_min_extruding_rate", "machine_min_travel_rate",
    "machine_max_acceleration_extruding", "machine_max_acceleration_retracting", "machine_max_acceleration_travel",
    "resonance_avoidance", "min_resonance_avoidance_speed", "max_resonance_avoidance_speed", "fan_max_speed",
    "max_layer_height", "max_volumetric_extrusion_rate_slope", "max_volumetric_extrusion_rate_slope_segment_length",
    "extrusion_rate_smoothing_external_perimeter_only", "fan_min_speed", "additional_cooling_fan_speed",
    "min_layer_height", "slow_down_min_speed", "nozzle_diameter", "notes", "host_type", "nozzle_volume",
    "filament_volume_type", "nozzle_volume_type", "project_schema_version", "filament_flow_support",
    "process_flow_support", "printer_flow_support", "filament_grouping_mode", "filament_flow_step_size",
    "cooling_tube_retraction", "cooling_tube_length", "high_current_on_filament_swap", "parking_pos_retraction",
    "extra_loading_move", "start_end_points", "reduce_infill_retraction", "ooze_prevention", "filename_format",
    "make_overhang_printable", "make_overhang_printable_angle", "make_overhang_printable_hole_size",
    "detect_overhang_wall", "wall_filament", "inner_wall_line_width", "inner_wall_speed", "wall_loops",
    "alternate_extra_wall", "post_process", "mixed_color_layer_height_a", "mixed_color_layer_height_b",
    "mixed_filament_gradient_mode", "mixed_filament_height_lower_bound", "mixed_filament_height_upper_bound",
    "mixed_filament_advanced_dithering", "mixed_filament_pointillism_pixel_size",
    "mixed_filament_pointillism_line_gap", "mixed_filament_component_bias_enabled",
    "mixed_filament_surface_indentation", "mixed_filament_region_collapse", "mixed_filament_definitions",
    "dithering_z_step_size", "dithering_local_z_mode", "dithering_local_z_whole_objects",
    "dithering_local_z_infill", "dithering_local_z_direct_multicolor", "dithering_step_painted_zones_only",
    "printer_model", "printer_notes", "printer_variant", "print_settings_id", "printer_settings_id",
    "raft_contact_distance", "raft_expansion", "raft_first_layer_density", "raft_first_layer_expansion",
    "raft_layers", "resolution", "retraction_minimum_travel", "retract_before_wipe", "retract_when_changing_layer",
    "retraction_length", "enable_long_retraction_when_cut", "long_retractions_when_cut",
    "retraction_distances_when_cut", "retract_length_toolchange", "z_hop", "retract_lift_above",
    "retract_lift_below", "z_hop_types", "z_hop_when_prime", "travel_slope", "retract_lift_above",
    "retract_lift_below", "retract_lift_enforce", "retract_restart_extra", "retract_restart_extra_toolchange",
    "retraction_speed", "deretraction_speed", "use_firmware_retraction", "bbl_calib_mark_logo", "disable_m73",
    "seam_position", "staggered_inner_seams", "seam_gap", "seam_slope_type", "seam_slope_conditional",
    "scarf_angle_threshold", "scarf_overhang_threshold", "scarf_joint_speed", "scarf_joint_flow_ratio",
    "seam_slope_start_height", "seam_slope_entire_loop", "seam_slope_min_length", "seam_slope_steps",
    "seam_slope_inner_walls", "role_based_wipe_speed", "wipe_on_loops", "wipe_before_external_loop", "wipe_speed",
    "skirt_distance", "skirt_start_angle", "skirt_height", "single_loop_draft_shield", "draft_shield", "skirt_type",
    "skirt_loops", "skirt_speed", "min_skirt_length", "slow_down_layer_time", "minimum_sparse_infill_area",
    "solid_infill_filament", "internal_solid_infill_line_width", "internal_solid_infill_speed", "spiral_mode",
    "spiral_mode_smooth", "spiral_mode_max_xy_smoothing", "spiral_starting_flow_ratio",
    "spiral_finishing_flow_ratio", "timelapse_type", "standby_temperature_delta", "preheat_time",
    "delta_temperature", "preheat_steps", "machine_start_gcode", "filament_start_gcode",
    "single_extruder_multi_material", "manual_filament_change", "purge_in_prime_tower", "enable_filament_ramming",
    "ramming_line_width_ratio", "enable_change_pressure_when_wiping", "ramming_pressure_advance_value",
    "wipe_tower_no_sparse_layers", "single_extruder_multi_material_priming", "slice_closing_radius", "slicing_mode",
    "enable_overlap_area_carving", "z_offset", "enable_support", "support_type", "support_object_xy_distance",
    "support_object_first_layer_gap", "support_angle", "support_on_build_plate_only",
    "support_critical_regions_only", "support_remove_small_overhang", "support_top_z_distance",
    "support_bottom_z_distance", "enforce_support_layers", "support_filament", "support_interface_not_for_body",
    "support_line_width", "support_interface_loop_pattern", "support_interface_filament",
    "support_interface_top_layers", "support_interface_bottom_layers", "support_interface_spacing",
    "support_interface_min_area", "support_bottom_interface_spacing", "support_interface_speed",
    "support_base_pattern", "support_interface_pattern", "support_base_pattern_spacing", "support_expansion",
    "support_speed", "support_style", "independent_support_layer_height", "support_threshold_angle",
    "support_threshold_overlap", "tree_support_branch_angle", "tree_support_branch_angle_organic",
    "tree_support_transition_layers", "support_transition_perimeter", "support_transition_speed",
    "support_transition_flow_ratio", "tree_support_angle_slow", "tree_support_branch_distance",
    "tree_support_branch_distance_organic", "tree_support_top_rate", "tree_support_adaptive_layer_height",
    "tree_support_auto_brim", "tree_support_brim_width", "tree_support_tip_diameter",
    "tree_support_branch_diameter", "tree_support_branch_diameter_angle", "tree_support_branch_diameter_organic",
    "tree_support_wall_count", "tree_support_with_infill", "support_ironing", "support_ironing_pattern",
    "support_ironing_flow", "support_ironing_spacing", "activate_chamber_temp_control", "chamber_temperature",
    "nozzle_temperature", "nozzle_temperature_range_low", "nozzle_temperature_range_high", "head_wrap_detect_zone",
    "detect_thin_wall", "change_filament_gcode", "change_extrusion_role_gcode", "top_surface_line_width",
    "top_surface_speed", "top_shell_layers", "top_shell_thickness", "top_color_penetration_layers",
    "top_surface_density", "bottom_surface_density", "travel_speed", "travel_speed_z", "wipe", "wipe_distance",
    "enable_prime_tower", "enable_tower_interface_features", "enable_tower_interface_cooldown_during_tower",
    "flush_volumes_vector", "flush_volumes_matrix", "flush_multiplier", "prime_volume", "wipe_tower_x",
    "wipe_tower_y", "prime_tower_width", "wipe_tower_rotation_angle", "prime_tower_brim_width",
    "prime_tower_brim_chamfer", "prime_tower_brim_chamfer_max_width", "wipe_tower_cone_angle",
    "wipe_tower_max_purge_speed", "wipe_tower_wall_type", "wipe_tower_extra_rib_length", "wipe_tower_rib_width",
    "wipe_tower_fillet_wall", "wipe_tower_filament", "wipe_tower_wall_gap", "prime_tower_enable_framework",
    "wiping_volumes_extruders", "flush_into_infill", "flush_into_support", "flush_into_objects",
    "wipe_tower_bridging", "wipe_tower_extra_spacing", "wipe_tower_extra_flow", "local_z_wipe_tower_purge_lines",
    "idle_temperature", "filament_tower_ironing_area", "filament_adhesiveness_category", "xy_hole_compensation",
    "xy_contour_compensation", "hole_to_polyhole", "hole_to_polyhole_threshold", "hole_to_polyhole_twisted",
    "thumbnails", "thumbnails_format", "use_relative_e_distances", "wall_generator", "wall_transition_length",
    "wall_transition_filter_deviation", "wall_transition_angle", "wall_distribution_count", "min_feature_size",
    "min_length_factor", "initial_layer_min_bead_width", "min_bead_width", "filament_retraction_length",
    "filament_z_hop", "filament_z_hop_types", "filament_retract_lift_above", "filament_retract_lift_below",
    "filament_retract_lift_enforce", "filament_retraction_speed", "filament_deretraction_speed",
    "filament_retract_restart_extra", "filament_retraction_minimum_travel", "filament_wipe_distance",
    "filament_retract_when_changing_layer", "filament_wipe", "filament_retract_before_wipe",
    "filament_long_retractions_when_cut", "filament_retraction_distances_when_cut",
    "filament_retract_length_toolchange", "filament_retract_restart_extra_toolchange",
    "detect_narrow_internal_solid_infill", "display_width", "display_height", "display_pixels_x",
    "display_pixels_y", "display_mirror_x", "display_mirror_y", "display_orientation", "fast_tilt_time",
    "slow_tilt_time", "area_fill", "relative_correction", "relative_correction_x", "relative_correction_y",
    "relative_correction_z", "absolute_correction", "elefant_foot_min_width", "gamma_correction", "material_colour",
    "material_type", "initial_layer_height", "bottle_volume", "bottle_weight", "material_density", "bottle_cost",
    "faded_layers", "min_exposure_time", "max_exposure_time", "exposure_time", "min_initial_exposure_time",
    "max_initial_exposure_time", "initial_exposure_time", "material_correction", "material_correction_x",
    "material_correction_y", "material_correction_z", "material_vendor", "default_sla_material_profile",
    "sla_material_settings_id", "default_sla_print_profile", "sla_print_settings_id", "supports_enable",
    "support_head_front_diameter", "support_head_penetration", "support_head_width", "support_pillar_diameter",
    "support_small_pillar_diameter_percent", "support_max_bridges_on_pillar", "support_pillar_connection_mode",
    "support_buildplate_only", "support_pillar_widening_factor", "support_base_diameter", "support_base_height",
    "support_base_safety_distance", "support_critical_angle", "support_max_bridge_length",
    "support_max_pillar_link_distance", "support_object_elevation", "support_points_density_relative",
    "support_points_minimal_distance", "pad_enable", "pad_wall_thickness", "pad_wall_height", "pad_brim_size",
    "pad_max_merge_distance", "pad_wall_slope", "pad_around_object", "pad_around_object_everywhere",
    "pad_object_gap", "pad_object_connector_stride", "pad_object_connector_width",
    "pad_object_connector_penetration", "hollowing_enable", "hollowing_min_thickness", "hollowing_quality",
    "hollowing_closing_distance", "material_print_speed",
];

/// The options both engines have, where they differ.
pub fn changed(this: &mut PrintConfigDef) {
    let mut def: &mut ConfigOptionDef;
    // PrintConfig.cpp:534
    def = this.options.get_mut("printable_area").expect("printable_area");
    def.gui_type = GUIType::Undefined;
    // PrintConfig.cpp:561
    def = this.options.get_mut("elefant_foot_compensation").expect("elefant_foot_compensation");
    def.tooltip = "Shrinks the initial layer on build plate to compensate for elephant foot effect.".to_string();
    // PrintConfig.cpp:581
    def = this.options.get_mut("layer_height").expect("layer_height");
    def.tooltip = "Slicing height for each layer. Smaller layer height means more accurate and more printing time.".to_string();
    // PrintConfig.cpp:589
    def = this.options.get_mut("printable_height").expect("printable_height");
    def.tooltip = "Maximum printable height which is limited by mechanism of printer.".to_string();
    def.max = 214700.0;
    // PrintConfig.cpp:609
    def = this.options.get_mut("preset_names").expect("preset_names");
    def.tooltip = "Names of presets related to the physical printer.".to_string();
    // PrintConfig.cpp:622
    def = this.options.get_mut("print_host").expect("print_host");
    def.tooltip = "Snapmaker Orca can upload G-code files to a printer host. This field should contain the hostname, IP address or URL of the printer host instance. Print host behind HAProxy with basic auth enabled can be accessed by putting the user name and password into the URL in the following format: https://username:password@your-octopi-address/".to_string();
    // PrintConfig.cpp:632
    def = this.options.get_mut("print_host_webui").expect("print_host_webui");
    def.tooltip = "Specify the URL of your device user interface if it's not same as print_host.".to_string();
    // PrintConfig.cpp:639
    def = this.options.get_mut("printhost_apikey").expect("printhost_apikey");
    def.tooltip = "Snapmaker Orca can upload G-code files to a printer host. This field should contain the API Key or the password required for authentication.".to_string();
    // PrintConfig.cpp:647
    def = this.options.get_mut("printhost_port").expect("printhost_port");
    def.tooltip = "Name of the printer.".to_string();
    // PrintConfig.cpp:720
    def = this.options.get_mut("reduce_crossing_wall").expect("reduce_crossing_wall");
    def.label = "Avoid crossing walls".to_string();
    def.tooltip = "Detour and avoid to travel across wall which may cause blob on surface".to_string();
    // PrintConfig.cpp:727
    def = this.options.get_mut("max_travel_detour_distance").expect("max_travel_detour_distance");
    def.label = "Avoid crossing walls - Max detour length".to_string();
    def.tooltip = "Maximum detour distance for avoiding crossing wall. Don't detour if the detour distance is larger than this value. Detour length could be specified either as an absolute value or as percentage (for example 50%) of a direct travel path. Zero to disable.".to_string();
    // PrintConfig.cpp:740
    def = this.options.get_mut("supertack_plate_temp").expect("supertack_plate_temp");
    def.tooltip = "Bed temperature for layers except the initial one. A value of 0 means the filament does not support printing on this plate.".to_string();
    def.sidetext = "℃".to_string();
    // PrintConfig.cpp:750
    def = this.options.get_mut("cool_plate_temp").expect("cool_plate_temp");
    def.tooltip = "Bed temperature for layers except the initial one. A value of 0 means the filament does not support printing on this plate.".to_string();
    def.sidetext = "℃".to_string();
    def.max = 300.0;
    // PrintConfig.cpp:770
    def = this.options.get_mut("eng_plate_temp").expect("eng_plate_temp");
    def.tooltip = "Bed temperature for layers except the initial one. A value of 0 means the filament does not support printing on this plate.".to_string();
    def.sidetext = "℃".to_string();
    def.max = 300.0;
    // PrintConfig.cpp:780
    def = this.options.get_mut("hot_plate_temp").expect("hot_plate_temp");
    def.tooltip = "Bed temperature for layers except the initial one. A value of 0 means the filament does not support printing on this plate.".to_string();
    def.sidetext = "℃".to_string();
    def.max = 300.0;
    // PrintConfig.cpp:790
    def = this.options.get_mut("textured_plate_temp").expect("textured_plate_temp");
    def.tooltip = "Bed temperature for layers except the initial one. A value of 0 means the filament does not support printing on this plate.".to_string();
    def.sidetext = "℃".to_string();
    def.max = 300.0;
    // PrintConfig.cpp:810
    def = this.options.get_mut("supertack_plate_temp_initial_layer").expect("supertack_plate_temp_initial_layer");
    def.tooltip = "Bed temperature of the initial layer. A value of 0 means the filament does not support printing on this plate.".to_string();
    def.sidetext = "℃".to_string();
    // PrintConfig.cpp:820
    def = this.options.get_mut("cool_plate_temp_initial_layer").expect("cool_plate_temp_initial_layer");
    def.tooltip = "Bed temperature of the initial layer. A value of 0 means the filament does not support printing on this plate.".to_string();
    def.sidetext = "℃".to_string();
    // PrintConfig.cpp:840
    def = this.options.get_mut("eng_plate_temp_initial_layer").expect("eng_plate_temp_initial_layer");
    def.tooltip = "Bed temperature of the initial layer. A value of 0 means the filament does not support printing on this plate.".to_string();
    def.sidetext = "℃".to_string();
    def.max = 300.0;
    // PrintConfig.cpp:850
    def = this.options.get_mut("hot_plate_temp_initial_layer").expect("hot_plate_temp_initial_layer");
    def.tooltip = "Bed temperature of the initial layer. A value of 0 means the filament does not support printing on this plate.".to_string();
    def.sidetext = "℃".to_string();
    def.min = i32::MIN as f64;
    def.max = 300.0;
    // PrintConfig.cpp:859
    def = this.options.get_mut("textured_plate_temp_initial_layer").expect("textured_plate_temp_initial_layer");
    def.tooltip = "Bed temperature of the initial layer. A value of 0 means the filament does not support printing on this plate.".to_string();
    def.sidetext = "℃".to_string();
    def.max = 300.0;
    // PrintConfig.cpp:879
    def = this.options.get_mut("curr_bed_type").expect("curr_bed_type");
    def.tooltip = "Bed types supported by the printer.".to_string();
    def.enum_values = strings(&["Cool Plate", "Engineering Plate", "High Temp Plate", "Textured PEI Plate", "Textured Cool Plate", "Supertack Plate"]);
    def.enum_labels = strings(&["Smooth Cool Plate", "Engineering Plate", "Smooth High Temp Plate", "Textured PEI Plate", "Textured Cool Plate", "Cool Plate (SuperTack)"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::BedType>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::BedType>::with_value(enums::BedType::from_i32(1))));
    // PrintConfig.cpp:968
    def = this.options.get_mut("before_layer_change_gcode").expect("before_layer_change_gcode");
    def.tooltip = "This G-code is inserted at every layer change before the Z lift.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:977
    def = this.options.get_mut("bottom_shell_layers").expect("bottom_shell_layers");
    def.tooltip = "This is the number of solid layers of bottom shell, including the bottom surface layer. When the thickness calculated by this value is thinner than bottom shell thickness, the bottom shell layers will be increased.".to_string();
    def.sidetext = "layers".to_string();
    // PrintConfig.cpp:988
    def = this.options.get_mut("bottom_shell_thickness").expect("bottom_shell_thickness");
    def.tooltip = "The number of bottom solid layers is increased when slicing if the thickness calculated by bottom shell layers is thinner than this value. This can avoid having too thin shell when layer height is small. 0 means that this setting is disabled and thickness of bottom shell is absolutely determined by bottom shell layers.".to_string();
    // PrintConfig.cpp:1000
    def = this.options.get_mut("bottom_color_penetration_layers").expect("bottom_color_penetration_layers");
    def.sidetext = "layers".to_string();
    def.min = 0.0;
    // PrintConfig.cpp:1037
    def = this.options.get_mut("enable_overhang_bridge_fan").expect("enable_overhang_bridge_fan");
    def.label = "Force cooling for overhangs and bridges".to_string();
    def.tooltip = "Enable this option to allow adjustment of the part cooling fan speed for specifically for overhangs, internal and external bridges. Setting the fan speed specifically for these features can improve overall print quality and reduce warping.".to_string();
    // PrintConfig.cpp:1044
    def = this.options.get_mut("overhang_fan_speed").expect("overhang_fan_speed");
    def.label = "Overhangs and external bridges fan speed".to_string();
    def.tooltip = "Use this part cooling fan speed when printing bridges or overhang walls with an overhang threshold that exceeds the value set in the 'Overhangs cooling threshold' parameter above. Increasing the cooling specifically for overhangs and bridges can improve the overall print quality of these features.\n\nPlease note, this fan speed is clamped on the lower end by the minimum fan speed threshold set above. It is also adjusted upwards up to the maximum fan speed threshold when the minimum layer time threshold is not met.".to_string();
    // PrintConfig.cpp:1057
    def = this.options.get_mut("overhang_fan_threshold").expect("overhang_fan_threshold");
    def.label = "Overhang cooling activation threshold".to_string();
    def.tooltip = "When the overhang exceeds this specified threshold, force the cooling fan to run at the 'Overhang Fan Speed' set below. This threshold is expressed as a percentage, indicating the portion of each line's width that is unsupported by the layer beneath it. Setting this value to 0% forces the cooling fan to run for all outer walls, regardless of the overhang degree.".to_string();
    // PrintConfig.cpp:1080
    def = this.options.get_mut("overhang_threshold_participating_cooling").expect("overhang_threshold_participating_cooling");
    def.tooltip = "Decide which overhang part join the cooling function to slow down the speed. Expressed as percentage which indicates how much width of the line is without support from the lower layer. 100% means forcing cooling for all outer wall no matter how much overhang degree.".to_string();
    // PrintConfig.cpp:1102
    def = this.options.get_mut("bridge_angle").expect("bridge_angle");
    def.label = "External bridge infill direction".to_string();
    // PrintConfig.cpp:1155
    def = this.options.get_mut("bridge_flow").expect("bridge_flow");
    def.label = "Bridge flow ratio".to_string();
    def.tooltip = "Decrease this value slightly (for example 0.9) to reduce the amount of material for bridge, to improve sag.\n\nThe actual bridge flow used is calculated by multiplying this value with the filament flow ratio, and if set, the object's flow ratio.".to_string();
    // PrintConfig.cpp:1175
    def = this.options.get_mut("top_solid_infill_flow_ratio").expect("top_solid_infill_flow_ratio");
    def.r#type = ConfigOptionType::CoFloat;
    def.nullable = false;
    def.gui_type = GUIType::Undefined;
    def.category = "Advanced".to_string();
    def.tooltip = "This factor affects the amount of material for top solid infill. You can decrease it slightly to have smooth surface finish.\n\nThe actual top surface flow used is calculated by multiplying this value with the filament flow ratio, and if set, the object's flow ratio.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(1.0)));
    // PrintConfig.cpp:1197
    def = this.options.get_mut("precise_outer_wall").expect("precise_outer_wall");
    def.tooltip = "Improve shell precision by adjusting outer wall spacing. This also improves layer consistency. NOTE: This option will be ignored for outer-inner or inner-outer-inner wall sequences.".to_string();
    def.mode = ConfigOptionMode::ComSimple;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:1226
    def = this.options.get_mut("only_one_wall_first_layer").expect("only_one_wall_first_layer");
    def.tooltip = "Use only one wall on first layer, to give more space to the bottom infill pattern.".to_string();
    // PrintConfig.cpp:1293
    def = this.options.get_mut("enable_overhang_speed").expect("enable_overhang_speed");
    def.nullable = false;
    def.tooltip = "Enable this option to slow printing down for different overhang degree.".to_string();
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[true])));
    // PrintConfig.cpp:1317
    def = this.options.get_mut("overhang_1_4_speed").expect("overhang_1_4_speed");
    def.r#type = ConfigOptionType::CoFloatsOrPercents;
    def.nullable = false;
    def.sidetext = "mm/s or %".to_string();
    def.ratio_over = "outer_wall_speed".to_string();
    def.set_default_value(Box::new(ConfigOptionFloatsOrPercents::from_values(vec![FloatOrPercent::with(0.0, false)])));
    // PrintConfig.cpp:1329
    def = this.options.get_mut("overhang_2_4_speed").expect("overhang_2_4_speed");
    def.r#type = ConfigOptionType::CoFloatsOrPercents;
    def.nullable = false;
    def.sidetext = "mm/s or %".to_string();
    def.ratio_over = "outer_wall_speed".to_string();
    def.set_default_value(Box::new(ConfigOptionFloatsOrPercents::from_values(vec![FloatOrPercent::with(0.0, false)])));
    // PrintConfig.cpp:1341
    def = this.options.get_mut("overhang_3_4_speed").expect("overhang_3_4_speed");
    def.r#type = ConfigOptionType::CoFloatsOrPercents;
    def.nullable = false;
    def.sidetext = "mm/s or %".to_string();
    def.ratio_over = "outer_wall_speed".to_string();
    def.set_default_value(Box::new(ConfigOptionFloatsOrPercents::from_values(vec![FloatOrPercent::with(0.0, false)])));
    // PrintConfig.cpp:1353
    def = this.options.get_mut("overhang_4_4_speed").expect("overhang_4_4_speed");
    def.r#type = ConfigOptionType::CoFloatsOrPercents;
    def.nullable = false;
    def.sidetext = "mm/s or %".to_string();
    def.ratio_over = "outer_wall_speed".to_string();
    def.set_default_value(Box::new(ConfigOptionFloatsOrPercents::from_values(vec![FloatOrPercent::with(0.0, false)])));
    // PrintConfig.cpp:1365
    def = this.options.get_mut("overhang_totally_speed").expect("overhang_totally_speed");
    def.r#type = ConfigOptionType::CoFloatsOrPercents;
    def.nullable = false;
    def.sidetext = "mm/s or %".to_string();
    def.ratio_over = "outer_wall_speed".to_string();
    def.set_default_value(Box::new(ConfigOptionFloatsOrPercents::from_values(vec![FloatOrPercent::with(10.0, false)])));
    // PrintConfig.cpp:1377
    def = this.options.get_mut("bridge_speed").expect("bridge_speed");
    def.nullable = false;
    def.label = "External".to_string();
    def.tooltip = "Speed of the externally visible bridge extrusions.\n\nIn addition, if Slow down for curled perimeters is disabled or Classic overhang mode is enabled, it will be the print speed of overhang walls that are supported by less than 13%, whether they are part of a bridge or an overhang.".to_string();
    def.min = 1.0;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![25.0])));
    // PrintConfig.cpp:1399
    def = this.options.get_mut("brim_width").expect("brim_width");
    def.tooltip = "Distance from model to the outermost brim line.".to_string();
    // PrintConfig.cpp:1409
    def = this.options.get_mut("brim_type").expect("brim_type");
    def.tooltip = "This controls the generation of the brim at outer and/or inner side of models. Auto means the brim width is analyzed and calculated automatically.".to_string();
    def.enum_values = strings(&["auto_brim", "brim_ears", "painted", "outer_only", "inner_only", "outer_and_inner", "no_brim"]);
    def.enum_labels = strings(&["Auto", "Mouse ear", "Painted", "Outer brim only", "Inner brim only", "Outer and inner brim", "No-brim"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::BrimType>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::BrimType>::with_value(enums::BrimType::from_i32(0))));
    // PrintConfig.cpp:1432
    def = this.options.get_mut("brim_object_gap").expect("brim_object_gap");
    def.tooltip = "A gap between innermost brim line and object can make brim be removed more easily.".to_string();
    // PrintConfig.cpp:1472
    def = this.options.get_mut("compatible_printers").expect("compatible_printers");
    def.label = "Select printers".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:1479
    def = this.options.get_mut("upward_compatible_machine").expect("upward_compatible_machine");
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:1485
    def = this.options.get_mut("compatible_printers_condition").expect("compatible_printers_condition");
    def.label = "Condition".to_string();
    def.tooltip = "A boolean expression using the configuration values of an active printer profile. If this expression evaluates to true, this profile is considered compatible with the active printer profile.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:1494
    def = this.options.get_mut("compatible_prints").expect("compatible_prints");
    def.label = "Select profiles".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:1500
    def = this.options.get_mut("compatible_prints_condition").expect("compatible_prints_condition");
    def.label = "Condition".to_string();
    def.tooltip = "A boolean expression using the configuration values of an active print profile. If this expression evaluates to true, this profile is considered compatible with the active print profile.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:1527
    def = this.options.get_mut("print_sequence").expect("print_sequence");
    def.tooltip = "Print sequence, layer by layer or object by object.".to_string();
    // PrintConfig.cpp:1549
    def = this.options.get_mut("slow_down_for_layer_cooling").expect("slow_down_for_layer_cooling");
    def.tooltip = "Enable this option to slow printing speed down to make the final layer time not shorter than the layer time threshold in \"Max fan speed threshold\", so that layer can be cooled for longer time. This can improve the cooling quality for needle and small details.".to_string();
    // PrintConfig.cpp:1572
    def = this.options.get_mut("cooling_perimeter_transition_distance").expect("cooling_perimeter_transition_distance");
    def.tooltip = "Distance in millimeters before the end of slowed perimeters where the original print speed is gradually restored. This prevents visible speed transitions at the end of perimeters.\n\nOnly applies when 'Consistent surface' cooling logic is selected.".to_string();
    // PrintConfig.cpp:1583
    def = this.options.get_mut("default_acceleration").expect("default_acceleration");
    def.nullable = false;
    def.tooltip = "The default acceleration of both normal printing and travel except initial layer.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![500.0])));
    // PrintConfig.cpp:1591
    def = this.options.get_mut("default_filament_profile").expect("default_filament_profile");
    def.tooltip = "Default filament profile when switching to this machine profile.".to_string();
    // PrintConfig.cpp:1597
    def = this.options.get_mut("default_print_profile").expect("default_print_profile");
    def.tooltip = "Default process profile when switching to this machine profile.".to_string();
    // PrintConfig.cpp:1603
    def = this.options.get_mut("activate_air_filtration").expect("activate_air_filtration");
    def.tooltip = "Activate for better air filtration. G-code command: M106 P3 S(0-255)".to_string();
    // PrintConfig.cpp:1609
    def = this.options.get_mut("during_print_exhaust_fan_speed").expect("during_print_exhaust_fan_speed");
    def.tooltip = "Speed of exhaust fan during printing. This speed will override the speed in filament custom G-code.".to_string();
    // PrintConfig.cpp:1618
    def = this.options.get_mut("complete_print_exhaust_fan_speed").expect("complete_print_exhaust_fan_speed");
    def.tooltip = "Speed of exhaust fan after printing completes.".to_string();
    // PrintConfig.cpp:1627
    def = this.options.get_mut("close_fan_the_first_x_layers").expect("close_fan_the_first_x_layers");
    def.label = "No cooling for the first".to_string();
    def.tooltip = "Turn off all cooling fans for the first few layers. This can be used to improve build plate adhesion.".to_string();
    def.max = 1000.0;
    // PrintConfig.cpp:1637
    def = this.options.get_mut("bridge_no_support").expect("bridge_no_support");
    def.tooltip = "Don't support the whole bridge area which make support very large. Bridges can usually be printed directly without support if not very long.".to_string();
    // PrintConfig.cpp:1645
    def = this.options.get_mut("thick_bridges").expect("thick_bridges");
    def.label = "Thick external bridges".to_string();
    // PrintConfig.cpp:1721
    def = this.options.get_mut("max_bridge_length").expect("max_bridge_length");
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:1730
    def = this.options.get_mut("machine_end_gcode").expect("machine_end_gcode");
    def.tooltip = "End G-code when finishing the entire print.".to_string();
    // PrintConfig.cpp:1739
    def = this.options.get_mut("printing_by_object_gcode").expect("printing_by_object_gcode");
    def.label = "Between Object G-code".to_string();
    def.tooltip = "Insert G-code between objects. This parameter will only come into effect when you print your models object by object.".to_string();
    // PrintConfig.cpp:1748
    def = this.options.get_mut("filament_end_gcode").expect("filament_end_gcode");
    def.tooltip = "End G-code when finishing the printing of this filament.".to_string();
    // PrintConfig.cpp:1757
    def = this.options.get_mut("ensure_vertical_shell_thickness").expect("ensure_vertical_shell_thickness");
    def.tooltip = "Add solid infill near sloping surfaces to guarantee the vertical shell thickness (top+bottom solid layers)\nNone: No solid infill will be added anywhere. Caution: Use this option carefully if your model has sloped surfaces\nCritical Only: Avoid adding solid infill for walls\nModerate: Add solid infill for heavily sloping surfaces only\nAll: Add solid infill for all suitable sloping surfaces\nDefault value is All.".to_string();
    def.enum_values = strings(&["none", "ensure_critical_only", "ensure_moderate", "ensure_all"]);
    def.enum_labels = strings(&["None", "Critical Only", "Moderate", "All"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::EnsureVerticalShellThickness>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::EnsureVerticalShellThickness>::with_value(enums::EnsureVerticalShellThickness::from_i32(3))));
    // PrintConfig.cpp:1776
    def = this.options.get_mut("top_surface_pattern").expect("top_surface_pattern");
    def.tooltip = "Line pattern of top surface infill.".to_string();
    def.enum_values = strings(&["monotonic", "monotonicline", "rectilinear", "alignedrectilinear", "concentric", "hilbertcurve", "archimedeanchords", "octagramspiral"]);
    def.enum_labels = strings(&["Monotonic", "Monotonic line", "Rectilinear", "Aligned Rectilinear", "Concentric", "Hilbert Curve", "Archimedean Chords", "Octagram Spiral"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::InfillPattern>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::InfillPattern>::with_value(enums::InfillPattern::from_i32(1))));
    // PrintConfig.cpp:1799
    def = this.options.get_mut("bottom_surface_pattern").expect("bottom_surface_pattern");
    def.tooltip = "Line pattern of bottom surface infill, not bridge infill.".to_string();
    def.enum_values = strings(&["monotonic", "monotonicline", "rectilinear", "alignedrectilinear", "concentric", "hilbertcurve", "archimedeanchords", "octagramspiral"]);
    def.enum_labels = strings(&["Monotonic", "Monotonic line", "Rectilinear", "Aligned Rectilinear", "Concentric", "Hilbert Curve", "Archimedean Chords", "Octagram Spiral"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::InfillPattern>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::InfillPattern>::with_value(enums::InfillPattern::from_i32(0))));
    // PrintConfig.cpp:1808
    def = this.options.get_mut("internal_solid_infill_pattern").expect("internal_solid_infill_pattern");
    def.enum_values = strings(&["monotonic", "monotonicline", "rectilinear", "alignedrectilinear", "concentric", "hilbertcurve", "archimedeanchords", "octagramspiral"]);
    def.enum_labels = strings(&["Monotonic", "Monotonic line", "Rectilinear", "Aligned Rectilinear", "Concentric", "Hilbert Curve", "Archimedean Chords", "Octagram Spiral"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::InfillPattern>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::InfillPattern>::with_value(enums::InfillPattern::from_i32(1))));
    // PrintConfig.cpp:1817
    def = this.options.get_mut("outer_wall_line_width").expect("outer_wall_line_width");
    def.r#type = ConfigOptionType::CoFloatOrPercent;
    def.tooltip = "Line width of outer wall. If expressed as a %, it will be computed over the nozzle diameter.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "nozzle_diameter".to_string();
    def.max = 1000.0;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(0.0, false)));
    // PrintConfig.cpp:1829
    def = this.options.get_mut("outer_wall_speed").expect("outer_wall_speed");
    def.nullable = false;
    def.min = 1.0;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![60.0])));
    // PrintConfig.cpp:1839
    def = this.options.get_mut("small_perimeter_speed").expect("small_perimeter_speed");
    def.nullable = false;
    def.tooltip = "This separate setting will affect the speed of perimeters having radius <= small_perimeter_threshold (usually holes). If expressed as percentage (for example: 80%) it will be calculated on the outer wall speed setting above. Set to zero for auto.".to_string();
    def.min = 1.0;
    def.set_default_value(Box::new(ConfigOptionFloatsOrPercents::from_values(vec![FloatOrPercent::with(50.0, true)])));
    // PrintConfig.cpp:1851
    def = this.options.get_mut("small_perimeter_threshold").expect("small_perimeter_threshold");
    def.nullable = false;
    def.label = "Small perimeters threshold".to_string();
    def.tooltip = "This sets the threshold for small perimeter length. Default threshold is 0mm.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PrintConfig.cpp:1860
    def = this.options.get_mut("wall_sequence").expect("wall_sequence");
    def.label = "Walls printing order".to_string();
    def.tooltip = "Print sequence of the internal (inner) and external (outer) walls.\n\nUse Inner/Outer for best overhangs. This is because the overhanging walls can adhere to a neighbouring perimeter while printing. However, this option results in slightly reduced surface quality as the external perimeter is deformed by being squashed to the internal perimeter.\n\nUse Inner/Outer/Inner for the best external surface finish and dimensional accuracy as the external wall is printed undisturbed from an internal perimeter. However, overhang performance will reduce as there is no internal perimeter to print the external wall against. This option requires a minimum of 3 walls to be effective as it prints the internal walls from the 3rd perimeter onwards first, then the external perimeter and, finally, the first internal perimeter. This option is recommended against the Outer/Inner option in most cases.\n\nUse Outer/Inner for the same external wall quality and dimensional accuracy benefits of Inner/Outer/Inner option. However, the z seams will appear less consistent as the first extrusion of a new layer starts on a visible surface.\n\n ".to_string();
    def.enum_labels = strings(&["Inner/Outer", "Outer/Inner", "Inner/Outer/Inner"]);
    // PrintConfig.cpp:1883
    def = this.options.get_mut("is_infill_first").expect("is_infill_first");
    def.tooltip = "Order of wall/infill. When the tickbox is unchecked the walls are printed first, which works best in most cases.\n\nPrinting infill first may help with extreme overhangs as the walls have the neighbouring infill to adhere to. However, the infill will slightly push out the printed walls where it is attached to them, resulting in a worse external surface finish. It can also cause the infill to shine through the external surfaces of the part.".to_string();
    // PrintConfig.cpp:1904
    def = this.options.get_mut("extruder").expect("extruder");
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(0)));
    // PrintConfig.cpp:1947
    def = this.options.get_mut("nozzle_height").expect("nozzle_height");
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(2.5)));
    // PrintConfig.cpp:1995
    def = this.options.get_mut("extruder_colour").expect("extruder_colour");
    def.tooltip = "Only used as a visual help on UI.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:2003
    def = this.options.get_mut("extruder_offset").expect("extruder_offset");
    def.min = i32::MIN as f64;
    def.max = i32::MAX as f64;
    // PrintConfig.cpp:2013
    def = this.options.get_mut("filament_flow_ratio").expect("filament_flow_ratio");
    def.nullable = false;
    def.tooltip = "The material may have volumetric change after switching between molten and crystalline states. This setting changes all extrusion flow of this filament in G-code proportionally. The recommended value range is between 0.95 and 1.05. You may be able to tune this value to get a nice flat surface if there is slight overflow or underflow.".to_string();
    def.min = 0.0;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![1.0])));
    // PrintConfig.cpp:2024
    def = this.options.get_mut("print_flow_ratio").expect("print_flow_ratio");
    def.label = "Flow ratio".to_string();
    def.category = "".to_string();
    def.tooltip = "The material may have volumetric change after switching between molten and crystalline states. This setting changes all extrusion flow of this filament in G-code proportionally. The recommended value range is between 0.95 and 1.05. You may be able to tune this value to get a nice flat surface if there is slight overflow or underflow.\n\nThe final object flow ratio is this value multiplied by the filament flow ratio.".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:2036
    def = this.options.get_mut("enable_pressure_advance").expect("enable_pressure_advance");
    def.tooltip = "Enable pressure advance, auto calibration result will be overwritten once enabled.".to_string();
    // PrintConfig.cpp:2041
    def = this.options.get_mut("pressure_advance").expect("pressure_advance");
    def.tooltip = "Pressure advance (Klipper) AKA Linear advance factor (Marlin).".to_string();
    // PrintConfig.cpp:2106
    def = this.options.get_mut("line_width").expect("line_width");
    def.r#type = ConfigOptionType::CoFloatOrPercent;
    def.tooltip = "Default line width if other line widths are set to 0. If expressed as a %, it will be computed over the nozzle diameter.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "nozzle_diameter".to_string();
    def.max = 1000.0;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(0.0, false)));
    // PrintConfig.cpp:2118
    def = this.options.get_mut("reduce_fan_stop_start_freq").expect("reduce_fan_stop_start_freq");
    def.tooltip = "Enabling this setting means that the part cooling fan will never stop completely and will run at least at minimum speed to reduce the frequency of starting and stopping.".to_string();
    // PrintConfig.cpp:2133
    def = this.options.get_mut("fan_cooling_layer_time").expect("fan_cooling_layer_time");
    def.r#type = ConfigOptionType::CoFloats;
    def.tooltip = "Part cooling fan will be enabled for layers of which estimated time is shorter than this value. Fan speed is interpolated between the minimum and maximum fan speeds according to layer printing time.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![60.0])));
    // PrintConfig.cpp:2143
    def = this.options.get_mut("default_filament_colour").expect("default_filament_colour");
    def.tooltip = "Default filament color.\nRight click to reset value to system default.".to_string();
    // PrintConfig.cpp:2151
    def = this.options.get_mut("filament_colour").expect("filament_colour");
    def.tooltip = "Only used as a visual help on UI.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionStrings::from_values(vec!["#F2754E".to_string()])));
    // PrintConfig.cpp:2187
    def = this.options.get_mut("filament_notes").expect("filament_notes");
    def.r#type = ConfigOptionType::CoStrings;
    def.set_default_value(Box::new(ConfigOptionStrings::from_values(vec!["".to_string()])));
    // PrintConfig.cpp:2205
    def = this.options.get_mut("filament_max_volumetric_speed").expect("filament_max_volumetric_speed");
    def.nullable = false;
    def.tooltip = "This setting stands for how much volume of filament can be melted and extruded per second. Printing speed is limited by max volumetric speed, in case of too high and unreasonable speed setting. Can't be zero.".to_string();
    def.max = i32::MAX as f64;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![2.0])));
    // PrintConfig.cpp:2215
    def = this.options.get_mut("machine_load_filament_time").expect("machine_load_filament_time");
    def.tooltip = "Time to load new filament when switch filament. It's usually applicable for single-extruder multi-material machines. For tool changers or multi-tool machines, it's typically 0. For statistics only.".to_string();
    // PrintConfig.cpp:2224
    def = this.options.get_mut("machine_unload_filament_time").expect("machine_unload_filament_time");
    def.tooltip = "Time to unload old filament when switch filament. It's usually applicable for single-extruder multi-material machines. For tool changers or multi-tool machines, it's typically 0. For statistics only.".to_string();
    // PrintConfig.cpp:2249
    def = this.options.get_mut("filament_diameter").expect("filament_diameter");
    def.tooltip = "Filament diameter is used to calculate extrusion in G-code, so it is important and should be accurate.".to_string();
    // PrintConfig.cpp:2288
    def = this.options.get_mut("filament_shrink").expect("filament_shrink");
    def.label = "Shrinkage (XY)".to_string();
    // PrintConfig.cpp:2411
    def = this.options.get_mut("filament_minimal_purge_on_wipe_tower").expect("filament_minimal_purge_on_wipe_tower");
    def.tooltip = "After a tool change, the exact position of the newly loaded filament inside the nozzle may not be known, and the filament pressure is likely not yet stable. Before purging the print head into an infill or a sacrificial object, Snapmaker Orca will always prime this amount of material into the wipe tower to produce successive infill or sacrificial object extrusions reliably.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:2461
    def = this.options.get_mut("filament_density").expect("filament_density");
    def.tooltip = "Filament density. For statistics only.".to_string();
    // PrintConfig.cpp:2469
    def = this.options.get_mut("filament_type").expect("filament_type");
    def.tooltip = "The material type of filament.".to_string();
    def.enum_values = strings(&["ABS", "ABS-GF", "ASA", "ASA-Aero", "BVOH", "PCTG", "EVA", "FLEX", "HIPS", "PA", "PA-CF", "PA-GF", "PA6-CF", "PA11-CF", "PC", "PC-CF", "PCTG", "PE", "PE-CF", "PET-CF", "PETG", "PETG-CF", "PETG-CF10", "PETG-GF", "PHA", "PLA", "PLA-AERO", "PLA-CF", "PP", "PP-CF", "PP-GF", "PPA-CF", "PPA-GF", "PPS", "PPS-CF", "PVA", "PVB", "SBS", "TPU"]);
    // PrintConfig.cpp:2517
    def = this.options.get_mut("filament_soluble").expect("filament_soluble");
    def.tooltip = "Soluble material is commonly used to print supports and support interfaces.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:2523
    def = this.options.get_mut("filament_is_support").expect("filament_is_support");
    def.tooltip = "Support material is commonly used to print supports and support interfaces.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:2536
    def = this.options.get_mut("temperature_vitrification").expect("temperature_vitrification");
    def.tooltip = "The material softens at this temperature, so when the bed temperature is equal to or greater than this, it's highly recommended to open the front door and/or remove the upper glass to avoid clogging.".to_string();
    def.sidetext = "℃".to_string();
    // PrintConfig.cpp:2544
    def = this.options.get_mut("filament_cost").expect("filament_cost");
    def.tooltip = "Filament price. For statistics only.".to_string();
    // PrintConfig.cpp:2561
    def = this.options.get_mut("filament_vendor").expect("filament_vendor");
    def.tooltip = "Vendor of filament. For show only.".to_string();
    // PrintConfig.cpp:2568
    def = this.options.get_mut("infill_direction").expect("infill_direction");
    def.label = "Sparse infill direction".to_string();
    def.tooltip = "Angle for sparse infill pattern, which controls the start or main direction of line.".to_string();
    // PrintConfig.cpp:2588
    def = this.options.get_mut("sparse_infill_density").expect("sparse_infill_density");
    def.tooltip = "Density of internal sparse infill, 100% turns all sparse infill into solid infill and internal solid infill pattern will be used.".to_string();
    // PrintConfig.cpp:2614
    def = this.options.get_mut("fill_multiline").expect("fill_multiline");
    def.label = "Fill Multiline".to_string();
    def.category = "".to_string();
    // PrintConfig.cpp:2621
    def = this.options.get_mut("sparse_infill_pattern").expect("sparse_infill_pattern");
    def.tooltip = "Line pattern for internal sparse infill.".to_string();
    def.enum_values = strings(&["rectilinear", "alignedrectilinear", "zigzag", "crosszag", "lockedzag", "line", "grid", "triangles", "tri-hexagon", "cubic", "adaptivecubic", "quartercubic", "supportcubic", "lightning", "honeycomb", "3dhoneycomb", "lateral-honeycomb", "lateral-lattice", "crosshatch", "tpmsd", "tpmsfk", "gyroid", "concentric", "hilbertcurve", "archimedeanchords", "octagramspiral"]);
    def.enum_labels = strings(&["Rectilinear", "Aligned Rectilinear", "Zig Zag", "Cross Zag", "Locked Zag", "Line", "Grid", "Triangles", "Tri-hexagon", "Cubic", "Adaptive Cubic", "Quarter Cubic", "Support Cubic", "Lightning", "Honeycomb", "3D Honeycomb", "Lateral Honeycomb", "Lateral Lattice", "Cross Hatch", "TPMS-D", "TPMS-FK", "Gyroid", "Concentric", "Hilbert Curve", "Archimedean Chords", "Octagram Spiral"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::InfillPattern>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::InfillPattern>::with_value(enums::InfillPattern::from_i32(20))));
    // PrintConfig.cpp:2761
    def = this.options.get_mut("outer_wall_acceleration").expect("outer_wall_acceleration");
    def.nullable = false;
    def.tooltip = "Acceleration of outer wall. Using a lower value can improve quality.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![500.0])));
    // PrintConfig.cpp:2769
    def = this.options.get_mut("inner_wall_acceleration").expect("inner_wall_acceleration");
    def.nullable = false;
    def.tooltip = "Acceleration of inner walls.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![10000.0])));
    // PrintConfig.cpp:2777
    def = this.options.get_mut("travel_acceleration").expect("travel_acceleration");
    def.nullable = false;
    def.tooltip = "Acceleration of travel moves.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![10000.0])));
    // PrintConfig.cpp:2786
    def = this.options.get_mut("travel_short_distance_acceleration").expect("travel_short_distance_acceleration");
    def.nullable = false;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![250.0])));
    // PrintConfig.cpp:2798
    def = this.options.get_mut("top_surface_acceleration").expect("top_surface_acceleration");
    def.nullable = false;
    def.tooltip = "Acceleration of top surface infill. Using a lower value may improve top surface quality.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![500.0])));
    // PrintConfig.cpp:2823
    def = this.options.get_mut("sparse_infill_acceleration").expect("sparse_infill_acceleration");
    def.nullable = false;
    def.set_default_value(Box::new(ConfigOptionFloatsOrPercents::from_values(vec![FloatOrPercent::with(100.0, true)])));
    // PrintConfig.cpp:2841
    def = this.options.get_mut("initial_layer_acceleration").expect("initial_layer_acceleration");
    def.nullable = false;
    def.tooltip = "Acceleration of initial layer. Using a lower value can improve build plate adhesion.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![300.0])));
    // PrintConfig.cpp:2858
    def = this.options.get_mut("accel_to_decel_enable").expect("accel_to_decel_enable");
    def.r#type = ConfigOptionType::CoBools;
    def.tooltip = "Klipper's max_accel_to_decel will be adjusted automatically.".to_string();
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[true])));
    // PrintConfig.cpp:2864
    def = this.options.get_mut("accel_to_decel_factor").expect("accel_to_decel_factor");
    def.r#type = ConfigOptionType::CoPercents;
    def.tooltip = "Klipper's max_accel_to_decel will be adjusted to this %% of acceleration.".to_string();
    def.set_default_value(Box::new(ConfigOptionPercents::from_values(vec![50.0])));
    // PrintConfig.cpp:2873
    def = this.options.get_mut("default_jerk").expect("default_jerk");
    def.r#type = ConfigOptionType::CoFloats;
    def.tooltip = "Default jerk.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PrintConfig.cpp:2889
    def = this.options.get_mut("outer_wall_jerk").expect("outer_wall_jerk");
    def.r#type = ConfigOptionType::CoFloats;
    def.tooltip = "Jerk of outer walls.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![9.0])));
    // PrintConfig.cpp:2897
    def = this.options.get_mut("inner_wall_jerk").expect("inner_wall_jerk");
    def.r#type = ConfigOptionType::CoFloats;
    def.tooltip = "Jerk of inner walls.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![9.0])));
    // PrintConfig.cpp:2905
    def = this.options.get_mut("top_surface_jerk").expect("top_surface_jerk");
    def.r#type = ConfigOptionType::CoFloats;
    def.tooltip = "Jerk for top surface.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![9.0])));
    // PrintConfig.cpp:2913
    def = this.options.get_mut("infill_jerk").expect("infill_jerk");
    def.r#type = ConfigOptionType::CoFloats;
    def.tooltip = "Jerk for infill.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![9.0])));
    // PrintConfig.cpp:2921
    def = this.options.get_mut("initial_layer_jerk").expect("initial_layer_jerk");
    def.r#type = ConfigOptionType::CoFloats;
    def.label = "Initial layer".to_string();
    def.tooltip = "Jerk for initial layer.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![9.0])));
    // PrintConfig.cpp:2929
    def = this.options.get_mut("travel_jerk").expect("travel_jerk");
    def.r#type = ConfigOptionType::CoFloats;
    def.tooltip = "Jerk for travel.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![12.0])));
    // PrintConfig.cpp:2946
    def = this.options.get_mut("initial_layer_line_width").expect("initial_layer_line_width");
    def.r#type = ConfigOptionType::CoFloatOrPercent;
    def.tooltip = "Line width of initial layer. If expressed as a %, it will be computed over the nozzle diameter.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "nozzle_diameter".to_string();
    def.max = 1000.0;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(0.0, false)));
    // PrintConfig.cpp:2959
    def = this.options.get_mut("initial_layer_print_height").expect("initial_layer_print_height");
    def.tooltip = "Height of initial layer. Making initial layer height to be thick slightly can improve build plate adhesion.".to_string();
    // PrintConfig.cpp:2975
    def = this.options.get_mut("initial_layer_speed").expect("initial_layer_speed");
    def.nullable = false;
    def.tooltip = "Speed of initial layer except the solid infill part.".to_string();
    def.min = 1.0;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![30.0])));
    // PrintConfig.cpp:2983
    def = this.options.get_mut("initial_layer_infill_speed").expect("initial_layer_infill_speed");
    def.nullable = false;
    def.tooltip = "Speed of solid infill part of initial layer.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![60.0])));
    // PrintConfig.cpp:3011
    def = this.options.get_mut("nozzle_temperature_initial_layer").expect("nozzle_temperature_initial_layer");
    def.nullable = false;
    def.tooltip = "Nozzle temperature for printing initial layer when using this filament.".to_string();
    def.sidetext = "℃".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![200])));
    // PrintConfig.cpp:3020
    def = this.options.get_mut("full_fan_speed_layer").expect("full_fan_speed_layer");
    def.tooltip = "Fan speed will be ramped up linearly from zero at layer \"close_fan_the_first_x_layers\" to maximum at layer \"full_fan_speed_layer\". \"full_fan_speed_layer\" will be ignored if lower than \"close_fan_the_first_x_layers\", in which case the fan will be running at maximum allowed speed at layer \"close_fan_the_first_x_layers\" + 1.".to_string();
    def.sidetext = "layer".to_string();
    def.max = 1000.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:3056
    def = this.options.get_mut("ironing_fan_speed").expect("ironing_fan_speed");
    def.tooltip = "This part cooling fan speed is applied when ironing. Setting this parameter to a lower than regular speed reduces possible nozzle clogging due to the low volumetric flow rate, making the interface smoother.\nSet to -1 to disable it.".to_string();
    // PrintConfig.cpp:3067
    def = this.options.get_mut("fuzzy_skin").expect("fuzzy_skin");
    def.tooltip = "Randomly jitter while printing the wall, so that the surface has a rough look. This setting controls the fuzzy position.".to_string();
    def.enum_values = strings(&["none", "external", "all", "allwalls"]);
    def.enum_labels = strings(&["None", "Contour", "Contour and hole", "All walls"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::FuzzySkinType>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::FuzzySkinType>::with_value(enums::FuzzySkinType::from_i32(0))));
    // PrintConfig.cpp:3084
    def = this.options.get_mut("fuzzy_skin_thickness").expect("fuzzy_skin_thickness");
    def.tooltip = "The width within which to jitter. It's advised to be below outer wall line width.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.2)));
    // PrintConfig.cpp:3094
    def = this.options.get_mut("fuzzy_skin_point_distance").expect("fuzzy_skin_point_distance");
    def.tooltip = "The average distance between the random points introduced on each line segment.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.3)));
    // PrintConfig.cpp:3111
    def = this.options.get_mut("fuzzy_skin_mode").expect("fuzzy_skin_mode");
    def.tooltip = "Fuzzy skin generation mode. Works only with Arachne!\nDisplacement: Сlassic mode when the pattern is formed by shifting the nozzle sideways from the original path.\nExtrusion: The mode when the pattern formed by the amount of extruded plastic. This is the fast and straight algorithm without unnecessary nozzle shake that gives a smooth pattern. But it is more useful for forming loose walls in the entire they array.\nCombined: Joint mode [Displacement] + [Extrusion]. The appearance of the walls is similar to [Displacement] Mode, but it leaves no pores between the perimeters.\n\nAttention! The [Extrusion] and [Combined] modes works only the fuzzy_skin_thickness parameter not more than the thickness of printed loop. At the same time, the width of the extrusion for a particular layer should also not be below a certain level. It is usually equal 15-25%% of a layer height. Therefore, the maximum fuzzy skin thickness with a perimeter width of 0.4 mm and a layer height of 0.2 mm will be 0.4-(0.2*0.25)=±0.35mm! If you enter a higher parameter than this, the error Flow::spacing() will displayed, and the model will not be sliced. You can choose this number until this error is repeated.".to_string();
    // PrintConfig.cpp:3157
    def = this.options.get_mut("fuzzy_skin_scale").expect("fuzzy_skin_scale");
    def.min = 0.0;
    // PrintConfig.cpp:3167
    def = this.options.get_mut("fuzzy_skin_octaves").expect("fuzzy_skin_octaves");
    def.label = "Fuzzy Skin Noise Octaves".to_string();
    // PrintConfig.cpp:3176
    def = this.options.get_mut("fuzzy_skin_persistence").expect("fuzzy_skin_persistence");
    def.min = 0.0;
    // PrintConfig.cpp:3185
    def = this.options.get_mut("filter_out_gap_fill").expect("filter_out_gap_fill");
    def.category = "Layers and Perimeters".to_string();
    def.tooltip = "Don't print gap fill with a length is smaller than the threshold specified (in mm). This setting applies to top, bottom and solid infill and, if using the classic perimeter generator, to wall gap fill.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:3194
    def = this.options.get_mut("gap_infill_speed").expect("gap_infill_speed");
    def.nullable = false;
    def.tooltip = "Speed of gap infill. Gap usually has irregular line width and should be printed more slowly.".to_string();
    def.min = 1.0;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![30.0])));
    // PrintConfig.cpp:3213
    def = this.options.get_mut("enable_arc_fitting").expect("enable_arc_fitting");
    def.tooltip = "Enable this to get a G-code file which has G2 and G3 moves. The fitting tolerance is same as the resolution.\n\nNote: For Klipper machines, this option is recommended to be disabled. Klipper does not benefit from arc commands as these are split again into line segments by the firmware. This results in a reduction in surface quality as line segments are converted to arcs by the slicer and then back to line segments by the firmware.".to_string();
    // PrintConfig.cpp:3224
    def = this.options.get_mut("gcode_add_line_number").expect("gcode_add_line_number");
    def.tooltip = "Enable this to add line number(Nx) at the beginning of each G-code line.".to_string();
    // PrintConfig.cpp:3231
    def = this.options.get_mut("scan_first_layer").expect("scan_first_layer");
    def.tooltip = "Enable this to enable the camera on printer to check the quality of first layer.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:3271
    def = this.options.get_mut("printer_structure").expect("printer_structure");
    def.tooltip = "The physical arrangement and components of a printing device.".to_string();
    // PrintConfig.cpp:3294
    def = this.options.get_mut("auxiliary_fan").expect("auxiliary_fan");
    def.tooltip = "Enable this option if machine has auxiliary part cooling fan. G-code command: M106 P2 S(0-255).".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:3340
    def = this.options.get_mut("support_chamber_temp_control").expect("support_chamber_temp_control");
    def.tooltip = "This option is enabled if machine support controlling chamber temperature\nG-code command: M141 S(0-255)".to_string();
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:3347
    def = this.options.get_mut("support_air_filtration").expect("support_air_filtration");
    def.label = "Support air filtration".to_string();
    def.tooltip = "Enable this if printer support air filtration\nG-code command: M106 P3 S(0-255)".to_string();
    def.mode = ConfigOptionMode::ComDevelop;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:3353
    def = this.options.get_mut("gcode_flavor").expect("gcode_flavor");
    def.tooltip = "What kind of G-code the printer is compatible with.".to_string();
    def.enum_values = strings(&["marlin", "klipper", "reprapfirmware", "marlin2"]);
    def.enum_labels = strings(&["Marlin(legacy)", "Klipper", "RepRapFirmware", "Marlin 2"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::GCodeFlavor>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::GCodeFlavor>::with_value(enums::GCodeFlavor::from_i32(0))));
    // PrintConfig.cpp:3406
    def = this.options.get_mut("exclude_object").expect("exclude_object");
    def.tooltip = "Enable this option to add EXCLUDE OBJECT command in G-code.".to_string();
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:3465
    def = this.options.get_mut("skeleton_infill_density").expect("skeleton_infill_density");
    def.tooltip = "The remaining part of the model contour after removing a certain depth from the surface is called the skeleton. This parameter is used to adjust the density of this section. When two regions have the same sparse infill settings but different skeleton densities, their skeleton areas will develop overlapping sections. Default is as same as infill density.".to_string();
    def.set_default_value(Box::new(ConfigOptionPercent::with_value(25.0)));
    // PrintConfig.cpp:3478
    def = this.options.get_mut("skin_infill_density").expect("skin_infill_density");
    def.tooltip = "The portion of the model's outer surface within a certain depth range is called the skin. This parameter is used to adjust the density of this section. When two regions have the same sparse infill settings but different skin densities, this area will not be split into two separate regions. Default is as same as infill density.".to_string();
    def.set_default_value(Box::new(ConfigOptionPercent::with_value(25.0)));
    // PrintConfig.cpp:3511
    def = this.options.get_mut("skin_infill_line_width").expect("skin_infill_line_width");
    def.r#type = ConfigOptionType::CoFloatOrPercent;
    def.ratio_over = "nozzle_diameter".to_string();
    def.max_literal = 1.0;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(100.0, true)));
    // PrintConfig.cpp:3521
    def = this.options.get_mut("skeleton_infill_line_width").expect("skeleton_infill_line_width");
    def.r#type = ConfigOptionType::CoFloatOrPercent;
    def.ratio_over = "nozzle_diameter".to_string();
    def.max_literal = 1.0;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(100.0, true)));
    // PrintConfig.cpp:3531
    def = this.options.get_mut("symmetric_infill_y_axis").expect("symmetric_infill_y_axis");
    def.label = "Symmetric infill Y axis".to_string();
    def.tooltip = "If the model has two parts that are symmetric about the Y axis, and you want these parts to have symmetric textures, please click this option on one of the parts.".to_string();
    // PrintConfig.cpp:3553
    def = this.options.get_mut("sparse_infill_filament").expect("sparse_infill_filament");
    def.label = "Infill".to_string();
    def.min = 1.0;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(1)));
    // PrintConfig.cpp:3562
    def = this.options.get_mut("sparse_infill_line_width").expect("sparse_infill_line_width");
    def.r#type = ConfigOptionType::CoFloatOrPercent;
    def.tooltip = "Line width of internal sparse infill. If expressed as a %, it will be computed over the nozzle diameter.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "nozzle_diameter".to_string();
    def.max = 1000.0;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(0.0, false)));
    // PrintConfig.cpp:3574
    def = this.options.get_mut("infill_wall_overlap").expect("infill_wall_overlap");
    def.tooltip = "Infill area is enlarged slightly to overlap with wall for better bonding. The percentage value is relative to line width of sparse infill. Set this value to ~10-15% to minimize potential over extrusion and accumulation of material resulting in rough top surfaces.".to_string();
    // PrintConfig.cpp:3612
    def = this.options.get_mut("sparse_infill_speed").expect("sparse_infill_speed");
    def.nullable = false;
    def.tooltip = "Speed of internal sparse infill.".to_string();
    def.min = 1.0;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![100.0])));
    // PrintConfig.cpp:3621
    def = this.options.get_mut("inherits").expect("inherits");
    def.tooltip = "Name of parent profile.".to_string();
    // PrintConfig.cpp:3635
    def = this.options.get_mut("interface_shells").expect("interface_shells");
    def.tooltip = "Force the generation of solid shells between adjacent materials/volumes. Useful for multi-extruder prints with translucent materials or manual soluble support material.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:3653
    def = this.options.get_mut("mmu_segmented_region_interlocking_depth").expect("mmu_segmented_region_interlocking_depth");
    def.tooltip = "Interlocking depth of a segmented region. It will be ignored if \"mmu_segmented_region_max_width\" is zero or if \"mmu_segmented_region_interlocking_depth\" is bigger than \"mmu_segmented_region_max_width\". Zero disables this feature.".to_string();
    // PrintConfig.cpp:3664
    def = this.options.get_mut("interlocking_beam").expect("interlocking_beam");
    def.tooltip = "Generate interlocking beam structure at the locations where different filaments touch. This improves the adhesion between filaments, especially models printed in different materials.".to_string();
    // PrintConfig.cpp:3671
    def = this.options.get_mut("interlocking_beam_width").expect("interlocking_beam_width");
    def.min = 0.0;
    // PrintConfig.cpp:3736
    def = this.options.get_mut("ironing_pattern").expect("ironing_pattern");
    def.tooltip = "The pattern that will be used when ironing.".to_string();
    def.enum_values = strings(&["rectilinear", "concentric"]);
    def.enum_labels = strings(&["Rectilinear", "Concentric"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::InfillPattern>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::InfillPattern>::with_value(enums::InfillPattern::from_i32(2))));
    // PrintConfig.cpp:3748
    def = this.options.get_mut("ironing_flow").expect("ironing_flow");
    def.tooltip = "The amount of material to extrude during ironing. Relative to flow of normal layer height. Too high value results in overextrusion on the surface.".to_string();
    // PrintConfig.cpp:3760
    def = this.options.get_mut("ironing_spacing").expect("ironing_spacing");
    def.tooltip = "The distance between the lines of ironing.".to_string();
    // PrintConfig.cpp:3770
    def = this.options.get_mut("ironing_inset").expect("ironing_inset");
    def.tooltip = "The distance to keep from the edges. A value of 0 sets this to half of the nozzle diameter.".to_string();
    // PrintConfig.cpp:3780
    def = this.options.get_mut("ironing_speed").expect("ironing_speed");
    def.r#type = ConfigOptionType::CoFloats;
    def.tooltip = "Print speed of ironing lines.".to_string();
    def.min = 1.0;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![20.0])));
    // PrintConfig.cpp:3799
    def = this.options.get_mut("layer_change_gcode").expect("layer_change_gcode");
    def.tooltip = "This G-code is inserted at every layer change after the Z lift.".to_string();
    // PrintConfig.cpp:3808
    def = this.options.get_mut("time_lapse_gcode").expect("time_lapse_gcode");
    def.label = "Timelapse G-code".to_string();
    // PrintConfig.cpp:3816
    def = this.options.get_mut("silent_mode").expect("silent_mode");
    def.tooltip = "Whether the machine supports silent mode in which machine use lower acceleration to print.".to_string();
    // PrintConfig.cpp:3830
    def = this.options.get_mut("machine_pause_gcode").expect("machine_pause_gcode");
    def.tooltip = "This G-code will be used as a code for the pause print. Users can insert pause G-code in the G-code viewer.".to_string();
    // PrintConfig.cpp:3839
    def = this.options.get_mut("template_custom_gcode").expect("template_custom_gcode");
    def.tooltip = "This G-code will be used as a custom code.".to_string();
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("machine_max_speed_x").expect("machine_max_speed_x");
    def.nullable = false;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![500.0, 200.0])));
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("machine_max_acceleration_x").expect("machine_max_acceleration_x");
    def.nullable = false;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![1000.0, 1000.0])));
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("machine_max_jerk_x").expect("machine_max_jerk_x");
    def.nullable = false;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![10.0, 10.0])));
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("machine_max_speed_y").expect("machine_max_speed_y");
    def.nullable = false;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![500.0, 200.0])));
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("machine_max_acceleration_y").expect("machine_max_acceleration_y");
    def.nullable = false;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![1000.0, 1000.0])));
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("machine_max_jerk_y").expect("machine_max_jerk_y");
    def.nullable = false;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![10.0, 10.0])));
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("machine_max_speed_z").expect("machine_max_speed_z");
    def.nullable = false;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![12.0, 12.0])));
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("machine_max_acceleration_z").expect("machine_max_acceleration_z");
    def.nullable = false;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![500.0, 200.0])));
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("machine_max_jerk_z").expect("machine_max_jerk_z");
    def.nullable = false;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.2, 0.4])));
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("machine_max_speed_e").expect("machine_max_speed_e");
    def.nullable = false;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![120.0, 120.0])));
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("machine_max_acceleration_e").expect("machine_max_acceleration_e");
    def.nullable = false;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![5000.0, 5000.0])));
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("machine_max_jerk_e").expect("machine_max_jerk_e");
    def.nullable = false;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![2.5, 2.5])));
    // PrintConfig.cpp:3955
    def = this.options.get_mut("machine_min_extruding_rate").expect("machine_min_extruding_rate");
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0, 0.0])));
    // PrintConfig.cpp:3965
    def = this.options.get_mut("machine_min_travel_rate").expect("machine_min_travel_rate");
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0, 0.0])));
    // PrintConfig.cpp:3975
    def = this.options.get_mut("machine_max_acceleration_extruding").expect("machine_max_acceleration_extruding");
    def.nullable = false;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![1500.0, 1250.0])));
    // PrintConfig.cpp:3989
    def = this.options.get_mut("machine_max_acceleration_retracting").expect("machine_max_acceleration_retracting");
    def.nullable = false;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![1500.0, 1250.0])));
    // PrintConfig.cpp:4000
    def = this.options.get_mut("machine_max_acceleration_travel").expect("machine_max_acceleration_travel");
    def.nullable = false;
    def.tooltip = "Maximum acceleration for travel (M204 T), it only applies to Marlin 2.".to_string();
    def.readonly = false;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0, 0.0])));
    // PrintConfig.cpp:4035
    def = this.options.get_mut("fan_max_speed").expect("fan_max_speed");
    def.r#type = ConfigOptionType::CoFloats;
    def.tooltip = "Part cooling fan speed may be increased when auto cooling is enabled. This is the maximum speed for the part cooling fan.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![100.0])));
    // PrintConfig.cpp:4045
    def = this.options.get_mut("max_layer_height").expect("max_layer_height");
    def.nullable = false;
    def.tooltip = "The highest printable layer height for the extruder. Used to limit the maximum layer height when enable adaptive layer height.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PrintConfig.cpp:4095
    def = this.options.get_mut("fan_min_speed").expect("fan_min_speed");
    def.r#type = ConfigOptionType::CoFloats;
    def.tooltip = "Minimum speed for part cooling fan.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![20.0])));
    // PrintConfig.cpp:4104
    def = this.options.get_mut("additional_cooling_fan_speed").expect("additional_cooling_fan_speed");
    def.tooltip = "Speed of auxiliary part cooling fan. Auxiliary fan will run at this speed during printing except the first several layers which is defined by no cooling layers.\nPlease enable auxiliary_fan in printer settings to use this feature. G-code command: M106 P2 S(0-255)".to_string();
    // PrintConfig.cpp:4114
    def = this.options.get_mut("min_layer_height").expect("min_layer_height");
    def.nullable = false;
    def.tooltip = "The lowest printable layer height for the extruder. Used to limit the minimum layer height when enable adaptive layer height.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.07])));
    // PrintConfig.cpp:4123
    def = this.options.get_mut("slow_down_min_speed").expect("slow_down_min_speed");
    def.tooltip = "The minimum print speed to which the printer slows down to maintain the minimum layer time defined above when the slowdown for better layer cooling is enabled.".to_string();
    // PrintConfig.cpp:4132
    def = this.options.get_mut("nozzle_diameter").expect("nozzle_diameter");
    def.nullable = false;
    def.tooltip = "The diameter of nozzle.".to_string();
    def.max = 100.0;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.4])));
    // PrintConfig.cpp:4150
    def = this.options.get_mut("host_type").expect("host_type");
    def.tooltip = "Snapmaker Orca can upload G-code files to a printer host. This field must contain the kind of the host.".to_string();
    def.enum_values = strings(&["prusalink", "prusaconnect", "octoprint", "duet", "flashair", "astrobox", "repetier", "mks", "esp3d", "crealityprint", "obico", "flashforge", "simplyprint", "elegoolink"]);
    def.enum_labels = strings(&["PrusaLink", "PrusaConnect", "Octo/Klipper", "Duet", "FlashAir", "AstroBox", "Repetier", "MKS", "ESP3D", "CrealityPrint", "Obico", "Flashforge", "SimplyPrint", "Elegoo Link"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::PrintHostType>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::PrintHostType>::with_value(enums::PrintHostType::from_i32(2))));
    // PrintConfig.cpp:4188
    def = this.options.get_mut("nozzle_volume").expect("nozzle_volume");
    def.r#type = ConfigOptionType::CoFloat;
    def.nullable = false;
    def.tooltip = "Volume of nozzle between the cutter and the end of nozzle.".to_string();
    def.readonly = false;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:4216
    def = this.options.get_mut("nozzle_volume_type").expect("nozzle_volume_type");
    def.label = "Nozzle volume type".to_string();
    def.tooltip = "Flow type of the nozzle installed on each extruder (one entry per extruder, e.g. standard / high_flow).".to_string();
    def.cli = "~~~noCLI".to_string();
    def.mode = ConfigOptionMode::ComDevelop;
    def.enum_values = strings(&["standard", "high_flow"]);
    def.enum_labels = strings(&["Standard", "High flow"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::FilamentVolumeType>::get_enum_values());
    // PrintConfig.cpp:4324
    def = this.options.get_mut("start_end_points").expect("start_end_points");
    def.tooltip = "The start and end points which is from cutter area to garbage can.".to_string();
    // PrintConfig.cpp:4340
    def = this.options.get_mut("ooze_prevention").expect("ooze_prevention");
    def.tooltip = "This option will drop the temperature of the inactive extruders to prevent oozing.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:4346
    def = this.options.get_mut("filename_format").expect("filename_format");
    def.tooltip = "Users can define the project file name when exporting.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("{input_filename_base}_{filament_type[initial_tool]}_{print_time}.gcode")));
    // PrintConfig.cpp:4382
    def = this.options.get_mut("detect_overhang_wall").expect("detect_overhang_wall");
    def.tooltip = "Detect the overhang percentage relative to line width and use different speed to print. For 100%% overhang, bridge speed is used.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:4390
    def = this.options.get_mut("wall_filament").expect("wall_filament");
    def.label = "Walls".to_string();
    def.tooltip = "Filament to print walls.".to_string();
    def.min = 1.0;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(1)));
    // PrintConfig.cpp:4399
    def = this.options.get_mut("inner_wall_line_width").expect("inner_wall_line_width");
    def.r#type = ConfigOptionType::CoFloatOrPercent;
    def.tooltip = "Line width of inner wall. If expressed as a %, it will be computed over the nozzle diameter.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "nozzle_diameter".to_string();
    def.max = 1000.0;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(0.0, false)));
    // PrintConfig.cpp:4411
    def = this.options.get_mut("inner_wall_speed").expect("inner_wall_speed");
    def.nullable = false;
    def.tooltip = "Speed of inner wall.".to_string();
    def.min = 1.0;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![60.0])));
    // PrintConfig.cpp:4421
    def = this.options.get_mut("wall_loops").expect("wall_loops");
    def.tooltip = "Number of walls of every layer.".to_string();
    // PrintConfig.cpp:4429
    def = this.options.get_mut("alternate_extra_wall").expect("alternate_extra_wall");
    def.tooltip = "This setting adds an extra wall to every other layer. This way the infill gets wedged vertically between the walls, resulting in stronger prints.\n\nWhen this option is enabled, the ensure vertical shell thickness option needs to be disabled.\n\nUsing lightning infill together with this option is not recommended as there is limited infill to anchor the extra perimeters to.".to_string();
    // PrintConfig.cpp:4438
    def = this.options.get_mut("post_process").expect("post_process");
    def.tooltip = "If you want to process the output G-code through custom scripts, just list their absolute paths here. Separate multiple scripts with a semicolon. Scripts will be passed the absolute path to the G-code file as the first argument, and they can access the Snapmaker Orca config settings by reading environment variables.".to_string();
    // PrintConfig.cpp:4629
    def = this.options.get_mut("printer_model").expect("printer_model");
    def.tooltip = "Type of the printer.".to_string();
    // PrintConfig.cpp:4660
    def = this.options.get_mut("raft_contact_distance").expect("raft_contact_distance");
    def.tooltip = "Z gap between object and raft. Ignored for soluble interface.".to_string();
    // PrintConfig.cpp:4669
    def = this.options.get_mut("raft_expansion").expect("raft_expansion");
    def.tooltip = "Expand all raft layers in XY plane.".to_string();
    // PrintConfig.cpp:4678
    def = this.options.get_mut("raft_first_layer_density").expect("raft_first_layer_density");
    def.tooltip = "Density of the first raft or support layer.".to_string();
    // PrintConfig.cpp:4697
    def = this.options.get_mut("raft_layers").expect("raft_layers");
    def.tooltip = "Object will be raised by this number of support layers. Use this function to avoid warping when printing ABS.".to_string();
    // PrintConfig.cpp:4708
    def = this.options.get_mut("resolution").expect("resolution");
    def.tooltip = "The G-code path is generated after simplifying the contour of models to avoid too many points and G-code lines. Smaller value means higher resolution and more time to slice.".to_string();
    // PrintConfig.cpp:4717
    def = this.options.get_mut("retraction_minimum_travel").expect("retraction_minimum_travel");
    def.nullable = false;
    def.tooltip = "Only trigger retraction when the travel distance is longer than this threshold.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![2.0])));
    // PrintConfig.cpp:4724
    def = this.options.get_mut("retract_before_wipe").expect("retract_before_wipe");
    def.nullable = false;
    def.tooltip = "The length of fast retraction before wipe, relative to retraction length.".to_string();
    def.set_default_value(Box::new(ConfigOptionPercents::from_values(vec![100.0])));
    // PrintConfig.cpp:4731
    def = this.options.get_mut("retract_when_changing_layer").expect("retract_when_changing_layer");
    def.nullable = false;
    def.tooltip = "Force a retraction when changes layer.".to_string();
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[false])));
    // PrintConfig.cpp:4737
    def = this.options.get_mut("retraction_length").expect("retraction_length");
    def.nullable = false;
    def.tooltip = "Some amount of material in extruder is pulled back to avoid ooze during long travel. Set zero to disable retraction.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.8])));
    // PrintConfig.cpp:4750
    def = this.options.get_mut("long_retractions_when_cut").expect("long_retractions_when_cut");
    def.nullable = false;
    def.label = "Long retraction when cut (beta)".to_string();
    def.tooltip = "Experimental feature: Retracting and cutting off the filament at a longer distance during changes to minimize purge. While this reduces flush significantly, it may also raise the risk of nozzle clogs or other printing problems.".to_string();
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[false])));
    // PrintConfig.cpp:4757
    def = this.options.get_mut("retraction_distances_when_cut").expect("retraction_distances_when_cut");
    def.nullable = false;
    def.tooltip = "Experimental feature: Retraction length before cutting off during filament change.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![18.0])));
    // PrintConfig.cpp:4765
    def = this.options.get_mut("retract_length_toolchange").expect("retract_length_toolchange");
    def.nullable = false;
    def.label = "Retraction Length (Toolchange)".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![10.0])));
    // PrintConfig.cpp:4776
    def = this.options.get_mut("z_hop").expect("z_hop");
    def.nullable = false;
    def.label = "Z-hop height".to_string();
    def.tooltip = "Whenever the retraction is done, the nozzle is lifted a little to create clearance between nozzle and the print. It prevents nozzle from hitting the print when travel move. Using spiral lines to lift Z can prevent stringing.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.4])));
    // PrintConfig.cpp:4787
    def = this.options.get_mut("retract_lift_above").expect("retract_lift_above");
    def.nullable = false;
    def.label = "Only lift Z above".to_string();
    def.tooltip = "If you set this to a positive value, Z lift will only take place above the specified absolute Z.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PrintConfig.cpp:4795
    def = this.options.get_mut("retract_lift_below").expect("retract_lift_below");
    def.nullable = false;
    def.label = "Only lift Z below".to_string();
    def.tooltip = "If you set this to a positive value, Z lift will only take place below the specified absolute Z.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PrintConfig.cpp:4803
    def = this.options.get_mut("z_hop_types").expect("z_hop_types");
    def.nullable = false;
    def.label = "Z-hop type".to_string();
    def.tooltip = "Type of Z-hop.".to_string();
    def.set_default_value(Box::new(ConfigOptionEnumsGeneric::from_values(vec![2])));
    // PrintConfig.cpp:4861
    def = this.options.get_mut("retract_restart_extra").expect("retract_restart_extra");
    def.nullable = false;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PrintConfig.cpp:4869
    def = this.options.get_mut("retract_restart_extra_toolchange").expect("retract_restart_extra_toolchange");
    def.nullable = false;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PrintConfig.cpp:4877
    def = this.options.get_mut("retraction_speed").expect("retraction_speed");
    def.nullable = false;
    def.tooltip = "Speed for retracting filament from the nozzle.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![30.0])));
    // PrintConfig.cpp:4885
    def = this.options.get_mut("deretraction_speed").expect("deretraction_speed");
    def.nullable = false;
    def.label = "De-retraction Speed".to_string();
    def.full_label = "De-retraction Speed".to_string();
    def.tooltip = "Speed for reloading filament into the nozzle. Zero means same speed of retraction.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PrintConfig.cpp:4893
    def = this.options.get_mut("use_firmware_retraction").expect("use_firmware_retraction");
    def.tooltip = "This experimental setting uses G10 and G11 commands to have the firmware handle the retraction. This is only supported in recent Marlin.".to_string();
    // PrintConfig.cpp:4912
    def = this.options.get_mut("seam_position").expect("seam_position");
    def.tooltip = "The start position to print each part of outer wall.".to_string();
    def.enum_values = strings(&["nearest", "aligned", "aligned_back", "back", "random"]);
    def.enum_labels = strings(&["Nearest", "Aligned", "Aligned back", "Back", "Random"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::SeamPosition>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::SeamPosition>::with_value(enums::SeamPosition::from_i32(1))));
    // PrintConfig.cpp:4936
    def = this.options.get_mut("seam_gap").expect("seam_gap");
    def.r#type = ConfigOptionType::CoFloatOrPercent;
    def.category = "".to_string();
    def.tooltip = "In order to reduce the visibility of the seam in a closed loop extrusion, the loop is interrupted and shortened by a specified amount.\nThis amount can be specified in millimeters or as a percentage of the current extruder diameter. The default value for this parameter is 10%.".to_string();
    def.sidetext = "mm or %".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(10.0, true)));
    // PrintConfig.cpp:4945
    def = this.options.get_mut("seam_slope_type").expect("seam_slope_type");
    def.label = "Scarf joint seam (beta)".to_string();
    def.category = "".to_string();
    def.tooltip = "Use scarf joint to minimize seam visibility and increase seam strength.".to_string();
    // PrintConfig.cpp:4958
    def = this.options.get_mut("seam_slope_conditional").expect("seam_slope_conditional");
    def.label = "Conditional scarf joint".to_string();
    def.category = "".to_string();
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:4964
    def = this.options.get_mut("scarf_angle_threshold").expect("scarf_angle_threshold");
    def.label = "Conditional angle threshold".to_string();
    def.category = "".to_string();
    def.tooltip = "This option sets the threshold angle for applying a conditional scarf joint seam.\nIf the maximum angle within the perimeter loop exceeds this value (indicating the absence of sharp corners), a scarf joint seam will be used. The default value is 155°.".to_string();
    // PrintConfig.cpp:5008
    def = this.options.get_mut("seam_slope_start_height").expect("seam_slope_start_height");
    def.category = "".to_string();
    def.tooltip = "Start height of the scarf.\nThis amount can be specified in millimeters or as a percentage of the current layer height. The default value for this parameter is 0.".to_string();
    def.sidetext = "mm or %".to_string();
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(0.0, false)));
    // PrintConfig.cpp:5018
    def = this.options.get_mut("seam_slope_entire_loop").expect("seam_slope_entire_loop");
    def.category = "".to_string();
    // PrintConfig.cpp:5024
    def = this.options.get_mut("seam_slope_min_length").expect("seam_slope_min_length");
    def.category = "".to_string();
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(20.0)));
    // PrintConfig.cpp:5032
    def = this.options.get_mut("seam_slope_steps").expect("seam_slope_steps");
    def.category = "".to_string();
    // PrintConfig.cpp:5039
    def = this.options.get_mut("seam_slope_inner_walls").expect("seam_slope_inner_walls");
    def.category = "".to_string();
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:5068
    def = this.options.get_mut("wipe_speed").expect("wipe_speed");
    def.r#type = ConfigOptionType::CoFloatOrPercent;
    def.category = "".to_string();
    def.tooltip = "The wipe speed is determined by the speed setting specified in this configuration. If the value is expressed as a percentage (e.g. 80%), it will be calculated based on the travel speed setting above. The default value for this parameter is 80%.".to_string();
    def.sidetext = "mm/s or %".to_string();
    def.ratio_over = "travel_speed".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(80.0, true)));
    // PrintConfig.cpp:5079
    def = this.options.get_mut("skirt_distance").expect("skirt_distance");
    def.tooltip = "The distance from the skirt to the brim or the object.".to_string();
    def.max = 60.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:5097
    def = this.options.get_mut("skirt_height").expect("skirt_height");
    def.tooltip = "How many layers of skirt. Usually only one layer.".to_string();
    // PrintConfig.cpp:5111
    def = this.options.get_mut("draft_shield").expect("draft_shield");
    def.tooltip = "A draft shield is useful to protect an ABS or ASA print from warping and detaching from print bed due to wind draft. It is usually needed only with open frame printers, i.e. without an enclosure.\n\nEnabled = skirt is as tall as the highest printed object. Otherwise 'Skirt height' is used.\nNote: With the draft shield active, the skirt will be printed at skirt distance from the object. Therefore, if brims are active it may intersect with them. To avoid this, increase the skirt distance value.\n".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["disabled", "enabled"]);
    def.enum_labels = strings(&["Disabled", "Enabled"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::DraftShield>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::DraftShield>::with_value(enums::DraftShield::from_i32(0))));
    // PrintConfig.cpp:5138
    def = this.options.get_mut("skirt_loops").expect("skirt_loops");
    def.tooltip = "Number of loops for the skirt. Zero means disabling skirt.".to_string();
    // PrintConfig.cpp:5167
    def = this.options.get_mut("slow_down_layer_time").expect("slow_down_layer_time");
    def.r#type = ConfigOptionType::CoFloats;
    def.tooltip = "The printing speed in exported G-code will be slowed down when the estimated layer time is shorter than this value in order to get better cooling for these layers.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![5.0])));
    // PrintConfig.cpp:5177
    def = this.options.get_mut("minimum_sparse_infill_area").expect("minimum_sparse_infill_area");
    def.tooltip = "Sparse infill area which is smaller than threshold value is replaced by internal solid infill.".to_string();
    // PrintConfig.cpp:5186
    def = this.options.get_mut("solid_infill_filament").expect("solid_infill_filament");
    def.label = "Solid infill".to_string();
    def.tooltip = "Filament to print solid infill.".to_string();
    def.min = 1.0;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(1)));
    // PrintConfig.cpp:5195
    def = this.options.get_mut("internal_solid_infill_line_width").expect("internal_solid_infill_line_width");
    def.r#type = ConfigOptionType::CoFloatOrPercent;
    def.tooltip = "Line width of internal solid infill. If expressed as a %, it will be computed over the nozzle diameter.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "nozzle_diameter".to_string();
    def.max = 1000.0;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(0.0, false)));
    // PrintConfig.cpp:5207
    def = this.options.get_mut("internal_solid_infill_speed").expect("internal_solid_infill_speed");
    def.nullable = false;
    def.tooltip = "Speed of internal solid infill, not the top and bottom surface.".to_string();
    def.min = 1.0;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![100.0])));
    // PrintConfig.cpp:5216
    def = this.options.get_mut("spiral_mode").expect("spiral_mode");
    def.tooltip = "Spiralize smooths out the z moves of the outer contour. And turns a solid model into a single walled print with solid bottom layers. The final generated model has no seam.".to_string();
    // PrintConfig.cpp:5224
    def = this.options.get_mut("spiral_mode_smooth").expect("spiral_mode_smooth");
    def.tooltip = "Smooth Spiral smooths out X and Y moves as well, resulting in no visible seam at all, even in the XY directions on walls that are not vertical.".to_string();
    // PrintConfig.cpp:5231
    def = this.options.get_mut("spiral_mode_max_xy_smoothing").expect("spiral_mode_max_xy_smoothing");
    def.tooltip = "Maximum distance to move points in XY to try to achieve a smooth spiral. If expressed as a %, it will be computed over nozzle diameter.".to_string();
    // PrintConfig.cpp:5266
    def = this.options.get_mut("timelapse_type").expect("timelapse_type");
    def.tooltip = "If smooth or traditional mode is selected, a timelapse video will be generated for each print. After each layer is printed, a snapshot is taken with the chamber camera. All of these snapshots are composed into a timelapse video when printing completes. If smooth mode is selected, the toolhead will move to the excess chute after each layer is printed and then take a snapshot. Since the melt filament may leak from the nozzle during the process of taking a snapshot, prime tower is required for smooth mode to wipe nozzle.".to_string();
    def.enum_labels = strings(&["Traditional", "Smooth"]);
    // PrintConfig.cpp:5283
    def = this.options.get_mut("standby_temperature_delta").expect("standby_temperature_delta");
    def.tooltip = "Temperature difference to be applied when an extruder is not active. The value is not used when 'idle_temperature' in filament settings is set to non-zero value.".to_string();
    def.sidetext = "∆℃".to_string();
    def.min = -1500.0;
    def.max = 1500.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:5327
    def = this.options.get_mut("machine_start_gcode").expect("machine_start_gcode");
    def.tooltip = "Start G-code when starting the entire print.".to_string();
    // PrintConfig.cpp:5336
    def = this.options.get_mut("filament_start_gcode").expect("filament_start_gcode");
    def.tooltip = "Start G-code when starting the printing of this filament.".to_string();
    // PrintConfig.cpp:5345
    def = this.options.get_mut("single_extruder_multi_material").expect("single_extruder_multi_material");
    def.label = "Single Extruder Multi Material".to_string();
    def.tooltip = "Use single nozzle to print multi filament.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:5390
    def = this.options.get_mut("wipe_tower_no_sparse_layers").expect("wipe_tower_no_sparse_layers");
    def.label = "No sparse layers (beta)".to_string();
    def.tooltip = "If enabled, the wipe tower will not be printed on layers with no tool changes. On layers with a tool change, extruder will travel downward to print the wipe tower. User is responsible for ensuring there is no collision with the print.".to_string();
    // PrintConfig.cpp:5454
    def = this.options.get_mut("support_type").expect("support_type");
    def.tooltip = "Normal (auto) and Tree (auto) are used to generate support automatically. If Normal (manual) or Tree (manual) is selected, only support enforcers are generated.".to_string();
    def.enum_labels = strings(&["Normal (auto)", "Tree (auto)", "Normal (manual)", "Tree (manual)"]);
    // PrintConfig.cpp:5471
    def = this.options.get_mut("support_object_xy_distance").expect("support_object_xy_distance");
    def.tooltip = "XY separation between an object and its support.".to_string();
    // PrintConfig.cpp:5503
    def = this.options.get_mut("support_on_build_plate_only").expect("support_on_build_plate_only");
    def.tooltip = "Don't create support on model surface, only on build plate.".to_string();
    // PrintConfig.cpp:5527
    def = this.options.get_mut("support_top_z_distance").expect("support_top_z_distance");
    def.tooltip = "The Z gap between the top support interface and object.".to_string();
    def.min = 0.0;
    // PrintConfig.cpp:5546
    def = this.options.get_mut("support_bottom_z_distance").expect("support_bottom_z_distance");
    def.tooltip = "The Z gap between the bottom support interface and object.".to_string();
    def.min = 0.0;
    // PrintConfig.cpp:5569
    def = this.options.get_mut("support_filament").expect("support_filament");
    def.tooltip = "Filament to print support base and raft. \"Default\" means no specific filament for support and current filament is used.".to_string();
    // PrintConfig.cpp:5585
    def = this.options.get_mut("support_line_width").expect("support_line_width");
    def.r#type = ConfigOptionType::CoFloatOrPercent;
    def.tooltip = "Line width of support. If expressed as a %, it will be computed over the nozzle diameter.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "nozzle_diameter".to_string();
    def.max = 1000.0;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(0.0, false)));
    // PrintConfig.cpp:5604
    def = this.options.get_mut("support_interface_filament").expect("support_interface_filament");
    def.tooltip = "Filament to print support interface. \"Default\" means no specific filament for support interface and current filament is used.".to_string();
    // PrintConfig.cpp:5614
    def = this.options.get_mut("support_interface_top_layers").expect("support_interface_top_layers");
    def.tooltip = "Number of top interface layers.".to_string();
    // PrintConfig.cpp:5632
    def = this.options.get_mut("support_interface_bottom_layers").expect("support_interface_bottom_layers");
    def.tooltip = "Number of bottom interface layers.".to_string();
    // PrintConfig.cpp:5646
    def = this.options.get_mut("support_interface_spacing").expect("support_interface_spacing");
    def.tooltip = "Spacing of interface lines. Zero means solid interface.\nForce using solid interface when support ironing is enabled.".to_string();
    // PrintConfig.cpp:5675
    def = this.options.get_mut("support_bottom_interface_spacing").expect("support_bottom_interface_spacing");
    def.tooltip = "Spacing of bottom interface lines. Zero means solid interface.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:5684
    def = this.options.get_mut("support_interface_speed").expect("support_interface_speed");
    def.nullable = false;
    def.tooltip = "Speed of support interface.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![80.0])));
    // PrintConfig.cpp:5693
    def = this.options.get_mut("support_base_pattern").expect("support_base_pattern");
    def.tooltip = "Line pattern of support.\n\nThe Default option for Tree supports is Hollow, which means no base pattern. For other support types, the Default option is the Rectilinear pattern.\n\nNOTE: For Organic supports, the two walls are supported only with the Hollow/Default base pattern. The Lightning base pattern is supported only by Tree Slim/Strong/Hybrid supports. For the other support types, the Rectilinear will be used instead of Lightning.".to_string();
    // PrintConfig.cpp:5718
    def = this.options.get_mut("support_interface_pattern").expect("support_interface_pattern");
    def.tooltip = "Line pattern of support interface. Default pattern for non-soluble support interface is Rectilinear, while default pattern for soluble support interface is Concentric.".to_string();
    // PrintConfig.cpp:5738
    def = this.options.get_mut("support_base_pattern_spacing").expect("support_base_pattern_spacing");
    def.tooltip = "Spacing between support lines.".to_string();
    // PrintConfig.cpp:5747
    def = this.options.get_mut("support_expansion").expect("support_expansion");
    def.tooltip = "Expand (+) or shrink (-) the horizontal span of normal support.".to_string();
    // PrintConfig.cpp:5755
    def = this.options.get_mut("support_speed").expect("support_speed");
    def.nullable = false;
    def.tooltip = "Speed of support.".to_string();
    def.min = 1.0;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![80.0])));
    // PrintConfig.cpp:5764
    def = this.options.get_mut("support_style").expect("support_style");
    def.tooltip = "Style and shape of the support. For normal support, projecting the supports into a regular grid will create more stable supports (default), while snug support towers will save material and reduce object scarring.\nFor tree support, slim and organic style will merge branches more aggressively and save a lot of material (default organic), while hybrid style will create similar structure to normal support under large flat overhangs.".to_string();
    def.enum_values = strings(&["default", "grid", "snug", "organic", "tree_slim", "tree_strong", "tree_hybrid"]);
    def.enum_labels = strings(&["Default (Grid/Organic)", "Grid", "Snug", "Organic", "Tree Slim", "Tree Strong", "Tree Hybrid"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::SupportMaterialStyle>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::SupportMaterialStyle>::with_value(enums::SupportMaterialStyle::from_i32(0))));
    // PrintConfig.cpp:5792
    def = this.options.get_mut("independent_support_layer_height").expect("independent_support_layer_height");
    def.tooltip = "Support layer uses layer height independent with object layer. This is to support customizing z-gap and save print time. This option will be invalid when the prime tower is enabled.".to_string();
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:5821
    def = this.options.get_mut("tree_support_branch_angle").expect("tree_support_branch_angle");
    def.label = "Tree support branch angle".to_string();
    def.tooltip = "This setting determines the maximum overhang angle that the branches of tree support are allowed to make. If the angle is increased, the branches can be printed more horizontally, allowing them to reach farther.".to_string();
    // PrintConfig.cpp:5892
    def = this.options.get_mut("tree_support_branch_distance").expect("tree_support_branch_distance");
    def.label = "Tree support branch distance".to_string();
    // PrintConfig.cpp:5945
    def = this.options.get_mut("tree_support_tip_diameter").expect("tree_support_tip_diameter");
    def.label = "Tip Diameter".to_string();
    def.tooltip = "Branch tip diameter for organic supports.".to_string();
    def.min = 0.0;
    def.max = 100.0;
    // PrintConfig.cpp:5956
    def = this.options.get_mut("tree_support_branch_diameter").expect("tree_support_branch_diameter");
    def.label = "Tree support branch diameter".to_string();
    // PrintConfig.cpp:5966
    def = this.options.get_mut("tree_support_branch_diameter_angle").expect("tree_support_branch_diameter_angle");
    def.label = "Branch Diameter Angle".to_string();
    def.tooltip = "The angle of the branches' diameter as they gradually become thicker towards the bottom. An angle of 0 will cause the branches to have uniform thickness over their length. A bit of an angle can increase stability of the organic support.".to_string();
    // PrintConfig.cpp:5990
    def = this.options.get_mut("tree_support_wall_count").expect("tree_support_wall_count");
    def.tooltip = "This setting specifies the count of support walls in the range of [0,2]. 0 means auto.".to_string();
    def.min = 0.0;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(0)));
    // PrintConfig.cpp:6014
    def = this.options.get_mut("support_ironing_pattern").expect("support_ironing_pattern");
    def.label = "Support Ironing Pattern".to_string();
    def.tooltip = "The pattern that will be used when ironing.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["rectilinear", "concentric"]);
    def.enum_labels = strings(&["Rectilinear", "Concentric"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::InfillPattern>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::InfillPattern>::with_value(enums::InfillPattern::from_i32(2))));
    // PrintConfig.cpp:6026
    def = this.options.get_mut("support_ironing_flow").expect("support_ironing_flow");
    def.label = "Support Ironing flow".to_string();
    def.tooltip = "The amount of material to extrude during ironing. Relative to flow of normal support interface layer height. Too high value results in overextrusion on the surface.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:6038
    def = this.options.get_mut("support_ironing_spacing").expect("support_ironing_spacing");
    def.label = "Support Ironing line spacing".to_string();
    def.tooltip = "The distance between the lines of ironing.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:6078
    def = this.options.get_mut("nozzle_temperature").expect("nozzle_temperature");
    def.nullable = false;
    def.tooltip = "Nozzle temperature for layers after the initial one.".to_string();
    def.sidetext = "℃".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![200])));
    // PrintConfig.cpp:6087
    def = this.options.get_mut("nozzle_temperature_range_low").expect("nozzle_temperature_range_low");
    def.sidetext = "℃".to_string();
    def.readonly = false;
    def.max = 1500.0;
    // PrintConfig.cpp:6095
    def = this.options.get_mut("nozzle_temperature_range_high").expect("nozzle_temperature_range_high");
    def.sidetext = "℃".to_string();
    def.readonly = false;
    def.max = 1500.0;
    // PrintConfig.cpp:6108
    def = this.options.get_mut("detect_thin_wall").expect("detect_thin_wall");
    def.tooltip = "Detect thin wall which can't contain two line width. And use single line to print. Maybe printed not very well, because it's not closed loop.".to_string();
    // PrintConfig.cpp:6116
    def = this.options.get_mut("change_filament_gcode").expect("change_filament_gcode");
    def.tooltip = "This G-code is inserted when filament is changed, including T commands to trigger tool change.".to_string();
    // PrintConfig.cpp:6134
    def = this.options.get_mut("top_surface_line_width").expect("top_surface_line_width");
    def.r#type = ConfigOptionType::CoFloatOrPercent;
    def.tooltip = "Line width for top surfaces. If expressed as a %, it will be computed over the nozzle diameter.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "nozzle_diameter".to_string();
    def.max = 1000.0;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(0.0, false)));
    // PrintConfig.cpp:6146
    def = this.options.get_mut("top_surface_speed").expect("top_surface_speed");
    def.nullable = false;
    def.tooltip = "Speed of top surface infill which is solid.".to_string();
    def.min = 1.0;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![100.0])));
    // PrintConfig.cpp:6155
    def = this.options.get_mut("top_shell_layers").expect("top_shell_layers");
    def.tooltip = "This is the number of solid layers of top shell, including the top surface layer. When the thickness calculated by this value is thinner than top shell thickness, the top shell layers will be increased.".to_string();
    def.sidetext = "layers".to_string();
    // PrintConfig.cpp:6166
    def = this.options.get_mut("top_shell_thickness").expect("top_shell_thickness");
    def.tooltip = "The number of top solid layers is increased when slicing if the thickness calculated by top shell layers is thinner than this value. This can avoid having too thin shell when layer height is small. 0 means that this setting is disabled and thickness of top shell is absolutely determined by top shell layers.".to_string();
    // PrintConfig.cpp:6178
    def = this.options.get_mut("top_color_penetration_layers").expect("top_color_penetration_layers");
    def.sidetext = "layers".to_string();
    def.min = 0.0;
    // PrintConfig.cpp:6187
    def = this.options.get_mut("top_surface_density").expect("top_surface_density");
    def.tooltip = "Density of top surface layer. A value of 100% creates a fully solid, smooth top layer. Reducing this value results in a textured top surface, according to the chosen top surface pattern. A value of 0% will result in only the walls on the top layer being created. Intended for aesthetic or functional purposes, not to fix issues such as over-extrusion.".to_string();
    def.mode = ConfigOptionMode::ComSimple;
    // PrintConfig.cpp:6199
    def = this.options.get_mut("bottom_surface_density").expect("bottom_surface_density");
    def.tooltip = "Density of the bottom surface layer. Intended for aesthetic or functional purposes, not to fix issues such as over-extrusion.\nWARNING: Lowering this value may negatively affect bed adhesion.".to_string();
    def.mode = ConfigOptionMode::ComSimple;
    // PrintConfig.cpp:6211
    def = this.options.get_mut("travel_speed").expect("travel_speed");
    def.nullable = false;
    def.tooltip = "Speed of travel which is faster and without extrusion.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![120.0])));
    // PrintConfig.cpp:6219
    def = this.options.get_mut("travel_speed_z").expect("travel_speed_z");
    def.r#type = ConfigOptionType::CoFloat;
    def.nullable = false;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:6229
    def = this.options.get_mut("wipe").expect("wipe");
    def.nullable = false;
    def.tooltip = "Move nozzle along the last extrusion path when retracting to clean any leaked material on the nozzle. This can minimize blobs when printing a new part after traveling.".to_string();
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[false])));
    // PrintConfig.cpp:6236
    def = this.options.get_mut("wipe_distance").expect("wipe_distance");
    def.nullable = false;
    def.tooltip = "Describe how long the nozzle will move along the last path when retracting.\n\nDepending on how long the wipe operation lasts, how fast and long the extruder/filament retraction settings are, a retraction move may be needed to retract the remaining filament.\n\nSetting a value in the retract amount before wipe setting below will perform any excess retraction before the wipe, else it will be performed after.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![1.0])));
    // PrintConfig.cpp:6254
    def = this.options.get_mut("enable_tower_interface_features").expect("enable_tower_interface_features");
    def.tooltip = "Enable optimized prime tower interface behavior when different materials meet.".to_string();
    // PrintConfig.cpp:6286
    def = this.options.get_mut("flush_multiplier").expect("flush_multiplier");
    def.r#type = ConfigOptionType::CoFloat;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.3)));
    // PrintConfig.cpp:6317
    def = this.options.get_mut("prime_tower_width").expect("prime_tower_width");
    def.tooltip = "Width of the prime tower.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(60.0)));
    // PrintConfig.cpp:6325
    def = this.options.get_mut("wipe_tower_rotation_angle").expect("wipe_tower_rotation_angle");
    def.label = "Wipe tower rotation angle".to_string();
    def.tooltip = "Wipe tower rotation angle with respect to X axis.".to_string();
    def.sidetext = "°".to_string();
    def.cli = "".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:6332
    def = this.options.get_mut("prime_tower_brim_width").expect("prime_tower_brim_width");
    def.gui_type = GUIType::Undefined;
    def.tooltip = "Width of the brim.".to_string();
    def.min = 0.0;
    def.enum_values = strings(&[]);
    def.enum_labels = strings(&[]);
    // PrintConfig.cpp:6463
    def = this.options.get_mut("flush_into_objects").expect("flush_into_objects");
    def.tooltip = "This object will be used to purge the nozzle after a filament change to save filament and decrease the print time. Colors of the objects will be mixed as a result. It will not take effect unless the prime tower is enabled.".to_string();
    // PrintConfig.cpp:6524
    def = this.options.get_mut("filament_adhesiveness_category").expect("filament_adhesiveness_category");
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![100])));
    // PrintConfig.cpp:6531
    def = this.options.get_mut("xy_hole_compensation").expect("xy_hole_compensation");
    def.tooltip = "Holes in objects will expand or contract in the XY plane by the configured value. Positive values make holes bigger, negative values make holes smaller. This function is used to adjust sizes slightly when the objects have assembling issues.".to_string();
    // PrintConfig.cpp:6541
    def = this.options.get_mut("xy_contour_compensation").expect("xy_contour_compensation");
    def.tooltip = "Contours of objects will expand or contract in the XY plane by the configured value. Positive values make contours bigger, negative values make contours smaller. This function is used to adjust sizes slightly when the objects have assembling issues.".to_string();
    // PrintConfig.cpp:6604
    def = this.options.get_mut("use_relative_e_distances").expect("use_relative_e_distances");
    def.tooltip = "Relative extrusion is recommended when using \"label_objects\" option. Some extruders work better with this option unchecked (absolute extrusion mode). Wipe tower is only compatible with relative mode. It is recommended on most printers. Default is checked.".to_string();
    // PrintConfig.cpp:6613
    def = this.options.get_mut("wall_generator").expect("wall_generator");
    def.tooltip = "Classic wall generator produces walls with constant extrusion width and for very thin areas is used gap-fill. Arachne engine produces walls with variable extrusion width.".to_string();
    // PrintConfig.cpp:6627
    def = this.options.get_mut("wall_transition_length").expect("wall_transition_length");
    def.tooltip = "When transitioning between different numbers of walls as the part becomes thinner, a certain amount of space is allotted to split or join the wall segments. It's expressed as a percentage over nozzle diameter.".to_string();
    // PrintConfig.cpp:6638
    def = this.options.get_mut("wall_transition_filter_deviation").expect("wall_transition_filter_deviation");
    def.tooltip = "Prevent transitioning back and forth between one extra wall and one less. This margin extends the range of extrusion widths which follow to [Minimum wall width - margin, 2 * Minimum wall width + margin]. Increasing this margin reduces the number of transitions, which reduces the number of extrusion starts/stops and travel time. However, large extrusion width variation can lead to under- or overextrusion problems. It's expressed as a percentage over nozzle diameter.".to_string();
    // PrintConfig.cpp:6653
    def = this.options.get_mut("wall_transition_angle").expect("wall_transition_angle");
    def.tooltip = "When to create transitions between even and odd numbers of walls. A wedge shape with an angle greater than this setting will not have transitions and no walls will be printed in the center to fill the remaining space. Reducing this setting reduces the number and length of these center walls, but may leave gaps or overextrude.".to_string();
    // PrintConfig.cpp:6666
    def = this.options.get_mut("wall_distribution_count").expect("wall_distribution_count");
    def.tooltip = "The number of walls, counted from the center, over which the variation needs to be spread. Lower values mean that the outer walls don't change in width.".to_string();
    // PrintConfig.cpp:6675
    def = this.options.get_mut("min_feature_size").expect("min_feature_size");
    def.tooltip = "Minimum thickness of thin features. Model features that are thinner than this value will not be printed, while features thicker than than this value will be widened to the minimum wall width. It's expressed as a percentage over nozzle diameter.".to_string();
    // PrintConfig.cpp:6710
    def = this.options.get_mut("min_bead_width").expect("min_bead_width");
    def.tooltip = "Width of the wall that will replace thin features (according to the Minimum feature size) of the model. If the Minimum wall width is thinner than the thickness of the feature, the wall will become as thick as the feature itself. It's expressed as a percentage over nozzle diameter.".to_string();
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_retraction_length").expect("filament_retraction_length");
    def.tooltip = "Some amount of material in extruder is pulled back to avoid ooze during long travel. Set zero to disable retraction.".to_string();
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_z_hop").expect("filament_z_hop");
    def.label = "Z-hop height".to_string();
    def.tooltip = "Whenever the retraction is done, the nozzle is lifted a little to create clearance between nozzle and the print. It prevents nozzle from hitting the print when travel move. Using spiral lines to lift Z can prevent stringing.".to_string();
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_z_hop_types").expect("filament_z_hop_types");
    def.label = "Z-hop type".to_string();
    def.tooltip = "Type of Z-hop.".to_string();
    def.set_default_value(Box::new(ConfigOptionEnumsGenericNullable::from_values(vec![2])));
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_retract_lift_above").expect("filament_retract_lift_above");
    def.label = "Only lift Z above".to_string();
    def.tooltip = "If you set this to a positive value, Z lift will only take place above the specified absolute Z.".to_string();
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_retract_lift_below").expect("filament_retract_lift_below");
    def.label = "Only lift Z below".to_string();
    def.tooltip = "If you set this to a positive value, Z lift will only take place below the specified absolute Z.".to_string();
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_retraction_speed").expect("filament_retraction_speed");
    def.tooltip = "Speed for retracting filament from the nozzle.".to_string();
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_deretraction_speed").expect("filament_deretraction_speed");
    def.label = "De-retraction Speed".to_string();
    def.full_label = "De-retraction Speed".to_string();
    def.tooltip = "Speed for reloading filament into the nozzle. Zero means same speed of retraction.".to_string();
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_retraction_minimum_travel").expect("filament_retraction_minimum_travel");
    def.tooltip = "Only trigger retraction when the travel distance is longer than this threshold.".to_string();
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_wipe_distance").expect("filament_wipe_distance");
    def.tooltip = "Describe how long the nozzle will move along the last path when retracting.\n\nDepending on how long the wipe operation lasts, how fast and long the extruder/filament retraction settings are, a retraction move may be needed to retract the remaining filament.\n\nSetting a value in the retract amount before wipe setting below will perform any excess retraction before the wipe, else it will be performed after.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloatsNullable::from_values(vec![1.0])));
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_retract_when_changing_layer").expect("filament_retract_when_changing_layer");
    def.tooltip = "Force a retraction when changes layer.".to_string();
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_wipe").expect("filament_wipe");
    def.tooltip = "Move nozzle along the last extrusion path when retracting to clean any leaked material on the nozzle. This can minimize blobs when printing a new part after traveling.".to_string();
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_retract_before_wipe").expect("filament_retract_before_wipe");
    def.tooltip = "The length of fast retraction before wipe, relative to retraction length.".to_string();
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_long_retractions_when_cut").expect("filament_long_retractions_when_cut");
    def.label = "Long retraction when cut (beta)".to_string();
    def.tooltip = "Experimental feature: Retracting and cutting off the filament at a longer distance during changes to minimize purge. While this reduces flush significantly, it may also raise the risk of nozzle clogs or other printing problems.".to_string();
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_retraction_distances_when_cut").expect("filament_retraction_distances_when_cut");
    def.tooltip = "Experimental feature: Retraction length before cutting off during filament change.".to_string();
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_retract_length_toolchange").expect("filament_retract_length_toolchange");
    def.label = "Retraction Length (Toolchange)".to_string();
    def.full_label = "Retraction Length (Toolchange)".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatsNullable::from_values(vec![10.0])));
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_retract_restart_extra_toolchange").expect("filament_retract_restart_extra_toolchange");
    def.label = "Extra length on restart".to_string();
    def.full_label = "".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatsNullable::from_values(vec![0.0])));
    // PrintConfig.cpp:6766
    def = this.options.get_mut("detect_narrow_internal_solid_infill").expect("detect_narrow_internal_solid_infill");
    def.tooltip = "This option will auto-detect narrow internal solid infill areas. If enabled, the concentric pattern will be used for the area to speed up printing. Otherwise, the rectilinear pattern will be used by default.".to_string();
    // PrintConfig.cpp:6854
    def = this.options.get_mut("display_width").expect("display_width");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:6860
    def = this.options.get_mut("display_height").expect("display_height");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:6866
    def = this.options.get_mut("display_pixels_x").expect("display_pixels_x");
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:6873
    def = this.options.get_mut("display_pixels_y").expect("display_pixels_y");
    def.tooltip = "".to_string();
    // PrintConfig.cpp:6880
    def = this.options.get_mut("display_mirror_x").expect("display_mirror_x");
    def.label = "".to_string();
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:6887
    def = this.options.get_mut("display_mirror_y").expect("display_mirror_y");
    def.label = "".to_string();
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:6894
    def = this.options.get_mut("display_orientation").expect("display_orientation");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:6905
    def = this.options.get_mut("fast_tilt_time").expect("fast_tilt_time");
    def.label = "".to_string();
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:6914
    def = this.options.get_mut("slow_tilt_time").expect("slow_tilt_time");
    def.label = "".to_string();
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:6923
    def = this.options.get_mut("area_fill").expect("area_fill");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:6931
    def = this.options.get_mut("relative_correction").expect("relative_correction");
    def.label = "".to_string();
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:6939
    def = this.options.get_mut("relative_correction_x").expect("relative_correction_x");
    def.label = "".to_string();
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:6947
    def = this.options.get_mut("relative_correction_y").expect("relative_correction_y");
    def.label = "".to_string();
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:6955
    def = this.options.get_mut("relative_correction_z").expect("relative_correction_z");
    def.label = "".to_string();
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:6963
    def = this.options.get_mut("absolute_correction").expect("absolute_correction");
    def.label = "".to_string();
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:6970
    def = this.options.get_mut("elefant_foot_min_width").expect("elefant_foot_min_width");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:6979
    def = this.options.get_mut("gamma_correction").expect("gamma_correction");
    def.label = "".to_string();
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:6991
    def = this.options.get_mut("material_colour").expect("material_colour");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:6997
    def = this.options.get_mut("material_type").expect("material_type");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:7009
    def = this.options.get_mut("initial_layer_height").expect("initial_layer_height");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7016
    def = this.options.get_mut("bottle_volume").expect("bottle_volume");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7023
    def = this.options.get_mut("bottle_weight").expect("bottle_weight");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7030
    def = this.options.get_mut("material_density").expect("material_density");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7037
    def = this.options.get_mut("bottle_cost").expect("bottle_cost");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7044
    def = this.options.get_mut("faded_layers").expect("faded_layers");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:7052
    def = this.options.get_mut("min_exposure_time").expect("min_exposure_time");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7060
    def = this.options.get_mut("max_exposure_time").expect("max_exposure_time");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7068
    def = this.options.get_mut("exposure_time").expect("exposure_time");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7075
    def = this.options.get_mut("min_initial_exposure_time").expect("min_initial_exposure_time");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7083
    def = this.options.get_mut("max_initial_exposure_time").expect("max_initial_exposure_time");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7091
    def = this.options.get_mut("initial_exposure_time").expect("initial_exposure_time");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7098
    def = this.options.get_mut("material_correction").expect("material_correction");
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:7105
    def = this.options.get_mut("material_correction_x").expect("material_correction_x");
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:7112
    def = this.options.get_mut("material_correction_y").expect("material_correction_y");
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:7119
    def = this.options.get_mut("material_correction_z").expect("material_correction_z");
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:7132
    def = this.options.get_mut("default_sla_material_profile").expect("default_sla_material_profile");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:7144
    def = this.options.get_mut("default_sla_print_profile").expect("default_sla_print_profile");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:7156
    def = this.options.get_mut("supports_enable").expect("supports_enable");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:7163
    def = this.options.get_mut("support_head_front_diameter").expect("support_head_front_diameter");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7172
    def = this.options.get_mut("support_head_penetration").expect("support_head_penetration");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7181
    def = this.options.get_mut("support_head_width").expect("support_head_width");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7191
    def = this.options.get_mut("support_pillar_diameter").expect("support_pillar_diameter");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7201
    def = this.options.get_mut("support_small_pillar_diameter_percent").expect("support_small_pillar_diameter_percent");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7211
    def = this.options.get_mut("support_max_bridges_on_pillar").expect("support_max_bridges_on_pillar");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:7219
    def = this.options.get_mut("support_pillar_connection_mode").expect("support_pillar_connection_mode");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:7232
    def = this.options.get_mut("support_buildplate_only").expect("support_buildplate_only");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:7239
    def = this.options.get_mut("support_pillar_widening_factor").expect("support_pillar_widening_factor");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:7248
    def = this.options.get_mut("support_base_diameter").expect("support_base_diameter");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7258
    def = this.options.get_mut("support_base_height").expect("support_base_height");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7267
    def = this.options.get_mut("support_base_safety_distance").expect("support_base_safety_distance");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7277
    def = this.options.get_mut("support_critical_angle").expect("support_critical_angle");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7287
    def = this.options.get_mut("support_max_bridge_length").expect("support_max_bridge_length");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7296
    def = this.options.get_mut("support_max_pillar_link_distance").expect("support_max_pillar_link_distance");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7305
    def = this.options.get_mut("support_object_elevation").expect("support_object_elevation");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7315
    def = this.options.get_mut("support_points_density_relative").expect("support_points_density_relative");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7323
    def = this.options.get_mut("support_points_minimal_distance").expect("support_points_minimal_distance");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:7331
    def = this.options.get_mut("pad_enable").expect("pad_enable");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:7338
    def = this.options.get_mut("pad_wall_thickness").expect("pad_wall_thickness");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7348
    def = this.options.get_mut("pad_wall_height").expect("pad_wall_height");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7358
    def = this.options.get_mut("pad_brim_size").expect("pad_brim_size");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7368
    def = this.options.get_mut("pad_max_merge_distance").expect("pad_max_merge_distance");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7377
    def = this.options.get_mut("pad_wall_slope").expect("pad_wall_slope");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7387
    def = this.options.get_mut("pad_around_object").expect("pad_around_object");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:7394
    def = this.options.get_mut("pad_around_object_everywhere").expect("pad_around_object_everywhere");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:7401
    def = this.options.get_mut("pad_object_gap").expect("pad_object_gap");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7411
    def = this.options.get_mut("pad_object_connector_stride").expect("pad_object_connector_stride");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7420
    def = this.options.get_mut("pad_object_connector_width").expect("pad_object_connector_width");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7429
    def = this.options.get_mut("pad_object_connector_penetration").expect("pad_object_connector_penetration");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7438
    def = this.options.get_mut("hollowing_enable").expect("hollowing_enable");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:7445
    def = this.options.get_mut("hollowing_min_thickness").expect("hollowing_min_thickness");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:7455
    def = this.options.get_mut("hollowing_quality").expect("hollowing_quality");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:7464
    def = this.options.get_mut("hollowing_closing_distance").expect("hollowing_closing_distance");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:7474
    def = this.options.get_mut("material_print_speed").expect("material_print_speed");
    def.label = "".to_string();
    def.tooltip = "".to_string();
}

/// The options Bambu Studio does not have.
pub fn added(this: &mut PrintConfigDef) {
    let mut def: &mut ConfigOptionDef;
    // PrintConfig.cpp:570
    def = this.add("elefant_foot_compensation_layers", ConfigOptionType::CoInt);
    def.label = "Elephant foot compensation layers".to_string();
    def.printer_technology = PrinterTechnology::PtAny;
    def.category = "Quality".to_string();
    def.tooltip = "The number of layers on which the elephant foot compensation will be active. The first layer will be shrunk by the elephant foot compensation value, then the next layers will be linearly shrunk less, up to the layer indicated by this value.".to_string();
    def.sidetext = "layers".to_string();
    def.min = 1.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(1)));
    // PrintConfig.cpp:598
    def = this.add("preferred_orientation", ConfigOptionType::CoFloat);
    def.label = "Preferred orientation".to_string();
    def.printer_technology = PrinterTechnology::PtAny;
    def.tooltip = "Automatically orient stls on the Z axis upon initial import.".to_string();
    def.sidetext = "°".to_string();
    def.min = -360.0;
    def.max = 360.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:615
    def = this.add("bbl_use_printhost", ConfigOptionType::CoBool);
    def.label = "Use 3rd-party print host".to_string();
    def.printer_technology = PrinterTechnology::PtAny;
    def.tooltip = "Allow controlling BambuLab's printer through 3rd party print hosts.".to_string();
    def.cli = "~~~noCLI".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:760
    def = this.add("textured_cool_plate_temp", ConfigOptionType::CoInts);
    def.label = "Other layers".to_string();
    def.full_label = "Bed temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Bed temperature for layers except the initial one. A value of 0 means the filament does not support printing on this plate.".to_string();
    def.sidetext = "℃".to_string();
    def.min = 0.0;
    def.max = 300.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![40])));
    // PrintConfig.cpp:800
    def = this.add("graphic_effect_plate_temp", ConfigOptionType::CoInts);
    def.label = "Other layers".to_string();
    def.full_label = "Bed temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Bed temperature for layers except the initial one. A value of 0 means the filament does not support printing on this plate.".to_string();
    def.sidetext = "℃".to_string();
    def.min = 0.0;
    def.max = 300.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![0])));
    // PrintConfig.cpp:830
    def = this.add("textured_cool_plate_temp_initial_layer", ConfigOptionType::CoInts);
    def.label = "Initial layer".to_string();
    def.full_label = "Initial layer bed temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Bed temperature of the initial layer. A value of 0 means the filament does not support printing on this plate.".to_string();
    def.sidetext = "℃".to_string();
    def.min = 0.0;
    def.max = 120.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![40])));
    // PrintConfig.cpp:869
    def = this.add("graphic_effect_plate_temp_initial_layer", ConfigOptionType::CoInts);
    def.label = "Initial layer".to_string();
    def.full_label = "Initial layer bed temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Bed temperature of the initial layer. A value of 0 means the filament does not support printing on this plate.".to_string();
    def.sidetext = "℃".to_string();
    def.min = 0.0;
    def.max = 300.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![0])));
    // PrintConfig.cpp:923
    def = this.add("default_bed_type", ConfigOptionType::CoString);
    def.label = "Default bed type".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Default bed type for the printer (supports both numeric and string format).".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp:1008
    def = this.add("gap_fill_target", ConfigOptionType::CoEnum);
    def.label = "Apply gap fill".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Enables gap fill for the selected solid surfaces. The minimum gap length that will be filled can be controlled from the filter out tiny gaps option below.\n\nOptions:\n1. Everywhere: Applies gap fill to top, bottom and internal solid surfaces for maximum strength\n2. Top and Bottom surfaces: Applies gap fill to top and bottom surfaces only, balancing print speed, reducing potential over extrusion in the solid infill and making sure the top and bottom surfaces have no pinhole gaps\n3. Nowhere: Disables gap fill for all solid infill areas\n\nNote that if using the classic perimeter generator, gap fill may also be generated between perimeters, if a full width line cannot fit between them. That perimeter gap fill is not controlled by this setting.\n\nIf you would like all gap fill, including the classic perimeter generated one, removed, set the filter out tiny gaps value to a large number, like 999999.\n\nHowever this is not advised, as gap fill between perimeters is contributing to the model's strength. For models where excessive gap fill is generated between perimeters, a better option would be to switch to the arachne wall generator and use this option to control whether the cosmetic top and bottom surface gap fill is generated.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["everywhere", "topbottom", "nowhere"]);
    def.enum_labels = strings(&["Everywhere", "Top and bottom surfaces", "Nowhere"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::GapFillTarget>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::GapFillTarget>::with_value(enums::GapFillTarget::from_i32(2))));
    // PrintConfig.cpp:1115
    def = this.add("internal_bridge_angle", ConfigOptionType::CoFloat);
    def.label = "Internal bridge infill direction".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Internal bridging angle override. If left to zero, the bridging angle will be calculated automatically. Otherwise the provided angle will be used for internal bridges. Use 180°for zero angle.\n\nIt is recommended to leave it at 0 unless there is a specific model need not to.".to_string();
    def.sidetext = "°".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:1126
    def = this.add("bridge_density", ConfigOptionType::CoPercent);
    def.label = "External bridge density".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Controls the density (spacing) of external bridge lines. Default is 100%.\n\nLower density external bridges can help improve reliability as there is more space for air to circulate around the extruded bridge, improving its cooling speed. Minimum is 10%.\n\nHigher densities can produce smoother bridge surfaces, as overlapping lines provide additional support during printing. Maximum is 120%. \nNote: Bridge density that is too high can cause warping or overextrusion.".to_string();
    def.sidetext = "%".to_string();
    def.min = 10.0;
    def.max = 120.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPercent::with_value(100.0)));
    // PrintConfig.cpp:1141
    def = this.add("internal_bridge_density", ConfigOptionType::CoPercent);
    def.label = "Internal bridge density".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Controls the density (spacing) of internal bridge lines. 100% means solid bridge. Default is 100%.\n\nLower density internal bridges can help reduce top surface pillowing and improve internal bridge reliability as there is more space for air to circulate around the extruded bridge, improving its cooling speed.\n\nThis option works particularly well when combined with the second internal bridge over infill option, further improving internal bridging structure before solid infill is extruded.".to_string();
    def.sidetext = "%".to_string();
    def.min = 10.0;
    def.max = 100.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPercent::with_value(100.0)));
    // PrintConfig.cpp:1165
    def = this.add("internal_bridge_flow", ConfigOptionType::CoFloat);
    def.label = "Internal bridge flow ratio".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "This value governs the thickness of the internal bridge layer. This is the first layer over sparse infill. Decrease this value slightly (for example 0.9) to improve surface quality over sparse infill.\n\nThe actual internal bridge flow used is calculated by multiplying this value with the bridge flow ratio, the filament flow ratio, and if set, the object's flow ratio.".to_string();
    def.min = 0.0;
    def.max = 2.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(1.0)));
    // PrintConfig.cpp:1186
    def = this.add("bottom_solid_infill_flow_ratio", ConfigOptionType::CoFloat);
    def.label = "Bottom surface flow ratio".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Advanced".to_string();
    def.tooltip = "This factor affects the amount of material for bottom solid infill.\n\nThe actual bottom solid infill flow used is calculated by multiplying this value with the filament flow ratio, and if set, the object's flow ratio.".to_string();
    def.min = 0.0;
    def.max = 2.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(1.0)));
    // PrintConfig.cpp:1204
    def = this.add("only_one_wall_top", ConfigOptionType::CoBool);
    def.label = "Only one wall on top surfaces".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Use only one wall on flat top surfaces, to give more space to the top infill pattern.".to_string();
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:1211
    def = this.add("min_width_top_surface", ConfigOptionType::CoFloatOrPercent);
    def.label = "One wall threshold".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "If a top surface has to be printed and it's partially covered by another layer, it won't be considered at a top layer where its width is below this value. This can be useful to not let the 'one perimeter on top' trigger on surface that should be covered only by perimeters. This value can be a mm or a % of the perimeter extrusion width.\nWarning: If enabled, artifacts can be created if you have some thin features on the next layer, like letters. Set this setting to 0 to remove these artifacts.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "inner_wall_line_width".to_string();
    def.min = 0.0;
    def.max_literal = 15.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(300.0, true)));
    // PrintConfig.cpp:1232
    def = this.add("extra_perimeters_on_overhangs", ConfigOptionType::CoBool);
    def.label = "Extra perimeters on overhangs".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Create additional perimeter paths over steep overhangs and areas where bridges cannot be anchored.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:1239
    def = this.add("overhang_reverse", ConfigOptionType::CoBool);
    def.label = "Reverse on even".to_string();
    def.full_label = "Overhang reversal".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Extrude perimeters that have a part over an overhang in the reverse direction on even layers. This alternating pattern can drastically improve steep overhangs.\n\nThis setting can also help reduce part warping due to the reduction of stresses in the part walls.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:1247
    def = this.add("overhang_reverse_internal_only", ConfigOptionType::CoBool);
    def.label = "Reverse only internal perimeters".to_string();
    def.full_label = "Reverse only internal perimeters".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Apply the reverse perimeters logic only on internal perimeters.\n\nThis setting greatly reduces part stresses as they are now distributed in alternating directions. This should reduce part warping while also maintaining external wall quality. This feature can be very useful for warp prone material, like ABS/ASA, and also for elastic filaments, like TPU and Silk PLA. It can also help reduce warping on floating regions over supports.\n\nFor this setting to be the most effective, it is recommended to set the Reverse Threshold to 0 so that all internal walls print in alternating directions on even layers irrespective of their overhang degree.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:1278
    def = this.add("overhang_reverse_threshold", ConfigOptionType::CoFloatOrPercent);
    def.label = "Reverse threshold".to_string();
    def.full_label = "Overhang reversal threshold".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Number of mm the overhang need to be for the reversal to be considered useful. Can be a % of the perimeter width.\nValue 0 enables reversal on every even layers regardless.\nWhen Detect overhang wall is not enabled, this option is ignored and reversal happens on every even layers regardless.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "line_width".to_string();
    def.min = 0.0;
    def.max_literal = 20.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(50.0, true)));
    // PrintConfig.cpp:1300
    def = this.add("slowdown_for_curled_perimeters", ConfigOptionType::CoBools);
    def.label = "Slow down for curled perimeters".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Speed".to_string();
    def.tooltip = "Enable this option to slow down printing in areas where perimeters may have curled upwards. For example, additional slowdown will be applied when printing overhangs on sharp corners like the front of the Benchy hull, reducing curling which compounds over multiple layers.\n\nIt is generally recommended to have this option switched on unless your printer cooling is powerful enough or the print speed slow enough that perimeter curling does not happen. If printing with a high external perimeter speed, this parameter may introduce slight artifacts when slowing down due to the large variance in print speeds. If you notice artifacts, ensure your pressure advance is tuned correctly.\n\nNote: When this option is enabled, overhang perimeters are treated like overhangs, meaning the overhang speed is applied even if the overhanging perimeter is part of a bridge. For example, when the perimeters are 100% overhanging, with no wall supporting them from underneath, the 100% overhang speed will be applied.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[true])));
    // PrintConfig.cpp:1389
    def = this.add("internal_bridge_speed", ConfigOptionType::CoFloatsOrPercents);
    def.label = "Internal".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Speed".to_string();
    def.tooltip = "Speed of internal bridges. If the value is expressed as a percentage, it will be calculated based on the bridge_speed. Default value is 150%.".to_string();
    def.sidetext = "mm/s or %".to_string();
    def.ratio_over = "bridge_speed".to_string();
    def.min = 1.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatsOrPercents::from_values(vec![FloatOrPercent::with(150.0, true)])));
    // PrintConfig.cpp:1442
    def = this.add("brim_ears", ConfigOptionType::CoBool);
    def.label = "Brim ears".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "Only draw brim over the sharp edges of the model.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:1449
    def = this.add("brim_ears_max_angle", ConfigOptionType::CoFloat);
    def.label = "Brim ear max angle".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "Maximum angle to let a brim ear appear.\nIf set to 0, no brim will be created.\nIf set to ~180, brim will be created on everything but straight sections.".to_string();
    def.sidetext = "°".to_string();
    def.min = 0.0;
    def.max = 180.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(125.0)));
    // PrintConfig.cpp:1461
    def = this.add("brim_ears_detection_length", ConfigOptionType::CoFloat);
    def.label = "Brim ear detection radius".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "The geometry will be decimated before detecting sharp angles. This parameter indicates the minimum length of the deviation for the decimation.\n0 to deactivate.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(1.0)));
    // PrintConfig.cpp:1538
    def = this.add("print_order", ConfigOptionType::CoEnum);
    def.label = "Intra-layer order".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Print order within a single layer.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["default", "as_obj_list"]);
    def.enum_labels = strings(&["Default", "As object list"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::PrintOrder>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::PrintOrder>::with_value(enums::PrintOrder::from_i32(0))));
    // PrintConfig.cpp:1653
    def = this.add("thick_internal_bridges", ConfigOptionType::CoBool);
    def.label = "Thick internal bridges".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "If enabled, thick internal bridges will be used. It's usually recommended to have this feature turned on. However, consider turning it off if you are using large nozzles.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:1661
    def = this.add("enable_extra_bridge_layer", ConfigOptionType::CoEnum);
    def.label = "Extra bridge layers (beta)".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "This option enables the generation of an extra bridge layer over internal and/or external bridges.\n\nExtra bridge layers help improve bridge appearance and reliability, as the solid infill is better supported. This is especially useful in fast printers, where the bridge and solid infill speeds vary greatly. The extra bridge layer results in reduced pillowing on top surfaces, as well as reduced separation of the external bridge layer from its surrounding perimeters.\n\nIt is generally recommended to set this to at least 'External bridge only', unless specific issues with the sliced model are found.\n\nOptions:\n1. Disabled - does not generate second bridge layers. This is the default and is set for compatibility purposes\n2. External bridge only - generates second bridge layers for external-facing bridges only. Please note that small bridges that are shorter or narrower than the set number of perimeters will be skipped as they would not benefit from a second bridge layer. If generated, the second bridge layer will be extruded parallel to the first bridge layer to reinforce the bridge strength\n3. Internal bridge only - generates second bridge layers for internal bridges over sparse infill only. Please note that the internal bridges count towards the top shell layer count of your model. The second internal bridge layer will be extruded as close to perpendicular to the first as possible. If multiple regions in the same island, with varying bridge angles are present, the last region of that island will be selected as the angle reference\n4. Apply to all - generates second bridge layers for both internal and external-facing bridges\n".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["disabled", "external_bridge_only", "internal_bridge_only", "apply_to_all"]);
    def.enum_labels = strings(&["Disabled", "External bridge only", "Internal bridge only", "Apply to all"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::EnableExtraBridgeLayer>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::EnableExtraBridgeLayer>::with_value(enums::EnableExtraBridgeLayer::from_i32(0))));
    // PrintConfig.cpp:1692
    def = this.add("dont_filter_internal_bridges", ConfigOptionType::CoEnum);
    def.label = "Filter out small internal bridges".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "This option can help reduce pillowing on top surfaces in heavily slanted or curved models.\nBy default, small internal bridges are filtered out and the internal solid infill is printed directly over the sparse infill. This works well in most cases, speeding up printing without too much compromise on top surface quality.\nHowever, in heavily slanted or curved models, especially where too low a sparse infill density is used, this may result in curling of the unsupported solid infill, causing pillowing.\nEnabling limited filtering or no filtering will print internal bridge layer over slightly unsupported internal solid infill. The options below control the sensitivity of the filtering, i.e. they control where internal bridges are created:\n1. Filter - enables this option. This is the default behavior and works well in most cases\n2. Limited filtering - creates internal bridges on heavily slanted surfaces while avoiding unnecessary bridges. This works well for most difficult models\n3. No filtering - creates internal bridges on every potential internal overhang. This option is useful for heavily slanted top surface models; however, in most cases, it creates too many unnecessary bridges".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["disabled", "limited", "nofilter"]);
    def.enum_labels = strings(&["Filter", "Limited filtering", "No filtering"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::InternalBridgeFilter>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::InternalBridgeFilter>::with_value(enums::InternalBridgeFilter::from_i32(0))));
    // PrintConfig.cpp:1890
    def = this.add("wall_direction", ConfigOptionType::CoEnum);
    def.label = "Wall loop direction".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "The direction which the wall loops are extruded when looking down from the top.\n\nBy default all walls are extruded in counter-clockwise, unless Reverse on even is enabled. Set this to any option other than Auto will force the wall direction regardless of the Reverse on even.\n\nThis option will be disabled if spiral vase mode is enabled.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["auto", "ccw", "cw"]);
    def.enum_labels = strings(&["Auto", "Counter clockwise", "Clockwise"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::WallDirection>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::WallDirection>::with_value(enums::WallDirection::from_i32(0))));
    // PrintConfig.cpp:1939
    def = this.add("extruder_clearance_radius", ConfigOptionType::CoFloat);
    def.label = "Radius".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Clearance radius around extruder. Used for collision avoidance in by-object printing.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(40.0)));
    // PrintConfig.cpp:1955
    def = this.add("bed_mesh_min", ConfigOptionType::CoPoint);
    def.label = "Bed mesh min".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This option sets the min point for the allowed bed mesh area. Due to the probe's XY offset, most printers are unable to probe the entire bed. To ensure the probe point does not go outside the bed area, the minimum and maximum points of the bed mesh should be set appropriately. Snapmaker Orca ensures that adaptive_bed_mesh_min/adaptive_bed_mesh_max values do not exceed these min/max points. This information can usually be obtained from your printer manufacturer. The default setting is (-99999, -99999), which means there are no limits, thus allowing probing across the entire bed.".to_string();
    def.sidetext = "mm".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPoint::with_value(Vec2d::new(-99999.0, -99999.0))));
    // PrintConfig.cpp:1967
    def = this.add("bed_mesh_max", ConfigOptionType::CoPoint);
    def.label = "Bed mesh max".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This option sets the max point for the allowed bed mesh area. Due to the probe's XY offset, most printers are unable to probe the entire bed. To ensure the probe point does not go outside the bed area, the minimum and maximum points of the bed mesh should be set appropriately. Snapmaker_Orca ensures that adaptive_bed_mesh_min/adaptive_bed_mesh_max values do not exceed these min/max points. This information can usually be obtained from your printer manufacturer. The default setting is (99999, 99999), which means there are no limits, thus allowing probing across the entire bed.".to_string();
    def.sidetext = "mm".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPoint::with_value(Vec2d::new(99999.0, 99999.0))));
    // PrintConfig.cpp:1979
    def = this.add("bed_mesh_probe_distance", ConfigOptionType::CoPoint);
    def.label = "Probe point distance".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This option sets the preferred distance between probe points (grid size) for the X and Y directions, with the default being 50mm for both X and Y.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPoint::with_value(Vec2d::new(50.0, 50.0))));
    // PrintConfig.cpp:1988
    def = this.add("adaptive_bed_mesh_margin", ConfigOptionType::CoFloat);
    def.label = "Mesh margin".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This option determines the additional distance by which the adaptive bed mesh area should be expanded in the XY directions.".to_string();
    def.sidetext = "mm".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:2049
    def = this.add("adaptive_pressure_advance", ConfigOptionType::CoBools);
    def.label = "Enable adaptive pressure advance (beta)".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "With increasing print speeds (and hence increasing volumetric flow through the nozzle) and increasing accelerations, it has been observed that the effective PA value typically decreases. This means that a single PA value is not always 100% optimal for all features and a compromise value is usually used that does not cause too much bulging on features with lower flow speed and accelerations while also not causing gaps on faster features.\n\nThis feature aims to address this limitation by modeling the response of your printer's extrusion system depending on the volumetric flow speed and acceleration it is printing at. Internally, it generates a fitted model that can extrapolate the needed pressure advance for any given volumetric flow speed and acceleration, which is then emitted to the printer depending on the current print conditions.\n\nWhen enabled, the pressure advance value above is overridden. However, a reasonable default value above is strongly recommended to act as a fallback and for when tool changing.\n\n".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[false])));
    // PrintConfig.cpp:2065
    def = this.add("adaptive_pressure_advance_model", ConfigOptionType::CoStrings);
    def.label = "Adaptive pressure advance measurements (beta)".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Add sets of pressure advance (PA) values, the volumetric flow speeds and accelerations they were measured at, separated by a comma. One set of values per line. For example\n0.04,3.96,3000\n0.033,3.96,10000\n0.029,7.91,3000\n0.026,7.91,10000\n\nHow to calibrate:\n1. Run the pressure advance test for at least 3 speeds per acceleration value. It is recommended that the test is run for at least the speed of the external perimeters, the speed of the internal perimeters and the fastest feature print speed in your profile (usually its the sparse or solid infill). Then run them for the same speeds for the slowest and fastest print accelerations, and no faster than the recommended maximum acceleration as given by the Klipper input shaper\n2. Take note of the optimal PA value for each volumetric flow speed and acceleration. You can find the flow number by selecting flow from the color scheme drop down and move the horizontal slider over the PA pattern lines. The number should be visible at the bottom of the page. The ideal PA value should be decreasing the higher the volumetric flow is. If it is not, confirm that your extruder is functioning correctly. The slower and with less acceleration you print, the larger the range of acceptable PA values. If no difference is visible, use the PA value from the faster test\n3. Enter the triplets of PA values, Flow and Accelerations in the text box here and save your filament profile".to_string();
    def.multiline = true;
    def.full_width = true;
    def.height = 15;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionStrings::from_values(vec!["0,0,0\n0,0,0".to_string()])));
    // PrintConfig.cpp:2090
    def = this.add("adaptive_pressure_advance_overhangs", ConfigOptionType::CoBools);
    def.label = "Enable adaptive pressure advance for overhangs (beta)".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable adaptive PA for overhangs as well as when flow changes within the same feature. This is an experimental option, as if the PA profile is not set accurately, it will cause uniformity issues on the external surfaces before and after overhangs.\n".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[false])));
    // PrintConfig.cpp:2097
    def = this.add("adaptive_pressure_advance_bridges", ConfigOptionType::CoFloats);
    def.label = "Pressure advance for bridges".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Pressure advance value for bridges. Set to 0 to disable.\n\nA lower PA value when printing bridges helps reduce the appearance of slight under extrusion immediately after bridges. This is caused by the pressure drop in the nozzle when printing in the air and a lower PA helps counteract this.".to_string();
    def.max = 2.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PrintConfig.cpp:2124
    def = this.add("dont_slow_down_outer_wall", ConfigOptionType::CoBools);
    def.label = "Don't slow down outer walls".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "If enabled, this setting will ensure external perimeters are not slowed down to meet the minimum layer time. This is particularly helpful in the below scenarios:\n1. To avoid changes in shine when printing glossy filaments\n2. To avoid changes in external wall speed which may create slight wall artifacts that appear like Z banding\n3. To avoid printing at speeds which cause VFAs (fine artifacts) on the external walls".to_string();
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[false])));
    // PrintConfig.cpp:2158
    def = this.add("filament_multi_colors", ConfigOptionType::CoStrings);
    def.label = "Filament multi colors".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Serialized filament color sequence. Multiple colors are separated by '|'.".to_string();
    def.cli = "~~~noCLI".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionStrings::from_values(vec!["".to_string()])));
    // PrintConfig.cpp:2165
    def = this.add("filament_colour_mode", ConfigOptionType::CoInts);
    def.label = "Filament color display mode".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Filament color display mode: 0 for split colors, 1 for vertical gradient.".to_string();
    def.cli = "~~~noCLI".to_string();
    def.min = 0.0;
    def.max = 1.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![0])));
    // PrintConfig.cpp:2174
    def = this.add("thumb0", ConfigOptionType::CoStrings);
    def.label = "small thumb".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "first small thumb".to_string();
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp:2180
    def = this.add("thumb1", ConfigOptionType::CoStrings);
    def.label = "big thumb".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "first big thumb".to_string();
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp:2233
    def = this.add("machine_tool_change_time", ConfigOptionType::CoFloat);
    def.label = "Tool change time".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Time taken to switch tools. It's usually applicable for tool changers or multi-tool machines. For single-extruder multi-material machines, it's typically 0. For statistics only.".to_string();
    def.sidetext = "s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:2242
    def = this.add("tool_change_temprature_wait", ConfigOptionType::CoBool);
    def.label = "Wait for the temperature when changing tools".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "It will use the M109 instead of M104 T[target] after changing tools if this is set to true".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:2282
    def = this.add("pellet_flow_coefficient", ConfigOptionType::CoFloats);
    def.label = "Pellet flow coefficient".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Pellet flow coefficient is empirically derived and allows for volume calculation for pellet printers.\n\nInternally it is converted to filament_diameter. All other volume calculations remain the same.\n\nfilament_diameter = sqrt( (4 * pellet_flow_coefficient) / PI )".to_string();
    def.min = 0.0;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.4157])));
    // PrintConfig.cpp:2301
    def = this.add("filament_shrinkage_compensation_z", ConfigOptionType::CoPercents);
    def.label = "Shrinkage (Z)".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enter the shrinkage percentage that the filament will get after cooling (94% if you measure 94mm instead of 100mm). The part will be scaled in Z to compensate.".to_string();
    def.sidetext = "%".to_string();
    def.min = 10.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPercents::from_values(vec![100.0])));
    // PrintConfig.cpp:2312
    def = this.add("filament_loading_speed", ConfigOptionType::CoFloats);
    def.label = "Loading speed".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Speed used for loading the filament on the wipe tower.".to_string();
    def.sidetext = "mm/s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![28.0])));
    // PrintConfig.cpp:2320
    def = this.add("filament_loading_speed_start", ConfigOptionType::CoFloats);
    def.label = "Loading speed at the start".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Speed used at the very beginning of loading phase.".to_string();
    def.sidetext = "mm/s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![3.0])));
    // PrintConfig.cpp:2328
    def = this.add("filament_unloading_speed", ConfigOptionType::CoFloats);
    def.label = "Unloading speed".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Speed used for unloading the filament on the wipe tower (does not affect initial part of unloading just after ramming).".to_string();
    def.sidetext = "mm/s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![90.0])));
    // PrintConfig.cpp:2337
    def = this.add("filament_unloading_speed_start", ConfigOptionType::CoFloats);
    def.label = "Unloading speed at the start".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Speed used for unloading the tip of the filament immediately after ramming.".to_string();
    def.sidetext = "mm/s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![100.0])));
    // PrintConfig.cpp:2345
    def = this.add("filament_toolchange_delay", ConfigOptionType::CoFloats);
    def.label = "Delay after unloading".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Time to wait after the filament is unloaded. May help to get reliable tool changes with flexible materials that may need more time to shrink to original dimensions.".to_string();
    def.sidetext = "s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PrintConfig.cpp:2355
    def = this.add("filament_cooling_moves", ConfigOptionType::CoInts);
    def.label = "Number of cooling moves".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Filament is cooled by being moved back and forth in the cooling tubes. Specify desired number of these moves.".to_string();
    def.max = 20.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![4])));
    // PrintConfig.cpp:2364
    def = this.add("filament_stamping_loading_speed", ConfigOptionType::CoFloats);
    def.label = "Stamping loading speed".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Speed used for stamping.".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PrintConfig.cpp:2371
    def = this.add("filament_stamping_distance", ConfigOptionType::CoFloats);
    def.label = "Stamping distance measured from the center of the cooling tube".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "If set to non-zero value, filament is moved toward the nozzle between the individual cooling moves (\"stamping\"). This option configures how long this movement should be before the filament is retracted again.".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PrintConfig.cpp:2403
    def = this.add("filament_cooling_initial_speed", ConfigOptionType::CoFloats);
    def.label = "Speed of the first cooling move".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Cooling moves are gradually accelerating beginning at this speed.".to_string();
    def.sidetext = "mm/s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![2.2])));
    // PrintConfig.cpp:2422
    def = this.add("filament_cooling_final_speed", ConfigOptionType::CoFloats);
    def.label = "Speed of the last cooling move".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Cooling moves are gradually accelerating towards this speed.".to_string();
    def.sidetext = "mm/s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![3.4])));
    // PrintConfig.cpp:2430
    def = this.add("filament_ramming_parameters", ConfigOptionType::CoStrings);
    def.label = "Ramming parameters".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This string is edited by RammingDialog and contains ramming specific parameters.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionStrings::from_values(vec!["120 100 6.6 6.8 7.2 7.6 7.9 8.2 8.7 9.4 9.9 10.0| 0.05 6.6 0.45 6.8 0.95 7.8 1.45 8.3 1.95 9.7 2.45 10 2.95 7.6 3.45 7.6 3.95 7.6 4.45 7.6 4.95 7.6".to_string()])));
    // PrintConfig.cpp:2437
    def = this.add("filament_multitool_ramming", ConfigOptionType::CoBools);
    def.label = "Enable ramming for multi-tool setups".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Perform ramming when using multi-tool printer (i.e. when the 'Single Extruder Multimaterial' in Printer Settings is unchecked). When checked, a small amount of filament is rapidly extruded on the wipe tower just before the tool change. This option is only used when the wipe tower is enabled.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[false])));
    // PrintConfig.cpp:2445
    def = this.add("filament_multitool_ramming_volume", ConfigOptionType::CoFloats);
    def.label = "Multi-tool ramming volume".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "The volume to be rammed before the tool change.".to_string();
    def.sidetext = "mm³".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![10.0])));
    // PrintConfig.cpp:2453
    def = this.add("filament_multitool_ramming_flow", ConfigOptionType::CoFloats);
    def.label = "Multi-tool ramming flow".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Flow used for ramming the filament before the tool change.".to_string();
    def.sidetext = "mm³/s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![10.0])));
    // PrintConfig.cpp:2529
    def = this.add("filament_is_high_temperature", ConfigOptionType::CoBools);
    def.label = "Is high-temperature filament".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Indicates whether this is a high-temperature filament that requires elevated printing temperatures.".to_string();
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[false])));
    // PrintConfig.cpp:2578
    def = this.add("solid_infill_direction", ConfigOptionType::CoFloat);
    def.label = "Solid infill direction".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Angle for solid infill pattern, which controls the start or main direction of line.".to_string();
    def.sidetext = "°".to_string();
    def.min = 0.0;
    def.max = 360.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(45.0)));
    // PrintConfig.cpp:2598
    def = this.add("align_infill_direction_to_model", ConfigOptionType::CoBool);
    def.label = "Align infill direction to model".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Aligns infill and surface fill directions to follow the model's orientation on the build plate. When enabled, fill directions rotate with the model to maintain optimal strength characteristics.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:2605
    def = this.add("extra_solid_infills", ConfigOptionType::CoString);
    def.label = "Insert solid layers".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Insert solid infill at specific layers. Use N to insert every Nth layer, N#K to insert K consecutive solid layers every N layers (K is optional, e.g. '5#' equals '5#1'), or a comma-separated list (e.g. 1,7,9) to insert at explicit layers. Layers are 1-based.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp:2680
    def = this.add("lateral_lattice_angle_1", ConfigOptionType::CoFloat);
    def.label = "Lateral lattice angle 1".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "The angle of the first set of Lateral lattice elements in the Z direction. Zero is vertical.".to_string();
    def.sidetext = "°".to_string();
    def.min = -75.0;
    def.max = 75.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(-45.0)));
    // PrintConfig.cpp:2690
    def = this.add("lateral_lattice_angle_2", ConfigOptionType::CoFloat);
    def.label = "Lateral lattice angle 2".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "The angle of the second set of Lateral lattice elements in the Z direction. Zero is vertical.".to_string();
    def.sidetext = "°".to_string();
    def.min = -75.0;
    def.max = 75.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(45.0)));
    // PrintConfig.cpp:2700
    def = this.add("infill_overhang_angle", ConfigOptionType::CoFloat);
    def.label = "Infill overhang angle".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "The angle of the infill angled lines. 60° will result in a pure honeycomb.".to_string();
    def.sidetext = "°".to_string();
    def.min = 15.0;
    def.max = 75.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(60.0)));
    // PrintConfig.cpp:2710
    def = this.add("infill_anchor", ConfigOptionType::CoFloatOrPercent);
    def.gui_type = GUIType::FEnumOpen;
    def.label = "Sparse infill anchor length".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Connect an infill line to an internal perimeter with a short segment of an additional perimeter. If expressed as percentage (example: 15%) it is calculated over infill extrusion width. Snapmaker Orca tries to connect two close infill lines to a short perimeter segment. If no such perimeter segment shorter than infill_anchor_max is found, the infill line is connected to a perimeter segment at just one side and the length of the perimeter segment taken is limited to this parameter, but no longer than anchor_length_max.\nSet this parameter to zero to disable anchoring perimeters connected to a single infill line.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "sparse_infill_line_width".to_string();
    def.max_literal = 1000.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["0", "1", "2", "5", "10", "1000"]);
    def.enum_labels = strings(&["0 (no open anchors)", "1 mm", "2 mm", "5 mm", "10 mm", "1000 (unlimited)"]);
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(400.0, true)));
    // PrintConfig.cpp:2738
    def = this.add("infill_anchor_max", ConfigOptionType::CoFloatOrPercent);
    def.gui_type = GUIType::FEnumOpen;
    def.label = "Maximum length of the infill anchor".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Connect an infill line to an internal perimeter with a short segment of an additional perimeter. If expressed as percentage (example: 15%) it is calculated over infill extrusion width. Snapmaker Orca tries to connect two close infill lines to a short perimeter segment. If no such perimeter segment shorter than this parameter is found, the infill line is connected to a perimeter segment at just one side and the length of the perimeter segment taken is limited to infill_anchor, but no longer than this parameter.\nIf set to 0, the old algorithm for infill connection will be used, it should create the same result as with 1000 & 0.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "sparse_infill_line_width".to_string();
    def.max_literal = 1000.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["0", "1", "2", "5", "10", "1000"]);
    def.enum_labels = strings(&["0 (Simple connect)", "1 mm", "2 mm", "5 mm", "10 mm", "1000 (unlimited)"]);
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(20.0, false)));
    // PrintConfig.cpp:2814
    def = this.add("bridge_acceleration", ConfigOptionType::CoFloatsOrPercents);
    def.label = "Bridge".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Acceleration of bridges. If the value is expressed as a percentage (e.g. 50%), it will be calculated based on the outer wall acceleration.".to_string();
    def.sidetext = "mm/s² or %".to_string();
    def.ratio_over = "outer_wall_acceleration".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatsOrPercents::from_values(vec![FloatOrPercent::with(50.0, true)])));
    // PrintConfig.cpp:2832
    def = this.add("internal_solid_infill_acceleration", ConfigOptionType::CoFloatsOrPercents);
    def.label = "Internal solid infill".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Acceleration of internal solid infill. If the value is expressed as a percentage (e.g. 100%), it will be calculated based on the default acceleration.".to_string();
    def.sidetext = "mm/s² or %".to_string();
    def.ratio_over = "default_acceleration".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatsOrPercents::from_values(vec![FloatOrPercent::with(100.0, true)])));
    // PrintConfig.cpp:2849
    def = this.add("first_layer_travel_acceleration", ConfigOptionType::CoFloatOrPercent);
    def.label = "First layer travel".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Acceleration of travel moves on the first layer. If expressed as a percentage it will be calculated based on the travel acceleration. A value of 0 means the printer will use its firmware default.".to_string();
    def.sidetext = "mm/s² or %".to_string();
    def.ratio_over = "travel_acceleration".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(100.0, true)));
    // PrintConfig.cpp:2881
    def = this.add("default_junction_deviation", ConfigOptionType::CoFloats);
    def.label = "Junction Deviation".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Marlin Firmware Junction Deviation (replaces the traditional XY Jerk setting).".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PrintConfig.cpp:2937
    def = this.add("first_layer_travel_jerk", ConfigOptionType::CoFloatOrPercent);
    def.label = "First layer travel".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Jerk of travel moves on the first layer. If expressed as a percentage it will be calculated based on the travel jerk. A value of 0 means the printer will use its firmware default.".to_string();
    def.sidetext = "mm/s or %".to_string();
    def.ratio_over = "travel_jerk".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(100.0, true)));
    // PrintConfig.cpp:2991
    def = this.add("initial_layer_travel_speed", ConfigOptionType::CoFloatsOrPercents);
    def.label = "Initial layer travel speed".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Speed".to_string();
    def.tooltip = "Travel speed of initial layer.".to_string();
    def.sidetext = "mm/s or %".to_string();
    def.ratio_over = "travel_speed".to_string();
    def.min = 1.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatsOrPercents::from_values(vec![FloatOrPercent::with(100.0, true)])));
    // PrintConfig.cpp:3001
    def = this.add("slow_down_layers", ConfigOptionType::CoInts);
    def.label = "Number of slow layers".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Speed".to_string();
    def.tooltip = "The first few layers are printed slower than normal. The speed is gradually increased in a linear fashion over the specified number of layers.".to_string();
    def.sidetext = "layers".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![0])));
    // PrintConfig.cpp:3032
    def = this.add("support_material_interface_fan_speed", ConfigOptionType::CoInts);
    def.label = "Support interface fan speed".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This part cooling fan speed is applied when printing support interfaces. Setting this parameter to a higher than regular speed reduces the layer binding strength between supports and the supported part, making them easier to separate.\nSet to -1 to disable it.\nThis setting is overridden by disable_fan_first_layers.".to_string();
    def.sidetext = "%".to_string();
    def.min = -1.0;
    def.max = 100.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![-1])));
    // PrintConfig.cpp:3045
    def = this.add("internal_bridge_fan_speed", ConfigOptionType::CoInts);
    def.label = "Internal bridges fan speed".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "The part cooling fan speed used for all internal bridges. Set to -1 to use the overhang fan speed settings instead.\n\nReducing the internal bridges fan speed, compared to your regular fan speed, can help reduce part warping due to excessive cooling applied over a large surface for a prolonged period of time.".to_string();
    def.sidetext = "%".to_string();
    def.min = -1.0;
    def.max = 100.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![-1])));
    // PrintConfig.cpp:3245
    def = this.add("nozzle_type", ConfigOptionType::CoEnum);
    def.label = "Nozzle type".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "The metallic material of nozzle. This determines the abrasive resistance of nozzle, and what kind of filament can be printed.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["undefine", "hardened_steel", "stainless_steel", "brass"]);
    def.enum_labels = strings(&["Undefine", "Hardened steel", "Stainless steel", "Brass"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::NozzleType>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::NozzleType>::with_value(enums::NozzleType::from_i32(0))));
    // PrintConfig.cpp:3262
    def = this.add("nozzle_hrc", ConfigOptionType::CoInt);
    def.label = "Nozzle HRC".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "The nozzle's hardness. Zero means no checking for nozzle's hardness during slicing.".to_string();
    def.sidetext = "HRC".to_string();
    def.min = 0.0;
    def.max = 500.0;
    def.mode = ConfigOptionMode::ComDevelop;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(0)));
    // PrintConfig.cpp:3300
    def = this.add("fan_speedup_time", ConfigOptionType::CoFloat);
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Start the fan this number of seconds earlier than its target start time (you can use fractional seconds). It assumes infinite acceleration for this time estimation, and will only take into account G1 and G0 moves (arc fitting is unsupported).\nIt won't move fan commands from custom G-code (they act as a sort of 'barrier').\nIt won't move fan commands into the start G-code if the 'only custom start G-code' is activated.\nUse 0 to deactivate.".to_string();
    def.sidetext = "s".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:3313
    def = this.add("fan_speedup_overhangs", ConfigOptionType::CoBool);
    def.label = "Only overhangs".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Will only take into account the delay for the cooling of overhangs.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:3319
    def = this.add("fan_kickstart", ConfigOptionType::CoFloat);
    def.label = "Fan kick-start time".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Emit a max fan speed command for this amount of seconds before reducing to target speed to kick-start the cooling fan.\nThis is useful for fans where a low PWM/power may be insufficient to get the fan started spinning from a stop, or to get the fan up to speed faster.\nSet to 0 to deactivate.".to_string();
    def.sidetext = "s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:3331
    def = this.add("time_cost", ConfigOptionType::CoFloat);
    def.label = "Time cost".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "The printer cost per hour.".to_string();
    def.sidetext = "money/h".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:3386
    def = this.add("pellet_modded_printer", ConfigOptionType::CoBool);
    def.label = "Pellet Modded Printer".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable this option if your printer uses pellets instead of filaments.".to_string();
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:3392
    def = this.add("support_multi_bed_types", ConfigOptionType::CoBool);
    def.label = "Support multi bed types".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable this option if you want to use multiple bed types.".to_string();
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:3398
    def = this.add("gcode_label_objects", ConfigOptionType::CoBool);
    def.label = "Label objects".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable this to add comments into the G-code labeling print moves with what object they belong to, which is useful for the Octoprint CancelObject plugin. This settings is NOT compatible with Single Extruder Multi Material setup and Wipe into Object / Wipe into Infill.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:3412
    def = this.add("gcode_comments", ConfigOptionType::CoBool);
    def.label = "Verbose G-code".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable this to get a commented G-code file, with each line explained by a descriptive text. If you print from SD card, the additional weight of the file could make your firmware slow down.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:3440
    def = this.add("sparse_infill_rotate_template", ConfigOptionType::CoString);
    def.label = "Sparse infill rotation template".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Rotate the sparse infill direction per layer using a template of angles. Enter comma-separated degrees (e.g., '0,30,60,90'). Angles are applied in order by layer and repeat when the list ends. Advanced syntax is supported: '+5' rotates +5° every layer; '+5#5' rotates +5° every 5 layers. See the Wiki for details. When a template is set, the standard infill direction setting is ignored. Note: some infill patterns (e.g., Gyroid) control rotation themselves; use with care.".to_string();
    def.sidetext = "°".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp:3454
    def = this.add("solid_infill_rotate_template", ConfigOptionType::CoString);
    def.label = "Solid infill rotation template".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "This parameter adds a rotation of solid infill direction to each layer according to the specified template. The template is a comma-separated list of angles in degrees, e.g. '0,90'. The first angle is applied to the first layer, the second angle to the second layer, and so on. If there are more layers than angles, the angles will be repeated. Note that not all solid infill patterns support rotation.".to_string();
    def.sidetext = "°".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp:3540
    def = this.add("infill_combination_max_layer_height", ConfigOptionType::CoFloatOrPercent);
    def.label = "Infill combination - Max layer height".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Maximum layer height for the combined sparse infill.\n\nSet it to 0 or 100% to use the nozzle diameter (for maximum reduction in print time) or a value of ~80% to maximize sparse infill strength.\n\nThe number of layers over which infill is combined is derived by dividing this value with the layer height and rounded down to the nearest decimal.\n\nUse either absolute mm values (eg. 0.32mm for a 0.4mm nozzle) or % values (eg 80%). This value must not be larger than the nozzle diameter.".to_string();
    def.sidetext = "mm or %".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(100.0, true)));
    // PrintConfig.cpp:3587
    def = this.add("top_bottom_infill_wall_overlap", ConfigOptionType::CoPercent);
    def.label = "Top/Bottom solid infill/wall overlap".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Top solid infill area is enlarged slightly to overlap with wall for better bonding and to minimize the appearance of pinholes where the top infill meets the walls. A value of 25-30% is a good starting point, minimizing the appearance of pinholes. The percentage value is relative to line width of sparse infill.".to_string();
    def.sidetext = "%".to_string();
    def.ratio_over = "inner_wall_line_width".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPercent::with_value(25.0)));
    // PrintConfig.cpp:3600
    def = this.add("external_infill_margin", ConfigOptionType::CoFloatOrPercent);
    def.label = "Anchor solid infill by X mm".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "This parameter grows the top/bottom/solid layers by the specified mm to anchor them into the sparse infill and support the perimeters above. Can be a %% of the width of the perimeters.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "line_width".to_string();
    def.min = 0.0;
    def.max_literal = 50.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(0.0, false)));
    // PrintConfig.cpp:3715
    def = this.add("calib_flowrate_topinfill_special_order", ConfigOptionType::CoBool);
    def.printer_technology = PrinterTechnology::PtFFF;
    def.mode = ConfigOptionMode::ComDevelop;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:3789
    def = this.add("ironing_angle", ConfigOptionType::CoFloat);
    def.label = "Ironing angle".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "The angle ironing is done at. A negative number disables this function and uses the default method.".to_string();
    def.sidetext = "°".to_string();
    def.min = -1.0;
    def.max = 359.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(-1.0)));
    // PrintConfig.cpp:3822
    def = this.add("emit_machine_limits_to_gcode", ConfigOptionType::CoBool);
    def.label = "Emit limits to G-code".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Machine limits".to_string();
    def.tooltip = "If enabled, the machine limits will be emitted to G-code file.\nThis option will be ignored if the G-code flavor is set to Klipper.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:3848
    def = this.add("small_area_infill_flow_compensation", ConfigOptionType::CoBool);
    def.label = "Small area flow compensation (beta)".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable flow compensation for small infill areas.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:3854
    def = this.add("small_area_infill_flow_compensation_model", ConfigOptionType::CoStrings);
    def.gui_flags = "serialized".to_string();
    def.label = "Flow Compensation Model".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Flow Compensation Model, used to adjust the flow for small infill areas. The model is expressed as a comma separated pair of values for extrusion length and flow correction factor. Each pair is on a separate line, followed by a semicolon, in the following format: \"1.234, 5.678;\"".to_string();
    def.multiline = true;
    def.full_width = true;
    def.height = 15;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionStrings::from_values(vec!["0,0".to_string(), "\n0.2,0.4444".to_string(), "\n0.4,0.6145".to_string(), "\n0.6,0.7059".to_string(), "\n0.8,0.7619".to_string(), "\n1.5,0.8571".to_string(), "\n2,0.8889".to_string(), "\n3,0.9231".to_string(), "\n5,0.9520".to_string(), "\n10,1".to_string()])));
    // PrintConfig.cpp:3945
    def = this.add("machine_max_junction_deviation", ConfigOptionType::CoFloats);
    def.full_label = "Maximum Junction Deviation".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Machine limits".to_string();
    def.tooltip = "Maximum junction deviation (M205 J, only apply if JD > 0 for Marlin Firmware)".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0, 0.0])));
    // PrintConfig.cpp:4011
    def = this.add("resonance_avoidance", ConfigOptionType::CoBool);
    def.label = "Resonance avoidance".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "By reducing the speed of the outer wall to avoid the resonance zone of the printer, ringing on the surface of the model are avoided.\nPlease turn this option off when testing ringing.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:4019
    def = this.add("min_resonance_avoidance_speed", ConfigOptionType::CoFloat);
    def.label = "Min".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Minimum speed of resonance avoidance.".to_string();
    def.sidetext = "mm/s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(70.0)));
    // PrintConfig.cpp:4027
    def = this.add("max_resonance_avoidance_speed", ConfigOptionType::CoFloat);
    def.label = "Max".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Maximum speed of resonance avoidance.".to_string();
    def.sidetext = "mm/s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(120.0)));
    // PrintConfig.cpp:4054
    def = this.add("max_volumetric_extrusion_rate_slope", ConfigOptionType::CoFloats);
    def.label = "Extrusion rate smoothing".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This parameter smooths out sudden extrusion rate changes that happen when the printer transitions from printing a high flow (high speed/larger width) extrusion to a lower flow (lower speed/smaller width) extrusion and vice versa.\n\nIt defines the maximum rate by which the extruded volumetric flow in mm³/s can change over time. Higher values mean higher extrusion rate changes are allowed, resulting in faster speed transitions.\n\nA value of 0 disables the feature.\n\nFor a high speed, high flow direct drive printer (like the Bambu lab or Voron) this value is usually not needed. However it can provide some marginal benefit in certain cases where feature speeds vary greatly. For example, when there are aggressive slowdowns due to overhangs. In these cases a high value of around 300-350 mm³/s² is recommended as this allows for just enough smoothing to assist pressure advance achieve a smoother flow transition.\n\nFor slower printers without pressure advance, the value should be set much lower. A value of 10-15 mm³/s² is a good starting point for direct drive extruders and 5-10 mm³/s² for Bowden style.\n\nThis feature is known as Pressure Equalizer in Prusa slicer.\n\nNote: this parameter disables arc fitting.".to_string();
    def.sidetext = "mm³/s²".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PrintConfig.cpp:4075
    def = this.add("max_volumetric_extrusion_rate_slope_segment_length", ConfigOptionType::CoFloats);
    def.label = "Smoothing segment length".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "A lower value results in smoother extrusion rate transitions. However, this results in a significantly larger G-code file and more instructions for the printer to process.\n\nDefault value of 3 works well for most cases. If your printer is stuttering, increase this value to reduce the number of adjustments made.\n\nAllowed values: 0.5-5".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.max = 5.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![3.0])));
    // PrintConfig.cpp:4087
    def = this.add("extrusion_rate_smoothing_external_perimeter_only", ConfigOptionType::CoBools);
    def.label = "Apply only on external features".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Applies extrusion rate smoothing only on external perimeters and overhangs. This can help reduce artefacts due to sharp speed transitions on externally visible overhangs without impacting the print speed of features that will not be visible to the user.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[false])));
    // PrintConfig.cpp:4140
    def = this.add("notes", ConfigOptionType::CoString);
    def.label = "Configuration notes".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "You can put here your personal notes. This text will be added to the G-code header comments.".to_string();
    def.multiline = true;
    def.full_width = true;
    def.height = 13;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp:4198
    def = this.add("filament_volume_type", ConfigOptionType::CoEnums);
    def.label = "Filament volume type".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Flow type of each filament (one entry per filament, e.g. standard / high_flow). The GUI writes its filament-to-flow-type mapping here; flow-variant array options are read at the index the filament's flow type resolves to in the corresponding *_flow_support list.".to_string();
    def.cli = "~~~noCLI".to_string();
    def.mode = ConfigOptionMode::ComDevelop;
    def.enum_values = strings(&["standard", "high_flow"]);
    def.enum_labels = strings(&["Standard", "High flow"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::FilamentVolumeType>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnumsGeneric::from_values(vec![0])));
    // PrintConfig.cpp, a generated key
    def = this.add("project_schema_version", ConfigOptionType::CoInt);
    def.label = "Project schema version".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Version of the project configuration schema stored in the 3MF project.".to_string();
    def.cli = "~~~noCLI".to_string();
    def.min = 1.0;
    def.mode = ConfigOptionMode::ComDevelop;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(1)));
    // PrintConfig.cpp:4238
    def = this.add("filament_flow_support", ConfigOptionType::CoStrings);
    def.label = "Filament flow support".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Flow variants this filament preset provides values for. Multi-valued filament options are ordered accordingly, the first value belongs to the standard mode.".to_string();
    def.cli = "~~~noCLI".to_string();
    def.mode = ConfigOptionMode::ComDevelop;
    def.set_default_value(Box::new(ConfigOptionStrings::from_values(vec!["standard".to_string()])));
    // PrintConfig.cpp:4246
    def = this.add("process_flow_support", ConfigOptionType::CoStrings);
    def.label = "Process flow support".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Flow variants this process preset provides values for. Multi-valued process options are ordered accordingly, the first value belongs to the standard mode.".to_string();
    def.cli = "~~~noCLI".to_string();
    def.mode = ConfigOptionMode::ComDevelop;
    def.set_default_value(Box::new(ConfigOptionStrings::from_values(vec!["standard".to_string()])));
    // PrintConfig.cpp:4254
    def = this.add("printer_flow_support", ConfigOptionType::CoStrings);
    def.label = "Printer flow support".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Flow variants this printer preset provides values for. Multi-valued printer options are ordered accordingly, the first value belongs to the standard mode.".to_string();
    def.cli = "~~~noCLI".to_string();
    def.mode = ConfigOptionMode::ComDevelop;
    def.set_default_value(Box::new(ConfigOptionStrings::from_values(vec!["standard".to_string()])));
    // PrintConfig.cpp:4262
    def = this.add("filament_grouping_mode", ConfigOptionType::CoString);
    def.label = "Filament grouping mode".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Slicing mode chosen from the slice-button hover popup: standard keeps every filament on standard flow; custom uses the mapping from the custom filament grouping dialog.".to_string();
    def.cli = "~~~noCLI".to_string();
    def.mode = ConfigOptionMode::ComDevelop;
    def.set_default_value(Box::new(ConfigOptionString::with_value("standard")));
    // PrintConfig.cpp:4271
    def = this.add("filament_flow_step_size", ConfigOptionType::CoInts);
    def.label = "Filament flow step size".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Segment length (number of declared flow variants) of each filament inside the interleaved filament arrays of a composed config. Filament i owns the segment starting at the sum of the preceding step sizes. Generated when the full config is composed, not part of any preset.".to_string();
    def.cli = "~~~noCLI".to_string();
    def.mode = ConfigOptionMode::ComDevelop;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![1])));
    // PrintConfig.cpp:4282
    def = this.add("cooling_tube_retraction", ConfigOptionType::CoFloat);
    def.label = "Cooling tube position".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Distance of the center-point of the cooling tube from the extruder tip.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(91.5)));
    // PrintConfig.cpp:4290
    def = this.add("cooling_tube_length", ConfigOptionType::CoFloat);
    def.label = "Cooling tube length".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Length of the cooling tube to limit space for cooling moves inside it.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(5.0)));
    // PrintConfig.cpp:4298
    def = this.add("high_current_on_filament_swap", ConfigOptionType::CoBool);
    def.label = "High extruder current on filament swap".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "It may be beneficial to increase the extruder motor current during the filament exchange sequence to allow for rapid ramming feed rates and to overcome resistance when loading a filament with an ugly shaped tip.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:4306
    def = this.add("parking_pos_retraction", ConfigOptionType::CoFloat);
    def.label = "Filament parking position".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Distance of the extruder tip from the position where the filament is parked when unloaded. This should match the value in printer firmware.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(92.0)));
    // PrintConfig.cpp:4315
    def = this.add("extra_loading_move", ConfigOptionType::CoFloat);
    def.label = "Extra loading distance".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "When set to zero, the distance the filament is moved from parking position during load is exactly the same as it was moved back during unload. When positive, it is loaded further, if negative, the loading move is shorter than unloading.".to_string();
    def.sidetext = "mm".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(-2.0)));
    // PrintConfig.cpp:4332
    def = this.add("reduce_infill_retraction", ConfigOptionType::CoBool);
    def.label = "Reduce infill retraction".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Don't retract when the travel is in infill area absolutely. That means the oozing can't been seen. This can reduce times of retraction for complex model and save printing time, but make slicing and G-code generating slower.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:4353
    def = this.add("make_overhang_printable", ConfigOptionType::CoBool);
    def.label = "Make overhangs printable".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Modify the geometry to print overhangs without support material.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:4360
    def = this.add("make_overhang_printable_angle", ConfigOptionType::CoFloat);
    def.label = "Make overhangs printable - Maximum angle".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Maximum angle of overhangs to allow after making more steep overhangs printable.90° will not change the model at all and allow any overhang, while 0 will replace all overhangs with conical material.".to_string();
    def.sidetext = "°".to_string();
    def.min = 0.0;
    def.max = 90.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(55.0)));
    // PrintConfig.cpp:4372
    def = this.add("make_overhang_printable_hole_size", ConfigOptionType::CoFloat);
    def.label = "Make overhangs printable - Hole area".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Maximum area of a hole in the base of the model before it's filled by conical material. A value of 0 will fill all the holes in the model base.".to_string();
    def.sidetext = "mm²".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:4451
    def = this.add("mixed_color_layer_height_a", ConfigOptionType::CoFloat);
    def.label = "Dithering cadence height A".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Others".to_string();
    def.tooltip = "Layer height contribution of component A for dithering virtual filaments. Set to 0 to use normal 1-layer A / 1-layer B alternation.\n\nDetailed mixed filament setting explanations will be published once the project wiki is available.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:4462
    def = this.add("mixed_color_layer_height_b", ConfigOptionType::CoFloat);
    def.label = "Dithering cadence height B".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Others".to_string();
    def.tooltip = "Layer height contribution of component B for dithering virtual filaments. Set to 0 to use normal 1-layer A / 1-layer B alternation.\n\nDetailed mixed filament setting explanations will be published once the project wiki is available.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:4473
    def = this.add("mixed_filament_gradient_mode", ConfigOptionType::CoBool);
    def.label = "Height-weighted cadence".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Others".to_string();
    def.tooltip = "Enable height-weighted cadence for mixed filaments. Limitation: only one height-weighted mixed color should be present at a given Z plane, because independent per-color layer heights are not supported and the resulting layer height applies to the whole plane. When disabled, layer-cycle cadence is used.\n\nDetailed mixed filament setting explanations will be published once the project wiki is available.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:4484
    def = this.add("mixed_filament_height_lower_bound", ConfigOptionType::CoFloat);
    def.label = "Local-Z lower height bound".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Others".to_string();
    def.tooltip = "Lower bound used when Local-Z mixed-filament dithering chooses per-color sublayer heights.\n\nSmaller values let Local-Z use thinner sublayers for a color when needed.\n\nDetailed mixed filament setting explanations will be published once the project wiki is available.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.04)));
    // PrintConfig.cpp:4495
    def = this.add("mixed_filament_height_upper_bound", ConfigOptionType::CoFloat);
    def.label = "Local-Z upper height bound".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Others".to_string();
    def.tooltip = "Upper bound used when Local-Z mixed-filament dithering chooses per-color sublayer heights.\n\nLarger values let Local-Z use thicker sublayers for a color when needed.\n\nDetailed mixed filament setting explanations will be published once the project wiki is available.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.16)));
    // PrintConfig.cpp:4506
    def = this.add("mixed_filament_advanced_dithering", ConfigOptionType::CoBool);
    def.label = "Advanced dithering".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Others".to_string();
    def.tooltip = "Distribute mixed filament layer-cycle cadence using an advanced ordered dithering pattern instead of a simple contiguous A-then-B run. This can reduce visible striping for some hues.\n\nThis is an even more experimental mode and the perceived color may differ from normal dithering for the same filament pair and ratio.\n\nDetailed mixed filament setting explanations will be published once the project wiki is available.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:4517
    def = this.add("mixed_filament_pointillism_pixel_size", ConfigOptionType::CoFloat);
    def.label = "Pointillisme pixel size".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Others".to_string();
    def.tooltip = "Length of one pointillisme segment along an extrusion path for same-layer pointillisme mode. Set to 0 to use automatic nozzle-based sizing.\n\nWarning: Same-layer pointillisme is extremely experimental and may produce unusable results.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:4528
    def = this.add("mixed_filament_pointillism_line_gap", ConfigOptionType::CoFloat);
    def.label = "Pointillisme line gap".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Others".to_string();
    def.tooltip = "Optional non-extruded spacing between adjacent pointillisme segments. Increase carefully to improve separation and print quality.\n\nWarning: Same-layer pointillisme is extremely experimental and may produce unusable results.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:4539
    def = this.add("mixed_filament_component_bias_enabled", ConfigOptionType::CoBool);
    def.label = "Enable mixed filament bias".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Others".to_string();
    def.tooltip = "Show and apply the per-row mixed filament Bias control.\n\nWhen enabled, the selected filament in a mixed pair is recessed slightly so the other component becomes more visible.\n\nBias is ignored for grouped wall patterns, same-layer pointillisme, and Local Z dithering.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:4548
    def = this.add("mixed_filament_surface_indentation", ConfigOptionType::CoFloat);
    def.label = "Selective Expansion contraction".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Others".to_string();
    def.tooltip = "XY offset applied to mixed-filament painted regions before region assignment.\n\nPositive values contract the mixed zone inward. Negative values expand it outward.\n\nThis applies to mixed filament usage in layer cadence, height cadence, same-layer pointillisme, and local Z dithering.".to_string();
    def.sidetext = "mm".to_string();
    def.min = -2.0;
    def.max = 2.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:4560
    def = this.add("mixed_filament_region_collapse", ConfigOptionType::CoBool);
    def.label = "Collapse same-color mixed regions".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Others".to_string();
    def.tooltip = "Merge ordinary mixed-filament painted regions into a single area when they resolve to the same physical filament on a layer.\n\nThis improves continuity for adjacent same-color areas.\n\nSubdivide Mix Layer disables this behavior, and gradient mixed regions also bypass it because they use the Local-Z pipeline.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:4569
    def = this.add("mixed_filament_definitions", ConfigOptionType::CoString);
    def.gui_flags = "serialized".to_string();
    def.label = "Mixed filament custom definitions".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Serialized custom mixed filament rows.\n\nDetailed mixed filament setting explanations will be published once the project wiki is available.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp:4577
    def = this.add("dithering_z_step_size", ConfigOptionType::CoFloat);
    def.label = "Dithering Z step size".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Others".to_string();
    def.tooltip = "Layer height used in Z zones painted with dithering (mixed virtual filaments). Set to 0 to keep normal layer height in those zones.\n\nDetailed mixed filament setting explanations will be published once the project wiki is available.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:4588
    def = this.add("dithering_local_z_mode", ConfigOptionType::CoBool);
    def.label = "Subdivide Mix Layer".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Material".to_string();
    def.tooltip = "Enable \"Subdivide Mix Layer\" for mixing areas. Layer height will be subdivided for better color mixing results.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:4595
    def = this.add("dithering_local_z_whole_objects", ConfigOptionType::CoBool);
    def.label = "Full domain".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Others".to_string();
    def.tooltip = "Experimental. Apply Local-Z thinning across whole mixed-color regions instead of limiting the effect strictly to painted mixed masks.\n\nOnly available when Subdivide Mix Layer is enabled.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:4603
    def = this.add("dithering_local_z_infill", ConfigOptionType::CoBool);
    def.label = "Apply subdivision to infill".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Material".to_string();
    def.tooltip = "Experimental. When Subdivide Mix Layer is enabled, also apply the same subdivision to infill inside mixed-color areas.\n\nThis is enabled automatically with Subdivide Mix Layer. Turn it off to keep infill on the normal layer height.\n\nIt can improve internal color mixing, but may add toolchanges and affect infill behavior.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:4612
    def = this.add("dithering_local_z_direct_multicolor", ConfigOptionType::CoBool);
    def.label = "Use direct multicolor Local-Z solver".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Others".to_string();
    def.tooltip = "Experimental. For mixed rows with 3 or more physical filaments, allocate Local-Z sublayers directly across all components with carry-over error between layers instead of collapsing them into pair cadence.\n\nThis can reduce visible banding in multicolor Local-Z blends at the cost of more toolchanges. It is ignored when explicit Local-Z A/B heights are set.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:4620
    def = this.add("dithering_step_painted_zones_only", ConfigOptionType::CoBool);
    def.label = "Use step size in painted zones only".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Others".to_string();
    def.tooltip = "When enabled, dithering Z step size is applied only where mixed filament is painted. Unpainted zones keep their original layer height.\n\nDetailed mixed filament setting explanations will be published once the project wiki is available.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:4818
    def = this.add("z_hop_when_prime", ConfigOptionType::CoBools);
    def.label = "Z hop when moving to tower".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[true])));
    // PrintConfig.cpp:4823
    def = this.add("travel_slope", ConfigOptionType::CoFloats);
    def.label = "Traveling angle".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Traveling angle for Slope and Spiral Z-hop type. Setting it to 90° results in Normal Lift.".to_string();
    def.sidetext = "°".to_string();
    def.min = 1.0;
    def.max = 90.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![3.0])));
    // PrintConfig.cpp:4846
    def = this.add("retract_lift_enforce", ConfigOptionType::CoEnums);
    def.label = "On surfaces".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enforce Z-Hop behavior. This setting is impacted by the above settings (Only lift Z above/below).".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["All Surfaces", "Top Only", "Bottom Only", "Top and Bottom"]);
    def.enum_labels = strings(&["All Surfaces", "Top Only", "Bottom Only", "Top and Bottom"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::RetractLiftEnforceType>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnumsGeneric::from_values(vec![0])));
    // PrintConfig.cpp:4900
    def = this.add("bbl_calib_mark_logo", ConfigOptionType::CoBool);
    def.label = "Show auto-calibration marks".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:4906
    def = this.add("disable_m73", ConfigOptionType::CoBool);
    def.label = "Disable set remaining print time".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Disable generating of the M73: Set remaining print time in the final G-code.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:4930
    def = this.add("staggered_inner_seams", ConfigOptionType::CoBool);
    def.label = "Staggered inner seams".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This option causes the inner seams to be shifted backwards based on their depth, forming a zigzag pattern.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:4975
    def = this.add("scarf_overhang_threshold", ConfigOptionType::CoPercent);
    def.label = "Conditional overhang threshold".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "This option determines the overhang threshold for the application of scarf joint seams. If the unsupported portion of the perimeter is less than this threshold, scarf joint seams will be applied. The default threshold is set at 40% of the external wall's width. Due to performance considerations, the degree of overhang is estimated.".to_string();
    def.sidetext = "%".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPercent::with_value(40.0)));
    // PrintConfig.cpp:4987
    def = this.add("scarf_joint_speed", ConfigOptionType::CoFloatOrPercent);
    def.label = "Scarf joint speed".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "This option sets the printing speed for scarf joints. It is recommended to print scarf joints at a slow speed (less than 100 mm/s). It's also advisable to enable 'Extrusion rate smoothing' if the set speed varies significantly from the speed of the outer or inner walls. If the speed specified here is higher than the speed of the outer or inner walls, the printer will default to the slower of the two speeds. When specified as a percentage (e.g., 80%), the speed is calculated based on the respective outer or inner wall speed. The default value is set to 100%.".to_string();
    def.sidetext = "mm/s or %".to_string();
    def.min = 1.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(100.0, true)));
    // PrintConfig.cpp:5001
    def = this.add("scarf_joint_flow_ratio", ConfigOptionType::CoFloat);
    def.label = "Scarf joint flow ratio".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This factor affects the amount of material for scarf joints.".to_string();
    def.max = 2.0;
    def.mode = ConfigOptionMode::ComDevelop;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(1.0)));
    // PrintConfig.cpp:5045
    def = this.add("role_based_wipe_speed", ConfigOptionType::CoBool);
    def.label = "Role base wipe speed".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "The wipe speed is determined by the speed of the current extrusion role. e.g. if a wipe action is executed immediately following an outer wall extrusion, the speed of the outer wall extrusion will be utilized for the wipe action.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:5052
    def = this.add("wipe_on_loops", ConfigOptionType::CoBool);
    def.label = "Wipe on loops".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "To minimize the visibility of the seam in a closed loop extrusion, a small inward movement is executed before the extruder leaves the loop.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:5058
    def = this.add("wipe_before_external_loop", ConfigOptionType::CoBool);
    def.label = "Wipe before external loop".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "To minimize visibility of potential overextrusion at the start of an external perimeter when printing with Outer/Inner or Inner/Outer/Inner wall print order, the de-retraction is performed slightly on the inside from the start of the external perimeter. That way any potential over extrusion is hidden from the outside surface.\n\nThis is useful when printing with Outer/Inner or Inner/Outer/Inner wall print order as in these modes it is more likely an external perimeter is printed immediately after a de-retraction move.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:5088
    def = this.add("skirt_start_angle", ConfigOptionType::CoFloat);
    def.label = "Skirt start point".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Angle from the object center to skirt start point. Zero is the most right position, counter clockwise is positive angle.".to_string();
    def.sidetext = "°".to_string();
    def.min = -180.0;
    def.max = 180.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(-135.0)));
    // PrintConfig.cpp:5105
    def = this.add("single_loop_draft_shield", ConfigOptionType::CoBool);
    def.label = "Single loop after first layer".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Limits the skirt/draft shield loops to one wall after the first layer. This is useful, on occasion, to conserve filament but may cause the draft shield/skirt to warp / crack.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:5126
    def = this.add("skirt_type", ConfigOptionType::CoEnum);
    def.label = "Skirt type".to_string();
    def.full_label = "Skirt type".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Combined - single skirt for all objects, Per object - individual object skirt.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["combined", "perobject"]);
    def.enum_labels = strings(&["Combined", "Per object"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::SkirtType>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::SkirtType>::with_value(enums::SkirtType::from_i32(0))));
    // PrintConfig.cpp:5147
    def = this.add("skirt_speed", ConfigOptionType::CoFloat);
    def.label = "Skirt speed".to_string();
    def.full_label = "Skirt speed".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Speed of skirt, in mm/s. Zero means use default layer extrusion speed.".to_string();
    def.sidetext = "mm/s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(50.0)));
    // PrintConfig.cpp:5156
    def = this.add("min_skirt_length", ConfigOptionType::CoFloat);
    def.label = "Skirt minimum extrusion length".to_string();
    def.full_label = "Skirt minimum extrusion length".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Minimum filament extrusion length in mm when printing the skirt. Zero means this feature is disabled.\n\nUsing a non-zero value is useful if the printer is set up to print without a prime line.\nFinal number of loops is not taking into account while arranging or validating objects distance. Increase loop number in such case.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:5244
    def = this.add("spiral_starting_flow_ratio", ConfigOptionType::CoFloat);
    def.label = "Spiral starting flow ratio".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Sets the starting flow ratio while transitioning from the last bottom layer to the spiral. Normally the spiral transition scales the flow ratio from 0% to 100% during the first loop which can in some cases lead to under extrusion at the start of the spiral.".to_string();
    def.min = 0.0;
    def.max = 1.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:5255
    def = this.add("spiral_finishing_flow_ratio", ConfigOptionType::CoFloat);
    def.label = "Spiral finishing flow ratio".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Sets the finishing flow ratio while ending the spiral. Normally the spiral transition scales the flow ratio from 100% to 0% during the last loop which can in some cases lead to under extrusion at the end of the spiral.".to_string();
    def.min = 0.0;
    def.max = 1.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:5295
    def = this.add("preheat_time", ConfigOptionType::CoFloat);
    def.label = "Preheat time".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "To reduce the waiting time after tool change, Orca can preheat the next tool while the current tool is still in use. This setting specifies the time in seconds to preheat the next tool. Orca will insert a M104 command to preheat the tool in advance.".to_string();
    def.sidetext = "s".to_string();
    def.min = 0.0;
    def.max = 120.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(30.0)));
    // PrintConfig.cpp:5306
    def = this.add("delta_temperature", ConfigOptionType::CoInt);
    def.label = "Preheat delta temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Allow user to set the Preheat temperature. If target temperature is 220 and Preheat delta temperature is -30, then the preheat temperature will be 190".to_string();
    def.sidetext = "∆°C".to_string();
    def.min = -50.0;
    def.max = 50.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(0)));
    // PrintConfig.cpp:5317
    def = this.add("preheat_steps", ConfigOptionType::CoInt);
    def.label = "Preheat steps".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Insert multiple preheat commands (e.g. M104.1). Only useful for Prusa XL. For other printers, please set it to 1.".to_string();
    def.min = 1.0;
    def.max = 10.0;
    def.mode = ConfigOptionMode::ComDevelop;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(1)));
    // PrintConfig.cpp:5351
    def = this.add("manual_filament_change", ConfigOptionType::CoBool);
    def.label = "Manual Filament Change".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable this option to omit the custom Change filament G-code only at the beginning of the print. The tool change command (e.g., T0) will be skipped throughout the entire print. This is useful for manual multi-material printing, where we use M600/PAUSE to trigger the manual filament change action.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:5359
    def = this.add("purge_in_prime_tower", ConfigOptionType::CoBool);
    def.label = "Purge in prime tower".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Purge remaining filament into prime tower.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:5365
    def = this.add("enable_filament_ramming", ConfigOptionType::CoBool);
    def.label = "Enable filament ramming".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable filament ramming".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:5371
    def = this.add("ramming_line_width_ratio", ConfigOptionType::CoFloat);
    def.label = "Ramming line width ratio".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This is used to decide the line width of wipe tower when ramming, ramming line width = [this ratio] * extruder * 1.25".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(2.0)));
    // PrintConfig.cpp:5378
    def = this.add("enable_change_pressure_when_wiping", ConfigOptionType::CoBool);
    def.label = "Enable change pressure advance when wiping".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "If it's set to false, the pressure advance value will not be changed.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:5384
    def = this.add("ramming_pressure_advance_value", ConfigOptionType::CoFloat);
    def.label = "Pressure advance value when ramming".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Set_Pressure_advance [this value] when ramming on wipe tower".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:5398
    def = this.add("single_extruder_multi_material_priming", ConfigOptionType::CoBool);
    def.label = "Prime all printing extruders".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "If enabled, all printing extruders will be primed at the front edge of the print bed at the start of the print.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:5428
    def = this.add("enable_overlap_area_carving", ConfigOptionType::CoBool);
    def.label = "Carve overlaps by per-layer slice area".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Other".to_string();
    def.tooltip = "When enabled, overlaps between multi-extruder parts are carved with the new algorithm: on each layer, the part with the smaller slice area owns the overlap, keeping small details intact inside larger bodies. Developer option.".to_string();
    def.mode = ConfigOptionMode::ComDevelop;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:5437
    def = this.add("z_offset", ConfigOptionType::CoFloat);
    def.label = "Z offset".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This value will be added (or subtracted) from all the Z coordinates in the output G-code. It is used to compensate for bad Z endstop position: for example, if your endstop zero actually leaves the nozzle 0.3mm far from the print bed, set this to -0.3 (or fix your endstop).".to_string();
    def.sidetext = "mm".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:5656
    def = this.add("support_interface_min_area", ConfigOptionType::CoFloat);
    def.gui_type = GUIType::FEnumOpen;
    def.label = "Minimum Support Contact Area".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "Lower values generate more support contact surfaces.".to_string();
    def.sidetext = "mm²".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["0", "0.25", "0.64", "1"]);
    def.enum_labels = strings(&["0", "0.25", "0.64", "1"]);
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.25)));
    // PrintConfig.cpp:5810
    def = this.add("support_threshold_overlap", ConfigOptionType::CoFloatOrPercent);
    def.label = "Threshold overlap".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "If threshold angle is zero, support will be generated for overhangs whose overlap is below the threshold. The smaller this value is, the steeper the overhang that can be printed without support.".to_string();
    def.sidetext = "mm or %".to_string();
    def.min = 0.0;
    def.max = 100.0;
    def.max_literal = 0.5;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(50.0, true)));
    // PrintConfig.cpp:5832
    def = this.add("tree_support_branch_angle_organic", ConfigOptionType::CoFloat);
    def.label = "Tree support branch angle".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "This setting determines the maximum overhang angle that the branches of tree support are allowed to make. If the angle is increased, the branches can be printed more horizontally, allowing them to reach farther.".to_string();
    def.sidetext = "°".to_string();
    def.min = 0.0;
    def.max = 60.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(40.0)));
    // PrintConfig.cpp:5844
    def = this.add("tree_support_transition_layers", ConfigOptionType::CoInt);
    def.label = "Tree support transition layers".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "Number of transition layers between tree support interface and support body. 0 disables transition layers. Bambu Studio uses 1 layer by default; Snapmaker recommends 2 layers for better adhesion with high-shrinkage materials like ABS/PC/PA.".to_string();
    def.sidetext = "layers".to_string();
    def.min = 0.0;
    def.max = 3.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(2)));
    // PrintConfig.cpp:5854
    def = this.add("support_transition_perimeter", ConfigOptionType::CoBool);
    def.label = "Support transition perimeter".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "Generate a perimeter loop before transition layer infill for better surface connection. Recommended to keep enabled.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:5861
    def = this.add("support_transition_speed", ConfigOptionType::CoFloats);
    def.label = "Support transition speed".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Speed".to_string();
    def.tooltip = "Independent printing speed for support transition layers. Lower speed improves layer adhesion. Different from bridge_speed which is for bridging over gaps.".to_string();
    def.sidetext = "mm/s".to_string();
    def.min = 1.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![50.0])));
    // PrintConfig.cpp:5870
    def = this.add("support_transition_flow_ratio", ConfigOptionType::CoFloatOrPercent);
    def.label = "Support transition flow ratio".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "Flow ratio for support transition layers relative to normal support flow. Slightly lower than interface flow for a more natural transition. 0.85 = 85% of normal support flow.".to_string();
    def.sidetext = "%".to_string();
    def.min = 0.0;
    def.max = 2.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(1.0, false)));
    // PrintConfig.cpp:5880
    def = this.add("tree_support_angle_slow", ConfigOptionType::CoFloat);
    def.label = "Preferred Branch Angle".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "The preferred angle of the branches, when they do not have to avoid the model. Use a lower angle to make them more vertical and more stable. Use a higher angle for branches to merge faster.".to_string();
    def.sidetext = "°".to_string();
    def.min = 10.0;
    def.max = 85.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(25.0)));
    // PrintConfig.cpp:5902
    def = this.add("tree_support_branch_distance_organic", ConfigOptionType::CoFloat);
    def.label = "Tree support branch distance".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "This setting determines the distance between neighboring tree support nodes.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 1.0;
    def.max = 10.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(1.0)));
    // PrintConfig.cpp:5912
    def = this.add("tree_support_top_rate", ConfigOptionType::CoPercent);
    def.label = "Branch Density".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "Adjusts the density of the support structure used to generate the tips of the branches. A higher value results in better overhangs but the supports are harder to remove, thus it is recommended to enable top support interfaces instead of a high branch density value if dense interfaces are needed.".to_string();
    def.sidetext = "%".to_string();
    def.min = 5.0;
    def.max_literal = 35.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPercent::with_value(30.0)));
    // PrintConfig.cpp:5926
    def = this.add("tree_support_adaptive_layer_height", ConfigOptionType::CoBool);
    def.label = "Adaptive layer height".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Enabling this option means the height of tree support layer except the first will be automatically calculated.".to_string();
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:5932
    def = this.add("tree_support_auto_brim", ConfigOptionType::CoBool);
    def.label = "Auto brim width".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Enabling this option means the width of the brim for tree support will be automatically calculated.".to_string();
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:5938
    def = this.add("tree_support_brim_width", ConfigOptionType::CoFloat);
    def.label = "Tree support brim width".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Distance from tree branch to the outermost brim line.".to_string();
    def.min = 0.0;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(3.0)));
    // PrintConfig.cpp:5980
    def = this.add("tree_support_branch_diameter_organic", ConfigOptionType::CoFloat);
    def.label = "Tree support branch diameter".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "This setting determines the initial diameter of support nodes.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 1.0;
    def.max = 10.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(2.0)));
    // PrintConfig.cpp:5999
    def = this.add("tree_support_with_infill", ConfigOptionType::CoBool);
    def.label = "Tree support with infill".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "This setting specifies whether to add infill inside large hollows of tree support.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:6006
    def = this.add("support_ironing", ConfigOptionType::CoBool);
    def.label = "Ironing Support Interface".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "Ironing is using small flow to print on same height of support interface again to make it more smooth. This setting controls whether support interface being ironed. When enabled, support interface will be extruded as solid too.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:6048
    def = this.add("activate_chamber_temp_control", ConfigOptionType::CoBools);
    def.label = "Activate temperature control".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable this option for automated chamber temperature control. This option activates the emitting of an M191 command before the \"machine_start_gcode\"\n which sets the chamber temperature and waits until it is reached. In addition, it emits an M141 command at the end of the print to turn off the chamber heater, if present.\n\nThis option relies on the firmware supporting the M191 and M141 commands either via macros or natively and is usually used when an active chamber heater is installed.".to_string();
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[false])));
    // PrintConfig.cpp:6057
    def = this.add("chamber_temperature", ConfigOptionType::CoInts);
    def.label = "Chamber temperature".to_string();
    def.full_label = "Chamber temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "For high-temperature materials like ABS, ASA, PC, and PA, a higher chamber temperature can help suppress or reduce warping and potentially lead to higher interlayer bonding strength. However, at the same time, a higher chamber temperature will reduce the efficiency of air filtration for ABS and ASA.\n\nFor PLA, PETG, TPU, PVA, and other low-temperature materials, this option should be disabled (set to 0) as the chamber temperature should be low to avoid extruder clogging caused by material softening at the heat break.\n\nIf enabled, this parameter also sets a G-code variable named chamber_temperature, which can be used to pass the desired chamber temperature to your print start macro, or a heat soak macro like this: PRINT_START (other variables) CHAMBER_TEMP=[chamber_temperature]. This may be useful if your printer does not support M141/M191 commands, or if you desire to handle heat soaking in the print start macro if no active chamber heater is installed.".to_string();
    def.sidetext = "℃".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![0])));
    // PrintConfig.cpp:6125
    def = this.add("change_extrusion_role_gcode", ConfigOptionType::CoString);
    def.label = "Change extrusion role G-code".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This G-code is inserted when the extrusion role is changed.".to_string();
    def.multiline = true;
    def.full_width = true;
    def.height = 5;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp:6260
    def = this.add("enable_tower_interface_cooldown_during_tower", ConfigOptionType::CoBool);
    def.label = "Cool down from interface boost during prime tower".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "When interface-layer temperature boost is active, set the nozzle back to print temperature at the start of the prime tower so it cools down during the tower.".to_string();
    def.mode = ConfigOptionMode::ComDevelop;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:6293
    def = this.add("prime_volume", ConfigOptionType::CoFloat);
    def.label = "Prime volume".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "The volume of material to prime extruder on tower.".to_string();
    def.sidetext = "mm³".to_string();
    def.min = 1.0;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(45.0)));
    // PrintConfig.cpp:6340
    def = this.add("prime_tower_brim_chamfer", ConfigOptionType::CoBool);
    def.label = "Brim chamfer".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable gradual layer-by-layer reduction of the brim around the prime tower. This creates a chamfered/tapered effect, reducing material usage while maintaining first layer adhesion.".to_string();
    def.mode = ConfigOptionMode::ComDevelop;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:6348
    def = this.add("prime_tower_brim_chamfer_max_width", ConfigOptionType::CoFloat);
    def.label = "Max chamfer width".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Maximum width of the chamfer zone measured from the tower perimeter. The brim will reduce within this distance. Larger values create a more gradual taper but take more layers to complete.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComDevelop;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(4.0)));
    // PrintConfig.cpp:6358
    def = this.add("wipe_tower_cone_angle", ConfigOptionType::CoFloat);
    def.label = "Stabilization cone apex angle".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Angle at the apex of the cone that is used to stabilize the wipe tower. Larger angle means wider base.".to_string();
    def.sidetext = "°".to_string();
    def.min = 0.0;
    def.max = 90.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(30.0)));
    // PrintConfig.cpp:6368
    def = this.add("wipe_tower_max_purge_speed", ConfigOptionType::CoFloat);
    def.label = "Max speed".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "The maximum printing speed on the prime tower excluding ramming.".to_string();
    def.sidetext = "mm/s".to_string();
    def.min = 10.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(90.0)));
    // PrintConfig.cpp:6376
    def = this.add("wipe_tower_wall_type", ConfigOptionType::CoEnum);
    def.label = "Wall type".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Wipe tower outer wall type.\n1. Rectangle: The default wall type, a rectangle with fixed width and height.\n2. Cone: A cone with a fillet at the bottom to help stabilize the wipe tower.\n3. Rib: Adds four ribs to the tower wall for enhanced stability.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["rectangle", "cone", "rib"]);
    def.enum_labels = strings(&["Rectangle", "Cone", "Rib"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::WipeTowerWallType>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::WipeTowerWallType>::with_value(enums::WipeTowerWallType::from_i32(0))));
    // PrintConfig.cpp:6392
    def = this.add("wipe_tower_extra_rib_length", ConfigOptionType::CoFloat);
    def.label = "Extra rib length".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Positive values can increase the size of the rib wall, while negative values can reduce the size. However, the size of the rib wall can not be smaller than that determined by the cleaning volume.".to_string();
    def.sidetext = "mm".to_string();
    def.max = 300.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:6401
    def = this.add("wipe_tower_rib_width", ConfigOptionType::CoFloat);
    def.label = "Rib width".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Rib width.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(8.0)));
    // PrintConfig.cpp:6409
    def = this.add("wipe_tower_fillet_wall", ConfigOptionType::CoBool);
    def.label = "Fillet wall".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "The wall of prime tower will fillet.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:6415
    def = this.add("wipe_tower_filament", ConfigOptionType::CoInt);
    def.gui_type = GUIType::IEnumOpen;
    def.label = "Wipe tower".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Extruders".to_string();
    def.tooltip = "The extruder to use when printing perimeter of the wipe tower. Set to 0 to use the one that is available (non-soluble would be preferred).".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(0)));
    // PrintConfig.cpp:6425
    def = this.add("wipe_tower_wall_gap", ConfigOptionType::CoBool);
    def.label = "Wall gap".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Create small gaps in the wipe tower outer wall at tool change entry points. The first extrusion path after a filament change will enter through the gap, leaving the filament blob on the gap edge instead of on the outer wall surface.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:6439
    def = this.add("wiping_volumes_extruders", ConfigOptionType::CoFloats);
    def.label = "Purging volumes - load/unload volumes".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This vector saves required volumes to change from/to each tool used on the wipe tower. These values are used to simplify creation of the full purging volumes below.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![70.0, 70.0, 70.0, 70.0, 70.0, 70.0, 70.0, 70.0, 70.0, 70.0])));
    // PrintConfig.cpp:6471
    def = this.add("wipe_tower_bridging", ConfigOptionType::CoFloat);
    def.label = "Maximal bridging distance".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Maximal distance between supports on sparse infill sections.".to_string();
    def.sidetext = "mm".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(10.0)));
    // PrintConfig.cpp:6478
    def = this.add("wipe_tower_extra_spacing", ConfigOptionType::CoPercent);
    def.label = "Wipe tower purge lines spacing".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Spacing of purge lines on the wipe tower.".to_string();
    def.sidetext = "%".to_string();
    def.min = 100.0;
    def.max = 300.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPercent::with_value(100.0)));
    // PrintConfig.cpp:6487
    def = this.add("wipe_tower_extra_flow", ConfigOptionType::CoPercent);
    def.label = "Extra flow for purging".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Extra flow used for the purging lines on the wipe tower. This makes the purging lines thicker or narrower than they normally would be. The spacing is adjusted automatically.".to_string();
    def.sidetext = "%".to_string();
    def.min = 100.0;
    def.max = 300.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPercent::with_value(100.0)));
    // PrintConfig.cpp:6497
    def = this.add("local_z_wipe_tower_purge_lines", ConfigOptionType::CoFloat);
    def.label = "Local-Z mini wipe lines".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Number of purge lines reserved for each runtime Local-Z wipe tower toolchange. Higher values improve cleanup but increase tower depth. Only used when Local-Z dithering and the prime tower are enabled.".to_string();
    def.sidetext = "lines".to_string();
    def.min = 1.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(3.0)));
    // PrintConfig.cpp:6507
    def = this.add("idle_temperature", ConfigOptionType::CoInts);
    def.label = "Idle temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Nozzle temperature when the tool is currently not used in multi-tool setups. This is only used when 'Ooze prevention' is active in Print Settings. Set to 0 to disable.".to_string();
    def.sidetext = "℃".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![0])));
    // PrintConfig.cpp:6551
    def = this.add("hole_to_polyhole", ConfigOptionType::CoBool);
    def.label = "Convert holes to polyholes".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Search for almost-circular holes that span more than one layer and convert the geometry to polyholes. Use the nozzle size and the (biggest) diameter to compute the polyhole.\nSee http://hydraraptor.blogspot.com/2011/02/polyholes.html".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:6560
    def = this.add("hole_to_polyhole_threshold", ConfigOptionType::CoFloatOrPercent);
    def.label = "Polyhole detection margin".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Maximum defection of a point to the estimated radius of the circle.\nAs cylinders are often exported as triangles of varying size, points may not be on the circle circumference. This setting allows you some leeway to broaden the detection.\nIn mm or in % of the radius.".to_string();
    def.sidetext = "mm or %".to_string();
    def.max_literal = 10.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(0.01, false)));
    // PrintConfig.cpp:6573
    def = this.add("hole_to_polyhole_twisted", ConfigOptionType::CoBool);
    def.label = "Polyhole twist".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Rotate the polyhole every layer.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:6580
    def = this.add("thumbnails", ConfigOptionType::CoString);
    def.gui_type = GUIType::OneString;
    def.label = "G-code thumbnails".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Picture sizes to be stored into a .gcode and .sl1 / .sl1s files, in the following format: \"XxY, XxY, ...\"".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("48x48/PNG,300x300/PNG")));
    // PrintConfig.cpp:6587
    def = this.add("thumbnails_format", ConfigOptionType::CoEnum);
    def.label = "Format of G-code thumbnails".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Format of G-code thumbnails: PNG for best quality, JPG for smallest size, QOI for low memory firmware.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["PNG", "JPG", "QOI", "BTT_TFT", "COLPIC"]);
    def.enum_labels = strings(&["PNG", "JPG", "QOI", "BTT TT", "ColPic"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::GCodeThumbnailsFormat>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::GCodeThumbnailsFormat>::with_value(enums::GCodeThumbnailsFormat::from_i32(0))));
    // PrintConfig.cpp:6686
    def = this.add("min_length_factor", ConfigOptionType::CoFloat);
    def.label = "Minimum wall length".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Adjust this value to prevent short, unclosed walls from being printed, which could increase print time. Higher values remove more and longer walls.\n\nNOTE: Bottom and top surfaces will not be affected by this value to prevent visual gaps on the outside of the model. Adjust 'One wall threshold' in the Advanced settings below to adjust the sensitivity of what is considered a top-surface. 'One wall threshold' is only visible if this setting is set above the default value of 0.5, or if single-wall top surfaces is enabled.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.max = 25.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.5)));
    // PrintConfig.cpp:6700
    def = this.add("initial_layer_min_bead_width", ConfigOptionType::CoPercent);
    def.label = "First layer minimum wall width".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "The minimum wall width that should be used for the first layer is recommended to be set to the same size as the nozzle. This adjustment is expected to enhance adhesion.".to_string();
    def.sidetext = "%".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPercent::with_value(85.0)));
    // PrintConfig.cpp, a generated key
    def = this.add("filament_retract_lift_enforce", ConfigOptionType::CoEnums);
    def.nullable = true;
    def.label = "On surfaces".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enforce Z-Hop behavior. This setting is impacted by the above settings (Only lift Z above/below).".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["All Surfaces", "Top Only", "Bottom Only", "Top and Bottom"]);
    def.enum_labels = strings(&["All Surfaces", "Top Only", "Bottom Only", "Top and Bottom"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::RetractLiftEnforceType>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnumsGenericNullable::from_values(vec![0])));
}

/// `m_extruder_option_keys`
pub const EXTRUDER_OPTION_KEYS: [&str; 27] = [
    "nozzle_diameter", "min_layer_height", "max_layer_height", "extruder_offset", "retraction_length", "z_hop",
    "z_hop_types", "z_hop_when_prime", "travel_slope", "retract_lift_above", "retract_lift_below",
    "retract_lift_enforce", "retraction_speed", "deretraction_speed", "retract_before_wipe",
    "retract_restart_extra", "retraction_minimum_travel", "wipe", "wipe_distance", "retract_when_changing_layer",
    "retract_length_toolchange", "retract_restart_extra_toolchange", "extruder_colour", "default_filament_profile",
    "retraction_distances_when_cut", "long_retractions_when_cut", "nozzle_volume_type",
];

/// `m_extruder_retract_keys`
pub const EXTRUDER_RETRACT_KEYS: [&str; 20] = [
    "deretraction_speed", "long_retractions_when_cut", "retract_before_wipe", "retract_length_toolchange",
    "retract_lift_above", "retract_lift_below", "retract_lift_enforce", "retract_restart_extra",
    "retract_restart_extra_toolchange", "retract_when_changing_layer", "retraction_distances_when_cut",
    "retraction_length", "retraction_minimum_travel", "retraction_speed", "travel_slope", "wipe", "wipe_distance",
    "z_hop", "z_hop_types", "z_hop_when_prime",
];

/// `m_filament_option_keys`
pub const FILAMENT_OPTION_KEYS: [&str; 0] = [
   
];

/// `m_filament_retract_keys`
pub const FILAMENT_RETRACT_KEYS: [&str; 0] = [
   
];
