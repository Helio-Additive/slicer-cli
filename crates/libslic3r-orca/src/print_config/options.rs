//! OrcaSlicer's options where they are not Bambu Studio's: 162 of Bambu Studio's 741 are
//! gone, 465 changed, 347 added. Written by scripts/parity/engine_options.py from the table the
//! C++ engine builds (tests/data/print_config_def.txt.gz); do not edit. Line numbers are those of the
//! engine's PrintConfig.cpp at the pin.

use super::enums;
use libslic3r::config::*;
use libslic3r::geometry::Vec2d;
use libslic3r::print_config::config_def::PrintConfigDef;
use libslic3r::print_config::enums as core;

fn strings(v: &[&str]) -> Vec<String> {
    v.iter().map(|s| s.to_string()).collect()
}

/// Bambu Studio's options OrcaSlicer does not have.
pub const GONE: [&str; 162] = [
    "ams_filament_load_time_ams", "ams_filament_load_time_ams_lite", "ams_filament_load_time_n3f_s",
    "ams_filament_unload_time_ams", "ams_filament_unload_time_ams_lite", "ams_filament_unload_time_n3f_s",
    "ams_nozzle_idx", "apply_scarf_seam_on_circles", "aux_fan_independent_control", "aux_fan_standard_side",
    "avoid_crossing_wall_includes_support", "bed_heat_soak_area", "chamber_temperatures",
    "circle_compensation_manual_offset", "circle_compensation_speed", "close_optional_fan_first_x_layers",
    "conformal_hub_radius", "conformal_infill", "conformal_link_flip_layers", "conformal_link_keep_layers",
    "conformal_pole", "conformal_ray_count", "conformal_stagger", "cooling_perimeter_transition_distance",
    "cooling_slowdown_logic", "counter_coef_1", "counter_coef_2", "counter_coef_3", "counter_limit_max",
    "counter_limit_min", "cross_part_color_penetration", "default_ams_type", "default_wipe_tower_pos",
    "detect_floating_vertical_shell", "diameter_limit", "effect_plate_temp", "effect_plate_temp_initial_layer",
    "embedding_wall_into_infill", "enable_circle_compensation", "enable_height_slowdown",
    "enable_order_independent_overlap_carving", "enable_support_ironing", "extruder_clearance_max_radius",
    "extruder_nozzle_diameter", "extruder_nozzle_slot", "extruder_nozzle_stats_new", "filament_bridge_speed",
    "filament_diameter_map", "filament_enable_overhang_speed", "filament_idle_travel_cooling_enabled",
    "filament_metal_stickiness", "filament_overhang_1_4_speed", "filament_overhang_2_4_speed",
    "filament_overhang_3_4_speed", "filament_overhang_4_4_speed", "filament_overhang_totally_speed",
    "filament_pre_heating_enabled", "filament_prime_tower_speed_factor_curve", "filament_scarf_gap",
    "filament_scarf_height", "filament_scarf_length", "filament_scarf_seam_type",
    "filament_velocity_adaptation_factor", "fins_extrude_safe_temp", "first_x_layer_optional_fan_speed",
    "first_x_layer_part_fan_speed", "hole_coef_1", "hole_coef_2", "hole_coef_3", "hole_limit_max", "hole_limit_min",
    "hotend_cooling_rate_on_rack", "impact_strength_z", "infill_instead_top_bottom_surfaces", "infill_rotate_step",
    "initial_layer_flow_ratio", "initial_layer_infill_line_width", "internal_bridge_support_thickness",
    "ironing_direction", "locked_skeleton_infill_pattern", "locked_skin_infill_pattern",
    "machine_switch_extruder_time", "min_temperature_when_ec", "modifier_ignore_infill",
    "monotonic_travel_into_wall", "multi_nozzle_diameter_mode", "no_slow_down_for_cooling_on_outwalls",
    "optional_cooling_fan_speed", "optional_fan_full_speed_layer", "overhang_threshold_participating_cooling",
    "overhang_totally_speed", "override_filament_scarf_seam_setting", "override_process_overhang_speed",
    "periodic_modifier", "periodic_modifier_apply_layers", "periodic_modifier_skip_layers", "pre_start_fan_time",
    "prime_tower_acceleration", "prime_tower_extra_rib_length", "prime_tower_feedrate_factor",
    "prime_tower_fillet_wall", "prime_tower_ironing_speed", "prime_tower_lift_height", "prime_tower_lift_speed",
    "prime_tower_line_ironing", "prime_tower_line_width", "prime_tower_max_speed", "prime_tower_ramming_line_width",
    "prime_tower_rib_wall", "prime_tower_rib_width", "prime_tower_side_scrape",
    "prime_tower_side_scrape_along_length", "prime_tower_side_scrape_face", "prime_tower_side_scrape_height",
    "prime_tower_side_scrape_length", "prime_tower_side_scrape_point_spacing", "prime_tower_side_scrape_speed",
    "prime_tower_side_scrape_wall_gap", "prime_tower_tail_slowdown_volume", "prime_tower_tail_speed_factor",
    "prime_tower_wipe_distance", "prime_tower_wipe_speed", "print_in_clockwise", "printer_nozzle_diameter_mode",
    "process_notes", "process_nozzle_diameter_mode", "project_support_bottom_z_distance",
    "project_support_top_z_distance", "reduce_infill_retraction_mode", "role_base_wipe_speed",
    "seam_embedded_headroom", "seam_placement_away_from_overhangs", "seam_slope_gap", "silent_mode",
    "skirt_per_object", "slowdown_end_acc", "slowdown_end_height", "slowdown_end_speed", "slowdown_start_acc",
    "slowdown_start_height", "slowdown_start_speed", "smooth_coefficient", "smooth_speed_discontinuity_area",
    "solid_infill_filament", "sparse_infill_anchor", "sparse_infill_anchor_max", "sparse_infill_filament",
    "sparse_infill_lattice_angle_1", "sparse_infill_lattice_angle_2", "sub_top_surface_pattern",
    "support_ironing_direction", "support_ironing_inset", "support_ironing_speed",
    "sync_auxiliary_fan_to_second_fan", "thumbnail_size", "top_area_threshold", "top_one_wall_type",
    "top_z_overrides_xy_distance", "travel_short_distance_acceleration", "vertical_shell_speed", "wall_filament",
    "z_direction_outwall_speed_continuous",
];

/// Every option, in the order the engine defines them (`serialization_key_ordinal`), some twice.
pub const ORDER: [&str; 928] = [
    "printer_technology", "printable_area", "extruder_printable_area", "support_parallel_printheads",
    "parallel_printheads_count", "parallel_printheads_bed_exclude_areas", "bed_exclude_area", "bed_exclude_volumes",
    "bed_exclude_volume_mode", "extruder_bed_exclude_volumes", "bed_custom_texture", "bed_custom_model",
    "elefant_foot_compensation", "elefant_foot_compensation_layers", "elefant_foot_layers_density", "layer_height",
    "printable_height", "extruder_printable_height", "preferred_orientation", "preset_names", "bbl_use_printhost",
    "use_3mf", "printer_agent", "print_host", "print_host_webui", "printhost_apikey", "flashforge_serial_number",
    "printhost_port", "printhost_cafile", "printhost_user", "printhost_password", "printhost_ssl_ignore_revoke",
    "preset_names", "printhost_authorization_type", "preset_name", "print_plugin_config_overrides",
    "printer_plugin_config_overrides", "filament_plugin_config_overrides", "reduce_crossing_wall",
    "max_travel_detour_distance", "supertack_plate_temp", "cool_plate_temp", "textured_cool_plate_temp",
    "eng_plate_temp", "hot_plate_temp", "textured_plate_temp", "supertack_plate_temp_initial_layer",
    "cool_plate_temp_initial_layer", "textured_cool_plate_temp_initial_layer", "eng_plate_temp_initial_layer",
    "hot_plate_temp_initial_layer", "textured_plate_temp_initial_layer", "curr_bed_type", "default_bed_type",
    "first_layer_print_sequence", "other_layers_print_sequence", "other_layers_print_sequence_nums",
    "first_layer_sequence_choice", "other_layers_sequence_choice", "before_layer_change_gcode",
    "bottom_shell_layers", "bottom_shell_thickness", "bottom_color_penetration_layers", "gap_fill_target",
    "enable_overhang_bridge_fan", "overhang_fan_speed", "overhang_fan_threshold", "bridge_angle",
    "internal_bridge_angle", "relative_bridge_angle", "bridge_density", "internal_bridge_density", "bridge_flow",
    "bridge_line_width", "internal_bridge_flow", "top_solid_infill_flow_ratio", "bottom_solid_infill_flow_ratio",
    "set_other_flow_ratios", "first_layer_flow_ratio", "outer_wall_flow_ratio", "inner_wall_flow_ratio",
    "overhang_flow_ratio", "sparse_infill_flow_ratio", "internal_solid_infill_flow_ratio", "gap_fill_flow_ratio",
    "support_flow_ratio", "support_interface_flow_ratio", "precise_outer_wall", "only_one_wall_top",
    "min_width_top_surface", "only_one_wall_first_layer", "extra_perimeters_on_overhangs", "overhang_reverse",
    "overhang_reverse_internal_only", "counterbore_hole_bridging", "overhang_reverse_threshold",
    "enable_overhang_speed", "slowdown_for_curled_perimeters", "overhang_1_4_speed", "overhang_2_4_speed",
    "overhang_3_4_speed", "overhang_4_4_speed", "bridge_speed", "internal_bridge_speed", "brim_width",
    "leading_brim_length", "extra_brim_width", "brim_type", "brim_object_gap", "brim_flow_ratio",
    "brim_use_efc_outline", "combine_brims", "brim_ears", "brim_ears_max_angle", "brim_ears_detection_length",
    "brim_ears_outer_only", "compatible_printers", "upward_compatible_machine", "compatible_printers_condition",
    "compatible_prints", "compatible_prints_condition", "compatible_machine_expression_group",
    "compatible_process_expression_group", "different_settings_to_system", "print_compatible_printers",
    "print_sequence", "print_order", "slow_down_for_layer_cooling", "default_acceleration", "travel_acceleration",
    "initial_layer_travel_acceleration", "bridge_acceleration", "default_filament_profile", "default_print_profile",
    "activate_air_filtration", "activate_air_filtration_during_print", "activate_air_filtration_on_completion",
    "during_print_exhaust_fan_speed", "complete_print_exhaust_fan_speed", "close_fan_the_first_x_layers",
    "bridge_no_support", "thick_bridges", "thick_internal_bridges", "enable_extra_bridge_layer",
    "dont_filter_internal_bridges", "max_bridge_length", "machine_end_gcode", "printing_by_object_gcode",
    "filament_end_gcode", "ensure_vertical_shell_thickness", "top_surface_pattern", "top_surface_density",
    "top_surface_expansion", "top_surface_expansion_margin", "top_surface_expansion_direction",
    "bottom_surface_pattern", "bottom_surface_density", "top_surface_fill_order", "bottom_surface_fill_order",
    "internal_solid_infill_pattern", "outer_wall_line_width", "outer_wall_speed", "small_perimeter_speed",
    "small_perimeter_threshold", "small_support_perimeter_speed", "small_support_perimeter_threshold",
    "wall_sequence", "is_infill_first", "wall_direction", "extruder", "extruder_clearance_dist_to_rod",
    "extruder_clearance_height_to_rod", "extruder_clearance_height_to_lid", "extruder_clearance_radius",
    "nozzle_height", "bed_mesh_min", "bed_mesh_max", "bed_mesh_probe_distance", "adaptive_bed_mesh_margin",
    "grab_length", "extruder_colour", "extruder_offset", "filament_flow_ratio", "print_flow_ratio",
    "enable_pressure_advance", "pressure_advance", "adaptive_pressure_advance", "adaptive_pressure_advance_model",
    "adaptive_pressure_advance_overhangs", "adaptive_pressure_advance_bridges", "line_width",
    "reduce_fan_stop_start_freq", "dont_slow_down_outer_wall", "fan_cooling_layer_time", "default_filament_colour",
    "filament_colour", "filament_notes", "filament_multi_colour", "filament_colour_type", "required_nozzle_HRC",
    "filament_map", "filament_map_2", "filament_volume_map", "physical_extruder_map", "filament_map_mode",
    "filament_nozzle_map", "filament_flush_temp", "filament_flush_temp_fast", "filament_flush_volumetric_speed",
    "filament_max_volumetric_speed", "machine_load_filament_time", "machine_unload_filament_time",
    "machine_tool_change_time", "support_object_skip_flush", "bed_temperature_formula", "nozzle_flush_dataset",
    "filament_diameter", "pellet_flow_coefficient", "filament_adaptive_volumetric_speed",
    "volumetric_speed_coefficients", "filament_shrink", "filament_shrinkage_compensation_z",
    "filament_adhesiveness_category", "filament_loading_speed", "filament_loading_speed_start",
    "filament_unloading_speed", "filament_unloading_speed_start", "filament_toolchange_delay",
    "filament_cooling_moves", "filament_stamping_loading_speed", "filament_stamping_distance",
    "filament_cooling_initial_speed", "filament_minimal_purge_on_wipe_tower", "filament_cooling_before_tower",
    "filament_tower_interface_pre_extrusion_dist", "filament_tower_interface_pre_extrusion_length",
    "filament_tower_ironing_area", "filament_tower_interface_purge_volume", "filament_tower_interface_print_temp",
    "filament_cooling_final_speed", "filament_ramming_parameters", "filament_multitool_ramming",
    "filament_multitool_ramming_volume", "filament_multitool_ramming_flow", "filament_density", "filament_type",
    "filament_soluble", "filament_change_length", "filament_is_support", "filament_is_mixed",
    "filament_mixed_components", "filament_mixed_sublayer_ratios", "filament_mixed_gradient",
    "filament_mixed_gradient_range", "filament_mixed_gradient_curve", "filament_mixed_gradient_per_part",
    "filament_printable", "filament_extruder_compatibility", "temperature_vitrification", "filament_cost",
    "filament_settings_id", "filament_ids", "filament_dev_value_count", "filament_vendor", "infill_direction",
    "solid_infill_direction", "top_layer_direction", "bottom_layer_direction", "sparse_infill_density",
    "align_infill_direction_to_model", "extra_solid_infills", "fill_multiline", "adaptive_infill_mode",
    "adaptive_infill_interior_density", "adaptive_infill_gradient", "gyroid_optimized", "sparse_infill_pattern",
    "sparse_infill_smooth_factor", "top_surface_acceleration", "outer_wall_acceleration", "inner_wall_acceleration",
    "sparse_infill_acceleration", "internal_solid_infill_acceleration", "initial_layer_acceleration",
    "accel_to_decel_enable", "accel_to_decel_factor", "default_jerk", "default_junction_deviation",
    "outer_wall_jerk", "inner_wall_jerk", "top_surface_jerk", "infill_jerk", "initial_layer_jerk", "travel_jerk",
    "initial_layer_travel_jerk", "initial_layer_line_width", "initial_layer_print_height", "initial_layer_speed",
    "initial_layer_infill_speed", "initial_layer_travel_speed", "slow_down_layers",
    "nozzle_temperature_initial_layer", "full_fan_speed_layer", "initial_layer_fan_speed",
    "support_material_interface_fan_speed", "internal_bridge_fan_speed", "ironing_fan_speed",
    "filament_ironing_flow", "filament_ironing_spacing", "filament_ironing_inset", "filament_ironing_speed",
    "fuzzy_skin", "fuzzy_skin_thickness", "fuzzy_skin_point_distance", "fuzzy_skin_first_layer", "fuzzy_skin_mode",
    "fuzzy_skin_noise_type", "fuzzy_skin_scale", "fuzzy_skin_octaves", "fuzzy_skin_persistence",
    "fuzzy_skin_ripples_per_layer", "fuzzy_skin_ripple_offset", "fuzzy_skin_layers_between_ripple_offset",
    "filter_out_gap_fill", "gap_infill_speed", "precise_z_height", "enable_arc_fitting", "gcode_add_line_number",
    "scan_first_layer", "enable_power_loss_recovery", "nozzle_type", "nozzle_hrc", "printer_structure",
    "best_object_pos", "auxiliary_fan", "fan_direction", "fan_speedup_time", "fan_speedup_overhangs",
    "fan_kickstart", "part_cooling_fan_min_pwm", "time_cost", "support_chamber_temp_control",
    "support_air_filtration", "support_cooling_filter", "cooling_filter_enabled", "gcode_flavor",
    "gcode_skip_config_block", "pellet_modded_printer", "support_multi_bed_types", "gcode_label_objects",
    "exclude_object", "exclude_object_tolerance", "gcode_comments", "high_precision_gcode", "infill_combination",
    "infill_shift_step", "sparse_infill_rotate_template", "solid_infill_rotate_template", "skeleton_infill_density",
    "skin_infill_density", "skin_infill_depth", "infill_lock_depth", "skin_infill_line_width",
    "skeleton_infill_line_width", "symmetric_infill_y_axis", "infill_complete_top",
    "infill_combination_max_layer_height", "enable_wrapping_detection", "wrapping_detection_layers",
    "wrapping_exclude_area", "lateral_lattice_angle_1", "lateral_lattice_angle_2", "infill_overhang_angle",
    "lightning_overhang_angle", "lightning_prune_angle", "lightning_straightening_angle", "infill_anchor",
    "infill_anchor_max", "sparse_infill_filament_id", "sparse_infill_line_width", "infill_wall_overlap",
    "top_bottom_infill_wall_overlap", "sparse_infill_speed", "inherits", "inherits_group", "interface_shells",
    "mmu_segmented_region_max_width", "mmu_segmented_region_interlocking_depth", "interlocking_beam",
    "interlocking_beam_width", "interlocking_orientation", "interlocking_beam_layer_count", "interlocking_depth",
    "interlocking_boundary_avoidance", "calib_flowrate_topinfill_special_order", "ironing_type", "ironing_pattern",
    "ironing_flow", "ironing_spacing", "ironing_inset", "ironing_speed", "ironing_angle", "ironing_angle_fixed",
    "ironing_expansion", "zaa_enabled", "zaa_minimize_perimeter_height", "zaa_dont_alternate_fill_direction",
    "zaa_min_z", "layer_change_gcode", "time_lapse_gcode", "wrapping_detection_gcode",
    "emit_machine_limits_to_gcode", "machine_pause_gcode", "template_custom_gcode",
    "small_area_infill_flow_compensation", "small_area_infill_flow_compensation_model", "has_scarf_joint_seam",
    "machine_max_speed_x", "machine_max_acceleration_x", "machine_max_jerk_x", "machine_max_speed_y",
    "machine_max_acceleration_y", "machine_max_jerk_y", "machine_max_speed_z", "machine_max_acceleration_z",
    "machine_max_jerk_z", "machine_max_speed_e", "machine_max_acceleration_e", "machine_max_jerk_e",
    "machine_max_junction_deviation", "machine_min_extruding_rate", "machine_min_travel_rate",
    "machine_max_force_Y", "machine_bed_mass_Y", "machine_max_printed_mass", "machine_max_acceleration_extruding",
    "machine_max_acceleration_retracting", "machine_max_acceleration_travel", "resonance_avoidance",
    "min_resonance_avoidance_speed", "max_resonance_avoidance_speed", "input_shaping_emit", "input_shaping_type",
    "input_shaping_freq_x", "input_shaping_freq_y", "input_shaping_damp_x", "input_shaping_damp_y", "fan_max_speed",
    "max_layer_height", "max_volumetric_extrusion_rate_slope", "max_volumetric_extrusion_rate_slope_segment_length",
    "extrusion_rate_smoothing_external_perimeter_only", "fan_min_speed", "additional_cooling_fan_speed",
    "close_additional_fan_first_x_layers", "additional_fan_full_speed_layer", "first_x_layer_fan_speed",
    "min_layer_height", "slow_down_min_speed", "nozzle_diameter", "notes", "host_type", "nozzle_volume",
    "cooling_tube_retraction", "cooling_tube_length", "high_current_on_filament_swap", "parking_pos_retraction",
    "extra_loading_move", "start_end_points", "reduce_infill_retraction", "ooze_prevention", "filename_format",
    "make_overhang_printable", "make_overhang_printable_angle", "make_overhang_printable_hole_size",
    "detect_overhang_wall", "unsupported_wall_last", "outer_wall_filament_id", "inner_wall_filament_id",
    "inner_wall_line_width", "inner_wall_speed", "wall_loops", "alternate_extra_wall", "post_process",
    "process_change_extrusion_role_gcode", "plugins", "slicing_pipeline_plugin", "printer_model", "printer_notes",
    "printer_variant", "print_settings_id", "printer_settings_id", "raft_contact_distance", "raft_expansion",
    "raft_first_layer_density", "raft_first_layer_expansion", "raft_layers", "resolution",
    "retraction_minimum_travel", "retract_before_wipe", "retract_after_wipe", "retract_when_changing_layer",
    "retraction_length", "enable_long_retraction_when_cut", "long_retractions_when_cut",
    "retraction_distances_when_cut", "long_retractions_when_ec", "retraction_distances_when_ec",
    "retract_length_toolchange", "z_hop", "retract_lift_above", "retract_lift_below", "z_hop_types", "travel_slope",
    "retract_lift_above", "retract_lift_below", "retract_lift_enforce", "extruder_type", "nozzle_volume_type",
    "default_nozzle_volume_type", "extruder_variant_list", "extruder_ams_count", "extruder_nozzle_stats",
    "extruder_nozzle_count", "extruder_nozzle_volume_type", "enable_filament_dynamic_map", "has_filament_switcher",
    "printer_extruder_id", "printer_extruder_variant", "master_extruder_id", "print_extruder_id",
    "print_extruder_variant", "filament_extruder_variant", "filament_self_index", "retract_restart_extra",
    "retract_restart_extra_toolchange", "retraction_speed", "deretraction_speed", "deretract_speed_extruder_change",
    "use_firmware_retraction", "bbl_calib_mark_logo", "disable_m73", "seam_position", "staggered_inner_seams",
    "seam_gap", "seam_slope_type", "seam_slope_conditional", "scarf_angle_threshold", "scarf_overhang_threshold",
    "scarf_joint_speed", "scarf_joint_flow_ratio", "seam_slope_start_height", "seam_slope_entire_loop",
    "seam_slope_min_length", "seam_slope_steps", "seam_slope_inner_walls", "role_based_wipe_speed", "wipe_on_loops",
    "wipe_inward", "wipe_inward_distance", "wipe_before_external_loop", "wipe_speed", "skirt_distance",
    "skirt_start_angle", "skirt_height", "single_loop_draft_shield", "draft_shield", "skirt_type", "skirt_loops",
    "skirt_speed", "min_skirt_length", "slow_down_layer_time", "minimum_sparse_infill_area",
    "internal_solid_filament_id", "top_surface_filament_id", "bottom_surface_filament_id",
    "internal_solid_infill_line_width", "internal_solid_infill_speed", "spiral_mode", "spiral_mode_smooth",
    "spiral_mode_max_xy_smoothing", "spiral_starting_flow_ratio", "spiral_finishing_flow_ratio", "timelapse_type",
    "farthest_point_timelapse", "standby_temperature_delta", "preheat_time", "preheat_steps", "file_start_gcode",
    "machine_start_gcode", "filament_start_gcode", "single_extruder_multi_material", "is_imex",
    "imex_firmware_managed_zones", "imex_gantry_count", "imex_tools_per_gantry", "imex_tool_layout",
    "imex_nozzle_clearance_x", "imex_nozzle_clearance_y", "imex_carriage_margin", "imex_viz_theme",
    "imex_parallel_mode", "imex_head_filament_map", "imex_mode_names", "imex_mode_active_tools", "imex_mode_gcodes",
    "manual_filament_change", "wipe_tower_type", "purge_in_prime_tower", "enable_filament_ramming",
    "tool_change_on_wipe_tower", "wait_for_temp_on_wipe_tower", "wipe_tower_no_sparse_layers",
    "wipe_tower_sparse_layers_combination", "single_extruder_multi_material_priming", "toolchange_ordering",
    "toolchange_cyclic_order", "toolchange_cyclic_first_layer", "slice_closing_radius", "slicing_mode", "z_offset",
    "enable_support", "support_type", "support_object_xy_distance", "support_object_first_layer_gap",
    "support_angle", "support_on_build_plate_only", "support_critical_regions_only",
    "support_remove_small_overhang", "support_top_z_distance", "support_bottom_z_distance",
    "enforce_support_layers", "support_filament", "support_interface_not_for_body", "support_line_width",
    "support_interface_loop_pattern", "support_interface_filament", "support_interface_top_layers",
    "support_interface_bottom_layers", "support_interface_spacing", "support_bottom_interface_spacing",
    "support_interface_speed", "support_base_pattern", "support_interface_pattern", "support_base_pattern_spacing",
    "support_expansion", "support_speed", "support_style", "independent_support_layer_height",
    "support_threshold_angle", "support_threshold_overlap", "build_plate_tilt_x", "build_plate_tilt_y",
    "belt_printer", "belt_printer_infinite_y", "belt_slice_rotation", "belt_slice_rotation_angle",
    "belt_frame_tilt_decouple", "belt_frame_tilt_angle", "gcode_remap_x", "gcode_remap_y", "gcode_remap_z",
    "belt_support_floor_offset", "enable_belt_purge_tower", "belt_purge_tower_width", "tree_support_branch_angle",
    "tree_support_branch_angle_organic", "tree_support_angle_slow", "tree_support_branch_distance",
    "tree_support_branch_distance_organic", "tree_support_top_rate", "tree_support_auto_brim",
    "tree_support_brim_width", "tree_support_tip_diameter", "tree_support_branch_diameter",
    "tree_support_branch_diameter_angle", "tree_support_branch_diameter_organic", "tree_support_wall_count",
    "tree_support_with_infill", "support_ironing", "support_ironing_pattern", "support_ironing_flow",
    "support_ironing_spacing", "activate_chamber_temp_control", "chamber_temperature",
    "chamber_minimal_temperature", "nozzle_temperature", "nozzle_temperature_range_low",
    "nozzle_temperature_range_high", "head_wrap_detect_zone", "detect_thin_wall", "change_filament_gcode",
    "change_extrusion_role_gcode", "filament_change_extrusion_role_gcode", "top_surface_line_width",
    "top_surface_speed", "top_shell_layers", "top_shell_thickness", "top_color_penetration_layers",
    "separated_infills", "center_of_surface_pattern", "travel_speed", "travel_speed_z", "wipe", "wipe_distance",
    "enable_mixed_color_sublayer", "enable_prime_tower", "prime_tower_enable_framework", "flush_volumes_vector",
    "flush_volumes_matrix", "flush_multiplier", "flush_multiplier_fast", "prime_volume", "prime_volume_mode",
    "wipe_tower_x", "wipe_tower_y", "prime_tower_width", "wipe_tower_rotation_angle", "prime_tower_brim_width",
    "wipe_tower_cone_angle", "wipe_tower_max_purge_speed", "wipe_tower_wall_type", "wipe_tower_extra_rib_length",
    "wipe_tower_rib_width", "wipe_tower_fillet_wall", "wipe_tower_filament", "wiping_volumes_extruders",
    "prime_tower_skip_points", "prime_tower_flat_ironing", "enable_tower_interface_features",
    "enable_tower_interface_cooldown_during_tower", "prime_tower_infill_gap", "flush_into_infill",
    "flush_into_support", "flush_into_objects", "belt_purge_tower_object", "wipe_tower_bridging",
    "wipe_tower_extra_spacing", "wipe_tower_extra_flow", "idle_temperature", "xy_hole_compensation",
    "xy_contour_compensation", "hole_to_polyhole", "hole_to_polyhole_threshold", "hole_to_polyhole_twisted",
    "hole_to_polyhole_max_edges", "thumbnails", "thumbnails_format", "use_relative_e_distances", "wall_generator",
    "wall_transition_length", "wall_transition_filter_deviation", "wall_transition_angle",
    "wall_distribution_count", "min_feature_size", "min_length_factor", "wall_maximum_resolution",
    "wall_maximum_deviation", "initial_layer_min_bead_width", "min_bead_width",
    "filament_dev_ams_drying_ams_limitations", "filament_dev_ams_drying_temperature",
    "filament_dev_ams_drying_time", "filament_dev_ams_drying_heat_distortion_temperature",
    "filament_dev_chamber_drying_bed_temperature", "filament_dev_chamber_drying_time",
    "filament_dev_drying_softening_temperature", "filament_dev_drying_cooling_temperature",
    "filament_retraction_length", "filament_z_hop", "filament_z_hop_types", "filament_retract_lift_above",
    "filament_retract_lift_below", "filament_retract_lift_enforce", "filament_retraction_speed",
    "filament_deretraction_speed", "filament_retract_restart_extra", "filament_retraction_minimum_travel",
    "filament_retract_length_toolchange", "filament_retract_restart_extra_toolchange", "filament_wipe_distance",
    "filament_retract_when_changing_layer", "filament_wipe", "filament_retract_before_wipe",
    "filament_retract_after_wipe", "filament_long_retractions_when_cut", "filament_retraction_distances_when_cut",
    "machine_hotend_change_time", "group_algo_with_time", "machine_prepare_compensation_time", "enable_pre_heating",
    "handle_hotend_as_extruder", "filament_max_temperature_drop_when_ec", "hotend_cooling_rate",
    "hotend_heating_rate", "filament_change_length_nc", "filament_ramming_travel_time",
    "filament_pre_cooling_temperature", "filament_ramming_volumetric_speed", "filament_ramming_travel_time_nc",
    "filament_pre_cooling_temperature_nc", "filament_ramming_volumetric_speed_nc", "filament_retract_length_nc",
    "extruder_max_nozzle_count", "support_fast_purge_mode", "filament_prime_volume", "filament_prime_volume_nc",
    "filament_preheat_temperature_delta", "detect_narrow_internal_solid_infill", "pellet_ers_mode",
    "pellet_ers_travel_threshold_mm", "pellet_ers_ramp_profile", "pellet_ers_deceleration_slope",
    "pellet_ers_min_rate", "pellet_ers_rampup_flow", "pellet_ers_rampdown_flow", "pellet_ers_pressure_tau",
    "single_path_mode", "single_path_wall_ribs", "single_path_wall_rib_max_length", "pellet_adaptive_layer_height",
    "adaptive_layer_surface_step", "adaptive_layer_min_height", "volume_based_cooling",
    "cooling_time_per_cross_section", "use_extruder_rotation_volume", "extruder_rotation_volume",
    "use_active_pellet_feeding", "active_feeder_motor_name", "mixing_stepper_rotation_volume", "multi_zone",
    "multi_zone_number", "multi_zone_1_initial_layer", "multi_zone_1_temperature", "multi_zone_2_initial_layer",
    "multi_zone_2_temperature", "multi_zone_3_initial_layer", "multi_zone_3_temperature",
    "multi_zone_4_initial_layer", "multi_zone_4_temperature", "multi_zone_5_initial_layer",
    "multi_zone_5_temperature", "multi_zone_6_initial_layer", "multi_zone_6_temperature",
    "multi_zone_7_initial_layer", "multi_zone_7_temperature", "multi_zone_8_initial_layer",
    "multi_zone_8_temperature", "multi_zone_9_initial_layer", "multi_zone_9_temperature",
    "multi_zone_10_initial_layer", "multi_zone_10_temperature", "display_width", "display_height",
    "display_pixels_x", "display_pixels_y", "display_mirror_x", "display_mirror_y", "display_orientation",
    "fast_tilt_time", "slow_tilt_time", "area_fill", "relative_correction", "relative_correction_x",
    "relative_correction_y", "relative_correction_z", "absolute_correction", "elefant_foot_min_width",
    "gamma_correction", "material_colour", "material_type", "initial_layer_height", "bottle_volume",
    "bottle_weight", "material_density", "bottle_cost", "faded_layers", "min_exposure_time", "max_exposure_time",
    "exposure_time", "min_initial_exposure_time", "max_initial_exposure_time", "initial_exposure_time",
    "material_correction", "material_correction_x", "material_correction_y", "material_correction_z",
    "material_vendor", "default_sla_material_profile", "sla_material_settings_id", "default_sla_print_profile",
    "sla_print_settings_id", "supports_enable", "support_head_front_diameter", "support_head_penetration",
    "support_head_width", "support_pillar_diameter", "support_small_pillar_diameter_percent",
    "support_max_bridges_on_pillar", "support_pillar_connection_mode", "support_buildplate_only",
    "support_pillar_widening_factor", "support_base_diameter", "support_base_height",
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
    // PrintConfig.cpp:1035
    def = this.options.get_mut("printable_area").expect("printable_area");
    def.gui_type = GUIType::Undefined;
    // PrintConfig.cpp:1068
    def = this.options.get_mut("bed_exclude_area").expect("bed_exclude_area");
    def.label = "Excluded bed area".to_string();
    def.tooltip = "Unprintable area in XY plane. For example, X1 Series printers use the front left corner to cut filament during filament change. The area is expressed as a polygon in the format \"XxY, XxY, ...\". It constrains material and model placement, but allows machine travel. Configure toolhead collision volumes separately for G-code checking and travel avoidance.".to_string();
    // PrintConfig.cpp:1116
    def = this.options.get_mut("elefant_foot_compensation").expect("elefant_foot_compensation");
    def.tooltip = "This shrinks the first layer on the build plate to compensate for elephant foot effect.".to_string();
    // PrintConfig.cpp:1148
    def = this.options.get_mut("layer_height").expect("layer_height");
    def.tooltip = "This is the height for each layer. Smaller layer heights give greater accuracy but longer printing time.".to_string();
    // PrintConfig.cpp:1156
    def = this.options.get_mut("printable_height").expect("printable_height");
    def.tooltip = "This is the maximum printable height which is limited by the height of the build area.".to_string();
    def.max = 214700.0;
    // PrintConfig.cpp:1165
    def = this.options.get_mut("extruder_printable_height").expect("extruder_printable_height");
    def.nullable = false;
    def.tooltip = "Maximum printable height of this extruder which is limited by mechanism of printer.".to_string();
    // PrintConfig.cpp:1185
    def = this.options.get_mut("preset_names").expect("preset_names");
    def.tooltip = "Names of presets related to the physical printer.".to_string();
    // PrintConfig.cpp:1216
    def = this.options.get_mut("print_host").expect("print_host");
    def.tooltip = "Orca Slicer can upload G-code files to a printer host. This field should contain the hostname, IP address or URL of the printer host instance. Print host behind HAProxy with basic auth enabled can be accessed by putting the user name and password into the URL in the following format: https://username:password@your-octopi-address/".to_string();
    // PrintConfig.cpp:1228
    def = this.options.get_mut("print_host_webui").expect("print_host_webui");
    def.tooltip = "Specify the URL of your device user interface if it's not same as print_host.".to_string();
    // PrintConfig.cpp:1235
    def = this.options.get_mut("printhost_apikey").expect("printhost_apikey");
    def.tooltip = "Orca Slicer can upload G-code files to a printer host. This field should contain the API Key or the password required for authentication.".to_string();
    // PrintConfig.cpp:1250
    def = this.options.get_mut("printhost_port").expect("printhost_port");
    def.tooltip = "Name of the printer.".to_string();
    // PrintConfig.cpp:1283
    def = this.options.get_mut("printhost_ssl_ignore_revoke").expect("printhost_ssl_ignore_revoke");
    def.tooltip = "Ignore HTTPS certificate revocation checks in the case of missing or offline distribution points. One may want to enable this option for self signed certificates if connection fails.".to_string();
    // PrintConfig.cpp:1338
    def = this.options.get_mut("reduce_crossing_wall").expect("reduce_crossing_wall");
    def.label = "Avoid crossing walls".to_string();
    def.tooltip = "This detours to avoid traveling across walls, which may cause blobs on the surface.".to_string();
    // PrintConfig.cpp:1345
    def = this.options.get_mut("max_travel_detour_distance").expect("max_travel_detour_distance");
    def.label = "Avoid crossing walls - Max detour length".to_string();
    def.tooltip = "Maximum detour distance for avoiding crossing wall: The printer won't detour if the detour distance is larger than this value. Detour length could be specified either as an absolute value or as percentage (for example 50%) of a direct travel path. A value of 0 will disable this.".to_string();
    // PrintConfig.cpp:1356
    def = this.options.get_mut("supertack_plate_temp").expect("supertack_plate_temp");
    def.tooltip = "This is the bed temperature for layers except for the first one. A value of 0 means the filament does not support printing on the Cool Plate SuperTack.".to_string();
    def.sidetext = "℃".to_string();
    // PrintConfig.cpp:1365
    def = this.options.get_mut("cool_plate_temp").expect("cool_plate_temp");
    def.tooltip = "This is the bed temperature for layers except for the first one. A value of 0 means the filament does not support printing on the Cool Plate.".to_string();
    def.sidetext = "℃".to_string();
    def.max = 300.0;
    // PrintConfig.cpp:1383
    def = this.options.get_mut("eng_plate_temp").expect("eng_plate_temp");
    def.tooltip = "This is the bed temperature for layers except for the first one. A value of 0 means the filament does not support printing on the Engineering Plate.".to_string();
    def.sidetext = "℃".to_string();
    def.max = 300.0;
    // PrintConfig.cpp:1392
    def = this.options.get_mut("hot_plate_temp").expect("hot_plate_temp");
    def.tooltip = "This is the bed temperature for layers except for the first one. A value of 0 means the filament does not support printing on the High Temp Plate.".to_string();
    def.sidetext = "℃".to_string();
    def.max = 300.0;
    // PrintConfig.cpp:1401
    def = this.options.get_mut("textured_plate_temp").expect("textured_plate_temp");
    def.tooltip = "This is the bed temperature for layers except for the first one. A value of 0 means the filament does not support printing on the Textured PEI Plate.".to_string();
    def.sidetext = "℃".to_string();
    def.max = 300.0;
    // PrintConfig.cpp:1410
    def = this.options.get_mut("supertack_plate_temp_initial_layer").expect("supertack_plate_temp_initial_layer");
    def.label = "First layer".to_string();
    def.full_label = "First layer bed temperature".to_string();
    def.tooltip = "This is the bed temperature of the first layer. A value of 0 means the filament does not support printing on the Cool Plate SuperTack.".to_string();
    def.sidetext = "℃".to_string();
    // PrintConfig.cpp:1419
    def = this.options.get_mut("cool_plate_temp_initial_layer").expect("cool_plate_temp_initial_layer");
    def.label = "First layer".to_string();
    def.full_label = "First layer bed temperature".to_string();
    def.tooltip = "This is the bed temperature of the first layer. A value of 0 means the filament does not support printing on the Cool Plate.".to_string();
    def.sidetext = "℃".to_string();
    // PrintConfig.cpp:1437
    def = this.options.get_mut("eng_plate_temp_initial_layer").expect("eng_plate_temp_initial_layer");
    def.label = "First layer".to_string();
    def.full_label = "First layer bed temperature".to_string();
    def.tooltip = "This is the bed temperature of the first layer. A value of 0 means the filament does not support printing on the Engineering Plate.".to_string();
    def.sidetext = "℃".to_string();
    def.max = 300.0;
    // PrintConfig.cpp:1446
    def = this.options.get_mut("hot_plate_temp_initial_layer").expect("hot_plate_temp_initial_layer");
    def.label = "First layer".to_string();
    def.full_label = "First layer bed temperature".to_string();
    def.tooltip = "This is the bed temperature of the first layer. A value of 0 means the filament does not support printing on the High Temp Plate.".to_string();
    def.sidetext = "℃".to_string();
    def.min = f32::MIN as f64;
    def.max = 300.0;
    // PrintConfig.cpp:1454
    def = this.options.get_mut("textured_plate_temp_initial_layer").expect("textured_plate_temp_initial_layer");
    def.label = "First layer".to_string();
    def.full_label = "First layer bed temperature".to_string();
    def.tooltip = "This is the bed temperature of the first layer. A value of 0 means the filament does not support printing on the Textured PEI Plate.".to_string();
    def.sidetext = "℃".to_string();
    def.max = 300.0;
    // PrintConfig.cpp:1463
    def = this.options.get_mut("curr_bed_type").expect("curr_bed_type");
    def.tooltip = "Plate types supported by the printer".to_string();
    def.enum_values = strings(&["Cool Plate", "Engineering Plate", "High Temp Plate", "Textured PEI Plate", "Textured Cool Plate", "Supertack Plate"]);
    def.enum_labels = strings(&["Smooth Cool Plate", "Engineering Plate", "Smooth High Temp Plate", "Textured PEI Plate", "Textured Cool Plate", "Cool Plate (SuperTack)"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::BedType>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::BedType>::with_value(enums::BedType::from_i32(1))));
    // PrintConfig.cpp:1530
    def = this.options.get_mut("before_layer_change_gcode").expect("before_layer_change_gcode");
    def.tooltip = "This G-code is inserted at every layer change before the Z lift.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:1539
    def = this.options.get_mut("bottom_shell_layers").expect("bottom_shell_layers");
    def.tooltip = "This is the number of solid layers of bottom shell, including the bottom surface layer. When the thickness calculated by this value is thinner than bottom shell thickness, the bottom shell layers will be increased.".to_string();
    def.sidetext = "layers".to_string();
    // PrintConfig.cpp:1550
    def = this.options.get_mut("bottom_shell_thickness").expect("bottom_shell_thickness");
    def.tooltip = "The number of bottom solid layers is increased when slicing if the thickness calculated by bottom shell layers is thinner than this value. This can avoid having too thin a shell when layer height is small. 0 means that this setting is disabled and the thickness of the bottom shell is determined simply by the number of bottom shell layers.".to_string();
    // PrintConfig.cpp:1559
    def = this.options.get_mut("bottom_color_penetration_layers").expect("bottom_color_penetration_layers");
    def.tooltip = "The number of layers, including the bottom surface layer, that take the color painted on a bottom surface. Set to 0 to use the bottom shell layers. A value larger than the bottom shell also colors the sparse infill above the painted area.".to_string();
    def.sidetext = "layers".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(0)));
    // PrintConfig.cpp:1599
    def = this.options.get_mut("enable_overhang_bridge_fan").expect("enable_overhang_bridge_fan");
    def.label = "Force cooling for overhangs and bridges".to_string();
    def.tooltip = "Enable this option to allow adjustment of the part cooling fan speed for specifically for overhangs, internal and external bridges. Setting the fan speed specifically for these features can improve overall print quality and reduce warping.".to_string();
    // PrintConfig.cpp:1606
    def = this.options.get_mut("overhang_fan_speed").expect("overhang_fan_speed");
    def.label = "Overhangs and external bridges fan speed".to_string();
    def.tooltip = "Use this part cooling fan speed when printing bridges or overhang walls with an overhang threshold that exceeds the value set in the 'Overhangs cooling threshold' parameter above. Increasing the cooling specifically for overhangs and bridges can improve the overall print quality of these features.\n\nPlease note, this fan speed is clamped on the lower end by the minimum fan speed threshold set above. It is also adjusted upwards up to the maximum fan speed threshold when the minimum layer time threshold is not met.".to_string();
    // PrintConfig.cpp:1619
    def = this.options.get_mut("overhang_fan_threshold").expect("overhang_fan_threshold");
    def.label = "Overhang cooling activation threshold".to_string();
    def.tooltip = "When the overhang exceeds this specified threshold, force the cooling fan to run at the 'Overhang Fan Speed' set below. This threshold is expressed as a percentage, indicating the portion of each line's width that is unsupported by the layer beneath it. Setting this value to 0% forces the cooling fan to run for all outer walls, regardless of the overhang degree.".to_string();
    // PrintConfig.cpp:1642
    def = this.options.get_mut("bridge_angle").expect("bridge_angle");
    def.label = "External bridge infill direction".to_string();
    def.tooltip = "External Bridging angle override.\nIf left to zero, the bridging angle will be calculated automatically for each specific bridge.\nOtherwise the provided angle will be used according to:\n - The absolute coordinates\n - The absolute coordinates + Model rotation: If Align directions to model is enabled\n - The optimal automatic angle + this value: If 'Relative Bridge Angle' is enabled\n\nUse 180° for zero absolute angle.".to_string();
    def.max = 180.0;
    // PrintConfig.cpp:1719
    def = this.options.get_mut("bridge_flow").expect("bridge_flow");
    def.label = "Bridge flow ratio".to_string();
    def.tooltip = "This value governs the thickness of the external (visible) bridge layer.\nValues above 1.0: Increase the amount of material while maintaining line spacing. This can improve line contact and strength.\nValues below 1.0: Reduce the amount of material while adjusting line spacing to maintain contact. This can improve sagging.\n\nThe actual bridge flow used is calculated by multiplying this value with the filament flow ratio, and if set, the object's flow ratio.".to_string();
    // PrintConfig.cpp:1758
    def = this.options.get_mut("top_solid_infill_flow_ratio").expect("top_solid_infill_flow_ratio");
    def.gui_type = GUIType::Undefined;
    def.category = "Advanced".to_string();
    def.tooltip = "This factor affects the amount of material for top solid infill. You can decrease it slightly to have smooth surface finish.\n\nThe actual top surface flow used is calculated by multiplying this value with the filament flow ratio, and if set, the object's flow ratio.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:1877
    def = this.options.get_mut("precise_outer_wall").expect("precise_outer_wall");
    def.tooltip = "Improve shell precision by adjusting outer wall spacing. This also improves layer consistency.\n\nNote: This option will be ignored for outer-inner or inner-outer-inner wall sequences.".to_string();
    def.mode = ConfigOptionMode::ComSimple;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:1906
    def = this.options.get_mut("only_one_wall_first_layer").expect("only_one_wall_first_layer");
    def.tooltip = "Use only one wall on first layer, to give more space to the bottom infill pattern.".to_string();
    // PrintConfig.cpp:1973
    def = this.options.get_mut("enable_overhang_speed").expect("enable_overhang_speed");
    def.label = "Slow down for overhangs".to_string();
    def.tooltip = "Enable this option to slow down when printing overhangs. The speeds for different overhang percentages are set below.".to_string();
    // PrintConfig.cpp:2005
    def = this.options.get_mut("overhang_1_4_speed").expect("overhang_1_4_speed");
    def.r#type = ConfigOptionType::CoFloatsOrPercents;
    def.sidetext = "mm/s or %".to_string();
    def.ratio_over = "outer_wall_speed".to_string();
    def.set_default_value(Box::new(ConfigOptionFloatsOrPercentsNullable::from_values(vec![FloatOrPercent::with(0.0, false)])));
    // PrintConfig.cpp:2018
    def = this.options.get_mut("overhang_2_4_speed").expect("overhang_2_4_speed");
    def.r#type = ConfigOptionType::CoFloatsOrPercents;
    def.sidetext = "mm/s or %".to_string();
    def.ratio_over = "outer_wall_speed".to_string();
    def.set_default_value(Box::new(ConfigOptionFloatsOrPercentsNullable::from_values(vec![FloatOrPercent::with(0.0, false)])));
    // PrintConfig.cpp:2031
    def = this.options.get_mut("overhang_3_4_speed").expect("overhang_3_4_speed");
    def.r#type = ConfigOptionType::CoFloatsOrPercents;
    def.sidetext = "mm/s or %".to_string();
    def.ratio_over = "outer_wall_speed".to_string();
    def.set_default_value(Box::new(ConfigOptionFloatsOrPercentsNullable::from_values(vec![FloatOrPercent::with(0.0, false)])));
    // PrintConfig.cpp:2044
    def = this.options.get_mut("overhang_4_4_speed").expect("overhang_4_4_speed");
    def.r#type = ConfigOptionType::CoFloatsOrPercents;
    def.sidetext = "mm/s or %".to_string();
    def.ratio_over = "outer_wall_speed".to_string();
    def.set_default_value(Box::new(ConfigOptionFloatsOrPercentsNullable::from_values(vec![FloatOrPercent::with(0.0, false)])));
    // PrintConfig.cpp:2057
    def = this.options.get_mut("bridge_speed").expect("bridge_speed");
    def.label = "External".to_string();
    def.tooltip = "Speed of the externally visible bridge extrusions.\n\nIn addition, if Slow down for curled perimeters is disabled, it will be the print speed of overhang walls that are supported by less than 13%, whether they are part of a bridge or an overhang.".to_string();
    def.min = 1.0;
    // PrintConfig.cpp:2081
    def = this.options.get_mut("brim_width").expect("brim_width");
    def.tooltip = "This is the distance from the model to the outermost brim line.".to_string();
    // PrintConfig.cpp:2130
    def = this.options.get_mut("brim_type").expect("brim_type");
    def.tooltip = "This controls the generation of the brim at outer and/or inner side of models. Auto means the brim width is analyzed and calculated automatically.".to_string();
    def.enum_values = strings(&["auto_brim", "brim_ears", "painted", "outer_only", "inner_only", "outer_and_inner", "no_brim", "leading_edge_only"]);
    def.enum_labels = strings(&["Auto", "Mouse ear", "Painted", "Outer brim only", "Inner brim only", "Outer and inner brim", "No-brim", "Leading edge only"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::BrimType>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::BrimType>::with_value(enums::BrimType::from_i32(0))));
    // PrintConfig.cpp:2155
    def = this.options.get_mut("brim_object_gap").expect("brim_object_gap");
    def.tooltip = "This creates a gap between the innermost brim line and the object and can make the brim easier to remove.".to_string();
    // PrintConfig.cpp:2227
    def = this.options.get_mut("compatible_printers").expect("compatible_printers");
    def.label = "Select printers".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:2234
    def = this.options.get_mut("upward_compatible_machine").expect("upward_compatible_machine");
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:2240
    def = this.options.get_mut("compatible_printers_condition").expect("compatible_printers_condition");
    def.label = "Condition".to_string();
    def.tooltip = "A Boolean expression using the configuration values of an active printer profile. If this expression evaluates to true, this profile is considered compatible with the active printer profile.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:2247
    def = this.options.get_mut("compatible_prints").expect("compatible_prints");
    def.label = "Select profiles".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:2253
    def = this.options.get_mut("compatible_prints_condition").expect("compatible_prints_condition");
    def.label = "Condition".to_string();
    def.tooltip = "A Boolean expression using the configuration values of an active print profile. If this expression evaluates to true, this profile is considered compatible with the active print profile.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:2278
    def = this.options.get_mut("print_sequence").expect("print_sequence");
    def.tooltip = "This determines the print sequence, allowing you to print layer-by-layer or object-by-object.".to_string();
    // PrintConfig.cpp:2318
    def = this.options.get_mut("slow_down_for_layer_cooling").expect("slow_down_for_layer_cooling");
    def.tooltip = "Enable this option to slow printing speed down to ensure that the final layer time is not shorter than the layer time threshold in \"Max fan speed threshold\", so that the layer can be cooled for a longer time. This can improve the quality for small details.".to_string();
    // PrintConfig.cpp:2323
    def = this.options.get_mut("default_acceleration").expect("default_acceleration");
    def.category = "Speed".to_string();
    def.tooltip = "This is the default acceleration for both normal printing and travel after the first layer.".to_string();
    // PrintConfig.cpp:2333
    def = this.options.get_mut("travel_acceleration").expect("travel_acceleration");
    def.category = "Speed".to_string();
    def.tooltip = "Acceleration of travel moves.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloatsNullable::from_values(vec![10000.0])));
    // PrintConfig.cpp:2343
    def = this.options.get_mut("initial_layer_travel_acceleration").expect("initial_layer_travel_acceleration");
    def.r#type = ConfigOptionType::CoFloatsOrPercents;
    def.label = "First layer travel".to_string();
    def.tooltip = "Travel acceleration of first layer.\nThe percentage value is relative to Travel Acceleration.".to_string();
    def.sidetext = "mm/s² or %".to_string();
    def.ratio_over = "travel_acceleration".to_string();
    def.set_default_value(Box::new(ConfigOptionFloatsOrPercentsNullable::from_values(vec![FloatOrPercent::with(100.0, true)])));
    // PrintConfig.cpp:2364
    def = this.options.get_mut("default_filament_profile").expect("default_filament_profile");
    def.tooltip = "Default filament profile when switching to this machine profile.".to_string();
    // PrintConfig.cpp:2370
    def = this.options.get_mut("default_print_profile").expect("default_print_profile");
    def.tooltip = "Default process profile when switching to this machine profile.".to_string();
    // PrintConfig.cpp:2376
    def = this.options.get_mut("activate_air_filtration").expect("activate_air_filtration");
    def.tooltip = "Activate for better air filtration.\nG-code command: M106 P3 S(0-255)".to_string();
    // PrintConfig.cpp:2395
    def = this.options.get_mut("during_print_exhaust_fan_speed").expect("during_print_exhaust_fan_speed");
    def.tooltip = "Speed of exhaust fan during printing. This speed will override the speed in filament custom G-code.".to_string();
    // PrintConfig.cpp:2404
    def = this.options.get_mut("complete_print_exhaust_fan_speed").expect("complete_print_exhaust_fan_speed");
    def.tooltip = "Speed of exhaust fan after printing completes.".to_string();
    // PrintConfig.cpp:2413
    def = this.options.get_mut("close_fan_the_first_x_layers").expect("close_fan_the_first_x_layers");
    def.label = "No cooling for the first".to_string();
    def.tooltip = "Turn off all cooling fans for the first few layers. This can be used to improve build plate adhesion.".to_string();
    def.max = 1000.0;
    // PrintConfig.cpp:2423
    def = this.options.get_mut("bridge_no_support").expect("bridge_no_support");
    def.tooltip = "This disables supporting bridges, which decreases the amount of support required. Bridges can usually be printed directly without support over a reasonable distance.".to_string();
    // PrintConfig.cpp:2430
    def = this.options.get_mut("thick_bridges").expect("thick_bridges");
    def.label = "Thick external bridges".to_string();
    def.tooltip = "If enabled, bridge extrusion uses a line height equal to the nozzle diameter.\nThis increases bridge strength and reliability, allowing longer spans, but may worsen appearance.\nIf disabled, bridges may look better but are generally reliable only for shorter spans.".to_string();
    // PrintConfig.cpp:2508
    def = this.options.get_mut("max_bridge_length").expect("max_bridge_length");
    def.tooltip = "This is the maximum length of bridges that don't need support. Set it to 0 if you want all bridges to be supported, and set it to a very large value if you don't want any bridges to be supported.".to_string();
    // PrintConfig.cpp:2517
    def = this.options.get_mut("machine_end_gcode").expect("machine_end_gcode");
    def.tooltip = "Add end G-code when finishing the entire print.".to_string();
    // PrintConfig.cpp:2526
    def = this.options.get_mut("printing_by_object_gcode").expect("printing_by_object_gcode");
    def.label = "Between Object G-code".to_string();
    def.tooltip = "Insert G-code between objects. This parameter will only come into effect when you print your models object by object.".to_string();
    // PrintConfig.cpp:2535
    def = this.options.get_mut("filament_end_gcode").expect("filament_end_gcode");
    def.tooltip = "Add end G-code when finishing the printing of this filament.".to_string();
    // PrintConfig.cpp:2544
    def = this.options.get_mut("ensure_vertical_shell_thickness").expect("ensure_vertical_shell_thickness");
    def.tooltip = "Add solid infill near sloping surfaces to guarantee the vertical shell thickness (top+bottom solid layers)\nNone: No solid infill will be added anywhere. Caution: Use this option carefully if your model has sloped surfaces\nCritical Only: Avoid adding solid infill for walls\nModerate: Add solid infill for heavily sloping surfaces only\nAll: Add solid infill for all suitable sloping surfaces\nDefault value is All.".to_string();
    def.enum_values = strings(&["none", "ensure_critical_only", "ensure_moderate", "ensure_all"]);
    def.enum_labels = strings(&["None", "Critical Only", "Moderate", "All"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::EnsureVerticalShellThickness>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::EnsureVerticalShellThickness>::with_value(enums::EnsureVerticalShellThickness::from_i32(3))));
    // PrintConfig.cpp:2563
    def = this.options.get_mut("top_surface_pattern").expect("top_surface_pattern");
    def.tooltip = "This is the line pattern for top surface infill.".to_string();
    def.enum_values = strings(&["monotonic", "monotonicline", "rectilinear", "alignedrectilinear", "concentric", "spiralinset", "hilbertcurve", "archimedeanchords", "octagramspiral"]);
    def.enum_labels = strings(&["Monotonic", "Monotonic line", "Rectilinear", "Aligned Rectilinear", "Concentric", "Spiral Inset", "Hilbert Curve", "Archimedean Chords", "Octagram Spiral"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::InfillPattern>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::InfillPattern>::with_value(enums::InfillPattern::from_i32(1))));
    // PrintConfig.cpp:2588
    def = this.options.get_mut("top_surface_density").expect("top_surface_density");
    def.tooltip = "Density of top surface layer. A value of 100% creates a fully solid, smooth top layer. Reducing this value results in a textured top surface, according to the chosen top surface pattern. A value of 0% will result in only the walls on the top layer being created. Intended for aesthetic or functional purposes, not to fix issues such as over-extrusion.".to_string();
    def.mode = ConfigOptionMode::ComSimple;
    // PrintConfig.cpp:2641
    def = this.options.get_mut("bottom_surface_pattern").expect("bottom_surface_pattern");
    def.tooltip = "This is the line pattern of bottom surface infill, not including bridge infill.".to_string();
    def.enum_values = strings(&["monotonic", "monotonicline", "rectilinear", "alignedrectilinear", "concentric", "spiralinset", "hilbertcurve", "archimedeanchords", "octagramspiral"]);
    def.enum_labels = strings(&["Monotonic", "Monotonic line", "Rectilinear", "Aligned Rectilinear", "Concentric", "Spiral Inset", "Hilbert Curve", "Archimedean Chords", "Octagram Spiral"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::InfillPattern>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::InfillPattern>::with_value(enums::InfillPattern::from_i32(0))));
    // PrintConfig.cpp:2650
    def = this.options.get_mut("bottom_surface_density").expect("bottom_surface_density");
    def.tooltip = "Density of the bottom surface layer. Intended for aesthetic or functional purposes, not to fix issues such as over-extrusion.\nWARNING: Lowering this value may negatively affect bed adhesion.".to_string();
    def.mode = ConfigOptionMode::ComSimple;
    // PrintConfig.cpp:2695
    def = this.options.get_mut("internal_solid_infill_pattern").expect("internal_solid_infill_pattern");
    def.enum_values = strings(&["monotonic", "monotonicline", "rectilinear", "alignedrectilinear", "concentric", "spiralinset", "hilbertcurve", "archimedeanchords", "octagramspiral"]);
    def.enum_labels = strings(&["Monotonic", "Monotonic line", "Rectilinear", "Aligned Rectilinear", "Concentric", "Spiral Inset", "Hilbert Curve", "Archimedean Chords", "Octagram Spiral"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::InfillPattern>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::InfillPattern>::with_value(enums::InfillPattern::from_i32(0))));
    // PrintConfig.cpp:2704
    def = this.options.get_mut("outer_wall_line_width").expect("outer_wall_line_width");
    def.r#type = ConfigOptionType::CoFloatOrPercent;
    def.tooltip = "Line width of outer wall. If expressed as a %, it will be computed over the nozzle diameter.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "nozzle_diameter".to_string();
    def.max = 1000.0;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(0.0, false)));
    // PrintConfig.cpp:2716
    def = this.options.get_mut("outer_wall_speed").expect("outer_wall_speed");
    def.tooltip = "This is the printing speed for the outer walls of parts. These are generally printed slower than inner walls for higher quality.".to_string();
    def.min = 1.0;
    // PrintConfig.cpp:2726
    def = this.options.get_mut("small_perimeter_speed").expect("small_perimeter_speed");
    def.tooltip = "This separate setting will affect the speed of perimeters having radius <= small_perimeter_threshold (usually holes). If expressed as percentage (for example: 80%) it will be calculated on the outer wall speed setting above.".to_string();
    def.min = 1.0;
    // PrintConfig.cpp:2739
    def = this.options.get_mut("small_perimeter_threshold").expect("small_perimeter_threshold");
    def.label = "Small perimeters threshold".to_string();
    def.tooltip = "This sets the threshold for small perimeter length. Default threshold is 0mm.".to_string();
    // PrintConfig.cpp:2770
    def = this.options.get_mut("wall_sequence").expect("wall_sequence");
    def.label = "Walls printing order".to_string();
    def.tooltip = "Print sequence of the internal (inner) and external (outer) walls.\n\nUse Inner/Outer for best overhangs. This is because the overhanging walls can adhere to a neighbouring perimeter while printing. However, this option results in slightly reduced surface quality as the external perimeter is deformed by being squashed to the internal perimeter.\n\nUse Inner/Outer/Inner for the best external surface finish and dimensional accuracy as the external wall is printed undisturbed from an internal perimeter. However, overhang performance will reduce as there is no internal perimeter to print the external wall against. This option requires a minimum of 3 walls to be effective as it prints the internal walls from the 3rd perimeter onwards first, then the external perimeter and, finally, the first internal perimeter. This option is recommended over the Outer/Inner option in most cases.\n\nUse Outer/Inner for the same external wall quality and dimensional accuracy benefits of Inner/Outer/Inner option. However, the Z seams will appear less consistent as the first extrusion of a new layer starts on a visible surface.".to_string();
    def.enum_labels = strings(&["Inner/Outer", "Outer/Inner", "Inner/Outer/Inner"]);
    // PrintConfig.cpp:2793
    def = this.options.get_mut("is_infill_first").expect("is_infill_first");
    def.tooltip = "Order of wall/infill. When the tickbox is unchecked the walls are printed first, which works best in most cases.\n\nPrinting infill first may help with extreme overhangs as the walls have the neighbouring infill to adhere to. However, the infill will slightly push out the printed walls where it is attached to them, resulting in a worse external surface finish. It can also cause the infill to shine through the external surfaces of the part.".to_string();
    // PrintConfig.cpp:2812
    def = this.options.get_mut("extruder").expect("extruder");
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:2837
    def = this.options.get_mut("extruder_clearance_height_to_rod").expect("extruder_clearance_height_to_rod");
    def.tooltip = "Distance from the nozzle tip to the lower rod. Used for collision avoidance in by-object printing.".to_string();
    // PrintConfig.cpp:2846
    def = this.options.get_mut("extruder_clearance_height_to_lid").expect("extruder_clearance_height_to_lid");
    def.tooltip = "Distance from the nozzle tip to the lid. Used for collision avoidance in by-object printing.".to_string();
    // PrintConfig.cpp:2862
    def = this.options.get_mut("nozzle_height").expect("nozzle_height");
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(2.5)));
    // PrintConfig.cpp:2917
    def = this.options.get_mut("extruder_colour").expect("extruder_colour");
    def.tooltip = "Only used as a visual help on UI.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:2925
    def = this.options.get_mut("extruder_offset").expect("extruder_offset");
    def.min = f32::MIN as f64;
    def.max = f32::MAX as f64;
    // PrintConfig.cpp:2935
    def = this.options.get_mut("filament_flow_ratio").expect("filament_flow_ratio");
    def.tooltip = "The material may have volumetric change after switching between molten and crystalline states. This setting changes all extrusion flow of this filament in G-code proportionally. The recommended value range is between 0.95 and 1.05. You may be able to tune this value to get a nice flat surface if there is slight overflow or underflow.".to_string();
    def.min = 0.0;
    // PrintConfig.cpp:2947
    def = this.options.get_mut("print_flow_ratio").expect("print_flow_ratio");
    def.label = "Flow ratio".to_string();
    def.tooltip = "The material may have volumetric change after switching between molten and crystalline states. This setting changes all extrusion flow of this filament in G-code proportionally. The recommended value range is between 0.95 and 1.05. You may be able to tune this value to get a nice flat surface if there is slight overflow or underflow.\n\nThe final object flow ratio is this value multiplied by the filament flow ratio.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:2960
    def = this.options.get_mut("enable_pressure_advance").expect("enable_pressure_advance");
    def.tooltip = "Enable pressure advance, auto calibration result will be overwritten once enabled.".to_string();
    // PrintConfig.cpp:2965
    def = this.options.get_mut("pressure_advance").expect("pressure_advance");
    def.tooltip = "Pressure advance (Klipper) AKA Linear advance factor (Marlin).".to_string();
    // PrintConfig.cpp:3032
    def = this.options.get_mut("line_width").expect("line_width");
    def.r#type = ConfigOptionType::CoFloatOrPercent;
    def.tooltip = "Default line width if other line widths are set to 0. If expressed as a %, it will be computed over the nozzle diameter.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "nozzle_diameter".to_string();
    def.max = 1000.0;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(0.0, false)));
    // PrintConfig.cpp:3044
    def = this.options.get_mut("reduce_fan_stop_start_freq").expect("reduce_fan_stop_start_freq");
    def.tooltip = "Enabling this setting means that part cooling fan will never stop entirely and will instead run at least at minimum speed to reduce the frequency of starting and stopping.".to_string();
    // PrintConfig.cpp:3058
    def = this.options.get_mut("fan_cooling_layer_time").expect("fan_cooling_layer_time");
    def.r#type = ConfigOptionType::CoFloats;
    def.tooltip = "The part cooling fan will be enabled for layers where the estimated time is shorter than this value. Fan speed is interpolated between the minimum and maximum fan speeds according to layer printing time.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![60.0])));
    // PrintConfig.cpp:3067
    def = this.options.get_mut("default_filament_colour").expect("default_filament_colour");
    def.tooltip = "Default filament color.\nRight click to reset value to system default.".to_string();
    // PrintConfig.cpp:3075
    def = this.options.get_mut("filament_colour").expect("filament_colour");
    def.tooltip = "Only used as a visual help on UI.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionStrings::from_values(vec!["#F2754E".to_string()])));
    // PrintConfig.cpp:3083
    def = this.options.get_mut("filament_notes").expect("filament_notes");
    def.r#type = ConfigOptionType::CoStrings;
    def.set_default_value(Box::new(ConfigOptionStrings::from_values(vec!["".to_string()])));
    // PrintConfig.cpp:3101
    def = this.options.get_mut("required_nozzle_HRC").expect("required_nozzle_HRC");
    def.tooltip = "Minimum HRC of nozzle required to print the filament. A value of 0 means no checking of the nozzle's HRC.".to_string();
    // PrintConfig.cpp:3109
    def = this.options.get_mut("filament_map").expect("filament_map");
    def.tooltip = "Filament map to extruder.".to_string();
    // PrintConfig.cpp:3136
    def = this.options.get_mut("physical_extruder_map").expect("physical_extruder_map");
    def.tooltip = "Map the logical extruder to physical extruder.".to_string();
    // PrintConfig.cpp:3143
    def = this.options.get_mut("filament_map_mode").expect("filament_map_mode");
    def.tooltip = "Filament mapping mode used as plate param.".to_string();
    def.enum_labels = strings(&["Auto For Flush", "Auto For Match", "Manual", "Nozzle Manual", "Default"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::FilamentMapMode>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::FilamentMapMode>::with_value(enums::FilamentMapMode::from_i32(0))));
    // PrintConfig.cpp:3169
    def = this.options.get_mut("filament_flush_temp").expect("filament_flush_temp");
    def.tooltip = "Temperature when flushing filament. 0 indicates the upper bound of the recommended nozzle temperature range.".to_string();
    def.sidetext = "℃".to_string();
    def.max = 1500.0;
    // PrintConfig.cpp:3182
    def = this.options.get_mut("filament_flush_temp_fast").expect("filament_flush_temp_fast");
    def.sidetext = "℃".to_string();
    def.max = 1500.0;
    // PrintConfig.cpp:3192
    def = this.options.get_mut("filament_flush_volumetric_speed").expect("filament_flush_volumetric_speed");
    def.tooltip = "Volumetric speed when flushing filament. 0 indicates the max volumetric speed.".to_string();
    // PrintConfig.cpp:3202
    def = this.options.get_mut("filament_max_volumetric_speed").expect("filament_max_volumetric_speed");
    def.nullable = false;
    def.tooltip = "This setting is the volume of filament that can be melted and extruded per second. Printing speed is limited by max volumetric speed, in case of too high and unreasonable speed setting. This value cannot be zero.".to_string();
    def.max = f32::MAX as f64;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![2.0])));
    // PrintConfig.cpp:3210
    def = this.options.get_mut("machine_load_filament_time").expect("machine_load_filament_time");
    def.tooltip = "Time to load new filament when switch filament. It's usually applicable for single-extruder multi-material machines. For tool changers or multi-tool machines, it's typically 0. For statistics only.".to_string();
    // PrintConfig.cpp:3219
    def = this.options.get_mut("machine_unload_filament_time").expect("machine_unload_filament_time");
    def.tooltip = "Time to unload old filament when switch filament. It's usually applicable for single-extruder multi-material machines. For tool changers or multi-tool machines, it's typically 0. For statistics only.".to_string();
    // PrintConfig.cpp:3241
    def = this.options.get_mut("bed_temperature_formula").expect("bed_temperature_formula");
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionEnum::<core::BedTempFormula>::with_value(core::BedTempFormula::from_i32(1))));
    // PrintConfig.cpp:3256
    def = this.options.get_mut("filament_diameter").expect("filament_diameter");
    def.tooltip = "Filament diameter is used to calculate extrusion variables in G-code, so it is important that this is accurate and precise.".to_string();
    // PrintConfig.cpp:3295
    def = this.options.get_mut("filament_adaptive_volumetric_speed").expect("filament_adaptive_volumetric_speed");
    def.tooltip = "When enabled, the extrusion flow is limited by the smaller of the fitted value (calculated from line width and layer height) and the user-defined maximum flow. When disabled, only the user-defined maximum flow is applied.\n\nNote: Experimental and incomplete feature imported from BBS. Functional for some profiles that already have the variable saved.".to_string();
    def.mode = ConfigOptionMode::ComDevelop;
    // PrintConfig.cpp:3309
    def = this.options.get_mut("filament_shrink").expect("filament_shrink");
    def.label = "Shrinkage (XY)".to_string();
    def.tooltip = "Enter the shrinkage percentage that the filament will get after cooling (94% if you measure 94mm instead of 100mm). The part will be scaled in XY to compensate. For multi-material prints, ensure filament shrinkage matches across all used filaments.\nBe sure to allow enough space between objects, as this compensation is done after the checks.".to_string();
    def.min = 50.0;
    def.max = 150.0;
    // PrintConfig.cpp:3334
    def = this.options.get_mut("filament_adhesiveness_category").expect("filament_adhesiveness_category");
    def.tooltip = "Filament category.".to_string();
    // PrintConfig.cpp:3415
    def = this.options.get_mut("filament_minimal_purge_on_wipe_tower").expect("filament_minimal_purge_on_wipe_tower");
    def.tooltip = "After a tool change, the exact position of the newly loaded filament inside the nozzle may not be known, and the filament pressure is likely not yet stable. Before purging the print head into an infill or a sacrificial object, Orca Slicer will always prime this amount of material into the wipe tower to produce successive infill or sacrificial object extrusions reliably.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:3426
    def = this.options.get_mut("filament_cooling_before_tower").expect("filament_cooling_before_tower");
    def.tooltip = "Temperature drop before entering the wipe tower.".to_string();
    def.sidetext = "℃".to_string();
    // PrintConfig.cpp:3434
    def = this.options.get_mut("filament_tower_interface_pre_extrusion_dist").expect("filament_tower_interface_pre_extrusion_dist");
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:3442
    def = this.options.get_mut("filament_tower_interface_pre_extrusion_length").expect("filament_tower_interface_pre_extrusion_length");
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:3450
    def = this.options.get_mut("filament_tower_ironing_area").expect("filament_tower_ironing_area");
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:3458
    def = this.options.get_mut("filament_tower_interface_purge_volume").expect("filament_tower_interface_purge_volume");
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:3466
    def = this.options.get_mut("filament_tower_interface_print_temp").expect("filament_tower_interface_print_temp");
    def.sidetext = "℃".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:3513
    def = this.options.get_mut("filament_density").expect("filament_density");
    def.tooltip = "Filament density, for statistical purposes only.".to_string();
    // PrintConfig.cpp:3521
    def = this.options.get_mut("filament_type").expect("filament_type");
    def.tooltip = "Filament material type".to_string();
    def.enum_values = strings(&["ABS", "ABS-CF", "ABS-GF", "ASA", "ASA-CF", "ASA-GF", "ASA-AERO", "BVOH", "CoPE", "EVA", "FLEX", "HIPS", "PA", "PA-CF", "PA-GF", "PA6", "PA6-CF", "PA6-GF", "PA11", "PA11-CF", "PA11-GF", "PA12", "PA12-CF", "PA12-GF", "PAHT", "PAHT-CF", "PAHT-GF", "PC", "PC-ABS", "PC-CF", "PC-PBT", "PCL", "PCTG", "PE", "PE-CF", "PE-GF", "PEI-1010", "PEI-1010-CF", "PEI-1010-GF", "PEI-9085", "PEI-9085-CF", "PEI-9085-GF", "PEEK", "PEEK-CF", "PEEK-GF", "PEKK", "PEKK-CF", "PES", "PET", "PET-CF", "PET-GF", "PETG", "PETG-CF", "PETG-GF", "PHA", "PI", "PLA", "PLA-AERO", "PLA-CF", "POM", "PP", "PP-CF", "PP-GF", "PPA-CF", "PPA-GF", "PPS", "PPS-CF", "PPSU", "PSU", "PVA", "PVB", "PVDF", "SBS", "TPI", "TPS", "TPU"]);
    // PrintConfig.cpp:3535
    def = this.options.get_mut("filament_soluble").expect("filament_soluble");
    def.tooltip = "Soluble material is commonly used to print supports and support interfaces.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:3541
    def = this.options.get_mut("filament_change_length").expect("filament_change_length");
    def.label = "Filament ramming length".to_string();
    // PrintConfig.cpp:3549
    def = this.options.get_mut("filament_is_support").expect("filament_is_support");
    def.tooltip = "Support material is commonly used to print supports and support interfaces.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:3615
    def = this.options.get_mut("filament_printable").expect("filament_printable");
    def.tooltip = "The filament is printable in extruder.".to_string();
    // PrintConfig.cpp:3625
    def = this.options.get_mut("filament_extruder_compatibility").expect("filament_extruder_compatibility");
    def.tooltip = "A single 32-bit int encoding the compatibility level of a filament across all extruders (up to 10). Every 3 bits represent one extruder (bits [3*i, 3*i+2] for extruder i). 0: printable, 1: error, 2: critical warning, 3: warning, 4-7: reserved.".to_string();
    // PrintConfig.cpp:3634
    def = this.options.get_mut("temperature_vitrification").expect("temperature_vitrification");
    def.tooltip = "The material softens at this temperature, so when the bed temperature is equal to or greater than this, it's highly recommended to open the front door and/or remove the upper glass to avoid clogs.".to_string();
    def.sidetext = "℃".to_string();
    // PrintConfig.cpp:3641
    def = this.options.get_mut("filament_cost").expect("filament_cost");
    def.tooltip = "Filament price, for statistical purposes only.".to_string();
    // PrintConfig.cpp:3665
    def = this.options.get_mut("filament_vendor").expect("filament_vendor");
    def.tooltip = "Vendor of filament. For show only.".to_string();
    // PrintConfig.cpp:3672
    def = this.options.get_mut("infill_direction").expect("infill_direction");
    def.label = "Sparse infill direction".to_string();
    def.tooltip = "This is the angle for sparse infill pattern, which controls the start or main direction of lines.".to_string();
    // PrintConfig.cpp:3712
    def = this.options.get_mut("sparse_infill_density").expect("sparse_infill_density");
    def.tooltip = "Density of internal sparse infill, 100% turns all sparse infill into solid infill and internal solid infill pattern will be used.".to_string();
    // PrintConfig.cpp:3740
    def = this.options.get_mut("fill_multiline").expect("fill_multiline");
    def.label = "Fill Multiline".to_string();
    def.max = 10.0;
    // PrintConfig.cpp:3829
    def = this.options.get_mut("sparse_infill_pattern").expect("sparse_infill_pattern");
    def.tooltip = "This is the line pattern for internal sparse infill.".to_string();
    def.enum_values = strings(&["rectilinear", "alignedrectilinear", "zigzag", "crosszag", "lockedzag", "line", "grid", "triangles", "tri-hexagon", "cubic", "adaptivecubic", "quartercubic", "supportcubic", "lightning", "honeycomb", "3dhoneycomb", "lateral-honeycomb", "lateral-lattice", "crosshatch", "tpmsd", "tpmsfk", "gyroid", "concentric", "hilbertcurve", "archimedeanchords", "octagramspiral"]);
    def.enum_labels = strings(&["Rectilinear", "Aligned Rectilinear", "Zig Zag", "Cross Zag", "Locked Zag", "Line", "Grid", "Triangles", "Tri-hexagon", "Cubic", "Adaptive Cubic", "Quarter Cubic", "Support Cubic", "Lightning", "Honeycomb", "3D Honeycomb", "Lateral Honeycomb", "Lateral Lattice", "Cross Hatch", "TPMS-D", "TPMS-FK", "Gyroid", "Concentric", "Hilbert Curve", "Archimedean Chords", "Octagram Spiral"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::InfillPattern>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::InfillPattern>::with_value(enums::InfillPattern::from_i32(20))));
    // PrintConfig.cpp:3899
    def = this.options.get_mut("top_surface_acceleration").expect("top_surface_acceleration");
    def.category = "Speed".to_string();
    def.tooltip = "This is the acceleration of top surface infill. Using a lower value may improve top surface quality.".to_string();
    // PrintConfig.cpp:3909
    def = this.options.get_mut("outer_wall_acceleration").expect("outer_wall_acceleration");
    def.category = "Speed".to_string();
    def.tooltip = "Acceleration of outer wall: using a lower value can improve quality.".to_string();
    // PrintConfig.cpp:3919
    def = this.options.get_mut("inner_wall_acceleration").expect("inner_wall_acceleration");
    def.category = "Speed".to_string();
    def.tooltip = "Acceleration of inner walls.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloatsNullable::from_values(vec![10000.0])));
    // PrintConfig.cpp:3929
    def = this.options.get_mut("sparse_infill_acceleration").expect("sparse_infill_acceleration");
    def.category = "Speed".to_string();
    // PrintConfig.cpp:3951
    def = this.options.get_mut("initial_layer_acceleration").expect("initial_layer_acceleration");
    def.label = "First layer".to_string();
    def.category = "Speed".to_string();
    def.tooltip = "This is the printing acceleration for the first layer. Using limited acceleration can improve build plate adhesion.".to_string();
    // PrintConfig.cpp:3961
    def = this.options.get_mut("accel_to_decel_enable").expect("accel_to_decel_enable");
    def.category = "Speed".to_string();
    def.tooltip = "Klipper's max_accel_to_decel will be adjusted automatically.".to_string();
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:3968
    def = this.options.get_mut("accel_to_decel_factor").expect("accel_to_decel_factor");
    def.category = "Speed".to_string();
    def.tooltip = "Klipper's max_accel_to_decel will be adjusted to this % of acceleration.".to_string();
    // PrintConfig.cpp:3979
    def = this.options.get_mut("default_jerk").expect("default_jerk");
    def.r#type = ConfigOptionType::CoFloats;
    def.nullable = true;
    def.category = "Speed".to_string();
    def.tooltip = "Default jerk.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloatsNullable::from_values(vec![0.0])));
    // PrintConfig.cpp:4000
    def = this.options.get_mut("outer_wall_jerk").expect("outer_wall_jerk");
    def.r#type = ConfigOptionType::CoFloats;
    def.nullable = true;
    def.category = "Speed".to_string();
    def.tooltip = "Jerk of outer walls.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloatsNullable::from_values(vec![9.0])));
    // PrintConfig.cpp:4010
    def = this.options.get_mut("inner_wall_jerk").expect("inner_wall_jerk");
    def.r#type = ConfigOptionType::CoFloats;
    def.nullable = true;
    def.category = "Speed".to_string();
    def.tooltip = "Jerk of inner walls.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloatsNullable::from_values(vec![9.0])));
    // PrintConfig.cpp:4020
    def = this.options.get_mut("top_surface_jerk").expect("top_surface_jerk");
    def.r#type = ConfigOptionType::CoFloats;
    def.nullable = true;
    def.category = "Speed".to_string();
    def.tooltip = "Jerk for top surface.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloatsNullable::from_values(vec![9.0])));
    // PrintConfig.cpp:4030
    def = this.options.get_mut("infill_jerk").expect("infill_jerk");
    def.r#type = ConfigOptionType::CoFloats;
    def.nullable = true;
    def.category = "Speed".to_string();
    def.tooltip = "Jerk for infill.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloatsNullable::from_values(vec![9.0])));
    // PrintConfig.cpp:4040
    def = this.options.get_mut("initial_layer_jerk").expect("initial_layer_jerk");
    def.r#type = ConfigOptionType::CoFloats;
    def.nullable = true;
    def.category = "Speed".to_string();
    def.tooltip = "Jerk for the first layer.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloatsNullable::from_values(vec![9.0])));
    // PrintConfig.cpp:4050
    def = this.options.get_mut("travel_jerk").expect("travel_jerk");
    def.r#type = ConfigOptionType::CoFloats;
    def.nullable = true;
    def.category = "Speed".to_string();
    def.tooltip = "Jerk for travel.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloatsNullable::from_values(vec![12.0])));
    // PrintConfig.cpp:4070
    def = this.options.get_mut("initial_layer_line_width").expect("initial_layer_line_width");
    def.r#type = ConfigOptionType::CoFloatOrPercent;
    def.label = "First layer".to_string();
    def.tooltip = "Line width of the first layer. If expressed as a %, it will be computed over the nozzle diameter.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "nozzle_diameter".to_string();
    def.max = 1000.0;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(0.0, false)));
    // PrintConfig.cpp:4082
    def = this.options.get_mut("initial_layer_print_height").expect("initial_layer_print_height");
    def.label = "First layer height".to_string();
    def.tooltip = "Height of the first layer. Making the first layer height thicker can improve build plate adhesion.".to_string();
    // PrintConfig.cpp:4098
    def = this.options.get_mut("initial_layer_speed").expect("initial_layer_speed");
    def.label = "First layer".to_string();
    def.tooltip = "This is the speed for the walls and brim of the first layer.".to_string();
    def.min = 1.0;
    // PrintConfig.cpp:4107
    def = this.options.get_mut("initial_layer_infill_speed").expect("initial_layer_infill_speed");
    def.label = "First layer infill".to_string();
    def.tooltip = "This is the speed for the first layer except for walls and brim, such as infill, gap fill and support.".to_string();
    // PrintConfig.cpp:4137
    def = this.options.get_mut("nozzle_temperature_initial_layer").expect("nozzle_temperature_initial_layer");
    def.nullable = false;
    def.label = "First layer".to_string();
    def.full_label = "First layer nozzle temperature".to_string();
    def.tooltip = "Nozzle temperature for printing the first layer with this filament".to_string();
    def.sidetext = "℃".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![200])));
    // PrintConfig.cpp:4146
    def = this.options.get_mut("full_fan_speed_layer").expect("full_fan_speed_layer");
    def.tooltip = "Fan speed will be ramped up linearly from zero at layer \"close_fan_the_first_x_layers\" to maximum at layer \"full_fan_speed_layer\". \"full_fan_speed_layer\" will be ignored if lower than \"close_fan_the_first_x_layers\", in which case the fan will be running at maximum allowed speed at layer \"close_fan_the_first_x_layers\" + 1.".to_string();
    def.sidetext = "layer".to_string();
    def.max = 1000.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:4200
    def = this.options.get_mut("ironing_fan_speed").expect("ironing_fan_speed");
    def.tooltip = "This part cooling fan speed is applied when ironing. Setting this parameter to a lower than regular speed reduces possible nozzle clogging due to the low volumetric flow rate, making the interface smoother.\nSet to -1 to disable it.".to_string();
    // PrintConfig.cpp:4259
    def = this.options.get_mut("fuzzy_skin").expect("fuzzy_skin");
    def.label = "Fuzzy skin".to_string();
    def.tooltip = "This setting makes the toolhead randomly jitter while printing walls so that the surface has a rough textured look. This setting controls the fuzzy position.".to_string();
    def.enum_values = strings(&["none", "external", "hole", "all", "allwalls", "disabled_fuzzy"]);
    def.enum_labels = strings(&["Painted only", "Contour", "Hole", "Contour and hole", "All walls", "Disabled"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::FuzzySkinType>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::FuzzySkinType>::with_value(enums::FuzzySkinType::from_i32(5))));
    // PrintConfig.cpp:4279
    def = this.options.get_mut("fuzzy_skin_thickness").expect("fuzzy_skin_thickness");
    def.tooltip = "The width of jittering: it’s recommended to keep this lower than the outer wall line width.".to_string();
    def.max = 2.0;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.2)));
    // PrintConfig.cpp:4289
    def = this.options.get_mut("fuzzy_skin_point_distance").expect("fuzzy_skin_point_distance");
    def.tooltip = "The average distance between the random points introduced on each line segment.".to_string();
    def.min = 0.01;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.30000001192092896)));
    // PrintConfig.cpp:4306
    def = this.options.get_mut("fuzzy_skin_mode").expect("fuzzy_skin_mode");
    def.tooltip = "Fuzzy skin generation mode. Works only with Arachne!\nDisplacement: Сlassic mode when the pattern is formed by shifting the nozzle sideways from the original path.\nExtrusion: The mode when the pattern formed by the amount of extruded plastic. This is the fast and straight algorithm without unnecessary nozzle shake that gives a smooth pattern. But it is more useful for forming loose walls in the entire they array.\nCombined: Joint mode [Displacement] + [Extrusion]. The appearance of the walls is similar to [Displacement] Mode, but it leaves no pores between the perimeters.\n\nAttention! The [Extrusion] and [Combined] modes works only the fuzzy_skin_thickness parameter not more than the thickness of printed loop. At the same time, the width of the extrusion for a particular layer should also not be below a certain level. It is usually equal 15-25% of a layer height. Therefore, the maximum fuzzy skin thickness with a perimeter width of 0.4 mm and a layer height of 0.2 mm will be 0.4-(0.2*0.25)=±0.35mm! If you enter a higher parameter than this, the error Flow::spacing() will displayed, and the model will not be sliced. You can choose this number until this error is repeated.".to_string();
    // PrintConfig.cpp:4330
    def = this.options.get_mut("fuzzy_skin_noise_type").expect("fuzzy_skin_noise_type");
    def.tooltip = "Noise type to use for fuzzy skin generation:\nClassic: Classic uniform random noise.\nPerlin: Perlin noise, which gives a more consistent texture.\nBillow: Similar to perlin noise, but clumpier.\nRidged Multifractal: Ridged noise with sharp, jagged features. Creates marble-like textures.\nVoronoi: Divides the surface into voronoi cells, and displaces each one by a random amount. Creates a patchwork texture.\nRipple: Uniform ripple pattern that ripples left and right of the original path. Repeating pattern, woven appearance.".to_string();
    def.enum_values = strings(&["classic", "perlin", "billow", "ridgedmulti", "voronoi", "ripple"]);
    def.enum_labels = strings(&["Classic", "Perlin", "Billow", "Ridged Multifractal", "Voronoi", "Ripple"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::NoiseType>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::NoiseType>::with_value(enums::NoiseType::from_i32(0))));
    // PrintConfig.cpp:4366
    def = this.options.get_mut("fuzzy_skin_octaves").expect("fuzzy_skin_octaves");
    def.label = "Fuzzy Skin Noise Octaves".to_string();
    // PrintConfig.cpp:4417
    def = this.options.get_mut("filter_out_gap_fill").expect("filter_out_gap_fill");
    def.category = "Layers and Perimeters".to_string();
    def.tooltip = "Don't print gap fill with a length is smaller than the threshold specified (in mm). This setting applies to top, bottom and solid infill and, if using the classic perimeter generator, to wall gap fill.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:4426
    def = this.options.get_mut("gap_infill_speed").expect("gap_infill_speed");
    def.tooltip = "This is the speed for gap infill. Gaps usually have irregular line width and should be printed more slowly.".to_string();
    def.min = 1.0;
    // PrintConfig.cpp:4437
    def = this.options.get_mut("precise_z_height").expect("precise_z_height");
    def.category = "Quality".to_string();
    def.tooltip = "Enable this to get precise Z height of object after slicing. It will get the precise object height by fine-tuning the layer heights of the last few layers. Note that this is an experimental parameter.".to_string();
    // PrintConfig.cpp:4447
    def = this.options.get_mut("enable_arc_fitting").expect("enable_arc_fitting");
    def.r#type = ConfigOptionType::CoEnum;
    def.tooltip = "Fit G2 and G3 arc moves to the toolpaths. Walls and surfaces are fitted within the resolution, while sparse infill, supports and the wipe tower use fixed tolerances.\n - Disabled: only straight G1 moves are used.\n - Enabled: arcs are fitted to all toolpaths.\n - Sparse infill only: arcs are fitted to the sparse infill only, which shortens the G-code of curved infill patterns without affecting the walls and surfaces.\n\nNote: For Klipper machines, Disabled is recommended. Klipper splits arcs back into line segments, which lowers the surface quality and can increase the print time.".to_string();
    def.enum_values = strings(&["disabled", "enabled", "sparse_infill"]);
    def.enum_labels = strings(&["Disabled", "Enabled", "Sparse infill only"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::ArcFittingMode>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::ArcFittingMode>::with_value(enums::ArcFittingMode::from_i32(0))));
    // PrintConfig.cpp:4467
    def = this.options.get_mut("gcode_add_line_number").expect("gcode_add_line_number");
    def.tooltip = "Enable this to add line number(Nx) at the beginning of each G-code line.".to_string();
    // PrintConfig.cpp:4474
    def = this.options.get_mut("scan_first_layer").expect("scan_first_layer");
    def.tooltip = "Enable this to allow the camera on the printer to check the quality of the first layer.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:4529
    def = this.options.get_mut("printer_structure").expect("printer_structure");
    def.tooltip = "The physical arrangement and components of a printing device.".to_string();
    def.enum_labels = strings(&["Undefined", "CoreXY", "I3", "Hbot", "Delta"]);
    // PrintConfig.cpp:4552
    def = this.options.get_mut("auxiliary_fan").expect("auxiliary_fan");
    def.tooltip = "Enable this option if machine has auxiliary part cooling fan.\nG-code command: M106 P2 S(0-255).".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:4558
    def = this.options.get_mut("fan_direction").expect("fan_direction");
    def.enum_labels = strings(&["Undefined", "Left", "Right", "Both"]);
    // PrintConfig.cpp:4635
    def = this.options.get_mut("support_chamber_temp_control").expect("support_chamber_temp_control");
    def.label = "Support controlling chamber temperature".to_string();
    def.tooltip = "This option is enabled if the machine supports controlling the chamber temperature\nG-code command: M141 S(0-255)".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:4642
    def = this.options.get_mut("support_air_filtration").expect("support_air_filtration");
    def.label = "Support air filtration".to_string();
    def.tooltip = "Enable this if the printer supports air filtration\nG-code command: M106 P3 S(0-255)".to_string();
    def.mode = ConfigOptionMode::ComDevelop;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:4653
    def = this.options.get_mut("cooling_filter_enabled").expect("cooling_filter_enabled");
    def.tooltip = "Enable this if the printer supports a cooling filter".to_string();
    // PrintConfig.cpp:4659
    def = this.options.get_mut("gcode_flavor").expect("gcode_flavor");
    def.tooltip = "What kind of G-code the printer is compatible with.".to_string();
    def.enum_values = strings(&["marlin", "klipper", "reprapfirmware", "repetier", "marlin2"]);
    def.enum_labels = strings(&["Marlin (legacy)", "Klipper", "RepRapFirmware", "Repetier", "Marlin 2"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::GCodeFlavor>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::GCodeFlavor>::with_value(enums::GCodeFlavor::from_i32(0))));
    // PrintConfig.cpp:4722
    def = this.options.get_mut("exclude_object").expect("exclude_object");
    def.tooltip = "Enable this option to add EXCLUDE OBJECT command in G-code.".to_string();
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:4761
    def = this.options.get_mut("infill_combination").expect("infill_combination");
    def.tooltip = "Automatically combine sparse infill of several layers to print together in order to reduce time. Walls are still printed with original layer height.".to_string();
    // PrintConfig.cpp:4804
    def = this.options.get_mut("skeleton_infill_density").expect("skeleton_infill_density");
    def.tooltip = "The remaining part of the model contour after removing a certain depth from the surface is called the skeleton. This parameter is used to adjust the density of this section. When two regions have the same sparse infill settings but different skeleton densities, their skeleton areas will develop overlapping sections. Default is as same as infill density.".to_string();
    def.set_default_value(Box::new(ConfigOptionPercent::with_value(25.0)));
    // PrintConfig.cpp:4817
    def = this.options.get_mut("skin_infill_density").expect("skin_infill_density");
    def.tooltip = "The portion of the model's outer surface within a certain depth range is called the skin. This parameter is used to adjust the density of this section. When two regions have the same sparse infill settings but different skin densities, this area will not be split into two separate regions. Default is as same as infill density.".to_string();
    def.set_default_value(Box::new(ConfigOptionPercent::with_value(25.0)));
    // PrintConfig.cpp:4850
    def = this.options.get_mut("skin_infill_line_width").expect("skin_infill_line_width");
    def.r#type = ConfigOptionType::CoFloatOrPercent;
    def.ratio_over = "nozzle_diameter".to_string();
    def.max_literal = 1.0;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(100.0, true)));
    // PrintConfig.cpp:4860
    def = this.options.get_mut("skeleton_infill_line_width").expect("skeleton_infill_line_width");
    def.r#type = ConfigOptionType::CoFloatOrPercent;
    def.ratio_over = "nozzle_diameter".to_string();
    def.max_literal = 1.0;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(100.0, true)));
    // PrintConfig.cpp:4870
    def = this.options.get_mut("symmetric_infill_y_axis").expect("symmetric_infill_y_axis");
    def.label = "Symmetric infill Y axis".to_string();
    def.tooltip = "If the model has two parts that are symmetric about the Y axis, and you want these parts to have symmetric textures, please click this option on one of the parts.".to_string();
    // PrintConfig.cpp:5041
    def = this.options.get_mut("sparse_infill_line_width").expect("sparse_infill_line_width");
    def.r#type = ConfigOptionType::CoFloatOrPercent;
    def.tooltip = "Line width of internal sparse infill. If expressed as a %, it will be computed over the nozzle diameter.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "nozzle_diameter".to_string();
    def.max = 1000.0;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(0.0, false)));
    // PrintConfig.cpp:5053
    def = this.options.get_mut("infill_wall_overlap").expect("infill_wall_overlap");
    def.label = "Infill/wall overlap".to_string();
    def.tooltip = "This allows the infill area to be enlarged slightly to overlap with walls for better bonding. The percentage value is relative to the inner wall line width. Set this value to ~10-15% to minimize potential over extrusion and accumulation of material resulting in rough top surfaces.".to_string();
    // PrintConfig.cpp:5076
    def = this.options.get_mut("sparse_infill_speed").expect("sparse_infill_speed");
    def.tooltip = "This is the speed for internal sparse infill.".to_string();
    def.min = 1.0;
    // PrintConfig.cpp:5086
    def = this.options.get_mut("inherits").expect("inherits");
    def.tooltip = "Name of parent profile.".to_string();
    // PrintConfig.cpp:5100
    def = this.options.get_mut("interface_shells").expect("interface_shells");
    def.tooltip = "Force the generation of solid shells between adjacent materials/volumes. Useful for multi-extruder prints with translucent materials or manual soluble support material.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:5109
    def = this.options.get_mut("mmu_segmented_region_max_width").expect("mmu_segmented_region_max_width");
    def.tooltip = "Maximum width of a segmented region. A value of 0 disables this feature.".to_string();
    // PrintConfig.cpp:5118
    def = this.options.get_mut("mmu_segmented_region_interlocking_depth").expect("mmu_segmented_region_interlocking_depth");
    def.tooltip = "Interlocking depth of a segmented region. On every other layer, the segmented region is limited to this depth. It will be ignored if \"interlocking_beam\" is enabled. Zero disables this feature.".to_string();
    // PrintConfig.cpp:5129
    def = this.options.get_mut("interlocking_beam").expect("interlocking_beam");
    def.tooltip = "Generate interlocking beam structure at the locations where different filaments touch. This improves the adhesion between filaments, especially models printed in different materials.".to_string();
    // PrintConfig.cpp:5184
    def = this.options.get_mut("ironing_type").expect("ironing_type");
    def.label = "Ironing type".to_string();
    def.tooltip = "Ironing uses a small flow to print at the same height of a surface to make flat surfaces smoother. This setting controls which layers are being ironed.".to_string();
    def.enum_labels = strings(&["No ironing", "All top surfaces", "Topmost surface only", "All solid layers"]);
    // PrintConfig.cpp:5200
    def = this.options.get_mut("ironing_pattern").expect("ironing_pattern");
    def.tooltip = "The pattern that will be used when ironing.".to_string();
    def.enum_values = strings(&["rectilinear", "concentric"]);
    def.enum_labels = strings(&["Rectilinear", "Concentric"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::InfillPattern>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::InfillPattern>::with_value(enums::InfillPattern::from_i32(2))));
    // PrintConfig.cpp:5212
    def = this.options.get_mut("ironing_flow").expect("ironing_flow");
    def.tooltip = "This is the amount of material to be extruded during ironing. It is relative to the flow of normal layer height. Too high a value will result in overextrusion on the surface.".to_string();
    // PrintConfig.cpp:5223
    def = this.options.get_mut("ironing_spacing").expect("ironing_spacing");
    def.tooltip = "This is the distance between the lines used for ironing.".to_string();
    // PrintConfig.cpp:5233
    def = this.options.get_mut("ironing_inset").expect("ironing_inset");
    def.tooltip = "The distance to keep from the edges. A value of 0 sets this to half of the nozzle diameter.".to_string();
    // PrintConfig.cpp:5243
    def = this.options.get_mut("ironing_speed").expect("ironing_speed");
    def.tooltip = "This is the print speed for ironing lines.".to_string();
    def.min = 1.0;
    // PrintConfig.cpp:5316
    def = this.options.get_mut("layer_change_gcode").expect("layer_change_gcode");
    def.tooltip = "This G-code is inserted at every layer change after the Z lift.".to_string();
    // PrintConfig.cpp:5325
    def = this.options.get_mut("time_lapse_gcode").expect("time_lapse_gcode");
    def.label = "Timelapse G-code".to_string();
    // PrintConfig.cpp:5349
    def = this.options.get_mut("machine_pause_gcode").expect("machine_pause_gcode");
    def.tooltip = "This G-code will be used as a code for the pause print. Users can insert pause G-code in the G-code viewer.".to_string();
    // PrintConfig.cpp:5358
    def = this.options.get_mut("template_custom_gcode").expect("template_custom_gcode");
    def.tooltip = "This G-code will be used as a custom code.".to_string();
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("machine_max_speed_x").expect("machine_max_speed_x");
    def.nullable = false;
    def.tooltip = "Maximum speed of the X axis".to_string();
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
    def.tooltip = "Maximum speed of the Y axis".to_string();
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
    def.tooltip = "Maximum speed of the Z axis".to_string();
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
    def.tooltip = "Maximum speed of the E axis".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![120.0, 120.0])));
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("machine_max_acceleration_e").expect("machine_max_acceleration_e");
    def.nullable = false;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![5000.0, 5000.0])));
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("machine_max_jerk_e").expect("machine_max_jerk_e");
    def.nullable = false;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![2.5, 2.5])));
    // PrintConfig.cpp:5476
    def = this.options.get_mut("machine_min_extruding_rate").expect("machine_min_extruding_rate");
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0, 0.0])));
    // PrintConfig.cpp:5486
    def = this.options.get_mut("machine_min_travel_rate").expect("machine_min_travel_rate");
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0, 0.0])));
    // PrintConfig.cpp:5529
    def = this.options.get_mut("machine_max_acceleration_extruding").expect("machine_max_acceleration_extruding");
    def.nullable = false;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![1500.0, 1250.0])));
    // PrintConfig.cpp:5543
    def = this.options.get_mut("machine_max_acceleration_retracting").expect("machine_max_acceleration_retracting");
    def.nullable = false;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![1500.0, 1250.0])));
    // PrintConfig.cpp:5554
    def = this.options.get_mut("machine_max_acceleration_travel").expect("machine_max_acceleration_travel");
    def.nullable = false;
    def.tooltip = "Maximum acceleration for travel (M204 T), it only applies to Marlin 2.".to_string();
    def.readonly = false;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0, 0.0])));
    // PrintConfig.cpp:5639
    def = this.options.get_mut("fan_max_speed").expect("fan_max_speed");
    def.r#type = ConfigOptionType::CoFloats;
    def.tooltip = "The part cooling fan speed may be increased when auto cooling is enabled. This is the maximum speed for the part cooling fan.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![100.0])));
    // PrintConfig.cpp:5648
    def = this.options.get_mut("max_layer_height").expect("max_layer_height");
    def.nullable = false;
    def.tooltip = "The highest printable layer height for the extruder. Used to limit the maximum layer height when enable adaptive layer height.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PrintConfig.cpp:5698
    def = this.options.get_mut("fan_min_speed").expect("fan_min_speed");
    def.r#type = ConfigOptionType::CoFloats;
    def.tooltip = "Minimum speed for part cooling fan.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![20.0])));
    // PrintConfig.cpp:5707
    def = this.options.get_mut("additional_cooling_fan_speed").expect("additional_cooling_fan_speed");
    def.tooltip = "Speed of auxiliary part cooling fan. Auxiliary fan will run at this speed during printing except the first several layers which is defined by no cooling layers.\nPlease enable auxiliary_fan in printer settings to use this feature.\nG-code command: M106 P2 S(0-255)".to_string();
    // PrintConfig.cpp:5717
    def = this.options.get_mut("close_additional_fan_first_x_layers").expect("close_additional_fan_first_x_layers");
    def.max = 1000.0;
    // PrintConfig.cpp:5726
    def = this.options.get_mut("additional_fan_full_speed_layer").expect("additional_fan_full_speed_layer");
    def.tooltip = "Auxiliary fan speed will be ramped up linearly from layer \"For the first\" to maximum at layer \"Full fan speed at layer\".\n\"Full fan speed at layer\" will be ignored if lower than \"For the first\", in which case the fan will run at maximum allowed speed at layer \"For the first\" + 1.".to_string();
    def.max = 1000.0;
    // PrintConfig.cpp:5735
    def = this.options.get_mut("first_x_layer_fan_speed").expect("first_x_layer_fan_speed");
    def.tooltip = "Special auxiliary cooling fan speed, effective only for the first x layers.".to_string();
    // PrintConfig.cpp:5744
    def = this.options.get_mut("min_layer_height").expect("min_layer_height");
    def.nullable = false;
    def.tooltip = "The lowest printable layer height for the extruder. Used to limit the minimum layer height when enable adaptive layer height.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.07])));
    // PrintConfig.cpp:5753
    def = this.options.get_mut("slow_down_min_speed").expect("slow_down_min_speed");
    def.tooltip = "The minimum print speed to which the printer slows down to maintain the minimum layer time defined above when the slowdown for better layer cooling is enabled.".to_string();
    // PrintConfig.cpp:5762
    def = this.options.get_mut("nozzle_diameter").expect("nozzle_diameter");
    def.nullable = false;
    def.tooltip = "The diameter of nozzle.".to_string();
    def.max = 100.0;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.4])));
    // PrintConfig.cpp:5780
    def = this.options.get_mut("host_type").expect("host_type");
    def.tooltip = "Orca Slicer can upload G-code files to a printer host. This field must contain the kind of the host.".to_string();
    def.enum_values = strings(&["prusalink", "prusaconnect", "octoprint", "duet", "ultimaker", "flashair", "astrobox", "repetier", "mks", "esp3d", "crealityprint", "obico", "flashforge", "simplyprint", "elegoolink", "3dprinteros", "moonraker"]);
    def.enum_labels = strings(&["PrusaLink", "PrusaConnect", "Octo/Klipper", "Duet", "UltiMaker", "FlashAir", "AstroBox", "Repetier", "MKS", "ESP3D", "CrealityPrint", "Obico", "Flashforge", "SimplyPrint", "Elegoo Link", "3DPrinterOS", "Moonraker (Klipper)"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::PrintHostType>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::PrintHostType>::with_value(enums::PrintHostType::from_i32(2))));
    // PrintConfig.cpp:5823
    def = this.options.get_mut("nozzle_volume").expect("nozzle_volume");
    def.tooltip = "Volume of nozzle between the filament cutter and the end of the nozzle".to_string();
    def.readonly = false;
    // PrintConfig.cpp:5874
    def = this.options.get_mut("start_end_points").expect("start_end_points");
    def.tooltip = "The start and end points which are from the cutter area to the excess chute.".to_string();
    // PrintConfig.cpp:5888
    def = this.options.get_mut("ooze_prevention").expect("ooze_prevention");
    def.tooltip = "This option will drop the temperature of the inactive extruders to prevent oozing.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:5894
    def = this.options.get_mut("filename_format").expect("filename_format");
    def.tooltip = "Users can decide project file names when exporting.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("{input_filename_base}_{filament_type[initial_tool]}_{print_time}.gcode")));
    // PrintConfig.cpp:5930
    def = this.options.get_mut("detect_overhang_wall").expect("detect_overhang_wall");
    def.label = "Detect overhang walls".to_string();
    def.tooltip = "This detects the overhang percentage relative to line width and uses a different speed to print. For 100% overhang, bridging speed is used.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:5966
    def = this.options.get_mut("inner_wall_line_width").expect("inner_wall_line_width");
    def.r#type = ConfigOptionType::CoFloatOrPercent;
    def.tooltip = "Line width of inner wall. If expressed as a %, it will be computed over the nozzle diameter.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "nozzle_diameter".to_string();
    def.max = 1000.0;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(0.0, false)));
    // PrintConfig.cpp:5978
    def = this.options.get_mut("inner_wall_speed").expect("inner_wall_speed");
    def.tooltip = "This is the speed for inner walls.".to_string();
    def.min = 1.0;
    // PrintConfig.cpp:5989
    def = this.options.get_mut("wall_loops").expect("wall_loops");
    def.tooltip = "This is the number of walls per layer.".to_string();
    // PrintConfig.cpp:5997
    def = this.options.get_mut("alternate_extra_wall").expect("alternate_extra_wall");
    def.tooltip = "This setting adds an extra wall to every other layer. This way the infill gets wedged vertically between the walls, resulting in stronger prints.\n\nWhen this option is enabled, the ensure vertical shell thickness option needs to be disabled.\n\nUsing lightning infill together with this option is not recommended as there is limited infill to anchor the extra perimeters to.".to_string();
    // PrintConfig.cpp:6006
    def = this.options.get_mut("post_process").expect("post_process");
    def.tooltip = "If you want to process the output G-code through custom scripts, just list their absolute paths here. Separate multiple scripts with a semicolon. Scripts will be passed the absolute path to the G-code file as the first argument, and they can access the Orca Slicer config settings by reading environment variables.".to_string();
    // PrintConfig.cpp:6044
    def = this.options.get_mut("printer_model").expect("printer_model");
    def.tooltip = "Type of the printer.".to_string();
    // PrintConfig.cpp:6075
    def = this.options.get_mut("raft_contact_distance").expect("raft_contact_distance");
    def.tooltip = "Z gap between raft and object. If Support Top Z Distance is 0, this value is ignored and the object is printed in direct contact with the raft (no gap).".to_string();
    // PrintConfig.cpp:6084
    def = this.options.get_mut("raft_expansion").expect("raft_expansion");
    def.tooltip = "This expands all raft layers in XY plane.".to_string();
    // PrintConfig.cpp:6093
    def = this.options.get_mut("raft_first_layer_density").expect("raft_first_layer_density");
    def.label = "First layer density".to_string();
    def.tooltip = "This is the density of the first raft or support layer.".to_string();
    // PrintConfig.cpp:6103
    def = this.options.get_mut("raft_first_layer_expansion").expect("raft_first_layer_expansion");
    def.label = "First layer expansion".to_string();
    def.tooltip = "This expands the first raft or support layer to improve bed adhesion.".to_string();
    def.min = 0.0;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(2.0)));
    // PrintConfig.cpp:6113
    def = this.options.get_mut("raft_layers").expect("raft_layers");
    def.tooltip = "Object will be raised by this number of support layers. Use this function to avoid warping when printing ABS.".to_string();
    // PrintConfig.cpp:6124
    def = this.options.get_mut("resolution").expect("resolution");
    def.tooltip = "The G-code path is generated after simplifying the contour of models to avoid too many points and G-code lines. Smaller values mean higher resolution and more time required to slice.".to_string();
    // PrintConfig.cpp:6132
    def = this.options.get_mut("retraction_minimum_travel").expect("retraction_minimum_travel");
    def.nullable = false;
    def.tooltip = "Only trigger retraction when the travel distance is longer than this threshold.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![2.0])));
    // PrintConfig.cpp:6139
    def = this.options.get_mut("retract_before_wipe").expect("retract_before_wipe");
    def.nullable = false;
    def.tooltip = "This is the length of fast retraction before a wipe, relative to retraction length.".to_string();
    def.set_default_value(Box::new(ConfigOptionPercents::from_values(vec![100.0])));
    // PrintConfig.cpp:6156
    def = this.options.get_mut("retract_when_changing_layer").expect("retract_when_changing_layer");
    def.nullable = false;
    def.label = "Retract on layer change".to_string();
    def.tooltip = "This forces a retraction on layer changes.".to_string();
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[false])));
    // PrintConfig.cpp:6162
    def = this.options.get_mut("retraction_length").expect("retraction_length");
    def.nullable = false;
    def.tooltip = "Some amount of material in extruder is pulled back to avoid ooze during long travel. Set zero to disable retraction.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.8])));
    // PrintConfig.cpp:6175
    def = this.options.get_mut("long_retractions_when_cut").expect("long_retractions_when_cut");
    def.nullable = false;
    def.label = "Long retraction when cut (beta)".to_string();
    def.tooltip = "Experimental feature: Retracting and cutting off the filament at a longer distance during changes to minimize purge. While this reduces flush significantly, it may also raise the risk of nozzle clogs or other printing problems.".to_string();
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[false])));
    // PrintConfig.cpp:6182
    def = this.options.get_mut("retraction_distances_when_cut").expect("retraction_distances_when_cut");
    def.nullable = false;
    def.tooltip = "Experimental feature: Retraction length before cutting off during filament change.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![18.0])));
    // PrintConfig.cpp:6205
    def = this.options.get_mut("retract_length_toolchange").expect("retract_length_toolchange");
    def.nullable = false;
    def.label = "Retraction Length (Toolchange)".to_string();
    def.full_label = "".to_string();
    def.tooltip = "When retraction is triggered before changing tool, filament is pulled back by the specified amount (the length is measured on raw filament, before it enters the extruder).".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![10.0])));
    // PrintConfig.cpp:6214
    def = this.options.get_mut("z_hop").expect("z_hop");
    def.nullable = false;
    def.label = "Z-hop height".to_string();
    def.tooltip = "Whenever there is a retraction, the nozzle is lifted a little to create clearance between the nozzle and the print. This prevents the nozzle from hitting the print when traveling more. Using spiral lines to lift Z can prevent stringing.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.4])));
    // PrintConfig.cpp:6223
    def = this.options.get_mut("retract_lift_above").expect("retract_lift_above");
    def.nullable = false;
    def.label = "Only lift Z above".to_string();
    def.tooltip = "If you set this to a positive value, Z lift will only take place above the specified absolute Z.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PrintConfig.cpp:6231
    def = this.options.get_mut("retract_lift_below").expect("retract_lift_below");
    def.nullable = false;
    def.label = "Only lift Z below".to_string();
    def.tooltip = "If you set this to a positive value, Z lift will only take place below the specified absolute Z.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PrintConfig.cpp:6239
    def = this.options.get_mut("z_hop_types").expect("z_hop_types");
    def.nullable = false;
    def.label = "Z-hop type".to_string();
    def.tooltip = "Type of Z-hop.".to_string();
    def.set_default_value(Box::new(ConfigOptionEnumsGeneric::from_values(vec![2])));
    // PrintConfig.cpp:6292
    def = this.options.get_mut("extruder_type").expect("extruder_type");
    def.tooltip = "This setting is only used for initial value of manual calibration of pressure advance. Bowden extruder usually has larger PA value. This setting doesn't influence normal slicing.".to_string();
    // PrintConfig.cpp:6305
    def = this.options.get_mut("nozzle_volume_type").expect("nozzle_volume_type");
    def.tooltip = "Nozzle volume type for extruders.".to_string();
    def.enum_values = strings(&["Standard", "High Flow", "Hybrid", "TPU High Flow", "E3D High Flow", "Extra High Flow"]);
    def.enum_labels = strings(&["Standard", "High Flow", "Hybrid", "TPU High Flow", "E3D High Flow", "Extra High Flow"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::NozzleVolumeType>::get_enum_values());
    // PrintConfig.cpp:6327
    def = this.options.get_mut("default_nozzle_volume_type").expect("default_nozzle_volume_type");
    def.label = "Default Nozzle Volume Type.".to_string();
    def.tooltip = "Default Nozzle volume type for extruders in this printer.".to_string();
    def.enum_values = strings(&["Standard", "High Flow", "Hybrid", "TPU High Flow", "E3D High Flow", "Extra High Flow"]);
    def.enum_labels = strings(&["Standard", "High Flow", "Hybrid", "TPU High Flow", "E3D High Flow", "Extra High Flow"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::NozzleVolumeType>::get_enum_values());
    // PrintConfig.cpp:6347
    def = this.options.get_mut("extruder_variant_list").expect("extruder_variant_list");
    def.tooltip = "Extruder variant list.".to_string();
    // PrintConfig.cpp:6354
    def = this.options.get_mut("extruder_ams_count").expect("extruder_ams_count");
    def.label = "Extruder AMS count".to_string();
    def.tooltip = "AMS counts per extruder.".to_string();
    // PrintConfig.cpp:6362
    def = this.options.get_mut("extruder_nozzle_stats").expect("extruder_nozzle_stats");
    def.label = "Extruder nozzle stats".to_string();
    def.tooltip = "Physical nozzle counts per extruder, keyed by nozzle volume type.".to_string();
    // PrintConfig.cpp:6384
    def = this.options.get_mut("extruder_nozzle_volume_type").expect("extruder_nozzle_volume_type");
    def.label = "Extruder nozzle volume type".to_string();
    def.tooltip = "Nozzle volume type per physical nozzle of an extruder.".to_string();
    def.enum_values = strings(&["Standard", "High Flow", "TPU High Flow", "E3D High Flow", "Extra High Flow"]);
    def.enum_labels = strings(&["Standard", "High Flow", "TPU High Flow", "E3D High Flow", "Extra High Flow"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::NozzleVolumeType>::get_enum_values());
    // PrintConfig.cpp:6401
    def = this.options.get_mut("enable_filament_dynamic_map").expect("enable_filament_dynamic_map");
    def.tooltip = "Enable dynamic filament mapping during print.".to_string();
    def.mode = ConfigOptionMode::ComDevelop;
    // PrintConfig.cpp:6407
    def = this.options.get_mut("has_filament_switcher").expect("has_filament_switcher");
    def.tooltip = "Printer has a filament switcher hardware (e.g., AMS).".to_string();
    def.mode = ConfigOptionMode::ComDevelop;
    // PrintConfig.cpp:6413
    def = this.options.get_mut("printer_extruder_id").expect("printer_extruder_id");
    def.tooltip = "Printer extruder id.".to_string();
    // PrintConfig.cpp:6420
    def = this.options.get_mut("printer_extruder_variant").expect("printer_extruder_variant");
    def.tooltip = "Printer's extruder variant.".to_string();
    // PrintConfig.cpp:6427
    def = this.options.get_mut("master_extruder_id").expect("master_extruder_id");
    def.tooltip = "Default extruder id to place filament.".to_string();
    // PrintConfig.cpp:6433
    def = this.options.get_mut("print_extruder_id").expect("print_extruder_id");
    def.tooltip = "Print extruder id.".to_string();
    // PrintConfig.cpp:6440
    def = this.options.get_mut("print_extruder_variant").expect("print_extruder_variant");
    def.tooltip = "Print's extruder variant.".to_string();
    // PrintConfig.cpp:6453
    def = this.options.get_mut("filament_extruder_variant").expect("filament_extruder_variant");
    def.tooltip = "Filament's extruder variant.".to_string();
    // PrintConfig.cpp:6460
    def = this.options.get_mut("filament_self_index").expect("filament_self_index");
    def.tooltip = "Filament self index.".to_string();
    // PrintConfig.cpp:6467
    def = this.options.get_mut("retract_restart_extra").expect("retract_restart_extra");
    def.nullable = false;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PrintConfig.cpp:6475
    def = this.options.get_mut("retract_restart_extra_toolchange").expect("retract_restart_extra_toolchange");
    def.nullable = false;
    def.label = "Extra length on restart (Toolchange)".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PrintConfig.cpp:6483
    def = this.options.get_mut("retraction_speed").expect("retraction_speed");
    def.nullable = false;
    def.label = "Retraction speed".to_string();
    def.full_label = "Retraction speed".to_string();
    def.tooltip = "Speed for retracting filament from the nozzle.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![30.0])));
    // PrintConfig.cpp:6491
    def = this.options.get_mut("deretraction_speed").expect("deretraction_speed");
    def.nullable = false;
    def.label = "Deretraction speed".to_string();
    def.full_label = "Deretraction speed".to_string();
    def.tooltip = "Speed for reloading filament into the nozzle. Zero means same speed of retraction.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PrintConfig.cpp:6512
    def = this.options.get_mut("use_firmware_retraction").expect("use_firmware_retraction");
    def.tooltip = "This experimental setting uses G10 and G11 commands to have the firmware handle the retraction. This is only supported in recent Marlin.".to_string();
    // PrintConfig.cpp:6531
    def = this.options.get_mut("seam_position").expect("seam_position");
    def.tooltip = "This is the starting position for each part of the outer wall.".to_string();
    def.enum_values = strings(&["nearest", "aligned", "aligned_back", "back", "random"]);
    def.enum_labels = strings(&["Nearest", "Aligned", "Aligned back", "Back", "Random"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::SeamPosition>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::SeamPosition>::with_value(enums::SeamPosition::from_i32(1))));
    // PrintConfig.cpp:6556
    def = this.options.get_mut("seam_gap").expect("seam_gap");
    def.r#type = ConfigOptionType::CoFloatOrPercent;
    def.tooltip = "In order to reduce the visibility of the seam in a closed loop extrusion, the loop is interrupted and shortened by a specified amount.\nThis amount can be specified in millimeters or as a percentage of the nozzle diameter. The default value for this parameter is 10%.".to_string();
    def.sidetext = "mm or %".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(10.0, true)));
    // PrintConfig.cpp:6566
    def = this.options.get_mut("seam_slope_type").expect("seam_slope_type");
    def.label = "Scarf joint seam (beta)".to_string();
    def.tooltip = "Use scarf joint to minimize seam visibility and increase seam strength.".to_string();
    // PrintConfig.cpp:6580
    def = this.options.get_mut("seam_slope_conditional").expect("seam_slope_conditional");
    def.label = "Conditional scarf joint".to_string();
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:6587
    def = this.options.get_mut("scarf_angle_threshold").expect("scarf_angle_threshold");
    def.label = "Conditional angle threshold".to_string();
    def.tooltip = "This option sets the threshold angle for applying a conditional scarf joint seam.\nIf the maximum angle within the perimeter loop exceeds this value (indicating the absence of sharp corners), a scarf joint seam will be used. The default value is 155°.".to_string();
    // PrintConfig.cpp:6634
    def = this.options.get_mut("seam_slope_start_height").expect("seam_slope_start_height");
    def.tooltip = "Start height of the scarf.\nThis amount can be specified in millimeters or as a percentage of the current layer height. The default value for this parameter is 0.".to_string();
    def.sidetext = "mm or %".to_string();
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(0.0, false)));
    // PrintConfig.cpp:6652
    def = this.options.get_mut("seam_slope_min_length").expect("seam_slope_min_length");
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(20.0)));
    // PrintConfig.cpp:6669
    def = this.options.get_mut("seam_slope_inner_walls").expect("seam_slope_inner_walls");
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:6734
    def = this.options.get_mut("wipe_speed").expect("wipe_speed");
    def.r#type = ConfigOptionType::CoFloatOrPercent;
    def.category = "Speed".to_string();
    def.tooltip = "The wipe speed is determined by the speed setting specified in this configuration. If the value is expressed as a percentage (e.g. 80%), it will be calculated based on the travel speed setting above. The default value for this parameter is 80%.".to_string();
    def.sidetext = "mm/s or %".to_string();
    def.ratio_over = "travel_speed".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(80.0, true)));
    // PrintConfig.cpp:6746
    def = this.options.get_mut("skirt_distance").expect("skirt_distance");
    def.tooltip = "This is the distance from the skirt to the brim or the object.".to_string();
    def.max = 60.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:6765
    def = this.options.get_mut("skirt_height").expect("skirt_height");
    def.tooltip = "Number of skirt layers: usually only one".to_string();
    // PrintConfig.cpp:6779
    def = this.options.get_mut("draft_shield").expect("draft_shield");
    def.tooltip = "A draft shield is useful to protect an ABS or ASA print from warping and detaching from print bed due to wind draft. It is usually needed only with open frame printers, i.e. without an enclosure.\n\nEnabled = skirt is as tall as the highest printed object. Otherwise 'Skirt height' is used.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["disabled", "enabled"]);
    def.enum_labels = strings(&["Disabled", "Enabled"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::DraftShield>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::DraftShield>::with_value(enums::DraftShield::from_i32(0))));
    // PrintConfig.cpp:6804
    def = this.options.get_mut("skirt_loops").expect("skirt_loops");
    def.tooltip = "This is the number of loops for the skirt. 0 means the skirt is disabled.".to_string();
    // PrintConfig.cpp:6833
    def = this.options.get_mut("slow_down_layer_time").expect("slow_down_layer_time");
    def.r#type = ConfigOptionType::CoFloats;
    def.tooltip = "The printing speed in exported G-code will be slowed down when the estimated layer time is shorter than this value in order to get better cooling for these layers.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![5.0])));
    // PrintConfig.cpp:6843
    def = this.options.get_mut("minimum_sparse_infill_area").expect("minimum_sparse_infill_area");
    def.tooltip = "Sparse infill areas which are smaller than this threshold value are replaced by internal solid infill.".to_string();
    // PrintConfig.cpp:6879
    def = this.options.get_mut("internal_solid_infill_line_width").expect("internal_solid_infill_line_width");
    def.r#type = ConfigOptionType::CoFloatOrPercent;
    def.tooltip = "Line width of internal solid infill. If expressed as a %, it will be computed over the nozzle diameter.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "nozzle_diameter".to_string();
    def.max = 1000.0;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(0.0, false)));
    // PrintConfig.cpp:6891
    def = this.options.get_mut("internal_solid_infill_speed").expect("internal_solid_infill_speed");
    def.tooltip = "This is the speed for internal solid infill, not including the top or bottom surface.".to_string();
    def.min = 1.0;
    // PrintConfig.cpp:6901
    def = this.options.get_mut("spiral_mode").expect("spiral_mode");
    def.tooltip = "This enables spiraling, which smooths out the Z moves of the outer contour and turns a solid model into a single walled print with solid bottom layers. The final generated model has no seam.".to_string();
    // PrintConfig.cpp:6907
    def = this.options.get_mut("spiral_mode_smooth").expect("spiral_mode_smooth");
    def.tooltip = "Smooth Spiral smooths out X and Y moves as well, resulting in no visible seam at all, even in the XY directions on walls that are not vertical.".to_string();
    // PrintConfig.cpp:6914
    def = this.options.get_mut("spiral_mode_max_xy_smoothing").expect("spiral_mode_max_xy_smoothing");
    def.tooltip = "Maximum distance to move points in XY to try to achieve a smooth spiral. If expressed as a %, it will be computed over nozzle diameter.".to_string();
    // PrintConfig.cpp:6949
    def = this.options.get_mut("timelapse_type").expect("timelapse_type");
    def.tooltip = "If smooth or traditional mode is selected, a timelapse video will be generated for each print. After each layer is printed, a snapshot is taken with the chamber camera. All of these snapshots are composed into a timelapse video when printing completes.\n\nIf smooth mode is selected, the toolhead will move to the excess chute after each layer is printed and then take a snapshot. Since the melt filament may leak from the nozzle during the process of taking a snapshot, a prime tower is required for smooth mode to wipe the nozzle.".to_string();
    def.enum_labels = strings(&["Traditional", "Smooth"]);
    // PrintConfig.cpp:6966
    def = this.options.get_mut("farthest_point_timelapse").expect("farthest_point_timelapse");
    def.tooltip = "When enabled, the timelapse snapshot is taken at the farthest point from camera instead of traveling to the wipe tower or excess chute. Only effective in traditional timelapse mode on non-I3 printers.".to_string();
    // PrintConfig.cpp:6974
    def = this.options.get_mut("standby_temperature_delta").expect("standby_temperature_delta");
    def.tooltip = "Temperature difference to be applied when an extruder is not active. The value is not used when 'idle_temperature' in filament settings is set to non-zero value.".to_string();
    def.sidetext = "∆℃".to_string();
    def.min = -1500.0;
    def.max = 1500.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:7018
    def = this.options.get_mut("machine_start_gcode").expect("machine_start_gcode");
    def.tooltip = "G-code added when starting a print.".to_string();
    // PrintConfig.cpp:7027
    def = this.options.get_mut("filament_start_gcode").expect("filament_start_gcode");
    def.tooltip = "G-code added when the printer starts using this filament".to_string();
    // PrintConfig.cpp:7036
    def = this.options.get_mut("single_extruder_multi_material").expect("single_extruder_multi_material");
    def.label = "Single Extruder Multi Material".to_string();
    def.tooltip = "Use single nozzle to print multi filament.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:7229
    def = this.options.get_mut("wipe_tower_no_sparse_layers").expect("wipe_tower_no_sparse_layers");
    def.label = "No sparse layers (beta)".to_string();
    def.tooltip = "If enabled, the wipe tower will not be printed on layers with no tool changes. On layers with a tool change, extruder will travel downward to print the wipe tower, so the tower ends up below the model and the toolhead has to reach down to it. Layouts where that would collide with an already printed object are rejected. Has no effect with smooth timelapse or clumping detection, which need a tower on every layer.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:7313
    def = this.options.get_mut("slicing_mode").expect("slicing_mode");
    def.category = "Others".to_string();
    // PrintConfig.cpp:7337
    def = this.options.get_mut("enable_support").expect("enable_support");
    def.tooltip = "This enables support generation.".to_string();
    // PrintConfig.cpp:7344
    def = this.options.get_mut("support_type").expect("support_type");
    def.tooltip = "Normal (auto) and Tree (auto) are used to generate support automatically. If Normal (manual) or Tree (manual) is selected, only support enforcers are generated.".to_string();
    def.enum_labels = strings(&["Normal (auto)", "Tree (auto)", "Normal (manual)", "Tree (manual)"]);
    // PrintConfig.cpp:7361
    def = this.options.get_mut("support_object_xy_distance").expect("support_object_xy_distance");
    def.label = "Support/object XY distance".to_string();
    def.tooltip = "This controls the XY separation between an object and its support.".to_string();
    // PrintConfig.cpp:7393
    def = this.options.get_mut("support_on_build_plate_only").expect("support_on_build_plate_only");
    def.tooltip = "This setting only generates supports that begin on the build plate.".to_string();
    // PrintConfig.cpp:7408
    def = this.options.get_mut("support_remove_small_overhang").expect("support_remove_small_overhang");
    def.label = "Ignore small overhangs".to_string();
    def.tooltip = "Ignore small overhangs that possibly don't require support.".to_string();
    // PrintConfig.cpp:7417
    def = this.options.get_mut("support_top_z_distance").expect("support_top_z_distance");
    def.tooltip = "Z gap between the support's top and object.".to_string();
    def.min = 0.0;
    // PrintConfig.cpp:7436
    def = this.options.get_mut("support_bottom_z_distance").expect("support_bottom_z_distance");
    def.tooltip = "Z gap between the object and the support bottom. If Support Top Z Distance is 0 and the bottom has interface layers, this value is ignored and the support is printed in direct contact with the object (no gap).".to_string();
    def.min = 0.0;
    // PrintConfig.cpp:7459
    def = this.options.get_mut("support_filament").expect("support_filament");
    def.tooltip = "Filament to print support base and raft.\n\"Default\" means no specific filament for support and current filament is used.".to_string();
    // PrintConfig.cpp:7475
    def = this.options.get_mut("support_line_width").expect("support_line_width");
    def.r#type = ConfigOptionType::CoFloatOrPercent;
    def.tooltip = "Line width of support. If expressed as a %, it will be computed over the nozzle diameter.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "nozzle_diameter".to_string();
    def.max = 1000.0;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(0.0, false)));
    // PrintConfig.cpp:7487
    def = this.options.get_mut("support_interface_loop_pattern").expect("support_interface_loop_pattern");
    def.label = "Loop pattern interface".to_string();
    def.tooltip = "This covers the top contact layer of the supports with loops. It is disabled by default.".to_string();
    // PrintConfig.cpp:7494
    def = this.options.get_mut("support_interface_filament").expect("support_interface_filament");
    def.tooltip = "Filament to print support interface.\n\"Default\" means no specific filament for support interface and current filament is used.".to_string();
    // PrintConfig.cpp:7504
    def = this.options.get_mut("support_interface_top_layers").expect("support_interface_top_layers");
    def.tooltip = "This is the number of top interface layers.".to_string();
    // PrintConfig.cpp:7522
    def = this.options.get_mut("support_interface_bottom_layers").expect("support_interface_bottom_layers");
    def.tooltip = "Number of bottom interface layers.".to_string();
    // PrintConfig.cpp:7536
    def = this.options.get_mut("support_interface_spacing").expect("support_interface_spacing");
    def.tooltip = "Spacing of interface lines. Zero means solid interface.\nForce using solid interface when support ironing is enabled.".to_string();
    // PrintConfig.cpp:7547
    def = this.options.get_mut("support_bottom_interface_spacing").expect("support_bottom_interface_spacing");
    def.tooltip = "This is the spacing of bottom interface lines. 0 means solid interface.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:7556
    def = this.options.get_mut("support_interface_speed").expect("support_interface_speed");
    def.tooltip = "This is the speed for support interfaces.".to_string();
    // PrintConfig.cpp:7566
    def = this.options.get_mut("support_base_pattern").expect("support_base_pattern");
    def.tooltip = "Line pattern of support.\n\nThe Default option for Tree supports is Hollow, which means no base pattern. For other support types, the Default option is the Rectilinear pattern.\n\nNOTE: For Organic supports, the two walls are supported only with the Hollow/Default base pattern. The Lightning base pattern is supported only by Tree Slim/Strong/Hybrid supports. For the other support types, the Rectilinear will be used instead of Lightning.".to_string();
    // PrintConfig.cpp:7591
    def = this.options.get_mut("support_interface_pattern").expect("support_interface_pattern");
    def.tooltip = "This is the line pattern for support interfaces. The default pattern for non-soluble support interfaces is Rectilinear while the default pattern for soluble support interfaces is Concentric.".to_string();
    def.enum_values = strings(&["auto", "rectilinear", "concentric", "spiralinset", "rectilinear_interlaced", "grid"]);
    def.enum_labels = strings(&["Default", "Rectilinear", "Concentric", "Spiral Inset", "Rectilinear Interlaced", "Grid"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::SupportMaterialInterfacePattern>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::SupportMaterialInterfacePattern>::with_value(enums::SupportMaterialInterfacePattern::from_i32(0))));
    // PrintConfig.cpp:7611
    def = this.options.get_mut("support_base_pattern_spacing").expect("support_base_pattern_spacing");
    def.tooltip = "This determines the spacing between support lines.".to_string();
    // PrintConfig.cpp:7620
    def = this.options.get_mut("support_expansion").expect("support_expansion");
    def.label = "Normal support expansion".to_string();
    def.tooltip = "Expand (+) or shrink (-) the horizontal span of normal support.".to_string();
    // PrintConfig.cpp:7628
    def = this.options.get_mut("support_speed").expect("support_speed");
    def.tooltip = "This is the speed for support.".to_string();
    def.min = 1.0;
    // PrintConfig.cpp:7638
    def = this.options.get_mut("support_style").expect("support_style");
    def.tooltip = "Style and shape of the support.\n\nFor normal support, projecting the supports into a regular grid will create more stable supports (default), while snug support towers will save material and reduce object scarring.\n\nFor tree support, slim and organic style will merge branches more aggressively and save a lot of material (default organic), while hybrid style will create similar structure to normal support under large flat overhangs.".to_string();
    def.enum_values = strings(&["default", "grid", "snug", "organic", "tree_slim", "tree_strong", "tree_hybrid"]);
    def.enum_labels = strings(&["Default (Grid/Organic)", "Grid", "Snug", "Organic", "Tree Slim", "Tree Strong", "Tree Hybrid"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::SupportMaterialStyle>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::SupportMaterialStyle>::with_value(enums::SupportMaterialStyle::from_i32(0))));
    // PrintConfig.cpp:7667
    def = this.options.get_mut("independent_support_layer_height").expect("independent_support_layer_height");
    def.tooltip = "Support layer uses layer height independent with object layer. This is to support customizing Z-gap and save print time. This option will be invalid when the prime tower is enabled.".to_string();
    // PrintConfig.cpp:7675
    def = this.options.get_mut("support_threshold_angle").expect("support_threshold_angle");
    def.tooltip = "Support will be generated for overhangs whose slope angle is below the threshold. The smaller this value is, the steeper the overhang that can be printed without support.\n\nNote: If set to 0, normal supports use the Threshold overlap instead, while tree supports fall back to a default value of 30.".to_string();
    def.min = 0.0;
    // PrintConfig.cpp:7856
    def = this.options.get_mut("tree_support_branch_angle").expect("tree_support_branch_angle");
    def.label = "Tree support branch angle".to_string();
    def.tooltip = "This setting determines the maximum overhang angle that the branches of tree support are allowed to make. If the angle is increased, the branches can be printed more horizontally, allowing them to reach farther.".to_string();
    // PrintConfig.cpp:7890
    def = this.options.get_mut("tree_support_branch_distance").expect("tree_support_branch_distance");
    def.label = "Tree support branch distance".to_string();
    // PrintConfig.cpp:7937
    def = this.options.get_mut("tree_support_tip_diameter").expect("tree_support_tip_diameter");
    def.label = "Tip Diameter".to_string();
    def.tooltip = "Branch tip diameter for organic supports.".to_string();
    def.max = 100.0;
    // PrintConfig.cpp:7948
    def = this.options.get_mut("tree_support_branch_diameter").expect("tree_support_branch_diameter");
    def.label = "Tree support branch diameter".to_string();
    // PrintConfig.cpp:7958
    def = this.options.get_mut("tree_support_branch_diameter_angle").expect("tree_support_branch_diameter_angle");
    def.label = "Branch Diameter Angle".to_string();
    def.tooltip = "The angle of the branches' diameter as they gradually become thicker towards the bottom. An angle of 0 will cause the branches to have uniform thickness over their length. A bit of an angle can increase stability of the organic support.".to_string();
    // PrintConfig.cpp:7982
    def = this.options.get_mut("tree_support_wall_count").expect("tree_support_wall_count");
    def.tooltip = "This setting specifies the count of support walls in the range of [0,2]. 0 means auto.".to_string();
    def.min = 0.0;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(0)));
    // PrintConfig.cpp:8006
    def = this.options.get_mut("support_ironing_pattern").expect("support_ironing_pattern");
    def.label = "Support Ironing Pattern".to_string();
    def.tooltip = "The pattern that will be used when ironing.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["rectilinear", "concentric"]);
    def.enum_labels = strings(&["Rectilinear", "Concentric"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::InfillPattern>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::InfillPattern>::with_value(enums::InfillPattern::from_i32(2))));
    // PrintConfig.cpp:8018
    def = this.options.get_mut("support_ironing_flow").expect("support_ironing_flow");
    def.label = "Support Ironing flow".to_string();
    def.tooltip = "The amount of material to extrude during ironing. Relative to flow of normal support interface layer height. Too high value results in overextrusion on the surface.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:8030
    def = this.options.get_mut("support_ironing_spacing").expect("support_ironing_spacing");
    def.label = "Support Ironing line spacing".to_string();
    def.tooltip = "This is the distance between the lines used for ironing.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:8085
    def = this.options.get_mut("nozzle_temperature").expect("nozzle_temperature");
    def.nullable = false;
    def.tooltip = "Nozzle temperature after the first layer".to_string();
    def.sidetext = "℃".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![200])));
    // PrintConfig.cpp:8094
    def = this.options.get_mut("nozzle_temperature_range_low").expect("nozzle_temperature_range_low");
    def.sidetext = "℃".to_string();
    def.readonly = false;
    def.max = 1500.0;
    // PrintConfig.cpp:8102
    def = this.options.get_mut("nozzle_temperature_range_high").expect("nozzle_temperature_range_high");
    def.sidetext = "℃".to_string();
    def.readonly = false;
    def.max = 1500.0;
    // PrintConfig.cpp:8115
    def = this.options.get_mut("detect_thin_wall").expect("detect_thin_wall");
    def.label = "Detect thin walls".to_string();
    def.tooltip = "This detects thin walls which can’t contain two lines and uses a single line to print. It may not print as well because it’s not a closed loop.".to_string();
    // PrintConfig.cpp:8122
    def = this.options.get_mut("change_filament_gcode").expect("change_filament_gcode");
    def.tooltip = "This G-code is inserted when filament is changed, including T commands to trigger tool change.".to_string();
    // PrintConfig.cpp:8149
    def = this.options.get_mut("top_surface_line_width").expect("top_surface_line_width");
    def.r#type = ConfigOptionType::CoFloatOrPercent;
    def.tooltip = "Line width for top surfaces. If expressed as a %, it will be computed over the nozzle diameter.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "nozzle_diameter".to_string();
    def.max = 1000.0;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(0.0, false)));
    // PrintConfig.cpp:8161
    def = this.options.get_mut("top_surface_speed").expect("top_surface_speed");
    def.tooltip = "This is the speed for solid top surface infill.".to_string();
    def.min = 1.0;
    // PrintConfig.cpp:8171
    def = this.options.get_mut("top_shell_layers").expect("top_shell_layers");
    def.tooltip = "This is the number of solid layers of top shell, including the top surface layer. When the thickness calculated by this value is thinner than the top shell thickness, the top shell layers will be increased".to_string();
    def.sidetext = "layers".to_string();
    // PrintConfig.cpp:8180
    def = this.options.get_mut("top_shell_thickness").expect("top_shell_thickness");
    def.tooltip = "The number of top solid layers is increased when slicing if the thickness calculated by top shell layers is thinner than this value. This can avoid having too thin a shell when layer height is small. 0 means that this setting is disabled and thickness of top shell is determined simply by the number of top shell layers.".to_string();
    // PrintConfig.cpp:8189
    def = this.options.get_mut("top_color_penetration_layers").expect("top_color_penetration_layers");
    def.tooltip = "The number of layers, including the top surface layer, that take the color painted on a top surface. Set to 0 to use the top shell layers. A value larger than the top shell also colors the sparse infill below the painted area.".to_string();
    def.sidetext = "layers".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(0)));
    // PrintConfig.cpp:8231
    def = this.options.get_mut("travel_speed").expect("travel_speed");
    def.tooltip = "This is the speed at which traveling is done.".to_string();
    // PrintConfig.cpp:8251
    def = this.options.get_mut("wipe").expect("wipe");
    def.nullable = false;
    def.tooltip = "This moves the nozzle along the last extrusion path when retracting to clean any leaked material on the nozzle. This can minimize blobs when printing a new part after traveling.".to_string();
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[false])));
    // PrintConfig.cpp:8257
    def = this.options.get_mut("wipe_distance").expect("wipe_distance");
    def.nullable = false;
    def.label = "Wipe distance".to_string();
    def.tooltip = "Describe how long the nozzle will move along the last path when retracting.\n\nDepending on how long the wipe operation lasts, how fast and long the extruder/filament retraction settings are, a retraction move may be needed to retract the remaining filament.\n\nSetting a value in the retract amount before wipe setting below will perform any excess retraction before the wipe, else it will be performed after.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![1.0])));
    // PrintConfig.cpp:8276
    def = this.options.get_mut("enable_prime_tower").expect("enable_prime_tower");
    def.tooltip = "The wiping tower can be used to clean up residue on the nozzle and stabilize the chamber pressure inside the nozzle in order to avoid appearance defects when printing objects.".to_string();
    // PrintConfig.cpp:8308
    def = this.options.get_mut("flush_multiplier").expect("flush_multiplier");
    def.tooltip = "The actual flushing volumes is equal to the flush multiplier value multiplied by the flushing volumes in the table.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.3])));
    // PrintConfig.cpp:8334
    def = this.options.get_mut("prime_volume_mode").expect("prime_volume_mode");
    def.label = "Prime volume mode".to_string();
    def.tooltip = "Selects how the wipe-tower prime and flush volumes are computed on multi-extruder printers.".to_string();
    def.mode = ConfigOptionMode::ComDevelop;
    // PrintConfig.cpp:8363
    def = this.options.get_mut("prime_tower_width").expect("prime_tower_width");
    def.tooltip = "This is the width of prime towers.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(60.0)));
    // PrintConfig.cpp:8371
    def = this.options.get_mut("wipe_tower_rotation_angle").expect("wipe_tower_rotation_angle");
    def.label = "Wipe tower rotation angle".to_string();
    def.tooltip = "Wipe tower rotation angle with respect to X axis.".to_string();
    def.sidetext = "°".to_string();
    def.cli = "".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:8470
    def = this.options.get_mut("prime_tower_skip_points").expect("prime_tower_skip_points");
    def.tooltip = "The wall of prime tower will skip the start points of wipe path.".to_string();
    // PrintConfig.cpp:8476
    def = this.options.get_mut("prime_tower_flat_ironing").expect("prime_tower_flat_ironing");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:8480
    def = this.options.get_mut("enable_tower_interface_features").expect("enable_tower_interface_features");
    def.tooltip = "Enable optimized prime tower interface behavior when different materials meet.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    // PrintConfig.cpp:8492
    def = this.options.get_mut("prime_tower_infill_gap").expect("prime_tower_infill_gap");
    def.tooltip = "Infill gap.".to_string();
    // PrintConfig.cpp:8500
    def = this.options.get_mut("flush_into_infill").expect("flush_into_infill");
    def.tooltip = "Purging after filament change will be done inside objects' infills. This may lower the amount of waste and decrease the print time. If the walls are printed with transparent filament, the mixed color infill will be visible. It will not take effect unless the prime tower is enabled.".to_string();
    // PrintConfig.cpp:8506
    def = this.options.get_mut("flush_into_support").expect("flush_into_support");
    def.tooltip = "Purging after filament change will be done inside objects' support. This may lower the amount of waste and decrease the print time. It will not take effect unless a prime tower is enabled.".to_string();
    // PrintConfig.cpp:8512
    def = this.options.get_mut("flush_into_objects").expect("flush_into_objects");
    def.tooltip = "This object will be used to purge the nozzle after a filament change to save filament and decrease the print time. Colors of the objects will be mixed as a result. It will not take effect unless the prime tower is enabled.".to_string();
    // PrintConfig.cpp:8565
    def = this.options.get_mut("xy_hole_compensation").expect("xy_hole_compensation");
    def.tooltip = "Holes in objects will expand or contract in the XY plane by the set value. Positive values make holes bigger and negative values make holes smaller. This function is used to adjust sizes slightly when objects have assembly issues.".to_string();
    // PrintConfig.cpp:8573
    def = this.options.get_mut("xy_contour_compensation").expect("xy_contour_compensation");
    def.tooltip = "Contours of objects will expand or contract in the XY plane by the set value. Positive values make contours bigger and negative values make contours smaller. This function is used to adjust sizes slightly when objects have assembly issues.".to_string();
    // PrintConfig.cpp:8643
    def = this.options.get_mut("use_relative_e_distances").expect("use_relative_e_distances");
    def.tooltip = "Relative extrusion is recommended when using \"label_objects\" option. Some extruders work better with this option unchecked (absolute extrusion mode). Wipe tower is only compatible with relative mode. It is recommended on most printers. Default is checked.".to_string();
    // PrintConfig.cpp:8652
    def = this.options.get_mut("wall_generator").expect("wall_generator");
    def.tooltip = "The classic wall generator produces walls with constant extrusion width and for very thin areas, gap-fill is used. The Arachne engine produces walls with variable extrusion width.".to_string();
    // PrintConfig.cpp:8664
    def = this.options.get_mut("wall_transition_length").expect("wall_transition_length");
    def.tooltip = "When transitioning between different numbers of walls as the part becomes thinner, a certain amount of space is allotted to split or join the wall segments. It's expressed as a percentage over nozzle diameter.".to_string();
    // PrintConfig.cpp:8673
    def = this.options.get_mut("wall_transition_filter_deviation").expect("wall_transition_filter_deviation");
    def.tooltip = "Prevent transitioning back and forth between one extra wall and one less. This margin extends the range of extrusion widths which follow to [Minimum wall width - margin, 2 * Minimum wall width + margin].\n\nIncreasing this margin reduces the number of transitions, which reduces the number of extrusion starts/stops and travel time. However, large extrusion width variation can lead to under- or overextrusion problems.\n\nIt's expressed as a percentage over nozzle diameter.".to_string();
    // PrintConfig.cpp:8688
    def = this.options.get_mut("wall_transition_angle").expect("wall_transition_angle");
    def.tooltip = "When to create transitions between even and odd numbers of walls. A wedge shape with an angle greater than this setting will not have transitions and no walls will be printed in the center to fill the remaining space. Reducing this setting reduces the number and length of these center walls, but may leave gaps or overextrude.".to_string();
    // PrintConfig.cpp:8701
    def = this.options.get_mut("wall_distribution_count").expect("wall_distribution_count");
    def.tooltip = "The number of walls, counted from the center, over which the variation needs to be spread. Lower values mean that the outer walls don't change in width.".to_string();
    // PrintConfig.cpp:8710
    def = this.options.get_mut("min_feature_size").expect("min_feature_size");
    def.tooltip = "Minimum thickness of thin features. Model features that are thinner than this value will not be printed, while features thicker than than this value will be widened to the minimum wall width. It's expressed as a percentage over nozzle diameter.".to_string();
    // PrintConfig.cpp:8767
    def = this.options.get_mut("min_bead_width").expect("min_bead_width");
    def.tooltip = "Width of the wall that will replace thin features (according to the Minimum feature size) of the model. If the Minimum wall width is thinner than the thickness of the feature, the wall will become as thick as the feature itself. It's expressed as a percentage over nozzle diameter.".to_string();
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_retraction_length").expect("filament_retraction_length");
    def.tooltip = "Some amount of material in extruder is pulled back to avoid ooze during long travel. Set zero to disable retraction.".to_string();
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_z_hop").expect("filament_z_hop");
    def.label = "Z-hop height".to_string();
    def.tooltip = "Whenever there is a retraction, the nozzle is lifted a little to create clearance between the nozzle and the print. This prevents the nozzle from hitting the print when traveling more. Using spiral lines to lift Z can prevent stringing.".to_string();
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
    def.label = "Retraction speed".to_string();
    def.full_label = "Retraction speed".to_string();
    def.tooltip = "Speed for retracting filament from the nozzle.".to_string();
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_deretraction_speed").expect("filament_deretraction_speed");
    def.label = "Deretraction speed".to_string();
    def.full_label = "Deretraction speed".to_string();
    def.tooltip = "Speed for reloading filament into the nozzle. Zero means same speed of retraction.".to_string();
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_retraction_minimum_travel").expect("filament_retraction_minimum_travel");
    def.tooltip = "Only trigger retraction when the travel distance is longer than this threshold.".to_string();
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_retract_length_toolchange").expect("filament_retract_length_toolchange");
    def.label = "Retraction Length (Toolchange)".to_string();
    def.full_label = "".to_string();
    def.tooltip = "When retraction is triggered before changing tool, filament is pulled back by the specified amount (the length is measured on raw filament, before it enters the extruder).".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatsNullable::from_values(vec![10.0])));
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_retract_restart_extra_toolchange").expect("filament_retract_restart_extra_toolchange");
    def.label = "Extra length on restart (Toolchange)".to_string();
    def.full_label = "".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatsNullable::from_values(vec![0.0])));
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_wipe_distance").expect("filament_wipe_distance");
    def.label = "Wipe distance".to_string();
    def.tooltip = "Describe how long the nozzle will move along the last path when retracting.\n\nDepending on how long the wipe operation lasts, how fast and long the extruder/filament retraction settings are, a retraction move may be needed to retract the remaining filament.\n\nSetting a value in the retract amount before wipe setting below will perform any excess retraction before the wipe, else it will be performed after.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloatsNullable::from_values(vec![1.0])));
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_retract_when_changing_layer").expect("filament_retract_when_changing_layer");
    def.label = "Retract on layer change".to_string();
    def.tooltip = "This forces a retraction on layer changes.".to_string();
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_wipe").expect("filament_wipe");
    def.tooltip = "This moves the nozzle along the last extrusion path when retracting to clean any leaked material on the nozzle. This can minimize blobs when printing a new part after traveling.".to_string();
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_retract_before_wipe").expect("filament_retract_before_wipe");
    def.tooltip = "This is the length of fast retraction before a wipe, relative to retraction length.".to_string();
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_long_retractions_when_cut").expect("filament_long_retractions_when_cut");
    def.label = "Long retraction when cut (beta)".to_string();
    def.tooltip = "Experimental feature: Retracting and cutting off the filament at a longer distance during changes to minimize purge. While this reduces flush significantly, it may also raise the risk of nozzle clogs or other printing problems.".to_string();
    // PrintConfig.cpp, a generated key
    def = this.options.get_mut("filament_retraction_distances_when_cut").expect("filament_retraction_distances_when_cut");
    def.tooltip = "Experimental feature: Retraction length before cutting off during filament change.".to_string();
    // PrintConfig.cpp:8853
    def = this.options.get_mut("group_algo_with_time").expect("group_algo_with_time");
    def.mode = ConfigOptionMode::ComDevelop;
    // PrintConfig.cpp:8866
    def = this.options.get_mut("handle_hotend_as_extruder").expect("handle_hotend_as_extruder");
    def.mode = ConfigOptionMode::ComDevelop;
    // PrintConfig.cpp:8903
    def = this.options.get_mut("filament_pre_cooling_temperature").expect("filament_pre_cooling_temperature");
    def.sidetext = "℃".to_string();
    // PrintConfig.cpp:8932
    def = this.options.get_mut("filament_pre_cooling_temperature_nc").expect("filament_pre_cooling_temperature_nc");
    def.tooltip = "To prevent oozing, the nozzle temperature will be cooled during ramming. 0 means disabled.\n\nNote: only a cooldown command and fan activation are triggered, reaching the target temperature is not guaranteed.".to_string();
    def.sidetext = "℃".to_string();
    // PrintConfig.cpp:8995
    def = this.options.get_mut("filament_preheat_temperature_delta").expect("filament_preheat_temperature_delta");
    def.sidetext = "℃".to_string();
    // PrintConfig.cpp:9003
    def = this.options.get_mut("detect_narrow_internal_solid_infill").expect("detect_narrow_internal_solid_infill");
    def.label = "Detect narrow internal solid infills".to_string();
    def.tooltip = "This option will auto-detect narrow internal solid infill areas. If enabled, the concentric pattern will be used for the area to speed up printing. Otherwise, the rectilinear pattern will be used by default.".to_string();
    // PrintConfig.cpp:9137
    def = this.options.get_mut("display_width").expect("display_width");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9143
    def = this.options.get_mut("display_height").expect("display_height");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9149
    def = this.options.get_mut("display_pixels_x").expect("display_pixels_x");
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9156
    def = this.options.get_mut("display_pixels_y").expect("display_pixels_y");
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9163
    def = this.options.get_mut("display_mirror_x").expect("display_mirror_x");
    def.label = "".to_string();
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9170
    def = this.options.get_mut("display_mirror_y").expect("display_mirror_y");
    def.label = "".to_string();
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9177
    def = this.options.get_mut("display_orientation").expect("display_orientation");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9188
    def = this.options.get_mut("fast_tilt_time").expect("fast_tilt_time");
    def.label = "".to_string();
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9197
    def = this.options.get_mut("slow_tilt_time").expect("slow_tilt_time");
    def.label = "".to_string();
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9206
    def = this.options.get_mut("area_fill").expect("area_fill");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9214
    def = this.options.get_mut("relative_correction").expect("relative_correction");
    def.label = "".to_string();
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9222
    def = this.options.get_mut("relative_correction_x").expect("relative_correction_x");
    def.label = "".to_string();
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9230
    def = this.options.get_mut("relative_correction_y").expect("relative_correction_y");
    def.label = "".to_string();
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9238
    def = this.options.get_mut("relative_correction_z").expect("relative_correction_z");
    def.label = "".to_string();
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9246
    def = this.options.get_mut("absolute_correction").expect("absolute_correction");
    def.label = "".to_string();
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9253
    def = this.options.get_mut("elefant_foot_min_width").expect("elefant_foot_min_width");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9262
    def = this.options.get_mut("gamma_correction").expect("gamma_correction");
    def.label = "".to_string();
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9274
    def = this.options.get_mut("material_colour").expect("material_colour");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9280
    def = this.options.get_mut("material_type").expect("material_type");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9292
    def = this.options.get_mut("initial_layer_height").expect("initial_layer_height");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9299
    def = this.options.get_mut("bottle_volume").expect("bottle_volume");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9306
    def = this.options.get_mut("bottle_weight").expect("bottle_weight");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9313
    def = this.options.get_mut("material_density").expect("material_density");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9320
    def = this.options.get_mut("bottle_cost").expect("bottle_cost");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9327
    def = this.options.get_mut("faded_layers").expect("faded_layers");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9335
    def = this.options.get_mut("min_exposure_time").expect("min_exposure_time");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9343
    def = this.options.get_mut("max_exposure_time").expect("max_exposure_time");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9351
    def = this.options.get_mut("exposure_time").expect("exposure_time");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9358
    def = this.options.get_mut("min_initial_exposure_time").expect("min_initial_exposure_time");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9366
    def = this.options.get_mut("max_initial_exposure_time").expect("max_initial_exposure_time");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9374
    def = this.options.get_mut("initial_exposure_time").expect("initial_exposure_time");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9381
    def = this.options.get_mut("material_correction").expect("material_correction");
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9388
    def = this.options.get_mut("material_correction_x").expect("material_correction_x");
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9395
    def = this.options.get_mut("material_correction_y").expect("material_correction_y");
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9402
    def = this.options.get_mut("material_correction_z").expect("material_correction_z");
    def.full_label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9415
    def = this.options.get_mut("default_sla_material_profile").expect("default_sla_material_profile");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9427
    def = this.options.get_mut("default_sla_print_profile").expect("default_sla_print_profile");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9439
    def = this.options.get_mut("supports_enable").expect("supports_enable");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9446
    def = this.options.get_mut("support_head_front_diameter").expect("support_head_front_diameter");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9455
    def = this.options.get_mut("support_head_penetration").expect("support_head_penetration");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9464
    def = this.options.get_mut("support_head_width").expect("support_head_width");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9474
    def = this.options.get_mut("support_pillar_diameter").expect("support_pillar_diameter");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9484
    def = this.options.get_mut("support_small_pillar_diameter_percent").expect("support_small_pillar_diameter_percent");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9494
    def = this.options.get_mut("support_max_bridges_on_pillar").expect("support_max_bridges_on_pillar");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9502
    def = this.options.get_mut("support_pillar_connection_mode").expect("support_pillar_connection_mode");
    def.label = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9515
    def = this.options.get_mut("support_buildplate_only").expect("support_buildplate_only");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9522
    def = this.options.get_mut("support_pillar_widening_factor").expect("support_pillar_widening_factor");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9531
    def = this.options.get_mut("support_base_diameter").expect("support_base_diameter");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9541
    def = this.options.get_mut("support_base_height").expect("support_base_height");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9550
    def = this.options.get_mut("support_base_safety_distance").expect("support_base_safety_distance");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9560
    def = this.options.get_mut("support_critical_angle").expect("support_critical_angle");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9570
    def = this.options.get_mut("support_max_bridge_length").expect("support_max_bridge_length");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9579
    def = this.options.get_mut("support_max_pillar_link_distance").expect("support_max_pillar_link_distance");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9588
    def = this.options.get_mut("support_object_elevation").expect("support_object_elevation");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9598
    def = this.options.get_mut("support_points_density_relative").expect("support_points_density_relative");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9606
    def = this.options.get_mut("support_points_minimal_distance").expect("support_points_minimal_distance");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9614
    def = this.options.get_mut("pad_enable").expect("pad_enable");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9621
    def = this.options.get_mut("pad_wall_thickness").expect("pad_wall_thickness");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9631
    def = this.options.get_mut("pad_wall_height").expect("pad_wall_height");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9641
    def = this.options.get_mut("pad_brim_size").expect("pad_brim_size");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9651
    def = this.options.get_mut("pad_max_merge_distance").expect("pad_max_merge_distance");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9660
    def = this.options.get_mut("pad_wall_slope").expect("pad_wall_slope");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9670
    def = this.options.get_mut("pad_around_object").expect("pad_around_object");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9677
    def = this.options.get_mut("pad_around_object_everywhere").expect("pad_around_object_everywhere");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9684
    def = this.options.get_mut("pad_object_gap").expect("pad_object_gap");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9694
    def = this.options.get_mut("pad_object_connector_stride").expect("pad_object_connector_stride");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9703
    def = this.options.get_mut("pad_object_connector_width").expect("pad_object_connector_width");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9712
    def = this.options.get_mut("pad_object_connector_penetration").expect("pad_object_connector_penetration");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9721
    def = this.options.get_mut("hollowing_enable").expect("hollowing_enable");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9728
    def = this.options.get_mut("hollowing_min_thickness").expect("hollowing_min_thickness");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    def.sidetext = "".to_string();
    // PrintConfig.cpp:9738
    def = this.options.get_mut("hollowing_quality").expect("hollowing_quality");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9747
    def = this.options.get_mut("hollowing_closing_distance").expect("hollowing_closing_distance");
    def.label = "".to_string();
    def.category = "".to_string();
    def.tooltip = "".to_string();
    // PrintConfig.cpp:9757
    def = this.options.get_mut("material_print_speed").expect("material_print_speed");
    def.label = "".to_string();
    def.tooltip = "".to_string();
}

/// The options Bambu Studio does not have.
pub fn added(this: &mut PrintConfigDef) {
    let mut def: &mut ConfigOptionDef;
    // PrintConfig.cpp:1047
    def = this.add("support_parallel_printheads", ConfigOptionType::CoBool);
    def.label = "Support parallel printheads".to_string();
    def.printer_technology = PrinterTechnology::PtAny;
    def.tooltip = "Enable printer settings for machines that can use multiple printheads in parallel.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:1053
    def = this.add("parallel_printheads_count", ConfigOptionType::CoInt);
    def.label = "Parallel printheads count".to_string();
    def.printer_technology = PrinterTechnology::PtAny;
    def.tooltip = "Set the number of parallel printheads for machines like OrangeStorm Giga printer.".to_string();
    def.min = 1.0;
    def.max = 4.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(1)));
    // PrintConfig.cpp:1061
    def = this.add("parallel_printheads_bed_exclude_areas", ConfigOptionType::CoStrings);
    def.label = "Parallel printheads bed exclude areas".to_string();
    def.printer_technology = PrinterTechnology::PtAny;
    def.tooltip = "Ordered list of bed exclude areas by parallel printhead count. Item 1 applies to one printhead, item 2 to two printheads, and so on. Leave an item empty for no excluded area.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionStrings::new()));
    // PrintConfig.cpp:1077
    def = this.add("bed_exclude_volumes", ConfigOptionType::CoString);
    def.gui_type = GUIType::OneString;
    def.label = "Toolhead collision volumes".to_string();
    def.printer_technology = PrinterTechnology::PtAny;
    def.tooltip = "Collision volumes used for model and generated-material exclusion, G-code checking, and travel avoidance. Use \"XxY, XxY, ...\" for a full-height polygon or \"ZMIN..ZMAX;XxY, XxY, ...\" for a Z-limited volume. Separate multiple volumes with \"|\". These volumes are additional to the excluded bed area. Automatic arrangement conservatively uses the bounding box of a non-convex volume.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp:1087
    def = this.add("bed_exclude_volume_mode", ConfigOptionType::CoEnum);
    def.label = "Collision volume behavior".to_string();
    def.printer_technology = PrinterTechnology::PtAny;
    def.tooltip = "Choose whether all nozzles use the same collision volumes, derive toolhead-relative volumes from each nozzle's XY offset, or configure independent volumes for every extruder. In individual mode, select each extruder on the Extruder page to configure its volumes.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["shared", "toolhead_offset", "per_extruder"]);
    def.enum_labels = strings(&["Shared by all nozzles", "Toolhead-relative (nozzle offsets)", "Individual per extruder"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::BedExcludeVolumeMode>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::BedExcludeVolumeMode>::with_value(enums::BedExcludeVolumeMode::from_i32(0))));
    // PrintConfig.cpp:1097
    def = this.add("extruder_bed_exclude_volumes", ConfigOptionType::CoStrings);
    def.gui_type = GUIType::OneString;
    def.label = "Extruder collision volumes".to_string();
    def.printer_technology = PrinterTechnology::PtAny;
    def.tooltip = "Collision volumes used only by this extruder in individual mode. Use the same polygon and optional Z-range format as the shared collision volumes. Leave empty for no collision volumes on this extruder. Automatic arrangement conservatively uses the bounding box of a non-convex volume.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionStrings::from_values(vec!["".to_string()])));
    // PrintConfig.cpp:1125
    def = this.add("elefant_foot_compensation_layers", ConfigOptionType::CoInt);
    def.label = "Elephant foot compensation layers".to_string();
    def.printer_technology = PrinterTechnology::PtAny;
    def.category = "Quality".to_string();
    def.tooltip = "The number of layers on which the elephant foot compensation will be active. The first layer will be shrunk by the elephant foot compensation value, then the next layers will be linearly shrunk less, up to the layer indicated by this value.".to_string();
    def.sidetext = "layers".to_string();
    def.min = 1.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(1)));
    // PrintConfig.cpp:1136
    def = this.add("elefant_foot_layers_density", ConfigOptionType::CoPercent);
    def.label = "Elephant foot layers density".to_string();
    def.printer_technology = PrinterTechnology::PtAny;
    def.category = "Quality".to_string();
    def.tooltip = "Density of internal solid infill for Elephant foot layers compensation.\nThe initial value for the second layer is set.\nSubsequent layers become linearly denser by the height specified in elefant_foot_compensation_layers.".to_string();
    def.sidetext = "%".to_string();
    def.min = 50.0;
    def.max = 100.0;
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionPercent::with_value(100.0)));
    // PrintConfig.cpp:1174
    def = this.add("preferred_orientation", ConfigOptionType::CoFloat);
    def.label = "Preferred orientation".to_string();
    def.printer_technology = PrinterTechnology::PtAny;
    def.tooltip = "Automatically orient STL files on the Z axis upon initial import.".to_string();
    def.sidetext = "°".to_string();
    def.min = -360.0;
    def.max = 360.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:1191
    def = this.add("bbl_use_printhost", ConfigOptionType::CoBool);
    def.label = "Use 3rd-party print host".to_string();
    def.printer_technology = PrinterTechnology::PtAny;
    def.tooltip = "Allow controlling BambuLab's printer through 3rd party print hosts.".to_string();
    def.cli = "~~~noCLI".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:1198
    def = this.add("use_3mf", ConfigOptionType::CoBool);
    def.label = "Use 3MF instead of G-code".to_string();
    def.printer_technology = PrinterTechnology::PtAny;
    def.tooltip = "Enable this if the printer accepts a 3MF file as the print job. When enabled, Orca Slicer sends the sliced file as a .gcode.3mf, instead of a plain .gcode file.".to_string();
    def.cli = "~~~noCLI".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:1206
    def = this.add("printer_agent", ConfigOptionType::CoString);
    def.label = "Printer Agent".to_string();
    def.printer_technology = PrinterTechnology::PtAny;
    def.tooltip = "Select the network agent implementation for printer communication.".to_string();
    def.cli = "~~~noCLI".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp:1243
    def = this.add("flashforge_serial_number", ConfigOptionType::CoString);
    def.label = "Serial Number".to_string();
    def.printer_technology = PrinterTechnology::PtAny;
    def.tooltip = "Flashforge local API requires the printer serial number.".to_string();
    def.cli = "~~~noCLI".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp, a generated key
    def = this.add("print_plugin_config_overrides", ConfigOptionType::CoString);
    def.gui_type = GUIType::PluginConfig;
    def.label = "Capabilities".to_string();
    def.printer_technology = PrinterTechnology::PtAny;
    def.tooltip = "Configuration for the plugin capabilities this preset uses, overriding the global Capabilities configuration. Stored as a raw JSON array and edited through the dialog behind the button, never typed in directly.".to_string();
    def.cli = "~~~noCLI".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp, a generated key
    def = this.add("printer_plugin_config_overrides", ConfigOptionType::CoString);
    def.gui_type = GUIType::PluginConfig;
    def.label = "Capabilities".to_string();
    def.printer_technology = PrinterTechnology::PtAny;
    def.tooltip = "Configuration for the plugin capabilities this preset uses, overriding the global Capabilities configuration. Stored as a raw JSON array and edited through the dialog behind the button, never typed in directly.".to_string();
    def.cli = "~~~noCLI".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp, a generated key
    def = this.add("filament_plugin_config_overrides", ConfigOptionType::CoString);
    def.gui_type = GUIType::PluginConfig;
    def.label = "Capabilities".to_string();
    def.printer_technology = PrinterTechnology::PtAny;
    def.tooltip = "Configuration for the plugin capabilities this preset uses, overriding the global Capabilities configuration. Stored as a raw JSON array and edited through the dialog behind the button, never typed in directly.".to_string();
    def.cli = "~~~noCLI".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp:1374
    def = this.add("textured_cool_plate_temp", ConfigOptionType::CoInts);
    def.label = "Other layers".to_string();
    def.full_label = "Bed temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This is the bed temperature for layers except for the first one. A value of 0 means the filament does not support printing on the Textured Cool Plate.".to_string();
    def.sidetext = "℃".to_string();
    def.min = 0.0;
    def.max = 300.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![40])));
    // PrintConfig.cpp:1428
    def = this.add("textured_cool_plate_temp_initial_layer", ConfigOptionType::CoInts);
    def.label = "First layer".to_string();
    def.full_label = "First layer bed temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This is the bed temperature of the first layer. A value of 0 means the filament does not support printing on the Textured Cool Plate.".to_string();
    def.sidetext = "℃".to_string();
    def.min = 0.0;
    def.max = 120.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![40])));
    // PrintConfig.cpp:1485
    def = this.add("default_bed_type", ConfigOptionType::CoString);
    def.label = "Default bed type".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Default bed type for the printer (supports both numeric and string format).".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp:1570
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
    // PrintConfig.cpp:1660
    def = this.add("internal_bridge_angle", ConfigOptionType::CoFloat);
    def.label = "Internal bridge infill direction".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Internal Bridging angle override.\nIf left to zero, the bridging angle will be calculated automatically for each specific bridge.\nOtherwise the provided angle will be used according to:\n - The absolute coordinates\n - The absolute coordinates + Model rotation: If Align directions to model is enabled\n - The optimal automatic angle + this value: If 'Relative Bridge Angle' is enabled\n\nUse 180° for zero absolute angle.".to_string();
    def.sidetext = "°".to_string();
    def.min = 0.0;
    def.max = 180.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:1677
    def = this.add("relative_bridge_angle", ConfigOptionType::CoBool);
    def.label = "Relative bridge angle".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "When enabled, the bridge angle values are added to the automatically calculated bridge direction instead of overriding it.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:1684
    def = this.add("bridge_density", ConfigOptionType::CoPercent);
    def.label = "External bridge density".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Controls the density (spacing) of external bridge lines.\nTheoretically, 100% means a solid bridge, but due to the tendency of bridge extrusions to sag, 100% may not be sufficient.\n\n- Higher than 100% density (Recommended Max 125%):\n  - Pros: Produces smoother bridge surfaces, as overlapping lines provide additional support during printing.\n  - Cons: Can cause overextrusion, which may reduce lower and upper surface quality and increase the risk of warping.\n\n- Lower than 100% density (Min 10%):\n  - Pros: Can create a string-like first layer. Faster and with better cooling because there is more space for air to circulate around the extruded bridge.\n  - Cons: May lead to sagging and poorer surface finish.".to_string();
    def.sidetext = "%".to_string();
    def.min = 10.0;
    def.max = 125.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPercent::with_value(100.0)));
    // PrintConfig.cpp:1701
    def = this.add("internal_bridge_density", ConfigOptionType::CoPercent);
    def.label = "Internal bridge density".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Controls the density (spacing) of internal bridge lines.\nInternal bridges act as intermediate support between sparse infill and top solid infill and can strongly affect top surface quality.\n\n- Higher than 100% density (Recommended Max 125%):\n  - Pros: Improves internal bridge strength and support under top layers, reducing sagging and improving top-surface finish.\n  - Cons: Increases material use and print time; excessive density may cause overextrusion and internal stresses.\n\n- Lower than 100% density (Min 10%):\n  - Pros: Can reduce pillowing and improve cooling (more airflow through the bridge), and may speed up printing.\n  - Cons: May reduce internal support, increasing the risk of sagging and top surface defects.\n\nThis option works particularly well when combined with the second internal bridge over infill option to improve bridging further before solid infill is extruded.".to_string();
    def.sidetext = "%".to_string();
    def.min = 10.0;
    def.max = 125.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPercent::with_value(100.0)));
    // PrintConfig.cpp:1731
    def = this.add("bridge_line_width", ConfigOptionType::CoFloatOrPercent);
    def.label = "Bridge".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Line width of the Bridge. If expressed as a %, it will be computed over the nozzle diameter.\nRecommended to use with a higher Bridge density or Bridge flow ratio.\n\nThe maximum value is 100% or the nozzle diameter.\nIf set to 0, the line width will match the Internal solid infill width, or the nozzle diameter for thick bridges.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "nozzle_diameter".to_string();
    def.min = 0.0;
    def.max = 100.0;
    def.max_literal = 10.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(100.0, true)));
    // PrintConfig.cpp:1746
    def = this.add("internal_bridge_flow", ConfigOptionType::CoFloat);
    def.label = "Internal bridge flow ratio".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "This value governs the thickness of the internal bridge layer. This is the first layer over sparse infill so increasing it may increase strength and upper layer quality.\nValues above 1.0: Increase the amount of material while maintaining line spacing. This can improve line contact and strength.\nValues below 1.0: Reduce the amount of material while adjusting line spacing to maintain contact. This can improve sagging.\n\nThe actual bridge flow used is calculated by multiplying this value with the filament flow ratio, and if set, the object's flow ratio.".to_string();
    def.min = 0.0;
    def.max = 2.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(1.0)));
    // PrintConfig.cpp:1770
    def = this.add("bottom_solid_infill_flow_ratio", ConfigOptionType::CoFloat);
    def.label = "Bottom surface flow ratio".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Advanced".to_string();
    def.tooltip = "This factor affects the amount of material for bottom solid infill.\n\nThe actual bottom solid infill flow used is calculated by multiplying this value with the filament flow ratio, and if set, the object's flow ratio.".to_string();
    def.min = 0.0;
    def.max = 2.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(1.0)));
    // PrintConfig.cpp:1780
    def = this.add("set_other_flow_ratios", ConfigOptionType::CoBool);
    def.label = "Set other flow ratios".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Advanced".to_string();
    def.tooltip = "Change flow ratios for other extrusion path types.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:1787
    def = this.add("first_layer_flow_ratio", ConfigOptionType::CoFloat);
    def.label = "First layer flow ratio".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Advanced".to_string();
    def.tooltip = "This factor affects the amount of material on the first layer for the extrusion path roles listed in this section.\n\nFor the first layer, the actual flow ratio for each path role (does not affect brims and skirts) will be multiplied by this value.".to_string();
    def.min = 0.0;
    def.max = 2.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(1.0)));
    // PrintConfig.cpp:1797
    def = this.add("outer_wall_flow_ratio", ConfigOptionType::CoFloat);
    def.label = "Outer wall flow ratio".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Advanced".to_string();
    def.tooltip = "This factor affects the amount of material for outer walls.\n\nThe actual outer wall flow used is calculated by multiplying this value by the filament flow ratio, and if set, the object's flow ratio.".to_string();
    def.min = 0.0;
    def.max = 2.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(1.0)));
    // PrintConfig.cpp:1807
    def = this.add("inner_wall_flow_ratio", ConfigOptionType::CoFloat);
    def.label = "Inner wall flow ratio".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Advanced".to_string();
    def.tooltip = "This factor affects the amount of material for inner walls.\n\nThe actual inner wall flow used is calculated by multiplying this value by the filament flow ratio, and if set, the object's flow ratio.".to_string();
    def.min = 0.0;
    def.max = 2.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(1.0)));
    // PrintConfig.cpp:1817
    def = this.add("overhang_flow_ratio", ConfigOptionType::CoFloat);
    def.label = "Overhang flow ratio".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Advanced".to_string();
    def.tooltip = "This factor affects the amount of material for overhangs.\n\nThe actual overhang flow used is calculated by multiplying this value by the filament flow ratio, and if set, the object's flow ratio.".to_string();
    def.min = 0.0;
    def.max = 2.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(1.0)));
    // PrintConfig.cpp:1827
    def = this.add("sparse_infill_flow_ratio", ConfigOptionType::CoFloat);
    def.label = "Sparse infill flow ratio".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Advanced".to_string();
    def.tooltip = "This factor affects the amount of material for sparse infill.\n\nThe actual sparse infill flow used is calculated by multiplying this value by the filament flow ratio, and if set, the object's flow ratio.".to_string();
    def.min = 0.0;
    def.max = 2.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(1.0)));
    // PrintConfig.cpp:1837
    def = this.add("internal_solid_infill_flow_ratio", ConfigOptionType::CoFloat);
    def.label = "Internal solid infill flow ratio".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Advanced".to_string();
    def.tooltip = "This factor affects the amount of material for internal solid infill.\n\nThe actual internal solid infill flow used is calculated by multiplying this value by the filament flow ratio, and if set, the object's flow ratio.".to_string();
    def.min = 0.0;
    def.max = 2.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(1.0)));
    // PrintConfig.cpp:1847
    def = this.add("gap_fill_flow_ratio", ConfigOptionType::CoFloat);
    def.label = "Gap fill flow ratio".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Advanced".to_string();
    def.tooltip = "This factor affects the amount of material for filling the gaps.\n\nThe actual gap filling flow used is calculated by multiplying this value by the filament flow ratio, and if set, the object's flow ratio.".to_string();
    def.min = 0.0;
    def.max = 2.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(1.0)));
    // PrintConfig.cpp:1857
    def = this.add("support_flow_ratio", ConfigOptionType::CoFloat);
    def.label = "Support flow ratio".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Advanced".to_string();
    def.tooltip = "This factor affects the amount of material for support.\n\nThe actual support flow used is calculated by multiplying this value by the filament flow ratio, and if set, the object's flow ratio.".to_string();
    def.min = 0.0;
    def.max = 2.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(1.0)));
    // PrintConfig.cpp:1867
    def = this.add("support_interface_flow_ratio", ConfigOptionType::CoFloat);
    def.label = "Support interface flow ratio".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Advanced".to_string();
    def.tooltip = "This factor affects the amount of material for the support interface.\n\nThe actual support interface flow used is calculated by multiplying this value by the filament flow ratio, and if set, the object's flow ratio.".to_string();
    def.min = 0.0;
    def.max = 2.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(1.0)));
    // PrintConfig.cpp:1884
    def = this.add("only_one_wall_top", ConfigOptionType::CoBool);
    def.label = "Only one wall on top surfaces".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Use only one wall on flat top surfaces, to give more space to the top infill pattern.".to_string();
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:1891
    def = this.add("min_width_top_surface", ConfigOptionType::CoFloatOrPercent);
    def.label = "One wall threshold".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "If a top surface has to be printed and it's partially covered by another layer, it won't be considered at a top layer where its width is below this value. This can be useful to not let the 'one perimeter on top' trigger on surface that should be covered only by perimeters. This value can be a mm or a % of the perimeter extrusion width.\n\nWarning: If enabled, artifacts can be created if you have some thin features on the next layer, like letters. Set this setting to 0 to remove these artifacts.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "inner_wall_line_width".to_string();
    def.min = 0.0;
    def.max_literal = 15.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(300.0, true)));
    // PrintConfig.cpp:1912
    def = this.add("extra_perimeters_on_overhangs", ConfigOptionType::CoBool);
    def.label = "Extra perimeters on overhangs".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Create additional perimeter paths over steep overhangs and areas where bridges cannot be anchored.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:1919
    def = this.add("overhang_reverse", ConfigOptionType::CoBool);
    def.label = "Reverse on even".to_string();
    def.full_label = "Overhang reversal".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Extrude perimeters that have a part over an overhang in the reverse direction on even layers. This alternating pattern can drastically improve steep overhangs.\n\nThis setting can also help reduce part warping due to the reduction of stresses in the part walls.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:1927
    def = this.add("overhang_reverse_internal_only", ConfigOptionType::CoBool);
    def.label = "Reverse only internal perimeters".to_string();
    def.full_label = "Reverse only internal perimeters".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Apply the reverse perimeters logic only on internal perimeters.\n\nThis setting greatly reduces part stresses as they are now distributed in alternating directions. This should reduce part warping while also maintaining external wall quality. This feature can be very useful for warp prone material, like ABS/ASA, and also for elastic filaments, like TPU and Silk PLA. It can also help reduce warping on floating regions over supports.\n\nFor this setting to be the most effective, it is recommended to set the Reverse Threshold to 0 so that all internal walls print in alternating directions on even layers irrespective of their overhang degree.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:1958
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
    // PrintConfig.cpp:1981
    def = this.add("slowdown_for_curled_perimeters", ConfigOptionType::CoBools);
    def.nullable = true;
    def.label = "Slow down for curled perimeters".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Speed".to_string();
    def.tooltip = "Enable this option to slow down printing in areas where perimeters may have curled upwards.\nFor example, additional slowdown will be applied when printing overhangs on sharp corners like the front of the Benchy hull, reducing curling which compounds over multiple layers.\n\nIt is generally recommended to have this option switched on unless your printer cooling is powerful enough or the print speed is slow enough that perimeter curling does not happen.\nIf printing with a high external perimeter speed, this parameter may introduce wall artifacts when slowing down, due to the potentially large variance in print speeds causing the extruder to be unable to keep up with the requested flow change.\nRoot cause of these artifacts is most likely PA tuning being slightly off, especially when combined with a high PA smooth time.\n\nRecommendations when enabling this option:\n1. Reduce Pressure Advance smooth time to 0.015 - 0.02 so the extruder reacts quickly to the speed changes.\n2. Increase the minimum print speeds to limit the magnitude of the slowdown and reduce the variance between fast and slow segments.\n3. If artifacts still appear, enable Extrusion Rate Smoothing (ERS) to further smooth the flow transitions.\n\nNote: When this option is enabled, overhang perimeters are treated like overhangs, meaning the overhang speed is applied even if the overhanging perimeter is part of a bridge.\nFor example, when the perimeters are 100% overhanging, with no wall supporting them from underneath, the 75% overhang speed will be applied, limited by the bridge speed.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBoolsNullable::from_bools(&[false])));
    // PrintConfig.cpp:2070
    def = this.add("internal_bridge_speed", ConfigOptionType::CoFloatsOrPercents);
    def.nullable = true;
    def.label = "Internal".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Speed".to_string();
    def.tooltip = "Speed of internal bridges. If the value is expressed as a percentage, it will be calculated based on the bridge_speed. Default value is 150%.".to_string();
    def.sidetext = "mm/s or %".to_string();
    def.ratio_over = "bridge_speed".to_string();
    def.min = 1.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatsOrPercentsNullable::from_values(vec![FloatOrPercent::with(150.0, true)])));
    // PrintConfig.cpp:2091
    def = this.add("leading_brim_length", ConfigOptionType::CoFloat);
    def.label = "Leading brim length".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "Belt printers only. Extends the brim AHEAD of the object along the belt, on every downhill-facing edge of its contact area - both the object's first contact with the belt and any island that lands later. This apron is laid onto the belt before the object reaches it, so the leading edge has something already stuck down to hold on to.\n\nMeasured on the belt surface, and added on top of Brim width: the brim reaches Brim-object gap + Leading brim length + Brim width ahead of the object. Set Brim-object gap to 0, or the apron will not touch the object it is meant to anchor.\n\nOn a tilted belt each layer lays one strip of the brim, so the thickness of the resulting brim sheet is set by flow rather than by layer height. Use Brim flow ratio to tune it.\n\nSet to 0 to disable.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.max = 100.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:2113
    def = this.add("extra_brim_width", ConfigOptionType::CoFloat);
    def.label = "Extra brim width".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "Belt printers only. Widens the brim SIDEWAYS, across the belt, without extending it further ahead of or behind the object. Use it when a part needs more grip along its length than Brim width alone gives.\n\nMeasured on the belt surface, and added on top of Brim width: the brim reaches Brim-object gap + Brim width + Extra brim width to either side of the object. To extend the brim ahead of the object instead, use Leading brim length.\n\nSet to 0 to disable.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.max = 100.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:2165
    def = this.add("brim_flow_ratio", ConfigOptionType::CoFloat);
    def.label = "Brim flow ratio".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "This factor affects the amount of material for brims.\n\nThe actual brim flow used is calculated by multiplying this value by the filament flow ratio, and if set, the object's flow ratio.\n\nNote: The resulting value will not be affected by the first-layer flow ratio.".to_string();
    def.min = 0.0;
    def.max = 2.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(1.0)));
    // PrintConfig.cpp:2176
    def = this.add("brim_use_efc_outline", ConfigOptionType::CoBool);
    def.label = "Brim follows compensated outline".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "When enabled, the brim is aligned with the first-layer perimeter geometry after Elephant Foot Compensation is applied.\nThis option is intended for cases where Elephant Foot Compensation significantly alters the first-layer footprint.\n\nIf your current setup already works well, enabling it may be unnecessary and can cause the brim to fuse with upper layers.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:2183
    def = this.add("combine_brims", ConfigOptionType::CoBool);
    def.label = "Combine brims".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "Combine multiple brims into one when they are close to each other. This can improve brim adhesion.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:2190
    def = this.add("brim_ears", ConfigOptionType::CoBool);
    def.label = "Brim ears".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "Only draw brim over the sharp edges of the model.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:2197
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
    // PrintConfig.cpp:2209
    def = this.add("brim_ears_detection_length", ConfigOptionType::CoFloat);
    def.label = "Brim ear detection radius".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "The geometry will be decimated before detecting sharp angles. This parameter indicates the minimum length of the deviation for the decimation.\n0 to deactivate.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(1.0)));
    // PrintConfig.cpp:2220
    def = this.add("brim_ears_outer_only", ConfigOptionType::CoBool);
    def.label = "Brim ears outer only".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "Generate mouse ears only on the outer contour of the model, excluding holes and enclosed sections.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:2289
    def = this.add("print_order", ConfigOptionType::CoEnum);
    def.label = "Intra-layer order".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Order in which object instances are visited within a single layer, which controls how much travel is spent moving between them.\n\nDefault: nearest-neighbor chaining, refined with 2-opt and crossing removal. A good general choice.\nAs object list: instances are printed in the same order as the object list, without any path optimization. Use it when you need a predictable, manually controlled order.\nBest of all (shortest path): every strategy is evaluated and the shortest one is used. The object instance order is decided once for the whole print, while the ordering of individual islands is decided per layer, so different layers may end up using different strategies. Slightly slower to slice.\nSnake: serpentine row-by-row traversal, refined with 2-opt. Well suited to regular grids of many small parts.\n\nWith multiple filaments or tools in the same layer, minimizing tool changes takes priority: objects are grouped by filament first and this setting only orders the instances within each filament group, so the overall sequence may not look like the shortest path across the plate.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["default", "as_obj_list", "best_of", "snake"]);
    def.enum_labels = strings(&["Default", "As object list", "Best of all (shortest path)", "Snake"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::PrintOrder>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::PrintOrder>::with_value(enums::PrintOrder::from_i32(0))));
    // PrintConfig.cpp:2353
    def = this.add("bridge_acceleration", ConfigOptionType::CoFloatsOrPercents);
    def.nullable = true;
    def.label = "Bridge".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Speed".to_string();
    def.tooltip = "Acceleration of bridges. If the value is expressed as a percentage (e.g. 50%), it will be calculated based on the outer wall acceleration.".to_string();
    def.sidetext = "mm/s² or %".to_string();
    def.ratio_over = "outer_wall_acceleration".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatsOrPercentsNullable::from_values(vec![FloatOrPercent::with(50.0, true)])));
    // PrintConfig.cpp:2383
    def = this.add("activate_air_filtration_during_print", ConfigOptionType::CoBools);
    def.full_label = "During print".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable this to override the fan speed set in custom G-code during print.".to_string();
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[true])));
    // PrintConfig.cpp:2389
    def = this.add("activate_air_filtration_on_completion", ConfigOptionType::CoBools);
    def.full_label = "On completion".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable this to override the fan speed set in custom G-code after print completion.".to_string();
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[true])));
    // PrintConfig.cpp:2439
    def = this.add("thick_internal_bridges", ConfigOptionType::CoBool);
    def.label = "Thick internal bridges".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "If enabled, internal bridge extrusion uses a line height equal to the nozzle diameter.\nThis increases internal bridge strength and reliability when printed over sparse infill, but may worsen appearance.\nIf disabled, internal bridges may look better but can be less reliable over sparse infill.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:2448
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
    // PrintConfig.cpp:2479
    def = this.add("dont_filter_internal_bridges", ConfigOptionType::CoEnum);
    def.label = "Filter out small internal bridges".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "This option can help reduce pillowing on top surfaces in heavily slanted or curved models.\nBy default, small internal bridges are filtered out and the internal solid infill is printed directly over the sparse infill. This works well in most cases, speeding up printing without too much compromise on top surface quality.\nHowever, in heavily slanted or curved models, especially where too low a sparse infill density is used, this may result in curling of the unsupported solid infill, causing pillowing.\nEnabling limited filtering or no filtering will print internal bridge layer over slightly unsupported internal solid infill. The options below control the sensitivity of the filtering, i.e. they control where internal bridges are created:\n1. Filter - enables this option. This is the default behavior and works well in most cases\n2. Limited filtering - creates internal bridges on heavily slanted surfaces while avoiding unnecessary bridges. This works well for most difficult models\n3. No filtering - creates internal bridges on every potential internal overhang. This option is useful for heavily slanted top surface models; however, in most cases, it creates too many unnecessary bridges.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["disabled", "limited", "nofilter"]);
    def.enum_labels = strings(&["Filter", "Limited filtering", "No filtering"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::InternalBridgeFilter>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::InternalBridgeFilter>::with_value(enums::InternalBridgeFilter::from_i32(0))));
    // PrintConfig.cpp:2600
    def = this.add("top_surface_expansion", ConfigOptionType::CoFloat);
    def.label = "Top surface expansion".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Expands the top surfaces by this distance to connect distinct top surfaces and fill gaps.\nUseful for cases where the top surface is interrupted by a raised feature, such as text on a plane. Expanding it removes the holes beneath these features and creates a continuous path with a better finish for printing on top. The expansion is applied to the original top surface, before any other processing such as bridging or overhang detection.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:2612
    def = this.add("top_surface_expansion_margin", ConfigOptionType::CoFloat);
    def.label = "Top expansion wall margin".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Using “Top surface expansion” may cause a surface that did not previously touch the model's outer walls to now do so.\nThis can cause contraction marks (such as the hull line) on the outer walls.\nBy adding a small margin, this contraction will not occur directly on the walls, thereby preventing a visible mark.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.max = 10.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:2624
    def = this.add("top_surface_expansion_direction", ConfigOptionType::CoEnum);
    def.label = "Top expansion direction".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Direction in which the top surface expansion grows.\n - Inward grows into the holes and gaps left by features rising from the middle of a top surface.\n - Outward grows the outer edge of the surface, connecting surfaces separated by features that can divide a surface, such as a lattice pattern.\n - Inward and Outward does both.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["inward_and_outward", "inward", "outward"]);
    def.enum_labels = strings(&["Inward and Outward", "Inward", "Outward"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::TopSurfaceExpansionDirection>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::TopSurfaceExpansionDirection>::with_value(enums::TopSurfaceExpansionDirection::from_i32(0))));
    // PrintConfig.cpp:2661
    def = this.add("top_surface_fill_order", ConfigOptionType::CoEnum);
    def.label = "Top surface fill order".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Direction in which top surfaces are filled when using a center-based pattern (Concentric, Spiral Inset, Archimedean Chords, Octagram Spiral).\nOutward starts at the center of the surface, so any excess material is pushed towards the edge where it is least visible. Inward starts at the edge and ends with the tight curves at the center.\nDefault uses shortest-path ordering, which may run in either direction.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["default", "outward", "inward"]);
    def.enum_labels = strings(&["Default", "Outward", "Inward"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::SurfaceFillOrder>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::SurfaceFillOrder>::with_value(enums::SurfaceFillOrder::from_i32(0))));
    // PrintConfig.cpp:2680
    def = this.add("bottom_surface_fill_order", ConfigOptionType::CoEnum);
    def.label = "Bottom surface fill order".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Direction in which bottom surfaces are filled when using a center-based pattern (Concentric, Spiral Inset, Archimedean Chords, Octagram Spiral).\nInward starts each surface with the wider outer curves, which improves first layer adhesion on build plates where the tight curves at the center may not stick. Outward starts at the center, pushing any excess material towards the edge.\nDefault uses shortest-path ordering, which may run in either direction.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["default", "outward", "inward"]);
    def.enum_labels = strings(&["Default", "Outward", "Inward"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::SurfaceFillOrder>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::SurfaceFillOrder>::with_value(enums::SurfaceFillOrder::from_i32(0))));
    // PrintConfig.cpp:2749
    def = this.add("small_support_perimeter_speed", ConfigOptionType::CoFloatsOrPercents);
    def.label = "Small support perimeters".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Speed".to_string();
    def.tooltip = "Same as \"Small perimeters\", but for supports. This separate setting will affect the speed of support for areas <= `small_support_perimeter_threshold`. If expressed as a percentage (for example: 80%), it will be calculated on the support or support interface speed setting above.".to_string();
    def.sidetext = "mm/s or %".to_string();
    def.ratio_over = "support_speed".to_string();
    def.min = 1.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatsOrPercentsNullable::from_values(vec![FloatOrPercent::with(50.0, true)])));
    // PrintConfig.cpp:2761
    def = this.add("small_support_perimeter_threshold", ConfigOptionType::CoFloats);
    def.label = "Small support perimeters threshold".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Speed".to_string();
    def.tooltip = "This sets the threshold for small support perimeter length. The default threshold is 0mm.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatsNullable::from_values(vec![0.0])));
    // PrintConfig.cpp:2800
    def = this.add("wall_direction", ConfigOptionType::CoEnum);
    def.label = "Wall loop direction".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "The direction which the contour wall loops are extruded when looking down from the top.\nHoles are printed in the opposite direction to the contour to maintain alignment with layers whose contour polygons are incomplete and change direction, also partially forming the contour of a hole.\n\nThis option will be disabled if spiral vase mode is enabled.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["ccw", "cw"]);
    def.enum_labels = strings(&["Counter clockwise", "Clockwise"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::WallDirection>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::WallDirection>::with_value(enums::WallDirection::from_i32(0))));
    // PrintConfig.cpp:2854
    def = this.add("extruder_clearance_radius", ConfigOptionType::CoFloat);
    def.label = "Radius".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Clearance radius around extruder: used for collision avoidance in by-object printing.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(40.0)));
    // PrintConfig.cpp:2870
    def = this.add("bed_mesh_min", ConfigOptionType::CoPoint);
    def.label = "Bed mesh min".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This option sets the min point for the allowed bed mesh area. Due to the probe's XY offset, most printers are unable to probe the entire bed. To ensure the probe point does not go outside the bed area, the minimum and maximum points of the bed mesh should be set appropriately. OrcaSlicer ensures that adaptive_bed_mesh_min/adaptive_bed_mesh_max values do not exceed these min/max points. This information can usually be obtained from your printer manufacturer.\n\nThe default setting is (-99999, -99999), which means there are no limits, thus allowing probing across the entire bed.".to_string();
    def.sidetext = "mm".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPoint::with_value(Vec2d::new(-99999.0, -99999.0))));
    // PrintConfig.cpp:2882
    def = this.add("bed_mesh_max", ConfigOptionType::CoPoint);
    def.label = "Bed mesh max".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This option sets the max point for the allowed bed mesh area. Due to the probe's XY offset, most printers are unable to probe the entire bed. To ensure the probe point does not go outside the bed area, the minimum and maximum points of the bed mesh should be set appropriately. OrcaSlicer ensures that adaptive_bed_mesh_min/adaptive_bed_mesh_max values do not exceed these min/max points. This information can usually be obtained from your printer manufacturer.\n\nThe default setting is (99999, 99999), which means there are no limits, thus allowing probing across the entire bed.".to_string();
    def.sidetext = "mm".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPoint::with_value(Vec2d::new(99999.0, 99999.0))));
    // PrintConfig.cpp:2894
    def = this.add("bed_mesh_probe_distance", ConfigOptionType::CoPoint);
    def.label = "Probe point distance".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This option sets the preferred distance between probe points (grid size) for the X and Y directions, with the default being 50mm for both X and Y.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPoint::with_value(Vec2d::new(50.0, 50.0))));
    // PrintConfig.cpp:2903
    def = this.add("adaptive_bed_mesh_margin", ConfigOptionType::CoFloat);
    def.label = "Mesh margin".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This option determines the additional distance by which the adaptive bed mesh area should be expanded in the XY directions.".to_string();
    def.sidetext = "mm".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:2973
    def = this.add("adaptive_pressure_advance", ConfigOptionType::CoBools);
    def.label = "Enable adaptive pressure advance (beta)".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "With increasing print speeds (and hence increasing volumetric flow through the nozzle) and increasing accelerations, it has been observed that the effective PA value typically decreases. This means that a single PA value is not always 100% optimal for all features and a compromise value is usually used that does not cause too much bulging on features with lower flow speed and accelerations while also not causing gaps on faster features.\n\nThis feature aims to address this limitation by modeling the response of your printer's extrusion system depending on the volumetric flow speed and acceleration it is printing at. Internally, it generates a fitted model that can extrapolate the needed pressure advance for any given volumetric flow speed and acceleration, which is then emitted to the printer depending on the current print conditions.\n\nWhen enabled, the pressure advance value above is overridden. However, a reasonable default value above is strongly recommended to act as a fallback and for when tool changing.\n\n".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[false])));
    // PrintConfig.cpp:2989
    def = this.add("adaptive_pressure_advance_model", ConfigOptionType::CoStrings);
    def.label = "Adaptive pressure advance measurements (beta)".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Add sets of pressure advance (PA) values, the volumetric flow speeds and accelerations they were measured at, separated by a comma. One set of values per line. For example\n0.04,3.96,3000\n0.033,3.96,10000\n0.029,7.91,3000\n0.026,7.91,10000\n\nHow to calibrate:\n1. Run the pressure advance test for at least 3 speeds per acceleration value. It is recommended that the test is run for at least the speed of the external perimeters, the speed of the internal perimeters and the fastest feature print speed in your profile (usually its the sparse or solid infill). Then run them for the same speeds for the slowest and fastest print accelerations, and no faster than the recommended maximum acceleration as given by the Klipper input shaper\n2. Take note of the optimal PA value for each volumetric flow speed and acceleration. You can find the flow number by selecting flow from the color scheme drop down and move the horizontal slider over the PA pattern lines. The number should be visible at the bottom of the page. The ideal PA value should be decreasing the higher the volumetric flow is. If it is not, confirm that your extruder is functioning correctly. The slower and with less acceleration you print, the larger the range of acceptable PA values. If no difference is visible, use the PA value from the faster test\n3. Enter the triplets of PA values, Flow and Accelerations in the text box here and save your filament profile.".to_string();
    def.multiline = true;
    def.full_width = true;
    def.height = 15;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionStrings::from_values(vec!["0,0,0\n0,0,0".to_string()])));
    // PrintConfig.cpp:3014
    def = this.add("adaptive_pressure_advance_overhangs", ConfigOptionType::CoBools);
    def.label = "Enable adaptive pressure advance within features (beta)".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable adaptive PA whenever there are flow changes in a feature, such as line width changes in a corner or overhangs.\n\nNot compatible with Prusa printers as they pause to process PA changes, which causes delays and defects.\n\nThis is an experimental option, as if the PA profile is not set accurately, it will cause uniformity issues.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[false])));
    // PrintConfig.cpp:3022
    def = this.add("adaptive_pressure_advance_bridges", ConfigOptionType::CoFloats);
    def.label = "Static pressure advance for bridges".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Static pressure advance value for bridges. Set to 0 to apply the same pressure advance as equivalent walls (using adaptive settings if enabled).\n\nA lower PA value when printing bridges helps reduce the appearance of slight under-extrusion immediately after bridges. This is caused by the pressure drop in the nozzle when printing in the air and a lower PA helps counteract this.".to_string();
    def.max = 2.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PrintConfig.cpp:3049
    def = this.add("dont_slow_down_outer_wall", ConfigOptionType::CoBools);
    def.label = "Don't slow down outer walls".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "If enabled, this setting will ensure external perimeters are not slowed down to meet the minimum layer time. This is particularly helpful in the below scenarios:\n1. To avoid changes in shine when printing glossy filaments\n2. To avoid changes in external wall speed which may create slight wall artifacts that appear like Z banding\n3. To avoid printing at speeds which cause VFAs (fine artifacts) on the external walls".to_string();
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[false])));
    // PrintConfig.cpp:3228
    def = this.add("machine_tool_change_time", ConfigOptionType::CoFloat);
    def.label = "Tool change time".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Time taken to switch tools. It's usually applicable for tool changers or multi-tool machines. For single-extruder multi-material machines, it's typically 0. For statistics only.".to_string();
    def.sidetext = "s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:3289
    def = this.add("pellet_flow_coefficient", ConfigOptionType::CoFloats);
    def.label = "Pellet flow coefficient".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Pellet flow coefficient is empirically derived and allows for volume calculation for pellet printers.\n\nInternally it is converted to filament_diameter. All other volume calculations remain the same.\n\nfilament_diameter = sqrt( (4 * pellet_flow_coefficient) / PI )".to_string();
    def.min = 0.0;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.4157])));
    // PrintConfig.cpp:3322
    def = this.add("filament_shrinkage_compensation_z", ConfigOptionType::CoPercents);
    def.label = "Shrinkage (Z)".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enter the shrinkage percentage that the filament will get after cooling (94% if you measure 94mm instead of 100mm). The part will be scaled in Z to compensate.".to_string();
    def.sidetext = "%".to_string();
    def.min = 50.0;
    def.max = 150.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPercents::from_values(vec![100.0])));
    // PrintConfig.cpp:3341
    def = this.add("filament_loading_speed", ConfigOptionType::CoFloats);
    def.label = "Loading speed".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Speed used for loading the filament on the wipe tower.".to_string();
    def.sidetext = "mm/s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![28.0])));
    // PrintConfig.cpp:3349
    def = this.add("filament_loading_speed_start", ConfigOptionType::CoFloats);
    def.label = "Loading speed at the start".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Speed used at the very beginning of loading phase.".to_string();
    def.sidetext = "mm/s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![3.0])));
    // PrintConfig.cpp:3357
    def = this.add("filament_unloading_speed", ConfigOptionType::CoFloats);
    def.label = "Unloading speed".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Speed used for unloading the filament on the wipe tower (does not affect initial part of unloading just after ramming).".to_string();
    def.sidetext = "mm/s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![90.0])));
    // PrintConfig.cpp:3365
    def = this.add("filament_unloading_speed_start", ConfigOptionType::CoFloats);
    def.label = "Unloading speed at the start".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Speed used for unloading the tip of the filament immediately after ramming.".to_string();
    def.sidetext = "mm/s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![100.0])));
    // PrintConfig.cpp:3373
    def = this.add("filament_toolchange_delay", ConfigOptionType::CoFloats);
    def.label = "Delay after unloading".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Time to wait after the filament is unloaded. May help to get reliable tool changes with flexible materials that may need more time to shrink to original dimensions.".to_string();
    def.sidetext = "s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PrintConfig.cpp:3383
    def = this.add("filament_cooling_moves", ConfigOptionType::CoInts);
    def.label = "Number of cooling moves".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Filament is cooled by being moved back and forth in the cooling tubes. Specify desired number of these moves.".to_string();
    def.min = 0.0;
    def.max = 20.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![4])));
    // PrintConfig.cpp:3392
    def = this.add("filament_stamping_loading_speed", ConfigOptionType::CoFloats);
    def.label = "Stamping loading speed".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Speed used for stamping.".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PrintConfig.cpp:3399
    def = this.add("filament_stamping_distance", ConfigOptionType::CoFloats);
    def.label = "Stamping distance measured from the center of the cooling tube".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "If set to non-zero value, filament is moved toward the nozzle between the individual cooling moves (\"stamping\"). This option configures how long this movement should be before the filament is retracted again.".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PrintConfig.cpp:3407
    def = this.add("filament_cooling_initial_speed", ConfigOptionType::CoFloats);
    def.label = "Speed of the first cooling move".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Cooling moves are gradually accelerating beginning at this speed.".to_string();
    def.sidetext = "mm/s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![2.2])));
    // PrintConfig.cpp:3474
    def = this.add("filament_cooling_final_speed", ConfigOptionType::CoFloats);
    def.label = "Speed of the last cooling move".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Cooling moves are gradually accelerating towards this speed.".to_string();
    def.sidetext = "mm/s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![3.4])));
    // PrintConfig.cpp:3482
    def = this.add("filament_ramming_parameters", ConfigOptionType::CoStrings);
    def.label = "Ramming parameters".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This string is edited by RammingDialog and contains ramming specific parameters.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionStrings::from_values(vec!["120 100 6.6 6.8 7.2 7.6 7.9 8.2 8.7 9.4 9.9 10.0| 0.05 6.6 0.45 6.8 0.95 7.8 1.45 8.3 1.95 9.7 2.45 10 2.95 7.6 3.45 7.6 3.95 7.6 4.45 7.6 4.95 7.6".to_string()])));
    // PrintConfig.cpp:3489
    def = this.add("filament_multitool_ramming", ConfigOptionType::CoBools);
    def.label = "Enable ramming for multi-tool setups".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Perform ramming when using multi-tool printer (i.e. when the 'Single Extruder Multimaterial' in Printer Settings is unchecked). When checked, a small amount of filament is rapidly extruded on the wipe tower just before the tool change. This option is only used when the wipe tower is enabled.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[false])));
    // PrintConfig.cpp:3497
    def = this.add("filament_multitool_ramming_volume", ConfigOptionType::CoFloats);
    def.label = "Multi-tool ramming volume".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "The volume to be rammed before the tool change.".to_string();
    def.sidetext = "mm³".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![10.0])));
    // PrintConfig.cpp:3505
    def = this.add("filament_multitool_ramming_flow", ConfigOptionType::CoFloats);
    def.label = "Multi-tool ramming flow".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Flow used for ramming the filament before the tool change.".to_string();
    def.sidetext = "mm³/s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![10.0])));
    // PrintConfig.cpp:3659
    def = this.add("filament_dev_value_count", ConfigOptionType::CoStrings);
    def.label = "Filament device value count".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Filament device value count".to_string();
    def.cli = "~~~noCLI".to_string();
    def.set_default_value(Box::new(ConfigOptionStrings::new()));
    // PrintConfig.cpp:3682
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
    // PrintConfig.cpp:3692
    def = this.add("top_layer_direction", ConfigOptionType::CoFloat);
    def.label = "Top layer direction".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Fixed angle for the top solid infill and ironing lines.\nSet to -1 to follow the default solid infill direction.".to_string();
    def.sidetext = "°".to_string();
    def.min = -1.0;
    def.max = 360.0;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(-1.0)));
    // PrintConfig.cpp:3702
    def = this.add("bottom_layer_direction", ConfigOptionType::CoFloat);
    def.label = "Bottom layer direction".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Fixed angle for the bottom solid infill lines.\nSet to -1 to follow the default solid infill direction.".to_string();
    def.sidetext = "°".to_string();
    def.min = -1.0;
    def.max = 360.0;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(-1.0)));
    // PrintConfig.cpp:3722
    def = this.add("align_infill_direction_to_model", ConfigOptionType::CoBool);
    def.label = "Align directions to model".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Aligns infill, bridge, ironing, and top/bottom surface directions to follow the model's orientation on the build plate.\nWhen enabled, these directions rotate together with the model so the printed features keep their intended orientation relative to the part, preserving optimal strength and surface characteristics regardless of how the model is placed.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:3731
    def = this.add("extra_solid_infills", ConfigOptionType::CoString);
    def.label = "Insert solid layers".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Insert solid infill at specific layers. Use N to insert every Nth layer, N#K to insert K consecutive solid layers every N layers (K is optional, e.g. '5#' equals '5#1'), or a comma-separated list (e.g. 1,7,9) to insert at explicit layers. Layers are 1-based.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp:3748
    def = this.add("adaptive_infill_mode", ConfigOptionType::CoEnum);
    def.label = "Adaptive density (experimental)".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Grades the Gyroid and TPMS infill inside the object: its cells grow from the surface of the object towards its center. The sparse infill density is used at the surface and the interior density at the center.\nDistance warp, Smooth blend and Stepped shells follow the distance to the nearest surface, including the top and bottom, with the interior density at the point farthest from it:\n - Distance warp: one continuous pattern, stretched and sheared where the distance changes across directions, as in plates and long parts.\n - Smooth blend: the patterns of neighbouring densities blended into each other, with small loops where they meet.\n - Stepped shells: shells of the regular pattern at densities about 1.5 times apart, their lines joined along the shell boundaries.\n - Lobes: follows the 3D shape of the object, including its top and bottom. Every lobe, a part joined to the rest by a narrower neck, is graded towards its own center.\n - Normal Z, Y or X: follows the sections of the object normal to that axis, so the density does not change along it.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["disabled", "distance_warp", "smooth_blend", "stepped_shells", "lobes", "normal_z", "normal_y", "normal_x"]);
    def.enum_labels = strings(&["Disabled", "Distance warp", "Smooth blend", "Stepped shells", "Lobes", "Normal Z", "Normal Y", "Normal X"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::AdaptiveInfillMode>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::AdaptiveInfillMode>::with_value(enums::AdaptiveInfillMode::from_i32(0))));
    // PrintConfig.cpp:3786
    def = this.add("adaptive_infill_interior_density", ConfigOptionType::CoPercent);
    def.label = "Interior density".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Density of the adaptive infill at the center of the object.".to_string();
    def.sidetext = "%".to_string();
    def.min = 1.0;
    def.max = 100.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPercent::with_value(5.0)));
    // PrintConfig.cpp:3796
    def = this.add("adaptive_infill_gradient", ConfigOptionType::CoEnum);
    def.label = "Adaptive gradient".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "How the density changes from the surface to the center of the object.\nLinear: the density changes at a constant rate.\nQuadratic: the density stays close to the sparse infill density near the surface and changes faster towards the center.\nExponential: the density changes quickly just below the surface and levels off towards the center.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["linear", "quadratic", "exponential"]);
    def.enum_labels = strings(&["Linear", "Quadratic", "Exponential"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::AdaptiveInfillGradient>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::AdaptiveInfillGradient>::with_value(enums::AdaptiveInfillGradient::from_i32(0))));
    // PrintConfig.cpp:3819
    def = this.add("gyroid_optimized", ConfigOptionType::CoBool);
    def.label = "Z-buckling bias optimization (experimental)".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Tightens the gyroid wave along the Z (vertical) axis at low infill density to shorten the effective vertical column length and improve Z-axis compression buckling resistance. Filament use is preserved. No effect at ~30% sparse infill density and above. Only applies when Sparse infill pattern is set to Gyroid.".to_string();
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:3888
    def = this.add("sparse_infill_smooth_factor", ConfigOptionType::CoPercent);
    def.label = "Sparse infill smooth factor".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Controls how strongly sparse infill corners are rounded. 0% keeps the original sharp path, while 100% produces the largest possible curves between adjacent infill lines.".to_string();
    def.sidetext = "%".to_string();
    def.min = 0.0;
    def.max = 100.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPercent::with_value(0.0)));
    // PrintConfig.cpp:3940
    def = this.add("internal_solid_infill_acceleration", ConfigOptionType::CoFloatsOrPercents);
    def.nullable = true;
    def.label = "Internal solid infill".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Speed".to_string();
    def.tooltip = "Acceleration of internal solid infill. If the value is expressed as a percentage (e.g. 100%), it will be calculated based on the default acceleration.".to_string();
    def.sidetext = "mm/s² or %".to_string();
    def.ratio_over = "default_acceleration".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatsOrPercentsNullable::from_values(vec![FloatOrPercent::with(100.0, true)])));
    // PrintConfig.cpp:3989
    def = this.add("default_junction_deviation", ConfigOptionType::CoFloats);
    def.nullable = true;
    def.label = "Junction Deviation".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Speed".to_string();
    def.tooltip = "Marlin Firmware Junction Deviation (replaces the traditional XY Jerk setting).".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.max = 0.3;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatsNullable::from_values(vec![0.0])));
    // PrintConfig.cpp:4060
    def = this.add("initial_layer_travel_jerk", ConfigOptionType::CoFloatsOrPercents);
    def.nullable = true;
    def.label = "First layer travel".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Travel jerk of first layer.\nThe percentage value is relative to Travel Jerk.".to_string();
    def.sidetext = "mm/s or %".to_string();
    def.ratio_over = "travel_jerk".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatsOrPercentsNullable::from_values(vec![FloatOrPercent::with(100.0, true)])));
    // PrintConfig.cpp:4116
    def = this.add("initial_layer_travel_speed", ConfigOptionType::CoFloatsOrPercents);
    def.nullable = true;
    def.label = "First layer travel speed".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Speed".to_string();
    def.tooltip = "Travel speed of the first layer.".to_string();
    def.sidetext = "mm/s or %".to_string();
    def.ratio_over = "travel_speed".to_string();
    def.min = 1.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatsOrPercentsNullable::from_values(vec![FloatOrPercent::with(100.0, true)])));
    // PrintConfig.cpp:4127
    def = this.add("slow_down_layers", ConfigOptionType::CoInt);
    def.label = "Number of slow layers".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Speed".to_string();
    def.tooltip = "The first few layers are printed slower than normal. The speed is gradually increased in a linear fashion over the specified number of layers.".to_string();
    def.sidetext = "layers".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(0)));
    // PrintConfig.cpp:4159
    def = this.add("initial_layer_fan_speed", ConfigOptionType::CoInts);
    def.label = "First layer fan speed".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Sets an exact fan speed for the first layer, overriding all other cooling settings. Useful for protecting 3D-printed toolhead parts (e.g. Voron-style ABS/ASA ducts) from a hot bed. A small amount of airflow cools the ducts down, without using full cooling that may in certain conditions hurt first-layer adhesion.\nFrom the second layer onwards, normal cooling resumes.\nIf \"Full fan speed at layer\" is also set, the fan ramps smoothly from this value on the first layer up to your target by the chosen layer.\nOnly available when \"No cooling for the first\" is 0.\nSet to -1 to disable it.".to_string();
    def.sidetext = "%".to_string();
    def.min = -1.0;
    def.max = 100.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![-1])));
    // PrintConfig.cpp:4176
    def = this.add("support_material_interface_fan_speed", ConfigOptionType::CoInts);
    def.label = "Support interface fan speed".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This part cooling fan speed is applied when printing support interfaces. Setting this parameter to a higher than regular speed reduces the layer binding strength between supports and the supported part, making them easier to separate.\nSet to -1 to disable it.\nThis setting is overridden by disable_fan_first_layers.".to_string();
    def.sidetext = "%".to_string();
    def.min = -1.0;
    def.max = 100.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![-1])));
    // PrintConfig.cpp:4189
    def = this.add("internal_bridge_fan_speed", ConfigOptionType::CoInts);
    def.label = "Internal bridges fan speed".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "The part cooling fan speed used for all internal bridges. Set to -1 to use the overhang fan speed settings instead.\n\nReducing the internal bridges fan speed, compared to your regular fan speed, can help reduce part warping due to excessive cooling applied over a large surface for a prolonged period of time.".to_string();
    def.sidetext = "%".to_string();
    def.min = -1.0;
    def.max = 100.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![-1])));
    // PrintConfig.cpp:4212
    def = this.add("filament_ironing_flow", ConfigOptionType::CoPercents);
    def.nullable = true;
    def.label = "Ironing flow".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Filament-specific override for ironing flow. This allows you to customize the ironing flow for each filament type. Too high value results in overextrusion on the surface.".to_string();
    def.sidetext = "%".to_string();
    def.min = 0.0;
    def.max = 100.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPercentsNullable::from_values(vec![ConfigOptionPercentsNullable::nil_value()])));
    // PrintConfig.cpp:4224
    def = this.add("filament_ironing_spacing", ConfigOptionType::CoFloats);
    def.nullable = true;
    def.label = "Ironing line spacing".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Filament-specific override for ironing line spacing. This allows you to customize the spacing between ironing lines for each filament type.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.max = 1.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatsNullable::from_values(vec![ConfigOptionFloatsNullable::nil_value()])));
    // PrintConfig.cpp:4236
    def = this.add("filament_ironing_inset", ConfigOptionType::CoFloats);
    def.nullable = true;
    def.label = "Ironing inset".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Filament-specific override for ironing inset. This allows you to customize the distance to keep from the edges when ironing for each filament type.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.max = 100.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatsNullable::from_values(vec![ConfigOptionFloatsNullable::nil_value()])));
    // PrintConfig.cpp:4248
    def = this.add("filament_ironing_speed", ConfigOptionType::CoFloats);
    def.nullable = true;
    def.label = "Ironing speed".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Speed".to_string();
    def.tooltip = "Filament-specific override for ironing speed. This allows you to customize the print speed of ironing lines for each filament type.".to_string();
    def.sidetext = "mm/s".to_string();
    def.min = 1.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatsNullable::from_values(vec![ConfigOptionFloatsNullable::nil_value()])));
    // PrintConfig.cpp:4384
    def = this.add("fuzzy_skin_ripples_per_layer", ConfigOptionType::CoInt);
    def.label = "Number of ripples per layer".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Others".to_string();
    def.tooltip = "Controls how many full cycles of ripples will be added per layer.".to_string();
    def.min = 1.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(15)));
    // PrintConfig.cpp:4392
    def = this.add("fuzzy_skin_ripple_offset", ConfigOptionType::CoPercent);
    def.label = "Ripple offset".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Others".to_string();
    def.tooltip = "Shifts the ripple phase forward along the print path by the specified percentage of a wavelength each layer period.\n- 0% keeps every layer identical.\n- 50% shifts the pattern by half a wavelength, effectively inverting the phase.\n- 100% shifts the pattern by a full wavelength, returning to the original phase.\n\nThe shift is applied once every number of layers set by Layers between ripple offset, so layers within the same group are printed identically.".to_string();
    def.sidetext = "%".to_string();
    def.min = 0.0;
    def.max = 100.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPercent::with_value(50.0)));
    // PrintConfig.cpp:4406
    def = this.add("fuzzy_skin_layers_between_ripple_offset", ConfigOptionType::CoInt);
    def.label = "Layers between ripple offset".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Others".to_string();
    def.tooltip = "Specifies how many consecutive layers share the same ripple phase before the offset is applied.\nFor example:\n- 1 = Layer 1 is printed with the base ripple pattern, then layer 2 is shifted by the configured offset, then layer 3 returns to the base pattern, and so on.\n- 3 = Layers 1 to 3 are printed with the base ripple pattern, then layers 4 to 6 are shifted by the configured offset, then layers 7 to 9 return to the base pattern, etc.".to_string();
    def.min = 1.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(1)));
    // PrintConfig.cpp:4481
    def = this.add("enable_power_loss_recovery", ConfigOptionType::CoEnum);
    def.label = "Power Loss Recovery".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Choose how to control power loss recovery. When set to Printer configuration, the slicer will not emit power loss recovery G-code and will leave the printer's configuration unchanged. Applicable to Bambu Lab or Marlin 2 firmware based printers.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["printer_configuration", "enable", "disable"]);
    def.enum_labels = strings(&["Printer configuration", "Enable", "Disable"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::PowerLossRecoveryMode>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::PowerLossRecoveryMode>::with_value(enums::PowerLossRecoveryMode::from_i32(0))));
    // PrintConfig.cpp:4501
    def = this.add("nozzle_type", ConfigOptionType::CoEnums);
    def.nullable = true;
    def.label = "Nozzle type".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "The metallic material of the nozzle: This determines the abrasive resistance of the nozzle and what kind of filament can be printed.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["undefine", "hardened_steel", "stainless_steel", "tungsten_carbide", "brass"]);
    def.enum_labels = strings(&["Undefined", "Hardened steel", "Stainless steel", "Tungsten carbide", "Brass"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::NozzleType>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnumsGenericNullable::from_values(vec![0])));
    // PrintConfig.cpp:4520
    def = this.add("nozzle_hrc", ConfigOptionType::CoInt);
    def.label = "Nozzle HRC".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "The nozzle's hardness. Zero means no checking for nozzle hardness during slicing.".to_string();
    def.sidetext = "HRC".to_string();
    def.min = 0.0;
    def.max = 500.0;
    def.mode = ConfigOptionMode::ComDevelop;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(0)));
    // PrintConfig.cpp:4573
    def = this.add("fan_speedup_time", ConfigOptionType::CoFloat);
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Start the fan this number of seconds earlier than its target start time (you can use fractional seconds). It assumes infinite acceleration for this time estimation, and will only take into account G1 and G0 moves (arc fitting is unsupported).\nIt won't move fan commands from custom G-code (they act as a sort of 'barrier').\nIt won't move fan commands into the start G-code if the 'only custom start G-code' is activated.\nUse 0 to deactivate.".to_string();
    def.sidetext = "s".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:4586
    def = this.add("fan_speedup_overhangs", ConfigOptionType::CoBool);
    def.label = "Only overhangs".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Will only take into account the delay for the cooling of overhangs.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:4592
    def = this.add("fan_kickstart", ConfigOptionType::CoFloat);
    def.label = "Fan kick-start time".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Emit a max fan speed command for this amount of seconds before reducing to target speed to kick-start the cooling fan.\nThis is useful for fans where a low PWM/power may be insufficient to get the fan started spinning from a stop, or to get the fan up to speed faster.\nSet to 0 to deactivate.".to_string();
    def.sidetext = "s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:4604
    def = this.add("part_cooling_fan_min_pwm", ConfigOptionType::CoInt);
    def.label = "Minimum non-zero part cooling fan speed".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Some part-cooling fans cannot start spinning when commanded below a certain PWM duty cycle. When set above 0, any non-zero part-cooling fan command will be raised to at least this percentage so the fan reliably starts. A fan command of 0 (fan off) is always honoured exactly. This clamp is applied after every other fan calculation (first-layer ramp, layer-time interpolation, overhang/bridge/support-interface/ironing overrides), so scaling still operates within the range [this value, 100%].\nIf your firmware already disables the fan below a threshold (for example Klipper's [fan] off_below: 0.10 shuts the fan off whenever the commanded duty cycle is below 10%), this option and the firmware threshold should ideally be set to the same value. Matching them (e.g. off_below: 0.10 in Klipper and 10% here) guarantees the slicer never emits a non-zero value that the firmware would silently drop, and the fan never receives a value below the one you know it can actually spool at.\nSet to 0 to deactivate.".to_string();
    def.sidetext = "%".to_string();
    def.min = 0.0;
    def.max = 100.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(0)));
    // PrintConfig.cpp:4626
    def = this.add("time_cost", ConfigOptionType::CoFloat);
    def.label = "Time cost".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "The printer cost per hour.".to_string();
    def.sidetext = "money/h".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:4693
    def = this.add("gcode_skip_config_block", ConfigOptionType::CoBool);
    def.label = "Skip G-code config block".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Do not write the CONFIG_BLOCK (slicer configuration key/value pairs) into the G-code file. This can help with printers whose firmware crashes when parsing these comment lines (e.g. Anycubic go-klipper).\n\nNote: the G-code file will no longer contain slicer settings, so importing it back into OrcaSlicer will not restore the configuration.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:4702
    def = this.add("pellet_modded_printer", ConfigOptionType::CoBool);
    def.label = "Pellet Modded Printer".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable this option if your printer uses pellets instead of filaments.".to_string();
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:4708
    def = this.add("support_multi_bed_types", ConfigOptionType::CoBool);
    def.label = "Support multi bed types".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable this option if you want to use multiple bed types.".to_string();
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:4714
    def = this.add("gcode_label_objects", ConfigOptionType::CoBool);
    def.label = "Label objects".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable this to add comments into the G-code labeling print moves with what object they belong to, which is useful for the Octoprint CancelObject plug-in.\n\nThis setting is NOT compatible with Single Extruder Multi Material setup and Wipe into Object / Wipe into Infill.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:4728
    def = this.add("exclude_object_tolerance", ConfigOptionType::CoFloat);
    def.label = "Outline tolerance".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Maximum deviation of the object outline written to EXCLUDE_OBJECT_DEFINE from the original outline. Larger values give fewer points, which helps firmware that stalls while parsing G-code with many objects. 0 keeps every point.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.max = 5.0;
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.1)));
    // PrintConfig.cpp:4739
    def = this.add("gcode_comments", ConfigOptionType::CoBool);
    def.label = "Verbose G-code".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable this to get a commented G-code file, with each line explained by a descriptive text.\n\nIf you print from SD card, the additional weight of the file could make your firmware slow down.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:4747
    def = this.add("high_precision_gcode", ConfigOptionType::CoBool);
    def.label = "High precision G-code (experimental)".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Write X, Y, Z, I and J with 4 decimal places instead of 3, and E with 6 instead of 5, to reduce rounding errors in the G-code. With relative E distances, the rounding error of each move is also carried over to the next one. Supports are removed after printing, so they keep the standard precision. This may help stabilize extrusion with small nozzles (e.g. 0.2 mm) and thin layers (e.g. 0.08 mm or less), where each move extrudes so little material that rounding errors matter most. The effect depends strongly on how well the rest of the settings are tuned and may be hard to notice unless the print profile is well calibrated.\n\nThe G-code file becomes about 10 percent larger, which may slow down printers that parse G-code slowly.".to_string();
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:4779
    def = this.add("sparse_infill_rotate_template", ConfigOptionType::CoString);
    def.label = "Sparse infill rotation template".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Rotate the sparse infill direction per layer using a template of angles. Enter comma-separated degrees (e.g., '0,30,60,90'). Angles are applied in order by layer and repeat when the list ends.\n\nAdvanced syntax is supported: '+5' rotates +5° every layer; '+5#5' rotates +5° every 5 layers. See the Wiki for details.\n\nWhen a template is set, the standard infill direction setting is ignored.\n\nNote: some infill patterns (e.g., Gyroid) control rotation themselves; use with care.".to_string();
    def.sidetext = "°".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp:4793
    def = this.add("solid_infill_rotate_template", ConfigOptionType::CoString);
    def.label = "Solid infill rotation template".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "This parameter adds a rotation of solid infill direction to each layer according to the specified template. The template is a comma-separated list of angles in degrees, e.g. '0,90'. The first angle is applied to the first layer, the second angle to the second layer, and so on. If there are more layers than angles, the angles will be repeated.\n\nNote that not all solid infill patterns support rotation.".to_string();
    def.sidetext = "°".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp:4878
    def = this.add("infill_complete_top", ConfigOptionType::CoBool);
    def.label = "Fill pattern tops".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Choose this option if you want to completely fill in the tops of the infill pattern".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:4886
    def = this.add("infill_combination_max_layer_height", ConfigOptionType::CoFloatOrPercent);
    def.label = "Infill combination - Max layer height".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Maximum layer height for the combined sparse infill.\n\nSet it to 0 or 100% to use the nozzle diameter (for maximum reduction in print time) or a value of ~80% to maximize sparse infill strength.\n\nThe number of layers over which infill is combined is derived by dividing this value with the layer height and rounded down to the nearest decimal.\n\nUse either absolute mm values (eg. 0.32mm for a 0.4mm nozzle) or % values (eg 80%). This value must not be larger than the nozzle diameter.".to_string();
    def.sidetext = "mm or %".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(100.0, true)));
    // PrintConfig.cpp:4920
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
    // PrintConfig.cpp:4930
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
    // PrintConfig.cpp:4940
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
    // PrintConfig.cpp:4950
    def = this.add("lightning_overhang_angle", ConfigOptionType::CoFloat);
    def.label = "Lightning overhang angle".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Maximum overhang angle for Lightning infill support propagation.".to_string();
    def.sidetext = "°".to_string();
    def.min = 5.0;
    def.max = 85.0;
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(45.0)));
    // PrintConfig.cpp:4960
    def = this.add("lightning_prune_angle", ConfigOptionType::CoFloat);
    def.label = "Prune angle".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Controls how aggressively short or unsupported Lightning branches are pruned.\nThis angle is converted internally to a per-layer distance.".to_string();
    def.sidetext = "°".to_string();
    def.min = 5.0;
    def.max = 85.0;
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(45.0)));
    // PrintConfig.cpp:4971
    def = this.add("lightning_straightening_angle", ConfigOptionType::CoFloat);
    def.label = "Straightening angle".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Maximum straightening angle used to simplify Lightning branches.".to_string();
    def.sidetext = "°".to_string();
    def.min = 5.0;
    def.max = 85.0;
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(45.0)));
    // PrintConfig.cpp:4981
    def = this.add("infill_anchor", ConfigOptionType::CoFloatOrPercent);
    def.gui_type = GUIType::FEnumOpen;
    def.label = "Sparse infill anchor length".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Connect an infill line to an internal perimeter with a short segment of an additional perimeter. If expressed as percentage (example: 15%) it is calculated over infill extrusion width. Orca Slicer tries to connect two close infill lines to a short perimeter segment. If no such perimeter segment shorter than infill_anchor_max is found, the infill line is connected to a perimeter segment at just one side and the length of the perimeter segment taken is limited to this parameter, but no longer than anchor_length_max.\nSet this parameter to zero to disable anchoring perimeters connected to a single infill line.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "sparse_infill_line_width".to_string();
    def.max_literal = 1000.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["0", "1", "2", "5", "10", "1000"]);
    def.enum_labels = strings(&["0 (no open anchors)", "1 mm", "2 mm", "5 mm", "10 mm", "1000 (unlimited)"]);
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(400.0, true)));
    // PrintConfig.cpp:5009
    def = this.add("infill_anchor_max", ConfigOptionType::CoFloatOrPercent);
    def.gui_type = GUIType::FEnumOpen;
    def.label = "Maximum length of the infill anchor".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Connect an infill line to an internal perimeter with a short segment of an additional perimeter. If expressed as percentage (example: 15%) it is calculated over infill extrusion width. Orca Slicer tries to connect two close infill lines to a short perimeter segment. If no such perimeter segment shorter than this parameter is found, the infill line is connected to a perimeter segment at just one side and the length of the perimeter segment taken is limited to infill_anchor, but no longer than this parameter.\nIf set to 0, the old algorithm for infill connection will be used, it should create the same result as with 1000 & 0.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "sparse_infill_line_width".to_string();
    def.max_literal = 1000.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["0", "1", "2", "5", "10", "1000"]);
    def.enum_labels = strings(&["0 (Simple connect)", "1 mm", "2 mm", "5 mm", "10 mm", "1000 (unlimited)"]);
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(20.0, false)));
    // PrintConfig.cpp:5032
    def = this.add("sparse_infill_filament_id", ConfigOptionType::CoInt);
    def.gui_type = GUIType::IEnumOpen;
    def.label = "Infill".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Extruders".to_string();
    def.tooltip = "Filament to print internal sparse infill.\n\"Default\" uses the active object/part filament.".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(0)));
    // PrintConfig.cpp:5063
    def = this.add("top_bottom_infill_wall_overlap", ConfigOptionType::CoPercent);
    def.label = "Top/Bottom solid infill/wall overlap".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Top solid infill area is enlarged slightly to overlap with wall for better bonding and to minimize the appearance of pinholes where the top infill meets the walls. A value of 25-30% is a good starting point, minimizing the appearance of pinholes. The percentage value is relative to the inner wall line width.".to_string();
    def.sidetext = "%".to_string();
    def.ratio_over = "inner_wall_line_width".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPercent::with_value(25.0)));
    // PrintConfig.cpp:5180
    def = this.add("calib_flowrate_topinfill_special_order", ConfigOptionType::CoBool);
    def.printer_technology = PrinterTechnology::PtFFF;
    def.mode = ConfigOptionMode::ComDevelop;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:5252
    def = this.add("ironing_angle", ConfigOptionType::CoFloat);
    def.label = "Ironing angle offset".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "The angle of ironing lines offset from the top surface.".to_string();
    def.sidetext = "°".to_string();
    def.min = 0.0;
    def.max = 359.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:5262
    def = this.add("ironing_angle_fixed", ConfigOptionType::CoBool);
    def.label = "Fixed ironing angle".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Use a fixed absolute angle for ironing.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:5269
    def = this.add("ironing_expansion", ConfigOptionType::CoFloat);
    def.label = "Ironing expansion".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Expand or contract the ironing area.".to_string();
    def.sidetext = "mm".to_string();
    def.min = -100.0;
    def.max = 100.0;
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:5279
    def = this.add("zaa_enabled", ConfigOptionType::CoBool);
    def.label = "Z contouring enabled".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Enable Z-layer contouring (aka Z-layer anti-aliasing).".to_string();
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:5286
    def = this.add("zaa_minimize_perimeter_height", ConfigOptionType::CoFloat);
    def.label = "Minimize wall height angle".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Reduce the height of top-surface perimeters to match the model edge height.\nAffects perimeters with a slope greater than this angle (degrees).\nA reasonable value is 35. Set to 0 to disable.".to_string();
    def.sidetext = "°".to_string();
    def.min = 0.0;
    def.max = 90.0;
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(35.0)));
    // PrintConfig.cpp:5298
    def = this.add("zaa_dont_alternate_fill_direction", ConfigOptionType::CoBool);
    def.label = "Don't alternate fill direction".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Disable alternating fill direction when using Z contouring.".to_string();
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:5305
    def = this.add("zaa_min_z", ConfigOptionType::CoFloat);
    def.label = "Minimum Z height".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Minimum Z-layer height.\nAlso controls the slicing plane.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.max = 100.0;
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.05)));
    // PrintConfig.cpp:5341
    def = this.add("emit_machine_limits_to_gcode", ConfigOptionType::CoBool);
    def.label = "Emit limits to G-code".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Machine limits".to_string();
    def.tooltip = "If enabled, the machine limits will be emitted to G-code file.\nThis option will be ignored if the G-code flavor is set to Klipper.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:5367
    def = this.add("small_area_infill_flow_compensation", ConfigOptionType::CoBool);
    def.label = "Small area flow compensation (beta)".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Enable flow compensation for small infill areas.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:5374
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
    // PrintConfig.cpp:5465
    def = this.add("machine_max_junction_deviation", ConfigOptionType::CoFloats);
    def.full_label = "Maximum Junction Deviation".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Machine limits".to_string();
    def.tooltip = "Maximum junction deviation (M205 J, only apply if JD > 0 for Marlin Firmware\nIf your Marlin 2 printer uses Classic Jerk set this value to 0.)".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.max = 0.3;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.009999999776482582])));
    // PrintConfig.cpp:5565
    def = this.add("resonance_avoidance", ConfigOptionType::CoBool);
    def.label = "Resonance avoidance".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "By reducing the speed of the outer wall to avoid the resonance zone of the printer, ringing on the surface of the model are avoided.\nPlease turn this option off when testing ringing.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:5573
    def = this.add("min_resonance_avoidance_speed", ConfigOptionType::CoFloat);
    def.label = "Min".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Minimum speed of resonance avoidance.".to_string();
    def.sidetext = "mm/s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(70.0)));
    // PrintConfig.cpp:5581
    def = this.add("max_resonance_avoidance_speed", ConfigOptionType::CoFloat);
    def.label = "Max".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Maximum speed of resonance avoidance.".to_string();
    def.sidetext = "mm/s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(120.0)));
    // PrintConfig.cpp:5590
    def = this.add("input_shaping_emit", ConfigOptionType::CoBool);
    def.label = "Emit input shaping".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Override firmware input shaping settings.\nIf disabled, firmware settings are used.".to_string();
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:5596
    def = this.add("input_shaping_type", ConfigOptionType::CoEnum);
    def.label = "Input shaper type".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Choose the input shaper algorithm.\nDefault uses the firmware default settings.\nDisable turns off input shaping in the firmware.".to_string();
    def.mode = ConfigOptionMode::ComExpert;
    def.enum_values = strings(&["Default", "MZV", "ZV", "ZVD", "ZVDD", "ZVDDD", "EI", "EI2", "2HUMP_EI", "EI3", "3HUMP_EI", "DAA", "Disable"]);
    def.enum_labels = strings(&["Default", "MZV", "ZV", "ZVD", "ZVDD", "ZVDDD", "EI", "EI2", "2HUMP_EI", "EI3", "3HUMP_EI", "DAA", "Disable"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::InputShaperType>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::InputShaperType>::with_value(enums::InputShaperType::from_i32(0))));
    // PrintConfig.cpp:5605
    def = this.add("input_shaping_freq_x", ConfigOptionType::CoFloat);
    def.label = "X".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Resonant frequency for the X axis input shaper.\nZero will use the firmware frequency.\nTo disable input shaping, use the Disable type.\nRRF: X and Y values are equal.".to_string();
    def.sidetext = "Hz".to_string();
    def.min = 0.0;
    def.max = 1000.0;
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:5614
    def = this.add("input_shaping_freq_y", ConfigOptionType::CoFloat);
    def.label = "Y".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Resonant frequency for the Y axis input shaper.\nZero will use the firmware frequency.\nTo disable input shaping, use the Disable type.".to_string();
    def.sidetext = "Hz".to_string();
    def.min = 0.0;
    def.max = 1000.0;
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:5623
    def = this.add("input_shaping_damp_x", ConfigOptionType::CoFloat);
    def.label = "X".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Damping ratio for the X axis input shaper.\nZero will use the firmware damping ratio.\nTo disable input shaping, use the Disable type.\nRRF: X and Y values are equal.".to_string();
    def.min = 0.0;
    def.max = 1.0;
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.1)));
    // PrintConfig.cpp:5631
    def = this.add("input_shaping_damp_y", ConfigOptionType::CoFloat);
    def.label = "Y".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Damping ratio for the Y axis input shaper.\nZero will use the firmware damping ratio.\nTo disable input shaping, use the Disable type.".to_string();
    def.min = 0.0;
    def.max = 1.0;
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.1)));
    // PrintConfig.cpp:5657
    def = this.add("max_volumetric_extrusion_rate_slope", ConfigOptionType::CoFloat);
    def.label = "Extrusion rate smoothing".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This parameter smooths out sudden extrusion rate changes that happen when the printer transitions from printing a high flow (high speed/larger width) extrusion to a lower flow (lower speed/smaller width) extrusion and vice versa.\n\nIt defines the maximum rate by which the extruded volumetric flow in mm³/s can change over time. Higher values mean higher extrusion rate changes are allowed, resulting in faster speed transitions.\n\nA value of 0 disables the feature.\n\nFor a high speed, high flow direct drive printer (like the Bambu lab or Voron) this value is usually not needed. However it can provide some marginal benefit in certain cases where feature speeds vary greatly. For example, when there are aggressive slowdowns due to overhangs. In these cases a high value of around 300-350 mm³/s² is recommended as this allows for just enough smoothing to assist pressure advance achieve a smoother flow transition.\n\nFor slower printers without pressure advance, the value should be set much lower. A value of 10-15 mm³/s² is a good starting point for direct drive extruders and 5-10 mm³/s² for Bowden style.\n\nThis feature is known as Pressure Equalizer in Prusa slicer.\n\nNote: this parameter disables arc fitting.".to_string();
    def.sidetext = "mm³/s²".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:5678
    def = this.add("max_volumetric_extrusion_rate_slope_segment_length", ConfigOptionType::CoFloat);
    def.label = "Smoothing segment length".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "A lower value results in smoother extrusion rate transitions. However, this results in a significantly larger G-code file and more instructions for the printer to process.\n\nDefault value of 3 works well for most cases. If your printer is stuttering, increase this value to reduce the number of adjustments made.\n\nAllowed values: 0.5-5".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.5;
    def.max = 5.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(3.0)));
    // PrintConfig.cpp:5690
    def = this.add("extrusion_rate_smoothing_external_perimeter_only", ConfigOptionType::CoBool);
    def.label = "Apply only on external features".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Applies extrusion rate smoothing only on external perimeters and overhangs. This can help reduce artefacts due to sharp speed transitions on externally visible overhangs without impacting the print speed of features that will not be visible to the user.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:5770
    def = this.add("notes", ConfigOptionType::CoString);
    def.label = "Configuration notes".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "You can put here your personal notes. This text will be added to the G-code header comments.".to_string();
    def.multiline = true;
    def.full_width = true;
    def.height = 13;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp:5832
    def = this.add("cooling_tube_retraction", ConfigOptionType::CoFloat);
    def.label = "Cooling tube position".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Distance of the center-point of the cooling tube from the extruder tip.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(91.5)));
    // PrintConfig.cpp:5840
    def = this.add("cooling_tube_length", ConfigOptionType::CoFloat);
    def.label = "Cooling tube length".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Length of the cooling tube to limit space for cooling moves inside it.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(5.0)));
    // PrintConfig.cpp:5848
    def = this.add("high_current_on_filament_swap", ConfigOptionType::CoBool);
    def.label = "High extruder current on filament swap".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "It may be beneficial to increase the extruder motor current during the filament exchange sequence to allow for rapid ramming feed rates and to overcome resistance when loading a filament with an ugly shaped tip.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:5856
    def = this.add("parking_pos_retraction", ConfigOptionType::CoFloat);
    def.label = "Filament parking position".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Distance of the extruder tip from the position where the filament is parked when unloaded. This should match the value in printer firmware.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(92.0)));
    // PrintConfig.cpp:5865
    def = this.add("extra_loading_move", ConfigOptionType::CoFloat);
    def.label = "Extra loading distance".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "When set to zero, the distance the filament is moved from parking position during load is exactly the same as it was moved back during unload. When positive, it is loaded further, if negative, the loading move is shorter than unloading.".to_string();
    def.sidetext = "mm".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(-2.0)));
    // PrintConfig.cpp:5882
    def = this.add("reduce_infill_retraction", ConfigOptionType::CoBool);
    def.label = "Reduce infill retraction".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Don't retract when the travel is entirely within an infill area. That means the oozing can't been seen. This can reduce times of retraction for complex model and save printing time, but make slicing and G-code generating slower.\n\nNote that Z-hop is also not performed in areas where retraction is skipped.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:5901
    def = this.add("make_overhang_printable", ConfigOptionType::CoBool);
    def.label = "Make overhangs printable".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Modify the geometry to print overhangs without support material.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:5908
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
    // PrintConfig.cpp:5920
    def = this.add("make_overhang_printable_hole_size", ConfigOptionType::CoFloat);
    def.label = "Make overhangs printable - Hole area".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Maximum area of a hole in the base of the model before it's filled by conical material. A value of 0 will fill all the holes in the model base.".to_string();
    def.sidetext = "mm²".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:5938
    def = this.add("unsupported_wall_last", ConfigOptionType::CoBool);
    def.label = "Print unsupported walls last".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Wall loops that lie entirely in mid air are printed once something can hold them:\nthey are extruded after the other walls of their island, innermost first, whatever the wall order is.\nA loop that only the bridges of this layer can anchor waits until those bridges are printed, while a loop running alongside a supported wall keeps its place before the infill, which needs it as an anchor.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:5948
    def = this.add("outer_wall_filament_id", ConfigOptionType::CoInt);
    def.gui_type = GUIType::IEnumOpen;
    def.label = "Outer walls".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Extruders".to_string();
    def.tooltip = "Filament to print outer walls.\n\"Default\" uses the active object/part filament.".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(0)));
    // PrintConfig.cpp:5957
    def = this.add("inner_wall_filament_id", ConfigOptionType::CoInt);
    def.gui_type = GUIType::IEnumOpen;
    def.label = "Inner walls".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Extruders".to_string();
    def.tooltip = "Filament to print inner walls.\n\"Default\" uses the active object/part filament.".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(0)));
    // PrintConfig.cpp:6019
    def = this.add("process_change_extrusion_role_gcode", ConfigOptionType::CoString);
    def.label = "Change extrusion role G-code (process)".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This G-code is inserted when the extrusion role is changed. It runs after the machine and filament extrusion role G-code.".to_string();
    def.multiline = true;
    def.full_width = true;
    def.height = 5;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp:6028
    def = this.add("plugins", ConfigOptionType::CoStrings);
    def.label = "Plugins Used".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Plugin capabilities referenced by this preset, stored as name;uuid;capability.".to_string();
    def.mode = ConfigOptionMode::ComDevelop;
    def.set_default_value(Box::new(ConfigOptionStrings::new()));
    // PrintConfig.cpp:6034
    def = this.add("slicing_pipeline_plugin", ConfigOptionType::CoStrings);
    def.gui_type = GUIType::PluginPicker;
    def.label = "Slicing Pipeline Plugin".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Python plugins invoked at each slicing pipeline step to read and modify intermediate slicing data, including a final G-code post-processing step. Research/experimental.".to_string();
    def.full_width = true;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionStrings::new()));
    // PrintConfig.cpp:6147
    def = this.add("retract_after_wipe", ConfigOptionType::CoPercents);
    def.label = "Retract amount after wipe".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This is the length of fast retraction after wipe, relative to retraction length.\nThe value will be clamped by 100% minus the retract amount before the wipe value.".to_string();
    def.sidetext = "%".to_string();
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionPercents::from_values(vec![0.0])));
    // PrintConfig.cpp:6254
    def = this.add("travel_slope", ConfigOptionType::CoFloats);
    def.label = "Traveling angle".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Traveling angle for Slope and Spiral Z-hop type. Setting it to 90° results in Normal Lift.".to_string();
    def.sidetext = "°".to_string();
    def.min = 1.0;
    def.max = 90.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![3.0])));
    // PrintConfig.cpp:6277
    def = this.add("retract_lift_enforce", ConfigOptionType::CoEnums);
    def.label = "On surfaces".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enforce Z-Hop behavior. This setting is impacted by the above settings (Only lift Z above/below).".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["All Surfaces", "Top Only", "Bottom Only", "Top and Bottom"]);
    def.enum_labels = strings(&["All Surfaces", "Top Only", "Bottom Only", "Top and Bottom"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::RetractLiftEnforceType>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnumsGeneric::from_values(vec![0])));
    // PrintConfig.cpp:6504
    def = this.add("deretract_speed_extruder_change", ConfigOptionType::CoFloats);
    def.nullable = true;
    def.label = "Deretraction speed (extruder change)".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Speed for reloading filament into the nozzle when switching extruder.".to_string();
    def.sidetext = "mm/s".to_string();
    def.mode = ConfigOptionMode::ComDevelop;
    def.set_default_value(Box::new(ConfigOptionFloatsNullable::from_values(vec![0.0])));
    // PrintConfig.cpp:6519
    def = this.add("bbl_calib_mark_logo", ConfigOptionType::CoBool);
    def.label = "Show auto-calibration marks".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:6525
    def = this.add("disable_m73", ConfigOptionType::CoBool);
    def.label = "Disable set remaining print time".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Disable generating of the M73: Set remaining print time in the final G-code.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:6549
    def = this.add("staggered_inner_seams", ConfigOptionType::CoBool);
    def.label = "Staggered inner seams".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "This option causes the inner seams to be shifted backwards based on their depth, forming a zigzag pattern.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:6599
    def = this.add("scarf_overhang_threshold", ConfigOptionType::CoPercent);
    def.label = "Conditional overhang threshold".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "This option determines the overhang threshold for the application of scarf joint seams. If the unsupported portion of the perimeter is less than this threshold, scarf joint seams will be applied. The default threshold is set at 40% of the external wall's width. Due to performance considerations, the degree of overhang is estimated.".to_string();
    def.sidetext = "%".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPercent::with_value(40.0)));
    // PrintConfig.cpp:6611
    def = this.add("scarf_joint_speed", ConfigOptionType::CoFloatOrPercent);
    def.label = "Scarf joint speed".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "This option sets the printing speed for scarf joints. It is recommended to print scarf joints at a slow speed (less than 100 mm/s). It's also advisable to enable 'Extrusion rate smoothing' if the set speed varies significantly from the speed of the outer or inner walls.\n\nIf the speed specified here is higher than the speed of the outer or inner walls, the printer will default to the slower of the two speeds. When specified as a percentage (e.g., 80%), the speed is calculated based on the respective outer or inner wall speed. The default value is set to 100%.".to_string();
    def.sidetext = "mm/s or %".to_string();
    def.min = 1.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(100.0, true)));
    // PrintConfig.cpp:6625
    def = this.add("scarf_joint_flow_ratio", ConfigOptionType::CoFloat);
    def.label = "Scarf joint flow ratio".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "This factor affects the amount of material for scarf joints.".to_string();
    def.min = 0.0;
    def.max = 2.0;
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(1.0)));
    // PrintConfig.cpp:6676
    def = this.add("role_based_wipe_speed", ConfigOptionType::CoBool);
    def.label = "Role based wipe speed".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Speed".to_string();
    def.tooltip = "The wipe speed is determined by the speed of the current extrusion role. e.g. if a wipe action is executed immediately following an outer wall extrusion, the speed of the outer wall extrusion will be utilized for the wipe action.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:6684
    def = this.add("wipe_on_loops", ConfigOptionType::CoBool);
    def.label = "Wipe on loops".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "To minimize the visibility of the seam in a closed loop extrusion, a small inward movement is executed before the extruder leaves the loop.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:6691
    def = this.add("wipe_inward", ConfigOptionType::CoBool);
    def.label = "Wipe inward".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Applies only to external walls, including hole boundaries. Moves the hot nozzle toward the inner walls during wiping to reduce reheating of freshly printed plastic and seam marks.\n\nEspecially useful at layer heights below 0.1 mm, where wipe marks are more visible.\n\nUses the regular wipe where the outer wall has no adjacent inner wall, such as in single-wall areas, or if no supported inward path can be found, for example at tight corners or seam gaps.".to_string();
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:6702
    def = this.add("wipe_inward_distance", ConfigOptionType::CoFloatOrPercent);
    def.label = "Wipe inward distance".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "The distance the wipe path is shifted away from the external perimeter, specified in millimeters or as a percentage of the actual outer-wall extrusion width.\n\nFor example, 50% shifts the path by half of the outer-wall width. The effective offset is limited by both the actual outer-wall width and the available spacing to the adjacent wall, so values above 100% or an equivalent absolute distance have no additional effect. Set to 0 to disable the offset.\n\nWith Outer/Inner or Inner/Outer/Inner wall order, the offset is limited to 50% of the actual outer-wall width because the adjacent inner wall is printed after the outer wall. This also applies to equivalent distances specified in millimeters.".to_string();
    def.sidetext = "mm or %".to_string();
    def.ratio_over = "outer_wall_line_width".to_string();
    def.min = 0.0;
    def.max = 100.0;
    def.max_literal = 2.0;
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(50.0, true)));
    // PrintConfig.cpp:6723
    def = this.add("wipe_before_external_loop", ConfigOptionType::CoBool);
    def.label = "Wipe before external loop".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "To minimize visibility of potential overextrusion at the start of an external perimeter when printing with Outer/Inner or Inner/Outer/Inner wall print order, the de-retraction is performed slightly on the inside from the start of the external perimeter. That way any potential over extrusion is hidden from the outside surface.\n\nThis is useful when printing with Outer/Inner or Inner/Outer/Inner wall print order as in these modes it is more likely an external perimeter is printed immediately after a de-retraction move.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:6755
    def = this.add("skirt_start_angle", ConfigOptionType::CoFloat);
    def.label = "Skirt start point".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "Angle from the object center to skirt start point. Zero is the most right position, counter clockwise is positive angle.".to_string();
    def.sidetext = "°".to_string();
    def.min = -180.0;
    def.max = 180.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(-135.0)));
    // PrintConfig.cpp:6773
    def = this.add("single_loop_draft_shield", ConfigOptionType::CoBool);
    def.label = "Single loop after first layer".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Limits the skirt/draft shield loops to one wall after the first layer. This is useful, on occasion, to conserve filament but may cause the draft shield/skirt to warp / crack.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:6792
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
    // PrintConfig.cpp:6813
    def = this.add("skirt_speed", ConfigOptionType::CoFloat);
    def.label = "Skirt speed".to_string();
    def.full_label = "Skirt speed".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Speed of skirt, in mm/s. Zero means use default layer extrusion speed.".to_string();
    def.sidetext = "mm/s".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(50.0)));
    // PrintConfig.cpp:6822
    def = this.add("min_skirt_length", ConfigOptionType::CoFloat);
    def.label = "Skirt minimum extrusion length".to_string();
    def.full_label = "Skirt minimum extrusion length".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Minimum filament extrusion length in mm when printing the skirt. Zero means this feature is disabled.\n\nUsing a non-zero value is useful if the printer is set up to print without a prime line.\nFinal number of loops is not taking into account while arranging or validating objects distance. Increase loop number in such case.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:6852
    def = this.add("internal_solid_filament_id", ConfigOptionType::CoInt);
    def.gui_type = GUIType::IEnumOpen;
    def.label = "Internal solid infill".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Extruders".to_string();
    def.tooltip = "Filament to print internal solid infill.\n\"Default\" uses the active object/part filament.".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(0)));
    // PrintConfig.cpp:6861
    def = this.add("top_surface_filament_id", ConfigOptionType::CoInt);
    def.gui_type = GUIType::IEnumOpen;
    def.label = "Top surface".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Extruders".to_string();
    def.tooltip = "Filament to print top surface.\n\"Default\" uses the active object/part filament.".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(0)));
    // PrintConfig.cpp:6870
    def = this.add("bottom_surface_filament_id", ConfigOptionType::CoInt);
    def.gui_type = GUIType::IEnumOpen;
    def.label = "Bottom surface".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Extruders".to_string();
    def.tooltip = "Filament to print bottom surface.\n\"Default\" uses the active object/part filament.".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(0)));
    // PrintConfig.cpp:6927
    def = this.add("spiral_starting_flow_ratio", ConfigOptionType::CoFloat);
    def.label = "Spiral starting flow ratio".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Sets the starting flow ratio while transitioning from the last bottom layer to the spiral. Normally the spiral transition scales the flow ratio from 0% to 100% during the first loop which can in some cases lead to under extrusion at the start of the spiral.".to_string();
    def.min = 0.0;
    def.max = 1.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:6938
    def = this.add("spiral_finishing_flow_ratio", ConfigOptionType::CoFloat);
    def.label = "Spiral finishing flow ratio".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Sets the finishing flow ratio while ending the spiral. Normally the spiral transition scales the flow ratio from 100% to 0% during the last loop which can in some cases lead to under extrusion at the end of the spiral.".to_string();
    def.min = 0.0;
    def.max = 1.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:6986
    def = this.add("preheat_time", ConfigOptionType::CoFloat);
    def.label = "Preheat time".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "To reduce the waiting time after tool change, Orca can preheat the next tool while the current tool is still in use. This setting specifies the time in seconds to preheat the next tool. Orca will insert a M104 command to preheat the tool in advance.".to_string();
    def.sidetext = "s".to_string();
    def.min = 0.0;
    def.max = 120.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(30.0)));
    // PrintConfig.cpp:6996
    def = this.add("preheat_steps", ConfigOptionType::CoInt);
    def.label = "Preheat steps".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Insert multiple preheat commands (e.g. M104.1). Only useful for Prusa XL. For other printers, please set it to 1.".to_string();
    def.min = 1.0;
    def.max = 10.0;
    def.mode = ConfigOptionMode::ComDevelop;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(1)));
    // PrintConfig.cpp:7006
    def = this.add("file_start_gcode", ConfigOptionType::CoString);
    def.label = "File header G-code".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "G-code written at the very top of the output file, before any other content. Useful for adding metadata that printer firmware reads from the first lines of the file (e.g. estimated print time, filament usage). Supports placeholders like {print_time_total_sec}, {print_time_day}, {print_time_hour}, {print_time_minute}, {print_time_sec} and {used_filament_length}.".to_string();
    def.multiline = true;
    def.full_width = true;
    def.height = 8;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp:7048
    def = this.add("is_imex", ConfigOptionType::CoBool);
    def.label = "IDEX/IQEX Printer".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable parallel printing for printers with multiple independent carriages (IDEX, IQEX, and similar).".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:7058
    def = this.add("imex_firmware_managed_zones", ConfigOptionType::CoBool);
    def.label = "Firmware-managed zones".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "When enabled, the slicer emits G-code with the primary zone's contents centered on bed origin (0,0). The printer firmware is responsible for placing copies/mirrors at each physical zone position. Enable only on printers whose firmware applies its own zone offsets in copy/mirror mode (e.g. RepRapFirmware IDEX duplication mode). Has no effect in Primary mode.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:7069
    def = this.add("imex_gantry_count", ConfigOptionType::CoInt);
    def.label = "Gantry Count".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Number of independent Y-axis gantries. 1 for IDEX/single-rail IQEX. 2 for dual-gantry systems (divides bed into rows).".to_string();
    def.min = 1.0;
    def.max = 2.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(1)));
    // PrintConfig.cpp:7077
    def = this.add("imex_tools_per_gantry", ConfigOptionType::CoInt);
    def.label = "Tools per Gantry".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Number of independent toolheads per gantry along X. 2 for IDEX-style.".to_string();
    def.min = 1.0;
    def.max = 4.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(2)));
    // PrintConfig.cpp:7085
    def = this.add("imex_tool_layout", ConfigOptionType::CoEnum);
    def.label = "Tool 1 Position".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Physical position on the bed where tool T1 is located. Determines how tool indices map to bed zones. For single-gantry setups (IDEX) only left/right matters; for dual-gantry setups (IQEX) all four corners are selectable (front = lower Y / near the operator, rear = higher Y / back of machine).".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["front-left", "front-right", "rear-left", "rear-right"]);
    def.enum_labels = strings(&["Front-left", "Front-right", "Rear-left", "Rear-right"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::ImexToolLayout>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::ImexToolLayout>::with_value(enums::ImexToolLayout::from_i32(0))));
    // PrintConfig.cpp:7104
    def = this.add("imex_nozzle_clearance_x", ConfigOptionType::CoFloat);
    def.label = "Nozzle Clearance X".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Distance (mm) from the nozzle to the collision-side carriage edge in X. Used to calculate the width of the collision exclusion strip at each X boundary.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(30.0)));
    // PrintConfig.cpp:7112
    def = this.add("imex_nozzle_clearance_y", ConfigOptionType::CoFloat);
    def.label = "Nozzle Clearance Y".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Distance (mm) from the nozzle to the collision-side carriage edge in Y. Used to calculate the width of the collision exclusion strip at each Y boundary.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(30.0)));
    // PrintConfig.cpp:7120
    def = this.add("imex_carriage_margin", ConfigOptionType::CoFloat);
    def.label = "Safety Margin".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Non-blocking advisory clearance strip (mm) drawn inside the primary zone at each carriage boundary. Parts placed within this strip will still slice; it is a visual reminder to leave extra clearance near the zone edge.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.max = 200.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:7129
    def = this.add("imex_viz_theme", ConfigOptionType::CoEnum);
    def.label = "Visualization Theme".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Color theme for IDEX/IQEX bed zone visualization. Choose a colorblind-friendly theme if needed.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["standard", "deuteranopia", "tritanopia", "high_contrast"]);
    def.enum_labels = strings(&["Standard", "Deuteranopia / Protanopia (red-green)", "Tritanopia (blue-yellow)", "High Contrast"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::ImexVizTheme>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::ImexVizTheme>::with_value(enums::ImexVizTheme::from_i32(0))));
    // PrintConfig.cpp:7144
    def = this.add("imex_parallel_mode", ConfigOptionType::CoString);
    def.label = "IDEX/IQEX Print Mode".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Name of the active IDEX/IQEX parallel print mode, or \"primary\" for single-carriage printing. Requires IDEX/IQEX Printer enabled in the Printer preset (Printer → Multimaterial → IDEX/IQEX Configuration).".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("primary")));
    // PrintConfig.cpp:7150
    def = this.add("imex_head_filament_map", ConfigOptionType::CoString);
    def.label = "IDEX/IQEX head filament map".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Per-plate override mapping physical heads to filament slots (1-based). Empty means each head uses the first filament that the printer's physical extruder map routes to it.".to_string();
    def.mode = ConfigOptionMode::ComDevelop;
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp:7158
    def = this.add("imex_mode_names", ConfigOptionType::CoStrings);
    def.label = "IDEX/IQEX Mode Names".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Display names for each user-defined IDEX/IQEX parallel print mode.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionStrings::new()));
    // PrintConfig.cpp:7164
    def = this.add("imex_mode_active_tools", ConfigOptionType::CoStrings);
    def.label = "IDEX/IQEX Mode Active Tools".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Tool role assignments for each mode. Format: \"idx:P,idx:C,idx:M\" where P=Primary, C=Copy, M=Mirror (e.g. \"0:P,1:C,2:M,3:M\"). Managed by the IDEX/IQEX Modes editor in the Printer preset.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionStrings::new()));
    // PrintConfig.cpp:7170
    def = this.add("imex_mode_gcodes", ConfigOptionType::CoStrings);
    def.label = "IDEX/IQEX Mode G-codes".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "G-code or macro call to inject at print start for each mode.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionStrings::new()));
    // PrintConfig.cpp:7176
    def = this.add("manual_filament_change", ConfigOptionType::CoBool);
    def.label = "Manual Filament Change".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable this option to omit the custom Change filament G-code only at the beginning of the print. The tool change command (e.g., T0) will be skipped throughout the entire print. This is useful for manual multi-material printing, where we use M600/PAUSE to trigger the manual filament change action.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:7184
    def = this.add("wipe_tower_type", ConfigOptionType::CoEnum);
    def.label = "Wipe tower type".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Choose the wipe tower implementation for multi-material prints. Type 1 is recommended for Bambu and Qidi printers with a filament cutter. Type 2 offers better compatibility with multi-tool and MMU printers and provide overall better compatibility.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["type1", "type2"]);
    def.enum_labels = strings(&["Type 1", "Type 2"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::WipeTowerType>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::WipeTowerType>::with_value(enums::WipeTowerType::from_i32(1))));
    // PrintConfig.cpp:7195
    def = this.add("purge_in_prime_tower", ConfigOptionType::CoBool);
    def.label = "Purge in prime tower".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Purge remaining filament into prime tower.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:7201
    def = this.add("enable_filament_ramming", ConfigOptionType::CoBool);
    def.label = "Enable filament ramming".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable filament ramming".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:7207
    def = this.add("tool_change_on_wipe_tower", ConfigOptionType::CoBool);
    def.label = "Tool change on wipe tower".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Force the toolhead to travel to the wipe tower before issuing the tool change command (Tx).\n\nOnly relevant for multi-extruder (multi-toolhead) printers using a Type 2 wipe tower. By default Orca skips the travel on multi-toolhead machines because the firmware handles the head swap, which can result in the Tx command being issued above the printed part. Enable this option if you want the tool change to always be issued above the wipe tower instead.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:7217
    def = this.add("wait_for_temp_on_wipe_tower", ConfigOptionType::CoBool);
    def.label = "Wait for temperature on wipe tower".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Pick up the new tool without waiting for it to reach printing temperature, travel to the wipe tower, and wait for the temperature there, right before purging. Ooze from the heat-up lands on the tower instead of the model, and the travel overlaps with the heating.\n\nOnly relevant for multi-extruder (multi-toolhead) printers using a Type 2 wipe tower. The firmware or tool change macro must not wait for the temperature itself. When disabled, the temperature wait is issued right after the tool change command.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:7239
    def = this.add("wipe_tower_sparse_layers_combination", ConfigOptionType::CoBool);
    def.label = "Combine sparse layers".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "If enabled, consecutive layers on which the prime tower has no filament change are printed as a single thicker tower layer instead of one thin layer each, the same way infill combination merges sparse infill. The merged layer is printed at the top of the run, at the height of everything it covers.\n\nOnly whole layers are merged, and never past the maximum layer height of the nozzle printing the tower (three quarters of the nozzle diameter when that is left at 0). Two or more layers therefore have to fit under that limit before anything changes at all: at a 0.2 mm layer height under a 0.3 mm maximum nothing is merged, while at 0.1 mm three layers become one.\n\nUnlike \"No sparse layers\" the tower keeps following the model, so the toolhead never has to reach down to it. Has no effect with \"No sparse layers\", smooth timelapse or clumping detection, which need a tower on every layer.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:7253
    def = this.add("single_extruder_multi_material_priming", ConfigOptionType::CoBool);
    def.label = "Prime all printing extruders".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "If enabled, all printing extruders will be primed at the front edge of the print bed at the start of the print.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:7259
    def = this.add("toolchange_ordering", ConfigOptionType::CoEnum);
    def.label = "Toolchange ordering".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Advanced".to_string();
    def.tooltip = "Determines the order of tool changes on each layer.\n- Default: Starts with the last used extruder to minimize tool changes.\n- Cyclic: Uses a fixed tool sequence each layer. This sacrifices speed for better surface quality, as the extra toolchanges allow layers more time to cool.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["default", "cyclic"]);
    def.enum_labels = strings(&["Default", "Cyclic"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::ToolChangeOrderingType>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::ToolChangeOrderingType>::with_value(enums::ToolChangeOrderingType::from_i32(0))));
    // PrintConfig.cpp:7275
    def = this.add("toolchange_cyclic_order", ConfigOptionType::CoString);
    def.label = "Cyclic order".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Advanced".to_string();
    def.tooltip = "Custom filament sequence used by the cyclic toolchange ordering, as filament numbers separated by commas (e.g. \"3,2,1,4\").\nEach layer prints its filaments following this sequence; filaments not listed are printed last, in ascending order.\nLeave empty to cycle through the filaments in ascending order.".to_string();
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp:7286
    def = this.add("toolchange_cyclic_first_layer", ConfigOptionType::CoBool);
    def.label = "Apply cyclic order to first layer".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Advanced".to_string();
    def.tooltip = "Applies the cyclic toolchange order to the first layer as well.\nBy default this is disabled, because the first layer is instead ordered for the best bed adhesion: filaments that print small, fragile first-layer features are printed last, so the following tool changes and travel moves are less likely to knock those weakly anchored parts loose. This first-layer order also honors a custom first layer filament sequence when one is set. The cyclic order's benefit (extra tool changes give each layer more time to cool) does not apply to the first layer, which is printed slowly and hot for adhesion.\nEnable this only if you need the exact same tool sequence on every layer, including the first, at the cost of that adhesion optimization.".to_string();
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:7327
    def = this.add("z_offset", ConfigOptionType::CoFloat);
    def.label = "Z offset".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This value will be added (or subtracted) from all the Z coordinates in the output G-code. It is used to compensate for bad Z endstop position: for example, if your endstop zero actually leaves the nozzle 0.3mm far from the print bed, set this to -0.3 (or fix your endstop).".to_string();
    def.sidetext = "mm".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:7685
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
    // PrintConfig.cpp:7696
    def = this.add("build_plate_tilt_x", ConfigOptionType::CoFloat);
    def.label = "Build plate tilt X".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "Tilt angle of the build plate along the X axis. A positive value tilts the plate so the +X side is higher, shifting gravity toward -X and increasing overhangs on the +X side. A negative value tilts the -X side higher. Set to 0 for no X-axis tilt. In belt printer mode, this is automatically synced to the belt angle.".to_string();
    def.sidetext = "°".to_string();
    def.min = -89.0;
    def.max = 89.0;
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:7709
    def = this.add("build_plate_tilt_y", ConfigOptionType::CoFloat);
    def.label = "Build plate tilt Y".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "Tilt angle of the build plate along the Y axis. A positive value tilts the plate so the +Y side is higher, shifting gravity toward -Y and increasing overhangs on the +Y side. A negative value tilts the -Y side higher. Set to 0 for no Y-axis tilt.".to_string();
    def.sidetext = "°".to_string();
    def.min = -89.0;
    def.max = 89.0;
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:7721
    def = this.add("belt_printer", ConfigOptionType::CoBool);
    def.label = "Enable belt printing".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Printable space".to_string();
    def.tooltip = "Enable belt printer mode. Belt printers use a conveyor belt as the build surface, tilted at an angle (typically 45 degrees). The slicer will rotate the slicing plane and transform G-code coordinates for the tilted build surface.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:7730
    def = this.add("belt_printer_infinite_y", ConfigOptionType::CoBool);
    def.label = "Infinite Y axis".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Printable space".to_string();
    def.tooltip = "Enable infinite Y axis for belt printers. When enabled, the Y axis build volume limit is effectively removed, allowing objects of any length to be printed along the belt direction.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:7742
    def = this.add("belt_slice_rotation", ConfigOptionType::CoEnum);
    def.label = "Belt tilt axis".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Printable space".to_string();
    def.tooltip = "Axis the mesh is rotated about before slicing. This is the belt printer's tilt: an isometric (no distortion) rotation that also drives bed rendering and support gravity tilt, and that the G-code back-transform inverts before the machine-frame shear/scale and remap. X is the typical gantry tilt (belt travels along Y).".to_string();
    def.mode = ConfigOptionMode::ComDevelop;
    def.enum_values = strings(&["none", "x", "y", "z"]);
    def.enum_labels = strings(&["None", "X", "Y", "Z"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::BeltRotationAxis>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::BeltRotationAxis>::with_value(enums::BeltRotationAxis::from_i32(1))));
    // PrintConfig.cpp:7756
    def = this.add("belt_slice_rotation_angle", ConfigOptionType::CoFloat);
    def.label = "Belt tilt angle".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Printable space".to_string();
    def.tooltip = "Tilt angle of the belt surface, in degrees. Most belt printers use 45°. Positive values rotate counter-clockwise looking down the positive tilt axis; the magnitude is also the physical belt tilt used for bed rendering and support gravity.".to_string();
    def.sidetext = "°".to_string();
    def.min = -180.0;
    def.max = 180.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(45.0)));
    // PrintConfig.cpp:7769
    def = this.add("belt_frame_tilt_decouple", ConfigOptionType::CoBool);
    def.label = "Decouple machine-frame tilt".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Printable space".to_string();
    def.tooltip = "Expert override: set the machine-frame (G-code shear/scale) tilt angle independently of the pre-slice rotation angle. When disabled, the machine-frame transform is derived from the belt tilt angle, so a single angle drives both stages. Enable only to compensate for a machine whose physical gantry tilt differs from the slicing rotation.".to_string();
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:7780
    def = this.add("belt_frame_tilt_angle", ConfigOptionType::CoFloat);
    def.label = "Machine-frame tilt angle".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Printable space".to_string();
    def.tooltip = "Tilt angle (degrees) used to derive the machine-frame shear (cot) and scale (1/|sin|) applied to G-code. Only used when 'Decouple machine-frame tilt' is enabled; otherwise the belt tilt angle is used.".to_string();
    def.sidetext = "°".to_string();
    def.min = -89.9;
    def.max = 89.9;
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(45.0)));
    // PrintConfig.cpp:7806
    def = this.add("gcode_remap_x", ConfigOptionType::CoEnum);
    def.label = "G-code remap X".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Printable space".to_string();
    def.tooltip = "Which slicing axis maps to machine X in G-code output. Applied AFTER slicing, during G-code generation.".to_string();
    def.mode = ConfigOptionMode::ComDevelop;
    def.enum_values = strings(&["pos_x", "pos_y", "pos_z", "neg_x", "neg_y", "neg_z", "rev_x", "rev_y", "rev_z"]);
    def.enum_labels = strings(&["+X", "+Y", "+Z", "-X", "-Y", "-Z", "Rev X", "Rev Y", "Rev Z"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::RemapAxis>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::RemapAxis>::with_value(enums::RemapAxis::from_i32(0))));
    // PrintConfig.cpp:7809
    def = this.add("gcode_remap_y", ConfigOptionType::CoEnum);
    def.label = "G-code remap Y".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Printable space".to_string();
    def.tooltip = "Which slicing axis maps to machine Y in G-code output. Applied AFTER slicing, during G-code generation.".to_string();
    def.mode = ConfigOptionMode::ComDevelop;
    def.enum_values = strings(&["pos_x", "pos_y", "pos_z", "neg_x", "neg_y", "neg_z", "rev_x", "rev_y", "rev_z"]);
    def.enum_labels = strings(&["+X", "+Y", "+Z", "-X", "-Y", "-Z", "Rev X", "Rev Y", "Rev Z"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::RemapAxis>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::RemapAxis>::with_value(enums::RemapAxis::from_i32(1))));
    // PrintConfig.cpp:7812
    def = this.add("gcode_remap_z", ConfigOptionType::CoEnum);
    def.label = "G-code remap Z".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Printable space".to_string();
    def.tooltip = "Which slicing axis maps to machine Z in G-code output. Applied AFTER slicing, during G-code generation.".to_string();
    def.mode = ConfigOptionMode::ComDevelop;
    def.enum_values = strings(&["pos_x", "pos_y", "pos_z", "neg_x", "neg_y", "neg_z", "rev_x", "rev_y", "rev_z"]);
    def.enum_labels = strings(&["+X", "+Y", "+Z", "-X", "-Y", "-Z", "Rev X", "Rev Y", "Rev Z"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::RemapAxis>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::RemapAxis>::with_value(enums::RemapAxis::from_i32(2))));
    // PrintConfig.cpp:7821
    def = this.add("belt_support_floor_offset", ConfigOptionType::CoFloat);
    def.label = "Support Floor Z offset".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Printable space".to_string();
    def.tooltip = "Shifts the computed belt floor up or down (mm). Negative values lower the floor, allowing more supports to survive. Use this to diagnose belt floor formula issues.".to_string();
    def.sidetext = "mm".to_string();
    def.min = -500.0;
    def.max = 500.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:7831
    def = this.add("enable_belt_purge_tower", ConfigOptionType::CoBool);
    def.label = "Enable belt purge tower".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Multimaterial".to_string();
    def.tooltip = "Belt-printer replacement for the wipe/prime tower. When enabled on a belt printer, a purge prism is automatically generated next to the printed parts and filament-change purging is routed into it (the classic wipe tower cannot be used on belt printers because its G-code bypasses the belt transform). Only available on belt printers.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:7842
    def = this.add("belt_purge_tower_width", ConfigOptionType::CoFloat);
    def.label = "Belt purge tower width".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Printable space".to_string();
    def.tooltip = "Width (machine X, across the belt) of the purge prism that is automatically generated on belt printers when the belt purge tower is enabled and multiple filaments are used. Filament-change purging is routed into this prism's extrusions instead of a classic wipe tower. Its height is computed automatically from the worst-case purge volume per layer: a wider prism results in a shorter one.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 1.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(35.0)));
    // PrintConfig.cpp:7867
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
    // PrintConfig.cpp:7878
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
    // PrintConfig.cpp:7900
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
    // PrintConfig.cpp:7910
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
    // PrintConfig.cpp:7924
    def = this.add("tree_support_auto_brim", ConfigOptionType::CoBool);
    def.label = "Auto brim width".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Enabling this option means the width of the brim for tree support will be automatically calculated.".to_string();
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:7930
    def = this.add("tree_support_brim_width", ConfigOptionType::CoFloat);
    def.label = "Tree support brim width".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Distance from tree branch to the outermost brim line.".to_string();
    def.min = 0.0;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(3.0)));
    // PrintConfig.cpp:7972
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
    // PrintConfig.cpp:7991
    def = this.add("tree_support_with_infill", ConfigOptionType::CoBool);
    def.label = "Tree support with infill".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "This setting specifies whether to add infill inside large hollows of tree support.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:7998
    def = this.add("support_ironing", ConfigOptionType::CoBool);
    def.label = "Ironing Support Interface".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Support".to_string();
    def.tooltip = "Ironing is using small flow to print on same height of support interface again to make it more smooth. This setting controls whether support interface being ironed. When enabled, support interface will be extruded as solid too.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:8040
    def = this.add("activate_chamber_temp_control", ConfigOptionType::CoBools);
    def.label = "Activate temperature control".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable this option for automated chamber temperature control. This option activates the emitting of an M191 command before the \"machine_start_gcode\" which sets the chamber temperature and waits until it is reached. In addition, it emits an M141 command at the end of the print to turn off the chamber heater, if present.\n\nThis option relies on the firmware supporting the M191 and M141 commands either via macros or natively and is usually used when an active chamber heater is installed.".to_string();
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[false])));
    // PrintConfig.cpp:8049
    def = this.add("chamber_temperature", ConfigOptionType::CoInts);
    def.label = "Chamber temperature".to_string();
    def.full_label = "Chamber temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "For high-temperature materials like ABS, ASA, PC, and PA, a higher chamber temperature can help suppress or reduce warping and potentially lead to higher interlayer bonding strength. However, at the same time, a higher chamber temperature will reduce the efficiency of air filtration for ABS and ASA.\n\nFor PLA, PETG, TPU, PVA, and other low-temperature materials, this option should be disabled (set to 0) as the chamber temperature should be low to avoid extruder clogging caused by material softening at the heat break.\n\nIf enabled, this parameter also sets a G-code variable named chamber_temperature, which can be used to pass the desired chamber temperature to your print start macro, or a heat soak macro like this:\nPRINT_START (other variables) CHAMBER_TEMP=[chamber_temperature]\nThis may be useful if your printer does not support M141/M191 commands, or if you desire to handle heat soaking in the print start macro if no active chamber heater is installed.".to_string();
    def.sidetext = "℃".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![0])));
    // PrintConfig.cpp:8070
    def = this.add("chamber_minimal_temperature", ConfigOptionType::CoInts);
    def.label = "Minimal".to_string();
    def.full_label = "Chamber minimal temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This is the chamber temperature at which printing should start, while the chamber continues heating toward the \"Target\" chamber temperature. For example, set the Target to 60 and the Minimal to 50 to begin printing once the chamber reaches 50℃, without waiting for the full 60℃.\n\nIt sets a G-code variable named chamber_minimal_temperature, which can be passed to your print start macro or a heat soak macro, like this:\nPRINT_START (other variables) CHAMBER_MIN_TEMP=[chamber_minimal_temperature]\n\nUnlike the \"Target\" chamber temperature, this option does not emit any M141/M191 commands; it only exposes the value to your custom G-code. It should not exceed the \"Target\" chamber temperature.".to_string();
    def.sidetext = "℃".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![0])));
    // PrintConfig.cpp:8131
    def = this.add("change_extrusion_role_gcode", ConfigOptionType::CoString);
    def.label = "Change extrusion role G-code".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This G-code is inserted when the extrusion role is changed.".to_string();
    def.multiline = true;
    def.full_width = true;
    def.height = 5;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("")));
    // PrintConfig.cpp:8140
    def = this.add("filament_change_extrusion_role_gcode", ConfigOptionType::CoStrings);
    def.label = "Change extrusion role G-code (filament)".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This G-code is inserted when the extrusion role is changed for the active filament.".to_string();
    def.multiline = true;
    def.full_width = true;
    def.height = 5;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionStrings::from_values(vec!["".to_string()])));
    // PrintConfig.cpp:8200
    def = this.add("separated_infills", ConfigOptionType::CoBool);
    def.label = "Separated infills".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Centers the internal infill of each part on itself, as if it were sliced on its own, instead of on the whole assembly. Parts that touch or overlap are treated as one body and share a center; separate parts (or distinct 3D objects) each get their own.\nUseful when an assembly groups several objects that should each keep a consistent, self-centered infill.\nAdaptive Cubic and Support Cubic always center each part on itself, and Lightning infill is generated for the whole object and is unaffected.".to_string();
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:8212
    def = this.add("center_of_surface_pattern", ConfigOptionType::CoEnum);
    def.label = "Center surface pattern on".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Strength".to_string();
    def.tooltip = "Chooses where the centering point of centered top/bottom surface patterns (Archimedean Chords, Octagram Spiral) is placed.\n - Each Surface: centers the pattern on every individual surface region, so each island is symmetric on its own.\n - Each Model: centers the pattern on each connected body. Parts that touch or overlap share one center; parts detached from the rest each get their own.\n - Each Assembly: uses a single shared center for the whole object or assembly.".to_string();
    def.mode = ConfigOptionMode::ComExpert;
    def.enum_values = strings(&["each_surface", "each_model", "each_assembly"]);
    def.enum_labels = strings(&["Each Surface", "Each Model", "Each Assembly"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::CenterOfSurfacePattern>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::CenterOfSurfacePattern>::with_value(enums::CenterOfSurfacePattern::from_i32(0))));
    // PrintConfig.cpp:8323
    def = this.add("prime_volume", ConfigOptionType::CoFloat);
    def.label = "Prime volume".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This is the volume of material to prime the extruder with on the tower.".to_string();
    def.sidetext = "mm³".to_string();
    def.min = 1.0;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(45.0)));
    // PrintConfig.cpp:8389
    def = this.add("wipe_tower_cone_angle", ConfigOptionType::CoFloat);
    def.label = "Stabilization cone apex angle".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Angle at the apex of the cone that is used to stabilize the wipe tower. Larger angle means wider base.".to_string();
    def.sidetext = "°".to_string();
    def.min = 0.0;
    def.max = 90.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(30.0)));
    // PrintConfig.cpp:8399
    def = this.add("wipe_tower_max_purge_speed", ConfigOptionType::CoFloat);
    def.label = "Maximum wipe tower print speed".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "The maximum print speed when purging in the wipe tower and printing the wipe tower sparse layers. When purging, if the sparse infill speed or calculated speed from the filament max volumetric speed is lower, the lowest will be used instead.\n\nWhen printing the sparse layers, if the sparse infill speed or calculated speed from the filament max volumetric speed is lower, the lowest will be used instead.\n\nIncreasing this speed may affect the tower's stability as well as increase the force with which the nozzle collides with any blobs that may have formed on the wipe tower.\n\nBefore increasing this parameter beyond the default of 90 mm/s, make sure your printer can reliably bridge at the increased speeds and that ooze when tool changing is well controlled.\n\nFor the wipe tower external perimeters the internal perimeter speed is used, also limited by this setting.".to_string();
    def.sidetext = "mm/s".to_string();
    def.min = 10.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(90.0)));
    // PrintConfig.cpp:8412
    def = this.add("wipe_tower_wall_type", ConfigOptionType::CoEnum);
    def.label = "Wall type".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Wipe tower outer wall type.\n1. Rectangle: A rectangle with fixed width and height.\n2. Cone: A cone with a fillet at the bottom to help stabilize the wipe tower.\n3. Rib: The default wall type, which adds four ribs to the tower wall for enhanced stability.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["rectangle", "cone", "rib"]);
    def.enum_labels = strings(&["Rectangle", "Cone", "Rib"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::WipeTowerWallType>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::WipeTowerWallType>::with_value(enums::WipeTowerWallType::from_i32(2))));
    // PrintConfig.cpp:8428
    def = this.add("wipe_tower_extra_rib_length", ConfigOptionType::CoFloat);
    def.label = "Extra rib length".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Positive values can increase the size of the rib wall, while negative values can reduce the size. However, the size of the rib wall can not be smaller than that determined by the cleaning volume.".to_string();
    def.sidetext = "mm".to_string();
    def.max = 300.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PrintConfig.cpp:8437
    def = this.add("wipe_tower_rib_width", ConfigOptionType::CoFloat);
    def.label = "Rib width".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Rib width is always less than half the prime tower side length.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.max = 300.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(8.0)));
    // PrintConfig.cpp:8446
    def = this.add("wipe_tower_fillet_wall", ConfigOptionType::CoBool);
    def.label = "Fillet wall".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "The wall of prime tower will fillet.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:8453
    def = this.add("wipe_tower_filament", ConfigOptionType::CoInt);
    def.gui_type = GUIType::IEnumOpen;
    def.label = "Wipe tower".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Extruders".to_string();
    def.tooltip = "The extruder to use when printing perimeter of the wipe tower. Set to 0 to use the one that is available (non-soluble would be preferred).".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(0)));
    // PrintConfig.cpp:8463
    def = this.add("wiping_volumes_extruders", ConfigOptionType::CoFloats);
    def.label = "Purging volumes - load/unload volumes".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This vector saves required volumes to change from/to each tool used on the wipe tower. These values are used to simplify creation of the full purging volumes below.".to_string();
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![70.0, 70.0, 70.0, 70.0, 70.0, 70.0, 70.0, 70.0, 70.0, 70.0])));
    // PrintConfig.cpp:8486
    def = this.add("enable_tower_interface_cooldown_during_tower", ConfigOptionType::CoBool);
    def.label = "Cool down from interface boost during prime tower".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "When interface-layer temperature boost is active, set the nozzle back to print temperature at the start of the prime tower so it cools down during the tower.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:8523
    def = this.add("belt_purge_tower_object", ConfigOptionType::CoBool);
    def.label = "Belt purge tower object".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Flush options".to_string();
    def.tooltip = "Marks the auto-generated belt purge prism. Managed automatically; do not set manually.".to_string();
    def.mode = ConfigOptionMode::ComDevelop;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:8530
    def = this.add("wipe_tower_bridging", ConfigOptionType::CoFloat);
    def.label = "Maximal bridging distance".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Maximal distance between supports on sparse infill sections.".to_string();
    def.sidetext = "mm".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(10.0)));
    // PrintConfig.cpp:8537
    def = this.add("wipe_tower_extra_spacing", ConfigOptionType::CoPercent);
    def.label = "Wipe tower purge lines spacing".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Spacing of purge lines on the wipe tower.".to_string();
    def.sidetext = "%".to_string();
    def.min = 100.0;
    def.max = 300.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPercent::with_value(100.0)));
    // PrintConfig.cpp:8546
    def = this.add("wipe_tower_extra_flow", ConfigOptionType::CoPercent);
    def.label = "Extra flow for purging".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Extra flow used for the purging lines on the wipe tower. This makes the purging lines thicker than they normally would be. The spacing is adjusted automatically.".to_string();
    def.sidetext = "%".to_string();
    def.min = 100.0;
    def.max = 300.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPercent::with_value(100.0)));
    // PrintConfig.cpp:8556
    def = this.add("idle_temperature", ConfigOptionType::CoInts);
    def.label = "Idle temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Nozzle temperature when the tool is currently not used in multi-tool setups. This is only used when 'Ooze prevention' is active in Print Settings. Set to 0 to disable.".to_string();
    def.sidetext = "℃".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![0])));
    // PrintConfig.cpp:8581
    def = this.add("hole_to_polyhole", ConfigOptionType::CoBool);
    def.label = "Convert holes to polyholes".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Search for almost-circular holes that span more than one layer and convert the geometry to polyholes. Use the nozzle size and the (biggest) diameter to compute the polyhole.\nSee http://hydraraptor.blogspot.com/2011/02/polyholes.html".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PrintConfig.cpp:8590
    def = this.add("hole_to_polyhole_threshold", ConfigOptionType::CoFloatOrPercent);
    def.label = "Polyhole detection margin".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Maximum defection of a point to the estimated radius of the circle.\nAs cylinders are often exported as triangles of varying size, points may not be on the circle circumference. This setting allows you some leeway to broaden the detection.\nIn mm or in % of the radius.".to_string();
    def.sidetext = "mm or %".to_string();
    def.max_literal = 10.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloatOrPercent::with_value(0.01, false)));
    // PrintConfig.cpp:8603
    def = this.add("hole_to_polyhole_twisted", ConfigOptionType::CoBool);
    def.label = "Polyhole twist".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Rotate the polyhole every layer.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(true)));
    // PrintConfig.cpp:8610
    def = this.add("hole_to_polyhole_max_edges", ConfigOptionType::CoInt);
    def.label = "Maximum Polyhole edge count".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Maximum number of polyhole edges\nThis setting limits the amount of edges a polyhole can have".to_string();
    def.min = 3.0;
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(50)));
    // PrintConfig.cpp:8619
    def = this.add("thumbnails", ConfigOptionType::CoString);
    def.gui_type = GUIType::OneString;
    def.label = "G-code thumbnails".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Picture sizes to be stored into a .gcode and .sl1 / .sl1s files, in the following format: \"XxY, XxY, ...\"".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionString::with_value("48x48/PNG,300x300/PNG")));
    // PrintConfig.cpp:8626
    def = this.add("thumbnails_format", ConfigOptionType::CoEnum);
    def.label = "Format of G-code thumbnails".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Format of G-code thumbnails: PNG for best quality, JPG for smallest size, QOI for low memory firmware.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["PNG", "JPG", "QOI", "BTT_TFT", "COLPIC"]);
    def.enum_labels = strings(&["PNG", "JPG", "QOI", "BTT TT", "ColPic"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::GCodeThumbnailsFormat>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::GCodeThumbnailsFormat>::with_value(enums::GCodeThumbnailsFormat::from_i32(0))));
    // PrintConfig.cpp:8721
    def = this.add("min_length_factor", ConfigOptionType::CoFloat);
    def.label = "Minimum wall length".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Adjust this value to prevent short, unclosed walls from being printed, which could increase print time. The value is a multiple of the wall width. Higher values remove more and longer walls.\n\nNOTE: Bottom and top surfaces will not be affected by this value to prevent visual gaps on the outside of the model. Adjust 'One wall threshold' in the 'Walls and surfaces' settings below to adjust the sensitivity of what is considered a top-surface. 'One wall threshold' is only visible if this setting is set above the default value of 0.5, or if single-wall top surfaces is enabled.".to_string();
    def.min = 0.0;
    def.max = 25.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.5)));
    // PrintConfig.cpp:8734
    def = this.add("wall_maximum_resolution", ConfigOptionType::CoFloat);
    def.label = "Maximum wall resolution".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "This value determines the smallest wall line segment length in mm. The smaller you set this value, the more accurate and precise the walls will be.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.005;
    def.max = 0.5;
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.5)));
    // PrintConfig.cpp:8745
    def = this.add("wall_maximum_deviation", ConfigOptionType::CoFloat);
    def.label = "Maximum wall deviation".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "The maximum deviation allowed when reducing the resolution for the 'Maximum wall resolution' setting. If you increase this, the print will be less accurate, but the G-code will be smaller. 'Maximum wall deviation' limits 'Maximum wall resolution', so if the two conflict, 'Maximum wall deviation' takes precedence.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.005;
    def.max = 0.05;
    def.mode = ConfigOptionMode::ComExpert;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.02500000037252903)));
    // PrintConfig.cpp:8757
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
    // PrintConfig.cpp, a generated key
    def = this.add("filament_retract_after_wipe", ConfigOptionType::CoPercents);
    def.nullable = true;
    def.label = "Retract amount after wipe".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "This is the length of fast retraction after wipe, relative to retraction length.\nThe value will be clamped by 100% minus the retract amount before the wipe value.".to_string();
    def.sidetext = "%".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPercentsNullable::from_values(vec![0.0])));
    // PrintConfig.cpp:8873
    def = this.add("filament_max_temperature_drop_when_ec", ConfigOptionType::CoFloats);
    def.printer_technology = PrinterTechnology::PtFFF;
    def.mode = ConfigOptionMode::ComDevelop;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![0.0])));
    // PelletPrintConfig.inc:5
    def = this.add("pellet_ers_mode", ConfigOptionType::CoBool);
    def.label = "Pellet extruder mode".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable this for pellet/screw extruders.\n\nWhen enabled, Extrusion Rate Smoothing is applied across ALL flow transitions, including travel moves, retracts, and any discontinuity in the extrusion path. The standard ERS only smooths within continuous extrusion segments and assumes pressure drops to zero after a travel move > 3mm.\n\nPellet extruders have high mechanical inertia in the screw and molten material in the barrel, so pressure persists through gaps. This mode removes the 3mm gap limit and treats the entire layer as one continuous flow segment.\n\nEnabling this unlocks additional pellet-specific settings:\n• ERS travel threshold — minimum travel distance that triggers ramp-up/down\n• ERS ramp profile — feedrate curve shape (Linear, Sqrt, Exponential)\n• ERS deceleration slope — separate slope for ramp-down\n• ERS minimum flow rate — volumetric rate at ramp boundaries\n\nRequires 'Extrusion rate smoothing' > 0 to have any effect.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PelletPrintConfig.inc:26
    def = this.add("pellet_ers_travel_threshold_mm", ConfigOptionType::CoFloat);
    def.label = "ERS travel threshold".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Minimum travel move length (in mm) that triggers ramp-up/ramp-down in Pellet ERS mode.\n\nTravel moves shorter than this threshold are treated as continuous extrusion - no ramp-up or ramp-down is applied because the extruder pressure hasn't decayed significantly. This prevents unnecessary feedrate variations on small gaps between infill lines or close features.\n\nRecommended values:\n• 0mm: Always apply ramp-up/down (safest for large pressure changes)\n• 3-5mm: Good balance for most pellet extruders (default)\n• 10mm+: Aggressive - only ramp on large travels (requires fast pressure response)\n\nOnly affects Pellet ERS mode.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.max = 100.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(3.0)));
    // PelletPrintConfig.inc:45
    def = this.add("pellet_ers_ramp_profile", ConfigOptionType::CoEnum);
    def.label = "ERS ramp profile".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Shape of the feedrate curve during ramp-up and ramp-down in Pellet ERS mode.\n\n• Sqrt (recommended): kinematic law v² = v₀² + 2as — the ONLY profile with constant flow acceleration, exactly equal to the configured slope, along the whole ramp. Shortest possible ramp that respects the slope limit, and the only shape for which the pressure time constant compensation is exact. Use this for both calibration and production.\n\n• Linear: linear feedrate over distance. The effective slope is halved internally to keep the instantaneous peak within the configured limit, so ramps are ~2x longer than Sqrt. Keep as a control experiment only.\n\n• Exponential: not recommended — even with the internal 3x slope reduction the local peak still exceeds the configured limit, and the ramp never exactly reaches the target rate.\n\nOnly affects Pellet ERS mode.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.enum_values = strings(&["linear", "sqrt", "exponential"]);
    def.enum_labels = strings(&["Linear", "Sqrt (kinematic)", "Exponential"]);
    def.enum_keys_map = Some(ConfigOptionEnum::<enums::PelletERSRampProfile>::get_enum_values());
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::PelletERSRampProfile>::with_value(enums::PelletERSRampProfile::from_i32(1))));
    // PelletPrintConfig.inc:72
    def = this.add("pellet_ers_deceleration_slope", ConfigOptionType::CoFloat);
    def.label = "ERS deceleration slope".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Separate volumetric extrusion rate slope for ALL flow decelerations: boundary ramp-downs before travels AND internal slowdowns (overhangs, slower features, width changes).\n\nWhen set to 0, decelerations use the same slope as accelerations (the main 'Extrusion rate smoothing' value).\n\nThe pressurize/release asymmetry is a property of the screw: residual pressure in the barrel makes the flow decay slower than it builds up, so the deceleration slope is typically LOWER than the main slope.\n\nReference values:\n• 0: symmetric response (start here, sweep only if the seam shows residual defects with a calibrated main slope)\n• 0.3–0.7 × main slope: typical range for screw extruders\n\nOnly affects Pellet ERS mode.".to_string();
    def.sidetext = "mm³/s²".to_string();
    def.min = 0.0;
    def.max = 500.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PelletPrintConfig.inc:95
    def = this.add("pellet_ers_min_rate", ConfigOptionType::CoFloat);
    def.label = "ERS minimum flow rate".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Minimum volumetric extrusion rate at the start of a ramp-up and at the end of a ramp-down, in mm³/s.\n\nThis is the flow rate the extruder starts from after a travel move (ramp-up) or decelerates to before a travel move (ramp-down). A higher value reduces the initial slow phase but may cause blobs if set above the extruder's minimum reliable flow.\n\nOnly affects Pellet ERS mode.".to_string();
    def.sidetext = "mm³/s".to_string();
    def.min = 0.1;
    def.max = 50.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.5)));
    // PelletPrintConfig.inc:112
    def = this.add("pellet_ers_rampup_flow", ConfigOptionType::CoPercent);
    def.label = "ERS ramp-up flow".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Extrusion amount multiplier applied along the ERS ramp-up zones (Pellet mode).\n\nThe feedrate ramp alone cannot rebuild the screw pressure: while the commanded flow rises, part of the extruded material charges the melt reservoir instead of forming the bead, leaving the start of the path under-extruded (visible at the seam).\nValues above 100% feed extra material during ramp-up so the pressure builds faster and the bead stays at nominal volume.\n\nWith the Sqrt ramp profile the flow acceleration is constant along the ramp, so a constant percentage is the physically correct compensation.\n\nReference values:\n• 100%: no trim (recommended starting point — calibrate the pressure time constant τ first, this trim is only for the residual)\n• 105–130%: typical trim if some under-extrusion remains at path starts after calibrating τ\n• >150%: suspicious — usually means τ is set too low, recalibrate τ instead\n\nRequires relative extruder addressing. 100% = no compensation.".to_string();
    def.sidetext = "%".to_string();
    def.min = 10.0;
    def.max = 300.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPercent::with_value(100.0)));
    // PelletPrintConfig.inc:137
    def = this.add("pellet_ers_rampdown_flow", ConfigOptionType::CoPercent);
    def.label = "ERS ramp-down flow".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Extrusion amount multiplier applied along the ERS ramp-down zones (Pellet mode).\n\nDuring ramp-down the melt reservoir keeps pushing material out while the commanded flow decreases, leaving the end of the path over-extruded (visible at the seam).\nValues below 100% feed less material during ramp-down, letting the stored pressure supply the missing volume so the bead stays nominal.\n\nWith the Sqrt ramp profile the flow deceleration is constant along the ramp, so a constant percentage is the physically correct compensation.\n\nReference values:\n• 100%: no trim (recommended starting point — calibrate the pressure time constant τ first, this trim is only for the residual)\n• 60–90%: typical trim if some over-extrusion remains at path ends after calibrating τ\n• <50%: suspicious — usually means τ is set too low, recalibrate τ instead\n\nRequires relative extruder addressing. 100% = no compensation.".to_string();
    def.sidetext = "%".to_string();
    def.min = 10.0;
    def.max = 300.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionPercent::with_value(100.0)));
    // PelletPrintConfig.inc:161
    def = this.add("pellet_ers_pressure_tau", ConfigOptionType::CoFloat);
    def.label = "ERS pressure time constant".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Time constant τ of the melt pressure reservoir (screw + barrel + nozzle), in seconds. 0 = disabled.\n\nWhen set, the extruded amount inside ERS ramps is compensated point by point with the first-order model: E_scale = 1 ± τ·slope/Q. During ramp-up extra material charges the reservoir, during ramp-down the stored pressure supplies part of the bead. The compensation automatically adapts to the configured slope and to the position along the ramp (stronger near the minimum flow rate).\n\nτ is a physical property of the machine/material/nozzle: calibrate it once per nozzle (expect it to grow steeply as the nozzle gets smaller) and it stays valid for any slope. The ramp-up/ramp-down flow percentages act as an additional trim on top of this compensation for what the linear model does not capture (shear-thinning, screw feed non-linearity).\n\nReference values:\n• 0: disabled (no compensation)\n• 0.05–0.15 s: typical starting range for large nozzles (4–8 mm); the ORNL BAAM extruder was measured at τ ≈ 0.06–0.09 s\n• 0.2–1 s: expected range for small nozzles (1–2 mm), where the flow resistance is much higher\nCalibration: sweep 0 → 0.5 s (step 0.005) on a seam tower and pick the height where the seam under/over-extrusion disappears.\n\nPhysical limit: when τ × slope exceeds the ERS minimum flow rate, the ramp-down tail would require negative extrusion (suction) and the compensation saturates. Keep τ ≤ min_rate/slope, or raise the minimum flow rate / lower the slope.\n\nRequires relative extruder addressing. Only affects Pellet ERS mode.".to_string();
    def.sidetext = "s".to_string();
    def.min = 0.0;
    def.max = 10.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.0)));
    // PelletPrintConfig.inc:195
    def = this.add("single_path_mode", ConfigOptionType::CoBool);
    def.label = "Single path".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Others".to_string();
    def.tooltip = "Pellet travel-minimization mode (similar to Cura's \"Connect Infill Lines\", taken further). When enabled: (1) connectable line-based infill (Rectilinear, Grid, Triangles, Lightning, ...) is joined into one continuous path along the inner wall, with no internal travel; (2) the inner wall ends exactly where the infill begins, so there is no wall-to-infill travel; (3) on islands with no connectable infill, the wall seam is placed at the point closest to where the previous island ended, minimizing the unavoidable travel between separate islands. Critical for pellet printers, where long travel moves degrade the melt. The infill-connect part (1) only applies to line-based patterns; the wall and inter-island seam optimization (2,3) applies to any pattern and even at 0% infill.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PelletPrintConfig.inc:210
    def = this.add("single_path_wall_ribs", ConfigOptionType::CoBool);
    def.label = "Wall rib connectors".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Others".to_string();
    def.tooltip = "Merge all wall loops of an island (outer wall and hole walls) into one continuous extrusion path by adding short rib connectors at their closest approach: two touching beads side by side, like a thin internal rib. Eliminates the travel moves between the outer wall and each hole wall at the cost of a small amount of extra material, and adds stiffness. Only walls printed as closed loops with the same role and width are merged. Requires Single path mode.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PelletPrintConfig.inc:222
    def = this.add("single_path_wall_rib_max_length", ConfigOptionType::CoFloat);
    def.label = "Wall rib max length".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Others".to_string();
    def.tooltip = "Maximum length of a wall rib connector. Wall loops farther apart than this are not merged: a very long rib would cross half the part (and everything below it), while the travel it replaces is already minimized by Single path mode. Keep it in the range of a sensible structural rib.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(20.0)));
    // PelletPrintConfig.inc:235
    def = this.add("pellet_adaptive_layer_height", ConfigOptionType::CoBool);
    def.label = "Adaptive layer height".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Print thinner layers where the part leans, so that each layer rests on the one below.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PelletPrintConfig.inc:242
    def = this.add("adaptive_layer_surface_step", ConfigOptionType::CoFloat);
    def.label = "Surface step".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Maximum step height visible on sloped surfaces. Smaller values produce finer layers on overhangs.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.01;
    def.max = 10.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(1.0)));
    // PelletPrintConfig.inc:253
    def = this.add("adaptive_layer_min_height", ConfigOptionType::CoFloat);
    def.label = "Minimum layer height".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.category = "Quality".to_string();
    def.tooltip = "Minimum layer height when adaptive mode is active.".to_string();
    def.sidetext = "mm".to_string();
    def.min = 0.01;
    def.max = 1.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloat::with_value(0.08)));
    // PelletPrintConfig.inc:263
    def = this.add("volume_based_cooling", ConfigOptionType::CoBools);
    def.label = "Volume-based cooling (Beta)".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "BETA: When enabled, the minimum layer time is computed from the layer height squared instead of using a fixed time threshold. Required time = layer_height² (mm²) × cooling time per cross-section (s/mm²). This replaces the fixed 'Layer time' slowdown setting and scales automatically across different process and printer profiles.".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBools::from_bools(&[false])));
    // PelletPrintConfig.inc:273
    def = this.add("cooling_time_per_cross_section", ConfigOptionType::CoFloats);
    def.label = "Cooling time per cross-section".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Time in seconds required per mm² of layer_height² for the deposited bead to cool below the glass transition temperature (Tg) so the next layer can be supported safely. Minimum layer time is computed per-layer as: min_time = layer_height² (mm²) × this value (s/mm²). Width-independent by design: changing line_width or nozzle does not affect cooling time, since the dominant heat-conduction path is vertical (through layer height). Variable/adaptive layer heights are supported automatically: each layer is computed with its own height extracted from the G-code.\n\nMaterial-dependent. The coefficient k is derived from heat-conduction physics:\n  k = -ln((T_target - T_amb) / (T_extrusion - T_amb)) × 0.405 / α_eff\nwhere α_eff is the effective thermal diffusivity (mm²/s) and 0.405 ≈ 4/π². α_eff is ~3× lower than nominal α due to natural convection limits and contact with the hot underlying layer.\n\nDefault values empirically measured (T_amb = 25 °C, no heated chamber, T_target ≈ Tg):\n  PLA ~27, PETG ~13, ABS ~7, ASA ~8, HIPS ~8, PP ~22 s/mm².\nReference data points: PLA h=1.5 mm reaches 50 °C in ~60 s; PETG h=1.5 mm reaches 80 °C in ~30 s.\nFor heated chambers, recompute k with chamber temperature as T_amb (the value decreases).\n\nNote: a future refinement may add a width-correction factor for very wide beads (min_time = h² × k × max(1, w/(2h))). Currently disabled — the simple h² model is accurate for typical FDM/pellet geometries where width >= height.".to_string();
    def.sidetext = "s/mm²".to_string();
    def.min = 0.01;
    def.max = 100.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![26.700000762939453])));
    // PelletPrintConfig.inc:301
    def = this.add("use_extruder_rotation_volume", ConfigOptionType::CoBool);
    def.label = "Use extruder rotation volume".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable extruder rotation volume in material settings".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PelletPrintConfig.inc:308
    def = this.add("extruder_rotation_volume", ConfigOptionType::CoFloats);
    def.label = "Extruder rotation volume".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "The volume of material extruded (in mm³) for each full turn of the extruder motor. This parameter is crucial for configuring precise extrusion settings during printing.".to_string();
    def.sidetext = "mm³".to_string();
    def.min = 0.0;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![456.0])));
    // PelletPrintConfig.inc:316
    def = this.add("use_active_pellet_feeding", ConfigOptionType::CoBool);
    def.label = "Use forced pellet feeding".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable this option if your printer has active pellet feeding".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PelletPrintConfig.inc:322
    def = this.add("active_feeder_motor_name", ConfigOptionType::CoStrings);
    def.label = "Active feeder motor name".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Name that identify the feeder motor".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionStrings::from_values(vec!["".to_string()])));
    // PelletPrintConfig.inc:328
    def = this.add("mixing_stepper_rotation_volume", ConfigOptionType::CoFloats);
    def.label = "Mixing stepper rotation volume".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "The value controlling how much material is actively fed into the extruder by the feeding mechanism. Used for fine-tuning the material flow in multi-material or pellet-based printing.".to_string();
    def.sidetext = "mm³".to_string();
    def.min = 0.0;
    def.set_default_value(Box::new(ConfigOptionFloats::from_values(vec![6000.0])));
    // PelletPrintConfig.inc:336
    def = this.add("multi_zone", ConfigOptionType::CoBool);
    def.label = "Multi heating zone".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Enable this option if your printer uses multi heating zone".to_string();
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
    // PelletPrintConfig.inc:342
    def = this.add("multi_zone_number", ConfigOptionType::CoInt);
    def.label = "Zones".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Number of heating zones".to_string();
    def.min = 1.0;
    def.max = 10.0;
    def.mode = ConfigOptionMode::ComAdvanced;
    def.set_default_value(Box::new(ConfigOptionInt::with_value(1)));
    // PelletPrintConfig.inc:350
    def = this.add("multi_zone_1_initial_layer", ConfigOptionType::CoInts);
    def.label = "Initial layer".to_string();
    def.full_label = "Initial layer Zone 1 temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Zone 1 temperature to print initial layer when using this filament".to_string();
    def.sidetext = "°C".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![200])));
    // PelletPrintConfig.inc:350
    def = this.add("multi_zone_1_temperature", ConfigOptionType::CoInts);
    def.label = "Other layers".to_string();
    def.full_label = "Zone 1 temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Zone 1 temperature for layers after the initial one".to_string();
    def.sidetext = "°C".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![200])));
    // PelletPrintConfig.inc:350
    def = this.add("multi_zone_2_initial_layer", ConfigOptionType::CoInts);
    def.label = "Initial layer".to_string();
    def.full_label = "Initial layer Zone 2 temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Zone 2 temperature to print initial layer when using this filament".to_string();
    def.sidetext = "°C".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![200])));
    // PelletPrintConfig.inc:350
    def = this.add("multi_zone_2_temperature", ConfigOptionType::CoInts);
    def.label = "Other layers".to_string();
    def.full_label = "Zone 2 temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Zone 2 temperature for layers after the initial one".to_string();
    def.sidetext = "°C".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![200])));
    // PelletPrintConfig.inc:350
    def = this.add("multi_zone_3_initial_layer", ConfigOptionType::CoInts);
    def.label = "Initial layer".to_string();
    def.full_label = "Initial layer Zone 3 temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Zone 3 temperature to print initial layer when using this filament".to_string();
    def.sidetext = "°C".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![200])));
    // PelletPrintConfig.inc:350
    def = this.add("multi_zone_3_temperature", ConfigOptionType::CoInts);
    def.label = "Other layers".to_string();
    def.full_label = "Zone 3 temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Zone 3 temperature for layers after the initial one".to_string();
    def.sidetext = "°C".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![200])));
    // PelletPrintConfig.inc:350
    def = this.add("multi_zone_4_initial_layer", ConfigOptionType::CoInts);
    def.label = "Initial layer".to_string();
    def.full_label = "Initial layer Zone 4 temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Zone 4 temperature to print initial layer when using this filament".to_string();
    def.sidetext = "°C".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![200])));
    // PelletPrintConfig.inc:350
    def = this.add("multi_zone_4_temperature", ConfigOptionType::CoInts);
    def.label = "Other layers".to_string();
    def.full_label = "Zone 4 temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Zone 4 temperature for layers after the initial one".to_string();
    def.sidetext = "°C".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![200])));
    // PelletPrintConfig.inc:350
    def = this.add("multi_zone_5_initial_layer", ConfigOptionType::CoInts);
    def.label = "Initial layer".to_string();
    def.full_label = "Initial layer Zone 5 temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Zone 5 temperature to print initial layer when using this filament".to_string();
    def.sidetext = "°C".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![200])));
    // PelletPrintConfig.inc:350
    def = this.add("multi_zone_5_temperature", ConfigOptionType::CoInts);
    def.label = "Other layers".to_string();
    def.full_label = "Zone 5 temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Zone 5 temperature for layers after the initial one".to_string();
    def.sidetext = "°C".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![200])));
    // PelletPrintConfig.inc:350
    def = this.add("multi_zone_6_initial_layer", ConfigOptionType::CoInts);
    def.label = "Initial layer".to_string();
    def.full_label = "Initial layer Zone 6 temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Zone 6 temperature to print initial layer when using this filament".to_string();
    def.sidetext = "°C".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![200])));
    // PelletPrintConfig.inc:350
    def = this.add("multi_zone_6_temperature", ConfigOptionType::CoInts);
    def.label = "Other layers".to_string();
    def.full_label = "Zone 6 temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Zone 6 temperature for layers after the initial one".to_string();
    def.sidetext = "°C".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![200])));
    // PelletPrintConfig.inc:350
    def = this.add("multi_zone_7_initial_layer", ConfigOptionType::CoInts);
    def.label = "Initial layer".to_string();
    def.full_label = "Initial layer Zone 7 temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Zone 7 temperature to print initial layer when using this filament".to_string();
    def.sidetext = "°C".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![200])));
    // PelletPrintConfig.inc:350
    def = this.add("multi_zone_7_temperature", ConfigOptionType::CoInts);
    def.label = "Other layers".to_string();
    def.full_label = "Zone 7 temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Zone 7 temperature for layers after the initial one".to_string();
    def.sidetext = "°C".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![200])));
    // PelletPrintConfig.inc:350
    def = this.add("multi_zone_8_initial_layer", ConfigOptionType::CoInts);
    def.label = "Initial layer".to_string();
    def.full_label = "Initial layer Zone 8 temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Zone 8 temperature to print initial layer when using this filament".to_string();
    def.sidetext = "°C".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![200])));
    // PelletPrintConfig.inc:350
    def = this.add("multi_zone_8_temperature", ConfigOptionType::CoInts);
    def.label = "Other layers".to_string();
    def.full_label = "Zone 8 temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Zone 8 temperature for layers after the initial one".to_string();
    def.sidetext = "°C".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![200])));
    // PelletPrintConfig.inc:350
    def = this.add("multi_zone_9_initial_layer", ConfigOptionType::CoInts);
    def.label = "Initial layer".to_string();
    def.full_label = "Initial layer Zone 9 temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Zone 9 temperature to print initial layer when using this filament".to_string();
    def.sidetext = "°C".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![200])));
    // PelletPrintConfig.inc:350
    def = this.add("multi_zone_9_temperature", ConfigOptionType::CoInts);
    def.label = "Other layers".to_string();
    def.full_label = "Zone 9 temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Zone 9 temperature for layers after the initial one".to_string();
    def.sidetext = "°C".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![200])));
    // PelletPrintConfig.inc:350
    def = this.add("multi_zone_10_initial_layer", ConfigOptionType::CoInts);
    def.label = "Initial layer".to_string();
    def.full_label = "Initial layer Zone 10 temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Zone 10 temperature to print initial layer when using this filament".to_string();
    def.sidetext = "°C".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![200])));
    // PelletPrintConfig.inc:350
    def = this.add("multi_zone_10_temperature", ConfigOptionType::CoInts);
    def.label = "Other layers".to_string();
    def.full_label = "Zone 10 temperature".to_string();
    def.printer_technology = PrinterTechnology::PtFFF;
    def.tooltip = "Zone 10 temperature for layers after the initial one".to_string();
    def.sidetext = "°C".to_string();
    def.min = 0.0;
    def.max = 1500.0;
    def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![200])));
}

/// `m_extruder_option_keys`
pub const EXTRUDER_OPTION_KEYS: [&str; 32] = [
    "default_filament_profile", "default_nozzle_volume_type", "deretraction_speed", "extruder_colour",
    "extruder_offset", "extruder_printable_height", "extruder_type", "long_retractions_when_cut",
    "max_layer_height", "min_layer_height", "nozzle_diameter", "nozzle_flush_dataset", "nozzle_type",
    "nozzle_volume", "retract_after_wipe", "retract_before_wipe", "retract_length_toolchange", "retract_lift_above",
    "retract_lift_below", "retract_lift_enforce", "retract_restart_extra", "retract_restart_extra_toolchange",
    "retract_when_changing_layer", "retraction_distances_when_cut", "retraction_length",
    "retraction_minimum_travel", "retraction_speed", "travel_slope", "wipe", "wipe_distance", "z_hop",
    "z_hop_types",
];

/// `m_extruder_retract_keys`
pub const EXTRUDER_RETRACT_KEYS: [&str; 20] = [
    "deretraction_speed", "long_retractions_when_cut", "retract_after_wipe", "retract_before_wipe",
    "retract_length_toolchange", "retract_lift_above", "retract_lift_below", "retract_lift_enforce",
    "retract_restart_extra", "retract_restart_extra_toolchange", "retract_when_changing_layer",
    "retraction_distances_when_cut", "retraction_length", "retraction_minimum_travel", "retraction_speed",
    "travel_slope", "wipe", "wipe_distance", "z_hop", "z_hop_types",
];

/// `m_filament_option_keys`
pub const FILAMENT_OPTION_KEYS: [&str; 0] = [
   
];

/// `m_filament_retract_keys`
pub const FILAMENT_RETRACT_KEYS: [&str; 0] = [
   
];
