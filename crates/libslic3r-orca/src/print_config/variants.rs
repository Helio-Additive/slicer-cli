//! PrintConfig.cpp: which settings hold one value per nozzle variant.

use std::collections::BTreeSet;
use std::sync::LazyLock;

/// PrintConfig.cpp:10105-10153 `std::set<std::string> print_options_with_variant`: of a process.
pub static PRINT_OPTIONS_WITH_VARIANT: LazyLock<BTreeSet<&'static str>> = LazyLock::new(|| {
    BTreeSet::from([
        "bridge_acceleration", "bridge_speed", "default_acceleration", "default_jerk", "default_junction_deviation", "enable_overhang_speed",
        "gap_infill_speed", "infill_jerk", "initial_layer_acceleration", "initial_layer_infill_speed", "initial_layer_jerk", "initial_layer_speed",
        "initial_layer_travel_acceleration", "initial_layer_travel_jerk", "initial_layer_travel_speed", "inner_wall_acceleration", "inner_wall_jerk",
        "inner_wall_speed", "internal_bridge_speed", "internal_solid_infill_acceleration", "internal_solid_infill_speed", "outer_wall_acceleration",
        "outer_wall_jerk", "outer_wall_speed", "overhang_1_4_speed", "overhang_2_4_speed", "overhang_3_4_speed", "overhang_4_4_speed",
        "print_extruder_id", "print_extruder_variant", "slowdown_for_curled_perimeters", "small_perimeter_speed", "small_perimeter_threshold",
        "small_support_perimeter_speed", "small_support_perimeter_threshold", "sparse_infill_acceleration", "sparse_infill_speed",
        "support_interface_speed", "support_speed", "top_solid_infill_flow_ratio", "top_surface_acceleration", "top_surface_jerk",
        "top_surface_speed", "travel_acceleration", "travel_jerk", "travel_speed", "travel_speed_z",
    ])
});

/// PrintConfig.cpp:10155-10226 `std::set<std::string> filament_options_with_variant`: of a filament.
pub static FILAMENT_OPTIONS_WITH_VARIANT: LazyLock<BTreeSet<&'static str>> = LazyLock::new(|| {
    BTreeSet::from([
        "activate_air_filtration", "activate_air_filtration_during_print", "activate_air_filtration_on_completion", "adaptive_pressure_advance",
        "adaptive_pressure_advance_bridges", "adaptive_pressure_advance_model", "adaptive_pressure_advance_overhangs", "additional_cooling_fan_speed",
        "complete_print_exhaust_fan_speed", "during_print_exhaust_fan_speed", "enable_pressure_advance", "fan_max_speed", "fan_min_speed",
        "filament_adaptive_volumetric_speed", "filament_cooling_before_tower", "filament_deretraction_speed", "filament_extruder_variant",
        "filament_flow_ratio", "filament_flush_temp", "filament_flush_volumetric_speed", "filament_ironing_flow", "filament_ironing_inset",
        "filament_ironing_spacing", "filament_ironing_speed", "filament_long_retractions_when_cut", "filament_max_volumetric_speed",
        "filament_minimal_purge_on_wipe_tower", "filament_multitool_ramming", "filament_multitool_ramming_flow", "filament_multitool_ramming_volume",
        "filament_pre_cooling_temperature", "filament_pre_cooling_temperature_nc", "filament_preheat_temperature_delta",
        "filament_ramming_travel_time", "filament_ramming_travel_time_nc", "filament_ramming_volumetric_speed",
        "filament_ramming_volumetric_speed_nc", "filament_retract_after_wipe", "filament_retract_before_wipe", "filament_retract_length_nc",
        "filament_retract_length_toolchange", "filament_retract_lift_above", "filament_retract_lift_below", "filament_retract_lift_enforce",
        "filament_retract_restart_extra", "filament_retract_restart_extra_toolchange", "filament_retract_when_changing_layer",
        "filament_retraction_distances_when_cut", "filament_retraction_length", "filament_retraction_minimum_travel", "filament_retraction_speed",
        "filament_wipe", "filament_wipe_distance", "filament_z_hop", "filament_z_hop_types", "long_retractions_when_ec", "nozzle_temperature",
        "nozzle_temperature_initial_layer", "nozzle_temperature_range_high", "nozzle_temperature_range_low", "pressure_advance",
        "retraction_distances_when_ec", "volumetric_speed_coefficients",
    ])
});

/// PrintConfig.cpp:10241-10272 `std::set<std::string> printer_options_with_variant_1`: of a printer.
pub static PRINTER_OPTIONS_WITH_VARIANT_1: LazyLock<BTreeSet<&'static str>> = LazyLock::new(|| {
    BTreeSet::from([
        "deretraction_speed", "hotend_cooling_rate", "hotend_heating_rate", "long_retractions_when_cut", "nozzle_flush_dataset", "nozzle_type",
        "nozzle_volume", "printer_extruder_id", "printer_extruder_variant", "retract_after_wipe", "retract_before_wipe", "retract_length_toolchange",
        "retract_lift_above", "retract_lift_below", "retract_lift_enforce", "retract_restart_extra", "retract_restart_extra_toolchange",
        "retract_when_changing_layer", "retraction_distances_when_cut", "retraction_length", "retraction_minimum_travel", "retraction_speed",
        "travel_slope", "wipe", "wipe_distance", "z_hop", "z_hop_types",
    ])
});

/// PrintConfig.cpp:10275-10292 `std::set<std::string> printer_options_with_variant_2`: of a printer, two values (normal and silent mode) per variant.
pub static PRINTER_OPTIONS_WITH_VARIANT_2: LazyLock<BTreeSet<&'static str>> = LazyLock::new(|| {
    BTreeSet::from([
        "machine_max_acceleration_e", "machine_max_acceleration_extruding", "machine_max_acceleration_retracting", "machine_max_acceleration_travel",
        "machine_max_acceleration_x", "machine_max_acceleration_y", "machine_max_acceleration_z", "machine_max_jerk_e", "machine_max_jerk_x",
        "machine_max_jerk_y", "machine_max_jerk_z", "machine_max_junction_deviation", "machine_max_speed_e", "machine_max_speed_x",
        "machine_max_speed_y", "machine_max_speed_z",
    ])
});

/// PrintConfig.cpp:10296-10305 `std::set<std::string> filament_dev_options`.
pub static FILAMENT_DEV_OPTIONS: LazyLock<BTreeSet<&'static str>> = LazyLock::new(|| {
    BTreeSet::from([
        "filament_dev_ams_drying_ams_limitations", "filament_dev_ams_drying_heat_distortion_temperature", "filament_dev_ams_drying_temperature",
        "filament_dev_ams_drying_time", "filament_dev_chamber_drying_bed_temperature", "filament_dev_chamber_drying_time",
        "filament_dev_drying_cooling_temperature", "filament_dev_drying_softening_temperature",
    ])
});
