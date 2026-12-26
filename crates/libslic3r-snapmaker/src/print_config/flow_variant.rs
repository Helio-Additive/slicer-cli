//! PrintConfig.cpp:7486-7723 "Snapmaker: flow-variant support": which value of a vector option belongs to a filament.

use crate::config_access::ConfigAccess;
use libslic3r::config::{ConfigOption, ConfigOptionResolver, ConfigOptionType, FloatOrPercent};
use libslic3r::print_config::config_def::DynamicPrintConfig;

/// PrintConfig.hpp:379-383
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ConfigFlowDomain {
    /// `filament_flow_support`
    Filament,
    /// `process_flow_support`
    Process,
    /// `printer_flow_support`
    Printer,
}

/// PrintConfig.hpp:385-386
pub const FLOW_MODE_STANDARD: &str = "standard";
pub const FLOW_MODE_HIGH_FLOW: &str = "high_flow";

/// PrintConfig.hpp:388-391 `enum FilamentVolumeType`
pub const FVT_STANDARD: i32 = 0;
pub const FVT_HIGH_FLOW: i32 = 1;

/// PrintConfig.cpp:7488-7495 `strings_option`
fn strings_option<'a>(config: &'a DynamicPrintConfig, key: &str) -> Option<&'a [String]> {
    option_values::<String>(config, key, ConfigOptionType::CoStrings)
}

/// PrintConfig.cpp:7497-7504 `ints_option`
fn ints_option<'a>(config: &'a DynamicPrintConfig, key: &str) -> Option<&'a [i32]> {
    option_values::<i32>(config, key, ConfigOptionType::CoInts)
}

/// PrintConfig.cpp:7506-7513 `enums_option`
fn enums_option<'a>(config: &'a DynamicPrintConfig, key: &str) -> Option<&'a [i32]> {
    option_values::<i32>(config, key, ConfigOptionType::CoEnums)
}

fn option_values<'a, T: 'static>(config: &'a DynamicPrintConfig, key: &str, ty: ConfigOptionType) -> Option<&'a [T]> {
    let opt: &dyn ConfigOption = config.option(key)?;
    if opt.r#type() != ty {
        return None;
    }
    opt.vector_values_any()?.downcast_ref::<Vec<T>>().map(Vec::as_slice)
}

/// PrintConfig.cpp:7515-7521 `const char* to_string(FilamentVolumeType type)`: a value without a name is the standard.
pub fn filament_volume_type_to_string(ty: i32) -> &'static str {
    match ty {
        FVT_HIGH_FLOW => FLOW_MODE_HIGH_FLOW,
        _ => FLOW_MODE_STANDARD,
    }
}

/// PrintConfig.cpp:7523-7528 `FilamentVolumeType filament_volume_type_from_string(const std::string &str)`
pub fn filament_volume_type_from_string(str: &str) -> i32 {
    if str == FLOW_MODE_HIGH_FLOW {
        FVT_HIGH_FLOW
    } else {
        FVT_STANDARD
    }
}

/// PrintConfig.cpp:7530-7537 `size_t flow_variant_index(flow_support, mode)`
pub fn flow_variant_index(flow_support: &[String], mode: &str) -> usize {
    if mode.is_empty() {
        return 0;
    }
    flow_support.iter().position(|s| s == mode).unwrap_or(0)
}

/// PrintConfig.cpp:7539-7549
pub fn flow_support_key(domain: ConfigFlowDomain) -> &'static str {
    match domain {
        ConfigFlowDomain::Filament => "filament_flow_support",
        ConfigFlowDomain::Process => "process_flow_support",
        ConfigFlowDomain::Printer => "printer_flow_support",
    }
}

/// PrintConfig.cpp:7551-7575 `filament_flow_variant_options()`
pub const FILAMENT_FLOW_VARIANT_OPTIONS: [&str; 19] = [
    "filament_flow_ratio",
    "enable_pressure_advance",
    "pressure_advance",
    "nozzle_temperature_initial_layer",
    "nozzle_temperature",
    "filament_max_volumetric_speed",
    "fan_min_speed",
    "fan_max_speed",
    "additional_cooling_fan_speed",
    "filament_retraction_length",
    "filament_retraction_speed",
    "filament_deretraction_speed",
    "filament_z_hop_types",
    "filament_wipe_distance",
    "filament_retract_length_toolchange",
    "filament_multitool_ramming",
    "filament_multitool_ramming_volume",
    "filament_multitool_ramming_flow",
    "filament_minimal_purge_on_wipe_tower",
];

/// PrintConfig.cpp:7577-7581
pub fn is_filament_flow_variant_option(key: &str) -> bool {
    FILAMENT_FLOW_VARIANT_OPTIONS.contains(&key)
}

/// PrintConfig.cpp:7583-7645 `process_flow_variant_options()`
pub const PROCESS_FLOW_VARIANT_OPTIONS: [&str; 48] = [
    // speed (region / object / gcode / print)
    "outer_wall_speed",
    "inner_wall_speed",
    "sparse_infill_speed",
    "internal_solid_infill_speed",
    "top_surface_speed",
    "gap_infill_speed",
    "bridge_speed",
    "internal_bridge_speed",
    "ironing_speed",
    "small_perimeter_speed",
    "small_perimeter_threshold",
    "support_speed",
    "support_interface_speed",
    "initial_layer_speed",
    "initial_layer_infill_speed",
    "initial_layer_travel_speed",
    "travel_speed",
    "slow_down_layers",
    "overhang_1_4_speed",
    "overhang_2_4_speed",
    "overhang_3_4_speed",
    "overhang_4_4_speed",
    "overhang_totally_speed",
    "enable_overhang_speed",
    "slowdown_for_curled_perimeters",
    // acceleration
    "default_acceleration",
    "outer_wall_acceleration",
    "inner_wall_acceleration",
    "top_surface_acceleration",
    "initial_layer_acceleration",
    "bridge_acceleration",
    "travel_acceleration",
    "travel_short_distance_acceleration",
    "sparse_infill_acceleration",
    "internal_solid_infill_acceleration",
    "accel_to_decel_enable",
    "accel_to_decel_factor",
    // jerk / junction deviation
    "default_jerk",
    "outer_wall_jerk",
    "inner_wall_jerk",
    "infill_jerk",
    "top_surface_jerk",
    "initial_layer_jerk",
    "travel_jerk",
    "default_junction_deviation",
    // volumetric flow shaping (pressure equalizer)
    "max_volumetric_extrusion_rate_slope",
    "max_volumetric_extrusion_rate_slope_segment_length",
    "extrusion_rate_smoothing_external_perimeter_only",
];

/// PrintConfig.cpp:7647-7651
pub fn is_process_flow_variant_option(key: &str) -> bool {
    PROCESS_FLOW_VARIANT_OPTIONS.contains(&key)
}

/// PrintConfig.cpp:7665-7719 `size_t get_config_idx(const ConfigBase &config, ConfigFlowDomain domain, unsigned int filament_id)`
pub fn get_config_idx(config: &DynamicPrintConfig, domain: ConfigFlowDomain, filament_id: u32) -> usize {
    let filament_id = filament_id as usize;
    let volume_types = enums_option(config, "filament_volume_type").filter(|v| !v.is_empty());
    let flow_support = strings_option(config, flow_support_key(domain));
    let volume_type_of = |volume_types: &[i32]| volume_types.get(filament_id).copied().unwrap_or(FVT_STANDARD);

    match domain {
        ConfigFlowDomain::Process | ConfigFlowDomain::Printer => {
            let (Some(volume_types), Some(flow_support)) = (volume_types, flow_support) else { return 0 };
            flow_variant_index(flow_support, filament_volume_type_to_string(volume_type_of(volume_types)))
        }
        ConfigFlowDomain::Filament => {
            let Some(step_sizes) = ints_option(config, "filament_flow_step_size").filter(|v| !v.is_empty()) else { return filament_id };
            let step_size_of = |filament_idx: usize| step_sizes.get(filament_idx).map_or(1, |&size| size.max(1) as usize);

            let segment_start: usize = (0..filament_id).map(step_size_of).sum();
            let (Some(volume_types), Some(declarations)) = (volume_types, flow_support) else { return segment_start };

            let flow_type = filament_volume_type_to_string(volume_type_of(volume_types));
            let segment_size = step_size_of(filament_id);
            for pos in 0..segment_size {
                if segment_start + pos >= declarations.len() {
                    break;
                }
                if declarations[segment_start + pos] == flow_type {
                    return segment_start + pos;
                }
            }
            // The flow type is not declared by this filament -> its standard (first) value.
            segment_start
        }
    }
}

/// PrintConfig.hpp:420-425 `get_value_at(config, opt, domain, filament_id)`, one method for each class of `opt`.
pub trait FlowValue: ConfigAccess {
    fn config_idx(&self, domain: ConfigFlowDomain, filament_id: u32) -> usize;

    fn flow_float(&self, key: &str, domain: ConfigFlowDomain, filament_id: u32) -> f64 {
        self.float_at(key, self.config_idx(domain, filament_id))
    }

    fn flow_int(&self, key: &str, domain: ConfigFlowDomain, filament_id: u32) -> i32 {
        self.int_at(key, self.config_idx(domain, filament_id))
    }

    fn flow_bool(&self, key: &str, domain: ConfigFlowDomain, filament_id: u32) -> bool {
        self.bool_at(key, self.config_idx(domain, filament_id))
    }

    fn flow_float_or_percent(&self, key: &str, domain: ConfigFlowDomain, filament_id: u32) -> FloatOrPercent {
        self.float_or_percent_at(key, self.config_idx(domain, filament_id))
    }
}

impl FlowValue for DynamicPrintConfig {
    fn config_idx(&self, domain: ConfigFlowDomain, filament_id: u32) -> usize {
        get_config_idx(self, domain, filament_id)
    }
}
