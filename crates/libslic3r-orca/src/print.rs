//! OrcaSlicer's `Print.cpp`.

pub mod applied;

use crate::flow::new_from_config_width;
use crate::print_config::{is_bbl_printer, nozzle_diameter_for_filament};
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r_snapmaker::config_access::ConfigAccess;

/// Print.cpp:3123-3143 `Flow Print::skirt_flow() const`, with the configuration of the first object.
pub fn skirt_flow(m_config: &DynamicPrintConfig, object_config: Option<&DynamicPrintConfig>) -> Result<Flow, String> {
    // Orca: fall back to m_config if no objects are present
    let mut width = m_config.float_or_percent("initial_layer_line_width");
    if width.value <= 0. {
        if let Some(object_config) = object_config {
            width = object_config.float_or_percent("line_width");
        }
    }
    // We currently use a random object's support material extruder.
    // ORCA: resolve the actual nozzle the support filament is printed with (dual-nozzle printers).
    let support_filament = object_config.map_or(0, |config| config.int("support_filament"));
    let nozzle_diameter = nozzle_diameter_for_filament(m_config, support_filament, is_bbl_printer(m_config)) as f32;
    new_from_config_width(FlowRole::Perimeter, width, nozzle_diameter, skirt_first_layer_height(m_config) as f32).map_err(|e| format!("{e:?}"))
}

/// Print.cpp:3102-3121 `Flow Print::brim_flow() const`, with the configuration of the first region and the first object.
pub fn brim_flow(m_config: &DynamicPrintConfig, region_config: &DynamicPrintConfig, object_config: &DynamicPrintConfig) -> Result<Flow, String> {
    let mut width = m_config.float_or_percent("initial_layer_line_width");
    if width.value <= 0. {
        width = region_config.float_or_percent("inner_wall_line_width");
    }
    if width.value <= 0. {
        width = object_config.float_or_percent("line_width");
    }
    // We currently use a random region's perimeter extruder.
    let nozzle_diameter = nozzle_diameter_for_filament(m_config, region_config.int("outer_wall_filament_id"), is_bbl_printer(m_config)) as f32;
    new_from_config_width(FlowRole::Perimeter, width, nozzle_diameter, skirt_first_layer_height(m_config) as f32).map_err(|e| format!("{e:?}"))
}

/// Print.cpp:3097-3100 `double Print::skirt_first_layer_height() const`
fn skirt_first_layer_height(m_config: &DynamicPrintConfig) -> f64 {
    m_config.float("initial_layer_print_height")
}

/// Print.cpp:5065-5072 `size_t Print::get_extruder_id(unsigned int filament_id) const`
pub fn get_extruder_id(m_config: &DynamicPrintConfig, filament_id: u32) -> usize {
    m_config.ints("filament_map").get(filament_id as usize).map_or(0, |extruder| (extruder - 1) as usize)
}
