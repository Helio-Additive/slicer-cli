//! PrintRegion.cpp.

use crate::config_access::ConfigAccess;
use crate::flow::new_from_config_width;
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::libslic3r::EPSILON;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_config::{PrintConfig, PrintObjectConfig};
use libslic3r::region_config::PrintRegionConfig;

/// PrintRegion.cpp:10-13 `bool internal_solid_infill_uses_sparse_filament(const PrintRegionConfig &config, FlowRole role)`
fn internal_solid_infill_uses_sparse_filament(config: &DynamicPrintConfig, role: FlowRole) -> bool {
    role == FlowRole::SolidInfill && (config.float("sparse_infill_density") - 100.).abs() < EPSILON
}

/// PrintRegion.cpp:18-32 `unsigned int PrintRegion::extruder(FlowRole role) const`: 1-based extruder identifier for this
/// region and role. `m_config` is the region's `PrintRegionConfig`.
pub fn extruder(m_config: &DynamicPrintConfig, role: FlowRole) -> Result<u32, String> {
    let extruder = if role == FlowRole::Perimeter || role == FlowRole::ExternalPerimeter {
        m_config.int("wall_filament")
    } else if role == FlowRole::Infill {
        m_config.int("sparse_infill_filament")
    } else if role == FlowRole::SolidInfill {
        if internal_solid_infill_uses_sparse_filament(m_config, role) {
            m_config.int("sparse_infill_filament")
        } else {
            m_config.int("solid_infill_filament")
        }
    } else if role == FlowRole::TopSolidInfill {
        m_config.int("solid_infill_filament")
    } else {
        return Err("Unknown role".to_string());
    };
    Ok(extruder as u32)
}

/// PrintRegion.cpp:34-67 `Flow PrintRegion::flow(const PrintObject &object, FlowRole role, double layer_height, bool
/// first_layer) const`.
pub fn flow(
    print_config: &PrintConfig,
    object_config: &PrintObjectConfig,
    region_config: &PrintRegionConfig,
    role: FlowRole,
    layer_height: f64,
    first_layer: bool,
) -> Result<Flow, String> {
    flow_of(print_config.engine_options.get(), object_config.engine_options.get(), region_config.engine_options.get(), role, layer_height, first_layer)
}

/// [`flow`] over the configurations themselves, `m_config` the region's.
pub fn flow_of(
    print_config: &DynamicPrintConfig,
    object_config: &DynamicPrintConfig,
    m_config: &DynamicPrintConfig,
    role: FlowRole,
    layer_height: f64,
    first_layer: bool,
) -> Result<Flow, String> {
    flow_with_extruder(print_config, object_config, m_config, role, layer_height, first_layer, extruder(m_config, role)?)
}

/// [`flow_of`] with a filament of its own. LayerRegion.cpp:114-139 `LayerRegion::flow(role, layer_height,
/// use_initial_layer_width)` is the same text as `PrintRegion::flow` with the filament of `LayerRegion::extruder(role)`.
pub fn flow_with_extruder(
    print_config: &DynamicPrintConfig,
    object_config: &DynamicPrintConfig,
    m_config: &DynamicPrintConfig,
    role: FlowRole,
    layer_height: f64,
    first_layer: bool,
    extruder: u32,
) -> Result<Flow, String> {
    // Get extrusion width from configuration.
    // (might be an absolute value, or a percent value, or zero for auto)
    let mut config_width = if first_layer && print_config.float_or_percent("initial_layer_line_width").value > 0. {
        print_config.float_or_percent("initial_layer_line_width")
    } else if role == FlowRole::ExternalPerimeter {
        m_config.float_or_percent("outer_wall_line_width")
    } else if role == FlowRole::Perimeter {
        m_config.float_or_percent("inner_wall_line_width")
    } else if role == FlowRole::Infill {
        m_config.float_or_percent("sparse_infill_line_width")
    } else if role == FlowRole::SolidInfill {
        m_config.float_or_percent("internal_solid_infill_line_width")
    } else if role == FlowRole::TopSolidInfill {
        m_config.float_or_percent("top_surface_line_width")
    } else {
        return Err("Unknown role".to_string());
    };

    if config_width.value == 0. {
        config_width = object_config.float_or_percent("line_width");
    }

    // Get the configured nozzle_diameter for the extruder associated to the flow role requested.
    // Here this->extruder(role) - 1 may underflow to MAX_INT, but then the get_at() will follback to zero'th element, so everything is all right.
    let nozzle_diameter = print_config.float_at("nozzle_diameter", extruder.wrapping_sub(1) as usize) as f32;
    new_from_config_width(role, config_width, nozzle_diameter, layer_height as f32).map_err(|e| format!("{e:?}"))
}

/// PrintRegion.cpp:69-74 `coordf_t PrintRegion::nozzle_dmr_avg(const PrintConfig &print_config) const`
pub fn nozzle_dmr_avg(print_config: &DynamicPrintConfig, m_config: &DynamicPrintConfig) -> f64 {
    let nozzle = |filament: &str| print_config.float_at("nozzle_diameter", (m_config.int(filament) - 1) as u32 as usize);
    (nozzle("wall_filament") + nozzle("sparse_infill_filament") + nozzle("solid_infill_filament")) / 3.
}

/// PrintRegion.cpp:76-79 `coordf_t PrintRegion::bridging_height_avg(const PrintConfig &print_config) const`
pub fn bridging_height_avg(print_config: &DynamicPrintConfig, m_config: &DynamicPrintConfig) -> f64 {
    nozzle_dmr_avg(print_config, m_config) * m_config.float("bridge_flow").sqrt()
}

/// PrintRegion.cpp:81-97 `void PrintRegion::collect_object_printing_extruders(const PrintConfig &print_config, const
/// PrintRegionConfig &region_config, const bool has_brim, std::vector<unsigned int> &object_extruders)`
pub fn collect_object_printing_extruders(print_config: &DynamicPrintConfig, region_config: &DynamicPrintConfig, has_brim: bool, object_extruders: &mut Vec<u32>) {
    // These checks reflect the same logic used in the GUI for enabling/disabling extruder selection fields.
    // BBS
    let num_extruders = print_config.floats("filament_diameter").len() as i32;
    let mut emplace_extruder = |extruder_id: i32| {
        let i = (extruder_id - 1).max(0);
        object_extruders.push(if i >= num_extruders { 0 } else { i as u32 });
    };
    if region_config.int("wall_loops") > 0 || has_brim {
        emplace_extruder(region_config.int("wall_filament"));
    }
    if region_config.float("sparse_infill_density") > 0. {
        emplace_extruder(region_config.int("sparse_infill_filament"));
    }
    if region_config.int("top_shell_layers") > 0 || region_config.int("bottom_shell_layers") > 0 {
        emplace_extruder(region_config.int("solid_infill_filament"));
    }
}
