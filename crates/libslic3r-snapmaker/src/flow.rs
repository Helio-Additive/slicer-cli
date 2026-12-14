//! Flow.cpp: a line width may be a percentage of the nozzle.

use libslic3r::config::ConfigOptionFloatOrPercent;
use libslic3r::flow::{Flow, FlowError, FlowResult, FlowRole};

/// Flow.cpp:112-128 `Flow Flow::new_from_config_width(FlowRole role, const ConfigOptionFloatOrPercent &width, float
/// nozzle_diameter, float height)`
pub fn new_from_config_width(role: FlowRole, width: &ConfigOptionFloatOrPercent, nozzle_diameter: f32, height: f32) -> FlowResult<Flow> {
    if height <= 0. {
        return Err(FlowError::InvalidArgument("Invalid flow height supplied to new_from_config_width()".to_string()));
    }
    let w: f32 = if !width.percent && width.value <= 0. {
        // If user left option to 0, calculate a sane default width.
        Flow::auto_extrusion_width(role, nozzle_diameter as f64) as f32
    } else {
        // If user set a manual value, use it.
        width.get_abs_value(nozzle_diameter as f64) as f32
    };
    Flow::new(w as f64, height as f64, nozzle_diameter as f64)
}
