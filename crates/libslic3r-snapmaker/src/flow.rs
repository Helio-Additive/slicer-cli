//! Flow.cpp: a line width may be a percentage of the nozzle.

use crate::config_access::ConfigAccess;
use libslic3r::config::ConfigOptionFloatOrPercent;
use libslic3r::flow::{Flow, FlowError, FlowResult, FlowRole};
use libslic3r::print::faithful as pf;
use libslic3r::print_config::config_def::DynamicPrintConfig;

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

/// `nozzle_diameter.get_at(filament - 1)`. With filament 0 (which means to not trigger tool change, but use the current
/// extruder instead) `get_at()` returns the 0th component.
fn nozzle_diameter_of(print_config: &DynamicPrintConfig, filament: i32) -> f32 {
    print_config.float_at("nozzle_diameter", (filament as i64 - 1) as usize) as f32
}

/// `(config.support_line_width.value > 0) ? config.support_line_width : config.line_width`
fn support_line_width(config: &DynamicPrintConfig) -> &ConfigOptionFloatOrPercent {
    let width = config.float_or_percent("support_line_width");
    if width.value > 0. {
        width
    } else {
        config.float_or_percent("line_width")
    }
}

/// Flow.cpp:214-223 `Flow support_material_flow(const PrintObject *object, float layer_height)`
pub fn support_material_flow(object: &pf::PrintObject, print: &pf::Print, layer_height: f32) -> FlowResult<Flow> {
    let config = object.config();
    new_from_config_width(
        FlowRole::SupportMaterial,
        // The width parameter accepted by new_from_config_width is of type ConfigOptionFloatOrPercent, the Flow class takes care of the percent to value substitution.
        support_line_width(config),
        nozzle_diameter_of(print.config(), config.int("support_filament")),
        if layer_height > 0. { layer_height } else { config.float("layer_height") as f32 },
    )
}

/// Flow.cpp:225-230 `Flow support_transition_flow(const PrintObject* object)`
pub fn support_transition_flow(object: &pf::PrintObject, print: &pf::Print) -> Flow {
    //BBS: support transition of tree support is bridge flow
    let dmr = nozzle_diameter_of(print.config(), object.config().int("support_filament")) as f64;
    Flow::bridging_flow(dmr, dmr)
}

/// Flow.cpp:232-242 `Flow support_material_1st_layer_flow(const PrintObject *object, float layer_height)`
pub fn support_material_1st_layer_flow(object: &pf::PrintObject, print: &pf::Print, layer_height: f32) -> FlowResult<Flow> {
    let print_config = print.config();
    let config = object.config();
    let initial = print_config.float_or_percent("initial_layer_line_width");
    let width = if initial.value > 0. { initial } else { config.float_or_percent("support_line_width") };
    new_from_config_width(
        FlowRole::SupportMaterial,
        // The width parameter accepted by new_from_config_width is of type ConfigOptionFloatOrPercent, the Flow class takes care of the percent to value substitution.
        if width.value > 0. { width } else { config.float_or_percent("line_width") },
        nozzle_diameter_of(print_config, config.int("support_filament")),
        if layer_height > 0. { layer_height } else { print_config.float("initial_layer_print_height") as f32 },
    )
}

/// Flow.cpp:244-254 `Flow support_material_interface_flow(const PrintObject *object, float layer_height)`
pub fn support_material_interface_flow(object: &pf::PrintObject, print: &pf::Print, layer_height: f32) -> FlowResult<Flow> {
    let config = object.config();
    new_from_config_width(
        FlowRole::SupportMaterialInterface,
        // The width parameter accepted by new_from_config_width is of type ConfigOptionFloatOrPercent, the Flow class takes care of the percent to value substitution.
        support_line_width(config),
        nozzle_diameter_of(print.config(), config.int("support_interface_filament")),
        if layer_height > 0. { layer_height } else { config.float("layer_height") as f32 },
    )
}
