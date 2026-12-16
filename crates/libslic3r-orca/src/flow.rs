//! OrcaSlicer's Flow.cpp: the nozzle of a filament goes through `nozzle_diameter_for_filament`.

use crate::print_config::{is_bbl_printer, nozzle_diameter_for_filament};
use libslic3r::config::ConfigOptionFloatOrPercent;
use libslic3r::flow::{Flow, FlowResult, FlowRole};
use libslic3r::print::faithful as pf;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r_snapmaker::config_access::ConfigAccess;
pub use libslic3r_snapmaker::flow::new_from_config_width;

/// `(config.support_line_width.value > 0) ? config.support_line_width : config.line_width`
fn support_line_width(config: &DynamicPrintConfig) -> &ConfigOptionFloatOrPercent {
    let width = config.float_or_percent("support_line_width");
    if width.value > 0. {
        width
    } else {
        config.float_or_percent("line_width")
    }
}

/// `float(nozzle_diameter_for_filament(print_config, filament, is_BBL_printer()))`
fn nozzle_diameter_of(print_config: &DynamicPrintConfig, filament: i32) -> f32 {
    nozzle_diameter_for_filament(print_config, filament, is_bbl_printer(print_config)) as f32
}

/// Flow.cpp:239-248 `Flow support_material_flow(const PrintObject *object, float layer_height)`
pub fn support_material_flow(object: &pf::PrintObject, print: &pf::Print, layer_height: f32) -> FlowResult<Flow> {
    let config = object.config();
    new_from_config_width(
        FlowRole::SupportMaterial,
        // The width parameter accepted by new_from_config_width is of type ConfigOptionFloatOrPercent, the Flow class takes care of the percent to value substitution.
        support_line_width(config),
        // if object->config().support_filament == 0 (which means to not trigger tool change, but use the current extruder instead), get_at will return the 0th component.
        nozzle_diameter_of(print.config(), config.int("support_filament")),
        if layer_height > 0. { layer_height } else { config.float("layer_height") as f32 },
    )
}

/// Flow.cpp:250-255 `Flow support_transition_flow(const PrintObject* object)`
pub fn support_transition_flow(object: &pf::PrintObject, print: &pf::Print) -> Flow {
    //BBS: support transition of tree support is bridge flow
    let dmr = nozzle_diameter_of(print.config(), object.config().int("support_filament")) as f64;
    Flow::bridging_flow(dmr, dmr)
}

/// Flow.cpp:257-267 `Flow support_material_1st_layer_flow(const PrintObject *object, float layer_height)`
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

/// Flow.cpp:269-278 `Flow support_material_interface_flow(const PrintObject *object, float layer_height)`
pub fn support_material_interface_flow(object: &pf::PrintObject, print: &pf::Print, layer_height: f32) -> FlowResult<Flow> {
    let config = object.config();
    new_from_config_width(
        FlowRole::SupportMaterialInterface,
        // The width parameter accepted by new_from_config_width is of type ConfigOptionFloatOrPercent, the Flow class takes care of the percent to value substitution.
        support_line_width(config),
        // if object->config().support_interface_filament == 0 (which means to not trigger tool change, but use the current extruder instead), get_at will return the 0th component.
        nozzle_diameter_of(print.config(), config.int("support_interface_filament")),
        if layer_height > 0. { layer_height } else { config.float("layer_height") as f32 },
    )
}
