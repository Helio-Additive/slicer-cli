//! The fields of the shared configuration structs that Snapmaker Orca's options do not fill by name alone.

use libslic3r::config::{ConfigBase, ConfigOptionFloatOrPercent, ConfigOptionResolver, ConfigOptionResolverTyped};
use libslic3r::print_config::config_def::DynamicPrintConfig;

/// The line widths, `coFloatOrPercent` here and millimetres in the structs.
///
/// FIDELITY-NOTE: the C++ takes a percentage of the nozzle the filament at hand prints with
/// (`get_abs_value(nozzle_diameter)`), and these are of the first nozzle. The two are the same on a printer whose
/// nozzles have one diameter. A function ported for this engine reads the option itself.
const LINE_WIDTHS: [&str; 10] = [
    "line_width",
    "outer_wall_line_width",
    "inner_wall_line_width",
    "sparse_infill_line_width",
    "internal_solid_infill_line_width",
    "top_surface_line_width",
    "support_line_width",
    "initial_layer_line_width",
    "skin_infill_line_width",
    "skeleton_infill_line_width",
];

pub fn shared_settings(config: &DynamicPrintConfig) -> Vec<(&'static str, String)> {
    let mut settings = Vec::new();
    let nozzle_diameter = config.opt_float_at("nozzle_diameter", 0);
    for key in LINE_WIDTHS {
        if let Some(width) = config.option_typed::<ConfigOptionFloatOrPercent>(key) {
            settings.push((key, width.get_abs_value(*nozzle_diameter).to_string()));
        }
    }
    settings
}
