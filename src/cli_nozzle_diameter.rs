//! cli_nozzle_diameter.cpp: the nozzle diameter of each filament (Bambu Studio's mixed nozzle diameters), from the names of
//! presets and the lists of the settings.
use libslic3r::config::ConfigOptionResolver;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::utils::format_diameter_to_str_default as format_diameter_to_str;
use std::collections::BTreeSet;

/// `std::atof`
pub(crate) fn atof(text: &str) -> f64 {
    libslic3r_snapmaker::c_str::atof(text)
}

/// cli_nozzle_diameter.cpp:15-29: "Bambu Lab A1 0.4 nozzle" -> "0.4"; empty when the name carries no diameter.
pub(crate) fn diameter_from_compatible_printer_name(printer_name: &str) -> String {
    const NOZZLE_SUFFIX: &str = " nozzle";
    let Some(before) = printer_name.strip_suffix(NOZZLE_SUFFIX).filter(|before| !before.is_empty()) else { return String::new() };
    let Some(prev) = before.rfind(' ') else { return String::new() };
    if prev + 1 >= before.len() {
        return String::new();
    }
    let diameter = atof(&before[prev + 1..]);
    if diameter <= 0. { String::new() } else { format_diameter_to_str(diameter) }
}

/// cli_nozzle_diameter.cpp:31-40: the diameters a filament's compatible_printers names carry.
pub(crate) fn filament_supported_diameters(compatible_printers: &[String]) -> BTreeSet<String> {
    compatible_printers.iter().map(|name| diameter_from_compatible_printer_name(name)).filter(|diameter| !diameter.is_empty()).collect()
}

/// cli_nozzle_diameter.cpp:42-56: a filament preset's own diameter: from its name, else the first one its
/// compatible_printers name.
pub(crate) fn filament_preset_nozzle_diameter(preset_name: &str, config: &DynamicPrintConfig) -> String {
    let from_name = diameter_from_compatible_printer_name(preset_name);
    if !from_name.is_empty() {
        return from_name;
    }
    filament_supported_diameters(&crate::cli_named_presets::strings(config, "compatible_printers")).into_iter().next().unwrap_or_default()
}

/// cli_nozzle_diameter.cpp:58-75: the machine preset's diameter: printer_variant, else the first positive
/// nozzle_diameter, else the preset name.
pub(crate) fn default_filament_nozzle_diameter(machine_preset_name: &str, machine_config: &DynamicPrintConfig) -> String {
    let variant = atof(&crate::cli_named_presets::text(machine_config, "printer_variant"));
    if variant > 0. {
        return format_diameter_to_str(variant);
    }
    let nozzles = machine_config.option("nozzle_diameter").and_then(|opt| opt.vector_values_any()?.downcast_ref::<Vec<f64>>());
    match nozzles.and_then(|nozzles| nozzles.iter().find(|diameter| **diameter > 0.)) {
        Some(diameter) => format_diameter_to_str(*diameter),
        None => diameter_from_compatible_printer_name(machine_preset_name),
    }
}
