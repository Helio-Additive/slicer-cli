//! `GCode/PelletGCode.hpp` of `libslic3r/orcaslicer-pellet/files`: the commands for the heating zones and for the screw of a
//! pellet printer. Every function gives an empty string when its feature is off.

use crate::g_code_writer::{gcode_flavor, GCodeWriter};
use crate::print_config::enums::GCodeFlavor;
use libslic3r::config::ostream_double;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r_snapmaker::config_access::ConfigAccess;
use std::fmt::Write;

/// `config.pellet_modded_printer.value`. The gate `PELLET_PRINTERS=0` treats such a printer as any other one, as the engine
/// without `libslic3r/orcaslicer-pellet` does.
pub fn is_pellet_printer(config: &DynamicPrintConfig) -> bool {
    libslic3r::faithful_gate("PELLET_PRINTERS") && config.boolean("pellet_modded_printer")
}

/// PelletGCode.hpp:18-21
pub fn has_zones(config: &DynamicPrintConfig) -> bool {
    is_pellet_printer(config) && config.boolean("multi_zone")
}

/// PelletGCode.hpp:23-45. `tool` is -1 on a printer with one extruder. After the first layer only the zones that change are set,
/// except after a change of filament, which sets every zone.
pub fn zone_temperatures(config: &DynamicPrintConfig, filament_id: u32, tool: i32, first_layer: bool, wait: bool, every_zone: bool) -> String {
    let mut out = String::new();
    if !has_zones(config) {
        return out;
    }
    for zone in (1..=config.int("multi_zone_number")).rev() {
        let first = config.int_at(&format!("multi_zone_{zone}_initial_layer"), filament_id as usize);
        let later = config.int_at(&format!("multi_zone_{zone}_temperature"), filament_id as usize);
        let temp = if first_layer || (every_zone && later <= 0) { first } else { later };
        if temp <= 0 || (!every_zone && first == later) {
            continue;
        }
        let line = GCodeWriter::set_temperature_flavor(temp as u32, gcode_flavor(config), wait, tool, &format!("set zone {zone} temperature"));
        if let Some(pos) = line.find(" ; ") {
            let _ = write!(out, "{} Z{zone}{}", &line[..pos], &line[pos..]);
        }
    }
    out
}

/// PelletGCode.hpp:47-65: the volume of one turn of the screw, and of the motor that feeds the pellets.
pub fn rotation_volumes(config: &DynamicPrintConfig, filament_id: u32) -> String {
    // The command is Klipper's.
    if !is_pellet_printer(config) || !config.boolean("use_extruder_rotation_volume") || gcode_flavor(config) != GCodeFlavor::GcfKlipper {
        return String::new();
    }
    let idx = filament_id as usize;
    let mut gcode = String::new();
    let mut add = |name: &str, value: f64| {
        let _ = writeln!(gcode, "SET_EXTRUDER_ROTATION_DISTANCE EXTRUDER={name} DISTANCE={}", ostream_double(value));
    };
    // The screw is the printer's: several filaments can share it. Its volume is the filament's.
    let one_screw = config.boolean("single_extruder_multi_material") || config.floats("nozzle_diameter").len() < 2;
    let screw = if one_screw { 0 } else { filament_id };
    let name = if screw > 0 { format!("extruder{screw}") } else { "extruder".to_string() };
    add(&name, config.float_at("extruder_rotation_volume", idx));
    let feeder = config.string_at("active_feeder_motor_name", idx);
    if config.boolean("use_active_pellet_feeding") && !feeder.is_empty() {
        add(feeder, config.float_at("mixing_stepper_rotation_volume", idx));
    }
    gcode
}

/// PelletGCode.hpp:67-72: everything a change of filament sets.
pub fn filament_change(config: &DynamicPrintConfig, filament_id: u32, first_layer: bool) -> String {
    let tool = if config.boolean("single_extruder_multi_material") { -1 } else { filament_id as i32 };
    rotation_volumes(config, filament_id) + &zone_temperatures(config, filament_id, tool, first_layer, false, true)
}

/// PelletGCode.hpp:74-82: the settings that PelletPrintConfig.inc adds. `append_full_config` leaves them out of the settings
/// block of every other printer, whose G-code must be the one of the engine without them.
pub fn is_pellet_setting(key: &str) -> bool {
    const KEYS: [&str; 10] = [
        "active_feeder_motor_name",
        "adaptive_layer_min_height",
        "adaptive_layer_surface_step",
        "cooling_time_per_cross_section",
        "extruder_rotation_volume",
        "mixing_stepper_rotation_volume",
        "pellet_adaptive_layer_height",
        "use_active_pellet_feeding",
        "use_extruder_rotation_volume",
        "volume_based_cooling",
    ];
    KEYS.contains(&key) || ["multi_zone", "pellet_ers_", "single_path_"].iter().any(|prefix| key.starts_with(prefix))
}
