//! cli_load_slice_inputs.cpp: what the OrcaSlicer build of the front end does with the settings given as flags.

use crate::gcode::pellet_g_code::is_pellet_printer;
use libslic3r::app_slice::plate_checks::PlateRefusal;
use libslic3r::config::ConfigBase;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r_snapmaker::config_access::ConfigAccess;
use std::collections::BTreeMap;
use std::f64::consts::PI;

/// Preset.hpp:436-439
fn convert_pellet_flow_to_filament_diameter(pellet_flow_coefficient: f64) -> f64 {
    (4. / (PI * pellet_flow_coefficient)).sqrt()
}

/// Preset.hpp:441-444
fn convert_filament_diameter_to_pellet_flow(filament_diameter: f64) -> f64 {
    4. / (filament_diameter.powi(2) * PI)
}

/// cli_load_slice_inputs.cpp:485-519. On a pellet printer (`pellet_modded_printer`) `pellet_flow_coefficient` sets how much is
/// extruded, but the engine reads `filament_diameter` only. The desktop app keeps the two in step when a person edits either one
/// (Tab.cpp:2235-2244), in code the engine does not hold. The same here for the value given as a flag. Any other printer is left
/// alone.
pub fn sync_pellet_flow(config: &DynamicPrintConfig, flags: &mut BTreeMap<String, String>) -> Result<(), PlateRefusal> {
    const FLOW: &str = "pellet_flow_coefficient";
    const DIAMETER: &str = "filament_diameter";
    if !flags.contains_key(FLOW) && !flags.contains_key(DIAMETER) {
        return Ok(());
    }
    let mut given = config.clone();
    for key in ["pellet_modded_printer", FLOW, DIAMETER] {
        if let Some(value) = flags.get(key) {
            // A value that is no number is refused with the other flags.
            if given.set_deserialize_strict(key, value, false).is_err() {
                return Ok(());
            }
        }
    }
    if !is_pellet_printer(&given) {
        return Ok(());
    }
    let from_flow = flags.contains_key(FLOW);
    let mut converted = Vec::new();
    for &value in given.floats(if from_flow { FLOW } else { DIAMETER }) {
        if value.is_nan() || value <= 0. {
            return Err(PlateRefusal::error(format!("{} must be greater than 0", if from_flow { FLOW } else { DIAMETER })));
        }
        converted.push(if from_flow { convert_pellet_flow_to_filament_diameter(value) } else { convert_filament_diameter_to_pellet_flow(value) });
    }
    if from_flow && flags.contains_key(DIAMETER) {
        let diameter = given.floats(DIAMETER);
        if converted.len() == diameter.len() && converted.iter().zip(diameter).all(|(converted, given)| (converted - given).abs() < 0.001) {
            return Ok(());
        }
        return Err(PlateRefusal::error(
            "pellet_flow_coefficient and filament_diameter state two different flows for this pellet printer; give one of them".to_string(),
        ));
    }
    // The shortest text that reads back as the same double.
    let text = converted.iter().map(f64::to_string).collect::<Vec<_>>().join(",");
    flags.insert(if from_flow { DIAMETER } else { FLOW }.to_string(), text);
    Ok(())
}
