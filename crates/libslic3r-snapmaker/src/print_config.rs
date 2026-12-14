//! Snapmaker Orca's `PrintConfig.cpp` and `PrintConfig.hpp` where they are not Bambu Studio's.

pub mod classes;
pub mod enums;
pub mod options;

use libslic3r::config::ConfigOptionDef;
use libslic3r::print_config::config_def::PrintConfigDef;

/// Makes Bambu Studio's table of settings this engine's.
pub fn print_config_def(this: &mut PrintConfigDef) {
    for key in options::GONE {
        this.options.remove(key);
    }
    options::changed(this);
    options::added(this);
    // Config.hpp:1939-1940: an option without limits has `min = INT_MIN` and `max = INT_MAX` here,
    // the limits of a double in Bambu Studio.
    for def in this.options.values_mut() {
        if def.min == ConfigOptionDef::MIN_DEFAULT {
            def.min = i32::MIN as f64;
        }
        if def.max == ConfigOptionDef::MAX_DEFAULT {
            def.max = i32::MAX as f64;
        }
    }
    this.set_serialization_order(&options::ORDER);
    this.set_option_key_lists(
        &options::EXTRUDER_OPTION_KEYS,
        &options::EXTRUDER_RETRACT_KEYS,
        &options::FILAMENT_OPTION_KEYS,
        &options::FILAMENT_RETRACT_KEYS,
    );
}
