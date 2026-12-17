//! OrcaSlicer's `PrintConfig.cpp` and `PrintConfig.hpp` where they are not Bambu Studio's.

pub mod classes;
pub mod enums;
pub mod options;

use libslic3r::config::{ConfigOption, ConfigOptionDef, ConfigOptionEnumsGeneric, ConfigOptionEnumsGenericNullable};
use libslic3r::print_config::config_def::{self, PrintConfigDef};

/// Makes Bambu Studio's table of settings this engine's.
pub fn print_config_def(this: &mut PrintConfigDef) {
    for key in options::GONE {
        this.options.remove(key);
    }
    options::changed(this);
    options::added(this);
    // Config.hpp:2601-2602: the limits are floats here, doubles in Bambu Studio, and an option without
    // limits has `min = -FLT_MAX` and `max = FLT_MAX`.
    let float = |v: f64| if v.abs() == f64::MAX { (f32::MAX as f64).copysign(v) } else { v as f32 as f64 };
    for def in this.options.values_mut() {
        def.min = float(def.min);
        def.max = float(def.max);
    }
    this.set_serialization_order(&options::ORDER);
    this.set_option_key_lists(
        &options::EXTRUDER_OPTION_KEYS,
        &options::EXTRUDER_RETRACT_KEYS,
        &options::FILAMENT_OPTION_KEYS,
        &options::FILAMENT_RETRACT_KEYS,
    );
}

/// PrintConfig.hpp:1120-1127, in `StaticPrintConfig::StaticCache::finalize()`: a vector of enums also
/// takes the key map of its definition (Config.hpp:2238-2241), which it does not have in Bambu Studio.
pub fn set_static_default(opt: &mut dyn ConfigOption, def: &ConfigOptionDef) {
    config_def::set_static_default(opt, def);
    if def.default_value.is_some() {
        if let Some(o) = opt.as_any_mut().downcast_mut::<ConfigOptionEnumsGeneric>() {
            o.keys_map = o.keys_map.or(def.enum_keys_map);
        } else if let Some(o) = opt.as_any_mut().downcast_mut::<ConfigOptionEnumsGenericNullable>() {
            o.keys_map = o.keys_map.or(def.enum_keys_map);
        }
    }
}
