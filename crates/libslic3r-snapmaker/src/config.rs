//! Snapmaker Orca's `Config.cpp` and `Config.hpp` where they are not Bambu Studio's.

use libslic3r::config::{
    CfgResult, ConfigDef, ConfigOption, ConfigOptionBool, ConfigOptionFloat, ConfigOptionFloatOrPercent, ConfigOptionInt, ConfigOptionPercent,
    ConfigOptionType, ConfigurationError, NoDefinitionException,
};
use libslic3r::engine::OptionOf;

fn as_class<T: 'static>(opt: &dyn ConfigOption) -> &T {
    opt.as_any().downcast_ref::<T>().expect("static_cast of a ConfigOption by its type()")
}

/// Config.cpp:696-753 `double ConfigBase::get_abs_value(const t_config_option_key &opt_key) const`: return an
/// absolute value of a possibly relative config variable. For example, return absolute infill extrusion
/// width, either from an absolute value, or relative to the layer height.
pub fn get_abs_value(option: &OptionOf<'_>, def: Option<&'static ConfigDef>, opt_key: &str) -> CfgResult<f64> {
    // Get stored option value.
    let Some(raw_opt) = option(opt_key) else {
        return Err(ConfigurationError::new(format!("You can't define an option that need {opt_key} without defining it!")));
    };

    let mut cast_opt: Option<(f64, bool)> = None; // value, percent
    match raw_opt.r#type() {
        ConfigOptionType::CoFloat => return Ok(as_class::<ConfigOptionFloat>(raw_opt).value),
        ConfigOptionType::CoInt => return Ok(as_class::<ConfigOptionInt>(raw_opt).value as f64),
        ConfigOptionType::CoBool => return Ok(if as_class::<ConfigOptionBool>(raw_opt).value { 1.0 } else { 0.0 }),
        // Snapmaker: flow-variant
        ConfigOptionType::CoFloats => {
            if let Some(&front) = raw_opt.vector_values_any().and_then(|a| a.downcast_ref::<Vec<f64>>()).and_then(|v| v.first()) {
                return Ok(front);
            }
        }
        ConfigOptionType::CoFloatOrPercent => {
            let cofop = as_class::<ConfigOptionFloatOrPercent>(raw_opt);
            if cofop.value == 0.0 && opt_key.ends_with("_line_width") {
                return get_abs_value(option, def, "line_width");
            }
            if !cofop.percent {
                return Ok(cofop.value);
            }
            cast_opt = Some((cofop.value, cofop.percent));
        }
        ConfigOptionType::CoPercent => cast_opt = Some((as_class::<ConfigOptionPercent>(raw_opt).value, true)),
        _ => {}
    }
    // The C++ dereferences a null pointer for any other type.
    let Some((value, _percent)) = cast_opt else {
        return Err(ConfigurationError::new(format!("ConfigBase::get_abs_value(): {opt_key} is not a valid option type")));
    };

    // Get option definition.
    let Some(config_def) = def else {
        return Err(NoDefinitionException::with_key(opt_key));
    };
    let opt_def = config_def.get(opt_key).expect("ConfigBase::get_abs_value(): opt_def != nullptr");
    // `ConfigOptionPercent::get_abs_value` (Config.hpp:968); both classes take a percentage the same way.
    if opt_def.ratio_over.is_empty() {
        return Ok(1.0 * value / 100.0);
    }
    // Compute absolute value over the absolute value of the base option.
    //FIXME there are some ratio_over chains, which end with empty ratio_with.
    // For example, XXX_extrusion_width parameters are not handled by get_abs_value correctly.
    Ok(get_abs_value(option, def, &opt_def.ratio_over)? * value / 100.0)
}
