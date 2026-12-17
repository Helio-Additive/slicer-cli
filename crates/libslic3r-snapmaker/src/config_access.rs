//! Reading the members of a static configuration class by name: `config.travel_speed.get_at(i)` of the C++ is
//! `config.float_at("travel_speed", i)` here. A member that does not exist is a fault of the port and panics.

use libslic3r::config::{ConfigOption, ConfigOptionFloatOrPercent, ConfigOptionPoint, ConfigOptionPoints, ConfigOptionResolver, FloatOrPercent};
use libslic3r::geometry::Vec2d;
use libslic3r::print_config::config_def::DynamicPrintConfig;

/// Member access of `FullPrintConfig`, `PrintConfig`, `GCodeConfig`, ... over a [`DynamicPrintConfig`].
pub trait ConfigAccess {
    fn member(&self, key: &str) -> &dyn ConfigOption;

    /// `ConfigOptionFloat::value`, `ConfigOptionPercent::value`.
    fn float(&self, key: &str) -> f64 {
        *single::<f64>(self.member(key), key)
    }

    /// `ConfigOptionInt::value`, or the number of a `ConfigOptionEnum<T>::value`.
    fn int(&self, key: &str) -> i32 {
        self.member(key).get_int().unwrap_or_else(|e| panic!("option {key}: {e}"))
    }

    /// `ConfigOptionBool::value`.
    fn boolean(&self, key: &str) -> bool {
        *single::<bool>(self.member(key), key)
    }

    /// `ConfigOptionString::value`.
    fn string(&self, key: &str) -> &str {
        single::<String>(self.member(key), key)
    }

    /// `ConfigOptionFloatOrPercent`.
    fn float_or_percent(&self, key: &str) -> &ConfigOptionFloatOrPercent {
        self.member(key).as_any().downcast_ref().unwrap_or_else(|| panic!("option {key} is no ConfigOptionFloatOrPercent"))
    }

    /// `ConfigOptionPoint::value`.
    fn point(&self, key: &str) -> Vec2d {
        self.member(key).as_any().downcast_ref::<ConfigOptionPoint>().unwrap_or_else(|| panic!("option {key} is no ConfigOptionPoint")).value
    }

    /// `ConfigOptionFloats::values`, `ConfigOptionPercents::values`.
    fn floats(&self, key: &str) -> &[f64] {
        values::<f64>(self.member(key), key)
    }

    /// `ConfigOptionInts::values`, `ConfigOptionEnumsGeneric::values`.
    fn ints(&self, key: &str) -> &[i32] {
        values::<i32>(self.member(key), key)
    }

    /// `ConfigOptionBools::values`.
    fn booleans(&self, key: &str) -> &[u8] {
        values::<u8>(self.member(key), key)
    }

    /// `ConfigOptionStrings::values`.
    fn strings(&self, key: &str) -> &[String] {
        values::<String>(self.member(key), key)
    }

    /// `ConfigOptionFloatsOrPercents::values`.
    fn floats_or_percents(&self, key: &str) -> &[FloatOrPercent] {
        values::<FloatOrPercent>(self.member(key), key)
    }

    /// `ConfigOptionPoints::values`.
    fn points(&self, key: &str) -> &[Vec2d] {
        &self.member(key).as_any().downcast_ref::<ConfigOptionPoints>().unwrap_or_else(|| panic!("option {key} is no ConfigOptionPoints")).values
    }

    /// `ConfigOptionFloats::get_at(i)`: the first value beyond the end (Config.hpp, `ConfigOptionVector::get_at`).
    fn float_at(&self, key: &str, i: usize) -> f64 {
        *get_at(self.floats(key), i, key)
    }

    /// `ConfigOptionInts::get_at(i)`, `ConfigOptionEnumsGeneric::get_at(i)`.
    fn int_at(&self, key: &str, i: usize) -> i32 {
        *get_at(self.ints(key), i, key)
    }

    /// `ConfigOptionBools::get_at(i)`.
    fn bool_at(&self, key: &str, i: usize) -> bool {
        *get_at(self.booleans(key), i, key) != 0
    }

    /// `ConfigOptionStrings::get_at(i)`.
    fn string_at(&self, key: &str, i: usize) -> &str {
        get_at::<String>(self.strings(key), i, key)
    }

    /// `ConfigOptionFloatsOrPercents::get_at(i)`.
    fn float_or_percent_at(&self, key: &str, i: usize) -> FloatOrPercent {
        *get_at(self.floats_or_percents(key), i, key)
    }

    /// `ConfigOptionPoints::get_at(i)`.
    fn point_at(&self, key: &str, i: usize) -> Vec2d {
        *get_at(self.points(key), i, key)
    }
}

impl ConfigAccess for DynamicPrintConfig {
    fn member(&self, key: &str) -> &dyn ConfigOption {
        self.option(key).unwrap_or_else(|| panic!("the configuration has no option {key}"))
    }
}

fn single<'a, T: 'static>(opt: &'a dyn ConfigOption, key: &str) -> &'a T {
    opt.single_value_any().and_then(|a| a.downcast_ref::<T>()).unwrap_or_else(|| panic!("option {key} holds another type"))
}

fn values<'a, T: 'static>(opt: &'a dyn ConfigOption, key: &str) -> &'a [T] {
    opt.vector_values_any().and_then(|a| a.downcast_ref::<Vec<T>>()).unwrap_or_else(|| panic!("option {key} holds another type"))
}

/// Config.hpp `const T& ConfigOptionVector<T>::get_at(size_t i) const`.
pub fn get_at<'a, T>(values: &'a [T], i: usize, key: &str) -> &'a T {
    assert!(!values.is_empty(), "option {key}: get_at() of an empty vector");
    values.get(i).unwrap_or(&values[0])
}
