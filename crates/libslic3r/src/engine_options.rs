//! The options of the installed engine where this crate's own configuration structs do not hold them.
//!
//! `PrintConfig`, `PrintObjectConfig` and `PrintRegionConfig` were written for Bambu Studio's options, one typed
//! field each. An engine with other options keeps its whole static class beside the struct, [`EngineOptions`],
//! under the names and with the classes its C++ has, and its crate reads them there.

use crate::config::{ConfigBase, ConfigOption, ConfigSubstitutionContext, ForwardCompatibilitySubstitutionRule};
use crate::print_config::config_def::{self, DynamicPrintConfig};
use std::collections::BTreeSet;
use std::sync::{Arc, LazyLock, Mutex};

/// The installed engine's static configuration class of a struct: `PrintConfig`, `PrintObjectConfig` or
/// `PrintRegionConfig`. Empty for an engine whose options the struct has fields for.
#[derive(Clone, Default)]
pub struct EngineOptions(Option<Arc<DynamicPrintConfig>>);

impl EngineOptions {
    /// `T::defaults()` of the class `class`, with every option of it that `config` has laid over
    /// (`ConfigBase::apply_only(config, keys)`).
    pub fn new(class: &str, config: &DynamicPrintConfig) -> Self {
        if !crate::engine::engine().keeps_own_options() {
            return Self(None);
        }
        let mut options = config_def::static_print_config_defaults(class).clone();
        let keys = options.keys();
        options.apply_only(config, &keys, true).unwrap_or_else(|e| panic!("{class}: {e}"));
        Self(Some(Arc::new(options)))
    }

    /// The options.
    ///
    /// # Panics
    /// For an engine that does not keep them, and for a struct that was not loaded from settings.
    pub fn get(&self) -> &DynamicPrintConfig {
        self.0.as_deref().expect("EngineOptions: the installed engine keeps no options of its own here")
    }

    /// The options, of an engine that keeps them.
    pub fn options(&self) -> Option<&DynamicPrintConfig> {
        self.0.as_deref()
    }

    /// The filaments a print of `num_extruders` filaments can name, with those an engine makes by mixing the real ones:
    /// `num_extruders` for an engine that keeps no options of its own.
    pub fn num_total_filaments(&self, num_extruders: usize) -> usize {
        self.0.as_deref().map_or(num_extruders, |options| crate::engine::engine().num_total_filaments(num_extruders, options))
    }

    /// `set_key_value(opt_key, value)`: the value itself, for one whose text would not have all its digits.
    pub fn set_key_value(&mut self, key: &str, value: Box<dyn crate::config::ConfigOption>) {
        if let Some(options) = &mut self.0 {
            Arc::make_mut(options).set_key_value(key, value);
        }
    }

    /// `ConfigBase::set_deserialize(opt_key, value)`: a value of an object, a part or a layer range over the
    /// global one. An option the class does not have is passed over.
    pub fn set_deserialize(&mut self, key: &str, value: &str) -> bool {
        let Some(options) = &mut self.0 else { return false };
        if !crate::config::ConfigOptionResolver::has(&**options, key) {
            return false;
        }
        let mut context = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::EnableSilent);
        Arc::make_mut(options).set_deserialize(key, value, &mut context, false).is_ok()
    }

    /// `clamp_exturder_to_default` (PrintObject.cpp) of the forks: a filament above the print's number of filaments is
    /// filament 1.
    pub fn clamp_filaments(&mut self, keys: &[&str], num_total_filaments: usize) {
        for key in keys {
            let value = self.0.as_deref().and_then(|options| crate::config::ConfigOptionResolver::optptr(options, key)?.get_int().ok());
            if value.is_some_and(|value| value > num_total_filaments as i32) {
                self.set_deserialize(key, "1");
            }
        }
    }
}

impl std::fmt::Debug for EngineOptions {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let Some(options) = &self.0 else { return f.write_str("None") };
        let values = options.keys().into_iter().map(|key| {
            let value = options.opt_serialize(&key).unwrap_or_default();
            (key, value)
        });
        f.debug_map().entries(values).finish()
    }
}

/// What an option reads as when the installed engine does not have it. The shared code asks for an option that only
/// Bambu Studio has where a function was not ported for the engine yet, so this is a fault of the port.
///
/// # Panics
/// Always, unless `UNFINISHED_ENGINE=1` is set: then it is Bambu Studio's default, and stderr has one
/// `UNFINISHED <option> <where>` line for each place that asked. That list is the work that is left.
#[track_caller]
pub fn missing_option(key: &str) -> &'static dyn ConfigOption {
    static SEEN: Mutex<BTreeSet<String>> = Mutex::new(BTreeSet::new());
    let at = std::panic::Location::caller();
    if !crate::opt_in_gate("UNFINISHED_ENGINE") {
        panic!("option {key}: the installed engine has no such option, asked for at {}:{}", at.file(), at.line());
    }
    static BAMBU: LazyLock<config_def::PrintConfigDef> = LazyLock::new(config_def::PrintConfigDef::bambu);
    let line = format!("UNFINISHED {key} {}:{}", at.file(), at.line());
    if SEEN.lock().unwrap_or_else(std::sync::PoisonError::into_inner).insert(line.clone()) {
        eprintln!("{line}");
    }
    BAMBU
        .options
        .get(key)
        .and_then(|def| def.default_value.as_deref())
        .unwrap_or_else(|| panic!("option {key}: no engine has it, asked for at {}:{}", at.file(), at.line()))
}
