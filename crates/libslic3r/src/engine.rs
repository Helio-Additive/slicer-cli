//! The seam between what Bambu Studio, OrcaSlicer and Snapmaker Orca share and what each does its
//! own way.
//!
//! In C++ each program compiles its own `libslic3r`, and a difference between them is a difference
//! between source files. Here the shared code is this crate, and it asks the installed [`Engine`]
//! wherever the three sources differ. `libslic3r-bambu`, `libslic3r-orca` and
//! `libslic3r-snapmaker` implement the trait, each from its own engine's source at the pin.
//!
//! A method is added when a difference is ported, named after the C++ it stands for, and without a
//! default body: an engine that has not answered yet does not compile, rather than answering as
//! another engine. Code the three share does not belong behind this trait.
//!
//! One engine per process, as one program is one engine in C++. A program installs its engine
//! before it uses this crate: `libslic3r_bambu::install()`.

use crate::config::{CfgResult, ConfigDef, ConfigOption, ConfigOptionDef};
use crate::print_config::config_def::{DynamicPrintConfig, PrintConfigDef, StaticPrintConfigClass};
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::OnceLock;

/// What the shared code asks its engine. Implementations cite their engine's file and line.
pub trait Engine: Send + Sync {
    /// `SLIC3R_APP_NAME` (version.inc, into libslic3r_version.h): the name in the G-code header.
    fn slic3r_app_name(&self) -> &'static str;

    /// `SLIC3R_APP_KEY` (version.inc, into libslic3r_version.h): the name in a 3MF's `Application`
    /// and of the settings file.
    fn slic3r_app_key(&self) -> &'static str;

    /// `SLIC3R_VERSION` (version.inc, into libslic3r_version.h).
    fn slic3r_version(&self) -> &'static str;

    /// `SLIC3R_APP_FULL_NAME` (libslic3r.h): the name in messages.
    fn slic3r_app_full_name(&self) -> &'static str;

    /// `GCODEVIEWER_APP_NAME` (libslic3r.h).
    fn gcodeviewer_app_name(&self) -> &'static str;

    /// `GCODEVIEWER_APP_KEY` (libslic3r.h).
    fn gcodeviewer_app_key(&self) -> &'static str;

    /// `SCALING_FACTOR` (libslic3r.h): the millimetres one coordinate unit stands for.
    fn scaling_factor(&self) -> f64;

    /// `PrintConfigDef::PrintConfigDef()` (PrintConfig.cpp): the engine's table of settings. `def` holds
    /// Bambu Studio's; an engine whose table differs removes, changes and adds options.
    fn print_config_def(&self, def: &mut PrintConfigDef);

    /// PrintConfig.hpp, PRINT_CONFIG_CLASS_DEFINE: the engine's static configuration classes and their members.
    fn static_print_config_classes(&self) -> &'static [StaticPrintConfigClass];

    /// A member of those classes whose class is an enum, default-constructed; `None` for any other class.
    fn new_static_member(&self, cls: &str) -> Option<Box<dyn ConfigOption>>;

    /// `StaticPrintConfig::StaticCache::finalize()` (PrintConfig.hpp), for one member: its value from the
    /// default of its definition.
    fn set_static_default(&self, opt: &mut dyn ConfigOption, def: &ConfigOptionDef);

    /// `double ConfigBase::get_abs_value(const t_config_option_key &opt_key) const` (Config.cpp): the
    /// configuration is given as its `option()` and its `def()`.
    fn get_abs_value(&self, option: &OptionOf<'_>, def: Option<&'static ConfigDef>, opt_key: &str) -> CfgResult<f64>;

    /// `PrintConfigDef::handle_legacy(t_config_option_key &opt_key, std::string &value)` (PrintConfig.cpp).
    fn handle_legacy(&self, opt_key: &mut String, value: &mut String);

    /// `DynamicPrintConfig::validate(bool under_cli)` (PrintConfig.cpp): every invalid value, by its key.
    fn validate(&self, config: &DynamicPrintConfig, under_cli: bool) -> CfgResult<BTreeMap<String, String>>;

    /// `Print::apply()` (PrintApply.cpp), the part that raises `has_scarf_joint_seam`: whether an object, a part, a
    /// layer range or a filament of the model asks for a scarf seam.
    fn model_uses_scarf_seam(&self, model: &crate::model::Model, config: &crate::print_config::config_def::DynamicPrintConfig) -> bool;

    /// Whether `PrintConfig`, `PrintObjectConfig` and `PrintRegionConfig` of this crate keep the engine's static
    /// classes beside their fields ([`crate::engine_options::EngineOptions`]): its options are not the fields.
    fn keeps_own_options(&self) -> bool;

    /// The fields of those three structs for which the engine has the option in another form, or under another name: the
    /// key of the field and the value it reads as. `config` is the whole configuration.
    fn shared_settings(&self, config: &crate::print_config::config_def::DynamicPrintConfig) -> Vec<(&'static str, String)>;
}

/// `ConfigBase::option(const t_config_option_key &opt_key) const` of one configuration.
pub type OptionOf<'a> = dyn Fn(&str) -> Option<&'a dyn ConfigOption> + 'a;

// The installed engine's scale, as bits: read in every geometry loop, so kept beside the engine
// and not asked of it. Before an engine is installed it is the base's, Bambu Studio's
// (libslic3r.h:58); nothing can be sliced before one is.
static SCALING_FACTOR: AtomicU64 = AtomicU64::new(0.00001_f64.to_bits());
static UNITS_PER_MM: AtomicU64 = AtomicU64::new(100_000.0_f64.to_bits());

#[inline(always)]
pub(crate) fn scaling_factor() -> f64 {
    f64::from_bits(SCALING_FACTOR.load(Ordering::Relaxed))
}

#[inline(always)]
pub(crate) fn units_per_mm() -> f64 {
    f64::from_bits(UNITS_PER_MM.load(Ordering::Relaxed))
}

static INSTALLED: OnceLock<&'static dyn Engine> = OnceLock::new();

/// A second, different engine was installed in one process.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
#[error("libslic3r already slices as {installed}; one process cannot also slice as {refused}.")]
pub struct AlreadyInstalled {
    /// Name and version of the engine that stays.
    pub installed: String,
    /// Name and version of the engine that was refused.
    pub refused: String,
}

fn title(engine: &dyn Engine) -> String {
    format!("{} {}", engine.slic3r_app_name(), engine.slic3r_version())
}

/// Makes `engine` answer for this process. Installing the same engine again changes nothing.
pub fn install(engine: &'static dyn Engine) -> Result<(), AlreadyInstalled> {
    let installed = *INSTALLED.get_or_init(|| {
        let scale = engine.scaling_factor();
        SCALING_FACTOR.store(scale.to_bits(), Ordering::Relaxed);
        UNITS_PER_MM.store((1.0 / scale).round().to_bits(), Ordering::Relaxed);
        engine
    });
    // The key is what tells the apps apart; two engine values without fields may share an address.
    if installed.slic3r_app_key() == engine.slic3r_app_key() && installed.slic3r_version() == engine.slic3r_version() {
        return Ok(());
    }
    Err(AlreadyInstalled { installed: title(installed), refused: title(engine) })
}

/// The installed engine, or `None` before a program has chosen one.
pub fn installed() -> Option<&'static dyn Engine> {
    INSTALLED.get().copied()
}

/// The installed engine.
///
/// # Panics
/// When none is installed. There is no default: G-code that names the wrong program would be worse.
pub fn engine() -> &'static dyn Engine {
    match INSTALLED.get() {
        Some(engine) => *engine,
        None => not_installed(),
    }
}

#[cfg(not(feature = "bambu-pin-engine"))]
#[cold]
fn not_installed() -> &'static dyn Engine {
    panic!("libslic3r: no engine is installed. A program names its engine before it slices, as libslic3r_bambu::install() does.")
}

#[cfg(feature = "bambu-pin-engine")]
fn not_installed() -> &'static dyn Engine {
    &bambu_pin::BambuPin
}

/// Whether this build answers as Bambu Studio's pin when no engine is installed (the feature
/// `bambu-pin-engine`). This crate's own tests compare with that pin's output and cannot install
/// `libslic3r-bambu`: in a unit test it would be linked to another copy of this crate.
pub const BAMBU_PIN_ENGINE: bool = cfg!(feature = "bambu-pin-engine");

// libslic3r-bambu's own file, so there is one place that states the pin's identity.
#[cfg(feature = "bambu-pin-engine")]
#[path = "../../libslic3r-bambu/src/libslic3r_version.rs"]
mod bambu_version;

#[cfg(feature = "bambu-pin-engine")]
mod bambu_pin {
    use super::bambu_version;

    pub struct BambuPin;

    impl super::Engine for BambuPin {
        fn slic3r_app_name(&self) -> &'static str {
            bambu_version::SLIC3R_APP_NAME
        }
        fn slic3r_app_key(&self) -> &'static str {
            bambu_version::SLIC3R_APP_KEY
        }
        fn slic3r_version(&self) -> &'static str {
            bambu_version::SLIC3R_VERSION
        }
        fn slic3r_app_full_name(&self) -> &'static str {
            bambu_version::SLIC3R_APP_FULL_NAME
        }
        fn gcodeviewer_app_name(&self) -> &'static str {
            bambu_version::GCODEVIEWER_APP_NAME
        }
        fn gcodeviewer_app_key(&self) -> &'static str {
            bambu_version::GCODEVIEWER_APP_KEY
        }
        fn scaling_factor(&self) -> f64 {
            0.00001 // libslic3r.h:58
        }
        fn print_config_def(&self, _def: &mut super::PrintConfigDef) {}
        fn static_print_config_classes(&self) -> &'static [super::StaticPrintConfigClass] {
            crate::print_config::config_def::STATIC_PRINT_CONFIG_CLASSES
        }
        fn new_static_member(&self, cls: &str) -> Option<Box<dyn super::ConfigOption>> {
            crate::print_config::config_def::new_static_enum_member(cls)
        }
        fn set_static_default(&self, opt: &mut dyn super::ConfigOption, def: &super::ConfigOptionDef) {
            crate::print_config::config_def::set_static_default(opt, def)
        }
        fn get_abs_value(&self, option: &super::OptionOf<'_>, def: Option<&'static super::ConfigDef>, opt_key: &str) -> super::CfgResult<f64> {
            crate::config::get_abs_value(option, def, opt_key)
        }
        fn handle_legacy(&self, opt_key: &mut String, value: &mut String) {
            crate::print_config::config_def::handle_legacy(opt_key, value)
        }
        fn validate(&self, config: &super::DynamicPrintConfig, under_cli: bool) -> super::CfgResult<super::BTreeMap<String, String>> {
            crate::print_config::config_def::validate_dynamic_print_config(config, under_cli)
        }
        fn model_uses_scarf_seam(&self, model: &crate::model::Model, config: &crate::print_config::config_def::DynamicPrintConfig) -> bool {
            crate::print_apply::model_uses_scarf_seam(model, config)
        }
        fn keeps_own_options(&self) -> bool {
            false
        }
        fn shared_settings(&self, config: &crate::print_config::config_def::DynamicPrintConfig) -> Vec<(&'static str, String)> {
            let _ = config;
        Vec::new()
        }
    }
}
