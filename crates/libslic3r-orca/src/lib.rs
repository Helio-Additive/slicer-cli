//! Only what OrcaSlicer's `libslic3r` does differently from Bambu Studio's and Snapmaker Orca's.
//! What the three share is the `libslic3r` crate; this one answers its [`Engine`] trait from
//! OrcaSlicer's source at the pin (`references/OrcaSlicer`). See README.md.
//!
//! Not a slicer yet: the identity, the unit of a coordinate, the option table and the static
//! configuration classes are what is ported. With this engine installed the shared code does what
//! Bambu Studio does everywhere else, so `slicer_cli-rust --engine orca` refuses to slice.

pub mod config;
pub mod libslic3r;
pub mod libslic3r_version;
pub mod print_config;

use ::libslic3r::config::{CfgResult, ConfigDef, ConfigOption, ConfigOptionDef};
use ::libslic3r::engine::{AlreadyInstalled, Engine, OptionOf};
use ::libslic3r::print_config::config_def::{DynamicPrintConfig, PrintConfigDef, StaticPrintConfigClass};
use std::collections::BTreeMap;

/// What the shared code asked and OrcaSlicer's source has not been ported for. `slicer_cli-rust` refuses
/// `--engine orca` before it gets here; a run forced with `UNFINISHED_ENGINE=1` stops, rather than going on
/// as another engine would.
fn not_ported(what: &str) -> ! {
    panic!("libslic3r-orca: OrcaSlicer's {what} is not ported yet")
}

/// OrcaSlicer's answers to what the shared code asks its engine.
pub struct OrcaSlicer;

impl Engine for OrcaSlicer {
    fn slic3r_app_name(&self) -> &'static str {
        libslic3r_version::SLIC3R_APP_NAME
    }

    fn slic3r_app_key(&self) -> &'static str {
        libslic3r_version::SLIC3R_APP_KEY
    }

    fn slic3r_version(&self) -> &'static str {
        libslic3r_version::SLIC3R_VERSION
    }

    fn slic3r_app_full_name(&self) -> &'static str {
        libslic3r_version::SLIC3R_APP_FULL_NAME
    }

    fn gcodeviewer_app_name(&self) -> &'static str {
        libslic3r_version::GCODEVIEWER_APP_NAME
    }

    fn gcodeviewer_app_key(&self) -> &'static str {
        libslic3r_version::GCODEVIEWER_APP_KEY
    }

    fn scaling_factor(&self) -> f64 {
        libslic3r::SCALING_FACTOR
    }

    fn print_config_def(&self, def: &mut PrintConfigDef) {
        print_config::print_config_def(def)
    }

    fn static_print_config_classes(&self) -> &'static [StaticPrintConfigClass] {
        print_config::classes::STATIC_PRINT_CONFIG_CLASSES
    }

    fn new_static_member(&self, cls: &str) -> Option<Box<dyn ConfigOption>> {
        print_config::classes::new_static_member(cls)
    }

    fn set_static_default(&self, opt: &mut dyn ConfigOption, def: &ConfigOptionDef) {
        print_config::set_static_default(opt, def)
    }

    fn get_abs_value(&self, option: &OptionOf<'_>, def: Option<&'static ConfigDef>, opt_key: &str) -> CfgResult<f64> {
        config::get_abs_value(option, def, opt_key)
    }

    fn handle_legacy(&self, opt_key: &mut String, value: &mut String) {
        let _ = (opt_key, value);
        not_ported("PrintConfig.cpp PrintConfigDef::handle_legacy()")
    }

    fn validate(&self, config: &DynamicPrintConfig, under_cli: bool) -> CfgResult<BTreeMap<String, String>> {
        let _ = (config, under_cli);
        not_ported("PrintConfig.cpp:12417 validate()")
    }

    fn model_uses_scarf_seam(&self, model: &::libslic3r::model::Model, config: &::libslic3r::print_config::config_def::DynamicPrintConfig) -> bool {
        let _ = (model, config);
        not_ported("Print::apply()` (PrintApply.cpp), the part that raises `has_scarf_joint_seam`: whether an object, a part, a")
    }

    fn keeps_own_options(&self) -> bool {
        true
    }

    fn shared_settings(&self, config: &::libslic3r::print_config::config_def::DynamicPrintConfig) -> Vec<(&'static str, String)> {
        let _ = (config);
        not_ported("The fields of those three structs for which the engine has the option in another form, or under another name: the")
    }
}

/// The value a program installs.
pub static ENGINE: OrcaSlicer = OrcaSlicer;

/// Makes this process slice as OrcaSlicer. A program calls it once, before it uses `libslic3r`.
pub fn install() -> Result<(), AlreadyInstalled> {
    ::libslic3r::engine::install(&ENGINE)
}
