//! Only what Bambu Studio's `libslic3r` does differently from OrcaSlicer's and Snapmaker Orca's.
//! What the three share is the `libslic3r` crate; this one answers its [`Engine`] trait from
//! Bambu Studio's source at the pin (`references/BambuStudio`). See README.md.

pub mod libslic3r;
pub mod libslic3r_version;

use ::libslic3r::config::{CfgResult, ConfigDef, ConfigOption, ConfigOptionDef};
use ::libslic3r::engine::{AlreadyInstalled, Engine, OptionOf};
use ::libslic3r::print_config::config_def::{self, DynamicPrintConfig, PrintConfigDef, StaticPrintConfigClass};
use std::collections::BTreeMap;

/// Bambu Studio's answers to what the shared code asks its engine.
pub struct BambuStudio;

impl Engine for BambuStudio {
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

    fn print_config_def(&self, _def: &mut PrintConfigDef) {
        // The table the shared code builds is Bambu Studio's already.
    }

    fn static_print_config_classes(&self) -> &'static [StaticPrintConfigClass] {
        config_def::STATIC_PRINT_CONFIG_CLASSES
    }

    fn new_static_member(&self, cls: &str) -> Option<Box<dyn ConfigOption>> {
        config_def::new_static_enum_member(cls)
    }

    fn set_static_default(&self, opt: &mut dyn ConfigOption, def: &ConfigOptionDef) {
        config_def::set_static_default(opt, def)
    }

    fn get_abs_value(&self, option: &OptionOf<'_>, def: Option<&'static ConfigDef>, opt_key: &str) -> CfgResult<f64> {
        ::libslic3r::config::get_abs_value(option, def, opt_key)
    }

    fn handle_legacy(&self, opt_key: &mut String, value: &mut String) {
        config_def::handle_legacy(opt_key, value)
    }

    fn validate(&self, config: &DynamicPrintConfig, under_cli: bool) -> CfgResult<BTreeMap<String, String>> {
        config_def::validate_dynamic_print_config(config, under_cli)
    }

    fn model_uses_scarf_seam(&self, model: &::libslic3r::model::Model, config: &::libslic3r::print_config::config_def::DynamicPrintConfig) -> bool {
        ::libslic3r::print_apply::model_uses_scarf_seam(model, config)
    }

    fn keeps_own_options(&self) -> bool {
        false
    }

    fn shared_settings(&self, config: &::libslic3r::print_config::config_def::DynamicPrintConfig) -> Vec<(&'static str, String)> {
        let _ = config;
        Vec::new()
    }
}

/// The value a program installs.
pub static ENGINE: BambuStudio = BambuStudio;

/// Makes this process slice as Bambu Studio. A program calls it once, before it uses `libslic3r`.
pub fn install() -> Result<(), AlreadyInstalled> {
    ::libslic3r::engine::install(&ENGINE)
}
