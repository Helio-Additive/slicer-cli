//! Only what Snapmaker Orca's `libslic3r` does differently from Bambu Studio's and OrcaSlicer's.
//! What the three share is the `libslic3r` crate; this one answers its [`Engine`] trait from
//! Snapmaker Orca's source at the pin (`references/SnapmakerOrca`). See README.md.
//!
//! Not a slicer yet: the identity, the unit of a coordinate, the option table and the static
//! configuration classes are what is ported. With this engine installed the shared code does what
//! Bambu Studio does everywhere else, so `slicer_cli-rust --engine snapmaker` refuses to slice.

pub mod config;
pub mod libslic3r;
pub mod libslic3r_version;
pub mod print_apply;
pub mod print_config;
pub mod shared_settings;

use ::libslic3r::config::{CfgResult, ConfigDef, ConfigOption, ConfigOptionDef};
use ::libslic3r::engine::{AlreadyInstalled, Engine, OptionOf};
use ::libslic3r::print_config::config_def::{self, DynamicPrintConfig, PrintConfigDef, StaticPrintConfigClass};
use std::collections::BTreeMap;

/// Snapmaker Orca's answers to what the shared code asks its engine.
pub struct SnapmakerOrca;

impl Engine for SnapmakerOrca {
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
        config_def::set_static_default(opt, def)
    }

    fn get_abs_value(&self, option: &OptionOf<'_>, def: Option<&'static ConfigDef>, opt_key: &str) -> CfgResult<f64> {
        config::get_abs_value(option, def, opt_key)
    }

    fn handle_legacy(&self, opt_key: &mut String, value: &mut String) {
        print_config::handle_legacy(opt_key, value)
    }

    fn validate(&self, config: &DynamicPrintConfig, under_cli: bool) -> CfgResult<BTreeMap<String, String>> {
        print_config::validate_dynamic_print_config(config, under_cli)
    }

    fn model_uses_scarf_seam(&self, model: &::libslic3r::model::Model, config: &::libslic3r::print_config::config_def::DynamicPrintConfig) -> bool {
        print_apply::model_uses_scarf_seam(model, config)
    }

    fn keeps_own_options(&self) -> bool {
        true
    }

    fn shared_settings(&self, config: &::libslic3r::print_config::config_def::DynamicPrintConfig) -> Vec<(&'static str, String)> {
        shared_settings::shared_settings(config)
    }
}

/// The value a program installs.
pub static ENGINE: SnapmakerOrca = SnapmakerOrca;

/// Makes this process slice as Snapmaker Orca. A program calls it once, before it uses `libslic3r`.
pub fn install() -> Result<(), AlreadyInstalled> {
    ::libslic3r::engine::install(&ENGINE)
}
