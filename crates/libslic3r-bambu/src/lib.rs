//! Only what Bambu Studio's `libslic3r` does differently from OrcaSlicer's and Snapmaker Orca's.
//! What the three share is the `libslic3r` crate; this one answers its [`Engine`] trait from
//! Bambu Studio's source at the pin (`references/BambuStudio`). See README.md.

pub mod libslic3r;
pub mod libslic3r_version;

use ::libslic3r::config::{ConfigOption, ConfigOptionDef};
use ::libslic3r::engine::{AlreadyInstalled, Engine};
use ::libslic3r::print_config::config_def::{self, PrintConfigDef, StaticPrintConfigClass};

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
}

/// The value a program installs.
pub static ENGINE: BambuStudio = BambuStudio;

/// Makes this process slice as Bambu Studio. A program calls it once, before it uses `libslic3r`.
pub fn install() -> Result<(), AlreadyInstalled> {
    ::libslic3r::engine::install(&ENGINE)
}
