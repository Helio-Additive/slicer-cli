//! Only what Snapmaker Orca's `libslic3r` does differently from Bambu Studio's and OrcaSlicer's.
//! What the three share is the `libslic3r` crate; this one answers its [`Engine`] trait from
//! Snapmaker Orca's source at the pin (`references/SnapmakerOrca`). See README.md.
//!
//! Not a slicer yet: the identity is all of Snapmaker Orca that is ported. With this engine installed the
//! shared code still slices as Bambu Studio everywhere else, so no program installs it.

pub mod libslic3r_version;

use libslic3r::engine::{AlreadyInstalled, Engine};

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
}

/// The value a program installs.
pub static ENGINE: SnapmakerOrca = SnapmakerOrca;

/// Makes this process slice as Snapmaker Orca. A program calls it once, before it uses `libslic3r`.
pub fn install() -> Result<(), AlreadyInstalled> {
    libslic3r::engine::install(&ENGINE)
}
