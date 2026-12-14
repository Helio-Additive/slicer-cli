//! Only what OrcaSlicer's `libslic3r` does differently from Bambu Studio's and Snapmaker Orca's.
//! What the three share is the `libslic3r` crate; this one answers its [`Engine`] trait from
//! OrcaSlicer's source at the pin (`references/OrcaSlicer`). See README.md.
//!
//! Not a slicer yet: the identity is all of OrcaSlicer that is ported. With this engine installed the
//! shared code still slices as Bambu Studio everywhere else, so no program installs it.

pub mod libslic3r_version;

use libslic3r::engine::{AlreadyInstalled, Engine};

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
}

/// The value a program installs.
pub static ENGINE: OrcaSlicer = OrcaSlicer;

/// Makes this process slice as OrcaSlicer. A program calls it once, before it uses `libslic3r`.
pub fn install() -> Result<(), AlreadyInstalled> {
    libslic3r::engine::install(&ENGINE)
}
