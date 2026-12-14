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
    let installed = *INSTALLED.get_or_init(|| engine);
    // The key is what tells the apps apart; two engine values without fields may share an address.
    if installed.slic3r_app_key() == engine.slic3r_app_key() && installed.slic3r_version() == engine.slic3r_version() {
        return Ok(());
    }
    Err(AlreadyInstalled { installed: title(installed), refused: title(engine) })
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
    }
}
