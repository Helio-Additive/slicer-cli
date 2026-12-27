//! This crate's identity against the pin's own files, and the rules of installing an engine.
use libslic3r_snapmaker::libslic3r_version as version;
use std::path::{Path, PathBuf};

#[path = "pin_vectors/mod.rs"]
mod pin_vectors;

/// The pin's files: the submodule when it is checked out, else what `bun run diff` fetched.
fn pin() -> Option<PathBuf> {
    let repository = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    ["references/SnapmakerOrca", "target/engine-sources/SnapmakerOrca"]
        .iter()
        .map(|at| repository.join(at))
        .find(|at| at.join("version.inc").is_file() && at.join("src/libslic3r/libslic3r.h").is_file())
}

/// The value of `set(NAME "value")` in version.inc, or of `#define NAME "value"` in a header.
fn quoted(text: &str, name: &str) -> String {
    for line in text.lines() {
        let line = line.trim();
        let Some(rest) = line.strip_prefix("set(").or_else(|| line.strip_prefix("#define ")) else { continue };
        let Some(rest) = rest.strip_prefix(name) else { continue };
        if !rest.starts_with(char::is_whitespace) {
            continue;
        }
        let value = rest.trim_start().strip_prefix('"').unwrap_or_else(|| panic!("{name} is not a string"));
        return value[..value.find('"').expect("closing quote")].to_string();
    }
    panic!("{name} is not set");
}

#[test]
fn identity_is_the_pins() {
    let Some(pin) = pin() else {
        eprintln!("skipped: references/SnapmakerOrca is not checked out and `bun run diff` has not fetched it");
        return;
    };
    let version_inc = std::fs::read_to_string(pin.join("version.inc")).expect("version.inc");
    let libslic3r_h = std::fs::read_to_string(pin.join("src/libslic3r/libslic3r.h")).expect("libslic3r.h");
    assert_eq!(version::SLIC3R_APP_NAME, quoted(&version_inc, "SLIC3R_APP_NAME"));
    assert_eq!(version::SLIC3R_APP_KEY, quoted(&version_inc, "SLIC3R_APP_KEY"));
    assert_eq!(version::SLIC3R_VERSION, quoted(&version_inc, "SLIC3R_VERSION"));
    assert_eq!(version::SNAPMAKER_VERSION, quoted(&version_inc, "Snapmaker_VERSION"));
    assert_eq!(version::SLIC3R_APP_FULL_NAME, quoted(&libslic3r_h, "SLIC3R_APP_FULL_NAME"));
    assert_eq!(version::GCODEVIEWER_APP_NAME, quoted(&libslic3r_h, "GCODEVIEWER_APP_NAME"));
    assert_eq!(version::GCODEVIEWER_APP_KEY, quoted(&libslic3r_h, "GCODEVIEWER_APP_KEY"));
}

#[test]
fn the_installed_engine_answers_the_shared_code() {
    libslic3r_snapmaker::install().expect("the first engine installs");
    libslic3r_snapmaker::install().expect("the same engine again is no error");
    // Utils.cpp:1171 and 1176: the same shared functions, this engine's answer.
    // The version is that of the pin the gates PIN_4E2CEC3_VERSION and PIN_E8F1AA0_VERSION name.
    let newest = libslic3r_snapmaker::pin_4e2cec3_gate("PIN_4E2CEC3_VERSION");
    let snapmaker = pin_vectors::pin_value(if newest { "2.4.3" } else { "2.4.2" }, "2.4.1");
    assert_eq!(libslic3r::utils::header_slic3r_generated(), format!("Snapmaker Orca {snapmaker}"));
    assert_eq!(libslic3r::utils::header_gcodeviewer_generated(), format!("Snapmaker_Orca G-code Viewer {snapmaker}"));
    assert_eq!(libslic3r::semver::slic3r_version(), version::SLIC3R_VERSION);

    // The version the Bambu Studio engine writes about itself: that of the pin the gate PIN_7AFF212_VERSION names.
    let bambu = if libslic3r::faithful_gate("PIN_7AFF212_VERSION") { "02.09.02.65" } else { "02.09.01.70" };
    let refused = libslic3r_bambu::install().expect_err("a second engine is refused");
    assert_eq!(
        refused.to_string(),
        format!("libslic3r already slices as Snapmaker Orca 01.10.01.50; one process cannot also slice as BambuStudio {bambu}.")
    );
    assert_eq!(libslic3r::engine::engine().slic3r_app_name(), "Snapmaker Orca");
}
