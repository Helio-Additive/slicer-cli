//! This crate's identity against the pin's own files, and the rules of installing an engine.
use libslic3r_bambu::libslic3r_version as version;
use std::path::{Path, PathBuf};

/// The pin's files: the submodule, which every test of the Rust engine needs.
fn pin() -> Option<PathBuf> {
    Some(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../references/BambuStudio"))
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
    let pin = pin().unwrap();
    let version_inc = std::fs::read_to_string(pin.join("version.inc")).expect("version.inc");
    let libslic3r_h = std::fs::read_to_string(pin.join("src/libslic3r/libslic3r.h")).expect("libslic3r.h");
    assert_eq!(version::SLIC3R_APP_NAME, quoted(&version_inc, "SLIC3R_APP_NAME"));
    assert_eq!(version::SLIC3R_APP_KEY, quoted(&version_inc, "SLIC3R_APP_KEY"));
    // The crate carries the version of both pins while the gates of 7aff212 can be switched off (version.inc 16 of
    // each): the checkout's pin is one of the two.
    let pin_version = quoted(&version_inc, "SLIC3R_VERSION");
    assert!(
        pin_version == version::SLIC3R_VERSION || pin_version == version::SLIC3R_VERSION_PIN_56A57D0,
        "version.inc says {pin_version}"
    );
    assert_eq!(version::SLIC3R_APP_FULL_NAME, quoted(&libslic3r_h, "SLIC3R_APP_FULL_NAME"));
    assert_eq!(version::GCODEVIEWER_APP_NAME, quoted(&libslic3r_h, "GCODEVIEWER_APP_NAME"));
    assert_eq!(version::GCODEVIEWER_APP_KEY, quoted(&libslic3r_h, "GCODEVIEWER_APP_KEY"));
}

#[test]
fn the_installed_engine_answers_the_shared_code() {
    libslic3r_bambu::install().expect("the first engine installs");
    libslic3r_bambu::install().expect("the same engine again is no error");
    // Utils.cpp:1171 and 1176: the same shared functions, this engine's answer.
    // The version the engine writes about itself is that of the pin the gate PIN_7AFF212_VERSION names: 02.09.02.65
    // (version.inc 16 of 7aff212), or 02.09.01.70 with the gate off.
    let written =
        if libslic3r::faithful_gate("PIN_7AFF212_VERSION") { version::SLIC3R_VERSION } else { version::SLIC3R_VERSION_PIN_56A57D0 };
    assert_eq!(libslic3r::utils::header_slic3r_generated(), format!("BambuStudio {written}"));
    assert_eq!(libslic3r::utils::header_gcodeviewer_generated(), format!("BambuStudio G-code Viewer {written}"));
    assert_eq!(libslic3r::semver::slic3r_version(), written);

    let refused = libslic3r_orca::install().expect_err("a second engine is refused");
    assert_eq!(
        refused.to_string(),
        format!("libslic3r already slices as BambuStudio {written}; one process cannot also slice as OrcaSlicer 02.08.01.55.")
    );
    assert_eq!(libslic3r::engine::engine().slic3r_app_name(), "BambuStudio");
}
