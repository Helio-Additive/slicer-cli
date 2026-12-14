//! This crate's identity against the pin's own files, and the rules of installing an engine.
use libslic3r::config::{ConfigOption, ConfigOptionDef};
use libslic3r::engine::Engine;
use libslic3r::print_config::config_def::{PrintConfigDef, StaticPrintConfigClass};
use libslic3r_snapmaker::libslic3r_version as version;
use std::path::{Path, PathBuf};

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
    assert_eq!(version::SLIC3R_APP_FULL_NAME, quoted(&libslic3r_h, "SLIC3R_APP_FULL_NAME"));
    assert_eq!(version::GCODEVIEWER_APP_NAME, quoted(&libslic3r_h, "GCODEVIEWER_APP_NAME"));
    assert_eq!(version::GCODEVIEWER_APP_KEY, quoted(&libslic3r_h, "GCODEVIEWER_APP_KEY"));
}

struct Other;

impl Engine for Other {
    fn slic3r_app_name(&self) -> &'static str {
        "Other"
    }
    fn slic3r_app_key(&self) -> &'static str {
        "Other"
    }
    fn slic3r_version(&self) -> &'static str {
        "01.00.00.00"
    }
    fn slic3r_app_full_name(&self) -> &'static str {
        "Other"
    }
    fn gcodeviewer_app_name(&self) -> &'static str {
        "Other G-code Viewer"
    }
    fn gcodeviewer_app_key(&self) -> &'static str {
        "OtherGcodeViewer"
    }
    fn scaling_factor(&self) -> f64 {
        0.0001
    }
    fn print_config_def(&self, _def: &mut PrintConfigDef) {}
    fn static_print_config_classes(&self) -> &'static [StaticPrintConfigClass] {
        &[]
    }
    fn new_static_member(&self, _cls: &str) -> Option<Box<dyn ConfigOption>> {
        None
    }
    fn set_static_default(&self, _opt: &mut dyn ConfigOption, _def: &ConfigOptionDef) {}
}

static OTHER: Other = Other;

#[test]
fn the_installed_engine_answers_the_shared_code() {
    libslic3r_snapmaker::install().expect("the first engine installs");
    libslic3r_snapmaker::install().expect("the same engine again is no error");
    // Utils.cpp:1171 and 1176: the same shared functions, this engine's answer.
    assert_eq!(libslic3r::utils::header_slic3r_generated(), "Snapmaker Orca 01.10.01.50");
    assert_eq!(libslic3r::utils::header_gcodeviewer_generated(), "Snapmaker_Orca G-code Viewer 01.10.01.50");
    assert_eq!(libslic3r::semver::slic3r_version(), version::SLIC3R_VERSION);

    let refused = libslic3r::engine::install(&OTHER).expect_err("a second engine is refused");
    assert_eq!(
        refused.to_string(),
        "libslic3r already slices as Snapmaker Orca 01.10.01.50; one process cannot also slice as Other 01.00.00.00."
    );
    assert_eq!(libslic3r::engine::engine().slic3r_app_name(), "Snapmaker Orca");
}
