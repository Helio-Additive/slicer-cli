// The identity Snapmaker Orca gives libslic3r, at the pin (e8f1aa0). File and line are of
// references/SnapmakerOrca; libslic3r.h is src/libslic3r/libslic3r.h.

// version.inc:4  set(SLIC3R_APP_NAME "Snapmaker Orca"); src/common_func/common_func.hpp:6
pub const SLIC3R_APP_NAME: &str = "Snapmaker Orca";
// version.inc:5  set(SLIC3R_APP_KEY "Snapmaker_Orca"); src/common_func/common_func.hpp:7
pub const SLIC3R_APP_KEY: &str = "Snapmaker_Orca";
// version.inc:21  set(SLIC3R_VERSION "01.10.01.50"); src/common_func/common_func.hpp:8
pub const SLIC3R_VERSION: &str = "01.10.01.50";
// libslic3r.h:5  #define SLIC3R_APP_FULL_NAME "Snapmaker Orca"
pub const SLIC3R_APP_FULL_NAME: &str = "Snapmaker Orca";
// libslic3r.h:6  #define GCODEVIEWER_APP_NAME "Snapmaker_Orca G-code Viewer"
pub const GCODEVIEWER_APP_NAME: &str = "Snapmaker_Orca G-code Viewer";
// libslic3r.h:7  #define GCODEVIEWER_APP_KEY  "Snapmaker_OrcaGcodeViewer"
pub const GCODEVIEWER_APP_KEY: &str = "Snapmaker_OrcaGcodeViewer";
// version.inc:13  set(Snapmaker_VERSION "2.4.1"); src/common_func/common_func.hpp
pub const SNAPMAKER_VERSION: &str = "2.4.2";
/// The same at the pin before, bac6fd5.
pub const SNAPMAKER_VERSION_PIN_BAC6FD5: &str = "2.4.1";

/// The version this program is of.
pub fn snapmaker_version() -> &'static str {
    if crate::pin_e8f1aa0!("VERSION") {
        SNAPMAKER_VERSION
    } else {
        SNAPMAKER_VERSION_PIN_BAC6FD5
    }
}

/// The resources of the engine's source, for the tests that read its tables: `None` where the source is not checked out
/// or is another version than the one this crate follows (`Snapmaker_VERSION` in version.inc).
#[cfg(test)]
pub(crate) fn resources_of_the_pin() -> Option<std::path::PathBuf> {
    let source = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../references/SnapmakerOrca");
    let version = std::fs::read_to_string(source.join("version.inc")).unwrap_or_default();
    if version.contains(&format!("set(Snapmaker_VERSION \"{SNAPMAKER_VERSION}\")")) {
        return Some(source.join("resources"));
    }
    eprintln!("skipped: references/SnapmakerOrca is not Snapmaker Orca {SNAPMAKER_VERSION}");
    None
}
