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
// version.inc:13  set(Snapmaker_VERSION "2.4.3"); src/common_func/common_func.hpp
pub const SNAPMAKER_VERSION: &str = "2.4.3";
/// The same at the pin before, e8f1aa0.
pub const SNAPMAKER_VERSION_PIN_E8F1AA0: &str = "2.4.2";
/// The same at the pin before that, bac6fd5.
pub const SNAPMAKER_VERSION_PIN_BAC6FD5: &str = "2.4.1";

/// The version this program is of.
pub fn snapmaker_version() -> &'static str {
    if crate::pin_4e2cec3!("VERSION") && crate::pin_e8f1aa0!("VERSION") {
        SNAPMAKER_VERSION
    } else if crate::pin_e8f1aa0!("VERSION") {
        SNAPMAKER_VERSION_PIN_E8F1AA0
    } else {
        SNAPMAKER_VERSION_PIN_BAC6FD5
    }
}

/// A resources folder with the filament tables of the engine's source (`profiles/Snapmaker/filament/*.json`), for the tests
/// that read them: `None` where the source, with its submodule submodules/Profiles, is not checked out or is another version
/// than the one this crate follows (`Snapmaker_VERSION` in version.inc). The tables are copied: the engine reads them under
/// `profiles/`, and its source keeps them in the submodule.
#[cfg(test)]
pub(crate) fn resources_of_the_pin() -> Option<std::path::PathBuf> {
    static ROOT: std::sync::OnceLock<Option<std::path::PathBuf>> = std::sync::OnceLock::new();
    ROOT.get_or_init(|| {
        let source = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../references/SnapmakerOrca");
        let version = std::fs::read_to_string(source.join("version.inc")).unwrap_or_default();
        let tables = source.join("submodules/Profiles/Snapmaker/filament");
        if !version.contains(&format!("set(Snapmaker_VERSION \"{SNAPMAKER_VERSION}\")")) || !tables.is_dir() {
            eprintln!("skipped: references/SnapmakerOrca is not Snapmaker Orca {SNAPMAKER_VERSION} with its submodules");
            return None;
        }
        let root = std::env::temp_dir().join(format!("libslic3r-snapmaker-tests-{}", std::process::id()));
        let to = root.join("profiles/Snapmaker/filament");
        std::fs::create_dir_all(&to).expect("a folder for the tables");
        for name in ["filament_allow_list.json", "filament_compatibility.json", "filament_hot_bed_nozzles.json"] {
            std::fs::copy(tables.join(name), to.join(name)).expect(name);
        }
        Some(root)
    })
    .clone()
}
