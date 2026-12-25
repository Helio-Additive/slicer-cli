// The identity Bambu Studio gives libslic3r, at the pin (7aff212). File and line are of
// references/BambuStudio; libslic3r.h is src/libslic3r/libslic3r.h.
//
// Constants and plain comments only: crates/libslic3r includes this file as it is, for its own
// tests (its feature `bambu-pin-engine`).

// version.inc:4  set(SLIC3R_APP_NAME "BambuStudio"), into libslic3r_version.h.in:4
pub const SLIC3R_APP_NAME: &str = "BambuStudio";
// version.inc:5  set(SLIC3R_APP_KEY "BambuStudio"), into libslic3r_version.h.in:5
pub const SLIC3R_APP_KEY: &str = "BambuStudio";
// version.inc:16  set(SLIC3R_VERSION "02.09.02.65"), into libslic3r_version.h.in:6
pub const SLIC3R_VERSION: &str = "02.09.02.65";
// The same line at the pin before (56a57d0): what the engine answers with the gate PIN_7AFF212_VERSION off.
pub const SLIC3R_VERSION_PIN_56A57D0: &str = "02.09.01.70";
// libslic3r.h:5  #define SLIC3R_APP_FULL_NAME "Bambu Studio"
pub const SLIC3R_APP_FULL_NAME: &str = "Bambu Studio";
// libslic3r.h:6  #define GCODEVIEWER_APP_NAME "BambuStudio G-code Viewer"
pub const GCODEVIEWER_APP_NAME: &str = "BambuStudio G-code Viewer";
// libslic3r.h:7  #define GCODEVIEWER_APP_KEY  "BambuStudioGcodeViewer"
pub const GCODEVIEWER_APP_KEY: &str = "BambuStudioGcodeViewer";
