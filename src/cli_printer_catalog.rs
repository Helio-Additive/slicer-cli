//! src/cli_printer_catalog.cpp: which engine of the package has a printer model.

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};

/// src/cli_printer_catalog.hpp:9-26 `struct EngineFit`: which engine binary of this package has a printer model.
/// "this" is the build running; "other" its sibling in the same package, the one a refusal names; "third" the
/// package's remaining binary.
#[derive(Debug, Clone, Default)]
pub struct EngineFit {
    pub this_app: String,
    pub this_binary: String,
    pub other_app: String,
    pub other_binary: String,
    pub this_catalog_found: bool,
    pub other_catalog_found: bool,
    pub this_has: bool,
    pub other_has: bool,
    pub third_app: String,
    pub third_binary: String,
    pub third_dir: Option<PathBuf>,
    pub third_catalog_found: bool,
    pub third_has: bool,
    /// The printer is one of Snapmaker's own (the Snapmaker vendor file of the Snapmaker Orca tree), whichever
    /// build runs.
    pub snapmaker_own_printer: bool,
}

/// src/cli_printer_catalog.cpp:88-103 `orca_profiles_dir`: the OrcaSlicer profiles tree beside this binary, or
/// none: the package ships it as resources/profiles-orca (Linux: bin/../resources; macOS and Windows: next to the
/// binaries), a checkout has references/OrcaSlicer.
pub fn orca_profiles_dir(exe_dir: &Path) -> Option<PathBuf> {
    libslic3r::model_arrange::first_directory(
        exe_dir,
        &[
            "../references/OrcaSlicer/resources/profiles",
            "../../references/OrcaSlicer/resources/profiles",
            "../resources/profiles-orca",
            "resources/profiles-orca",
        ],
    )
}

/// src/cli_snapmaker.cpp:1395-1411 `snapmaker_profiles_dir`: a package ships the tree once, under the Snapmaker
/// engine's own resources root; Linux keeps the binaries in bin/, macOS and Windows at the package root.
pub fn snapmaker_profiles_dir(exe_dir: &Path) -> Option<PathBuf> {
    libslic3r::model_arrange::first_directory(exe_dir, &["../resources/snapmaker/profiles", "resources/snapmaker/profiles"])
}

/// src/cli_printer_catalog.cpp:106-131 `catalog_printer_models`: the printer models a profiles tree offers: every
/// vendor file's machine_model_list.
fn catalog_printer_models(profiles_dir: Option<&Path>) -> BTreeSet<String> {
    let mut models = BTreeSet::new();
    let Some(entries) = profiles_dir.and_then(|dir| std::fs::read_dir(dir).ok()) else {
        return models;
    };
    for entry in entries.flatten() {
        let path = entry.path();
        if path.extension().and_then(|e| e.to_str()) != Some("json") {
            continue;
        }
        let Some(vendor) = std::fs::read(&path).ok().and_then(|bytes| serde_json::from_slice::<serde_json::Value>(&bytes).ok()) else {
            continue;
        };
        let Some(list) = vendor.as_object().and_then(|object| object.get("machine_model_list")) else {
            continue;
        };
        // A list that is not one ends the file, as the exception of the C++ does.
        let Some(list) = list.as_array() else { continue };
        for model in list {
            if let Some(name) = model.as_object().and_then(|m| m.get("name")).and_then(|n| n.as_str()) {
                models.insert(name.to_owned());
            }
        }
    }
    models
}

/// src/cli_printer_catalog.cpp:159-207 `engine_fit_for`, the Bambu Studio build: this engine's catalog, OrcaSlicer's
/// as the other and Snapmaker Orca's as the third.
pub fn engine_fit_for(exe_dir: &Path, printer_model: &str) -> EngineFit {
    let this_dir = libslic3r::model_arrange::engine_profiles_dir_bambu(exe_dir);
    let other_dir = orca_profiles_dir(exe_dir);
    let mut fit = EngineFit {
        this_app: "BambuStudio".to_owned(),
        this_binary: "slicer_cli".to_owned(),
        other_app: "OrcaSlicer".to_owned(),
        other_binary: "slicer_cli-orcaslicer".to_owned(),
        ..Default::default()
    };
    fit.third_app = "Snapmaker Orca".to_owned();
    fit.third_binary = "slicer_cli-snapmaker".to_owned();
    fit.third_dir = snapmaker_profiles_dir(exe_dir);
    let third_models = catalog_printer_models(fit.third_dir.as_deref());
    fit.third_catalog_found = !third_models.is_empty();
    fit.third_has = third_models.contains(printer_model);
    // The Snapmaker Orca tree ships every vendor's printers, as OrcaSlicer's does; Snapmaker's own are the
    // machine_model_list of its Snapmaker vendor file (the list catalog_printer_models reads).
    if let Some(snapmaker_dir) = snapmaker_profiles_dir(exe_dir).filter(|_| !printer_model.is_empty()) {
        let vendor = std::fs::read(snapmaker_dir.join("Snapmaker.json")).ok().and_then(|bytes| serde_json::from_slice::<serde_json::Value>(&bytes).ok());
        if let Some(list) = vendor.as_ref().and_then(|vendor| vendor.get("machine_model_list")).and_then(|list| list.as_array()) {
            for model in list {
                if model.as_object().and_then(|m| m.get("name")).and_then(|n| n.as_str()) == Some(printer_model) {
                    fit.snapmaker_own_printer = true;
                }
            }
        }
    }
    let this_models = catalog_printer_models(this_dir.as_deref());
    let other_models = catalog_printer_models(other_dir.as_deref());
    fit.this_catalog_found = !this_models.is_empty();
    fit.other_catalog_found = !other_models.is_empty();
    fit.this_has = this_models.contains(printer_model);
    fit.other_has = other_models.contains(printer_model);
    fit
}
