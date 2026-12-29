//! PresetBundle.cpp `import_presets`, `import_json_presets`: presets of a person's own, from files the desktop app saved or
//! exported, beside the engine's.

use crate::config_access::ConfigAccess;
use crate::preset::{normalize, remove_invalid_keys, string_mut, text, Preset, PresetCollection, Type};
use super::PresetBundle;
use libslic3r::config::{CfgResult, ConfigBase, ConfigOptionResolver, ForwardCompatibilitySubstitutionRule};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::semver::Semver;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

/// `BUNDLE_STRUCTURE_JSON_NAME`
pub const BUNDLE_STRUCTURE: &str = "bundle_structure.json";

/// What a preset file holds: its settings and the words beside them.
pub struct PresetFile {
    pub config: DynamicPrintConfig,
    pub name: String,
    pub filament_id: Option<String>,
    pub r#type: Type,
}

/// The first steps of `import_json_presets`: `None` for a file it passes over, without a version or a kind.
pub fn read_preset_file(path: &Path, rule: ForwardCompatibilitySubstitutionRule) -> Option<PresetFile> {
    let mut config = DynamicPrintConfig::new();
    let mut key_values = BTreeMap::new();
    config.load_from_json(&path.to_string_lossy(), rule, &mut key_values, &mut String::new());
    Semver::parse(key_values.get("version").map_or("", String::as_str))?;
    let kinds = [("printer_settings_id", Type::Printer), ("print_settings_id", Type::Print), ("filament_settings_id", Type::Filament)];
    let r#type = kinds.into_iter().find(|(key, _)| config.has(key))?.1;
    Some(PresetFile { config, name: key_values.remove("name").unwrap_or_default(), filament_id: key_values.remove("filament_id"), r#type })
}

/// The members of an archive as the import extracts them to `folder`, each under its file name: the member and the file.
/// `skipped`: members that are no preset.
pub fn extract_presets(archive: &Path, folder: &Path, skipped: &dyn Fn(&str) -> bool, import: &mut dyn FnMut(&str, &Path)) {
    let Some(mut zip) = std::fs::File::open(archive).ok().and_then(|file| zip::ZipArchive::new(file).ok()) else { return };
    for i in 0..zip.len() {
        let Ok(mut member) = zip.by_index(i) else { continue };
        let name = member.name().to_owned();
        let file_name = name.rsplit(['/', '\\']).next().unwrap_or_default();
        if file_name.is_empty() || file_name == BUNDLE_STRUCTURE || skipped(&name) {
            continue;
        }
        let target: PathBuf = folder.join(file_name);
        let written = std::fs::File::create(&target).and_then(|mut out| std::io::copy(&mut member, &mut out));
        if written.is_ok() {
            import(&name, &target);
        }
    }
}

impl PresetBundle {
    fn collection_mut(&mut self, r#type: Type) -> &mut PresetCollection {
        match r#type {
            Type::Print => &mut self.prints,
            Type::Filament => &mut self.filaments,
            Type::Printer => &mut self.printers,
        }
    }

    /// PresetBundle.cpp:939-1019 `import_presets(files, override_confirm, rule)` where the person keeps the presets that are
    /// there already. `folder`: a place for the members of an archive.
    pub fn import_presets(&mut self, files: &[String], rule: ForwardCompatibilitySubstitutionRule, folder: &Path) {
        for file in files {
            let lower = file.to_lowercase();
            if lower.ends_with(".json") {
                // A preset that cannot be loaded is only logged.
                let _ = self.import_json_presets(Path::new(file), rule);
            }
            if [".orca_printer", ".orca_filament", ".zip"].iter().any(|kind| lower.ends_with(kind)) {
                extract_presets(Path::new(file), folder, &|_| false, &mut |_, path| {
                    let _ = self.import_json_presets(path, rule);
                });
            }
        }
    }

    /// PresetBundle.cpp:1023-1109 `import_json_presets`: whether the preset was loaded.
    fn import_json_presets(&mut self, path: &Path, rule: ForwardCompatibilitySubstitutionRule) -> CfgResult<bool> {
        let Some(PresetFile { config, name, filament_id, r#type }) = read_preset_file(path, rule) else { return Ok(false) };
        let collection = self.collection_mut(r#type);
        if collection.find_preset(&name, false)?.is_some() {
            return Ok(false);
        }
        let inherits = text(&config, "inherits");
        // Orca: try to find if the parent preset has been renamed (renamed_from)
        let parent = if config.has("inherits") { collection.find_preset2(&inherits, false)? } else { None };
        let default_config = collection.default_preset().config.clone();
        let mut new_config = match parent {
            Some(parent) => collection.find_preset(&parent, true)?.map_or_else(|| default_config.clone(), |parent| parent.config.clone()),
            // Without its parent the preset is passed over; a preset of no parent stands on the default.
            None if !inherits.is_empty() => return Ok(false),
            None => default_config.clone(),
        };
        new_config.apply(&config, false)?;
        normalize(&mut new_config)?;
        // Configuration fields, which are misplaced into a wrong group.
        remove_invalid_keys(&mut new_config, &default_config);
        string_mut(&mut new_config, "inherits")?;
        collection.load_preset(Preset {
            name,
            config: new_config,
            filament_id: filament_id.unwrap_or_default(),
            is_default: false,
            is_system: false,
            is_external: true,
            is_project_embedded: false,
        });
        Ok(true)
    }
}
