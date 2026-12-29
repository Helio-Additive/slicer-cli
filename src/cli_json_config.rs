//! The settings files of the command line (cli_json_config.cpp): a file's values over a configuration, with a record of
//! what the engine could not use.
//!
//! `bbs_3mf_config_contains_nozzle_map` is in `libslic3r::app_slice`, with the reading of a project.

use libslic3r::app_slice::settings_file::{external_nozzle_map, value_text, PROFILE_METADATA};
use libslic3r::app_slice::{emit_config_substitutions, emit_event};
use libslic3r::config::{nlohmann_json, ConfigBase, ConfigOptionInts, ConfigSubstitutionContext, ForwardCompatibilitySubstitutionRule};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use serde_json::{json, Map, Value};
use std::path::Path;

/// cli_json_config.cpp:59-73 `json_file_has_key`: whether the settings file names `key`.
pub(crate) fn json_file_has_key(file: Option<&Path>, key: &str) -> bool {
    let Some(text) = file.and_then(|file| std::fs::read(file).ok()) else { return false };
    nlohmann_json::parse(&text).is_ok_and(|json| json.is_object() && json.get(key).is_some())
}

/// cli_json_config.cpp:75-214 `apply_json_setting_values`
fn apply_json_setting_values(
    json: Value, config: &mut DynamicPrintConfig, verbose: bool, diagnostic_source: &str, supplied_nozzle_map: &mut bool,
    substitution_context: &mut ConfigSubstitutionContext,
) {
    let values: Map<String, Value> = match json {
        Value::Object(map) => map,
        Value::Array(items) => items.into_iter().enumerate().map(|(i, value)| (i.to_string(), value)).collect(),
        _ => Map::new(),
    };
    let takes_nozzle_map = libslic3r::engine::engine().front_end_maps_filaments_to_nozzles();
    for (key, value) in values {
        if PROFILE_METADATA.contains(&key.as_str()) {
            continue;
        }
        if takes_nozzle_map && key == "filament_nozzle_map" {
            // A malformed map does not become a valid one (106-119, 169-199).
            if let Some(rows) = external_nozzle_map(&value) {
                config.set_key_value(&key, Box::new(ConfigOptionInts::from_values(rows)));
                *supplied_nozzle_map = true;
            }
            continue;
        }
        let text = value_text(&key, &value);
        if text.is_empty() || text == "nil" {
            continue;
        }
        if let Err(e) = config.set_deserialize(&key, &text, substitution_context, false) {
            if !diagnostic_source.is_empty() {
                emit_event(&json!({"event": "config_value_rejected", "tag": "ProfileConfigValueRejected", "source": diagnostic_source,
                    "opt_key": key, "message": format!("Failed to deserialize setting '{key}'; its value may have changed: {e}")}));
            }
            if verbose {
                eprintln!("Warning: Failed to set config key '{key}': {e}");
            }
        }
    }
}

/// cli_json_config.cpp:216-245 `apply_file_level_conversions`: what the engine's own loader makes of the whole file.
fn apply_file_level_conversions(config: &mut DynamicPrintConfig, verbose: bool, filepath: &Path) {
    let mut loaded = DynamicPrintConfig::new();
    let mut substitutions = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::EnableSilent);
    let (mut key_values, mut reason) = (std::collections::BTreeMap::new(), String::new());
    loaded.load_from_json_with_context(&filepath.to_string_lossy(), &mut substitutions, false, &mut key_values, &mut reason);
    if reason.is_empty() && !loaded.keys().is_empty() {
        if let Err(e) = config.apply(&loaded, true) {
            if verbose {
                eprintln!("Warning: config file conversions failed: {e}");
            }
        }
    }
}

/// cli_json_config.cpp:247-291 `load_json_config`: `false` for a file that cannot be read. `supplied_nozzle_map` is set when
/// the file states a usable map of the filaments to the nozzles.
pub(crate) fn load_json_config(
    filepath: &Path, config: &mut DynamicPrintConfig, verbose: bool, diagnostic_source: &str, supplied_nozzle_map: &mut bool,
) -> bool {
    if verbose {
        println!("Loading config: {}", filepath.display());
    }
    let Ok(text) = std::fs::read(filepath) else {
        eprintln!("Error: Cannot open config file: {}", filepath.display());
        return false;
    };
    let json = match nlohmann_json::parse(&text) {
        Ok(json) => json,
        Err(nlohmann_json::Error::Parse(what) | nlohmann_json::Error::Other(what)) => {
            eprintln!("Error parsing JSON config: {what}");
            return false;
        }
    };
    let mut substitution_context = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::Enable);
    apply_file_level_conversions(config, verbose, filepath);
    apply_json_setting_values(json, config, verbose, diagnostic_source, supplied_nozzle_map, &mut substitution_context);
    let source = if diagnostic_source.is_empty() { filepath.to_string_lossy().into_owned() } else { diagnostic_source.to_owned() };
    for converted in libslic3r::engine::engine().convert_flow_type_spelling(config, &mut substitution_context) {
        emit_event(&json!({"event": "config_normalized", "tag": "FlowTypeSpellingConverted", "source": source, "opt_key": converted.key,
            "old_value": converted.old_value, "new_value": converted.new_value, "message": converted.message}));
    }
    if !diagnostic_source.is_empty() {
        emit_config_substitutions(&substitution_context, diagnostic_source);
    }
    if verbose {
        println!("  Loaded successfully");
    }
    true
}
