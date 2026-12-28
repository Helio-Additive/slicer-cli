//! cli_json_config.cpp `load_json_config` and the events of the files a run reads: the settings file of `--config` as the
//! command line lays it over the settings it has, and what it says about the file and about the model files.

use crate::config::{
    escape_strings_cstyle, ConfigBase, ConfigOptionResolver, ConfigOptionType, ConfigSubstitutionContext, ForwardCompatibilitySubstitutionRule,
};
use super::engine_events::{emit_config_substitutions, emit_event};
use crate::model::ModelObject;
use crate::print_config::config_def::{print_config_def, DynamicPrintConfig};
use serde_json::{json, Map, Value};
use std::path::Path;

/// cli_json_config.cpp:73-82, the keys of a profile that its loop over the file leaves to `ConfigBase::load_from_json`.
const PROFILE_METADATA: [&str; 18] = [
    "type", "name", "inherits", "from", "setting_id", "instantiation", "description", "compatible_printers",
    "compatible_prints", "include", "upward_compatible_machine", "printer_variant", "default_filament_profile",
    "default_print_profile", "filament_id", "version", "url", "is_custom_defined",
];

/// cli_load_slice_inputs.cpp:259-294 `load_profile` around `load_json_config`: the file's text and its JSON. A file that
/// cannot be read is reported, and the run goes on with the settings it has.
///
/// `kind`: the flag's word for the file (bundle, machine, process, filament). `report`: whether this reading says so.
pub(super) fn read_json_config(settings_json: &Path, kind: &str, report: bool) -> Option<Value> {
    let path = settings_json.to_string_lossy();
    let problem = match std::fs::read(settings_json) {
        Err(_) => format!("Error: Cannot open config file: {path}"),
        Ok(text) => match crate::config::nlohmann_json::parse(&text) {
            Ok(value) => return Some(value),
            Err(crate::config::nlohmann_json::Error::Parse(what) | crate::config::nlohmann_json::Error::Other(what)) => {
                format!("Error parsing JSON config: {what}")
            }
        },
    };
    if !report {
        return None;
    }
    eprintln!("{problem}");
    emit_event(&json!({"event": "config_load_failed", "tag": "ProfileLoadFailed", "kind": kind, "path": path,
        "message": format!("Failed to load {kind} config; slicing continues with the previously resolved settings")}));
    eprintln!("Warning: Failed to load {kind} config");
    None
}

/// cli_json_config.cpp:116-163: the text a value of the file is deserialized from. Empty: the key is left as it is.
fn value_text(key: &str, value: &Value) -> String {
    let number = |n: &serde_json::Number| format!("{:.6}", n.as_f64().unwrap_or(0.0));
    match value {
        Value::Array(items) => {
            let parts: Vec<String> = items
                .iter()
                .filter_map(|item| match item {
                    Value::String(text) => Some(text.clone()),
                    Value::Number(n) => Some(number(n)),
                    _ => None,
                })
                .collect();
            match print_config_def().get(key).map(|def| def.r#type) {
                Some(ConfigOptionType::CoStrings) => escape_strings_cstyle(&parts),
                Some(ConfigOptionType::CoPointsGroups) => parts.join("#"),
                _ => parts.join(","),
            }
        }
        Value::String(text) => text.clone(),
        Value::Number(n) if n.is_f64() => number(n),
        Value::Number(n) => n.as_i64().map(|i| (i as i32).to_string()).unwrap_or_default(),
        Value::Bool(b) => (if *b { "1" } else { "0" }).to_owned(),
        _ => String::new(),
    }
}

/// Whether `ConfigBase::load_from_json` takes a value of this form: a text, or a list of texts.
fn is_settings_form(value: &Value) -> bool {
    match value {
        Value::String(_) => true,
        Value::Array(items) => items.iter().all(Value::is_string),
        _ => false,
    }
}

/// The value of an option in the form of a settings file: a list for an option of several values.
fn settings_form(config: &DynamicPrintConfig, key: &str) -> Option<Value> {
    let option = config.option(key)?;
    match option.as_vector_base().and_then(|vec| vec.vserialize().ok()) {
        Some(items) => Some(items.into()),
        None => ConfigBase::opt_serialize(config, key).ok().map(Value::String),
    }
}

/// cli_json_config.cpp:216-294 `apply_file_level_conversions` and `load_json_config`, for the settings of `--config`:
/// what the run's settings take from the file, in the form of a settings file. A number and a truth value count as their
/// texts, a value that the option does not take leaves the option as the failed reading left it, and a file that
/// `ConfigBase::load_from_json` cannot read to its end loses the keys that only that function takes from it.
///
/// `report`: the records of the substitutions, of the refused values and of the unknown keys go to stdout.
pub(super) fn load_json_config(settings_json: &Path, file: Value, report: bool) -> Value {
    load_json_config_and_unknown(settings_json, "bundle", file, &DynamicPrintConfig::new(), report).0
}

/// [`load_json_config`] of a file of any `kind` over the settings `before` it, and the keys of the file the engine does not
/// know, which are among the settings.
pub(super) fn load_json_config_and_unknown(settings_json: &Path, kind: &str, file: Value, before: &DynamicPrintConfig, report: bool) -> (Value, Vec<String>) {
    // json::parse gives any value; the loop goes over the items of a list by their places.
    let file: Map<String, Value> = match file {
        Value::Object(map) => map,
        Value::Array(items) => items.into_iter().enumerate().map(|(i, value)| (i.to_string(), value)).collect(),
        _ => Map::new(),
    };
    let source = format!("profile:{kind}:{}", settings_json.to_string_lossy());
    let whole_file_read = {
        let mut loaded = DynamicPrintConfig::new();
        let mut context = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::EnableSilent);
        let (mut key_values, mut reason) = (std::collections::BTreeMap::new(), String::new());
        loaded.load_from_json_with_context(&settings_json.to_string_lossy(), &mut context, false, &mut key_values, &mut reason);
        reason.is_empty()
    };
    let mut accepted = before.clone();
    let mut context = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::Enable);
    let mut settings = Map::new();
    for (key, value) in file {
        if PROFILE_METADATA.contains(&key.as_str()) {
            // The names the run's later steps read (the file's parent) are not settings.
            if whole_file_read || matches!(key.as_str(), "type" | "name" | "inherits" | "from") {
                settings.insert(key, value);
            }
            continue;
        }
        let text = value_text(&key, &value);
        if text.is_empty() || text == "nil" {
            if whole_file_read && is_settings_form(&value) {
                settings.insert(key, value);
            }
            continue;
        }
        match accepted.set_deserialize(&key, &text, &mut context, false) {
            Ok(()) if is_settings_form(&value) => {
                settings.insert(key, value);
            }
            Ok(()) => {
                if let Some(value) = settings_form(&accepted, &key) {
                    settings.insert(key, value);
                }
            }
            Err(e) => {
                if report {
                    emit_event(&json!({"event": "config_value_rejected", "tag": "ProfileConfigValueRejected", "source": source, "opt_key": key,
                        "message": format!("Failed to deserialize setting '{key}'; its value may have changed: {e}")}));
                }
                if let Some(value) = settings_form(&accepted, &key) {
                    settings.insert(key, value);
                }
            }
        }
    }
    for converted in crate::engine::engine().convert_flow_type_spelling(&mut accepted, &mut context) {
        if let Some(value) = settings_form(&accepted, &converted.key) {
            settings.insert(converted.key.clone(), value);
        }
        if report {
            emit_event(&json!({"event": "config_normalized", "tag": "FlowTypeSpellingConverted", "source": source, "opt_key": converted.key,
                "old_value": converted.old_value, "new_value": converted.new_value, "message": converted.message}));
        }
    }
    if report {
        emit_config_substitutions(&context, &source);
    }
    (Value::Object(settings), context.unrecogized_keys.iter().cloned().collect())
}

/// The settings of a run's model files while the command line puts them together.
#[derive(Default)]
pub struct BaseSettings {
    /// In the form of a settings file, without the engine's defaults.
    pub settings: Value,
    /// Whether the presets by name or a file chose the plate type (cli_load_slice_inputs.cpp:593-598).
    pub plate_chosen: bool,
    /// `explicit_config_supplied_nozzle_map`: a file states the filaments' nozzles.
    pub nozzle_map_supplied: bool,
}

impl BaseSettings {
    /// cli_load_slice_inputs.cpp:285-311 `load_profile`: a settings file over what is there, with the presets it inherits
    /// from. `false`: it cannot be read, and the settings stay.
    pub fn lay_file(
        &mut self, path: &Path, kind: &str, inherited: &dyn Fn(&Path, &str, &Value) -> Option<DynamicPrintConfig>,
    ) -> anyhow::Result<bool> {
        let Some(file) = read_json_config(path, kind, true) else { return Ok(false) };
        self.plate_chosen |= file.get("curr_bed_type").is_some();
        let stated = file.clone();
        let before = settings_config(&self.settings);
        let (mut settings, unknown) = load_json_config_and_unknown(path, kind, file, &before, true);
        if let Some(map) = settings.as_object_mut() {
            // What the engine's config has no option for: the file's name, its type, its version.
            map.retain(|key, _| !unknown.contains(key) && key != "inherits" && print_config_def().get(key).is_some());
        }
        if crate::engine::engine().config_base_converts_fan_settings() {
            super::apply_load_from_json_fan_fallbacks(&mut settings);
        }
        if let Some(relative) = settings.get(super::EXTRUSION_MODE).and_then(|value| super::external_extrusion_mode(path, value)) {
            settings[super::EXTRUSION_MODE] = u8::from(relative).to_string().into();
        }
        self.nozzle_map_supplied |= crate::engine::engine().front_end_maps_filaments_to_nozzles() && super::read_external_nozzle_map(&mut settings);
        if let Some(parent) = inherited(path, kind, &stated) {
            super::apply_inherited_profile(&mut settings, &parent)?;
        }
        if let (Some(base), Value::Object(settings)) = (self.settings.as_object_mut(), settings) {
            base.extend(settings);
        }
        Ok(true)
    }
}

/// The settings of a settings file's form as the engine's config holds them; what an option does not take is left out.
pub fn settings_config(settings: &Value) -> DynamicPrintConfig {
    let mut config = DynamicPrintConfig::new();
    let mut context = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::EnableSilent);
    for (key, value) in settings.as_object().into_iter().flatten() {
        let _ = config.set_deserialize(key, &value_text(key, value), &mut context, false);
    }
    config
}

/// cli_model_load.cpp:779-865 `note_mesh_state`, with the facts of `object_mesh_facts`: what the load did to a mesh and
/// what the slice will make of it.
///
/// Gate MESH_STATE_FACTS (faithful): the facets the STL import dropped, which the engines no longer count
/// (cli_model_load.cpp 806-812), and the edges and points that make a closed mesh no solid body, named apart from the
/// open edges (838-859). `=0`: the reports of the front end before them.
pub(super) fn note_mesh_state(object: &ModelObject, path: &str, name: &str) {
    let mesh = object.raw_mesh();
    let stats = mesh.stats();
    let fixed = &stats.repaired_errors;
    let state_facts = crate::faithful_gate("MESH_STATE_FACTS");
    let mut facets_removed = fixed.facets_removed;
    if state_facts && facets_removed == 0 && path.to_ascii_lowercase().ends_with(".stl") {
        if let Some(original) = crate::stl::stl_original_num_facets(Path::new(path)) {
            facets_removed = original.saturating_sub(mesh.facets_count()) as _;
        }
    }
    let repaired: Map<String, Value> = [
        ("degenerate_facets", fixed.degenerate_facets),
        ("edges_fixed", fixed.edges_fixed),
        ("facets_removed", facets_removed),
        ("facets_reversed", fixed.facets_reversed),
        ("backwards_edges", fixed.backwards_edges),
    ]
    .into_iter()
    .filter(|&(_, count)| count > 0)
    .map(|(what, count)| (what.to_owned(), count.into()))
    .collect();
    let facets = mesh.facets_count();
    if !repaired.is_empty() {
        let list: Vec<String> = repaired.iter().map(|(what, count)| format!("{what} {count}")).collect();
        let message = format!("The mesh from {name} was repaired when it was read ({}); the slice uses the repaired mesh of {facets} triangles.", list.join(", "));
        emit_event(&json!({"event": "model_warning", "tag": "MeshRepaired", "path": path, "repaired": repaired, "number_of_facets": facets, "message": message}));
    }
    let open_edges = stats.open_edges;
    if open_edges > 0 || (!state_facts && !stats.manifold()) {
        emit_event(&json!({"event": "model_warning", "tag": "MeshNotClosed", "path": path, "open_edges": open_edges,
            "message": format!("The mesh from {name} is not a closed solid ({open_edges} open edges); the slice may miss or fill in parts of it.")}));
    }
    let (edges, vertices) = (stats.non_manifold_edges, stats.non_manifold_vertices);
    if state_facts && (edges > 0 || vertices > 0) {
        let what: Vec<String> = [(edges, "edge(s) shared by more than two triangles"), (vertices, "point(s) where surfaces touch")]
            .into_iter()
            .filter(|&(count, _)| count > 0)
            .map(|(count, what)| format!("{count} {what}"))
            .collect();
        emit_event(&json!({"event": "model_warning", "tag": "MeshNotManifold", "path": path, "non_manifold_edges": edges, "non_manifold_vertices": vertices,
            "message": format!("The mesh from {name} is non-manifold: it has {}; the slice may miss or fill in parts of it there.", what.join(" and "))}));
    }
    let parts = stats.number_of_parts;
    if object.volumes.len() == 1 && parts > 1 {
        emit_event(&json!({"event": "model_warning", "tag": "ModelHasSeveralBodies", "path": path, "number_of_parts": parts,
            "message": format!("{name} holds {parts} separate bodies; they are sliced as one object with one set of settings.")}));
    }
}
