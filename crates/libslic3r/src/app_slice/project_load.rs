//! What an engine does with the settings of a project the command line has read, where it has steps of its own
//! ([`Engine::load_project_settings`](crate::engine::Engine::load_project_settings), src/cli_load_project_archive.cpp).

use super::project_presets;
use crate::config::{ConfigBase, ConfigOptionType, ConfigSubstitutionContext};
use crate::model::Model;
use crate::print_config::config_def::DynamicPrintConfig;
use crate::semver::Semver;
use serde_json::{json, Value};
use std::collections::BTreeMap;

/// A project as its file states it.
pub struct ProjectLoad<'a> {
    /// The path of the file.
    pub input: &'a str,
    /// The file's Metadata/project_settings.config.
    pub file_settings: &'a Value,
    /// The file's settings over the engine's defaults.
    pub config: DynamicPrintConfig,
    pub model: &'a mut Model,
    /// What the engine changed or left out while it read the settings.
    pub substitutions: &'a mut ConfigSubstitutionContext,
    /// The version of the program that wrote the file.
    pub file_version: &'a Semver,
    /// The metadata of the model file ([`model_metadata`]).
    pub metadata: &'a BTreeMap<String, String>,
    /// The file is the engine's own kind of project (`ProjectReader::applications`).
    pub own_application: bool,
    /// `--project-settings-as-saved`
    pub as_saved: bool,
    /// The sentence that refuses a printer this engine does not have (`CliJobSettings::printer_not_in_engine`).
    pub printer_not_in_engine: &'a dyn Fn(&str) -> Option<String>,
    /// `--slice`
    pub slice_mode: bool,
    /// `--allow-newer-file`
    pub allow_newer_file: bool,
}

/// The settings the run starts from.
#[derive(Default)]
pub struct LoadedSettings {
    pub config: DynamicPrintConfig,
    /// The settings were laid over the engine's own presets.
    pub over_presets: bool,
    /// The settings of the file that the presets replaced, and the file's values of them.
    pub replaced: Vec<String>,
    pub replaced_file_values: BTreeMap<String, Vec<String>>,
    /// `PlateOutcome::file_variant_index`: the file's own lists that index its values per nozzle variant.
    pub file_variant_index: BTreeMap<String, Vec<String>>,
    /// The settings a project has of its own, which no preset replaces (`s_project_options`, PresetBundle.cpp).
    pub project_options: &'static [&'static str],
}

impl LoadedSettings {
    /// src/cli_load_project_archive.cpp:379-399: the settings `rebased` replaces.
    pub fn replace(&mut self, file: &DynamicPrintConfig, rebased: &DynamicPrintConfig, file_settings: &Value) {
        self.replaced = project_presets::settings_replaced_by_presets(file, rebased).unwrap_or_default();
        self.replaced_file_values = project_presets::replaced_file_values(&self.replaced, file, file_settings);
        self.file_variant_index = project_presets::file_variant_index(file, file_settings);
        self.over_presets = true;
    }
}

/// A project slicer_cli refuses as it reads the file: `Error: <said>` on stderr and exit status 1; with `--slice` the code's
/// sentence and `why` in result.json, once more on stderr, and the code as the exit status (src/cli_result_json.cpp
/// `set_outcome_failure`).
#[derive(Debug, Clone)]
pub struct ProjectRefusal {
    pub code: i32,
    pub said: String,
    pub why: String,
    /// The settings the presets had replaced by then, and the file's values of them.
    pub replaced: Vec<String>,
    pub replaced_file_values: BTreeMap<String, Vec<String>>,
}

impl ProjectRefusal {
    pub fn new(code: i32, why: &str) -> Self {
        Self { code, said: why.to_owned(), why: why.to_owned(), replaced: Vec::new(), replaced_file_values: BTreeMap::new() }
    }

    /// The outcome's string.
    pub fn error_string(&self) -> String {
        format!("{} {}", super::cli_error_sentence(self.code), self.why)
    }
}

impl std::fmt::Display for ProjectRefusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.said)
    }
}

impl std::error::Error for ProjectRefusal {}

/// src/cli_project_archive.cpp:97-118 `model_metadata`: the `<metadata name="...">` of a 3MF's model file.
pub fn model_metadata(model_xml: &str) -> BTreeMap<String, String> {
    let mut out = BTreeMap::new();
    let mut rest = model_xml;
    while let Some((tag, after)) = rest.find("<metadata").and_then(|at| rest[at..].split_once('>')) {
        rest = after;
        let name = tag.split_once("name=\"").and_then(|(_, name)| name.split_once('"')).map(|(name, _)| name);
        let Some(name) = name.filter(|_| !tag.ends_with('/')) else { continue };
        let Some(close) = rest.find("</metadata>") else { break };
        out.insert(name.to_owned(), rest[..close].to_owned());
        rest = &rest[close..];
    }
    out
}

/// A setting whose word the engine does not know.
#[derive(Debug, Clone)]
pub struct UnknownValue {
    /// The sentence of the refusal.
    pub said: String,
    /// The record's entry of it.
    pub item: Value,
}

/// 636-698 of `check_project_version`: a project for a printer this engine does not have is refused before anything is sliced.
/// The printer is the one the file states.
pub fn check_printer(file_settings: &Value, config: &DynamicPrintConfig, not_in_engine: &dyn Fn(&str) -> Option<String>) -> Result<(), ProjectRefusal> {
    let stated = file_settings.get("printer_model").and_then(Value::as_str).unwrap_or_default();
    let printer_model = if stated.is_empty() { printer_model_of(config) } else { stated.to_owned() };
    match Some(printer_model).filter(|model| !model.is_empty()).and_then(|model| not_in_engine(&model)) {
        Some(sentence) => Err(ProjectRefusal::new(crate::utils::CLI_3MF_NOT_SUPPORT_MACHINE_CHANGE, &sentence)),
        None => Ok(()),
    }
}

/// 699-747 of `check_project_version`, with cli_project_archive.cpp:158-193 `file_version_verdict`: a project of this engine's
/// own kind, or one OrcaSlicer made, is refused where a newer version saved it; another is compared with the version of
/// Bambu Studio the engine is built on, and only warned about.
/// `own_kind`: the file is this engine's or OrcaSlicer's; `engine_version` and `base_version` are `SoftFever_VERSION` (or
/// `Snapmaker_VERSION`) and `SLIC3R_VERSION` of the engine.
pub fn check_project_version(
    file_version: &Semver,
    metadata: &BTreeMap<String, String>,
    unknown_keys: &[String],
    own_kind: bool,
    engine_version: &str,
    base_version: &str,
) -> Result<(), ProjectRefusal> {
    if file_version.maj() + Semver::min(file_version) <= 0 {
        return Ok(());
    }
    let newer_than = |version: &str| Semver::parse(version).is_some_and(|engine| (engine.maj(), Semver::min(&engine)) < (file_version.maj(), Semver::min(file_version)));
    let application = metadata.get("Application");
    let file = format!("The file is version {file_version}{}", application.map_or(String::new(), |app| format!(" ({app})")));
    if !own_kind {
        if newer_than(base_version) {
            super::emit_event(&json!({"event": "warning", "tag": "FileNewerThanEngineBase", "file_version": file_version.to_string(), "application": application,
                "base_version": base_version, "unknown_keys": unknown_keys,
                "message": format!("{file}, newer than the {base_version} Bambu base this engine is built on. It is sliced as it is; the setting(s) this engine has no definition for are ignored")}));
        }
        return Ok(());
    }
    if !newer_than(engine_version) {
        return Ok(());
    }
    let detail = format!("{file}; this engine is {engine_version}. Pass --allow-newer-file to slice it anyway; the settings this engine does not know are then ignored.");
    let sentence = format!("{} {detail}", super::cli_error_sentence(crate::utils::CLI_FILE_VERSION_NOT_SUPPORTED));
    super::emit_event(&json!({"event": "config_refused", "tag": "FileVersionNewerThanEngine", "file_version": file_version.to_string(), "engine_version": engine_version, "message": sentence}));
    Err(ProjectRefusal { said: sentence, ..ProjectRefusal::new(crate::utils::CLI_FILE_VERSION_NOT_SUPPORTED, &detail) })
}

fn printer_model_of(config: &DynamicPrintConfig) -> String {
    use crate::config::ConfigOptionResolver;
    config.option("printer_model").and_then(|opt| opt.single_value_any()?.downcast_ref::<String>().cloned()).unwrap_or_default()
}

/// src/cli_load_project_archive.cpp:752-794 `check_project_substitutions`: with `--slice`, a setting whose word this engine has
/// no meaning for is a different print from the one the file states, so the file is refused.
pub(super) fn unknown_values(substitutions: &ConfigSubstitutionContext) -> Vec<UnknownValue> {
    let mut unknown = Vec::new();
    for sub in &substitutions.substitutions {
        let Some(def) = sub.opt_def.filter(|def| matches!(def.r#type, ConfigOptionType::CoEnum | ConfigOptionType::CoEnums)) else { continue };
        // `enum_keys_map` is a std::map: its names in order.
        let allowed: Vec<&String> = def.enum_keys_map.as_ref().map(|map| map.keys().collect::<std::collections::BTreeSet<_>>()).into_iter().flatten().collect();
        let allowed = allowed.iter().map(|name| name.as_str()).collect::<Vec<_>>().join(", ");
        let (key, value) = (&def.opt_key, &sub.old_value);
        let said = if key == "ensure_vertical_shell_thickness" && value == "partial" {
            format!(
                "'ensure_vertical_shell_thickness' is 'partial', BambuStudio's skip-one-shell-pass mode, which this engine has no value for \
                 (its values: {allowed}); pick the shell coverage you want, e.g. ensure_all for BambuStudio's 'enabled'"
            )
        } else {
            format!("'{key}' is '{value}', which this engine does not have (its values: {allowed})")
        };
        unknown.push(UnknownValue { said, item: json!({"opt_key": key, "value": value, "allowed": allowed}) });
    }
    unknown
}

/// src/cli_project_load.cpp:46-52 `project_load_tower_positions_per_plate`: a plate the list of the towers' positions does not
/// hold has the first plate's.
pub(super) fn tower_positions_per_plate(config: &mut DynamicPrintConfig, plate_count: usize) {
    use crate::config::ConfigOptionFloats;
    for key in ["wipe_tower_x", "wipe_tower_y"] {
        let opt = config.option_mut(key, false).ok().flatten().and_then(|opt| opt.as_any_mut().downcast_mut::<ConfigOptionFloats>());
        if let Some(opt) = opt.filter(|opt| !opt.values.is_empty() && opt.values.len() < plate_count) {
            opt.values.resize(plate_count, opt.values[0]);
        }
    }
}
