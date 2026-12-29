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
