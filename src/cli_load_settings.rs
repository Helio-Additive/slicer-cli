//! `--load-settings`, `--load-filaments` and the `--uptodate` family: the official command lines' settings merge
//! (cli_load_settings.cpp).
//!
//! The settings loaded so far (the official `m_print_config`) take the values of the files given on the command line, key by
//! key: a machine and a process, one file per filament, or the newest system presets of the same names. The process must
//! suit the printer, what changed is recorded for the exported project, and the flush volumes are computed again when the
//! filament colours or the nozzles change.

use crate::cli_named_presets::{is_bambu, is_orca, is_snapmaker, strings, text};
use crate::cli_nozzle_diameter::{atof, default_filament_nozzle_diameter, filament_preset_nozzle_diameter, filament_supported_diameters};
use crate::desktop_presets::{desktop_printer_switch_process, desktop_printer_vendor, load_bundled_system_preset, own_over_parents};
use libslic3r::app_slice::{emit_event, PrinterShape, ProjectMerge};
use libslic3r::config::{
    escape_strings_cstyle, nlohmann_json, unescape_strings_cstyle, CfgResult, ConfigBase, ConfigOption, ConfigOptionBool, ConfigOptionResolver,
    ConfigOptionString, ConfigOptionStrings, ConfigurationError, ForwardCompatibilitySubstitutionRule,
};
use libslic3r::engine::engine;
use libslic3r::print_config::config_def::{self, DynamicPrintConfig};
use libslic3r::utils::{
    format_diameter_to_str_default as format_diameter_to_str, CLI_3MF_NEW_MACHINE_NOT_SUPPORTED, CLI_CONFIG_FILE_ERROR, CLI_FILE_NOTFOUND,
    CLI_INVALID_PARAMS, CLI_MODIFIED_PARAMS_TO_PRINTER, CLI_PROCESS_NOT_COMPATIBLE,
};
use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

mod downward;
pub(crate) use downward::load_downward_printers;
mod filament_remap;
mod flush_volumes;
pub(crate) use flush_volumes::auto_calc_flushing_volumes;
use flush_volumes::merge_filament_colours_and_flush_volumes;

/// `StepResult` that failed: the `CLI_*` code and the sentence.
#[derive(Debug)]
pub(crate) struct StepError {
    pub code: i32,
    pub message: String,
}

pub(crate) type StepResult<T = ()> = Result<T, StepError>;

pub(crate) fn fail<T>(code: i32, message: impl Into<String>) -> StepResult<T> {
    Err(StepError { code, message: message.into() })
}

impl From<ConfigurationError> for StepError {
    fn from(e: ConfigurationError) -> Self {
        Self { code: CLI_CONFIG_FILE_ERROR, message: e.to_string() }
    }
}

/// The official options this step reads (cli_options.hpp `CliOptions::cli`, `given_flag`).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(crate) struct MergeFlags {
    pub load_settings: Vec<String>,
    pub load_filaments: Vec<String>,
    pub uptodate_settings: Vec<String>,
    pub uptodate_filaments: Vec<String>,
    pub uptodate: Option<bool>,
    pub load_defaultfila: Option<bool>,
    pub switch_process: Option<bool>,
    pub skip_modified_gcodes: Option<bool>,
    pub enable_timelapse: Option<bool>,
    pub old_to_new_filament_map: Vec<i32>,
    /// Which of the four lists of files were given at all.
    pub given_lists: bool,
    /// `--printer-preset` on a project 3MF: the merge carries the switch.
    pub preset_switch: bool,
    /// `--estimate-mode`, of the Bambu Studio engine.
    pub estimate_mode: bool,
}

impl MergeFlags {
    /// cli_load_settings.cpp:748-759 `wants_settings_merge`
    pub fn wants_settings_merge(&self, extra: &DynamicPrintConfig) -> bool {
        self.given_lists || self.uptodate.is_some() || self.load_defaultfila.is_some() || extra.has("filament_colour") || self.preset_switch || self.estimate_mode
    }
}

/// `option<ConfigOptionVector<T>>(key)->values`: the enums are `i32`, the bools `u8`.
pub(super) fn vals<'a, T: 'static>(config: &'a DynamicPrintConfig, key: &str) -> Option<&'a Vec<T>> {
    config.option(key)?.vector_values_any()?.downcast_ref()
}

/// `option<ConfigOptionVector<T>>(key, true)->values`
pub(super) fn vals_mut<'a, T: 'static>(config: &'a mut DynamicPrintConfig, key: &str) -> CfgResult<&'a mut Vec<T>> {
    let values = config.option_mut(key, true)?.and_then(|opt| opt.vector_values_any_mut()?.downcast_mut());
    values.ok_or_else(|| ConfigurationError::new(format!("{key}: conversion to a wrong type")))
}

/// `ConfigOptionVector::get_at`: the first value past the end of the list.
pub(super) fn get_at<T: Copy>(values: &[T], i: usize) -> Option<T> {
    values.get(i).or(values.first()).copied()
}

/// `option<ConfigOptionBool>(key)->value`
pub(super) fn bool_value(config: &DynamicPrintConfig, key: &str) -> Option<bool> {
    config.option(key)?.single_value_any()?.downcast_ref().copied()
}

/// `option<ConfigOptionFloat>(key)->value`
pub(super) fn float_value(config: &DynamicPrintConfig, key: &str) -> Option<f64> {
    config.option(key)?.single_value_any()?.downcast_ref().copied()
}

/// `config.set(key, value, true)`
pub(super) fn set_text(config: &mut DynamicPrintConfig, key: &str, value: &str) {
    config.set_key_value(key, Box::new(ConfigOptionString::with_value(value.to_owned())));
}

fn set_bool(config: &mut DynamicPrintConfig, key: &str, value: bool) {
    config.set_key_value(key, Box::new(ConfigOptionBool::with_value(value)));
}

fn set_strings(config: &mut DynamicPrintConfig, key: &str, values: Vec<String>) {
    config.set_key_value(key, Box::new(ConfigOptionStrings::from_values(values)));
}

/// `unescape_strings_cstyle(text, keys)` of a list of keys.
pub(super) fn unescaped(text: &str) -> Vec<String> {
    let mut keys = Vec::new();
    unescape_strings_cstyle(text, &mut keys);
    keys
}

/// `different_settings[i] = value`; past the end the C++ writes into the list's spare storage, which nothing reads.
fn set_entry(values: &mut [String], i: usize, value: String) {
    if let Some(entry) = values.get_mut(i) {
        *entry = value;
    }
}

/// The two lists with one entry per preset, by reference into the settings as the C++ holds them.
pub(super) const DIFFERENT_SETTINGS: &str = "different_settings_to_system";
pub(super) const INHERITS_GROUP: &str = "inherits_group";

/// B 682-683 / O 545-546
pub(super) const GCODES_KEY_SET: [&str; 12] = [
    "filament_end_gcode", "filament_start_gcode", "change_filament_gcode", "layer_change_gcode", "machine_end_gcode", "machine_pause_gcode",
    "machine_start_gcode", "template_custom_gcode", "printing_by_object_gcode", "before_layer_change_gcode", "time_lapse_gcode",
    "wrapping_detection_gcode",
];

/// The kinds of settings file (`Preset::Type` and the word the files use).
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum FileKind {
    Machine,
    Process,
    Filament,
}

/// The engine's lists of settings with one value per extruder variant; Snapmaker Orca has none (cli_load_settings.cpp:62-73).
pub(super) mod with_variant {
    use super::*;
    use libslic3r_orca::print_config::variants;

    fn of(bambu: &BTreeSet<String>, orca: &BTreeSet<&'static str>) -> BTreeSet<String> {
        if is_bambu() {
            bambu.clone()
        } else if is_orca() {
            orca.iter().map(|key| (*key).to_owned()).collect()
        } else {
            BTreeSet::new()
        }
    }
    pub fn print() -> BTreeSet<String> {
        of(&config_def::print_options_with_variant, &variants::PRINT_OPTIONS_WITH_VARIANT)
    }
    pub fn filament() -> BTreeSet<String> {
        of(&config_def::filament_options_with_variant, &variants::FILAMENT_OPTIONS_WITH_VARIANT)
    }
    pub fn printer_1() -> BTreeSet<String> {
        of(&config_def::printer_options_with_variant_1, &variants::PRINTER_OPTIONS_WITH_VARIANT_1)
    }
    pub fn printer_2() -> BTreeSet<String> {
        of(&config_def::printer_options_with_variant_2, &variants::PRINTER_OPTIONS_WITH_VARIANT_2)
    }
}

/// `get_extruder_variant_string`, of the enums' numbers
fn get_extruder_variant_string(extruder_type: i32, nozzle_volume_type: i32) -> String {
    use libslic3r::print_config::enums::{ExtruderType, NozzleVolumeType};
    if is_bambu() {
        return config_def::get_extruder_variant_string(ExtruderType::from_i32(extruder_type), NozzleVolumeType::from_i32(nozzle_volume_type));
    }
    libslic3r_orca::print_config::get_extruder_variant_string(extruder_type, nozzle_volume_type)
}

/// cli_load_settings.cpp:90-108 `load_default_gcodes_to_config`: every G-code key present, empty when the file has none.
pub(super) fn load_default_gcodes_to_config(config: &mut DynamicPrintConfig, kind: FileKind) -> CfgResult<()> {
    if config.keys().is_empty() {
        return Ok(());
    }
    match kind {
        FileKind::Machine => {
            for key in GCODES_KEY_SET.iter().filter(|key| !key.starts_with("filament_")) {
                config.option_mut(key, true)?;
            }
        }
        FileKind::Filament => {
            for key in ["filament_start_gcode", "filament_end_gcode"] {
                let values = vals_mut::<String>(config, key)?;
                if values.is_empty() {
                    values.push(String::new());
                }
            }
        }
        FileKind::Process => {}
    }
    Ok(())
}

/// A settings file as read, with what it says of itself.
#[derive(Clone, Default)]
pub(super) struct SettingsFile {
    pub config: DynamicPrintConfig,
    pub r#type: String,
    pub name: String,
    pub filament_id: String,
    pub from: String,
}

impl SettingsFile {
    pub fn is_user(&self) -> bool {
        self.from == "User" || self.from == "user"
    }
}

/// cli_load_settings.cpp:130-209 `load_config_file`: a settings file with its type, name, filament id and origin; "system" or
/// "User" only.
fn load_config_file(file: &str) -> StepResult<SettingsFile> {
    if !Path::new(file).exists() {
        return fail(CLI_FILE_NOTFOUND, format!("cannot find the settings file {file}"));
    }
    let mut out = SettingsFile { config: DynamicPrintConfig::new(), ..Default::default() };
    let mut key_values = BTreeMap::new();
    let mut reason = String::new();
    let loading_failed = |e: ConfigurationError| StepError { code: CLI_CONFIG_FILE_ERROR, message: format!("loading {file} failed: {e}") };
    let config = &mut out.config;
    let substitutions = config.load_from_json(file, ForwardCompatibilitySubstitutionRule::Enable, &mut key_values, &mut reason);
    if is_snapmaker() {
        // The flow-type words of Bambu Studio and OrcaSlicer, read as this engine's.
        let mut context = libslic3r::config::ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::Enable);
        context.substitutions = substitutions;
        for converted in engine().convert_flow_type_spelling(config, &mut context) {
            emit_event(&json!({"event": "config_normalized", "tag": "FlowTypeSpellingConverted", "source": file, "opt_key": converted.key,
                "old_value": converted.old_value, "new_value": converted.new_value, "message": converted.message}));
        }
    }
    if !reason.is_empty() {
        return fail(CLI_CONFIG_FILE_ERROR, format!("cannot load settings from {file}: {reason}"));
    }
    let mut stated = |key: &str| key_values.remove(key).unwrap_or_default();
    (out.name, out.from, out.r#type) = (stated("name"), stated("from"), stated("type"));
    // An empty "from" is an ordinary settings file, a person's: the desktop's own export writes it that way.
    if !["", "system", "User", "user"].contains(&out.from.as_str()) {
        return fail(
            CLI_CONFIG_FILE_ERROR,
            format!("{file} says it is from '{}'; a settings file must be from \"system\" or \"User\"", out.from),
        );
    }
    if out.r#type == "filament" {
        out.filament_id = stated("filament_id");
    } else if !["", "machine", "process"].contains(&out.r#type.as_str()) {
        return fail(
            CLI_CONFIG_FILE_ERROR,
            format!("{file} is of type '{}'; a settings file is a machine, process or filament", out.r#type),
        );
    }
    // Snapmaker's normalize_fdm range-checks wipe_tower_filament against nozzle_diameter without testing that the file has
    // one, so the value is held out of that one call (185-203).
    let mut held = None;
    if is_snapmaker() && config.has("wipe_tower_filament") && !config.has("nozzle_diameter") {
        held = config.option("wipe_tower_filament").map(|opt| opt.clone());
        config.erase("wipe_tower_filament");
    }
    engine().normalize_fdm(config).map_err(loading_failed)?;
    if let Some(held) = held {
        config.set_key_value("wipe_tower_filament", held);
    }
    Ok(out)
}

/// `resources_dir()`: the folder this engine's libslic3r reads (`configure_engine_resources`); empty when there is none.
fn resources_dir() -> String {
    libslic3r::utils::resources_dir().to_string_lossy().into_owned()
}

/// cli_load_settings.cpp:200-203 `full_preset_path`
pub(super) fn full_preset_path(folder: &str, name: &str) -> String {
    format!("{}/profiles/BBL/{folder}/{name}.json", resources_dir())
}

/// cli_load_settings.cpp:212-227 `config_type_from_keys`: the kind of a file that states none: the keys only one kind of
/// preset carries.
fn config_type_from_keys(config: &DynamicPrintConfig) -> &'static str {
    const KEYS: [(&str, &[&str]); 3] = [
        ("machine", &["printer_model", "printer_settings_id", "printable_area", "nozzle_diameter", "machine_start_gcode", "printer_variant"]),
        ("filament", &["filament_type", "filament_settings_id", "nozzle_temperature", "filament_diameter", "filament_flow_ratio"]),
        ("process", &["print_settings_id", "layer_height", "wall_loops", "sparse_infill_density"]),
    ];
    KEYS.iter().find(|(_, keys)| keys.iter().any(|key| config.has(key))).map_or("", |(kind, _)| kind)
}

/// cli_load_settings.cpp:246-285 `process_file_own_changes`: the settings a process file changes itself. The maker's changes
/// do not stay over these.
fn process_file_own_changes(file: &str, config: &DynamicPrintConfig, config_from: &str) -> String {
    const ABOUT_THE_FILE: [&str; 16] = [
        "name", "inherits", "from", "type", "version", "setting_id", "instantiation", "is_custom_defined", "description",
        "print_settings_id", "different_settings_to_system", "compatible_printers", "compatible_printers_condition", "filament_id",
        "base_id", "renamed_from",
    ];
    let mut keys = vals::<String>(config, DIFFERENT_SETTINGS).and_then(|own| own.first()).map(|own| unescaped(own)).unwrap_or_default();
    if config_from != "system" {
        let doc = std::fs::read(file).ok().and_then(|text| nlohmann_json::parse(&text).ok());
        let stated: BTreeMap<String, Value> = match doc {
            Some(Value::Object(map)) => map.into_iter().collect(),
            _ => BTreeMap::new(),
        };
        for (mut key, value) in stated {
            // A setting under an old name is read under its new one, as the loader reads it.
            let mut value = value.as_str().map_or_else(|| value.to_string(), str::to_owned);
            engine().handle_legacy(&mut key, &mut value);
            if !key.is_empty() && !ABOUT_THE_FILE.contains(&key.as_str()) && config.has(&key) && !keys.contains(&key) {
                keys.push(key);
            }
        }
    }
    keys.retain(|key| !key.is_empty());
    escape_strings_cstyle(&keys)
}

/// cli_load_settings.cpp:288-353 `load_settings_file`: a settings file with the presets it inherits, out of this engine's
/// bundled profiles or the person's own presets.
pub(super) fn load_settings_file(profiles_dir: &str, file: &str) -> StepResult<SettingsFile> {
    let mut read = load_config_file(file)?;
    if read.from.is_empty() {
        read.from = "User".to_owned();
    }
    if read.r#type.is_empty() {
        read.r#type = config_type_from_keys(&read.config).to_owned();
        if read.r#type.is_empty() {
            return fail(
                CLI_CONFIG_FILE_ERROR,
                format!(
                    "{file} says no \"type\"; a settings file is a machine, process or filament. Add a \"type\" to the file, or give it with \
                     the flag that matches it (--machine, --process, --filament, --load-settings, --load-filaments)"
                ),
            );
        }
    }
    let parent = text(&read.config, "inherits");
    if parent.is_empty() || own_over_parents(Path::new(profiles_dir), &read.r#type, &parent, Path::new(file), &mut read.config)? {
        return Ok(read);
    }
    if read.from != "system" {
        // A user file whose parent is not in this engine's profiles: the parent is one of the person's own presets, or the
        // file is refused.
        let Some(mut full) = crate::cli_user_presets::preset_full_config(&read.r#type, &parent) else {
            return fail(CLI_CONFIG_FILE_ERROR, crate::cli_user_presets::missing_parent_sentence(file, &read.name, &parent));
        };
        full.apply(&read.config, true)?;
        read.config = full;
        return Ok(read);
    }
    let flag = match read.r#type.as_str() {
        "filament" => "--filament-preset",
        "process" => "--process-preset",
        _ => "--printer-preset",
    };
    fail(CLI_CONFIG_FILE_ERROR, format!("{file} is a partial preset that inherits '{parent}'; pass {flag} \"{}\" instead", read.name))
}

/// cli_load_settings.cpp:326-337 `printer_model_id_for`: the printer model id of a machine file's printer_model, from
/// machine_full.
fn printer_model_id_for(printer_model: &str) -> String {
    if printer_model.is_empty() {
        return String::new();
    }
    let doc = std::fs::read(full_preset_path("machine_full", printer_model)).ok().and_then(|text| nlohmann_json::parse(&text).ok());
    let doc = doc.as_ref().and_then(Value::as_object);
    let id = doc.and_then(|doc| doc.iter().find(|(key, _)| key.eq_ignore_ascii_case("model_id"))?.1.as_str());
    id.unwrap_or_default().to_owned()
}

/// cli_load_settings.cpp:341-383 `compute_variant_index` (B 3098-3138; O 2634-2675): the project's variant each new one is,
/// and whether their number changes. Not on Snapmaker Orca.
fn compute_variant_index(
    full_config: &DynamicPrintConfig, new_config: &DynamicPrintConfig, id_name: &str, variant_name: &str, new_index: &mut Vec<i32>,
    count_changed: &mut bool,
) {
    if is_snapmaker() {
        return;
    }
    let (Some(new_variants), Some(new_ids)) = (vals::<String>(new_config, variant_name), vals::<i32>(new_config, id_name)) else {
        *count_changed = false;
        return;
    };
    // A settings file may state one extruder id for several variants.
    let new_id_at = |i: usize| get_at(new_ids, i).unwrap_or(-1);
    *new_index = vec![-1; new_variants.len()];
    let current = vals::<String>(full_config, variant_name).zip(vals::<i32>(full_config, id_name));
    if let Some((variants, ids)) = current {
        if variants.len() != ids.len() {
            *count_changed = false;
            return;
        }
        *count_changed = variants.len() != new_variants.len();
    } else {
        *count_changed = new_variants.len() != 1;
    }
    for (i, (index, variant)) in new_index.iter_mut().zip(new_variants).enumerate() {
        match current.filter(|(variants, _)| !variants.is_empty()) {
            Some((variants, ids)) => {
                if let Some(j) = variants.iter().zip(ids).position(|(v, id)| v == variant && *id == new_id_at(i)) {
                    *index = j as i32;
                }
            }
            None if variant == "Direct Drive Standard" && new_id_at(i) == 1 => *index = 0,
            None => {}
        }
    }
}

/// Which of a preset's keys [`update_full_config`] leaves as the project has them.
#[derive(Default)]
struct KeepKeys {
    variant_count_changed: bool,
    key_set_1: BTreeSet<String>,
    key_set_2: BTreeSet<String>,
    variant_index: Vec<i32>,
    update_all: bool,
    skip_gcodes: bool,
}

/// cli_load_settings.cpp:386-452 `update_full_config` (B 3141-3205; O 2677-2740): the preset's settings into the project's, but
/// for the keys in `diff_key_sets`.
fn update_full_config(
    full_config: &mut DynamicPrintConfig, config: &DynamicPrintConfig, diff_key_sets: &mut BTreeSet<String>, keep: &KeepKeys, what: &str,
) -> StepResult {
    const NOT_SETTINGS: [&str; 11] = [
        "compatible_prints", "compatible_printers", "model_id", "inherits", "dev_model_name", "name", "from", "type", "version", "setting_id",
        "instantiation",
    ];
    for key in config.keys() {
        let Some(source) = config.option(&key) else { return fail(CLI_CONFIG_FILE_ERROR, what) };
        if !keep.update_all && diff_key_sets.contains(&key) {
            if keep.skip_gcodes && GCODES_KEY_SET.contains(&key.as_str()) {
                diff_key_sets.remove(&key);
            } else {
                let stride = if !keep.variant_count_changed || is_snapmaker() {
                    0
                } else if keep.key_set_1.contains(&key) {
                    1
                } else if keep.key_set_2.contains(&key) {
                    2
                } else {
                    0
                };
                if stride == 0 {
                    continue;
                }
                if let Some(dest) = full_config.option_mut(&key, true)?.and_then(|opt| opt.as_vector_base_mut()) {
                    dest.set_with_restore(source, &mut keep.variant_index.clone(), stride)?;
                }
                if is_bambu() {
                    continue;
                }
            }
        }
        if NOT_SETTINGS.contains(&key.as_str()) {
            continue;
        }
        let Some(dest) = full_config.option_mut(&key, true)? else { return fail(CLI_CONFIG_FILE_ERROR, what) };
        dest.set(source)?;
    }
    Ok(())
}

/// cli_load_settings.cpp:480-541 `merge_flow_variant_group` (Snapmaker Orca): one loaded filament's flow-variant options, a
/// group as long as its filament_flow_support list; the groups after it move along.
fn merge_flow_variant_group(
    project: &mut DynamicPrintConfig, filament: &DynamicPrintConfig, index: usize, filament_count: usize, copy: &BTreeSet<String>,
) -> CfgResult<()> {
    let mut steps = vec![1usize; filament_count];
    for (step, size) in steps.iter_mut().zip(vals::<i32>(project, "filament_flow_step_size").into_iter().flatten()) {
        *step = (*size).max(1) as usize;
    }
    let start: usize = steps[..index].iter().sum();
    let old_step = steps[index];
    // As long as the filament_flow_support the slot ends up with.
    let mut new_step = old_step;
    if copy.contains("filament_flow_support") {
        new_step = vals::<String>(filament, "filament_flow_support").map_or(1, |support| support.len().max(1));
    }
    for key in project.keys() {
        if !libslic3r_snapmaker::print_config::flow_variant::is_filament_flow_variant_option(&key) && key != "filament_flow_support" {
            continue;
        }
        let Some(option) = project.option_mut(&key, false)? else { continue };
        let old = option.clone();
        let Some(dst) = option.as_vector_base_mut().filter(|dst| dst.size() != 0) else { continue };
        let old_size = dst.size();
        let tail = old_size.saturating_sub(start + old_step);
        dst.resize(start + new_step + tail, Some(&*old))?;
        let src = if copy.contains(&key) { filament.option(&key) } else { None };
        let src = src.and_then(|src| Some((src, src.as_vector_base()?.size()))).filter(|(_, size)| *size > 0);
        for k in 0..new_step {
            if let Some((src, size)) = src {
                dst.set_at(src, start + k, if k < size { k } else { 0 })?;
            } else if start < old_size {
                let from = start + k.min(old_step - 1);
                dst.set_at(&*old, start + k, if from < old_size { from } else { start })?;
            }
        }
        for j in 0..tail {
            dst.set_at(&*old, start + new_step + j, start + old_step + j)?;
        }
    }
    let sizes = vals_mut::<i32>(project, "filament_flow_step_size")?;
    sizes.resize(filament_count, 1);
    sizes[index] = new_step as i32;
    Ok(())
}

/// cli_load_settings.cpp:608-620 `nozzle_volume_types_per_nozzle` (OrcaSlicer): the settings' own types when they hold any,
/// else the printer's defaults.
fn nozzle_volume_types_per_nozzle(config: &DynamicPrintConfig, nozzle_count: usize) -> Vec<i32> {
    let types = |key| vals::<i32>(config, key).filter(|types| !types.is_empty());
    let types = types("nozzle_volume_type").or_else(|| types("default_nozzle_volume_type"));
    (0..nozzle_count).map(|i| types.and_then(|types| get_at(types, i)).unwrap_or(0)).collect()
}

/// cli_load_settings.hpp `ProjectFacts`: what the merge reads from a Bambu-made 3MF's own settings.
#[derive(Clone, Default)]
pub(crate) struct ProjectFacts {
    pub is_bbl_3mf: bool,
    pub current_printer_name: String,
    pub current_process_name: String,
    pub current_printer_system_name: String,
    pub current_process_system_name: String,
    pub current_filaments_name: Vec<String>,
    pub current_filaments_system_name: Vec<String>,
    pub converted_filaments_system_name: Vec<String>,
    pub current_extruder_count: usize,
    pub current_print_variant_count: usize,
    pub current_is_multi_extruder: bool,
    pub current_nozzle_volume_type: Vec<i32>,
    pub upward_compatible_printers: Vec<String>,
    pub current_print_compatible_printers: Vec<String>,
    pub current_different_settings: Vec<String>,
    pub old_printable_width: i32,
    pub old_printable_depth: i32,
    pub old_printable_height: i32,
    pub filament_count: usize,
    pub current_printer_model: String,
}

impl ProjectFacts {
    /// The facts of a run whose input is no project.
    pub fn of_model_files() -> Self {
        Self { current_extruder_count: 1, current_print_variant_count: 1, ..Self::default() }
    }

    /// cli_load_settings.cpp:638-741 `read_project_facts`, the ones the merge reads.
    pub fn read(config: &DynamicPrintConfig) -> CfgResult<Self> {
        let mut f = Self::of_model_files();
        f.is_bbl_3mf = true;
        f.current_printer_name = text(config, "printer_settings_id");
        f.current_printer_model = text(config, "printer_model");
        f.current_process_name = text(config, "print_settings_id");
        f.current_filaments_name = strings(config, "filament_settings_id");
        if let Some(nozzles) = vals::<f64>(config, "nozzle_diameter") {
            f.current_extruder_count = nozzles.len();
        }
        if let Some(variants) = vals::<String>(config, "print_extruder_variant").filter(|_| !is_snapmaker()) {
            f.current_print_variant_count = variants.len();
        }
        f.current_is_multi_extruder = f.current_extruder_count > 1;
        f.current_nozzle_volume_type = if is_orca() {
            nozzle_volume_types_per_nozzle(config, f.current_extruder_count)
        } else {
            vals::<i32>(config, "nozzle_volume_type").cloned().unwrap_or_default()
        };
        let named = |system: &str, own: &str| if system.is_empty() { own.to_owned() } else { system.to_owned() };
        f.current_printer_system_name = f.current_printer_name.clone();
        f.current_process_system_name = f.current_process_name.clone();
        f.current_filaments_system_name = f.current_filaments_name.clone();
        if let Some([process, filaments @ .., printer]) = vals::<String>(config, INHERITS_GROUP).map(Vec::as_slice) {
            f.current_printer_system_name = named(printer, &f.current_printer_name);
            f.current_process_system_name = named(process, &f.current_process_name);
            if is_orca() {
                let (size, count) = (filaments.len() + 2, f.current_filaments_name.len());
                if size != count + 2 {
                    eprintln!("Warning: inherits_group has {size} entries, expected {} for {count} filaments", count + 2);
                }
                for (name, system) in f.current_filaments_system_name.iter_mut().zip(filaments).filter(|(_, system)| !system.is_empty()) {
                    name.clone_from(system);
                }
            } else {
                let own = |i: usize| f.current_filaments_name.get(i).map_or("", String::as_str);
                f.current_filaments_system_name = filaments.iter().enumerate().map(|(i, system)| named(system, own(i))).collect();
            }
        }
        f.filament_count = f.current_filaments_name.len();
        f.converted_filaments_system_name = f.current_filaments_system_name.clone();
        if is_bambu() {
            // B 2042-2046: the system filament names converted to the printer's naming.
            for name in f.converted_filaments_system_name.iter_mut().take(f.filament_count) {
                libslic3r::preset_bundle::convert_filament_preset_name(&f.current_printer_system_name, name)?;
            }
        }
        f.upward_compatible_printers = strings(config, "upward_compatible_machine");
        f.current_print_compatible_printers = strings(config, "print_compatible_printers");
        f.current_different_settings = strings(config, DIFFERENT_SETTINGS);
        (f.old_printable_width, f.old_printable_depth) = printable_size(config);
        f.old_printable_height = float_value(config, "printable_height").unwrap_or(0.) as i32;
        Ok(f)
    }
}

/// cli_load_settings.hpp:36-52 `printable_area_width`, `printable_area_depth`; 0 for an area of fewer than four corners.
fn printable_size(config: &DynamicPrintConfig) -> (i32, i32) {
    let area = config.option("printable_area").and_then(|opt| opt.as_any().downcast_ref::<libslic3r::config::ConfigOptionPoints>());
    let Some(area) = area.map(|area| &area.values).filter(|area| area.len() >= 4) else { return (0, 0) };
    if is_orca() {
        let size = |of: fn(&libslic3r::geometry::Vec2d) -> f64| {
            let (min, max) = area.iter().map(of).fold((f64::MAX, f64::MIN), |(min, max), v| (min.min(v), max.max(v)));
            (max - min) as i32
        };
        return (size(|p| p.x), size(|p| p.y));
    }
    ((area[2].x - area[0].x) as i32, (area[2].y - area[0].y) as i32)
}

/// The `old_*` of `ProjectFacts` (cli_load_settings.cpp:715-740), of any settings.
fn printer_shape(config: &DynamicPrintConfig) -> PrinterShape {
    let (width, depth) = printable_size(config);
    let exclude = config.option("bed_exclude_area").and_then(|opt| opt.as_any().downcast_ref::<libslic3r::config::ConfigOptionPoints>());
    PrinterShape {
        width,
        depth,
        height: float_value(config, "printable_height").unwrap_or(0.) as i32,
        exclude_area: exclude.map(|area| area.values.clone()).unwrap_or_default(),
    }
}

/// What result.json's "process_switch" reports of `--switch-process` (cli_load_settings.hpp, CLIUtils.hpp 45-66).
#[derive(Clone, Default)]
pub(crate) struct ProcessSwitch {
    pub enabled: bool,
    pub from: String,
    pub to: String,
    pub reason: String,
    pub kept_keys: Vec<String>,
    /// The new-to-old variant index the object settings are mapped by.
    pub variant_index: Vec<i32>,
}

/// cli_result_json.cpp:327-345: result.json's "process_switch", written whenever `--switch-process` is on.
pub(crate) fn record_process_switch(switch: &ProcessSwitch, switched: bool) {
    // A run that merged no settings had no printer switch.
    let reason = if switch.enabled { switch.reason.as_str() } else { "not_bbl_3mf" };
    libslic3r::app_slice::record_process_switch(json!({"enabled": true, "switched": switched, "from": switch.from, "to": switch.to,
        "reason": reason, "kept_keys": switch.kept_keys}));
}

/// cli_load_settings.hpp `SettingsMerge`: what the merge decided, for the steps after it.
#[derive(Default)]
pub(crate) struct SettingsMerge {
    pub machine_switch: bool,
    pub printer_changed: bool,
    pub maker_settings_kept: Vec<String>,
    pub maker_settings_not_kept: Vec<String>,
    pub maker_values_not_kept: BTreeMap<String, String>,
    pub disable_wipe_tower_after_mapping: bool,
    pub new_extruder_count: usize,
    pub new_printer_variant_count: usize,
    pub current_print_extruder_variants: Vec<String>,
    pub new_printer_extruder_variants: Vec<String>,
    /// Set by the caller: whether the settings loaded before the merge carry filament_colour.
    pub project_has_filament_colour: bool,
    /// `--switch-process` (Bambu Studio)
    pub process_switched: bool,
    pub process_switch: ProcessSwitch,
    /// `--old-to-new-filament-map`: the presets of the new filament list, with their names and ids.
    pub remap_new_filaments: Vec<(DynamicPrintConfig, String, String)>,
    pub new_printer_name: String,
    pub new_printer_system_name: String,
    pub exported: MergedForExport,
}

/// The members of `SettingsMerge` that only the exported project reads.
#[derive(Clone, Default)]
pub(crate) struct MergedForExport {
    /// The model id of the printer the settings files name.
    pub printer_model_id: String,
    /// `new_preset`
    pub auto_process: Option<AutoProcess>,
    /// `filament_color_changed`, `machine_switch` or `printer_changed`: no picture of the project shows the plate any more.
    pub changes_pictures: bool,
}

/// The "(auto)" process the project carries after a printer change.
#[derive(Clone)]
pub(crate) struct AutoProcess {
    /// The name of the project's own process.
    pub of: String,
    /// The new printer, which the process then suits.
    pub printer: String,
    /// Its settings, for a project that has no preset of that name of its own.
    pub config: DynamicPrintConfig,
}

/// `LoadedSettingsPresets`: the machine and process of `--load-settings`.
#[derive(Default)]
pub(super) struct LoadedSettingsPresets {
    profiles_dir: String,
    new_printer_name: String,
    new_printer_system_name: String,
    new_process_name: String,
    new_process_system_name: String,
    printer_model: String,
    printer_model_id: String,
    new_default_process_name: String,
    different_process_setting: String,
    /// The settings the brought process file says it changed itself, read for every input.
    brought_process_changes: String,
    new_printer_config_is_system: bool,
    new_process_config_is_system: bool,
    new_print_compatible_printers: Vec<String>,
    load_process_config: DynamicPrintConfig,
    load_machine_config: DynamicPrintConfig,
}

/// One filament of `--load-filaments`, and the number of the slot it fills, from 1.
#[derive(Clone)]
struct LoadedFilament {
    config: DynamicPrintConfig,
    id: String,
    name: String,
    inherit: String,
    index: usize,
}

/// `LoadedFilamentSettings`
#[derive(Default)]
pub(super) struct LoadedFilamentSettings {
    load_filament_count: usize,
    loaded: Vec<LoadedFilament>,
    set: BTreeSet<String>,
    disable_wipe_tower_after_mapping: bool,
    machine_nozzle_diameter: String,
    cli_has_map: bool,
}

/// `MergedExtruders`
#[derive(Default)]
pub(super) struct MergedExtruders {
    new_extruder_count: usize,
    new_printer_variant_count: usize,
    new_is_multi_extruder: bool,
    new_printer_extruder_variants: Vec<String>,
}

/// `PrinterCompatibility`
#[derive(Default)]
struct PrinterCompatibility {
    upward_compatible_printers: Vec<String>,
    current_print_compatible_printers: Vec<String>,
    fetch_compatible_values: bool,
    fetch_upward_values: bool,
    machine_switch: bool,
    printer_changed: bool,
    project_settings: bool,
    /// The printer changed to one with another number of extruders.
    tower_follows_printer: bool,
    process_switched: bool,
    maker_settings_kept: Vec<String>,
    maker_settings_not_kept: Vec<String>,
    maker_values_not_kept: BTreeMap<String, String>,
    current_process_full_config: DynamicPrintConfig,
    current_printer_full_config: DynamicPrintConfig,
}

/// cli_load_settings.cpp:782-815 `different_settings_to_parent` (OrcaSlicer): the keys a user preset changes against its
/// system parent; empty when the parent is no shipped preset.
fn different_settings_to_parent(profiles_dir: &str, kind: &str, resolved: &DynamicPrintConfig, parent_name: &str) -> CfgResult<String> {
    if parent_name.is_empty() {
        return Ok(String::new());
    }
    let Some(chain) = load_bundled_system_preset(Path::new(profiles_dir), kind, parent_name, None) else { return Ok(String::new()) };
    use libslic3r_orca::preset::{filament_options, print_options, printer_options};
    let options: Vec<String> = match kind {
        "machine" => printer_options().map(str::to_owned).collect(),
        "process" => print_options().map(str::to_owned).collect(),
        _ => filament_options().map(str::to_owned).collect(),
    };
    let mut parent = DynamicPrintConfig::new();
    parent.apply_only(&DynamicPrintConfig::full_print_config(), &options, true)?;
    parent.apply(&chain, true)?;
    // Preset bookkeeping, not settings; the compatible_* keys have columns of their own.
    const BOOKKEEPING: [&str; 8] = [
        "inherits", "compatible_printers", "compatible_prints", "compatible_printers_condition", "compatible_prints_condition",
        "print_settings_id", "filament_settings_id", "printer_settings_id",
    ];
    let keys: Vec<String> = resolved.diff(&parent)?.into_iter().filter(|key| !BOOKKEEPING.contains(&key.as_str())).collect();
    Ok(escape_strings_cstyle(&keys))
}

/// cli_load_settings.cpp:856-870 `retained_filament_count`: the filaments the run has when the project names none.
fn retained_filament_count(facts: &ProjectFacts, config: &DynamicPrintConfig, extra: &DynamicPrintConfig) -> usize {
    let mut count = facts.filament_count;
    if count == 0 {
        for key in ["filament_colour", "filament_settings_id", "filament_ids", "filament_type", "filament_diameter"] {
            count = count.max(config.option(key).and_then(|opt| opt.as_vector_base()).map_or(0, |values| values.size()));
        }
    }
    count.max(vals::<String>(extra, "filament_colour").map_or(0, Vec::len))
}

/// cli_load_settings.cpp:872-930 `read_machine_and_process_files`: one machine and one process at most.
fn read_machine_and_process_files(presets: &mut LoadedSettingsPresets, load_configs: &[String], is_bbl_3mf: bool) -> StepResult {
    for file in load_configs {
        let read = load_settings_file(&presets.profiles_dir, file)?;
        let is_system = read.from == "system";
        let mut config = read.config;
        let system_name = if is_system { read.name.clone() } else { text(&config, "inherits") };
        match read.r#type.as_str() {
            "machine" => {
                if !presets.new_printer_name.is_empty() {
                    return fail(
                        CLI_CONFIG_FILE_ERROR,
                        format!("--load-settings names two machine files; {file} is the second; give one machine file"),
                    );
                }
                presets.new_printer_name = read.name;
                presets.new_printer_system_name = system_name;
                presets.new_printer_config_is_system = is_system;
                set_text(&mut config, "printer_settings_id", &presets.new_printer_name);
                presets.printer_model = text(&config, "printer_model");
                config.option_mut("printer_model", true)?;
                presets.printer_model_id = printer_model_id_for(&presets.printer_model);
                if config.has("default_print_profile") {
                    presets.new_default_process_name = text(&config, "default_print_profile");
                }
                presets.load_machine_config = config;
            }
            "process" => {
                if !presets.new_process_name.is_empty() {
                    return fail(
                        CLI_CONFIG_FILE_ERROR,
                        format!("--load-settings names two process files; {file} is the second; give one process file"),
                    );
                }
                presets.new_process_name = read.name;
                presets.new_process_system_name = system_name;
                presets.new_process_config_is_system = is_system;
                set_text(&mut config, "print_settings_id", &presets.new_process_name);
                config.option_mut("compatible_printers", true)?;
                presets.new_print_compatible_printers = strings(&config, "compatible_printers");
                presets.brought_process_changes = process_file_own_changes(file, &config, &read.from);
                if !is_bbl_3mf && config.has(DIFFERENT_SETTINGS) {
                    if let Some(first) = strings(&config, DIFFERENT_SETTINGS).into_iter().next() {
                        presets.different_process_setting = first;
                    }
                    if is_bambu() {
                        config.erase(DIFFERENT_SETTINGS); // B 2390
                    }
                }
                presets.load_process_config = config;
            }
            _ => return fail(CLI_CONFIG_FILE_ERROR, format!("{file} is a filament file; give it with --load-filaments")),
        }
    }
    Ok(())
}

/// cli_load_settings.cpp:963-990: a user filament's per-variant values extended from its system parent in filament_full, then
/// its nil values filled from the parent, or from the option default without one (CLIUtils.cpp 463-489 at 7aff212).
fn resolve_user_filament(profiles_dir: &str, config: &mut DynamicPrintConfig, inherits: &str) -> StepResult {
    let mut parent = None;
    if !inherits.is_empty() {
        let path = full_preset_path("filament_full", inherits);
        if Path::new(&path).exists() {
            parent = load_settings_file(profiles_dir, &path).ok().filter(|read| read.r#type == "filament").map(|read| read.config);
        }
        if let Some(parent) = &parent {
            for key in with_variant::filament() {
                let option = config.option_mut(&key, false)?.and_then(|opt| opt.as_vector_base_mut());
                if let (Some(option), Some(parent)) = (option, parent.option(&key)) {
                    option.set_with_default(parent)?;
                }
            }
        }
    }
    crate::cli_utils::fill_nil_filament_values(config, parent.as_ref())?;
    Ok(())
}

/// A filament file of `--load-filaments` as a slot takes it: its settings, name, id and the parent of a user's.
fn read_filament_file(profiles_dir: &str, file: &str) -> StepResult<LoadedFilament> {
    let mut read = load_settings_file(profiles_dir, file)?;
    if read.r#type != "filament" {
        return fail(CLI_CONFIG_FILE_ERROR, format!("{file} is not a filament file; give it with --load-filaments"));
    }
    let mut inherit = String::new();
    if read.is_user() {
        read.config.option_mut("inherits", true)?;
        inherit = text(&read.config, "inherits");
        if is_bambu() {
            resolve_user_filament(profiles_dir, &mut read.config, &inherit)?; // B 2879 at 7aff212
        }
    }
    Ok(LoadedFilament { config: read.config, id: read.filament_id, name: read.name, inherit, index: 0 })
}

/// cli_load_settings.cpp:928-953 `load_estimate_filaments`: `--estimate-mode` with no --load-filaments takes each slot's filament for the
/// new machine from filament_full (B 2408-2444). Without that folder no preset is found, so the step refuses as the official does.
fn load_estimate_filaments(presets: &LoadedSettingsPresets, facts: &ProjectFacts) -> StepResult<Vec<String>> {
    let default = strings(&presets.load_machine_config, "default_filament_profile").into_iter().next().unwrap_or_default();
    if default.split_once(" @BBL ").is_none_or(|(_, tag)| tag.is_empty()) {
        return fail(CLI_INVALID_PARAMS, "--estimate-mode needs --load-settings with a Bambu Lab machine file that names its default filament");
    }
    let folder = format!("{}/profiles/BBL/filament_full/", resources_dir());
    let of_slot = |name: &String| Some(format!("{folder}{name}.json")).filter(|path| Path::new(path).exists()).unwrap_or_default();
    Ok(facts.converted_filaments_system_name.iter().map(of_slot).collect())
}

/// cli_load_settings.cpp:955-1126 `read_filament_settings_files`: a slot with an empty name keeps the project's filament, or
/// takes the first file's with `--load-defaultfila`.
fn read_filament_settings_files(
    presets: &LoadedSettingsPresets, filaments: &mut LoadedFilamentSettings, facts: &ProjectFacts, config: &mut DynamicPrintConfig,
    extra: &mut DynamicPrintConfig, flags: &MergeFlags, load_filaments: &[String], use_first_fila_as_default: bool,
) -> StepResult {
    let profiles_dir = &presets.profiles_dir;
    const MAP: &str = "filament_diameter_map";
    if is_bambu() {
        // The nozzle diameter each filament prints with (B 2673-2690 at v02.09.01.70): the command line's map, else the
        // machine preset's diameter, --load-settings' machine before the project's.
        filaments.cli_has_map = extra.has(MAP);
        let either = |system: &String, own: &String| if system.is_empty() { own.clone() } else { system.clone() };
        filaments.machine_nozzle_diameter = if presets.new_printer_name.is_empty() {
            default_filament_nozzle_diameter(&either(&facts.current_printer_system_name, &facts.current_printer_name), config)
        } else {
            default_filament_nozzle_diameter(&either(&presets.new_printer_system_name, &presets.new_printer_name), &presets.load_machine_config)
        };
    }
    let mut default_filament = None;
    let mut default_filament_diameter = String::new();
    if use_first_fila_as_default {
        if let Some(file) = load_filaments.iter().find(|file| !file.is_empty()) {
            let filament = read_filament_file(profiles_dir, file)?;
            if is_bambu() {
                // B 2723-2725
                default_filament_diameter = if filaments.cli_has_map {
                    filament_preset_nozzle_diameter(&filament.name, &filament.config)
                } else {
                    filaments.machine_nozzle_diameter.clone()
                };
            }
            default_filament = Some(filament);
        } else if filaments.load_filament_count > 0 && flags.load_defaultfila.is_none() {
            // --estimate-mode filled this list itself, and this package has no filament_full folder.
            let default = strings(&presets.load_machine_config, "default_filament_profile").into_iter().next();
            let machine = default.map(|name| format!(" ({name})")).unwrap_or_default();
            return fail(
                CLI_CONFIG_FILE_ERROR,
                format!(
                    "--estimate-mode: this engine ships no filament_full profiles for the machine's default filament{machine}, so the temperatures \
                     cannot be estimated. Give the filaments with --load-filaments."
                ),
            );
        } else if filaments.load_filament_count > 0 {
            return fail(
                CLI_CONFIG_FILE_ERROR,
                "--load-defaultfila: none of the --load-filaments files could be loaded; check the paths given to --load-filaments",
            );
        }
    }
    let preserve_slot_diameters = flags.estimate_mode
        && config_def::supports_multi_nozzle_diameter_mode(&presets.load_machine_config)?
        && config_def::multi_nozzle_diameter_mode_enabled(&*config);
    // B 2738-2746: the map the slots are filled into; a project map missing or shorter than --load-filaments grows.
    let mut map = None;
    if is_bambu() {
        let count = filaments.load_filament_count;
        if !filaments.cli_has_map && !filaments.machine_nozzle_diameter.is_empty() && count > 0 {
            let map = vals_mut::<String>(config, MAP)?;
            map.resize(map.len().max(count), String::new());
        }
        let of = if filaments.cli_has_map { &mut *extra } else { &mut *config };
        map = if of.has(MAP) { Some(vals_mut::<String>(of, MAP)?) } else { None };
    }
    for (index, file) in load_filaments.iter().enumerate() {
        let mut slot = map.as_mut().and_then(|map| map.get_mut(index));
        let mut filament = if !file.is_empty() {
            let filament = read_filament_file(profiles_dir, file)?;
            // B 2802-2805: no command-line map, so the slot takes the machine's diameter, unless --estimate-mode keeps a multi-diameter
            // project's slot diameter that the loaded preset still supports (B 2768-2771, 2945-2955 at 7aff212).
            if let Some(slot) = slot.as_mut().filter(|_| !filaments.cli_has_map && !filaments.machine_nozzle_diameter.is_empty()) {
                let keep = preserve_slot_diameters
                    && !slot.contains(';')
                    && atof(slot) > 0.
                    && filament.config.has("compatible_printers")
                    && filament_supported_diameters(&strings(&filament.config, "compatible_printers")).contains(&format_diameter_to_str(atof(slot)));
                if !keep {
                    slot.clone_from(&filaments.machine_nozzle_diameter);
                }
            }
            filament
        } else if let Some(filament) = &default_filament {
            // B 2828-2840: an empty slot takes the default filament's diameter; with none known the slot stays empty.
            if let Some(slot) = slot.as_mut().filter(|_| !default_filament_diameter.is_empty()) {
                slot.clone_from(&default_filament_diameter);
            }
            filament.clone()
        } else {
            continue;
        };
        filament.index = index + 1;
        filaments.set.insert(filament.name.clone());
        filaments.loaded.push(filament);
    }
    if is_bambu() && extra.has(MAP) {
        // B 2846-2849: the filled command-line map replaces the project's.
        set_strings(config, MAP, strings(extra, MAP));
    }
    Ok(())
}

/// cli_load_settings.cpp:765-775 `uptodate_system_presets_missing`
fn uptodate_system_presets_missing() -> String {
    let resources_dir = resources_dir();
    format!(
        "--uptodate: this engine ships no machine_full, process_full or filament_full system presets ({resources_dir}/profiles), so the project's own \
         presets cannot be read and nothing is updated. Give the presets instead: --uptodate-settings <the project's machine file>;<the \
         project's process file>, and --uptodate-filaments <one file per filament, in the project's order>; or load other settings with \
         --load-settings/--load-filaments."
    )
}

/// cli_load_settings.cpp:1170-1345 `update_project_presets`: `--uptodate`, the project's own presets as this engine has them.
fn update_project_presets(
    presets: &mut LoadedSettingsPresets, filaments: &mut LoadedFilamentSettings, compatibility: &mut PrinterCompatibility,
    facts: &ProjectFacts, flags: &MergeFlags, filament_count: usize,
) -> StepResult {
    let profiles_dir = presets.profiles_dir.clone();
    if flags.uptodate != Some(true) {
        compatibility.fetch_upward_values = facts.is_bbl_3mf;
        compatibility.fetch_compatible_values = facts.is_bbl_3mf;
        return Ok(());
    }
    if !facts.is_bbl_3mf {
        return fail(
            CLI_INVALID_PARAMS,
            "--uptodate updates a Bambu Studio project to this engine's own system presets, and this input is not one. Give the settings to \
             load instead: --load-settings and --load-filaments, or the project's own presets with --uptodate-settings and \
             --uptodate-filaments.",
        );
    }
    // How many of the project's own system preset files this package has.
    let mut system_files_read = 0;
    let take_machine = |presets: &mut LoadedSettingsPresets, mut config: DynamicPrintConfig, name: &str| -> CfgResult<()> {
        set_text(&mut config, "printer_settings_id", name);
        config.option_mut("printer_model", true)?;
        presets.printer_model = text(&config, "printer_model");
        presets.printer_model_id = printer_model_id_for(&presets.printer_model);
        presets.load_machine_config = config;
        Ok(())
    };
    if !flags.uptodate_settings.is_empty() {
        for file in &flags.uptodate_settings {
            let mut read = load_settings_file(&profiles_dir, file)?;
            match read.r#type.as_str() {
                "machine" => {
                    if read.name != facts.current_printer_system_name {
                        return fail(
                            CLI_CONFIG_FILE_ERROR,
                            format!(
                                "--uptodate-settings: {file} is machine '{}', not the project's '{}'; give the project's own machine file",
                                read.name, facts.current_printer_system_name
                            ),
                        );
                    }
                    read.config.option_mut("upward_compatible_machine", true)?;
                    compatibility.upward_compatible_printers = strings(&read.config, "upward_compatible_machine");
                    if presets.new_printer_name.is_empty() && !facts.current_printer_system_name.is_empty() {
                        read.config.option_mut("printable_area", true)?;
                        let (width, depth) = printable_size(&read.config);
                        let height = float_value(&read.config, "printable_height").unwrap_or(0.) as i32;
                        if width > 0
                            && depth > 0
                            && height > 0
                            && (facts.old_printable_width > width || facts.old_printable_depth > depth || facts.old_printable_height > height)
                        {
                            return fail(
                                CLI_MODIFIED_PARAMS_TO_PRINTER,
                                format!(
                                    "Printer Settings: the printable size {{{}, {}, {}}} exceeds the default size.",
                                    facts.old_printable_width, facts.old_printable_depth, facts.old_printable_height
                                ),
                            );
                        }
                        take_machine(presets, read.config, &read.name)?;
                    }
                }
                "process" => {
                    if read.name != facts.current_process_system_name {
                        return fail(
                            CLI_CONFIG_FILE_ERROR,
                            format!(
                                "--uptodate-settings: {file} is process '{}', not the project's '{}'; give the project's own process file",
                                read.name, facts.current_process_system_name
                            ),
                        );
                    }
                    read.config.option_mut("compatible_printers", true)?;
                    compatibility.current_print_compatible_printers = strings(&read.config, "compatible_printers");
                    if presets.new_process_name.is_empty() && !facts.current_process_system_name.is_empty() {
                        set_text(&mut read.config, "print_settings_id", &read.name);
                        presets.load_process_config = read.config;
                    }
                }
                _ => {
                    return fail(
                        CLI_CONFIG_FILE_ERROR,
                        format!("--uptodate-settings: {file} is not a machine or process file; give a machine or process file"),
                    )
                }
            }
        }
    } else {
        // The project's own system presets from machine_full and process_full (B 2723-2786); missing folders keep the file's
        // settings.
        let missing = |kind: &str, word: &str, name: &str, path: &str| {
            emit_event(&json!({"event": "preset_warning", "tag": "SystemPresetFileMissing", "path": path,
                "message": format!("--uptodate: no system file for {kind} '{name}'; the project's {word} settings are kept")}));
        };
        if presets.new_printer_name.is_empty() && !facts.current_printer_system_name.is_empty() {
            let name = &facts.current_printer_system_name;
            let path = full_preset_path("machine_full", name);
            if Path::new(&path).exists() {
                let mut read = load_settings_file(&profiles_dir, &path)?;
                read.config.option_mut("upward_compatible_machine", true)?;
                compatibility.upward_compatible_printers = strings(&read.config, "upward_compatible_machine");
                take_machine(presets, read.config, &read.name)?;
                system_files_read += 1;
            } else {
                missing("printer", "printer", name, &path);
            }
        } else {
            compatibility.fetch_upward_values = true;
        }
        if presets.new_process_name.is_empty() && !facts.current_process_system_name.is_empty() {
            let name = &facts.current_process_system_name;
            let path = full_preset_path("process_full", name);
            if Path::new(&path).exists() {
                let mut read = load_settings_file(&profiles_dir, &path)?;
                read.config.option_mut("compatible_printers", true)?;
                compatibility.current_print_compatible_printers = strings(&read.config, "compatible_printers");
                set_text(&mut read.config, "print_settings_id", &read.name);
                presets.load_process_config = read.config;
                system_files_read += 1;
            } else {
                missing("process", "process", name, &path);
            }
        } else {
            compatibility.fetch_compatible_values = true;
        }
    }
    let not_a_filament =
        |file: &str| StepError { code: CLI_CONFIG_FILE_ERROR, message: format!("{file} is not a filament file; give it with --load-filaments") };
    let of_the_project =
        |read: SettingsFile, index: usize| LoadedFilament { config: read.config, id: read.filament_id, inherit: read.name.clone(), name: read.name, index };
    if filaments.load_filament_count == 0 {
        if !flags.uptodate_filaments.is_empty() {
            if flags.uptodate_filaments.len() != filament_count {
                return fail(
                    CLI_INVALID_PARAMS,
                    format!(
                        "--uptodate-filaments gives {} file(s) for {filament_count} filament(s); give one file per filament, in the project's order",
                        flags.uptodate_filaments.len()
                    ),
                );
            }
            for (index, file) in flags.uptodate_filaments.iter().enumerate() {
                let read = load_settings_file(&profiles_dir, file)?;
                if read.r#type != "filament" {
                    return Err(not_a_filament(file));
                }
                let matches = facts.current_filaments_system_name.get(index) == Some(&read.name)
                    || (is_bambu() && index < facts.current_filaments_system_name.len() && read.name == facts.converted_filaments_system_name[index]);
                if !matches {
                    return fail(
                        CLI_CONFIG_FILE_ERROR,
                        format!(
                            "--uptodate-filaments: {file} is filament '{}', not the project's filament {}; give the project's own filament files, \
                             in the project's order",
                            read.name,
                            index + 1
                        ),
                    );
                }
                filaments.loaded.push(of_the_project(read, index + 1));
            }
        } else {
            let names = if is_bambu() { &facts.converted_filaments_system_name } else { &facts.current_filaments_system_name };
            for (index, name) in names.iter().enumerate() {
                let path = full_preset_path("filament_full", name);
                if !Path::new(&path).exists() {
                    continue;
                }
                let read = load_settings_file(&profiles_dir, &path)?;
                if read.r#type != "filament" {
                    return Err(not_a_filament(&path));
                }
                filaments.loaded.push(of_the_project(read, index + 1));
                system_files_read += 1;
            }
        }
    }
    // The official step then updates nothing and exits 0, which reads as "the project is up to date".
    if flags.uptodate_settings.is_empty() && flags.uptodate_filaments.is_empty() && system_files_read == 0 {
        return fail(CLI_INVALID_PARAMS, uptodate_system_presets_missing());
    }
    Ok(())
}

/// cli_load_settings.cpp:1347-1374 `read_preset_compatibility` (B 2872-2914; O 2422-2486)
fn read_preset_compatibility(profiles_dir: &str, compatibility: &mut PrinterCompatibility, facts: &ProjectFacts) -> StepResult {
    if compatibility.fetch_upward_values && !facts.current_printer_system_name.is_empty() {
        let path = full_preset_path("machine_full", &facts.current_printer_system_name);
        if Path::new(&path).exists() {
            let mut read = load_settings_file(profiles_dir, &path)?;
            read.config.option_mut("upward_compatible_machine", true)?;
            compatibility.upward_compatible_printers = strings(&read.config, "upward_compatible_machine");
            compatibility.current_printer_full_config = read.config;
        }
    }
    if compatibility.fetch_compatible_values && !facts.current_process_system_name.is_empty() {
        let path = full_preset_path("process_full", &facts.current_process_system_name);
        if Path::new(&path).exists() {
            let mut read = load_settings_file(profiles_dir, &path)?;
            read.config.option_mut("compatible_printers", true)?;
            compatibility.current_print_compatible_printers = strings(&read.config, "compatible_printers");
            compatibility.current_process_full_config = read.config;
        }
    }
    Ok(())
}

/// Preset.cpp:987-996 of OrcaSlicer `is_compatible_with_printer(preset_config, preset_type, printer_config, printer_name)`
fn suits_printer(process: &DynamicPrintConfig, printer: &DynamicPrintConfig, printer_name: &str) -> bool {
    use libslic3r_orca::preset::{is_compatible_with_printer, Preset};
    is_compatible_with_printer(&Preset::of_config("__compat_check", process.clone()), &Preset::of_config(printer_name, printer.clone()))
}

/// cli_load_settings.cpp:1393-1410: a project's settings hold the two compatibility keys of its process under other names;
/// the keys' own values win when they hold something.
fn process_compat_config(project: &DynamicPrintConfig) -> DynamicPrintConfig {
    let mut config = project.clone();
    let list = strings(project, "print_compatible_printers");
    if strings(project, "compatible_printers").is_empty() && !list.is_empty() {
        set_strings(&mut config, "compatible_printers", list);
    }
    let condition = strings(project, "compatible_machine_expression_group").into_iter().next().unwrap_or_default();
    if text(project, "compatible_printers_condition").is_empty() && !condition.is_empty() {
        set_text(&mut config, "compatible_printers_condition", &condition);
    }
    config
}

/// cli_load_settings.cpp:1380-1468 `check_process_compatibility`: the process must suit the printer (B 2916-3010;
/// O 2488-2584).
fn check_process_compatibility(
    presets: &LoadedSettingsPresets, compatibility: &mut PrinterCompatibility, facts: &ProjectFacts, config: &DynamicPrintConfig,
) -> StepResult {
    let (new_printer, new_process) = (!presets.new_printer_name.is_empty(), !presets.new_process_name.is_empty());
    let another_printer = new_printer && !facts.current_printer_name.is_empty() && presets.new_printer_name != facts.current_printer_name;
    compatibility.printer_changed = another_printer;
    let current_suits = &compatibility.current_print_compatible_printers;
    let (process_full, printer_full) = (&compatibility.current_process_full_config, &compatibility.current_printer_full_config);
    let mut process_compatible;
    if new_printer {
        let printer = &presets.new_printer_system_name;
        process_compatible = match (is_orca(), new_process) {
            (true, true) => suits_printer(&presets.load_process_config, &presets.load_machine_config, printer),
            (true, false) if process_full.keys().is_empty() => suits_printer(&process_compat_config(config), &presets.load_machine_config, printer),
            (true, false) => suits_printer(process_full, &presets.load_machine_config, printer),
            (false, true) => presets.new_print_compatible_printers.contains(printer),
            (false, false) => current_suits.contains(printer),
        };
    } else if new_process {
        let printer = &facts.current_printer_system_name;
        process_compatible = if is_orca() {
            let of_printer = if printer_full.keys().is_empty() { config } else { printer_full };
            suits_printer(&presets.load_process_config, of_printer, printer)
        } else {
            presets.new_print_compatible_printers.contains(printer)
        };
    } else {
        let printer = &facts.current_printer_system_name;
        process_compatible = if is_orca() && !process_full.keys().is_empty() && !printer_full.keys().is_empty() {
            suits_printer(process_full, printer_full, printer)
        } else {
            current_suits.contains(printer)
        };
        // An old 3MF lists no compatible printers.
        process_compatible |= current_suits.is_empty();
    }
    if !process_compatible && another_printer {
        process_compatible = !new_process;
        compatibility.machine_switch = true;
        if !compatibility.upward_compatible_printers.is_empty() {
            process_compatible |= compatibility.upward_compatible_printers.contains(&presets.new_printer_system_name);
            if !process_compatible {
                return fail(
                    CLI_3MF_NEW_MACHINE_NOT_SUPPORTED,
                    format!(
                        "The project cannot move to printer '{}'; give a process that printer suits (--load-settings or --process-preset), or \
                         keep the project's own printer",
                        presets.new_printer_name
                    ),
                );
            }
        }
    }
    if process_compatible {
        return Ok(());
    }
    fail(
        CLI_PROCESS_NOT_COMPATIBLE,
        "The process does not suit the printer; give a process that printer suits (--load-settings or --process-preset)",
    )
}

/// cli_load_settings.cpp:1470-1550 `check_mixed_nozzle_diameters` (Bambu Studio, B 3456-3573 at 7aff212): whether the run is
/// in multi-diameter mode; off forces every slot to the machine's diameter, on needs each loaded filament's diameter among
/// the ones its compatible_printers name.
fn check_mixed_nozzle_diameters(
    filaments: &LoadedFilamentSettings, presets: &LoadedSettingsPresets, facts: &ProjectFacts, config: &mut DynamicPrintConfig,
    extra: &mut DynamicPrintConfig, filament_count: usize,
) -> StepResult<bool> {
    if !is_bambu() {
        return Ok(false);
    }
    const MODE: &str = "multi_nozzle_diameter_mode";
    const MAP: &str = "filament_diameter_map";
    let cli_mode = bool_value(extra, MODE);
    if let Some(mode) = cli_mode {
        set_bool(config, MODE, mode);
    }
    let machine_config = if presets.new_printer_name.is_empty() { &*config } else { &presets.load_machine_config };
    let mut mode = bool_value(config, MODE);
    if mode == Some(true) && !config_def::supports_multi_nozzle_diameter_mode(machine_config)? {
        mode = Some(false);
        set_bool(config, MODE, false);
        if cli_mode.is_some() {
            set_bool(extra, MODE, false);
        }
        emit_event(&json!({"event": "config_normalized", "tag": "MultiNozzleDiameterModeOff",
            "message": "The printer does not offer multi-diameter mode, so the project slices in single-diameter mode, as Bambu Studio opens \
                        it on that printer"}));
    }
    if mode == Some(false) && !filaments.machine_nozzle_diameter.is_empty() {
        let map = vals_mut::<String>(config, MAP)?;
        let slots = map.len().max(filament_count).max(filaments.load_filament_count);
        *map = vec![filaments.machine_nozzle_diameter.clone(); slots];
    }
    if mode != Some(true) {
        return Ok(false);
    }
    let Some(map) = vals::<String>(config, MAP) else { return Ok(true) };
    let roster = retained_filament_count(facts, config, extra).max(filaments.load_filament_count);
    if filaments.cli_has_map && map.len() != roster {
        return fail(
            CLI_CONFIG_FILE_ERROR,
            format!(
                "filament_diameter_map has {} entries; the run has {roster} filaments. Give one nozzle diameter per filament",
                map.len()
            ),
        );
    }
    for filament in &filaments.loaded {
        let slot = format!("filament {} ({})", filament.index, filament.name);
        let Some(raw) = map.get(filament.index - 1).filter(|raw| !raw.is_empty()) else {
            return fail(CLI_CONFIG_FILE_ERROR, format!("filament_diameter_map names no nozzle diameter for {slot} in multi-diameter mode"));
        };
        let compatible = strings(&filament.config, "compatible_printers");
        if compatible.is_empty() {
            return fail(
                CLI_CONFIG_FILE_ERROR,
                format!("The preset of {slot} names no compatible_printers, so its nozzle diameter '{raw}' cannot be checked"),
            );
        }
        let supported = filament_supported_diameters(&compatible);
        if supported.is_empty() {
            return fail(
                CLI_CONFIG_FILE_ERROR,
                format!("The compatible_printers of {slot} name no nozzle diameters, so its nozzle diameter '{raw}' cannot be checked"),
            );
        }
        let selected = format_diameter_to_str(atof(raw));
        if !supported.contains(&selected) {
            let supported = supported.into_iter().collect::<Vec<_>>().join(",");
            return fail(CLI_CONFIG_FILE_ERROR, format!("The nozzle diameter {selected} of {slot} is not one its preset supports [{supported}]"));
        }
    }
    Ok(true)
}

/// The process settings with the multi-diameter first-layer line widths, as the app's system process presets hold them in
/// multi-diameter mode (cli_load_settings.cpp:2905-2915).
fn apply_multi_nozzle_process_values(system_process: &mut DynamicPrintConfig) -> CfgResult<()> {
    for key in config_def::MULTI_NOZZLE_INITIAL_LAYER_LINE_WIDTH_KEYS {
        let width = config_def::MULTI_NOZZLE_INITIAL_LAYER_LINE_WIDTH;
        system_process.set_key_value(key, Box::new(libslic3r::config::ConfigOptionFloat::with_value(width)));
    }
    Ok(())
}

/// cli_load_settings.cpp:2928-3008: `--switch-process` (BambuStudio.cpp 3618-3710 at 7aff212): a project moved to another
/// printer takes that printer's system process of the same layer height, and keeps the settings its maker changed. Returns
/// the project's variants before the switch.
#[allow(clippy::too_many_arguments)]
fn switch_process(
    presets: &mut LoadedSettingsPresets, compatibility: &mut PrinterCompatibility, facts: &ProjectFacts, config: &mut DynamicPrintConfig,
    project_layer_height: f64, skip_modified_gcodes: bool, multi_nozzle_process_values: bool, switch: &mut ProcessSwitch,
) -> StepResult<Vec<String>> {
    use crate::cli_utils::{compute_process_switch_keep_keys, match_process_by_layer_height, merge_process_to_new_preset};
    let mut orig_variants = Vec::new();
    switch.enabled = true;
    switch.from.clone_from(&facts.current_process_system_name);
    switch.reason = if !facts.is_bbl_3mf {
        "not_bbl_3mf"
    } else if !presets.new_process_name.is_empty() {
        "process_specified"
    } else if !compatibility.machine_switch {
        "no_machine_switch"
    } else if presets.load_process_config.keys().is_empty() {
        "no_system_process"
    } else {
        ""
    }
    .to_owned();
    if switch.reason.is_empty() {
        // The old system process's layer height; the project's may be the maker's.
        let target = float_value(&presets.load_process_config, "layer_height").unwrap_or(project_layer_height);
        let dir = format!("{}/profiles/BBL/process_full/", resources_dir());
        let matched = match_process_by_layer_height(
            &dir, &presets.new_printer_system_name, target, &facts.current_process_system_name, &presets.new_default_process_name,
        );
        switch.reason = matched.reason;
        if !matched.name.is_empty() {
            let read = load_settings_file(&presets.profiles_dir, &format!("{dir}{}.json", matched.name));
            if let Some(mut read) = read.ok().filter(|read| read.r#type == "process" && read.from == "system") {
                if multi_nozzle_process_values {
                    apply_multi_nozzle_process_values(&mut read.config)?;
                }
                let mut variants = strings(config, "print_extruder_variant");
                if variants.is_empty() {
                    variants.push("Direct Drive Standard".to_owned());
                }
                let different = facts.current_different_settings.first().map_or("", String::as_str);
                let keep = compute_process_switch_keep_keys(different, skip_modified_gcodes, &GCODES_KEY_SET);
                match merge_process_to_new_preset(config, Some(&presets.load_process_config), &read.config, &keep) {
                    None => switch.reason = "merge_failed".to_owned(),
                    Some((kept_keys, variant_index)) => {
                        compatibility.process_switched = true;
                        presets.load_process_config = read.config;
                        orig_variants = variants;
                        switch.variant_index = variant_index;
                        switch.to = read.name;
                        switch.kept_keys = kept_keys;
                    }
                }
            } else {
                switch.reason = "load_failed".to_owned();
            }
        }
    }
    let message = if compatibility.process_switched {
        format!("--switch-process: the process is now {}, the new printer's of the same layer height", switch.to)
    } else {
        format!("--switch-process: the project keeps its process ({})", switch.reason)
    };
    emit_event(&json!({"event": "config_normalized", "tag": if compatibility.process_switched { "ProcessSwitched" } else { "ProcessNotSwitched" },
        "from": switch.from, "to": switch.to, "reason": switch.reason, "message": message}));
    Ok(orig_variants)
}

/// cli_load_settings.cpp:1560-1604 `apply_project_printer_switch`: the "(auto)" process the project carries after a printer
/// change (B 3049-3095; O 2585-2632). Not after `--switch-process` replaced the process.
fn apply_project_printer_switch(
    presets: &LoadedSettingsPresets, compatibility: &PrinterCompatibility, facts: &ProjectFacts, config: &mut DynamicPrintConfig, out: &mut SettingsMerge,
) -> CfgResult<()> {
    if is_bambu() {
        libslic3r::app_slice::record_upward_machines(compatibility.upward_compatible_printers.clone());
    }
    if facts.is_bbl_3mf && compatibility.machine_switch && !compatibility.process_switched {
        let mut process = DynamicPrintConfig::new();
        let keys: Vec<String> = match crate::engine_choice::current().name {
            "orca" => libslic3r_orca::preset::print_options().map(str::to_owned).collect(),
            "snapmaker" => libslic3r_snapmaker::preset::print_options().map(str::to_owned).collect(),
            _ => libslic3r::preset::Preset::print_options().clone(),
        };
        process.apply_only(config, &keys, true)?;
        let mut compatible = compatibility.current_print_compatible_printers.clone();
        compatible.push(presets.new_printer_system_name.clone());
        set_strings(&mut process, "compatible_printers", compatible);
        if facts.current_process_system_name != facts.current_process_name {
            set_text(&mut process, "inherits", &facts.current_process_system_name);
        }
        set_text(config, "print_settings_id", &format!("{}(auto)", facts.current_process_name));
        out.exported.auto_process =
            Some(AutoProcess { of: facts.current_process_name.clone(), printer: presets.new_printer_system_name.clone(), config: process });
    }
    Ok(())
}

/// The variants of the lists a merged preset brings, from the machine to the process.
#[derive(Default)]
struct VariantIndex {
    index: Vec<i32>,
    count_changed: bool,
}

fn joined(keys: &BTreeSet<String>) -> String {
    escape_strings_cstyle(&keys.iter().cloned().collect::<Vec<_>>())
}

/// cli_load_settings.cpp:1606-1676 `merge_machine_preset_values`: the machine into the print settings (B 3216-3338;
/// O 2752-2870).
fn merge_machine_preset_values(
    presets: &mut LoadedSettingsPresets, facts: &ProjectFacts, config: &mut DynamicPrintConfig, up_config_to_date: bool,
    skip_modified_gcodes: bool, inherits_count: usize, variants: &mut VariantIndex,
) -> StepResult {
    const FAILED: &str = "Merging the machine settings failed.";
    let entry = inherits_count + 1;
    let named = !presets.new_printer_name.is_empty();
    if !named && !up_config_to_date {
        return Ok(());
    }
    let mut keep = KeepKeys { key_set_1: with_variant::printer_1(), key_set_2: with_variant::printer_2(), ..Default::default() };
    load_default_gcodes_to_config(&mut presets.load_machine_config, FileKind::Machine)?;
    if !named {
        let mut different: BTreeSet<String> = strings(config, DIFFERENT_SETTINGS).get(entry).map(|keys| unescaped(keys)).unwrap_or_default().into_iter().collect();
        let count = different.len();
        compute_variant_index(
            config, &presets.load_machine_config, "printer_extruder_id", "printer_extruder_variant", &mut variants.index, &mut variants.count_changed,
        );
        (keep.variant_index, keep.variant_count_changed) = (variants.index.clone(), variants.count_changed);
        keep.skip_gcodes = skip_modified_gcodes;
        update_full_config(config, &presets.load_machine_config, &mut different, &keep, FAILED)?;
        if count != different.len() {
            set_entry(vals_mut(config, DIFFERENT_SETTINGS)?, entry, joined(&different));
        }
        return Ok(());
    }
    let system = presets.new_printer_config_is_system;
    let different = if is_orca() && !system {
        different_settings_to_parent(&presets.profiles_dir, "machine", &presets.load_machine_config, &presets.new_printer_system_name)?
    } else {
        String::new()
    };
    set_entry(vals_mut(config, DIFFERENT_SETTINGS)?, entry, different);
    set_entry(vals_mut(config, INHERITS_GROUP)?, entry, if system { String::new() } else { presets.new_printer_system_name.clone() });
    keep.update_all = true;
    update_full_config(config, &presets.load_machine_config, &mut BTreeSet::new(), &keep, FAILED)?;
    if presets.new_printer_name != facts.current_printer_name {
        lower_machine_limits(&presets.printer_model, config)?;
    }
    Ok(())
}

/// cli_load_settings.cpp:1645-1670: the printer's safe machine limits from cli_config.json (B 3263-3331).
fn lower_machine_limits(printer_model: &str, config: &mut DynamicPrintConfig) -> CfgResult<()> {
    let doc = std::fs::read(format!("{}/profiles/BBL/cli_config.json", resources_dir())).ok().and_then(|text| nlohmann_json::parse(&text).ok());
    let limits = doc.as_ref().filter(|_| !printer_model.is_empty()).and_then(|doc| doc.get("printer")?.get(printer_model)?.get("machine_limits")?.as_object());
    // `get<std::map<std::string, std::string>>` takes text only.
    let Some(limits) = limits.filter(|limits| limits.values().all(Value::is_string)) else { return Ok(()) };
    let limits: BTreeMap<&String, &str> = limits.iter().map(|(key, value)| (key, value.as_str().unwrap_or_default())).collect();
    for (param, value) in limits {
        let key = format!("machine_max{}", param.get(8..).unwrap_or_default());
        if !config.has(&key) {
            continue;
        }
        let mut limit = libslic3r::config::ConfigOptionFloats::from_values(Vec::new());
        ConfigOption::deserialize(&mut limit, value, false)?;
        for (current, limit) in vals_mut::<f64>(config, &key)?.iter_mut().zip(&limit.values) {
            if *limit != 0. && *limit < *current {
                *current = *limit;
            }
        }
    }
    Ok(())
}

/// cli_load_settings.cpp:1678-1698 `read_merged_extruder_count` (O 995-1000 of the block): not on the Bambu Studio engine.
fn read_merged_extruder_count(config: &mut DynamicPrintConfig) -> CfgResult<MergedExtruders> {
    let mut merged = MergedExtruders { new_extruder_count: 1, new_printer_variant_count: 1, ..Default::default() };
    if let Some(nozzles) = vals::<f64>(config, "nozzle_diameter").filter(|_| !is_bambu()) {
        merged.new_extruder_count = nozzles.len();
        merged.new_is_multi_extruder = nozzles.len() > 1;
        if is_orca() {
            merged.new_printer_extruder_variants = vals_mut::<String>(config, "printer_extruder_variant")?.clone();
            merged.new_printer_variant_count = merged.new_printer_extruder_variants.len();
        }
    }
    Ok(merged)
}

/// cli_load_settings.cpp:1700-1728 `maker_keys_to_keep`: the process settings a project's maker changed that stay when the run
/// brings another process.
fn maker_keys_to_keep(
    project_different: &str, brought_different: &str, config: &DynamicPrintConfig, compatibility: &mut PrinterCompatibility,
) -> CfgResult<BTreeSet<String>> {
    let brought = unescaped(brought_different);
    let mut keep = BTreeSet::new();
    for key in unescaped(project_different) {
        if key.is_empty() || key == "compatible_printers" || !config.has(&key) {
            continue;
        }
        // The caller's own choice, or the new printer's question.
        let not_kept = brought.contains(&key) || (compatibility.tower_follows_printer && key == "enable_prime_tower");
        let list = if not_kept { &mut compatibility.maker_settings_not_kept } else { &mut compatibility.maker_settings_kept };
        if !list.contains(&key) {
            list.push(key.clone());
        }
        if not_kept {
            let value = config.opt_serialize(&key)?;
            compatibility.maker_values_not_kept.insert(key, value);
        } else {
            keep.insert(key);
        }
    }
    Ok(keep)
}

/// cli_load_settings.cpp:1730-1748 `maker_settings_off_the_list`: the settings the project file lists as changed by its maker
/// that the load over the system presets took off the list, with their values.
fn maker_settings_off_the_list(file_different: &[String], project_different: &str, config: &DynamicPrintConfig) -> DynamicPrintConfig {
    let mut values = DynamicPrintConfig::new();
    let project = unescaped(project_different);
    for key in file_different.first().map(|keys| unescaped(keys)).unwrap_or_default() {
        if !key.is_empty() && key != "compatible_printers" && !project.contains(&key) {
            if let Some(value) = config.option(&key) {
                values.set_key_value(&key, value.clone());
            }
        }
    }
    values
}

/// cli_load_settings.cpp:1750-1760 `with_maker_keys`: the process's list after the maker's kept keys joined the brought one.
fn with_maker_keys(brought_different: &str, kept: &BTreeSet<String>) -> String {
    let mut keys = unescaped(brought_different);
    for key in kept {
        if !keys.contains(key) {
            keys.push(key.clone());
        }
    }
    keys.retain(|key| !key.is_empty());
    escape_strings_cstyle(&keys)
}

/// cli_load_settings.cpp:1762-1848 `merge_process_preset_values`: the process into the print settings (B 3340-3406;
/// O 2881-2945).
fn merge_process_preset_values(
    presets: &mut LoadedSettingsPresets, compatibility: &mut PrinterCompatibility, config: &mut DynamicPrintConfig, up_config_to_date: bool,
    skip_modified_gcodes: bool, variants: &mut VariantIndex, current_print_variant_count: &mut usize,
) -> StepResult {
    const FAILED: &str = "Merging the process settings failed.";
    let named = !presets.new_process_name.is_empty();
    if !named && !up_config_to_date {
        return Ok(());
    }
    let project_different = strings(config, DIFFERENT_SETTINGS).into_iter().next().unwrap_or_default();
    let mut different: BTreeSet<String>;
    let suits;
    if named {
        // The maker's changed settings, read before the list becomes the brought process's own.
        different = if compatibility.project_settings {
            maker_keys_to_keep(&project_different, &presets.brought_process_changes, config, compatibility)?
        } else {
            BTreeSet::new()
        };
        let system = presets.new_process_config_is_system;
        let mut own = if is_snapmaker() { String::new() } else { presets.different_process_setting.clone() };
        if is_orca() && own.is_empty() && !system {
            own = different_settings_to_parent(&presets.profiles_dir, "process", &presets.load_process_config, &presets.new_process_system_name)?;
        }
        if !different.is_empty() {
            own = with_maker_keys(&own, &different);
        }
        set_entry(vals_mut(config, DIFFERENT_SETTINGS)?, 0, own);
        set_entry(vals_mut(config, INHERITS_GROUP)?, 0, if system { String::new() } else { presets.new_process_system_name.clone() });
        suits = presets.new_print_compatible_printers.clone();
    } else {
        let mut keys = unescaped(&project_different);
        if let Some(at) = keys.iter().position(|key| key == "compatible_printers") {
            keys.swap_remove(at);
            set_entry(vals_mut(config, DIFFERENT_SETTINGS)?, 0, escape_strings_cstyle(&keys));
        }
        different = keys.into_iter().collect();
        suits = compatibility.current_print_compatible_printers.clone();
    }
    *vals_mut(config, "print_compatible_printers")? = suits;
    if !named || !different.is_empty() {
        compute_variant_index(
            config, &presets.load_process_config, "print_extruder_id", "print_extruder_variant", &mut variants.index, &mut variants.count_changed,
        );
    }
    let keep = KeepKeys {
        variant_count_changed: variants.count_changed,
        key_set_1: with_variant::print(),
        variant_index: variants.index.clone(),
        update_all: named && different.is_empty(),
        skip_gcodes: !named && skip_modified_gcodes,
        ..Default::default()
    };
    let count = different.len();
    update_full_config(config, &presets.load_process_config, &mut different, &keep, FAILED)?;
    if !named && count != different.len() {
        set_entry(vals_mut(config, DIFFERENT_SETTINGS)?, 0, joined(&different));
    }
    if !is_snapmaker() {
        *current_print_variant_count = vals_mut::<String>(config, "print_extruder_variant")?.len();
    }
    Ok(())
}

/// cli_load_settings.cpp:1850-1908 `read_nozzle_volume_types`: the nozzle volume types of the new setup (B 3408-3458;
/// O 2947-2972).
fn read_nozzle_volume_types(
    merged: &mut MergedExtruders, machine_switch: bool, facts: &ProjectFacts, config: &mut DynamicPrintConfig, extra: &mut DynamicPrintConfig,
) -> CfgResult<Vec<i32>> {
    const KEY: &str = "nozzle_volume_type";
    if is_orca() {
        // The command line's value wins; the project then carries one type per nozzle, as the app writes it.
        let cli_has = vals::<i32>(extra, KEY).is_some_and(|types| !types.is_empty());
        let types = nozzle_volume_types_per_nozzle(if cli_has { extra } else { config }, merged.new_extruder_count);
        vals_mut::<i32>(config, KEY)?.clone_from(&types);
        if extra.has(KEY) {
            vals_mut::<i32>(extra, KEY)?.clone_from(&types);
        }
        return Ok(types);
    }
    if is_bambu() {
        config_def::sync_nozzle_volume_type_to_extruder_count(config, extra.has(KEY));
        let mut count = merged.new_extruder_count as i32;
        config.support_different_extruders(&mut count);
        merged.new_extruder_count = count as usize;
        merged.new_is_multi_extruder = count > 1;
        merged.new_printer_extruder_variants = vals_mut::<String>(config, "printer_extruder_variant")?.clone();
        merged.new_printer_variant_count = merged.new_printer_extruder_variants.len();
    }
    let count = merged.new_extruder_count;
    let mut types = if extra.has(KEY) {
        vals::<i32>(extra, KEY).cloned().unwrap_or_default()
    } else if is_bambu() {
        match vals::<i32>(config, KEY).filter(|types| types.len() >= count) {
            Some(types) => types[..count].to_vec(),
            None => {
                let mut types = if machine_switch { Vec::new() } else { facts.current_nozzle_volume_type.clone() };
                types.resize(count, 0);
                types
            }
        }
    } else {
        Vec::new()
    };
    types.resize(types.len().max(count), 0);
    Ok(types)
}

/// cli_load_settings.cpp:1910-1925 `read_extruder_variant_names`
fn read_extruder_variant_names(config: &DynamicPrintConfig, types: &[i32], count: usize) -> Vec<String> {
    if is_snapmaker() {
        return vec![String::new(); count];
    }
    let extruders = vals::<i32>(config, "extruder_type");
    (0..count).map(|e| get_extruder_variant_string(extruders.and_then(|types| get_at(types, e)).unwrap_or(0), types[e])).collect()
}

/// cli_load_settings.cpp:1942-2065 `switch_process_extruder_variants`: the process a project moved to another printer takes
/// when the run names none: the desktop keeps the current process while the new printer is one it suits, and selects the best
/// compatible system preset otherwise. Skipped after `--switch-process`.
fn switch_process_extruder_variants(
    presets: &LoadedSettingsPresets, merged: &MergedExtruders, compatibility: &mut PrinterCompatibility, facts: &ProjectFacts,
    config: &mut DynamicPrintConfig, current_print_variant_count: usize, new_extruder_variants: &[String],
) -> StepResult {
    if !compatibility.machine_switch || compatibility.process_switched {
        return Ok(());
    }
    let printer = &presets.new_printer_system_name;
    vals_mut::<String>(config, "print_compatible_printers")?.push(printer.clone());
    let project_different = strings(config, DIFFERENT_SETTINGS).into_iter().next().unwrap_or_default();
    if project_different.is_empty() {
        set_entry(vals_mut(config, DIFFERENT_SETTINGS)?, 0, "compatible_printers".to_owned());
    } else if !unescaped(&project_different).iter().any(|key| key == "compatible_printers") {
        set_entry(vals_mut(config, DIFFERENT_SETTINGS)?, 0, project_different + ";compatible_printers");
    }
    if !presets.new_process_name.is_empty() {
        return Ok(());
    }
    // The process list of the new printer's own vendor.
    let profiles_dir = Path::new(&presets.profiles_dir);
    let vendor = desktop_printer_vendor(profiles_dir, printer).unwrap_or_else(|| "BBL".to_owned());
    let picked = desktop_printer_switch_process(
        profiles_dir, &vendor, printer, &presets.new_default_process_name, config, &compatibility.current_print_compatible_printers,
        &facts.current_process_system_name,
    );
    if let Some((name, mut picked)) = picked {
        // The preset, less the settings the project's maker changed, which stay.
        picked.erase("print_settings_id");
        let mut maker_kept = BTreeSet::new();
        if compatibility.project_settings {
            let different = strings(config, DIFFERENT_SETTINGS).into_iter().next().unwrap_or_default();
            maker_kept = maker_keys_to_keep(&different, "", config, compatibility)?;
        }
        let mut keep = KeepKeys { key_set_1: with_variant::print(), update_all: maker_kept.is_empty(), ..Default::default() };
        if !maker_kept.is_empty() {
            compute_variant_index(
                config, &picked, "print_extruder_id", "print_extruder_variant", &mut keep.variant_index, &mut keep.variant_count_changed,
            );
        }
        update_full_config(config, &picked, &mut maker_kept.clone(), &keep, "Merging the new printer's process failed.")?;
        set_entry(vals_mut(config, DIFFERENT_SETTINGS)?, 0, with_maker_keys("compatible_printers", &maker_kept));
        set_text(config, "print_settings_id", &name);
        emit_event(&json!({"event": "presets_resolved", "tag": "ProcessSwitched", "printer": printer, "process": name,
            "message": format!("The printer '{printer}' does not take the project's process; it takes '{name}'")}));
        return Ok(());
    }
    let default_process = full_preset_path("process_full", &presets.new_default_process_name);
    if is_bambu()
        && !presets.new_default_process_name.is_empty()
        && Path::new(&default_process).exists()
        && (facts.current_extruder_count != merged.new_extruder_count || current_print_variant_count != merged.new_printer_variant_count)
    {
        // The official branch: the printer's own default process (B 3480-3521).
        let read = load_settings_file(&presets.profiles_dir, &default_process)?;
        if read.r#type != "process" || read.from != "system" {
            return fail(
                CLI_CONFIG_FILE_ERROR,
                format!("{default_process} is not a system process file; give a system process preset from the package's profiles"),
            );
        }
        let (keys, id, variant) = (with_variant::print(), "print_extruder_id", "print_extruder_variant");
        let failed = if !facts.current_is_multi_extruder && merged.new_is_multi_extruder && current_print_variant_count == 1 {
            config.update_values_from_single_to_multi(&read.config, &keys, id, variant)?
        } else {
            config.update_values_from_multi_to_multi(&read.config, &keys, id, variant, new_extruder_variants)?
        };
        if failed != 0 {
            return fail(CLI_CONFIG_FILE_ERROR, "Moving the process values to the new extruders failed.");
        }
        return Ok(());
    }
    emit_event(&json!({"event": "presets_resolved", "tag": "ProcessKept", "printer": printer, "process": facts.current_process_system_name,
        "message": format!("The printer '{printer}' suits the project's process; it is kept")}));
    Ok(())
}

/// The filaments' places in the lists with one value per variant.
struct FilamentVariants {
    old_counts: Vec<usize>,
    old_starts: Vec<i32>,
    new_counts: Vec<usize>,
}

/// `opt->resize(filament_count, value)` where the list is shorter, which repeats the last entry of a list that has one, then
/// `opt->set_at(value, slot, 0)`.
fn set_slot_text(config: &mut DynamicPrintConfig, key: &str, count: usize, slot: usize, value: &str) -> CfgResult<()> {
    let values = vals_mut::<String>(config, key)?;
    if values.len() < count {
        let fill = values.last().cloned().unwrap_or_else(|| value.to_owned());
        values.resize(count, fill);
    }
    set_entry(values, slot, value.to_owned());
    Ok(())
}

/// cli_load_settings.cpp:2067-2323 `merge_filament_slot_values`
fn merge_filament_slot_values(
    filaments: &mut LoadedFilamentSettings, profiles_dir: &str, config: &mut DynamicPrintConfig, skip_modified_gcodes: bool,
    filament_count: usize, variants: &mut FilamentVariants,
) -> StepResult {
    let with_variant = with_variant::filament();
    if is_orca() {
        // The per-variant options one value per variant of the current filaments, before each loaded filament replaces its own
        // variants, also an option only a loaded filament defines (OrcaSlicer.cpp 3585-3592 at f92a7c0).
        for loaded in &filaments.loaded {
            for key in with_variant.iter().filter(|key| *key != "filament_extruder_variant" && loaded.config.has(key)) {
                config.option_mut(key, true)?;
            }
        }
        libslic3r_orca::print_config::normalize_filament_values_to_variants(config)?;
    }
    let from_files = filaments.load_filament_count > 0;
    for at in 0..filaments.loaded.len() {
        let LoadedFilament { config: loaded, id, name, inherit, index } = &mut filaments.loaded[at];
        let index = *index;
        if index < 1 || index > filament_count {
            continue;
        }
        let mut different = BTreeSet::new();
        // Before load_default_gcodes_to_config, which creates G-code keys the file does not state.
        let mut own_changes =
            if is_orca() && from_files { different_settings_to_parent(profiles_dir, "filament", loaded, inherit)? } else { String::new() };
        load_default_gcodes_to_config(loaded, FileKind::Filament)?;
        if from_files {
            set_slot_text(config, "filament_settings_id", filament_count, index - 1, name)?;
            loaded.erase("filament_settings_id");
            if is_bambu() && loaded.has(DIFFERENT_SETTINGS) {
                own_changes = strings(loaded, DIFFERENT_SETTINGS).into_iter().next().unwrap_or_default();
                loaded.erase(DIFFERENT_SETTINGS);
            }
            set_entry(vals_mut(config, DIFFERENT_SETTINGS)?, index, own_changes);
            set_entry(vals_mut(config, INHERITS_GROUP)?, index, inherit.clone());
        } else if let Some(keys) = strings(config, DIFFERENT_SETTINGS).get(index) {
            different = unescaped(keys).into_iter().collect();
        }
        set_slot_text(config, "filament_ids", filament_count, index - 1, id)?;

        // The variants the filament had, and each new one's place among them.
        let (mut new_count, mut old_count, mut start) = (1, 1, 0);
        let mut new_variant_index = Vec::new();
        if !is_snapmaker() {
            let standard = get_extruder_variant_string(0, 0);
            let had = config.has("filament_extruder_variant");
            let current = vals_mut::<String>(config, "filament_extruder_variant")?;
            if !had || (is_orca() && current.len() < filament_count) {
                current.resize(filament_count, standard);
            }
            let new_variants = vals_mut::<String>(loaded, "filament_extruder_variant")?;
            new_count = new_variants.len();
            old_count = variants.old_counts[index - 1];
            start = variants.old_starts[index - 1];
            let own = (start as usize..start as usize + old_count).filter(|j| *j < current.len());
            new_variant_index = new_variants.iter().map(|variant| own.clone().find(|j| current[*j] == *variant).map_or(-1, |j| j as i32)).collect();
        }
        let could_not = |key: &str, e: ConfigurationError| StepError {
            code: CLI_CONFIG_FILE_ERROR,
            message: format!("filament {index}: option {key} could not be applied: {e}"),
        };
        // OrcaSlicer grows the destination to the filament's slot first (OrcaSlicer.cpp 3717-3729 at f92a7c0).
        let restore = |config: &mut DynamicPrintConfig, loaded: &mut DynamicPrintConfig, key: &str, mut places: Vec<i32>, skip_error: bool| -> StepResult {
            let Some(source) = loaded.option_mut(key, false)? else { return Ok(()) };
            let size = source.as_vector_base().map_or(0, |values| values.size());
            let Some(dest) = config.option_mut(key, false)?.and_then(|opt| opt.as_vector_base_mut()) else {
                return fail(CLI_CONFIG_FILE_ERROR, format!("The project has no value for {key}."));
            };
            let mut apply = || -> CfgResult<()> {
                let end = start as usize + old_count;
                if is_orca() && size > 0 && dest.size() < end {
                    dest.resize(end, Some(&*source))?;
                }
                dest.set_with_restore_2(key, source, &mut places, start, old_count as i32, skip_error)
            };
            if is_orca() { apply().map_err(|e| could_not(key, e)) } else { Ok(apply()?) }
        };
        let mut flow_variant_copy = BTreeSet::new(); // Snapmaker Orca: merged by group below
        let count = different.len();
        for key in loaded.keys() {
            let Some(source) = loaded.option(&key) else {
                return fail(CLI_CONFIG_FILE_ERROR, format!("Filament {index} has no value for {key}."));
            };
            if !from_files && different.contains(&key) {
                if skip_modified_gcodes && GCODES_KEY_SET.contains(&key.as_str()) {
                    different.remove(&key);
                } else {
                    if with_variant.contains(&key) {
                        restore(config, loaded, &key, new_variant_index.clone(), false)?;
                    }
                    continue;
                }
            }
            if source.is_scalar() {
                let (group, size, slot) = match key.as_str() {
                    "compatible_printers_condition" => ("compatible_machine_expression_group", filament_count + 2, index),
                    "compatible_prints_condition" => ("compatible_process_expression_group", filament_count, index - 1),
                    _ => continue,
                };
                let condition = text(loaded, &key);
                let values = vals_mut::<String>(config, group)?;
                if values.is_empty() {
                    values.resize(size, String::new());
                }
                if slot >= values.len() {
                    // `set_at` grows the list with its first value.
                    let first = values[0].clone();
                    values.resize(slot + 1, first);
                }
                values[slot] = condition;
                continue;
            }
            if ["compatible_prints", "compatible_printers", "model_id", "dev_model_name", "filament_settings_id"].contains(&key.as_str()) {
                continue;
            }
            // Rebuilt from every filament after this loop (OrcaSlicer.cpp 3762-3764 at f92a7c0).
            if is_orca() && libslic3r_orca::print_config::variants::FILAMENT_DEV_OPTIONS.contains(key.as_str()) {
                continue;
            }
            let Some(dest) = config.option_mut(&key, true)? else {
                return fail(CLI_CONFIG_FILE_ERROR, format!("Cannot take {key} from filament {index}."));
            };
            if with_variant.contains(&key) {
                let size = source.as_vector_base().map_or(0, |values| values.size());
                restore(config, loaded, &key, vec![-1; new_count], true)?;
                if key == "filament_extruder_variant" {
                    variants.new_counts[index - 1] = size;
                }
            } else if is_snapmaker()
                && (libslic3r_snapmaker::print_config::flow_variant::is_filament_flow_variant_option(&key) || key == "filament_flow_support")
            {
                flow_variant_copy.insert(key);
            } else if let Some(dest) = dest.as_vector_base_mut() {
                dest.set_at(source, index - 1, 0)?;
            }
        }
        if is_snapmaker() {
            merge_flow_variant_group(config, loaded, index - 1, filament_count, &flow_variant_copy)?;
        }
        if is_orca() {
            // A per-variant option the loaded filament does not define keeps the values of the variants the filament already
            // had, and a variant new to it takes its first one's (OrcaSlicer.cpp 3798-3814 at f92a7c0).
            let kept: Vec<i32> = new_variant_index.iter().map(|&i| if i < 0 { start } else { i }).collect();
            for key in with_variant.iter().filter(|key| !loaded.has(key)) {
                let Some(option) = config.option_mut(key, false)? else { continue };
                let mut old = option.clone();
                let Some(dest) = option.as_vector_base_mut().filter(|dest| dest.size() >= start as usize + old_count) else { continue };
                dest.set_with_restore_2(key, &mut *old, &mut kept.clone(), start, old_count as i32, true)?;
            }
        }
        if old_count != new_count {
            for start in variants.old_starts.iter_mut().skip(at + 1) {
                *start += new_count as i32 - old_count as i32;
            }
        }
        if count != different.len() {
            set_entry(vals_mut(config, DIFFERENT_SETTINGS)?, index, joined(&different));
        }
    }
    if is_orca() && !filaments.loaded.is_empty() {
        // An option of filament_dev_options holds several values per filament: kept as it is unless every slot has a loaded
        // filament, then built again from them (OrcaSlicer.cpp 3837-3848 at f92a7c0).
        let of_slot = |slot| filaments.loaded.iter().rev().find(|loaded| loaded.index == slot).map(|loaded| &loaded.config);
        if let Some(configs) = (1..=filament_count).map(of_slot).collect::<Option<Vec<_>>>() {
            libslic3r_orca::print_config::set_filament_dev_options(config, &configs)?;
        }
    }
    Ok(())
}

/// cli_load_settings.cpp:2325-2396 `merge_filament_preset_values`: the filaments into the print settings (B 3524-3757;
/// O 3041-3264).
fn merge_filament_preset_values(
    filaments: &mut LoadedFilamentSettings, profiles_dir: &str, config: &mut DynamicPrintConfig, up_config_to_date: bool,
    skip_modified_gcodes: bool, filament_count: usize,
) -> StepResult {
    const SELF_INDEX: &str = "filament_self_index";
    if filaments.load_filament_count == 0 && !up_config_to_date {
        return Ok(());
    }
    let per_filament = || (1..=filament_count as i32).collect::<Vec<_>>();
    let mut stated = vals::<i32>(config, SELF_INDEX).cloned().filter(|_| !is_snapmaker());
    if is_orca() {
        // A list carried over from a stale project can disagree with the filament count: then it is built again
        // (OrcaSlicer.cpp 3533-3554 at f92a7c0).
        stated = stated.filter(|index| {
            let (min, max) = (index.iter().min().copied().unwrap_or(1).min(1), index.iter().max().copied().unwrap_or(0).max(0));
            max == filament_count as i32 && min >= 1 && index.len() >= filament_count
        });
    }
    let self_index = stated.unwrap_or_else(per_filament);
    if !is_snapmaker() {
        vals_mut::<i32>(config, SELF_INDEX)?.clone_from(&self_index);
    }
    let mut variants = FilamentVariants { old_counts: vec![1; filament_count], old_starts: vec![0; filament_count], new_counts: Vec::new() };
    let (mut slots, mut current) = (0, 0);
    for (i, &filament) in self_index.iter().enumerate() {
        if filament > current {
            current = filament;
            if slots < filament_count {
                variants.old_starts[slots] = i as i32;
                variants.old_counts[slots] = 1;
                slots += 1;
            }
        } else if slots > 0 {
            variants.old_counts[slots - 1] += 1;
        }
    }
    variants.new_counts.clone_from(&variants.old_counts);
    merge_filament_slot_values(filaments, profiles_dir, config, skip_modified_gcodes, filament_count, &mut variants)?;
    if let Some(size) = vals::<String>(config, "filament_extruder_variant").filter(|_| !is_snapmaker()).map(Vec::len) {
        let index = vals_mut::<i32>(config, SELF_INDEX)?;
        index.resize(size, 1);
        let filled = variants.new_counts.iter().enumerate().flat_map(|(i, count)| std::iter::repeat_n(i as i32 + 1, *count));
        for (place, filament) in index.iter_mut().zip(filled) {
            *place = filament;
        }
    }
    Ok(())
}

/// cli_project_load.cpp:145-157 `same_setting_value`: equal, one and the same value repeated, or the stated value of each
/// variant that is there now.
fn same_setting_value(
    key: &str, stated: &dyn ConfigOption, used: &dyn ConfigOption, stated_index: &BTreeMap<String, Vec<String>>, printed: &DynamicPrintConfig,
) -> bool {
    use libslic3r::app_slice::{file_value_printed_by_variant, same_value_repeated_options};
    if stated.operator_eq(used).unwrap_or(false) || same_value_repeated_options(Some(stated), Some(used)) {
        return true;
    }
    let (id_key, variant_key) = if with_variant::print().contains(key) {
        ("print_extruder_id", "print_extruder_variant")
    } else if with_variant::filament().contains(key) {
        ("filament_self_index", "filament_extruder_variant")
    } else if with_variant::printer_1().contains(key) || with_variant::printer_2().contains(key) {
        ("printer_extruder_id", "printer_extruder_variant")
    } else {
        return false;
    };
    file_value_printed_by_variant(id_key, variant_key, stated, used, stated_index, printed)
}

/// cli_load_settings.cpp:2814-3148 `merge_loaded_settings`: the merge itself, on `config` (the official `m_print_config`),
/// with `extra` the settings given as flags (filament_colour is read and taken out here, as the official does).
/// `profiles_dir` is this engine's own profiles tree.
pub(crate) fn merge_loaded_settings(
    flags: &MergeFlags, facts: &ProjectFacts, profiles_dir: &Path, config: &mut DynamicPrintConfig, extra: &mut DynamicPrintConfig,
    out: &mut SettingsMerge,
) -> StepResult {
    let up_config_to_date = flags.uptodate == Some(true);
    let skip_modified_gcodes = flags.skip_modified_gcodes == Some(true);
    let is_bbl_3mf = facts.is_bbl_3mf;
    // The project's layer height, for --switch-process when the old system process states none.
    let project_layer_height = float_value(config, "layer_height").unwrap_or(0.);

    let mut presets = LoadedSettingsPresets {
        profiles_dir: profiles_dir.to_string_lossy().into_owned(),
        new_printer_config_is_system: true,
        new_process_config_is_system: true,
        ..Default::default()
    };
    let mut compatibility = PrinterCompatibility {
        upward_compatible_printers: facts.upward_compatible_printers.clone(),
        current_print_compatible_printers: facts.current_print_compatible_printers.clone(),
        ..Default::default()
    };
    read_machine_and_process_files(&mut presets, &flags.load_settings, is_bbl_3mf)?;

    // --load-filaments (B 2446-2571; O 2024-2111).
    let mut use_first_fila_as_default = flags.load_defaultfila == Some(true);
    let mut load_filaments = flags.load_filaments.clone();
    if flags.estimate_mode && load_filaments.is_empty() {
        load_filaments = load_estimate_filaments(&presets, facts)?;
        use_first_fila_as_default = true;
    }
    let mut filaments = LoadedFilamentSettings { load_filament_count: load_filaments.len(), ..Default::default() };
    read_filament_settings_files(&presets, &mut filaments, facts, config, extra, flags, &load_filaments, use_first_fila_as_default)?;
    let filament_count = if facts.filament_count == 0 { filaments.load_filament_count } else { facts.filament_count };

    // B 2630-2634; O 2252-2256
    filaments.disable_wipe_tower_after_mapping = is_bbl_3mf && filaments.load_filament_count > 0 && filaments.set.len() == 1 && !flags.estimate_mode;
    // A different colour is a different filament; with no colours given, the project's own count.
    if filaments.disable_wipe_tower_after_mapping && !extra.has("filament_colour") {
        let distinct: BTreeSet<String> =
            strings(config, "filament_colour").into_iter().map(|colour| colour.to_ascii_uppercase()).filter(|colour| !colour.is_empty()).collect();
        if distinct.len() > 1 {
            filaments.disable_wipe_tower_after_mapping = false;
        }
    }

    update_project_presets(&mut presets, &mut filaments, &mut compatibility, facts, flags, filament_count)?;
    read_preset_compatibility(&presets.profiles_dir, &mut compatibility, facts)?;
    check_process_compatibility(&presets, &mut compatibility, facts, config)?;
    let multi_diameter = check_mixed_nozzle_diameters(&filaments, &presets, facts, config, extra, filament_count)?;
    let mut multi_nozzle_process_values = false;
    if is_bambu() {
        // A system process read in multi-diameter mode (B 3576-3586 at 7aff212).
        let machine = if presets.new_printer_name.is_empty() { &*config } else { &presets.load_machine_config };
        multi_nozzle_process_values = config_def::uses_multi_nozzle_initial_layer_line_width(machine, multi_diameter)?;
        let system = presets.new_process_name.is_empty() || presets.new_process_config_is_system;
        if multi_nozzle_process_values && system && !presets.load_process_config.keys().is_empty() {
            apply_multi_nozzle_process_values(&mut presets.load_process_config)?;
        }
    }
    // `check_estimate_printer_switch` (1558-1565)
    if flags.estimate_mode
        && (presets.new_printer_name.is_empty() || facts.current_printer_name.is_empty() || presets.new_printer_name == facts.current_printer_name)
    {
        return fail(CLI_INVALID_PARAMS, "--estimate-mode needs --load-settings with a different printer"); // B 3041-3045
    }
    let mut orig_variants = Vec::new();
    if is_bambu() && flags.switch_process == Some(true) {
        orig_variants = switch_process(
            &mut presets, &mut compatibility, facts, config, project_layer_height, skip_modified_gcodes, multi_nozzle_process_values,
            &mut out.process_switch,
        )?;
        out.process_switched = compatibility.process_switched;
    }
    apply_project_printer_switch(&presets, &compatibility, facts, config, out)?;

    // One entry per preset in the project's order: process, filament 1 .. filament N, printer.
    let inherits_count = retained_filament_count(facts, config, extra).max(filament_count);
    vals_mut::<String>(config, DIFFERENT_SETTINGS)?.resize(inherits_count + 2, String::new());
    vals_mut::<String>(config, INHERITS_GROUP)?.resize(inherits_count + 2, String::new());
    if !is_bbl_3mf && !presets.different_process_setting.is_empty() {
        set_entry(vals_mut(config, DIFFERENT_SETTINGS)?, 0, presets.different_process_setting.clone());
    }
    let mut variants = VariantIndex::default();
    merge_machine_preset_values(&mut presets, facts, config, up_config_to_date, skip_modified_gcodes, inherits_count, &mut variants)?;

    let mut merged = read_merged_extruder_count(config)?;
    compatibility.project_settings = is_bbl_3mf;
    let merged_extruder_count = vals::<f64>(config, "nozzle_diameter").map_or(merged.new_extruder_count, Vec::len);
    compatibility.tower_follows_printer = compatibility.printer_changed && facts.current_extruder_count != merged_extruder_count;

    let maker_off_the_list = if is_bbl_3mf {
        let different = strings(config, DIFFERENT_SETTINGS).into_iter().next().unwrap_or_default();
        maker_settings_off_the_list(&facts.current_different_settings, &different, config)
    } else {
        DynamicPrintConfig::new()
    };
    let maker_variant_index = libslic3r::app_slice::variant_index_lists(config);

    let mut current_print_variant_count = facts.current_print_variant_count;
    vals_mut::<String>(config, "print_compatible_printers")?;
    if compatibility.process_switched {
        // The matched process is merged already; only the preset bookkeeping is left (BambuStudio.cpp 3963-3998 at 7aff212).
        let switch = &out.process_switch;
        current_print_variant_count = vals_mut::<String>(config, "print_extruder_variant")?.len();
        *vals_mut(config, "print_compatible_printers")? = strings(&presets.load_process_config, "compatible_printers");
        let kept = !switch.kept_keys.is_empty();
        set_entry(vals_mut(config, DIFFERENT_SETTINGS)?, 0, if kept { escape_strings_cstyle(&switch.kept_keys) } else { String::new() });
        set_entry(vals_mut(config, INHERITS_GROUP)?, 0, if kept { switch.to.clone() } else { String::new() });
        let name = if !kept {
            switch.to.clone()
        } else if facts.current_process_name == facts.current_process_system_name {
            format!("{}(auto)", switch.to)
        } else {
            format!("{}(auto)", facts.current_process_name)
        };
        set_text(config, "print_settings_id", &name);
    } else {
        merge_process_preset_values(
            &mut presets, &mut compatibility, config, up_config_to_date, skip_modified_gcodes, &mut variants, &mut current_print_variant_count,
        )?;
    }

    let new_types = read_nozzle_volume_types(&mut merged, compatibility.machine_switch, facts, config, extra)?;
    let new_extruder_variants = read_extruder_variant_names(config, &new_types, merged.new_extruder_count);
    // `record_current_nozzle_variants` (1927-1940)
    let mut current_types = facts.current_nozzle_volume_type.clone();
    if current_types.is_empty() {
        current_types.resize(facts.current_extruder_count, 0);
    }
    if !is_snapmaker() {
        out.current_print_extruder_variants = vals_mut::<String>(config, "print_extruder_variant")?.clone();
    }
    if compatibility.process_switched {
        out.current_print_extruder_variants = orig_variants;
    }
    switch_process_extruder_variants(
        &presets, &merged, &mut compatibility, facts, config, current_print_variant_count, &new_extruder_variants,
    )?;

    // --old-to-new-filament-map: the loaded presets are the new list, kept for the remap, and the filament merge is skipped
    // (BambuStudio.cpp 3064-3077, 4190 at 7aff212).
    if is_bambu() && !flags.old_to_new_filament_map.is_empty() {
        out.remap_new_filaments =
            filaments.loaded.iter().map(|filament| (filament.config.clone(), filament.name.clone(), filament.id.clone())).collect();
    } else {
        merge_filament_preset_values(&mut filaments, &presets.profiles_dir, config, up_config_to_date, skip_modified_gcodes, filament_count)?;
    }
    out.exported.changes_pictures = merge_filament_colours_and_flush_volumes(
        &presets, &mut filaments, &merged, facts, config, extra, out.project_has_filament_colour, filament_count, &new_types, &current_types,
    )?;
    // One whose value the merge changed did not stay, and is reported with the others.
    for key in maker_off_the_list.keys() {
        let (Some(maker), Some(now)) = (maker_off_the_list.option(&key), config.option(&key)) else { continue };
        if same_setting_value(&key, maker, now, &maker_variant_index, config) {
            continue;
        }
        let value = maker.serialize()?;
        compatibility.maker_settings_not_kept.push(key.clone());
        compatibility.maker_values_not_kept.insert(key, value);
    }

    // `report_merged_settings` (2782-2812)
    out.machine_switch = compatibility.machine_switch;
    out.printer_changed = compatibility.printer_changed;
    out.maker_settings_kept = compatibility.maker_settings_kept;
    out.maker_settings_not_kept = compatibility.maker_settings_not_kept;
    out.maker_values_not_kept = compatibility.maker_values_not_kept;
    out.maker_settings_kept.sort();
    out.maker_settings_not_kept.sort();
    out.disable_wipe_tower_after_mapping = filaments.disable_wipe_tower_after_mapping;
    out.new_extruder_count = merged.new_extruder_count;
    out.new_printer_variant_count = merged.new_printer_variant_count;
    out.new_printer_extruder_variants = merged.new_printer_extruder_variants;
    out.new_printer_name.clone_from(&presets.new_printer_name);
    out.exported.printer_model_id.clone_from(&presets.printer_model_id);
    out.new_printer_system_name.clone_from(&presets.new_printer_system_name);
    let names: Vec<&String> = filaments.loaded.iter().map(|filament| &filament.name).collect();
    let changed = if out.machine_switch { format!(" (printer changed to {})", presets.new_printer_name) } else { String::new() };
    emit_event(&json!({"event": "config_normalized", "tag": "SettingsFilesMerged", "printer": presets.new_printer_name,
        "process": presets.new_process_name, "filaments": names, "machine_switch": out.machine_switch,
        "message": format!("Merged the settings files into the project's settings{changed}")}));
    Ok(())
}

/// cli_load_settings.cpp:3150-3193 `disable_tower_after_mapping`: every filament slot holds one filament, so the prime tower
/// goes off, unless wrapping detection with an exclusion area or a smooth timelapse needs it. Whether it went off.
pub(crate) fn disable_tower_after_mapping(
    flags: &MergeFlags, merge: &SettingsMerge, config: &mut DynamicPrintConfig, extra: &DynamicPrintConfig,
) -> CfgResult<bool> {
    if !merge.disable_wipe_tower_after_mapping {
        return Ok(false);
    }
    // The settings as the official reads them here: the flags laid over.
    let mut view = config.clone();
    view.apply(extra, true)?;
    let area = view.option("wrapping_exclude_area").and_then(|opt| opt.as_vector_base()).map_or(0, |area| area.size());
    if bool_value(&view, "enable_wrapping_detection") == Some(true) && area > 0 {
        return Ok(false);
    }
    if is_orca() && vals::<u8>(config, "filament_is_mixed").is_some_and(|mixed| libslic3r::filament_mixer::has_any_mixed_filament(mixed)) {
        return Ok(false);
    }
    let smooth = view.option("timelapse_type").and_then(|opt| opt.get_int().ok()) == Some(1); // tlSmooth
    if flags.enable_timelapse == Some(true) && smooth {
        return Ok(false);
    }
    set_bool(config, "enable_prime_tower", false);
    let different = vals_mut::<String>(config, DIFFERENT_SETTINGS)?;
    if different.is_empty() {
        different.push(String::new());
    }
    if different[0].is_empty() {
        different[0] = "enable_prime_tower".to_owned();
    } else if !unescaped(&different[0]).iter().any(|key| key == "enable_prime_tower") {
        different[0] += ";enable_prime_tower";
    }
    Ok(true)
}

/// What the merge of a run reads beside the settings loaded so far.
pub(crate) struct MergeJob<'a> {
    pub flags: &'a MergeFlags,
    /// The print settings given as flags, by the text of their values (`CliOptions::extra_config`).
    pub given: &'a BTreeMap<String, String>,
    /// Whether the run names presets.
    pub named_presets: bool,
    pub files: &'a crate::cli_named_presets::ProfileFiles<'a>,
    /// Takes what the exported project says of the merge.
    pub exported: &'a std::cell::RefCell<MergedForExport>,
}

/// cli_load_settings.cpp:3195-3250 `update_object_configs_after_switch`: the settings of the objects, their parts and height ranges
/// follow the extruder variants of the printer the project moved to.
fn update_object_configs_after_switch(
    facts: &ProjectFacts, merge: &SettingsMerge, print_config: &DynamicPrintConfig, model: &mut libslic3r::model::Model,
) -> CfgResult<()> {
    // Snapmaker Orca has no variant tables to remap by.
    if !merge.machine_switch || is_snapmaker() {
        return Ok(());
    }
    let (from, to) = (&merge.current_print_extruder_variants, &merge.new_printer_extruder_variants);
    let variant_index: &[i32] = if is_bambu() { &merge.process_switch.variant_index } else { &[] };
    let changed = if merge.process_switched {
        variant_index.len() != from.len() || variant_index.iter().enumerate().any(|(i, &index)| index != i as i32)
    } else {
        facts.current_extruder_count != merge.new_extruder_count || from.len() != merge.new_printer_variant_count
    };
    if !changed {
        return Ok(());
    }
    let keys = with_variant::print();
    let update = |config: &mut libslic3r::model::ModelConfig| -> CfgResult<()> {
        if config.empty() {
            return Ok(());
        }
        let mut own = config.get().clone();
        own.update_values_from_multi_to_multi_2(from, to, print_config, &keys, variant_index)?;
        config.assign_config_data(&own);
        Ok(())
    };
    for object in &mut model.objects {
        update(&mut object.config)?;
        for volume in object.volumes.iter_mut().filter(|volume| volume.is_model_part() || volume.is_modifier()) {
            update(&mut volume.config)?;
        }
        for range in object.layer_config_ranges.values_mut() {
            update(range)?;
        }
    }
    Ok(())
}

/// cli_load_slice_inputs.cpp:412-456: what became of the settings the project's maker changed.
fn report_maker_settings(merge: &SettingsMerge, config: &DynamicPrintConfig) {
    let (kept, not_kept) = (&merge.maker_settings_kept, &merge.maker_settings_not_kept);
    if kept.is_empty() && not_kept.is_empty() {
        return;
    }
    let mut message = Vec::new();
    if !kept.is_empty() {
        message.push(format!("The process settings the project's maker changed stay over the new process: {}.", kept.join(", ")));
    }
    if !not_kept.is_empty() {
        message.push(format!("Not kept, the new printer or the process given decides them: {}.", not_kept.join(", ")));
    }
    // Each setting not kept, with the maker's value and the value the run has now.
    let values: BTreeMap<&String, Value> = not_kept
        .iter()
        .map(|key| (key, json!({"maker": merge.maker_values_not_kept.get(key), "now": if config.has(key) { config.opt_serialize(key).ok() } else { None }})))
        .collect();
    emit_event(&json!({"event": "presets_resolved", "tag": "MakerSettingsKept", "kept": kept, "not_kept": not_kept, "not_kept_values": values,
        "message": message.join(" ")}));
}

/// The steps of a run over a project (`ProjectSettingsSteps`): its settings files and the merge, on the project's settings as
/// loaded. `file` is what the project states.
pub(crate) fn project_settings_steps(
    job: Option<&MergeJob>, base: &mut libslic3r::app_slice::BaseSettings, file: &libslic3r::app_slice::ProjectFile<'_>, model: &mut libslic3r::model::Model,
) -> anyhow::Result<ProjectMerge> {
    // cli_load_project_archive.cpp:811-823
    let of_app = file.is_bbl_3mf || file.trailing_port;
    let mut facts = if of_app { ProjectFacts::read(file.settings)? } else { ProjectFacts::of_model_files() };
    facts.is_bbl_3mf = file.is_bbl_3mf;
    let merge = match job {
        Some(job) => merge_settings(job, base, &facts, Some(model))?,
        None => SettingsMerge::default(),
    };
    let value_of = |key: &String| (key.clone(), merge.maker_values_not_kept.get(key).cloned());
    Ok(ProjectMerge {
        machine_switch: merge.machine_switch,
        printer_changed: merge.printer_changed,
        new_printer_name: merge.new_printer_name.clone(),
        new_printer_system_name: merge.new_printer_system_name.clone(),
        project_extruder_count: facts.current_extruder_count,
        current_printer_name: facts.current_printer_name,
        current_printer_system_name: facts.current_printer_system_name,
        current_printer_model: facts.current_printer_model,
        maker_settings_not_kept: merge.maker_settings_not_kept.iter().map(value_of).collect(),
        project_printer: if of_app { printer_shape(file.settings) } else { PrinterShape::default() },
        shape_of: printer_shape,
    })
}

/// cli_load_slice_inputs.cpp:334-464 `merge_slice_settings`, for model files.
pub(crate) fn merge_slice_settings(job: &MergeJob, base: &mut libslic3r::app_slice::BaseSettings) -> anyhow::Result<()> {
    merge_settings(job, base, &ProjectFacts::of_model_files(), None).map(|_| ())
}

/// `merge_slice_settings`, for the model files or the project of the run. `model` is the project's.
fn merge_settings(
    job: &MergeJob, base: &mut libslic3r::app_slice::BaseSettings, facts: &ProjectFacts, model: Option<&mut libslic3r::model::Model>,
) -> anyhow::Result<SettingsMerge> {
    let mut extra = DynamicPrintConfig::new();
    for (key, text) in job.given {
        extra.set_deserialize_strict(key, text, false)?;
    }
    if !job.flags.wants_settings_merge(&extra) {
        // cli_load_slice_inputs.cpp:367-377: a remap with no settings merge has no new presets and refuses.
        if let Err(StepError { code, message }) = filament_remap::apply_filament_remap(&job.flags.old_to_new_filament_map, &[], &extra, &mut base.config, model) {
            return Err(libslic3r::app_slice::plate_checks::PlateRefusal { text: format!("Error: {message}"), sentence: message, code }.into());
        }
        return Ok(SettingsMerge::default());
    }
    let mut merge = SettingsMerge {
        project_has_filament_colour: job.named_presets
            || model.is_some()
            || job.files.iter().any(|(_, path)| crate::cli_json_config::json_file_has_key(*path, "filament_colour")),
        ..Default::default()
    };
    let given = extra.clone();
    let profiles_dir = crate::cli_named_presets::this_engine_profiles_dir().unwrap_or_default();
    let config = &mut base.config;
    let merged = merge_loaded_settings(job.flags, facts, &profiles_dir, config, &mut extra, &mut merge);
    if let Err(StepError { code, message }) = merged {
        emit_event(&json!({"event": "config_refused", "tag": "SettingsFilesRefused", "message": message}));
        return Err(libslic3r::app_slice::plate_checks::PlateRefusal { text: format!("Error: {message}"), sentence: message, code }.into());
    }
    merge.exported.changes_pictures |= merge.machine_switch || merge.printer_changed;
    job.exported.borrow_mut().clone_from(&merge.exported);
    if is_bambu() {
        if job.flags.switch_process == Some(true) {
            record_process_switch(&merge.process_switch, merge.process_switched);
        }
        // cli_filament_config.cpp:486 `ensure_vector_config_sizes`: without a filament named the colours have no entry.
        let colours = vals_mut::<String>(config, "filament_colour")?;
        if colours.is_empty() {
            colours.push("#FFFFFF".to_owned());
        }
    }
    let of_project = model.is_some();
    let mut model = model;
    if let Some(model) = &mut model {
        update_object_configs_after_switch(facts, &merge, config, model)?;
    }
    let remapped = filament_remap::apply_filament_remap(&job.flags.old_to_new_filament_map, &merge.remap_new_filaments, &given, config, model);
    if let Err(StepError { code, message }) = remapped {
        emit_event(&json!({"event": "config_refused", "tag": "FilamentRemapRefused", "message": message}));
        return Err(libslic3r::app_slice::plate_checks::PlateRefusal { text: format!("Error: {message}"), sentence: message, code }.into());
    }
    if of_project {
        report_maker_settings(&merge, config);
    }
    if disable_tower_after_mapping(job.flags, &merge, config, &extra)? {
        emit_event(&json!({"event": "config_normalized", "tag": "PrimeTowerOffOneFilament",
            "message": "Every filament slot holds the same filament: the prime tower is off"}));
    }
    for key in given.keys().into_iter().chain(extra.keys()) {
        let text = |config: &DynamicPrintConfig| config.has(&key).then(|| config.opt_serialize(&key)).transpose();
        let now = text(&extra)?;
        if now != text(&given)? {
            base.flags_changed.insert(key, now);
        }
    }
    Ok(merge)
}
