//! The settings a Bambu Studio project starts from: the presets this engine ships, with the file's settings over them
//! (src/cli_load_project_archive.cpp `load_desktop_project_presets`, `resolve_bambu_project_profiles`).

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

use anyhow::{Context, Result};
use serde_json::{json, Value};

use crate::config::{
    ConfigBase, ConfigOption, ConfigOptionFloats, ConfigOptionFloatsNullable, ConfigOptionInts, ConfigOptionResolver, ConfigOptionString,
    ConfigOptionStrings, ForwardCompatibilitySubstitutionRule,
};
use crate::preset::Preset;
use crate::preset_bundle::{LoadConfigBundleAttribute, LoadConfigBundleAttributes, PresetBundle, PresetPreferences};
use crate::print_config::config_def::DynamicPrintConfig;

/// `config_id_text(config, key)` (src/cli_json_config.cpp): the text of a setting that names a preset, the first one of a
/// list.
fn config_id_text(config: &DynamicPrintConfig, key: &str) -> String {
    let Some(option) = config.option(key) else { return String::new() };
    if let Some(text) = option.as_any().downcast_ref::<ConfigOptionString>() {
        return text.value.clone();
    }
    option.as_any().downcast_ref::<ConfigOptionStrings>().and_then(|list| list.values.first().cloned()).unwrap_or_default()
}

/// The directory of the profiles this engine ships, beside the program (`engine_profiles_dir`).
fn profiles_dir() -> Option<PathBuf> {
    let program = std::env::current_exe().ok()?.canonicalize().ok()?;
    Some(crate::model_arrange::engine_resources_root(program.parent()?)?.join("profiles"))
}

/// src/cli_load_project_archive.cpp 1084-1093: what the program says when the three presets the settings name are not all
/// the engine's own, and the project's settings are sliced as they are.
pub fn preset_resolution_failed_event() -> Value {
    let text = |path: Option<PathBuf>| path.map(|p| p.display().to_string()).unwrap_or_default();
    let exe_dir = std::env::current_exe().ok().and_then(|p| p.canonicalize().ok()).and_then(|p| p.parent().map(Path::to_path_buf));
    json!({"event": "preset_resolution_failed", "exe_dir": text(exe_dir),
        "message": "Presets were not resolved; slicing from the flat 3MF config",
        "profiles_dir": text(profiles_dir().and_then(|p| p.canonicalize().ok())), "tag": "FlatThreeMfConfigFallback"})
}

/// The vendors of `<dir>/<vendor>.json`, in the order of the directory, without the blacklist.
fn vendors(dir: &Path) -> Vec<String> {
    let Ok(entries) = std::fs::read_dir(dir) else { return Vec::new() };
    entries
        .filter_map(|entry| {
            let path = entry.ok()?.path();
            (path.extension()? == "json").then(|| path.file_stem()?.to_str().map(str::to_owned)).flatten()
        })
        .filter(|name| name != "blacklist")
        .collect()
}

/// src/cli_load_project_archive.cpp:912-1148 `resolve_bambu_project_profiles`: `full_config()` of the shipped presets the
/// settings name, over which the project's settings go; `None` when the engine does not ship all three.
///
/// The C++ loads every vendor. A name is looked up as a whole, so a vendor whose list does not hold one of the three
/// names cannot change the result and is not read.
pub(super) fn shipped_presets_config(config: &DynamicPrintConfig) -> Result<Option<DynamicPrintConfig>> {
    let printer_name = config_id_text(config, "printer_settings_id");
    let print_name = config_id_text(config, "print_settings_id");
    let filament_name = config_id_text(config, "filament_settings_id");
    let Some(dir) = profiles_dir().filter(|_| !printer_name.is_empty() && !print_name.is_empty() && !filament_name.is_empty()) else {
        return Ok(None);
    };
    let path = dir.to_str().context("The path of the profiles is not UTF-8")?;

    let mut bundle = PresetBundle::new();
    let mut first_vendor = true;
    for vendor in vendors(&dir) {
        let list = std::fs::read_to_string(dir.join(format!("{vendor}.json"))).unwrap_or_default();
        if ![&printer_name, &print_name, &filament_name].iter().any(|name| list.contains(name.as_str())) {
            continue;
        }
        let flags = if first_vendor {
            LoadConfigBundleAttributes::new(LoadConfigBundleAttribute::LoadSystem)
        } else {
            LoadConfigBundleAttributes::default()
        };
        // A vendor that fails to load is skipped.
        if bundle.load_vendor_configs_from_json(path, &vendor, flags, ForwardCompatibilitySubstitutionRule::EnableSilent).is_ok() {
            first_vendor = false;
        }
    }

    let ok_printer = bundle.printers.select_preset_by_name(&printer_name, true, false);
    let ok_print = bundle.prints.select_preset_by_name(&print_name, true, false);
    let ok_filament = bundle.filaments.select_preset_by_name(&filament_name, true, false);
    // Only the presets named, not the ones the selection falls back to.
    if !(ok_printer
        && ok_print
        && ok_filament
        && bundle.printers.get_edited_preset().name == printer_name
        && bundle.prints.get_edited_preset().name == print_name
        && bundle.filaments.get_edited_preset().name == filament_name)
    {
        return Ok(None);
    }
    Ok(Some(bundle.full_config(true, None, None)?))
}

/// The settings `config` holds, in the form of a settings file.
pub fn settings_of_config(config: &DynamicPrintConfig) -> Value {
    let mut settings = serde_json::Map::new();
    for key in config.keys() {
        let Some(option) = config.option(&key) else { continue };
        // SETTINGS_IN_FULL (faithful): each number with all its digits, `124.9375%`. `=0`: only those of a list of plain
        // numbers, and the six digits of a setting's text for the others.
        let exact = match crate::faithful_gate("SETTINGS_IN_FULL") {
            true => super::numbers_in_full(option).ok().flatten(),
            false => option.as_any().downcast_ref::<ConfigOptionFloats>().map(|o| o.values.iter().map(f64::to_string).collect()),
        };
        let value = match exact {
            Some(value) => value,
            None => match option.as_vector_base().and_then(|vector| vector.vserialize().ok()) {
                Some(elements) => Value::Array(elements.into_iter().map(Value::String).collect()),
                None => Value::String(config.opt_serialize(&key).unwrap_or_default()),
            },
        };
        settings.insert(key, value);
    }
    Value::Object(settings)
}

/// `base_config.apply(config, true)`: the settings that only the shipped presets have join those of the project.
/// `project` holds the engine's defaults with the file's settings over them.
pub(super) fn add_settings_of_shipped_presets(settings: &mut Value, project: &DynamicPrintConfig, shipped: &DynamicPrintConfig) {
    let mut only_shipped = DynamicPrintConfig::new();
    let keys: Vec<String> = shipped.keys().into_iter().filter(|key| !project.has(key)).collect();
    if only_shipped.apply_only(shipped, &keys, true).is_err() {
        return;
    }
    if let (Some(to), Value::Object(from)) = (settings.as_object_mut(), settings_of_config(&only_shipped)) {
        to.extend(from);
    }
}

/// What a project's load over the shipped presets gives (src/cli_load_project_archive.cpp:202-402
/// `load_desktop_project_presets`).
pub(super) enum DesktopLoad {
    /// `rebased`: every key the maker did not change takes the preset's value.
    Rebased(Box<DynamicPrintConfig>),
    /// The file's own settings are sliced, and why.
    Skipped(String),
}

/// The staged copy of the profiles as `<data_dir>/system`, which the bundle's own entry point reads.
pub fn stage_system_presets(prefix: &str) -> Result<Option<tempfile::TempDir>> {
    let Some(profiles) = profiles_dir() else { return Ok(None) };
    let staging = tempfile::Builder::new().prefix(prefix).tempdir().context("Creating the staging directory")?;
    let system = staging.path().join("system");
    std::fs::create_dir_all(&system)?;
    for entry in std::fs::read_dir(&profiles)? {
        let from = entry?.path();
        let Some(name) = from.file_name() else { continue };
        if from.is_dir() {
            stage_vendor_dir(&from, &system.join(name))?;
        } else if from.extension().is_some_and(|e| e == "json") && from.file_stem().is_some_and(|stem| stem != "blacklist") {
            std::fs::copy(&from, system.join(name))?;
        }
    }
    Ok(Some(staging))
}

#[cfg(unix)]
fn stage_vendor_dir(from: &Path, to: &Path) -> std::io::Result<()> {
    std::os::unix::fs::symlink(from, to)
}

#[cfg(not(unix))]
fn stage_vendor_dir(from: &Path, to: &Path) -> std::io::Result<()> {
    std::fs::create_dir_all(to)?;
    for entry in std::fs::read_dir(from)? {
        let path = entry?.path();
        let Some(name) = path.file_name() else { continue };
        if path.is_dir() {
            stage_vendor_dir(&path, &to.join(name))?;
        } else {
            std::fs::copy(&path, to.join(name))?;
        }
    }
    Ok(())
}

/// `project_settings_json` + `json_scalar_text`: a setting as the file states it.
fn file_text(settings: &Value, key: &str) -> String {
    settings.get(key).and_then(Value::as_str).unwrap_or_default().to_owned()
}

fn doubles(config: &DynamicPrintConfig, key: &str) -> Option<Vec<f64>> {
    let any = config.option(key)?.as_any();
    any.downcast_ref::<ConfigOptionFloats>()
        .map(|o| o.values.clone())
        .or_else(|| any.downcast_ref::<ConfigOptionFloatsNullable>().map(|o| o.values.clone()))
}

/// src/cli_load_project_archive.cpp:202-402 `load_desktop_project_presets`, the Bambu Studio build: the project's
/// settings loaded over the system presets as the desktop app loads them (`PresetBundle::load_config_model`,
/// `full_config(false)`). `config` is the file's configuration over the defaults, `file_settings` the file's own text.
pub(super) fn load_desktop_project_presets(
    input: &Path, config: &DynamicPrintConfig, file_settings: &Value, embedded: &[Preset], file_version: crate::semver::Semver,
) -> Result<DesktopLoad> {
    let Some(staging) = stage_system_presets("slicer_cli_project-")? else {
        return Ok(DesktopLoad::Skipped("No profiles tree was found beside this binary.".into()));
    };
    crate::log_sink::set_data_dir(staging.path().to_str().context("The staging path is not UTF-8")?);
    let loaded = rebased_on_system_presets(input, config, file_settings, embedded, file_version);
    crate::log_sink::set_data_dir("");
    Ok(loaded.unwrap_or_else(|error| DesktopLoad::Skipped(error.to_string())))
}

fn rebased_on_system_presets(
    input: &Path, config: &DynamicPrintConfig, file_settings: &Value, embedded: &[Preset], file_version: crate::semver::Semver,
) -> Result<DesktopLoad> {
    let mut bundle = PresetBundle::new();
    let mut app_config = crate::app_config::AppConfig::new();
    bundle.load_presets(&mut app_config, ForwardCompatibilitySubstitutionRule::EnableSilent, &PresetPreferences::default())?;

    // The names the file states, not the ones the loader put in place of a name it does not know.
    let or_config = |text: String, key: &str| if text.is_empty() { config_id_text(config, key) } else { text };
    let file_printer = or_config(file_text(file_settings, "printer_settings_id"), "printer_settings_id");
    let file_process = or_config(file_text(file_settings, "print_settings_id"), "print_settings_id");

    // The presets saved inside the project and the file's own nozzle rack (src/desktop_presets.cpp:784-803).
    if !embedded.is_empty() {
        bundle.load_project_embedded_presets(&mut embedded.to_vec(), ForwardCompatibilitySubstitutionRule::Enable)?;
    }
    let mut file_nozzle_keys = DynamicPrintConfig::new();
    for key in [
        "nozzle_volume_type",
        "extruder_nozzle_stats",
        "extruder_nozzle_stats_new",
        "extruder_nozzle_count",
        "extruder_nozzle_volume_type",
        "extruder_nozzle_diameter",
        "extruder_nozzle_slot",
    ] {
        if config.has(key) {
            file_nozzle_keys.apply_only(config, &[key.to_owned()], false)?;
        }
    }
    // `project_presets_shipped` (src/cli_named_presets.cpp:197-210)
    if file_printer.is_empty()
        || file_process.is_empty()
        || bundle.printers.find_preset(&file_printer, false).is_none()
        || bundle.prints.find_preset(&file_process, false).is_none()
    {
        return Ok(DesktopLoad::Skipped(format!("this engine ships no '{file_printer}' / '{file_process}' system preset")));
    }
    // The tower's plate positions, as the desktop keeps them across the load (Plater.cpp 6380-6389).
    let towers: Vec<(&str, ConfigOptionFloats)> = ["wipe_tower_x", "wipe_tower_y"]
        .into_iter()
        .filter_map(|key| Some((key, ConfigOptionFloats::from_values(doubles(config, key)?))))
        .collect();

    bundle.load_config_model(input.to_str().context("The project's path is not UTF-8")?, config.clone(), file_version)?;
    // The file's nozzles win over the selected printer's (NozzleInventory::open_project, Plater.cpp 12160).
    bundle.nozzle_open_project(&file_nozzle_keys)?;
    let mut rebased = bundle.full_config(false, None, None)?;

    let file_filaments = crate::g_code::front_end_project_filament_count(config);
    let rebased_filaments = crate::g_code::front_end_project_filament_count(&rebased);
    let mut unavailable = None;
    if file_filaments != 0 && rebased_filaments != file_filaments {
        unavailable = Some(format!(
            "the system presets the project names describe {rebased_filaments} filament(s) where the file states {file_filaments}"
        ));
    }
    let extruder_count = |c: &DynamicPrintConfig| doubles(c, "nozzle_diameter").map_or(0, |values| values.len());
    if unavailable.is_none() && extruder_count(config) != 0 && extruder_count(&rebased) != extruder_count(config) {
        unavailable = Some(format!(
            "the printer preset the project names has {} extruder(s) where the file states {}",
            extruder_count(&rebased),
            extruder_count(config)
        ));
    }
    if let Some(reason) = unavailable {
        return Ok(DesktopLoad::Skipped(reason));
    }
    for (key, values) in towers {
        rebased.set_key_value(key, Box::new(values));
    }
    Ok(DesktopLoad::Rebased(Box::new(rebased)))
}

/// src/cli_project_load.cpp:50-69 `same_value_repeated`: two lists that hold one and the same value, whatever their
/// lengths.
pub fn same_value_repeated_options(a: Option<&dyn ConfigOption>, b: Option<&dyn ConfigOption>) -> bool {
    let elements = |o: Option<&dyn ConfigOption>| o?.as_vector_base()?.vserialize().ok();
    let (Some(a), Some(b)) = (elements(a), elements(b)) else { return false };
    !a.is_empty() && !b.is_empty() && a.iter().chain(&b).all(|e| *e == a[0])
}

fn same_value_repeated(a: &DynamicPrintConfig, b: &DynamicPrintConfig, key: &str) -> bool {
    same_value_repeated_options(a.option(key), b.option(key))
}

/// src/cli_project_load.cpp:136-145 `settings_replaced_by_presets`
pub(super) fn settings_replaced_by_presets(file: &DynamicPrintConfig, loaded: &DynamicPrintConfig) -> Result<Vec<String>> {
    Ok(file
        .diff(loaded)?
        .into_iter()
        .filter(|key| key != "different_settings_to_system" && key != "inherits_group" && !same_value_repeated(file, loaded, key))
        .collect())
}

/// src/cli_load_project_archive.cpp:363-371: of the settings the presets replaced, the values the file states:
/// as the engine read each, and its text in the file.
pub(super) fn replaced_file_values(replaced: &[String], file: &DynamicPrintConfig, file_settings: &Value) -> BTreeMap<String, Vec<String>> {
    let mut values = BTreeMap::new();
    for key in replaced {
        let Some(stated) = file_settings.get(key) else { continue };
        let of_key: &mut Vec<String> = values.entry(key.clone()).or_default();
        of_key.push(file.opt_serialize(key).unwrap_or_default());
        if let Some(text) = stated.as_str() {
            of_key.push(text.to_owned());
        }
    }
    values
}

/// src/cli_load_project_archive.cpp:391-397 (the front end for 7aff212): the lists that index the file's per-variant
/// values, for the comparison with what printed ([`keep_replaced_printed_differently`]).
pub(super) fn file_variant_index(file: &DynamicPrintConfig, file_settings: &Value) -> BTreeMap<String, Vec<String>> {
    VARIANT_INDEX
        .iter()
        .filter(|key| file_settings.get(**key).is_some())
        .filter_map(|key| Some((key.to_string(), file.option(key)?.as_vector_base()?.vserialize().ok()?)))
        .collect()
}

/// src/cli_project_load.cpp:159-166 `variant_index_lists`: the lists that index a configuration's per-variant values.
pub fn variant_index_lists(config: &DynamicPrintConfig) -> BTreeMap<String, Vec<String>> {
    VARIANT_INDEX.iter().filter_map(|key| Some((key.to_string(), config.option(key)?.as_vector_base()?.vserialize().ok()?))).collect()
}

/// The keys that index each preset type's per-variant lists (Preset::get_extruder_names_and_keysets, Preset.cpp
/// 957-980) and filament_self_index.
const VARIANT_INDEX: [&str; 6] = [
    "print_extruder_id",
    "print_extruder_variant",
    "printer_extruder_id",
    "printer_extruder_variant",
    "filament_extruder_variant",
    "filament_self_index",
];

/// src/cli_project_load.cpp:71-131 `narrowed_file_value_printed` (the front end for 7aff212): a file's per-variant
/// value, narrowed to the variants the print used, holds the printed value. The print keeps, for each extruder (each
/// filament for a filament setting), the value at the position whose variant name and, where the list has one,
/// extruder or filament number match the extruder's (DynamicPrintConfig::get_index_for_extruder); the printed
/// configuration states the variant and number of each value it holds, so the file's value is narrowed by the same
/// match. A `printer_options_with_variant_2` setting holds two values per variant.
fn narrowed_file_value_printed(
    key: &str, stated: &dyn ConfigOption, used: &dyn ConfigOption, file_index: &BTreeMap<String, Vec<String>>, printed: &DynamicPrintConfig,
) -> bool {
    use crate::print_config::config_def::{
        filament_options_with_variant, print_options_with_variant, printer_options_with_variant_1, printer_options_with_variant_2,
    };
    let (id_key, variant_key) = if print_options_with_variant.contains(key) {
        ("print_extruder_id", "print_extruder_variant")
    } else if filament_options_with_variant.contains(key) {
        ("filament_self_index", "filament_extruder_variant")
    } else if printer_options_with_variant_1.contains(key) || printer_options_with_variant_2.contains(key) {
        ("printer_extruder_id", "printer_extruder_variant")
    } else {
        return false;
    };
    file_value_printed_by_variant(id_key, variant_key, stated, used, file_index, printed)
}

/// src/cli_project_load.cpp:100-143, the match of a setting whose values `variant_key` and `id_key` index.
pub fn file_value_printed_by_variant(
    id_key: &str, variant_key: &str, stated: &dyn ConfigOption, used: &dyn ConfigOption, file_index: &BTreeMap<String, Vec<String>>,
    printed: &DynamicPrintConfig,
) -> bool {
    let elements = |o: Option<&dyn ConfigOption>| o?.as_vector_base()?.vserialize().ok();
    let (Some(file_values), Some(used_values), Some(printed_variant_names)) =
        (elements(Some(stated)), elements(Some(used)), elements(printed.option(variant_key)))
    else {
        return false;
    };
    let Some(file_variants) = file_index.get(variant_key).filter(|v| !v.is_empty()) else { return false };
    if printed_variant_names.is_empty() {
        return false;
    }
    let stride = file_values.len() / file_variants.len();
    if stride == 0 || file_values.len() != stride * file_variants.len() || used_values.len() != stride * printed_variant_names.len() {
        return false;
    }
    // The numbers, where both lists hold one per variant.
    let printed_ids = elements(printed.option(id_key)).unwrap_or_default();
    let ids = file_index.get(id_key).filter(|ids| ids.len() == file_variants.len() && printed_ids.len() == printed_variant_names.len());
    let adds_variants = crate::faithful_gate("REPLACED_VALUES_OF_NEW_VARIANTS");
    let mut compared = false; // no variant in common: the file's value printed nowhere
    for (p, name) in printed_variant_names.iter().enumerate() {
        let mut place = (0..file_variants.len()).find(|&j| file_variants[j] == *name && ids.is_none_or(|ids| ids[j] == printed_ids[p]));
        if place.is_none() {
            if !adds_variants {
                return false;
            }
            // A variant the file does not state at all: the new printer's preset adds it, and it replaces no value of the
            // file. A variant the file states for another extruder is compared with that value.
            place = file_variants.iter().position(|variant| variant == name);
        }
        let Some(j) = place else { continue };
        compared = true;
        if file_values[j * stride..(j + 1) * stride] != used_values[p * stride..(p + 1) * stride] {
            return false;
        }
    }
    compared
}

/// src/cli_project_load.cpp:71-134 `keep_replaced_printed_differently`: of the settings the load replaced, those
/// the print used with another value than the file's. Left out: a setting the command line wrote, the keys that
/// index the presets' lists per variant, a setting the app does not show (no label, or the developer mode), and
/// a setting of the project itself (the keys of a new PresetBundle's `project_config`: `s_project_options`,
/// PresetBundle.cpp 59-95, 428). A file value with one entry per variant is narrowed to the variants the print used, by
/// the file's own index lists (`file_variant_index`), before it is compared (196-199 in the front end for 7aff212, gate
/// PIN_7AFF212_CLI).
pub(super) fn keep_replaced_printed_differently(
    replaced: &mut Vec<String>, file_values: &BTreeMap<String, Vec<String>>, file_variant_index: &BTreeMap<String, Vec<String>>,
    printed: &DynamicPrintConfig, command_line: &BTreeSet<String>, project_options: Option<&[&str]>,
) {
    // An engine with a load of its own has no settings per variant to narrow.
    let narrows = project_options.is_none() && crate::faithful_gate("PIN_7AFF212_CLI");
    replaced.retain(|key| {
        if command_line.contains(key) || VARIANT_INDEX.contains(&key.as_str()) {
            return false;
        }
        let Some(def) = crate::print_config::config_def::print_config_def().get(key) else { return false };
        if def.label.is_empty() || def.mode == crate::config::ConfigOptionMode::ComDevelop {
            return false;
        }
        if project_options.map_or_else(|| crate::preset_bundle::S_PROJECT_OPTIONS.contains(&key.as_str()), |options| options.contains(&key.as_str())) {
            return false;
        }
        let (Some(used), Some(file)) = (printed.option(key), file_values.get(key)) else { return false };
        let used_text = used.serialize().unwrap_or_default();
        for value in file {
            if *value == used_text {
                return false;
            }
            let mut stated = used.clone();
            if !matches!(stated.deserialize(value, false), Ok(true)) {
                continue;
            }
            if stated.operator_eq(used).unwrap_or(false) || same_value_repeated_options(Some(stated.as_ref()), Some(used)) {
                return false;
            }
            if narrows && narrowed_file_value_printed(key, stated.as_ref(), used, file_variant_index, printed) {
                return false;
            }
        }
        true
    });
}

/// The event of a load over the presets (src/cli_load_project_archive.cpp:372-401).
pub(super) fn desktop_load_event(loaded: &DesktopLoad, file: &DynamicPrintConfig) -> Result<Value> {
    Ok(match loaded {
        DesktopLoad::Rebased(rebased) => json!({
            "event": "config_normalized",
            "tag": "ProjectRebasedOnSystemPresets",
            "printer_settings_id": config_id_text(rebased, "printer_settings_id"),
            "print_settings_id": config_id_text(rebased, "print_settings_id"),
            "replaced_settings": settings_replaced_by_presets(file, rebased)?.into_iter().collect::<BTreeSet<_>>(),
            "message": "The project was loaded over this engine's system presets, as the desktop loads it: \
                        every key the maker did not change takes the preset's value",
        }),
        DesktopLoad::Skipped(reason) => json!({
            "event": "config_normalized",
            "tag": "ProjectPresetRebaseSkipped",
            "reason": reason,
            "message": format!("The project keeps the values the file states: {reason}"),
        }),
    })
}

/// `accepted_3mf_nozzle_map` (src/cli_load_project_archive.cpp:1166-1177): the nozzle map the file states stays through
/// the load.
pub(super) fn keep_file_nozzle_map(config: &mut DynamicPrintConfig, file: &DynamicPrintConfig) {
    if let Some(map) = file.option("filament_nozzle_map").and_then(|o| o.as_any().downcast_ref::<ConfigOptionInts>()) {
        config.set_key_value("filament_nozzle_map", Box::new(ConfigOptionInts::from_values(map.values.clone())));
    }
}

/// src/cli_slice_export.cpp:202-229 and src/desktop_presets.cpp:806-850 `record_changed_settings`, the Bambu Studio build:
/// lists in the project's `different_settings_to_system` what the settings change of the presets they name; of what is not
/// listed yet, only the settings in `given` where it is there. A project whose presets the engine does not ship keeps its
/// list. The error says why nothing could be listed.
pub fn record_changed_settings(path: &str, project: &mut DynamicPrintConfig, embedded: &[Preset], given: Option<&BTreeSet<String>>) -> Result<(), String> {
    let staging = stage_system_presets("slicer_cli_project-").map_err(|e| e.to_string())?.ok_or("No profiles tree was found beside this binary.")?;
    crate::log_sink::set_data_dir(staging.path().to_str().ok_or("The staging path is not UTF-8")?);
    let recorded = list_changed_settings(path, project, embedded, given);
    crate::log_sink::set_data_dir("");
    recorded.map_err(|e| e.to_string())
}

fn list_changed_settings(path: &str, project: &mut DynamicPrintConfig, embedded: &[Preset], given: Option<&BTreeSet<String>>) -> Result<()> {
    let mut bundle = PresetBundle::new();
    let mut app_config = crate::app_config::AppConfig::new();
    bundle.load_presets(&mut app_config, ForwardCompatibilitySubstitutionRule::EnableSilent, &PresetPreferences::default())?;
    if !embedded.is_empty() {
        bundle.load_project_embedded_presets(&mut embedded.to_vec(), ForwardCompatibilitySubstitutionRule::Enable)?;
    }
    // `project_presets_shipped` (src/cli_named_presets.cpp:197-210)
    let (printer, process) = (config_id_text(project, "printer_settings_id"), config_id_text(project, "print_settings_id"));
    if printer.is_empty() || process.is_empty() || bundle.printers.find_preset(&printer, false).is_none() || bundle.prints.find_preset(&process, false).is_none() {
        return Ok(());
    }
    list_changed_over_presets(project, given, |copy| {
        let version = crate::semver::Semver::parse(crate::semver::slic3r_version()).unwrap_or_default();
        bundle.load_config_model(path, copy, version)?;
        Ok(bundle.full_config(false, None, None)?)
    })
}

/// src/desktop_presets.cpp:812-845, what is the same with every engine's bundle: `over_presets` loads the settings it is given
/// over the presets they name and gives the whole configuration of them.
pub fn list_changed_over_presets(
    project: &mut DynamicPrintConfig,
    given: Option<&BTreeSet<String>>,
    over_presets: impl FnOnce(DynamicPrintConfig) -> Result<DynamicPrintConfig>,
) -> Result<()> {
    const LIST: &str = "different_settings_to_system";
    let strings = |config: &DynamicPrintConfig, key: &str| {
        config.option(key).and_then(|option| option.as_any().downcast_ref::<ConfigOptionStrings>()).map(|list| list.values.clone())
    };
    let slots = strings(project, "filament_settings_id").map_or(1, |names| names.len()) + 2;
    // Every key listed as changed: the load then replaces none of the sliced values with a preset's, and the presets the
    // bundle ends with are the run's own settings over their system presets.
    let mut copy = project.clone();
    let every_key = crate::config::escape_strings_cstyle(&ConfigBase::keys(&copy));
    copy.set_key_value(LIST, Box::new(ConfigOptionStrings::from_values(vec![every_key; slots])));
    let mut changed = strings(&over_presets(copy)?, LIST).unwrap_or_default();
    changed.resize(slots, String::new());
    let mut listed = strings(project, LIST).unwrap_or_default();
    listed.resize(slots, String::new());
    for (listed, changed) in listed.iter_mut().zip(&changed) {
        let (mut keys, mut found) = (Vec::new(), Vec::new());
        crate::config::unescape_strings_cstyle(listed, &mut keys);
        crate::config::unescape_strings_cstyle(changed, &mut found);
        for key in found {
            if given.is_none_or(|given| given.contains(&key)) && !keys.contains(&key) {
                keys.push(key);
            }
        }
        *listed = crate::config::escape_strings_cstyle(&keys);
    }
    project.set_key_value(LIST, Box::new(ConfigOptionStrings::from_values(listed)));
    Ok(())
}
