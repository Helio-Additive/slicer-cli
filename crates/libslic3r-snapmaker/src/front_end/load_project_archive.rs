//! src/cli_load_project_archive.cpp: what the command line does with the settings of a project it has read, before the plates
//! are laid out. The steps, their order and their records are those of the program with Snapmaker Orca's engine.

use super::project_filament_count;
use crate::config_access::ConfigAccess;
use crate::libslic3r_version::{snapmaker_version, SLIC3R_VERSION};
use crate::mixed_filament::mixed_filament_manager_from_config;
use crate::preset::{filament_options, text};
use crate::preset_bundle::{PresetBundle, PROJECT_OPTIONS};
use libslic3r::app_slice::project_load::{LoadedSettings, ProjectLoad, ProjectRefusal};
use libslic3r::app_slice::{cli_error_sentence, emit_event};
use libslic3r::config::{
    CfgResult, ConfigBase, ConfigOption, ConfigOptionFloats, ConfigOptionInt, ConfigOptionResolver, ConfigOptionStrings,
    ConfigSubstitutionContext, ForwardCompatibilitySubstitutionRule,
};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::semver::Semver;
use libslic3r::utils::{CLI_3MF_NOT_SUPPORT_MACHINE_CHANGE, CLI_FILE_VERSION_NOT_SUPPORTED, CLI_INVALID_VALUES_IN_3MF, CLI_POSTPROCESS_NOT_SUPPORTED};
use serde_json::{json, Map, Value};
use std::collections::{BTreeMap, HashMap};

/// The file's own words of the settings [`bambu_value_actions`] converts.
pub type RawValues = BTreeMap<String, String>;

/// The rest of `read_3mf_archive` (132-191) and `load_project_archive` (1109-1360) once the file is read.
pub fn load_project_settings(load: ProjectLoad<'_>) -> Result<LoadedSettings, ProjectRefusal> {
    let ProjectLoad { input, file_settings, mut config, model, substitutions, file_version, metadata, own_application, as_saved, slice_mode, printer_not_in_engine } = load;
    warn_newer_project_schema(&config);
    // 153-167: another program's file is a project too where it names its printer.
    let is_project = own_application || !text(&config, "printer_settings_id").is_empty();
    if is_project && slice_mode {
        normative_check(&config)?;
    }
    // 1220-1240: the maker decides only a warning of `bambu_value_actions`; the load over the presets covers every project.
    let made_by_bambustudio = is_project && !snapmaker_engine_made(metadata);

    let mut loaded = LoadedSettings::default();
    if is_project && !as_saved {
        let rebased = load_desktop_project_presets(input, &config, file_settings, file_version);
        take_rebased(&mut loaded, &mut config, rebased, file_settings);
    }
    let with_replaced = |refusal: ProjectRefusal| ProjectRefusal {
        replaced: loaded.replaced.clone(),
        replaced_file_values: loaded.replaced_file_values.clone(),
        ..refusal
    };
    let actions = |raw: &RawValues, support_type: &str, _: bool| bambu_value_actions(raw, support_type, made_by_bambustudio);
    convert_project_object_values(input, file_settings, &mut config, model, substitutions, &actions).map_err(with_replaced)?;
    normalize_project_support_filaments(&mut config, &[]);
    fix_out_of_range_filaments(model, &config);
    check_printer(file_settings, &config, printer_not_in_engine).map_err(with_replaced)?;
    check_project_version(file_version, metadata, &substitutions.unrecogized_keys, snapmaker_engine_made(metadata), snapmaker_version(), SLIC3R_VERSION).map_err(with_replaced)?;
    loaded.project_options = &PROJECT_OPTIONS;
    loaded.config = config;
    Ok(loaded)
}

/// cli_snapmaker.cpp:1261-1275 `warn_newer_project_schema`, with ProjectSchemaVersion.cpp:9-30.
fn warn_newer_project_schema(config: &DynamicPrintConfig) {
    const SUPPORTED: i32 = 1;
    let schema = config.option("project_schema_version").and_then(|opt| opt.get_int().ok()).unwrap_or(1);
    if schema > SUPPORTED {
        emit_event(&json!({"event": "warning", "tag": "NewerProjectSchema", "file_schema": schema, "supported_schema": SUPPORTED,
            "message": format!("The current version of Snapmaker Orca cannot fully load this 3MF file: its project schema {schema} is newer than the {SUPPORTED} this engine reads, so settings it does not know are left out.")}));
    }
}

/// cli_run_steps.cpp:496-513 `normative_check`, on by default in the slice mode.
pub fn normative_check(config: &DynamicPrintConfig) -> Result<(), ProjectRefusal> {
    if config.option("post_process").and_then(|opt| opt.as_vector_base()).is_none_or(|scripts| scripts.size() == 0) {
        return Ok(());
    }
    let message = "The file names post-processing scripts, which the command line does not run; clear post_process in the file (post_process = []), or turn the check off with --normative-check=0";
    emit_event(&json!({"event": "config_refused", "tag": "NormativeCheckFailed", "message": message}));
    Err(ProjectRefusal::new(CLI_POSTPROCESS_NOT_SUPPORTED, message))
}

/// cli_snapmaker.cpp:1188-1193 `snapmaker_engine_made`
pub fn snapmaker_engine_made(metadata: &BTreeMap<String, String>) -> bool {
    let app = metadata.get("Application").map_or("", String::as_str);
    metadata.contains_key("OrcaSlicer") || app.starts_with("Snapmaker_Orca-") || app.starts_with("OrcaSlicer-")
}

/// 366-417: the settings a project was loaded with over the engine's own presets, or why the file's own are kept.
pub fn take_rebased(loaded: &mut LoadedSettings, config: &mut DynamicPrintConfig, rebased: Result<DynamicPrintConfig, String>, file_settings: &Value) {
    match rebased {
        Ok(rebased) => {
            loaded.replace(config, &rebased, file_settings);
            *config = rebased;
            emit_event(&json!({"event": "config_normalized", "tag": "ProjectRebasedOnSystemPresets",
                "printer_settings_id": text(config, "printer_settings_id"), "print_settings_id": text(config, "print_settings_id"),
                "replaced_settings": loaded.replaced,
                "message": "The project was loaded over this engine's system presets, as the desktop loads it: every key the maker did not change takes the preset's value"}));
        }
        // The engine ships no preset to load the project over, so the file's own settings are sliced.
        Err(unavailable) => emit_event(&json!({"event": "config_normalized", "tag": "ProjectPresetRebaseSkipped", "reason": unavailable,
            "message": format!("The project keeps the values the file states: {unavailable}")})),
    }
}

/// The printer and the process preset the file names, not the ones the configuration carries.
pub fn project_preset_names(config: &DynamicPrintConfig, file_settings: &Value) -> (String, String) {
    let name = |key: &str| Some(json_scalar_text(file_settings, key)).filter(|name| !name.is_empty()).unwrap_or_else(|| text(config, key));
    (name("printer_settings_id"), name("print_settings_id"))
}

/// 193-418 `load_desktop_project_presets`: the project's settings over the engine's own presets, as the desktop loads them.
/// The error is the reason the file's own settings are kept for.
fn load_desktop_project_presets(input: &str, config: &DynamicPrintConfig, file_settings: &Value, file_version: &Semver) -> Result<DynamicPrintConfig, String> {
    let program = std::env::current_exe().and_then(|exe| exe.canonicalize()).ok();
    let profiles = program.as_deref().and_then(|exe| super::snapmaker_profiles_dir(exe.parent()?));
    let profiles = profiles.ok_or("No profiles tree was found beside this binary.")?;
    let mut bundle = PresetBundle::new(&profiles).map_err(|e| e.to_string())?;
    let (file_printer, file_process) = project_preset_names(config, file_settings);
    let shipped = !file_printer.is_empty()
        && !file_process.is_empty()
        && bundle.printers.shipped_or_renamed(&file_printer).map_err(|e| e.to_string())?
        && bundle.prints.shipped_or_renamed(&file_process).map_err(|e| e.to_string())?;
    if !shipped {
        return Err(format!("this engine ships no '{file_printer}' / '{file_process}' system preset"));
    }
    let mut rebased = (|| -> CfgResult<DynamicPrintConfig> {
        let mut for_bundle = config.clone();
        widen_filament_settings(&mut for_bundle, config, file_settings, filament_options())?;
        bundle.load_config_model(input, for_bundle, file_version)?;
        bundle.full_config()
    })()
    .map_err(|e| e.to_string())?;
    keep_rebased(config, &mut rebased)?;
    Ok(rebased)
}

/// 317-352: the load is kept only when it describes the filaments and the extruders the file states.
pub fn keep_rebased(config: &DynamicPrintConfig, rebased: &mut DynamicPrintConfig) -> Result<(), String> {
    let (file_filaments, rebased_filaments) = (project_filament_count(config), project_filament_count(rebased));
    let mut unavailable = None;
    if file_filaments != 0 && rebased_filaments != file_filaments {
        unavailable = Some(format!("the system presets the project names describe {rebased_filaments} filament(s) where the file states {file_filaments}"));
    }
    let extruder_count = |config: &DynamicPrintConfig| config.option("nozzle_diameter").and_then(|opt| opt.as_vector_base()).map_or(0, |vec| vec.size());
    let (file_extruders, rebased_extruders) = (extruder_count(config), extruder_count(rebased));
    if unavailable.is_none() && file_extruders != 0 && rebased_extruders != file_extruders {
        unavailable = Some(format!("the printer preset the project names has {rebased_extruders} extruder(s) where the file states {file_extruders}"));
    }
    if let Some(reason) = unavailable {
        return Err(reason);
    }
    // The tower's plate positions, as the desktop keeps them across the load.
    for key in ["wipe_tower_x", "wipe_tower_y"] {
        if let Some(positions) = config.option(key).filter(|opt| opt.as_any().is::<ConfigOptionFloats>()) {
            rebased.set_key_value(key, ConfigOption::clone(positions));
        }
    }
    Ok(())
}

/// 273-305 with cli_project_values.cpp:25-39 `filament_keys_split_reads_empty`: a filament setting that reads as a list
/// without entries takes the file's one value for each filament.
pub fn widen_filament_settings(
    for_bundle: &mut DynamicPrintConfig,
    config: &DynamicPrintConfig,
    file_settings: &Value,
    filament_options: impl Iterator<Item = &'static str>,
) -> CfgResult<()> {
    let filaments = config.strings("filament_colour").len();
    if filaments <= 1 {
        return Ok(());
    }
    let mut widened = Vec::new();
    for key in filament_options.filter(|key| !["compatible_printers", "compatible_prints"].contains(key)) {
        if config.option(key).and_then(|opt| opt.as_vector_base()).is_none_or(|vec| vec.size() != 0) {
            continue;
        }
        let Some(opt) = for_bundle.option_mut(key, false)? else { continue };
        let stated = file_settings.get(key).and_then(Value::as_str);
        match (opt.as_any_mut().downcast_mut::<ConfigOptionStrings>(), stated) {
            (Some(strings), Some(stated)) => strings.values = vec![stated.to_owned(); filaments],
            _ => {
                if let Some(vec) = opt.as_vector_base_mut() {
                    vec.resize(filaments, None)?;
                }
            }
        }
        widened.push(key);
    }
    if !widened.is_empty() {
        emit_event(&json!({"event": "config_normalized", "tag": "FilamentSettingReadPerFilament", "filament_count": filaments,
            "message": format!("The file states {} as one value where this engine keeps one per filament; each of the {filaments} filaments takes it", widened.join(", "))}));
    }
    Ok(())
}

/// cli_project_values.cpp:176-196 `json_scalar_text`
pub fn json_scalar_text(settings: &Value, key: &str) -> String {
    match settings.get(key) {
        None => String::new(),
        Some(Value::String(text)) => text.clone(),
        Some(Value::Bool(value)) => u8::from(*value).to_string(),
        Some(Value::Number(number)) => match number.as_f64() {
            Some(value) if number.is_f64() && value == value.trunc() && value.abs() < 1e18 => (value as i64).to_string(),
            _ => number.to_string(),
        },
        Some(other) => other.to_string(),
    }
}

/// `BambuValueAction`: a setting, the value written for it and the file's own word.
pub struct BambuValueAction {
    pub key: &'static str,
    pub value: &'static str,
    pub from: String,
}

/// `bambu_value_actions` of an engine for the settings of one scope: the file's words, the scope's type of support, and
/// whether the scope is an object or a part. The first list is converted; the flag warns of `tree_support_wall_count` 0; the
/// error is a refusal.
pub type BambuValueActions<'a> = &'a dyn Fn(&RawValues, &str, bool) -> Result<(Vec<BambuValueAction>, bool), String>;

/// cli_project_values.cpp:46-127 `bambu_value_actions` for this engine: its raft_first_layer_expansion has an automatic value
/// of its own, so -1 stays. The first list is converted, the second only warned about; the error is a refusal.
fn bambu_value_actions(raw: &RawValues, support_type: &str, made_by_bambustudio: bool) -> Result<(Vec<BambuValueAction>, bool), String> {
    let raw_value = |key: &str| raw.get(key).map_or("", String::as_str);
    let mut conversions = Vec::new();
    let mut convert = |key, value, from: &str| conversions.push(BambuValueAction { key, value, from: from.to_owned() });
    let wall_count = raw_value("tree_support_wall_count");
    if wall_count == "-1" {
        convert("tree_support_wall_count", "0", "-1");
    }
    let wall_count_zero = wall_count == "0" && support_type.starts_with("tree") && made_by_bambustudio;
    if raw_value("top_one_wall_type") == "not apply" {
        convert("only_one_wall_top", "0", "not apply");
    }
    match raw_value("ensure_vertical_shell_thickness") {
        shell @ "enabled" => convert("ensure_vertical_shell_thickness", "ensure_all", shell),
        shell @ "disabled" => convert("ensure_vertical_shell_thickness", "none", shell),
        "partial" => {
            return Err("The settings ask for ensure_vertical_shell_thickness \"partial\", BambuStudio's skip-one-shell-pass mode, which this engine has no value for; pick the shell coverage you want, e.g. ensure_all for BambuStudio's \"enabled\".".to_owned())
        }
        _ => {}
    }
    Ok((conversions, wall_count_zero))
}

/// cli_project_values.cpp:206-243 `apply_bambu_actions`, its records (129-172); `scope` is the object or the part the settings
/// belong to.
fn report_bambu_actions(conversions: &[BambuValueAction], wall_count_zero: bool, scope: Option<(&str, &str)>) {
    let in_scope = |mut event: Value| {
        if let Some((scope, name)) = scope.filter(|(_, name)| !name.is_empty()) {
            event[scope] = name.into();
        }
        emit_event(&event);
    };
    for action in conversions {
        let (tag, message) = match action.key {
            "tree_support_wall_count" => ("TreeSupportWallCountAutoConverted", "tree_support_wall_count -1 is BambuStudio's automatic wall count and 0 this engine's, which upstream converts in 434ff3011f; converted here until this engine's pin has that commit".to_owned()),
            "raft_first_layer_expansion" => ("RaftAutoExpansionConverted", "raft_first_layer_expansion -1 is BambuStudio's automatic expansion, 2 mm under normal support, which is this engine's own 2.0".to_owned()),
            "only_one_wall_top" => ("TopOneWallTypeNotApplyConverted", "top_one_wall_type is BambuStudio's \"not apply\", which means the feature is off; the engine's own rule turns only_one_wall_top on for every value but \"none\"".to_owned()),
            _ => ("VerticalShellThicknessWordConverted", format!("ensure_vertical_shell_thickness \"{}\" is BambuStudio's word for this engine's \"{}\"", action.from, action.value)),
        };
        in_scope(json!({"event": "config_normalized", "tag": tag, "opt_key": action.key, "from": action.from, "to": action.value, "message": message}));
    }
    if wall_count_zero {
        in_scope(json!({"event": "warning", "tag": "TreeSupportWallCountZeroIsAuto", "opt_key": "tree_support_wall_count", "value": 0,
            "message": "The settings set tree_support_wall_count 0, BambuStudio's infill-only support walls; this engine reads 0 as automatic, so the supports may come out sturdier. Set it to 1 or 2 to choose the wall count."}));
    }
}

/// The settings of an object or of a part, written with `set_deserialize`.
trait ScopeConfig {
    fn write(&mut self, key: &str, value: &str);
}

impl ScopeConfig for DynamicPrintConfig {
    fn write(&mut self, key: &str, value: &str) {
        let mut context = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::EnableSilent);
        let _ = self.set_deserialize(key, value, &mut context, false);
    }
}

impl ScopeConfig for libslic3r::model::ModelConfigObject {
    fn write(&mut self, key: &str, value: &str) {
        let mut context = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::EnableSilent);
        let _ = self.set_deserialize(key, value, &mut context, false);
    }
}

/// 421-583 `convert_project_object_values`: the file's own words in this engine's values, for the project and for every
/// object's and part's own settings.
pub fn convert_project_object_values(
    input: &str,
    file_settings: &Value,
    config: &mut DynamicPrintConfig,
    model: &mut libslic3r::model::Model,
    substitutions: &mut ConfigSubstitutionContext,
    actions: BambuValueActions<'_>,
) -> Result<(), ProjectRefusal> {
    let mut apply = |scope_config: &mut dyn ScopeConfig, raw: &RawValues, support_type: &str, scope: Option<(&str, &str)>| {
        let (conversions, wall_count_zero) = actions(raw, support_type, scope.is_some()).map_err(|refusal| {
            let (sentence, mut event) = match scope {
                Some((scope, name)) => (format!("{refusal} (in {scope} \"{name}\")"), json!({scope: name})),
                // The key the C++ names: the raw values always hold this one.
                None => (refusal, json!({"opt_key": "raft_first_layer_expansion"})),
            };
            event["event"] = "config_refused".into();
            event["tag"] = "BambuValueNotCarryable".into();
            event["message"] = sentence.clone().into();
            emit_event(&event);
            ProjectRefusal::new(CLI_INVALID_VALUES_IN_3MF, &sentence)
        })?;
        for action in &conversions {
            scope_config.write(action.key, action.value);
            // A word this pass converted is not a substitution.
            substitutions.substitutions.retain(|sub| sub.opt_def.is_none_or(|def| def.opt_key != action.key));
        }
        report_bambu_actions(&conversions, wall_count_zero, scope);
        Ok(())
    };
    let serialized = |option: Option<&dyn ConfigOption>| option.and_then(|opt| opt.serialize().ok());
    let project_support = serialized(config.option("support_type")).unwrap_or_default();
    let keys = ["tree_support_wall_count", "raft_first_layer_expansion", "top_one_wall_type", "ensure_vertical_shell_thickness"];
    let project_raw: RawValues = keys.map(|key| (key.to_owned(), json_scalar_text(file_settings, key))).into();
    apply(config, &project_raw, &project_support, None)?;

    // Each object's and each part's own settings, matched to the loaded model by the names the file states.
    let file_objects = project_object_settings(input);
    let mut taken: HashMap<String, usize> = HashMap::new();
    for object in &mut model.objects {
        let index = taken.entry(object.name.clone()).or_default();
        let raw_object = file_objects.iter().filter(|settings| settings.name == object.name).nth(*index);
        *index += 1;
        let Some(raw_object) = raw_object else { continue };
        let object_support = serialized(object.config.option("support_type")).unwrap_or_else(|| project_support.clone());
        let object_name = object.name.clone();
        apply(&mut object.config, &raw_object.values, &object_support, Some(("object", &object_name)))?;
        let mut parts_taken: HashMap<String, usize> = HashMap::new();
        for volume in &mut object.volumes {
            let index = parts_taken.entry(volume.name.clone()).or_default();
            let Some((_, raw_part)) = raw_object.parts.iter().filter(|(name, _)| *name == volume.name).nth(*index) else { continue };
            *index += 1;
            let part_support = serialized(volume.config.option("support_type")).unwrap_or_else(|| object_support.clone());
            let part_name = volume.name.clone();
            apply(&mut volume.config, raw_part, &part_support, Some(("part", &part_name)))?;
        }
    }
    Ok(())
}

/// cli_project_settings.hpp `FileObjectSettings`
#[derive(Default)]
struct FileObjectSettings {
    name: String,
    values: RawValues,
    parts: Vec<(String, RawValues)>,
}

/// cli_project_settings.cpp:26-68 `project_object_settings`: Metadata/model_settings.config by object and part, read tag by
/// tag as the C++ reads it, with the values as they are written there.
fn project_object_settings(input: &str) -> Vec<FileObjectSettings> {
    let mut out: Vec<FileObjectSettings> = Vec::new();
    let text = libslic3r::app_slice::read_zip_member(std::path::Path::new(input), "Metadata/model_settings.config").unwrap_or_default();
    let text = String::from_utf8_lossy(&text);
    let attribute = |tag: &str, name: &str| {
        let start = tag.find(&format!("{name}=\""))? + name.len() + 2;
        Some(tag[start..start + tag[start..].find('"')?].to_owned())
    };
    let mut rest = &*text;
    while let Some((tag, after)) = rest.split_once('<').and_then(|(_, tag)| tag.split_once('>')) {
        rest = after;
        if tag.starts_with("object") {
            out.push(FileObjectSettings::default());
            continue;
        }
        let Some(object) = out.last_mut() else { continue };
        if tag.starts_with("part") {
            object.parts.push(Default::default());
        } else if tag.starts_with("metadata") {
            let (key, value) = (attribute(tag, "key").unwrap_or_default(), attribute(tag, "value").unwrap_or_default());
            let (name, values) = match object.parts.last_mut() {
                Some((name, values)) => (name, values),
                None => (&mut object.name, &mut object.values),
            };
            match key.as_str() {
                "" => {}
                "name" => *name = value,
                _ => {
                    values.insert(key, value);
                }
            }
        }
    }
    out
}

/// 586-629 `normalize_project_support_filaments`. `feature_filaments`: those of the six it resets that the engine has.
pub fn normalize_project_support_filaments(config: &mut DynamicPrintConfig, feature_filaments: &[&str]) {
    let filament_count = project_filament_count(config).max(1) as i32;
    let mut reset = Map::new();
    for &key in feature_filaments {
        let Some(from) = config.option(key).and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionInt>()).map(|opt| opt.value) else { continue };
        if !(0..=filament_count).contains(&from) {
            reset.insert(key.to_owned(), json!({"from": from, "to": 0}));
            config.set_key_value(key, Box::new(ConfigOptionInt::with_value(0)));
        }
    }
    let mut clamped = Map::new();
    for key in ["support_filament", "support_interface_filament", "wipe_tower_filament"] {
        let Some(from) = config.option(key).and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionInt>()).map(|opt| opt.value) else { continue };
        let to = from.clamp(0, filament_count);
        if to != from {
            clamped.insert(key.to_owned(), json!({"from": from, "to": to}));
            config.set_key_value(key, Box::new(ConfigOptionInt::with_value(to)));
        }
    }
    if reset.is_empty() && clamped.is_empty() {
        return;
    }
    let names: Vec<String> = reset.iter().chain(&clamped).map(|(key, change)| format!("{key} {} -> {}", change["from"], change["to"])).collect();
    emit_event(&json!({"event": "config_normalized", "tag": "FilamentIndexOutOfRangeReset", "reset": reset, "clamped": clamped, "filament_count": filament_count,
        "message": format!("The 3mf states filament index value(s) outside this engine's range for its {filament_count} filament(s): {} (0 is Default; the desktop resets the same keys on load)", names.join(", "))}));
}

/// cli_snapmaker.cpp:1009-1071 `fix_out_of_range_filaments` without a change of the printer: no filament is renumbered then.
fn fix_out_of_range_filaments(model: &mut libslic3r::model::Model, config: &DynamicPrintConfig) {
    // cli_snapmaker.cpp:110-140 `mixed_manager_from_config`
    let physical = config.floats("filament_diameter").len();
    let range = mixed_filament_manager_from_config(config).total_filaments(physical.max(1)).max(1);
    let mut reset = Map::new();
    let mut erased = Vec::new();
    let mut fix = |config: &mut libslic3r::model::ModelConfigObject, place: String, is_object: bool| {
        let number = |config: &libslic3r::model::ModelConfigObject, key: &str| config.option(key).and_then(|opt| opt.get_int().ok());
        // A negative number is beyond the range too (size_t).
        let too_large = |value: i32| value as usize > range;
        if is_object {
            let extruder = number(config, "extruder");
            if extruder.is_none_or(too_large) {
                config.set_key_value("extruder", Box::new(ConfigOptionInt::with_value(0)));
                reset.insert(place.clone(), json!({"from": extruder.unwrap_or(-1), "to": 0}));
            }
        }
        for key in ["wall_filament", "sparse_infill_filament", "solid_infill_filament", "support_filament", "support_interface_filament"] {
            if number(config, key).is_some_and(too_large) {
                erased.push(format!("{place} {key}"));
                config.erase(key);
            }
        }
    };
    for (oi, object) in model.objects.iter_mut().enumerate() {
        fix(&mut object.config, format!("object {}", oi + 1), true);
        if object.volumes.len() > 1 {
            for (vi, volume) in object.volumes.iter_mut().enumerate() {
                fix(&mut volume.config, format!("object {} volume {}", oi + 1, vi + 1), false);
            }
        }
    }
    if !reset.is_empty() || !erased.is_empty() {
        emit_event(&json!({"event": "config_normalized", "tag": "FilamentIndexOutOfRangeReset", "reset_extruder": reset, "erased_keys": erased, "filament_range": range,
            "message": format!("The project states filament indices outside this printer's {range} filament(s) (physical and mixed): an object's extruder is reset to 0 (Default), and too-large feature-filament keys are dropped, as the desktop does on load")}));
    }
}

/// 636-698 of `check_project_version`: a project for a printer this engine does not have is refused before anything is sliced.
/// The printer is the one the file states.
pub fn check_printer(file_settings: &Value, config: &DynamicPrintConfig, not_in_engine: &dyn Fn(&str) -> Option<String>) -> Result<(), ProjectRefusal> {
    let stated = file_settings.get("printer_model").and_then(Value::as_str).unwrap_or_default();
    let printer_model = if stated.is_empty() { text(config, "printer_model") } else { stated.to_owned() };
    match Some(printer_model).filter(|model| !model.is_empty()).and_then(|model| not_in_engine(&model)) {
        Some(sentence) => Err(ProjectRefusal::new(CLI_3MF_NOT_SUPPORT_MACHINE_CHANGE, &sentence)),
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
            emit_event(&json!({"event": "warning", "tag": "FileNewerThanEngineBase", "file_version": file_version.to_string(), "application": application,
                "base_version": base_version, "unknown_keys": unknown_keys,
                "message": format!("{file}, newer than the {base_version} Bambu base this engine is built on. It is sliced as it is; the setting(s) this engine has no definition for are ignored")}));
        }
        return Ok(());
    }
    if !newer_than(engine_version) {
        return Ok(());
    }
    let detail = format!("{file}; this engine is {engine_version}. Pass --allow-newer-file to slice it anyway; the settings this engine does not know are then ignored.");
    let sentence = format!("{} {detail}", cli_error_sentence(CLI_FILE_VERSION_NOT_SUPPORTED));
    emit_event(&json!({"event": "config_refused", "tag": "FileVersionNewerThanEngine", "file_version": file_version.to_string(), "engine_version": engine_version, "message": sentence}));
    Err(ProjectRefusal { said: sentence, ..ProjectRefusal::new(CLI_FILE_VERSION_NOT_SUPPORTED, &detail) })
}
