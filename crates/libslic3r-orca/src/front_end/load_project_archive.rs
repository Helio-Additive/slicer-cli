//! src/cli_load_project_archive.cpp: what the command line does with the settings of a project it has read, before the plates
//! are laid out. The steps, their order and their records are those of the program with OrcaSlicer's engine.
//!
//! PARTIAL: `load_desktop_project_presets` (193-418), the load of the project over OrcaSlicer's system presets, waits for its
//! PresetBundle.cpp and Preset.cpp. Only `--project-settings-as-saved`, which does without it, goes on.

use crate::libslic3r_version::{SLIC3R_VERSION, SOFTFEVER_VERSION};
use crate::preset::filament_options;
pub use crate::preset_bundle::PROJECT_OPTIONS;
use crate::preset_bundle::PresetBundle;
use libslic3r::app_slice::emit_event;
use libslic3r::app_slice::project_load::{check_printer, check_project_version, LoadedSettings, ProjectLoad, ProjectRefusal};
use libslic3r::config::{CfgResult, ConfigOption, ConfigOptionBools, ConfigOptionFloat, ConfigOptionResolver, ConfigOptionString, ConfigOptionStrings};
use libslic3r::engine::engine;
use libslic3r::locales_utils::string_to_double_decimal_point;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r_snapmaker::front_end::load_project_archive::{
    convert_project_object_values, keep_rebased, normalize_project_support_filaments,
    project_preset_names, snapmaker_engine_made, take_rebased, widen_filament_settings, BambuValueAction, RawValues,
};
use libslic3r_snapmaker::preset::text;
use serde_json::{json, Value};
use std::collections::BTreeMap;

/// Utils.hpp:90
pub(super) const CLI_MIXED_FILAMENT_INVALID: i32 = -69;

/// normalize_project_support_filaments (586-629): the feature filaments it resets.
const FEATURE_FILAMENTS: [&str; 6] = [
    "outer_wall_filament_id", "inner_wall_filament_id", "sparse_infill_filament_id", "internal_solid_filament_id",
    "top_surface_filament_id", "bottom_surface_filament_id",
];

/// Format/bbs_3mf.cpp:4669-4681: the settings of a plate no other engine's projects have. The mode of independent carriages is
/// read under its earlier name too.
pub fn own_plate_setting(key: &str, value: &str) -> Option<(&'static str, Box<dyn ConfigOption>)> {
    match key {
        // plate override of the skirt start point, ignored when it is not a valid angle
        "skirt_start_angle" => {
            let (angle, parsed) = string_to_double_decimal_point(value);
            (parsed > 0 && (-180. ..=180.).contains(&angle)).then(|| ("skirt_start_angle", Box::new(ConfigOptionFloat::with_value(angle)) as Box<dyn ConfigOption>))
        }
        "imex_parallel_mode" | "ixex_parallel_mode" => Some(("imex_parallel_mode", Box::new(ConfigOptionString::with_value(value.to_string())))),
        "imex_head_filament_map" => Some(("imex_head_filament_map", Box::new(ConfigOptionString::with_value(value.to_string())))),
        _ => None,
    }
}

/// The rest of `read_3mf_archive` (132-191) and `load_project_archive` (1109-1360) once the file is read.
pub fn load_project_settings(load: ProjectLoad<'_>) -> Result<LoadedSettings, ProjectRefusal> {
    let ProjectLoad { input, file_settings, mut config, model, substitutions, file_version, metadata, own_application, as_saved, slice_mode, printer_not_in_engine, allow_newer_file } = load;
    // 153-167: another program's file is a project too where it names its printer.
    let is_project = own_application || !text(&config, "printer_settings_id").is_empty();
    if is_project {
        ::libslic3r::app_slice::cli_run_steps::normative_check(&config, slice_mode)?;
    }
    refuse_mixed_filament_without_slot(&config)?;
    // 1241-1262: the maker decides only a warning of `bambu_value_actions`.
    let made_by_bambustudio = is_project && !snapmaker_engine_made(metadata);
    let mut loaded = LoadedSettings::default();
    if is_project && !as_saved {
        let rebased = load_desktop_project_presets(input, &config, file_settings);
        take_rebased(&mut loaded, &mut config, rebased, file_settings);
    }
    let with_replaced = |refusal: ProjectRefusal| ProjectRefusal {
        replaced: loaded.replaced.clone(),
        replaced_file_values: loaded.replaced_file_values.clone(),
        ..refusal
    };

    let actions = |raw: &RawValues, support_type: &str, is_object_or_part: bool| bambu_value_actions(raw, support_type, is_object_or_part, made_by_bambustudio);
    convert_project_object_values(input, file_settings, &mut config, model, substitutions, &actions).map_err(with_replaced)?;
    normalize_project_support_filaments(&mut config, &FEATURE_FILAMENTS);
    check_printer(file_settings, &config, printer_not_in_engine).map_err(with_replaced)?;
    if !allow_newer_file {
        check_project_version(file_version, metadata, &substitutions.unrecogized_keys, orca_made(metadata), SOFTFEVER_VERSION, SLIC3R_VERSION).map_err(with_replaced)?;
    }
    loaded.project_options = &PROJECT_OPTIONS;
    loaded.config = config;
    Ok(loaded)
}

/// 193-418 `load_desktop_project_presets`: the project's settings over the engine's own presets, as the desktop loads them.
/// The error is the reason the file's own settings are kept for.
fn load_desktop_project_presets(input: &str, config: &DynamicPrintConfig, file_settings: &Value) -> Result<DynamicPrintConfig, String> {
    let program = std::env::current_exe().and_then(|exe| exe.canonicalize()).ok();
    let profiles = program.as_deref().and_then(|exe| engine().engine_profiles_dir(exe.parent()?));
    let profiles = profiles.ok_or("No profiles tree was found beside this binary.")?;
    let mut rebased = (|| -> CfgResult<Result<DynamicPrintConfig, String>> {
        let mut bundle = PresetBundle::new(&profiles)?;
        let (file_printer, file_process) = project_preset_names(config, file_settings);
        let shipped = !file_printer.is_empty()
            && !file_process.is_empty()
            && bundle.printers.find_preset(&file_printer, false)?.is_some()
            && bundle.prints.find_preset(&file_process, false)?.is_some();
        if !shipped {
            return Ok(Err(format!("this engine ships no '{file_printer}' / '{file_process}' system preset")));
        }
        let mut for_bundle = config.clone();
        widen_filament_settings(&mut for_bundle, config, file_settings, filament_options())?;
        bundle.load_config_model(input, for_bundle)?;
        bundle.full_config().map(Ok)
    })()
    .map_err(|e| e.to_string())??;
    keep_rebased(config, &mut rebased)?;
    // 353-363: the nozzle rack the project's printer had is no preset setting.
    if let Some(stats) = config.option("extruder_nozzle_stats").filter(|opt| opt.as_vector_base().is_some_and(|stats| stats.size() != 0)) {
        rebased.set_key_value("extruder_nozzle_stats", ConfigOption::clone(stats));
    }
    Ok(rebased)
}

/// 1174-1195. OrcaSlicer from 2.5 (OrcaSlicer.cpp 4244-4259 at f92a7c0): a mixed filament slot is virtual but needs a filament
/// entry of its own.
fn refuse_mixed_filament_without_slot(config: &DynamicPrintConfig) -> Result<(), ProjectRefusal> {
    let Some(is_mixed) = config.option("filament_is_mixed").and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionBools>()) else { return Ok(()) };
    let filament_count = config.option("filament_settings_id").and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionStrings>()).map_or(0, |opt| opt.values.len());
    if filament_count == 0 {
        return Ok(());
    }
    let Some((slot, _)) = is_mixed.values.iter().enumerate().skip(filament_count).find(|(_, mixed)| **mixed != 0) else { return Ok(()) };
    let refusal = format!(
        "Mixed filament slot {} has no filament of its own: the project states {filament_count} filament(s). Save the project with one filament per slot, including each mixed one.",
        slot + 1
    );
    emit_event(&json!({"event": "config_refused", "tag": "MixedFilamentWithoutSlot", "message": refusal}));
    Err(ProjectRefusal::new(CLI_MIXED_FILAMENT_INVALID, &refusal))
}

/// cli_project_archive.cpp:183-184 `orca_made`
fn orca_made(metadata: &BTreeMap<String, String>) -> bool {
    metadata.contains_key("OrcaSlicer") || metadata.get("Application").is_some_and(|app| app.starts_with("OrcaSlicer-"))
}

/// cli_project_values.cpp:44-128 `bambu_value_actions`
fn bambu_value_actions(raw: &RawValues, support_type: &str, maker_set_raft: bool, made_by_bambustudio: bool) -> Result<(Vec<BambuValueAction>, bool), String> {
    let raw_value = |key: &str| raw.get(key).map_or("", String::as_str);
    let tree = support_type.starts_with("tree");
    let mut conversions = Vec::new();
    let mut convert = |key, value, from: &str| conversions.push(BambuValueAction { key, value, from: from.to_owned() });
    let wall_count = raw_value("tree_support_wall_count");
    if wall_count == "-1" {
        convert("tree_support_wall_count", "0", "-1");
    }
    let wall_count_zero = wall_count == "0" && tree && made_by_bambustudio;
    if raw_value("raft_first_layer_expansion") == "-1" {
        if !tree {
            convert("raft_first_layer_expansion", "2.0", "-1");
        } else if maker_set_raft {
            return Err("The settings ask for raft_first_layer_expansion -1, BambuStudio's automatic first-layer expansion, with tree support; this engine has no automatic value for tree support. Set it to the expansion you want in mm (0 disables it), or use normal support, whose automatic expansion is 2 mm.".to_owned());
        }
    }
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
