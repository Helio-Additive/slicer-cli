//! src/cli_load_project_archive.cpp: what the command line does with the settings of a project it has read, before the plates
//! are laid out. The steps, their order and their records are those of the program with OrcaSlicer's engine.
//!
//! PARTIAL: `load_desktop_project_presets` (193-418), the load of the project over OrcaSlicer's system presets, waits for its
//! PresetBundle.cpp and Preset.cpp. Only `--project-settings-as-saved`, which does without it, goes on.

use crate::libslic3r_version::{SLIC3R_VERSION, SOFTFEVER_VERSION};
use libslic3r::app_slice::emit_event;
use libslic3r::app_slice::project_load::{LoadedSettings, ProjectLoad, ProjectRefusal};
use libslic3r::config::{ConfigOptionBools, ConfigOptionResolver, ConfigOptionStrings};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::utils::CLI_INVALID_VALUES_IN_3MF;
use libslic3r_snapmaker::front_end::load_project_archive::{
    check_printer, check_project_version, convert_project_object_values, normalize_project_support_filaments, normative_check, snapmaker_engine_made,
    BambuValueAction, RawValues,
};
use libslic3r_snapmaker::preset::text;
use serde_json::json;
use std::collections::BTreeMap;

/// Utils.hpp:90
const CLI_MIXED_FILAMENT_INVALID: i32 = -69;

/// PresetBundle.cpp:327-371 `s_project_options`
pub const PROJECT_OPTIONS: [&str; 25] = [
    "flush_volumes_vector", "flush_volumes_matrix", "filament_colour", "filament_colour_type", "filament_multi_colour", "wipe_tower_x",
    "wipe_tower_y", "curr_bed_type", "flush_multiplier", "flush_multiplier_fast", "prime_volume_mode", "nozzle_volume_type",
    "filament_map_mode", "filament_map", "filament_volume_map", "filament_nozzle_map", "has_filament_switcher",
    "enable_filament_dynamic_map", "filament_is_mixed", "filament_mixed_components", "filament_mixed_sublayer_ratios",
    "filament_mixed_gradient", "filament_mixed_gradient_range", "filament_mixed_gradient_curve", "filament_mixed_gradient_per_part",
];

/// normalize_project_support_filaments (586-629): the feature filaments it resets.
const FEATURE_FILAMENTS: [&str; 6] = [
    "outer_wall_filament_id", "inner_wall_filament_id", "sparse_infill_filament_id", "internal_solid_filament_id",
    "top_surface_filament_id", "bottom_surface_filament_id",
];

/// The rest of `read_3mf_archive` (132-191) and `load_project_archive` (1109-1360) once the file is read.
pub fn load_project_settings(load: ProjectLoad<'_>) -> Result<LoadedSettings, ProjectRefusal> {
    let ProjectLoad { input, file_settings, mut config, model, substitutions, file_version, metadata, own_application, as_saved, slice_mode, printer_not_in_engine } = load;
    // 153-167: another program's file is a project too where it names its printer.
    let is_project = own_application || !text(&config, "printer_settings_id").is_empty();
    if is_project && slice_mode {
        normative_check(&config)?;
    }
    refuse_mixed_filament_without_slot(&config)?;
    // 1241-1262: the maker decides only a warning of `bambu_value_actions`.
    let made_by_bambustudio = is_project && !snapmaker_engine_made(metadata);
    if is_project && !as_saved {
        return Err(ProjectRefusal::new(
            CLI_INVALID_VALUES_IN_3MF,
            "The Rust program does not load a project over OrcaSlicer's system presets yet; pass --project-settings-as-saved to slice the settings the file states, or use slicer_cli-orcaslicer",
        ));
    }

    // `maker_changed_key` (cli_project_settings.cpp:90-97) reads the settings that the load over the presets kept: none here.
    let actions = |raw: &RawValues, support_type: &str, is_object_or_part: bool| bambu_value_actions(raw, support_type, is_object_or_part, made_by_bambustudio);
    convert_project_object_values(input, file_settings, &mut config, model, substitutions, &actions)?;
    normalize_project_support_filaments(&mut config, &FEATURE_FILAMENTS);
    check_printer(file_settings, &config, printer_not_in_engine)?;
    check_project_version(file_version, metadata, &substitutions.unrecogized_keys, orca_made(metadata), SOFTFEVER_VERSION, SLIC3R_VERSION)?;
    Ok(LoadedSettings { config, project_options: &PROJECT_OPTIONS, ..Default::default() })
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
