//! What OrcaSlicer's front end checks of the filaments of a plate and their map: src/cli_plate_settings.cpp:121-176 and the
//! OrcaSlicer arm of src/cli_nozzle_options.cpp:356-391.

use super::applied_plate::{plate_extruders, real_filaments};
use crate::gcode::tool_ordering::nozzle_grouping::create_from_config_maps;
use crate::print_config::enums::FilamentMapMode;
use libslic3r::config::ConfigOptionResolver;
use libslic3r::filament_mixer::{check_mixed_filament_type_consistency, has_any_mixed_filament};
use libslic3r::model::Model;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::utils::CLI_INVALID_PARAMS;
use libslic3r_snapmaker::config_access::ConfigAccess;

/// cli_arrange_geometry.cpp:369-402 `arrange_plate_extruders`, a mixed slot as its physical filaments
pub fn plate_filaments(config: &DynamicPrintConfig, model: &Model, plate_index: i32) -> Vec<i32> {
    real_filaments(config, plate_extruders(config, Some(model), plate_index + 1)).into_iter().collect()
}

/// cli_plate_settings.cpp:121-152 `mixed_filament_refusal` (OrcaSlicer.cpp 4244-4259 and 6706-6735 at f92a7c0): a mixed slot is
/// virtual but needs a filament entry of its own, and a plate may not use one whose components are different filament types.
fn mixed_filament_refusal(config: &DynamicPrintConfig, model: &Model, plate_index: i32) -> Option<String> {
    let is_mixed = config.booleans("filament_is_mixed");
    if !has_any_mixed_filament(is_mixed) {
        return None;
    }
    let filament_count = config.strings("filament_settings_id").len();
    if let Some((slot, _)) = is_mixed.iter().enumerate().skip(filament_count).find(|(_, mixed)| **mixed != 0) {
        return Some(format!(
            "Mixed filament slot {} has no filament of its own: only {filament_count} filament(s) are loaded. Load one filament per slot, including \
             each mixed one.",
            slot + 1
        ));
    }
    config.option("filament_mixed_components")?;
    let mixed_count = is_mixed.iter().filter(|mixed| **mixed != 0).count();
    let physical_types: Vec<String> = (0..filament_count.saturating_sub(mixed_count))
        .map(|filament| config.get_filament_type_displayed(&mut String::new(), filament as i32))
        .map(|kind| if kind.is_empty() { "PLA".to_owned() } else { kind })
        .collect();
    let broken = check_mixed_filament_type_consistency(is_mixed, config.strings("filament_mixed_components"), &physical_types);
    let plate_slots = plate_extruders(config, Some(model), plate_index + 1);
    let slot = broken.into_iter().map(|slot| slot as i32 + 1).find(|slot| plate_slots.contains(slot))?;
    Some(format!(
        "Mixed filament {slot} mixes components of different filament types. Give it components of one type (filament_mixed_components), or do not \
         use it on this plate."
    ))
}

/// cli_nozzle_options.cpp:356-391: Nozzle Manual groups the filaments from the three maps and the rack the settings describe; where
/// that fails the engine goes on with an empty grouping, and the export then fails inside the printer's start G-code.
fn nozzle_manual_refusal(config: &DynamicPrintConfig, model: &Model, plate_index: i32) -> Option<String> {
    if config.option("filament_map_mode")?.get_int().ok()? != FilamentMapMode::FmmNozzleManual as i32 {
        return None;
    }
    let map = config.ints("filament_map");
    let given = ["filament_map", "filament_volume_map", "filament_nozzle_map"].iter().all(|key| config.option(key).is_some() && config.ints(key).len() == map.len());
    let used: Vec<u32> = plate_filaments(config, model, plate_index).into_iter().filter(|&id| id >= 1 && id as usize <= map.len()).map(|id| id as u32 - 1).collect();
    let zero_based: Vec<i32> = map.iter().map(|nozzle| nozzle - 1).collect();
    if given && create_from_config_maps(config, &zero_based, &used).is_ok_and(|rebuilt| rebuilt.is_some()) {
        return None;
    }
    let stats = config.option("extruder_nozzle_stats").filter(|_| !config.strings("extruder_nozzle_stats").is_empty());
    let stats = stats.map_or(", not stated".to_owned(), |stats| format!(" = {}", stats.serialize().unwrap_or_default()));
    Some(format!(
        "--filament-map-mode \"Nozzle Manual\": the nozzle rack these settings describe (extruder_nozzle_stats{stats}) has no nozzle for every \
         filament's place in --filament-map, --filament-volume-map and --filament-nozzle-map. OrcaSlicer's command line has no flag that describes \
         the rack: slice a project saved by OrcaSlicer that states it, or give \"Manual\" with --filament-map."
    ))
}

/// cli_plate_settings.cpp:154-176: the engine's own refusals of the plate, before its manual map is checked. A Nozzle Manual
/// request the rack cannot hold is a wrong input.
pub fn plate_refusal(config: &DynamicPrintConfig, model: &Model, plate_index: i32) -> Option<(String, i32)> {
    let mixed = mixed_filament_refusal(config, model, plate_index).map(|why| (why, super::load_project_archive::CLI_MIXED_FILAMENT_INVALID));
    mixed.or_else(|| nozzle_manual_refusal(config, model, plate_index).map(|why| (why, CLI_INVALID_PARAMS)))
}
