//! cli_snapmaker.cpp:507-713 `trim_filaments_for_switch`: a project that moves to a printer that is no Snapmaker U1 keeps as
//! many filaments as the printer has extruders, and the paint follows (Tab.cpp:2247-2270, Plater.cpp:22225-22290).

use super::emit_event;
use crate::config_access::ConfigAccess;
use crate::mixed_filament::{mixed_filament_manager_from_config, normalize_manual_pattern, MixedFilament, MixedFilamentManager};
use crate::preset::filament_options;
use crate::print::volume_extruders;
use crate::print_config::flow_variant::is_filament_flow_variant_option;
use libslic3r::app_slice::TrimForSwitch;
use libslic3r::config::{CfgResult, ConfigBase, ConfigOption, ConfigOptionInt, ConfigOptionResolver, ConfigOptionStrings};
use libslic3r::model::{Model, ModelConfigObject};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::triangle_selector::EnforcerBlockerType;
use serde_json::{json, Map, Value};
use std::collections::{BTreeMap, HashMap};

/// The numbers of filaments the paint can state here (`EnforcerBlockerType`).
const STATES: usize = i8::MAX as usize;

fn list_size(config: &DynamicPrintConfig, key: &str) -> usize {
    config.option(key).and_then(|opt| opt.as_vector_base()).map_or(0, |list| list.size())
}

/// 516-528 `switch_filament_count`: the number of filaments the switch leaves, 0 where the list stays.
fn switch_filament_count(config: &DynamicPrintConfig) -> usize {
    let switch_extruders = list_size(config, "nozzle_diameter");
    let single_extruder_multi_material = config.option("single_extruder_multi_material").is_some() && config.boolean("single_extruder_multi_material");
    if single_extruder_multi_material || config.option("filament_colour").is_none() || list_size(config, "filament_colour") <= switch_extruders {
        return 0;
    }
    switch_extruders
}

/// 570-576 `trim_project_roster_for_switch`: the same list for the settings of the project the run writes.
pub fn trim_project_roster_for_switch(config: &mut DynamicPrintConfig) -> CfgResult<()> {
    match switch_filament_count(config) {
        0 => Ok(()),
        switch_extruders => cut_filament_roster(config, switch_extruders),
    }
}

/// 531-568 `cut_filament_roster`: the settings of the first filaments. A setting of the flow variants has a group of values for
/// each filament, as long as its `filament_flow_step_size` (PresetBundle.cpp:2673-2710).
fn cut_filament_roster(config: &mut DynamicPrintConfig, switch_extruders: usize) -> CfgResult<()> {
    let step_sizes = if config.option("filament_flow_step_size").is_some() { config.ints("filament_flow_step_size").to_vec() } else { Vec::new() };
    let variant_keep = if step_sizes.is_empty() { switch_extruders } else { (0..switch_extruders).map(|i| step_sizes.get(i).map_or(1, |&size| size.max(1) as usize)).sum() };
    let mut cut = |key: &str, want: usize| -> CfgResult<()> {
        if let Some(list) = config.option_mut(key, false)?.and_then(|opt| opt.as_vector_base_mut()).filter(|list| list.size() > want) {
            list.resize(want, None)?;
        }
        Ok(())
    };
    for key in filament_options() {
        let variant = is_filament_flow_variant_option(key) || key == "filament_flow_support";
        cut(key, if variant { variant_keep } else { switch_extruders })?;
    }
    for key in ["filament_flow_step_size", "filament_settings_id", "filament_ids", "filament_multi_colors", "filament_colour_mode", "filament_colour"] {
        cut(key, switch_extruders)?;
    }
    Ok(())
}

/// 110-168 `mixed_manager_from_config` with the mixed filaments of before the change: a pair that stays keeps its
/// `stable_id` (PresetBundle.cpp:3896-3911).
fn mixed_manager_after(config: &DynamicPrintConfig, before: &MixedFilamentManager, physical: usize) -> MixedFilamentManager {
    let lower = (config.float("mixed_filament_height_lower_bound") as f32).max(0.01);
    let upper = (config.float("mixed_filament_height_upper_bound") as f32).max(lower);
    let mut manager = before.clone();
    manager.auto_generate(physical);
    manager.clear_custom_entries();
    manager.load_custom_entries(config.string("mixed_filament_definitions"), physical);
    manager.apply_gradient_settings(i32::from(config.boolean("mixed_filament_gradient_mode")), lower, upper, config.boolean("mixed_filament_advanced_dithering"));
    manager
}

/// PresetBundle.cpp:3953-4117 `build_filament_id_remap` as `update_mixed_filament_id_remap` calls it, with no filament deleted by
/// its number: the new number of each old filament, physical and mixed, 0 for one that is gone.
fn build_filament_id_remap(old_mixed: &[MixedFilament], old_num_filaments: usize, new_mixed: &[MixedFilament], new_num_filaments: usize) -> Vec<usize> {
    let mut remap: Vec<usize> = (0..=old_num_filaments).map(|old_id| if old_id <= new_num_filaments { old_id } else { 0 }).collect();
    let canonical_pair = |mf: &MixedFilament| (mf.component_a.min(mf.component_b), mf.component_a.max(mf.component_b));
    let mut new_stable_id_to_virtual_id = HashMap::new();
    let mut new_pair_to_ids: BTreeMap<(u32, u32), Vec<usize>> = BTreeMap::new();
    for (i, mf) in new_mixed.iter().filter(|mf| mf.enabled).enumerate() {
        let virtual_id = new_num_filaments + 1 + i;
        if mf.stable_id != 0 {
            new_stable_id_to_virtual_id.entry(mf.stable_id).or_insert(virtual_id);
        }
        new_pair_to_ids.entry(canonical_pair(mf)).or_default().push(virtual_id);
    }
    let mut used_per_pair: BTreeMap<(u32, u32), usize> = BTreeMap::new();
    for mf in old_mixed.iter().filter(|mf| mf.enabled) {
        let mapped = if normalize_manual_pattern(&mf.manual_pattern).is_empty() && (mf.component_a == 0 || mf.component_b == 0) {
            0
        } else if let Some(&virtual_id) = new_stable_id_to_virtual_id.get(&mf.stable_id) {
            virtual_id
        } else {
            let pair = canonical_pair(mf);
            new_pair_to_ids.get(&pair).map_or(0, |ids| {
                let used = used_per_pair.entry(pair).or_default();
                let id = ids.get(*used).copied().unwrap_or(0);
                *used += usize::from(id != 0);
                id
            })
        };
        remap.push(mapped);
    }
    remap
}

fn number(config: &ModelConfigObject, key: &str) -> Option<i32> {
    config.option(key).and_then(|opt| opt.get_int().ok())
}

/// 620-668: a filament chosen for an object keeps its number, which may name another filament now.
fn tell_moved_selectors(model: &Model, id_remap: &[usize], paint_total: usize) {
    let mut moved = Vec::new();
    let mut check = |config: &ModelConfigObject, place: String| {
        for key in ["extruder", "wall_filament", "sparse_infill_filament", "solid_infill_filament", "support_filament", "support_interface_filament"] {
            let Some(id) = number(config, key).filter(|&id| id > 0 && id as usize <= paint_total) else { continue };
            let to = id_remap.get(id as usize).copied().unwrap_or(0);
            if to != id as usize {
                let now = if to == 0 || to > paint_total { Value::Null } else { json!(to) };
                moved.push(json!({"where": place, "key": key, "filament": id, "old_filament_now": now}));
            }
        }
    };
    for (oi, object) in model.objects.iter().enumerate() {
        check(&object.config, format!("object {}", oi + 1));
        for (vi, volume) in object.volumes.iter().enumerate() {
            check(&volume.config, format!("object {} volume {}", oi + 1, vi + 1));
        }
    }
    if !moved.is_empty() {
        let message = format!("After the switch, {} object filament selection(s) keep their number, but that number now names a different filament (see selectors). \
                               The desktop does the same; set the object's filament again if this is not wanted", moved.len());
        emit_event(&json!({"event": "warning", "tag": "FilamentSelectorNowNamesOtherFilament", "selectors": moved, "message": message}));
    }
}

/// 669-697: a number beyond the filaments that are left goes back to the default.
fn reset_out_of_range(model: &mut Model, paint_total: usize) -> (Map<String, Value>, Vec<String>) {
    let (mut shrunk, mut dropped) = (Map::new(), Vec::new());
    let mut recheck = |config: &mut ModelConfigObject, place: String, is_object: bool| {
        // A negative number is beyond the range too (size_t).
        let too_large = |value: i32| value as usize > paint_total;
        if is_object {
            let extruder = number(config, "extruder");
            if extruder.is_none_or(too_large) {
                config.set_key_value("extruder", Box::new(ConfigOptionInt::with_value(0)));
                shrunk.insert(place.clone(), json!({"from": extruder.unwrap_or(-1), "to": 0}));
            }
        }
        for key in ["wall_filament", "sparse_infill_filament", "solid_infill_filament", "support_filament", "support_interface_filament"] {
            if number(config, key).is_some_and(too_large) {
                dropped.push(format!("{place} {key}"));
                config.erase(key);
            }
        }
    };
    for (oi, object) in model.objects.iter_mut().enumerate() {
        recheck(&mut object.config, format!("object {}", oi + 1), true);
        if object.volumes.len() > 1 {
            for (vi, volume) in object.volumes.iter_mut().enumerate() {
                recheck(&mut volume.config, format!("object {} volume {}", oi + 1, vi + 1), false);
            }
        }
    }
    (shrunk, dropped)
}

/// 578-713. The C++ changes the one model of the run at its first plate and tells it then; here each plate has its own copy, and
/// `run_model` is the whole model at that first plate.
pub fn trim_filaments_for_switch(config: &mut DynamicPrintConfig, switch: TrimForSwitch<'_>) -> Result<bool, String> {
    let TrimForSwitch { plate, run_model, printer, plate_id } = switch;
    let switch_extruders = switch_filament_count(config);
    if switch_extruders == 0 {
        return Ok(false);
    }
    let colours_before = list_size(config, "filament_colour");
    let physical_before = list_size(config, "filament_diameter").max(1);
    let mixed_before = mixed_filament_manager_from_config(config);
    let names = config.option("filament_settings_id").and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionStrings>());
    let dropped_filaments = names.map_or(Vec::new(), |names| names.values.iter().skip(switch_extruders).cloned().collect());
    cut_filament_roster(config, switch_extruders).map_err(|e| e.to_string())?;

    let physical_after = list_size(config, "filament_diameter").max(1);
    let mixed_after = mixed_manager_after(config, &mixed_before, physical_after);
    let paint_total = mixed_after.total_filaments(physical_after);
    let id_remap = build_filament_id_remap(mixed_before.mixed_filaments(), physical_before, mixed_after.mixed_filaments(), physical_after);
    // 174-188 `paint_state_map`, from filament 1
    let state_map: Vec<i32> = (1..=STATES).map(|id| id_remap.get(id).copied().filter(|&to| to <= STATES && to <= paint_total).unwrap_or(0) as i32).collect();
    let limit = EnforcerBlockerType(paint_total.min(STATES) as i8);
    for object in &mut plate.objects {
        for volume_idx in 0..object.volumes.len() {
            // Model.cpp:2834-2846 `ModelVolume::remap_extruder_ids`
            let moves = |id: i32| id > 0 && (id as usize > STATES || id as usize > paint_total || state_map[id as usize - 1] != id);
            if volume_extruders(&object.volumes[volume_idx], object).into_iter().any(moves) {
                let volume = &mut object.volumes[volume_idx];
                let mesh = volume.mesh().clone();
                volume.mmu_segmentation_facets.remap_filament_ids(&mesh, limit, &state_map);
            }
        }
    }
    reset_out_of_range(plate, paint_total);
    if let Some(model) = run_model {
        tell_moved_selectors(model, &id_remap, paint_total);
        let (shrunk, dropped) = reset_out_of_range(&mut model.clone(), paint_total);
        if !shrunk.is_empty() || !dropped.is_empty() {
            emit_event(&json!({"event": "config_normalized", "tag": "FilamentIndexOutOfRangeReset", "reset_extruder": shrunk, "erased_keys": dropped, "filament_range": paint_total,
                "message": format!("After the switch trimmed the filaments, indices past the new {paint_total}-filament range were reset")}));
        }
    }
    let dropped_filaments: Vec<String> = dropped_filaments;
    emit_event(&json!({"event": "config_normalized", "tag": "FilamentsTrimmedForSwitch", "plate_id": plate_id, "printer": printer, "filaments": switch_extruders,
        "filaments_before": colours_before, "dropped_filaments": dropped_filaments,
        "message": format!("The switch to '{printer}' trims the project's filaments from {colours_before} to {switch_extruders}, as the desktop does")}));
    Ok(true)
}
