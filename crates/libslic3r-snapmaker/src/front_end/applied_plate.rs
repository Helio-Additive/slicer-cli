//! What the command line says about a plate once its settings are applied, and what it refuses then: cli_plate_print.cpp
//! (438-457, 619-807) and cli_snapmaker.cpp (`post_apply_filament_notes`, `snapmaker_pre_slice_check`).

use super::{plate_extruders, resources_of_program, used_filaments_before_regions};
use crate::config_access::ConfigAccess;
use crate::filament_hot_bed_nozzle_rules::FilamentHotBedNozzleRules;
use crate::mixed_filament::{
    decode_gradient_component_ids, mixed_filament_manager, normalize_manual_pattern, physical_filament_from_token, split_pattern_group_to_tokens,
    split_pattern_groups, MixedFilament,
};
use crate::print::volume_extruders;
use crate::print_config::enums::BedType;
use libslic3r::app_slice::emit_event;
use libslic3r::app_slice::plate_checks::{check_toolheads, warn_filament_not_defined, AppliedPlate, PlateRefusal};
use libslic3r::config::{ConfigBase, ConfigOptionResolver};
use libslic3r::model::{ModelConfigObject, ModelObject};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_config::enums::TimelapseType;
use libslic3r::utils::{CLI_FILAMENTS_DIFFERENT_TEMP, CLI_FILAMENT_NOT_MATCH_BED_TYPE, CLI_VALIDATE_ERROR};
use serde_json::{json, Map};
use std::collections::BTreeSet;
use std::path::Path;

/// The checks in the order of `slice_plate`.
pub fn check_applied_plate(plate: &AppliedPlate<'_>) -> Result<(), PlateRefusal> {
    let AppliedPlate { config, model, plate_id, .. } = *plate;
    report_second_apply(plate);
    let used = super::used_filaments(config, model);
    post_apply_filament_notes(plate, &used);
    let placed = real_filaments(config, plate_extruders(config, model).into_iter().collect());
    warn_filament_not_defined(config, plate_id, &placed);
    check_toolheads(config, plate_id, &real_filaments(config, used.iter().map(|&filament| filament as i32 + 1).collect()))?;
    snapmaker_pre_slice_check(plate)
}

/// cli_plate_print.cpp:438-457: the command line applies the settings twice, as the desktop does. The first time the plate's
/// filaments are counted without its regions, so that a filament only a feature uses does not count and the prime tower goes;
/// the second time it stays. The settings that the second time changed are told.
fn report_second_apply(plate: &AppliedPlate<'_>) {
    let AppliedPlate { loaded, config, model, plate_id } = *plate;
    if config.int("timelapse_type") == TimelapseType::TlSmooth as i32 || used_filaments_before_regions(config, model).len() != 1 {
        return;
    }
    let mut reapplied = Vec::new();
    let tower_stayed = config.boolean("enable_prime_tower");
    if tower_stayed {
        reapplied.push("enable_prime_tower");
    }
    // The tower that goes again with the replaced objects has cleared the other setting before.
    let used = super::used_filaments(config, model);
    let tower_went_again = !tower_stayed && loaded.boolean("enable_prime_tower") && used.len() > 1 && super::second_apply_replaces_objects(config, &used);
    if (tower_stayed || tower_went_again) && loaded.boolean("independent_support_layer_height") {
        reapplied.push("independent_support_layer_height");
    }
    if reapplied.is_empty() {
        return;
    }
    let values: Map<String, serde_json::Value> =
        reapplied.iter().map(|&key| (key.to_owned(), config.opt_serialize(key).unwrap_or_default().into())).collect();
    let message = format!(
        "The settings applied a second time before slicing, as the desktop app does, changed {}: the plate's filaments are counted with its regions",
        reapplied.join(", ")
    );
    emit_event(&json!({"event": "config_normalized", "tag": "PrintReapplied", "plate_id": plate_id, "settings": values, "message": message}));
}

/// cli_plate_print.cpp:146-166 `real_filaments`: a mixed filament as the filaments it is made of (MixedFilament.cpp:866-890
/// `expand_virtual_extruder_ids`).
fn real_filaments(config: &DynamicPrintConfig, used: BTreeSet<i32>) -> BTreeSet<i32> {
    let physical = config.floats("filament_diameter").len();
    if physical == 0 || used.last().is_none_or(|&highest| highest <= physical as i32) {
        return used;
    }
    let mixed = mixed_filament_manager(config);
    let mut real = BTreeSet::new();
    for id in used {
        match mixed.mixed_filament_from_id(id as u32, physical).filter(|mf| id > physical as i32 && mf.enabled) {
            Some(mf) => {
                real.extend([mf.component_a as i32, mf.component_b as i32]);
                real.extend(decode_gradient_component_ids(&mf.gradient_component_ids, physical).into_iter().map(|id| id as i32));
            }
            None => {
                real.insert(id);
            }
        }
    }
    real
}

/// cli_snapmaker.cpp:959-1007 `post_apply_filament_notes` (Plater.cpp:13478-13540, GLCanvas3D.cpp:12294-12313)
fn post_apply_filament_notes(plate: &AppliedPlate<'_>, used: &[u32]) {
    let AppliedPlate { config, plate_id, .. } = *plate;
    let note = |tag: &str, text: &str| {
        emit_event(&json!({"event": "warning", "tag": tag, "plate_id": plate_id, "message": text}));
        println!("Warning: {text}");
    };
    if let Some(rules) = resources_of_program().and_then(|resources| FilamentHotBedNozzleRules::load(&resources)) {
        let mismatch = rules.filament_rule_mismatch(config, used);
        if mismatch.graphic_effect_plate {
            note("GraphicEffectPlateAdhesion", "Note: Low adhesion to the graphic effect plate may cause failure. Use a different filament instead.");
        }
        if mismatch.pei_not_pla && !mismatch.pei_tpu {
            note("SmoothPeiAdhesion", "Note: Filament may not adhere well to the smooth PEI plate on the first layer. Apply glue before printing.");
        }
        if let Some(nozzle) = mismatch.nozzle {
            let preset = if nozzle.filament_preset_name.is_empty() { "(unknown)" } else { &nozzle.filament_preset_name };
            note(
                "NozzleFilamentNotRecommended",
                &format!("Note: Using a {} mm {} nozzle for {preset} is not recommended.", nozzle.nozzle_diameter_mm, nozzle.nozzle_type_key),
            );
        }
        if mismatch.pei_tpu {
            note("SmoothPeiTpuAdhesion", "Note: Filament may stick too strongly to the smooth PEI plate. Apply glue to protect the plate and ease part removal.");
        }
    }
    let types = config.strings("filament_type");
    if ["PLA", "PETG"].iter().all(|material| types.iter().any(|kind| kind == material)) {
        emit_event(&json!({"event": "warning", "tag": "PlaPetgMix", "plate_id": plate_id,
            "message": "This plate uses both PLA and PETG filaments. PLA and PETG adhere poorly to each other; check the print."}));
    }
}

/// cli_snapmaker.cpp:1282-1295 `snapmaker_pre_slice_check`
fn snapmaker_pre_slice_check(plate: &AppliedPlate<'_>) -> Result<(), PlateRefusal> {
    let warning = desktop_pre_slice_blockers(plate).map_err(|(code, sentence)| PlateRefusal { text: sentence.clone(), sentence, code })?;
    if let Some(warning) = warning {
        emit_event(&json!({"event": "warning", "tag": "ColdPlateNotRecommended", "plate_id": plate.plate_id, "message": warning}));
        println!("Warning: {warning}");
    }
    Ok(())
}

/// cli_snapmaker.cpp:11-70 `desktop_used_filament_slots` (Plater.cpp:511-582), from 0
fn desktop_used_filament_slots(plate: &AppliedPlate<'_>, objects: &[&ModelObject], num_filaments: i32) -> BTreeSet<usize> {
    let mut slots = BTreeSet::new();
    let mut insert = |id: i32| {
        if (1..=num_filaments).contains(&id) {
            slots.insert(id as usize - 1);
        }
    };
    for key in ["wipe_tower_filament", "support_filament", "support_interface_filament"] {
        insert(plate.config.int(key));
    }
    if objects.iter().any(|object| object.config.option("extruder").and_then(|opt| opt.get_int().ok()).unwrap_or(0) == 0) {
        for key in ["wall_filament", "sparse_infill_filament", "solid_infill_filament"] {
            insert(plate.config.int(key));
        }
        // `Print::apply` takes it out of the settings it runs with.
        insert(plate.loaded.optptr("extruder").and_then(|opt| opt.get_int().ok()).unwrap_or(0));
    }
    let mut from_model_config = |config: &ModelConfigObject| {
        for key in [
            "extruder", "support_filament", "support_interface_filament", "wall_filament", "sparse_infill_filament", "solid_infill_filament",
            "wipe_tower_filament",
        ] {
            insert(config.option(key).and_then(|opt| opt.get_int().ok()).unwrap_or(0));
        }
    };
    for object in objects {
        from_model_config(&object.config);
        object.volumes.iter().for_each(|volume| from_model_config(&volume.config));
    }
    for object in objects {
        object.volumes.iter().flat_map(|volume| volume_extruders(volume, object)).for_each(&mut insert);
    }
    slots
}

/// cli_snapmaker.cpp:319-530 `desktop_pre_slice_blockers` (Plater.cpp:21704-21749): the code and the sentence of the refusal, or
/// a warning. There is no flag that allows a mix of temperatures in this program.
fn desktop_pre_slice_blockers(plate: &AppliedPlate<'_>) -> Result<Option<String>, (i32, String)> {
    let AppliedPlate { loaded, config, model, plate_id } = *plate;
    let filament_types = config.strings("filament_type");
    if filament_types.is_empty() {
        return Ok(None);
    }
    let names: &[String] = if loaded.optptr("filament_settings_id").is_some() { config.strings("filament_settings_id") } else { &[] };
    // "[1] Name", the desktop's `filament_display_label` (Plater.cpp:282-305)
    let label = |slot: usize| format!("[{}] {}", slot + 1, names.get(slot).map_or("unknown", String::as_str));
    let list = |slots: &[usize]| slots.iter().map(|&slot| label(slot)).collect::<Vec<_>>().join(", ");

    let plain;
    let objects: Vec<&ModelObject> = match model {
        Some(model) => model.objects.iter().collect(),
        None => {
            plain = super::plain_object();
            vec![&plain]
        }
    };
    let used = desktop_used_filament_slots(plate, &objects, filament_types.len() as i32);

    // `check_filament_temp_mixing` (Plater.cpp:22567-22722)
    let high_flags = config.booleans("filament_is_high_temperature");
    let (high, low): (Vec<usize>, Vec<usize>) = used.iter().partition(|&&slot| high_flags.get(slot).is_some_and(|&flag| flag != 0));
    if !high.is_empty() && !low.is_empty() {
        return Err((
            CLI_FILAMENTS_DIFFERENT_TEMP,
            format!(
                "Plate {plate_id}: detected both high and low temperature materials (filament_is_high_temperature). Mixed printing may result in extruder clogging, nozzle damage, or layer adhesion issues. High temperature: {}. Low temperature: {}. Pass --allow-mix-temp to slice anyway.",
                list(&high),
                list(&low)
            ),
        ));
    }

    // `get_cold_plate_compat_state` (Plater.cpp:23064-23144): the Cool Steel Plate has the plate type of the Supertack one.
    let mut warning = None;
    if loaded.optptr("curr_bed_type").is_some() && config.int("curr_bed_type") == BedType::BtSuperTack as i32 {
        let of = |key: &str, slot: usize| config.ints(key).get(slot).copied().unwrap_or(0);
        let temperatures = |slot: usize| (of("supertack_plate_temp", slot), of("supertack_plate_temp_initial_layer", slot));
        let unsupported: Vec<String> = used
            .iter()
            .map(|&slot| (slot, temperatures(slot)))
            .filter(|(_, (other, first))| *first <= 0 || *other <= 0)
            .map(|(slot, (other, first))| format!("{} (supertack_plate_temp = {other}, supertack_plate_temp_initial_layer = {first})", label(slot)))
            .collect();
        if !unsupported.is_empty() {
            return Err((
                CLI_FILAMENT_NOT_MATCH_BED_TYPE,
                format!(
                    "Plate {plate_id}: the Cool Steel Plate is not recommended for {}. Give the filament settings with --filament <file> and set supertack_plate_temp and supertack_plate_temp_initial_layer above 0 there, or choose a filament preset that has them with --filament-preset <name>.",
                    unsupported.join(", ")
                ),
            ));
        }
        let tpu: Vec<usize> = used.iter().copied().filter(|&slot| filament_types.get(slot).is_some_and(|kind| kind == "TPU")).collect();
        if !tpu.is_empty() {
            warning = Some(format!(
                "The Cool Steel Plate is not recommended for {}. It may be hard to remove. Use a textured PEI plate or heat the bed.",
                list(&tpu)
            ));
        }
    }

    check_mixed_filaments(plate, &objects, filament_types, &label)?;

    // `check_flow_ratio_zero` (Plater.cpp:22907-23014): the first value of the filament's group in an option with a value for
    // each flow (`get_config_idx`, PrintConfig.cpp:7684-7696).
    let flow_ratios = config.floats("filament_flow_ratio");
    let steps = config.ints("filament_flow_step_size");
    let group_start = |slot: usize| if steps.is_empty() { slot } else { (0..slot).map(|i| steps.get(i).map_or(1, |&step| step.max(1) as usize)).sum() };
    let offenders: Vec<String> = used
        .iter()
        .filter_map(|&slot| flow_ratios.get(group_start(slot)).filter(|&&ratio| ratio <= 0.).map(|&ratio| (slot, ratio)))
        .map(|(slot, ratio)| format!("{} (filament_flow_ratio = {})", label(slot), libslic3r::gcode::gcode_template::format_g6(ratio)))
        .collect();
    if !offenders.is_empty() {
        return Err((
            CLI_VALIDATE_ERROR,
            format!(
                "Plate {plate_id}: flow ratio is 0%, resulting in zero extrusion and no valid toolpath. Filament(s): {}. Give the filament settings with --filament <file> and set filament_flow_ratio above 0 there, or choose a filament preset that has it with --filament-preset <name>.",
                offenders.join("; ")
            ),
        ));
    }
    Ok(warning)
}

/// `has_incompatible_mixed_filament_in_use` (Plater.cpp:13556-13607)
fn check_mixed_filaments(plate: &AppliedPlate<'_>, objects: &[&ModelObject], filament_types: &[String], label: &dyn Fn(usize) -> String) -> Result<(), (i32, String)> {
    let AppliedPlate { config, plate_id, .. } = *plate;
    let physical = config.floats("filament_diameter").len().max(1);
    let mixed = mixed_filament_manager(config);
    let enabled_rows = mixed.mixed_filaments().iter().filter(|row| row.enabled && !row.deleted).count();
    if enabled_rows > 0 {
        let total = mixed.total_filaments(physical);
        emit_event(&json!({"event": "config_normalized", "tag": "MixedFilamentsRead", "plate_id": plate_id, "physical": physical,
            "enabled_rows": enabled_rows, "total_filaments": total,
            "message": format!("The project states {enabled_rows} enabled mixed filament(s): {total} filaments in all, physical and mixed")}));
    }
    let used_virtual: BTreeSet<i32> =
        objects.iter().flat_map(|object| object.volumes.iter().flat_map(|volume| volume_extruders(volume, object))).filter(|&id| id > physical as i32).collect();
    let mut table = None;
    for id in used_virtual {
        let Some(mf) = mixed.mixed_filament_from_id(id as u32, physical).filter(|mf| mf.enabled && !mf.deleted) else { continue };
        if mixed_filament_compatible(mf, physical, filament_types, &mut table) {
            continue;
        }
        let describe = |component: u32| {
            let slot = (component as usize).wrapping_sub(1);
            format!("{} ({})", label(slot), filament_types.get(slot).map_or("unknown", String::as_str))
        };
        let mut sentence = format!(
            "Plate {plate_id}: filament slot [{id}] is a mixed filament of {} and {}, and the filament compatibility table marks those materials incompatible. mixed_filament_definitions is a project setting, not a filament one, so correct it on the command line with --mixed-filament-definitions \"<rows>\" (each row lists the two component filaments it mixes), or in the process settings given with --load-settings.",
            describe(mf.component_a),
            describe(mf.component_b)
        );
        if let Some(problem) = table.as_ref().and_then(|table: &MixTable| table.problem.as_ref()) {
            sentence += &format!(" The filament compatibility table was not loaded ({problem}), so only a mix of one material counts as compatible.");
        }
        return Err((CLI_VALIDATE_ERROR, sentence));
    }
    Ok(())
}

/// MixedColorMatchHelpers.cpp:1132-1141: the materials the rule of the mixed filaments knows.
const MIX_CATEGORIES: [&str; 9] = ["PLA", "PETG", "TPU", "PET", "ABS", "ASA", "PC", "PA", "SUPPORT"];

fn mix_category(name: &str) -> Option<usize> {
    MIX_CATEGORIES.iter().position(|&category| category == name)
}

/// MixedColorMatchHelpers.cpp:1157-1225: which materials go together, from the application's filament_compatibility.json.
struct MixTable {
    compatible: [[bool; MIX_CATEGORIES.len()]; MIX_CATEGORIES.len()],
    /// Why the file was not read
    problem: Option<String>,
}

impl MixTable {
    fn load(resources: Option<&Path>) -> Self {
        let mut compatible = [[false; MIX_CATEGORIES.len()]; MIX_CATEGORIES.len()];
        (0..MIX_CATEGORIES.len()).for_each(|i| compatible[i][i] = true);
        let path = format!("{}/profiles/Snapmaker/filament/filament_compatibility.json", resources.unwrap_or(Path::new("")).display());
        let problem = match std::fs::read(&path) {
            Err(_) => Some(format!("cannot open {path}")),
            Ok(text) => match serde_json::from_slice::<serde_json::Value>(&text) {
                Err(e) => Some(format!("cannot read {path}: {e}")),
                Ok(root) => match root.get("compatibility") {
                    None => Some(format!("no 'compatibility' key in {path}")),
                    Some(rows) => {
                        for (name, partners) in rows.as_object().into_iter().flatten() {
                            let Some(a) = mix_category(name) else { continue };
                            for b in partners.as_array().into_iter().flatten().filter_map(|partner| mix_category(partner.as_str()?)) {
                                (compatible[a][b], compatible[b][a]) = (true, true);
                            }
                        }
                        None
                    }
                },
            },
        };
        if let Some(problem) = &problem {
            emit_event(&json!({"event": "warning", "tag": "FilamentCompatibilityTableNotLoaded", "path": path,
                "message": format!("The filament compatibility table was not loaded ({problem}); each filament type is taken as compatible with itself only, as the desktop does")}));
        }
        Self { compatible, problem }
    }
}

/// MixedColorMatchHelpers.cpp:1359-1419 `is_filament_compatible(MixedFilament)`: whether the materials a mixed filament is made of go
/// together.
fn mixed_filament_compatible(mf: &MixedFilament, num_physical: usize, filament_types: &[String], table: &mut Option<MixTable>) -> bool {
    let mut ids: Vec<u32> = Vec::new();
    if !mf.manual_pattern.is_empty() {
        let pattern = normalize_manual_pattern(&mf.manual_pattern);
        for group in split_pattern_groups(&pattern) {
            ids.extend(split_pattern_group_to_tokens(&group).iter().map(|token| physical_filament_from_token(token, mf, num_physical)));
        }
    } else {
        ids.extend([mf.component_a, mf.component_b]);
        ids.extend(decode_gradient_component_ids(&mf.gradient_component_ids, 0));
    }
    ids.retain(|&id| id >= 1 && id as usize <= num_physical);
    match ids.len() {
        0 => return false,
        1 => return true,
        _ => {}
    }
    // MixedColorMatchHelpers.cpp:1315-1357 `is_filament_compatible(ids)`
    let Some(categories) = ids.iter().map(|&id| mix_category(filament_types.get(id as usize - 1)?)).collect::<Option<Vec<usize>>>() else { return false };
    if categories.iter().all(|&category| category == categories[0]) {
        return true;
    }
    let table = table.get_or_insert_with(|| MixTable::load(resources_of_program().as_deref()));
    categories.iter().enumerate().all(|(i, &a)| categories[i + 1..].iter().all(|&b| table.compatible[a][b]))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_applications_table_of_materials() {
        let Some(resources) = crate::libslic3r_version::resources_of_the_pin() else { return };
        let mut table = Some(MixTable::load(Some(&resources)));
        assert_eq!(table.as_ref().unwrap().problem, None);
        let types = ["PLA", "PLA", "PETG", "ABS", "Nylon"].map(str::to_owned);
        let mut of = |a: u32, b: u32| mixed_filament_compatible(&MixedFilament { component_a: a, component_b: b, ..Default::default() }, types.len(), &types, &mut table);
        assert!(of(1, 2));
        assert!(!of(1, 4));
        assert!(!of(1, 5));
        // Only a category the table knows is looked up in it; one filament alone is.
        assert!(of(5, 9));
    }
}
