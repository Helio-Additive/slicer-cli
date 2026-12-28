//! `--old-to-new-filament-map` (cli_load_settings.cpp:3252-3374 `apply_filament_remap`, Bambu Studio): the project's filaments
//! replaced by the ones the command line gives.

use super::*;
use libslic3r::filament_mixer::parse_mixed_components;
use libslic3r::filament_remapper::{remap_project_filaments, FilamentRemapInput};
use libslic3r::model::Model;
use libslic3r::utils::CLI_INVALID_VALUES_IN_3MF;

/// `extra` is the setting flags as given: the merge before this takes the colours out of its own copy. `new_filaments` are the
/// presets of `--load-filaments` with their names and ids. `model` is the project's; model files have nothing to renumber.
pub(super) fn apply_filament_remap(
    old_to_new_map: &[i32], new_filaments: &[(DynamicPrintConfig, String, String)], extra: &DynamicPrintConfig, config: &mut DynamicPrintConfig,
    model: Option<&mut Model>,
) -> StepResult {
    if !is_bambu() || old_to_new_map.is_empty() {
        return Ok(());
    }
    let flags = |key: &str| vals::<u8>(extra, key).cloned().unwrap_or_default();
    let mut input = FilamentRemapInput {
        colors: strings(extra, "filament_colour"),
        mixed_components: strings(extra, "filament_mixed_components"),
        mixed_ratios: strings(extra, "filament_mixed_sublayer_ratios"),
        is_mixed: flags("filament_is_mixed"),
        mixed_gradient: flags("filament_mixed_gradient"),
        old_to_new_map: old_to_new_map.to_vec(),
        ..Default::default()
    };
    let n_new = input.colors.len();
    if n_new == 0 || input.is_mixed.len() != n_new {
        return fail(
            CLI_INVALID_PARAMS,
            format!(
                "--old-to-new-filament-map needs the new filament list: --filament-colour and --filament-is-mixed with one value per new \
                 filament ({n_new} colours, {} filament_is_mixed values given)",
                input.is_mixed.len()
            ),
        );
    }
    for list in [&mut input.mixed_components, &mut input.mixed_ratios] {
        list.resize(list.len().max(n_new), String::new());
    }
    input.mixed_gradient.resize(input.mixed_gradient.len().max(n_new), 0);
    if new_filaments.len() < n_new {
        return fail(
            CLI_INVALID_PARAMS,
            format!(
                "--old-to-new-filament-map: --load-filaments gives {} filament presets for {n_new} new filaments; give one per new filament, and \
                 --load-defaultfila to fill empty and mixed slots",
                new_filaments.len()
            ),
        );
    }
    // Physical slots take their preset's type; mixed ones copy their first component's preset.
    for (i, (preset, name, id)) in new_filaments[..n_new].iter().enumerate() {
        let physical = input.is_mixed[i] == 0;
        input.filament_presets.push(if physical { preset.clone() } else { DynamicPrintConfig::new() });
        input.filament_preset_names.push(if physical { name.clone() } else { String::new() });
        input.filament_ids.push(if physical { id.clone() } else { String::new() });
        let of_preset = strings(preset, "filament_type").into_iter().next().unwrap_or_else(|| "PLA".to_owned());
        input.types.push(if physical { of_preset } else { String::new() });
    }
    for i in (0..n_new).filter(|i| input.is_mixed[*i] != 0).collect::<Vec<_>>() {
        let first = parse_mixed_components(&input.mixed_components[i]).first().map_or(0, |first| *first as usize);
        if first < 1 || first > n_new || input.is_mixed[first - 1] != 0 {
            return fail(
                CLI_INVALID_PARAMS,
                format!("--old-to-new-filament-map: mixed filament {} names no physical filament as its first component (filament_mixed_components)", i + 1),
            );
        }
        let src = first - 1;
        input.filament_presets[i] = input.filament_presets[src].clone();
        for list in [&mut input.filament_preset_names, &mut input.filament_ids, &mut input.types] {
            list[i] = list[src].clone();
        }
    }
    let mut of_files = Model::default();
    if let Err(error) = remap_project_filaments(model.unwrap_or(&mut of_files), config, &input) {
        return fail(CLI_INVALID_PARAMS, format!("--old-to-new-filament-map: the remap failed: {error}"));
    }
    // The routing lists the remap reset, back from the command line, one per new filament.
    for (key, fill) in [("filament_map", 1), ("filament_nozzle_map", 0), ("filament_volume_map", 0)] {
        if let Some(mut values) = vals::<i32>(extra, key).cloned() {
            values.resize(n_new, fill);
            *vals_mut(config, key)? = values;
        }
    }
    for key in ["filament_map_mode", "filament_mixed_gradient_range", "filament_mixed_gradient_curve"] {
        if let Some(given) = extra.option(key) {
            config.set_key_value(key, given.clone());
        }
    }
    // The process, the new filaments, the printer.
    for key in [INHERITS_GROUP, DIFFERENT_SETTINGS] {
        let group = vals_mut::<String>(config, key)?;
        let process = group.first().cloned().unwrap_or_default();
        let printer = if group.len() >= 2 { group.last().cloned().unwrap_or_default() } else { String::new() };
        *group = vec![String::new(); n_new + 2];
        group[0] = process;
        group[n_new + 1] = printer;
    }
    let validity = config.validate(true)?;
    if !validity.is_empty() {
        let list: Vec<String> = validity.iter().map(|(key, why)| format!("{key}: {why}")).collect();
        return fail(CLI_INVALID_VALUES_IN_3MF, format!("--old-to-new-filament-map: the remapped settings are not valid: {}", list.join("; ")));
    }
    emit_event(&json!({"event": "config_normalized", "tag": "FilamentsRemapped", "filament_count": n_new,
        "message": format!("The project's filaments were remapped to the {n_new} filaments the command line gives")}));
    Ok(())
}
