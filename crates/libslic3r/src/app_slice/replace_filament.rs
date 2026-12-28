//! `--replace-filament FROM:TO`: src/cli_run_steps.cpp:513-608 and src/cli_load_slice_inputs.cpp:1349-1425.

use super::project_load::ProjectRefusal;
use crate::config::ConfigOptionResolver;
use crate::custom_g_code::Type;
use crate::model::{Model, ModelConfig};
use crate::print_config::config_def::{print_config_def, DynamicPrintConfig};
use crate::triangle_selector::EnforcerBlockerType;

/// src/cli_run_steps.cpp:515-525 `feature_keys`: the wall and infill filaments a process, object, part or height range may set.
/// Bambu Studio and Snapmaker Orca have the first three, OrcaSlicer the six in their place: those the engine defines.
const FEATURE_KEYS: [&str; 9] = [
    "wall_filament", "sparse_infill_filament", "solid_infill_filament", "outer_wall_filament_id", "inner_wall_filament_id",
    "sparse_infill_filament_id", "internal_solid_filament_id", "top_surface_filament_id", "bottom_surface_filament_id",
];

fn feature_keys() -> impl Iterator<Item = &'static str> {
    FEATURE_KEYS.into_iter().filter(|key| print_config_def().options.contains_key(*key))
}

/// src/cli_run_steps.cpp:527-537 `replace_filament_in_settings`, on the settings as the run hands them on.
fn replace_filament_in_settings(settings: &mut serde_json::Value, from: i32, to: i32) -> i32 {
    let config = crate::print::full_print_config_from_settings(settings);
    let mut changed = 0;
    for key in feature_keys() {
        if config.option(key).and_then(|filament| filament.get_int().ok()) == Some(from) {
            settings[key] = to.to_string().into();
            changed += 1;
        }
    }
    changed
}

/// src/cli_run_steps.cpp:539-608 `replace_filament_on_model`: the places of the model that printed with `from`.
pub(super) fn replace_filament_on_model(model: &mut Model, from: i32, to: i32) -> i32 {
    let last = i32::from(EnforcerBlockerType::extruder_max().0);
    if from == to || from < 1 || to < 1 || from > last || to > last {
        return 0;
    }
    let mut changed = 0;
    let mut follow = |config: &mut ModelConfig, is_object: bool| {
        let int_of = |config: &ModelConfig, key: &str| config.option(key).and_then(|option| option.get_int().ok());
        for key in feature_keys() {
            if int_of(config, key) == Some(from) {
                config.set(key, to);
                changed += 1;
            }
        }
        // An object with no filament of its own prints with filament 1.
        let own = int_of(config, "extruder").unwrap_or(i32::from(is_object));
        if (if is_object { own.max(1) } else { own }) == from {
            config.set("extruder", to);
            changed += 1;
        }
    };
    let mut painted = 0;
    for object in &mut model.objects {
        follow(&mut object.config, true);
        for volume in &mut object.volumes {
            follow(&mut volume.config, false);
            if volume.mmu_segmentation_facets.is_empty() {
                continue;
            }
            // The other engines map every state at once (`remap_states`, `remap_extruder_ids`), all but one to itself.
            let mesh = volume.mesh().clone();
            painted += i32::from(volume.mmu_segmentation_facets.replace_state(&mesh, EnforcerBlockerType(from as i8), EnforcerBlockerType(to as i8)));
        }
        for range in object.layer_config_ranges.values_mut() {
            follow(range, false);
        }
    }
    changed += painted;
    for plate in model.plates_custom_gcodes.values_mut() {
        for item in &mut plate.gcodes {
            if item.gcode_type == Type::ToolChange && item.extruder == from {
                item.extruder = to;
                changed += 1;
            }
        }
    }
    changed
}

/// src/cli_load_slice_inputs.cpp:1355-1363 `refuse_undefined_filament`: a filament after the colon that the run does not have.
/// The engine would print that feature with filament 1, so the run is refused.
pub(super) fn refuse_undefined_filament(replacements: &[(i32, i32)], config: &DynamicPrintConfig, whose: &str) -> Result<(), ProjectRefusal> {
    let defined = crate::g_code::front_end_project_filament_count(config) as i32;
    let Some((from, to)) = replacements.iter().find(|(_, to)| defined > 0 && *to > defined) else { return Ok(()) };
    let why = format!(
        "--replace-filament {from}:{to}: {whose} {defined} filaments, so there is no filament {to}. Give a filament from 1 to {defined} after the colon."
    );
    super::emit_event(&serde_json::json!({"event": "config_refused", "tag": "ReplaceFilamentNotDefined", "from": from, "to": to,
        "filaments_defined": defined, "message": why}));
    Err(ProjectRefusal::new(crate::utils::CLI_INVALID_PARAMS, &why))
}

/// src/cli_load_slice_inputs.cpp:1400-1425: the wall and infill filaments of the settings the run has now, and what each
/// replacement changed; `places` are those of the model. `report`: it is said.
pub(super) fn replace_in_settings(replacements: &[(i32, i32)], places: &[i32], settings: &mut serde_json::Value, report: bool) -> Result<(), ProjectRefusal> {
    if replacements.is_empty() {
        return Ok(());
    }
    let config = crate::print::full_print_config_from_settings(settings);
    refuse_undefined_filament(replacements, &config, "the run has")?;
    for ((from, to), places) in replacements.iter().zip(places) {
        let changed = places + replace_filament_in_settings(settings, *from, *to);
        if !report {
            continue;
        }
        let message = if changed != 0 {
            format!(
                "--replace-filament {from}:{to}: what printed with filament {from} prints with filament {to} (changed in {changed}{} among objects, \
                 parts, paint, height ranges, filament changes and the process's wall and infill filaments).",
                if changed == 1 { " place" } else { " places" }
            )
        } else {
            format!(
                "--replace-filament {from}:{to}: no object, part, paint or wall or infill setting is in filament {from}, so nothing changed. A \
                 filament used only for supports is set with --support-filament and --support-interface-filament."
            )
        };
        let tag = if changed != 0 { "FilamentReplaced" } else { "ReplaceFilamentNotUsed" };
        super::emit_event(&serde_json::json!({"event": "warning", "tag": tag, "from": from, "to": to, "places_changed": changed, "message": message}));
    }
    Ok(())
}
