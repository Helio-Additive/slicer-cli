//! src/cli_load_slice_inputs.cpp over a project: the settings that the presets and the settings files of the command line put
//! over it, once for the run, and what a printer with another bed does to its plates.

use super::cli_plate_arrange::{move_to_new_bed, prints_by_object};
use super::project::{AsLoaded, PlateLayout};
use super::project_load::ProjectRefusal;
use super::{checked_job_config_of_plate, emit_event, project_presets, BaseSettings, CliJobSettings, DynamicPrintConfig, ImportedProject, ReplacedValues, SliceOverrides};
use crate::config::{ConfigBase, ConfigOptionFloats, ConfigOptionResolver};
use crate::geometry::geometry::Vec3d;
use crate::geometry::Vec2d;
use crate::model::Model;
use anyhow::Result;
use serde_json::{json, Value};

/// What the steps after the merge compare of a printer (cli_load_settings.hpp `ProjectFacts`, its `old_*`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PrinterShape {
    /// The printable area in whole millimetres, 0 for one of fewer than four corners.
    pub width: i32,
    pub depth: i32,
    pub height: i32,
    pub exclude_area: Vec<Vec2d>,
    /// The extruder's clearances: to the rod, to the lid, its radius and, where the engine has it, its distance to the rod.
    pub clearances: [f32; 4],
}

/// What the presets and the settings files did to a project (cli_load_settings.hpp `SettingsMerge`), with the facts of the file
/// that the later steps read (`ProjectFacts`).
pub struct ProjectMerge {
    pub machine_switch: bool,
    pub printer_changed: bool,
    pub new_printer_name: String,
    pub new_printer_system_name: String,
    /// The extruders of the file's printer; 0 when no settings were merged.
    pub project_extruder_count: usize,
    pub current_printer_name: String,
    pub current_printer_system_name: String,
    pub current_printer_model: String,
    /// The maker's changes that did not stay, with the maker's value.
    pub maker_settings_not_kept: Vec<(String, Option<String>)>,
    /// The printer the file was saved for, and how the engine reads one out of settings.
    pub project_printer: PrinterShape,
    pub shape_of: fn(&DynamicPrintConfig) -> PrinterShape,
}

/// The settings steps the command line's own files take over a project: `base` has the project's settings as loaded, the second
/// is what the file states, and the objects follow a change of the extruders.
pub type ProjectSettingsSteps<'a> = &'a dyn Fn(&mut BaseSettings, &DynamicPrintConfig, &mut Model) -> Result<ProjectMerge>;

/// How [`super::settle_extruder_nozzle_stats`] treats a project that the run moved to another printer.
#[derive(Clone, Copy, Default)]
pub(super) struct NozzlesOfMove<'a> {
    pub machine_switch: bool,
    pub printer_changed: bool,
    /// The run names a printer that is not the project's.
    pub renamed: bool,
    pub project_printer_model: &'a str,
    /// The flags of the run, which may describe the nozzle rack.
    pub flags: Option<&'a std::collections::BTreeMap<String, String>>,
}

/// Where a plate stands in the scene and the instances on it, once the run moved the project to another bed.
#[derive(Debug, Clone, Default)]
pub(super) struct PlacedPlate {
    pub origin: (f64, f64),
    pub members: Vec<(usize, usize)>,
}

/// The flags of a run as putting the settings files together left them.
pub(super) fn merged_flags(given: Option<&SliceOverrides<'_>>, changed: &std::collections::BTreeMap<String, Option<String>>) -> Option<std::collections::BTreeMap<String, String>> {
    let given = given.filter(|_| !changed.is_empty())?;
    let mut values = given.values.clone();
    for (key, value) in changed {
        match value {
            Some(value) => values.insert(key.clone(), value.clone()),
            None => values.remove(key),
        };
    }
    Some(values)
}

/// The plates of a load: the one named, or all of them.
fn loaded_plates(project: &ImportedProject, plate_id: i32) -> std::ops::Range<usize> {
    if plate_id > 0 { plate_id as usize - 1..plate_id as usize } else { 0..project.plates.len().max(1) }
}

/// 334-464 `merge_slice_settings` and 1390-1465 of `load_slice_inputs`: the settings of the run over the project as loaded.
/// `plate_id` is the plate loaded, 0 for all. `named_plate`: the run slices one plate by its number.
pub(super) fn settle_project_settings(
    project: &mut ImportedProject, mut loaded: AsLoaded, plate_id: i32, named_plate: bool, job: &CliJobSettings<'_>, steps: ProjectSettingsSteps<'_>,
    failed: &mut super::FailedPlate,
) -> Result<AsLoaded> {
    let config = if loaded.flat {
        // The file's values lie over the command line's own defaults.
        let read = crate::print::full_print_config_from_settings(&loaded.value);
        let keys: Vec<String> = loaded.value.as_object().map(|map| map.keys().filter(|key| read.has(key)).cloned().collect()).unwrap_or_default();
        let mut config = super::set_default_config()?;
        config.apply_only(&read, &keys, true)?;
        config
    } else {
        crate::print::full_print_config_from_settings(&loaded.value)
    };
    let mut base = BaseSettings { config, plate_chosen: false, nozzle_map_supplied: false, flags_changed: Default::default() };
    // `project_facts` describes the file, not what the load over the presets made of it.
    let mut file = DynamicPrintConfig::full_print_config();
    file.apply(&project.config, true)?;
    let merge = steps(&mut base, &file, &mut project.model)?;
    // 433-456: a maker's setting that did not stay was replaced by a preset.
    for (key, value) in &merge.maker_settings_not_kept {
        if !loaded.replaced.contains(key) {
            loaded.replaced.push(key.clone());
        }
        if let Some(value) = value {
            let values = loaded.replaced_file_values.entry(key.clone()).or_default();
            if !values.contains(value) {
                values.push(value.clone());
            }
        }
    }
    if !merge.maker_settings_not_kept.is_empty() {
        loaded.replaced.sort();
    }
    failed.settings_replaced_by_presets.clone_from(&loaded.replaced);
    failed.replaced_values = ReplacedValues { file: loaded.replaced_file_values.clone(), ..Default::default() };
    loaded.nozzle_map_supplied = base.nozzle_map_supplied;
    loaded.value = base.settings()?;
    loaded.flags_changed = base.flags_changed;
    let moved = merge.machine_switch || merge.printer_changed;
    loaded.extruders_before_move = moved.then_some(merge.project_extruder_count);
    super::replace_filament::replace_in_settings(job.replace_filaments, &project.replaced_places, &mut loaded.value, true)?;

    // The settings with the flags over them, which the steps below read. Where a plate's settings are refused they do not run, and
    // the plate says it.
    let flags = merged_flags(job.overrides, &loaded.flags_changed);
    let overrides = job.overrides.map(|given| SliceOverrides { values: flags.as_ref().unwrap_or(given.values), fill_density: given.fill_density, report_rejections: &|| {} });
    let mut config = checked_job_config_of_plate(&mut loaded.value.clone(), overrides.as_ref(), None, None)?;
    super::engine_events::hold_events();
    let plates = loaded_plates(project, plate_id);
    let accepted = plates.clone().all(|index| {
        let mut value = loaded.value.clone();
        let number = if plate_id == 0 && project.plates.len() <= 1 { 0 } else { index as i32 + 1 };
        let _ = super::cli_plate_scope::apply_plate_own_settings(&mut value, &project.plates, number);
        checked_job_config_of_plate(&mut value, overrides.as_ref(), None, Some((&[], number))).is_ok()
    });
    super::engine_events::take_held_events();
    if !accepted || project.model.objects.is_empty() {
        return Ok(loaded);
    }
    let shrink_to_new_bed = move_loaded_project_to_bed(project, plates.clone(), &merge, &mut config, &mut loaded.value);
    let given = |key: &str| job.overrides.is_some_and(|o| o.values.contains_key(key));
    if crate::engine::engine().front_end_puts_towers_inside_plate() {
        // 1436-1462: on another printer the plate the tower must be inside is the new one.
        if merge.printer_changed && !given("wipe_tower_x") && !given("wipe_tower_y") {
            put_moved_towers_inside_plate(project, plates.clone(), &mut config, &mut loaded.value);
        }
        super::settle_extruder_nozzle_stats_of_move(
            &mut config,
            &mut loaded.value,
            true,
            NozzlesOfMove {
                machine_switch: merge.machine_switch,
                printer_changed: merge.printer_changed,
                renamed: !merge.new_printer_name.is_empty() && merge.new_printer_name != merge.current_printer_name,
                project_printer_model: &merge.current_printer_model,
                flags: overrides.as_ref().map(|given| given.values),
            },
        )?;
    }
    if named_plate && shrink_to_new_bed == 0 {
        refuse_clearance_arrange(project, plates.start, &merge, &config)?;
    }
    Ok(loaded)
}

/// The plate's own print sequence, else the project's (get_print_sequence, BambuStudio.cpp 4403-4416).
fn plate_is_sequence(project: &ImportedProject, index: usize, config: &DynamicPrintConfig) -> bool {
    project.plates.get(index).and_then(super::project::plate_prints_by_object).unwrap_or_else(|| prints_by_object(config))
}

/// The text of the towers' places in `config`, for the settings that hand them on.
fn hand_on_towers(config: &DynamicPrintConfig, value: &mut Value) -> Result<()> {
    let mut towers = DynamicPrintConfig::new();
    towers.apply_only(config, &["wipe_tower_x", "wipe_tower_y"].map(str::to_owned), true)?;
    if let (Some(value), Value::Object(towers)) = (value.as_object_mut(), project_presets::settings_of_config(&towers)) {
        value.extend(towers);
    }
    Ok(())
}

/// 880-958 `move_loaded_project_to_bed`: on a printer with another bed each plate's objects and tower move onto it, each in its own
/// frame, and the plates to their places in the grid of the new bed. `config` has the flags; what moves in it moves in `value`, the
/// settings the run hands on, whose own towers a flag does not touch. Returns `shrink_to_new_bed`.
fn move_loaded_project_to_bed(project: &mut ImportedProject, plates: std::ops::Range<usize>, merge: &ProjectMerge, config: &mut DynamicPrintConfig, value: &mut Value) -> i32 {
    let count = project.plates.len().max(1);
    let mut placed: Vec<PlacedPlate> = {
        let layout = PlateLayout::of(project);
        let alone = plates.len() == 1 && count > 1;
        (0..count)
            .map(|index| PlacedPlate {
                origin: layout.grid_origin(index),
                members: match (alone, plates.contains(&index)) {
                    (true, false) => Vec::new(),
                    (true, true) => layout.all_instances(&project.model),
                    _ => layout.members(&project.model, &project.plates, index),
                },
            })
            .collect()
    };
    let moved_to_printer = merge.machine_switch || merge.printer_changed;
    let mut own = crate::print::full_print_config_from_settings(value);
    let mut shrink_to_new_bed = 0;
    let mut moved_towers = false;
    for index in plates {
        let plate = super::threemf_model_for_print(&PlateLayout::of(project).scope(&project.model, Some(placed[index].members.clone()), index));
        let by_object = plate_is_sequence(project, index, config);
        let (shrink, offset) = move_to_new_bed(&plate, config, merge, moved_to_printer, index, by_object);
        shrink_to_new_bed = shrink;
        if offset.x == 0. && offset.y == 0. {
            continue;
        }
        for &(object, instance) in &placed[index].members {
            let instance = &mut project.model.objects[object].instances[instance];
            let at = instance.get_offset();
            instance.set_offset(&Vec3d::new(at.x + offset.x, at.y + offset.y, at.z));
        }
        for settings in [&mut *config, &mut own] {
            for (key, by) in [("wipe_tower_x", offset.x), ("wipe_tower_y", offset.y)] {
                let opt = settings.option_mut(key, false).ok().flatten().and_then(|opt| opt.as_any_mut().downcast_mut::<ConfigOptionFloats>());
                let Some(opt) = opt.filter(|opt| !opt.values.is_empty()) else { continue };
                if opt.values.len() <= index {
                    opt.values.resize(index + 1, opt.values[0]);
                }
                opt.values[index] += by;
            }
        }
        moved_towers = true;
        emit_event(&json!({"event": "arranged", "tag": "MovedToNewBed", "shrink_to_new_bed": shrink,
            "message": format!("The plate's objects and prime tower moved by ({:.2}, {:.2}) mm onto this printer's bed", offset.x, offset.y)}));
    }
    if moved_towers {
        let _ = hand_on_towers(&own, value);
    }
    // 934-957: the plates' places in the grid of the new bed.
    let moves_by_bed = !crate::engine::engine().front_end_puts_towers_inside_plate();
    let translated = if moves_by_bed { shrink_to_new_bed > 0 } else { moved_to_printer };
    if translated && super::cli_arrange_points(config, "printable_area").len() >= 4 && !project.plates.is_empty() {
        let version = crate::semver::Semver::zero();
        for (index, plate) in placed.iter_mut().enumerate() {
            let origin = PlateLayout::of_settings(config, &version, count).grid_origin(index);
            let delta = (origin.0 - plate.origin.0, origin.1 - plate.origin.1);
            if delta == (0., 0.) {
                continue;
            }
            for &(object, instance) in &plate.members {
                let instance = &mut project.model.objects[object].instances[instance];
                let at = instance.get_offset();
                instance.set_offset(&Vec3d::new(at.x + delta.0, at.y + delta.1, at.z));
            }
            plate.origin = origin;
        }
    }
    project.placed = Some(placed);
    shrink_to_new_bed
}

/// 1436-1462, with 133-181 `put_project_towers_inside_plate`: the towers of the plates loaded put inside the new printer's plate.
fn put_moved_towers_inside_plate(project: &ImportedProject, plates: std::ops::Range<usize>, config: &mut DynamicPrintConfig, value: &mut Value) {
    let count = project.plates.len().max(1);
    let layout = PlateLayout::of(project);
    let place = |config: &DynamicPrintConfig, index: usize| {
        let at = |key| super::cli_arrange_floats(config.option(key)).get(index).copied();
        Some((at("wipe_tower_x")?, at("wipe_tower_y")?))
    };
    let mut towers = Vec::new();
    for index in plates {
        let plate = super::threemf_model_for_print(&layout.scoped(&project.model, &project.plates, index));
        let before = place(config, index);
        super::cli_put_tower_inside_plate(config, &plate, index, count);
        if let (Some(before), Some(after)) = (before, place(config, index)) {
            if (before.0 - after.0).abs() > 1e-3 || (before.1 - after.1).abs() > 1e-3 {
                towers.push(format!("plate {}: ({:.2}, {:.2}) -> ({:.2}, {:.2})", index + 1, before.0, before.1, after.0, after.1));
            }
        }
    }
    let _ = hand_on_towers(config, value);
    // Said only when the run prints a tower.
    if !towers.is_empty() && config.option("enable_prime_tower").is_some_and(|opt| opt.get_bool().unwrap_or(false)) {
        emit_event(&json!({"event": "config_normalized", "tag": "PrimeTowerMoved",
            "message": format!("The prime tower was put inside the new printer's plate: {}", towers.join("; "))}));
    }
}

/// src/cli_slice_plate.cpp:496-534: a change of the extruder's clearances arranges a plate printed by object again. That
/// arrangement of a project's plate is not ported, so the run is refused.
fn refuse_clearance_arrange(project: &ImportedProject, index: usize, merge: &ProjectMerge, config: &DynamicPrintConfig) -> Result<(), ProjectRefusal> {
    let printer_changed = !crate::engine::engine().front_end_puts_towers_inside_plate()
        || !merge.new_printer_system_name.is_empty() && merge.new_printer_system_name != merge.current_printer_system_name;
    let changed = merge.project_printer.clearances.iter().zip((merge.shape_of)(config).clearances).any(|(&old, new)| old != 0. && old != new);
    if !(printer_changed && changed && plate_is_sequence(project, index, config)) {
        return Ok(());
    }
    Err(ProjectRefusal::new(
        crate::utils::CLI_UNSUPPORTED_OPERATION,
        "The printer's extruder clearances differ from the project's, and this plate prints by object, so it has to be arranged again. \
         This program does not arrange a project's plate yet; use the C++ program of this engine",
    ))
}
