//! src/cli_check_downward.cpp: `--downward-check`, the other printers every plate of a project also fits on. Once for the run,
//! before the first plate is checked.

use super::cli_plate_arrange::{downward_plate_bbox, prints_by_object};
use super::plate_checks::PlateRefusal;
use super::project::PlateLayout;
use super::{emit_event, threemf_model_for_print, DynamicPrintConfig, ImportedProject};
use crate::config::{ConfigOptionResolver, ConfigOptionStrings};
use crate::geometry::Vec3d;
use crate::model::Model;
use anyhow::Result;
use serde_json::json;
use std::collections::BTreeSet;
use std::path::Path;

/// A printer to check, as the steps shared by the engines need it (cli_load_settings.hpp `DownwardPrinter`).
#[derive(Debug, Clone, Default)]
pub struct DownwardTarget {
    pub name: String,
    /// How many nozzles the machine mounts at once.
    pub max_nozzle_count: usize,
    /// The machine's printer_extruder_variant names TPU285.
    pub supports_tpu285: bool,
    pub extruder_count: i32,
    pub handle_hotend_as_extruder: bool,
}

/// Whether the printer of this number takes a plate of this size (cli_load_settings.cpp `downward_failures`, for one printer):
/// the size of the objects with their prime tower, whether they print one by one, the settings of the run, and whether a support is
/// on anywhere.
pub type DownwardFits = Box<dyn Fn(usize, Vec3d, bool, &DynamicPrintConfig, bool) -> bool>;

/// The printers of the check.
pub struct DownwardPrinters {
    pub targets: Vec<DownwardTarget>,
    pub fits: DownwardFits,
    /// result.json notes what makes a project hard to print on another printer.
    pub says_taint: bool,
}

/// The printers of `--downward-settings`, or the ones the project's printer lists, from the settings the project's file states.
pub type LoadDownwardPrinters<'a> = &'a dyn Fn(&DynamicPrintConfig) -> Result<DownwardPrinters>;

/// What result.json says of other printers (cli_result_json.hpp `PlateOutcome::downward_*`, `SettingsMerge::upward_machines`).
#[derive(Default)]
struct CompatibleMachines {
    upward: Vec<String>,
    checked: Option<DownwardRun>,
}

/// cli_run_context.hpp `DownwardRun`
#[derive(Default)]
struct DownwardRun {
    printers: Vec<String>,
    failed: Vec<String>,
    says_taint: bool,
    sequence_plate: bool,
    multi_nozzle_diameters: bool,
    no_tpu285: Vec<String>,
}

static COMPATIBLE_MACHINES: std::sync::Mutex<CompatibleMachines> =
    std::sync::Mutex::new(CompatibleMachines { upward: Vec::new(), checked: None });

fn compatible_machines() -> std::sync::MutexGuard<'static, CompatibleMachines> {
    COMPATIBLE_MACHINES.lock().unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// The printers the process of the merged settings also suits (cli_load_settings.cpp:1570).
pub fn record_upward_machines(machines: Vec<String>) {
    compatible_machines().upward = machines;
}

/// src/cli_result_json.cpp:384-433: the official keys, written only when they have entries. A printer is compatible when every
/// checked plate fits it. `uses_tpu285`: a sliced plate used a TPU285 nozzle.
pub(super) fn state_compatible_machines(j: &mut serde_json::Map<String, serde_json::Value>, uses_tpu285: bool) {
    let machines = compatible_machines();
    let mut failed: BTreeSet<&String> = BTreeSet::new();
    let mut taint = Vec::new();
    if let Some(run) = &machines.checked {
        failed.extend(&run.failed);
        if uses_tpu285 {
            failed.extend(&run.no_tpu285);
        }
        let downward: Vec<&String> = run.printers.iter().filter(|name| !failed.contains(name)).collect();
        if !downward.is_empty() {
            j.insert("downward_compatible_machine".into(), json!(downward));
        }
        if run.says_taint && run.sequence_plate {
            taint.push("PrintSequenceByObject");
        }
        if run.says_taint && run.multi_nozzle_diameters {
            taint.push("MultiNozzleDiameters");
        }
    }
    let upward: Vec<&String> = machines.upward.iter().filter(|name| !failed.contains(name)).collect();
    if !upward.is_empty() {
        j.insert("upward_compatible_machine".into(), json!(upward));
    }
    if uses_tpu285 {
        taint.push("TPU285Filament");
    }
    if !taint.is_empty() {
        j.insert("upward_compatibility_taint".into(), json!(taint));
    }
}

/// The refusal of an input without plates.
pub(super) fn no_plates() -> anyhow::Error {
    PlateRefusal::error("--downward-check checks the plates of a 3MF project; this input has none".to_owned()).into()
}

/// One plate of the project (`DownwardPlate`).
struct DownwardPlate {
    index: usize,
    model: Model,
    is_sequence: bool,
}

/// `load_plate_objects`: a plate's objects, loaded alone from the project, in the plate's own frame of the file's grid.
fn load_plate_objects(input: &Path, project: &ImportedProject, index: usize) -> Result<Model> {
    let plate_id = index as i32 + 1;
    let loaded = super::load_bbs_plate_and_config(input, plate_id).map_err(|_| {
        let sentence = format!("--downward-check could not read plate {plate_id} of {}.", input.display());
        PlateRefusal { text: format!("Error: {sentence}"), code: crate::utils::CLI_DATA_FILE_ERROR, sentence }
    })?;
    Ok(PlateLayout::of_file(project).scoped_whole(&loaded.model, index))
}

/// 199-350 `check_downward_printers`. `plate_id` is the plate the run loaded, 0 for all; `config` holds the settings of the run with
/// that plate's own.
pub(super) fn check_downward_printers(
    input: &Path, project: &ImportedProject, plate_id: i32, config: &DynamicPrintConfig, file: &DynamicPrintConfig, enable_timelapse: bool,
    load: LoadDownwardPrinters<'_>,
) -> Result<()> {
    if compatible_machines().checked.is_some() {
        // Every plate was checked by the run's first call.
        return Ok(());
    }
    if project.plates.is_empty() {
        return Err(no_plates());
    }
    let DownwardPrinters { targets, fits, says_taint } = load(file)?;
    // Every plate of the project, whichever is sliced. A plate in the run's model is read from it, a plate the run did not load
    // from the project.
    let count = project.plates.len();
    let layout = PlateLayout::of(project);
    // A plate's print sequence: its own, or else the project's.
    let plate_sequence = |index: usize| super::project::plate_prints_by_object(&project.plates[index]).unwrap_or_else(|| prints_by_object(config));
    let mut plates = Vec::new();
    for index in 0..count {
        let own = count == 1 || index as i32 == plate_id - 1;
        let model = if own && plate_id > 0 {
            layout.scoped_whole(&project.model, index)
        } else if own || plate_id == 0 {
            layout.scoped(&project.model, &project.plates, index)
        } else {
            load_plate_objects(input, project, index)?
        };
        let is_sequence = if own { prints_by_object(config) } else { plate_sequence(index) };
        plates.push(DownwardPlate { index, model: threemf_model_for_print(&model), is_sequence });
    }
    // A 3MF with support on anywhere (BambuStudio.cpp 2197-2210).
    let on = |config: &DynamicPrintConfig, key: &str| config.option(key).is_some_and(|opt| opt.get_bool().unwrap_or(false));
    let has_support = on(config, "enable_support") || plates.iter().flat_map(|plate| &plate.model.objects).any(|object| on(object.config.get(), "enable_support"));
    let mut run = DownwardRun {
        printers: targets.iter().map(|printer| printer.name.clone()).collect(),
        no_tpu285: targets.iter().filter(|printer| !printer.supports_tpu285).map(|printer| printer.name.clone()).collect(),
        says_taint,
        ..Default::default()
    };
    // Mixed nozzle diameters (BambuStudio.cpp 5218-5258): every diameter the project's filaments select needs a nozzle of its own, so
    // a printer that mounts fewer nozzles than that fails. With no plate using a filament, the whole map counts.
    if crate::engine::engine().front_end_maps_filaments_to_nozzles() && crate::print_config::config_def::multi_nozzle_diameter_mode_enabled(config) {
        let filaments: Vec<Vec<i32>> = plates.iter().map(|plate| super::arrange_plate_extruders_of_plate(&plate.model, config, plate.index)).collect();
        let used = project_nozzle_diameters(config, &filaments);
        run.multi_nozzle_diameters = used.len() > 1;
        if used.len() > 1 {
            for printer in targets.iter().filter(|printer| used.len() > printer.max_nozzle_count) {
                if run.failed.contains(&printer.name) {
                    continue;
                }
                emit_event(&json!({"event": "warning", "tag": "PrinterNozzleCountTooSmall", "printer": printer.name,
                    "max_nozzle_count": printer.max_nozzle_count, "nozzle_diameters": used,
                    "message": format!("{} mounts {} nozzle(s); the project uses {} nozzle diameters", printer.name, printer.max_nozzle_count, used.len())}));
                run.failed.push(printer.name.clone());
            }
        }
    }
    // The stored tower follows the slicing printer; a target of another extruder model gets its own estimate: a multi-head target is
    // one extruder with nozzle-change ramming, any other its own extruder count without it.
    let source_hotend_as_extruder = on(config, "handle_hotend_as_extruder");
    for plate in &plates {
        run.sequence_plate |= plate.is_sequence;
        if targets.is_empty() {
            continue;
        }
        let measured = |target| downward_plate_bbox(&plate.model, config, plate.index, plate.is_sequence, enable_timelapse, target);
        let (bbox, has_wipe_tower) = measured(None);
        for (number, printer) in targets.iter().enumerate() {
            let mut size = bbox.size();
            if has_wipe_tower && printer.handle_hotend_as_extruder != source_hotend_as_extruder {
                let extruders = if printer.handle_hotend_as_extruder { 1 } else { printer.extruder_count.max(1) };
                size = measured(Some((extruders, printer.handle_hotend_as_extruder))).0.size();
            }
            if !fits(number, size, plate.is_sequence, config, has_support) && !run.failed.contains(&printer.name) {
                run.failed.push(printer.name.clone());
            }
        }
    }
    compatible_machines().checked = Some(run);
    Ok(())
}

/// src/cli_nozzle_diameter.cpp:155-167 `project_nozzle_diameters`, with 93-131 `collect_selected_filament_diameters`: the diameters
/// `filament_diameter_map` selects for the filaments of the plates; a list of several does not count.
fn project_nozzle_diameters(config: &DynamicPrintConfig, plates_filaments: &[Vec<i32>]) -> BTreeSet<String> {
    let map = config.option("filament_diameter_map").and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionStrings>());
    let Some(map) = map.map(|map| &map.values) else { return BTreeSet::new() };
    let every: Vec<i32> = (1..=map.len() as i32).collect();
    let used: Vec<i32> = plates_filaments.concat();
    let filaments = if used.is_empty() { &every } else { &used };
    filaments
        .iter()
        .filter_map(|&filament| map.get(usize::try_from(filament).ok()?.checked_sub(1)?))
        .filter(|raw| !raw.is_empty() && !raw.contains(';'))
        .map(|raw| crate::locales_utils::string_to_double_decimal_point(raw).0)
        .filter(|&diameter| diameter > 0.)
        .map(crate::utils::format_diameter_to_str_default)
        .collect()
}
