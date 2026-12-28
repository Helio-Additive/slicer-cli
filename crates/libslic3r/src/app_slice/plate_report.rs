//! cli_plate_report.cpp: the figures of a sliced plate, and what the front end says about them.

use super::engine_events::emit_event;
use super::SliceModePlate;
use crate::extrusion_entity::{role_to_string, ExtrusionRole};
use crate::gcode::g_code_processor::{EMoveType, ETimeMode, PrintEstimatedStatistics};
use crate::print_base::{SlicingNotificationType, StepWarning, WarningLevel};
use crate::support::support_need::SupportNeed;
use serde_json::{json, Value};

/// The figures of `record_plate_statistics` the engines count in different ways.
#[derive(Clone, Debug, Default)]
pub struct PlateTimes {
    pub filament_change_times: i32,
    pub main_predication: f32,
    pub feature_type_times: Vec<(String, f32)>,
}

/// cli_plate_report.cpp:86-96, Bambu Studio: the time of the model is the plate's without the purging.
pub fn plate_times_bambu(stat: &PrintEstimatedStatistics) -> PlateTimes {
    let mode = &stat.modes[ETimeMode::Normal as usize];
    let purging = |role: &ExtrusionRole| matches!(role, ExtrusionRole::WipeTower | ExtrusionRole::Flush);
    let mut main_predication = mode.time - mode.prepare_time;
    for (_, time) in mode.roles_times.iter().filter(|(role, _)| purging(role)) {
        main_predication -= *time;
    }
    PlateTimes {
        filament_change_times: stat.total_flush_filament_changes as i32,
        main_predication,
        feature_type_times: feature_type_times(stat, role_to_string),
    }
}

/// The time of every feature that has one, and of the travels.
pub fn feature_type_times(stat: &PrintEstimatedStatistics, name: fn(ExtrusionRole) -> &'static str) -> Vec<(String, f32)> {
    let mode = &stat.modes[ETimeMode::Normal as usize];
    let travel = mode.moves_times.iter().find(|(kind, _)| *kind == EMoveType::Travel).map(|(_, time)| ("Travel".to_owned(), *time));
    mode.roles_times.iter().map(|(role, time)| (name(*role).to_owned(), *time)).chain(travel).filter(|(_, time)| *time > 0.).collect()
}

/// The warning of PrintObject.cpp `generate_support_material()` about an object that needs supports, as the run keeps it, with
/// the heights cli_plate_report.cpp:217-255 `add_unsupported_heights` finds.
pub(super) fn support_need_warning(need: &SupportNeed) -> Value {
    let message = format!("It seems object {} has {}. Please re-orient the object or enable support generation.", need.object, need.reason);
    let mut warning = json!({"message": message, "level": "non_critical", "tag": "SlicingNeedSupportOn"});
    if let (Some((first, z_from)), Some((last, z_to))) = (need.layers.first(), need.layers.last()) {
        warning["unsupported_regions"] =
            format!("layers {} to {} (z {z_from:.2} to {z_to:.2} mm), {} in all", first + 1, last + 1, need.layers.len()).into();
        warning["first_layer"] = (first + 1).into();
        warning["last_layer"] = (last + 1).into();
        warning["z_from"] = json!(z_from);
        warning["z_to"] = json!(z_to);
    }
    warning
}

/// What the print of the plate has told and the run keeps (cli_plate_print.cpp:586-602, `outcome.warnings`): a plate that
/// fails keeps it too.
static TOLD_OF_PLATE: std::sync::Mutex<Vec<Value>> = std::sync::Mutex::new(Vec::new());

pub(super) fn told_of_plate() -> std::sync::MutexGuard<'static, Vec<Value>> {
    TOLD_OF_PLATE.lock().unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// cli_engine_events.cpp:494-507 `emit_status_warning`, then the record of `add_unsupported_heights`.
pub(super) fn emit_support_need(need: &SupportNeed) {
    let warning = support_need_warning(need);
    super::cli_run_steps::pipe(super::cli_run_steps::PipeSay::Warning(warning["message"].as_str().unwrap_or_default()));
    told_of_plate().push(warning.clone());
    emit_event(&json!({"event": "warning", "tag": warning["tag"], "level": warning["level"], "message": warning["message"],
        "step": need.step, "scope": "object"}));
    if let Some(regions) = warning["unsupported_regions"].as_str() {
        emit_event(&json!({"event": "warning", "tag": "UnsupportedRegions", "object": need.object, "first_layer": warning["first_layer"],
            "last_layer": warning["last_layer"], "z_from": warning["z_from"], "z_to": warning["z_to"], "layers": need.layers.len(),
            "message": format!("{} has regions without support in {regions}.", need.object)}));
    }
}

/// A warning of one of the print's steps, as the run keeps it (cli_plate_print.cpp:586-601).
pub(super) fn step_warning(warning: &StepWarning) -> Value {
    json!({"message": warning.message, "level": warning_level_tag(warning.warning_level), "tag": slicing_notification_tag(warning.message_type)})
}

/// cli_plate_print.cpp:588-589: whether the run keeps a warning of the print's steps. It tells the others only.
pub(super) fn is_kept(warning: &StepWarning) -> bool {
    !warning.message.is_empty() && warning.message_type != SlicingNotificationType::SlicingDefaultNotification
}

/// cli_engine_events.cpp:494-507 `emit_status_warning`
pub(super) fn emit_step_warning(warning: &StepWarning) {
    super::cli_run_steps::pipe(super::cli_run_steps::PipeSay::Warning(&warning.message));
    if is_kept(warning) {
        told_of_plate().push(step_warning(warning));
    }
    emit_event(&json!({"event": "warning", "tag": slicing_notification_tag(warning.message_type), "level": warning_level_tag(warning.warning_level),
        "message": warning.message, "step": warning.step, "scope": if warning.object.is_some() { "object" } else { "print" }}));
}

/// cli_engine_events.cpp:75-77
fn warning_level_tag(level: WarningLevel) -> &'static str {
    if level == WarningLevel::Critical { "critical" } else { "non_critical" }
}

/// cli_engine_events.cpp:52-73
fn slicing_notification_tag(kind: SlicingNotificationType) -> &'static str {
    match kind {
        SlicingNotificationType::SlicingDefaultNotification => "SlicingDefaultNotification",
        SlicingNotificationType::SlicingReplaceInitEmptyLayers => "SlicingReplaceInitEmptyLayers",
        SlicingNotificationType::SlicingNeedSupportOn => "SlicingNeedSupportOn",
        SlicingNotificationType::SlicingEmptyGcodeLayers => "SlicingEmptyGcodeLayers",
        SlicingNotificationType::SlicingGcodeOverlap => "SlicingGcodeOverlap",
        SlicingNotificationType::SlicingSupportIncomplete => "SlicingSupportIncomplete",
        SlicingNotificationType::SlicingSupportIncompleteOnBuildPlate => "SlicingSupportIncompleteOnBuildPlate",
        SlicingNotificationType::SlicingInfillHighAccelNoise => "SlicingUnknown",
        SlicingNotificationType::SlicingExclusionVolumeToolpath => "SlicingExclusionVolumeToolpath",
        SlicingNotificationType::SlicingPreciseSeamWarning => "SlicingPreciseSeamWarning",
    }
}

/// cli_plate_report.cpp:545-563: the first critical warning the engine's own command line stops at; not with `--no-check`.
pub(super) fn critical_warning(print: &crate::print::Print) -> Option<StepWarning> {
    use SlicingNotificationType::{SlicingEmptyGcodeLayers, SlicingGcodeOverlap};
    let stops = |warning: &StepWarning| {
        warning.warning_level == WarningLevel::Critical && matches!(warning.message_type, SlicingEmptyGcodeLayers | SlicingGcodeOverlap)
    };
    (!print.no_check && says_step_warnings()).then(|| print.step_warnings.all().into_iter().find(stops)).flatten()
}

/// cli_plate_report.cpp:252-283 `note_support_coverage_not_checked`, after `Print::process()`: OrcaSlicer and Snapmaker Orca do
/// not check whether their tree supports reach the overhangs, and the plate has some.
///
/// Gate SUPPORT_COVERAGE_NOT_CHECKED (faithful). `=0`: nothing is said.
pub(super) fn note_support_coverage_not_checked(print: &mut crate::print::Print, plate_id: i32) {
    use crate::print_config::SupportType;
    let engine = crate::engine::engine();
    // --no-check turns Bambu Studio's check off too.
    if engine.tree_support_coverage_is_checked() || print.no_check || !crate::faithful_gate("SUPPORT_COVERAGE_NOT_CHECKED") {
        return;
    }
    let model = print.model_of_objects();
    let mut names: Vec<String> = Vec::new();
    for object in print.objects() {
        if !object.config.enable_support
            || !matches!(object.config.support_type, SupportType::Tree | SupportType::Hybrid)
            || object.layers().iter().all(|layer| layer.loverhangs.is_empty())
        {
            continue;
        }
        let name = model.and_then(|model| model.objects.get(object.model_object_id)).map(|object| object.name.as_str()).unwrap_or_default();
        let name = format!("'{name}'");
        if !names.contains(&name) {
            names.push(name);
        }
    }
    if names.is_empty() {
        return;
    }
    let message = format!(
        "The {} engine does not check whether tree supports reach every overhang, and this plate has overhangs to support ({}): no warning here does not mean that all of them are supported.",
        engine.front_end_names().app,
        names.join(", ")
    );
    emit_event(&json!({"event": "warning", "tag": "SupportCoverageNotChecked", "plate_id": plate_id, "message": message}));
    let before = print.support_needs.len() + print.step_warnings.all().iter().filter(|warning| says_step_warnings() && is_kept(warning)).count();
    print.support_coverage_note = Some((before, message));
}

/// cli_plate_report.cpp:595-607, in `post_slice_checks`: Snapmaker Orca checks no toolpath against the bed, so a tower larger than
/// the bed is told here. It is no refusal: the engine's own command line slices it.
pub(super) fn warn_oversized_tower(print: &crate::print::Print, plate: &mut SliceModePlate, plate_id: i32) {
    if !print.tower_misfit.told_after_slice {
        return;
    }
    let message = &print.tower_misfit.sentence;
    emit_event(&json!({"event": "warning", "tag": "PrimeTowerDoesNotFit", "plate_id": plate_id, "message": message}));
    plate.warnings.push(json!({"message": message, "level": "warning", "tag": "PrimeTowerDoesNotFit"}));
}

/// Gate SLICING_STEP_WARNINGS (faithful): the warnings of the print's steps are told and kept. `=0`: they are dropped.
pub(super) fn says_step_warnings() -> bool {
    crate::faithful_gate("SLICING_STEP_WARNINGS")
}

/// cli_plate_report.cpp:291-329 `warn_purge_waste`: changing filaments takes 30% or more of the filament or of the time.
pub(super) fn warn_purge_waste(plate: &mut SliceModePlate) {
    if plate.filament_change_times <= 0 {
        return; // one filament: nothing is purged
    }
    let grams_of = |key: &str| plate.filaments.iter().map(|filament| filament[key].as_f64().unwrap_or(0.)).fold(0., |sum, grams| sum + grams);
    let (total_g, main_g) = (grams_of("total_used_g"), grams_of("main_used_g"));
    let waste_g = (total_g - main_g).max(0.);
    let purging = plate.feature_type_times.iter().filter(|(feature, _)| feature == "Flush" || feature == "Prime tower");
    let flush_s = purging.fold(0., |sum, (_, seconds)| sum + f64::from(*seconds));
    let waste_share = if total_g > 0. { waste_g / total_g } else { 0. };
    let time_share = if plate.total_predication > 0. { flush_s / f64::from(plate.total_predication) } else { 0. };
    if waste_share < 0.3 && time_share < 0.3 {
        return;
    }
    let percent = |share: f64| (share * 100. + 0.5) as i32;
    let changes = plate.filament_change_times;
    let message = format!(
        "Purging takes {waste_g:.1} g of the {total_g:.1} g of filament ({}%) and {}% of the print time, in {changes} filament changes. Fewer colours on this plate, or a printer with a nozzle for each filament, reduce it.",
        percent(waste_share),
        percent(time_share)
    );
    let mut record = json!({"tag": "ExcessivePurgeWaste", "waste_g": waste_g, "waste_share": waste_share, "flush_time_s": flush_s,
        "flush_time_share": time_share, "filament_changes": changes, "message": message});
    let mut event = record.clone();
    event["event"] = Value::from("warning");
    emit_event(&event);
    if plate.warning_message.is_empty() {
        plate.warning_message = message; // the engine's own last warning stays
    }
    record["level"] = Value::from("warning");
    plate.warnings.push(record);
}
