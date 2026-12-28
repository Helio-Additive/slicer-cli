//! src/cli_run_steps.cpp: the switches a run sets for each of its plates, and the checks they ask for.

use super::{PostSliceRefusal, ProjectRefusal, SliceModePlate};
use crate::config::{ConfigOptionResolver, ConfigOptionStrings};
use crate::model::{Model, ModelInstanceEPrintVolumeState};
use crate::print_config::config_def::DynamicPrintConfig;
use crate::utils::{CLI_INVALID_PARAMS, CLI_POSTPROCESS_NOT_SUPPORTED, CLI_SLICING_ERROR, CLI_SLICING_TIME_EXCEEDS_LIMIT, CLI_TRIANGLE_COUNT_EXCEEDS_LIMIT};
use std::sync::OnceLock;

/// src/cli_run_steps.hpp:79-87 `struct PlateLoopSwitches`, those of its switches that are here.
#[derive(Clone, Copy, Debug, Default)]
pub struct PlateLoopSwitches {
    /// `--mtcpp`: the triangles a plate may have, 0 without a limit.
    pub max_triangle_count: i32,
    /// `--mstpp` in milliseconds, 0 without a limit: Bambu Studio's flag is in seconds, the Orca engines' command lines compare
    /// the milliseconds with the value as given.
    pub max_slicing_time_ms: i64,
    /// `--strict`
    pub strict: bool,
    /// `--normative-check` when it is given; it is on for a run with `--slice`.
    pub normative_check: Option<bool>,
    /// `--progress`: the call without `--slice` tells its progress too.
    pub progress: bool,
}

static SWITCHES: OnceLock<PlateLoopSwitches> = OnceLock::new();

/// Sets the switches of this process's run, once, before it slices.
pub fn set_plate_loop_switches(switches: PlateLoopSwitches) {
    let _ = SWITCHES.set(switches);
}

/// `plate_loop_switches(o)`; everything off for a caller that has set none.
pub(super) fn switches() -> PlateLoopSwitches {
    SWITCHES.get().copied().unwrap_or_default()
}

/// Lines 496-520 `normative_check`, where src/cli_load_project_archive.cpp:177-190 asks for it: a project of a Bambu-made app
/// that names scripts to run on its G-code.
pub(super) fn normative_check(file_config: &DynamicPrintConfig, slice_mode: bool) -> Result<(), ProjectRefusal> {
    let given = switches().normative_check;
    if !given.unwrap_or(slice_mode) {
        return Ok(());
    }
    let scripts = file_config.option("post_process").and_then(|option| option.as_any().downcast_ref::<ConfigOptionStrings>());
    if scripts.is_none_or(|scripts| scripts.values.is_empty()) {
        return Ok(());
    }
    let why = "The file names post-processing scripts, which the command line does not run; clear post_process in the file (post_process = []), or \
               turn the check off with --normative-check=0";
    super::emit_event(&serde_json::json!({"event": "config_refused", "tag": "NormativeCheckFailed", "message": why}));
    Err(ProjectRefusal::new(CLI_POSTPROCESS_NOT_SUPPORTED, why))
}

/// Lines 614-653 `check_triangle_limit`: every instance inside the bed counts the triangles of its parts.
pub(super) fn check_triangle_limit(model: &Model, plate_id: i32) -> Result<(), PostSliceRefusal> {
    let limit = switches().max_triangle_count;
    if limit == 0 {
        return Ok(());
    }
    let of_object = |object: &crate::model::ModelObject| -> usize {
        object.volumes.iter().filter(|volume| volume.is_model_part()).map(|volume| volume.mesh().facets_count()).sum()
    };
    let inside = |object: &crate::model::ModelObject| {
        object.instances.iter().filter(|instance| instance.print_volume_state == ModelInstanceEPrintVolumeState::ModelInstancePvsInside).count()
    };
    let count: usize = model.objects.iter().map(|object| of_object(object) * inside(object)).sum();
    if count as i64 <= i64::from(limit) {
        return Ok(());
    }
    Err(PostSliceRefusal::new(
        CLI_TRIANGLE_COUNT_EXCEEDS_LIMIT,
        format!(
            "Plate {plate_id} has {count} triangles, more than the mtcpp limit of {limit}. Raise mtcpp (--mtcpp) to {count} or more, reduce the \
             triangles (--simplify, or --simplify-triangles for a chosen count), or split the plate."
        ),
    ))
}

/// src/cli_plate_print.cpp:616-623 `configure_plate_checks`: `--no-check` skips the check behind the only warning `--strict`
/// acts on.
pub(super) fn check_strict(no_check: Option<bool>) -> Result<(), PostSliceRefusal> {
    if switches().strict && no_check == Some(true) {
        return Err(PostSliceRefusal::new(CLI_INVALID_PARAMS, "--strict cannot be combined with --no-check".into()));
    }
    Ok(())
}

/// src/cli_plate_report.cpp:574-587 and src/cli_plate_print.cpp:1340-1351: with `--strict` the first warning that is not
/// critical ends the plate, after a critical one before it that ends it anyway.
pub(super) fn strict_refusal(no_check: bool) -> Option<PostSliceRefusal> {
    if !switches().strict {
        return None;
    }
    let told = super::plate_report::told_of_plate();
    let stops = |warning: &&serde_json::Value| {
        warning["level"] == "non_critical"
            || warning["level"] == "critical" && !no_check && matches!(warning["tag"].as_str(), Some("SlicingEmptyGcodeLayers" | "SlicingGcodeOverlap"))
    };
    let warning = told.iter().find(stops)?;
    Some(PostSliceRefusal::new(CLI_SLICING_ERROR, super::cli_failure_reason::engine_reason(warning["message"].as_str().unwrap_or_default())))
}

/// src/cli_plate_print.cpp:1293-1316: `--mstpp`, a plate that took longer ends the run and is listed with its note.
pub(super) fn slicing_time_refusal(plate: &mut SliceModePlate, plate_id: i32, sliced_time_ms: i64) -> Option<PostSliceRefusal> {
    let limit = switches().max_slicing_time_ms;
    if limit == 0 || sliced_time_ms <= limit {
        return None;
    }
    plate.sliced_time_ms = sliced_time_ms;
    plate.warning_message = format!("plate {plate_id}'s slice time {sliced_time_ms} exceeds the limit {limit}, return error.");
    Some(PostSliceRefusal::new(CLI_SLICING_TIME_EXCEEDS_LIMIT, String::new()))
}
