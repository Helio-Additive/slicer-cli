//! src/cli_run_steps.cpp: the switches a run sets for each of its plates, and the checks they ask for.

use super::plate_checks::PlateRefusal;
use super::{PostSliceRefusal, ProjectRefusal, SliceModePlate};
use crate::config::{ConfigOptionResolver, ConfigOptionStrings};
use crate::model::{Model, ModelInstanceEPrintVolumeState};
use crate::print_config::config_def::DynamicPrintConfig;
use crate::utils::{CLI_POSTPROCESS_NOT_SUPPORTED, CLI_SLICING_ERROR, CLI_SLICING_TIME_EXCEEDS_LIMIT, CLI_TRIANGLE_COUNT_EXCEEDS_LIMIT};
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
pub fn normative_check(file_config: &DynamicPrintConfig, slice_mode: bool) -> Result<(), ProjectRefusal> {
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
pub(super) fn check_triangle_limit(model: &Model, plate_id: i32) -> Result<(), PlateRefusal> {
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
    let sentence = format!(
        "Plate {plate_id} has {count} triangles, more than the mtcpp limit of {limit}. Raise mtcpp (--mtcpp) to {count} or more, reduce the \
         triangles (--simplify, or --simplify-triangles for a chosen count), or split the plate."
    );
    Err(PlateRefusal { code: CLI_TRIANGLE_COUNT_EXCEEDS_LIMIT, ..PlateRefusal::error(sentence) })
}

/// src/cli_plate_print.cpp:616-623 `configure_plate_checks`: `--no-check` skips the check behind the only warning `--strict`
/// acts on.
pub(super) fn check_strict(no_check: Option<bool>) -> Result<(), PlateRefusal> {
    if switches().strict && no_check == Some(true) {
        return Err(PlateRefusal::error("--strict cannot be combined with --no-check".into()));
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

/// What a run says to its progress pipe (`pipe_update`, `pipe_set_plate_info` of src/cli_pipe.cpp).
#[derive(Clone, Copy, Debug)]
pub enum PipeSay<'a> {
    /// A step of the progress.
    Step(i32, &'a str),
    /// A warning of the slicing.
    Warning(&'a str),
    /// The plate now sliced, from 1 (0 after the plates), and how many the run slices.
    Plate(i32, i32),
}

/// The front end's writer.
type PipeWriter = Box<dyn Fn(PipeSay<'_>) + Send + Sync>;
static PIPE: OnceLock<PipeWriter> = OnceLock::new();

/// Sends what this process's run says to `writer`: `--pipe`.
pub fn set_pipe(writer: PipeWriter) {
    let _ = PIPE.set(writer);
}

/// `pipe_started()`
pub(super) fn is_piped() -> bool {
    PIPE.get().is_some()
}

/// To the pipe, when there is one.
pub fn pipe(say: PipeSay<'_>) {
    if let Some(writer) = PIPE.get() {
        writer(say);
    }
}

/// src/cli_plate_print.cpp:53-65 `pipe_files_loaded`, `pipe_prepare_slicing`: each once for a run, 2 once the files are loaded
/// and 3 before the plates.
pub(super) fn pipe_before_plates(prepared: bool) {
    use std::sync::Once;
    static LOADED: Once = Once::new();
    static PREPARED: Once = Once::new();
    LOADED.call_once(|| pipe(PipeSay::Step(2, "Loading files finished")));
    if prepared {
        PREPARED.call_once(|| pipe(PipeSay::Step(3, "Prepare slicing")));
    }
}

/// src/cli_plate_print.cpp:565-574 `install_plate_progress`: the plate begins.
pub(super) fn pipe_plate(plate_id: i32, count: i32) {
    if is_piped() {
        pipe_before_plates(true);
        pipe(PipeSay::Plate(plate_id.max(1), count.max(1)));
        pipe(PipeSay::Step(4, "Slicing begins"));
    }
}
