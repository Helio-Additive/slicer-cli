//! `slicer_cli-rust`: file in, G-code out, through the Rust engine.
//!
//! The command line is read as the C++ program of the chosen engine reads it
//! (`cli_command_line.rs`): every flag, with its sentences. A flag that nothing
//! carries out yet (`cli_flag_support::NOT_CARRIED_OUT`) is refused by name,
//! before anything loads, with a sentence that names the program to use instead.
//!
//! Return codes are the official ones `slicer_cli` returns
//! (libslic3r `Utils.hpp`, `CLI_*`), as the process exit status; a job
//! `Print::validate()` refuses exits 1, as `slicer_cli` does (main.cpp:11635-11636).

pub(crate) mod printer;

pub use crate::cli_command_line::SliceRequest;
pub use crate::cli_flag_support::refusal;
use crate::cli_command_line::parse_command_line;
use crate::cli_options::{CliOptions, ModeArgs};
use std::path::Path;

/// `CLI_SUCCESS` (Utils.hpp).
pub const CLI_SUCCESS: i32 = 0;
/// `CLI_INVALID_PARAMS` (Utils.hpp).
pub const CLI_INVALID_PARAMS: i32 = -2;
/// `CLI_FILE_NOTFOUND` (Utils.hpp).
pub const CLI_FILE_NOTFOUND: i32 = -3;
/// `CLI_DATA_FILE_ERROR` (Utils.hpp).
const CLI_DATA_FILE_ERROR: i32 = libslic3r::utils::CLI_DATA_FILE_ERROR;
/// `CLI_ENVIRONMENT_ERROR` (Utils.hpp).
pub const CLI_ENVIRONMENT_ERROR: i32 = -1;
/// `CLI_SLICING_ERROR` (Utils.hpp).
pub const CLI_SLICING_ERROR: i32 = -100;

/// The exit status a `CLI_*` code becomes, as it does when `slicer_cli`
/// returns the code from `main`.
pub fn exit_status(code: i32) -> u8 {
    code as u8
}

pub(crate) const PROGRAM: &str = "slicer_cli-rust";

fn extension(path: &Path) -> String {
    path.extension()
        .map(|e| e.to_string_lossy().to_ascii_lowercase())
        .unwrap_or_default()
}

/// The sentence and code an engine error becomes. A hard validation error is refused as slicer_cli
/// refuses it (main.cpp:11539-11636): its sentence with the tip, and the CLI_* code of its type
/// (app_slice.rs `ValidationRefusal`); anything else is a slicing error.
fn engine_failure<E>(e: E) -> (String, i32)
where
    E: AsRef<dyn std::error::Error + Send + Sync + 'static> + std::fmt::Display,
{
    let mut source: Option<&(dyn std::error::Error + 'static)> = Some(e.as_ref());
    while let Some(err) = source {
        if let Some(refusal) = err.downcast_ref::<libslic3r::app_slice::ValidationRefusal>() {
            // main.cpp:11536 emit_validation_event, on stdout, then the sentence on stderr and exit 1.
            use std::io::Write;
            let mut out = std::io::stdout();
            let _ = out.write_all(refusal.event_record().as_bytes());
            let _ = out.flush();
            return (refusal.stderr_text(), refusal.exit_code());
        }
        if let Some(refusal) = err.downcast_ref::<libslic3r::app_slice::plate_checks::PlateRefusal>() {
            return (refusal.text.clone(), 1);
        }
        if let Some(refusal) = err.downcast_ref::<libslic3r::app_slice::NozzleVariantRefusal>() {
            let event = serde_json::json!({"event": "config_refused", "tag": "NozzleFlagNotAPrinterVariant",
                "message": refusal.message, "nozzle": refusal.given, "printer_variant": refusal.printer_variant,
                "printer_preset": refusal.printer_preset});
            println!("\n[[SLICER_EVENT]] {event}");
            return (format!("Error: {}", refusal.message), 1);
        }
        if let Some(libslic3r::Error::ProcessRuntime(e)) = err.downcast_ref::<libslic3r::Error>() {
            // main.cpp 12324-12330: the slicing_error event of phase process on stdout, then
            // the sentence and the hint on stderr, exit 1.
            let event = serde_json::json!({"event": "slicing_error", "kind": "RuntimeError",
                "message": e.message, "phase": "process"});
            println!("\n[[SLICER_EVENT]] {event}");
            return (
                format!(
                    "Slicing RuntimeError: {}\n\nThis may indicate missing or incomplete configuration.\n\
                     Try using BambuStudio config files with --machine, --filament, --process",
                    e.message
                ),
                1,
            );
        }
        if let Some(libslic3r::Error::Process(e)) = err.downcast_ref::<libslic3r::Error>() {
            // src/cli_plate_print.cpp 1614-1621: any other exception of the phase.
            let event = serde_json::json!({"event": "slicing_error", "kind": e.kind, "message": e.message, "phase": "process"});
            println!("\n[[SLICER_EVENT]] {event}");
            if e.kind == libslic3r::app_slice::ExportSlicingError::SLICING_ERRORS {
                return (e.message.clone(), 1);
            }
            return (
                format!(
                    "Slicing error ({}): {}\n\nThis may indicate missing or incomplete configuration.\n\
                     Try using BambuStudio config files with --machine, --filament, --process",
                    e.kind, e.message
                ),
                1,
            );
        }
        if let Some(refusal) = err.downcast_ref::<libslic3r::app_slice::GcodePathConflictRefusal>() {
            // main.cpp 12183-12185: the plate_error event on stdout, the sentence and the conflict on stderr, -101.
            use std::io::Write;
            let mut out = std::io::stdout();
            let _ = out.write_all(refusal.event_record().as_bytes());
            let _ = out.flush();
            return (format!("Error: {}", refusal.error_string()), libslic3r::utils::CLI_GCODE_PATH_CONFLICTS);
        }
        if let Some(refusal) = err.downcast_ref::<libslic3r::app_slice::ArrangeRefusal>() {
            // R1054 CLI_ARRANGE_FAILED_REFUSAL: main.cpp 4758 the plate_error event on stdout, 11342 and 13410 the
            // outcome's string on stderr (twice), CLI_OBJECT_ARRANGE_FAILED's exit status.
            use std::io::Write;
            let mut out = std::io::stdout();
            let _ = out.write_all(refusal.event_record().as_bytes());
            let _ = out.flush();
            let sentence = refusal.error_string();
            return (format!("Error: {sentence}\nError: {sentence}"), refusal.code());
        }
        if let Some(refusal) = err.downcast_ref::<libslic3r::app_slice::ModelLoadRefusal>() {
            // cli_load_slice_inputs.cpp 99-114: the load_error event and the sentence on stderr, exit 1.
            if let Some(record) = refusal.event_record() {
                println!("\n[[SLICER_EVENT]] {record}");
            }
            return (refusal.to_string(), 1);
        }
        if let Some(refusal) = err.downcast_ref::<libslic3r::app_slice::PostSliceRefusal>() {
            // main.cpp 11080 / 11290: "Error: " and the outcome's string on stderr, the code's exit status.
            return (format!("Error: {}", refusal.error_string()), refusal.code);
        }
        if let Some(e) = err.downcast_ref::<libslic3r::app_slice::ExportSlicingError>() {
            // main.cpp 12304-12309: the slicing_error event of phase export_gcode on stdout, then the sentence and
            // the hint on stderr, exit 1.
            let event = serde_json::json!({"event": "slicing_error", "kind": e.kind, "message": e.message,
                "phase": "export_gcode"});
            println!("\n[[SLICER_EVENT]] {event}");
            if e.kind == "SlicingErrors" {
                return (format!("\n{}", e.message), 1);
            }
            return (
                format!(
                    "\n\u{274c} G-code export failed ({}): {}\n\nSlicing succeeded, but export needs additional configuration.",
                    e.kind, e.message
                ),
                1,
            );
        }
        if let Some(refusal) = err.downcast_ref::<libslic3r::app_slice::PlateNozzleDiameterRefusal>() {
            // main.cpp 11960-11967: the config_refused event on stdout, the sentence on stderr, exit 1.
            use std::io::Write;
            let mut out = std::io::stdout();
            let _ = out.write_all(refusal.event_record().as_bytes());
            let _ = out.flush();
            return (refusal.stderr_text(), 1);
        }
        if let Some(refusal) = err.downcast_ref::<libslic3r::app_slice::run_steps::RunStepRefusal>() {
            // src/cli_slice_plate.cpp: "Error: " and the step's sentence on stderr, exit 1.
            return (refusal.to_string(), 1);
        }
        if let Some(refusal) = err.downcast_ref::<libslic3r::app_slice::ProjectRefusal>() {
            // src/cli_load_project_archive.cpp 1287-1289, 1322-1324: the sentence on stderr, exit 1.
            return (format!("Error: {refusal}"), 1);
        }
        if let Some(refusal) = err.downcast_ref::<libslic3r::app_slice::ConfigRefusal>() {
            // main.cpp:9583-9590: the config_refused event on stdout, the sentence on stderr, exit 1.
            use std::io::Write;
            let mut out = std::io::stdout();
            let _ = out.write_all(refusal.event_record().as_bytes());
            let _ = out.flush();
            return (refusal.stderr_text(), refusal.exit_code());
        }
        source = err.source();
    }
    (format!("The Rust engine could not slice: {e:#}"), CLI_SLICING_ERROR)
}

/// src/cli_slice_run.cpp:344-374: what a plate the slice mode stopped at is reported with.
struct StoppedPlate {
    code: i32,
    error_string: String,
    error_reason: String,
    /// What stderr says: the step's own words, and the outcome's string once.
    sentence: String,
}

/// An error without an outcome of its own has the code's sentence alone. `of_run`: what the load and the steps found that explains a
/// failure, which stands behind the engine's reason (cli_failure_reason.cpp:43-51 `add_engine_reason`).
fn stopped_plate(error: libslic3r::app_slice::cli_failure_reason::SliceError, of_run: String) -> StoppedPlate {
    let outcome = libslic3r::app_slice::cli_failure_reason::failure_outcome(&error);
    let (said, status) = engine_failure(error);
    let Some(mut outcome) = outcome else {
        return StoppedPlate { code: status, error_string: libslic3r::app_slice::cli_error_sentence(status).to_owned(), error_reason: of_run, sentence: said };
    };
    if outcome.error_reason.is_empty() {
        outcome.error_reason = of_run;
    } else if !of_run.is_empty() {
        // An exception of the engine ends the plate with all the reasons (src/cli_slice_run.cpp:285-286).
        outcome.error_string = format!("{} {of_run}", outcome.error_string);
        outcome.error_reason = format!("{} {of_run}", outcome.error_reason);
    }
    let of_outcome = format!("Error: {}", outcome.error_string);
    // A refusal whose own words are the outcome's is said once, with what changes it.
    let once = said.is_empty() || (!outcome.said && of_outcome.starts_with(&said));
    // A plate that could not be arranged has said it for the run too.
    let twice = said == format!("{of_outcome}\n{of_outcome}");
    let sentence = if once {
        of_outcome
    } else if twice {
        said
    } else {
        format!("{said}\n{of_outcome}")
    };
    StoppedPlate { code: outcome.code, error_string: outcome.error_string, error_reason: outcome.error_reason, sentence }
}

/// main.cpp 597–608 and diagnostic_output.hpp 14–18.
fn legacy_alias_record(keys: &[&str], count: usize) -> String {
    use libslic3r::app_slice::{BOUND_EXTRUDER_TOKEN as to, LEGACY_FILAMENT_TOKEN as from};
    let message = format!(
        "Aliased unbound placeholder '{from}' -> '{to}' in {} custom-gcode key(s); {count} occurrence(s) rewritten",
        keys.len()
    );
    let event = serde_json::json!({
        "event": "config_normalized", "tag": "LegacyGcodeTokenAliased",
        "message": message, "from": from, "to": to, "keys": keys, "count": count,
    });
    format!("\n[[SLICER_EVENT]] {event}\n")
}

fn report_legacy_alias(keys: &[&str], count: usize) {
    libslic3r::app_slice::engine_events::write_record(&legacy_alias_record(keys, count));
}

/// R1034: main.cpp 12836 `outdir`: `--outputdir`, else the current directory.
fn slice_mode_outdir(request: &SliceRequest) -> std::path::PathBuf {
    request.outputdir.clone().unwrap_or_else(|| std::path::PathBuf::from("."))
}

/// R1034: what the slice mode checks before it slices model files (main.cpp 13066-13195, one plate): the output
/// folder is made, every model file is there, and `--slice` names no plate past the one plate model files make.
/// A refusal writes result.json, as the official run does.
fn slice_mode_checks(request: &SliceRequest) -> Result<(), (String, i32)> {
    use libslic3r::app_slice::{cli_error_sentence, write_result_json};
    let outdir = slice_mode_outdir(request);
    let slice_plate = request.slice_plate.unwrap_or(0);
    // 13066-13070
    if let Err(e) = std::fs::create_dir_all(&outdir) {
        return Err((format!("Error: cannot create --outputdir {}: {e}", outdir.display()), CLI_ENVIRONMENT_ERROR));
    }
    // 13113-13120 (cli_slice_run.cpp 72-79): the first model file is missing. The loader says it of a later one.
    if !request.input.exists() {
        let _ = write_result_json(&outdir, CLI_FILE_NOTFOUND, slice_plate, cli_error_sentence(CLI_FILE_NOTFOUND), &[], 0, 0);
        let shown = request.input.display().to_string();
        let event = serde_json::json!({"event": "input_error", "message": format!("No such file: {shown}"),
            "path": shown, "tag": "InputNotFound"});
        println!("\n[[SLICER_EVENT]] {event}");
        return Err((format!("No such file: {shown}"), CLI_FILE_NOTFOUND));
    }
    // 13178-13195: model files make one plate. src/cli_slice_run.cpp:407-426: a project has the plates its
    // settings declare; a 3MF with geometry only, or one that declares none, is one plate.
    let plate_count = slice_mode_plate_count(request);
    if slice_plate > plate_count {
        let detail = format!("--slice {slice_plate} but the file has only {plate_count} plate(s)");
        let _ = write_result_json(&outdir, CLI_INVALID_PARAMS, slice_plate,
            &format!("{} {detail}.", cli_error_sentence(CLI_INVALID_PARAMS)), &[], 0, 0);
        let event = serde_json::json!({"event": "input_error", "message": detail, "plate_count": plate_count,
            "requested_plate": slice_plate, "tag": "PlateOutOfRange"});
        // The sentence first (std::cerr), then the event (stdout).
        eprintln!("Error: {detail}");
        println!("\n[[SLICER_EVENT]] {event}");
        return Err((String::new(), CLI_INVALID_PARAMS));
    }
    Ok(())
}

/// src/cli_slice_run.cpp:407-426: the plates `--slice` counts. Model files are one plate; a project 3MF has the
/// plates of its `Metadata/model_settings.config` (`count_3mf_plates`), one when it declares none.
fn slice_mode_plate_count(request: &SliceRequest) -> i32 {
    use libslic3r::app_slice::{classify_3mf, count_3mf_plates, ThreeMfKind};
    if classify_3mf(&request.input) != ThreeMfKind::Project {
        return 1;
    }
    match count_3mf_plates(&request.input) {
        declared if declared > 0 => declared,
        _ => 1,
    }
}

/// src/cli_slice_run.cpp 28-53, in `load_slice_mode_inputs`: the list and every part it names, built before the first plate. A
/// refusal names no plate.
fn load_assemble_list(request: &SliceRequest) -> Result<crate::cli_assemble::AssembleList, (String, i32)> {
    use libslic3r::app_slice::{cli_error_sentence, write_result_json};
    let file = &request.part_c.load_assemble_list;
    crate::cli_assemble::load_assemble_list(file).map_err(|refusal| {
        let _ = write_result_json(&slice_mode_outdir(request), refusal.code, 0, &format!("{} {}", cli_error_sentence(refusal.code), refusal.message), &[], 0, 0);
        eprintln!("Error: {}", refusal.message);
        libslic3r::app_slice::emit_event(&serde_json::json!({"event": "input_error", "tag": "AssembleListRefused", "path": file, "message": refusal.message}));
        (String::new(), refusal.code)
    })
}

/// How a run of the slice mode over plates ended: a failed plate goes into result.json.
fn slice_mode_result(
    result: Result<i32, libslic3r::app_slice::SliceModeFailure>, outdir: &Path, slice_plate: i32, reason_of_run: &dyn Fn() -> String,
) -> Result<(), (String, i32)> {
    let failure = match result {
        Ok(0) => return Ok(()),
        // The run has said why (src/cli_slice_run.cpp:356-383).
        Ok(code) => return Err((String::new(), code)),
        Err(failure) if failure.error.is::<libslic3r::app_slice::run_exports::RunStopped>() => {
            return Err((String::new(), run_stopped_code(&failure.error, outdir, &failure.failed)));
        }
        Err(failure) => failure,
    };
    // src/cli_slice_run.cpp:344-374: the failed plate's number, code and sentence, the plates sliced before it, and the
    // sentence once more on stderr.
    let stopped = stopped_plate(failure.error, reason_of_run());
    let mut of_plate = failure.failed;
    if of_plate.progress_behind {
        libslic3r::app_slice::emit_prepare_progress();
    }
    of_plate.error_reason = stopped.error_reason;
    if failure.plate_id == 0 {
        // src/cli_slice_run.cpp:186-193: the plates were not known yet, and none is listed.
        let _ = libslic3r::app_slice::write_result_json(outdir, stopped.code, slice_plate, &stopped.error_string, &[], failure.prepare_time_ms, 0);
        return Err((stopped.sentence, stopped.code));
    }
    let _ = libslic3r::app_slice::write_result_json_of_run(
        outdir, stopped.code, failure.plate_id, &stopped.error_string, &of_plate, &failure.sliced, failure.prepare_time_ms, 0,
    );
    Err((stopped.sentence, stopped.code))
}

/// part B: cli_startup.cpp 53-62 `refuse_run`: a refusal before anything loads. With `--slice` it leaves result.json and the
/// code, without it exit 1.
fn refuse_run(request: &SliceRequest, (sentence, code): (String, i32)) -> (String, i32) {
    eprintln!("Error: {sentence}");
    let Some(slice_plate) = request.slice_plate else { return (String::new(), 1) };
    use libslic3r::app_slice::{cli_error_sentence, write_result_json};
    let outdir = slice_mode_outdir(request);
    let _ = std::fs::create_dir_all(&outdir);
    let _ = write_result_json(&outdir, code, slice_plate, &format!("{} {sentence}", cli_error_sentence(code)), &[], 0, 0);
    (String::new(), code)
}

/// cli_load_slice_inputs.cpp 96-130 and cli_load_project_archive.cpp 168-176: a model file the engine's program does not load,
/// or a 3MF that is no archive.
fn unloadable_input(request: &SliceRequest) -> Result<(), (String, i32)> {
    use crate::cli_file_info::{loadable_model_kinds, model_file_kind};
    use libslic3r::app_slice::{classify_3mf, cli_error_sentence, emit_event, write_result_json, ThreeMfKind};
    use libslic3r::utils::CLI_DATA_FILE_ERROR;
    let kinds = loadable_model_kinds().join(", ");
    let kind = |file: &Path| model_file_kind(&file.to_string_lossy());
    let first = request.input.display().to_string();
    let (event, sentence, detail) = if kind(&request.input).is_none() {
        (None, format!("Unsupported file format. This engine loads: {kinds}"), String::new())
    } else if classify_3mf(&request.input) == ThreeMfKind::Unreadable {
        let message = "Failed to load 3MF file";
        (Some(("ThreeMfLoadFailed", message.to_owned())), message.to_owned(), String::new())
    } else if crate::cli_command_line::model_step_flags_enabled() && classify_3mf(&request.input) == ThreeMfKind::Project {
        // The files after a project are read once the project is loaded (cli_load_slice_inputs.cpp 196-215).
        return Ok(());
    } else if let Some(other) = request.more_inputs.iter().find(|file| kind(file).is_none()) {
        let why = format!("{} is not a model file this engine reads (it reads {kinds})", other.display());
        (Some(("ModelLoadFailed", why.clone())), format!("Error: {why}"), why)
    } else {
        return Ok(());
    };
    if request.slice_plate.is_some() {
        emit_event(&serde_json::json!({"event": "progress", "message": "Prepare slicing", "percent": 3, "plate_count": 1, "plate_id": 0, "plate_index": 1,
            "plate_percent": 0, "tag": "SliceProgress"}));
    }
    if let Some((tag, message)) = event {
        emit_event(&serde_json::json!({"event": "load_error", "tag": tag, "path": first, "message": message}));
    }
    let Some(plate) = request.slice_plate else { return Err((sentence, 1)) };
    let error = format!("{} {detail}", cli_error_sentence(CLI_DATA_FILE_ERROR));
    let _ = write_result_json(&slice_mode_outdir(request), CLI_DATA_FILE_ERROR, plate.max(1), error.trim_end(), &[], 0, 0);
    Err((format!("{sentence}\nError: {}", error.trim_end()), CLI_DATA_FILE_ERROR))
}

/// The settings files given one by one, with the kind of each.
pub(crate) fn settings_files(request: &SliceRequest) -> [(&'static str, Option<&Path>); 4] {
    let own = &request.part_b;
    [
        ("bundle", request.config.as_deref()), ("machine", own.machine_config.as_deref()), ("process", own.process_config.as_deref()),
        ("filament", own.filament_config.as_deref()),
    ]
}

/// The slice; `plates` is how many plates it has, for the progress pipe.
fn slice(request: &SliceRequest, prepared: crate::cli_startup::InputPresets, plates: &mut i32) -> Result<(), (String, i32)> {
    use libslic3r::app_slice::{classify_3mf, ThreeMfKind};
    let own = &request.part_b;
    if own.merge.switch_process == Some(true) {
        crate::cli_load_settings::record_process_switch(&Default::default(), false);
    }
    let crate::cli_startup::InputPresets { presets, merge, merges, project_input, _staged } = prepared;
    let given = &request.geometry.extra_config;
    let files = settings_files(request);
    let steps_enabled = crate::cli_command_line::model_step_flags_enabled();
    let assemble = steps_enabled && !request.part_c.load_assemble_list.is_empty();
    let mut assemble_list = None;
    if assemble {
        let outdir = slice_mode_outdir(request);
        std::fs::create_dir_all(&outdir)
            .map_err(|e| (format!("Error: cannot create --outputdir {}: {e}", outdir.display()), CLI_ENVIRONMENT_ERROR))?;
        let list = load_assemble_list(request)?;
        *plates = list.run_plates().len() as i32;
        assemble_list = Some(list);
    } else if request.slice_plate.is_some() {
        slice_mode_checks(request)?;
    }
    if !assemble {
        unloadable_input(request)?;
    }
    // src/cli_slice_plate.cpp:661-683 `classify_plate_inputs`: a 3MF of geometry alone is a model file.
    let geometry_input = extension(&request.input) != "3mf" || steps_enabled && classify_3mf(&request.input) == ThreeMfKind::GeometryOnly;
    let mut inputs = if assemble { Vec::new() } else { vec![request.input.clone()] };
    inputs.extend(request.more_inputs.iter().cloned());
    let load_filament_ids = libslic3r::app_slice::LoadFilamentIds {
        ids: &own.load_filament_ids,
        loaded: own.merge.load_filaments.len() + own.presets.filaments.len(),
    };
    let mut plate_steps = crate::cli_slice_plate::PlateSteps::new(&request.part_c, load_filament_ids, &inputs, request.allow_rotations);
    plate_steps.assemble = assemble_list;
    plate_steps.printer_model_id = presets.as_ref().map(|presets| presets.printer_model_id.clone()).unwrap_or_default();
    plate_steps.actions_only = request.slice_plate.is_none() && !request.part_d.model_actions.is_empty();
    plate_steps.slice_data = (request.part_d.load_slicedata.is_some(), request.part_d.export_slicedata.is_some());
    // A filament remap has its say with no merge too: it refuses (cli_load_slice_inputs.cpp:367-377).
    let settles = merges || !merge.old_to_new_filament_map.is_empty();
    let over_project = settles || files.iter().any(|(_, path)| path.is_some());
    if let Some(parent) = request.output.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent).map_err(|e| {
                (
                    format!("Could not create {}: {e}", parent.display()),
                    CLI_INVALID_PARAMS,
                )
            })?;
        }
    }

    use libslic3r::app_slice::LegacyGcode;
    let legacy_gcode = if !request.normalize_legacy_gcode {
        LegacyGcode::Preserve
    } else if libslic3r::faithful_gate("CLI_LEGACY_GCODE") {
        LegacyGcode::NormalizeAndReport(&report_legacy_alias)
    } else {
        LegacyGcode::Normalize
    };
    // main.cpp 7237-7328. The legacy wall, infill and thermal overrides use std::stoi: a decimal
    // integer prefix is sufficient. Report rejections only when slicing
    // reaches the application step, after the config has been validated.
    let mut values = request.geometry.extra_config.clone();
    let mut rejected = Vec::new();
    let mut fill_density = None;
    let nozzle_rejected = std::cell::Cell::new(false);
    let reject_nozzle = || nozzle_rejected.set(true);
    // main.cpp 9554–9568 applies the file's bundled parent before the
    // physical check. A flat settings file does not require a catalogue.
    let file_inherits = libslic3r::faithful_gate("CLI_FILE_INHERITS");
    let load_parent = |path: &std::path::Path, doc: &serde_json::Value| crate::cli_named_presets::inherited_settings_of_file(path, "bundle", doc, request.verbose);
    let nozzle = request.geometry.overrides.get("nozzle_diameter").map(|raw| libslic3r::app_slice::NozzleOverride {
        given: raw.as_str(), inherited: None, check_variant: &printer::check_nozzle_variant, rejected: &reject_nozzle,
    });
    for (key, raw) in &request.geometry.overrides {
        if key == "nozzle_diameter" {
            // Checked on the resolved printer, after the official flags have landed.
            rejected.push((key, raw));
            continue;
        }
        match libslic3r::preset_bundle::std_stoi(raw) {
            Ok(value) if key == "fill_density" => {
                values.insert("sparse_infill_density".into(), format!("{value}%"));
                fill_density = Some(value);
            }
            Ok(value) if key == "perimeters" => { values.insert("wall_loops".into(), value.to_string()); }
            Ok(value) => {
                let key = if key == "nozzle_temperature" { libslic3r::app_slice::TEMP_FLAG } else { key.as_str() };
                values.insert(key.to_owned(), value.to_string());
            }
            Err(_) => rejected.push((key, raw)),
        }
    }
    let report = || {
        for &(key, value) in &rejected {
            if key == "nozzle_diameter" && !nozzle_rejected.get() { continue; }
            let message = format!("Command-line override for '{key}' was rejected and had no effect");
            let event = serde_json::json!({"event": "override_rejected", "message": message,
                "opt_key": key, "tag": "InvalidOverrideValue", "value": value});
            println!("[[SLICER_EVENT]] {event}");
            eprintln!("Warning: Invalid value for {key}: {value}");
        }
    };
    let overrides = libslic3r::app_slice::SliceOverrides { values: &values, fill_density, report_rejections: &report };
    let overrides = (!values.is_empty() || !rejected.is_empty() || merge.estimate_mode).then_some(&overrides);
    // main.cpp 9806-9821: the plate the printer preset selects, reported as
    // slicer_cli reports it.
    let printer_plate = |model: &str, variant: &str, settings_id: &str| {
        let choice = printer::printer_default_plate(model, variant, settings_id)?;
        let message = format!(
            "The plate type is the printer preset's own: '{}' ({}); give --curr-bed-type to choose another",
            choice.bed, choice.why
        );
        let event = serde_json::json!({"curr_bed_type": choice.bed, "curr_bed_type_reason": choice.why,
            "event": "presets_resolved", "message": message, "printer": choice.printer,
            "tag": "PrinterDefaultPlate"});
        println!("[[SLICER_EVENT]] {event}");
        Some(choice.bed.to_owned())
    };
    // cli_load_project_archive.cpp:662-697: a printer another engine of the package has is refused by that engine's name.
    let printer_not_in_engine = |printer_model: &str| {
        let exe_dir = std::env::current_exe().ok()?.canonicalize().ok()?.parent()?.to_path_buf();
        let fit = crate::cli_printer_catalog::engine_fit_for(&exe_dir, printer_model);
        if !fit.this_catalog_found || fit.this_has {
            return None;
        }
        // A run that names the printer to slice for takes that printer's presets.
        let named = &own.presets.printer;
        if !named.is_empty() {
            libslic3r::app_slice::emit_event(&serde_json::json!({"event": "presets_resolved", "tag": "ProjectPrinterNotInEngine",
                "printer_model": printer_model, "printer": named, "message": format!(
                    "This engine has no {printer_model} printer, the one the project was saved for. The run names '{named}', so the project is \
                     sliced for that printer")}));
            return None;
        }
        let sentence = crate::cli_printer_catalog::engine_mismatch_sentence(&fit, printer_model);
        let fits: Vec<&str> = fit.other_has.then_some(fit.other_binary.as_str()).into_iter().collect();
        libslic3r::app_slice::emit_event(&serde_json::json!({"event": "engine_mismatch", "tag": "PrinterModelNotInEngine",
            "printer_model": printer_model, "engine": fit.this_binary, "fits": fits, "message": sentence}));
        Some(sentence)
    };
    // `--config` alone is the one file the job reads itself.
    let composed = settles || presets.is_some() || files[1..].iter().any(|(_, path)| path.is_some()) || request.config.is_none();
    let merged = std::cell::RefCell::new(crate::cli_load_settings::MergedForExport::default());
    let base_settings = |model: &libslic3r::model::Model| {
        // cli_load_slice_inputs.cpp:1380-1391: the filaments the model uses, which the refusal says to result.json alone.
        let added = presets.as_ref().map(|presets| crate::cli_named_presets::add_filaments_the_model_uses(own, presets, model, &inputs)).transpose();
        let added = added.map_err(|(sentence, code)| {
            libslic3r::app_slice::emit_event(&serde_json::json!({"event": "preset_error", "tag": "NamedPresetRefused", "message": sentence}));
            libslic3r::app_slice::plate_checks::PlateRefusal { text: String::new(), sentence, code }
        })?;
        let presets = added.flatten().or(presets.clone());
        let mut base = crate::cli_named_presets::load_named_and_file_profiles(presets.as_ref(), &files, merges, request.verbose)?;
        if settles {
            let job = crate::cli_load_settings::MergeJob { flags: &merge, given, named_presets: presets.is_some(), files: &files, exported: &merged };
            crate::cli_load_settings::merge_slice_settings(&job, &mut base)?;
        }
        Ok(base)
    };
    let project_settings = |base: &mut libslic3r::app_slice::BaseSettings, file: &libslic3r::app_slice::ProjectFile<'_>, model: &mut libslic3r::model::Model| {
        crate::cli_named_presets::load_profile_files(&files, base, request.verbose)?;
        let job = settles.then_some(crate::cli_load_settings::MergeJob { flags: &merge, given, named_presets: false, files: &files, exported: &merged });
        crate::cli_load_settings::project_settings_steps(job.as_ref(), base, file, model)
    };
    let downward_printers = |file: &_| crate::cli_load_settings::load_downward_printers(&own.downward_settings, file);
    let given_flags = request.geometry.extra_config.keys().chain(request.geometry.overrides.keys()).cloned().collect();
    let plate_count = if assemble { *plates } else { slice_mode_plate_count(request) };
    // cli_snapmaker.hpp:63-65 `switch_trims_filaments`
    let switched_to = Some(own.presets.printer.as_str()).filter(|printer| merge.preset_switch && !printer.is_empty() && !printer.contains("Snapmaker U1"));
    let printer = crate::cli_slice_export::PrinterOfRun {
        preset_model_id: &plate_steps.printer_model_id,
        merged: &merged,
        trims_filaments: crate::engine_choice::current().is_snapmaker() && switched_to.is_some(),
    };
    let exports = crate::cli_slice_export::Exports::of(request, plate_count, given_flags, printer);
    let job = libslic3r::app_slice::CliJobSettings {
        overrides,
        nozzle: nozzle.as_ref(),
        load_parent: (file_inherits || nozzle.is_some()).then_some(&load_parent),
        printer_plate: Some(&printer_plate),
        no_check: request.no_check,
        allow_rotations: request.allow_rotations,
        project_settings_as_saved: request.project_settings_as_saved,
        skip_modified_gcodes: request.part_d.skip_modified_gcodes,
        printer_not_in_engine: Some(&printer_not_in_engine),
        base_settings: composed.then_some(&base_settings),
        project_settings: (project_input && over_project).then_some(&project_settings),
        allows: own.allows(),
        downward_printers: own.downward_check.then_some(&downward_printers),
        replace_filaments: &own.replace_filaments,
        load_filament_ids,
        estimate_mode: merge.estimate_mode,
        every_plate: request.slice_plate == Some(0),
        switched_to,
        exports: Some(&exports),
        run_steps: steps_enabled.then_some(&plate_steps as &dyn libslic3r::app_slice::run_steps::RunSteps),
        slice_plate: request.slice_plate.unwrap_or(0),
        plate_id: request.part_c.plate_id,
    };
    let failed = |e: anyhow::Error| match e.downcast_ref::<libslic3r::app_slice::run_exports::RunStopped>() {
        // The code of a run without `--slice` is 1 whatever stopped it (src/cli_slice_plate.cpp:584-592).
        Some(stopped) => (String::new(), if request.slice_plate.is_none() { stopped.code.signum().abs() } else { stopped.code }),
        // src/cli_plate_print.cpp:1369-1374 says it in result.json alone, which this run does not write.
        None if request.slice_plate.is_none()
            && e.downcast_ref::<libslic3r::app_slice::PostSliceRefusal>().is_some_and(|refusal| refusal.code == libslic3r::utils::CLI_EXPORT_CACHE_DIRECTORY_CREATE_FAILED) =>
        {
            (String::new(), 1)
        }
        None => engine_failure(e),
    };
    let actions_only = plate_steps.actions_only;
    // A run of actions on the model ends with code 0 where they are done.
    let ended = |stopped: (String, i32)| match stopped {
        (sentence, 0) if sentence.is_empty() => Ok(()),
        stopped => Err(stopped),
    };
    let reason_of_run = || libslic3r::app_slice::run_steps::RunSteps::failure_reason(&plate_steps);
    match extension(&request.input).as_str() {
        _ if assemble => {
            let outdir = slice_mode_outdir(request);
            let list = plate_steps.assemble.as_ref().expect("the list was loaded");
            let result = libslic3r::app_slice::slice_mode_assemble_list_for_cli(
                Path::new(&request.part_c.load_assemble_list), &list.model, list.run_plates(), request.config.as_deref(), &outdir, legacy_gcode, job,
                request.verbose,
            );
            slice_mode_result(result, &outdir, 0, &reason_of_run)
        }
        _ if geometry_input && (extension(&request.input) == "stl" || steps_enabled) => {
            if actions_only {
                let mut inputs = vec![request.input.clone()];
                inputs.extend(request.more_inputs.iter().cloned());
                return libslic3r::app_slice::run_model_file_actions(&inputs, request.config.as_deref().unwrap_or(Path::new("")), legacy_gcode, job, request.verbose)
                    .map_err(failed)
                    .or_else(ended);
            }
            // Without a settings file the presets and files of the run, or the engine's defaults, make its settings.
            let config = request.config.as_deref().unwrap_or(Path::new(""));
            if request.slice_plate.is_some() {
                // R1032 (gate CLI_SEVERAL_MODEL_FILES): the model files arranged and sliced together.
                // main.cpp 12836, 13310-13317: the slice mode writes `<--outputdir>/plate_<N>.gcode` (the current
                // directory when --outputdir is not given; `-o` names no output in this mode, 12918-12929) and
                // result.json; `--slice 0` slices every plate, and model files make one.
                let outdir = slice_mode_outdir(request);
                let slice_plate = request.slice_plate.unwrap_or(1);
                let mut of_plate = libslic3r::app_slice::FailedPlate::default();
                match libslic3r::app_slice::slice_mode_files_for_cli(&inputs, config, &outdir, slice_plate, legacy_gcode, job, request.verbose, &mut of_plate) {
                    Ok(0) => Ok(()),
                    // The run has said why (src/cli_slice_run.cpp:356-383).
                    Ok(code) => Err((String::new(), code)),
                    Err(e) if e.is::<libslic3r::app_slice::run_exports::RunStopped>() => Err((String::new(), run_stopped_code(&e, &outdir, &of_plate))),
                    // An exception of the engine sets no code: the run's is the slicing failure's (src/cli_slice_run.cpp:276-286).
                    // The checks after the slice name what they found.
                    Err(e)
                        if e.chain().any(|e| {
                            matches!(e.downcast_ref(), Some(libslic3r::Error::Process(_) | libslic3r::Error::ProcessRuntime(_)))
                                || e.is::<libslic3r::app_slice::PostSliceRefusal>()
                                || e.is::<libslic3r::app_slice::plate_checks::PlateRefusal>()
                                || e.is::<libslic3r::app_slice::run_steps::RunStepRefusal>()
                                || e.is::<libslic3r::app_slice::ValidationRefusal>()
                                || e.is::<libslic3r::app_slice::plate_checks::PlateRefusal>()
                                || e.is::<libslic3r::app_slice::ExportSlicingError>()
                        }) =>
                    {
                        let stopped = stopped_plate(e, reason_of_run());
                        of_plate.error_reason = stopped.error_reason;
                        let listed: Vec<_> = of_plate.over_time.take().map(|plate| *plate).into_iter().collect();
                        let _ = libslic3r::app_slice::write_result_json_of_run(&outdir, stopped.code, 1, &stopped.error_string, &of_plate, &listed, 0, 0);
                        Err((stopped.sentence, stopped.code))
                    }
                    Err(e) => {
                        // main.cpp 13403-13409 writes the outcome's string: a toolpath conflict's carries the conflict
                        // (12183).
                        let conflict = e
                            .downcast_ref::<libslic3r::app_slice::GcodePathConflictRefusal>()
                            .map(|r| r.error_string())
                            .or_else(|| e.downcast_ref::<libslic3r::app_slice::ArrangeRefusal>().map(|r| r.error_string()))
                            .or_else(|| e.downcast_ref::<libslic3r::app_slice::ModelLoadRefusal>().map(|r| r.error_string()));
                        // cli_slice_run.cpp: a file that cannot be loaded ends this mode with its own code, and the
                        // outcome's string follows the sentence.
                        let not_loaded = e
                            .downcast_ref::<libslic3r::app_slice::ModelLoadRefusal>()
                            .map(|r| (format!("{r}\nError: {}", r.error_string()), r.code));
                        // cli_load_slice_inputs.cpp:1355-1363: --replace-filament to a filament the run does not have.
                        let refused = e.downcast_ref::<libslic3r::app_slice::ProjectRefusal>().map(|r| (r.error_string(), r.code));
                        let said = failed(e);
                        let conflict = conflict.or_else(|| refused.as_ref().map(|(error, _)| error.clone()));
                        let refused = refused.map(|(error, code)| (format!("{}\nError: {error}", said.0), code));
                        let (sentence, code) = not_loaded.or(refused).unwrap_or(said);
                        // main.cpp 13403-13409: the failed plate's code and sentence in result.json.
                        // FIDELITY-NOTE: the official sentence alone, without the engine's detail.
                        let error_string = conflict.unwrap_or_else(|| libslic3r::app_slice::cli_error_sentence(code).to_owned());
                        let of_plate = libslic3r::app_slice::FailedPlate { error_reason: reason_of_run(), ..Default::default() };
                        let _ = libslic3r::app_slice::write_result_json_of_run(&outdir, code, 1, &error_string, &of_plate, &[], 0, 0);
                        Err((sentence, code))
                    }
                }
            } else if !request.more_inputs.is_empty() {
                // R1050 CLI_SEVERAL_MODEL_FILES_OUTPUT (cli_command_line.rs admits them): several model files to
                // `-o`, placed as on load, not arranged (main.cpp 11028-11036, 11180).
                libslic3r::app_slice::slice_model_files_to_gcode_for_cli(&inputs, config, &request.output, legacy_gcode, job, request.verbose)
                    .map_err(failed)
            } else {
                libslic3r::app_slice::slice_to_gcode_for_cli(&request.input, config, &request.output, legacy_gcode, job, request.verbose)
                    .map_err(failed)
            }
        }
        "3mf" => {
            // main.cpp 9411-9431: a project 3MF whose presets do not resolve slices from the flat
            // config and says so; another vendor's 3MF names no preset, its settings unread
            // (bbs_3mf.cpp 2261-2271, 2322-2325; app_slice.rs THREEMF_FOREIGN_VENDOR_DEFAULTS).
            if request.config.is_none()
                && libslic3r::faithful_gate("THREEMF_FOREIGN_VENDOR_DEFAULTS")
                && libslic3r::app_slice::threemf_is_foreign_project(&request.input)
            {
                println!("[[SLICER_EVENT]] {}", libslic3r::app_slice::preset_resolution_failed_event());
            }
            if let Some(slice_plate) = request.slice_plate {
                // src/cli_slice_run.cpp `run_slice_mode`: `<--outputdir>/plate_<N>.gcode` for plate N, or for every
                // plate with `--slice 0`, and result.json.
                let outdir = slice_mode_outdir(request);
                let plate_count = slice_mode_plate_count(request);
                let result = libslic3r::app_slice::slice_mode_project_for_cli(
                    &request.input, request.config.as_deref(), &outdir, slice_plate, plate_count, legacy_gcode, job, request.verbose,
                );
                return slice_mode_result(result, &outdir, slice_plate, &reason_of_run);
            }
            libslic3r::app_slice::slice_3mf_to_gcode_for_cli(
            &request.input,
            request.config.as_deref(),
            &request.output,
            legacy_gcode,
            job,
            request.verbose,
        )
        .map_err(failed)
        .or_else(ended)
        }
        other => Err((
            format!(
                "{PROGRAM} reads STL and 3MF files; {} is a .{other} file. Use slicer_cli for it.",
                request.input.display()
            ),
            CLI_INVALID_PARAMS,
        )),
    }
}

/// The code of a run its exports stopped, with what is left to say of it (src/cli_slice_run.cpp:356-383).
fn run_stopped_code(error: &anyhow::Error, outdir: &Path, of_plate: &libslic3r::app_slice::FailedPlate) -> i32 {
    let Some(stopped) = error.downcast_ref::<libslic3r::app_slice::run_exports::RunStopped>() else { return CLI_ENVIRONMENT_ERROR };
    if let Some((plate, error_string)) = &stopped.result {
        let _ = libslic3r::app_slice::write_result_json_of_run(outdir, stopped.code, *plate, error_string, of_plate, &[], 0, 0);
        eprintln!("Error: {error_string}");
    }
    stopped.code
}

/// main.cpp 2951-2961 `configure_engine_resources`, its line: `engine_resources_root` (2918-2940, Bambu
/// build: the parent of `engine_profiles_dir`, 2258-2272) of `engine_executable_dir` (2223-2251: the
/// canonical executable's directory), or `<not found>`; libslic3r is pointed at that root (gate CLI_RESOURCES_DIR,
/// faithful). FIDELITY-NOTE: `engine_profiles_dir`'s fifth candidate, one fixed absolute path, is not looked at
/// (model_arrange.rs `engine_resources_root`).
pub(crate) fn engine_resources_line() -> String {
    let root = std::env::current_exe()
        .ok()
        .and_then(|exe| exe.canonicalize().ok())
        .and_then(|exe| exe.parent().map(std::path::Path::to_path_buf))
        .and_then(|exe_dir| libslic3r::model_arrange::engine_resources_root(&exe_dir));
    match root {
        // boost::filesystem::canonical gives a drive path; std's canonicalize gives Windows'
        // verbatim form (`\\?\C:\...`), whose prefix is dropped here.
        Some(root) => {
            let text = root.display().to_string();
            if cfg!(windows) {
                if let Some(unc) = text.strip_prefix(r"\\?\UNC\") {
                    return format!(r"\\{unc}");
                }
                if let Some(drive) = text.strip_prefix(r"\\?\") {
                    return drive.to_owned();
                }
            }
            text
        }
        None => "<not found>".to_owned(),
    }
}

/// cli_preset_staging.cpp:236-246 `configure_engine_resources`, its other half: libslic3r reads its data files from
/// that root (`Slic3r::set_resources_dir`), so the map of the filament presets that were split by printer
/// (PresetBundle.cpp 5574-5617 `find_filament_preset_map_name`) and the filaments a nozzle does not take
/// (Print.cpp 3188-3227) are there. Gate ENGINE_RESOURCES_DIR; without it both are empty.
fn configure_engine_resources() {
    let root = engine_resources_line();
    if root != "<not found>" && libslic3r::faithful_gate("ENGINE_RESOURCES_DIR") {
        libslic3r::utils::set_resources_dir(&root);
    }
}

/// What a command line asks for.
#[derive(Debug, PartialEq)]
pub enum Request {
    /// The flags.
    Help,
    /// A slice.
    Slice(SliceRequest),
}

/// The command line, or the refusal it ends with: the sentence as stderr has it and the code.
pub fn parse(args: &[String]) -> Result<Request, (String, i32)> {
    let (mut o, mut m) = (CliOptions::default(), ModeArgs::default());
    parse_command_line(PROGRAM, args, &mut o, &mut m).map_err(|refusal| (format!("Error: {}", refusal.message), 1))?;
    if m.help && !o.slice_mode {
        return Ok(Request::Help);
    }
    match unported_refusal(&o) {
        Some(sentence) => Err((sentence, CLI_INVALID_PARAMS)),
        None => Ok(Request::Slice(SliceRequest::of(&o, &m))),
    }
}

/// Every field the words of a command line fill, as text by its name, or the sentence of the refusal: for the tests that compare
/// a run file with the command line that says the same.
pub fn options_state(args: &[String]) -> Result<std::collections::BTreeMap<String, String>, String> {
    use libslic3r::config::{ConfigBase, ConfigOptionResolver};
    let (mut o, mut m) = (CliOptions::default(), ModeArgs::default());
    parse_command_line(PROGRAM, args, &mut o, &mut m).map_err(|refusal| refusal.message)?;
    let mut state = std::collections::BTreeMap::new();
    for (name, config) in [("cli", &*o.cli), ("extra_config", &*o.extra_config)] {
        for key in ConfigBase::keys(config) {
            let value = config.option(&key).and_then(|option| option.serialize().ok());
            state.insert(format!("{name}.{key}"), format!("{value:?}"));
        }
    }
    let texts = [&o.input_file, &o.output_file, &o.machine_config, &o.filament_config, &o.process_config, &o.bundle_config, &o.outputdir, &o.printer_preset, &o.process_preset, &o.export_3mf];
    state.insert("texts".into(), format!("{texts:?}"));
    let switches = [o.verbose, o.normalize_legacy_gcode, o.project_settings_as_saved, o.no_plate_pictures, o.slice_mode, o.slice_given, o.progress, o.allow_newer_file, o.allow_mix_temp, o.allow_substitution, o.preset_switch];
    state.insert("switches".into(), format!("{switches:?}"));
    state.insert("numbers".into(), format!("{:?}", [o.plate_id, o.slice_plate, o.arrange]));
    let lists = (&o.input_files, &o.overrides, &o.actions, &o.transforms, &o.given, &o.filament_presets, &o.user_presets, &o.replace_filaments);
    state.insert("lists".into(), format!("{lists:?}"));
    state.insert("others".into(), format!("{:?} {m:?}", o.simplify));
    Ok(state)
}

/// What the Rust program does not carry out of a command line the C++ program takes: the first flag nothing carries out,
/// then the model files it does not read so far.
fn unported_refusal(o: &CliOptions) -> Option<String> {
    let refused = |name: &String| Some(o.with_places(crate::cli_flag_support::not_carried_out(name)?, &[&name.replace('-', "_")]));
    if let Some(refusal) = o.flags.iter().find_map(refused) {
        return Some(refusal);
    }
    // A file the C++ program does not load either has its own refusal ([`unloadable_input`]).
    if o.input_files.iter().any(|file| crate::cli_file_info::model_file_kind(file).is_none()) {
        return None;
    }
    if crate::cli_command_line::model_step_flags_enabled() {
        return None;
    }
    let of_kind = |kind: &str| o.input_files.iter().filter(|file| extension(Path::new(file)) == kind).count();
    let files = o.input_files.len();
    let only_stl = of_kind("stl") == files;
    if o.slice_mode {
        let project = files == 1 && of_kind("3mf") == 1 && libslic3r::faithful_gate("CLI_PROJECT_PLATES");
        return (!only_stl && !project).then(|| refusal("--slice"));
    }
    (files > 1 && !(only_stl && libslic3r::faithful_gate("CLI_SEVERAL_MODEL_FILES_OUTPUT")))
        .then(|| format!("{PROGRAM} slices one model file per call; more than one was given."))
}

/// Run the program; the return value is the process exit status.
pub fn run(args: &[String]) -> u8 {
    // The engine first: the parse reads its option table.
    let engine = match crate::engine_choice::chosen(args) {
        Ok(engine) => engine,
        Err((sentence, code)) => {
            eprintln!("{sentence}");
            return exit_status(code);
        }
    };
    if let Err(refused) = engine.install() {
        eprintln!("{refused}");
        return 1;
    }
    exit_status(run_with_engine(args, engine).unwrap_or_else(|code| code))
}

/// main.cpp, from the parse to the slice: each step ends the run with a code (`Err`) or lets it go on.
fn run_with_engine(args: &[String], engine: &crate::engine_choice::EngineChoice) -> Result<i32, i32> {
    use crate::cli_startup as startup;
    let unfinished = || engine.unfinished().map_err(|(sentence, code)| {
        eprintln!("{sentence}");
        code
    });
    configure_engine_resources();
    if crate::cli_command_line::gcode_timing_requested(args) {
        if !libslic3r::faithful_gate("CLI_GCODE_TIMING") {
            eprintln!("  Engine resources: {}\n{}", engine_resources_line(), refusal("--gcode-timing"));
            return Err(CLI_INVALID_PARAMS);
        }
        return Ok(crate::cli_gcode_timing::run(args).into());
    }
    // main.cpp 2951-2961 `configure_engine_resources`: the resources this engine reads at slice time.
    let resources = engine_resources_line();
    if resources != "<not found>" && libslic3r::faithful_gate("CLI_RESOURCES_DIR") {
        libslic3r::utils::set_resources_dir(&resources);
    }
    startup::layout_capabilities(args)?;
    let (mut o, m) = startup::parse_startup_options(args)?;
    startup::configure_command_logging(&o);
    let calib_self_geometry = startup::check_calibration_options(&o, &m)?;
    startup::run_information_commands(&o, &m)?;
    // Not in C++: what this program does not carry out yet.
    if let Some(sentence) = unported_refusal(&o) {
        return Err(startup::refuse_unported(&o, &sentence));
    }
    startup::check_assemble_input(&mut o)?;
    if m.layout_plan_mode || !m.layout_json_file.is_empty() {
        unfinished()?;
        return Err(startup::run_layout_commands(&o, &m));
    }
    let request = SliceRequest::of(&o, &m);
    let prepared = startup::prepare_input_presets(&o, &request)?;
    startup::check_slice_input(&o, calib_self_geometry)?;
    startup::set_plate_loop_switches(&o);
    startup::announce();
    if o.given_flag("pipe") && !o.cli.opt_string("pipe").is_empty() {
        crate::cli_pipe::start_of_run(o.cli.opt_string("pipe"));
    }
    unfinished()?;
    let mut plates = if o.slice_mode && o.slice_plate == 0 { slice_mode_plate_count(&request) } else { 1 };
    let sliced = slice(&request, prepared, &mut plates);
    crate::cli_pipe::end_of_run(sliced.is_ok(), plates);
    match sliced {
        Ok(()) => {
            if !o.slice_mode {
                libslic3r::app_slice::emit_all_done();
            }
            Ok(CLI_SUCCESS)
        }
        Err((sentence, code)) => {
            // An empty sentence: the refusal has written its own lines (the slice mode's).
            if !sentence.is_empty() {
                eprintln!("{sentence}");
            }
            Ok(code)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn args(list: &[&str]) -> Vec<String> {
        list.iter().map(|s| (*s).to_owned()).collect()
    }

    #[test]
    fn legacy_gcode_normalization_matches_native_records() {
        use libslic3r::app_slice::LegacyGcode;
        use std::cell::Cell;
        use std::fmt::Write;
        let mut actual = String::new();
        for line in include_str!("../tests/rust-engine/data/legacy_gcode/inputs.jsonl").lines() {
            let mut input: serde_json::Value = serde_json::from_str(line).unwrap();
            let mut settings = input["settings"].take();
            let event = Cell::new(None);
            let report = |keys: &[&str], count| event.set(Some(legacy_alias_record(keys, count)));
            let policy = if input["normalize"] == false {
                LegacyGcode::Preserve
            } else if input["report"] == true {
                LegacyGcode::NormalizeAndReport(&report)
            } else {
                LegacyGcode::Normalize
            };
            let count = policy.apply(&mut settings);
            if let Some(record) = event.take() {
                actual.push_str(&record);
            }
            writeln!(actual, "{}", serde_json::json!({"count": count, "settings": settings})).unwrap();
        }
        assert_eq!(actual, include_str!("../tests/rust-engine/data/legacy_gcode/native.txt"));
    }

    #[test]
    fn default_call_parses() {
        crate::engine_choice::install_default();
        let request = parse(&args(&["--config", "c.json", "-o", "out.gcode", "-v", "m.stl"]));
        assert_eq!(
            request,
            Ok(Request::Slice(SliceRequest {
                input: "m.stl".into(),
                more_inputs: Vec::new(),
                slice_plate: None,
                outputdir: None,
                config: Some("c.json".into()),
                output: "out.gcode".into(),
                verbose: true,
                normalize_legacy_gcode: true,
                geometry: Default::default(),
                no_check: None,
                allow_rotations: false,
                project_settings_as_saved: false,
                part_b: Default::default(),
                part_d: crate::cli_slice_export::PartDOptions {
                    inputs: crate::cli_result_json::RunInputs { input_files: vec!["m.stl".into()], named: vec!["m.stl".into(), "c.json".into()] },
                    ..Default::default()
                },
                part_c: crate::cli_command_line::PartCOptions { arrange: -1, allow_multicolor_oneplate: true, ..Default::default() },
            }))
        );
    }

    #[test]
    fn output_defaults_as_in_slicer_cli() {
        crate::engine_choice::install_default();
        let Ok(Request::Slice(request)) = parse(&args(&["--input=m.3mf"])) else {
            panic!("expected a slice request");
        };
        assert_eq!(request.output, PathBuf::from("output.gcode"));
        assert_eq!(request.input, PathBuf::from("m.3mf"));
    }

    #[test]
    fn a_flag_it_does_not_take_is_refused_by_name() {
        crate::engine_choice::install_default();
        for name in crate::cli_flag_support::NOT_CARRIED_OUT {
            let sentence = crate::cli_flag_support::not_carried_out(name).unwrap();
            assert!(sentence.starts_with(&format!("--{name} is not a flag of slicer_cli-rust")), "{sentence}");
            assert!(sentence.contains("Use slicer_cli "), "{sentence}");
        }
        assert_eq!(crate::cli_flag_support::not_carried_out("export-settings"), None);
    }

    #[test]
    fn slice_takes_the_plates_of_one_project() {
        crate::engine_choice::install_default();
        let Request::Slice(request) = parse(&args(&["--slice", "2", "--outputdir", "out", "m.3mf"])).unwrap() else {
            panic!("a slice request");
        };
        assert_eq!(request.slice_plate, Some(2));
        assert_eq!(request.outputdir, Some(PathBuf::from("out")));
        assert_eq!(request.input, PathBuf::from("m.3mf"));
        // A model file after a project goes onto its plate.
        let Request::Slice(request) = parse(&args(&["--slice", "1", "m.3mf", "a.stl"])).unwrap() else {
            panic!("a slice request");
        };
        assert_eq!(request.more_inputs, [PathBuf::from("a.stl")]);
    }

    #[test]
    fn refused_before_anything_loads() {
        crate::engine_choice::install_default();
        // The model file does not exist; the flag is still what is reported.
        let (sentence, code) = parse(&args(&["no-such.stl", "--repair"])).unwrap_err();
        assert_eq!(code, 1);
        assert!(sentence.starts_with("Error: --repair"), "{sentence}");
    }

    #[test]
    fn a_validation_error_is_refused_as_slicer_cli_refuses_it() {
        use libslic3r::print_base::{StringExceptionType, StringObjectException};
        let refusal = libslic3r::app_slice::ValidationRefusal {
            exception: StringObjectException {
                string: "Layer height cannot exceed nozzle diameter".to_string(),
                ..Default::default()
            },
            sentence: String::new(),
        };
        // main.cpp:11541-11543
        assert_eq!(
            refusal.stderr_text(),
            "Validation error: Layer height cannot exceed nozzle diameter\n\nTip: You may need to specify proper \
             config files:\n  --machine, --filament, and --process options"
        );
        // slicer_cli exits 1 (main.cpp:11635-11636) and writes CLI_VALIDATE_ERROR (Utils.hpp:52) to result.json.
        assert_eq!(exit_status(refusal.exit_code()), 1);
        assert_eq!(refusal.return_code(), -51);
        // main.cpp:465-484, as slicer_cli printed it for layer_height 0.5 on a 0.4 nozzle.
        let mut lh = refusal.clone();
        lh.exception.opt_key = "layer_height".to_string();
        assert_eq!(
            lh.event_record(),
            "\n[[SLICER_EVENT]] {\"event\":\"validation_error\",\"message\":\"Layer height cannot exceed nozzle diameter\",\
             \"opt_key\":\"layer_height\",\"tag\":\"STRING_EXCEPT_NOT_DEFINED\"}\n"
        );
        let mut seq = refusal.clone();
        seq.exception.r#type = StringExceptionType::StringExceptObjectCollisionInSeqPrint;
        assert_eq!(seq.return_code(), -63);
    }

    #[test]
    fn a_config_refusal_is_refused_as_slicer_cli_refuses_it() {
        // The sentence names the engine's app: without an engine installed the test passed only when another test of
        // this module had run before it.
        crate::engine_choice::install_default();
        // main.cpp:9554-9590, as slicer_cli printed it for a spiral-vase job with two walls.
        let mut settings = std::collections::BTreeMap::new();
        settings.insert("wall_loops".to_string(), "Invalid value when spiral vase mode is enabled: 2".to_string());
        let refusal = libslic3r::app_slice::ConfigRefusal::new(settings);
        let sentence = "BambuStudio cannot print this file as it is: wall_loops: Invalid value when spiral vase mode is \
                        enabled: 2. Give --wall-loops a value in range to override it. --allow-substitution lets the \
                        engine use its own default for a value it does not know instead.";
        assert_eq!(refusal.sentence, sentence);
        assert_eq!(refusal.stderr_text(), format!("Param values in 3mf/config error: {sentence}"));
        assert_eq!(
            refusal.event_record(),
            format!(
                "\n[[SLICER_EVENT]] {{\"event\":\"config_refused\",\"message\":\"{sentence}\",\"settings\":{{\"wall_loops\":\
                 \"Invalid value when spiral vase mode is enabled: 2\"}},\"tag\":\"InvalidValues\",\"unknown_values\":[]}}\n"
            )
        );
        assert_eq!(exit_status(refusal.exit_code()), 1);
        // CLI_INVALID_VALUES_IN_3MF (Utils.hpp)
        assert_eq!(refusal.return_code(), -18);
    }

    #[test]
    fn codes_become_the_exit_status_slicer_cli_gives() {
        assert_eq!(exit_status(CLI_INVALID_PARAMS), 254);
        assert_eq!(exit_status(CLI_FILE_NOTFOUND), 253);
        assert_eq!(exit_status(CLI_SLICING_ERROR), 156);
    }
}
