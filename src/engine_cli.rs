//! `slicer_cli-rust`: file in, G-code out, through the Rust engine.
//!
//! The flags it takes are the ones of `slicer_cli`'s default call that the
//! Rust engine can honour today (`cli_command_line.cpp`, `legacy_flags()`):
//! `--config`, `-o`/`--output`, `-v`/`--verbose`, `--input`, `--single-instance` and
//! `--no-normalize-legacy-gcode`. The separate `--gcode-timing` mode reads a pair of existing files. Every other flag
//! is refused by name, before anything loads, with a sentence that names the
//! program to use instead (the convention of `cli_flag_support.cpp`).
//!
//! Return codes are the official ones `slicer_cli` returns
//! (libslic3r `Utils.hpp`, `CLI_*`), as the process exit status; a job
//! `Print::validate()` refuses exits 1, as `slicer_cli` does (main.cpp:11635-11636).

pub(crate) mod printer;

pub use crate::cli_command_line::{parse, refusal, Request, SliceRequest};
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

const USAGE: &str = "\
slicer_cli-rust: the Rust slicing engine, an in-progress port of the Bambu Studio engine.
Its G-code does not match slicer_cli's yet; use slicer_cli for prints.

Usage: slicer_cli-rust [--config FILE] [-o FILE] [-v] MODEL

  MODEL                 An STL, or a Bambu Studio 3MF with its settings inside
      --input FILE      Same as MODEL
      --config FILE     Settings bundle (JSON). Required for an STL; for a 3MF it
                        overrides the settings in the file
  -o, --output FILE     Output G-code file (default: output.gcode)
      --engine NAME     Which engine to slice as: bambu (default), orca or snapmaker.
                        orca and snapmaker are refused until the port slices as they do
  -v, --verbose         Verbose engine log
";

const USAGE_TAIL: &str = "  -h, --help            This text

Every other flag of slicer_cli is refused by name. slicer_cli (Bambu Studio engine),
slicer_cli-orcaslicer (OrcaSlicer engine) and slicer_cli-snapmaker (Snapmaker Orca
engine) take the full command line.
";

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
        if let Some(refusal) = err.downcast_ref::<libslic3r::app_slice::ManualMapRefusal>() {
            return (format!("Error: {refusal}"), 1);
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

/// An error without an outcome of its own has the code's sentence alone.
fn stopped_plate(error: libslic3r::app_slice::cli_failure_reason::SliceError) -> StoppedPlate {
    let outcome = libslic3r::app_slice::cli_failure_reason::failure_outcome(&error);
    let (said, status) = engine_failure(error);
    let Some(outcome) = outcome else {
        return StoppedPlate { code: status, error_string: libslic3r::app_slice::cli_error_sentence(status).to_owned(), error_reason: String::new(), sentence: said };
    };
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

/// src/cli_startup.cpp 379-393 with `refuse_run` (53-62): a 3MF with geometry only names no printer, and this
/// program takes its settings from the file or from `--config` (`bundle_config`), so without the settings file the
/// run is refused before anything loads: the sentence on stderr and exit 1, or in the slice mode result.json and
/// the code. Gate CLI_GEOMETRY_ONLY_3MF_REFUSAL (`=0`: the file is sliced on the engine's defaults, as before).
fn geometry_only_3mf_check(request: &SliceRequest) -> Result<(), (String, i32)> {
    use libslic3r::app_slice::{classify_3mf, ThreeMfKind};
    if request.config.is_some()
        || !libslic3r::faithful_gate("CLI_GEOMETRY_ONLY_3MF_REFUSAL")
        || classify_3mf(&request.input) != ThreeMfKind::GeometryOnly
    {
        return Ok(());
    }
    let mut sentence = format!(
        "{} holds geometry only, with no printer or print settings. Name the printer with --printer-preset (and \
         optionally --process-preset and --filament-preset), or give settings files with --load-settings.",
        request.input.display()
    );
    // src/cli_startup.cpp 393-417 (the front end of the pin 7aff212): another app's project. This engine reads its
    // geometry only, and the binary that reads its settings is named when there is one.
    let app = if libslic3r::faithful_gate("PIN_7AFF212_CLI") { libslic3r::app_slice::other_app_project(&request.input) } else { String::new() };
    if !app.is_empty() {
        sentence = format!(
            "{} is a project saved by {app}. This engine reads only its geometry, as Bambu Studio does: name the printer \
             to slice it for with --printer-preset",
            request.input.display()
        );
        let printer_model = libslic3r::app_slice::read_zip_member(&request.input, "Metadata/project_settings.config")
            .and_then(|text| serde_json::from_slice::<serde_json::Value>(&text).ok())
            .and_then(|settings| settings.as_object()?.get("printer_model")?.as_str().map(str::to_owned))
            .unwrap_or_default();
        let fit = match std::env::current_exe().ok().and_then(|exe| exe.canonicalize().ok()).and_then(|exe| exe.parent().map(Path::to_path_buf)) {
            Some(exe_dir) if !printer_model.is_empty() => crate::cli_printer_catalog::engine_fit_for(&exe_dir, &printer_model),
            _ => crate::cli_printer_catalog::EngineFit::default(),
        };
        // The saving app's own engine first, then the other one that has the project's printer.
        let snapmaker_made = app.starts_with("Snapmaker_Orca-");
        if snapmaker_made && fit.third_has {
            sentence += &format!(", or slice it as saved with {}", fit.third_binary);
        } else if fit.other_has {
            sentence += &format!(", or slice it as saved with {}", fit.other_binary);
        } else if fit.third_has {
            sentence += &format!(", or slice it as saved with {}", fit.third_binary);
        }
        sentence += ".";
    }
    Err(refuse_run(request, CLI_INVALID_PARAMS, &sentence))
}

/// src/cli_startup.cpp 53-62 `refuse_run`: the sentence on stderr and exit 1, or in the slice mode result.json and the code.
fn refuse_run(request: &SliceRequest, code: i32, sentence: &str) -> (String, i32) {
    use libslic3r::app_slice::{cli_error_sentence, write_result_json};
    eprintln!("Error: {sentence}");
    let Some(slice_plate) = request.slice_plate else {
        return (String::new(), 1);
    };
    let outdir = slice_mode_outdir(request);
    let _ = std::fs::create_dir_all(&outdir);
    let _ = write_result_json(&outdir, code, slice_plate, &format!("{} {sentence}", cli_error_sentence(code)), &[], 0, 0);
    (String::new(), code)
}

/// src/cli_startup.cpp 236-253 `check_calibration_options`
fn check_calibration_options(request: &SliceRequest) -> Result<(), (String, i32)> {
    let params = crate::calib_args::build_calib_params(&request.part_c.calib).map_err(|why| refuse_run(request, CLI_INVALID_PARAMS, &why))?;
    if params.mode == libslic3r::calib::CalibMode::PAPattern {
        let why = if crate::engine_choice::current().name == "bambu" {
            "--calib-mode pressure_advance_pattern is not supported by slicer_cli-rust yet; use slicer_cli"
        } else {
            "pressure_advance_pattern is not yet supported on the OrcaSlicer engine; use a tower or pressure_advance_line calib mode instead."
        };
        return Err(refuse_run(request, CLI_INVALID_PARAMS, why));
    }
    Ok(())
}

/// src/cli_startup.cpp 457-467: the flags of the steps before the slice that a run cannot give together.
fn step_flags_check(request: &SliceRequest) -> Result<(), (String, i32)> {
    let options = &request.part_c;
    if let Some(why) = crate::cli_simplify::simplify_flags_refusal(&options.simplify) {
        return Err(refuse_run(request, CLI_INVALID_PARAMS, why));
    }
    if options.arrange_forced() && request.slice_plate.is_none() {
        return Err(("Error: --arrange needs --slice (the official CLI arranges inside its plate loop)".to_owned(), 1));
    }
    if request.slice_plate.is_some() && options.plate_id > 0 {
        return Err(refuse_run(request, CLI_INVALID_PARAMS, "--plate and --slice are mutually exclusive; use --slice N for plate N"));
    }
    Ok(())
}

/// src/cli_startup.cpp 300-328 `check_assemble_input`: `--load-assemble-list` builds the plates itself, and slices every one.
fn check_assemble_input(request: &SliceRequest) -> Result<Option<SliceRequest>, (String, i32)> {
    let options = &request.part_c;
    if options.load_assemble_list.is_empty() {
        return Ok(None);
    }
    let bambu = crate::engine_choice::current().name == "bambu";
    if !request.input.as_os_str().is_empty() || !bambu && !options.transforms.is_empty() {
        let why = if bambu {
            "--load-assemble-list builds the plates from its list; give no model files with it."
        } else {
            "--load-assemble-list builds the plates from its list; give no model files and no transforms with it."
        };
        return Err(refuse_run(request, CLI_INVALID_PARAMS, why));
    }
    let Some(slice_plate) = request.slice_plate else {
        return Err(refuse_run(request, CLI_INVALID_PARAMS, "--load-assemble-list needs --slice: it slices the list's plates into --outputdir."));
    };
    if slice_plate <= 0 {
        return Ok(None);
    }
    libslic3r::app_slice::emit_event(&serde_json::json!({"event": "config_normalized", "tag": "AssembleListSlicesEveryPlate",
        "requested_plate": slice_plate,
        "message": format!("--load-assemble-list slices every plate of the list, as the official command line does for any input that is not a \
                            Bambu-made 3MF; --slice {slice_plate} is taken as --slice 0")}));
    Ok(Some(SliceRequest { slice_plate: Some(0), ..request.clone() }))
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

/// src/cli_startup.cpp 329-344: a project 3MF with model files after it slices every plate.
fn project_with_models_slices_every_plate(request: &SliceRequest) -> Option<SliceRequest> {
    use libslic3r::app_slice::{classify_3mf, emit_event, ThreeMfKind};
    let slice_plate = request.slice_plate.filter(|plate| *plate > 0)?;
    if request.more_inputs.is_empty() || classify_3mf(&request.input) != ThreeMfKind::Project {
        return None;
    }
    emit_event(&serde_json::json!({"event": "config_normalized", "tag": "ProjectWithModelsSlicesEveryPlate", "requested_plate": slice_plate,
        "message": format!("Model files after a project 3MF: every plate is sliced, as the official command line does once a file that is not a \
                            Bambu-made 3MF is loaded; --slice {slice_plate} is taken as --slice 0")}));
    Some(SliceRequest { slice_plate: Some(0), ..request.clone() })
}

/// How a run of the slice mode over plates ended: a failed plate goes into result.json.
fn slice_mode_result(
    result: Result<bool, libslic3r::app_slice::SliceModeFailure>, outdir: &Path, slice_plate: i32, with_reason: &dyn Fn(String) -> String,
) -> Result<(), (String, i32)> {
    let failure = match result {
        Ok(true) => return Ok(()),
        // src/cli_slice_run.cpp:368-371: no result document is a failed run.
        Ok(false) => return Err((String::new(), CLI_ENVIRONMENT_ERROR)),
        Err(failure) => failure,
    };
    // src/cli_slice_run.cpp:344-374: the failed plate's number, code and sentence, the plates sliced before it, and the
    // sentence once more on stderr.
    let stopped = stopped_plate(failure.error);
    let mut of_plate = failure.failed;
    of_plate.error_reason = with_reason(stopped.error_reason);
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

fn slice(request: &SliceRequest) -> Result<(), (String, i32)> {
    use libslic3r::app_slice::{classify_3mf, ThreeMfKind};
    let steps_enabled = crate::cli_command_line::model_step_flags_enabled();
    let every_plate;
    let mut request = request;
    if steps_enabled {
        check_calibration_options(request)?;
        if let Some(changed) = check_assemble_input(request)? {
            every_plate = changed;
            request = &every_plate;
        } else if let Some(changed) = project_with_models_slices_every_plate(request) {
            every_plate = changed;
            request = &every_plate;
        }
        geometry_only_3mf_check(request)?;
        step_flags_check(request)?;
    }
    let assemble = steps_enabled && !request.part_c.load_assemble_list.is_empty();
    let mut assemble_list = None;
    if assemble {
        let outdir = slice_mode_outdir(request);
        std::fs::create_dir_all(&outdir)
            .map_err(|e| (format!("Error: cannot create --outputdir {}: {e}", outdir.display()), CLI_ENVIRONMENT_ERROR))?;
        assemble_list = Some(load_assemble_list(request)?);
    } else if request.slice_plate.is_some() {
        slice_mode_checks(request)?;
    }
    // The loader says it of a model file that is not there (cli_load_slice_inputs.cpp 99-105).
    let is_3mf = extension(&request.input) == "3mf";
    if !assemble && !request.input.is_file() && if steps_enabled { is_3mf } else { extension(&request.input) != "stl" } {
        return Err((format!("The model file {} was not found.", request.input.display()), CLI_FILE_NOTFOUND));
    }
    if !steps_enabled {
        geometry_only_3mf_check(request)?;
    }
    // src/cli_slice_plate.cpp:661-683 `classify_plate_inputs`: a 3MF of geometry alone is a model file.
    let geometry_input = !is_3mf || steps_enabled && classify_3mf(&request.input) == ThreeMfKind::GeometryOnly;
    let mut inputs = if assemble { Vec::new() } else { vec![request.input.clone()] };
    inputs.extend(request.more_inputs.iter().cloned());
    let mut plate_steps = crate::cli_slice_plate::PlateSteps::new(&request.part_c, &inputs, request.allow_rotations);
    plate_steps.assemble = assemble_list;
    // Without a flag of theirs, STL files and projects take the way they had before the steps were ported.
    let only_stl = inputs.iter().all(|input| extension(input) == "stl");
    // OrcaSlicer and Snapmaker Orca may arrange one plate of a project again (src/cli_slice_plate.cpp:492-535).
    let clearances_count = !geometry_input && !assemble && request.slice_plate.is_some_and(|plate| plate > 0) && crate::engine_choice::current().name != "bambu";
    let with_steps =
        steps_enabled && (request.part_c.is_given() || geometry_input && !only_stl || plate_steps.model_files_after_project || clearances_count);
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
    let load_parent = |path: &std::path::Path, doc: &serde_json::Value| {
        let name = doc.get("inherits")?.as_str()?;
        if name.is_empty() { return None; }
        if file_inherits && doc.get("from").is_some_and(|v| !v.is_string()) { return None; }
        let settings = crate::desktop_presets::inherited_settings(&printer::profiles_dir()?, path)?;
        if file_inherits && request.verbose {
            println!("Applied {name}, the preset {} inherits", path.display());
        }
        Some(settings)
    };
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
    let overrides = (!values.is_empty() || !rejected.is_empty()).then_some(&overrides);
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
        let sentence = crate::cli_printer_catalog::engine_mismatch_sentence(&fit, printer_model);
        let fits: Vec<&str> = fit.other_has.then_some(fit.other_binary.as_str()).into_iter().collect();
        libslic3r::app_slice::emit_event(&serde_json::json!({"event": "engine_mismatch", "tag": "PrinterModelNotInEngine",
            "printer_model": printer_model, "engine": fit.this_binary, "fits": fits, "message": sentence}));
        Some(sentence)
    };
    let job = libslic3r::app_slice::CliJobSettings {
        overrides,
        nozzle: nozzle.as_ref(),
        load_parent: (file_inherits || nozzle.is_some()).then_some(&load_parent),
        printer_plate: Some(&printer_plate),
        no_check: request.no_check,
        allow_rotations: request.allow_rotations,
        project_settings_as_saved: request.project_settings_as_saved,
        printer_not_in_engine: Some(&printer_not_in_engine),
        run_steps: with_steps.then_some(&plate_steps as &dyn libslic3r::app_slice::run_steps::RunSteps),
        slice_plate: request.slice_plate.unwrap_or(0),
        plate_id: request.part_c.plate_id,
    };
    let failed = engine_failure;
    // What the steps found is said before what the engine says of the failure (`add_engine_reason`).
    let with_reason = |reason: String| {
        use libslic3r::app_slice::run_steps::RunSteps;
        [plate_steps.failure_reason(), reason].into_iter().filter(|text| !text.is_empty()).collect::<Vec<_>>().join(" ")
    };
    match extension(&request.input).as_str() {
        _ if assemble => {
            let outdir = slice_mode_outdir(request);
            let list = plate_steps.assemble.as_ref().expect("the list was loaded");
            let result = libslic3r::app_slice::slice_mode_assemble_list_for_cli(
                Path::new(&request.part_c.load_assemble_list), &list.model, list.run_plates(), request.config.as_deref(), &outdir, legacy_gcode, job,
                request.verbose,
            );
            slice_mode_result(result, &outdir, 0, &with_reason)
        }
        _ if geometry_input && (extension(&request.input) == "stl" || steps_enabled) => {
            if steps_enabled && !crate::cli_model_load::is_loadable_model_file(&request.input) {
                // src/cli_load_slice_inputs.cpp:126-131
                let sentence = format!("Unsupported file format. This engine loads: {}", crate::cli_model_load::loadable_model_extensions());
                if request.slice_plate.is_none() {
                    return Err((sentence, 1));
                }
                let error_string = libslic3r::app_slice::cli_error_sentence(CLI_DATA_FILE_ERROR);
                let _ = libslic3r::app_slice::write_result_json(&slice_mode_outdir(request), CLI_DATA_FILE_ERROR, 1, error_string, &[], 0, 0);
                return Err((format!("{sentence}\nError: {error_string}"), CLI_DATA_FILE_ERROR));
            }
            // An STL that is not there: slicer_cli has its settings by the time its loader refuses the file
            // (cli_load_slice_inputs.cpp 99-105), so the file comes before the settings this program asks for.
            if request.config.is_none() && !request.input.is_file() && extension(&request.input) == "stl" {
                let refusal = libslic3r::app_slice::ModelLoadRefusal {
                    path: request.input.to_string_lossy().into_owned(),
                    detail: None,
                    code: CLI_DATA_FILE_ERROR,
                };
                return Err((refusal.to_string(), 1));
            }
            let config = request.config.as_deref().ok_or_else(|| {
                (
                    format!(
                        "An STL carries no settings, and {PROGRAM} does not load presets: give \
                         --config FILE (a settings bundle, JSON), or slice it with slicer_cli."
                    ),
                    CLI_INVALID_PARAMS,
                )
            })?;
            if request.slice_plate.is_some() {
                // R1032 (gate CLI_SEVERAL_MODEL_FILES): the model files arranged and sliced together.
                // main.cpp 12836, 13310-13317: the slice mode writes `<--outputdir>/plate_<N>.gcode` (the current
                // directory when --outputdir is not given; `-o` names no output in this mode, 12918-12929) and
                // result.json; `--slice 0` slices every plate, and model files make one.
                let outdir = slice_mode_outdir(request);
                let slice_plate = request.slice_plate.unwrap_or(1);
                let mut of_plate = libslic3r::app_slice::FailedPlate::default();
                match libslic3r::app_slice::slice_mode_files_for_cli(&inputs, config, &outdir, slice_plate, legacy_gcode, job, request.verbose, &mut of_plate) {
                    Ok(true) => Ok(()),
                    // main.cpp 13414-13415: no result document is a failed run.
                    Ok(false) => Err((String::new(), CLI_ENVIRONMENT_ERROR)),
                    // An exception of the engine sets no code: the run's is the slicing failure's (src/cli_slice_run.cpp:276-286).
                    // The checks after the slice name what they found.
                    Err(e)
                        if e.chain().any(|e| {
                            matches!(e.downcast_ref(), Some(libslic3r::Error::Process(_)))
                                || e.is::<libslic3r::app_slice::PostSliceRefusal>()
                                || e.is::<libslic3r::app_slice::run_steps::RunStepRefusal>()
                                || e.is::<libslic3r::app_slice::ValidationRefusal>()
                        }) =>
                    {
                        let stopped = stopped_plate(e);
                        of_plate.error_reason = with_reason(stopped.error_reason);
                        let _ = libslic3r::app_slice::write_result_json_of_run(&outdir, stopped.code, 1, &stopped.error_string, &of_plate, &[], 0, 0);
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
                        let said = failed(e);
                        let (sentence, code) = not_loaded.unwrap_or(said);
                        // main.cpp 13403-13409: the failed plate's code and sentence in result.json.
                        // FIDELITY-NOTE: the official sentence alone, without the engine's detail.
                        let error_string = conflict.unwrap_or_else(|| libslic3r::app_slice::cli_error_sentence(code).to_owned());
                        let of_plate = libslic3r::app_slice::FailedPlate { error_reason: with_reason(String::new()), ..Default::default() };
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
                return slice_mode_result(result, &outdir, slice_plate, &with_reason);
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

/// main.cpp 2951-2961 `configure_engine_resources`, its line: `engine_resources_root` (2918-2940, Bambu
/// build: the parent of `engine_profiles_dir`, 2258-2272) of `engine_executable_dir` (2223-2251: the
/// canonical executable's directory), or `<not found>`. FIDELITY-NOTE: main.cpp also points
/// libslic3r at that root (`Slic3r::set_resources_dir`); the port reads it where a slice needs it
/// (model_arrange.rs `filament_temp_type_lists`), and `engine_profiles_dir`'s fifth candidate, one
/// fixed absolute path, is not looked at (model_arrange.rs `engine_resources_root`).
fn engine_resources_line() -> String {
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

fn print_usage() {
    let additional = if crate::cli_command_line::native_tokens() {
        "      --single-instance Accepted for desktop compatibility\n      --                Treat following words as model paths\n"
    } else {
        ""
    };
    let legacy = if libslic3r::faithful_gate("CLI_LEGACY_GCODE") {
        "      --no-normalize-legacy-gcode  Keep legacy placeholders in custom G-code templates\n"
    } else {
        ""
    };
    let timing = if libslic3r::faithful_gate("CLI_GCODE_TIMING") {
        "      --gcode-timing ORIGINAL OPTIMIZED  Report both G-code print times as JSON\n"
    } else {
        ""
    };
    let geometry = if crate::cli_command_line::geometry_options_enabled() {
        "      --layer-height MM  Set the layer height\n      --wall-loops N, --perimeters N  Set the wall count\n      --sparse-infill-density PERCENT, --infill N  Set sparse infill density\n"
    } else { "" };
    let diameter = if crate::cli_command_line::nozzle_diameter_enabled() {
        "      --nozzle-diameter MM[,MM...]  Set the per-extruder nozzle diameters\n"
    } else { "" };
    let nozzle = if crate::cli_command_line::nozzle_override_enabled() {
        "      --nozzle MM        Check the printer variant and set the nozzle diameter\n"
    } else { "" };
    let thermal = if crate::cli_command_line::temperature_options_enabled() {
        "      --temp C           Set the nozzle temperature after the first layer\n      --bed-temp C       Set the selected plate temperature for both phases\n"
    } else { "" };
    let slice = if crate::cli_command_line::project_plates_enabled() {
        "      --slice N          Arrange the model files on the plate and slice them together, or slice\n                         plate N of a project (0: every plate), to --outputdir DIR\n"
    } else if crate::cli_command_line::several_model_files_enabled() {
        "      --slice N          Arrange the model files on the plate and slice them together\n"
    } else { "" };
    let settings = if crate::cli_command_line::setting_flags_enabled() {
        "      --SETTING VALUE    Set any other print setting of the engine by its name, such as\n                         --brim-width 5 or --enable-support\n"
    } else { "" };
    print!("{USAGE}{additional}{geometry}{settings}{diameter}{nozzle}{thermal}{slice}{legacy}{timing}{USAGE_TAIL}");
}

/// cli_startup.cpp 173-192: a refused command line. A sentence that ends in a line break is one the usage follows
/// (`ParseRefusal::with_usage`). With `--slice` the refusal leaves result.json and exits with CLI_INVALID_PARAMS.
fn refuse_command_line(args: &[String], sentence: &str, code: i32) -> u8 {
    eprintln!("{sentence}");
    if sentence.ends_with('\n') {
        print_usage();
    }
    let Some((plate, dir)) = crate::cli_command_line::refusal_output_options(args) else {
        return exit_status(code);
    };
    use libslic3r::app_slice::{cli_error_sentence, write_result_json};
    let _ = std::fs::create_dir_all(&dir);
    let message = sentence.trim_end();
    let error = format!("{} {}", cli_error_sentence(CLI_INVALID_PARAMS), message.strip_prefix("Error: ").unwrap_or(message));
    let _ = write_result_json(&dir, CLI_INVALID_PARAMS, plate, &error, &[], 0, 0);
    exit_status(CLI_INVALID_PARAMS)
}

/// cli_startup.cpp 104-138: `layout capabilities --json`, beside the `--engine` that only this program has.
fn layout_capabilities(args: &[String]) -> Option<u8> {
    if !crate::cli_command_line::model_step_flags_enabled() {
        return None;
    }
    let mut words: Vec<&str> = Vec::new();
    let mut rest = args.iter().map(String::as_str);
    while let Some(word) = rest.next() {
        match word {
            "--engine" | "-engine" => _ = rest.next(),
            _ if word.starts_with("--engine=") || word.starts_with("-engine=") => {}
            _ => words.push(word),
        }
    }
    if !words.starts_with(&["layout", "capabilities"]) {
        return None;
    }
    if words[2..] != ["--json"] {
        eprintln!("Usage: {PROGRAM} layout capabilities --json");
        // With --slice among the other words the refusal still leaves result.json.
        let Some((plate, dir)) = crate::cli_command_line::refusal_output_options(args) else { return Some(1) };
        use libslic3r::app_slice::{cli_error_sentence, write_result_json};
        let _ = std::fs::create_dir_all(&dir);
        let error = format!(
            "{} layout capabilities takes --json and nothing else; run the slice without it.",
            cli_error_sentence(CLI_INVALID_PARAMS)
        );
        let _ = write_result_json(&dir, CLI_INVALID_PARAMS, plate, &error, &[], 0, 0);
        return Some(exit_status(CLI_INVALID_PARAMS));
    }
    crate::layout_plan::install_cancellation_handler();
    Some(crate::layout_plan::run_capabilities())
}

/// cli_startup.cpp 470-505 `run_layout_commands`: the exit code of a layout command, `None` for a call of another kind.
fn run_layout_commands(request: &SliceRequest) -> Option<u8> {
    let (plan, file) = (request.part_c.layout_plan_mode, &request.part_c.layout_json_file);
    let slices = request.slice_plate.is_some();
    let why = match (plan, !file.is_empty()) {
        (true, true) if slices => "--layout-plan and --layout are mutually exclusive; give one of them",
        (true, true) => "--layout-plan and --layout are mutually exclusive",
        (true, false) if slices => "--layout-plan arranges the input's objects and slices nothing; give it without --slice.",
        (false, true) if slices => "--layout arranges the model files and slices nothing; give it without --slice.",
        (true, false) => return Some(crate::cli_layout_command::run_layout_plan_command(&request.input.to_string_lossy())),
        (false, true) => return Some(crate::cli_layout_command::run_layout_command(file)),
        (false, false) => return None,
    };
    Some(exit_status(refuse_run(request, CLI_INVALID_PARAMS, why).1))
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
    // main.cpp 13486-13498. The timing mode returns before logging and slicing.
    if libslic3r::faithful_gate("CLI_GCODE_TIMING") && crate::cli_command_line::gcode_timing_requested(args) {
        if let Err((sentence, code)) = engine.unfinished() {
            eprintln!("{sentence}");
            return exit_status(code);
        }
        return crate::cli_gcode_timing::run(args);
    }
    if let Some(code) = layout_capabilities(args) {
        return code;
    }
    // main.cpp 13579-13590 and 2951-2961 `configure_engine_resources`: before the command line is
    // read, the resources root this engine reads at slice time goes to stderr, or `<not found>`;
    // `--layout-plan` keeps it off (that mode's streams are JSON documents).
    if libslic3r::faithful_gate("CLI_ENGINE_RESOURCES_LINE") && !crate::cli_command_line::layout_plan_requested(args) {
        eprintln!("  Engine resources: {}", engine_resources_line());
    }
    let request = match parse(args) {
        Ok(request) => request,
        Err((sentence, code)) => return refuse_command_line(args, &sentence, code),
    };
    let request = match request {
        Request::Help => {
            print_usage();
            return exit_status(CLI_SUCCESS);
        }
        Request::Slice(request) => request,
    };
    if let Err((sentence, code)) = engine.unfinished() {
        eprintln!("{sentence}");
        return exit_status(code);
    }
    if let Some(code) = run_layout_commands(&request) {
        return code;
    }
    if request.verbose {
        let _ = env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info"))
            .try_init();
    }
    match slice(&request) {
        Ok(()) => exit_status(CLI_SUCCESS),
        Err((sentence, code)) => {
            // An empty sentence: the refusal has written its own lines (the slice mode's).
            if !sentence.is_empty() {
                eprintln!("{sentence}");
            }
            exit_status(code)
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
                part_c: crate::cli_command_line::PartCOptions { allow_multicolor_oneplate: true, ..Default::default() },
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
        for flag in ["--load-settings", "--load-assemble-list", "--calib-mode"] {
            let (sentence, code) = parse(&args(&[flag, "1", "m.3mf"])).unwrap_err();
            assert_eq!(code, CLI_INVALID_PARAMS);
            assert!(sentence.starts_with(flag), "{sentence}");
            assert!(sentence.contains("Use slicer_cli "), "{sentence}");
        }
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
        // A project with a model file after it is not taken.
        let (sentence, code) = parse(&args(&["--slice", "1", "m.3mf", "a.stl"])).unwrap_err();
        assert_eq!(code, CLI_INVALID_PARAMS);
        assert!(sentence.starts_with("--slice"), "{sentence}");
    }

    #[test]
    fn refused_before_anything_loads() {
        crate::engine_choice::install_default();
        // The model file does not exist; the flag is still what is reported.
        let (sentence, _) = parse(&args(&["no-such.stl", "--export-stl"])).unwrap_err();
        assert!(sentence.starts_with("--export-stl"), "{sentence}");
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
