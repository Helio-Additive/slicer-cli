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
    let sentence = if once { of_outcome } else { format!("{said}\n{of_outcome}") };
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
    use std::io::Write;
    let mut out = std::io::stdout().lock();
    let _ = out.write_all(legacy_alias_record(keys, count).as_bytes());
    let _ = out.flush();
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
    use libslic3r::app_slice::{classify_3mf, cli_error_sentence, write_result_json, ThreeMfKind};
    if request.config.is_some()
        || request.part_b.presets.any()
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
    eprintln!("Error: {sentence}");
    let Some(slice_plate) = request.slice_plate else {
        return Err((String::new(), 1));
    };
    let outdir = slice_mode_outdir(request);
    let _ = std::fs::create_dir_all(&outdir);
    let _ = write_result_json(&outdir, CLI_INVALID_PARAMS, slice_plate,
        &format!("{} {sentence}", cli_error_sentence(CLI_INVALID_PARAMS)), &[], 0, 0);
    Err((String::new(), CLI_INVALID_PARAMS))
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
fn settings_files(request: &SliceRequest) -> [(&'static str, Option<&Path>); 4] {
    let own = &request.part_b;
    [
        ("bundle", request.config.as_deref()), ("machine", own.machine_config.as_deref()), ("process", own.process_config.as_deref()),
        ("filament", own.filament_config.as_deref()),
    ]
}

/// What the presets and settings files of a run come to before anything loads.
struct InputPresets {
    /// The presets named for model files, resolved.
    presets: Option<crate::cli_named_presets::ResolvedPresets>,
    /// The settings files to merge; those of the presets named for a project are among them.
    merge: crate::cli_load_settings::MergeFlags,
    /// Whether the run merges settings files.
    merges: bool,
    project_input: bool,
    /// The folder of a project's presets, removed at the end of the run.
    _staged: Option<tempfile::TempDir>,
}

/// cli_startup.cpp 348-452 `prepare_input_presets`: the user presets, the parents of the settings files, a 3MF without a printer
/// and the presets by name, in that order and before the check for an input file.
fn prepare_input_presets(request: &SliceRequest) -> Result<InputPresets, (String, i32)> {
    let own = &request.part_b;
    let kind = libslic3r::app_slice::classify_3mf(&request.input);
    let project_input = kind == libslic3r::app_slice::ThreeMfKind::Project;
    let geometry_only = kind == libslic3r::app_slice::ThreeMfKind::GeometryOnly;
    let given = &request.geometry.extra_config;
    let given_merges = own.merge.given_lists || own.merge.uptodate.is_some() || own.merge.load_defaultfila.is_some() || given.contains_key("filament_colour");
    // PARTIAL: a 3MF that holds geometry only is no model file here yet (cli_model_load.cpp), so what the engine builds from
    // presets and settings files for a model file does not reach it.
    let for_model_files = [
        ("--printer-preset, --process-preset or --filament-preset", own.presets.any()),
        ("--machine", own.machine_config.is_some()),
        ("--process", own.process_config.is_some()),
        ("--filament", own.filament_config.is_some()),
        (
            "--load-settings, --load-filaments, --load-defaultfila, --uptodate, --uptodate-settings, --uptodate-filaments or --filament-colour",
            given_merges,
        ),
        ("--replace-filament", !own.replace_filaments.is_empty()),
        ("--load-filament-ids", !own.load_filament_ids.is_empty()),
    ];
    if let Some((flag, _)) = for_model_files.iter().find(|(_, given)| *given && geometry_only) {
        return Err(refuse_run(request, (
            format!("{PROGRAM} does not take {flag} for a 3MF that holds geometry only yet; use {}.", crate::engine_choice::current().cpp_program),
            CLI_INVALID_PARAMS,
        )));
    }
    let files = settings_files(request);
    crate::cli_user_presets::set_user_preset_inputs(&own.user_presets);
    crate::cli_user_presets::check_user_presets().map_err(|refused| refuse_run(request, refused))?;
    crate::cli_user_presets::refuse_unknown_parents(&files).map_err(|refused| refuse_run(request, refused))?;
    geometry_only_3mf_check(request)?;
    // Lines 417-445: a project takes the presets as a printer switch, through the merge of the settings files.
    let mut merge = own.merge.clone();
    let (presets, staged) = if project_input {
        (None, crate::cli_named_presets::stage_for_project(own, &mut merge).map_err(|refused| refuse_run(request, refused))?)
    } else {
        (crate::cli_named_presets::resolve_for_run(own).map_err(|refused| refuse_run(request, refused))?, None)
    };
    let merges = given_merges || merge.preset_switch;
    Ok(InputPresets { presets, merge, merges, project_input, _staged: staged })
}

fn slice(request: &SliceRequest, prepared: InputPresets) -> Result<(), (String, i32)> {
    // part B
    let own = &request.part_b;
    if own.merge.switch_process == Some(true) {
        crate::cli_load_settings::record_process_switch(&Default::default(), false);
    }
    let InputPresets { presets, merge, merges, project_input, _staged } = prepared;
    let given = &request.geometry.extra_config;
    let files = settings_files(request);
    if request.slice_plate.is_some() {
        slice_mode_checks(request)?;
    }
    unloadable_input(request)?;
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
    // part B
    // A filament remap has its say with no merge too: it refuses (cli_load_slice_inputs.cpp:367-377).
    let settles = merges || !merge.old_to_new_filament_map.is_empty();
    // `--config` alone is the one file the job reads itself.
    let composed = settles || presets.is_some() || files[1..].iter().any(|(_, path)| path.is_some()) || request.config.is_none();
    let base_settings = |model: &libslic3r::model::Model| {
        // cli_load_slice_inputs.cpp:1380-1391: the filaments the model uses, which the refusal says to result.json alone.
        let added = presets.as_ref().map(|presets| crate::cli_named_presets::add_filaments_the_model_uses(own, presets, model)).transpose();
        let added = added.map_err(|(sentence, code)| {
            libslic3r::app_slice::emit_event(&serde_json::json!({"event": "preset_error", "tag": "NamedPresetRefused", "message": sentence}));
            libslic3r::app_slice::plate_checks::PlateRefusal { text: String::new(), sentence, code }
        })?;
        let presets = added.flatten().or(presets.clone());
        let mut base = crate::cli_named_presets::load_named_and_file_profiles(presets.as_ref(), &files, merges, request.verbose)?;
        if settles {
            let job = crate::cli_load_settings::MergeJob { flags: &merge, given, named_presets: presets.is_some(), files: &files };
            crate::cli_load_settings::merge_slice_settings(&job, &mut base)?;
        }
        Ok(base)
    };
    // Over a project, `--config` alone stays the one file the job reads itself.
    let over_project = settles || files[1..].iter().any(|(_, path)| path.is_some());
    let project_settings = |base: &mut libslic3r::app_slice::BaseSettings, file: &_, model: &mut _| {
        crate::cli_named_presets::load_profile_files(&files, base, request.verbose)?;
        let job = settles.then_some(crate::cli_load_settings::MergeJob { flags: &merge, given, named_presets: false, files: &files });
        crate::cli_load_settings::project_settings_steps(job.as_ref(), base, file, model)
    };
    let downward_printers = |file: &_| crate::cli_load_settings::load_downward_printers(&own.downward_settings, file);
    let job = libslic3r::app_slice::CliJobSettings {
        overrides,
        nozzle: nozzle.as_ref(),
        load_parent: (file_inherits || nozzle.is_some()).then_some(&load_parent),
        printer_plate: Some(&printer_plate),
        no_check: request.no_check,
        allow_rotations: request.allow_rotations,
        project_settings_as_saved: request.project_settings_as_saved,
        printer_not_in_engine: Some(&printer_not_in_engine),
        base_settings: composed.then_some(&base_settings),
        project_settings: (project_input && over_project).then_some(&project_settings),
        allows: own.allows(),
        downward_printers: own.downward_check.then_some(&downward_printers),
        replace_filaments: &own.replace_filaments,
        load_filament_ids: libslic3r::app_slice::LoadFilamentIds {
            ids: &own.load_filament_ids,
            loaded: own.merge.load_filaments.len() + own.presets.filaments.len(),
        },
        every_plate: request.slice_plate == Some(0),
        // cli_snapmaker.hpp:63-65 `switch_trims_filaments`
        switched_to: Some(own.presets.printer.as_str()).filter(|printer| merge.preset_switch && !printer.is_empty() && !printer.contains("Snapmaker U1")),
    };
    let failed = engine_failure;
    match extension(&request.input).as_str() {
        "stl" => {
            let config = request.config.as_deref().unwrap_or(Path::new(""));
            if request.slice_plate.is_some() {
                // R1032 (gate CLI_SEVERAL_MODEL_FILES): the model files arranged and sliced together.
                let mut inputs = vec![request.input.clone()];
                inputs.extend(request.more_inputs.iter().cloned());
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
                            matches!(e.downcast_ref(), Some(libslic3r::Error::Process(_) | libslic3r::Error::ProcessRuntime(_)))
                                || e.is::<libslic3r::app_slice::PostSliceRefusal>()
                                || e.is::<libslic3r::app_slice::plate_checks::PlateRefusal>()
                                || e.is::<libslic3r::app_slice::ValidationRefusal>()
                                || e.is::<libslic3r::app_slice::plate_checks::PlateRefusal>()
                                || e.is::<libslic3r::app_slice::ExportSlicingError>()
                        }) =>
                    {
                        let stopped = stopped_plate(e);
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
                        let _ = libslic3r::app_slice::write_result_json(&outdir, code, 1, &error_string, &[], 0, 0);
                        Err((sentence, code))
                    }
                }
            } else if !request.more_inputs.is_empty() {
                // R1050 CLI_SEVERAL_MODEL_FILES_OUTPUT (cli_command_line.rs admits them): several model files to
                // `-o`, placed as on load, not arranged (main.cpp 11028-11036, 11180).
                let mut inputs = vec![request.input.clone()];
                inputs.extend(request.more_inputs.iter().cloned());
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
                return match libslic3r::app_slice::slice_mode_project_for_cli(
                    &request.input, request.config.as_deref(), &outdir, slice_plate, plate_count, legacy_gcode, job, request.verbose,
                ) {
                    Ok(true) => Ok(()),
                    // src/cli_slice_run.cpp:368-371: no result document is a failed run.
                    Ok(false) => Err((String::new(), CLI_ENVIRONMENT_ERROR)),
                    Err(failure) => {
                        // src/cli_slice_run.cpp:344-374: the failed plate's number, code and sentence, the plates sliced
                        // before it, and the sentence once more on stderr.
                        let stopped = stopped_plate(failure.error);
                        let mut of_plate = failure.failed;
                        of_plate.error_reason = stopped.error_reason;
                        let _ = libslic3r::app_slice::write_result_json_of_run(
                            &outdir, stopped.code, failure.plate_id, &stopped.error_string, &of_plate, &failure.sliced, failure.prepare_time_ms, 0,
                        );
                        Err((stopped.sentence, stopped.code))
                    }
                };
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

/// What a command line asks for.
#[derive(Debug, PartialEq, Eq)]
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
        None => Ok(Request::Slice(SliceRequest::of(&o))),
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
    let (o, m) = startup::parse_startup_options(args)?;
    startup::configure_command_logging(&o);
    startup::run_information_commands(&o, &m)?;
    // Not in C++: what this program does not carry out yet.
    if let Some(sentence) = unported_refusal(&o) {
        return Err(startup::refuse_unported(&o, &sentence));
    }
    let request = SliceRequest::of(&o);
    let prepared = prepare_input_presets(&request).map_err(|(sentence, code)| {
        // An empty sentence: the refusal has written its own lines.
        if !sentence.is_empty() {
            eprintln!("{sentence}");
        }
        code
    })?;
    startup::check_slice_input(&o)?;
    startup::set_plate_loop_switches(&o);
    startup::announce();
    if o.given_flag("pipe") && !o.cli.opt_string("pipe").is_empty() {
        crate::cli_pipe::start_of_run(o.cli.opt_string("pipe"));
    }
    unfinished()?;
    let sliced = slice(&request, prepared);
    crate::cli_pipe::end_of_run(sliced.is_ok(), if o.slice_mode && o.slice_plate == 0 { slice_mode_plate_count(&request) } else { 1 });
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
        for (flag, value) in [("--arrange", "1"), ("--repetitions", "2"), ("--simplify", "low"), ("--plate", "1")] {
            let (sentence, code) = parse(&args(&[flag, value, "m.3mf"])).unwrap_err();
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
        let (sentence, _) = parse(&args(&["no-such.stl", "--orient", "1"])).unwrap_err();
        assert!(sentence.starts_with("--orient"), "{sentence}");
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
