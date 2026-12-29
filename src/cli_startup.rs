//! The steps of a run before anything loads (cli_startup.cpp). A step that ends the run says why and gives the code as `Err`.

use crate::cli_command_line::{help, parse_command_line, ParseRefusal};
use crate::cli_options::{CliOptions, ModeArgs};
use crate::cli_run_steps::model_actions::has_model_actions;
use crate::engine_cli::{engine_resources_line, CLI_INVALID_PARAMS, CLI_SUCCESS, PROGRAM};
use libslic3r::app_slice::{classify_3mf, cli_error_sentence, emit_event, write_result_json, ThreeMfKind};
use serde_json::json;
use std::path::Path;

/// The program as it was called.
fn argv0() -> String {
    std::env::args_os().next().map_or_else(|| PROGRAM.to_owned(), |word| word.to_string_lossy().into_owned())
}

/// Lines 48-50: the flags, on stdout.
fn print_usage(o: &CliOptions) {
    print!("{}", help(&o.argv0));
}

/// result.json of a run that ends before it slices, in `--outputdir`.
fn write_refusal(o: &CliOptions, code: i32, sentence: &str) {
    let dir = Path::new(if o.outputdir.is_empty() { "." } else { &o.outputdir });
    let _ = std::fs::create_dir_all(dir);
    let plate = if o.slice_mode { o.slice_plate.max(0) } else { 0 };
    let _ = write_result_json(dir, code, plate, &format!("{} {sentence}", cli_error_sentence(code)), &[], 0, 0);
}

/// Lines 52-66 `refuse_run`: a refusal before anything loads. Under `--slice` it leaves result.json and ends with `code`, as
/// every run with `--slice` does; else the exit status is 1.
pub(crate) fn refuse_run(o: &CliOptions, code: i32, sentence: &str) -> i32 {
    eprintln!("Error: {sentence}");
    if !o.slice_mode {
        return 1;
    }
    write_refusal(o, code, sentence);
    code
}

/// Not in C++: the refusal of what the Rust program does not carry out, with the exit status of `CLI_INVALID_PARAMS`.
pub(crate) fn refuse_unported(o: &CliOptions, sentence: &str) -> i32 {
    eprintln!("{sentence}");
    if o.slice_mode {
        write_refusal(o, CLI_INVALID_PARAMS, sentence);
    }
    CLI_INVALID_PARAMS
}

/// Lines 99-212 `parse_startup_options`: the engine's resources on stderr, the parse and its refusal, `--help`.
pub(crate) fn parse_startup_options(args: &[String]) -> Result<(CliOptions, ModeArgs), i32> {
    crate::cli_run_cleanup::sweep_stale_staging_folders();
    let (mut o, mut m) = (CliOptions::default(), ModeArgs::default());
    let parsed = parse_command_line(&argv0(), args, &mut o, &mut m);
    crate::cli_result_json::note_files_read(&o, &m, args, parsed.is_ok());
    // The line comes before what the parse says. --layout-plan owns stderr as JSON documents and has none.
    if libslic3r::faithful_gate("CLI_ENGINE_RESOURCES_LINE") && !m.layout_plan_mode {
        eprintln!("  Engine resources: {}", engine_resources_line());
    }
    if let Err(ParseRefusal { code, message, with_usage }) = parsed {
        eprintln!("Error: {message}");
        if with_usage {
            eprintln!();
            print_usage(&o);
        }
        if !o.slice_mode && !o.slice_given {
            return Err(1);
        }
        write_refusal(&o, code, &message);
        return Err(code);
    }
    // With --slice the run goes on after the flags.
    if m.help {
        print_usage(&o);
        if !o.slice_mode {
            return Err(CLI_SUCCESS);
        }
    }
    Ok((o, m))
}

/// Lines 214-221 `configure_command_logging`.
pub(crate) fn configure_command_logging(o: &CliOptions) {
    // --debug N: the engine's log level.
    let level = match o.given_flag("debug").then(|| o.cli.opt_int("debug")) {
        Some(..=0) => "off",
        Some(1) => "error",
        Some(2) => "warn",
        Some(3) => "info",
        Some(4) => "debug",
        Some(_) => "trace",
        None if o.verbose => "info",
        None => return,
    };
    let _ = env_logger::Builder::from_env(env_logger::Env::default().default_filter_or(level)).try_init();
}

/// Lines 262-307 `run_information_commands`: the commands that print one JSON document and slice nothing. With `--slice` they
/// are refused, so a run with `--slice` never ends without slicing or result.json. `Ok` when there is none.
pub(crate) fn run_information_commands(o: &CliOptions, m: &ModeArgs) -> Result<(), i32> {
    let commands = [
        (!m.engine_info_file.is_empty(), "--engine-info describes a file"),
        (m.list_presets, "--list-presets lists this engine's presets"),
        (m.list_settings, "--list-settings lists this engine's settings"),
        (m.list_flags, "--list-flags lists this program's flags"),
        (m.config_schema, "--config-schema prints the schema of the run files"),
    ];
    if let Some((_, what)) = commands.iter().find(|(asked, _)| *asked && o.slice_mode) {
        return Err(refuse_run(o, CLI_INVALID_PARAMS, &format!("{what} and slices nothing; give it without --slice.")));
    }
    if !m.engine_info_file.is_empty() {
        return Err(crate::cli_file_info::run_info(&m.engine_info_file, &o.printer_preset));
    }
    if m.list_presets {
        crate::cli_user_presets::set_user_preset_inputs(&o.user_presets);
        return Err(crate::cli_named_presets::run_list_presets(&m.list_printer));
    }
    // Not in C++.
    if m.config_schema {
        println!("{}", libslic3r::app_slice::json_dump_indented(&crate::run_config::schema(), 2));
        return Err(CLI_SUCCESS);
    }
    if m.list_settings {
        return Err(crate::cli_list_settings::run_list_settings());
    }
    if m.list_flags {
        return Err(crate::cli_list_flags::run_list_flags());
    }
    Ok(())
}

/// main.cpp 80-81: what every slice says first.
pub(crate) fn announce() {
    println!("libslic3r_standalone - Standalone slicing tool\nBased on BambuStudio libslic3r\n");
}

/// cli_run_steps.cpp 479-494 `plate_loop_switches`, for the engine crate.
pub(crate) fn set_plate_loop_switches(o: &CliOptions) {
    let number = |key: &str| if o.given_flag(key) { o.cli.opt_int(key) } else { 0 };
    // Seconds for Bambu Studio; the Orca engines' command lines compare milliseconds with the value as given.
    let unit = if crate::engine_choice::current().is_bambu() { 1000 } else { 1 };
    libslic3r::app_slice::cli_run_steps::set_plate_loop_switches(libslic3r::app_slice::cli_run_steps::PlateLoopSwitches {
        max_triangle_count: number("mtcpp"),
        max_slicing_time_ms: i64::from(number("mstpp")) * unit,
        strict: o.flag("strict", false),
        normative_check: o.given_flag("normative_check").then(|| o.cli.opt_bool("normative_check")),
        progress: o.progress || o.slice_mode,
    });
}

/// Lines 104-138 of `parse_startup_options`: `layout capabilities --json`, beside the `--engine` that only this program has.
pub(crate) fn layout_capabilities(args: &[String]) -> Result<(), i32> {
    let mut words: Vec<String> = Vec::new();
    let mut rest = args.iter();
    while let Some(word) = rest.next() {
        match word.as_str() {
            "--engine" | "-engine" => _ = rest.next(),
            flag if flag.starts_with("--engine=") || flag.starts_with("-engine=") => {}
            _ => words.push(word.clone()),
        }
    }
    if !crate::cli_command_line::model_step_flags_enabled() || !(words.len() >= 2 && words[0] == "layout" && words[1] == "capabilities") {
        return Ok(());
    }
    if words[2..] != ["--json"] {
        eprintln!("Usage: {} layout capabilities --json", argv0());
        // With --slice among the other words the refusal still leaves result.json. The subcommand's own --json is not a flag of
        // the slice.
        let probed = if words.get(2).is_some_and(|word| word == "--json") { &words[3..] } else { &words[2..] };
        let (mut probe, mut probe_mode) = (CliOptions::default(), ModeArgs::default());
        let _ = parse_command_line(&argv0(), probed, &mut probe, &mut probe_mode);
        if probe.slice_mode || probe.slice_given {
            write_refusal(&probe, CLI_INVALID_PARAMS, "layout capabilities takes --json and nothing else; run the slice without it.");
            return Err(CLI_INVALID_PARAMS);
        }
        return Err(1);
    }
    crate::layout_plan::install_cancellation_handler();
    Err(crate::layout_plan::run_capabilities().into())
}

/// Lines 236-253 `check_calibration_options`: whether the calibration makes its own geometry (`calib_self_geometry`).
pub(crate) fn check_calibration_options(o: &CliOptions, m: &ModeArgs) -> Result<bool, i32> {
    if !crate::cli_command_line::model_step_flags_enabled() {
        return Ok(false);
    }
    let params = crate::calib_args::build_calib_params(&m.calib).map_err(|why| refuse_run(o, CLI_INVALID_PARAMS, &why))?;
    let self_geometry = params.mode == libslic3r::calib::CalibMode::PAPattern;
    if self_geometry && !crate::engine_choice::current().is_bambu() {
        let why = "pressure_advance_pattern is not yet supported on the OrcaSlicer engine; use a tower or pressure_advance_line calib mode instead.";
        return Err(refuse_run(o, CLI_INVALID_PARAMS, why));
    }
    Ok(self_geometry)
}

/// The file of `--load-assemble-list`, empty when it is not given (cli_assemble.cpp `assemble_list_file`).
fn assemble_list_file(o: &CliOptions) -> &str {
    if o.given_flag("load_assemble_list") {
        o.cli.opt_string("load_assemble_list")
    } else {
        ""
    }
}

/// Lines 300-344 `check_assemble_input`: `--load-assemble-list` builds the plates itself; it and a project with model files after
/// it slice every plate.
pub(crate) fn check_assemble_input(o: &mut CliOptions) -> Result<(), i32> {
    if !crate::cli_command_line::model_step_flags_enabled() {
        return Ok(());
    }
    if !assemble_list_file(o).is_empty() {
        let bambu = crate::engine_choice::current().is_bambu();
        if !o.input_files.is_empty() || !bambu && !o.transforms.is_empty() {
            let why = if bambu {
                "--load-assemble-list builds the plates from its list; give no model files with it."
            } else {
                "--load-assemble-list builds the plates from its list; give no model files and no transforms with it."
            };
            return Err(refuse_run(o, CLI_INVALID_PARAMS, why));
        }
        if !o.slice_mode {
            return Err(refuse_run(o, CLI_INVALID_PARAMS, "--load-assemble-list needs --slice: it slices the list's plates into --outputdir."));
        }
        if o.slice_plate > 0 {
            emit_event(&json!({"event": "config_normalized", "tag": "AssembleListSlicesEveryPlate", "requested_plate": o.slice_plate,
                "message": format!("--load-assemble-list slices every plate of the list, as the official command line does for any input that is \
                                    not a Bambu-made 3MF; --slice {} is taken as --slice 0", o.slice_plate)}));
            o.slice_plate = 0;
        }
    } else if o.slice_mode && o.slice_plate > 0 && o.input_files.len() > 1 && classify_3mf(Path::new(&o.input_file)) == ThreeMfKind::Project {
        emit_event(&json!({"event": "config_normalized", "tag": "ProjectWithModelsSlicesEveryPlate", "requested_plate": o.slice_plate,
            "message": format!("Model files after a project 3MF: every plate is sliced, as the official command line does once a file that is not \
                                a Bambu-made 3MF is loaded; --slice {} is taken as --slice 0", o.slice_plate)}));
        o.slice_plate = 0;
    }
    Ok(())
}

/// Lines 379-393 with [`refuse_run`]: a 3MF with geometry only names no printer, and this
/// program takes its settings from the file or from `--config` (`bundle_config`), so without the settings file the
/// run is refused before anything loads: the sentence on stderr and exit 1, or in the slice mode result.json and
/// the code. Gate CLI_GEOMETRY_ONLY_3MF_REFUSAL (`=0`: the file is sliced on the engine's defaults, as before).
fn geometry_only_3mf_check(o: &CliOptions, load_settings: &[String]) -> Result<(), i32> {
    let input = Path::new(&o.input_file);
    // A run of model actions alone needs no settings: the official programs run those on the loaded model.
    let actions_only = !o.slice_mode && has_model_actions(o);
    if !o.bundle_config.is_empty()
        || !o.machine_config.is_empty()
        || o.uses_presets()
        || !load_settings.is_empty()
        || actions_only
        || !libslic3r::faithful_gate("CLI_GEOMETRY_ONLY_3MF_REFUSAL")
        || classify_3mf(input) != ThreeMfKind::GeometryOnly
    {
        return Ok(());
    }
    let mut sentence = format!(
        "{} holds geometry only, with no printer or print settings. Name the printer with --printer-preset (and \
         optionally --process-preset and --filament-preset), or give settings files with --load-settings.",
        o.input_file
    );
    // Lines 393-417 (the front end of the pin 7aff212): another app's project. This engine reads its
    // geometry only, and the binary that reads its settings is named when there is one.
    let app = if libslic3r::faithful_gate("PIN_7AFF212_CLI") { libslic3r::app_slice::other_app_project(input) } else { String::new() };
    if !app.is_empty() {
        sentence = format!(
            "{} is a project saved by {app}. This engine reads only its geometry, as Bambu Studio does: name the printer \
             to slice it for with --printer-preset",
            o.input_file
        );
        let printer_model = libslic3r::app_slice::read_zip_member(input, "Metadata/project_settings.config")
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
    Err(refuse_run(o, CLI_INVALID_PARAMS, &sentence))
}

/// What the presets and settings files of a run come to before anything loads.
pub(crate) struct InputPresets {
    /// The presets named for model files, resolved.
    pub presets: Option<crate::cli_named_presets::ResolvedPresets>,
    /// The settings files to merge; those of the presets named for a project are among them.
    pub merge: crate::cli_load_settings::MergeFlags,
    /// Whether the run merges settings files.
    pub merges: bool,
    pub project_input: bool,
    /// The folder of a project's presets, removed at the end of the run.
    pub _staged: Option<tempfile::TempDir>,
}

/// Lines 348-468 `prepare_input_presets`: the user presets, the parents of the settings files, a 3MF without a printer, the presets
/// by name, and the flags a run cannot give together.
pub(crate) fn prepare_input_presets(o: &CliOptions, request: &crate::engine_cli::SliceRequest) -> Result<InputPresets, i32> {
    let own = &request.part_b;
    let refused = |(sentence, code): (String, i32)| refuse_run(o, code, &sentence);
    crate::cli_user_presets::set_user_preset_inputs(&own.user_presets);
    crate::cli_user_presets::check_user_presets().map_err(refused)?;
    crate::cli_user_presets::refuse_unknown_parents(&crate::engine_cli::settings_files(request)).map_err(refused)?;
    geometry_only_3mf_check(o, &own.merge.load_settings)?;
    // Lines 417-445: a project takes the presets as a printer switch, through the merge of the settings files.
    let project_input = classify_3mf(&request.input) == ThreeMfKind::Project;
    let mut merge = own.merge.clone();
    let (presets, staged) = if project_input {
        (None, crate::cli_named_presets::stage_for_project(own, &mut merge).map_err(refused)?)
    } else {
        (crate::cli_named_presets::resolve_for_run(own).map_err(refused)?, None)
    };
    let merges = own.merge.given_lists
        || own.merge.uptodate.is_some()
        || own.merge.load_defaultfila.is_some()
        || request.geometry.extra_config.contains_key("filament_colour")
        || merge.preset_switch
        || own.merge.estimate_mode;
    if !o.export_3mf.is_empty() && !o.slice_mode {
        eprintln!("Error: --export-3mf needs --slice");
        return Err(1);
    }
    if let Some(why) = crate::cli_simplify::simplify_flags_refusal(&o.simplify) {
        return Err(refuse_run(o, CLI_INVALID_PARAMS, why));
    }
    if o.arrange_forced() && !o.slice_mode {
        eprintln!("Error: --arrange needs --slice (the official CLI arranges inside its plate loop)");
        return Err(1);
    }
    if o.slice_mode && o.plate_id > 0 {
        return Err(refuse_run(o, CLI_INVALID_PARAMS, "--plate and --slice are mutually exclusive; use --slice N for plate N"));
    }
    Ok(InputPresets { presets, merge, merges, project_input, _staged: staged })
}

/// Lines 470-505 `run_layout_commands`, for a call with `--layout-plan` or `--layout`: its exit code.
pub(crate) fn run_layout_commands(o: &CliOptions, m: &ModeArgs) -> i32 {
    let why = match (m.layout_plan_mode, !m.layout_json_file.is_empty()) {
        (true, true) if o.slice_mode => "--layout-plan and --layout are mutually exclusive; give one of them",
        (true, true) => "--layout-plan and --layout are mutually exclusive",
        (true, false) if o.slice_mode => "--layout-plan arranges the input's objects and slices nothing; give it without --slice.",
        (true, false) => return crate::cli_layout_command::run_layout_plan_command(&o.input_file).into(),
        _ if o.slice_mode => "--layout arranges the model files and slices nothing; give it without --slice.",
        _ => return crate::cli_layout_command::run_layout_command(&m.layout_json_file).into(),
    };
    refuse_run(o, CLI_INVALID_PARAMS, why)
}

/// Lines 507-541 `check_slice_input`: a slice needs a model file, and a calibration that makes its own geometry a project.
pub(crate) fn check_slice_input(o: &CliOptions, calib_self_geometry: bool) -> Result<(), i32> {
    let why = if calib_self_geometry {
        // The loader's own test, the final extension.
        if o.input_file.to_ascii_lowercase().ends_with(".3mf") {
            return Ok(());
        }
        "pressure_advance_pattern requires a .3mf --input for its printer/filament config (it discards the model geometry but reads the \
         embedded config + plate setup; a profile bundle or STL is not sufficient)"
    } else {
        if !o.input_file.is_empty() || !assemble_list_file(o).is_empty() {
            return Ok(());
        }
        "No input file specified"
    };
    if o.slice_mode {
        return Err(refuse_run(o, CLI_INVALID_PARAMS, why));
    }
    eprintln!("Error: {why}\n");
    print_usage(o);
    Err(1)
}
