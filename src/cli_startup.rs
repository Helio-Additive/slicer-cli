//! The steps of a run before anything loads (cli_startup.cpp). A step that ends the run says why and gives the code as `Err`.

use crate::cli_command_line::{help, parse_command_line, ParseRefusal};
use crate::cli_options::{CliOptions, ModeArgs};
use crate::engine_cli::{engine_resources_line, CLI_INVALID_PARAMS, CLI_SUCCESS, PROGRAM};
use libslic3r::app_slice::{cli_error_sentence, write_result_json};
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
    // --list-presets comes here in C++; nothing carries it out yet, so it goes on to its refusal.
    if m.list_presets {
        return Ok(());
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

/// Lines 453-456.
pub(crate) fn check_export_options(o: &CliOptions) -> Result<(), i32> {
    if !o.export_3mf.is_empty() && !o.slice_mode {
        eprintln!("Error: --export-3mf needs --slice");
        return Err(1);
    }
    Ok(())
}

/// Lines 500-541 `check_slice_input`: a slice needs a model file.
pub(crate) fn check_slice_input(o: &CliOptions) -> Result<(), i32> {
    if !o.input_file.is_empty() {
        return Ok(());
    }
    if o.slice_mode {
        return Err(refuse_run(o, CLI_INVALID_PARAMS, "No input file specified"));
    }
    eprintln!("Error: No input file specified\n");
    print_usage(o);
    Err(1)
}
