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
    if o.verbose {
        let _ = env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info")).try_init();
    }
}

/// Lines 262-307 `run_information_commands`: the commands that print one JSON document and slice nothing. With `--slice` they
/// are refused, so a run with `--slice` never ends without slicing or result.json. `Ok` when there is none.
pub(crate) fn run_information_commands(o: &CliOptions, m: &ModeArgs) -> Result<(), i32> {
    let commands = [
        (!m.engine_info_file.is_empty(), "--engine-info describes a file"),
        (m.list_presets, "--list-presets lists this engine's presets"),
        (m.list_settings, "--list-settings lists this engine's settings"),
        (m.list_flags, "--list-flags lists this program's flags"),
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
    if m.list_settings {
        return Err(crate::cli_list_settings::run_list_settings());
    }
    if m.list_flags {
        return Err(crate::cli_list_flags::run_list_flags());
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
