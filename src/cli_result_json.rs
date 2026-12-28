//! Which files of a run its result.json must not be written over (cli_result_json.cpp:140-182, 213-275). The file itself is
//! written by the engine's crate (`libslic3r::app_slice::write_result_json`).

use crate::cli_command_line::{command_line_files, file_options};
use crate::cli_options::{CliOptions, ModeArgs};
use crate::cli_user_presets::{set_user_preset_inputs, user_preset_files, user_preset_files_of_run};
use libslic3r::app_slice::{ReadByRun, READ_BY_RUN};
use libslic3r::config::{ConfigOptionResolver, ConfigOptionStrings};

/// Lines 155-182 `named_input_files`: the files the command line names for the run to read.
///
/// PARTIAL: the files that a model names (`model_side_files`, for an OBJ) and those of an assemble list are not among them: this
/// program loads neither yet.
pub(crate) fn named_input_files(o: &CliOptions) -> Vec<String> {
    let mut inputs = o.input_files.clone();
    inputs.extend([&o.machine_config, &o.filament_config, &o.process_config, &o.bundle_config].into_iter().filter(|file| !file.is_empty()).cloned());
    for (key, is_list) in file_options().filter(|(key, _)| o.given_flag(key)) {
        if is_list {
            let files = o.cli.option(key).and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionStrings>());
            inputs.extend(files.into_iter().flat_map(|files| &files.values).filter(|file| !file.is_empty()).cloned());
        } else {
            inputs.extend(Some(o.cli.opt_string(key).to_owned()).filter(|file| !file.is_empty()));
        }
    }
    inputs.extend(user_preset_files_of_run());
    inputs
}

/// Lines 233-275: what the run reads, for the writer of result.json. A command line that was refused before it was all `parsed`
/// names files that are not in the options, so its own words are read too.
pub(crate) fn note_files_read(o: &CliOptions, m: &ModeArgs, words: &[String], parsed: bool) {
    if parsed {
        set_user_preset_inputs(&o.user_presets);
    }
    let mut files = named_input_files(o);
    files.extend([&m.layout_json_file, &m.engine_info_file].into_iter().filter(|file| !file.is_empty()).cloned());
    let mut read: Vec<ReadByRun> = files.into_iter().map(|path| ReadByRun { why: format!(" is the input file '{path}'"), path }).collect();
    if !parsed {
        let files = command_line_files(words, &|folder| user_preset_files(&[folder.to_owned()]));
        read.extend(files.named.into_iter().chain(files.models).map(|path| ReadByRun { why: format!(" is named on the command line ('{path}')"), path }));
    }
    *READ_BY_RUN.lock().unwrap_or_else(|poisoned| poisoned.into_inner()) = read;
}
