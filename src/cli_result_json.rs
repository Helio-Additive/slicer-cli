//! Which files of a run its result.json must not be written over (cli_result_json.cpp:140-182, 213-275). The file itself is
//! written by the engine's crate (`libslic3r::app_slice::write_result_json`).

use crate::cli_command_line::{command_line_files, file_options};
use crate::cli_model_load::loader_side_files;
use crate::cli_options::{CliOptions, ModeArgs};
use crate::cli_user_presets::{set_user_preset_inputs, user_preset_files, user_preset_files_of_run};
use libslic3r::app_slice::{ReadByRun, READ_BY_RUN};
use libslic3r::config::{ConfigOptionResolver, ConfigOptionStrings};

/// What the command line names for the run to read.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RunInputs {
    pub(crate) input_files: Vec<String>,
    /// The input files and the files of the options.
    pub(crate) named: Vec<String>,
}

impl RunInputs {
    /// The options' part of lines 155-182 `named_input_files`.
    pub(crate) fn of(o: &CliOptions) -> Self {
        Self { input_files: o.input_files.clone(), named: files_of_options(o) }
    }

    /// Lines 155-182 `named_input_files`.
    fn named_input_files(&self) -> Vec<String> {
        let mut inputs = self.named.clone();
        inputs.extend(crate::cli_assemble::sources());
        inputs.extend(user_preset_files_of_run());
        inputs
    }

    /// The same with the files the loaders read beside the models (an OBJ's mtllib file and its textures): the user's files too, named only
    /// inside the model (cli_slice_export.cpp:592-609 and lines 233-248).
    pub(crate) fn read_by_run(&self) -> Vec<String> {
        let mut inputs = self.named_input_files();
        inputs.extend(self.input_files.iter().flat_map(|file| loader_side_files(file, true)));
        inputs.extend(crate::cli_assemble::sources().iter().flat_map(|file| loader_side_files(file, false)));
        inputs
    }
}

fn files_of_options(o: &CliOptions) -> Vec<String> {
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
    inputs
}

/// Lines 233-275: what the run reads, for the writer of result.json. A command line that was refused before it was all `parsed`
/// names files that are not in the options, so its own words are read too.
pub(crate) fn note_files_read(o: &CliOptions, m: &ModeArgs, words: &[String], parsed: bool) {
    if parsed {
        set_user_preset_inputs(&o.user_presets);
    }
    let inputs = RunInputs::of(o);
    let of_modes: Vec<String> = [&m.layout_json_file, &m.engine_info_file].into_iter().filter(|file| !file.is_empty()).cloned().collect();
    let words = if parsed { Vec::new() } else { words.to_vec() };
    let read = move || {
        let files = inputs.read_by_run().into_iter().chain(of_modes.iter().cloned());
        let mut read: Vec<ReadByRun> = files.map(|path| ReadByRun { why: format!(" is the input file '{path}'"), path }).collect();
        if !parsed {
            let files = command_line_files(&words, &|folder| user_preset_files(&[folder.to_owned()]));
            let side = files.models.iter().flat_map(|file| loader_side_files(file, true)).collect::<Vec<_>>();
            let named = files.named.into_iter().chain(files.models).chain(side);
            read.extend(named.map(|path| ReadByRun { why: format!(" is named on the command line ('{path}')"), path }));
        }
        read
    };
    *READ_BY_RUN.lock().unwrap_or_else(|poisoned| poisoned.into_inner()) = Some(Box::new(read));
}
