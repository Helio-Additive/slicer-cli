//! src/cli_slice_export.cpp:420-709: every file this run writes, checked before the run writes any of them. No two of them
//! may be one file, and none may be a file the run reads.

use std::path::{Component, Path, PathBuf};

use libslic3r::app_slice::run_exports::RunExports;
use libslic3r::app_slice::{cli_error_sentence, emit_event, write_result_json};
use libslic3r::model::Model;
use libslic3r::utils::CLI_INVALID_PARAMS;
use serde_json::json;

use super::Exports;

/// cli_slice_export.hpp `RunOutput`.
struct RunOutput {
    /// The flag that names it, with its value; empty for the run's own files.
    flag: String,
    path: PathBuf,
    /// How a sentence names the file.
    what: String,
    /// An object's STL file.
    stl: bool,
}

/// How two paths meet.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Meet {
    Apart,
    /// One name, or two names of one file.
    Same,
    /// Names that differ only by letter case.
    OnlyByCase,
}

/// `fs::equivalent`: two existing names of one file.
fn equivalent(a: &Path, b: &Path) -> bool {
    same_file::is_same_file(a, b).unwrap_or(false)
}

/// `path::lexically_normal`.
fn lexically_normal(path: &Path) -> PathBuf {
    let mut normal = PathBuf::new();
    for part in path.components() {
        match part {
            Component::CurDir => {}
            Component::ParentDir if matches!(normal.components().next_back(), Some(Component::Normal(_))) => {
                normal.pop();
            }
            Component::ParentDir if normal.has_root() => {}
            part => normal.push(part),
        }
    }
    normal
}

/// The name a path is compared by: its links followed, also where the last one's target does not exist yet.
fn key(path: &Path) -> String {
    let mut at = std::path::absolute(path).unwrap_or_else(|_| path.to_path_buf());
    for _ in 0..40 {
        let Ok(link) = std::fs::read_link(&at) else { break };
        at = if link.is_absolute() { link } else { at.parent().unwrap_or(Path::new("")).join(link) };
    }
    // `weakly_canonical`: the part that exists resolved, the rest as written.
    let resolved = at.ancestors().find_map(|existing| Some(existing.canonicalize().ok()?.join(at.strip_prefix(existing).ok()?)));
    lexically_normal(&resolved.unwrap_or(at)).to_string_lossy().replace(std::path::MAIN_SEPARATOR, "/")
}

fn meet(a: &Path, b: &Path) -> Meet {
    if equivalent(a, b) {
        return Meet::Same;
    }
    let (a, b) = (key(a), key(b));
    if a == b {
        Meet::Same
    } else if a.to_ascii_lowercase() == b.to_ascii_lowercase() {
        Meet::OnlyByCase
    } else {
        Meet::Apart
    }
}

impl Exports<'_> {
    /// cli_slice_export.cpp:420-541 `collect_run_outputs`.
    fn collect_run_outputs(&self, model: &Model) -> Vec<RunOutput> {
        let mut outputs = Vec::new();
        let mut add = |flag: String, path: PathBuf, what: String, stl: bool| outputs.push(RunOutput { flag, path, what, stl });
        // The outputs a flag names come first: a clash is told from that flag.
        if let Some(name) = &self.options.export_3mf {
            add(format!("--export-3mf {name}"), self.in_outdir(name), format!("the project --export-3mf {name} writes"), false);
        }
        for export in &self.options.stl_exports {
            let flag = export.flag();
            for (at, object) in model.objects.iter().enumerate() {
                let file = export.object_stl_file(object, at + 1, &self.outputdir());
                let what = format!("the object STL file {file} {flag} writes");
                add(flag.clone(), file.into(), what, true);
            }
        }
        if self.actions_only() {
            return outputs;
        }
        add(String::new(), self.outdir.join("result.json"), "the run's own result.json in --outputdir".to_owned(), false);
        for plate in &self.plates {
            let name = format!("plate_{plate}.gcode");
            add(String::new(), self.outdir.join(&name), format!("the run's own {name} in --outputdir"), false);
        }
        outputs
    }

    /// cli_result_json.cpp:159-182 `named_input_files`, and the files the loaders read beside the models
    /// (cli_model_load.cpp:666-722: none for the STL and 3MF files this program reads).
    fn named_input_files(&self) -> Vec<PathBuf> {
        let request = self.request;
        std::iter::once(&request.input).chain(&request.more_inputs).chain(&request.config).cloned().collect()
    }

    /// cli_slice_export.cpp:594-709 `check_run_outputs`. The error is the run's code, its refusal reported.
    pub(super) fn check_run_outputs(&self, model: &Model) -> Result<(), i32> {
        let outputs = self.collect_run_outputs(model);
        let inputs = self.named_input_files();
        for out in &outputs {
            let Some(input) = inputs.iter().find(|input| out.path.exists() && equivalent(&out.path, input)) else { continue };
            let input = input.display();
            return Err(self.refuse("ExportOverwritesInput", &match out.flag.as_str() {
                "" => format!("--slice would overwrite the input file '{input}' with {}; choose another --outputdir.", out.what),
                flag => {
                    let who = if flag.starts_with("--export-3mf ") { "--export-3mf" } else { flag };
                    format!("{who} would overwrite the input file '{input}'; give it another name.")
                }
            }));
        }
        for (i, a) in outputs.iter().enumerate() {
            for b in &outputs[i + 1..] {
                // Two of the run's own files never clash, nor do the files of one flag.
                if a.flag.is_empty() || a.flag == b.flag {
                    continue;
                }
                let met = meet(&a.path, &b.path);
                let how = match met {
                    Meet::Apart => continue,
                    Meet::Same => "is",
                    Meet::OnlyByCase => "differs only by letter case from",
                };
                if a.stl && b.stl {
                    // --export-stl and --export-stls into one folder: the later one would replace the files of the earlier.
                    let by_case = if met == Meet::Same { "" } else { " (the names differ only by letter case)" };
                    let file = b.path.to_string_lossy().replace(std::path::MAIN_SEPARATOR, "/");
                    return Err(self.refuse("ExportNameTaken", &format!(
                        "{} and {} write the same object STL file {file}{by_case}; give --export-stls another folder.", a.flag, b.flag
                    )));
                }
                return Err(self.refuse("ExportNameTaken", &format!("{} {how} {}; choose another name.", a.flag, b.what)));
            }
        }
        Ok(())
    }

    fn refuse(&self, tag: &str, sentence: &str) -> i32 {
        let error_string = format!("{} {sentence}", cli_error_sentence(CLI_INVALID_PARAMS));
        if !self.actions_only() {
            let _ = write_result_json(&self.outdir, CLI_INVALID_PARAMS, self.request.slice_plate.unwrap_or(0), &error_string, &[], 0, 0);
        }
        // A `--slice` run checks its outputs twice, and both say it: `PreparedPlate::outputs_ok` (cli_slice_plate.cpp:585) and
        // `run_slice_mode` (cli_slice_run.cpp:463).
        for _ in 0..if self.actions_only() { 1 } else { 2 } {
            eprintln!("Error: {sentence}");
            emit_event(&json!({"event": "input_error", "tag": tag, "message": sentence}));
        }
        CLI_INVALID_PARAMS
    }
}
