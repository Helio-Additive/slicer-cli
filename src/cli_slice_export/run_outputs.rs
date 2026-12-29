//! src/cli_slice_export.cpp:420-709: every file this run writes, checked before the run writes any of them. No two of them
//! may be one file, and none may be a file the run reads.

use std::ops::Range;
use std::path::{Component, Path, PathBuf};

use libslic3r::app_slice::run_exports::{RunExports, RunStopped};
use libslic3r::app_slice::{cli_error_sentence, emit_event, write_result_json};
use libslic3r::model::Model;
use libslic3r::utils::CLI_INVALID_PARAMS;
use serde_json::json;

use super::Exports;
use crate::cli_run_steps::model_actions::ModelAction;

/// cli_slice_export.hpp `RunOutput`.
#[derive(Clone)]
pub(super) struct RunOutput {
    /// The flag that names it, with its value; empty for the run's own files.
    flag: String,
    path: PathBuf,
    /// How a sentence names the file, and how it says that another path is it.
    what: String,
    is_what: String,
    /// A folder the run writes into (`--export-slicedata`).
    folder: bool,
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

/// Whether a path is below a folder: `Same`, or `OnlyByCase` where the names differ by letter case.
fn inside(path: &Path, folder: &Path) -> Meet {
    let (path, folder) = (key(path), key(folder) + "/");
    if path.starts_with(&folder) {
        Meet::Same
    } else if path.to_ascii_lowercase().starts_with(&folder.to_ascii_lowercase()) {
        Meet::OnlyByCase
    } else {
        Meet::Apart
    }
}

/// How two outputs meet.
fn outputs_meet(a: &RunOutput, b: &RunOutput) -> Meet {
    let (folder, other) = match (a.folder, b.folder) {
        // The plate folders of `--export-slicedata`, one for each plate.
        (true, true) => return Meet::Apart,
        (false, false) => return meet(&a.path, &b.path),
        (true, false) => (a, b),
        (false, true) => (b, a),
    };
    match meet(&other.path, &folder.path) {
        Meet::Apart => inside(&other.path, &folder.path),
        met => met,
    }
}

impl Exports<'_> {
    /// cli_slice_export.cpp:420-541 `collect_run_outputs`, and where those stand that the actions before `--slice` write.
    /// `after_slice_actions_only`: these have written theirs already.
    pub(super) fn collect_run_outputs(&self, model: &Model, plates: &[i32], after_slice_actions_only: bool) -> (Vec<RunOutput>, Range<usize>) {
        let mut outputs = Vec::new();
        let mut before_slice = 0..0;
        let mut add = |flag: String, path: PathBuf, what: String, stl: bool| outputs.push(RunOutput { flag, path, is_what: what.clone(), what, stl, folder: false });
        // The outputs a flag names come first: a clash is told from that flag.
        if let Some(name) = &self.options.export_3mf {
            add(format!("--export-3mf {name}"), self.in_outdir(name), format!("the project --export-3mf {name} writes"), false);
        }
        let first_action = usize::from(self.options.export_3mf.is_some());
        let mut written_before = 0;
        for action in self.options.model_actions.iter().filter(|action| action.after_slice() || !after_slice_actions_only) {
            let export = match action {
                ModelAction::Info { .. } => continue,
                ModelAction::Settings { file, after_slice } => {
                    if !file.is_empty() {
                        add(format!("--export-settings {file}"), file.into(), format!("the file --export-settings {file} writes"), false);
                        written_before += usize::from(!after_slice);
                    }
                    continue;
                }
                ModelAction::Stl(export) => export,
            };
            let flag = export.flag();
            for (at, object) in model.objects.iter().enumerate() {
                let file = export.object_stl_file(object, at + 1, &self.outputdir());
                let what = format!("the object STL file {file} {flag} writes");
                add(flag.clone(), file.into(), what, true);
            }
            written_before += if export.after_slice { 0 } else { model.objects.len() };
        }
        if self.request.slice_plate.is_some() {
            before_slice = first_action..first_action + written_before;
        }
        if self.actions_only() {
            return (outputs, before_slice);
        }
        if self.request.slice_plate.is_none() {
            let output = self.request.output.to_string_lossy();
            if !output.is_empty() {
                add(format!("-o {output}"), self.request.output.clone(), format!("the G-code -o {output} writes"), false);
            }
            return (outputs, before_slice);
        }
        for &plate in plates {
            if let Some(folder) = Self::slicedata_dir(&self.options.export_slicedata, plate) {
                outputs.push(RunOutput {
                    flag: format!("--export-slicedata {folder}"),
                    what: format!("the folder --export-slicedata writes ({folder})"),
                    is_what: format!("inside the folder --export-slicedata writes ({folder})"),
                    path: folder.into(),
                    stl: false,
                    folder: true,
                });
            }
        }
        let mut add = |name: String, what: String| {
            outputs.push(RunOutput { flag: String::new(), path: self.outdir.join(name), is_what: what.clone(), what, stl: false, folder: false })
        };
        add("result.json".to_owned(), "the run's own result.json in --outputdir".to_owned());
        for plate in plates {
            let name = format!("plate_{plate}.gcode");
            add(name.clone(), format!("the run's own {name} in --outputdir"));
            if self.options.export_statistics {
                // `gcode_statistics_path` (GCodeStatistics.cpp:185-188 of OrcaSlicer)
                let name = format!("plate_{plate}.statistics.json");
                add(name.clone(), format!("the {name} --export-statistics writes in --outputdir"));
            }
        }
        (outputs, before_slice)
    }

    /// cli_slice_export.cpp:594-709 `check_run_outputs` of the plates the run slices, with the refusal in result.json.
    pub(super) fn check_run_outputs(&self, model: &Model) -> Result<(), RunStopped> {
        let outputs = self.collect_run_outputs(model, &self.plates, false).0;
        self.check_outputs(&outputs, &self.plates).map_err(|sentence| {
            if let Some(plate) = self.request.slice_plate {
                let error_string = format!("{} {sentence}", cli_error_sentence(CLI_INVALID_PARAMS));
                let _ = write_result_json(&self.outdir, CLI_INVALID_PARAMS, plate, &error_string, &[], 0, 0);
            }
            RunStopped { code: CLI_INVALID_PARAMS, result: None }
        })
    }

    /// The same with `detail`: the sentence of the refusal is said, and result.json is left to the caller.
    pub(super) fn check_outputs(&self, outputs: &[RunOutput], plates: &[i32]) -> Result<(), String> {
        let Some((tag, sentence)) = self.first_clash(outputs, plates) else { return Ok(()) };
        eprintln!("Error: {sentence}");
        emit_event(&json!({"event": "input_error", "tag": tag, "message": sentence}));
        Err(sentence)
    }

    /// The tag and the sentence of the first output that is a file the run reads, or another output.
    pub(super) fn first_clash(&self, outputs: &[RunOutput], plates: &[i32]) -> Option<(&'static str, String)> {
        let inputs: Vec<PathBuf> = self.options.inputs.read_by_run().into_iter().map(PathBuf::from).collect();
        for out in outputs {
            let hit = |input: &&PathBuf| match out.folder {
                false => out.path.exists() && equivalent(&out.path, input),
                // the files of a plate's folder: any input in it
                true => out.path.exists() && input.exists() && inside(input, &out.path) != Meet::Apart,
            };
            let Some(input) = inputs.iter().find(hit) else { continue };
            let input = input.display();
            return Some(("ExportOverwritesInput", match out.flag.as_str() {
                "" => format!("--slice would overwrite the input file '{input}' with {}; choose another --outputdir.", out.what),
                flag => {
                    let who = if flag.starts_with("--export-3mf ") { "--export-3mf" } else { flag };
                    format!("{who} would overwrite the input file '{input}'; give it another name.")
                }
            }));
        }
        // --export-slicedata into the folder --load-slicedata reads, or one inside the other.
        for &plate in plates {
            let folders = self.slice_data_folders(plate);
            let (Some(out_dir), Some(in_dir)) = (folders.export, folders.load) else { continue };
            let (out_path, in_path) = (Path::new(&out_dir), Path::new(&in_dir));
            if [meet(out_path, in_path), inside(out_path, in_path), inside(in_path, out_path)].iter().any(|met| *met != Meet::Apart) {
                return Some(("ExportOverwritesInput", format!(
                    "--export-slicedata {out_dir} would overwrite the folder --load-slicedata {in_dir} reads; give it another folder."
                )));
            }
        }
        for (i, a) in outputs.iter().enumerate() {
            for b in &outputs[i + 1..] {
                // Two of the run's own files never clash, nor do the files of one flag.
                if a.flag.is_empty() || a.flag == b.flag {
                    continue;
                }
                let met = outputs_meet(a, b);
                if met == Meet::Apart {
                    continue;
                }
                if a.stl && b.stl {
                    // --export-stl and --export-stls into one folder: the later one would replace the files of the earlier.
                    let by_case = if met == Meet::Same { "" } else { " (the names differ only by letter case)" };
                    let file = b.path.to_string_lossy().replace(std::path::MAIN_SEPARATOR, "/");
                    return Some(("ExportNameTaken", format!(
                        "{} and {} write the same object STL file {file}{by_case}; give --export-stls another folder.", a.flag, b.flag
                    )));
                }
                return Some(("ExportNameTaken", match (a.folder, met) {
                    // a folder that would hold one of the run's own files
                    (true, Meet::Same) => format!("{} holds {}; choose another folder.", a.flag, b.what),
                    (true, _) => format!("{} differs only by letter case from {}; choose another folder.", a.flag, b.what),
                    (false, Meet::Same) => format!("{} is {}; choose another name.", a.flag, b.is_what),
                    (false, _) => format!("{} differs only by letter case from {}; choose another name.", a.flag, b.what),
                }));
            }
        }
        None
    }
}
