//! src/cli_run_steps.cpp:29-122, 385-480 and 700-722: the actions on the run's model, `--export-settings`, `--info`,
//! `--export-stl` and `--export-stls`.

use std::fs::OpenOptions;
use std::hash::{BuildHasher, RandomState};
use std::path::{Path, PathBuf};

use libslic3r::app_slice::emit_event;
use libslic3r::config::ConfigBase;
use libslic3r::model::{Model, ModelObject};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::triangle_mesh::its_write_stl_binary_its::its_write_stl_binary;
use libslic3r::utils::CLI_INVALID_PARAMS;
use serde_json::json;

use crate::cli_options::CliOptions;

/// `CLI_EXPORT_STL_ERROR` (Utils.hpp).
pub(crate) const CLI_EXPORT_STL_ERROR: i32 = -11;

/// One action on the model (`run_model_actions`, cli_run_steps.cpp:434-480).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ModelAction {
    /// `--info`: what each object is, on stdout (BambuStudio.cpp 6371-6376; OrcaSlicer.cpp 5504-5509).
    Info { after_slice: bool },
    Stl(StlExport),
    /// `--export-settings FILE`: the run's settings as one file (BambuStudio.cpp 6366-6370; OrcaSlicer.cpp 5499-5503).
    Settings { file: String, after_slice: bool },
}

impl ModelAction {
    /// The action `at` of the command line, when it is one on the model. Every --export-stls reads the one folder the option holds.
    pub(crate) fn of(o: &CliOptions, at: usize) -> Option<Self> {
        // The actions run in the order of the command line, whatever a switch says (cli_run_steps.cpp:395-478).
        let after_slice = o.actions.iter().position(|action| action == "slice").is_some_and(|slice| at > slice);
        match o.actions[at].as_str() {
            "info" => Some(Self::Info { after_slice }),
            "export_settings" => Some(Self::Settings { file: o.cli.opt_string("export_settings").clone(), after_slice }),
            "export_stl" => Some(Self::Stl(StlExport { dir: String::new(), names_folder: false, after_slice })),
            "export_stls" => Some(Self::Stl(StlExport { dir: o.cli.opt_string("export_stls").clone(), names_folder: true, after_slice })),
            _ => None,
        }
    }

    /// It stands behind `--slice`: it runs once every plate has sliced (`ActionPhase::AfterSlice`).
    pub(crate) fn after_slice(&self) -> bool {
        match self {
            Self::Info { after_slice } | Self::Settings { after_slice, .. } | Self::Stl(StlExport { after_slice, .. }) => *after_slice,
        }
    }

    /// The step of `run_model_actions`; `settings` are the run's. The error is its code and sentence.
    pub(crate) fn run(&self, model: &mut Model, settings: &DynamicPrintConfig, outputdir: &str) -> Result<(), (i32, String)> {
        match self {
            Self::Settings { file, .. } => return export_settings(settings, file),
            Self::Info { .. } => {
                model.add_default_instances();
                model.print_info();
            }
            Self::Stl(export) => {
                model.add_default_instances();
                export.export_stls(model, outputdir).map_err(|path| (CLI_EXPORT_STL_ERROR, format!("Writing {path} failed")))?;
            }
        }
        Ok(())
    }
}

/// cli_run_steps.cpp:443-459
fn export_settings(settings: &DynamicPrintConfig, file: &str) -> Result<(), (i32, String)> {
    let engine = crate::engine_choice::current();
    // OrcaSlicer from 2.5 writes the settings to stdout for "-" (OrcaSlicer.cpp 1485 and 6346 at f92a7c0). This program prints its
    // events and progress on stdout, so it asks for a file.
    if engine.name == "orca" && file == "-" {
        let why = "--export-settings - writes the settings to stdout in OrcaSlicer's own command line. This binary prints its events on \
                   stdout: give a file name, and read the file.";
        return Err((CLI_INVALID_PARAMS, why.to_owned()));
    }
    // A file that cannot be written is only logged there (ConfigBase::save_to_json, Config.cpp).
    let _ = settings.save_to_json(file, "project_settings", "project", engine.engine.app_version());
    emit_event(&json!({"event": "export", "tag": "SettingsExported", "path": file, "message": format!("Exported the settings as {file}")}));
    Ok(())
}

/// `model_actions_only`: the run has actions on the model and no `--slice`.
pub(crate) fn has_model_actions(o: &CliOptions) -> bool {
    (0..o.actions.len()).any(|at| ModelAction::of(o, at).is_some())
}

/// One `--export-stl` or `--export-stls DIR`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StlExport {
    /// The folder of `--export-stls`; empty for `--export-stl`.
    pub dir: String,
    /// `--export-stls`
    pub names_folder: bool,
    /// It stands behind `--slice`: it runs once every plate has sliced (`ActionPhase::AfterSlice`).
    pub after_slice: bool,
}

impl StlExport {
    /// The flag as a refusal names it (cli_slice_export.cpp:452).
    pub(crate) fn flag(&self) -> String {
        if self.names_folder {
            format!("--export-stls {}", self.dir)
        } else {
            "--export-stl".to_owned()
        }
    }

    /// The folder of the files: `--export-stls`, or "<outputdir>/stl", or "stl".
    fn folder(&self, outputdir: &str) -> String {
        match (self.dir.as_str(), outputdir) {
            ("", "") => "stl".to_owned(),
            ("", outputdir) => format!("{outputdir}/stl"),
            (dir, _) => dir.to_owned(),
        }
    }

    /// cli_run_steps.cpp:703-720 `object_stl_file`: "<dir>/obj_<n>_<name>.stl", numbered from 1 in model order. Makes no folder.
    pub(crate) fn object_stl_file(&self, object: &ModelObject, index: usize, outputdir: &str) -> String {
        let name = if object.name.is_empty() { &object.input_file } else { &object.name };
        let ext = if name.ends_with(".stl") { "" } else { ".stl" };
        format!("{}/obj_{index}_{name}{ext}", self.folder(outputdir))
    }

    /// cli_run_steps.cpp:54-122 `export_stls` (BambuStudio.cpp 6387-6401; OrcaSlicer.cpp 5520-5534): one STL per object. The error is the path that could not be written.
    fn export_stls(&self, model: &Model, outputdir: &str) -> Result<(), String> {
        for (at, object) in model.objects.iter().enumerate() {
            let path = self.object_stl_file(object, at + 1, outputdir);
            // cli_run_steps.cpp:39-51 `object_stl_path`: the whole folder is made.
            let _ = std::fs::create_dir_all(self.folder(outputdir));
            write_stl(object, Path::new(&path)).ok_or_else(|| path.clone())?;
            emit_event(&json!({"event": "export", "tag": "StlExported", "path": path, "message": format!("Exported {} as {path}", object.name)}));
        }
        Ok(())
    }
}

/// The mesh of an object into its STL file. It goes to a file next to the target first, and replaces the target only when it
/// holds the whole mesh: 84 bytes of header and count, and 50 bytes for each facet.
fn write_stl(object: &ModelObject, path: &Path) -> Option<()> {
    // A target that exists must open for writing, or it would keep its old geometry.
    if path.exists() {
        OpenOptions::new().append(true).open(path).ok()?;
    }
    let mesh = object.mesh();
    let expected = 84 + 50 * mesh.its.indices.len() as u64;
    let part = staging_file(path)?;
    let written = its_write_stl_binary(&part.to_string_lossy(), "", &mesh.its)
        && std::fs::metadata(&part).is_ok_and(|file| file.len() == expected)
        && std::fs::rename(&part, path).is_ok();
    if !written {
        let _ = std::fs::remove_file(&part);
        return None;
    }
    Some(())
}

/// The staging file is this run's own: a name with a random part, created only where the name is free, so it never takes a file
/// someone else keeps beside the target.
fn staging_file(path: &Path) -> Option<PathBuf> {
    let name = path.file_name()?.to_string_lossy();
    (0..16).find_map(|attempt| {
        let random = RandomState::new().hash_one(attempt) & 0xffff_ffff_ffff;
        let candidate = path.with_file_name(format!("{name}.{random:012x}.writing"));
        OpenOptions::new().write(true).create_new(true).open(&candidate).ok().map(|_| candidate)
    })
}
