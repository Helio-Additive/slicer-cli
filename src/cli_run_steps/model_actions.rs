//! src/cli_run_steps.cpp:29-122, 385-480 and 700-722: the actions on the run's model that write a file, `--export-stl` and
//! `--export-stls`.

use std::fs::OpenOptions;
use std::hash::{BuildHasher, RandomState};
use std::path::{Path, PathBuf};

use libslic3r::app_slice::emit_event;
use libslic3r::model::{Model, ModelObject};
use libslic3r::triangle_mesh::its_write_stl_binary_its::its_write_stl_binary;
use serde_json::json;

/// `CLI_EXPORT_STL_ERROR` (Utils.hpp).
pub(crate) const CLI_EXPORT_STL_ERROR: i32 = -11;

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

    /// The step of `run_model_actions` (cli_run_steps.cpp:464-475, BambuStudio.cpp 6387-6401; OrcaSlicer.cpp 5520-5534). The
    /// error is the sentence.
    pub(crate) fn run(&self, model: &mut Model, outputdir: &str) -> Result<(), String> {
        model.add_default_instances();
        self.export_stls(model, outputdir).map_err(|path| format!("Writing {path} failed"))
    }

    /// cli_run_steps.cpp:54-122 `export_stls`: one STL per object. The error is the path that could not be written.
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
