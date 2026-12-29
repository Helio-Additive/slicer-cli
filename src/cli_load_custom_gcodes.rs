//! `--load-custom-gcodes`: `apply_custom_gcodes` of `src/cli_load_settings.cpp` (3373-3401), the part of that flag.
use std::path::Path;

use libslic3r::app_slice::run_steps::RunStepRefusal;
use libslic3r::custom_g_code::Info;
use libslic3r::model::Model;
use libslic3r::utils::{CLI_CONFIG_FILE_ERROR, CLI_FILE_NOTFOUND};

/// The pauses, colour changes and lines of the file `file` for the plate the run slices, in place of what the project has.
pub(crate) fn apply_custom_gcodes(file: &str, plate_to_slice: i32, model: &mut Model) -> Result<(), RunStepRefusal> {
    if !Path::new(file).exists() {
        return Err(RunStepRefusal::new(CLI_FILE_NOTFOUND, format!("--load-custom-gcodes: cannot find {file}; check the file's path")));
    }
    let plate_id = if plate_to_slice == 0 { 0 } else { plate_to_slice - 1 };
    let info = Info::from_json_file(&std::fs::read(file).unwrap_or_default())
        .map_err(|what| RunStepRefusal::new(CLI_CONFIG_FILE_ERROR, format!("--load-custom-gcodes: reading {file} failed: {what}")))?;
    model.plates_custom_gcodes = [(plate_id, info)].into();
    Ok(())
}
