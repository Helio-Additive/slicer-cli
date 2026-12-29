//! What a run hands to the front end's own exports: `--export-3mf`, the object STL files, the slice data and the
//! statistics. The steps stand where src/cli_slice_run.cpp and src/cli_plate_print.cpp run them; what each one writes is the
//! front end's (`src/cli_slice_export.rs`, `src/cli_plate_report.rs`).

use std::path::Path;
use std::sync::Arc;

use anyhow::Result;
use serde_json::json;

use crate::format::bbs_3mf::PlateData;
use crate::config::ConfigOptionResolver;
use crate::config_access::ConfigAccess;
use crate::gcode::g_code_processor::GCodeProcessorResult;
use crate::gcode::thumbnail_data::{ThumbnailData, Vec2ds};
use crate::geometry::{BoundingBox, Point};
use crate::model::Model;
use crate::print::cached_data::{load_cached_data, LoadedSlicing};
use crate::preset::Preset;
use crate::print_config::config_def::DynamicPrintConfig;

/// `PrintObject::get_first_layer_bbox` of an object (Print.cpp), scaled and without the plate's origin.
#[derive(Debug, Clone)]
pub struct FirstLayerBox {
    /// `PrintObject::id()`
    pub id: usize,
    pub name: String,
    pub area: f32,
    pub layer_height: f32,
    pub bbox: BoundingBox,
}

/// What an export keeps of its plate for [`RunExports::plate_written`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct KeepPlate {
    /// `--export-statistics`
    pub statistics: bool,
}

/// What `record_plate_for_export` (src/cli_plate_report.cpp:367-531) reads of the sliced print, taken when the plate's G-code
/// is written.
#[derive(Clone)]
pub struct ExportedPlate {
    /// `result`, without its moves.
    pub result: GCodeProcessorResult,
    /// `print.print_statistics().total_weight`
    pub total_weight: f64,
    /// `print.is_support_used()`
    pub is_support_used: bool,
    /// `print.get_filament_maps()`
    pub filament_maps: Vec<i32>,
    /// `print.get_slice_used_mixed_filaments()`
    pub used_mixed_filaments: Vec<u32>,
    /// `print.get_tool_ordering().first_extruder()`
    pub first_extruder: u32,
    pub first_layer_boxes: Vec<FirstLayerBox>,
    /// The first and the third of `print.first_layer_wipe_tower_corners()`, of a print with a prime tower.
    pub wipe_tower_corners: Option<(Point, Point)>,
    /// `print.config()`
    pub config: DynamicPrintConfig,
    /// `gcode_statistics_json(result)` where the run asks for it.
    pub statistics: Option<String>,
}

/// The run as it is loaded and prepared (`LoadedProject`, `RunPlatePlan` and `RunSettings` of src/cli_slice_state.hpp).
pub struct LoadedRun<'a> {
    pub model: &'a Model,
    /// The plates of the file; none for model files.
    pub plates: &'a [PlateData],
    /// The presets saved inside the project.
    pub presets: &'a [Preset],
    /// `RunSettings::base` with the command line's settings over it.
    pub project: DynamicPrintConfig,
    /// Of each plate, its instances as (object, instance); `None` for a plate that has them all (`RunPlate::all`).
    pub members: Vec<Option<Vec<(usize, usize)>>>,
    /// The plates are those an arrangement over every plate or a positions file made (`ProjectPlan::done`).
    pub planned: bool,
    /// The origin of each plate in the project's scene.
    pub origins: Vec<(f64, f64)>,
    /// The folder of the files the plates name.
    pub files: Option<Arc<tempfile::TempDir>>,
    /// `SettingsMerge::printer_changed`: the run slices for another printer than the project was saved for.
    pub printer_changed: bool,
    /// `project_loaded_like_desktop`
    pub loaded_like_desktop: bool,
    /// `CliRunContext::objects_arranged` or `ProjectPlan::arranged`: the run's steps put the objects at other places.
    pub objects_arranged: bool,
    /// The objects are not at their places yet: [`RunExports::model_arranged`] follows.
    pub to_be_arranged: bool,
}

/// The front end stopped the run and has said why.
#[derive(Debug)]
pub struct RunStopped {
    pub code: i32,
    /// What result.json has to say of it: the number of the plate and the sentence. None where it is written, or where nothing
    /// is.
    pub result: Option<(i32, String)>,
}

impl std::fmt::Display for RunStopped {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "the run was stopped with code {}", self.code)
    }
}

impl std::error::Error for RunStopped {}

/// The filament maps an exported project states for a plate (cli_result_json.hpp `derived_filament_map`, `derived_filament_map_mode`
/// and `flag_plate_maps`).
#[derive(Clone, Debug, Default)]
pub struct PlateMaps {
    /// The map in a manual mode, empty in an automatic one.
    pub filament_map: Vec<i32>,
    /// Empty: the plate keeps what the file states.
    pub mode: String,
    /// `filament_volume_map` and `filament_nozzle_map` as the flags give them or the step filled them.
    pub of_flags: Vec<(String, Vec<i32>)>,
    /// The run moved the project to a printer with one extruder, from one with another number of them: the plate's own maps are gone.
    pub replaces_file_maps: bool,
}

impl PlateMaps {
    /// `state_maps` (src/cli_plate_settings.cpp:80-92): the settings of the project state the mode with the maps the slice runs with.
    pub(super) fn state_in(&self, settings: &mut DynamicPrintConfig) -> Result<()> {
        use crate::config::ConfigBase;
        if self.mode.is_empty() {
            return Ok(());
        }
        settings.set_deserialize_strict("filament_map_mode", &self.mode, false)?;
        for (key, map) in self.stated_maps() {
            settings.set_key_value(key, Box::new(crate::config::ConfigOptionInts::from_values(map.to_vec())));
        }
        Ok(())
    }

    /// The same in the settings as text.
    pub(super) fn state_in_value(&self, settings: &mut serde_json::Value) {
        if self.mode.is_empty() {
            return;
        }
        settings["filament_map_mode"] = self.mode.as_str().into();
        for (key, map) in self.stated_maps() {
            settings[key] = map.iter().map(i32::to_string).collect::<Vec<_>>().into();
        }
    }

    fn stated_maps(&self) -> impl Iterator<Item = (&str, &[i32])> {
        let maps = std::iter::once(("filament_map", &self.filament_map[..])).chain(self.of_flags.iter().map(|(key, map)| (key.as_str(), &map[..])));
        maps.filter(|_| !self.filament_map.is_empty())
    }
}

/// A plate whose G-code is written.
pub struct WrittenPlate<'a> {
    /// The number of the plate, 0 without `--slice`.
    pub plate_id: i32,
    pub gcode_path: &'a Path,
    pub exported: ExportedPlate,
    /// The settings of the plate as the front end holds them (`config` of src/cli_plate_print.cpp).
    pub config: &'a DynamicPrintConfig,
    pub maps: PlateMaps,
    /// The model of the plate.
    pub model: &'a Model,
}

/// How the exports after the last plate went (src/cli_slice_run.cpp:298-354).
#[derive(Debug, Default)]
pub struct ExportOutcome {
    pub code: i32,
    /// `error_string` of a code other than 0.
    pub error_string: String,
    pub export_ms: i64,
    pub pictures: Option<PlatePictures>,
}

/// The plates of the exported project by their pictures, for result.json (src/cli_result_json.cpp:378-383).
#[derive(Debug, Default, Clone)]
pub struct PlatePictures {
    pub plates_without_pictures: Vec<i32>,
    pub plates_with_drawn_pictures: Vec<i32>,
}

/// The folders of the slice data of one plate.
#[derive(Debug, Default, Clone)]
pub struct SliceDataFolders {
    pub load: Option<String>,
    pub export: Option<String>,
}

/// The slice data of a plate: what `--load-slicedata` gave it, and where `--export-slicedata` puts it.
#[derive(Default)]
pub(super) struct SliceData {
    folders: SliceDataFolders,
    plate_id: i32,
    /// The slicing of each print object whose file was there; `None` where the folder is not usable.
    loaded: Option<Vec<Option<LoadedSlicing>>>,
}

impl SliceData {
    /// src/cli_plate_print.cpp:1139-1163 `process_plate_toolpath`: `print.load_cached_data`.
    pub(super) fn of_plate(exports: Option<&dyn RunExports>, plate_id: i32, applied: &crate::print::faithful::Print) -> Self {
        let plate_id = plate_id.max(1);
        let folders = exports.map(|exports| exports.slice_data_folders(plate_id)).unwrap_or_default();
        let loaded = folders.load.as_ref().and_then(|folder| load_cached_data(applied, folder).ok());
        Self { folders, plate_id, loaded }
    }

    pub(super) fn loaded(&self) -> &[Option<LoadedSlicing>] {
        self.loaded.as_deref().unwrap_or_default()
    }

    pub(super) fn is_loaded(&self) -> bool {
        self.loaded.is_some()
    }

    /// The event of `process_plate_toolpath`.
    pub(super) fn say_loaded(&self) {
        let (Some(folder), plate) = (&self.folders.load, self.plate_id) else { return };
        let (tag, message) = match self.is_loaded() {
            true => ("SliceDataLoaded", format!("Loaded the saved slicing of plate {plate}")),
            false => ("SliceDataNotLoaded", format!("No usable saved slicing for plate {plate}; slicing it normally")),
        };
        super::emit_event(&json!({"event": "model_loaded", "tag": tag, "path": folder, "message": message}));
    }

    /// src/cli_plate_print.cpp:1351-1378: `--export-slicedata`, with the lines of the files indented in a verbose run.
    pub(super) fn export(&self, print: &mut crate::print::Print, applied: &mut crate::print::faithful::Print, verbose: bool) -> Result<()> {
        let (Some(folder), plate) = (&self.folders.export, self.plate_id) else { return Ok(()) };
        // The engine makes the folder of the plate only.
        if let Some(parent) = Path::new(folder).parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        if let Err(code) = print.export_cached_data(applied, folder, verbose) {
            let _ = std::fs::remove_dir_all(folder);
            return Err(super::PostSliceRefusal::new(code, format!("Could not write the slicing data to {folder}.")).into());
        }
        super::emit_event(&json!({"event": "export", "tag": "SliceDataExported", "path": folder,
            "message": format!("Wrote the slicing data of plate {plate} to {folder}")}));
        Ok(())
    }

    /// [`Self::export`] of a run whose print was loaded elsewhere.
    pub(super) fn export_plate(
        exports: Option<&dyn RunExports>, plate_id: i32, print: &mut crate::print::Print, applied: &mut crate::print::faithful::Print, verbose: bool,
    ) -> Result<()> {
        let folders = exports.map(|exports| exports.slice_data_folders(plate_id)).unwrap_or_default();
        Self { folders, plate_id, loaded: None }.export(print, applied, verbose)
    }
}

/// The exports of a run.
pub trait RunExports {
    /// The model and the settings are ready, nothing is written yet (src/cli_slice_run.cpp:455-464 `check_run_outputs`, then
    /// the actions given before `--slice`).
    fn run_loaded(&self, run: LoadedRun<'_>) -> Result<()>;

    /// The model files stand where the arrangement of their plate put them. The C++ arranges the run's own model, which is
    /// the one it exports. `tower`: the places the arrangement gave the prime towers, where it moved one
    /// (src/cli_slice_plate.cpp:566-582).
    fn model_arranged(&self, model: &Model, tower: Option<(&[f64], &[f64])>) -> Result<()>;

    /// Whether a model of the run is held here, for what is written after a plate.
    fn keeps_model(&self) -> bool {
        false
    }

    /// src/cli_slice_plate.cpp:220-225: the model files stand where they are placed on load, of a run that arranges nothing.
    fn model_placed(&self, _model: &Model) {}

    /// `model_actions_only` (src/cli_run_steps.cpp:430-432): nothing is sliced, the actions on the model are the whole run.
    /// [`RunExports::run_loaded`] or [`RunExports::model_arranged`] ends it with a [`RunStopped`].
    fn actions_only(&self) -> bool {
        false
    }

    /// src/cli_slice_run.cpp:455-464: a step before the slice failed on `model`. The outputs are checked all the same, and a clash
    /// ends the run in the place of `failure`.
    fn preparation_failed(&self, _model: &Model, _failure: &anyhow::Error) -> Result<()> {
        Ok(())
    }

    /// src/cli_slice_plate.cpp:74-86 `plate_object_steps`: the loaded ids `--skip-objects` left out of a plate. The C++ makes these
    /// instances unprintable in the run's own model.
    fn objects_skipped(&self, _plate_id: i32, _skipped: &[i32]) {}

    /// src/cli_plate_print.cpp:1480-1492: the pattern of a calibration is the run's model from here on, and the outputs still to
    /// come are checked again.
    fn model_replaced(&self, _model: &Model) -> Result<()> {
        Ok(())
    }

    /// Whether the export of a plate keeps its [`ExportedPlate`].
    fn keeps_plates(&self) -> bool;

    /// `slicedata_dir` (src/cli_run_steps.cpp:650-663) of `--load-slicedata` and `--export-slicedata` for a plate.
    fn slice_data_folders(&self, _plate_id: i32) -> SliceDataFolders {
        SliceDataFolders::default()
    }

    /// `gcode_thumbnail_callback` (src/cli_plate_pictures.cpp:113-136) and what the callback draws of the plate at
    /// `plate_index`: a picture of each size for the G-code of a printer that is not a Bambu Lab one.
    fn gcode_thumbnails(&self, _sizes: &Vec2ds, _plate_index: usize) -> Vec<ThumbnailData> {
        Vec::new()
    }

    /// Whether it states the statistics of `--export-statistics`.
    fn wants_statistics(&self) -> bool {
        false
    }

    /// src/cli_plate_print.cpp, `export_plate_gcode` after the G-code is written, of a run that keeps its plates or wants their
    /// statistics. A [`super::PostSliceRefusal`] ends the plate.
    fn plate_written(&self, plate: WrittenPlate<'_>) -> Result<()>;

    /// src/cli_plate_print.cpp:1382-1388: the actions behind `--slice`, once the last plate has sliced. A failed one ends the run.
    fn actions_after_slice(&self) -> Option<ExportOutcome> {
        None
    }

    /// src/cli_slice_run.cpp:298-354 `export_slice_mode_project`, once every plate is sliced and before result.json.
    fn run_sliced(&self) -> ExportOutcome;
}

/// src/cli_plate_print.cpp:1236-1264: the thumbnails the G-code of the plate gets, drawn before it is written.
pub(super) fn draw_gcode_thumbnails(exports: Option<&dyn RunExports>, print: &mut crate::print::Print, applied: &crate::print::faithful::Print) {
    let config = applied.full_print_config();
    // The two engines without the setting pass no callback (OrcaSlicer.cpp 7214, Snapmaker_Orca.cpp 5189).
    let Some(exports) = exports.filter(|_| !applied.is_BBL_Printer() && config.has("thumbnail_size")) else { return };
    let sizes = config.points("thumbnail_size").to_vec();
    let plate_index = usize::try_from(applied.base.base.get_plate_index()).unwrap_or(0);
    print.gcode_thumbnails = exports.gcode_thumbnails(&sizes, plate_index);
}

/// Hands a plate whose G-code is written to the exports of the run.
pub(super) fn hand_over_plate(
    exports: &dyn RunExports, print: &crate::print::Print, applied: &crate::print::faithful::Print, config: &DynamicPrintConfig, plate_id: i32, gcode_path: &Path,
    maps: PlateMaps,
) -> Result<()> {
    if !crate::engine::engine().finishes_applied_print() {
        print.name_exported_objects(applied);
    }
    let Some(exported) = print.take_exported_plate() else {
        anyhow::bail!("the export of plate {plate_id} kept nothing for the project file");
    };
    exports.plate_written(WrittenPlate { plate_id, gcode_path, exported, config, maps, model: print.extruders_model().unwrap_or(&Model::new()) })
}

/// src/cli_slice_run.cpp:298-383: `export_slice_mode_project` and `write_slice_mode_result` of a run whose plates are all
/// sliced. `last` is the place of its last plate for the progress lines. Returns the run's code.
pub(super) fn finish_slice_mode(
    exports: Option<&dyn RunExports>, last: Option<super::ProgressPlate>, outputdir: &Path, slice_plate: i32, sliced: &[super::SliceModePlate],
    run_started: std::time::Instant,
) -> i32 {
    let mut outcome = ExportOutcome::default();
    // `PlateOutcome::run_step_failed`: an action on the model is no step of a plate.
    let mut run_step_failed = false;
    if let Some(exports) = exports {
        let action = exports.actions_after_slice();
        run_step_failed = action.is_some();
        outcome = action.unwrap_or_else(|| {
            if let Some(last) = last.filter(|_| exports.keeps_plates()) {
                super::cli_emit_progress(last, Some(94), 100, "Generate thumbnails");
                super::cli_emit_progress(last, Some(97), 100, "Exporting 3mf");
            }
            exports.run_sliced()
        });
    }
    let total_ms = run_started.elapsed().as_millis() as i64;
    let sliced_ms: i64 = sliced.iter().map(|plate| plate.sliced_time_ms).sum();
    let ExportOutcome { mut code, error_string, export_ms, pictures } = outcome;
    let (plate, sentence) = match code {
        0 => (slice_plate, super::cli_error_sentence(0).to_owned()),
        _ if run_step_failed => (0, error_string),
        _ => (sliced.last().map_or(slice_plate, |plate| plate.plate_id), error_string),
    };
    let of_run = super::FailedPlate { pictures, ..Default::default() };
    let written = super::write_result_json_of_run(outputdir, code, plate, &sentence, &of_run, sliced, (total_ms - sliced_ms - export_ms).max(0), export_ms);
    if code != 0 {
        eprintln!("Error: {sentence}");
    } else if !written {
        // No result document is a failed run.
        code = crate::utils::CLI_ENVIRONMENT_ERROR;
    } else if let Some(last) = last {
        super::cli_emit_progress(last, Some(100), 100, "All done, Success");
    }
    code
}
