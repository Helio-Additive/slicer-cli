//! What a run hands to the front end's own exports: `--export-3mf`, the object STL files, the slice data and the
//! statistics. The steps stand where src/cli_slice_run.cpp and src/cli_plate_print.cpp run them; what each one writes is the
//! front end's (`src/cli_slice_export.rs`, `src/cli_plate_report.rs`).

use std::path::Path;

use anyhow::Result;

use crate::format::bbs_3mf::PlateData;
use crate::gcode::g_code_processor::GCodeProcessorResult;
use crate::geometry::{BoundingBox, Point};
use crate::model::Model;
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
    /// The origin of each plate in the project's scene.
    pub origins: Vec<(f64, f64)>,
    /// `project_loaded_like_desktop`
    pub loaded_like_desktop: bool,
    /// The objects are not at their places yet: [`RunExports::model_arranged`] follows.
    pub to_be_arranged: bool,
}

/// The front end stopped the run and has said why, on stderr and in result.json.
#[derive(Debug)]
pub struct RunStopped {
    pub code: i32,
}

impl std::fmt::Display for RunStopped {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "the run was stopped with code {}", self.code)
    }
}

impl std::error::Error for RunStopped {}

/// A plate whose G-code is written.
pub struct WrittenPlate<'a> {
    /// The number of the plate, 0 without `--slice`.
    pub plate_id: i32,
    pub gcode_path: &'a Path,
    pub exported: ExportedPlate,
    /// The settings of the plate as the front end holds them (`config` of src/cli_plate_print.cpp).
    pub config: &'a DynamicPrintConfig,
    pub origin: (f64, f64),
    /// The filament map and its mode where the slice derived them from a supplied nozzle map (`derived_filament_map`,
    /// src/cli_plate_settings.cpp:402-405).
    pub derived_filament_map: Option<(Vec<i32>, String)>,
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

/// The exports of a run.
pub trait RunExports {
    /// The model and the settings are ready, nothing is written yet (src/cli_slice_run.cpp:455-464 `check_run_outputs`, then
    /// the actions given before `--slice`).
    fn run_loaded(&self, run: LoadedRun<'_>) -> Result<()>;

    /// The model files stand where the arrangement of their plate put them. The C++ arranges the run's own model, which is
    /// the one it exports.
    fn model_arranged(&self, model: &Model) -> Result<()>;

    /// `model_actions_only` (src/cli_run_steps.cpp:430-432): nothing is sliced, the actions on the model are the whole run.
    /// [`RunExports::run_loaded`] or [`RunExports::model_arranged`] ends it with a [`RunStopped`].
    fn actions_only(&self) -> bool {
        false
    }

    /// Whether the export of a plate keeps its [`ExportedPlate`].
    fn keeps_plates(&self) -> bool;

    /// Whether it states the statistics of `--export-statistics`.
    fn wants_statistics(&self) -> bool {
        false
    }

    /// src/cli_plate_print.cpp, `export_plate_gcode` after the G-code is written.
    fn plate_written(&self, plate: WrittenPlate<'_>) -> Result<()>;

    /// src/cli_slice_run.cpp:298-354 `export_slice_mode_project`, once every plate is sliced and before result.json.
    fn run_sliced(&self) -> ExportOutcome;
}

/// Hands a plate whose G-code is written to the exports of the run.
pub(super) fn hand_over_plate(
    exports: &dyn RunExports, print: &crate::print::Print, applied: &crate::print::faithful::Print, config: &DynamicPrintConfig, plate_id: i32, gcode_path: &Path,
    origin: (f64, f64), derived_filament_map: Option<(Vec<i32>, String)>,
) -> Result<()> {
    if !crate::engine::engine().finishes_applied_print() {
        print.name_exported_objects(applied);
    }
    let Some(exported) = print.take_exported_plate() else {
        anyhow::bail!("the export of plate {plate_id} kept nothing for the project file");
    };
    exports.plate_written(WrittenPlate { plate_id, gcode_path, exported, config, origin, derived_filament_map, model: print.extruders_model().unwrap_or(&Model::new()) })
}

/// src/cli_slice_run.cpp:298-383: `export_slice_mode_project` and `write_slice_mode_result` of a run whose plates are all
/// sliced. `last` is the place of its last plate for the progress lines. Returns the run's code.
pub(super) fn finish_slice_mode(
    exports: Option<&dyn RunExports>, last: Option<super::ProgressPlate>, outputdir: &Path, slice_plate: i32, sliced: &[super::SliceModePlate],
    run_started: std::time::Instant,
) -> i32 {
    let mut outcome = ExportOutcome::default();
    if let Some(exports) = exports {
        if let Some(last) = last.filter(|_| exports.keeps_plates()) {
            super::cli_emit_progress(last, Some(94), 100, "Generate thumbnails");
            super::cli_emit_progress(last, Some(97), 100, "Exporting 3mf");
        }
        outcome = exports.run_sliced();
    }
    let total_ms = run_started.elapsed().as_millis() as i64;
    let sliced_ms: i64 = sliced.iter().map(|plate| plate.sliced_time_ms).sum();
    let ExportOutcome { mut code, error_string, export_ms, pictures } = outcome;
    let (plate, sentence) = match code {
        0 => (slice_plate, super::cli_error_sentence(0).to_owned()),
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
