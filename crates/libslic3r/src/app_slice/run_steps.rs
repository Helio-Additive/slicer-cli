//! The steps of the command line on the run's Model before anything slices (src/cli_slice_plate.cpp `slice_one_plate`: the
//! transforms, the simplification, the placement, the arrangement). The front end has the flags and does the steps
//! ([`RunSteps`]); here are the places in the run they are called from, and what they share with the rest of the run.

use crate::config::{ConfigBase, ConfigOptionResolver};
use std::path::PathBuf;

use anyhow::Result;

use crate::calib::CalibParams;
use super::cli_plate_plan::{ProjectPlan, ProjectPlates};
use super::run_exports::RunExports;
use super::{cli_arrange_model_files, cli_emit_arranged_event, cli_error_sentence, BedArrangement, CliArrangedTower};
use crate::model::{Model, ModelInstanceEPrintVolumeState::ModelInstancePvsFullyOutside};
use crate::print_config::config_def::DynamicPrintConfig;

pub use super::settings_file::note_mesh_state;

/// A step that ends the run: the code, and the sentence it says on stderr.
#[derive(Debug)]
pub struct RunStepRefusal {
    pub code: i32,
    pub message: String,
    /// The plate's own catch (src/cli_slice_plate.cpp:824-827) says the message, which the outcome does not have.
    thrown: bool,
}

impl RunStepRefusal {
    pub fn new(code: i32, message: impl Into<String>) -> Self {
        Self { code, message: message.into(), thrown: false }
    }

    /// An exception no step catches: the plate fails with the code of a failed slice.
    pub fn thrown(message: impl Into<String>) -> Self {
        Self { code: crate::utils::CLI_SLICING_ERROR, message: message.into(), thrown: true }
    }

    /// What the plate's outcome says after the code's sentence.
    pub fn outcome_message(&self) -> &str {
        if self.thrown { "" } else { &self.message }
    }

    /// src/cli_result_json.cpp `set_outcome_failure`: the code's sentence, then the message.
    pub fn error_string(&self) -> String {
        format!("{} {}", cli_error_sentence(self.code), self.outcome_message()).trim_end().to_owned()
    }
}

impl std::fmt::Display for RunStepRefusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Error: {}", self.message)
    }
}

impl std::error::Error for RunStepRefusal {}

/// The arrange switches of the run (src/cli_startup.cpp:213-233 `read_arrange_switches`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ArrangeSwitches {
    pub allow_multicolor_oneplate: bool,
    pub avoid_extrusion_cali_region: bool,
    /// `None`: as the structure of the printer has it.
    pub align_to_y_axis: Option<bool>,
}

impl Default for ArrangeSwitches {
    fn default() -> Self {
        Self { allow_multicolor_oneplate: true, avoid_extrusion_cali_region: false, align_to_y_axis: None }
    }
}

/// What the plate checks and the settings of a run read of its flags.
#[derive(Debug, Clone, Copy, Default)]
pub struct RunSwitches {
    pub arrange: ArrangeSwitches,
    pub enable_timelapse: bool,
    /// `--arrange` was given.
    pub arrange_given: bool,
    /// `--arrange 1`
    pub arrange_forced: bool,
    /// `--rotate`, `--rotate-x` or `--rotate-y` was given.
    pub rotation_given: bool,
}

/// The plate the steps are done for: the plate of `--slice N` or `--plate N`, or the whole run (0).
#[derive(Debug, Clone, Copy, Default)]
pub struct RunPlate {
    /// The run's input is model files, or a 3MF of geometry alone.
    pub geometry_input: bool,
    pub geometry_only_3mf: bool,
    pub slice_mode: bool,
    /// The number of `--slice`.
    pub slice_plate: i32,
    pub plate_id: i32,
    /// The plates the input has, at least 1.
    pub plate_count: i32,
    /// Where the plate stands in the desktop's scene.
    pub origin: (f64, f64),
    /// The plate's filaments of its last slice, 0 when it has none.
    pub sliced_filament_count: usize,
}

/// The steps, which the front end has the flags of.
pub trait RunSteps {
    fn switches(&self) -> RunSwitches;

    /// src/cli_model_load.cpp:348-545 `load_geometry_files`
    fn load_geometry_files(&self, inputs: &[PathBuf]) -> Result<Model>;

    /// The run's input is a project with model files after it.
    fn has_model_files_after_project(&self) -> bool {
        false
    }

    /// src/cli_plate_plan.cpp:81-84 `trailing_models_port`: such a run arranges every object anew, under `--slice` or for actions on
    /// the model alone.
    fn trailing_models_port(&self, _slice_mode: bool) -> bool {
        false
    }

    /// src/cli_load_slice_inputs.cpp:197-215: those files' objects, after the project's in its model.
    fn load_model_files_after_project(&self, _model: &mut Model) -> Result<()> {
        Ok(())
    }

    /// src/cli_slice_plate.cpp:783-799: from the transforms to `--ensure-on-bed`, once in a run. `project` holds the plates of a
    /// project file. The plates of the run come back where the steps made them anew.
    fn prepare(&self, model: &mut Model, config: &mut DynamicPrintConfig, plate: &RunPlate, project: Option<&ProjectPlates<'_>>) -> Result<Option<ProjectPlan>>;

    /// src/cli_slice_plate.cpp:74-86 `plate_object_steps`: `--skip-objects`, for every plate.
    /// The loaded ids of the instances it leaves out.
    fn plate_object_steps(&self, model: &mut Model, plate: i32) -> Result<Vec<i32>>;

    /// `CliRunContext::objects_arranged`: the run has placed the plate's objects itself.
    fn objects_arranged(&self) -> bool;

    /// `assemble_filament_refusal` (src/cli_assemble.cpp:626-645): the plates of `--load-assemble-list` ask for no filament past the
    /// run's.
    fn check_assembled_filaments(&self, _filament_count: usize) -> Result<()> {
        Ok(())
    }

    /// The parameters of a calibration (src/calib_args.cpp `build_calib_params`), `None` for a print without one.
    fn calibration(&self) -> Option<CalibParams> {
        None
    }

    /// `apply_pa_pattern` (src/calib_args.cpp:129-261): the pressure advance pattern in place of the model, with its settings.
    /// `false` for a run without one.
    fn calibration_geometry(&self, _model: &mut Model, _config: &mut DynamicPrintConfig) -> Result<bool> {
        Ok(false)
    }

    /// What the steps found that explains a failure later in the run (`PlateOutcome::error_reason`).
    fn failure_reason(&self) -> String;
}

/// src/cli_plate_print.cpp:541-554 `apply_print_calibration`: after `Print::apply`, before the checks and the slicing.
pub(super) fn apply_print_calibration(steps: Option<&dyn RunSteps>, applied: &mut crate::print::faithful::Print, print: &mut crate::print::Print) {
    let Some(params) = steps.and_then(RunSteps::calibration) else { return };
    let number = |v: f64| crate::g_code_writer::format_g(v, 6);
    println!(
        "Calibration mode: {} [start={} end={} step={}]",
        params.mode.command_line_name(),
        number(params.start),
        number(params.end),
        number(params.step)
    );
    print.calib_params = Some(params.clone());
    applied.set_calib_params(params);
}

/// Whether the run prints a pattern of its own in place of the model (src/calib_args.cpp:39-42 `calib_mode_generates_geometry`).
pub(super) fn calibration_makes_geometry(steps: Option<&dyn RunSteps>) -> bool {
    steps.and_then(RunSteps::calibration).is_some_and(|params| params.mode == crate::calib::CalibMode::PAPattern)
}

/// How many ids a new `Print` takes: its own, its model's and the model's wipe tower's.
pub(super) const IDS_OF_PRINT: usize = 3;

/// src/cli_plate_print.cpp:1476-1493, in `prepare_calibration_geometry`: before `Print::apply`, which reads the model, its custom
/// G-code and the settings. The pattern is laid out on the bed, and the plate then taken out of the project's scene as any other: past
/// the first one, the handle is moved off the bed by the plate's `origin`, as in the C++. Returns the summary that result.json has of
/// the settings, which the pattern does not change.
pub(super) fn apply_calibration_geometry(
    steps: &dyn RunSteps, exports: Option<&dyn RunExports>, model: &mut Model, settings: &mut serde_json::Value, origin: (f64, f64),
) -> Result<(f32, i32, f32)> {
    let before = crate::print::full_print_config_from_settings(settings);
    let mut config = before.clone();
    // The `Print` of the plate, which the C++ makes first (src/cli_plate_print.cpp:1524-1529).
    crate::object_id::take_ids(IDS_OF_PRINT);
    if steps.calibration_geometry(model, &mut config)? {
        if let Some(exports) = exports {
            exports.model_replaced(model)?;
        }
        let mut changed = DynamicPrintConfig::new();
        changed.apply_only(&config, &before.diff(&config)?, true)?;
        if let (Some(settings), serde_json::Value::Object(changed)) = (settings.as_object_mut(), super::project_presets::settings_of_config(&changed)) {
            settings.extend(changed);
        }
        for instance in model.objects.iter_mut().flat_map(|object| &mut object.instances) {
            let mut offset = instance.get_offset();
            offset.x -= origin.0;
            offset.y -= origin.1;
            instance.set_offset(&offset);
        }
    }
    let number = |key: &str| before.option(key).and_then(|option| option.get_float().ok()).unwrap_or(0.) as f32;
    let walls = before.option("wall_loops").and_then(|option| option.get_int().ok()).unwrap_or(0);
    Ok((number("layer_height"), walls, number("sparse_infill_density")))
}

/// The arrangement of the front end's plate, as the steps ask for it.
pub fn arrangement_of<'a>(switches: &RunSwitches, plate: &RunPlate, allow_rotations: bool, rotate_flag_ok: bool) -> BedArrangement<'a> {
    BedArrangement {
        enable_timelapse: switches.enable_timelapse,
        plate_index: usize::try_from(plate.plate_id - 1).unwrap_or(0),
        sliced_filament_count: plate.sliced_filament_count,
        allow_rotations,
        rotate_flag_ok,
        switches: switches.arrange,
        ..Default::default()
    }
}

/// `arrange_on_bed` (src/cli_plate_arrange.cpp:975-1043) with its `arranged` event.
pub fn arrange_on_bed(model: &mut Model, config: &mut DynamicPrintConfig, run: &BedArrangement<'_>) -> Result<()> {
    let placed = cli_arrange_model_files(model, config, run).map_err(anyhow::Error::new)?;
    cli_emit_arranged_event(&placed, config);
    Ok(())
}

/// `arrange_on_bed` for `--repetitions`: how many instances landed on the plate, and whether all did.
pub fn arrange_landed(model: &mut Model, config: &mut DynamicPrintConfig, run: &BedArrangement<'_>) -> Result<(i32, bool)> {
    let landed = std::cell::Cell::new(None);
    let run = BedArrangement { landed: Some(&landed), ..run.clone() };
    cli_arrange_model_files(model, config, &run).map_err(anyhow::Error::new)?;
    Ok(landed.get().unwrap_or((0, false)))
}

/// `rotate_flag_eligible` (src/cli_bed_fit.cpp)
pub fn rotate_flag_eligible(whole: &Model, rotation_given: bool) -> bool {
    super::cli_bed_fit::rotate_flag_eligible(whole, rotation_given)
}

/// What the steps made of the run's settings and plates.
#[derive(Default)]
pub(super) struct PreparedRun {
    /// The places the arrangement gave the prime towers, `None` when they stayed where they were.
    pub tower: Option<CliArrangedTower>,
    /// `enable_prime_tower` as a positions file states it.
    enable_prime_tower: Option<bool>,
    project_towers: ProjectTowerPlaces,
    pub plan: Option<ProjectPlan>,
}

/// The places of the prime towers the project has from the steps on, for `wipe_tower_x` and `wipe_tower_y`
/// (src/cli_slice_plate.cpp:291-299, 566-582). An arrangement over every plate is not among them: the C++ takes note of the
/// towers behind it (469-473).
#[derive(Default)]
struct ProjectTowerPlaces {
    /// Those of a positions file.
    imported: Option<CliArrangedTower>,
    /// Every place after the arrangement of a plate, and whether that arrangement changed it.
    arranged: [Vec<(f64, bool)>; 2],
}

impl ProjectTowerPlaces {
    fn of(plan: Option<&ProjectPlan>, before: &CliArrangedTower, after: &CliArrangedTower) -> Self {
        let planned = plan.filter(|plan| !plan.towers.0.is_empty());
        let before = planned.map_or_else(|| before.clone(), |plan| CliArrangedTower { x: plan.towers.0.clone(), y: plan.towers.1.clone() });
        let changes = |before: &[f64], after: &[f64]| after.iter().enumerate().map(|(k, &place)| (place, before.get(k) != Some(&place))).collect();
        Self { arranged: [changes(&before.x, &after.x), changes(&before.y, &after.y)], imported: planned.filter(|plan| plan.imported).map(|_| before) }
    }

    fn write(&self, settings: &mut serde_json::Value) {
        if let Some(tower) = &self.imported {
            write_tower(settings, tower);
        }
        for (key, places) in ["wipe_tower_x", "wipe_tower_y"].into_iter().zip(&self.arranged) {
            if places.iter().all(|(_, changed)| !changed) {
                continue;
            }
            let mut values: Vec<serde_json::Value> = match &settings[key] {
                serde_json::Value::Array(values) => values.clone(),
                serde_json::Value::Null => Vec::new(),
                value => vec![value.clone()],
            };
            let first = values.first().cloned();
            for (k, (place, changed)) in places.iter().enumerate() {
                let Some(first) = &first else {
                    values.push(place.to_string().into());
                    continue;
                };
                if *changed {
                    if values.len() <= k {
                        values.resize(k + 1, first.clone());
                    }
                    values[k] = place.to_string().into();
                }
            }
            settings[key] = values.into();
        }
    }
}

impl PreparedRun {
    /// The settings the steps changed, into those of the project (`RunSettings::base`).
    pub(super) fn write_project_settings(&self, settings: &mut serde_json::Value) {
        self.project_towers.write(settings);
        self.write_prime_tower_switch(settings);
    }

    fn write_prime_tower_switch(&self, settings: &mut serde_json::Value) {
        if let Some(enabled) = self.enable_prime_tower {
            settings["enable_prime_tower"] = u8::from(enabled).to_string().into();
        }
    }

    /// The settings the steps changed, into the run's (src/cli_slice_plate.cpp:292-299, 566-582).
    pub(super) fn write_settings(&self, settings: &mut serde_json::Value) {
        if let Some(tower) = &self.tower {
            write_tower(settings, tower);
        }
        self.write_prime_tower_switch(settings);
    }
}

/// Runs the steps with the run's settings, and writes what they changed back to them.
pub(super) fn prepare(
    steps: &dyn RunSteps, exports: Option<&dyn RunExports>, model: &mut Model, settings: &mut serde_json::Value, plate: &RunPlate,
    project: Option<&ProjectPlates<'_>>,
) -> Result<PreparedRun> {
    let mut config = crate::print::full_print_config_from_settings(settings);
    let prime_tower = |config: &DynamicPrintConfig| config.option("enable_prime_tower").and_then(|option| option.get_bool().ok());
    let before = (CliArrangedTower::of(&config), prime_tower(&config));
    let plan = match steps.prepare(model, &mut config, plate, project) {
        Ok(plan) => plan,
        Err(failure) => {
            if let Some(exports) = exports {
                exports.preparation_failed(model, &failure)?;
            }
            return Err(failure);
        }
    };
    let after = (CliArrangedTower::of(&config), prime_tower(&config));
    let prepared = PreparedRun {
        project_towers: ProjectTowerPlaces::of(plan.as_ref(), &before.0, &after.0),
        enable_prime_tower: after.1.filter(|_| after.1 != before.1),
        tower: (after.0 != before.0).then_some(after.0),
        plan,
    };
    prepared.write_settings(settings);
    Ok(prepared)
}

/// The places of the prime towers into the run's settings.
pub(super) fn write_tower(settings: &mut serde_json::Value, tower: &CliArrangedTower) {
    for (key, values) in [("wipe_tower_x", &tower.x), ("wipe_tower_y", &tower.y)] {
        settings[key] = values.iter().map(f64::to_string).collect::<Vec<_>>().into();
    }
}

/// What the plate checks read of the run's arrangement (src/cli_slice_plate.cpp:589-622).
pub(super) fn checks_of<'a>(switches: &RunSwitches, plate: &RunPlate, allow_rotations: bool, rotate_flag_ok: bool) -> BedArrangement<'a> {
    BedArrangement {
        arranged: switches.arrange_forced,
        says_arranged_without_rotations: crate::engine::engine().refusal_names_allow_rotations() && switches.arrange_forced && !allow_rotations,
        ..arrangement_of(switches, plate, switches.arrange_forced && allow_rotations, rotate_flag_ok)
    }
}

/// [`RunSteps::plate_object_steps`], which the run's exports hear of.
pub(super) fn plate_object_steps(steps: &dyn RunSteps, exports: Option<&dyn RunExports>, model: &mut Model, plate: i32) -> Result<()> {
    let skipped = steps.plate_object_steps(model, plate)?;
    if let Some(exports) = exports {
        exports.objects_skipped(plate, &skipped);
    }
    Ok(())
}

/// `check_slice_plate_objects` (src/cli_slice_plate.cpp:573-653) for the plate of model files, which has every instance of the
/// model. An object wholly outside the bed is left out of the print.
pub(super) fn finish_model_files(
    steps: &dyn RunSteps, exports: Option<&dyn RunExports>, model: &mut Model, settings: &serde_json::Value, plate: &RunPlate, allow_rotations: bool,
) -> Result<()> {
    if !plate.slice_mode {
        plate_object_steps(steps, exports, model, plate.plate_id.max(1))?;
        return Ok(());
    }
    let switches = steps.switches();
    let rotate_flag_ok = rotate_flag_eligible(model, switches.rotation_given);
    plate_object_steps(steps, exports, model, if plate.plate_id > 0 { plate.plate_id } else { plate.slice_plate.max(1) })?;
    let config = crate::print::full_print_config_from_settings(settings);
    super::cli_plate_arrange::check_objects_inside_bed(model, &config, &checks_of(&switches, plate, allow_rotations, rotate_flag_ok))?;
    model.objects.retain(|object| object.instances.iter().any(|instance| instance.print_volume_state != ModelInstancePvsFullyOutside));
    Ok(())
}

/// The place of the prime tower of plate `plate_index` (`ConfigOptionFloats::set_at` on `wipe_tower_x` and `wipe_tower_y`).
pub fn set_tower_entry(config: &mut DynamicPrintConfig, plate_index: usize, (x, y): (f64, f64)) {
    for (key, value) in [("wipe_tower_x", x), ("wipe_tower_y", y)] {
        let mut values = super::cli_arrange_floats(config.option(key));
        let first = values.first().copied().unwrap_or(0.);
        if values.len() <= plate_index {
            values.resize(plate_index + 1, first);
        }
        values[plate_index] = value;
        let mut option = crate::config::ConfigOptionFloats::new();
        option.values = values;
        config.set_key_value(key, Box::new(option));
    }
}

/// Whether the bed of the printer moves along Y (`printer_structure`).
pub fn printer_is_i3(config: &DynamicPrintConfig) -> bool {
    config.option("printer_structure").is_some_and(|option| option.get_int() == Ok(crate::print_config::enums::PrinterStructure::PsI3 as i32))
}

/// Whether the plate prints by object.
pub fn prints_by_object(config: &DynamicPrintConfig) -> bool {
    config.option("print_sequence").is_some_and(|option| option.get_int() == Ok(crate::print_config::PrintSequence::ByObject as i32))
}

/// Runs `steps` with the instances of the model in the frame of the plate that has them all (src/cli_plate_scope.cpp:7-61
/// `PlateScope` for a whole plate).
pub fn on_plate<R>(model: &mut Model, origin: (f64, f64), steps: impl FnOnce(&mut Model) -> R) -> R {
    let saved = super::cli_plate_scope_enter(model, origin);
    let result = steps(model);
    super::cli_plate_scope_leave(model, origin, &saved);
    result
}

/// The box of the bed (src/cli_model_load.cpp:67-76 `bed_box`): its corners, and its centre.
pub fn bed_box(config: &DynamicPrintConfig) -> crate::bounding_box::BoundingBoxf {
    let mut bed = crate::bounding_box::BoundingBoxf::new();
    for point in super::cli_arrange_points(config, "printable_area") {
        bed.merge_point(point);
    }
    if !bed.defined {
        bed.merge_point(crate::geometry::Vec2d::new(0., 0.));
        bed.merge_point(crate::geometry::Vec2d::new(200., 200.));
    }
    bed
}

/// `Point(scale_(x), scale_(y))` (Point.hpp 179, lrint).
pub fn scaled_point(x: f64, y: f64) -> crate::Point {
    let sf = crate::libslic3r::scaling_factor();
    crate::Point::new((x / sf).round_ties_even() as i64, (y / sf).round_ties_even() as i64)
}

/// Whether the plate prints as a spiral vase.
pub fn is_spiral(config: &DynamicPrintConfig) -> bool {
    config.option("spiral_mode").is_some_and(|option| option.get_bool() == Ok(true))
}
