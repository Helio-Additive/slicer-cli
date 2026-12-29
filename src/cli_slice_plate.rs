//! src/cli_slice_plate.cpp: what a run does with its models and plates before it slices, in its order.

use std::cell::{Cell, RefCell};
use std::collections::BTreeSet;
use std::path::PathBuf;

use anyhow::Result;
use libslic3r::app_slice::cli_plate_plan::{emit_project_plan_event, plan_project_plates, ProjectPlan, ProjectPlates};
use libslic3r::app_slice::run_steps::{self, ArrangeSwitches, RunPlate, RunStepRefusal, RunSteps, RunSwitches};
use libslic3r::app_slice::{emit_event, LoadFilamentIds, ModelLoadRefusal};
use libslic3r::config::{ConfigOptionFloats, ConfigOptionResolver};
use libslic3r::model::Model;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::utils::{CLI_DATA_FILE_ERROR, CLI_FILE_NOTFOUND, CLI_INVALID_PARAMS, CLI_NO_SUITABLE_OBJECTS_AFTER_SKIP};
use serde_json::json;

use crate::cli_command_line::PartCOptions;
use crate::cli_engine_info::{known_object_ids, unknown_object_ids_refusal};

/// The steps of one run, from its flags.
pub(crate) struct PlateSteps<'a> {
    pub options: &'a PartCOptions,
    /// `--load-filament-ids`, the filament of each input file.
    pub load_filament_ids: LoadFilamentIds<'a>,
    /// Every input file, the project first.
    pub inputs: &'a [PathBuf],
    pub allow_rotations: bool,
    /// The first input is a project and model files follow it.
    pub model_files_after_project: bool,
    /// `model_actions_only` (cli_run_steps.cpp 430-432): the run has actions on the model and no `--slice`.
    pub actions_only: bool,
    /// `--load-slicedata` and `--export-slicedata` were given.
    pub slice_data: (bool, bool),
    /// The plates of `--load-assemble-list` (`CliRunContext::g_assemble`).
    pub assemble: Option<crate::cli_assemble::AssembleList>,
    /// `CliRunContext::g_preset_printer_model_id`
    pub printer_model_id: String,
    /// `PlateOutcome::error_reason`: the sentences the steps found.
    failure_reason: RefCell<Vec<String>>,
    /// `PlateOutcome::duplicate_count`
    duplicate_count: Cell<i32>,
    objects_arranged: Cell<bool>,
}

impl<'a> PlateSteps<'a> {
    pub fn new(options: &'a PartCOptions, load_filament_ids: LoadFilamentIds<'a>, inputs: &'a [PathBuf], allow_rotations: bool) -> Self {
        let model_files_after_project =
            inputs.len() > 1 && libslic3r::app_slice::classify_3mf(&inputs[0]) == libslic3r::app_slice::ThreeMfKind::Project;
        Self { options, load_filament_ids, inputs, allow_rotations, model_files_after_project, actions_only: false, slice_data: (false, false), assemble: None, printer_model_id: String::new(), failure_reason: Default::default(), duplicate_count: Cell::new(0), objects_arranged: Cell::new(false) }
    }

    /// The plate of `--slice N` or `--plate N`, 0 for every plate.
    fn plate_to_slice(&self, plate: &RunPlate) -> i32 {
        if plate.slice_mode {
            plate.slice_plate
        } else {
            self.options.plate_id
        }
    }

    /// cli_slice_plate.cpp 98-139 `transform_loaded_objects`
    fn transform_loaded_objects(&self, model: &mut Model, plate: &RunPlate) -> Result<(), RunStepRefusal> {
        if self.options.transforms.is_empty() {
            return Ok(());
        }
        let plate_to_slice = self.plate_to_slice(plate);
        let done = crate::cli_run_steps::apply_transforms(self.options, model, plate_to_slice, plate.plate_count)?;
        self.duplicate_count.set(done.duplicate_count);
        if !done.note.is_empty() {
            self.failure_reason.borrow_mut().push(done.note);
        }
        Ok(())
    }

    /// cli_slice_plate.cpp 141-186 `simplify_and_check_models`
    fn simplify_and_check_models(&self, model: &mut Model) -> Result<(), RunStepRefusal> {
        let known = known_object_ids(self.inputs, model);
        // --skip-objects keeps the official meaning, an unknown id is ignored, so the caller is told once.
        let why = unknown_object_ids_refusal("--skip-objects", &self.options.skip_objects, &known);
        if !why.is_empty() {
            emit_event(&json!({"event": "warning", "tag": "SkipObjectsUnknownIds",
                "message": format!("{why}. The id is ignored and the slice goes on, as the official command line does")}));
        }
        crate::cli_simplify::simplify_meshes(&self.options.simplify, model, &known)?;
        crate::cli_simplify::warn_large_meshes(model);
        // cli_slice_plate.cpp 197-203
        let (load, export) = self.slice_data;
        match crate::cli_run_steps::check_slicedata_flags(load, export, self.duplicate_count.get()) {
            Some(sentence) => Err(RunStepRefusal::new(CLI_INVALID_PARAMS, sentence)),
            None => Ok(()),
        }
    }

    /// cli_slice_plate.cpp 188-215 `place_geometry_inputs`
    fn place_geometry_inputs(&self, model: &mut Model, config: &DynamicPrintConfig, plate: &RunPlate) {
        if plate.geometry_only_3mf && self.options.arrange_auto() {
            crate::cli_model_load::desktop_center_geometry_3mf(model, config);
        }
        if plate.geometry_input || model.objects.iter().any(|object| object.instances.is_empty()) {
            if self.options.arrange_auto() {
                crate::cli_model_load::desktop_place_on_bed(model, config);
            } else {
                model.add_default_instances();
            }
            for instance in model.objects.iter_mut().flat_map(|object| &mut object.instances) {
                instance.use_loaded_id_for_label = true;
            }
        }
    }

    /// cli_slice_plate.cpp 233-333 `build_plate_arrangement_plan`: `--slice 0 --arrange 1` on a project of several plates arranges
    /// every plate's objects together across the plates (the global arrange, BambuStudio.cpp 5628-5728, 5886-6006; OrcaSlicer.cpp
    /// 4887-4990, 5142-5262), adding or dropping plates. `--import-positions` gives the places instead of the arrange, and each
    /// instance is then on the plate its place is on.
    fn build_plate_arrangement_plan(
        &self, model: &mut Model, config: &mut DynamicPrintConfig, plate: &RunPlate, project: Option<&ProjectPlates<'_>>,
    ) -> Result<Option<ProjectPlan>> {
        let imported = crate::cli_import_positions::import_positions(self.options, project, model, config)?;
        if imported.is_some() {
            self.objects_arranged.set(true);
        }
        let Some(project) = project else { return Ok(None) };
        let trailing = self.trailing_models_port(plate.slice_mode);
        let every_plate = if plate.slice_mode { plate.slice_plate == 0 } else { self.actions_only };
        let global_arrange =
            every_plate && self.options.arrange_forced() && project.is_bbl_3mf && !trailing && plate.plate_count > 1;
        if !trailing && !global_arrange && imported.is_none() {
            return Ok(None);
        }
        // The filaments of the model files given after the project.
        let given_filaments = self.load_filament_ids.ids.iter().take(self.inputs.len()).skip(1).copied().filter(|id| *id > 0).collect();
        let file_plates = imported.unwrap_or(plate.plate_count as usize);
        let need_arrange = imported.is_none() && (global_arrange || self.options.arrange != 0);
        let mut plan = plan_project_plates(project, model, config, file_plates, &given_filaments, need_arrange, &self.switches(), self.allow_rotations)?;
        plan.imported = imported.is_some();
        plan.towers = ["wipe_tower_x", "wipe_tower_y"].map(|key| config.option(key).and_then(|option| option.as_any().downcast_ref::<ConfigOptionFloats>()).map(|option| option.values.clone()).unwrap_or_default()).into();
        emit_project_plan_event(&plan, model, trailing);
        Ok(Some(plan))
    }

    /// cli_slice_plate.cpp 492-535: whether the plate, printed by object, is arranged again since the extruder clearances are not the
    /// project's (BambuStudio.cpp 5275-5288: only on a change of printer; OrcaSlicer.cpp 5352-5363: any change of the clearances).
    fn clearances_ask_for_arrange(&self, config: &DynamicPrintConfig, plate: &RunPlate, project: Option<&ProjectPlates<'_>>) -> bool {
        let Some(project) = project.filter(|project| project.is_bbl_3mf) else { return false };
        let bambu = crate::engine_choice::current().name == "bambu";
        let printer_changed = !bambu || project.moved.other_system_printer;
        if !printer_changed || self.trailing_models_port(plate.slice_mode) || project.moved.shrink_to_new_bed != 0 || plate.slice_plate <= 0 {
            return false;
        }
        let clearance = |config: &DynamicPrintConfig, key: &str| config.option(key).and_then(|option| option.get_float().ok()).unwrap_or(0.) as f32;
        let own: &[&str] = if bambu { &["extruder_clearance_max_radius", "extruder_clearance_dist_to_rod"] } else { &["extruder_clearance_radius"] };
        let changed = ["extruder_clearance_height_to_rod", "extruder_clearance_height_to_lid"].iter().chain(own).any(|key| {
            let old = clearance(project.file_config, key);
            old != 0. && old != clearance(config, key)
        });
        changed && run_steps::prints_by_object(config)
    }

    /// cli_slice_plate.cpp 340-470 `arrange_plate_instances` and 471-598 `finish_run_arrangement`
    fn arrange_plate_instances(
        &self, model: &mut Model, config: &mut DynamicPrintConfig, plate: &RunPlate, project: Option<&ProjectPlates<'_>>, planned: bool,
    ) -> Result<()> {
        if !plate.slice_mode && !self.actions_only {
            return Ok(());
        }
        let model_file_instances = if plate.geometry_input {
            model.objects.iter().flat_map(|object| &object.instances).filter(|instance| instance.printable).count()
        } else {
            0
        };
        let auto_arrange_model_files = self.options.arrange_auto() && model_file_instances > 1;
        let need_arrange = self.options.arrange_forced() || auto_arrange_model_files || self.duplicate_count.get() > 0;
        let clearance_arrange = !need_arrange && self.clearances_ask_for_arrange(config, plate, project);
        if clearance_arrange {
            emit_event(&json!({"event": "arranged", "tag": "ClearanceArrange",
                "message": "The printer's extruder clearances differ from the project's: the by-object plate is arranged again"}));
        }
        // A spiral vase is copied only when printing by object.
        if self.duplicate_count.get() > 0 && run_steps::is_spiral(config) && !run_steps::prints_by_object(config) {
            emit_event(&json!({"event": "arranged", "tag": "RepetitionsSkippedSpiral",
                "message": "--repetitions: a spiral vase is copied only when printing by object; the plate is printed once"}));
            self.duplicate_count.set(0);
        }
        let switches = self.switches();
        let rotate_flag_ok = run_steps::rotate_flag_eligible(model, switches.rotation_given);
        let run = run_steps::arrangement_of(&switches, plate, self.allow_rotations, rotate_flag_ok);
        let run = libslic3r::app_slice::BedArrangement { printer_model_id: &self.printer_model_id, ..run };
        let duplicate_count = self.duplicate_count.get();
        if duplicate_count > 0 {
            let skip_ids: BTreeSet<i32> = self.options.skip_objects.iter().copied().collect();
            let kept = run_steps::on_plate(model, plate.origin, |model| {
                model.add_default_instances();
                crate::cli_repetitions::arrange_repetitions(model, config, run.plate_index, duplicate_count, &skip_ids, |model, config| {
                    run_steps::arrange_landed(model, config, &run)
                })
            })?;
            self.duplicate_count.set(kept);
        } else if (self.options.arrange_forced() || auto_arrange_model_files || clearance_arrange) && !planned {
            run_steps::on_plate(model, plate.origin, |model| run_steps::arrange_on_bed(model, config, &run))?;
            self.objects_arranged.set(true);
        }
        Ok(())
    }
}

impl PlateSteps<'_> {
    /// calib_args.cpp 39-42 `calib_mode_generates_geometry`
    fn makes_geometry(&self) -> bool {
        self.calibration().is_some_and(|params| params.mode == libslic3r::calib::CalibMode::PAPattern)
    }
}

impl RunSteps for PlateSteps<'_> {
    fn calibration(&self) -> Option<libslic3r::calib::CalibParams> {
        crate::calib_args::build_calib_params(&self.options.calib).ok().filter(|params| params.mode != libslic3r::calib::CalibMode::None)
    }

    /// cli_plate_print.cpp 1472-1484
    fn calibration_geometry(&self, model: &mut Model, config: &mut DynamicPrintConfig) -> Result<bool> {
        let Some(params) = self.calibration().filter(|params| params.mode == libslic3r::calib::CalibMode::PAPattern) else { return Ok(false) };
        let printer = config.option("printer_model").and_then(|option| option.serialize().ok()).unwrap_or_default();
        println!("Generating pressure-advance pattern geometry...");
        crate::calib_args::apply_pa_pattern(&params, config, model, printer.starts_with("Bambu Lab"))?;
        Ok(true)
    }

    /// cli_startup.cpp 213-233 `read_arrange_switches`
    fn switches(&self) -> RunSwitches {
        let options = self.options;
        RunSwitches {
            arrange: ArrangeSwitches {
                allow_multicolor_oneplate: options.allow_multicolor_oneplate,
                avoid_extrusion_cali_region: options.avoid_extrusion_cali_region,
                align_to_y_axis: options.given_flag("align_to_y_axis").then_some(options.align_to_y_axis),
            },
            enable_timelapse: options.enable_timelapse,
            arrange_given: options.given_flag("arrange"),
            arrange_forced: options.arrange_forced(),
            rotation_given: ["rotate", "rotate_x", "rotate_y"].iter().any(|key| options.given_flag(key)),
        }
    }

    /// cli_load_slice_inputs.cpp 98-117
    fn load_geometry_files(&self, inputs: &[PathBuf]) -> Result<Model> {
        let mut model = Model::new();
        let loaded = crate::cli_model_load::load_geometry_files(self.options, self.load_filament_ids, inputs, 0, &mut model, &mut self.failure_reason.borrow_mut());
        if let Err(refusal) = loaded {
            let one_stl = matches!(inputs, [input] if input.to_string_lossy().to_ascii_lowercase().ends_with(".stl"));
            let short = one_stl && matches!(refusal.code, CLI_DATA_FILE_ERROR | CLI_FILE_NOTFOUND);
            return Err(ModelLoadRefusal {
                path: inputs[0].to_string_lossy().into_owned(),
                detail: (!short).then_some(refusal.message),
                code: if short { CLI_DATA_FILE_ERROR } else { refusal.code },
            }
            .into());
        }
        Ok(model)
    }

    fn has_model_files_after_project(&self) -> bool {
        self.model_files_after_project
    }

    fn trailing_models_port(&self, slice_mode: bool) -> bool {
        (slice_mode || self.actions_only) && self.model_files_after_project
    }

    /// cli_load_slice_inputs.cpp 197-215
    fn load_model_files_after_project(&self, model: &mut Model) -> Result<()> {
        let rest = &self.inputs[1..];
        crate::cli_model_load::load_geometry_files(self.options, self.load_filament_ids, rest, 1, model, &mut self.failure_reason.borrow_mut()).map_err(|refusal| {
            // cli_load_slice_inputs.cpp 197-215 says it where it fails.
            emit_event(&json!({"event": "load_error", "tag": "ModelLoadFailed", "path": rest[0].to_string_lossy(), "message": refusal.message}));
            RunStepRefusal::new(refusal.code, refusal.message).into()
        })
    }

    /// cli_load_slice_inputs.cpp 356-366 and 464-471
    fn check_assembled_filaments(&self, filament_count: usize) -> Result<()> {
        let Some(list) = &self.assemble else { return Ok(()) };
        if crate::engine_choice::current().name == "bambu" && !list.colours.is_empty() {
            let why = "The assemble list's OBJ files carry colours, which become filaments: give the filaments with --load-filaments.";
            return Err(RunStepRefusal::new(CLI_INVALID_PARAMS, why).into());
        }
        match crate::cli_assemble::assemble_filament_refusal(&list.plates, filament_count) {
            Some(why) => Err(RunStepRefusal::new(CLI_INVALID_PARAMS, why).into()),
            None => Ok(()),
        }
    }

    fn prepare(&self, model: &mut Model, config: &mut DynamicPrintConfig, plate: &RunPlate, project: Option<&ProjectPlates<'_>>) -> Result<Option<ProjectPlan>> {
        // cli_load_slice_inputs.cpp 472-480
        if self.options.given_flag("load_custom_gcodes") {
            let plate_to_slice = self.plate_to_slice(plate);
            crate::cli_load_custom_gcodes::apply_custom_gcodes(&self.options.load_custom_gcodes, plate_to_slice, model)?;
        }
        // cli_slice_plate.cpp 138-147 and 346-424: the plates of an assemble list, which have an arrange of their own.
        if let Some(assembled) = project.and_then(|project| project.assembled) {
            let plan = assembled.place(model, config);
            self.transform_loaded_objects(model, plate)?;
            self.simplify_and_check_models(model)?;
            if assembled.arrange(model, config, &plan, plate.plate_id, &self.switches(), self.allow_rotations)? {
                self.objects_arranged.set(true);
            }
            crate::cli_run_steps::ensure_on_bed_if_asked(self.options, model);
            return Ok(Some(plan));
        }
        self.transform_loaded_objects(model, plate)?;
        self.simplify_and_check_models(model)?;
        self.place_geometry_inputs(model, config, plate);
        // cli_slice_plate.cpp 273, 301, 465 and 659: a print that makes its own model is not arranged.
        if self.makes_geometry() {
            return Ok(None);
        }
        let plan = self.build_plate_arrangement_plan(model, config, plate, project)?;
        self.arrange_plate_instances(model, config, plate, project, plan.is_some())?;
        crate::cli_run_steps::ensure_on_bed_if_asked(self.options, model);
        Ok(plan)
    }

    /// cli_slice_plate.cpp 74-86 `plate_object_steps`
    fn plate_object_steps(&self, model: &mut Model, plate: i32) -> Result<Vec<i32>> {
        crate::cli_run_steps::apply_skip_objects(self.options, model).ok_or_else(|| {
            RunStepRefusal::new(CLI_NO_SUITABLE_OBJECTS_AFTER_SKIP, format!("Every object on plate {plate} is in --skip-objects.")).into()
        })
    }

    fn objects_arranged(&self) -> bool {
        self.objects_arranged.get()
    }

    fn failure_reason(&self) -> String {
        self.failure_reason.borrow().join(" ")
    }
}
