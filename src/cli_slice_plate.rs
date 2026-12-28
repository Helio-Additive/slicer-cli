//! src/cli_slice_plate.cpp: what a run does with its models and plates before it slices, in its order.

use std::cell::{Cell, RefCell};
use std::collections::BTreeSet;
use std::path::PathBuf;

use anyhow::Result;
use libslic3r::app_slice::run_steps::{self, ArrangeSwitches, RunPlate, RunStepRefusal, RunSteps, RunSwitches};
use libslic3r::app_slice::{emit_event, ModelLoadRefusal};
use libslic3r::model::Model;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::utils::{CLI_DATA_FILE_ERROR, CLI_FILE_NOTFOUND, CLI_NO_SUITABLE_OBJECTS_AFTER_SKIP, CLI_UNSUPPORTED_OPERATION};
use serde_json::json;

use crate::cli_command_line::PartCOptions;
use crate::cli_engine_info::{known_object_ids, unknown_object_ids_refusal};

/// The steps of one run, from its flags.
pub(crate) struct PlateSteps<'a> {
    pub options: &'a PartCOptions,
    /// Every input file, the project first.
    pub inputs: &'a [PathBuf],
    pub allow_rotations: bool,
    /// `PlateOutcome::error_reason`: the sentences the steps found.
    failure_reason: RefCell<Vec<String>>,
    /// `PlateOutcome::duplicate_count`
    duplicate_count: Cell<i32>,
}

impl<'a> PlateSteps<'a> {
    pub fn new(options: &'a PartCOptions, inputs: &'a [PathBuf], allow_rotations: bool) -> Self {
        Self { options, inputs, allow_rotations, failure_reason: Default::default(), duplicate_count: Cell::new(0) }
    }

    /// cli_slice_plate.cpp 98-139 `transform_loaded_objects`
    fn transform_loaded_objects(&self, model: &mut Model, plate: &RunPlate) -> Result<(), RunStepRefusal> {
        if self.options.transforms.is_empty() {
            return Ok(());
        }
        let plate_to_slice = if plate.slice_mode { plate.slice_plate } else { plate.plate_id };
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
        if let Some(why) = unknown_object_ids_refusal("--skip-objects", &self.options.skip_objects, &known) {
            emit_event(&json!({"event": "warning", "tag": "SkipObjectsUnknownIds",
                "message": format!("{why}. The id is ignored and the slice goes on, as the official command line does")}));
        }
        crate::cli_simplify::simplify_meshes(&self.options.simplify, model, &known)?;
        crate::cli_simplify::warn_large_meshes(model);
        Ok(())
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

    /// cli_slice_plate.cpp 340-470 `arrange_plate_instances` and 471-598 `finish_run_arrangement`
    fn arrange_plate_instances(&self, model: &mut Model, config: &mut DynamicPrintConfig, plate: &RunPlate) -> Result<()> {
        if !plate.slice_mode {
            return Ok(());
        }
        let model_file_instances = if plate.geometry_input {
            model.objects.iter().flat_map(|object| &object.instances).filter(|instance| instance.printable).count()
        } else {
            0
        };
        let auto_arrange_model_files = self.options.arrange_auto() && model_file_instances > 1;
        // A spiral vase is copied only when printing by object.
        if self.duplicate_count.get() > 0 && run_steps::is_spiral(config) && !run_steps::prints_by_object(config) {
            emit_event(&json!({"event": "arranged", "tag": "RepetitionsSkippedSpiral",
                "message": "--repetitions: a spiral vase is copied only when printing by object; the plate is printed once"}));
            self.duplicate_count.set(0);
        }
        let switches = self.switches();
        let rotate_flag_ok = run_steps::rotate_flag_eligible(model, switches.rotation_given);
        let run = run_steps::arrangement_of(&switches, plate, self.allow_rotations, rotate_flag_ok);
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
        } else if self.options.arrange_forced() || auto_arrange_model_files {
            run_steps::on_plate(model, plate.origin, |model| run_steps::arrange_on_bed(model, config, &run))?;
        }
        Ok(())
    }
}

impl RunSteps for PlateSteps<'_> {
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
        let loaded = crate::cli_model_load::load_geometry_files(self.options, inputs, 0, &mut model, &mut self.failure_reason.borrow_mut());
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

    fn prepare(&self, model: &mut Model, config: &mut DynamicPrintConfig, plate: &RunPlate) -> Result<()> {
        self.transform_loaded_objects(model, plate)?;
        self.simplify_and_check_models(model)?;
        self.place_geometry_inputs(model, config, plate);
        if plate.slice_mode && plate.slice_plate == 0 && self.options.arrange_forced() && !plate.geometry_input && plate.plate_count > 1 {
            // PARTIAL: `plan_project_plates` (cli_plate_plan.cpp) is not ported.
            let program = crate::engine_choice::current().cpp_program;
            return Err(RunStepRefusal::new(
                CLI_UNSUPPORTED_OPERATION,
                format!("slicer_cli-rust does not arrange the objects of several plates together yet; use {program} for --arrange 1 with --slice 0, or --slice N"),
            )
            .into());
        }
        self.arrange_plate_instances(model, config, plate)?;
        crate::cli_run_steps::ensure_on_bed_if_asked(self.options, model);
        Ok(())
    }

    /// cli_slice_plate.cpp 74-86 `plate_object_steps`
    fn plate_object_steps(&self, model: &mut Model, plate: i32) -> Result<Vec<i32>> {
        crate::cli_run_steps::apply_skip_objects(self.options, model).ok_or_else(|| {
            RunStepRefusal::new(CLI_NO_SUITABLE_OBJECTS_AFTER_SKIP, format!("Every object on plate {plate} is in --skip-objects.")).into()
        })
    }

    fn failure_reason(&self) -> String {
        self.failure_reason.borrow().join(" ")
    }
}
