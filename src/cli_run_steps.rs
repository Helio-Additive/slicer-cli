//! src/cli_run_steps.cpp: the transforms of a command line, in its order, and what follows the arrangement.

use std::collections::{BTreeMap, BTreeSet};

use libslic3r::app_slice::emit_event;
use libslic3r::app_slice::run_steps::RunStepRefusal;
use libslic3r::config::ConfigOptionInt;
use libslic3r::geometry::geometry::{deg2rad, Axis, Vec3d};
use libslic3r::model::{Model, ModelVolumeType};
use libslic3r::utils::{CLI_INVALID_PARAMS, CLI_UNSUPPORTED_OPERATION};
use serde_json::json;

use crate::cli_command_line::PartCOptions;

/// What the transforms leave for the steps after them (`StepResult::note`, `duplicate_count`).
#[derive(Default)]
pub(crate) struct Transformed {
    pub duplicate_count: i32,
    pub note: String,
}

/// cli_run_steps.cpp 130-368 `apply_transforms`.
///
/// OrcaSlicer's `--repair` and `--ground-*` are refused by the parser: `MeshRepair.cpp` and `LayOnFace.cpp` have no port. The
/// process settings the orientation gives each object in Bambu Studio are those of `--load-settings`, which no run has here.
pub(crate) fn apply_transforms(options: &PartCOptions, model: &mut Model, plate_to_slice: i32, plate_count: i32) -> Result<Transformed, RunStepRefusal> {
    let invalid = |message: String| Err(RunStepRefusal::new(CLI_INVALID_PARAMS, message));
    let mut result = Transformed::default();
    let mut orients_requirement: BTreeMap<usize, bool> = BTreeMap::new();
    for &key in &options.transforms {
        match key {
            "assemble" => {
                if !options.clone_objects.is_empty() {
                    return invalid("--assemble and --clone-objects cannot be used together; give one of them, not both".to_owned());
                }
                if crate::engine_choice::current().name == "orca" && model.objects.is_empty() {
                    return invalid("--assemble needs at least one input model.".to_owned());
                }
                assemble(model);
            }
            "repetitions" => {
                if options.repetitions > 1 {
                    if plate_to_slice == 0 {
                        return invalid("--repetitions needs one plate: use it with --slice N, not --slice 0".to_owned());
                    }
                    if plate_to_slice > plate_count {
                        return invalid(format!("--slice {plate_to_slice} but the file has {plate_count} plate(s)"));
                    }
                    result.duplicate_count = options.repetitions - 1;
                }
            }
            "convert_unit" => {
                if model.looks_like_saved_in_meters() {
                    model.convert_from_meters(true);
                    emit_event(&json!({"event": "model_loaded", "tag": "ConvertedFromMeters",
                        "message": "--convert-unit: the model looked like meters and was scaled to millimeters"}));
                } else if model.looks_like_imperial_units() {
                    model.convert_from_imperial_units(true);
                    emit_event(&json!({"event": "model_loaded", "tag": "ConvertedFromInches",
                        "message": "--convert-unit: the model looked like inches and was scaled to millimeters"}));
                } else {
                    const WHY: &str = "--convert-unit changed nothing: the model does not look like meters or inches to the engine's test \
                        (an object's volume under 0.008 mm3 or under 8 mm3). To convert it anyway, scale it: --scale 25.4 for inches, \
                        --scale 1000 for meters.";
                    emit_event(&json!({"event": "model_warning", "tag": "ConvertUnitNotApplied", "message": WHY}));
                    // A model left at its size can fail to slice: the failure says why.
                    result.note = WHY.to_owned();
                }
            }
            // 0 = never, 1 = every object, other = as before.
            "orient" => {
                if matches!(options.orient, 0 | 1) {
                    for object in &model.objects {
                        orients_requirement.entry(object.id().id).or_insert(options.orient == 1);
                    }
                }
            }
            // Read where the arrangement runs, and after it.
            "arrange" | "ensure_on_bed" => {}
            "rotate" | "rotate_x" | "rotate_y" => {
                let (axis, degrees) = match key {
                    "rotate" => (Axis::Z, options.rotate),
                    "rotate_x" => (Axis::X, options.rotate_x),
                    _ => (Axis::Y, options.rotate_y),
                };
                for object in &mut model.objects {
                    object.rotate_axis(deg2rad(degrees), axis);
                }
            }
            "scale" => {
                let ratio = options.scale as f32;
                // A NaN is not refused, as in the C++.
                if ratio <= 0. {
                    return invalid("--scale must be more than 0".to_owned());
                }
                let ratio = f64::from(ratio);
                for object in &mut model.objects {
                    object.scale(&Vec3d::new(ratio, ratio, ratio));
                }
            }
            _ => {
                return Err(RunStepRefusal::new(
                    CLI_UNSUPPORTED_OPERATION,
                    format!("--{key} is not implemented; no flag of this binary does this, drop it"),
                ));
            }
        }
    }
    for object in &mut model.objects {
        if orients_requirement.get(&object.id().id) != Some(&true) {
            continue;
        }
        // The orientation measures the sum of the object's instances. A model file gets its instance from the placement after
        // the transforms, so it has one for the time of the orientation.
        let temporary_instance = object.instances.is_empty();
        if temporary_instance {
            object.add_instance();
        }
        let name = object.name.clone();
        let weighed = crate::cli_orient_report::orientations_weighed(&name, || libslic3r::orient::orient_model_object::orient(object));
        if temporary_instance {
            object.clear_instances();
        }
        if let Some(weighed) = weighed {
            emit_event(&weighed);
        }
        emit_event(&json!({"event": "model_loaded", "tag": "ObjectOriented", "object": name,
            "message": format!("--orient: '{name}' was turned to its best printing orientation")}));
    }
    Ok(result)
}

/// cli_run_steps.cpp 157-174: every part of every object as one object.
fn assemble(model: &mut Model) {
    let mut assembled = Model::new();
    let new_object = assembled.add_object_new();
    new_object.name = "Assembly".to_owned();
    for object in &model.objects {
        for volume in &object.volumes {
            let new_volume = new_object.add_volume_copy(volume, ModelVolumeType::Invalid);
            new_volume.config.set_key_value("extruder", Box::new(ConfigOptionInt::with_value(object.config.extruder())));
        }
    }
    // A model with nothing placed yet gets its place from the placement.
    if model.objects.iter().all(|object| !object.instances.is_empty()) {
        new_object.add_instance();
    }
    model.clear_objects();
    model.add_object_clone(&assembled.objects[0]);
}

/// cli_run_steps.cpp 370-374 `ensure_on_bed_if_asked`
pub(crate) fn ensure_on_bed_if_asked(options: &PartCOptions, model: &mut Model) {
    if options.given_flag("ensure_on_bed") && options.ensure_on_bed {
        model.objects.iter_mut().for_each(|object| object.ensure_on_bed(false));
    }
}

/// cli_run_steps.cpp 596-614 `apply_skip_objects`: the loaded ids left out, `None` when nothing printable is left.
pub(crate) fn apply_skip_objects(options: &PartCOptions, model: &mut Model) -> Option<Vec<i32>> {
    let mut skipped = Vec::new();
    if options.skip_objects.is_empty() {
        return Some(skipped);
    }
    let wanted: BTreeSet<i32> = options.skip_objects.iter().copied().collect();
    let mut printable = 0;
    for instance in model.objects.iter_mut().flat_map(|object| &mut object.instances) {
        instance.use_loaded_id_for_label = true;
        if wanted.contains(&(instance.loaded_id as i32)) {
            instance.printable = false;
            skipped.push(instance.loaded_id as i32);
        } else if instance.printable {
            printable += 1;
        }
    }
    (printable > 0).then_some(skipped)
}
