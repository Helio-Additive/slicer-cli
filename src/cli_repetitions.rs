//! src/cli_repetitions.cpp: `--repetitions`, the copies of a plate beside the originals.

use std::collections::BTreeSet;

use anyhow::Result;
use libslic3r::app_slice::emit_event;
use libslic3r::app_slice::run_steps::set_tower_entry;
use libslic3r::model::Model;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use serde_json::json;

/// The corner a new plate's prime tower stands in (PartPlate.cpp 68-74), and that of a printer whose bed moves along Y.
const WIPE_TOWER_DEFAULT: (f64, f64) = (165., 250.);
const I3_WIPE_TOWER_DEFAULT: (f64, f64) = (0., 250.);

/// cli_repetitions.cpp 18-24 `printable_objects`
fn printable_objects(model: &Model) -> i32 {
    model.objects.iter().flat_map(|object| &object.instances).filter(|instance| instance.printable).count() as i32
}

/// cli_repetitions.cpp 33-46 `copy_arrange_result`
fn copy_arrange_result(from: &Model, to: &mut Model) {
    for (source, destination) in from.objects.iter().zip(&mut to.objects) {
        for (source, destination) in source.instances.iter().zip(&mut destination.instances) {
            destination.set_offset(&source.get_offset());
            destination.set_rotation(&source.get_rotation());
        }
        destination.invalidate_bounding_box();
    }
}

/// cli_repetitions.cpp 50-90 `duplicate_all_instance`: every instance of the plate copied as an object of its own; a skipped one
/// is made unprintable instead.
fn duplicate_all_instance(model: &mut Model, dup_count: i32, skip_ids: &BTreeSet<i32>) {
    let old_list: Vec<(usize, usize)> =
        model.objects.iter().enumerate().flat_map(|(object, o)| (0..o.instances.len()).map(move |instance| (object, instance))).collect();
    for (object_index, instance_index) in old_list {
        let instance = &mut model.objects[object_index].instances[instance_index];
        if skip_ids.contains(&(instance.loaded_id as i32)) {
            instance.printable = false;
            continue;
        }
        // Out of the list while it is copied; its copies stand at the end.
        let object = model.objects.remove(object_index);
        for index in 0..dup_count {
            let copy = model.add_object_clone(&object);
            copy.name = format!("{}_{}", object.name, index + 1);
            for other in (0..copy.instances.len()).rev() {
                if other != instance_index {
                    copy.delete_instance(other);
                }
            }
        }
        model.objects.insert(object_index, object);
    }
    for instance in model.objects.iter_mut().flat_map(|object| &mut object.instances).filter(|instance| instance.printable) {
        instance.loaded_id = instance.id().id;
        while skip_ids.contains(&(instance.loaded_id as i32)) {
            instance.loaded_id += 1;
        }
    }
}

/// cli_repetitions.cpp 92-181 `arrange_repetitions`: as many copies as fit, at most `duplicate_count`. `arrange` places the
/// objects of a model and tells how many landed on the plate, and whether all did. Returns the copies kept.
pub(crate) fn arrange_repetitions(
    model: &mut Model, config: &mut DynamicPrintConfig, plate_index: usize, mut duplicate_count: i32, skip_ids: &BTreeSet<i32>,
    arrange: impl Fn(&mut Model, &mut DynamicPrintConfig) -> Result<(i32, bool)>,
) -> Result<i32> {
    // The search runs on a copy; the iteration it settles on is done once more on the model itself.
    let original_model = model.clone();
    let original_config = config.clone();
    let mut work = Model::new();
    let originals = printable_objects(model);
    let i3 = libslic3r::app_slice::run_steps::printer_is_i3(config);
    let tower = if i3 { I3_WIPE_TOWER_DEFAULT } else { WIPE_TOWER_DEFAULT };
    let (mut low, mut up) = (0, duplicate_count);
    // The copies kept, and the count the search settled on.
    let kept = loop {
        work.assign_copy(&original_model);
        *config = original_config.clone();
        duplicate_all_instance(&mut work, duplicate_count, skip_ids);
        set_tower_entry(config, plate_index, tower);
        let single_object = printable_objects(&work) == duplicate_count + 1 && originals == 1;
        let (landed, all_landed) = arrange(&mut work, config)?;
        if all_landed {
            if single_object || duplicate_count == up || duplicate_count == up - 1 {
                break Some((duplicate_count, duplicate_count));
            }
            low = duplicate_count;
            duplicate_count = (up + low) / 2;
            continue;
        }
        if single_object {
            break (landed > 1).then_some((landed - 1, duplicate_count));
        }
        if duplicate_count == 1 {
            duplicate_count = 0;
        } else if duplicate_count == low {
            up = duplicate_count;
            low -= 1;
            duplicate_count -= 1;
        } else {
            up = duplicate_count;
            duplicate_count = (up + low) / 2;
        }
        if duplicate_count == 0 {
            break None;
        }
    };
    let copies = kept.map_or(0, |(copies, _)| copies);
    let message = match kept {
        Some((_, chosen)) => {
            duplicate_all_instance(model, chosen, skip_ids);
            copy_arrange_result(&work, model);
            format!("--repetitions: {copies} cop{} placed beside the original", if copies == 1 { "y" } else { "ies" })
        }
        None => {
            // No copy placed: the plate is printed as it was, its own tower included.
            *config = original_config;
            "--repetitions: no copy fitted beside the original; the plate is printed as it was".to_owned()
        }
    };
    emit_event(&json!({"event": "arranged", "tag": "RepetitionsPlaced", "copies": copies, "message": message}));
    Ok(copies)
}
