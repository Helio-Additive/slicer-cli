//! src/cli_plate_arrange.cpp and src/cli_filament_map.cpp: the plate's bed check before its slice.

use super::{cli_bed_fit, cli_bed_size_text, cli_mm_text, emit_slicer_event, BedArrangement, DynamicPrintConfig, PostSliceRefusal};
use crate::bounding_box::BoundingBoxf3;
use crate::build_volume::{BuildVolume, ObjectState};
use crate::config::{ConfigOptionFloatsNullable, ConfigOptionPoints, ConfigOptionPointsGroups, ConfigOptionResolver};
use crate::model::{GlobalFeatureFilaments, Model, ModelInstanceEPrintVolumeState, ModelObject};
use crate::utils::{CLI_FILAMENT_CAN_NOT_MAP, CLI_NO_SUITABLE_OBJECTS, CLI_OBJECTS_PARTLY_INSIDE};

/// src/cli_plate_arrange.cpp:46-51 `object_world_bbox`.
pub(super) fn object_world_bbox(object: &ModelObject) -> BoundingBoxf3 {
    let mut bbox = BoundingBoxf3::new();
    for i in 0..object.instances.len() {
        bbox.merge_bb(&object.instance_bounding_box(i, false));
    }
    bbox
}

/// src/cli_plate_arrange.cpp:53-56 `object_size_text`.
fn object_size_text(bbox: &BoundingBoxf3) -> String {
    let size = bbox.size();
    format!("{} x {} x {} mm", cli_mm_text(size.x), cli_mm_text(size.y), cli_mm_text(size.z))
}

/// The sentence on stderr, the event on stdout, and the plate's failure (src/cli_result_json.cpp:127-138
/// `set_outcome_failure`).
fn refused(code: i32, detail: String, event: serde_json::Value) -> PostSliceRefusal {
    let refusal = PostSliceRefusal { code, detail };
    emit_slicer_event(&event);
    // src/cli_slice_plate.cpp:613
    eprintln!("Error: {}", refusal.error_string());
    refusal
}

/// src/cli_plate_arrange.cpp:73-170 `check_objects_inside_bed`: the per-plate gate before `Print::apply`.
/// `Model::update_print_volume_state` against the printer's bed, then an object partly over the edge is refused
/// (CLI_OBJECTS_PARTLY_INSIDE), and a plate with nothing fully inside (CLI_NO_SUITABLE_OBJECTS), and on a printer
/// whose nozzles each reach part of the bed a filament no extruder can print (CLI_FILAMENT_CAN_NOT_MAP). An
/// instance wholly outside keeps that state, and the print leaves it out. `model` holds the plate's instances in
/// the plate's frame.
///
/// `run` holds the arrangement's inputs for the replay behind the advice to turn an object that fits the bed only
/// turned (gate CLI_BED_FIT_ADVICE).
///
/// FIDELITY-NOTE: the replay arranges as Bambu Studio's engine does on every engine.
pub(super) fn check_objects_inside_bed(model: &mut Model, config: &DynamicPrintConfig, run: &BedArrangement) -> Result<(), PostSliceRefusal> {
    let Some(area) = config.option("printable_area").and_then(|o| o.as_any().downcast_ref::<ConfigOptionPoints>()).filter(|a| a.values.len() >= 3)
    else {
        return Ok(()); // no bed to check against
    };
    let mut height = config.option("printable_height").and_then(|o| o.get_float().ok()).unwrap_or(0.);
    if height <= 0. {
        height = 1e6;
    }
    // Per-extruder areas only when the printer states them completely; a padded or partial table would shrink
    // the bed the engine itself uses.
    let mut extruder_areas = Vec::new();
    let mut extruder_heights = Vec::new();
    if crate::engine::engine().front_end_checks_extruder_areas() {
        let groups = config.option("extruder_printable_area").and_then(|o| o.as_any().downcast_ref::<ConfigOptionPointsGroups>());
        let heights = config.option("extruder_printable_height").and_then(|o| o.as_any().downcast_ref::<ConfigOptionFloatsNullable>());
        if let (Some(groups), Some(heights)) = (groups, heights) {
            if groups.values.len() > 1 && groups.values.len() == heights.values.len() {
                let complete = groups.values.iter().zip(&heights.values).all(|(group, &height)| group.len() >= 3 && height > 0.);
                if complete {
                    extruder_areas = groups.values.clone();
                    extruder_heights = heights.values.clone();
                }
            }
        }
    }
    let extruder_count = extruder_areas.len();
    let build_volume = BuildVolume::new_from_config(area.values.clone(), height, extruder_areas, extruder_heights);
    let inside = model.update_print_volume_state(&build_volume);

    for object in &model.objects {
        for (i, instance) in object.instances.iter().enumerate() {
            if instance.print_volume_state != ModelInstanceEPrintVolumeState::ModelInstancePvsPartlyOutside {
                continue;
            }
            let mut detail = format!(
                "Object '{}' ({}) crosses the edge of the {} bed. Give --arrange 1 to re-arrange the plate on this bed, or use a \
                 printer with a bigger bed.",
                object.name,
                object_size_text(&object.instance_bounding_box(i, false)),
                cli_bed_size_text(config)
            );
            if crate::faithful_gate("CLI_BED_FIT_ADVICE") {
                if let Some(turn) = cli_bed_fit::oversized_fitting_z_rotation(object, i, config) {
                    let turned_fits = |turned: &mut Model| passes_bed_checks(turned, config, &build_volume, extruder_count);
                    let arrange_fits = || {
                        let mut plate = model.clone();
                        cli_bed_fit::plate_arranges(&mut plate, config, run, true) && passes_bed_checks(&mut plate, config, &build_volume, extruder_count)
                    };
                    detail += &cli_bed_fit::full_size_turn_advice(turn, object, i, run, turned_fits, arrange_fits);
                }
            }
            let event = serde_json::json!({"event": "plate_error", "tag": "ObjectPartlyOutsideBed", "object": object.name, "message": detail});
            return Err(refused(CLI_OBJECTS_PARTLY_INSIDE, detail, event));
        }
    }
    if inside == 0 {
        let mut detail = String::new();
        for object in &model.objects {
            if !detail.is_empty() {
                detail += " ";
            }
            detail += &format!("Object '{}' is {};", object.name, object_size_text(&object_world_bbox(object)));
        }
        detail += &format!(" the bed is {}.", cli_bed_size_text(config));
        let event = serde_json::json!({"event": "plate_error", "tag": "NoObjectInsideBed", "message": detail});
        return Err(refused(CLI_NO_SUITABLE_OBJECTS, detail, event));
    }
    // The reach check before the slice.
    if extruder_count > 1 {
        if let Some((detail, blocked)) = extruder_reach_refusal(model, config, &build_volume, extruder_count) {
            let event = serde_json::json!({"event": "plate_error", "tag": "FilamentCannotMapToExtruder", "filament": blocked, "message": detail});
            return Err(refused(CLI_FILAMENT_CAN_NOT_MAP, detail, event));
        }
    }
    Ok(())
}

/// src/cli_bed_fit.cpp:104-120 `passes_bed_checks`: the inside-bed checks a run makes before slicing. Every copy is
/// inside `build_volume`, and with more than one extruder area every mapped nozzle reaches its filament's parts.
fn passes_bed_checks(model: &mut Model, config: &DynamicPrintConfig, build_volume: &BuildVolume, extruder_count: usize) -> bool {
    model.update_print_volume_state(build_volume);
    let inside = |instance: &crate::model::ModelInstance| instance.print_volume_state == ModelInstanceEPrintVolumeState::ModelInstancePvsInside;
    model.objects.iter().all(|object| object.instances.iter().all(inside))
        && (extruder_count <= 1 || extruder_reach_refusal(model, config, build_volume, extruder_count).is_none())
}

/// src/cli_filament_map.cpp:158-247 `extruder_reach_refusal`: nozzles that each reach only part of the bed. A
/// one-filament object in an area some extruders do not reach makes its filament unprintable on those
/// (BambuStudio.cpp 7026-7052). In an automatic mode a filament no extruder can print ends the run, in a manual
/// mode a filament whose map names an extruder that cannot reach it (7254-7281, 7347-7355). The sentence and the
/// filament, `None` when every filament can be printed.
fn extruder_reach_refusal(model: &Model, config: &DynamicPrintConfig, build_volume: &BuildVolume, extruder_count: usize) -> Option<(String, i32)> {
    use crate::print_config::enums::FilamentMapMode;
    use std::collections::BTreeSet;
    let mut unprintable: Vec<BTreeSet<i32>> = vec![BTreeSet::new(); extruder_count];
    let global_features = GlobalFeatureFilaments::from_full_config(config);
    for object in &model.objects {
        let mut object_filaments = BTreeSet::new();
        for volume in &object.volumes {
            object_filaments.extend(volume.get_extruders(object, &global_features));
        }
        if object_filaments.len() != 1 {
            continue; // only a single-colour object is checked
        }
        for instance in &object.instances {
            // An instance the run leaves out restricts nothing.
            if !instance.printable || instance.print_volume_state != ModelInstanceEPrintVolumeState::ModelInstancePvsInside {
                continue;
            }
            let instance_matrix = instance.matrix();
            for volume in object.volumes.iter().filter(|volume| volume.is_model_part()) {
                let bbox = volume.get_convex_hull().transformed_bounding_box(&crate::model::eigen_mul_affine(&instance_matrix, &volume.matrix()));
                let mut inside_extruders = Vec::new();
                if build_volume.check_volume_bbox_state_with_extruder_areas(&bbox, &mut inside_extruders) != ObjectState::Limited {
                    continue;
                }
                let filaments = volume.get_extruders(object, &global_features);
                for (set, _) in unprintable.iter_mut().zip(&inside_extruders).filter(|(_, inside)| !**inside) {
                    set.extend(filaments.iter().copied());
                }
            }
        }
    }
    let mode = config
        .option("filament_map_mode")
        .and_then(|o| o.get_int().ok())
        .map_or(FilamentMapMode::FmmAutoForFlush, FilamentMapMode::from_i32);
    let manual = matches!(mode, FilamentMapMode::FmmManual | FilamentMapMode::FmmNozzleManual);
    let mut blocked = 0;
    let mut blocked_extruder = 0;
    if manual {
        if config.option("filament_map").is_some() {
            for (index, &extruder) in crate::gcode::wipe_tower::cfg_ints(config, "filament_map").iter().enumerate() {
                if extruder >= 1 && extruder <= unprintable.len() as i32 && unprintable[extruder as usize - 1].contains(&(index as i32 + 1)) {
                    blocked = index as i32 + 1;
                    blocked_extruder = extruder;
                    break;
                }
            }
        }
    } else {
        let mut everywhere = unprintable[0].clone();
        for other in &unprintable[1..] {
            everywhere = everywhere.intersection(other).copied().collect();
        }
        if let Some(&first) = everywhere.iter().next() {
            blocked = first;
        }
    }
    if blocked == 0 {
        return None;
    }
    let sentence = if manual {
        let side = match (unprintable.len(), blocked_extruder) {
            (2, 1) => " (left)",
            (2, _) => " (right)",
            _ => "",
        };
        format!(
            "Filament {blocked} prints an object placed where extruder {blocked_extruder}{side} cannot reach, and the filament map names \
             that extruder for it. Give it the other extruder in --filament-map, or move the object to where both nozzles reach \
             (--arrange 1)."
        )
    } else {
        format!(
            "Filament {blocked} prints objects placed where no single extruder reaches all of them. Move the objects to where both \
             nozzles reach (--arrange 1)."
        )
    };
    Some((sentence, blocked))
}
