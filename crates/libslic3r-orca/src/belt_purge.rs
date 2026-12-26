//! OrcaSlicer's `BeltPurge.cpp`: the purge tower of a belt printer. A prism among the objects takes the purges of the changes of
//! filament the way an object with `flush_into_objects` does, and there is no wipe tower.
//!
//! The C++ keeps what it cuts from the prism to restore it before the next plan of the same print; a print is planned once here.

use crate::gcode::tool_ordering::get_flush_volumes_matrix;
use crate::print::wipe_tower::WipeTowerStep;
use crate::print::{object_config, Print};
use crate::belt_brim::BeltBrim;
use libslic3r::libslic3r::EPSILON;
use libslic3r::print_base::{SlicingNotificationType, StepWarning, WarningLevel};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_config::enums::PrintSequence;
use libslic3r::config::ConfigEnum;
use libslic3r::print_object::PrintObject;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::gcode::tool_ordering::{collections, WipingExtrusions};
use libslic3r_snapmaker::print::EntityPlace;
use std::collections::BTreeMap;
use std::sync::Arc;

fn is_prism(object: &PrintObject) -> bool {
    object_config(object).boolean("belt_purge_tower_object")
}

/// `belt_purge_tower_object` of the first object with layers.
fn prism_of(objects: &[PrintObject]) -> Option<usize> {
    objects.iter().position(|object| is_prism(object) && !object.layers.is_empty())
}

/// BeltPurge.cpp:49-62 `bool Print::has_belt_purge_tower() const`
pub fn has_belt_purge_tower<'a>(config: &DynamicPrintConfig, mut object_configs: impl Iterator<Item = &'a DynamicPrintConfig>) -> bool {
    config.boolean("belt_printer")
        && config.boolean("enable_belt_purge_tower")
        && !config.boolean("spiral_mode")
        && config.floats("filament_diameter").len() > 1
        && object_configs.any(|object| object.boolean("belt_purge_tower_object"))
}

/// Print.cpp:3697: the step `psWipeTower` plans the purges into the prism.
pub fn plans_belt_purge(live: &libslic3r::print::Print) -> bool {
    let config = live.config().engine_options.get();
    has_belt_purge_tower(config, live.objects().iter().map(object_config)) && config.int("print_sequence") != PrintSequence::ByObject.to_int()
}

/// BeltPurge.cpp:87-146 `void Print::_align_belt_purge_layers()`: shifts the layers of every object onto the grid of the tallest one,
/// so that the prism has a layer wherever another object changes the filament.
pub fn align_belt_purge_layers(live: &mut libslic3r::print::Print) {
    let objects = live.objects();
    let Some(prism) = prism_of(objects) else { return };
    let h = object_config(&objects[prism]).float("layer_height");
    if h <= EPSILON {
        return;
    }
    // Where the grid of an object lies within a layer height: the same for all its layers above the first.
    let grid_offset = |object: &PrintObject| {
        let z = object.layers[0].print_z;
        (-(z / h).floor()).mul_add(h, z)
    };

    // The tallest object that is not the prism.
    let mut reference: Option<(&PrintObject, f64)> = None;
    for object in objects.iter().filter(|object| !is_prism(object)) {
        let Some(top) = object.layers.last().map(|layer| layer.print_z) else { continue };
        if reference.is_none_or(|(_, reference_top)| top > reference_top) {
            reference = Some((object, top));
        }
    }
    let Some((reference, _)) = reference else { return };
    let ref_offset = grid_offset(reference);

    let deltas: Vec<f64> = objects
        .iter()
        .map(|object| {
            if object.layers.is_empty() {
                return 0.;
            }
            let delta = ref_offset - grid_offset(object);
            if delta > 0.5 * h {
                delta - h
            } else if delta <= -0.5 * h {
                delta + h
            } else {
                delta
            }
        })
        .collect();
    for (object, delta) in live.objects_mut().iter_mut().zip(deltas) {
        belt_shift_layer_grid(object, delta);
    }
}

/// BeltPurge.cpp:348-372 `void PrintObject::belt_shift_layer_grid(double delta)`
fn belt_shift_layer_grid(object: &mut PrintObject, delta: f64) {
    if delta.abs() < EPSILON {
        return;
    }
    for layer in object.layers.iter_mut().chain(&mut object.support_layers) {
        layer.print_z += delta;
    }
    // The bands of the brim below the first layer have a height of their own.
    if let Some(brim) = object.engine_brim.as_ref().and_then(|brim| brim.downcast_ref::<BeltBrim>()) {
        let mut brim = brim.clone();
        for band in &mut brim.prologue {
            band.print_z += delta;
        }
        object.engine_brim = Some(Arc::new(brim));
    }
    object.belt_floor.z_shift += delta;
}

/// BeltPurge.cpp:153-340 `void Print::_plan_belt_purge()`, after the layers are aligned and `step` has the tool ordering of the print:
/// marks what of the prism is printed with each new filament, and takes the layers and the fills it does not need from it.
pub fn plan_belt_purge(live: &mut libslic3r::print::Print, step: &mut WipeTowerStep) -> Result<(), String> {
    // Is there any filament change at all? The first layer may be a band of the brim, so `ToolOrdering::has_wipe_tower()` does not
    // tell.
    let first_extruder = step.tool_ordering.first_extruder();
    let mut cur = first_extruder;
    let any_change = step.tool_ordering.layer_tools().iter().flat_map(|lt| &lt.extruders).any(|&e| std::mem::replace(&mut cur, e) != e);
    if !any_change {
        return Ok(());
    }

    // Nothing above the tallest printed object, its supports included, needs another filament: the prism ends at the last change
    // below that. A prism without any such change stays whole.
    let mut obj_top_z = -1.0f64;
    for object in live.objects().iter().filter(|object| !is_prism(object)) {
        for top in [object.layers.last(), object.support_layers.last()].into_iter().flatten() {
            obj_top_z = obj_top_z.max(top.print_z);
        }
    }
    let mut last_tc_z = -1.0;
    let mut cur = first_extruder;
    for lt in step.tool_ordering.layer_tools() {
        if obj_top_z >= 0. && lt.print_z > obj_top_z + EPSILON {
            break;
        }
        for &e in &lt.extruders {
            if e != cur {
                last_tc_z = lt.print_z;
                cur = e;
            }
        }
    }
    let prism = prism_of(live.objects());
    if let Some(prism) = prism.filter(|_| last_tc_z >= 0.) {
        // BeltPurge.cpp:381-398 `belt_truncate_layers_above()`
        let layers = &mut live.objects_mut()[prism].layers;
        let keep = layers.iter().rposition(|layer| layer.print_z <= last_tc_z + EPSILON).map_or(0, |last| last + 1);
        layers.truncate(keep);
    }

    // The prism takes a purge only where one of its layers lies at the height of the change.
    let prism = prism_of(live.objects());
    let mut dropped: Vec<EntityPlace> = Vec::new();
    let mut total_leftover = 0.0f32;
    let mut worst_layer_leftover = 0.0f32;
    let mut worst_layer_z = 0.;
    {
        let print = Print::with_configs_of(live, step)?;
        let config = print.config();
        // The full flush matrix for several filaments on one extruder where the tower purges, the prime volume otherwise.
        let number_of_extruders = config.strings("filament_colour").len();
        let flush_matrix: Vec<f32> =
            get_flush_volumes_matrix(config.floats("flush_volumes_matrix"), 0, config.floats("nozzle_diameter").len()).iter().map(|&v| v as f32).collect();
        let use_flush_matrix = config.boolean("purge_in_prime_tower") && config.boolean("single_extruder_multi_material");
        let flush_multiplier = config.float_at("flush_multiplier", 0) as f32;
        let prime_volume = config.float("prime_volume") as f32;

        let mut current_extruder_id = first_extruder;
        for layer_tools in step.tool_ordering.layer_tools_mut() {
            let mut layer_leftover = 0.0f32;
            for extruder_id in layer_tools.extruders.clone() {
                if extruder_id == current_extruder_id {
                    continue;
                }
                let volume_to_wipe = if use_flush_matrix {
                    flush_matrix[current_extruder_id as usize * number_of_extruders + extruder_id as usize] * flush_multiplier
                } else {
                    prime_volume
                };
                layer_leftover += layer_tools.mark_wiping_extrusions(&print, current_extruder_id, extruder_id, volume_to_wipe);
                current_extruder_id = extruder_id;
            }

            // What no change of this layer took from the fills of the prism is not printed; its walls stay whole.
            let mut unclaimed: Vec<EntityPlace> = Vec::new();
            if let Some(prism) = prism {
                let object = &print.objects()[prism];
                if let Some(layer) = object.get_layer_at_printz(layer_tools.print_z, EPSILON).map(|idx| &object.layers[idx]) {
                    let fills = layer.regions().iter().flat_map(|layerm| collections(&layerm.fills)).map(|fill| print.entity_place(fill));
                    unclaimed.extend(fills.filter(|&place| !layer_tools.wiping_extrusions.is_entity_overridden(place, prism, 0)));
                }
            }

            layer_tools.ensure_perimeters_infills_order(&print, &unclaimed);
            dropped.append(&mut unclaimed);
            if layer_leftover > 0. {
                total_leftover += layer_leftover;
                if layer_leftover > worst_layer_leftover {
                    worst_layer_leftover = layer_leftover;
                    worst_layer_z = layer_tools.print_z;
                }
            }
        }
    }
    if let Some(prism) = prism {
        belt_drop_unclaimed_fills(&mut live.objects_mut()[prism], &dropped, step.tool_ordering.layer_tools_mut().iter_mut().map(|lt| &mut lt.wiping_extrusions));
    }

    if total_leftover > 1. {
        live.step_warnings.add(StepWarning {
            message: format!(
                "The belt purge tower cannot absorb the full purge volume: {} mm³ in total could not be purged (worst layer: {} mm³ at height {worst_layer_z:.2}). The print may show color bleeding. Increase the belt purge tower width, or reduce flushing volumes.",
                total_leftover.ceil() as i32,
                worst_layer_leftover.ceil() as i32
            ),
            message_type: SlicingNotificationType::SlicingDefaultNotification,
            warning_level: WarningLevel::Critical,
            step: PS_WIPE_TOWER,
            object: None,
        });
    }
    Ok(())
}

/// Print.hpp:108-121 `enum PrintStep`: `psWipeTower`
const PS_WIPE_TOWER: i32 = 0;

/// BeltPurge.cpp:406-432 `belt_drop_unclaimed_fills()`, for all layers at once. An entity is known by its place, so those behind a
/// dropped one get theirs anew in the overrides.
fn belt_drop_unclaimed_fills<'a>(prism: &mut PrintObject, dropped: &[EntityPlace], wiping_extrusions: impl Iterator<Item = &'a mut WipingExtrusions>) {
    // The places of the dropped fills of each region of each layer, in ascending order.
    let mut dropped_of: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
    for place in dropped {
        dropped_of.entry((place.layer_idx, place.region_idx)).or_default().push(place.idx);
    }
    for (&(layer_idx, region_idx), places) in &dropped_of {
        let mut idx = 0;
        prism.layers[layer_idx].regions_mut()[region_idx].fills.entities.retain(|_| {
            idx += 1;
            places.binary_search(&(idx - 1)).is_err()
        });
    }
    let Some(prism_idx) = dropped.first().map(|place| place.object_idx) else { return };
    for overrides in wiping_extrusions {
        overrides.move_entities(|place| match dropped_of.get(&(place.layer_idx, place.region_idx)) {
            Some(places) if place.is_fill && place.object_idx == prism_idx => EntityPlace { idx: place.idx - places.partition_point(|&idx| idx < place.idx), ..place },
            _ => place,
        });
    }
}
