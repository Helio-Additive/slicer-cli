//! What the command line says about a plate once its settings are applied, and what it refuses then: `configure_plate_checks`
//! of cli_plate_print.cpp (609-806). `Print::apply` counts the filaments of the new regions itself (PrintApply.cpp:2260-2274), so
//! the second time the command line applies the settings changes nothing.

use super::{used_filaments, volume_extruders};
use crate::gcode::pellet_g_code::is_pellet_printer;
use libslic3r::app_slice::plate_checks::{check_toolheads, warn_filament_not_defined, AppliedPlate, PlateRefusal};
use libslic3r::config::{ConfigOption, ConfigOptionResolver};
use libslic3r::custom_g_code::Type;
use libslic3r::filament_mixer::{expand_mixed_filaments, has_any_mixed_filament};
use libslic3r::model::{Model, ModelObject};
use libslic3r::print_config::config_def::{static_print_config_defaults, DynamicPrintConfig};
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::front_end::plain_object;
use std::collections::BTreeSet;

/// The checks in the order of `configure_plate_checks`.
pub fn check_applied_plate(plate: &AppliedPlate<'_>) -> Result<(), PlateRefusal> {
    let AppliedPlate { config, model, plate_id, .. } = *plate;
    if is_pellet_printer(config) && single_path_is_on(config, model) {
        // Not ported: PelletSinglePath.inc, PelletRouting.inc and PelletWallRibs.cpp of libslic3r/orcaslicer-pellet.
        return Err(PlateRefusal::error(format!(
            "Plate {} asks for the infill of a pellet printer in one path (single_path_mode), which slicer_cli-rust does not have yet. Slice it with slicer_cli-orcaslicer, or turn single_path_mode off.",
            plate_id.max(1)
        )));
    }
    warn_filament_not_defined(config, plate_id, &real_filaments(config, plate_extruders(config, model, plate_id)));
    let used = used_filaments(config, model).into_iter().map(|filament| filament as i32 + 1).collect();
    check_toolheads(config, plate_id, &real_filaments(config, used))
}

/// Whether a region of the plate has `single_path_mode` on: by the settings of the run, an object, a part or a height range.
fn single_path_is_on(config: &DynamicPrintConfig, model: Option<&Model>) -> bool {
    let on = |opt: Option<&dyn ConfigOption>| opt.and_then(|opt| opt.get_bool().ok()).unwrap_or(false);
    const KEY: &str = "single_path_mode";
    on(config.option(KEY))
        || model.is_some_and(|model| {
            model.objects.iter().any(|object| {
                on(object.config.option(KEY))
                    || object.volumes.iter().any(|volume| on(volume.config.option(KEY)))
                    || object.layer_config_ranges.values().any(|range| on(range.option(KEY)))
            })
        })
}

/// cli_plate_print.cpp:146-181 `real_filaments`: a mixed filament as the filaments it is made of.
pub(super) fn real_filaments(config: &DynamicPrintConfig, used: BTreeSet<i32>) -> BTreeSet<i32> {
    let is_mixed = config.booleans("filament_is_mixed");
    if !has_any_mixed_filament(is_mixed) || config.option("filament_mixed_components").is_none() {
        return used;
    }
    let zero_based: Vec<u32> = used.into_iter().filter(|&filament| filament >= 1).map(|filament| filament as u32 - 1).collect();
    expand_mixed_filaments(&zero_based, is_mixed, config.strings("filament_mixed_components")).into_iter().map(|filament| filament as i32 + 1).collect()
}

/// cli_arrange_geometry.cpp:160-380 `arrange_plate_extruders` (`PartPlate::get_extruders_under_cli`, PartPlate.cpp:3247-3410): the
/// filaments the plate's objects use, from 1. Without a model the plate has one object with no settings of its own.
pub(super) fn plate_extruders(config: &DynamicPrintConfig, model: Option<&Model>, plate_id: i32) -> BTreeSet<i32> {
    let global = |key: &str| config.option(key).or_else(|| static_print_config_defaults("FullPrintConfig").option(key)).and_then(|opt| opt.get_int().ok()).unwrap_or(0);
    let global_support = config.boolean("enable_support") || global("raft_layers") > 0;
    let mut plain = None;
    let objects: Vec<&ModelObject> = match model {
        Some(model) => model.objects.iter().filter(|object| object.instances.iter().any(|instance| instance.printable)).collect(),
        None => vec![plain.insert(plain_object())],
    };
    let mut extruders = Vec::new();
    for object in objects {
        let own = |key: &str| object.config.option(key).and_then(|opt| opt.get_int().ok());
        for volume in &object.volumes {
            extruders.extend(volume_extruders(volume, object));
        }
        // layer range
        extruders.extend(object.layer_config_ranges.values().filter(|range| range.has("extruder")).map(|range| range.opt_int("extruder")).filter(|&id| id > 0));
        let own_support = object.config.option("enable_support").and_then(|opt| opt.get_bool().ok());
        let support = match (own_support, own("raft_layers")) {
            (None, None) => global_support,
            (support, raft) => support.unwrap_or(false) || raft.is_some_and(|layers| layers > 0),
        };
        // 0 is "Default": the object's own value, then the global one. The two walls take each other's before that.
        let mut add = |keys: &[&str]| {
            let first = |value: &dyn Fn(&str) -> i32| keys.iter().map(|&key| value(key)).find(|&id| id != 0);
            extruders.extend(first(&|key| own(key).unwrap_or(0)).or_else(|| first(&global)));
        };
        if support {
            add(&["support_interface_filament"]);
            add(&["support_filament"]);
        }
        add(&["outer_wall_filament_id", "inner_wall_filament_id"]);
        add(&["inner_wall_filament_id", "outer_wall_filament_id"]);
        add(&["sparse_infill_filament_id"]);
        add(&["internal_solid_filament_id"]);
        add(&["top_surface_filament_id"]);
        add(&["bottom_surface_filament_id"]);
    }
    // The plate's tool changes.
    let filaments = config.strings("filament_colour").len() as i32;
    if let Some(info) = model.and_then(|model| model.plates_custom_gcodes.get(&(plate_id - 1).max(0))) {
        extruders.extend(info.gcodes.iter().filter(|item| item.gcode_type == Type::ToolChange && item.extruder <= filaments).map(|item| item.extruder));
    }
    extruders.into_iter().collect()
}
