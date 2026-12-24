//! Functions of Print.cpp over the print that `Print::apply()` leaves, before anything is sliced: the shared
//! `libslic3r::print::faithful::Print`, which has the objects, instances and regions of the C++.

use crate::config_access::ConfigAccess;
use crate::gcode::wipe_tower2::plan::extract_wipe_volumes;
use crate::libslic3r::scale_;
use crate::mixed_filament::mixed_filament_manager;
use crate::print::{model_object_extruders, skirt_flow, TL_SMOOTH};
use crate::print_config::enums::{DraftShield, SkirtType};
use crate::print_object::has_brim;
use crate::print_region::collect_object_printing_extruders;
use libslic3r::geometry::geometry::Vec3d;
use libslic3r::libslic3r::sort_remove_duplicates;
use libslic3r::print::faithful::Print;
use libslic3r::print_config::config_def::DynamicPrintConfig;

/// Print.cpp:908-943 `std::vector<unsigned int> Print::object_extruders() const`. Returns 0-based indices of used extruders.
pub fn object_extruders(print: &Print) -> Vec<u32> {
    let mut extruders: Vec<u32> = Vec::new();
    if print.m_objects.is_empty() {
        return extruders;
    }

    // Orca: Collect extruders from all regions.
    let print_has_brim = print.m_objects.iter().any(|object| has_brim(object, print));
    for idx in 0..print.num_print_regions() {
        collect_object_printing_extruders(print.config(), print.get_print_region(idx).borrow().config(), print_has_brim, &mut extruders);
    }
    for object in print.objects() {
        model_object_extruders(object.model_object(print), &mut extruders);
    }
    sort_remove_duplicates(&mut extruders);
    extruders
}

/// Print.cpp:945-981 `std::vector<unsigned int> Print::support_material_extruders() const`. Returns 0-based indices of used
/// extruders.
pub fn support_material_extruders(print: &Print) -> Vec<u32> {
    let supported = print.objects().iter().filter(|object| object.has_support_material()).map(|object| object.config());
    support_extruders_of(supported, print.config().floats("filament_diameter").len() as u32, || object_extruders(print))
}

/// [`support_material_extruders`] of the objects with supports or a raft, by their configurations.
pub fn support_extruders_of<'c>(
    objects: impl Iterator<Item = &'c DynamicPrintConfig>,
    num_extruders: u32,
    object_extruders: impl Fn() -> Vec<u32>,
) -> Vec<u32> {
    let mut extruders: Vec<u32> = Vec::new();
    let mut support_uses_current_extruder = false;
    for config in objects {
        for key in ["support_filament", "support_interface_filament"] {
            let filament = config.int(key);
            if filament == 0 {
                support_uses_current_extruder = true;
            } else {
                let i = filament as u32 - 1;
                extruders.push(if i >= num_extruders { 0 } else { i });
            }
        }
    }

    if support_uses_current_extruder {
        // Add all object extruders to the support extruders as it is not know which one will be used to print supports.
        extruders.extend(object_extruders());
    }

    sort_remove_duplicates(&mut extruders);
    extruders
}

/// Print.cpp:983-1026 `std::vector<unsigned int> Print::extruders(bool conside_custom_gcode) const`. Returns 0-based indices
/// of used extruders.
pub fn extruders(print: &Print, conside_custom_gcode: bool) -> Vec<u32> {
    let mut extruders = object_extruders(print);
    extruders.extend(support_material_extruders(print));
    sort_remove_duplicates(&mut extruders);
    add_print_extruders(&mut extruders, print.config(), conside_custom_gcode.then_some(&print.m_model), has_wipe_tower(print.config()));
    extruders
}

/// Print.cpp:990-1025: the extruders of the custom G-code (`model` is given where they count) and of the wipe tower.
pub fn add_print_extruders(extruders: &mut Vec<u32>, config: &DynamicPrintConfig, model: Option<&libslic3r::model::Model>, has_wipe_tower: bool) {
    if let Some(model) = model {
        let num_filaments = mixed_filament_manager(config).total_filaments(config.strings("filament_colour").len()) as i32;
        if let Some(info) = model.plates_custom_gcodes.get(&model.curr_plate_index) {
            for item in &info.gcodes {
                if item.gcode_type == libslic3r::custom_g_code::Type::ToolChange && item.extruder <= num_filaments {
                    extruders.push((item.extruder - 1) as u32);
                }
            }
        }
    }

    // The wipe tower extruder can also be set. When the wipe tower is enabled and it will be generated,
    // append its extruder into the list too.
    let wipe_tower_filament = config.int("wipe_tower_filament");
    if has_wipe_tower && wipe_tower_filament != 0 && extruders.len() > 1 {
        extruders.push((wipe_tower_filament - 1) as u32); // the config value is 1-based
    }

    sort_remove_duplicates(extruders);
}

/// Print.cpp:3157-3166 `bool Print::has_wipe_tower() const`
pub fn has_wipe_tower(config: &DynamicPrintConfig) -> bool {
    if config.boolean("enable_prime_tower") {
        if enable_timelapse_print(config) {
            return true;
        }
        return !config.boolean("spiral_mode") && config.floats("filament_diameter").len() > 1;
    }
    false
}

/// Print.cpp:3202-3205 `bool Print::enable_timelapse_print() const`
pub fn enable_timelapse_print(config: &DynamicPrintConfig) -> bool {
    config.int("timelapse_type") == TL_SMOOTH
}

/// Print.cpp:516-524 `static float effective_max_wipe_tower_volume(const PrintConfig& config)`. Without a filament it is the
/// prime volume, as an empty maximum gives.
fn effective_max_wipe_tower_volume(config: &DynamicPrintConfig) -> f32 {
    let minimal = config.floats("filament_minimal_purge_on_wipe_tower").iter().copied().fold(f64::NEG_INFINITY, f64::max);
    (config.float("prime_volume") as f32).max(minimal as f32)
}

/// Print.cpp:3168-3200 `const WipeTowerData &Print::wipe_tower_data(size_t filaments_cnt) const`: the depth it takes for the
/// tower before the step `psWipeTower` is done.
pub fn estimated_wipe_tower_depth(config: &DynamicPrintConfig, filaments_cnt: usize) -> f32 {
    if filaments_cnt == 0 {
        return 0.;
    }
    let width = config.float("prime_tower_width");
    let layer_height = 0.2; // hard code layer height
    if config.boolean("purge_in_prime_tower") && config.boolean("single_extruder_multi_material") {
        // Calculating depth should take into account currently set wiping volumes.
        // For a long time, the initial preview would just use 900/width per toolchange (15mm on a 60mm wide tower)
        // and it worked well enough. Let's try to do slightly better by accounting for the purging volumes.
        let max_wipe_volumes: Vec<f32> =
            extract_wipe_volumes(config).iter().map(|v| v.iter().copied().fold(f32::NEG_INFINITY, f32::max)).collect();
        let mut maximum = max_wipe_volumes.iter().fold(0f32, |sum, volume| sum + volume);
        maximum = maximum * filaments_cnt as f32 / max_wipe_volumes.len() as f32;

        // Orca: it's overshooting a bit, so let's reduce it a bit
        maximum = (maximum as f64 * 0.6) as f32;
        (maximum as f64 / (layer_height * width)) as f32
    } else {
        let wipe_volume = effective_max_wipe_tower_volume(config) as f64;
        if filaments_cnt == 1 && enable_timelapse_print(config) {
            (wipe_volume / (layer_height * width)) as f32
        } else {
            (wipe_volume * (filaments_cnt - 1) as f64 / (layer_height * width)) as f32
        }
    }
}

/// Print.hpp:1031-1033 `bool Print::is_all_objects_are_short() const`
fn is_all_objects_are_short(print: &Print) -> bool {
    let nozzle_height = scale_(print.config().float("nozzle_height"));
    print.objects().iter().all(|object| (object.height() as f64) < nozzle_height)
}

/// Print.cpp:3583-3604 `std::tuple<float, float> Print::object_skirt_offset(double margin_height) const`: how far the skirt of
/// an object reaches beyond the clearance of the extruder, and how wide the skirt is.
pub fn object_skirt_offset(print: &Print, margin_height: f64) -> Result<(f32, f32), String> {
    let config = print.config();
    let skirt_loops = config.int("skirt_loops");
    if skirt_loops == 0 || config.int("skirt_type") != SkirtType::StPerObject as i32 {
        return Ok((0., 0.));
    }

    let largest = |key: &str| config.floats(key).iter().copied().fold(f64::NEG_INFINITY, f64::max) as f32;
    let max_nozzle_diameter = largest("nozzle_diameter");
    let max_layer_height = largest("max_layer_height");
    let line_width = config.float_or_percent("initial_layer_line_width").get_abs_value(max_nozzle_diameter as f64) as f32;
    let flow = skirt_flow(config, print.objects().first().ok_or("the print has no object")?.config())?;
    let object_skirt_witdh = ((skirt_loops - 1) as f32).mul_add(flow.spacing() as f32, flow.width() as f32);

    let skirt_distance = config.float("skirt_distance");
    let clearance_radius = config.float("extruder_clearance_radius");
    let object_skirt_offset = if is_all_objects_are_short(print) {
        (skirt_distance + object_skirt_witdh as f64) as f32
    } else if config.int("draft_shield") == DraftShield::DsEnabled as i32
        || (config.int("skirt_height") as f32 * max_layer_height) as f64 > config.float("nozzle_height") - margin_height
    {
        (skirt_distance + line_width as f64) as f32
    } else if skirt_distance + object_skirt_witdh as f64 > clearance_radius / 2. {
        (skirt_distance + object_skirt_witdh as f64 - clearance_radius / 2.) as f32
    } else {
        return Ok((0., 0.));
    };
    Ok((object_skirt_offset, object_skirt_witdh))
}

/// `obj_distance` of `sequential_print_clearance_valid()` (Print.cpp:1133-1135). Shrink the extruder_clearance_radius a tiny
/// bit, so that if the object arrangement algorithm placed the objects exactly by satisfying the extruder_clearance_radius,
/// this test will not trigger collision.
pub fn sequential_object_distance(print: &Print, object_skirt_offset: f32) -> f32 {
    const MAX_OUTER_NOZZLE_DIAMETER: f32 = 4.;
    if is_all_objects_are_short(print) {
        scale_((0.5 * MAX_OUTER_NOZZLE_DIAMETER).max(object_skirt_offset) as f64 - 0.1) as f32
    } else {
        scale_(0.5f64.mul_add(print.config().float("extruder_clearance_radius"), object_skirt_offset as f64) - 0.1) as f32
    }
}

/// Print.cpp:3654-3671 `bool Print::has_same_shrinkage_compensations() const`. Orca: Implement prusa's filament shrink
/// compensation approach. Returns if all used filaments have same shrinkage compensations.
pub fn has_same_shrinkage_compensations(config: &DynamicPrintConfig, extruders: &[u32]) -> bool {
    let Some(&front) = extruders.first() else { return false };
    ["filament_shrink", "filament_shrinkage_compensation_z"]
        .iter()
        .all(|key| extruders.iter().all(|&extruder| config.float_at(key, front as usize) == config.float_at(key, extruder as usize)))
}

/// Whether [`shrinkage_compensation`] of a print with these settings can be another one than 1.
pub fn filaments_compensate_shrinkage(config: &DynamicPrintConfig) -> bool {
    ["filament_shrink", "filament_shrinkage_compensation_z"].iter().any(|key| config.floats(key).iter().any(|&percent| percent != 100.))
}

/// Print.cpp:3674-3688 `Vec3d Print::shrinkage_compensation() const`. Orca: Implement prusa's filament shrink compensation
/// approach, but amended so 100% from the user is the equivalent to 0 in orca. Returns scaling for each axis representing
/// shrinkage compensations in each axis.
pub fn shrinkage_compensation(config: &DynamicPrintConfig, extruders: &[u32]) -> Vec3d {
    if !has_same_shrinkage_compensations(config, extruders) {
        return Vec3d::new(1., 1., 1.);
    }
    let first_extruder = extruders[0] as usize;
    let xy_compensation = 100.0 / config.float_at("filament_shrink", first_extruder);
    let z_compensation = 100.0 / config.float_at("filament_shrinkage_compensation_z", first_extruder);
    Vec3d::new(xy_compensation, xy_compensation, z_compensation)
}
