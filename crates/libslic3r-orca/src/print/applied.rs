//! Functions of Print.cpp and PrintApply.cpp over the print that `Print::apply()` leaves, before anything is sliced: the
//! shared `libslic3r::print::faithful::Print`, which has the objects, instances and regions of the C++.

use crate::front_end::{append_model_object_extruders, append_support_extruders, append_tool_change_extruders, append_wipe_tower_extruder, volume_extruders};
use crate::print_apply::{object_config_from_model_object, region_config_from_model_volume};
use crate::print_region::collect_object_printing_extruders;
use libslic3r::filament_mixer::expand_mixed_filaments;
use libslic3r::geometry::geometry::Vec3d;
use libslic3r::libslic3r::sort_remove_duplicates;
use libslic3r::print::faithful::{Print, PrintObject};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::print_object::has_brim;

/// Print.cpp:689-703 `std::vector<unsigned int> Print::object_extruders() const`. Returns 0-based indices of used extruders.
pub fn object_extruders(print: &Print) -> Vec<u32> {
    let mut extruders: Vec<u32> = Vec::new();

    // Orca: Collect extruders from all regions.
    let print_has_brim = print.m_objects.iter().any(|object| has_brim(object, print));
    for idx in 0..print.num_print_regions() {
        collect_object_printing_extruders(print.config(), print.get_print_region(idx).borrow().config(), print_has_brim, &mut extruders);
    }

    for object in print.objects() {
        append_model_object_extruders(object.model_object(print), &mut extruders);
    }
    sort_remove_duplicates(&mut extruders);
    extruders
}

/// `std::vector<unsigned int> PrintObject::object_extruders() const` (PrintObject.cpp): 0-based indices of extruders used to
/// print the object (without brim, support and other helper extrusions). `object` may be taken out of `print`.
pub fn object_extruders_of(object: &PrintObject, print: &Print) -> Vec<u32> {
    let mut extruders: Vec<u32> = Vec::new();
    let print_has_brim = has_brim(object, print) || print.m_objects.iter().any(|object| has_brim(object, print));
    for region in object.all_regions() {
        collect_object_printing_extruders(print.config(), region.borrow().config(), print_has_brim, &mut extruders);
    }
    let model_object = object.model_object(print);
    for volume in &model_object.volumes {
        extruders.extend(volume_extruders(volume, model_object).into_iter().map(|extruder| (extruder - 1) as u32));
    }
    sort_remove_duplicates(&mut extruders);
    extruders
}

/// Print.cpp:730-748 `std::vector<unsigned int> Print::support_material_extruders() const`. Returns 0-based indices of used
/// extruders.
pub fn support_material_extruders(print: &Print) -> Vec<u32> {
    let mut extruders: Vec<u32> = Vec::new();
    let mut support_uses_current_extruder = false;
    let num_extruders = print.config().floats("filament_diameter").len() as u32;

    for object in print.objects() {
        if object.has_support_material() && append_support_extruders(object.config(), num_extruders, &mut extruders) {
            support_uses_current_extruder = true;
        }
    }

    if support_uses_current_extruder {
        // Add all object extruders to the support extruders as it is not know which one will be used to print supports.
        extruders.extend(object_extruders(print));
    }

    sort_remove_duplicates(&mut extruders);
    extruders
}

/// Print.cpp:776-786 `std::vector<unsigned int> Print::extruders(bool conside_custom_gcode) const`. Returns 0-based indices
/// of used extruders.
pub fn extruders(print: &Print, conside_custom_gcode: bool) -> Vec<u32> {
    let mut extruders = object_extruders(print);
    extruders.extend(support_material_extruders(print));

    if conside_custom_gcode {
        append_tool_change_extruders(print.config(), &print.m_model, &mut extruders);
    }
    append_wipe_tower_extruder(print.config(), &mut extruders);
    sort_remove_duplicates(&mut extruders);
    extruders
}

/// Whether [`shrinkage_compensation`] of a print with these settings can be another one than 1.
pub fn filaments_compensate_shrinkage(config: &DynamicPrintConfig) -> bool {
    ["filament_shrink", "filament_shrinkage_compensation_z"].iter().any(|key| config.floats(key).iter().any(|&percent| percent != 100.))
}

/// PrintApply.cpp:1274-1346 `void Print::update_shrinkage_compensation(size_t num_extruders, std::vector<int>
/// &variant_index)`: `m_shrinkage_compensation`, the scaling of each axis. 1 in every axis where the filaments of the model
/// disagree.
pub fn shrinkage_compensation(print: &Print) -> Vec3d {
    let m_config = print.config();
    let num_extruders = m_config.floats("filament_diameter").len();
    let set_compensation = |extruder: u32| {
        // 100% from the user is the equivalent to 0 in orca.
        let xy_compensation = 100.0 / m_config.float_at("filament_shrink", extruder as usize);
        let z_compensation = 100.0 / m_config.float_at("filament_shrinkage_compensation_z", extruder as usize);
        Vec3d::new(xy_compensation, xy_compensation, z_compensation)
    };
    let same_shrinkage = |a: u32, b: u32| {
        ["filament_shrink", "filament_shrinkage_compensation_z"].iter().all(|key| m_config.float_at(key, a as usize) == m_config.float_at(key, b as usize))
    };
    // Usually all filaments share the same shrinkage, then it does not matter which of them print.
    if (1..num_extruders as u32).all(|extruder| same_shrinkage(0, extruder)) {
        return set_compensation(0);
    }

    let mut extruders: Vec<u32> = Vec::new();
    let append_feature_extruders = |config: &DynamicPrintConfig, extruders: &mut Vec<u32>| {
        for key in ["outer_wall_filament_id", "inner_wall_filament_id", "sparse_infill_filament_id", "internal_solid_filament_id", "top_surface_filament_id", "bottom_surface_filament_id"] {
            let i = (config.int(key) - 1).max(0) as u32;
            extruders.push(if i as usize >= num_extruders { 0 } else { i });
        }
    };
    let model = &print.m_model;
    for model_object in &model.objects {
        if !model_object.instances.iter().any(|instance| instance.is_printable(model_object)) {
            continue;
        }
        let modifiers: Vec<_> = model_object.volumes.iter().filter(|volume| volume.is_modifier()).collect();
        for part in model_object.volumes.iter().filter(|volume| volume.is_model_part()) {
            let region_config = |parent: &_, range: Option<&DynamicPrintConfig>, volume| region_config_from_model_volume(parent, range, volume, model_object, Some(model), num_extruders, &[]);
            let mut parents = vec![region_config(&print.m_default_region_config, None, part)];
            for range_config in model_object.layer_config_ranges.values() {
                parents.push(region_config(&print.m_default_region_config, Some(range_config.get()), part));
            }
            for parent in &parents {
                append_feature_extruders(parent, &mut extruders);
                for modifier in &modifiers {
                    append_feature_extruders(&region_config(parent, None, modifier), &mut extruders);
                }
            }
        }
        append_model_object_extruders(model_object, &mut extruders);
        let object_config = object_config_from_model_object(&print.m_default_object_config, model_object, num_extruders, &[]);
        if object_config.boolean("enable_support") || object_config.int("enforce_support_layers") > 0 || object_config.int("raft_layers") > 0 {
            append_support_extruders(&object_config, num_extruders as u32, &mut extruders);
        }
    }
    append_tool_change_extruders(m_config, model, &mut extruders);
    // A mixed slot prints with its physical components.
    let expand_and_sort = |extruders: &[u32]| expand_mixed_filaments(extruders, m_config.booleans("filament_is_mixed"), m_config.strings("filament_mixed_components"));
    extruders = expand_and_sort(&extruders);
    // The wipe tower filament may also be flushed into the objects.
    append_wipe_tower_extruder(m_config, &mut extruders);
    extruders = expand_and_sort(&extruders);

    match extruders.first() {
        Some(&front) if extruders.iter().all(|&extruder| same_shrinkage(front, extruder)) => set_compensation(front),
        _ => Vec3d::new(1., 1., 1.),
    }
}
