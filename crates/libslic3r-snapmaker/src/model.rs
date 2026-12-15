//! Model.cpp: the values that the width of an automatic brim is made of.

use crate::config_access::ConfigAccess;
use libslic3r::config::ConfigOptionResolver;
use libslic3r::model::{ExtruderParams, GlobalSpeedMap, ModelObject, ModelVolume};
use std::collections::BTreeMap;

/// Model.cpp:3412-3450 `double Model::findMaxSpeed(const ModelObject* object)`; `print_speed_map` is `Model::printSpeedMap`.
/// Update the maxSpeed of an object if it is different from the global configuration.
pub fn find_max_speed(object: &ModelObject, print_speed_map: &GlobalSpeedMap) -> f64 {
    let object_keys = object.config.keys();
    let obj_max_speed = -1.;
    if object_keys.is_empty() {
        return print_speed_map.max_speed;
    }
    let mut perimeter_speed_obj = print_speed_map.perimeter_speed;
    let mut external_perimeter_speed_obj = print_speed_map.external_perimeter_speed;
    let mut infill_speed_obj = print_speed_map.infill_speed;
    let mut solid_infill_speed_obj = print_speed_map.solid_infill_speed;
    let mut top_solid_infill_speed_obj = print_speed_map.top_solid_infill_speed;
    let mut support_speed_obj = print_speed_map.support_speed;
    let mut small_perimeter_speed_obj = print_speed_map.small_perimeter_speed;
    let config = object.config.get();
    for object_key in &object_keys {
        match object_key.as_str() {
            "inner_wall_speed" => {
                perimeter_speed_obj = config.float_at(object_key, 0);
                external_perimeter_speed_obj = print_speed_map.external_perimeter_speed / print_speed_map.perimeter_speed * perimeter_speed_obj;
            }
            "sparse_infill_speed" => infill_speed_obj = config.float_at(object_key, 0),
            "internal_solid_infill_speed" => solid_infill_speed_obj = config.float_at(object_key, 0),
            "top_surface_speed" => top_solid_infill_speed_obj = config.float_at(object_key, 0),
            "support_speed" => support_speed_obj = config.float_at(object_key, 0),
            "outer_wall_speed" => external_perimeter_speed_obj = config.float_at(object_key, 0),
            "small_perimeter_speed" => {
                if config.option(object_key).is_some() && !config.floats_or_percents(object_key).is_empty() {
                    let small_perimeter = config.float_or_percent_at(object_key, 0);
                    small_perimeter_speed_obj =
                        if small_perimeter.percent { perimeter_speed_obj * small_perimeter.value / 100. } else { small_perimeter.value };
                }
            }
            _ => {}
        }
    }
    let speeds = [
        small_perimeter_speed_obj,
        support_speed_obj,
        top_solid_infill_speed_obj,
        solid_infill_speed_obj,
        infill_speed_obj,
        external_perimeter_speed_obj,
        perimeter_speed_obj,
    ];
    // std::max(a, b) is b only when a < b.
    let obj_max_speed = speeds.into_iter().fold(obj_max_speed, |b, a| if a < b { b } else { a });
    if obj_max_speed <= 0. {
        250.
    } else {
        obj_max_speed
    }
}

/// Model.cpp:3453-3471 `double Model::getThermalLength(const ModelVolume* modelVolumePtr)`; `extruder_params` is
/// `Model::extruderParamsMap`. Thermal length is calculated according to the material of a volume.
fn get_thermal_length(model_volume: &ModelVolume, object: &ModelObject, extruder_params: &BTreeMap<usize, ExtruderParams>) -> f64 {
    let material = extruder_params.get(&(model_volume.extruder_id(object) as isize as usize)).map(|params| params.material_name.as_str());
    match material {
        Some("ABS" | "PA-CF" | "PET-CF") => 100.,
        Some("PC") => 40.,
        Some("TPU") => 1000.,
        _ => 200.,
    }
}

/// Model.cpp:3474-3485 `double Model::getThermalLength(const std::vector<ModelVolume*> modelVolumePtrs)`: the thermal length
/// of a group is decided by the volume with shortest thermal length.
pub fn get_thermal_length_of_group(model_volumes: &[&ModelVolume], object: &ModelObject, extruder_params: &BTreeMap<usize, ExtruderParams>) -> f64 {
    model_volumes.iter().map(|volume| get_thermal_length(volume, object, extruder_params)).fold(1250., f64::min)
}
