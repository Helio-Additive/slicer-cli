//! Model.cpp: the values that the width of an automatic brim is made of, and the state of a part against the bed.

use crate::config_access::ConfigAccess;
use libslic3r::config::ConfigOptionResolver;
use libslic3r::bounding_box::BoundingBoxf;
use libslic3r::build_volume::{BuildVolume, ObjectState, SCENE_EPSILON};
use libslic3r::geometry::geometry::Transform3d;
use libslic3r::geometry::Vec2d;
use libslic3r::model::{eigen_mul_affine, volume_mesh_state, ExtruderParams, GlobalSpeedMap, ModelObject, ModelVolume};
use std::collections::BTreeMap;

/// Model.cpp:1639-1674 `double ModelObject::max_z() const` with `update_min_max_z()`: the top of the parts where the first instance
/// stands, whatever the scale of the others. `dot` is `row_z.dot(p.cast<double>())` as the engine's Eigen adds it.
pub fn max_z(object: &ModelObject, dot: impl Fn(&[f64; 3], &[f64; 3]) -> f64) -> f64 {
    let Some(instance) = object.instances.first() else { return 0. };
    let mat_instance = instance.get_transformation().get_matrix(false, false, false, false);
    let mut global_max_z = -f64::MAX;
    for v in object.volumes.iter().filter(|v| v.is_model_part()) {
        let m = eigen_mul_affine(&mat_instance, &v.get_matrix(false, false, false, false));
        let row_z = [m[(2, 0)], m[(2, 1)], m[(2, 2)]];
        let mut this_max_z = -f64::MAX;
        for p in &v.mesh().its.vertices {
            let z = dot(&row_z, &[p.x as f64, p.y as f64, p.z as f64]);
            this_max_z = if this_max_z < z { z } else { this_max_z };
        }
        this_max_z += m[(2, 3)];
        global_max_z = if global_max_z < this_max_z { this_max_z } else { global_max_z };
    }
    global_max_z
}

/// Model.cpp:3467-3505 `double Model::findMaxSpeed(const ModelObject* object)`; `print_speed_map` is `Model::printSpeedMap`.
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

/// Model.cpp:3508-3526 `double Model::getThermalLength(const ModelVolume* modelVolumePtr)`; `extruder_params` is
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

/// Model.cpp:3529-3540 `double Model::getThermalLength(const std::vector<ModelVolume*> modelVolumePtrs)`: the thermal length
/// of a group is decided by the volume with shortest thermal length.
pub fn get_thermal_length_of_group(model_volumes: &[&ModelVolume], object: &ModelObject, extruder_params: &BTreeMap<usize, ExtruderParams>) -> f64 {
    model_volumes.iter().map(|volume| get_thermal_length(volume, object, extruder_params)).fold(1250., f64::min)
}

/// Model.cpp 3706-3718 `ModelInstance::calc_print_volume_state`: a part whose box does not meet the bed's is outside; any
/// other is judged by its mesh, on a rectangular bed too. A box wider than the bed has no vertex inside, so it is outside
/// and not over the edge.
///
/// FIDELITY-NOTE: `object_state_templ` of this engine (BuildVolume.cpp 188-277) skips the edges that cross the plate when
/// everything of a convex bed is inside; the points it skips are inside too.
pub fn volume_print_state(vol: &ModelVolume, matrix: &Transform3d, build_volume: &BuildVolume) -> ObjectState {
    let mut rows = [[0.0; 4]; 4];
    for (r, row) in rows.iter_mut().enumerate() {
        for (c, value) in row.iter_mut().enumerate() {
            *value = matrix[(r, c)];
        }
    }
    let bboxt = vol.get_convex_hull().bounding_box().transformed(&rows);
    let bbox2d = BoundingBoxf::new_from_points(Vec2d::new(bboxt.min.x, bboxt.min.y), Vec2d::new(bboxt.max.x, bboxt.max.y));
    if !build_volume.bounding_volume2d().inflated(SCENE_EPSILON).overlap(&bbox2d) {
        ObjectState::Outside
    } else {
        volume_mesh_state(vol, matrix, build_volume)
    }
}
