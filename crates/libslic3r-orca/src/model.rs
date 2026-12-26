//! Model.cpp of OrcaSlicer at 74449c7: what differs from Bambu Studio.

use crate::clipper_utils::diff;
use crate::material_type;
use crate::print_config::bed_exclude::get_bed_shape;
use ::libslic3r::bounding_box::BoundingBoxf;
use ::libslic3r::build_volume::{BuildVolume, ObjectState, SCENE_EPSILON};
use ::libslic3r::geometry::geometry::Transform3d;
use ::libslic3r::geometry::{Point, Polygon, Polygons, Vec2d};
use ::libslic3r::libslic3r::{scaling_factor, PointRound};
use ::libslic3r::model::{volume_print_state_bambu, ExtruderParams, GlobalSpeedMap, ModelObject, ModelVolume};
use ::libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r_snapmaker::config_access::ConfigAccess;
use std::collections::BTreeMap;

/// Model.cpp 4000-4023 `ModelInstance::calc_print_volume_state`: a part whose box does not meet the bed's is outside; then
/// the box on a rectangular bed and the mesh on any other.
pub fn volume_print_state(vol: &ModelVolume, matrix: &Transform3d, build_volume: &BuildVolume) -> ObjectState {
    let bboxt = vol.get_convex_hull().transformed_bounding_box(matrix);
    let bbox2d = BoundingBoxf::new_from_points(Vec2d::new(bboxt.min.x, bboxt.min.y), Vec2d::new(bboxt.max.x, bboxt.max.y));
    if !build_volume.bounding_volume2d().inflated(SCENE_EPSILON).overlap(&bbox2d) {
        ObjectState::Outside
    } else {
        volume_print_state_bambu(vol, matrix, build_volume)
    }
}

/// Model.cpp:3254-3272, the end of `Model::setPrintSpeedTable`: `printSpeedMap.bed_poly`, the bed without the areas of
/// `print_config.bed_exclude_area`.
pub fn bed_polygon(config: &DynamicPrintConfig, bed_exclude_area: &[Vec2d]) -> Polygon {
    let bed_poly = Polygon { points: get_bed_shape(config, true) };
    // Collision volumes are additive to the legacy bed keep-out. Preserve the
    // established printable-bed polygon so bed-edge and legacy-area brim
    // clipping continue to work when collision volumes are also configured.
    let scaled = |v: f64| (v / scaling_factor()).point_round() as i64;
    // exclude areas are always rectangle
    let exclude_polys: Polygons = bed_exclude_area
        .chunks_exact(4)
        .map(|rectangle| Polygon { points: rectangle.iter().map(|pt| Point::new(scaled(pt.x), scaled(pt.y))).collect() })
        .collect();
    if exclude_polys.is_empty() {
        return bed_poly;
    }
    diff(std::slice::from_ref(&bed_poly), exclude_polys.as_slice()).into_iter().next().unwrap_or_default()
}

/// Model.cpp:3467-3505 `double Model::findMaxSpeed(const ModelObject* object)`; `print_speed_map` is `Model::printSpeedMap`,
/// whose `smallSupportPerimeterSpeed` nothing sets (Model.hpp). Update the maxSpeed of an object if it is different from the
/// global configuration.
pub fn find_max_speed(object: &ModelObject, print_speed_map: &GlobalSpeedMap) -> f64 {
    let object_keys = object.config.keys();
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
    let mut small_support_perimeter_speed_obj = 0.;
    let config = object.config.get();
    let abs_value = |key: &str, ratio_over: f64| {
        let speed = config.float_or_percent_at(key, 0);
        if speed.percent {
            ratio_over * speed.value / 100.
        } else {
            speed.value
        }
    };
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
            "small_perimeter_speed" => small_perimeter_speed_obj = abs_value(object_key, external_perimeter_speed_obj),
            "small_support_perimeter_speed" => small_support_perimeter_speed_obj = abs_value(object_key, support_speed_obj),
            _ => {}
        }
    }
    let speeds = [
        small_support_perimeter_speed_obj,
        small_perimeter_speed_obj,
        support_speed_obj,
        top_solid_infill_speed_obj,
        solid_infill_speed_obj,
        infill_speed_obj,
        external_perimeter_speed_obj,
        perimeter_speed_obj,
    ];
    // std::max(a, b) is b only when a < b.
    let obj_max_speed = speeds.into_iter().fold(-1., |b, a| if a < b { b } else { a });
    if obj_max_speed <= 0. {
        250.
    } else {
        obj_max_speed
    }
}

/// Model.cpp:3508-3518 `double Model::getThermalLength(const ModelVolume* modelVolumePtr)`; `extruder_params` is
/// `Model::extruderParamsMap`. Thermal length is calculated according to the material of a volume.
fn get_thermal_length(model_volume: &ModelVolume, object: &ModelObject, extruder_params: &BTreeMap<usize, ExtruderParams>) -> f64 {
    extruder_params
        .get(&(model_volume.extruder_id(object) as isize as usize))
        .map_or(200., |params| material_type::get_thermal_length(&params.material_name))
}

/// Model.cpp:3521-3532 `double Model::getThermalLength(const std::vector<ModelVolume*> modelVolumePtrs)`: the thermal length
/// of a group is decided by the volume with shortest thermal length.
pub fn get_thermal_length_of_group(model_volumes: &[&ModelVolume], object: &ModelObject, extruder_params: &BTreeMap<usize, ExtruderParams>) -> f64 {
    model_volumes.iter().map(|volume| get_thermal_length(volume, object, extruder_params)).fold(1250., f64::min)
}
