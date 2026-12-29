//! Model.cpp of OrcaSlicer at 74449c7: what differs from Bambu Studio.

use crate::clipper_utils::{diff, intersection};
use crate::material_type;
use crate::print_config::bed_exclude::{get_bed_shape, BedExcludeRegion};
use ::libslic3r::aabb_tree_indirect::intersect_triangle;
use ::libslic3r::bounding_box::BoundingBoxf;
use ::libslic3r::build_volume::{BuildVolume, ObjectState, SCENE_EPSILON};
use ::libslic3r::geometry::geometry::eigen::transform_inverse;
use ::libslic3r::geometry::geometry::{Transform3d, Vec3d};
use ::libslic3r::geometry::{ExPolygon, Point, Point3F, Polygon, Polygons, Vec2d};
use ::libslic3r::libslic3r::{scaling_factor, PointRound, EPSILON};
use ::libslic3r::model::{eigen_mul_affine, eigen_transform_point, volume_print_state_bambu, ExtruderParams, GlobalSpeedMap, ModelInstance, ModelObject, ModelVolume};
use ::libslic3r::print_config::config_def::DynamicPrintConfig;
use ::libslic3r::tesselate::triangulate_expolygon_2d;
use ::libslic3r::triangle_mesh::{indexed_triangle_set, its_unnormalized_normal};
use libslic3r_snapmaker::config_access::ConfigAccess;
use std::collections::BTreeMap;

/// `row_z.dot(p.cast<double>())` in `ModelObject::update_min_max_z()` (Model.cpp:1657): x and y are one packet of Eigen's, and z is
/// added to their sum in one fused step.
pub fn row_dot(row_z: &[f64; 3], p: &[f64; 3]) -> f64 {
    row_z[2].mul_add(p[2], row_z[0] * p[0] + row_z[1] * p[1])
}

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

/// Model.cpp:3569-3574 `struct ExclusionPrismFootprintTriangle`
struct ExclusionPrismFootprintTriangle {
    vertices: [Vec2d; 3],
    min: Vec2d,
    max: Vec2d,
}

/// Model.cpp:3576-3579
fn cross_2d(a: Vec2d, b: Vec2d) -> f64 {
    a.x.mul_add(b.y, -(a.y * b.x))
}

/// Model.cpp:3581-3621 `clip_polygon_by_signed_distance(const std::vector<Vec3d> &input, DistanceFn distance)`
fn clip_polygon_by_signed_distance(input: &[Vec3d], distance: impl Fn(&Vec3d) -> f64) -> Vec<Vec3d> {
    const CLIP_EPSILON: f64 = 1e-8;
    const DUPLICATE_EPSILON_SQ: f64 = 1e-16;

    let mut output: Vec<Vec3d> = Vec::new();
    let Some(mut prev) = input.last().copied() else { return output };
    let mut append_point = |point: Vec3d| {
        if output.last().is_none_or(|back| (back - point).norm_squared() > DUPLICATE_EPSILON_SQ) {
            output.push(point);
        }
    };
    let mut prev_distance = distance(&prev);
    let mut prev_inside = prev_distance >= -CLIP_EPSILON;
    for &curr in input {
        let curr_distance = distance(&curr);
        let curr_inside = curr_distance >= -CLIP_EPSILON;
        if curr_inside != prev_inside {
            let denom = prev_distance - curr_distance;
            if denom.abs() > CLIP_EPSILON {
                let t = prev_distance / denom;
                append_point(prev + t * (curr - prev));
            }
        }
        if curr_inside {
            append_point(curr);
        }
        (prev, prev_distance, prev_inside) = (curr, curr_distance, curr_inside);
    }
    if output.len() > 1 && (output[0] - output[output.len() - 1]).norm_squared() <= DUPLICATE_EPSILON_SQ {
        output.pop();
    }
    output
}

/// Model.cpp:3623-3662 `triangulated_prism_footprints(const Polygon &polygon)`
fn triangulated_prism_footprints(polygon: &Polygon) -> Vec<ExclusionPrismFootprintTriangle> {
    if polygon.points.len() < 3 {
        return Vec::new();
    }
    let mut expolygon = ExPolygon::new(polygon.clone());
    expolygon.contour.make_counter_clockwise();
    let mut triangles: Vec<Vec2d> = triangulate_expolygon_2d(&expolygon, false).unwrap_or_default().iter().map(|v| Vec2d::new(v.x, v.y)).collect();
    if triangles.is_empty() {
        let unscaled = |point: &Point| Vec2d::new(point.x as f64 * scaling_factor(), point.y as f64 * scaling_factor());
        for pair in polygon.points[1..].windows(2) {
            triangles.extend([unscaled(&polygon.points[0]), unscaled(&pair[0]), unscaled(&pair[1])]);
        }
    }
    let to = |from: Vec2d, to: Vec2d| Vec2d::new(to.x - from.x, to.y - from.y);
    let mut out = Vec::with_capacity(triangles.len() / 3);
    for tri in triangles.chunks_exact(3) {
        let mut vertices = [tri[0], tri[1], tri[2]];
        let area = cross_2d(to(vertices[0], vertices[1]), to(vertices[0], vertices[2]));
        if area.abs() <= EPSILON {
            continue;
        }
        if area < 0. {
            vertices.swap(1, 2);
        }
        let extreme = |pick: fn(f64, f64) -> f64| {
            Vec2d::new(pick(pick(vertices[0].x, vertices[1].x), vertices[2].x), pick(pick(vertices[0].y, vertices[1].y), vertices[2].y))
        };
        out.push(ExclusionPrismFootprintTriangle { min: extreme(f64::min), max: extreme(f64::max), vertices });
    }
    out
}

/// Model.cpp:3678-3702 `clip_model_triangle_to_prism(..)`
fn clip_model_triangle_to_prism(triangle: &[Vec3d; 3], z_min: f64, z_max: f64, footprint: &ExclusionPrismFootprintTriangle) -> Vec<Vec3d> {
    let mut clipped = clip_polygon_by_signed_distance(triangle, |p| p.z - z_min);
    clipped = clip_polygon_by_signed_distance(&clipped, |p| z_max - p.z);
    for i in 0..3 {
        if clipped.len() < 3 {
            break;
        }
        let (a, b) = (footprint.vertices[i], footprint.vertices[(i + 1) % 3]);
        let edge = Vec2d::new(b.x - a.x, b.y - a.y);
        clipped = clip_polygon_by_signed_distance(&clipped, |p| cross_2d(edge, Vec2d::new(p.x - a.x, p.y - a.y)));
    }
    clipped
}

/// Model.cpp:3704-3713
fn polygon_3d_area2(polygon: &[Vec3d]) -> f64 {
    if polygon.len() < 3 {
        return 0.;
    }
    let mut normal = Vec3d::zeros();
    for pair in polygon[1..].windows(2) {
        normal += (pair[0] - polygon[0]).cross(&(pair[1] - polygon[0]));
    }
    normal.norm()
}

/// Model.cpp:3733-3762 `static bool mesh_contains_point_linear(const indexed_triangle_set &its, const Vec3d &point)`. For a
/// consistently oriented closed mesh, the nearest face points along a ray leaving it.
fn mesh_contains_point_linear(its: &indexed_triangle_set, point: &Vec3d) -> bool {
    const RAY_EPSILON: f64 = 1e-6;
    let ray_direction = Point3F::new(1., 0., 0.);
    let origin = Point3F::new(point.x, point.y, point.z);
    let vertex = |index: i32| {
        let v = &its.vertices[index as usize];
        Point3F::new(v.x as f64, v.y as f64, v.z as f64)
    };
    let mut nearest: Option<(f64, usize)> = None;
    for (face_id, face) in its.indices.iter().enumerate() {
        let hit = intersect_triangle(&origin, &ray_direction, &vertex(face[0]), &vertex(face[1]), &vertex(face[2]), RAY_EPSILON);
        if let Some((distance, _, _)) = hit {
            if distance > 0. && nearest.is_none_or(|(nearest_hit_distance, _)| distance < nearest_hit_distance) {
                nearest = Some((distance, face_id));
            }
        }
    }
    nearest.is_some_and(|(_, face)| its_unnormalized_normal(its, face).x as f64 > 0.)
}

/// Model.cpp:3766-3844 `bool ModelInstance::intersects_bed_exclude_region(const BedExcludeRegion &region, indexed_triangle_set
/// *intersection_mesh) const` without a mesh for the desktop's preview.
pub fn intersects_bed_exclude_region(model_object: &ModelObject, instance: &ModelInstance, region: &BedExcludeRegion) -> bool {
    if region.polygon.points.len() < 3 {
        return false;
    }
    let (z_min, z_max) = if region.z_min > region.z_max { (region.z_max, region.z_min) } else { (region.z_min, region.z_max) };
    if z_max <= z_min + EPSILON {
        return false;
    }
    let footprints = triangulated_prism_footprints(&region.polygon);
    let Some(first_footprint) = footprints.first() else { return false };

    let instance_matrix = instance.get_matrix(false, false, false, false);
    for volume in model_object.volumes.iter().filter(|volume| volume.is_model_part()) {
        let its = &volume.mesh().its;
        if its.vertices.is_empty() || its.indices.is_empty() {
            continue;
        }
        let volume_matrix = eigen_mul_affine(&instance_matrix, &volume.get_matrix(false, false, false, false));
        for face in &its.indices {
            let triangle = [0, 1, 2].map(|i| eigen_transform_point(&volume_matrix, &its.vertices[face[i] as usize].cast::<f64>()));
            let range = |axis: usize| {
                let [a, b, c] = [triangle[0][axis], triangle[1][axis], triangle[2][axis]];
                (a.min(b).min(c), a.max(b).max(c))
            };
            let (tri_min_z, tri_max_z) = range(2);
            if tri_max_z < z_min || tri_min_z > z_max {
                continue;
            }
            let ((tri_min_x, tri_max_x), (tri_min_y, tri_max_y)) = (range(0), range(1));
            for footprint in &footprints {
                // Model.cpp:3664-3676 `triangle_bbox_intersects_prism_footprint`
                const BBOX_EPSILON: f64 = 1e-8;
                let near = tri_max_x >= footprint.min.x - BBOX_EPSILON
                    && tri_min_x <= footprint.max.x + BBOX_EPSILON
                    && tri_max_y >= footprint.min.y - BBOX_EPSILON
                    && tri_min_y <= footprint.max.y + BBOX_EPSILON;
                if near && polygon_3d_area2(&clip_model_triangle_to_prism(&triangle, z_min, z_max, footprint)) > 1e-8 {
                    return true;
                }
            }
        }

        // Surface clipping cannot detect a prism wholly enclosed by a
        // solid. In that topology, with no boundary crossing, one point
        // inside the connected prism is sufficient to test containment.
        let [a, b, c] = first_footprint.vertices;
        let probe_world = Vec3d::new((a.x + b.x + c.x) / 3., (a.y + b.y + c.y) / 3., 0.5f64.mul_add(z_max - z_min, z_min));
        let probe_local = eigen_transform_point(&transform_inverse(&volume_matrix), &probe_world);
        let bbox = volume.mesh().bounding_box();
        let inside_box = probe_local.x >= bbox.min.x
            && probe_local.x <= bbox.max.x
            && probe_local.y >= bbox.min.y
            && probe_local.y <= bbox.max.y
            && probe_local.z >= bbox.min.z
            && probe_local.z <= bbox.max.z;
        if inside_box && mesh_contains_point_linear(its, &probe_local) {
            return true;
        }
    }
    false
}

/// Model.cpp:3846-3876 `bool ModelInstance::intersects_bed_exclude_regions(const std::vector<BedExcludeRegion> &regions,
/// indexed_triangle_set *intersection_mesh) const` without a mesh for the desktop's preview.
pub fn intersects_bed_exclude_regions(model_object: &ModelObject, instance: &ModelInstance, regions: &[BedExcludeRegion]) -> bool {
    if regions.is_empty() {
        return false;
    }
    let hull = instance.convex_hull_2d(model_object);
    regions
        .iter()
        .any(|region| !intersection(&region.polygon, &hull).is_empty() && intersects_bed_exclude_region(model_object, instance, region))
}
