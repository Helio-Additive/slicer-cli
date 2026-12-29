//! Brim.cpp: the brim of every object, made from the groups of volumes that touch on the first layer.
//!
//! Snapmaker Orca calls only the `make_brim()` that makes the brim by object. What Brim.cpp:56-546 and 1259-1633 hold for the
//! brim of the whole plate is not called there, so it is not here.

use crate::clipper_utils::{diff_ex, intersection_ex, offset, offset2_ex, offset_ex, to_polygons};
use crate::config_access::ConfigAccess;
use crate::fill_base::polygons_covered_by_spacing;
use crate::flow::new_from_config_width;
use crate::libslic3r::{scale_, scaled_epsilon, SCALING_FACTOR};
use crate::model::{find_max_speed, get_thermal_length_of_group};
use crate::print_config::enums::{BrimType, SupportMaterialStyle};
use crate::support::support_parameters::SupportParameters;
use libslic3r::bounding_box::BoundingBoxf3;
use libslic3r::brim::areas::{append_and_translate, append_and_translate_map};
use libslic3r::brim::loops::{
    connect_brim_lines, extrusion_entities_append_loops_and_paths, loops_to_chained_polylines, union_pt_chained_outside_in,
};
use libslic3r::brim::{comp_second_moment_expolygons, optimize_polylines_by_reversing};
use libslic3r::clipper::{sin_cos, JoinType};
use libslic3r::clipper_utils::cpp::{Offset, OffsetEx};
use libslic3r::config::ConfigEnum;
use libslic3r::extrusion_entity::ExtrusionRole;
use libslic3r::extrusion_entity_collection::ExtrusionEntityCollection;
use libslic3r::flow::{Flow, FlowResult, FlowRole};
use libslic3r::geometry::geometry::eigen;
use libslic3r::geometry::{polygons_reverse, BoundingBox, ExPolygon, ExPolygons, Point, Polygon, Polygons};
use libslic3r::libslic3r::PointRound;
use libslic3r::model::{ExtruderParams, GlobalSpeedMap, ModelObject, ModelVolume};
use libslic3r::multi_point;
use libslic3r::object_id::ObjectID;
use libslic3r::print::faithful::{Print, PrintObject};
use libslic3r::print_config::config_def::is_tree;
use libslic3r::print_config::enums::{PrintSequence, SupportType};
use std::collections::BTreeMap;
use std::f64::consts::PI;

/// libslic3r.h `#define POLY_SIDE_COUNT 24 // for brim ear circle`
const POLY_SIDE_COUNT: usize = 24;

/// libslic3r.h:64 `SCALED_RESOLUTION`
const SCALED_RESOLUTION: f64 = 0.0125 / SCALING_FACTOR;

/// `Point(double x, double y)`
fn point_of(x: f64, y: f64) -> Point {
    Point::new(x.point_round() as i64, y.point_round() as i64)
}

/// Print.cpp `Flow Print::brim_flow() const`
pub(crate) fn brim_flow(print: &Print) -> FlowResult<Flow> {
    let first_region = print.m_print_regions[0].borrow();
    let mut width = print.config().float_or_percent("initial_layer_line_width");
    if width.value <= 0. {
        width = first_region.config().float_or_percent("inner_wall_line_width");
    }
    if width.value <= 0. {
        width = print.objects()[0].config().float_or_percent("line_width");
    }

    // We currently use a random region's perimeter extruder.
    // While this works for most cases, we should probably consider all of the perimeter
    // extruders and take the one with, say, the smallest index.
    let wall_filament = first_region.config().int("wall_filament");
    new_from_config_width(
        FlowRole::Perimeter,
        // Flow::new_from_config_width takes care of the percent to value substitution
        width,
        print.config().float_at("nozzle_diameter", (wall_filament as i64 - 1) as usize) as f32,
        skirt_first_layer_height(print) as f32,
    )
}

/// Print.cpp `double Print::skirt_first_layer_height() const`
fn skirt_first_layer_height(print: &Print) -> f64 {
    print.config().float("initial_layer_print_height")
}

/// Brim.cpp:574-627 `double getadhesionCoeff(const PrintObject* printObject)`: BBS adhesion coefficients from print object class.
/// `extruder_params` is `Model::extruderParamsMap`.
pub fn getadhesion_coeff(print: &Print, print_object: &PrintObject, extruder_params: &BTreeMap<usize, ExtruderParams>) -> f64 {
    let model_object = print_object.model_object(print);

    let mut extruders_first_layer: Vec<usize> = Vec::new();
    for region in print_object.layers()[0].regions() {
        if region.has_extrusions() {
            extruders_first_layer.push(print_object.printing_region(region.region_id()).borrow().extruder(FlowRole::ExternalPerimeter) as usize);
        }
    }
    let mut adhesion_coeff = 1.;
    for model_volume in &model_object.volumes {
        let extruder_id = model_volume.extruder_id(model_object) as isize as usize;
        for &extruder in &extruders_first_layer {
            if extruder_id == extruder {
                if let Some(params) = extruder_params.get(&extruder_id) {
                    if params.material_name == "PETG" || params.material_name == "PCTG" {
                        adhesion_coeff = 2.;
                    } else if params.material_name == "TPU" {
                        adhesion_coeff = 0.5;
                    }
                }
            }
        }
    }

    adhesion_coeff
}

/// Brim.cpp:761-807 `double configBrimWidthByVolumeGroups(double adhesion, double maxSpeed, const std::vector<ModelVolume*>
/// modelVolumePtrs, const ExPolygons& expolys, double &groupHeight)`: config brimwidth by group of volumes. `object` is the
/// parent of the volumes, `thermal_length_ref` is `Model::getThermalLength(modelVolumePtrs)`. Returns the width and the height
/// of the group.
pub fn config_brim_width_by_volume_groups(
    adhesion: f64,
    max_speed: f64,
    model_volumes: &[&ModelVolume],
    object: &ModelObject,
    thermal_length_ref: f64,
    expolys: &ExPolygons,
) -> (f64, f64) {
    // height of a group of volumes
    let mut merged_bbx = BoundingBoxf3::new();
    for volume in model_volumes {
        if volume.is_model_part() {
            let mut t = volume.get_matrix(false, false, false, false);
            if let Some(instance) = object.instances.first() {
                t = eigen::transform_mul(&instance.get_matrix(false, false, false, false), &t);
            }
            merged_bbx.merge_bb(&volume.mesh().transformed_bounding_box(&t));
        }
    }
    let height = merged_bbx.size().z;
    // second moment of the expolygons of the first layer of the volume group
    let (mut ixx, mut iyy) = (-1.0e30, -1.0e30);
    if !expolys.is_empty() && !comp_second_moment_expolygons(expolys, &mut ixx, &mut iyy) {
        ixx = -1.0e30;
        iyy = -1.0e30;
    }
    ixx = ixx * SCALING_FACTOR * SCALING_FACTOR * SCALING_FACTOR * SCALING_FACTOR;
    iyy = iyy * SCALING_FACTOR * SCALING_FACTOR * SCALING_FACTOR * SCALING_FACTOR;

    // bounding box of the expolygons of the first layer of the volume
    let mut bbox2 = BoundingBox::new();
    for expoly in expolys {
        bbox2.merge(&libslic3r::geometry::polygon::get_extents(&expoly.contour));
    }
    let (bbox_x, bbox_y) = if expolys.is_empty() { (0., 0.) } else { ((bbox2.max.x - bbox2.min.x) as f64, (bbox2.max.y - bbox2.min.y) as f64) };
    let thermal_length = bbox_x.mul_add(bbox_x, bbox_y * bbox_y).sqrt() * SCALING_FACTOR;

    // std::max(a, b) is b only when a < b, std::min(a, b) only when b < a.
    let max = |a: f64, b: f64| if a < b { b } else { a };
    let min = |a: f64, b: f64| if b < a { b } else { a };
    let height_to_area = max(height / ixx * (bbox_y * SCALING_FACTOR), height / iyy * (bbox_x * SCALING_FACTOR)) * height / 1920.;
    let mut brim_width = adhesion
        * min(
            min(max(height_to_area * max_speed, thermal_length * 8. / thermal_length_ref * min(height, 30.) / 30.), 18.),
            1.5 * thermal_length,
        );
    // small brims are omitted
    if brim_width < 5. && brim_width < 1.5 * thermal_length {
        brim_width = 0.;
    }
    // large brims are omitted
    if brim_width > 18. {
        brim_width = 18.;
    }

    (brim_width, height)
}

/// The circle of an ear: `point_round` of Brim.cpp:837-842 and 874-877.
pub fn ear_circle(size_ear: i64) -> Polygon {
    let points = (0..POLY_SIDE_COUNT).map(|i| {
        let angle = (2.0 * PI * i as f64) / POLY_SIDE_COUNT as f64;
        let (sin, cos) = sin_cos(angle);
        point_of(size_ear as f64 * cos, size_ear as f64 * sin)
    });
    Polygon::from_points(points.collect())
}

/// Brim.cpp:811-853 `static ExPolygons make_brim_ears_auto(const ExPolygons& obj_expoly, coord_t size_ear, coord_t
/// ear_detection_length, coordf_t brim_ears_max_angle, bool is_outer_brim)`: an ear at every corner that is sharp enough.
pub fn make_brim_ears_auto(obj_expoly: &ExPolygons, size_ear: i64, ear_detection_length: i64, brim_ears_max_angle: f64, is_outer_brim: bool) -> ExPolygons {
    if size_ear <= 0 {
        return Vec::new();
    }
    // Detect places to put ears
    let angle_threshold = (180. - brim_ears_max_angle) * PI / 180.0;
    let mut pt_ears: Vec<Point> = Vec::new();
    for poly in obj_expoly {
        let mut decimated_polygon = poly.contour.clone();
        if ear_detection_length > 0 {
            // decimate polygon
            let mut points = poly.contour.points.clone();
            points.push(points[0]);
            points = multi_point::douglas_peucker(&points, ear_detection_length as f64);
            if points.len() > 4 {
                // don't decimate if it's going to be below 4 points, as it's surely enough to fill everything anyway
                points.pop();
                decimated_polygon.points = points;
            }
        }

        pt_ears.extend(if is_outer_brim {
            decimated_polygon.convex_points(angle_threshold)
        } else {
            decimated_polygon.concave_points(angle_threshold)
        });
    }

    // Then add ears
    // create ear pattern
    let point_round = ear_circle(size_ear);

    // create ears
    pt_ears
        .into_iter()
        .map(|pt| {
            let mut contour = point_round.clone();
            contour.translate(pt);
            ExPolygon { contour, holes: Vec::new() }
        })
        .collect()
}

/// Brim.cpp:855-888 `static ExPolygons make_brim_ears(const PrintObject* object, const double& flowWidth, float brim_offset,
/// Flow &flow, bool is_outer_brim)`: the ears painted on the model.
pub fn make_brim_ears(print: &Print, object: &PrintObject, flow_width: f64, brim_offset: f32, flow: &Flow, is_outer_brim: bool) -> ExPolygons {
    let mut mouse_ears_ex: ExPolygons = Vec::new();
    let model_object = object.model_object(print);
    if model_object.brim_points.is_empty() {
        return mouse_ears_ex;
    }
    let trsf = model_object.instances[0].get_transformation();
    let mut model_trsf = trsf.get_matrix_no_offset();
    let center_offset = object.center_offset();
    // `pretranslate` of an affine transform adds to its translation (Eigen Transform.h).
    model_trsf[(0, 3)] += -(center_offset.x as f64 * SCALING_FACTOR);
    model_trsf[(1, 3)] += -(center_offset.y as f64 * SCALING_FACTOR);
    for pt in &model_object.brim_points {
        let world_pos = pt.transform(&trsf.get_matrix(false, false, false, false));
        if world_pos.z > 0. {
            continue;
        }
        let mut brim_width = ((scale_(pt.head_front_radius as f64) / flow_width / 2.).floor() * flow_width * 2.) as f32;
        if is_outer_brim {
            let flow_width_scale = flow_width / SCALING_FACTOR;
            brim_width = ((brim_width as f64 / flow_width_scale / 2.).floor() * flow_width_scale * 2.) as f32;
        }
        let size_ear = (brim_width - brim_offset - flow.scaled_spacing() as f32) as i64;
        let mut contour = ear_circle(size_ear);
        let pos = pt.transform(&model_trsf);
        let pt_x = scale_(pos.x as f64) as i32;
        let pt_y = scale_(pos.y as f64) as i32;
        contour.translate(Point::new(pt_x as i64, pt_y as i64));
        mouse_ears_ex.push(ExPolygon { contour, holes: Vec::new() });
    }
    mouse_ears_ex
}

/// `object->support_layers().front()->support_type == stInnerTree`: PrintObject.cpp:867-872 `add_tree_support_layer()`, which
/// the organic trees do not use (SupportCommon.cpp:1540).
pub fn first_support_layer_is_inner_tree(print: &Print, object: &PrintObject) -> FlowResult<bool> {
    Ok(is_tree(SupportType::from_int(object.config().int("support_type")))
        && SupportParameters::new(object, print)?.support_style != SupportMaterialStyle::SmsTreeOrganic as i32)
}

/// Brim.cpp:906-909 `struct brimWritten`
struct BrimWritten {
    obj: bool,
    sup: bool,
}

/// Brim.cpp:891-1161 `static ExPolygons outer_inner_brim_area(const Print& print, const float no_brim_offset, std::map<ObjectID,
/// ExPolygons>& brimAreaMap, std::map<ObjectID, ExPolygons>& supportBrimAreaMap, std::vector<std::pair<ObjectID, unsigned int>>&
/// objPrintVec, std::vector<unsigned int>& printExtruders)`: create all brims. `extruder_params` is `Model::extruderParamsMap`,
/// `print_speed_map` is `Model::printSpeedMap`. The C++ collects the holes as well and does not use them.
#[allow(clippy::too_many_arguments)]
fn outer_inner_brim_area(
    print: &Print,
    no_brim_offset: f32,
    brim_area_map: &mut BTreeMap<ObjectID, ExPolygons>,
    support_brim_area_map: &mut BTreeMap<ObjectID, ExPolygons>,
    obj_print_vec: &[(ObjectID, u32)],
    print_extruders: &[u32],
    extruder_params: &BTreeMap<usize, ExtruderParams>,
    print_speed_map: &GlobalSpeedMap,
) -> FlowResult<ExPolygons> {
    let flow = brim_flow(print)?;

    let mut brim_area: ExPolygons = Vec::new();
    let mut no_brim_area: ExPolygons = Vec::new();

    let mut brim_to_write: BTreeMap<ObjectID, BrimWritten> = BTreeMap::new();
    for object_with_extruder in obj_print_vec {
        brim_to_write.entry(object_with_extruder.0).or_insert(BrimWritten { obj: true, sup: true });
    }

    let mut object_islands: ExPolygons = Vec::new();
    let bed_poly = &print_speed_map.bed_poly;
    let bed_ex_poly = diff_ex(bed_poly.offset(scale_(30.) as f32, JoinType::jtRound, SCALED_RESOLUTION).as_slice(), std::slice::from_ref(bed_poly));

    for &extruder_no in print_extruders {
        let extruder_no = extruder_no + 1;
        for object_with_extruder in obj_print_vec {
            let object = print.objects().iter().find(|obj| obj.id() == object_with_extruder.0).expect("print object of the ID");
            let object_id = object.id();
            let config = object.config();
            let brim_type = config.int("brim_type");
            let is_type = |t: BrimType| brim_type == t.to_int();
            let brim_offset = scale_(config.float("brim_object_gap")) as f32;
            let flow_width = flow.scaled_spacing() as f64 * SCALING_FACTOR;
            let mut brim_width = scale_((config.float("brim_width") / flow_width / 2.).floor() * flow_width * 2.) as f32;
            let scaled_flow_width = flow.scaled_spacing() as f32;
            let scaled_additional_brim_width = scale_((5. / flow_width / 2.).floor() * flow_width * 2.) as f32;
            let scaled_half_min_adh_length = scale_(1.1) as f32;
            let has_brim_auto = is_type(BrimType::BtAutoBrim);
            let use_auto_brim_ears = is_type(BrimType::BtEar);
            let use_brim_ears = is_type(BrimType::BtPainted);
            let has_inner_brim = is_type(BrimType::BtInnerOnly) || is_type(BrimType::BtOuterAndInner) || use_auto_brim_ears || use_brim_ears;
            let has_outer_brim = is_type(BrimType::BtOuterOnly)
                || is_type(BrimType::BtOuterAndInner)
                || is_type(BrimType::BtAutoBrim)
                || use_auto_brim_ears
                || use_brim_ears;
            let ear_detection_length = scale_(config.float("brim_ears_detection_length")) as i64;
            let brim_ears_max_angle = config.float("brim_ears_max_angle");

            let mut brim_area_object: ExPolygons = Vec::new();
            let mut no_brim_area_object: ExPolygons = Vec::new();
            let brim_area_support: ExPolygons = Vec::new();
            let mut no_brim_area_support: ExPolygons = Vec::new();
            let extruder_matches = object_with_extruder.1 == extruder_no;
            // btPainted: brim generation does not depend on extruder matching
            let should_generate = (use_brim_ears || extruder_matches) && brim_to_write[&object_id].obj;
            if should_generate {
                let adhesion = getadhesion_coeff(print, object, extruder_params);
                let max_speed = find_max_speed(object.model_object(print), print_speed_map);
                //BBS: support shared object logic
                let shared_object = object.get_shared_object().map_or(object, |idx| &print.objects()[idx]);
                let shared_model_object = shared_object.model_object(print);
                // BBS: brims are generated by volume groups
                for volume_group in object.firstLayerObjGroups() {
                    // find volumePtrs included in this group
                    let group_volumes: Vec<&ModelVolume> = volume_group
                        .volume_ids
                        .iter()
                        .filter_map(|volume_id| shared_model_object.volumes.iter().find(|volume| volume.id() == *volume_id))
                        .collect();
                    if group_volumes.is_empty() {
                        continue;
                    }
                    let mut group_height = 0.;
                    // config brim width in auto-brim mode
                    if has_brim_auto {
                        let brim_width_raw;
                        let thermal_length_ref = get_thermal_length_of_group(&group_volumes, shared_model_object, extruder_params);
                        (brim_width_raw, group_height) =
                            config_brim_width_by_volume_groups(adhesion, max_speed, &group_volumes, shared_model_object, thermal_length_ref, &volume_group.slices);
                        brim_width = scale_((brim_width_raw / flow_width / 2.).floor() * flow_width * 2.) as f32;
                    }
                    for ex_poly in &volume_group.slices {
                        // BBS: additional brim width will be added if part's adhesion area is too small and brim is not generated
                        let mut brim_width_mod = brim_width;
                        if (brim_width as f64) < scale_(5.)
                            && has_brim_auto
                            && group_height > 10.
                            && ex_poly.area() / ex_poly.contour.length() < scaled_half_min_adh_length as f64
                            && brim_width < scaled_flow_width
                        {
                            brim_width_mod = brim_width + scaled_additional_brim_width;
                        }
                        //BBS: brim width should be limited to the 1.5*boundingboxSize of a single polygon.
                        if has_brim_auto {
                            let bbox2 = libslic3r::geometry::polygon::get_extents(&ex_poly.contour);
                            let size = (bbox2.max.x - bbox2.min.x).max(bbox2.max.y - bbox2.min.y) as f32;
                            brim_width_mod = if size < brim_width_mod { size } else { brim_width_mod };
                        }
                        brim_width_mod = (brim_width_mod / scaled_flow_width / 2.).floor() * scaled_flow_width * 2.;

                        let mut ex_poly_holes_reversed: Polygons = ex_poly.holes.clone();
                        polygons_reverse(&mut ex_poly_holes_reversed);
                        let holes_reversed = ex_poly_holes_reversed.as_slice();

                        if has_outer_brim {
                            // BBS: inner and outer boundary are offset from the same polygon incase of round off error.
                            let inner_expoly = ex_poly.contour.offset_ex(brim_offset, JoinType::jtRound, SCALED_RESOLUTION);
                            let outer_expoly = if use_brim_ears {
                                make_brim_ears(print, object, flow_width, brim_offset, &flow, true)
                            } else if use_auto_brim_ears {
                                let size_ear = (brim_width_mod - brim_offset - flow.scaled_spacing() as f32) as i64;
                                make_brim_ears_auto(&inner_expoly, size_ear, ear_detection_length, brim_ears_max_angle, true)
                            } else {
                                inner_expoly.as_slice().offset_ex(brim_width_mod, JoinType::jtRound, SCALED_RESOLUTION)
                            };
                            brim_area_object.extend(diff_ex(outer_expoly.as_slice(), inner_expoly.as_slice()));
                        }
                        if has_inner_brim {
                            let inner_expoly = offset_ex(holes_reversed, -brim_width - brim_offset);
                            let outer_expoly = if use_brim_ears {
                                make_brim_ears(print, object, flow_width, brim_offset, &flow, false)
                            } else if use_auto_brim_ears {
                                let size_ear = (brim_width - brim_offset - flow.scaled_spacing() as f32) as i64;
                                make_brim_ears_auto(&offset_ex(holes_reversed, -brim_offset), size_ear, ear_detection_length, brim_ears_max_angle, false)
                            } else {
                                offset_ex(holes_reversed, -brim_offset)
                            };
                            brim_area_object
                                .extend(intersection_ex(diff_ex(outer_expoly.as_slice(), inner_expoly.as_slice()).as_slice(), holes_reversed));
                        }
                        if !has_inner_brim {
                            // BBS: brim should be apart from holes
                            no_brim_area_object.extend(diff_ex(holes_reversed, offset_ex(holes_reversed, -no_brim_offset).as_slice()));
                        }
                        if !has_outer_brim {
                            no_brim_area_object.extend(diff_ex(offset(&ex_poly.contour, no_brim_offset).as_slice(), holes_reversed));
                        }
                    }
                }
                let object_island = object.layers()[0].lslices.as_slice().offset_ex(brim_offset, JoinType::jtRound, SCALED_RESOLUTION);
                no_brim_area_object.extend(object_island.iter().cloned());

                brim_to_write.get_mut(&object_id).expect("the object is in the list").obj = false;
                for instance in object.instances() {
                    if !brim_area_object.is_empty() {
                        append_and_translate_map(&mut brim_area, &brim_area_object, instance, print, brim_area_map);
                    }
                    append_and_translate(&mut no_brim_area, &no_brim_area_object, instance, print);
                    append_and_translate(&mut object_islands, &object_island, instance, print);
                }
                if let Some(area) = brim_area_map.get(&object_id) {
                    brim_area.extend(area.iter().cloned());
                }
            }
            let mut support_material_extruder = config.int("support_filament") as u32;
            if support_material_extruder == 0 && object.has_support_material() {
                support_material_extruder = if print.config().int("print_sequence") == PrintSequence::ByObject.to_int() {
                    object_with_extruder.1
                } else {
                    print_extruders[0] + 1
                };
            }
            if support_material_extruder == extruder_no && brim_to_write[&object_id].sup {
                // Brim will not be generated for supports
                if let Some(support_layer) = object.support_layers().first() {
                    if first_support_layer_is_inner_tree(print, object)? {
                        // BBS
                        for ex_poly in &support_layer.layer.support_lslices {
                            if !has_outer_brim {
                                no_brim_area_support.extend(diff_ex(offset(&ex_poly.contour, no_brim_offset).as_slice(), ex_poly.holes.as_slice()));
                            }
                            if !has_inner_brim && !has_outer_brim {
                                no_brim_area_support.extend(offset_ex(ex_poly.holes.as_slice(), -no_brim_offset));
                            }
                            if has_inner_brim || has_outer_brim {
                                no_brim_area_support.extend(offset_ex(&ex_poly.contour, 0.));
                            }
                            no_brim_area_support.push(ExPolygon { contour: ex_poly.contour.clone(), holes: Vec::new() });
                        }
                    } else {
                        let support_contours = polygons_covered_by_spacing(&support_layer.support_fills.entities, 0.)?;
                        no_brim_area_support.extend(support_contours.into_iter().map(|contour| ExPolygon { contour, holes: Vec::new() }));
                    }
                }
                brim_to_write.get_mut(&object_id).expect("the object is in the list").sup = false;
                for instance in object.instances() {
                    if !brim_area_support.is_empty() {
                        append_and_translate_map(&mut brim_area, &brim_area_support, instance, print, support_brim_area_map);
                    }
                    append_and_translate(&mut no_brim_area, &no_brim_area_support, instance, print);
                }
                if let Some(area) = support_brim_area_map.get(&object_id) {
                    brim_area.extend(area.iter().cloned());
                }
            }
        }
    }
    if let Some(around_the_bed) = bed_ex_poly.into_iter().next() {
        no_brim_area.push(around_the_bed);
    }

    // `print.has_wipe_tower()`: only a print with a tower has its outer wall.
    let tower = print.get_fake_wipe_tower();
    if let Some((_, outer_wall)) = tower.outer_wall.iter().next() {
        for polyline in outer_wall {
            let mut points = polyline.points.clone();
            multi_point::remove_duplicate_points(&mut points);
            let mut contour = Polygon::from_points(points);
            contour.translate(point_of(scale_(tower.pos[0] as f64), scale_(tower.pos[1] as f64)));
            no_brim_area.push(ExPolygon { contour, holes: Vec::new() });
        }
    }

    let scaled_flow_width = flow.scaled_spacing() as f32;
    no_brim_area = offset2_ex(no_brim_area.as_slice(), scaled_flow_width, -scaled_flow_width);

    for object in print.objects() {
        for map in [&mut *brim_area_map, &mut *support_brim_area_map] {
            if let Some(area) = map.get_mut(&object.id()) {
                *area = diff_ex(area.as_slice(), no_brim_area.as_slice());
            }
        }
    }

    brim_area.clear();
    for object in print.objects() {
        // BBS: brim should be contacted to at least one object's island or brim area
        if !brim_area_map.contains_key(&object.id()) {
            continue;
        }
        // find other objects' brim area
        let mut other_ex_polys: ExPolygons = Vec::new();
        for other_object in print.objects() {
            if other_object.id() != object.id() {
                if let Some(area) = brim_area_map.get(&other_object.id()) {
                    other_ex_polys.extend(area.iter().cloned());
                }
            }
        }

        let area = brim_area_map.get_mut(&object.id()).expect("the object has a brim area");
        let temp_area = std::mem::take(area);

        for (ia, ta) in temp_area.iter().enumerate() {
            // find this object's other brim area
            let other_ex_poly: ExPolygons = temp_area.iter().enumerate().filter(|&(iao, _)| iao != ia).map(|(_, other)| other.clone()).collect();

            let offseted_ta = ta.offset_ex((flow.scaled_spacing() * 2) as f32, JoinType::jtRound, SCALED_RESOLUTION);
            if !intersection_ex(offseted_ta.as_slice(), object_islands.as_slice()).is_empty()
                || !intersection_ex(offseted_ta.as_slice(), other_ex_poly.as_slice()).is_empty()
                || !intersection_ex(offseted_ta.as_slice(), other_ex_polys.as_slice()).is_empty()
            {
                area.push(ta.clone());
            }
        }
        brim_area.extend(area.iter().cloned());
    }
    Ok(brim_area)
}

/// ExPolygon.cpp:70-75 `void ExPolygon::douglas_peucker(double tolerance)`
fn douglas_peucker(expolygons: &mut ExPolygons, tolerance: f64) {
    for poly_ex in expolygons {
        poly_ex.contour.douglas_peucker(tolerance);
        for hole in &mut poly_ex.holes {
            hole.douglas_peucker(tolerance);
        }
    }
}

/// Brim.cpp:1642-1664 `Polygons tryExPolygonOffset(const ExPolygons islandAreaEx, const Print& print)`: generate out brim by
/// offseting ExPolygons 'islands_area_ex'. `flow` is `print.brim_flow()`.
fn try_ex_polygon_offset(island_area_ex: &ExPolygons, flow: &Flow) -> Polygons {
    let mut loops: Polygons = Vec::new();

    let resolution = 0.0125 / SCALING_FACTOR;
    let spacing = flow.scaled_spacing() as f32;
    let mut islands_ex = island_area_ex.clone();
    douglas_peucker(&mut islands_ex, resolution);
    islands_ex = islands_ex.as_slice().offset_ex(-0.5f32 * spacing, JoinType::jtRound, resolution);
    while !islands_ex.is_empty() {
        douglas_peucker(&mut islands_ex, resolution);
        loops.extend(to_polygons(&islands_ex));
        islands_ex = islands_ex.as_slice().offset_ex(-1.3f32 * spacing, JoinType::jtRound, resolution);
        douglas_peucker(&mut islands_ex, resolution);
        islands_ex = islands_ex.as_slice().offset_ex(0.3f32 * spacing, JoinType::jtRound, resolution);
    }
    loops
}

/// Brim.cpp:1666-1704 `ExtrusionEntityCollection makeBrimInfill(const ExPolygons& singleBrimArea, const Print& print, const
/// Polygons& islands_area)`: a function creates the ExtrusionEntityCollection from the brim area defined by ExPolygons. `flow`
/// is `print.brim_flow()`, `first_layer_height` `print.skirt_first_layer_height()` and `scaled_plate_offset` the origin of the
/// plate.
pub fn make_brim_infill(
    single_brim_area: &ExPolygons,
    flow: &Flow,
    first_layer_height: f64,
    scaled_plate_offset: Point,
) -> FlowResult<ExtrusionEntityCollection> {
    let mut loops = try_ex_polygon_offset(single_brim_area, flow);
    loops = union_pt_chained_outside_in(&loops);

    // output
    let mut brim = ExtrusionEntityCollection::new();
    // Reduce down to the ordered list of polylines.
    let mut all_loops = loops_to_chained_polylines(&loops, None);

    // Flip orientation of open polylines to minimize travel distance.
    optimize_polylines_by_reversing(&mut all_loops);
    all_loops =
        connect_brim_lines(all_loops, &offset(single_brim_area.as_slice(), scaled_epsilon() as f32), flow.scaled_spacing() as f32 * 2.);

    //BBS: finally apply the plate offset which may very large
    for one_loop in &mut all_loops {
        one_loop.translate(scaled_plate_offset);
    }

    extrusion_entities_append_loops_and_paths(
        &mut brim.entities,
        all_loops,
        ExtrusionRole::Brim,
        flow.mm3_per_mm()? as f32 as f64,
        flow.width() as f32,
        first_layer_height as f32,
    );
    Ok(brim)
}

/// Brim.cpp:1707-1771 `void make_brim(const Print& print, PrintTryCancel try_cancel, Polygons& islands_area, std::map<ObjectID,
/// ExtrusionEntityCollection>& brimMap, std::map<ObjectID, ExtrusionEntityCollection>& supportBrimMap,
/// std::vector<std::pair<ObjectID, unsigned int>> &objPrintVec, std::vector<unsigned int>& printExtruders)`: an overload of the
/// orignal brim generator that generates the brim by obj and by extruders.
#[allow(clippy::too_many_arguments)]
pub fn make_brim(
    print: &mut Print,
    islands_area: &mut Polygons,
    brim_map: &mut BTreeMap<ObjectID, ExtrusionEntityCollection>,
    support_brim_map: &mut BTreeMap<ObjectID, ExtrusionEntityCollection>,
    obj_print_vec: &[(ObjectID, u32)],
    print_extruders: &[u32],
    extruder_params: &BTreeMap<usize, ExtruderParams>,
    print_speed_map: &GlobalSpeedMap,
) -> FlowResult<()> {
    let mut brim_area_map: BTreeMap<ObjectID, ExPolygons> = BTreeMap::new();
    let mut support_brim_area_map: BTreeMap<ObjectID, ExPolygons> = BTreeMap::new();
    let flow = brim_flow(print)?;
    let islands_area_ex = outer_inner_brim_area(
        print,
        flow.scaled_spacing() as f32,
        &mut brim_area_map,
        &mut support_brim_area_map,
        obj_print_vec,
        print_extruders,
        extruder_params,
        print_speed_map,
    )?;

    // BBS: Find boundingbox of the first layer
    let mut boxes: Vec<BoundingBox> = Vec::with_capacity(print.objects().len());
    for object in print.objects() {
        let mut polygons: Polygons = object.layers()[0].lslices.iter().map(|ex_poly| ex_poly.contour.clone()).collect();
        if let Some(support_layer) = object.support_layers().first() {
            polygons.extend(polygons_covered_by_spacing(&support_layer.support_fills.entities, 0.)?);
        }
        let mut bbx = BoundingBox::new();
        for instance in object.instances() {
            let shift = instance.shift_without_plate_offset(print);
            for polygon in &polygons {
                let mut polygon = polygon.clone();
                polygon.translate(shift);
                bbx.merge(&libslic3r::geometry::polygon::get_extents(&polygon));
            }
        }
        for map in [&support_brim_area_map, &brim_area_map] {
            for ex_poly in map.get(&object.id()).into_iter().flatten() {
                bbx.merge(&libslic3r::geometry::polygon::get_extents(&ex_poly.contour));
            }
        }
        boxes.push(bbx);
    }
    for (object, bbx) in print.m_objects.iter_mut().zip(boxes) {
        object.firstLayerObjectBrimBoundingBox = bbx;
    }

    *islands_area = to_polygons(&islands_area_ex);

    // BBS: plate offset is applied
    let plate_offset = print.get_plate_origin();
    let plate_shift = Point::new(scale_(plate_offset[0]) as i64, scale_(plate_offset[1]) as i64);
    for island in islands_area.iter_mut() {
        island.translate(plate_shift);
    }

    for (areas, map) in [(&brim_area_map, brim_map), (&support_brim_area_map, support_brim_map)] {
        for (object_id, area) in areas {
            if !area.is_empty() {
                map.insert(*object_id, make_brim_infill(area, &flow, skirt_first_layer_height(print), plate_shift)?);
            }
        }
    }
    Ok(())
}
