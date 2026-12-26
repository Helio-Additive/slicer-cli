//! Brim.cpp of OrcaSlicer at 74449c7: the brim of every instance of an object.
//!
//! It is Snapmaker Orca's by origin, and what the two have in common is called there. OrcaSlicer's own are the brims by
//! instance, the outline after the elephant foot compensation, the volumes a nozzle must not enter and the table of materials.

use crate::clipper_utils::{diff_ex, intersection_ex, offset, offset_ex, to_polygons};
use crate::exclusion_volume_geometry::{active_bed_exclusion_footprints_by_extruder, bed_exclusion_physical_extruders};
use crate::material_type::get_adhesion_coefficient;
use crate::model::{bed_polygon, find_max_speed, get_thermal_length_of_group};
use crate::print_config::bed_exclude::{get_bed_excluded_regions_by_extruder, has_bed_exclude_volumes, BedExcludeRegion};
use crate::print::is_tree;
use crate::print_config::enums::{BrimType, SupportMaterialStyle};
use crate::print_config::is_bbl_printer;
use crate::support::support_parameters::SupportParameters;
use libslic3r::brim::areas::append_and_translate;
use libslic3r::brim::InstanceBrim;
use libslic3r::clipper::JoinType;
use libslic3r::clipper_utils::cpp::{ClosingEx, Offset, OffsetEx, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT};
use libslic3r::config::ConfigEnum;
use libslic3r::extrusion_entity_collection::ExtrusionEntityCollection;
use libslic3r::flow::{Flow, FlowResult, FlowRole};
use libslic3r::geometry::LineMemberDistances;
use libslic3r::geometry::polygon::{get_extents, PolygonContains};
use libslic3r::geometry::{polygons_reverse, BoundingBox, ExPolygon, ExPolygons, Point, Polygon, Polygons};
use libslic3r::libslic3r::{scaling_factor, PointRound};
use libslic3r::model::{ExtruderParams, GlobalSpeedMap, ModelVolume};
use libslic3r::multi_point;
use libslic3r::object_id::ObjectID;
use libslic3r::print::faithful::{Print, PrintObject};
use libslic3r::print_config::enums::PrintSequence;
use libslic3r_snapmaker::brim::{
    config_brim_width_by_volume_groups, ear_circle, make_brim_ears_auto, make_brim_infill,
};
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::fill_base::polygons_covered_by_spacing;
use std::collections::BTreeMap;

/// `ObjectInstanceID` (ObjectID.hpp:46-58): the object and the place of the instance in it, in this order.
type ObjectInstanceID = (ObjectID, usize);

fn scale_(v: f64) -> f64 {
    v / scaling_factor()
}

/// libslic3r.h:109 `SCALED_EPSILON`
fn scaled_epsilon() -> f64 {
    scale_(libslic3r::libslic3r::EPSILON)
}

/// `print.brim_flow()`
fn brim_flow(print: &Print) -> FlowResult<Flow> {
    crate::print::brim_flow(print.config(), print.m_print_regions[0].borrow().config(), print.objects()[0].config())
}

/// Print.cpp:3097-3100 `double Print::skirt_first_layer_height() const`
fn skirt_first_layer_height(print: &Print) -> f64 {
    print.config().float("initial_layer_print_height")
}

/// `object->support_layers().front()->support_type == stInnerTree`: what `add_tree_support_layer()` (PrintObject.cpp) sets,
/// which the organic trees do not use (SupportCommon.cpp).
fn first_support_layer_is_inner_tree(print: &Print, object: &PrintObject) -> FlowResult<bool> {
    Ok(is_tree(object.config().int("support_type")) && SupportParameters::new(object, print)?.support_style != SupportMaterialStyle::SmsTreeOrganic as i32)
}

/// Brim.cpp:55-59
pub(crate) fn brim_exclusion_clearance(flow: &Flow) -> i64 {
    let width_spacing_delta = (flow.scaled_width() - flow.scaled_spacing()).max(0);
    (width_spacing_delta + 1) / 2 + scaled_epsilon() as i64
}

/// The regions a nozzle must not enter, for each extruder: the established bed polygon still clips the bed edge and legacy
/// areas. Only explicit volumes use the new Z-aware trimming.
pub(crate) fn collision_volumes_by_extruder(config: &libslic3r::print_config::config_def::DynamicPrintConfig) -> Vec<Vec<BedExcludeRegion>> {
    if !has_bed_exclude_volumes(config) {
        return Vec::new();
    }
    let mut regions_by_extruder = get_bed_excluded_regions_by_extruder(config);
    for regions in &mut regions_by_extruder {
        regions.retain(BedExcludeRegion::is_collision_volume);
    }
    regions_by_extruder
}

/// Brim.cpp:98-105. ORCA: Brim can follow the post-EFC outline when enabled.
fn use_brim_efc_outline(object: &PrintObject) -> bool {
    let config = object.config();
    config.boolean("brim_use_efc_outline")
        && config.float("elefant_foot_compensation") > 0.
        && config.int("elefant_foot_compensation_layers") > 0
        && config.int("raft_layers") == 0
}

/// Brim.cpp:107-128. ORCA: Helper for projecting painted ears to the EFC outline.
fn closest_point_on_expolygons(polygons: &ExPolygons, from: &Point) -> Option<Point> {
    let mut min_dist2 = f64::MAX;
    let mut closest_out = None;
    for poly in polygons {
        for contour in std::iter::once(&poly.contour).chain(&poly.holes) {
            for line in contour.lines() {
                let mut candidate = Point::new(0, 0);
                let dist2 = LineMemberDistances::distance_to_squared(&line, from, Some(&mut candidate));
                if dist2 < min_dist2 {
                    min_dist2 = dist2;
                    closest_out = Some(candidate);
                }
            }
        }
    }
    closest_out
}

/// ExPolygon.cpp:115-125 `bool ExPolygon::contains(const Point &point, bool border_result = true) const`
fn expolygon_contains(expolygon: &ExPolygon, point: &Point) -> bool {
    PolygonContains::contains(&expolygon.contour, point, true) && !expolygon.holes.iter().any(|hole| PolygonContains::contains(hole, point, false))
}

/// Brim.cpp:130-153. ORCA: Keep painted ear projection on the matching island when using EFC outline.
fn closest_point_on_matching_island(raw_outline: &ExPolygons, efc_outline: &ExPolygons, from: &Point) -> Option<Point> {
    if let Some(island) = raw_outline.iter().find(|island| expolygon_contains(island, from)) {
        let island_outline = intersection_ex(efc_outline.as_slice(), island);
        if !island_outline.is_empty() {
            return closest_point_on_expolygons(&island_outline, from);
        }
    }
    closest_point_on_expolygons(efc_outline, from)
}

/// Brim.cpp:155-164. ORCA: Use post-processed first-layer slices (including EFC) for brim outline.
/// Returns ExPolygons of the bottom layer after all first-layer modifiers
/// (including elephant foot compensation, if enabled) have been applied.
fn get_print_object_bottom_layer_expolygons(print_object: &PrintObject) -> ExPolygons {
    print_object.layers()[0]
        .regions()
        .iter()
        .flat_map(|region| region.slices.surfaces.as_slice().closing_ex(scaled_epsilon() as f32, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT))
        .collect()
}

/// Brim.cpp:166-196 `double getadhesionCoeff(const PrintObject* printObject)`: BBS adhesion coefficients from print object
/// class. `extruder_params` is `Model::extruderParamsMap`.
fn getadhesion_coeff(print: &Print, print_object: &PrintObject, extruder_params: &BTreeMap<usize, ExtruderParams>) -> f64 {
    let model_object = print_object.model_object(print);

    let extruders_first_layer: Vec<usize> = print_object.layers()[0]
        .regions()
        .iter()
        .filter(|region| region.has_extrusions())
        .map(|region| print_object.printing_region(region.region_id()).borrow().extruder(FlowRole::ExternalPerimeter) as usize)
        .collect();
    let mut adhesion_coeff = 1.;
    // FIDELITY-NOTE: the C++ leaves out the helper volumes of a precise seam (172), a type the shared model does not have.
    for model_volume in &model_object.volumes {
        let extruder_id = model_volume.extruder_id(model_object) as isize as usize;
        if extruders_first_layer.contains(&extruder_id) {
            if let Some(params) = extruder_params.get(&extruder_id) {
                adhesion_coeff = get_adhesion_coefficient(&params.material_name);
            }
        }
    }

    adhesion_coeff
}

/// Brim.cpp:392-453 `static ExPolygons make_brim_ears(const PrintObject* object)`: the ears painted on the model.
fn make_brim_ears(print: &Print, object: &PrintObject) -> ExPolygons {
    let mut mouse_ears_ex: ExPolygons = Vec::new();
    let model_object = object.model_object(print);
    if model_object.brim_points.is_empty() {
        return mouse_ears_ex;
    }
    // ORCA: Painted ears follow the EFC-adjusted outline when enabled, while
    // preserving their position along the selected outline segment.
    let efc_outline = use_brim_efc_outline(object).then(|| get_print_object_bottom_layer_expolygons(object)).unwrap_or_default();
    let raw_outline = &object.layers()[0].lslices;

    let trsf = model_object.instances[0].get_transformation();
    let mut model_trsf = trsf.get_matrix_no_offset();
    let center_offset = object.center_offset();
    // `pretranslate` of an affine transform adds to its translation (Eigen Transform.h).
    model_trsf[(0, 3)] += -(center_offset.x as f64 * scaling_factor());
    model_trsf[(1, 3)] += -(center_offset.y as f64 * scaling_factor());
    for pt in &model_object.brim_points {
        let world_pos = pt.transform(&trsf.get_matrix(false, false, false, false));
        if world_pos.z > 0. {
            continue;
        }
        let mut contour = ear_circle(scale_(pt.head_front_radius as f64) as i64);
        let pos = pt.transform(&model_trsf);
        let mut center = Point::new(scale_(pos.x as f64) as i32 as i64, scale_(pos.y as f64) as i32 as i64);

        // ORCA: Project painted ears to the EFC-adjusted outline when enabled.
        if !efc_outline.is_empty() {
            // ORCA: Project within the matching island to avoid drifting to another island.
            if let Some(closest_point) = closest_point_on_matching_island(raw_outline, &efc_outline, &center) {
                center = closest_point;
            }
        }

        contour.translate(center);
        mouse_ears_ex.push(ExPolygon { contour, holes: Vec::new() });
    }
    mouse_ears_ex
}

/// Brim.cpp:474-477 `struct brimWritten`
struct BrimWritten {
    obj: bool,
    sup: bool,
}

/// Brim.cpp:457-762 `static ExPolygons outer_inner_brim_area(const Print& print, const float no_brim_offset,
/// std::map<ObjectInstanceID, ExPolygons>& brimAreaMap, std::vector<std::pair<ObjectID, unsigned int>>& objPrintVec,
/// std::vector<unsigned int>& printExtruders)`: create all brims. `extruder_params` is `Model::extruderParamsMap`,
/// `print_speed_map` is `Model::printSpeedMap`. The C++ collects the holes as well and does not use them.
fn outer_inner_brim_area(
    print: &Print,
    no_brim_offset: f32,
    brim_area_map: &mut BTreeMap<ObjectInstanceID, ExPolygons>,
    obj_print_vec: &[(ObjectID, u32)],
    print_extruders: &[u32],
    extruder_params: &BTreeMap<usize, ExtruderParams>,
    print_speed_map: &GlobalSpeedMap,
) -> FlowResult<ExPolygons> {
    let flow = brim_flow(print)?;
    let exclusion_regions_by_extruder = collision_volumes_by_extruder(print.config());
    let first_layer_top_z = skirt_first_layer_height(print).max(0.);
    let exclusion_clearance = brim_exclusion_clearance(&flow);
    let resolution = crate::print::scaled_resolution();

    let mut no_brim_area: ExPolygons = Vec::new();

    let mut brim_to_write: BTreeMap<ObjectID, BrimWritten> = BTreeMap::new();
    for object_with_extruder in obj_print_vec {
        brim_to_write.entry(object_with_extruder.0).or_insert(BrimWritten { obj: true, sup: true });
    }

    let mut object_islands: ExPolygons = Vec::new();
    for &extruder_no in print_extruders {
        let extruder_no = extruder_no + 1;
        for object_with_extruder in obj_print_vec {
            let object = print.objects().iter().find(|obj| obj.id() == object_with_extruder.0).expect("print object of the ID");
            let object_id = object.id();
            let config = object.config();
            let brim_type = config.int("brim_type");
            let is_type = |t: BrimType| brim_type == t.to_int();
            let brim_offset = scale_(config.float("brim_object_gap")) as f32;
            let flow_width = flow.scaled_spacing() as f64 * scaling_factor();
            let mut brim_width = scale_((config.float("brim_width") / flow_width / 2.).floor() * flow_width * 2.) as f32;
            let scaled_flow_width = flow.scaled_spacing() as f32;
            let scaled_additional_brim_width = scale_((5. / flow_width / 2.).floor() * flow_width * 2.) as f32;
            let scaled_half_min_adh_length = scale_(1.1) as f32;
            let has_brim_auto = is_type(BrimType::BtAutoBrim);
            let use_auto_brim_ears = is_type(BrimType::BtEar);
            let use_brim_ears = is_type(BrimType::BtPainted);
            let use_inner_brim_ears = (use_auto_brim_ears || use_brim_ears) && !config.boolean("brim_ears_outer_only");
            let has_inner_brim = is_type(BrimType::BtInnerOnly) || is_type(BrimType::BtOuterAndInner) || use_inner_brim_ears;
            // btLeadingEdgeOnly is a belt-printer mode; on a flat bed there is no leading
            // edge, so it degrades to an ordinary outer brim rather than silently to none.
            let has_outer_brim = is_type(BrimType::BtOuterOnly)
                || is_type(BrimType::BtOuterAndInner)
                || is_type(BrimType::BtAutoBrim)
                || is_type(BrimType::BtLeadingEdgeOnly)
                || use_auto_brim_ears
                || use_brim_ears;
            let ear_detection_length = scale_(config.float("brim_ears_detection_length")) as i64;
            let brim_ears_max_angle = config.float("brim_ears_max_angle");
            // ORCA: Select brim base slices from EFC-compensated outline when enabled.
            let use_efc_outline = use_brim_efc_outline(object);

            if object_with_extruder.1 == extruder_no && brim_to_write[&object_id].obj {
                let brim_slices_storage;
                let brim_slices: &ExPolygons = if use_efc_outline {
                    brim_slices_storage = get_print_object_bottom_layer_expolygons(object);
                    &brim_slices_storage
                } else {
                    &object.layers()[0].lslices
                };
                let mut brim_area_object: ExPolygons = Vec::new();
                let mut no_brim_area_object: ExPolygons = Vec::new();
                let adhesion = getadhesion_coeff(print, object, extruder_params);
                let max_speed = find_max_speed(object.model_object(print), print_speed_map);
                // BBS: support shared object logic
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
                        let thermal_length_ref = get_thermal_length_of_group(&group_volumes, shared_model_object, extruder_params);
                        let brim_width_raw;
                        (brim_width_raw, group_height) = config_brim_width_by_volume_groups(
                            adhesion,
                            max_speed,
                            &group_volumes,
                            shared_model_object,
                            thermal_length_ref,
                            &volume_group.slices,
                        );
                        brim_width = scale_((brim_width_raw / flow_width / 2.).floor() * flow_width * 2.) as f32;
                    }
                    let volume_group_slices_efc;
                    let volume_group_slices: &ExPolygons = if use_efc_outline {
                        // ORCA: When using EFC outline, restrict per-volume-group slices to the
                        // EFC-adjusted bottom footprint to keep brim width heuristics consistent.
                        volume_group_slices_efc = intersection_ex(brim_slices.as_slice(), volume_group.slices.as_slice());
                        &volume_group_slices_efc
                    } else {
                        &volume_group.slices
                    };
                    for ex_poly in volume_group_slices {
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
                        // BBS: brim width should be limited to the 1.5*boundingboxSize of a single polygon.
                        if has_brim_auto {
                            let bbox2 = get_extents(&ex_poly.contour);
                            let size = (bbox2.max.x - bbox2.min.x).max(bbox2.max.y - bbox2.min.y) as f32;
                            brim_width_mod = if size < brim_width_mod { size } else { brim_width_mod };
                        }
                        brim_width_mod = (brim_width_mod / scaled_flow_width / 2.).floor() * scaled_flow_width * 2.;

                        let mut ex_poly_holes_reversed: Polygons = ex_poly.holes.clone();
                        polygons_reverse(&mut ex_poly_holes_reversed);
                        let holes_reversed = ex_poly_holes_reversed.as_slice();

                        if has_outer_brim {
                            // BBS: inner and outer boundary are offset from the same polygon incase of round off error.
                            let inner_expoly = ex_poly.contour.offset_ex(brim_offset, JoinType::jtRound, resolution);
                            let outer_expoly = if use_brim_ears {
                                make_brim_ears(print, object)
                            } else if use_auto_brim_ears {
                                let size_ear = (brim_width_mod - brim_offset - flow.scaled_spacing() as f32) as i64;
                                make_brim_ears_auto(&inner_expoly, size_ear, ear_detection_length, brim_ears_max_angle, true)
                            } else {
                                inner_expoly.as_slice().offset_ex(brim_width_mod, JoinType::jtRound, resolution)
                            };
                            brim_area_object.extend(diff_ex(outer_expoly.as_slice(), inner_expoly.as_slice()));
                        }
                        if has_inner_brim {
                            let inner_expoly = offset_ex(holes_reversed, -brim_width - brim_offset);
                            let outer_expoly = if use_brim_ears {
                                make_brim_ears(print, object)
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
                let object_island = brim_slices.as_slice().offset_ex(brim_offset, JoinType::jtRound, resolution);
                no_brim_area_object.extend(object_island.iter().cloned());

                brim_to_write.get_mut(&object_id).expect("the object is in the list").obj = false;
                for (instance_idx, instance) in object.instances().iter().enumerate() {
                    if !brim_area_object.is_empty() {
                        append_and_translate(brim_area_map.entry((object_id, instance_idx)).or_default(), &brim_area_object, instance, print);
                    }
                    append_and_translate(&mut no_brim_area, &no_brim_area_object, instance, print);
                    append_and_translate(&mut object_islands, &object_island, instance, print);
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
                let mut no_brim_area_support: ExPolygons = Vec::new();
                if let Some(support_layer) = object.support_layers().first() {
                    if first_support_layer_is_inner_tree(print, object)? {
                        // BBS
                        for ex_poly in &support_layer.layer.lslices {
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
                    append_and_translate(&mut no_brim_area, &no_brim_area_support, instance, print);
                }
            }
        }
    }

    let mut extruder_printable_area: Vec<Polygons> = print.get_extruder_printable_polygons();
    let extruder_count = print.config().floats("nozzle_diameter").len();
    // Orca: if per-extruder print area is not specified, use the whole bed as printable area for all extruders
    if extruder_printable_area.is_empty() {
        let bed_poly = bed_polygon(print.full_print_config(), print.config().points("bed_exclude_area"));
        extruder_printable_area.resize(extruder_count, vec![bed_poly]);
    }
    let physical_extruder_count = extruder_count.max(extruder_printable_area.len());
    // `print.has_wipe_tower()`: only a print with a tower has its outer wall.
    let tower = print.get_fake_wipe_tower();
    if let Some((_, outer_wall)) = tower.outer_wall.iter().next() {
        for polyline in outer_wall {
            let mut points = polyline.points.clone();
            multi_point::remove_duplicate_points(&mut points);
            let mut contour = Polygon::from_points(points);
            contour.translate(Point::new(scale_(tower.pos[0] as f64).point_round() as i64, scale_(tower.pos[1] as f64).point_round() as i64));
            no_brim_area.push(ExPolygon { contour, holes: Vec::new() });
        }
    }

    for object in print.objects() {
        let mut extruder_no_brim_area = no_brim_area.clone();
        let mut object_physical_extruders: Vec<usize> = Vec::new();

        if let Some(&(_, filament)) = obj_print_vec.iter().find(|item| item.0 == object.id()).filter(|item| item.1 > 0) {
            object_physical_extruders = bed_exclusion_physical_extruders(
                print.config(),
                print.m_nozzle_group_result.as_deref(),
                is_bbl_printer(print.config()),
                &[filament - 1],
                physical_extruder_count,
                0,
            );
            for bed_poly in object_physical_extruders.iter().filter_map(|&extruder_id| extruder_printable_area.get(extruder_id)) {
                let around_the_bed = bed_poly.as_slice().offset(scale_(30.) as f32, JoinType::jtRound, resolution);
                extruder_no_brim_area.extend(diff_ex(around_the_bed.as_slice(), bed_poly.as_slice()));
            }
        }

        if object_physical_extruders.is_empty() {
            object_physical_extruders = (0..physical_extruder_count).collect();
        }
        let exclusions = active_bed_exclusion_footprints_by_extruder(
            &exclusion_regions_by_extruder,
            &object_physical_extruders,
            0.,
            first_layer_top_z,
            Point::new(0, 0),
            exclusion_clearance,
        );
        for areas in brim_area_map.iter_mut().filter(|(key, _)| key.0 == object.id()).map(|(_, areas)| areas) {
            *areas = diff_ex(areas.as_slice(), extruder_no_brim_area.as_slice());
            if !exclusions.is_empty() {
                *areas = diff_ex(areas.as_slice(), exclusions.as_slice());
            }
        }
    }

    let mut brim_area: ExPolygons = Vec::new();
    for object in print.objects() {
        // BBS: brim should be contacted to at least one object's island or brim area
        let keys: Vec<ObjectInstanceID> = brim_area_map.keys().filter(|key| key.0 == object.id()).copied().collect();
        for key in keys {
            // find other objects' brim area
            let other_ex_polys: ExPolygons = brim_area_map.iter().filter(|(other_key, _)| **other_key != key).flat_map(|(_, areas)| areas.iter().cloned()).collect();

            let area = brim_area_map.get_mut(&key).expect("the instance has a brim area");
            let temp_area = std::mem::take(area);

            for (ia, ta) in temp_area.iter().enumerate() {
                // find this object's other brim area
                let other_ex_poly: ExPolygons = temp_area.iter().enumerate().filter(|&(iao, _)| iao != ia).map(|(_, other)| other.clone()).collect();

                let offseted_ta = ta.offset_ex((flow.scaled_spacing() * 2) as f32, JoinType::jtRound, resolution);
                if !intersection_ex(offseted_ta.as_slice(), object_islands.as_slice()).is_empty()
                    || !intersection_ex(offseted_ta.as_slice(), other_ex_poly.as_slice()).is_empty()
                    || !intersection_ex(offseted_ta.as_slice(), other_ex_polys.as_slice()).is_empty()
                {
                    area.push(ta.clone());
                }
            }
            brim_area.extend(area.iter().cloned());
        }
    }
    Ok(brim_area)
}

/// Brim.cpp:928-1014 `void make_brim(const Print& print, PrintTryCancel try_cancel, Polygons& islands_area, std::map<ObjectID,
/// ExtrusionEntityCollection>& brimMap, std::map<ObjectInstanceID, ExtrusionEntityCollection>& brimMapByInstance,
/// std::vector<std::pair<ObjectID, unsigned int>> &objPrintVec, std::vector<unsigned int>& printExtruders,
/// std::map<ObjectInstanceID, ExPolygons>* objectBrimAreasByInstanceOut)`: an overload of the orignal brim generator that
/// generates the brim by obj and by extruders. The brims by instance and their areas go to `print.m_instance_brims`.
pub fn make_brim(
    print: &mut Print,
    islands_area: &mut Polygons,
    brim_map: &mut BTreeMap<ObjectID, ExtrusionEntityCollection>,
    obj_print_vec: &[(ObjectID, u32)],
    print_extruders: &[u32],
    extruder_params: &BTreeMap<usize, ExtruderParams>,
    print_speed_map: &GlobalSpeedMap,
) -> FlowResult<()> {
    print.m_instance_brims.clear();
    // Belt printers never use the flat plate brim.
    if print.config().boolean("belt_printer") {
        return Ok(());
    }

    let mut brim_area_map: BTreeMap<ObjectInstanceID, ExPolygons> = BTreeMap::new();
    let flow = brim_flow(print)?;
    let islands_area_ex =
        outer_inner_brim_area(print, flow.scaled_spacing() as f32, &mut brim_area_map, obj_print_vec, print_extruders, extruder_params, print_speed_map)?;

    if !print.config().boolean("combine_brims") {
        let mut claimed_area: ExPolygons = Vec::new();
        for areas in brim_area_map.values_mut() {
            *areas = diff_ex(areas.as_slice(), claimed_area.as_slice());
            claimed_area.extend(areas.iter().cloned());
        }
    }

    // BBS: Find boundingbox of the first layer
    let mut boxes: Vec<BoundingBox> = Vec::with_capacity(print.objects().len());
    for object in print.objects() {
        // ORCA: Use EFC-compensated outline for brim bounding box when enabled.
        let brim_slices = if use_brim_efc_outline(object) { get_print_object_bottom_layer_expolygons(object) } else { object.layers()[0].lslices.clone() };
        let mut polygons: Polygons = brim_slices.into_iter().map(|ex_poly| ex_poly.contour).collect();
        if let Some(support_layer) = object.support_layers().first() {
            polygons.extend(polygons_covered_by_spacing(&support_layer.support_fills.entities, 0.)?);
        }
        let mut bbx = BoundingBox::new();
        for instance in object.instances() {
            let shift = instance.shift_without_plate_offset(print);
            for polygon in &polygons {
                bbx.merge(&get_extents(&polygon.translated(shift)));
            }
        }
        for ex_poly in brim_area_map.iter().filter(|(key, _)| key.0 == object.id()).flat_map(|(_, areas)| areas) {
            bbx.merge(&get_extents(&ex_poly.contour));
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

    // Orca: Generate brims per object instance. If Combine brims is enabled,
    // Print::_make_skirt() will join the touching ones.
    for (key, areas) in brim_area_map {
        let mut brim = ExtrusionEntityCollection::new();
        if !areas.is_empty() {
            brim = make_brim_infill(&areas, &flow, skirt_first_layer_height(print), plate_shift)?;
            brim_map.entry(key.0).or_default().entities.extend(brim.entities.iter().cloned());
        }
        // Orca: keep translated brim footprints for skirt grouping.
        let area = areas.iter().map(|area| area.translated(plate_shift)).collect();
        print.m_instance_brims.insert(key, InstanceBrim { area, brim });
    }
    Ok(())
}
