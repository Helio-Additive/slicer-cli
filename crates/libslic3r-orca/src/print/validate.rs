//! `Print::validate()` (Print.cpp:2087-3067) and the checks it calls. The front end calls it after `Print::apply()` and before
//! `Print::process()`.

use super::applied::{
    append_painted_everywhere_extruders, extruders as print_extruders, object_extruders, object_extruders_of, printing_extruders, update_shrinkage_compensation,
    wipe_tower_certain_before_slicing,
};
use super::compacted_tower::compacted_wipe_tower_clearance_valid;
use super::wipe_tower::extruder_shared_printable_polygon;
use super::{is_tree, TL_SMOOTH};
use crate::belt_brim::{has_belt_brim, has_tilted_belt, BELT_BRIM_MAX_TILT_DEG};
use crate::belt_purge::has_belt_purge_tower;
use crate::clipper_utils::{diff, intersection, offset};
use crate::flow::{support_material_flow, support_material_interface_flow};
use crate::front_end::has_wipe_tower;
use crate::g_code::do_export::get_bed_temp_key;
use crate::gcode::adaptive_pa_processor::{adaptive_pa_model_has_measurements, validate_adaptive_pa_model};
use crate::gcode::wipe_tower_estimate::{estimate_wipe_tower_first_layer_outline, estimate_wipe_tower_footprint, resolve_wipe_tower_type};
use crate::imex_helpers::{imex_multicolor_block_reason, imex_resolve_routing, is_parallel_mode};
use crate::material_type::get_temperature_range;
use crate::model::intersects_bed_exclude_region;
use crate::print_config::bed_exclude::{
    bed_exclusion_extruder_for_filament, get_bed_excluded_regions, get_bed_excluded_regions_by_extruder, BedExcludeRegion,
};
use crate::print_config::enums::{s_keys_map_BedType, BrimType, FilamentMapMode, InfillPattern, SupportMaterialStyle};
use crate::print_config::{is_bbl_printer, nozzle_diameter_for_filament};
use crate::print_region;
use crate::pellet_adaptive_layers::{has_pellet_adaptive_layers, sliced_layer_height_profile};
use libslic3r::clipper::{libcxx_sort, JoinType};
use libslic3r::clipper_utils::cpp::Offset;
use libslic3r::config::{ConfigBase, ConfigEnum};
use libslic3r::filament_mixer::expand_mixed_filaments;
use libslic3r::flow::FlowRole;
use libslic3r::geometry::geometry::{assemble_transform, Vec3d};
use libslic3r::geometry::{BoundingBox, Point, Polygon};
use libslic3r::libslic3r::{scaling_factor, sort_remove_duplicates, EPSILON};
use libslic3r::model::{Model, ModelInstance, ModelVolume};
use libslic3r::object_id::ObjectID;
use libslic3r::print::faithful::{Print, PrintObject};
use libslic3r::print_base::{StringExceptionType, StringObjectException};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_config::enums::{DraftShield, PrintSequence, SupportMaterialPattern, WallSequence};
use libslic3r::slicing::{check_object_layers_fixed, equal_layering};
use libslic3r::support::tree_support_3d::assemble_faithful_print_with_variants;
use libslic3r::triangle_selector::EnforcerBlockerType;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::libslic3r::scale_;
use libslic3r_snapmaker::print::applied::{object_skirt_offset, sequential_object_distance};
use libslic3r_snapmaker::print::validate::{has_g92e0, inflated, Collisions};
use libslic3r_snapmaker::print::with_convex_hulls;
use crate::print_config::enums::GCodeFlavor;
use libslic3r_snapmaker::slicing::generate_object_layers;

/// libslic3r.h:78
const MAX_LINE_WIDTH_MULTIPLIER: f64 = 5.;

/// `Print::apply()` of the live print, whose parts have their convex hulls: the C++ computes the hull of a volume when the volume
/// is made, the shared loader leaves it out for the model of a live print.
pub fn applied_print(live: &libslic3r::print::Print) -> Result<Print, String> {
    let model = with_convex_hulls(live.extruders_model().ok_or("the print has no model")?.clone());
    let settings = live.raw_settings.as_ref().ok_or("the print has no settings")?;
    Ok(assemble_faithful_print_with_variants(&model, &libslic3r::print::full_print_config_from_settings(settings), live.print_variant_index()))
}

/// [`Print::validate`] of the print the program slices. `warnings` gets what does not stop the print.
pub fn validate(live: &libslic3r::print::Print, warnings: Option<&mut Vec<StringObjectException>>) -> StringObjectException {
    if live.objects().is_empty() {
        return StringObjectException::default();
    }
    // FIDELITY-NOTE: an error here is an exception in the C++ (a support line too thin for a flow), which leaves
    // Print::validate() and ends the program with the same sentence.
    applied_print(live)
        .and_then(|print| validate_print(&print, warnings, &mut Collisions::default()))
        .unwrap_or_else(|error| error_text(&error))
}

/// The collisions that `Print::validate()` hands back for a print of `model`.
pub fn collisions(model: &Model, full_config: &DynamicPrintConfig) -> Collisions {
    let mut collisions = Collisions::default();
    let print = assemble_faithful_print_with_variants(&with_convex_hulls(model.clone()), full_config, &[0]);
    // An error leaves no hulls; validate() itself reports it.
    let _ = validate_print(&print, None, &mut collisions);
    collisions
}

/// Print.cpp:2128-2256: whether the colors and the filaments of the plate fit the parallel mode of independent carriages.
fn check_parallel_mode(print: &Print) -> StringObjectException {
    let config = print.config();
    if !config.boolean("is_imex") {
        return StringObjectException::default();
    }
    let object = &print.objects()[0];
    let parallel_mode = object.config().string("imex_parallel_mode");
    if !is_parallel_mode(parallel_mode) {
        return StringObjectException::default();
    }
    // Tool changes added from the layer slider switch heads mid-print as a painted color does, so they count here.
    let used_filaments = print_extruders(print, true);
    let pem = config.ints("physical_extruder_map");
    let routing = imex_resolve_routing(config, parallel_mode, &used_filaments, pem);
    let error = |string: &str| error_of(string, Some(object.model_object(print).id()), "");

    // A mixed filament is blended at the nozzle by its component toolheads, and a
    // parallel mode is already using those toolheads to print copies or mirrors.
    if used_filaments.iter().any(|&slot| config.booleans("filament_is_mixed").get(slot as usize).is_some_and(|&mixed| mixed != 0)) {
        return error("Mixed filaments are not supported in IDEX/IQEX parallel modes. Switch this plate to Primary mode.");
    }

    // Multi-color has the more specific rule and its remedies are self-contained, so it runs ahead of the routing below.
    let reason = imex_multicolor_block_reason(parallel_mode, &routing.active_tools, config.int("imex_tools_per_gantry"), &used_filaments, pem);
    if !reason.is_empty() {
        return error_text(&reason);
    }

    // The IMEX Primary tool prints the sliced paths directly, so it can only use a
    // filament the printer's physical_extruder_map routes to it.
    if routing.primary_unrouted {
        let tool = routing.primary_phys + 1;
        let routed_list = routing.routed_heads.iter().map(|head| format!("T{}", head + 1)).collect::<Vec<_>>().join(", ");
        let where_they_are =
            if routed_list.is_empty() { "none of this plate's filaments are on a configured tool".to_string() } else { format!("this plate's filaments are on {routed_list}") };
        return error(&format!(
            "IDEX/IQEX mode \"{parallel_mode}\" prints with T{tool}, but {where_they_are}. Assign a filament loaded on T{tool}, or switch this plate to \
             Primary mode."
        ));
    }
    StringObjectException::default()
}

fn error_text(string: &str) -> StringObjectException {
    StringObjectException { string: string.to_string(), ..Default::default() }
}

fn error_of(string: &str, object: Option<ObjectID>, opt_key: &str) -> StringObjectException {
    StringObjectException { string: string.to_string(), object, opt_key: opt_key.to_string(), ..Default::default() }
}

/// `Point(scale_(x), scale_(y))`
pub(super) fn scaled_point(x: f64, y: f64) -> Point {
    Point::new(scale_(x).round() as i64, scale_(y).round() as i64)
}

/// PrintBase.hpp `int get_plate_index() const`
pub(super) fn plate_index(print: &Print) -> usize {
    usize::try_from(print.m_model.curr_plate_index).unwrap_or(0)
}

fn plate_shift(print: &Print) -> Point {
    let origin = print.get_plate_origin();
    scaled_point(origin[0], origin[1])
}

/// The convex hull of a part of an object's instance on the bed.
pub(super) fn collision_volume_hull(print: &Print, object: &PrintObject, instance: usize, volume: &ModelVolume) -> Polygon {
    let instance = &object.instances()[instance];
    let model_instance = &object.model_object(print).instances[instance.model_instance];
    let mut hull = volume.get_convex_hull_2d(&assemble_transform(
        &Vec3d::new(0., 0., 0.),
        &model_instance.get_rotation(),
        &model_instance.get_scaling_factor(),
        &model_instance.get_mirror(),
    ));
    hull.translate(instance.shift - *object.center_offset());
    hull
}

/// What `m_wipe_tower_data` holds of a tower that is not generated yet.
#[derive(Default)]
pub(super) struct EstimatedTower {
    pub width: f32,
    pub depth: f32,
    pub brim_width: f32,
}

/// Print.cpp:5295-5317 `const WipeTowerData &Print::wipe_tower_data(size_t filaments_cnt) const` before the step `psWipeTower`:
/// the tower has the size of the estimate the placement uses, so validation cannot reject a position the clamp just accepted.
pub(super) fn wipe_tower_data(print: &Print, filaments_cnt: usize) -> EstimatedTower {
    if filaments_cnt == 0 {
        return EstimatedTower::default();
    }
    let max_height = max_object_height(print);
    let layer_height = print.objects().iter().map(|object| object.config().float("layer_height")).fold(f64::MAX, f64::min);
    if max_height < EPSILON {
        return EstimatedTower::default();
    }
    let config = print.config();
    let footprint = estimate_wipe_tower_footprint(config, resolve_wipe_tower_type(config), &print_extruders(print, true), layer_height, max_height);
    EstimatedTower { width: footprint.width as f32, depth: footprint.depth as f32, brim_width: footprint.brim_width as f32 }
}

fn max_object_height(print: &Print) -> f64 {
    print.objects().iter().map(|object| object.height() as f64 * scaling_factor()).fold(0., f64::max)
}

/// `is_auto_filament_map_mode(print.get_filament_map_mode())`
fn is_auto_map(config: &DynamicPrintConfig) -> bool {
    config.int("filament_map_mode") < FilamentMapMode::FmmManual.to_int()
}

/// Print.cpp:132-152 `translated_bed_exclusion_volumes` and `translated_bed_exclusion_volumes_by_extruder`: the regions moved to
/// the plate.
fn translated(print: &Print, mut regions: Vec<BedExcludeRegion>) -> Vec<BedExcludeRegion> {
    for region in &mut regions {
        region.polygon.translate(plate_shift(print));
    }
    regions
}

fn translated_bed_exclusion_volumes_by_extruder(print: &Print) -> Vec<Vec<BedExcludeRegion>> {
    get_bed_excluded_regions_by_extruder(print.config()).into_iter().map(|regions| translated(print, regions)).collect()
}

/// Print.cpp:154-158 `struct BedExclusionCollision`
struct BedExclusionCollision {
    extruder_id: usize,
    collision_volume: bool,
}

/// Print.cpp:171-213 `static std::optional<BedExclusionCollision> colliding_bed_exclusion(const Print &print, const PrintObject
/// &print_object, const ModelInstance &instance, const std::vector<std::vector<BedExcludeRegion>> &regions_by_extruder)`
fn colliding_bed_exclusion(
    print: &Print, print_object: &PrintObject, instance: &ModelInstance, regions_by_extruder: &[Vec<BedExcludeRegion>],
) -> Option<BedExclusionCollision> {
    let front = regions_by_extruder.first()?;
    let model_object = print_object.model_object(print);
    // Print.cpp:160-169 `intersects_bed_exclusion_purpose`
    let intersects = |regions: &[BedExcludeRegion], collision_volume: bool| {
        regions.iter().any(|region| region.is_collision_volume() == collision_volume && intersects_bed_exclude_region(model_object, instance, region))
    };
    // The legacy area is shared by every nozzle. Report it with Orca's
    // established wording even when opt-in collision volumes coexist.
    if intersects(front, false) {
        return Some(BedExclusionCollision { extruder_id: 0, collision_volume: false });
    }
    if regions_by_extruder.iter().flatten().all(|region| !region.is_collision_volume()) {
        return None;
    }

    let config = print.config();
    let (automatic, is_bbl) = (is_auto_map(config), is_bbl_printer(config));
    if automatic && is_bbl {
        // Bambu automatic grouping steers individual filaments away from colliding nozzles; validation only blocks an object when
        // no nozzle can print it.
        return regions_by_extruder
            .iter()
            .all(|regions| intersects(regions, true))
            .then_some(BedExclusionCollision { extruder_id: 0, collision_volume: true });
    }

    // A mixed filament prints with its component filaments.
    let filament_ids =
        expand_mixed_filaments(&printing_extruders(print_object, print), config.booleans("filament_is_mixed"), config.strings("filament_mixed_components"));
    filament_ids.into_iter().find_map(|filament_id| {
        let resolved = bed_exclusion_extruder_for_filament(filament_id as usize, config.ints("filament_map"), automatic, is_bbl, true, regions_by_extruder.len());
        let extruder_id = usize::try_from(resolved).ok()?;
        intersects(&regions_by_extruder[extruder_id], true).then_some(BedExclusionCollision { extruder_id, collision_volume: true })
    })
}

/// The sentence about an object in an exclusion region (Print.cpp:945-953, 1636-1641).
fn bed_exclusion_sentence(print: &Print, name: &str, collision: &BedExclusionCollision) -> String {
    let config = print.config();
    if !collision.collision_volume {
        format!("{name} is too close to exclusion area. There may be collisions when printing.")
    } else if is_auto_map(config) && is_bbl_printer(config) {
        format!("{name} intersects collision volumes for every available extruder.")
    } else {
        format!("{name} intersects a collision volume for extruder {}.", collision.extruder_id + 1)
    }
}

/// Print.cpp:893-1210 `StringObjectException Print::sequential_print_clearance_valid(const Print &print, Polygons *polygons,
/// std::vector<std::pair<Polygon, float>>* height_polygons)`.
///
/// The C++ also numbers the instances here (`ModelInstance::arrange_order`) in the order of the objects in the model, which
/// is the order the live print has them in.
pub fn sequential_print_clearance_valid(print: &Print, collisions: &mut Collisions) -> Result<StringObjectException, String> {
    struct PrintInstanceInfo {
        print_object: usize,
        bounding_box: BoundingBox,
        hull_polygon: Polygon,
        object_index: usize,
    }

    let mut single_object_exception = StringObjectException::default();
    let print_config = print.config();
    let exclusion_volumes = translated_bed_exclusion_volumes_by_extruder(print);
    let (object_skirt_offset, _) = object_skirt_offset(print, 0.)?;
    let mut print_instance_with_bounding_box: Vec<PrintInstanceInfo> = Vec::new();
    {
        // sequential_print_horizontal_clearance_valid
        let mut convex_hulls_other: Vec<Polygon> = Vec::new();
        collisions.polygons.clear();
        let mut intersecting_idxs: Vec<usize> = Vec::new();
        let obj_distance = sequential_object_distance(print, object_skirt_offset);

        for (object_idx, print_object) in print.objects().iter().enumerate() {
            let model_object = print_object.model_object(print);
            // Orca: check convex hull intersection for each instance individually to handle rotation/offset differences correctly
            // Now we check that no instance of convex_hull intersects any of the previously checked object instances.
            for instance in print_object.instances() {
                let model_instance = &model_object.instances[instance.model_instance];
                let convex_hull0 = model_object.convex_hull_2d(&assemble_transform(
                    &Vec3d::new(0., 0., model_instance.get_offset().z),
                    &model_instance.get_rotation(),
                    &model_instance.get_scaling_factor(),
                    &model_instance.get_mirror(),
                ));
                let mut convex_hull = Polygon::default();
                if let Some(grown) = convex_hull0.offset(obj_distance, JoinType::jtRound, scale_(0.1)).into_iter().next() {
                    // tmp may be empty due to clipper's bug, see STUDIO-2452
                    convex_hull = grown;
                    // instance.shift is a position of a centered object, while model object may not be centered.
                    // Convert the shift from the PrintObject's coordinates into ModelObject's coordinates by removing the centering offset.
                    convex_hull.translate(instance.shift - *print_object.center_offset());
                }

                if let Some(collision) = colliding_bed_exclusion(print, print_object, model_instance, &exclusion_volumes) {
                    let sentence = bed_exclusion_sentence(print, &model_object.name, &collision);
                    if single_object_exception.string.is_empty() {
                        single_object_exception.string = sentence;
                        single_object_exception.object = Some(model_instance.id());
                    } else {
                        single_object_exception.string += "\n";
                        single_object_exception.string += &sentence;
                        single_object_exception.object = None;
                    }
                }

                // if output needed, collect indices (inside convex_hulls_other) of intersecting hulls
                for i in 0..convex_hulls_other.len() {
                    if !intersection(&convex_hulls_other[i], &convex_hull).is_empty() {
                        let sentence = format!("{} is too close to others, and collisions may be caused.", model_object.name);
                        if single_object_exception.string.is_empty() {
                            single_object_exception.string = sentence;
                            //ORCA: Pass ModelInstance instead of ModelObject for better selection
                            single_object_exception.object = Some(model_instance.id());
                        } else {
                            // ORCA: Keep the first object so jump works
                            single_object_exception.string += "\n";
                            single_object_exception.string += &sentence;
                        }
                        intersecting_idxs.push(i);
                        intersecting_idxs.push(convex_hulls_other.len());
                        break;
                    }
                }
                print_instance_with_bounding_box.push(PrintInstanceInfo {
                    print_object: object_idx,
                    bounding_box: convex_hull.bounding_box(),
                    hull_polygon: convex_hull.clone(),
                    object_index: print_object.m_model_object,
                });
                convex_hulls_other.push(convex_hull);
            }
        }
        // use collected indices (inside convex_hulls_other) to update output
        intersecting_idxs.sort_unstable();
        intersecting_idxs.dedup();
        for i in intersecting_idxs {
            collisions.polygons.push(std::mem::take(&mut convex_hulls_other[i]));
        }
    }

    // calc sort order
    let hc1 = scale_(print_config.float("extruder_clearance_height_to_lid")); // height to lid
    let hc2 = scale_(print_config.float("extruder_clearance_height_to_rod")); // height to rod
    let printable_height = scale_(print_config.float("printable_height"));

    // sort the print instance
    let mut order: Vec<usize> = (0..print_instance_with_bounding_box.len()).collect();
    libcxx_sort(&mut order, |l: &usize, r: &usize| {
        print_instance_with_bounding_box[*l].object_index < print_instance_with_bounding_box[*r].object_index
    });
    let sorted: Vec<&PrintInstanceInfo> = order.iter().map(|&i| &print_instance_with_bounding_box[i]).collect();

    // sequential_print_vertical_clearance_valid
    // if objects are not overlapped on y-axis, they will not collide even if they are taller than extruder_clearance_height_to_rod
    let shrink = -scale_(0.5f64.mul_add(print_config.float("extruder_clearance_radius"), object_skirt_offset as f64));
    let mut too_tall_instances: Vec<(usize, f32)> = Vec::new();
    for (k, inst) in sorted.iter().enumerate() {
        // Only the offset from the nozzle to the slide bar needs to be considered, which is much smaller than the collision radius of the entire tool head.
        let bbox = inflated(&inst.bounding_box, shrink);
        let mut height = if k == sorted.len() - 1 { printable_height } else { hc1 };
        for other in &sorted[k + 1..] {
            let inter_min = bbox.min.y.max(other.bounding_box.min.y); // min y of intersection
            let inter_max = bbox.max.y.min(other.bounding_box.max.y); // max y of intersection. length=max_y-min_y>0 means intersection exists
            if inter_max - inter_min > 0 {
                height = hc2;
                break;
            }
        }
        if height < print.objects()[inst.print_object].max_z() {
            too_tall_instances.push((order[k], (height * libslic3r::libslic3r::scaling_factor()) as f32));
        }
    }

    // FIDELITY-NOTE: the C++ keeps them in a map by the address of the instance. The instances of one object lie one behind
    // the other and the objects are allocated in order, so this is the order of the objects and their instances.
    too_tall_instances.sort_by_key(|&(instance, _)| instance);
    for (instance, height) in too_tall_instances {
        let info = &print_instance_with_bounding_box[instance];
        let model_object = print.objects()[info.print_object].model_object(print);
        let sentence = format!("{} is too tall, and collisions will be caused.", model_object.name);
        if single_object_exception.string.is_empty() {
            single_object_exception.string = sentence;
            single_object_exception.object = Some(model_object.id());
        } else {
            single_object_exception.string += "\n";
            single_object_exception.string += &sentence;
            single_object_exception.object = None;
        }
        collisions.height_polygons.push((info.hull_polygon.clone(), height));
    }

    Ok(single_object_exception)
}

/// Print.cpp:1593-1751 `static StringObjectException layered_print_cleareance_valid(const Print &print, StringObjectException
/// *warning)`
fn layered_print_cleareance_valid(print: &Print, warning: &mut StringObjectException) -> StringObjectException {
    // GCode.cpp:3331-3363 `sort_object_instances_by_model_order(print, true)`: by the place in the model's object and instance lists.
    let objects = print.objects();
    let mut print_instances_ordered: Vec<(usize, usize)> =
        objects.iter().enumerate().flat_map(|(object, print_object)| (0..print_object.instances().len()).map(move |instance| (object, instance))).collect();
    print_instances_ordered.sort_by_key(|&(object, instance)| (objects[object].m_model_object, objects[object].instances()[instance].model_instance));
    if print_instances_ordered.is_empty() {
        return StringObjectException::default();
    }

    let config = print.config();
    let plate_origin = print.get_plate_origin();
    let exclusion_volumes = translated_bed_exclusion_volumes_by_extruder(print);
    // Print.cpp:215-222 `full_height_bed_exclusion_polygons`
    let prime_tower_exclude_polys: Vec<Polygon> =
        translated(print, get_bed_excluded_regions(config)).into_iter().filter(|region| !region.has_z_range).map(|region| region.polygon).collect();
    let wrapping_detection = config.boolean("enable_wrapping_detection");
    let wrapping_poly =
        Polygon::from_points(config.points("wrapping_exclude_area").iter().map(|pt| scaled_point(pt.x + plate_origin[0], pt.y + plate_origin[1])).collect());
    let reaches_wrapping_area = |polygons: &[Polygon]| wrapping_detection && !intersection(std::slice::from_ref(&wrapping_poly), polygons).is_empty();

    let mut convex_hulls_other: Vec<Polygon> = Vec::new();
    // Orca: check convex hull intersection for each instance individually
    for (object, instance) in print_instances_ordered {
        let print_object = &objects[object];
        let model_object = print_object.model_object(print);
        let model_instance = &model_object.instances[print_object.instances()[instance].model_instance];
        let name = &model_object.name;
        let mut current_instance_hulls = Vec::new();
        for volume in model_object.volumes.iter().filter(|volume| volume.is_model_part()) {
            let volume_hull = collision_volume_hull(print, print_object, instance, volume);
            if reaches_wrapping_area(std::slice::from_ref(&volume_hull)) {
                let sentence = format!("{name} is too close to the clumping detection area. There may be collisions when printing.\n");
                return error_of(&sentence, Some(model_instance.id()), "");
            }
            current_instance_hulls.push(volume_hull);
        }
        if let Some(collision) = colliding_bed_exclusion(print, print_object, model_instance, &exclusion_volumes) {
            return error_of(&(bed_exclusion_sentence(print, name, &collision) + "\n"), Some(model_instance.id()), "");
        }

        if !intersection(&convex_hulls_other[..], &current_instance_hulls[..]).is_empty() {
            if !warning.string.is_empty() {
                warning.string += "\n";
            }
            warning.string += &format!("{name} is too close to others, and collisions may be caused.");
            // ORCA: Keep the first object so jump works
            warning.object = warning.object.or(Some(model_instance.id()));
            warning.is_warning = true;
            warning.r#type = StringExceptionType::StringExceptObjectCollisionInLayerPrint;
        }
        convex_hulls_other.append(&mut current_instance_hulls);
    }

    // BBS: add the wipe tower check logic
    // Custom G-code tool changes (MultiAsSingle) build a real tower on a plate whose objects
    // all use one filament, so they have to be counted or the hull below collapses to a point.
    let filaments_count = print_extruders(print, true).len();
    let plate_index = plate_index(print);
    let x = (config.float_at("wipe_tower_x", plate_index) + plate_origin[0]) as f32;
    let y = (config.float_at("wipe_tower_y", plate_index) + plate_origin[1]) as f32;
    let a = config.float("wipe_tower_rotation_angle") as f32;
    let angle = (std::f32::consts::PI * a / 180.) as f64;

    // The estimate resolves the effective width (a rib wall squares the tower).
    let EstimatedTower { width, depth, brim_width } = wipe_tower_data(print, filaments_count);
    let brim = scale_(brim_width as f64) as f32;

    let corner = |x: f32, y: f32| scaled_point(x as f64, y as f64);
    let mut convex_hulls_temp: Vec<Polygon> = Vec::new();
    if has_wipe_tower(config) {
        let mut hull = Polygon::from_points(vec![corner(x, y), corner(x + width, y), corner(x + width, y + depth), corner(x, y + depth)]);
        crate::fill_rectilinear::rotate_around(&mut hull.points, angle, corner(x, y));
        convex_hulls_temp.push(hull);
    }
    // Pre-generation the body grows by the brim only when its width is explicit; the auto brim and a Type2 cone base depend on the
    // tower height, exact only once generated, so they only warn here - the exact footprint is re-checked in _make_wipe_tower.
    let tower_polys_checked =
        if config.float("prime_tower_brim_width") >= 0. { offset(&convex_hulls_temp[..], brim) } else { convex_hulls_temp.clone() };
    let mut tower_polys_estimated: Vec<Polygon> = Vec::new();
    if !convex_hulls_temp.is_empty() {
        let mut base =
            estimate_wipe_tower_first_layer_outline(config, resolve_wipe_tower_type(config), width as f64, depth as f64, max_object_height(print));
        base.rotate(angle);
        base.translate(corner(x, y));
        tower_polys_estimated = offset(&base, brim);
    }
    let excluded = |tower: &[Polygon]| !intersection(&prime_tower_exclude_polys[..], tower).is_empty();
    // Object proximity stays a body-only warning: brim near-misses would newly warn on
    // many setups that print fine.
    if !intersection(&convex_hulls_other[..], &convex_hulls_temp[..]).is_empty() {
        warning.string += "Prime tower is too close to others, and collisions may be caused.\n";
    }
    if excluded(&tower_polys_checked) {
        return error_text("Prime tower is too close to an exclusion area, and collisions will be caused.\n");
    }
    if reaches_wrapping_area(&tower_polys_checked) {
        return error_text("Prime tower is too close to the clumping detection area, and collisions will be caused.\n");
    }
    if excluded(&tower_polys_estimated) {
        warning.string += "Prime tower is too close to an exclusion area. There may be collisions when printing.\n";
    }
    if reaches_wrapping_area(&tower_polys_estimated) {
        warning.string += "Prime tower is too close to the clumping detection area. There may be collisions when printing.\n";
    }
    // No gate on "is there a tower": one that is not printed estimates to zero, so the hulls
    // are degenerate and every check passes.
    let mut printable_polys = extruder_shared_printable_polygon(config);
    for polygon in &mut printable_polys {
        polygon.translate(plate_shift(print));
    }
    if !diff(&tower_polys_checked[..], &printable_polys[..]).is_empty() {
        // Moving the tower does not help when no area is reached by every extruder.
        return error_text(if printable_polys.is_empty() {
            "The extruder printable areas share no common area, so the prime tower cannot be printed.\n"
        } else {
            "Prime tower is partially outside the printable area, and it cannot be printed.\n"
        });
    }
    if !diff(&tower_polys_estimated[..], &printable_polys[..]).is_empty() {
        warning.string += "Prime tower is partially outside the printable area, and it cannot be printed.\n";
    }
    StringObjectException::default()
}

/// Print.hpp `enum FilamentCompatibilityType`, the ones `check_multi_filaments_compatibility` gives.
#[derive(PartialEq)]
enum FilamentCompatibilityType {
    Compatible,
    HighLowMixed,
    InvalidTemperatureRange,
}

/// Print.cpp:1753-1811 `FilamentCompatibilityType Print::check_multi_filaments_compatibility(..)` of the filaments `ids`.
fn check_multi_filaments_compatibility(config: &DynamicPrintConfig, ids: &[u32]) -> FilamentCompatibilityType {
    if ids.len() < 2 {
        return FilamentCompatibilityType::Compatible;
    }
    // (temperature, lowest, highest)
    let mut resolved: Vec<(i32, i32, i32)> = Vec::with_capacity(ids.len());
    for &id in ids {
        let id = id as usize;
        let mut range_low = config.int_at("nozzle_temperature_range_low", id);
        let mut range_high = config.int_at("nozzle_temperature_range_high", id);
        if range_low == 0 || range_high == 0 {
            let (default_low, default_high, _) = get_temperature_range(config.string_at("filament_type", id));
            if range_low == 0 {
                range_low = default_low;
            }
            if range_high == 0 {
                range_high = default_high;
            }
        }
        if range_low >= range_high {
            return FilamentCompatibilityType::InvalidTemperatureRange;
        }
        resolved.push((config.int_at("nozzle_temperature", id), range_low, range_high));
    }
    for (i, a) in resolved.iter().enumerate() {
        for b in &resolved[i + 1..] {
            // Range-only rule: any pair outside mutual recommended ranges is incompatible.
            if !((b.1..=b.2).contains(&a.0) && (a.1..=a.2).contains(&b.0)) {
                return FilamentCompatibilityType::HighLowMixed;
            }
        }
    }
    FilamentCompatibilityType::Compatible
}

/// Print.cpp:1849-1955 `StringObjectException Print::check_multi_filament_valid(const Print& print)`: whether several filaments
/// can be printed together.
fn check_multi_filament_valid(print: &Print) -> StringObjectException {
    let config = print.config();
    let filaments: Vec<Vec<u32>> = if config.int("print_sequence") == PrintSequence::ByObject as i32 {
        let num_extruders = config.floats("filament_diameter").len() as i32;
        let of_object = |object: &PrintObject| {
            let mut ids = object_extruders_of(object, print);
            if object.has_support_material() {
                // extruder used by supports
                let supports = ["support_filament", "support_interface_filament"].map(|key| object.config().int(key));
                ids.extend(supports.into_iter().filter(|id| (1..=num_extruders).contains(id)).map(|id| id as u32 - 1));
            }
            sort_remove_duplicates(&mut ids);
            ids
        };
        print.objects().iter().map(of_object).collect()
    } else {
        vec![print_extruders(print, false)]
    };
    for ids in filaments {
        match check_multi_filaments_compatibility(config, &ids) {
            FilamentCompatibilityType::Compatible => {}
            FilamentCompatibilityType::InvalidTemperatureRange => {
                return error_text("Invalid recommended nozzle temperature range. The lower bound must be lower than the upper bound.");
            }
            FilamentCompatibilityType::HighLowMixed => {
                let incompatible = "Selected nozzle temperatures are incompatible. Each filament's nozzle temperature must fall within the recommended \
                                    nozzle temperature range of the other filaments. Otherwise, nozzle clogging or printer damage may occur.";
                if !super::need_check_multi_filaments_compatibility() {
                    return StringObjectException { is_warning: true, ..error_text(incompatible) };
                }
                return error_text(&format!(
                    "{incompatible} If you still want to print, you can enable the option in Preferences / Control / Slicing / Remove mixed \
                     temperature restriction."
                ));
            }
        }
    }
    StringObjectException::default()
}

/// `PrintObject::update_layer_height_profile(*object.model_object(), object.slicing_parameters(), profile)` of every object, or the
/// adaptive layers of a pellet printer
fn layer_height_profiles(print: &Print) -> Vec<Vec<f64>> {
    let profile = |object: &PrintObject| {
        let mut profile = Vec::new();
        sliced_layer_height_profile(print, object, &mut profile);
        profile
    };
    print.objects().iter().map(profile).collect()
}

/// Print.cpp:1981-2052 `StringObjectException Print::validate_wipe_tower_layering() const`: the layering a prime tower needs, all
/// objects sharing their layers over the height they have in common.
pub fn validate_wipe_tower_layering(print: &Print) -> StringObjectException {
    let objects = print.objects();
    if objects.len() < 2 {
        return StringObjectException::default();
    }
    let has_custom_layering = objects.iter().any(|object| object.model_object(print).has_custom_layering() || has_pellet_adaptive_layers(print, object));
    let profiles = if has_custom_layering { layer_height_profiles(print) } else { Vec::new() };
    // `*(profile.end() - 2)`
    let top_of = |object: usize| profiles[object][profiles[object].len() - 2];

    let slicing_params0 = objects[0].slicing_parameters();
    let mut tallest_object_idx = 0;
    for (i, object) in objects.iter().enumerate().skip(1) {
        let slicing_params = object.slicing_parameters();
        if (slicing_params.first_print_layer_height - slicing_params0.first_print_layer_height).abs() > EPSILON
            || (slicing_params.layer_height - slicing_params0.layer_height).abs() > EPSILON
        {
            return error_of("A prime tower requires that all objects have the same layer height.", Some(object.id()), "initial_layer_print_height");
        }
        if slicing_params.raft_layers() != slicing_params0.raft_layers() {
            return error_of("A prime tower requires that all objects are printed over the same number of raft layers.", Some(object.id()), "raft_layers");
        }
        // BBS: support gap can be multiple of object layer height, remove _L()
        if !equal_layering(slicing_params, slicing_params0) {
            return error_of("A prime tower requires that all objects are sliced with the same layer height.", Some(object.id()), "");
        }
        if has_custom_layering && top_of(i) > top_of(tallest_object_idx) {
            tallest_object_idx = i;
        }
    }

    // Check that the layer height profiles are equal. This will happen when one object is
    // a copy of another, or when a layer height modifier is used the same way on both objects.
    // The latter case might create a floating point inaccuracy mismatch, so compare
    // element-wise using an epsilon check: layers closer than EPSILON will be merged later. Let's make
    // this check a bit more sensitive to make sure we never consider two different layers as one.
    const EPS: f64 = 0.5 * EPSILON;
    if has_custom_layering && profiles.iter().any(|profile| profile.iter().zip(&profiles[tallest_object_idx]).any(|(z, tallest_z)| (z - tallest_z).abs() > EPS)) {
        return error_text("The prime tower is only supported if all objects have the same variable layer height.");
    }
    StringObjectException::default()
}

/// The warnings `Print::validate()` hands out.
struct Warnings<'a>(Option<&'a mut Vec<StringObjectException>>);

impl Warnings<'_> {
    fn add_warning(&mut self, warning: StringObjectException) {
        if let Some(warnings) = self.0.as_deref_mut() {
            warnings.push(StringObjectException { is_warning: true, ..warning });
        }
    }

    fn warn(&mut self, msg: &str, opt_key: &str, object: Option<ObjectID>) {
        self.add_warning(error_of(msg, object, opt_key));
    }
}

/// Print.cpp:2087-3067 `StringObjectException Print::validate(std::vector<StringObjectException> *warnings, Polygons*
/// collison_polygons, std::vector<std::pair<Polygon, float>>* height_polygons) const`
fn validate_print(print: &Print, warnings: Option<&mut Vec<StringObjectException>>, collisions: &mut Collisions) -> Result<StringObjectException, String> {
    let with_warnings = warnings.is_some();
    let mut warnings = Warnings(warnings);
    let config = print.config();
    let objects = print.objects();
    let is_bbl = is_bbl_printer(config);

    if objects.is_empty() {
        return Ok(StringObjectException::default());
    }
    let extruders = print_extruders(print, false);
    if extruders.is_empty() {
        return Ok(error_text("No extrusions under current settings."));
    }
    let uses = |filament_id: u32| extruders.binary_search(&filament_id).is_ok();
    // filament_self_index maps a column to its filament once the filament arrays hold one column per variant
    let self_index = config.ints("filament_self_index");
    let filament_of_column = |column: usize, columns: usize| if self_index.len() == columns { (self_index[column] - 1) as u32 } else { column as u32 };

    // A flow ratio of 0 would extrude nothing, and a nil one would write NaN extrusion lengths.
    let flow_ratios = config.floats("filament_flow_ratio");
    for (column, &flow_ratio) in flow_ratios.iter().enumerate() {
        let filament_id = filament_of_column(column, flow_ratios.len());
        if flow_ratio > 0. || !uses(filament_id) {
            continue;
        }
        return Ok(error_of(&format!("The flow ratio of filament {} must be greater than 0.", filament_id.wrapping_add(1)), None, "filament_flow_ratio"));
    }

    let error = check_parallel_mode(print);
    if !error.string.is_empty() {
        return Ok(error);
    }

    if config.boolean("belt_printer") {
        if let Some(error) = validate_belt(print, &mut warnings) {
            return Ok(error);
        }
    } else {
        // "Leading edge only" describes where a part meets a moving belt, so it has no
        // meaning on a fixed bed.
        for object in objects.iter().filter(|object| object.config().int("brim_type") == BrimType::BtLeadingEdgeOnly.to_int()) {
            warnings.warn(
                "\"Leading edge only\" brim applies to belt printers. On this printer it is printed as an ordinary outer brim.",
                "brim_type",
                Some(object.model_object(print).id()),
            );
        }
    }

    // Orca: a gradient mixed filament only renders its gradient with "Mixed color sublayer" on;
    // without it ToolOrdering::resolve_mixed_filaments prints one whole component per layer and
    // the gradient is dropped silently.
    let is_set = |key: &str, filament: u32| config.booleans(key).get(filament as usize).is_some_and(|&value| value != 0);
    let is_mixed = |filament: u32| is_set("filament_is_mixed", filament);
    if !config.boolean("enable_mixed_color_sublayer") && extruders.iter().any(|&e| is_mixed(e) && is_set("filament_mixed_gradient", e)) {
        warnings.warn(
            "A gradient mixed filament is used, but 'Mixed color sublayer' is disabled. The gradient will not be printed.",
            "enable_mixed_color_sublayer",
            None,
        );
    }

    if config.floats("nozzle_diameter").len() < 2 && extruders.len() > 1 {
        let mut ret = check_multi_filament_valid(print);
        if !ret.string.is_empty() {
            ret.r#type = StringExceptionType::StringExceptFilamentsDifferentTemp;
            if !ret.is_warning {
                return Ok(ret);
            }
            warnings.add_warning(ret);
        }
    }

    let by_object = config.int("print_sequence") == PrintSequence::ByObject as i32;
    let wrapping_detection = config.boolean("enable_wrapping_detection");
    if by_object && (objects.len() > 1 || objects[0].instances().len() > 1) {
        if config.int("timelapse_type") == TL_SMOOTH {
            return Ok(error_text("Smooth mode of timelapse is not supported when \"by object\" sequence is enabled."));
        }
        if wrapping_detection {
            return Ok(error_of("Clumping detection is not supported when \"by object\" sequence is enabled.", None, "enable_wrapping_detection"));
        }
        // BBS: refine seq-print validation logic
        let ret = sequential_print_clearance_valid(print, collisions)?;
        if !ret.string.is_empty() {
            return Ok(StringObjectException { r#type: StringExceptionType::StringExceptObjectCollisionInSeqPrint, ..ret });
        }
    } else {
        // BBS
        let in_layer_print = |ret: StringObjectException| StringObjectException { r#type: StringExceptionType::StringExceptObjectCollisionInLayerPrint, ..ret };
        let mut layer_warning = StringObjectException::default();
        let ret = layered_print_cleareance_valid(print, &mut layer_warning);
        if !ret.string.is_empty() {
            return Ok(in_layer_print(ret));
        }
        if !layer_warning.string.is_empty() {
            warnings.add_warning(layer_warning);
        }
        // Orca: a compacted prime tower drags the nozzle back down to the plate on every toolchange, so
        // tall objects collide with it much like they do in sequential printing.
        let ret = compacted_wipe_tower_clearance_valid(print, collisions);
        if !ret.string.is_empty() {
            return Ok(in_layer_print(ret));
        }
    }

    if config.boolean("belt_printer") && config.boolean("enable_belt_purge_tower") {
        if let Some(error) = validate_belt_purge_tower(print, by_object, extruders.len(), &mut warnings) {
            return Ok(error);
        }
    }

    if config.boolean("enable_prime_tower") {
        if objects.iter().any(|object| object.config().boolean("precise_z_height")) {
            warnings.warn("Enabling both precise Z height and the prime tower may cause slicing errors.", "precise_z_height", None);
        }
    } else if wrapping_detection {
        warnings.warn("A prime tower is required for clumping detection; otherwise, there may be flaws on the model.", "enable_prime_tower", None);
    }

    if config.boolean("spiral_mode") {
        let total_copies_count: usize = objects.iter().map(|object| object.instances().len()).sum();
        // #4043
        if total_copies_count > 1 && !by_object {
            return Ok(error_of("Please select \"By object\" print sequence to print multiple objects in spiral vase mode.", None, "spiral_mode"));
        }
        // A mixed (virtual) filament always resolves to multiple physical components, which
        // spiral vase cannot print.
        for object in objects {
            let mut used_filament_ids = Vec::new();
            if !append_painted_everywhere_extruders(object.config(), object.model_object(print), &mut used_filament_ids) {
                used_filament_ids = object_extruders_of(object, print);
            }
            sort_remove_duplicates(&mut used_filament_ids);
            if used_filament_ids.len() > 1 || used_filament_ids.iter().any(|&filament| is_mixed(filament)) {
                return Ok(error_of("Spiral (vase) mode does not work when an object contains more than one material.", None, "spiral_mode"));
            }
        }
    }

    // Cache of layer height profiles for checking:
    // 1) Whether layer height is constant for Organic supports.
    // 2) Whether build volume Z is not violated.
    let layer_height_profiles = layer_height_profiles(print);
    let shrinkage_compensation = update_shrinkage_compensation(print);
    if let Some(error) = validate_heights(print, &layer_height_profiles, shrinkage_compensation.map_or(1., |compensation| compensation.z)) {
        return Ok(error);
    }

    // Custom layering is not allowed for tree supports as of now.
    for (object, profile) in objects.iter().zip(&layer_height_profiles) {
        if object.has_support_material()
            && prints_organic_supports(object.config())
            && (object.model_object(print).has_custom_layering() || has_pellet_adaptive_layers(print, object))
            && !profile.is_empty()
            && !check_object_layers_fixed(object.slicing_parameters(), profile)
        {
            return Ok(error_text("Variable layer height is not supported with Organic supports."));
        }
    }

    if has_wipe_tower(config) || prints_belt_purge_tower(print) {
        if let Some(error) = validate_wipe_tower(print, &extruders, is_mixed, &mut warnings) {
            return Ok(error);
        }
    }

    if let Some(error) = validate_line_widths(print, &extruders, is_bbl, &mut warnings)? {
        return Ok(error);
    }
    if let Some(error) = validate_g92e0(config, is_bbl) {
        return Ok(error);
    }

    // ORCA: a bed temperature of 0 marks the plate type as unsupported, but other printers also use it for an unheated bed
    if is_bbl || config.boolean("support_multi_bed_types") {
        let curr_bed_type = config.int("curr_bed_type");
        let bed_temp_key = get_bed_temp_key(curr_bed_type);
        let bed_type_name = s_keys_map_BedType.iter().find(|(_, value)| **value == curr_bed_type).map_or("", |(name, _)| name.as_str());
        let plate = plate_index(print) + 1;
        for &extruder_id in extruders.iter().filter(|&&extruder_id| config.int_at(bed_temp_key, extruder_id as usize) == 0) {
            let except = StringObjectException {
                string: format!("Plate {plate}: {bed_type_name} does not support filament {}\n", extruder_id + 1),
                r#type: StringExceptionType::StringExceptFilamentNotMatchBedType,
                params: vec![plate.to_string(), bed_type_name.to_string(), (extruder_id + 1).to_string()],
                ..Default::default()
            };
            if is_bbl {
                return Ok(except);
            }
            warnings.add_warning(except);
        }
    }

    // check if print speed/accel/jerk is higher than the maximum speed of the printer
    if with_warnings {
        let mut motion_warning = StringObjectException::default();
        // An error is an exception the C++ catches and logs.
        if check_motion_ability(print, &mut motion_warning).is_ok() {
            let region_config = &print.m_default_region_config;
            // check wall sequence and precise outer wall
            if region_config.boolean("precise_outer_wall") && region_config.int("wall_sequence") != WallSequence::InnerOuter as i32 {
                warnings.warn("The precise wall option will be ignored for outer-inner or inner-outer-inner wall sequences.", "precise_outer_wall", None);
            }

            // check adaptive pressure advance model of every extruder variant column of the used filaments
            let pa_columns = config.strings("adaptive_pressure_advance_model").len().max(extruders[extruders.len() - 1] as usize + 1);
            for column in (0..pa_columns).filter(|&column| uses(filament_of_column(column, pa_columns))) {
                if !(config.bool_at("adaptive_pressure_advance", column) && config.bool_at("enable_pressure_advance", column)) {
                    continue;
                }
                let pa_model = config.string_at("adaptive_pressure_advance_model", column);
                let sentence = if !adaptive_pa_model_has_measurements(pa_model) {
                    "Adaptive pressure advance is enabled for one or more extruders, but no measurements have been entered in their Adaptive Pressure Advance model."
                } else if !validate_adaptive_pa_model(pa_model).is_empty() {
                    "The Adaptive Pressure Advance model for one or more extruders may contain invalid values."
                } else {
                    continue;
                };
                warnings.warn(sentence, "adaptive_pressure_advance_model", None);
                break;
            }
        }
        if !motion_warning.string.is_empty() {
            warnings.add_warning(motion_warning);
        }
    }
    if shrinkage_compensation.is_none() {
        warnings.warn("Filament shrinkage will not be used because filament shrinkage for the used filaments does not match.", "", None);
    }
    Ok(StringObjectException::default())
}

/// `Print::has_belt_purge_tower()` of an applied print.
fn prints_belt_purge_tower(print: &Print) -> bool {
    has_belt_purge_tower(print.config(), print.objects().iter().map(|object| object.config()))
}

/// Print.cpp:2259-2316: features a belt printer cannot print, and brims that do not come out as they were set.
fn validate_belt(print: &Print, warnings: &mut Warnings<'_>) -> Option<StringObjectException> {
    let config = print.config();
    let objects = print.objects();
    if objects.iter().any(|object| object.config().int("raft_layers") > 0) {
        return Some(error_text("Raft is not compatible with belt printer mode."));
    }
    if config.int("draft_shield") != DraftShield::DsDisabled as i32 {
        return Some(error_text("Draft shield is not compatible with belt printer mode."));
    }

    // Belt brim spans many layers and owns the layers below the object, which spiral vase cannot share.
    let prints_belt_brim = objects.iter().any(|object| has_belt_brim(config, object.config()));
    if prints_belt_brim && config.boolean("spiral_mode") {
        return Some(error_text("Brim is not compatible with spiral vase mode on a belt printer. Disable one of them."));
    }

    for object in objects {
        let object_config = object.config();
        let brim_type = object_config.int("brim_type");
        let is_type = |types: &[BrimType]| types.iter().any(|kind| kind.to_int() == brim_type);
        let is_wide = |key: &str| object_config.float(key) > 0.;
        // Mirrors has_belt_brim(): an inner-only brim needs a positive brim_width.
        let wants_brim = !is_type(&[BrimType::BtNoBrim])
            && (is_wide("brim_width") || (!is_type(&[BrimType::BtInnerOnly]) && (is_wide("leading_brim_length") || is_wide("extra_brim_width"))));
        if !wants_brim {
            continue;
        }
        let model_object = Some(object.model_object(print).id());

        if !has_tilted_belt(config) {
            if config.float("belt_slice_rotation_angle").abs() > BELT_BRIM_MAX_TILT_DEG {
                warnings.warn("The belt is too steep for a brim, so no brim will be generated.", "brim_width", model_object);
            } else {
                warnings.warn(
                    "A brim is only generated when the belt is tilted. Set a belt tilt angle, or remove the brim setting.",
                    "brim_type",
                    model_object,
                );
            }
        }
        if is_type(&[BrimType::BtAutoBrim, BrimType::BtEar, BrimType::BtPainted]) {
            warnings.warn(
                "Belt printers support outer and inner brim only. Auto, Mouse ear and Painted brim are printed as Outer brim only, using Brim width.",
                "brim_type",
                model_object,
            );
        }
        if is_wide("leading_brim_length") && is_wide("brim_object_gap") {
            warnings.warn(
                "Brim-object gap separates the leading brim from the object's leading edge, which is the edge it is meant to anchor. Set the \
                 gap to 0 when using leading brim length.",
                "brim_object_gap",
                model_object,
            );
        }
    }
    if prints_belt_brim && objects.len() > 1 {
        warnings.warn(
            "Leading brim length extends ahead of each object along the belt, and Arrange does not reserve that space. Leave room between objects.",
            "leading_brim_length",
            None,
        );
    }
    None
}

/// Print.cpp:2393-2426: the purge tower of a belt printer is an object of the project, and there is one of it.
fn validate_belt_purge_tower(print: &Print, by_object: bool, num_extruders: usize, warnings: &mut Warnings<'_>) -> Option<StringObjectException> {
    if by_object {
        if num_extruders > 1 {
            warnings.warn(
                "The belt purge tower is not generated in \"By object\" print sequence; filament changes will not be purged.",
                "enable_belt_purge_tower",
                None,
            );
        }
    } else if !print.config().boolean("spiral_mode") && object_extruders(print).len() > 1 && !prints_belt_purge_tower(print) {
        // The purge tower is a model object the GUI creates and sizes; libslic3r only purges into one that exists.
        warnings.warn(
            "The belt purge tower is enabled but the project has no purge tower object; filament changes will not be purged. Open the project \
             in the application to generate the tower.",
            "enable_belt_purge_tower",
            None,
        );
    }
    let prism_count = print.objects().iter().filter(|object| object.config().boolean("belt_purge_tower_object")).count();
    (prism_count > 1).then(|| {
        error_text(
            "The project contains multiple managed belt purge towers. Reload the plate or toggle the belt purge tower off and on to regenerate it.",
        )
    })
}

/// Print.cpp:2483-2550: the print does not exceed the max print height.
fn validate_heights(print: &Print, layer_height_profiles: &[Vec<f64>], shrinkage_compensation_z: f64) -> Option<StringObjectException> {
    let limit = print.config().float("printable_height") + EPSILON;
    // The layers of a belt printer follow the belt, so its height is the one of the model before the shear.
    let belt_printer = print.config().boolean("belt_printer");
    for (object, profile) in print.objects().iter().zip(layer_height_profiles) {
        if belt_printer {
            let model_object = object.model_object(print);
            let raw_z = libslic3r_snapmaker::model::max_z(model_object, crate::model::row_dot);
            // The belt height does not carry the Z shrinkage compensation yet.
            if raw_z <= 0. || raw_z * shrinkage_compensation_z <= limit {
                continue;
            }
            let name = &model_object.name;
            let sentence = if shrinkage_compensation_z != 1. && raw_z <= limit {
                format!("While the object {name} itself fits the build volume, it exceeds the maximum build volume height because of material shrinkage compensation.")
            } else {
                format!("The object {name} exceeds the maximum build volume height.")
            };
            return Some(error_of(&sentence, Some(model_object.id()), ""));
        }
        let slicing_params = object.slicing_parameters();
        //FIXME It is quite expensive to generate object layers just to get the print height!
        let layers = generate_object_layers(slicing_params, profile, object.config().boolean("precise_z_height"));
        let Some(&back) = layers.last() else { continue };
        // The object layers start above the raft. They already carry the Z shrinkage compensation.
        let raft_z = slicing_params.object_print_z_min;
        let max_z = raft_z + back;
        if max_z <= limit {
            continue;
        }
        let last_layer_below_max = layers.len() >= 2 && 0.5f64.mul_add(layers[layers.len() - 2] + back, raft_z) <= limit;
        let model_object = object.model_object(print);
        let name = &model_object.name;
        let sentence = if shrinkage_compensation_z != 1. && slicing_params.object_print_z_uncompensated_max <= limit {
            // The object exceeds the maximum build volume height because of shrinkage compensation.
            format!("While the object {name} itself fits the build volume, it exceeds the maximum build volume height because of material shrinkage compensation.")
        } else if last_layer_below_max {
            format!(
                "While the object {name} itself fits the build volume, its last layer exceeds the maximum build volume height. You might want to reduce \
                 the size of your model or change current print settings and retry."
            )
        } else {
            format!("The object {name} exceeds the maximum build volume height.")
        };
        return Some(error_of(&sentence, Some(model_object.id()), ""));
    }
    None
}

/// Whether the supports of an object with these settings are organic trees, which is the default of the trees.
fn prints_organic_supports(object_config: &DynamicPrintConfig) -> bool {
    let support_style = object_config.int("support_style");
    is_tree(object_config.int("support_type"))
        && (support_style == SupportMaterialStyle::SmsTreeOrganic as i32 || support_style == SupportMaterialStyle::SmsDefault as i32)
}

/// Print.cpp:2564-2643: what a print with a prime tower, or with the purge tower of a belt printer, has to keep.
fn validate_wipe_tower(print: &Print, extruders: &[u32], is_mixed: impl Fn(u32) -> bool, warnings: &mut Warnings<'_>) -> Option<StringObjectException> {
    let config = print.config();
    let classic_tower = has_wipe_tower(config);
    // Orca: wipe_tower_filament (issue #10971) is inserted into the tool order after
    // resolve_mixed_filaments has expanded every mixed (virtual) slot, so a mixed slot here
    // would reach the G-code as a tool change to a slot no nozzle carries.
    let wipe_tower_filament = config.int("wipe_tower_filament");
    if classic_tower && wipe_tower_filament > 0 && is_mixed(wipe_tower_filament as u32 - 1) {
        return Some(error_of("The wipe tower filament cannot be a mixed filament.", None, "wipe_tower_filament"));
    }

    // Make sure all extruders use same diameter filament and have the same nozzle diameter
    // EPSILON comparison is used for nozzles and 10 % tolerance is used for filaments
    let diameters = |extruder: u32| (config.float_at("nozzle_diameter", extruder as usize), config.float_at("filament_diameter", extruder as usize));
    let (first_nozzle_diam, first_filament_diam) = diameters(extruders[0]);
    let differs = |(nozzle_diam, filament_diam): (f64, f64)| {
        nozzle_diam - EPSILON > first_nozzle_diam
            || nozzle_diam + EPSILON < first_nozzle_diam
            || ((filament_diam - first_filament_diam) / first_filament_diam).abs() > 0.1
    };
    if extruders.iter().any(|&extruder_idx| differs(diameters(extruder_idx))) {
        warnings.warn(
            "Different nozzle diameters and different filament diameters may not work well when the prime tower is enabled. It's very \
             experimental, so please proceed with caution.",
            "nozzle_diameter",
            None,
        );
    }

    // Purging into the belt purge prism uses normal object extrusions, so the next two do not apply to it.
    if classic_tower && !config.boolean("use_relative_e_distances") {
        return Some(error_text("The Wipe Tower is currently only supported with the relative extruder addressing (use_relative_e_distances=1)."));
    }
    if classic_tower && config.boolean("ooze_prevention") && config.boolean("single_extruder_multi_material") {
        return Some(error_text("Ooze prevention is only supported with the wipe tower when 'single_extruder_multi_material' is off."));
    }

    // Orca: the objects only have to share their layers when the tower is printed. When that depends on
    // the support slicing generates, _make_wipe_tower() checks it once the tool changes are known.
    if print.objects().len() > 1 && (prints_belt_purge_tower(print) || wipe_tower_certain_before_slicing(print)) {
        let error = validate_wipe_tower_layering(print);
        return (!error.string.is_empty()).then_some(error);
    }
    None
}

/// Print.cpp:2645-2829: the supports, the layer heights and the line widths of every object against the nozzles.
fn validate_line_widths(print: &Print, extruders: &[u32], is_bbl: bool, warnings: &mut Warnings<'_>) -> Result<Option<StringObjectException>, String> {
    let config = print.config();

    // Find the smallest used nozzle diameter and the number of unique nozzle diameters.
    let nozzle_diameters = || extruders.iter().map(|&extruder_id| config.float_at("nozzle_diameter", extruder_id as usize));
    let min_nozzle_diameter = nozzle_diameters().fold(f64::MAX, f64::min);
    let max_nozzle_diameter = nozzle_diameters().fold(0., f64::max);

    let validate_extrusion_width = |config: &DynamicPrintConfig, opt_key: &str, layer_height: f64| -> Option<&'static str> {
        let width = config.float_or_percent(opt_key);
        let extrusion_width_min = width.get_abs_value(min_nozzle_diameter);
        let extrusion_width_max = width.get_abs_value(max_nozzle_diameter);
        if extrusion_width_min == 0. {
            // Default "auto-generated" extrusion width is always valid.
            None
        } else if extrusion_width_min <= layer_height {
            Some("Line width too small")
        } else if extrusion_width_max > max_nozzle_diameter * MAX_LINE_WIDTH_MULTIPLIER {
            Some("Line width too large")
        } else {
            None
        }
    };
    let width_of = |flow: libslic3r::flow::FlowResult<libslic3r::flow::Flow>| flow.map(|flow| flow.width() as f32).map_err(|e| format!("{e:?}"));
    for object in print.objects() {
        let object_config = object.config();
        let error = |string: &str, opt_key: &str| Ok(Some(error_of(string, Some(object.id()), opt_key)));
        if object.has_support_material() {
            const NO_LIGHTNING: &str = "The Lightning base pattern is not supported by this support type; Rectilinear will be used instead.";
            let base_pattern = object_config.int("support_base_pattern");
            let is_pattern = |pattern: SupportMaterialPattern| base_pattern == pattern as i32;
            // Prusa: Fixing crashes with invalid tip diameter or branch diameter
            // https://github.com/prusa3d/PrusaSlicer/commit/96b3ae85013ac363cd1c3e98ec6b7938aeacf46d
            if prints_organic_supports(object_config) {
                // Orca: check the support wall count and the base pattern
                if object_config.int("tree_support_wall_count") > 1 && !is_pattern(SupportMaterialPattern::SmpNone) && !is_pattern(SupportMaterialPattern::SmpDefault) {
                    warnings.warn("For Organic supports, two walls are supported only with the Hollow/Default base pattern.", "support_base_pattern", None);
                }
                // Orca: check if the Lightning base pattern selected
                if is_pattern(SupportMaterialPattern::SmpLightning) {
                    warnings.warn(NO_LIGHTNING, "support_base_pattern", None);
                }

                let extrusion_width = width_of(support_material_flow(object, print, 0.))?.min(width_of(support_material_interface_flow(object, print, 0.))?);
                let tip_diameter = object_config.float("tree_support_tip_diameter");
                let branch_diameter = object_config.float("tree_support_branch_diameter_organic");
                if tip_diameter < extrusion_width as f64 - EPSILON {
                    return error("Organic support tree tip diameter must not be smaller than support material extrusion width.", "tree_support_tip_diameter");
                }
                if branch_diameter < 2f64.mul_add(extrusion_width as f64, -EPSILON) {
                    return error(
                        "Organic support branch diameter must not be smaller than 2x support material extrusion width.",
                        "tree_support_branch_diameter_organic",
                    );
                }
                if branch_diameter < tip_diameter {
                    return error("Organic support branch diameter must not be smaller than support tree tip diameter.", "tree_support_branch_diameter_organic");
                }
            } else if is_tree(object_config.int("support_type")) {
            } else if is_pattern(SupportMaterialPattern::SmpLightning) {
                // Orca: check if the Lightning base pattern selected
                warnings.warn(NO_LIGHTNING, "support_base_pattern", None);
            } else if is_pattern(SupportMaterialPattern::SmpNone) {
                // Orca: check if the Hollow base pattern selected
                warnings.warn("The Hollow base pattern is not supported by this support type; Rectilinear will be used instead.", "support_base_pattern", None);
            }
        }

        // Do we have custom support data that would not be used?
        // Notify the user in that case.
        if !object.has_support() {
            let has_enforcers = object
                .model_object(print)
                .volumes
                .iter()
                .any(|mv| mv.is_support_enforcer() || (mv.is_model_part() && mv.supported_facets.has_facets(EnforcerBlockerType::ENFORCER)));
            if has_enforcers {
                warnings.warn("Support enforcers are used but support is not enabled. Please enable support.", "", Some(object.id()));
            }
        }

        let first_layer_min_nozzle_diameter = if object.has_raft() {
            // if we have raft layers, only support material extruder is used on first layer
            let filament = if object_config.int("raft_layers") == 1 { "support_interface_filament" } else { "support_filament" };
            match object_config.int(filament) {
                0 => min_nozzle_diameter,
                first_layer_extruder => config.float_at("nozzle_diameter", (first_layer_extruder - 1) as usize),
            }
        } else {
            // if we don't have raft layers, any nozzle diameter is potentially used in first layer
            min_nozzle_diameter
        };
        if config.float("initial_layer_print_height") > first_layer_min_nozzle_diameter {
            return error("Layer height cannot exceed nozzle diameter.", "initial_layer_print_height");
        }

        // validate layer_height
        let layer_height = object_config.float("layer_height");
        if layer_height > min_nozzle_diameter {
            return error("Layer height cannot exceed nozzle diameter.", "layer_height");
        }

        // Validate extrusion widths.
        let mut object_keys = vec!["line_width"];
        if object.has_support() || object.has_raft() {
            object_keys.push("support_line_width");
        }
        for opt_key in object_keys {
            if let Some(err_msg) = validate_extrusion_width(object_config, opt_key, layer_height) {
                return error(err_msg, opt_key);
            }
        }
        let regions = object.all_regions();
        for opt_key in ["inner_wall_line_width", "outer_wall_line_width", "sparse_infill_line_width", "internal_solid_infill_line_width", "top_surface_line_width"] {
            for region in &regions {
                if let Some(err_msg) = validate_extrusion_width(region.borrow().config(), opt_key, layer_height) {
                    return error(err_msg, opt_key);
                }
            }
        }
        // Only the Locked Zag sparse infill prints skin and skeleton lines.
        for region in regions.iter().filter(|region| region.borrow().config().int("sparse_infill_pattern") == InfillPattern::IpLockedZag as i32) {
            for opt_key in ["skin_infill_line_width", "skeleton_infill_line_width"] {
                if let Some(err_msg) = validate_extrusion_width(region.borrow().config(), opt_key, layer_height) {
                    return error(err_msg, opt_key);
                }
            }
        }

        let allow_thin_bridge_width = object_config.boolean("thick_bridges") && object_config.boolean("thick_internal_bridges");
        for region in &regions {
            let region = region.borrow();
            let bridge_width_opt = region.config().float_or_percent("bridge_line_width");
            for bridge_role in [FlowRole::Perimeter, FlowRole::Infill, FlowRole::SolidInfill, FlowRole::TopSolidInfill] {
                let nozzle_diameter = nozzle_diameter_for_filament(config, print_region::extruder(region.config(), bridge_role)? as i32, is_bbl);
                let bridge_width = bridge_width_opt.get_abs_value(nozzle_diameter);
                if bridge_width <= 0. {
                    continue;
                }
                if bridge_width > nozzle_diameter {
                    return error("Bridge line width must not exceed nozzle diameter", "bridge_line_width");
                }
                // A bridge as wide as the layer is tall is a round strand, the same as a thick bridge.
                if !allow_thin_bridge_width && bridge_width < layer_height {
                    return error("Line width too small", "bridge_line_width");
                }
            }
        }
    }
    Ok(None)
}

/// Print.cpp:2831-2895. Orca: G92 E0 is not supported when using absolute extruder addressing. This check is modified from
/// PrusaSlicer, the original author is Vojtech Bubnik. G-code is case sensitive: only the upper case letters reset the extruder.
fn validate_g92e0(config: &DynamicPrintConfig, is_bbl: bool) -> Option<StringObjectException> {
    let [before, layer] = ["before_layer_change_gcode", "layer_change_gcode"].map(|key| (key, config.string(key)));
    let found = |upper_case_only: bool| [before, layer].map(|(key, gcode)| (key, has_g92e0(gcode, upper_case_only)));
    let any = found(false);
    if !config.boolean("use_relative_e_distances") {
        // Absolute mode: any occurrence of "G92 E0" is incompatible.
        let (key, _) = any.into_iter().find(|(_, any)| *any)?;
        return Some(error_of(&format!("\"G92 E0\" was found in {key}, which is incompatible with absolute extruder addressing."), None, key));
    }

    // Relative mode: "G92 E0" is required to reset extruder position.
    let exact = found(true);
    // Wrong case found?
    if let Some(((key, _), _)) = any.into_iter().zip(exact).find(|((_, any), (_, exact))| *any && !*exact) {
        let sentence = format!("\"G92 E0\" was found in {key}, but the G or E are not uppercase. Please change them to the exact uppercase \"G92 E0\".");
        return Some(error_of(&sentence, None, key));
    }
    // Only Marlin flavours need the reset; BBL printers do not.
    let flavor = config.int("gcode_flavor");
    let is_marlin = flavor == GCodeFlavor::GcfMarlinLegacy as i32 || flavor == GCodeFlavor::GcfMarlinFirmware as i32;
    (is_marlin && !is_bbl && exact.iter().all(|(_, exact)| !exact)).then(|| {
        error_of(
            "Relative extruder addressing requires resetting the extruder position at each layer to prevent loss of floating point accuracy. Add \
             \"G92 E0\" to layer_gcode.",
            None,
            "before_layer_change_gcode",
        )
    })
}

/// Print.cpp:2937-3029, `check_extruder(0)`: whether the jerk, the junction deviation or an acceleration is higher than the
/// printer's.
fn check_motion_ability(print: &Print, motion_warning: &mut StringObjectException) -> Result<(), String> {
    let config = print.config();
    let object_config = &print.m_default_object_config;
    let front = |key: &str| object_config.float_at(key, 0);
    let check_motion_ability_object_setting = |keys_to_check: &[&'static str], limit: f64| -> Result<Option<&'static str>, String> {
        for &key in keys_to_check {
            if object_config.get_abs_value_at(key, 0).map_err(|e| e.to_string())? > limit {
                return Ok(Some(key));
            }
        }
        Ok(None)
    };
    let mut warn = |string: &str, opt_key: &str| {
        motion_warning.string = string.to_string();
        motion_warning.opt_key = opt_key.to_string();
    };
    let mut warning_key: Option<&str> = None;
    let flavor = config.int("gcode_flavor");
    let is_marlin_firmware = flavor == GCodeFlavor::GcfMarlinFirmware as i32;
    let max_junction_deviation = config.floats("machine_max_junction_deviation")[0];

    // check jerk
    if !(is_marlin_firmware && max_junction_deviation > 0.) {
        if front("default_jerk") == 1. || front("outer_wall_jerk") == 1. || front("inner_wall_jerk") == 1. {
            let key = ["outer_wall_jerk", "inner_wall_jerk"].into_iter().find(|key| front(key) == 1.).unwrap_or("default_jerk");
            warn("Setting the jerk speed too low could lead to artifacts on curved surfaces", key);
            warning_key = Some(key);
        }
        if warning_key.is_none() && front("default_jerk") > 0. {
            let jerk_to_check =
                ["default_jerk", "outer_wall_jerk", "inner_wall_jerk", "infill_jerk", "top_surface_jerk", "initial_layer_jerk", "travel_jerk"];
            let max_jerk = config.floats("machine_max_jerk_x")[0].min(config.floats("machine_max_jerk_y")[0]);
            warning_key = check_motion_ability_object_setting(&jerk_to_check, max_jerk)?;
            if let Some(key) = warning_key {
                warn(
                    "The jerk setting exceeds the printer's maximum jerk (machine_max_jerk_x/machine_max_jerk_y).\nOrca will automatically cap the \
                     jerk speed to ensure it doesn't surpass the printer's capabilities.\nYou can adjust the maximum jerk setting in your printer's \
                     configuration to get higher speeds.",
                    key,
                );
            }
        }
    }

    // Check junction deviation
    // Orca: Only marlin FW supports max junction deviation. Dont display warning if firmware is not supporting it.
    if warning_key.is_none() && front("default_junction_deviation") > max_junction_deviation && is_marlin_firmware {
        warn(
            "Junction deviation setting exceeds the printer's maximum value (machine_max_junction_deviation).\nOrca will automatically cap the \
             junction deviation to ensure it doesn't surpass the printer's capabilities.\nYou can adjust the machine_max_junction_deviation value \
             in your printer's configuration to get higher limits.",
            "default_junction_deviation",
        );
    }

    // check acceleration
    let max_accel = config.floats("machine_max_acceleration_extruding")[0];
    if warning_key.is_none() && front("default_acceleration") > 0. && max_accel > 0. {
        let support_travel_acc = is_marlin_firmware || flavor == GCodeFlavor::GcfRepetier as i32 || flavor == GCodeFlavor::GcfRepRapFirmware as i32;
        let accel_to_check = [
            "default_acceleration",
            "inner_wall_acceleration",
            "outer_wall_acceleration",
            "bridge_acceleration",
            "initial_layer_acceleration",
            "sparse_infill_acceleration",
            "internal_solid_infill_acceleration",
            "top_surface_acceleration",
            "travel_acceleration",
        ];
        let checked = if support_travel_acc { accel_to_check.len() - 1 } else { accel_to_check.len() };
        if let Some(key) = check_motion_ability_object_setting(&accel_to_check[..checked], max_accel)? {
            warn(
                "The acceleration setting exceeds the printer's maximum acceleration (machine_max_acceleration_extruding).\nOrca will automatically \
                 cap the acceleration speed to ensure it doesn't surpass the printer's capabilities.\nYou can adjust the \
                 machine_max_acceleration_extruding value in your printer's configuration to get higher speeds.",
                key,
            );
        }
        let max_travel = if support_travel_acc { config.floats("machine_max_acceleration_travel")[0] } else { 0. };
        if max_travel > 0. {
            if let Some(key) = check_motion_ability_object_setting(&["travel_acceleration"], max_travel)? {
                warn(
                    "The travel acceleration setting exceeds the printer's maximum travel acceleration (machine_max_acceleration_travel).\nOrca will \
                     automatically cap the travel acceleration speed to ensure it doesn't surpass the printer's capabilities.\nYou can adjust the \
                     machine_max_acceleration_travel value in your printer's configuration to get higher speeds.",
                    key,
                );
            }
        }
    }
    Ok(())
}
