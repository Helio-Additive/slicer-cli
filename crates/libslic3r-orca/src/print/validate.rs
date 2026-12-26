//! The clearance checks of `Print::validate()` (Print.cpp:883-1210).
//!
//! `Print::validate()` itself is not ported yet, nor is what it says of an object in an exclusion area
//! (`colliding_bed_exclusion`, Print.cpp:170-222): `ModelInstance::intersects_bed_exclude_region` (Model.cpp:3761-3844) is
//! missing. The hulls below do not depend on it.

use super::applied;
use crate::clipper_utils::intersection;
use libslic3r::clipper::{libcxx_sort, JoinType};
use libslic3r::clipper_utils::cpp::Offset;
use libslic3r::geometry::geometry::{assemble_transform, Vec3d};
use libslic3r::geometry::{BoundingBox, Polygon};
use libslic3r::model::Model;
use libslic3r::print::faithful::Print;
use libslic3r::print_base::StringObjectException;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::support::tree_support_3d::assemble_faithful_print;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::libslic3r::scale_;
use libslic3r_snapmaker::print::applied::{object_skirt_offset, sequential_object_distance};
use libslic3r_snapmaker::print::validate::{inflated, Collisions};
use libslic3r_snapmaker::print::with_convex_hulls;

/// The collisions that `Print::validate()` hands back for a print by object of `model`.
pub fn by_object_collisions(model: &Model, full_config: &DynamicPrintConfig) -> Collisions {
    let mut collisions = Collisions::default();
    let print = assemble_faithful_print(&with_convex_hulls(model.clone()), full_config);
    if !print.m_objects.is_empty() && !applied::extruders(&print, false).is_empty() {
        // An error leaves no hulls; validate() itself reports it.
        let _ = sequential_print_clearance_valid(&print, &mut collisions);
    }
    collisions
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
