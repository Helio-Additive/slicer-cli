//! `Print::validate()` (Print.cpp:1606-2184) and the clearance checks it calls. The front end calls it after
//! `Print::apply()` and before `Print::process()`.
//!
//! `Print::check_multi_filament_valid()` with the functions it needs is not here: only the desktop's screens and the
//! official command line call it.

use super::applied::{
    self, enable_timelapse_print, estimated_wipe_tower_depth, has_same_shrinkage_compensations, has_wipe_tower, object_skirt_offset,
    sequential_object_distance, shrinkage_compensation,
};
use super::{is_tree, model_with_convex_hulls, with_convex_hulls};
use crate::clipper_utils::intersection;
use crate::config_access::ConfigAccess;
use crate::flow::{support_material_flow, support_material_interface_flow};
use crate::g_code::do_export::get_bed_temp_key;
use crate::layer::is_perimeter_compatible;
use crate::libslic3r::scale_;
use crate::print_config::enums::GCodeFlavor;
use crate::print_object::update_layer_height_profile;
use crate::slicing::generate_object_layers;
use libslic3r::clipper::{libcxx_sort, JoinType};
use libslic3r::clipper_utils::cpp::Offset;
use libslic3r::config::{ConfigOption, ConfigOptionFloatOrPercent};
use libslic3r::geometry::geometry::{assemble_transform, rotation_diff_z, Vec3d};
use libslic3r::geometry::{BoundingBox, Point, Polygon};
use libslic3r::libslic3r::EPSILON;
use libslic3r::model::{Model, ModelVolumeType};
use libslic3r::print::faithful::{Print, PrintObject};
use libslic3r::print_base::{StringExceptionType, StringObjectException};
use libslic3r::print_config::config_def::{print_config_def, DynamicPrintConfig};
use libslic3r::print_config::enums::{PrintSequence, SupportMaterialPattern, SupportMaterialStyle, WallSequence};
use libslic3r::slicing::{check_object_layers_fixed, equal_layering};
use libslic3r::support::tree_support_3d::assemble_faithful_print;
use libslic3r::triangle_selector::EnforcerBlockerType;

/// libslic3r.h:71
const MAX_LINE_WIDTH_MULTIPLIER: f64 = 5.;

/// Where a print by object would collide: the hulls of the objects that stand too close to another one, and those of the
/// objects that are too tall, with the height they may have.
#[derive(Default)]
pub struct Collisions {
    pub polygons: Vec<Polygon>,
    pub height_polygons: Vec<(Polygon, f32)>,
}

/// [`Print::validate`] of the print the program slices. `warning` is the exception the C++ is handed for what does not stop
/// the print; a later finding overwrites an earlier one.
pub fn validate(live: &libslic3r::print::Print, warning: &mut StringObjectException) -> StringObjectException {
    if live.objects().is_empty() {
        return StringObjectException::default();
    }
    let model = match model_with_convex_hulls(live) {
        Ok(model) => model,
        Err(error) => return error_text(&error),
    };
    let Some(settings) = live.raw_settings.as_ref() else { return error_text("the print has no settings") };
    validate_model(&model, &libslic3r::print::full_print_config_from_settings(settings), live.is_bbl_printer(), warning)
}

/// [`validate`] of `model`, whose parts have their convex hulls, with the full configuration.
pub fn validate_model(model: &Model, full_config: &DynamicPrintConfig, is_bbl_printer: bool, warning: &mut StringObjectException) -> StringObjectException {
    // FIDELITY-NOTE: an error here is an exception in the C++ (a support line too thin for a flow), which leaves
    // Print::validate() and ends the program with the same sentence.
    validate_print(&assemble_faithful_print(model, full_config), is_bbl_printer, warning).unwrap_or_else(|error| error_text(&error))
}

/// The collisions that `Print::validate()` hands back for a print by object of `model`.
pub fn by_object_collisions(model: &Model, full_config: &DynamicPrintConfig) -> Collisions {
    let mut collisions = Collisions::default();
    let print = assemble_faithful_print(&with_convex_hulls(model.clone()), full_config);
    if !print.m_objects.is_empty() && !applied::extruders(&print, false).is_empty() {
        // An error leaves no hulls; validate() itself reports it.
        let _ = validate_by_object(&print, &mut collisions);
    }
    collisions
}

fn error_text(string: &str) -> StringObjectException {
    StringObjectException { string: string.to_string(), ..Default::default() }
}

fn error_of(string: &str, object: Option<&PrintObject>, opt_key: &str) -> StringObjectException {
    StringObjectException { string: string.to_string(), object: object.map(|object| object.id()), opt_key: opt_key.to_string(), ..Default::default() }
}

/// BoundingBox.cpp:203-209: `bounding_box.inflated(delta)`.
pub fn inflated(bounding_box: &BoundingBox, delta: f64) -> BoundingBox {
    let v = Point::new(delta.round() as i64, delta.round() as i64);
    let mut out = *bounding_box;
    out.min = out.min - v;
    out.max = out.max + v;
    out
}

/// PrintBase.hpp `int get_plate_index() const`
fn plate_index(print: &Print) -> usize {
    usize::try_from(print.m_model.curr_plate_index).unwrap_or(0)
}

/// PrintConfig.cpp:9471-9484 `Polygons get_bed_excluded_area(const PrintConfig& cfg)`, moved to the plate.
fn bed_excluded_area(print: &Print) -> Vec<Polygon> {
    let mut exclude_poly = Polygon::default();
    for pt in print.config().points("bed_exclude_area") {
        exclude_poly.points.push(Point::new(scale_(pt.x).round() as i64, scale_(pt.y).round() as i64));
    }
    exclude_poly.make_counter_clockwise();
    let print_origin = print.get_plate_origin();
    exclude_poly.translate(Point::new(scale_(print_origin[0]).round() as i64, scale_(print_origin[1]).round() as i64));
    vec![exclude_poly]
}

/// Adds a sentence about the object to the exception, which names the object while it is the only one.
fn add_object_sentence(exception: &mut StringObjectException, sentence: String, object: libslic3r::object_id::ObjectID) {
    if exception.string.is_empty() {
        exception.string = sentence;
        exception.object = Some(object);
    } else {
        exception.string += "\n";
        exception.string += &sentence;
        exception.object = None;
    }
}

/// Print.cpp:1105-1430 `StringObjectException Print::sequential_print_clearance_valid(const Print &print, Polygons *polygons,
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
    let exclude_polys = bed_excluded_area(print);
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
            // Get convex hull of all printable volumes assigned to this print object.
            let model_instance0 = &model_object.instances[0];
            // Calculate the convex hull of a printable object.
            // Grow convex hull with the clearance margin.
            // FIXME: Arrangement has different parameters for offsetting (jtMiter, limit 2)
            // which causes that the warning will be showed after arrangement with the
            // appropriate object distance. Even if I set this to jtMiter the warning still shows up.
            let mut convex_hull0 = model_object.convex_hull_2d(&assemble_transform(
                &Vec3d::new(0., 0., model_instance0.get_offset().z),
                &model_instance0.get_rotation(),
                &model_instance0.get_scaling_factor(),
                &model_instance0.get_mirror(),
            ));
            let first_instance = &model_object.instances[print_object.instances()[0].model_instance];
            let z_diff = rotation_diff_z(&model_instance0.get_rotation(), &first_instance.get_rotation());
            if z_diff.abs() > EPSILON {
                convex_hull0.rotate(z_diff);
            }
            // Now we check that no instance of convex_hull intersects any of the previously checked object instances.
            for instance in print_object.instances() {
                let shift = instance.shift - *print_object.center_offset();
                let mut convex_hull = Polygon::default();
                if let Some(grown) = convex_hull0.offset(obj_distance, JoinType::jtRound, scale_(0.1)).into_iter().next() {
                    // tmp may be empty due to clipper's bug, see STUDIO-2452
                    convex_hull = grown;
                    // instance.shift is a position of a centered object, while model object may not be centered.
                    // Convert the shift from the PrintObject's coordinates into ModelObject's coordinates by removing the centering offset.
                    convex_hull.translate(shift);
                }
                let mut convex_hull_no_offset = convex_hull0.clone();
                convex_hull_no_offset.translate(shift);
                // juedge the exclude area
                if !intersection(exclude_polys.as_slice(), &convex_hull_no_offset).is_empty() {
                    let sentence = format!("{} is too close to exclusion area, there may be collisions when printing.", model_object.name);
                    add_object_sentence(&mut single_object_exception, sentence, model_object.id());
                }

                // if output needed, collect indices (inside convex_hulls_other) of intersecting hulls
                for i in 0..convex_hulls_other.len() {
                    if !intersection(&convex_hulls_other[i], &convex_hull).is_empty() {
                        let sentence = format!("{} is too close to others, and collisions may be caused.", model_object.name);
                        add_object_sentence(&mut single_object_exception, sentence, model_object.id());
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
            too_tall_instances.push((order[k], (height * ::libslic3r::libslic3r::scaling_factor()) as f32));
        }
    }

    // FIDELITY-NOTE: the C++ keeps them in a map by the address of the instance. The instances of one object lie one behind
    // the other and the objects are allocated in order, so this is the order of the objects and their instances.
    too_tall_instances.sort_by_key(|&(instance, _)| instance);
    for (instance, height) in too_tall_instances {
        let info = &print_instance_with_bounding_box[instance];
        let model_object = print.objects()[info.print_object].model_object(print);
        let sentence = format!("{} is too tall, and collisions will be caused.", model_object.name);
        add_object_sentence(&mut single_object_exception, sentence, model_object.id());
        collisions.height_polygons.push((info.hull_polygon.clone(), height));
    }

    Ok(single_object_exception)
}

/// GCode.cpp:2487-2541 `sort_object_instances_by_model_order(print, true)`, with each instance as the place of its object in
/// `print.objects()` and its own place there.
fn object_instances_by_model_order(print: &Print) -> Vec<(usize, usize)> {
    let mut instances: Vec<(usize, usize)> =
        print.objects().iter().enumerate().flat_map(|(object, print_object)| (0..print_object.instances().len()).map(move |instance| (object, instance))).collect();
    let object_index = |object: usize| print.objects()[object].m_model_object;
    libcxx_sort(&mut instances, |l: &(usize, usize), r: &(usize, usize)| object_index(l.0) < object_index(r.0));
    instances
}

/// Print.cpp:1433-1525 `static StringObjectException layered_print_cleareance_valid(const Print &print, StringObjectException
/// *warning)`
fn layered_print_cleareance_valid(print: &Print, warning: &mut StringObjectException) -> StringObjectException {
    let print_instances_ordered = object_instances_by_model_order(print);
    if print_instances_ordered.is_empty() {
        return StringObjectException::default();
    }

    let config = print.config();
    let exclude_polys = bed_excluded_area(print);

    // sequential_print_horizontal_clearance_valid
    let mut convex_hulls_other: Vec<Polygon> = Vec::new();
    for (object, instance) in print_instances_ordered {
        let print_object = &print.objects()[object];
        let inst = &print_object.instances()[instance];
        let model_object = print_object.model_object(print);
        // Get convex hull of all printable volumes assigned to this print object.
        let model_instance0 = &model_object.instances[inst.model_instance];
        // Calculate the convex hull of a printable object.
        let mut convex_hull = model_object.convex_hull_2d(&assemble_transform(
            &Vec3d::new(0., 0., 0.),
            &model_instance0.get_rotation(),
            &model_instance0.get_scaling_factor(),
            &model_instance0.get_mirror(),
        ));
        // instance.shift is a position of a centered object, while model object may not be centered.
        // Conver the shift from the PrintObject's coordinates into ModelObject's coordinates by removing the centering offset.
        convex_hull.translate(inst.shift - *print_object.center_offset());

        if !intersection(convex_hulls_other.as_slice(), &convex_hull).is_empty() {
            warning.string = format!("{} is too close to others, there may be collisions when printing.\n", model_object.name);
            warning.object = Some(model_object.id());
        }
        if !intersection(exclude_polys.as_slice(), &convex_hull).is_empty() {
            return StringObjectException {
                string: format!("{} is too close to exclusion area, there may be collisions when printing.\n", model_object.name),
                object: Some(model_object.id()),
                ..Default::default()
            };
        }
        convex_hulls_other.push(convex_hull);
    }

    // BBS: add the wipe tower check logic
    let filaments_count = applied::extruders(print, false).len();
    let plate_index = plate_index(print);
    let plate_origin = print.get_plate_origin();
    let x = (config.float_at("wipe_tower_x", plate_index) + plate_origin[0]) as f32;
    let y = (config.float_at("wipe_tower_y", plate_index) + plate_origin[1]) as f32;
    let width = config.float("prime_tower_width") as f32;
    let a = config.float("wipe_tower_rotation_angle") as f32;
    let depth = estimated_wipe_tower_depth(config, filaments_count);

    let mut convex_hulls_temp: Vec<Polygon> = Vec::new();
    if has_wipe_tower(config) {
        let corner = |x: f32, y: f32| Point::new(scale_(x as f64).round() as i64, scale_(y as f64).round() as i64);
        let mut wipe_tower_convex_hull =
            Polygon::from_points(vec![corner(x, y), corner(x + width, y), corner(x + width, y + depth), corner(x, y + depth)]);
        // The C++ hands the degrees of the setting to a function that takes radians.
        wipe_tower_convex_hull.rotate(a as f64);
        convex_hulls_temp.push(wipe_tower_convex_hull);
    }
    if !intersection(convex_hulls_other.as_slice(), convex_hulls_temp.as_slice()).is_empty() {
        warning.string += "Prime Tower is too close to others, and collisions may be caused.\n";
    }
    if !intersection(exclude_polys.as_slice(), convex_hulls_temp.as_slice()).is_empty() {
        return error_text("Prime Tower is too close to exclusion area, and collisions will be caused.\n");
    }

    StringObjectException::default()
}

/// Print.cpp:1617-1627: the checks of a print by object.
fn validate_by_object(print: &Print, collisions: &mut Collisions) -> Result<StringObjectException, String> {
    if enable_timelapse_print(print.config()) {
        return Ok(error_text("Smooth mode of timelapse is not supported when \"by object\" sequence is enabled."));
    }

    // BBS: refine seq-print validation logic
    let mut ret = sequential_print_clearance_valid(print, collisions)?;
    if !ret.string.is_empty() {
        ret.r#type = StringExceptionType::StringExceptObjectCollisionInSeqPrint;
    }
    Ok(ret)
}

/// Print.cpp:1600-1602 `regex_g92e0`, `^[ \t]*[gG]92[ \t]*[eE](0(\.0*)?|\.0+)[ \t]*(;.*)?$`, searched in `gcode`: matches "G92
/// E0" with various forms of writing the zero and with an optional comment.
///
/// `upper_case_only` is OrcaSlicer's `regex_g92e0_correct`, which has `G92` and `E` alone.
pub fn has_g92e0(gcode: &str, upper_case_only: bool) -> bool {
    fn skip(text: &[u8], chars: &[u8]) -> usize {
        text.iter().take_while(|c| chars.contains(c)).count()
    }
    fn line_matches(line: &[u8], upper_case_only: bool) -> Option<()> {
        let line = &line[skip(line, b" \t")..];
        let line = line.strip_prefix(b"G92").or_else(|| line.strip_prefix(b"g92").filter(|_| !upper_case_only))?;
        let line = &line[skip(line, b" \t")..];
        let line = line.strip_prefix(b"E").or_else(|| line.strip_prefix(b"e").filter(|_| !upper_case_only))?;
        let line = if let Some(rest) = line.strip_prefix(b"0") {
            rest.strip_prefix(b".").map_or(rest, |zeros| &zeros[skip(zeros, b"0")..])
        } else {
            let zeros = line.strip_prefix(b".")?;
            let count = skip(zeros, b"0");
            if count == 0 {
                return None;
            }
            &zeros[count..]
        };
        let rest = &line[skip(line, b" \t")..];
        (rest.is_empty() || rest[0] == b';').then_some(())
    }
    // `^` and `$` match at \n, \r and \f (boost/regex/v5/perl_matcher_common.hpp, match_start_line and match_end_line).
    gcode.as_bytes().split(|c| matches!(c, b'\n' | b'\r' | b'\x0c')).any(|line| line_matches(line, upper_case_only).is_some())
}

/// Config.cpp `double ConfigBase::get_abs_value(const t_config_option_key &opt_key) const` of the jerks and accelerations of
/// `PrintObjectConfig`: the first value of a vector of floats, or a float or a percentage of the option it goes with.
/// FIDELITY-NOTE: for a vector of floats or percentages (`bridge_acceleration`, `sparse_infill_acceleration`,
/// `internal_solid_infill_acceleration`) the C++ reads the vector's pointers as if it were a single float or percentage
/// (undefined behaviour). A pointer read as a double is a number next to 0, which is above no limit; it is 0 here.
fn get_abs_value(config: &DynamicPrintConfig, key: &str) -> f64 {
    let option: &dyn ConfigOption = config.member(key);
    if let Some(value) = option.as_any().downcast_ref::<ConfigOptionFloatOrPercent>() {
        return match print_config_def().get(key).map(|def| def.ratio_over.as_str()).filter(|_| value.percent) {
            Some("") => value.get_abs_value(1.),
            Some(ratio_over) => value.get_abs_value(get_abs_value(config, ratio_over)),
            None => value.value,
        };
    }
    option.vector_values_any().and_then(|values| values.downcast_ref::<Vec<f64>>()).map_or(0., |values| values[0])
}

/// Print.cpp:2023-2178: check if print speed/accel/jerk is higher than the maximum speed of the printer.
fn check_motion_ability(print: &Print, warning: &mut StringObjectException) {
    let config = print.config();
    let object_config = &print.m_default_object_config;
    let region_config = &print.m_default_region_config;
    let front = |key: &str| object_config.floats(key)[0];
    let check_motion_ability_object_setting = |keys_to_check: &[&'static str], limit: f64| -> Option<&'static str> {
        keys_to_check.iter().copied().find(|key| get_abs_value(object_config, key) > limit)
    };
    let mut warn = |string: &str, opt_key: &str| {
        warning.string = string.to_string();
        warning.opt_key = opt_key.to_string();
    };
    let mut warning_key: Option<&str> = None;

    // check jerk
    if front("default_jerk") == 1. || front("outer_wall_jerk") == 1. || front("inner_wall_jerk") == 1. {
        let key = ["outer_wall_jerk", "inner_wall_jerk"].into_iter().find(|key| front(key) == 1.).unwrap_or("default_jerk");
        warn("Setting the jerk speed too low could lead to artifacts on curved surfaces", key);
        warning_key = Some(key);
    }

    if warning_key.is_none() && front("default_jerk") > 0. {
        let jerk_to_check =
            ["default_jerk", "outer_wall_jerk", "inner_wall_jerk", "infill_jerk", "top_surface_jerk", "initial_layer_jerk", "travel_jerk"];
        let max_jerk = config.floats("machine_max_jerk_x")[0].min(config.floats("machine_max_jerk_y")[0]);
        warning_key = check_motion_ability_object_setting(&jerk_to_check, max_jerk);
        if let Some(key) = warning_key {
            warn(
                "The jerk setting exceeds the printer's maximum jerk (machine_max_jerk_x/machine_max_jerk_y).\nOrca will \
                 automatically cap the jerk speed to ensure it doesn't surpass the printer's capabilities.\nYou can adjust the \
                 maximum jerk setting in your printer's configuration to get higher speeds.",
                key,
            );
        }
    }

    // check  junction deviation
    let max_junction_deviation = config.floats("machine_max_junction_deviation")[0];
    if warning_key.is_none() && front("default_junction_deviation") > max_junction_deviation {
        // The C++ names no setting.
        warn(
            "Junction deviation setting exceeds the printer's maximum value (machine_max_junction_deviation).\nOrca will \
             automatically cap the junction deviation to ensure it doesn't surpass the printer's capabilities.\nYou can adjust the \
             machine_max_junction_deviation value in your printer's configuration to get higher limits.",
            "",
        );
    }

    // check acceleration
    let max_accel = config.floats("machine_max_acceleration_extruding")[0];
    if warning_key.is_none() && front("default_acceleration") > 0. && max_accel > 0. {
        let flavor = config.int("gcode_flavor");
        let support_travel_acc =
            [GCodeFlavor::GcfRepetier, GCodeFlavor::GcfMarlinFirmware, GCodeFlavor::GcfRepRapFirmware].iter().any(|with| *with as i32 == flavor);

        let accel_to_check: &[&str] = if !support_travel_acc {
            &[
                "default_acceleration",
                "inner_wall_acceleration",
                "outer_wall_acceleration",
                "bridge_acceleration",
                "initial_layer_acceleration",
                "first_layer_travel_acceleration",
                "sparse_infill_acceleration",
                "internal_solid_infill_acceleration",
                "top_surface_acceleration",
                "travel_acceleration",
            ]
        } else {
            &[
                "default_acceleration",
                "inner_wall_acceleration",
                "outer_wall_acceleration",
                "bridge_acceleration",
                "initial_layer_acceleration",
                "sparse_infill_acceleration",
                "internal_solid_infill_acceleration",
                "top_surface_acceleration",
            ]
        };
        if let Some(key) = check_motion_ability_object_setting(accel_to_check, max_accel) {
            warn(
                "The acceleration setting exceeds the printer's maximum acceleration (machine_max_acceleration_extruding).\nOrca will \
                 automatically cap the acceleration speed to ensure it doesn't surpass the printer's capabilities.\nYou can adjust the \
                 machine_max_acceleration_extruding value in your printer's configuration to get higher speeds.",
                key,
            );
        }
        if support_travel_acc {
            let max_travel = config.floats("machine_max_acceleration_travel")[0];
            if max_travel > 0. {
                if let Some(key) = check_motion_ability_object_setting(&["travel_acceleration", "first_layer_travel_acceleration"], max_travel) {
                    warn(
                        "The travel acceleration setting exceeds the printer's maximum travel acceleration \
                         (machine_max_acceleration_travel).\nOrca will automatically cap the travel acceleration speed to ensure it \
                         doesn't surpass the printer's capabilities.\nYou can adjust the machine_max_acceleration_travel value in your \
                         printer's configuration to get higher speeds.",
                        key,
                    );
                }
            }
        }
    }

    // check wall sequence and precise outer wall
    if region_config.boolean("precise_outer_wall") && region_config.int("wall_sequence") != WallSequence::InnerOuter as i32 {
        warn("The precise wall option will be ignored for outer-inner or inner-outer-inner wall sequences.", "precise_outer_wall");
    }
}

/// Print.cpp:1606-2184 `StringObjectException Print::validate(StringObjectException *warning, Polygons* collison_polygons,
/// std::vector<std::pair<Polygon, float>>* height_polygons) const`. The collisions are [`by_object_collisions`]'s.
/// Precondition: Print::validate() requires the Print::apply() to be called its invocation.
fn validate_print(print: &Print, is_bbl_printer: bool, warning: &mut StringObjectException) -> Result<StringObjectException, String> {
    let config = print.config();
    let objects = print.objects();
    let extruders = applied::extruders(print, false);

    if objects.is_empty() {
        return Ok(StringObjectException::default());
    }
    if extruders.is_empty() {
        return Ok(error_text("No extrusions under current settings."));
    }

    let by_object = config.int("print_sequence") == PrintSequence::ByObject as i32;
    let ret = if by_object {
        validate_by_object(print, &mut Collisions::default())?
    } else {
        // BBS
        let mut ret = layered_print_cleareance_valid(print, warning);
        if !ret.string.is_empty() {
            ret.r#type = StringExceptionType::StringExceptObjectCollisionInLayerPrint;
        }
        ret
    };
    if !ret.string.is_empty() {
        return Ok(ret);
    }

    if config.boolean("spiral_mode") {
        let total_copies_count: usize = objects.iter().map(|object| object.instances().len()).sum();
        // #4043
        if total_copies_count > 1 && !by_object {
            return Ok(error_of("Please select \"By object\" print sequence to print multiple objects in spiral vase mode.", None, "spiral_mode"));
        }
        let all_regions = objects[0].all_regions();
        // Orca: make sure regions are not compatible
        if all_regions.iter().skip(1).any(|region| !is_perimeter_compatible(all_regions[0].borrow().config(), region.borrow().config())) {
            return Ok(error_of("The spiral vase mode does not work when an object contains more than one materials.", None, "spiral_mode"));
        }
    }

    // Cache of layer height profiles for checking:
    // 1) Whether all layers are synchronized if printing with wipe tower and / or unsynchronized supports.
    // 2) Whether layer height is constant for Organic supports.
    // 3) Whether build volume Z is not violated.
    let layer_height_profiles: Vec<Vec<f64>> = objects
        .iter()
        .map(|object| {
            let mut profile = Vec::new();
            update_layer_height_profile(object.model_object(print), object.slicing_parameters(), &mut profile, Some((print, object)));
            profile
        })
        .collect();

    // Checks that the print does not exceed the max print height
    let printable_height = config.float("printable_height");
    for (object, profile) in objects.iter().zip(&layer_height_profiles) {
        // FIXME It is quite expensive to generate object layers just to get the print height!
        let layers = generate_object_layers(object.slicing_parameters(), profile, object.config().boolean("precise_z_height"));
        let Some(&top) = layers.last() else { continue };
        let name = &object.model_object(print).name;
        let shrinkage_compensation_z = shrinkage_compensation(config, &extruders).z;
        let exceeds = if shrinkage_compensation_z != 1. && top > printable_height / shrinkage_compensation_z + EPSILON {
            // The object exceeds the maximum build volume height because of shrinkage compensation.
            format!("While the object {name} itself fits the build volume, it exceeds the maximum build volume height because of material shrinkage compensation.")
        } else if top > printable_height + EPSILON {
            // Test whether the last slicing plane is below or above the print volume.
            if 0.5 * (layers[layers.len() - 2] + top) > printable_height + EPSILON {
                format!("The object {name} exceeds the maximum build volume height.")
            } else {
                format!(
                    "While the object {name} itself fits the build volume, its last layer exceeds the maximum build volume height. You might \
                     want to reduce the size of your model or change current print settings and retry."
                )
            }
        } else {
            continue;
        };
        return Ok(error_of(&exceeds, Some(object), ""));
    }

    // Some of the objects has variable layer height applied by painting or by a table.
    let has_custom_layering = objects.iter().any(|object| object.model_object(print).has_custom_layering());

    // Custom layering is not allowed for tree supports as of now.
    for (object, profile) in objects.iter().zip(&layer_height_profiles) {
        let object_config = object.config();
        if object_config.boolean("enable_support")
            && is_tree(object_config.int("support_type"))
            && object_config.int("support_style") == SupportMaterialStyle::SmsTreeOrganic as i32
            && object.model_object(print).has_custom_layering()
            && !profile.is_empty()
            && !check_object_layers_fixed(object.slicing_parameters(), profile)
        {
            return Ok(error_text("Variable layer height is not supported with Organic supports."));
        }
    }

    if has_wipe_tower(config) {
        if let Some(error) = validate_wipe_tower(print, &extruders, has_custom_layering, &layer_height_profiles, warning) {
            return Ok(error);
        }
    }

    if let Some(error) = validate_line_widths(print, &extruders, warning)? {
        return Ok(error);
    }

    // Orca: G92 E0 is not supported when using absolute extruder addressing
    // This check is copied from PrusaSlicer, the original author is Vojtech Bubnik
    if !is_bbl_printer {
        let before_layer_gcode_resets_extruder = has_g92e0(config.string("before_layer_change_gcode"), false);
        let layer_gcode_resets_extruder = has_g92e0(config.string("layer_change_gcode"), false);
        if config.boolean("use_relative_e_distances") {
            // See GH issues #6336 #5073
            let flavor = config.int("gcode_flavor");
            if (flavor == GCodeFlavor::GcfMarlinLegacy as i32 || flavor == GCodeFlavor::GcfMarlinFirmware as i32)
                && !before_layer_gcode_resets_extruder
                && !layer_gcode_resets_extruder
            {
                return Ok(error_of(
                    "Relative extruder addressing requires resetting the extruder position at each layer to prevent loss of floating point \
                     accuracy. Add \"G92 E0\" to layer_gcode.",
                    None,
                    "before_layer_change_gcode",
                ));
            }
        } else if before_layer_gcode_resets_extruder {
            return Ok(error_of(
                "\"G92 E0\" was found in before_layer_gcode, which is incompatible with absolute extruder addressing.",
                None,
                "before_layer_change_gcode",
            ));
        } else if layer_gcode_resets_extruder {
            return Ok(error_of("\"G92 E0\" was found in layer_gcode, which is incompatible with absolute extruder addressing.", None, "layer_change_gcode"));
        }
    } else {
        let curr_bed_type = config.int("curr_bed_type");
        let bed_temp_key = get_bed_temp_key(curr_bed_type);
        if let Some(&extruder_id) = extruders.iter().find(|&&extruder_id| config.int_at(bed_temp_key, extruder_id as usize) == 0) {
            let bed_type_keys_map = print_config_def().get("curr_bed_type").and_then(|def| def.enum_keys_map);
            let bed_type_name = bed_type_keys_map.and_then(|map| map.iter().find(|(_, value)| **value == curr_bed_type)).map_or("", |(name, _)| name.as_str());
            let plate = plate_index(print) + 1;
            return Ok(StringObjectException {
                string: format!("Plate {plate}: {bed_type_name} does not support filament {}\n", extruder_id + 1),
                r#type: StringExceptionType::StringExceptFilamentNotMatchBedType,
                params: vec![plate.to_string(), bed_type_name.to_string(), (extruder_id + 1).to_string()],
                ..Default::default()
            });
        }
    }

    check_motion_ability(print, warning);
    if !has_same_shrinkage_compensations(config, &extruders) {
        warning.string = "Filament shrinkage will not be used because filament shrinkage for the used filaments differs significantly.".to_string();
        warning.opt_key = String::new();
    }
    Ok(StringObjectException::default())
}

/// Print.cpp:1717-1822: what a print with a prime tower has to keep.
fn validate_wipe_tower(
    print: &Print,
    extruders: &[u32],
    has_custom_layering: bool,
    layer_height_profiles: &[Vec<f64>],
    warning: &mut StringObjectException,
) -> Option<StringObjectException> {
    let config = print.config();
    let objects = print.objects();

    // Make sure all extruders use same diameter filament and have the same nozzle diameter
    // EPSILON comparison is used for nozzles and 10 % tolerance is used for filaments
    let diameters = |extruder: u32| (config.float_at("nozzle_diameter", extruder as usize), config.float_at("filament_diameter", extruder as usize));
    let (first_nozzle_diam, first_filament_diam) = diameters(extruders[0]);
    for &extruder_idx in extruders {
        let (nozzle_diam, filament_diam) = diameters(extruder_idx);
        if nozzle_diam - EPSILON > first_nozzle_diam
            || nozzle_diam + EPSILON < first_nozzle_diam
            || ((filament_diam - first_filament_diam) / first_filament_diam).abs() > 0.1
        {
            warning.string = "Different nozzle diameters and different filament diameters may not work well when the prime tower is enabled. \
                              It's very experimental, so please proceed with caution."
                .to_string();
            warning.opt_key = "nozzle_diameter".to_string();
            break;
        }
    }

    if !config.boolean("use_relative_e_distances") {
        return Some(error_text("The Wipe Tower is currently only supported with the relative extruder addressing (use_relative_e_distances=1)."));
    }

    if config.boolean("ooze_prevention") && config.boolean("single_extruder_multi_material") {
        return Some(error_text("Ooze prevention is only supported with the wipe tower when 'single_extruder_multi_material' is off."));
    }

    let slicing_params0 = objects[0].slicing_parameters();
    let mut tallest_object_idx = 0;
    // `*(profile.end() - 2)`
    let top_of = |profile: &[f64]| profile[profile.len() - 2];
    for (i, object) in objects.iter().enumerate().skip(1) {
        let slicing_params = object.slicing_parameters();
        if (slicing_params.first_print_layer_height - slicing_params0.first_print_layer_height).abs() > EPSILON
            || (slicing_params.layer_height - slicing_params0.layer_height).abs() > EPSILON
        {
            return Some(error_of("The prime tower requires that all objects have the same layer heights.", Some(object), "initial_layer_print_height"));
        }
        if slicing_params.raft_layers() != slicing_params0.raft_layers() {
            return Some(error_of("The prime tower requires that all objects are printed over the same number of raft layers.", Some(object), "raft_layers"));
        }
        // BBS: support gap can be multiple of object layer height, remove _L()
        if !equal_layering(slicing_params, slicing_params0) {
            return Some(error_of("The prime tower requires that all objects are sliced with the same layer heights.", Some(object), ""));
        }
        if has_custom_layering && top_of(&layer_height_profiles[i]) > top_of(&layer_height_profiles[tallest_object_idx]) {
            tallest_object_idx = i;
        }
    }

    // BBS: remove obsolete logics and _L()
    if has_custom_layering {
        // Check that the layer height profiles are equal. This will happen when one object is
        // a copy of another, or when a layer height modifier is used the same way on both objects.
        // The latter case might create a floating point inaccuracy mismatch, so compare
        // element-wise using an epsilon check.
        // layers closer than EPSILON will be merged later. Let's make
        // this check a bit more sensitive to make sure we never consider two different layers as one.
        const EPS: f64 = 0.5 * EPSILON;
        let tallest = &layer_height_profiles[tallest_object_idx];
        // BBS: remove the break condition, because a variable layer height object and a new object will not be checked when slicing
        if layer_height_profiles.iter().any(|profile| profile.iter().zip(tallest).any(|(z, tallest_z)| (z - tallest_z).abs() > EPS)) {
            return Some(error_text("The prime tower is only supported if all objects have the same variable layer height."));
        }
    }
    None
}

/// Print.cpp:1824-1967: the supports, the layer heights and the line widths of every object against the nozzles.
fn validate_line_widths(print: &Print, extruders: &[u32], warning: &mut StringObjectException) -> Result<Option<StringObjectException>, String> {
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
            Some("Too small line width")
        } else if extrusion_width_max > max_nozzle_diameter * MAX_LINE_WIDTH_MULTIPLIER {
            Some("Too large line width")
        } else {
            None
        }
    };
    let width_of = |flow: libslic3r::flow::FlowResult<libslic3r::flow::Flow>| flow.map(|flow| flow.width() as f32).map_err(|e| format!("{e:?}"));
    for object in print.objects() {
        let object_config = object.config();
        let mut warn = |string: &str, opt_key: &str| {
            warning.string = string.to_string();
            warning.opt_key = opt_key.to_string();
        };
        if object.has_support_material() {
            let base_pattern = object_config.int("support_base_pattern");
            let is_pattern = |pattern: SupportMaterialPattern| base_pattern == pattern as i32;
            // Prusa: Fixing crashes with invalid tip diameter or branch diameter
            // https://github.com/prusa3d/PrusaSlicer/commit/96b3ae85013ac363cd1c3e98ec6b7938aeacf46d
            if is_tree(object_config.int("support_type")) {
                let support_style = object_config.int("support_style");
                // Orca: use organic as default
                if support_style == SupportMaterialStyle::SmsTreeOrganic as i32 || support_style == SupportMaterialStyle::SmsDefault as i32 {
                    if is_pattern(SupportMaterialPattern::SmpLightning) {
                        // Orca: check if the Lightning base pattern selected
                        warn("The Lightning base pattern is not supported by this support type; Rectilinear will be used instead.", "support_base_pattern");
                    } else if object_config.int("tree_support_wall_count") > 1
                        && !is_pattern(SupportMaterialPattern::SmpNone)
                        && !is_pattern(SupportMaterialPattern::SmpDefault)
                    {
                        // Orca: check the support wall count and the base pattern
                        warn("For Organic supports, two walls are supported only with the Hollow/Default base pattern.", "support_base_pattern");
                    }

                    let extrusion_width = width_of(support_material_flow(object, print, 0.))?.min(width_of(support_material_interface_flow(object, print, 0.))?);
                    let branch_diameter = object_config.float("tree_support_branch_diameter_organic");
                    if branch_diameter < 2. * extrusion_width as f64 - EPSILON {
                        return Ok(Some(error_of(
                            "Organic support branch diameter must not be smaller than 2x support material extrusion width.",
                            Some(object),
                            "tree_support_branch_diameter_organic",
                        )));
                    }
                    if branch_diameter < object_config.float("tree_support_tip_diameter") {
                        return Ok(Some(error_of(
                            "Organic support branch diameter must not be smaller than support tree tip diameter.",
                            Some(object),
                            "tree_support_branch_diameter_organic",
                        )));
                    }
                }
            } else if is_pattern(SupportMaterialPattern::SmpLightning) {
                // Orca: check if the Lightning base pattern selected
                warn("The Lightning base pattern is not supported by this support type; Rectilinear will be used instead.", "support_base_pattern");
            } else if is_pattern(SupportMaterialPattern::SmpNone) {
                // Orca: check if the Hollow base pattern selected
                warn("The Hollow base pattern is not supported by this support type; Rectilinear will be used instead.", "support_base_pattern");
            }
        }

        // Do we have custom support data that would not be used?
        // Notify the user in that case.
        if !object.has_support() {
            let has_enforcers = object.model_object(print).volumes.iter().any(|mv| {
                mv.type_() == ModelVolumeType::SupportEnforcer || (mv.is_model_part() && mv.supported_facets.has_facets(EnforcerBlockerType::ENFORCER))
            });
            if has_enforcers {
                warning.string = "Support enforcers are used but support is not enabled. Please enable support.".to_string();
                warning.object = Some(object.id());
            }
        }

        let initial_layer_print_height = config.float("initial_layer_print_height");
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
        if initial_layer_print_height > first_layer_min_nozzle_diameter {
            return Ok(Some(error_of("Layer height cannot exceed nozzle diameter.", Some(object), "initial_layer_print_height")));
        }

        // validate layer_height
        let layer_height = object_config.float("layer_height");
        if layer_height > min_nozzle_diameter {
            return Ok(Some(error_of("Layer height cannot exceed nozzle diameter.", Some(object), "layer_height")));
        }

        // Validate extrusion widths.
        let mut object_keys = vec!["line_width"];
        if object.has_support_material() {
            object_keys.push("support_line_width");
        }
        for opt_key in object_keys {
            if let Some(err_msg) = validate_extrusion_width(object_config, opt_key, layer_height) {
                return Ok(Some(error_of(err_msg, Some(object), opt_key)));
            }
        }
        for opt_key in [
            "inner_wall_line_width",
            "outer_wall_line_width",
            "sparse_infill_line_width",
            "internal_solid_infill_line_width",
            "top_surface_line_width",
            "skin_infill_line_width",
            "skeleton_infill_line_width",
        ] {
            for region in object.all_regions() {
                if let Some(err_msg) = validate_extrusion_width(region.borrow().config(), opt_key, layer_height) {
                    return Ok(Some(error_of(err_msg, Some(object), opt_key)));
                }
            }
        }
    }
    Ok(None)
}

#[cfg(test)]
mod tests {
    use super::has_g92e0;

    #[test]
    fn g92e0_is_found_in_its_forms_and_on_any_line() {
        for gcode in ["G92 E0", "g92e0", " \tG92 \tE0.00 ; reset", "G92 E.0", "G92 E0.", "M117\nG92 E0\r\nG1 X1", "G92 E0;x"] {
            assert!(has_g92e0(gcode, false), "{gcode:?}");
        }
        for gcode in ["", "G92 E1", "G92 E0.01", "G92 E.", "G92 X0 E0", ";G92 E0", "G92 E0 X0", "G920 E0"] {
            assert!(!has_g92e0(gcode, false), "{gcode:?}");
        }
    }
}
