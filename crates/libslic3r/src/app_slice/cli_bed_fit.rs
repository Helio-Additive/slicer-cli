//! src/cli_bed_fit.cpp: the turn about Z that fits an object wider than the bed at full size, and the sentence that
//! names it.

use super::{cli_arrange_model_files, cli_arrange_points, BedArrangement, DynamicPrintConfig};
use crate::arrange::libnest2d;
use crate::bounding_box::BoundingBoxf;
use crate::build_volume::{BuildVolume, Type};
use crate::config::ConfigOptionResolver;
use crate::geometry::geometry::{deg2rad, eigen, Axis};
use crate::geometry::ExPolygon;
use crate::libslic3r::{unscale, EPSILON};
use crate::model::{Model, ModelObject};

/// src/cli_bed_fit.cpp:24-61 `fitting_z_rotation`: an additional Z rotation in degrees whose footprint box fits the
/// bed's box, the smallest one: every whole degree, then the arranger's minimum-area orientation.
fn fitting_z_rotation(object: &ModelObject, instance_index: usize, bed: &BoundingBoxf) -> Option<f64> {
    let instance = object.instances.get(instance_index)?;
    let mut shape = ExPolygon::new(object.convex_hull_2d(&instance.matrix()));
    if !shape.contour.is_valid() {
        return None;
    }
    shape.contour.make_counter_clockwise();

    let mut best: Option<f64> = None;
    let mut try_degrees = |degrees: f64| {
        let mut degrees = degrees % 180.;
        if degrees < 0. {
            degrees += 180.;
        }
        if best.is_some_and(|best| best <= degrees) {
            return;
        }
        let mut rotated = shape.clone();
        libnest2d::rotate(&mut rotated, deg2rad(degrees));
        let bbox = libnest2d::bounding_box(&rotated);
        if unscale(i64::from(bbox.width())) <= bed.size().x + EPSILON && unscale(i64::from(bbox.height())) <= bed.size().y + EPSILON {
            best = Some(degrees);
        }
    };
    for degrees in 0..180 {
        try_degrees(f64::from(degrees));
    }
    if let Ok(rotated_box) = libnest2d::min_area_bounding_box(&shape) {
        try_degrees(rotated_box.angle_to_x() * 180. / std::f64::consts::PI);
    }
    best
}

/// src/cli_bed_fit.cpp:64-80 `rectangular_bed`: the bed's box, which proves a planar fit only on a rectangular bed.
fn rectangular_bed(config: &DynamicPrintConfig) -> Option<BoundingBoxf> {
    let area = cli_arrange_points(config, "printable_area");
    if area.len() < 3 {
        return None;
    }
    let mut bed = BoundingBoxf::new();
    for point in &area {
        bed.merge_point(*point);
    }
    (BuildVolume::new_from_config(area, 0., Vec::new(), Vec::new()).volume_type() == Type::Rectangle).then_some(bed)
}

/// src/cli_bed_fit.cpp:83-97 `oversized_fitting_z_rotation`: the turn for an instance wider than the printer's
/// rectangular bed in its current pose, but no taller than the bed.
pub(super) fn oversized_fitting_z_rotation(object: &ModelObject, instance_index: usize, config: &DynamicPrintConfig) -> Option<f64> {
    let bed = rectangular_bed(config)?;
    let size = object.instance_bounding_box(instance_index, false).size();
    let height = config.option("printable_height").and_then(|o| o.get_float().ok()).unwrap_or(0.);
    if height > 0. && size.z > height + EPSILON {
        return None;
    }
    if size.x <= bed.size().x + EPSILON && size.y <= bed.size().y + EPSILON {
        return None;
    }
    fitting_z_rotation(object, instance_index, &bed)
}

/// src/cli_bed_fit.cpp:97-100 `rotate_flag_eligible`: --rotate turns every object, so it is offered for one object with one
/// part and one copy, in a run that gave no turn of its own.
pub(super) fn rotate_flag_eligible(whole: &Model, rotation_given: bool) -> bool {
    !rotation_given && matches!(whole.objects.as_slice(), [object] if object.instances.len() == 1 && object.volumes.len() == 1)
}

/// src/cli_plate_arrange.cpp:903-918 `plate_arranges` with src/cli_bed_fit.cpp:122-145 `replay_arrange`: whether the
/// run's arrangement places every object of `plate`, as a run with --arrange 1 would. It says nothing of its own, and a
/// replay inside a replay answers no.
pub(super) fn plate_arranges(plate: &mut Model, config: &DynamicPrintConfig, run: &BedArrangement, allow_rotations: bool) -> bool {
    if run.replaying {
        return false;
    }
    let replay = BedArrangement { allow_rotations, rotate_flag_ok: false, replaying: true, landed: None, ..run.clone() };
    cli_arrange_model_files(plate, &mut config.clone(), &replay).is_ok()
}

/// src/cli_bed_fit.cpp:147-191 `full_size_turn_advice` (without an assemble list): the refusal's sentence for that turn.
/// It names --rotate and --arrange 1 --allow-rotations only when a run with that flag passes the same checks, and is
/// empty when neither does or when the run's own arrangement tried turning.
pub(super) fn full_size_turn_advice(
    degrees: f64,
    object: &ModelObject,
    instance_index: usize,
    run: &BedArrangement,
    turned_fits: impl FnOnce(&mut Model) -> bool,
    arrange_fits: impl FnOnce() -> bool,
) -> String {
    if run.allow_rotations {
        return String::new();
    }
    let angle = crate::locales_utils::general_format(degrees, 17);
    let fit = format!(" It fits at full size rotated {angle} degrees about Z.");

    // --rotate turns every object, each volume before the instance transform. A mirror across X or Y reverses the
    // world-frame turn.
    let mut flag_alone = run.rotate_flag_ok && object.instances.len() == 1 && object.volumes.len() == 1;
    if flag_alone {
        let linear = object.instances[instance_index].matrix().fixed_view::<3, 3>(0, 0).into_owned();
        let quarter_turn = eigen::Matrix3d::new(0., -1., 0., 1., 0., 0., 0., 0., 1.);
        flag_alone = eigen::is_approx3(&(linear * quarter_turn), &(quarter_turn * linear));
    }
    if flag_alone {
        // The part turned the way the flag turns it, through the checks a replay with --rotate runs.
        let mut scratch = Model::new();
        scratch.add_object_clone(object).rotate_axis(deg2rad(degrees), Axis::Z);
        flag_alone = turned_fits(&mut scratch);
    }
    match (flag_alone, arrange_fits()) {
        (true, true) => format!("{fit} Use --rotate {angle}, or give --arrange 1 --allow-rotations."),
        (true, false) => format!("{fit} Use --rotate {angle}."),
        (false, true) => format!("{fit} Give --arrange 1 --allow-rotations."),
        (false, false) => String::new(),
    }
}
