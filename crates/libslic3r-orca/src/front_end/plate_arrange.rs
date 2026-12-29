//! cli_plate_arrange.cpp and cli_arrange_geometry.cpp, OrcaSlicer's part: the prime tower of a plate put where it fits before
//! the plate is sliced.

use super::applied_plate::{plate_extruders, real_filaments};
use crate::clipper_utils::{diff, offset};
use crate::gcode::wipe_tower_estimate::{
    estimate_wipe_tower_first_layer_outline, estimate_wipe_tower_footprint, nearest_clear_wipe_tower_anchor, resolve_wipe_tower_type, WipeTowerFootprint,
};
use crate::print_config::bed_exclude::get_shared_poly;
use crate::print_config::enums::{BrimType, WipeTowerWallType};
use libslic3r::app_slice::cli_plate_plan::{set_tower_of_plate, PlacedTower, ProjectTowers, MAX_PLATE_COUNT};
use libslic3r::app_slice::{box_of_bed_and_objects, cli_tower_reach_box, ArrangeTower, PrimeTowerBox, TowerBed};
use libslic3r::bounding_box::{BoundingBox, BoundingBoxf, BoundingBoxf3};
use libslic3r::config::{ostream_double, CfgResult, ConfigBase, ConfigEnum, ConfigOptionFloats, ConfigOptionPointsGroups, ConfigOptionResolver};
use libslic3r::engine::FittedTower;
use libslic3r::geometry::polygon::get_extents_polygons;
use libslic3r::geometry::{deg2rad, Point, Polygon, Vec2d, Vec3d};
use libslic3r::libslic3r::EPSILON;
use libslic3r::model::{Model, ModelObject};
use libslic3r::print_config::config_def::{static_print_config_defaults, DynamicPrintConfig};
use libslic3r::print_config::enums::{PrinterStructure, TimelapseType};
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::libslic3r::{scale_, scaled_coord_of_float, scaled_epsilon, unscale_, SCALING_FACTOR};

/// libslic3r.h:100
const WIPE_TOWER_MARGIN: f64 = 1.;
/// libslic3r.h:101-103: a tower placed again gets this margin; positions within `WIPE_TOWER_MARGIN` stay valid.
const WIPE_TOWER_AUTO_MARGIN: f64 = 15.;

/// cli_plate_arrange.hpp:55-60 `struct PlateTowerFit`
#[derive(Debug, Clone, Copy, Default)]
struct PlateTowerFit {
    /// placed again, not only put on a bound
    moved: bool,
    /// no clear spot was left
    overlaps_objects: bool,
    saved: (f32, f32),
    place: (f32, f32),
    /// the brim and the bulge of a stabilization cone past the body
    brim_width: f32,
}

/// cli_arrange_geometry.cpp:51-69 `arrange_exclude_boxes`: one box for every four points of `bed_exclude_area`.
fn arrange_exclude_boxes(config: &DynamicPrintConfig) -> Vec<BoundingBoxf> {
    config.points("bed_exclude_area").chunks_exact(4).map(BoundingBoxf::new_from_points_slice).collect()
}

/// cli_arrange_geometry.cpp:409-428 `arrange_instance_totally_inside`: the instance is on the plate and clear of every exclusion
/// box.
fn arrange_instance_totally_inside(object: &ModelObject, plate_box: &BoundingBoxf3, exclude_boxes: &[BoundingBoxf], instance: usize) -> bool {
    let instance_box = object.instance_convex_hull_bounding_box(instance, false);
    let mut plate_box = plate_box.clone();
    if instance_box.max.z > plate_box.min.z {
        plate_box.min.z += instance_box.min.z; // not considering outsize if sinking
    }
    plate_box.contains_bb(&instance_box)
        && !exclude_boxes.iter().any(|excluded| {
            excluded.min.x < instance_box.max.x && instance_box.min.x < excluded.max.x && excluded.min.y < instance_box.max.y && instance_box.min.y < excluded.max.y
        })
}

/// cli_arrange_geometry.cpp:586-640 `plate_tower_footprint`, of the filaments the plate uses (1-based). Without a `plate`, its box and
/// its exclusion boxes, every object of the model counts.
fn plate_tower_footprint(
    model: &Model, config: &DynamicPrintConfig, mut plate_extruders: Vec<i32>, plate: Option<(&BoundingBoxf3, &[BoundingBoxf])>,
) -> WipeTowerFootprint {
    // The wipe tower filament joins the tool ordering even when unused, but only where there is a tower to join.
    let wipe_tower_filament = config.int("wipe_tower_filament");
    if config.boolean("enable_prime_tower") && plate_extruders.len() > 1 && wipe_tower_filament > 0 && !plate_extruders.contains(&wipe_tower_filament) {
        plate_extruders.push(wipe_tower_filament);
    }
    if plate_extruders.is_empty() {
        return WipeTowerFootprint::default();
    }

    // The tallest object on this plate and the thinnest layer it is sliced at, each object's own value before the preset's.
    let global_layer_height = config.float("layer_height");
    let mut max_height = 0_f64;
    let mut layer_height = f64::MAX;
    for object in &model.objects {
        // An object counts when any of its instances lies wholly on the plate, and each such instance gives its own height.
        let mut any_inside = plate.is_none();
        for instance in 0..object.instances.len() {
            if plate.is_none_or(|(plate_box, exclude_boxes)| arrange_instance_totally_inside(object, plate_box, exclude_boxes, instance)) {
                any_inside = true;
                let instance_box = object.instance_convex_hull_bounding_box(instance, true);
                max_height = max_height.max(instance_box.max.z - instance_box.min.z);
            }
        }
        if any_inside {
            layer_height = layer_height.min(object.config.option("layer_height").and_then(|opt| opt.get_float().ok()).unwrap_or(global_layer_height));
        }
    }
    if layer_height == f64::MAX {
        layer_height = global_layer_height;
    }
    let filament_ids: Vec<u32> = plate_extruders.into_iter().filter(|&id| id > 0).map(|id| id as u32 - 1).collect();
    estimate_wipe_tower_footprint(config, resolve_wipe_tower_type(config), &filament_ids, layer_height, max_height)
}

/// An explicit count of filaments is a floor: the lowest ids not already on the plate.
fn with_lowest_ids(mut plate: Vec<i32>, filaments: usize) -> Vec<i32> {
    for id in 1.. {
        if plate.len() >= filaments {
            break;
        }
        if !plate.contains(&id) {
            plate.push(id);
        }
    }
    plate
}

/// cli_plate_arrange.cpp:783-825, in `place_arrange_wipe_tower`: the tower that the arranged parts keep clear of.
pub fn arrange_tower(
    model: &Model, config: &DynamicPrintConfig, plate_index: usize, sliced_filaments: usize, plate_box: &BoundingBoxf3, exclude_boxes: &[BoundingBoxf],
) -> ArrangeTower {
    let plate: Vec<i32> = real_filaments(config, plate_extruders(config, Some(model), plate_index as i32 + 1)).into_iter().collect();
    let filaments = if sliced_filaments > 0 { sliced_filaments } else { plate.len() };
    let plate = with_lowest_ids(plate, filaments);
    let footprint = plate_tower_footprint(model, config, plate, Some((plate_box, exclude_boxes)));
    ArrangeTower { filaments, size: Vec3d::new(footprint.width, footprint.depth, footprint.height), brim_width: footprint.brim_width as f32 }
}

/// cli_plate_arrange.cpp:239-278, in `downward_plate_bbox` (check_plate_wipe_tower, OrcaSlicer.cpp:4560-4621): the tower of the
/// plate with its brim on the sides only. A belt printer has none.
pub fn prime_tower_box(model: &Model, config: &DynamicPrintConfig, plate_index: usize, bed: &TowerBed) -> Option<PrimeTowerBox> {
    if config.boolean("belt_printer") {
        return None;
    }
    let filaments = real_filaments(config, plate_extruders(config, Some(model), plate_index as i32 + 1));
    if filaments.len() <= 1 && !bed.smooth_timelapse {
        return None;
    }
    let footprint = plate_tower_footprint(model, config, filaments.into_iter().collect(), Some((&bed.plate_box, &bed.exclude_boxes)));
    let (wipe_x, wipe_y) = (config.float_at("wipe_tower_x", plate_index) as f32, config.float_at("wipe_tower_y", plate_index) as f32);
    let brim_width = footprint.brim_width as f32;
    Some(PrimeTowerBox {
        bbox: BoundingBoxf3::new_from_points(
            Vec3d::new((wipe_x - brim_width) as f64, wipe_y as f64, 0.),
            Vec3d::new(wipe_x as f64 + footprint.width + brim_width as f64, wipe_y as f64 + footprint.depth, 0.),
        ),
        rib_wall: config.int("wipe_tower_wall_type") == WipeTowerWallType::WtwRib.to_int(),
        volume_setting: "prime_volume",
        told_after_slice: false,
    })
}

/// PartPlate.cpp:4028-4055 `PartPlate::wipe_tower_obstacles`: every printable instance's outline, grown by its brim and the tower
/// margin.
fn wipe_tower_obstacles(model: &Model, config: &DynamicPrintConfig) -> Vec<Polygon> {
    let mut obstacles = Vec::new();
    for object in &model.objects {
        let brim_type = object.config.option("brim_type").and_then(|opt| opt.get_int().ok()).unwrap_or_else(|| config.int("brim_type"));
        let brim_width = object.config.option("brim_width").and_then(|opt| opt.get_float().ok()).unwrap_or_else(|| config.float("brim_width"));
        let brim = if brim_type != BrimType::BtNoBrim.to_int() { brim_width } else { 0. };
        for instance in object.instances.iter().filter(|instance| instance.printable) {
            let hull = object.convex_hull_2d(&instance.get_matrix(false, false, false, false));
            if hull.points.len() >= 3 {
                obstacles.extend(offset(&hull, scale_(brim + WIPE_TOWER_MARGIN) as i64 as f32));
            }
        }
    }
    obstacles
}

/// cli_plate_arrange.cpp:943-1040 `orca_tower_polygon` (PartPlate.cpp:4057-4150 `PartPlate::estimate_wipe_tower_polygon`): the
/// plate's tower position fitted into the plate for the tower `footprint` describes. A position valid by `WIPE_TOWER_MARGIN`
/// stays; one up to 5 mm past a bound is put on the bound; one further out is placed again with the comfort margin, on the spot
/// clear of the objects of `plate_model` nearest to the saved position.
fn orca_tower_polygon(config: &DynamicPrintConfig, plate_index: usize, footprint: &WipeTowerFootprint, plate_size: (i32, i32), plate_model: Option<&Model>) -> PlateTowerFit {
    let saved = (config.float_at("wipe_tower_x", plate_index) as f32, config.float_at("wipe_tower_y", plate_index) as f32);
    let (w, depth) = (footprint.width as f32, footprint.depth as f32);
    // The resolved brim, and the worst-axis bulge of a stabilization cone past the body box.
    let outline = estimate_wipe_tower_first_layer_outline(config, resolve_wipe_tower_type(config), w as f64, depth as f64, footprint.height);
    let outline = BoundingBox::new_from_points_slice(&outline.points);
    let unscaled = |v: i64| unscale_(v as f64);
    let bulge = [unscaled(outline.max.x) - w as f64, unscaled(outline.max.y) - depth as f64, -unscaled(outline.min.x), -unscaled(outline.min.y)];
    let wp_brim_width = footprint.brim_width as f32 + bulge.into_iter().fold(0., f64::max) as f32;

    /// The place along one axis: the bounds by the margin, the bounds by the comfort margin, and the position with whether it is a
    /// new one.
    struct Axis {
        valid: (f32, f32),
        comfort: (f32, f32),
        place: f32,
        replaced: bool,
    }
    let fit_axis = |saved: f32, plate: i32, size: f32| {
        let margin = (WIPE_TOWER_MARGIN + wp_brim_width as f64) as f32;
        let valid = (margin, margin.max(plate as f32 - size - margin));
        let margin_c = WIPE_TOWER_AUTO_MARGIN as f32 + wp_brim_width;
        let mut comfort = (margin_c, plate as f32 - size - margin_c);
        if comfort.0 > comfort.1 {
            comfort = valid;
        }
        const TOL: f32 = 5.;
        let replaced = saved < valid.0 - TOL || saved > valid.1 + TOL;
        let (lo, hi) = if replaced { comfort } else { valid };
        Axis { valid, comfort, place: saved.clamp(lo, hi), replaced }
    };
    let x = fit_axis(saved.0, plate_size.0, w);
    let y = fit_axis(saved.1, plate_size.1, depth);
    let mut fit = PlateTowerFit { saved, place: (x.place, y.place), brim_width: wp_brim_width, ..Default::default() };
    let Some(plate_model) = plate_model.filter(|_| x.replaced || y.replaced) else {
        return fit;
    };

    fit.moved = true;
    let scaled = |x: f32, y: f32| Point::new(scaled_coord_of_float(x), scaled_coord_of_float(y));
    let mut tower = Polygon::from_points(vec![
        scaled(-wp_brim_width, -wp_brim_width),
        scaled(w + wp_brim_width, -wp_brim_width),
        scaled(w + wp_brim_width, depth + wp_brim_width),
        scaled(-wp_brim_width, depth + wp_brim_width),
    ]);
    let rotation = config.float("wipe_tower_rotation_angle");
    if rotation != 0. {
        tower.rotate(deg2rad(rotation));
    }
    let objects = wipe_tower_obstacles(plate_model, config);
    let placed = scaled(x.place, y.place);
    if nearest_clear_wipe_tower_anchor(&BoundingBox::new_from_points(placed, placed), &tower, &objects, placed).is_none() {
        let nearest = |x: (f32, f32), y: (f32, f32)| {
            let bounds = BoundingBox::new_from_points(scaled(x.0, y.0), scaled(x.1, y.1));
            nearest_clear_wipe_tower_anchor(&bounds, &tower, &objects, scaled(saved.0, saved.1))
        };
        match nearest(x.comfort, y.comfort).or_else(|| nearest(x.valid, y.valid)) {
            Some(clear) => fit.place = (unscaled(clear.x) as f32, unscaled(clear.y) as f32),
            None => fit.overlaps_objects = true,
        }
    }
    fit
}

/// `tower_default_corner`: WIPE_TOWER_DEFAULT_X_POS, _Y_POS and I3_WIPE_TOWER_DEFAULT_X_POS, _Y_POS.
fn tower_default_corner(config: &DynamicPrintConfig) -> (f32, f32) {
    let is_i3 = config.int("printer_structure") == PrinterStructure::PsI3 as i32;
    (if is_i3 { 0. } else { 165. }, 250.)
}

/// The default corner kept off the near edges by a margin which only does that; an automatic brim counts as 8 mm, its cap.
fn corner_off_the_edges(config: &DynamicPrintConfig) -> (f32, f32) {
    let brim_width = config.option("prime_tower_brim_width").or_else(|| static_print_config_defaults("FullPrintConfig").option("prime_tower_brim_width"));
    let brim_width = brim_width.and_then(|opt| opt.get_float().ok()).unwrap_or(0.) as f32;
    let tower_margin = (WIPE_TOWER_MARGIN + if brim_width < 0. { 8. } else { brim_width as f64 }) as f32;
    let corner = tower_default_corner(config);
    (corner.0.max(tower_margin), corner.1.max(tower_margin))
}

/// cli_plate_arrange.cpp:1370-1380 `estimate_tower_polygon_global`: sized for every object of the run and the lowest ids.
fn estimate_tower_global(global_model: &Model, config: &DynamicPrintConfig, plate_index: usize, filaments: usize, plate_size: (i32, i32)) -> PlacedTower {
    let footprint = plate_tower_footprint(global_model, config, (1..=filaments as i32).collect(), None);
    let fit = orca_tower_polygon(config, plate_index, &footprint, plate_size, None);
    PlacedTower { x: fit.place.0, y: fit.place.1, width: footprint.width as f32, depth: footprint.depth as f32, brim_width: fit.brim_width }
}

/// cli_plate_arrange.cpp:1484-1507, in `arrange_assemble_plate` (OrcaSlicer.cpp:5447-5470): the tower of a plate of an assemble list.
pub fn assemble_tower(global_model: &Model, config: &mut DynamicPrintConfig, plate_index: usize, filaments: usize, plate_size: (i32, i32)) -> PlacedTower {
    let corner = corner_off_the_edges(config);
    set_tower_of_plate(config, plate_index, corner);
    let tower = estimate_tower_global(global_model, config, plate_index, filaments, plate_size);
    set_tower_of_plate(config, plate_index, (tower.x, tower.y));
    tower
}

/// cli_plate_arrange.cpp:1271-1330 `assemble_tower_inside_plate` (PartPlateList::set_default_wipe_tower_pos_for_plate,
/// PartPlate.cpp:6332-6425): the default corner for a tower of two filaments at least, with the comfort margin and the brim from the
/// edges, and then inside the outline that every extruder reaches, which a box does not describe for a round bed.
pub fn assemble_tower_inside_plate(model: &Model, config: &mut DynamicPrintConfig, plate_index: usize) {
    let (mut x, mut y) = tower_default_corner(config);
    let area = config.points("printable_area").to_vec();
    if area.len() < 3 {
        return;
    }
    let plate_bbox = cli_tower_reach_box(config, &area);
    let height = config.option("printable_height").and_then(|opt| opt.get_float().ok()).unwrap_or(0.);
    let plate_box = BoundingBoxf3::new_from_points(Vec3d::new(plate_bbox.min.x, plate_bbox.min.y, 0.), Vec3d::new(plate_bbox.max.x, plate_bbox.max.y, height));
    let plate = real_filaments(config, plate_extruders(config, Some(model), plate_index as i32 + 1)).into_iter().collect();
    let footprint = plate_tower_footprint(model, config, with_lowest_ids(plate, 2), Some((&plate_box, &arrange_exclude_boxes(config))));
    let (tower_w, tower_d) = (footprint.width as f32, footprint.depth as f32);
    let margin = WIPE_TOWER_AUTO_MARGIN as f32 + footprint.brim_width as f32;
    if x + margin + tower_w > plate_bbox.max.x as f32 {
        x = plate_bbox.max.x as f32 - tower_w - margin;
    } else if x < margin + plate_bbox.min.x as f32 {
        x = margin + plate_bbox.min.x as f32;
    }
    if y + margin + tower_d > plate_bbox.max.y as f32 {
        y = plate_bbox.max.y as f32 - tower_d - margin;
    } else if y < margin {
        y = margin;
    }
    let new_scale = |x: f64, y: f64| Point::new(scale_(x) as i64, scale_(y) as i64);
    let extruder_areas = config.opt::<ConfigOptionPointsGroups>("extruder_printable_area").map(|areas| areas.values.clone()).unwrap_or_default();
    let mut bed = get_shared_poly(&extruder_areas, &area);
    if bed.points.is_empty() {
        // Without an area every extruder reaches the tower cannot be printed, but it still stays on the plate.
        bed = Polygon::from_points(area.iter().map(|point| new_scale(point.x, point.y)).collect());
    }
    let tower_box = BoundingBox::new_from_points(new_scale(f64::from(x), f64::from(y)), new_scale(f64::from(x + tower_w), f64::from(y + tower_d)));
    let shift = move_box_inside_polygon(&tower_box, &[bed], scaled_coord_of_float(margin));
    set_tower_of_plate(config, plate_index, (x + shift.0, y + shift.1));
}

/// WipeTower.cpp:1829-1880 `WipeTower::move_box_inside_polygon`
fn move_box_inside_polygon(tower: &BoundingBox, polygons: &[Polygon], offset: i64) -> (f32, f32) {
    let unscaled = |x: i64, y: i64| (x as f32 * SCALING_FACTOR as f32, y as f32 * SCALING_FACTOR as f32);
    let bed = get_extents_polygons(polygons);
    let box_size = (tower.max.x - tower.min.x, tower.max.y - tower.min.y);
    let bed_size = (bed.max.x - bed.min.x, bed.max.y - bed.min.y);
    // No position fits the footprint.
    if box_size.0 >= bed_size.0 - 2 * offset || box_size.1 >= bed_size.1 - 2 * offset {
        return (0., 0.);
    }
    // Clamp against the bounding box first, moving only along the axis that is violated.
    let shift_of = |min: i64, max: i64, bed_min: i64, bed_max: i64| {
        if max > bed_max - offset {
            (bed_max - offset) - max
        } else if min < bed_min + offset {
            (bed_min + offset) - min
        } else {
            0
        }
    };
    let shift = (shift_of(tower.min.x, tower.max.x, bed.min.x, bed.max.x), shift_of(tower.min.y, tower.max.y, bed.min.y, bed.max.y));
    // A bed that fills its own bounding box is fully clamped by that.
    let area: f64 = polygons.iter().map(|polygon| polygon.area().abs()).sum();
    if area >= bed_size.0 as f64 * bed_size.1 as f64 * (1. - EPSILON) {
        return unscaled(shift.0, shift.1);
    }
    // The epsilon lets the move's round trip through millimeters land on the outline without counting as a violation.
    let grown = offset.max(0) - scaled_epsilon().round() as i64;
    let corner = (tower.min.x - grown + shift.0, tower.min.y - grown + shift.1);
    let far = (tower.max.x + grown + shift.0, tower.max.y + grown + shift.1);
    let fits = |by: (i64, i64)| {
        let at = |x: i64, y: i64| Point::new(x + by.0, y + by.1);
        let moved = Polygon::from_points(vec![at(corner.0, corner.1), at(far.0, corner.1), at(far.0, far.1), at(corner.0, far.1)]);
        diff(&[moved][..], polygons).is_empty()
    };
    if fits((0, 0)) {
        return unscaled(shift.0, shift.1);
    }
    // Walk towards the middle of the bed.
    let middle = |min: i64, max: i64| (min + max) / 2;
    let (mut lo, mut hi) =
        ((0, 0), (middle(bed.min.x, bed.max.x) - middle(corner.0, far.0), middle(bed.min.y, bed.max.y) - middle(corner.1, far.1)));
    if !fits(hi) {
        return unscaled(shift.0, shift.1);
    }
    for _ in 0..12 {
        let mid = ((lo.0 + hi.0) / 2, (lo.1 + hi.1) / 2);
        if fits(mid) {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    unscaled(shift.0 + hi.0, shift.1 + hi.1)
}

/// cli_plate_plan.cpp:217-288, in `arrange_project_polygons` (OrcaSlicer.cpp:5747-5836): the towers of an arrangement over every
/// plate. Filaments given on the command line size the tower for model files. A project records its filament use per plate, so its
/// plates are counted one by one and keep their tower positions, and a project's plate gets a tower only when the slice will print
/// one.
pub fn project_towers(job: &ProjectTowers<'_>, config: &mut DynamicPrintConfig) -> Vec<(usize, PlacedTower)> {
    let from_project = job.given_filaments.is_empty();
    let plate_filament_counts: Vec<usize> = (0..job.file_plates)
        .map(|k| match from_project {
            true => real_filaments(config, plate_extruders(config, Some(&(job.plate_model)(k)), k as i32 + 1)).len(),
            false => job.given_filaments.len(),
        })
        .collect();
    let is_smooth_timelapse = job.enable_timelapse && config.option("timelapse_type").and_then(|opt| opt.get_int().ok()) == Some(TimelapseType::TlSmooth.to_int());
    let project_tower_allowed = config.boolean("enable_prime_tower") && (is_smooth_timelapse || !job.is_seq_print);
    let plate_needs_wipe_tower = |count: usize| match from_project {
        true => project_tower_allowed && (count > 1 || (count > 0 && is_smooth_timelapse)),
        false => count > 0,
    };
    let max_filament_count = plate_filament_counts.iter().copied().max().unwrap_or(0);
    if config.boolean("belt_printer") || !plate_needs_wipe_tower(max_filament_count) {
        return Vec::new();
    }
    let mut place = corner_off_the_edges(config);
    let mut towers = Vec::new();
    for bed in 0..MAX_PLATE_COUNT {
        let plate_index = bed.min(job.file_plates - 1);
        // Overflow beds may receive objects from any plate, so they are sized for the busiest one.
        let filaments = plate_filament_counts.get(bed).copied().unwrap_or(max_filament_count);
        if !plate_needs_wipe_tower(filaments) {
            continue;
        }
        if bed < job.file_plates && !from_project {
            // As the official: the first plate starts at the default corner, each later one at the position the plate before it was
            // given.
            set_tower_of_plate(config, plate_index, place);
        }
        let tower = estimate_tower_global(job.model, config, plate_index, filaments, job.plate_size);
        if bed < job.file_plates {
            place = (tower.x, tower.y);
            set_tower_of_plate(config, plate_index, place);
        }
        towers.push((bed, tower));
    }
    towers
}

/// cli_plate_print.cpp:304-342 with cli_plate_arrange.cpp:1042-1078 `fit_plate_tower_before_slice` (OrcaSlicer.cpp:6495-6526): the
/// stored (or default) tower position may not fit the tower this plate needs, so the official command line fits every plate's
/// tower into the plate before it slices, also a position a flag gave.
pub(super) fn fit_plate_tower_before_slice(config: &mut DynamicPrintConfig, model: &Model, plate_index: usize, plate_prints_by_object: bool) -> CfgResult<Option<FittedTower>> {
    // no belt printer, the tower enabled, and a by-object plate only when it prints one instance.
    if config.boolean("belt_printer") || !config.boolean("enable_prime_tower") {
        return Ok(None);
    }
    let area = config.points("printable_area");
    if area.len() < 3 || config.floats("wipe_tower_x").is_empty() || config.floats("wipe_tower_y").is_empty() {
        return Ok(None);
    }
    let bed = BoundingBoxf::new_from_points_slice(area);
    let plate_box = BoundingBoxf3::new_from_points(Vec3d::new(bed.min.x, bed.min.y, 0.), Vec3d::new(bed.max.x, bed.max.y, config.float("printable_height")));
    let printable_instances = model.objects.iter().flat_map(|object| &object.instances).filter(|instance| instance.printable).count();
    if plate_prints_by_object && printable_instances > 1 {
        return Ok(None);
    }

    let filaments = real_filaments(config, plate_extruders(config, Some(model), plate_index as i32 + 1));
    let footprint = plate_tower_footprint(model, config, filaments.into_iter().collect(), Some((&plate_box, &arrange_exclude_boxes(config))));
    if footprint.width < EPSILON || footprint.depth < EPSILON {
        return Ok(None); // a plate that prints no tower
    }
    let plate_size = ((bed.max.x - bed.min.x) as i32, (bed.max.y - bed.min.y) as i32);
    let saved = ["wipe_tower_x", "wipe_tower_y"].map(|key| config.floats(key).to_vec());
    let fit = orca_tower_polygon(config, plate_index, &footprint, plate_size, Some(model));
    for (key, place) in [("wipe_tower_x", fit.place.0), ("wipe_tower_y", fit.place.1)] {
        if let Some(opt) = config.option_mut(key, true)?.and_then(|opt| opt.as_any_mut().downcast_mut::<ConfigOptionFloats>()) {
            // `ConfigOptionVector::set_at()`: a short list grows with copies of its first value.
            if opt.values.len() <= plate_index {
                let first = opt.values[0];
                opt.values.resize(plate_index + 1, first);
            }
            opt.values[plate_index] = place as f64;
        }
    }
    let moved = fit.moved.then(|| {
        let mm = |v: f32| ostream_double(v as f64);
        let message = format!(
            "Plate {}: the prime tower no longer fits at its position ({}, {}) and was moved to ({}, {}), {}. Give --wipe-tower-x and --wipe-tower-y for another place.",
            plate_index + 1,
            mm(fit.saved.0),
            mm(fit.saved.1),
            mm(fit.place.0),
            mm(fit.place.1),
            if fit.overlaps_objects { "onto an object, as no free space is left" } else { "to free space" },
        );
        // The keys in the order the C++ writes them.
        serde_json::json!({
            "event": "config_normalized",
            "from": [fit.saved.0 as f64, fit.saved.1 as f64],
            "message": message,
            "overlaps_objects": fit.overlaps_objects,
            "plate_id": plate_index + 1,
            "tag": "PrimeTowerMoved",
            "to": [fit.place.0 as f64, fit.place.1 as f64],
        })
    });
    Ok(Some(FittedTower { saved, moved }))
}
