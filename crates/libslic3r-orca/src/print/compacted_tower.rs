//! The clearance rule for a prime tower that `wipe_tower_no_sparse_layers` compacts (Print.cpp:1216-1590, Print.hpp:1605-1690).
//! Such a tower only grows on layers with a tool change, so the nozzle has to come down to it past the objects.

use super::applied::{self, wipe_tower_certain_before_slicing};
use super::validate::{collision_volume_hull, plate_index, scaled_point, wipe_tower_data};
use super::wipe_tower::WipeTowerData;
use crate::clipper_utils::intersection;
use crate::gcode::wipe_tower::{compute_compacted_wipe_tower_z, wipe_tower_layer_is_sparse, wipe_tower_sparse_layers_skipped};
use crate::print_config::enums::{WipeTowerType, WipeTowerWallType};
use libslic3r::clipper::JoinType;
use libslic3r::clipper_utils::cpp::Offset;
use libslic3r::config::ConfigEnum;
use libslic3r::geometry::{convex_hull_points, convex_hull_polygons, deg2rad, BoundingBox, Polygon, Vec2d};
use libslic3r::libslic3r::{scaling_factor, EPSILON};
use libslic3r::print::faithful::{Print, PrintObject};
use libslic3r::print_base::StringObjectException;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_config::enums::PrintSequence;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::gcode::wipe_tower2::writer::sincos;
use libslic3r_snapmaker::libslic3r::scale_;
use libslic3r_snapmaker::print::validate::{inflated, Collisions};

/// Print.hpp `MAX_OUTER_NOZZLE_DIAMETER`
const MAX_OUTER_NOZZLE_DIAMETER: f64 = 4.;

/// Print.cpp:1396-1399 `compacted_wipe_tower_clearance_error()`: height-limit and too-close share one wording.
const CLEARANCE_ERROR: &str = "The relative position of the model and the prime tower does not meet the requirements of the \"No sparse layers\" feature. Please adjust their relative positions, lower the model height, or turn off \"No sparse layers\".";

/// Print.hpp:1625 `compacted_tower_half_clearance(double clearance)`: the share each of the two outlines carries.
fn compacted_tower_half_clearance(clearance: f64) -> f64 {
    0.5 * (clearance - 0.2)
}

/// Print.hpp:1628-1645 `struct CompactedTowerZone`: the keep-out geometry a compacted tower projects onto the plate.
struct CompactedTowerZone {
    /// hull grown by half the toolhead radius
    grown_body: Vec<Polygon>,
    /// hull grown by half the bare nozzle cone radius, the innermost tier
    grown_nozzle: Vec<Polygon>,
    /// hull bounding box, the Y band the rod sweeps
    bbox_rod: BoundingBox,
    /// Full body clearance, of which grown_body carries half.
    body_radius: f64,
}

/// Print.hpp:1660-1677 `struct CompactedTowerClearance`: how far an object may rise above the compacted tower base before the
/// toolhead hits it.
struct CompactedTowerClearance {
    allowed_rise: f64,
    near_body: bool,
    near_nozzle: bool,
    body_clearance: f64,
}

/// `offset(hull, float(scale_(delta)), jtRound, scale_(0.1))`
fn grown(hull: &Polygon, delta: f64) -> Vec<Polygon> {
    hull.offset(scale_(delta) as f32, JoinType::jtRound, scale_(0.1))
}

/// Print.cpp:1225-1238 `double compacted_tower_footprint_padding(const PrintConfig &config, double brim_width)`
fn compacted_tower_footprint_padding(config: &DynamicPrintConfig, brim_width: f64) -> f64 {
    2f64.mul_add(config.float_at("nozzle_diameter", 0), brim_width.max(0.))
}

/// Print.cpp:1248-1306 `CompactedTowerZone compacted_wipe_tower_zone(const PrintConfig &config, const Polygon &tower_footprint)`.
/// None for an empty zone.
fn compacted_wipe_tower_zone(config: &DynamicPrintConfig, tower_footprint: Polygon) -> Option<CompactedTowerZone> {
    if tower_footprint.points.is_empty() {
        return None;
    }
    // Spiral Z-hop at wipe-tower entry starts on the tower outline at a low Z. The spiral centre sits one radius away from the
    // start point, so the circle reaches 2 * radius beyond the outline.
    let mut spiral_reach = 0f64;
    let slopes = config.floats("travel_slope");
    for (i, &z_hop) in config.floats("z_hop").iter().enumerate() {
        let lift = z_hop.min(5.);
        if lift < EPSILON {
            continue;
        }
        let slope = slopes.get(i).copied().unwrap_or(0.);
        if slope < EPSILON {
            continue;
        }
        spiral_reach = spiral_reach.max(2. * lift / (2. * std::f64::consts::PI * slope.atan()));
    }

    // Working footprint = outline grown by the spiral envelope.
    let mut hull = tower_footprint;
    if spiral_reach > EPSILON {
        let grown = grown(&hull, spiral_reach);
        if !grown.is_empty() {
            hull = convex_hull_polygons(&grown);
        }
    }
    if hull.points.is_empty() {
        return None;
    }
    let body_radius = config.float("extruder_clearance_radius");
    Some(CompactedTowerZone {
        bbox_rod: inflated(&hull.bounding_box(), scale_(config.float("extruder_clearance_dist_to_rod") * 0.5)),
        grown_body: grown(&hull, compacted_tower_half_clearance(body_radius)),
        grown_nozzle: grown(&hull, compacted_tower_half_clearance(MAX_OUTER_NOZZLE_DIAMETER)),
        body_radius,
    })
}

/// Print.cpp:1308-1353 `CompactedTowerClearance compacted_wipe_tower_clearance(const PrintConfig &config, const
/// CompactedTowerZone &zone, const Polygon &inst_hull, double object_rise)`
fn compacted_wipe_tower_clearance(config: &DynamicPrintConfig, zone: &CompactedTowerZone, inst_hull: &Polygon, object_rise: f64) -> CompactedTowerClearance {
    let inst_bbox = inflated(&inst_hull.bounding_box(), scale_(config.float("extruder_clearance_dist_to_rod") * 0.5));

    // Only the Y span matters for the rod: it spans the whole X axis.
    let overlaps_in_y = inst_bbox.max.y.min(zone.bbox_rod.max.y) - inst_bbox.min.y.max(zone.bbox_rod.min.y) > 0;
    let far_clearance = config.float(if overlaps_in_y { "extruder_clearance_height_to_rod" } else { "extruder_clearance_height_to_lid" });

    // The head body sits above the nozzle cone, so it cannot reach an object that stays below nozzle_height.
    let nozzle_height = config.float("nozzle_height");
    let object_is_short = object_rise <= nozzle_height + EPSILON;
    let body_clearance = if object_is_short { MAX_OUTER_NOZZLE_DIAMETER } else { zone.body_radius };

    let reaches = |ring: &[Polygon], clearance: f64| !intersection(ring, &grown(inst_hull, compacted_tower_half_clearance(clearance))[..]).is_empty();
    let near_nozzle = reaches(&zone.grown_nozzle, MAX_OUTER_NOZZLE_DIAMETER);
    let near_body = !object_is_short && reaches(&zone.grown_body, zone.body_radius);

    let allowed_rise = if near_nozzle {
        0.
    } else if near_body {
        far_clearance.min(nozzle_height)
    } else {
        far_clearance
    };
    CompactedTowerClearance { allowed_rise, near_body, near_nozzle, body_clearance }
}

/// Print.cpp:1355-1363 `Polygon compacted_wipe_tower_offender_outline(const Polygon &inst_hull, double body_clearance)`
fn compacted_wipe_tower_offender_outline(inst_hull: &Polygon, body_clearance: f64) -> Polygon {
    grown(inst_hull, compacted_tower_half_clearance(body_clearance)).into_iter().next().unwrap_or_else(|| inst_hull.clone())
}

/// Print.cpp:1374-1387 `static Polygon compacted_tower_print_instance_hull(const PrintObject &object, const PrintInstance
/// &instance)`: the convex hull of one print instance in bed coordinates.
fn compacted_tower_print_instance_hull(print: &Print, object: &PrintObject, instance: usize) -> Polygon {
    let model_object = object.model_object(print);
    let parts = model_object.volumes.iter().filter(|volume| volume.is_model_part());
    let pts: Vec<_> = parts.flat_map(|volume| collision_volume_hull(print, object, instance, volume).points).collect();
    if pts.is_empty() {
        Polygon::new()
    } else {
        convex_hull_points(pts)
    }
}

/// `Eigen::Rotation2Dd * pt`: the product of the columns, the second one fused.
fn rotated(pt: Vec2d, (sin, cos): (f64, f64)) -> Vec2d {
    Vec2d::new(pt.y.mul_add(-sin, pt.x * cos), pt.y.mul_add(cos, pt.x * sin))
}

/// The place of the tower on the bed.
fn tower_translation(print: &Print) -> Vec2d {
    let (config, plate_index, origin) = (print.config(), plate_index(print), print.get_plate_origin());
    Vec2d::new(config.float_at("wipe_tower_x", plate_index) + origin[0], config.float_at("wipe_tower_y", plate_index) + origin[1])
}

/// Print.cpp:1389-1437 `static Polygon estimated_wipe_tower_footprint(const Print &print)`: the footprint the compacted prime
/// tower is expected to occupy on the plate, in bed coordinates. The tower is never generated here.
fn estimated_wipe_tower_footprint(print: &Print) -> Polygon {
    let config = print.config();
    let filaments_cnt = applied::extruders(print, false).len();
    if filaments_cnt == 0 {
        return Polygon::new();
    }
    let wtd = wipe_tower_data(print, filaments_cnt);
    let mut depth = wtd.depth as f64;
    if depth < EPSILON {
        return Polygon::new();
    }
    // PartPlate::estimate_wipe_tower_size() squares the rib tower off.
    let is_rib = config.int("wipe_tower_wall_type") == WipeTowerWallType::WtwRib.to_int();
    let mut width = if is_rib { depth } else { config.float("prime_tower_width") };

    let padding = compacted_tower_footprint_padding(config, wtd.brim_width as f64);
    let local_min = Vec2d::new(-padding, -padding);
    width = 2f64.mul_add(padding, width);
    depth = 2f64.mul_add(padding, depth);

    let rot = sincos(deg2rad(config.float("wipe_tower_rotation_angle")));
    let translate = tower_translation(print);
    let corners = [
        local_min,
        Vec2d::new(local_min.x + width, local_min.y),
        Vec2d::new(local_min.x + width, local_min.y + depth),
        Vec2d::new(local_min.x, local_min.y + depth),
    ];
    Polygon::from_points(
        corners
            .into_iter()
            .map(|corner| {
                let p = rotated(corner, rot);
                scaled_point(p.x + translate.x, p.y + translate.y)
            })
            .collect(),
    )
}

/// Print.cpp:1439-1500 `StringObjectException Print::compacted_wipe_tower_clearance_valid(const Print &print, Polygons *polygons,
/// std::vector<std::pair<Polygon, float>> *height_polygons)`: the check before anything is sliced, of the tower's estimated
/// footprint.
pub fn compacted_wipe_tower_clearance_valid(print: &Print, collisions: &mut Collisions) -> StringObjectException {
    let config = print.config();
    let mut exception = StringObjectException::default();
    // Orca: when only the support could change filaments, whether there is a tower at all is left to
    // validate_compacted_wipe_tower_clearance(), once slicing has told.
    if !wipe_tower_sparse_layers_skipped(config) || config.int("print_sequence") != PrintSequence::ByLayer as i32 || !wipe_tower_certain_before_slicing(print) {
        return exception;
    }
    let Some(zone) = compacted_wipe_tower_zone(config, estimated_wipe_tower_footprint(print)) else { return exception };

    let mut offenders: Vec<Polygon> = Vec::new();
    let mut body_tier_used = false;
    for object in print.objects() {
        let object_top = object.max_z() * scaling_factor();
        for (i, instance) in object.instances().iter().enumerate() {
            let inst_hull = compacted_tower_print_instance_hull(print, object, i);
            if inst_hull.points.is_empty() {
                continue;
            }
            let clearance = compacted_wipe_tower_clearance(config, &zone, &inst_hull, object_top);
            // Orca: away from the toolhead only the rod and the lid limit an object, and whether it reaches them depends on how far
            // the compacted tower has grown by each tool change, which only slicing tells.
            if !clearance.near_nozzle && !clearance.near_body {
                continue;
            }
            body_tier_used |= clearance.body_clearance > MAX_OUTER_NOZZLE_DIAMETER;

            if exception.string.is_empty() {
                exception.string = CLEARANCE_ERROR.to_string();
                exception.object = Some(object.model_object(print).instances[instance.model_instance].id());
            } else {
                // Same wording for every offender; keep a single copy and drop the object pointer.
                exception.object = None;
            }
            let outline = compacted_wipe_tower_offender_outline(&inst_hull, clearance.body_clearance);
            offenders.push(outline.clone());
            collisions.height_polygons.push((outline, clearance.allowed_rise as f32));
        }
    }

    // The tower's keep-out rings alongside the offending objects, only those some object is measured against.
    if !offenders.is_empty() {
        collisions.polygons.extend(zone.grown_nozzle);
        if body_tier_used {
            collisions.polygons.extend(zone.grown_body);
        }
        collisions.polygons.extend(offenders);
    }
    exception
}

/// Print.cpp:1514-1590 `void Print::validate_compacted_wipe_tower_clearance() const`: the check of the tower that was planned,
/// `data`, which is of type `tower_type`. `print` is the print before it was sliced.
pub fn validate_compacted_wipe_tower_clearance(print: &Print, data: &WipeTowerData, tower_type: WipeTowerType) -> Result<(), String> {
    let config = print.config();
    // Nothing to check when the tower is not compacted: it then follows the object as usual.
    if !wipe_tower_sparse_layers_skipped(config) || config.int("print_sequence") != PrintSequence::ByLayer as i32 {
        return Ok(());
    }
    let tool_changes = &data.tool_changes;
    if tool_changes.is_empty() || print.objects().is_empty() {
        return Ok(());
    }

    // Same accumulation the G-code emitter runs, so validation and output cannot disagree.
    let tower_z = compute_compacted_wipe_tower_z(tool_changes, config.float("z_offset") as f32);

    // The footprint of the actual tool-change extrusions. The two emitters differ in where rib_offset enters: append_tcr() (type 1)
    // rotates the point and then adds the offset, append_tcr2() (type 2) adds it before rotating.
    let wt_rot = sincos(deg2rad(config.float("wipe_tower_rotation_angle")));
    let wt_translate = tower_translation(print);
    let rib_off = Vec2d::new(data.rib_offset.x as f64, data.rib_offset.y as f64);
    let rib_off_rotates = tower_type == WipeTowerType::Type2;
    let to_bed = |x: f64, y: f64| {
        if rib_off_rotates {
            let p = rotated(Vec2d::new(x + rib_off.x, y + rib_off.y), wt_rot);
            Vec2d::new(p.x + wt_translate.x, p.y + wt_translate.y)
        } else {
            let p = rotated(Vec2d::new(x, y), wt_rot);
            Vec2d::new(p.x + wt_translate.x + rib_off.x, p.y + wt_translate.y + rib_off.y)
        }
    };

    let mut tower_pts = Vec::new();
    for layer in tool_changes.iter().filter(|layer| !layer.is_empty() && !wipe_tower_layer_is_sparse(layer)) {
        for tcr in layer {
            for (i, e) in tcr.extrusions.iter().enumerate() {
                // A zero width marks a travel end-point. Keep it only when it opens a real extrusion.
                if e.width == 0. && tcr.extrusions.get(i + 1).is_none_or(|next| next.width == 0.) {
                    continue;
                }
                let p = to_bed(e.pos.x as f64, e.pos.y as f64);
                tower_pts.push(scaled_point(p.x, p.y));
            }
        }
    }
    if tower_pts.is_empty() {
        return Ok(());
    }
    let Some(zone) = compacted_wipe_tower_zone(config, convex_hull_points(tower_pts)) else { return Ok(()) };

    for object in print.objects() {
        let object_top = object.max_z() * scaling_factor();
        for i in 0..object.instances().len() {
            let inst_hull = compacted_tower_print_instance_hull(print, object, i);
            if inst_hull.points.is_empty() {
                continue;
            }
            // Report the worst layer. The rise has to be known before the clearance: it is what selects the horizontal tier.
            let mut max_rise = 0f64;
            for (layer, &z) in tool_changes.iter().zip(&tower_z) {
                if layer.is_empty() || wipe_tower_layer_is_sparse(layer) {
                    continue;
                }
                // Nothing above the current layer exists yet, so a tall object only counts up to it.
                max_rise = max_rise.max(object_top.min(layer[0].print_z as f64) - z as f64);
            }
            if max_rise > compacted_wipe_tower_clearance(config, &zone, &inst_hull, max_rise).allowed_rise + EPSILON {
                return Err(CLEARANCE_ERROR.to_string());
            }
        }
    }
    Ok(())
}
