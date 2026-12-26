//! OrcaSlicer's `GCode/PrintExtents.cpp`: the extents of the extrusions of the print, to see whether it runs into the
//! priming towers.

use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::gcode::wipe_tower2::writer::sincos;
use crate::print::Print;
use libslic3r::bounding_box::BoundingBoxf;
use libslic3r::gcode::print_extents::ExtrusionentityExtents;
use libslic3r::geometry::{deg2rad, Vec2d};
use libslic3r::libslic3r::scaling_factor;

/// PrintExtents.cpp:30-98 `extrusionentity_extents`
fn extrusionentity_extents(entity: &(impl ExtrusionentityExtents + ?Sized)) -> BoundingBoxf {
    let bbox = entity.extrusionentity_extents();
    if bbox.is_empty() {
        BoundingBoxf::new()
    } else {
        BoundingBoxf::new_from_points(Vec2d::new(bbox.min.x, bbox.min.y), Vec2d::new(bbox.max.x, bbox.max.y))
    }
}

/// PrintExtents.cpp:100-105
pub fn get_print_extrusions_extents(print: &Print<'_>) -> BoundingBoxf {
    //BBS: usage of m_brim are deleted, the bbx of skrit is always larger than that of brim
    extrusionentity_extents(print.skirt())
}

/// PrintExtents.cpp:107-132
pub fn get_print_object_extrusions_extents(print: &Print<'_>, object_idx: usize, max_print_z: f64) -> BoundingBoxf {
    let mut bbox = BoundingBoxf::new();
    for layer in print.objects()[object_idx].layers.iter().take_while(|layer| layer.print_z <= max_print_z) {
        let mut bbox_this = BoundingBoxf::new();
        for layerm in layer.regions() {
            bbox_this.merge_bb(&extrusionentity_extents(print.perimeters(layerm)));
            // fill represents infill extrusions of a single island.
            bbox_this.merge_bb(&extrusionentity_extents(&layerm.fills));
        }
        for instance in print.instances_of(object_idx) {
            let mut bbox_translated = bbox_this;
            bbox_translated.translate(instance.shift.x as f64 * scaling_factor(), instance.shift.y as f64 * scaling_factor());
            bbox.merge_bb(&bbox_translated);
        }
    }
    bbox
}

/// PrintExtents.cpp:134-170. Returns a bounding box of a projection of the wipe tower for the layers <= max_print_z.
/// The projection does not contain the priming regions.
pub fn get_wipe_tower_extrusions_extents(print: &Print<'_>, max_print_z: f64) -> BoundingBoxf {
    // Wipe tower extrusions are saved as if the tower was at the origin with no rotation
    // We need to get position and angle of the wipe tower to transform them to actual position.
    let config = print.config();
    let plate_idx = print.get_plate_index();
    let plate_origin = print.get_plate_origin();
    let wipe_tower_x = config.float_at("wipe_tower_x", plate_idx) + plate_origin.x;
    let wipe_tower_y = config.float_at("wipe_tower_y", plate_idx) + plate_origin.y;
    let (sin, cos) = sincos(deg2rad(config.float("wipe_tower_rotation_angle")));
    // The product of the rotation and a vector: its second column is fused to the first.
    let rotated = |x: f64, y: f64| Vec2d::new(y.mul_add(-sin, x * cos), y.mul_add(cos, x * sin));
    // tower-local rib-wall shift, zero unless rib
    let rib_offset = print.wipe_tower_data().rib_offset;
    let translation = Vec2d::new(wipe_tower_x, wipe_tower_y) + rotated(rib_offset.x as f64, rib_offset.y as f64);
    let trafo = |x: f64, y: f64| rotated(x, y) + translation;

    let mut bbox = BoundingBoxf::new();
    for tool_changes in &print.wipe_tower_data().tool_changes {
        if tool_changes.first().is_some_and(|tcr| tcr.print_z as f64 > max_print_z) {
            break;
        }
        for pair in tool_changes.iter().flat_map(|tcr| tcr.extrusions.windows(2)) {
            let (before, e) = (&pair[0], &pair[1]);
            if e.width > 0. {
                let delta = 0.5 * e.width as f64;
                let p1 = trafo(before.pos.x as f64, before.pos.y as f64);
                let p2 = trafo(e.pos.x as f64, e.pos.y as f64);
                bbox.merge_point(Vec2d::new(p1.x.min(p2.x) - delta, p1.y.min(p2.y) - delta));
                bbox.merge_point(Vec2d::new(p1.x.max(p2.x) + delta, p1.y.max(p2.y) + delta));
            }
        }
    }
    bbox
}

/// PrintExtents.cpp:172-196. Returns a bounding box of the wipe tower priming extrusions.
pub fn get_wipe_tower_priming_extrusions_extents(print: &Print<'_>) -> BoundingBoxf {
    let mut bbox = BoundingBoxf::new();
    for pair in print.wipe_tower_data().priming.iter().flat_map(|tcr| tcr.extrusions.windows(2)) {
        let (p1, e) = (pair[0].pos, &pair[1]);
        if e.width > 0. {
            bbox.merge_point(Vec2d::new(p1.x as f64, p1.y as f64));
            let radius = 0.5 * e.width as f64;
            bbox.min.x = bbox.min.x.min(p1.x.min(e.pos.x) as f64 - radius);
            bbox.min.y = bbox.min.y.min(p1.y.min(e.pos.y) as f64 - radius);
            bbox.max.x = bbox.max.x.max(p1.x.max(e.pos.x) as f64 + radius);
            bbox.max.y = bbox.max.y.max(p1.y.max(e.pos.y) as f64 + radius);
        }
    }
    bbox
}
