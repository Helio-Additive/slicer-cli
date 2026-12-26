//! GCodeProcessor.cpp:2958-3152: the finished G-code against the areas and heights the machine and its extruders reach.

use super::GCodeProcessor;
use crate::clipper_utils::intersection;
use libslic3r::bounding_box::BoundingBox;
use libslic3r::extrusion_entity::ExtrusionRole;
use libslic3r::gcode::g_code_processor::{EMoveType, MoveVertex};
use libslic3r::geometry::geometry::Vec3d;
use libslic3r::geometry::{Point, Polygon, Vec2d};
use libslic3r::libslic3r::{scaled_epsilon, scaling_factor};
use libslic3r::support::tree_support::point_from_f64;
use std::collections::{BTreeMap, BTreeSet};

/// `GCodePosInfo`, less the positions of the custom G-code, which nothing reads.
#[derive(Default)]
struct GCodePosInfo {
    pos: Vec<Point>,
    max_print_z: f32,
}

impl GCodeProcessor {
    /// GCodeProcessor.cpp:2958-3152 `bool GCodeProcessor::check_multi_extruder_gcode_valid(...)`. Fills `gcode_check_result` and
    /// `limit_filament_maps`: bit `i` of a filament is set when extruder `i` cannot print it. The wrapping area is left out,
    /// its check is commented out in the C++.
    #[allow(clippy::too_many_arguments)]
    pub fn check_multi_extruder_gcode_valid(
        &mut self,
        extruder_size: usize,
        plate_printable_area: &[Vec2d],
        plate_printable_height: f64,
        unprintable_areas: &[Vec<Polygon>],
        printable_heights: &[f64],
        filament_map: &[i32],
        unprintable_filament_types: &[BTreeSet<i32>],
    ) -> bool {
        let result = &mut self.m_result.shared;
        // including both single extruder machine printable area check result and multi extruder result
        result.gcode_check_result.reset();
        result.limit_filament_maps.clear();
        result.limit_filament_maps.resize(filament_map.len(), 0);

        let scale = |v: f64| v / scaling_factor();
        let to_2d = |pos: &Vec3d| point_from_f64(scale(pos.x), scale(pos.y));

        // The moves of a belt print are in the frame of the machine. Undo it here so the area check operates in the frame that
        // printable_area is defined in.
        let machine_frame_active = self.m_machine_frame_transform.is_active();
        let compare_pos = |mv: &MoveVertex| {
            let pos = Vec3d::new(mv.position[0] as f64, mv.position[1] as f64, mv.position[2] as f64);
            if !machine_frame_active {
                return pos;
            }
            let extruder_off = self.m_extruder_offsets.get(mv.extruder_id as usize).copied().unwrap_or_default().map(f64::from);
            // Strip plate + extruder offsets to recover the raw machine-frame
            // coordinate that was emitted into the G-code (see store_move_vertex).
            let machine = Vec3d::new(
                pos.x - self.m_x_offset - extruder_off[0],
                pos.y - self.m_y_offset - extruder_off[1],
                pos.z - extruder_off[2] + self.m_z_offset as f64,
            );
            let build = self.m_machine_frame_transform.apply_inverse(machine);
            // Re-apply plate offset so the result matches plate_printable_poly
            Vec3d::new(build.x + self.m_x_offset, build.y + self.m_y_offset, build.z)
        };

        // object_id, filament_id, pos
        let mut gcode_path_pos: BTreeMap<i32, BTreeMap<i32, GCodePosInfo>> = BTreeMap::new();
        // sometimes, the start line extrude was outside the edge of plate a little, this is allowed, so do not include into the
        // gcode_path_pos
        for mv in result.moves.iter().filter(|mv| mv.move_type == EMoveType::Extrude && mv.extrusion_role != ExtrusionRole::Custom) {
            let info = gcode_path_pos.entry(mv.object_label_id).or_default().entry(mv.extruder_id as i32).or_default();
            let cp = compare_pos(mv);
            info.pos.push(to_2d(&cp));
            info.max_print_z = info.max_print_z.max(if machine_frame_active { cp.z as f32 } else { mv.print_z });
        }

        let mut valid = true;
        let plate_offset = point_from_f64(scale(self.m_x_offset), scale(self.m_y_offset));
        let plate_printable_poly = Polygon::new_scale(plate_printable_area);
        // when this is used, the printable area config was missing, something wrong
        let plate_printable_bbox = (plate_printable_poly.points.len() >= 3).then(|| {
            let mut bbox = BoundingBox::new_from_points_slice(&plate_printable_poly.points);
            bbox.translate(plate_offset.x as f64, plate_offset.y as f64);
            bbox.offset(scale(2.0)); // Expand the range to provide a tolerance
            bbox
        });

        let unprintable_bboxes: Vec<BoundingBox> = 
            unprintable_areas.iter().map(|polys| BoundingBox::new_from_points_slice(&polys.iter().flat_map(|poly| poly.points.iter().copied()).collect::<Vec<_>>())).collect();
        // Bit i is set when the path's box reaches extruder i's unprintable region. An area inset on two
        // adjacent sides or more leaves an L-, U- or frame-shaped region with a bed-sized bounding box, so
        // the region's box only pre-filters. The path's box is grown so edge contact still counts and a
        // straight path still has an area, then moved off the plate into the regions' bed coordinates.
        let unprintable_extruders = |path_bbox: &BoundingBox| -> u64 {
            let mut bbox = path_bbox.inflated(scaled_epsilon());
            bbox.translate(-plate_offset.x as f64, -plate_offset.y as f64);
            (0..unprintable_areas.len())
                .filter(|&i| {
                    !unprintable_areas[i].is_empty()
                        && unprintable_bboxes[i].overlap(&bbox)
                        && !intersection(&unprintable_areas[i][..], std::slice::from_ref(&bbox.polygon())).is_empty()
                })
                .fold(0, |mask, i| mask | 1 << i)
        };

        for (&object_label_id, path_pos) in &gcode_path_pos {
            for (&filament_id, info) in path_pos {
                // A filament map entry of 0 names no extruder, and the errors below are listed under the
                // filament's extruder, so leave that filament unchecked.
                let Some(extruder_id) = filament_map.get(filament_id as usize).and_then(|&extruder| usize::try_from(extruder - 1).ok()) else { continue };
                let bbox = BoundingBox::new_from_points_slice(&info.pos);
                let error = (filament_id, object_label_id);
                let check = &mut result.gcode_check_result;
                // out of the bed area
                if plate_printable_bbox.is_some_and(|plate| !plate.contains_bb(&bbox)) {
                    check.error_code |= 1 << 2;
                    check.print_area_error_infos.entry(extruder_id as i32).or_default().push(error);
                    valid = false;
                }
                // Over height. The Z of a belt print grows with the travel of the belt, while the printable height is the
                // clearance above it.
                if !self.m_belt_printer && info.max_print_z as f64 > plate_printable_height {
                    check.error_code |= 1 << 3;
                    check.print_height_error_infos.entry(extruder_id as i32).or_default().push(error);
                    valid = false;
                }

                // in multi extruder condition
                if extruder_size > 1 {
                    let unprintable_mask = unprintable_extruders(&bbox);
                    let limit = &mut result.limit_filament_maps[filament_id as usize];
                    // check printable area
                    if extruder_id < unprintable_areas.len() && unprintable_mask & 1 << extruder_id != 0 {
                        check.error_code |= 1;
                        check.print_area_error_infos.entry(extruder_id as i32).or_default().push(error);
                        valid = false;
                    }
                    // check printable height
                    if !self.m_belt_printer && printable_heights.get(extruder_id).is_some_and(|&height| info.max_print_z as f64 > height) {
                        check.error_code |= 1 << 1;
                        check.print_height_error_infos.entry(extruder_id as i32).or_default().push(error);
                        *limit |= 1 << extruder_id;
                        valid = false;
                    }
                    *limit |= unprintable_mask as i32;
                }
            }
        }

        // apply unprintable filament type result
        for (extruder_id, filament_ids) in unprintable_filament_types.iter().enumerate() {
            for &filament_id in filament_ids {
                if let Some(limit) = result.limit_filament_maps.get_mut(filament_id as usize) {
                    *limit |= 1 << extruder_id;
                }
            }
        }
        valid
    }
}
