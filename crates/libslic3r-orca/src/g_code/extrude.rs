//! GCode.cpp:8422-9135 and 9195-10407: layer changes and the extrusion of loops, paths, infill and support.

use super::pellet_routing::{pellet_wall_start, pellet_walls};
use super::{role_number, role_to_string, ETags, ExportResult, GCode, Thrown};
use libslic3r_snapmaker::config_access::ConfigAccess;
use crate::extruder::{cpp_max, cpp_min};
use crate::extrusion_entity::extrusion_loop_sloped;
use crate::g_code_writer::{full_gcode_comment, GCodeFormatter};
use crate::gcode::extrusion_processor::ProcessedPoint;
use crate::gcode::wipe_path_helpers::{offset_wipe_path_toward_support, wipe_offset_direction, wipe_on_loops_destination, WipeInwardSupport};
use crate::pellet_single_path::is_single_path;
use crate::print::region_config;
use crate::print_config::enums::{ArcFittingMode, GCodeFlavor, InfillPattern, WallDirection};
use crate::shortest_path::chain_and_reorder_extrusion_entities;
use libslic3r::aabb_tree_lines::LinesDistancer;
use libslic3r::arc_fitter::EMovePathType;
use libslic3r::circle::ArcDirection;
use libslic3r::config::{ConfigBase, ConfigEnum, ConfigOptionFloat, ConfigOptionInt, ConfigOptionString, DynamicConfig};
use libslic3r::faithful_gate;
use libslic3r::extrusion_entity::{
    is_bridge, is_infill, is_perimeter, is_support, is_top_surface, ExtrusionEntity, ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionLoop, ExtrusionLoopRole,
    ExtrusionMultiPath, ExtrusionPath, ExtrusionPathSloped, ExtrusionRole,
};
use libslic3r::g_code_writer::format_g;
use libslic3r::geometry::{Line, Point, Polyline, Vec2d, Vec3d};
use libslic3r::libslic3r::{lerp, scaled_epsilon, scaling_factor, EPSILON};
use libslic3r::print_config::enums::{SupportType, WallSequence};
use std::f64::consts::PI;

/// PrintConfig.hpp:184 `enum class SeamScarfType`
const SEAM_SCARF_EXTERNAL: i32 = 1;
const SEAM_SCARF_ALL: i32 = 2;

/// libslic3r.h:94 `SMALL_PERIMETER_LENGTH`
fn small_perimeter_length(length: f64) -> f64 {
    length / scaling_factor() * 2.0 * PI
}

/// PrintConfig.hpp `enum OverhangFanThreshold`
const OVERHANG_THRESHOLD_NONE: i32 = 0;

/// GCode.hpp:450-463 `struct ObjectByExtruder::Island::Region`
#[derive(Default, Clone)]
pub struct Region<'a> {
    /// Non-owned references to LayerRegion::perimeters::entities
    pub perimeters: Vec<&'a ExtrusionEntityType>,
    /// Non-owned references to LayerRegion::fills::entities
    pub infills: Vec<&'a ExtrusionEntityType>,
    /// Is there any extrusion override of an object's copy? (WipingExtrusions)
    pub infills_overrides: Vec<Option<std::rc::Rc<Vec<i32>>>>,
    pub perimeters_overrides: Vec<Option<std::rc::Rc<Vec<i32>>>>,
}

/// `ExtrusionEntity::role()`
pub(crate) fn entity_role(entity: &ExtrusionEntityType) -> ExtrusionRole {
    match entity {
        ExtrusionEntityType::Path(path) => path.role,
        ExtrusionEntityType::MultiPath(multipath) => multipath.role(),
        ExtrusionEntityType::Loop(extrusion_loop) => extrusion_loop.role(),
        ExtrusionEntityType::Collection(collection) => collection.role(),
    }
}

/// ExtrusionEntity.hpp `collect_points` of the entity classes
pub(crate) fn collect_points(entity: &ExtrusionEntityType, dst: &mut Vec<Point>) {
    match entity {
        ExtrusionEntityType::Path(path) => dst.extend_from_slice(path.polyline.points()),
        ExtrusionEntityType::MultiPath(multi) => multi.paths.iter().for_each(|path| dst.extend_from_slice(path.polyline.points())),
        ExtrusionEntityType::Loop(l) => l.paths.iter().for_each(|path| dst.extend_from_slice(path.polyline.points())),
        ExtrusionEntityType::Collection(collection) => collection.entities.iter().for_each(|e| collect_points(e, dst)),
    }
}

/// `ExtrusionEntity::as_polyline()`
fn entity_as_polyline(entity: &ExtrusionEntityType) -> ExportResult<Polyline> {
    Ok(match entity {
        ExtrusionEntityType::Path(path) => ExtrusionEntity::as_polyline(path),
        ExtrusionEntityType::MultiPath(multipath) => ExtrusionEntity::as_polyline(multipath),
        ExtrusionEntityType::Loop(extrusion_loop) => ExtrusionEntity::as_polyline(extrusion_loop),
        // ExtrusionEntityCollection.hpp:155-158
        ExtrusionEntityType::Collection(_) => return Err("Calling as_polyline() on a ExtrusionEntityCollection".into()),
    })
}

impl<'a> GCode<'a> {
    /// GCode.cpp:8422-8433
    pub(super) fn set_extruders(&mut self, extruder_ids: &[u32]) {
        self.m_writer.set_extruders(extruder_ids.to_vec());

        // enable wipe path generation if any extruder has wipe enabled
        self.m_wipe.enable = extruder_ids.iter().any(|&id| self.m_config.bool_at("wipe", id as usize));
    }

    /// GCode.cpp:8482-8493
    pub(super) fn preamble(&mut self) -> String {
        let gcode = self.m_writer.preamble();

        /*  Perform a *silent* move to z_offset: we need this to initialize the Z
            position of our writer object so that any initial lift taking place
            before the first layer change will raise the extruder from the correct
            initial Z instead of 0.  */
        self.m_writer.travel_to_z(self.m_config.float("z_offset"), "", false);

        gcode
    }

    /// GCode.cpp:8496-8527. called by GCode::process_layer()
    pub(super) fn change_layer(&mut self, print_z: f64) -> String {
        let mut gcode = String::new();
        if self.m_layer_count > 0 {
            // Increment a progress bar indicator.
            self.m_layer_index += 1;
            gcode += &self.m_writer.update_progress(self.m_layer_index as u32, self.m_layer_count, false);
        }
        // BBS
        let z = print_z + self.m_config.float("z_offset"); // in unscaled coordinates
        if self.filament_bool("retract_when_changing_layer") && self.m_writer.will_move_z(z) {
            let lift_type = self.layer_change_lift_type();
            gcode += &self.retract(false, false, lift_type, false, ExtrusionRole::None);
        }

        self.m_writer.add_object_change_labels(&mut gcode);

        if self.m_spiral_vase.is_some() {
            // BBS: force to normal lift immediately in spiral vase mode
            let comment = format!("move to next layer ({})", self.m_layer_index);
            gcode += &self.m_writer.travel_to_z(z, &comment, false);
        }

        self.m_need_change_layer_lift_z = true;

        self.m_nominal_z = z;
        let position = self.m_writer.get_position();
        self.m_writer.set_position(Vec3d::new(position.x, position.y, z));

        // forget last wiping path as wiping after raising Z is pointless
        // BBS. Dont forget wiping path to reduce stringing.
        gcode
    }

    /// Orca: Adaptive PA: calculate average mm3_per_mm value over the length of the loop.
    /// This is used for adaptive PA
    fn average_multi_flow_segment_path(&mut self, paths: &[ExtrusionPath]) {
        self.m_multi_flow_segment_path_pa_set = false; // always emit PA on the first path of the loop
        self.m_multi_flow_segment_path_average_mm3_per_mm = 0.0;
        let mut weighted_sum_mm3_per_mm = 0.0;
        let mut total_multipath_length = 0.0;
        for path in paths {
            if !path.is_force_no_extrusion() {
                let path_length = path.length() * scaling_factor(); // path length in mm
                weighted_sum_mm3_per_mm = path.mm3_per_mm.mul_add(path_length, weighted_sum_mm3_per_mm);
                total_multipath_length += path_length;
            }
        }
        if total_multipath_length > 0.0 {
            self.m_multi_flow_segment_path_average_mm3_per_mm = weighted_sum_mm3_per_mm / total_multipath_length;
        }
    }

    /// GCode.cpp:8555-8868
    ///
    /// The C++ also adds the seam gap and the scarf to the statistics the app's preview shows.
    pub(super) fn extrude_loop(
        &mut self,
        mut extrusion_loop: ExtrusionLoop,
        description: &str,
        speed: f64,
        region_perimeters: &[&ExtrusionEntityType],
        start_point: Option<Point>,
        wipe_support: Option<&WipeInwardSupport>,
    ) -> ExportResult<String> {
        // get a copy; don't modify the orientation of the original loop object otherwise
        // next copies (if any) would not detect the correct orientation

        let is_hole = extrusion_loop.loop_role().contains(ExtrusionLoopRole::PERIMETER_HOLE);
        let spiral_mode = self.m_config.boolean("spiral_mode");

        if spiral_mode && !is_hole {
            // if spiral vase, we have to ensure that all contour are in the same orientation.
            if self.m_config.int("wall_direction") == WallDirection::CounterClockwise as i32 {
                extrusion_loop.make_counter_clockwise();
            } else {
                extrusion_loop.make_clockwise();
            }
        }

        // find the point of the loop that is closest to the current extruder position
        // or randomize if requested;
        // or, if `start_point` is specified, start the loop at point closest to it
        let last_pos = start_point.unwrap_or_else(|| self.last_pos());
        let mut seam_overhang = f32::MIN;
        match self.m_layer {
            Some(layer) if start_point.is_none() && !spiral_mode && description == "perimeter" => {
                let object = &self.print.objects()[self.m_layer_object_idx];
                self.m_seam_placer.place_seam(object, self.m_layer_object_idx, layer, &mut extrusion_loop, last_pos, &mut seam_overhang);
            }
            // Pellet printers (GingerSlicer): the wall ends where the infill starts, so nothing is travelled between.
            _ => extrusion_loop.split_at(&last_pos, false, 0.001 / scaling_factor()),
        }

        let extruder_id = self.cur_extruder_index();
        let seam_scarf_type = self.m_config.int("seam_slope_type");
        let mut enable_seam_slope = ((seam_scarf_type == SEAM_SCARF_EXTERNAL && !is_hole) || seam_scarf_type == SEAM_SCARF_ALL)
            && !spiral_mode
            && (extrusion_loop.role() == ExtrusionRole::ExternalPerimeter
                || (extrusion_loop.role() == ExtrusionRole::Perimeter && self.m_config.boolean("seam_slope_inner_walls")))
            && self.layer_id() > 0
            // The scarf starts one layer height below the layer, on a tilted belt a step backwards along the belt.
            && !self.is_belt();
        let nozzle_diameter = self.m_config.float_at("nozzle_diameter", extruder_id);
        let seam_slope_conditional = self.m_config.boolean("seam_slope_conditional");
        if enable_seam_slope && seam_slope_conditional {
            // `ExtrusionLoop::is_smooth`
            enable_seam_slope = extrusion_loop.check_seam_point_angle(self.m_config.int("scarf_angle_threshold") as f64 * PI / 180.0, nozzle_diameter);
        }

        let scarf_overhang_threshold = self.m_config.float("scarf_overhang_threshold");
        if enable_seam_slope && seam_slope_conditional && scarf_overhang_threshold > 0.0 {
            let key = if extrusion_loop.role() == ExtrusionRole::ExternalPerimeter { "outer_wall_line_width" } else { "inner_wall_line_width" };
            let line_width = self.m_config.float_or_percent(key).get_abs_value(nozzle_diameter);
            enable_seam_slope = (seam_overhang as f64) < scarf_overhang_threshold * 0.01_f32 as f64 * line_width;
        }

        // clip the path to avoid the extruder to get exactly on the first point of the loop;
        // if polyline was shorter than the clipping distance we'd get a null polyline, so
        // we discard it in that case
        let seam_gap = self.m_config.float_or_percent("seam_gap").get_abs_value(nozzle_diameter) / scaling_factor();
        let clip_length = if self.m_enable_loop_clipping && !enable_seam_slope { seam_gap } else { 0.0 };

        // get paths
        let mut paths: Vec<ExtrusionPath> = Vec::new();
        extrusion_loop.clip_end(clip_length, &mut paths);
        if paths.is_empty() {
            return Ok(String::new());
        }

        // SoftFever: check loop lenght for small perimeter.
        let mut small_peri_speed = -1.0;
        if speed == -1.0 && extrusion_loop.length() <= small_perimeter_length(self.nozzle_float("small_perimeter_threshold")) {
            let nozzle = self.nozzle_column();
            let small_perimeter_speed = self.m_config.float_or_percent_at("small_perimeter_speed", nozzle);
            let outer_wall_speed = self.nozzle_float("outer_wall_speed");
            small_peri_speed = if small_perimeter_speed.value == 0.0 { outer_wall_speed * 0.5 } else { small_perimeter_speed.get_abs_value(outer_wall_speed) };
        }

        // extrude along the path
        let mut gcode = String::new();

        // Orca:
        // Port of "wipe inside before extruding an external perimeter" feature from super slicer
        // If region perimeters size not greater than or equal to 2, then skip the wipe inside move as we will extrude in mid air
        // as no neighbouring perimeter exists. If an internal perimeter exists, we should find 2 perimeters touching the de-retraction point
        // 1 - the currently printed external perimeter and 2 - the neighbouring internal perimeter.
        if self.m_config.boolean("wipe_before_external_loop")
            && paths[0].size() > 1
            && paths[paths.len() - 1].size() > 1
            && paths[0].role == ExtrusionRole::ExternalPerimeter
            && region_perimeters.len() > 1
        {
            gcode += &self.wipe_inside_before_external_loop(&extrusion_loop, is_hole, &paths, nozzle_diameter, speed, region_perimeters)?;
        }

        let speed_for_path = |path: &ExtrusionPath| {
            // don't apply small perimeter setting for overhangs/bridges/non-perimeters
            let is_small_peri = is_perimeter(path.role) && !is_bridge(path.role) && small_peri_speed > 0.0;
            if is_small_peri {
                small_peri_speed
            } else {
                speed
            }
        };

        self.average_multi_flow_segment_path(&paths);

        if !enable_seam_slope {
            for path in &paths {
                gcode += &self._extrude(path, None, description, speed_for_path(path))?;
                // Orca: Adaptive PA - dont adapt PA after the first pultipath extrusion is completed
                // as we have already set the PA value to the average flow over the totality of the path
                // in the first extrude move
                // TODO: testing is needed with slope seams and adaptive PA.
                self.m_multi_flow_segment_path_pa_set = true;
            }
        } else {
            // Create seam slope
            let seam_slope_start_height = self.m_config.float_or_percent("seam_slope_start_height");
            let mut start_slope_ratio = if seam_slope_start_height.percent {
                seam_slope_start_height.value / 100.0
            } else {
                // Get the ratio against current layer height
                let h = paths[0].height as f32 as f64;
                seam_slope_start_height.value / h
            };
            if start_slope_ratio >= 1.0 {
                start_slope_ratio = 0.99;
            }

            let mut loop_length = 0.0;
            for path in &paths {
                loop_length = path.length().mul_add(scaling_factor(), loop_length); // the C++ compiles the sum fused
            }

            let slope_entire_loop = self.m_config.boolean("seam_slope_entire_loop");
            let slope_min_length = if slope_entire_loop { loop_length } else { cpp_min(self.m_config.float("seam_slope_min_length"), loop_length) };
            let slope_steps = self.m_config.int("seam_slope_steps");
            let slope_max_segment_length = slope_min_length / slope_steps as f64 / scaling_factor();

            // Calculate the sloped loop
            let mut new_loop =
                extrusion_loop_sloped(&mut paths, seam_gap, slope_min_length, slope_max_segment_length, start_slope_ratio, extrusion_loop.loop_role());
            new_loop.clip_slope(seam_gap, false);

            // Then extrude it. ExtrusionEntity.cpp:527-544 `get_all_paths`
            let sloped = |path: &'_ ExtrusionPathSloped| (path.path.clone(), Some(path.clone()));
            let all_paths: Vec<(ExtrusionPath, Option<ExtrusionPathSloped>)> = (new_loop.starts.iter().map(sloped))
                .chain(new_loop.base.paths.iter().map(|path| (path.clone(), None)))
                .chain(new_loop.ends.iter().map(sloped))
                .collect();
            for (path, slope) in &all_paths {
                gcode += &self._extrude(path, slope.as_ref(), description, speed_for_path(path))?;
                // Orca: Adaptive PA - dont adapt PA after the first pultipath extrusion is completed
                // as we have already set the PA value to the average flow over the totality of the path
                // in the first extrude move
                self.m_multi_flow_segment_path_pa_set = true;
            }

            // Fix path for wipe
            if !new_loop.ends.is_empty() {
                // The start slope part is ignored as it overlaps with the end part
                paths = new_loop.base.paths;
                paths.extend(new_loop.ends.into_iter().map(|path| path.path));
            }
        }

        // Orca: share the post-extrusion nozzle position between wipe_inward and wipe_on_loops.
        let is_ccw = extrusion_loop.is_counter_clockwise();

        let (front, back) = (&paths[0], &paths[paths.len() - 1]);
        let wipe_on_loops_dest = if self.m_config.boolean("wipe_on_loops")
            && back.role == ExtrusionRole::ExternalPerimeter
            && self.m_layer.is_some()
            && self.m_config.int("wall_loops") > 1
            && front.polyline.points.len() >= 2
            && back.polyline.points.len() >= 2
        {
            wipe_on_loops_destination(&paths, nozzle_diameter / scaling_factor(), is_ccw, is_hole)
        } else {
            None
        };

        // Orca: store loop paths in print order because inward offsets use this orientation.
        if self.m_wipe.enable && self.filament_bool("wipe") {
            self.m_wipe.update_path(&paths, false);

            if let Some(wipe_support) = wipe_support {
                let inward_path = self.inward_wipe_path(&paths, wipe_support, wipe_on_loops_dest, is_ccw, is_hole, nozzle_diameter);
                if let Some(inward_path) = inward_path {
                    // Only the stored geometry changes. Like the regular wipe, the path
                    // runs when travel planning retracts and is skipped on short travels.
                    self.m_wipe.path = inward_path;
                }
            }
        }

        // Orca: make the configured inward move before leaving the loop.
        if let Some(destination) = wipe_on_loops_dest {
            gcode += &self.m_writer.extrude_to_xy(self.point_to_gcode(destination), 0.0, "move inwards before travel", true);
            self.set_last_pos(destination);
        }

        Ok(gcode)
    }

    /// GCode.cpp:8811-8862, of `extrude_loop`: the stored wipe path of an external wall, moved onto the material beside it.
    fn inward_wipe_path(
        &self,
        paths: &[ExtrusionPath],
        wipe_support: &WipeInwardSupport,
        wipe_on_loops_dest: Option<Point>,
        is_ccw: bool,
        is_hole: bool,
        nozzle_diameter: f64,
    ) -> Option<Polyline> {
        // A loop's role is its first path's role. An overhanging start must
        // not hide ordinary external-wall segments elsewhere in the loop.
        let external_path = paths.iter().find(|path| path.role == ExtrusionRole::ExternalPerimeter)?;
        // Orca: loop wipe paths retain print direction. Their material side is
        // therefore left for CCW contours and right for CW contours, with the
        // result inverted for holes. Only external perimeters are eligible.
        let wipe_inward_distance = self.m_config.float_or_percent("wipe_inward_distance");
        if !self.m_config.boolean("wipe_inward")
            || !(wipe_inward_distance.value > 0.0)
            || wipe_support.inner_lines.is_empty()
            || self.m_wipe.path.points.len() < 2
        {
            return None;
        }
        // Orca: use the actual extrusion width of the external wall, not the config
        // value — outer_wall_line_width=0 (Auto) would make get_abs_value
        // return 0 and silently disable the feature, and Arachne may produce
        // a different width than the config default. An overhanging start
        // may have another width, so it does not set the offset.
        let outer_wall_line_width = external_path.width as f32 as f64;
        let requested_offset = wipe_inward_distance.get_abs_value(outer_wall_line_width);
        // Outer/Inner and sandwich order print the adjacent inner wall after
        // this one. Only the outer bead's own inner half is available for wiping now.
        let max_offset = outer_wall_line_width * if self.prints_inner_walls_first() { 1.0 } else { 0.5 };
        let offset_dist = cpp_min(requested_offset, max_offset) / scaling_factor();
        if !(offset_dist > scaled_epsilon()) {
            return None;
        }
        let seam_start = paths[0].first_point();
        let seam_end = paths[paths.len() - 1].last_point();
        // Orca: a configured wall count does not guarantee that Arachne
        // generated an adjacent wall for this particular loop. Inner walls
        // determine the material side; with Outer/Inner and sandwich order
        // they include walls printed later. Only printed walls validate
        // the executable wipe path.
        offset_wipe_path_toward_support(
            &self.m_wipe.path,
            seam_start,
            seam_end,
            wipe_on_loops_dest.unwrap_or(seam_end),
            wipe_offset_direction(is_ccw, is_hole),
            offset_dist,
            self.filament_float("wipe_distance") / scaling_factor(),
            &wipe_support.inner_lines,
            &wipe_support.printed_lines,
            &self.m_wipe.path.lines(),
            cpp_max(nozzle_diameter, outer_wall_line_width) / scaling_factor(),
        )
    }

    /// `m_config.wall_sequence == WallSequence::InnerOuter`
    fn prints_inner_walls_first(&self) -> bool {
        self.m_config.int("wall_sequence") == WallSequence::InnerOuter as i32
    }

    /// GCode.cpp:8645-8715
    fn wipe_inside_before_external_loop(
        &mut self,
        extrusion_loop: &ExtrusionLoop,
        is_hole_loop: bool,
        paths: &[ExtrusionPath],
        nozzle_diam: f64,
        speed: f64,
        region_perimeters: &[&ExtrusionEntityType],
    ) -> ExportResult<String> {
        let is_full_loop_ccw = extrusion_loop.polygon().is_counter_clockwise();

        // note: previous & next are inverted to extrude "in the opposite direction, and we are "rewinding"
        let back = &paths[paths.len() - 1].polyline.points;
        let previous_point = paths[0].polyline.points[1];
        let current_point = paths[0].polyline.points[0];
        let mut next_point = back[back.len() - 1];

        // can happen if seam_gap is null
        if next_point == current_point {
            next_point = back[back.len() - 2];
        }

        let mut a = next_point; // second point
        let mut b = previous_point; // second to last point
        let outwards = if is_hole_loop { !is_full_loop_ccw } else { is_full_loop_ccw };
        if outwards {
            // swap points
            std::mem::swap(&mut a, &mut b);
        }

        let mut angle = current_point.ccw_angle(&a, &b) / 3.0;

        // turn outwards if contour, turn inwwards if hole
        if outwards {
            angle *= -1.0;
        }

        let current_pos = Vec2d::new(current_point.x as f64, current_point.y as f64);
        let vec_dist = Vec2d::new(next_point.x as f64 - current_pos.x, next_point.y as f64 - current_pos.y);
        let vec_norm = (vec_dist.x * vec_dist.x + vec_dist.y * vec_dist.y).sqrt();
        // Offset distance is the minimum between half the nozzle diameter or half the line width for the upcomming perimeter
        // This is to mimimize potential instances where the de-retraction is performed on top of a neighbouring
        // thin perimeter due to arachne reducing line width.
        // `scaled(v)` without a type gives coord_t: the quotient is truncated
        let scaled = |v: f64| (v / scaling_factor()) as i64 as f64;
        let dist = cpp_min(scaled(nozzle_diam) * 0.5, scaled(paths[0].width as f32 as f64) * 0.5);

        // FIXME Hiding the seams will not work nicely for very densely discretized contours!
        let ratio = 2.0 * dist / vec_norm;
        let pt = Point::new((current_pos.x + vec_dist.x * ratio) as i64, (current_pos.y + vec_dist.y * ratio) as i64).rotate_around_fast_round_up(angle, current_point);

        // Search region perimeters for lines that are touching the de-retraction point.
        // If an internal perimeter exists, we should find 2 perimeters touching the de-retraction point
        // 1: the currently printed external perimeter and 2: the neighbouring internal perimeter.
        let mut discovered_touching_lines = 0;
        for ee in region_perimeters {
            let potential_touching_line = entity_as_polyline(ee)?;
            let distancer = LinesDistancer::new(potential_touching_line.lines());
            if !distancer.all_lines_in_radius(pt, nozzle_diam / scaling_factor()).is_empty() {
                discovered_touching_lines += 1;
                if discovered_touching_lines > 1 {
                    break; // found 2 touching lines. End the search early.
                }
            }
        }
        // found 2 perimeters touching the de-retraction point. Its safe to deretract as the point will be
        // inside the model
        if discovered_touching_lines <= 1 {
            return Ok(String::new());
        }
        // use extrude instead of travel_to_xy to trigger the unretract
        let mut fake_path_wipe = ExtrusionPath::from_polyline_and(Polyline::from_points(vec![pt, current_point]), &paths[0]);
        fake_path_wipe.set_force_no_extrusion(true);
        fake_path_wipe.mm3_per_mm = 0.0;
        // `ExtrusionPath(const Polyline3 &polyline, const ExtrusionPath &rhs)` (ExtrusionEntity.hpp:214) takes
        // `z_contoured` from the first path, and a contoured path writes its E word (GCode.cpp:10137).
        if paths[0].polyline.has_heights() && faithful_gate("Z_CONTOURED_WIPE") {
            fake_path_wipe.polyline.heights = vec![0; 2];
        }
        self.extrude_path(fake_path_wipe, "move inwards before retraction/seam", speed)
    }

    /// GCode.cpp:8870-8904
    pub(super) fn extrude_multi_path(&mut self, multipath: &ExtrusionMultiPath, description: &str, speed: f64) -> ExportResult<String> {
        // extrude along the path
        let mut gcode = String::new();

        self.average_multi_flow_segment_path(&multipath.paths);

        for path in &multipath.paths {
            gcode += &self._extrude(path, None, description, speed)?;
            // Orca: Adaptive PA - dont adapt PA after the first pultipath extrusion is completed
            // as we have already set the PA value to the average flow over the totality of the path
            // in the first extrude move.
            self.m_multi_flow_segment_path_pa_set = true;
        }

        // Orca: multipath wipes retrace the extrusion in reverse order.
        if self.m_wipe.enable && self.filament_bool("wipe") {
            self.m_wipe.update_path(&multipath.paths, true);
        }

        Ok(gcode)
    }

    /// GCode.cpp:8906-8922
    pub(super) fn extrude_entity(
        &mut self,
        entity: &ExtrusionEntityType,
        description: &str,
        speed: f64,
        region_perimeters: &[&ExtrusionEntityType],
        wipe_support: Option<&WipeInwardSupport>,
        start_point: Option<Point>,
    ) -> ExportResult<String> {
        match entity {
            ExtrusionEntityType::Path(path) => self.extrude_path(path.clone(), description, speed),
            ExtrusionEntityType::MultiPath(multipath) => self.extrude_multi_path(multipath, description, speed),
            ExtrusionEntityType::Loop(extrusion_loop) => {
                self.extrude_loop(extrusion_loop.clone(), description, speed, region_perimeters, start_point, wipe_support)
            },
            ExtrusionEntityType::Collection(_) => Err(Thrown::invalid_argument("Invalid argument supplied to extrude()".to_string())),
        }
    }

    /// GCode.cpp:8924-8950
    pub(super) fn extrude_path(&mut self, path: ExtrusionPath, description: &str, speed: f64) -> ExportResult<String> {
        // Orca: Reset average multipath flow as this is a single line, single extrude volumetric speed path
        self.m_multi_flow_segment_path_pa_set = false;
        self.m_multi_flow_segment_path_average_mm3_per_mm = 0.0;
        let gcode = self._extrude(&path, None, description, speed)?;
        if self.m_wipe.enable && self.filament_bool("wipe") {
            self.m_wipe.reset_path();
            let support_type = self.m_config.int("support_type");
            let is_tree = support_type == SupportType::StTreeAuto as i32 || support_type == SupportType::StTree as i32;
            let is_support_role = is_support(path.role);
            self.m_wipe.path = Polyline::from_points(path.polyline.points);
            if is_tree && is_support_role {
                let scaled_0_2 = 0.2 / scaling_factor();
                let wipe_path = &mut self.m_wipe.path;
                let last_point = wipe_path.last_point();
                let distance_to_last = |a: Point| Line { a, b: last_point }.length();
                if distance_to_last(wipe_path.first_point()) > scaled_0_2 {
                    let mut min_dist = scaled_0_2;
                    let mut i = 0;
                    while i < wipe_path.points.len() {
                        let dist = distance_to_last(wipe_path.points[i]);
                        if dist < min_dist {
                            min_dist = dist;
                        }
                        if min_dist < scaled_0_2 && dist > min_dist {
                            break;
                        }
                        i += 1;
                    }
                    *wipe_path = Polyline::from_points(wipe_path.points[i - 1..].to_vec());
                }
            } else {
                self.m_wipe.path.reverse();
            }
        }

        Ok(gcode)
    }

    /// GCode.cpp:8953-9010. Extrude perimeters: Decide where to put seams (hide or align seams).
    pub(super) fn extrude_perimeters(&mut self, by_region: &[Region<'_>], is_first_layer: bool, is_infill_first: bool, unsupported_loops_only: bool, next_island: Option<Point>) -> ExportResult<String> {
        let mut gcode = String::new();
        for (region_id, region) in by_region.iter().enumerate() {
            if region.perimeters.is_empty() {
                continue;
            }
            self.m_config.apply(region_config(self.print.get_print_region(region_id)), false).map_err(|e| e.to_string())?;
            // BBS: for first layer, we always print wall firstly to get better bed adhesive force
            // This behaviour is same with cura
            let should_print = if is_first_layer { !is_infill_first } else { self.m_config.boolean("is_infill_first") == is_infill_first };
            if !should_print {
                continue;
            }

            // Build the printed prefix once in emission order, scoped to this
            // region. Disabled or zero-length wipes need no support geometry.
            let mut wipe_support = None;
            if self.m_wipe.enable
                && self.filament_bool("wipe")
                && self.m_config.boolean("wipe_inward")
                && self.m_config.float_or_percent("wipe_inward_distance").value > 0.0
                && self.filament_float("wipe_distance") / scaling_factor() > scaled_epsilon()
            {
                wipe_support = Some(WipeInwardSupport::default());
            }

            // Outer/Inner and sandwich order print the adjacent inner wall after the
            // external wall. Its geometry still identifies the inward side and whether
            // the external wall has a neighbour, while the half-width limit in
            // extrude_loop() keeps the wipe on the outer bead.
            if let Some(wipe_support) = &mut wipe_support {
                if !self.prints_inner_walls_first() {
                    let mut all_walls = WipeInwardSupport::default();
                    for ee in &region.perimeters {
                        all_walls.append(ee, entity_as_polyline(ee)?.lines());
                    }
                    wipe_support.inner_lines = all_walls.inner_lines;
                    wipe_support.inner_lines_complete = true;
                }
            }

            // ORCA: loops flagged as extruded in mid air, out of reach of the layer below, are held back
            // for a second pass after the infill that anchors them. Infill already precedes infill first walls.
            let defer_unsupported = !is_infill_first;
            let waits_for_infill = |ee: &ExtrusionEntityType| matches!(ee, ExtrusionEntityType::Loop(extrusion_loop) if extrusion_loop.print_after_infill);

            // The deferred pass runs after the infill, so the loops the first pass emitted are
            // already down and belong in the prefix an inward wipe may land on.
            if let (Some(wipe_support), true) = (&mut wipe_support, defer_unsupported && unsupported_loops_only) {
                for ee in region.perimeters.iter().filter(|ee| !waits_for_infill(ee)) {
                    wipe_support.append(ee, entity_as_polyline(ee)?.lines());
                }
            }

            // Pellet printers (GingerSlicer): walls joined by ribs, each started where the least travel follows.
            if let Some(layer) = self.m_layer.filter(|_| is_single_path(&self.m_config, &self.m_config)) {
                let mut walls = pellet_walls(layer, &region.perimeters);
                walls.retain(|wall| !defer_unsupported || waits_for_infill(&wall.entity) == unsupported_loops_only);
                let infills = (!is_infill_first && !unsupported_loops_only).then_some(&region.infills[..]);
                for (i, wall) in walls.iter().enumerate() {
                    let start = pellet_wall_start(wall, i + 1 == walls.len(), self.last_pos(), infills, next_island);
                    gcode += &self.extrude_entity(&wall.entity, "perimeter", -1.0, &region.perimeters, wipe_support.as_ref(), Some(start))?;
                    if let Some(wipe_support) = &mut wipe_support {
                        wipe_support.append(&wall.entity, entity_as_polyline(&wall.entity)?.lines());
                    }
                }
                continue;
            }

            for ee in &region.perimeters {
                if defer_unsupported && waits_for_infill(ee) != unsupported_loops_only {
                    continue;
                }
                gcode += &self.extrude_entity(ee, "perimeter", -1.0, &region.perimeters, wipe_support.as_ref(), None)?;
                if let Some(wipe_support) = &mut wipe_support {
                    wipe_support.append(ee, entity_as_polyline(ee)?.lines());
                }
            }
        }
        Ok(gcode)
    }

    /// GCode.cpp:9012-9047. Chain the paths hierarchically by a greedy algorithm to minimize a travel distance.
    pub(super) fn extrude_infill(&mut self, by_region: &[Region<'_>], ironing: bool) -> ExportResult<String> {
        let mut gcode = String::new();
        let extrusion_name = if ironing { "ironing" } else { "infill" };
        for (region_id, region) in by_region.iter().enumerate() {
            let extrusions: Vec<&ExtrusionEntityType> =
                region.infills.iter().copied().filter(|ee| (entity_role(ee) == ExtrusionRole::Ironing) == ironing).collect();
            if extrusions.is_empty() {
                continue;
            }
            self.m_config.apply(region_config(self.print.get_print_region(region_id)), false).map_err(|e| e.to_string())?;
            if !ironing && is_single_path(&self.m_config, &self.m_config) {
                gcode += &self.extrude_infill_routed(&extrusions, extrusion_name)?;
                continue;
            }
            let mut extrusions: Vec<ExtrusionEntityType> = extrusions.into_iter().cloned().collect();
            chain_and_reorder_extrusion_entities(&mut extrusions, &self.m_last_pos);
            for fill in extrusions {
                if let ExtrusionEntityType::Collection(eec) = fill {
                    let mut entities = eec.entities;
                    if !eec.no_sort {
                        chain_and_reorder_extrusion_entities(&mut entities, &self.m_last_pos);
                    }
                    for ee in &entities {
                        gcode += &self.extrude_entity(ee, extrusion_name, -1.0, &[], None, None)?;
                    }
                } else {
                    gcode += &self.extrude_entity(&fill, extrusion_name, -1.0, &[], None, None)?;
                }
            }
        }
        Ok(gcode)
    }

    /// GCode.cpp:9058-9074, the function `speed_for_path` of `extrude_support`.
    fn support_speed_for_path(&self, length: f64, role: ExtrusionRole) -> f64 {
        const DEFAULT_SPEED: f64 = -1.0;
        if !is_support(role) || length > small_perimeter_length(self.nozzle_float("small_support_perimeter_threshold")) {
            return DEFAULT_SPEED;
        }

        let base_speed = self.nozzle_float(if role == ExtrusionRole::SupportMaterialInterface { "support_interface_speed" } else { "support_speed" });

        let small_support_perimeter_speed = self.m_config.float_or_percent_at("small_support_perimeter_speed", self.nozzle_column());
        let small_perimeter_speed =
            if small_support_perimeter_speed.value == 0.0 { base_speed * 0.5 } else { small_support_perimeter_speed.get_abs_value(base_speed) };

        if small_perimeter_speed > 0.0 {
            small_perimeter_speed
        } else {
            DEFAULT_SPEED
        }
    }

    /// GCode.cpp:9049-9135
    pub(super) fn extrude_support(&mut self, support_fills: &ExtrusionEntityCollection, support_extrusion_role: ExtrusionRole) -> ExportResult<String> {
        // Supports are removed after printing and gain nothing from high precision G-code but a larger file, so they are
        // written with the standard precision, as the wipe tower is. Support ironing keeps it, as it smooths the surface
        // the object is printed on.
        let was_standard_precision = self.m_writer.force_standard_precision(support_extrusion_role != ExtrusionRole::Ironing);
        let gcode = self.extrude_support_fills(support_fills, support_extrusion_role);
        self.m_writer.force_standard_precision(was_standard_precision);
        gcode
    }

    fn extrude_support_fills(&mut self, support_fills: &ExtrusionEntityCollection, support_extrusion_role: ExtrusionRole) -> ExportResult<String> {
        let mut gcode = String::new();
        let mut extrusions: Vec<ExtrusionEntityType> = support_fills
            .entities
            .iter()
            .filter(|ee| {
                let role = entity_role(ee);
                role == support_extrusion_role || (support_extrusion_role == ExtrusionRole::Mixed && role != ExtrusionRole::Ironing)
            })
            .cloned()
            .collect();
        if extrusions.is_empty() {
            return Ok(gcode);
        }

        // ORCA: Respect no_sort to preserve support base outline->fill order.
        if !support_fills.no_sort {
            chain_and_reorder_extrusion_entities(&mut extrusions, &self.m_last_pos);
        }

        for ee in &extrusions {
            let role = entity_role(ee);
            let label = match role {
                ExtrusionRole::SupportMaterial => "support material",
                ExtrusionRole::SupportMaterialInterface => "support material interface",
                ExtrusionRole::Ironing => "support ironing",
                _ => "support transition",
            };
            gcode += &match ee {
                ExtrusionEntityType::Path(path) => self.extrude_path(path.clone(), label, self.support_speed_for_path(path.length(), role))?,
                ExtrusionEntityType::MultiPath(multipath) => {
                    self.extrude_multi_path(multipath, label, self.support_speed_for_path(multipath.length(), role))?
                }
                ExtrusionEntityType::Loop(extrusion_loop) => {
                    self.extrude_loop(extrusion_loop.clone(), label, self.support_speed_for_path(extrusion_loop.length(), role), &[], None, None)?
                }
                ExtrusionEntityType::Collection(collection) => self.extrude_support(collection, support_extrusion_role)?,
            };
        }
        Ok(gcode)
    }

    /// GCode.cpp:9199-9216
    fn need_safc(&self, path: &ExtrusionPath) -> bool {
        if self.m_small_area_infill_flow_compensator.is_none() || !self.m_config.boolean("small_area_infill_flow_compensation") {
            return false;
        }

        let supported = |key: &str| {
            let pattern = self.m_config.int(key);
            [InfillPattern::IpRectilinear, InfillPattern::IpAlignedRectilinear, InfillPattern::IpMonotonic, InfillPattern::IpMonotonicLine]
                .iter()
                .any(|supported| supported.to_int() == pattern)
        };
        (self.on_first_layer() && supported("bottom_surface_pattern"))
            || (path.role == ExtrusionRole::SolidInfill && supported("internal_solid_infill_pattern"))
            || (path.role == ExtrusionRole::TopSolidInfill && supported("top_surface_pattern"))
    }

    /// GCode.cpp:9218-9240
    fn calc_max_volumetric_speed(layer_height: f64, line_width: f64, coefficients: &str) -> f64 {
        let cs: Vec<f64> = coefficients.split(' ').filter_map(|token| token.trim().parse().ok()).collect();
        if cs.len() != 6 || cs.iter().all(|&v| v == 0.0) {
            return f64::MAX;
        }
        let (x, y) = (layer_height, line_width);
        // `cs[0] * x * x + cs[1] * y * y + cs[2] * x * y + cs[3] * x + cs[4] * y + cs[5]`, one expression of the C++, fused
        let res = (cs[0] * x).mul_add(x, cs[1] * y * y);
        let res = (cs[2] * x).mul_add(y, res);
        cs[4].mul_add(y, cs[3].mul_add(x, res)) + cs[5]
    }

    /// `nozzle_float` of an option that may be a percentage of `ratio_over`.
    fn nozzle_float_or_percent(&self, key: &str, ratio_over: f64) -> f64 {
        self.m_config.float_or_percent_at(key, self.nozzle_column()).get_abs_value(ratio_over)
    }

    /// The line that asks the post processor of adaptive pressure advance for a new value.
    fn pa_change_line(&self, role: ExtrusionRole, mm3_per_mm: f64, acceleration: u32, role_change: bool, overhang_perimeter: bool) -> String {
        format!(
            ";{}T{} MM3MM:{} ACCEL:{} BR:{} RC:{} OV:{}\n",
            self.tag(ETags::PaChange),
            // The PA settings and the PA_CHANGE tags use the filament config index of the filament's extruder variant
            self.get_filament_config_index(self.filament_id() as i32),
            format_g(mm3_per_mm, 6),
            acceleration,
            (role == ExtrusionRole::BridgeInfill || role == ExtrusionRole::OverhangPerimeter) as i32,
            role_change as i32,
            overhang_perimeter as i32
        )
    }

    /// GCode.cpp:9445-9511: the acceleration and the jerk of a path.
    fn acceleration_and_jerk(&self, role: ExtrusionRole, path_on_first_layer: bool) -> (u32, f64) {
        let mut acceleration_i = 0;
        let mut jerk = 0.0;
        // adjust acceleration
        let default_acceleration = self.nozzle_float("default_acceleration");
        if default_acceleration > 0.0 {
            let of_role = |applies: bool, key: &str, base: f64| if applies { self.nozzle_float_or_percent(key, base) } else { 0.0 };
            let outer_wall_acceleration = self.nozzle_float("outer_wall_acceleration");
            let bridge_acceleration = of_role(is_bridge(role), "bridge_acceleration", outer_wall_acceleration);
            let sparse_infill_acceleration = of_role(role == ExtrusionRole::InternalInfill, "sparse_infill_acceleration", default_acceleration);
            let internal_solid_infill_acceleration =
                of_role(role == ExtrusionRole::SolidInfill, "internal_solid_infill_acceleration", default_acceleration);
            let initial_layer_acceleration = self.nozzle_float("initial_layer_acceleration");
            let inner_wall_acceleration = self.nozzle_float("inner_wall_acceleration");
            let top_surface_acceleration = self.nozzle_float("top_surface_acceleration");
            let acceleration = if path_on_first_layer && initial_layer_acceleration > 0.0 {
                initial_layer_acceleration
            } else if bridge_acceleration > 0.0 {
                bridge_acceleration
            } else if sparse_infill_acceleration > 0.0 {
                sparse_infill_acceleration
            } else if internal_solid_infill_acceleration > 0.0 {
                internal_solid_infill_acceleration
            } else if outer_wall_acceleration > 0.0 && role == ExtrusionRole::ExternalPerimeter {
                outer_wall_acceleration
            } else if inner_wall_acceleration > 0.0 && role == ExtrusionRole::Perimeter {
                inner_wall_acceleration
            } else if top_surface_acceleration > 0.0 && is_top_surface(role) {
                top_surface_acceleration
            } else {
                default_acceleration
            };
            acceleration_i = (acceleration + 0.5).floor() as u32;
        }

        // adjust X Y jerk
        let default_jerk = self.nozzle_float("default_jerk");
        if default_jerk > 0.0 {
            let initial_layer_jerk = self.nozzle_float("initial_layer_jerk");
            let outer_wall_jerk = self.nozzle_float("outer_wall_jerk");
            let inner_wall_jerk = self.nozzle_float("inner_wall_jerk");
            let top_surface_jerk = self.nozzle_float("top_surface_jerk");
            let infill_jerk = self.nozzle_float("infill_jerk");
            jerk = if path_on_first_layer && initial_layer_jerk > 0.0 {
                initial_layer_jerk
            } else if outer_wall_jerk > 0.0 && role == ExtrusionRole::ExternalPerimeter {
                outer_wall_jerk
            } else if inner_wall_jerk > 0.0 && role == ExtrusionRole::Perimeter {
                inner_wall_jerk
            } else if top_surface_jerk > 0.0 && is_top_surface(role) {
                top_surface_jerk
            } else if infill_jerk > 0.0 && is_infill(role) {
                infill_jerk
            } else {
                default_jerk
            };
        }
        (acceleration_i, jerk)
    }

    /// GCode.cpp:9514-9563: the volume a path extrudes per millimetre, `_mm3_per_mm`.
    fn mm3_per_mm_of(&self, path: &ExtrusionPath, sloped: bool, path_on_first_layer: bool) -> f64 {
        let role = path.role;
        // We set _mm3_per_mm to effectove flow = Geometric volume * print flow ratio * filament flow ratio * role-based-flow-ratios
        let mut mm3_per_mm = path.mm3_per_mm * self.m_config.float("print_flow_ratio");
        mm3_per_mm *= self.filament_float("filament_flow_ratio");
        match role {
            ExtrusionRole::TopSolidInfill => mm3_per_mm *= self.nozzle_float("top_solid_infill_flow_ratio"),
            ExtrusionRole::BottomSurface => mm3_per_mm *= self.m_config.float("bottom_solid_infill_flow_ratio"),
            ExtrusionRole::InternalBridgeInfill => mm3_per_mm *= self.m_config.float("internal_bridge_flow"),
            ExtrusionRole::Brim => mm3_per_mm *= self.m_config.float("brim_flow_ratio"),
            _ if sloped => mm3_per_mm *= self.m_config.float("scarf_joint_flow_ratio"),
            _ => {}
        }

        if self.m_config.boolean("set_other_flow_ratios") {
            let key = match role {
                ExtrusionRole::ExternalPerimeter => "outer_wall_flow_ratio",
                ExtrusionRole::Perimeter => "inner_wall_flow_ratio",
                ExtrusionRole::OverhangPerimeter => "overhang_flow_ratio",
                ExtrusionRole::InternalInfill => "sparse_infill_flow_ratio",
                ExtrusionRole::SolidInfill => "internal_solid_infill_flow_ratio",
                ExtrusionRole::GapFill => "gap_fill_flow_ratio",
                ExtrusionRole::SupportMaterial => "support_flow_ratio",
                ExtrusionRole::SupportMaterialInterface => "support_interface_flow_ratio",
                _ => "",
            };
            if !key.is_empty() {
                mm3_per_mm *= self.m_config.float(key);
            }

            // Additionally, adjust the value if we are on the first layer (except for brims and skirts)
            if path_on_first_layer && role != ExtrusionRole::Brim && role != ExtrusionRole::Skirt {
                mm3_per_mm *= self.m_config.float("first_layer_flow_ratio");
            }
        }

        // Mixed-color sublayer: this path belongs to one sub-layer of a split layer, so scale the
        // flow down to that sub-layer's share of the nominal layer height.
        if self.m_sub_layer_flow_ratio > 0.0 {
            mm3_per_mm *= self.m_sub_layer_flow_ratio;
        }
        mm3_per_mm
    }

    /// GCode.cpp:9570-9616: the speed of a path when the caller gives none.
    fn speed_of_role(&self, role: ExtrusionRole, sloped: bool) -> ExportResult<f64> {
        let scarf = |speed: f64| {
            if sloped {
                cpp_min(speed, self.m_config.float_or_percent("scarf_joint_speed").get_abs_value(speed))
            } else {
                speed
            }
        };
        Ok(match role {
            ExtrusionRole::Perimeter => scarf(self.nozzle_float("inner_wall_speed")),
            ExtrusionRole::ExternalPerimeter => scarf(self.nozzle_float("outer_wall_speed")),
            ExtrusionRole::InternalBridgeInfill => self.nozzle_float_or_percent("internal_bridge_speed", self.nozzle_float("bridge_speed")),
            ExtrusionRole::OverhangPerimeter | ExtrusionRole::SupportTransition | ExtrusionRole::BridgeInfill => self.nozzle_float("bridge_speed"),
            ExtrusionRole::InternalInfill => self.nozzle_float("sparse_infill_speed"),
            ExtrusionRole::SolidInfill => self.nozzle_float("internal_solid_infill_speed"),
            ExtrusionRole::TopSolidInfill => self.nozzle_float("top_surface_speed"),
            ExtrusionRole::Ironing => {
                let filament_idx = self.get_filament_config_index(self.filament_id() as i32);
                let of_filament = self.m_config.member("filament_ironing_speed");
                if of_filament.as_vector_base().is_some_and(|values| values.is_nil_at(filament_idx)) {
                    self.m_config.float("ironing_speed")
                } else {
                    self.m_config.float_at("filament_ironing_speed", filament_idx)
                }
            }
            ExtrusionRole::BottomSurface => self.nozzle_float("initial_layer_infill_speed"),
            ExtrusionRole::GapFill => self.nozzle_float("gap_infill_speed"),
            ExtrusionRole::SupportMaterial => self.nozzle_float("support_speed"),
            ExtrusionRole::SupportMaterialInterface => self.nozzle_float("support_interface_speed"),
            _ => return Err(Thrown::invalid_argument("Invalid speed".to_string())),
        })
    }

    /// GCode.cpp:9721-9820: the points of a wall or bridge with the speed of each of its segments.
    fn overhang_speeds(&self, path: &ExtrusionPath, sloped: bool, speed: f64, mm3_per_mm: f64, fan_overlap_threshold: f32) -> Vec<ProcessedPoint> {
        let is_external = path.role == ExtrusionRole::ExternalPerimeter;
        let mut ref_speed = self.nozzle_float(if is_external { "outer_wall_speed" } else { "inner_wall_speed" });
        let filament_max_volumetric_speed = self.filament_float("filament_max_volumetric_speed");
        if ref_speed == 0.0 {
            ref_speed = filament_max_volumetric_speed / mm3_per_mm;
        }
        if filament_max_volumetric_speed > 0.0 {
            ref_speed = cpp_min(ref_speed, filament_max_volumetric_speed / mm3_per_mm);
        }
        if sloped {
            ref_speed = cpp_min(ref_speed, self.m_config.float_or_percent("scarf_joint_speed").get_abs_value(ref_speed));
        }

        let overhang = |key: &str| {
            let speed = self.nozzle_float_or_percent(key, ref_speed);
            if speed < 0.5 {
                100.0
            } else {
                speed * 100.0 / ref_speed
            }
        };
        let overhang_4_4 = overhang("overhang_4_4_speed");
        let slowdown_for_curled_perimeters = self.nozzle_bool("slowdown_for_curled_perimeters");
        let fully_unsupported_speed = if slowdown_for_curled_perimeters && path.role != ExtrusionRole::BridgeInfill {
            overhang_4_4
        } else {
            self.nozzle_float("bridge_speed") * 100.0 / ref_speed
        };
        let overhang_overlap_levels = [90.0, 75.0, 50.0, 25.0, 13.0, 0.0];
        let dynamic_overhang_speeds = [
            100.0,
            overhang("overhang_1_4_speed"),
            overhang("overhang_2_4_speed"),
            overhang("overhang_3_4_speed"),
            overhang_4_4,
            fully_unsupported_speed,
        ];
        let mut new_points = self.m_extrusion_quality_estimator.estimate_extrusion_quality(
            path,
            &overhang_overlap_levels,
            &dynamic_overhang_speeds,
            ref_speed as f32,
            speed as f32,
            slowdown_for_curled_perimeters,
            fan_overlap_threshold,
        );
        if !self.nozzle_bool("enable_overhang_speed") {
            for point in &mut new_points {
                point.speed = speed as f32;
            }
        }
        new_points
    }

    /// GCode.cpp:9973-9998, the function `append_role_based_fan_marker` of `_extrude_piece`. The role is known by its marker.
    fn append_role_based_fan_marker(&mut self, gcode: &mut String, marker_prefix: &'static str, fan_on: bool) {
        if fan_on {
            // Orca: CoolingBuffer consumes role fan markers per layer, so continuing
            // role-based fan regions need a fresh START marker on each new layer.
            if self.m_is_role_based_fan_on.insert(marker_prefix, self.m_layer_index) != Some(self.m_layer_index) {
                *gcode += &format!(";{marker_prefix}_FAN_START\n");
            }
        } else if self.m_is_role_based_fan_on.remove(marker_prefix).is_some() {
            *gcode += &format!(";{marker_prefix}_FAN_END\n");
        }
    }

    /// GCode.cpp:9999-10008, the function `apply_role_based_fan_speed` of `_extrude_piece`.
    fn apply_role_based_fan_speed(&mut self, gcode: &mut String, role: ExtrusionRole) {
        let supp_interface_fan_speed = self.filament_int("support_material_interface_fan_speed");
        let ironing_fan_speed = self.filament_int("ironing_fan_speed");
        self.append_role_based_fan_marker(gcode, "_SUPP_INTERFACE", supp_interface_fan_speed >= 0 && role == ExtrusionRole::SupportMaterialInterface);
        self.append_role_based_fan_marker(gcode, "_IRONING", ironing_fan_speed >= 0 && role == ExtrusionRole::Ironing);
    }

    /// GCode.cpp:9880-9910: the custom G-code of a change of the extrusion's role.
    fn role_change_gcode(&mut self, role: ExtrusionRole) -> String {
        let filament_id = self.filament_id();
        let templates = [
            ("change_extrusion_role_gcode", self.m_config.string("change_extrusion_role_gcode").to_string()),
            ("filament_change_extrusion_role_gcode", self.m_config.string_at("filament_change_extrusion_role_gcode", filament_id as usize).to_string()),
            ("process_change_extrusion_role_gcode", self.m_config.string("process_change_extrusion_role_gcode").to_string()),
        ];
        let mut gcode = String::new();
        if templates.iter().all(|(_, template)| template.is_empty()) {
            return gcode;
        }

        let mut config = DynamicConfig::default();
        let role_string = |role| Box::new(ConfigOptionString::with_value(Self::extrusion_role_to_string_for_parser(role).to_string()));
        config.set_key_value("extrusion_role", role_string(role));
        config.set_key_value("last_extrusion_role", role_string(self.m_last_extrusion_role));
        config.set_key_value("layer_num", Box::new(ConfigOptionInt::with_value(self.m_layer_index + 1)));
        let layer_z = self.m_layer.map_or(self.m_last_height as f64, |layer| layer.print_z);
        config.set_key_value("layer_z", Box::new(ConfigOptionFloat::with_value(layer_z)));
        for (key, template) in &templates {
            if !template.is_empty() {
                gcode += &self.placeholder_parser_process(key, template, filament_id, Some(&config));
                gcode.push('\n');
            }
        }
        gcode
    }

    /// The extruded length of a segment, corrected for small areas, and its comment. `uncut_length` is the length of the line the
    /// segment was a part of.
    fn segment_extrusion(&self, path: &ExtrusionPath, needs_safc: bool, e_per_mm: f64, line_length: f64, uncut_length: f64, description: &str) -> (f64, String) {
        let mut d_e = e_per_mm * line_length;
        let mut comment = if full_gcode_comment() { description.to_string() } else { String::new() };
        if let Some(compensator) = self.m_small_area_infill_flow_compensator.as_ref().filter(|_| needs_safc) {
            let old_e = d_e;
            d_e = compensator.modify_flow(uncut_length, d_e, path.role);

            if self.m_config.boolean("gcode_comments") && old_e > 0.0 && old_e != d_e && full_gcode_comment() {
                comment += &format!(" | Old Flow Value: {old_e:.5} Length: {line_length:.5}");
            }
        }
        (d_e, comment)
    }

    /// GCode.cpp:9264-9277. `sloped` is the path itself when it is an `ExtrusionPathSloped`.
    pub(super) fn _extrude(&mut self, path: &ExtrusionPath, sloped: Option<&ExtrusionPathSloped>, description: &str, speed: f64) -> ExportResult<String> {
        let pieces = self.belt_cut_at_band_edges(path, sloped.is_some());
        if pieces.len() < 2 && self.m_pellet_pressure_equalizer.is_some() {
            // Pellet printers (0001-flow-ramps.patch): where one line of plastic starts and ends, and the travel
            // before it. PelletPressureEqualizer ramps the flow at these places.
            let travel_dist = if self.m_last_pos_defined {
                let (from, to) = (self.m_last_pos, path.first_point());
                let (dx, dy) = ((from.x - to.x) as f64, (from.y - to.y) as f64);
                (dx * dx + dy * dy).sqrt() * scaling_factor()
            } else {
                1000. // after a tool change: a stop
            };
            let id = self.m_pellet_polyline_id;
            self.m_pellet_polyline_id += 1;
            let marked = format!(";POLYLINE_START id={id} travel_mm={travel_dist:.6}\n");
            return Ok(marked + &self._extrude_piece(path, sloped, description, speed, None)? + ";POLYLINE_END\n");
        }
        if pieces.len() < 2 {
            return self._extrude_piece(path, sloped, description, speed, None);
        }
        let mut gcode = String::new();
        for (piece, uncut_line_lengths) in &pieces {
            gcode += &self._extrude_piece(piece, None, description, speed, Some(uncut_line_lengths))?;
        }
        Ok(gcode)
    }

    /// GCode.cpp:9347-10375. `uncut_line_lengths` belongs to a path that was cut at the bands above a belt.
    fn _extrude_piece(
        &mut self,
        path: &ExtrusionPath,
        sloped: Option<&ExtrusionPathSloped>,
        description: &str,
        mut speed: f64,
        uncut_line_lengths: Option<&[f64]>,
    ) -> ExportResult<String> {
        let mut gcode = String::new();
        let role = path.role;
        let (path_on_first_layer, layer) = self.first_layer_and_step_of(path);

        let description = if is_bridge(role) { format!("{description} (bridge)") } else { description.to_string() };

        let path_height = path.height as f32;
        let nominal_z = self.m_nominal_z;
        let get_sloped_z = |z_ratio: f64| lerp(&(nominal_z - path_height as f64), &nominal_z, z_ratio);

        // The height of the first point of a path that follows the surface (`z_contoured`)
        let contour_z = (path.polyline.has_heights() && path.polyline.len() >= 2)
            .then(|| path.polyline.height(0) as f64 * scaling_factor() + nominal_z);

        let mut slope_need_z_travel = false;
        if let Some(sloped) = sloped.filter(|sloped| !sloped.is_flat()) {
            slope_need_z_travel = self.m_writer.will_move_z(get_sloped_z(sloped.slope_begin.z_ratio));
        }
        // Move to first point of extrusion path
        // path is 2D. But in slope lift case, lift z is done in travel_to function.
        // Add m_need_change_layer_lift_z when change_layer in case of no lift if m_last_pos is equal to path.first_point() by chance
        if !self.m_last_pos_defined || self.m_last_pos != path.first_point() || self.m_need_change_layer_lift_z || slope_need_z_travel {
            let last_pos_undefined = !self.m_last_pos_defined;
            let comment = format!("move to first {description} point");
            let z = sloped.map(|sloped| get_sloped_z(sloped.slope_begin.z_ratio)).or(contour_z);
            // The writer's first-layer test judges the travel like the path it leads to.
            self.set_belt_travel_target(Some(path));
            gcode += &self.travel_to(path.first_point(), role, &comment, z);
            self.set_belt_travel_target(None);
            // Orca: ensure Z matches planned layer height
            if !slope_need_z_travel && (last_pos_undefined || self.m_need_change_layer_lift_z) {
                // no comment for normal layer-Z lift
                let z_sync_comment = if last_pos_undefined { "ensure Z matches planned layer height" } else { "" };
                gcode += &self.m_writer.travel_to_z(self.m_nominal_z, z_sync_comment, true);
            }
            self.m_need_change_layer_lift_z = false;
        }

        let high_precision = self.m_config.boolean("high_precision_gcode");
        let quantized = |z: f64| GCodeFormatter::quantize_xyz(z, high_precision);
        if let Some(first_z) = contour_z {
            if quantized(first_z) != quantized(self.m_writer.get_position().z) {
                gcode += &self.m_writer.travel_to_z(first_z, "set Z for contouring", true);
            }
        }
        if !path.polyline.has_heights() && sloped.is_none() {
            if quantized(self.m_writer.get_position().z) != quantized(self.m_nominal_z) {
                gcode += &self.m_writer.travel_to_z(self.m_nominal_z, "reset Z after contouring", true);
            }
        }

        // if needed, write the gcode_label_objects_end then gcode_label_objects_start
        // should be already done by travel_to, but just in case
        self.m_writer.add_object_change_labels(&mut gcode);

        // compensate retraction
        gcode += &self.unretract(0.0);
        if !self.m_calib_config.empty() {
            self.m_config.apply(&self.m_calib_config, false).map_err(|e| e.to_string())?;
        }

        // Orca: optimize for Klipper, set acceleration and jerk in one command
        let (acceleration_i, jerk) = self.acceleration_and_jerk(role, path_on_first_layer);
        if self.m_writer.get_gcode_flavor() == GCodeFlavor::GcfKlipper {
            gcode += &self.m_writer.set_accel_and_jerk(acceleration_i, jerk);
        } else {
            gcode += &self.m_writer.set_print_acceleration(acceleration_i);
            gcode += &self.m_writer.set_jerk_xy(jerk);
        }

        // calculate effective extrusion length per distance unit (e_per_mm)
        let mm3_per_mm = self.mm3_per_mm_of(path, sloped.is_some(), path_on_first_layer);
        // _mm3_per_mm already includes the filament flow ratio, so convert it with the bare cross-section
        // rather than e_per_mm3(), which would apply the ratio a second time.
        let e_per_mm = mm3_per_mm / self.m_writer.filament().expect("a filament is active").filament_crossection();

        // set speed
        if speed == -1.0 {
            speed = self.speed_of_role(role, sloped.is_some())?;
        }
        let filament_max_volumetric_speed = self.filament_float("filament_max_volumetric_speed");
        // BBS: if not set the speed, then use the filament_max_volumetric_speed directly
        if speed == 0.0 {
            let mut max_volumetric_speed = filament_max_volumetric_speed;
            if self.filament_bool("filament_adaptive_volumetric_speed") {
                let column = self.get_filament_config_index(self.filament_id() as i32);
                let coefficients = self.m_config.string_at("volumetric_speed_coefficients", column);
                let fitted_value = Self::calc_max_volumetric_speed(path_height as f64, path.width as f32 as f64, coefficients);
                max_volumetric_speed = cpp_min(max_volumetric_speed, fitted_value);
            }
            speed = max_volumetric_speed / mm3_per_mm;
        }
        let slow_down_layers = self.m_config.int("slow_down_layers");
        if path_on_first_layer || self.object_layer_over_raft() {
            // BBS: for solid infill of first layer, speed can be higher as long as
            // wall lines have be attached
            if role != ExtrusionRole::BottomSurface {
                let use_first_layer_speed = is_perimeter(role) || role == ExtrusionRole::Brim;
                speed = self.nozzle_float(if use_first_layer_speed { "initial_layer_speed" } else { "initial_layer_infill_speed" });
            }
        } else if slow_down_layers > 1 {
            // The count starts from the first layer over the raft
            let layer = layer - self.m_config.int("raft_layers");
            if layer > 0 && layer < slow_down_layers {
                let first_layer_speed = self.nozzle_float(if is_perimeter(role) { "initial_layer_speed" } else { "initial_layer_infill_speed" });
                if first_layer_speed < speed {
                    speed = cpp_min(speed, lerp(&first_layer_speed, &speed, layer as f64 / slow_down_layers as f64));
                }
            }
        }
        // Override skirt speed if set
        if role == ExtrusionRole::Skirt {
            let skirt_speed = self.m_config.float("skirt_speed");
            if skirt_speed > 0.0 {
                speed = skirt_speed;
            }
        }
        if filament_max_volumetric_speed > 0.0 {
            // cap speed with max_volumetric_speed anyway (even if user is not using autospeed)
            speed = cpp_min(speed, filament_max_volumetric_speed / mm3_per_mm);
        }
        // ORCA: resonance‑avoidance on short external perimeters
        if role == ExtrusionRole::ExternalPerimeter && self.m_config.boolean("resonance_avoidance") {
            let ref_speed = speed; // stash the pre‑cap speed
            let max_resonance_avoidance_speed = self.m_config.float("max_resonance_avoidance_speed");
            // if our original speed was above “max”, disable RA for this loop
            if ref_speed > max_resonance_avoidance_speed {
                self.m_resonance_avoidance = false;
            }

            // re‑apply volumetric cap
            if filament_max_volumetric_speed > 0.0 {
                speed = cpp_min(speed, filament_max_volumetric_speed / mm3_per_mm);
            }

            // if still in avoidance mode and under "max", adjust speed:
            // - speeds in lower half of range: clamp down to "min"
            // - speeds in upper half of range: boost up to "max"
            if self.m_resonance_avoidance && speed < max_resonance_avoidance_speed {
                let min_resonance_avoidance_speed = self.m_config.float("min_resonance_avoidance_speed");
                speed = if speed < min_resonance_avoidance_speed + ((max_resonance_avoidance_speed - min_resonance_avoidance_speed) / 2.0) {
                    cpp_min(speed, min_resonance_avoidance_speed)
                } else {
                    max_resonance_avoidance_speed
                };
            }

            // reset flag for next segment
            self.m_resonance_avoidance = true;
        }

        let overhang_fan_threshold = self.filament_int("overhang_fan_threshold");
        let enable_overhang_bridge_fan = self.filament_bool("enable_overhang_bridge_fan");

        let mut requires_segmented_extrusion = false;
        // A uniform fan state can be represented by the normal path-wide marker. Only a
        // transition within the path requires point-by-point emission.
        let mut path_overhang_fan_active = false;
        let mut new_points: Vec<ProcessedPoint> = Vec::new();

        let need_overhang_detection = self.nozzle_bool("enable_overhang_speed") || (enable_overhang_bridge_fan && self.m_enable_cooling_markers);

        if need_overhang_detection && !path_on_first_layer && !self.object_layer_over_raft() && (is_bridge(role) || is_perimeter(role)) {
            // ORCA: Lets the path be split where the overhang fan switches, not only where the speed changes.
            // Bridges and overhang perimeters are cooled regardless of overlap.
            let mut fan_overlap_threshold = -1.0;
            if enable_overhang_bridge_fan
                && self.m_enable_cooling_markers
                && role != ExtrusionRole::BridgeInfill
                && role != ExtrusionRole::OverhangPerimeter
            {
                fan_overlap_threshold = overhang_fan_overlap_threshold(overhang_fan_threshold);
            }
            new_points = self.overhang_speeds(path, sloped.is_some(), speed, mm3_per_mm, fan_overlap_threshold);
            // Ignore small speed variations (under 1mm/sec)
            requires_segmented_extrusion = new_points.iter().any(|point| (point.speed as f64 - speed).abs() > 1.0);
            if enable_overhang_bridge_fan && self.m_enable_cooling_markers && fan_overlap_threshold >= 0.0 && !new_points.is_empty() {
                let fan_on = |point: &ProcessedPoint| point.overlap <= fan_overlap_threshold;
                path_overhang_fan_active = fan_on(&new_points[0]);
                // An overhang-fan state change needs separate extrusion moves so the cooling buffer can insert
                // the corresponding fan command between them.
                requires_segmented_extrusion |= new_points.windows(2).any(|pair| fan_on(&pair[0]) != fan_on(&pair[1]));
            }
        }

        let f = speed * 60.0; // convert mm/sec to mm/min

        // Orca: Dynamic PA
        // If adaptive PA is enabled, by default evaluate PA on all extrusion moves
        let role_change = self.m_last_extrusion_role != role;
        // If we have already emmited a PA change because the m_multi_flow_segment_path_pa_set is set
        // skip re-issuing the PA change tag.
        // TODO: Explore forcing evaluation of PA if a role change is happening mid extrusion.
        let adaptive_pa = self.filament_bool("adaptive_pressure_advance") && self.filament_bool("enable_pressure_advance");
        let is_pa_calib = crate::calib::is_pa_calib(self.calib_mode());
        let evaluate_adaptive_pa = !is_pa_calib && adaptive_pa && (!self.m_multi_flow_segment_path_pa_set || role_change);
        // Orca: End of dynamic PA trigger flag segment

        // Orca: process custom gcode for extrusion role change
        if role_change {
            gcode += &self.role_change_gcode(role);
        }

        // extrude arc or line
        if self.m_enable_extrusion_role_markers && role_change {
            gcode += &format!(";_EXTRUSION_ROLE:{}\n", role_number(role));
        }

        self.m_last_extrusion_role = role;

        // adds processor tags and updates processor tracking data
        // PrusaMultiMaterial::Writer may generate GCodeProcessor::Height_Tag lines without updating m_last_height
        // so, if the last role was erWipeTower we force export of GCodeProcessor::Height_Tag lines
        let last_was_wipe_tower = self.m_last_processor_extrusion_role == ExtrusionRole::WipeTower;

        if role != self.m_last_processor_extrusion_role {
            self.m_last_processor_extrusion_role = role;
            gcode += &self.tag_line(ETags::Role, role_to_string(role));
        }

        let path_width = path.width as f32;
        if last_was_wipe_tower || self.m_last_width != path_width {
            self.m_last_width = path_width;
            gcode += &self.tag_line(ETags::Width, &format_g(path_width as f64, 6));
        }

        // Report the sub-height of a sub-layer of a mixed colour as the effective extrusion height. (GCode.cpp:9558-9562)
        let effective_height = if self.m_sub_layer_flow_ratio > 0.0 { self.m_sub_layer_height as f32 } else { path_height };
        if last_was_wipe_tower || (self.m_last_height - effective_height).abs() as f64 > EPSILON {
            self.m_last_height = effective_height;
            gcode += &self.tag_line(ETags::Height, &format_g(effective_height as f64, 6));
        }

        // Orca: Dynamic PA
        // Post processor flag generation code segment when option to emit only at role changes is enabled
        // Variables published to the post processor:
        // 1) Tag to trigger a PA evaluation (because a role change was identified and the user has requested dynamic PA adjustments)
        // 2) Current extruder ID (to identify the PA model for the currently used extruder)
        // 3) mm3_per_mm value (to then multiply by the final model print speed after slowdown for cooling is applied)
        // 4) the current acceleration (to pass to the model for evaluation)
        // 5) whether this is an external perimeter (for future use)
        // 6) whether this segment is triggered because of a role change (to aid in calculation of average speed for the role)
        // This tag simplifies the creation of the gcode post processor while also keeping the feature decoupled from other tags.
        if evaluate_adaptive_pa {
            let is_overhang_perimeter = role == ExtrusionRole::OverhangPerimeter;
            if self.m_multi_flow_segment_path_average_mm3_per_mm > 0.0 {
                gcode += &self.pa_change_line(role, self.m_multi_flow_segment_path_average_mm3_per_mm, acceleration_i, role_change, is_overhang_perimeter);
            } else if mm3_per_mm > 0.0 {
                // Triggered when extruding a single segment path (like a line).
                // Check if mm3_mm value is greater than zero as the wipe before external perimeter
                // is a zero mm3_mm path to force de-retraction to happen and we dont want
                // to issue a zero flow PA change command for this
                gcode += &self.pa_change_line(role, mm3_per_mm, acceleration_i, role_change, is_overhang_perimeter);
            }
        }

        if enable_overhang_bridge_fan
            && (role == ExtrusionRole::BridgeInfill
                || role == ExtrusionRole::OverhangPerimeter
                || (overhang_fan_threshold == OVERHANG_THRESHOLD_NONE && role == ExtrusionRole::ExternalPerimeter))
        {
            path_overhang_fan_active = true;
        }

        let mut comment = String::new();
        if self.m_enable_cooling_markers {
            comment += ";_EXTRUDE_SET_SPEED";
            if role == ExtrusionRole::ExternalPerimeter {
                comment += ";_EXTERNAL_PERIMETER";
            }
        }

        let needs_safc = self.need_safc(path);
        let adaptive_pa_overhangs = adaptive_pa && self.filament_bool("adaptive_pressure_advance_overhangs");
        let gcode_comments = self.m_config.boolean("gcode_comments");
        // ZAA: Z anti-aliased extrusion with variable Z per point: the height of a point and the share of the extrusion of the
        // line to it
        let contoured = |height: i64| -> ExportResult<(f64, f64)> {
            let z_diff = height as f64 * scaling_factor();
            let layer_height = path_height as f64;
            let extrusion_ratio = if role == ExtrusionRole::Ironing { 1.0 } else { (layer_height + z_diff) / layer_height };
            let z = nominal_z + z_diff;
            if z < 0.1 {
                return Err("GCode: very low z".into());
            }
            Ok((z, extrusion_ratio))
        };

        if !requires_segmented_extrusion {
            // F is mm per minute.
            if (self.m_writer.get_current_speed() - f).abs() > EPSILON || (mm3_per_mm - self.m_last_mm3_mm).abs() > EPSILON {
                // ORCA: Adaptive PA code segment when adjusting PA within the same feature
                // There is a speed change coming out of an overhang region
                // or a flow change, so emit the flag to evaluate PA for the upcomming extrusion
                // Emit tag before new speed is set so the post processor reads the next speed immediately and uses it.
                // Dont emit tag if it has just already been emitted from a role change above
                if mm3_per_mm > 0.0 && adaptive_pa_overhangs && !evaluate_adaptive_pa {
                    // Ramping down speed - use overhang logic where the minimum speed is used between current and upcoming extrusion
                    // Ramping up speed - use baseline logic where max speed is used between current and upcoming extrusion
                    let ramping_down = self.m_writer.get_current_speed() > f;
                    if gcode_comments {
                        gcode += if ramping_down { "; Ramp down-non-variable\n" } else { "; Ramp up-non-variable\n" };
                    }
                    // Force a dummy "role change" & "overhang perimeter" for the post processor, as, while technically it is not
                    // a role change, the properties of the extrusion in the overhang are different so it behaves similarly to a role
                    // change for the Adaptive PA post processor.
                    gcode += &self.pa_change_line(role, mm3_per_mm, acceleration_i, true, ramping_down);
                    self.m_last_mm3_mm = mm3_per_mm;
                }
                // ORCA: End of adaptive PA code segment
            }

            gcode += &self.m_writer.set_speed(f, "", &comment);
            if self.m_enable_cooling_markers {
                if enable_overhang_bridge_fan {
                    self.append_role_based_fan_marker(&mut gcode, "_OVERHANG", path_overhang_fan_active);

                    // ORCA: Add support for separate internal bridge fan speed control
                    self.append_role_based_fan_marker(&mut gcode, "_INTERNAL_BRIDGE", role == ExtrusionRole::InternalBridgeInfill);
                }

                self.apply_role_based_fan_speed(&mut gcode, role);
            }
            // BBS: use G1 if not enable arc fitting or has no arc fitting result or in spiral_mode mode or we are doing sloped extrusion
            // Attention: G2 and G3 is not supported in spiral_mode mode
            if self.m_config.int("enable_arc_fitting") == ArcFittingMode::Disabled as i32
                || path.polyline.fitting_result.is_empty()
                || self.m_pellet_pressure_equalizer.is_some() // the flow ramps read straight lines only
                || self.m_config.boolean("spiral_mode")
                || sloped.is_some()
                || path.polyline.has_heights()
                || !self.m_writer.kinematics().supports_arc_moves()
            {
                let mut path_length = 0.0;
                let total_length = if sloped.is_none() { 0.0 } else { path.polyline.length() * scaling_factor() };
                for (line_idx, line) in path.polyline.lines().into_iter().enumerate() {
                    let line_length = path.polyline.segment_length3(line_idx) * scaling_factor();
                    if line_length < EPSILON {
                        continue;
                    }
                    path_length += line_length;
                    // A line cut at a band edge above a belt is compensated as the line it was.
                    let uncut_length = uncut_line_lengths.map_or(line_length, |lengths| lengths[line_idx]);
                    let (d_e, line_comment) = self.segment_extrusion(path, needs_safc, e_per_mm, line_length, uncut_length, &description);
                    let height = |idx: usize| path.polyline.height(idx);
                    self.tag_belt_band(&mut gcode, path, (line.a, height(line_idx)), (line.b, height(line_idx + 1)));
                    let dest2d = self.point_to_gcode(line.b);
                    gcode += &match sloped {
                        _ if path.polyline.has_heights() => {
                            let (z, extrusion_ratio) = contoured(path.polyline.height(line_idx + 1))?;
                            self.m_writer.extrude_to_xyz(Vec3d::new(dest2d.x, dest2d.y, z), d_e * extrusion_ratio, &line_comment, false)
                        }
                        // Normal extrusion
                        None => self.m_writer.extrude_to_xy(dest2d, d_e, &line_comment, path.is_force_no_extrusion()),
                        // Sloped extrusion
                        Some(sloped) => {
                            let slope = sloped.interpolate(path_length / total_length);
                            let dest3d = Vec3d::new(dest2d.x, dest2d.y, get_sloped_z(slope.z_ratio));
                            self.m_writer.extrude_to_xyz(dest3d, d_e * slope.e_ratio, &line_comment, path.is_force_no_extrusion())
                        }
                    };
                    self.check_and_insert_timelapse(&mut gcode, line.b)?;
                }
            } else {
                // BBS: start to generate gcode from arc fitting data which includes line and arc
                for fitting in &path.polyline.fitting_result {
                    match fitting.path_type {
                        EMovePathType::LinearMove => {
                            for point_index in fitting.start_point_index + 1..fitting.end_point_index + 1 {
                                let line = Line { a: path.polyline.points[point_index - 1], b: path.polyline.points[point_index] };
                                let line_length = line.length() * scaling_factor();
                                if line_length < EPSILON {
                                    continue;
                                }
                                let (d_e, line_comment) = self.segment_extrusion(path, needs_safc, e_per_mm, line_length, line_length, &description);
                                gcode += &self.m_writer.extrude_to_xy(self.point_to_gcode(line.b), d_e, &line_comment, path.is_force_no_extrusion());
                                self.check_and_insert_timelapse(&mut gcode, line.b)?;
                            }
                        }
                        EMovePathType::ArcMoveCw | EMovePathType::ArcMoveCcw => {
                            let arc = &fitting.arc_data;
                            let arc_length = arc.length * scaling_factor();
                            if arc_length < EPSILON {
                                continue;
                            }
                            let center = self.point_to_gcode(arc.circle.center);
                            let start = self.point_to_gcode(arc.start_point);
                            let center_offset = Vec2d::new(center.x - start.x, center.y - start.y);
                            let (d_e, line_comment) = self.segment_extrusion(path, needs_safc, e_per_mm, arc_length, arc_length, &description);
                            gcode += &self.m_writer.extrude_arc_to_xy(
                                self.point_to_gcode(arc.end_point),
                                center_offset,
                                d_e,
                                arc.direction == ArcDirection::CounterClockwise,
                                &line_comment,
                                path.is_force_no_extrusion(),
                            );
                            self.check_and_insert_timelapse(&mut gcode, arc.end_point)?;
                        }
                        // BBS: should never happen that a empty path_type has been stored
                        EMovePathType::NoopMove => {}
                    }
                }
            }
        } else {
            let mut last_set_speed = new_points[0].speed as f64 * 60.0;

            let mut total_length = 0.0;
            if sloped.is_some() {
                // Calculate total extrusion length
                let mut polyline = Polyline::from_points(new_points.iter().map(|pp| pp.p).collect());
                if path.polyline.has_heights() {
                    polyline.heights = new_points.iter().map(|pp| pp.z).collect();
                }
                total_length = polyline.length() * scaling_factor();
            }
            gcode += &self.m_writer.set_speed(last_set_speed, "", &comment);
            let high_precision = self.m_writer.high_precision();
            let quantized_z = |point: &ProcessedPoint| GCodeFormatter::quantize_xyz(point.z as f64 * scaling_factor(), high_precision);
            let mut prev = self.point_to_gcode_quantized(new_points[0].p);
            let mut prev_z = quantized_z(&new_points[0]);
            let mut pre_fan_enabled = false;
            if self.m_enable_cooling_markers && enable_overhang_bridge_fan {
                pre_fan_enabled = overhang_fan_active(new_points[0].overlap, overhang_fan_threshold, role);
            }

            // ORCA: Add support for separate internal bridge fan speed control
            if role == ExtrusionRole::InternalBridgeInfill {
                pre_fan_enabled = true;
            }

            let mut path_length = 0.0;
            for pair in new_points.windows(2) {
                let (pre_processed_point, processed_point) = (&pair[0], &pair[1]);
                let p = self.point_to_gcode_quantized(processed_point.p);
                let p_z = quantized_z(processed_point);
                self.tag_belt_band(&mut gcode, path, (pre_processed_point.p, pre_processed_point.z), (processed_point.p, processed_point.z));
                if self.m_enable_cooling_markers {
                    if enable_overhang_bridge_fan {
                        let cur_fan_enabled = overhang_fan_active(processed_point.overlap, overhang_fan_threshold, role);
                        self.append_role_based_fan_marker(&mut gcode, "_OVERHANG", pre_fan_enabled && cur_fan_enabled);
                        pre_fan_enabled = cur_fan_enabled;

                        // ORCA: Add support for separate internal bridge fan speed control
                        self.append_role_based_fan_marker(&mut gcode, "_INTERNAL_BRIDGE", role == ExtrusionRole::InternalBridgeInfill);
                    }

                    self.apply_role_based_fan_speed(&mut gcode, role);
                }

                let delta = Vec2d::new(p.x - prev.x, p.y - prev.y);
                let delta_z = p_z - prev_z;
                let line_length = (delta.x * delta.x + delta.y * delta.y + delta_z * delta_z).sqrt();
                if line_length < EPSILON {
                    continue;
                }
                path_length += line_length;
                let new_speed = pre_processed_point.speed as f64 * 60.0;

                if (last_set_speed - new_speed).abs() > EPSILON || (mm3_per_mm - self.m_last_mm3_mm).abs() > EPSILON {
                    // ORCA: Adaptive PA code segment when adjusting PA within the same feature
                    // There is a speed change or flow change so emit the flag to evaluate PA for the upcomming extrusion
                    // Emit tag before new speed is set so the post processor reads the next speed immediately and uses it.
                    if mm3_per_mm > 0.0 && adaptive_pa_overhangs {
                        let ramping_down = last_set_speed > new_speed;
                        if gcode_comments {
                            gcode += if ramping_down { "; Ramp up-variable\n" } else { "; Ramp down-variable\n" };
                        }
                        gcode += &self.pa_change_line(role, mm3_per_mm, acceleration_i, true, ramping_down);
                        self.m_last_mm3_mm = mm3_per_mm;
                    }
                } // ORCA: End of adaptive PA code segment

                // Ignore small speed variations - emit speed change if the delta between current and new is greater than 60mm/min / 1mm/sec
                // Reset speed to F if delta to F is less than 1mm/sec
                if (last_set_speed - new_speed).abs() > 60.0 {
                    gcode += &self.m_writer.set_speed(new_speed, "", &comment);
                    last_set_speed = new_speed;
                } else if (f - new_speed).abs() <= 60.0 {
                    gcode += &self.m_writer.set_speed(f, "", &comment);
                    last_set_speed = f;
                }
                let (d_e, line_comment) = self.segment_extrusion(path, needs_safc, e_per_mm, line_length, line_length, &description);
                gcode += &match sloped {
                    _ if path.polyline.has_heights() => {
                        let (z, extrusion_ratio) = contoured(processed_point.z)?;
                        self.m_writer.extrude_to_xyz(Vec3d::new(p.x, p.y, z), d_e * extrusion_ratio, &line_comment, false)
                    }
                    // Normal extrusion
                    None => self.m_writer.extrude_to_xy(p, d_e, &line_comment, false),
                    // Sloped extrusion
                    Some(sloped) => {
                        let slope = sloped.interpolate(path_length / total_length);
                        let dest3d = Vec3d::new(p.x, p.y, get_sloped_z(slope.z_ratio));
                        self.m_writer.extrude_to_xyz(dest3d, d_e * slope.e_ratio, &line_comment, false)
                    }
                };
                self.check_and_insert_timelapse(&mut gcode, processed_point.p)?;

                (prev, prev_z) = (p, p_z);
            }
        }
        if self.m_enable_cooling_markers {
            gcode += ";_EXTRUDE_END\n";
        }

        if role != ExtrusionRole::GapFill {
            self.m_last_notgapfill_extrusion_role = role;
        }

        self.set_last_pos(path.last_point());
        Ok(gcode)
    }
}

/// GCode.cpp:9242-9253. ORCA: Overlap at or below which the overhang fan switches on; negative when it does not depend on
/// overlap (Overhang_threshold_none cools every external perimeter).
///
///  { "0%", Overhang_threshold_none },
///  { "10%", Overhang_threshold_1_4 },
///  { "25%", Overhang_threshold_2_4 },
///  { "50%", Overhang_threshold_3_4 },
///  { "75%", Overhang_threshold_4_4 },
///  { "95%", Overhang_threshold_bridge }
fn overhang_fan_overlap_threshold(overhang_fan_threshold: i32) -> f32 {
    match overhang_fan_threshold {
        1 => 0.9,
        2 => 0.75,
        3 => 0.5,
        4 => 0.25,
        5 => 0.05,
        _ => -1.0,
    }
}

/// GCode.cpp:9255-9263
fn overhang_fan_active(overlap: f32, overhang_fan_threshold: i32, role: ExtrusionRole) -> bool {
    if role == ExtrusionRole::BridgeInfill || role == ExtrusionRole::OverhangPerimeter {
        return true;
    }
    if overhang_fan_threshold == OVERHANG_THRESHOLD_NONE {
        return role == ExtrusionRole::ExternalPerimeter;
    }
    let overlap_threshold = overhang_fan_overlap_threshold(overhang_fan_threshold);
    overlap_threshold >= 0.0 && overlap <= overlap_threshold
}
