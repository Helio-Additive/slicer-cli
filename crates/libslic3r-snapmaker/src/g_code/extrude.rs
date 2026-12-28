//! GCode.cpp:7272-7828 and 7891-8690: layer changes and the extrusion of loops, paths, infill and support.

use super::{role_number, role_to_string, ETags, ExportResult, GCode, Thrown};
use crate::config_access::ConfigAccess;
use crate::extruder::cpp_min;
use crate::extrusion_entity::extrusion_loop_sloped;
use crate::g_code_writer::full_gcode_comment;
use crate::gcode::extrusion_processor::ProcessedPoint;
use crate::print::region_config;
use crate::print_config::enums::{GCodeFlavor, InfillPattern};
use crate::print_config::flow_variant::{ConfigFlowDomain, FlowValue};
use libslic3r::aabb_tree_lines::LinesDistancer;
use libslic3r::arc_fitter::EMovePathType;
use libslic3r::circle::ArcDirection;
use libslic3r::config::{ConfigBase, ConfigEnum, ConfigOptionFloat, ConfigOptionInt, ConfigOptionString, DynamicConfig, FloatOrPercent};
use libslic3r::extrusion_entity::{
    is_bridge, is_infill, is_perimeter, is_top_surface, ExtrusionEntity, ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionLoop, ExtrusionLoopRole,
    ExtrusionMultiPath, ExtrusionPath, ExtrusionPathSloped, ExtrusionRole,
};
use libslic3r::g_code_writer::format_g;
use libslic3r::geometry::{Line, Point, Polyline, Vec2d, Vec3d};
use libslic3r::libslic3r::{lerp, scaling_factor};
use libslic3r::shortest_path::{ChainedEntity, ReversedEntities};
use libslic3r::libslic3r::EPSILON;
use std::f64::consts::PI;

/// PrintConfig.hpp:184 `enum class SeamScarfType`
const SEAM_SCARF_EXTERNAL: i32 = 1;
const SEAM_SCARF_ALL: i32 = 2;

/// PrintConfig.hpp:272 `enum OverhangFanThreshold`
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

/// A flow-variant value that may be a percentage, resolved as GCode.cpp does it: `value * 0.01 * base`.
fn percent_of(fop: FloatOrPercent, base: f64) -> f64 {
    if fop.percent {
        fop.value * 0.01 * base
    } else {
        fop.value
    }
}

impl<'a> GCode<'a> {
    /// GCode.cpp:7272-7283
    pub(super) fn set_extruders(&mut self, extruder_ids: &[u32]) {
        self.m_writer.set_extruders(extruder_ids.to_vec());

        // enable wipe path generation if any extruder has wipe enabled
        self.m_wipe.enable = extruder_ids.iter().any(|&id| self.m_config.bool_at("wipe", id as usize));
    }

    /// GCode.cpp:7294-7305
    pub(super) fn preamble(&mut self) -> String {
        let gcode = self.m_writer.preamble();

        /*  Perform a *silent* move to z_offset: we need this to initialize the Z
            position of our writer object so that any initial lift taking place
            before the first layer change will raise the extruder from the correct
            initial Z instead of 0.  */
        self.m_writer.travel_to_z(self.m_config.float("z_offset"), "", false);

        gcode
    }

    /// GCode.cpp:7308-7341. called by GCode::process_layer()
    pub(super) fn change_layer(&mut self, print_z: f64) -> String {
        let mut gcode = String::new();
        if self.m_layer_count > 0 {
            // Increment a progress bar indicator.
            self.m_layer_index += 1;
            gcode += &self.m_writer.update_progress(self.m_layer_index as u32, self.m_layer_count, false);
        }
        // BBS
        let z = print_z + self.m_config.float("z_offset"); // in unscaled coordinates
        if self.m_config.bool_at("retract_when_changing_layer", self.m_writer.extruder_id_or_0() as usize) && self.m_writer.will_move_z(z) {
            let lift_type = self.layer_change_lift_type();
            gcode += &self.retract(false, false, lift_type, ExtrusionRole::None);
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

    /// `m_wipe.path = ...` at the end of extrude_loop and extrude_multi_path.
    fn set_wipe_path(&mut self, paths: &[ExtrusionPath]) {
        let mut wipe_path = Polyline::new();
        for path in paths {
            // BBS: Don't need to save duplicated point into wipe path
            if !wipe_path.empty() && !path.empty() && wipe_path.last_point() == path.first_point() {
                wipe_path.append_iter(&path.polyline.points[1..]);
            } else {
                wipe_path.append(&path.polyline); // TODO: don't limit wipe to last path
            }
        }
        self.m_wipe.path = wipe_path;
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

    /// GCode.cpp:7365-7643
    pub(super) fn extrude_loop(
        &mut self,
        mut extrusion_loop: ExtrusionLoop,
        description: &str,
        speed: f64,
        region_perimeters: &[&ExtrusionEntityType],
        start_point: Option<Point>,
    ) -> ExportResult<String> {
        // get a copy; don't modify the orientation of the original loop object otherwise
        // next copies (if any) would not detect the correct orientation

        let is_hole = extrusion_loop.loop_role().contains(ExtrusionLoopRole::PERIMETER_HOLE);
        let spiral_mode = self.m_config.boolean("spiral_mode");

        if spiral_mode && !is_hole {
            // if spiral vase, we have to ensure that all contour are in the same orientation.
            extrusion_loop.make_counter_clockwise();
        }

        // find the point of the loop that is closest to the current extruder position
        // or randomize if requested;
        // or, if `start_point` is specified, start the loop at point closest to it
        let last_pos = start_point.unwrap_or_else(|| self.last_pos());
        let mut seam_overhang = f32::MIN;
        match self.m_layer {
            Some(layer) if !spiral_mode && description == "perimeter" => {
                let object = &self.print.objects()[self.m_layer_object_idx];
                self.m_seam_placer.place_seam(object, self.m_layer_object_idx, layer, &mut extrusion_loop, last_pos, &mut seam_overhang);
            }
            _ => extrusion_loop.split_at(&last_pos, false, 0.001 / scaling_factor()),
        }

        let extruder_id = self.m_writer.extruder_id_or_0() as usize;
        let seam_scarf_type = self.m_config.int("seam_slope_type");
        let mut enable_seam_slope = ((seam_scarf_type == SEAM_SCARF_EXTERNAL && !is_hole) || seam_scarf_type == SEAM_SCARF_ALL)
            && !spiral_mode
            && (extrusion_loop.role() == ExtrusionRole::ExternalPerimeter
                || (extrusion_loop.role() == ExtrusionRole::Perimeter && self.m_config.boolean("seam_slope_inner_walls")))
            && self.layer_id() > 0;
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
        // libslic3r.h:87 `SMALL_PERIMETER_LENGTH`
        let small_perimeter_length = |threshold: f64| threshold / scaling_factor() * 2.0 * PI;
        if speed == -1.0 && extrusion_loop.length() <= small_perimeter_length(self.process_flow_value("small_perimeter_threshold")) {
            let small_perimeter_speed = self.process_flow_percent("small_perimeter_speed");
            let outer_wall_speed = self.process_flow_value("outer_wall_speed");
            small_peri_speed = if small_perimeter_speed.value == 0.0 { outer_wall_speed * 0.5 } else { percent_of(small_perimeter_speed, outer_wall_speed) };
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
                extrusion_loop_sloped(&paths, seam_gap, slope_min_length, slope_max_segment_length, start_slope_ratio, extrusion_loop.loop_role());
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

        // BBS
        if self.m_wipe.enable {
            self.set_wipe_path(&paths);
        }

        // make a little move inwards before leaving loop
        let (front, back) = (&paths[0].polyline.points, &paths[paths.len() - 1].polyline.points);
        if self.m_config.boolean("wipe_on_loops")
            && paths[paths.len() - 1].role == ExtrusionRole::ExternalPerimeter
            && self.m_layer.is_some()
            && self.m_config.int("wall_loops") > 1
            && front.len() >= 2
            && back.len() >= 3
        {
            // detect angle between last and first segment
            // the side depends on the original winding order of the polygon (inwards for contours, outwards for holes)
            // FIXME improve the algorithm in case the loop is tiny.
            // FIXME improve the algorithm in case the loop is split into segments with a low number of points (see the Point b query).
            let mut a = front[1]; // second point
            let mut b = back[back.len() - 3]; // second to last point
            let inwards = is_hole == extrusion_loop.is_counter_clockwise();
            if inwards {
                // swap points
                std::mem::swap(&mut a, &mut b);
            }

            let mut angle = front[0].ccw_angle(&a, &b) / 3.0;

            // turn inwards if contour, turn outwards if hole
            if inwards {
                angle *= -1.0;
            }

            // create the destination point along the first segment and rotate it
            // we make sure we don't exceed the segment length because we don't know
            // the rotation of the second segment so we might cross the object boundary
            let p1 = Vec2d::new(front[0].x as f64, front[0].y as f64);
            let p2 = Vec2d::new(front[1].x as f64, front[1].y as f64);
            let v = Vec2d::new(p2.x - p1.x, p2.y - p1.y);
            let nd = nozzle_diameter / scaling_factor();
            let l2 = v.x * v.x + v.y * v.y;
            // Shift by no more than a nozzle diameter.
            // FIXME Hiding the seams will not work nicely for very densely discretized contours!
            // BBS. shorten the travel distant before the wipe path
            let threshold = 0.2;
            let mut pt = Point::new((p1.x + v.x * threshold) as i64, (p1.y + v.y * threshold) as i64);
            if nd * nd < l2 {
                let ratio = nd / l2.sqrt();
                pt = Point::new((p1.x + threshold * v.x * ratio) as i64, (p1.y + threshold * v.y * ratio) as i64);
            }
            let pt = pt.rotate_around_fast_round_up(angle, front[0]);
            // generate the travel move
            gcode += &self.m_writer.extrude_to_xy(self.point_to_gcode(pt), 0.0, "move inwards before travel", true);
        }

        Ok(gcode)
    }

    /// GCode.cpp:7441-7506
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
        self.extrude_path(fake_path_wipe, "move inwards before retraction/seam", speed)
    }

    /// GCode.cpp:7645-7689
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

        // BBS
        if self.m_wipe.enable {
            self.set_wipe_path(&multipath.paths);
            self.m_wipe.path.reverse();
        }

        Ok(gcode)
    }

    /// GCode.cpp:7691-7705
    pub(super) fn extrude_entity(
        &mut self,
        entity: &ExtrusionEntityType,
        description: &str,
        speed: f64,
        region_perimeters: &[&ExtrusionEntityType],
    ) -> ExportResult<String> {
        match entity {
            ExtrusionEntityType::Path(path) => self.extrude_path(path.clone(), description, speed),
            ExtrusionEntityType::MultiPath(multipath) => self.extrude_multi_path(multipath, description, speed),
            ExtrusionEntityType::Loop(extrusion_loop) => self.extrude_loop(extrusion_loop.clone(), description, speed, region_perimeters, None),
            ExtrusionEntityType::Collection(_) => Err("Invalid argument supplied to extrude()".into()),
        }
    }

    /// GCode.cpp:7707-7720
    pub(super) fn extrude_path(&mut self, path: ExtrusionPath, description: &str, speed: f64) -> ExportResult<String> {
        // Orca: Reset average multipath flow as this is a single line, single extrude volumetric speed path
        self.m_multi_flow_segment_path_pa_set = false;
        self.m_multi_flow_segment_path_average_mm3_per_mm = 0.0;
        let gcode = self._extrude(&path, None, description, speed)?;
        if self.m_wipe.enable {
            self.m_wipe.path = path.polyline;
            self.m_wipe.path.reverse();
        }

        Ok(gcode)
    }

    /// GCode.cpp:7723-7742. Extrude perimeters: Decide where to put seams (hide or align seams).
    pub(super) fn extrude_perimeters(&mut self, by_region: &[Region<'_>], is_first_layer: bool, is_infill_first: bool) -> ExportResult<String> {
        let mut gcode = String::new();
        for (region_id, region) in by_region.iter().enumerate() {
            if region.perimeters.is_empty() {
                continue;
            }
            self.m_config.apply(region_config(self.print.get_print_region(region_id)), false);
            // BBS: for first layer, we always print wall firstly to get better bed adhesive force
            // This behaviour is same with cura
            let should_print = if is_first_layer { !is_infill_first } else { self.m_config.boolean("is_infill_first") == is_infill_first };
            if !should_print {
                continue;
            }

            for ee in &region.perimeters {
                gcode += &self.extrude_entity(ee, "perimeter", -1.0, &region.perimeters)?;
            }
        }
        Ok(gcode)
    }

    /// GCode.cpp:7745-7771. Chain the paths hierarchically by a greedy algorithm to minimize a travel distance.
    pub(super) fn extrude_infill(&mut self, by_region: &[Region<'_>], ironing: bool) -> ExportResult<String> {
        let mut gcode = String::new();
        let extrusion_name = if ironing { "ironing" } else { "infill" };
        for (region_id, region) in by_region.iter().enumerate() {
            let extrusions: Vec<&ExtrusionEntityType> =
                region.infills.iter().copied().filter(|ee| (entity_role(ee) == ExtrusionRole::Ironing) == ironing).collect();
            if extrusions.is_empty() {
                continue;
            }
            self.m_config.apply(region_config(self.print.get_print_region(region_id)), false);
            let extrusions = extrusions.into_iter().map(|ee| (ReversedEntities::key(ee), ee.clone()));
            for ChainedEntity { entity: fill, .. } in &self.m_reversed.chain_and_reorder(extrusions, None, &self.m_last_pos) {
                if let ExtrusionEntityType::Collection(eec) = fill {
                    for ee in &eec.chained_path_from_self(&self.m_last_pos, ExtrusionRole::Mixed).entities {
                        gcode += &self.extrude_entity(ee, extrusion_name, -1.0, &[])?;
                    }
                } else {
                    gcode += &self.extrude_entity(fill, extrusion_name, -1.0, &[])?;
                }
            }
        }
        Ok(gcode)
    }

    /// GCode.cpp:7773-7828
    pub(super) fn extrude_support(&mut self, support_fills: &ExtrusionEntityCollection, support_extrusion_role: ExtrusionRole) -> ExportResult<String> {
        self.extrude_support_of(support_fills, support_extrusion_role, None)
    }

    /// `extrude_support()` of a collection of the print, or of the one `parent` holds.
    fn extrude_support_of(
        &mut self,
        support_fills: &ExtrusionEntityCollection,
        support_extrusion_role: ExtrusionRole,
        parent: Option<&ChainedEntity>,
    ) -> ExportResult<String> {
        let mut gcode = String::new();
        let extrusions: Vec<(u64, ExtrusionEntityType)> = support_fills
            .entities
            .iter()
            .enumerate()
            .filter(|(_, ee)| {
                let role = entity_role(ee);
                role == support_extrusion_role
                    || (role == ExtrusionRole::SupportTransition && support_extrusion_role == ExtrusionRole::SupportMaterial)
                    || (support_extrusion_role == ExtrusionRole::Mixed && role != ExtrusionRole::Ironing)
            })
            .map(|(index, ee)| {
                let key = parent.map_or_else(|| ReversedEntities::key(ee), |parent| ReversedEntities::key_within(parent, index, support_fills.entities.len()));
                (key, ee.clone())
            })
            .collect();
        if extrusions.is_empty() {
            return Ok(gcode);
        }

        for chained in &self.m_reversed.chain_and_reorder(extrusions.into_iter(), parent, &self.m_last_pos) {
            let ee = &chained.entity;
            let label = match entity_role(ee) {
                ExtrusionRole::SupportMaterial => "support material",
                ExtrusionRole::SupportMaterialInterface => "support material interface",
                ExtrusionRole::Ironing => "support ironing",
                _ => "support transition",
            };
            // BBS
            let speed = -1.0;
            gcode += &match ee {
                ExtrusionEntityType::Path(path) => self.extrude_path(path.clone(), label, speed)?,
                ExtrusionEntityType::MultiPath(multipath) => self.extrude_multi_path(multipath, label, speed)?,
                ExtrusionEntityType::Loop(extrusion_loop) => self.extrude_loop(extrusion_loop.clone(), label, speed, &[], None)?,
                ExtrusionEntityType::Collection(collection) => self.extrude_support_of(collection, support_extrusion_role, Some(chained))?,
            };
        }
        Ok(gcode)
    }

    /// GCode.cpp:7891-7908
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

    /// `process_flow_value` of an option that may be a percentage.
    pub(super) fn process_flow_percent(&self, key: &str) -> FloatOrPercent {
        self.m_config.flow_float_or_percent(key, ConfigFlowDomain::Process, self.m_writer.extruder_id_or_0())
    }

    /// `process_flow_value` of a `ConfigOptionBools`.
    fn process_flow_bool(&self, key: &str) -> bool {
        self.m_config.flow_bool(key, ConfigFlowDomain::Process, self.m_writer.extruder_id_or_0())
    }

    /// `EXTRUDER_CONFIG(adaptive_pressure_advance) && get_value_at(m_config, m_config.enable_pressure_advance, ...)`
    fn adaptive_pressure_advance(&self) -> bool {
        let extruder_id = self.m_writer.extruder_id_or_0();
        self.m_config.bool_at("adaptive_pressure_advance", extruder_id as usize)
            && self.m_config.flow_bool("enable_pressure_advance", ConfigFlowDomain::Filament, extruder_id)
    }

    /// The line that asks the post processor of adaptive pressure advance for a new value.
    fn pa_change_line(&self, role: ExtrusionRole, mm3_per_mm: f64, acceleration: u32, role_change: bool, overhang_perimeter: bool) -> String {
        format!(
            ";{}T{} MM3MM:{} ACCEL:{} BR:{} RC:{} OV:{}\n",
            self.tag(ETags::PaChange),
            self.m_writer.extruder_id_or_0(),
            format_g(mm3_per_mm, 6),
            acceleration,
            (role == ExtrusionRole::BridgeInfill || role == ExtrusionRole::OverhangPerimeter) as i32,
            role_change as i32,
            overhang_perimeter as i32
        )
    }

    /// GCode.cpp:7961-8016: the acceleration and the jerk of a path.
    fn acceleration_and_jerk(&self, role: ExtrusionRole) -> (u32, f64) {
        let mut acceleration_i = 0;
        let mut jerk = 0.0;
        // adjust acceleration
        let default_acceleration = self.process_flow_value("default_acceleration");
        if default_acceleration > 0.0 {
            // Snapmaker: flow variant -- resolve ratio_over (percent) accelerations against their base
            // for the active variant. FloatOrPercent has no get_abs_value, so resolve by hand.
            let outer_wall_acc = self.process_flow_value("outer_wall_acceleration");
            let bridge_acc = percent_of(self.process_flow_percent("bridge_acceleration"), outer_wall_acc);
            let sparse_acc = percent_of(self.process_flow_percent("sparse_infill_acceleration"), default_acceleration);
            let solid_acc = percent_of(self.process_flow_percent("internal_solid_infill_acceleration"), default_acceleration);
            let initial_layer_acceleration = self.process_flow_value("initial_layer_acceleration");
            let inner_wall_acceleration = self.process_flow_value("inner_wall_acceleration");
            let top_surface_acceleration = self.process_flow_value("top_surface_acceleration");
            let acceleration = if self.on_first_layer() && initial_layer_acceleration > 0.0 {
                initial_layer_acceleration
            } else if bridge_acc > 0.0 && is_bridge(role) {
                bridge_acc
            } else if sparse_acc > 0.0 && role == ExtrusionRole::InternalInfill {
                sparse_acc
            } else if solid_acc > 0.0 && role == ExtrusionRole::SolidInfill {
                solid_acc
            } else if outer_wall_acc > 0.0 && role == ExtrusionRole::ExternalPerimeter {
                outer_wall_acc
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
        let default_jerk = self.process_flow_value("default_jerk");
        if default_jerk > 0.0 {
            let initial_layer_jerk = self.process_flow_value("initial_layer_jerk");
            let outer_wall_jerk = self.process_flow_value("outer_wall_jerk");
            let inner_wall_jerk = self.process_flow_value("inner_wall_jerk");
            let top_surface_jerk = self.process_flow_value("top_surface_jerk");
            let infill_jerk = self.process_flow_value("infill_jerk");
            jerk = if self.on_first_layer() && initial_layer_jerk > 0.0 {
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

    /// GCode.cpp:8053-8093: the speed of a path when the caller gives none.
    fn speed_of_role(&self, role: ExtrusionRole, sloped: bool) -> ExportResult<f64> {
        let scarf = |speed: f64| {
            if sloped {
                cpp_min(speed, self.m_config.float_or_percent("scarf_joint_speed").get_abs_value(speed))
            } else {
                speed
            }
        };
        if role == ExtrusionRole::InternalBridgeInfill {
            return Ok(percent_of(self.process_flow_percent("internal_bridge_speed"), self.process_flow_value("bridge_speed")));
        }
        Ok(match role {
            ExtrusionRole::Perimeter => scarf(self.process_flow_value("inner_wall_speed")),
            ExtrusionRole::ExternalPerimeter => scarf(self.process_flow_value("outer_wall_speed")),
            // Use independent speed for support transition layers (not bridge_speed)
            ExtrusionRole::SupportTransition => self.process_flow_value("support_transition_speed"),
            ExtrusionRole::OverhangPerimeter | ExtrusionRole::BridgeInfill => self.process_flow_value("bridge_speed"),
            ExtrusionRole::InternalInfill => self.process_flow_value("sparse_infill_speed"),
            // TEMP: FloatingVerticalShell comes from Bambu Studio's fills, until Snapmaker Orca's are ported
            ExtrusionRole::SolidInfill | ExtrusionRole::FloatingVerticalShell => self.process_flow_value("internal_solid_infill_speed"),
            ExtrusionRole::TopSolidInfill => self.process_flow_value("top_surface_speed"),
            ExtrusionRole::Ironing => self.process_flow_value("ironing_speed"),
            ExtrusionRole::BottomSurface => self.process_flow_value("initial_layer_infill_speed"),
            ExtrusionRole::GapFill => self.process_flow_value("gap_infill_speed"),
            ExtrusionRole::SupportMaterial => self.process_flow_value("support_speed"),
            ExtrusionRole::SupportMaterialInterface => self.process_flow_value("support_interface_speed"),
            _ => return Err(Thrown::invalid_argument("Invalid speed".to_owned())),
        })
    }

    /// GCode.cpp:8164-8216: the points of a wall or bridge with the speed of each of its segments.
    fn overhang_speeds(&self, path: &ExtrusionPath, sloped: bool, speed: f64, filament_max_volumetric_speed: f64, mm3_per_mm: f64) -> Vec<ProcessedPoint> {
        let is_external = path.role == ExtrusionRole::ExternalPerimeter;
        let mut ref_speed = self.process_flow_value(if is_external { "outer_wall_speed" } else { "inner_wall_speed" });
        if ref_speed == 0.0 {
            ref_speed = filament_max_volumetric_speed / mm3_per_mm;
        }
        if filament_max_volumetric_speed > 0.0 {
            ref_speed = cpp_min(ref_speed, filament_max_volumetric_speed / mm3_per_mm);
        }
        if sloped {
            ref_speed = cpp_min(ref_speed, self.m_config.float_or_percent("scarf_joint_speed").get_abs_value(ref_speed));
        }

        // Snapmaker: flow variant -- overhang speed keys are vector options;
        let overhang = |key: &str| {
            let speed = percent_of(self.process_flow_percent(key), ref_speed);
            if speed < 0.5 {
                100.0
            } else {
                speed * 100.0 / ref_speed
            }
        };
        let overhang_4_4 = overhang("overhang_4_4_speed");
        let slowdown_for_curled_perimeters = self.process_flow_bool("slowdown_for_curled_perimeters");
        if crate::pin_e8f1aa0!("OVERHANG_SPEED") {
            // GCode.cpp:8182-8212
            let totally = percent_of(self.process_flow_percent("overhang_totally_speed"), ref_speed);
            let totally = if totally > 0.5 { totally * 100.0 / ref_speed } else { overhang_4_4 };
            let dynamic_overhang_speeds =
                [100.0, overhang("overhang_1_4_speed"), overhang("overhang_2_4_speed"), overhang("overhang_3_4_speed"), overhang_4_4, totally];
            return self.m_extrusion_quality_estimator.estimate_extrusion_quality(
                path,
                &[100.0, 90.0, 75.0, 50.0, 25.0, 0.0],
                &dynamic_overhang_speeds,
                ref_speed as f32,
                speed as f32,
                slowdown_for_curled_perimeters,
            );
        }
        let last = if slowdown_for_curled_perimeters {
            overhang_4_4
        } else {
            self.process_flow_value("bridge_speed") * 100.0 / ref_speed
        };
        let overlap_levels = [90.0, 75.0, 50.0, 25.0, 13.0, 0.0];
        let dynamic_overhang_speeds =
            [100.0, overhang("overhang_1_4_speed"), overhang("overhang_2_4_speed"), overhang("overhang_3_4_speed"), overhang_4_4, last];
        self.m_extrusion_quality_estimator.estimate_extrusion_quality(
            path,
            &overlap_levels,
            &dynamic_overhang_speeds,
            ref_speed as f32,
            speed as f32,
            slowdown_for_curled_perimeters,
        )
    }

    /// GCode.cpp:8380-8398, the function `append_role_based_fan_marker` of `_extrude`. The role is known by its marker.
    fn append_role_based_fan_marker(&mut self, gcode: &mut String, marker_prefix: &'static str, fan_on: bool) {
        if fan_on {
            if self.m_is_role_based_fan_on.insert(marker_prefix) {
                *gcode += &format!(";{marker_prefix}_FAN_START\n");
            }
        } else if self.m_is_role_based_fan_on.remove(marker_prefix) {
            *gcode += &format!(";{marker_prefix}_FAN_END\n");
        }
    }

    /// GCode.cpp:8399-8405, the function `apply_role_based_fan_speed` of `_extrude`.
    fn apply_role_based_fan_speed(&mut self, gcode: &mut String, role: ExtrusionRole) {
        let extruder_id = self.m_writer.extruder_id_or_0() as usize;
        let supp_interface_fan_speed = self.m_config.int_at("support_material_interface_fan_speed", extruder_id);
        let ironing_fan_speed = self.m_config.int_at("ironing_fan_speed", extruder_id);
        self.append_role_based_fan_marker(gcode, "_SUPP_INTERFACE", supp_interface_fan_speed >= 0 && role == ExtrusionRole::SupportMaterialInterface);
        self.append_role_based_fan_marker(gcode, "_IRONING", ironing_fan_speed >= 0 && role == ExtrusionRole::Ironing);
    }

    /// The extruded length of a segment, corrected for small areas, and its comment.
    fn segment_extrusion(&self, path: &ExtrusionPath, needs_safc: bool, e_per_mm: f64, line_length: f64, description: &str) -> (f64, String) {
        let mut d_e = e_per_mm * line_length;
        let mut comment = if full_gcode_comment() { description.to_string() } else { String::new() };
        if let Some(compensator) = self.m_small_area_infill_flow_compensator.as_ref().filter(|_| needs_safc) {
            let old_e = d_e;
            d_e = compensator.modify_flow(line_length, d_e, path.role);

            if self.m_config.boolean("gcode_comments") && old_e > 0.0 && old_e != d_e && full_gcode_comment() {
                comment += &format!(" | Old Flow Value: {old_e:.5} Length: {line_length:.5}");
            }
        }
        (d_e, comment)
    }

    /// GCode.cpp:7910-8690. `sloped` is the path itself when it is an `ExtrusionPathSloped`.
    ///
    /// FIDELITY-NOTE: the acceleration rule of the pointillism paths is left out, which the shared layers do not have.
    pub(super) fn _extrude(&mut self, path: &ExtrusionPath, sloped: Option<&ExtrusionPathSloped>, description: &str, mut speed: f64) -> ExportResult<String> {
        let mut gcode = String::new();
        let role = path.role;

        let description = if is_bridge(role) { format!("{description} (bridge)") } else { description.to_string() };

        let path_height = path.height as f32;
        let nominal_z = self.m_nominal_z;
        let get_sloped_z = |z_ratio: f64| lerp(&(nominal_z - path_height as f64), &nominal_z, z_ratio);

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
            let z = sloped.map(|sloped| get_sloped_z(sloped.slope_begin.z_ratio));
            gcode += &self.travel_to(path.first_point(), role, &comment, z);
            self.m_need_change_layer_lift_z = false;
            // Orca: force restore Z after unknown last pos
            if last_pos_undefined && !slope_need_z_travel {
                gcode += &self.m_writer.travel_to_z(self.m_last_layer_z as f64, "force restore Z after unknown last pos", true);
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
        let (acceleration_i, jerk) = self.acceleration_and_jerk(role);
        if self.m_writer.get_gcode_flavor() == GCodeFlavor::GcfKlipper {
            gcode += &self.m_writer.set_accel_and_jerk(acceleration_i, jerk);
        } else {
            gcode += &self.m_writer.set_print_acceleration(acceleration_i);
            gcode += &self.m_writer.set_jerk_xy(jerk);
        }

        // calculate effective extrusion length per distance unit (e_per_mm)
        let extruder_id = self.m_writer.extruder_id_or_0();
        let filament_flow_ratio = self.filament_flow_value("filament_flow_ratio");
        // We set _mm3_per_mm to effectove flow = Geometric volume * print flow ratio * filament flow ratio * role-based-flow-ratios
        let mut mm3_per_mm = path.mm3_per_mm * self.m_config.float("print_flow_ratio");
        mm3_per_mm *= filament_flow_ratio;
        if role == ExtrusionRole::TopSolidInfill {
            mm3_per_mm *= self.m_config.float("top_solid_infill_flow_ratio");
        } else if role == ExtrusionRole::BottomSurface {
            mm3_per_mm *= self.m_config.float("bottom_solid_infill_flow_ratio");
        } else if role == ExtrusionRole::InternalBridgeInfill {
            mm3_per_mm *= self.m_config.float("internal_bridge_flow");
        } else if role == ExtrusionRole::SupportTransition {
            // Apply independent flow ratio for support transition layers
            mm3_per_mm *= self.m_config.float_or_percent("support_transition_flow_ratio").get_abs_value(1.0);
        } else if sloped.is_some() {
            mm3_per_mm *= self.m_config.float("scarf_joint_flow_ratio");
        }
        // Effective extrusion length per distance unit = (filament_flow_ratio/cross_section) * mm3_per_mm / print flow ratio
        // m_writer.extruder()->e_per_mm3() below is (filament flow ratio / cross-sectional area)
        let mut e_per_mm = self.m_writer.extruder().map_or(0.0, |extruder| extruder.e_per_mm3()) * mm3_per_mm;
        e_per_mm /= filament_flow_ratio;

        // set speed
        if speed == -1.0 {
            speed = self.speed_of_role(role, sloped.is_some())?;
        }
        let filament_max_volumetric_speed = self.filament_flow_value("filament_max_volumetric_speed");
        // BBS: if not set the speed, then use the filament_max_volumetric_speed directly
        if speed == 0.0 {
            speed = filament_max_volumetric_speed / mm3_per_mm;
        }
        let slow_down_layers = self.m_config.flow_int("slow_down_layers", ConfigFlowDomain::Process, extruder_id);
        if self.on_first_layer() {
            // BBS: for solid infill of initial layer, speed can be higher as long as
            // wall lines have be attached
            if role != ExtrusionRole::BottomSurface {
                speed = self.process_flow_value("initial_layer_speed");
            }
        } else if slow_down_layers > 1 {
            // Subtract raft layers so the slow-down count starts from the first model layer
            let object = &self.print.objects()[self.m_layer_object_idx];
            let raft_layers = crate::print::raft_layers(object) as i32;
            let layer = self.layer_id() - raft_layers;
            if layer >= 0 && layer < slow_down_layers {
                // `m_config.get_abs_value(key)`: the first value of the vector
                let first_layer_speed = self.m_config.float_at(if is_perimeter(role) { "initial_layer_speed" } else { "initial_layer_infill_speed" }, 0);
                if first_layer_speed < speed {
                    speed = cpp_min(speed, lerp(&first_layer_speed, &speed, layer as f64 / slow_down_layers as f64));
                }
            }
        }
        // Override skirt speed if set
        if role == ExtrusionRole::Skirt {
            let skirt_speed = ConfigBase::get_abs_value(&self.m_config, "skirt_speed").map_err(|e| e.to_string())?;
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

            // if still in avoidance mode and under “max”, clamp to “min”
            if self.m_resonance_avoidance && speed <= max_resonance_avoidance_speed {
                speed = cpp_min(speed, self.m_config.float("min_resonance_avoidance_speed"));
            }

            // reset flag for next segment
            self.m_resonance_avoidance = true;
        }

        let mut new_points: Vec<ProcessedPoint> = Vec::new();
        if self.process_flow_bool("enable_overhang_speed") && !self.on_first_layer()
            && (is_perimeter(role) || (is_bridge(role) && !crate::pin_e8f1aa0!("OVERHANG_SPEED")))
        {
            new_points = self.overhang_speeds(path, sloped.is_some(), speed, filament_max_volumetric_speed, mm3_per_mm);
        }
        // Ignore small speed variations (under 1mm/sec)
        let variable_speed = new_points.iter().any(|p| (p.speed as f64 - speed).abs() > 1.0);

        let f = speed * 60.0; // convert mm/sec to mm/min

        // Orca: Dynamic PA
        // If adaptive PA is enabled, by default evaluate PA on all extrusion moves
        let role_change = self.m_last_extrusion_role != role;
        // If we have already emmited a PA change because the m_multi_flow_segment_path_pa_set is set
        // skip re-issuing the PA change tag.
        // TODO: Explore forcing evaluation of PA if a role change is happening mid extrusion.
        let adaptive_pa = self.adaptive_pressure_advance();
        let is_pa_calib = crate::calib::is_pa_calib(self.calib_mode());
        let evaluate_adaptive_pa = !is_pa_calib && adaptive_pa && (!self.m_multi_flow_segment_path_pa_set || role_change);
        // Orca: End of dynamic PA trigger flag segment

        // Orca: process custom gcode for extrusion role change
        if role_change && !self.m_config.string("change_extrusion_role_gcode").is_empty() {
            let mut config = DynamicConfig::default();
            let role_string = |role| Box::new(ConfigOptionString::with_value(Self::extrusion_role_to_string_for_parser(role).to_string()));
            config.set_key_value("extrusion_role", role_string(role));
            config.set_key_value("last_extrusion_role", role_string(self.m_last_extrusion_role));
            config.set_key_value("layer_num", Box::new(ConfigOptionInt::with_value(self.m_layer_index + 1)));
            let layer_z = self.m_layer.map_or(self.m_last_height as f64, |layer| layer.print_z);
            config.set_key_value("layer_z", Box::new(ConfigOptionFloat::with_value(layer_z)));
            let templ = self.m_config.string("change_extrusion_role_gcode").to_string();
            gcode += &self.placeholder_parser_process("change_extrusion_role_gcode", &templ, extruder_id, Some(&config));
            gcode.push('\n');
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

        if last_was_wipe_tower || (self.m_last_height - path_height).abs() as f64 > EPSILON {
            self.m_last_height = path_height;
            gcode += &self.tag_line(ETags::Height, &format_g(path_height as f64, 6));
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

        let overhang_fan_threshold = self.m_config.int_at("overhang_fan_threshold", extruder_id as usize);
        let enable_overhang_bridge_fan = self.m_config.bool_at("enable_overhang_bridge_fan", extruder_id as usize);

        let mut comment = String::new();
        if self.m_enable_cooling_markers {
            let min_overlap = new_points.iter().fold(f32::MAX, |min_overlap, point| cpp_min(min_overlap, point.overlap));
            if !crate::pin_e8f1aa0!("COOLING")
                || participates_in_cooling(self.m_config.int_at("overhang_threshold_participating_cooling", extruder_id as usize), min_overlap, role)
            {
                comment += ";_EXTRUDE_SET_SPEED";
            }
            if role == ExtrusionRole::ExternalPerimeter {
                comment += ";_EXTERNAL_PERIMETER";
            }
        }

        let needs_safc = self.need_safc(path);
        let adaptive_pa_overhangs = adaptive_pa && self.m_config.bool_at("adaptive_pressure_advance_overhangs", extruder_id as usize);
        let gcode_comments = self.m_config.boolean("gcode_comments");

        if !variable_speed {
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
                    // BBS: Overhang_threshold_none means Overhang_threshold_1_4 and forcing cooling for all external
                    // perimeter
                    let fan_on = (overhang_fan_threshold == OVERHANG_THRESHOLD_NONE && role == ExtrusionRole::ExternalPerimeter)
                        || role == ExtrusionRole::BridgeInfill
                        || role == ExtrusionRole::OverhangPerimeter; // ORCA: Add support for separate internal bridge fan speed control
                    self.append_role_based_fan_marker(&mut gcode, "_OVERHANG", fan_on);

                    // ORCA: Add support for separate internal bridge fan speed control
                    self.append_role_based_fan_marker(&mut gcode, "_INTERNAL_BRIDGE", role == ExtrusionRole::InternalBridgeInfill);
                }

                self.apply_role_based_fan_speed(&mut gcode, role);
            }
            // BBS: use G1 if not enable arc fitting or has no arc fitting result or in spiral_mode mode or we are doing sloped extrusion
            // Attention: G2 and G3 is not supported in spiral_mode mode
            if !self.m_config.boolean("enable_arc_fitting")
                || path.polyline.fitting_result.is_empty()
                || self.m_config.boolean("spiral_mode")
                || sloped.is_some()
            {
                let mut path_length = 0.0;
                let total_length = if sloped.is_none() { 0.0 } else { path.polyline.length() * scaling_factor() };
                for line in path.polyline.lines() {
                    let line_length = line.length() * scaling_factor();
                    if line_length < EPSILON {
                        continue;
                    }
                    path_length += line_length;
                    let (d_e, line_comment) = self.segment_extrusion(path, needs_safc, e_per_mm, line_length, &description);
                    let dest2d = self.point_to_gcode(line.b);
                    gcode += &match sloped {
                        // Normal extrusion
                        None => self.m_writer.extrude_to_xy(dest2d, d_e, &line_comment, path.is_force_no_extrusion()),
                        // Sloped extrusion
                        Some(sloped) => {
                            let slope = sloped.interpolate(path_length / total_length);
                            let dest3d = Vec3d::new(dest2d.x, dest2d.y, get_sloped_z(slope.z_ratio));
                            self.m_writer.extrude_to_xyz(dest3d, d_e * slope.e_ratio, &line_comment, path.is_force_no_extrusion())
                        }
                    };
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
                                let (d_e, line_comment) = self.segment_extrusion(path, needs_safc, e_per_mm, line_length, &description);
                                gcode += &self.m_writer.extrude_to_xy(self.point_to_gcode(line.b), d_e, &line_comment, path.is_force_no_extrusion());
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
                            let (d_e, line_comment) = self.segment_extrusion(path, needs_safc, e_per_mm, arc_length, &description);
                            gcode += &self.m_writer.extrude_arc_to_xy(
                                self.point_to_gcode(arc.end_point),
                                center_offset,
                                d_e,
                                arc.direction == ArcDirection::CounterClockwise,
                                &line_comment,
                                path.is_force_no_extrusion(),
                            );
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
                total_length = Polyline::from_points(new_points.iter().map(|pp| pp.p).collect()).length() * scaling_factor();
            }
            gcode += &self.m_writer.set_speed(last_set_speed, "", &comment);
            let mut prev = self.point_to_gcode_quantized(new_points[0].p);
            let mut pre_fan_enabled = false;
            if self.m_enable_cooling_markers && enable_overhang_bridge_fan {
                pre_fan_enabled = check_overhang_fan(overhang_fan_threshold, new_points[0].overlap, role);
            }

            // ORCA: Add support for separate internal bridge fan speed control
            if role == ExtrusionRole::InternalBridgeInfill {
                pre_fan_enabled = true;
            }

            let mut path_length = 0.0;
            for pair in new_points.windows(2) {
                let (pre_processed_point, processed_point) = (&pair[0], &pair[1]);
                let p = self.point_to_gcode_quantized(processed_point.p);
                if self.m_enable_cooling_markers {
                    if enable_overhang_bridge_fan {
                        let cur_fan_enabled = check_overhang_fan(overhang_fan_threshold, processed_point.overlap, role);
                        self.append_role_based_fan_marker(&mut gcode, "_OVERHANG", pre_fan_enabled && cur_fan_enabled);
                        pre_fan_enabled = cur_fan_enabled;

                        // ORCA: Add support for separate internal bridge fan speed control
                        self.append_role_based_fan_marker(&mut gcode, "_INTERNAL_BRIDGE", role == ExtrusionRole::InternalBridgeInfill);
                    }

                    self.apply_role_based_fan_speed(&mut gcode, role);
                }

                let delta = Vec2d::new(p.x - prev.x, p.y - prev.y);
                let line_length = (delta.x * delta.x + delta.y * delta.y).sqrt();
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
                let (d_e, line_comment) = self.segment_extrusion(path, needs_safc, e_per_mm, line_length, &description);
                gcode += &match sloped {
                    // Normal extrusion
                    None => self.m_writer.extrude_to_xy(p, d_e, &line_comment, false),
                    // Sloped extrusion
                    Some(sloped) => {
                        let slope = sloped.interpolate(path_length / total_length);
                        let dest3d = Vec3d::new(p.x, p.y, get_sloped_z(slope.z_ratio));
                        self.m_writer.extrude_to_xyz(dest3d, d_e * slope.e_ratio, &line_comment, false)
                    }
                };

                prev = p;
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

/// GCode.cpp:8357-8372: whether the cooling may slow a path down. `min_overlap` is the smallest overlap of its points with
/// the layer below, the largest float where it is not known.
///
///  { "0%",  Overhang_threshold_participating_cooling_none },
///  { "10%", Overhang_threshold_participating_cooling_1_4  },
///  { "25%", Overhang_threshold_participating_cooling_2_4  },
///  { "50%", Overhang_threshold_participating_cooling_3_4  },
///  { "75%", Overhang_threshold_participating_cooling_4_4  },
///  { "95%", Overhang_threshold_participating_cooling_bridge }
fn participates_in_cooling(overhang_boundary_for_cooling: i32, min_overlap: f32, role: ExtrusionRole) -> bool {
    if is_bridge(role) {
        return false;
    }
    match overhang_boundary_for_cooling {
        0 => min_overlap > 0.9,
        1 => min_overlap > 0.75,
        2 => min_overlap > 0.5,
        3 => min_overlap > 0.25,
        4 => min_overlap > 0.05,
        _ => true,
    }
}

/// GCode.cpp:8333-8353, the function `check_overhang_fan` of `_extrude`.
///
///  { "0%", Overhang_threshold_none },
///  { "10%", Overhang_threshold_1_4 },
///  { "25%", Overhang_threshold_2_4 },
///  { "50%", Overhang_threshold_3_4 },
///  { "75%", Overhang_threshold_4_4 },
///  { "95%", Overhang_threshold_bridge }
fn check_overhang_fan(overhang_fan_threshold: i32, overlap: f32, role: ExtrusionRole) -> bool {
    if role == ExtrusionRole::BridgeInfill || role == ExtrusionRole::OverhangPerimeter {
        // ORCA: Split out bridge infill to internal and external to apply separate fan settings
        return true;
    }
    match overhang_fan_threshold {
        1 => overlap <= 0.9,
        2 => overlap <= 0.75,
        3 => overlap <= 0.5,
        4 => overlap <= 0.25,
        5 => overlap <= 0.05,
        OVERHANG_THRESHOLD_NONE => role == ExtrusionRole::ExternalPerimeter,
        _ => false,
    }
}
