//! WipeTower.cpp:731-1638 `class WipeTowerWriter`: the G-code of the prime tower, in the tower's own frame.
//!
//! Left out, since only code that the pinned source compiles out calls them: `disable_linear_advance`,
//! `suppress_preview`, `resume_preview`, `load_move_x_advanced`, `z_hop`, `z_hop_reset`, `ram`, `cool`,
//! `set_extruder_temp`, `wait`, `set_extruder_trimpot` and `set_fan`, and `set_z`, which only `z_hop` reads.

use super::{flush_planner_queue_command, BoxCoordinates, Extrusion, Vec2f, WipeTower, WT_EPSILON};
use crate::g_code_writer::GCodeWriter;
use crate::gcode::g_code_processor::{reserved_tag, ETags};
use crate::gcode::wipe_tower2::wall::to_polyline;
use crate::gcode::wipe_tower2::writer::{hypot_f, set_format_e, squared_distance, unscaled_f};
use crate::print_config::enums::GCodeFlavor;
use libslic3r::arc_fitter::EMovePathType;
use libslic3r::circle::{ArcDirection, ArcSegment};
use libslic3r::geometry::{Point, Polygon, Polyline};
use libslic3r::libslic3r::{scaling_factor, EPSILON};
use libslic3r::locales_utils::float_to_string_decimal_point;
use libslic3r::multi_nozzle_utils::LayeredNozzleGroupResult;
use libslic3r_snapmaker::extruder::cpp_max;
use libslic3r_snapmaker::gcode::wipe_tower2::writer::sincos;
use libslic3r_snapmaker::libslic3r::{scaled_coord_of_float, unscale_};
use std::f64::consts::PI;
use std::sync::Arc;

/// WipeTower.cpp:48
const ARC_FIT_SIZE: i32 = 20;

/// WipeTower.cpp:749-751: this class is only used by printers of Bambu Lab, whose tags the writer switches the G-code
/// processor to.
pub(super) fn tag(tag: ETags) -> &'static str {
    reserved_tag(tag, true)
}

/// WipeTower.cpp:50 `enum class LimitFlow`, without `None`, which only code that is compiled out passes. NC: nozzle change
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum LimitFlow {
    LimitPrintFlow,
    LimitRammingFlow,
    LimitRammingFlowNc,
}

/// WipeTower.cpp:388-396 `struct Segment`
struct Segment {
    start: Vec2f,
    end: Vec2f,
    arcsegment: Option<ArcSegment>,
}

/// What the writer reads of the parameters of a filament.
#[derive(Clone, Copy)]
pub struct FilamentLimits {
    pub filament_area: f32,
    pub max_e_speed: f32,
    pub max_e_ramming_speed: (f32, f32),
}

/// The accelerations that `WipeTower::set_for_wipe_tower_writer` gives the writer (2926-2939).
#[derive(Clone)]
pub struct WriterAccelerations {
    pub normal: Vec<u32>,
    pub first_layer_normal: Vec<u32>,
    pub travel: Vec<u32>,
    pub first_layer_travel: Vec<u32>,
    pub max: u32,
    pub accel_to_decel_enable: bool,
    pub accel_to_decel_factor: f32,
}

pub struct WipeTowerWriter {
    m_start_pos: Vec2f,
    m_current_pos: Vec2f,
    m_wipe_path: Vec<Vec2f>,
    m_current_feedrate: f32,
    m_current_tool: usize,
    m_layer_height: f32,
    m_extrusion_flow: f32,
    m_gcode: String,
    m_extrusions: Vec<Extrusion>,
    m_elapsed_time: f32,
    m_internal_angle: f32,
    m_y_shift: f32,
    m_wipe_tower_width: f32,
    m_wipe_tower_depth: f32,
    m_gcode_flavor: GCodeFlavor,
    m_enable_arc_fitting: bool,
    m_filpar: Vec<FilamentLimits>,

    m_accelerations: Arc<WriterAccelerations>,
    m_last_acceleration: u32,
    m_multi_nozzle_group_result: Arc<LayeredNozzleGroupResult>,
    /// The layer for the accelerations and the nozzles; the first one has its own accelerations.
    m_layer_id: i32,
    m_physical_extruder_map: Arc<[i32]>,
}

impl WipeTowerWriter {
    /// 734-758, with the values of `WipeTower::set_for_wipe_tower_writer` (2926-2939)
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        layer_height: f32,
        line_width: f32,
        flavor: GCodeFlavor,
        filament_parameters: Vec<FilamentLimits>,
        enable_arc_fitting: bool,
        accelerations: Arc<WriterAccelerations>,
        multi_nozzle_group_result: Arc<LayeredNozzleGroupResult>,
        layer_id: usize,
        physical_extruder_map: Arc<[i32]>,
    ) -> Self {
        let mut writer = Self {
            m_start_pos: Vec2f::zero(),
            m_current_pos: Vec2f::new(f32::MAX, f32::MAX),
            m_wipe_path: Vec::new(),
            m_current_feedrate: 0.,
            m_current_tool: 0,
            m_layer_height: layer_height,
            m_extrusion_flow: 0.,
            m_gcode: String::new(),
            m_extrusions: Vec::new(),
            m_elapsed_time: 0.,
            m_internal_angle: 0.,
            m_y_shift: 0.,
            m_wipe_tower_width: 0.,
            m_wipe_tower_depth: 0.,
            m_gcode_flavor: flavor,
            m_enable_arc_fitting: enable_arc_fitting,
            m_filpar: filament_parameters,
            m_accelerations: accelerations,
            m_last_acceleration: 0,
            m_multi_nozzle_group_result: multi_nozzle_group_result,
            m_layer_id: layer_id as i32,
            m_physical_extruder_map: physical_extruder_map,
        };
        // don't rely on GCodeAnalyzer knowing the layer height - it knows nothing at priming
        writer.change_analyzer_layer_height(layer_height as f64);
        writer.m_gcode += &format!(
            ";{}{}\n",
            tag(ETags::Role),
            crate::g_code::role_to_string(libslic3r::extrusion_entity::ExtrusionRole::WipeTower)
        );
        writer.change_analyzer_line_width(line_width);
        writer
    }

    /// 760-766
    pub fn change_analyzer_line_width(&mut self, line_width: f32) -> &mut Self {
        self.m_gcode += &format!(";{}{}\n", tag(ETags::Width), float_to_string_decimal_point(line_width as f64, 6));
        self
    }

    /// The note about the layer height, which changes with the flow.
    pub fn change_analyzer_layer_height(&mut self, layer_height: f64) -> &mut Self {
        self.m_gcode += &format!(";{}{}\n", tag(ETags::Height), float_to_string_decimal_point(layer_height, 6));
        self
    }

    /// 780-787
    pub fn set_initial_position(&mut self, pos: Vec2f, width: f32, depth: f32, internal_angle: f32) -> &mut Self {
        self.m_wipe_tower_width = width;
        self.m_wipe_tower_depth = depth;
        self.m_internal_angle = internal_angle;
        self.m_start_pos = self.rotate(pos);
        self.m_current_pos = pos;
        self
    }

    pub fn set_initial_tool(&mut self, tool: usize) -> &mut Self {
        self.m_current_tool = tool;
        self
    }

    pub fn set_extrusion_flow(&mut self, flow: f32) -> &mut Self {
        self.m_extrusion_flow = flow;
        self
    }

    pub fn set_y_shift(&mut self, shift: f32) -> &mut Self {
        self.m_current_pos.y -= shift - self.m_y_shift;
        self.m_y_shift = shift;
        self
    }

    /// 825-832
    pub fn feedrate(&mut self, f: f32) -> &mut Self {
        if f != self.m_current_feedrate {
            let text = self.set_format_f(f);
            self.m_gcode += &format!("G1{text}\n");
        }
        self
    }

    pub fn into_gcode(self) -> (String, Vec<Extrusion>, Vec<Vec2f>) {
        (self.m_gcode, self.m_extrusions, self.m_wipe_path)
    }
    pub fn x(&self) -> f32 {
        self.m_current_pos.x
    }
    pub fn y(&self) -> f32 {
        self.m_current_pos.y
    }
    pub fn pos(&self) -> Vec2f {
        self.m_current_pos
    }
    pub fn start_pos_rotated(&self) -> Vec2f {
        self.m_start_pos
    }
    pub fn pos_rotated(&self) -> Vec2f {
        self.rotate(self.m_current_pos)
    }
    pub fn elapsed_time(&self) -> f32 {
        self.m_elapsed_time
    }

    /// The width of a squished extrusion, corrected for its roundings (868-871). The path for the preview begins at the
    /// current position.
    fn begin_extrusion(&mut self, rotated_current_pos: Vec2f, e: f32, len: f32) -> f32 {
        let width = e * self.m_filpar[0].filament_area / (len * self.m_layer_height);
        let width = self.m_layer_height.mul_add((1. - PI / 4.) as f32, width);
        if self.m_extrusions.last().is_none_or(|last| last.pos != rotated_current_pos) {
            self.m_extrusions.push(Extrusion::new(rotated_current_pos, 0., self.m_current_tool));
        }
        width
    }

    /// 879-908 and 976-1003: the speed, limited by the volumetric flow, the new position and the time.
    fn end_move(&mut self, end: Vec2f, e: f32, len: f32, mut f: f32, limit_flow: LimitFlow) {
        let e_len = if len == 0. { e.abs() } else { len };
        if f != 0. && f != self.m_current_feedrate {
            let e_speed = e / (e_len / f * 60.);
            let par = &self.m_filpar[self.m_current_tool];
            let limit = match limit_flow {
                LimitFlow::LimitPrintFlow => par.max_e_speed,
                LimitFlow::LimitRammingFlow => par.max_e_ramming_speed.0,
                LimitFlow::LimitRammingFlowNc => par.max_e_ramming_speed.1,
            };
            f /= cpp_max(1., e_speed / limit);
            let text = self.set_format_f(f);
            self.m_gcode += &text;
        }

        self.m_current_pos = end;

        // Update the elapsed time with a rough estimate.
        self.m_elapsed_time = (e_len / self.m_current_feedrate).mul_add(60., self.m_elapsed_time);
        self.m_gcode += "\n";
    }

    /// 846-911: extrudes with an explicitly provided amount of extrusion. No call of the C++ asks to count the
    /// length (`record_length`), so the used filament of the tower stays zero.
    fn extrude_explicit(&mut self, x: f32, y: f32, e: f32, f: f32, limit_flow: LimitFlow) -> &mut Self {
        if (x - self.m_current_pos.x).abs() <= EPSILON as f32
            && (y - self.m_current_pos.y).abs() < EPSILON as f32
            && e == 0.
            && (f == 0. || f == self.m_current_feedrate)
        {
            // Neither extrusion nor a travel move.
            return self;
        }

        let len = hypot_f(x - self.m_current_pos.x, y - self.m_current_pos.y);

        // Now do the "internal rotation" with respect to the wipe tower center
        let rotated_current_pos = self.pos_rotated();
        let rot = self.rotate(Vec2f::new(x, y)); // this is where we want to go

        if e > 0. && len > 0. {
            let width = self.begin_extrusion(rotated_current_pos, e, len);
            self.m_extrusions.push(Extrusion::new(rot, width, self.m_current_tool));
        }

        self.set_acceleration(e == 0.);

        self.m_gcode += "G1";
        if (rot.x - rotated_current_pos.x).abs() > EPSILON as f32 {
            self.set_format('X', rot.x);
        }
        if (rot.y - rotated_current_pos.y).abs() > EPSILON as f32 {
            self.set_format('Y', rot.y);
        }
        if e != 0. {
            self.m_gcode += &set_format_e(e);
        }
        self.end_move(Vec2f::new(x, y), e, len, f, limit_flow);
        self
    }

    /// 914-1006 `extrude_arc` and `extrude_arc_explicit`
    fn extrude_arc(&mut self, arc: &ArcSegment, f: f32) {
        let end = Vec2f::new(unscale_(arc.end_point.x as f64) as f32, unscale_(arc.end_point.y as f64) as f32);
        let len = arc.length as f32 * scaling_factor() as f32;
        let e = len * self.m_extrusion_flow;
        if len < EPSILON as f32 && e == 0. && (f == 0. || f == self.m_current_feedrate) {
            // Neither extrusion nor a travel move.
            return;
        }

        // Now do the "internal rotation" with respect to the wipe tower center
        let rotated_current_pos = self.pos_rotated();
        let rot = self.rotate(end); // this is where we want to go

        if e > 0. && len > 0. {
            let width = self.begin_extrusion(rotated_current_pos, e, len);
            for j in 0..ARC_FIT_SIZE {
                let mut cur_angle = ((j as f32 / ARC_FIT_SIZE as f32) as f64).mul_add(arc.angle_radians, arc.polar_start_theta) as f32;
                if cur_angle as f64 > 2. * PI {
                    cur_angle = (cur_angle as f64 - 2. * PI) as f32;
                } else if cur_angle < 0. {
                    cur_angle = (cur_angle as f64 + 2. * PI) as f32;
                }
                let on_circle = |unit: f32| (arc.circle.radius * unit as f64).round() as i64;
                let center = arc.circle.center;
                let tmp = Point::new(center.x + on_circle(cur_angle.cos()), center.y + on_circle(cur_angle.sin()));
                self.m_extrusions.push(Extrusion::new(self.rotate(unscaled_f(&tmp)), width, self.m_current_tool));
            }
            self.m_extrusions.push(Extrusion::new(rot, width, self.m_current_tool));
        }

        self.set_acceleration(e == 0.);

        self.m_gcode += if arc.direction == ArcDirection::CounterClockwise { "G3" } else { "G2" };
        let center_offset = self.rotate(unscaled_f(&arc.circle.center)) - rotated_current_pos;
        self.set_format('X', rot.x);
        self.set_format('Y', rot.y);
        self.set_format('I', center_offset.x);
        self.set_format('J', center_offset.y);
        if e != 0. {
            self.m_gcode += &set_format_e(e);
        }
        self.end_move(end, e, len, f, LimitFlow::LimitPrintFlow);
    }

    /// 1014-1018. `f` = 0 means the current value.
    pub fn travel(&mut self, x: f32, y: f32, f: f32) -> &mut Self {
        self.extrude_explicit(x, y, 0., f, LimitFlow::LimitPrintFlow)
    }
    pub fn travel_to(&mut self, dest: Vec2f, f: f32) -> &mut Self {
        self.travel(dest.x, dest.y, f)
    }

    /// 1021-1026: extrudes a line from the current position with the amount given by `m_extrusion_flow`.
    pub fn extrude_limited(&mut self, x: f32, y: f32, f: f32, limit_flow: LimitFlow) -> &mut Self {
        let e = hypot_f(x - self.m_current_pos.x, y - self.m_current_pos.y) * self.m_extrusion_flow;
        self.extrude_explicit(x, y, e, f, limit_flow)
    }
    pub fn extrude(&mut self, x: f32, y: f32, f: f32) -> &mut Self {
        self.extrude_limited(x, y, f, LimitFlow::LimitPrintFlow)
    }
    pub fn extrude_to(&mut self, dest: Vec2f, f: f32) -> &mut Self {
        self.extrude(dest.x, dest.y, f)
    }

    /// The flow of a bridge, with the note for the G-code check, 1087-1090 and 1104-1106
    fn begin_bridge(&mut self, wipe_tower: &WipeTower) {
        self.set_extrusion_flow(wipe_tower.extrusion_flow(0.2)).change_analyzer_layer_height(0.2);
    }

    /// 1091-1094 and 1112-1114
    fn end_bridge(&mut self, wipe_tower: &WipeTower) {
        let layer_height = self.m_layer_height as f64;
        self.set_extrusion_flow(wipe_tower.get_extrusion_flow()).change_analyzer_layer_height(layer_height);
    }

    /// 1060-1099
    fn rectangle_fill(&mut self, wipe_tower: &WipeTower, ld: Vec2f, width: f32, height: f32, f: f32) {
        let need_change_flow = wipe_tower.need_thick_bridge_flow(ld.y);

        let corners = [ld, ld + Vec2f::new(width, 0.), ld + Vec2f::new(width, height), ld + Vec2f::new(0., height)];
        let mut index_of_closest = 0;
        if self.x() - ld.x > ld.x + width - self.x() {
            // closer to the right
            index_of_closest = 1;
        }
        if self.y() - ld.y > ld.y + height - self.y() {
            // closer to the top
            index_of_closest = if index_of_closest == 0 { 3 } else { 2 };
        }

        self.travel(corners[index_of_closest].x, self.y(), 0.); // travel to the closest corner
        self.travel(self.x(), corners[index_of_closest].y, 0.);

        let mut i = index_of_closest;
        let mut flow_changed = false;
        loop {
            i = (i + 1) % 4;
            if need_change_flow {
                if i == 1 {
                    // using bridge flow in bridge area, and add notes for gcode-check when flow changed
                    self.begin_bridge(wipe_tower);
                    flow_changed = true;
                } else if i == 2 && flow_changed {
                    self.end_bridge(wipe_tower);
                }
            }
            self.extrude_to(corners[i], f);
            if i == index_of_closest {
                return;
            }
        }
    }

    /// 1100-1117
    fn line(&mut self, wipe_tower: &WipeTower, mut p0: Vec2f, mut p1: Vec2f) {
        let need_change_flow = wipe_tower.need_thick_bridge_flow(p0.y);
        if need_change_flow {
            self.begin_bridge(wipe_tower);
        }
        if (self.x() - p0.x).abs() > (self.x() - p1.x).abs() {
            std::mem::swap(&mut p0, &mut p1);
        }
        self.travel(p0.x, self.y(), 0.);
        self.travel(self.x(), p0.y, 0.);
        self.extrude_to(p1, 0.);
        if need_change_flow {
            self.end_bridge(wipe_tower);
        }
    }

    /// 1119-1135. The path of the wipe that follows goes to `finish_rect_wipe_path`.
    pub fn rectangle_fill_box(&mut self, wipe_tower: &WipeTower, fill_box: &BoxCoordinates, finish_rect_wipe_path: &mut Vec<Vec2f>, f: f32) {
        let width = fill_box.rd.x - fill_box.ld.x;
        let height = fill_box.ru.y - fill_box.rd.y;
        let target = if height > wipe_tower.m_perimeter_width - WT_EPSILON {
            self.rectangle_fill(wipe_tower, fill_box.ld, width, height, f);
            next_corner(self.pos(), fill_box)
        } else if height > WT_EPSILON {
            self.line(wipe_tower, fill_box.ld, fill_box.rd);
            if self.pos() == fill_box.ld {
                fill_box.rd
            } else {
                fill_box.ld
            }
        } else {
            return;
        };
        finish_rect_wipe_path.extend([self.pos(), target]);
    }

    /// `get_closet_idx` in 1154-1166 and 1377-1389: the segment that starts closest to the current position.
    fn closest_segment(&self, segments: &[Segment]) -> Option<usize> {
        let mut closest = None;
        let mut min_distance = f32::MAX;
        for (i, segment) in segments.iter().enumerate() {
            let distance = squared_distance(segment.start, self.m_current_pos);
            if distance < min_distance {
                min_distance = distance;
                closest = Some(i);
            }
        }
        closest
    }

    fn extrude_segment(&mut self, segment: &Segment, f: f32) {
        match &segment.arcsegment {
            Some(arc) => self.extrude_arc(arc, f),
            None => {
                self.extrude_to(segment.end, f);
            }
        }
    }

    /// `simplify_by_fitting_arc` with arcs, else `simplify` and `reset_to_linear_move`, 1147-1152 and 1390-1397
    fn fit(&self, pl: &mut Polyline) {
        let resolution = 0.1 / scaling_factor();
        if self.m_enable_arc_fitting {
            pl.simplify_by_fitting_arc(resolution);
        } else {
            pl.simplify(resolution);
            pl.reset_to_linear_move();
        }
    }

    /// 1143-1194
    pub fn polygon(&mut self, wall_polygon: &Polygon, f: f32) -> &mut Self {
        let mut pl = to_polyline(wall_polygon);
        pl.simplify(0.001 / scaling_factor());
        self.fit(&mut pl);

        let segments = segments_of(&pl);
        // Without a segment the C++ returns.
        let Some(index_of_closest) = self.closest_segment(&segments) else {
            return self;
        };
        self.travel_to(segments[index_of_closest].start, 0.); // travel to the closest points
        for segment in segments[index_of_closest..].iter().chain(&segments[..index_of_closest]) {
            self.extrude_segment(segment, f);
        }
        self
    }

    /// 1196-1207
    fn load(&mut self, e: f32, f: f32) -> &mut Self {
        if e == 0. && (f == 0. || f == self.m_current_feedrate) {
            return self;
        }
        self.m_gcode += "G1";
        if e != 0. {
            self.m_gcode += &set_format_e(e);
        }
        if f != 0. && f != self.m_current_feedrate {
            let text = self.set_format_f(f);
            self.m_gcode += &text;
        }
        self.m_gcode += "\n";
        self
    }

    pub fn retract(&mut self, e: f32, f: f32) -> &mut Self {
        self.load(-e, f)
    }

    pub fn set_tool(&mut self, tool: usize) -> &mut Self {
        self.m_current_tool = tool;
        self
    }

    /// 1266-1270: the speed factor override in percent
    pub fn speed_override(&mut self, speed: i32) -> &mut Self {
        self.m_gcode += &format!("M220 S{speed}\n");
        self
    }

    /// 1273-1288. BBS: BBL machine don't support speed backup
    pub fn speed_override_backup(&mut self) -> &mut Self {
        if self.can_back_up_speed_override() {
            self.m_gcode += "M220 B\n";
        }
        self
    }

    pub fn speed_override_restore(&mut self) -> &mut Self {
        if self.can_back_up_speed_override() {
            self.m_gcode += "M220 R\n";
        }
        self
    }

    fn can_back_up_speed_override(&self) -> bool {
        matches!(self.m_gcode_flavor, GCodeFlavor::GcfMarlinLegacy | GCodeFlavor::GcfMarlinFirmware)
    }

    /// 1302-1309. Only called at toolchange boundaries; `format_line_m104` syncs temperature changes itself. On Klipper M400
    /// here only stalls the toolhead over the tower.
    pub fn flush_planner_queue(&mut self) -> &mut Self {
        if self.m_gcode_flavor != GCodeFlavor::GcfKlipper {
            self.m_gcode += flush_planner_queue_command(self.m_gcode_flavor);
        }
        self
    }

    /// Resets the internal extruder counter.
    pub fn reset_extruder(&mut self) -> &mut Self {
        self.m_gcode += "G92 E0\n";
        self
    }

    pub fn comment_with_value(&mut self, comment: &str, value: i32) -> &mut Self {
        self.m_gcode += &format!(";{comment}{value}\n");
        self
    }

    pub fn append(&mut self, text: &str) -> &mut Self {
        self.m_gcode += text;
        self
    }

    pub fn add_wipe_point(&mut self, pt: Vec2f) -> &mut Self {
        self.m_wipe_path.push(self.rotate(pt));
        self
    }

    /// 1356-1367
    pub fn add_wipe_path(&mut self, polygon: &Polygon, mut wipe_dist: f64) -> &mut Self {
        let pos = Point::new(scaled_coord_of_float(self.m_current_pos.x), scaled_coord_of_float(self.m_current_pos.y));
        let mut wipe_path = polygon.split_at_index(polygon.closest_point_index(&pos));
        wipe_path.reverse();
        for i in 0..wipe_path.points.len() {
            if wipe_dist < EPSILON {
                break;
            }
            let p = wipe_path.points[i];
            self.add_wipe_point(unscaled_f(&p));
            if i != 0 {
                let below = wipe_path.points[i - 1];
                let dx = unscale_(p.x as f64) - unscale_(below.x as f64);
                let dy = unscale_(p.y as f64) - unscale_(below.y as f64);
                wipe_dist -= (dx * dx + dy * dy).sqrt();
            }
        }
        self
    }

    /// 1368-1439
    pub fn generate_path(&mut self, pls: &mut [Polyline], feedrate: f32, retract_length: f32, retract_speed: f32) {
        for pl in pls.iter_mut() {
            self.fit(pl);
        }

        let segments: Vec<Segment> = pls.iter().filter(|pl| pl.points.len() >= 2).flat_map(segments_of).collect();
        let Some(index_of_closest) = self.closest_segment(&segments) else {
            return;
        };
        self.travel_to(segments[index_of_closest].start, 0.); // travel to the closest points
        self.extrude_segment(&segments[index_of_closest], feedrate);
        for segment in segments[index_of_closest + 1..].iter().chain(&segments[..index_of_closest]) {
            let len = hypot_f(segment.start.x - self.m_current_pos.x, segment.start.y - self.m_current_pos.y);
            if len as f64 > EPSILON {
                self.retract(retract_length, retract_speed);
                self.travel_to(segment.start, 600.);
                self.retract(-retract_length, retract_speed);
            }
            self.extrude_segment(segment, feedrate);
        }
    }

    /// 1440-1457
    pub fn spiral_flat_ironing(&mut self, center: Vec2f, area: f32, step_length: f32, feedrate: f32) {
        let step = Vec2f::new(step_length, step_length);
        let edge_length = area.sqrt();
        let mut box_max = center + step;
        let mut box_min = center - step;
        let n = (edge_length / step_length / 2.).ceil() as i32;
        for _ in 0..n {
            self.travel(box_max.x, self.m_current_pos.y, feedrate);
            self.travel(self.m_current_pos.x, box_max.y, feedrate);
            self.travel(box_min.x, self.m_current_pos.y, feedrate);
            self.travel(self.m_current_pos.x, box_min.y, feedrate);
            box_max += step;
            box_min = box_min - step;
        }
    }

    /// ` T` and the number the machine has for an extruder, 1467-1468 and 1480-1481. Without one in the map it is left out.
    fn physical_extruder(&self, target_extruder: i32) -> String {
        usize::try_from(target_extruder).ok().and_then(|extruder| self.m_physical_extruder_map.get(extruder)).map_or(String::new(), |t| format!(" T{t}"))
    }

    /// 1459-1475. Every call waits for the queued moves, and none has a comment. N0 means the gcode is generated by slicer.
    pub fn format_line_m104(&mut self, target_temp: i32, target_extruder: i32) -> &mut Self {
        // Not flush_planner_queue_command(): this BBL precool path wants M400, which every flavor it reaches understands, not
        // the zero dwell the other flavors flush with.
        let text = format!("M400\nM104{} S{target_temp} N0\n", self.physical_extruder(target_extruder));
        self.append(&text)
    }

    /// 1477-1488
    pub fn format_line_m109(&mut self, target_temp: i32, target_extruder: i32) -> &mut Self {
        let text = format!("M109{} S{target_temp} N0\n", self.physical_extruder(target_extruder));
        self.append(&text)
    }

    /// 1508-1534 `set_normal_acceleration()` and `set_travel_acceleration()`: the acceleration of the extruder that has the
    /// current filament on this layer. -1 is a filament that the map does not cover.
    fn set_acceleration(&mut self, is_travel: bool) {
        let all = &self.m_accelerations;
        let accelerations = match (is_travel, self.m_layer_id == 0) {
            (false, false) => &all.normal,
            (false, true) => &all.first_layer_normal,
            (true, false) => &all.travel,
            (true, true) => &all.first_layer_travel,
        };
        if accelerations.is_empty() {
            return;
        }
        let extruder_id = self.m_multi_nozzle_group_result.get_extruder_id(self.m_current_tool as i32, self.m_layer_id);
        if let Some(&acceleration) = usize::try_from(extruder_id).ok().and_then(|extruder| accelerations.get(extruder)) {
            self.set_acceleration_impl(acceleration);
        }
    }

    /// 1535-1576
    fn set_acceleration_impl(&mut self, mut acceleration: u32) {
        // Clamp the acceleration to the allowed maximum.
        let max = self.m_accelerations.max;
        if max > 0 && acceleration > max {
            acceleration = max;
        }
        if acceleration == 0 || acceleration == self.m_last_acceleration {
            return;
        }
        self.m_last_acceleration = acceleration;

        self.m_gcode += &match self.m_gcode_flavor {
            // M201: Set max printing acceleration, M202: Set max travel acceleration
            GCodeFlavor::GcfRepetier => format!("M201 X{acceleration} Y{acceleration}\nM202 X{acceleration} Y{acceleration}"),
            // Marlin with separated print/retraction/travel acceleration: use M204 P, we don't want to override travel acc by
            // M204 S (which is deprecated anyway).
            GCodeFlavor::GcfRepRapFirmware | GCodeFlavor::GcfMarlinFirmware => format!("M204 P{acceleration}"),
            GCodeFlavor::GcfKlipper if self.m_accelerations.accel_to_decel_enable => {
                // One line, so Klipper derives the limit from this acceleration rather than the previous one.
                let mut limits = format!("SET_VELOCITY_LIMIT ACCEL={acceleration}");
                GCodeWriter::append_klipper_accel_to_decel(&mut limits, acceleration, self.m_accelerations.accel_to_decel_factor as f64);
                limits
            }
            _ => format!("M204 S{acceleration}"),
        };
        self.m_gcode += "\n";
    }

    /// 1594-1602 and 1621-1622. The new position of the axis is set at the end of the move.
    fn set_format(&mut self, axis: char, value: f32) {
        self.m_gcode += &format!(" {axis}{}", float_to_string_decimal_point(value as f64, 3));
    }

    /// 1612-1617
    fn set_format_f(&mut self, f: f32) -> String {
        self.m_current_feedrate = f;
        format!(" F{}", (f + 0.5).floor() as i32)
    }

    /// 1627-1635: rotates the point around the center of the prime tower by the given angle (in degrees).
    fn rotate(&self, mut pt: Vec2f) -> Vec2f {
        pt.x -= self.m_wipe_tower_width / 2.;
        pt.y += self.m_y_shift - self.m_wipe_tower_depth / 2.;
        let angle = (self.m_internal_angle * (PI / 180.) as f32) as f64;
        let (s, c) = sincos(angle);
        let (x, y) = (pt.x as f64, pt.y as f64);
        Vec2f::new(
            x.mul_add(c, -(y * s)) as f32 + self.m_wipe_tower_width / 2.,
            x.mul_add(s, y * c) as f32 + self.m_wipe_tower_depth / 2.,
        )
    }
}

/// The corner that comes after `pos` in the direction a rectangle is extruded in.
pub(super) fn next_corner(pos: Vec2f, wt_box: &BoxCoordinates) -> Vec2f {
    if pos == wt_box.ld {
        wt_box.rd
    } else if pos == wt_box.rd {
        wt_box.ru
    } else if pos == wt_box.ru {
        wt_box.lu
    } else {
        wt_box.ld
    }
}

/// 1168-1180 and 1400-1416: the lines and arcs of a fitted path
fn segments_of(pl: &Polyline) -> Vec<Segment> {
    let at = |i: usize| unscaled_f(&pl.points[i]);
    let mut segments = Vec::new();
    for fitting in &pl.fitting_result {
        let (beg, end) = (fitting.start_point_index, fitting.end_point_index);
        if fitting.path_type == EMovePathType::LinearMove {
            segments.extend((beg..end).map(|j| Segment { start: at(j), end: at(j + 1), arcsegment: None }));
        } else {
            segments.push(Segment { start: at(beg), end: at(end), arcsegment: Some(fitting.arc_data.clone()) });
        }
    }
    segments
}
