//! WipeTower2.cpp:337-993 `class WipeTowerWriter2`: the G-code of the prime tower, in the tower's own frame.

use super::FilamentParameters;
use crate::gcode::g_code_processor::{reserved_tag, ETags};
use crate::gcode::wipe_tower::{flush_planner_queue_command, wait_command, Extrusion, Vec2f};
use crate::print_config::enums::GCodeFlavor;
use libslic3r::g_code_writer::format_g;
use libslic3r::geometry::{Point, Polyline};
use libslic3r::libslic3r::{scaling_factor, EPSILON};
use libslic3r::locales_utils::float_to_string_decimal_point;
use libslic3r_snapmaker::extruder::cpp_max;
use libslic3r_snapmaker::gcode::wipe_tower::BoxCoordinates;
use libslic3r_snapmaker::gcode::wipe_tower2::writer::sincos;

/// `;HEIGHT:` and its like. WipeTower2.cpp:355-357 switches the G-code processor to the tags of printers that are not
/// Bambu Lab's before the first of them is written.
pub(super) fn tag(tag: ETags) -> &'static str {
    reserved_tag(tag, false)
}

/// `unscaled<float>(Point)`
pub(crate) fn unscaled_f(p: &Point) -> Vec2f {
    let sf = scaling_factor() as f32;
    Vec2f::new(p.x as f32 * sf, p.y as f32 * sf)
}

/// `std::sqrt(dx * dx + dy * dy)` of floats, as the compiler contracts it.
pub(crate) fn hypot_f(dx: f32, dy: f32) -> f32 {
    dx.mul_add(dx, dy * dy).sqrt()
}

/// `(a - b).squaredNorm()` of two `Vec2f`
pub(crate) fn squared_distance(a: Vec2f, b: Vec2f) -> f32 {
    let d = a - b;
    d.x * d.x + d.y * d.y
}

/// WipeTower2.cpp:297-306 `struct Segment`. An arc never comes up, see [`WipeTowerWriter2`].
#[derive(Clone, Copy)]
struct Segment {
    start: Vec2f,
    end: Vec2f,
}

/// FIDELITY-NOTE: the constructor of the C++ class takes `enable_arc_fitting` and does not store it, so
/// `m_enable_arc_fitting` stays false. The branches that write arcs (`extrude_arc`, `extrude_arc_explicit` and the arc
/// fitting in `generate_path`) can not be reached and are left out.
pub struct WipeTowerWriter2 {
    m_start_pos: Vec2f,
    m_current_pos: Vec2f,
    m_wipe_path: Vec<Vec2f>,
    m_current_z: f32,
    m_current_feedrate: f32,
    m_current_tool: usize,
    m_layer_height: f32,
    m_extrusion_flow: f32,
    m_preview_suppressed: bool,
    m_gcode: String,
    m_extrusions: Vec<Extrusion>,
    m_elapsed_time: f32,
    m_internal_angle: f32,
    m_y_shift: f32,
    m_wipe_tower_width: f32,
    m_wipe_tower_depth: f32,
    m_last_fan_speed: u32,
    m_used_filament_length: f32,
    m_gcode_flavor: GCodeFlavor,
    /// `m_filpar[0].filament_area`
    m_filament_area: f32,
    /// `m_filpar[i].max_e_speed`
    m_max_e_speed: Vec<f32>,
}

impl WipeTowerWriter2 {
    /// WipeTower2.cpp:340-366
    pub fn new(
        layer_height: f32,
        line_width: f32,
        flavor: GCodeFlavor,
        filament_parameters: &[FilamentParameters],
    ) -> Self {
        let mut writer = Self {
            m_start_pos: Vec2f::zero(),
            m_current_pos: Vec2f::new(f32::MAX, f32::MAX),
            m_wipe_path: Vec::new(),
            m_current_z: 0.,
            m_current_feedrate: 0.,
            m_current_tool: 0,
            m_layer_height: layer_height,
            m_extrusion_flow: 0.,
            m_preview_suppressed: false,
            m_gcode: String::new(),
            m_extrusions: Vec::new(),
            m_elapsed_time: 0.,
            m_internal_angle: 0.,
            m_y_shift: 0.,
            m_wipe_tower_width: 0.,
            m_wipe_tower_depth: 0.,
            m_last_fan_speed: 0,
            m_used_filament_length: 0.,
            m_gcode_flavor: flavor,
            m_filament_area: filament_parameters[0].filament_area,
            m_max_e_speed: filament_parameters.iter().map(|p| p.max_e_speed).collect(),
        };
        // The analyzer knows nothing of the layer height at priming.
        writer.m_gcode += &format!(";{}{}\n", tag(ETags::Height), format_g(layer_height as f64, 6));
        writer.m_gcode += &format!(
            ";{}{}\n",
            tag(ETags::Role),
            crate::g_code::role_to_string(libslic3r::extrusion_entity::ExtrusionRole::WipeTower)
        );
        writer.change_analyzer_line_width(line_width);
        writer
    }

    /// 368-374
    pub fn change_analyzer_line_width(&mut self, line_width: f32) -> &mut Self {
        self.m_gcode += &format!(";{}{}\n", tag(ETags::Width), format_g(line_width as f64, 6));
        self
    }

    /// 376-383
    pub fn set_initial_position(&mut self, pos: Vec2f, width: f32, depth: f32, internal_angle: f32) -> &mut Self {
        self.m_wipe_tower_width = width;
        self.m_wipe_tower_depth = depth;
        self.m_internal_angle = internal_angle;
        self.m_start_pos = self.rotate(pos);
        self.m_current_pos = pos;
        self
    }

    pub fn set_position(&mut self, pos: Vec2f) -> &mut Self {
        self.m_current_pos = pos;
        self
    }

    pub fn set_initial_tool(&mut self, tool: usize) -> &mut Self {
        self.m_current_tool = tool;
        self
    }

    pub fn set_z(&mut self, z: f32) -> &mut Self {
        self.m_current_z = z;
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

    /// 403-411
    pub fn disable_linear_advance(&mut self) -> &mut Self {
        match self.m_gcode_flavor {
            GCodeFlavor::GcfRepRapSprinter | GCodeFlavor::GcfRepRapFirmware => {
                self.m_gcode += &format!("M572 D{} S0\n", self.m_current_tool)
            }
            GCodeFlavor::GcfKlipper => self.m_gcode += "SET_PRESSURE_ADVANCE ADVANCE=0\n",
            _ => self.m_gcode += "M900 K0\n",
        }
        self
    }

    /// 413-417
    pub fn switch_filament_monitoring(&mut self, enable: bool) -> &mut Self {
        self.m_gcode += flush_planner_queue_command(self.m_gcode_flavor);
        self.m_gcode += if enable { "M591 R\n" } else { "M591 S0\n" };
        self
    }

    pub fn suppress_preview(&mut self) -> &mut Self {
        self.m_preview_suppressed = true;
        self
    }

    pub fn resume_preview(&mut self) -> &mut Self {
        self.m_preview_suppressed = false;
        self
    }

    /// 425-432
    pub fn feedrate(&mut self, f: f32) -> &mut Self {
        if f != self.m_current_feedrate {
            let text = self.set_format_f(f);
            self.m_gcode += &format!("G1{text}\n");
            self.m_current_feedrate = f;
        }
        self
    }

    pub fn gcode(&self) -> &str {
        &self.m_gcode
    }
    pub fn extrusions(&self) -> &[Extrusion] {
        &self.m_extrusions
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
    pub fn rotated(&self, pt: Vec2f) -> Vec2f {
        self.rotate(pt)
    }
    pub fn elapsed_time(&self) -> f32 {
        self.m_elapsed_time
    }
    pub fn get_and_reset_used_filament_length(&mut self) -> f32 {
        std::mem::replace(&mut self.m_used_filament_length, 0.)
    }

    /// 449-511: extrudes with an explicitly provided amount of extrusion.
    pub fn extrude_explicit(&mut self, x: f32, y: f32, e: f32, mut f: f32, record_length: bool, limit_volumetric_flow: bool) -> &mut Self {
        if x == self.m_current_pos.x && y == self.m_current_pos.y && e == 0. && (f == 0. || f == self.m_current_feedrate) {
            // Neither extrusion nor a travel move.
            return self;
        }

        let len = hypot_f(x - self.m_current_pos.x, y - self.m_current_pos.y);
        if record_length {
            self.m_used_filament_length += e;
        }

        // Now do the "internal rotation" with respect to the wipe tower center
        let rotated_current_pos = self.pos_rotated();
        let rot = self.rotate(Vec2f::new(x, y));

        if !self.m_preview_suppressed && e > 0. && len > 0. {
            // Width of a squished extrusion, corrected for the roundings of the squished extrusions.
            let mut width = e * self.m_filament_area / (len * self.m_layer_height);
            width = self.m_layer_height.mul_add((1. - std::f64::consts::PI / 4.) as f32, width);
            if self.m_extrusions.last().map_or(true, |last| last.pos != rotated_current_pos) {
                self.m_extrusions.push(Extrusion::new(rotated_current_pos, 0., self.m_current_tool));
            }
            self.m_extrusions.push(Extrusion::new(rot, width, self.m_current_tool));
        }

        self.m_gcode += "G1";
        if (rot.x - rotated_current_pos.x).abs() > EPSILON as f32 {
            let text = self.set_format_x(rot.x);
            self.m_gcode += &text;
        }
        if (rot.y - rotated_current_pos.y).abs() > EPSILON as f32 {
            let text = self.set_format_y(rot.y);
            self.m_gcode += &text;
        }
        if e != 0. {
            self.m_gcode += &set_format_e(e);
        }

        let e_len = if len == 0. { e.abs() } else { len };
        if f != 0. && f != self.m_current_feedrate {
            if limit_volumetric_flow {
                let e_speed = e / (e_len / f * 60.);
                f /= cpp_max(1., e_speed / self.m_max_e_speed[self.m_current_tool]);
            }
            let text = self.set_format_f(f);
            self.m_gcode += &text;
        }

        // Append a newline if at least one of X, Y, E, F was changed. Otherwise, remove the "G1".
        if !self.m_gcode.ends_with("G1") {
            self.m_gcode += "\n";
        } else {
            self.m_gcode.truncate(self.m_gcode.len() - 2);
        }

        self.m_current_pos = Vec2f::new(x, y);

        // Update the elapsed time with a rough estimate.
        self.m_elapsed_time = (e_len / self.m_current_feedrate).mul_add(60., self.m_elapsed_time);
        self
    }

    /// 517-521. `f` = 0 means the current value.
    pub fn travel(&mut self, x: f32, y: f32, f: f32) -> &mut Self {
        self.extrude_explicit(x, y, 0., f, false, true)
    }
    pub fn travel_to(&mut self, dest: Vec2f, f: f32) -> &mut Self {
        self.travel(dest.x, dest.y, f)
    }

    /// 524-529: extrudes a line from the current position with the amount given by `m_extrusion_flow`.
    pub fn extrude(&mut self, x: f32, y: f32, f: f32) -> &mut Self {
        let e = hypot_f(x - self.m_current_pos.x, y - self.m_current_pos.y) * self.m_extrusion_flow;
        self.extrude_explicit(x, y, e, f, true, true)
    }
    pub fn extrude_to(&mut self, dest: Vec2f, f: f32) -> &mut Self {
        self.extrude(dest.x, dest.y, f)
    }

    /// The corners of a rectangle and the one the rectangle starts at, 536-549, with the travel to it.
    fn go_to_closest_corner(&mut self, ld: Vec2f, width: f32, height: f32) -> ([Vec2f; 4], usize) {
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
        self.travel(corners[index_of_closest].x, self.y(), 0.);
        self.travel(self.x(), corners[index_of_closest].y, 0.);
        (corners, index_of_closest)
    }

    /// 534-559
    pub fn rectangle(&mut self, ld: Vec2f, width: f32, height: f32, f: f32) -> &mut Self {
        let (corners, index_of_closest) = self.go_to_closest_corner(ld, width, height);
        let mut i = index_of_closest;
        loop {
            i = (i + 1) % 4;
            self.extrude_to(corners[i], f);
            if i == index_of_closest {
                return self;
            }
        }
    }

    /// 561-567
    pub fn rectangle_box(&mut self, b: &BoxCoordinates, f: f32) -> &mut Self {
        self.rectangle(b.ld, b.ru.x - b.lu.x, b.ru.y - b.rd.y, f)
    }

    /// `get_closet_idx` in 879-891: the segment that starts closest to the current position.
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

    /// 569-580
    pub fn load(&mut self, e: f32, f: f32) -> &mut Self {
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

    /// 586-602: loads filament while also moving towards a given point in x. The distance is cut short where the x speed
    /// would be too high.
    pub fn load_move_x_advanced(&mut self, farthest_x: f32, loading_dist: f32, loading_speed: f32, max_x_speed: f32) -> &mut Self {
        let time = (loading_dist / loading_speed).abs(); // time that the move must take
        let mut x_distance = (farthest_x - self.x()).abs(); // max x-distance that we can travel
        let mut x_speed = x_distance / time; // x-speed to do it in that time

        if x_speed > max_x_speed {
            // Necessary x_speed is too high - we must shorten the distance to achieve max_x_speed and still respect the time.
            x_distance = max_x_speed * time;
            x_speed = max_x_speed;
        }

        let end_point = (if farthest_x > self.x() { 1_f32 } else { -1. }).mul_add(x_distance, self.x());
        self.extrude_explicit(end_point, self.y(), loading_dist, x_speed * 60., false, false)
    }

    /// 606-621: loads filament while also moving towards a given point in x, with both speeds respected.
    pub fn load_move_x_advanced_there_and_back(&mut self, farthest_x: f32, e_dist: f32, e_speed: f32, x_speed: f32) -> &mut Self {
        let old_x = self.x();
        let time = (e_dist / e_speed).abs(); // time that the whole move must take
        let x_max_dist = (farthest_x - self.x()).abs(); // max x-distance that we can travel
        let x_dist = x_speed * time; // total x-distance to travel during the move
        let n = (x_dist / (2. * x_max_dist) + 1.) as i32; // how many there and back moves should we do
        let r = (2 * n) as f32 * x_max_dist / x_dist; // actual/required dist if the move is not shortened

        let end_point = self.x() + (if farthest_x > self.x() { 1. } else { -1. }) * x_max_dist / r;
        for _ in 0..n {
            self.extrude_explicit(end_point, self.y(), e_dist / (2. * n as f32), x_speed * 60., false, false);
            self.extrude_explicit(old_x, self.y(), e_dist / (2. * n as f32), x_speed * 60., false, false);
        }
        self
    }

    /// 624-632: elevates the extruder head above the current print_z position.
    pub fn z_hop(&mut self, hop: f32, f: f32) -> &mut Self {
        self.m_gcode += &format!("G1 Z{}", float_to_string_decimal_point((self.m_current_z + hop) as f64, 3));
        if f != 0. && f != self.m_current_feedrate {
            let text = self.set_format_f(f);
            self.m_gcode += &text;
        }
        self.m_gcode += "\n";
        self
    }

    /// 635
    pub fn z_hop_reset(&mut self, f: f32) -> &mut Self {
        self.z_hop(0., f)
    }

    /// 640-645: moves to `x1` and up by `dy`, then extrudes `e` quickly to `x2`.
    pub fn ram(&mut self, x1: f32, x2: f32, dy: f32, e0: f32, e: f32, f: f32) -> &mut Self {
        self.extrude_explicit(x1, self.m_current_pos.y + dy, e0, f, true, false);
        self.extrude_explicit(x2, self.m_current_pos.y, e, 0., true, false)
    }

    /// 650-655. The second call of the C++ passes `false, false` for the feed rate and `record_length`, so the flow is
    /// limited there.
    pub fn cool(&mut self, x1: f32, x2: f32, e1: f32, e2: f32, f: f32) -> &mut Self {
        self.extrude_explicit(x1, self.m_current_pos.y, e1, f, false, false);
        self.extrude_explicit(x2, self.m_current_pos.y, e2, 0., false, true)
    }

    pub fn set_tool(&mut self, tool: usize) -> &mut Self {
        self.m_current_tool = tool;
        self
    }

    /// 707-717. `sync` lets the queued moves end before the temperature changes.
    pub fn set_extruder_temp(&mut self, temperature: i32, wait: bool, comment: &str, sync: bool) -> &mut Self {
        if sync {
            self.m_gcode += flush_planner_queue_command(self.m_gcode_flavor);
        }
        self.m_gcode += &format!("M{} S{}", if wait { 109 } else { 104 }, temperature);
        if !comment.is_empty() {
            self.m_gcode += " ";
            self.m_gcode += comment;
        }
        self.m_gcode += "\n";
        self
    }

    /// 720-726: waits for a period of time (seconds).
    pub fn wait(&mut self, time: f32) -> &mut Self {
        if time != 0. {
            self.m_gcode += &wait_command(self.m_gcode_flavor, time);
        }
        self
    }

    /// 729-733
    pub fn speed_override(&mut self, speed: i32) -> &mut Self {
        self.m_gcode += &format!("M220 S{speed}\n");
        self
    }

    /// 736-742
    pub fn speed_override_backup(&mut self) -> &mut Self {
        if self.can_back_up_speed_override() {
            self.m_gcode += "M220 B\n";
        }
        self
    }

    /// 745-750
    pub fn speed_override_restore(&mut self) -> &mut Self {
        if self.can_back_up_speed_override() {
            self.m_gcode += "M220 R\n";
        }
        self
    }

    fn can_back_up_speed_override(&self) -> bool {
        matches!(self.m_gcode_flavor, GCodeFlavor::GcfMarlinLegacy | GCodeFlavor::GcfMarlinFirmware)
    }

    /// 753-763: sets the digital trimpot of the motor.
    pub fn set_extruder_trimpot(&mut self, current: i32) -> &mut Self {
        match self.m_gcode_flavor {
            GCodeFlavor::GcfKlipper => return self,
            GCodeFlavor::GcfRepRapSprinter | GCodeFlavor::GcfRepRapFirmware => self.m_gcode += "M906 E",
            _ => self.m_gcode += "M907 E",
        }
        self.m_gcode += &format!("{current}\n");
        self
    }

    /// 774-780: on Klipper, M400 at the end of a tool change only stalls the toolhead over the tower.
    pub fn flush_planner_queue(&mut self) -> &mut Self {
        if self.m_gcode_flavor != GCodeFlavor::GcfKlipper {
            self.m_gcode += flush_planner_queue_command(self.m_gcode_flavor);
        }
        self
    }

    pub fn reset_extruder(&mut self) -> &mut Self {
        self.m_gcode += "G92 E0\n";
        self
    }

    pub fn comment_with_value(&mut self, comment: &str, value: i32) -> &mut Self {
        self.m_gcode += &format!(";{comment}{value}\n");
        self
    }

    /// 796-807
    pub fn set_fan(&mut self, speed: u32) -> &mut Self {
        if speed == self.m_last_fan_speed {
            return self;
        }
        if speed == 0 {
            self.m_gcode += "M107\n";
        } else {
            self.m_gcode += &format!("M106 S{}\n", (255. * speed as f64 / 100.) as u32);
        }
        self.m_last_fan_speed = speed;
        self
    }

    pub fn append(&mut self, text: &str) -> &mut Self {
        self.m_gcode += text;
        self
    }

    pub fn wipe_path(&self) -> &[Vec2f] {
        &self.m_wipe_path
    }

    pub fn add_wipe_point(&mut self, pt: Vec2f) -> &mut Self {
        self.m_wipe_path.push(self.rotate(pt));
        self
    }

    /// 877-944
    pub fn generate_path(&mut self, pls: &[Polyline], feedrate: f32, retract_length: f32, retract_speed: f32) {
        let segments: Vec<Segment> = pls.iter().flat_map(segments_of).collect();
        // Without a segment the C++ reads the element at -1.
        let Some(index_of_closest) = self.closest_segment(&segments) else {
            return;
        };
        let mut i = index_of_closest;
        self.travel_to(segments[i].start, 0.);
        self.extrude_to(segments[i].end, feedrate);
        loop {
            i = (i + 1) % segments.len();
            if i == index_of_closest {
                return;
            }
            let len = hypot_f(segments[i].start.x - self.m_current_pos.x, segments[i].start.y - self.m_current_pos.y);
            if len as f64 > EPSILON {
                self.retract(retract_length, retract_speed);
                self.travel_to(segments[i].start, 600.);
                self.retract(-retract_length, retract_speed);
            }
            self.extrude_to(segments[i].end, feedrate);
        }
    }

    /// 827-846
    pub fn spiral_flat_ironing(&mut self, center: Vec2f, area: f32, step_length: f32, feedrate: f32) {
        let step = Vec2f::new(step_length, step_length);
        let edge_length = area.sqrt();
        let mut box_max = center + step;
        let mut box_min = center - step;
        let n = (edge_length / step_length / 2.).ceil() as i32;
        if n <= 0 {
            return;
        }
        for _ in 0..n {
            self.travel(box_max.x, self.m_current_pos.y, feedrate);
            self.travel(self.m_current_pos.x, box_max.y, feedrate);
            self.travel(box_min.x, self.m_current_pos.y, feedrate);
            self.travel(self.m_current_pos.x, box_min.y, feedrate);
            box_max += step;
            box_min = box_min - step;
        }
    }

    /// 971-979: the position becomes the one that is written.
    fn set_format_x(&mut self, x: f32) -> String {
        self.m_current_pos.x = x;
        format!(" X{}", float_to_string_decimal_point(x as f64, 3))
    }
    fn set_format_y(&mut self, y: f32) -> String {
        self.m_current_pos.y = y;
        format!(" Y{}", float_to_string_decimal_point(y as f64, 3))
    }

    /// 989-994
    fn set_format_f(&mut self, f: f32) -> String {
        self.m_current_feedrate = f;
        format!(" F{}", (f + 0.5).floor() as i32)
    }

    /// 1001-1009: rotates the point around the center of the prime tower by the given angle.
    pub fn rotate(&self, mut pt: Vec2f) -> Vec2f {
        pt.x -= self.m_wipe_tower_width / 2.;
        pt.y += self.m_y_shift - self.m_wipe_tower_depth / 2.;
        let angle = (self.m_internal_angle * (std::f64::consts::PI / 180.) as f32) as f64;
        let (s, c) = sincos(angle);
        let (x, y) = (pt.x as f64, pt.y as f64);
        Vec2f::new(
            x.mul_add(c, -(y * s)) as f32 + self.m_wipe_tower_width / 2.,
            x.mul_add(s, y * c) as f32 + self.m_wipe_tower_depth / 2.,
        )
    }
}

/// 985-987
pub(crate) fn set_format_e(e: f32) -> String {
    format!(" E{}", float_to_string_decimal_point(e as f64, 4))
}

fn segments_of(polyline: &Polyline) -> Vec<Segment> {
    polyline.points.windows(2).map(|p| Segment { start: unscaled_f(&p[0]), end: unscaled_f(&p[1]) }).collect()
}
