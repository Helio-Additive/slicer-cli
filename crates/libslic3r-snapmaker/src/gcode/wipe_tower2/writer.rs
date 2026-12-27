//! WipeTower2.cpp:496-1368 `class WipeTowerWriter2`: the G-code of the prime tower, in the tower's own frame.

use super::{FilamentParameters, WipeTower2};
use crate::extruder::cpp_max;
use crate::print_config::enums::GCodeFlavor;
use crate::gcode::g_code_processor::{reserved_tag, ETags};
use crate::gcode::wipe_tower::{BoxCoordinates, Extrusion, Vec2f};
use libslic3r::g_code_writer::format_g;
use libslic3r::geometry::{Point, Polygon, Polyline};
use libslic3r::libslic3r::EPSILON;
use libslic3r::locales_utils::float_to_string_decimal_point;

/// WipeTower2.cpp:30-31, 35: the two tolerances of `polygon()`, in scaled units.
const WT_SIMPLIFY_TOLERANCE_SCALED: f64 = 0.001_f32 as f64 / crate::libslic3r::SCALING_FACTOR;
const SCALED_WIPE_TOWER_RESOLUTION: f64 = 0.1 / crate::libslic3r::SCALING_FACTOR;

/// `;HEIGHT:` and its like. WipeTower2.cpp:517-519 switches the G-code processor to the tags of printers that are not
/// Bambu Lab's before the first of them is written.
pub(super) fn tag(tag: ETags) -> &'static str {
    reserved_tag(tag, false)
}

/// `unscaled<float>(Point)`
pub(super) fn unscaled_f(p: &Point) -> Vec2f {
    let sf = crate::libslic3r::SCALING_FACTOR as f32;
    Vec2f::new(p.x as f32 * sf, p.y as f32 * sf)
}

/// `scaled(Vec2f)`: the division is one of floats, the result is truncated.
pub(super) fn scaled_f(v: Vec2f) -> Point {
    Point::new(crate::libslic3r::scaled_coord_of_float(v.x), crate::libslic3r::scaled_coord_of_float(v.y))
}

/// `std::sqrt(dx * dx + dy * dy)` of floats, as the compiler contracts it.
pub(crate) fn hypot_f(dx: f32, dy: f32) -> f32 {
    dx.mul_add(dx, dy * dy).sqrt()
}

/// `(a - b).squaredNorm()` of two `Vec2f`
fn squared_distance(a: Vec2f, b: Vec2f) -> f32 {
    let d = a - b;
    d.x * d.x + d.y * d.y
}

/// `sin(x)` and `cos(x)` side by side. Out of line, so that the pair is folded into one call as it is in the C++.
#[inline(never)]
pub fn sincos(x: f64) -> (f64, f64) {
    libslic3r::clipper::sin_cos(x)
}

/// WipeTower2.cpp:255-263 `struct Segment` of the writer. An arc never comes up, see [`WipeTowerWriter2`].
#[derive(Clone, Copy)]
struct Segment {
    start: Vec2f,
    end: Vec2f,
}

/// FIDELITY-NOTE: the constructor of the C++ class takes `enable_arc_fitting` and does not store it, so
/// `m_enable_arc_fitting` stays false. The branches that write arcs (`extrude_arc`, `extrude_arc_explicit` and the arc
/// fitting in `polygon` and `generate_path`) can not be reached and are left out.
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
    m_printer_model: String,
    m_is_prime: bool,
}

impl WipeTowerWriter2 {
    /// WipeTower2.cpp:500-527
    pub fn new(
        layer_height: f32,
        line_width: f32,
        flavor: GCodeFlavor,
        filament_parameters: &[FilamentParameters],
        printer_model: &str,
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
            m_printer_model: printer_model.to_string(),
            m_is_prime: false,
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

    /// 529-536
    pub fn change_analyzer_line_width(&mut self, line_width: f32) -> &mut Self {
        self.m_gcode += &format!(";{}{}\n", tag(ETags::Width), format_g(line_width as f64, 6));
        self
    }

    /// 538-546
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

    /// 579-588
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

    /// 590-594
    pub fn switch_filament_monitoring(&mut self, enable: bool) -> &mut Self {
        self.m_gcode += &format!("G4 S0\nM591 {}\n", if enable { "R" } else { "S0" });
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

    /// 610-617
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
    pub fn elapsed_time(&self) -> f32 {
        self.m_elapsed_time
    }
    pub fn get_and_reset_used_filament_length(&mut self) -> f32 {
        std::mem::replace(&mut self.m_used_filament_length, 0.)
    }

    /// 635-694: extrudes with an explicitly provided amount of extrusion.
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

    /// 703-705. `f` = 0 means the current value.
    pub fn travel(&mut self, x: f32, y: f32, f: f32) -> &mut Self {
        self.extrude_explicit(x, y, 0., f, false, true)
    }
    pub fn travel_to(&mut self, dest: Vec2f, f: f32) -> &mut Self {
        self.travel(dest.x, dest.y, f)
    }

    /// 708-715: extrudes a line from the current position with the amount given by `m_extrusion_flow`.
    pub fn extrude(&mut self, x: f32, y: f32, f: f32) -> &mut Self {
        let e = hypot_f(x - self.m_current_pos.x, y - self.m_current_pos.y) * self.m_extrusion_flow;
        self.extrude_explicit(x, y, e, f, true, true)
    }
    pub fn extrude_to(&mut self, dest: Vec2f, f: f32) -> &mut Self {
        self.extrude(dest.x, dest.y, f)
    }

    /// The corners of a rectangle and the one the rectangle starts at, 719-731 and 753-765, with the travel to it.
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

    /// 717-741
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

    /// 743-747
    pub fn rectangle_box(&mut self, b: &BoxCoordinates, f: f32) -> &mut Self {
        self.rectangle(b.ld, b.ru.x - b.lu.x, b.ru.y - b.rd.y, f)
    }

    /// The flow of the bridge over an empty space and the note about it, 775-776 and 793-794.
    fn begin_bridge_flow(&mut self, wipe_tower: &WipeTower2) {
        self.set_extrusion_flow(wipe_tower.extrusion_flow(0.2));
        self.append(&format!(";{}{:.6}\n", tag(ETags::Height), 0.2));
    }

    /// 780-781 and 801-802
    fn end_bridge_flow(&mut self, wipe_tower: &WipeTower2) {
        self.set_extrusion_flow(wipe_tower.get_extrusion_flow());
        let note = format!(";{}{:.6}\n", tag(ETags::Height), self.m_layer_height);
        self.append(&note);
    }

    /// 749-787
    pub fn rectangle_fill(&mut self, wipe_tower: &WipeTower2, ld: Vec2f, width: f32, height: f32, f: f32) -> &mut Self {
        let need_change_flow = wipe_tower.need_thick_bridge_flow(ld.y);
        let (corners, index_of_closest) = self.go_to_closest_corner(ld, width, height);
        let mut i = index_of_closest;
        let mut flow_changed = false;
        loop {
            i = (i + 1) % 4;
            if need_change_flow {
                if i == 1 {
                    // using bridge flow in bridge area, and add notes for gcode-check when flow changed
                    self.begin_bridge_flow(wipe_tower);
                    flow_changed = true;
                } else if i == 2 && flow_changed {
                    self.end_bridge_flow(wipe_tower);
                }
            }
            self.extrude_to(corners[i], f);
            if i == index_of_closest {
                return self;
            }
        }
    }

    /// 789-805
    pub fn line(&mut self, wipe_tower: &WipeTower2, mut p0: Vec2f, mut p1: Vec2f, f: f32) -> &mut Self {
        let need_change_flow = wipe_tower.need_thick_bridge_flow(p0.y);
        if need_change_flow {
            self.begin_bridge_flow(wipe_tower);
        }
        if (self.x() - p0.x).abs() > (self.x() - p1.x).abs() {
            std::mem::swap(&mut p0, &mut p1);
        }
        self.travel(p0.x, self.y(), 0.);
        self.travel(self.x(), p0.y, 0.);
        self.extrude_to(p1, f);
        if need_change_flow {
            self.end_bridge_flow(wipe_tower);
        }
        self
    }

    /// 807-824
    pub fn rectangle_fill_box(
        &mut self,
        wipe_tower: &WipeTower2,
        fill_box: &BoxCoordinates,
        finish_rect_wipe_path: &mut Vec<Vec2f>,
        f: f32,
    ) -> &mut Self {
        let width = fill_box.rd.x - fill_box.ld.x;
        let height = fill_box.ru.y - fill_box.rd.y;
        if height > wipe_tower.m_perimeter_width - super::WT_EPSILON {
            self.rectangle_fill(wipe_tower, fill_box.ld, width, height, f);
            let target = if self.pos() == fill_box.ld {
                fill_box.rd
            } else if self.pos() == fill_box.rd {
                fill_box.ru
            } else if self.pos() == fill_box.ru {
                fill_box.lu
            } else {
                fill_box.ld
            };
            finish_rect_wipe_path.push(self.pos());
            finish_rect_wipe_path.push(target);
        } else if height > super::WT_EPSILON {
            self.line(wipe_tower, fill_box.ld, fill_box.rd, 0.);
            let target = if self.pos() == fill_box.ld { fill_box.rd } else { fill_box.ld };
            finish_rect_wipe_path.push(self.pos());
            finish_rect_wipe_path.push(target);
        }
        self
    }

    /// `get_closet_idx` of 838-850 and 1177-1189: the segment that starts closest to the current position.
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

    /// 826-879
    pub fn polygon(&mut self, wall_polygon: &Polygon, f: f32) -> &mut Self {
        let mut pl = to_polyline(wall_polygon);
        pl.simplify(WT_SIMPLIFY_TOLERANCE_SCALED);
        pl.simplify(SCALED_WIPE_TOWER_RESOLUTION);

        let segments = segments_of(&pl);
        let Some(index_of_closest) = self.closest_segment(&segments) else {
            return self;
        };
        let mut i = index_of_closest;
        self.travel_to(segments[i].start, 0.);
        self.extrude_to(segments[i].end, f);
        loop {
            i = (i + 1) % segments.len();
            if i == index_of_closest {
                return self;
            }
            self.extrude_to(segments[i].end, f);
        }
    }

    /// 881-892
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

    /// 897-911: loads filament while also moving towards a given point in x. The distance is cut short where the x speed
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

    /// 915-930: loads filament while also moving towards a given point in x, with both speeds respected.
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

    /// 933-940: elevates the extruder head above the current print_z position.
    pub fn z_hop(&mut self, hop: f32, f: f32) -> &mut Self {
        self.m_gcode += &format!("G1 Z{}", float_to_string_decimal_point((self.m_current_z + hop) as f64, 3));
        if f != 0. && f != self.m_current_feedrate {
            let text = self.set_format_f(f);
            self.m_gcode += &text;
        }
        self.m_gcode += "\n";
        self
    }

    /// 943
    pub fn z_hop_reset(&mut self, f: f32) -> &mut Self {
        self.z_hop(0., f)
    }

    /// 947-952: moves to `x1` and up by `dy`, then extrudes `e` quickly to `x2`.
    pub fn ram(&mut self, x1: f32, x2: f32, dy: f32, e0: f32, e: f32, f: f32) -> &mut Self {
        self.extrude_explicit(x1, self.m_current_pos.y + dy, e0, f, true, false);
        self.extrude_explicit(x2, self.m_current_pos.y, e, 0., true, false)
    }

    /// 957-962. The second call of the C++ passes `false, false` for the feed rate and `record_length`, so the flow is
    /// limited there.
    pub fn cool(&mut self, x1: f32, x2: f32, e1: f32, e2: f32, f: f32) -> &mut Self {
        self.extrude_explicit(x1, self.m_current_pos.y, e1, f, false, false);
        self.extrude_explicit(x2, self.m_current_pos.y, e2, 0., false, true)
    }

    pub fn set_tool(&mut self, tool: usize) -> &mut Self {
        self.m_current_tool = tool;
        self
    }

    /// 971-976
    pub fn set_extruder_temp(&mut self, temperature: i32, wait: bool) -> &mut Self {
        self.m_gcode += "G4 S0\n"; // to flush planner queue
        self.m_gcode += &format!("M{} S{}\n", if wait { 109 } else { 104 }, temperature);
        self
    }

    /// 979-985: waits for a period of time (seconds).
    pub fn wait(&mut self, time: f32) -> &mut Self {
        if time != 0. {
            self.m_gcode += &format!("G4 S{}\n", float_to_string_decimal_point(time as f64, 3));
        }
        self
    }

    /// 988-992
    pub fn speed_override(&mut self, speed: i32) -> &mut Self {
        self.m_gcode += &format!("M220 S{speed}\n");
        self
    }

    /// 995-1003
    pub fn speed_override_backup(&mut self) -> &mut Self {
        if self.can_back_up_speed_override() {
            self.m_gcode += "M220 B\n";
        }
        self
    }

    /// 1006-1013
    pub fn speed_override_restore(&mut self) -> &mut Self {
        if self.can_back_up_speed_override() {
            self.m_gcode += "M220 R\n";
        }
        self
    }

    fn can_back_up_speed_override(&self) -> bool {
        matches!(self.m_gcode_flavor, GCodeFlavor::GcfMarlinLegacy | GCodeFlavor::GcfMarlinFirmware) || self.is_snapmaker_u1()
    }

    /// 1016-1026: sets the digital trimpot of the motor.
    pub fn set_extruder_trimpot(&mut self, current: i32) -> &mut Self {
        match self.m_gcode_flavor {
            GCodeFlavor::GcfKlipper => return self,
            GCodeFlavor::GcfRepRapSprinter | GCodeFlavor::GcfRepRapFirmware => self.m_gcode += "M906 E",
            _ => self.m_gcode += "M907 E",
        }
        self.m_gcode += &format!("{current}\n");
        self
    }

    pub fn flush_planner_queue(&mut self) -> &mut Self {
        self.m_gcode += "G4 S0\n";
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

    /// 1047-1057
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

    /// 1075-1086
    pub fn add_wipe_path(&mut self, polygon: &Polygon, mut wipe_dist: f64) -> &mut Self {
        let closest_idx = polygon.closest_point_index(&scaled_f(self.m_current_pos));
        let mut wipe_path = polygon.split_at_index(closest_idx);
        wipe_path.reverse();
        for (i, point) in wipe_path.points.iter().enumerate() {
            if wipe_dist < EPSILON {
                break;
            }
            self.add_wipe_point(unscaled_f(point));
            if i != 0 {
                let previous = &wipe_path.points[i - 1];
                let sf = crate::libslic3r::SCALING_FACTOR;
                let dx = point.x as f64 * sf - previous.x as f64 * sf;
                let dy = point.y as f64 * sf - previous.y as f64 * sf;
                wipe_dist -= (dx * dx + dy * dy).sqrt();
            }
        }
        self
    }

    /// 1175-1242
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

    /// 1244-1265
    pub fn spiral_flat_ironing(&mut self, center: Vec2f, area: f32, step_length: f32, feedrate: f32) {
        if step_length <= 0. {
            return;
        }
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

    pub fn set_is_prime(&mut self, is_prime: bool) {
        self.m_is_prime = is_prime;
    }
    pub fn get_is_prime(&self) -> bool {
        self.m_is_prime
    }

    /// 1270-1284. An extruder of -1 writes no `T`.
    pub fn format_line_m104(&mut self, target_temp: i32, target_extruder: i32, wait_for_moves: bool, comment: &str) -> &mut Self {
        if wait_for_moves {
            self.m_gcode += "M400\n";
        }
        self.format_temperature_line("M104", target_temp, target_extruder, comment)
    }

    /// 1286-1297
    pub fn format_line_m109(&mut self, target_temp: i32, target_extruder: i32, comment: &str) -> &mut Self {
        self.format_temperature_line("M109", target_temp, target_extruder, comment)
    }

    fn format_temperature_line(&mut self, command: &str, target_temp: i32, target_extruder: i32, comment: &str) -> &mut Self {
        self.m_gcode += command;
        if target_extruder != -1 {
            self.m_gcode += &format!(" T{target_extruder}");
        }
        self.m_gcode += &format!(" S{target_temp} N0"); // N0 means the gcode is generated by slicer
        if !comment.is_empty() {
            self.m_gcode += &format!(" ;{comment}");
        }
        self.m_gcode += "\n";
        self
    }

    /// 1325
    fn is_snapmaker_u1(&self) -> bool {
        let model = self.m_printer_model.to_ascii_uppercase();
        model.contains("SNAPMAKER") && model.contains("U1")
    }

    /// 1327-1337: the position becomes the one that is written.
    fn set_format_x(&mut self, x: f32) -> String {
        self.m_current_pos.x = x;
        format!(" X{}", float_to_string_decimal_point(x as f64, 3))
    }
    fn set_format_y(&mut self, y: f32) -> String {
        self.m_current_pos.y = y;
        format!(" Y{}", float_to_string_decimal_point(y as f64, 3))
    }

    /// 1343-1349
    fn set_format_f(&mut self, f: f32) -> String {
        self.m_current_feedrate = f;
        format!(" F{}", (f + 0.5).floor() as i32)
    }

    /// 1357-1367: rotates the point around the center of the prime tower by the given angle.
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

/// 1341
pub(crate) fn set_format_e(e: f32) -> String {
    format!(" E{}", float_to_string_decimal_point(e as f64, 4))
}

/// Polygon.hpp `to_polyline(const Polygon&)`: the first point is added again at the end.
pub(super) fn to_polyline(polygon: &Polygon) -> Polyline {
    let mut polyline = Polyline::new();
    polyline.points.extend_from_slice(polygon.points());
    polyline.points.extend(polygon.points().first().copied());
    polyline
}

fn segments_of(polyline: &Polyline) -> Vec<Segment> {
    polyline.points.windows(2).map(|p| Segment { start: unscaled_f(&p[0]), end: unscaled_f(&p[1]) }).collect()
}
