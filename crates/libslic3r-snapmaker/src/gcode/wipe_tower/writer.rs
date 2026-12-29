//! WipeTower.cpp:60-575 `class WipeTowerWriter`: the G-code of the prime tower, in the tower's own frame.
//!
//! Left out, since only code that the pinned source compiles out calls them: `disable_linear_advance`,
//! `suppress_preview`, `resume_preview`, `load`, `retract`, `load_move_x_advanced`, `z_hop`, `z_hop_reset`, `ram`,
//! `cool`, `set_extruder_temp`, `wait`, `set_extruder_trimpot` and `set_fan`, and `set_z`, which only `z_hop` reads.

use super::{BoxCoordinates, Extrusion, FilamentParameters, Vec2f, WipeTower};
use crate::extruder::cpp_max;
use crate::gcode::g_code_processor::{reserved_tag, ETags};
use crate::gcode::wipe_tower2::writer::{hypot_f, set_format_e, sincos};
use libslic3r::libslic3r::EPSILON;
use libslic3r::locales_utils::float_to_string_decimal_point;

/// WipeTower.cpp:77-79: this class is only used by printers of Bambu Lab, whose tags the writer switches the G-code
/// processor to.
pub(super) fn tag(tag: ETags) -> &'static str {
    reserved_tag(tag, true)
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
    m_used_filament_length: f32,
    /// `m_filpar[0].filament_area`
    m_filament_area: f32,
    /// `m_filpar[i].max_e_speed`
    m_max_e_speed: Vec<f32>,
}

impl WipeTowerWriter {
    /// 63-86
    pub fn new(layer_height: f32, line_width: f32, filament_parameters: &[FilamentParameters]) -> Self {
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
            m_used_filament_length: 0.,
            m_filament_area: filament_parameters[0].filament_area,
            m_max_e_speed: filament_parameters.iter().map(|p| p.max_e_speed).collect(),
        };
        // don't rely on GCodeAnalyzer knowing the layer height - it knows nothing at priming
        writer.change_analyzer_layer_height(layer_height as f64);
        writer.m_gcode += &format!(
            ";{}{}\n",
            tag(ETags::Role),
            crate::g_code::role_to_string(libslic3r::extrusion_entity::ExtrusionRole::WipeTower)
        );
        writer.change_analyzer_line_width(line_width as f64);
        writer
    }

    /// 88-94, and the notes of 873 and 958 for the check of the G-code
    pub fn change_analyzer_line_width(&mut self, line_width: f64) -> &mut Self {
        self.m_gcode += &format!(";{}{:.6}\n", tag(ETags::Width), line_width);
        self
    }

    /// The note about the layer height, which changes with the flow.
    pub fn change_analyzer_layer_height(&mut self, layer_height: f64) -> &mut Self {
        self.m_gcode += &format!(";{}{:.6}\n", tag(ETags::Height), layer_height);
        self
    }

    /// 108-115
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

    /// 125-129
    pub fn set_y_shift(&mut self, shift: f32) -> &mut Self {
        self.m_current_pos.y -= shift - self.m_y_shift;
        self.m_y_shift = shift;
        self
    }

    /// 153-160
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
    pub fn get_and_reset_used_filament_length(&mut self) -> f32 {
        std::mem::replace(&mut self.m_used_filament_length, 0.)
    }

    /// 173-231: extrudes with an explicitly provided amount of extrusion. Every call limits the volumetric flow.
    pub fn extrude_explicit(&mut self, x: f32, y: f32, e: f32, mut f: f32, record_length: bool) -> &mut Self {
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
        let rot = self.rotate(Vec2f::new(x, y)); // this is where we want to go

        if e > 0. && len > 0. {
            // Width of a squished extrusion, corrected for the roundings of the squished extrusions.
            let width = e * self.m_filament_area / (len * self.m_layer_height);
            let width = self.m_layer_height.mul_add((1. - std::f64::consts::PI / 4.) as f32, width);
            if self.m_extrusions.last().is_none_or(|last| last.pos != rotated_current_pos) {
                self.m_extrusions.push(Extrusion::new(rotated_current_pos, 0., self.m_current_tool));
            }
            self.m_extrusions.push(Extrusion::new(rot, width, self.m_current_tool));
        }

        self.m_gcode += "G1";
        if (rot.x - rotated_current_pos.x).abs() > EPSILON as f32 {
            self.m_gcode += &format!(" X{}", float_to_string_decimal_point(rot.x as f64, 3));
        }
        if (rot.y - rotated_current_pos.y).abs() > EPSILON as f32 {
            self.m_gcode += &format!(" Y{}", float_to_string_decimal_point(rot.y as f64, 3));
        }
        if e != 0. {
            self.m_gcode += &set_format_e(e);
        }

        let e_len = if len == 0. { e.abs() } else { len };
        if f != 0. && f != self.m_current_feedrate {
            let e_speed = e / (e_len / f * 60.);
            f /= cpp_max(1., e_speed / self.m_max_e_speed[self.m_current_tool]);
            let text = self.set_format_f(f);
            self.m_gcode += &text;
        }

        self.m_current_pos = Vec2f::new(x, y);

        // Update the elapsed time with a rough estimate.
        self.m_elapsed_time = (e_len / self.m_current_feedrate).mul_add(60., self.m_elapsed_time);
        self.m_gcode += "\n";
        self
    }

    /// 237-241. `f` = 0 means the current value.
    pub fn travel(&mut self, x: f32, y: f32, f: f32) -> &mut Self {
        self.extrude_explicit(x, y, 0., f, false)
    }
    pub fn travel_to(&mut self, dest: Vec2f, f: f32) -> &mut Self {
        self.travel(dest.x, dest.y, f)
    }

    /// 244-252: extrudes a line from the current position with the amount given by `m_extrusion_flow`.
    pub fn extrude(&mut self, x: f32, y: f32, f: f32) -> &mut Self {
        let e = hypot_f(x - self.m_current_pos.x, y - self.m_current_pos.y) * self.m_extrusion_flow;
        self.extrude_explicit(x, y, e, f, true)
    }
    pub fn extrude_to(&mut self, dest: Vec2f, f: f32) -> &mut Self {
        self.extrude(dest.x, dest.y, f)
    }

    /// The corners of a rectangle and the one it starts at, 256-267 and 282-293, with the travel to it.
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
        self.travel(corners[index_of_closest].x, self.y(), 0.); // travel to the closest corner
        self.travel(self.x(), corners[index_of_closest].y, 0.);
        (corners, index_of_closest)
    }

    /// 254-277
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

    /// 279-317
    pub fn rectangle_fill_box(&mut self, wipe_tower: &WipeTower, ld: Vec2f, width: f32, height: f32, f: f32) -> &mut Self {
        let need_change_flow = wipe_tower.need_thick_bridge_flow(ld.y);
        let (corners, index_of_closest) = self.go_to_closest_corner(ld, width, height);
        let mut i = index_of_closest;
        let mut flow_changed = false;
        loop {
            i = (i + 1) % 4;
            if need_change_flow {
                if i == 1 {
                    // using bridge flow in bridge area, and add notes for gcode-check when flow changed
                    self.set_extrusion_flow(wipe_tower.extrusion_flow(0.2)).change_analyzer_layer_height(0.2);
                    flow_changed = true;
                } else if i == 2 && flow_changed {
                    let layer_height = self.m_layer_height as f64;
                    self.set_extrusion_flow(wipe_tower.get_extrusion_flow()).change_analyzer_layer_height(layer_height);
                }
            }
            self.extrude_to(corners[i], f);
            if i == index_of_closest {
                return self;
            }
        }
    }

    /// 319-325
    pub fn rectangle_box(&mut self, b: &BoxCoordinates, f: f32) -> &mut Self {
        self.rectangle(b.ld, b.ru.x - b.lu.x, b.ru.y - b.rd.y, f)
    }

    pub fn set_tool(&mut self, tool: usize) -> &mut Self {
        self.m_current_tool = tool;
        self
    }

    /// 419-423: the speed factor override in percent. The firmware of these printers can not back it up and restore it,
    /// so `speed_override_backup` and `speed_override_restore` write nothing.
    pub fn speed_override(&mut self, speed: i32) -> &mut Self {
        self.m_gcode += &format!("M220 S{speed}\n");
        self
    }

    pub fn flush_planner_queue(&mut self) -> &mut Self {
        self.m_gcode += "G4 S0\n";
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

    /// 552-557
    fn set_format_f(&mut self, f: f32) -> String {
        self.m_current_feedrate = f;
        format!(" F{}", (f + 0.5).floor() as i32)
    }

    /// 562-570: rotates the point around the center of the prime tower by the given angle (in degrees).
    fn rotate(&self, mut pt: Vec2f) -> Vec2f {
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
