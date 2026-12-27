//! OrcaSlicer's `GCode/PressureEqualizer.cpp` and `.hpp`: finds changes in the volumetric extrusion speed of the
//! G-code and adjusts the transitions between these paths to limit fast changes in the volumetric extrusion speed.

use libslic3r_snapmaker::config_access::ConfigAccess;
use crate::g_code::{role_number, LayerResult};
use crate::g_code_writer::GCodeFormatter;
use libslic3r::extrusion_entity::ExtrusionRole;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use std::collections::VecDeque;

pub(super) const EXTRUSION_ROLE_TAG: &[u8] = b";_EXTRUSION_ROLE:";
pub(super) const EXTRUDE_END_TAG: &str = ";_EXTRUDE_END";
pub(super) const EXTRUDE_SET_SPEED_TAG: &str = ";_EXTRUDE_SET_SPEED";
pub(super) const EXTERNAL_PERIMETER_TAG: &str = ";_EXTERNAL_PERIMETER";

/// For how many GCode lines back will adjust a flow rate from the latest line.
const MAX_LOOK_BACK_LIMIT: usize = 128;

/// Max non-extruding XY distance (travel move) in mm between two continous extrusions where we pretend
/// its all one continous extruded line.
const MAX_IGNORED_GAP_BETWEEN_EXTRUDING_SEGMENTS: f64 = 3.0;

/// `size_t(ExtrusionRole::erCount)`
pub(super) const ROLE_COUNT: usize = 20;
/// The numbers of the roles in ExtrusionEntity.hpp:20-43.
pub(super) const ER_EXTERNAL_PERIMETER: i32 = 2;
pub(super) const ER_OVERHANG_PERIMETER: i32 = 3;
pub(super) const ER_IRONING: i32 = 8;
pub(super) const ER_BRIDGE_INFILL: i32 = 9;
pub(super) const ER_SUPPORT_MATERIAL: i32 = 14;
pub(super) const ER_SUPPORT_TRANSITION: i32 = 16;

/// PressureEqualizer.cpp:511
const NON_TRIVIAL_RATE_DELTA: i32 = 10;

/// `start + (end - start) * t`, fused
pub(super) fn lerp(start: f32, end: f32, t: f32) -> f32 {
    (end - start).mul_add(t, start)
}

/// PressureEqualizer.hpp:66-69: how fast could the volumetric extrusion rate increase / decrase? mm^3/sec^2
#[derive(Clone, Copy, Default)]
pub(super) struct ExtrusionRateSlope {
    pub(super) positive: f32,
    pub(super) negative: f32,
}

/// PressureEqualizer.hpp:101-170 `struct GCodeLine`. FIDELITY-NOTE: the type of the line, `extrude_set_speed_tag` and
/// `extrude_end_tag` are written and never read in the C++, and are left out.
#[derive(Clone, Default)]
struct GCodeLine {
    raw: Vec<u8>,
    /// If modified, the raw text has to be adapted by the new extrusion rate,
    /// or maybe the line needs to be split into multiple lines.
    modified: bool,
    /// X,Y,Z,E,F. Storing the state of the currently active extruder only.
    pos_start: [f32; 5],
    pos_end: [f32; 5],
    /// Was the axis found on the G-code line? X,Y,Z,E,F
    pos_provided: [bool; 5],
    extrusion_role: i32,
    volumetric_extrusion_rate: f32,
    volumetric_extrusion_rate_start: f32,
    volumetric_extrusion_rate_end: f32,
    /// Volumetric extrusion rate slope limiting this segment. If set to zero, the slope is unlimited.
    max_volumetric_extrusion_rate_slope_positive: f32,
    max_volumetric_extrusion_rate_slope_negative: f32,
    adjustable_flow: bool,
}

impl GCodeLine {
    fn diff(&self, axis: usize) -> f32 {
        self.pos_end[axis] - self.pos_start[axis]
    }
    fn moving_xy(&self) -> bool {
        self.diff(0).abs() > 0.0 || self.diff(1).abs() > 0.0
    }
    fn extruding(&self) -> bool {
        self.moving_xy() && self.pos_end[3] > self.pos_start[3]
    }
    fn dist_xy(&self) -> f32 {
        self.diff(0).mul_add(self.diff(0), self.diff(1) * self.diff(1)).sqrt()
    }
    fn dist_xyz(&self) -> f32 {
        squared_norm(self.diff(0), self.diff(1), self.diff(2)).sqrt()
    }
    fn feedrate(&self) -> f32 {
        self.pos_end[4]
    }
    fn volumetric_correction_avg(&self) -> f32 {
        // Orca: cap the correction to 0.05 - 1.00000001 to avoid zero feedrate
        let correction = 0.5f32 * (self.volumetric_extrusion_rate_start + self.volumetric_extrusion_rate_end) / self.volumetric_extrusion_rate;
        // `std::max(0.05f, correction)`
        if 0.05f32 < correction {
            correction
        } else {
            0.05
        }
    }
}

/// `x * x + y * y + z * z` in one expression: the first and the last product are fused
pub(super) fn squared_norm(x: f32, y: f32, z: f32) -> f32 {
    z.mul_add(z, x.mul_add(x, y * y))
}

/// PressureEqualizer.hpp:24-207 `class PressureEqualizer`
pub struct PressureEqualizer {
    m_use_relative_e_distances: bool,
    m_high_precision: bool,
    m_max_volumetric_extrusion_rate_slopes: [ExtrusionRateSlope; ROLE_COUNT],
    /// Area of the crossestion of each filament. Necessary to calculate the volumetric flow rate.
    m_filament_crossections: Vec<f32>,
    /// X,Y,Z,E,F
    m_current_pos: [f32; 5],
    m_current_extruder: usize,
    m_current_extrusion_role: i32,
    /// Maximum segment length to split a long segment if the initial and the final flow rate differ.
    m_max_segment_length: f32,
    /// Apply ERS only on external perimeters and overhangs
    m_extrusion_rate_smoothing_external_perimeter_only: bool,
    /// Indicate if extrude set speed block was opened using the tag ";_EXTRUDE_SET_SPEED"
    /// or not (not opened, or it was closed using the tag ";_EXTRUDE_END").
    opened_extrude_set_speed_block: bool,
    output_buffer: Vec<u8>,
    output_buffer_prev_length: usize,
    m_layer_results: VecDeque<LayerResult>,
    m_gcode_lines: Vec<GCodeLine>,
}

impl PressureEqualizer {
    /// PressureEqualizer.cpp:34-92
    pub fn new(config: &DynamicPrintConfig) -> Self {
        // Calculate filamet crossections for the multiple extruders.
        let m_filament_crossections =
            config.floats("filament_diameter").iter().map(|r| (0.25f32 as f64 * std::f64::consts::PI * r * r) as f32).collect();

        // Volumetric rate of a 0.45mm x 0.2mm extrusion at 60mm/s XY movement: 0.45*0.2*60*60=5.4*60 = 324 mm^3/min
        // Volumetric rate of a 0.45mm x 0.2mm extrusion at 20mm/s XY movement: 0.45*0.2*20*60=1.8*60 = 108 mm^3/min
        // Slope of the volumetric rate, changing from 20mm/s to 60mm/s over 2 seconds: (5.4-1.8)*60*60/2=60*60*1.8 = 6480 mm^3/min^2 = 1.8 mm^3/s^2
        let max_volumetric_extrusion_rate_slope = config.float("max_volumetric_extrusion_rate_slope");
        let mut m_max_segment_length = 2.0f32;
        let mut slope = ExtrusionRateSlope::default();
        let mut external_perimeter_only = false;
        // The G-code export makes an equalizer only for a slope above zero; the C++ leaves the slopes uninitialized otherwise.
        if max_volumetric_extrusion_rate_slope > 0.0 {
            let value = max_volumetric_extrusion_rate_slope as f32 * 60.0 * 60.0;
            slope = ExtrusionRateSlope { positive: value, negative: value };
            m_max_segment_length = config.float("max_volumetric_extrusion_rate_slope_segment_length") as f32;
            external_perimeter_only = config.boolean("extrusion_rate_smoothing_external_perimeter_only");
        }
        let mut m_max_volumetric_extrusion_rate_slopes = [slope; ROLE_COUNT];
        // Don't regulate the pressure before and after ironing.
        m_max_volumetric_extrusion_rate_slopes[ER_IRONING as usize] = ExtrusionRateSlope::default();

        PressureEqualizer {
            m_use_relative_e_distances: config.boolean("use_relative_e_distances"),
            m_high_precision: config.boolean("high_precision_gcode"),
            m_max_volumetric_extrusion_rate_slopes,
            m_filament_crossections,
            // Zero the position of the XYZE axes + the current feed
            m_current_pos: [0.0; 5],
            m_current_extruder: 0,
            m_current_extrusion_role: role_number(ExtrusionRole::None),
            m_max_segment_length,
            m_extrusion_rate_smoothing_external_perimeter_only: external_perimeter_only,
            opened_extrude_set_speed_block: false,
            output_buffer: Vec::new(),
            output_buffer_prev_length: 0,
            m_layer_results: VecDeque::new(),
            m_gcode_lines: Vec::new(),
        }
    }

    /// PressureEqualizer.cpp:94-154 `void PressureEqualizer::process_layer(const std::string &gcode)`
    fn process_layer_gcode(&mut self, gcode: &str) -> Result<(), String> {
        let mut begin = 0;
        while begin < gcode.len() {
            // Find end of the line.
            let end = gcode.as_bytes()[begin..].iter().position(|c| *c == b'\n').map_or(gcode.len(), |len| begin + len);
            if let Some(line) = self.process_line(&mut Cursor { text: gcode.as_bytes(), pos: begin, end })? {
                // Other lines have to be forgotten: they contain comment marks, which shall be filtered out of the target g-code.
                self.m_gcode_lines.push(line);
            }
            begin = end + 1;
        }

        // at this point, we have an entire layer of gcode lines loaded into m_gcode_lines
        // now we will split the mix of travels and extrudes into segments of continous extrusion and process those
        // We skip over large travels, and pretend small ones are part of a continous extrusion segment
        let num_lines = self.m_gcode_lines.len();
        let mut idx_end_current_extrusion = 0;
        while idx_end_current_extrusion < num_lines {
            // find beginning of next extrusion segment from current pos
            let idx_begin_current_extrusion = self.next_line(idx_end_current_extrusion, true);
            // (extrusion begin idx = extrusion end idx) here because we start with extrusion length of zero
            idx_end_current_extrusion = idx_begin_current_extrusion;

            // inner loop extends the extrusion segment over small travel moves
            while idx_end_current_extrusion < num_lines {
                // find end of the current extrusion segment
                idx_end_current_extrusion = self.next_line(idx_end_current_extrusion, false).saturating_sub(1);
                let idx_begin_segment_continuation = self.advance_segment_beyond_small_gap(idx_end_current_extrusion);
                if idx_begin_segment_continuation > idx_end_current_extrusion {
                    // extend the continous line over the small gap
                    idx_end_current_extrusion = idx_begin_segment_continuation;
                } else {
                    // gap to next extrude is too big, stop looking forward. We've found end of this segment
                    break;
                }
            }

            // now run the pressure equalizer across the segment like a streamroller
            // it operates on a sliding window that moves forward across gcode line by line
            for i in idx_begin_current_extrusion..idx_end_current_extrusion {
                // feed pressure equalizer past lines, going back to max_look_back_limit (or start of segment)
                let start_idx = idx_begin_current_extrusion.max(i.saturating_sub(MAX_LOOK_BACK_LIMIT));
                self.adjust_volumetric_rate(start_idx, i);
            }
            // current extrusion is all done processing so advance beyond it for next loop
            idx_end_current_extrusion += 1;
        }
        Ok(())
    }

    /// The first line from `from` on that is extruding or not extruding, or the number of lines.
    fn next_line(&self, from: usize, extruding: bool) -> usize {
        self.m_gcode_lines[from..].iter().position(|line| line.extruding() == extruding).map_or(self.m_gcode_lines.len(), |i| from + i)
    }

    /// PressureEqualizer.cpp:156-176
    fn advance_segment_beyond_small_gap(&self, idx_orig: usize) -> usize {
        // this should only be run on the last extruding line before a gap
        let mut distance_traveled = 0.0f64;
        // start at beginning of gap, advance till extrusion found or gap too big
        for idx_cur_pos in idx_orig + 1..self.m_gcode_lines.len() {
            // started extruding again! return segment extension
            if self.m_gcode_lines[idx_cur_pos].extruding() {
                return idx_cur_pos;
            }
            distance_traveled += self.m_gcode_lines[idx_cur_pos].dist_xy() as f64;
            // gap too big, dont extend segment
            if distance_traveled > MAX_IGNORED_GAP_BETWEEN_EXTRUDING_SEGMENTS {
                return idx_orig;
            }
        }
        // looped until end of layer and couldn't extend extrusion
        idx_orig
    }

    /// PressureEqualizer.cpp:178-209 `LayerResult PressureEqualizer::process_layer(LayerResult &&input)`. The last
    /// LayerResult must be LayerResult::make_nop_layer_result() because it always returns GCode for the previous layer.
    /// When process_layer is called for the first layer, then LayerResult::make_nop_layer_result() is returned.
    pub fn process_layer(&mut self, mut input: LayerResult) -> Result<LayerResult, String> {
        let is_first_layer = self.m_layer_results.is_empty();
        let next_layer_first_idx = self.m_gcode_lines.len();

        if !input.nop_layer_result {
            let gcode = std::mem::take(&mut input.gcode); // GCode is already processed, so it isn't needed to store it.
            self.process_layer_gcode(&gcode)?;
            self.m_layer_results.push_back(input);
        }

        if is_first_layer {
            // Buffer previous input result and output NOP.
            return Ok(LayerResult::make_nop_layer_result());
        }

        // Export previous layer.
        let mut prev_layer_result = self.m_layer_results.pop_front().expect("a layer is buffered");

        self.output_buffer.clear();
        self.output_buffer_prev_length = 0;
        for line_idx in 0..next_layer_first_idx {
            self.output_gcode_line(line_idx)?;
        }
        self.m_gcode_lines.drain(..next_layer_first_idx);

        if !self.output_buffer.is_empty() {
            prev_layer_result.gcode = String::from_utf8_lossy(&self.output_buffer).into_owned();
        }
        Ok(prev_layer_result)
    }

    /// PressureEqualizer.cpp:258-473. `None` for a line that is dropped.
    fn process_line(&mut self, line: &mut Cursor<'_>) -> Result<Option<GCodeLine>, String> {
        let raw = &line.text[line.pos..line.end];
        if line.text[line.pos..].starts_with(EXTRUSION_ROLE_TAG) {
            line.pos += EXTRUSION_ROLE_TAG.len();
            self.m_current_extrusion_role = line.strtol().0 as i32;
            return Ok(None);
        }

        let found_extrude_set_speed_tag = contains(raw, EXTRUDE_SET_SPEED_TAG);
        let found_extrude_end_tag = contains(raw, EXTRUDE_END_TAG);
        if found_extrude_set_speed_tag {
            self.opened_extrude_set_speed_block = true;
        } else if found_extrude_end_tag {
            self.opened_extrude_set_speed_block = false;
        }

        let mut buf = GCodeLine { raw: raw.to_vec(), pos_start: self.m_current_pos, extrusion_role: self.m_current_extrusion_role, ..Default::default() };

        // Parse the G-code line, store the result into the buf.
        match line.next().to_ascii_uppercase() {
            b'G' => {
                // Ignore invalid GCodes.
                if let Some(gcode) = line.parse_int() {
                    line.eatws();
                    match gcode {
                        0 | 1 => self.process_move(line, &mut buf)?,
                        92 => {
                            // G92 : Set Position
                            // Set a logical coordinate position to a new value without actually moving the machine motors.
                            // Which axes to set?
                            while !is_eol(line.peek()) {
                                let axis = match line.next().to_ascii_uppercase() {
                                    axis @ b'X'..=b'Z' => Some((axis - b'X') as usize),
                                    b'E' => Some(3),
                                    _ => None,
                                };
                                if let Some(axis) = axis {
                                    self.m_current_pos[axis] = if is_ws_or_eol(line.peek()) { 0.0 } else { line.parse_float()? };
                                }
                                line.eatws();
                            }
                        }
                        // Firmware retract and unretract, and the rest
                        _ => {}
                    }
                }
            }
            b'T' => {
                // Activate an extruder head. Ignore invalid GCodes starting with T.
                if let Some(new_extruder) = line.parse_int() {
                    self.m_current_extruder = new_extruder as usize;
                }
            }
            // Ignore the rest of the M-codes.
            _ => {}
        }

        buf.pos_end = self.m_current_pos;
        Ok(Some(buf))
    }

    /// PressureEqualizer.cpp:317-396: G0, G1. A FFF 3D printer does not make a difference between the two.
    fn process_move(&mut self, line: &mut Cursor<'_>, buf: &mut GCodeLine) -> Result<(), String> {
        buf.adjustable_flow = self.opened_extrude_set_speed_block;
        let mut new_pos = self.m_current_pos;
        let mut changed = [false; 5];
        while !is_eol(line.peek()) {
            let i = match line.next().to_ascii_uppercase() {
                axis @ b'X'..=b'Z' => (axis - b'X') as usize,
                b'E' => 3,
                b'F' => 4,
                _ => continue,
            };
            buf.pos_provided[i] = true;
            new_pos[i] = line.parse_float()?;
            if i == 3 && self.m_use_relative_e_distances {
                new_pos[i] += self.m_current_pos[i];
            }
            changed[i] = new_pos[i] != self.m_current_pos[i];
            line.eatws();
        }
        let diff = |i: usize| new_pos[i] - self.m_current_pos[i];
        // Extrusion, not a retract or unretract.
        if changed[3] && diff(3) >= 0.0 && (changed[0] || changed[1] || changed[2]) {
            // Moving in XY plane.
            // Calculate the volumetric extrusion rate.
            // volumetric extrusion rate = A_filament * F_xyz * L_e / L_xyz [mm^3/min]
            let len2 = squared_norm(diff(0), diff(1), diff(2));
            let crossection = *self.m_filament_crossections.get(self.m_current_extruder).ok_or("PressureEqualizer: unknown extruder")?;
            let rate = crossection * new_pos[4] * ((diff(3) * diff(3)) / len2).sqrt();
            buf.volumetric_extrusion_rate = rate;
            buf.volumetric_extrusion_rate_start = rate;
            buf.volumetric_extrusion_rate_end = rate;
        }
        self.m_current_pos = new_pos;
        Ok(())
    }

    /// PressureEqualizer.cpp:475-595
    fn output_gcode_line(&mut self, line_idx: usize) -> Result<(), String> {
        let mut line = std::mem::take(&mut self.m_gcode_lines[line_idx]);
        if !line.modified {
            self.push_to_output(&line.raw, true);
            return Ok(());
        }

        // The line was modified.
        // Find the comment.
        let raw = std::mem::take(&mut line.raw);
        let mut comment = raw.iter().position(|c| *c == b';').map(|start| String::from_utf8_lossy(&raw[start..]).into_owned());

        // get the gcode line length
        let l = line.dist_xyz();
        // number of segments this line can be broken down to
        let mut n_segments = (l / self.m_max_segment_length).ceil() as usize;

        // Orca:
        // Calculate the absolute difference in volumetric extrusion rate between the start and end point of the line.
        // Quantize it to 1mm3/min (0.016mm3/sec).
        let delta_volumetric_rate = (line.volumetric_extrusion_rate_end - line.volumetric_extrusion_rate_start)
            .abs()
            // For line with accel-then-decel, we also calc the max difference to the peak
            .max((line.volumetric_extrusion_rate - line.volumetric_extrusion_rate_start).abs())
            .max((line.volumetric_extrusion_rate - line.volumetric_extrusion_rate_end).abs())
            .round() as i32;

        // Emit the line with lowered extrusion rates.
        // Orca:
        // First, check if the change in volumetric extrusion rate is trivial (less than 10mm3/min -> 0.16mm3/sec (5mm/sec speed for a 0.25 mm nozzle).
        // Or if the line size is equal in length with the smallest segment.
        // If so, then emit the line as a single extrusion, i.e. dont split into segments.
        if n_segments == 1 || delta_volumetric_rate < NON_TRIVIAL_RATE_DELTA {
            let feedrate = line.feedrate() * line.volumetric_correction_avg();
            return self.push_line_to_output(line_idx, &line, feedrate, comment.take());
        }

        // The line needs to be split the line into segments and apply extrusion rate smoothing
        let original_feedrate = line.feedrate();
        // Update the initial and final feed rate values.
        line.pos_start[4] = line.volumetric_extrusion_rate_start * line.pos_end[4] / line.volumetric_extrusion_rate;
        line.pos_end[4] = line.volumetric_extrusion_rate_end * line.pos_end[4] / line.volumetric_extrusion_rate;
        if self.push_accel_steady_decel(line_idx, &mut line, l, original_feedrate, &mut comment)? {
            return Ok(());
        }
        let accelerating = line.volumetric_extrusion_rate_start < line.volumetric_extrusion_rate_end;
        let feed_avg = 0.5f32 * (line.pos_start[4] + line.pos_end[4]);
        // Limiting volumetric extrusion rate slope for this segment.
        let max_volumetric_extrusion_rate_slope =
            if accelerating { line.max_volumetric_extrusion_rate_slope_positive } else { line.max_volumetric_extrusion_rate_slope_negative };
        // Total time for the segment, corrected for the possibly lowered volumetric feed rate,
        // if accelerating / decelerating over the complete segment.
        let t_total = line.dist_xyz() / feed_avg;
        // Time of the acceleration / deceleration part of the segment, if accelerating / decelerating
        // with the maximum volumetric extrusion rate slope.
        let t_acc = (line.volumetric_extrusion_rate_start - line.volumetric_extrusion_rate_end).abs() / max_volumetric_extrusion_rate_slope;
        let mut l_acc = l;
        let mut l_steady = 0.0f32;
        if t_acc < t_total {
            // One may achieve higher print speeds if part of the segment is not speed limited.
            l_acc = t_acc * feed_avg;
            l_steady = l - l_acc;
            if l_steady < 0.5f32 * self.m_max_segment_length {
                l_acc = l;
                l_steady = 0.0;
            } else {
                n_segments = (l_acc / self.m_max_segment_length).ceil() as usize;
            }
        }
        let mut pos_start = line.pos_start;
        let mut pos_end = line.pos_end;
        let mut pos_end2 = pos_end;
        if l_steady > 0.0 {
            // There will be a steady feed segment emitted.
            line.pos_provided[..4].fill(true);
            if accelerating {
                // Prepare the final steady feed rate segment.
                pos_end2 = pos_end;
                let t = l_acc / l;
                for i in 0..4 {
                    pos_end[i] = lerp(pos_start[i], pos_end[i], t);
                }
            } else {
                // Emit the steady feed rate segment.
                let t = l_steady / l;
                for i in 0..4 {
                    line.pos_end[i] = lerp(pos_start[i], pos_end[i], t);
                }
                self.push_line_to_output(line_idx, &line, pos_start[4], comment.take())?;

                let new_pos_start_feedrate = pos_start[4];
                line.pos_start = line.pos_end;
                pos_start = line.pos_end;
                line.pos_start[4] = new_pos_start_feedrate;
                pos_start[4] = new_pos_start_feedrate;
            }
        }
        // Split the segment into pieces.
        for i in 1..n_segments {
            let t = i as f32 / n_segments as f32;
            for j in 0..4 {
                line.pos_end[j] = lerp(pos_start[j], pos_end[j], t);
                line.pos_provided[j] = true;
            }
            // Interpolate the feed rate at the center of the segment.
            let feedrate = pos_start[4] + (pos_end[4] - pos_start[4]) * (i as f32 - 0.5f32) / n_segments as f32;
            self.push_line_to_output(line_idx, &line, feedrate, comment.take())?;
            line.pos_start = line.pos_end;
        }
        let last = if l_steady > 0.0 && accelerating { &pos_end2 } else { &pos_end };
        line.pos_end[..4].copy_from_slice(&last[..4]);
        line.pos_provided[..4].fill(true);
        self.push_line_to_output(line_idx, &line, pos_end[4], comment.take())
    }

    /// PressureEqualizer.cpp:523-640. Handle special case where both start & end extrusion rates are smaller than the
    /// original extrusion rate, which means we need to do an accel-then-decel movements to achieve potentially max print
    /// speed. False where the C++ goes on with the single slope.
    fn push_accel_steady_decel(&mut self, line_idx: usize, line: &mut GCodeLine, l: f32, original_feedrate: f32, comment: &mut Option<String>) -> Result<bool, String> {
        let (rate, rate_start, rate_end) = (line.volumetric_extrusion_rate, line.volumetric_extrusion_rate_start, line.volumetric_extrusion_rate_end);
        if !(rate > rate_start && rate > rate_end) {
            return Ok(false);
        }
        // total extrusion amount of the original line
        let original_extrusion = l as f64 * rate as f64 / original_feedrate as f64;

        // make sure there is a steady segment that's no shorter than `m_max_segment_length`
        let min_steady_extrusion = original_extrusion * self.m_max_segment_length as f64 / l as f64;
        let max_sloped_extrusion = original_extrusion - min_steady_extrusion;

        // Calculate the maximum possible peak extrusion rate
        // amount of extrusion if accelerate from volumetric_extrusion_rate_start to volumetric_extrusion_rate then
        // decelerate from volumetric_extrusion_rate to volumetric_extrusion_rate_end with max slope rate
        let pow2 = |x: f32| x as f64 * x as f64;
        let (e_2, e0_2, e1_2) = (pow2(rate), pow2(rate_start), pow2(rate_end));
        let sp = line.max_volumetric_extrusion_rate_slope_positive as f64;
        let sn = line.max_volumetric_extrusion_rate_slope_negative as f64;
        let sloped_extrusion = (e_2 - e0_2) / 2.0 / sp + (e_2 - e1_2) / 2.0 / sn;

        let mut target_max_extrusion_rate = rate as f64;
        if sloped_extrusion > max_sloped_extrusion {
            // We don't have enough time to accel to max possible extrusion rate
            // now we calculate the actual possible value
            target_max_extrusion_rate = (sp.mul_add(e1_2, (2.0 * max_sloped_extrusion * sp).mul_add(sn, sn * e0_2)) / (sp + sn)).sqrt();

            // Worst case: we don't have enough time to do an accl-steady-decel movement at all, fallback to the old fashion
            // single slope mode
            if target_max_extrusion_rate <= rate_start as f64 || target_max_extrusion_rate <= rate_end as f64 {
                return Ok(false);
            }
        }

        // if the extrusion rate change is trivial, then ignore this algorithm and use the single sloped version instead
        let to_start = (target_max_extrusion_rate - rate_start as f64).abs();
        let to_end = (target_max_extrusion_rate - rate_end as f64).abs();
        // important! it's MIN here not max!
        if (if to_end < to_start { to_end } else { to_start }).round() as i32 >= NON_TRIVIAL_RATE_DELTA {
            // we then have the target max feedrate when we reach target_max_extrusion_rate
            let target_max_feedrate = original_feedrate as f64 * target_max_extrusion_rate / rate as f64;

            // calculate the accel and deccel time & length
            let t_acc = (target_max_extrusion_rate - rate_start as f64) / sp;
            let l_acc = t_acc * (target_max_feedrate + line.pos_start[4] as f64) / 2.0;
            let t_dec = (target_max_extrusion_rate - rate_end as f64) / sn;
            let l_dec = t_dec * (target_max_feedrate + line.pos_end[4] as f64) / 2.0;

            let pos_end_bak = line.pos_end; // backup the final pos
            let mut pos_start = line.pos_start;
            let mut pos_end = line.pos_end;

            // calculate the end pos of the accel slope
            let t = (l_acc / l as f64) as f32;
            for i in 0..4 {
                pos_end[i] = lerp(pos_start[i], pos_end_bak[i], t);
                line.pos_provided[i] = true;
            }
            // emit accel slope in nSegments
            let n_segments = (l_acc / self.m_max_segment_length as f64).ceil() as usize;
            for i in 1..=n_segments {
                let t = i as f32 / n_segments as f32;
                for j in 0..4 {
                    line.pos_end[j] = lerp(pos_start[j], pos_end[j], t);
                }
                // Interpolate the feed rate at the center of the segment.
                let start = pos_start[4] as f64;
                let feedrate = start + (target_max_feedrate - start) * (i as f32 - 0.5f32) as f64 / n_segments as f32 as f64;
                self.push_line_to_output(line_idx, line, feedrate as f32, comment.take())?;
                line.pos_start = line.pos_end;
            }

            // calculate the end pos of the steady segment
            let t = ((l as f64 - l_dec) / l as f64) as f32;
            for i in 0..4 {
                line.pos_end[i] = lerp(pos_start[i], pos_end_bak[i], t);
            }
            // emit the steady feed rate segment
            self.push_line_to_output(line_idx, line, target_max_feedrate as f32, None)?;
            line.pos_start = line.pos_end;

            // calculate the start pos of the decl slope
            pos_start = line.pos_end;
            line.pos_start[4] = target_max_feedrate as f32;
            pos_start[4] = target_max_feedrate as f32;
            // emit deccel slope in nSegments
            let n_segments = (l_dec / self.m_max_segment_length as f64).ceil() as usize;
            for i in 1..=n_segments {
                let t = i as f32 / n_segments as f32;
                for j in 0..4 {
                    line.pos_end[j] = lerp(pos_start[j], pos_end_bak[j], t);
                }
                // Interpolate the feed rate at the center of the segment.
                let feedrate = pos_start[4] + (pos_end_bak[4] - pos_start[4]) * (i as f32 - 0.5f32) / n_segments as f32;
                self.push_line_to_output(line_idx, line, feedrate, None)?;
                line.pos_start = line.pos_end;
            }

            // finish the movement by moving to end pos
            line.pos_end[..4].copy_from_slice(&pos_end_bak[..4]);
            self.push_line_to_output(line_idx, line, pos_end_bak[4], None)?;
            return Ok(true);
        }
        Ok(false)
    }

    /// The flow rate of these extrusion types is not altered.
    /// Orca: Limit ERS to external perimeters and overhangs if option selected by user
    fn keeps_flow_rate(&self, line: &GCodeLine) -> bool {
        !line.adjustable_flow
            || line.extrusion_role == ER_BRIDGE_INFILL
            || line.extrusion_role == ER_IRONING
            || (self.m_extrusion_rate_smoothing_external_perimeter_only
                && line.extrusion_role != ER_OVERHANG_PERIMETER
                && line.extrusion_role != ER_EXTERNAL_PERIMETER)
    }

    /// PressureEqualizer.cpp:597-727: go back from the last line and lower the feedtrate to decrease the slope of the
    /// extrusion rate changes. Then go forward and adjust the feedrate to decrease the slope of the extrusion rate changes.
    fn adjust_volumetric_rate(&mut self, first_line_idx: usize, last_line_idx: usize) {
        // don't bother adjusting volumetric rate if there's no gcode to adjust
        if last_line_idx - first_line_idx < 2 {
            return;
        }

        let mut line_idx = last_line_idx;
        if line_idx == first_line_idx || !self.m_gcode_lines[line_idx].extruding() {
            // Nothing to do, the last move is not extruding.
            return;
        }
        let mut feedrate_per_extrusion_role = [f32::MAX; ROLE_COUNT];
        feedrate_per_extrusion_role[self.m_gcode_lines[line_idx].extrusion_role as usize] = self.m_gcode_lines[line_idx].volumetric_extrusion_rate_start;

        while line_idx != first_line_idx {
            let mut idx_prev = line_idx - 1;
            while !self.m_gcode_lines[idx_prev].extruding() && idx_prev != first_line_idx {
                idx_prev -= 1;
            }
            if !self.m_gcode_lines[idx_prev].extruding() {
                break;
            }
            // Don't decelerate before ironing.
            if self.m_gcode_lines[line_idx].extrusion_role == ER_IRONING {
                line_idx = idx_prev;
                continue;
            }
            // Volumetric extrusion rate at the start of the succeding segment.
            let rate_succ = self.m_gcode_lines[line_idx].volumetric_extrusion_rate_start;
            // What is the gradient of the extrusion rate between idx_prev and idx?
            line_idx = idx_prev;
            let keeps_flow_rate = self.keeps_flow_rate(&self.m_gcode_lines[line_idx]);
            let line = &mut self.m_gcode_lines[line_idx];

            for i_role in 1..ROLE_COUNT {
                let rate_slope = self.m_max_volumetric_extrusion_rate_slopes[i_role].negative;
                if rate_slope == 0.0 || feedrate_per_extrusion_role[i_role] == f32::MAX {
                    continue; // The negative rate is unlimited or the rate for ExtrusionRole iRole is unlimited.
                }
                let same_role = i_role == line.extrusion_role as usize;

                let mut rate_end = feedrate_per_extrusion_role[i_role];
                if same_role && rate_succ < rate_end {
                    // Limit by the succeeding volumetric flow rate.
                    rate_end = rate_succ;
                }

                if keeps_flow_rate {
                    rate_end = line.volumetric_extrusion_rate_end;
                } else if line.volumetric_extrusion_rate_end > rate_end {
                    line.volumetric_extrusion_rate_end = rate_end;
                    line.max_volumetric_extrusion_rate_slope_negative = rate_slope;
                    line.modified = true;
                } else if same_role {
                    rate_end = line.volumetric_extrusion_rate_end;
                } else {
                    // Use the original, 'floating' extrusion rate as a starting point for the limiter.
                }

                if line.adjustable_flow {
                    let rate_start = rate_end.mul_add(rate_end, 2.0 * line.volumetric_extrusion_rate * line.dist_xyz() * rate_slope / line.feedrate()).sqrt();
                    if rate_start < line.volumetric_extrusion_rate_start {
                        // Limit the volumetric extrusion rate at the start of this segment due to a segment
                        // of ExtrusionType iRole, which will be extruded in the future.
                        line.volumetric_extrusion_rate_start = rate_start;
                        line.max_volumetric_extrusion_rate_slope_negative = rate_slope;
                        line.modified = true;
                    }
                }
                // Don't store feed rate for ironing
                if line.extrusion_role != ER_IRONING {
                    feedrate_per_extrusion_role[i_role] = line.volumetric_extrusion_rate_start;
                }
            }
        }

        feedrate_per_extrusion_role = [f32::MAX; ROLE_COUNT];
        feedrate_per_extrusion_role[self.m_gcode_lines[line_idx].extrusion_role as usize] = self.m_gcode_lines[line_idx].volumetric_extrusion_rate_end;

        while line_idx != last_line_idx {
            let mut idx_next = line_idx + 1;
            while !self.m_gcode_lines[idx_next].extruding() && idx_next != last_line_idx {
                idx_next += 1;
            }
            if !self.m_gcode_lines[idx_next].extruding() {
                break;
            }
            // Don't accelerate after ironing.
            if self.m_gcode_lines[line_idx].extrusion_role == ER_IRONING {
                line_idx = idx_next;
                continue;
            }
            let rate_prec = self.m_gcode_lines[line_idx].volumetric_extrusion_rate_end;
            // What is the gradient of the extrusion rate between idx_prev and idx?
            line_idx = idx_next;
            let keeps_flow_rate = self.keeps_flow_rate(&self.m_gcode_lines[line_idx]);
            let line = &mut self.m_gcode_lines[line_idx];

            for i_role in 1..ROLE_COUNT {
                let rate_slope = self.m_max_volumetric_extrusion_rate_slopes[i_role].positive;
                if rate_slope == 0.0 || feedrate_per_extrusion_role[i_role] == f32::MAX {
                    continue; // The positive rate is unlimited or the rate for ExtrusionRole iRole is unlimited.
                }
                let same_role = i_role == line.extrusion_role as usize;

                let mut rate_start = feedrate_per_extrusion_role[i_role];
                if keeps_flow_rate {
                    rate_start = line.volumetric_extrusion_rate_start;
                } else if same_role && rate_prec < rate_start {
                    rate_start = rate_prec;
                }

                if line.volumetric_extrusion_rate_start > rate_start {
                    line.volumetric_extrusion_rate_start = rate_start;
                    line.max_volumetric_extrusion_rate_slope_positive = rate_slope;
                    line.modified = true;
                } else if same_role {
                    rate_start = line.volumetric_extrusion_rate_start;
                } else {
                    // Use the original, 'floating' extrusion rate as a starting point for the limiter.
                }

                if line.adjustable_flow {
                    let rate_end = rate_start.mul_add(rate_start, 2.0 * line.volumetric_extrusion_rate * line.dist_xyz() * rate_slope / line.feedrate()).sqrt();
                    if rate_end < line.volumetric_extrusion_rate_end {
                        // Limit the volumetric extrusion rate at the start of this segment due to a segment
                        // of ExtrusionType iRole, which was extruded before.
                        line.volumetric_extrusion_rate_end = rate_end;
                        line.max_volumetric_extrusion_rate_slope_positive = rate_slope;
                        line.modified = true;
                    }
                }
                // Don't store feed rate for ironing
                if line.extrusion_role != ER_IRONING {
                    feedrate_per_extrusion_role[i_role] = line.volumetric_extrusion_rate_end;
                }
            }
        }
    }

    /// PressureEqualizer.cpp:729-770: push the text to the end of the output_buffer.
    fn push_to_output(&mut self, text: &[u8], add_eol: bool) {
        // Copy the text to the output.
        if !text.is_empty() {
            self.output_buffer_prev_length = self.output_buffer.len();
            self.output_buffer.extend_from_slice(text);
        }
        if add_eol {
            self.output_buffer.push(b'\n');
        }
    }

    /// PressureEqualizer.cpp:791-826: push a G-code line to the output. `line` is the line `line_idx`.
    fn push_line_to_output(&mut self, line_idx: usize, line: &GCodeLine, mut new_feedrate: f32, comment: Option<String>) -> Result<(), String> {
        // Orca: sanity check, 1 mm/s is the minimum feedrate.
        if new_feedrate < 60.0 {
            new_feedrate = 60.0;
        }
        // Quantize speed changes to a minimum of 1mm/sec, to reduce gcode volume for trivial speed changes.
        new_feedrate = ((new_feedrate as f64 / 60.0).round() * 60.0) as f32;
        if line_idx > 0 && !self.output_buffer.is_empty() && is_just_line_with_extrude_set_speed_tag(&self.output_buffer[self.output_buffer_prev_length..])? {
            // Remove the last line because it only sets the speed for an empty block of g-code lines, so it is useless.
            self.output_buffer.truncate(self.output_buffer_prev_length);
        } else {
            self.push_to_output(EXTRUDE_END_TAG.as_bytes(), true);
        }

        // Supports keep the standard precision, see GCode::extrude_support().
        let high_precision = self.m_high_precision && !(ER_SUPPORT_MATERIAL..=ER_SUPPORT_TRANSITION).contains(&line.extrusion_role);
        let mut feedrate_formatter = GCodeFormatter::g1(high_precision);
        feedrate_formatter.emit_f(new_feedrate as f64);
        feedrate_formatter.emit_string(EXTRUDE_SET_SPEED_TAG);
        if line.extrusion_role == ER_EXTERNAL_PERIMETER {
            feedrate_formatter.emit_string(EXTERNAL_PERIMETER_TAG);
        }
        self.push_to_output(feedrate_formatter.string().as_bytes(), false);

        let mut extrusion_formatter = GCodeFormatter::g1(high_precision);
        for axis_idx in 0..3 {
            if line.pos_provided[axis_idx] {
                extrusion_formatter.emit_axis(b'X' + axis_idx as u8, line.pos_end[axis_idx] as f64, GCodeFormatter::xyz_digits(high_precision));
            }
        }
        let e = if self.m_use_relative_e_distances { line.pos_end[3] - line.pos_start[3] } else { line.pos_end[3] };
        extrusion_formatter.emit_e(e as f64);

        if let Some(comment) = comment {
            extrusion_formatter.emit_string(&comment);
        }
        self.push_to_output(extrusion_formatter.string().as_bytes(), false);
        Ok(())
    }
}

/// PressureEqualizer.cpp:772-789
///
/// FIDELITY-NOTE: the first test of the C++ (`line.empty() && ...`) never rejects a line, so the fourth character decides,
/// and a line that ends there is an error, as in the C++.
fn is_just_line_with_extrude_set_speed_tag(line: &[u8]) -> Result<bool, String> {
    let mut p_line = Cursor { text: line, pos: 3, end: line.len() };
    if !is_eol(p_line.peek()) && p_line.next().to_ascii_uppercase() != b'F' {
        return Ok(false);
    }
    p_line.parse_float()?;
    p_line.eatws();
    p_line.pos += EXTRUDE_SET_SPEED_TAG.len();
    Ok(p_line.pos <= line.len() && is_eol(p_line.peek()))
}

pub(super) fn contains(text: &[u8], what: &str) -> bool {
    text.windows(what.len()).any(|window| window == what.as_bytes())
}

/// Is a white space?
fn is_ws(c: u8) -> bool {
    c == b' ' || c == b'\t'
}

/// Is it an end of line? Consider a comment to be an end of line as well.
pub(super) fn is_eol(c: u8) -> bool {
    matches!(c, 0 | b'\r' | b'\n' | b';')
}

/// Is it a white space or end of line?
pub(super) fn is_ws_or_eol(c: u8) -> bool {
    is_ws(c) || is_eol(c)
}

/// A `const char *` into a zero terminated text, and the end of the current line.
pub(super) struct Cursor<'t> {
    pub(super) text: &'t [u8],
    pub(super) pos: usize,
    pub(super) end: usize,
}

impl Cursor<'_> {
    pub(super) fn peek(&self) -> u8 {
        self.text.get(self.pos).copied().unwrap_or(0)
    }

    pub(super) fn next(&mut self) -> u8 {
        let c = self.peek();
        self.pos += 1;
        c
    }

    /// PressureEqualizer.cpp:218-223
    pub(super) fn eatws(&mut self) {
        while is_ws(self.peek()) {
            self.pos += 1;
        }
    }

    /// `strtol(line, &endptr, 10)`: the number and `endptr`, the current position when there is no number
    pub(super) fn strtol(&self) -> (i64, usize) {
        let mut end = self.pos;
        let at = |i: usize| self.text.get(i).copied().unwrap_or(0);
        while matches!(at(end), b' ' | b'\t'..=b'\r') {
            end += 1;
        }
        let negative = at(end) == b'-';
        if matches!(at(end), b'-' | b'+') {
            end += 1;
        }
        let first_digit = end;
        let mut value = 0i64;
        while at(end).is_ascii_digit() {
            value = value.saturating_mul(10).saturating_add((at(end) - b'0') as i64);
            end += 1;
        }
        if end == first_digit {
            return (0, self.pos);
        }
        (if negative { -value } else { value }, end)
    }

    /// PressureEqualizer.cpp:225-235. `None` where the C++ throws `InvalidArgument`.
    pub(super) fn parse_int(&mut self) -> Option<i32> {
        let (value, end) = self.strtol();
        if !is_ws_or_eol(self.text.get(end).copied().unwrap_or(0)) {
            return None;
        }
        self.pos = end;
        Some(value as i32)
    }

    /// PressureEqualizer.cpp:237-256, the number as `fast_float::from_chars` reads it.
    pub(super) fn parse_float(&mut self) -> Result<f32, String> {
        let error = || "PressureEqualizer: Error parsing a float".to_string();
        let line = self.text.get(self.pos..self.end).unwrap_or(&[]);
        let digits = |from: usize| line[from..].iter().take_while(|c| c.is_ascii_digit()).count();
        let mut len = usize::from(line.first() == Some(&b'-'));
        let integral = digits(len);
        len += integral;
        let mut fractional = 0;
        if line.get(len) == Some(&b'.') {
            fractional = digits(len + 1);
            len += 1 + fractional;
        }
        if integral + fractional == 0 {
            return Err(error());
        }
        if matches!(line.get(len), Some(b'e' | b'E')) {
            let sign = usize::from(matches!(line.get(len + 1), Some(b'-' | b'+')));
            if len + 1 + sign < line.len() {
                let exponent = digits(len + 1 + sign);
                if exponent > 0 {
                    len += 1 + sign + exponent;
                }
            }
        }
        if !is_ws_or_eol(self.text.get(self.pos + len).copied().unwrap_or(0)) {
            return Err(error());
        }
        let value = std::str::from_utf8(&line[..len]).ok().and_then(|text| text.parse::<f32>().ok()).ok_or_else(error)?;
        self.pos += len;
        Ok(value)
    }
}
