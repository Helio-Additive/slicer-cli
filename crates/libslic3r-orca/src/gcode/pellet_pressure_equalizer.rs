//! `GCode/PelletPressureEqualizer.cpp` and `.hpp` of `libslic3r/orcaslicer-pellet/files`: the flow ramps for screw extruders,
//! used for pellet printers with `pellet_ers_mode` in place of the engine's PressureEqualizer.
//!
//! FIDELITY-NOTE: left out are the parameter sweeps, which only a calibration of the desktop app starts (`Calib_Params` is
//! null in `GCode::_do_export`, and nothing writes a `;_ERS_SWEEP` tag), and the equalizing without `pellet_ers_mode`, for
//! which the export makes the engine's own equalizer.

use super::pressure_equalizer::{
    contains, is_eol, is_ws_or_eol, lerp, squared_norm, Cursor, ExtrusionRateSlope, ER_BRIDGE_INFILL, ER_EXTERNAL_PERIMETER, ER_IRONING,
    ER_OVERHANG_PERIMETER, ER_SUPPORT_MATERIAL, ER_SUPPORT_TRANSITION, EXTERNAL_PERIMETER_TAG, EXTRUDE_END_TAG, EXTRUDE_SET_SPEED_TAG, EXTRUSION_ROLE_TAG,
    ROLE_COUNT,
};
use crate::g_code::{role_number, LayerResult};
use crate::g_code_writer::GCodeFormatter;
use crate::print_config::enums::PelletERSRampProfile;
use libslic3r::config::ConfigEnum;
use libslic3r::extrusion_entity::ExtrusionRole;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r_snapmaker::config_access::ConfigAccess;
use std::collections::VecDeque;

const RAMPUP: &str = ";_ERS_RAMPUP";
const RAMPDOWN: &str = ";_ERS_RAMPDOWN";
const STEADY: &str = ";_ERS_STEADY";

/// PelletPressureEqualizer.hpp:185-260 `struct GCodeLine`, without what is written and never read.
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
    /// Index of the active extruder.
    extruder_id: usize,
    extrusion_role: i32,
    volumetric_extrusion_rate: f32,
    volumetric_extrusion_rate_start: f32,
    volumetric_extrusion_rate_end: f32,
    /// Volumetric extrusion rate slope limiting this segment. If set to zero, the slope is unlimited.
    max_volumetric_extrusion_rate_slope_positive: f32,
    max_volumetric_extrusion_rate_slope_negative: f32,
    adjustable_flow: bool,
    /// Set by the boundary handling to tell the ramps from the limits of the two passes.
    pellet_ramp: bool,
    /// Travel distance from previous position to this polyline start (mm)
    travel_before_polyline: f32,
    /// Travel distance from this polyline end to next polyline start (mm)
    travel_after_polyline: f32,
}

impl GCodeLine {
    fn diff(&self, axis: usize) -> f32 {
        self.pos_end[axis] - self.pos_start[axis]
    }
    fn extruding(&self) -> bool {
        (self.diff(0).abs() > 0.0 || self.diff(1).abs() > 0.0) && self.pos_end[3] > self.pos_start[3]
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
    /// PelletPressureEqualizer.cpp:879-884: a line that only sets the speed: "G1 F1200 E0.4" and "G1 F1200 Z5" do more.
    fn sets_feedrate_only(&self) -> bool {
        self.pos_provided == [false, false, false, false, true] && contains(&self.raw, "G1 F")
    }
    /// The comment of the line, with its semicolon.
    fn comment(&self) -> Option<String> {
        self.raw.iter().position(|c| *c == b';').map(|start| String::from_utf8_lossy(&self.raw[start..]).into_owned())
    }
    /// Ends the line at `t` between two points and writes its X, Y, Z and E.
    fn end_between(&mut self, start: &[f32; 5], end: &[f32; 5], t: f32) {
        for j in 0..4 {
            self.pos_end[j] = lerp(start[j], end[j], t);
            self.pos_provided[j] = true;
        }
    }
    /// Ends the line at `end` and writes its X, Y, Z and E.
    fn end_at(&mut self, end: &[f32; 5]) {
        self.pos_end[..4].copy_from_slice(&end[..4]);
        self.pos_provided[..4].fill(true);
    }
}

/// `std::min(a, b)`
fn min(a: f32, b: f32) -> f32 {
    if b < a {
        b
    } else {
        a
    }
}

/// PelletPressureEqualizer.cpp:850-877: the feedrate at `t` within a ramp zone, 0 at its start and 1 at its end.
///
/// Profile shapes (ramp-up, f_start < f_end):
///   Linear:      constant acceleration
///   Sqrt:        kinematic v² = v₀²+2as, fast initial ramp, gentle approach to target
///   Exponential: first-order response, fastest initial ramp, asymptotic approach (k=3, ~95% at t=1)
fn interpolate_ramp(f_start: f32, f_end: f32, t: f32, profile: PelletERSRampProfile) -> f32 {
    match profile {
        PelletERSRampProfile::Sqrt => f_start.mul_add(f_start, f_end.mul_add(f_end, -(f_start * f_start)) * t).sqrt(),
        PelletERSRampProfile::Exponential => (-(f_end - f_start)).mul_add((-3.0f32 * t).exp(), f_end),
        PelletERSRampProfile::Linear => lerp(f_start, f_end, t),
    }
}

/// `2 * slope * rate * dist / feedrate` over the square of `rate_from`: the rate at the other end of a line.
fn rate_after(rate_from: f32, slope: f32, rate: f32, dist: f32, feedrate: f32) -> f32 {
    rate_from.mul_add(rate_from, 2.0f32 * slope * rate * dist / feedrate).sqrt()
}

/// One continuous line of plastic, between the marks of `GCode::_extrude`.
struct PolylineSegment {
    seg_start: usize,
    seg_end: usize,
    first_e_idx: usize,
    last_e_idx: usize,
    travel_distance: f32,
}

/// PelletPressureEqualizer.hpp:24-321 `class PelletPressureEqualizer`
pub struct PelletPressureEqualizer {
    m_use_relative_e_distances: bool,
    m_high_precision: bool,
    m_max_volumetric_extrusion_rate_slopes: [ExtrusionRateSlope; ROLE_COUNT],
    /// The slopes of every role but ironing.
    m_max_volumetric_extrusion_rate_slope: ExtrusionRateSlope,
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
    /// Travel threshold below which ramp-up/ramp-down is skipped (treated as continuous)
    m_pellet_ers_travel_threshold: f32,
    /// Feedrate interpolation curve shape during ramp-up/ramp-down
    m_pellet_ers_ramp_profile: PelletERSRampProfile,
    /// Minimum volumetric rate at ramp boundaries (mm³/min)
    m_pellet_ers_min_rate: f32,
    /// Flow compensation factors applied to the extruded amount (E) inside ramp zones. Applied only with relative E distances.
    m_pellet_ers_rampup_flow: f32,
    m_pellet_ers_rampdown_flow: f32,
    /// Time constant of the melt pressure reservoir (seconds, 0 = disabled).
    m_pellet_ers_pressure_tau: f32,
    opened_extrude_set_speed_block: bool,
    output_buffer: Vec<u8>,
    m_layer_results: VecDeque<LayerResult>,
    m_gcode_lines: Vec<GCodeLine>,
}

impl PelletPressureEqualizer {
    /// PelletPressureEqualizer.cpp:41-126. The export makes one only for a slope above zero.
    pub fn new(config: &DynamicPrintConfig) -> Self {
        // Calculate filamet crossections for the multiple extruders.
        let m_filament_crossections = config.floats("filament_diameter").iter().map(|r| (0.25f32 as f64 * std::f64::consts::PI * r * r) as f32).collect();
        let float = |key: &str| config.float(key) as f32;
        let slope_raw = float("max_volumetric_extrusion_rate_slope") * 60.0 * 60.0;
        let deceleration_slope = float("pellet_ers_deceleration_slope") * 60.0 * 60.0; // mm³/s² → mm³/min²
        let m_pellet_ers_ramp_profile = PelletERSRampProfile::from_i32(config.int("pellet_ers_ramp_profile"));

        // PelletPressureEqualizer.cpp:326-361 `apply_effective_slopes()`
        // Ramp profile peak correction: the ramp length is computed for a constant dQ/dt (the Sqrt law). Linear and
        // Exponential redistribute the same ramp with local peaks of ~2x / ~3x the average: divide the effective slope so the
        // instantaneous flow acceleration never exceeds the configured mm³/s² value.
        let divisor = match m_pellet_ers_ramp_profile {
            PelletERSRampProfile::Sqrt => 1.0f32,
            PelletERSRampProfile::Linear => 2.0,
            PelletERSRampProfile::Exponential => 3.0,
        };
        // The deceleration slope (when set) applies to ALL negative transitions, not only to the boundary ramp-downs: the
        // pressure release asymmetry is a property of the screw, not of the travels.
        let negative_raw = if deceleration_slope > 0.0 { deceleration_slope } else { slope_raw };
        let slope = ExtrusionRateSlope { positive: slope_raw / divisor, negative: negative_raw / divisor };
        let mut m_max_volumetric_extrusion_rate_slopes = [slope; ROLE_COUNT];
        // Don't regulate the pressure before and after ironing.
        m_max_volumetric_extrusion_rate_slopes[ER_IRONING as usize] = ExtrusionRateSlope::default();

        PelletPressureEqualizer {
            m_use_relative_e_distances: config.boolean("use_relative_e_distances"),
            m_high_precision: config.boolean("high_precision_gcode"),
            m_max_volumetric_extrusion_rate_slopes,
            m_max_volumetric_extrusion_rate_slope: slope,
            m_filament_crossections,
            // Zero the position of the XYZE axes + the current feed
            m_current_pos: [0.0; 5],
            m_current_extruder: 0,
            m_current_extrusion_role: role_number(ExtrusionRole::None),
            m_max_segment_length: float("max_volumetric_extrusion_rate_slope_segment_length"),
            m_extrusion_rate_smoothing_external_perimeter_only: config.boolean("extrusion_rate_smoothing_external_perimeter_only"),
            // Floor at 0.05 mm: with threshold 0, contiguous polylines (travel_mm=0, e.g. the
            // scarf-seam split of a loop) would otherwise trigger a full ramp-down/ramp-up
            // cycle across a zero-length gap, plunging the flow far below the minimum rate.
            m_pellet_ers_travel_threshold: float("pellet_ers_travel_threshold_mm").max(0.05),
            m_pellet_ers_ramp_profile,
            m_pellet_ers_min_rate: float("pellet_ers_min_rate") * 60.0, // mm³/s → mm³/min
            m_pellet_ers_rampup_flow: float("pellet_ers_rampup_flow") * 0.01, // % → factor
            m_pellet_ers_rampdown_flow: float("pellet_ers_rampdown_flow") * 0.01, // % → factor
            m_pellet_ers_pressure_tau: float("pellet_ers_pressure_tau"), // seconds
            opened_extrude_set_speed_block: false,
            output_buffer: Vec::new(),
            m_layer_results: VecDeque::new(),
            m_gcode_lines: Vec::new(),
        }
    }

    /// PelletPressureEqualizer.cpp:128-265 `void PelletPressureEqualizer::process_layer(const std::string &gcode)`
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

        // --- Pass 1: the POLYLINE_START/END markers of GCode::_extrude() ---
        let segments = self.merged_segments();
        // --- Assign travel_before and travel_after to GCodeLines ---
        for (i, seg) in segments.iter().enumerate() {
            // travel_before: distance from previous position to this segment's start
            self.m_gcode_lines[seg.first_e_idx].travel_before_polyline = seg.travel_distance;
            // travel_after: the NEXT segment's travel_distance is this segment's travel_after
            if let Some(next) = segments.get(i + 1) {
                self.m_gcode_lines[seg.last_e_idx].travel_after_polyline = next.travel_distance;
            }
            // Last segment: travel_after stays 0
        }
        // --- Pass 2: Process ERS for each segment ---
        for seg in &segments {
            self.adjust_volumetric_rate(seg.seg_start, seg.seg_end, true, true);
        }
        Ok(())
    }

    /// PelletPressureEqualizer.cpp:158-241: the lines of plastic, those with a travel below the threshold between them as one.
    fn merged_segments(&self) -> Vec<PolylineSegment> {
        let lines = &self.m_gcode_lines;
        let next_mark = |from: usize, mark: &str| lines[from..].iter().position(|line| contains(&line.raw, mark)).map(|i| from + i);
        let mut merged: Vec<PolylineSegment> = Vec::new();
        let mut idx = 0;
        while let Some(seg_start) = next_mark(idx, ";POLYLINE_START") {
            let Some(seg_end) = next_mark(seg_start + 1, ";POLYLINE_END") else { break };
            idx = seg_end + 1;
            // ";POLYLINE_START id=N travel_mm=X"
            let mark = String::from_utf8_lossy(&lines[seg_start].raw);
            let travel_distance = mark.split_once("travel_mm=").and_then(|(_, travel)| travel.split([' ', '\n']).next()?.parse::<f32>().ok()).unwrap_or(0.0);
            // Find first and last actual extruding lines within the segment
            let Some(first_e_idx) = (seg_start..seg_end).find(|&i| lines[i].extruding()) else { continue };
            let last_e_idx = (first_e_idx..=seg_end).rev().find(|&i| lines[i].extruding()).unwrap_or(first_e_idx);
            // When travel between two polylines is below threshold, they form a continuous
            // extrusion stream.  Merging ensures the ramp-up from the first polyline
            // continues into the next one instead of restarting at steady state.
            match merged.last_mut() {
                Some(last) if travel_distance < self.m_pellet_ers_travel_threshold => {
                    last.seg_end = seg_end;
                    last.last_e_idx = last_e_idx;
                }
                _ => merged.push(PolylineSegment { seg_start, seg_end, first_e_idx, last_e_idx, travel_distance }),
            }
        }
        merged
    }

    /// PelletPressureEqualizer.cpp:534-611 `LayerResult PelletPressureEqualizer::process_layer(LayerResult &&input)`. The last
    /// LayerResult must be LayerResult::make_nop_layer_result() because it always returns GCode for the previous layer.
    /// When process_layer is called for the first layer, then LayerResult::make_nop_layer_result() is returned.
    pub fn process_layer(&mut self, mut input: LayerResult) -> Result<LayerResult, String> {
        let is_first_layer = self.m_layer_results.is_empty();
        let next_layer_first_idx = self.m_gcode_lines.len();

        if !input.nop_layer_result {
            let gcode = std::mem::take(&mut input.gcode); // GCode is already processed, so it isn't needed to store it.
            self.process_layer_gcode(&gcode)?;
            self.m_layer_results.push_back(input);
        } else if let Some(last_e) = self.m_gcode_lines.iter().rposition(GCodeLine::extruding) {
            // End of print.
            // The pending lines are the last layer and no further call will re-process
            // them. Every other layer gets its final ramp-down for free when the NEXT
            // layer is processed (the pending buffer is re-scanned with the next
            // polyline's travel distance available); the very last polyline of the
            // print would otherwise stop at full flow, leaving the screw pressurized.
            self.m_gcode_lines[last_e].travel_after_polyline = f32::MAX;
            self.adjust_volumetric_rate(0, last_e, false, true);
        }

        if is_first_layer {
            // Buffer previous input result and output NOP.
            return Ok(LayerResult::make_nop_layer_result());
        }

        // Export previous layer.
        let mut prev_layer_result = self.m_layer_results.pop_front().expect("a layer is buffered");

        self.output_buffer.clear();
        let lines: Vec<GCodeLine> = self.m_gcode_lines.drain(..next_layer_first_idx).collect();
        for line in lines {
            self.output_gcode_line(line);
        }

        if !self.output_buffer.is_empty() {
            prev_layer_result.gcode = String::from_utf8_lossy(&self.output_buffer).into_owned();
        }
        Ok(prev_layer_result)
    }

    /// PelletPressureEqualizer.cpp:659-847. `None` for a line that is dropped.
    fn process_line(&mut self, line: &mut Cursor<'_>) -> Result<Option<GCodeLine>, String> {
        let raw = &line.text[line.pos..line.end];
        if line.text[line.pos..].starts_with(EXTRUSION_ROLE_TAG) {
            line.pos += EXTRUSION_ROLE_TAG.len();
            self.m_current_extrusion_role = line.strtol().0 as i32;
            return Ok(None);
        }

        // Relative E counts from the start of each line (not in GingerSlicer: the sum of a big print has no room for
        // the E of one line in a float).
        if self.m_use_relative_e_distances {
            self.m_current_pos[3] = 0.0;
        }

        if contains(raw, EXTRUDE_SET_SPEED_TAG) {
            self.opened_extrude_set_speed_block = true;
        } else if contains(raw, EXTRUDE_END_TAG) {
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
                // Activate an extruder head. Ignore invalid GCodes starting with T, and a command of the printer that is not a
                // filament.
                if let Some(new_extruder) = line.parse_int().and_then(|extruder| usize::try_from(extruder).ok()) {
                    if new_extruder < self.m_filament_crossections.len() {
                        self.m_current_extruder = new_extruder;
                    }
                }
            }
            // Ignore the rest of the M-codes.
            _ => {}
        }

        buf.extruder_id = self.m_current_extruder;
        buf.pos_end = self.m_current_pos;
        Ok(Some(buf))
    }

    /// PelletPressureEqualizer.cpp:718-795: G0, G1. A FFF 3D printer does not make a difference between the two.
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
            let rate = self.m_filament_crossections[self.m_current_extruder] * new_pos[4] * ((diff(3) * diff(3)) / len2).sqrt();
            buf.volumetric_extrusion_rate = rate;
            buf.volumetric_extrusion_rate_start = rate;
            buf.volumetric_extrusion_rate_end = rate;
        }
        self.m_current_pos = new_pos;
        Ok(())
    }

    /// PelletPressureEqualizer.cpp:886-1232
    fn output_gcode_line(&mut self, mut line: GCodeLine) {
        if !line.modified {
            // Unmodified extruding lines must go through push_line_to_output
            // to ensure correct feedrate (a prior modified/split line may have changed the
            // effective F in the GCode stream).
            // A tower or custom G-code states its own feedrates and stays as it is (not in GingerSlicer).
            if line.extruding() && line.adjustable_flow {
                self.push_line_to_output(&line, line.feedrate(), line.comment(), STEADY);
            } else {
                self.push_to_output(&line.raw, true);
            }
            return;
        }

        // The line was modified.

        // Special handling for non-extruding F-only lines (feedrate changes)
        if line.sets_feedrate_only() {
            // Re-emit as simple F command with new feedrate
            let mut formatter = GCodeFormatter::g1(self.m_high_precision);
            formatter.emit_f(line.feedrate() as f64);
            formatter.emit_string(";_ERS");
            self.push_to_output(formatter.string().as_bytes(), false);
            return;
        }

        // Find the comment.
        let mut comment = line.comment();

        // get the gcode line length
        let l = line.dist_xyz();
        let vol_rate = line.volumetric_extrusion_rate;
        let rate_start = line.volumetric_extrusion_rate_start;
        let rate_end = line.volumetric_extrusion_rate_end;

        // Trapezoidal/triangular profile: when EITHER rate_start or rate_end
        // is below the target vol_rate, this line needs internal segmentation.
        // Try trapezoidal (ramp-up -> steady@vol_rate -> ramp-down) first.
        // If both ramps don't fit, use triangular (ramp-up meets ramp-down at reduced peak).
        if (rate_start < vol_rate * 0.98 || rate_end < vol_rate * 0.98) && l > 2.0 * self.m_max_segment_length && self.push_ramps(&mut line, l, &mut comment) {
            return;
        }

        // number of segments this line can be broken down to
        let mut n_segments = (l / self.m_max_segment_length).ceil() as usize;

        // Orca:
        // Calculate the absolute difference in volumetric extrusion rate between the start and end point of the line.
        // Quantize it to 1mm3/min (0.016mm3/sec).
        let delta_volumetric_rate = (rate_end - rate_start).abs().round() as i32;

        // Determine ERS tag
        let ers_tag = if line.pellet_ramp && rate_start < rate_end {
            RAMPUP
        } else if line.pellet_ramp && rate_start > rate_end {
            RAMPDOWN
        } else {
            STEADY
        };

        // Emit the line with lowered extrusion rates.
        // Orca:
        // First, check if the change in volumetric extrusion rate is trivial (less than 10mm3/min -> 0.16mm3/sec (5mm/sec speed for a 0.25 mm nozzle).
        // Or if the line size is equal in length with the smallest segment.
        // If so, then emit the line as a single extrusion, i.e. dont split into segments.
        if n_segments == 1 || delta_volumetric_rate < 10 {
            let feedrate = line.feedrate() * line.volumetric_correction_avg();
            self.push_line_to_output(&line, feedrate, comment, ers_tag);
            return;
        }

        // The line needs to be split the line into segments and apply extrusion rate smoothing
        let accelerating = rate_start < rate_end;
        // Update the initial and final feed rate values.
        line.pos_start[4] = rate_start * line.pos_end[4] / vol_rate;
        line.pos_end[4] = rate_end * line.pos_end[4] / vol_rate;
        let feed_avg = 0.5f32 * (line.pos_start[4] + line.pos_end[4]);
        // Limiting volumetric extrusion rate slope for this segment.
        let max_volumetric_extrusion_rate_slope =
            if accelerating { line.max_volumetric_extrusion_rate_slope_positive } else { line.max_volumetric_extrusion_rate_slope_negative };
        // Total time for the segment, corrected for the possibly lowered volumetric feed rate,
        // if accelerating / decelerating over the complete segment.
        let t_total = line.dist_xyz() / feed_avg;
        // Time of the acceleration / deceleration part of the segment, if accelerating / decelerating
        // with the maximum volumetric extrusion rate slope.
        let t_acc = 0.5f32 * (rate_start + rate_end) / max_volumetric_extrusion_rate_slope;
        let mut l_acc = l;
        let mut l_steady = 0.0f32;
        if t_acc < t_total && !line.pellet_ramp {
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
        let pos_end2 = pos_end;
        if l_steady > 0.0 {
            // There will be a steady feed segment emitted.
            if accelerating {
                // Prepare the final steady feed rate segment.
                let t = l_acc / l;
                for i in 0..4 {
                    pos_end[i] = lerp(pos_start[i], pos_end[i], t);
                }
                line.pos_provided[..4].fill(true);
            } else {
                // Emit the steady feed rate segment.
                line.end_between(&pos_start, &pos_end, l_steady / l);
                self.push_line_to_output(&line, pos_start[4], comment.take(), STEADY);

                let new_pos_start_feedrate = pos_start[4];
                line.pos_start = line.pos_end;
                pos_start = line.pos_end;
                line.pos_start[4] = new_pos_start_feedrate;
                pos_start[4] = new_pos_start_feedrate;
            }
        }
        // Split the segment into pieces.
        for i in 1..n_segments {
            line.end_between(&pos_start, &pos_end, i as f32 / n_segments as f32);
            // Interpolate the feed rate at the center of the segment.
            let feedrate = pos_start[4] + (pos_end[4] - pos_start[4]) * (i as f32 - 0.5f32) / n_segments as f32;
            self.push_line_to_output(&line, feedrate, comment.take(), ers_tag);
            line.pos_start = line.pos_end;
        }
        if l_steady > 0.0 && accelerating {
            line.end_at(&pos_end2);
            self.push_line_to_output(&line, pos_end[4], comment, STEADY);
        } else {
            line.end_at(&pos_end);
            self.push_line_to_output(&line, pos_end[4], comment, ers_tag);
        }
    }

    /// PelletPressureEqualizer.cpp:934-1131: a line with a ramp up, a steady part and a ramp down, or with two ramps that meet.
    /// False for a line too short for any meaningful segmentation.
    fn push_ramps(&mut self, line: &mut GCodeLine, l: f32, comment: &mut Option<String>) -> bool {
        let max_segment_length = self.m_max_segment_length;
        let original_feedrate = line.feedrate(); // F from the original GCode
        let vol_rate = line.volumetric_extrusion_rate;
        let rate_start = line.volumetric_extrusion_rate_start;
        let rate_end = line.volumetric_extrusion_rate_end;
        let mut slope_pos = line.max_volumetric_extrusion_rate_slope_positive;
        let mut slope_neg = line.max_volumetric_extrusion_rate_slope_negative;
        if slope_pos <= 0.0 {
            slope_pos = self.m_max_volumetric_extrusion_rate_slope.positive;
        }
        if slope_neg <= 0.0 {
            slope_neg = self.m_max_volumetric_extrusion_rate_slope.negative;
        }
        let pos_orig_start = line.pos_start;
        let pos_orig_end = line.pos_end;
        let feedrate_at = |rate: f32| rate * original_feedrate / vol_rate;
        // Whether the original end point is not reached yet
        let is_short_of_end = |line: &GCodeLine| {
            let dx = pos_orig_end[0] - line.pos_start[0];
            let dy = pos_orig_end[1] - line.pos_start[1];
            dx.mul_add(dx, dy * dy) > 0.0001
        };
        // Ramp distances to reach vol_rate from each end.
        // Clamp to 0: when rate_start/rate_end >= vol_rate, no ramp is needed on that side
        // and the formula would produce a negative distance, corrupting position interpolation.
        let ramp_length = |rate: f32, slope: f32| (vol_rate.mul_add(vol_rate, -(rate * rate)) * original_feedrate / (2.0f32 * slope * vol_rate)).max(0.0);
        let l_rampup = ramp_length(rate_start, slope_pos);
        let l_rampdown = ramp_length(rate_end, slope_neg);

        if l_rampup + l_rampdown <= l {
            // === TRAPEZOIDAL PROFILE: ramp-up + steady + ramp-down ===
            let l_steady = l - l_rampup - l_rampdown;

            // --- RAMP-UP zone ---
            if l_rampup >= 0.5 * max_segment_length {
                let n_seg = (l_rampup / max_segment_length).ceil() as usize;
                let t_rampup_end = l_rampup / l; // parametric position where ramp-up ends
                let f_start = feedrate_at(rate_start);
                for i in 1..=n_seg {
                    let t_local = i as f32 / n_seg as f32; // 0..1 within ramp-up
                    line.end_between(&pos_orig_start, &pos_orig_end, t_local * t_rampup_end);
                    let t_mid = (i as f32 - 0.5f32) / n_seg as f32;
                    let f_interp = interpolate_ramp(f_start, original_feedrate, t_mid, self.m_pellet_ers_ramp_profile);
                    self.push_line_to_output(line, f_interp, comment.take(), RAMPUP);
                    line.pos_start = line.pos_end;
                }
            }

            // --- STEADY zone ---
            if l_steady >= 0.5 * max_segment_length {
                line.end_between(&pos_orig_start, &pos_orig_end, (l_rampup + l_steady) / l);
                self.push_line_to_output(line, original_feedrate, comment.take(), STEADY);
                line.pos_start = line.pos_end;
            }

            // --- RAMP-DOWN zone ---
            if l_rampdown >= 0.5 * max_segment_length {
                let n_seg = (l_rampdown / max_segment_length).ceil() as usize;
                let f_end = feedrate_at(rate_end);
                for i in 1..=n_seg {
                    let t_local = i as f32 / n_seg as f32;
                    let t_global_start = (l_rampup + l_steady) / l;
                    line.end_between(&pos_orig_start, &pos_orig_end, t_local.mul_add(l_rampdown / l, t_global_start));
                    let t_mid = (i as f32 - 0.5f32) / n_seg as f32;
                    let f_interp = interpolate_ramp(original_feedrate, f_end, t_mid, self.m_pellet_ers_ramp_profile);
                    self.push_line_to_output(line, f_interp, comment.take(), RAMPDOWN);
                    line.pos_start = line.pos_end;
                }
            } else if l_rampdown > 0.01 {
                // Remaining ramp-down too short to segment, emit as final piece
                line.end_at(&pos_orig_end);
                self.push_line_to_output(line, feedrate_at(rate_end), comment.clone(), RAMPDOWN);
                line.pos_start = line.pos_end;
            }
            // Catch-all: ensure the entire original line is covered.
            // If short steady/ramp-down zones were skipped due to minimum length
            // filtering, emit one final segment to reach the original endpoint.
            if is_short_of_end(line) {
                line.end_at(&pos_orig_end);
                self.push_line_to_output(line, original_feedrate, comment.take(), STEADY);
            }
            return true;
        }
        // === TRIANGULAR PROFILE: ramp-up meets ramp-down, no steady zone ===
        // Both ramps can't reach vol_rate within this line: find where they meet.
        let k_pos = 2.0f32 * slope_pos * vol_rate / original_feedrate;
        let k_neg = 2.0f32 * slope_neg * vol_rate / original_feedrate;
        let x_meet = (k_neg.mul_add(l, rate_end.mul_add(rate_end, -(rate_start * rate_start))) / (k_pos + k_neg)).clamp(0.0, l);
        let l_up = x_meet;
        let l_down = l - x_meet;
        let has_rampup = l_up >= 0.5 * max_segment_length;
        let has_rampdown = l_down >= 0.5 * max_segment_length;
        if !has_rampup && !has_rampdown {
            return false;
        }
        let peak = min(rate_start.mul_add(rate_start, k_pos * x_meet).sqrt(), vol_rate);
        let f_peak = feedrate_at(peak);
        // --- RAMP-UP zone (rate_start -> peak) ---
        if has_rampup {
            let n_seg = ((l_up / max_segment_length).ceil() as usize).max(1);
            let t_up_end = l_up / l;
            let f_start_up = feedrate_at(rate_start);
            for i in 1..=n_seg {
                let t_local = i as f32 / n_seg as f32;
                line.end_between(&pos_orig_start, &pos_orig_end, t_local * t_up_end);
                let t_mid = (i as f32 - 0.5f32) / n_seg as f32;
                let f_interp = interpolate_ramp(f_start_up, f_peak, t_mid, self.m_pellet_ers_ramp_profile);
                self.push_line_to_output(line, f_interp, comment.take(), RAMPUP);
                line.pos_start = line.pos_end;
            }
        }
        // --- RAMP-DOWN zone (peak -> rate_end) ---
        if has_rampdown {
            let n_seg = ((l_down / max_segment_length).ceil() as usize).max(1);
            let f_end_down = feedrate_at(rate_end);
            for i in 1..=n_seg {
                let t_local = i as f32 / n_seg as f32;
                line.end_between(&pos_orig_start, &pos_orig_end, t_local.mul_add(l_down, l_up) / l);
                let t_mid = (i as f32 - 0.5f32) / n_seg as f32;
                let f_interp = interpolate_ramp(f_peak, f_end_down, t_mid, self.m_pellet_ers_ramp_profile);
                self.push_line_to_output(line, f_interp, comment.take(), RAMPDOWN);
                line.pos_start = line.pos_end;
            }
        }
        // Catch-all: ensure the entire original line is covered.
        if is_short_of_end(line) {
            line.end_at(&pos_orig_end);
            self.push_line_to_output(line, feedrate_at(rate_end).max(original_feedrate * 0.1), comment.take(), STEADY);
        }
        true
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

    /// PelletPressureEqualizer.cpp:1234-1581: go back from the last line and lower the feedtrate to decrease the slope of the
    /// extrusion rate changes. Then go forward and adjust the feedrate to decrease the slope of the extrusion rate changes.
    /// `is_segment_start` and `is_segment_end` say where the flow starts from zero or goes to zero (travel moves).
    fn adjust_volumetric_rate(&mut self, first_line_idx: usize, last_line_idx: usize, is_segment_start: bool, is_segment_end: bool) {
        // The range may include non-extruding lines at edges.
        // Find the actual first/last extruding lines within the range.
        let lines = &self.m_gcode_lines;
        let Some(first_extruding_idx) = (first_line_idx..=last_line_idx).find(|&i| lines[i].extruding()) else { return };
        let Some(last_extruding_idx) = (first_line_idx..=last_line_idx).rev().find(|&i| lines[i].extruding()) else { return };

        // The boundaries are handled AFTER the backward/forward passes below,
        // so that the passes don't overwrite the boundary values.
        let mut line_idx = last_extruding_idx;
        let mut feedrate_per_extrusion_role = [f32::MAX; ROLE_COUNT];
        feedrate_per_extrusion_role[self.m_gcode_lines[line_idx].extrusion_role as usize] = self.m_gcode_lines[line_idx].volumetric_extrusion_rate_start;

        while line_idx != first_extruding_idx {
            let mut idx_prev = line_idx - 1;
            while !self.m_gcode_lines[idx_prev].extruding() && idx_prev != first_extruding_idx {
                idx_prev -= 1;
            }
            // Don't decelerate before ironing.
            if self.m_gcode_lines[line_idx].extrusion_role == ER_IRONING {
                line_idx = idx_prev;
                continue;
            }
            // Volumetric extrusion rate at the start of the succeeding segment.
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

        // Limit feedrate of F-only lines before segment start for proper ramp-up
        // Only when ramp-up was actually applied (travel_before >= threshold)
        if is_segment_start && self.m_gcode_lines[first_extruding_idx].travel_before_polyline >= self.m_pellet_ers_travel_threshold {
            let mut in_wipe = false;
            for line in &mut self.m_gcode_lines[first_line_idx..first_extruding_idx] {
                // Skip wipe blocks: wipe moves have their own independent feedrate
                if contains(&line.raw, "WIPE_START") {
                    in_wipe = true;
                }
                if contains(&line.raw, "WIPE_END") {
                    in_wipe = false;
                    continue;
                }
                if !in_wipe {
                    limit_feedrate_only(line);
                }
            }
        }

        while line_idx != last_extruding_idx {
            let mut idx_next = line_idx + 1;
            while !self.m_gcode_lines[idx_next].extruding() && idx_next != last_extruding_idx {
                idx_next += 1;
            }
            // Don't accelerate after ironing.
            if self.m_gcode_lines[line_idx].extrusion_role == ER_IRONING {
                line_idx = idx_next;
                continue;
            }
            // Volumetric extrusion rate at the end of the preceding segment.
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

        // Boundary handling: apply AFTER passes so values aren't overwritten.
        // The passes work on pairs of lines and may not correctly handle the first/last lines.
        if is_segment_start {
            self.ramp_up(first_extruding_idx, last_extruding_idx);
        }
        if is_segment_end {
            self.ramp_down(first_extruding_idx, last_extruding_idx);
        }

        // Also limit feedrate of non-extruding F-only lines immediately after segment (ramp-down)
        // Only when ramp-down was actually applied (travel_after >= threshold)
        if is_segment_end && self.m_gcode_lines[last_extruding_idx].travel_after_polyline >= self.m_pellet_ers_travel_threshold {
            for line in &mut self.m_gcode_lines[last_extruding_idx + 1..=last_line_idx] {
                // Stop before wipe block: wipe has its own independent feedrate
                if contains(&line.raw, "WIPE_START") {
                    break;
                }
                limit_feedrate_only(line);
            }
        }
    }

    /// PelletPressureEqualizer.cpp:1440-1493
    fn ramp_up(&mut self, first_extruding_idx: usize, last_extruding_idx: usize) {
        let first_line = &self.m_gcode_lines[first_extruding_idx];
        // Skip ramp-up for short travels - treated as continuous extrusion
        if first_line.travel_before_polyline < self.m_pellet_ers_travel_threshold || !first_line.adjustable_flow {
            return;
        }
        // Find the positive slope for the first line's extrusion role
        let ramp_slope = self.slope_of(first_line.extrusion_role).positive;
        if ramp_slope <= 0.0 {
            return;
        }
        let ramp_target = first_line.volumetric_extrusion_rate;
        // Walk forward through extruding lines, distributing the ramp-up
        // across as many GCodeLines as needed until the target rate is reached.
        let mut rate_prec = self.m_pellet_ers_min_rate;
        for line in &mut self.m_gcode_lines[first_extruding_idx..=last_extruding_idx] {
            if !line.extruding() || !line.adjustable_flow {
                continue;
            }
            // Ramp completed: stop
            if rate_prec >= ramp_target {
                break;
            }
            let (dist, feedrate) = (line.dist_xyz(), line.feedrate());
            if feedrate <= 0.0 || dist <= 0.0 {
                continue;
            }
            // Use std::min to preserve stricter limits already set by the
            // backward/forward passes (mirrors the ramp-down handling below).
            line.volumetric_extrusion_rate_start = min(rate_prec, line.volumetric_extrusion_rate_start);
            // rate_end = sqrt(rate_start^2 + 2 * slope * vol * dist / F)
            let rate_end = min(rate_after(rate_prec, ramp_slope, line.volumetric_extrusion_rate, dist, feedrate), ramp_target);
            line.volumetric_extrusion_rate_end = min(rate_end, line.volumetric_extrusion_rate_end);
            line.max_volumetric_extrusion_rate_slope_positive = ramp_slope;
            line.modified = true;
            line.pellet_ramp = true;
            rate_prec = rate_end;
        }
    }

    /// PelletPressureEqualizer.cpp:1494-1555
    fn ramp_down(&mut self, first_extruding_idx: usize, last_extruding_idx: usize) {
        let last_line = &self.m_gcode_lines[last_extruding_idx];
        // Skip ramp-down for short travels - treated as continuous extrusion
        if last_line.travel_after_polyline < self.m_pellet_ers_travel_threshold || !last_line.adjustable_flow {
            return;
        }
        // Find the negative slope for the last line's extrusion role.
        let ramp_slope = self.slope_of(last_line.extrusion_role).negative;
        if ramp_slope <= 0.0 {
            return;
        }
        let ramp_target = last_line.volumetric_extrusion_rate;
        // Walk backward through extruding lines, distributing the ramp-down
        // across as many GCodeLines as needed until the target rate is reached.
        let mut rate_succ = self.m_pellet_ers_min_rate;
        for line in self.m_gcode_lines[first_extruding_idx..=last_extruding_idx].iter_mut().rev() {
            if !line.extruding() || !line.adjustable_flow {
                continue;
            }
            // Ramp completed: stop
            if rate_succ >= ramp_target {
                break;
            }
            let (dist, feedrate) = (line.dist_xyz(), line.feedrate());
            if feedrate <= 0.0 || dist <= 0.0 {
                continue;
            }
            // Use std::min to preserve ramp-up values already set
            line.volumetric_extrusion_rate_end = min(rate_succ, line.volumetric_extrusion_rate_end);
            // rate_start = sqrt(rate_end^2 + 2 * slope * vol * dist / F)
            let rate_start = min(rate_after(rate_succ, ramp_slope, line.volumetric_extrusion_rate, dist, feedrate), ramp_target);
            line.volumetric_extrusion_rate_start = min(rate_start, line.volumetric_extrusion_rate_start);
            line.max_volumetric_extrusion_rate_slope_negative = ramp_slope;
            line.modified = true;
            line.pellet_ramp = true;
            rate_succ = rate_start;
        }
    }

    /// The slopes of a role; none for `erNone`.
    fn slope_of(&self, role: i32) -> ExtrusionRateSlope {
        usize::try_from(role).ok().filter(|&role| role > 0).and_then(|role| self.m_max_volumetric_extrusion_rate_slopes.get(role).copied()).unwrap_or_default()
    }

    /// Push the text to the end of the output_buffer.
    fn push_to_output(&mut self, text: &[u8], add_eol: bool) {
        self.output_buffer.extend_from_slice(text);
        if add_eol {
            self.output_buffer.push(b'\n');
        }
    }

    /// PelletPressureEqualizer.cpp:1650-1755: push a G-code line to the output.
    ///
    /// The C++ asks before whether the last line only sets a speed, to take it back. That test reads the line with its end of
    /// line and the closing zero, so it never finds the tag at the end, and no line is taken back.
    fn push_line_to_output(&mut self, line: &GCodeLine, new_feedrate: f32, comment: Option<String>, ers_tag: &str) {
        // Quantize speed changes to reduce gcode volume for trivial speed changes, to 0.1 mm/s.
        // Not in GingerSlicer: always down, so the flow is never above what was asked for, and below 1 mm/s, which
        // GingerSlicer never goes under and a thick bead needs at the slow end of a ramp, in steps of 0.01 mm/s.
        let step = if new_feedrate < 60.0 { 0.6f32 } else { 6.0 };
        let new_feedrate = (step * (new_feedrate / step + 0.001f32).floor()).max(0.6);
        self.push_to_output(EXTRUDE_END_TAG.as_bytes(), true);

        // As in the engine's own PressureEqualizer: support is always written with standard precision.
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
        let e = if self.m_use_relative_e_distances {
            (line.pos_end[3] - line.pos_start[3]) * self.flow_scale(line, new_feedrate, ers_tag)
        } else {
            line.pos_end[3]
        };
        extrusion_formatter.emit_e(e as f64);

        if let Some(comment) = comment {
            extrusion_formatter.emit_string(&comment);
        }
        extrusion_formatter.emit_string(ers_tag);
        self.push_to_output(extrusion_formatter.string().as_bytes(), false);
    }

    /// PelletPressureEqualizer.cpp:1689-1735: ramp flow compensation (relative E only). The feedrate ramp keeps the
    /// nominal E per mm, so the bead is under-extruded during ramp-up (material charges
    /// the melt reservoir) and over-extruded during ramp-down (the reservoir discharges).
    /// Primary compensation: first-order reservoir model, E_scale = 1 ± τ·(dQ/dt)/Q,
    /// computed per segment so it adapts to the slope and to the position along the ramp
    /// (stronger near the minimum rate). The rampup/rampdown flow percentages act as an
    /// empirical trim on top for what the linear model does not capture.
    fn flow_scale(&self, line: &GCodeLine, new_feedrate: f32, ers_tag: &str) -> f32 {
        let is_rampup = ers_tag == RAMPUP;
        if !is_rampup && ers_tag != RAMPDOWN {
            return 1.0;
        }
        let mut flow_scale = 1.0f32;
        if self.m_pellet_ers_pressure_tau > 0.0 {
            let de = line.pos_end[3] - line.pos_start[3]; // filament mm (relative)
            let dist = line.dist_xyz();
            if de > 0.0 && dist > 1e-6 && new_feedrate > 0.0 {
                // Volumetric flow of this segment (mm³/s).
                let q = de * self.m_filament_crossections[line.extruder_id] / dist * (new_feedrate / 60.0);
                // Effective slope driving this ramp (mm³/min² → mm³/s²).
                let side = |slope: ExtrusionRateSlope| if is_rampup { slope.positive } else { slope.negative };
                let mut slope = side(ExtrusionRateSlope {
                    positive: line.max_volumetric_extrusion_rate_slope_positive,
                    negative: line.max_volumetric_extrusion_rate_slope_negative,
                });
                if slope <= 0.0 {
                    slope = side(self.m_max_volumetric_extrusion_rate_slope);
                }
                slope /= 3600.0;
                if q > 1e-3 && slope > 0.0 {
                    let sign = if is_rampup { 1.0f32 } else { -1.0 };
                    flow_scale = 1.0 + sign * self.m_pellet_ers_pressure_tau * slope / q;
                }
            }
        }
        // Empirical trim on top of the model (default 100% = no trim).
        flow_scale *= if is_rampup { self.m_pellet_ers_rampup_flow } else { self.m_pellet_ers_rampdown_flow };
        // Safety clamp: near the minimum rate the model can demand extreme factors.
        flow_scale.clamp(0.05, 4.0)
    }
}

/// Start from and end with low speed (1mm/s = 60mm/min) on a line that only sets the speed.
fn limit_feedrate_only(line: &mut GCodeLine) {
    const MAX_FEEDRATE: f32 = 60.0;
    if line.sets_feedrate_only() && line.feedrate() > MAX_FEEDRATE {
        line.pos_end[4] = MAX_FEEDRATE;
        line.modified = true;
    }
}
