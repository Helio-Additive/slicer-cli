//! OrcaSlicer's `GCode/CoolingBuffer.cpp`: a standalone G-code filter, to control cooling of the print.
//!
//! The G-code is processed per layer. Once a layer is collected, fan start / stop commands are edited and the print is
//! modified to stretch over a minimum layer time.
//!
//! FIDELITY-NOTE: partial. The markers of a belt printer's first-layer band (CoolingBuffer.cpp:95-97, 558-561, 974-980,
//! 1073-1080) are left out; a belt printer is refused before the export.

use libslic3r_snapmaker::c_str::{atof, atoi};
use libslic3r_snapmaker::config_access::ConfigAccess;
use super::pellet_g_code::is_pellet_printer;
use crate::g_code_writer::{gcode_flavor, GCodeWriter};
use libslic3r::circle::ArcSegment;
use libslic3r::clipper::libcxx_sort;
use libslic3r::geometry::Vec3d;
use libslic3r::libslic3r::EPSILON;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::triangle_mesh::Vec3f;

/// CoolingBuffer.cpp:48-74 `enum CoolingLine::Type`
mod cooling_line {
    pub const TYPE_SET_TOOL: u32 = 1 << 0;
    pub const TYPE_EXTRUDE_END: u32 = 1 << 1;
    pub const TYPE_OVERHANG_FAN_START: u32 = 1 << 2;
    pub const TYPE_OVERHANG_FAN_END: u32 = 1 << 3;
    pub const TYPE_G0: u32 = 1 << 4;
    pub const TYPE_G1: u32 = 1 << 5;
    pub const TYPE_ADJUSTABLE: u32 = 1 << 6;
    pub const TYPE_EXTERNAL_PERIMETER: u32 = 1 << 7;
    /// The line sets a feedrate.
    pub const TYPE_HAS_F: u32 = 1 << 8;
    pub const TYPE_WIPE: u32 = 1 << 9;
    pub const TYPE_G4: u32 = 1 << 10;
    pub const TYPE_G92: u32 = 1 << 11;
    pub const TYPE_G2: u32 = 1 << 12;
    pub const TYPE_G3: u32 = 1 << 13;
    pub const TYPE_FORCE_RESUME_FAN: u32 = 1 << 14;
    pub const TYPE_SUPPORT_INTERFACE_FAN_START: u32 = 1 << 15;
    pub const TYPE_SUPPORT_INTERFACE_FAN_END: u32 = 1 << 16;
    /// ORCA: Add support for separate internal bridge fan speed control
    pub const TYPE_INTERNAL_BRIDGE_FAN_START: u32 = 1 << 17;
    pub const TYPE_INTERNAL_BRIDGE_FAN_END: u32 = 1 << 18;
    /// ORCA: Add support for ironing fan speed control
    pub const TYPE_IRONING_FAN_START: u32 = 1 << 19;
    pub const TYPE_IRONING_FAN_END: u32 = 1 << 20;
    /// Belt printers: extrusions within the first-layer band above the belt.
    pub const TYPE_BELT_BAND_START: u32 = 1 << 21;
    pub const TYPE_BELT_BAND_END: u32 = 1 << 22;
}
use cooling_line::*;

/// CoolingBuffer.cpp:46-105 `struct CoolingLine`
#[derive(Clone, Copy)]
struct CoolingLine {
    ty: u32,
    /// Start of this line at the G-code snippet.
    line_start: usize,
    /// End of this line at the G-code snippet.
    line_end: usize,
    /// XY Euclidian length of this segment.
    length: f32,
    /// Current feedrate, possibly adjusted.
    feedrate: f32,
    /// Current duration of this segment.
    time: f32,
    /// Maximum duration of this segment.
    time_max: f32,
    /// If marked with the "slowdown" flag, the line has been slowed down.
    slowdown: bool,
}

impl CoolingLine {
    fn new(line_start: usize, line_end: usize) -> Self {
        CoolingLine { ty: 0, line_start, line_end, length: 0.0, feedrate: 0.0, time: 0.0, time_max: 0.0, slowdown: false }
    }

    fn adjustable_with(&self, slowdown_external_perimeters: bool) -> bool {
        self.adjustable() && (self.ty & TYPE_EXTERNAL_PERIMETER == 0 || slowdown_external_perimeters)
    }

    fn adjustable(&self) -> bool {
        self.ty & TYPE_ADJUSTABLE != 0 && self.time < self.time_max
    }
}

/// CoolingBuffer.cpp:108-255 `struct PerExtruderAdjustments`: the required per extruder time stretches.
#[derive(Default)]
struct PerExtruderAdjustments {
    /// Is the cooling slow down logic enabled for this extruder's material?
    cooling_slow_down_enabled: bool,
    /// Slow down the print down to slow_down_min_speed if the total layer time is below slow_down_layer_time.
    slow_down_layer_time: f32,
    /// Minimum print speed allowed for this extruder.
    slow_down_min_speed: f32,
    dont_slow_down_outer_wall: bool,
    // Pellet printers: the layer time from the thickest bead of the layer (0002-cooling-by-bead-size.patch).
    pellet_printer: bool,
    volume_based_cooling: bool,
    cooling_time_per_cross_section: f32,
    max_layer_height: f32,
    /// Parsed lines.
    lines: Vec<CoolingLine>,
    /// Number of adjustable lines, at the start of lines, set by sort_lines_by_decreasing_feedrate().
    n_lines_adjustable: usize,
    /// Non-adjustable time of the lines behind them, set by sort_lines_by_decreasing_feedrate().
    time_non_adjustable: f32,
    /// Current total time for this extruder.
    time_total: f32,
    /// Maximum time for this extruder, when the maximum slow down is applied.
    time_maximum: f32,
    // Temporaries for processing the slow down. Both thresholds go from 0 to n_lines_adjustable.
    idx_line_begin: usize,
    idx_line_end: usize,
}

impl PerExtruderAdjustments {
    /// Calculate the total elapsed time per this extruder, adjusted for the slowdown.
    fn elapsed_time_total(&self) -> f32 {
        self.lines.iter().fold(0.0, |total, line| total + line.time)
    }

    /// Calculate the total elapsed time when slowing down
    /// to the minimum extrusion feed rate defined for the current material.
    fn maximum_time_after_slowdown(&self, slowdown_external_perimeters: bool) -> f32 {
        let mut time_total = 0.0_f32;
        for line in &self.lines {
            if line.adjustable_with(slowdown_external_perimeters) {
                if line.time_max == f32::MAX {
                    return f32::MAX;
                }
                time_total += line.time_max;
            } else {
                time_total += line.time;
            }
        }
        time_total
    }

    /// Calculate the adjustable part of the total time.
    fn adjustable_time(&self, slowdown_external_perimeters: bool) -> f32 {
        self.lines.iter().filter(|line| line.adjustable_with(slowdown_external_perimeters)).fold(0.0, |total, line| total + line.time)
    }

    /// Slow down the adjustable extrusions to the minimum feedrate allowed for the current extruder material.
    fn slowdown_to_minimum_feedrate(&mut self, slowdown_external_perimeters: bool) {
        let mut time_total = 0.0_f32;
        for line in &mut self.lines {
            if line.adjustable_with(slowdown_external_perimeters) {
                line.slowdown = true;
                line.time = line.time_max;
                if line.time > 0.0 {
                    line.feedrate = line.length / line.time;
                }
            }
            time_total += line.time;
        }
        self.time_total = time_total;
    }

    /// Slow down each adjustable G-code line proportionally by a factor.
    fn slow_down_proportional(&mut self, factor: f32, slowdown_external_perimeters: bool) {
        let mut time_total = 0.0_f32;
        for line in &mut self.lines {
            if line.adjustable_with(slowdown_external_perimeters) {
                line.slowdown = true;
                line.time = line.time_max.min(line.time * factor);
                if line.time > 0.0 {
                    line.feedrate = line.length / line.time;
                }
            }
            time_total += line.time;
        }
        self.time_total = time_total;
    }

    /// Sort the lines, adjustable first, higher feedrate first.
    fn sort_lines_by_decreasing_feedrate(&mut self) {
        libcxx_sort(&mut self.lines, |l1: &CoolingLine, l2: &CoolingLine| {
            let adj1 = l1.adjustable();
            if adj1 == l2.adjustable() {
                l1.feedrate > l2.feedrate
            } else {
                adj1
            }
        });
        self.n_lines_adjustable = self.lines.iter().take_while(|line| line.adjustable()).count();
        self.time_non_adjustable = self.lines[self.n_lines_adjustable..].iter().fold(0.0, |total, line| total + line.time);
    }

    /// Calculate the maximum time stretch when slowing down to min_feedrate.
    /// Slowdown to min_feedrate shall be allowed for this extruder's material.
    fn time_stretch_when_slowing_down_to_feedrate(&self, min_feedrate: f32) -> f32 {
        let mut time_stretch = 0.0_f32;
        for line in &self.lines[..self.n_lines_adjustable] {
            if line.feedrate > min_feedrate {
                time_stretch = line.time.mul_add(line.feedrate / min_feedrate - 1.0, time_stretch);
            }
        }
        time_stretch
    }

    /// Slow down all adjustable lines down to min_feedrate.
    /// Slowdown to min_feedrate shall be allowed for this extruder's material.
    fn slow_down_to_feedrate(&mut self, min_feedrate: f32) {
        // Pellet printers: count the lines that cannot be slowed down too.
        let mut time_total = if self.pellet_printer { self.time_non_adjustable } else { 0.0_f32 };
        for line in &mut self.lines[..self.n_lines_adjustable] {
            if line.feedrate > min_feedrate {
                line.time *= (line.feedrate / min_feedrate).max(1.0);
                line.feedrate = min_feedrate;
                line.slowdown = true;
            }
            time_total += line.time;
        }
        self.time_total = time_total;
    }
}

/// CoolingBuffer.cpp:259-312: a new feedrate when slowing down by time_stretch for segments faster than min_feedrate.
fn new_feedrate_to_reach_time_stretch(adjustments: &[PerExtruderAdjustments], range: &[usize], mut min_feedrate: f32, time_stretch: f32, max_iter: usize) -> f32 {
    let lines = || range.iter().flat_map(|&idx| &adjustments[idx].lines[..adjustments[idx].n_lines_adjustable]);
    let mut new_feedrate = min_feedrate;
    for _ in 0..max_iter {
        let mut nomin = 0.0_f64;
        let mut denom = f64::from(time_stretch);
        for line in lines().filter(|line| line.feedrate > min_feedrate) {
            nomin += f64::from(line.time) * f64::from(line.feedrate);
            denom += f64::from(line.time);
        }
        if denom < 0.0 {
            return min_feedrate;
        }
        new_feedrate = (nomin / denom) as f32;
        if f64::from(new_feedrate) < f64::from(min_feedrate) + EPSILON {
            break;
        }
        // Some of the line segments taken into account in the calculation of nomin / denom are now slower than new_feedrate,
        // which makes the new_feedrate lower than it should be.
        // Re-run the calculation with a new min_feedrate limit, so that the segments with current feedrate lower than new_feedrate
        // are not taken into account.
        if !lines().any(|line| line.feedrate > min_feedrate && line.feedrate < new_feedrate) {
            break;
        }
        min_feedrate = new_feedrate;
    }
    new_feedrate
}

/// CoolingBuffer.cpp:558-634: slow down an extruder range to slow_down_layer_time.
fn extruder_range_slow_down_non_proportional(adjustments: &mut [PerExtruderAdjustments], range: &[usize], mut time_stretch: f32) {
    // Slow down. Try to equalize the feedrates.
    let mut by_min_print_speed = range.to_vec();
    // Find the next highest adjustable feedrate among the extruders.
    let mut feedrate = 0.0_f32;
    for &idx in &by_min_print_speed {
        let adj = &mut adjustments[idx];
        adj.idx_line_begin = 0;
        adj.idx_line_end = 0;
        if adj.idx_line_begin < adj.n_lines_adjustable && adj.lines[adj.idx_line_begin].feedrate > feedrate {
            feedrate = adj.lines[adj.idx_line_begin].feedrate;
        }
    }
    // Sort by slow_down_min_speed, maximum speed first.
    libcxx_sort(&mut by_min_print_speed, |&p1: &usize, &p2: &usize| adjustments[p1].slow_down_min_speed > adjustments[p2].slow_down_min_speed);
    // Slow down, fast moves first.
    loop {
        // For each extruder, find the span of lines with a feedrate close to feedrate.
        for &idx in &by_min_print_speed {
            let adj = &mut adjustments[idx];
            adj.idx_line_end = adj.idx_line_begin;
            while adj.idx_line_end < adj.n_lines_adjustable && f64::from(adj.lines[adj.idx_line_end].feedrate) > f64::from(feedrate) - EPSILON {
                adj.idx_line_end += 1;
            }
        }
        // Find the next highest adjustable feedrate among the extruders.
        let mut feedrate_next = 0.0_f32;
        for &idx in &by_min_print_speed {
            let adj = &adjustments[idx];
            if adj.idx_line_end < adj.n_lines_adjustable && adj.lines[adj.idx_line_end].feedrate > feedrate_next {
                feedrate_next = adj.lines[adj.idx_line_end].feedrate;
            }
        }
        // Slow down, limited by max(feedrate_next, slow_down_min_speed).
        let mut adj = 0;
        while adj < by_min_print_speed.len() {
            let rest = &by_min_print_speed[adj..];
            let slow_down_min_speed = adjustments[rest[0]].slow_down_min_speed;
            // Slow down at most by time_stretch.
            if slow_down_min_speed == 0.0 {
                // All the adjustable speeds are now lowered to the same speed,
                // and the minimum speed is set to zero.
                let time_adjustable = rest.iter().fold(0.0_f32, |time, &idx| time + adjustments[idx].adjustable_time(true));
                let rate = (time_adjustable + time_stretch) / time_adjustable;
                for &idx in rest {
                    adjustments[idx].slow_down_proportional(rate, true);
                }
                return;
            }
            let mut feedrate_limit = feedrate_next.max(slow_down_min_speed);
            let time_stretch_max = rest.iter().fold(0.0_f32, |time, &idx| time + adjustments[idx].time_stretch_when_slowing_down_to_feedrate(feedrate_limit));
            let done = time_stretch_max >= time_stretch;
            if done {
                feedrate_limit = new_feedrate_to_reach_time_stretch(adjustments, rest, feedrate_limit, time_stretch, 20);
            } else {
                time_stretch -= time_stretch_max;
            }
            for &idx in rest {
                adjustments[idx].slow_down_to_feedrate(feedrate_limit);
            }
            if done {
                return;
            }
            // Skip the other extruders with nearly the same slow_down_min_speed, as they have been processed already.
            adj += 1;
            while adj < by_min_print_speed.len()
                && f64::from(adjustments[by_min_print_speed[adj]].slow_down_min_speed) > f64::from(slow_down_min_speed) - EPSILON
            {
                adj += 1;
            }
        }
        if feedrate_next == 0.0 {
            // There are no other extrusions available for slow down.
            break;
        }
        for &idx in &by_min_print_speed {
            adjustments[idx].idx_line_begin = adjustments[idx].idx_line_end;
        }
        feedrate = feedrate_next;
    }
}

/// `std::from_chars` of an `unsigned int` that starts as zero: nothing for `std::errc::invalid_argument`.
fn from_chars(text: &str) -> Option<u32> {
    let len = text.bytes().take_while(u8::is_ascii_digit).count();
    (len > 0).then(|| text[..len].parse().unwrap_or(0))
}

/// What `change_extruder_set_fan` of CoolingBuffer.cpp:728-815 sets for the current extruder.
#[derive(Default)]
struct FanControl {
    overhang_fan_control: bool,
    overhang_fan_speed: i32,
    /// ORCA: Add support for separate internal bridge fan speed control
    internal_bridge_fan_control: bool,
    internal_bridge_fan_speed: i32,
    supp_interface_fan_control: bool,
    supp_interface_fan_speed: i32,
    /// ORCA: Add support for ironing fan speed control
    ironing_fan_control: bool,
    ironing_fan_speed: i32,
}

/// CoolingBuffer.hpp:23-61 `class CoolingBuffer`
pub struct CoolingBuffer {
    /// G-code snippet cached for the support layers preceding an object layer.
    m_gcode: String,
    /// X,Y,Z,E,F,I,J
    m_current_pos: [f32; 7],
    /// Current known fan speed or -1 if not known yet.
    m_fan_speed: i32,
    m_additional_fan_speed: i32,
    /// Cached from GCodeWriter.
    /// Printing extruder IDs, zero based.
    m_extruder_ids: Vec<u32>,
    /// Highest of m_extruder_ids plus 1.
    m_num_extruders: u32,
    m_toolchange_prefix: String,
    m_current_extruder: u32,
    /// The physical extruder of the current filament.
    m_current_nozzle: usize,
    /// BBS: current fan speed
    m_current_fan_speed: i32,
    /// Belt printers: the extrusion being processed lies in the first-layer band above the belt (between a
    /// ";_BELT_BAND_START" and a ";_BELT_BAND_END"). Kept across layers.
    m_belt_band_active: bool,
}

/// ORCA: per-printer minimum non-zero fan PWM, applied at every part-cooling fan emission (0 disables the clamp).
fn part_cooling_fan_min_pwm(config: &DynamicPrintConfig) -> u32 {
    config.int("part_cooling_fan_min_pwm").max(0) as u32
}

impl CoolingBuffer {
    /// CoolingBuffer.cpp:21-44
    pub fn new(writer: &GCodeWriter, config: &DynamicPrintConfig) -> Self {
        let m_extruder_ids = writer.extruder_ids();
        let mut this = CoolingBuffer {
            m_gcode: String::new(),
            m_current_pos: [0.0; 7],
            m_fan_speed: -1,
            m_additional_fan_speed: -1,
            m_num_extruders: m_extruder_ids.iter().map(|id| id + 1).max().unwrap_or(0),
            m_extruder_ids,
            m_toolchange_prefix: writer.toolchange_prefix(),
            m_current_extruder: 0,
            m_current_nozzle: 0,
            m_current_fan_speed: -1,
            m_belt_band_active: false,
        };
        this.reset(writer.get_position(), config);
        this
    }

    /// CoolingBuffer.cpp:33-44
    pub fn reset(&mut self, position: Vec3d, config: &DynamicPrintConfig) {
        // BBS: add I and J axis to store center of arc
        let travel_speed = config.float_at("travel_speed", self.m_current_nozzle) as f32;
        self.m_current_pos = [position.x as f32, position.y as f32, position.z as f32, 0.0, travel_speed, 0.0, 0.0];
        self.m_fan_speed = -1;
        self.m_additional_fan_speed = -1;
        self.m_current_fan_speed = -1;
        self.m_belt_band_active = false;
    }

    pub fn set_current_extruder(&mut self, extruder_id: u32, nozzle_id: usize) {
        self.m_current_extruder = extruder_id;
        self.m_current_nozzle = nozzle_id;
    }

    /// CoolingBuffer.cpp:314-332
    ///
    /// `config_index` is `m_gcodegen.get_filament_config_index(filament, layer)`.
    pub fn process_layer(&mut self, gcode: String, layer_id: usize, flush: bool, config: &DynamicPrintConfig, config_index: &dyn Fn(u32, usize) -> usize) -> String {
        // Cache the input G-code.
        if self.m_gcode.is_empty() {
            self.m_gcode = gcode;
        } else {
            self.m_gcode += &gcode;
        }

        if !flush {
            return String::new();
        }
        // This is either an object layer or the very last print layer. Calculate cool down over the collected support layers
        // and one object layer.
        let gcode = std::mem::take(&mut self.m_gcode);
        let mut per_extruder_adjustments = self.parse_layer_gcode(&gcode, config);
        let layer_time_stretched = calculate_layer_slowdown(&mut per_extruder_adjustments);
        self.apply_layer_cooldown(&gcode, layer_id, layer_time_stretched, &per_extruder_adjustments, config, config_index)
    }

    /// CoolingBuffer.cpp:334-556. Parse the layer G-code for the moves, which could be adjusted.
    /// Return the list of parsed lines, bucketed by an extruder.
    fn parse_layer_gcode(&mut self, gcode: &str, config: &DynamicPrintConfig) -> Vec<PerExtruderAdjustments> {
        let use_relative_e_distances = config.boolean("use_relative_e_distances");
        let pellet_printer = is_pellet_printer(config);
        let mut bead_height = 0.0_f32;
        let mut per_extruder_adjustments: Vec<PerExtruderAdjustments> = Vec::with_capacity(self.m_extruder_ids.len());
        let mut map_extruder_to_per_extruder_adjustment = vec![0_usize; self.m_num_extruders as usize];
        for (i, &extruder_id) in self.m_extruder_ids.iter().enumerate() {
            let id = extruder_id as usize;
            per_extruder_adjustments.push(PerExtruderAdjustments {
                cooling_slow_down_enabled: config.bool_at("slow_down_for_layer_cooling", id),
                slow_down_layer_time: config.float_at("slow_down_layer_time", id) as f32,
                slow_down_min_speed: config.float_at("slow_down_min_speed", id) as f32,
                // ORCA: To enable dont slow down external perimeters feature per filament (extruder)
                dont_slow_down_outer_wall: config.bool_at("dont_slow_down_outer_wall", id),
                pellet_printer,
                volume_based_cooling: pellet_printer && config.bool_at("volume_based_cooling", id),
                cooling_time_per_cross_section: if pellet_printer { config.float_at("cooling_time_per_cross_section", id) as f32 } else { 0.0 },
                ..Default::default()
            });
            map_extruder_to_per_extruder_adjustment[id] = i;
        }

        let current_pos = &mut self.m_current_pos;
        let mut current_extruder = self.m_current_extruder;
        let mut adjustment = &mut per_extruder_adjustments[map_extruder_to_per_extruder_adjustment[current_extruder as usize]];
        let mut line_start = 0;
        // Index of an existing CoolingLine of the current adjustment, which holds the feedrate setting command
        // for a sequence of extrusion moves.
        let mut active_speed_modifier: Option<usize> = None;

        // Orca: Whether we had our first extrusion in this layer.
        // Time of any other movements before the first extrusion will be excluded from the layer time.
        let mut layer_had_extrusion = false;

        for full_line in gcode.split_inclusive('\n') {
            // CoolingLine will contain the trailing '\n', sline will not.
            let line_end = line_start + full_line.len();
            let sline = full_line.strip_suffix('\n').unwrap_or(full_line);
            let mut line = CoolingLine::new(line_start, line_end);
            line_start = line_end;
            // Every change of height is stated, and counts for the filament that extrudes next: one that goes on at the
            // height of the one before it states none.
            if pellet_printer {
                if let Some(height) = sline.strip_prefix(";HEIGHT:") {
                    bead_height = atof(height) as f32;
                } else if ["G1 ", "G2 ", "G3 "].iter().any(|command| sline.starts_with(command)) && sline.contains(" X") && sline.contains(" E") && !sline.contains(" E-") {
                    adjustment.max_layer_height = adjustment.max_layer_height.max(bead_height);
                }
            }
            line.ty = if sline.starts_with("G0 ") {
                TYPE_G0
            } else if sline.starts_with("G1 ") {
                TYPE_G1
            } else if sline.starts_with("G92 ") {
                TYPE_G92
            } else if sline.starts_with("G2 ") {
                TYPE_G2
            } else if sline.starts_with("G3 ") {
                TYPE_G3
            } else {
                0
            };
            if line.ty != 0 {
                // G0, G1 or G92
                // Parse the G-code line.
                // Pellet printers: with relative E a line without E must not take over the E of the line before it.
                if pellet_printer && line.ty & TYPE_G92 == 0 && use_relative_e_distances {
                    current_pos[3] = 0.0;
                }
                let mut new_pos = *current_pos;
                let bytes = sline.as_bytes();
                let mut c = 3;
                loop {
                    // Skip whitespaces.
                    while matches!(bytes.get(c), Some(b' ' | b'\t')) {
                        c += 1;
                    }
                    let Some(&word) = bytes.get(c).filter(|&&byte| byte != b';') else { break };
                    // Parse the axis.
                    let axis = match word {
                        b'X'..=b'Z' => Some(usize::from(word - b'X')),
                        b'E' => Some(3),
                        b'F' => Some(4),
                        b'I' => Some(5),
                        b'J' => Some(6),
                        _ => None,
                    };
                    let word_len = bytes[c..].iter().position(|byte| matches!(byte, b' ' | b'\t')).unwrap_or(bytes.len() - c);
                    if let Some(axis) = axis {
                        new_pos[axis] = atof(&sline[c + 1..c + word_len]) as f32;
                        if axis == 4 {
                            // Convert mm/min to mm/sec.
                            new_pos[4] /= 60.0;
                            if line.ty & TYPE_G92 == 0 {
                                // This is G0 or G1 line and it sets the feedrate. This mark is used for reducing the duplicate F calls.
                                line.ty |= TYPE_HAS_F;
                            }
                        } else if axis == 5 || axis == 6 {
                            // BBS: get position of arc center
                            new_pos[axis] += current_pos[axis - 5];
                        }
                    }
                    // Skip this word.
                    c += word_len;
                }
                let external_perimeter = sline.contains(";_EXTERNAL_PERIMETER");
                let wipe = sline.contains(";_WIPE");
                let set_speed = sline.contains(";_EXTRUDE_SET_SPEED");
                if external_perimeter {
                    line.ty |= TYPE_EXTERNAL_PERIMETER;
                }
                if wipe {
                    line.ty |= TYPE_WIPE;
                }

                // Orca: only slow down movements since the first extrusion
                if set_speed {
                    layer_had_extrusion = true;
                }

                // ORCA: Dont slowdown external perimeters for layer time works by not marking the external perimeter as adjustable,
                // hence the slowdown algorithm ignores it.
                let adjust_external = !(adjustment.dont_slow_down_outer_wall && external_perimeter);
                if set_speed && !wipe && adjust_external {
                    line.ty |= TYPE_ADJUSTABLE;
                    active_speed_modifier = Some(adjustment.lines.len());
                }
                if line.ty & TYPE_G92 == 0 {
                    // G0, G1, G2, G3. Calculate the duration.
                    if use_relative_e_distances {
                        // Reset extruder accumulator.
                        current_pos[3] = 0.0;
                    }
                    let dif: [f32; 4] = std::array::from_fn(|i| new_pos[i] - current_pos[i]);
                    // BBS: support to calculate length of arc
                    let dxy2 = if line.ty & (TYPE_G2 | TYPE_G3) != 0 {
                        let start = Vec3f::new(current_pos[0], current_pos[1], 0.0);
                        let end = Vec3f::new(new_pos[0], new_pos[1], 0.0);
                        let center = Vec3f::new(new_pos[5], new_pos[6], 0.0);
                        let dxy = ArcSegment::calc_arc_length(start, end, center, line.ty & TYPE_G3 != 0);
                        dxy * dxy
                    } else {
                        dif[0].mul_add(dif[0], dif[1] * dif[1])
                    };
                    let dxyz2 = dif[2].mul_add(dif[2], dxy2);
                    if dxyz2 > 0.0 {
                        // Movement in xyz, calculate time from the xyz Euclidian distance.
                        line.length = dxyz2.sqrt();
                    } else if dif[3].abs() > 0.0 {
                        // Movement in the extruder axis.
                        line.length = dif[3].abs();
                    }
                    line.feedrate = new_pos[4];
                    if line.length > 0.0 {
                        line.time = line.length / line.feedrate;
                    }
                    line.time_max = line.time;
                    if line.ty & TYPE_ADJUSTABLE != 0 || active_speed_modifier.is_some() {
                        line.time_max = if adjustment.slow_down_min_speed == 0.0 { f32::MAX } else { line.time.max(line.length / adjustment.slow_down_min_speed) };
                    }
                    // BBS: add G2 and G3 support
                    if line.ty & (TYPE_G1 | TYPE_G2 | TYPE_G3) != 0 {
                        if let Some(sm) = active_speed_modifier.and_then(|i| adjustment.lines.get_mut(i)) {
                            // Inside the ";_EXTRUDE_SET_SPEED" blocks, there must not be a G1 Fxx entry.
                            sm.length += line.length;
                            sm.time += line.time;
                            if sm.time_max != f32::MAX {
                                if line.time_max == f32::MAX {
                                    sm.time_max = f32::MAX;
                                } else {
                                    sm.time_max += line.time_max;
                                }
                            }
                            // Don't store this line.
                            line.ty = 0;
                        }
                    }
                }
                *current_pos = new_pos;
            } else if sline.starts_with(";_EXTRUDE_END") {
                line.ty = TYPE_EXTRUDE_END;
                active_speed_modifier = None;
            } else if let Some(number) = sline.strip_prefix(self.m_toolchange_prefix.as_str()) {
                if let Some(new_extruder) = from_chars(number) {
                    // Only change extruder in case the number is meaningful. User could provide an out-of-range index through custom gcodes -
                    // those shall be ignored.
                    if let Some(&idx) = map_extruder_to_per_extruder_adjustment.get(new_extruder as usize) {
                        if new_extruder != current_extruder {
                            // Switch the tool.
                            line.ty = TYPE_SET_TOOL;
                            current_extruder = new_extruder;
                            adjustment = &mut per_extruder_adjustments[idx];
                        }
                    } else if map_extruder_to_per_extruder_adjustment.len() > 1 {
                        // Only log the error in case of MM printer. Single extruder printers likely ignore any T anyway.
                        eprintln!("CoolingBuffer encountered an invalid toolchange, maybe from a custom gcode: {sline}");
                    }
                }
            } else if sline.starts_with(";_OVERHANG_FAN_START") {
                line.ty = TYPE_OVERHANG_FAN_START;
            } else if sline.starts_with(";_OVERHANG_FAN_END") {
                line.ty = TYPE_OVERHANG_FAN_END;
            } else if sline.starts_with(";_INTERNAL_BRIDGE_FAN_START") {
                line.ty = TYPE_INTERNAL_BRIDGE_FAN_START;
            } else if sline.starts_with(";_INTERNAL_BRIDGE_FAN_END") {
                line.ty = TYPE_INTERNAL_BRIDGE_FAN_END;
            } else if sline.starts_with(";_SUPP_INTERFACE_FAN_START") {
                line.ty = TYPE_SUPPORT_INTERFACE_FAN_START;
            } else if sline.starts_with(";_SUPP_INTERFACE_FAN_END") {
                line.ty = TYPE_SUPPORT_INTERFACE_FAN_END;
            } else if sline.starts_with(";_IRONING_FAN_START") {
                line.ty = TYPE_IRONING_FAN_START;
            } else if sline.starts_with(";_IRONING_FAN_END") {
                line.ty = TYPE_IRONING_FAN_END;
            } else if sline.starts_with(";_BELT_BAND_START") {
                line.ty = TYPE_BELT_BAND_START;
            } else if sline.starts_with(";_BELT_BAND_END") {
                line.ty = TYPE_BELT_BAND_END;
            } else if sline.starts_with("G4 ") {
                // Parse the wait time.
                line.ty = TYPE_G4;
                // The C++ tests the place of the S against 0 where it means "not found", which leaves a wait given
                // with P only at zero.
                line.time = sline[3..].find('S').map_or(0.0, |pos| atof(&sline[3 + pos + 1..])) as f32;
                line.time_max = line.time;
            } else if sline.starts_with(";_FORCE_RESUME_FAN_SPEED") {
                line.ty = TYPE_FORCE_RESUME_FAN;
            }

            // Orca: For any movements before this layer's first ever extrusion, we exclude them from the layer time calculation.
            if !layer_had_extrusion {
                line.time = 0.0;
                line.time_max = 0.0;
            }

            if line.ty != 0 {
                adjustment.lines.push(line);
            }
        }

        per_extruder_adjustments
    }

    /// CoolingBuffer.cpp:760-893, the lambda `change_extruder_set_fan`
    #[allow(clippy::too_many_arguments)]
    fn change_extruder_set_fan(
        &mut self,
        fan: &mut FanControl,
        new_gcode: &mut String,
        layer_id: usize,
        layer_time: f32,
        config: &DynamicPrintConfig,
        config_index: &dyn Fn(u32, usize) -> usize,
        immediately_apply: bool,
    ) {
        let id = self.m_current_extruder as usize;
        // The per-variant options take the extruder variant the filament prints with on this layer
        let config_index = config_index(self.m_current_extruder, layer_id);
        let fan_min_speed = config.float_at("fan_min_speed", config_index) as f32;
        let mut fan_speed_new = if config.bool_at("reduce_fan_stop_start_freq", id) { fan_min_speed } else { 0.0 };
        let mut additional_fan_speed_new = config.int_at("additional_cooling_fan_speed", config_index);
        let close_fan_the_first_x_layers = config.int_at("close_fan_the_first_x_layers", id);
        // Is the fan speed ramp enabled?
        let full_fan_speed_layer = config.int_at("full_fan_speed_layer", id);
        // ORCA: explicit per-filament first-layer override (-1 = disabled, 0-100 = forced PWM percent on layer 0).
        // The override is only honoured when the "No cooling for the first" gate is 0; otherwise the gate would
        // force layers 1..N-1 to zero while the override sets layer 0 to a non-zero value, which is confusing
        // and non-monotonic.
        let initial_layer_fan_speed = config.int_at("initial_layer_fan_speed", id);
        let has_initial_layer_override = initial_layer_fan_speed >= 0 && close_fan_the_first_x_layers <= 0;
        fan.supp_interface_fan_speed = config.int_at("support_material_interface_fan_speed", id);

        // ORCA: with N=0 and M>0 the ramp starts on layer 0 at a factor of 1/M and reaches 100% at layer M-1.
        //
        // ORCA: First-layer hard override (`initial_layer_fan_speed`). When the user has set this option to a
        // value >= 0, layer 0 emits exactly that percentage so the entire first layer
        // is at one stable fan speed. From layer 1 onwards the regular logic resumes.
        let layer_id = layer_id as i32;
        if has_initial_layer_override && layer_id == 0 {
            fan_speed_new = initial_layer_fan_speed as f32;
            *fan = FanControl {
                overhang_fan_speed: initial_layer_fan_speed,
                internal_bridge_fan_speed: initial_layer_fan_speed,
                supp_interface_fan_speed: initial_layer_fan_speed,
                ironing_fan_speed: initial_layer_fan_speed,
                ..Default::default()
            };
            // additional_fan_speed_new is left at its configured value (auxiliary fan is independent of the
            // part-cooling override).
        } else if layer_id >= close_fan_the_first_x_layers {
            let fan_max_speed = config.float_at("fan_max_speed", config_index) as f32;
            let slow_down_layer_time = config.float_at("slow_down_layer_time", id) as f32;
            let fan_cooling_layer_time = config.float_at("fan_cooling_layer_time", id) as f32;
            // BBS: always enable the fan speed interpolation according to layer time
            if layer_time < slow_down_layer_time {
                // Layer time very short. Enable the fan to a full throttle.
                fan_speed_new = fan_max_speed;
            } else if layer_time < fan_cooling_layer_time {
                // Layer time quite short. Enable the fan proportionally according to the current layer time.
                let t = f64::from((layer_time - slow_down_layer_time) / (fan_cooling_layer_time - slow_down_layer_time));
                fan_speed_new = (t.mul_add(f64::from(fan_min_speed), (1.0 - t) * f64::from(fan_max_speed)).floor() + 0.5) as i32 as f32;
            }
            fan.overhang_fan_speed = config.int_at("overhang_fan_speed", id);
            if layer_id >= close_fan_the_first_x_layers && layer_id + 1 < full_fan_speed_layer {
                if has_initial_layer_override && close_fan_the_first_x_layers == 0 && full_fan_speed_layer > 1 {
                    // ORCA: Option-B anchored ramp. When the first-layer override is configured and there's
                    // no "no cooling" gate, the ramp interpolates linearly from `initial_layer_fan_speed` on
                    // layer 0 up to the computed target on layer `full_fan_speed_layer - 1` instead of
                    // scaling the target by `factor` from zero.
                    let anchor = initial_layer_fan_speed as f32;
                    let denom = (full_fan_speed_layer - 1) as f32;
                    let t = layer_id as f32 / denom;
                    fan_speed_new = ((t.mul_add(fan_speed_new - anchor, anchor) + 0.5) as i32).clamp(0, 255) as f32;
                    fan.overhang_fan_speed = ((t.mul_add(fan.overhang_fan_speed as f32 - anchor, anchor) + 0.5) as i32).clamp(0, 255);
                } else {
                    // Ramp up the fan speed from close_fan_the_first_x_layers to full_fan_speed_layer.
                    let factor = (layer_id + 1 - close_fan_the_first_x_layers) as f32 / (full_fan_speed_layer - close_fan_the_first_x_layers) as f32;
                    fan_speed_new = (fan_speed_new.mul_add(factor, 0.5) as i32).clamp(0, 255) as f32;
                    fan.overhang_fan_speed = ((fan.overhang_fan_speed as f32).mul_add(factor, 0.5) as i32).clamp(0, 255);
                }
            }
            fan.supp_interface_fan_speed = config.int_at("support_material_interface_fan_speed", id);
            fan.supp_interface_fan_control = fan.supp_interface_fan_speed >= 0;

            fan.overhang_fan_control = fan.overhang_fan_speed as f32 > fan_speed_new;

            // ORCA: Add support for separate internal bridge fan speed control
            fan.internal_bridge_fan_speed = config.int_at("internal_bridge_fan_speed", id);
            fan.internal_bridge_fan_control = fan.internal_bridge_fan_speed >= 0;

            if fan.internal_bridge_fan_speed < 0 {
                // ORCA: Backwards compatibility setting for Orca internal bridge fan speed setting - if set at -1 (which is the default) use the overhang fan speed settings.
                fan.internal_bridge_fan_speed = fan.overhang_fan_speed;
                fan.internal_bridge_fan_control = fan.overhang_fan_control;
            }

            // ORCA: Add support for ironing fan speed control
            fan.ironing_fan_speed = config.int_at("ironing_fan_speed", id);
            fan.ironing_fan_control = fan.ironing_fan_speed >= 0;
        } else {
            *fan = FanControl::default();
            fan_speed_new = 0.0;
            additional_fan_speed_new = 0;
        }
        // A tool change may keep the same configured base fan speed while the physical fan is
        // still running at the previous filament's overhang speed. Restore the base speed before
        // emitting G-code for the new tool in that case.
        if fan_speed_new != self.m_fan_speed as f32 || (immediately_apply && self.m_current_fan_speed as f32 != fan_speed_new) {
            self.m_fan_speed = fan_speed_new as i32;
            self.m_current_fan_speed = fan_speed_new as i32;
            if immediately_apply {
                *new_gcode += &GCodeWriter::set_fan_flavor(gcode_flavor(config), self.m_fan_speed as u32, part_cooling_fan_min_pwm(config));
            }
        }
        if additional_fan_speed_new != self.m_additional_fan_speed {
            self.m_additional_fan_speed = additional_fan_speed_new;
            if config.boolean("auxiliary_fan") {
                *new_gcode += &GCodeWriter::set_additional_fan(self.m_additional_fan_speed as u32);
            }
        }
    }

    /// CoolingBuffer.cpp:722-1108. Apply slow down over G-code lines stored in per_extruder_adjustments, enable fan if needed.
    /// Returns the adjusted G-code.
    ///
    /// `layer_id` is used to disable the fan for the first n layers, `layer_time` is the total time of this layer after
    /// slow down, used to control the fan.
    #[allow(clippy::too_many_arguments)]
    fn apply_layer_cooldown(
        &mut self,
        gcode: &str,
        layer_id: usize,
        layer_time: f32,
        per_extruder_adjustments: &[PerExtruderAdjustments],
        config: &DynamicPrintConfig,
        config_index: &dyn Fn(u32, usize) -> usize,
    ) -> String {
        let flavor = gcode_flavor(config);
        let min_pwm = part_cooling_fan_min_pwm(config);
        let auxiliary_fan = config.boolean("auxiliary_fan");
        // First sort the adjustment lines by of multiple extruders by their position in the source G-code.
        let mut lines: Vec<&CoolingLine> = per_extruder_adjustments.iter().flat_map(|adj| &adj.lines).collect();
        lines.sort_by_key(|line| line.line_start);
        // Second generate the adjusted G-code.
        let bytes = gcode.as_bytes();
        let mut new_gcode = String::with_capacity(gcode.len() * 2);
        let mut fan = FanControl::default();
        let mut pos = 0;
        let mut current_feedrate = 0;
        self.change_extruder_set_fan(&mut fan, &mut new_gcode, layer_id, layer_time, config, config_index, true);

        // Orca: Reduce set fan commands by deferring the GCodeWriter::set_fan calls. Inspired by SuperSlicer
        // The fan speed change requests that are active.
        let mut overhang_request = false;
        let mut internal_bridge_request = false;
        let mut support_interface_request = false;
        let mut ironing_request = false;
        let mut force_resume_request = false;
        // Belt printers: a band still open from the previous layer has to take the fan back from
        // the layer-level speed issued just above.
        let mut need_set_fan = self.m_belt_band_active;

        for line in lines {
            let (line_start, line_end) = (line.line_start, line.line_end);
            if line_start > pos {
                new_gcode += &gcode[pos..line_start];
            }
            if line.ty & TYPE_SET_TOOL != 0 {
                if let Some(new_extruder) = from_chars(&gcode[line_start + self.m_toolchange_prefix.len()..line_end]) {
                    if new_extruder != self.m_current_extruder {
                        self.m_current_extruder = new_extruder;
                        self.change_extruder_set_fan(&mut fan, &mut new_gcode, layer_id, layer_time, config, config_index, true);
                        need_set_fan |= self.m_belt_band_active;
                    }
                }
                new_gcode += &gcode[line_start..line_end];
            } else if line.ty & TYPE_OVERHANG_FAN_START != 0 {
                if fan.overhang_fan_control && !overhang_request {
                    need_set_fan = true;
                    overhang_request = true;
                }
            } else if line.ty & TYPE_OVERHANG_FAN_END != 0 {
                if fan.overhang_fan_control {
                    overhang_request = false;
                }
                need_set_fan = true;
            } else if line.ty & TYPE_INTERNAL_BRIDGE_FAN_START != 0 {
                if fan.internal_bridge_fan_control && !internal_bridge_request {
                    need_set_fan = true;
                    internal_bridge_request = true;
                }
            } else if line.ty & TYPE_INTERNAL_BRIDGE_FAN_END != 0 {
                if fan.internal_bridge_fan_control {
                    internal_bridge_request = false;
                }
                need_set_fan = true;
            } else if line.ty & TYPE_SUPPORT_INTERFACE_FAN_START != 0 {
                if fan.supp_interface_fan_control && !support_interface_request {
                    support_interface_request = true;
                    need_set_fan = true;
                }
            } else if line.ty & TYPE_SUPPORT_INTERFACE_FAN_END != 0 && support_interface_request {
                if fan.supp_interface_fan_control {
                    support_interface_request = false;
                }
                need_set_fan = true;
            } else if line.ty & TYPE_IRONING_FAN_START != 0 {
                if fan.ironing_fan_control && !ironing_request {
                    ironing_request = true;
                    need_set_fan = true;
                }
            } else if line.ty & TYPE_IRONING_FAN_END != 0 {
                if fan.ironing_fan_control {
                    ironing_request = false;
                }
                need_set_fan = true;
            } else if line.ty & TYPE_FORCE_RESUME_FAN != 0 {
                // check if any fan speed change request is active
                let any_request = overhang_request || internal_bridge_request || support_interface_request || ironing_request || force_resume_request;
                if self.m_fan_speed != -1 && !any_request {
                    force_resume_request = true;
                    need_set_fan = true;
                }
                if self.m_additional_fan_speed != -1 && auxiliary_fan {
                    new_gcode += &GCodeWriter::set_additional_fan(self.m_additional_fan_speed as u32);
                }
            } else if line.ty & (TYPE_BELT_BAND_START | TYPE_BELT_BAND_END) != 0 {
                self.m_belt_band_active = line.ty & TYPE_BELT_BAND_START != 0;
                need_set_fan = true;
            } else if line.ty & TYPE_EXTRUDE_END != 0 {
                // Just remove this comment.
            } else if line.ty & (TYPE_ADJUSTABLE | TYPE_EXTERNAL_PERIMETER | TYPE_WIPE | TYPE_HAS_F) != 0 {
                let is_marked = line.ty & (TYPE_ADJUSTABLE | TYPE_EXTERNAL_PERIMETER | TYPE_WIPE) != 0;
                // Find the start of a comment, or roll to the end of line.
                let mut end = bytes[line_start..line_end].iter().position(|c| *c == b';').map_or(line_end, |i| line_start + i);
                // Find the 'F' word.
                let mut fpos = gcode[line_start + 2..].find(" F").map_or(line_end, |i| line_start + 2 + i + 2);
                // Modify the F word of the current G-code line.
                let mut modify = false;
                // Remove the F word from the current G-code line.
                let mut remove = false;
                let new_feedrate = if line.slowdown { 60.0_f64.mul_add(f64::from(line.feedrate), 0.5).floor() as i32 } else { atoi(&gcode[fpos..line_end.max(fpos)]) };
                if new_feedrate == current_feedrate {
                    // No need to change the F value.
                    if is_marked || line.length == 0.0 {
                        // Feedrate does not change and this line does not move the print head. Skip the complete G-code line including the G-code comment.
                        end = line_end;
                    } else {
                        // Remove the feedrate from the G0/G1 line. The G-code line may become empty!
                        remove = true;
                    }
                } else if line.slowdown {
                    // The F value will be overwritten.
                    modify = true;
                } else {
                    // The F value is different from current_feedrate, but not slowed down, thus the G-code line will not be modified.
                    // Emit the line without the comment.
                    new_gcode += &gcode[line_start..end];
                    current_feedrate = new_feedrate;
                }
                if modify || remove {
                    if modify {
                        // Replace the feedrate.
                        new_gcode += &gcode[line_start..fpos];
                        current_feedrate = new_feedrate;
                        new_gcode += &current_feedrate.to_string();
                    } else {
                        // Remove the feedrate word.
                        // Roll the pointer before the 'F' word.
                        let mut f = fpos - 2;
                        while f > line_start && matches!(bytes[f], b' ' | b'\t') {
                            f -= 1;
                        }

                        if f - line_start == 1 && bytes[line_start] == b'G' && matches!(bytes[f], b'1' | b'0') {
                            // BBS: only remain "G1" or "G0" of this line after remove 'F' part, don't save
                        } else {
                            // Append up to the F word, without the trailing whitespace.
                            new_gcode += &gcode[line_start..=f];
                        }
                    }
                    // Skip the non-whitespaces of the F parameter up the comment or end of line.
                    while fpos != end && fpos < bytes.len() && !matches!(bytes[fpos], b' ' | b';' | b'\n') {
                        fpos += 1;
                    }
                    // Append the rest of the line without the comment.
                    if fpos < end {
                        // The G-code line is not empty yet. Emit the rest of it.
                        new_gcode += &gcode[fpos..end];
                    } else if remove && new_gcode == "G1" {
                        // The G-code line only contained the F word, now it is empty. Remove it completely including the comments.
                        new_gcode.clear();
                        end = line_end;
                    }
                }
                // Process the rest of the line.
                if end < line_end {
                    if is_marked {
                        // Process comments, remove ";_EXTRUDE_SET_SPEED", ";_EXTERNAL_PERIMETER", ";_WIPE"
                        let mut comment = gcode[end..line_end].replace(";_EXTRUDE_SET_SPEED", "");
                        if line.ty & TYPE_EXTERNAL_PERIMETER != 0 {
                            comment = comment.replace(";_EXTERNAL_PERIMETER", "");
                        }
                        if line.ty & TYPE_WIPE != 0 {
                            comment = comment.replace(";_WIPE", "");
                        }
                        new_gcode += &comment;
                    } else {
                        // Just attach the rest of the source line.
                        new_gcode += &gcode[end..line_end];
                    }
                }
            } else {
                new_gcode += &gcode[line_start..line_end];
            }

            if need_set_fan {
                let speed = if self.m_belt_band_active {
                    // Belt printers: a tilted layer runs from the belt to the top of the part, so "the first layers" are a band
                    // along the belt. The extrusions inside it print with the fan off, whatever request is pending.
                    force_resume_request = false;
                    0
                } else if overhang_request {
                    fan.overhang_fan_speed
                } else if internal_bridge_request {
                    // ORCA: Add support for separate internal bridge fan speed control
                    fan.internal_bridge_fan_speed
                } else if support_interface_request {
                    fan.supp_interface_fan_speed
                } else if ironing_request {
                    fan.ironing_fan_speed
                } else if force_resume_request && self.m_current_fan_speed != -1 {
                    new_gcode += &GCodeWriter::set_fan_flavor(flavor, self.m_current_fan_speed as u32, min_pwm);
                    force_resume_request = false;
                    self.m_current_fan_speed
                } else {
                    self.m_fan_speed
                };
                if self.m_current_fan_speed != speed {
                    new_gcode += &GCodeWriter::set_fan_flavor(flavor, speed as u32, min_pwm);
                    self.m_current_fan_speed = speed;
                }
                need_set_fan = false;
            }
            pos = line_end;
        }
        new_gcode += &gcode[pos..];

        new_gcode
    }
}

/// CoolingBuffer.cpp:664-720. Calculate slow down for all the extruders; the time of the layer after it.
fn calculate_layer_slowdown(per_extruder_adjustments: &mut [PerExtruderAdjustments]) -> f32 {
    // Sort the extruders by an increasing slow_down_layer_time.
    // The layers with a lower slow_down_layer_time are slowed down
    // together with all the other layers with slow_down_layer_time above.
    let mut by_slowdown_time: Vec<usize> = Vec::with_capacity(per_extruder_adjustments.len());
    // Only insert entries, which are adjustable (have cooling enabled and non-zero stretchable time).
    // Collect total print time of non-adjustable extruders.
    let mut elapsed_time_total0 = 0.0_f32;
    for (idx, adj) in per_extruder_adjustments.iter_mut().enumerate() {
        // Pellet printers: a bead of height h needs h^2 * k seconds, k from the material.
        // Without a height (custom G-code only) slow_down_layer_time stays.
        if adj.volume_based_cooling && adj.max_layer_height > 0.0 {
            adj.slow_down_layer_time = adj.max_layer_height * adj.max_layer_height * adj.cooling_time_per_cross_section;
        }
        // Curren total time for this extruder.
        adj.time_total = adj.elapsed_time_total();
        // Maximum time for this extruder, when all extrusion moves are slowed down to min_extrusion_speed.
        adj.time_maximum = adj.maximum_time_after_slowdown(true);
        if adj.cooling_slow_down_enabled && !adj.lines.is_empty() {
            by_slowdown_time.push(idx);
            adj.sort_lines_by_decreasing_feedrate();
        } else {
            elapsed_time_total0 += adj.elapsed_time_total();
        }
    }

    libcxx_sort(&mut by_slowdown_time, |&adj1: &usize, &adj2: &usize| {
        per_extruder_adjustments[adj1].slow_down_layer_time < per_extruder_adjustments[adj2].slow_down_layer_time
    });

    for cur_begin in 0..by_slowdown_time.len() {
        let range = &by_slowdown_time[cur_begin..];
        let idx = range[0];
        // Calculate the current adjusted elapsed_time_total over the non-finalized extruders.
        let total = range.iter().fold(elapsed_time_total0, |total, &i| total + per_extruder_adjustments[i].time_total);
        let slow_down_layer_time = per_extruder_adjustments[idx].slow_down_layer_time * 1.001_f32;
        if total > slow_down_layer_time {
            // The current total time is above the minimum threshold of the rest of the extruders, don't adjust anything.
        } else {
            // Adjust this and all the following (higher m_config.slow_down_layer_time) extruders.
            // Sum maximum slow down time as if everything was slowed down including the external perimeters.
            let max_time = range.iter().fold(elapsed_time_total0, |total, &i| total + per_extruder_adjustments[i].time_maximum);
            if max_time > slow_down_layer_time {
                extruder_range_slow_down_non_proportional(per_extruder_adjustments, range, slow_down_layer_time - total);
            } else {
                // Slow down to maximum possible.
                for &i in range {
                    per_extruder_adjustments[i].slowdown_to_minimum_feedrate(true);
                }
            }
        }
        elapsed_time_total0 += per_extruder_adjustments[idx].elapsed_time_total();
    }

    elapsed_time_total0
}
