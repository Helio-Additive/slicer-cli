//! Snapmaker Orca's `GCode/CoolingBuffer.cpp`: a standalone G-code filter, to control cooling of the print.
//!
//! The G-code is processed per layer. Once a layer is collected, fan start / stop commands are edited and the print is
//! modified to stretch over a minimum layer time.

use crate::c_str::{atof, atoi};
use crate::config_access::ConfigAccess;
use crate::g_code_writer::{gcode_flavor, GCodeWriter};
use crate::print_config::flow_variant::{ConfigFlowDomain, FlowValue};
use libslic3r::circle::ArcSegment;
use libslic3r::clipper::libcxx_sort;
use libslic3r::config::ConfigOptionResolver;
use libslic3r::geometry::Vec3d;
use libslic3r::libslic3r::EPSILON;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::triangle_mesh::Vec3f;

/// CoolingBuffer.cpp:64-90 `enum CoolingLine::Type`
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
}
use cooling_line::*;

/// CoolingBuffer.cpp:21-35 `enum class AdjustableFeatureType`: the features the ConsistentSurface logic slows down
/// beside those that are no outer walls. `FirstInternalPerimeters` is read nowhere.
#[derive(Clone, Copy, PartialEq)]
enum AdjustableFeatureType {
    None,
    ExternalPerimeters,
}

/// PrintConfig.hpp:293-296 `enum CoolingSlowdownLogicType`
const CSL_CONSISTENT_SURFACE: i32 = 1;

/// CoolingBuffer.cpp:62-138 `struct CoolingLine`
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
    // For ConsistentSurface logic - split adjustable vs non-adjustable portions
    adjustable_length: f32,
    non_adjustable_length: f32,
    adjustable_time: f32,
    non_adjustable_time: f32,
    adjustable_time_max: f32,
}

impl CoolingLine {
    fn new(line_start: usize, line_end: usize) -> Self {
        CoolingLine {
            ty: 0,
            line_start,
            line_end,
            length: 0.0,
            feedrate: 0.0,
            time: 0.0,
            time_max: 0.0,
            slowdown: false,
            adjustable_length: 0.0,
            non_adjustable_length: 0.0,
            adjustable_time: 0.0,
            non_adjustable_time: 0.0,
            adjustable_time_max: 0.0,
        }
    }

    fn adjustable_with(&self, slowdown_external_perimeters: bool) -> bool {
        self.adjustable() && (self.ty & TYPE_EXTERNAL_PERIMETER == 0 || slowdown_external_perimeters)
    }

    fn adjustable(&self) -> bool {
        self.ty & TYPE_ADJUSTABLE != 0 && self.time < self.time_max
    }

    /// CoolingBuffer.cpp:107-115: for ConsistentSurface logic - allows fine-grained control over which features are
    /// adjustable
    fn adjustable_features(&self, additional_slowdown_features: AdjustableFeatureType) -> bool {
        if self.ty & TYPE_ADJUSTABLE == 0 || self.adjustable_time >= self.adjustable_time_max {
            return false;
        }
        self.ty & TYPE_EXTERNAL_PERIMETER == 0 || additional_slowdown_features == AdjustableFeatureType::ExternalPerimeters
    }
}

/// CoolingBuffer.cpp:141-367 `struct PerExtruderAdjustments`: the required per extruder time stretches.
#[derive(Default)]
struct PerExtruderAdjustments {
    /// Is the cooling slow down logic enabled for this extruder's material?
    cooling_slow_down_enabled: bool,
    /// Slow down the print down to slow_down_min_speed if the total layer time is below slow_down_layer_time.
    slow_down_layer_time: f32,
    /// Minimum print speed allowed for this extruder.
    slow_down_min_speed: f32,
    dont_slow_down_outer_wall: bool,
    /// Cooling slowdown logic type for this extruder (Uniform or ConsistentSurface)
    cooling_slowdown_logic: i32,
    /// Distance before perimeters where speed transitions back to normal
    cooling_perimeter_transition_distance: f32,
    /// Parsed lines.
    lines: Vec<CoolingLine>,
    /// Number of adjustable lines, at the start of lines, set by sort_lines_by_decreasing_feedrate().
    n_lines_adjustable: usize,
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
                line.feedrate = line.length / line.time;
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
                line.feedrate = line.length / line.time;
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
        let mut time_total = 0.0_f32;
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

    /// CoolingBuffer.cpp:263-271. Calculate the maximum time stretch when slowing down to min_feedrate,
    /// considering only features allowed by additional_slowdown_features.
    fn time_stretch_of_features(&self, min_feedrate: f32, additional_slowdown_features: AdjustableFeatureType) -> f32 {
        let mut time_stretch = 0.0_f32;
        for line in &self.lines[..self.n_lines_adjustable] {
            if line.adjustable_features(additional_slowdown_features) && line.feedrate > min_feedrate {
                time_stretch = line.adjustable_time.mul_add(line.feedrate / min_feedrate - 1.0, time_stretch);
            }
        }
        time_stretch
    }

    /// CoolingBuffer.cpp:274-289. Slow down all lines matching the feature type to min_feedrate.
    fn slow_down_features(&mut self, min_feedrate: f32, additional_slowdown_features: AdjustableFeatureType) {
        let mut time_total = 0.0_f32;
        for (i, line) in self.lines.iter_mut().enumerate() {
            if i < self.n_lines_adjustable && line.adjustable_features(additional_slowdown_features) && line.feedrate > min_feedrate {
                line.adjustable_time = line.adjustable_length / min_feedrate;
                line.time = line.adjustable_time + line.non_adjustable_time;
                line.feedrate = min_feedrate;
                line.slowdown = true;
            }
            time_total += line.time;
        }
        self.time_total = time_total;
    }

    /// CoolingBuffer.cpp:293-334. Create non-adjustable segments at the end of perimeter loops for transition smoothing.
    /// This preserves speed in the last non_adjustable_length mm of each perimeter loop.
    fn create_non_adjustable_segments(&mut self, non_adjustable_length: f32) {
        if non_adjustable_length <= 0.0 {
            return;
        }

        // Process lines in reverse to accumulate length from the end of each perimeter loop.
        let mut accumulated_length = 0.0_f32;
        for line in self.lines.iter_mut().rev() {
            // Reset accumulator at perimeter boundaries (non-adjustable lines or different feature types).
            if line.ty & TYPE_ADJUSTABLE == 0 || line.ty & TYPE_EXTRUDE_END != 0 {
                accumulated_length = 0.0;
                continue;
            }

            // Initialize adjustable fields if not set.
            if line.adjustable_length == 0.0 && line.length > 0.0 {
                line.adjustable_length = line.length;
                line.adjustable_time = line.time;
                line.adjustable_time_max = line.time_max;
            }

            let remaining_non_adjustable = non_adjustable_length - accumulated_length;
            if remaining_non_adjustable > 0.0 && line.adjustable_length > 0.0 {
                let convert_length = line.adjustable_length.min(remaining_non_adjustable);
                let convert_ratio = convert_length / line.adjustable_length;

                line.non_adjustable_length += convert_length;
                line.non_adjustable_time = line.adjustable_time.mul_add(convert_ratio, line.non_adjustable_time);
                line.adjustable_length -= convert_length;
                line.adjustable_time = (-line.adjustable_time).mul_add(convert_ratio, line.adjustable_time);
                line.adjustable_time_max =
                    if line.adjustable_length > 0.0 && self.slow_down_min_speed > 0.0 { line.adjustable_length / self.slow_down_min_speed } else { 0.0 };

                accumulated_length += convert_length;
            } else {
                accumulated_length += line.length;
            }
        }
    }
}

/// CoolingBuffer.cpp:675-752. Slow down an extruder range for ConsistentSurface logic.
/// This function first tries to slow down only non-visible features (infill, internal perimeters),
/// and only slows down external perimeters if more time is needed.
/// Returns the remaining time stretch that couldn't be achieved.
fn extruder_range_slow_down_consistent_surface(
    adjustments: &mut [PerExtruderAdjustments],
    range: &[usize],
    mut time_stretch: f32,
    additional_slowdown_features: AdjustableFeatureType,
) -> f32 {
    if time_stretch <= 0.0 {
        return 0.0;
    }

    // Slow down. Try to equalize the feedrates for the allowed feature types.
    let mut by_min_print_speed = range.to_vec();

    // Find the highest adjustable feedrate among the extruders for allowed features.
    let mut feedrate = 0.0_f32;
    for &idx in &by_min_print_speed {
        let adj = &mut adjustments[idx];
        adj.idx_line_begin = 0;
        adj.idx_line_end = 0;
        for line in &adj.lines[..adj.n_lines_adjustable] {
            if line.adjustable_features(additional_slowdown_features) && line.feedrate > feedrate {
                feedrate = line.feedrate;
            }
        }
    }

    if feedrate == 0.0 {
        return time_stretch; // No adjustable features found.
    }

    // Sort by slow_down_min_speed, maximum speed first.
    libcxx_sort(&mut by_min_print_speed, |&p1: &usize, &p2: &usize| adjustments[p1].slow_down_min_speed > adjustments[p2].slow_down_min_speed);

    // Slow down, fast moves first.
    let mut adj = 0;
    while adj < by_min_print_speed.len() {
        let rest = &by_min_print_speed[adj..];
        let feedrate_limit = adjustments[rest[0]].slow_down_min_speed;
        let stretch_at = |adjustments: &[PerExtruderAdjustments], feedrate: f32| {
            rest.iter().fold(0.0_f32, |time, &idx| time + adjustments[idx].time_stretch_of_features(feedrate, additional_slowdown_features))
        };
        let time_stretch_max = stretch_at(adjustments, feedrate_limit);

        if time_stretch_max >= time_stretch {
            // We can achieve the required time stretch by slowing down to some feedrate above feedrate_limit.
            // Binary search for the right feedrate.
            let mut feedrate_high = feedrate;
            let mut feedrate_low = feedrate_limit;
            for _ in 0..20 {
                let feedrate_mid = (feedrate_high + feedrate_low) / 2.0;
                let stretch = stretch_at(adjustments, feedrate_mid);
                if stretch < time_stretch {
                    feedrate_high = feedrate_mid;
                } else {
                    feedrate_low = feedrate_mid;
                }
                if (stretch - time_stretch).abs() < 0.01 {
                    break;
                }
            }
            for &idx in rest {
                adjustments[idx].slow_down_features(feedrate_low, additional_slowdown_features);
            }
            return 0.0; // Time stretch achieved.
        }
        // Slow down to minimum for these features.
        time_stretch -= time_stretch_max;
        for &idx in rest {
            adjustments[idx].slow_down_features(feedrate_limit, additional_slowdown_features);
        }

        // Skip extruders with nearly the same slow_down_min_speed.
        adj += 1;
        while adj < by_min_print_speed.len() && f64::from(adjustments[by_min_print_speed[adj]].slow_down_min_speed) > f64::from(feedrate_limit) - EPSILON {
            adj += 1;
        }
    }

    time_stretch // Return remaining time stretch that couldn't be achieved.
}

/// CoolingBuffer.cpp:371-424: a new feedrate when slowing down by time_stretch for segments faster than min_feedrate.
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

/// CoolingBuffer.cpp:754-830: slow down an extruder range to slow_down_layer_time.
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

/// What `change_extruder_set_fan` of CoolingBuffer.cpp:954-1041 sets for the current extruder.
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
    /// BBS: current fan speed
    m_current_fan_speed: i32,
}

impl CoolingBuffer {
    /// CoolingBuffer.cpp:37-60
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
            m_current_fan_speed: -1,
        };
        this.reset(writer.get_position(), config);
        this
    }

    /// CoolingBuffer.cpp:49-60
    pub fn reset(&mut self, position: Vec3d, config: &DynamicPrintConfig) {
        // BBS: add I and J axis to store center of arc
        let travel_speed = config.flow_float("travel_speed", ConfigFlowDomain::Process, 0) as f32;
        self.m_current_pos = [position.x as f32, position.y as f32, position.z as f32, 0.0, travel_speed, 0.0, 0.0];
        self.m_fan_speed = -1;
        self.m_additional_fan_speed = -1;
        self.m_current_fan_speed = -1;
    }

    pub fn set_current_extruder(&mut self, extruder_id: u32) {
        self.m_current_extruder = extruder_id;
    }

    /// CoolingBuffer.cpp:426-444
    pub fn process_layer(&mut self, gcode: String, layer_id: usize, flush: bool, config: &DynamicPrintConfig) -> String {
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
        self.apply_layer_cooldown(&gcode, layer_id, layer_time_stretched, &per_extruder_adjustments, config)
    }

    /// CoolingBuffer.cpp:446-673. Parse the layer G-code for the moves, which could be adjusted.
    /// Return the list of parsed lines, bucketed by an extruder.
    fn parse_layer_gcode(&mut self, gcode: &str, config: &DynamicPrintConfig) -> Vec<PerExtruderAdjustments> {
        let use_relative_e_distances = config.boolean("use_relative_e_distances");
        let mut per_extruder_adjustments: Vec<PerExtruderAdjustments> = Vec::with_capacity(self.m_extruder_ids.len());
        let mut map_extruder_to_per_extruder_adjustment = vec![0_usize; self.m_num_extruders as usize];
        for (i, &extruder_id) in self.m_extruder_ids.iter().enumerate() {
            let id = extruder_id as usize;
            // the value of the extruder, where the option has one
            let value_of = |value: &dyn Fn(&str) -> f64, key: &str| -> Option<f64> {
                let size = config.option(key).and_then(|opt| opt.as_vector_base()).map_or(0, |opt| opt.size());
                (crate::pin_e8f1aa0!("COOLING") && size > id).then(|| value(key))
            };
            per_extruder_adjustments.push(PerExtruderAdjustments {
                cooling_slow_down_enabled: config.bool_at("slow_down_for_layer_cooling", id),
                slow_down_layer_time: config.float_at("slow_down_layer_time", id) as f32,
                slow_down_min_speed: config.float_at("slow_down_min_speed", id) as f32,
                // ORCA: To enable dont slow down external perimeters feature per filament (extruder)
                dont_slow_down_outer_wall: config.bool_at("dont_slow_down_outer_wall", id),
                cooling_slowdown_logic: value_of(&|key| config.int_at(key, id) as f64, "cooling_slowdown_logic").map_or(0, |logic| logic as i32),
                cooling_perimeter_transition_distance: value_of(&|key| config.float_at(key, id), "cooling_perimeter_transition_distance").unwrap_or(5.0) as f32,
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
            } else if sline.starts_with("G4 ") {
                // Parse the wait time.
                line.ty = TYPE_G4;
                let word = |name: char| sline[3..].find(name).map(|pos| atof(&sline[3 + pos + 1..]));
                line.time = match word('S') {
                    Some(seconds) => seconds as f32,
                    None if crate::pin_4e2cec3!("COOLING") => word('P').map_or(0.0, |ms| ms * 0.001) as f32,
                    // 2.4.2 tested the place of the S against 0 where it meant "not found", which left a wait given with
                    // P only at zero.
                    None => 0.0,
                };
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

    /// CoolingBuffer.cpp:954-1041, the lambda `change_extruder_set_fan`
    fn change_extruder_set_fan(&mut self, fan: &mut FanControl, new_gcode: &mut String, layer_id: usize, layer_time: f32, config: &DynamicPrintConfig) {
        let id = self.m_current_extruder as usize;
        let fan_min_speed = config.flow_float("fan_min_speed", ConfigFlowDomain::Filament, self.m_current_extruder) as f32;
        let mut fan_speed_new = if config.bool_at("reduce_fan_stop_start_freq", id) { fan_min_speed } else { 0.0 };
        let mut additional_fan_speed_new = config.flow_int("additional_cooling_fan_speed", ConfigFlowDomain::Filament, self.m_current_extruder);
        let mut close_fan_the_first_x_layers = config.int_at("close_fan_the_first_x_layers", id);
        // Is the fan speed ramp enabled?
        let full_fan_speed_layer = config.int_at("full_fan_speed_layer", id);
        fan.supp_interface_fan_speed = config.int_at("support_material_interface_fan_speed", id);

        if close_fan_the_first_x_layers <= 0 && full_fan_speed_layer > 0 {
            // When ramping up fan speed from close_fan_the_first_x_layers to full_fan_speed_layer, force close_fan_the_first_x_layers above zero,
            // so there will be a zero fan speed at least at the 1st layer.
            close_fan_the_first_x_layers = 1;
        }
        let layer_id = layer_id as i32;
        if layer_id >= close_fan_the_first_x_layers {
            let fan_max_speed = config.flow_float("fan_max_speed", ConfigFlowDomain::Filament, self.m_current_extruder) as f32;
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
                // Ramp up the fan speed from close_fan_the_first_x_layers to full_fan_speed_layer.
                let factor = (layer_id + 1 - close_fan_the_first_x_layers) as f32 / (full_fan_speed_layer - close_fan_the_first_x_layers) as f32;
                fan_speed_new = (fan_speed_new.mul_add(factor, 0.5) as i32).clamp(0, 255) as f32;
                fan.overhang_fan_speed = ((fan.overhang_fan_speed as f32).mul_add(factor, 0.5) as i32).clamp(0, 255);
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
        if fan_speed_new != self.m_fan_speed as f32 || (crate::pin_e8f1aa0!("COOLING") && self.m_current_fan_speed as f32 != fan_speed_new) {
            self.m_fan_speed = fan_speed_new as i32;
            self.m_current_fan_speed = self.m_fan_speed;
            *new_gcode += &GCodeWriter::set_fan_flavor(gcode_flavor(config), self.m_fan_speed as u32);
        }
        if additional_fan_speed_new != self.m_additional_fan_speed {
            self.m_additional_fan_speed = additional_fan_speed_new;
            if config.boolean("auxiliary_fan") {
                *new_gcode += &GCodeWriter::set_additional_fan(self.m_additional_fan_speed as u32);
            }
        }
    }

    /// CoolingBuffer.cpp:919-1238. Apply slow down over G-code lines stored in per_extruder_adjustments, enable fan if needed.
    /// Returns the adjusted G-code.
    ///
    /// `layer_id` is used to disable the fan for the first n layers, `layer_time` is the total time of this layer after
    /// slow down, used to control the fan.
    fn apply_layer_cooldown(&mut self, gcode: &str, layer_id: usize, layer_time: f32, per_extruder_adjustments: &[PerExtruderAdjustments], config: &DynamicPrintConfig) -> String {
        let flavor = gcode_flavor(config);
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
        self.change_extruder_set_fan(&mut fan, &mut new_gcode, layer_id, layer_time, config);

        // Orca: Reduce set fan commands by deferring the GCodeWriter::set_fan calls. Inspired by SuperSlicer
        // The fan speed change requests that are active.
        let mut overhang_request = false;
        let mut internal_bridge_request = false;
        let mut support_interface_request = false;
        let mut ironing_request = false;
        let mut force_resume_request = false;
        let mut need_set_fan = false;

        for line in lines {
            let (line_start, line_end) = (line.line_start, line.line_end);
            if line_start > pos {
                new_gcode += &gcode[pos..line_start];
            }
            if line.ty & TYPE_SET_TOOL != 0 {
                if let Some(new_extruder) = from_chars(&gcode[line_start + self.m_toolchange_prefix.len()..line_end]) {
                    if new_extruder != self.m_current_extruder {
                        self.m_current_extruder = new_extruder;
                        self.change_extruder_set_fan(&mut fan, &mut new_gcode, layer_id, layer_time, config);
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
            } else if line.ty & TYPE_SUPPORT_INTERFACE_FAN_END != 0 && (support_interface_request || crate::pin_e8f1aa0!("COOLING")) {
                if fan.supp_interface_fan_control {
                    support_interface_request = false;
                }
                need_set_fan = true;
            } else if line.ty & TYPE_IRONING_FAN_START != 0 {
                if fan.ironing_fan_control && !ironing_request {
                    ironing_request = true;
                    need_set_fan = true;
                }
            } else if line.ty & TYPE_IRONING_FAN_END != 0 && (ironing_request || crate::pin_e8f1aa0!("COOLING")) {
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
            } else if line.ty & TYPE_EXTRUDE_END != 0 {
                // Just remove this comment.
            } else if line.ty & (TYPE_ADJUSTABLE | TYPE_EXTERNAL_PERIMETER | TYPE_WIPE | TYPE_HAS_F) != 0 {
                let is_marked = line.ty & (TYPE_ADJUSTABLE | TYPE_EXTERNAL_PERIMETER | TYPE_WIPE) != 0;
                // Find the start of a comment, or roll to the end of line.
                let mut end = bytes[line_start..line_end].iter().position(|c| *c == b';').map_or(line_end, |i| line_start + i);
                if crate::pin_4e2cec3!("COOLING") && gcode[(line_start + 2).min(end)..end].find(" F").is_none() {
                    // A marker in custom G-code need not have a feedrate word. Preserve the command and clean only its
                    // internal markers.
                    new_gcode += &gcode[line_start..end];
                    new_gcode += &comment_markers_stripped(&gcode[end..line_end], line.ty);
                    pos = line_end;
                    continue;
                }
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
                        new_gcode += &comment_markers_stripped(&gcode[end..line_end], line.ty);
                    } else {
                        // Just attach the rest of the source line.
                        new_gcode += &gcode[end..line_end];
                    }
                }
            } else {
                new_gcode += &gcode[line_start..line_end];
            }

            if need_set_fan {
                if overhang_request {
                    new_gcode += &GCodeWriter::set_fan_flavor(flavor, fan.overhang_fan_speed as u32);
                    self.m_current_fan_speed = fan.overhang_fan_speed;
                } else if internal_bridge_request {
                    new_gcode += &GCodeWriter::set_fan_flavor(flavor, fan.internal_bridge_fan_speed as u32);
                    self.m_current_fan_speed = fan.internal_bridge_fan_speed;
                } else if support_interface_request {
                    new_gcode += &GCodeWriter::set_fan_flavor(flavor, fan.supp_interface_fan_speed as u32);
                    self.m_current_fan_speed = fan.supp_interface_fan_speed;
                } else if ironing_request {
                    new_gcode += &GCodeWriter::set_fan_flavor(flavor, fan.ironing_fan_speed as u32);
                    self.m_current_fan_speed = fan.ironing_fan_speed;
                } else if force_resume_request && self.m_current_fan_speed != -1 {
                    new_gcode += &GCodeWriter::set_fan_flavor(flavor, self.m_current_fan_speed as u32);
                    force_resume_request = false;
                } else if !crate::pin_e8f1aa0!("COOLING") {
                    new_gcode += &GCodeWriter::set_fan_flavor(flavor, self.m_fan_speed as u32);
                } else if self.m_current_fan_speed != self.m_fan_speed {
                    new_gcode += &GCodeWriter::set_fan_flavor(flavor, self.m_fan_speed as u32);
                    self.m_current_fan_speed = self.m_fan_speed;
                }
                need_set_fan = false;
            }
            pos = line_end;
        }
        new_gcode += &gcode[pos..];

        new_gcode
    }
}

/// CoolingBuffer.cpp:976-1011 `append_comment_markers_stripped`: the comment of a line without the marks of the cooling.
fn comment_markers_stripped(comment: &str, ty: u32) -> String {
    let mut comment = comment.replace(";_EXTRUDE_SET_SPEED", "");
    if ty & TYPE_EXTERNAL_PERIMETER != 0 {
        comment = comment.replace(";_EXTERNAL_PERIMETER", "");
    }
    if ty & TYPE_WIPE != 0 {
        comment = comment.replace(";_WIPE", "");
    }
    comment
}

/// CoolingBuffer.cpp:832-917. Calculate slow down for all the extruders; the time of the layer after it.
fn calculate_layer_slowdown(per_extruder_adjustments: &mut [PerExtruderAdjustments]) -> f32 {
    // Sort the extruders by an increasing slow_down_layer_time.
    // The layers with a lower slow_down_layer_time are slowed down
    // together with all the other layers with slow_down_layer_time above.
    let mut by_slowdown_time: Vec<usize> = Vec::with_capacity(per_extruder_adjustments.len());
    // Only insert entries, which are adjustable (have cooling enabled and non-zero stretchable time).
    // Collect total print time of non-adjustable extruders.
    let mut elapsed_time_total0 = 0.0_f32;
    for (idx, adj) in per_extruder_adjustments.iter_mut().enumerate() {
        // Curren total time for this extruder.
        adj.time_total = adj.elapsed_time_total();
        // Maximum time for this extruder, when all extrusion moves are slowed down to min_extrusion_speed.
        adj.time_maximum = adj.maximum_time_after_slowdown(true);
        if adj.cooling_slow_down_enabled && !adj.lines.is_empty() {
            by_slowdown_time.push(idx);

            // For ConsistentSurface logic, prepare the non-adjustable segments
            if adj.cooling_slowdown_logic == CSL_CONSISTENT_SURFACE {
                // Initialize adjustable fields for all lines
                for line in adj.lines.iter_mut().filter(|line| line.ty & TYPE_ADJUSTABLE != 0) {
                    line.adjustable_length = line.length;
                    line.adjustable_time = line.time;
                    line.adjustable_time_max = line.time_max;
                }
                // Create non-adjustable segments at the end of perimeter loops.
                adj.create_non_adjustable_segments(adj.cooling_perimeter_transition_distance);
            }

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
                let time_stretch = slow_down_layer_time - total;
                if per_extruder_adjustments[idx].cooling_slowdown_logic == CSL_CONSISTENT_SURFACE {
                    // ConsistentSurface: Two-phase slowdown
                    // Phase 1: Try slowing down only non-external perimeter features (infill, internal perimeters)
                    let remaining = extruder_range_slow_down_consistent_surface(per_extruder_adjustments, range, time_stretch, AdjustableFeatureType::None);
                    // Phase 2: if still not enough time, allow external perimeter slowdown.
                    if remaining > 0.0 {
                        extruder_range_slow_down_consistent_surface(per_extruder_adjustments, range, remaining, AdjustableFeatureType::ExternalPerimeters);
                    }
                } else {
                    extruder_range_slow_down_non_proportional(per_extruder_adjustments, range, time_stretch);
                }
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
