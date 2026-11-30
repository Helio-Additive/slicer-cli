//! Cooling buffer for layer time-based fan control and speed adjustments.
//!
//! This module implements cooling strategies similar to BambuStudio's CoolingBuffer:
//! - Calculates layer print time and adjusts speeds to meet minimum layer time
//! - Controls fan speed based on layer time thresholds
//! - Supports per-extruder cooling adjustments

#![forbid(unsafe_code)]

use crate::print_config::PerExtruderCoolingConfig;
use crate::{CoordF, ExtrusionRole};

// GCode/CoolingBuffer.cpp. A child module for now: it reads the private fields of the editor's per-extruder data.
#[path = "cooling_buffer.rs"]
mod cooling_buffer;

/// Epsilon for floating point comparisons.
/// Reference: libslic3r.h:52 `static constexpr double EPSILON = 1e-4;`
/// IMPORTANT: must be 1e-4 (not 1e-6). The non-proportional slowdown span-find
/// loop compares `line.feedrate > feedrate - EPSILON`. With feedrates ~300 mm/s
/// in f32, `300.0 - 1e-6 == 300.0` (1e-6 is below the f32 ULP at 300), so the
/// span never advances and zero lines get slowed. 1e-4 matches C++ CoolingBuffer.
const EPSILON: f32 = 1e-4;

/// Cooling slowdown logic type
/// Reference: GCodeEditor.hpp (CoolingSlowdownLogicType)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CoolingSlowdownLogic {
    /// Uniform cooling (original logic)
    UniformCooling,
    /// Consistent surface quality (slow internals first)
    ConsistentSurface,
}

/// Configuration for cooling behavior.
#[derive(Debug, Clone)]
pub struct CoolingConfig {
    /// Minimum layer time in seconds. Layers printing faster will be slowed down.
    pub min_layer_time: f64,
    /// Maximum layer time for full fan speed (seconds).
    pub max_layer_time: f64,
    /// Minimum print speed when slowing down for cooling (mm/s).
    pub min_print_speed: f64,
    /// Enable fan if layer time is below this threshold (seconds).
    pub fan_below_layer_time: f64,
    /// Fan speed for layers below threshold (0.0 - 1.0).
    pub fan_speed: f64,
    /// Disable fan for first N layers.
    pub disable_fan_first_layers: u32,
    /// Enable bridge fan override.
    pub bridge_fan_override: bool,
    /// Fan speed for bridges (0.0 - 1.0).
    pub bridge_fan_speed: f64,
    /// Enable overhang fan override.
    pub overhang_fan_override: bool,
    /// Fan speed for overhangs (0.0 - 1.0).
    pub overhang_fan_speed: f64,
    /// Slowdown method: proportional vs binary.
    pub slowdown_proportional: bool,
    /// Full fan speed threshold (layer time in seconds).
    pub full_fan_speed_layer_time: f64,
    /// Cooling slowdown logic type.
    pub slowdown_logic: CoolingSlowdownLogic,
    /// Distance before perimeter end for transition zone (mm).
    pub perimeter_transition_distance: f64,
}

impl Default for CoolingConfig {
    fn default() -> Self {
        Self {
            min_layer_time: 5.0,
            max_layer_time: 60.0,
            min_print_speed: 10.0,
            fan_below_layer_time: 60.0,
            fan_speed: 1.0,
            disable_fan_first_layers: 1,
            bridge_fan_override: true,
            bridge_fan_speed: 1.0,
            overhang_fan_override: false,
            overhang_fan_speed: 0.5,
            slowdown_proportional: false,
            full_fan_speed_layer_time: 0.0,
            slowdown_logic: CoolingSlowdownLogic::UniformCooling,
            perimeter_transition_distance: 5.0,
        }
    }
}

impl CoolingConfig {
    // Create a new cooling config with default values.
    pub fn new() -> Self {
        Self::default()
    }

    /// Set minimum layer time.
    pub fn with_min_layer_time(mut self, time: f64) -> Self {
        self.min_layer_time = time;
        self
    }

    /// Set minimum print speed.
    pub fn with_min_print_speed(mut self, speed: f64) -> Self {
        self.min_print_speed = speed;
        self
    }

    /// Set fan speed (0.0 - 1.0).
    pub fn with_fan_speed(mut self, speed: f64) -> Self {
        self.fan_speed = speed.clamp(0.0, 1.0);
        self
    }

    /// Disable fan for first N layers.
    pub fn with_disable_fan_first_layers(mut self, layers: u32) -> Self {
        self.disable_fan_first_layers = layers;
        self
    }

    /// Enable/disable bridge fan override.
    pub fn with_bridge_fan(mut self, enabled: bool, speed: f64) -> Self {
        self.bridge_fan_override = enabled;
        self.bridge_fan_speed = speed.clamp(0.0, 1.0);
        self
    }
}

/// R937 GCODE_COOLING_MARKERS_PIN (on unless =0): whether `GCode::_extrude` brackets a path with
/// `;_OVERHANG_FAN_START` / `;_OVERHANG_FAN_END` (GCode.cpp:7914-7922, 8071-8080): with
/// `enable_overhang_bridge_fan`, an external perimeter when the threshold is `Overhang_threshold_none`,
/// a path whose `get_overhang_degree()` (ExtrusionEntity.hpp:354-359: the degree truncated to int for a
/// perimeter or support path, 0 for any other role) is above `overhang_fan_threshold - 1`, or a bridge
/// (`is_bridge`, ExtrusionEntity.hpp:125-128). The gate itself is read by the caller.
pub fn path_overhang_fan_marker(
    config: &crate::print_config::PrintObjectConfig,
    path: &crate::extrusion_entity::ExtrusionPath,
) -> bool {
    if !config.enable_overhang_bridge_fan {
        return false;
    }
    let role = path.role;
    let is_perimeter = matches!(
        role,
        ExtrusionRole::Perimeter | ExtrusionRole::ExternalPerimeter | ExtrusionRole::OverhangPerimeter
    );
    let is_support = matches!(
        role,
        ExtrusionRole::SupportMaterial
            | ExtrusionRole::SupportMaterialInterface
            | ExtrusionRole::SupportTransition
            | ExtrusionRole::SupportIroning
    );
    let degree: i32 = if is_perimeter || is_support { path.overhang_degree as i32 } else { 0 };
    let is_bridge = matches!(role, ExtrusionRole::BridgeInfill | ExtrusionRole::OverhangPerimeter);
    // GCode.cpp:7916-7917: Overhang_threshold_none stays none, any other threshold minus one.
    let thr = config.overhang_fan_threshold;
    let overhang_threshold = if thr == 0 { 0 } else { thr - 1 };
    (thr == 0 && role == ExtrusionRole::ExternalPerimeter) || degree > overhang_threshold || is_bridge
}

/// Estimate layer time from path lengths and feedrates.
pub fn estimate_layer_time(
    path_lengths: &[CoordF],
    feedrates: &[CoordF],
    travel_length: CoordF,
    travel_feedrate: CoordF,
) -> f64 {
    let extrusion_time: f64 = path_lengths
        .iter()
        .zip(feedrates.iter())
        .map(|(&len, &feed)| if feed > 0.0 { len / feed } else { 0.0 })
        .sum();

    let travel_time = if travel_feedrate > 0.0 {
        travel_length / travel_feedrate
    } else {
        0.0
    };

    extrusion_time + travel_time
}

// ============================================================================
// G-code Text Post-Processor (CoolingBuffer)
// ============================================================================
// Port of BambuStudio's GCodeEditor::parse_layer_gcode() + write_layer_gcode()
// Architecture: Takes raw G-code text with cooling markers, parses moves,
// applies slowdown via calculate_layer_slowdown(), rewrites speeds and fan.

/// A parsed G-code line for cooling post-processing.
/// Tracks byte offsets into the original G-code string.
/// Reference: GCodeEditor.hpp:38-135
#[derive(Debug, Clone)]
pub(crate) struct CoolingLine {
    line_type: u32,
    line_start: usize,
    line_end: usize,
    length: f32,
    feedrate: f32,
    time: f32,
    time_max: f32,
    slowdown: bool,
    origin_feedrate: f32,
    origin_time_max: f32,
    object_id: i32,
    cooling_node_id: i32,
    outwall_smooth_mark: bool,
    perimeter_index: Option<u16>,
    adjustable_length: f32,
    non_adjustable_length: f32,
    adjustable_time: f32,
    non_adjustable_time: f32,
    adjustable_time_max: f32,
}

impl CoolingLine {
    const TYPE_SET_TOOL: u32 = 1 << 0;
    const TYPE_EXTRUDE_END: u32 = 1 << 1;
    const TYPE_OVERHANG_FAN_START: u32 = 1 << 2;
    const TYPE_OVERHANG_FAN_END: u32 = 1 << 3;
    const TYPE_G0: u32 = 1 << 4;
    const TYPE_G1: u32 = 1 << 5;
    const TYPE_ADJUSTABLE: u32 = 1 << 6;
    const TYPE_EXTERNAL_PERIMETER: u32 = 1 << 7;
    const TYPE_HAS_F: u32 = 1 << 8;
    const TYPE_WIPE: u32 = 1 << 9;
    const TYPE_G4: u32 = 1 << 10;
    const TYPE_G92: u32 = 1 << 11;
    const TYPE_G2: u32 = 1 << 12;
    const TYPE_G3: u32 = 1 << 13;
    const TYPE_FORCE_RESUME_FAN: u32 = 1 << 14;
    const TYPE_SET_FAN_CHANGING_LAYER: u32 = 1 << 15;
    const TYPE_OBJECT_START: u32 = 1 << 16;
    const TYPE_OBJECT_END: u32 = 1 << 17;
    const TYPE_SET_FAN_CHANGING_FILAMENT: u32 = 1 << 18;
    const TYPE_NOT_SET_FAN_CHANGING_FILAMENT: u32 = 1 << 19;
    const TYPE_INTERNAL_PERIMETER: u32 = 1 << 20;
    const TYPE_FIRST_INTERNAL_PERIMETER: u32 = 1 << 21;

    fn new(line_start: usize, line_end: usize) -> Self {
        Self {
            line_type: 0,
            line_start,
            line_end,
            length: 0.0,
            feedrate: 0.0,
            time: 0.0,
            time_max: 0.0,
            slowdown: false,
            origin_feedrate: 0.0,
            origin_time_max: 0.0,
            object_id: -1,
            cooling_node_id: -1,
            outwall_smooth_mark: false,
            perimeter_index: None,
            adjustable_length: 0.0,
            non_adjustable_length: 0.0,
            adjustable_time: 0.0,
            non_adjustable_time: 0.0,
            adjustable_time_max: 0.0,
        }
    }

    fn adjustable(&self) -> bool {
        (self.line_type & Self::TYPE_ADJUSTABLE) != 0 && self.time < self.time_max
    }

    /// Check if this line is adjustable given the additional feature flags.
    /// `additional_flags` is a bitmask: bit 0 = ExternalPerimeters, bit 1 = FirstInternalPerimeters
    fn adjustable_for_features(&self, additional_flags: u32) -> bool {
        if (self.line_type & Self::TYPE_ADJUSTABLE) == 0
            || self.adjustable_time >= self.adjustable_time_max
        {
            return false;
        }
        if (self.line_type & Self::TYPE_EXTERNAL_PERIMETER) != 0 {
            return (additional_flags & 1) != 0; // ExternalPerimeters
        }
        if (self.line_type & Self::TYPE_FIRST_INTERNAL_PERIMETER) != 0 {
            return (additional_flags & 2) != 0; // FirstInternalPerimeters
        }
        true
    }
}

/// Calculate arc length for G2/G3 arc moves.
/// Reference: ArcSegment::calc_arc_length() (GCodeEditor.cpp:239-245)
fn calc_arc_length(start: (f32, f32), end: (f32, f32), center: (f32, f32), is_ccw: bool) -> f32 {
    let radius = ((start.0 - center.0).powi(2) + (start.1 - center.1).powi(2)).sqrt();
    if radius < 1e-10 {
        return 0.0;
    }
    let angle_start = (start.1 - center.1).atan2(start.0 - center.0);
    let angle_end = (end.1 - center.1).atan2(end.0 - center.0);
    let mut angle_swept = if is_ccw {
        angle_end - angle_start
    } else {
        angle_start - angle_end
    };
    if angle_swept < 0.0 {
        angle_swept += 2.0 * std::f32::consts::PI;
    }
    if angle_swept < 1e-10 {
        let dx = end.0 - start.0;
        let dy = end.1 - start.1;
        if dx * dx + dy * dy < 1e-10 {
            angle_swept = 2.0 * std::f32::consts::PI;
        }
    }
    radius * angle_swept
}

/// R936 gate COOLING_LENGTH_PIN (faithful): the length of a move as the pin's
/// G-code editor computes it (fused squares, GCodeEditor.cpp:251-253; arcs by
/// ArcSegment::calc_arc_length, Circle.cpp:479-514).
fn cooling_length_pin() -> bool {
    static G: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *G.get_or_init(|| crate::faithful_gate("COOLING_LENGTH_PIN"))
}

/// Circle.cpp:511-514 `ArcSegment::calc_arc_length` on the editor's Vec3f points with
/// z = 0 (GCodeEditor.cpp:244-248): `calc_arc_radius(start, center) *
/// calc_arc_radian(start, end, center, is_ccw)`. Eigen's `norm()` / `dot()` of a
/// Vec3f are reductions of separately rounded products (no fusion across the
/// reduction functor); the cross product is in double (Circle.cpp:493).
fn arc_segment_calc_arc_length(start: (f32, f32), end: (f32, f32), center: (f32, f32), is_ccw: bool) -> f32 {
    // Circle.cpp:479-501 calc_arc_radian
    let d1 = (center.0 - start.0, center.1 - start.1);
    let d2 = (center.0 - end.0, center.1 - end.1);
    let dd = (d1.0 - d2.0, d1.1 - d2.1);
    let dd_norm = ((dd.0 * dd.0 + dd.1 * dd.1) + 0.0f32 * 0.0f32).sqrt();
    let radian: f32 = if dd_norm < 1e-6 {
        (2.0 * std::f64::consts::PI) as f32
    } else {
        let dot = ((d1.0 * d2.0 + d1.1 * d2.1) + 0.0f32 * 0.0f32) as f64;
        let cross = (d1.0 as f64).mul_add(d2.1 as f64, -((d1.1 as f64) * (d2.0 as f64)));
        let r = cross.atan2(dot) as f32;
        if is_ccw {
            if r < 0.0 { (2.0 * std::f64::consts::PI + r as f64) as f32 } else { r }
        } else if r < 0.0 {
            r.abs()
        } else {
            (2.0 * std::f64::consts::PI - r as f64) as f32
        }
    };
    // Circle.cpp:503-508 calc_arc_radius
    let radius = ((d1.0 * d1.0 + d1.1 * d1.1) + 0.0f32 * 0.0f32).sqrt();
    radius * radian
}

/// Per-extruder data for the G-code post-processor.
/// Full version matching C++ PerExtruderAdjustments (GCodeEditor.hpp:137-414)
pub struct PostProcAdjustments {
    extruder_id: u32,
    cooling_slow_down_enabled: bool,
    lines: Vec<CoolingLine>,
    slow_down_min_speed: f32,
    slow_down_layer_time: f32,
    cooling_slowdown_logic: i32,
    cooling_perimeter_transition_distance: f32,
    n_lines_adjustable: usize,
    time_non_adjustable: f32,
    time_total: f32,
    time_maximum: f32,
    idx_line_begin: usize,
    idx_line_end: usize,
}

impl PostProcAdjustments {
    fn elapsed_time_total(&self) -> f32 {
        self.lines.iter().map(|l| l.time).sum()
    }

    fn maximum_time_after_slowdown_bool(&self, slowdown_external: bool) -> f32 {
        let mut t = 0.0f32;
        for line in &self.lines {
            let adj = (line.line_type & CoolingLine::TYPE_ADJUSTABLE) != 0
                && (slowdown_external
                    || (line.line_type & CoolingLine::TYPE_EXTERNAL_PERIMETER) == 0)
                && line.time < line.time_max;
            if adj {
                if line.time_max == f32::MAX {
                    return f32::MAX;
                }
                t += line.time_max;
            } else {
                t += line.time;
            }
        }
        t
    }

    fn non_adjustable_time_bool(&self, slowdown_external: bool) -> f32 {
        self.lines
            .iter()
            .filter(|l| {
                !((l.line_type & CoolingLine::TYPE_ADJUSTABLE) != 0
                    && (slowdown_external
                        || (l.line_type & CoolingLine::TYPE_EXTERNAL_PERIMETER) == 0)
                    && l.time < l.time_max)
            })
            .map(|l| l.time)
            .sum()
    }

    fn adjustable_time_bool(&self, slowdown_external: bool) -> f32 {
        self.lines
            .iter()
            .filter(|l| {
                (l.line_type & CoolingLine::TYPE_ADJUSTABLE) != 0
                    && (slowdown_external
                        || (l.line_type & CoolingLine::TYPE_EXTERNAL_PERIMETER) == 0)
                    && l.time < l.time_max
            })
            .map(|l| l.time)
            .sum()
    }

    fn slowdown_to_minimum_feedrate_bool(&mut self, slowdown_external: bool) -> f32 {
        let mut time_total = 0.0f32;
        for line in &mut self.lines {
            let adj = (line.line_type & CoolingLine::TYPE_ADJUSTABLE) != 0
                && (slowdown_external
                    || (line.line_type & CoolingLine::TYPE_EXTERNAL_PERIMETER) == 0)
                && line.time < line.time_max;
            if adj {
                line.slowdown = true;
                line.time = line.time_max;
                if line.length > 0.0 {
                    line.feedrate = line.length / line.time;
                }
            }
            time_total += line.time;
        }
        time_total
    }

    fn slow_down_proportional(&mut self, factor: f32, slowdown_external: bool) -> f32 {
        let mut time_total = 0.0f32;
        for line in &mut self.lines {
            let adj = (line.line_type & CoolingLine::TYPE_ADJUSTABLE) != 0
                && (slowdown_external
                    || (line.line_type & CoolingLine::TYPE_EXTERNAL_PERIMETER) == 0)
                && line.time < line.time_max;
            if adj {
                line.slowdown = true;
                line.time = line.time_max.min(line.time * factor);
                line.feedrate = line.length / line.time;
            }
            time_total += line.time;
        }
        time_total
    }

    fn sort_lines_by_decreasing_feedrate(&mut self) {
        // GCodeEditor.hpp:216-225: `std::sort` (libc++, not stable) with
        // `(adj1 == adj2) ? l1.feedrate > l2.feedrate : adj1`. The order of lines
        // with equal keys decides the float summation order of every later sum
        // over the lines (time_non_adjustable, the time stretch, the layer time).
        // The permutation is computed on indices: libc++'s algorithm only
        // compares and moves, so sorting indices gives the same permutation.
        if cooling_layer_time_pin() {
            let mut order: Vec<usize> = (0..self.lines.len()).collect();
            {
                let lines = &self.lines;
                crate::clipper::libcxx_sort(&mut order, |&a, &b| {
                    let l1 = &lines[a];
                    let l2 = &lines[b];
                    let adj1 = l1.adjustable();
                    let adj2 = l2.adjustable();
                    if adj1 == adj2 {
                        l1.feedrate > l2.feedrate
                    } else {
                        adj1
                    }
                });
            }
            let mut old: Vec<Option<CoolingLine>> = std::mem::take(&mut self.lines).into_iter().map(Some).collect();
            self.lines = order.iter().map(|&i| old[i].take().unwrap()).collect();
            self.n_lines_adjustable = self.lines.iter().take_while(|l| l.adjustable()).count();
            let mut t = 0.0f32;
            for l in &self.lines[self.n_lines_adjustable..] {
                t += l.time;
            }
            self.time_non_adjustable = t;
            return;
        }
        self.lines.sort_by(|a, b| {
            let adj_a = a.adjustable();
            let adj_b = b.adjustable();
            if adj_a == adj_b {
                b.feedrate
                    .partial_cmp(&a.feedrate)
                    .unwrap_or(std::cmp::Ordering::Equal)
            } else if adj_a {
                std::cmp::Ordering::Less
            } else {
                std::cmp::Ordering::Greater
            }
        });
        self.n_lines_adjustable = self.lines.iter().take_while(|l| l.adjustable()).count();
        self.time_non_adjustable = self.lines[self.n_lines_adjustable..]
            .iter()
            .map(|l| l.time)
            .sum();
    }

    fn time_stretch_when_slowing_down_to_feedrate(&self, min_feedrate: f32) -> f32 {
        let mut stretch = 0.0f32;
        for i in 0..self.n_lines_adjustable {
            let line = &self.lines[i];
            if line.feedrate > min_feedrate {
                // GCodeEditor.hpp:236: `time_stretch += line.time * (line.feedrate /
                // min_feedrate - 1.f)` is one expression: clang fuses it (fmaf).
                if cooling_layer_time_pin() {
                    stretch = line.time.mul_add(line.feedrate / min_feedrate - 1.0, stretch);
                } else {
                    stretch += line.time * (line.feedrate / min_feedrate - 1.0);
                }
            }
        }
        stretch
    }

    fn time_stretch_when_slowing_down_to_feedrate_features(
        &self,
        min_feedrate: f32,
        additional: u32,
    ) -> f32 {
        let mut stretch = 0.0f32;
        for i in 0..self.n_lines_adjustable {
            let line = &self.lines[i];
            if line.adjustable_for_features(additional) && line.feedrate > min_feedrate {
                // GCodeEditor.hpp:277: fused as above.
                if cooling_layer_time_pin() {
                    stretch = line
                        .adjustable_time
                        .mul_add(line.feedrate / min_feedrate - 1.0, stretch);
                } else {
                    stretch += line.adjustable_time * (line.feedrate / min_feedrate - 1.0);
                }
            }
        }
        stretch
    }

    fn slow_down_to_feedrate(&mut self, min_feedrate: f32) {
        for i in 0..self.n_lines_adjustable {
            let line = &mut self.lines[i];
            if line.feedrate > min_feedrate {
                line.time *= (line.feedrate / min_feedrate).max(1.0);
                line.feedrate = min_feedrate;
                line.slowdown = true;
            }
        }
    }

    fn slow_down_to_feedrate_features(&mut self, min_feedrate: f32, additional: u32) {
        for i in 0..self.n_lines_adjustable {
            let line = &mut self.lines[i];
            if line.adjustable_for_features(additional) && line.feedrate > min_feedrate {
                line.adjustable_time = line.adjustable_length / min_feedrate;
                line.time = line.adjustable_time + line.non_adjustable_time;
                line.feedrate = min_feedrate;
                line.slowdown = true;
            }
        }
    }

    fn slowdown_to_minimum_feedrate(&mut self) {
        for line in &mut self.lines {
            if line.adjustable() {
                line.slowdown = true;
                line.time = line.time_max;
                if line.length > 0.0 {
                    line.feedrate = line.length / line.time;
                }
            }
        }
    }

    fn create_non_adjustable_segments(&mut self, non_adjustable_length: f32) {
        if non_adjustable_length <= 0.0 {
            return;
        }
        let mut accumulated = 0.0f32;
        let sdms = self.slow_down_min_speed;
        for i in (0..self.lines.len()).rev() {
            let line = &mut self.lines[i];
            if (line.line_type & CoolingLine::TYPE_ADJUSTABLE) == 0
                || (line.line_type & CoolingLine::TYPE_EXTRUDE_END) != 0
            {
                accumulated = 0.0;
                continue;
            }
            if line.adjustable_length == 0.0 && line.length > 0.0 {
                line.adjustable_length = line.length;
                line.adjustable_time = line.time;
                line.adjustable_time_max = line.time_max;
            }
            let remaining = non_adjustable_length - accumulated;
            if remaining > 0.0 && line.adjustable_length > 0.0 {
                let convert = line.adjustable_length.min(remaining);
                let ratio = convert / line.adjustable_length;
                line.non_adjustable_length += convert;
                line.non_adjustable_time += line.adjustable_time * ratio;
                line.adjustable_length -= convert;
                line.adjustable_time -= line.adjustable_time * ratio;
                line.adjustable_time_max = if line.adjustable_length > 0.0 && sdms > 0.0 {
                    line.adjustable_length / sdms
                } else {
                    0.0
                };
                accumulated += convert;
            } else {
                accumulated += line.length;
            }
        }
    }
}

/// R936 gate COOLING_LAYER_TIME_PIN (faithful): the layer-time solver of the
/// cooling buffer as the pin computes it (libc++ `std::sort` of the lines,
/// GCodeEditor.hpp:216-225; the fused time-stretch sums, GCodeEditor.hpp:236, 277).
pub(super) fn cooling_layer_time_pin() -> bool {
    static G: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *G.get_or_init(|| crate::faithful_gate("COOLING_LAYER_TIME_PIN"))
}

/// `atof` of the C library on a G-code word: leading white space, then the longest
/// prefix of the form `[+-]digits[.digits][(e|E)[+-]digits]`; 0 when there is none.
fn c_atof(s: &str) -> f64 {
    let b = s.as_bytes();
    let mut i = 0;
    while i < b.len() && (b[i] == b' ' || b[i] == b'\t' || b[i] == b'\n' || b[i] == b'\r' || b[i] == 0x0b || b[i] == 0x0c) {
        i += 1;
    }
    let start = i;
    if i < b.len() && (b[i] == b'+' || b[i] == b'-') {
        i += 1;
    }
    let digits0 = i;
    while i < b.len() && b[i].is_ascii_digit() {
        i += 1;
    }
    let mut ndig = i - digits0;
    if i < b.len() && b[i] == b'.' {
        i += 1;
        let f0 = i;
        while i < b.len() && b[i].is_ascii_digit() {
            i += 1;
        }
        ndig += i - f0;
    }
    if ndig == 0 {
        return 0.0;
    }
    let mut end = i;
    if i < b.len() && (b[i] == b'e' || b[i] == b'E') {
        let mut j = i + 1;
        if j < b.len() && (b[j] == b'+' || b[j] == b'-') {
            j += 1;
        }
        let e0 = j;
        while j < b.len() && b[j].is_ascii_digit() {
            j += 1;
        }
        if j > e0 {
            end = j;
        }
    }
    let t = &s[start..end];
    let t = t.strip_prefix('+').unwrap_or(t);
    let t = if t.starts_with('.') { format!("0{t}") } else if t.starts_with("-.") { format!("-0{}", &t[1..]) } else { t.to_string() };
    t.trim_end_matches('.').parse::<f64>().unwrap_or(0.0)
}

/// Parse a G-code axis value: given "X123.456 Y..." and axis 'X', returns 123.456
/// R226 gate for the faithful fan-interpolation floor (see GCodeEditor.cpp:430).
fn zsmooth_fan_floor() -> bool {
    static G: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *G.get_or_init(|| crate::faithful_gate("ZSMOOTH_FAITHFUL"))
}

fn parse_axis(line: &str, axis: char) -> Option<f32> {
    let bytes = line.as_bytes();
    let axis_byte = axis as u8;
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == axis_byte {
            i += 1;
            let start = i;
            while i < bytes.len()
                && (bytes[i] == b'-' || bytes[i] == b'.' || bytes[i].is_ascii_digit())
            {
                i += 1;
            }
            if start < i {
                return line[start..i].parse().ok();
            }
        }
        i += 1;
    }
    None
}

/// Fan speed format for G-code output.
fn format_set_fan(fan_speed: i32) -> String {
    if crate::faithful_gate("ZSMOOTH_FAITHFUL") {
        // GCodeWriter::set_fan (GCodeWriter.cpp:862-894), default flavor:
        // speed==0 -> "M106 S0"; else "M106 S" << 255.0*speed/100.0 (ostream
        // %g -> fractional, e.g. 79% -> 201.45).
        if fan_speed <= 0 {
            return "M106 S0\n".to_string();
        }
        let s = 255.0f64 * fan_speed as f64 / 100.0;
        let mut t = format!("{:.6}", s);
        if t.contains('.') {
            t = t.trim_end_matches('0').trim_end_matches('.').to_string();
        }
        return format!("M106 S{}\n", t);
    }
    if fan_speed > 0 {
        let s_val = ((fan_speed as f32) * 255.0 / 100.0).round() as i32;
        format!("M106 S{}\n", s_val.min(255).max(0))
    } else {
        "M107\n".to_string()
    }
}

/// Format M106 P2 Sxxx for additional (auxiliary) fan.
/// GCodeWriter.cpp:907 — `(int)(255.0 * speed / 100.0)`, a TRUNCATION. R647:
/// this rounded instead, so the first configured value that lands on a .5
/// boundary diverged (70% → 178.5: C++ 178, ours 179).
fn format_set_additional_fan(fan_speed: i32) -> String {
    let s_val = (255.0 * fan_speed as f64 / 100.0) as i32;
    format!("M106 P2 S{}\n", s_val.min(255).max(0))
}

/// Fan set type, matching C++ SetFanType enum.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SetFanType {
    ChangingLayer,
    ChangingFilament,
    ImmediatelyApply,
}

/// Stateful G-code editor for cooling post-processing.
/// Accumulates support layer G-code and processes on flush.
/// Reference: GCodeEditor class (GCodeEditor.hpp:424-481)
pub struct GCodeEditorState {
    /// Accumulated G-code from non-flushed layers (support layers)
    pub m_gcode: String,
    /// Current position: X, Y, Z, E, F, I, J
    pub m_current_pos: [f32; 7],
    /// Current known fan speed or -1 if not known yet
    pub m_fan_speed: i32,
    /// Current additional (auxiliary) fan speed or -1
    pub m_additional_fan_speed: i32,
    /// Cached current fan speed for overhang logic
    pub m_current_fan_speed: i32,
    /// Current extruder index
    pub m_current_extruder: u32,
    /// Parse-phase extruder tracker
    pub m_parse_gcode_extruder: u32,
    /// Flag: fan speed needs to be emitted at layer change marker
    pub m_set_fan_changing_layer: bool,
    /// Flag: additional fan speed needs to be emitted at layer change
    pub m_set_addition_fan_changing_layer: bool,
    /// Flag: fan setting for filament change is active
    pub m_set_fan_changing_filament_start: bool,
}

impl Default for GCodeEditorState {
    fn default() -> Self {
        Self {
            m_gcode: String::new(),
            m_current_pos: [0.0; 7],
            m_fan_speed: -1,
            m_additional_fan_speed: -1,
            m_current_fan_speed: -1,
            m_current_extruder: 0,
            m_parse_gcode_extruder: 0,
            m_set_fan_changing_layer: false,
            m_set_addition_fan_changing_layer: false,
            m_set_fan_changing_filament_start: true,
        }
    }
}

impl GCodeEditorState {
    pub fn new() -> Self {
        Self::default()
    }

    /// Reset position state.
    /// Reference: GCodeEditor::reset()
    pub fn reset(&mut self, position: [f32; 3], default_feedrate: f32) {
        self.m_current_pos = [
            position[0],
            position[1],
            position[2],
            0.0,
            default_feedrate,
            0.0,
            0.0,
        ];
        self.m_fan_speed = -1;
        self.m_additional_fan_speed = -1;
        self.m_current_fan_speed = -1;
    }

    /// Accumulate or flush layer G-code.
    /// Reference: GCodeEditor::process_layer() (GCodeEditor.cpp:71-95)
    ///
    /// When `flush` is false, just accumulates the gcode for later.
    /// When `flush` is true, processes all accumulated + current gcode.
    pub fn process_layer(
        &mut self,
        gcode: &str,
        layer_id: usize,
        extruder_configs: &[PerExtruderCoolingConfig],
        cooling_logic_proportional: bool,
        auxiliary_fan: bool,
        toolchange_prefix: &str,
        use_relative_e: bool,
        object_label: &[i32],
        flush: bool,
        spiral_vase: bool,
    ) -> String {
        // Accumulate
        if self.m_gcode.is_empty() {
            self.m_gcode = gcode.to_string();
        } else {
            self.m_gcode.push_str(gcode);
        }

        if !flush {
            return String::new();
        }

        // Flush: process accumulated gcode
        let full_gcode = std::mem::take(&mut self.m_gcode);

        // Parse into per-extruder adjustments
        let (per_extruder_adjustments, not_set_additional_fan) = self.parse_layer_gcode(
            &full_gcode,
            extruder_configs,
            toolchange_prefix,
            use_relative_e,
            object_label,
            spiral_vase,
            layer_id > 0,
        );

        // Calculate slowdown
        let mut adjustments = per_extruder_adjustments;
        let layer_time =
            cooling_buffer::CoolingBuffer { m_cooling_logic_proportional: cooling_logic_proportional }
                .calculate_layer_slowdown(&mut adjustments);

        // Write output
        self.write_layer_gcode(
            &full_gcode,
            not_set_additional_fan,
            layer_id,
            layer_time,
            &adjustments,
            extruder_configs,
            auxiliary_fan,
            toolchange_prefix,
        )
    }

    /// Two-phase variant, phase 1 (GCode.cpp:3396-3417 pipeline 1: parse →
    /// calculate_layer_slowdown, NO write). Used by the z-direction outwall
    /// smoothing path: all layers are parsed first, the SmoothCalculator runs
    /// over the collected wall nodes, then `write_parsed_layer` rewrites each
    /// layer with the (possibly smoothing-clamped) feedrates.
    #[allow(clippy::too_many_arguments)]
    pub fn process_layer_parse_only(
        &mut self,
        gcode: &str,
        layer_id: usize,
        extruder_configs: &[PerExtruderCoolingConfig],
        cooling_logic_proportional: bool,
        toolchange_prefix: &str,
        use_relative_e: bool,
        object_label: &[i32],
        spiral_vase: bool,
    ) -> ParsedLayer {
        let full_gcode = gcode.to_string();
        // COOLPROBE_TEXT=<layer_id> (diagnostics only): the layer's G-code as the
        // cooling buffer reads it, before the slow-down, to stderr.
        if crate::probe_enabled("COOLPROBE_TEXT") {
            if crate::env_f64("COOLPROBE_TEXT").map(|v| v as usize) == Some(layer_id as usize) {
                for l in full_gcode.lines() {
                    eprintln!("CPTEXT {}", l);
                }
            }
        }
        let (per_extruder_adjustments, not_set_additional_fan) = self.parse_layer_gcode(
            &full_gcode,
            extruder_configs,
            toolchange_prefix,
            use_relative_e,
            object_label,
            spiral_vase,
            layer_id > 0,
        );
        let mut adjustments = per_extruder_adjustments;
        let layer_time =
            cooling_buffer::CoolingBuffer { m_cooling_logic_proportional: cooling_logic_proportional }
                .calculate_layer_slowdown(&mut adjustments);
        ParsedLayer {
            gcode: full_gcode,
            adjustments,
            not_set_additional_fan,
            layer_time,
            layer_id,
        }
    }

    /// Two-phase variant, phase 2 (GCode.cpp write_gocde filter).
    pub fn write_parsed_layer(
        &mut self,
        parsed: &ParsedLayer,
        extruder_configs: &[PerExtruderCoolingConfig],
        auxiliary_fan: bool,
        toolchange_prefix: &str,
    ) -> String {
        self.write_layer_gcode(
            &parsed.gcode,
            parsed.not_set_additional_fan,
            parsed.layer_id,
            parsed.layer_time,
            &parsed.adjustments,
            extruder_configs,
            auxiliary_fan,
            toolchange_prefix,
        )
    }

    /// Parse layer G-code into per-extruder CoolingLine vectors.
    /// Reference: GCodeEditor::parse_layer_gcode() (GCodeEditor.cpp:100-349)
    fn parse_layer_gcode(
        &mut self,
        gcode: &str,
        extruder_configs: &[PerExtruderCoolingConfig],
        toolchange_prefix: &str,
        use_relative_e: bool,
        _object_label: &[i32],
        _spiral_vase: bool,
        _join_z_smooth: bool,
    ) -> (Vec<PostProcAdjustments>, bool) {
        let num_extruders = extruder_configs.len().max(1);
        // BambuStudio CoolingBuffer: first layer (layer_id == 0) skips speed slowdown.
        // _join_z_smooth = layer_id > 0; when false we are on the first layer.
        // R1026 COOLING_FIRST_LAYER_SLOWDOWN_PIN (faithful): GCodeEditor.cpp:117 takes
        // `cooling_slow_down_enabled` from slow_down_for_layer_cooling on every layer;
        // `join_z_smooth` (layer_id > 0, GCodeEditor.cpp:94) only keeps the first layer's
        // outer walls out of the z smoothing (GCodeEditor.cpp:227). A first layer shorter
        // than slow_down_layer_time is slowed like any other (`G1 F1234` on a 6 x 6 mm
        // pillar where the port left `G1 F3000`). `=0`: no slowdown on the first layer.
        let is_first_layer =
            !_join_z_smooth && !crate::faithful_gate("COOLING_FIRST_LAYER_SLOWDOWN_PIN");
        let mut per_extruder_adjustments: Vec<PostProcAdjustments> = (0..num_extruders)
            .map(|i| {
                let cfg = &extruder_configs[i.min(extruder_configs.len() - 1)];
                PostProcAdjustments {
                    extruder_id: i as u32,
                    // First layer: disable slowdown so initial_layer_speed is preserved.
                    cooling_slow_down_enabled: if is_first_layer {
                        false
                    } else {
                        cfg.slow_down_for_layer_cooling
                    },
                    lines: Vec::new(),
                    slow_down_min_speed: cfg.slow_down_min_speed,
                    slow_down_layer_time: cfg.slow_down_layer_time,
                    cooling_slowdown_logic: cfg.cooling_slowdown_logic,
                    cooling_perimeter_transition_distance: cfg
                        .cooling_perimeter_transition_distance,
                    n_lines_adjustable: 0,
                    time_non_adjustable: 0.0,
                    time_total: 0.0,
                    time_maximum: 0.0,
                    idx_line_begin: 0,
                    idx_line_end: 0,
                }
            })
            .collect();

        let mut not_set_additional_fan = false;
        let mut current_extruder = self.m_parse_gcode_extruder as usize;
        if current_extruder >= num_extruders {
            current_extruder = 0;
        }
        let mut adj_idx = current_extruder.min(num_extruders - 1);
        let mut active_speed_modifier: Option<usize> = None;
        let mut not_join_cooling = false;
        // GCodeEditor.cpp:133-140 — outwall smooth-mark state
        let mut object_id: i32 = -1;
        let mut cooling_node_id: i32 = -1;
        let current_pos = &mut self.m_current_pos;

        let bytes = gcode.as_bytes();
        let mut line_start_off = 0usize;

        while line_start_off < bytes.len() {
            let mut line_end_off = line_start_off;
            while line_end_off < bytes.len() && bytes[line_end_off] != b'\n' {
                line_end_off += 1;
            }
            let sline_end = line_end_off;
            if line_end_off < bytes.len() {
                line_end_off += 1; // include \n
            }

            let sline = &gcode[line_start_off..sline_end];
            let mut cl = CoolingLine::new(line_start_off, line_end_off);

            // Identify line type
            if sline.starts_with("G0 ") {
                cl.line_type = CoolingLine::TYPE_G0;
            } else if sline.starts_with("G1 ") {
                cl.line_type = CoolingLine::TYPE_G1;
            } else if sline.starts_with("G92 ") {
                cl.line_type = CoolingLine::TYPE_G92;
            } else if sline.starts_with("G2 ") {
                cl.line_type = CoolingLine::TYPE_G2;
            } else if sline.starts_with("G3 ") {
                cl.line_type = CoolingLine::TYPE_G3;
            } else if sline.starts_with("; OBJECT_ID: ") {
                // GCodeEditor.cpp:163-166
                object_id = sline["; OBJECT_ID: ".len()..].trim().parse().unwrap_or(-1);
            } else if sline.starts_with("; COOLING_NODE: ") {
                // GCodeEditor.cpp:166-169
                cooling_node_id = sline["; COOLING_NODE: ".len()..]
                    .trim()
                    .parse()
                    .unwrap_or(-1);
            } else if sline.contains(";not reset fan") {
                not_set_additional_fan = true;
            }

            if cl.line_type != 0 {
                // Parse axis values: X, Y, Z, E, F, I, J
                let mut new_pos = *current_pos;
                if let Some(x) = parse_axis(sline, 'X') {
                    new_pos[0] = x;
                }
                if let Some(y) = parse_axis(sline, 'Y') {
                    new_pos[1] = y;
                }
                if let Some(z) = parse_axis(sline, 'Z') {
                    new_pos[2] = z;
                }
                if let Some(e) = parse_axis(sline, 'E') {
                    new_pos[3] = e;
                }
                if let Some(f) = parse_axis(sline, 'F') {
                    new_pos[4] = f / 60.0; // mm/min to mm/s
                    if (cl.line_type & CoolingLine::TYPE_G92) == 0 {
                        cl.line_type |= CoolingLine::TYPE_HAS_F;
                    }
                }
                // I and J are relative offsets from current position to arc center
                // Reference: GCodeEditor.cpp:186-199
                if let Some(i_val) = parse_axis(sline, 'I') {
                    new_pos[5] = current_pos[0] + i_val;
                }
                if let Some(j_val) = parse_axis(sline, 'J') {
                    new_pos[6] = current_pos[1] + j_val;
                }

                let is_external = sline.contains(";_EXTERNAL_PERIMETER");
                let is_wipe = sline.contains(";_WIPE");

                if is_wipe {
                    cl.line_type |= CoolingLine::TYPE_WIPE;
                }

                let is_new_speed_modifier =
                    sline.contains(";_EXTRUDE_SET_SPEED") && !is_wipe && !not_join_cooling;
                if is_new_speed_modifier {
                    cl.line_type |= CoolingLine::TYPE_ADJUSTABLE;
                    active_speed_modifier = Some(per_extruder_adjustments[adj_idx].lines.len());
                }

                if is_external {
                    cl.line_type |= CoolingLine::TYPE_EXTERNAL_PERIMETER;
                    // Don't slowdown external perimeters if config says so
                    let ecfg = &extruder_configs[adj_idx.min(extruder_configs.len() - 1)];
                    if ecfg.no_slow_down_for_cooling_on_outwalls {
                        cl.line_type &= !CoolingLine::TYPE_ADJUSTABLE;
                    }
                    // GCodeEditor.cpp:222-227 mark_node_pos + :44-52
                    // record_wall_lines — native records line_idx and stamps the
                    // SAME line on the next iteration; collapsed to a direct set.
                    if (cl.line_type & CoolingLine::TYPE_ADJUSTABLE) != 0
                        && _join_z_smooth
                        && !_spiral_vase
                        && cooling_node_id != -1
                    {
                        if let Some(object_idx) =
                            _object_label.iter().position(|&l| l == object_id)
                        {
                            cl.outwall_smooth_mark = true;
                            cl.object_id = object_idx as i32;
                            cl.cooling_node_id = cooling_node_id;
                        }
                    }
                }

                // Check for internal perimeter markers (ConsistentSurface)
                if sline.contains(";_INTERNAL_PERIMETER") {
                    cl.line_type |= CoolingLine::TYPE_INTERNAL_PERIMETER;
                }
                if sline.contains(";_FIRST_INTERNAL_PERIMETER") {
                    cl.line_type |= CoolingLine::TYPE_FIRST_INTERNAL_PERIMETER;
                }

                if (cl.line_type & CoolingLine::TYPE_G92) == 0 {
                    // G0/G1/G2/G3: Calculate duration
                    if use_relative_e {
                        current_pos[3] = 0.0;
                    }

                    let dif = [
                        new_pos[0] - current_pos[0],
                        new_pos[1] - current_pos[1],
                        new_pos[2] - current_pos[2],
                        new_pos[3] - current_pos[3],
                    ];

                    // Arc length for G2/G3, chord for G0/G1
                    let dxy2 = if (cl.line_type & CoolingLine::TYPE_G2) != 0
                        || (cl.line_type & CoolingLine::TYPE_G3) != 0
                    {
                        let start = (current_pos[0], current_pos[1]);
                        let end = (new_pos[0], new_pos[1]);
                        let center = (new_pos[5], new_pos[6]);
                        let is_ccw = (cl.line_type & CoolingLine::TYPE_G3) != 0;
                        let arc_len = if cooling_length_pin() {
                            arc_segment_calc_arc_length(start, end, center, is_ccw)
                        } else {
                            calc_arc_length(start, end, center, is_ccw)
                        };
                        arc_len * arc_len
                    } else if cooling_length_pin() {
                        // GCodeEditor.cpp:251 `dif[0] * dif[0] + dif[1] * dif[1]`: one
                        // expression, the left product fused into the add.
                        dif[0].mul_add(dif[0], dif[1] * dif[1])
                    } else {
                        dif[0] * dif[0] + dif[1] * dif[1]
                    };

                    // GCodeEditor.cpp:253 `dxy2 + dif[2] * dif[2]`, fused likewise.
                    let dxyz2 = if cooling_length_pin() {
                        dif[2].mul_add(dif[2], dxy2)
                    } else {
                        dxy2 + dif[2] * dif[2]
                    };

                    if dxyz2 > 0.0 {
                        cl.length = dxyz2.sqrt();
                    } else if dif[3].abs() > 0.0 {
                        cl.length = dif[3].abs();
                    }

                    cl.feedrate = new_pos[4];
                    cl.origin_feedrate = new_pos[4];

                    if cl.length > 0.0 && cl.feedrate > 0.0 {
                        cl.time = cl.length / cl.feedrate;
                    }
                    if cl.feedrate == 0.0 {
                        cl.time = 0.0;
                    }

                    let adj = &per_extruder_adjustments[adj_idx];
                    cl.time_max = cl.time;
                    if (cl.line_type & CoolingLine::TYPE_ADJUSTABLE) != 0
                        || active_speed_modifier.is_some()
                    {
                        cl.time_max = if adj.slow_down_min_speed == 0.0 {
                            f32::MAX
                        } else {
                            cl.time.max(cl.length / adj.slow_down_min_speed)
                        };
                    }
                    cl.origin_time_max = cl.time_max;

                    // Merge into active speed modifier if inside adjustable block
                    if !is_new_speed_modifier {
                        if let Some(sm_local_idx) = active_speed_modifier {
                            let lines = &mut per_extruder_adjustments[adj_idx].lines;
                            if sm_local_idx < lines.len()
                                && (cl.line_type
                                    & (CoolingLine::TYPE_G1
                                        | CoolingLine::TYPE_G2
                                        | CoolingLine::TYPE_G3))
                                    != 0
                            {
                                let sm = &mut lines[sm_local_idx];
                                sm.length += cl.length;
                                sm.time += cl.time;
                                if sm.time_max != f32::MAX {
                                    if cl.time_max == f32::MAX {
                                        sm.time_max = f32::MAX;
                                    } else {
                                        sm.time_max += cl.time_max;
                                    }
                                    sm.origin_time_max = sm.time_max;
                                }
                                cl.line_type = 0;
                            }
                        }
                    }
                }
                *current_pos = new_pos;
            } else if sline.starts_with("; Slow Down Start") {
                not_join_cooling = true;
            } else if sline.starts_with("; Slow Down End") {
                not_join_cooling = false;
            } else if sline.starts_with(";_EXTRUDE_END") {
                cl.line_type = CoolingLine::TYPE_EXTRUDE_END;
                active_speed_modifier = None;
            } else if sline.starts_with(toolchange_prefix) && !toolchange_prefix.is_empty() {
                // Tool change line
                if let Ok(new_ext) = sline[toolchange_prefix.len()..].trim().parse::<u32>() {
                    if (new_ext as usize) < num_extruders && new_ext as usize != current_extruder {
                        cl.line_type = CoolingLine::TYPE_SET_TOOL;
                        current_extruder = new_ext as usize;
                        adj_idx = current_extruder;
                    }
                }
            } else if sline.starts_with(";_OVERHANG_FAN_START") {
                cl.line_type = CoolingLine::TYPE_OVERHANG_FAN_START;
            } else if sline.starts_with(";_OVERHANG_FAN_END") {
                cl.line_type = CoolingLine::TYPE_OVERHANG_FAN_END;
            } else if sline.starts_with("G4 ") {
                cl.line_type = CoolingLine::TYPE_G4;
                if cooling_layer_time_pin() {
                    // GCodeEditor.cpp:330-337: `pos_S = sline.find('S', 3)`, and
                    // `(pos_S > 0) ? atof(sline.c_str() + pos_S + 1) : ...` is true
                    // for npos too, where `npos + 1` wraps to the start of the line:
                    // atof("G4 ...") is 0. So the P branch is never taken and a G4
                    // without an S waits 0 s. float(atof(..)) of the rest of the line.
                    let t = match sline.get(3..).and_then(|r| r.find('S')) {
                        Some(k) => c_atof(&sline[3 + k + 1..]) as f32,
                        None => c_atof(sline) as f32,
                    };
                    cl.time = t;
                    cl.time_max = t;
                } else if let Some(s) = parse_axis(sline, 'S') {
                    cl.time = s;
                    cl.time_max = s;
                } else if let Some(p) = parse_axis(sline, 'P') {
                    cl.time = p * 0.001;
                    cl.time_max = p * 0.001;
                }
                cl.origin_time_max = cl.time_max;
            } else if sline.starts_with(";_FORCE_RESUME_FAN_SPEED") {
                cl.line_type = CoolingLine::TYPE_FORCE_RESUME_FAN;
            } else if sline.starts_with(";_SET_FAN_SPEED_CHANGING_LAYER") {
                cl.line_type = CoolingLine::TYPE_SET_FAN_CHANGING_LAYER;
            } else if sline.starts_with("M624") {
                cl.line_type = CoolingLine::TYPE_OBJECT_START;
            } else if sline.starts_with("M625") {
                cl.line_type = CoolingLine::TYPE_OBJECT_END;
            } else if sline.contains(";set fan changing filament") {
                cl.line_type = CoolingLine::TYPE_SET_FAN_CHANGING_FILAMENT;
            } else if sline.contains(";not set fan changing filament") {
                cl.line_type = CoolingLine::TYPE_NOT_SET_FAN_CHANGING_FILAMENT;
            }

            if cl.line_type != 0 {
                let is_speed_mod = (cl.line_type & CoolingLine::TYPE_ADJUSTABLE) != 0
                    && (cl.line_type
                        & (CoolingLine::TYPE_G0
                            | CoolingLine::TYPE_G1
                            | CoolingLine::TYPE_G2
                            | CoolingLine::TYPE_G3))
                        != 0;
                per_extruder_adjustments[adj_idx].lines.push(cl);
                if is_speed_mod {
                    active_speed_modifier = Some(per_extruder_adjustments[adj_idx].lines.len() - 1);
                }
            }

            line_start_off = line_end_off;
        }

        self.m_parse_gcode_extruder = current_extruder as u32;
        (per_extruder_adjustments, not_set_additional_fan)
    }

    /// Write the output G-code with adjusted feedrates and fan commands.
    /// Reference: GCodeEditor::write_layer_gcode() (GCodeEditor.cpp:352-642)
    fn write_layer_gcode(
        &mut self,
        gcode: &str,
        not_set_additional_fan: bool,
        layer_id: usize,
        layer_time: f32,
        per_extruder_adjustments: &[PostProcAdjustments],
        extruder_configs: &[PerExtruderCoolingConfig],
        auxiliary_fan: bool,
        toolchange_prefix: &str,
    ) -> String {
        if gcode.is_empty() {
            return String::new();
        }

        // Flatten and sort all lines by position
        let mut all_lines: Vec<&CoolingLine> = Vec::new();
        for adj in per_extruder_adjustments {
            for line in &adj.lines {
                all_lines.push(line);
            }
        }
        all_lines.sort_by_key(|l| l.line_start);

        let mut new_gcode = String::with_capacity(gcode.len() * 2);
        let mut overhang_fan_control = false;
        let mut overhang_fan_speed = 0i32;
        let mut pre_start_overhang_fan_time = 0.0f32;

        // change_extruder_set_fan lambda equivalent
        // Reference: GCodeEditor.cpp:393-460
        let compute_fan =
            |state: &mut GCodeEditorState,
             set_type: SetFanType,
             new_gcode: &mut String,
             overhang_fan_control: &mut bool,
             overhang_fan_speed: &mut i32,
             pre_start_overhang_fan_time: &mut f32,
             not_set_additional_fan: bool,
             auxiliary_fan: bool,
             extruder_configs: &[PerExtruderCoolingConfig]| {
                let ext = state.m_current_extruder as usize;
                let cfg = &extruder_configs[ext.min(extruder_configs.len() - 1)];

                let fan_min_speed = cfg.fan_min_speed;
                let mut fan_speed_new = if cfg.reduce_fan_stop_start_freq {
                    fan_min_speed
                } else {
                    0
                };
                let mut additional_fan_speed_new = cfg.additional_cooling_fan_speed;
                let mut close_fan_first = cfg.close_fan_the_first_x_layers;
                let full_fan_speed_layer = cfg.full_fan_speed_layer;

                if close_fan_first <= 0 && full_fan_speed_layer > 0 {
                    close_fan_first = 1;
                }

                if (layer_id as i32) >= close_fan_first {
                    let fan_max_speed = cfg.fan_max_speed;
                    let slow_down_lt = cfg.slow_down_layer_time;
                    let fan_cooling_lt = cfg.fan_cooling_layer_time;

                    if layer_time < slow_down_lt {
                        fan_speed_new = fan_max_speed;
                    } else if layer_time < fan_cooling_lt {
                        if zsmooth_fan_floor() {
                            // R226: native is `int(floor(t*min + (1-t)*max) + 0.5)`
                            // (GCodeEditor.cpp:430) — the +0.5 is DEAD after
                            // floor(): floor yields an integer, +0.5 truncates
                            // back. Effective op = floor, not round (79.9 → 79;
                            // rust's round gave 80 → the 1272× S201.45-vs-S204
                            // duty class). t is float math widened to double.
                            let t = ((layer_time - slow_down_lt)
                                / (fan_cooling_lt - slow_down_lt))
                                as f64;
                            fan_speed_new = (t * fan_min_speed as f64
                                + (1.0 - t) * fan_max_speed as f64)
                                .floor() as i32;
                        } else {
                            let t =
                                (layer_time - slow_down_lt) / (fan_cooling_lt - slow_down_lt);
                            fan_speed_new = (t * fan_min_speed as f32
                                + (1.0 - t) * fan_max_speed as f32
                                + 0.5) as i32;
                        }
                    }

                    *overhang_fan_speed = cfg.overhang_fan_speed;

                    if (layer_id as i32) >= close_fan_first
                        && (layer_id as i32 + 1) < full_fan_speed_layer
                    {
                        let factor = (layer_id as i32 + 1 - close_fan_first) as f32
                            / (full_fan_speed_layer - close_fan_first) as f32;
                        fan_speed_new =
                            (fan_speed_new as f32 * factor + 0.5).clamp(0.0, 255.0) as i32;
                        *overhang_fan_speed =
                            (*overhang_fan_speed as f32 * factor + 0.5).clamp(0.0, 255.0) as i32;
                    }

                    *overhang_fan_control = *overhang_fan_speed > fan_speed_new;
                } else {
                    *overhang_fan_control = false;
                    *overhang_fan_speed = 0;
                    fan_speed_new = 0;
                    additional_fan_speed_new = cfg.first_x_layer_fan_speed;
                }

                if std::env::var("FANDBG").is_ok() && layer_id < 6 {
                    eprintln!(
                        "FANDBG l={} lt={:.2} min={} max={} cool_lt={} slow_lt={} close={} new={}",
                        layer_id, layer_time, cfg.fan_min_speed, cfg.fan_max_speed,
                        cfg.fan_cooling_layer_time, cfg.slow_down_layer_time,
                        close_fan_first, fan_speed_new
                    );
                }
                if fan_speed_new != state.m_fan_speed {
                    state.m_fan_speed = fan_speed_new;
                    state.m_current_fan_speed = fan_speed_new;
                    match set_type {
                        SetFanType::ImmediatelyApply => {
                            new_gcode.push_str(&format_set_fan(state.m_fan_speed));
                        }
                        SetFanType::ChangingLayer => {
                            state.m_set_fan_changing_layer = true;
                        }
                        SetFanType::ChangingFilament => {}
                    }
                }

                if additional_fan_speed_new != state.m_additional_fan_speed {
                    state.m_additional_fan_speed = additional_fan_speed_new;
                    match set_type {
                        SetFanType::ImmediatelyApply
                            if state.m_set_fan_changing_filament_start && auxiliary_fan =>
                        {
                            new_gcode
                                .push_str(&format_set_additional_fan(state.m_additional_fan_speed));
                        }
                        SetFanType::ChangingLayer if !not_set_additional_fan => {
                            state.m_set_addition_fan_changing_layer = true;
                        }
                        _ => {}
                    }
                }

                *pre_start_overhang_fan_time = if *overhang_fan_control {
                    cfg.pre_start_fan_time
                } else {
                    0.0
                };
            };

        let mut current_feedrate = 0i32;
        self.m_set_fan_changing_layer = false;
        self.m_set_addition_fan_changing_layer = false;

        // Initial fan calculation
        compute_fan(
            self,
            SetFanType::ChangingLayer,
            &mut new_gcode,
            &mut overhang_fan_control,
            &mut overhang_fan_speed,
            &mut pre_start_overhang_fan_time,
            not_set_additional_fan,
            auxiliary_fan,
            extruder_configs,
        );

        // Overhang fan pre-start lookahead
        // Reference: GCodeEditor.cpp:469-494
        let mut cumulative_time = 0.0f32;
        let mut search_time = 0.0f32;
        let mut j = 0usize;

        let mut pos = 0usize;

        for i in 0..all_lines.len() {
            let line = all_lines[i];

            // Pre-start fan lookahead
            if pre_start_overhang_fan_time > 0.0 && overhang_fan_speed > self.m_fan_speed {
                cumulative_time += line.time;
                if j < i {
                    j = i;
                }
                if search_time < cumulative_time {
                    search_time = cumulative_time;
                }

                while search_time - cumulative_time < pre_start_overhang_fan_time
                    && j < all_lines.len()
                    && overhang_fan_control
                    && self.m_current_fan_speed < overhang_fan_speed
                {
                    let line_iter = all_lines[j];
                    if (line_iter.line_type & CoolingLine::TYPE_FORCE_RESUME_FAN) != 0 {
                        break;
                    }
                    search_time += line_iter.time;
                    if (line_iter.line_type & CoolingLine::TYPE_OVERHANG_FAN_START) != 0 {
                        self.m_current_fan_speed = overhang_fan_speed;
                        new_gcode.push_str(&format_set_fan(overhang_fan_speed));
                        break;
                    }
                    j += 1;
                }
            }

            let line_start_bytes = &gcode[line.line_start..line.line_end];

            // Append text between parsed lines
            if line.line_start > pos {
                new_gcode.push_str(&gcode[pos..line.line_start]);
            }

            if (line.line_type & CoolingLine::TYPE_SET_FAN_CHANGING_FILAMENT) != 0 {
                self.m_set_fan_changing_filament_start = true;
            } else if (line.line_type & CoolingLine::TYPE_NOT_SET_FAN_CHANGING_FILAMENT) != 0 {
                self.m_set_fan_changing_filament_start = false;
            } else if (line.line_type & CoolingLine::TYPE_SET_TOOL) != 0 {
                // Tool change
                let sline = &gcode[line.line_start..line.line_end];
                if let Ok(new_ext) = sline
                    .trim_start_matches(toolchange_prefix)
                    .trim()
                    .parse::<u32>()
                {
                    if new_ext != self.m_current_extruder {
                        self.m_current_extruder = new_ext;
                        compute_fan(
                            self,
                            SetFanType::ChangingFilament,
                            &mut new_gcode,
                            &mut overhang_fan_control,
                            &mut overhang_fan_speed,
                            &mut pre_start_overhang_fan_time,
                            not_set_additional_fan,
                            auxiliary_fan,
                            extruder_configs,
                        );
                        cumulative_time = 0.0;
                        search_time = 0.0;
                    }
                }
                new_gcode.push_str(line_start_bytes);
            } else if (line.line_type & CoolingLine::TYPE_OVERHANG_FAN_START) != 0 {
                if overhang_fan_control && self.m_current_fan_speed < overhang_fan_speed {
                    self.m_current_fan_speed = overhang_fan_speed;
                    new_gcode.push_str(&format_set_fan(overhang_fan_speed));
                }
            } else if (line.line_type & CoolingLine::TYPE_OVERHANG_FAN_END) != 0 {
                if overhang_fan_control {
                    self.m_current_fan_speed = self.m_fan_speed;
                    new_gcode.push_str(&format_set_fan(self.m_fan_speed));
                }
            } else if (line.line_type & CoolingLine::TYPE_FORCE_RESUME_FAN) != 0 {
                if self.m_current_fan_speed != -1 {
                    new_gcode.push_str(&format_set_fan(self.m_current_fan_speed));
                }
                if self.m_additional_fan_speed != -1
                    && self.m_set_fan_changing_filament_start
                    && auxiliary_fan
                {
                    new_gcode.push_str(&format_set_additional_fan(self.m_additional_fan_speed));
                }
            } else if (line.line_type & CoolingLine::TYPE_SET_FAN_CHANGING_LAYER) != 0 {
                if self.m_current_fan_speed != -1 && self.m_set_fan_changing_layer {
                    new_gcode.push_str(&format_set_fan(self.m_current_fan_speed));
                    self.m_set_fan_changing_layer = false;
                }
                if self.m_additional_fan_speed != -1
                    && self.m_set_addition_fan_changing_layer
                    && auxiliary_fan
                {
                    new_gcode.push_str(&format_set_additional_fan(self.m_additional_fan_speed));
                    self.m_set_addition_fan_changing_layer = false;
                }
            } else if (line.line_type & CoolingLine::TYPE_EXTRUDE_END) != 0 {
                // Strip marker
            } else if (line.line_type
                & (CoolingLine::TYPE_ADJUSTABLE
                    | CoolingLine::TYPE_EXTERNAL_PERIMETER
                    | CoolingLine::TYPE_WIPE
                    | CoolingLine::TYPE_HAS_F))
                != 0
            {
                // Line with feedrate that may need adjustment
                let sline = line_start_bytes.trim_end_matches('\n');

                // Find comment start
                let end_pos = sline.find(';').unwrap_or(sline.len());

                // EDITOR_KEEP_FOREIGN_COMMENT (on): GCodeEditor.cpp:672-684 removes
                // ";_EXTRUDE_SET_SPEED", ";_EXTERNAL_PERIMETER" and ";_WIPE" only from
                // a line of type ADJUSTABLE, EXTERNAL_PERIMETER or WIPE; on any other
                // line with an F word "the rest of the source line" is attached as it
                // is. That is what leaves ";_EXTRUDE_SET_SPEED" standing inside a
                // "; Slow Down Start" block, where the line is not adjustable. =0
                // strips the markers from every line.
                let keep_comment: Option<&str> = if crate::faithful_gate("EDITOR_KEEP_FOREIGN_COMMENT")
                    && end_pos < sline.len()
                    && (line.line_type
                        & (CoolingLine::TYPE_ADJUSTABLE
                            | CoolingLine::TYPE_EXTERNAL_PERIMETER
                            | CoolingLine::TYPE_WIPE))
                        == 0
                {
                    Some(&sline[end_pos..])
                } else {
                    None
                };
                if let Some(f_offset) = sline[..end_pos].find(" F") {
                    let fpos = f_offset + 2;
                    let new_feedrate = if line.slowdown {
                        // COOLING_F_DOUBLE (on unless =0): GCodeEditor.cpp:620,
                        // `int(floor(60. * line->feedrate + 0.5))`. `60.` and `0.5`
                        // are doubles, so the float feedrate is promoted and the
                        // product is not rounded to float before the half is added.
                        // =0 computes in f32, which is one off where the product
                        // lands next to a half (F1166 for F1165).
                        if crate::faithful_gate("COOLING_F_DOUBLE") {
                            (60.0f64 * line.feedrate as f64 + 0.5).floor() as i32
                        } else {
                            (60.0 * line.feedrate + 0.5) as i32
                        }
                    } else {
                        let f_str = &sline[fpos..];
                        let f_end = f_str
                            .find(|c: char| !c.is_ascii_digit() && c != '.' && c != '-')
                            .unwrap_or(f_str.len());
                        f_str[..f_end]
                            .parse::<f64>()
                            .unwrap_or(current_feedrate as f64) as i32
                    };

                    let modify = line.slowdown && new_feedrate != current_feedrate;
                    let remove = !line.slowdown
                        && new_feedrate == current_feedrate
                        && (line.line_type
                            & (CoolingLine::TYPE_ADJUSTABLE
                                | CoolingLine::TYPE_EXTERNAL_PERIMETER
                                | CoolingLine::TYPE_WIPE))
                            == 0
                        && line.length > 0.0;

                    if new_feedrate == current_feedrate {
                        if (line.line_type
                            & (CoolingLine::TYPE_ADJUSTABLE
                                | CoolingLine::TYPE_EXTERNAL_PERIMETER
                                | CoolingLine::TYPE_WIPE))
                            != 0
                            || line.length == 0.0
                        {
                            // Skip entire line
                        } else if remove {
                            // Remove F param
                            if let Some(comment) = keep_comment {
                                // :649-670 — the F word goes, a bare "G1"/"G0" is not
                                // kept, and the comment follows untouched.
                                let without_f = remove_f_param(sline[..end_pos].trim_end());
                                if !without_f.is_empty() && without_f != "G1" && without_f != "G0" {
                                    new_gcode.push_str(&without_f);
                                }
                                new_gcode.push_str(comment);
                                new_gcode.push('\n');
                            } else {
                            let clean = strip_cooling_markers(sline);
                            let without_f = remove_f_param(&clean);
                            if !without_f.is_empty() && without_f != "G1" && without_f != "G0" {
                                new_gcode.push_str(&without_f);
                                new_gcode.push('\n');
                            } else if (without_f == "G1" || without_f == "G0")
                                && crate::faithful_gate("EDITOR_BARE_F_LINE")
                            {
                                // EDITOR_BARE_F_LINE (on): GCodeEditor.cpp:651-664 — the
                                // bare "G1" is not kept, but the rest of the source line
                                // after the F word is, which for `G1 F600` is its newline:
                                // an empty line. =0 drops the line.
                                new_gcode.push('\n');
                            }
                            }
                        } else {
                            if let Some(comment) = keep_comment {
                                // :649-670 — the F word goes, a bare "G1"/"G0" is not
                                // kept, and the comment follows untouched.
                                let without_f = remove_f_param(sline[..end_pos].trim_end());
                                if !without_f.is_empty() && without_f != "G1" && without_f != "G0" {
                                    new_gcode.push_str(&without_f);
                                }
                                new_gcode.push_str(comment);
                                new_gcode.push('\n');
                            } else {
                            let clean = strip_cooling_markers(sline);
                            let without_f = remove_f_param(&clean);
                            if !without_f.is_empty() && without_f != "G1" && without_f != "G0" {
                                new_gcode.push_str(&without_f);
                                new_gcode.push('\n');
                            } else if (without_f == "G1" || without_f == "G0")
                                && crate::faithful_gate("EDITOR_BARE_F_LINE")
                            {
                                // EDITOR_BARE_F_LINE (on): GCodeEditor.cpp:651-664 — the
                                // bare "G1" is not kept, but the rest of the source line
                                // after the F word is, which for `G1 F600` is its newline:
                                // an empty line. =0 drops the line.
                                new_gcode.push('\n');
                            }
                            }
                        }
                    } else if modify {
                        current_feedrate = new_feedrate;
                        new_gcode.push_str(&sline[..f_offset + 2]);
                        new_gcode.push_str(&new_feedrate.to_string());
                        // Skip old F value
                        let after_f = &sline[fpos..];
                        let f_end = after_f
                            .find(|c: char| c == ' ' || c == ';' || c == '\n')
                            .unwrap_or(after_f.len());
                        // R643: `rest` stopped at `end_pos` (the `;`), silently
                        // dropping the inline comment. C++'s cooling buffer
                        // rewrites the F value in place and keeps the remainder of
                        // the line, comment included. Measured cost of truncating:
                        // Majora carried 12,249 F-bearing lines with an inline
                        // comment in C++ against 18 in ours, while comment-less
                        // lines matched at 7,482 vs 7,475 — the whole gap was here.
                        let rest = &after_f[f_end..];
                        let clean_rest = strip_cooling_markers_str(rest);
                        if !clean_rest.is_empty() {
                            new_gcode.push_str(&clean_rest);
                        }
                        new_gcode.push('\n');
                    } else {
                        // R643: this truncated at `;` and the comment above said
                        // so outright. C++ keeps the comment here too — the only
                        // thing its cooling buffer strips is its own `;_` markers.
                        current_feedrate = new_feedrate;
                        if keep_comment.is_some() {
                            // :636-640 and :682-684 — the line as it is.
                            new_gcode.push_str(sline);
                        } else {
                            let clean = strip_cooling_markers(sline);
                            new_gcode.push_str(clean.trim_end());
                        }
                        new_gcode.push('\n');
                    }
                } else {
                    let clean = strip_cooling_markers(sline);
                    if !clean.is_empty() {
                        new_gcode.push_str(&clean);
                        new_gcode.push('\n');
                    }
                }
            } else if (line.line_type & CoolingLine::TYPE_OBJECT_START) != 0 {
                new_gcode.push_str(line_start_bytes);
                if pre_start_overhang_fan_time > 0.0 && self.m_current_fan_speed > self.m_fan_speed
                {
                    new_gcode.push_str(&format_set_fan(self.m_current_fan_speed));
                }
            } else if (line.line_type & CoolingLine::TYPE_OBJECT_END) != 0 {
                if pre_start_overhang_fan_time > 0.0 && self.m_current_fan_speed > self.m_fan_speed
                {
                    new_gcode.push_str(&format_set_fan(self.m_fan_speed));
                }
                new_gcode.push_str(line_start_bytes);
            } else {
                new_gcode.push_str(line_start_bytes);
            }

            pos = line.line_end;
        }

        // Append remaining text
        if pos < gcode.len() {
            new_gcode.push_str(&gcode[pos..]);
        }

        new_gcode
    }
}

/// Calculate layer slowdown for the post-processor adjustments.
/// Reference: CoolingBuffer::calculate_layer_slowdown() (CoolingBuffer.cpp:259-350)
/// Parsed-but-unwritten layer for the two-phase cooling path.
pub struct ParsedLayer {
    pub gcode: String,
    pub adjustments: Vec<PostProcAdjustments>,
    pub not_set_additional_fan: bool,
    pub layer_time: f32,
    pub layer_id: usize,
}

/// Smoothing.cpp:5-43 `SmoothCalculator::build_node` over the live
/// PostProcAdjustments types (smoothing.rs's own copy consumes the parallel
/// g_code_editor port; the data structs are shared).
pub fn build_node_postproc(
    wall_collection: &mut Vec<crate::gcode::smoothing::OutwallCollection>,
    object_label: &[i32],
    per_extruder_adjustments: &[PostProcAdjustments],
) {
    use crate::gcode::smoothing::{CoolingNode, OutwallCollection};
    if per_extruder_adjustments.is_empty() {
        return;
    }
    for object_idx in 0..object_label.len() {
        let mut object_level = OutwallCollection::new();
        object_level.object_id = object_label[object_idx];
        wall_collection.push(object_level);
    }
    for (extruder_idx, extruder_adjustments) in per_extruder_adjustments.iter().enumerate() {
        for (line_idx, line) in extruder_adjustments.lines.iter().enumerate() {
            if line.outwall_smooth_mark {
                let nodes = &mut wall_collection[line.object_id as usize].cooling_nodes;
                nodes
                    .entry(line.cooling_node_id)
                    .or_insert_with(CoolingNode::new);
                let node = nodes.get_mut(&line.cooling_node_id).unwrap();
                if (line.line_type & CoolingLine::TYPE_EXTERNAL_PERIMETER) != 0 {
                    node.outwall_line.push((line_idx as i32, extruder_idx as i32));
                    if node.max_feedrate < line.feedrate {
                        node.max_feedrate = line.feedrate;
                        node.filter_feedrate = node.max_feedrate;
                    }
                }
            }
        }
    }
}

/// Smoothing.cpp:45-62 `exclude_participate_in_speed_slowdown` over
/// PostProcAdjustments: clamp outwall lines to the smoothed filter_feedrate,
/// drop them from further cooling adjustment, recompute their times.
fn exclude_participate_postproc(
    lines_pos: &[(i32, i32)],
    per_extruder_adjustments: &mut [PostProcAdjustments],
    node: &crate::gcode::smoothing::CoolingNode,
) -> f64 {
    let apply_speed = node.max_feedrate > 0.0 && node.filter_feedrate > 0.0;
    let mut rate = node.rate;
    if apply_speed {
        rate = node.filter_feedrate as f64 / node.max_feedrate as f64;
    }
    for &(line_pos, extruder_pos) in lines_pos {
        let line = &mut per_extruder_adjustments[extruder_pos as usize].lines[line_pos as usize];
        if apply_speed && line.feedrate > node.filter_feedrate {
            line.feedrate = node.filter_feedrate;
            line.slowdown = true;
        }
        line.line_type &= !CoolingLine::TYPE_ADJUSTABLE;
        if line.feedrate == 0.0 || line.length == 0.0 {
            line.time = 0.0;
        } else {
            line.time = line.length / line.feedrate;
        }
    }
    rate
}

/// Smoothing.cpp:64-80 `SmoothCalculator::recaculate_layer_time` over
/// PostProcAdjustments. Mirrors the C++ `std::map::operator[]` loop that
/// self-densifies sparse node keys (bound re-read each iteration).
pub fn recalculate_layer_time_postproc(
    smoother: &mut crate::gcode::smoothing::SmoothCalculator,
    layer_id: usize,
    per_extruder_adjustments: &mut [PostProcAdjustments],
) -> f32 {
    use crate::gcode::smoothing::CoolingNode;
    for obj_id in 0..smoother.layers_wall_collection[layer_id].len() {
        let mut node_id: usize = 0;
        while node_id < smoother.layers_wall_collection[layer_id][obj_id].cooling_nodes.len() {
            let node = smoother.layers_wall_collection[layer_id][obj_id]
                .cooling_nodes
                .entry(node_id as i32)
                .or_insert_with(CoolingNode::new)
                .clone();
            let rate = exclude_participate_postproc(
                &node.outwall_line,
                per_extruder_adjustments,
                &node,
            );
            let stored = smoother.layers_wall_collection[layer_id][obj_id]
                .cooling_nodes
                .get_mut(&(node_id as i32))
                .unwrap();
            stored.rate = rate;
            node_id += 1;
        }
    }

    let mut layer_time = 0.0f32;
    for extruder in per_extruder_adjustments.iter() {
        for line in &extruder.lines {
            layer_time += line.time;
        }
    }
    layer_time
}

/// Legacy wrapper: process a single layer's G-code (backwards compatible).
/// Creates a temporary GCodeEditorState and processes in one shot.
pub fn process_layer_gcode(
    gcode: &str,
    layer_id: usize,
    min_layer_time: f32,
    min_print_speed: f32,
    fan_min_speed: i32,
    fan_max_speed: i32,
    _slow_down_layer_time: f32,
    fan_cooling_layer_time: f32,
    close_fan_first_layers: usize,
) -> String {
    if gcode.is_empty() {
        return String::new();
    }

    let cfg = PerExtruderCoolingConfig {
        fan_min_speed,
        fan_max_speed,
        slow_down_for_layer_cooling: true,
        slow_down_layer_time: min_layer_time,
        slow_down_min_speed: min_print_speed,
        fan_cooling_layer_time,
        close_fan_the_first_x_layers: close_fan_first_layers as i32,
        ..PerExtruderCoolingConfig::default()
    };

    let mut state = GCodeEditorState::new();
    state.process_layer(
        gcode,
        layer_id,
        &[cfg],
        false, // cooling_logic_proportional
        false, // auxiliary_fan
        "T",   // toolchange_prefix
        true,  // use_relative_e
        &[],   // object_label
        true,  // flush
        false, // spiral_vase
    )
}

/// Strip cooling marker comments from a G-code line
fn strip_cooling_markers(line: &str) -> String {
    line.replace(";_EXTRUDE_SET_SPEED", "")
        .replace(";_EXTERNAL_PERIMETER", "")
        .replace(";_WIPE", "")
        .replace(";_INTERNAL_PERIMETER", "")
        .replace(";_FIRST_INTERNAL_PERIMETER", "")
        .trim_end()
        .to_string()
}

/// Strip cooling markers from a string fragment
fn strip_cooling_markers_str(s: &str) -> String {
    s.replace(";_EXTRUDE_SET_SPEED", "")
        .replace(";_EXTERNAL_PERIMETER", "")
        .replace(";_WIPE", "")
        .replace(";_INTERNAL_PERIMETER", "")
        .replace(";_FIRST_INTERNAL_PERIMETER", "")
        .trim()
        .to_string()
}

/// Remove the F parameter from a G-code line
fn remove_f_param(line: &str) -> String {
    if let Some(f_start) = line.find(" F") {
        let after = &line[f_start + 2..];
        let f_end = after
            .find(|c: char| c == ' ' || c == ';' || c == '\n')
            .unwrap_or(after.len());
        let mut result = String::with_capacity(line.len());
        result.push_str(line[..f_start].trim_end());
        if f_start + 2 + f_end < line.len() {
            result.push_str(&line[f_start + 2 + f_end..]);
        }
        result
    } else {
        line.to_string()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// GCode.cpp:7914-7922 with ExtrusionEntity.hpp:125-128, 354-359: bridges always, a perimeter
    /// above `overhang_fan_threshold - 1` by its truncated degree, never an infill role's degree.
    #[test]
    fn path_overhang_fan_marker_follows_extrude() {
        use crate::extrusion_entity::ExtrusionPath;
        let mut cfg = crate::print_config::PrintObjectConfig::default();
        cfg.enable_overhang_bridge_fan = true;
        cfg.overhang_fan_threshold = 3; // "50%" = Overhang_threshold_3_4
        let mk = |role, degree| {
            let mut p = ExtrusionPath::new(role);
            p.overhang_degree = degree;
            p
        };
        assert!(path_overhang_fan_marker(&cfg, &mk(ExtrusionRole::BridgeInfill, 0.0)));
        assert!(path_overhang_fan_marker(&cfg, &mk(ExtrusionRole::OverhangPerimeter, 0.0)));
        assert!(path_overhang_fan_marker(&cfg, &mk(ExtrusionRole::ExternalPerimeter, 3.0)));
        assert!(!path_overhang_fan_marker(&cfg, &mk(ExtrusionRole::ExternalPerimeter, 2.9)));
        assert!(!path_overhang_fan_marker(&cfg, &mk(ExtrusionRole::SolidInfill, 4.0)));
        cfg.overhang_fan_threshold = 0; // "0%" = Overhang_threshold_none
        assert!(path_overhang_fan_marker(&cfg, &mk(ExtrusionRole::ExternalPerimeter, 0.0)));
        assert!(!path_overhang_fan_marker(&cfg, &mk(ExtrusionRole::Perimeter, 0.0)));
        cfg.enable_overhang_bridge_fan = false;
        assert!(!path_overhang_fan_marker(&cfg, &mk(ExtrusionRole::BridgeInfill, 0.0)));
    }

    /// `atof` as the G4 parse of GCodeEditor.cpp:330-337 uses it: a prefix of the
    /// string, 0 for a string that does not start with a number ("G4 P500").
    #[test]
    fn c_atof_reads_a_prefix_as_the_c_library() {
        assert_eq!(c_atof("0"), 0.0);
        assert_eq!(c_atof("1.5 ;x"), 1.5);
        assert_eq!(c_atof(" .25"), 0.25);
        assert_eq!(c_atof("-.5"), -0.5);
        assert_eq!(c_atof("+2e1X"), 20.0);
        assert_eq!(c_atof("3.e"), 3.0);
        assert_eq!(c_atof("G4 P500"), 0.0);
        assert_eq!(c_atof(""), 0.0);
        assert_eq!(c_atof("."), 0.0);
    }

    #[test]
    fn test_cooling_config_default() {
        let config = CoolingConfig::default();
        assert_eq!(config.min_layer_time, 5.0);
        assert_eq!(config.min_print_speed, 10.0);
        assert_eq!(config.fan_speed, 1.0);
    }

    #[test]
    fn test_cooling_config_builder() {
        let config = CoolingConfig::new()
            .with_min_layer_time(10.0)
            .with_min_print_speed(15.0)
            .with_fan_speed(0.8);

        assert_eq!(config.min_layer_time, 10.0);
        assert_eq!(config.min_print_speed, 15.0);
        assert_eq!(config.fan_speed, 0.8);
    }

    #[test]
    fn test_estimate_layer_time() {
        let path_lengths = vec![100.0, 200.0];
        let feedrates = vec![50.0, 100.0];
        let travel_length = 50.0;
        let travel_feedrate = 100.0;

        let time = estimate_layer_time(&path_lengths, &feedrates, travel_length, travel_feedrate);

        // 100/50 + 200/100 + 50/100 = 2 + 2 + 0.5 = 4.5 seconds
        assert!((time - 4.5).abs() < 0.001);
    }

}
