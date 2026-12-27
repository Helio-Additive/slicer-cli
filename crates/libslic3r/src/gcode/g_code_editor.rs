//! Faithful 1:1 port of BambuStudio `GCode/GCodeEditor.{hpp,cpp}`.
//!
//! A standalone G-code filter, to control cooling of the print.
//! The G-code is processed per layer. Once a layer is collected, fan start / stop commands are edited
//! and the print is modified to stretch over a minimum layer time.
//!
//! Status: the header value-types (`AdjustableFeatureType`, `CoolingSlowdownLogicType`,
//! `CoolingLine`, `PerExtruderAdjustments`) plus the file-local helpers
//! (`record_wall_lines`, `mark_node_pos`) are ported line-by-line below. The `GCodeEditor`
//! class methods (`reset`, `process_layer`, `parse_layer_gcode`, `write_layer_gcode`) require the
//! not-yet-ported BambuStudio `GCode` class and the per-extruder `FullPrintConfig`
//! (`OPT.get_at(extruder_id)` accessors), which the crate's flat `PrintConfig` does not provide.
//! See the FLAGGED note near the bottom of this file / PORT_LEDGER for the blocked symbols.
//! NOTE: `crate::gcode::cooling` contains a *separate, decoupled* cooling implementation; it is
//! NOT a byte-faithful 1:1 port of these string-processing methods.
//! Since R1027 the `parse_layer_gcode` the slice runs (the live editor's, GCodeEditor.cpp:100-349)
//! is at the end of this file.
//!
//! C++ Reference:
//! - GCode/GCodeEditor.hpp
//! - GCode/GCodeEditor.cpp

use super::cooling::{arc_segment_calc_arc_length, c_atof, CoolingLine as CoolingBufferLine, PostProcAdjustments};
use crate::config_access::ConfigAccess;
use crate::g_code_writer::{GCodeWriter, GCodeWriterSetFanFlavor};
use crate::geometry::Vec3d;
use crate::print_config::config_def::{collect_aux_fan_slots, get_process_config_idx, AuxFanSlot, DynamicPrintConfig};
use crate::print_config::GCodeFlavor;

// Feature types that can be adjusted during cooling slowdown
// Used by ConsistentSurface logic to control which features are slowed first
// GCodeEditor.hpp:20  enum class AdjustableFeatureType : uint32_t
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AdjustableFeatureType(u32);

impl AdjustableFeatureType {
    // GCodeEditor.hpp:21  None                    = 0,
    pub const NONE: Self = Self(0);
    // GCodeEditor.hpp:22  ExternalPerimeters      = 1 << 0,
    pub const EXTERNAL_PERIMETERS: Self = Self(1 << 0);
    // GCodeEditor.hpp:23  FirstInternalPerimeters = 1 << 1,
    pub const FIRST_INTERNAL_PERIMETERS: Self = Self(1 << 1);

    // Helper mirroring `(a & b) != AdjustableFeatureType::None` comparison.
    pub fn contains(&self, other: Self) -> bool {
        (self.0 & other.0) == other.0
    }

    // Helper mirroring `!a` (GCodeEditor.hpp:34-36).
    pub fn is_none(&self) -> bool {
        self.0 == 0
    }
}

// GCodeEditor.hpp:26  inline AdjustableFeatureType operator|(AdjustableFeatureType a, AdjustableFeatureType b)
impl std::ops::BitOr for AdjustableFeatureType {
    type Output = Self;
    fn bitor(self, rhs: Self) -> Self {
        Self(self.0 | rhs.0)
    }
}

// GCodeEditor.hpp:30  inline AdjustableFeatureType operator&(AdjustableFeatureType a, AdjustableFeatureType b)
impl std::ops::BitAnd for AdjustableFeatureType {
    type Output = Self;
    fn bitand(self, rhs: Self) -> Self {
        Self(self.0 & rhs.0)
    }
}

impl Default for AdjustableFeatureType {
    fn default() -> Self {
        Self::NONE
    }
}

/// Cooling slowdown logic type for an extruder.
/// Corresponds to C++ `CoolingSlowdownLogicType` (PrintConfig.hpp), default `cslUniformCooling`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CoolingSlowdownLogicType {
    /// Default: slow down all features equally.
    CslUniformCooling = 0,
    /// Prioritize slowing infill/internal perimeters first.
    CslConsistentSurface = 1,
}

impl Default for CoolingSlowdownLogicType {
    fn default() -> Self {
        Self::CslUniformCooling
    }
}

/// Type flags for cooling line classification.
/// Corresponds to C++ `CoolingLine::Type` (GCodeEditor.hpp:40-69).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CoolingLineType(u32);

#[allow(dead_code)]
impl CoolingLineType {
    // GCodeEditor.hpp:41  TYPE_SET_TOOL           = 1 << 0,
    pub const SET_TOOL: u32 = 1 << 0;
    // GCodeEditor.hpp:42  TYPE_EXTRUDE_END        = 1 << 1,
    pub const EXTRUDE_END: u32 = 1 << 1;
    // GCodeEditor.hpp:43  TYPE_OVERHANG_FAN_START = 1 << 2,
    pub const OVERHANG_FAN_START: u32 = 1 << 2;
    // GCodeEditor.hpp:44  TYPE_OVERHANG_FAN_END   = 1 << 3,
    pub const OVERHANG_FAN_END: u32 = 1 << 3;
    // GCodeEditor.hpp:45  TYPE_G0                 = 1 << 4,
    pub const G0: u32 = 1 << 4;
    // GCodeEditor.hpp:46  TYPE_G1                 = 1 << 5,
    pub const G1: u32 = 1 << 5;
    // GCodeEditor.hpp:47  TYPE_ADJUSTABLE         = 1 << 6,
    pub const ADJUSTABLE: u32 = 1 << 6;
    // GCodeEditor.hpp:48  TYPE_EXTERNAL_PERIMETER = 1 << 7,
    pub const EXTERNAL_PERIMETER: u32 = 1 << 7;
    // GCodeEditor.hpp:50  TYPE_HAS_F = 1 << 8, (The line sets a feedrate.)
    pub const HAS_F: u32 = 1 << 8;
    // GCodeEditor.hpp:51  TYPE_WIPE  = 1 << 9,
    pub const WIPE: u32 = 1 << 9;
    // GCodeEditor.hpp:52  TYPE_G4    = 1 << 10,
    pub const G4: u32 = 1 << 10;
    // GCodeEditor.hpp:53  TYPE_G92   = 1 << 11,
    pub const G92: u32 = 1 << 11;
    // BBS: add G2 G3 type
    // GCodeEditor.hpp:55  TYPE_G2                     = 1 << 12,
    pub const G2: u32 = 1 << 12;
    // GCodeEditor.hpp:56  TYPE_G3                     = 1 << 13,
    pub const G3: u32 = 1 << 13;
    // GCodeEditor.hpp:57  TYPE_FORCE_RESUME_FAN       = 1 << 14,
    pub const FORCE_RESUME_FAN: u32 = 1 << 14;
    // GCodeEditor.hpp:58  TYPE_SET_FAN_CHANGING_LAYER = 1 << 15,
    pub const SET_FAN_CHANGING_LAYER: u32 = 1 << 15;
    // GCodeEditor.hpp:59  TYPE_OBJECT_START           = 1 << 16,
    pub const OBJECT_START: u32 = 1 << 16;
    // GCodeEditor.hpp:60  TYPE_OBJECT_END             = 1 << 17,
    pub const OBJECT_END: u32 = 1 << 17;
    // GCodeEditor.hpp:61  TYPE_SET_FAN_CHANGING_FILAMENT = 1 << 18,
    pub const SET_FAN_CHANGING_FILAMENT: u32 = 1 << 18;
    // GCodeEditor.hpp:62  TYPE_NOT_SET_FAN_CHANGING_FILAMENT = 1 << 19,
    pub const NOT_SET_FAN_CHANGING_FILAMENT: u32 = 1 << 19;
    // Internal perimeter types for ConsistentSurface cooling logic
    // GCodeEditor.hpp:64  TYPE_INTERNAL_PERIMETER       = 1 << 20,
    pub const INTERNAL_PERIMETER: u32 = 1 << 20;
    // GCodeEditor.hpp:65  TYPE_FIRST_INTERNAL_PERIMETER = 1 << 21,
    pub const FIRST_INTERNAL_PERIMETER: u32 = 1 << 21;
    // Ironing fan speed control
    // GCodeEditor.hpp:67  TYPE_IRONING_FAN_START        = 1 << 22,
    pub const IRONING_FAN_START: u32 = 1 << 22;
    // GCodeEditor.hpp:68  TYPE_IRONING_FAN_END          = 1 << 23,
    pub const IRONING_FAN_END: u32 = 1 << 23;
}

/// A single line of G-code annotated with cooling information.
/// Corresponds to C++ `CoolingLine` (GCodeEditor.hpp:38-138).
/// NOTE: C++ field `type` is named `line_type` here (`type` is a Rust keyword).
#[derive(Debug, Clone)]
pub struct CoolingLine {
    // GCodeEditor.hpp:105  size_t type;
    pub line_type: u32,
    // Start of this line at the G-code snippet. // GCodeEditor.hpp:107
    pub line_start: usize,
    // End of this line at the G-code snippet. // GCodeEditor.hpp:109
    pub line_end: usize,
    // XY Euclidian length of this segment. // GCodeEditor.hpp:111
    pub length: f32,
    // Current feedrate, possibly adjusted. // GCodeEditor.hpp:113
    pub feedrate: f32,
    // Current duration of this segment. // GCodeEditor.hpp:115
    pub time: f32,
    // Maximum duration of this segment. // GCodeEditor.hpp:117
    pub time_max: f32,
    // If marked with the "slowdown" flag, the line has been slowed down. // GCodeEditor.hpp:119
    pub slowdown: bool,
    // Current feedrate, possibly adjusted. // GCodeEditor.hpp:121
    pub origin_feedrate: f32,
    // GCodeEditor.hpp:122  float origin_time_max = 0;
    pub origin_time_max: f32,
    // GCodeEditor.hpp:125  bool  outwall_smooth_mark = false;
    pub outwall_smooth_mark: bool,
    // GCodeEditor.hpp:126  int   object_id = -1;
    pub object_id: i32,
    // GCodeEditor.hpp:127  int   cooling_node_id = -1;
    pub cooling_node_id: i32,
    // For ConsistentSurface logic - split adjustable vs non-adjustable portions
    // GCodeEditor.hpp:130  float adjustable_length = 0.f;
    pub adjustable_length: f32,
    // GCodeEditor.hpp:131  float non_adjustable_length = 0.f;
    pub non_adjustable_length: f32,
    // GCodeEditor.hpp:132  float adjustable_time = 0.f;
    pub adjustable_time: f32,
    // GCodeEditor.hpp:133  float non_adjustable_time = 0.f;
    pub non_adjustable_time: f32,
    // GCodeEditor.hpp:134  float adjustable_time_max = 0.f;
    pub adjustable_time_max: f32,
    // Perimeter index: 0 = external, 1 = first internal, 2+ = deeper internal
    // GCodeEditor.hpp:137  std::optional<uint16_t> perimeter_index;
    pub perimeter_index: Option<u16>,
}

impl CoolingLine {
    // GCodeEditor.hpp:71  CoolingLine(unsigned int type, size_t line_start, size_t line_end)
    pub fn new(line_type: u32, line_start: usize, line_end: usize) -> Self {
        // GCodeEditor.hpp:72  : type(type), line_start(line_start), line_end(line_end), length(0.f), feedrate(0.f),
        //   origin_feedrate(0.f), time(0.f), time_max(0.f), slowdown(false)
        Self {
            line_type,
            line_start,
            line_end,
            length: 0.0,
            feedrate: 0.0,
            time: 0.0,
            time_max: 0.0,
            slowdown: false,
            origin_feedrate: 0.0,
            origin_time_max: 0.0,
            outwall_smooth_mark: false,
            object_id: -1,
            cooling_node_id: -1,
            adjustable_length: 0.0,
            non_adjustable_length: 0.0,
            adjustable_time: 0.0,
            non_adjustable_time: 0.0,
            adjustable_time_max: 0.0,
            perimeter_index: None,
        }
    }

    // Legacy method - used by existing code // GCodeEditor.hpp:76
    // bool adjustable(bool slowdown_external_perimeters) const
    pub fn adjustable_legacy(&self, slowdown_external_perimeters: bool) -> bool {
        // GCodeEditor.hpp:78  return (this->type & TYPE_ADJUSTABLE) &&
        //   (!(this->type & TYPE_EXTERNAL_PERIMETER) || slowdown_external_perimeters) &&
        //   this->time < this->time_max;
        (self.line_type & CoolingLineType::ADJUSTABLE) != 0
            && ((self.line_type & CoolingLineType::EXTERNAL_PERIMETER) == 0
                || slowdown_external_perimeters)
            && self.time < self.time_max
    }

    // GCodeEditor.hpp:81  bool adjustable() const
    pub fn adjustable(&self) -> bool {
        // return (this->type & TYPE_ADJUSTABLE) && this->time < this->time_max;
        (self.line_type & CoolingLineType::ADJUSTABLE) != 0 && self.time < self.time_max
    }

    // New method for ConsistentSurface logic - allows fine-grained control over which features are adjustable
    // GCodeEditor.hpp:84  bool adjustable(AdjustableFeatureType additional_slowdown_features) const
    pub fn adjustable_with_features(&self, additional_slowdown_features: AdjustableFeatureType) -> bool {
        // GCodeEditor.hpp:85
        if (self.line_type & CoolingLineType::ADJUSTABLE) == 0
            || self.adjustable_time >= self.adjustable_time_max
        {
            // GCodeEditor.hpp:86  return false;
            return false;
        }

        // GCodeEditor.hpp:89  if (this->type & TYPE_EXTERNAL_PERIMETER)
        if (self.line_type & CoolingLineType::EXTERNAL_PERIMETER) != 0 {
            // GCodeEditor.hpp:90  return (additional_slowdown_features & AdjustableFeatureType::ExternalPerimeters) != AdjustableFeatureType::None;
            return (additional_slowdown_features & AdjustableFeatureType::EXTERNAL_PERIMETERS)
                != AdjustableFeatureType::NONE;
        }

        // GCodeEditor.hpp:93  if (this->type & TYPE_FIRST_INTERNAL_PERIMETER)
        if (self.line_type & CoolingLineType::FIRST_INTERNAL_PERIMETER) != 0 {
            // GCodeEditor.hpp:94  return (additional_slowdown_features & AdjustableFeatureType::FirstInternalPerimeters) != AdjustableFeatureType::None;
            return (additional_slowdown_features & AdjustableFeatureType::FIRST_INTERNAL_PERIMETERS)
                != AdjustableFeatureType::NONE;
        }

        // GCodeEditor.hpp:97  return true;
        true
    }

    // Time calculations for ConsistentSurface logic
    // GCodeEditor.hpp:101  inline float total_time() const
    pub fn total_time(&self) -> f32 {
        self.adjustable_time + self.non_adjustable_time
    }
    // GCodeEditor.hpp:102  inline float total_length() const
    pub fn total_length(&self) -> f32 {
        self.adjustable_length + self.non_adjustable_length
    }
    // GCodeEditor.hpp:103  inline float total_time_max() const
    pub fn total_time_max(&self) -> f32 {
        self.adjustable_time_max + self.non_adjustable_time
    }
}

/// Per-extruder cooling adjustments.
/// Corresponds to C++ `PerExtruderAdjustments` (GCodeEditor.hpp:140-417).
#[derive(Debug, Clone)]
pub struct PerExtruderAdjustments {
    // Extruder, for which the G-code will be adjusted. // GCodeEditor.hpp:389
    pub extruder_id: u32,
    // Is the cooling slow down logic enabled for this extruder's material? // GCodeEditor.hpp:391
    pub cooling_slow_down_enabled: bool,
    // Slow down the print down to slow_down_min_speed if the total layer time is below slow_down_layer_time. // GCodeEditor.hpp:393
    pub slow_down_layer_time: f32,
    // Minimum print speed allowed for this extruder. // GCodeEditor.hpp:395
    pub slow_down_min_speed: f32,
    // Cooling slowdown logic type for this extruder (Uniform or ConsistentSurface) // GCodeEditor.hpp:398
    pub cooling_slowdown_logic: CoolingSlowdownLogicType,
    // Distance before perimeters where speed transitions back to normal // GCodeEditor.hpp:400
    pub cooling_perimeter_transition_distance: f32,
    // Parsed lines. // GCodeEditor.hpp:403
    pub lines: Vec<CoolingLine>,
    // Number of adjustable lines, at the start of lines. // GCodeEditor.hpp:406
    pub n_lines_adjustable: usize,
    // Non-adjustable time of lines starting with n_lines_adjustable. // GCodeEditor.hpp:408
    pub time_non_adjustable: f32,
    // Current total time for this extruder. // GCodeEditor.hpp:410
    pub time_total: f32,
    // Maximum time for this extruder, when the maximum slow down is applied. // GCodeEditor.hpp:412
    pub time_maximum: f32,
    // Temporaries for processing the slow down. Both thresholds go from 0 to n_lines_adjustable. // GCodeEditor.hpp:415
    pub idx_line_begin: usize,
    // GCodeEditor.hpp:416  size_t idx_line_end   = 0;
    pub idx_line_end: usize,
}

impl Default for PerExtruderAdjustments {
    fn default() -> Self {
        Self::new()
    }
}

impl PerExtruderAdjustments {
    pub fn new() -> Self {
        Self {
            extruder_id: 0,
            cooling_slow_down_enabled: false,
            slow_down_layer_time: 0.0,
            slow_down_min_speed: 0.0,
            cooling_slowdown_logic: CoolingSlowdownLogicType::CslUniformCooling,
            cooling_perimeter_transition_distance: 5.0,
            lines: Vec::new(),
            n_lines_adjustable: 0,
            time_non_adjustable: 0.0,
            time_total: 0.0,
            time_maximum: 0.0,
            idx_line_begin: 0,
            idx_line_end: 0,
        }
    }

    // Calculate the total elapsed time per this extruder, adjusted for the slowdown.
    // GCodeEditor.hpp:143  float elapsed_time_total() const
    pub fn elapsed_time_total(&self) -> f32 {
        // GCodeEditor.hpp:145  float time_total = 0.f;
        let mut time_total = 0.0f32;
        // GCodeEditor.hpp:146  for (const CoolingLine &line : lines) time_total += line.time;
        for line in &self.lines {
            time_total += line.time;
        }
        // GCodeEditor.hpp:147  return time_total;
        time_total
    }

    // Calculate the total elapsed time when slowing down
    // to the minimum extrusion feed rate defined for the current material.
    // GCodeEditor.hpp:151  float maximum_time_after_slowdown(bool slowdown_external_perimeters) const
    pub fn maximum_time_after_slowdown(&self, slowdown_external_perimeters: bool) -> f32 {
        // GCodeEditor.hpp:153  float time_total = 0.f;
        let mut time_total = 0.0f32;
        // GCodeEditor.hpp:154-161
        for line in &self.lines {
            if line.adjustable_legacy(slowdown_external_perimeters) {
                // GCodeEditor.hpp:156  if (line.time_max == FLT_MAX) return FLT_MAX;
                if line.time_max == f32::MAX {
                    return f32::MAX;
                } else {
                    // GCodeEditor.hpp:159  time_total += line.time_max;
                    time_total += line.time_max;
                }
            } else {
                // GCodeEditor.hpp:161  time_total += line.time;
                time_total += line.time;
            }
        }
        // GCodeEditor.hpp:162  return time_total;
        time_total
    }

    // Calculate the adjustable part of the total time.
    // GCodeEditor.hpp:165  float adjustable_time(bool slowdown_external_perimeters) const
    pub fn adjustable_time(&self, slowdown_external_perimeters: bool) -> f32 {
        // GCodeEditor.hpp:167  float time_total = 0.f;
        let mut time_total = 0.0f32;
        // GCodeEditor.hpp:168-169
        for line in &self.lines {
            if line.adjustable_legacy(slowdown_external_perimeters) {
                time_total += line.time;
            }
        }
        // GCodeEditor.hpp:170  return time_total;
        time_total
    }

    // Calculate the non-adjustable part of the total time.
    // GCodeEditor.hpp:173  float non_adjustable_time(bool slowdown_external_perimeters) const
    pub fn non_adjustable_time(&self, slowdown_external_perimeters: bool) -> f32 {
        // GCodeEditor.hpp:175  float time_total = 0.f;
        let mut time_total = 0.0f32;
        // GCodeEditor.hpp:176-177
        for line in &self.lines {
            if !line.adjustable_legacy(slowdown_external_perimeters) {
                time_total += line.time;
            }
        }
        // GCodeEditor.hpp:178  return time_total;
        time_total
    }

    // Slow down the adjustable extrusions to the minimum feedrate allowed for the current extruder material.
    // Used by both proportional and non-proportional slow down.
    // GCodeEditor.hpp:182  float slowdown_to_minimum_feedrate(bool slowdown_external_perimeters)
    pub fn slowdown_to_minimum_feedrate(&mut self, slowdown_external_perimeters: bool) -> f32 {
        // GCodeEditor.hpp:184  float time_total = 0.f;
        let mut time_total = 0.0f32;
        // GCodeEditor.hpp:185-193
        for line in &mut self.lines {
            if line.adjustable_legacy(slowdown_external_perimeters) {
                // GCodeEditor.hpp:187  assert(line.time_max >= 0.f && line.time_max < FLT_MAX);
                debug_assert!(line.time_max >= 0.0 && line.time_max < f32::MAX);
                // GCodeEditor.hpp:188  line.slowdown = true;
                line.slowdown = true;
                // GCodeEditor.hpp:189  line.time     = line.time_max;
                line.time = line.time_max;
                // GCodeEditor.hpp:190  line.feedrate = line.length / line.time;
                line.feedrate = line.length / line.time;
            }
            // GCodeEditor.hpp:192  time_total += line.time;
            time_total += line.time;
        }
        // GCodeEditor.hpp:194  return time_total;
        time_total
    }

    // Slow down each adjustable G-code line proportionally by a factor.
    // Used by the proportional slow down.
    // GCodeEditor.hpp:198  float slow_down_proportional(float factor, bool slowdown_external_perimeters)
    pub fn slow_down_proportional(&mut self, factor: f32, slowdown_external_perimeters: bool) -> f32 {
        // GCodeEditor.hpp:200  assert(factor >= 1.f);
        debug_assert!(factor >= 1.0);
        // GCodeEditor.hpp:201  float time_total = 0.f;
        let mut time_total = 0.0f32;
        // GCodeEditor.hpp:202-208
        for line in &mut self.lines {
            if line.adjustable_legacy(slowdown_external_perimeters) {
                // GCodeEditor.hpp:204  line.slowdown = true;
                line.slowdown = true;
                // GCodeEditor.hpp:205  line.time     = std::min(line.time_max, line.time * factor);
                line.time = line.time_max.min(line.time * factor);
                // GCodeEditor.hpp:206  line.feedrate = line.length / line.time;
                line.feedrate = line.length / line.time;
            }
            // GCodeEditor.hpp:208  time_total += line.time;
            time_total += line.time;
        }
        // GCodeEditor.hpp:210  return time_total;
        time_total
    }

    // Sort the lines, adjustable first, higher feedrate first.
    // Used by non-proportional slow down.
    // GCodeEditor.hpp:215  void sort_lines_by_decreasing_feedrate()
    pub fn sort_lines_by_decreasing_feedrate(&mut self) {
        // GCodeEditor.hpp:217-221  std::sort(... [](const CoolingLine &l1, const CoolingLine &l2) {
        //     bool adj1 = l1.adjustable();
        //     bool adj2 = l2.adjustable();
        //     return (adj1 == adj2) ? l1.feedrate > l2.feedrate : adj1;
        // });
        self.lines.sort_by(|l1, l2| {
            let adj1 = l1.adjustable();
            let adj2 = l2.adjustable();
            if adj1 == adj2 {
                // l1.feedrate > l2.feedrate (descending)
                l2.feedrate
                    .partial_cmp(&l1.feedrate)
                    .unwrap_or(std::cmp::Ordering::Equal)
            } else if adj1 {
                std::cmp::Ordering::Less
            } else {
                std::cmp::Ordering::Greater
            }
        });

        // GCodeEditor.hpp:222  for (n_lines_adjustable = 0; n_lines_adjustable < lines.size() && this->lines[n_lines_adjustable].adjustable(); ++n_lines_adjustable);
        self.n_lines_adjustable = 0;
        while self.n_lines_adjustable < self.lines.len()
            && self.lines[self.n_lines_adjustable].adjustable()
        {
            self.n_lines_adjustable += 1;
        }
        // GCodeEditor.hpp:224  time_non_adjustable = 0.f;
        self.time_non_adjustable = 0.0;
        // GCodeEditor.hpp:225  for (size_t i = n_lines_adjustable; i < lines.size(); ++i) time_non_adjustable += lines[i].time;
        for i in self.n_lines_adjustable..self.lines.len() {
            self.time_non_adjustable += self.lines[i].time;
        }
    }

    // Calculate the maximum time stretch when slowing down to min_feedrate.
    // Slowdown to min_feedrate shall be allowed for this extruder's material.
    // Used by non-proportional slow down.
    // GCodeEditor.hpp:231  float time_stretch_when_slowing_down_to_feedrate(float min_feedrate) const
    pub fn time_stretch_when_slowing_down_to_feedrate(&self, min_feedrate: f32) -> f32 {
        // GCodeEditor.hpp:233  float time_stretch = 0.f;
        let mut time_stretch = 0.0f32;
        // GCodeEditor.hpp:234  assert(this->slow_down_min_speed < min_feedrate + EPSILON);
        // GCodeEditor.hpp:235-238
        for i in 0..self.n_lines_adjustable {
            let line = &self.lines[i];
            // GCodeEditor.hpp:237  if (line.feedrate > min_feedrate) time_stretch += line.time * (line.feedrate / min_feedrate - 1.f);
            if line.feedrate > min_feedrate {
                time_stretch = line.time.mul_add(line.feedrate / min_feedrate - 1.0, time_stretch); // one product and one sum, fused
            }
        }
        // GCodeEditor.hpp:239  return time_stretch;
        time_stretch
    }

    // Slow down all adjustable lines down to min_feedrate.
    // Slowdown to min_feedrate shall be allowed for this extruder's material.
    // Used by non-proportional slow down.
    // GCodeEditor.hpp:245  void slow_down_to_feedrate(float min_feedrate)
    pub fn slow_down_to_feedrate(&mut self, min_feedrate: f32) {
        // GCodeEditor.hpp:247  assert(this->slow_down_min_speed < min_feedrate + EPSILON);
        // GCodeEditor.hpp:248-255
        for i in 0..self.n_lines_adjustable {
            let line = &mut self.lines[i];
            // GCodeEditor.hpp:250  if (line.feedrate > min_feedrate)
            if line.feedrate > min_feedrate {
                // GCodeEditor.hpp:251  line.time *= std::max(1.f, line.feedrate / min_feedrate);
                line.time *= (line.feedrate / min_feedrate).max(1.0);
                // GCodeEditor.hpp:252  line.feedrate = min_feedrate;
                line.feedrate = min_feedrate;
                // GCodeEditor.hpp:253  line.slowdown = true;
                line.slowdown = true;
            }
        }
    }

    // collect lines time
    // GCodeEditor.hpp:259  float collection_line_times_of_extruder()
    pub fn collection_line_times_of_extruder(&self) -> f32 {
        // GCodeEditor.hpp:260  float times = 0;
        let mut times = 0.0f32;
        // GCodeEditor.hpp:261-263
        for line in &self.lines {
            times += line.time;
        }
        // GCodeEditor.hpp:264  return times;
        times
    }

    // --- ConsistentSurface cooling methods --- // GCodeEditor.hpp:267

    // Calculate the maximum time stretch when slowing down to min_feedrate,
    // considering only features allowed by additional_slowdown_features.
    // GCodeEditor.hpp:271  float time_stretch_when_slowing_down_to_feedrate(float min_feedrate, AdjustableFeatureType additional_slowdown_features) const
    pub fn time_stretch_when_slowing_down_to_feedrate_features(
        &self,
        min_feedrate: f32,
        additional_slowdown_features: AdjustableFeatureType,
    ) -> f32 {
        // GCodeEditor.hpp:273  float time_stretch = 0.f;
        let mut time_stretch = 0.0f32;
        // GCodeEditor.hpp:274-278
        for i in 0..self.n_lines_adjustable {
            let line = &self.lines[i];
            // GCodeEditor.hpp:276  if (line.adjustable(additional_slowdown_features) && line.feedrate > min_feedrate)
            if line.adjustable_with_features(additional_slowdown_features) && line.feedrate > min_feedrate {
                // GCodeEditor.hpp:277  time_stretch += line.adjustable_time * (line.feedrate / min_feedrate - 1.f);
                time_stretch = line.adjustable_time.mul_add(line.feedrate / min_feedrate - 1.0, time_stretch); // one product and one sum, fused
            }
        }
        // GCodeEditor.hpp:279  return time_stretch;
        time_stretch
    }

    // Slow down all lines matching the feature type to min_feedrate.
    // GCodeEditor.hpp:283  void slow_down_to_feedrate(float min_feedrate, AdjustableFeatureType additional_slowdown_features)
    pub fn slow_down_to_feedrate_features(
        &mut self,
        min_feedrate: f32,
        additional_slowdown_features: AdjustableFeatureType,
    ) {
        // GCodeEditor.hpp:285-293
        for i in 0..self.n_lines_adjustable {
            let line = &mut self.lines[i];
            // GCodeEditor.hpp:287  if (line.adjustable(additional_slowdown_features) && line.feedrate > min_feedrate)
            if line.adjustable_with_features(additional_slowdown_features) && line.feedrate > min_feedrate {
                // GCodeEditor.hpp:288  line.adjustable_time = line.adjustable_length / min_feedrate;
                line.adjustable_time = line.adjustable_length / min_feedrate;
                // GCodeEditor.hpp:289  line.time = line.adjustable_time + line.non_adjustable_time;
                line.time = line.adjustable_time + line.non_adjustable_time;
                // GCodeEditor.hpp:290  line.feedrate = min_feedrate;
                line.feedrate = min_feedrate;
                // GCodeEditor.hpp:291  line.slowdown = true;
                line.slowdown = true;
            }
        }
    }

    // Calculate maximum time after slowdown for features matching the type.
    // GCodeEditor.hpp:297  float maximum_time_after_slowdown(AdjustableFeatureType additional_slowdown_features) const
    pub fn maximum_time_after_slowdown_features(
        &self,
        additional_slowdown_features: AdjustableFeatureType,
    ) -> f32 {
        // GCodeEditor.hpp:299  float time_total = 0.f;
        let mut time_total = 0.0f32;
        // GCodeEditor.hpp:300-308
        for line in &self.lines {
            if line.adjustable_with_features(additional_slowdown_features) {
                // GCodeEditor.hpp:302  if (line.adjustable_time_max == FLT_MAX) return FLT_MAX;
                if line.adjustable_time_max == f32::MAX {
                    return f32::MAX;
                }
                // GCodeEditor.hpp:304  time_total += line.adjustable_time_max + line.non_adjustable_time;
                time_total += line.adjustable_time_max + line.non_adjustable_time;
            } else {
                // GCodeEditor.hpp:306  time_total += line.time;
                time_total += line.time;
            }
        }
        // GCodeEditor.hpp:309  return time_total;
        time_total
    }

    // Calculate adjustable time for features matching the type.
    // GCodeEditor.hpp:313  float adjustable_time_for_features(AdjustableFeatureType additional_slowdown_features) const
    pub fn adjustable_time_for_features(
        &self,
        additional_slowdown_features: AdjustableFeatureType,
    ) -> f32 {
        // GCodeEditor.hpp:315  float time_total = 0.f;
        let mut time_total = 0.0f32;
        // GCodeEditor.hpp:316-320
        for line in &self.lines {
            // GCodeEditor.hpp:317  if (line.adjustable(additional_slowdown_features))
            if line.adjustable_with_features(additional_slowdown_features) {
                // GCodeEditor.hpp:318  time_total += line.adjustable_time;
                time_total += line.adjustable_time;
            }
        }
        // GCodeEditor.hpp:320  return time_total;
        time_total
    }

    // Slow down to minimum feedrate for features matching the type.
    // GCodeEditor.hpp:324  float slowdown_to_minimum_feedrate(AdjustableFeatureType additional_slowdown_features)
    pub fn slowdown_to_minimum_feedrate_features(
        &mut self,
        additional_slowdown_features: AdjustableFeatureType,
    ) -> f32 {
        // GCodeEditor.hpp:326  float time_total = 0.f;
        let mut time_total = 0.0f32;
        // GCodeEditor.hpp:327-335
        for line in &mut self.lines {
            // GCodeEditor.hpp:328  if (line.adjustable(additional_slowdown_features))
            if line.adjustable_with_features(additional_slowdown_features) {
                // GCodeEditor.hpp:329  line.slowdown = true;
                line.slowdown = true;
                // GCodeEditor.hpp:330  line.adjustable_time = line.adjustable_time_max;
                line.adjustable_time = line.adjustable_time_max;
                // GCodeEditor.hpp:331  line.time = line.adjustable_time + line.non_adjustable_time;
                line.time = line.adjustable_time + line.non_adjustable_time;
                // GCodeEditor.hpp:332  if (line.adjustable_length > 0)
                if line.adjustable_length > 0.0 {
                    // GCodeEditor.hpp:333  line.feedrate = line.adjustable_length / line.adjustable_time;
                    line.feedrate = line.adjustable_length / line.adjustable_time;
                }
            }
            // GCodeEditor.hpp:335  time_total += line.time;
            time_total += line.time;
        }
        // GCodeEditor.hpp:337  return time_total;
        time_total
    }

    // Create non-adjustable segments at the end of perimeter loops for transition smoothing.
    // This preserves speed in the last 'non_adjustable_length' mm of each perimeter.
    // GCodeEditor.hpp:342  void create_non_adjustable_segments(float non_adjustable_length)
    pub fn create_non_adjustable_segments(&mut self, non_adjustable_length: f32) {
        // GCodeEditor.hpp:344  if (non_adjustable_length <= 0) return;
        if non_adjustable_length <= 0.0 {
            return;
        }

        // Process lines in reverse to accumulate length from the end of each perimeter loop
        // GCodeEditor.hpp:348  float accumulated_length = 0.f;
        let mut accumulated_length = 0.0f32;
        // GCodeEditor.hpp:349  for (auto it = lines.rbegin(); it != lines.rend(); ++it)
        let slow_down_min_speed = self.slow_down_min_speed;
        for line in self.lines.iter_mut().rev() {
            // Reset accumulator at perimeter boundaries (non-adjustable lines or different feature types)
            // GCodeEditor.hpp:353  if (!(line.type & CoolingLine::TYPE_ADJUSTABLE) || (line.type & CoolingLine::TYPE_EXTRUDE_END))
            if (line.line_type & CoolingLineType::ADJUSTABLE) == 0
                || (line.line_type & CoolingLineType::EXTRUDE_END) != 0
            {
                // GCodeEditor.hpp:355  accumulated_length = 0.f;
                accumulated_length = 0.0;
                // GCodeEditor.hpp:356  continue;
                continue;
            }

            // Initialize adjustable fields if not set
            // GCodeEditor.hpp:360  if (line.adjustable_length == 0.f && line.length > 0.f)
            if line.adjustable_length == 0.0 && line.length > 0.0 {
                // GCodeEditor.hpp:361  line.adjustable_length = line.length;
                line.adjustable_length = line.length;
                // GCodeEditor.hpp:362  line.adjustable_time = line.time;
                line.adjustable_time = line.time;
                // GCodeEditor.hpp:363  line.adjustable_time_max = line.time_max;
                line.adjustable_time_max = line.time_max;
            }

            // GCodeEditor.hpp:366  float remaining_non_adjustable = non_adjustable_length - accumulated_length;
            let remaining_non_adjustable = non_adjustable_length - accumulated_length;
            // GCodeEditor.hpp:367  if (remaining_non_adjustable > 0.f && line.adjustable_length > 0.f)
            if remaining_non_adjustable > 0.0 && line.adjustable_length > 0.0 {
                // GCodeEditor.hpp:368  float convert_length = std::min(line.adjustable_length, remaining_non_adjustable);
                let convert_length = line.adjustable_length.min(remaining_non_adjustable);
                // GCodeEditor.hpp:369  float convert_ratio = convert_length / line.adjustable_length;
                let convert_ratio = convert_length / line.adjustable_length;

                // GCodeEditor.hpp:371  line.non_adjustable_length += convert_length;
                line.non_adjustable_length += convert_length;
                // GCodeEditor.hpp:372  line.non_adjustable_time = line.adjustable_time.mul_add(convert_ratio, line.non_adjustable_time);
                line.non_adjustable_time = line.adjustable_time.mul_add(convert_ratio, line.non_adjustable_time);
                // GCodeEditor.hpp:373  line.adjustable_length -= convert_length;
                line.adjustable_length -= convert_length;
                // GCodeEditor.hpp:374  line.adjustable_time = (-line.adjustable_time).mul_add(convert_ratio, line.adjustable_time);
                line.adjustable_time = (-line.adjustable_time).mul_add(convert_ratio, line.adjustable_time);
                // GCodeEditor.hpp:375-377  line.adjustable_time_max = (line.adjustable_length > 0.f && slow_down_min_speed > 0.f)
                //     ? line.adjustable_length / slow_down_min_speed : 0.f;
                line.adjustable_time_max = if line.adjustable_length > 0.0 && slow_down_min_speed > 0.0 {
                    line.adjustable_length / slow_down_min_speed
                } else {
                    0.0
                };

                // GCodeEditor.hpp:379  accumulated_length += convert_length;
                accumulated_length += convert_length;
            } else {
                // GCodeEditor.hpp:381  accumulated_length += line.length;
                accumulated_length += line.length;
            }
        }
    }

    // --- End ConsistentSurface cooling methods --- // GCodeEditor.hpp:386
}

// ---------------------------------------------------------------------------
// File-local helpers (GCodeEditor.cpp:44-68)
//
// These two static free functions only operate on `PerExtruderAdjustments` /
// `CoolingLine`, so they are portable now (they do NOT depend on the not-yet-ported
// `GCode` / `FullPrintConfig` types). They are used by `parse_layer_gcode`.
// ---------------------------------------------------------------------------

// GCodeEditor.cpp:44  static void record_wall_lines(bool &flag, int &line_idx, PerExtruderAdjustments *adjustment, const std::pair<int, int> &node_pos)
//
// NOTE: C++ passes `flag`/`line_idx` by mutable reference; mirrored here with `&mut`.
// `node_pos` is the `(object_id, cooling_node_id)` pair recorded by `mark_node_pos`.
pub fn record_wall_lines(
    flag: &mut bool,
    line_idx: &mut i32,
    adjustment: &mut PerExtruderAdjustments,
    node_pos: (i32, i32),
) {
    // GCodeEditor.cpp:46  if (flag && line_idx < adjustment->lines.size())
    // NOTE: C++ compares a signed `int line_idx` against an unsigned `size_t`;
    // because `line_idx` starts at -1 it is only ever used here when non-negative
    // (set to `adjustment->lines.size()` by mark_node_pos). Guard the sign explicitly.
    if *flag && *line_idx >= 0 && (*line_idx as usize) < adjustment.lines.len() {
        // GCodeEditor.cpp:47  CoolingLine &ptr = adjustment->lines[line_idx];
        let ptr = &mut adjustment.lines[*line_idx as usize];
        // GCodeEditor.cpp:48  ptr.outwall_smooth_mark = true;
        ptr.outwall_smooth_mark = true;
        // GCodeEditor.cpp:49  ptr.object_id = node_pos.first;
        ptr.object_id = node_pos.0;
        // GCodeEditor.cpp:50  ptr.cooling_node_id = node_pos.second;
        ptr.cooling_node_id = node_pos.1;
        // GCodeEditor.cpp:51  flag = false;
        *flag = false;
    }
}

// GCodeEditor.cpp:55  static void mark_node_pos(bool &flag, int &line_idx, std::pair<int, int> &node_pos,
//   const std::vector<int> &object_label, int cooling_node_id, int object_id, PerExtruderAdjustments *adjustment)
pub fn mark_node_pos(
    flag: &mut bool,
    line_idx: &mut i32,
    node_pos: &mut (i32, i32),
    object_label: &[i32],
    cooling_node_id: i32,
    object_id: i32,
    adjustment: &PerExtruderAdjustments,
) {
    // GCodeEditor.cpp:58  for (size_t object_idx = 0; object_idx < object_label.size(); ++object_idx)
    for (object_idx, &label) in object_label.iter().enumerate() {
        // GCodeEditor.cpp:59  if (object_label[object_idx] == object_id)
        if label == object_id {
            // GCodeEditor.cpp:60  if (cooling_node_id == -1) break;
            if cooling_node_id == -1 {
                break;
            }
            // GCodeEditor.cpp:61  line_idx = adjustment->lines.size();
            *line_idx = adjustment.lines.len() as i32;
            // GCodeEditor.cpp:62  flag = true;
            *flag = true;
            // GCodeEditor.cpp:63  node_pos.first = object_idx;
            node_pos.0 = object_idx as i32;
            // GCodeEditor.cpp:64  node_pos.second = cooling_node_id;
            node_pos.1 = cooling_node_id;
            // GCodeEditor.cpp:65  break;
            break;
        }
    }
}

// ---------------------------------------------------------------------------
// GCodeEditor class (GCodeEditor.hpp:427-484, GCodeEditor.cpp:19-672)
//
// FLAGGED (blocked, not a logic divergence): The `GCodeEditor` class itself
// (ctor `GCodeEditor(GCode &gcodegen)` and methods `reset` (cpp:31), `process_layer`
// (cpp:71), `parse_layer_gcode` (cpp:100), `write_layer_gcode` (cpp:358)) cannot be
// faithfully ported here because they depend on:
//   * the BambuStudio `GCode` class (`gcodegen.config()`, `gcodegen.writer()`,
//     `writer().toolchange_prefix()`, `writer().extruders()`, `writer().get_position()`),
//     whose Rust counterpart (`crate::gcode::generator::GCode`) has a different shape.
//   * the per-extruder `FullPrintConfig` accessors (`m_config.OPT.get_at(extruder_id)`):
//     the crate's `PrintConfig` is a FLAT single-value struct (e.g. `slow_down_min_speed: f32`
//     rather than a `ConfigOptionFloats` with `.get_at(extruder_id)`), and is missing several
//     options read by `write_layer_gcode`: `fan_min_speed`, `reduce_fan_stop_start_freq`,
//     `additional_cooling_fan_speed`, `close_fan_the_first_x_layers`,
//     `close_additional_fan_first_x_layers`, `additional_fan_full_speed_layer`,
//     `first_x_layer_fan_speed`, `full_fan_speed_layer`, `fan_max_speed`,
//     `fan_cooling_layer_time`, `overhang_fan_speed`, `first_x_layer_part_fan_speed`,
//     `ironing_fan_speed`, `auxiliary_fan`, `pre_start_fan_time`.
//   Reproducing them faithfully requires the F2/foundational config rework (vectorized
//   per-extruder config), which is out of scope for this fidelity audit.
//
// A DIFFERENT, decoupled cooling implementation exists in `crate::gcode::cooling`
// (`CoolingConfig` / `CoolingMove` / `CoolingBuffer`). It is NOT a byte-faithful port of
// these `GCodeEditor` string-processing methods (it works on parsed move structs in `f64`,
// not on raw G-code text), so it should not be treated as the 1:1 equivalent. Once `GCode`
// and the vectorized `FullPrintConfig` accessors are ported, the four methods above can be
// translated 1:1 here, reusing `record_wall_lines` / `mark_node_pos` above,
// `circle::ArcSegment::calc_arc_length` (cpp:244), and `GCodeWriter::set_fan` /
// `set_additional_fan` (cpp:466/475).
// ---------------------------------------------------------------------------

// `GCodeEditor::parse_layer_gcode` (GCodeEditor.cpp:100-349) as the slice runs it: the method of the
// live editor (`crate::gcode::cooling::GCodeEditorState`, whose `process_layer` calls it), moved here,
// to the file paired with GCodeEditor.cpp, in R1027 without a change. It parses into the live
// editor's line and per-extruder types (`cooling::CoolingLine`, `cooling::PostProcAdjustments`), not
// into the value types above.
impl super::cooling::GCodeEditorState {
    /// Parse layer G-code into per-extruder CoolingLine vectors.
    /// Reference: GCodeEditor::parse_layer_gcode() (GCodeEditor.cpp:100-349)
    pub(super) fn parse_layer_gcode(
        &mut self,
        gcode: &str,
        extruder_configs: &[crate::print_config::PerExtruderCoolingConfig],
        toolchange_prefix: &str,
        use_relative_e: bool,
        _object_label: &[i32],
        _spiral_vase: bool,
        _join_z_smooth: bool,
    ) -> (Vec<super::cooling::PostProcAdjustments>, bool) {
        use super::cooling::{
            arc_segment_calc_arc_length, c_atof, calc_arc_length, cooling_layer_time_pin, cooling_length_pin, parse_axis, CoolingLine,
            PostProcAdjustments,
        };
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
                // Tool change line. R1044 COOLING_TOOL_ATOI (faithful): GCodeEditor.cpp 306
                // `(unsigned int)atoi(sline.c_str() + m_toolchange_prefix.size())` reads the leading number of
                // `T1 H-1`; the port's whole-word parse failed on it and kept the old extruder's adjustments.
                let parsed_tool = if crate::faithful_gate("COOLING_TOOL_ATOI") {
                    Ok(c_atoi(&sline[toolchange_prefix.len()..]) as u32)
                } else {
                    sline[toolchange_prefix.len()..].trim().parse::<u32>()
                };
                if crate::probe_enabled("COOLING_TOOL_PROBE") {
                    eprintln!("COOLING_TOOL_PROBE line={:?} parsed={:?} num_extruders={} current={}", sline, parsed_tool, num_extruders, current_extruder);
                }
                if let Ok(new_ext) = parsed_tool {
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
}

/// GCodeEditor.hpp 427-488 `class GCodeEditor`, as the class `GCode` (`crate::g_code::gcode_class`) uses it: the
/// settings are read per filament from the print's configuration, and the auxiliary fans are those of the machine.
/// It works on the lines and per-extruder data the cooling buffer and the smoothing already share
/// (`cooling::CoolingLine`, `cooling::PostProcAdjustments`).
pub struct GCodeEditor {
    // G-code snippet cached for the support layers preceding an object layer.
    m_gcode: String,
    // BBS: X,Y,Z,E,F,I,J
    m_current_pos: [f32; 7],
    // Current known fan speed or -1 if not known yet.
    m_fan_speed: i32,
    // Auxiliary fans of this machine, cached at construction time.
    m_aux_fan_slots: Vec<AuxFanSlot>,
    // Current known speed of each auxiliary fan, or -1 if not known yet.
    m_aux_fan_speeds: Vec<i32>,
    // Per auxiliary fan: the new speed still has to be emitted at the next layer change.
    m_aux_fan_pending_layer_change: Vec<bool>,
    // Printing extruder IDs, zero based.
    m_extruder_ids: Vec<u32>,
    // Highest of m_extruder_ids plus 1.
    m_num_extruders: u32,
    m_toolchange_prefix: String,
    // The PrintConfig slice of GCode::m_config, which is constant during the export.
    m_config: DynamicPrintConfig,
    m_gcode_flavor: GCodeFlavor,
    m_auxiliary_fan: bool,
    m_current_extruder: u32,
    m_parse_gcode_extruder: u32,
    //BBS: current fan speed
    m_current_fan_speed: i32,
    m_set_fan_changing_layer: bool,
    m_set_fan_changing_filament_start: bool,
}

/// GCodeEditor.cpp 414-418 `enum class SetFanType`
#[derive(Clone, Copy, PartialEq, Eq)]
enum SetFanType {
    ChangingLayer,
    ChangingFilament,
}

/// What `change_extruder_set_fan` of `write_layer_gcode` leaves for the lines that follow (GCodeEditor.cpp 408-412).
#[derive(Default)]
struct LayerFans {
    overhang_fan_control: bool,
    overhang_fan_speed: i32,
    ironing_fan_control: bool,
    ironing_fan_speed: i32,
    pre_start_overhang_fan_time: f32,
}

impl GCodeEditor {
    /// GCodeEditor.cpp 19-33 `GCodeEditor::GCodeEditor(GCode &gcodegen)`: `config` is `gcodegen.config()`.
    pub fn new(config: &DynamicPrintConfig, writer: &GCodeWriter) -> Self {
        let m_aux_fan_slots = collect_aux_fan_slots(config);
        let slots = m_aux_fan_slots.len();
        let mut editor = GCodeEditor {
            m_gcode: String::new(),
            m_current_pos: [0.0; 7],
            m_fan_speed: -1,
            m_aux_fan_slots,
            m_aux_fan_speeds: vec![-1; slots],
            m_aux_fan_pending_layer_change: vec![false; slots],
            m_extruder_ids: Vec::new(),
            m_num_extruders: 0,
            m_toolchange_prefix: writer.toolchange_prefix(),
            m_config: config.clone(),
            m_gcode_flavor: writer.config().gcode_flavor,
            m_auxiliary_fan: config.boolean("auxiliary_fan"),
            m_current_extruder: 0,
            m_parse_gcode_extruder: 0,
            m_current_fan_speed: -1,
            m_set_fan_changing_layer: false,
            m_set_fan_changing_filament_start: true,
        };
        editor.reset(&writer.get_position());
        for ex in writer.extruders() {
            editor.m_num_extruders = editor.m_num_extruders.max(ex.id() + 1);
            editor.m_extruder_ids.push(ex.id());
        }
        editor
    }

    /// GCodeEditor.cpp 35-46 `void GCodeEditor::reset(const Vec3d &position)`
    pub fn reset(&mut self, position: &Vec3d) {
        // BBS: add I and J axis to store center of arc
        self.m_current_pos = [0.0; 7];
        self.m_current_pos[0] = position.x as f32;
        self.m_current_pos[1] = position.y as f32;
        self.m_current_pos[2] = position.z as f32;
        self.m_current_pos[4] =
            self.m_config.float_at("travel_speed", get_process_config_idx(&self.m_config, self.m_current_extruder)) as f32;
        self.m_fan_speed = -1;
        self.m_aux_fan_speeds.fill(-1);
        self.m_current_fan_speed = -1;
    }

    /// GCodeEditor.hpp 431-435 `void set_current_extruder(unsigned int extruder_id)`
    pub fn set_current_extruder(&mut self, extruder_id: u32) {
        self.m_current_extruder = extruder_id;
        self.m_parse_gcode_extruder = extruder_id;
    }

    /// GCodeEditor.cpp 75-99 `std::string GCodeEditor::process_layer(...)`
    pub fn process_layer(
        &mut self,
        gcode: String,
        not_set_additional_fan: &mut bool,
        layer_id: usize,
        per_extruder_adjustments: &mut Vec<PostProcAdjustments>,
        object_label: &[i32],
        flush: bool,
        spiral_vase: bool,
    ) -> String {
        // Cache the input G-code.
        if self.m_gcode.is_empty() {
            self.m_gcode = gcode;
        } else {
            self.m_gcode.push_str(&gcode);
        }

        let mut out = String::new();
        if flush {
            // This is either an object layer or the very last print layer. Calculate cool down over the collected support layers
            // and one object layer.
            // record parse gcode info to per_extruder_adjustments
            out = std::mem::take(&mut self.m_gcode);
            *per_extruder_adjustments = self.parse_layer_gcode(&out, not_set_additional_fan, object_label, spiral_vase, layer_id > 0);
        }
        out
    }

    /// GCodeEditor.cpp 101-358 `std::vector<PerExtruderAdjustments> GCodeEditor::parse_layer_gcode(...)`: parse the layer
    /// G-code for the moves, which could be adjusted. Returns the list of parsed lines, bucketed by an extruder.
    fn parse_layer_gcode(
        &mut self,
        gcode: &str,
        not_set_additional_fan: &mut bool,
        object_label: &[i32],
        spiral_vase: bool,
        join_z_smooth: bool,
    ) -> Vec<PostProcAdjustments> {
        let mut per_extruder_adjustments: Vec<PostProcAdjustments> = Vec::with_capacity(self.m_extruder_ids.len());
        let mut map_extruder_to_per_extruder_adjustment = vec![0usize; self.m_num_extruders as usize];
        let cooling_slowdown_logic = self.m_config.ints("cooling_slowdown_logic");
        let cooling_perimeter_transition_distance = self.m_config.floats("cooling_perimeter_transition_distance");
        for (i, &extruder_id) in self.m_extruder_ids.iter().enumerate() {
            let id = extruder_id as usize;
            per_extruder_adjustments.push(PostProcAdjustments {
                extruder_id,
                cooling_slow_down_enabled: self.m_config.bool_at("slow_down_for_layer_cooling", id),
                lines: Vec::new(),
                slow_down_min_speed: self.m_config.float_at("slow_down_min_speed", id) as f32,
                slow_down_layer_time: self.m_config.int_at("slow_down_layer_time", id) as f32,
                // Read ConsistentSurface cooling settings
                cooling_slowdown_logic: cooling_slowdown_logic.get(id).copied().unwrap_or(0),
                cooling_perimeter_transition_distance: cooling_perimeter_transition_distance.get(id).map_or(5.0, |v| *v as f32),
                n_lines_adjustable: 0,
                time_non_adjustable: 0.0,
                time_total: 0.0,
                time_maximum: 0.0,
                idx_line_begin: 0,
                idx_line_end: 0,
            });
            map_extruder_to_per_extruder_adjustment[id] = i;
        }
        let no_slow_down_on_outwalls: Vec<bool> =
            self.m_extruder_ids.iter().map(|&id| self.m_config.bool_at("no_slow_down_for_cooling_on_outwalls", id as usize)).collect();
        let use_relative_e_distances = self.m_config.boolean("use_relative_e_distances");

        let mut current_extruder = self.m_parse_gcode_extruder;
        let mut adjustment = map_extruder_to_per_extruder_adjustment[current_extruder as usize];
        let current_pos = &mut self.m_current_pos;
        // Index of an existing CoolingLine of the current adjustment, which holds the feedrate setting command
        // for a sequence of extrusion moves.
        let mut active_speed_modifier = usize::MAX;
        let mut object_id = -1;
        let mut cooling_node_id = -1;
        let object_id_string = "; OBJECT_ID: ";
        let cooling_node_label = "; COOLING_NODE: ";
        let mut append_wall_ptr = false;
        let mut not_join_cooling = false;
        let mut node_pos = (0, 0);
        let mut line_idx = usize::MAX;
        let mut line_start = 0;
        while line_start < gcode.len() {
            // sline will not contain the trailing '\n'; CoolingLine will contain it.
            let (sline, line_end) = match gcode[line_start..].find('\n') {
                Some(n) => (&gcode[line_start..line_start + n], line_start + n + 1),
                None => (&gcode[line_start..], gcode.len()),
            };
            let mut line = CoolingBufferLine::new(line_start, line_end);
            line_start = line_end;
            if sline.starts_with("G0 ") {
                line.line_type = CoolingLineType::G0;
            } else if sline.starts_with("G1 ") {
                line.line_type = CoolingLineType::G1;
            } else if sline.starts_with("G92 ") {
                line.line_type = CoolingLineType::G92;
            } else if sline.starts_with("G2 ") {
                line.line_type = CoolingLineType::G2;
            } else if sline.starts_with("G3 ") {
                line.line_type = CoolingLineType::G3;
            }
            //BBS: parse object id & node id
            else if let Some(sub) = sline.strip_prefix(object_id_string) {
                object_id = c_atoi(sub);
            } else if let Some(sub) = sline.strip_prefix(cooling_node_label) {
                cooling_node_id = c_atoi(sub);
            } else if sline.contains(";not reset fan") {
                *not_set_additional_fan = true;
            }

            if line.line_type != 0 {
                // G0, G1 or G92
                // Parse the G-code line.
                let mut new_pos = *current_pos;
                let bytes = sline.as_bytes();
                let mut c = 3;
                loop {
                    // Skip whitespaces.
                    while c < bytes.len() && (bytes[c] == b' ' || bytes[c] == b'\t') {
                        c += 1;
                    }
                    if c >= bytes.len() || bytes[c] == b';' {
                        break;
                    }
                    //BBS: Parse the axis.
                    let axis = match bytes[c] {
                        b'X' => Some(0),
                        b'Y' => Some(1),
                        b'Z' => Some(2),
                        b'E' => Some(3),
                        b'F' => Some(4),
                        b'I' => Some(5),
                        b'J' => Some(6),
                        _ => None,
                    };
                    if let Some(axis) = axis {
                        c += 1;
                        new_pos[axis] = c_atof(&sline[c..]) as f32;
                        if axis == 4 {
                            // Convert mm/min to mm/sec.
                            new_pos[4] /= 60.0;
                            if line.line_type & CoolingLineType::G92 == 0 {
                                // This is G0 or G1 line and it sets the feedrate. This mark is used for reducing the duplicate F calls.
                                line.line_type |= CoolingLineType::HAS_F;
                            }
                        } else if axis == 5 || axis == 6 {
                            // BBS: get position of arc center
                            new_pos[axis] += current_pos[axis - 5];
                        }
                    }
                    // Skip this word.
                    while c < bytes.len() && bytes[c] != b' ' && bytes[c] != b'\t' {
                        c += 1;
                    }
                }
                let external_perimeter = sline.contains(";_EXTERNAL_PERIMETER");
                let wipe = sline.contains(";_WIPE");

                if wipe {
                    line.line_type |= CoolingLineType::WIPE;
                }
                if sline.contains(";_EXTRUDE_SET_SPEED") && !wipe && !not_join_cooling {
                    line.line_type |= CoolingLineType::ADJUSTABLE;
                    active_speed_modifier = per_extruder_adjustments[adjustment].lines.len();
                }

                record_wall_line(&mut append_wall_ptr, line_idx, &mut per_extruder_adjustments[adjustment], node_pos);

                if external_perimeter {
                    line.line_type |= CoolingLineType::EXTERNAL_PERIMETER;
                    if no_slow_down_on_outwalls[adjustment] {
                        line.line_type &= !CoolingLineType::ADJUSTABLE; // Dont slowdown external perimeters for layer cooling flag
                    }
                    if line.line_type & CoolingLineType::ADJUSTABLE != 0 && join_z_smooth && !spiral_vase {
                        // BBS: collect outwall info
                        // GCodeEditor.cpp 59-72 mark_node_pos
                        if let Some(object_idx) = object_label.iter().position(|label| *label == object_id) {
                            if cooling_node_id != -1 {
                                line_idx = per_extruder_adjustments[adjustment].lines.len();
                                append_wall_ptr = true;
                                node_pos = (object_idx as i32, cooling_node_id);
                            }
                        }
                    }
                }

                if line.line_type & CoolingLineType::G92 == 0 {
                    //BBS: G0, G1, G2, G3. Calculate the duration.
                    if use_relative_e_distances {
                        // Reset extruder accumulator.
                        current_pos[3] = 0.0;
                    }
                    let mut dif = [0.0f32; 4];
                    for i in 0..4 {
                        dif[i] = new_pos[i] - current_pos[i];
                    }
                    //BBS: support to calculate length of arc
                    let dxy2 = if line.line_type & (CoolingLineType::G2 | CoolingLineType::G3) != 0 {
                        let is_ccw = line.line_type & CoolingLineType::G3 != 0;
                        let dxy = arc_segment_calc_arc_length(
                            (current_pos[0], current_pos[1]),
                            (new_pos[0], new_pos[1]),
                            (new_pos[5], new_pos[6]),
                            is_ccw,
                        );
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
                    line.origin_feedrate = new_pos[4];

                    if line.length > 0.0 {
                        line.time = line.length / line.feedrate;
                    }
                    if line.feedrate == 0.0 {
                        line.time = 0.0;
                    }

                    line.time_max = line.time;
                    let slow_down_min_speed = per_extruder_adjustments[adjustment].slow_down_min_speed;
                    if line.line_type & CoolingLineType::ADJUSTABLE != 0 || active_speed_modifier != usize::MAX {
                        line.time_max = if slow_down_min_speed == 0.0 {
                            f32::MAX
                        } else {
                            crate::libslic3r::cpp_max(line.time, line.length / slow_down_min_speed)
                        };
                    }
                    line.origin_time_max = line.time_max;
                    // BBS: add G2 and G3 support
                    let lines = &mut per_extruder_adjustments[adjustment].lines;
                    if active_speed_modifier < lines.len()
                        && line.line_type & (CoolingLineType::G1 | CoolingLineType::G2 | CoolingLineType::G3) != 0
                    {
                        // Inside the ";_EXTRUDE_SET_SPEED" blocks, there must not be a G1 Fxx entry.
                        let sm = &mut lines[active_speed_modifier];
                        sm.length += line.length;
                        sm.time += line.time;
                        if sm.time_max != f32::MAX {
                            if line.time_max == f32::MAX {
                                sm.time_max = f32::MAX;
                            } else {
                                sm.time_max += line.time_max;
                            }
                            sm.origin_time_max = sm.time_max;
                        }
                        // Don't store this line.
                        line.line_type = 0;
                    }
                }
                *current_pos = new_pos;
            } else if sline.starts_with("; Slow Down Start") {
                not_join_cooling = true;
            } else if sline.starts_with("; Slow Down End") {
                not_join_cooling = false;
            } else if sline.starts_with(";_EXTRUDE_END") {
                line.line_type = CoolingLineType::EXTRUDE_END;
                active_speed_modifier = usize::MAX;
            } else if let Some(number) = sline.strip_prefix(self.m_toolchange_prefix.as_str()) {
                let new_extruder = c_atoi(number) as u32;
                // Only change extruder in case the number is meaningful. User could provide an out-of-range index through custom gcodes - those shall be ignored.
                if (new_extruder as usize) < map_extruder_to_per_extruder_adjustment.len() && new_extruder != current_extruder {
                    // Switch the tool.
                    line.line_type = CoolingLineType::SET_TOOL;
                    current_extruder = new_extruder;
                    adjustment = map_extruder_to_per_extruder_adjustment[current_extruder as usize];
                }
            } else if sline.starts_with(";_OVERHANG_FAN_START") {
                line.line_type = CoolingLineType::OVERHANG_FAN_START;
            } else if sline.starts_with(";_OVERHANG_FAN_END") {
                line.line_type = CoolingLineType::OVERHANG_FAN_END;
            } else if sline.starts_with(";_IRONING_FAN_START") {
                line.line_type = CoolingLineType::IRONING_FAN_START;
            } else if sline.starts_with(";_IRONING_FAN_END") {
                line.line_type = CoolingLineType::IRONING_FAN_END;
            } else if sline.starts_with("G4 ") {
                // Parse the wait time.
                line.line_type = CoolingLineType::G4;
                // `size_t pos_S = sline.find('S', 3)` is never 0: without an S, `pos_S + 1` wraps to the start of the
                // line, whose atof is 0, and the P word is not read.
                line.time = match sline[3..].find('S') {
                    Some(pos) => c_atof(&sline[3 + pos + 1..]) as f32,
                    None => c_atof(sline) as f32,
                };
                line.time_max = line.time;
                line.origin_time_max = line.time_max;
            } else if sline.starts_with(";_FORCE_RESUME_FAN_SPEED") {
                line.line_type = CoolingLineType::FORCE_RESUME_FAN;
            } else if sline.starts_with(";_SET_FAN_SPEED_CHANGING_LAYER") {
                line.line_type = CoolingLineType::SET_FAN_CHANGING_LAYER;
            } else if sline.starts_with("M624") {
                line.line_type = CoolingLineType::OBJECT_START;
            } else if sline.starts_with("M625") {
                line.line_type = CoolingLineType::OBJECT_END;
            } else if sline.contains(";set fan changing filament") {
                line.line_type = CoolingLineType::SET_FAN_CHANGING_FILAMENT;
            } else if sline.contains(";not set fan changing filament") {
                line.line_type = CoolingLineType::NOT_SET_FAN_CHANGING_FILAMENT;
            }
            if line.line_type != 0 {
                per_extruder_adjustments[adjustment].lines.push(line);
            }
        }
        self.m_parse_gcode_extruder = current_extruder;
        per_extruder_adjustments
    }

    /// GCodeEditor.cpp 420-508, the lambda `change_extruder_set_fan` of `write_layer_gcode`. No caller asks for
    /// `SetFanType::sfImmediatelyApply`, the only type that writes G-code here.
    fn change_extruder_set_fan(&mut self, r#type: SetFanType, layer_id: usize, layer_time: f32, not_set_additional_fan: bool, fans: &mut LayerFans) {
        let extruder = self.m_current_extruder as usize;
        let config = &self.m_config;
        let int = |key: &str| config.int_at(key, extruder);
        let fan_min_speed = int("fan_min_speed");
        let mut fan_speed_new = if config.bool_at("reduce_fan_stop_start_freq", extruder) { fan_min_speed } else { 0 };
        //BBS
        let mut close_fan_the_first_x_layers = int("close_fan_the_first_x_layers");
        // Is the fan speed ramp enabled?
        let full_fan_speed_layer = int("full_fan_speed_layer");
        if close_fan_the_first_x_layers <= 0 && full_fan_speed_layer > 0 {
            // When ramping up fan speed from close_fan_the_first_x_layers to full_fan_speed_layer, force close_fan_the_first_x_layers above zero,
            // so there will be a zero fan speed at least at the 1st layer.
            close_fan_the_first_x_layers = 1;
        }
        if layer_id as i32 >= close_fan_the_first_x_layers {
            let fan_max_speed = int("fan_max_speed");
            let slow_down_layer_time = int("slow_down_layer_time") as f32;
            let fan_cooling_layer_time = int("fan_cooling_layer_time") as f32;
            //BBS: always enable the fan speed interpolation according to layer time
            if layer_time < slow_down_layer_time {
                // Layer time very short. Enable the fan to a full throttle.
                fan_speed_new = fan_max_speed;
            } else if layer_time < fan_cooling_layer_time {
                // Layer time quite short. Enable the fan proportionally according to the current layer time.
                let t = ((layer_time - slow_down_layer_time) / (fan_cooling_layer_time - slow_down_layer_time)) as f64;
                fan_speed_new = (t.mul_add(fan_min_speed as f64, (1.0 - t) * fan_max_speed as f64).floor() + 0.5) as i32;
            }
            fans.overhang_fan_speed = int("overhang_fan_speed");
            if layer_id as i32 >= close_fan_the_first_x_layers && layer_id as i32 + 1 < full_fan_speed_layer {
                // Ramp up the fan speed from first_x_layer_part_fan_speed to the layer-time-based speed.
                let factor = ((layer_id + 1) as i32 - close_fan_the_first_x_layers) as f32
                    / (full_fan_speed_layer - close_fan_the_first_x_layers) as f32;
                let first_part_fan = int("first_x_layer_part_fan_speed") as f32;
                let ramp = |speed: i32| ((first_part_fan.mul_add(1.0 - factor, speed as f32 * factor) + 0.5) as i32).clamp(0, 255);
                fan_speed_new = ramp(fan_speed_new);
                fans.overhang_fan_speed = ramp(fans.overhang_fan_speed);
            }

            fans.overhang_fan_control = fans.overhang_fan_speed > fan_speed_new;
            fans.ironing_fan_speed = int("ironing_fan_speed");
            fans.ironing_fan_control = fans.ironing_fan_speed >= 0;
        } else {
            fans.overhang_fan_control = false;
            fans.overhang_fan_speed = 0;
            fans.ironing_fan_control = false;
            fans.ironing_fan_speed = 0;
            fan_speed_new = int("first_x_layer_part_fan_speed");
        }

        // BBS: each auxiliary fan reads its own filament settings
        let aux_fan_speed_new: Vec<i32> = self
            .m_aux_fan_slots
            .iter()
            .map(|slot| {
                if slot.optional {
                    calc_aux_fan_speed(
                        layer_id,
                        int("optional_cooling_fan_speed"),
                        config.float_at("first_x_layer_optional_fan_speed", extruder) as i32,
                        int("close_optional_fan_first_x_layers"),
                        int("optional_fan_full_speed_layer"),
                    )
                } else {
                    calc_aux_fan_speed(
                        layer_id,
                        int("additional_cooling_fan_speed"),
                        config.float_at("first_x_layer_fan_speed", extruder) as i32,
                        int("close_additional_fan_first_x_layers"),
                        int("additional_fan_full_speed_layer"),
                    )
                }
            })
            .collect();

        if fan_speed_new != self.m_fan_speed {
            self.m_fan_speed = fan_speed_new;
            //BBS
            self.m_current_fan_speed = fan_speed_new;
            if r#type == SetFanType::ChangingLayer {
                self.m_set_fan_changing_layer = true;
            }
            //BBS: don't need to handle change filament, because we are always force to resume fan speed when filament change is finished
        }
        //BBS
        for i in 0..self.m_aux_fan_slots.len() {
            // A fan without independent control just mirrors the standard one.
            let speed_new = if self.m_aux_fan_slots[i].independent { aux_fan_speed_new[i] } else { aux_fan_speed_new[0] };
            if speed_new == self.m_aux_fan_speeds[i] {
                continue;
            }

            self.m_aux_fan_speeds[i] = speed_new;
            if r#type == SetFanType::ChangingLayer && !not_set_additional_fan {
                self.m_aux_fan_pending_layer_change[i] = true;
            }
            //BBS: don't need to handle change filament, because we are always force to resume fan speed when filament change is finished
        }
        //BBS: set fan pre start time value
        fans.pre_start_overhang_fan_time =
            if fans.overhang_fan_control { self.m_config.float_at("pre_start_fan_time", extruder) as f32 } else { 0.0 };
    }

    /// GCodeEditor.cpp 377-705 `std::string GCodeEditor::write_layer_gcode(...)`: apply slow down over G-code lines stored
    /// in per_extruder_adjustments, enable fan if needed. Returns the adjusted G-code.
    ///
    /// `layer_id` is the ID of the current layer, used to disable fan for the first n layers; `layer_time` the total time of
    /// this layer after slow down, used to control the fan.
    pub fn write_layer_gcode(
        &mut self,
        gcode: &str,
        not_set_additional_fan: bool,
        layer_id: usize,
        layer_time: f32,
        per_extruder_adjustments: &[PostProcAdjustments],
    ) -> String {
        if gcode.is_empty() {
            return String::new();
        }

        // First sort the adjustment lines by of multiple extruders by their position in the source G-code.
        let mut lines: Vec<&CoolingBufferLine> = per_extruder_adjustments.iter().flat_map(|adj| adj.lines.iter()).collect();
        lines.sort_unstable_by_key(|line| line.line_start);

        // Second generate the adjusted G-code.
        let mut new_gcode = String::with_capacity(gcode.len() * 2);
        let flavor = self.m_gcode_flavor;
        let set_fan = |speed: i32| <GCodeWriter as GCodeWriterSetFanFlavor>::set_fan(flavor, speed as u32);
        let bytes = gcode.as_bytes();

        let mut pos = 0;
        let mut current_feedrate = 0;
        //BBS
        self.m_set_fan_changing_layer = false;
        self.m_aux_fan_pending_layer_change.fill(false);
        let mut fans = LayerFans::default();
        self.change_extruder_set_fan(SetFanType::ChangingLayer, layer_id, layer_time, not_set_additional_fan, &mut fans);

        //BBS: start the fan earlier for overhangs
        let mut cumulative_time = 0.0f32;
        let mut search_time = 0.0f32;

        let mut j = 0;
        for i in 0..lines.len() {
            let line = lines[i];
            if fans.pre_start_overhang_fan_time > 0.0 && fans.overhang_fan_speed > self.m_fan_speed {
                cumulative_time += line.time;
                j = if j < i { i } else { j };
                search_time = if search_time < cumulative_time { cumulative_time } else { search_time };
                // bbs: search for the next overhang line in xx seconds
                while search_time - cumulative_time < fans.pre_start_overhang_fan_time
                    && j < lines.len()
                    && fans.overhang_fan_control
                    && self.m_current_fan_speed < fans.overhang_fan_speed
                {
                    let line_iter = lines[j];
                    //do not change fan speed for changing filament gcode
                    if line_iter.line_type & CoolingLineType::FORCE_RESUME_FAN != 0 {
                        //stop search when find a force resume fan command
                        break;
                    }
                    search_time += line_iter.time;
                    if line_iter.line_type & CoolingLineType::OVERHANG_FAN_START != 0 {
                        self.m_current_fan_speed = fans.overhang_fan_speed;
                        new_gcode += &set_fan(fans.overhang_fan_speed);
                        break;
                    }
                    j += 1;
                }
            }
            let line_start = line.line_start;
            let line_end = line.line_end;
            let is = |flag: u32| line.line_type & flag != 0;
            if line_start > pos {
                new_gcode += &gcode[pos..line_start];
            }
            if is(CoolingLineType::SET_FAN_CHANGING_FILAMENT) {
                self.m_set_fan_changing_filament_start = true;
            } else if is(CoolingLineType::NOT_SET_FAN_CHANGING_FILAMENT) {
                self.m_set_fan_changing_filament_start = false;
            } else if is(CoolingLineType::SET_TOOL) {
                let new_extruder = c_atoi(&gcode[line_start + self.m_toolchange_prefix.len()..line_end]) as u32;
                if new_extruder != self.m_current_extruder {
                    self.m_current_extruder = new_extruder;
                    //BBS: will force to resume fan speed when filament change is finished
                    self.change_extruder_set_fan(SetFanType::ChangingFilament, layer_id, layer_time, not_set_additional_fan, &mut fans);
                    cumulative_time = 0.0;
                    search_time = 0.0;
                }
                new_gcode += &gcode[line_start..line_end];
            } else if is(CoolingLineType::OVERHANG_FAN_START) {
                if fans.overhang_fan_control && self.m_current_fan_speed < fans.overhang_fan_speed {
                    //BBS
                    self.m_current_fan_speed = fans.overhang_fan_speed;
                    new_gcode += &set_fan(fans.overhang_fan_speed);
                }
            } else if is(CoolingLineType::OVERHANG_FAN_END) {
                if fans.overhang_fan_control {
                    //BBS
                    self.m_current_fan_speed = self.m_fan_speed;
                    new_gcode += &set_fan(self.m_fan_speed);
                }
            } else if is(CoolingLineType::IRONING_FAN_START) {
                if fans.ironing_fan_control && self.m_current_fan_speed != fans.ironing_fan_speed {
                    self.m_current_fan_speed = fans.ironing_fan_speed;
                    new_gcode += &set_fan(fans.ironing_fan_speed);
                }
            } else if is(CoolingLineType::IRONING_FAN_END) {
                if fans.ironing_fan_control {
                    self.m_current_fan_speed = self.m_fan_speed;
                    new_gcode += &set_fan(self.m_fan_speed);
                }
            } else if is(CoolingLineType::FORCE_RESUME_FAN) {
                //BBS: force to write a fan speed command again
                if self.m_current_fan_speed != -1 {
                    new_gcode += &set_fan(self.m_current_fan_speed);
                }
                if self.m_set_fan_changing_filament_start && self.m_auxiliary_fan {
                    for (slot, &speed) in self.m_aux_fan_slots.iter().zip(&self.m_aux_fan_speeds) {
                        if speed != -1 {
                            new_gcode += &GCodeWriter::set_additional_fan(slot.gcode_index, speed as u32);
                        }
                    }
                }
            } else if is(CoolingLineType::SET_FAN_CHANGING_LAYER) {
                //BBS: check whether fan speed need to changed when change layer
                if self.m_current_fan_speed != -1 && self.m_set_fan_changing_layer {
                    new_gcode += &set_fan(self.m_current_fan_speed);
                    self.m_set_fan_changing_layer = false;
                }
                if self.m_auxiliary_fan {
                    for i in 0..self.m_aux_fan_slots.len() {
                        if self.m_aux_fan_speeds[i] != -1 && self.m_aux_fan_pending_layer_change[i] {
                            new_gcode += &GCodeWriter::set_additional_fan(self.m_aux_fan_slots[i].gcode_index, self.m_aux_fan_speeds[i] as u32);
                            self.m_aux_fan_pending_layer_change[i] = false;
                        }
                    }
                }
            } else if is(CoolingLineType::EXTRUDE_END) {
                // Just remove this comment.
            } else if is(CoolingLineType::ADJUSTABLE | CoolingLineType::EXTERNAL_PERIMETER | CoolingLineType::WIPE | CoolingLineType::HAS_F) {
                let is_marked = is(CoolingLineType::ADJUSTABLE | CoolingLineType::EXTERNAL_PERIMETER | CoolingLineType::WIPE);
                // Find the start of a comment, or roll to the end of line.
                let mut end = line_start;
                while end < line_end && bytes[end] != b';' {
                    end += 1;
                }
                // Find the 'F' word.
                let mut fpos = gcode[line_start + 2..].find(" F").map_or(gcode.len(), |n| line_start + 2 + n + 2);
                // Modify the F word of the current G-code line.
                let mut modify = false;
                // Remove the F word from the current G-code line.
                let mut remove = false;
                let new_feedrate =
                    if line.slowdown { (60.0f64.mul_add(line.feedrate as f64, 0.5)).floor() as i32 } else { c_atoi(&gcode[fpos..]) };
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
                        while f > line_start && (bytes[f] == b' ' || bytes[f] == b'\t') {
                            f -= 1;
                        }

                        if f - line_start == 1 && bytes[line_start] == b'G' && (bytes[f] == b'1' || bytes[f] == b'0') {
                            // BBS: only remain "G1" or "G0" of this line after remove 'F' part, don't save
                        } else {
                            // Append up to the F word, without the trailing whitespace.
                            new_gcode += &gcode[line_start..f + 1];
                        }
                    }
                    // Skip the non-whitespaces of the F parameter up the comment or end of line.
                    while fpos != end && fpos < bytes.len() && bytes[fpos] != b' ' && bytes[fpos] != b';' && bytes[fpos] != b'\n' {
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
                        if is(CoolingLineType::EXTERNAL_PERIMETER) {
                            comment = comment.replace(";_EXTERNAL_PERIMETER", "");
                        }
                        if is(CoolingLineType::WIPE) {
                            comment = comment.replace(";_WIPE", "");
                        }
                        new_gcode += &comment;
                    } else {
                        // Just attach the rest of the source line.
                        new_gcode += &gcode[end..line_end];
                    }
                }
            } else if is(CoolingLineType::OBJECT_START) {
                // GCodeEditor.cpp:688-693 (pin 7aff212). BBS: the pre-start overhang fan command may be written inside
                // the previous M624/M625 region. If that region is skipped by the firmware, the command is skipped
                // too, so re-send the current fan speed after every M624 to keep the fan correct. The pin before
                // re-sent it only while it was above the layer's fan speed.
                new_gcode += &gcode[line_start..line_end];
                if fans.pre_start_overhang_fan_time > 0.0
                    && if crate::pin_7aff212!("GCODE_EDITOR") { self.m_current_fan_speed != -1 } else { self.m_current_fan_speed > self.m_fan_speed }
                {
                    new_gcode += &set_fan(self.m_current_fan_speed);
                }
            } else if is(CoolingLineType::OBJECT_END) {
                // GCodeEditor.cpp:694-697 (pin 7aff212). BBS: keep the fan speed unchanged at M625. Lowering it here
                // would cancel the pre-started fan before the overhang is reached, e.g. when a timelapse M624/M625
                // pair is inserted in the middle of an object.
                if !crate::pin_7aff212!("GCODE_EDITOR") && fans.pre_start_overhang_fan_time > 0.0 && self.m_current_fan_speed > self.m_fan_speed {
                    new_gcode += &set_fan(self.m_fan_speed);
                }
                new_gcode += &gcode[line_start..line_end];
            } else {
                new_gcode += &gcode[line_start..line_end];
            }
            pos = line_end;
        }
        if pos < gcode.len() {
            new_gcode += &gcode[pos..];
        }

        new_gcode
    }
}

/// GCodeEditor.cpp 48-57 `static void record_wall_lines(...)` on the lines of the cooling buffer.
fn record_wall_line(flag: &mut bool, line_idx: usize, adjustment: &mut PostProcAdjustments, node_pos: (i32, i32)) {
    if *flag && line_idx < adjustment.lines.len() {
        let line = &mut adjustment.lines[line_idx];
        line.outwall_smooth_mark = true;
        line.object_id = node_pos.0;
        line.cooling_node_id = node_pos.1;
        *flag = false;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_cooling_line_new() {
        let line = CoolingLine::new(CoolingLineType::G1 | CoolingLineType::ADJUSTABLE, 0, 10);
        assert!(!line.slowdown);
        assert_eq!(line.object_id, -1);
    }

    #[test]
    fn test_cooling_line_adjustable() {
        let mut line = CoolingLine::new(CoolingLineType::G1 | CoolingLineType::ADJUSTABLE, 0, 10);
        line.time = 1.0;
        line.time_max = 2.0;
        assert!(line.adjustable());

        line.time = 2.0;
        assert!(!line.adjustable());
    }

    #[test]
    fn test_per_extruder_adjustments() {
        let mut adj = PerExtruderAdjustments::new();
        let mut line = CoolingLine::new(CoolingLineType::G1 | CoolingLineType::ADJUSTABLE, 0, 10);
        line.time = 1.0;
        line.time_max = 3.0;
        line.length = 10.0;
        line.feedrate = 10.0;
        adj.lines.push(line);

        assert!((adj.elapsed_time_total() - 1.0).abs() < 0.001);
    }

    #[test]
    fn test_adjustable_feature_type() {
        let feat = AdjustableFeatureType::EXTERNAL_PERIMETERS
            | AdjustableFeatureType::FIRST_INTERNAL_PERIMETERS;
        assert!(feat.contains(AdjustableFeatureType::EXTERNAL_PERIMETERS));
        assert!(!AdjustableFeatureType::NONE.contains(AdjustableFeatureType::EXTERNAL_PERIMETERS));
    }

    #[test]
    fn test_mark_and_record_wall_lines() {
        // GCodeEditor.cpp:44-68: mark_node_pos records (object_idx, cooling_node_id) into
        // node_pos and points line_idx at the next line to be appended; record_wall_lines then
        // stamps the line that lands at that index.
        let mut adj = PerExtruderAdjustments::new();
        adj.lines
            .push(CoolingLine::new(CoolingLineType::G1 | CoolingLineType::ADJUSTABLE, 0, 10));

        let object_label = [7i32, 42i32];
        let mut flag = false;
        let mut line_idx: i32 = -1;
        let mut node_pos = (-1i32, -1i32);

        // object_id 42 is at object_idx 1, cooling_node_id 3 -> records, line_idx = lines.len()
        mark_node_pos(&mut flag, &mut line_idx, &mut node_pos, &object_label, 3, 42, &adj);
        assert!(flag);
        assert_eq!(line_idx, 1);
        assert_eq!(node_pos, (1, 3));

        // Append the line that mark_node_pos targeted, then record onto it.
        adj.lines
            .push(CoolingLine::new(CoolingLineType::G1 | CoolingLineType::EXTERNAL_PERIMETER, 11, 21));
        record_wall_lines(&mut flag, &mut line_idx, &mut adj, node_pos);
        assert!(!flag); // cleared after recording
        assert!(adj.lines[1].outwall_smooth_mark);
        assert_eq!(adj.lines[1].object_id, 1);
        assert_eq!(adj.lines[1].cooling_node_id, 3);

        // cooling_node_id == -1 must not arm the flag (cpp:60).
        let mut flag2 = false;
        let mut idx2: i32 = -1;
        let mut np2 = (-1i32, -1i32);
        mark_node_pos(&mut flag2, &mut idx2, &mut np2, &object_label, -1, 7, &adj);
        assert!(!flag2);
        assert_eq!(idx2, -1);
    }

    #[test]
    fn test_sort_lines_by_decreasing_feedrate() {
        let mut adj = PerExtruderAdjustments::new();
        for (fr, t, tmax) in [(100.0f32, 1.0f32, 2.0f32), (200.0, 1.0, 2.0)] {
            let mut line =
                CoolingLine::new(CoolingLineType::G1 | CoolingLineType::ADJUSTABLE, 0, 10);
            line.feedrate = fr;
            line.time = t;
            line.time_max = tmax;
            line.length = fr * t;
            adj.lines.push(line);
        }
        adj.sort_lines_by_decreasing_feedrate();
        assert_eq!(adj.n_lines_adjustable, 2);
        assert_eq!(adj.lines[0].feedrate, 200.0);
    }
}

/// GCodeEditor.cpp 360-375 `static int calc_aux_fan_speed(size_t layer_id, int target_speed, int initial_layer_speed,
/// int initial_layers, int full_speed_layer)`: ramps one auxiliary fan from its initial-layer speed up to its target
/// speed; below `initial_layers` the initial-layer speed, then interpolated in float up to `full_speed_layer`, then the
/// target. `float(a) * (1.0f - factor) + float(b) * factor + 0.5f` is one expression: clang fuses the left product
/// (`fma(a, 1 - factor, b * factor)`) and adds 0.5f after (tests/g_code_editor_aux_fan_native_parity.rs).
pub fn calc_aux_fan_speed(
    layer_id: usize,
    target_speed: i32,
    initial_layer_speed: i32,
    initial_layers: i32,
    full_speed_layer: i32,
) -> i32 {
    // GCodeEditor.cpp 366-367
    if (layer_id as i32) < initial_layers {
        return initial_layer_speed;
    }
    // GCodeEditor.cpp 369-372
    if (layer_id as i32) + 1 < full_speed_layer && full_speed_layer > initial_layers {
        let factor = (((layer_id + 1) as i32) - initial_layers) as f32 / (full_speed_layer - initial_layers) as f32;
        let v = (initial_layer_speed as f32).mul_add(1.0f32 - factor, target_speed as f32 * factor) + 0.5f32;
        return (v as i32).clamp(0, 100);
    }
    // GCodeEditor.cpp 374
    target_speed
}

/// C's `atoi` (as libc's `strtol(s, NULL, 10)` cast to int): leading white space, an optional sign, the decimal
/// digits that follow; 0 without digits. GCodeEditor.cpp 306 and 552 read a tool change's number with it.
pub(crate) fn c_atoi(s: &str) -> i32 {
    let bytes = s.as_bytes();
    let mut k = 0;
    while k < bytes.len() && matches!(bytes[k], b' ' | b'\t' | b'\n' | b'\r' | 0x0b | 0x0c) {
        k += 1;
    }
    let negative = k < bytes.len() && bytes[k] == b'-';
    if k < bytes.len() && (bytes[k] == b'-' || bytes[k] == b'+') {
        k += 1;
    }
    let mut value: i64 = 0;
    while k < bytes.len() && bytes[k].is_ascii_digit() {
        value = (value * 10 + (bytes[k] - b'0') as i64).min(i64::from(i32::MAX) + 1);
        k += 1;
    }
    let value = if negative { -value } else { value };
    value.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32
}

#[cfg(test)]
mod c_atoi_tests {
    use super::c_atoi;

    /// GCodeEditor.cpp 306: `atoi("1 H-1")` is 1, `atoi("1001 O0")` 1001, `atoi(" 2")` 2, `atoi("x")` 0.
    #[test]
    fn atoi_reads_the_leading_number() {
        assert_eq!(c_atoi("1 H-1"), 1);
        assert_eq!(c_atoi("0 H-1"), 0);
        assert_eq!(c_atoi("1001 O0"), 1001);
        assert_eq!(c_atoi(" 2"), 2);
        assert_eq!(c_atoi("x"), 0);
        assert_eq!(c_atoi("-1"), -1);
        assert_eq!(c_atoi("65535"), 65535);
    }
}
