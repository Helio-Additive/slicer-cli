//! OrcaSlicer's `GCode/GCodeProcessor.cpp` and `.hpp`: the reader of the finished G-code, which estimates the print
//! time, adds up the filament and writes both back into the text (`M73`, the comments of the header).
//!
//! Bambu Studio's processor is another one by now (its printers have several extruders and nozzles), so this one is
//! ported whole. The plain types of the result are the shared crate's, whose `filaments_count`, `total_filament_changes`
//! and `time` are `extruders_count`, `total_filamentchanges` and `time` here; the travelled distance of a move, which only
//! the preview reads, has no place in them and is left out.
//!
//! Not here: the settings of Simplify3D's and SuperSlicer's G-code and the comments of the foreign slicers (cpp:1422-1552,
//! 2130-2575). `Producers` lists none of them, so the C++ never gets there either.

mod kinematics;
mod post_process;

use libslic3r_snapmaker::config_access::ConfigAccess;
use crate::g_code_writer::{gcode_flavor, GCodeWriter};
use crate::print_config::enums::GCodeFlavor;
use kinematics::{max_allowable_speed, TimeBlock, TimeMachine};
use libslic3r::circle::{ArcSegment, Circle};
use libslic3r::config::{ConfigBase, ConfigOptionPoints, ConfigOptionResolver, ForwardCompatibilitySubstitutionRule};
use libslic3r::custom_g_code::{Item, Type as CustomGCodeType};
use libslic3r::extrusion_entity::ExtrusionRole as SharedRole;
use libslic3r::g_code_reader::{Axis, GCodeLine, GCodeReader};
use libslic3r::gcode::g_code_processor::{
    self as shared, klipper_regex_value, parse_number, AxisCoords, CachedPosition, CpColor, EMovePathType, EMoveType, EPositioningType,
    ETimeMode, EUnits, MachineLimits, Mode, MoveVertex, SeamsDetector, SliceWarning,
};
use libslic3r::print_config::config_def::{static_print_config_defaults, DynamicPrintConfig};
use libslic3r::triangle_mesh::Vec3f;
use libslic3r::libslic3r::EPSILON;
use libslic3r::log_crate as log;
use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::ops::{Deref, DerefMut};

/// GCodeProcessor.hpp:22-26, the texts the warnings of a slice are known by.
pub const NOZZLE_HRC_CHECKER: &str = "the_actual_nozzle_hrc_smaller_than_the_required_nozzle_hrc";
pub const BED_TEMP_TOO_HIGH_THAN_FILAMENT: &str = "bed_temperature_too_high_than_filament";
pub const NOT_SUPPORT_TRADITIONAL_TIMELAPSE: &str = "not_support_traditional_timelapse";
pub const NOT_GENERATE_TIMELAPSE: &str = "not_generate_timelapse";
pub const LONG_RETRACTION_WHEN_CUT: &str = "activate_long_retraction_when_cut";

// GCodeProcessor.cpp:33-51
const DEFAULT_TOOLPATH_WIDTH: f32 = 0.4;
const DEFAULT_TOOLPATH_HEIGHT: f32 = 0.2;
const INCHES_TO_MM: f32 = 25.4;
const MMMIN_TO_MMSEC: f32 = 1.0 / 60.0;
/// 0.0125mm tolerance for drawing arc
const DRAW_ARC_TOLERANCE: f32 = 0.0125;
/// Prusa Firmware 1_75mm_MK2
const DEFAULT_ACCELERATION: f32 = 1500.0;
const DEFAULT_RETRACT_ACCELERATION: f32 = 1500.0;
const DEFAULT_TRAVEL_ACCELERATION: f32 = 1250.0;
const MIN_EXTRUDERS_COUNT: usize = 5;
const DEFAULT_FILAMENT_DIAMETER: f32 = 1.75;
const DEFAULT_FILAMENT_HRC: i32 = 0;
const DEFAULT_FILAMENT_DENSITY: f32 = 1.245;
const DEFAULT_FILAMENT_COST: f32 = 29.99;
const DEFAULT_FILAMENT_VITRIFICATION_TEMPERATURE: i32 = 0;

/// GCodeProcessor.cpp:97-101
const FLUSH_START_TAG: &str = " FLUSH_START";
const FLUSH_END_TAG: &str = " FLUSH_END";
/// Orca: External device purge tag
const EXTERNAL_PURGE_TAG: &str = " EXTERNAL_PURGE";

/// GCodeProcessor.cpp:103-104 `Wipe_Width`, `Wipe_Height`
pub const WIPE_WIDTH: f32 = 0.05;
pub const WIPE_HEIGHT: f32 = 0.05;

/// The places of the axes in [`AxisCoords`].
const X: usize = 0;
const Y: usize = 1;
const Z: usize = 2;
const E: usize = 3;
const AXES: [Axis; 4] = [Axis::X, Axis::Y, Axis::Z, Axis::E];

/// `ETimeMode::Normal` and `ETimeMode::Stealth` as places in an array.
const NORMAL: usize = ETimeMode::Normal as usize;
const STEALTH: usize = ETimeMode::Stealth as usize;

/// GCodeProcessor.hpp:278-298 `enum class ETags`
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ETags {
    Role,
    WipeStart,
    WipeEnd,
    Height,
    Width,
    LayerChange,
    ColorChange,
    PausePrint,
    CustomCode,
    FirstLineM73Placeholder,
    LastLineM73Placeholder,
    EstimatedPrintingTimePlaceholder,
    TotalLayerNumberPlaceholder,
    ManualToolChange,
    DuringPrintExhaustFan,
    WipeTowerStart,
    WipeTowerEnd,
    PaChange,
    PrintTimeTotalSecPlaceholder,
    PrintTimeDayPlaceholder,
    PrintTimeHourPlaceholder,
    PrintTimeMinutePlaceholder,
    PrintTimeSecPlaceholder,
    UsedFilamentLengthPlaceholder,
    NormalPrintTimePlaceholder,
    SilentPrintTimePlaceholder,
    TotalWeightPlaceholder,
    TotalCostPlaceholder,
    TotalWipeTowerCostPlaceholder,
    TotalWipeTowerFilamentPlaceholder,
}

/// GCodeProcessor.cpp:55-74 `Reserved_Tags`, for a Bambu Lab printer.
pub const RESERVED_TAGS: [&str; 30] = [
    " FEATURE: ",
    " WIPE_START",
    " WIPE_END",
    " LAYER_HEIGHT: ",
    " LINE_WIDTH: ",
    " CHANGE_LAYER",
    " COLOR_CHANGE",
    " PAUSE_PRINTING",
    " CUSTOM_GCODE",
    "_GP_FIRST_LINE_M73_PLACEHOLDER",
    "_GP_LAST_LINE_M73_PLACEHOLDER",
    "_GP_ESTIMATED_PRINTING_TIME_PLACEHOLDER",
    "_GP_TOTAL_LAYER_NUMBER_PLACEHOLDER",
    " MANUAL_TOOL_CHANGE ",
    "_DURING_PRINT_EXHAUST_FAN",
    " WIPE_TOWER_START",
    " WIPE_TOWER_END",
    " PA_CHANGE:",
    "@PRINT_TIME_TOTAL_SEC@",
    "@PRINT_TIME_DAY@",
    "@PRINT_TIME_HOUR@",
    "@PRINT_TIME_MINUTE@",
    "@PRINT_TIME_SEC@",
    "@USED_FILAMENT_LENGTH@",
    "@NORMAL_PRINT_TIME@",
    "@SILENT_PRINT_TIME@",
    "@TOTAL_WEIGHT@",
    "@TOTAL_COST@",
    "@TOTAL_WIPE_TOWER_COST@",
    "@TOTAL_WIPE_TOWER_FILAMENT@",
];

/// GCodeProcessor.cpp:76-95 `Reserved_Tags_compatible`, for any other printer.
pub const RESERVED_TAGS_COMPATIBLE: [&str; 30] = [
    "TYPE:",
    "WIPE_START",
    "WIPE_END",
    "HEIGHT:",
    "WIDTH:",
    "LAYER_CHANGE",
    "COLOR_CHANGE",
    "PAUSE_PRINT",
    "CUSTOM_GCODE",
    "_GP_FIRST_LINE_M73_PLACEHOLDER",
    "_GP_LAST_LINE_M73_PLACEHOLDER",
    "_GP_ESTIMATED_PRINTING_TIME_PLACEHOLDER",
    "_GP_TOTAL_LAYER_NUMBER_PLACEHOLDER",
    " MANUAL_TOOL_CHANGE ",
    "_DURING_PRINT_EXHAUST_FAN",
    " WIPE_TOWER_START",
    " WIPE_TOWER_END",
    " PA_CHANGE:",
    "@PRINT_TIME_TOTAL_SEC@",
    "@PRINT_TIME_DAY@",
    "@PRINT_TIME_HOUR@",
    "@PRINT_TIME_MINUTE@",
    "@PRINT_TIME_SEC@",
    "@USED_FILAMENT_LENGTH@",
    "@NORMAL_PRINT_TIME@",
    "@SILENT_PRINT_TIME@",
    "@TOTAL_WEIGHT@",
    "@TOTAL_COST@",
    "@TOTAL_WIPE_TOWER_COST@",
    "@TOTAL_WIPE_TOWER_FILAMENT@",
];

fn reserved_tags(is_bbl_printer: bool) -> &'static [&'static str; 30] {
    if is_bbl_printer {
        &RESERVED_TAGS
    } else {
        &RESERVED_TAGS_COMPATIBLE
    }
}

/// GCodeProcessor.hpp:300. The C++ keeps the kind of the printer in the static `s_IsBBLPrinter`.
pub fn reserved_tag(tag: ETags, is_bbl_printer: bool) -> &'static str {
    reserved_tags(is_bbl_printer)[tag as usize]
}

/// GCodeProcessor.cpp:627-650: the first comment of `gcode` that begins with a reserved tag.
pub fn contains_reserved_tag(gcode: &str, is_bbl_printer: bool) -> Option<String> {
    let mut found_tag = Vec::new();
    contains_reserved_tags(gcode, 1, &mut found_tag, is_bbl_printer);
    found_tag.pop()
}

/// GCodeProcessor.cpp:652-684: whether `gcode` holds comments that begin with a reserved tag; the first `max_count` of
/// them are added to `found_tag`.
pub fn contains_reserved_tags(gcode: &str, max_count: usize, found_tag: &mut Vec<String>, is_bbl_printer: bool) -> bool {
    let max_count = max_count.max(1);
    let mut ret = false;
    GCodeReader::new().parse_buffer(gcode, |parser, line| {
        let raw = line.raw();
        if raw.len() > 2 && raw.starts_with(';') {
            let comment = &raw[1..];
            for tag in reserved_tags(is_bbl_printer) {
                if comment.starts_with(tag) {
                    ret = true;
                    found_tag.push(comment.to_string());
                    if found_tag.len() == max_count {
                        parser.quit_parsing();
                        return;
                    }
                }
            }
        }
    });
    ret
}

/// ExtrusionEntity.hpp:20-43 `enum ExtrusionRole`, with the internal bridge the shared enumeration does not have, in the
/// order of this engine: the times and volumes of the roles are listed by it.
#[repr(u8)]
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
pub enum ExtrusionRole {
    None,
    Perimeter,
    ExternalPerimeter,
    OverhangPerimeter,
    InternalInfill,
    SolidInfill,
    TopSolidInfill,
    BottomSurface,
    Ironing,
    BridgeInfill,
    InternalBridgeInfill,
    GapFill,
    Skirt,
    Brim,
    SupportMaterial,
    SupportMaterialInterface,
    SupportTransition,
    WipeTower,
    Custom,
    Mixed,
}

impl ExtrusionRole {
    /// Every role with its text (ExtrusionEntity.cpp:562-588) and the shared role that stands for it.
    const ALL: [(ExtrusionRole, &'static str, SharedRole); 20] = [
        (ExtrusionRole::None, "Undefined", SharedRole::None),
        (ExtrusionRole::Perimeter, "Inner wall", SharedRole::Perimeter),
        (ExtrusionRole::ExternalPerimeter, "Outer wall", SharedRole::ExternalPerimeter),
        (ExtrusionRole::OverhangPerimeter, "Overhang wall", SharedRole::OverhangPerimeter),
        (ExtrusionRole::InternalInfill, "Sparse infill", SharedRole::InternalInfill),
        (ExtrusionRole::SolidInfill, "Internal solid infill", SharedRole::SolidInfill),
        (ExtrusionRole::TopSolidInfill, "Top surface", SharedRole::TopSolidInfill),
        (ExtrusionRole::BottomSurface, "Bottom surface", SharedRole::BottomSurface),
        (ExtrusionRole::Ironing, "Ironing", SharedRole::Ironing),
        (ExtrusionRole::BridgeInfill, "Bridge", SharedRole::BridgeInfill),
        (ExtrusionRole::InternalBridgeInfill, "Internal Bridge", SharedRole::BridgeInfill),
        (ExtrusionRole::GapFill, "Gap infill", SharedRole::GapFill),
        (ExtrusionRole::Skirt, "Skirt", SharedRole::Skirt),
        (ExtrusionRole::Brim, "Brim", SharedRole::Brim),
        (ExtrusionRole::SupportMaterial, "Support", SharedRole::SupportMaterial),
        (ExtrusionRole::SupportMaterialInterface, "Support interface", SharedRole::SupportMaterialInterface),
        (ExtrusionRole::SupportTransition, "Support transition", SharedRole::SupportTransition),
        (ExtrusionRole::WipeTower, "Prime tower", SharedRole::WipeTower),
        (ExtrusionRole::Custom, "Custom", SharedRole::Custom),
        (ExtrusionRole::Mixed, "Multiple", SharedRole::Mixed),
    ];

    /// `erCount`
    pub const COUNT: usize = Self::ALL.len();

    fn shared(self) -> SharedRole {
        Self::ALL[self as usize].2
    }

    /// ExtrusionEntity.cpp:562-588 `ExtrusionEntity::role_to_string`
    pub fn to_str(self) -> &'static str {
        Self::ALL[self as usize].1
    }

    /// ExtrusionEntity.cpp:590-637 `ExtrusionEntity::string_to_role`
    pub fn from_string(role: &str) -> Self {
        Self::ALL.iter().skip(1).find(|(_, text, _)| *text == role).map_or(ExtrusionRole::None, |(role, ..)| *role)
    }
}

/// GCodeProcessor.cpp:110-114
fn set_option_value(option: &mut [f32], id: usize, value: f32) {
    if let Some(option) = option.get_mut(id) {
        *option = value;
    }
}

/// GCodeProcessor.cpp:116-120
fn get_option_value(option: &[f32], id: usize) -> f32 {
    option.get(id).or(option.last()).copied().unwrap_or(0.0)
}

fn sqr(x: f32) -> f32 {
    x * x
}

fn sqr_f64(x: f64) -> f64 {
    x * x
}

/// Eigen's `Vec3f::squaredNorm()`: the sum of three numbers is split in halves, the first with one.
fn squared_norm(v: [f32; 3]) -> f32 {
    v[0] * v[0] + (v[1] * v[1] + v[2] * v[2])
}

/// `Vec3f::norm()`
fn norm(v: [f32; 3]) -> f32 {
    squared_norm(v).sqrt()
}

/// `Vec3f::normalize()`
fn normalized(v: [f32; 3]) -> [f32; 3] {
    let z = squared_norm(v);
    if z > 0.0 {
        let n = z.sqrt();
        [v[0] / n, v[1] / n, v[2] / n]
    } else {
        v
    }
}

fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn add(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

/// GCodeProcessor.hpp:504-526 `struct TimeProcessor`
pub struct TimeProcessor {
    /// extruder_id is currently used to correctly calculate filament load / unload times into the total print time.
    /// This is currently only really used by the MK3 MMU2:
    /// extruder_unloaded = true means no filament is loaded yet, all the filaments are parked in the MK3 MMU2 unit.
    extruder_unloaded: bool,
    /// allow to skip the lines M201/M203/M204/M205 generated by GCode::print_machine_envelope() for non-Normal time
    /// estimate mode
    machine_envelope_processing_enabled: bool,
    machine_limits: MachineLimits,
    // Additional load / unload times for a filament exchange sequence.
    filament_load_times: f32,
    filament_unload_times: f32,
    /// Orca: time for tool change
    machine_tool_change_time: f32,
    pub machines: [TimeMachine; ETimeMode::COUNT],
}

impl TimeProcessor {
    /// GCodeProcessor.cpp:402-417 `TimeProcessor::reset()`
    fn new() -> Self {
        let mut machines: [TimeMachine; ETimeMode::COUNT] = Default::default();
        machines[NORMAL].enabled = true;
        TimeProcessor {
            extruder_unloaded: true,
            machine_envelope_processing_enabled: false,
            machine_limits: machine_envelope_config(static_print_config_defaults("MachineEnvelopeConfig")),
            filament_load_times: 0.0,
            filament_unload_times: 0.0,
            machine_tool_change_time: 0.0,
            machines,
        }
    }
}

/// The members of `MachineEnvelopeConfig` the time estimate reads. `machine_max_junction_deviation` is none of them.
fn machine_envelope_config(config: &DynamicPrintConfig) -> MachineLimits {
    let floats = |key: &str| config.floats(key).iter().map(|&v| v as f32).collect();
    MachineLimits {
        machine_max_acceleration_x: floats("machine_max_acceleration_x"),
        machine_max_acceleration_y: floats("machine_max_acceleration_y"),
        machine_max_acceleration_z: floats("machine_max_acceleration_z"),
        machine_max_acceleration_e: floats("machine_max_acceleration_e"),
        machine_max_acceleration_extruding: floats("machine_max_acceleration_extruding"),
        machine_max_acceleration_retracting: floats("machine_max_acceleration_retracting"),
        machine_max_acceleration_travel: floats("machine_max_acceleration_travel"),
        machine_max_speed_x: floats("machine_max_speed_x"),
        machine_max_speed_y: floats("machine_max_speed_y"),
        machine_max_speed_z: floats("machine_max_speed_z"),
        machine_max_speed_e: floats("machine_max_speed_e"),
        machine_max_jerk_x: floats("machine_max_jerk_x"),
        machine_max_jerk_y: floats("machine_max_jerk_y"),
        machine_max_jerk_z: floats("machine_max_jerk_z"),
        machine_max_jerk_e: floats("machine_max_jerk_e"),
        machine_min_extruding_rate: floats("machine_min_extruding_rate"),
        machine_min_travel_rate: floats("machine_min_travel_rate"),
    }
}

/// The limits of one time mode (GCodeProcessor.cpp:4834-4889).
#[derive(Clone, Copy)]
struct Limits<'a> {
    machine_limits: &'a MachineLimits,
    mode: usize,
}

impl Limits<'_> {
    fn minimum_feedrate(&self, feedrate: f32) -> f32 {
        Self::minimum(&self.machine_limits.machine_min_extruding_rate, self.mode, feedrate)
    }

    fn minimum_travel_feedrate(&self, feedrate: f32) -> f32 {
        Self::minimum(&self.machine_limits.machine_min_travel_rate, self.mode, feedrate)
    }

    fn minimum(option: &[f32], mode: usize, feedrate: f32) -> f32 {
        if option.is_empty() {
            return feedrate;
        }
        feedrate.max(get_option_value(option, mode))
    }

    fn axis_max_feedrate(&self, axis: usize) -> f32 {
        let l = self.machine_limits;
        get_option_value([&l.machine_max_speed_x, &l.machine_max_speed_y, &l.machine_max_speed_z, &l.machine_max_speed_e][axis], self.mode)
    }

    fn axis_max_acceleration(&self, axis: usize) -> f32 {
        let l = self.machine_limits;
        let options =
            [&l.machine_max_acceleration_x, &l.machine_max_acceleration_y, &l.machine_max_acceleration_z, &l.machine_max_acceleration_e];
        get_option_value(options[axis], self.mode)
    }

    fn axis_max_jerk(&self, axis: usize) -> f32 {
        let l = self.machine_limits;
        get_option_value([&l.machine_max_jerk_x, &l.machine_max_jerk_y, &l.machine_max_jerk_z, &l.machine_max_jerk_e][axis], self.mode)
    }

    fn xyz_max_jerk(&self) -> [f32; 3] {
        [self.axis_max_jerk(X), self.axis_max_jerk(Y), self.axis_max_jerk(Z)]
    }
}

/// GCodeProcessor.hpp:528-568 `struct UsedFilaments`: filaments per ColorChange
#[derive(Default)]
struct UsedFilaments {
    color_change_cache: f64,
    volumes_per_color_change: Vec<f64>,

    model_extrude_cache: f64,
    model_volumes_per_extruder: BTreeMap<usize, f64>,

    wipe_tower_cache: f64,
    wipe_tower_volumes_per_extruder: BTreeMap<usize, f64>,

    support_volume_cache: f64,
    support_volumes_per_extruder: BTreeMap<usize, f64>,

    /// BBS: the flush amount of every filament
    flush_per_filament: BTreeMap<usize, f64>,

    total_volume_cache: f64,
    total_volumes_per_extruder: BTreeMap<usize, f64>,

    role_cache: f64,
    filaments_per_role: BTreeMap<ExtrusionRole, (f64, f64)>,
}

impl UsedFilaments {
    // GCodeProcessor.cpp:441-461
    fn increase_support_caches(&mut self, extruded_volume: f64) {
        self.support_volume_cache += extruded_volume;
        self.role_cache += extruded_volume;
        self.total_volume_cache += extruded_volume;
    }

    fn increase_model_caches(&mut self, extruded_volume: f64) {
        self.color_change_cache += extruded_volume;
        self.model_extrude_cache += extruded_volume;
        self.role_cache += extruded_volume;
        self.total_volume_cache += extruded_volume;
    }

    fn increase_wipe_tower_caches(&mut self, extruded_volume: f64) {
        self.wipe_tower_cache += extruded_volume;
        self.role_cache += extruded_volume;
        self.total_volume_cache += extruded_volume;
    }

    /// GCodeProcessor.cpp:463-469
    fn process_color_change_cache(&mut self) {
        if self.color_change_cache != 0.0 {
            self.volumes_per_color_change.push(self.color_change_cache);
            self.color_change_cache = 0.0;
        }
    }

    /// The common body of `process_total_volume_cache`, `process_model_cache`, `process_wipe_tower_cache` and
    /// `process_support_cache` (GCodeProcessor.cpp:472-521).
    fn process_cache(cache: &mut f64, volumes_per_extruder: &mut BTreeMap<usize, f64>, active_extruder_id: usize) {
        if *cache != 0.0 {
            add_volume(volumes_per_extruder, active_extruder_id, *cache);
            *cache = 0.0;
        }
    }

    fn process_total_volume_cache(&mut self, active_extruder_id: usize) {
        Self::process_cache(&mut self.total_volume_cache, &mut self.total_volumes_per_extruder, active_extruder_id);
    }

    fn process_model_cache(&mut self, active_extruder_id: usize) {
        Self::process_cache(&mut self.model_extrude_cache, &mut self.model_volumes_per_extruder, active_extruder_id);
    }

    fn process_wipe_tower_cache(&mut self, active_extruder_id: usize) {
        Self::process_cache(&mut self.wipe_tower_cache, &mut self.wipe_tower_volumes_per_extruder, active_extruder_id);
    }

    fn process_support_cache(&mut self, active_extruder_id: usize) {
        Self::process_cache(&mut self.support_volume_cache, &mut self.support_volumes_per_extruder, active_extruder_id);
    }

    /// GCodeProcessor.cpp:523-536
    fn update_flush_per_filament(&mut self, extrude_id: usize, flush_volume: f32) {
        if flush_volume != 0.0 {
            add_volume(&mut self.flush_per_filament, extrude_id, flush_volume as f64);
            add_volume(&mut self.total_volumes_per_extruder, extrude_id, flush_volume as f64);
        }
    }

    /// GCodeProcessor.cpp:538-557
    fn process_role_cache(&mut self, active_role: ExtrusionRole, filament_diameter: f32, filament_density: f32) {
        if self.role_cache != 0.0 {
            let s = PI * sqr_f64(0.5 * filament_diameter as f64);
            let filament = (self.role_cache / s * 0.001, self.role_cache * filament_density as f64 * 0.001);
            self.filaments_per_role
                .entry(active_role)
                .and_modify(|f| {
                    f.0 += filament.0;
                    f.1 += filament.1;
                })
                .or_insert(filament);
            self.role_cache = 0.0;
        }
    }
}

fn add_volume(volumes: &mut BTreeMap<usize, f64>, id: usize, volume: f64) {
    volumes.entry(id).and_modify(|v| *v += volume).or_insert(volume);
}

/// GCodeProcessor.hpp:594-631 `class OptionsZCorrector`: helper class used to fix the z for color change, pause print and
/// custom gcode markes
#[derive(Default)]
struct OptionsZCorrector {
    move_id: Option<usize>,
    custom_gcode_per_print_z_id: Option<usize>,
}

impl OptionsZCorrector {
    fn set(&mut self, result: &GCodeProcessorResult) {
        self.move_id = Some(result.moves.len() - 1);
        self.custom_gcode_per_print_z_id = Some(result.custom_gcode_per_print_z.len() - 1);
    }

    fn update(&mut self, result: &mut GCodeProcessorResult, height: f32) {
        let (Some(move_id), Some(custom_gcode_id)) = (self.move_id, self.custom_gcode_per_print_z_id) else { return };
        let Some(position) = result.moves.last().map(|m| m.position) else { return };
        let mut vertex = result.moves.remove(move_id);
        vertex.position = position;
        vertex.height = height;
        result.moves.push(vertex);
        result.custom_gcode_per_print_z[custom_gcode_id].print_z = position[2] as f64;
        *self = Self::default();
    }
}

/// GCodeProcessor.hpp:150-269 `struct GCodeProcessorResult`: the shared result and the members only this engine has.
pub struct GCodeProcessorResult {
    pub shared: shared::GCodeProcessorResult,
    pub backtrace_enabled: bool,
    pub nozzle_hrc: i32,
    /// `NozzleType`
    pub nozzle_type: i32,
    /// `BedType`, `btCount` until the settings of a G-code file name one
    pub bed_type: i32,
    /// `roles_times` of the two modes and `used_filaments_per_role` of the statistics, with the internal bridges apart. The
    /// shared statistics, whose role is the shared one, count them as bridges, and so do the moves.
    pub roles_times: [Vec<(ExtrusionRole, f32)>; ETimeMode::COUNT],
    pub used_filaments_per_role: BTreeMap<ExtrusionRole, (f64, f64)>,
}

impl Deref for GCodeProcessorResult {
    type Target = shared::GCodeProcessorResult;

    fn deref(&self) -> &Self::Target {
        &self.shared
    }
}

impl DerefMut for GCodeProcessorResult {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.shared
    }
}

impl GCodeProcessorResult {
    fn new() -> Self {
        GCodeProcessorResult {
            shared: shared::GCodeProcessorResult::default(),
            backtrace_enabled: false,
            nozzle_hrc: 0,
            nozzle_type: 0,
            bed_type: crate::print_config::enums::BedType::BtCount as i32,
            roles_times: Default::default(),
            used_filaments_per_role: BTreeMap::new(),
        }
    }

    /// GCodeProcessor.cpp:602-638 `void GCodeProcessorResult::reset()`
    fn reset(&mut self) {
        self.shared.reset();
        self.backtrace_enabled = false;
        self.roles_times = Default::default();
        self.used_filaments_per_role.clear();
    }
}

/// GCodeProcessor.hpp:730-741 `enum class EProducer`, the two a G-code file can be recognized as.
#[derive(Clone, Copy, PartialEq, Eq)]
enum EProducer {
    Unknown,
    SnapmakerOrca,
}

/// GCodeProcessor.cpp:640-665 `Producers`
const PRODUCERS: [&str; 6] = [
    crate::libslic3r_version::SLIC3R_APP_NAME,
    "generated by Snapmaker Orca",
    "generated by Snapmaker_Orca",
    "generated by OrcaSlicer",
    "generated by BambuStudio",
    "BambuStudio",
];

/// GCodeProcessor.hpp:279-1000 `class GCodeProcessor`
pub struct GCodeProcessor {
    m_parser: GCodeReader,
    /// `m_parser.config()`: the `GCodeConfig` of the reader
    m_parser_config: DynamicPrintConfig,
    m_units: EUnits,
    m_global_positioning_type: EPositioningType,
    m_e_local_positioning_type: EPositioningType,
    m_extruder_offsets: Vec<[f32; 3]>,
    m_flavor: GCodeFlavor,
    m_nozzle_volume: f32,
    m_start_position: AxisCoords,
    m_end_position: AxisCoords,
    m_origin: AxisCoords,
    m_cached_position: CachedPosition,
    m_wiping: bool,
    m_flushing: bool,
    m_wipe_tower: bool,
    m_remaining_volume: f32,
    m_manual_filament_change: bool,

    // BBS: x, y offset for gcode generated
    m_x_offset: f64,
    m_y_offset: f64,
    // BBS: arc move related data
    m_move_path_type: EMovePathType,
    m_arc_center: [f32; 3],
    m_interpolation_points: Vec<[f32; 3]>,

    m_line_id: u32,
    m_last_line_id: u32,
    m_feedrate: f32,
    m_width: f32,
    m_height: f32,
    m_forced_width: f32,
    m_forced_height: f32,
    m_mm3_per_mm: f32,
    m_fan_speed: f32,
    m_z_offset: f32,
    m_extrusion_role: ExtrusionRole,
    m_extruder_id: u8,
    m_last_extruder_id: u8,
    m_extruder_colors: Vec<u8>,
    m_extruder_temps: Vec<f32>,
    m_extruder_temps_config: Vec<f32>,
    m_extruder_temps_first_layer_config: Vec<f32>,
    m_is_xl_printer: bool,
    m_highest_bed_temp: i32,
    m_extruded_last_z: f32,
    m_first_layer_height: f32,
    m_processing_start_custom_gcode: bool,
    m_g1_line_id: u32,
    m_layer_id: u32,
    m_cp_color: CpColor,
    m_seams_detector: SeamsDetector,
    m_options_z_corrector: OptionsZCorrector,
    m_last_default_color_id: usize,
    m_detect_layer_based_on_tag: bool,
    m_seams_count: usize,
    m_single_extruder_multi_material: bool,
    m_preheat_time: f32,
    m_delta_temperature: i32,
    m_preheat_steps: i32,
    m_disable_m73: bool,
    m_producer: EProducer,
    m_current_config: DynamicPrintConfig,
    m_time_processor: TimeProcessor,
    m_used_filaments: UsedFilaments,
    m_result: GCodeProcessorResult,
    s_result_id: u32,
    /// `s_IsBBLPrinter`, a static of the C++
    s_is_bbl_printer: bool,
    /// What `run_post_process` hands to `Print::active_step_add_warning` (cpp:4602-4610), each of the level CRITICAL.
    pub print_warnings: Vec<String>,
}

impl GCodeProcessor {
    /// GCodeProcessor.cpp:686-695. `is_bbl_printer` is the static `s_IsBBLPrinter`, which `GCode::do_export` sets.
    pub fn new(is_bbl_printer: bool) -> Self {
        let mut this = GCodeProcessor {
            m_parser: GCodeReader::new(),
            m_parser_config: static_print_config_defaults("GCodeConfig").clone(),
            m_units: EUnits::Millimeters,
            m_global_positioning_type: EPositioningType::Absolute,
            m_e_local_positioning_type: EPositioningType::Absolute,
            m_extruder_offsets: Vec::new(),
            m_flavor: GCodeFlavor::GcfRepRapSprinter,
            m_nozzle_volume: 0.0,
            m_start_position: [0.0; 4],
            m_end_position: [0.0; 4],
            m_origin: [0.0; 4],
            m_cached_position: CachedPosition::default(),
            m_wiping: false,
            m_flushing: false,
            m_wipe_tower: false,
            m_remaining_volume: 0.0,
            m_manual_filament_change: false,
            m_x_offset: 0.0,
            m_y_offset: 0.0,
            m_move_path_type: EMovePathType::NoopMove,
            m_arc_center: [0.0; 3],
            m_interpolation_points: Vec::new(),
            m_line_id: 0,
            m_last_line_id: 0,
            m_feedrate: 0.0,
            m_width: 0.0,
            m_height: 0.0,
            m_forced_width: 0.0,
            m_forced_height: 0.0,
            m_mm3_per_mm: 0.0,
            m_fan_speed: 0.0,
            m_z_offset: 0.0,
            m_extrusion_role: ExtrusionRole::None,
            m_extruder_id: 0,
            m_last_extruder_id: 0,
            m_extruder_colors: Vec::new(),
            m_extruder_temps: Vec::new(),
            m_extruder_temps_config: Vec::new(),
            m_extruder_temps_first_layer_config: Vec::new(),
            m_is_xl_printer: false,
            m_highest_bed_temp: 0,
            m_extruded_last_z: 0.0,
            m_first_layer_height: 0.0,
            m_processing_start_custom_gcode: false,
            m_g1_line_id: 0,
            m_layer_id: 0,
            m_cp_color: CpColor::default(),
            m_seams_detector: SeamsDetector::default(),
            m_options_z_corrector: OptionsZCorrector::default(),
            m_last_default_color_id: 0,
            m_detect_layer_based_on_tag: false,
            m_seams_count: 0,
            m_single_extruder_multi_material: false,
            m_preheat_time: 0.0,
            m_delta_temperature: 0,
            m_preheat_steps: 1,
            m_disable_m73: false,
            m_producer: EProducer::Unknown,
            m_current_config: DynamicPrintConfig::new(),
            m_time_processor: TimeProcessor::new(),
            m_used_filaments: UsedFilaments::default(),
            m_result: GCodeProcessorResult::new(),
            s_result_id: 0,
            s_is_bbl_printer: is_bbl_printer,
            print_warnings: Vec::new(),
        };
        this.reset();
        this
    }

    /// GCodeProcessor.cpp:3126-3292 `void GCodeProcessor::apply_config(const PrintConfig& config)`
    pub fn apply_config(&mut self, config: &DynamicPrintConfig) {
        self.apply_parser_config(config);

        self.m_flavor = gcode_flavor(config);

        self.m_single_extruder_multi_material = config.boolean("single_extruder_multi_material");

        let filament_count = config.floats("filament_diameter").len();
        let extruders_count = filament_count;
        self.m_result.filaments_count = filament_count;

        // Orca:
        self.m_is_xl_printer = is_xl_printer(config);
        self.m_preheat_time = config.float("preheat_time") as f32;
        self.m_preheat_steps = config.int("preheat_steps");
        // sanity check
        if self.m_preheat_steps < 1 {
            self.m_preheat_steps = 1;
        }
        self.m_result.backtrace_enabled = config.boolean("ooze_prevention")
            && self.m_preheat_time > 0.0
            && (self.m_is_xl_printer || (!self.m_single_extruder_multi_material && filament_count > 1));

        self.m_result.nozzle_hrc = config.int("nozzle_hrc");
        self.m_result.nozzle_type = config.int_at("nozzle_type", 0);

        // 1 based idxs
        let mut filament_map = config.ints("filament_map").to_vec();
        // if filament map has wrong length, set filament to master extruder_id
        filament_map.resize(filament_count, config.int("master_extruder_id"));

        self.m_extruder_temps.resize(extruders_count, 0.0);
        let temperature = |key: &str, i: usize| config.int_at(key, i) as f32;
        let floats = |key: &str| (0..extruders_count).map(|i| config.float_at(key, i) as f32).collect::<Vec<_>>();
        let ints = |key: &str| (0..extruders_count).map(|i| config.int_at(key, i)).collect::<Vec<_>>();
        self.m_extruder_offsets = (0..extruders_count)
            .map(|i| {
                let offset = config.point_at("extruder_offset", (filament_map[i] - 1) as usize);
                [offset.x as f32, offset.y as f32, 0.0]
            })
            .collect();
        self.m_extruder_colors = (0..extruders_count).map(|i| i as u8).collect();
        // Orca: pre-heat bookkeeping reads the filament's first per-variant column by design;
        // it feeds estimation-side heat-up modelling only, never the emitted commands.
        self.m_extruder_temps_first_layer_config =
            (0..extruders_count).map(|i| temperature("nozzle_temperature_initial_layer", i)).collect();
        self.m_extruder_temps_config = (0..extruders_count)
            .map(|i| match temperature("nozzle_temperature", i) {
                // This means the value should be ignored and first layer temp should be used.
                0.0 => self.m_extruder_temps_first_layer_config[i],
                temperature => temperature,
            })
            .collect();
        self.m_result.filament_diameters = floats("filament_diameter");
        self.m_result.required_nozzle_hrc = ints("required_nozzle_HRC");
        self.m_result.filament_densities = floats("filament_density");
        self.m_result.filament_vitrification_temperature = ints("temperature_vitrification");
        self.m_result.filament_costs = floats("filament_cost");

        use GCodeFlavor::{GcfKlipper, GcfMarlinFirmware, GcfMarlinLegacy, GcfRepRapFirmware};
        if matches!(self.m_flavor, GcfMarlinLegacy | GcfMarlinFirmware | GcfKlipper | GcfRepRapFirmware) {
            let mut limits = machine_envelope_config(config);
            if matches!(self.m_flavor, GcfMarlinLegacy | GcfKlipper) {
                // Legacy Marlin does not have separate travel acceleration, it uses the 'extruding' value instead.
                limits.machine_max_acceleration_travel = limits.machine_max_acceleration_extruding.clone();
            }
            if self.m_flavor == GcfRepRapFirmware {
                // RRF does not support setting min feedrates. Set them to zero.
                limits.machine_min_travel_rate.fill(0.0);
                limits.machine_min_extruding_rate.fill(0.0);
            }
            self.m_time_processor.machine_limits = limits;
        }

        // Filament load / unload times are not specific to a firmware flavor. Let anybody use it if they find it useful.
        // As of now the fields are shown at the UI dialog in the same combo box as the ramming values, so they
        // are considered to be active for the single extruder multi-material printers only.
        self.m_time_processor.filament_load_times = config.float("machine_load_filament_time") as f32;
        self.m_time_processor.filament_unload_times = config.float("machine_unload_filament_time") as f32;
        self.m_time_processor.machine_tool_change_time = config.float("machine_tool_change_time") as f32;

        self.apply_machine_accelerations(GCodeWriter::supports_separate_travel_acceleration(self.m_flavor));

        self.m_disable_m73 = config.boolean("disable_m73");

        if let Some(height) = single::<f64>(config, "initial_layer_print_height") {
            self.m_first_layer_height = height.abs() as f32;
        }

        self.m_result.printable_height = config.float("printable_height") as f32;

        if let Some(&spiral_vase) = single::<bool>(config, "spiral_mode") {
            self.m_detect_layer_based_on_tag = spiral_vase;
        }
        if let Some(&has_scarf_joint_seam) = single::<bool>(config, "has_scarf_joint_seam") {
            self.m_detect_layer_based_on_tag = self.m_detect_layer_based_on_tag || has_scarf_joint_seam;
        }
        if let Some(&manual_filament_change) = single::<bool>(config, "manual_filament_change") {
            self.m_manual_filament_change = manual_filament_change;
        }
        if let Some(&z_offset) = single::<f64>(config, "z_offset") {
            self.m_z_offset = z_offset as f32;
        }
    }

    /// `GCodeReader::apply_config` (GCodeReader.cpp:19-27): the members of `GCodeConfig`.
    fn apply_parser_config(&mut self, config: &DynamicPrintConfig) {
        let keys = self.m_parser_config.keys();
        self.m_parser_config.apply_only(config, &keys, true).expect("a value of the same option");
    }

    /// GCodeProcessor.cpp:770-787 and 1078-1091: the accelerations each time machine starts with.
    fn apply_machine_accelerations(&mut self, separate_travel_acceleration: bool) {
        let TimeProcessor { machine_limits, machines, .. } = &mut self.m_time_processor;
        let or_default = |max: f32, default: f32| if max > 0.0 { max } else { default };
        for (i, machine) in machines.iter_mut().enumerate() {
            let max_acceleration = get_option_value(&machine_limits.machine_max_acceleration_extruding, i);
            machine.max_acceleration = max_acceleration;
            machine.acceleration = or_default(max_acceleration, DEFAULT_ACCELERATION);
            let max_retract_acceleration = get_option_value(&machine_limits.machine_max_acceleration_retracting, i);
            machine.max_retract_acceleration = max_retract_acceleration;
            machine.retract_acceleration = or_default(max_retract_acceleration, DEFAULT_RETRACT_ACCELERATION);
            let max_travel_acceleration = if separate_travel_acceleration {
                get_option_value(&machine_limits.machine_max_acceleration_travel, i)
            } else {
                0.0
            };
            machine.max_travel_acceleration = max_travel_acceleration;
            machine.travel_acceleration = or_default(max_travel_acceleration, DEFAULT_TRAVEL_ACCELERATION);
        }
    }

    /// GCodeProcessor.cpp:809-1134 `void GCodeProcessor::apply_config(const DynamicPrintConfig& config)`, for the settings
    /// read from a G-code file.
    pub fn apply_config_dynamic(&mut self, config: &DynamicPrintConfig) {
        self.m_current_config = config.clone();

        self.apply_parser_config(config);

        // BBS
        if let Some(&nozzle_volume) = single::<f64>(config, "nozzle_volume") {
            self.m_nozzle_volume = nozzle_volume as f32;
        }
        if let Some(&nozzle_hrc) = single::<i32>(config, "nozzle_hrc") {
            self.m_result.nozzle_hrc = nozzle_hrc;
        }
        if config.has("nozzle_type") {
            self.m_result.nozzle_type = config.int("nozzle_type");
        }
        if config.has("gcode_flavor") {
            self.m_flavor = gcode_flavor(config);
        }
        let points = |key: &str| {
            let points = config.option(key)?.as_any().downcast_ref::<ConfigOptionPoints>()?;
            Some(points.values.iter().map(|p| (p.x, p.y)).collect::<Vec<_>>())
        };
        if let Some(printable_area) = points("printable_area") {
            self.m_result.printable_area = make_counter_clockwise(printable_area);
        }
        // BBS: add bed_exclude_area
        if let Some(bed_exclude_area) = points("bed_exclude_area") {
            self.m_result.bed_exclude_area = bed_exclude_area;
        }
        if let Some(id) = single::<String>(config, "print_settings_id") {
            self.m_result.settings_ids.print = id.clone();
        }
        if let Some(ids) = values::<String>(config, "filament_settings_id") {
            self.m_result.settings_ids.filament = ids.to_vec();
        }
        if let Some(id) = single::<String>(config, "printer_settings_id") {
            self.m_result.settings_ids.printer = id.clone();
        }

        // BBS
        let extruders_count = config.floats("filament_diameter").len();
        self.m_result.filaments_count = extruders_count;

        fn fill<T: Clone>(target: &mut Vec<T>, values: Option<Vec<T>>, count: usize, default: T) {
            if let Some(values) = values {
                *target = values;
            }
            if target.len() < count {
                target.resize(count, default);
            }
        }
        let floats = |key: &str| values::<f64>(config, key).map(|v| v.iter().map(|&v| v as f32).collect::<Vec<_>>());
        let ints = |key: &str| values::<i32>(config, key).map(<[i32]>::to_vec);
        let result = &mut self.m_result.shared;
        fill(&mut result.filament_diameters, floats("filament_diameter"), extruders_count, DEFAULT_FILAMENT_DIAMETER);
        fill(&mut result.required_nozzle_hrc, ints("required_nozzle_HRC"), extruders_count, DEFAULT_FILAMENT_HRC);
        fill(&mut result.filament_densities, floats("filament_density"), extruders_count, DEFAULT_FILAMENT_DENSITY);
        fill(&mut result.filament_costs, floats("filament_cost"), extruders_count, DEFAULT_FILAMENT_COST);
        fill(
            &mut result.filament_vitrification_temperature,
            ints("temperature_vitrification"),
            extruders_count,
            DEFAULT_FILAMENT_VITRIFICATION_TEMPERATURE,
        );

        if let Some(extruder_offset) = points("extruder_offset") {
            let offset = |p: &(f64, f64)| [p.0 as f32, p.1 as f32, 0.0];
            // BBS: for single extruder multi material, only use the offset of first extruder
            self.m_extruder_offsets = if single::<bool>(config, "single_extruder_multi_material") == Some(&true) {
                vec![offset(&extruder_offset[0]); extruders_count]
            } else {
                extruder_offset.iter().map(offset).collect()
            };
        }
        if self.m_extruder_offsets.len() < extruders_count {
            self.m_extruder_offsets.resize(extruders_count, [0.0; 3]);
        }

        // BBS
        // Resize to the extruder count before copying, so per-slot colours from
        // the G-code config block have slots to land in.
        result.extruder_colors.resize(extruders_count, String::new());
        if let Some(filament_colour) = values::<String>(config, "filament_colour") {
            for (color, value) in result.extruder_colors.iter_mut().zip(filament_colour) {
                if !value.is_empty() {
                    *color = value.clone();
                }
            }
        }
        // replace missing values with default
        for color in result.extruder_colors.iter_mut().filter(|c| c.is_empty()) {
            *color = "#FF8000".to_string();
        }

        self.m_extruder_colors = (0..extruders_count).map(|i| i as u8).collect();

        self.m_extruder_temps.resize(extruders_count, 0.0);

        if let Some(&time) = single::<f64>(config, "machine_load_filament_time") {
            self.m_time_processor.filament_load_times = time as f32;
        }
        if let Some(&time) = single::<f64>(config, "machine_unload_filament_time") {
            self.m_time_processor.filament_unload_times = time as f32;
        }
        if let Some(&time) = single::<f64>(config, "machine_tool_change_time") {
            self.m_time_processor.machine_tool_change_time = time as f32;
        }

        use GCodeFlavor::{GcfKlipper, GcfMarlinFirmware, GcfMarlinLegacy};
        if matches!(self.m_flavor, GcfMarlinLegacy | GcfMarlinFirmware | GcfKlipper) {
            let limits = &mut self.m_time_processor.machine_limits;
            // Legacy Marlin does not have separate travel acceleration, it uses the 'extruding' value instead.
            let travel = if self.m_flavor == GcfMarlinFirmware { "machine_max_acceleration_travel" } else { "machine_max_acceleration_extruding" };
            for (key, limit) in [
                ("machine_max_acceleration_x", &mut limits.machine_max_acceleration_x),
                ("machine_max_acceleration_y", &mut limits.machine_max_acceleration_y),
                ("machine_max_acceleration_z", &mut limits.machine_max_acceleration_z),
                ("machine_max_acceleration_e", &mut limits.machine_max_acceleration_e),
                ("machine_max_speed_x", &mut limits.machine_max_speed_x),
                ("machine_max_speed_y", &mut limits.machine_max_speed_y),
                ("machine_max_speed_z", &mut limits.machine_max_speed_z),
                ("machine_max_speed_e", &mut limits.machine_max_speed_e),
                ("machine_max_jerk_x", &mut limits.machine_max_jerk_x),
                ("machine_max_jerk_y", &mut limits.machine_max_jerk_y),
                // The C++ asks for this key, which no configuration has (cpp:1034).
                ("machine_max_jerkz", &mut limits.machine_max_jerk_z),
                ("machine_max_jerk_e", &mut limits.machine_max_jerk_e),
                ("machine_max_acceleration_extruding", &mut limits.machine_max_acceleration_extruding),
                ("machine_max_acceleration_retracting", &mut limits.machine_max_acceleration_retracting),
                (travel, &mut limits.machine_max_acceleration_travel),
                ("machine_min_extruding_rate", &mut limits.machine_min_extruding_rate),
                ("machine_min_travel_rate", &mut limits.machine_min_travel_rate),
            ] {
                if let Some(values) = floats(key) {
                    *limit = values;
                }
            }
        }

        self.apply_machine_accelerations(true);

        if matches!(self.m_flavor, GcfMarlinLegacy | GcfMarlinFirmware)
            && single::<bool>(config, "silent_mode") == Some(&true)
            && self.m_time_processor.machine_limits.machine_max_acceleration_x.len() > 1
        {
            self.enable_stealth_time_estimator(true);
        }

        if let Some(height) = single::<f64>(config, "initial_layer_print_height") {
            self.m_first_layer_height = height.abs() as f32;
        }
        if let Some(&printable_height) = single::<f64>(config, "printable_height") {
            self.m_result.printable_height = printable_height as f32;
        }
        if let Some(&spiral_vase) = single::<bool>(config, "spiral_mode") {
            self.m_detect_layer_based_on_tag = spiral_vase;
        }
        if let Some(&has_scarf_joint_seam) = single::<bool>(config, "has_scarf_joint_seam") {
            self.m_detect_layer_based_on_tag = self.m_detect_layer_based_on_tag || has_scarf_joint_seam;
        }
        if config.has("curr_bed_type") {
            self.m_result.bed_type = config.int("curr_bed_type");
        }
        if let Some(&z_offset) = single::<f64>(config, "z_offset") {
            self.m_z_offset = z_offset as f32;
        }
    }

    /// GCodeProcessor.cpp:1136-1139
    pub fn enable_stealth_time_estimator(&mut self, enabled: bool) {
        self.m_time_processor.machines[STEALTH].enabled = enabled;
    }

    // GCodeProcessor.hpp:761-806
    pub fn is_stealth_time_estimator_enabled(&self) -> bool {
        self.m_time_processor.machines[STEALTH].enabled
    }

    pub fn enable_machine_envelope_processing(&mut self, enabled: bool) {
        self.m_time_processor.machine_envelope_processing_enabled = enabled;
    }

    pub fn get_result(&self) -> &GCodeProcessorResult {
        &self.m_result
    }

    pub fn result(&mut self) -> &mut GCodeProcessorResult {
        &mut self.m_result
    }

    /// `extract_result()`
    pub fn into_result(self) -> GCodeProcessorResult {
        self.m_result
    }

    pub fn current_dynamic_config(&mut self) -> &mut DynamicPrintConfig {
        &mut self.m_current_config
    }

    pub fn time_processor(&self) -> &TimeProcessor {
        &self.m_time_processor
    }

    /// BBS: set offset for gcode writer
    pub fn set_xy_offset(&mut self, x: f64, y: f64) {
        self.m_x_offset = x;
        self.m_y_offset = y;
    }

    /// Orca: if true, only change new layer if ETags::Layer_Change occurs
    /// otherwise when we got a lift of z during extrusion, a new layer will be added
    pub fn detect_layer_based_on_tag(&mut self, enabled: bool) {
        self.m_detect_layer_based_on_tag = enabled;
    }

    /// GCodeProcessor.cpp:1141-1225
    pub fn reset(&mut self) {
        self.m_units = EUnits::Millimeters;
        self.m_global_positioning_type = EPositioningType::Absolute;
        self.m_e_local_positioning_type = EPositioningType::Absolute;
        self.m_extruder_offsets = vec![[0.0; 3]; MIN_EXTRUDERS_COUNT];
        self.m_flavor = GCodeFlavor::GcfRepRapSprinter;
        self.m_nozzle_volume = 0.0;

        self.m_start_position = [0.0; 4];
        self.m_end_position = [0.0; 4];
        self.m_origin = [0.0; 4];
        self.m_cached_position.reset();
        self.m_wiping = false;
        self.m_flushing = false;
        self.m_wipe_tower = false;
        self.m_remaining_volume = 0.0;
        // BBS: arc move related data
        self.m_move_path_type = EMovePathType::NoopMove;
        self.m_arc_center = [0.0; 3];

        self.m_line_id = 0;
        self.m_last_line_id = 0;
        self.m_feedrate = 0.0;
        self.m_width = 0.0;
        self.m_height = 0.0;
        self.m_forced_width = 0.0;
        self.m_forced_height = 0.0;
        self.m_mm3_per_mm = 0.0;
        self.m_fan_speed = 0.0;
        self.m_z_offset = 0.0;

        self.m_extrusion_role = ExtrusionRole::None;
        self.m_extruder_id = 0;
        self.m_last_extruder_id = 0;
        self.m_extruder_colors = (0..MIN_EXTRUDERS_COUNT).map(|i| i as u8).collect();
        self.m_extruder_temps = vec![0.0; MIN_EXTRUDERS_COUNT];
        self.m_highest_bed_temp = 0;

        self.m_extruded_last_z = 0.0;
        self.m_first_layer_height = 0.0;
        self.m_processing_start_custom_gcode = false;
        self.m_g1_line_id = 0;
        self.m_layer_id = 0;
        self.m_cp_color.reset();

        self.m_producer = EProducer::Unknown;

        self.m_time_processor = TimeProcessor::new();
        self.m_used_filaments = UsedFilaments::default();

        self.m_result.reset();
        self.s_result_id += 1;
        self.m_result.id = self.s_result_id;

        self.m_last_default_color_id = 0;

        self.m_options_z_corrector = OptionsZCorrector::default();

        self.m_detect_layer_based_on_tag = false;

        self.m_seams_count = 0;
        self.m_preheat_time = 0.0;
        self.m_delta_temperature = 0;
        self.m_preheat_steps = 1;
    }

    /// GCodeProcessor.cpp:1239-1311: reads a G-code file with the settings it carries, as the stand-alone viewer does.
    pub fn process_file(&mut self, filename: &str) -> std::io::Result<()> {
        // pre-processing
        // parse the gcode file to detect its producer
        let mut producer = self.m_producer;
        GCodeReader::new().parse_file_raw(filename, |reader, line| {
            let begin = shared::skip_whitespaces(line, 0, line.len());
            if line.get(begin) == Some(&b';') {
                // Comment.
                let begin = shared::skip_whitespaces(line, begin + 1, line.len());
                let end = shared::remove_eols(line, begin, line.len());
                if begin != end {
                    let comment = String::from_utf8_lossy(&line[begin..end]);
                    if producer == EProducer::Unknown {
                        if let Some(id) = detect_producer(&comment) {
                            producer = id;
                            reader.quit_parsing();
                        }
                    } else if comment.contains("CONFIG_BLOCK_END") {
                        reader.quit_parsing();
                    }
                }
            }
        })?;
        self.m_producer = producer;

        // if the gcode was produced by Snapmaker_Orca, extract the config from it
        if self.m_producer == EProducer::SnapmakerOrca {
            let mut config = DynamicPrintConfig::new();
            let failed = |e: libslic3r::config::ConfigurationError| std::io::Error::other(e.to_string());
            config.apply(static_print_config_defaults("FullPrintConfig"), false).map_err(failed)?;
            // Silently substitute unknown values by new ones for loading configurations from Snapmaker_Orca's own G-code.
            // Showing substitution log or errors may make sense, but we are not really reading many values from the G-code
            // config, thus a probability of incorrect substitution is low and the G-code viewer is a consumer-only anyways.
            config.load_from_gcode_file(filename, ForwardCompatibilitySubstitutionRule::EnableSilent).map_err(failed)?;
            self.apply_config_dynamic(&config);
        }

        // process gcode
        self.initialize(filename);
        let mut parser = std::mem::take(&mut self.m_parser);
        let mut lines_ends = Vec::new();
        let parsed = parser.parse_file_with_line_ends(filename, |_, line| self.process_gcode_line(line, true), &mut lines_ends);
        self.m_parser = parser;
        self.m_result.lines_ends = lines_ends;
        parsed?;

        // Don't post-process the G-code to update time stamps.
        self.finalize(None);
        Ok(())
    }

    /// GCodeProcessor.cpp:1313-1326: the streaming interface, for processing G-codes just generated.
    pub fn initialize(&mut self, filename: &str) {
        self.m_result.filename = filename.to_string();
        self.s_result_id += 1;
        self.m_result.id = self.s_result_id;
        // 1st move must be a dummy move
        self.m_result.moves.push(MoveVertex::default());
    }

    /// GCodeProcessor.cpp:1328-1334
    pub fn process_buffer(&mut self, buffer: &str) {
        let mut parser = std::mem::take(&mut self.m_parser);
        parser.parse_buffer(buffer, |_, line| self.process_gcode_line(line, false));
        self.m_parser = parser;
    }

    /// GCodeProcessor.cpp:1336-1395. The C++ is told whether to post-process the file it was initialized with; here the
    /// text of that file is given, and the finished one returned.
    pub fn finalize(&mut self, post_process: Option<&str>) -> Option<String> {
        // update width/height of wipe moves
        for vertex in self.m_result.moves.iter_mut().filter(|m| m.move_type == EMoveType::Wipe) {
            vertex.width = WIPE_WIDTH;
            vertex.height = WIPE_HEIGHT;
        }

        // process the time blocks
        for machine in &mut self.m_time_processor.machines {
            machine.calculate_time(0, 0.0);
            if machine.gcode_time.needed {
                machine.close_custom_gcode_time(CustomGCodeType::ColorChange);
            }
        }

        // UsedFilaments::process_caches (GCodeProcessor.cpp:559-567)
        let extruder_id = self.m_extruder_id as usize;
        self.m_used_filaments.process_color_change_cache();
        self.m_used_filaments.process_model_cache(extruder_id);
        self.process_role_cache();
        self.m_used_filaments.process_wipe_tower_cache(extruder_id);
        self.m_used_filaments.process_support_cache(extruder_id);
        self.m_used_filaments.process_total_volume_cache(extruder_id);

        self.update_estimated_times_stats();
        let time_mode = &self.m_result.shared.print_statistics.modes[NORMAL];
        let prepare_time = time_mode.roles_times.iter().find(|(role, _)| *role == SharedRole::Custom).map_or(0.0, |(_, time)| *time);

        // update times for results
        let shared::GCodeProcessorResult { moves, print_statistics, .. } = &mut self.m_result.shared;
        let layers_times = &print_statistics.modes[NORMAL].layers_times;
        for vertex in moves {
            // field layer_duration contains the layer id for the move in which the layer_duration has to be set.
            let layer_id = vertex.layer_duration as usize;
            vertex.layer_duration = match layer_id.checked_sub(1).and_then(|i| layers_times.get(i)) {
                None => 0.0,
                Some(time) if layer_id == 1 => (time - prepare_time).max(0.0),
                Some(time) => *time,
            };
        }

        // BBS: update slice warning
        self.update_slice_warnings();
        self.update_summary();

        post_process.map(|gcode| self.run_post_process(gcode))
    }

    /// The sums the callers of the shared result read; no part of the C++.
    fn update_summary(&mut self) {
        let result = &mut self.m_result.shared;
        result.print_time = result.print_statistics.modes[NORMAL].time;
        (result.filament_used_mm, result.filament_used_mm3, result.filament_used_g) = (0.0, 0.0, 0.0);
        for (&id, &volume) in &result.print_statistics.total_volumes_per_extruder {
            result.filament_used_mm += volume / (PI * sqr_f64(0.5 * result.filament_diameters[id] as f64));
            result.filament_used_mm3 += volume;
            result.filament_used_g += volume * 0.001 * result.filament_densities[id] as f64;
        }
    }

    // GCodeProcessor.cpp:1397-1469
    pub fn get_time(&self, mode: ETimeMode) -> f32 {
        self.m_time_processor.machines[mode as usize].time
    }

    pub fn get_prepare_time(&self, mode: ETimeMode) -> f32 {
        self.m_time_processor.machines[mode as usize].prepare_time
    }

    pub fn get_time_dhm(&self, mode: ETimeMode) -> String {
        libslic3r::utils::short_time(&libslic3r::utils::get_time_dhms(self.get_time(mode)))
    }

    pub fn get_custom_gcode_times(&self, mode: ETimeMode, include_remaining: bool) -> Vec<(CustomGCodeType, (f32, f32))> {
        let machine = &self.m_time_processor.machines[mode as usize];
        let mut total_time = 0.0;
        let mut ret = Vec::with_capacity(machine.gcode_time.times.len());
        for &(ty, time) in &machine.gcode_time.times {
            let remaining = if include_remaining { machine.time - total_time } else { 0.0 };
            ret.push((ty, (time, remaining)));
            total_time += time;
        }
        ret
    }

    pub fn get_moves_time(&self, mode: ETimeMode) -> Vec<(EMoveType, f32)> {
        use EMoveType::*;
        let types = [Noop, Retract, Unretract, Seam, ToolChange, ColorChange, PausePrint, CustomGCode, Travel, Wipe, Extrude];
        let times = &self.m_time_processor.machines[mode as usize].moves_time;
        types.into_iter().zip(times.iter().copied()).filter(|(_, time)| *time > 0.0).collect()
    }

    pub fn get_roles_time(&self, mode: ETimeMode) -> Vec<(ExtrusionRole, f32)> {
        let times = &self.m_time_processor.machines[mode as usize].roles_time;
        ExtrusionRole::ALL.iter().zip(times).filter(|(_, time)| **time > 0.0).map(|((role, ..), time)| (*role, *time)).collect()
    }

    pub fn get_layers_time(&self, mode: ETimeMode) -> Vec<f32> {
        self.m_time_processor.machines[mode as usize].layers_time.clone()
    }

    /// GCodeProcessor.cpp:1553-1747
    fn process_gcode_line(&mut self, line: &GCodeLine, producers_enabled: bool) {
        self.m_line_id += 1;

        // update start position
        self.m_start_position = self.m_end_position;

        let cmd = line.cmd();
        if self.m_flavor == GCodeFlavor::GcfKlipper && cmd.eq_ignore_ascii_case("SET_VELOCITY_LIMIT") {
            self.process_set_velocity_limit(line);
            return;
        }

        if cmd.len() > 1 {
            // process command lines
            let code = &cmd.as_bytes()[1..];
            match cmd.as_bytes()[0] {
                b'g' | b'G' => match code {
                    b"0" => self.process_g0(line), // Move
                    b"1" => self.process_g1(line), // Move
                    // Move. G4 (delay) comes after these in the C++, as `case 4` where `case '4'` was meant: it is never
                    // reached, and the pause does not count.
                    b"2" | b"3" => self.process_g2_g3(line),
                    b"10" => self.process_g10(line), // Retract
                    b"11" => self.process_g11(line), // Unretract
                    b"20" => self.m_units = EUnits::Inches,
                    b"21" => self.m_units = EUnits::Millimeters,
                    // Firmware controlled retract: stores retract move
                    b"22" => self.store_move_vertex(EMoveType::Retract, EMovePathType::NoopMove),
                    // Firmware controlled unretract: stores unretract move
                    b"23" => self.store_move_vertex(EMoveType::Unretract, EMovePathType::NoopMove),
                    b"28" => self.process_g28(line), // Move to origin
                    b"29" => self.process_g29(),
                    b"90" => self.m_global_positioning_type = EPositioningType::Absolute,
                    b"91" => self.m_global_positioning_type = EPositioningType::Relative,
                    b"92" => self.process_g92(line), // Set Position
                    _ => {}
                },
                b'm' | b'M' => match code {
                    b"1" => self.simulate_st_synchronize(0.0), // Sleep or Conditional stop
                    b"82" => self.m_e_local_positioning_type = EPositioningType::Absolute, // Set extruder to absolute mode
                    b"83" => self.m_e_local_positioning_type = EPositioningType::Relative, // Set extruder to relative mode
                    b"104" => self.process_m104(line), // Set extruder temperature
                    b"106" => self.process_m106(line), // Set fan speed
                    b"107" => self.m_fan_speed = 0.0,  // Disable fan
                    b"108" => self.process_tool_change_line(line, GCodeFlavor::GcfSailfish), // Set tool (Sailfish)
                    b"109" => self.process_m109(line), // Set extruder temperature and wait
                    b"132" => self.process_m132(line), // Recall stored home offsets
                    b"135" => self.process_tool_change_line(line, GCodeFlavor::GcfMakerWare), // Set tool (MakerWare)
                    // The C++ goes on from its case of the M14x to that of the M19x, so M140 (set bed temperature) is an
                    // M190 (wait for it) as well, which is the same here, and M141 an M191 (wait for the chamber).
                    b"140" | b"190" => self.process_m190(line),
                    b"141" | b"191" => self.process_m191(line),
                    b"201" => self.process_m201(line), // Set max printing acceleration
                    b"203" => self.process_m203(line), // Set maximum feedrate
                    b"204" => self.process_m204(line), // Set default acceleration
                    b"205" => self.process_m205(line), // Advanced settings
                    b"221" => self.process_m221(line), // Set extrude factor override percentage
                    b"400" => self.process_m400(line), // BBS delay
                    b"401" => self.process_m401(),     // Repetier: Store x, y and z position
                    b"402" => self.process_m402(line), // Repetier: Go to stored position
                    b"566" => self.process_m566(line), // Set allowable instantaneous speed change
                    b"702" => self.process_m702(line), // Unload the current filament into the MK3 MMU2 unit at the end of print.
                    _ => {}
                },
                b't' | b'T' => self.process_t(cmd), // Select Tool
                _ => {}
            }
        } else {
            let comment = line.raw();
            if comment.len() > 2 && comment.starts_with(';') {
                // Process tags embedded into comments. Tag comments always start at the start of a line
                // with a comment and continue with a tag without any whitespace separator.
                self.process_tags(&comment[1..], producers_enabled);
            }
        }
    }

    /// GCodeProcessor.cpp:1900-2116
    fn process_tags(&mut self, comment: &str, producers_enabled: bool) {
        // The tags a producer adds to its own: none of those this engine knows has any (cpp:2118-2140).

        let tag = |tag: ETags| reserved_tag(tag, self.s_is_bbl_printer);

        // extrusion role tag
        if let Some(role) = comment.strip_prefix(tag(ETags::Role)) {
            self.set_extrusion_role(ExtrusionRole::from_string(role));
            if self.m_extrusion_role == ExtrusionRole::ExternalPerimeter {
                self.m_seams_detector.activate(true);
            }
            self.m_processing_start_custom_gcode = self.m_extrusion_role == ExtrusionRole::Custom && self.m_g1_line_id == 0;
            return;
        }

        // wipe start tag
        if comment.starts_with(tag(ETags::WipeStart)) {
            self.m_wiping = true;
            return;
        }

        // wipe end tag
        if comment.starts_with(tag(ETags::WipeEnd)) {
            self.m_wiping = false;
            return;
        }

        if comment.starts_with(tag(ETags::WipeTowerStart)) {
            self.m_wipe_tower = true;
            return;
        }

        if comment.starts_with(tag(ETags::WipeTowerEnd)) {
            self.m_wipe_tower = false;
            self.m_used_filaments.process_wipe_tower_cache(self.m_extruder_id as usize);
            return;
        }

        // BBS: flush start tag
        if comment.starts_with(FLUSH_START_TAG) {
            self.m_flushing = true;
            return;
        }

        // BBS: flush end tag
        if comment.starts_with(FLUSH_END_TAG) {
            self.m_flushing = false;
            return;
        }

        // Orca: Integrate filament consumption for purging performed to an external device and controlled via macros
        // (eg. Happy Hare) in the filament consumption stats.
        if comment.starts_with(EXTERNAL_PURGE_TAG) {
            if let Some(de) = first_decimal_number(comment) {
                let volume_extruded_filament = self.area_filament_cross_section() * de;
                self.m_used_filaments.update_flush_per_filament(self.m_extruder_id as usize, volume_extruded_filament);
            }
            return;
        }

        if !producers_enabled || self.m_producer == EProducer::SnapmakerOrca {
            // height tag
            if let Some(height) = comment.strip_prefix(tag(ETags::Height)) {
                if !parse_number(height, &mut self.m_forced_height) {
                    log::error!("GCodeProcessor encountered an invalid value for Height ({comment}).");
                }
                return;
            }
            // width tag
            if let Some(width) = comment.strip_prefix(tag(ETags::Width)) {
                if !parse_number(width, &mut self.m_forced_width) {
                    log::error!("GCodeProcessor encountered an invalid value for Width ({comment}).");
                }
                return;
            }
            // Orca: manual tool change tag
            if self.m_manual_filament_change {
                if let Some(tool_change_cmd) = comment.strip_prefix(tag(ETags::ManualToolChange)) {
                    if tool_change_cmd.starts_with('T') {
                        self.process_t(tool_change_cmd);
                    }
                }
            }
        }

        // color change tag
        if comment.starts_with(reserved_tag(ETags::ColorChange, self.s_is_bbl_printer)) {
            self.process_color_change(comment);
            return;
        }

        // pause print tag
        if comment == reserved_tag(ETags::PausePrint, self.s_is_bbl_printer) {
            self.store_move_vertex(EMoveType::PausePrint, EMovePathType::NoopMove);
            self.store_custom_gcode(CustomGCodeType::PausePrint, self.m_extruder_id as i32 + 1, String::new());
            self.process_custom_gcode_time(CustomGCodeType::PausePrint);
            return;
        }

        // custom code tag
        if comment == reserved_tag(ETags::CustomCode, self.s_is_bbl_printer) {
            self.store_move_vertex(EMoveType::CustomGCode, EMovePathType::NoopMove);
            self.store_custom_gcode(CustomGCodeType::Custom, self.m_extruder_id as i32 + 1, String::new());
            return;
        }

        // layer change tag
        if comment == reserved_tag(ETags::LayerChange, self.s_is_bbl_printer) {
            self.m_layer_id += 1;
            if self.m_detect_layer_based_on_tag {
                let seams_count = self.m_seams_count;
                let result = &mut self.m_result.shared;
                // add a placeholder for layer height. the actual value will be set inside process_G1() method
                if result.moves.is_empty() || result.spiral_vase_layers.is_empty() {
                    result.spiral_vase_layers.push((f32::MAX, (0, 0)));
                } else {
                    let move_id = result.moves.len() - 1 - seams_count;
                    if let Some(layer) = result.spiral_vase_layers.last_mut() {
                        layer.1 .1 = move_id;
                    }
                    result.spiral_vase_layers.push((f32::MAX, (move_id, move_id)));
                }
            }
        }
    }

    /// GCodeProcessor.cpp:1990-2068, the color change tag
    fn process_color_change(&mut self, comment: &str) {
        const DEFAULT_COLORS: [&str; 6] = [
            "#0B2C7A", // bluish
            "#1C8891", "#AAF200", "#F5CE0A", "#D16830", "#942616", // reddish
        ];

        let mut extruder_id = 0u8;
        let mut color = DEFAULT_COLORS[0].to_string();
        let is_valid_color = |color: &str| color.len() == 7 && color.starts_with('#') && color.bytes().skip(1).all(|c| c.is_ascii_hexdigit());

        let tokens = split_token_compress_on(comment, ',');
        if let Some(number) = tokens.get(1).and_then(|token| token.strip_prefix('T')) {
            let mut eid = 0i32;
            if !parse_number(number, &mut eid) || !(0..=255).contains(&eid) {
                log::error!("GCodeProcessor encountered an invalid value for Color_Change ({comment}).");
                return;
            }
            extruder_id = eid as u8;
        }
        if let Some(token) = tokens.get(2) {
            if is_valid_color(token) {
                color = token.clone();
            }
        } else {
            color = DEFAULT_COLORS[self.m_last_default_color_id].to_string();
            self.m_last_default_color_id = (self.m_last_default_color_id + 1) % DEFAULT_COLORS.len();
        }

        if let Some(extruder_color) = self.m_extruder_colors.get_mut(extruder_id as usize) {
            // color_change position in list of color for preview
            *extruder_color = (self.m_extruder_offsets.len() as u8).wrapping_add(self.m_cp_color.counter);
        }
        self.m_cp_color.counter += 1;
        if self.m_cp_color.counter == u8::MAX {
            self.m_cp_color.counter = 0;
        }

        if self.m_extruder_id == extruder_id {
            self.m_cp_color.current = self.m_extruder_colors[extruder_id as usize];
            self.store_move_vertex(EMoveType::ColorChange, EMovePathType::NoopMove);
            self.store_custom_gcode(CustomGCodeType::ColorChange, extruder_id as i32 + 1, color);
            self.process_custom_gcode_time(CustomGCodeType::ColorChange);
            self.process_filaments(CustomGCodeType::ColorChange);
        }
    }

    fn store_custom_gcode(&mut self, gcode_type: CustomGCodeType, extruder: i32, color: String) {
        let item = Item { print_z: self.m_end_position[Z], gcode_type, extruder, color, extra: String::new() };
        self.m_result.custom_gcode_per_print_z.push(item);
        self.m_options_z_corrector.set(&self.m_result);
    }

    /// The first lines of `process_G1` and `process_G2_G3`.
    fn area_filament_cross_section(&self) -> f32 {
        let diameters = &self.m_result.filament_diameters;
        let filament_diameter = diameters.get(self.m_extruder_id as usize).or(diameters.last()).copied().unwrap_or_default();
        PI as f32 * sqr(0.5 * filament_diameter)
    }

    /// The function `absolute_position` of `process_G1` (cpp:2597-2611) and of `process_G2_G3` (cpp:3025-3051).
    fn absolute_position(&self, axis: Axis, line: &GCodeLine) -> f64 {
        let mut is_relative = self.m_global_positioning_type == EPositioningType::Relative;
        if axis == Axis::E {
            is_relative |= self.m_e_local_positioning_type == EPositioningType::Relative;
        }
        let base = match axis {
            Axis::I => X,
            Axis::J => Y,
            axis => axis.index(),
        };

        if line.has(axis) {
            let ret = (line.value(axis) * self.lengths_scale_factor()) as f64;
            if is_relative || matches!(axis, Axis::I | Axis::J) {
                self.m_start_position[base] + ret
            } else {
                self.m_origin[base] + ret
            }
        } else {
            self.m_start_position[base]
        }
    }

    fn lengths_scale_factor(&self) -> f32 {
        if self.m_units == EUnits::Inches {
            INCHES_TO_MM
        } else {
            1.0
        }
    }

    fn process_g0(&mut self, line: &GCodeLine) {
        self.process_g1(line);
    }

    /// GCodeProcessor.cpp:2590-3012
    fn process_g1(&mut self, line: &GCodeLine) {
        let area_filament_cross_section = self.area_filament_cross_section();

        self.m_g1_line_id += 1;

        // enable processing of lines M201/M203/M204/M205
        self.m_time_processor.machine_envelope_processing_enabled = true;

        // updates axes positions from line
        for (a, axis) in AXES.into_iter().enumerate() {
            self.m_end_position[a] = self.absolute_position(axis, line);
        }

        // updates feedrate from line, if present
        if line.has_f() {
            self.m_feedrate = line.f() * MMMIN_TO_MMSEC;
        }

        // calculates movement deltas
        let mut max_abs_delta = 0.0f32;
        let mut delta_pos: AxisCoords = [0.0; 4];
        for a in X..=E {
            delta_pos[a] = self.m_end_position[a] - self.m_start_position[a];
            max_abs_delta = max_abs_delta.max(delta_pos[a].abs() as f32);
        }

        // no displacement, return
        if max_abs_delta == 0.0 {
            return;
        }

        let has_xyz = delta_pos[X] != 0.0 || delta_pos[Y] != 0.0 || delta_pos[Z] != 0.0;
        let move_type = if self.m_wiping {
            EMoveType::Wipe
        } else if delta_pos[E] < 0.0 {
            if has_xyz {
                EMoveType::Travel
            } else {
                EMoveType::Retract
            }
        } else if delta_pos[E] > 0.0 {
            if delta_pos[X] == 0.0 && delta_pos[Y] == 0.0 {
                if delta_pos[Z] == 0.0 {
                    EMoveType::Unretract
                } else {
                    EMoveType::Travel
                }
            } else {
                EMoveType::Extrude
            }
        } else if has_xyz {
            EMoveType::Travel
        } else {
            EMoveType::Noop
        };

        let sq_xyz_length = sqr_f64(delta_pos[X]) + sqr_f64(delta_pos[Y]) + sqr_f64(delta_pos[Z]);
        if move_type == EMoveType::Extrude {
            self.process_extrusion(delta_pos[E], sq_xyz_length.sqrt() as f32, area_filament_cross_section);
        } else if move_type == EMoveType::Unretract && self.m_flushing {
            let volume_flushed_filament = (area_filament_cross_section as f64 * delta_pos[E]) as f32;
            let last_extruder_id = self.m_last_extruder_id as usize;
            if self.m_remaining_volume > volume_flushed_filament {
                self.m_used_filaments.update_flush_per_filament(last_extruder_id, volume_flushed_filament);
                self.m_remaining_volume -= volume_flushed_filament;
            } else {
                self.m_used_filaments.update_flush_per_filament(last_extruder_id, self.m_remaining_volume);
                self.m_used_filaments
                    .update_flush_per_filament(self.m_extruder_id as usize, volume_flushed_filament - self.m_remaining_volume);
                self.m_remaining_volume = 0.0;
            }
        }

        // time estimate section
        let sq_xyz_length = sq_xyz_length as f32;
        let distance = if sq_xyz_length > 0.0 { sq_xyz_length.sqrt() } else { delta_pos[E].abs() as f32 };
        let inv_distance = 1.0 / distance;
        let is_extrusion_only_move = !has_xyz && delta_pos[E] != 0.0;

        for i in 0..ETimeMode::COUNT {
            let TimeProcessor { machine_limits, machines, .. } = &mut self.m_time_processor;
            let machine = &mut machines[i];
            if !machine.enabled {
                continue;
            }
            let limits = Limits { machine_limits, mode: i };

            let curr = &mut machine.curr;
            let prev = &machine.prev;

            curr.feedrate =
                if delta_pos[E] == 0.0 { limits.minimum_travel_feedrate(self.m_feedrate) } else { limits.minimum_feedrate(self.m_feedrate) };

            // BBS: calculeta enter and exit direction
            curr.enter_direction = [delta_pos[X] as f32, delta_pos[Y] as f32, delta_pos[Z] as f32];
            let length = norm(curr.enter_direction);
            if !is_extrusion_only_move {
                curr.enter_direction = curr.enter_direction.map(|v| v / length);
            }
            curr.exit_direction = curr.enter_direction;

            let mut block = TimeBlock {
                move_type,
                // BBS: don't calculate travel time into extrusion path, except travel inside start and end gcode.
                role: if move_type != EMoveType::Travel || self.m_extrusion_role == ExtrusionRole::Custom {
                    self.m_extrusion_role
                } else {
                    ExtrusionRole::None
                },
                distance,
                g1_line_id: self.m_g1_line_id,
                layer_id: self.m_layer_id.max(1),
                prepare_stage: self.m_processing_start_custom_gcode,
                ..Default::default()
            };

            // BBS: limite the cruise according to centripetal acceleration
            // Only need to handle when both prev and curr segment has movement in x-y plane
            if (prev.exit_direction[0] != 0.0 || prev.exit_direction[1] != 0.0)
                && (curr.enter_direction[0] != 0.0 || curr.enter_direction[1] != 0.0)
            {
                let v1 = normalized([prev.exit_direction[0], prev.exit_direction[1], 0.0]);
                let v2 = normalized([curr.enter_direction[0], curr.enter_direction[1], 0.0]);
                let norm_diff = norm(sub(v2, v1));
                // BBS: don't need to consider limitation of centripetal acceleration
                // when angle changing is larger than 28.96 degree or two lines are almost collinear.
                // Attention!!! these two value must be same with MC side.
                if norm_diff < 0.5 && norm_diff > 0.00001 {
                    // BBS: calculate angle
                    let dot = v1[0].mul_add(v2[0], v1[1] * v2[1]);
                    let cross = v1[0].mul_add(v2[1], -(v1[1] * v2[0]));
                    let angle = (cross as f64).atan2(dot as f64) as f32;
                    let sin_theta_2 = ((1.0 - angle.cos()) * 0.5).sqrt();
                    let r = ((sqr_f64(delta_pos[X]) + sqr_f64(delta_pos[Y])).sqrt() * 0.5 / sin_theta_2 as f64) as f32;
                    curr.feedrate = curr.feedrate.min((machine.acceleration * r).sqrt());
                }
            }

            // calculates block cruise feedrate
            let mut min_feedrate_factor = 1.0f32;
            for a in X..=E {
                curr.axis_feedrate[a] = curr.feedrate as f64 * delta_pos[a] * inv_distance as f64;
                if a == E {
                    curr.axis_feedrate[a] *= machine.extrude_factor_override_percentage as f64;
                }
                min_feedrate_factor = limit_feedrate_factor(curr, &limits, a, min_feedrate_factor);
            }
            // BBS: update curr.feedrate
            apply_feedrate_factor(curr, &mut block, min_feedrate_factor);

            // calculates block acceleration
            let mut acceleration = if move_type == EMoveType::Travel {
                machine.travel_acceleration
            } else if is_extrusion_only_move {
                machine.retract_acceleration
            } else {
                machine.acceleration
            };

            // BBS
            for a in X..=E {
                let axis_max_acceleration = limits.axis_max_acceleration(a) as f64;
                if acceleration as f64 * delta_pos[a].abs() * inv_distance as f64 > axis_max_acceleration {
                    acceleration = (axis_max_acceleration / (delta_pos[a].abs() * inv_distance as f64)) as f32;
                }
            }

            block.acceleration = acceleration;

            // calculates block exit feedrate
            machine.curr.safe_feedrate = block.feedrate_profile.cruise;

            plan_block(machine, &limits, block, acceleration);
        }

        self.process_seams(move_type, self.m_z_offset);
        self.process_spiral_vase_layers(move_type, delta_pos[Z]);

        // store move
        self.store_move_vertex(move_type, EMovePathType::NoopMove);
    }

    /// GCodeProcessor.cpp:2651-2718 and 3136-3203: the volume and the cross section of an extrusion of the length
    /// `delta_xyz`.
    fn process_extrusion(&mut self, delta_e: f64, delta_xyz: f32, area_filament_cross_section: f32) {
        use ExtrusionRole::*;
        let volume_extruded_filament = (area_filament_cross_section as f64 * delta_e) as f32;

        match self.m_extrusion_role {
            SupportMaterial | SupportMaterialInterface | SupportTransition => {
                self.m_used_filaments.increase_support_caches(volume_extruded_filament as f64)
            }
            WipeTower => self.m_used_filaments.increase_wipe_tower_caches(volume_extruded_filament as f64),
            // save extruded volume to the cache
            _ => self.m_used_filaments.increase_model_caches(volume_extruded_filament as f64),
        }
        // volume extruded filament / tool displacement = area toolpath cross section
        self.m_mm3_per_mm = volume_extruded_filament / delta_xyz;

        let z = self.m_end_position[Z];
        if self.m_forced_height > 0.0 {
            self.m_height = self.m_forced_height;
        } else if z > self.m_extruded_last_z as f64 + EPSILON {
            self.m_height = (z - self.m_extruded_last_z as f64) as f32;
        }

        if self.m_height == 0.0 {
            self.m_height = DEFAULT_TOOLPATH_HEIGHT;
        }

        if self.m_end_position[Z] == 0.0 {
            self.m_end_position[Z] = self.m_height as f64;
        }

        self.m_extruded_last_z = self.m_end_position[Z] as f32;
        self.m_options_z_corrector.update(&mut self.m_result, self.m_height);

        // The C++ takes the radius by the same guarded lookup as the area, the diameter of a bridge without the guard.
        let filament_diameter = |this: &Self| {
            let diameters = &this.m_result.filament_diameters;
            diameters.get(this.m_extruder_id as usize).or(diameters.last()).copied().unwrap_or_default()
        };
        let filament_radius = 0.5 * filament_diameter(self);
        let rectangle = (delta_xyz * self.m_height) as f64;
        self.m_width = if self.m_forced_width > 0.0 {
            self.m_forced_width
        } else if self.m_extrusion_role == ExternalPerimeter {
            // cross section: rectangle
            (delta_e * ((PI * sqr(1.05 * filament_radius) as f64) as f32) as f64 / rectangle) as f32
        } else if matches!(self.m_extrusion_role, BridgeInfill | InternalBridgeInfill | None) {
            // cross section: circle
            (filament_diameter(self) as f64 * (delta_e / delta_xyz as f64).sqrt()) as f32
        } else {
            // cross section: rectangle + 2 semicircles
            (delta_e * ((PI * sqr(filament_radius) as f64) as f32) as f64 / rectangle + ((1.0 - 0.25 * PI) as f32 * self.m_height) as f64) as f32
        };

        if self.m_width == 0.0 {
            self.m_width = DEFAULT_TOOLPATH_WIDTH;
        }

        // clamp width to avoid artifacts which may arise from wrong values of m_height
        self.m_width = self.m_width.min((4.0 * self.m_height).max(2.0));
    }

    /// GCodeProcessor.cpp:2960-2998 and 3395-3436: where the outer walls begin and end.
    fn process_seams(&mut self, move_type: EMoveType, z_offset: f32) {
        // BBS: m_result.moves.back().position has plate offset, must minus plate offset before calculate the real seam position
        let new_pos = |this: &Self| {
            let plate_offset = [this.m_x_offset as f32, this.m_y_offset as f32, 0.0];
            let position = this.m_result.moves.last().map_or([0.0; 3], |m| m.position);
            sub(sub(position, this.m_extruder_offsets[this.m_extruder_id as usize]), plate_offset)
        };
        let extrudes_outer_wall = move_type == EMoveType::Extrude && self.m_extrusion_role == ExtrusionRole::ExternalPerimeter;

        if self.m_seams_detector.is_active() {
            let first_vertex = self.m_seams_detector.get_first_vertex();
            // check for seam starting vertex
            if extrudes_outer_wall {
                let new_pos = new_pos(self);
                match first_vertex {
                    None => self.m_seams_detector.set_first_vertex(new_pos),
                    // We may have sloped loop, drop any previous start pos if we have z increment
                    Some(first_vertex) if self.m_detect_layer_based_on_tag && new_pos[2] > first_vertex[2] => {
                        self.m_seams_detector.set_first_vertex(new_pos)
                    }
                    Some(_) => {}
                }
            }
            // check for seam ending vertex and store the resulting move
            else if let Some(first_vertex) = first_vertex {
                if move_type == EMoveType::Extrude && self.m_extrusion_role == ExtrusionRole::OverhangPerimeter {
                    return;
                }
                let curr_pos = [self.m_end_position[X] as f32, self.m_end_position[Y] as f32, self.m_end_position[Z] as f32];
                let new_pos = new_pos(self);

                // the threshold value = 0.0625f == 0.25 * 0.25 is arbitrary, we may find some smarter condition later
                if squared_norm(sub(new_pos, first_vertex)) < 0.0625 {
                    let middle = add(new_pos, first_vertex).map(|v| 0.5 * v);
                    self.set_end_position([middle[0], middle[1], middle[2] + z_offset]);
                    self.store_move_vertex(EMoveType::Seam, EMovePathType::NoopMove);
                    self.set_end_position(curr_pos);
                }

                self.m_seams_detector.activate(false);
            }
        } else if extrudes_outer_wall {
            self.m_seams_detector.activate(true);
            let new_pos = new_pos(self);
            self.m_seams_detector.set_first_vertex(new_pos);
        }
    }

    fn set_end_position(&mut self, pos: [f32; 3]) {
        for (position, value) in self.m_end_position.iter_mut().zip(pos) {
            *position = value as f64;
        }
    }

    /// GCodeProcessor.cpp:3000-3011 and 3438-3452
    fn process_spiral_vase_layers(&mut self, move_type: EMoveType, delta_z: f64) {
        if !self.m_detect_layer_based_on_tag {
            return;
        }
        let current_z = self.m_end_position[Z] as f32;
        let moves_count = self.m_result.moves.len();
        let seams_count = self.m_seams_count;
        let Some(layer) = self.m_result.spiral_vase_layers.last_mut() else { return };
        if delta_z >= 0.0 && move_type == EMoveType::Extrude {
            // replace layer height placeholder with correct value
            layer.0 = if layer.0 == f32::MAX { current_z } else { layer.0.max(current_z) };
        }
        if moves_count > 0 {
            layer.1 .1 = moves_count - 1 - seams_count;
        }
    }

    /// GCodeProcessor.cpp:3015-3456. BBS: this function is absolutely new for G2 and G3 gcode
    fn process_g2_g3(&mut self, line: &GCodeLine) {
        let area_filament_cross_section = self.area_filament_cross_section();

        self.m_g1_line_id += 1;

        // BBS: enable processing of lines M201/M203/M204/M205
        self.m_time_processor.machine_envelope_processing_enabled = true;

        // BBS: get axes positions from line
        for (a, axis) in AXES.into_iter().enumerate() {
            self.m_end_position[a] = self.absolute_position(axis, line);
        }
        // BBS: G2 G3 line but has no I and J axis, invalid G code format
        if !line.has(Axis::I) && !line.has(Axis::J) {
            return;
        }
        // BBS: P mode, but xy position is not same, or P is not 1, invalid G code format
        if line.has(Axis::P)
            && (self.m_start_position[X] != self.m_end_position[X]
                || self.m_start_position[Y] != self.m_end_position[Y]
                || line.p() as i32 != 1)
        {
            return;
        }

        self.m_arc_center =
            [self.absolute_position(Axis::I, line) as f32, self.absolute_position(Axis::J, line) as f32, self.m_start_position[Z] as f32];
        // BBS: G2 is CW direction, G3 is CCW direction
        let is_ccw = line.cmd().as_bytes()[1] != b'2';
        self.m_move_path_type = if is_ccw { EMovePathType::ArcMoveCcw } else { EMovePathType::ArcMoveCw };
        // BBS: get arc length,interpolation points and radian in X-Y plane
        let vec3f = |p: &AxisCoords| Vec3f::new(p[X] as f32, p[Y] as f32, p[Z] as f32);
        let start_point = vec3f(&self.m_start_position);
        let end_point = vec3f(&self.m_end_position);
        let arc_center = Vec3f::new(self.m_arc_center[0], self.m_arc_center[1], self.m_arc_center[2]);
        let arc_length = if !line.has(Axis::P) {
            ArcSegment::calc_arc_length(start_point, end_point, arc_center, is_ccw)
        } else {
            let radius = start_point - arc_center;
            ((line.p() as i32 * 2) as f64 * PI * norm([radius.x, radius.y, radius.z]) as f64) as f32
        };
        // BBS: Attention! arc_onterpolation does not support P mode while P is not 1.
        self.arc_interpolation(start_point, end_point, arc_center, is_ccw);
        let start_dir = Circle::calc_tangential_vector(start_point, arc_center, is_ccw);
        let end_dir = Circle::calc_tangential_vector(end_point, arc_center, is_ccw);

        // BBS: updates feedrate from line, if present
        if line.has_f() {
            self.m_feedrate = line.f() * MMMIN_TO_MMSEC;
        }

        // BBS: calculates movement deltas
        let mut delta_pos: AxisCoords = [0.0; 4];
        for a in X..=E {
            delta_pos[a] = self.m_end_position[a] - self.m_start_position[a];
        }

        // BBS: no displacement, return
        if arc_length == 0.0 && delta_pos[Z] == 0.0 {
            return;
        }

        let move_type = if delta_pos[E] as f32 == 0.0 { EMoveType::Travel } else { EMoveType::Extrude };

        let delta_xyz = (sqr(arc_length) as f64 + sqr_f64(delta_pos[Z])).sqrt() as f32;
        if move_type == EMoveType::Extrude {
            self.process_extrusion(delta_pos[E], delta_xyz, area_filament_cross_section);
        }

        // BBS: time estimate section
        let inv_distance = 1.0 / delta_xyz;
        let radius = ArcSegment::calc_arc_radius(start_point, arc_center);

        for i in 0..ETimeMode::COUNT {
            let TimeProcessor { machine_limits, machines, .. } = &mut self.m_time_processor;
            let machine = &mut machines[i];
            if !machine.enabled {
                continue;
            }
            let limits = Limits { machine_limits, mode: i };

            let curr = &mut machine.curr;

            curr.feedrate = if move_type == EMoveType::Travel {
                limits.minimum_travel_feedrate(self.m_feedrate)
            } else {
                limits.minimum_feedrate(self.m_feedrate)
            };

            // BBS: calculeta enter and exit direction
            curr.enter_direction = [start_dir.x, start_dir.y, start_dir.z];
            curr.exit_direction = [end_dir.x, end_dir.y, end_dir.z];

            let mut block = TimeBlock {
                move_type,
                // BBS: don't calculate travel time into extrusion path, except travel inside start and end gcode.
                role: if move_type != EMoveType::Travel || self.m_extrusion_role == ExtrusionRole::Custom {
                    self.m_extrusion_role
                } else {
                    ExtrusionRole::None
                },
                distance: delta_xyz,
                g1_line_id: self.m_g1_line_id,
                layer_id: self.m_layer_id.max(1),
                prepare_stage: self.m_processing_start_custom_gcode,
                ..Default::default()
            };

            // BBS: calculates block cruise feedrate
            // For arc move, we need to limite the cruise according to centripetal acceleration which is
            // same with acceleration in x-y plane. Because arc move part is only on x-y plane, we use x-y acceleration directly
            let max_feedrate_by_centri_acc = (machine.acceleration * radius).sqrt() / (arc_length * inv_distance);
            curr.feedrate = curr.feedrate.min(max_feedrate_by_centri_acc);

            let mut min_feedrate_factor = 1.0f32;
            for a in X..=E {
                match a {
                    // BBS: use resultant feedrate in x-y plane
                    X | Y => curr.axis_feedrate[a] = (curr.feedrate * arc_length * inv_distance) as f64,
                    Z => curr.axis_feedrate[a] = curr.feedrate as f64 * delta_pos[a] * inv_distance as f64,
                    // What the last move left here: the C++ does not set it for an arc.
                    _ => curr.axis_feedrate[a] *= machine.extrude_factor_override_percentage as f64,
                }
                min_feedrate_factor = limit_feedrate_factor(curr, &limits, a, min_feedrate_factor);
            }
            apply_feedrate_factor(curr, &mut block, min_feedrate_factor);

            // BBS: calculates block acceleration
            let acceleration = if move_type == EMoveType::Travel { machine.travel_acceleration } else { machine.acceleration };
            let mut min_acc_factor = 1.0f32;
            for a in X..=Z {
                let axis_acc = if a == Z {
                    acceleration as f64 * delta_pos[a].abs() * inv_distance as f64
                } else {
                    // BBS: use resultant feedrate in x-y plane
                    (acceleration * arc_length * inv_distance) as f64
                };
                if axis_acc != 0.0 {
                    let axis_max_acceleration = limits.axis_max_acceleration(a);
                    if axis_max_acceleration != 0.0 && axis_acc > axis_max_acceleration as f64 {
                        min_acc_factor = min_acc_factor.min((axis_max_acceleration as f64 / axis_acc) as f32);
                    }
                }
            }
            block.acceleration = acceleration * min_acc_factor;

            // The exit feedrate starts from the safe feedrate the last move left: the C++ does not set it for an arc.
            plan_block(machine, &limits, block, acceleration);
        }

        // BBS: seam detector
        self.process_seams(move_type, 0.0);

        // Orca: we now use spiral_vase_layers for proper layer detect when scarf joint is enabled,
        // and this is needed if the layer has only arc moves
        self.process_spiral_vase_layers(move_type, delta_pos[Z]);

        // BBS: store move
        self.store_move_vertex(move_type, self.m_move_path_type);
    }

    /// The function `arc_interpolation` of `process_G2_G3` (cpp:3060-3083). `cos`, `sin` and `acos` are those of floats, and
    /// each of the sums is contracted as the compiler does it.
    fn arc_interpolation(&mut self, start_pos: Vec3f, end_pos: Vec3f, center_pos: Vec3f, is_ccw: bool) {
        self.m_interpolation_points.clear();
        let radius = ArcSegment::calc_arc_radius(start_pos, center_pos);
        // BBS: radius is too small to draw
        if radius <= DRAW_ARC_TOLERANCE {
            return;
        }
        let mut radian_step = 2.0 * ((radius - DRAW_ARC_TOLERANCE) / radius).acos();
        let num = ArcSegment::calc_arc_radian(start_pos, end_pos, center_pos, is_ccw) / radian_step;
        let z_step = if num < 1.0 { end_pos.z - start_pos.z } else { (end_pos.z - start_pos.z) / num };
        radian_step = if is_ccw { radian_step } else { -radian_step };
        let delta = start_pos - center_pos;
        for i in 1..=num.floor() as i32 {
            // clang makes the sine and the cosine of one argument one call
            let (sin_val, cos_val) = libslic3r::fill::fill_rectilinear::sin_cos_f32(i as f32 * radian_step);
            self.m_interpolation_points.push([
                (-delta.y).mul_add(sin_val, delta.x.mul_add(cos_val, center_pos.x)),
                delta.y.mul_add(cos_val, delta.x.mul_add(sin_val, center_pos.y)),
                (i as f32).mul_add(z_step, start_pos.z),
            ]);
        }
    }

    /// GCodeProcessor.cpp:3470-3477. BBS: hardcode 260 seconds for G29
    fn process_g29(&mut self) {
        self.simulate_st_synchronize(260.0);
    }

    /// GCodeProcessor.cpp:3479-3485
    fn process_g10(&mut self, _line: &GCodeLine) {
        let value = |key: &str| self.m_parser_config.float_at(key, self.m_extruder_id as usize);
        let (e, f) = (-value("retraction_length"), value("retraction_speed") * 60.0);
        self.process_retract_line(e, f);
    }

    /// GCodeProcessor.cpp:3487-3493
    fn process_g11(&mut self, _line: &GCodeLine) {
        let value = |key: &str| self.m_parser_config.float_at(key, self.m_extruder_id as usize);
        let restart_extra = self.m_parser_config.float_at("retract_restart_extra", self.m_extruder_id as usize);
        let (e, f) = (value("retraction_length") + restart_extra, value("deretraction_speed") * 60.0);
        self.process_retract_line(e, f);
    }

    fn process_retract_line(&mut self, e: f64, f: f64) {
        let mut line = GCodeLine::new();
        line.set(&self.m_parser, Axis::E, e as f32, 3);
        line.set(&self.m_parser, Axis::F, f as f32, 3);
        self.process_g1(&line);
    }

    /// GCodeProcessor.cpp:3517-3543
    fn process_g28(&mut self, line: &GCodeLine) {
        let mut new_line_raw = line.cmd().to_string();
        let mut found = false;
        for axis in ['X', 'Y', 'Z'] {
            if line.has_char(axis as u8) {
                new_line_raw.push_str(&format!(" {axis}0"));
                found = true;
            }
        }
        if !found {
            new_line_raw.push_str(" X0  Y0  Z0");
        }

        let mut new_gline = GCodeLine::new();
        GCodeReader::new().parse_line_str(&new_line_raw, |_, gline| new_gline = gline.clone());
        self.process_g1(&new_gline);
    }

    /// GCodeProcessor.cpp:3555-3592
    fn process_g92(&mut self, line: &GCodeLine) {
        let lengths_scale_factor = self.lengths_scale_factor();
        let mut any_found = false;

        for (a, axis) in [Axis::X, Axis::Y, Axis::Z].into_iter().enumerate() {
            if line.has(axis) {
                self.m_origin[a] = self.m_end_position[a] - (line.value(axis) * lengths_scale_factor) as f64;
                any_found = true;
            }
        }

        if line.has_e() {
            // extruder coordinate can grow to the point where its float representation does not allow for proper addition with
            // small increments, we set the value taken from the G92 line as the new current position for it
            self.m_end_position[E] = (line.e() * lengths_scale_factor) as f64;
            any_found = true;
        } else {
            self.simulate_st_synchronize(0.0);
        }

        if !any_found && !line.has_unknown_axis() {
            // The G92 may be called for axes that PrusaSlicer does not recognize, for example see GH issue #3510,
            // where G92 A0 B0 is called although the extruder axis is till E.
            self.m_origin = self.m_end_position;
        }
    }

    /// GCodeProcessor.cpp:3609-3614
    fn process_m104(&mut self, line: &GCodeLine) {
        if let Some(new_temp) = line.has_value(b'S') {
            self.m_extruder_temps[self.m_extruder_id as usize] = new_temp;
        }
    }

    /// GCodeProcessor.cpp:3616-3628
    fn process_m106(&mut self, line: &GCodeLine) {
        // BBS: for Bambu machine ,we both use M106 P1 and M106 to indicate the part cooling fan
        // So we must not ignore M106 P1
        if !line.has_char(b'P') || line.p() == 1.0 {
            // The absence of P means the print cooling fan, so ignore anything else.
            self.m_fan_speed = line.has_value(b'S').map_or(100.0, |new_fan_speed| (100.0 / 255.0) * new_fan_speed);
        }
    }

    /// `process_M108` and `process_M135` (GCodeProcessor.cpp:3635-3647, 3684-3696): these M-codes are used by Sailfish and by
    /// MakerWare to change active tool. They have to be processed otherwise toolchanges will be unrecognised
    fn process_tool_change_line(&mut self, line: &GCodeLine, flavor: GCodeFlavor) {
        if self.m_flavor != flavor {
            return;
        }
        if let Some(pos) = line.raw().find('T') {
            self.process_t(&line.raw()[pos..]);
        }
    }

    /// GCodeProcessor.cpp:3649-3664
    fn process_m109(&mut self, line: &GCodeLine) {
        if let Some(new_temp) = line.has_value(b'R') {
            let eid = line.has_value(b'T').map_or(self.m_extruder_id as usize, |val| val as usize);
            if let Some(temp) = self.m_extruder_temps.get_mut(eid) {
                *temp = new_temp;
            }
        } else if let Some(new_temp) = line.has_value(b'S') {
            self.m_extruder_temps[self.m_extruder_id as usize] = new_temp;
        }
    }

    /// GCodeProcessor.cpp:3666-3682. This command is used by Makerbot to load the current home position from EEPROM
    /// see: https://github.com/makerbot/s3g/blob/master/doc/GCodeProtocol.md
    fn process_m132(&mut self, line: &GCodeLine) {
        for (a, axis) in b"XYZE".iter().enumerate() {
            if line.has_char(*axis) {
                self.m_origin[a] = 0.0;
            }
        }
    }

    /// GCodeProcessor.cpp:3698-3710 `process_M140` and `process_M190`
    fn process_m190(&mut self, line: &GCodeLine) {
        if let Some(new_temp) = line.has_value(b'S') {
            self.m_highest_bed_temp = self.m_highest_bed_temp.max(new_temp as i32);
        }
    }

    /// GCodeProcessor.cpp:3712-3719. BBS: when chamber_temp>40,caculate time required for heating
    fn process_m191(&mut self, line: &GCodeLine) {
        if line.has_value(b'S').is_some_and(|chamber_temp| chamber_temp > 40.0) {
            self.simulate_st_synchronize(720.0);
        }
    }

    /// Runs `set` for the time modes the machine limits of the G-code count for: the first one, and the others from the
    /// first move on.
    fn for_each_envelope(&mut self, mut set: impl FnMut(&mut MachineLimits, usize)) {
        let enabled = self.m_time_processor.machine_envelope_processing_enabled;
        for i in 0..ETimeMode::COUNT {
            if i == NORMAL || enabled {
                set(&mut self.m_time_processor.machine_limits, i);
            }
        }
    }

    /// GCodeProcessor.cpp:3722-3744
    fn process_m201(&mut self, line: &GCodeLine) {
        // see http://reprap.org/wiki/G-code#M201:_Set_max_printing_acceleration
        let inches = !matches!(self.m_flavor, GCodeFlavor::GcfRepRapSprinter | GCodeFlavor::GcfRepRapFirmware) && self.m_units == EUnits::Inches;
        let factor = if inches { INCHES_TO_MM } else { 1.0 };
        self.for_each_envelope(|limits, i| {
            set_axis_values(
                line,
                factor,
                i,
                [
                    &mut limits.machine_max_acceleration_x,
                    &mut limits.machine_max_acceleration_y,
                    &mut limits.machine_max_acceleration_z,
                    &mut limits.machine_max_acceleration_e,
                ],
            )
        });
    }

    /// GCodeProcessor.cpp:3746-3773
    fn process_m203(&mut self, line: &GCodeLine) {
        // see http://reprap.org/wiki/G-code#M203:_Set_maximum_feedrate
        if self.m_flavor == GCodeFlavor::GcfRepetier {
            return;
        }

        // see http://reprap.org/wiki/G-code#M203:_Set_maximum_feedrate
        // http://smoothieware.org/supported-g-codes
        use GCodeFlavor::{GcfKlipper, GcfMarlinFirmware, GcfMarlinLegacy, GcfSmoothie};
        let factor = if matches!(self.m_flavor, GcfMarlinLegacy | GcfMarlinFirmware | GcfSmoothie | GcfKlipper) { 1.0 } else { MMMIN_TO_MMSEC };
        self.for_each_envelope(|limits, i| {
            set_axis_values(
                line,
                factor,
                i,
                [&mut limits.machine_max_speed_x, &mut limits.machine_max_speed_y, &mut limits.machine_max_speed_z, &mut limits.machine_max_speed_e],
            )
        });
    }

    /// GCodeProcessor.cpp:3775-3806
    fn process_m204(&mut self, line: &GCodeLine) {
        for i in 0..ETimeMode::COUNT {
            if i != NORMAL && !self.m_time_processor.machine_envelope_processing_enabled {
                continue;
            }
            let machine = &mut self.m_time_processor.machines[i];
            if let Some(value) = line.has_value(b'S') {
                // Legacy acceleration format. This format is used by the legacy Marlin, MK2 or MK3 firmware
                // It is also generated by PrusaSlicer to control acceleration per extrusion type
                // (perimeters, first layer etc) when 'Marlin (legacy)' flavor is used.
                machine.set_acceleration(value);
                machine.set_travel_acceleration(value);
                if let Some(value) = line.has_value(b'T') {
                    machine.set_retract_acceleration(value);
                }
            } else {
                // New acceleration format, compatible with the upstream Marlin.
                if let Some(value) = line.has_value(b'P') {
                    machine.set_acceleration(value);
                }
                if let Some(value) = line.has_value(b'R') {
                    machine.set_retract_acceleration(value);
                }
                if let Some(value) = line.has_value(b'T') {
                    // Interpret the T value as the travel acceleration in the new Marlin format.
                    machine.set_travel_acceleration(value);
                }
            }
        }
    }

    /// GCodeProcessor.cpp:3808-3836
    fn process_m205(&mut self, line: &GCodeLine) {
        self.for_each_envelope(|limits, i| {
            if line.has_x() {
                set_option_value(&mut limits.machine_max_jerk_y, i, line.x());
            }
            set_jerk_values(line, 1.0, i, limits);
            if let Some(value) = line.has_value(b'S') {
                set_option_value(&mut limits.machine_min_extruding_rate, i, value);
            }
            if let Some(value) = line.has_value(b'T') {
                set_option_value(&mut limits.machine_min_travel_rate, i, value);
            }
        });
    }

    /// GCodeProcessor.cpp:3838-3890
    fn process_set_velocity_limit(&mut self, line: &GCodeLine) {
        let TimeProcessor { machine_limits, machines, .. } = &mut self.m_time_processor;
        // handle SQUARE_CORNER_VELOCITY
        if let Some(jerk) = klipper_regex_value(line.raw(), "SQUARE_CORNER_VELOCITY") {
            for i in 0..ETimeMode::COUNT {
                set_option_value(&mut machine_limits.machine_max_jerk_x, i, jerk);
                set_option_value(&mut machine_limits.machine_max_jerk_y, i, jerk);
            }
        }
        if let Some(accl) = klipper_regex_value(line.raw(), "ACCEL") {
            for machine in machines {
                machine.set_acceleration(accl);
                machine.set_travel_acceleration(accl);
            }
        }
        if let Some(speed) = klipper_regex_value(line.raw(), "VELOCITY") {
            for i in 0..ETimeMode::COUNT {
                set_option_value(&mut machine_limits.machine_max_speed_x, i, speed);
                set_option_value(&mut machine_limits.machine_max_speed_y, i, speed);
            }
        }
    }

    /// GCodeProcessor.cpp:3892-3902
    fn process_m221(&mut self, line: &GCodeLine) {
        if let (Some(value_s), None) = (line.has_value(b'S'), line.has_value(b'T')) {
            for machine in &mut self.m_time_processor.machines {
                machine.extrude_factor_override_percentage = value_s * 0.01;
            }
        }
    }

    /// GCodeProcessor.cpp:3904-3912
    fn process_m400(&mut self, line: &GCodeLine) {
        if let Some(value_s) = line.has_value(b'S') {
            self.simulate_st_synchronize(value_s);
        } else if let Some(value_p) = line.has_value(b'P') {
            self.simulate_st_synchronize((value_p as f64 * 0.001) as f32);
        }
    }

    /// GCodeProcessor.cpp:3914-3923
    fn process_m401(&mut self) {
        if self.m_flavor != GCodeFlavor::GcfRepetier {
            return;
        }
        self.m_cached_position.position = self.m_start_position;
        self.m_cached_position.feedrate = self.m_feedrate;
    }

    /// GCodeProcessor.cpp:3925-3957
    fn process_m402(&mut self, line: &GCodeLine) {
        if self.m_flavor != GCodeFlavor::GcfRepetier {
            return;
        }

        // see for reference:
        // https://github.com/repetier/Repetier-Firmware/blob/master/src/ArduinoAVR/Repetier/Printer.cpp
        // void Printer::GoToMemoryPosition(bool x, bool y, bool z, bool e, float feed)

        let has_xyz = !(line.has_char(b'X') || line.has_char(b'Y') || line.has_char(b'Z'));

        for a in X..=E {
            let p = self.m_cached_position.position[a] as f32;
            // The C++ looks for an axis named by the byte 0, 1 or 2 in the line.
            if (a == E || has_xyz || line.has_char(a as u8)) && p != f32::MAX {
                self.m_start_position[a] = p as f64;
            }
        }

        // As above, a value after the byte 4.
        let p = line.has_value(4).unwrap_or(self.m_cached_position.feedrate);
        if p != f32::MAX {
            self.m_feedrate = p;
        }
    }

    /// GCodeProcessor.cpp:3959-3974
    fn process_m566(&mut self, line: &GCodeLine) {
        for i in 0..ETimeMode::COUNT {
            set_jerk_values(line, MMMIN_TO_MMSEC, i, &mut self.m_time_processor.machine_limits);
        }
    }

    /// GCodeProcessor.cpp:3976-3985
    fn process_m702(&mut self, line: &GCodeLine) {
        if line.has_char(b'C') {
            // MK3 MMU2 specific M code:
            // M702 C is expected to be sent by the custom end G-code when finalizing a print.
            // The MK3 unit shall unload and park the active filament into the MMU2 unit.
            self.m_time_processor.extruder_unloaded = true;
            self.simulate_st_synchronize(self.get_filament_unload_time());
        }
    }

    /// GCodeProcessor.cpp:3987-4046
    fn process_t(&mut self, command: &str) {
        // std::from_chars: the leading digits; a number that does not fit leaves the 0 it was set to.
        let digits = command[1..].bytes().take_while(u8::is_ascii_digit).count();
        if digits == 0 {
            return;
        }
        let new_extruder = command[1..1 + digits].parse::<u32>().unwrap_or(0);

        if new_extruder > 254 {
            // BBS: T255, T1000 and T1100 is used as special command for BBL machine and does not cost time. return directly
            let marlin = matches!(self.m_flavor, GCodeFlavor::GcfMarlinLegacy | GCodeFlavor::GcfMarlinFirmware);
            if !(marlin && matches!(new_extruder, 1000 | 1100 | 255)) {
                log::error!("Invalid T command ({command}).");
            }
            return;
        }

        let id = new_extruder as u8;
        if self.m_extruder_id == id {
            return;
        }
        if id as usize >= self.m_result.filaments_count {
            log::error!("Invalid T command ({command}).");
        } else {
            self.m_last_extruder_id = self.m_extruder_id;
            self.process_filaments(CustomGCodeType::ToolChange);
            self.m_extruder_id = id;
            self.m_cp_color.current = self.m_extruder_colors[id as usize];
            // BBS: increase filament change times
            self.m_result.print_statistics.total_filament_changes += 1;

            // Specific to the MK3 MMU2:
            // The initial value of extruder_unloaded is set to true indicating
            // that the filament is parked in the MMU2 unit and there is nothing to be unloaded yet.
            let mut extra_time = self.get_filament_unload_time();
            self.m_time_processor.extruder_unloaded = false;
            extra_time += self.get_filament_load_time();
            extra_time += self.m_time_processor.machine_tool_change_time;
            self.simulate_st_synchronize(extra_time);
        }

        // store tool change move
        self.store_move_vertex(EMoveType::ToolChange, EMovePathType::NoopMove);
    }

    /// GCodeProcessor.cpp:4770-4827
    fn store_move_vertex(&mut self, move_type: EMoveType, path_type: EMovePathType) {
        use EMoveType::{ColorChange, CustomGCode, PausePrint, Seam};
        self.m_last_line_id = match move_type {
            ColorChange | PausePrint | CustomGCode => self.m_line_id + 1,
            Seam => self.m_last_line_id,
            _ => self.m_line_id,
        };

        let extruder_id = self.m_extruder_id as usize;
        let extruder_offset = self.m_extruder_offsets[extruder_id];
        let moved = |x: f64, y: f64, z: f32| add([(x + self.m_x_offset) as f32, (y + self.m_y_offset) as f32, z], extruder_offset);

        // BBS: apply plate's and extruder's offset to arc interpolation points
        if matches!(path_type, EMovePathType::ArcMoveCw | EMovePathType::ArcMoveCcw) {
            let points = self.m_interpolation_points.iter().map(|p| {
                let z = if self.m_processing_start_custom_gcode { self.m_first_layer_height } else { p[2] };
                moved(p[0] as f64, p[1] as f64, z)
            });
            self.m_interpolation_points = points.collect();
        }

        let z = if self.m_processing_start_custom_gcode {
            self.m_first_layer_height
        } else {
            (self.m_end_position[Z] - self.m_z_offset as f64) as f32
        };
        let moves_count = self.m_result.moves.len() as f32;
        let vertex = MoveVertex {
            gcode_id: self.m_last_line_id,
            move_type,
            extrusion_role: self.m_extrusion_role.shared(),
            extruder_id: self.m_extruder_id,
            cp_color_id: self.m_cp_color.current,
            // BBS: add plate's offset to the rendering vertices
            position: moved(self.m_end_position[X], self.m_end_position[Y], z),
            delta_extruder: (self.m_end_position[E] - self.m_start_position[E]) as f32,
            feedrate: self.m_feedrate,
            width: self.m_width,
            height: self.m_height,
            mm3_per_mm: self.m_mm3_per_mm,
            fan_speed: self.m_fan_speed,
            temperature: self.m_extruder_temps[extruder_id],
            time: [moves_count, 0.0],
            // layer_duration: set later
            layer_duration: self.m_layer_id as f32,
            // BBS: add arc move related data
            move_path_type: path_type,
            arc_center_position: moved(self.m_arc_center[0] as f64, self.m_arc_center[1] as f64, self.m_arc_center[2]),
            interpolation_points: self.m_interpolation_points.clone(),
            ..Default::default()
        };
        self.m_result.moves.push(vertex);

        if move_type == Seam {
            self.m_seams_count += 1;
        }

        // stores stop time placeholders for later use
        if matches!(move_type, ColorChange | PausePrint) {
            for machine in self.m_time_processor.machines.iter_mut().filter(|m| m.enabled) {
                machine.stop_times.push(kinematics::StopTime { g1_line_id: self.m_g1_line_id, ..Default::default() });
            }
        }
    }

    /// GCodeProcessor.cpp:4829-4833
    fn set_extrusion_role(&mut self, role: ExtrusionRole) {
        self.process_role_cache();
        self.m_extrusion_role = role;
    }

    fn process_role_cache(&mut self) {
        let extruder_id = self.m_extruder_id as usize;
        let (diameter, density) = (self.m_result.filament_diameters[extruder_id], self.m_result.filament_densities[extruder_id]);
        self.m_used_filaments.process_role_cache(self.m_extrusion_role, diameter, density);
    }

    /// GCodeProcessor.cpp:4950-4954
    fn get_filament_load_time(&self) -> f32 {
        // BBS: change load time to machine config and all extruder has same value
        if self.m_time_processor.extruder_unloaded {
            0.0
        } else {
            self.m_time_processor.filament_load_times
        }
    }

    /// GCodeProcessor.cpp:4956-4960
    fn get_filament_unload_time(&self) -> f32 {
        // BBS: change unload time to machine config and all extruder has same value
        if self.m_time_processor.extruder_unloaded {
            0.0
        } else {
            self.m_time_processor.filament_unload_times
        }
    }

    /// GCodeProcessor.cpp:4971-4989
    fn process_custom_gcode_time(&mut self, code: CustomGCodeType) {
        for machine in self.m_time_processor.machines.iter_mut().filter(|m| m.enabled) {
            machine.gcode_time.needed = true;
            // FIXME this simulates st_synchronize! is it correct?
            // The estimated time may be longer than the real print time.
            machine.simulate_st_synchronize(0.0);
            machine.close_custom_gcode_time(code);
        }
    }

    /// GCodeProcessor.cpp:4991-5004
    fn process_filaments(&mut self, code: CustomGCodeType) {
        if code == CustomGCodeType::ColorChange {
            self.m_used_filaments.process_color_change_cache();
        }

        if code == CustomGCodeType::ToolChange {
            let extruder_id = self.m_extruder_id as usize;
            self.m_used_filaments.process_model_cache(extruder_id);
            self.m_used_filaments.process_support_cache(extruder_id);
            self.m_used_filaments.process_total_volume_cache(extruder_id);
            // BBS: reset remaining filament
            self.m_remaining_volume = self.m_nozzle_volume;
        }
    }

    /// GCodeProcessor.cpp:5006-5011: simulates firmware st_synchronize() call
    fn simulate_st_synchronize(&mut self, additional_time: f32) {
        for machine in &mut self.m_time_processor.machines {
            machine.simulate_st_synchronize(additional_time);
        }
    }

    /// GCodeProcessor.cpp:5013-5038
    fn update_estimated_times_stats(&mut self) {
        let mode_times = |mode: ETimeMode| Mode {
            time: self.get_time(mode),
            prepare_time: self.get_prepare_time(mode),
            custom_gcode_times: self.get_custom_gcode_times(mode, true),
            moves_times: self.get_moves_time(mode),
            roles_times: self.get_roles_time(mode).into_iter().map(|(role, time)| (role.shared(), time)).collect(),
            layers_times: self.get_layers_time(mode),
            preview_layers_times: Vec::new(),
        };
        let normal = mode_times(ETimeMode::Normal);
        let stealth = if self.is_stealth_time_estimator_enabled() { mode_times(ETimeMode::Stealth) } else { Mode::default() };
        self.m_result.roles_times = [ETimeMode::Normal, ETimeMode::Stealth].map(|mode| self.get_roles_time(mode));
        self.m_result.used_filaments_per_role = self.m_used_filaments.filaments_per_role.clone();

        let statistics = &mut self.m_result.shared.print_statistics;
        statistics.modes = [normal, stealth];
        let used = &self.m_used_filaments;
        statistics.volumes_per_color_change = used.volumes_per_color_change.clone();
        statistics.model_volumes_per_extruder = used.model_volumes_per_extruder.clone();
        statistics.wipe_tower_volumes_per_extruder = used.wipe_tower_volumes_per_extruder.clone();
        statistics.support_volumes_per_extruder = used.support_volumes_per_extruder.clone();
        statistics.flush_per_filament = used.flush_per_filament.clone();
        statistics.total_volumes_per_extruder = used.total_volumes_per_extruder.clone();
        statistics.used_filaments_per_role.clear();
        for (role, filament) in &used.filaments_per_role {
            let entry = statistics.used_filaments_per_role.entry(role.shared() as u8).or_insert((0.0, 0.0));
            entry.0 += filament.0;
            entry.1 += filament.1;
        }
    }

    /// GCodeProcessor.cpp:5041-5108. BBS: ugly code...
    fn update_slice_warnings(&mut self) {
        let used_extruders: Vec<usize> = self.m_used_filaments.total_volumes_per_extruder.keys().copied().collect();
        let warning = |msg: &str, error_code: &str, params: Vec<String>| SliceWarning {
            level: 1,
            msg: msg.to_string(),
            error_code: error_code.to_string(),
            params,
        };
        let mut warnings = Vec::new();

        let mut params: Vec<String> = Vec::new();
        if self.m_highest_bed_temp != 0 {
            for &id in &used_extruders {
                // get_filament_vitrification_temperature (cpp:4962-4969)
                let temperature = self.m_result.filament_vitrification_temperature.get(id).copied().unwrap_or(0);
                if temperature != 0 && self.m_highest_bed_temp >= temperature {
                    params.push(id.to_string());
                }
            }
        }
        if !params.is_empty() {
            warnings.push(warning(BED_TEMP_TOO_HIGH_THAN_FILAMENT, "1000C001", params));
        }

        // bbs:HRC checker
        let mut params: Vec<String> = Vec::new();
        let mut nozzle_hrc = self.m_result.nozzle_hrc;
        if nozzle_hrc <= 0 {
            nozzle_hrc = get_hrc_by_nozzle_type(self.m_result.nozzle_type);
        }
        if nozzle_hrc != 0 {
            for &id in &used_extruders {
                let hrc = self.m_result.required_nozzle_hrc.get(id).copied().unwrap_or(0);
                if hrc != 0 && nozzle_hrc < hrc {
                    params.push(id.to_string());
                }
            }
        }
        if !params.is_empty() {
            warnings.push(warning(NOZZLE_HRC_CHECKER, "1000C002", params));
        }

        if !self.m_result.support_traditional_timelapse {
            warnings.push(warning(NOT_SUPPORT_TRADITIONAL_TIMELAPSE, "1000C003", Vec::new()));
        }

        if self.m_result.timelapse_warning_code & 1 != 0 {
            warnings.push(warning(NOT_GENERATE_TIMELAPSE, "1001C001", Vec::new()));
        }
        if (self.m_result.timelapse_warning_code >> 1) & 1 != 0 {
            warnings.push(warning(NOT_GENERATE_TIMELAPSE, "1001C002", Vec::new()));
        }

        self.m_result.warnings = warnings;
    }
}

/// Print.cpp:3112-3142 `Print::get_hrc_by_nozzle_type`: the hardness of `resources/info/nozzle_info.json`, which holds what
/// the C++ falls back to without the file.
pub fn get_hrc_by_nozzle_type(nozzle_type: i32) -> i32 {
    use crate::print_config::enums::NozzleType;
    match nozzle_type {
        t if t == NozzleType::NtHardenedSteel as i32 => 55,
        t if t == NozzleType::NtStainlessSteel as i32 => 20,
        t if t == NozzleType::NtBrass as i32 => 2,
        _ => 0,
    }
}

/// PrintConfig.cpp:9390-9405 `is_XL_printer`
pub fn is_xl_printer(config: &DynamicPrintConfig) -> bool {
    single::<String>(config, "printer_notes")
        .is_some_and(|notes| notes.contains("PRINTER_VENDOR_PRUSA3D") && notes.contains("PRINTER_MODEL_XL"))
}

/// The loops over an axis' feedrate in `process_G1` and `process_G2_G3`: the axis' own limit may slow the whole move.
fn limit_feedrate_factor(curr: &mut shared::State, limits: &Limits, a: usize, min_feedrate_factor: f32) -> f32 {
    curr.abs_axis_feedrate[a] = curr.axis_feedrate[a].abs();
    if curr.abs_axis_feedrate[a] != 0.0 {
        let axis_max_feedrate = limits.axis_max_feedrate(a);
        if axis_max_feedrate != 0.0 {
            return min_feedrate_factor.min((axis_max_feedrate as f64 / curr.abs_axis_feedrate[a]) as f32);
        }
    }
    min_feedrate_factor
}

fn apply_feedrate_factor(curr: &mut shared::State, block: &mut TimeBlock, min_feedrate_factor: f32) {
    curr.feedrate *= min_feedrate_factor;
    block.feedrate_profile.cruise = curr.feedrate;

    if min_feedrate_factor < 1.0 {
        for a in X..=E {
            curr.axis_feedrate[a] *= min_feedrate_factor as f64;
            curr.abs_axis_feedrate[a] *= min_feedrate_factor as f64;
        }
    }
}

/// GCodeProcessor.cpp:2848-2957 and 3290-3393: the speeds at the two ends of the block, from its jerk limits and from the
/// move before it, then the block joins the planner.
fn plan_block(machine: &mut TimeMachine, limits: &Limits, mut block: TimeBlock, acceleration: f32) {
    /// GCodeProcessor.cpp:2861
    const PREVIOUS_FEEDRATE_THRESHOLD: f32 = 0.0001;

    let curr = &mut machine.curr;
    let prev = &machine.prev;

    for a in X..=E {
        let axis_max_jerk = limits.axis_max_jerk(a);
        if curr.abs_axis_feedrate[a] > axis_max_jerk as f64 {
            curr.safe_feedrate = curr.safe_feedrate.min(axis_max_jerk);
        }
    }

    block.feedrate_profile.exit = curr.safe_feedrate;

    // calculates block entry feedrate
    let cruise = block.feedrate_profile.cruise;
    let mut vmax_junction = curr.safe_feedrate;
    if !machine.blocks.is_empty() && prev.feedrate > PREVIOUS_FEEDRATE_THRESHOLD {
        let prev_speed_larger = prev.feedrate > cruise;
        let smaller_speed_factor = if prev_speed_larger { cruise / prev.feedrate } else { prev.feedrate / cruise };
        // Pick the smaller of the nominal speeds. Higher speed shall not be achieved at the junction during coasting.
        vmax_junction = if prev_speed_larger { cruise } else { prev.feedrate };

        let mut v_factor = 1.0f32;
        let mut limited = false;

        // Limit an axis. We have to differentiate coasting from the reversal of an axis movement, or a full stop.
        // X, Y and Z together:
        let mut exit_v = prev.exit_direction.map(|v| prev.feedrate * v);
        if prev_speed_larger {
            exit_v = exit_v.map(|v| v * smaller_speed_factor);
        }
        let entry_v = curr.enter_direction.map(|v| cruise * v);
        let mut jerk_v = sub(entry_v, exit_v).map(f32::abs);
        let max_xyz_jerk_v = limits.xyz_max_jerk();
        for i in 0..3 {
            if jerk_v[i] > max_xyz_jerk_v[i] {
                v_factor *= max_xyz_jerk_v[i] / jerk_v[i];
                jerk_v = jerk_v.map(|v| v * v_factor);
                limited = true;
            }
        }

        // E:
        let mut v_exit = prev.axis_feedrate[E] as f32;
        let mut v_entry = curr.axis_feedrate[E] as f32;

        if prev_speed_larger {
            v_exit *= smaller_speed_factor;
        }

        if limited {
            v_exit *= v_factor;
            v_entry *= v_factor;
        }

        // Calculate the jerk depending on whether the axis is coasting in the same direction or reversing a direction.
        let jerk = if v_exit > v_entry {
            if v_entry > 0.0 || v_exit < 0.0 {
                // coasting
                v_exit - v_entry
            } else {
                // axis reversal
                v_exit.max(-v_entry)
            }
        } else if v_entry < 0.0 || v_exit > 0.0 {
            // coasting
            v_entry - v_exit
        } else {
            // axis reversal
            (-v_exit).max(v_entry)
        };

        let axis_max_jerk = limits.axis_max_jerk(E);
        if jerk > axis_max_jerk {
            v_factor *= axis_max_jerk / jerk;
            limited = true;
        }

        if limited {
            vmax_junction *= v_factor;
        }

        // Now the transition velocity is known, which maximizes the shared exit / entry velocity while
        // respecting the jerk factors, it may be possible, that applying separate safe exit / entry velocities will achieve
        // faster prints.
        let vmax_junction_threshold = vmax_junction * 0.99;

        // Not coasting. The machine will stop and start the movements anyway, better to start the segment from start.
        if prev.safe_feedrate > vmax_junction_threshold && curr.safe_feedrate > vmax_junction_threshold {
            vmax_junction = curr.safe_feedrate;
        }
    }

    let v_allowable = max_allowable_speed(-acceleration, curr.safe_feedrate, block.distance);
    block.feedrate_profile.entry = vmax_junction.min(v_allowable);

    block.max_entry_speed = vmax_junction;
    block.nominal_length = cruise <= v_allowable;
    block.recalculate = true;
    block.safe_feedrate = curr.safe_feedrate;

    // calculates block trapezoid
    block.calculate_trapezoid();

    // updates previous
    machine.prev = machine.curr.clone();

    machine.blocks.push(block);

    if machine.blocks.len() > kinematics::PLANNER_REFRESH_THRESHOLD {
        machine.calculate_time(kinematics::PLANNER_QUEUE_SIZE, 0.0);
    }
}

/// `if (line.has_x()) set_option_value(x, i, line.x() * factor);` and so on for each axis.
fn set_axis_values(line: &GCodeLine, factor: f32, i: usize, options: [&mut Vec<f32>; 4]) {
    for (axis, option) in AXES.into_iter().zip(options) {
        if line.has(axis) {
            set_option_value(option, i, line.value(axis) * factor);
        }
    }
}

fn set_jerk_values(line: &GCodeLine, factor: f32, i: usize, limits: &mut MachineLimits) {
    let MachineLimits { machine_max_jerk_x, machine_max_jerk_y, machine_max_jerk_z, machine_max_jerk_e, .. } = limits;
    set_axis_values(line, factor, i, [machine_max_jerk_x, machine_max_jerk_y, machine_max_jerk_z, machine_max_jerk_e]);
}

/// `config.option<ConfigOption...>(key)`: the value, when the configuration has the option.
fn single<'a, T: 'static>(config: &'a DynamicPrintConfig, key: &str) -> Option<&'a T> {
    config.option(key)?.single_value_any()?.downcast_ref()
}

fn values<'a, T: 'static>(config: &'a DynamicPrintConfig, key: &str) -> Option<&'a [T]> {
    config.option(key)?.vector_values_any()?.downcast_ref::<Vec<T>>().map(Vec::as_slice)
}

/// GCodeProcessor.cpp:2577-2588 `GCodeProcessor::detect_producer`
fn detect_producer(comment: &str) -> Option<EProducer> {
    PRODUCERS.iter().any(|producer| comment.contains(producer)).then_some(EProducer::SnapmakerOrca)
}

/// PrintConfig.cpp `make_counter_clockwise(const Pointfs&)`: the points in the order that turns to the left.
fn make_counter_clockwise(mut area: Vec<(f64, f64)>) -> Vec<(f64, f64)> {
    let count = area.len();
    let doubled_area: f64 = (0..count)
        .map(|i| {
            let (p, q) = (area[i], area[(i + 1) % count]);
            p.0 * q.1 - q.0 * p.1
        })
        .sum();
    if doubled_area < 0.0 {
        area.reverse();
    }
    area
}

/// `std::regex_search` for `\d+\.\d+` and `std::stof` of what it finds.
fn first_decimal_number(s: &str) -> Option<f32> {
    let b = s.as_bytes();
    let digits_end = |from: usize| from + b[from..].iter().take_while(|c| c.is_ascii_digit()).count();
    let mut start = 0;
    while start < b.len() {
        let point = digits_end(start);
        if point > start && b.get(point) == Some(&b'.') {
            let end = digits_end(point + 1);
            if end > point + 1 {
                return s[start..end].parse().ok();
            }
        }
        start = point.max(start) + 1;
    }
    None
}

/// `boost::split(tokens, s, boost::is_any_of(separator), boost::token_compress_on)`
fn split_token_compress_on(s: &str, separator: char) -> Vec<String> {
    let mut tokens = vec![String::new()];
    let mut after_separator = false;
    for c in s.chars() {
        if c != separator {
            if let Some(token) = tokens.last_mut() {
                token.push(c);
            }
        } else if !after_separator {
            tokens.push(String::new());
        }
        after_separator = c == separator;
    }
    tokens
}
