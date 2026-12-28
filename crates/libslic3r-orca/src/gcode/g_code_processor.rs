//! OrcaSlicer's `GCode/GCodeProcessor.cpp` and `.hpp`: the reader of the finished G-code, which estimates the print
//! time, adds up the filament and writes both back into the text (`M73`, the comments of the header).
//!
//! Bambu Studio's processor is another one by now (its printers have several extruders and nozzles), so this one is
//! ported whole. The plain types of the result are the shared crate's, whose `total_filament_changes` it uses.
//!
//! Partial. What only the preview reads is left out: the actual speed, travelled distance, acceleration, jerk and pressure
//! advance of a move, and the statistics of the loading times. So are the masses of the plate and of the bodies, and the belt's
//! origin of a belt printer. The masses of the objects are kept for `--export-statistics` alone (`keep_object_masses`).
//!
//! Not here: the settings of Simplify3D's and SuperSlicer's G-code and the comments of the foreign slicers. `Producers` lists
//! none of them, so the C++ never gets there either.

mod check_valid;
mod commands;
mod filament_change;
mod kinematics;
mod limits;
mod moves;
mod post_process;
mod pre_cooling_injector;

use super::machine_frame_transform::MachineFrameTransform;
use super::exclusion_volume_path_check::{ExclusionVolumePathChecker, ExclusionVolumePathHit};
use crate::g_code_writer::{gcode_flavor, GCodeWriter};
use crate::print_config::enums::{GCodeFlavor, WipeTowerType};
use commands::KlipperGCodeState;
use kinematics::{ActualSpeedMoves, TimeBlock, TimeMachine};
use libslic3r::config::{ConfigBase, ConfigOptionInts, ConfigOptionPoints, ConfigOptionResolver, ForwardCompatibilitySubstitutionRule};
use libslic3r::custom_g_code::{Item, Type as CustomGCodeType};
use libslic3r::extruder::ExtruderType;
use libslic3r::extrusion_entity::ExtrusionRole as SharedRole;
use libslic3r::g_code_reader::{Axis, GCodeLine, GCodeReader};
use libslic3r::gcode::g_code_processor::{
    self as shared, get_object_label_id, get_z_height, parse_number, skip_type_map, AxisCoords, CachedPosition, CpColor, EMoveType, EPositioningType, ETimeMode, EUnits,
    MachineLimits, Mode, MoveVertex, SeamsDetector, SkipType, SliceWarning, SMOOTH_TIMELAPSE_WITHOUT_PRIME_TOWER,
};
use libslic3r::geometry::Vec3d;
use libslic3r::libslic3r::EPSILON;
use libslic3r::log_crate as log;
use libslic3r::multi_nozzle_utils::{LayeredNozzleGroupResult, NozzleStatusRecorder};
use libslic3r::print_config::config_def::{static_print_config_defaults, DynamicPrintConfig};
use libslic3r_snapmaker::config_access::ConfigAccess;
use moves::SmoothArc;
pub use pre_cooling_injector::{MACHINE_END_GCODE_START_TAG, MACHINE_START_GCODE_END_TAG};
use std::collections::{BTreeMap, HashMap};
use std::f64::consts::PI;
use std::ops::{Deref, DerefMut};
use std::sync::Arc;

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
/// Prusa Firmware 1_75mm_MK2
const DEFAULT_ACCELERATION: f32 = 1500.0;
const DEFAULT_RETRACT_ACCELERATION: f32 = 1500.0;
const DEFAULT_TRAVEL_ACCELERATION: f32 = 1250.0;
const MIN_EXTRUDERS_COUNT: usize = 5;
/// `MAXIMUM_EXTRUDER_NUMBER`
const MAXIMUM_EXTRUDER_NUMBER: usize = 64;
const DEFAULT_FILAMENT_DIAMETER: f32 = 1.75;
const DEFAULT_FILAMENT_HRC: i32 = 0;
pub(super) const DEFAULT_FILAMENT_DENSITY: f32 = 1.245;
const DEFAULT_FILAMENT_COST: f32 = 29.99;
const DEFAULT_FILAMENT_VITRIFICATION_TEMPERATURE: i32 = 0;

/// GCodeProcessor.cpp:97-101
const FLUSH_START_TAG: &str = " FLUSH_START";
const FLUSH_END_TAG: &str = " FLUSH_END";
/// The purge of a virtual move (`VG1`)
const VFLUSH_START_TAG: &str = " VFLUSH_START";
const VFLUSH_END_TAG: &str = " VFLUSH_END";
/// What the printer may leave out, and what it is
const SKIPPABLE_START_TAG: &str = " SKIPPABLE_START";
const SKIPPABLE_END_TAG: &str = " SKIPPABLE_END";
const SKIPPABLE_TYPE_TAG: &str = " SKIPTYPE: ";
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
pub(super) const NORMAL: usize = ETimeMode::Normal as usize;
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

/// GCodeProcessor.cpp:204-208: the first value beyond the end
fn get_option_value(option: &[f32], id: usize) -> f32 {
    option.get(id).or(option.first()).copied().unwrap_or(0.0)
}

fn sqr(x: f32) -> f32 {
    x * x
}

fn sqr_f64(x: f64) -> f64 {
    x * x
}

/// `Vec3f::squaredNorm()` of the Eigen OrcaSlicer is built with
fn squared_norm(v: [f32; 3]) -> f32 {
    (v[0] * v[0] + v[1] * v[1]) + v[2] * v[2]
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
    /// `machine_limits.machine_max_junction_deviation`, for which the shared limits have no place
    machine_max_junction_deviation: Vec<f32>,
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
        let defaults = static_print_config_defaults("MachineEnvelopeConfig");
        TimeProcessor {
            extruder_unloaded: true,
            machine_envelope_processing_enabled: false,
            machine_limits: machine_envelope_config(defaults),
            machine_max_junction_deviation: junction_deviation_config(defaults),
            filament_load_times: 0.0,
            filament_unload_times: 0.0,
            machine_tool_change_time: 0.0,
            machines,
        }
    }
}

fn junction_deviation_config(config: &DynamicPrintConfig) -> Vec<f32> {
    config.floats("machine_max_junction_deviation").iter().map(|&v| v as f32).collect()
}

/// The members of `MachineEnvelopeConfig` the time estimate reads, but for `machine_max_junction_deviation`.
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

    /// How much of each filament is drawn back, and whether the filament was just changed (`m_track_retracted_filament`)
    filament_retracted_volume: Vec<f64>,
    recent_toolchange: bool,
}

impl UsedFilaments {
    fn on_toolchange(&mut self) {
        self.recent_toolchange = true;
    }

    /// GCodeProcessor.cpp:2558-2578: what is left of a move of the filament after it made up for the retractions.
    fn apply_retraction_tracking(&mut self, mut extruded_volume: f64, filament_id: usize, parking_volume: f64, extra_loading_volume: f64) -> f64 {
        if filament_id >= self.filament_retracted_volume.len() {
            self.filament_retracted_volume.resize(filament_id + 1, parking_volume);
        }
        if std::mem::take(&mut self.recent_toolchange) {
            extruded_volume -= extra_loading_volume;
        }

        let retracted_volume = &mut self.filament_retracted_volume[filament_id];
        *retracted_volume -= extruded_volume;
        if *retracted_volume < 0.0 {
            return -std::mem::take(retracted_volume);
        }
        0.0
    }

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

    /// The time pass inserts actual speed moves in front of the moves of its blocks, and the stored vertex has no block of its
    /// own, so it shifts with every insertion made before it.
    fn on_moves_inserted(&mut self, id_map: &[(usize, usize)]) {
        if let Some(move_id) = &mut self.move_id {
            let before = id_map.partition_point(|(id, _)| id < move_id);
            if let Some((id, new_id)) = id_map[..before].last() {
                *move_id += new_id - id;
            }
        }
    }

    /// The place the move had, when it was put to the end.
    fn update(&mut self, result: &mut GCodeProcessorResult, height: f32) -> Option<usize> {
        let (move_id, custom_gcode_id) = (self.move_id?, self.custom_gcode_per_print_z_id?);
        let position = result.moves.last()?.position;
        let mut vertex = result.moves.remove(move_id);
        vertex.position = position;
        vertex.height = height;
        result.moves.push(vertex);
        let role = result.move_roles.remove(move_id);
        result.move_roles.push(role);
        result.custom_gcode_per_print_z[custom_gcode_id].print_z = position[2] as f64;
        *self = Self::default();
        Some(move_id)
    }
}

/// An extrusion of a part or of its supports as `add_object_mass` weighs it, to be located in the objects.
pub struct MassMove {
    /// The middle of the move at the height of the nozzle, in the frame of the stored moves.
    pub point: [f64; 3],
    pub support: bool,
    pub layer: usize,
    pub sum: MassSum,
}

/// GCodeProcessor.hpp:282-313 `struct Sum`, without the moments.
#[derive(Clone, Copy, Default)]
pub struct MassSum {
    pub mass: f64,
    pub volume: f64,
}

impl MassSum {
    fn add(&mut self, other: &Self) {
        self.mass += other.mass;
        self.volume += other.volume;
    }
}

/// GCodeProcessor.hpp:280-333 `struct ObjectMass`: the material extruded for one object instance. Its index among the instances
/// of its model object, and what each layer adds.
#[derive(Clone, Default)]
pub struct ObjectMass {
    pub name: String,
    pub instance: i32,
    pub printed_on_layer: Vec<MassSum>,
}

impl ObjectMass {
    /// GCodeProcessor.cpp:7813-7820
    pub fn add(&mut self, extrusion: &MassMove) {
        if self.printed_on_layer.len() <= extrusion.layer {
            self.printed_on_layer.resize(extrusion.layer + 1, MassSum::default());
        }
        self.printed_on_layer[extrusion.layer].add(&extrusion.sum);
    }

    /// `total()`, after `finalize_object_masses` (GCodeProcessor.cpp:7895-7908) has added each layer to the one above.
    pub fn total(&self) -> MassSum {
        self.printed_on_layer.iter().fold(MassSum::default(), |mut total, layer| {
            total.add(layer);
            total
        })
    }
}

/// GCodeProcessor.hpp:150-269 `struct GCodeProcessorResult`: the shared result and the members only this engine has.
pub struct GCodeProcessorResult {
    pub shared: shared::GCodeProcessorResult,
    pub backtrace_enabled: bool,
    pub nozzle_hrc: i32,
    /// `NozzleType` of each extruder
    pub nozzle_type: Vec<i32>,
    /// `BedType`, `btCount` until the settings of a G-code file name one
    pub bed_type: i32,
    /// `extrusion_role` of the moves. The moves themselves have the shared role, which knows no internal bridge.
    pub move_roles: Vec<ExtrusionRole>,
    /// `time` of the two modes, which the shared statistics have as a float
    pub times: [f64; ETimeMode::COUNT],
    /// The times of the roles in the two modes and `used_filaments_per_role` of the statistics, with the internal bridges apart. The
    /// shared statistics, whose role is the shared one, count them as bridges, and so do the moves.
    pub roles_times: [Vec<(ExtrusionRole, f32)>; ETimeMode::COUNT],
    pub used_filaments_per_role: BTreeMap<ExtrusionRole, (f64, f64)>,
    /// The members `exclusion_volume_*`: the first move through a volume that a nozzle must not enter
    pub exclusion_volume_conflict: Option<ExclusionVolumePathHit>,
    /// `print_statistics.total_travel_distance`
    pub total_travel_distance: f32,
    /// The extrusions of the objects, of a processor that keeps them.
    pub mass_moves: Option<Vec<MassMove>>,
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
            nozzle_type: Vec::new(),
            bed_type: crate::print_config::enums::BedType::BtCount as i32,
            move_roles: Vec::new(),
            times: [0.0; ETimeMode::COUNT],
            roles_times: Default::default(),
            used_filaments_per_role: BTreeMap::new(),
            exclusion_volume_conflict: None,
            total_travel_distance: 0.0,
            mass_moves: None,
        }
    }

    /// GCodeProcessor.cpp:602-638 `void GCodeProcessorResult::reset()`
    fn reset(&mut self) {
        self.shared.reset();
        self.backtrace_enabled = false;
        self.move_roles.clear();
        self.times = [0.0; ETimeMode::COUNT];
        self.roles_times = Default::default();
        self.used_filaments_per_role.clear();
        self.exclusion_volume_conflict = None;
    }
}

/// GCodeProcessor.hpp:730-741 `enum class EProducer`, the two a G-code file can be recognized as.
#[derive(Clone, Copy, PartialEq, Eq)]
enum EProducer {
    Unknown,
    OrcaSlicer,
}

/// GCodeProcessor.cpp:640-665 `Producers`
const PRODUCERS: [&str; 4] = [
    crate::libslic3r_version::SLIC3R_APP_NAME,
    "generated by OrcaSlicer",
    "generated by BambuStudio",
    "BambuStudio",
];

/// What the placeholders of the costs need of the print (`m_print->print_statistics()` and its configuration).
#[derive(Clone, Copy, Default)]
pub struct PrintCosts {
    pub time_cost: f64,
    pub total_wipe_tower_cost: f64,
    pub total_wipe_tower_filament: f64,
}

/// GCodeProcessor.hpp:1447-1454 `struct PositionState`
#[derive(Debug, Clone, Copy)]
pub struct PositionState {
    pub position: Vec3d,
    pub axis_known: [bool; 3],
}

impl PositionState {
    pub fn has_known_xy(&self) -> bool {
        self.axis_known[X] && self.axis_known[Y]
    }

    pub fn has_known_z(&self) -> bool {
        self.axis_known[Z]
    }
}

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
    m_printer_model: String,
    /// The volume of the nozzle of each extruder
    m_nozzle_volume: Vec<f32>,
    m_start_position: AxisCoords,
    m_end_position: AxisCoords,
    m_origin: AxisCoords,
    /// Whether the G-code has told where the head is on the axes X, Y and Z, and where their origin is
    m_axis_position_known: [bool; 3],
    m_axis_origin_known: [bool; 3],
    m_processing_homing_move: bool,
    m_exclusion_volume_path_checker: ExclusionVolumePathChecker,
    m_cached_position: CachedPosition,
    m_klipper_gcode_states: HashMap<String, KlipperGCodeState>,
    m_wiping: bool,
    m_flushing: bool,
    m_virtual_flushing: bool,
    m_wipe_tower: bool,
    /// Whether the moves of the parked filaments are taken off the filament used
    m_track_retracted_filament: bool,
    m_parking_position: f32,
    m_extra_loading_move: f32,
    m_skippable: bool,
    m_skippable_type: SkipType,
    /// The object being printed, -1 between objects
    m_object_label_id: i32,
    m_print_z: f32,
    m_in_config_block: bool,
    m_belt_printer: bool,
    /// The physical tilt of a belt, in degrees, from the header of the file (`belt_tilt_angle` of the result).
    m_belt_tilt_angle: f32,
    m_machine_frame_transform: MachineFrameTransform,
    /// Whether the waits of the end G-code no longer count
    m_skip_end_gcode_delays: bool,
    /// The arc whose chords are being timed
    m_smooth_arc: Option<SmoothArc>,
    /// What the filament before leaves in the nozzle of each extruder
    m_remaining_volume: Vec<f32>,
    m_manual_filament_change: bool,

    // BBS: x, y offset for gcode generated
    m_x_offset: f64,
    m_y_offset: f64,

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
    /// The filament of each extruder, and the one before it
    m_filament_id: Vec<Option<u8>>,
    m_last_filament_id: Vec<Option<u8>>,
    /// None before the first filament is chosen
    m_extruder_id: Option<u8>,
    m_nozzle_status_recorder: NozzleStatusRecorder,
    m_nozzle_group_result: Option<Arc<LayeredNozzleGroupResult>>,
    /// The place of the current nozzle in the speeds and accelerations of the printer
    m_machine_config_idx: usize,
    /// The extruder of each filament, from 0
    m_filament_maps: Vec<i32>,
    m_physical_extruder_map: Vec<i32>,
    m_extruder_max_nozzle_count: Vec<i32>,
    m_nozzle_diameter: Vec<f64>,
    // What the pass that preheats the next nozzle estimates with
    m_hotend_cooling_rate: Vec<f64>,
    m_hotend_heating_rate: Vec<f64>,
    m_filament_pre_cooling_temp: Vec<i32>,
    m_filament_preheat_temperature_delta: Vec<f64>,
    m_enable_pre_heating: bool,
    m_handle_hotend_as_extruder: bool,
    m_has_filament_switcher: bool,
    m_extruder_colors: Vec<u8>,
    m_extruder_temps: Vec<f32>,
    m_filament_nozzle_temp: Vec<i32>,
    m_filament_nozzle_temp_first_layer: Vec<i32>,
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
    m_g29_time_added: bool,
    m_measure_g29_time: bool,
    m_single_extruder_multi_material: bool,
    m_preheat_time: f32,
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
    pub print_costs: PrintCosts,
    /// What `run_post_process` hands to `Print::active_step_add_warning`, each of the level CRITICAL.
    pub print_warnings: Vec<String>,
}

impl GCodeProcessor {
    /// GCodeProcessor.cpp:2849-2859. `is_bbl_printer` is the static `s_IsBBLPrinter`, which `GCode::do_export` sets.
    pub fn new(is_bbl_printer: bool) -> Self {
        let mut this = GCodeProcessor {
            m_parser: GCodeReader::new(),
            m_parser_config: static_print_config_defaults("GCodeConfig").clone(),
            m_units: EUnits::Millimeters,
            m_global_positioning_type: EPositioningType::Absolute,
            m_e_local_positioning_type: EPositioningType::Absolute,
            m_extruder_offsets: Vec::new(),
            m_flavor: GCodeFlavor::GcfRepRapSprinter,
            m_printer_model: String::new(),
            m_nozzle_volume: Vec::new(),
            m_start_position: [0.0; 4],
            m_end_position: [0.0; 4],
            m_origin: [0.0; 4],
            m_axis_position_known: [false; 3],
            m_axis_origin_known: [true; 3],
            m_processing_homing_move: false,
            m_exclusion_volume_path_checker: ExclusionVolumePathChecker::default(),
            m_cached_position: CachedPosition::default(),
            m_klipper_gcode_states: HashMap::new(),
            m_wiping: false,
            m_flushing: false,
            m_virtual_flushing: false,
            m_wipe_tower: false,
            m_track_retracted_filament: false,
            m_parking_position: 0.0,
            m_extra_loading_move: 0.0,
            m_skippable: false,
            m_skippable_type: SkipType::StNone,
            m_object_label_id: -1,
            m_print_z: 0.0,
            m_in_config_block: false,
            m_belt_printer: false,
            m_belt_tilt_angle: 0.0,
            m_machine_frame_transform: MachineFrameTransform::default(),
            m_skip_end_gcode_delays: false,
            m_smooth_arc: None,
            m_remaining_volume: Vec::new(),
            m_manual_filament_change: false,
            m_x_offset: 0.0,
            m_y_offset: 0.0,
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
            m_filament_id: Vec::new(),
            m_last_filament_id: Vec::new(),
            m_extruder_id: None,
            m_nozzle_status_recorder: NozzleStatusRecorder::new(),
            m_nozzle_group_result: None,
            m_machine_config_idx: 0,
            m_filament_maps: Vec::new(),
            m_physical_extruder_map: Vec::new(),
            m_extruder_max_nozzle_count: Vec::new(),
            m_nozzle_diameter: Vec::new(),
            m_hotend_cooling_rate: Vec::new(),
            m_hotend_heating_rate: Vec::new(),
            m_filament_pre_cooling_temp: Vec::new(),
            m_filament_preheat_temperature_delta: Vec::new(),
            m_enable_pre_heating: false,
            m_handle_hotend_as_extruder: false,
            m_has_filament_switcher: false,
            m_extruder_colors: Vec::new(),
            m_extruder_temps: Vec::new(),
            m_filament_nozzle_temp: Vec::new(),
            m_filament_nozzle_temp_first_layer: Vec::new(),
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
            m_g29_time_added: false,
            m_measure_g29_time: false,
            m_single_extruder_multi_material: false,
            m_preheat_time: 0.0,
            m_preheat_steps: 1,
            m_disable_m73: false,
            m_producer: EProducer::Unknown,
            m_current_config: DynamicPrintConfig::new(),
            m_time_processor: TimeProcessor::new(),
            m_used_filaments: UsedFilaments::default(),
            m_result: GCodeProcessorResult::new(),
            s_result_id: 0,
            s_is_bbl_printer: is_bbl_printer,
            print_costs: PrintCosts::default(),
            print_warnings: Vec::new(),
        };
        this.reset();
        this
    }

    /// GCodeProcessor.cpp:3154-3332 `void GCodeProcessor::apply_config(const PrintConfig& config)`
    pub fn apply_config(&mut self, config: &DynamicPrintConfig) {
        self.apply_parser_config(config);

        self.m_flavor = gcode_flavor(config);
        self.m_printer_model = config.string("printer_model").to_string();

        self.m_single_extruder_multi_material = config.boolean("single_extruder_multi_material");

        let filament_count = config.floats("filament_diameter").len();
        let extruders_count = filament_count;
        self.m_result.filaments_count = filament_count;

        // On SEMM printers using Type 2 wipe tower with filament ramming (e.g. Prusa MMU),
        // filaments are parked in the cooling tube and oscillate during cooling/stamping/loading.
        // Track per-filament retracted volume so those non-extruding moves are not billed as plastic.
        let is_wipe_tower_type2 = !self.s_is_bbl_printer && config.int("wipe_tower_type") == WipeTowerType::Type2 as i32;
        self.m_track_retracted_filament = self.m_single_extruder_multi_material
            && filament_count > 1
            && config.boolean("enable_prime_tower")
            && is_wipe_tower_type2
            && config.boolean("enable_filament_ramming");
        if self.m_track_retracted_filament {
            self.m_parking_position = config.float("parking_pos_retraction") as f32;
            self.m_extra_loading_move = config.float("extra_loading_move") as f32;
        }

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

        self.m_nozzle_volume = config.floats("nozzle_volume").iter().map(|volume| *volume as f32).collect();
        self.m_physical_extruder_map = config.ints("physical_extruder_map").to_vec();
        // Multi-nozzle context state, consumed by the multi-nozzle time model and pre-heat injector.
        self.m_extruder_max_nozzle_count = config.ints("extruder_max_nozzle_count").to_vec();
        // Pre-heat / pre-cool injector estimator inputs. The C++ looks for `has_filament_switcher` too, which is no option
        // of a `PrintConfig`: it stays off, as does `handle_hotend_as_extruder`, which only the other overload reads.
        self.m_nozzle_diameter = config.floats("nozzle_diameter").to_vec();
        self.m_hotend_cooling_rate = config.floats("hotend_cooling_rate").to_vec();
        self.m_hotend_heating_rate = config.floats("hotend_heating_rate").to_vec();
        self.m_filament_pre_cooling_temp = config.ints("filament_pre_cooling_temperature").to_vec();
        self.m_filament_preheat_temperature_delta = config.floats("filament_preheat_temperature_delta").to_vec();
        self.m_enable_pre_heating = config.boolean("enable_pre_heating");
        self.m_result.extruder_types = config.ints("extruder_type").iter().map(|ty| ExtruderType::from_i32(*ty)).collect();
        self.m_result.printer_extruder_variant = config.strings("printer_extruder_variant").to_vec();
        self.m_result.printer_extruder_id = config.ints("printer_extruder_id").to_vec();

        self.m_result.nozzle_hrc = config.int("nozzle_hrc");
        self.m_result.nozzle_type = config.ints("nozzle_type").to_vec();

        // 1 based idxs
        let mut filament_map = config.ints("filament_map").to_vec();
        // if filament map has wrong length, set filament to master extruder_id
        filament_map.resize(filament_count, config.int("master_extruder_id"));

        self.m_extruder_temps.resize(extruders_count, 0.0);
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
        self.m_filament_nozzle_temp_first_layer = ints("nozzle_temperature_initial_layer");
        self.m_filament_nozzle_temp = ints("nozzle_temperature");
        for (temperature, first_layer) in self.m_filament_nozzle_temp.iter_mut().zip(&self.m_filament_nozzle_temp_first_layer) {
            if *temperature == 0 {
                // This means the value should be ignored and first layer temp should be used.
                *temperature = *first_layer;
            }
        }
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
            self.m_time_processor.machine_max_junction_deviation = junction_deviation_config(config);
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

        self.m_filament_maps = config.ints("filament_map").iter().map(|extruder| extruder - 1).collect();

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

        // Belt printer: the frame of the machine, for the check of the areas.
        self.m_machine_frame_transform = MachineFrameTransform::new(config);
        self.m_belt_printer = config.boolean("belt_printer");
    }

    /// `GCodeReader::apply_config` (GCodeReader.cpp:19-27): the members of `GCodeConfig`.
    fn apply_parser_config(&mut self, config: &DynamicPrintConfig) {
        let keys = self.m_parser_config.keys();
        self.m_parser_config.apply_only(config, &keys, true).expect("a value of the same option");
    }

    /// GCodeProcessor.cpp:3269-3286 and 3713-3727: the accelerations each time machine starts with.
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

    /// GCodeProcessor.cpp:3333-3777 `void GCodeProcessor::apply_config(const DynamicPrintConfig& config)`, for the settings
    /// read from a G-code file.
    pub fn apply_config_dynamic(&mut self, config: &DynamicPrintConfig) {
        self.m_current_config = config.clone();

        self.apply_parser_config(config);

        // BBS
        if let Some(nozzle_volume) = values::<f64>(config, "nozzle_volume") {
            self.m_nozzle_volume = nozzle_volume.iter().map(|volume| *volume as f32).collect();
        }
        if let Some(&nozzle_hrc) = single::<i32>(config, "nozzle_hrc") {
            self.m_result.nozzle_hrc = nozzle_hrc;
        }
        for (key, target) in [
            ("physical_extruder_map", &mut self.m_physical_extruder_map),
            ("extruder_max_nozzle_count", &mut self.m_extruder_max_nozzle_count),
            ("filament_pre_cooling_temperature", &mut self.m_filament_pre_cooling_temp),
            ("printer_extruder_id", &mut self.m_result.shared.printer_extruder_id),
            ("nozzle_type", &mut self.m_result.nozzle_type),
        ] {
            if let Some(values) = values::<i32>(config, key) {
                *target = values.to_vec();
            }
        }
        for (key, target) in [
            ("nozzle_diameter", &mut self.m_nozzle_diameter),
            ("hotend_cooling_rate", &mut self.m_hotend_cooling_rate),
            ("hotend_heating_rate", &mut self.m_hotend_heating_rate),
            ("filament_preheat_temperature_delta", &mut self.m_filament_preheat_temperature_delta),
        ] {
            if let Some(values) = values::<f64>(config, key) {
                *target = values.to_vec();
            }
        }
        for (key, target) in [
            ("enable_pre_heating", &mut self.m_enable_pre_heating),
            ("handle_hotend_as_extruder", &mut self.m_handle_hotend_as_extruder),
            ("has_filament_switcher", &mut self.m_has_filament_switcher),
        ] {
            if let Some(&value) = single::<bool>(config, key) {
                *target = value;
            }
        }
        if let Some(extruder_type) = values::<i32>(config, "extruder_type") {
            self.m_result.extruder_types = extruder_type.iter().map(|ty| ExtruderType::from_i32(*ty)).collect();
        }
        if let Some(variants) = values::<String>(config, "printer_extruder_variant") {
            self.m_result.printer_extruder_variant = variants.to_vec();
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
        if let Some(wrapping_exclude_area) = points("wrapping_exclude_area") {
            self.m_result.wrapping_exclude_area = wrapping_exclude_area;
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
        if let Some(model) = single::<String>(config, "printer_model") {
            self.m_printer_model = model.clone();
        }
        if let Some(filament_map) = values::<i32>(config, "filament_map") {
            self.m_filament_maps = filament_map.iter().map(|extruder| extruder - 1).collect();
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

        let is = |key: &str| single::<bool>(config, key).copied();
        let is_semm = is("single_extruder_multi_material") == Some(true);
        let has_prime_tower = is("enable_prime_tower").or(is("wipe_tower")) == Some(true);
        let is_type2 =
            !self.s_is_bbl_printer && (!config.has("wipe_tower_type") || config.int("wipe_tower_type") == WipeTowerType::Type2 as i32);
        let ramming_enabled = is("enable_filament_ramming") != Some(false);
        self.m_track_retracted_filament = is_semm && extruders_count > 1 && has_prime_tower && is_type2 && ramming_enabled;
        if self.m_track_retracted_filament {
            if let Some(&parking_position) = single::<f64>(config, "parking_pos_retraction") {
                self.m_parking_position = parking_position as f32;
            }
            if let Some(&extra_loading_move) = single::<f64>(config, "extra_loading_move") {
                self.m_extra_loading_move = extra_loading_move as f32;
            }
        }

        if let Some(extruder_offset) = points("extruder_offset") {
            let offset = |p: &(f64, f64)| [p.0 as f32, p.1 as f32, 0.0];
            // BBS: for single extruder multi material, only use the offset of first extruder
            self.m_extruder_offsets = if is_semm {
                vec![offset(&extruder_offset[0]); extruders_count]
            } else {
                extruder_offset.iter().map(offset).collect()
            };
        }
        if self.m_extruder_offsets.len() < extruders_count {
            self.m_extruder_offsets.resize(extruders_count, [0.0; 3]);
        }

        // BBS. The colours are only taken when there are as many as the result has, which has none here.
        let filament_colour = values::<String>(config, "filament_colour").unwrap_or_default();
        if filament_colour.len() == result.extruder_colors.len() {
            for (color, value) in result.extruder_colors.iter_mut().zip(filament_colour).filter(|(color, _)| color.is_empty()) {
                *color = value.clone();
            }
        }
        if result.extruder_colors.len() < extruders_count {
            result.extruder_colors.resize(extruders_count, String::new());
        }
        // replace missing values with default
        for color in result.extruder_colors.iter_mut().filter(|c| c.is_empty()) {
            *color = "#FF8000".to_string();
        }

        self.m_extruder_colors = (0..result.extruder_colors.len()).map(|i| i as u8).collect();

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
            let TimeProcessor { machine_limits: limits, machine_max_junction_deviation, .. } = &mut self.m_time_processor;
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
                ("machine_max_jerk_z", &mut limits.machine_max_jerk_z),
                ("machine_max_jerk_e", &mut limits.machine_max_jerk_e),
                ("machine_max_junction_deviation", machine_max_junction_deviation),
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
        if let Some(&manual_filament_change) = single::<bool>(config, "manual_filament_change") {
            self.m_manual_filament_change = manual_filament_change;
        }
        if config.has("curr_bed_type") {
            self.m_result.bed_type = config.int("curr_bed_type");
        }
        if let Some(&z_offset) = single::<f64>(config, "z_offset") {
            self.m_z_offset = z_offset as f32;
        }

        // Reprocessing an existing g-code reaches apply_config through this overload; rebuild the per-filament nozzle
        // grouping onto the result.
        self.ensure_nozzle_group_result();
    }

    /// GCodeProcessor.cpp:3779-3782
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

    /// GCodeProcessor.cpp:3784-3895
    pub fn reset(&mut self) {
        self.m_units = EUnits::Millimeters;
        self.m_global_positioning_type = EPositioningType::Absolute;
        self.m_e_local_positioning_type = EPositioningType::Absolute;
        self.m_extruder_offsets = vec![[0.0; 3]; MIN_EXTRUDERS_COUNT];
        self.m_flavor = GCodeFlavor::GcfRepRapSprinter;
        self.m_nozzle_volume = vec![0.0; MAXIMUM_EXTRUDER_NUMBER];

        self.m_start_position = [0.0; 4];
        self.m_end_position = [0.0; 4];
        self.m_origin = [0.0; 4];
        self.m_axis_position_known = [false; 3];
        self.m_axis_origin_known = [true; 3];
        self.m_processing_homing_move = false;
        self.m_exclusion_volume_path_checker.clear();
        self.m_cached_position.reset();
        self.m_klipper_gcode_states.clear();
        self.m_wiping = false;
        self.m_flushing = false;
        self.m_virtual_flushing = false;
        self.m_wipe_tower = false;
        self.m_track_retracted_filament = false;
        self.m_parking_position = 0.0;
        self.m_extra_loading_move = 0.0;
        self.m_skippable = false;
        self.m_skippable_type = SkipType::StNone;
        self.m_skip_end_gcode_delays = false;
        self.m_remaining_volume = vec![0.0; MAXIMUM_EXTRUDER_NUMBER];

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
        self.m_in_config_block = false;
        self.m_belt_tilt_angle = 0.0;

        self.m_extrusion_role = ExtrusionRole::None;
        self.m_filament_id = vec![None; MAXIMUM_EXTRUDER_NUMBER];
        self.m_last_filament_id = vec![None; MAXIMUM_EXTRUDER_NUMBER];
        self.m_extruder_id = None;
        self.m_nozzle_status_recorder = NozzleStatusRecorder::new();
        self.m_nozzle_group_result = None;
        self.m_machine_config_idx = 0;
        self.m_extruder_colors = (0..MIN_EXTRUDERS_COUNT).map(|i| i as u8).collect();
        self.m_extruder_temps = vec![0.0; MIN_EXTRUDERS_COUNT];
        self.m_physical_extruder_map.clear();
        self.m_extruder_max_nozzle_count = vec![1];
        self.m_nozzle_diameter.clear();
        self.m_hotend_cooling_rate = vec![2.0];
        self.m_hotend_heating_rate = vec![2.0];
        self.m_filament_pre_cooling_temp = vec![0];
        self.m_filament_preheat_temperature_delta.clear();
        self.m_enable_pre_heating = false;
        self.m_handle_hotend_as_extruder = false;
        self.m_has_filament_switcher = false;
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
        self.m_g29_time_added = false;
        self.m_preheat_time = 0.0;
        self.m_preheat_steps = 1;
    }

    /// GCodeProcessor.cpp:7345-7353
    pub fn init_filament_maps_and_nozzle_type_when_import_only_gcode(&mut self) {
        let extruders = libslic3r::triangle_selector::EnforcerBlockerType::extruder_max().0 as usize;
        if self.m_filament_maps.is_empty() {
            self.m_filament_maps = vec![1; extruders];
        }
        if self.m_result.nozzle_type.is_empty() {
            // NozzleType::ntUndefine
            self.m_result.nozzle_type = vec![0; extruders];
        }
    }

    /// GCodeProcessor.cpp:3918-3995: reads a G-code file with the settings it carries, as the stand-alone viewer does.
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

        // if the gcode was produced by OrcaSlicer, extract the config from it
        if self.m_producer == EProducer::OrcaSlicer {
            let mut config = DynamicPrintConfig::new();
            let failed = |e: libslic3r::config::ConfigurationError| std::io::Error::other(e.to_string());
            config.apply(static_print_config_defaults("FullPrintConfig"), false).map_err(failed)?;
            // Silently substitute unknown values by new ones for loading configurations from OrcaSlicer's own G-code.
            // Showing substitution log or errors may make sense, but we are not really reading many values from the G-code
            // config, thus a probability of incorrect substitution is low and the G-code viewer is a consumer-only anyways.
            config.load_from_gcode_file(filename, ForwardCompatibilitySubstitutionRule::EnableSilent).map_err(failed)?;
            // Get the correct printer vendor based on the `printer_model` field
            if let Some(model) = single::<String>(&config, "printer_model").filter(|model| !model.is_empty()) {
                self.s_is_bbl_printer = model.starts_with("Bambu Lab");
            }
            let filament_count = config.strings("filament_colour").len();
            let mut filament_map = config.ints("filament_map").to_vec();
            if filament_count != filament_map.len() {
                filament_map.resize(filament_count, 1);
                let filament_map = Box::new(ConfigOptionInts::from_values(filament_map));
                config.set_key_value("filament_map", filament_map);
            }
            self.apply_config_dynamic(&config);
        }

        // process gcode
        self.initialize(filename);
        self.initialize_result_moves();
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

    /// GCodeProcessor.cpp:3997-4005: the streaming interface, for processing G-codes just generated.
    pub fn initialize(&mut self, filename: &str) {
        self.m_result.filename = filename.to_string();
        self.s_result_id += 1;
        self.m_result.id = self.s_result_id;
    }

    /// GCodeProcessor.hpp: 1st move must be a dummy move
    pub fn initialize_result_moves(&mut self) {
        self.m_result.moves.push(MoveVertex::default());
        self.m_result.move_roles.push(ExtrusionRole::None);
    }

    /// GCodeProcessor.hpp:1484-1486: which nozzle prints which filament, for the limits of the nozzle at work.
    pub fn initialize_from_context(&mut self, nozzle_group_result: Option<Arc<LayeredNozzleGroupResult>>) {
        self.m_nozzle_group_result = nozzle_group_result;
    }

    /// `set_mass_locator` (GCodeProcessor.hpp:1476-1481): the result keeps the extrusions of the objects.
    pub fn keep_object_masses(&mut self) {
        self.m_result.mass_moves = Some(Vec::new());
    }

    /// GCodeProcessor.cpp:4007-4013
    pub fn process_buffer(&mut self, buffer: &str) {
        let mut parser = std::mem::take(&mut self.m_parser);
        parser.parse_buffer(buffer, |_, line| self.process_gcode_line(line, false));
        self.m_parser = parser;
    }

    /// GCodeProcessor.cpp:4014-4017
    pub fn configure_exclusion_volume_path_check(&mut self, config: &DynamicPrintConfig) {
        self.m_exclusion_volume_path_checker.configure(config);
    }

    /// GCodeProcessor.cpp:4019-4025
    pub fn get_current_position(&self) -> PositionState {
        let [x, y, z, _] = self.m_end_position;
        PositionState { position: Vec3d::new(x, y, z), axis_known: self.m_axis_position_known }
    }

    /// GCodeProcessor.cpp:4048-4091. The C++ is told whether to post-process the file it was initialized with; here the
    /// text of that file is given, and the finished one returned.
    pub fn finalize(&mut self, post_process: Option<&str>) -> Option<String> {
        // update width/height of wipe moves
        for vertex in self.m_result.moves.iter_mut().filter(|m| m.move_type == EMoveType::Wipe) {
            vertex.width = WIPE_WIDTH;
            vertex.height = WIPE_HEIGHT;
        }

        // Orca: final pass -- also drains any filament-change delay still buffered because
        // calculate_time early-returns with fewer than two queued blocks (see calculate_time).
        self.calculate_time(0, 0.0, EMoveType::Noop, true);

        // process the time blocks
        for machine in self.m_time_processor.machines.iter_mut().filter(|machine| machine.gcode_time.needed) {
            machine.close_custom_gcode_time(CustomGCodeType::ColorChange);
        }

        // UsedFilaments::process_caches (GCodeProcessor.cpp:2701-2709)
        let filament_id = self.filament_id();
        self.m_used_filaments.process_color_change_cache();
        self.m_used_filaments.process_model_cache(filament_id);
        self.process_role_cache();
        self.m_used_filaments.process_wipe_tower_cache(filament_id);
        self.m_used_filaments.process_support_cache(filament_id);
        self.m_used_filaments.process_total_volume_cache(filament_id);

        self.update_estimated_times_stats();
        self.m_result.initial_layer_time = self.m_time_processor.machines[NORMAL].first_layer_time;
        self.update_summary();

        let gcode = post_process.map(|gcode| match self.run_post_process(gcode) {
            (gcode, Some(usage)) => self.run_second_pass_injection(gcode, &usage),
            (gcode, None) => gcode,
        });

        // GCodeProcessor.cpp:4027-4046 `update_exclusion_volume_path_check_result`
        self.m_result.exclusion_volume_conflict = self.m_exclusion_volume_path_checker.first_hit().copied();
        // BBS: update slice warning
        self.update_slice_warnings();
        gcode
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

    // GCodeProcessor.cpp:4093-4125
    pub fn get_time(&self, mode: ETimeMode) -> f64 {
        self.m_time_processor.machines[mode as usize].time
    }

    pub fn get_prepare_time(&self, mode: ETimeMode) -> f32 {
        self.m_time_processor.machines[mode as usize].prepare_time
    }

    pub fn get_time_dhm(&self, mode: ETimeMode) -> String {
        libslic3r::utils::short_time(&libslic3r::utils::get_time_dhms(self.get_time(mode) as f32))
    }

    pub fn get_custom_gcode_times(&self, mode: ETimeMode, include_remaining: bool) -> Vec<(CustomGCodeType, (f32, f32))> {
        let machine = &self.m_time_processor.machines[mode as usize];
        let mut total_time = 0.0f32;
        let mut ret = Vec::with_capacity(machine.gcode_time.times.len());
        for &(ty, time) in &machine.gcode_time.times {
            let remaining = if include_remaining { (machine.time - total_time as f64) as f32 } else { 0.0 };
            ret.push((ty, (time, remaining)));
            total_time += time;
        }
        ret
    }

    /// GCodeProcessor.cpp:4499-4770
    fn process_tags(&mut self, comment: &str, producers_enabled: bool) {
        // The tags a producer adds to its own: none of those this engine knows has any.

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

        // ; OBJECT_ID  start
        if comment.starts_with(" start printing object") {
            self.m_object_label_id = get_object_label_id(comment);
            return;
        }

        // ; OBJECT_ID  end
        if comment.starts_with(" stop printing object") {
            self.m_object_label_id = -1;
            return;
        }

        // ; Z_HEIGHT:
        if comment.starts_with(" Z_HEIGHT:") {
            self.m_print_z = get_z_height(comment);
            return;
        }

        // ;Z: -- the layer Z tag non-BBL printers write. Only read on a belt printer.
        if self.m_belt_printer && comment.starts_with("Z:") {
            self.m_print_z = get_z_height(comment);
            return;
        }

        if comment.starts_with(" CONFIG_BLOCK_START") {
            self.m_in_config_block = true;
            return;
        }
        if comment.starts_with(" CONFIG_BLOCK_END") {
            self.m_in_config_block = false;
            return;
        }

        // Belt printer: derive the physical tilt magnitude from the slicing-rotation angle header comment. Only the belt header
        // carries it outside the config block, which lists the key for every printer.
        if let Some(angle) = comment.strip_prefix(" belt_slice_rotation_angle = ").filter(|_| !self.m_in_config_block) {
            if let Ok(angle) = angle.trim().parse::<f32>() {
                self.m_belt_tilt_angle = angle.abs();
            }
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
            self.m_used_filaments.process_wipe_tower_cache(self.filament_id());
            return;
        }

        // SKIPPABLE region tags. Mark the current section so its time blocks are stamped with the skip type.
        if comment.starts_with(SKIPPABLE_START_TAG) {
            self.m_skippable = true;
            return;
        }
        if comment.starts_with(SKIPPABLE_END_TAG) {
            self.m_skippable = false;
            self.m_skippable_type = SkipType::StNone;
            return;
        }

        // skippable type
        if let Some(ty) = comment.strip_prefix(SKIPPABLE_TYPE_TAG) {
            self.m_skippable_type = if self.m_skippable { skip_type_map(ty).unwrap_or(SkipType::StOther) } else { SkipType::StNone };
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

        if comment.starts_with(VFLUSH_START_TAG) {
            self.m_virtual_flushing = true;
            return;
        }
        if comment.starts_with(VFLUSH_END_TAG) {
            self.m_virtual_flushing = false;
            return;
        }

        // End gcode marker: skip post-print M400 S/P dwells after this point so the M73 estimate reports
        // print-completion time, not post-print filtration/cooldown.
        if comment == MACHINE_END_GCODE_START_TAG {
            self.m_skip_end_gcode_delays = true;
            return;
        }

        // Orca: Integrate filament consumption for purging performed to an external device and controlled via macros
        // (eg. Happy Hare) in the filament consumption stats.
        if comment.starts_with(EXTERNAL_PURGE_TAG) {
            if let Some(de) = first_decimal_number(comment) {
                let volume_extruded_filament = self.area_filament_cross_section() * de;
                self.m_used_filaments.update_flush_per_filament(self.filament_id(), volume_extruded_filament);
            }
            return;
        }

        if !producers_enabled || self.m_producer == EProducer::OrcaSlicer {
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
                        self.process_t(tool_change_cmd, None);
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
            self.store_move_vertex(EMoveType::PausePrint);
            self.store_custom_gcode(CustomGCodeType::PausePrint, self.filament_id() as i32 + 1, String::new());
            self.process_custom_gcode_time(CustomGCodeType::PausePrint);
            return;
        }

        // custom code tag
        if comment == reserved_tag(ETags::CustomCode, self.s_is_bbl_printer) {
            self.store_move_vertex(EMoveType::CustomGCode);
            self.store_custom_gcode(CustomGCodeType::Custom, self.filament_id() as i32 + 1, String::new());
            return;
        }

        // layer change tag
        if comment == reserved_tag(ETags::LayerChange, self.s_is_bbl_printer) {
            self.m_layer_id += 1;
        }
    }

    /// GCodeProcessor.cpp:4659-4735, the color change tag
    fn process_color_change(&mut self, comment: &str) {
        const DEFAULT_COLORS: [&str; 6] = [
            "#0B2C7A", // bluish
            "#1C8891", "#AAF200", "#F5CE0A", "#D16830", "#942616", // reddish
        ];

        let mut filament_id = 0u8;
        let mut color = DEFAULT_COLORS[0].to_string();
        let is_valid_color = |color: &str| color.len() == 7 && color.starts_with('#') && color.bytes().skip(1).all(|c| c.is_ascii_hexdigit());

        let tokens = split_token_compress_on(comment, ',');
        if let Some(number) = tokens.get(1).and_then(|token| token.strip_prefix('T')) {
            let mut eid = 0i32;
            if !parse_number(number, &mut eid) || !(0..=255).contains(&eid) {
                log::error!("GCodeProcessor encountered an invalid value for Color_Change ({comment}).");
                return;
            }
            filament_id = eid as u8;
        }
        if let Some(token) = tokens.get(2) {
            if is_valid_color(token) {
                color = token.clone();
            }
        } else {
            color = DEFAULT_COLORS[self.m_last_default_color_id].to_string();
            self.m_last_default_color_id = (self.m_last_default_color_id + 1) % DEFAULT_COLORS.len();
        }

        if let Some(extruder_color) = self.m_extruder_colors.get_mut(filament_id as usize) {
            // color_change position in list of color for preview
            *extruder_color = (self.m_extruder_offsets.len() as u8).wrapping_add(self.m_cp_color.counter);
        }
        self.m_cp_color.counter += 1;
        if self.m_cp_color.counter == u8::MAX {
            self.m_cp_color.counter = 0;
        }

        if self.filament_id() == filament_id as usize {
            self.m_cp_color.current = self.m_extruder_colors[filament_id as usize];
            self.store_move_vertex(EMoveType::ColorChange);
            self.store_custom_gcode(CustomGCodeType::ColorChange, filament_id as i32 + 1, color);
            self.process_custom_gcode_time(CustomGCodeType::ColorChange);
            self.process_filaments(CustomGCodeType::ColorChange);
        }
    }

    fn store_custom_gcode(&mut self, gcode_type: CustomGCodeType, extruder: i32, color: String) {
        let item = Item { print_z: self.m_end_position[Z], gcode_type, extruder, color, extra: String::new() };
        self.m_result.custom_gcode_per_print_z.push(item);
        self.m_options_z_corrector.set(&self.m_result);
    }


    /// GCodeProcessor.cpp:7707-7805
    fn store_move_vertex(&mut self, move_type: EMoveType) {
        use EMoveType::{ColorChange, CustomGCode, PausePrint, Seam};
        self.m_last_line_id = match move_type {
            ColorChange | PausePrint | CustomGCode => self.m_line_id + 1,
            Seam => self.m_last_line_id,
            _ => self.m_line_id,
        };

        let filament_id = self.filament_id();
        // During the start G-code "prepare" stage the toolhead Z is not yet a real
        // print height on a normal printer, so it is pinned to the first-layer height
        // to keep the preview tidy. On a belt the kinematics write the Z, so there it is real.
        let z = if self.m_processing_start_custom_gcode && self.m_belt_tilt_angle == 0.0 {
            self.m_first_layer_height
        } else {
            (self.m_end_position[Z] - self.m_z_offset as f64) as f32
        };
        // BBS: add plate's offset to the rendering vertices
        let position = [(self.m_end_position[X] + self.m_x_offset) as f32, (self.m_end_position[Y] + self.m_y_offset) as f32, z];
        let vertex = MoveVertex {
            gcode_id: self.m_last_line_id,
            move_type,
            extrusion_role: self.m_extrusion_role.shared(),
            extruder_id: filament_id as u8,
            cp_color_id: self.m_cp_color.current,
            position: add(position, self.m_extruder_offsets[filament_id]),
            delta_extruder: (self.m_end_position[E] - self.m_start_position[E]) as f32,
            feedrate: self.m_feedrate,
            width: self.m_width,
            height: self.m_height,
            mm3_per_mm: self.m_mm3_per_mm,
            fan_speed: self.m_fan_speed,
            temperature: self.m_extruder_temps[filament_id],
            // The number of the layer, for good.
            layer_duration: self.m_layer_id as f32,
            object_label_id: self.m_object_label_id,
            print_z: self.m_print_z,
            ..Default::default()
        };
        self.m_result.moves.push(vertex);
        self.m_result.move_roles.push(self.m_extrusion_role);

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

    /// GCodeProcessor.cpp:7837-7893 `add_object_mass`, up to the question which object the extrusion lies in.
    fn add_object_mass(&mut self, volume: f32) {
        // Skirt, prime tower and custom G-code belong to no object, and the brim to the plate alone.
        use ExtrusionRole::{Brim, Custom, Mixed, Skirt, SupportMaterial, SupportMaterialInterface, SupportTransition, WipeTower};
        let role = self.m_extrusion_role;
        if self.m_result.mass_moves.is_none() || volume <= 0.0 || matches!(role, ExtrusionRole::None | Skirt | WipeTower | Custom | Mixed | Brim) {
            return;
        }
        let filament_id = self.filament_id();
        let density = self.m_result.filament_densities.get(filament_id).copied().filter(|density| *density > 0.0);
        let mass = f64::from(volume) * f64::from(density.unwrap_or(DEFAULT_FILAMENT_DENSITY));
        // In the frame of the stored moves, the bead's center half its height below the nozzle, from the move's start to its end.
        let half_height = 0.5 * f64::from(self.m_height);
        let extruder_offset = self.m_extruder_offsets[filament_id].map(f64::from);
        let offset = [self.m_x_offset + extruder_offset[0], self.m_y_offset + extruder_offset[1], -f64::from(self.m_z_offset) - half_height + extruder_offset[2]];
        let place = |position: &AxisCoords, axis: usize| position[axis] + offset[axis];
        // At the nozzle's height, which the layers print at.
        let mut point: [f64; 3] = std::array::from_fn(|axis| 0.5 * (place(&self.m_start_position, axis) + place(&self.m_end_position, axis)));
        point[2] += half_height;
        let support = matches!(role, SupportMaterial | SupportMaterialInterface | SupportTransition);
        let layer = (self.m_layer_id as usize).max(1) - 1;
        let extrusion = MassMove { point, support, layer, sum: MassSum { mass, volume: f64::from(volume) } };
        self.m_result.mass_moves.get_or_insert_default().push(extrusion);
    }

    /// GCodeProcessor.cpp:7910-7914
    fn set_extrusion_role(&mut self, role: ExtrusionRole) {
        self.process_role_cache();
        self.m_extrusion_role = role;
    }

    fn process_role_cache(&mut self) {
        let filament_id = self.filament_id();
        let result = &self.m_result;
        let value = |values: &[f32]| values.get(filament_id).copied().unwrap_or_default();
        let (diameter, density) = (value(&result.filament_diameters), value(&result.filament_densities));
        self.m_used_filaments.process_role_cache(self.m_extrusion_role, diameter, density);
    }

    /// GCodeProcessor.cpp:8262-8279
    fn process_custom_gcode_time(&mut self, code: CustomGCodeType) {
        // FIXME this simulates st_synchronize! is it correct?
        // The estimated time may be longer than the real print time.
        self.simulate_st_synchronize(0.0, EMoveType::Noop);
        for machine in self.m_time_processor.machines.iter_mut().filter(|m| m.enabled) {
            machine.gcode_time.needed = true;
            machine.close_custom_gcode_time(code);
        }
    }

    /// GCodeProcessor.cpp:8298-8379. The actual speed of the moves is left out, but not the moves it adds where that changes:
    /// they shift the others, and a block of a virtual move (`VG1`), which has none of its own, tells its time to the move at
    /// its place.
    fn calculate_time(&mut self, keep_last_n_blocks: usize, additional_time: f32, target_move_type: EMoveType, is_final: bool) {
        let klipper = self.m_flavor == GCodeFlavor::GcfKlipper;
        let mut actual_speed_moves = Vec::new();
        for (mode, machine) in self.m_time_processor.machines.iter_mut().enumerate() {
            machine.klipper = klipper;
            let result = &mut self.m_result.shared;
            let added = machine.calculate_time(result, mode, keep_last_n_blocks, additional_time, target_move_type, is_final);
            if mode == NORMAL {
                actual_speed_moves = added;
            }
        }
        // The moves of a block that has none of its own can fall behind the previous block's or point past the list.
        let count = self.m_result.moves.len();
        let mut last = None;
        actual_speed_moves.retain(|block| {
            let kept = block.move_id < count && last.is_none_or(|last| block.move_id > last);
            if kept {
                last = Some(block.move_id);
            }
            kept
        });
        if !actual_speed_moves.is_empty() {
            self.insert_actual_speed_moves(&actual_speed_moves);
        }
    }

    /// The end of `calculate_time` (GCodeProcessor.cpp:8334-8378)
    fn insert_actual_speed_moves(&mut self, blocks: &[ActualSpeedMoves]) {
        // Walks the blocks back to front, so each shifted move is moved once, into its final slot.
        let inserted: usize = blocks.iter().map(|block| block.positions.iter().flatten().count()).sum();
        let mut id_map = Vec::with_capacity(blocks.len());
        if inserted == 0 {
            id_map.extend(blocks.iter().map(|block| (block.move_id, block.move_id)));
        } else {
            let result = &mut self.m_result;
            let first = blocks[0].move_id;
            let mut tail = result.shared.moves.split_off(first).into_iter();
            let mut tail_roles = result.move_roles.split_off(first).into_iter();
            for block in blocks {
                let before = block.move_id - id_map.last().map_or(first, |(id, _)| id + 1);
                result.shared.moves.extend(tail.by_ref().take(before));
                result.move_roles.extend(tail_roles.by_ref().take(before));
                let (Some(block_move), Some(role)) = (tail.next(), tail_roles.next()) else { break };
                for position in block.positions.iter().flatten() {
                    result.shared.moves.push(MoveVertex {
                        time: [0.0; 2],
                        position: *position,
                        interpolation_points: Vec::new(),
                        internal_only: true,
                        ..block_move.clone()
                    });
                    result.move_roles.push(role);
                }
                id_map.push((block.move_id, result.shared.moves.len()));
                result.shared.moves.push(block_move);
                result.move_roles.push(role);
            }
            result.shared.moves.extend(tail);
            result.move_roles.extend(tail_roles);
        }

        // synchronize blocks' move_ids with after moves for actual speed insertion
        for block in self.m_time_processor.machines.iter_mut().flat_map(|machine| &mut machine.blocks) {
            block.move_id = match id_map.binary_search_by_key(&block.move_id, |(id, _)| *id) {
                Ok(entry) => id_map[entry].1,
                Err(_) => block.move_id + inserted,
            };
        }
        self.m_options_z_corrector.on_moves_inserted(&id_map);
    }

    /// GCodeProcessor.cpp:8381-8393: simulates firmware st_synchronize() call
    fn simulate_st_synchronize(&mut self, additional_time: f32, target_move_type: EMoveType) {
        self.calculate_time(0, additional_time, target_move_type, false);
        if self.m_flavor == GCodeFlavor::GcfKlipper {
            // ToolHead overrides the normal look-ahead window with BUFFER_TIME_HIGH
            // at startup and after synchronization: 2 s on legacy, 1 s on modern Klipper.
            for machine in &mut self.m_time_processor.machines {
                machine.klipper_junction_flush = if machine.requested_accel_to_decel >= 0.0 { 2.0 } else { 1.0 };
                machine.klipper_queue_priming = true;
            }
        }
    }

    /// GCodeProcessor.cpp:8395-8416. The times of the roles and of the travels are not kept by the C++ any more: whoever wants
    /// them adds up the moves (`src/cli_plate_report.cpp`), as is done here.
    fn update_estimated_times_stats(&mut self) {
        let mut modes: [Mode; ETimeMode::COUNT] = Default::default();
        for (mode, stats) in [ETimeMode::Normal, ETimeMode::Stealth].into_iter().zip(&mut modes) {
            let i = mode as usize;
            self.m_result.times[i] = 0.0;
            self.m_result.roles_times[i].clear();
            if i != NORMAL && !self.is_stealth_time_estimator_enabled() {
                continue;
            }

            let mut roles_times = [0.0f32; ExtrusionRole::COUNT];
            let mut travel_time = 0.0f32;
            for (vertex, role) in self.m_result.moves.iter().zip(&self.m_result.move_roles) {
                match vertex.move_type {
                    EMoveType::Extrude => roles_times[*role as usize] += vertex.time[i],
                    EMoveType::Travel => travel_time += vertex.time[i],
                    _ => {}
                }
            }
            let roles_times: Vec<(ExtrusionRole, f32)> =
                ExtrusionRole::ALL.iter().zip(roles_times).filter(|(_, time)| *time > 0.0).map(|((role, ..), time)| (*role, time)).collect();

            *stats = Mode {
                time: self.get_time(mode) as f32,
                prepare_time: self.get_prepare_time(mode),
                custom_gcode_times: self.get_custom_gcode_times(mode, true),
                moves_times: vec![(EMoveType::Travel, travel_time)],
                roles_times: roles_times.iter().map(|(role, time)| (role.shared(), *time)).collect(),
                ..Default::default()
            };
            self.m_result.times[i] = self.get_time(mode);
            self.m_result.roles_times[i] = roles_times;
        }
        self.m_result.used_filaments_per_role = self.m_used_filaments.filaments_per_role.clone();

        let statistics = &mut self.m_result.shared.print_statistics;
        statistics.modes = modes;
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

    /// GCodeProcessor.cpp:8447-8539. BBS: ugly code...
    fn update_slice_warnings(&mut self) {
        let used_filaments: Vec<usize> = self.m_used_filaments.total_volumes_per_extruder.keys().copied().collect();
        let warning = |level: i32, msg: &str, error_code: &str, params: Vec<String>| SliceWarning {
            level,
            msg: msg.to_string(),
            error_code: error_code.to_string(),
            params,
        };
        let result = &self.m_result;
        let mut warnings = Vec::new();

        let mut params: Vec<String> = Vec::new();
        if self.m_highest_bed_temp != 0 {
            for &id in &used_filaments {
                // get_filament_vitrification_temperature (cpp:8253-8259)
                let temperature = result.filament_vitrification_temperature.get(id).copied().unwrap_or(0);
                if temperature != 0 && self.m_highest_bed_temp >= temperature {
                    params.push(id.to_string());
                }
            }
        }
        if !params.is_empty() {
            warnings.push(warning(3, BED_TEMP_TOO_HIGH_THAN_FILAMENT, "1000C001", params));
        }

        // bbs:HRC checker
        let mut params: Vec<String> = Vec::new();
        // store the nozzle hrc of each extruder
        let nozzle_hrc = |nozzle_type: &i32| if result.nozzle_hrc > 0 { result.nozzle_hrc } else { get_hrc_by_nozzle_type(*nozzle_type) };
        let nozzle_hrc_lists: Vec<i32> = result.nozzle_type.iter().map(nozzle_hrc).collect();
        for &id in &used_filaments {
            let filament_hrc = result.required_nozzle_hrc.get(id).copied().unwrap_or(0);
            let extruder = self.m_filament_maps.get(id).and_then(|extruder| usize::try_from(*extruder).ok());
            let extruder_hrc = extruder.and_then(|extruder| nozzle_hrc_lists.get(extruder)).copied().unwrap_or(0);
            if extruder_hrc != 0 && extruder_hrc < filament_hrc {
                params.push(id.to_string());
            }
        }
        if !params.is_empty() {
            warnings.push(warning(3, NOZZLE_HRC_CHECKER, "1000C002", params));
        }

        if !result.support_traditional_timelapse {
            warnings.push(warning(2, NOT_SUPPORT_TRADITIONAL_TIMELAPSE, "10018003", Vec::new()));
            // Compatible with older version for A series
            warnings.push(warning(3, NOT_SUPPORT_TRADITIONAL_TIMELAPSE, "1000C003", Vec::new()));
        }

        for (bit, level, msg, error_code) in [
            (0, 1, NOT_GENERATE_TIMELAPSE, "10014001"),
            (1, 1, NOT_GENERATE_TIMELAPSE, "10014002"),
            (2, 2, SMOOTH_TIMELAPSE_WITHOUT_PRIME_TOWER, "10018004"),
        ] {
            if (result.timelapse_warning_code >> bit) & 1 != 0 {
                warnings.push(warning(level, msg, error_code, Vec::new()));
            }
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

/// `config.option<ConfigOption...>(key)`: the value, when the configuration has the option.
fn single<'a, T: 'static>(config: &'a DynamicPrintConfig, key: &str) -> Option<&'a T> {
    config.option(key)?.single_value_any()?.downcast_ref()
}

fn values<'a, T: 'static>(config: &'a DynamicPrintConfig, key: &str) -> Option<&'a [T]> {
    config.option(key)?.vector_values_any()?.downcast_ref::<Vec<T>>().map(Vec::as_slice)
}

/// GCodeProcessor.cpp:2577-2588 `GCodeProcessor::detect_producer`
fn detect_producer(comment: &str) -> Option<EProducer> {
    PRODUCERS.iter().any(|producer| comment.contains(producer)).then_some(EProducer::OrcaSlicer)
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
