//! OrcaSlicer's `GCode.cpp` and `GCode.hpp`: the G-code of a finished print.
//!
//! The class is ported whole, over the shared print's objects, layers and toolpaths ([`Print`]). Its methods are in the
//! files of `g_code/`, in the order of the C++.

pub(crate) mod do_export;
mod belt;
pub(crate) mod extrude;
pub(crate) mod mass_locator;
mod nozzle_placeholders;
mod pellet_routing;
mod placeholder_parser_integration;
mod process_layer;
mod timelapse;
mod travel;
pub(crate) use travel::sanitize_instance_name;
mod wipe;
pub(crate) mod wipe_tower_integration;

pub(crate) use extrude::entity_role;
pub(crate) use process_layer::chain_print_object_instances;
pub use wipe::{OozePrevention, Wipe};
pub use wipe_tower_integration::WipeTowerIntegration;

pub use crate::gcode::g_code_processor::{reserved_tag, ETags};
use crate::gcode::g_code_processor::PositionState;

use libslic3r_snapmaker::config_access::ConfigAccess;
use crate::g_code_writer::GCodeWriter;
use crate::belt_brim::{belt_brim_prologue, BeltBrimBand};
use crate::gcode::adaptive_pa_processor::AdaptivePAProcessor;
use crate::gcode::avoid_crossing_perimeters::AvoidCrossingPerimeters;
use crate::gcode::cooling_buffer::CoolingBuffer;
use crate::gcode::exclusion_volume_travel_avoidance::ExclusionVolumeTravelAvoidance;
use crate::gcode::extrusion_processor::ExtrusionQualityEstimator;
use crate::gcode::fan_mover::FanMover;
use crate::gcode::pellet_pressure_equalizer::PelletPressureEqualizer;
use crate::gcode::pressure_equalizer::PressureEqualizer;
use libslic3r_snapmaker::gcode::retract_when_crossing_perimeters::RetractWhenCrossingPerimeters;
use crate::gcode::seam_placer::SeamPlacer;
use crate::gcode::small_area_infill_flow_compensator::SmallAreaInfillFlowCompensator;
use crate::gcode::spiral_vase::SpiralVase;
use crate::gcode::timelapse_pos_picker::TimelapsePosPicker;
use crate::print::{layer_object_config, object_config, Print, PrintInstance};
use libslic3r::config::{ConfigBase, DynamicConfig};
use libslic3r::extrusion_entity::ExtrusionRole;
use libslic3r::geometry::{Point, Vec2d};
use libslic3r::layer::Layer;
use libslic3r::print_base::{SlicingNotificationType, WarningLevel};
use libslic3r::print_config::config_def::{static_print_config_defaults, DynamicPrintConfig};
use libslic3r::libslic3r::scaling_factor;
use libslic3r::libslic3r::EPSILON;
use placeholder_parser_integration::PlaceholderParserIntegration;
use timelapse::FarthestPointTimelapseContext;
use std::collections::{BTreeMap, BTreeSet};
use std::rc::Rc;

/// libslic3r.h:65
pub const MAXIMUM_EXTRUDER_NUMBER: usize = 64;

pub use libslic3r_snapmaker::g_code::{ExportResult, Thrown};

/// ExtrusionEntity.cpp:562-588 `ExtrusionEntity::role_to_string`
pub fn role_to_string(role: ExtrusionRole) -> &'static str {
    match role {
        ExtrusionRole::None => "Undefined",
        ExtrusionRole::Perimeter => "Inner wall",
        ExtrusionRole::ExternalPerimeter => "Outer wall",
        ExtrusionRole::OverhangPerimeter => "Overhang wall",
        ExtrusionRole::InternalInfill => "Sparse infill",
        ExtrusionRole::SolidInfill => "Internal solid infill",
        ExtrusionRole::TopSolidInfill => "Top surface",
        ExtrusionRole::BottomSurface => "Bottom surface",
        ExtrusionRole::Ironing => "Ironing",
        ExtrusionRole::BridgeInfill => "Bridge",
        ExtrusionRole::InternalBridgeInfill => "Internal Bridge",
        ExtrusionRole::GapFill => "Gap infill",
        ExtrusionRole::Skirt => "Skirt",
        ExtrusionRole::Brim => "Brim",
        ExtrusionRole::SupportMaterial => "Support",
        ExtrusionRole::SupportMaterialInterface => "Support interface",
        ExtrusionRole::SupportTransition => "Support transition",
        ExtrusionRole::WipeTower => "Prime tower",
        ExtrusionRole::Custom => "Custom",
        ExtrusionRole::Mixed => "Multiple",
        _ => "",
    }
}

/// The roles in the order of ExtrusionEntity.hpp:20-43.
const ROLE_NUMBERS: [(ExtrusionRole, i32); 20] = [
    (ExtrusionRole::None, 0),
    (ExtrusionRole::Perimeter, 1),
    (ExtrusionRole::ExternalPerimeter, 2),
    (ExtrusionRole::OverhangPerimeter, 3),
    (ExtrusionRole::InternalInfill, 4),
    (ExtrusionRole::SolidInfill, 5),
    (ExtrusionRole::TopSolidInfill, 6),
    (ExtrusionRole::BottomSurface, 7),
    (ExtrusionRole::Ironing, 8),
    (ExtrusionRole::BridgeInfill, 9),
    (ExtrusionRole::InternalBridgeInfill, 10),
    (ExtrusionRole::GapFill, 11),
    (ExtrusionRole::Skirt, 12),
    (ExtrusionRole::Brim, 13),
    (ExtrusionRole::SupportMaterial, 14),
    (ExtrusionRole::SupportMaterialInterface, 15),
    (ExtrusionRole::SupportTransition, 16),
    (ExtrusionRole::WipeTower, 17),
    (ExtrusionRole::Custom, 18),
    (ExtrusionRole::Mixed, 19),
];

/// `int(role)`
pub(crate) fn role_number(role: ExtrusionRole) -> i32 {
    ROLE_NUMBERS.iter().find(|(r, _)| *r == role).map_or(0, |(_, number)| *number)
}

/// GCode.hpp:188-200 `struct LayerResult`
#[derive(Default, Clone)]
pub struct LayerResult {
    pub gcode: String,
    pub layer_id: usize,
    /// Is spiral vase post processing enabled for this layer?
    pub spiral_vase_enable: bool,
    /// Should the cooling buffer content be flushed at the end of this layer?
    pub cooling_buffer_flush: bool,
    /// Is indicating if this LayerResult should be processed, or it is just inserted artificial LayerResult.
    /// It is used for the pressure equalizer because it needs to buffer one layer back.
    pub nop_layer_result: bool,
}

impl LayerResult {
    pub fn make_nop_layer_result() -> Self {
        LayerResult { layer_id: i64::MAX as usize, nop_layer_result: true, ..Default::default() }
    }
}

/// GCode.hpp:277-316 `struct LayerToPrint`: object and support extrusions of the same PrintObject at the same print_z.
#[derive(Clone, Copy, Default)]
pub struct LayerToPrint<'a> {
    pub object_layer: Option<&'a Layer>,
    pub support_layer: Option<&'a Layer>,
    /// Belt printers only: an apron band that prints below the object's first layer, or beside its layers and supports.
    pub belt_brim_band: Option<&'a BeltBrimBand>,
    /// The place of `original_object` in `Print::objects()`.
    pub object_idx: usize,
}

impl<'a> LayerToPrint<'a> {
    pub fn layer(&self) -> Option<&'a Layer> {
        self.object_layer.or(self.support_layer)
    }

    pub fn print_z(&self) -> f64 {
        let mut sum_z = 0.0;
        let mut count = 0_usize;
        for layer in [self.object_layer, self.support_layer].into_iter().flatten() {
            sum_z += layer.print_z;
            count += 1;
        }
        if let (0, Some(band)) = (count, self.belt_brim_band) {
            return band.print_z;
        }
        sum_z / count as f64
    }

    pub fn has_extrusions(&self) -> bool {
        self.object_layer.is_some_and(|layer| layer.has_extrusions()) || self.support_layer.is_some_and(support_layer_has_extrusions)
            || self.belt_brim_band.is_some_and(|band| !band.fills.entities.is_empty())
    }
}

/// Layer.hpp `virtual bool SupportLayer::has_extrusions() const`
pub fn support_layer_has_extrusions(layer: &Layer) -> bool {
    layer.support_fills.as_ref().is_some_and(|fills| !fills.entities.is_empty())
}

/// GCode.hpp:319-345 `class GCodeOutputStream`. The text is kept until the G-code processor has read it.
#[derive(Default)]
pub struct GCodeOutputStream {
    pub text: String,
}

impl GCodeOutputStream {
    pub fn write(&mut self, what: &str) {
        self.text.push_str(what);
    }

    /// GCode.cpp `GCodeOutputStream::writeln`: adds a newline, if the string does not end with a newline already.
    pub fn writeln(&mut self, what: &str) {
        if !what.is_empty() {
            self.write(what);
            if !what.ends_with('\n') {
                self.write("\n");
            }
        }
    }
}

/// Print.hpp `struct PrintStatistics`, what the export fills in.
#[derive(Default, Clone, Debug)]
pub struct PrintStatistics {
    pub total_toolchanges: i32,
    pub total_used_filament: f64,
    pub total_extruded_volume: f64,
    pub total_cost: f64,
    pub total_weight: f64,
    pub total_wipe_tower_cost: f64,
    pub total_wipe_tower_filament: f64,
    pub initial_tool: u32,
    pub initial_no_support_tool: u32,
}

/// GCode.hpp `class GCode`
pub struct GCode<'a> {
    /// `m_curr_print`
    pub(crate) print: &'a Print<'a>,
    /// indicates the objs with brim, by the place in `Print::objects()`
    m_objs_with_brim: BTreeSet<usize>,
    /// Cache for custom seam enforcers/blockers for each layer.
    m_seam_placer: SeamPlacer,
    m_extrusion_quality_estimator: ExtrusionQualityEstimator,
    /// Origin of print coordinates expressed in unscaled G-code coordinates.
    /// This affects the input arguments supplied to the extrude*() and travel_to() methods.
    m_origin: Vec2d,
    /// `FullPrintConfig m_config`
    pub(crate) m_config: DynamicPrintConfig,
    /// scaled G-code resolution
    m_scaled_resolution: f64,
    pub(crate) m_writer: GCodeWriter,
    m_placeholder_parser_integration: PlaceholderParserIntegration<'a>,
    m_ooze_prevention: OozePrevention,
    pub(crate) m_wipe: Wipe,
    pub(crate) m_avoid_crossing_perimeters: AvoidCrossingPerimeters,
    m_retract_when_crossing_perimeters: RetractWhenCrossingPerimeters<'a>,
    m_enable_loop_clipping: bool,
    /// resonance avoidance
    m_resonance_avoidance: bool,
    /// If enabled, the G-code generator will put following comments at the ends
    /// of the G-code lines: _EXTRUDE_SET_SPEED, _WIPE, _OVERHANG_FAN_START, _OVERHANG_FAN_END
    /// Those comments are received and consumed (removed from the G-code) by the CoolingBuffer.
    m_enable_cooling_markers: bool,
    m_enable_exclude_object: bool,
    m_label_objects_ids: Vec<usize>,
    /// ORCA: Add support for role based fan speed control: the markers that are on, with the layer they were last written at
    /// (`m_role_based_fan_marker_layer`)
    m_is_role_based_fan_on: BTreeMap<&'static str, i32>,
    /// Markers for the Pressure Equalizer to recognize the extrusion type.
    /// The Pressure Equalizer removes the markers from the final G-code.
    m_enable_extrusion_role_markers: bool,
    /// Keeps track of the last extrusion role passed to the processor
    m_last_processor_extrusion_role: ExtrusionRole,
    /// How many times will change_layer() be called?
    /// change_layer() will update the progress bar.
    pub(crate) m_layer_count: u32,
    /// Progress bar indicator. Increments from -1 up to layer_count.
    pub(crate) m_layer_index: i32,
    /// Current layer processed. In sequential printing mode, only a single copy will be printed.
    /// In non-sequential mode, all its copies will be printed.
    pub(crate) m_layer: Option<&'a Layer>,
    /// The object of `m_layer`, by its place in `Print::objects()`.
    pub(crate) m_layer_object_idx: usize,
    /// m_layer is an object layer and it is being printed over raft surface.
    m_object_layer_over_raft: bool,
    /// Support for the extrusion role markers. Which marker is active?
    m_last_extrusion_role: ExtrusionRole,
    /// To ignore gapfill role for retract_lift_enforce
    m_last_notgapfill_extrusion_role: ExtrusionRole,
    /// Support for G-Code Processor
    m_last_height: f32,
    m_last_layer_z: f32,
    m_max_layer_z: f32,
    m_last_width: f32,
    // SM_Orca
    m_next_wipe_x: f32,
    m_next_wipe_y: f32,
    m_last_pos: Point,
    m_last_pos_defined: bool,
    m_exclusion_volume_travel_avoidance: ExclusionVolumeTravelAvoidance,
    /// Where the start G-code left the head, until the first position in the model is known.
    m_pending_start_gcode_position: Option<PositionState>,
    m_cooling_buffer: Option<CoolingBuffer>,
    m_spiral_vase: Option<SpiralVase>,
    m_pressure_equalizer: Option<PressureEqualizer>,
    /// Pellet printers use this one in place of the one above.
    m_pellet_pressure_equalizer: Option<PelletPressureEqualizer>,
    m_pellet_polyline_id: u32,
    m_pa_processor: Option<AdaptivePAProcessor>,
    m_wipe_tower: Option<WipeTowerIntegration<'a>>,
    m_small_area_infill_flow_compensator: Option<SmallAreaInfillFlowCompensator>,
    /// Heights (print_z) at which the skirt of each group has already been extruded.
    m_skirt_group_done: Vec<Vec<f64>>,
    /// The tour through the islands of each filament (GCode.hpp:738).
    m_ordering_cache: BTreeMap<u32, process_layer::IslandOrderCacheEntry>,
    /// The mass the layers have so far, for the acceleration of a bed that moves.
    m_last_layer_accumulated_mass: f64,
    /// Has the brim been extruded already? Brim is being extruded only for the first object of a multi-object print.
    m_brim_done: bool,
    /// Flag indicating whether the nozzle temperature changes from 1st to 2nd layer were performed.
    m_second_layer_things_done: bool,
    /// Index of a last object copy extruded.
    m_last_obj_copy: (Option<usize>, Point),
    m_timelapse_warning_code: i32,
    /// The filaments of every layer in the order they print.
    m_sorted_layer_filaments: Vec<Vec<u32>>,
    m_support_traditional_timelapse: bool,
    pub(crate) m_timelapse_pos_picker: Option<TimelapsePosPicker<'a>>,
    /// Whether the template of the photo names a result of the picker, which is costly (GCode.cpp:3431-3437).
    m_timelapse_uses_pos: bool,
    m_timelapse_uses_clear_to_x0: bool,
    m_farthest_point_timelapse: FarthestPointTimelapseContext,
    /// The Z of the apron band of a belt's brim that is written, which has no layer (GCode.hpp:956).
    m_belt_brim_z: Option<f64>,
    /// The object whose belt judges the brim that is written, before m_layer is switched to it (GCode.hpp:962).
    m_belt_floor_object: Option<usize>,
    /// The last extrusion segment was inside the belt's first-layer fan band (GCode.hpp:970).
    m_belt_in_band: bool,
    /// What the writer asks to find out whether a travel is on the first layer; set for a belt printer only.
    m_belt_point_test: Option<Rc<belt::BeltPointTest>>,
    /// The objects printed one after another so far, by their places in `Print::objects()`.
    m_printed_objects: Vec<usize>,
    /// some post-processing on the file, with their data class
    m_fan_mover: Option<FanMover>,
    // BBS
    m_toolchange_count: u32,
    m_nominal_z: f64,
    m_need_change_layer_lift_z: bool,
    /// The sub-layer of a mixed colour that is printed: its share of the layer's height, 0 outside of one, and its height.
    m_sub_layer_flow_ratio: f64,
    m_sub_layer_height: f64,
    m_start_gcode_filament: i32,
    /// `travel_point_1..3` of `_do_export`, where the printer travels during a tool change.
    m_travel_points: [Vec2d; 3],
    m_initial_layer_extruders: BTreeSet<u32>,
    // Orca: Adaptive PA variables
    /// Used for adaptive PA when extruding paths with multiple, varying flow segments.
    /// This contains the sum of the mm3_per_mm values weighted by the length of each path segment.
    m_multi_flow_segment_path_average_mm3_per_mm: f64,
    /// Constrains the PA change request to the first extrusion segment.
    m_multi_flow_segment_path_pa_set: bool,
    /// The mode of independent carriages the plate prints in (GCode.hpp:895).
    m_imex_parallel_mode: String,
    /// The filament, counted from 1, the plate gives each physical head (GCode.hpp:899).
    m_imex_head_filament_map: BTreeMap<i32, i32>,
    /// The objects the filament that goes out has printed, for `M624` (GCode.hpp:945).
    m_filament_instances_code: String,
    /// The layer the configuration columns are resolved at (GCode.hpp:949).
    pub(crate) m_cur_layer_idx: usize,
    /// What a calibration puts over the configuration (GCode.hpp:746).
    m_calib_config: DynamicConfig,
    /// Adaptive PA last set flow to enable issuing of PA change commands when adaptive PA for overhangs is enabled
    m_last_mm3_mm: f64,
    pub(crate) m_print_statistics: PrintStatistics,
}

impl<'a> GCode<'a> {
    /// GCode.hpp:203-232
    pub fn new(print: &'a Print<'a>) -> ExportResult<Self> {
        Ok(GCode {
            print,
            m_objs_with_brim: BTreeSet::new(),
            m_seam_placer: SeamPlacer::default(),
            m_extrusion_quality_estimator: ExtrusionQualityEstimator::default(),
            m_origin: Vec2d::new(0.0, 0.0),
            m_config: static_print_config_defaults("FullPrintConfig").clone(),
            m_scaled_resolution: 0.0,
            m_writer: GCodeWriter::new(),
            m_placeholder_parser_integration: PlaceholderParserIntegration::new(print)?,
            m_ooze_prevention: OozePrevention::default(),
            m_wipe: Wipe::default(),
            m_avoid_crossing_perimeters: AvoidCrossingPerimeters::default(),
            m_retract_when_crossing_perimeters: RetractWhenCrossingPerimeters::default(),
            m_enable_loop_clipping: true,
            m_resonance_avoidance: true,
            m_enable_cooling_markers: false,
            m_enable_exclude_object: false,
            m_label_objects_ids: Vec::new(),
            m_is_role_based_fan_on: BTreeMap::new(),
            m_enable_extrusion_role_markers: false,
            m_last_processor_extrusion_role: ExtrusionRole::None,
            m_layer_count: 0,
            m_layer_index: -1,
            m_layer: None,
            m_layer_object_idx: 0,
            m_object_layer_over_raft: false,
            m_last_extrusion_role: ExtrusionRole::None,
            m_last_notgapfill_extrusion_role: ExtrusionRole::None,
            m_last_height: 0.0,
            m_last_layer_z: 0.0,
            m_max_layer_z: 0.0,
            m_last_width: 0.0,
            m_next_wipe_x: 0.0,
            m_next_wipe_y: 0.0,
            m_last_pos: Point::new(0, 0),
            m_last_pos_defined: false,
            m_exclusion_volume_travel_avoidance: ExclusionVolumeTravelAvoidance::new(print.config(), print.get_plate_origin()),
            m_pending_start_gcode_position: None,
            m_cooling_buffer: None,
            m_spiral_vase: None,
            m_pressure_equalizer: None,
            m_pellet_pressure_equalizer: None,
            m_pellet_polyline_id: 0,
            m_pa_processor: None,
            m_wipe_tower: None,
            m_small_area_infill_flow_compensator: None,
            m_skirt_group_done: Vec::new(),
            m_ordering_cache: BTreeMap::new(),
            m_last_layer_accumulated_mass: 0.0,
            m_brim_done: false,
            m_second_layer_things_done: false,
            m_last_obj_copy: (None, Point::new(i64::MAX, i64::MAX)),
            m_timelapse_warning_code: 0,
            m_sorted_layer_filaments: Vec::new(),
            m_support_traditional_timelapse: true,
            m_timelapse_pos_picker: None,
            m_timelapse_uses_pos: false,
            m_timelapse_uses_clear_to_x0: false,
            m_farthest_point_timelapse: FarthestPointTimelapseContext::default(),
            m_belt_brim_z: None,
            m_belt_floor_object: None,
            m_belt_in_band: false,
            m_belt_point_test: None,
            m_printed_objects: Vec::new(),
            m_fan_mover: None,
            m_toolchange_count: 0,
            m_nominal_z: 0.0,
            m_need_change_layer_lift_z: false,
            m_sub_layer_flow_ratio: 0.0,
            m_sub_layer_height: 0.0,
            m_start_gcode_filament: -1,
            m_travel_points: [Vec2d::new(0.0, 0.0); 3],
            m_initial_layer_extruders: BTreeSet::new(),
            m_multi_flow_segment_path_average_mm3_per_mm: 0.0,
            m_multi_flow_segment_path_pa_set: false,
            m_imex_parallel_mode: String::new(),
            m_imex_head_filament_map: BTreeMap::new(),
            m_filament_instances_code: String::new(),
            m_cur_layer_idx: 0,
            m_calib_config: DynamicConfig::default(),
            m_last_mm3_mm: 0.0,
            m_print_statistics: PrintStatistics::default(),
        })
    }

    pub fn config(&self) -> &DynamicPrintConfig {
        &self.m_config
    }

    pub fn layer(&self) -> Option<&'a Layer> {
        self.m_layer
    }

    pub fn writer(&self) -> &GCodeWriter {
        &self.m_writer
    }

    pub fn enable_cooling_markers(&self) -> bool {
        self.m_enable_cooling_markers
    }

    pub fn last_pos(&self) -> Point {
        self.m_last_pos
    }

    pub fn set_last_pos(&mut self, pos: Point) {
        self.m_last_pos = pos;
        self.m_last_pos_defined = true;
        self.m_pending_start_gcode_position = None;
    }

    pub fn last_pos_defined(&self) -> bool {
        self.m_last_pos_defined
    }

    pub fn origin(&self) -> Vec2d {
        self.m_origin
    }

    /// GCode.cpp:2146-2151
    pub fn is_bbl_printer(&self) -> bool {
        self.print.is_bbl_printer()
    }

    pub fn tag(&self, tag: ETags) -> &'static str {
        reserved_tag(tag, self.is_bbl_printer())
    }

    /// GCode.cpp:5081-5086 `size_t GCode::cur_extruder_index() const`
    pub fn cur_extruder_index(&self) -> usize {
        self.get_extruder_id(self.filament_id())
    }

    /// GCode.cpp:5088-5094
    pub fn get_extruder_id(&self, filament_id: u32) -> usize {
        self.print.get_extruder_id(filament_id)
    }

    /// GCode.cpp:5096-5104: the column of a filament's options at the current layer.
    pub fn get_filament_config_index(&self, filament_id: i32) -> usize {
        self.print.get_filament_config_indx(filament_id, self.m_cur_layer_idx as i32) as usize
    }

    /// GCode.cpp:5112-5119: the column of the machine's and the process's options at the current layer.
    pub fn get_nozzle_config_index(&self, filament_id: i32) -> usize {
        self.print.get_nozzle_config_index(filament_id, self.m_cur_layer_idx as i32) as usize
    }

    /// `m_writer.filament()->id()`
    pub(crate) fn filament_id(&self) -> u32 {
        self.m_writer.filament().expect("a filament is active").id()
    }

    fn filament_column(&self) -> usize {
        self.get_filament_config_index(self.filament_id() as i32)
    }

    pub(crate) fn nozzle_column(&self) -> usize {
        self.get_nozzle_config_index(self.filament_id() as i32)
    }

    /// GCode.cpp:2202 `FILAMENT_CONFIG(OPT)` of a `ConfigOptionFloats` or `ConfigOptionPercents`.
    pub(crate) fn filament_float(&self, key: &str) -> f64 {
        self.m_config.float_at(key, self.filament_column())
    }

    /// `FILAMENT_CONFIG(OPT)` of a `ConfigOptionInts` or `ConfigOptionEnumsGeneric`.
    pub(crate) fn filament_int(&self, key: &str) -> i32 {
        self.m_config.int_at(key, self.filament_column())
    }

    /// `FILAMENT_CONFIG(OPT)` of a `ConfigOptionBools`.
    pub(crate) fn filament_bool(&self, key: &str) -> bool {
        self.m_config.bool_at(key, self.filament_column())
    }

    /// GCode.cpp:2203 `NOZZLE_CONFIG(OPT)` of a `ConfigOptionFloats`.
    pub(crate) fn nozzle_float(&self, key: &str) -> f64 {
        self.m_config.float_at(key, self.nozzle_column())
    }

    /// `NOZZLE_CONFIG(OPT)` of a `ConfigOptionInts`.
    pub(crate) fn nozzle_int(&self, key: &str) -> i32 {
        self.m_config.int_at(key, self.nozzle_column())
    }

    /// `NOZZLE_CONFIG(OPT)` of a `ConfigOptionBools`.
    pub(crate) fn nozzle_bool(&self, key: &str) -> bool {
        self.m_config.bool_at(key, self.nozzle_column())
    }

    /// `m_config.get_abs_value_at(key, get_nozzle_config_index(m_writer.filament()->id()))`
    pub(crate) fn nozzle_abs_value(&self, key: &str) -> f64 {
        self.m_config.get_abs_value_at(key, self.nozzle_column()).unwrap_or_else(|e| panic!("{key}: {e}"))
    }

    /// GCode.hpp:674. On the first printing layer. This flag triggers first layer speeds.
    pub fn on_first_layer(&self) -> bool {
        self.m_layer.is_some_and(|layer| layer.id() == 0 && layer.bottom_z().abs() < EPSILON)
    }

    pub fn layer_id(&self) -> i32 {
        self.m_layer.map_or(-1, |layer| layer.id() as i32)
    }

    /// To control print speed of 1st object layer over raft interface.
    pub fn object_layer_over_raft(&self) -> bool {
        self.m_object_layer_over_raft
    }

    /// GCode.hpp:254
    pub fn unretract(&mut self, extra_retract: f32) -> String {
        let mut gcode = self.m_writer.unlift();
        gcode += &self.m_writer.unretract(extra_retract);
        gcode
    }

    /// GCode.cpp:2332-2520, for the object at `object_idx`.
    pub fn collect_layers_to_print(print: &Print<'a>, object_idx: usize) -> ExportResult<Vec<LayerToPrint<'a>>> {
        let object = &print.objects()[object_idx];
        let config = object_config(object);
        let mut layers_to_print: Vec<LayerToPrint<'a>> = Vec::with_capacity(object.layers.len() + object.support_layers.len());
        let mut warning_ranges: Vec<(f64, f64)> = Vec::new();

        // Pair the object layers with the support layers by z.
        //
        // Belt printers add a third stream: brim apron bands, which sit on the belt AHEAD of the part and so print below the
        // object's first layer. They are merged here, because a band's print_z can coincide with a support layer of this object.
        let belt = print.config().boolean("belt_printer");
        let brim_bands = belt_brim_prologue(object); // ordered by ascending print_z
        let mut idx_brim_band = 0;
        let mut idx_object_layer = 0;
        let mut idx_support_layer = 0;
        let mut last_extrusion_layer: Option<LayerToPrint<'a>> = None;
        while idx_object_layer < object.layers.len() || idx_support_layer < object.support_layers.len() || idx_brim_band < brim_bands.len() {
            let mut layer_to_print = LayerToPrint { object_idx, ..Default::default() };
            let mut print_z_min = f64::MAX;
            if idx_object_layer < object.layers.len() {
                let layer = &object.layers[idx_object_layer];
                idx_object_layer += 1;
                layer_to_print.object_layer = Some(layer);
                print_z_min = print_z_min.min(layer.print_z);
            }
            if idx_support_layer < object.support_layers.len() {
                let layer = &object.support_layers[idx_support_layer];
                idx_support_layer += 1;
                layer_to_print.support_layer = Some(layer);
                print_z_min = print_z_min.min(layer.print_z);
            }
            if let Some(band) = brim_bands.get(idx_brim_band) {
                idx_brim_band += 1;
                layer_to_print.belt_brim_band = Some(band);
                print_z_min = print_z_min.min(band.print_z);
            }
            if layer_to_print.object_layer.is_some_and(|layer| layer.print_z > print_z_min + EPSILON) {
                layer_to_print.object_layer = None;
                idx_object_layer -= 1;
            }
            if layer_to_print.support_layer.is_some_and(|layer| layer.print_z > print_z_min + EPSILON) {
                layer_to_print.support_layer = None;
                idx_support_layer -= 1;
            }
            if layer_to_print.belt_brim_band.is_some_and(|band| band.print_z > print_z_min + EPSILON) {
                layer_to_print.belt_brim_band = None;
                idx_brim_band -= 1;
            }
            layers_to_print.push(layer_to_print);

            let has_extrusions = layer_to_print.has_extrusions();

            // Check that there are extrusions on the very first layer. The case with empty
            // first layer may result in skirt/brim in the air and maybe other issues.
            // Not for belt printers: the first layer plane meets only a thin sliver of the tilted model.
            if layers_to_print.len() == 1 && !has_extrusions && !belt {
                return Err(Thrown::slicing_error("One object has an empty first layer and can't be printed. Please Cut the bottom or enable supports."));
            }

            // In case there are extrusions on this layer, check there is a layer to lay it on.
            // Allow empty support layers, as the support generator may produce no extrusions for non-empty support regions.
            if layer_to_print.object_layer.is_some_and(|layer| layer.has_extrusions()) || layer_to_print.support_layer.is_some() {
                let layer_height = config.float("layer_height");
                let mut top_cd = config.float("support_top_z_distance");
                let mut bottom_cd = if config.float("support_bottom_z_distance") == 0.0 { top_cd } else { config.float("support_bottom_z_distance") };
                // the actual support gap may be larger than the configured one due to rounding to layer height for
                // organic support, regardless of independent support layer height
                top_cd = (top_cd / layer_height).ceil() * layer_height;
                bottom_cd = (bottom_cd / layer_height).ceil() * layer_height;
                let mut extra_gap = if layer_to_print.support_layer.is_some() { bottom_cd } else { top_cd };

                // raft contact distance should not trigger any warning
                if last_extrusion_layer.is_some_and(|last| last.support_layer.is_some()) {
                    extra_gap = extra_gap.max(config.float("raft_contact_distance"));
                }
                let last_print_z = last_extrusion_layer.map_or(0.0, |last| last.print_z());
                let maximal_print_z = last_print_z + layer_to_print.layer().map_or(0.0, |layer| layer.height) + extra_gap.max(0.0);
                // Negative support_contact_z is not taken into account, it can result in false positives in cases
                // A leading empty range on a belt is only the lead-in: the part rests on the conveyor as it advances.
                let belt_leading_gap = belt && last_extrusion_layer.is_none();
                if has_extrusions && layer_to_print.print_z() > maximal_print_z + 2.0 * EPSILON && !belt_leading_gap {
                    warning_ranges.push((last_print_z, layer_to_print.print_z()));
                }
            }
            // Remember last layer with extrusions.
            if has_extrusions {
                last_extrusion_layer = Some(layer_to_print);
            }
        }

        // On a belt the first extrusions legitimately start far above Z=0.
        if belt && warning_ranges.first().is_some_and(|range| range.0 == 0.0) {
            warning_ranges.remove(0);
        }

        if !warning_ranges.is_empty() {
            let mut warning = String::new();
            for (from, to) in warning_ranges.iter().take(5) {
                warning += &format!(
                    "The object has empty layers between {} and {} and can\u{2019}t be printed.\n",
                    libslic3r::g_code_writer::format_g(*from, 6),
                    libslic3r::g_code_writer::format_g(*to, 6)
                );
            }
            let model_object = print.instances().iter().find(|instance| instance.object_idx == object_idx).map(|instance| instance.model_object);
            warning += &format!("Object: {}\n", model_object.map_or("", |object| object.name.as_str()));
            warning += "Parts of the object at these heights may be too thin or the object may have a faulty mesh.";
            print.active_step_add_warning(WarningLevel::Critical, warning, SlicingNotificationType::SlicingEmptyGcodeLayers);
        }

        // Belt printers: drop the layers that print nothing at all, the empty lead-in of an object. With several objects along
        // the belt they fall between other objects' printing layers.
        if belt {
            layers_to_print.retain(|ltp| {
                ltp.object_layer.is_some_and(|layer| belt::belt_object_layer_prints_something(object, layer))
                    || ltp.support_layer.is_some_and(support_layer_has_extrusions)
                    || ltp.belt_brim_band.is_some_and(|band| !band.fills.entities.is_empty())
            });
        }

        Ok(layers_to_print)
    }

    /// GCode.cpp:2522-2585. Prepare for non-sequential printing of multiple objects: Support resp. object layers with
    /// nearly identical print_z will be printed for all objects at once.
    /// Return a list of <print_z, per object LayerToPrint> items.
    pub fn collect_all_layers_to_print(print: &Print<'a>) -> ExportResult<Vec<(f64, Vec<LayerToPrint<'a>>)>> {
        #[derive(Clone, Copy)]
        struct OrderingItem {
            print_z: f64,
            object_idx: usize,
            layer_idx: usize,
        }

        let num_objects = print.objects().len();
        let mut per_object: Vec<Vec<LayerToPrint<'a>>> = Vec::with_capacity(num_objects);
        let mut ordering: Vec<OrderingItem> = Vec::new();
        let mut errors: Vec<String> = Vec::new();
        for object_idx in 0..num_objects {
            let layers = match Self::collect_layers_to_print(print, object_idx) {
                Ok(layers) => layers,
                Err(e) => {
                    // cli_plate_print.cpp:1196-1209 `slicing_errors_text`
                    let name = print.instances().iter().find(|instance| instance.object_idx == object_idx).map_or("", |instance| instance.model_object.name.as_str());
                    errors.push(if name.is_empty() { e.message } else { format!("{name}: {}", e.message) });
                    Vec::new()
                }
            };
            ordering.extend(layers.iter().enumerate().map(|(layer_idx, ltp)| OrderingItem { print_z: ltp.print_z(), object_idx, layer_idx }));
            per_object.push(layers);
        }
        if !errors.is_empty() {
            return Err(Thrown { kind: "SlicingErrors", message: errors.join("\n") });
        }

        ordering.sort_by(|a, b| a.print_z.total_cmp(&b.print_z));

        let mut layers_to_print = Vec::new();

        // Merge numerically very close Z values.
        let mut i = 0;
        while i < ordering.len() {
            // Find the last layer with roughly the same print_z.
            let mut j = i + 1;
            let zmax = ordering[i].print_z + EPSILON;
            while j < ordering.len() && ordering[j].print_z <= zmax {
                j += 1;
            }
            // Merge into layers_to_print.
            // Assign an average print_z to the set of layers with nearly equal print_z.
            let print_z = 0.5 * (ordering[i].print_z + ordering[j - 1].print_z);
            let mut merged = vec![LayerToPrint::default(); num_objects];
            for oi in &ordering[i..j] {
                merged[oi.object_idx] = per_object[oi.object_idx][oi.layer_idx];
            }
            i = j;
            layers_to_print.push((print_z, merged));
        }

        Ok(layers_to_print)
    }

    /// The configuration of the object `m_layer` belongs to.
    pub(crate) fn m_layer_object_config(&self) -> Option<&'a DynamicPrintConfig> {
        self.m_layer.map(layer_object_config)
    }

    /// GCode.cpp `void GCode::set_origin(const Vec2d &pointf)`
    pub fn set_origin(&mut self, pointf: Vec2d) {
        // if origin increases (goes towards right), last_pos decreases because it goes towards left
        let translate = Point::new(
            ((self.m_origin.x - pointf.x) / scaling_factor()).round() as i64,
            ((self.m_origin.y - pointf.y) / scaling_factor()).round() as i64,
        );
        self.m_last_pos = self.m_last_pos + translate;
        self.m_wipe.path.translate(translate);
        self.m_origin = pointf;
        self.sync_belt_point_test();
    }

    /// GCode.cpp `Vec2d GCode::point_to_gcode(const Point &point) const`: convert a model-space scaled point into
    /// G-code coordinates
    pub fn point_to_gcode(&self, point: Point) -> Vec2d {
        let extruder_offset = self.extruder_offset();
        Vec2d::new(
            point.x as f64 * scaling_factor() + self.m_origin.x - extruder_offset.x,
            point.y as f64 * scaling_factor() + self.m_origin.y - extruder_offset.y,
        )
    }

    /// GCode.cpp:2201 `EXTRUDER_CONFIG(extruder_offset)`
    fn extruder_offset(&self) -> Vec2d {
        match self.m_writer.filament() {
            Some(filament) => self.m_config.point_at("extruder_offset", filament.extruder_id()),
            None => Vec2d::new(0.0, 0.0),
        }
    }
}

/// `unscale(instance.shift)`
pub(crate) fn unscale_point(point: Point) -> Vec2d {
    Vec2d::new(point.x as f64 * scaling_factor(), point.y as f64 * scaling_factor())
}

/// GCode.cpp:3331-3365. Produce a vector of PrintObjects in the order of their respective ModelObjects in print.model().
pub fn sort_object_instances_by_model_order<'a>(print: &Print<'a>) -> Vec<PrintInstance<'a>> {
    let mut instances = print.instances().to_vec();
    ::libslic3r::libslic3r::std_sort_ties(&mut instances, |l, r| l.model_instance.arrange_order < r.model_instance.arrange_order);
    instances
}

