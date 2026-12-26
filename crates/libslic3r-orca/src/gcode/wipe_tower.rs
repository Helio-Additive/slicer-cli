//! OrcaSlicer's `GCode/WipeTower.cpp` and `WipeTower.hpp`: the prime tower of Bambu Lab's printers (type 1), and the result
//! type and the rules it has in common with the other prime tower, `WipeTower2`.
//!
//! Left out, since the pinned source compiles them out, never calls them or lets them return nothing: `nozzle_change`,
//! `toolchange_Unload`, `toolchange_Load`, `toolchange_Wipe` and the part of `tool_change` for a real tool, `plan_tower`,
//! `make_wipe_tower_square`, `save_on_last_wipe`, `finish_layer`, `generate`, `generate_support_wall`, `prime`,
//! `first_toolchange_to_nonsoluble_nonsupport`, and the meshes of the 3D view.

mod layers;
mod plan;
mod tool_change;
mod writer;

use crate::gcode::wipe_tower2::{volume_to_length, SQUISH};
use crate::print::TL_SMOOTH;
use crate::print_config::enums::{ArcFittingMode, GCodeFlavor, WipeTowerWallType};
use crate::print_config::get_extruder_index;
use libslic3r::bounding_box::BoundingBoxf;
use libslic3r::config::ConfigEnum;
use libslic3r::geometry::{BoundingBox, Polygon, Polyline, Vec2d};
use libslic3r::libslic3r::EPSILON;
use libslic3r::locales_utils::float_to_string_decimal_point;
use libslic3r::multi_nozzle_utils::LayeredNozzleGroupResult;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::extruder::{cpp_max, cpp_min};
use libslic3r_snapmaker::libslic3r::unscale_;
use plan::{WipeTowerBlock, WipeTowerInfo};
use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::sync::Arc;
use writer::{FilamentLimits, WipeTowerWriter, WriterAccelerations};

pub use libslic3r_snapmaker::gcode::wipe_tower::{BoxCoordinates, Extrusion, Vec2f};

/// WipeTower.hpp:98-109 `struct NozzleChangeResult`
#[derive(Debug, Clone, Default)]
pub struct NozzleChangeResult {
    pub gcode: String,
    pub start_pos: Vec2f, // rotated
    pub end_pos: Vec2f,
    pub origin_start_pos: Vec2f, // not rotated
    pub wipe_path: Vec<Vec2f>,
    /// Whether the extruder changes, or only its nozzle. FIDELITY-NOTE: it starts as true in the C++, where nothing reads it
    /// while there is no G-code.
    pub is_extruder_change: bool,
}

/// WipeTower.hpp:111-185 `struct ToolChangeResult`
///
/// FIDELITY-NOTE: the C++ leaves `print_z`, `layer_height`, `elapsed_time`, `priming`, `initial_tool`, `new_tool` and
/// the positions of a default-constructed result without a value. Here they start at zero.
#[derive(Debug, Clone, Default)]
pub struct ToolChangeResult {
    /// Print height of this tool change.
    pub print_z: f32,
    pub layer_height: f32,
    /// G-code section to be directly included into the output G-code.
    pub gcode: String,
    /// For path preview.
    pub extrusions: Vec<Extrusion>,
    /// Initial position, at which the prime tower starts its action. The extruder is loaded and there is no Z-hop applied.
    pub start_pos: Vec2f,
    /// Last point, at which the normal G-code generator shall continue.
    pub end_pos: Vec2f,
    /// Time elapsed over this tool change.
    pub elapsed_time: f32,
    /// Is this a priming extrusion? If so, the tower's rotation and translation are not applied later.
    pub priming: bool,
    pub is_tool_change: bool,
    pub tool_change_start_pos: Vec2f,
    /// The polyline with which the normal G-code generator wipes.
    pub wipe_path: Vec<Vec2f>,
    pub purge_volume: f32,
    pub initial_tool: i32,
    pub new_tool: i32,
    pub is_finish_first: bool,
    pub is_contact: bool,
    pub nozzle_change_result: NozzleChangeResult,
    /// Folded into a later, thicker layer, so the emitter drops it. Set by the tower, so the two cannot disagree about
    /// which layers print.
    pub combined_away: bool,
    /// Set by `WipeTower2` to force a travel to the tower even when the previous position is unknown.
    pub force_travel: bool,
}

impl ToolChangeResult {
    /// WipeTower.hpp:167-178: the total length of the extrusions.
    pub fn total_extrusion_length_in_plane(&self) -> f32 {
        let mut e_length = 0.;
        for pair in self.extrusions.windows(2) {
            if pair[1].width > 0. {
                e_length += (pair[1].pos - pair[0].pos).norm();
            }
        }
        e_length
    }
}

/// WipeTower.cpp:53-57
pub fn wipe_tower_sparse_layers_skipped(config: &DynamicPrintConfig) -> bool {
    config.boolean("wipe_tower_no_sparse_layers")
        && config.int("timelapse_type") != TL_SMOOTH
        && !config.boolean("enable_wrapping_detection")
}

/// WipeTower.cpp:59-62: a planned layer prints no tower at all when its only toolchange keeps the same filament.
pub fn wipe_tower_layer_is_sparse(layer_tool_changes: &[ToolChangeResult]) -> bool {
    matches!(layer_tool_changes, [only] if only.initial_tool == only.new_tool)
}

/// WipeTower.cpp:64-75: the print z the compacted tower reaches on every planned layer.
pub fn compute_compacted_wipe_tower_z(tool_changes: &[Vec<ToolChangeResult>], base_z: f32) -> Vec<f32> {
    let mut last = base_z;
    tool_changes
        .iter()
        .map(|layer| {
            if !layer.is_empty() && !wipe_tower_layer_is_sparse(layer) {
                last += layer[0].layer_height;
            }
            last
        })
        .collect()
}

/// WipeTower.cpp:77-81
pub fn wipe_tower_sparse_layers_combined(config: &DynamicPrintConfig) -> bool {
    config.boolean("wipe_tower_sparse_layers_combination")
        && !wipe_tower_sparse_layers_skipped(config)
        && config.int("timelapse_type") != TL_SMOOTH
        && !config.boolean("enable_wrapping_detection")
}

/// WipeTower.cpp:83-86
pub fn wipe_tower_layer_is_combined_away(layer_tool_changes: &[ToolChangeResult]) -> bool {
    layer_tool_changes.first().is_some_and(|tcr| tcr.combined_away)
}

/// WipeTower.cpp:88-117: folds runs of sparse layers into one. The height is raised in place on the layer that prints a
/// run, always its last, and the returned mask marks the layers that now print nothing. `first_layer_idx` and below
/// never combine: the tower's first layer carries the brim.
pub fn combine_sparse_wipe_tower_layers(
    layer_height: &mut [f32],
    layer_is_sparse: &[bool],
    max_layer_height: &[f32],
    first_layer_idx: Option<usize>,
) -> Vec<bool> {
    let mut combined_away = vec![false; layer_height.len()];
    let mut pending_height = 0.; // what the layers folded away so far add up to
    for i in 0..layer_height.len() {
        // A toolchange has to purge at its own z, so it neither folds away nor takes over the run below it - and a run
        // always flushes on its own last layer, so nothing is ever pending here. (`size_t(-1)` is no first layer.)
        if !layer_is_sparse[i] || first_layer_idx.map_or(true, |first| i <= first) {
            pending_height = 0.;
            continue;
        }
        let merged = pending_height + layer_height[i];
        // Hand the run on only if the next layer can swallow the whole thing; a layer already past the cap is left alone
        // rather than shrunk.
        let next_takes_it =
            i + 1 < layer_height.len() && layer_is_sparse[i + 1] && merged + layer_height[i + 1] <= max_layer_height[i + 1] + EPSILON as f32;
        if next_takes_it {
            combined_away[i] = true;
            pending_height = merged;
        } else {
            layer_height[i] = merged;
            pending_height = 0.;
        }
    }
    combined_away
}

/// WipeTower.hpp:746-774: applies the rule above to a planned tower. `tools` holds for each layer the tool before its first
/// tool change and the one after its last. Returns the mask of `combine_sparse_wipe_tower_layers`.
pub fn combine_sparse_wipe_tower_plan(
    heights: &mut [f32],
    tools: &[Option<(usize, usize)>],
    max_layer_height: impl Fn(usize) -> f32,
    first_layer_idx: Option<usize>,
    initial_tool: usize,
) -> Vec<bool> {
    // A layer with no toolchange prints with the filament the layer below left loaded.
    let mut tool = tools.iter().flatten().next().map_or(initial_tool, |&(old_tool, _)| old_tool);
    let mut caps = Vec::with_capacity(tools.len());
    for layer in tools {
        caps.push(max_layer_height(tool));
        if let Some((_, new_tool)) = *layer {
            tool = new_tool;
        }
    }
    let sparse: Vec<bool> = tools.iter().map(Option::is_none).collect();
    combine_sparse_wipe_tower_layers(heights, &sparse, &caps, first_layer_idx)
}

/// WipeTower.cpp:719-722: finishes the queued moves, e.g. around M104/M109.
pub fn flush_planner_queue_command(flavor: GCodeFlavor) -> &'static str {
    if flavor == GCodeFlavor::GcfKlipper {
        "M400\n"
    } else {
        "G4 S0\n"
    }
}

/// WipeTower.cpp:724-729: pauses for `seconds`.
pub fn wait_command(flavor: GCodeFlavor, seconds: f32) -> String {
    if flavor == GCodeFlavor::GcfKlipper {
        return format!("G4 P{}\n", (seconds * 1000.).round() as i64);
    }
    format!("G4 S{}\n", float_to_string_decimal_point(seconds as f64, 3))
}

/// WipeTower.hpp:492
const WIDTH_TO_NOZZLE_RATIO: f32 = 1.25;
/// WipeTower.hpp:493
const WT_EPSILON: f32 = 1e-3;

/// WipeTower.cpp:135-139: `ConfigOptionVector::get_at()` for the vectors copied out of the config.
fn at_or_front(values: &[f64], i: usize) -> f64 {
    values.get(i).copied().unwrap_or_else(|| values[0])
}

/// WipeTower.cpp:51 `nozzle_diameter_to_nozzle_change_width`. Orca: custom presets may use nozzle diameters outside the table;
/// they fall back to the previous rule of twice the perimeter width.
pub(super) fn nozzle_change_width(nozzle_diameter: f32, perimeter_width: f32) -> f32 {
    let table = [(0.2, 0.5), (0.4, 1.), (0.6, 1.2), (0.8, 1.4)];
    table.iter().find(|(diameter, _)| *diameter == nozzle_diameter).map_or(2. * perimeter_width, |(_, width)| *width)
}

/// WipeTower.hpp:385-428 `struct FilamentParameters`. The first of a pair is for a change of the extruder, the second for a
/// change of the nozzle of an extruder.
#[derive(Debug, Clone)]
struct FilamentParameters {
    material: String,
    category: i32,
    is_soluble: bool,
    nozzle_temperature: i32,
    nozzle_temperature_initial_layer: i32,
    max_e_speed: f32,
    filament_area: f32,
    retract_length: f32,
    retract_speed: f32,
    wipe_dist: f32,
    max_e_ramming_speed: (f32, f32),
    /// Travel time after ramming
    ramming_travel_time: (f32, f32),
    /// Pre-cooling time for each extruder, 0 to ensure the ramming speed is controlled solely by ramming volumetric speed.
    /// Only a change of the extruder reads it.
    precool_t: Vec<f32>,
    precool_t_first_layer: Vec<f32>,
    /// The temperature to cool to before a change of the nozzle; the one for the extruder is not read.
    precool_target_temp_nc: i32,
    filament_cooling_before_tower: f32,
    flat_iron_area: f32,
    filament_tower_interface_print_temp: f32,
    filament_tower_interface_pre_extrusion_dist: f32,
    filament_tower_interface_pre_extrusion_length: f32,
    filament_petg_pre_extrusion_offset_dist: f32,
    /// Tallest layer this filament's nozzle can lay down; caps the sparse layer combination.
    max_layer_height: f32,
}

/// WipeTower.hpp:36-722 `class WipeTower`
///
/// `m_layer_info`, an iterator into the plan in the C++, is an index here, and `m_cur_block` one into the blocks.
/// `m_current_shape` is always `SHAPE_NORMAL` in the C++, so the shifts of a reversed layer are left out. So is the used
/// filament length, which nothing counts.
pub struct WipeTower {
    /// Left front corner of the wipe tower in mm.
    m_wipe_tower_pos: Vec2f,
    m_wipe_tower_width: f32,
    m_wipe_tower_depth: f32,
    m_wipe_tower_height: f32,
    /// Width of brim (mm) from config
    m_wipe_tower_brim_width: f32,
    /// Width of brim (mm) after generation
    m_wipe_tower_brim_width_real: f32,
    /// y shift passed to writer
    m_y_shift: f32,
    /// Current Z position.
    m_z_pos: f32,
    /// Current layer height.
    m_layer_height: f32,
    m_travel_speed: f32,
    m_first_layer_speed: f32,
    m_first_layer_idx: Option<usize>,
    m_last_layer_id: Vec<i32>,
    /// `m_filaments_change_length`: for a change of the extruder, and for one of its nozzle
    m_filament_change_length: Vec<f64>,
    m_filament_change_length_nc: Vec<f64>,
    m_cur_layer_id: usize,
    m_nozzle_change_result: NozzleChangeResult,

    m_slice_used_filaments: usize,
    m_enable_wrapping_detection: bool,
    m_enable_timelapse_print: bool,
    m_use_gap_wall: bool,
    m_use_rib_wall: bool,
    m_rib_length: f32,
    m_rib_width: f32,
    m_extra_rib_length: f32,
    m_used_fillet: bool,
    m_rib_offset: Vec2f,
    m_tower_framework: bool,
    m_enable_tower_interface_features: bool,
    m_flat_ironing: bool,
    m_has_filament_switcher: bool,

    m_bridging: f32,
    m_sparse_layers_skipped: bool,
    m_sparse_layers_combined: bool,
    m_adhesion: bool,
    m_gcode_flavor: GCodeFlavor,
    m_accelerations: Arc<WriterAccelerations>,
    m_enable_arc_fitting: bool,
    m_shared_print_bed: Vec<Polygon>,
    m_printable_height: Vec<f64>,
    m_physical_extruder_map: Arc<[i32]>,

    m_first_layer_flow_ratio: f32,
    /// Width of an extrusion line, also a perimeter spacing for 100% infill.
    m_perimeter_width: f32,
    m_nozzle_change_perimeter_width: f32,
    /// Extrusion flow is derived from m_perimeter_width, layer height and filament diameter.
    m_extrusion_flow: f32,
    /// categories to infill_gap: toolchange gap, nozzlechange gap
    m_block_infill_gap_width: BTreeMap<i32, (f32, f32)>,
    m_filpar: Vec<FilamentParameters>,

    /// Layer change counter for the output statistics.
    m_num_layer_changes: i32,
    /// Tool change counter for the output statistics.
    m_num_tool_changes: i32,
    m_current_tool: usize,
    m_current_layer_finished: bool,
    m_left_to_right: bool,
    m_extra_spacing: f32,
    m_tpu_fixed_spacing: f32,
    /// the maximum printing speed on the prime tower.
    m_max_speed: f32,
    m_contact_speed: f32,
    m_wall_skip_points: Vec<Vec<Vec2f>>,
    /// The walls and the brim of each layer, from the bottom up.
    m_outer_wall: Vec<(f32, Vec<Polyline>)>,

    /// Stores information about all layers and toolchanges for the future wipe tower (filled by plan_toolchange(...))
    m_plan: Vec<WipeTowerInfo>,
    m_layer_info: usize,

    m_filament_categories: Vec<i32>,
    m_multi_nozzle_group_result: Arc<LayeredNozzleGroupResult>,
    m_wipe_tower_blocks: Vec<WipeTowerBlock>,
    m_cur_block: Option<usize>,
}

/// What `Print::_make_wipe_tower` (Print.cpp:5381-5430) gives the tower with its setters before the filaments.
pub struct WipeTowerSetup {
    pub first_layer_flow_ratio: f32,
    pub nozzle_group_result: Arc<LayeredNozzleGroupResult>,
    // Orca: default/initial-layer/travel acceleration are object-scope options here (PrintConfig members in BBS), so Print
    // pushes the resolved per-variant columns in.
    pub normal_accelerations: Vec<f64>,
    pub first_layer_normal_accelerations: Vec<f64>,
    pub travel_accelerations: Vec<f64>,
    pub first_layer_travel_accelerations: Vec<f64>,
    /// Orca: a device-set dynamic key, not a PrintConfig member
    pub has_filament_switcher: bool,
    pub shared_print_bed: Vec<Polygon>,
}

impl WipeTower {
    /// WipeTower.cpp:1978-2097. The width and the origin of the bed are only for the priming, which is gone, and the origin of
    /// the plate is not read.
    pub fn new(config: &DynamicPrintConfig, plate_idx: usize, initial_tool: usize, wipe_tower_height: f32, slice_used_filaments: usize, setup: WipeTowerSetup) -> Self {
        let extruder = get_extruder_index(config, initial_tool as u32);
        let value = |key: &str| config.float(key) as f32;
        let mut first_layer_speed = config.float_at("initial_layer_speed", extruder) as f32;
        if first_layer_speed == 0. {
            // just to make sure autospeed doesn't break it.
            first_layer_speed = 60. / 2.;
        }
        let to_accels = |values: Vec<f64>| values.into_iter().map(|value| (value + 0.5).floor() as u32).collect();
        let use_gap_wall = config.boolean("prime_tower_skip_points");

        Self {
            m_wipe_tower_pos: Vec2f::new(config.float_at("wipe_tower_x", plate_idx) as f32, config.float_at("wipe_tower_y", plate_idx) as f32),
            m_wipe_tower_width: value("prime_tower_width"),
            m_wipe_tower_depth: 0.,
            m_wipe_tower_height: wipe_tower_height,
            m_wipe_tower_brim_width: value("prime_tower_brim_width"),
            m_wipe_tower_brim_width_real: 0.,
            m_y_shift: 0.,
            m_z_pos: 0.,
            m_layer_height: 0.,
            m_travel_speed: config.float_at("travel_speed", extruder) as f32,
            m_first_layer_speed: first_layer_speed,
            m_first_layer_idx: None,
            m_last_layer_id: vec![-1; config.floats("nozzle_diameter").len()],
            m_filament_change_length: config.floats("filament_change_length").to_vec(),
            m_filament_change_length_nc: config.floats("filament_change_length_nc").to_vec(),
            m_cur_layer_id: 0,
            m_nozzle_change_result: NozzleChangeResult::default(),

            m_slice_used_filaments: slice_used_filaments,
            m_enable_wrapping_detection: config.boolean("enable_wrapping_detection"),
            m_enable_timelapse_print: config.int("timelapse_type") == TL_SMOOTH,
            m_use_gap_wall: use_gap_wall,
            m_use_rib_wall: config.int("wipe_tower_wall_type") == WipeTowerWallType::WtwRib.to_int(),
            m_rib_length: 0.,
            m_rib_width: value("wipe_tower_rib_width"),
            m_extra_rib_length: value("wipe_tower_extra_rib_length"),
            m_used_fillet: config.boolean("wipe_tower_fillet_wall"),
            m_rib_offset: Vec2f::zero(),
            m_tower_framework: config.boolean("prime_tower_enable_framework"),
            m_enable_tower_interface_features: config.boolean("enable_tower_interface_features"),
            m_flat_ironing: config.boolean("prime_tower_flat_ironing") && use_gap_wall,
            m_has_filament_switcher: setup.has_filament_switcher,

            m_bridging: 10.,
            m_sparse_layers_skipped: wipe_tower_sparse_layers_skipped(config),
            m_sparse_layers_combined: wipe_tower_sparse_layers_combined(config),
            m_adhesion: true,
            m_gcode_flavor: crate::g_code_writer::gcode_flavor(config),
            m_accelerations: Arc::new(WriterAccelerations {
                normal: to_accels(setup.normal_accelerations),
                first_layer_normal: to_accels(setup.first_layer_normal_accelerations),
                travel: to_accels(setup.travel_accelerations),
                first_layer_travel: to_accels(setup.first_layer_travel_accelerations),
                max: config.floats("machine_max_acceleration_extruding")[0] as u32,
                accel_to_decel_enable: config.boolean("accel_to_decel_enable"),
                accel_to_decel_factor: value("accel_to_decel_factor"),
            }),
            m_enable_arc_fitting: config.int("enable_arc_fitting") == ArcFittingMode::Enabled.to_int(),
            m_shared_print_bed: setup.shared_print_bed,
            m_printable_height: config.floats("extruder_printable_height").to_vec(),
            m_physical_extruder_map: config.ints("physical_extruder_map").into(),

            m_first_layer_flow_ratio: setup.first_layer_flow_ratio,
            m_perimeter_width: 0.4 * WIDTH_TO_NOZZLE_RATIO,
            m_nozzle_change_perimeter_width: 0.4 * WIDTH_TO_NOZZLE_RATIO,
            m_extrusion_flow: 0.038,
            m_block_infill_gap_width: BTreeMap::new(),
            m_filpar: Vec::new(),

            m_num_layer_changes: 0,
            m_num_tool_changes: 0,
            m_current_tool: initial_tool,
            m_current_layer_finished: false,
            m_left_to_right: true,
            m_extra_spacing: value("prime_tower_infill_gap") / 100.,
            m_tpu_fixed_spacing: 2.,
            m_max_speed: value("wipe_tower_max_purge_speed") * 60.,
            m_contact_speed: 20. * 60.,
            m_wall_skip_points: Vec::new(),
            m_outer_wall: Vec::new(),

            m_plan: Vec::new(),
            m_layer_info: 0,

            m_filament_categories: config.ints("filament_adhesiveness_category").to_vec(),
            m_multi_nozzle_group_result: setup.nozzle_group_result,
            m_wipe_tower_blocks: Vec::new(),
            m_cur_block: None,
        }
    }

    /// WipeTower.cpp:2101-2264. The filaments are set in the order of their numbers.
    pub fn set_extruder(&mut self, idx: usize, config: &DynamicPrintConfig) {
        let value = |key: &str| config.float_at(key, idx) as f32;
        let is_nil = |key: &str, i: usize| config.member(key).as_vector_base().is_some_and(|values| i < values.size() && values.is_nil_at(i));

        // All extruders are assumed to have the same filament diameter at this point.
        let diameter = config.float_at("filament_diameter", idx);
        let filament_area = (PI / 4. * (diameter * diameter)) as f32;
        let first_filament_area = self.m_filpar.first().map_or(filament_area, |first| first.filament_area);
        let nozzle_diameter = value("nozzle_diameter");

        // Orca: max_layer_height is per nozzle, so read it through the filament->nozzle map rather than by filament id.
        // Zero means three quarters of the nozzle diameter, as in Slicing.cpp.
        let nozzle_idx = config.ints("filament_map").get(idx).map_or(0, |&nozzle| if nozzle > 0 { nozzle as usize - 1 } else { 0 });
        let max_layer_height = config.float_at("max_layer_height", nozzle_idx) as f32;

        let max_vol_speed = value("filament_max_volumetric_speed");
        // set extruder change and nozzle change ramming speed
        let ramming_e_speed = |key: &str| {
            let unset = is_nil(key, idx) || (config.float_at(key, idx) + 1.).abs() < EPSILON;
            (if unset { max_vol_speed } else { value(key) }) / first_filament_area
        };

        // set precooling time/precooling target temp during extruder change and nozzle change
        let pre_heating = config.boolean("enable_pre_heating");
        let pre_cooling_temperature = |key: &str| if pre_heating && !is_nil(key, idx) { config.int_at(key, idx) } else { 0 };
        let precool_temp = pre_cooling_temperature("filament_pre_cooling_temperature");
        let precool_t = |key: &str| {
            let nozzle_temp = if is_nil(key, idx) { -1. } else { config.int_at(key, idx) as f32 };
            let time = |extruder: usize| {
                if precool_temp == 0 || is_nil("hotend_cooling_rate", extruder) {
                    return 0.;
                }
                cpp_max(0., nozzle_temp - precool_temp as f32) / config.float_at("hotend_cooling_rate", extruder) as f32
            };
            (0..self.m_multi_nozzle_group_result.get_extruder_count() as usize).map(time).collect()
        };

        // set ramming reverse travel time during extruder change and nozzle change
        let ramming_travel_time = |key: &str| if is_nil(key, idx) { 0. } else { value(key) };

        let nozzle_temperature = config.int_at("nozzle_temperature", idx);
        let interface_features = config.boolean("enable_tower_interface_features");
        let interface_value = |key: &str| if interface_features { value(key) } else { 0. };
        let interface_temp = config.int_at("filament_tower_interface_print_temp", idx);
        // Orca: wipe_tower_filament (issue #10971) forces a specific filament to print the tower wall by
        // marking every other filament as "soluble"; 0 keeps the plain per-filament soluble flag.
        let wipe_tower_filament = config.int("wipe_tower_filament");

        self.m_filpar.push(FilamentParameters {
            material: config.string_at("filament_type", idx).to_string(),
            category: config.int_at("filament_adhesiveness_category", idx),
            is_soluble: if wipe_tower_filament == 0 { config.bool_at("filament_soluble", idx) } else { idx as i32 != wipe_tower_filament - 1 },
            nozzle_temperature,
            nozzle_temperature_initial_layer: config.int_at("nozzle_temperature_initial_layer", idx),
            max_e_speed: if max_vol_speed != 0. { max_vol_speed / first_filament_area } else { f32::MAX },
            filament_area,
            retract_length: value("retraction_length"),
            retract_speed: value("retraction_speed"),
            wipe_dist: value("wipe_distance"),
            max_e_ramming_speed: (ramming_e_speed("filament_ramming_volumetric_speed"), ramming_e_speed("filament_ramming_volumetric_speed_nc")),
            ramming_travel_time: (ramming_travel_time("filament_ramming_travel_time"), ramming_travel_time("filament_ramming_travel_time_nc")),
            precool_t: precool_t("nozzle_temperature"),
            precool_t_first_layer: precool_t("nozzle_temperature_initial_layer"),
            precool_target_temp_nc: pre_cooling_temperature("filament_pre_cooling_temperature_nc"),
            filament_cooling_before_tower: value("filament_cooling_before_tower"),
            flat_iron_area: value("filament_tower_ironing_area"),
            filament_tower_interface_print_temp: match (interface_features, interface_temp) {
                (false, _) => nozzle_temperature as f32,
                (true, -1) => config.int_at("nozzle_temperature_range_high", idx) as f32,
                (true, temp) => temp as f32,
            },
            filament_tower_interface_pre_extrusion_dist: interface_value("filament_tower_interface_pre_extrusion_dist"),
            filament_tower_interface_pre_extrusion_length: interface_value("filament_tower_interface_pre_extrusion_length"),
            filament_petg_pre_extrusion_offset_dist: value("filament_tower_interface_pre_extrusion_dist"),
            max_layer_height: if max_layer_height > 0. { max_layer_height } else { 0.75 * config.float_at("nozzle_diameter", nozzle_idx) as f32 },
        });

        self.m_perimeter_width = nozzle_diameter * WIDTH_TO_NOZZLE_RATIO; // all extruders are now assumed to have the same diameter
        self.m_nozzle_change_perimeter_width = nozzle_change_width(nozzle_diameter, self.m_perimeter_width);
    }

    pub fn get_depth(&self) -> f32 {
        self.m_wipe_tower_depth
    }
    pub fn get_brim_width(&self) -> f32 {
        self.m_wipe_tower_brim_width_real
    }
    pub fn get_height(&self) -> f32 {
        self.m_wipe_tower_height
    }
    pub fn get_rib_length(&self) -> f32 {
        self.m_rib_length
    }
    pub fn get_rib_width(&self) -> f32 {
        self.m_rib_width
    }
    pub fn get_rib_offset(&self) -> Vec2f {
        self.m_rib_offset
    }
    pub fn width(&self) -> f32 {
        self.m_wipe_tower_width
    }
    pub fn layer_finished(&self) -> bool {
        self.m_current_layer_finished
    }
    /// Zero for every filament, as no extrusion of the tower is counted.
    pub fn get_used_filament(&self) -> Vec<f32> {
        vec![0.; self.m_filpar.len()]
    }
    pub fn get_number_of_toolchanges(&self) -> i32 {
        self.m_num_tool_changes
    }
    pub fn into_outer_wall(self) -> Vec<(f32, Vec<Polyline>)> {
        self.m_outer_wall
    }

    /// WipeTower.hpp:227-232: the outline of the first layer with its brim, in the tower's own frame.
    pub fn get_bbx(&self) -> BoundingBoxf {
        let bounds = self.m_outer_wall.first().map_or_else(BoundingBox::new, |(_, walls)| extents(walls));
        let unscale = |p: libslic3r::geometry::Point| Vec2d::new(unscale_(p.x as f64), unscale_(p.y as f64));
        if self.m_outer_wall.is_empty() {
            return BoundingBoxf::new_from_points(Vec2d::new(0., 0.), Vec2d::new(0., 0.));
        }
        BoundingBoxf::new_from_points(unscale(bounds.min), unscale(bounds.max))
    }

    /// WipeTower.hpp:248-253
    pub fn set_last_layer_extruder_fill(&mut self, extruder_fill: bool) {
        if let Some(last) = self.m_plan.last_mut() {
            last.extruder_fill = extruder_fill;
        }
    }

    /// WipeTower.hpp:257-293: switches to the next layer. No call is for the first layer, and the depth traversed is only for the
    /// tool changes that are left out.
    pub fn set_layer(&mut self, print_z: f32, layer_height: f32) {
        self.m_z_pos = print_z;
        self.m_layer_height = layer_height;
        self.m_current_layer_finished = false;
        self.m_num_layer_changes += 1;

        // Calculate extrusion flow from desired line width, nozzle diameter, filament diameter and layer_height:
        self.m_extrusion_flow = self.extrusion_flow(layer_height);
        // Advance m_layer_info iterator, making sure we got it right
        while self.m_layer_info + 1 < self.m_plan.len() && self.m_plan[self.m_layer_info].z < print_z - WT_EPSILON {
            self.m_layer_info += 1;
        }
    }

    /// WipeTower.hpp:326-331: the flow that gives the line of the tower for the given layer height.
    fn extrusion_flow(&self, layer_height: f32) -> f32 {
        self.flow_of_width(layer_height, self.m_perimeter_width)
    }

    /// WipeTower.hpp:332-337
    fn nozzle_change_extrusion_flow(&self, layer_height: f32) -> f32 {
        self.flow_of_width(layer_height, self.m_nozzle_change_perimeter_width)
    }

    fn flow_of_width(&self, layer_height: f32, line_width: f32) -> f32 {
        layer_height * (-layer_height).mul_add(SQUISH, line_width) / self.m_filpar[0].filament_area
    }

    fn get_extrusion_flow(&self) -> f32 {
        self.m_extrusion_flow
    }

    /// WipeTower.hpp:631
    fn is_first_layer(&self) -> bool {
        self.m_first_layer_idx == Some(self.m_layer_info)
    }

    /// `*m_layer_info`
    fn layer_info(&self) -> &WipeTowerInfo {
        &self.m_plan[self.m_layer_info]
    }

    /// The parameters of the current filament.
    fn current_filament(&self) -> &FilamentParameters {
        &self.m_filpar[self.m_current_tool]
    }

    /// The writer every function begins with: `WipeTowerWriter writer(layer_height, line_width, m_gcode_flavor, m_filpar,
    /// m_enable_arc_fitting); writer.set_extrusion_flow(flow).set_z(m_z_pos).set_initial_tool(tool).set_y_shift(m_y_shift)`
    /// and `set_for_wipe_tower_writer(writer)`.
    fn new_writer(&self, layer_height: f32, line_width: f32, flow: f32, tool: usize) -> WipeTowerWriter {
        let limits = |par: &FilamentParameters| FilamentLimits {
            filament_area: par.filament_area,
            max_e_speed: par.max_e_speed,
            max_e_ramming_speed: par.max_e_ramming_speed,
        };
        let mut writer = WipeTowerWriter::new(
            layer_height,
            line_width,
            self.m_gcode_flavor,
            self.m_filpar.iter().map(limits).collect(),
            self.m_enable_arc_fitting,
            self.m_accelerations.clone(),
            self.m_multi_nozzle_group_result.clone(),
            self.m_cur_layer_id,
            self.m_physical_extruder_map.clone(),
        );
        writer.set_extrusion_flow(flow).set_initial_tool(tool).set_y_shift(self.m_y_shift);
        writer
    }

    /// WipeTower.cpp:1640-1668
    fn construct_tcr(&self, writer: WipeTowerWriter, old_tool: usize, is_finish: bool, is_tool_change: bool, purge_volume: f32, is_contact: bool) -> ToolChangeResult {
        let mut result = self.construct_block_tcr(writer, old_tool, is_finish, purge_volume);
        result.new_tool = self.m_current_tool as i32;
        result.nozzle_change_result = self.m_nozzle_change_result.clone();
        result.is_tool_change = is_tool_change;
        if is_tool_change {
            result.tool_change_start_pos = result.start_pos;
        }
        result.is_contact = is_contact;
        result
    }

    /// WipeTower.cpp:1670-1690
    fn construct_block_tcr(&self, writer: WipeTowerWriter, filament_id: usize, is_finish: bool, purge_volume: f32) -> ToolChangeResult {
        let mut result = ToolChangeResult {
            initial_tool: filament_id as i32,
            new_tool: filament_id as i32,
            print_z: self.m_z_pos,
            layer_height: self.m_layer_height,
            elapsed_time: writer.elapsed_time(),
            start_pos: writer.start_pos_rotated(),
            end_pos: writer.pos_rotated(),
            is_finish_first: is_finish,
            purge_volume,
            ..Default::default()
        };
        (result.gcode, result.extrusions, result.wipe_path) = writer.into_gcode();
        result
    }

    /// WipeTower.cpp:5495-5504
    fn get_floating_area(&self) -> Option<(f32, f32)> {
        if self.m_layer_info <= 1 {
            return None;
        }
        let block = &self.m_wipe_tower_blocks[self.m_cur_block?];
        Some((block.finish_depth[self.m_cur_layer_id - 1], block.start_depth + block.depth - self.m_perimeter_width))
    }

    /// WipeTower.cpp:5516-5525
    fn need_thick_bridge_flow(&self, pos_y: f32) -> bool {
        (self.m_layer_height as f64) < 0.2 && self.get_floating_area().is_some_and(|(y_min, y_max)| pos_y > y_min && pos_y < y_max)
    }

    /// WipeTower.cpp:5527-5533
    fn is_valid_last_layer(&self, tool: usize, layer_id: usize, layer_z: f32) -> bool {
        let extruder_id = self.get_extruder_id(tool, layer_id);
        match usize::try_from(extruder_id).ok().and_then(|extruder| Some((extruder, *self.m_printable_height.get(extruder)?))) {
            Some((extruder, printable_height)) => self.m_last_layer_id[extruder] != layer_id as i32 || layer_z as f64 <= printable_height,
            None => true,
        }
    }

    /// WipeTower.cpp:5534-5545
    fn get_block_gap_width(&self, tool: usize, is_nozzlechangle: bool) -> f32 {
        // The code contains logic that attempts to access non-existent blocks, such as in case of involving two extruders with
        // only a single head and a single layer, some code will attempt to access the block's nozzle_change_gap_width, even
        // though the block does not exist.
        let default = (self.m_perimeter_width, self.m_nozzle_change_perimeter_width);
        let (gap, nozzle_change_gap) = self.m_block_infill_gap_width.get(&self.m_filpar[tool].category).copied().unwrap_or(default);
        if is_nozzlechangle {
            nozzle_change_gap
        } else {
            gap
        }
    }

    /// WipeTower.cpp:5547-5565
    fn is_need_ramming(&self, filament_id_1: usize, filament_id_2: usize, layer_id: usize) -> bool {
        !self.is_same_nozzle(filament_id_1, filament_id_2, layer_id)
    }
    fn is_same_extruder(&self, filament_id_1: usize, filament_id_2: usize, layer_id: usize) -> bool {
        self.m_multi_nozzle_group_result.are_filaments_same_extruder(filament_id_1 as i32, filament_id_2 as i32, layer_id as i32)
    }
    fn is_same_nozzle(&self, filament_id_1: usize, filament_id_2: usize, layer_id: usize) -> bool {
        self.m_multi_nozzle_group_result.are_filaments_same_nozzle(filament_id_1 as i32, filament_id_2 as i32, layer_id as i32)
    }
    fn get_nozzle_id(&self, filament_id: usize, layer_id: usize) -> i32 {
        self.m_multi_nozzle_group_result.get_nozzle_id(filament_id as i32, layer_id as i32)
    }
    fn get_extruder_id(&self, filament_id: usize, layer_id: usize) -> i32 {
        self.m_multi_nozzle_group_result.get_extruder_id(filament_id as i32, layer_id as i32)
    }

    /// WipeTower.cpp:3334-3337
    fn is_petg_filament(&self, filament_id: usize) -> bool {
        self.m_filpar[filament_id].material == "PETG"
    }

    /// WipeTower.cpp:3339-3344
    fn is_need_reverse_travel(&self, filament_id: usize, extruder_change: bool) -> bool {
        let par = &self.m_filpar[filament_id];
        let (time, length) = if extruder_change {
            (par.ramming_travel_time.0, &self.m_filament_change_length)
        } else {
            (par.ramming_travel_time.1, &self.m_filament_change_length_nc)
        };
        time as f64 > EPSILON && at_or_front(length, filament_id) > EPSILON
    }
}

/// `get_extents(const Polylines&)`
fn extents(polylines: &[Polyline]) -> BoundingBox {
    let mut bounds = BoundingBox::new();
    for point in polylines.iter().flat_map(|polyline| &polyline.points) {
        bounds.merge_point(*point);
    }
    bounds
}
