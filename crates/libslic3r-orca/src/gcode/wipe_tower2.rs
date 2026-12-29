//! OrcaSlicer's `GCode/WipeTower2.cpp` and `WipeTower2.hpp`: the prime tower of every printer that is not one of Bambu
//! Lab's.
//!
//! The class is in four files: this one holds the settings, the filaments, the priming lines and the tool changes,
//! `writer.rs` the G-code writer, `plan.rs` the plan of the layers and the generation of the whole tower, and `wall.rs`
//! the fill of a layer, its walls and its brim.

pub(crate) mod plan;
pub(super) mod wall;
pub(super) mod writer;

use crate::gcode::g_code_processor::ETags;
use crate::gcode::wipe_tower::{
    flush_planner_queue_command, wipe_tower_sparse_layers_combined, wipe_tower_sparse_layers_skipped, BoxCoordinates, ToolChangeResult, Vec2f,
};
use crate::print_config::enums::{GCodeFlavor, WipeTowerWallType};
use crate::print_config::get_extruder_index;
use libslic3r::bounding_box::BoundingBoxf;
use libslic3r::config::ConfigEnum;
use libslic3r::gcode::wipe_tower::WipeTower;
use libslic3r::geometry::{Point, Polygon, Vec2d};
use libslic3r::libslic3r::EPSILON;
use libslic3r::locales_utils::float_to_string_decimal_point;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::extruder::{cpp_max, cpp_min};
use libslic3r_snapmaker::gcode::wipe_tower2::plan::get_wipe_tower_cone_base;
use libslic3r_snapmaker::libslic3r::scale_;
use std::f64::consts::PI;
use writer::{tag, unscaled_f, WipeTowerWriter2};

pub use plan::{extract_wipe_volumes, WipeTowerInfo};

/// WipeTower2.hpp:252: desired line width (oval) in multiples of nozzle diameter.
const WIDTH_TO_NOZZLE_RATIO: f32 = 1.25;
/// WipeTower2.hpp:253
const WT_EPSILON: f32 = 1e-3;
/// WipeTower2.cpp:49
const FLAT_IRON_SPEED: f32 = 10. * 60.;

/// WipeTower2.hpp:33
pub fn never_skip_tag() -> &'static str {
    "_GCODE_WIPE_TOWER_NEVER_SKIP_TAG"
}

/// WipeTower2.hpp:36: marks the M109 of `wait_for_temp_on_wipe_tower`, so that the pass of
/// `WipeTowerIntegration::append_tcr2` that takes out the waits for the interface temperature does not strip it.
pub fn wait_for_temp_tag() -> &'static str {
    ";_WAIT_FOR_TEMP_ON_WIPE_TOWER"
}

/// WipeTower2.cpp:1030-1034: whether this print cuts wall openings ("skip points") at the toolchange entries. Shared with
/// the entry routing of the G-code export, so the router and the tower agree.
pub fn use_gap_wall(config: &DynamicPrintConfig) -> bool {
    // The cone wall has its own fully separate generator with no gap machinery.
    config.boolean("prime_tower_skip_points") && config.int("wipe_tower_wall_type") != WipeTowerWallType::WtwCone.to_int()
}

/// WipeTower2.cpp:1036-1041: whether the blocking toolchange temperature wait moves onto the wipe tower.
pub fn wait_for_temp_enabled(config: &DynamicPrintConfig) -> bool {
    // SEMM runs its own unload/load temperature sequence; the GUI hides the option there but a profile may still carry it.
    config.boolean("wait_for_temp_on_wipe_tower") && !config.boolean("single_extruder_multi_material")
}

/// `1.f - float(M_PI) / 4.f`
pub(super) const SQUISH: f32 = 1. - std::f32::consts::PI / 4.;

/// WipeTower2.cpp:319-322: the length of the extrusion line that holds the given volume.
pub(super) fn volume_to_length(volume: f32, line_width: f32, layer_height: f32) -> f32 {
    cpp_max(0., volume / (layer_height * (-layer_height).mul_add(SQUISH, line_width)))
}

/// WipeTower2.cpp:324-327
fn length_to_volume(length: f32, line_width: f32, layer_height: f32) -> f32 {
    cpp_max(0., length * layer_height * (-layer_height).mul_add(SQUISH, line_width))
}

/// `Point::new_scale(Vec2f)`: a division of doubles, truncated.
pub(super) fn new_scale(v: Vec2f) -> Point {
    Point::new(scale_(v.x as f64) as i64, scale_(v.y as f64) as i64)
}

/// WipeTower2.hpp:185-223 `struct FilamentParameters`
#[derive(Debug, Clone)]
pub struct FilamentParameters {
    pub material: String,
    pub is_soluble: bool,
    pub is_support: bool,
    pub temperature: i32,
    pub first_layer_temperature: i32,
    pub interface_print_temperature: i32,
    pub loading_speed: f32,
    pub loading_speed_start: f32,
    pub unloading_speed: f32,
    pub unloading_speed_start: f32,
    pub delay: f32,
    pub filament_stamping_loading_speed: f32,
    pub filament_stamping_distance: f32,
    pub cooling_moves: i32,
    pub cooling_initial_speed: f32,
    pub cooling_final_speed: f32,
    pub ramming_line_width_multiplicator: f32,
    pub ramming_step_multiplicator: f32,
    pub max_e_speed: f32,
    pub ramming_speed: Vec<f32>,
    pub nozzle_diameter: f32,
    pub filament_area: f32,
    pub multitool_ramming: bool,
    pub multitool_ramming_time: f32,
    pub filament_minimal_purge_on_wipe_tower: f32,
    pub retract_length: f32,
    pub retract_speed: f32,
    pub tower_interface_pre_extrusion_dist: f32,
    pub tower_interface_pre_extrusion_length: f32,
    pub tower_ironing_area: f32,
    pub tower_interface_purge_length: f32,
    /// Tallest layer this filament's nozzle can lay down; caps the sparse layer combination.
    pub max_layer_height: f32,
}

impl Default for FilamentParameters {
    fn default() -> Self {
        Self {
            material: "PLA".to_string(),
            is_soluble: false,
            is_support: false,
            temperature: 0,
            first_layer_temperature: 0,
            interface_print_temperature: 0,
            loading_speed: 0.,
            loading_speed_start: 0.,
            unloading_speed: 0.,
            unloading_speed_start: 0.,
            delay: 0.,
            filament_stamping_loading_speed: 0.,
            filament_stamping_distance: 0.,
            cooling_moves: 0,
            cooling_initial_speed: 0.,
            cooling_final_speed: 0.,
            ramming_line_width_multiplicator: 1.,
            ramming_step_multiplicator: 1.,
            max_e_speed: f32::MAX,
            ramming_speed: Vec::new(),
            nozzle_diameter: 0.,
            filament_area: 0.,
            multitool_ramming: false,
            multitool_ramming_time: 0.,
            filament_minimal_purge_on_wipe_tower: 0.,
            retract_length: 0.,
            retract_speed: 0.,
            tower_interface_pre_extrusion_dist: 0.,
            tower_interface_pre_extrusion_length: 0.,
            tower_ironing_area: 4.,
            tower_interface_purge_length: 0.,
            max_layer_height: 0.,
        }
    }
}

/// WipeTower2.hpp:319-323
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BedShape {
    Rectangular,
    Circular,
    Custom,
}

/// WipeTower2.hpp:27-491 `class WipeTower2`
///
/// `m_layer_info`, an iterator into the plan in the C++, is an index here; the length of the plan is `m_plan.end()`.
/// `m_current_shape` is always `SHAPE_NORMAL` in the C++, so the shifts of a reversed layer are left out. So is
/// `m_enable_arc_fitting`, which only the writer gets, and it does not store it.
pub struct WipeTower2 {
    /// Are we using a single extruder multimaterial printer?
    m_semm: bool,
    m_enable_filament_ramming: bool,
    m_is_mk4mmu3: bool,
    /// 1-based config value, 0 means auto
    m_wipe_tower_filament: i32,
    /// Left front corner of the wipe tower in mm.
    m_wipe_tower_pos: Vec2f,
    m_wipe_tower_width: f32,
    m_wipe_tower_depth: f32,
    m_wipe_tower_height: f32,
    m_wipe_tower_cone_angle: f32,
    /// Width of brim (mm) from config
    m_wipe_tower_brim_width: f32,
    /// Width of brim (mm) after generation
    m_wipe_tower_brim_width_real: f32,
    /// Actual first-layer bounding box (incl. brim/ribs)
    m_first_layer_bbx: Option<BoundingBoxf>,
    /// Wipe tower rotation angle in degrees (with respect to x axis)
    m_wipe_tower_rotation_angle: f32,
    m_internal_rotation: f32,
    /// y shift passed to writer
    m_y_shift: f32,
    /// Current Z position.
    m_z_pos: f32,
    /// Current layer height.
    m_layer_height: f32,
    /// To keep track of what was the last temp that we set (so we don't issue the command when not neccessary)
    m_old_temperature: i32,
    m_travel_speed: f32,
    m_infill_speed: f32,
    m_wipe_tower_max_purge_speed: f32,
    m_perimeter_speed: f32,
    m_first_layer_speed: f32,
    m_first_layer_idx: Option<usize>,
    m_enable_tower_interface_features: bool,
    m_enable_tower_interface_cooldown_during_tower: bool,
    m_wait_for_temp_on_wipe_tower: bool,
    m_prev_layer_had_interface: bool,
    m_current_layer_has_interface: bool,

    m_wall_type: i32,
    m_used_fillet: bool,
    m_rib_width: f32,
    m_extra_rib_length: f32,
    m_rib_length: f32,
    m_rib_offset: Vec2f,
    m_use_gap_wall: bool,
    /// Per plan layer, each toolchange's entry position (tower-local, un-shifted frame): where the wall is cut open so the
    /// entry travel does not cross the printed wall. Filled by `compute_wall_skip_points` once the plan is final.
    m_wall_skip_points: Vec<Vec<Vec2f>>,

    m_cooling_tube_retraction: f32,
    m_cooling_tube_length: f32,
    m_parking_pos_retraction: f32,
    m_extra_loading_move: f32,
    m_bridging: f32,
    m_sparse_layers_skipped: bool,
    m_sparse_layers_combined: bool,
    m_set_extruder_trimpot: bool,
    m_adhesion: bool,
    m_gcode_flavor: GCodeFlavor,

    m_bed_shape: BedShape,
    /// width of the bed bounding box
    m_bed_width: f32,
    /// bottom-left corner coordinates (for rectangular beds)
    m_bed_bottom_left: Vec2f,
    /// printable_area contour (scaled)
    m_bed_polygon: Polygon,

    /// Width of an extrusion line, also a perimeter spacing for 100% infill.
    m_perimeter_width: f32,
    /// Extrusion flow is derived from m_perimeter_width, layer height and filament diameter.
    m_extrusion_flow: f32,

    m_filpar: Vec<FilamentParameters>,

    /// Layer change counter for the output statistics.
    m_num_layer_changes: u32,
    /// Tool change counter for the output statistics.
    m_num_tool_changes: u32,

    m_current_tool: usize,
    wipe_volumes: Vec<Vec<f32>>,

    /// Current y position at the wipe tower.
    m_depth_traversed: f32,
    m_current_layer_finished: bool,
    m_left_to_right: bool,
    m_extra_flow: f32,
    m_extra_spacing_wipe: f32,
    m_extra_spacing_ramming: f32,

    /// Stores information about all layers and toolchanges for the future wipe tower (filled by plan_toolchange(...))
    m_plan: Vec<WipeTowerInfo>,
    m_layer_info: usize,

    /// This sums height of all extruded layers, not counting the layers which will be later removed when the
    /// "no_sparse_layers" is used.
    m_current_height: f32,

    /// Stores information about used filament length per extruder:
    m_used_filament_length: Vec<f32>,
    m_used_filament_length_until_layer: Vec<(f32, Vec<f32>)>,
}

impl WipeTower2 {
    /// WipeTower2.cpp:1043-1130. The origin of the plate, the last but two parameter of the C++, is not read.
    pub fn new(
        config: &DynamicPrintConfig,
        default_region_config: &DynamicPrintConfig,
        plate_idx: usize,
        wiping_matrix: Vec<Vec<f32>>,
        initial_tool: usize,
    ) -> Self {
        let extruder = get_extruder_index(config, initial_tool as u32);
        let semm = config.boolean("single_extruder_multi_material");

        // Read absolute value of first layer speed, if given as percentage, it is taken over following default.
        let mut first_layer_speed = config.float_at("initial_layer_speed", extruder) as f32;
        if first_layer_speed == 0. {
            // just to make sure autospeed doesn't break it.
            first_layer_speed = 60. / 2.;
        }
        // Autospeed may be used...
        let or_default = |speed: f32| if speed == 0. { 80. } else { speed };

        let notes = config.string("printer_notes").to_ascii_uppercase();

        // Calculate where the priming lines should be - very naive test not detecting parallelograms etc.
        let bed_points = config.points("printable_area");
        let bb = BoundingBoxf::new_from_points_slice(bed_points);
        let bed_width = (bb.max.x - bb.min.x) as f32;
        let mut bed_shape = if bed_points.len() == 4 { BedShape::Rectangular } else { BedShape::Circular };
        if bed_shape == BedShape::Circular {
            // this may still be a custom bed, check that the points are roughly on a circle
            let square = |v: f64| v * v;
            let r2 = square(bed_width as f64 / 2.);
            let lim2 = square(bed_width as f64 / 10.);
            let center = Vec2d::new((bb.min.x + bb.max.x) / 2., (bb.min.y + bb.max.y) / 2.);
            if bed_points.iter().any(|pt| (square(pt.x - center.x) + square(pt.y - center.y) - r2).abs() > lim2) {
                bed_shape = BedShape::Custom;
            }
        }

        // If this is a single extruder MM printer, we will use all the SE-specific config values.
        // Otherwise, the defaults will be used to turn off the SE stuff.
        let se_value = |key: &str| if semm { config.float(key) as f32 } else { 0. };

        Self {
            m_semm: semm,
            m_enable_filament_ramming: config.boolean("enable_filament_ramming"),
            m_is_mk4mmu3: notes.contains("PRINTER_MODEL_MK4") && notes.contains("MMU"),
            m_wipe_tower_filament: config.int("wipe_tower_filament"),
            m_wipe_tower_pos: Vec2f::new(config.float_at("wipe_tower_x", plate_idx) as f32, config.float_at("wipe_tower_y", plate_idx) as f32),
            m_wipe_tower_width: config.float("prime_tower_width") as f32,
            m_wipe_tower_depth: 0.,
            m_wipe_tower_height: 0.,
            m_wipe_tower_cone_angle: config.float("wipe_tower_cone_angle") as f32,
            m_wipe_tower_brim_width: config.float("prime_tower_brim_width") as f32,
            m_wipe_tower_brim_width_real: 0.,
            m_first_layer_bbx: None,
            m_wipe_tower_rotation_angle: config.float("wipe_tower_rotation_angle") as f32,
            m_internal_rotation: 0.,
            m_y_shift: 0.,
            m_z_pos: 0.,
            m_layer_height: 0.,
            m_old_temperature: -1,
            m_travel_speed: config.float_at("travel_speed", extruder) as f32,
            m_infill_speed: or_default(default_region_config.float_at("sparse_infill_speed", extruder) as f32),
            m_wipe_tower_max_purge_speed: config.float("wipe_tower_max_purge_speed") as f32,
            m_perimeter_speed: or_default(default_region_config.float_at("inner_wall_speed", extruder) as f32),
            m_first_layer_speed: first_layer_speed,
            m_first_layer_idx: None,
            m_enable_tower_interface_features: config.boolean("enable_tower_interface_features"),
            m_enable_tower_interface_cooldown_during_tower: config.boolean("enable_tower_interface_cooldown_during_tower"),
            m_wait_for_temp_on_wipe_tower: wait_for_temp_enabled(config),
            m_prev_layer_had_interface: false,
            m_current_layer_has_interface: false,

            m_wall_type: config.int("wipe_tower_wall_type"),
            m_used_fillet: config.boolean("wipe_tower_fillet_wall"),
            m_rib_width: config.float("wipe_tower_rib_width") as f32,
            m_extra_rib_length: config.float("wipe_tower_extra_rib_length") as f32,
            m_rib_length: 0.,
            m_rib_offset: Vec2f::zero(),
            m_use_gap_wall: use_gap_wall(config),
            m_wall_skip_points: Vec::new(),

            m_cooling_tube_retraction: se_value("cooling_tube_retraction"),
            m_cooling_tube_length: se_value("cooling_tube_length"),
            m_parking_pos_retraction: se_value("parking_pos_retraction"),
            m_extra_loading_move: se_value("extra_loading_move"),
            m_bridging: config.float("wipe_tower_bridging") as f32,
            m_sparse_layers_skipped: wipe_tower_sparse_layers_skipped(config),
            m_sparse_layers_combined: wipe_tower_sparse_layers_combined(config),
            m_set_extruder_trimpot: semm && config.boolean("high_current_on_filament_swap"),
            m_adhesion: true,
            m_gcode_flavor: crate::g_code_writer::gcode_flavor(config),

            m_bed_shape: bed_shape,
            m_bed_width: bed_width,
            m_bed_bottom_left: if bed_shape == BedShape::Rectangular {
                Vec2f::new(bed_points[0].x as f32, bed_points[0].y as f32)
            } else {
                Vec2f::zero()
            },
            m_bed_polygon: Polygon::from_points(bed_points.iter().map(|pt| Point::new(scale_(pt.x) as i64, scale_(pt.y) as i64)).collect()),

            m_perimeter_width: 0.4 * WIDTH_TO_NOZZLE_RATIO,
            m_extrusion_flow: 0.038,
            m_filpar: Vec::new(),
            m_num_layer_changes: 0,
            m_num_tool_changes: 0,
            m_current_tool: initial_tool,
            wipe_volumes: wiping_matrix,

            m_depth_traversed: 0.,
            m_current_layer_finished: false,
            m_left_to_right: true,
            m_extra_flow: (config.float("wipe_tower_extra_flow") / 100.) as f32,
            m_extra_spacing_wipe: (config.float("wipe_tower_extra_spacing") / 100. * config.float("wipe_tower_extra_flow") / 100.) as f32,
            m_extra_spacing_ramming: (config.float("wipe_tower_extra_spacing") / 100.) as f32,

            m_plan: Vec::new(),
            m_layer_info: 0,
            m_current_height: 0.,
            m_used_filament_length: Vec::new(),
            m_used_filament_length_until_layer: Vec::new(),
        }
    }

    /// WipeTower2.cpp:1134-1249. The filaments are set in the order of their numbers.
    pub fn set_extruder(&mut self, idx: usize, config: &DynamicPrintConfig) {
        let value = |key: &str| config.float_at(key, idx) as f32;
        let mut par = FilamentParameters::default();

        // Orca: one row per filament, indexed by the raw filament id. Under a per-layer nozzle grouping the per-variant
        // arrays may hold several columns per filament; the tower has no layer dimension here, so it keeps the filament's
        // first column (tower x per-layer grouping is a documented follow-up).
        par.material = config.string_at("filament_type", idx).to_string();
        par.is_soluble = if self.m_wipe_tower_filament > 0 {
            idx != (self.m_wipe_tower_filament - 1) as usize
        } else {
            config.bool_at("filament_soluble", idx)
        };
        par.is_support = config.bool_at("filament_is_support", idx);
        par.temperature = config.int_at("nozzle_temperature", idx);
        par.first_layer_temperature = config.int_at("nozzle_temperature_initial_layer", idx);
        par.filament_minimal_purge_on_wipe_tower = value("filament_minimal_purge_on_wipe_tower");
        let interface_temp = config.int_at("filament_tower_interface_print_temp", idx);
        par.interface_print_temperature = if interface_temp == -1 { config.int_at("nozzle_temperature_range_high", idx) } else { interface_temp };
        par.tower_interface_pre_extrusion_dist = value("filament_tower_interface_pre_extrusion_dist");
        par.tower_interface_pre_extrusion_length = value("filament_tower_interface_pre_extrusion_length");
        par.tower_ironing_area = value("filament_tower_ironing_area");
        par.tower_interface_purge_length = value("filament_tower_interface_purge_volume");

        // If this is a single extruder MM printer, we will use all the SE-specific config values.
        // Otherwise, the defaults will be used to turn off the SE stuff.
        if self.m_semm {
            par.loading_speed = value("filament_loading_speed");
            par.loading_speed_start = value("filament_loading_speed_start");
            par.unloading_speed = value("filament_unloading_speed");
            par.unloading_speed_start = value("filament_unloading_speed_start");
            par.delay = value("filament_toolchange_delay");
            par.cooling_moves = config.int_at("filament_cooling_moves", idx);
            par.cooling_initial_speed = value("filament_cooling_initial_speed");
            par.cooling_final_speed = value("filament_cooling_final_speed");
            par.filament_stamping_loading_speed = value("filament_stamping_loading_speed");
            par.filament_stamping_distance = value("filament_stamping_distance");
        }

        // All extruders are assumed to have the same filament diameter at this point.
        let diameter = config.float_at("filament_diameter", idx);
        par.filament_area = (PI / 4. * (diameter * diameter)) as f32;
        let nozzle_diameter = value("nozzle_diameter");
        par.nozzle_diameter = nozzle_diameter; // to be used in future with (non-single) multiextruder MM

        // Orca: max_layer_height is per nozzle, so read it through the filament->nozzle map rather than by filament id.
        // Zero means three quarters of the nozzle diameter, as in Slicing.cpp.
        let nozzle_idx = config.ints("filament_map").get(idx).map_or(0, |&nozzle| if nozzle > 0 { nozzle as usize - 1 } else { 0 });
        let max_layer_height = config.float_at("max_layer_height", nozzle_idx) as f32;
        par.max_layer_height =
            if max_layer_height > 0. { max_layer_height } else { 0.75 * config.float_at("nozzle_diameter", nozzle_idx) as f32 };

        let max_vol_speed = value("filament_max_volumetric_speed");
        if max_vol_speed != 0. {
            par.max_e_speed = max_vol_speed / self.m_filpar.first().unwrap_or(&par).filament_area;
        }

        self.m_perimeter_width = nozzle_diameter * WIDTH_TO_NOZZLE_RATIO; // all extruders are now assumed to have the same diameter

        if self.m_semm {
            let mut stream = FloatStream(config.string_at("filament_ramming_parameters", idx));
            // A value that can not be read becomes zero in the C++.
            par.ramming_line_width_multiplicator = stream.next().unwrap_or(0.) / 100.;
            par.ramming_step_multiplicator = stream.next().unwrap_or(0.) / 100.;
            // ramming_speed now contains speeds to be used for every 0.25s piece of the ramming line. This allows to have
            // the ramming flow variable. The 0.25s value is how it is saved in config and the same time step has to be used
            // when the ramming is performed.
            par.ramming_speed.extend(stream);
        } else {
            // We will use the same variables internally, but the correspondence to the configuration options will be different.
            let vol = value("filament_multitool_ramming_volume");
            let flow = value("filament_multitool_ramming_flow");
            par.multitool_ramming = config.bool_at("filament_multitool_ramming", idx) && vol > 0. && flow > 0.;
            par.ramming_line_width_multiplicator = 2.;
            par.ramming_step_multiplicator = 1.;

            // Now the ramming speed vector. In this case it contains just one value (flow). The time is calculated and saved
            // separately. This is here so that the MM ramming is not limited by the 0.25s granularity - it is not possible to
            // create a SEMM-style ramming_speed vector that would respect both the volume and flow (because of rounding
            // issues with small volumes and high flow).
            par.ramming_speed.push(flow);
            par.multitool_ramming_time = if flow > 0. { vol / flow } else { 0. };
        }

        par.retract_length = value("retraction_length");
        par.retract_speed = value("retraction_speed");

        self.m_filpar.push(par);
        if self.m_used_filament_length.len() < idx + 1 {
            self.m_used_filament_length.resize(idx + 1, 0.);
        }
    }

    /// WipeTower2.hpp:254-256: all extruders are assumed to have the same filament diameter at this point.
    fn filament_area(&self) -> f32 {
        self.m_filpar[0].filament_area
    }

    /// WipeTower2.hpp:363
    fn is_first_layer(&self) -> bool {
        self.m_first_layer_idx == Some(self.m_layer_info)
    }

    /// WipeTower2.hpp:366: the pitch of the purge rows of `toolchange_wipe`.
    fn wipe_row_spacing(&self, first_layer: bool) -> f32 {
        (if first_layer { self.m_extra_flow } else { self.m_extra_spacing_wipe }) * self.m_perimeter_width
    }

    /// WipeTower2.hpp:367
    fn wipe_line_width(&self) -> f32 {
        self.m_perimeter_width * self.m_extra_flow
    }

    /// WipeTower2.hpp:370: whether `toolchange_unload` rams this (old) tool out.
    fn tool_ramming_enabled(&self, tool: usize) -> bool {
        (self.m_semm && self.m_enable_filament_ramming) || self.m_filpar[tool].multitool_ramming
    }

    /// WipeTower2.hpp:374: whether the wipe restarts at the box boundary on a fresh row below the quantized ram band after
    /// ramming this (old) tool out (multi-tool gap wall; SEMM keeps the stock continue-from-ram-end behavior).
    fn boundary_wipe_start_enabled(&self, tool: usize) -> bool {
        self.tool_ramming_enabled(tool) && !self.m_semm && self.m_use_gap_wall
    }

    /// WipeTower2.hpp:378-381. With a boundary wipe start the wipe begins on a fresh row below the quantized ram band. Y
    /// offset from the box start to that first wipe row.
    fn wipe_start_offset_after_ram(&self, ramming_depth: f32, first_layer: bool) -> f32 {
        ramming_depth + self.wipe_row_spacing(first_layer) - (self.m_perimeter_width + self.wipe_line_width()) / 2.
    }

    /// WipeTower2.hpp:388-394: tower-local entry position of a toolchange whose box starts `depth_traversed` into the layer:
    /// the box corner, moved down to the first wipe row when the plan gives it a boundary wipe start (`ramming_depth` > 0 iff
    /// the unload rams). `tool_change` enters here and `compute_wall_skip_points` cuts the wall gap here, so the routed
    /// entry, the gap and the wipe scrub all share one opening.
    fn toolchange_entry_pos(&self, depth_traversed: f32, ramming_depth: f32, first_layer: bool) -> Vec2f {
        let half_width = self.m_perimeter_width / 2.;
        let mut pos = Vec2f::new(half_width, half_width + depth_traversed);
        if !self.m_semm && self.m_use_gap_wall && ramming_depth > 0. {
            pos.y += self.wipe_start_offset_after_ram(ramming_depth, first_layer);
        }
        pos
    }

    /// WipeTower2.hpp:397-402: the flow that gives the required line width for the given layer height.
    fn extrusion_flow(&self, layer_height: f32) -> f32 {
        if layer_height < 0. {
            return self.m_extrusion_flow;
        }
        layer_height * (-layer_height).mul_add(SQUISH, self.m_perimeter_width) / self.filament_area()
    }

    pub fn get_depth(&self) -> f32 {
        self.m_wipe_tower_depth
    }
    pub fn get_brim_width(&self) -> f32 {
        self.m_wipe_tower_brim_width_real
    }
    pub fn get_wipe_tower_height(&self) -> f32 {
        self.m_wipe_tower_height
    }
    pub fn get_rib_offset(&self) -> Vec2f {
        self.m_rib_offset
    }
    pub fn get_rib_width(&self) -> f32 {
        self.m_rib_width
    }
    pub fn get_rib_length(&self) -> f32 {
        self.m_rib_length
    }
    pub fn width(&self) -> f32 {
        self.m_wipe_tower_width
    }
    pub fn layer_finished(&self) -> bool {
        self.m_current_layer_finished
    }
    pub fn get_used_filament(&self) -> Vec<f32> {
        self.m_used_filament_length.clone()
    }
    pub fn get_number_of_toolchanges(&self) -> i32 {
        self.m_num_tool_changes as i32
    }

    /// WipeTower2.hpp:101-107: the outline of the first layer with its brim, in the tower's own frame.
    pub fn get_bbx(&self) -> BoundingBoxf {
        self.m_first_layer_bbx.unwrap_or_else(|| {
            // Fallback: nominal rectangle (used if generate() hasn't run yet)
            let brim = self.m_wipe_tower_brim_width_real as f64;
            BoundingBoxf::new_from_points(
                Vec2d::new(-brim, -brim),
                Vec2d::new(self.m_wipe_tower_width as f64 + brim, self.m_wipe_tower_depth as f64 + brim),
            )
        })
    }

    /// WipeTower2.hpp:115-150: switches to the next layer.
    pub fn set_layer(&mut self, print_z: f32, layer_height: f32) {
        self.m_z_pos = print_z;
        self.m_layer_height = layer_height;
        self.m_depth_traversed = 0.;
        self.m_current_layer_finished = false;
        self.m_prev_layer_had_interface = self.m_current_layer_has_interface;

        // Advance m_layer_info iterator, making sure we got it right
        while self.m_layer_info + 1 < self.m_plan.len() && self.m_plan[self.m_layer_info].z < print_z - WT_EPSILON {
            self.m_layer_info += 1;
        }
        self.m_current_layer_has_interface = self.m_plan.get(self.m_layer_info).is_some_and(|layer| layer.toolchanges_depth() > WT_EPSILON);

        if self.is_first_layer() {
            self.m_num_layer_changes = 0;
            self.m_num_tool_changes = 0;
        } else {
            self.m_num_layer_changes += 1;
        }

        // Calculate extrusion flow from desired line width, nozzle diameter, filament diameter and layer_height:
        self.m_extrusion_flow = self.extrusion_flow(layer_height);
    }

    /// `*m_layer_info`
    fn layer_info(&self) -> &WipeTowerInfo {
        &self.m_plan[self.m_layer_info]
    }

    /// The writer every function begins with: `WipeTowerWriter2 writer(...); writer.set_extrusion_flow(m_extrusion_flow)
    /// .set_z(m_z_pos).set_initial_tool(m_current_tool)`.
    fn new_writer(&self) -> WipeTowerWriter2 {
        let mut writer = WipeTowerWriter2::new(self.m_layer_height, self.m_perimeter_width, self.m_gcode_flavor, &self.m_filpar);
        writer.set_extrusion_flow(self.m_extrusion_flow).set_z(self.m_z_pos).set_initial_tool(self.m_current_tool);
        writer
    }

    /// The current tool's part of the used filament grows by what the writer extruded.
    fn count_used_filament(&mut self, writer: &mut WipeTowerWriter2) {
        if let Some(length) = self.m_used_filament_length.get_mut(self.m_current_tool) {
            *length += writer.get_and_reset_used_filament_length();
        }
    }

    /// WipeTower2.cpp:1000-1028
    fn construct_tcr(&self, writer: &WipeTowerWriter2, priming: bool, old_tool: usize, is_finish: bool, is_contact: bool) -> ToolChangeResult {
        let start_pos = writer.start_pos_rotated();
        ToolChangeResult {
            priming,
            initial_tool: old_tool as i32,
            new_tool: self.m_current_tool as i32,
            print_z: self.m_z_pos,
            layer_height: self.m_layer_height,
            elapsed_time: writer.elapsed_time(),
            start_pos,
            end_pos: if priming { writer.pos() } else { writer.pos_rotated() },
            gcode: writer.gcode().to_string(),
            extrusions: writer.extrusions().to_vec(),
            wipe_path: writer.wipe_path().to_vec(),
            is_finish_first: is_finish,
            is_contact,
            // ORCA: Always initialize the tool_change_start_pos with a valid position
            tool_change_start_pos: start_pos,
            ..Default::default()
        }
    }

    /// WipeTower2.cpp:1254-1360: the G-code to prime the nozzles at the front edge of the print bed.
    pub fn prime(&mut self, initial_layer_print_height: f32, tools: &[u32]) -> Vec<ToolChangeResult> {
        self.set_layer(initial_layer_print_height, initial_layer_print_height);
        self.m_current_tool = tools[0] as usize;

        let pw = self.m_perimeter_width;
        let prime_section_width = cpp_min(0.9 * self.m_bed_width / tools.len() as f32, 60.);
        let mut cleaning_box = BoxCoordinates::from_pos(Vec2f::new(0.02 * self.m_bed_width, 0.01 + pw / 2.), prime_section_width, 100.);
        if self.m_bed_shape == BedShape::Circular {
            cleaning_box = BoxCoordinates::from_pos(Vec2f::zero(), prime_section_width, 100.);
            let total_width_half = tools.len() as f32 * prime_section_width / 2.;
            let half_bed = self.m_bed_width / 2.;
            let reach = 1.05 * total_width_half;
            cleaning_box.translate(Vec2f::new(-total_width_half, -cpp_max(0., half_bed * half_bed - reach * reach).sqrt()));
        } else {
            cleaning_box.translate(self.m_bed_bottom_left);
        }

        let mut results: Vec<ToolChangeResult> = Vec::new();

        // Iterate over all priming toolchanges and push respective ToolChangeResults into results vector.
        for (idx_tool, &tool) in tools.iter().enumerate() {
            let tool = tool as usize;
            let old_tool = self.m_current_tool;

            let mut writer = self.new_writer();

            // This is the first toolchange - initiate priming
            if idx_tool == 0 {
                writer
                    .append(";--------------------\n; CP PRIMING START\n")
                    .append(";--------------------\n")
                    .speed_override_backup()
                    .speed_override(100)
                    .set_initial_position(Vec2f::zero(), 0., 0., 0.) // Always move to the starting position
                    .travel_to(cleaning_box.ld, 7200.);
                if self.m_set_extruder_trimpot {
                    writer.set_extruder_trimpot(750); // Increase the extruder driver current to allow fast ramming.
                }
            } else {
                writer.set_initial_position(results[results.len() - 1].end_pos, 0., 0., 0.);
            }

            self.m_left_to_right = true;
            // Select the tool, set a speed override for soluble and flex materials.
            self.toolchange_change(&mut writer, tool, self.m_filpar[tool].first_layer_temperature, false);
            self.toolchange_load(&mut writer, &cleaning_box); // Prime the tool.
            if idx_tool + 1 == tools.len() {
                // Last tool should not be unloaded, but it should be wiped enough to become of a pure color.
                let wipe_volume = if idx_tool == 0 { 0. } else { self.wipe_volumes[tools[idx_tool - 1] as usize][tool] };
                self.toolchange_wipe(&mut writer, &cleaning_box, wipe_volume, false, true, false);
            } else {
                // Ram the hot material out of the melt zone, retract the filament into the cooling tubes and let it cool.
                self.toolchange_wipe(&mut writer, &cleaning_box, 20., false, true, false);
                let mut b = cleaning_box;
                b.translate(Vec2f::new(0., writer.y() - cleaning_box.ld.y + pw));
                let old_temperature = self.m_filpar[self.m_current_tool].first_layer_temperature;
                let new_temperature = self.m_filpar[tools[idx_tool + 1] as usize].first_layer_temperature;
                self.toolchange_unload(&mut writer, &b, old_temperature, new_temperature);
                cleaning_box.translate(Vec2f::new(prime_section_width, 0.));
                writer.travel_to(cleaning_box.ld, 7200.);
            }
            self.m_num_tool_changes += 1;

            // Ask our writer about how much material was consumed:
            self.count_used_filament(&mut writer);

            // This is the last priming toolchange - finish priming
            if idx_tool + 1 == tools.len() {
                // Reset the extruder current to a normal value.
                if self.m_set_extruder_trimpot {
                    writer.set_extruder_trimpot(550);
                }
                writer
                    .speed_override_restore()
                    .feedrate(self.m_travel_speed * 60.)
                    .flush_planner_queue()
                    .reset_extruder()
                    .append("; CP PRIMING END\n;------------------\n\n\n");
            }

            results.push(self.construct_tcr(&writer, true, old_tool, true, false));
        }

        // If the priming is turned off in config, the temperature changing commands will not actually appear in the output
        // gcode - we should not remember emitting them (we will output them twice in the worst case)
        self.m_old_temperature = -1;

        results
    }

    /// The temperature of a filament on the current layer.
    fn layer_temperature(&self, tool: usize) -> i32 {
        if self.is_first_layer() {
            self.m_filpar[tool].first_layer_temperature
        } else {
            self.m_filpar[tool].temperature
        }
    }

    /// WipeTower2.cpp:1362-1461. `None` is the last change, which only unloads the filament.
    pub fn tool_change(&mut self, tool: Option<usize>) -> ToolChangeResult {
        let old_tool = self.m_current_tool;
        let pw = self.m_perimeter_width;
        let interface_layer = self.m_enable_tower_interface_features && self.m_current_layer_has_interface;

        // Finds this toolchange info
        let planned = tool.and_then(|tool| self.layer_info().tool_changes.iter().find(|b| b.new_tool == tool)).copied();
        let mut wipe_volume = planned.map_or(0., |b| b.wipe_volume);
        let wipe_area = planned.map_or(0., |b| b.required_depth);
        let ramming_depth = planned.map_or(0., |b| b.ramming_depth);
        if let Some(par) = tool.filter(|_| interface_layer).and_then(|tool| self.m_filpar.get(tool)) {
            let extra_purge_length = par.tower_interface_purge_length;
            if extra_purge_length > 0. {
                wipe_volume = extra_purge_length.mul_add(par.filament_area, wipe_volume);
            }
        }

        let cleaning_box = BoxCoordinates::from_pos(
            Vec2f::new(pw / 2., pw / 2.),
            self.m_wipe_tower_width - pw,
            if tool.is_some() { wipe_area + self.m_depth_traversed - 0.5 * pw } else { self.m_wipe_tower_depth - pw },
        );

        let mut writer = self.new_writer();
        writer.set_y_shift(self.m_y_shift).append(";--------------------\n; CP TOOLCHANGE START\n");

        if let Some(tool) = tool {
            writer.comment_with_value(" toolchange #", self.m_num_tool_changes as i32 + 1); // the number is zero-based
            let old_material = self.m_filpar.get(self.m_current_tool).map_or("(NONE)", |par| par.material.as_str());
            writer.append(&format!("; material : {} -> {}\n", old_material, self.m_filpar[tool].material)).append(";--------------------\n");
            writer.append(&format!(";{}\n", tag(ETags::WipeTowerStart)));
        }

        writer.speed_override_backup();
        writer.speed_override(100);

        // On a boundary wipe start this enters at the wall gap on the first wipe row; toolchange_unload() then climbs back up
        // to the ram band along the box interior.
        let initial_position = self.toolchange_entry_pos(self.m_depth_traversed, ramming_depth, self.is_first_layer());
        writer.set_initial_position(initial_position, self.m_wipe_tower_width, self.m_wipe_tower_depth, self.m_internal_rotation);

        // Increase the extruder driver current to allow fast ramming.
        if self.m_set_extruder_trimpot {
            writer.set_extruder_trimpot(750);
        }

        // Ram the hot material out of the melt zone, retract the filament into the cooling tubes and let it cool.
        if let Some(tool) = tool {
            // This is not the last change.
            // Without a ram — or with the boundary wipe start, where the ram band is quantized to whole rows — the box is
            // planned as whole wipe rows; the wipe then fills it completely so adjacent purge blocks stay contiguous. Uses
            // the old tool (m_current_tool before toolchange_change).
            let fill_box = !self.tool_ramming_enabled(self.m_current_tool) || self.boundary_wipe_start_enabled(self.m_current_tool);
            let new_tool_temp = self.layer_temperature(tool);
            let old_tool_temp = self.layer_temperature(self.m_current_tool);
            self.toolchange_unload(&mut writer, &cleaning_box, old_tool_temp, new_tool_temp);
            // Wait-at-tower target: the interface temp when an interface boost applies on this layer, otherwise the print temp
            // (nozzle_temperature == 0 means "use the first layer temp").
            let interface_temp = self.m_filpar[tool].interface_print_temperature;
            let wait_for_temp = if interface_layer && interface_temp > 0 {
                interface_temp
            } else if self.is_first_layer() || self.m_filpar[tool].temperature == 0 {
                self.m_filpar[tool].first_layer_temperature
            } else {
                self.m_filpar[tool].temperature
            };
            // Change the tool, set a speed override for soluble and flex materials.
            self.toolchange_change(&mut writer, tool, wait_for_temp, true);
            self.toolchange_load(&mut writer, &cleaning_box);
            writer.travel(writer.x(), writer.y() - pw, 0.); // cooling and loading were done a bit down the road
            let base_temp = new_tool_temp;
            let interface_differs = interface_layer && interface_temp > 0 && interface_temp != base_temp;
            let sync = self.m_gcode_flavor != GCodeFlavor::GcfKlipper;
            if interface_layer {
                // With wait-for-temp-on-wipe-tower the toolchange already blocked for the interface temp.
                if interface_differs && !self.m_wait_for_temp_on_wipe_tower {
                    writer.set_extruder_temp(interface_temp, true, "", true);
                }
                if self.m_enable_tower_interface_cooldown_during_tower && interface_differs {
                    writer.set_extruder_temp(base_temp, false, "", sync); // a cooldown back to base isn't timing-critical
                }
                let pre_dist = self.m_filpar[tool].tower_interface_pre_extrusion_dist;
                let pre_len = self.m_filpar[tool].tower_interface_pre_extrusion_length;
                if pre_dist > 0. && pre_len > 0. {
                    let target_x = cpp_max(cleaning_box.ld.x, cpp_min(cleaning_box.rd.x, writer.x() + pre_dist));
                    writer.extrude_explicit(target_x, writer.y(), pre_len, 600., false, true);
                }
            }
            // Wipe the newly loaded filament until the end of the assigned wipe area.
            self.toolchange_wipe(&mut writer, &cleaning_box, wipe_volume, interface_layer, false, fill_box);
            if interface_differs && !self.m_enable_tower_interface_cooldown_during_tower {
                writer.set_extruder_temp(base_temp, false, "", sync); // on Klipper M400 would stall the head over the tower
            }
            writer.append(&format!(";{}\n", tag(ETags::WipeTowerEnd)));
            self.m_num_tool_changes += 1;
        } else {
            let temperature = self.m_filpar[self.m_current_tool].temperature;
            self.toolchange_unload(&mut writer, &cleaning_box, temperature, temperature);
        }

        self.m_depth_traversed += wipe_area;

        if self.m_set_extruder_trimpot {
            writer.set_extruder_trimpot(550); // Reset the extruder current to a normal value.
        }
        writer.speed_override_restore();
        writer
            .feedrate(self.m_travel_speed * 60.)
            .flush_planner_queue()
            .reset_extruder()
            .append("; CP TOOLCHANGE END\n;------------------\n\n\n");

        // Ask our writer about how much material was consumed:
        self.count_used_filament(&mut writer);

        self.construct_tcr(&writer, false, old_tool, false, interface_layer)
    }

    /// WipeTower2.cpp:1465-1726: rams the hot material out of the melt zone, retracts the filament into the cooling tubes
    /// and lets it cool.
    fn toolchange_unload(&mut self, writer: &mut WipeTowerWriter2, cleaning_box: &BoxCoordinates, old_temperature: i32, new_temperature: i32) {
        let pw = self.m_perimeter_width;
        let par = self.m_filpar[self.m_current_tool].clone();
        let xl = cleaning_box.ld.x + pw;
        let xr = cleaning_box.rd.x - pw;

        let line_width = pw * par.ramming_line_width_multiplicator; // desired ramming line thickness
        let y_step = line_width * par.ramming_step_multiplicator * self.m_extra_spacing_ramming; // spacing between lines in mm

        let ramming_start_pos = Vec2f::new(xl, cleaning_box.ld.y + self.m_depth_traversed + y_step / 2.);

        writer.append("; CP TOOLCHANGE UNLOAD\n").change_analyzer_line_width(line_width);

        let mut i = 0; // iterates through ramming_speed
        self.m_left_to_right = true; // current direction of ramming
        let mut remaining = xr - xl; // keeps track of distance to the next turnaround
        let mut e_done = 0_f32; // measures E move done from each segment

        let do_ramming = self.tool_ramming_enabled(self.m_current_tool);
        let cold_ramming = self.m_is_mk4mmu3;
        // Orca: see set_toolchange() — quantized ram band + wipe restart at the boundary.
        let boundary_wipe_start = self.boundary_wipe_start_enabled(self.m_current_tool);
        let mut planned_ramming_depth = 0.;
        if let Some(layer) = self.m_plan.get(self.m_layer_info).filter(|_| boundary_wipe_start) {
            if let Some(tch) = layer.tool_changes.iter().find(|tch| tch.old_tool == self.m_current_tool) {
                planned_ramming_depth = tch.ramming_depth;
            }
        }

        if do_ramming {
            if boundary_wipe_start {
                // The entry sits at the wall gap on the first wipe row past the reserved ram band; step inward first, then
                // move to the band clear of the wall.
                writer.travel(ramming_start_pos.x, writer.y(), 0.);
            }
            writer.travel_to(ramming_start_pos, 0.); // move to starting position
            if !self.m_is_mk4mmu3 {
                writer.disable_linear_advance();
            }
            if cold_ramming {
                writer.set_extruder_temp(old_temperature - 20, false, "", true);
            }
        } else {
            writer.set_position(ramming_start_pos);
        }

        // if the ending point of the ram would end up in mid air, align it with the end of the wipe tower:
        // (with a boundary wipe start the band is quantized to whole rows below, so no phase alignment is needed)
        let layer = self.m_layer_info;
        if do_ramming && !boundary_wipe_start && layer > 0 && layer < self.m_plan.len() && (layer != 1 || !self.m_adhesion) {
            // this is y of the center of previous sparse infill border
            let sparse_beginning_y = self.m_plan[layer - 1].toolchanges_depth() + pw;

            let mut sum_of_depths = 0_f32;
            for tch in &self.m_plan[layer].tool_changes {
                // let's find this toolchange
                if tch.old_tool == self.m_current_tool {
                    sum_of_depths += tch.ramming_depth;
                    let mut ramming_end_y = sum_of_depths;
                    ramming_end_y -= (y_step / self.m_extra_spacing_ramming - pw) / 2.; // center of final ramming line

                    if ramming_end_y > sparse_beginning_y + 0.5 * pw {
                        writer.extrude(xl + tch.first_wipe_line - pw, writer.y(), 0.);
                        remaining -= tch.first_wipe_line - pw;
                    }
                    break;
                }
                sum_of_depths += tch.required_depth;
            }
        }

        if self.m_is_mk4mmu3 {
            writer.switch_filament_monitoring(false);
            writer.wait(1.5);
        }

        // now the ramming itself:
        while do_ramming && i < par.ramming_speed.len() {
            // The time step is different for SEMM ramming and the MM ramming. See comments in set_extruder() for details.
            let time_step = if self.m_semm { 0.25 } else { par.multitool_ramming_time };

            let x = volume_to_length(par.ramming_speed[i] * time_step, line_width, self.m_layer_height);
            let e = par.ramming_speed[i] * time_step / self.filament_area(); // transform volume per sec to E move;
            let dist = cpp_min(x - e_done, remaining); // distance to travel for either the next time_step, or to the next turnaround
            let actual_time = dist / x * time_step;
            let direction = if self.m_left_to_right { 1. } else { -1. };
            writer.ram(writer.x(), writer.x() + direction * dist, 0., 0., e * (dist / x), dist / (actual_time / 60.));
            remaining -= dist;

            if remaining < WT_EPSILON {
                // we reached a turning point
                writer.travel(writer.x(), writer.y() + y_step, 7200.);
                self.m_left_to_right = !self.m_left_to_right;
                remaining = xr - xl;
            }
            e_done += dist; // subtract what was actually done
            if e_done > x - WT_EPSILON {
                // current segment finished
                i += 1;
                e_done = 0.;
            }
        }

        // Orca: quantize the ram band up to the whole reserved rows (BBL quantizes the old-tool purge the same way) so no
        // unprinted void is left between the band and the wipe restarting at the boundary below it.
        if planned_ramming_depth > 0. {
            let reserved_rows = ((planned_ramming_depth / y_step).round() as i32).max(1);
            let last_row_y = ((reserved_rows - 1) as f32).mul_add(y_step, ramming_start_pos.y);
            // Same bead model as the ramming segments above: E per mm of ram line.
            let e_per_mm = 1. / (volume_to_length(1., line_width, self.m_layer_height) * self.filament_area());
            let fill_feed = par.ramming_speed.last().map_or(3000., |&speed| 60. * volume_to_length(speed, line_width, self.m_layer_height));
            loop {
                let target_x = if self.m_left_to_right { xr } else { xl };
                if (target_x - writer.x()).abs() > WT_EPSILON {
                    writer.ram(writer.x(), target_x, 0., 0., e_per_mm * (target_x - writer.x()).abs(), fill_feed);
                }
                if writer.y() + 0.5 * y_step > last_row_y {
                    break;
                }
                writer.travel(writer.x(), writer.y() + y_step, 7200.);
                self.m_left_to_right = !self.m_left_to_right;
            }
        }

        let end_of_ramming = writer.pos();
        writer.change_analyzer_line_width(pw); // so the next lines are not affected by ramming_line_width_multiplier

        // Retraction:
        if self.m_enable_filament_ramming {
            writer.append("; Ramming start\n");
        }

        if self.m_enable_filament_ramming && self.m_semm && (self.m_cooling_tube_retraction != 0. || self.m_cooling_tube_length != 0.) {
            writer.append("; Retract(unload)\n");
            // the 15mm is reserved for the first part after ramming
            let total_retraction_distance = self.m_cooling_tube_retraction + self.m_cooling_tube_length / 2. - 15.;
            writer
                .suppress_preview()
                .retract(15., par.unloading_speed_start * 60.) // feedrate 5000mm/min = 83mm/s
                .retract(0.70 * total_retraction_distance, 1.0 * par.unloading_speed * 60.)
                .retract(0.20 * total_retraction_distance, 0.5 * par.unloading_speed * 60.)
                .retract(0.10 * total_retraction_distance, 0.3 * par.unloading_speed * 60.)
                .resume_preview();
        }

        let number_of_cooling_moves = par.cooling_moves;
        let cooling_will_happen = self.m_enable_filament_ramming && self.m_semm && number_of_cooling_moves > 0 && self.m_cooling_tube_length != 0.;
        let mut change_temp_later = false;

        // Wipe tower should only change temperature with single extruder MM. Otherwise, all temperatures should be already set
        // and there is no need to change anything. Also, the temperature could be changed for wrong extruder.
        if self.m_semm && new_temperature != 0 && (new_temperature != self.m_old_temperature || self.is_first_layer() || cold_ramming) {
            // Set the extruder temperature, but don't wait. If the required temperature is the same as last time, don't emit the
            // M104 again (if user adjusted the value, it would be reset). However, always change temperatures on the first
            // layer (this is to avoid issues with priming lines turned off).
            if cold_ramming && cooling_will_happen {
                change_temp_later = true;
            } else {
                writer.set_extruder_temp(new_temperature, false, "", true);
            }
            self.m_old_temperature = new_temperature;
        }

        // Cooling:
        if cooling_will_happen {
            writer.append("; Cooling\n");
            let initial_speed = par.cooling_initial_speed;
            let final_speed = par.cooling_final_speed;

            let speed_inc = (final_speed - initial_speed) / (2. * number_of_cooling_moves as f32 - 1.);

            if self.m_is_mk4mmu3 {
                writer.disable_linear_advance();
            }

            let (x, y) = (writer.x(), writer.y() + y_step);
            writer.suppress_preview().travel(x, y, 0.);
            let old_x = writer.x();
            let turning_point = if xr - old_x > old_x - xl { xr } else { xl };
            let stamping_dist_e = par.filament_stamping_distance + self.m_cooling_tube_length / 2.;

            for i in 0..number_of_cooling_moves {
                // Stamping - happens after every cooling move except for the last one.
                if i > 0 && par.filament_stamping_distance != 0. {
                    // Stamping turning point shall be no farther than 20mm from the current nozzle position:
                    let toward = old_x + 20. * if turning_point - old_x > 0. { 1. } else { -1. };
                    let stamping_turning_point = if toward < xl {
                        xl
                    } else if xr < toward {
                        xr
                    } else {
                        toward
                    };

                    // Only last 5mm will be done with the fast x travel. The point is to spread possible blobs along the whole
                    // wipe tower.
                    if stamping_dist_e > 5. {
                        let cent = writer.x();
                        writer.load_move_x_advanced(stamping_turning_point, stamping_dist_e - 5., par.filament_stamping_loading_speed, 200.);
                        writer.load_move_x_advanced(cent, 5., par.filament_stamping_loading_speed, self.m_travel_speed);
                        writer.travel(cent, writer.y(), 0.);
                    } else {
                        writer.load_move_x_advanced_there_and_back(
                            stamping_turning_point,
                            stamping_dist_e,
                            par.filament_stamping_loading_speed,
                            self.m_travel_speed,
                        );
                    }

                    // Retract while the print head is stationary, so if there is a blob, it is not dragged along.
                    writer.retract(stamping_dist_e, par.unloading_speed * 60.);
                }

                if i == number_of_cooling_moves - 1 && change_temp_later {
                    // If cold_ramming, the temperature change should be done before the last cooling move.
                    writer.set_extruder_temp(new_temperature, false, "", true);
                }

                let mut speed = (speed_inc * 2.).mul_add(i as f32, initial_speed);
                writer.load_move_x_advanced(turning_point, self.m_cooling_tube_length, speed, 50.);
                speed += speed_inc;
                writer.load_move_x_advanced(old_x, -self.m_cooling_tube_length, speed, 50.);
            }
        }

        if self.m_enable_filament_ramming && self.m_semm {
            writer.append("; Cooling park\n");
            // let's wait is necessary:
            writer.wait(par.delay);
            // we should be at the beginning of the cooling tube again - let's move to parking position:
            let e = -self.m_cooling_tube_length / 2. + self.m_parking_pos_retraction - self.m_cooling_tube_retraction;
            if e != 0. {
                writer.retract(e, 2000.);
            }
        }

        if self.m_enable_filament_ramming {
            writer.append("; Ramming end\n");
        }

        // this is to align ramming and future wiping extrusions, so the future y-steps can be uniform from the start:
        // the perimeter_width will later be subtracted, it is there to not load while moving over just extruded material
        let pos = Vec2f::new(end_of_ramming.x, end_of_ramming.y + (y_step / self.m_extra_spacing_ramming - pw) / 2. + pw);
        let first_row = |ramming_depth: f32| {
            cleaning_box.ld.y + self.m_depth_traversed + self.wipe_start_offset_after_ram(ramming_depth, self.is_first_layer()) + pw
        };
        if planned_ramming_depth > 0. {
            // Orca: restart the wipe at the left-edge boundary on a fresh row below the quantized ram band so the entry scrub
            // always runs at the wall gap (BBL keeps CP_TOOLCHANGE_WIPE starting at a box corner the same way). Same lattice
            // formula as the no-ram branch below, offset by the ram band.
            writer.travel(ramming_start_pos.x, first_row(planned_ramming_depth), 2400.);
            self.m_left_to_right = true;
        } else if do_ramming {
            writer.travel_to(pos, 2400.);
        } else {
            // Orca: with no ram printed there is no ramming geometry to align with. Start the first wipe row so the purge row
            // lattice continues across the block boundary (previous box's last row top edge sits at its box top): with the
            // planned depth of rows * dy, the last row's top edge then lands exactly on this box's top and no blank band is
            // left between adjacent purge blocks.
            writer.set_position(Vec2f::new(end_of_ramming.x, first_row(0.)));
        }

        // Sync even on Klipper: [change_filament_gcode] and Tn must not run while the unload is still queued.
        writer.resume_preview().append(flush_planner_queue_command(self.m_gcode_flavor));
    }

    /// `G1 X.. Y..` to a place that the G-code must keep, even if it thought it is the same as before.
    fn append_never_skipped_move(&self, writer: &mut WipeTowerWriter2, pos: Vec2f) {
        writer
            .feedrate(self.m_travel_speed * 60.) // see https://github.com/prusa3d/PrusaSlicer/issues/5483
            .append(&format!(
                "G1 X{} Y{}{}\n",
                float_to_string_decimal_point(pos.x as f64, -1),
                float_to_string_decimal_point(pos.y as f64, -1),
                never_skip_tag()
            ));
    }

    /// WipeTower2.cpp:1756-1826: the x beside the tower where the nozzle heats up, if one is on the bed.
    ///
    /// Like the Bambu H2C, park beside the tower for the heat-up so drool lands next to it instead of on its top surface —
    /// nearest x side first, then that side clamped toward the bed edge, then the far side.
    fn park_beside_tower(&self, writer: &WipeTowerWriter2) -> Option<f32> {
        let width = self.m_wipe_tower_width;
        // The rib wall and the stabilization cone bulge past the nominal width rectangle (widest near the bottom), and the
        // first-layer brim is printed around the wall later in the layer — clear the widest of them, not just the rectangle,
        // so the park point and its drool stay off the tower.
        let (mut min_x, mut max_x) = (0_f32, width);
        let layer = self.layer_info();
        if self.m_wall_type == WipeTowerWallType::WtwRib.to_int() {
            let wt_box = BoxCoordinates::from_pos(Vec2f::zero(), width, layer.depth + self.m_perimeter_width);
            let rib_bbox = self.generate_rib_polygon(&wt_box).bounding_box(); // the fillet stays within this bbox
            min_x = cpp_min(min_x, unscaled_f(&rib_bbox.min).x);
            max_x = cpp_max(max_x, unscaled_f(&rib_bbox.max).x);
        } else if self.m_wall_type == WipeTowerWallType::WtwCone.to_int() {
            let support_scale = self.cone_base().1;
            let r = self.cone_radius(if self.m_sparse_layers_skipped { self.m_current_height + layer.height } else { layer.z });
            let w = (layer.depth + self.m_perimeter_width) as f64;
            if r > 0.5 * w + 0.01 {
                // same guard as generate_support_cone_wall
                let bulge = (r.mul_add(r, -(0.25 * w * w)).sqrt() / support_scale) as f32;
                min_x = cpp_min(min_x, width / 2. - bulge);
                max_x = cpp_max(max_x, width / 2. + bulge);
            }
        }
        if self.is_first_layer() {
            let brim = self.wanted_brim_width();
            min_x -= brim;
            max_x += brim;
        }
        const GAP: f32 = 2.;
        const MIN_GAP: f32 = 0.5;
        let on_left = writer.x() < width / 2.;
        let near_x = if on_left { min_x - GAP } else { max_x + GAP };
        let far_x = if on_left { max_x + GAP } else { min_x - GAP };
        // `Eigen::Rotation2Df(float(Geometry::deg2rad(m_wipe_tower_rotation_angle)))`
        let angle = std::f64::consts::PI as f32 * self.m_wipe_tower_rotation_angle / 180.;
        let (sin, cos) = (angle.sin(), angle.cos());
        let park_pt_on_bed = |side_x: f32| {
            let pt = writer.rotated(Vec2f::new(side_x, writer.y())) + self.m_rib_offset;
            let bed_pt = Vec2f::new(pt.y.mul_add(-sin, cos * pt.x), pt.y.mul_add(cos, sin * pt.x)) + self.m_wipe_tower_pos;
            self.m_bed_polygon.contains_point(&new_scale(bed_pt))
        };
        if park_pt_on_bed(near_x) {
            return Some(near_x);
        }
        // The ideal near point hangs off the bed: pull it back to the bed edge as long as that still clears the tower
        // envelope by min_gap (the BBL tower clamps its stop_pos against the bed the same way in append_tcr). Bisection,
        // because with tower rotation and non-rectangular beds the bed edge is not axis-aligned.
        let limit_x = if on_left { min_x - MIN_GAP } else { max_x + MIN_GAP };
        if park_pt_on_bed(limit_x) {
            let (mut on, mut off) = (limit_x, near_x);
            for _ in 0..8 {
                let mid = 0.5 * (on + off);
                if park_pt_on_bed(mid) {
                    on = mid;
                } else {
                    off = mid;
                }
            }
            return Some(on);
        }
        park_pt_on_bed(far_x).then_some(far_x)
    }

    /// WipeTower2.cpp:1729-1857: changes the tool. The G-code of the change is a placeholder that the G-code writer fills in.
    fn toolchange_change(&mut self, writer: &mut WipeTowerWriter2, new_tool: usize, wait_for_temp: i32, wait_beside_tower: bool) {
        // Ask the writer about how much of the old filament we consumed:
        self.count_used_filament(writer);

        // This is where we want to place the custom gcodes. We will use placeholders for this. These will be substituted by the
        // actual gcodes when the gcode is generated.
        // Lift to the layer Z so change_filament_gcode can't hit taller printed parts.
        writer.append("[restore_layer_z_before_toolchange]\n");
        writer.append("[change_filament_gcode]\n");

        if self.m_is_mk4mmu3 {
            writer.switch_filament_monitoring(true);
        }

        let wait_for_temp_here = self.m_wait_for_temp_on_wipe_tower && wait_for_temp > 0;

        // The Tn above was issued without a blocking temperature wait (GCode::set_extruder only raises the target, ahead of the
        // Tn); block here, before the deretraction below, which must not extrude on a cold nozzle. Raw pre-rotated moves (see
        // the repositioning move below) keep the writer's tracked position at the tower entry.
        if wait_for_temp_here && wait_beside_tower {
            if let Some(park_x) = self.park_beside_tower(writer) {
                let stop = writer.rotated(Vec2f::new(park_x, writer.y()));
                self.append_never_skipped_move(writer, stop);
            }
            writer.set_extruder_temp(wait_for_temp, true, wait_for_temp_tag(), true);
        }

        // Travel to where we assume we are. Custom toolchange or some special T code handling (parking extruder etc) gcode could
        // have left the extruder somewhere, we cannot just start extruding. We should also inform the postprocessor that we
        // absolutely want to have this in the gcode, even if it thought it is the same as before.
        let current_pos = writer.pos_rotated();
        self.append_never_skipped_move(writer, current_pos);

        // Priming has no tower to park beside — wait right at the priming line instead.
        if wait_for_temp_here && !wait_beside_tower {
            writer.set_extruder_temp(wait_for_temp, true, wait_for_temp_tag(), true);
        }

        writer.append("[deretraction_from_wipe_tower_generator]\n");

        // The toolchange Tn command will be inserted later, only in case that the user does not provide a custom toolchange
        // gcode.
        writer.set_tool(new_tool); // This outputs nothing, the writer just needs to know the tool has changed.

        writer.flush_planner_queue();
        self.m_current_tool = new_tool;
    }

    /// WipeTower2.cpp:1859-1889
    fn toolchange_load(&mut self, writer: &mut WipeTowerWriter2, cleaning_box: &BoxCoordinates) {
        if self.m_semm && self.m_enable_filament_ramming && (self.m_parking_pos_retraction != 0. || self.m_extra_loading_move != 0.) {
            let pw = self.m_perimeter_width;
            let par = &self.m_filpar[self.m_current_tool];
            let xl = pw.mul_add(0.75, cleaning_box.ld.x);
            let xr = (-pw).mul_add(0.75, cleaning_box.rd.x);
            let oldx = writer.x(); // the nozzle is in place to do the first wiping moves, we will remember the position

            // Load the filament while moving left / right, so the excess material will not create a blob at a single position.
            let turning_point = if oldx - xl < xr - oldx { xr } else { xl };
            let edist = self.m_parking_pos_retraction + self.m_extra_loading_move;

            writer
                .append("; CP TOOLCHANGE LOAD\n")
                .suppress_preview()
                .load(0.2 * edist, 60. * par.loading_speed_start)
                .load_move_x_advanced(turning_point, 0.7 * edist, par.loading_speed, 50.) // Fast phase
                .load_move_x_advanced(oldx, 0.1 * edist, 0.1 * par.loading_speed, 50.); // Super slow
            writer
                .travel(oldx, writer.y(), 0.) // in case last move was shortened to limit x feedrate
                .resume_preview();

            // Reset the extruder current to the normal value.
            if self.m_set_extruder_trimpot {
                writer.set_extruder_trimpot(550);
            }
        }
    }

    /// WipeTower2.cpp:1922 and 2015: if spare layers are excluded and one or less toolchange has been done, it must be still
    /// the first layer, too. So slow down.
    fn prints_as_first_layer(&self) -> bool {
        self.is_first_layer() || (self.m_num_tool_changes <= 1 && self.m_sparse_layers_skipped)
    }

    /// WipeTower2.cpp:1945-1967: irons the first few mm of the purge, then drags the retracted nozzle back out through the
    /// wall gap and scrubs it with a dry spiral centred on the entry point so the toolchange start blob is not left on the
    /// wall.
    fn iron_wipe_start(&self, writer: &mut WipeTowerWriter2, xr: f32, wipe_speed: f32) {
        let par = &self.m_filpar[self.m_current_tool];
        let mut ironing_length = 3.;
        if xr - writer.x() < ironing_length {
            ironing_length = cpp_max(xr - writer.x(), 0.);
        }
        let retract_length = par.retract_length;
        let retract_speed = par.retract_speed * 60.;
        writer.extrude(writer.x() + ironing_length, writer.y(), wipe_speed);
        writer.retract(retract_length, retract_speed);
        writer.travel((-1.5_f32).mul_add(ironing_length, writer.x()), writer.y(), 600.);
        writer.travel(writer.x() + 0.5 * ironing_length, writer.y(), 240.);
        let iron_end = Vec2f::new(writer.x() + ironing_length, writer.y());
        writer.spiral_flat_ironing(writer.pos(), par.tower_ironing_area, self.m_perimeter_width, FLAT_IRON_SPEED);
        writer.travel_to(iron_end, wipe_speed);
        writer.retract(-retract_length, retract_speed);
    }

    /// WipeTower2.cpp:1892-2000: wipes the newly loaded filament until the end of the assigned wipe area.
    fn toolchange_wipe(
        &mut self,
        writer: &mut WipeTowerWriter2,
        cleaning_box: &BoxCoordinates,
        wipe_volume: f32,
        interface_layer: bool,
        priming: bool,
        fill_box: bool,
    ) {
        let pw = self.m_perimeter_width;
        writer.append("; CP TOOLCHANGE WIPE\n");
        let xl = cleaning_box.ld.x;
        let xr = cleaning_box.rd.x;

        writer.set_extrusion_flow(self.m_extrusion_flow * self.m_extra_flow);
        let line_width = self.wipe_line_width();
        writer.change_analyzer_line_width(line_width);

        // Variables x_to_wipe and traversed_x are here to be able to make sure it always wipes at least the ordered volume,
        // even if it means violating the box. This can later be removed and simply wipe until the end of the assigned area.
        let mut x_to_wipe = volume_to_length(wipe_volume, pw, self.m_layer_height) / self.m_extra_flow;
        // Don't use the extra spacing for the first layer, but do use the spacing resulting from increased flow.
        let dy = self.wipe_row_spacing(self.is_first_layer());
        // All the calculations in all other places take the spacing into account for all the layers.

        let target_speed = if self.prints_as_first_layer() {
            self.m_first_layer_speed * 60.
        } else {
            cpp_min(self.m_wipe_tower_max_purge_speed * 60., self.m_infill_speed * 60.)
        };
        let mut wipe_speed = 0.33 * target_speed;

        // if there is less than 2.5*line_width to the edge, advance straightaway (there is likely a blob anyway)
        if (if self.m_left_to_right { xr - writer.x() } else { writer.x() - xl }) < 2.5 * line_width {
            writer.travel(if self.m_left_to_right { xr - line_width } else { xl + line_width }, writer.y() + dy, 0.);
            self.m_left_to_right = !self.m_left_to_right;
        }

        // now the wiping itself:
        let mut i = 0;
        loop {
            if i != 0 {
                wipe_speed = if wipe_speed < 0.34 * target_speed {
                    0.375 * target_speed
                } else if (wipe_speed as f64) < 0.377 * target_speed as f64 {
                    0.458 * target_speed
                } else if wipe_speed < 0.46 * target_speed {
                    0.875 * target_speed
                } else {
                    cpp_min(target_speed, wipe_speed + 50.)
                };
            }

            let mut traversed_x = writer.x();

            // BBS gap wall. WT2's entry gap always sits at the left-edge entry point, so only iron when the purge actually
            // starts there heading right (in-place toolchangers do; SEMM ram/cooling moves leave the nozzle mid-box, far from
            // any gap).
            if i == 0 && self.m_use_gap_wall && !interface_layer && !priming && self.m_left_to_right && writer.x() - xl < 2.5 * line_width {
                self.iron_wipe_start(writer, xr, wipe_speed);
            }

            let end_x = if self.m_left_to_right {
                xr - if i % 4 == 0 { 0. } else { 1.5 * line_width }
            } else {
                xl + if i % 4 == 1 { 0. } else { 1.5 * line_width }
            };
            writer.extrude(end_x, writer.y(), wipe_speed);

            if writer.y() + EPSILON as f32 > cleaning_box.lu.y - 0.5 * line_width {
                break; // in case next line would not fit
            }

            traversed_x -= writer.x();
            x_to_wipe -= traversed_x.abs();
            // Orca: with no ram printed the box was planned as whole wipe rows; fill it completely (quantizing the purge up to
            // the planned rows) so the next block can start right above it without a blank band in between.
            if !fill_box && x_to_wipe < WT_EPSILON {
                let x = if self.m_left_to_right { 1.5_f32.mul_add(line_width, xl) } else { (-1.5_f32).mul_add(line_width, xr) };
                writer.travel(x, writer.y(), 7200.);
                break;
            }
            // stepping to the next line:
            let step = match i % 4 {
                0 => -1_f32,
                1 => 1.,
                _ => 0.,
            };
            writer.extrude((step * 1.5).mul_add(line_width, writer.x()), writer.y() + dy, 0.);
            self.m_left_to_right = !self.m_left_to_right;
            i += 1;
        }

        // We may be going back to the model - wipe the nozzle. If this is followed by finish_layer, this wipe path will be
        // overwritten.
        writer.add_wipe_point(writer.pos());
        writer.add_wipe_point(Vec2f::new(writer.x(), writer.y() - dy));
        writer.add_wipe_point(Vec2f::new(if !self.m_left_to_right { self.m_wipe_tower_width } else { 0. }, writer.y() - dy));

        let last_change = self.m_plan.get(self.m_layer_info).and_then(|layer| layer.tool_changes.last());
        if last_change.is_some_and(|tch| tch.new_tool != self.m_current_tool) {
            self.m_left_to_right = !self.m_left_to_right;
        }

        writer.set_extrusion_flow(self.m_extrusion_flow); // Reset the extrusion flow.
        writer.change_analyzer_line_width(pw);
    }

    /// The width of the brim that is asked for, by the height of the tower where the setting is negative.
    fn wanted_brim_width(&self) -> f32 {
        if self.m_wipe_tower_brim_width < 0. {
            WipeTower::get_auto_brim_by_height(self.m_wipe_tower_height)
        } else {
            self.m_wipe_tower_brim_width
        }
    }

    /// `get_wipe_tower_cone_base(m_wipe_tower_width, m_wipe_tower_height, m_wipe_tower_depth, m_wipe_tower_cone_angle)`
    fn cone_base(&self) -> (f64, f64) {
        get_wipe_tower_cone_base(
            self.m_wipe_tower_width as f64,
            self.m_wipe_tower_height as f64,
            self.m_wipe_tower_depth as f64,
            self.m_wipe_tower_cone_angle as f64,
        )
    }

    /// `std::tan(Geometry::deg2rad(m_wipe_tower_cone_angle / 2.f)) * (m_wipe_tower_height - z)`, the tangent of a float
    fn cone_radius(&self, z: f32) -> f64 {
        let half_angle = std::f32::consts::PI * (self.m_wipe_tower_cone_angle / 2.) / 180.;
        half_angle.tan() as f64 * (self.m_wipe_tower_height as f64 - z as f64)
    }
}

/// `stream >> value` over a text of numbers: it ends at the first thing that is no number.
struct FloatStream<'a>(&'a str);

impl Iterator for FloatStream<'_> {
    type Item = f32;

    fn next(&mut self) -> Option<f32> {
        let rest = self.0.trim_start();
        let end = rest.find(|c: char| !matches!(c, '0'..='9' | '.' | 'e' | 'E' | '+' | '-')).unwrap_or(rest.len());
        let value = rest[..end].parse().ok();
        self.0 = if value.is_some() { &rest[end..] } else { "" };
        value
    }
}
