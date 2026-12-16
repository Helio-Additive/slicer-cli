//! Snapmaker Orca's `GCode/WipeTower2.cpp` and `WipeTower2.hpp`: the prime tower of every printer that is not one of
//! Bambu Lab's.
//!
//! The class is in four files: this one holds the settings, the filaments, the priming lines and the tool changes,
//! `writer.rs` the G-code writer, `plan.rs` the plan of the layers and their blocks, and `wall.rs` the walls, the fill of
//! a layer and the generation of the whole tower.
//!
//! Left out, since no code of the pinned source calls them: `save_on_last_wipe` with `finish_layer`,
//! `generate_support_rib_wall`, `first_toolchange_to_nonsoluble` and `layer_has_soluble_toolchange`, and
//! `get_wall_filament_for_all_layer`.

pub mod plan;
mod wall;
pub(crate) mod writer;

use crate::config_access::ConfigAccess;
use crate::extruder::{cpp_max, cpp_min};
use crate::gcode::g_code_processor::ETags;
use crate::gcode::wipe_tower::{BoxCoordinates, NozzleChangeResult, ToolChangeResult, Vec2f};
use crate::print_config::enums::{GCodeFlavor, WipeTowerWallType};
use crate::print_config::flow_variant::{ConfigFlowDomain, FlowValue};
use libslic3r::bounding_box::BoundingBoxf;
use libslic3r::geometry::{Point, Polygon, Polyline, Vec2d};
use libslic3r::libslic3r::EPSILON;
use libslic3r::locales_utils::float_to_string_decimal_point;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use std::collections::BTreeMap;
use std::f64::consts::PI;
use writer::{tag, WipeTowerWriter2};

pub use plan::{BlockDepthInfo, ToolChange, WipeTowerBlock, WipeTowerInfo, WipeTowerLayerType};

/// WipeTower2.hpp:265: desired line width (oval) in multiples of nozzle diameter.
const WIDTH_TO_NOZZLE_RATIO: f32 = 1.25;
/// WipeTower2.hpp:266
pub(crate) const WT_EPSILON: f32 = 1e-3;
/// WipeTower2.cpp:28
const FLAT_IRON_SPEED: f32 = 10. * 60.;
/// WipeTower2.cpp:34: `unsigned(-1)`, the tool of the last, empty change.
const LEGACY_NO_TOOL: usize = u32::MAX as usize;

/// WipeTower2.cpp:39-42
fn is_no_tool_sentinel(tool: usize) -> bool {
    tool == LEGACY_NO_TOOL || tool == usize::MAX
}

/// WipeTower2.hpp:26
pub fn never_skip_tag() -> &'static str {
    "_GCODE_WIPE_TOWER_NEVER_SKIP_TAG"
}

/// `1.f - float(M_PI) / 4.f`
pub(crate) const SQUISH: f32 = 1. - std::f32::consts::PI / 4.;

/// WipeTower2.cpp:487-490: the length of the extrusion line that holds the given volume.
pub(crate) fn volume_to_length(volume: f32, line_width: f32, layer_height: f32) -> f32 {
    cpp_max(0., volume / (layer_height * (-layer_height).mul_add(SQUISH, line_width)))
}

/// WipeTower2.cpp:492-495
fn length_to_volume(length: f32, line_width: f32, layer_height: f32) -> f32 {
    cpp_max(0., length * layer_height * (-layer_height).mul_add(SQUISH, line_width))
}

/// WipeTower2.hpp:154-189 `struct FilamentParameters`
#[derive(Debug, Clone)]
pub struct FilamentParameters {
    pub material: String,
    pub is_soluble: bool,
    pub temperature: i32,
    pub first_layer_temperature: i32,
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
    pub multitool_ramming_volume: f32,
    pub filament_minimal_purge_on_wipe_tower: f32,
    pub retract_length: f32,
    pub retract_speed: f32,
    pub flat_iron_area: f32,
    pub filament_tower_interface_pre_extrusion_dist: f32,
    pub filament_tower_interface_pre_extrusion_length: f32,
    pub filament_tower_interface_print_temp: i32,
    pub category: i32,
    pub wipe_dist: f32,
}

impl Default for FilamentParameters {
    fn default() -> Self {
        Self {
            material: "PLA".to_string(),
            is_soluble: false,
            temperature: 0,
            first_layer_temperature: 0,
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
            multitool_ramming_volume: 0.,
            filament_minimal_purge_on_wipe_tower: 0.,
            retract_length: 0.,
            retract_speed: 0.,
            flat_iron_area: 0.,
            filament_tower_interface_pre_extrusion_dist: 0.,
            filament_tower_interface_pre_extrusion_length: 0.,
            filament_tower_interface_print_temp: -1,
            category: 0,
            wipe_dist: 0.,
        }
    }
}

/// WipeTower2.hpp:322-326
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BedShape {
    Rectangular,
    Circular,
    Custom,
}

/// WipeTower2.hpp:22-486 `class WipeTower2`
///
/// `m_layer_info`, an iterator into the plan in the C++, is an index here: `None` is `m_plan.end()`, its value until the
/// tower is generated. `m_active_tool_change`, a pointer to a nominal tool change of the current layer, is its index.
/// `m_current_shape` is always `SHAPE_NORMAL` in the C++, so the shifts of a reversed layer are left out.
pub struct WipeTower2 {
    m_all_layers_depth: Vec<Vec<BlockDepthInfo>>,
    m_wipe_tower_blocks: Vec<WipeTowerBlock>,
    m_cur_block: Option<usize>,
    /// adhesiveness categories
    m_filament_categories: Vec<i32>,
    /// internal support rib
    m_tower_framework: bool,
    m_enable_tower_interface_features: bool,
    m_enable_tower_interface_cooldown_during_tower: bool,
    m_cur_layer_id: usize,
    m_use_rib_wall: bool,
    m_rib_offset: Vec2f,
    m_wall_filament: i32,
    m_nozzle_change_result: NozzleChangeResult,
    m_shared_print_bed: Polygon,
    m_contact_speed: f32,
    m_first_contact_layer_id: i32,

    m_ramming_width_ratio: f32,
    /// Are we using a single extruder multimaterial printer?
    m_semm: bool,
    m_enable_filament_ramming: bool,
    m_is_mk4mmu3: bool,
    m_printer_model: String,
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
    m_first_layer_speed: f32,
    m_first_layer_idx: Option<usize>,

    m_wall_type: i32,
    m_used_fillet: bool,
    m_use_gap_wall: bool,
    m_rib_width: f32,
    m_extra_rib_length: f32,
    m_wall_skip_points: Vec<Vec<Vec2f>>,
    m_rib_length: f32,
    /// For the outer wall and the brim of each layer, by the bits of its height: no height is negative.
    m_outer_wall: BTreeMap<u32, Vec<Polyline>>,

    m_cooling_tube_retraction: f32,
    m_cooling_tube_length: f32,
    m_parking_pos_retraction: f32,
    m_extra_loading_move: f32,
    m_bridging: f32,
    m_no_sparse_layers: bool,
    m_set_extruder_trimpot: bool,
    m_adhesion: bool,
    m_gcode_flavor: GCodeFlavor,

    m_bed_shape: BedShape,
    /// width of the bed bounding box
    m_bed_width: f32,
    /// bottom-left corner coordinates (for rectangular beds)
    m_bed_bottom_left: Vec2f,

    /// Width of an extrusion line, also a perimeter spacing for 100% infill.
    pub(super) m_perimeter_width: f32,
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
    m_local_z_wipe_tower_purge_lines: f32,

    /// Stores information about all layers and toolchanges for the future wipe tower (filled by plan_toolchange(...))
    m_plan: Vec<WipeTowerInfo>,
    m_layer_info: Option<usize>,
    m_active_tool_change: Option<usize>,

    /// This sums height of all extruded layers, not counting the layers which will be later removed when the
    /// "no_sparse_layers" is used.
    m_current_height: f32,

    /// Stores information about used filament length per extruder:
    m_used_filament_length: Vec<f32>,
    m_used_filament_length_until_layer: Vec<(f32, Vec<f32>)>,
}

impl WipeTower2 {
    /// WipeTower2.cpp:1437-1533. The origin of the plate, the last but two parameter of the C++, is not read.
    pub fn new(
        config: &DynamicPrintConfig,
        default_region_config: &DynamicPrintConfig,
        plate_idx: usize,
        wiping_matrix: Vec<Vec<f32>>,
        initial_tool: usize,
    ) -> Self {
        // `get_value_at(config, default_region_config.x, ConfigFlowDomain::Process, initial_tool)`: the option is the
        // region's, the index comes from the print's.
        let region_value = |key: &str| {
            let idx = crate::print_config::flow_variant::get_config_idx(config, ConfigFlowDomain::Process, initial_tool as u32);
            default_region_config.float_at(key, idx) as f32
        };
        let wall_type = config.int("wipe_tower_wall_type");
        let semm = config.boolean("single_extruder_multi_material");

        // Read absolute value of first layer speed, if given as percentage, it is taken over following default.
        let mut first_layer_speed = config.floats("initial_layer_speed")[0] as f32;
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

        let mut shared_print_bed = Polygon::new();
        for pt in bed_points {
            shared_print_bed.points_mut().push(Point::new(
                crate::libslic3r::scale_(pt.x) as i64,
                crate::libslic3r::scale_(pt.y) as i64,
            ));
        }

        // If this is a single extruder MM printer, we will use all the SE-specific config values.
        // Otherwise, the defaults will be used to turn off the SE stuff.
        let se_value = |key: &str| if semm { config.float(key) as f32 } else { 0. };

        Self {
            m_all_layers_depth: Vec::new(),
            m_wipe_tower_blocks: Vec::new(),
            m_cur_block: None,
            m_filament_categories: Vec::new(),
            m_tower_framework: config.boolean("prime_tower_enable_framework"),
            m_enable_tower_interface_features: config.boolean("enable_tower_interface_features"),
            m_enable_tower_interface_cooldown_during_tower: config.boolean("enable_tower_interface_cooldown_during_tower"),
            m_cur_layer_id: 0,
            m_use_rib_wall: wall_type == WipeTowerWallType::WtwRib as i32,
            m_rib_offset: Vec2f::zero(),
            m_wall_filament: config.int("wipe_tower_filament"),
            m_nozzle_change_result: NozzleChangeResult::default(),
            m_shared_print_bed: shared_print_bed,
            m_contact_speed: 20. * 60.,
            m_first_contact_layer_id: -1,

            m_ramming_width_ratio: config.float("ramming_line_width_ratio") as f32,
            m_semm: semm,
            m_enable_filament_ramming: config.boolean("enable_filament_ramming"),
            m_is_mk4mmu3: notes.contains("PRINTER_MODEL_MK4") && notes.contains("MMU"),
            m_printer_model: config.string("printer_model").to_string(),
            m_wipe_tower_pos: Vec2f::new(
                config.float_at("wipe_tower_x", plate_idx) as f32,
                config.float_at("wipe_tower_y", plate_idx) as f32,
            ),
            m_wipe_tower_width: config.float("prime_tower_width") as f32,
            m_wipe_tower_depth: 0.,
            m_wipe_tower_height: 0.,
            m_wipe_tower_cone_angle: config.float("wipe_tower_cone_angle") as f32,
            m_wipe_tower_brim_width: config.float("prime_tower_brim_width") as f32,
            m_wipe_tower_brim_width_real: 0.,
            m_internal_rotation: 0.,
            m_y_shift: 0.,
            m_z_pos: 0.,
            m_layer_height: 0.,
            m_old_temperature: -1,
            m_travel_speed: config.flow_float("travel_speed", ConfigFlowDomain::Process, initial_tool as u32) as f32,
            m_infill_speed: or_default(region_value("sparse_infill_speed")),
            m_wipe_tower_max_purge_speed: config.float("wipe_tower_max_purge_speed") as f32,
            m_first_layer_speed: first_layer_speed,
            m_first_layer_idx: None,

            m_wall_type: wall_type,
            m_used_fillet: config.boolean("wipe_tower_fillet_wall"),
            m_use_gap_wall: config.boolean("wipe_tower_wall_gap"),
            m_rib_width: config.float("wipe_tower_rib_width") as f32,
            m_extra_rib_length: config.float("wipe_tower_extra_rib_length") as f32,
            m_wall_skip_points: Vec::new(),
            m_rib_length: 0.,
            m_outer_wall: BTreeMap::new(),

            m_cooling_tube_retraction: se_value("cooling_tube_retraction"),
            m_cooling_tube_length: se_value("cooling_tube_length"),
            m_parking_pos_retraction: se_value("parking_pos_retraction"),
            m_extra_loading_move: se_value("extra_loading_move"),
            m_bridging: config.float("wipe_tower_bridging") as f32,
            m_no_sparse_layers: config.boolean("wipe_tower_no_sparse_layers"),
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
            m_local_z_wipe_tower_purge_lines: config.float("local_z_wipe_tower_purge_lines") as f32,

            m_plan: Vec::new(),
            m_layer_info: None,
            m_active_tool_change: None,
            m_current_height: 0.,
            m_used_filament_length: Vec::new(),
            m_used_filament_length_until_layer: Vec::new(),
        }
    }

    /// WipeTower2.cpp:1535-1622. The filaments are set in the order of their numbers.
    pub fn set_extruder(&mut self, idx: usize, config: &DynamicPrintConfig) {
        let filament_value = |key: &str| config.flow_float(key, ConfigFlowDomain::Filament, idx as u32) as f32;

        self.m_filpar.push(FilamentParameters::default());
        let semm = self.m_semm;
        let ramming_width_ratio = self.m_ramming_width_ratio;
        // All extruders are assumed to have the same filament diameter at this point.
        let diameter = config.float_at("filament_diameter", idx);
        let area = (PI / 4. * (diameter * diameter)) as f32;
        self.m_filpar[idx].filament_area = area;
        let first_area = self.filament_area();

        let par = &mut self.m_filpar[idx];
        par.material = config.string_at("filament_type", idx).to_string();
        par.is_soluble = config.bool_at("filament_soluble", idx);
        par.temperature = config.flow_int("nozzle_temperature", ConfigFlowDomain::Filament, idx as u32);
        par.first_layer_temperature = config.flow_int("nozzle_temperature_initial_layer", ConfigFlowDomain::Filament, idx as u32);
        par.filament_minimal_purge_on_wipe_tower = filament_value("filament_minimal_purge_on_wipe_tower");
        par.flat_iron_area = config.float_at("filament_tower_ironing_area", idx) as f32;
        par.category = config.int_at("filament_adhesiveness_category", idx);

        // If this is a single extruder MM printer, we will use all the SE-specific config values.
        // Otherwise, the defaults will be used to turn off the SE stuff.
        if semm {
            par.loading_speed = config.float_at("filament_loading_speed", idx) as f32;
            par.loading_speed_start = config.float_at("filament_loading_speed_start", idx) as f32;
            par.unloading_speed = config.float_at("filament_unloading_speed", idx) as f32;
            par.unloading_speed_start = config.float_at("filament_unloading_speed_start", idx) as f32;
            par.delay = config.float_at("filament_toolchange_delay", idx) as f32;
            par.cooling_moves = config.int_at("filament_cooling_moves", idx);
            par.cooling_initial_speed = config.float_at("filament_cooling_initial_speed", idx) as f32;
            par.cooling_final_speed = config.float_at("filament_cooling_final_speed", idx) as f32;
            par.filament_stamping_loading_speed = config.float_at("filament_stamping_loading_speed", idx) as f32;
            par.filament_stamping_distance = config.float_at("filament_stamping_distance", idx) as f32;
        }

        let nozzle_diameter = config.float_at("nozzle_diameter", idx) as f32;
        par.nozzle_diameter = nozzle_diameter; // to be used in future with (non-single) multiextruder MM

        let max_vol_speed = filament_value("filament_max_volumetric_speed");
        if max_vol_speed != 0. {
            par.max_e_speed = max_vol_speed / first_area;
        }

        if semm {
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
            let vol = filament_value("filament_multitool_ramming_volume");
            let flow = filament_value("filament_multitool_ramming_flow");
            par.multitool_ramming =
                config.flow_bool("filament_multitool_ramming", ConfigFlowDomain::Filament, idx as u32) && vol > 0. && flow > 0.;
            par.ramming_line_width_multiplicator = ramming_width_ratio;
            par.ramming_step_multiplicator = 1.;

            // Now the ramming speed vector. In this case it contains just one value (flow). The time is calculated and saved
            // separately. This is here so that the MM ramming is not limited by the 0.25s granularity.
            par.ramming_speed.push(flow);
            par.multitool_ramming_time = if flow > 0. { vol / flow } else { 0. };
            par.multitool_ramming_volume = vol;
        }

        par.retract_length = filament_value("retraction_length");
        par.retract_speed = filament_value("retraction_speed");
        par.wipe_dist = config.float_at("wipe_distance", idx) as f32;

        if config.boolean("enable_tower_interface_features") {
            let interface_temp = config.int_at("filament_tower_interface_print_temp", idx);
            par.filament_tower_interface_print_temp =
                if interface_temp == -1 { config.int_at("nozzle_temperature_range_high", idx) } else { interface_temp };
            par.filament_tower_interface_pre_extrusion_dist = config.float_at("filament_tower_interface_pre_extrusion_dist", idx) as f32;
            par.filament_tower_interface_pre_extrusion_length = config.float_at("filament_tower_interface_pre_extrusion_length", idx) as f32;
        } else {
            par.filament_tower_interface_print_temp = config.int_at("nozzle_temperature", idx);
            par.filament_tower_interface_pre_extrusion_dist = 0.;
            par.filament_tower_interface_pre_extrusion_length = 0.;
        }

        self.m_perimeter_width = nozzle_diameter * WIDTH_TO_NOZZLE_RATIO; // all extruders are now assumed to have the same diameter
        if self.m_used_filament_length.len() < idx + 1 {
            self.m_used_filament_length.resize(idx + 1, 0.);
        }
    }

    pub fn set_filament_categories(&mut self, filament_categories: Vec<i32>) {
        self.m_filament_categories = filament_categories;
    }

    /// WipeTower2.hpp:267-269: all extruders are assumed to have the same filament diameter at this point.
    fn filament_area(&self) -> f32 {
        self.m_filpar[0].filament_area
    }

    /// WipeTower2.hpp:353
    fn is_first_layer(&self) -> bool {
        // Before the tower is generated the plan is empty and its end has the index zero.
        self.m_first_layer_idx == Some(self.m_layer_info.unwrap_or(self.m_plan.len()))
    }

    /// WipeTower2.hpp:356-361: the flow that gives the required line width for the given layer height.
    pub(super) fn extrusion_flow(&self, layer_height: f32) -> f32 {
        layer_height * (-layer_height).mul_add(SQUISH, self.m_perimeter_width) / self.filament_area()
    }

    pub fn get_extrusion_flow(&self) -> f32 {
        self.m_extrusion_flow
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
    /// The wipe tower position.
    pub fn position(&self) -> Vec2f {
        self.m_wipe_tower_pos
    }
    pub fn width(&self) -> f32 {
        self.m_wipe_tower_width
    }
    pub fn get_layer_height(&self) -> f32 {
        self.m_layer_height
    }
    pub fn get_rib_length(&self) -> f32 {
        self.m_rib_length
    }
    pub fn get_rib_width(&self) -> f32 {
        self.m_rib_width
    }
    pub fn get_is_rib_wall(&self) -> bool {
        self.m_use_rib_wall
    }
    pub fn set_current_tool(&mut self, tool: usize) {
        self.m_current_tool = tool;
    }
    pub fn layer_finished(&self) -> bool {
        self.m_current_layer_finished
    }
    pub fn get_used_filament(&self) -> Vec<f32> {
        self.m_used_filament_length.clone()
    }
    pub fn get_used_filament_until_layer(&self) -> &[(f32, Vec<f32>)] {
        &self.m_used_filament_length_until_layer
    }
    pub fn get_number_of_toolchanges(&self) -> i32 {
        self.m_num_tool_changes as i32
    }

    /// WipeTower2.hpp:75 `std::map<float, Polylines> get_outer_wall() const`
    pub fn get_outer_wall(&self) -> Vec<(f32, Vec<Polyline>)> {
        self.m_outer_wall.iter().map(|(z, walls)| (f32::from_bits(*z), walls.clone())).collect()
    }

    /// WipeTower2.hpp:68-72: the outline of the lowest wall.
    pub fn get_bbx(&self) -> BoundingBoxf {
        let Some(walls) = self.m_outer_wall.values().next() else {
            return BoundingBoxf::new_from_points_slice(&[Vec2d::new(0., 0.)]);
        };
        let b = plan::polylines_extents(walls);
        let unscale = |p: &Point| Vec2d::new(crate::libslic3r::unscale_(p.x as f64), crate::libslic3r::unscale_(p.y as f64));
        BoundingBoxf::new_from_points(unscale(&b.min), unscale(&b.max))
    }

    /// WipeTower2.hpp:81-113: switches to the next layer.
    pub fn set_layer(&mut self, print_z: f32, layer_height: f32) {
        self.m_z_pos = print_z;
        self.m_layer_height = layer_height;
        self.m_depth_traversed = 0.;
        self.m_current_layer_finished = false;

        // Advance m_layer_info iterator, making sure we got it right
        if let Some(mut idx) = self.m_layer_info {
            while self.m_plan[idx].z < print_z - WT_EPSILON && idx + 1 != self.m_plan.len() {
                idx += 1;
            }
            self.m_layer_info = Some(idx);
        }

        if self.is_first_layer() {
            self.m_num_layer_changes = 0;
            self.m_num_tool_changes = 0;
        } else {
            self.m_num_layer_changes += 1;
        }

        // Calculate extrusion flow from desired line width, nozzle diameter, filament diameter and layer_height:
        self.m_extrusion_flow = if layer_height < 0. { self.m_extrusion_flow } else { self.extrusion_flow(layer_height) };
    }

    /// The writer every function begins with: `WipeTowerWriter2 writer(...); writer.set_extrusion_flow(...).set_z(...)
    /// .set_initial_tool(...)`.
    fn new_writer(&self, layer_height: f32, line_width: f32, flow: f32, tool: usize) -> WipeTowerWriter2 {
        let mut writer = WipeTowerWriter2::new(layer_height, line_width, self.m_gcode_flavor, &self.m_filpar, &self.m_printer_model);
        writer.set_extrusion_flow(flow).set_z(self.m_z_pos).set_initial_tool(tool);
        writer
    }

    /// The current tool's part of the used filament grows by what the writer extruded.
    fn count_used_filament(&mut self, tool: usize, writer: &mut WipeTowerWriter2) {
        if let Some(length) = self.m_used_filament_length.get_mut(tool) {
            *length += writer.get_and_reset_used_filament_length();
        }
    }

    /// WipeTower2.cpp:1371-1387
    fn construct_tcr(&self, writer: &WipeTowerWriter2, priming: bool, old_tool: usize, is_finish: bool) -> ToolChangeResult {
        ToolChangeResult {
            priming,
            initial_tool: old_tool as i32,
            new_tool: self.m_current_tool as i32,
            print_z: self.m_z_pos,
            layer_height: self.m_layer_height,
            elapsed_time: writer.elapsed_time(),
            start_pos: writer.start_pos_rotated(),
            end_pos: if priming { writer.pos() } else { writer.pos_rotated() },
            gcode: writer.gcode().to_string(),
            extrusions: writer.extrusions().to_vec(),
            wipe_path: writer.wipe_path().to_vec(),
            is_finish_first: is_finish,
            ..Default::default()
        }
    }

    /// WipeTower2.cpp:1389-1412
    fn construct_tcr_new(
        &self,
        writer: &WipeTowerWriter2,
        old_tool: usize,
        is_finish: bool,
        is_tool_change: bool,
        is_contact: bool,
    ) -> ToolChangeResult {
        let mut result = self.construct_tcr(writer, false, old_tool, is_finish);
        result.nozzle_change_result = self.m_nozzle_change_result.clone();
        result.is_tool_change = is_tool_change;
        result.tool_change_start_pos = if is_tool_change { result.start_pos } else { Vec2f::zero() };
        result.is_contact = is_contact;
        result
    }

    /// WipeTower2.cpp:1414-1435
    fn construct_block_tcr(&self, writer: &WipeTowerWriter2, filament_id: i32, is_finish: bool) -> ToolChangeResult {
        let mut result = self.construct_tcr(writer, false, filament_id as usize, is_finish);
        result.new_tool = filament_id;
        result
    }

    /// WipeTower2.cpp:1625-1725: the G-code to prime the nozzles at the front edge of the print bed.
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

            let mut writer = self.new_writer(self.m_layer_height, pw, self.m_extrusion_flow, self.m_current_tool);
            writer.set_is_prime(true);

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
            self.toolchange_change(&mut writer, tool); // Select the tool, set a speed override for soluble and flex materials.
            self.toolchange_load(&mut writer, &cleaning_box); // Prime the tool.
            if idx_tool + 1 == tools.len() {
                // Last tool should not be unloaded, but it should be wiped enough to become of a pure color.
                let previous = tools[idx_tool.saturating_sub(1)] as usize;
                let wipe_volume = self.wipe_volumes.get(previous).and_then(|volumes| volumes.get(tool)).copied().unwrap_or(0.);
                self.toolchange_wipe(&mut writer, &cleaning_box, wipe_volume);
            } else {
                // Ram the hot material out of the melt zone, retract the filament into the cooling tubes and let it cool.
                self.toolchange_wipe(&mut writer, &cleaning_box, 20.);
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
            self.count_used_filament(self.m_current_tool, &mut writer);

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

            results.push(self.construct_tcr(&writer, true, old_tool, true));
        }

        // If the priming is turned off in config, the temperature changing commands will not actually appear in the output
        // gcode - we should not remember emitting them (we will output them twice in the worst case)
        self.m_old_temperature = -1;

        results
    }

    /// `"; material : " + old + " -> " + new`, WipeTower2.cpp:1765 and its like
    fn material_comment(&self, new_tool: usize) -> String {
        let old = self.m_filpar.get(self.m_current_tool).map_or("(NONE)", |p| p.material.as_str());
        format!("; material : {} -> {}\n", old, self.m_filpar[new_tool].material)
    }

    /// WipeTower2.cpp:1805-1811: the end of every tool change.
    fn end_toolchange(&self, writer: &mut WipeTowerWriter2) {
        if self.m_set_extruder_trimpot {
            writer.set_extruder_trimpot(550); // Reset the extruder current to a normal value.
        }
        writer.speed_override_restore();
        writer
            .feedrate(self.m_travel_speed * 60.)
            .flush_planner_queue()
            .reset_extruder()
            .append("; CP TOOLCHANGE END\n;------------------\n\n\n");
    }

    /// WipeTower2.cpp:1727-1820. `tool_change` is the index of a nominal tool change of the current layer.
    fn emit_planned_tool_change(&mut self, tool_change: Option<usize>) -> ToolChangeResult {
        let planned = tool_change.map(|i| self.layer_info().tool_changes[i]);
        if let Some(planned) = planned {
            // The C++ logs a warning where the tools differ.
            self.m_current_tool = planned.old_tool;
        }

        let pw = self.m_perimeter_width;
        let tool = planned.map_or(LEGACY_NO_TOOL, |t| t.new_tool);
        let is_change = !is_no_tool_sentinel(tool);
        let old_tool = self.m_current_tool;
        let wipe_volume = planned.map_or(0., |t| t.wipe_volume);
        let wipe_area = planned.map_or(0., |t| t.required_depth);

        let cleaning_box = BoxCoordinates::from_pos(
            Vec2f::new(pw / 2., pw / 2.),
            self.m_wipe_tower_width - pw,
            if is_change { wipe_area + self.m_depth_traversed - 0.5 * pw } else { self.m_wipe_tower_depth - pw },
        );

        let mut writer = self.new_writer(self.m_layer_height, pw, self.m_extrusion_flow, self.m_current_tool);
        writer.set_y_shift(self.m_y_shift).append(";--------------------\n; CP TOOLCHANGE START\n");

        if is_change {
            writer.comment_with_value(" toolchange #", self.m_num_tool_changes as i32 + 1); // the number is zero-based
            writer.append(&self.material_comment(tool)).append(";--------------------\n");
        }

        writer.speed_override_backup();
        writer.speed_override(100);

        let initial_position = cleaning_box.ld + Vec2f::new(0., self.m_depth_traversed);
        writer.set_initial_position(initial_position, self.m_wipe_tower_width, self.m_wipe_tower_depth, self.m_internal_rotation);

        // Increase the extruder driver current to allow fast ramming.
        if self.m_set_extruder_trimpot {
            writer.set_extruder_trimpot(750);
        }

        self.m_active_tool_change = tool_change;

        // Ram the hot material out of the melt zone, retract the filament into the cooling tubes and let it cool.
        if is_change {
            // This is not the last change.
            writer.append(&format!(";{}\n", tag(ETags::WipeTowerStart)));
            let old_temperature = self.layer_temperature(self.m_current_tool);
            let new_temperature = self.layer_temperature(tool);
            self.toolchange_unload(&mut writer, &cleaning_box, old_temperature, new_temperature);
            self.toolchange_change(&mut writer, tool); // Change the tool, set a speed override for soluble and flex materials.
            self.toolchange_load(&mut writer, &cleaning_box);
            writer.travel(writer.x(), writer.y() - pw, 0.); // cooling and loading were done a bit down the road
            self.toolchange_wipe(&mut writer, &cleaning_box, wipe_volume); // Wipe the newly loaded filament until the end of the assigned wipe area.
            writer.append(&format!(";{}\n", tag(ETags::WipeTowerEnd)));
            self.m_num_tool_changes += 1;
        } else {
            let temperature = self.m_filpar[self.m_current_tool].temperature;
            self.toolchange_unload(&mut writer, &cleaning_box, temperature, temperature);
        }

        self.m_active_tool_change = None;
        self.m_depth_traversed += wipe_area;

        self.end_toolchange(&mut writer);

        // Ask our writer about how much material was consumed:
        self.count_used_filament(self.m_current_tool, &mut writer);

        let mut result = self.construct_tcr(&writer, false, old_tool, false);
        result.purge_volume = wipe_volume;
        result
    }

    /// The temperature of a filament on the current layer.
    fn layer_temperature(&self, tool: usize) -> i32 {
        if self.is_first_layer() {
            self.m_filpar[tool].first_layer_temperature
        } else {
            self.m_filpar[tool].temperature
        }
    }

    /// `*m_layer_info`
    fn layer_info(&self) -> &WipeTowerInfo {
        &self.m_plan[self.m_layer_info.expect("the prime tower has a current layer")]
    }

    /// WipeTower2.cpp:1822-1919
    fn tool_change_new(&mut self, tc: &ToolChange, solid_toolchange: bool, solid_nozzlechange: bool) -> ToolChangeResult {
        self.m_current_tool = tc.old_tool;
        self.m_nozzle_change_result.gcode.clear();
        self.m_nozzle_change_result = self.toolchange_unload_new(tc, solid_nozzlechange, true);

        let pw = self.m_perimeter_width;
        let new_tool = tc.new_tool;
        let old_tool = tc.old_tool;
        let wipe_depth = tc.required_depth;
        let nozzle_change_depth = tc.ramming_depth;

        self.m_current_tool = new_tool;
        let Some(block) = self.get_block_by_category(self.m_filpar[new_tool].category) else {
            // Graceful degradation: the tool's adhesiveness category has no tower block of its own. Return an empty result,
            // but keep the tool bookkeeping consistent: G-code generation matches these results against the planned tool
            // changes.
            return ToolChangeResult {
                initial_tool: old_tool as i32,
                new_tool: new_tool as i32,
                print_z: self.m_z_pos,
                layer_height: self.m_layer_height,
                ..Default::default()
            };
        };
        self.m_cur_block = Some(block);
        let cleaning_box = BoxCoordinates::from_pos(
            Vec2f::new(pw, self.m_wipe_tower_blocks[block].cur_depth),
            self.m_wipe_tower_width - 2. * pw,
            wipe_depth - nozzle_change_depth,
        );

        let mut writer = self.new_writer(self.m_layer_height, pw, self.m_extrusion_flow, self.m_current_tool);
        writer
            .set_y_shift(self.m_y_shift)
            .append(";--------------------\n; CP TOOLCHANGE START\n")
            .comment_with_value(" toolchange #", self.m_num_tool_changes as i32 + 1); // the number is zero-based

        let is_change = new_tool != LEGACY_NO_TOOL;
        if is_change {
            writer.append(&self.material_comment(new_tool)).append(";--------------------\n");
        }

        writer.speed_override_backup();
        writer.speed_override(100);

        if is_change {
            // This is not the last change.
            let initial_position = self.get_next_pos(&cleaning_box, tc.wipe_length, solid_toolchange);
            writer.set_initial_position(initial_position, self.m_wipe_tower_width, self.m_wipe_tower_depth, self.m_internal_rotation);

            writer.append(&format!(";{}\n", tag(ETags::WipeTowerStart)));
            self.toolchange_change(&mut writer, new_tool); // Change the tool, set a speed override for soluble and flex materials.
            self.toolchange_load(&mut writer, &cleaning_box);

            let interface_layer = solid_toolchange && self.m_enable_tower_interface_features;
            let base_temp = self.layer_temperature(self.m_current_tool);
            let interface_temp = self.m_filpar[self.m_current_tool].filament_tower_interface_print_temp;
            let interface_differs = interface_layer && interface_temp > 0 && interface_temp != base_temp;
            if interface_differs {
                writer.set_extruder_temp(interface_temp, true);
                if self.m_enable_tower_interface_cooldown_during_tower {
                    writer.set_extruder_temp(base_temp, false);
                }
            }
            self.toolchange_wipe_new(&mut writer, &cleaning_box, tc.wipe_length, solid_toolchange);
            if interface_differs && !self.m_enable_tower_interface_cooldown_during_tower {
                writer.set_extruder_temp(base_temp, false);
            }

            writer.append(&format!(";{}\n", tag(ETags::WipeTowerEnd)));
            self.m_num_tool_changes += 1;
        }

        let b = &mut self.m_wipe_tower_blocks[block];
        b.cur_depth += wipe_depth - nozzle_change_depth;
        b.last_filament_change_id = new_tool as i32;

        self.end_toolchange(&mut writer);
        self.count_used_filament(self.m_current_tool, &mut writer);

        self.construct_tcr_new(&writer, old_tool, false, true, solid_toolchange)
    }

    /// WipeTower2.cpp:1921-1956. `None` is the last change, which only unloads the filament.
    pub fn tool_change(&mut self, new_tool: Option<usize>) -> ToolChangeResult {
        let planned = match new_tool {
            None => None,
            Some(tool) => {
                let changes = &self.layer_info().tool_changes;
                let planned = changes
                    .iter()
                    .position(|entry| entry.old_tool == self.m_current_tool && entry.new_tool == tool)
                    .or_else(|| changes.iter().position(|entry| entry.new_tool == tool));
                if planned.is_none() {
                    // The C++ logs "Wipe tower toolchange not found in plan".
                    return ToolChangeResult::default();
                }
                planned
            }
        };
        self.emit_planned_tool_change(planned)
    }

    /// WipeTower2.cpp:1958-2017
    pub fn local_z_tool_change(&mut self, new_tool: usize, cleaning_box: &BoxCoordinates, wipe_volume: f32) -> ToolChangeResult {
        let pw = self.m_perimeter_width;
        let old_tool = self.m_current_tool;

        let mut writer = self.new_writer(self.m_layer_height, pw, self.m_extrusion_flow, self.m_current_tool);
        writer.append(";--------------------\n; CP TOOLCHANGE START\n");
        writer.comment_with_value(" toolchange #", self.m_num_tool_changes as i32 + 1);
        writer.append(&self.material_comment(new_tool)).append(";--------------------\n");
        writer.append(&format!(";{}\n", tag(ETags::WipeTowerStart)));

        writer.speed_override_backup();
        writer.speed_override(100);
        writer.set_initial_position(cleaning_box.ld, self.m_wipe_tower_width, self.m_wipe_tower_depth, 0.);

        if self.m_set_extruder_trimpot {
            writer.set_extruder_trimpot(750);
        }

        let old_tool_temp = self.layer_temperature(self.m_current_tool);
        let new_tool_temp = self.layer_temperature(new_tool);

        self.toolchange_unload(&mut writer, cleaning_box, old_tool_temp, new_tool_temp);
        self.toolchange_change(&mut writer, new_tool);
        self.toolchange_load(&mut writer, cleaning_box);
        let step = self.m_filpar[self.m_current_tool].ramming_line_width_multiplicator;
        writer.travel(writer.x(), (-pw).mul_add(step, writer.y()), 0.);
        self.toolchange_wipe(&mut writer, cleaning_box, wipe_volume);
        writer.append(&format!(";{}\n", tag(ETags::WipeTowerEnd)));

        self.m_num_tool_changes += 1;

        self.end_toolchange(&mut writer);
        self.count_used_filament(self.m_current_tool, &mut writer);

        let mut result = self.construct_tcr(&writer, false, old_tool, false);
        result.purge_volume = wipe_volume;
        result
    }

    /// WipeTower2.cpp:2020-2226: rams the hot material out of the melt zone, retracts the filament into the cooling tubes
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

        // Orca: Do ramming when SEMM and ramming is enabled or when multi tool head when ramming is enabled on the multi tool.
        let do_ramming = (self.m_semm && self.m_enable_filament_ramming) || par.multitool_ramming;
        let cold_ramming = self.m_is_mk4mmu3;

        if do_ramming {
            writer.travel_to(ramming_start_pos, 0.); // move to starting position
            if !self.m_is_mk4mmu3 {
                writer.disable_linear_advance();
            }
            if cold_ramming {
                writer.set_extruder_temp(old_temperature - 20, false);
            }
        } else {
            writer.set_position(ramming_start_pos);
        }

        // if the ending point of the ram would end up in mid air, align it with the end of the wipe tower:
        if let Some(layer) = self.m_layer_info.filter(|&layer| do_ramming && layer > 0 && (layer != 1 || !self.m_adhesion)) {
            // this is y of the center of previous sparse infill border
            let sparse_beginning_y = self.m_plan[layer - 1].toolchanges_depth() + pw;

            if let Some(active) = self.m_active_tool_change {
                let active_change = self.m_plan[layer].tool_changes[active];
                let mut ramming_end_y = self.cumulative_toolchange_depth_before(active) + active_change.ramming_depth;
                ramming_end_y -= (y_step / self.m_extra_spacing_ramming - line_width) / 2.; // center of final ramming line

                if ramming_end_y > sparse_beginning_y + 0.5 * pw {
                    writer.extrude(xl + active_change.first_wipe_line - line_width, writer.y(), 0.);
                    remaining -= active_change.first_wipe_line - line_width;
                }
            }
        }

        if self.m_is_mk4mmu3 {
            writer.switch_filament_monitoring(false);
            writer.wait(1.5);
        }

        let is_over_tower_height = !self.m_plan.is_empty() && self.m_num_layer_changes as usize == self.m_plan.len();

        // now the ramming itself:
        while do_ramming && i < par.ramming_speed.len() && !is_over_tower_height {
            // The time step is different for SEMM ramming and the MM ramming. See comments in set_extruder() for details.
            let time_step = if self.m_semm { 0.25 } else { par.multitool_ramming_time };

            let x = volume_to_length(par.ramming_speed[i] * time_step, line_width, self.m_layer_height);
            let e = par.ramming_speed[i] * time_step / self.filament_area(); // transform volume per sec to E move;
            let dist = cpp_min(x - e_done, remaining);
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
        let cooling_will_happen =
            self.m_enable_filament_ramming && self.m_semm && number_of_cooling_moves > 0 && self.m_cooling_tube_length != 0.;
        let mut change_temp_later = false;

        // Wipe tower should only change temperature with single extruder MM. Otherwise, all temperatures should be already set
        // and there is no need to change anything. Also, the temperature could be changed for wrong extruder.
        if self.m_semm && new_temperature != 0 && (new_temperature != self.m_old_temperature || self.is_first_layer() || cold_ramming) {
            // Set the extruder temperature, but don't wait. If the required temperature is the same as last time, don't emit the
            // M104 again (if user adjusted the value, it would be reset) However, always change temperatures on the first layer
            // (this is to avoid issues with priming lines turned off).
            if cold_ramming && cooling_will_happen {
                change_temp_later = true;
            } else {
                writer.set_extruder_temp(new_temperature, false);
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
                    writer.set_extruder_temp(new_temperature, false);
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
        if do_ramming {
            writer.travel_to(pos, 2400.);
        } else {
            writer.set_position(pos);
        }

        writer.resume_preview().flush_planner_queue();
    }

    /// WipeTower2.cpp:2228-2315
    fn toolchange_unload_new(&mut self, tc: &ToolChange, solid_infill: bool, extruder_change: bool) -> NozzleChangeResult {
        let pw = self.m_perimeter_width;
        let par = self.m_filpar[self.m_current_tool].clone();
        let old_filament_id = tc.old_tool;

        let line_width = pw * par.ramming_line_width_multiplicator; // desired ramming line thickness
        let x_offset = pw + (line_width - pw) / 2.;
        let nozzle_change_box_width = self.m_wipe_tower_width - 2. * x_offset;
        let nozzle_change_depth = tc.ramming_depth;
        let mut nozzle_change_line_count = (tc.ramming_length / nozzle_change_box_width).ceil() as i32;

        let mut writer = self.new_writer(self.m_layer_height, line_width, self.m_extrusion_flow, self.m_current_tool);
        writer.set_y_shift(self.m_y_shift);

        let Some(block) = self.get_block_by_category(self.m_filpar[old_filament_id].category) else {
            return NozzleChangeResult::default();
        };
        self.m_cur_block = Some(block);

        let mut dy = line_width * par.ramming_step_multiplicator;
        if !self.is_first_layer() {
            dy *= self.m_extra_spacing_ramming;
        }
        let cleaning_box = BoxCoordinates::from_pos(
            Vec2f::new(x_offset, self.m_wipe_tower_blocks[block].cur_depth + (line_width - pw) / 2.),
            nozzle_change_box_width,
            nozzle_change_depth,
        );
        let initial_position = cleaning_box.ld;
        writer.set_initial_position(initial_position, self.m_wipe_tower_width, self.m_wipe_tower_depth, self.m_internal_rotation);

        writer.append("; CP TOOLCHANGE UNLOAD\n").change_analyzer_line_width(line_width);

        let mut result = NozzleChangeResult::default();
        if nozzle_change_line_count > 0 {
            let real_length = nozzle_change_line_count as f32 * nozzle_change_box_width;
            let real_volume = length_to_volume(real_length, line_width, self.layer_info().height);
            let e = real_volume / self.filament_area();
            let time_step = real_volume / self.m_filpar[old_filament_id].ramming_speed[0];
            let actual_time = nozzle_change_box_width / real_length * time_step;
            let ramming_speed = nozzle_change_box_width / (actual_time / 60.);

            let xl = cleaning_box.ld.x;
            let xr = cleaning_box.rd.x;
            if solid_infill {
                nozzle_change_line_count = (EPSILON
                    + ((cleaning_box.ru.y - cleaning_box.rd.y + (line_width - pw) / 2.) / line_width) as f64)
                    .floor() as i32;
            }

            let ramming_e = e * (nozzle_change_box_width / real_length);
            self.m_left_to_right = true;
            let mut i = 0;
            loop {
                if self.m_left_to_right {
                    writer.ram(xl, xr, 0., 0., ramming_e, ramming_speed);
                } else {
                    writer.ram(xr, xl, 0., 0., ramming_e, ramming_speed);
                }
                if i == nozzle_change_line_count - 1 {
                    break;
                }
                if (writer.y() + dy - cleaning_box.ru.y + (line_width + pw) / 2.) > EPSILON as f32 {
                    break;
                }
                writer.travel(writer.x(), writer.y() + dy, 0.);
                self.m_left_to_right = !self.m_left_to_right;
                i += 1;
            }

            let b = &mut self.m_wipe_tower_blocks[block];
            b.cur_depth += nozzle_change_depth;
            b.last_nozzle_change_id = old_filament_id as i32;

            let end = writer.pos_rotated();
            result.wipe_path.push(end);
            result.wipe_path.push(Vec2f::new(if self.m_left_to_right { 0. } else { self.m_wipe_tower_width }, end.y));
        }
        writer.change_analyzer_line_width(pw);
        result.start_pos = writer.start_pos_rotated();
        result.origin_start_pos = initial_position;
        result.end_pos = writer.pos_rotated();
        result.gcode = writer.gcode().to_string();
        result.is_extruder_change = extruder_change;
        result
    }

    /// WipeTower2.cpp:2318-2343: changes the tool. The G-code of the change is a placeholder that the G-code writer fills in.
    fn toolchange_change(&mut self, writer: &mut WipeTowerWriter2, new_tool: usize) {
        // Ask the writer about how much of the old filament we consumed:
        self.count_used_filament(self.m_current_tool, writer);

        writer.append("[change_filament_gcode]\n");

        if self.m_is_mk4mmu3 {
            writer.switch_filament_monitoring(true);
        }

        let current_pos = writer.pos_rotated();
        writer
            .feedrate(self.m_travel_speed * 60.) // see https://github.com/prusa3d/PrusaSlicer/issues/5483
            .append(&format!(
                "G1 X{} Y{}{}\n",
                float_to_string_decimal_point(current_pos.x as f64, -1),
                float_to_string_decimal_point(current_pos.y as f64, -1),
                never_skip_tag()
            ));

        writer.set_tool(new_tool); // This outputs nothing, the writer just needs to know the tool has changed.

        writer.flush_planner_queue();
        self.m_current_tool = new_tool;
    }

    /// WipeTower2.cpp:2345-2369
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

    /// WipeTower2.cpp:2410-2417: the speed of the next wiping line.
    fn next_wipe_speed(wipe_speed: f32, target_speed: f32) -> f32 {
        if wipe_speed < 0.34 * target_speed {
            0.375 * target_speed
        } else if (wipe_speed as f64) < 0.377 * target_speed as f64 {
            0.458 * target_speed
        } else if wipe_speed < 0.46 * target_speed {
            0.875 * target_speed
        } else {
            cpp_min(target_speed, wipe_speed + 50.)
        }
    }

    /// WipeTower2.cpp:2393-2395 and 2529-2531. If spare layers are excluded and one or less toolchange has been done, it
    /// must be still the first layer, too. So slow down.
    fn wipe_target_speed(&self) -> f32 {
        if self.is_first_layer() || (self.m_num_tool_changes <= 1 && self.m_no_sparse_layers) {
            self.m_first_layer_speed * 60.
        } else {
            cpp_min(self.m_wipe_tower_max_purge_speed * 60., self.m_infill_speed * 60.)
        }
    }

    /// WipeTower2.cpp:2423-2454 and 2553-2593: goes over the start of the first wiping line once more, so that the blob at
    /// the wall is ironed flat.
    fn iron_wipe_start(&self, writer: &mut WipeTowerWriter2, end_x: f32, wipe_speed: f32) {
        let par = &self.m_filpar[self.m_current_tool];
        let retract_speed = par.retract_speed * 60.;
        let direction = if self.m_left_to_right { 1. } else { -1. };
        let dx = end_x - writer.x();
        let ironing_length = if dx.abs() < 3. { dx.abs() } else { 3. };
        writer.extrude(writer.x() + direction * ironing_length, writer.y(), wipe_speed);
        writer.retract(par.retract_length, retract_speed);
        writer.travel((writer.x() as f64 - direction as f64 * 1.5 * ironing_length as f64) as f32, writer.y(), 600.);
        writer.travel(writer.x() + direction * 0.5 * ironing_length, writer.y(), 240.);
        let pos = Vec2f::new(writer.x() + direction * ironing_length, writer.y());
        writer.spiral_flat_ironing(writer.pos(), par.flat_iron_area, self.m_perimeter_width, FLAT_IRON_SPEED);
        writer.travel_to(pos, wipe_speed);
        writer.retract(-par.retract_length, retract_speed);
    }

    /// WipeTower2.cpp:2490-2499 and 2624-2633
    fn turn_before_the_next_tool(&mut self) {
        if let Some(layer) = self.m_layer_info.map(|i| &self.m_plan[i]) {
            let final_tool_on_layer =
                layer.tool_changes.last().or(layer.local_z_tool_changes.last()).map_or(self.m_current_tool, |tc| tc.new_tool);
            if self.m_current_tool != final_tool_on_layer {
                self.m_left_to_right = !self.m_left_to_right;
            }
        }
    }

    /// WipeTower2.cpp:2372-2503: wipes the newly loaded filament until the end of the assigned wipe area.
    fn toolchange_wipe(&mut self, writer: &mut WipeTowerWriter2, cleaning_box: &BoxCoordinates, wipe_volume: f32) {
        let pw = self.m_perimeter_width;
        // Increase flow on first layer, slow down print.
        writer
            .set_extrusion_flow(self.m_extrusion_flow * if self.is_first_layer() { 1.18 } else { 1. })
            .append("; CP TOOLCHANGE WIPE\n");
        let xl = cleaning_box.ld.x;
        let xr = cleaning_box.rd.x;

        writer.set_extrusion_flow(self.m_extrusion_flow * self.m_extra_flow);
        let line_width = pw * self.m_extra_flow;
        writer.change_analyzer_line_width(line_width);

        // Variables x_to_wipe and traversed_x are here to be able to make sure it always wipes at least the ordered volume,
        // even if it means violating the box. This can later be removed and simply wipe until the end of the assigned area.
        let mut x_to_wipe = volume_to_length(wipe_volume, pw, self.m_layer_height) / self.m_extra_flow;
        // Don't use the extra spacing for the first layer, but do use the spacing resulting from increased flow.
        let dy = if self.is_first_layer() { self.m_extra_flow } else { self.m_extra_spacing_wipe } * pw;
        // All the calculations in all other places take the spacing into account for all the layers.

        let target_speed = self.wipe_target_speed();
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
                wipe_speed = Self::next_wipe_speed(wipe_speed, target_speed);
            }

            let mut traversed_x = writer.x();
            if i == 0 && !writer.get_is_prime() && self.m_use_gap_wall {
                self.iron_wipe_start(writer, if self.m_left_to_right { xr } else { xl }, wipe_speed);
            }
            writer.extrude(if self.m_left_to_right { xr - pw / 2. } else { xl + pw / 2. }, writer.y(), wipe_speed);

            if writer.y() + EPSILON as f32 > cleaning_box.lu.y - 0.5 * line_width {
                break; // in case next line would not fit
            }

            traversed_x -= writer.x();
            x_to_wipe -= traversed_x.abs();
            if x_to_wipe < WT_EPSILON {
                break;
            }
            // stepping to the next line:
            writer.extrude(writer.x(), writer.y() + dy, 0.);
            self.m_left_to_right = !self.m_left_to_right;
            i += 1;
        }

        // We may be going back to the model - wipe the nozzle. If this is followed by finish_layer, this wipe path will be
        // overwritten.
        writer.add_wipe_point(writer.pos());
        writer.add_wipe_point(Vec2f::new(writer.x(), writer.y() - dy));
        writer.add_wipe_point(Vec2f::new(if !self.m_left_to_right { self.m_wipe_tower_width } else { 0. }, writer.y() - dy));

        self.turn_before_the_next_tool();

        writer.set_extrusion_flow(self.m_extrusion_flow); // Reset the extrusion flow.
        writer.change_analyzer_line_width(pw);
    }

    /// WipeTower2.cpp:2505-2637
    fn toolchange_wipe_new(&mut self, writer: &mut WipeTowerWriter2, cleaning_box: &BoxCoordinates, wipe_length: f32, solid_toolchange: bool) {
        let pw = self.m_perimeter_width;
        writer
            .set_extrusion_flow(self.m_extrusion_flow * if self.is_first_layer() { 1.18 } else { self.m_extra_flow })
            .append("; CP TOOLCHANGE WIPE\n");
        let xl = cleaning_box.ld.x;
        let xr = cleaning_box.rd.x;

        writer.change_analyzer_line_width(pw * self.m_extra_flow);

        let mut x_to_wipe = if solid_toolchange { f32::MAX } else { wipe_length };
        let dy = if self.is_first_layer() { self.m_extra_flow } else { self.m_extra_spacing_wipe } * pw;

        let target_speed = if solid_toolchange { self.m_contact_speed } else { self.wipe_target_speed() };
        let mut wipe_speed = 0.33 * target_speed;

        self.m_left_to_right = (self.m_cur_layer_id + 3) % 4 >= 2;
        let is_from_up = self.m_cur_layer_id % 2 == 1;

        let mut i = 0;
        loop {
            if i != 0 {
                wipe_speed = Self::next_wipe_speed(wipe_speed, target_speed);
            }

            // BBS: add ironing after extruding start. A solid change is neither ironed along the line nor flat, and the flat
            // ironing is on wherever the one along the line is.
            let end_x = if self.m_left_to_right { xr } else { xl };
            if i == 0 && self.m_use_gap_wall && !writer.get_is_prime() && !solid_toolchange {
                self.iron_wipe_start(writer, end_x, wipe_speed);
            }
            writer.extrude(end_x, writer.y(), wipe_speed);

            if !is_from_up && writer.y() + dy - EPSILON as f32 > cleaning_box.lu.y - pw {
                break; // in case next line would not fit
            }

            // Because the top of the clean box cannot have wiring, but the bottom can have wiring.
            if is_from_up && writer.y() - dy + (EPSILON as f32) < cleaning_box.ld.y {
                break;
            }

            x_to_wipe -= xr - xl;
            if x_to_wipe < WT_EPSILON {
                break;
            }
            // stepping to the next line:
            writer.extrude(writer.x(), if is_from_up { writer.y() - dy } else { writer.y() + dy }, 0.);

            self.m_left_to_right = !self.m_left_to_right;
            i += 1;
        }

        writer.add_wipe_point(writer.pos());
        writer.add_wipe_point(Vec2f::new(if !self.m_left_to_right { self.m_wipe_tower_width } else { 0. }, writer.y()));

        self.turn_before_the_next_tool();

        writer.set_extrusion_flow(self.m_extrusion_flow); // Reset the extrusion flow.
        writer.change_analyzer_line_width(pw);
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
