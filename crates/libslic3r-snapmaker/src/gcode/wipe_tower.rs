//! Snapmaker Orca's `GCode/WipeTower.cpp` and `WipeTower.hpp`: the prime tower of Bambu Lab's printers, and the result
//! types which both prime towers hand to the G-code writer. `writer.rs` holds the tower's G-code writer.

mod writer;

use crate::config_access::ConfigAccess;
use crate::extruder::{cpp_max, cpp_min};
use crate::gcode::g_code_processor::ETags;
use crate::gcode::wipe_tower2::{volume_to_length, SQUISH, WT_EPSILON};
use crate::print_config::flow_variant::{ConfigFlowDomain, FlowValue};
use libslic3r::config::ConfigEnum;
use libslic3r::gcode::wipe_tower::{align_ceil, align_floor, align_round, is_valid_gcode};
use libslic3r::libslic3r::EPSILON;
use libslic3r::locales_utils::float_to_string_decimal_point;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_config::enums::TimelapseType;
use writer::{tag, WipeTowerWriter};

pub use libslic3r::gcode::wipe_tower::{BoxCoordinates, Extrusion, Vec2f};

/// WipeTower.hpp:40-48 `struct NozzleChangeResult`
#[derive(Debug, Clone, Default)]
pub struct NozzleChangeResult {
    pub gcode: String,
    /// rotated
    pub start_pos: Vec2f,
    pub end_pos: Vec2f,
    /// not rotated
    pub origin_start_pos: Vec2f,
    pub wipe_path: Vec<Vec2f>,
    pub is_extruder_change: bool,
}

/// WipeTower.hpp:50-114 `struct ToolChangeResult`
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
    pub force_travel: bool,
}

impl ToolChangeResult {
    /// WipeTower.hpp:100-111: the total length of the extrusions.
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

/// WipeTower.hpp:304: desired line width (oval) in multiples of nozzle diameter.
const WIDTH_TO_NOZZLE_RATIO: f32 = 1.25;

/// `WipeTower::min_depth_per_height`, WipeTower.cpp:601-603: the height of the prime tower and its least depth.
const MIN_DEPTH_PER_HEIGHT: [(f32, f32); 2] = [(100., 20.), (250., 40.)];

/// WipeTower.cpp:1571-1590
fn merge_tcr(first: ToolChangeResult, second: ToolChangeResult) -> ToolChangeResult {
    let mut out = first;
    if out.end_pos != second.start_pos {
        out.gcode += &format!(
            "G1 X{} Y{} F7200\n",
            float_to_string_decimal_point(second.start_pos.x as f64, 3),
            float_to_string_decimal_point(second.start_pos.y as f64, 3)
        );
    }
    out.gcode += &second.gcode;
    out.extrusions.extend(second.extrusions);
    out.end_pos = second.end_pos;
    out.wipe_path = second.wipe_path;
    out.new_tool = second.new_tool;
    out.purge_volume += second.purge_volume;
    out
}

/// WipeTower.hpp:268-290 `struct FilamentParameters`, without the ramming, cooling and loading values that only code the
/// pinned source compiles out sets and reads.
#[derive(Debug, Clone)]
pub struct FilamentParameters {
    pub material: String,
    pub is_soluble: bool,
    pub is_support: bool,
    pub nozzle_temperature: i32,
    pub nozzle_temperature_initial_layer: i32,
    pub max_e_speed: f32,
    pub nozzle_diameter: f32,
    pub filament_area: f32,
}

/// WipeTower.hpp:402-417 `struct WipeTowerInfo::ToolChange`
#[derive(Debug, Clone)]
struct ToolChange {
    old_tool: usize,
    new_tool: usize,
    required_depth: f32,
    wipe_volume: f32,
    wipe_length: f32,
    purge_volume: f32,
}

/// WipeTower.hpp:401-430 `struct WipeTowerInfo`: the tool changes of a layer.
#[derive(Debug, Clone)]
struct WipeTowerInfo {
    /// z position of the layer
    z: f32,
    /// layer height
    height: f32,
    /// depth of the layer based on all layers above
    depth: f32,
    extra_spacing: f32,
    extruder_fill: bool,
    tool_changes: Vec<ToolChange>,
}

impl WipeTowerInfo {
    fn new(z: f32, height: f32) -> Self {
        Self { z, height, depth: 0., extra_spacing: 1., extruder_fill: true, tool_changes: Vec::new() }
    }

    fn toolchanges_depth(&self) -> f32 {
        self.tool_changes.iter().fold(0., |sum, a| sum + a.required_depth)
    }
}

/// WipeTower.hpp:21-448 `class WipeTower`: the prime tower of Bambu Lab's printers.
///
/// `m_layer_info`, an iterator into the plan in the C++, is an index here: `None` is `m_plan.end()`, its value until the
/// tower is generated. `m_current_shape` is always `SHAPE_NORMAL` in the C++, so the shifts of a reversed layer are left
/// out, and so is what the class stores and does not read: the shape of the bed, the wiping matrix, the rotation and the
/// values of a single extruder with several filaments.
///
/// Left out, since only code that the pinned source compiles out calls them: `save_on_last_wipe`, `prime` (it returns
/// nothing) and `toolchange_Unload` and `toolchange_Load`, whose bodies are compiled out.
pub struct WipeTower {
    m_enable_timelapse_print: bool,
    /// Left front corner of the wipe tower in mm.
    m_wipe_tower_pos: Vec2f,
    m_wipe_tower_width: f32,
    m_wipe_tower_depth: f32,
    m_wipe_tower_height: f32,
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
    m_travel_speed: f32,
    m_first_layer_speed: f32,
    m_first_layer_idx: Option<usize>,
    m_cur_layer_id: usize,
    m_bridging: f32,
    m_no_sparse_layers: bool,
    m_adhesion: bool,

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

    /// Current y position at the wipe tower.
    m_depth_traversed: f32,
    m_current_layer_finished: bool,
    m_left_to_right: bool,
    m_extra_spacing: f32,

    /// Stores information about all layers and toolchanges for the future wipe tower (filled by plan_toolchange(...))
    m_plan: Vec<WipeTowerInfo>,
    m_layer_info: Option<usize>,

    /// Stores information about used filament length per extruder:
    m_used_filament_length: Vec<f32>,
}

impl WipeTower {
    /// WipeTower.cpp:605-667. The origin of the plate and the prime volume, two parameters of the C++, are not read.
    pub fn new(config: &DynamicPrintConfig, plate_idx: usize, initial_tool: usize, wipe_tower_height: f32) -> Self {
        // Read absolute value of first layer speed, if given as percentage, it is taken over following default.
        let mut first_layer_speed = config.floats("initial_layer_speed")[0] as f32;
        if first_layer_speed == 0. {
            // just to make sure autospeed doesn't break it.
            first_layer_speed = 60. / 2.;
        }
        Self {
            m_enable_timelapse_print: config.int("timelapse_type") == TimelapseType::TlSmooth.to_int(),
            m_wipe_tower_pos: Vec2f::new(
                config.float_at("wipe_tower_x", plate_idx) as f32,
                config.float_at("wipe_tower_y", plate_idx) as f32,
            ),
            m_wipe_tower_width: config.float("prime_tower_width") as f32,
            m_wipe_tower_depth: 0.,
            m_wipe_tower_height: wipe_tower_height,
            m_wipe_tower_brim_width: config.float("prime_tower_brim_width") as f32,
            m_wipe_tower_brim_width_real: 0.,
            m_internal_rotation: 0.,
            m_y_shift: 0.,
            m_z_pos: 0.,
            m_layer_height: 0.,
            m_travel_speed: config.flow_float("travel_speed", ConfigFlowDomain::Process, initial_tool as u32) as f32,
            m_first_layer_speed: first_layer_speed,
            m_first_layer_idx: None,
            m_cur_layer_id: 0,
            m_bridging: 10.,
            m_no_sparse_layers: config.boolean("wipe_tower_no_sparse_layers"),
            m_adhesion: true,
            m_perimeter_width: 0.4 * WIDTH_TO_NOZZLE_RATIO,
            m_extrusion_flow: 0.038,
            m_filpar: Vec::new(),
            m_num_layer_changes: 0,
            m_num_tool_changes: 0,
            m_current_tool: initial_tool,
            m_depth_traversed: 0.,
            m_current_layer_finished: false,
            m_left_to_right: true,
            m_extra_spacing: 1.,
            m_plan: Vec::new(),
            m_layer_info: None,
            m_used_filament_length: Vec::new(),
        }
    }

    /// WipeTower.cpp:671-725. The filaments are set in the order of their numbers.
    pub fn set_extruder(&mut self, idx: usize, config: &DynamicPrintConfig) {
        let wipe_tower_filament = config.int("wipe_tower_filament");
        // all extruders are assumed to have the same filament diameter at this point
        let diameter = config.float_at("filament_diameter", idx);
        let nozzle_diameter = config.float_at("nozzle_diameter", idx) as f32;
        self.m_filpar.push(FilamentParameters {
            material: config.string_at("filament_type", idx).to_string(),
            is_soluble: if wipe_tower_filament == 0 {
                config.bool_at("filament_soluble", idx)
            } else {
                idx as i64 != wipe_tower_filament as i64 - 1
            },
            is_support: config.bool_at("filament_is_support", idx),
            nozzle_temperature: config.flow_int("nozzle_temperature", ConfigFlowDomain::Filament, idx as u32),
            nozzle_temperature_initial_layer: config.flow_int("nozzle_temperature_initial_layer", ConfigFlowDomain::Filament, idx as u32),
            max_e_speed: f32::MAX,
            nozzle_diameter, // to be used in future with (non-single) multiextruder MM
            filament_area: (std::f64::consts::PI / 4. * (diameter * diameter)) as f32,
        });

        let max_vol_speed = config.flow_float("filament_max_volumetric_speed", ConfigFlowDomain::Filament, idx as u32) as f32;
        if max_vol_speed != 0. {
            self.m_filpar[idx].max_e_speed = max_vol_speed / self.filament_area();
        }

        self.m_perimeter_width = nozzle_diameter * WIDTH_TO_NOZZLE_RATIO; // all extruders are now assumed to have the same diameter

        // makes sure that the vector is big enough so we don't have to check later
        let len = self.m_used_filament_length.len().max(idx + 1);
        self.m_used_filament_length.resize(len, 0.);
    }

    /// WipeTower.hpp:306-308: all extruders are assumed to have the same filament diameter at this point.
    fn filament_area(&self) -> f32 {
        self.m_filpar[0].filament_area
    }

    /// WipeTower.hpp:378
    fn is_first_layer(&self) -> bool {
        // Before the tower is generated the plan is empty and its end has the index zero.
        self.m_first_layer_idx == Some(self.m_layer_info.unwrap_or(self.m_plan.len()))
    }

    /// WipeTower.hpp:250-254: the flow that gives the required line width for the given layer height.
    fn extrusion_flow(&self, layer_height: f32) -> f32 {
        layer_height * (-layer_height).mul_add(SQUISH, self.m_perimeter_width) / self.filament_area()
    }

    fn get_extrusion_flow(&self) -> f32 {
        self.m_extrusion_flow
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
    pub fn get_layer_height(&self) -> f32 {
        self.m_layer_height
    }
    /// The wipe tower position.
    pub fn position(&self) -> Vec2f {
        self.m_wipe_tower_pos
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

    /// WipeTower.hpp:174-178
    pub fn set_last_layer_extruder_fill(&mut self, extruder_fill: bool) {
        if let Some(back) = self.m_plan.last_mut() {
            back.extruder_fill = extruder_fill;
        }
    }

    /// WipeTower.hpp:185-218: switches to the next layer. The number of tool changes and whether this is the last layer, two
    /// parameters of the C++, are not read, and no call says that it is the first one.
    pub fn set_layer(&mut self, print_z: f32, layer_height: f32) {
        self.m_z_pos = print_z;
        self.m_layer_height = layer_height;
        self.m_depth_traversed = 0.;
        self.m_current_layer_finished = false;
        self.m_num_layer_changes += 1;

        // Calculate extrusion flow from desired line width, nozzle diameter, filament diameter and layer_height:
        if layer_height >= 0. {
            self.m_extrusion_flow = self.extrusion_flow(layer_height);
        }

        // Advance m_layer_info iterator, making sure we got it right
        if let Some(mut idx) = self.m_layer_info {
            while self.m_plan[idx].z < print_z - WT_EPSILON && idx + 1 != self.m_plan.len() {
                idx += 1;
            }
            self.m_layer_info = Some(idx);
        }
    }

    /// The writer every function begins with.
    fn new_writer(&self) -> WipeTowerWriter {
        let mut writer = WipeTowerWriter::new(self.m_layer_height, self.m_perimeter_width, &self.m_filpar);
        writer
            .set_extrusion_flow(self.m_extrusion_flow)
            .set_initial_tool(self.m_current_tool)
            .set_y_shift(self.m_y_shift);
        writer
    }

    /// The current tool's part of the used filament grows by what the writer extruded.
    fn count_used_filament(&mut self, writer: &mut WipeTowerWriter) {
        if let Some(length) = self.m_used_filament_length.get_mut(self.m_current_tool) {
            *length += writer.get_and_reset_used_filament_length();
        }
    }

    /// WipeTower.cpp:577-598. No call of the C++ is one of a priming extrusion.
    fn construct_tcr(&self, writer: WipeTowerWriter, old_tool: usize, is_finish: bool, purge_volume: f32) -> ToolChangeResult {
        let (elapsed_time, start_pos, end_pos) = (writer.elapsed_time(), writer.start_pos_rotated(), writer.pos_rotated());
        let (gcode, extrusions, wipe_path) = writer.into_gcode();
        ToolChangeResult {
            priming: false,
            initial_tool: old_tool as i32,
            new_tool: self.m_current_tool as i32,
            print_z: self.m_z_pos,
            layer_height: self.m_layer_height,
            elapsed_time,
            start_pos,
            end_pos,
            gcode,
            extrusions,
            wipe_path,
            is_finish_first: is_finish,
            purge_volume,
            ..Default::default()
        }
    }

    /// The plan of the current layer.
    fn layer_info(&self) -> &WipeTowerInfo {
        // The tower is only drawn once `generate` has set the layer.
        &self.m_plan[self.m_layer_info.unwrap_or(0)]
    }

    /// WipeTower.cpp:740-858. Without a tool the filament is only unloaded.
    pub fn tool_change(&mut self, tool: Option<usize>, extrude_perimeter: bool) -> ToolChangeResult {
        let old_tool = self.m_current_tool;
        let pw = self.m_perimeter_width;

        // Finds this toolchange info
        let change = tool.and_then(|tool| self.layer_info().tool_changes.iter().find(|b| b.new_tool == tool));
        let (wipe_length, wipe_depth, purge_volume) = change.map_or((0., 0., 0.), |b| (b.wipe_length, b.required_depth, b.purge_volume));

        let cleaning_box = BoxCoordinates::from_pos(
            Vec2f::new(pw, pw),
            self.m_wipe_tower_width - 2. * pw,
            if tool.is_some() { wipe_depth + self.m_depth_traversed - pw } else { self.m_wipe_tower_depth - pw },
        );

        let mut writer = self.new_writer();
        writer
            .append(";--------------------\n; CP TOOLCHANGE START\n")
            .comment_with_value(" toolchange #", self.m_num_tool_changes as i32 + 1); // the number is zero-based

        if let Some(tool) = tool {
            let material = self.m_filpar.get(self.m_current_tool).map_or("(NONE)", |par| &par.material);
            writer
                .append(&format!("; material : {material} -> {}\n", self.m_filpar[tool].material))
                .append(";--------------------\n");
        }
        writer.speed_override(100);

        let initial_position = cleaning_box.ld + Vec2f::new(0., self.m_depth_traversed);
        let (width, depth, rotation) = (self.m_wipe_tower_width, self.m_wipe_tower_depth, self.m_internal_rotation);
        writer.set_initial_position(initial_position, width, depth, rotation);

        if let Some(tool) = tool {
            // This is not the last change.
            writer.append(&format!(";{}\n", tag(ETags::WipeTowerStart)));
            self.toolchange_change(&mut writer, tool);
            if extrude_perimeter {
                let wt_box = BoxCoordinates::from_pos(Vec2f::zero(), width, self.layer_info().depth + pw);
                // align the perimeter
                let pos = [wt_box.ld, wt_box.rd, wt_box.ru, wt_box.lu][self.m_cur_layer_id % 4];
                writer.set_initial_position(pos, width, depth, rotation);
                writer.rectangle_box(&self.align_perimeter(&wt_box), 0.);
            }
            writer.travel_to(Vec2f::zero(), 0.).travel_to(initial_position, 0.);
            // Wipe the newly loaded filament until the end of the assigned wipe area.
            self.toolchange_wipe(&mut writer, &cleaning_box, wipe_length);
            writer.append(&format!(";{}\n", tag(ETags::WipeTowerEnd)));
            self.m_num_tool_changes += 1;
        }

        self.m_depth_traversed += wipe_depth;

        writer
            .feedrate(self.m_travel_speed * 60.)
            .flush_planner_queue()
            .reset_extruder()
            .append("; CP TOOLCHANGE END\n;------------------\n\n\n");

        // Ask our writer about how much material was consumed:
        self.count_used_filament(&mut writer);

        self.construct_tcr(writer, old_tool, false, purge_volume)
    }

    /// WipeTower.cpp:1001-1034 `toolchange_Change`: changes the tool.
    fn toolchange_change(&mut self, writer: &mut WipeTowerWriter, new_tool: usize) {
        // Ask the writer about how much of the old filament we consumed:
        self.count_used_filament(writer);

        // This is where we want to place the custom gcodes. We will use placeholders for this.
        // These will be substituted by the actual gcodes when the gcode is generated.
        writer.append("[filament_end_gcode]\n").append("[change_filament_gcode]\n");

        // The toolchange Tn command will be inserted later, only in case that the user does
        // not provide a custom toolchange gcode.
        writer.set_tool(new_tool); // This outputs nothing, the writer just needs to know the tool has changed.
        writer.append("[filament_start_gcode]\n").flush_planner_queue();
        self.m_current_tool = new_tool;
    }

    /// WipeTower.cpp:1068-1174 `toolchange_Wipe`: wipes the newly loaded filament until the end of the assigned wipe area.
    fn toolchange_wipe(&mut self, writer: &mut WipeTowerWriter, cleaning_box: &BoxCoordinates, wipe_length: f32) {
        // Increase flow on first layer, slow down print.
        let first_layer = self.is_first_layer();
        writer
            .set_extrusion_flow(self.m_extrusion_flow * if first_layer { 1.15 } else { 1. })
            .append("; CP TOOLCHANGE WIPE\n");

        // BBS: add the note for gcode-check, when the flow changed, the width should follow the change
        if first_layer {
            writer.change_analyzer_line_width(1.15 * self.m_perimeter_width as f64);
        }

        let xl = cleaning_box.ld.x;
        let xr = cleaning_box.rd.x;

        // x_to_wipe is here to be able to make sure it always wipes at least the ordered volume, even if it means violating
        // the box.
        let mut x_to_wipe = wipe_length;
        let dy = self.layer_info().extra_spacing * self.m_perimeter_width;

        let target_speed: f32 = if first_layer { cpp_min(self.m_first_layer_speed * 60., 4800.) } else { 4800. };
        let mut wipe_speed = 0.33 * target_speed;

        self.m_left_to_right = true;

        let mut need_change_flow = false;
        // now the wiping itself:
        for i in 0.. {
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

            // BBS: check the bridging area and use the bridge flow
            if need_change_flow || self.need_thick_bridge_flow(writer.y()) {
                writer.set_extrusion_flow(self.extrusion_flow(0.2)).change_analyzer_layer_height(0.2);
                need_change_flow = true;
            }

            // `wipe_tower_wall_infill_overlap` is zero
            writer.extrude(if self.m_left_to_right { xr } else { xl }, writer.y(), wipe_speed);

            // BBS: recover the flow in non-bridging area
            if need_change_flow {
                writer.set_extrusion_flow(self.m_extrusion_flow).change_analyzer_layer_height(self.m_layer_height as f64);
            }

            if writer.y() - EPSILON as f32 > cleaning_box.lu.y {
                break; // in case next line would not fit
            }

            x_to_wipe -= xr - xl;
            if x_to_wipe < WT_EPSILON {
                break;
            }
            // stepping to the next line:
            writer.extrude(writer.x(), writer.y() + dy, 0.);
            self.m_left_to_right = !self.m_left_to_right;
        }

        // We may be going back to the model - wipe the nozzle. If this is followed
        // by finish_layer, this wipe path will be overwritten.
        let end = writer.pos();
        writer.add_wipe_point(end).add_wipe_point(Vec2f::new(if self.m_left_to_right { 0. } else { self.m_wipe_tower_width }, end.y));

        if self.layer_info().tool_changes.last().is_some_and(|back| self.m_current_tool != back.new_tool) {
            self.m_left_to_right = !self.m_left_to_right;
        }

        writer.set_extrusion_flow(self.m_extrusion_flow); // Reset the extrusion flow.
        // BBS: add the note for gcode-check when the flow changed
        if first_layer {
            writer.change_analyzer_line_width(self.m_perimeter_width as f64);
        }
    }

    /// WipeTower.cpp:1179-1198
    fn align_perimeter(&self, perimeter_box: &BoxCoordinates) -> BoxCoordinates {
        let mut aligned_box = *perimeter_box;
        let pw = self.m_perimeter_width;
        let spacing = self.m_extra_spacing * pw;

        let up = align_ceil(perimeter_box.lu.y - pw, spacing) + pw;
        let up = cpp_min(up, self.m_wipe_tower_depth);

        let down = align_floor(perimeter_box.ld.y - pw, spacing) + pw;
        let down = cpp_max(down, -self.m_y_shift);

        aligned_box.lu.y = up;
        aligned_box.ru.y = up;
        aligned_box.ld.y = down;
        aligned_box.rd.y = down;
        aligned_box
    }

    /// The speed of the walls and the fill of a layer, 1219 and 1708, and the area beside the tool changes, 1220-1222 and
    /// 1709-1710. BBS: speed up perimeter speed to 90mm/s for non-first layer
    fn finish_feedrate_and_fill_box(&self) -> (f32, BoxCoordinates) {
        let pw = self.m_perimeter_width;
        // Slow down on the 1st layer.
        let feedrate = if self.is_first_layer() {
            cpp_min(self.m_first_layer_speed * 60., 5400.)
        } else {
            cpp_min(60. * self.m_filpar[self.m_current_tool].max_e_speed / self.m_extrusion_flow, 5400.)
        };
        let fill_box_y = self.layer_info().toolchanges_depth() + pw;
        let fill_box =
            BoxCoordinates::from_pos(Vec2f::new(pw, fill_box_y), self.m_wipe_tower_width - 2. * pw, self.layer_info().depth - fill_box_y);
        (feedrate, fill_box)
    }

    /// WipeTower.cpp:1200-1362: fills the unfilled space with a sparse infill.
    fn finish_layer(&mut self, extrude_perimeter: bool, extruder_fill: bool) -> ToolChangeResult {
        self.m_current_layer_finished = true;

        let old_tool = self.m_current_tool;
        let pw = self.m_perimeter_width;
        let first_layer = self.is_first_layer();

        let mut writer = self.new_writer();
        writer.append(&format!(";{}\n", tag(ETags::WipeTowerStart)));

        let (feedrate, fill_box) = self.finish_feedrate_and_fill_box();
        writer.set_initial_position(
            if self.m_left_to_right { fill_box.ru } else { fill_box.lu }, // so there is never a diagonal travel
            self.m_wipe_tower_width,
            self.m_wipe_tower_depth,
            self.m_internal_rotation,
        );

        let toolchanges_on_layer = self.layer_info().toolchanges_depth() > WT_EPSILON;

        // inner perimeter of the sparse section, if there is space for it:
        if fill_box.ru.y - fill_box.rd.y > pw - WT_EPSILON {
            writer.rectangle_fill_box(self, fill_box.ld, fill_box.rd.x - fill_box.ld.x, fill_box.ru.y - fill_box.rd.y, feedrate);
        }

        // Extrude infill to support the material to be printed above.
        let dy = fill_box.lu.y - fill_box.ld.y - pw;
        let mut left = fill_box.lu.x + 2. * pw;
        let mut right = fill_box.ru.x - 2. * pw;
        let mut finish_rect_wipe_path = None;
        if extruder_fill && dy > pw {
            writer
                .travel_to(fill_box.ld + Vec2f::new(pw * 2., 0.), 0.)
                .append(";--------------------\n; CP EMPTY GRID START\n")
                .comment_with_value(" layer #", self.m_num_layer_changes as i32 + 1);

            // Is there a soluble filament wiped/rammed at the next layer?
            // If so, the infill should not be sparse.
            let mut solid_infill = self.m_layer_info.and_then(|idx| self.m_plan.get(idx + 1)).is_some_and(|next| {
                next.tool_changes.iter().any(|tch| self.m_filpar[tch.new_tool].is_soluble || self.m_filpar[tch.old_tool].is_soluble)
            });
            solid_infill |= first_layer && self.m_adhesion;

            if solid_infill {
                let mut sparse_factor = 1.5; // 1=solid, 2=every other line, etc.
                if first_layer {
                    // the infill should touch perimeters
                    left -= pw;
                    right += pw;
                    sparse_factor = 1.;
                }
                let mut y = fill_box.ld.y + pw;
                let n = (dy / (pw * sparse_factor)) as i32;
                let spacing = (dy - pw) / (n - 1) as f32;
                for i in 0..n {
                    writer.extrude(writer.x(), y, feedrate).extrude(if i % 2 != 0 { left } else { right }, y, 0.);
                    y += spacing;
                }
                writer.extrude(writer.x(), fill_box.lu.y, 0.);
            } else {
                // Extrude an inverse U at the left of the region and the sparse infill.
                writer.extrude_to(fill_box.lu + Vec2f::new(pw * 2., 0.), feedrate);

                let n = 1 + ((right - left) / self.m_bridging) as i32;
                let dx = (right - left) / n as f32;
                for i in 1..=n {
                    let x = dx.mul_add(i as f32, left);
                    writer.travel(x, writer.y(), 0.);
                    writer.extrude(x, if i % 2 != 0 { fill_box.rd.y } else { fill_box.ru.y }, 0.);
                }
                // BBS: add wipe_path for this case: only with finish rectangle
                let end = Vec2f::new(dx.mul_add(n as f32, left), if n % 2 != 0 { fill_box.ru.y } else { fill_box.rd.y });
                finish_rect_wipe_path = Some((writer.pos(), end));
            }

            writer.append("; CP EMPTY GRID END\n;------------------\n\n\n\n\n\n\n");
        }

        // outer perimeter (always):
        let mut wt_box = BoxCoordinates::from_pos(Vec2f::zero(), self.m_wipe_tower_width, self.layer_info().depth + pw);
        wt_box = self.align_perimeter(&wt_box);
        if extrude_perimeter {
            writer.rectangle_box(&wt_box, feedrate);
        }

        // brim chamfer
        let spacing = (-self.m_layer_height).mul_add((1. - std::f64::consts::FRAC_PI_4) as f32, pw);
        // How many perimeters shall the brim have?
        let mut loops_num = ((self.m_wipe_tower_brim_width + spacing / 2.) / spacing) as i32;
        let max_chamfer_width: f32 = 3.;
        if !first_layer {
            // stop print chamfer if depth changes
            if self.layer_info().depth != self.m_plan[0].depth {
                loops_num = 0;
            } else {
                // limit max chamfer width to 3 mm
                let chamfer_loops_num = (max_chamfer_width / spacing) as i32;
                // Without a first layer its index is -1.
                let dist_to_1st = self.m_layer_info.unwrap_or(0) as i32 - self.m_first_layer_idx.map_or(-1, |idx| idx as i32);
                loops_num = loops_num.min(chamfer_loops_num) - dist_to_1st;
            }
        }

        if loops_num > 0 {
            let mut b = wt_box;
            for _ in 0..loops_num {
                b.expand(spacing);
                writer.rectangle_box(&b, 0.);
            }

            if first_layer {
                // Save actual brim width to be later passed to the Print object, which will use it
                // for skirt calculation and pass it to GLCanvas for precise preview box
                self.m_wipe_tower_brim_width_real = wt_box.ld.x - b.ld.x + spacing / 2.;
            }
            wt_box = b;
        }

        // Now prepare future wipe. box contains rectangle that was extruded last (ccw).
        let mut target = next_corner(writer.pos(), &wt_box);

        // BBS: add wipe_path for this case: only with finish rectangle
        if let Some((_, end)) = finish_rect_wipe_path.filter(|(start, _)| *start == writer.pos()) {
            target = end;
        }

        let end = writer.pos();
        writer.add_wipe_point(end).add_wipe_point(target);
        writer.append(&format!(";{}\n", tag(ETags::WipeTowerEnd)));

        // Ask our writer about how much material was consumed.
        // Skip this in case the layer is sparse and config option to not print sparse layers is enabled.
        if !self.m_no_sparse_layers || toolchanges_on_layer {
            self.count_used_filament(&mut writer);
        }

        self.construct_tcr(writer, old_tool, true, 0.)
    }

    /// WipeTower.cpp:1365-1411: appends a toolchange into m_plan and calculates neccessary depth of the corresponding box
    pub fn plan_toolchange(&mut self, z_par: f32, layer_height_par: f32, old_tool: usize, new_tool: usize, wipe_volume: f32, purge_volume: f32) {
        if self.m_plan.last().is_none_or(|back| back.z + WT_EPSILON < z_par) {
            // if we moved to a new layer, we'll add it to m_plan first
            self.m_plan.push(WipeTowerInfo::new(z_par, layer_height_par));
        }

        if self.m_first_layer_idx.is_none() && (!self.m_no_sparse_layers || old_tool != new_tool) {
            self.m_first_layer_idx = Some(self.m_plan.len() - 1);
        }

        if old_tool == new_tool {
            // new layer without toolchanges - we are done
            return;
        }

        // this is an actual toolchange - let's calculate depth to reserve on the wipe tower
        let width = self.m_wipe_tower_width - 2. * self.m_perimeter_width;

        // BBS: if the wipe tower width is too small, the depth will be infinity
        if width as f64 <= EPSILON {
            return;
        }

        let wipe_length = volume_to_length(wipe_volume, self.m_perimeter_width, layer_height_par);
        let required_depth = (wipe_length / width).ceil() * self.m_perimeter_width;
        if let Some(back) = self.m_plan.last_mut() {
            back.tool_changes.push(ToolChange { old_tool, new_tool, required_depth, wipe_volume, wipe_length, purge_volume });
        }
    }

    /// WipeTower.cpp:1421-1456: the least depth of a tower of this height.
    fn min_wipe_tower_depth(&self) -> f32 {
        let height = self.m_wipe_tower_height;
        let mut min_wipe_tower_depth = 0.;
        for (i, &(first, second)) in MIN_DEPTH_PER_HEIGHT.iter().enumerate() {
            // This is the case that wipe tower height is lower than the first min_depth_to_height member.
            if first >= height {
                min_wipe_tower_depth = second;
                break;
            }

            // If curr_height_to_depth is the last member, use its min_depth.
            let Some(&(next_first, next_second)) = MIN_DEPTH_PER_HEIGHT.get(i + 1) else {
                min_wipe_tower_depth = second;
                break;
            };

            // If wipe tower height is between the current and next member, set the min_depth as linear interpolation between them
            if next_first > height {
                let height_diff = next_first - first;
                let depth_diff = next_second - second;
                min_wipe_tower_depth = ((height - first) / height_diff).mul_add(depth_diff, second);
                break;
            }
        }
        min_wipe_tower_depth
    }

    /// WipeTower.cpp:1415-1524: calculates the depths of all layers and propagates them downwards.
    fn plan_tower(&mut self) {
        let pw = self.m_perimeter_width;
        // calculate extra spacing
        let mut max_depth = self.m_plan.iter().fold(0., |max, info| cpp_max(max, info.toolchanges_depth()));
        let min_wipe_tower_depth = self.min_wipe_tower_depth();

        if self.m_enable_timelapse_print && (max_depth as f64) < EPSILON {
            max_depth = min_wipe_tower_depth;
        }

        self.m_extra_spacing =
            if max_depth as f64 + EPSILON < min_wipe_tower_depth as f64 { min_wipe_tower_depth / max_depth } else { 1. };

        for (idx, info) in self.m_plan.iter_mut().enumerate() {
            if idx == 0 && self.m_extra_spacing as f64 > 1. + EPSILON {
                // apply solid fill for the first layer
                info.extra_spacing = 1.;
                for toolchange in &mut info.tool_changes {
                    let x_to_wipe = volume_to_length(toolchange.wipe_volume, pw, info.height);
                    let line_len = self.m_wipe_tower_width - 2. * pw;
                    let x_to_wipe_new = x_to_wipe * self.m_extra_spacing;
                    let x_to_wipe_new = (x_to_wipe_new / line_len).floor() * line_len;
                    let x_to_wipe_new = cpp_max(x_to_wipe_new, x_to_wipe);

                    let line_count = ((x_to_wipe_new - WT_EPSILON) / line_len).ceil() as i32;
                    toolchange.required_depth = line_count as f32 * pw;
                    toolchange.wipe_volume = x_to_wipe_new / x_to_wipe * toolchange.wipe_volume;
                    toolchange.wipe_length = x_to_wipe_new;
                }
            } else {
                info.extra_spacing = self.m_extra_spacing;
                for toolchange in &mut info.tool_changes {
                    toolchange.required_depth *= self.m_extra_spacing;
                    toolchange.wipe_length = volume_to_length(toolchange.wipe_volume, pw, info.height);
                }
            }
        }

        // Calculate m_wipe_tower_depth (maximum depth for all the layers) and propagate depths downwards
        self.m_wipe_tower_depth = 0.;
        for layer in &mut self.m_plan {
            layer.depth = 0.;
        }

        for layer_index in (0..self.m_plan.len()).rev() {
            let layer = &mut self.m_plan[layer_index];
            let mut this_layer_depth = cpp_max(layer.depth, layer.toolchanges_depth());
            if self.m_enable_timelapse_print && (this_layer_depth as f64) < EPSILON {
                this_layer_depth = min_wipe_tower_depth;
            }

            layer.depth = this_layer_depth;

            if this_layer_depth > self.m_wipe_tower_depth - pw {
                self.m_wipe_tower_depth = this_layer_depth + pw;
            }

            for below in self.m_plan[..layer_index].iter_mut().rev() {
                if below.depth - this_layer_depth < 2. * pw {
                    below.depth = this_layer_depth;
                }
            }
        }

        if self.m_enable_timelapse_print {
            let max_depth_for_all = self.m_plan[0].depth;
            for layer in &mut self.m_plan {
                layer.depth = max_depth_for_all;
            }
        }
    }

    /// WipeTower.cpp:1560-1567: the index of the first toolchange that switches to a non-soluble and non-support extruder.
    fn first_toolchange_to_nonsoluble_nonsupport(&self, tool_changes: &[ToolChange]) -> Option<usize> {
        tool_changes.iter().position(|change| !self.m_filpar[change.new_tool].is_soluble && !self.m_filpar[change.new_tool].is_support)
    }

    /// WipeTower.cpp:1593-1693: processes vector m_plan and calls respective functions to generate G-code for the wipe tower.
    /// Returns the results of each layer.
    pub fn generate(&mut self) -> Vec<Vec<ToolChangeResult>> {
        let mut result = Vec::new();
        if self.m_plan.is_empty() {
            return result;
        }

        self.m_extra_spacing = 1.;
        self.plan_tower();
        self.m_layer_info = Some(0);

        // we don't know which extruder to start with - we'll set it according to the first toolchange
        if let Some(first) = self.m_plan.iter().find_map(|layer| layer.tool_changes.first()) {
            self.m_current_tool = first.old_tool;
        }

        self.m_used_filament_length.fill(0.); // reset used filament stats

        for index in 0..self.m_plan.len() {
            let layer = self.m_plan[index].clone();
            self.m_cur_layer_id = index;
            self.set_layer(layer.z, layer.height);

            let depth = self.layer_info().depth;
            if depth < self.m_perimeter_width {
                continue;
            }

            if depth < self.m_wipe_tower_depth - self.m_perimeter_width {
                // align y shift to perimeter width
                let dy = self.m_extra_spacing * self.m_perimeter_width;
                self.m_y_shift = align_round((self.m_wipe_tower_depth - depth) / 2., dy);
            }

            let mut layer_result: Vec<ToolChangeResult> = Vec::new();
            let timelapse = self.m_enable_timelapse_print;
            let idx = self.first_toolchange_to_nonsoluble_nonsupport(&layer.tool_changes);
            let mut finish_layer_tcr = ToolChangeResult::default();
            let mut timelapse_wall = ToolChangeResult::default();

            if idx.is_none() {
                // if there is no toolchange switching to non-soluble, finish layer
                // will be called at the very beginning. That's the last possibility
                // where a nonsoluble tool can be.
                if timelapse {
                    timelapse_wall = self.only_generate_out_wall();
                }
                finish_layer_tcr = self.finish_layer(!timelapse, layer.extruder_fill);
            }

            for (i, change) in layer.tool_changes.iter().enumerate() {
                if i == 0 && timelapse {
                    timelapse_wall = self.only_generate_out_wall();
                }

                if Some(i) == idx {
                    layer_result.push(self.tool_change(Some(change.new_tool), !timelapse));
                    // finish_layer will be called after this toolchange
                    finish_layer_tcr = self.finish_layer(false, layer.extruder_fill);
                } else {
                    layer_result.push(self.tool_change(Some(change.new_tool), false));
                }
            }

            if layer_result.is_empty() {
                // there is nothing to merge finish_layer with
                layer_result.push(finish_layer_tcr);
            } else if let Some(idx) = idx {
                if is_valid_gcode(&finish_layer_tcr.gcode) {
                    layer_result[idx] = merge_tcr(std::mem::take(&mut layer_result[idx]), finish_layer_tcr);
                }
            } else {
                layer_result[0] = merge_tcr(finish_layer_tcr, std::mem::take(&mut layer_result[0]));
            }

            if timelapse {
                layer_result.insert(0, timelapse_wall);
            }

            result.push(layer_result);
        }
        result
    }

    /// WipeTower.cpp:1695-1740
    fn only_generate_out_wall(&mut self) -> ToolChangeResult {
        let old_tool = self.m_current_tool;
        let mut writer = self.new_writer();

        let (feedrate, fill_box) = self.finish_feedrate_and_fill_box();
        writer.set_initial_position(
            if self.m_left_to_right { fill_box.ru } else { fill_box.lu }, // so there is never a diagonal travel
            self.m_wipe_tower_width,
            self.m_wipe_tower_depth,
            self.m_internal_rotation,
        );

        let toolchanges_on_layer = self.layer_info().toolchanges_depth() > WT_EPSILON;

        writer.append(&format!(";{}\n", tag(ETags::WipeTowerStart)));
        // outer perimeter (always):
        let wt_box = BoxCoordinates::from_pos(Vec2f::zero(), self.m_wipe_tower_width, self.layer_info().depth + self.m_perimeter_width);
        let wt_box = self.align_perimeter(&wt_box);
        writer.rectangle_box(&wt_box, feedrate);

        // Now prepare future wipe. box contains rectangle that was extruded last (ccw).
        let target = next_corner(writer.pos(), &wt_box);
        let end = writer.pos();
        writer.add_wipe_point(end).add_wipe_point(target);

        writer.append(&format!(";{}\n", tag(ETags::WipeTowerEnd)));

        // Ask our writer about how much material was consumed.
        // Skip this in case the layer is sparse and config option to not print sparse layers is enabled.
        if !self.m_no_sparse_layers || toolchanges_on_layer {
            self.count_used_filament(&mut writer);
        }

        self.construct_tcr(writer, old_tool, true, 0.)
    }

    /// WipeTower.cpp:1742-1755: where the tower has nothing below it, from and to which y.
    fn get_floating_area(&self) -> Option<(f32, f32)> {
        let idx = self.m_layer_info?;
        if idx <= 1 {
            return None;
        }

        let pw = self.m_perimeter_width;
        let last_layer = &self.m_plan[idx - 1];
        let last_layer_fill_box_y = last_layer.toolchanges_depth() + pw;
        if last_layer.depth - last_layer_fill_box_y <= 2. * pw {
            return None;
        }
        Some((last_layer_fill_box_y + pw, last_layer.depth - pw))
    }

    /// WipeTower.cpp:1757-1766
    fn need_thick_bridge_flow(&self, pos_y: f32) -> bool {
        if self.m_extrusion_flow >= self.extrusion_flow(0.2) {
            return false;
        }
        self.get_floating_area().is_some_and(|(y_min, y_max)| pos_y > y_min && pos_y < y_max)
    }
}

/// The corner that comes after `pos` in the direction a rectangle is extruded in, 1341-1344 and 1728.
fn next_corner(pos: Vec2f, wt_box: &BoxCoordinates) -> Vec2f {
    if pos == wt_box.ld {
        wt_box.rd
    } else if pos == wt_box.rd {
        wt_box.ru
    } else if pos == wt_box.ru {
        wt_box.lu
    } else {
        wt_box.ld
    }
}
