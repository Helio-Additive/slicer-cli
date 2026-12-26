//! GCode.cpp 4284-4330, 4340-4564, 4917-6401 and 6473-6508: the G-code of one layer.

use std::collections::{BTreeMap, BTreeSet};

use super::gcode_class::{
    emit_custom_gcode_per_print_z, get_instance_name, make_skirt_loops_multi_diameter, make_skirt_loops_per_extruder_1st_layer,
    make_skirt_loops_per_extruder_other_layers, object_by_extruder, object_islands_by_extruder, update_print_stats_and_format_filament_stats,
    ExtruderPerCopy, GCode, Island, LayerResult, LayerToPrint, ObjectByExtruder, Region, RegionType, SkirtPrint,
};
use super::nozzle_diameter_for_filament;
use super::placeholder_parser_integration::{ExportResult, SetOption};
use super::timelapse::{ExtrusionRoleKey, SupportFilaments};
use crate::adaptive_layer_merge::adaptive_layer_height_range;
use crate::calib::CalibMode;
use crate::clipper::libcxx_sort;
use crate::config::{ConfigBase, ConfigOptionFloatsNullable, DynamicConfig};
use crate::config_access::ConfigAccess;
use crate::extrusion_entity::{ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionLoop, ExtrusionRole};
use crate::filament_mixer::sample_gradient_curve;
use crate::flow::Flow;
use crate::g_code_writer::{format_g, LiftType, TemperatureCommandType};
use crate::gcode::g_code_processor::{get_last_z_from_gcode, reserved_tag, ETags, FilamentUseInfo};
use crate::gcode::tool_ordering::{wiping_entity_id, LayerTools, MixedSubLayerGroup, ObjectGradient, VolumeKey, WipingExtrusions};
use crate::geometry::{Point, Vec2d};
use crate::layer::Layer;
use crate::libslic3r::{cpp_max, cpp_min, scaling_factor, EPSILON};
use crate::print::faithful::{Print, PrintInstance, PrintObject, PrintStatistics, SupportLayer};
use crate::print_config::enums::{BedTempFormula, PrintSequence, PrinterStructure, TimelapseType, ZHopType};
use crate::print_config::GCodeFlavor;
use crate::shortest_path::chain_print_object_instances;

/// An instance of an object of the print: their places in `Print::objects()` and `PrintObject::instances()`.
pub type PrintInstanceAt = (usize, usize);

/// Where the print keeps an instance.
pub(crate) fn instance_at(print: &Print, instance: &PrintInstance) -> PrintInstanceAt {
    let instances = print.m_objects[instance.print_object].instances();
    let at = instances.iter().position(|other| std::ptr::eq(other, instance)).expect("an instance of its object");
    (instance.print_object, at)
}

/// GCode.hpp:485-496 `struct InstanceToPrint`
#[derive(Clone, Copy)]
pub struct InstanceToPrint<'b, 'e> {
    pub object_by_extruder: &'b ObjectByExtruder<'e>,
    pub layer_id: usize,
    /// The object's place in `Print::objects()`.
    pub print_object: usize,
    /// Instance idx of the copy of a print object.
    pub instance_id: usize,
    pub label_object_id: usize,
}

/// `instance->model_instance->get_labeled_id()`
pub fn labeled_id(print: &Print, (object, instance): PrintInstanceAt) -> usize {
    let print_object = &print.m_objects[object];
    print_object.model_object(print).instances[print_object.instances()[instance].model_instance].get_labeled_id()
}

/// GCode.cpp:4284-4330 `std::vector<GCode::InstanceToPrint> GCode::sort_print_object_instances(...)`: the instances of
/// the objects that `objects_by_extruder` holds. `ordering` is given for a print by layer; without it the single
/// instance `single_object_instance_idx` of the object prints.
pub fn sort_print_object_instances<'b, 'e>(
    print: &Print,
    objects_by_extruder: &'b [ObjectByExtruder<'e>],
    layers: &[LayerToPrint<'_>],
    ordering: Option<&[PrintInstanceAt]>,
    single_object_instance_idx: usize,
) -> Vec<InstanceToPrint<'b, 'e>> {
    let instance_to_print = |layer_id: usize, at: PrintInstanceAt| InstanceToPrint {
        object_by_extruder: &objects_by_extruder[layer_id],
        layer_id,
        print_object: at.0,
        instance_id: at.1,
        label_object_id: labeled_id(print, at),
    };
    let layer_of_object = |layer_id: usize| layers[layer_id].original_object;
    match ordering {
        // Sequential print, single object is being printed.
        None => (0..objects_by_extruder.len())
            .filter_map(|layer_id| Some(instance_to_print(layer_id, (layer_of_object(layer_id)?, single_object_instance_idx))))
            .collect(),
        Some(ordering) => {
            let sorted: BTreeMap<usize, usize> =
                (0..objects_by_extruder.len()).filter_map(|layer_id| Some((layer_of_object(layer_id)?, layer_id))).collect();
            ordering.iter().filter_map(|&at| Some(instance_to_print(*sorted.get(&at.0)?, at))).collect()
        }
    }
}

/// `unscale(point)`
fn unscale(point: &Point) -> Vec2d {
    Vec2d::new(point.x as f64 * scaling_factor(), point.y as f64 * scaling_factor())
}

/// `ObjectByExtruder::Island::Region` lists with something to fill (GCode.cpp:5955-5961).
fn has_infill(by_region: &[Region<'_>]) -> bool {
    by_region.iter().any(|region| !region.infills.is_empty())
}

/// One island's walls or fills in a region, before they go to the filaments that print them.
struct IslandExtrusions<'a> {
    layer_idx: usize,
    print_region_id: usize,
    entity_type: RegionType,
    extrusions: &'a ExtrusionEntityCollection,
    correct_extruder_id: u32,
    entity_id: u64,
    object: usize,
}

/// What `process_layer` hands to its steps.
struct LayerContext<'s> {
    print_z: f64,
    first_layer: bool,
    has_wipe_tower: bool,
    most_used_extruder: i32,
    auto_lift_type: LiftType,
    need_insert_timelapse_gcode_for_traditional: bool,
    is_i3_printer: bool,
    is_infill_first: bool,
    multi_diameter: bool,
    layer_object_label_ids: &'s BTreeSet<usize>,
}

/// A pass over the walls, fills and ironing of a mixed filament's slot at one height (GCode.cpp:6099-6104).
struct SubLayerEmitEntry {
    sub_h: f64,
    sub_z: f64,
    /// `region_filter`: the volume whose regions print, `Some(0)` for the regions without one, nothing for all.
    volume: Option<usize>,
}

/// GCode.cpp:6118-6125 `gradient_ratios`
pub fn gradient_ratios(g: &ObjectGradient) -> (f64, f64) {
    let t = if g.total_layers > 0 { (2.0 * g.current_idx as f64 + 1.0) / (2.0 * g.total_layers as f64) } else { 0.5 };
    // Custom curve wins over linear range when present; OFF path stays bit-identical.
    let r1 = if g.curve.empty() { (g.gradient_end - g.gradient_start).mul_add(t, g.gradient_start) } else { sample_gradient_curve(&g.curve, t) };
    (r1, 1.0 - r1)
}

impl<'a> GCode<'a> {
    /// GCode.cpp:6473-6508 `std::string GCode::change_layer(coordf_t print_z)`, called by `process_layer`.
    pub fn change_layer(&mut self, print_z: f64) -> String {
        let mut gcode = String::new();
        if self.m_layer_count > 0 {
            // Increment a progress bar indicator.
            self.m_layer_index += 1;
            gcode += &self.m_writer.update_progress(self.m_layer_index as u32, self.m_layer_count, false);
        }
        let z = print_z; // in unscaled coordinates
        if self.filament_bool("retract_when_changing_layer") && self.m_writer.will_move_z(z) {
            let z_hop_type = self.z_hop_type();
            // BBS: force to use SpiralLift when change layer if lift type is auto
            let lift_type = if z_hop_type == ZHopType::ZhtAuto as i32 { LiftType::SpiralLift } else { Self::to_lift_type(z_hop_type) };
            gcode += &self.retract(false, false, lift_type, false, false);
        }

        self.m_writer.add_object_change_labels(&mut gcode);

        if self.m_spiral_vase.is_some() {
            // BBS: force to normal lift immediately in spiral vase mode
            gcode += &self.m_writer.travel_to_z(z, &format!("move to next layer ({})", self.m_layer_index));
        } else {
            // BBS: set m_need_change_layer_lift_z to be true so that z lift can be done in travel_to() function
            self.m_need_change_layer_lift_z = true;
        }

        self.m_nominal_z = print_z;
        gcode
    }

    /// `get_highest_bed_temperature(is_first_layer, print)` or the one of `extruder_id` (GCode.cpp:4173-4189).
    fn layer_bed_temperature(&self, extruder_id: u32) -> i32 {
        let bed_type = crate::print_config::enums::BedType::from_i32(self.m_config.int("curr_bed_type"));
        if self.m_config.int("bed_temperature_formula") == BedTempFormula::BtfHighestTemp as i32 {
            let filaments = self.print().get_slice_used_filaments(true);
            filaments.iter().map(|&filament| self.bed_temperature(filament as i32, false, bed_type)).fold(0, i32::max)
        } else {
            self.bed_temperature(extruder_id as i32, false, bed_type)
        }
    }

    /// GCode.cpp:5600-5602 `insert_timelapse_gcode`
    fn insert_timelapse_gcode(&mut self, layer: &LayerContext<'_>) -> ExportResult<String> {
        let printed_objects = self.m_printed_objects.clone();
        Ok(self
            .generate_timelapse_gcode(layer.print_z, layer.most_used_extruder, Some(layer.layer_object_label_ids), Some(&printed_objects), false)?
            .gcode)
    }

    /// GCode.cpp:5613-5634 `insert_wrapping_detection_gcode`
    fn insert_wrapping_detection_gcode(&mut self, layer: &LayerContext<'_>) -> String {
        let mut wrapping_gcode = String::new();
        let print = self.print();
        let template = print.config().string("wrapping_detection_gcode");
        if print.config().boolean("enable_wrapping_detection") && !template.is_empty() {
            let mut config = DynamicConfig::new();
            config.set_integer("layer_num", self.m_layer_index);
            config.set_float("layer_z", layer.print_z);
            config.set_float("max_layer_z", self.m_max_layer_z as f64);
            config.set_integer("most_used_physical_extruder_id", self.m_config.int_at("physical_extruder_map", layer.most_used_extruder as usize));
            config.set_integer("curr_physical_extruder_id", self.m_config.int_at("physical_extruder_map", self.current_extruder_id()));
            wrapping_gcode = self.placeholder_parser_process("wrapping_detection_gcode", template, self.current_filament_id(), Some(&config)) + "\n";
        }
        self.m_writer.set_current_position_clear(false);
        if let Some(z) = get_last_z_from_gcode(&wrapping_gcode) {
            let mut pos = self.m_writer.get_position();
            pos.z = z;
            self.m_writer.set_position(pos);
        }
        wrapping_gcode
    }

    /// GCode.cpp:5640-5652 `get_filament_by_id`
    fn filament_info(&mut self, filament_id: u32) -> &mut FilamentUseInfo {
        let used_filaments = &mut self.m_processor.result_mut().used_filaments;
        let at = used_filaments.iter().position(|item| item.filament_id == filament_id as i32).unwrap_or_else(|| {
            used_filaments.push(FilamentUseInfo { filament_id: filament_id as i32, ..Default::default() });
            used_filaments.len() - 1
        });
        &mut used_filaments[at]
    }

    /// What the skirt steps read from the print.
    fn skirt_print(&self) -> SkirtPrint<'a> {
        let print = self.print();
        SkirtPrint {
            skirt_loops: print.m_skirt.entities.len(),
            has_skirt: print.has_skirt(),
            has_infinite_skirt: print.has_infinite_skirt(),
            is_sequential_print: print.is_sequential_print(),
            min_skirt_length: crate::print::faithful::min_skirt_length as f64,
            config: print.config(),
        }
    }

    /// Whether the spiral vase draws the layer (GCode.cpp:4985-5002).
    fn layer_allows_spiral_vase(&self, layer: &Layer) -> bool {
        let print = self.print();
        let skirt_height = print.config().int("skirt_height") as usize;
        (layer.id() > 0 || !print.has_brim())
            && (layer.id() >= skirt_height && !print.has_infinite_skirt())
            && layer.regions().iter().enumerate().all(|(region_id, layer_region)| {
                let region = print.m_objects[self.m_layer_object].printing_region(region_id);
                let bottom_shell_layers = region.borrow().config().int("bottom_shell_layers") as usize;
                !(bottom_shell_layers > layer.id() || layer_region.perimeters.items_count() > 1 || layer_region.fills.items_count() > 0)
            })
    }

    /// The commands of the calibration towers (GCode.cpp:5156-5181).
    fn calibration_gcode(&mut self, print_z: f64) -> String {
        let Some(params) = self.print().m_calib_params.as_ref() else { return String::new() };
        let mut set_outer_wall_speed = |speed: f64| {
            self.m_calib_config.set_key_value("outer_wall_speed", Box::new(ConfigOptionFloatsNullable::from_values(vec![speed.round()])));
        };
        match params.mode {
            CalibMode::PATower => {
                return self.m_writer.set_pressure_advance(params.start + (print_z as i32) as f64 * params.step, false);
            }
            CalibMode::TempTower => {
                let offset = (print_z / 10.001) as u32 * 5;
                return self.m_writer.set_temperature((params.start - offset as f64) as u32, false, -1, TemperatureCommandType::Default);
            }
            CalibMode::VolSpeedTower => set_outer_wall_speed(print_z.mul_add(params.step, params.start)),
            CalibMode::VFATower => set_outer_wall_speed((print_z / 5.0).floor().mul_add(params.step, params.start)),
            CalibMode::RetractionTower => {
                let length = cpp_max(0.0, print_z - 0.4).floor().mul_add(params.step, params.start);
                self.m_writer.update_config(|config| config.retraction_length.values = vec![length]);
                return format!("; Calib_Retraction_tower: Z_HEIGHT: {}, length:{}\n", format_g(print_z, 6), format_g(length, 6));
            }
            _ => {}
        }
        String::new()
    }

    /// The speeds, temperatures and commands that change after the first layer (GCode.cpp:5184-5260).
    fn second_layer_gcode(&mut self, first_layer: bool, first_extruder_id: u32, multi_diameter: bool) -> String {
        let mut gcode = String::new();
        let print = self.print();
        let sets_acceleration = self.nozzle_float("default_acceleration") > 0. && self.nozzle_float("initial_layer_acceleration") > 0.;
        let sets_jerk = self.m_config.float("default_jerk") > 0. && self.m_config.float("initial_layer_jerk") > 0. && !self.is_bbl_printer();
        if first_layer {
            // BBS: set first layer global acceleration
            if sets_acceleration {
                self.m_writer.set_acceleration((self.nozzle_float("initial_layer_acceleration") + 0.5).floor() as u32);
            }
            if sets_jerk {
                gcode += &self.m_writer.set_jerk_xy(self.m_config.float("initial_layer_jerk"));
            }
        }

        if !first_layer && !self.m_second_layer_things_done {
            // BBS: open powerlost recovery
            if print.is_BBL_Printer() {
                gcode += "; open powerlost recovery\n";
                gcode += "M1003 S1\n";
            }
            // BBS: open first layer inspection at second layer
            if print.config().boolean("scan_first_layer") {
                // BBS: retract first to avoid droping when scan model
                gcode += &self.retract(false, false, LiftType::NormalLift, false, false);
                gcode += "M976 S1 P1 ; scan model before printing 2nd layer\n";
                gcode += "M400 P100\n";
                gcode += &self.unretract(0., true);
            }
            // BBS:  reset acceleration at sencond layer
            if sets_acceleration {
                self.m_writer.set_acceleration((self.nozzle_float("default_acceleration") + 0.5).floor() as u32);
            }
            if sets_jerk {
                gcode += &self.m_writer.set_jerk_xy(self.m_config.float("default_jerk"));
            }
            // Mark the temperature transition from 1st to 2nd layer to be finished.
            self.m_second_layer_things_done = true;
        }

        // Keep the first layer bed temperature until every bed-contact filament has finished its first band.
        // Without adaptive merging the first layer is the only bed contact, so switch on the second layer.
        if !first_layer && !self.m_bed_temp_transition_done {
            let bed_filaments = print.get_slice_used_filaments(true);
            if !multi_diameter || !bed_filaments.iter().any(|&filament| self.filament_in_first_layer_phase(filament)) {
                let bed_temp = self.layer_bed_temperature(first_extruder_id);
                gcode += &self.m_writer.set_bed_temperature(bed_temp, false);
                self.m_bed_temp_transition_done = true;
            }
        }

        // A merged bed-contact band may end above the second physical layer. Transition each filament
        // independently after its own contact paths are complete; the writer suppresses unchanged commands.
        if !first_layer && self.m_second_layer_things_done {
            let config = print.config();
            let filaments: Vec<u32> = self.m_writer.extruders().iter().map(|extruder| extruder.id()).collect();
            let once = crate::pin_7aff212!("GCODE");
            for filament in filaments {
                if config.boolean("single_extruder_multi_material") && filament != self.current_filament_id() {
                    continue;
                }
                // GCode.cpp 5223-5226 (pin 7aff212): each filament transitions once. Before that pin the writer was
                // left to suppress the unchanged commands.
                if once && self.m_nozzle_temp_transition_done.contains(&filament) {
                    continue;
                }
                if self.filament_in_first_layer_phase(filament) {
                    continue;
                }
                if once {
                    self.m_nozzle_temp_transition_done.insert(filament);
                }
                let config_idx = self.get_filament_config_index(filament as i32);
                let temperature = config.int_at("nozzle_temperature", config_idx);
                if temperature > 0 && temperature != config.int_at("nozzle_temperature_initial_layer", config_idx) {
                    gcode += &self.m_writer.set_temperature(temperature as u32, false, filament as i32, TemperatureCommandType::LayerChange);
                }
            }
        }
        gcode
    }

    /// The filaments of a layer's supports and of their interface (GCode.cpp:5327-5429), with what prints there.
    fn group_supports<'e>(
        &self,
        by_extruder: &mut BTreeMap<u32, Vec<ObjectByExtruder<'e>>>,
        support_filaments: &mut SupportFilaments,
        layer_tools: &LayerTools,
        support_layer: &'e SupportLayer,
        object_idx: usize,
        (layer_idx, num_layers): (usize, usize),
    ) {
        if support_layer.support_fills.entities.is_empty() {
            return;
        }
        let print = self.print();
        let object: &PrintObject = &print.m_objects[object_idx];
        let first_extruder_id = layer_tools.extruders[0];
        let role = support_layer.support_fills.role();
        let has_support = matches!(role, ExtrusionRole::Mixed | ExtrusionRole::SupportMaterial | ExtrusionRole::SupportTransition);
        let has_interface = matches!(role, ExtrusionRole::Mixed | ExtrusionRole::SupportMaterialInterface);
        // Extruder ID of the support base. -1 if "don't care".
        let mut support_extruder = (object.config().int("support_filament") - 1) as u32;
        // Shall the support be printed with the active extruder, preferably with non-soluble, to avoid tool changes?
        let mut support_dontcare = object.config().int("support_filament") == 0;
        // Extruder ID of the support interface. -1 if "don't care".
        let mut interface_extruder = (object.config().int("support_interface_filament") - 1) as u32;
        // Shall the support interface be printed with the active extruder, preferably with non-soluble, to avoid tool changes?
        let mut interface_dontcare = object.config().int("support_interface_filament") == 0;

        // BBS multi-diameter: this support layer was merged into a slab thicker than the object layers,
        // which is below the minimum layer height of every other filament of this Z range. Honour the
        // filament the support merge plan reserved for it instead of picking the active one.
        if support_dontcare && support_layer.planned_filament_id > 0 {
            support_extruder = (support_layer.planned_filament_id - 1) as u32;
            support_dontcare = false;
        }
        if interface_dontcare && support_layer.planned_interface_filament_id > 0 {
            interface_extruder = (support_layer.planned_interface_filament_id - 1) as u32;
            interface_dontcare = false;
        }

        // BBS: apply wiping overridden extruders
        let wiping_extrusions = layer_tools.wiping_extrusions();
        if support_dontcare {
            let extruder_override = wiping_extrusions.get_support_extruder_overrides(object_idx as u64);
            if extruder_override >= 0 {
                support_extruder = extruder_override as u32;
                support_dontcare = false;
            }
        }
        if interface_dontcare {
            let extruder_override = wiping_extrusions.get_support_interface_extruder_overrides(object_idx as u64);
            if extruder_override >= 0 {
                interface_extruder = extruder_override as u32;
                interface_dontcare = false;
            }
        }

        // BBS multi-diameter: the printable layer height window of a filament's nozzle. Only used to
        // correct a "don't care" choice that cannot extrude this support layer height at all, and only
        // when a filament of this layer can, so the pick never gets worse than it was.
        // The classic support generator folds a merged slab back into the layer height, but the tree
        // generators keep base and roof on one SupportLayer and record the merged thickness in
        // base_slab_height / interface_slab_height. Checking the layer height alone would let a slab
        // that was never pinned to a filament end up on a nozzle that cannot extrude it.
        let slab_height = |slab: f64| if slab > EPSILON { slab } else { support_layer.layer.height };
        let support_slab_height = slab_height(support_layer.base_slab_height);
        let interface_slab_height = slab_height(support_layer.interface_slab_height);
        let nozzle_can_print_height = |extruder_id: u32, height: f64| {
            let nozzle = nozzle_diameter_for_filament(print.config(), extruder_id.wrapping_add(1)) as f64;
            nozzle <= EPSILON || adaptive_layer_height_range(nozzle).contains(height)
        };
        // Only the roles still resolved here constrain the choice: a filament already pinned by the
        // merge plan or by a wiping override is not picked by the code below.
        let nozzle_can_print_layer = |extruder_id: u32| {
            (!support_dontcare || nozzle_can_print_height(extruder_id, support_slab_height))
                && (!interface_dontcare || nozzle_can_print_height(extruder_id, interface_slab_height))
        };
        let is_soluble = |extruder_id: u32| print.config().bool_at("filament_soluble", extruder_id as usize);
        let is_support = |extruder_id: u32| print.config().bool_at("filament_is_support", extruder_id as usize);
        let find = |fits: &dyn Fn(u32) -> bool| layer_tools.extruders.iter().copied().find(|&extruder_id| fits(extruder_id));
        // ToolOrdering.cpp:4323-4345 (pin 7aff212) `rank_support_role`
        // The active filament may be TPU or, for the base, unsuitable on this object (e.g. another object's PLA
        // interface on a PETG model). Move the role to the best ranked filament of the layer that can extrude it;
        // the nozzle choice made above only decides within the same rank. Before that pin the object has no ranks,
        // every penalty is 0 and the role stays.
        let ranks = &object.support_filament_ranks;
        let rank_support_role = |extruder_id: u32, interface_role: bool, height: f64, interface_dontcare: bool, interface_extruder: u32| {
            let mut best = extruder_id;
            let mut best_penalty = ranks.penalty(extruder_id, interface_role);
            for &candidate in &layer_tools.extruders {
                if best_penalty == 0 {
                    break;
                }
                // A fixed interface filament stays off the base, as in the pick above.
                if is_soluble(candidate)
                    || is_support(candidate)
                    || (!interface_role && !interface_dontcare && candidate == interface_extruder)
                    || !nozzle_can_print_height(candidate, height)
                {
                    continue;
                }
                let penalty = ranks.penalty(candidate, interface_role);
                if penalty < best_penalty {
                    best = candidate;
                    best_penalty = penalty;
                }
            }
            best
        };

        // BBS: try to print support base with a filament other than interface filament
        if support_dontcare && !interface_dontcare {
            // BBS: now we don't consider interface filament used in other object
            let suits_body = |extruder_id: u32| !is_soluble(extruder_id) && extruder_id != interface_extruder;
            let mut dontcare_extruder = find(&suits_body).unwrap_or(first_extruder_id);
            if !nozzle_can_print_layer(dontcare_extruder) {
                dontcare_extruder = find(&|id| suits_body(id) && nozzle_can_print_layer(id)).unwrap_or(dontcare_extruder);
            }
            support_extruder = rank_support_role(dontcare_extruder, false, support_slab_height, interface_dontcare, interface_extruder);
        } else if support_dontcare || interface_dontcare {
            // Some support will be printed with "don't care" material, preferably non-soluble.
            // Is the current extruder assigned a soluble filament?
            let mut dontcare_extruder = first_extruder_id;
            if is_soluble(dontcare_extruder) {
                // The last extruder printed on the previous layer extrudes soluble filament.
                // Try to find a non-soluble extruder on the same layer.
                dontcare_extruder = find(&|id| !is_soluble(id)).unwrap_or(dontcare_extruder);
            }
            if is_support(dontcare_extruder) {
                // The last extruder printed on the previous layer extrudes support filament.
                // Try to find a non-support extruder on the same layer.
                dontcare_extruder = find(&|id| !is_support(id)).unwrap_or(dontcare_extruder);
            }
            if !nozzle_can_print_layer(dontcare_extruder) {
                // The active filament's nozzle cannot extrude this support layer height.
                dontcare_extruder = find(&|id| nozzle_can_print_layer(id) && !is_soluble(id)).unwrap_or(dontcare_extruder);
            }
            if support_dontcare {
                support_extruder = rank_support_role(dontcare_extruder, false, support_slab_height, interface_dontcare, interface_extruder);
            }
            if interface_dontcare {
                interface_extruder = rank_support_role(dontcare_extruder, true, interface_slab_height, interface_dontcare, interface_extruder);
            }
        }
        // Both the support and the support interface are printed with the same extruder, therefore
        // the interface may be interleaved with the support base.
        let single_extruder = !has_support || support_extruder == interface_extruder;
        let key = |role: ExtrusionRole| (object_idx, support_layer.layer.print_z.to_bits(), role as ExtrusionRoleKey);
        if has_support {
            support_filaments.insert(key(ExtrusionRole::SupportMaterial), support_extruder);
            support_filaments.insert(key(ExtrusionRole::SupportTransition), support_extruder);
        }
        if has_interface {
            let filament = if single_extruder && has_support { support_extruder } else { interface_extruder };
            support_filaments.insert(key(ExtrusionRole::SupportMaterialInterface), filament);
        }
        // Assign an extruder to the base.
        let base_extruder = if has_support { support_extruder } else { interface_extruder };
        let obj = object_by_extruder(by_extruder, base_extruder, layer_idx, num_layers);
        obj.support = Some(&support_layer.support_fills);
        obj.support_extrusion_role = Some(if single_extruder { ExtrusionRole::Mixed } else { ExtrusionRole::SupportMaterial });
        if !single_extruder && has_interface {
            let obj_interface = object_by_extruder(by_extruder, interface_extruder, layer_idx, num_layers);
            obj_interface.support = Some(&support_layer.support_fills);
            obj_interface.support_extrusion_role = Some(ExtrusionRole::SupportMaterialInterface);
        }
    }

    /// The walls and fills of every object's layer with the filament of their region (GCode.cpp:5437-5517).
    fn collect_islands(
        &self,
        layers: &[LayerToPrint<'a>],
        layer_tools: &LayerTools,
        wiping: &mut WipingExtrusions,
    ) -> ExportResult<Vec<IslandExtrusions<'a>>> {
        let print = self.print();
        let is_anything_overridden = wiping.is_anything_overridden();
        let mut islands = Vec::new();
        for (layer_idx, layer_to_print) in layers.iter().enumerate() {
            let (Some(layer), Some(object), Some(owner)) = (layer_to_print.object_layer, layer_to_print.original_object, layer_to_print.object(print))
            else {
                continue;
            };
            for (region_id, layerm) in layer.regions().iter().enumerate() {
                // PrintObjects own the PrintRegions, thus the pointer to PrintRegion would be unique to a PrintObject,
                // they would not identify the content of PrintRegion accross the whole print uniquely. Translate to a
                // Print specific PrintRegion.
                let print_region_id = print.m_objects[owner].printing_region(region_id).borrow().print_region_id() as usize;
                let region = print.get_print_region(print_region_id);
                let region = region.borrow();
                // Now we must process perimeters and infills and create islands of extrusions in by_region std::map.
                // It is also necessary to save which extrusions are part of MM wiping and which are not.
                for entity_type in [RegionType::Infill, RegionType::Perimeters] {
                    let is_infill = entity_type == RegionType::Infill;
                    let entities = if is_infill { &layerm.fills.entities } else { &layerm.perimeters.entities };
                    for (index, ee) in entities.iter().enumerate() {
                        // extrusions represents infill or perimeter extrusions of a single island.
                        let ExtrusionEntityType::Collection(extrusions) = ee else {
                            return Err("A layer region holds an extrusion outside of an island.".to_owned());
                        };
                        if extrusions.entities.is_empty() {
                            // This shouldn't happen but first_point() would fail.
                            continue;
                        }
                        // This extrusion is part of certain Region, which tells us which extruder should be used for it:
                        let mut correct_extruder_id = layer_tools.extruder_by_config(extrusions, region.config());
                        if !layer_tools.has_extruder(correct_extruder_id) && !layer_tools.is_mixed_slot(correct_extruder_id) {
                            // this entity is not overridden, but its extruder is not in layer_tools - we'll print it
                            // by last extruder on this layer (could happen e.g. when a wiping object is taller than
                            // others - dontcare extruders are eradicated from layer_tools)
                            correct_extruder_id = *layer_tools.extruders.last().expect("a layer with extrusions has a filament");
                        }
                        let entity_id = wiping_entity_id(region_id, index, !is_infill);
                        if is_anything_overridden {
                            // Let's recover vector of extruder overrides:
                            let num_of_copies = print.m_objects[owner].instances().len();
                            wiping.get_extruder_overrides(entity_id, object as u64, correct_extruder_id as i32, num_of_copies);
                        }
                        islands.push(IslandExtrusions { layer_idx, print_region_id, entity_type, extrusions, correct_extruder_id, entity_id, object });
                    }
                }
            }
        }
        Ok(islands)
    }

    /// Adds every island's walls and fills to the filaments that print them (GCode.cpp:5452-5473, 5503-5555).
    fn group_islands<'e>(
        &self,
        by_extruder: &mut BTreeMap<u32, Vec<ObjectByExtruder<'e>>>,
        layers: &[LayerToPrint<'a>],
        islands: &'e [IslandExtrusions<'a>],
        wiping: &'e WipingExtrusions,
    ) where
        'a: 'e,
    {
        let print = self.print();
        let mut tested: Option<(usize, Vec<usize>)> = None;
        for island in islands {
            let layer = layers[island.layer_idx].object_layer.expect("the islands come from an object layer");
            let n_slices = layer.lslices.len();
            if tested.as_ref().is_none_or(|(layer_idx, _)| *layer_idx != island.layer_idx) {
                // Traverse the slices in an increasing order of bounding box size, so that the islands inside another
                // islands are tested first, so we can just test a point inside ExPolygon::contour and we may skip
                // testing the holes.
                let mut slices_test_order: Vec<usize> = (0..n_slices).collect();
                let area = |i: usize| {
                    let size = layer.lslices_bboxes[i].size();
                    size.x as f64 * size.y as f64
                };
                libcxx_sort(&mut slices_test_order, |&i, &j| area(i) < area(j));
                tested = Some((island.layer_idx, slices_test_order));
            }
            let slices_test_order = &tested.as_ref().expect("set above").1;
            let point_inside_surface = |i: usize, point: &Point| {
                let bbox = &layer.lslices_bboxes[i];
                point.x >= bbox.min.x
                    && point.x < bbox.max.x
                    && point.y >= bbox.min.y
                    && point.y < bbox.max.y
                    && layer.lslices[i].contour.contains_point(point)
            };

            let entity_overrides: Option<&'e ExtruderPerCopy> = if wiping.is_anything_overridden() {
                wiping.entity_overrides(island.entity_id, island.object as u64)
            } else {
                None
            };
            let printing_extruders: BTreeSet<u32> = match entity_overrides {
                None => BTreeSet::from([island.correct_extruder_id]),
                // at least one copy is overridden to use this extruder, or at least one copy would normally be printed
                // with this extruder (see get_extruder_overrides function for explanation)
                Some(overrides) => overrides.iter().map(|&extruder| if extruder >= 0 { extruder } else { -extruder - 1 } as u32).collect(),
            };

            let first_point = island.extrusions.first_point().unwrap_or_default();
            // extrusions->first_point fits inside ith slice, or does not fit inside any slice
            let island_idx = slices_test_order.iter().copied().find(|&i| point_inside_surface(i, &first_point)).unwrap_or(n_slices);
            // Now we must add this extrusion into the by_extruder map, once for each extruder that will print it:
            for &extruder in &printing_extruders {
                let islands = object_islands_by_extruder(by_extruder, extruder, island.layer_idx, layers.len(), n_slices + 1);
                let by_region = &mut islands[island_idx].by_region;
                if by_region.is_empty() {
                    by_region.resize(print.num_print_regions(), Region::default());
                }
                by_region[island.print_region_id].append(island.entity_type, island.extrusions, entity_overrides);
            }
        }
    }

    /// The instances that `filament_id` prints, the nearest to the wipe tower last (GCode.cpp:5519-5592).
    fn instances_of_filament<'b, 'e>(
        &self,
        objects_by_extruder: &'b [ObjectByExtruder<'e>],
        layers: &[LayerToPrint<'a>],
        ordering: Option<&[PrintInstanceAt]>,
        single_object_instance_idx: usize,
    ) -> Vec<InstanceToPrint<'b, 'e>> {
        let print = self.print();
        if print.config().int("print_sequence") == PrintSequence::ByObject as i32 {
            return sort_print_object_instances(print, objects_by_extruder, layers, ordering, single_object_instance_idx);
        }
        let plate_idx = print.base.base.get_plate_index() as usize;
        let coordinate = |key: &str| print.config().float_at(key, plate_idx).round_ties_even() as crate::Coord;
        let wt_pos = Point::new(coordinate("wipe_tower_x"), coordinate("wipe_tower_y"));
        let print_objects: Vec<&PrintObject> = objects_by_extruder
            .iter()
            .enumerate()
            .filter(|(_, object)| !(object.islands.is_empty() && object.support.is_none_or(|support| support.entities.is_empty())))
            .map(|(obj_idx, _)| print.get_object(obj_idx))
            .collect();
        let new_ordering: Vec<PrintInstanceAt> =
            chain_print_object_instances(&print_objects, Some(&wt_pos)).into_iter().rev().map(|instance| instance_at(print, instance)).collect();
        sort_print_object_instances(print, objects_by_extruder, layers, Some(&new_ordering), single_object_instance_idx)
    }

    /// GCode.cpp:5243-5256 `is_object_brim_layer`: a coarse brim filament extrudes the object's bed band only at the
    /// band top, so the brim is laid on that layer by that filament, whose nozzle and merged height the brim flow was
    /// generated for.
    fn is_object_brim_layer(&self, layer: &LayerContext<'_>, layer_tools: &LayerTools, object: usize, extruder_id: u32) -> bool {
        let object = &self.print().m_objects[object];
        if !layer.multi_diameter || object.object_brim_filament <= 0 || object.object_brim_print_z < EPSILON {
            return layer.first_layer;
        }
        if (layer.print_z - object.object_brim_print_z).abs() > EPSILON {
            return false;
        }
        extruder_id == layer_tools.resolve_mixed(object.object_brim_filament as u32 - 1)
    }

    /// GCode.cpp:4917-6401 `GCode::LayerResult GCode::process_layer(...)`: in sequential mode, process_layer is called
    /// once per each object and its copy, therefore layers will contain a single entry and single_object_instance_idx
    /// will point to the copy of the object. In non-sequential mode, process_layer is called per each print_z with all
    /// object and support layers accumulated. For multi-material prints, this routine minimizes extruder switches by
    /// gathering extruder specific extrusion paths and performing the extruder specific extrusions together.
    pub fn process_layer(
        &mut self,
        layers: &[LayerToPrint<'a>],
        layer_tools: &LayerTools,
        last_layer: bool,
        // Pairs of PrintObject index and its instance index.
        ordering: Option<&[PrintInstanceAt]>,
        most_used_extruder: i32,
        // Without it, print all copies of all objects. Otherwise print a single copy of a single object.
        single_object_instance_idx: Option<usize>,
    ) -> ExportResult<LayerResult> {
        let print = self.print();
        // First object, support and raft layer, if available.
        let object_layer = layers.iter().find(|l| l.object_layer.is_some());
        let support_layer = layers.iter().find(|l| l.support_layer.is_some());
        let raft_layer = support_layer.filter(|l| {
            let owner = l.object(print).expect("the layer has an object");
            l.support_layer.is_some_and(|support| support.layer.id() < print.m_objects[owner].slicing_parameters().raft_layers())
        });
        let layer_ptr = object_layer.or(support_layer).ok_or("process_layer: no layer")?;
        let layer: &'a Layer = match object_layer {
            Some(l) => l.object_layer.expect("found above"),
            None => &layer_ptr.support_layer.expect("found above").layer,
        };
        self.m_cur_layer_idx = layer.id();
        let mut result = LayerResult::new(String::new(), layer.id(), false, last_layer, usize::MAX);
        if layer_tools.extruders.is_empty() {
            // Nothing to extrude.
            return Ok(result);
        }

        // Extract 1st object_layer and support_layer of this set of layers with an equal print_z.
        let print_z = layer.print_z;
        // BBS: using layer id to judge whether the layer is first layer is wrong. Because if the normal
        // support is attached above the object, and support layers has independent layer height, then the lowest support
        // interface layer id is 0.
        let first_layer = layer.id() == 0 && layer.bottom_z().abs() < EPSILON;
        let first_extruder_id = layer_tools.extruders[0];

        // Initialize config with the 1st object to be printed at this layer.
        let owner = layer_ptr.object(print).expect("the layer has an object");
        self.apply_object_config(owner);

        // Check whether it is possible to apply the spiral vase logic for this layer.
        // Just a reminder: A spiral vase mode is allowed for a single object, single material print only.
        self.m_enable_loop_clipping = true;
        if self.m_spiral_vase.is_some() && layers.len() == 1 && support_layer.is_none() {
            self.m_layer_object = owner;
            let enable = self.layer_allows_spiral_vase(layer);
            result.spiral_vase_enable = enable;
            // If we're going to apply spiralvase to this layer, disable loop clipping.
            self.m_enable_loop_clipping = !enable;
        }

        // add tag for processor
        let mut gcode = format!(";{}\n", reserved_tag(ETags::LayerChange));
        // export layer z
        gcode += &format!("; Z_HEIGHT: {}\n", format_g(print_z, 6));
        // export layer height
        let height = if first_layer { print_z as f32 } else { print_z as f32 - self.m_last_layer_z };
        gcode += &format!(";{}{}\n", reserved_tag(ETags::Height), format_g(height as f64, 6));
        // update caches
        self.m_last_layer_z = print_z as f32;
        self.m_max_layer_z = cpp_max(self.m_max_layer_z, self.m_last_layer_z);
        self.m_last_height = height;

        // Set new layer - this will change Z and force a retraction if retract_when_changing_layer is enabled.
        let template = print.config().string("before_layer_change_gcode");
        if !template.is_empty() {
            let mut config = DynamicConfig::new();
            config.set_integer("layer_num", self.m_layer_index + 1);
            config.set_float("layer_z", print_z);
            config.set_float("max_layer_z", self.m_max_layer_z as f64);
            gcode += &self.placeholder_parser_process("before_layer_change_gcode", template, self.current_filament_id(), Some(&config));
            gcode += "\n";
        }

        let printer_structure = self.m_config.int("printer_structure");
        let is_i3_printer = printer_structure == PrinterStructure::PsI3 as i32;
        let num_nozzles = self.m_config.floats("nozzle_diameter").len();
        let is_traditional_timelapse = self.m_config.int("timelapse_type") == TimelapseType::TlTraditional as i32;

        self.m_farthest_point_timelapse.enabled =
            self.m_config.boolean("farthest_point_timelapse") && is_traditional_timelapse && !is_i3_printer;
        self.m_farthest_point_timelapse.most_used_extruder = most_used_extruder;
        self.m_farthest_point_timelapse.inserted_this_layer = false;

        let need_insert_timelapse_gcode_for_traditional = !self.m_wipe_tower.as_ref().is_some_and(|tower| tower.enable_timelapse_print())
            && ((is_i3_printer && self.m_spiral_vase.is_none()) || num_nozzles > 1);

        let mut has_insert_timelapse_gcode = false;
        let has_wipe_tower = layer_tools.has_wipe_tower && self.m_wipe_tower.is_some();

        // estmate the acceleration limit and output printed mass
        let mut curr_print_statistics = PrintStatistics::new();
        update_print_stats_and_format_filament_stats(has_wipe_tower, &print.m_wipe_tower_data, self.m_writer.extruders(), &mut curr_print_statistics);
        let (mut curr_y_acceleration_limit, mut curr_accumulated_mass) = (-1., -1.);
        let total_weight = curr_print_statistics.total_weight;
        self.mass_load_limited_machine_acceleration(total_weight, &mut curr_y_acceleration_limit, &mut curr_accumulated_mass);
        let curr_layer_mass = total_weight - self.m_last_layer_accumulated_mass;
        let curr_layer_mass = if curr_layer_mass > EPSILON { curr_layer_mass } else { 0. };
        self.m_last_layer_accumulated_mass = total_weight;

        let z_hop_type = self.z_hop_type();
        let auto_lift_type = if [ZHopType::ZhtAuto, ZHopType::ZhtSpiral, ZHopType::ZhtSlope].iter().any(|&lift| lift as i32 == z_hop_type) {
            LiftType::SpiralLift
        } else {
            LiftType::NormalLift
        };

        // BBS: don't use lazy_raise when enable spiral vase
        gcode += &self.change_layer(print_z); // this will increase m_layer_index
        self.update_layer_related_config(self.m_layer_index);
        self.update_placeholder_parser_with_variant_params();

        // BBS: broadcast the objects still to be printed after one of them finished on the previous
        // layer. change_layer() has already flushed the pending M625 and no M624 has been written for
        // this layer yet, so this lands outside any object block without reordering existing gcode.
        if self.m_pending_remaining_objects_gcode && self._is_object_skip_early_end_enabled() {
            gcode += &self._remaining_objects_gcode();
            self.m_pending_remaining_objects_gcode = false;
        }

        self.set_layer(layer_ptr, object_layer.is_none());
        self.m_object_layer_over_raft = false;
        let template = print.config().string("layer_change_gcode");
        if !template.is_empty() {
            let cur_filament_id = self.current_filament_id();
            let mut config = DynamicConfig::new();
            config.set_integer("most_used_physical_extruder_id", self.m_config.int_at("physical_extruder_map", most_used_extruder as usize));
            config.set_integer("layer_num", self.m_layer_index);
            config.set_float("layer_z", print_z);
            config.set_float("max_layer_z", self.m_max_layer_z as f64);
            config.set_float("curr_y_acceleration_limit", curr_y_acceleration_limit);
            config.set_float("curr_accumulated_mass", curr_accumulated_mass);
            config.set_float("curr_layer_mass", curr_layer_mass);
            config.set_integer("current_filament_id", cur_filament_id as i32);
            config.set_integer("current_extruder_id", self.get_extruder_id(cur_filament_id) as i32);
            let nozzle_id = self.group_result().map_or(0, |group_result| group_result.get_nozzle_id(cur_filament_id as i32, self.m_layer_index));
            config.set_integer("current_nozzle_id", nozzle_id);
            gcode += &self.placeholder_parser_process("layer_change_gcode", template, cur_filament_id, Some(&config));
            gcode += "\n";
        }
        // BBS: set layer time fan speed after layer change gcode
        gcode += ";_SET_FAN_SPEED_CHANGING_LAYER\n";

        let on_first_layer = self.on_first_layer();
        self.m_writer.set_first_layer(on_first_layer);
        gcode += &self.calibration_gcode(print_z);

        // BBS multi-diameter: a coarse brim filament extrudes the object's bed band only at the band top, so the brim is
        // laid on that layer by that filament, whose nozzle and merged height the brim flow was generated for.
        let multi_diameter = print.uses_multiple_nozzle_diameters();
        gcode += &self.second_layer_gcode(first_layer, first_extruder_id, multi_diameter);

        if single_object_instance_idx.is_none() {
            // Normal (non-sequential) print.
            let calib_pa_pattern = print.m_calib_params.as_ref().is_some_and(|params| params.mode == CalibMode::PAPattern);
            let custom_gcode = layer_tools.custom_gcode_item.as_ref();
            gcode += &emit_custom_gcode_per_print_z(self, custom_gcode, self.current_filament_id(), first_extruder_id, print.config(), calib_pa_pattern);
        }
        // Extrude skirt at the print_z of the raft layers and normal object layers
        // not at the print_z of the interlaced support material layers.
        let skirt_print = self.skirt_print();
        let skirt_per_object = print.config().boolean("skirt_per_object");
        // Map from extruder ID to <begin, end> index of skirt loops to be extruded with that extruder.
        let skirt_loops_per_extruder = if multi_diameter && !(print.is_sequential_print() && skirt_per_object) {
            make_skirt_loops_multi_diameter(&skirt_print, layer_tools, &mut self.m_skirt_done, &mut self.m_skirt_last_filament)
        } else if first_layer {
            make_skirt_loops_per_extruder_1st_layer(&skirt_print, layer_tools, &mut self.m_skirt_done)
        } else {
            make_skirt_loops_per_extruder_other_layers(&skirt_print, layer_tools, &mut self.m_skirt_done)
        };

        // Group extrusions by an extruder, then by an object, an island and a region.
        let mut by_extruder: BTreeMap<u32, Vec<ObjectByExtruder>> = BTreeMap::new();
        let mut support_filaments = SupportFilaments::new();
        let is_anything_overridden = layer_tools.wiping_extrusions().is_anything_overridden();
        for (layer_idx, layer_to_print) in layers.iter().enumerate() {
            if let (Some(support_layer), Some(object)) = (layer_to_print.support_layer, layer_to_print.original_object) {
                self.group_supports(&mut by_extruder, &mut support_filaments, layer_tools, support_layer, object, (layer_idx, layers.len()));
            }
        }
        let mut wiping = layer_tools.wiping_extrusions().clone();
        let islands = self.collect_islands(layers, layer_tools, &mut wiping)?;
        self.group_islands(&mut by_extruder, layers, &islands, &wiping);

        if self.m_farthest_point_timelapse.enabled {
            self.compute_farthest_point(layers, most_used_extruder, &support_filaments);
        }

        let mut filament_to_print_instances: BTreeMap<u32, Vec<InstanceToPrint>> = BTreeMap::new();
        // The mixed sublayer slots are not in layer_tools.extruders but in by_extruder.
        let slots = layer_tools.mixed_sub_layer_groups.iter().map(|grp| grp.mixed_slot_0based);
        for filament_id in layer_tools.extruders.iter().copied().chain(slots) {
            if let Some(objects_by_extruder) = by_extruder.get(&filament_id) {
                let instances = self.instances_of_filament(objects_by_extruder, layers, ordering, single_object_instance_idx.unwrap_or(usize::MAX));
                filament_to_print_instances.insert(filament_id, instances);
            }
        }

        let layer_object_label_ids: BTreeSet<usize> = filament_to_print_instances.values().flatten().map(|instance| instance.label_object_id).collect();
        self.m_farthest_point_timelapse.layer_object_label_ids = layer_object_label_ids.clone();
        let context = LayerContext {
            print_z,
            first_layer,
            has_wipe_tower,
            most_used_extruder,
            auto_lift_type,
            need_insert_timelapse_gcode_for_traditional,
            is_i3_printer,
            is_infill_first: print.config().boolean("is_infill_first"),
            multi_diameter,
            layer_object_label_ids: &layer_object_label_ids,
        };

        let takes_photo_in_place =
            |gcodegen: &Self| gcodegen.m_farthest_point_timelapse.enabled && gcodegen.m_farthest_point_timelapse.farthest_is_photo_head;
        if !need_insert_timelapse_gcode_for_traditional && !takes_photo_in_place(self) {
            if self.filament_bool("retract_when_changing_layer") {
                gcode += &self.retract(false, false, auto_lift_type, true, false);
            }
            gcode += &self.insert_timelapse_gcode(&context)?;
        }

        if let Some(wipe_tower) = &mut self.m_wipe_tower {
            wipe_tower.set_is_first_print(true);
        }

        let mut has_insert_wrapping_detection_gcode = false;

        // BBS: In sequential (ByObject + multi-object) mode, per-object skirt is drawn by the object's first extruder on this layer.
        // Only when skirt_per_object is enabled; otherwise global skirt is used.
        let mut object_first_extruder: BTreeMap<usize, u32> = BTreeMap::new();
        // Multi-diameter: drawn with the brim, on the object's bed band top by the brim filament.
        if print.has_skirt() && print.is_sequential_print() && (first_layer || multi_diameter) && skirt_per_object {
            for &eid in &layer_tools.extruders {
                for inst in filament_to_print_instances.get(&eid).into_iter().flatten() {
                    if self.is_object_brim_layer(&context, layer_tools, inst.print_object, eid) {
                        object_first_extruder.entry(inst.print_object).or_insert(eid);
                    }
                }
            }
        }

        // Extrude the skirt, brim, support, perimeters, infill ordered by the extruders.
        let last_extruder_id = *layer_tools.extruders.last().expect("checked above");
        for &extruder_id in &layer_tools.extruders {
            self.filament_info(extruder_id);
            if print.config().int("print_sequence") == PrintSequence::ByLayer as i32
                && self.m_enable_label_object
                && print.config().boolean("support_object_skip_flush")
            {
                let slots = layer_tools.mixed_sub_layer_groups.iter().filter(|grp| grp.components_0based.contains(&extruder_id));
                let all_label_ids: BTreeSet<usize> = std::iter::once(extruder_id)
                    .chain(slots.map(|grp| grp.mixed_slot_0based))
                    .filter_map(|filament| filament_to_print_instances.get(&filament))
                    .flatten()
                    .map(|inst| inst.label_object_id)
                    .collect();
                self.m_filament_instances_code = if all_label_ids.is_empty() {
                    String::new()
                } else {
                    self._encode_label_ids_to_base64(&all_label_ids.into_iter().collect::<Vec<_>>())?
                };
            }

            has_insert_timelapse_gcode |= self.m_farthest_point_timelapse.inserted_this_layer;

            let curr_is_photo_head = |gcodegen: &Self| {
                let filament = gcodegen.m_writer.filament();
                filament.is_some_and(|filament| gcodegen.get_extruder_id(filament.id()) as i32 == most_used_extruder)
            };
            // Case B: insert only when current head is not the photo head (firmware uses safe pos)
            // Original: insert only when current head is the photo head (firmware takes photo in place)
            let photo_fits_head = |gcodegen: &Self| {
                let is_case_b = gcodegen.m_farthest_point_timelapse.enabled && !gcodegen.m_farthest_point_timelapse.farthest_is_photo_head;
                is_case_b != curr_is_photo_head(gcodegen)
            };
            let may_insert_timelapse = need_insert_timelapse_gcode_for_traditional && !has_insert_timelapse_gcode && !takes_photo_in_place(self);
            let insert_wrapping = print.config().boolean("enable_wrapping_detection");
            if has_wipe_tower {
                let finish_layer = extruder_id == last_extruder_id;
                let is_empty =
                    self.m_wipe_tower.as_ref().expect("has_wipe_tower").is_empty_wipe_tower_gcode(self, extruder_id as i32, finish_layer)?;
                if !is_empty {
                    if may_insert_timelapse && (num_nozzles != 2 || photo_fits_head(self)) {
                        gcode += &self.retract(false, false, auto_lift_type, true, false);
                        self.m_writer.add_object_change_labels(&mut gcode);
                        gcode += &self.insert_timelapse_gcode(&context)?;
                        has_insert_timelapse_gcode = true;
                    }
                    if insert_wrapping && !has_insert_wrapping_detection_gcode {
                        gcode += &self.retract(false, false, auto_lift_type, true, false);
                        gcode += &self.insert_wrapping_detection_gcode(&context);
                        has_insert_wrapping_detection_gcode = true;
                    }
                    self.m_placeholder_parser.set("has_wipe_tower_this_layer", true);
                    let mut wipe_tower = self.m_wipe_tower.take().expect("has_wipe_tower");
                    let tool_change = wipe_tower.tool_change(self, extruder_id as i32, finish_layer);
                    self.m_wipe_tower = Some(wipe_tower);
                    gcode += &tool_change?;
                }
            } else {
                if may_insert_timelapse
                    && self.m_writer.need_toolchange(extruder_id)
                    && num_nozzles == 2
                    && self.m_writer.filament().is_some()
                    && photo_fits_head(self)
                {
                    gcode += &self.retract(false, false, auto_lift_type, true, false);
                    self.m_writer.add_object_change_labels(&mut gcode);
                    gcode += &self.insert_timelapse_gcode(&context)?;
                    has_insert_timelapse_gcode = true;
                }
                if insert_wrapping && !has_insert_wrapping_detection_gcode {
                    gcode += &self.retract(false, false, auto_lift_type, true, false);
                    gcode += &self.insert_wrapping_detection_gcode(&context);
                    has_insert_wrapping_detection_gcode = true;
                }
                self.m_placeholder_parser.set("has_wipe_tower_this_layer", false);
                gcode += &self.set_extruder(extruder_id, print_z, false);
            }

            // let analyzer tag generator aware of a role type change
            if has_wipe_tower {
                self.m_last_processor_extrusion_role = ExtrusionRole::WipeTower;
            }

            if let Some(&loops) = skirt_loops_per_extruder.get(&extruder_id) {
                gcode += &self.extrude_skirt(loops, extruder_id, &context)?;
            }

            let no_instances = Vec::new();
            let instances_to_print = filament_to_print_instances.get(&extruder_id).unwrap_or(&no_instances);

            // BBS: In sequential (ByObject + multi-object) mode, output per-object skirt on first layer. Each object's
            // skirt is drawn by the first extruder assigned to the object(e.g. A by ext1, B by ext2).
            // Do not require prime_extruder: the first object has prime_extruder==false but still needs skirt.
            // If object has brim (object brim or support brim), skip skirt and keep brim.
            // Only when skirt_per_object is enabled; otherwise global skirt is used.
            if !object_first_extruder.is_empty() {
                for instance_to_print in instances_to_print {
                    if object_first_extruder.get(&instance_to_print.print_object) == Some(&extruder_id) {
                        gcode += &self.extrude_object_skirt(instance_to_print, extruder_id)?;
                    }
                }
            }

            // We are almost ready to print. However, we must go through all the objects twice to print the the overridden
            // extrusions first (infill/perimeter wiping feature):
            for print_wipe_extrusions in if is_anything_overridden { &[true, false][..] } else { &[false][..] } {
                if is_anything_overridden && !print_wipe_extrusions {
                    gcode += "; PURGING FINISHED\n";
                }
                for instance_to_print in instances_to_print {
                    self.print_instance(
                        &mut gcode,
                        layers,
                        layer_tools,
                        instance_to_print,
                        extruder_id,
                        is_anything_overridden.then_some(*print_wipe_extrusions),
                        &mut has_insert_timelapse_gcode,
                        &context,
                    )?;
                }
            }

            // Sublayer extrusion: if this extruder is a component of a mixed sublayer group,
            // extrude the mixed slot's geometry at the appropriate sub-Z with scaled flow.
            for grp in &layer_tools.mixed_sub_layer_groups {
                let Some(sub_idx) = grp.components_0based.iter().position(|&component| component == extruder_id) else { continue };
                let Some(mixed_instances) = filament_to_print_instances.get(&grp.mixed_slot_0based) else { continue };
                if !mixed_instances.is_empty() {
                    self.print_mixed_group(&mut gcode, layers, grp, sub_idx, mixed_instances, height, &mut has_insert_timelapse_gcode, &context)?;
                }
            }
            // Flush any pending object end label before leaving the sublayer block,
            // otherwise the wipe tower's add_object_end_labels may consume it into a
            // local temp string and the M625 would be lost for BBL printers.
            if !layer_tools.mixed_sub_layer_groups.is_empty() {
                self.m_writer.add_object_end_labels(&mut gcode);
                self.m_nominal_z = print_z;
                self.m_need_change_layer_lift_z = true;
            }
        }
        if first_layer {
            self.m_initial_layer_extruders.extend(by_extruder.iter().filter(|(_, objects)| !objects.is_empty()).map(|(&filament, _)| filament));
        }

        has_insert_timelapse_gcode |= self.m_farthest_point_timelapse.inserted_this_layer;

        // Optimization fallback: if inline insertion was expected but missed,
        // fall through to original layer-end mechanism for multi-extruder,
        // or insert here for single-extruder (which has no traditional fallback).
        if takes_photo_in_place(self) && !has_insert_timelapse_gcode {
            if self.filament_bool("retract_when_changing_layer") {
                gcode += &self.retract(false, false, auto_lift_type, true, false);
            }
            self.m_writer.add_object_change_labels(&mut gcode);
            gcode += &self.insert_timelapse_gcode(&context)?;
            has_insert_timelapse_gcode = true;
        }

        if need_insert_timelapse_gcode_for_traditional && !has_insert_timelapse_gcode {
            let is_traditional_timelapse = self.m_config.int("timelapse_type") == TimelapseType::TlTraditional as i32;
            // The traditional model of thin-walled object will have flaws for I3
            if is_i3_printer && is_traditional_timelapse {
                self.m_support_traditional_timelapse = false;
            }
            // The traditional model will have flaws for multi_extruder when switching extruder
            if num_nozzles == 2
                && is_traditional_timelapse
                && self.m_writer.filament().is_some_and(|filament| self.get_extruder_id(filament.id()) as i32 != most_used_extruder)
                && !super::pp_bool(self.m_placeholder_parser.config(), "has_wipe_tower_this_layer").unwrap_or(false)
            {
                self.m_support_traditional_timelapse = false;
            }
            if self.filament_bool("retract_when_changing_layer") {
                gcode += &self.retract(false, false, auto_lift_type, true, false);
            }
            self.m_writer.add_object_change_labels(&mut gcode);
            gcode += &self.insert_timelapse_gcode(&context)?;
        }

        result.gcode = gcode;
        result.cooling_buffer_flush = object_layer.is_some() || raft_layer.is_some() || last_layer;
        Ok(result)
    }

    /// `m_config.apply(print.m_objects[object].config(), true)`
    fn apply_object_config(&mut self, object: usize) {
        // Every key of an object's configuration is in the class's own.
        let _ = self.m_config.apply(self.print().m_objects[object].config(), true);
    }

    /// `m_layer = ...`: the layer of `layer_to_print`, its support layer when `support` is set.
    fn set_layer(&mut self, layer_to_print: &LayerToPrint<'a>, support: bool) {
        let print = self.print();
        let object = layer_to_print.object(print).expect("the layer has an object");
        self.m_layer = if support { layer_to_print.support_layer.map(|support_layer| &support_layer.layer) } else { layer_to_print.object_layer };
        self.m_support_layer = if support { layer_to_print.support_layer } else { None };
        self.m_layer_object = object;
        self.m_layer_object_layers = print.m_objects[object].layers();
    }

    /// When starting a new object, use the external motion planner for the first travel move (GCode.cpp:5869-5874).
    fn start_object_copy(&mut self, instance_to_print: &InstanceToPrint<'_, '_>) {
        let offset = self.print().m_objects[instance_to_print.print_object].instances()[instance_to_print.instance_id].shift;
        let this_object_copy = Some((instance_to_print.print_object, offset));
        if self.m_last_obj_copy != this_object_copy {
            self.m_avoid_crossing_perimeters.use_external_mp_once();
        }
        self.m_last_obj_copy = this_object_copy;
        self.set_origin(&unscale(&offset));
    }

    /// The skirt loops of a filament (GCode.cpp:5751-5780).
    fn extrude_skirt(&mut self, loops: (usize, usize), extruder_id: u32, layer: &LayerContext<'_>) -> ExportResult<String> {
        let mut gcode = String::new();
        let print = self.print();
        self.set_origin(&Vec2d::new(0., 0.));
        self.m_avoid_crossing_perimeters.use_external_mp(true);
        let done = &self.m_skirt_done;
        let mut skirt_height = (done[done.len() - 1] - if done.len() == 1 { 0. } else { done[done.len() - 2] }) as f32;
        // A step taller than every nozzle on this layer is printed at the nozzle's max height, leaving a gap below.
        if layer.multi_diameter {
            let nozzle = nozzle_diameter_for_filament(print.config(), extruder_id + 1) as f64;
            if nozzle > EPSILON {
                skirt_height = cpp_min(skirt_height, adaptive_layer_height_range(nozzle).max_height as f32);
            }
        }
        let layer_skirt_flow =
            print.skirt_flow_for_filament(extruder_id + 1).and_then(|flow| flow.with_height(skirt_height as f64)).map_err(|err| err.to_string())?;
        for entity in &print.m_skirt.entities[loops.0..loops.1] {
            gcode += &self.extrude_skirt_loop(entity, &layer_skirt_flow)?;
        }
        self.m_avoid_crossing_perimeters.use_external_mp(false);
        // Allow a straight travel move to the first object point if this is the first layer (but don't in next layers).
        if layer.first_layer && loops.0 == 0 {
            self.m_avoid_crossing_perimeters.disable_once();
        }
        Ok(gcode)
    }

    /// A skirt loop with the flow of this layer's height.
    fn extrude_skirt_loop(&mut self, entity: &ExtrusionEntityType, flow: &Flow) -> ExportResult<String> {
        let ExtrusionEntityType::Loop(skirt_loop) = entity else { return Err("The skirt holds something else than loops.".to_owned()) };
        let mut skirt_loop: ExtrusionLoop = skirt_loop.clone();
        let mm3_per_mm = flow.mm3_per_mm().map_err(|err| err.to_string())?;
        for path in &mut skirt_loop.paths {
            path.height = flow.height();
            path.width = flow.width();
            path.mm3_per_mm = mm3_per_mm;
        }
        // FIXME using the support_speed of the 1st object printed.
        self.extrude_loop(skirt_loop, "skirt", self.nozzle_float("support_speed"))
    }

    /// The skirt of one object of a print by object (GCode.cpp:5789-5818).
    fn extrude_object_skirt(&mut self, instance_to_print: &InstanceToPrint<'_, '_>, extruder_id: u32) -> ExportResult<String> {
        let mut gcode = String::new();
        let print = self.print();
        let object = instance_to_print.print_object;
        // Skip skirt when object has object brim; brim is still printed below.
        if [&print.m_brimMap, &print.m_supportBrimMap].iter().any(|brims| brims.get(&object).is_some_and(|brim| !brim.entities.is_empty())) {
            return Ok(gcode);
        }
        let print_object = &print.m_objects[object];
        self.set_origin(&unscale(&print_object.instances()[instance_to_print.instance_id].shift));
        let object_skirt_flow = print.multi_diameter_skirt_flow_on_brim_layer(print_object, extruder_id + 1).map_err(|err| err.to_string())?;
        for entity in &print_object.m_skirt.entities {
            gcode += &self.extrude_skirt_loop(entity, &object_skirt_flow)?;
        }
        Ok(gcode)
    }

    /// The brim of an object or of its supports, in the print's own coordinates (GCode.cpp:5881-5892, 5929-5941).
    fn extrude_brim(&mut self, brim: &'a ExtrusionEntityCollection) -> ExportResult<String> {
        let mut gcode = String::new();
        self.set_origin(&Vec2d::new(0., 0.));
        self.m_avoid_crossing_perimeters.use_external_mp(true);
        for ee in &brim.entities {
            gcode += &self.extrude_entity(ee, "brim", self.nozzle_float("support_speed"))?;
        }
        self.m_avoid_crossing_perimeters.use_external_mp(false);
        // Allow a straight travel move to the first object point.
        self.m_avoid_crossing_perimeters.disable_once();
        Ok(gcode)
    }

    /// The labels before an object's extrusions (GCode.cpp:5838-5867, 6070-6095). Returns the text of the start label.
    fn start_object_labels(&mut self, gcode: &mut String, instance_to_print: &InstanceToPrint<'_, '_>) -> ExportResult<String> {
        // BBS: label object id, prepare for cooling
        let label_id = instance_to_print.label_object_id;
        *gcode += &format!("; OBJECT_ID: {label_id}\n");
        let mut start_str = String::new();
        if self.m_enable_label_object {
            start_str = format!("; start printing object, unique label id: {label_id}\n");
            if self.print().is_BBL_Printer() {
                start_str += &format!("M624 {}\n", self._encode_label_ids_to_base64(&[label_id])?);
            } else {
                // BBS: support octoprint exclude object
                start_str += &format!("; printing object {}\n", self.instance_name(instance_to_print));
            }
            self.m_writer.set_object_start_str(start_str.clone());
        }
        self.exclude_object(gcode, "START", instance_to_print);
        Ok(start_str)
    }

    /// `get_instance_name(&instance_to_print.print_object, inst.id)`
    fn instance_name(&self, instance_to_print: &InstanceToPrint<'_, '_>) -> String {
        let print = self.print();
        let object = &print.m_objects[instance_to_print.print_object];
        get_instance_name(&object.model_object(print).name, object.get_klipper_object_id(), object.instances()[instance_to_print.instance_id].id)
    }

    /// Orca's implementation for skipping object, for klipper firmware printer only (GCode.cpp:5858-5867, 6016-6024).
    fn exclude_object(&mut self, gcode: &mut String, edge: &str, instance_to_print: &InstanceToPrint<'_, '_>) {
        let flavor = crate::extruder::gcode_flavor_from_int(self.print().config().int("gcode_flavor"));
        if self.m_config.boolean("exclude_object") && flavor == GCodeFlavor::Klipper {
            *gcode += &format!("EXCLUDE_OBJECT_{edge} NAME={}\n", self.instance_name(instance_to_print));
            if !self.m_config.boolean("use_relative_e_distances") {
                *gcode += &self.m_writer.reset_e(true);
            }
        }
    }

    /// The text that ends an object's label.
    fn stop_object_label(&self, label_id: usize) -> String {
        let mut end_str = format!("; stop printing object, unique label id: {label_id}\n");
        if self.print().is_BBL_Printer() {
            end_str += "M625\n";
        }
        end_str
    }

    /// The labels after an object's extrusions (GCode.cpp:6004-6026, 6330-6350).
    fn end_object_labels(&mut self, gcode: &mut String, instance_to_print: &InstanceToPrint<'_, '_>) {
        // Don't set m_gcode_label_objects_end if you don't had to write the m_gcode_label_objects_start.
        if !self.m_writer.empty_object_start_str() {
            self.m_writer.set_object_start_str(String::new());
        } else if self.m_enable_label_object {
            let end_str = self.stop_object_label(instance_to_print.label_object_id);
            self.m_writer.set_object_end_str(end_str);
        }
        self.exclude_object(gcode, "END", instance_to_print);
    }

    /// Supports of a layer along the shortest way from here (GCode.cpp:5913-5918, 6322-6327).
    fn extrude_support_of_role(&mut self, support: &ExtrusionEntityCollection, support_extrusion_role: ExtrusionRole) -> ExportResult<String> {
        let chained = support.chained_path_from_self(&self.m_last_pos, support_extrusion_role);
        let mut gcode = self.extrude_support(&chained)?;
        if support_extrusion_role == ExtrusionRole::SupportMaterialInterface {
            // erSupportMaterialInterface may be mixed with erSupportIroning, thus, should also make ironing here
            let chained = support.chained_path_from_self(&self.m_last_pos, ExtrusionRole::SupportIroning);
            gcode += &self.extrude_support(&chained)?;
        }
        Ok(gcode)
    }

    /// The supports, walls and fills of an instance (GCode.cpp:5825-6028). `print_wipe_extrusions` is set when a
    /// filament change is wiped into the layer's extrusions: true for the first of the two passes.
    #[allow(clippy::too_many_arguments)]
    fn print_instance<'e>(
        &mut self,
        gcode: &mut String,
        layers: &[LayerToPrint<'a>],
        layer_tools: &LayerTools,
        instance_to_print: &InstanceToPrint<'_, 'e>,
        extruder_id: u32,
        print_wipe_extrusions: Option<bool>,
        has_insert_timelapse_gcode: &mut bool,
        layer: &LayerContext<'_>,
    ) -> ExportResult<()> {
        let print = self.print();
        let wipes = print_wipe_extrusions == Some(true);
        let object = instance_to_print.print_object;
        let layer_to_print = &layers[instance_to_print.layer_id];
        // To control print speed of the 1st object layer printed over raft interface.
        let raft_layers = print.m_objects[object].slicing_parameters().raft_layers();
        let object_layer_over_raft = layer_to_print.object_layer.is_some_and(|l| l.id() > 0 && raft_layers == l.id());
        let _ = self.m_config.apply(print.default_region_config(), false);
        self.apply_object_config(object);
        self.set_layer(layer_to_print, layer_to_print.object_layer.is_none());
        self.m_object_layer_over_raft = object_layer_over_raft;
        if self.m_config.boolean("reduce_crossing_wall") {
            self.m_avoid_crossing_perimeters.init_layer(self.m_layer.expect("set above"));
        }

        let mut temp_start_str = self.start_object_labels(gcode, instance_to_print)?;

        self.start_object_copy(instance_to_print);
        if let Some(support) = instance_to_print.object_by_extruder.support {
            self.set_layer(layer_to_print, true);
            self.m_object_layer_over_raft = false;

            // BBS: print supports' brims first
            if self.m_objSupportsWithBrim.contains(&object) && !wipes {
                *gcode += &self.extrude_brim(&print.m_supportBrimMap[&object])?;
                self.m_objSupportsWithBrim.remove(&object);
            }
            self.start_object_copy(instance_to_print);

            // BBS
            let wiping_extrusions = layer_tools.wiping_extrusions();
            let support_extrusion_role = instance_to_print.object_by_extruder.support_extrusion_role.unwrap_or(ExtrusionRole::Mixed);
            let is_overridden = if support_extrusion_role == ExtrusionRole::SupportMaterialInterface {
                wiping_extrusions.is_support_interface_overridden(object as u64)
            } else {
                wiping_extrusions.is_support_overridden(object as u64)
            };
            if is_overridden == wipes {
                *gcode += &self.extrude_support_of_role(support, support_extrusion_role)?;
                self.filament_info(extruder_id).use_for_support = true;
            }

            self.set_layer(layer_to_print, layer_to_print.object_layer.is_none());
            self.m_object_layer_over_raft = object_layer_over_raft;
        }
        // FIXME order islands?
        // Sequential tool path ordering of multiple parts within the same object, aka. perimeter tracking (#5511)
        let mut by_region_per_copy_cache: Vec<Region<'e>> = Vec::new();
        for island in &instance_to_print.object_by_extruder.islands {
            let by_region_specific = match print_wipe_extrusions {
                Some(wiping) => {
                    Island::by_region_per_copy(island, &mut by_region_per_copy_cache, instance_to_print.instance_id as u32, extruder_id, wiping)
                }
                None => &island.by_region,
            };
            // BBS: add brim by obj by extruder
            if self.is_object_brim_layer(layer, layer_tools, object, extruder_id) && self.m_objsWithBrim.contains(&object) && !wipes {
                *gcode += &self.extrude_brim(&print.m_brimMap[&object])?;
                self.m_objsWithBrim.remove(&object);
            }
            self.start_object_copy(instance_to_print);
            // FIXME the following code prints regions in the order they are defined, the path is not optimized in any way.
            let labels = Some((instance_to_print.label_object_id, &mut temp_start_str));
            self.extrude_island(gcode, by_region_specific, has_insert_timelapse_gcode, labels, layer)?;
            self.filament_info(extruder_id).use_for_object = true;
        }
        self.end_object_labels(gcode, instance_to_print);
        Ok(())
    }

    /// The walls, fills and ironing of an island, with the traditional timelapse between the walls and the fills of a
    /// printer whose bed moves (GCode.cpp:5963-6001, 6283-6311). `labels` are the label id and the start label of the
    /// object, which the photo is taken outside of.
    fn extrude_island(
        &mut self,
        gcode: &mut String,
        by_region: &[Region<'_>],
        has_insert_timelapse_gcode: &mut bool,
        labels: Option<(usize, &mut String)>,
        layer: &LayerContext<'_>,
    ) -> ExportResult<()> {
        // BBS: for first layer, we always print wall firstly to get better bed adhesive force
        // This behaviour is same with cura
        let infill_first = layer.is_infill_first && !layer.first_layer;
        if !infill_first {
            *gcode += &self.extrude_perimeters(by_region)?;
        }
        if !layer.has_wipe_tower
            && layer.need_insert_timelapse_gcode_for_traditional
            && layer.is_i3_printer
            && !*has_insert_timelapse_gcode
            && has_infill(by_region)
        {
            *gcode += &self.retract(false, false, layer.auto_lift_type, true, false);
            let mut no_label = String::new();
            let (label_id, temp_start_str) = labels.unwrap_or((0, &mut no_label));
            if !temp_start_str.is_empty() && self.m_writer.empty_object_start_str() {
                *gcode += &self.stop_object_label(label_id);
            }
            *gcode += &self.insert_timelapse_gcode(layer)?;
            if !temp_start_str.is_empty() && self.m_writer.empty_object_start_str() {
                *gcode += temp_start_str;
            }
            temp_start_str.clear();
            *has_insert_timelapse_gcode = true;
        }
        *gcode += &self.extrude_infill(by_region, false)?;
        if infill_first {
            *gcode += &self.extrude_perimeters(by_region)?;
        }
        // ironing
        *gcode += &self.extrude_infill(by_region, true)?;
        Ok(())
    }

    /// The extrusions of a mixed filament's slot that the component `sub_idx` prints at its part of the layer's height
    /// (GCode.cpp:6031-6357).
    #[allow(clippy::too_many_arguments)]
    fn print_mixed_group(
        &mut self,
        gcode: &mut String,
        layers: &[LayerToPrint<'a>],
        grp: &MixedSubLayerGroup,
        sub_idx: usize,
        instances: &[InstanceToPrint<'_, '_>],
        height: f32,
        has_insert_timelapse_gcode: &mut bool,
        layer: &LayerContext<'_>,
    ) -> ExportResult<()> {
        let print = self.print();
        let extruder_id = grp.components_0based[sub_idx];
        let lh = if grp.layer_height > 0. { grp.layer_height } else { height as f64 };
        let cumulative_h = grp.sub_heights[..sub_idx].iter().fold(0.0, |sum, sub_height| sum + sub_height);
        let default_sub_h = grp.sub_heights[sub_idx];
        let default_sub_z = layer.print_z - lh + cumulative_h + default_sub_h;

        self.m_sub_layer_flow_ratio = default_sub_h / lh;
        self.m_sub_layer_height = default_sub_h;
        self.m_nominal_z = default_sub_z;
        self.m_writer.set_avoid_z_descent_travel(true);

        *gcode += &self.set_extruder(extruder_id, default_sub_z, false);

        for instance_to_print in instances {
            // --- Shared instance preamble ---
            let layer_to_print = &layers[instance_to_print.layer_id];
            let _ = self.m_config.apply(print.default_region_config(), false);
            self.apply_object_config(instance_to_print.print_object);
            self.set_layer(layer_to_print, layer_to_print.object_layer.is_none());
            self.start_object_labels(gcode, instance_to_print)?;
            let offset = print.m_objects[instance_to_print.print_object].instances()[instance_to_print.instance_id].shift;
            self.set_origin(&unscale(&offset));

            let (emit_plan, obj_sub_z, use_per_volume) =
                self.mixed_emit_plan(grp, sub_idx, instance_to_print, lh, (default_sub_h, default_sub_z), layer.print_z);

            // --- Unified emission loop ---
            for entry in &emit_plan {
                self.m_sub_layer_flow_ratio = entry.sub_h / lh;
                self.m_sub_layer_height = entry.sub_h;
                self.m_nominal_z = entry.sub_z;
                // Use the same lazy-Z mechanism as change_layer():
                // set the flag so travel_to fires even when m_last_pos
                // coincides with the first extrusion point, ensuring Z
                // reaches sub_z via the combined XY+Z move.
                self.m_need_change_layer_lift_z = true;

                for island in &instance_to_print.object_by_extruder.islands {
                    let subset: Vec<Region<'_>>;
                    let by_region_specific = match entry.volume {
                        None => &island.by_region,
                        Some(volume) => {
                            let belongs = |r: usize| print.get_print_region(r).borrow().gradient_volume_id().id == volume;
                            subset = (island.by_region.iter().enumerate())
                                .map(|(r, region)| if belongs(r) { region.clone() } else { Region::default() })
                                .collect();
                            &subset
                        }
                    };
                    self.extrude_island(gcode, by_region_specific, has_insert_timelapse_gcode, None, layer)?;
                }
            }

            // --- Shared support ---
            if let Some(support) = instance_to_print.object_by_extruder.support.filter(|support| !support.entities.is_empty()) {
                if use_per_volume {
                    self.m_nominal_z = obj_sub_z;
                    self.m_need_change_layer_lift_z = true;
                }
                let support_role = instance_to_print.object_by_extruder.support_extrusion_role.unwrap_or(ExtrusionRole::Mixed);
                *gcode += &self.extrude_support_of_role(support, support_role)?;
            }

            // --- Shared instance footer ---
            self.end_object_labels(gcode, instance_to_print);
        }

        self.m_sub_layer_flow_ratio = 0.0;
        self.m_sub_layer_height = 0.0;
        self.m_writer.set_avoid_z_descent_travel(false);
        Ok(())
    }

    /// The passes of an instance over its mixed filament's slot (GCode.cpp:6097-6256), the height of its supports, and
    /// whether the passes go by volume. Each entry represents one travel_to_z + extrude pass. Per-object mode produces
    /// exactly 1 entry (all regions, single sub_z); per-volume mode produces N entries for tagged volumes plus an
    /// optional entry for untagged residue.
    fn mixed_emit_plan(
        &self,
        grp: &MixedSubLayerGroup,
        sub_idx: usize,
        instance_to_print: &InstanceToPrint<'_, '_>,
        lh: f64,
        (default_sub_h, default_sub_z): (f64, f64),
        print_z: f64,
    ) -> (Vec<SubLayerEmitEntry>, f64, bool) {
        let print = self.print();
        let object = instance_to_print.print_object;
        let use_per_volume = grp.is_gradient && grp.per_volume_gradient.keys().any(|key| key.obj == object);
        let compute_sub_zh = |(r1, r2): (f64, f64)| -> (f64, f64) {
            let sub_height = |ci: usize| if ci as i32 == grp.gradient_first_sorted_idx { r1 * lh } else { r2 * lh };
            let cum = (0..sub_idx).fold(0.0, |cum, ci| cum + sub_height(ci));
            let sub_h = sub_height(sub_idx);
            (sub_h, print_z - lh + cum + sub_h)
        };
        let of_object = || grp.per_object_gradient.get(&object).map(|gradient| compute_sub_zh(gradient_ratios(gradient)));

        if !use_per_volume {
            // Legacy per-object path: single entry, no region filter.
            let (sub_h, sub_z) = if grp.is_gradient { of_object() } else { None }.unwrap_or((default_sub_h, default_sub_z));
            return (vec![SubLayerEmitEntry { sub_h, sub_z, volume: None }], sub_z, false);
        }

        let slot_1b = (grp.mixed_slot_0based + 1) as i32;
        // Discover tagged volumes and untagged presence for this instance.
        let mut tagged_volumes_present: BTreeSet<usize> = BTreeSet::new();
        let mut has_untagged_for_slot = false;
        for island in &instance_to_print.object_by_extruder.islands {
            for (r, region) in island.by_region.iter().enumerate() {
                if region.perimeters.is_empty() && region.infills.is_empty() {
                    continue;
                }
                let print_region = print.get_print_region(r);
                let print_region = print_region.borrow();
                let keys = ["wall_filament", "sparse_infill_filament", "solid_infill_filament"];
                if keys.iter().all(|key| print_region.config().int(key) != slot_1b) {
                    continue;
                }
                match print_region.gradient_volume_id().id {
                    0 => has_untagged_for_slot = true,
                    volume => {
                        tagged_volumes_present.insert(volume);
                    }
                }
            }
        }

        let mut emit_plan = Vec::new();
        // One entry per tagged volume.
        for target_vid in tagged_volumes_present {
            let Some(vg) = grp.per_volume_gradient.get(&VolumeKey { obj: object, volume_id: target_vid }) else { continue };
            let (r1, r2) = gradient_ratios(vg);

            let mut vol_no_split = false;
            if grp.components_0based.len() == 2 && vg.current_idx + 1 == vg.total_layers {
                let first_sorted_comp = grp.components_0based[grp.gradient_first_sorted_idx as usize];
                let other_comp = grp.components_0based[1 - grp.gradient_first_sorted_idx as usize];
                let (dominant, other) = if r1 >= r2 { (first_sorted_comp, other_comp) } else { (other_comp, first_sorted_comp) };
                if dominant < other {
                    vol_no_split = true;
                    if grp.components_0based[sub_idx] != dominant {
                        continue;
                    }
                }
            }
            let (sub_h, sub_z) = if vol_no_split { (lh, print_z) } else { compute_sub_zh((r1, r2)) };
            emit_plan.push(SubLayerEmitEntry { sub_h, sub_z, volume: Some(target_vid) });
        }

        let mut obj_sub_z = default_sub_z;
        // Optional entry for untagged regions (modifier / painted / fuzzy_skin).
        if has_untagged_for_slot {
            let (sub_h, sub_z) = of_object().unwrap_or((default_sub_h, default_sub_z));
            obj_sub_z = sub_z;
            emit_plan.push(SubLayerEmitEntry { sub_h, sub_z, volume: Some(0) });
        }
        (emit_plan, obj_sub_z, true)
    }
}
