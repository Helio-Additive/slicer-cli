//! Travel moves, the choice to retract before them and the filament change without a prime tower
//! (GCode.cpp:4844-4917, 8198-8496, 8617-8991).

use super::thrown::ExportResult;
use super::gcode_class::GCode;
use super::placeholder_parser_integration::SetOption;
use super::wipe_tower_integration::{filament_area, set_flush_lengths};
use super::{check_add_eol, custom_gcode_changes_tool, get_nozzle_diameters_by_nozzle_id, get_nozzle_volume_types_by_nozzle_id};
use crate::clipper::libcxx_sort;
use crate::clipper_utils::intersection_pl_clib;
use crate::config::DynamicConfig;
use crate::config_access::ConfigAccess;
use crate::extrusion_entity::{is_perimeter, ExtrusionRole};
use crate::g_code_writer::{GCodeWriterTravelToXyShort, GCodeWriterTravelToXyzShort, LiftType, TemperatureCommandType, SLOPE_THRESHOLD};
use crate::gcode::avoid_crossing_perimeters::LayerOwner;
use crate::gcode::g_code_processor::get_last_z_from_gcode;
use crate::geometry::{BoundingBox, ExPolygon, Point, Polyline, Vec3d};
use crate::libslic3r::{cpp_max, scaling_factor, EPSILON};
use crate::multi_nozzle_utils::LayeredNozzleGroupResult;
use crate::print_config::config_def::DynamicPrintConfig;
use crate::print_config::enums::{FilamentMetalStickiness, PrimeVolumeMode, ReduceInfillRetractionMode, ZHopType};

/// `scale_(val)`: a double.
fn scale_(val: f64) -> f64 {
    val / scaling_factor()
}

impl<'a> GCode<'a> {
    /// What the avoid crossing planner reaches from the current layer.
    pub(super) fn layer_owner(&self) -> LayerOwner<'a> {
        LayerOwner { print: self.print(), object: self.m_layer_object, support_layer: self.m_support_layer }
    }

    /// `m_avoid_crossing_perimeters.travel_to(*this, point, &could_be_wipe_disabled)`
    fn avoid_crossing_perimeters_travel_to(&mut self, point: &Point, could_be_wipe_disabled: &mut bool) -> Polyline {
        let mut planner = std::mem::take(&mut self.m_avoid_crossing_perimeters);
        let travel = planner.travel_to(self, &self.layer_owner(), point, could_be_wipe_disabled);
        self.m_avoid_crossing_perimeters = planner;
        travel
    }

    /// GCode.cpp:8198-8340 `std::string GCode::travel_to(const Point &point, ExtrusionRole role, std::string comment,
    /// double z)`: `point` is in print coordinates, `z` is `f64::MAX` for the layer's own height.
    pub fn travel_to(&mut self, point: &Point, role: ExtrusionRole, comment: &str, z: f64) -> String {
        // Define the travel move as a line between current position and the taget point. This is expressed in print
        // coordinates, so it will need to be translated by this->origin in order to get G-code coordinates.
        let mut travel = Polyline::from_points(vec![*self.last_pos(), *point]);

        // check whether a straight travel move would need retraction
        let mut lift_type = LiftType::SpiralLift;
        let mut needs_retraction = self.needs_retraction(&travel, role, &mut lift_type);
        // check whether wipe could be disabled without causing visible stringing
        let mut could_be_wipe_disabled = false;
        // Save state of use_external_mp_once for the case that will be needed to call twice
        // m_avoid_crossing_perimeters.travel_to.
        let used_external_mp_once = self.m_avoid_crossing_perimeters.used_external_mp_once();
        let reduce_crossing_wall = self.m_config.boolean("reduce_crossing_wall");
        // Custom G-code blocks may move the head on their own, after which the writer flags the position as unknown:
        // a detour planned from last_pos() would go back to a stale point.
        let can_plan_detour = reduce_crossing_wall && self.m_writer.is_current_position_clear();

        // BBS: don't generate detour travel paths when current position is very close to the last position
        if can_plan_detour
            && !self.m_avoid_crossing_perimeters.disabled_once()
            && travel.length() > scale_(self.filament_float("retraction_minimum_travel"))
        {
            travel = self.avoid_crossing_perimeters_travel_to(point, &mut could_be_wipe_disabled);
            // check again whether the new travel path still needs a retraction
            needs_retraction = self.needs_retraction(&travel, role, &mut lift_type);
        }

        // Re-allow reduce_crossing_wall for the next travel moves
        self.m_avoid_crossing_perimeters.reset_once_modifiers();

        // generate G-code for the travel move
        let mut gcode = String::new();
        if needs_retraction {
            if reduce_crossing_wall && could_be_wipe_disabled && !self.m_last_scarf_seam_flag {
                self.m_wipe.reset_path();
            }

            let last_post_before_retract = *self.last_pos();
            gcode += &self.retract(false, false, lift_type, false, false);
            // When "Wipe while retracting" is enabled, then extruder moves to another position, and travel from this
            // position can cross perimeters.
            if last_post_before_retract != *self.last_pos() && can_plan_detour {
                // If in the previous call of m_avoid_crossing_perimeters.travel_to was use_external_mp_once set to
                // true restore this value for next call.
                if used_external_mp_once {
                    self.m_avoid_crossing_perimeters.use_external_mp_once();
                }
                travel = self.avoid_crossing_perimeters_travel_to(point, &mut false);
                // If state of use_external_mp_once was changed reset it to right value.
                if used_external_mp_once {
                    self.m_avoid_crossing_perimeters.reset_once_modifiers();
                }
            }
        } else {
            // Reset the wipe path when traveling, so one would not wipe along an old path.
            self.m_wipe.reset_path();
        }

        // if needed, write the gcode_label_objects_end then gcode_label_objects_start
        self.m_writer.add_object_change_labels(&mut gcode);
        // use G1 because we rely on paths being straight (G0 may make round paths)
        if travel.points.len() >= 2 {
            // Determine if we should use short travel acceleration, to reduce vertical fine artifacts near external
            // perimeters.
            let mut short = false;
            if !self.on_first_layer() {
                // Check if short travel acceleration is enabled (value > 0)
                let extruder_id = self.current_extruder_id();
                let short_accel = self.m_writer.get_travel_short_acceleration();
                if extruder_id < short_accel.len() && short_accel[extruder_id] > 0 {
                    let travel_length = travel.length() * scaling_factor();
                    let min_travel = self.filament_float("retraction_minimum_travel");
                    short = (role == ExtrusionRole::ExternalPerimeter || role == ExtrusionRole::OverhangPerimeter) && travel_length < min_travel;
                }
            }

            if self.m_config.float("default_jerk") > 0. && !self.is_bbl_printer() {
                let jerk = self.m_config.float(if self.on_first_layer() { "initial_layer_jerk" } else { "travel_jerk" });
                if jerk > 0. {
                    gcode += &self.m_writer.set_jerk_xy(jerk);
                }
            }

            let target_z = if z == f64::MAX { self.m_nominal_z } else { z };
            let last = travel.points.len() - 1;
            if self.m_spiral_vase.is_some() {
                // No lazy z lift for spiral vase mode
                for p in &travel.points[1..] {
                    let dest = self.point_to_gcode(p);
                    gcode += &GCodeWriterTravelToXyShort::travel_to_xy(&mut self.m_writer, dest, comment, short);
                }
                if (self.m_writer.get_position().z - target_z).abs() > EPSILON {
                    gcode += &self.m_writer.travel_to_z(target_z, "restore spiral vase layer Z");
                }
            } else {
                for (i, p) in travel.points.iter().enumerate().skip(1) {
                    let dest = self.point_to_gcode(p);
                    let nominal = Vec3d::new(dest.x, dest.y, self.m_nominal_z);
                    if last == 1 {
                        // No extra movements emitted by avoid_crossing_perimeters, simply move to the end point with z
                        // change. BBS: lift to normal z, then to start z
                        if self.m_scarf_seam_start {
                            gcode += &GCodeWriterTravelToXyzShort::travel_to_xyz(&mut self.m_writer, nominal, comment, short);
                        }
                        let dest3d = Vec3d::new(dest.x, dest.y, target_z);
                        gcode += &GCodeWriterTravelToXyzShort::travel_to_xyz(&mut self.m_writer, dest3d, comment, short);
                    } else if i == 1 {
                        // Lift to normal z at beginning
                        gcode += &GCodeWriterTravelToXyzShort::travel_to_xyz(&mut self.m_writer, nominal, comment, short);
                    } else if z != f64::MAX && i == last {
                        // Apply z_ratio for the very last point. BBS: lift to normal z, then to start z
                        if self.m_scarf_seam_start {
                            gcode += &GCodeWriterTravelToXyShort::travel_to_xy(&mut self.m_writer, dest, comment, short);
                        }
                        let dest3d = Vec3d::new(dest.x, dest.y, z);
                        gcode += &GCodeWriterTravelToXyzShort::travel_to_xyz(&mut self.m_writer, dest3d, comment, short);
                    } else {
                        // For all points in between, no z change
                        gcode += &GCodeWriterTravelToXyShort::travel_to_xy(&mut self.m_writer, dest, comment, short);
                    }
                }
            }
            self.set_last_pos(travel.points[last]);
        }

        gcode
    }

    /// GCode.cpp:8348-8361 `LiftType GCode::to_lift_type(ZHopType z_hop_types)`
    pub(super) fn to_lift_type(z_hop_types: i32) -> LiftType {
        if z_hop_types == ZHopType::ZhtSlope as i32 {
            LiftType::SlopeLift
        } else if z_hop_types == ZHopType::ZhtSpiral as i32 {
            LiftType::SpiralLift
        } else {
            // if no corresponding lift type, use normal lift
            LiftType::NormalLift
        }
    }

    /// `ZHopType(FILAMENT_CONFIG(z_hop_types))`
    pub(super) fn z_hop_type(&self) -> i32 {
        self.m_config.int_at("z_hop_types", self.get_filament_config_index(self.current_filament_id() as i32))
    }

    /// The function `is_through_overhang` of `needs_retraction` (GCode.cpp:8370-8427). `travel` is in the current
    /// plate's coordinate system.
    fn is_through_overhang(&self, travel: &Polyline) -> bool {
        let travel_bbox = BoundingBox::from_points(&travel.points);

        // do not scale for z
        let protect_z = 0.4_f32;
        let z_end = self.m_layer.map_or(0.0_f32, |layer| layer.print_z as f32);
        let z_start = cpp_max(0.0_f32, z_end - protect_z);
        let print = self.print();
        let mut layers_of_objects = Vec::new();
        let mut boxes = Vec::new();
        let mut shifts = Vec::new();
        let order = print.layers_sorted_for_object(z_start, z_end, &mut layers_of_objects, &mut boxes, &mut shifts);

        for idx in order {
            let mut sorted = false;
            for &instance_shift in &shifts[idx] {
                let mut instance_bbox = boxes[idx];
                // BBS: Don't need to check when bounding box of overhang area is empty(undefined)
                if !instance_bbox.is_defined() {
                    continue;
                }
                instance_bbox.offset(scale_(EPSILON));
                instance_bbox.translate(instance_shift);
                if !instance_bbox.overlap(&travel_bbox) {
                    continue;
                }
                let area = ExPolygon::from(instance_bbox.polygon());
                if intersection_pl_clib(std::slice::from_ref(travel), &[area]).is_empty() {
                    continue;
                }

                let layer_of = |&(object, layer): &(usize, usize)| &print.m_objects[object].m_layers[layer];
                if !sorted {
                    libcxx_sort(&mut layers_of_objects[idx], |left, right| {
                        layer_of(left).loverhangs_bbox.area() > layer_of(right).loverhangs_bbox.area()
                    });
                    sorted = true;
                }

                for layer in &layers_of_objects[idx] {
                    for overhang in &layer_of(layer).loverhangs {
                        let mut overhang = overhang.clone();
                        overhang.translate(instance_shift);
                        if !BoundingBox::from_points(&overhang.contour.points).overlap(&travel_bbox) {
                            continue;
                        }
                        if !intersection_pl_clib(std::slice::from_ref(travel), &[overhang]).is_empty() {
                            return true;
                        }
                    }
                }
            }
        }
        false
    }

    /// GCode.cpp:8363-8496 `bool GCode::needs_retraction(const Polyline &travel, ExtrusionRole role, LiftType&
    /// lift_type)`
    pub fn needs_retraction(&mut self, travel: &Polyline, role: ExtrusionRole, lift_type: &mut LiftType) -> bool {
        let minimum_travel = scale_(self.filament_float("retraction_minimum_travel"));
        if travel.length() < minimum_travel {
            // skip retraction if the move is shorter than the configured threshold
            return false;
        }

        let max_z_hop = self.m_config.floats("z_hop").iter().fold(0.0_f32, |max, &z_hop| cpp_max(max, z_hop as f32));
        let travel_len_thresh = scale_(max_z_hop as f64 / SLOPE_THRESHOLD.tan()) as f32;

        // A detour around the perimeters that ends where it starts has one point (`to_polyline()` of AvoidCrossingPerimeters.cpp
        // drops the repeated one); the C++ reads the second all the same, past the end.
        let second = travel.points.get(1).unwrap_or(&travel.points[0]);
        let mut clipped_travel = Polyline::from_points(vec![travel.points[0], *second]);
        if clipped_travel.length() > travel_len_thresh as f64 {
            let (front, back) = (clipped_travel.points[0], clipped_travel.points[1]);
            let delta = back - front;
            // Point.hpp `Point operator*(const Point& l, const double& r)`: the product is truncated.
            let ratio = travel_len_thresh as f64 / clipped_travel.length();
            clipped_travel.points[1] = front + Point::new((delta.x as f64 * ratio) as i64, (delta.y as f64 * ratio) as i64);
        }
        // BBS: translate to current plate coordinate system
        let offset = self.m_writer.get_xy_offset();
        clipped_travel.translate(Point::new(
            scale_(self.m_origin.x - offset.0 as f64) as i64,
            scale_(self.m_origin.y - offset.1 as f64) as i64,
        ));

        let lift = |this: &Self| match this.z_hop_type() {
            z_hop if z_hop != ZHopType::ZhtAuto as i32 => Self::to_lift_type(z_hop),
            _ if this.is_through_overhang(&clipped_travel) => LiftType::SpiralLift,
            _ => LiftType::SlopeLift,
        };

        // BBS: force to retract when leave from external perimeter for a long travel
        if is_perimeter(self.m_last_processor_extrusion_role) && self.m_last_processor_extrusion_role != ExtrusionRole::Perimeter {
            *lift_type = lift(self);
            return true;
        }

        if role == ExtrusionRole::SupportMaterial || role == ExtrusionRole::SupportTransition {
            // skip retraction if this is a travel move inside a support material island
            if let Some(support_layer) = self.m_support_layer {
                if support_layer.support_islands.iter().any(|support_island| support_island.contains_polyline(travel)) {
                    return false;
                }
            }
        }

        // BBS: need retract when long moving to print perimeter to avoid dropping of material
        let mode = self.m_config.int("reduce_infill_retraction_mode");
        let should_reduce = if mode == ReduceInfillRetractionMode::RirEnabled as i32 {
            true
        } else if mode == ReduceInfillRetractionMode::RirAuto as i32 {
            let filament = self.get_filament_config_index(self.current_filament_id() as i32);
            let metal_stickiness = self.m_config.int_at("filament_metal_stickiness", filament);
            // fmsNone (untested/custom filament) is treated as Low for backward compatibility
            metal_stickiness == FilamentMetalStickiness::FmsLow as i32 || metal_stickiness == FilamentMetalStickiness::FmsNone as i32
        } else {
            false
        };
        let inner_wall_line_width = self.m_config.float("inner_wall_line_width");
        let wall_proximity_distance =
            if inner_wall_line_width > 0. { inner_wall_line_width } else { self.m_config.float_at("nozzle_diameter", self.current_extruder_id()) };
        if should_reduce && !is_perimeter(role) && self.m_config.float("sparse_infill_density") > 0. {
            if let Some(layer) = self.m_layer {
                if self.m_retract_when_crossing_perimeters.travel_inside_internal_regions_no_wall_crossing(
                    layer,
                    travel,
                    scale_(wall_proximity_distance) as i64,
                    minimum_travel as i64,
                ) {
                    return false;
                }
            }
        }

        // retract if reduce_infill_retraction is disabled or doesn't apply when role is perimeter
        *lift_type = lift(self);
        true
    }

    /// The values of `filament_start_gcode` and `filament_end_gcode` that describe the nozzles.
    pub(super) fn set_nozzle_tables(config: &mut DynamicConfig, group_result: &LayeredNozzleGroupResult) {
        config.set_floats("nozzle_diameter_at_nozzle_id", get_nozzle_diameters_by_nozzle_id(Some(group_result)));
        config.set_strings("nozzle_volume_types", get_nozzle_volume_types_by_nozzle_id(Some(group_result)));
    }

    /// BBS: never use for Bambu Printer (GCode.cpp:8668-8669, 8984-8985)
    fn pressure_advance_of(&self, filament_id: u32) -> String {
        if !self.is_bbl_printer() && self.m_config.bool_at("enable_pressure_advance", filament_id as usize) {
            return self.m_writer.set_pressure_advance(self.m_config.float_at("pressure_advance", filament_id as usize), false);
        }
        String::new()
    }

    /// `filament_in_first_layer_phase(id) ? nozzle_temperature_initial_layer : nozzle_temperature`
    fn filament_temperature(&self, filament_id: u32) -> i32 {
        let index = self.get_filament_config_index(filament_id as i32);
        let key = if self.filament_in_first_layer_phase(filament_id) { "nozzle_temperature_initial_layer" } else { "nozzle_temperature" };
        self.m_config.int_at(key, index)
    }

    /// GCode.cpp:8617-8991 `std::string GCode::set_extruder(unsigned int new_filament_id, double print_z, bool
    /// by_object)`
    pub fn set_extruder(&mut self, new_filament_id: u32, print_z: f64, by_object: bool) -> ExportResult<String> {
        let new_extruder_id = self.get_extruder_id(new_filament_id) as i32;
        if !self.m_writer.need_toolchange(new_filament_id) {
            return Ok(String::new());
        }
        let Some(group_result) = self.group_result() else { return Ok(String::new()) };
        let new_nozzle_id = group_result.get_nozzle_id(new_filament_id as i32, self.m_layer_index);
        let new = new_filament_id as usize;
        let filament_start_gcode = self.m_config.string_at("filament_start_gcode", new).to_owned();

        // if we are running a single-extruder setup, just set the extruder and return nothing
        if !self.m_writer.multiple_extruders {
            self.set_current_filament_placeholders(new_filament_id, new_extruder_id, new_nozzle_id);
            let mut gcode = String::new();
            // Append the filament start G-code.
            if !filament_start_gcode.is_empty() {
                let mut config = DynamicConfig::new();
                config.set_integer("current_filament_id", new_filament_id as i32);
                config.set_integer("current_extruder_id", new_extruder_id);
                config.set_integer("current_nozzle_id", new_nozzle_id);
                Self::set_nozzle_tables(&mut config, &group_result);
                config.set_integer("layer_num", self.m_layer_index.max(0));
                gcode += &self.placeholder_parser_process("filament_start_gcode", &filament_start_gcode, new_filament_id, Some(&config));
                check_add_eol(&mut gcode);
            }
            gcode += &self.pressure_advance_of(new_filament_id);
            gcode += &self.m_writer.toolchange(new_filament_id, new_nozzle_id as u32);
            return Ok(gcode);
        }

        // BBS. Should be placed before retract.
        self.m_toolchange_count += 1;
        self.m_filament_change_sequence.push(new_filament_id);
        self.m_nozzle_change_sequence.push(new_nozzle_id as u32);

        // prepend retraction on the current extruder
        let mut gcode = self.retract(true, false, LiftType::SpiralLift, false, false);

        // Always reset the extrusion path, even if the tool change retract is set to zero.
        self.m_wipe.reset_path();

        // BBS: insert skip object label before change filament while by object
        if by_object {
            self.m_writer.add_object_change_labels(&mut gcode);
        } else {
            self.m_writer.add_object_end_labels(&mut gcode);
        }

        let mut add_change_filament_624 = false;
        let writer_filament = self.m_writer.filament().map(|filament| filament.id());
        if let Some(old_filament_id) = writer_filament {
            // Process the custom filament_end_gcode. set_extruder() is only called if there is no wipe tower
            // so it should not be injected twice.
            let filament_end_gcode = self.m_config.string_at("filament_end_gcode", old_filament_id as usize).to_owned();
            if !self.m_filament_instances_code.is_empty() {
                gcode += &format!("M624 {}\n", std::mem::take(&mut self.m_filament_instances_code));
                add_change_filament_624 = true;
            }
            if !filament_end_gcode.is_empty() {
                let mut config = DynamicConfig::new();
                config.set_integer("current_filament_id", old_filament_id as i32);
                config.set_integer("current_extruder_id", self.m_writer.get_curr_extruder_id());
                config.set_integer("current_nozzle_id", group_result.get_nozzle_id(old_filament_id as i32, self.m_layer_index));
                Self::set_nozzle_tables(&mut config, &group_result);
                config.set_integer("layer_num", self.m_layer_index);
                gcode += &self.placeholder_parser_process("filament_end_gcode", &filament_end_gcode, old_filament_id, Some(&config));
                check_add_eol(&mut gcode);
            }
        }

        // If ooze prevention is enabled, park current extruder in the nearest
        // standby point and set it to the standby temperature.
        if self.m_ooze_prevention.enable && writer_filament.is_some() {
            let ooze_prevention = std::mem::take(&mut self.m_ooze_prevention);
            gcode += &ooze_prevention.pre_toolchange(self);
            self.m_ooze_prevention = ooze_prevention;
        }

        // BBS
        let new_index = self.get_filament_config_index(new_filament_id as i32);
        let new_retract_length = self.m_config.float_at("retraction_length", new_index) as f32;
        let new_retract_length_toolchange = self.m_config.float_at("retract_length_toolchange", new) as f32;
        let new_extruder_retracted_length = self.m_writer.get_extruder_retracted_length(new_filament_id as i32) as f32;
        // BBS: if print_z == 0 use first layer temperature
        let new_filament_temp = if print_z.abs() < EPSILON {
            self.m_config.int_at("nozzle_temperature_initial_layer", new_index)
        } else {
            self.filament_temperature(new_filament_id)
        };

        let nozzle_pos = self.m_writer.get_position();
        let new_filament_area = filament_area(self.m_config.float_at("filament_diameter", new));
        let e_feedrate = |config: &DynamicPrintConfig, index: usize, area: f32| -> i32 {
            match (60.0 * config.float_at("filament_max_volumetric_speed", index) / area as f64) as i32 {
                0 => 100,
                feedrate => feedrate,
            }
        };

        // BBS: add handling for filament change in start gcode
        let mut old = OldFilament::none();
        let start_filament = (self.m_start_gcode_filament != -1).then_some(self.m_start_gcode_filament as u32);
        if let Some(filament_id) = writer_filament.or(start_filament) {
            let flush_matrix: Vec<f32> = crate::preset_bundle::get_flush_volumes_matrix(
                self.m_config.floats("flush_volumes_matrix"),
                new_extruder_id as usize,
                self.m_config.floats("nozzle_diameter").len(),
            )
            .into_iter()
            .map(|volume| volume as f32)
            .collect();
            let number_of_extruders = self.m_config.strings("filament_colour").len();
            let old_index = self.get_filament_config_index(filament_id as i32);
            old = OldFilament {
                filament_id: filament_id as i32,
                nozzle_id: writer_filament.map_or(-1, |_| group_result.get_nozzle_id(filament_id as i32, self.m_layer_index)),
                extruder_id: self.m_writer.get_curr_extruder_id(),
                retract_length: self.m_config.float_at("retraction_length", old_index) as f32,
                retract_length_toolchange: self.m_config.float_at("retract_length_toolchange", filament_id as usize) as f32,
                retract_length_nc: self.m_config.float_at("filament_retract_length_nc", old_index) as f32,
                temp: self.filament_temperature(filament_id),
                wipe_volume: 0.,
                e_feedrate: e_feedrate(&self.m_config, old_index, filament_area(self.m_config.float_at("filament_diameter", filament_id as usize))),
            };

            // During the filament change, the extruder will extrude an extra length of grab_length for the
            // corresponding detection, so the purge can reduce this length.
            let grab_purge_volume = (self.m_config.float_at("grab_length", new_extruder_id as usize) * new_filament_area as f64) as f32;
            let flush = |from: i32| -> f32 {
                let volume = flush_matrix[from as usize * number_of_extruders + new];
                (volume as f64 * self.m_config.float_at("flush_multiplier", new_extruder_id as usize)) as f32
            };
            let wipe_volume = if old.extruder_id != new_extruder_id
                || !group_result.are_filaments_same_nozzle(old.filament_id, new_filament_id as i32, self.m_layer_index)
            {
                let nozzle_status = self.m_processor.get_nozzle_status();
                if nozzle_status.is_nozzle_empty(new_nozzle_id) {
                    0.
                } else {
                    flush(nozzle_status.get_filament_in_nozzle(new_nozzle_id))
                }
            } else {
                flush(old.filament_id)
            };
            old.wipe_volume = cpp_max(0.0_f32, wipe_volume - grab_purge_volume);
            // BBS: must clean m_start_gcode_filament
            self.m_start_gcode_filament = -1;
        }
        let wipe_length = old.wipe_volume / new_filament_area;
        let new_filament_e_feedrate = e_feedrate(&self.m_config, new_index, new_filament_area);

        let print_config = self.print().config();
        let extruder_variants = print_config.strings("printer_extruder_variant");
        let variant = |extruder: i32| usize::try_from(extruder).ok().and_then(|i| extruder_variants.get(i)).cloned().unwrap_or_default();

        // set volumetric speed of outer wall ,ignore per obejct,just use default setting
        let outer_wall_volumetric_speed = self.outer_wall_volumetric_speed(new_filament_id as i32, new_extruder_id, new_index)?;
        let mut dyn_config = DynamicConfig::new();
        dyn_config.set_integer("current_extruder_id", old.extruder_id);
        dyn_config.set_integer("next_extruder_id", new_extruder_id);
        dyn_config.set_integer("current_nozzle_id", old.nozzle_id);
        dyn_config.set_integer("next_nozzle_id", new_nozzle_id);
        dyn_config.set_integer("current_filament_id", old.filament_id);
        dyn_config.set_integer("next_filament_id", new_filament_id as i32);
        Self::set_nozzle_tables(&mut dyn_config, &group_result);
        dyn_config.set_float("outer_wall_volumetric_speed", outer_wall_volumetric_speed as f64);
        dyn_config.set_integer("previous_extruder", old.filament_id);
        dyn_config.set_integer("next_extruder", new_filament_id as i32);
        dyn_config.set_integer("next_hotend", super::nozzle_id_for_gcode(&group_result, new_nozzle_id));
        dyn_config.set_integer("layer_num", self.m_layer_index);
        dyn_config.set_float("layer_z", print_z);
        dyn_config.set_float("max_layer_z", self.m_max_layer_z as f64);
        dyn_config.set_bool("relative_e_axis", self.m_config.boolean("use_relative_e_distances"));
        dyn_config.set_integer("toolchange_count", self.m_toolchange_count as i32);
        // BBS: fan speed is useless placeholer now, but we don't remove it to avoid
        // slicing error in old change_filament_gcode in old 3MF
        dyn_config.set_integer("fan_speed", 0);
        dyn_config.set_float("old_retract_length", old.retract_length as f64);
        dyn_config.set_float("new_retract_length", new_retract_length as f64);
        dyn_config.set_float("filament_retract_length_nc", old.retract_length_nc as f64);
        dyn_config.set_float("old_retract_length_toolchange", old.retract_length_toolchange as f64);
        dyn_config.set_float("new_retract_length_toolchange", new_retract_length_toolchange as f64);
        dyn_config.set_float("new_extruder_retracted_length", new_extruder_retracted_length as f64);
        dyn_config.set_integer("old_filament_temp", old.temp);
        dyn_config.set_integer("new_filament_temp", new_filament_temp);
        dyn_config.set_float("x_after_toolchange", nozzle_pos.x);
        dyn_config.set_float("y_after_toolchange", nozzle_pos.y);
        dyn_config.set_float("z_after_toolchange", nozzle_pos.z);
        dyn_config.set_float("first_flush_volume", (wipe_length / 2.) as f64);
        dyn_config.set_float("second_flush_volume", (wipe_length / 2.) as f64);
        dyn_config.set_integer("old_filament_e_feedrate", old.e_feedrate);
        dyn_config.set_integer("new_filament_e_feedrate", new_filament_e_feedrate);
        dyn_config.set_string("old_extruder_variant", variant(old.extruder_id));
        dyn_config.set_string("new_extruder_variant", variant(new_extruder_id));
        for (i, point) in self.m_travel_points.iter().enumerate() {
            dyn_config.set_float(&format!("travel_point_{}_x", i + 1), point.x as f32 as f64);
            dyn_config.set_float(&format!("travel_point_{}_y", i + 1), point.y as f32 as f64);
        }
        dyn_config.set_bool("wipe_avoid_perimeter", false);
        dyn_config.set_float("wipe_avoid_pos_x", 110.);
        dyn_config.set_float("wipe_tower_center_pos_x", 0.);
        dyn_config.set_float("wipe_tower_center_pos_y", 0.);
        dyn_config.set_bool("wipe_tower_center_pos_valid", false);
        dyn_config.set_bool("is_prime_tower_interface", false);
        dyn_config.set_float("filament_tower_interface_purge_volume", 0.);
        dyn_config.set_float("filament_tower_interface_print_temp", -1.);
        {
            let num_filaments = self.m_config.strings("filament_type").len();
            let use_fast_flush = print_config.int("prime_volume_mode") == PrimeVolumeMode::PvmFast as i32;
            let mut flush_v_speed = Vec::with_capacity(num_filaments);
            let mut flush_temps = Vec::with_capacity(num_filaments);
            for idx in 0..num_filaments {
                let fi = self.get_filament_config_index(idx as i32);
                flush_v_speed.push(match print_config.float_at("filament_flush_volumetric_speed", fi) {
                    0. => print_config.float_at("filament_max_volumetric_speed", fi),
                    speed => speed,
                });
                flush_temps.push(match print_config.int_at(if use_fast_flush { "filament_flush_temp_fast" } else { "filament_flush_temp" }, fi) {
                    0 => print_config.int_at("nozzle_temperature_range_high", idx),
                    temp => temp,
                });
            }
            dyn_config.set_floats("filament_cooling_before_tower", vec![0.; num_filaments]);
            dyn_config.set_floats("flush_volumetric_speeds", flush_v_speed);
            dyn_config.set_ints("flush_temperatures", flush_temps);
        }
        dyn_config.set_float("flush_length", wipe_length as f64);
        set_flush_lengths(&mut dyn_config, old.wipe_volume, wipe_length);

        // Process the custom change_filament_gcode.
        // Move the lift gcode here which is in the change_filament_gcode originally
        let mut change_filament_gcode = self.retract(false, false, LiftType::SpiralLift, true, false);
        change_filament_gcode += self.m_config.string("change_filament_gcode");

        let mut toolchange_gcode_parsed = String::new();
        if !change_filament_gcode.is_empty() {
            toolchange_gcode_parsed =
                self.placeholder_parser_process("change_filament_gcode", &change_filament_gcode, new_filament_id, Some(&dyn_config));
            check_add_eol(&mut toolchange_gcode_parsed);
            gcode += &toolchange_gcode_parsed;

            // BBS: gcode writer doesn't know where the extruder is and whether fan speed is changed after inserting
            // tool change gcode. Set this flag so that normal lift will be used the first time after tool change.
            gcode += ";_FORCE_RESUME_FAN_SPEED\n";
            self.m_writer.set_current_position_clear(false);
            // BBS: check whether custom gcode changes the z position. Update if changed
            if let Some(z) = get_last_z_from_gcode(&toolchange_gcode_parsed) {
                let mut pos = self.m_writer.get_position();
                pos.z = z;
                self.m_writer.set_position(pos);
            }
        }

        // BBS. Reset old extruder E-value.
        // Keep retract length because Custom GCode will guarantee retract length be the same as toolchange
        let single_extruder_multi_material = self.m_config.boolean("single_extruder_multi_material");
        if single_extruder_multi_material {
            self.m_writer.reset_e(false);
        }

        // BBS: don't add T[next extruder] if there is no T cmd on filament change
        // We inform the writer about what is happening, but we may not use the resulting gcode.
        let toolchange_command = self.m_writer.toolchange(new_filament_id, new_nozzle_id as u32);
        if !custom_gcode_changes_tool(&toolchange_gcode_parsed, &self.m_writer.toolchange_prefix(), new_filament_id) {
            gcode += &toolchange_command;
        }

        // Set the temperature if the wipe tower didn't (not needed for non-single extruder MM)
        if single_extruder_multi_material && !self.m_config.boolean("enable_prime_tower") {
            let temp = self.filament_temperature(new_filament_id);
            gcode += &self.m_writer.set_temperature(temp as u32, false, -1, TemperatureCommandType::Default);
        }

        self.set_current_filament_placeholders(new_filament_id, new_extruder_id, new_nozzle_id);
        self.m_placeholder_parser.set("current_hotend", new_nozzle_id);

        // Append the filament start G-code.
        if !filament_start_gcode.is_empty() {
            // in machine start gcode, m_layer_index is -1 set to 0
            let mut config = DynamicConfig::new();
            config.set_integer("layer_num", self.m_layer_index.max(0));
            Self::set_nozzle_tables(&mut config, &group_result);
            gcode += &self.placeholder_parser_process("filament_start_gcode", &filament_start_gcode, new_filament_id, Some(&config));
            check_add_eol(&mut gcode);
        }

        if add_change_filament_624 {
            gcode += "M625\n";
        }

        // Set the new extruder to the operating temperature.
        if self.m_ooze_prevention.enable {
            let ooze_prevention = std::mem::take(&mut self.m_ooze_prevention);
            gcode += &ooze_prevention.post_toolchange(self);
            self.m_ooze_prevention = ooze_prevention;
        }
        gcode += &self.pressure_advance_of(new_filament_id);

        Ok(gcode)
    }
}

/// What `set_extruder` keeps of the filament that goes out (GCode.cpp:8721-8783).
struct OldFilament {
    filament_id: i32,
    nozzle_id: i32,
    extruder_id: i32,
    retract_length: f32,
    retract_length_toolchange: f32,
    retract_length_nc: f32,
    temp: i32,
    wipe_volume: f32,
    e_feedrate: i32,
}

impl OldFilament {
    /// No filament was loaded before (GCode.cpp:8776-8783).
    fn none() -> Self {
        OldFilament {
            filament_id: -1,
            nozzle_id: -1,
            extruder_id: -1,
            retract_length: 0.,
            retract_length_toolchange: 0.,
            retract_length_nc: 0.,
            temp: 0,
            wipe_volume: 0.,
            e_feedrate: 200,
        }
    }
}
