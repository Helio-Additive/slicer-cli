//! GCode.cpp:10473-11725: travel moves, retractions and tool changes.

use super::nozzle_placeholders::{
    get_nozzle_diameters_by_nozzle_id, get_nozzle_volume_types_by_nozzle_id, hotend_id_for_gcode_placeholder, nozzle_id_for_gcode_placeholder,
};
use super::{unscale_point, ETags, GCode};
use libslic3r_snapmaker::config_access::ConfigAccess;
use crate::extruder::{cpp_max, cpp_min};
use crate::g_code_writer::{gcode_flavor, GCodeFormatter, GCodeWriter, LiftType};
use crate::gcode::g_code_processor::PositionState;
use crate::gcode::pellet_g_code::{filament_change, has_zones, rotation_volumes};
use crate::gcode::tool_ordering::get_flush_volumes_matrix;
use crate::imex_helpers::{imex_pem_tool_for, imex_suppresses_bare_toolchange};
use crate::print::{scaled_epsilon, Print, PrintInstance};
use crate::print_config::bed_exclude::point_scaled;
use crate::print_config::enums::{GCodeFlavor, InfillPattern, RetractLiftEnforceType};
use libslic3r::print_config::enums::PrimeVolumeMode;
use libslic3r::clipper::libcxx_sort;
use libslic3r::clipper_utils;
use libslic3r::config::{
    ConfigBase, ConfigEnum, ConfigOptionBool, ConfigOptionBools, ConfigOptionFloat, ConfigOptionFloats, ConfigOptionInt, ConfigOptionInts, ConfigOptionString,
    ConfigOptionStrings, DynamicConfig,
};
use libslic3r::flow::Flow;
use libslic3r::extrusion_entity::{is_perimeter, ExtrusionRole};
use libslic3r::g_code_reader::GCodeReader;
use libslic3r::calib::CalibMode;
use libslic3r::g_code_writer::ostream_double;
use libslic3r::geometry::{BoundingBox, ExPolygon, Point, Polygon, Polyline, Vec2d, Vec3d};
use libslic3r::layer::Layer;
use libslic3r::libslic3r::scaling_factor;
use libslic3r::libslic3r::EPSILON;

/// GCode.cpp:92-94
const G_PURGE_VOLUME_ONE_TIME: f32 = 135.0;
const G_MAX_FLUSH_COUNT: i32 = 4;

/// PrintConfig.hpp:333-339 `enum ZHopType`
const ZHT_AUTO: i32 = 0;
const ZHT_NORMAL: i32 = 1;
const ZHT_SLOPE: i32 = 2;
const ZHT_SPIRAL: i32 = 3;

/// GCode.cpp:1412-1413, 1452 and 1457-1470, and the same of `set_extruder`: the purge of a filament change, in one piece and
/// in the pieces that the custom G-code flushes.
pub(super) fn set_flush_length_keys(config: &mut DynamicConfig, volume: f32, length: f32) {
    let mut float = |key: &str, value: f32| config.set_key_value(key, Box::new(ConfigOptionFloat::with_value(value as f64)));
    float("first_flush_volume", length / 2.0);
    float("second_flush_volume", length / 2.0);
    float("flush_length", length);
    let flush_count = cpp_min(G_MAX_FLUSH_COUNT, (volume / G_PURGE_VOLUME_ONE_TIME).round() as i32);
    let flush_unit = length / flush_count as f32;
    for flush_idx in 0..G_MAX_FLUSH_COUNT {
        float(&format!("flush_length_{}", flush_idx + 1), if flush_idx < flush_count { flush_unit } else { 0.0 });
    }
}

/// GCode.cpp:158-199. Follow XY commands in a generated G-code block. This deliberately handles
/// only standard motion/modal commands: an opaque macro that moves the head is
/// already outside the position guarantees made by GCodeWriter.
fn emitted_xy_after_gcode(gcode: &str, initial_xy: Vec2d) -> Option<Vec2d> {
    let mut position = initial_xy;
    let mut absolute = true;
    let mut coordinate_frame_known = true;

    GCodeReader::new().parse_buffer(gcode, |_, line| {
        if line.cmd_is("G90") || line.cmd_is("G91") {
            absolute = line.cmd_is("G90");
        } else if ["G0", "G1", "G2", "G3"].into_iter().any(|cmd| line.cmd_is(cmd)) {
            let moved = |from: f64, by: f32| if absolute { by as f64 } else { from + by as f64 };
            if line.has_x() {
                position.x = moved(position.x, line.x());
            }
            if line.has_y() {
                position.y = moved(position.y, line.y());
            }
        } else if line.cmd_is("G92") || (line.cmd_is("G28") && (line.has_x() || line.has_y() || line.has_z())) {
            // G92 changes the coordinate system without moving the machine, and
            // G28 moves to a firmware-defined position. Do not invent a position
            // if either command affects XY.
            coordinate_frame_known = coordinate_frame_known && !line.has_x() && !line.has_y();
        } else if line.cmd_is("G28") {
            coordinate_frame_known = false;
        }
    });

    coordinate_frame_known.then_some(position)
}

/// GCode.cpp:217-222. Only add a newline in case the current G-code does not end with a newline.
pub(super) fn check_add_eol(gcode: &mut String) {
    if !gcode.is_empty() && !gcode.ends_with('\n') {
        gcode.push('\n');
    }
}

/// GCode.cpp:224-250. Return true if tch_prefix is found in custom_gcode
pub(super) fn custom_gcode_changes_tool(custom_gcode: &str, tch_prefix: &str, next_extruder: u32) -> bool {
    let bytes = custom_gcode.as_bytes();
    let mut ok = false;
    let mut from_pos = 0;
    while let Some(pos) = custom_gcode[from_pos..].find(tch_prefix).map(|found| found + from_pos) {
        if pos + 1 == bytes.len() {
            break;
        }
        from_pos = pos + 1;
        // only whitespace is allowed before the command
        let line_start = custom_gcode[..pos].rfind('\n').map_or(0, |eol| eol + 1);
        if !bytes[line_start..pos].iter().all(|c| c.is_ascii_whitespace()) {
            continue;
        }
        // we should also check that the extruder changes to what was expected
        let digits: String = custom_gcode[from_pos..].trim_start().chars().take_while(|c| c.is_ascii_digit()).collect();
        if let Ok(num) = digits.parse::<u32>() {
            ok = num == next_extruder;
        }
    }
    ok
}

/// GCode.cpp:5063-5076. Orca: Klipper can't parse object names with spaces and other spetical characters
pub(super) fn sanitize_instance_name(name: &str) -> String {
    const SPECIAL: &str = " !@#$%^&*()=+[]{};:\",'";
    // Replace sequences of non-word characters with an underscore
    let mut result = String::with_capacity(name.len());
    let mut in_sequence = false;
    for c in name.chars() {
        let special = SPECIAL.contains(c);
        if !special {
            result.push(c);
        } else if !in_sequence {
            result.push('_');
        }
        in_sequence = special;
    }
    // Remove leading and trailing underscores
    if result.starts_with('_') {
        result.remove(0);
    }
    if result.ends_with('_') {
        result.pop();
    }
    result
}

/// GCode.cpp:5078-5085. `PrintObject::get_id()` is the place of the object in `Print::objects()` (set_object_info).
pub(super) fn get_instance_name(instance: &PrintInstance<'_>) -> String {
    let obj_name = sanitize_instance_name(&instance.model_object.name);
    sanitize_instance_name(&format!("{obj_name}_id_{}_copy_{}", instance.object_idx, instance.id))
}

/// GCode.cpp:9287-9300
fn polygon_to_string(polygon: &Polygon, print: &Print<'_>) -> String {
    let point_to_string = |p: &Point| {
        let v = print.translate_point_to_print_space(p);
        format!("[{},{}]", ostream_double(v.x), ostream_double(v.y))
    };
    let mut gcode = String::from("[");
    for p in &polygon.points {
        gcode += &point_to_string(p);
        gcode.push(',');
    }
    gcode += &point_to_string(&polygon.points[0]);
    gcode.push(']');
    gcode
}

impl<'a> GCode<'a> {
    /// GCode.cpp:8649-8675. Orca: get string name of extrusion role. used for change_extruder_role_gcode
    pub(super) fn extrusion_role_to_string_for_parser(role: ExtrusionRole) -> &'static str {
        match role {
            ExtrusionRole::Perimeter => "Perimeter",
            ExtrusionRole::ExternalPerimeter => "ExternalPerimeter",
            ExtrusionRole::OverhangPerimeter => "OverhangPerimeter",
            ExtrusionRole::InternalInfill => "InternalInfill",
            ExtrusionRole::SolidInfill => "SolidInfill",
            ExtrusionRole::TopSolidInfill => "TopSolidInfill",
            ExtrusionRole::BottomSurface => "BottomSurface",
            ExtrusionRole::BridgeInfill => "BridgeInfill",
            ExtrusionRole::GapFill => "GapFill",
            ExtrusionRole::Ironing => "Ironing",
            ExtrusionRole::Skirt => "Skirt",
            ExtrusionRole::Brim => "Brim",
            ExtrusionRole::SupportMaterial => "SupportMaterial",
            ExtrusionRole::SupportMaterialInterface => "SupportMaterialInterface",
            ExtrusionRole::SupportTransition => "SupportTransition",
            ExtrusionRole::WipeTower => "WipeTower",
            _ => "Mixed",
        }
    }

    /// GCode.cpp:10473-10730.
    /// This method accepts &point in print coordinates. `z` is `None` for the default `DBL_MAX`.
    pub fn travel_to(&mut self, point: Point, role: ExtrusionRole, comment: &str, z: Option<f64>) -> String {
        let start_gcode_position = self
            .m_pending_start_gcode_position
            .filter(|_| !self.m_exclusion_volume_travel_avoidance.is_empty() && !self.m_last_pos_defined && !self.m_writer.is_current_position_clear());

        // Define the travel move as a line between current position and the taget point.
        // This is expressed in print coordinates, so it will need to be translated by
        // this->origin in order to get G-code coordinates.
        let travel_start = match start_gcode_position {
            Some(start) => self.gcode_to_point(Vec2d::new(start.position.x, start.position.y)),
            None => self.last_pos(),
        };
        let mut travel = Polyline::from_points(vec![travel_start, point]);

        // check whether a straight travel move would need retraction
        let mut lift_type = LiftType::SpiralLift;
        let mut needs_retraction = self.needs_retraction(&travel, role, &mut lift_type);
        // check whether wipe could be disabled without causing visible stringing
        let mut could_be_wipe_disabled = false;
        // Save state of use_external_mp_once for the case that will be needed to call twice m_avoid_crossing_perimeters.travel_to.
        let used_external_mp_once = self.m_avoid_crossing_perimeters.used_external_mp_once();
        let mut gcode = String::new();

        // Orca: we don't need to optimize the Klipper as only set once
        let mut jerk_to_set = 0.0;
        let mut acceleration_to_set = 0_u32;
        if self.on_first_layer() {
            // `unsigned int initial_layer_travel_acceleration`
            let initial_layer_travel_acceleration = self.nozzle_abs_value("initial_layer_travel_acceleration") as u32;
            let initial_layer_travel_jerk = self.nozzle_abs_value("initial_layer_travel_jerk");
            if self.nozzle_float("default_acceleration") > 0.0 && initial_layer_travel_acceleration > 0 {
                acceleration_to_set = initial_layer_travel_acceleration;
            }
            if self.nozzle_float("default_jerk") > 0.0 && initial_layer_travel_jerk > 0.0 {
                jerk_to_set = initial_layer_travel_jerk;
            }
        } else {
            // ORCA: Handle short-travel acceleration and jerk for outer perimeters (if applicable)
            let is_short_travel = travel.length() < self.filament_float("retraction_minimum_travel") / scaling_factor();
            if self.nozzle_float("default_acceleration") > 0.0 {
                let acceleration = if role == ExtrusionRole::OverhangPerimeter && is_short_travel {
                    self.nozzle_abs_value("bridge_acceleration")
                } else if role == ExtrusionRole::ExternalPerimeter && is_short_travel {
                    self.nozzle_float("outer_wall_acceleration")
                } else {
                    self.nozzle_float("travel_acceleration")
                };
                if acceleration > 0.0 {
                    acceleration_to_set = (acceleration + 0.5).floor() as u32;
                }
            }
            if self.nozzle_float("default_jerk") > 0.0 {
                let jerk = if matches!(role, ExtrusionRole::ExternalPerimeter | ExtrusionRole::OverhangPerimeter) && is_short_travel {
                    self.nozzle_float("outer_wall_jerk")
                } else {
                    self.nozzle_float("travel_jerk")
                };
                if jerk > 0.0 {
                    jerk_to_set = jerk;
                }
            }
        }
        if self.m_writer.get_gcode_flavor() == GCodeFlavor::GcfKlipper {
            gcode += &self.m_writer.set_accel_and_jerk(acceleration_to_set, jerk_to_set);
        } else {
            gcode += &self.m_writer.set_travel_acceleration(acceleration_to_set);
            gcode += &self.m_writer.set_jerk_xy(jerk_to_set);
        }

        // if a retraction would be needed, try to use reduce_crossing_wall to plan a
        // multi-hop travel path inside the configuration space
        let reduce_crossing_wall = self.m_config.boolean("reduce_crossing_wall");
        // BBS: don't generate detour travel paths when current position is unclea
        if reduce_crossing_wall && !self.m_avoid_crossing_perimeters.disabled_once() && self.m_layer.is_some() && self.m_writer.is_current_position_clear() {
            travel = self.avoid_crossing_perimeters_travel_to(point, &mut could_be_wipe_disabled);
            // check again whether the new travel path still needs a retraction
            needs_retraction = self.needs_retraction(&travel, role, &mut lift_type);
        }

        let start_gcode_z = start_gcode_position.filter(PositionState::has_known_z).map(|start| start.position.z);
        let mut exclusion_volume_travel_rerouted = self.route_around_exclusion_volumes(&mut travel, z, start_gcode_z, false);
        if exclusion_volume_travel_rerouted {
            needs_retraction = self.needs_retraction(&travel, role, &mut lift_type);
        }

        // Re-allow reduce_crossing_wall for the next travel moves
        self.m_avoid_crossing_perimeters.reset_once_modifiers();

        // generate G-code for the travel move
        if needs_retraction {
            // ORCA: Fix scenario where wipe is disabled when avoid crossing perimeters was enabled even though a
            // retraction move was performed. This replicates the existing behaviour of always wiping when retracting
            let last_post_before_retract = self.last_pos();
            gcode += &self.retract(false, false, lift_type, false, role);
            // When "Wipe while retracting" is enabled, then extruder moves to another position, and travel from this
            // position can cross perimeters. Because of it, it is necessary to call avoid crossing perimeters again
            // with new starting point after calling retraction()
            if last_post_before_retract != self.last_pos() {
                travel = Polyline::from_points(vec![self.last_pos(), point]);
                if reduce_crossing_wall && self.m_layer.is_some() {
                    // If in the previous call of m_avoid_crossing_perimeters.travel_to was use_external_mp_once set to true
                    // restore this value for next call.
                    if used_external_mp_once {
                        self.m_avoid_crossing_perimeters.use_external_mp_once();
                    }
                    travel = self.avoid_crossing_perimeters_travel_to(point, &mut could_be_wipe_disabled);
                    // If state of use_external_mp_once was changed reset it to right value.
                    if used_external_mp_once {
                        self.m_avoid_crossing_perimeters.reset_once_modifiers();
                    }
                }
            }

            exclusion_volume_travel_rerouted = self.route_around_exclusion_volumes(&mut travel, z, None, true)
                || (last_post_before_retract == self.last_pos() && exclusion_volume_travel_rerouted);
        } else {
            // Reset the wipe path when traveling, so one would not wipe along an old path.
            self.m_wipe.reset_path();
        }

        // if needed, write the gcode_label_objects_end then gcode_label_objects_start
        self.m_writer.add_object_change_labels(&mut gcode);

        // use G1 because we rely on paths being straight (G0 may make round paths)
        if travel.size() >= 2 {
            // Orca: use `travel_to_xyz` to ensure we start at the correct z, in case we moved z in custom/filament change gcode
            let target_z = z.unwrap_or(self.m_nominal_z);
            // A lifted nozzle keeps its height over the whole detour and descends only at the last
            // point, so it never sinks over the print.
            let stay_lifted = self.m_writer.get_zhop() > EPSILON && self.m_writer.get_position().z > target_z + EPSILON;
            // A lift left pending by the retraction happens on the first leg, so that detour is lifted too.
            let first2d = self.point_to_gcode(travel.points[1]);
            let first = Vec3d::new(first2d.x, first2d.y, target_z);
            let lift_pending = self.m_writer.planned_travel_z(first, self.m_need_change_layer_lift_z).1 > target_z + EPSILON;
            if let Some(z) = z.filter(|_| exclusion_volume_travel_rerouted && !stay_lifted && !lift_pending) {
                gcode += &self.travel_with_sloped_z(&travel, z, comment);
                self.set_last_pos(travel.last_point());
                return gcode;
            }
            // Extra movements emitted by avoid_crossing_perimeters move to the layer height at the first point,
            // unless the nozzle stays lifted. The target Z is applied at the last point.
            let layer_z_first = travel.size() > 2 && !stay_lifted;
            for i in 1..travel.size() {
                let dest2d = self.point_to_gcode(travel.points[i]);
                if i == 1 && layer_z_first {
                    gcode += &self.m_writer.travel_to_xyz(Vec3d::new(dest2d.x, dest2d.y, self.m_nominal_z), comment, self.m_need_change_layer_lift_z);
                    self.m_need_change_layer_lift_z = false;
                } else if i == travel.size() - 1 && (z.is_some() || !layer_z_first) {
                    gcode += &self.m_writer.travel_to_xyz(Vec3d::new(dest2d.x, dest2d.y, target_z), comment, self.m_need_change_layer_lift_z);
                    self.m_need_change_layer_lift_z = false;
                } else {
                    gcode += &self.m_writer.travel_to_xy(dest2d, comment);
                }
            }
            self.set_last_pos(travel.last_point());
        }

        gcode
    }

    /// GCode.cpp:10688-10709: the original sloped-Z move over the longer detour.
    /// The router activates every volume touched by the complete Z
    /// range, so this interpolation remains conservative.
    fn travel_with_sloped_z(&mut self, travel: &Polyline, z: f64, comment: &str) -> String {
        let mut gcode = String::new();
        let start_z = self.m_writer.get_position().z;
        let total_length = travel.length().max(1.0);
        let mut traveled = 0.0;
        for i in 1..travel.size() {
            traveled += travel.points[i].distance(&travel.points[i - 1]);
            let dest2d = self.point_to_gcode(travel.points[i]);
            // one expression of the C++, fused
            let dest_z = (z - start_z).mul_add((traveled / total_length).min(1.0), start_z);
            let force_z = i == 1 && self.m_need_change_layer_lift_z;
            gcode += &self.m_writer.travel_to_xyz(Vec3d::new(dest2d.x, dest2d.y, dest_z), comment, force_z);
            if i == 1 {
                self.m_need_change_layer_lift_z = false;
            }
        }
        gcode
    }

    /// GCode.cpp:10495-10556, the functions `active_extruder_id`, `to_gcode_polyline`, `to_local_polyline` and
    /// `route_around_exclusion_volumes` of `travel_to`: whether the path was changed to go around the volumes of the printer that
    /// a nozzle must not enter. `z` is that of `travel_to`.
    fn route_around_exclusion_volumes(&mut self, path: &mut Polyline, z: Option<f64>, start_z_override: Option<f64>, include_planned_lift: bool) -> bool {
        if self.m_exclusion_volume_travel_avoidance.is_empty() || path.size() < 2 {
            return false;
        }

        let target_z = z.unwrap_or(self.m_nominal_z);
        // A lifted nozzle travels at its lifted height, so the route is checked from there.
        let (mut route_start_z, mut route_end_z) = (start_z_override.unwrap_or(self.m_writer.get_position().z), target_z);
        if include_planned_lift {
            let destination_xy = self.point_to_gcode(path.last_point());
            let destination = Vec3d::new(destination_xy.x, destination_xy.y, target_z);
            (route_start_z, route_end_z) = self.m_writer.planned_travel_z(destination, self.m_need_change_layer_lift_z);
        }

        let nozzles = self.m_config.floats("nozzle_diameter").len();
        let active_extruder_id = self.m_writer.filament().map(|filament| filament.extruder_id()).filter(|&id| id < nozzles).map_or(-1, |id| id as i32);
        // `Polyline::append(const Point &)` leaves out a point that is the last one already
        let through = |points: &[Point], to_point: &dyn Fn(Point) -> Point| {
            let mut result: Vec<Point> = points.iter().map(|&point| to_point(point)).collect();
            result.dedup();
            Polyline::from_points(result)
        };
        let gcode_path = through(&path.points, &|local_point| {
            let point = self.point_to_gcode(local_point);
            point_scaled(point.x, point.y)
        });
        let result = self.m_exclusion_volume_travel_avoidance.route(&gcode_path, route_start_z, route_end_z, active_extruder_id);
        if !result.rerouted() {
            return false;
        }

        *path = through(&result.path.points, &|gcode_point| self.gcode_to_point(unscale_point(gcode_point)));
        true
    }

    /// GCode.cpp:8435-8444. The position the head has in the file, before a tool change.
    pub(super) fn capture_toolchange_position(&self) -> Option<Vec2d> {
        if self.m_exclusion_volume_travel_avoidance.is_empty() || !self.m_last_pos_defined || self.m_writer.filament().is_none() {
            return None;
        }
        let plate_offset = self.m_writer.get_xy_offset();
        let position = self.point_to_gcode(self.m_last_pos);
        Some(Vec2d::new(position.x - plate_offset.0 as f64, position.y - plate_offset.1 as f64))
    }

    /// GCode.cpp:8446-8468. `before` is what `capture_toolchange_position` gave.
    pub(super) fn synchronize_toolchange_position(&mut self, before: Option<Vec2d>, emitted_gcode: &str) {
        let Some(before) = before else { return };
        if self.m_writer.filament().is_none() {
            return;
        }
        let Some(emitted_xy) = emitted_xy_after_gcode(emitted_gcode, before) else { return };

        // GCodeWriter stores coordinates before applying the per-plate output
        // offset. Convert the parsed file coordinates back into that space, then
        // into model space using the newly active nozzle offset.
        let plate_offset = self.m_writer.get_xy_offset();
        let writer_xy = Vec2d::new(emitted_xy.x + plate_offset.0 as f64, emitted_xy.y + plate_offset.1 as f64);
        let z = self.m_writer.get_position().z;
        self.m_writer.set_position(Vec3d::new(writer_xy.x, writer_xy.y, z));
        // Updating the known XY origin must not cancel Orca's deliberate
        // post-toolchange Z restore. set_last_pos() normally marks the entire
        // position as defined, so preserve the caller's state across the XY sync.
        let last_pos_defined = self.m_last_pos_defined;
        let last_pos = self.gcode_to_point(writer_xy);
        self.set_last_pos(last_pos);
        self.m_last_pos_defined = last_pos_defined;
    }

    /// GCode.cpp:10733-10746
    fn to_lift_type(z_hop_type: i32) -> LiftType {
        match z_hop_type {
            ZHT_SLOPE => LiftType::SlopeLift,
            ZHT_SPIRAL => LiftType::SpiralLift,
            // if no corresponding lift type, use normal lift
            _ => LiftType::NormalLift,
        }
    }

    /// `ZHopType(FILAMENT_CONFIG(z_hop_types))`
    fn z_hop_type(&self) -> i32 {
        self.filament_int("z_hop_types")
    }

    /// GCode.cpp:8501-8503, the lift of a layer change, and of the way to the prime tower (1741-1749).
    pub(super) fn layer_change_lift_type(&self) -> LiftType {
        match self.z_hop_type() {
            // BBS: force to use SpiralLift when change layer if lift type is auto
            ZHT_AUTO => LiftType::SpiralLift,
            z_hop_type => Self::to_lift_type(z_hop_type),
        }
    }

    /// GCode.cpp:10755-10814, the function `is_through_overhang` of `needs_retraction`.
    /// BBS: input travel polyline must be in current plate coordinate system
    fn is_through_overhang(&self, travel: &Polyline) -> bool {
        let travel_bbox = BoundingBox::from_points(&travel.points);

        // do not scale for z
        let protect_z = 0.4_f32;
        let z_end = self.m_layer.map_or(0.0_f32, |layer| layer.print_z as f32);
        let z_start = cpp_max(0.0_f32, z_end - protect_z);
        let (idx_of_object_sorted, layers_of_objects, bounding_box_for_objects) = self.print.layers_sorted_for_object(z_start, z_end);
        let overlap = |a: &BoundingBox, b: &BoundingBox| a.overlap(b);

        for idx in idx_of_object_sorted {
            let mut layers: Vec<&Layer> = layers_of_objects[idx].clone();
            let mut sorted = false;
            for instance in self.print.instances_of(idx) {
                let instance_shift = instance.shift;
                let mut instance_bbox = bounding_box_for_objects[idx];
                // BBS: Don't need to check when bounding box of overhang area is empty(undefined)
                if !instance_bbox.is_defined() {
                    continue;
                }
                instance_bbox.offset(EPSILON / scaling_factor());
                instance_bbox.translate(instance_shift);
                if !overlap(&instance_bbox, &travel_bbox) {
                    continue;
                }
                let area = [ExPolygon::from(instance_bbox.polygon())];
                if clipper_utils::intersection_pl_clib(std::slice::from_ref(travel), &area).is_empty() {
                    continue;
                }
                if !sorted {
                    libcxx_sort(&mut layers, |left: &&Layer, right: &&Layer| left.loverhangs_bbox.area() > right.loverhangs_bbox.area());
                    sorted = true;
                }
                for layer in &layers {
                    for overhang in &layer.loverhangs {
                        let mut overhang = overhang.clone();
                        overhang.translate(instance_shift);
                        let bbox1 = BoundingBox::from_points(&overhang.contour.points);
                        if !overlap(&bbox1, &travel_bbox) {
                            continue;
                        }
                        if clipper_utils::intersection_pl_clib(std::slice::from_ref(travel), std::slice::from_ref(&overhang)).is_empty() {
                            continue;
                        }
                        return true;
                    }
                }
            }
        }
        false
    }

    /// GCode.cpp:10748-10870
    fn needs_retraction(&mut self, travel: &Polyline, role: ExtrusionRole, lift_type: &mut LiftType) -> bool {
        if travel.length() < self.filament_float("retraction_minimum_travel") / scaling_factor() {
            // skip retraction if the move is shorter than the configured threshold
            return false;
        }

        let mut max_z_hop = 0.0_f32;
        for &z_hop in self.m_config.floats("z_hop") {
            max_z_hop = cpp_max(max_z_hop, z_hop as f32);
        }
        let travel_slope = self.m_writer.filament().map_or(0.0, |filament| filament.travel_slope());
        let travel_len_thresh = (max_z_hop as f64 / travel_slope.tan() / scaling_factor()) as f32;

        // A detour around the perimeters that ends where it starts has one point (`to_polyline()` of AvoidCrossingPerimeters.cpp
        // drops the repeated one); the C++ reads the second all the same, past the end.
        let second = travel.points.get(1).unwrap_or(&travel.points[0]);
        let mut clipped_travel = Polyline::from_points(vec![travel.points[0], *second]);
        if clipped_travel.length() > travel_len_thresh as f64 {
            let (front, back) = (clipped_travel.first_point(), clipped_travel.last_point());
            let delta = back - front;
            // Point.hpp `Point operator*(const Point& l, const double& r)`: the product is truncated
            let ratio = travel_len_thresh as f64 / clipped_travel.length();
            clipped_travel.points[1] = front + Point::new((delta.x as f64 * ratio) as i64, (delta.y as f64 * ratio) as i64);
        }
        // BBS: translate to current plate coordinate system
        let offset = self.m_writer.get_xy_offset();
        let sf = scaling_factor();
        clipped_travel.translate(Point::new(
            ((self.m_origin.x - offset.0 as f64) / sf) as i64,
            ((self.m_origin.y - offset.1 as f64) / sf) as i64,
        ));

        let lift = |this: &Self| match this.z_hop_type() {
            ZHT_AUTO => {
                if this.is_through_overhang(&clipped_travel) {
                    LiftType::SpiralLift
                } else {
                    LiftType::SlopeLift
                }
            }
            z_hop_type => Self::to_lift_type(z_hop_type),
        };

        // BBS: force to retract when leave from external perimeter for a long travel
        // Better way is judging whether the travel move direction is same with last extrusion move.
        if is_perimeter(self.m_last_processor_extrusion_role) && self.m_last_processor_extrusion_role != ExtrusionRole::Perimeter {
            *lift_type = lift(self);
            return true;
        }

        if role == ExtrusionRole::SupportMaterial || role == ExtrusionRole::SupportTransition {
            // skip retraction if this is a travel move inside a support material island
            // or, to reduce the retractions in lightning infills for tree support, inside a base area of a tree support layer:
            // the live support layer keeps both in `lslices` (`Engine::support_layer_live_islands`)
            if let Some(support_layer) = self.m_layer.filter(|layer| layer.support_fills.is_some()) {
                if support_layer.lslices.iter().any(|support_island| support_island.contains_polyline(travel)) {
                    return false;
                }
            }
        }
        // BBS: need retract when long moving to print perimeter to avoid dropping of material
        if !is_perimeter(role) && self.m_config.boolean("reduce_infill_retraction") && self.m_config.float("sparse_infill_density") > 0.0 {
            if let Some(layer) = self.m_layer {
                if self.m_retract_when_crossing_perimeters.travel_inside_internal_regions(layer, travel) {
                    // Skip retraction if travel is contained in an internal slice *and*
                    // internal infill is enabled (so that stringing is entirely not visible).
                    return false;
                }
            }
        }

        // retract if reduce_infill_retraction is disabled or doesn't apply when role is perimeter
        *lift_type = lift(self);
        true
    }

    /// GCode.cpp:10872-10932
    pub fn retract(&mut self, toolchange: bool, is_last_retraction: bool, lift_type: LiftType, apply_instantly: bool, role: ExtrusionRole) -> String {
        let mut gcode = String::new();
        if self.m_writer.filament().is_none() {
            return gcode;
        }

        // wipe (if it's enabled for this extruder and we have a stored wipe path and no-zero wipe distance)
        if self.filament_bool("wipe") && self.m_wipe.has_path() && self.filament_float("wipe_distance") / scaling_factor() > scaled_epsilon() as f64
        {
            let wipe_retractions = self.calculate_wipe_retraction_lengths(toolchange);
            gcode += &if toolchange {
                self.m_writer.retract_for_toolchange(true, wipe_retractions.retract_length_before_wipe)
            } else {
                self.m_writer.retract(true, wipe_retractions.retract_length_before_wipe)
            };
            gcode += &self.wipe(wipe_retractions.retract_length_during_wipe, is_last_retraction);
        }

        // The parent class will decide whether we need to perform an actual retraction
        // (the extruder might be already retracted fully or partially). We call these
        // methods even if we performed wipe, since this will ensure the entire retraction
        // length is honored in case wipe path was too short.
        let hilbert_curve = InfillPattern::IpHilbertCurve.to_int();
        if (!self.on_first_layer() || self.m_config.int("bottom_surface_pattern") != hilbert_curve)
            && (role != ExtrusionRole::TopSolidInfill || self.m_config.int("top_surface_pattern") != hilbert_curve)
        {
            gcode += &if toolchange { self.m_writer.retract_for_toolchange(false, 0.0) } else { self.m_writer.retract(false, 0.0) };
        }

        gcode += &self.m_writer.reset_e(false);
        // Orca: check if should + can lift (roughly from SuperSlicer)
        let retract_lift_type = self.filament_int("retract_lift_enforce");

        let needs_lift = toolchange
            || self.m_writer.filament().is_some_and(|filament| filament.retraction_length() > 0.0)
            || self.m_config.boolean("use_firmware_retraction");

        let last_fill_extrusion_role_top_infill = matches!(self.m_last_notgapfill_extrusion_role, ExtrusionRole::TopSolidInfill | ExtrusionRole::Ironing);

        // assume we can lift on retraction; conditions left explicit
        let top_only = RetractLiftEnforceType::RletTopOnly.to_int();
        let bottom_only = RetractLiftEnforceType::RletBottomOnly.to_int();
        let top_and_bottom = RetractLiftEnforceType::RletTopAndBottom.to_int();
        let can_lift = if retract_lift_type == RetractLiftEnforceType::RletAllSurfaces.to_int()
            || (self.m_layer_index == 0 && (retract_lift_type == bottom_only || retract_lift_type == top_and_bottom))
        {
            true
        } else if retract_lift_type == top_only || retract_lift_type == top_and_bottom {
            last_fill_extrusion_role_top_infill
        } else {
            false
        };

        if needs_lift && can_lift {
            gcode += &if apply_instantly {
                self.m_writer.eager_lift(lift_type)
            } else {
                self.m_writer.lazy_lift(lift_type, self.m_spiral_vase.is_some())
            };
        }

        gcode
    }

    /// `GCode::retract()` with the defaults of GCode.hpp:253.
    pub fn retract_default(&mut self) -> String {
        self.retract(false, false, LiftType::NormalLift, false, ExtrusionRole::None)
    }

    /// The values `filament_start_gcode` and `filament_end_gcode` are processed with.
    pub(super) fn filament_gcode_config(&self, filament_extruder_id: i32) -> DynamicConfig {
        let mut config = DynamicConfig::default();
        config.set_key_value("layer_num", Box::new(ConfigOptionInt::with_value(self.m_layer_index)));
        config.set_key_value("layer_z", Box::new(ConfigOptionFloat::with_value(self.m_writer.get_position().z - self.m_config.float("z_offset"))));
        config.set_key_value("max_layer_z", Box::new(ConfigOptionFloat::with_value(self.m_max_layer_z as f64)));
        config.set_key_value("filament_extruder_id", Box::new(ConfigOptionInt::with_value(filament_extruder_id)));
        config
    }

    /// GCode.cpp:10934-10953
    pub(super) fn update_layer_related_config(&mut self, layer_id: i32) {
        // Orca: defensive — with no published group result the statically applied config maps stay
        // authoritative.
        let Some(group_result) = self.print.get_layered_nozzle_group_result() else { return };
        let extruder_map = group_result.get_extruder_map(false, layer_id);
        let volume_map = group_result.get_volume_map(layer_id);
        let nozzle_map = group_result.get_nozzle_map(layer_id);

        for (key, map) in [("filament_map", &extruder_map), ("filament_volume_map", &volume_map), ("filament_nozzle_map", &nozzle_map)] {
            self.m_config.set_key_value(key, Box::new(ConfigOptionInts::from_values(map.clone())));
        }
        self.m_writer.set_filament_maps(extruder_map, volume_map, nozzle_map);
    }

    /// `remap_by_filament` of `update_placeholder_parser_with_variant_params`: an option by filament instead of by column.
    fn floats_by_filament(&self, key: &str, columns: &[usize]) -> Vec<f64> {
        columns.iter().map(|&column| self.m_config.float_at(key, column)).collect()
    }

    fn ints_by_filament(&self, key: &str, columns: &[usize]) -> Vec<i32> {
        columns.iter().map(|&column| self.m_config.int_at(key, column)).collect()
    }

    /// The column of every filament at the current layer.
    pub(super) fn columns_of_filaments(&self) -> Vec<usize> {
        (0..self.m_config.strings("filament_type").len()).map(|i| self.get_filament_config_index(i as i32)).collect()
    }

    /// GCode.cpp:10955-11022
    pub(super) fn update_placeholder_parser_with_variant_params(&mut self) {
        let columns = self.columns_of_filaments();
        if columns.is_empty() {
            return;
        }

        // --- filament_options_with_variant: gcode indexes by filament_id ---
        // --- printer_options_with_variant_1: in m_config these are already merged as filament-indexed ---
        for key in [
            "filament_max_volumetric_speed",
            "filament_cooling_before_tower",
            "pressure_advance",
            "fan_min_speed",
            "fan_max_speed",
            "filament_minimal_purge_on_wipe_tower",
            "filament_multitool_ramming_volume",
            "filament_multitool_ramming_flow",
            "retraction_distances_when_cut",
        ] {
            let values = self.floats_by_filament(key, &columns);
            self.m_placeholder_parser_integration.parser.config_writable().set_key_value(key, Box::new(ConfigOptionFloats::from_values(values)));
        }
        for (key, option) in [
            ("filament_pre_cooling_temperature", "filament_pre_cooling_temperature"),
            ("filament_pre_cooling_temperature_nc", "filament_pre_cooling_temperature_nc"),
            ("nozzle_temperature_initial_layer", "nozzle_temperature_initial_layer"),
            ("nozzle_temperature", "nozzle_temperature"),
            // first_layer_temperature is a legacy alias of nozzle_temperature_initial_layer
            ("first_layer_temperature", "nozzle_temperature_initial_layer"),
            ("additional_cooling_fan_speed", "additional_cooling_fan_speed"),
            ("nozzle_temperature_range_low", "nozzle_temperature_range_low"),
            ("nozzle_temperature_range_high", "nozzle_temperature_range_high"),
        ] {
            let values = self.ints_by_filament(option, &columns);
            self.m_placeholder_parser_integration.parser.config_writable().set_key_value(key, Box::new(ConfigOptionInts::from_values(values)));
        }
        for key in ["enable_pressure_advance", "filament_multitool_ramming"] {
            let values: Vec<bool> = columns.iter().map(|&column| self.m_config.bool_at(key, column)).collect();
            self.m_placeholder_parser_integration.parser.config_writable().set_key_value(key, Box::new(ConfigOptionBools::from_bools(&values)));
        }

        // --- filament_map: per-layer dynamic, sync from m_config to placeholder_parser ---
        let filament_map = self.m_config.ints("filament_map").to_vec();
        let (flush_v_speed, flush_temps) = self.flush_speeds_and_temperatures(&columns);
        let config = self.m_placeholder_parser_integration.parser.config_writable();
        config.set_key_value("filament_map", Box::new(ConfigOptionInts::from_values(filament_map)));
        config.set_key_value("flush_volumetric_speeds", Box::new(ConfigOptionFloats::from_values(flush_v_speed)));
        config.set_key_value("flush_temperatures", Box::new(ConfigOptionInts::from_values(flush_temps)));
    }

    /// GCode.cpp:11003-11021 and 11354-11374: flush_volumetric_speeds / flush_temperatures, derived with fallback
    pub(super) fn flush_speeds_and_temperatures(&self, columns: &[usize]) -> (Vec<f64>, Vec<i32>) {
        // Fast purge mode uses filament_flush_temp_fast; Default is inert.
        let use_fast_flush = self.m_config.int("prime_volume_mode") == PrimeVolumeMode::PvmFast as i32;
        let mut flush_v_speed = self.floats_by_filament("filament_flush_volumetric_speed", columns);
        let mut flush_temps = self.ints_by_filament(if use_fast_flush { "filament_flush_temp_fast" } else { "filament_flush_temp" }, columns);
        for (i, &column) in columns.iter().enumerate() {
            if flush_v_speed[i] == 0.0 {
                flush_v_speed[i] = self.m_config.float_at("filament_max_volumetric_speed", column);
            }
            if flush_temps[i] == 0 {
                flush_temps[i] = self.m_config.int_at("nozzle_temperature_range_high", column);
            }
        }
        (flush_v_speed, flush_temps)
    }

    /// GCode.cpp:760-775 `get_outer_wall_volumetric_speed`: set volumetric speed of outer wall ,ignore per obejct & region
    /// ,just use default setting. filament_variant_idx selects the per-variant column of filament_max_volumetric_speed
    /// (equals filament_id unless a per-layer nozzle grouping expanded the filament arrays).
    pub(super) fn get_outer_wall_volumetric_speed(&self, filament_id: usize, filament_variant_idx: usize, extruder_id: usize) -> f32 {
        let config = &self.m_config;
        let region_config = self.print.default_region_config();
        let filament_max_volumetric_speed = config.float_at("filament_max_volumetric_speed", filament_variant_idx) as f32;
        let filament_diameter = config.float_at("filament_diameter", filament_id);
        let mut outer_wall_line_width = region_config.float_or_percent("outer_wall_line_width").get_abs_value(filament_diameter) as f32;
        if outer_wall_line_width == 0.0 {
            let default_line_width = self.print.default_object_config().float_or_percent("line_width").get_abs_value(filament_diameter) as f32;
            outer_wall_line_width = if default_line_width == 0.0 { filament_diameter as f32 } else { default_line_width };
        }
        let outer_wall_flow = Flow::new(outer_wall_line_width as f64, config.float("layer_height") as f32 as f64, config.float_at("nozzle_diameter", extruder_id) as f32 as f64)
            .and_then(|flow| flow.mm3_per_mm())
            .unwrap_or_else(|e| panic!("the flow of the outer wall: {e}"));
        let outer_wall_speed = region_config.float_at("outer_wall_speed", extruder_id) as f32;
        let outer_wall_volumetric_speed = (outer_wall_speed as f64 * outer_wall_flow) as f32;
        if outer_wall_volumetric_speed > filament_max_volumetric_speed {
            filament_max_volumetric_speed
        } else {
            outer_wall_volumetric_speed
        }
    }

    /// GCode.cpp:1093-1100 `wrap_custom_gcode_for_fan_mover`: FanMover consumes these markers (and drops them) to avoid
    /// splitting a G1 inside custom gcode.
    pub(super) fn wrap_custom_gcode_for_fan_mover(&self, gcode: &str) -> String {
        if self.m_config.float("fan_speedup_time") == 0.0 && self.m_config.float("fan_kickstart") <= 0.0 {
            return gcode.to_string();
        }
        format!(";_FAN_MOVER_SKIP_START\n{gcode};_FAN_MOVER_SKIP_END\n")
    }

    /// `m_writer.filament()->set_config_index(get_filament_config_index(m_writer.filament()->id()))`
    pub(super) fn refresh_filament_config_index(&mut self) {
        if let Some(id) = self.m_writer.filament().map(|filament| filament.id()) {
            let column = self.get_filament_config_index(id as i32) as i32;
            self.m_writer.filament_mut().expect("the filament is active").set_config_index(column);
        }
    }

    /// The temperatures of every filament with the one of a tool change in place of `filament_id`'s (GCode.cpp:11329-11351).
    fn set_overridden_temperatures(&self, config: &mut DynamicConfig, filament_id: usize, toolchange_temp_override: i32) {
        let columns = self.columns_of_filaments();
        let mut temps = self.ints_by_filament("nozzle_temperature", &columns);
        let mut first_layer_temps = self.ints_by_filament("nozzle_temperature_initial_layer", &columns);
        for values in [&mut temps, &mut first_layer_temps] {
            if let Some(value) = values.get_mut(filament_id) {
                *value = toolchange_temp_override;
            }
        }
        for (key, values) in [
            ("temperature", &temps),
            ("nozzle_temperature", &temps),
            ("first_layer_temperature", &first_layer_temps),
            ("nozzle_temperature_initial_layer", &first_layer_temps),
        ] {
            config.set_key_value(key, Box::new(ConfigOptionInts::from_values(values.clone())));
        }
    }

    /// The identity of the active tool in the placeholder parser.
    pub(super) fn set_current_tool_placeholders(&mut self, filament_id: u32, extruder_id: i32, layer_id: i32) {
        let nozzle_id = nozzle_id_for_gcode_placeholder(self.print, filament_id as i32, extruder_id, layer_id);
        let hotend_id = hotend_id_for_gcode_placeholder(self.print, filament_id as i32, extruder_id, layer_id);
        let parser = &mut self.m_placeholder_parser_integration.parser;
        parser.set("current_extruder", filament_id);
        parser.set("current_filament_id", filament_id as i32);
        parser.set("current_extruder_id", extruder_id);
        parser.set("current_nozzle_id", nozzle_id);
        parser.set("current_hotend", hotend_id);
    }

    /// The retractions of a cut and of a change of the extruder in the placeholder parser, for the options at column `fi`.
    pub(super) fn set_cut_placeholders(&mut self, fi: usize) {
        let parser = &mut self.m_placeholder_parser_integration.parser;
        parser.set("retraction_distance_when_cut", self.m_config.float_at("retraction_distances_when_cut", fi));
        parser.set("long_retraction_when_cut", self.m_config.bool_at("long_retractions_when_cut", fi));
        parser.set("retraction_distance_when_ec", self.m_config.float_at("retraction_distances_when_ec", fi));
        parser.set("long_retraction_when_ec", self.m_config.bool_at("long_retractions_when_ec", fi));
    }

    /// `float((M_PI / 4.f) * pow(filament_diameter, 2))`
    pub(super) fn filament_area(&self, filament_id: usize) -> f32 {
        (std::f64::consts::PI / 4.0 * self.m_config.float_at("filament_diameter", filament_id).powi(2)) as f32
    }

    /// `old_filament_e_feedrate` and `new_filament_e_feedrate` of the filament change, for the options at column `fi`.
    pub(super) fn filament_e_feedrate(&self, fi: usize, filament_area: f32) -> i32 {
        match (60.0 * self.m_config.float_at("filament_max_volumetric_speed", fi) / filament_area as f64) as i32 {
            0 => 100,
            rate => rate,
        }
    }

    /// Orca: nozzle-volume variant of the old/new extruder (e.g. "Direct Drive TPU High Flow"), consumed by H2D's
    /// variant-aware change_filament_gcode. `old_extruder_id` may be -1.
    pub(super) fn set_extruder_variant_keys(&self, config: &mut DynamicConfig, old_extruder_id: i32, new_extruder_id: i32) {
        let variants = self.m_config.strings("printer_extruder_variant");
        for (key, extruder_id) in [("old_extruder_variant", old_extruder_id), ("new_extruder_variant", new_extruder_id)] {
            let variant = usize::try_from(extruder_id).ok().and_then(|id| variants.get(id)).cloned().unwrap_or_default();
            config.set_key_value(key, Box::new(ConfigOptionString::with_value(variant)));
        }
    }

    pub(super) fn set_nozzle_table_keys(&self, config: &mut DynamicConfig) {
        config.set_key_value("nozzle_diameter_at_nozzle_id", Box::new(ConfigOptionFloats::from_values(get_nozzle_diameters_by_nozzle_id(self.print))));
        config.set_key_value("nozzle_volume_types", Box::new(ConfigOptionStrings::from_values(get_nozzle_volume_types_by_nozzle_id(self.print))));
    }

    pub(super) fn set_travel_point_keys(&self, config: &mut DynamicConfig) {
        for (i, point) in self.m_travel_points.iter().enumerate() {
            for (axis, value) in [("x", point.x), ("y", point.y)] {
                config.set_key_value(&format!("travel_point_{}_{axis}", i + 1), Box::new(ConfigOptionFloat::with_value(value as f32 as f64)));
            }
        }
    }

    /// GCode.cpp:11024-11519. `toolchange_temp_override` is -1 and `defer_temp_wait` false by default (GCode.hpp).
    pub fn set_extruder(&mut self, new_filament_id: u32, print_z: f64, by_object: bool, toolchange_temp_override: i32, defer_temp_wait: bool) -> String {
        let new_extruder_id = self.get_extruder_id(new_filament_id) as i32;
        if !self.m_writer.need_toolchange(new_filament_id) {
            return String::new();
        }
        let idx = new_filament_id as usize;
        let position_before_toolchange = self.capture_toolchange_position();

        // if we are running a single-extruder setup, just set the extruder and return nothing
        if !self.m_writer.multiple_extruders {
            // Orca: keep the global current-tool identity coherent even on the single-extruder path (see append_tcr).
            self.set_current_tool_placeholders(new_filament_id, new_extruder_id, self.m_layer_index);
            let fi = self.get_filament_config_index(new_filament_id as i32);
            let parser = &mut self.m_placeholder_parser_integration.parser;
            parser.set("retraction_distance_when_ec", self.m_config.float_at("retraction_distances_when_ec", fi));
            parser.set("long_retraction_when_ec", self.m_config.bool_at("long_retractions_when_ec", fi));

            let mut gcode = String::new();

            // Same suppression as the long multi-extruder path: at print-start in IMEX
            // parallel modes the user's mode_gcode + machine_start_gcode is responsible
            // for tool selection, so the slicer's bare T<n> would be a duplicate.
            let toolchange_command = self.m_writer.toolchange(new_filament_id, new_extruder_id);
            let emit_toolchange = !toolchange_command.is_empty() && !imex_suppresses_bare_toolchange(&self.m_imex_parallel_mode, self.m_toolchange_count);
            if emit_toolchange {
                gcode += &toolchange_command;
            }
            self.refresh_filament_config_index();
            // Firmware can change the temperature on a T command, so set it again here, as the multi-extruder path below does.
            // Without a T command this is the start of a print with one filament: the zones are set there.
            gcode += &if emit_toolchange {
                filament_change(&self.m_config, new_filament_id, self.m_layer_index <= 0)
            } else {
                rotation_volumes(&self.m_config, new_filament_id)
            };
            if emit_toolchange && !has_zones(&self.m_config) && self.m_config.boolean("single_extruder_multi_material") && !self.m_config.boolean("enable_prime_tower") {
                let key = if self.m_layer_index <= 0 { "nozzle_temperature_initial_layer" } else { "nozzle_temperature" };
                gcode += &self.m_writer.set_temperature(self.m_config.int_at(key, fi) as u32, false, -1);
            }

            // Append the filament start G-code.
            let filament_start_gcode = self.m_config.string_at("filament_start_gcode", idx).to_string();
            if !filament_start_gcode.is_empty() {
                // Process the filament_start_gcode for the filament.
                let mut config = self.filament_gcode_config(new_filament_id as i32);
                config.set_key_value(
                    "retraction_distance_when_cut",
                    Box::new(ConfigOptionFloat::with_value(self.m_config.float_at("retraction_distances_when_cut", fi))),
                );
                config.set_key_value("long_retraction_when_cut", Box::new(ConfigOptionBool::with_value(self.m_config.bool_at("long_retractions_when_cut", fi))));
                gcode += &self.placeholder_parser_process("filament_start_gcode", &filament_start_gcode, new_filament_id, Some(&config));
                check_add_eol(&mut gcode);
            }
            // In IMEX parallel modes each carriage needs an explicit tool address.
            gcode += &self.set_filament_pressure_advance(new_filament_id);
            self.synchronize_toolchange_position(position_before_toolchange, &gcode);
            return gcode;
        }

        // BBS. Should be placed before retract.
        self.m_toolchange_count += 1;

        // prepend retraction on the current extruder
        let mut gcode = self.retract(true, false, LiftType::NormalLift, false, ExtrusionRole::None);

        // Always reset the extrusion path, even if the tool change retract is set to zero.
        self.m_wipe.reset_path();

        // BBS: insert skip object label before change filament while by object
        if by_object {
            self.m_writer.add_object_change_labels(&mut gcode);
        }

        let mut add_change_filament_624 = false;
        if let Some(old_filament_id) = self.m_writer.filament().map(|filament| filament.id()) {
            // Process the custom filament_end_gcode. set_extruder() is only called if there is no wipe tower
            // so it should not be injected twice.
            let filament_end_gcode = self.m_config.string_at("filament_end_gcode", old_filament_id as usize).to_string();
            if !filament_end_gcode.is_empty() {
                let config = self.filament_gcode_config(self.get_extruder_id(old_filament_id) as i32);
                if !self.m_filament_instances_code.is_empty() {
                    gcode += &format!("M624 {}\n", std::mem::take(&mut self.m_filament_instances_code));
                    add_change_filament_624 = true;
                }
                gcode += &self.placeholder_parser_process("filament_end_gcode", &filament_end_gcode, old_filament_id, Some(&config));
                check_add_eol(&mut gcode);
            }
        }

        // If ooze prevention is enabled, park current extruder in the nearest
        // standby point and set it to the standby temperature.
        //
        // Same-physical short-circuit: on an IMEX printer, skip the standby cool-down when the
        // old and new filament both route to the same physical extruder via physical_extruder_map
        // (AFC/MMU lane swaps where the active heater stays selected and only the lane changes).
        let same_physical_extruder = |this: &Self, a: usize, b: usize| {
            let pem = this.m_config.ints("physical_extruder_map");
            this.m_config.boolean("is_imex") && a < pem.len() && b < pem.len() && pem[a] == pem[b]
        };
        if self.m_ooze_prevention.enable
            && self.m_writer.filament().map(|filament| filament.id()).is_some_and(|old| !same_physical_extruder(self, old as usize, idx))
        {
            gcode += &self.ooze_prevention_pre_toolchange();
        }

        // BBS
        // Per-variant filament arrays can hold one column per variant a filament uses under a
        // per-layer nozzle grouping; resolve the column instead of indexing by the filament id.
        let new_fi = self.get_filament_config_index(new_filament_id as i32);
        let temperature = |this: &Self, fi: usize| {
            let key = if this.on_first_layer() { "nozzle_temperature_initial_layer" } else { "nozzle_temperature" };
            this.m_config.int_at(key, fi)
        };
        let new_retract_length = self.m_config.float_at("retraction_length", new_fi) as f32;
        let new_retract_length_toolchange = self.m_config.float_at("retract_length_toolchange", new_fi) as f32;
        let mut new_filament_temp = temperature(self, new_fi);
        // BBS: if print_z == 0 use first layer temperature
        if print_z.abs() < EPSILON {
            new_filament_temp = self.m_config.int_at("nozzle_temperature_initial_layer", new_fi);
        }
        if toolchange_temp_override > 0 {
            new_filament_temp = toolchange_temp_override;
        }

        // With wait_for_temp_on_wipe_tower the blocking M109 is deferred to the wipe tower, so raise
        // the incoming filament's target here — ahead of the tool change rather than after it — and
        // let the heat-up overlap the change itself as well as the travel to the tower.
        if defer_temp_wait {
            // Target what the tower will wait on. It waits on the first layer temperature not only on
            // the first layer but also while priming, which runs before any layer is set.
            // nozzle_temperature == 0 means "use the first layer temperature" as well.
            let mut preheat_temp = new_filament_temp;
            if toolchange_temp_override <= 0 && (self.m_layer.is_none() || preheat_temp <= 0) {
                preheat_temp = self.m_config.int_at("nozzle_temperature_initial_layer", new_fi);
            }
            if preheat_temp > 0 {
                gcode += &self.m_writer.set_temperature(preheat_temp as u32, false, new_filament_id as i32);
            }
        }

        let nozzle_pos = self.m_writer.get_position();
        let filament_area = self.filament_area(idx);
        // BBS: add handling for filament change in start gcode
        let (mut old_filament_id, mut old_extruder_id) = (-1_i32, -1_i32);
        let (mut old_retract_length, mut old_retract_length_toolchange, mut wipe_volume) = (0.0_f32, 0.0_f32, 0.0_f32);
        let (mut old_filament_temp, mut old_filament_e_feedrate) = (0, 200);
        if self.m_writer.filament().is_some() || self.m_start_gcode_filament != -1 {
            let new_extruder = new_extruder_id as usize;
            let nozzle_nums = self.m_config.floats("nozzle_diameter").len();
            let flush_matrix: Vec<f32> =
                get_flush_volumes_matrix(self.m_config.floats("flush_volumes_matrix"), new_extruder, nozzle_nums).iter().map(|&v| v as f32).collect();
            // if is multi_extruder only use the fist extruder matrix
            let number_of_extruders = self.m_config.strings("filament_colour").len();

            old_filament_id = self.m_writer.filament().map_or(self.m_start_gcode_filament, |filament| filament.id() as i32);
            old_extruder_id = match self.m_writer.filament() {
                Some(filament) => filament.extruder_id() as i32,
                None => self.get_extruder_id(self.m_start_gcode_filament as u32) as i32,
            };

            // Resolving the old filament at the current layer is safe: the per-layer nozzle maps are
            // gap-filled carry-forward, so its current-layer column matches the nozzle it occupies.
            let old_fi = self.get_filament_config_index(old_filament_id);
            old_retract_length = self.m_config.float_at("retraction_length", old_fi) as f32;
            old_retract_length_toolchange = self.m_config.float_at("retract_length_toolchange", old_fi) as f32;
            old_filament_temp = temperature(self, old_fi);

            // During the filament change, the extruder will extrude an extra length of grab_length for the corresponding
            // detection, so the purge can reduce this length.
            let grab_purge_volume = (self.m_config.float_at("grab_length", new_extruder) * 2.4) as f32;
            // calc flush volume between the same extruder id
            let from_filament = if old_extruder_id != new_extruder_id {
                self.m_writer.filament_of(new_extruder).map(|filament| filament.id() as usize)
            } else {
                Some(old_filament_id as usize)
            };
            if let Some(from_filament) = from_filament {
                wipe_volume = flush_matrix.get(from_filament * number_of_extruders + idx).copied().unwrap_or(0.0);
                // `float *= double`
                wipe_volume = (wipe_volume as f64 * self.m_config.float_at("flush_multiplier", new_extruder)) as f32;
            }
            wipe_volume = cpp_max(0.0, wipe_volume - grab_purge_volume);

            old_filament_e_feedrate = self.filament_e_feedrate(old_fi, filament_area);
            // BBS: must clean m_start_gcode_filament
            self.m_start_gcode_filament = -1;
        }
        let wipe_length = wipe_volume / filament_area;
        let new_filament_e_feedrate = self.filament_e_feedrate(new_fi, filament_area);

        // set volumetric speed of outer wall ,ignore per obejct,just use default setting
        let outer_wall_volumetric_speed = self.get_outer_wall_volumetric_speed(idx, new_fi, new_extruder_id as usize);
        let wipe_avoid_pos_x = 110.0;
        let layer_index = self.m_layer_index;
        let old_nozzle_id = nozzle_id_for_gcode_placeholder(self.print, old_filament_id, old_extruder_id, layer_index);
        let next_nozzle_id = nozzle_id_for_gcode_placeholder(self.print, new_filament_id as i32, new_extruder_id, layer_index);
        let mut interface_temp = self.m_config.int_at("filament_tower_interface_print_temp", idx);
        if interface_temp == -1 {
            interface_temp = self.m_config.int_at("nozzle_temperature_range_high", new_fi);
        }

        let mut dyn_config = DynamicConfig::default();
        {
            let mut int = |key: &str, value: i32| dyn_config.set_key_value(key, Box::new(ConfigOptionInt::with_value(value)));
            int("previous_extruder", old_filament_id);
            int("next_extruder", new_filament_id as i32);
            int("current_hotend", hotend_id_for_gcode_placeholder(self.print, old_filament_id, old_extruder_id, layer_index));
            int("next_hotend", hotend_id_for_gcode_placeholder(self.print, new_filament_id as i32, new_extruder_id, layer_index));
            int("current_nozzle_id", old_nozzle_id);
            int("next_nozzle_id", next_nozzle_id);
            int("current_filament_id", old_filament_id);
            int("next_filament_id", new_filament_id as i32);
            int("layer_num", layer_index);
            int("toolchange_count", self.m_toolchange_count as i32);
            // BBS: fan speed is useless placeholer now, but we don't remove it to avoid
            // slicing error in old change_filament_gcode in old 3MF
            int("fan_speed", 0);
            int("old_filament_temp", old_filament_temp);
            int("new_filament_temp", new_filament_temp);
            int("old_filament_e_feedrate", old_filament_e_feedrate);
            int("new_filament_e_feedrate", new_filament_e_feedrate);
            int("filament_tower_interface_print_temp", interface_temp);
        }
        self.set_extruder_variant_keys(&mut dyn_config, old_extruder_id, new_extruder_id);
        self.set_nozzle_table_keys(&mut dyn_config);
        for (key, value) in [("relative_e_axis", self.m_config.boolean("use_relative_e_distances")), ("wipe_avoid_perimeter", false), ("is_prime_tower_interface", false)] {
            dyn_config.set_key_value(key, Box::new(ConfigOptionBool::with_value(value)));
        }
        // Old filament's nozzle-change retract length (filament_retract_length_nc; nil/-1 -> 0).
        let filament_retract_length_nc = if old_filament_id != -1 {
            self.m_config.float_at("filament_retract_length_nc", self.get_filament_config_index(old_filament_id)) as f32
        } else {
            0.0
        };
        // Current parked-retract length of the incoming filament's extruder.
        let new_extruder_retracted_length = self.m_writer.get_extruder_retracted_length(new_filament_id as i32);
        {
            let mut float = |key: &str, value: f64| dyn_config.set_key_value(key, Box::new(ConfigOptionFloat::with_value(value)));
            float("outer_wall_volumetric_speed", outer_wall_volumetric_speed as f64);
            float("filament_retract_length_nc", filament_retract_length_nc as f64);
            float("new_extruder_retracted_length", new_extruder_retracted_length);
            float("layer_z", print_z);
            float("max_layer_z", self.m_max_layer_z as f64);
            float("old_retract_length", old_retract_length as f64);
            float("new_retract_length", new_retract_length as f64);
            float("old_retract_length_toolchange", old_retract_length_toolchange as f64);
            float("new_retract_length_toolchange", new_retract_length_toolchange as f64);
            float("x_after_toolchange", nozzle_pos.x);
            float("y_after_toolchange", nozzle_pos.y);
            float("z_after_toolchange", nozzle_pos.z);
            float("wipe_avoid_pos_x", wipe_avoid_pos_x);
            float("filament_tower_interface_purge_volume", self.m_config.float_at("filament_tower_interface_purge_volume", idx));
        }
        self.set_travel_point_keys(&mut dyn_config);
        set_flush_length_keys(&mut dyn_config, wipe_volume, wipe_length);
        if toolchange_temp_override > 0 {
            self.set_overridden_temperatures(&mut dyn_config, idx, toolchange_temp_override);
        }
        let columns = self.columns_of_filaments();
        let (flush_v_speed, flush_temps) = self.flush_speeds_and_temperatures(&columns);
        dyn_config.set_key_value("flush_volumetric_speeds", Box::new(ConfigOptionFloats::from_values(flush_v_speed)));
        dyn_config.set_key_value("flush_temperatures", Box::new(ConfigOptionInts::from_values(flush_temps)));
        dyn_config.set_key_value("filament_cooling_before_tower", Box::new(ConfigOptionFloats::from_values(vec![0.0; columns.len()])));

        // Process the custom change_filament_gcode.
        // Move the lift gcode here which is in the change_filament_gcode originally
        let change_filament_gcode = self.retract(false, false, LiftType::SpiralLift, true, ExtrusionRole::None) + self.m_config.string("change_filament_gcode");
        let mut toolchange_gcode_parsed = String::new();
        // Orca: Ignore change_filament_gcode if is the first call for a tool change and manual_filament_change is enabled
        if !change_filament_gcode.is_empty() && !(self.m_config.boolean("manual_filament_change") && self.m_toolchange_count == 1) {
            dyn_config.set_key_value("toolchange_z", Box::new(ConfigOptionFloat::with_value(print_z)));

            toolchange_gcode_parsed = self.placeholder_parser_process("change_filament_gcode", &change_filament_gcode, new_filament_id, Some(&dyn_config));
            check_add_eol(&mut toolchange_gcode_parsed);
            gcode += &self.wrap_custom_gcode_for_fan_mover(&toolchange_gcode_parsed);

            // BBS: gcode writer doesn't know where the extruder is and whether fan speed is changed after inserting
            // tool change gcode. Set this flag so that normal lift will be used the first time after tool change.
            gcode += ";_FORCE_RESUME_FAN_SPEED\n";
            self.m_writer.set_current_position_clear(false);
            // BBS: check whether custom gcode changes the z position. Update if changed
            self.update_z_from_gcode(&toolchange_gcode_parsed);
        }

        // BBS. Reset old extruder E-value.
        // Keep retract length because Custom GCode will guarantee retract length be the same as toolchange
        let single_extruder_multi_material = self.m_config.boolean("single_extruder_multi_material");
        if single_extruder_multi_material {
            self.m_writer.reset_e(false);
        }

        // BBS: don't add T[next extruder] if there is no T cmd on filament change
        // We inform the writer about what is happening, but we may not use the resulting gcode.
        let toolchange_command = self.m_writer.toolchange(new_filament_id, next_nozzle_id);
        self.refresh_filament_config_index();
        // See imex_suppresses_bare_toolchange() — only suppress the print-start initial
        // T<n> in parallel modes (the user's imex_mode_gcode + machine_start_gcode owns
        // tool activation there).
        let suppress_imex_bare = imex_suppresses_bare_toolchange(&self.m_imex_parallel_mode, self.m_toolchange_count);
        if !custom_gcode_changes_tool(&toolchange_gcode_parsed, &self.m_writer.toolchange_prefix(), new_filament_id) && !suppress_imex_bare {
            gcode += &toolchange_command;
        } else {
            // user provided his own toolchange gcode, no need to do anything
        }

        // Set the temperature if the wipe tower didn't (not needed for non-single extruder MM)
        // Pellet printers: the tower does not know the heating zones, so they are always set here.
        // Before the start G-code of the filament, which can extrude.
        gcode += &filament_change(&self.m_config, new_filament_id, self.m_layer_index <= 0);
        if !has_zones(&self.m_config) && single_extruder_multi_material && !self.m_config.boolean("enable_prime_tower") {
            let key = if self.m_layer_index <= 0 { "nozzle_temperature_initial_layer" } else { "nozzle_temperature" };
            gcode += &self.m_writer.set_temperature(self.m_config.int_at(key, new_fi) as u32, false, -1);
        }

        // Orca: keep the global current-tool identity coherent for later contexts (see append_tcr).
        self.set_current_tool_placeholders(new_filament_id, new_extruder_id, layer_index);
        self.set_cut_placeholders(new_fi);

        // Append the filament start G-code.
        let filament_start_gcode = self.m_config.string_at("filament_start_gcode", idx).to_string();
        if !filament_start_gcode.is_empty() {
            // Process the filament_start_gcode for the new filament.
            let mut config = self.filament_gcode_config(new_filament_id as i32);
            if toolchange_temp_override > 0 {
                self.set_overridden_temperatures(&mut config, idx, toolchange_temp_override);
            }
            gcode += &self.placeholder_parser_process("filament_start_gcode", &filament_start_gcode, new_filament_id, Some(&config));
            if add_change_filament_624 {
                gcode += "M625\n";
            }
            check_add_eol(&mut gcode);
        }
        // Set the new extruder to the operating temperature. With defer_temp_wait the target was
        // already raised before the tool change and the blocking wait belongs to the wipe tower
        // generator, so there is nothing left to restore here.
        if self.m_ooze_prevention.enable && !defer_temp_wait {
            gcode += &self.ooze_prevention_post_toolchange();
        }

        gcode += &self.set_filament_pressure_advance(new_filament_id);
        // Orca: tool changer or IDEX's firmware may change Z position, so we set it to unknown/undefined
        self.m_last_pos_defined = false;
        self.synchronize_toolchange_position(position_before_toolchange, &gcode);

        gcode
    }

    /// GCode.cpp:11521-11532, addressed to the carriage `imex_pem_tool_for` gives: -1 outside IMEX parallel modes.
    pub(super) fn set_filament_pressure_advance(&mut self, filament_id: u32) -> String {
        let tool = imex_pem_tool_for(filament_id as i32, &self.m_imex_parallel_mode, self.m_config.ints("physical_extruder_map"));
        self.set_filament_pressure_advance_of(filament_id, tool)
    }

    pub(super) fn set_filament_pressure_advance_of(&mut self, filament_id: u32, tool: i32) -> String {
        let fi = self.get_filament_config_index(filament_id as i32);
        if !self.m_config.bool_at("enable_pressure_advance", fi) {
            return String::new();
        }
        let pressure_advance = self.m_config.float_at("pressure_advance", fi);
        // Orca: Adaptive PA
        // Reset Adaptive PA processor last PA value
        if let Some(pa_processor) = &mut self.m_pa_processor {
            pa_processor.reset_previous_pa(pressure_advance);
        }
        self.m_writer.set_pressure_advance(pressure_advance, tool)
    }

    /// BBS: check whether custom gcode changes the z position. Update if changed
    pub(super) fn update_z_from_gcode(&mut self, gcode: &str) {
        if let Some(z) = libslic3r::gcode::g_code_processor::get_last_z_from_gcode(gcode) {
            let mut pos = self.m_writer.get_position();
            pos.z = z;
            self.m_writer.set_position(pos);
        }
    }

    /// GCode.cpp:11565-11617. The labels of the pressure advance pattern belong to a mode this program does not take.
    /// this function iterator PrintObject and assign a seqential id to each object.
    /// this id is used to generate unique object id for each object.
    pub(super) fn set_object_info(&self) -> String {
        let print = self.print;
        let gflavor = gcode_flavor(print.config());
        let marlin = matches!(gflavor, GCodeFlavor::GcfMarlinLegacy | GCodeFlavor::GcfMarlinFirmware | GCodeFlavor::GcfRepRapFirmware);
        if print.is_bbl_printer() || (gflavor != GCodeFlavor::GcfKlipper && !marlin) {
            return String::new();
        }
        let mut gcode = String::new();
        if self.calib_mode() == CalibMode::PALine {
            // PA_Line has only one object, no EXCLUDE_OBJECT_DEFINE needed
            return gcode;
        }
        for inst in print.instances() {
            let center = inst.get_bounding_box().center();
            let center = print.translate_to_print_space(Vec2d::new(center.x, center.y));
            let inst_name = get_instance_name(inst);
            if gflavor == GCodeFlavor::GcfKlipper {
                gcode += &format!(
                    "EXCLUDE_OBJECT_DEFINE NAME={inst_name} CENTER={},{} POLYGON={}\n",
                    ostream_double(center.x),
                    ostream_double(center.y),
                    polygon_to_string(&inst.get_convex_hull_2d(print.config().float("exclude_object_tolerance")), print)
                );
            } else {
                gcode += &format!("M486 S{}", inst.unique_id);
                if gflavor == GCodeFlavor::GcfRepRapFirmware {
                    gcode += &format!(" A\"{inst_name}\"");
                } else {
                    gcode += &format!("\nM486 A{inst_name}");
                }
                gcode += "\nM486 S-1\n";
            }
        }
        gcode
    }

    /// GCode.cpp:11705-11714. convert a model-space scaled point into G-code coordinates
    pub fn gcode_to_point(&self, point: Vec2d) -> Point {
        let mut pt = Vec2d::new(point.x - self.m_origin.x, point.y - self.m_origin.y);
        if let Some(filament) = self.m_writer.filament() {
            // This function may be called at the very start from toolchange G-code when the extruder is not assigned yet.
            let offset = self.m_config.point_at("extruder_offset", filament.extruder_id());
            pt = Vec2d::new(pt.x + offset.x, pt.y + offset.y);
        }
        // Point.hpp `scaled<coord_t>(pt)`: the quotient is truncated
        Point::new((pt.x / scaling_factor()) as i64, (pt.y / scaling_factor()) as i64)
    }

    /// GCode.cpp:11716-11721
    pub fn point_to_gcode_quantized(&self, point: Point) -> Vec2d {
        let p = self.point_to_gcode(point);
        let high_precision = self.m_writer.high_precision();
        Vec2d::new(GCodeFormatter::quantize_xyz(p.x, high_precision), GCodeFormatter::quantize_xyz(p.y, high_precision))
    }

    /// `this->set_origin(unscale(instance.shift))`
    pub(super) fn set_origin_to(&mut self, shift: Point) {
        self.set_origin(unscale_point(shift));
    }

    /// The comment line of a reserved tag.
    pub(super) fn tag_line(&self, tag: ETags, value: &str) -> String {
        format!(";{}{value}\n", self.tag(tag))
    }

    /// `GCodeWriter::set_fan(speed)` of the active flavor.
    pub(super) fn set_fan(&self, speed: u32) -> String {
        GCodeWriter::set_fan(&self.m_writer, speed)
    }
}
