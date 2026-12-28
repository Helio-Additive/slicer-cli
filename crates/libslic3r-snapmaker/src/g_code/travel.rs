//! GCode.cpp:8692-9431: travel moves, retractions and tool changes.

use super::{unscale_point, ETags, GCode};
use crate::config_access::ConfigAccess;
use crate::extruder::{cpp_max, cpp_min};
use crate::g_code_writer::{gcode_flavor, GCodeWriter, LiftType};
use crate::print::{scaled_epsilon, Print, PrintInstance};
use crate::print_config::enums::{GCodeFlavor, InfillPattern, RetractLiftEnforceType};
use crate::print_config::flow_variant::{ConfigFlowDomain, FlowValue};
use libslic3r::bounding_box::BoundingBoxf;
use libslic3r::calib::CalibMode;
use libslic3r::clipper::libcxx_sort;
use libslic3r::clipper_utils;
use libslic3r::config::{ConfigEnum, ConfigOptionBool, ConfigOptionFloat, ConfigOptionInt, DynamicConfig};
use libslic3r::extrusion_entity::{is_perimeter, ExtrusionRole};
use libslic3r::g_code_writer::ostream_double;
use libslic3r::geometry::{BoundingBox, ExPolygon, Point, Polygon, Polyline, Vec2d, Vec3d};
use libslic3r::layer::Layer;
use libslic3r::libslic3r::scaling_factor;
use libslic3r::libslic3r::EPSILON;

/// GCode.cpp:92-94
const G_PURGE_VOLUME_ONE_TIME: f32 = 135.0;
const G_MAX_FLUSH_COUNT: i32 = 4;

/// PrintConfig.hpp:350-356 `enum ZHopType`
const ZHT_AUTO: i32 = 0;
const ZHT_NORMAL: i32 = 1;
const ZHT_SLOPE: i32 = 2;
const ZHT_SPIRAL: i32 = 3;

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

/// GCode.cpp:5081-5094. Orca: Klipper can't parse object names with spaces and other spetical characters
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

/// GCode.cpp:5096-5103. `PrintObject::get_id()` is the place of the object in `Print::objects()` (set_object_info).
pub(super) fn get_instance_name(instance: &PrintInstance<'_>) -> String {
    let obj_name = sanitize_instance_name(&instance.model_object.name);
    sanitize_instance_name(&format!("{obj_name}_id_{}_copy_{}", instance.object_idx, instance.id))
}

/// GCode.cpp:9344-9357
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
    /// GCode.cpp:8693-8719. Orca: get string name of extrusion role. used for change_extruder_role_gcode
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

    /// GCode.cpp:8753-8896. This method accepts &point in print coordinates. `z` is `None` for the default `DBL_MAX`.
    pub fn travel_to(&mut self, point: Point, role: ExtrusionRole, comment: &str, z: Option<f64>) -> String {
        // Define the travel move as a line between current position and the taget point.
        // This is expressed in print coordinates, so it will need to be translated by
        // this->origin in order to get G-code coordinates.
        let mut travel = Polyline::from_points(vec![self.last_pos(), point]);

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
            let first_layer_travel_accel =
                self.m_config.float_or_percent("first_layer_travel_acceleration").get_abs_value(self.process_flow_value("travel_acceleration"));
            if self.process_flow_value("default_acceleration") > 0.0 && first_layer_travel_accel > 0.0 {
                acceleration_to_set = (first_layer_travel_accel + 0.5).floor() as u32;
            }
            let first_layer_travel_jerk = self.m_config.float_or_percent("first_layer_travel_jerk").get_abs_value(self.process_flow_value("travel_jerk"));
            if self.process_flow_value("default_jerk") > 0.0 && first_layer_travel_jerk > 0.0 {
                jerk_to_set = first_layer_travel_jerk;
            }
        } else {
            // use a lower acceleration for short travel moves near external perimeters to reduce ringing / VFA (vertical fine artifacts).
            let short_travel_accel = if crate::pin_e8f1aa0!("GCODE") { self.process_flow_value("travel_short_distance_acceleration") } else { 0.0 };
            let use_short_travel_accel = short_travel_accel > 0.5
                && matches!(role, ExtrusionRole::ExternalPerimeter | ExtrusionRole::OverhangPerimeter)
                && travel.length() * scaling_factor() < self.m_config.float_at("retraction_minimum_travel", self.m_writer.extruder_id_or_0() as usize);
            if use_short_travel_accel {
                acceleration_to_set = (short_travel_accel + 0.5).floor() as u32;
            } else if self.process_flow_value("default_acceleration") > 0.0 && self.process_flow_value("travel_acceleration") > 0.0 {
                acceleration_to_set = (self.process_flow_value("travel_acceleration") + 0.5).floor() as u32;
            }
            if self.process_flow_value("default_jerk") > 0.0 && self.process_flow_value("travel_jerk") > 0.0 {
                jerk_to_set = self.process_flow_value("travel_jerk");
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
        if reduce_crossing_wall && !self.m_avoid_crossing_perimeters.disabled_once() && self.m_writer.is_current_position_clear() {
            travel = self.avoid_crossing_perimeters_travel_to(point, &mut could_be_wipe_disabled);
            // check again whether the new travel path still needs a retraction
            needs_retraction = self.needs_retraction(&travel, role, &mut lift_type);
        }

        // Re-allow reduce_crossing_wall for the next travel moves
        self.m_avoid_crossing_perimeters.reset_once_modifiers();

        // generate G-code for the travel move
        if needs_retraction {
            // ORCA: Fix scenario where wipe is disabled when avoid crossing perimeters was enabled even though a
            // retraction move was performed. This replicates the existing behaviour of always wiping when retracting
            let last_post_before_retract = self.last_pos();
            gcode += &self.retract(false, false, lift_type, role);
            // When "Wipe while retracting" is enabled, then extruder moves to another position, and travel from this
            // position can cross perimeters. Because of it, it is necessary to call avoid crossing perimeters again
            // with new starting point after calling retraction()
            if last_post_before_retract != self.last_pos() && reduce_crossing_wall {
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
        } else {
            // Reset the wipe path when traveling, so one would not wipe along an old path.
            self.m_wipe.reset_path();
        }

        // if needed, write the gcode_label_objects_end then gcode_label_objects_start
        self.m_writer.add_object_change_labels(&mut gcode);

        // use G1 because we rely on paths being straight (G0 may make round paths)
        if travel.size() >= 2 {
            // Orca: use `travel_to_xyz` to ensure we start at the correct z, in case we moved z in custom/filament change gcode
            if travel.size() == 2 {
                // No extra movements emitted by avoid_crossing_perimeters, simply move to the end point with z change
                let dest2d = self.point_to_gcode(travel.last_point());
                let dest3d = Vec3d::new(dest2d.x, dest2d.y, z.unwrap_or(self.m_nominal_z));
                gcode += &self.m_writer.travel_to_xyz(dest3d, comment, self.m_need_change_layer_lift_z);
                self.m_need_change_layer_lift_z = false;
            } else {
                // Extra movements emitted by avoid_crossing_perimeters, lift the z to normal height at the beginning,
                // then apply the z ratio at the last point
                for i in 1..travel.size() {
                    let dest2d = self.point_to_gcode(travel.points[i]);
                    match z {
                        _ if i == 1 => {
                            // Lift to normal z at beginning
                            let dest3d = Vec3d::new(dest2d.x, dest2d.y, self.m_nominal_z);
                            gcode += &self.m_writer.travel_to_xyz(dest3d, comment, self.m_need_change_layer_lift_z);
                            self.m_need_change_layer_lift_z = false;
                        }
                        Some(z) if i == travel.size() - 1 => {
                            // Apply z_ratio for the very last point
                            gcode += &self.m_writer.travel_to_xyz(Vec3d::new(dest2d.x, dest2d.y, z), comment, false);
                        }
                        // For all points in between, no z change
                        _ => gcode += &self.m_writer.travel_to_xy(dest2d, comment),
                    }
                }
            }
            self.set_last_pos(travel.last_point());
        }

        gcode
    }

    /// GCode.cpp:8899-8909
    fn to_lift_type(z_hop_type: i32) -> LiftType {
        match z_hop_type {
            ZHT_SLOPE => LiftType::LazyLift,
            ZHT_SPIRAL => LiftType::SpiralLift,
            // if no corresponding lift type, use normal lift
            _ => LiftType::NormalLift,
        }
    }

    /// `ZHopType(get_value_at(m_config, m_config.z_hop_types, ConfigFlowDomain::Filament, m_writer.extruder()->id()))`
    fn z_hop_type(&self) -> i32 {
        self.m_config.flow_int("z_hop_types", ConfigFlowDomain::Filament, self.m_writer.extruder_id_or_0())
    }

    /// GCode.cpp:846-853, the lift over the prime tower: without a filament it is the automatic one.
    pub(super) fn tower_lift_type(&self) -> LiftType {
        match self.m_writer.extruder() {
            Some(_) => self.layer_change_lift_type(),
            None => LiftType::SpiralLift,
        }
    }

    /// GCode.cpp:7317-7319, the lift of a layer change.
    pub(super) fn layer_change_lift_type(&self) -> LiftType {
        match self.z_hop_type() {
            // BBS: force to use SpiralLift when change layer if lift type is auto
            ZHT_AUTO => LiftType::SpiralLift,
            z_hop_type => Self::to_lift_type(z_hop_type),
        }
    }

    /// GCode.cpp:8919-8976, the function `is_through_overhang` of `needs_retraction`.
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

    /// GCode.cpp:8911-9035
    fn needs_retraction(&mut self, travel: &Polyline, role: ExtrusionRole, lift_type: &mut LiftType) -> bool {
        let extruder_id = self.m_writer.extruder_id_or_0() as usize;
        if travel.length() < self.m_config.float_at("retraction_minimum_travel", extruder_id) / scaling_factor() {
            // skip retraction if the move is shorter than the configured threshold
            return false;
        }

        let mut max_z_hop = 0.0_f32;
        for &z_hop in self.m_config.floats("z_hop") {
            max_z_hop = cpp_max(max_z_hop, z_hop as f32);
        }
        let travel_slope = self.m_writer.extruder().map_or(0.0, |extruder| extruder.travel_slope());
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
            ((self.m_origin.x - offset.0 as f64) / sf).round() as i64,
            ((self.m_origin.y - offset.1 as f64) / sf).round() as i64,
        ));

        let lift = |this: &Self| match this.z_hop_type() {
            ZHT_AUTO => {
                if this.is_through_overhang(&clipped_travel) {
                    LiftType::SpiralLift
                } else {
                    LiftType::LazyLift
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
            // FIDELITY-NOTE: the base areas of a tree support layer (SupportLayer::base_areas) are not kept by the
            // shared layer, so a travel inside one that leaves the islands retracts here.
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

    /// GCode.cpp:9037-9093
    pub fn retract(&mut self, toolchange: bool, is_last_retraction: bool, lift_type: LiftType, role: ExtrusionRole) -> String {
        let mut gcode = String::new();
        let Some(extruder) = self.m_writer.extruder() else { return gcode };
        let extruder_id = extruder.id() as usize;

        // wipe (if it's enabled for this extruder and we have a stored wipe path and no-zero wipe distance)
        let mut wipe_performed = false;
        if self.m_config.bool_at("wipe", extruder_id)
            && self.m_wipe.has_path()
            && self.m_config.float_at("wipe_distance", extruder_id) / scaling_factor() > scaled_epsilon() as f64
        {
            wipe_performed = crate::pin_e8f1aa0!("GCODE");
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
        if wipe_performed
            || ((!self.on_first_layer() || self.m_config.int("bottom_surface_pattern") != hilbert_curve)
                && (role != ExtrusionRole::TopSolidInfill || self.m_config.int("top_surface_pattern") != hilbert_curve))
        {
            gcode += &if toolchange { self.m_writer.retract_for_toolchange(false, 0.0) } else { self.m_writer.retract(false, 0.0) };
        }

        gcode += &self.m_writer.reset_e(false);
        // Orca: check if should + can lift (roughly from SuperSlicer)
        let retract_lift_type = self.m_config.int_at("retract_lift_enforce", extruder_id);

        let needs_lift = toolchange
            || self.m_writer.extruder().is_some_and(|extruder| extruder.retraction_length() > 0.0)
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
            gcode += &self.m_writer.lift(lift_type, self.m_spiral_vase.is_some());
        }

        gcode
    }

    /// `GCode::retract()` with the defaults of GCode.hpp:253.
    pub fn retract_default(&mut self) -> String {
        self.retract(false, false, LiftType::NormalLift, ExtrusionRole::None)
    }

    /// The values `filament_start_gcode` and `filament_end_gcode` are processed with.
    fn filament_gcode_config(&self, extruder_id: u32) -> DynamicConfig {
        let mut config = DynamicConfig::default();
        config.set_key_value("layer_num", Box::new(ConfigOptionInt::with_value(self.m_layer_index)));
        config.set_key_value("layer_z", Box::new(ConfigOptionFloat::with_value(self.m_writer.get_position().z - self.m_config.float("z_offset"))));
        config.set_key_value("max_layer_z", Box::new(ConfigOptionFloat::with_value(self.m_max_layer_z as f64)));
        config.set_key_value("filament_extruder_id", Box::new(ConfigOptionInt::with_value(extruder_id as i32)));
        config
    }

    /// GCode.cpp:9095-9342
    pub fn set_extruder(&mut self, extruder_id: u32, print_z: f64, by_object: bool) -> String {
        if !self.m_writer.need_toolchange(extruder_id) {
            return String::new();
        }
        let filament = ConfigFlowDomain::Filament;
        let idx = extruder_id as usize;

        // if we are running a single-extruder setup, just set the extruder and return nothing
        if !self.m_writer.multiple_extruders {
            self.m_placeholder_parser_integration.parser.set("current_extruder", extruder_id);

            let mut gcode = String::new();
            // Append the filament start G-code.
            let filament_start_gcode = self.m_config.string_at("filament_start_gcode", idx).to_string();
            if !filament_start_gcode.is_empty() {
                // Process the filament_start_gcode for the filament.
                let mut config = self.filament_gcode_config(extruder_id);
                config.set_key_value(
                    "retraction_distance_when_cut",
                    Box::new(ConfigOptionFloat::with_value(self.m_config.float_at("retraction_distances_when_cut", idx))),
                );
                config.set_key_value("long_retraction_when_cut", Box::new(ConfigOptionBool::with_value(self.m_config.bool_at("long_retractions_when_cut", idx))));
                gcode += &self.placeholder_parser_process("filament_start_gcode", &filament_start_gcode, extruder_id, Some(&config));
                check_add_eol(&mut gcode);
            }
            if self.m_config.flow_bool("enable_pressure_advance", filament, extruder_id) {
                let pressure_advance = self.m_config.flow_float("pressure_advance", filament, extruder_id);
                gcode += &self.m_writer.set_pressure_advance(pressure_advance);
                // Orca: Adaptive PA
                // Reset Adaptive PA processor last PA value
                if let Some(pa_processor) = &mut self.m_pa_processor {
                    pa_processor.reset_previous_pa(pressure_advance);
                }
            }

            gcode += &self.m_writer.toolchange(extruder_id);
            return gcode;
        }

        // BBS. Should be placed before retract.
        self.m_toolchange_count += 1;

        // prepend retraction on the current extruder
        let mut gcode = self.retract(true, false, LiftType::NormalLift, ExtrusionRole::None);

        // Always reset the extrusion path, even if the tool change retract is set to zero.
        self.m_wipe.reset_path();

        // BBS: insert skip object label before change filament while by object
        if by_object {
            self.m_writer.add_object_change_labels(&mut gcode);
        }

        if let Some(old_extruder_id) = self.m_writer.extruder().map(|extruder| extruder.id()) {
            // Process the custom filament_end_gcode. set_extruder() is only called if there is no wipe tower
            // so it should not be injected twice.
            let filament_end_gcode = self.m_config.string_at("filament_end_gcode", old_extruder_id as usize).to_string();
            if !filament_end_gcode.is_empty() {
                let config = self.filament_gcode_config(old_extruder_id);
                gcode += &self.placeholder_parser_process("filament_end_gcode", &filament_end_gcode, old_extruder_id, Some(&config));
                check_add_eol(&mut gcode);
            }
        }

        // If ooze prevention is enabled, park current extruder in the nearest
        // standby point and set it to the standby temperature.
        if self.m_ooze_prevention.enable && self.m_writer.extruder().is_some() {
            gcode += &self.ooze_prevention_pre_toolchange();
        }

        // BBS
        let temperature = |this: &Self, id: u32| {
            let key = if this.on_first_layer() { "nozzle_temperature_initial_layer" } else { "nozzle_temperature" };
            this.m_config.flow_int(key, filament, id)
        };
        let new_retract_length = self.m_config.flow_float("retraction_length", filament, extruder_id) as f32;
        let new_retract_length_toolchange = self.m_config.flow_float("retract_length_toolchange", filament, extruder_id) as f32;
        // BBS: if print_z == 0 use first layer temperature
        let new_filament_temp = if print_z.abs() < EPSILON {
            self.m_config.flow_int("nozzle_temperature_initial_layer", filament, extruder_id)
        } else {
            temperature(self, extruder_id)
        };

        let nozzle_pos = self.m_writer.get_position();
        let filament_diameter = self.m_config.float_at("filament_diameter", idx);
        let filament_area = (std::f64::consts::PI / 4.0 * filament_diameter.powi(2)) as f32;
        let e_feedrate = |this: &Self, id: u32| {
            let rate = (60.0 * this.m_config.flow_float("filament_max_volumetric_speed", filament, id) / filament_area as f64) as i32;
            if rate == 0 {
                100
            } else {
                rate
            }
        };
        // BBS: add handling for filament change in start gcode
        let mut previous_extruder_id = -1;
        let (mut old_retract_length, mut old_retract_length_toolchange, mut wipe_volume) = (0.0_f32, 0.0_f32, 0.0_f32);
        let (mut old_filament_temp, mut old_filament_e_feedrate) = (0, 200);
        if self.m_writer.extruder().is_some() || self.m_start_gcode_filament != -1 {
            let flush_matrix: Vec<f32> = self.m_config.floats("flush_volumes_matrix").iter().map(|&v| v as f32).collect();
            let number_of_extruders = ((flush_matrix.len() as f64).sqrt() + EPSILON) as usize;

            let previous = self.m_writer.extruder().map_or(self.m_start_gcode_filament as u32, |extruder| extruder.id());
            previous_extruder_id = previous as i32;
            old_retract_length = self.m_config.flow_float("retraction_length", filament, previous) as f32;
            old_retract_length_toolchange = self.m_config.flow_float("retract_length_toolchange", filament, previous) as f32;
            old_filament_temp = temperature(self, previous);
            // Orca: always calculate wipe volume and hence provide correct flush_length, so that MMU devices with
            // cutter and purge bin (e.g. ERCF_v2 with a filament cutter or Filametrix can take advantage of it)
            wipe_volume = flush_matrix.get(previous as usize * number_of_extruders + idx).copied().unwrap_or(0.0);
            wipe_volume = (wipe_volume as f64 * self.m_config.float("flush_multiplier")) as f32;

            old_filament_e_feedrate = e_feedrate(self, previous);
            // BBS: must clean m_start_gcode_filament
            self.m_start_gcode_filament = -1;
        }
        let wipe_length = wipe_volume / filament_area;
        let new_filament_e_feedrate = e_feedrate(self, extruder_id);

        let mut dyn_config = DynamicConfig::default();
        let travel_points = self.m_travel_points;
        let next_wipe = crate::pin_e8f1aa0!("GCODE").then_some(self.m_next_wipe);
        {
            let mut int = |key: &str, value: i32| dyn_config.set_key_value(key, Box::new(ConfigOptionInt::with_value(value)));
            int("previous_extruder", previous_extruder_id);
            int("next_extruder", extruder_id as i32);
            int("layer_num", self.m_layer_index);
            int("toolchange_count", self.m_toolchange_count as i32);
            // BBS: fan speed is useless placeholer now, but we don't remove it to avoid
            // slicing error in old change_filament_gcode in old 3MF
            int("fan_speed", 0);
            int("old_filament_temp", old_filament_temp);
            int("new_filament_temp", new_filament_temp);
            int("old_filament_e_feedrate", old_filament_e_feedrate);
            int("new_filament_e_feedrate", new_filament_e_feedrate);
        }
        dyn_config.set_key_value("relative_e_axis", Box::new(ConfigOptionBool::with_value(self.m_config.boolean("use_relative_e_distances"))));
        {
            let mut float = |key: &str, value: f64| dyn_config.set_key_value(key, Box::new(ConfigOptionFloat::with_value(value)));
            float("layer_z", print_z);
            float("max_layer_z", self.m_max_layer_z as f64);
            float("old_retract_length", old_retract_length as f64);
            float("new_retract_length", new_retract_length as f64);
            float("old_retract_length_toolchange", old_retract_length_toolchange as f64);
            float("new_retract_length_toolchange", new_retract_length_toolchange as f64);
            float("x_after_toolchange", nozzle_pos.x);
            float("y_after_toolchange", nozzle_pos.y);
            float("z_after_toolchange", nozzle_pos.z);
            float("first_flush_volume", (wipe_length / 2.0) as f64);
            float("second_flush_volume", (wipe_length / 2.0) as f64);
            for (i, point) in travel_points.iter().enumerate() {
                float(&format!("travel_point_{}_x", i + 1), point.x as f32 as f64);
                float(&format!("travel_point_{}_y", i + 1), point.y as f32 as f64);
            }
            // For Snapmaker Artisian
            if let Some(next_wipe) = next_wipe {
                float("next_wipe_x", next_wipe.x as f64);
                float("next_wipe_y", next_wipe.y as f64);
            }
            float("flush_length", wipe_length as f64);
            let flush_count = cpp_min(G_MAX_FLUSH_COUNT, (wipe_volume / G_PURGE_VOLUME_ONE_TIME).round() as i32);
            let flush_unit = wipe_length / flush_count as f32;
            for flush_idx in 0..G_MAX_FLUSH_COUNT {
                float(&format!("flush_length_{}", flush_idx + 1), if flush_idx < flush_count { flush_unit as f64 } else { 0.0 });
            }
        }

        // Process the custom change_filament_gcode.
        let change_filament_gcode = self.m_config.string("change_filament_gcode").to_string();
        let mut toolchange_gcode_parsed = String::new();
        // Orca: Ignore change_filament_gcode if is the first call for a tool change and manual_filament_change is enabled
        if !change_filament_gcode.is_empty() && !(self.m_config.boolean("manual_filament_change") && self.m_toolchange_count == 1) {
            dyn_config.set_key_value("toolchange_z", Box::new(ConfigOptionFloat::with_value(print_z)));

            toolchange_gcode_parsed = self.placeholder_parser_process("change_filament_gcode", &change_filament_gcode, extruder_id, Some(&dyn_config));
            check_add_eol(&mut toolchange_gcode_parsed);
            gcode += &toolchange_gcode_parsed;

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

        // We inform the writer about what is happening, but we may not use the resulting gcode.
        let toolchange_command = self.m_writer.toolchange(extruder_id);
        if !custom_gcode_changes_tool(&toolchange_gcode_parsed, &self.m_writer.toolchange_prefix(), extruder_id) {
            gcode += &toolchange_command;
        } else {
            // user provided his own toolchange gcode, no need to do anything
        }

        // Set the temperature if the wipe tower didn't (not needed for non-single extruder MM)
        if single_extruder_multi_material && !self.m_config.boolean("enable_prime_tower") {
            let key = if self.m_layer_index <= 0 { "nozzle_temperature_initial_layer" } else { "nozzle_temperature" };
            let temp = self.m_config.flow_int(key, filament, extruder_id);
            gcode += &self.m_writer.set_temperature(temp as u32, false, -1);
        }

        let parser = &mut self.m_placeholder_parser_integration.parser;
        parser.set("current_extruder", extruder_id);
        parser.set("retraction_distance_when_cut", self.m_config.float_at("retraction_distances_when_cut", idx));
        parser.set("long_retraction_when_cut", self.m_config.bool_at("long_retractions_when_cut", idx));

        // Append the filament start G-code.
        let filament_start_gcode = self.m_config.string_at("filament_start_gcode", idx).to_string();
        if !filament_start_gcode.is_empty() {
            // Process the filament_start_gcode for the new filament.
            let config = self.filament_gcode_config(extruder_id);
            gcode += &self.placeholder_parser_process("filament_start_gcode", &filament_start_gcode, extruder_id, Some(&config));
            check_add_eol(&mut gcode);
        }
        // Set the new extruder to the operating temperature.
        if self.m_ooze_prevention.enable {
            gcode += &self.ooze_prevention_post_toolchange();
        }

        if self.m_config.flow_bool("enable_pressure_advance", filament, extruder_id) {
            let pressure_advance = self.m_config.flow_float("pressure_advance", filament, extruder_id);
            gcode += &self.m_writer.set_pressure_advance(pressure_advance);
        }
        // Orca: tool changer or IDEX's firmware may change Z position, so we set it to unknown/undefined
        self.m_last_pos_defined = false;

        gcode
    }

    /// BBS: check whether custom gcode changes the z position. Update if changed
    pub(super) fn update_z_from_gcode(&mut self, gcode: &str) {
        if let Some(z) = libslic3r::gcode::g_code_processor::get_last_z_from_gcode(gcode) {
            let mut pos = self.m_writer.get_position();
            pos.z = z;
            self.m_writer.set_position(pos);
        }
    }

    /// Whether `set_object_info` numbers the objects and their copies: it is called to exclude objects only and writes nothing for
    /// a printer of Bambu Lab or a firmware that cannot do it.
    ///
    /// FIDELITY-NOTE: without it the C++ writes members that never got a value into the comments of the objects. Here they are 0.
    pub(super) fn has_object_info(&self) -> bool {
        let gflavor = gcode_flavor(self.print.config());
        let known = matches!(gflavor, GCodeFlavor::GcfKlipper | GCodeFlavor::GcfMarlinLegacy | GCodeFlavor::GcfMarlinFirmware | GCodeFlavor::GcfRepRapFirmware);
        self.m_enable_exclude_object && !self.print.is_bbl_printer() && known
    }

    /// GCode.cpp:9358-9408. this function iterator PrintObject and assign a seqential id to each object.
    /// this id is used to generate unique object id for each object.
    pub(super) fn set_object_info(&self) -> String {
        let mut gcode = String::new();
        if !self.has_object_info() {
            return gcode;
        }
        let print = self.print;
        let gflavor = gcode_flavor(print.config());
        // Orca: check if we are in pa calib mode
        if self.calib_mode() == CalibMode::PALine {
            let mut bbox_bed = BoundingBoxf::new_from_points_slice(print.config().points("printable_area"));
            bbox_bed.offset(-25.0);
            let (min, max) = (bbox_bed.min, bbox_bed.max);
            // The corners are whole numbers, as `Point` holds them.
            let corner = |x: f64, y: f64| format!("[{},{}]", ostream_double(x.round()), ostream_double(y.round()));
            let first = corner(min.x, min.y);
            let polygon = [first.clone(), corner(max.x, min.y), corner(max.x, max.y), corner(min.x, max.y), first].join(",");
            return format!("EXCLUDE_OBJECT_DEFINE NAME=Orca-PA-Calibration-Test CENTER=0,0 POLYGON=[{polygon}]\n");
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
                    polygon_to_string(&inst.get_convex_hull_2d(), print)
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

    /// GCode.cpp:9418-9425. convert a model-space scaled point into G-code coordinates
    pub fn gcode_to_point(&self, point: Vec2d) -> Point {
        let mut pt = Vec2d::new(point.x - self.m_origin.x, point.y - self.m_origin.y);
        if let Some(extruder) = self.m_writer.extruder() {
            // This function may be called at the very start from toolchange G-code when the extruder is not assigned yet.
            let offset = self.m_config.point_at("extruder_offset", extruder.id() as usize);
            pt = Vec2d::new(pt.x + offset.x, pt.y + offset.y);
        }
        // Point.hpp `scaled<coord_t>(pt)`: the quotient is truncated
        Point::new((pt.x / scaling_factor()) as i64, (pt.y / scaling_factor()) as i64)
    }

    /// GCode.cpp:9427-9431
    pub fn point_to_gcode_quantized(&self, point: Point) -> Vec2d {
        let p = self.point_to_gcode(point);
        Vec2d::new(crate::g_code_writer::quantize_xyzf(p.x), crate::g_code_writer::quantize_xyzf(p.y))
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
