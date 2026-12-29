//! `WipeTowerIntegration::append_tcr` (GCode.cpp:1102-1681): a tool change on the prime tower of Bambu Lab's printers (type 1).

use super::super::nozzle_placeholders::{hotend_id_for_gcode_placeholder, nozzle_id_for_gcode_placeholder};
use super::super::travel::{check_add_eol, custom_gcode_changes_tool, set_flush_length_keys};
use super::super::{ExportResult, GCode, Thrown};
use super::{
    for_each_line, generate_path_to_wipe_tower, get_last_position_from_gcode, moved_line, take_position, unscale, Rotation2Df, WipeTowerIntegration,
};
use crate::extruder::cpp_max;
use crate::g_code_writer::{is_approx, LiftType};
use crate::gcode::pellet_g_code::filament_change;
use crate::gcode::wipe_tower::{ToolChangeResult, Vec2f};
use crate::print_config::get_extruder_index;
use libslic3r::bounding_box::BoundingBox;
use libslic3r::config::{
    ConfigOptionBool, ConfigOptionFloat, ConfigOptionFloats, ConfigOptionInt, ConfigOptionInts, ConfigOptionString, DynamicConfig,
};
use libslic3r::extrusion_entity::ExtrusionRole;
use libslic3r::geometry::{get_extents_polygons, Point, Vec2d};
use libslic3r::libslic3r::EPSILON;
use libslic3r::print_config::enums::ZHopType;
use libslic3r_snapmaker::config_access::ConfigAccess;

/// GCode.cpp:208
const G_MIN_PURGE_VOLUME: f32 = 100.;

/// GCode.cpp:605-653 `transform_gcode`: the G1 moves of the G-code of a nozzle change at their place on the bed.
fn transform_gcode(gcode: &str, mut pos: Vec2f, translation: Vec2f, angle: f32) -> String {
    let rotation = Rotation2Df::new(angle);
    let mut old_pos = Vec2f::new(-1000.1, -1000.1);
    let mut gcode_out = String::new();
    for_each_line(gcode, |line| {
        if line.starts_with("G1 ") {
            let moved = take_position(std::mem::take(line), &mut pos);
            let transformed_pos = rotation.rotate(pos) + translation;
            // A move to where the head is keeps its position in the tower's own frame, as in the C++.
            *line = if transformed_pos != old_pos || moved.never_skip {
                moved_line("G1 ", &moved, transformed_pos, &mut old_pos, Vec2f::new(0., 0.))
            } else {
                moved.line
            };
        }
        gcode_out += line;
        gcode_out.push('\n');
    });
    gcode_out
}

/// GCode.cpp:655-665
fn get_wipe_avoid_pos_x(wt_min: Vec2f, wt_max: Vec2f, offset: f32) -> f32 {
    let (left, right) = (100., 250.);
    let default_value = 110.;
    [wt_max.x + offset, wt_min.x - offset].into_iter().find(|&x| x > left && x < right).unwrap_or(default_value)
}

/// The filaments and the extruders of a filament change. The old ones are -1 without a filament.
struct FilamentChange {
    old_filament_id: i32,
    old_extruder_id: i32,
    new_filament_id: i32,
    new_extruder_id: i32,
}

impl WipeTowerIntegration<'_> {
    /// The lambda `transform_wt_pt` (GCode.cpp:1122-1126)
    fn transform_wt_pt(&self, pt: Vec2f) -> Vec2f {
        Rotation2Df::new(self.rotation()).rotate(pt) + (self.m_wipe_tower_pos + self.m_data.rib_offset)
    }

    /// The keys of `filament_end_gcode` (1191-1200) and of `filament_start_gcode` (1612-1621).
    fn filament_gcode_config(&self, gcodegen: &GCode<'_>, tcr: &ToolChangeResult, filament_id: i32, extruder_id: i32) -> DynamicConfig {
        let mut config = DynamicConfig::default();
        let nozzle_id = nozzle_id_for_gcode_placeholder(gcodegen.print, filament_id, extruder_id, self.m_layer_idx);
        for (key, value) in
            [("filament_extruder_id", filament_id), ("current_filament_id", filament_id), ("current_nozzle_id", nozzle_id), ("layer_num", gcodegen.m_layer_index)]
        {
            config.set_key_value(key, Box::new(ConfigOptionInt::with_value(value)));
        }
        gcodegen.set_nozzle_table_keys(&mut config);
        for (key, value) in [("layer_z", tcr.print_z), ("max_layer_z", gcodegen.m_max_layer_z)] {
            config.set_key_value(key, Box::new(ConfigOptionFloat::with_value(value as f64)));
        }
        config
    }

    /// GCode.cpp:1353-1364. Position where the nozzle waits to heat, just outside the wipe tower. Clamp X to the region every
    /// extruder can reach (shared printable polygon).
    fn tool_change_wait_pos(&self, gcodegen: &GCode<'_>, tool_change_start_pos: Vec2f) -> Vec2f {
        let mut stop_pos = tool_change_start_pos;
        let mut bbx = self.m_data.bbx;
        let offset = self.m_wipe_tower_pos + self.m_data.rib_offset;
        bbx.translate(offset.x as f64, offset.y as f64);
        stop_pos.x += if (stop_pos.x as f64) < bbx.center().x { -2. } else { 2. };
        let printer_bbx = get_extents_polygons(&gcodegen.print.get_extruder_shared_printable_polygon());
        let (min_x, max_x) = (unscale(printer_bbx.min).x, unscale(printer_bbx.max).x);
        if (stop_pos.x as f64) < min_x {
            stop_pos.x = min_x as f32;
        }
        if stop_pos.x as f64 > max_x {
            stop_pos.x = max_x as f32;
        }
        stop_pos
    }

    /// GCode.cpp:1272-1473: the keys of `change_filament_gcode`.
    fn change_filament_config(
        &self, gcodegen: &GCode<'_>, tcr: &ToolChangeResult, change: &FilamentChange, z: f64, tool_change_start_pos: Vec2f, wipe_avoid_perimeter: bool,
    ) -> ExportResult<DynamicConfig> {
        let &FilamentChange { old_filament_id, old_extruder_id, new_filament_id, new_extruder_id } = change;
        let print = gcodegen.print;
        let full_config = &gcodegen.m_config;
        let mut config = DynamicConfig::default();
        let new_filament = new_filament_id as usize;

        // Per-variant filament arrays can hold one column per variant a filament uses
        // under a per-layer nozzle grouping; resolve the column instead of the raw id.
        // The old filament resolves at the current layer, which is safe because the
        // per-layer maps are gap-filled carry-forward.
        let old_fi = (old_filament_id != -1).then(|| gcodegen.get_filament_config_index(old_filament_id));
        let new_fi = gcodegen.get_filament_config_index(new_filament_id);

        let temperature = |fi: usize| {
            let key = if gcodegen.on_first_layer() { "nozzle_temperature_initial_layer" } else { "nozzle_temperature" };
            full_config.int_at(key, fi)
        };
        let old_filament_temp = old_fi.map_or(210, temperature);
        let mut new_filament_temp = temperature(new_fi);
        let mut interface_temp = full_config.int_at("filament_tower_interface_print_temp", new_filament);
        if interface_temp == -1 {
            interface_temp = full_config.int_at("nozzle_temperature_range_high", new_fi);
        }
        let is_interface = full_config.boolean("enable_tower_interface_features") && tcr.is_contact;
        if is_interface {
            new_filament_temp = interface_temp;
        }

        let purge_volume = if (tcr.purge_volume as f64) < EPSILON { 0. } else { cpp_max(tcr.purge_volume, G_MIN_PURGE_VOLUME) };
        let filament_area = gcodegen.filament_area(new_filament);
        let purge_length = purge_volume / filament_area;

        {
            let mut int = |key: &str, value: i32| config.set_key_value(key, Box::new(ConfigOptionInt::with_value(value)));
            // The next hotend is of the extruder at the current layer, where the others are of `new_extruder_id`.
            let next_hotend_extruder = gcodegen.get_extruder_id(new_filament_id as u32) as i32;
            int("previous_extruder", old_filament_id);
            int("next_extruder", new_filament_id);
            int("current_hotend", hotend_id_for_gcode_placeholder(print, old_filament_id, old_extruder_id, self.m_layer_idx));
            int("next_hotend", hotend_id_for_gcode_placeholder(print, new_filament_id, next_hotend_extruder, self.m_layer_idx));
            int("current_nozzle_id", nozzle_id_for_gcode_placeholder(print, old_filament_id, old_extruder_id, self.m_layer_idx));
            int("next_nozzle_id", nozzle_id_for_gcode_placeholder(print, new_filament_id, new_extruder_id, self.m_layer_idx));
            int("current_filament_id", old_filament_id);
            int("next_filament_id", new_filament_id);
            int("layer_num", gcodegen.m_layer_index);
            int("toolchange_count", gcodegen.m_toolchange_count as i32 + 1);
            // BBS: fan speed is useless placeholer now, but we don't remove it to avoid
            // slicing error in old change_filament_gcode in old 3MF
            int("fan_speed", 0);
            int("old_filament_temp", old_filament_temp);
            int("new_filament_temp", new_filament_temp);
            int("old_filament_e_feedrate", old_fi.map_or(200, |fi| gcodegen.filament_e_feedrate(fi, filament_area)));
            int("new_filament_e_feedrate", gcodegen.filament_e_feedrate(new_fi, filament_area));
            int("filament_tower_interface_print_temp", interface_temp);
        }
        {
            let mut float = |key: &str, value: f64| config.set_key_value(key, Box::new(ConfigOptionFloat::with_value(value)));
            // `(old_filament_id != -1) ? option : 0`, as a float
            let old = |key: &str| old_fi.map_or(0., |fi| full_config.float_at(key, fi) as f32 as f64);
            let new = |key: &str| full_config.float_at(key, new_fi) as f32 as f64;
            float("layer_z", tcr.print_z as f64);
            float("toolchange_z", z);
            // set volumetric speed of outer wall ,ignore per obejct,just use default setting
            let new_extruder = gcodegen.get_extruder_id(new_filament_id as u32);
            float("outer_wall_volumetric_speed", gcodegen.get_outer_wall_volumetric_speed(new_filament, new_fi, new_extruder)? as f64);
            // Bambu Studio's names for the wait position, used by its profiles, are those of the center.
            let stop_pos = self.tool_change_wait_pos(gcodegen, tool_change_start_pos);
            for name in ["wipe_tower_wait_pos", "wipe_tower_center_pos"] {
                float(&format!("{name}_x"), stop_pos.x as f64);
                float(&format!("{name}_y"), stop_pos.y as f64);
            }
            float("max_layer_z", gcodegen.m_max_layer_z as f64);
            float("old_retract_length", old("retraction_length"));
            float("new_retract_length", new("retraction_length"));
            // Expose the old filament's nozzle-change retract length (filament_retract_length_nc; nil/-1 -> 0).
            float("filament_retract_length_nc", old("filament_retract_length_nc"));
            float("old_retract_length_toolchange", old("retract_length_toolchange"));
            float("new_retract_length_toolchange", new("retract_length_toolchange"));
            // Current parked-retract length of the incoming filament's extruder.
            float("new_extruder_retracted_length", gcodegen.m_writer.get_extruder_retracted_length(new_filament_id));
            float("x_after_toolchange", tool_change_start_pos.x as f64);
            float("y_after_toolchange", tool_change_start_pos.y as f64);
            float("z_after_toolchange", gcodegen.m_writer.get_position().z);
            let corner = |p: Vec2d| self.transform_wt_pt(Vec2f::new(p.x as f32, p.y as f32));
            float("wipe_avoid_pos_x", get_wipe_avoid_pos_x(corner(self.m_data.bbx.min), corner(self.m_data.bbx.max), 3.) as f64);
            float("filament_tower_interface_purge_volume", full_config.float_at("filament_tower_interface_purge_volume", new_filament));
        }
        for (key, value) in [
            ("wipe_tower_wait_pos_valid", true),
            ("wipe_tower_center_pos_valid", true),
            ("relative_e_axis", full_config.boolean("use_relative_e_distances")),
            ("wipe_avoid_perimeter", wipe_avoid_perimeter),
            ("is_prime_tower_interface", tcr.is_contact),
        ] {
            config.set_key_value(key, Box::new(ConfigOptionBool::with_value(value)));
        }
        gcodegen.set_extruder_variant_keys(&mut config, old_extruder_id, new_extruder_id);
        gcodegen.set_nozzle_table_keys(&mut config);
        gcodegen.set_travel_point_keys(&mut config);
        set_flush_length_keys(&mut config, purge_volume, purge_length);

        let columns = gcodegen.columns_of_filaments();
        if is_interface {
            // Rebuild in filament order: the config arrays may carry per-variant columns,
            // while these placeholder vectors are consumed indexed by filament id.
            for (key, option) in [("temperature", "nozzle_temperature"), ("first_layer_temperature", "nozzle_temperature_initial_layer")] {
                let mut temps: Vec<i32> = columns.iter().map(|&fi| full_config.int_at(option, fi)).collect();
                if let Some(temp) = temps.get_mut(new_filament) {
                    *temp = interface_temp;
                }
                config.set_key_value(key, Box::new(ConfigOptionInts::from_values(temps)));
            }
        }
        let (flush_v_speed, flush_temps) = gcodegen.flush_speeds_and_temperatures(&columns);
        let no_cooling = tcr.is_contact || gcodegen.m_layer_index == 0;
        let cooling = |&fi: &usize| if no_cooling { 0. } else { full_config.float_at("filament_cooling_before_tower", fi) };
        config.set_key_value("flush_volumetric_speeds", Box::new(ConfigOptionFloats::from_values(flush_v_speed)));
        config.set_key_value("flush_temperatures", Box::new(ConfigOptionInts::from_values(flush_temps)));
        config.set_key_value("filament_cooling_before_tower", Box::new(ConfigOptionFloats::from_values(columns.iter().map(cooling).collect())));
        Ok(config)
    }

    /// GCode.cpp:1102-1681. `z` is -1 to print at the current height.
    pub(super) fn append_tcr(&self, gcodegen: &mut GCode<'_>, tcr: &ToolChangeResult, new_filament_id: i32, z: f64) -> ExportResult<String> {
        if new_filament_id != -1 && new_filament_id != tcr.new_tool {
            return Err(Thrown::invalid_argument("Error: WipeTowerIntegration::append_tcr was asked to do a toolchange it didn't expect.".to_string()));
        }
        let print = gcodegen.print;
        let position_before_toolchange = gcodegen.capture_toolchange_position();
        let new_filament = new_filament_id as u32;
        let new_extruder_id = get_extruder_index(print.config(), new_filament) as i32;

        let nozzle_change = &tcr.nozzle_change_result;
        let is_nozzle_change = !nozzle_change.gcode.is_empty() && gcodegen.m_config.floats("nozzle_diameter").len() > 1;

        let mut gcode = String::new();

        // Toolchangeresult.gcode assumes the wipe tower corner is at the origin (except for priming lines)
        // We want to rotate and shift all extrusions (gcode postprocessing) and starting and ending position
        let in_place = |pt: Vec2f| if tcr.priming { pt } else { self.transform_wt_pt(pt) };
        let start_pos = in_place(tcr.start_pos);
        let end_pos = in_place(tcr.end_pos);
        let tool_change_start_pos = in_place(if tcr.is_tool_change { tcr.tool_change_start_pos } else { tcr.start_pos });

        let tower_pos = if tcr.priming { Vec2f::new(0., 0.) } else { self.m_wipe_tower_pos };
        let wipe_tower_offset = tower_pos + self.m_data.rib_offset;
        let wipe_tower_rotation = if tcr.priming { 0. } else { self.rotation() };

        let tcr_rotated_gcode = self.post_process_wipe_tower_moves(tcr, wipe_tower_offset, wipe_tower_rotation);

        // BBS: add partplate logic
        let plate_origin_2d = self.plate_origin_2d();

        // BBS: toolchange gcode will move to start_pos,
        // so only perform movement when printing sparse partition to support upper layer.
        // start_pos is the position in plate coordinate.
        if !tcr.priming && tcr.is_finish_first {
            // Move over the wipe tower.
            gcode += &gcodegen.retract_default();
            gcodegen.m_avoid_crossing_perimeters.use_external_mp_once();
            let start = gcodegen.wipe_tower_point_to_object_point(start_pos + plate_origin_2d);
            gcode += &gcodegen.travel_to(start, ExtrusionRole::Mixed, "Travel to a Wipe Tower", None);
            gcode += &gcodegen.unretract(0.);
        }

        let current_z = gcodegen.m_writer.get_position().z;
        let z = if z == -1. { current_z } else { z }; // in case no specific z was provided, print at current_z pos

        // Orca: wipe_tower_no_sparse_layers crash guard. With sparse layers skipped the tower is
        // compacted far below the object, so descending to it is only safe once the nozzle is parked
        // over the tower - which is what the is_finish_first travel above does. Otherwise the nozzle
        // is still over the model and this descent would drive it into the print, so defer it to the
        // re-descents below, which run after the travel to the tower.
        // A layer joined to the tower layer below descends to it the same way, by less than a layer.
        let joined_below_layer = self.m_layer_joined && !tcr.priming && current_z - z > EPSILON;
        let defer_compacted_descend =
            (self.m_sparse_layers_skipped || joined_below_layer) && !tcr.priming && !tcr.is_finish_first && current_z - z > EPSILON;
        if !is_approx(z, current_z) && !defer_compacted_descend {
            gcode += &gcodegen.travel_to_tower_z(z, "Travel down to the last wipe tower layer.");
        }
        // Tower compacted below the object, so any extrusion emitted without an explicit z has to be
        // pulled back down to it first.
        let compacted_below_object = (self.m_sparse_layers_skipped && z >= 0. && tcr.print_z as f64 - z > EPSILON) || joined_below_layer;

        // Process the end filament gcode.
        let mut add_change_filament_624 = false;
        let mut end_filament_gcode_str = String::new();
        // The C++ reads the lift of the active filament without asking for one.
        let (old_filament, old_extruder_id) =
            gcodegen.m_writer.filament().map(|filament| (filament.id(), filament.extruder_id())).ok_or("a prime tower of type 1 changes the filament before one is loaded")?;
        // Process the custom filament_end_gcode in case of single_extruder_multi_material.
        let filament_end_gcode = gcodegen.m_config.string_at("filament_end_gcode", old_filament as usize).to_string();
        if !filament_end_gcode.is_empty() {
            let config = self.filament_gcode_config(gcodegen, tcr, old_filament as i32, old_extruder_id as i32);
            if !gcodegen.m_filament_instances_code.is_empty() {
                end_filament_gcode_str += &format!("M624 {}\n", std::mem::take(&mut gcodegen.m_filament_instances_code));
                add_change_filament_624 = true;
            }
            end_filament_gcode_str += &gcodegen.placeholder_parser_process("filament_end_gcode", &filament_end_gcode, old_filament, Some(&config));
            check_add_eol(&mut end_filament_gcode_str);
        }

        let z_hope_type = gcodegen.m_config.int_at("z_hop_types", gcodegen.get_filament_config_index(old_filament as i32));
        let lifts_in_a_spiral = [ZHopType::ZhtAuto, ZHopType::ZhtSpiral, ZHopType::ZhtSlope].iter().any(|&hop| hop as i32 == z_hope_type);
        let auto_lift_type = if lifts_in_a_spiral { LiftType::SpiralLift } else { LiftType::NormalLift };

        // BBS: should be placed before toolchange parsing
        let mut toolchange_retract_str = gcodegen.retract(tcr.is_tool_change && !is_nozzle_change, false, auto_lift_type, true, ExtrusionRole::None);
        check_add_eol(&mut toolchange_retract_str);

        //BBS: if needed, write the gcode_label_objects_end then priming tower, if the retract, didn't did it.
        let mut object_end_label_temp = String::new();
        gcodegen.m_writer.add_object_end_labels(&mut object_end_label_temp);

        // Process the custom change_filament_gcode. If it is empty, provide a simple Tn command to change the filament.
        // Otherwise, leave control to the user completely.
        let change_filament_gcode = gcodegen.m_config.string("change_filament_gcode").to_string();

        let is_used_travel_avoid_perimeter =
            gcodegen.m_config.boolean("prime_tower_skip_points") && !(is_nozzle_change && !nozzle_change.is_extruder_change);

        // add nozzle change gcode into change filament gcode
        if is_nozzle_change {
            // move to start_pos before nozzle change
            // Orca: travel_to() lifts to the object layer height to clear the print. That lift is
            // needed when arriving from the model, but is a wasted full-height Z bounce when the
            // nozzle already sits on the compacted tower, so travel at the compacted z instead.
            let compact_intower_nc_travel = compacted_below_object && tcr.print_z as f64 - gcodegen.m_writer.get_position().z > EPSILON;
            let start = gcodegen.wipe_tower_point_to_object_point(self.transform_wt_pt(nozzle_change.start_pos) + plate_origin_2d);
            let mut nozzle_change_gcode_trans =
                gcodegen.travel_to(start, ExtrusionRole::Mixed, "Move to nozzle change start pos", compact_intower_nc_travel.then_some(z));
            check_add_eol(&mut nozzle_change_gcode_trans);
            // The nozzle-change wipe below carries no explicit z, so it would extrude at the object
            // layer height and float above the compacted tower. Descend unless the travel stayed down.
            if !compact_intower_nc_travel && compacted_below_object {
                nozzle_change_gcode_trans += &gcodegen.descend_to_compacted_tower(z);
            }
            nozzle_change_gcode_trans += &gcodegen.unretract(0.);
            nozzle_change_gcode_trans += &transform_gcode(&nozzle_change.gcode, nozzle_change.start_pos, wipe_tower_offset, wipe_tower_rotation);
            let end = gcodegen.wipe_tower_point_to_object_point(self.transform_wt_pt(nozzle_change.end_pos) + plate_origin_2d);
            gcodegen.set_last_pos(end);
            gcodegen.m_wipe.reset_path();
            for &wipe_pt in &nozzle_change.wipe_path {
                let point = gcodegen.wipe_tower_point_to_object_point(self.transform_wt_pt(wipe_pt) + plate_origin_2d);
                gcodegen.m_wipe.path.points.push(point);
            }
            nozzle_change_gcode_trans += &gcodegen.retract(tcr.is_tool_change, false, auto_lift_type, true, ExtrusionRole::None);
            end_filament_gcode_str = nozzle_change_gcode_trans + &end_filament_gcode_str;
        }

        end_filament_gcode_str = toolchange_retract_str + &object_end_label_temp + &end_filament_gcode_str;

        // Lift to the layer Z so the toolchange can't hit taller printed parts. Only a custom macro or
        // a switch to another physical extruder (whose firmware Tn may dock) can travel. The
        // compacted_below_object descent below brings Z back down once over the tower.
        let tool_may_travel = !change_filament_gcode.is_empty() || old_extruder_id as i32 != new_extruder_id;
        let mut restore_layer_z_str = String::new();
        if compacted_below_object && tool_may_travel && gcodegen.m_writer.get_position().z < current_z - EPSILON {
            restore_layer_z_str += &gcodegen.m_writer.travel_to_z(current_z, "Restore layer Z before toolchange", false);
            check_add_eol(&mut restore_layer_z_str);
        }

        let mut toolchange_gcode_str = String::new();
        // travel need be after the filament changed to get the correct "m_curr_extruder_id"
        let need_travel_after_change_filament_gcode = !change_filament_gcode.is_empty();
        if need_travel_after_change_filament_gcode {
            let change = FilamentChange { old_filament_id: old_filament as i32, old_extruder_id: old_extruder_id as i32, new_filament_id, new_extruder_id };
            let config = self.change_filament_config(gcodegen, tcr, &change, z, tool_change_start_pos, is_used_travel_avoid_perimeter)?;
            toolchange_gcode_str = gcodegen.placeholder_parser_process("change_filament_gcode", &change_filament_gcode, new_filament, Some(&config));
            check_add_eol(&mut toolchange_gcode_str);
            // Type1 wipe tower path (every BBL printer): bracket the same way set_extruder() does,
            // so FanMover doesn't split a G1 inside this custom gcode either.
            toolchange_gcode_str = gcodegen.wrap_custom_gcode_for_fan_mover(&toolchange_gcode_str);

            //BBS: current position and fan_speed is unclear after interting change_filament_gcode
            check_add_eol(&mut toolchange_gcode_str);
            toolchange_gcode_str += ";_FORCE_RESUME_FAN_SPEED\n";
            gcodegen.m_writer.set_current_position_clear(false);
            // BBS: check whether custom gcode changes the z position. Update if changed
            gcodegen.update_z_from_gcode(&toolchange_gcode_str);
        }

        // The last position tracked for the head before the change G-code, in the coordinates the G-code is
        // written in. A wall the tower prints first is not tracked, so then it is where that wall started.
        // Taken while the old filament is still the active one, as its extruder offset is part of it.
        let plate_origin = Vec2d::new(plate_origin_2d.x as f64, plate_origin_2d.y as f64);
        let position_before_change_gcode = gcodegen.point_to_gcode(gcodegen.last_pos()) - plate_origin;

        let mut toolchange_command = String::new();
        if tcr.priming || (new_filament_id >= 0 && gcodegen.m_writer.need_toolchange(new_filament)) {
            // Orca: null-safe, layer-aware nozzle lookup
            let nozzle_id = nozzle_id_for_gcode_placeholder(print, new_filament_id, new_extruder_id, self.m_layer_idx);
            toolchange_command = gcodegen.m_writer.toolchange(new_filament, nozzle_id);
        }
        if !custom_gcode_changes_tool(&toolchange_gcode_str, &gcodegen.m_writer.toolchange_prefix(), new_filament) {
            toolchange_gcode_str += &toolchange_command;
        } else {
            // We have informed the m_writer about the current extruder_id, we can ignore the generated G-code.
        }
        if !toolchange_command.is_empty() {
            let pellet = filament_change(&gcodegen.m_config, new_filament, gcodegen.m_layer_index <= 0);
            if !pellet.is_empty() {
                check_add_eol(&mut toolchange_gcode_str);
                toolchange_gcode_str += &pellet;
            }
        }

        // The change G-code may move the carriage even when the incoming
        // filament uses the same physical nozzle (the common AMS case).
        // Synchronize before planning the tower-entry travel so exclusion
        // avoidance starts from the emitted position, not the stale one.
        gcodegen.synchronize_toolchange_position(position_before_toolchange, &toolchange_gcode_str);

        let start_wipe_pos = gcodegen.wipe_tower_point_to_object_point(tool_change_start_pos + plate_origin_2d);
        let move_to = |gcodegen: &mut GCode<'_>, point: Point| {
            let mut travel = gcodegen.travel_to(point, ExtrusionRole::Mixed, "Move to start pos", None);
            check_add_eol(&mut travel);
            travel
        };
        let mut wipe_next_start_point_str = String::new();
        if need_travel_after_change_filament_gcode && is_used_travel_avoid_perimeter {
            // BBS:change travel_path
            // An axis the change G-code does not name in a G0 to G3 move is taken to be where it was.
            let mut gcode_last_pos = Vec2f::new(position_before_change_gcode.x as f32, position_before_change_gcode.y as f32);
            get_last_position_from_gcode(&toolchange_gcode_str, &mut gcode_last_pos);
            let gcode_last_pos2d_object = gcodegen.gcode_to_point(Vec2d::new(gcode_last_pos.x as f64, gcode_last_pos.y as f64) + plate_origin);
            // set avoid_bbx
            let avoid_points = self.tower_polygon(gcodegen, self.m_data.bbx.min, self.m_data.bbx.max, |pt| self.transform_wt_pt(pt)).points;
            let avoid_bbx = BoundingBox::new_from_points_slice(&avoid_points);
            let bed = self.shared_printable_area(gcodegen);
            let mut travel_polyline = generate_path_to_wipe_tower(gcode_last_pos2d_object, start_wipe_pos, &avoid_bbx, &bed);
            let last = travel_polyline.pop();
            for point in travel_polyline {
                toolchange_gcode_str += &move_to(gcodegen, point);
            }
            if let Some(point) = last {
                wipe_next_start_point_str = move_to(gcodegen, point);
            }
            gcodegen.set_last_pos(start_wipe_pos);
        } else if need_travel_after_change_filament_gcode || (joined_below_layer && !is_nozzle_change) {
            // move to start_pos for wiping after toolchange
            // A joined layer descends to the tower layer below it. With no macro and no nozzle change
            // nothing has moved the head off the part yet, so travel over the tower before that descent.
            wipe_next_start_point_str = move_to(gcodegen, start_wipe_pos);
        }

        // do unretract after setting current extruder_id
        // BBS pattern: the wipe tower shifts the toolchange start position outward for the
        // tower-interface (contact) pre-extrusion and for the PETG-with-filament-switcher case;
        // the pre-extrusion material itself is laid down here as extra unretract on the approach.
        let new_tool = tcr.new_tool as usize;
        let has_filament_switcher = print.has_filament_switcher();
        let extra_unretract = if tcr.is_contact && gcodegen.m_config.boolean("enable_tower_interface_features") {
            gcodegen.m_config.float_at("filament_tower_interface_pre_extrusion_length", new_tool) as f32
        } else if has_filament_switcher && gcodegen.m_config.string_at("filament_type", new_tool) == "PETG" {
            2.
        } else {
            0.
        };
        let mut toolchange_unretract_str = gcodegen.unretract(cpp_max(0., extra_unretract));
        check_add_eol(&mut toolchange_unretract_str);

        gcodegen.set_current_tool_placeholders(new_filament, new_extruder_id, self.m_layer_idx);
        gcodegen.set_cut_placeholders(gcodegen.get_filament_config_index(new_filament_id));

        // Process the start filament gcode.
        let mut start_filament_gcode_str = String::new();
        let filament_start_gcode = gcodegen.m_config.string_at("filament_start_gcode", new_filament as usize).to_string();
        if !filament_start_gcode.is_empty() {
            // Process the filament_start_gcode for the active filament only.
            let config = self.filament_gcode_config(gcodegen, tcr, new_filament_id, new_extruder_id);
            start_filament_gcode_str = gcodegen.placeholder_parser_process("filament_start_gcode", &filament_start_gcode, new_filament, Some(&config));
            if add_change_filament_624 {
                start_filament_gcode_str += "M625\n";
            }
            check_add_eol(&mut start_filament_gcode_str);
        }

        start_filament_gcode_str += &wipe_next_start_point_str;
        start_filament_gcode_str += &toolchange_unretract_str;

        // Orca: the custom change_filament_gcode lifts to the object layer height and the unretract
        // de-hops back to it, so every tower extrusion emitted after it (purge moves, and the wall
        // when it prints after the toolchange) would float above the compacted tower. Descend first.
        if compacted_below_object {
            start_filament_gcode_str += &gcodegen.descend_to_compacted_tower(z);
        }

        // Insert the end filament, toolchange, and start filament gcode into the generated gcode.
        let mut config = DynamicConfig::default();
        for (key, value) in [
            ("filament_end_gcode", end_filament_gcode_str),
            ("restore_layer_z_before_toolchange", restore_layer_z_str),
            ("change_filament_gcode", toolchange_gcode_str),
            ("filament_start_gcode", start_filament_gcode_str),
        ] {
            config.set_key_value(key, Box::new(ConfigOptionString::with_value(value)));
        }
        let tcr_gcode = gcodegen.process_tcr_gcode(&tcr_rotated_gcode, new_filament, &config);
        gcode += &self.tower_height_tag(gcodegen, tcr, &tcr_gcode);
        gcode += &tcr_gcode;
        // Count the toolchange only when the emitted block really changed the tool —
        // tower visits without a filament change must not advance the ordinal.
        if custom_gcode_changes_tool(&tcr_gcode, &gcodegen.m_writer.toolchange_prefix(), new_filament) {
            gcodegen.m_toolchange_count += 1;
        }

        // SoftFever: set new PA for new filament
        gcode += &gcodegen.set_filament_pressure_advance(new_filament);

        // A phony move to the end position at the wipe tower.
        let end = end_pos + plate_origin_2d;
        gcodegen.m_writer.travel_to_xy(Vec2d::new(end.x as f64, end.y as f64), "");
        let last_pos = gcodegen.wipe_tower_point_to_object_point(end);
        gcodegen.set_last_pos(last_pos);
        if !is_approx(z, current_z) {
            gcode += &gcodegen.travel_to_tower_z(current_z, "Travel back up to the topmost object layer.");
        } else {
            // Prepare a future wipe. The path is without the origin of the plate, as in the C++.
            gcodegen.m_wipe.reset_path();
            for &wipe_pt in &tcr.wipe_path {
                let point = gcodegen.wipe_tower_point_to_object_point(self.transform_wt_pt(wipe_pt));
                gcodegen.m_wipe.path.points.push(point);
            }
            gcode += &gcodegen.retract(false, false, auto_lift_type, true, ExtrusionRole::None);
        }

        // Let the planner know we are traveling between objects.
        gcodegen.m_avoid_crossing_perimeters.use_external_mp_once();
        gcodegen.synchronize_toolchange_position(position_before_toolchange, &gcode);
        Ok(gcode)
    }
}

impl GCode<'_> {
    fn descend_to_compacted_tower(&mut self, z: f64) -> String {
        let mut z_descend = self.m_writer.travel_to_z(z, "Descend to compacted wipe tower z (no sparse layers)", false);
        check_add_eol(&mut z_descend);
        z_descend
    }
}
