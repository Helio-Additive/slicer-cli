//! `WipeTowerIntegration` (GCode.cpp:619-1564): the prime tower's G-code on the bed, with the filament change in it.

use super::gcode_class::{wipe_tower_point_to_object_point, GCode, WipeTowerIntegration};
use super::placeholder_parser_integration::{ExportResult, SetOption};
use super::thrown::Thrown;
use super::{check_add_eol, custom_gcode_changes_tool, generate_path_to_wipe_tower, get_nozzle_diameters_by_nozzle_id};
use super::{get_nozzle_volume_types_by_nozzle_id, get_outer_wall_volumetric_speed_of_print, get_wipe_avoid_pos_x, never_skip_tag, nozzle_id_for_gcode};
use super::{rotate2d, split_getlines, stream_read_float, transform_gcode, Vec2f, G_MAX_FLUSH_COUNT, G_MIN_PURGE_VOLUME, G_PURGE_VOLUME_ONE_TIME};
use crate::config::{unescape_string_cstyle, DynamicConfig};
use crate::config_access::ConfigAccess;
use crate::extrusion_entity::ExtrusionRole;
use crate::g_code_writer::LiftType;
use crate::gcode::g_code_processor::{custom_tags, get_last_position_from_gcode, get_last_z_from_gcode, CustomETags};
use crate::gcode::wipe_tower::{wipe_tower_layer_is_sparse, ToolChangeResult};
use crate::geometry::{Point, Vec2d};
use crate::libslic3r::{scaling_factor, EPSILON};
use crate::locales_utils::float_to_string_decimal_point;
use crate::print_config::enums::{PrimeVolumeMode, ZHopType};

/// Temporary workaround for X2D: an extra temperature drop before entering the wipe tower when a filament switcher is
/// combined with mixed extruder types (GCode.cpp:167-170).
const FILAMENT_SWITCHER_EXTRA_COOLING_BEFORE_TOWER: f64 = 10.;

fn vec2f(p: crate::gcode::wipe_tower::Vec2f) -> Vec2f {
    Vec2f::new(p.x, p.y)
}

/// `is_approx(a, b)` of libslic3r.h.
fn is_approx(a: f64, b: f64) -> bool {
    (a - b).abs() < EPSILON
}

/// `extruder_offset` of GCode.cpp:1385-1389, as floats.
fn offset2f(offset: Vec2d) -> Vec2f {
    Vec2f::new(offset.x as f32, offset.y as f32)
}

impl<'w> WipeTowerIntegration<'w> {
    /// `transform_wt_pt` of `append_tcr`: a point of the tower's own frame on the plate.
    fn transform_wt_pt(&self, alpha: f32, pt: Vec2f) -> Vec2f {
        let out = rotate2d(alpha, pt);
        Vec2f::new(out.x + (self.m_wipe_tower_pos[0] + self.m_rib_offset[0]), out.y + (self.m_wipe_tower_pos[1] + self.m_rib_offset[1]))
    }

    /// `wipe_tower_point_to_object_point(gcodegen, pt + plate_origin_2d)`
    fn to_object(&self, gcodegen: &GCode<'_>, pt: Vec2f) -> Point {
        wipe_tower_point_to_object_point(gcodegen, &[pt.x + self.m_plate_origin.x as f32, pt.y + self.m_plate_origin.y as f32])
    }

    /// GCode.cpp:741-1379 `std::string WipeTowerIntegration::append_tcr(GCode& gcodegen, const
    /// WipeTower::ToolChangeResult& tcr, int new_filament_id, double z) const`
    pub fn append_tcr(&self, gcodegen: &mut GCode<'_>, tcr: &ToolChangeResult, new_filament_id: i32, mut z: f64) -> ExportResult<String> {
        // GCode.cpp 798-826, 1254-1326, 1374-1385 (pin 7aff212): at a compacted tower the deretract waits until the
        // nozzle is down at the tower's height, and leaving it wipes as leaving a full tower does.
        let pin_7aff212 = crate::pin_7aff212!("GCODE");
        gcodegen.reset_last_acceleration();
        let print = gcodegen.print();
        let print_config = print.config();
        let group_result = gcodegen.group_result().ok_or_else(|| Thrown::invalid_argument("Error: WipeTowerIntegration::append_tcr group_result is null.".to_owned()))?;
        if new_filament_id != -1 && new_filament_id != tcr.new_tool {
            return Err(Thrown::invalid_argument("Error: WipeTowerIntegration::append_tcr was asked to do a toolchange it didn't expect.".to_owned()));
        }

        let new_nozzle_info = group_result
            .get_nozzle_for_filament(new_filament_id, gcodegen.m_layer_index)
            .ok_or("Error: WipeTowerIntegration::append_tcr found no nozzle for the filament.")?;
        let new_extruder_id = new_nozzle_info.extruder_id;
        let current_filament = |gcodegen: &GCode<'_>| gcodegen.writer().filament().map_or(-1, |filament| filament.id() as i32);
        let old_filament_id_before_toolchange = current_filament(gcodegen);
        let old_extruder_id_before_toolchange =
            if old_filament_id_before_toolchange >= 0 { gcodegen.get_extruder_id(old_filament_id_before_toolchange as u32) as i32 } else { -1 };

        let nozzle_change = &tcr.nozzle_change_result;
        let is_nozzle_change = !nozzle_change.gcode.is_empty();
        let mut gcode = String::new();

        // Toolchangeresult.gcode assumes the wipe tower corner is at the origin (except for priming lines)
        // We want to rotate and shift all extrusions (gcode postprocessing) and starting and ending position
        let alpha = self.m_wipe_tower_rotation / 180.0 * std::f64::consts::PI as f32;

        let mut start_pos = vec2f(tcr.start_pos);
        let mut end_pos = vec2f(tcr.end_pos);
        let mut tool_change_start_pos = start_pos;
        if tcr.is_tool_change {
            tool_change_start_pos = vec2f(tcr.tool_change_start_pos);
        }
        if !tcr.priming {
            start_pos = self.transform_wt_pt(alpha, start_pos);
            end_pos = self.transform_wt_pt(alpha, end_pos);
            tool_change_start_pos = self.transform_wt_pt(alpha, tool_change_start_pos);
        }

        let tower_pos = if tcr.priming { [0.0, 0.0] } else { self.m_wipe_tower_pos };
        let wipe_tower_offset = Vec2f::new(tower_pos[0] + self.m_rib_offset[0], tower_pos[1] + self.m_rib_offset[1]);
        let wipe_tower_rotation = if tcr.priming { 0.0 } else { alpha };

        let tcr_rotated_gcode = self.post_process_wipe_tower_moves(tcr, &wipe_tower_offset, wipe_tower_rotation);

        // BBS: toolchange gcode will move to start_pos,
        // so only perform movement when printing sparse partition to support upper layer.
        // start_pos is the position in plate coordinate.
        if !tcr.priming && tcr.is_finish_first {
            // Move over the wipe tower.
            gcode += &gcodegen.retract(false, false, LiftType::SpiralLift, false, false);
            gcodegen.m_avoid_crossing_perimeters.use_external_mp_once();
            let point = self.to_object(gcodegen, start_pos);
            gcode += &gcodegen.travel_to(&point, ExtrusionRole::Mixed, "Travel to a Wipe Tower", f64::MAX);
            if pin_7aff212 {
                // GCode.cpp 798-799 (pin 7aff212). Only restore the layer Z here; the deretract waits until the nozzle
                // reaches the tower Z below.
                gcode += &gcodegen.writer_mut().unlift();
            } else {
                gcode += &gcodegen.unretract(0.0, true);
            }
        }

        let current_z = gcodegen.writer().get_position().z;
        if z == -1.0 {
            // in case no specific z was provided, print at current_z pos
            z = current_z;
        }
        // BBS: wipe_tower_no_sparse_layers crash guard. With sparse layers skipped the wipe tower is compacted far below
        // the object. Descending straight to the tower z here is only safe once the nozzle is already parked over the
        // tower, which is what the is_finish_first travel above does. Otherwise the descent is re-issued over the tower
        // after the toolchange travel.
        let defer_compacted_descend = self.m_sparse_layers_skipped && !tcr.priming && !tcr.is_finish_first && (current_z - z) > EPSILON;
        if !is_approx(z, current_z) && !defer_compacted_descend {
            let writer = gcodegen.writer_mut();
            gcode += &writer.retract(false);
            gcode += &writer.travel_to_z(z, "Travel down to the last wipe tower layer.");
            if !pin_7aff212 {
                gcode += &writer.unretract(0.0);
            }
        }
        if pin_7aff212 {
            // GCode.cpp 821-826 (pin 7aff212). Deretract once the nozzle is down at the tower Z. Doing it right after
            // the travel and retracting again for the descent pushed filament out and pulled it straight back above the
            // tower.
            if !tcr.priming && tcr.is_finish_first {
                gcode += &gcodegen.unretract(0.0, true);
            } else if !is_approx(z, current_z) && !defer_compacted_descend {
                gcode += &gcodegen.writer_mut().unretract(0.0);
            }
        }

        let diameters = get_nozzle_diameters_by_nozzle_id(Some(&group_result));
        let volume_types = get_nozzle_volume_types_by_nozzle_id(Some(&group_result));

        // Process the end filament gcode.
        let mut add_change_filament_624 = false;
        let mut end_filament_gcode_str = String::new();
        if let Some((old_filament_id, old_extruder_id)) = gcodegen.writer().filament().map(|filament| (filament.id(), filament.extruder_id())) {
            // Process the custom filament_end_gcode in case of single_extruder_multi_material.
            let filament_end_gcode = gcodegen.config().string_at("filament_end_gcode", old_filament_id as usize).to_owned();

            if !gcodegen.m_filament_instances_code.is_empty() {
                end_filament_gcode_str += &format!("M624 {}\n", gcodegen.m_filament_instances_code);
                gcodegen.m_filament_instances_code.clear();
                add_change_filament_624 = true;
            }

            if !filament_end_gcode.is_empty() {
                let mut config = DynamicConfig::new();
                config.set_integer("current_filament_id", old_filament_id as i32);
                config.set_integer("current_extruder_id", old_extruder_id as i32);
                config.set_integer("current_nozzle_id", group_result.get_nozzle_id(old_filament_id as i32, self.m_layer_idx));
                config.set_floats("nozzle_diameter_at_nozzle_id", diameters.clone());
                config.set_strings("nozzle_volume_types", volume_types.clone());
                config.set_integer("layer_num", gcodegen.m_layer_index);
                end_filament_gcode_str += &gcodegen.placeholder_parser_process("filament_end_gcode", &filament_end_gcode, old_filament_id, Some(&config));
                check_add_eol(&mut end_filament_gcode_str);
            }
        }

        let mut toolchange_gcode_str = String::new();

        let z_hop_type = ZHopType::from_i32(gcodegen.config().int_at("z_hop_types", gcodegen.current_filament_id() as usize));
        let auto_lift_type = match z_hop_type {
            ZHopType::ZhtAuto | ZHopType::ZhtSpiral | ZHopType::ZhtSlope => LiftType::SpiralLift,
            _ => LiftType::NormalLift,
        };

        // Retract & spiral lift when leaving the model, heading to the wipe tower.
        //   - Same-nozzle color change:  long retract (no nozzle-change phase to do it later)
        //   - zero_flush / heater_off:   long retract (filament stays retracted during cooling)
        //   - Normal nozzle change:      short retract (long retract happens after ramming)
        let need_tc_retract_at_model =
            tcr.is_tool_change && (!is_nozzle_change || nozzle_change.zero_flush_idle_cooling || nozzle_change.heater_off_only);
        let mut toolchange_retract_str = gcodegen.retract(need_tc_retract_at_model, false, auto_lift_type, true, false);
        check_add_eol(&mut toolchange_retract_str);

        //BBS: if needed, write the gcode_label_objects_end then priming tower, if the retract, didn't did it.
        let mut object_end_label_temp = String::new();
        gcodegen.writer_mut().add_object_end_labels(&mut object_end_label_temp);

        // Process the custom change_filament_gcode. If it is empty, provide a simple Tn command to change the filament.
        // Otherwise, leave control to the user completely.
        let change_filament_gcode = gcodegen.config().string("change_filament_gcode").to_owned();

        let mut is_used_travel_avoid_perimeter = gcodegen.config().boolean("prime_tower_skip_points");
        if is_nozzle_change && !nozzle_change.is_extruder_change {
            is_used_travel_avoid_perimeter = false;
        }
        // add nozzle change gcode into change filament gcode
        if is_nozzle_change {
            let mut nozzle_change_gcode_trans = String::new();
            if nozzle_change.zero_flush_idle_cooling || nozzle_change.heater_off_only {
                nozzle_change_gcode_trans += "M106 S255\n";
            }
            if !nozzle_change.heater_off_only {
                // move to start_pos before nozzle change
                let nc_start_pos = self.to_object(gcodegen, self.transform_wt_pt(alpha, vec2f(nozzle_change.start_pos)));

                // BBS: wipe_tower_no_sparse_layers compaction: travel at the compacted z when the nozzle is already
                // parked down on the compacted tower.
                let cur_z = gcodegen.writer().get_position().z;
                let compacted_below = self.m_sparse_layers_skipped && z >= 0.0 && (tcr.print_z as f64 - z) > EPSILON;
                let compact_intower_nc_travel = compacted_below && (tcr.print_z as f64 - cur_z) > EPSILON;

                let travel_z = if compact_intower_nc_travel { z } else { f64::MAX };
                let mut start_pos_str = gcodegen.travel_to(&nc_start_pos, ExtrusionRole::Mixed, "Move to nozzle change start pos", travel_z);
                check_add_eol(&mut start_pos_str);
                nozzle_change_gcode_trans += &start_pos_str;
                // travel_to above may lift the nozzle up to max_layer_z to clear the object: re-descend to the compacted
                // wipe tower z before the extrusions of the nozzle change, which carry no Z of their own.
                if !compact_intower_nc_travel && compacted_below {
                    let mut nc_z_descend = gcodegen.writer_mut().travel_to_z(z, "Descend to compacted wipe tower z (no sparse layers)");
                    check_add_eol(&mut nc_z_descend);
                    nozzle_change_gcode_trans += &nc_z_descend;
                }
                if !nozzle_change.zero_flush_idle_cooling {
                    nozzle_change_gcode_trans += &gcodegen.unretract(0.0, true);
                }
            }
            nozzle_change_gcode_trans +=
                &transform_gcode(&nozzle_change.gcode, vec2f(nozzle_change.start_pos), &wipe_tower_offset, wipe_tower_rotation);
            if !nozzle_change.heater_off_only {
                let last_pos = self.to_object(gcodegen, self.transform_wt_pt(alpha, vec2f(nozzle_change.end_pos)));
                gcodegen.set_last_pos(last_pos);
                self.store_wipe_path(gcodegen, alpha, &nozzle_change.wipe_path);
                if !nozzle_change.zero_flush_idle_cooling {
                    nozzle_change_gcode_trans += &gcodegen.retract(tcr.is_tool_change, false, auto_lift_type, true, tcr.is_tool_change);
                }
            }
            end_filament_gcode_str = nozzle_change_gcode_trans + &end_filament_gcode_str;
        }

        end_filament_gcode_str = toolchange_retract_str + &object_end_label_temp + &end_filament_gcode_str;

        let mut wipe_next_start_point_str = String::new();
        // travel need be after the filament changed to get the correct "m_curr_extruder_id"
        let mut need_travel_after_change_filament_gcode = false;
        if !change_filament_gcode.is_empty() {
            let mut config = DynamicConfig::new();
            let old_filament_id = current_filament(gcodegen);
            let old_extruder_id = gcodegen.writer().filament().map_or(-1, |filament| filament.extruder_id() as i32);
            let old_nozzle_id = if old_filament_id != -1 { group_result.get_nozzle_id(old_filament_id, self.m_layer_idx) } else { -1 };
            let next_nozzle_id = group_result.get_nozzle_id(new_filament_id, self.m_layer_idx);

            config.set_integer("previous_extruder", old_filament_id);
            config.set_integer("next_extruder", new_filament_id);
            config.set_integer("next_hotend", nozzle_id_for_gcode(&group_result, next_nozzle_id));
            config.set_integer("layer_num", gcodegen.m_layer_index);
            config.set_float("layer_z", tcr.print_z as f64);
            config.set_float("toolchange_z", z);
            // BBS
            {
                let full_config = gcodegen.config();
                let has_old = old_filament_id != -1;
                let (old_id, new_id) = (old_filament_id.max(0) as usize, new_filament_id as usize);

                // set volumetric speed of outer wall ,ignore per obejct,just use default setting
                let old_filament_config_idx = if has_old { gcodegen.get_filament_config_index(old_filament_id) } else { 0 };
                let new_filament_config_idx = gcodegen.get_filament_config_index(new_filament_id);
                let outer_wall_volumetric_speed =
                    gcodegen.outer_wall_volumetric_speed(new_filament_id, gcodegen.get_extruder_id(new_id as u32) as i32, new_filament_config_idx)?;
                config.set_float("outer_wall_volumetric_speed", outer_wall_volumetric_speed as f64);
                let old_retract_length = if has_old { full_config.float_at("retraction_length", old_filament_config_idx) as f32 } else { 0.0 };
                let new_retract_length = full_config.float_at("retraction_length", new_filament_config_idx) as f32;
                let old_retract_length_toolchange = if has_old { full_config.float_at("retract_length_toolchange", old_id) as f32 } else { 0.0 };
                let new_retract_length_toolchange = full_config.float_at("retract_length_toolchange", new_id) as f32;
                let old_filament_retract_length_nc = full_config.float_at("filament_retract_length_nc", old_filament_config_idx) as f32;
                let temperature = |filament_id: i32, config_idx: usize| {
                    let first = gcodegen.filament_in_first_layer_phase(filament_id as u32);
                    full_config.int_at(if first { "nozzle_temperature_initial_layer" } else { "nozzle_temperature" }, config_idx)
                };
                let old_filament_temp = if has_old { temperature(old_filament_id, old_filament_config_idx) } else { 210 };
                let new_filament_temp = temperature(new_filament_id, new_filament_config_idx);
                let new_extruder_retracted_length = gcodegen.writer().get_extruder_retracted_length(new_filament_id) as f32;
                let nozzle_pos = gcodegen.writer().get_position();

                let purge_volume = if (tcr.purge_volume as f64) < EPSILON { 0.0 } else { tcr.purge_volume.max(G_MIN_PURGE_VOLUME) };
                let new_filament_area = filament_area(full_config.float_at("filament_diameter", new_id));
                let purge_length = purge_volume / new_filament_area;

                let old_filament_area = if has_old { filament_area(full_config.float_at("filament_diameter", old_id)) } else { new_filament_area };
                let e_feedrate = |config_idx: usize, area: f32| {
                    let feedrate = (60.0 * full_config.float_at("filament_max_volumetric_speed", config_idx) / area as f64) as i32;
                    if feedrate == 0 { 100 } else { feedrate }
                };
                let old_filament_e_feedrate = if has_old { e_feedrate(old_filament_config_idx, old_filament_area) } else { 200 };
                let new_filament_e_feedrate = e_feedrate(new_filament_config_idx, new_filament_area);
                let (bbx_min, bbx_max) = (self.m_wipe_tower_bbx.min, self.m_wipe_tower_bbx.max);
                let box_min = self.transform_wt_pt(alpha, Vec2f::new(bbx_min.x as f32, bbx_min.y as f32));
                let box_max = self.transform_wt_pt(alpha, Vec2f::new(bbx_max.x as f32, bbx_max.y as f32));
                let wipe_avoid_pos_x = get_wipe_avoid_pos_x(&box_min, &box_max, 3.0);

                let extruder_variants = print_config.strings("printer_extruder_variant");
                let variant = |extruder_id: i32| usize::try_from(extruder_id).ok().and_then(|id| extruder_variants.get(id)).cloned().unwrap_or_default();

                config.set_integer("current_extruder_id", old_extruder_id);
                config.set_integer("next_extruder_id", new_extruder_id);
                config.set_integer("current_nozzle_id", old_nozzle_id);
                config.set_integer("next_nozzle_id", next_nozzle_id);
                config.set_integer("current_filament_id", old_filament_id);
                config.set_integer("next_filament_id", new_filament_id);
                config.set_floats("nozzle_diameter_at_nozzle_id", diameters.clone());
                config.set_strings("nozzle_volume_types", volume_types.clone());
                config.set_float("max_layer_z", gcodegen.m_max_layer_z as f64);
                config.set_bool("relative_e_axis", full_config.boolean("use_relative_e_distances"));
                config.set_integer("toolchange_count", gcodegen.m_toolchange_count as i32 + 1);
                //BBS: fan speed is useless placeholer now, but we don't remove it to avoid
                //slicing error in old change_filament_gcode in old 3MF
                config.set_integer("fan_speed", 0);
                config.set_float("old_retract_length", old_retract_length as f64);
                config.set_float("new_retract_length", new_retract_length as f64);
                config.set_float("filament_retract_length_nc", old_filament_retract_length_nc as f64);
                config.set_float("old_retract_length_toolchange", old_retract_length_toolchange as f64);
                config.set_float("new_retract_length_toolchange", new_retract_length_toolchange as f64);
                config.set_float("new_extruder_retracted_length", new_extruder_retracted_length as f64);
                config.set_integer("old_filament_temp", old_filament_temp);
                config.set_integer("new_filament_temp", new_filament_temp);
                config.set_float("x_after_toolchange", tool_change_start_pos.x as f64);
                config.set_float("y_after_toolchange", tool_change_start_pos.y as f64);
                config.set_float("z_after_toolchange", nozzle_pos.z);
                config.set_float("first_flush_volume", (purge_length / 2.0) as f64);
                config.set_float("second_flush_volume", (purge_length / 2.0) as f64);
                config.set_integer("old_filament_e_feedrate", old_filament_e_feedrate);
                config.set_integer("new_filament_e_feedrate", new_filament_e_feedrate);
                config.set_string("old_extruder_variant", variant(old_extruder_id));
                config.set_string("new_extruder_variant", variant(new_extruder_id));
                gcodegen.set_travel_points(&mut config);
                {
                    let num_filaments = print_config.strings("filament_type").len();
                    let use_fast_flush = print_config.int("prime_volume_mode") == PrimeVolumeMode::PvmFast as i32;
                    let mut flush_v_speed = vec![0.0; num_filaments];
                    let mut flush_temps = vec![0; num_filaments];
                    let mut filament_cooling_before_tower = vec![0.0; num_filaments];
                    let extruder_types = print_config.ints("extruder_type");
                    let has_mixed_extruder_types = extruder_types.windows(2).any(|pair| pair[0] != pair[1]);
                    let extra_cooling_before_tower = if print_config.boolean("has_filament_switcher") && has_mixed_extruder_types {
                        FILAMENT_SWITCHER_EXTRA_COOLING_BEFORE_TOWER
                    } else {
                        0.0
                    };
                    for idx in 0..num_filaments {
                        let fi = gcodegen.get_filament_config_index(idx as i32);
                        flush_v_speed[idx] = print_config.float_at("filament_flush_volumetric_speed", fi);
                        if flush_v_speed[idx] == 0.0 {
                            flush_v_speed[idx] = print_config.float_at("filament_max_volumetric_speed", fi);
                        }
                        flush_temps[idx] = print_config.int_at(if use_fast_flush { "filament_flush_temp_fast" } else { "filament_flush_temp" }, fi);
                        if flush_temps[idx] == 0 {
                            flush_temps[idx] = print_config.int_at("nozzle_temperature_range_high", idx);
                        }
                        filament_cooling_before_tower[idx] = print_config.float_at("filament_cooling_before_tower", fi) + extra_cooling_before_tower;
                    }
                    if tcr.is_contact || gcodegen.m_layer_index == 0 {
                        filament_cooling_before_tower.fill(0.0);
                    }
                    config.set_floats("flush_volumetric_speeds", flush_v_speed);
                    config.set_ints("flush_temperatures", flush_temps);
                    config.set_floats("filament_cooling_before_tower", filament_cooling_before_tower);
                }
                config.set_float("flush_length", purge_length as f64);
                config.set_bool("wipe_avoid_perimeter", is_used_travel_avoid_perimeter);
                config.set_float("wipe_avoid_pos_x", wipe_avoid_pos_x as f64);
                let new_tool = tcr.new_tool as usize;
                if print_config.boolean("enable_tower_interface_features") {
                    config.set_bool("is_prime_tower_interface", tcr.is_contact);
                    config.set_float("filament_tower_interface_purge_volume", print_config.float_at("filament_tower_interface_purge_volume", new_tool));
                    let mut print_temp = print_config.int_at("filament_tower_interface_print_temp", new_tool);
                    if print_temp == -1 {
                        print_temp = print_config.int_at("nozzle_temperature_range_high", new_tool);
                    }
                    config.set_integer("filament_tower_interface_print_temp", print_temp);
                } else {
                    config.set_bool("is_prime_tower_interface", false);
                    config.set_float("filament_tower_interface_purge_volume", 0.0);
                    config.set_integer("filament_tower_interface_print_temp", -1);
                }

                // point for nozzle heating
                let mut stop_pos = tool_change_start_pos;
                {
                    let shift = (self.m_wipe_tower_pos[0] + self.m_rib_offset[0]) as f64;
                    let center_x = ((bbx_min.x + shift) + (bbx_max.x + shift)) / 2.0;
                    stop_pos.x = if (stop_pos.x as f64) < center_x { stop_pos.x - 2.0 } else { stop_pos.x + 2.0 };
                    let printer_bbx = crate::geometry::get_extents_polygons(&print.get_extruder_shared_printable_polygon());
                    let (min_x, max_x) = (printer_bbx.min.x as f64 * scaling_factor(), printer_bbx.max.x as f64 * scaling_factor());
                    if (stop_pos.x as f64) < min_x {
                        stop_pos.x = min_x as f32;
                    }
                    if (stop_pos.x as f64) > max_x {
                        stop_pos.x = max_x as f32;
                    }
                }

                config.set_float("wipe_tower_center_pos_x", stop_pos.x as f64);
                config.set_float("wipe_tower_center_pos_y", stop_pos.y as f64);
                config.set_bool("wipe_tower_center_pos_valid", true);

                set_flush_lengths(&mut config, purge_volume, purge_length);
            }
            toolchange_gcode_str =
                gcodegen.placeholder_parser_process("change_filament_gcode", &change_filament_gcode, new_filament_id as u32, Some(&config));

            check_add_eol(&mut toolchange_gcode_str);
            toolchange_gcode_str = format!(
                ";{}\n{toolchange_gcode_str};{}\n",
                custom_tags(CustomETags::FilamentChangeGCodeStart),
                custom_tags(CustomETags::FilamentChangeGCodeEnd)
            );

            //BBS: current position and fan_speed is unclear after interting change_filament_gcode
            check_add_eol(&mut toolchange_gcode_str);
            toolchange_gcode_str += ";_FORCE_RESUME_FAN_SPEED\n";
            gcodegen.writer_mut().set_current_position_clear(false);
            //BBS: check whether custom gcode changes the z position. Update if changed
            if let Some(temp_z_after_tool_change) = get_last_z_from_gcode(&toolchange_gcode_str) {
                let mut pos = gcodegen.writer().get_position();
                pos.z = temp_z_after_tool_change;
                gcodegen.writer_mut().set_position(pos);
            }
            need_travel_after_change_filament_gcode = true;
        }

        let mut toolchange_command = String::new();
        if tcr.priming || (new_filament_id >= 0 && gcodegen.writer().need_toolchange(new_filament_id as u32)) {
            toolchange_command = gcodegen.writer_mut().toolchange(new_filament_id as u32, group_result.get_nozzle_id(new_filament_id, -1) as u32);
        }
        if !custom_gcode_changes_tool(&toolchange_gcode_str, &gcodegen.writer().toolchange_prefix(), new_filament_id as u32) {
            toolchange_gcode_str += &toolchange_command;
        } else {
            // We have informed the m_writer about the current extruder_id, we can ignore the generated G-code.
        }

        let mut timelapse_final_pos: Option<Point> = None;
        let timelapse = &gcodegen.m_farthest_point_timelapse;
        if timelapse.enabled
            && !timelapse.farthest_is_photo_head
            && !timelapse.inserted_this_layer
            && old_extruder_id_before_toolchange >= 0
            && gcodegen.config().floats("nozzle_diameter").len() > 1
        {
            let photo_extruder_id = timelapse.most_used_extruder;
            let physical = |extruder_id: i32| gcodegen.config().int_at("physical_extruder_map", extruder_id as usize);
            let photo_physical_extruder = physical(photo_extruder_id);
            if physical(old_extruder_id_before_toolchange) == photo_physical_extruder && physical(new_extruder_id) != photo_physical_extruder {
                let timelapse_result = gcodegen.generate_timelapse_gcode(tcr.print_z as f64, photo_extruder_id, None, None, false)?;
                if !timelapse_result.gcode.is_empty() {
                    toolchange_gcode_str += &timelapse_result.gcode;
                    timelapse_final_pos = timelapse_result.final_pos;
                    gcodegen.m_farthest_point_timelapse.inserted_this_layer = true;
                }
            }
        }

        if need_travel_after_change_filament_gcode {
            // After a filament change, the travel path leading to the wipe tower starts inside the previous printed object:
            // no additional path points inside of it.
            gcodegen.m_avoid_crossing_perimeters.disable_once();
            // move to start_pos for wiping after toolchange
            let start_wipe_pos = self.to_object(gcodegen, tool_change_start_pos);
            if !is_used_travel_avoid_perimeter {
                let mut start_pos_str = gcodegen.travel_to(&start_wipe_pos, ExtrusionRole::Mixed, "Move to start pos", f64::MAX);
                check_add_eol(&mut start_pos_str);
                wipe_next_start_point_str = start_pos_str;
            } else {
                // BBS:change travel_path
                let gcode_last_pos2d_object = match timelapse_final_pos {
                    Some(pos) => pos,
                    None => {
                        let mut gcode_last_pos = [0.0_f32; 3];
                        get_last_position_from_gcode(&toolchange_gcode_str, &mut gcode_last_pos);
                        let origin = [self.m_plate_origin.x as f32 as f64, self.m_plate_origin.y as f32 as f64];
                        gcodegen.gcode_to_point(&Vec2d::new(gcode_last_pos[0] as f64 + origin[0], gcode_last_pos[1] as f64 + origin[1]))
                    }
                };
                // set printer_bbx
                let printer_bbx = crate::geometry::get_extents_polygons(&print.get_extruder_shared_printable_polygon());
                // `unscaled<float>`: the product in double, then a float.
                let unscaled = |p: Point| Vec2f::new((p.x as f64 * scaling_factor()) as f32, (p.y as f64 * scaling_factor()) as f32);
                let printer_bbx = (self.to_object(gcodegen, unscaled(printer_bbx.min)), self.to_object(gcodegen, unscaled(printer_bbx.max)));
                // set avoid_bbx: the box of the tower's corners on the plate
                let (min, max) = (self.m_wipe_tower_bbx.min, self.m_wipe_tower_bbx.max);
                let scaled = |x: f64, y: f64| Point::new((x / scaling_factor()) as i64, (y / scaling_factor()) as i64);
                let (min, max) = (scaled(min.x, min.y), scaled(max.x, max.y));
                let corners = [min, Point::new(max.x, min.y), max, Point::new(min.x, max.y)];
                let corners = corners.map(|p| self.to_object(gcodegen, self.transform_wt_pt(alpha, unscaled(p))));
                let avoid_min = Point::new(corners.iter().map(|p| p.x).min().unwrap_or(0), corners.iter().map(|p| p.y).min().unwrap_or(0));
                let avoid_max = Point::new(corners.iter().map(|p| p.x).max().unwrap_or(0), corners.iter().map(|p| p.y).max().unwrap_or(0));
                let travel_polyline = generate_path_to_wipe_tower(gcode_last_pos2d_object, start_wipe_pos, (avoid_min, avoid_max), printer_bbx);

                let mut travel_to_wipe_tower_gcode = String::new();
                for (i, p) in travel_polyline.iter().enumerate() {
                    if i == travel_polyline.len() - 1 {
                        wipe_next_start_point_str = gcodegen.travel_to(p, ExtrusionRole::Mixed, "Move to start pos", f64::MAX);
                        check_add_eol(&mut wipe_next_start_point_str);
                        break;
                    }
                    travel_to_wipe_tower_gcode += &gcodegen.travel_to(p, ExtrusionRole::Mixed, "Move to start pos", f64::MAX);
                    check_add_eol(&mut travel_to_wipe_tower_gcode);
                }
                toolchange_gcode_str += &travel_to_wipe_tower_gcode;
                gcodegen.set_last_pos(start_wipe_pos);
            }
        }

        // do unretract after setting current extruder_id
        let new_tool = tcr.new_tool as usize;
        let config = gcodegen.config();
        let is_contact_pre_extrusion = tcr.is_contact && config.boolean("enable_tower_interface_features");
        let is_petg_pre_extrusion =
            !is_contact_pre_extrusion && config.string_at("filament_type", new_tool) == "PETG" && config.boolean("has_filament_switcher");
        let extra_unretract = if is_contact_pre_extrusion {
            config.floats("filament_tower_interface_pre_extrusion_length")[new_tool] as f32
        } else if is_petg_pre_extrusion {
            2.0
        } else {
            0.0
        };
        // When the diagonal side scrape is active, the E deretract must happen *after* the scrape, while the Z unlift must
        // still happen *before* it.
        let mut unretract_str = String::new();
        let mut side_scrape_deretract_str = String::new();
        // GCode.cpp 1255-1258 (pin 7aff212). A compacted tower sits far below the layer the toolchange returns to. The
        // deretract then has to wait until the nozzle is down on the tower; pushing filament out at the object height
        // and descending afterwards drags the blob all the way down.
        let compacted_descend_after_change = self.m_sparse_layers_skipped && z >= 0.0 && (tcr.print_z as f64 - z) > EPSILON;
        if tcr.side_scrape {
            unretract_str += &gcodegen.writer_mut().unlift();
            side_scrape_deretract_str = gcodegen.unretract(extra_unretract, false);
        } else if pin_7aff212 && compacted_descend_after_change {
            // GCode.cpp 1262-1263 (pin 7aff212).
            unretract_str += &gcodegen.writer_mut().unlift();
        } else {
            unretract_str += &gcodegen.unretract(extra_unretract.max(0.0), true);
        }
        let current_nozzle_id = group_result.get_nozzle_id(new_filament_id, self.m_layer_idx);
        gcodegen.set_current_filament_placeholders(new_filament_id as u32, new_extruder_id, current_nozzle_id);

        // Process the start filament gcode.
        let mut start_filament_gcode_str = String::new();
        let filament_start_gcode = gcodegen.config().string_at("filament_start_gcode", new_filament_id as usize).to_owned();
        if !filament_start_gcode.is_empty() {
            // Process the filament_start_gcode for the active filament only.
            let mut config = DynamicConfig::new();
            config.set_integer("filament_extruder_id", new_filament_id);
            config.set_integer("current_filament_id", new_filament_id);
            config.set_integer("current_extruder_id", new_extruder_id);
            config.set_integer("current_nozzle_id", current_nozzle_id);
            config.set_floats("nozzle_diameter_at_nozzle_id", diameters);
            config.set_strings("nozzle_volume_types", volume_types);
            config.set_integer("layer_num", gcodegen.m_layer_index);
            start_filament_gcode_str =
                gcodegen.placeholder_parser_process("filament_start_gcode", &filament_start_gcode, new_filament_id as u32, Some(&config));
            check_add_eol(&mut start_filament_gcode_str);
        }

        if add_change_filament_624 {
            start_filament_gcode_str += "M625\n";
        }

        // With the side scrape active, filament_start only carries the Z unlift; the E deretract is
        // emitted later through the [wipe_tower_deretract_gcode] placeholder (after the scrape).
        start_filament_gcode_str += &wipe_next_start_point_str;
        start_filament_gcode_str += &unretract_str;

        // BBS: wipe_tower_no_sparse_layers compaction fix: the extrusions after change_filament_gcode carry no Z of their
        // own. Re-descend to the compacted wipe tower z before they run.
        if compacted_descend_after_change {
            let mut z_descend = gcodegen.writer_mut().travel_to_z(z, "Descend to compacted wipe tower z (no sparse layers)");
            check_add_eol(&mut z_descend);
            start_filament_gcode_str += &z_descend;
            // GCode.cpp 1321-1325 (pin 7aff212): the deretract that waited for the tower's height.
            if pin_7aff212 && !tcr.side_scrape {
                let mut compacted_deretract_str = gcodegen.unretract(extra_unretract, false);
                check_add_eol(&mut compacted_deretract_str);
                start_filament_gcode_str += &compacted_deretract_str;
            }
        }

        // Insert the end filament, toolchange, and start filament gcode into the generated gcode.
        let mut config = DynamicConfig::new();
        config.set_string("filament_end_gcode", end_filament_gcode_str);
        config.set_string("change_filament_gcode", toolchange_gcode_str);
        config.set_string("filament_start_gcode", start_filament_gcode_str);
        config.set_string("wipe_tower_deretract_gcode", side_scrape_deretract_str);

        // Resolve the two side scrape Z placeholders. The wipe tower computed the scrape against the Z it planned this
        // layer at, which wipe_tower_no_sparse_layers replaces by a compacted, much lower Z.
        let mut scrape_z_top = tcr.print_z as f64;
        let mut scrape_z_low = tcr.side_scrape_z_low as f64;
        if tcr.side_scrape {
            if self.m_sparse_layers_skipped {
                if let Some(&tower_z) = usize::try_from(self.m_layer_idx).ok().and_then(|idx| self.m_compacted_tower_z.get(idx)) {
                    // Compacted tower: descend the requested depth below the printed tower top, but stay above
                    // the brim chamfer flare at the tower base, which is where the tower reaches out furthest.
                    scrape_z_top = tower_z as f64;
                    scrape_z_low = (scrape_z_top - tcr.side_scrape_depth as f64)
                        .max(self.compacted_tower_base_z() + tcr.side_scrape_min_height_above_base as f64);
                }
            }
            scrape_z_low = scrape_z_low.min(scrape_z_top);
        }
        config.set_string("wipe_tower_scrape_z_top", float_to_string_decimal_point(scrape_z_top, 3));
        config.set_string("wipe_tower_scrape_z_low", float_to_string_decimal_point(scrape_z_low, 3));
        let tcr_escaped_gcode = gcodegen.placeholder_parser_process("tcr_rotated_gcode", &tcr_rotated_gcode, new_filament_id as u32, Some(&config));
        let mut tcr_gcode = String::new();
        unescape_string_cstyle(&tcr_escaped_gcode, &mut tcr_gcode);
        gcode += &tcr_gcode;
        if custom_gcode_changes_tool(&tcr_gcode, &gcodegen.writer().toolchange_prefix(), new_filament_id as u32) {
            gcodegen.m_toolchange_count += 1;
            gcodegen.m_filament_change_sequence.push(new_filament_id as u32);
            gcodegen.m_nozzle_change_sequence.push(new_nozzle_info.group_id as u32);
        }

        //OrcaSlicer: set new PA for new filament. BBS: never use for Bambu Printer
        if !gcodegen.is_bbl_printer() && gcodegen.config().bool_at("enable_pressure_advance", new_filament_id as usize) {
            gcode += &gcodegen.writer().set_pressure_advance(gcodegen.config().float_at("pressure_advance", new_filament_id as usize), false);
        }

        let on_first_layer = gcodegen.on_first_layer();
        gcodegen.set_extrude_acceleration(on_first_layer);

        // A phony move to the end position at the wipe tower.
        let phony = Vec2d::new((end_pos.x + self.m_plate_origin.x as f32) as f64, (end_pos.y + self.m_plate_origin.y as f32) as f64);
        gcodegen.writer_mut().travel_to_xy(phony, "");
        let last_pos = self.to_object(gcodegen, end_pos);
        gcodegen.set_last_pos(last_pos);
        if pin_7aff212 {
            // GCode.cpp 1374-1377 (pin 7aff212). Prepare a future wipe. Leaving a compacted tower has to wipe the same
            // way as leaving a full one.
            self.store_wipe_path(gcodegen, alpha, &tcr.wipe_path);
        }
        if !is_approx(z, current_z) && pin_7aff212 {
            // GCode.cpp 1378-1383 (pin 7aff212). Retract while wiping along the tower, then climb back. The nozzle
            // stays retracted on the way to the model; the travel there unretracts right before the next extrusion.
            gcode += &gcodegen.retract(false, false, auto_lift_type, false, true);
            gcode += &gcodegen.writer_mut().travel_to_z(current_z, "Travel back up to the topmost object layer.");
        } else if !is_approx(z, current_z) {
            let writer = gcodegen.writer_mut();
            gcode += &writer.retract(false);
            gcode += &writer.travel_to_z(current_z, "Travel back up to the topmost object layer.");
            gcode += &writer.unretract(0.0);
        } else {
            // Prepare a future wipe.
            if !pin_7aff212 {
                self.store_wipe_path(gcodegen, alpha, &tcr.wipe_path);
            }
            // Retract & spiral lift when leaving the wipe tower, heading back to the model: normal retract distance, but
            // always slow spiral lift to avoid stringing from the tower surface.
            gcode += &gcodegen.retract(false, false, auto_lift_type, true, true);
        }

        // Let the planner know we are traveling between objects.
        gcodegen.m_avoid_crossing_perimeters.use_external_mp_once();
        gcodegen.reset_last_acceleration();
        Ok(gcode)
    }

    /// The wipe path of a tower result becomes the one the next retraction wipes along.
    fn store_wipe_path(&self, gcodegen: &mut GCode<'_>, alpha: f32, wipe_path: &[crate::gcode::wipe_tower::Vec2f]) {
        let points = wipe_path.iter().map(|&wipe_pt| self.to_object(gcodegen, self.transform_wt_pt(alpha, vec2f(wipe_pt)))).collect();
        gcodegen.m_wipe.reset_path();
        gcodegen.m_wipe.path.points = points;
    }

    /// GCode.cpp:1383-1464 `std::string WipeTowerIntegration::post_process_wipe_tower_moves(const
    /// WipeTower::ToolChangeResult& tcr, const Vec2f& translation, float angle) const`: rotates and moves all the
    /// extrusions of the tower's G-code.
    pub fn post_process_wipe_tower_moves(&self, tcr: &ToolChangeResult, translation: &Vec2f, angle: f32) -> String {
        let tool = |tool: i32| if self.m_single_extruder_multi_material { 0 } else { tool as usize };
        let mut extruder_offset = offset2f(self.m_extruder_offsets[tool(tcr.initial_tool)]);

        let mut gcode_out = String::with_capacity(tcr.gcode.len() + tcr.gcode.len() / 4);
        let mut pos = vec2f(tcr.start_pos);
        let mut transformed_pos = pos;
        let mut old_pos = Vec2f::new(-1000.1, -1000.1);

        for mut line in split_getlines(&tcr.gcode) {
            // All G1 commands should be translated and rotated. X and Y coords are
            // only pushed to the output when they differ from last time.
            // WT generator can override this by appending the never_skip_tag
            if let Some(cur_gcode_start) = ["G1 ", "G2 ", "G3 "].into_iter().find(|start| line.starts_with(start)) {
                let mut never_skip = false;
                if let Some(it) = line.find(never_skip_tag()) {
                    // remove the tag and remember we saw it
                    never_skip = true;
                    // `line.erase(it, it + size)` takes a length as its second argument.
                    let end = (it + it + never_skip_tag().len()).min(line.len());
                    line.replace_range(it..end, "");
                }
                let chars: Vec<char> = line.chars().collect();
                let mut line_out = String::with_capacity(line.len());
                let mut at = 0;
                while at < chars.len() {
                    let ch = chars[at];
                    at += 1;
                    if ch == 'X' || ch == 'Y' {
                        let (value, used) = stream_read_float(&chars[at..]);
                        at += used;
                        // A failed extraction stores zero and ends the stream.
                        *(if ch == 'X' { &mut pos.x } else { &mut pos.y }) = value.unwrap_or(0.0);
                        if value.is_none() {
                            break;
                        }
                    } else {
                        line_out.push(ch);
                    }
                }

                let rotated = rotate2d(angle, pos);
                transformed_pos = Vec2f::new(rotated.x + translation.x, rotated.y + translation.y);

                if transformed_pos.x != old_pos.x || transformed_pos.y != old_pos.y || never_skip {
                    let mut oss = String::from(cur_gcode_start);
                    if transformed_pos.x != old_pos.x || never_skip {
                        oss += &format!(" X{:.3}", transformed_pos.x - extruder_offset.x);
                    }
                    if transformed_pos.y != old_pos.y || never_skip {
                        oss += &format!(" Y{:.3}", transformed_pos.y - extruder_offset.y);
                    }
                    oss.push(' ');
                    line = line_out.replacen(cur_gcode_start, &oss, 1);
                    old_pos = transformed_pos;
                }
            }

            gcode_out += &line;
            gcode_out.push('\n');

            // If this was a toolchange command, we should change current extruder offset
            if line == "[change_filament_gcode]" {
                // BBS
                if !self.m_single_extruder_multi_material {
                    extruder_offset = offset2f(self.m_extruder_offsets[tcr.new_tool as usize]);

                    // If the extruder offset changed, add an extra move so everything is continuous
                    let before = offset2f(self.m_extruder_offsets[tcr.initial_tool as usize]);
                    if extruder_offset.x != before.x || extruder_offset.y != before.y {
                        gcode_out += &format!("G1 X{:.3} Y{:.3}\n", transformed_pos.x - extruder_offset.x, transformed_pos.y - extruder_offset.y);
                    }
                }
                old_pos = Vec2f::new(-1000.1, -1000.1);
                pos = vec2f(tcr.tool_change_start_pos);
                transformed_pos = pos;
            }
        }
        gcode_out
    }

    /// GCode.cpp:1489-1522 `std::string WipeTowerIntegration::tool_change(GCode& gcodegen, int extruder_id, bool
    /// finish_layer)`
    pub fn tool_change(&mut self, gcodegen: &mut GCode<'_>, extruder_id: i32, finish_layer: bool) -> ExportResult<String> {
        let mut gcode = String::new();

        debug_assert!(self.m_layer_idx >= 0);
        let tool_changes = self.m_tool_changes;
        // The tower drops layers whose filler nozzle cannot lay down the base layer height, see
        // WipeTower::plan_tower_ladder(). Such a layer carries no result at all.
        let Some(layer) = tool_changes.get(self.m_layer_idx as usize).filter(|layer| !layer.is_empty()) else {
            return Ok(gcode);
        };

        // Calculate where the wipe tower layer will be printed. -1 means that print z will not change,
        // resulting in a wipe tower with sparse layers.
        let mut wipe_tower_z = -1.0;
        let mut ignore_sparse = false;
        if self.m_sparse_layers_skipped {
            ignore_sparse = wipe_tower_layer_is_sparse(layer);
            wipe_tower_z = self.m_compacted_tower_z[self.m_layer_idx as usize] as f64;
        }

        if (self.m_enable_timelapse_print || self.m_enable_wrapping_detection) && self.m_is_first_print {
            gcode += &self.append_tcr(gcodegen, &layer[0], layer[0].new_tool, wipe_tower_z)?;
            self.m_tool_change_idx += 1;
            self.m_is_first_print = false;
        }

        if gcodegen.writer().need_toolchange(extruder_id as u32) || finish_layer {
            let Some(tcr) = layer.get(self.m_tool_change_idx as usize) else {
                return Err("Wipe tower generation failed, possibly due to empty first layer.".into());
            };
            if !ignore_sparse {
                self.m_tool_change_idx += 1;
                gcode += &self.append_tcr(gcodegen, tcr, extruder_id, wipe_tower_z)?;
            }
        }

        Ok(gcode)
    }
}

/// `float((M_PI / 4.f) * pow(filament_diameter, 2))`
pub(super) fn filament_area(diameter: f64) -> f32 {
    ((std::f64::consts::PI / 4.0) * (diameter * diameter)) as f32
}

/// GCode.cpp:1104-1120, 8882-8899: `flush_length_1` to `flush_length_4`.
pub(super) fn set_flush_lengths(config: &mut DynamicConfig, purge_volume: f32, purge_length: f32) {
    let mut flush_count = G_MAX_FLUSH_COUNT.min((purge_volume / G_PURGE_VOLUME_ONE_TIME).round() as i32);
    // handle cases for very small purge
    if flush_count == 0 && purge_volume > 0.0 {
        flush_count += 1;
    }
    let flush_unit = purge_length / flush_count as f32;
    for flush_idx in 0..G_MAX_FLUSH_COUNT {
        config.set_float(&format!("flush_length_{}", flush_idx + 1), if flush_idx < flush_count { flush_unit as f64 } else { 0.0 });
    }
}

impl GCode<'_> {
    /// GCode.cpp:531-553 `get_outer_wall_volumetric_speed(m_config, *m_print, filament_id, extruder_id,
    /// filament_config_idx)`
    pub(super) fn outer_wall_volumetric_speed(&self, filament_id: i32, extruder_id: i32, filament_config_idx: usize) -> crate::flow::FlowResult<f32> {
        let print = self.print();
        get_outer_wall_volumetric_speed_of_print(
            self.config(),
            print.config(),
            print.default_region_config(),
            print.default_object_config(),
            filament_id,
            extruder_id,
            filament_config_idx,
        )
    }

    /// `travel_point_1..3` (GCode.cpp:172-174) among the placeholders of a filament change.
    pub(super) fn set_travel_points(&self, config: &mut DynamicConfig) {
        for (i, point) in self.m_travel_points.iter().enumerate() {
            config.set_float(&format!("travel_point_{}_x", i + 1), point.x as f32 as f64);
            config.set_float(&format!("travel_point_{}_y", i + 1), point.y as f32 as f64);
        }
    }
}
