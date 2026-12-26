//! WipeTower.cpp:2284-2447, 3499-3786 and 4230-4441: the tool changes on the tower of type 1: the old filament is rammed out when
//! the nozzle changes, and the new one is wiped.

use super::writer::{tag, LimitFlow};
use super::*;
use crate::gcode::g_code_processor::ETags;

/// GCodeProcessor.cpp:189-191. Orca: these are standalone tags, not entries of `ETags`.
const NOZZLE_CHANGE_START_TAG: &str = " NOZZLE_CHANGE_START";
const NOZZLE_CHANGE_END_TAG: &str = " NOZZLE_CHANGE_END";
const TOOLCHANGE_WIPE_TAG: &str = " CP_TOOLCHANGE_WIPE";

/// WipeTower.cpp:43
const FLAT_IRON_SPEED: f32 = 10. * 60.;

/// The height of the lines over a part of the layer below that is not filled.
const BRIDGE_HEIGHT: f32 = 0.2;

/// `format_line_M632`
fn format_line_m632(filament_id: usize, nozzle_id: Option<i32>) -> String {
    let nozzle = nozzle_id.filter(|&id| id >= 0).map_or(String::new(), |id| format!(" H{id}"));
    format!("M632 S{filament_id}{nozzle} M N\n")
}

impl WipeTower {
    /// WipeTower.cpp:2272-2320. An interface starts outside the tower, and so does PETG when the printer has a switcher of
    /// filaments, but not outside the bed. `solid_toolchange` is for an interface.
    fn get_next_pos(&self, cleaning_box: &BoxCoordinates, wipe_length: f32, solid_toolchange: bool) -> Vec2f {
        let line_count = (wipe_length / (cleaning_box.rd.x - cleaning_box.ld.x)) as i32;
        let dy = self.layer_info().extra_spacing * self.get_block_gap_width(self.m_current_tool, false);
        let y_offset = Vec2f::new(0., line_count as f32 * dy);
        let res = match self.m_cur_layer_id % 4 {
            0 => cleaning_box.ld,
            1 => cleaning_box.rd + y_offset,
            2 => cleaning_box.rd,
            _ => cleaning_box.ld + y_offset,
        };

        let par = self.current_filament();
        if solid_toolchange && self.m_enable_tower_interface_features {
            self.pre_extrusion_pos(res, par.filament_tower_interface_pre_extrusion_dist)
        } else if self.is_petg_filament(self.m_current_tool) && self.m_has_filament_switcher {
            self.pre_extrusion_pos(res, par.filament_petg_pre_extrusion_offset_dist)
        } else {
            res
        }
    }

    /// WipeTower.cpp:2305-2317 and 4176-4189: a start `dist` further out than `pos`, inside the bed that all extruders share.
    pub(super) fn pre_extrusion_pos(&self, pos: Vec2f, dist: f32) -> Vec2f {
        let mut bed = BoundingBox::new();
        for point in self.m_shared_print_bed.iter().flat_map(|polygon| polygon.points()) {
            bed.merge_point(*point);
        }
        // first layer never be contact
        let shift = (-self.m_wipe_tower_pos.x - self.m_rib_offset.x) as f64;
        let (min, max) = (unscale_(bed.min.x as f64) + shift, unscale_(bed.max.x as f64) + shift);
        let mut x = if pos.x < self.m_wipe_tower_width / 2. { pos.x - dist } else { pos.x + dist };
        if (x as f64) < min {
            x = min as f32;
        }
        if (x as f64) > max {
            x = max as f32;
        }
        Vec2f::new(x, pos.y)
    }

    /// `; CP TOOLCHANGE START` and the note that follows it, 2362-2369 and 3532-3540.
    fn begin_toolchange(&self, writer: &mut WipeTowerWriter) {
        writer.append(";--------------------\n; CP TOOLCHANGE START\n").comment_with_value(" toolchange #", self.m_num_tool_changes + 1); // the number is zero-based
    }

    /// 2433-2440 and 3605-3612
    fn end_toolchange(&self, writer: &mut WipeTowerWriter) {
        writer
            .speed_override_restore()
            .feedrate(self.m_travel_speed * 60.)
            .flush_planner_queue()
            .reset_extruder()
            .append("; CP TOOLCHANGE END\n;------------------\n\n\n");
    }

    /// WipeTower.cpp:2322-2447 `tool_change(-1)`: the unload after the last layer.
    pub fn final_purge(&self) -> ToolChangeResult {
        let mut writer = self.new_writer(self.m_layer_height, self.m_perimeter_width, self.m_extrusion_flow, self.m_current_tool);
        self.begin_toolchange(&mut writer);
        writer.speed_override_backup().speed_override(100);
        self.end_toolchange(&mut writer);
        self.construct_tcr(writer, self.m_current_tool, false, true, 0., false)
    }

    /// WipeTower.cpp:3499-3620
    pub(super) fn tool_change_new(&mut self, new_tool: usize, solid_toolchange: bool, solid_nozzlechange: bool) -> ToolChangeResult {
        self.m_nozzle_change_result.gcode.clear();
        let old_tool = self.m_current_tool;
        // If it is the last layer and exceeds the printable height, cancel ramming
        if self.is_need_ramming(old_tool, new_tool, self.m_cur_layer_id) && self.is_valid_last_layer(old_tool, self.m_cur_layer_id, self.m_z_pos) {
            let extruder_change = !self.is_same_extruder(old_tool, new_tool, self.m_cur_layer_id);
            self.m_nozzle_change_result = self.ramming(old_tool, new_tool, solid_nozzlechange, extruder_change);
        }

        let planned = self.layer_info().tool_changes.iter().find(|tool_change| tool_change.new_tool == new_tool);
        let (wipe_length, wipe_depth, purge_volume) =
            planned.map_or((0., 0., 0.), |b| (b.wipe_length, b.required_depth - b.nozzle_change_depth, b.purge_volume));
        self.m_current_tool = new_tool;
        let Some(block) = self.get_block_by_category(self.current_filament().category) else {
            return ToolChangeResult::default();
        };
        self.m_cur_block = Some(block);
        let pw = self.m_perimeter_width;
        let cleaning_box =
            BoxCoordinates::from_pos(Vec2f::new(pw, self.m_wipe_tower_blocks[block].cur_depth), self.m_wipe_tower_width - 2. * pw, wipe_depth);

        let mut writer = self.new_writer(self.m_layer_height, pw, self.m_extrusion_flow, new_tool);
        self.begin_toolchange(&mut writer);
        // Both are the new filament, as the current tool is.
        let material = &self.current_filament().material;
        writer.append(&format!("; material : {material} -> {material}\n;--------------------\n"));

        writer.speed_override_backup().speed_override(100);

        let initial_position = self.get_next_pos(&cleaning_box, wipe_length, solid_toolchange);
        writer.set_initial_position(initial_position, self.m_wipe_tower_width, self.m_wipe_tower_depth, 0.);

        writer.append(&format!(";{}\n", tag(ETags::WipeTowerStart)));
        self.toolchange_change(&mut writer, new_tool); // Change the tool, set a speed override for soluble and flex materials.
        self.toolchange_wipe_new(&mut writer, &cleaning_box, wipe_length, solid_toolchange);

        writer.append(&format!(";{}\n", tag(ETags::WipeTowerEnd)));
        self.m_num_tool_changes += 1;

        let block = &mut self.m_wipe_tower_blocks[block];
        block.cur_depth += wipe_depth;
        block.last_filament_change_id = Some(new_tool);

        // BBS
        self.end_toolchange(&mut writer);
        self.construct_tcr(writer, old_tool, false, true, purge_volume, solid_toolchange)
    }

    /// WipeTower.cpp:2717-2750
    fn toolchange_change(&self, writer: &mut WipeTowerWriter, new_tool: usize) {
        // This is where we want to place the custom gcodes. We will use placeholders for this.
        // These will be substituted by the actual gcodes when the gcode is generated.
        writer.append("[filament_end_gcode]\n");
        // Lift to the layer Z so change_filament_gcode can't hit taller printed parts.
        writer.append("[restore_layer_z_before_toolchange]\n");
        writer.append("[change_filament_gcode]\n");

        // The toolchange Tn command will be inserted later, only in case that the user does
        // not provide a custom toolchange gcode.
        writer.set_tool(new_tool); // This outputs nothing, the writer just needs to know the tool has changed.
        writer.append("[filament_start_gcode]\n");

        writer.flush_planner_queue();
    }

    /// WipeTower.cpp:3622-3819, for extruder change and nozzle change. The current filament is the old one.
    fn ramming(&mut self, old_filament_id: usize, new_filament_id: usize, solid_infill: bool, extruder_change: bool) -> NozzleChangeResult {
        let (pw, ncw) = (self.m_perimeter_width, self.m_nozzle_change_perimeter_width);
        let layer_id = self.m_cur_layer_id;
        let x_offset = pw + (ncw - pw) / 2.;
        let nozzle_change_box_width = self.m_wipe_tower_width - 2. * x_offset;
        let planned = self.layer_info().tool_changes.iter().find(|tool_change| tool_change.new_tool == new_filament_id);
        let (mut nozzle_change_line_count, nozzle_change_depth) =
            planned.map_or((0, 0.), |b| ((b.nozzle_change_length / nozzle_change_box_width).ceil() as i32, b.nozzle_change_depth));
        let (old_nozzle_id, new_nozzle_id) = (self.get_nozzle_id(old_filament_id, layer_id), self.get_nozzle_id(new_filament_id, layer_id));
        let nozzle_change_line = |tag: &str| format!(";{tag} OF{old_filament_id} NF{new_filament_id} ON{old_nozzle_id} NN{new_nozzle_id}\n");
        let m632 = format_line_m632(new_filament_id, self.m_multi_nozzle_group_result.is_support_dynamic_nozzle_map().then_some(new_nozzle_id));

        let nz_extrusion_flow = self.nozzle_change_extrusion_flow(self.m_layer_height);
        let mut writer = self.new_writer(self.m_layer_height, ncw, nz_extrusion_flow, old_filament_id);

        let Some(block) = self.get_block_by_category(self.m_filpar[old_filament_id].category) else {
            return NozzleChangeResult::default();
        };
        self.m_cur_block = Some(block);

        let first_layer = self.is_first_layer();
        let dy = if first_layer || solid_infill { ncw } else { self.layer_info().extra_spacing * self.get_block_gap_width(old_filament_id, true) };
        let cleaning_box = BoxCoordinates::from_pos(
            Vec2f::new(x_offset, self.m_wipe_tower_blocks[block].cur_depth + (ncw - pw) / 2.),
            nozzle_change_box_width,
            nozzle_change_depth,
        );
        let initial_position = cleaning_box.ld;
        writer.set_initial_position(initial_position, self.m_wipe_tower_width, self.m_wipe_tower_depth, 0.);

        // --- Nozzle change preamble: notify firmware + precool ---
        writer.append(&nozzle_change_line(NOZZLE_CHANGE_START_TAG));
        let par = &self.m_filpar[old_filament_id];
        let extruder_id = self.get_extruder_id(old_filament_id, layer_id);
        if !extruder_change {
            writer.append(&m632);
            if par.precool_target_temp_nc != 0 {
                writer.format_line_m104(par.precool_target_temp_nc, extruder_id).append("M106 S255\n");
            }
            writer.append("M633\n");
        }

        let mut result = NozzleChangeResult { is_extruder_change: extruder_change, origin_start_pos: initial_position, ..Default::default() };
        if nozzle_change_line_count > 0 {
            let max_e_ramming_speed = if extruder_change { par.max_e_ramming_speed.0 } else { par.max_e_ramming_speed.1 };
            let mut nozzle_change_speed = 60. * max_e_ramming_speed / nz_extrusion_flow;
            if solid_infill {
                nozzle_change_speed = cpp_min(40. * 60., nozzle_change_speed);
                let depth = cleaning_box.ru.y - cleaning_box.rd.y + (ncw - pw) / 2.;
                nozzle_change_line_count = (EPSILON + (depth / ncw) as f64).floor() as i32;
            }
            let bridge_flow = self.nozzle_change_extrusion_flow(BRIDGE_HEIGHT);
            let mut bridge_speed = cpp_min(60. * max_e_ramming_speed / bridge_flow, nozzle_change_speed);

            let (xl, xr) = (cleaning_box.ld.x, cleaning_box.rd.x);
            if extruder_change {
                // BBS:nozzle change does not require forcing a cooldown to a specific temperature.
                let ramming_length = nozzle_change_line_count as f32 * (xr - xl);
                // -1: the filament is not in this layer's nozzle map.
                let of_extruder = |times: &[f32]| usize::try_from(extruder_id).map_or(0., |extruder| times[extruder]);
                let (precool_t, precool_t_first_layer) = (of_extruder(&par.precool_t), of_extruder(&par.precool_t_first_layer));
                let time = if first_layer && precool_t_first_layer as f64 > EPSILON { precool_t_first_layer } else { precool_t };
                if time as f64 > EPSILON {
                    let per_cooling_max_speed = ramming_length / time * 60.;
                    nozzle_change_speed = cpp_min(nozzle_change_speed, per_cooling_max_speed);
                    bridge_speed = cpp_min(bridge_speed, per_cooling_max_speed);
                }
            }

            let limit_ramming = if extruder_change { LimitFlow::LimitRammingFlow } else { LimitFlow::LimitRammingFlowNc };
            let layer_height = self.m_layer_height as f64;
            let mut left_to_right = true;
            for i in 0.. {
                let bridging = self.need_thick_bridge_flow(writer.y());
                if bridging {
                    writer.set_extrusion_flow(bridge_flow).change_analyzer_layer_height(0.2);
                }
                writer.extrude_limited(if left_to_right { xr } else { xl }, writer.y(), if bridging { bridge_speed } else { nozzle_change_speed }, limit_ramming);
                let is_last = i == nozzle_change_line_count - 1 || writer.y() + dy - cleaning_box.ru.y + (ncw + pw) / 2. > EPSILON as f32;
                if bridging {
                    if !is_last {
                        writer.set_extrusion_flow(nz_extrusion_flow);
                    }
                    writer.change_analyzer_layer_height(layer_height);
                }
                if is_last {
                    break;
                }
                writer.extrude_limited(writer.x(), writer.y() + dy, nozzle_change_speed, limit_ramming);
                left_to_right = !left_to_right;
            }

            writer.set_extrusion_flow(nz_extrusion_flow);
            // --- Post-ramming: re-arm nozzle change for travel phase ---
            if !extruder_change {
                writer.append(&m632);
            }

            if self.is_need_reverse_travel(old_filament_id, extruder_change) {
                let time = if extruder_change { par.ramming_travel_time.0 } else { par.ramming_travel_time.1 };
                reverse_travel(&mut writer, (xl, xr), pw, dy, !left_to_right, nozzle_change_line_count, nozzle_change_speed, time);
            } else {
                let pos = writer.pos_rotated();
                result.wipe_path = vec![pos, Vec2f::new(if left_to_right { 0. } else { self.m_wipe_tower_width }, pos.y)];
            }
            if !extruder_change {
                writer.append("M633\n");
            }

            self.m_left_to_right = left_to_right;
            let block = &mut self.m_wipe_tower_blocks[block];
            block.cur_depth += nozzle_change_depth;
            block.last_nozzle_change_id = Some(old_filament_id);
        }

        writer.append(&nozzle_change_line(NOZZLE_CHANGE_END_TAG));

        result.start_pos = writer.start_pos_rotated();
        result.end_pos = writer.pos_rotated();
        result.gcode = writer.into_gcode().0;
        result
    }

    /// WipeTower.cpp:4230-4425
    fn toolchange_wipe_new(&mut self, writer: &mut WipeTowerWriter, cleaning_box: &BoxCoordinates, wipe_length: f32, solid_tool_toolchange: bool) {
        let first_layer = self.is_first_layer();
        let pw = self.m_perimeter_width;
        let par = self.current_filament();
        writer
            .set_extrusion_flow(self.m_extrusion_flow * if first_layer { self.m_first_layer_flow_ratio } else { 1. })
            .append(&format!(";{TOOLCHANGE_WIPE_TAG} CT{} FL{}\n", solid_tool_toolchange as i32, first_layer as i32));
        if !self.m_nozzle_change_result.gcode.is_empty() {
            writer.change_analyzer_line_width(pw);
        }

        // BBS: add the note for gcode-check, when the flow changed, the width should follow the change
        if first_layer {
            writer.change_analyzer_line_width(self.m_first_layer_flow_ratio * pw);
        }

        let (xl, xr) = (cleaning_box.ld.x, cleaning_box.rd.x);
        let mut x_to_wipe = if solid_tool_toolchange { f32::MAX } else { wipe_length };
        let dy = if first_layer || solid_tool_toolchange {
            pw
        } else {
            self.layer_info().extra_spacing * self.get_block_gap_width(self.m_current_tool, false)
        };
        let target_speed = if solid_tool_toolchange {
            self.m_contact_speed
        } else if first_layer {
            cpp_min(self.m_first_layer_speed * 60., self.m_max_speed)
        } else {
            self.m_max_speed
        };
        let wipe_speed_map = [
            0.33 * target_speed,
            0.375 * target_speed,
            0.458 * target_speed,
            0.875 * target_speed,
            cpp_min(target_speed, 0.875_f32.mul_add(target_speed, 50.)),
        ];

        let mut left_to_right = (self.m_cur_layer_id + 3) % 4 >= 2;
        let is_from_up = self.m_cur_layer_id % 2 == 1;

        let should_heating = par.filament_cooling_before_tower as f64 > EPSILON && !solid_tool_toolchange && !first_layer;
        for i in 0.. {
            let wipe_speed = wipe_speed_map[usize::min(i, wipe_speed_map.len() - 1)];

            let need_change_flow = self.need_thick_bridge_flow(writer.y());
            // BBS: check the bridging area and use the bridge flow
            if need_change_flow {
                writer.set_extrusion_flow(self.extrusion_flow(BRIDGE_HEIGHT)).change_analyzer_layer_height(0.2);
            }

            let line_end = if left_to_right { xr } else { xl };
            // BBS: add ironing after extruding start. A contact layer has none.
            if i == 0 && self.m_use_gap_wall && !solid_tool_toolchange {
                self.iron_line_start(writer, line_end, left_to_right, wipe_speed);
            }
            if i == 0 && should_heating {
                writer.format_line_m104(par.nozzle_temperature, self.get_extruder_id(self.m_current_tool, self.m_cur_layer_id));
            }
            writer.extrude(line_end, writer.y(), wipe_speed);

            // BBS: recover the flow in non-bridging area
            if need_change_flow {
                writer.set_extrusion_flow(self.m_extrusion_flow).change_analyzer_layer_height(self.m_layer_height as f64);
            }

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
            left_to_right = !left_to_right;
        }

        let end = writer.pos();
        writer.add_wipe_point(end).add_wipe_point(Vec2f::new(if left_to_right { 0. } else { self.m_wipe_tower_width }, end.y));

        let is_last_change = self.layer_info().tool_changes.last().is_some_and(|last| last.new_tool == self.m_current_tool);
        self.m_left_to_right = left_to_right == is_last_change;

        writer.set_extrusion_flow(self.m_extrusion_flow); // Reset the extrusion flow.
        // BBS: add the note for gcode-check when the flow changed
        if first_layer {
            writer.change_analyzer_line_width(pw);
        }
    }

    /// WipeTower.cpp:4361-4376 and 4380-4395: irons the start of the first line of a wipe.
    fn iron_line_start(&self, writer: &mut WipeTowerWriter, line_end: f32, left_to_right: bool, wipe_speed: f32) {
        let par = self.current_filament();
        let (retract_length, retract_speed) = (par.retract_length, par.retract_speed * 60.);
        // The sum with the overlap of the infill, which is zero, is one of doubles.
        let dx = (line_end as f64 - writer.x() as f64) as f32;
        let ironing_length = cpp_min(dx.abs(), 3.);
        let forward = if left_to_right { ironing_length } else { -ironing_length };
        writer.extrude(writer.x() + forward, writer.y(), wipe_speed);
        writer.retract(retract_length, retract_speed);
        writer.travel((writer.x() as f64 - 1.5 * forward as f64) as f32, writer.y(), 600.);
        if self.m_flat_ironing {
            writer.travel(writer.x() + 0.5 * forward, writer.y(), 240.);
            let pos = Vec2f::new(writer.x() + forward, writer.y());
            writer.spiral_flat_ironing(writer.pos(), par.flat_iron_area, self.m_perimeter_width, FLAT_IRON_SPEED);
            writer.travel_to(pos, wipe_speed);
        } else {
            writer.travel((writer.x() as f64 + 1.5 * forward as f64) as f32, writer.y(), 240.);
        }
        writer.retract(-retract_length, retract_speed);
    }
}

/// WipeTower.cpp:3771-3800: travels back over the lines of the ramming, for as long as the filament needs.
#[allow(clippy::too_many_arguments)]
fn reverse_travel(
    writer: &mut WipeTowerWriter,
    (xl, xr): (f32, f32),
    pw: f32,
    dy: f32,
    mut left_to_right: bool,
    line_count: i32,
    mut nozzle_change_speed: f32,
    ramming_travel_time: f32,
) {
    nozzle_change_speed *= 2.; // due to nozzle change 2 perimeter
    let line_length = xr - xl - 2. * pw;
    let mut need_reverse_travel_dis = ramming_travel_time * nozzle_change_speed / 60.;
    let real_travel_dis = line_count as f32 * line_length;
    if real_travel_dis < need_reverse_travel_dis {
        nozzle_change_speed *= real_travel_dis / need_reverse_travel_dis;
    }
    writer.travel(writer.x(), writer.y() + dy / 2., 0.);

    for i in 0.. {
        need_reverse_travel_dis -= line_length;
        let offset_dis = if need_reverse_travel_dis < 0. { -need_reverse_travel_dis } else { 0. };
        writer.travel(if left_to_right { xr - pw - offset_dis } else { xl + pw + offset_dis }, writer.y(), nozzle_change_speed);
        if (need_reverse_travel_dis as f64) < EPSILON || i == line_count - 1 {
            break;
        }
        writer.travel(writer.x(), writer.y() - dy, 0.);
        left_to_right = !left_to_right;
    }
}
