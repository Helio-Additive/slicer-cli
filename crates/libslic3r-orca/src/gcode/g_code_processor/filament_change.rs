//! The changes of the filament (GCodeProcessor.cpp:7252-7705, ElegooGCodeProcessorHelper.cpp): what they add to the time, and
//! which filament, extruder and nozzle the G-code is at.

use super::*;
use crate::print_config::get_config_index_base;
use libslic3r::multi_nozzle_utils::{LayeredNozzleGroupResult, NozzleInfo};
use std::sync::Arc;

/// The `H<nozzle>` of a line that selects a filament.
pub(super) fn nozzle_of(line: &GCodeLine) -> Option<i32> {
    line.has_value(b'H').map(|nozzle| nozzle as i32).filter(|id| *id != -1)
}

impl GCodeProcessor {
    // GCodeProcessor.cpp:8541-8569. With `force_initialize`, which is the default, the first one stands for none.
    pub(super) fn filament_id(&self) -> usize {
        self.m_filament_id[self.extruder_id()].map_or(0, usize::from)
    }

    pub(super) fn last_filament_id(&self) -> usize {
        self.m_last_filament_id[self.extruder_id()].map_or(0, usize::from)
    }

    pub(super) fn extruder_id(&self) -> usize {
        self.m_extruder_id.map_or(0, usize::from)
    }

    /// `get_filament_id(false)`
    fn current_filament(&self) -> Option<u8> {
        self.m_filament_id[self.m_extruder_id? as usize]
    }

    /// GCodeProcessor.cpp:7260-7263
    pub(super) fn process_t_line(&mut self, line: &GCodeLine) {
        self.process_t(line.cmd(), nozzle_of(line));
    }

    /// GCodeProcessor.cpp:7307-7343
    pub(super) fn process_t(&mut self, command: &str, nozzle_id: Option<i32>) {
        // std::from_chars: the leading digits; a number that does not fit leaves the 0 it was set to.
        let digits = command[1..].bytes().take_while(u8::is_ascii_digit).count();
        if digits == 0 {
            return;
        }
        let eid = command[1..1 + digits].parse::<u32>().unwrap_or(0);

        if eid > 254 {
            // BBS: T255, T1000 and T1100 is used as special command for BBL machine and does not cost time. return directly
            // Orca: T1001 (hotend-type detection) and T65535/T65279 (AMS unload virtual-tool selects, paired with
            // M620/M621 S65535/S65279) are firmware opcodes emitted verbatim by BBL machine start/end g-code, not
            // real tool changes - whitelist them so the time estimator stops flagging these valid lines.
            let marlin = matches!(self.m_flavor, GCodeFlavor::GcfMarlinLegacy | GCodeFlavor::GcfMarlinFirmware);
            if !(marlin && matches!(eid, 1000 | 1100 | 255 | 1001 | 65279 | 65535)) {
                log::error!("Invalid T command ({command}).");
            }
        } else if eid as usize >= self.m_result.filaments_count {
            log::error!("Invalid T command ({command}).");
        } else {
            self.process_filament_change_to_nozzle(eid as usize, nozzle_id);
        }
    }

    /// GCodeProcessor.cpp:7362-7421. Surface a per-filament nozzle grouping onto m_result when reprocessing an
    /// already-generated g-code.
    pub(super) fn ensure_nozzle_group_result(&mut self) {
        if self.m_nozzle_group_result.is_none() {
            let filament_count = self.m_result.filaments_count.max(1).max(self.m_filament_maps.len());
            let mut filament_map = self.m_filament_maps.clone();
            filament_map.resize(filament_count, self.m_filament_maps.first().copied().unwrap_or(0));
            let one_based = filament_map.iter().all(|value| *value >= 1);
            for value in &mut filament_map {
                *value = (*value - i32::from(one_based)).max(0);
            }

            let max_extruder_id = filament_map.iter().copied().max().unwrap_or(0);
            let nozzle_list: Vec<NozzleInfo> = (0..=max_extruder_id)
                .map(|extruder_id| NozzleInfo {
                    // format_diameter_to_str(DEFAULT_TOOLPATH_WIDTH)
                    diameter: "0.4".to_string(),
                    extruder_id,
                    group_id: extruder_id,
                    ..Default::default()
                })
                .collect();
            let used_filaments: Vec<u32> = (0..filament_count as u32).collect();
            let Some(result) = LayeredNozzleGroupResult::create(&filament_map, &nozzle_list, &used_filaments) else { return };
            self.m_nozzle_group_result = Some(Arc::new(result));
        }
        self.m_result.nozzle_group_result = self.m_nozzle_group_result.clone();
    }

    /// GCodeProcessor.cpp:7423-7440: whether the printer can change the nozzle without the filament or the other way round.
    fn use_multi_nozzle_change_time_model(&self) -> bool {
        self.m_nozzle_diameter.len() > 1 || self.m_extruder_max_nozzle_count.iter().any(|count| *count > 1)
    }

    /// GCodeProcessor.cpp:7442-7468 `process_filament_change(int id, int nozzle_id)`. The richer hotend-change time model. It
    /// resolves the target nozzle from the nozzle-grouping result (by the H<nozzle> id when present, else the filament's first
    /// nozzle) and splits the change into three independent costs — physical-extruder switch, nozzle-in-extruder change, and
    /// filament-in-nozzle change.
    ///
    /// The statistics of the times and of the changes of the extruder are left out: only the preview shows them.
    pub(super) fn process_filament_change_to_nozzle(&mut self, id: usize, nozzle_id: Option<i32>) {
        // Gate: outside the multi-nozzle context, or when the nozzle-grouping result is not available, run the existing
        // single-arg model. While a print is exported the result has none yet.
        let Some(group) = self.m_result.nozzle_group_result.clone().filter(|_| self.use_multi_nozzle_change_time_model()) else {
            if let Some(info) = self.m_nozzle_group_result.as_ref().and_then(|group| resolve_target_nozzle(group, id, nozzle_id)) {
                self.m_nozzle_status_recorder.set_nozzle_status(info.group_id, id as i32, info.extruder_id);
            }
            self.process_filament_change(id);
            return;
        };

        let prev_extruder_id = self.m_extruder_id;
        let prev_filament_id = self.current_filament();
        // A same-filament re-select with no explicit nozzle target costs nothing.
        if prev_filament_id == Some(id as u8) && nozzle_id.is_none() {
            return;
        }
        if let Some(extruder) = prev_extruder_id {
            self.m_last_filament_id[extruder as usize] = prev_filament_id;
        }

        // Resolve the destination nozzle: by explicit H<nozzle> id first, else the filament's first nozzle.
        let Some(target) = resolve_target_nozzle(&group, id, nozzle_id) else { return };
        let recorder = &self.m_nozzle_status_recorder;
        let old_nozzle_id_in_extruder = recorder.get_nozzle_in_extruder(target.extruder_id);
        let old_filament_in_nozzle = recorder.get_filament_in_nozzle(target.group_id);
        let old_filament_in_extruder = recorder.get_filament_in_nozzle(old_nozzle_id_in_extruder);

        let filament_in_nozzle_change = id as i32 != old_filament_in_nozzle;

        // Orca: attribute the accumulated volume usage to the OLD extruder before switching state.
        if prev_extruder_id.is_some() {
            self.process_filaments(CustomGCodeType::ToolChange);
        }

        let mut extra_time = 0.0f32;
        if prev_extruder_id.is_some_and(|extruder| extruder as i32 != target.extruder_id) {
            extra_time += self.m_time_processor.machine_tool_change_time;
        }
        if target.group_id != old_nozzle_id_in_extruder || filament_in_nozzle_change {
            if old_filament_in_extruder >= 0 {
                extra_time += self.get_filament_unload_time();
            }
            self.m_time_processor.extruder_unloaded = false;
            extra_time += self.get_filament_load_time();
            if filament_in_nozzle_change && old_filament_in_nozzle != -1 {
                self.m_result.print_statistics.total_flush_filament_changes += 1;
            }
        }
        if prev_filament_id.is_some() {
            self.m_result.print_statistics.total_filament_changes += 1;
        }

        self.m_filament_id[target.extruder_id as usize] = Some(id as u8);
        self.m_extruder_id = Some(target.extruder_id as u8);

        // Record the resulting nozzle/extruder occupancy so the next change can classify itself.
        self.m_nozzle_status_recorder.set_nozzle_status(target.group_id, id as i32, target.extruder_id);

        self.store_tool_change(id, extra_time);
    }

    /// GCodeProcessor.cpp:7580-7705 `process_filament_change(int id)`
    fn process_filament_change(&mut self, id: usize) {
        let prev_extruder_id = self.m_extruder_id;
        let prev_filament_id = self.current_filament();
        let next_extruder_id = self.m_filament_maps.get(id).map_or(0, |extruder| *extruder as u8);
        let next_filament_id = Some(id as u8);
        let next = next_extruder_id as usize;
        let mut extra_time = 0.0f32;

        if prev_filament_id == next_filament_id {
            return;
        }

        if let Some(extruder) = prev_extruder_id {
            self.m_last_filament_id[extruder as usize] = prev_filament_id;
        }

        if prev_extruder_id == Some(next_extruder_id) {
            // don't need extruder change
            self.process_filaments(CustomGCodeType::ToolChange);
            self.m_filament_id[next] = next_filament_id;
            self.m_result.print_statistics.total_filament_changes += 1;
            extra_time += self.get_filament_unload_time();
            self.m_time_processor.extruder_unloaded = false;
            extra_time += self.get_filament_load_time();
        } else if prev_extruder_id.is_none() {
            // initialize
            self.m_used_filaments.on_toolchange();
            self.m_extruder_id = Some(next_extruder_id);
            self.m_filament_id[next] = next_filament_id;
            self.m_time_processor.extruder_unloaded = false;
            extra_time += self.get_filament_load_time();
        } else {
            // first process cache generated by last extruder
            self.process_filaments(CustomGCodeType::ToolChange);
            // switch to current extruder
            self.m_extruder_id = Some(next_extruder_id);
            let last_filament_id = self.m_last_filament_id[next];
            if last_filament_id.is_none() {
                // no filament in current extruder
                self.m_filament_id[next] = next_filament_id;
                self.m_time_processor.extruder_unloaded = false;
                extra_time += self.get_filament_load_time();
            } else if last_filament_id != next_filament_id {
                // need to change filament
                self.m_filament_id[next] = next_filament_id;
                self.m_result.print_statistics.total_filament_changes += 1;
                extra_time += self.get_filament_unload_time();
                self.m_time_processor.extruder_unloaded = false;
                extra_time += self.get_filament_load_time();
            }
            extra_time += self.m_time_processor.machine_tool_change_time;
        }

        self.store_tool_change(id, extra_time);
    }

    /// The end of both models of the change. Store the tool-change move first, then attribute the filament-change delay to it
    /// rather than to whichever motion block happens to be pending.
    fn store_tool_change(&mut self, id: usize, extra_time: f32) {
        self.m_cp_color.current = self.m_extruder_colors[id];

        self.store_move_vertex(EMoveType::ToolChange);

        // Construct a zero-distance time block for the tool-change move on each enabled
        // machine so the synchronize below can land the delay on it.
        let mut block = TimeBlock {
            move_id: self.m_result.moves.len() - 1,
            move_type: EMoveType::ToolChange,
            skippable_type: self.m_skippable_type,
            layer_id: self.m_layer_id.max(1),
            g1_line_id: self.m_g1_line_id,
            prepare_stage: self.m_processing_start_custom_gcode,
            ..Default::default()
        };
        block.calculate_trapezoid();
        for machine in self.m_time_processor.machines.iter_mut().filter(|machine| machine.enabled) {
            machine.blocks.push(block.clone());
        }

        self.simulate_st_synchronize(extra_time, EMoveType::ToolChange);
        self.m_machine_config_idx = self.get_machine_config_idx();
    }

    /// GCodeProcessor.cpp:7943-7961. Machine slot of the nozzle currently mounted in the active extruder.
    fn get_machine_config_idx(&self) -> usize {
        let (Some(group), Some(extruder_id)) = (&self.m_nozzle_group_result, self.m_extruder_id) else { return 0 };
        let nozzle_id = self.m_nozzle_status_recorder.get_nozzle_in_extruder(extruder_id as i32);
        let result = &self.m_result;
        // Orca: bounds guard — a stale grouping context after a printer swap must not index OOB.
        let (Some(nozzle), Some(extruder_type)) = (group.get_nozzle_from_id(nozzle_id), result.extruder_types.get(extruder_id as usize))
        else {
            return 0;
        };
        let idx = get_config_index_base(
            nozzle.volume_type as i32,
            *extruder_type as i32,
            extruder_id as i32 + 1,
            &result.printer_extruder_variant,
            &result.printer_extruder_id,
        );
        idx.max(0) as usize
    }

    // GCodeProcessor.cpp:8187-8200 `get_filament_load_time` and `get_filament_unload_time`. BBS: change load time to machine
    // config and all extruder has same value
    pub(super) fn get_filament_load_time(&self) -> f32 {
        if self.m_time_processor.extruder_unloaded {
            0.0
        } else {
            self.m_time_processor.filament_load_times
        }
    }

    pub(super) fn get_filament_unload_time(&self) -> f32 {
        if self.m_time_processor.extruder_unloaded {
            0.0
        } else {
            self.m_time_processor.filament_unload_times
        }
    }

    /// GCodeProcessor.cpp:8281-8296
    pub(super) fn process_filaments(&mut self, code: CustomGCodeType) {
        if code == CustomGCodeType::ColorChange {
            self.m_used_filaments.process_color_change_cache();
        }

        if code == CustomGCodeType::ToolChange {
            let filament_id = self.filament_id();
            self.m_used_filaments.process_model_cache(filament_id);
            self.m_used_filaments.process_wipe_tower_cache(filament_id);
            self.m_used_filaments.process_support_cache(filament_id);
            self.m_used_filaments.process_total_volume_cache(filament_id);
            self.m_used_filaments.on_toolchange();
            // BBS: reset remaining filament
            let last_extruder_id = self.extruder_id();
            self.m_remaining_volume[last_extruder_id] = self.m_nozzle_volume.get(last_extruder_id).copied().unwrap_or(0.0);
        }
    }

    /// GCodeProcessor.cpp:2951-2955 and ElegooGCodeProcessorHelper.cpp:145-199: the change of the filament the firmware of
    /// Elegoo runs by itself.
    pub(super) fn process_m6211(&mut self, line: &GCodeLine) {
        if !self.m_printer_model.get(..6).is_some_and(|brand| brand.eq_ignore_ascii_case("elegoo")) {
            return;
        }
        let Some(length) = line.has_value(b'L').filter(|length| *length > 0.0) else { return };
        let Some(t) = line.has_value(b'T').filter(|t| *t >= 0.0) else { return };
        let filament_id = t.round() as usize;
        if filament_id >= self.m_result.filaments_count {
            return;
        }
        let extruder_id = self.m_filament_maps.get(filament_id).map_or(Some(0), |extruder| usize::try_from(*extruder).ok());

        let new_extruder_temp = line.has_value(b'S');
        if let (Some(new_temp), Some(temp)) = (new_extruder_temp, extruder_id.and_then(|id| self.m_extruder_temps.get_mut(id))) {
            *temp = new_temp;
        }

        let m6211_time = estimate_m6211_time(line, &self.m_printer_model, length, new_extruder_temp.unwrap_or(0.0), &self.m_start_position);
        let curr_filament_id = self.current_filament().map(usize::from);

        self.m_time_processor.filament_unload_times = 0.0;
        self.m_time_processor.filament_load_times = m6211_time;
        self.process_filament_change(filament_id);

        let Some(extruder_id) = extruder_id.filter(|id| *id < self.m_remaining_volume.len()) else { return };
        let remaining_volume = self.m_nozzle_volume.get(extruder_id).copied().unwrap_or(0.0);
        let diameters = &self.m_result.filament_diameters;
        let filament_diameter = diameters.get(filament_id).or(diameters.last()).copied().unwrap_or_default();
        let volume_flushed_filament = PI as f32 * sqr(0.5 * filament_diameter) * length;

        if volume_flushed_filament >= remaining_volume {
            if let Some(curr_filament_id) = curr_filament_id.filter(|id| *id != filament_id) {
                self.m_used_filaments.update_flush_per_filament(curr_filament_id, remaining_volume);
            }
            self.m_used_filaments.update_flush_per_filament(filament_id, volume_flushed_filament - remaining_volume);
            self.m_remaining_volume[extruder_id] = 0.0;
        } else {
            self.m_used_filaments.update_flush_per_filament(filament_id, volume_flushed_filament);
            self.m_remaining_volume[extruder_id] -= volume_flushed_filament;
        }
    }
}

/// GCodeProcessor.cpp:7455-7468
fn resolve_target_nozzle(group: &LayeredNozzleGroupResult, id: usize, nozzle_id: Option<i32>) -> Option<NozzleInfo> {
    nozzle_id
        .and_then(|nozzle_id| group.get_nozzle_from_id(nozzle_id))
        .or_else(|| group.get_nozzles_for_filament(id as i32).into_iter().next())
}

// ElegooGCodeProcessorHelper.cpp:23-143

fn clamped_param(line: &GCodeLine, axis: u8, default_value: f32, min_value: f32, max_value: f32) -> f32 {
    line.has_value(axis).unwrap_or(default_value).clamp(min_value, max_value)
}

fn extrusion_time(e_length: f32, feedrate: f32) -> f32 {
    if feedrate > 0.0 && e_length > 0.0 {
        e_length / feedrate * 60.0
    } else {
        0.0
    }
}

fn retract_time(e_length: f32) -> f32 {
    extrusion_time(e_length.max(0.0), 1800.0)
}

fn s819_time(e_length: f32, feedrate: f32) -> f32 {
    let tail_length = e_length.max(0.0).min(10.0);
    let main_length = (e_length - tail_length).max(0.0);
    extrusion_time(main_length, feedrate) + extrusion_time(tail_length, 400.0)
}

fn estimate_m6211_time(line: &GCodeLine, printer_model: &str, length: f32, new_extruder_temp: f32, position: &AxisCoords) -> f32 {
    let is = |models: [&str; 2]| models.iter().any(|model| printer_model.eq_ignore_ascii_case(model));
    if is(["Elegoo Centauri Carbon", "Elegoo Centauri"]) {
        m6211_time_for_centauri_carbon(line, length, position)
    } else if is(["Elegoo Centauri Carbon 2", "Elegoo Centauri 2"]) {
        m6211_time_for_centauri_carbon_2(line, length, new_extruder_temp)
    } else {
        0.0
    }
}

fn m6211_time_for_centauri_carbon(line: &GCodeLine, length: f32, position: &AxisCoords) -> f32 {
    const MAX_SEGMENT_LENGTH: f32 = 73.0;
    const WIPE_AFTER_FLUSH_TIME: f32 = 2.8;
    const MAIN_FEEDRATE: f32 = 500.0;
    const TAIL_FEEDRATE: f32 = 400.0;
    const TRAVEL_FEEDRATE: f32 = 5000.0;
    const PARKING_X: f64 = 256.0;
    const PARKING_Y: f64 = 0.0;

    let flush_length = length.clamp(10.0, 1000.0);
    let cool_time = clamped_param(line, b'P', 5000.0, 0.0, 20000.0) * 0.001;
    let travel_time = ((position[Y] - PARKING_Y).abs() + (position[X] - PARKING_X).abs()) as f32 / TRAVEL_FEEDRATE * 60.0;

    let mut m6211_time = 18.2 + travel_time;

    let mut remaining_flush_length = flush_length;
    while remaining_flush_length > 0.0 {
        let segment_length = remaining_flush_length.min(MAX_SEGMENT_LENGTH);
        remaining_flush_length -= segment_length;
        m6211_time += if segment_length >= MAX_SEGMENT_LENGTH {
            extrusion_time(30.0, MAIN_FEEDRATE)
                + extrusion_time(35.0, MAIN_FEEDRATE)
                + extrusion_time(10.0, TAIL_FEEDRATE)
                + extrusion_time(2.0, TAIL_FEEDRATE)
                + cool_time
                + WIPE_AFTER_FLUSH_TIME
        } else {
            extrusion_time(segment_length, MAIN_FEEDRATE) + extrusion_time(2.0, TAIL_FEEDRATE) + cool_time + WIPE_AFTER_FLUSH_TIME
        };
    }

    m6211_time
}

fn m6211_time_for_centauri_carbon_2(line: &GCodeLine, length: f32, new_extruder_temp: f32) -> f32 {
    const E_FLUSH_DIST: f32 = 15.0;
    const WIPE_AFTER_FLUSH_TIME: f32 = 5.0;
    const COOLING_RATE: f32 = 1.36;

    let flush_length = length.clamp(10.0, 1000.0);
    let flush_length_single = clamped_param(line, b'K', 75.0, 10.0, 300.0);
    let old_filament_e_feedrate = clamped_param(line, b'M', 300.0, 10.0, 600.0);
    let new_filament_e_feedrate = clamped_param(line, b'N', 300.0, 10.0, 600.0);
    let cool_time = clamped_param(line, b'P', 3000.0, 0.0, 20000.0) * 0.001;

    let flush_length_after_start = (flush_length - E_FLUSH_DIST).max(0.0);
    let flush_times = ((flush_length_after_start / flush_length_single).ceil() as i32).max(1);

    let mut m6211_time = 31.0f32;
    m6211_time += extrusion_time(E_FLUSH_DIST.min(flush_length), old_filament_e_feedrate);

    let intermediate_flush_time =
        s819_time(flush_length_single, new_filament_e_feedrate) + retract_time(6.0) + cool_time + WIPE_AFTER_FLUSH_TIME;
    m6211_time = ((flush_times - 1) as f32).mul_add(intermediate_flush_time, m6211_time);
    m6211_time += s819_time(flush_length_single, new_filament_e_feedrate * 0.8) + retract_time(4.0) + cool_time + WIPE_AFTER_FLUSH_TIME;

    let r_temp = clamped_param(line, b'R', new_extruder_temp + 20.0, 185.0, 350.0);
    let s_temp = clamped_param(line, b'S', 250.0, 185.0, 350.0);
    if s_temp < r_temp {
        m6211_time += (r_temp - s_temp) / COOLING_RATE;
    }

    m6211_time
}
