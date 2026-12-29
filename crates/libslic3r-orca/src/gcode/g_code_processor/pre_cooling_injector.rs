//! The second pass over the finished G-code of a printer with `enable_pre_heating` (GCodeProcessor.cpp:1605-2523 and
//! `class PreCoolingInjector`, GCodeProcessor.hpp:982-1106): it finds out when each nozzle stands idle, lets it cool down
//! meanwhile and heats it again in time for its next filament.
//!
//! Bambu Studio's injector is another one by now, which knows the temperatures of each kind of nozzle, a floor for the
//! idle ones and the fan of the prime tower. The plain blocks both work with are the shared crate's.

use super::{GCodeProcessor, NORMAL, SKIPPABLE_END_TAG, SKIPPABLE_START_TAG};
use libslic3r::extruder::ExtruderType;
use libslic3r::g_code_reader::GCodeLine;
use libslic3r::gcode::g_code_processor::{
    istream_int, nozzle_change_fields, toolchange_wipe_fields, ExtruderFreeBlock, ExtruderUsageBlcok, FilamentUsageBlock, InsertLineType,
    InsertedLinesMap, MoveVertex,
};
use libslic3r::libslic3r::EPSILON;
use libslic3r::multi_nozzle_utils::LayeredNozzleGroupResult;
use std::collections::BTreeMap;

/// GCodeProcessor.cpp:187-191
pub const MACHINE_START_GCODE_END_TAG: &str = " MACHINE_START_GCODE_END";
pub const MACHINE_END_GCODE_START_TAG: &str = " MACHINE_END_GCODE_START";
const NOZZLE_CHANGE_START: &str = "; NOZZLE_CHANGE_START";
const NOZZLE_CHANGE_END: &str = "; NOZZLE_CHANGE_END";
const TOOLCHANGE_WIPE: &str = "; CP_TOOLCHANGE_WIPE";

/// `(unsigned int)(-1)`, a line that was not met.
const NO_LINE: u32 = u32::MAX;

/// The members the first pass fills for the second: `m_filament_blocks`, `m_extruder_blocks`, `m_skippable_blocks`,
/// `m_machine_start_gcode_end_line_id` and `m_machine_end_gcode_start_line_id`.
pub(super) struct UsageBlocks {
    filament_blocks: Vec<FilamentUsageBlock>,
    extruder_blocks: Vec<ExtruderUsageBlcok>,
    skippable_blocks: Vec<(u32, u32)>,
    machine_start_gcode_end: u32,
    machine_end_gcode_start: u32,
}

impl UsageBlocks {
    pub fn new() -> Self {
        UsageBlocks {
            filament_blocks: Vec::new(),
            // the first use of an extruder emits no nozzle-change tag, so seed a dummy leading block
            extruder_blocks: vec![ExtruderUsageBlcok::default()],
            skippable_blocks: Vec::new(),
            machine_start_gcode_end: NO_LINE,
            machine_end_gcode_start: NO_LINE,
        }
    }

    /// GCodeProcessor.cpp:1638-1657 `handle_filament_change`
    fn handle_filament_change(&mut self, group: Option<&LayeredNozzleGroupResult>, filament_id: i32, line_id: u32, mut nozzle_id: i32, layer_id: i32) {
        // Skip filament changes emitted inside the machine start / end gcode. One forward pass assigns
        // the tag ids and tests them in the same loop, so inside the start gcode the end tag is unseen
        // and the id still holds the sentinel. That is why the first clause tests == and the second !=.
        if (self.machine_start_gcode_end == NO_LINE && line_id < self.machine_start_gcode_end)
            || (self.machine_end_gcode_start != NO_LINE && line_id > self.machine_end_gcode_start)
        {
            return;
        }
        if let Some(last) = self.filament_blocks.last_mut() {
            last.upper_gcode_id = line_id;
        }
        if nozzle_id == -1 {
            nozzle_id = group.map_or(-1, |group| group.get_nozzle_id(filament_id, layer_id));
        }
        let extruder_id = group.and_then(|group| group.get_nozzle_from_id(nozzle_id)).map_or(0, |nozzle| nozzle.extruder_id);
        self.filament_blocks.push(FilamentUsageBlock::new(filament_id, extruder_id, nozzle_id, line_id, NO_LINE));
    }

    /// GCodeProcessor.cpp:1688-1776 `build_usage_blocks`, and the ranges the printer may skip (1819-1829), for one line.
    pub fn read_line(&mut self, group: Option<&LayeredNozzleGroupResult>, gcode_line: &str, line_id: u32, layer_id: i32) {
        if let Some(tag) = gcode_line.trim_end_matches(['\r', '\n']).strip_prefix(';') {
            if tag == SKIPPABLE_START_TAG {
                self.skippable_blocks.push((line_id, 0));
            } else if tag == SKIPPABLE_END_TAG {
                if let Some(last) = self.skippable_blocks.last_mut() {
                    last.1 = line_id;
                }
            }

            // whole-line machine start / end gcode markers
            if tag == MACHINE_START_GCODE_END_TAG {
                self.machine_start_gcode_end = line_id;
                return;
            }
            if tag == MACHINE_END_GCODE_START_TAG {
                self.machine_end_gcode_start = line_id;
                return;
            }
        }

        // filament-change commands: T<fid>, ;VT<fid>, M1020 S<fid>, each optionally " H<nozzle_id>"
        let line = gcode_line.trim_start_matches([' ', '\t']);
        let filament = if GCodeLine::cmd_start_with(gcode_line, "T") {
            Some(&line[1..])
        } else if GCodeLine::cmd_start_with(gcode_line, ";VT") {
            Some(&line[3..])
        } else if GCodeLine::cmd_start_with(gcode_line, "M1020") {
            Some(gcode_line.find('S').map_or("", |s_pos| &gcode_line[s_pos + 1..]))
        } else {
            None
        };
        if let Some(filament) = filament {
            if let Some((filament_id, rest)) = istream_int(filament).filter(|(id, _)| (0..255).contains(id)) {
                self.handle_filament_change(group, filament_id, line_id, nozzle_after(rest), layer_id);
            }
            return;
        }

        // extruder usage blocks are delimited by the NOZZLE_CHANGE_START/END markers
        let id = line_id as i32;
        if GCodeLine::cmd_start_with(gcode_line, NOZZLE_CHANGE_START) {
            if let Some(last) = self.extruder_blocks.last_mut() {
                last.initialize_step_2(id);
            }
        } else if GCodeLine::cmd_start_with(gcode_line, NOZZLE_CHANGE_END) {
            let fields = nozzle_change_fields(gcode_line);
            let (prev_filament, next_filament, prev_nozzle_id, next_nozzle_id) = fields.unwrap_or((-1, -1, -1, -1));
            let extruder_id = group.and_then(|group| group.get_nozzle_from_id(next_nozzle_id)).map_or(-1, |nozzle| nozzle.extruder_id);
            if let Some(last) = self.extruder_blocks.last_mut() {
                last.initialize_step_3(id, prev_filament, id, prev_nozzle_id);
            }
            let mut block = ExtruderUsageBlcok::default();
            block.initialize_step_1(extruder_id, id, next_filament, next_nozzle_id);
            self.extruder_blocks.push(block);
        } else if GCodeLine::cmd_start_with(gcode_line, TOOLCHANGE_WIPE) {
            // CP_TOOLCHANGE_WIPE records whether the upcoming tower wipe contacts the model / is on the
            // first layer, which later suppresses pre-cooling before the tower.
            let (is_contact, is_first_layer) = toolchange_wipe_fields(gcode_line).unwrap_or((false, false));
            if let Some(last) = self.extruder_blocks.last_mut() {
                last.ignore_cooling_before_tower = is_contact || is_first_layer;
            }
        }
    }

    /// GCodeProcessor.cpp:1882-1916: close out the usage blocks after the stream.
    pub fn close(&mut self, group: Option<&LayeredNozzleGroupResult>) {
        // The trailing filament block runs to the end-gcode start
        let end = self.machine_end_gcode_start;
        if let Some(last) = self.filament_blocks.last_mut() {
            last.upper_gcode_id = end;
        }

        let first_filament = self.filament_blocks.first().map_or(0, |block| block.filament_id);
        let last_filament = self.filament_blocks.last().map_or(0, |block| block.filament_id);
        // the seeded first extruder block gets its start filled from the first filament
        if let Some(first) = self.extruder_blocks.first_mut() {
            let nozzle = group.and_then(|group| group.get_first_nozzle_for_filament(first_filament));
            let (extruder_id, nozzle_id) = nozzle.map_or((-1, -1), |nozzle| (nozzle.extruder_id, nozzle.group_id));
            first.initialize_step_1(extruder_id, self.machine_start_gcode_end as i32, first_filament, nozzle_id);
        }
        // the open last extruder block is completed with the trailing filament/nozzle
        if let Some(last) = self.extruder_blocks.last_mut() {
            last.initialize_step_2(end as i32);
            let last_nozzle_id = self.filament_blocks.last().map_or(-1, |block| block.nozzle_id);
            last.initialize_step_3(end as i32, last_filament, end as i32, last_nozzle_id);
        }
    }

    /// GCodeProcessor.cpp:1926-1950: from the lines of the G-code read to those of the one written, as the moves.
    pub fn remap(&mut self, map: &[(usize, usize)]) {
        // `ExportLines::remap_gcode_id` (1149-1165)
        let remap = |id: &mut u32| {
            if *id != NO_LINE {
                if let Ok(entry) = map.binary_search_by_key(&(*id as usize), |(original, _)| *original) {
                    *id = map[entry].1 as u32;
                }
            }
        };
        for block in &mut self.filament_blocks {
            remap(&mut block.lower_gcode_id);
            remap(&mut block.upper_gcode_id);
        }
        for block in &mut self.extruder_blocks {
            remap(&mut block.start_id);
            remap(&mut block.end_id);
            remap(&mut block.post_extrusion_start_id);
            remap(&mut block.post_extrusion_end_id);
        }
        for (start, end) in &mut self.skippable_blocks {
            remap(start);
            remap(end);
        }
        remap(&mut self.machine_start_gcode_end);
        remap(&mut self.machine_end_gcode_start);
    }

    /// The range the printer may skip that `gcode_id` is in (`find_skip_block_start`, `find_skip_block_end`).
    fn skip_block(&self, gcode_id: u32) -> Option<(u32, u32)> {
        let after = self.skippable_blocks.partition_point(|(start, _)| *start <= gcode_id);
        self.skippable_blocks[..after].last().copied().filter(|(_, end)| gcode_id <= *end)
    }
}

/// The nozzle of a filament change, `H<nozzle_id>` after the filament, -1 without one. A stream that reads no number after the
/// `H` writes a 0, unless it is at its end.
fn nozzle_after(rest: &str) -> i32 {
    let Some((_, nozzle)) = rest.split_once('H') else { return -1 };
    if nozzle.trim_start().is_empty() {
        return -1;
    }
    istream_int(nozzle).map_or(0, |(id, _)| id)
}

/// GCodeProcessor.cpp:2209-2214: `ConfigOptionVector::get_at()` for the vectors copied out of the config.
fn value_at_or_front<T: Copy>(values: &[T], i: i32, fallback: T) -> T {
    let value = usize::try_from(i).ok().and_then(|i| values.get(i));
    value.or(values.first()).copied().unwrap_or(fallback)
}

/// GCodeProcessor.hpp:982-1106 `class PreCoolingInjector`
struct PreCoolingInjector<'a> {
    moves: &'a [MoveVertex],
    /// The time of the print up to the end of each move
    time: Vec<f32>,
    processor: &'a GCodeProcessor,
    nozzle_group_result: &'a LayeredNozzleGroupResult,
    usage: &'a UsageBlocks,
}

/// What the lines of one command are written from.
struct Command<'a> {
    gcode_id: u32,
    extruder: i32,
    temp: i32,
    filament: i32,
    skippable: bool,
    kind: InsertLineType,
    comment: &'a str,
}

impl PreCoolingInjector<'_> {
    /// GCodeProcessor.cpp:2152-2194: always pre-cool, and pre-heat all but the last window of an extruder.
    fn process_pre_cooling_and_heating(&self, free_blocks: &[ExtruderFreeBlock], inserted: &mut InsertedLinesMap) {
        let processor = self.processor;
        let nozzle_temp = |filament_id: i32| processor.m_filament_nozzle_temp[filament_id as usize];

        // Temporary workaround for X2D: when extruder types are mixed (e.g. DirectDrive + Bowden),
        // limit pre-heating target to avoid overshooting on the slower-responding extruder.
        let extruder_types: &[ExtruderType] = &processor.m_result.extruder_types;
        let has_mixed_extruder_types = extruder_types.windows(2).any(|types| types[0] != types[1]);
        // Temporary workaround for X2D: Use the first nozzle diameter to determine the temp offset: 40 for large nozzles
        // (0.6/0.8), 20 for others
        let first_nozzle_dia = processor.m_nozzle_diameter.first().map_or(0.4, |diameter| *diameter as f32);
        let switcher_temp_offset = if first_nozzle_dia as f64 >= 0.6 - EPSILON { 40.0f32 } else { 20.0 };

        let mut per_extruder: BTreeMap<i32, Vec<&ExtruderFreeBlock>> = BTreeMap::new();
        for block in free_blocks {
            per_extruder.entry(block.extruder_id).or_default().push(block);
        }

        for blocks in per_extruder.values() {
            for (i, block) in blocks.iter().enumerate() {
                let apply_pre_heating = i + 1 != blocks.len();
                let next = block.next_filament_id;
                let curr_temp = if block.last_filament_id == -1 { 140 } else { nozzle_temp(block.last_filament_id) } as f32;
                let mut target_temp = if next == -1 {
                    0
                } else if block.ignore_cooling_before_tower {
                    nozzle_temp(next)
                } else {
                    (nozzle_temp(next) as f64 - processor.m_filament_preheat_temperature_delta[next as usize]) as i32
                } as f32;
                // X2D temporary workaround: only apply temp offset when extruder types are mixed
                if processor.m_has_filament_switcher && has_mixed_extruder_types && apply_pre_heating {
                    let print_temp = if next == -1 { 0 } else { nozzle_temp(next) } as f32;
                    target_temp = target_temp.min(print_temp - switcher_temp_offset);
                }
                self.inject_cooling_heating_command(inserted, block, curr_temp, target_temp, apply_pre_heating);
            }
        }
    }

    /// `std::lower_bound` of the moves by the line
    fn lower_bound(&self, gcode_id: u32) -> usize {
        self.moves.partition_point(|vertex| vertex.gcode_id < gcode_id)
    }

    /// The last move of the lines up to `upper_id`, and the time from the first of `lower_id` on up to its end.
    fn time_gap(&self, lower_id: u32, upper_id: u32) -> Option<(usize, usize, f32)> {
        let (lower, upper) = (self.lower_bound(lower_id), self.lower_bound(upper_id));
        if lower == self.moves.len() || upper == 0 {
            return None;
        }
        let upper = upper - 1;
        let gap = if lower == 0 { self.time[upper] } else { self.time[upper] - self.time[lower - 1] };
        Some((lower, upper, gap))
    }

    /// `adjust_iter` backward (2280-2291): out of the ranges the printer may skip.
    fn before_skip_blocks(&self, mut iter: usize, begin: usize) -> usize {
        while iter != begin {
            let Some((start, _)) = self.usage.skip_block(self.moves[iter].gcode_id).filter(|(start, _)| *start != 0) else { break };
            let new_iter = begin + self.moves[begin..iter].partition_point(|vertex| vertex.gcode_id < start);
            if new_iter == begin {
                break;
            }
            iter = new_iter - 1;
        }
        iter
    }

    /// `add_M104_lines` (2339-2376)
    fn add_m104_lines(&self, inserted: &mut InsertedLinesMap, block: &ExtruderFreeBlock, command: &Command) {
        let processor = self.processor;
        let mut lines = Vec::new();
        if command.skippable {
            let mut m632_line = format!("M632 S{}", block.next_filament_id);
            if self.nozzle_group_result.is_support_dynamic_nozzle_map() {
                m632_line += &format!(" H{}", block.next_nozzle_id);
            }
            if value_at_or_front(&processor.m_extruder_max_nozzle_count, command.extruder, 1) > 1 {
                m632_line += " N R";
            }
            lines.push(m632_line + " W\n");
        }
        lines.push("M400\n".to_string());
        let heater = if processor.m_handle_hotend_as_extruder {
            format!(" I{}", if command.filament == -1 { block.next_filament_id } else { command.filament })
        } else if command.extruder != -1 {
            format!(" T{}", processor.m_physical_extruder_map.get(command.extruder as usize).unwrap_or(&command.extruder))
        } else {
            String::new()
        };
        // N0 means the gcode is generated by slicer
        lines.push(format!("M104{heater} S{} N0 ;{}\n", command.temp, command.comment));
        if command.skippable {
            lines.push("M633\n".to_string());
        }
        inserted.entry(command.gcode_id).or_default().extend(lines.into_iter().map(|line| (line, command.kind)));
    }

    /// GCodeProcessor.cpp:2219-2424, with `pre_cooling` always on, as its only caller has it. The threshold of the time is 0.
    fn inject_cooling_heating_command(
        &self,
        inserted: &mut InsertedLinesMap,
        block: &ExtruderFreeBlock,
        mut curr_temp: f32,
        target_temp: f32,
        pre_heating: bool,
    ) {
        const ROOM_TEMPERATURE: f32 = 25.0;
        const INJECT_TIME_THRESHOLD: f32 = 0.0;
        let processor = self.processor;
        let (nozzle_temps, pre_cooling_temps) = (&processor.m_filament_nozzle_temp, &processor.m_filament_pre_cooling_temp);

        let Some((move_lower, move_upper, complete_free_time_gap)) = self.time_gap(block.free_lower_gcode_id, block.free_upper_gcode_id) else {
            return;
        };
        let Some((_, _, partial_free_time_gap)) = self.time_gap(block.partial_free_lower_id, block.partial_free_upper_id) else { return };
        if move_lower >= move_upper {
            return;
        }

        // The temperatures of the filament that stops, when it has one to cool to while it is wiped (`is_pre_cooling_valid`)
        let last_filament = usize::try_from(block.last_filament_id).ok();
        let pre_cooling_temps = last_filament
            .and_then(|id| Some((*nozzle_temps.get(id)?, *pre_cooling_temps.get(id)?)))
            .filter(|(nozzle_temp, pre_cooling_temp)| *pre_cooling_temp > 0 && pre_cooling_temp < nozzle_temp);

        if pre_cooling_temps.is_some() && partial_free_time_gap + complete_free_time_gap < INJECT_TIME_THRESHOLD {
            return;
        }
        if pre_cooling_temps.is_none() && complete_free_time_gap < INJECT_TIME_THRESHOLD {
            return;
        }

        let extruder = self.nozzle_group_result.get_nozzle_from_id(block.last_nozzle_id).map_or(0, |nozzle| nozzle.extruder_id);
        let heating_rate = value_at_or_front(&processor.m_hotend_heating_rate, extruder, 1.0) as f32;
        let cooling_rate = value_at_or_front(&processor.m_hotend_cooling_rate, extruder, 1.0) as f32;

        let cool = |gcode_id: u32, temp: i32, comment: &'static str| Command {
            gcode_id,
            extruder,
            temp,
            filament: block.last_filament_id,
            skippable: false,
            kind: InsertLineType::PreCooling,
            comment,
        };

        if let Some((nozzle_temp, pre_cooling_temp)) = pre_cooling_temps {
            let max_cooling_temp = curr_temp.min((nozzle_temp as f32 - pre_cooling_temp as f32).min(partial_free_time_gap * cooling_rate));
            // set the temperature after doing cooling when post-extruding
            curr_temp = ROOM_TEMPERATURE.max(curr_temp - max_cooling_temp);
            let command = cool(block.partial_free_lower_id, curr_temp as i32, "Multi extruder pre cooling in post extrusion");
            self.add_m104_lines(inserted, block, &command);
        }

        if !pre_heating {
            // only perform cooling
            if target_temp >= curr_temp {
                return;
            }
            let clamped_target = (ROOM_TEMPERATURE as i32).max(target_temp as i32);
            self.add_m104_lines(inserted, block, &cool(block.free_lower_gcode_id, clamped_target, "Multi extruder pre cooling"));
            return;
        }

        // perform cooling first and then perform heating
        let reheated = curr_temp.mul_add(heating_rate, target_temp * cooling_rate);
        let lost = (-(complete_free_time_gap * cooling_rate)).mul_add(heating_rate, reheated);
        let mid_temp = ROOM_TEMPERATURE.max(lost / (cooling_rate + heating_rate));
        let heating_temp = target_temp - mid_temp;
        let heating_start_time = self.time[move_upper] - heating_temp / heating_rate;
        let after_start = self.time[move_lower..=move_upper].partition_point(|time| !(heating_start_time < *time));
        if after_start == 0 {
            return;
        }
        let heating_move = self.before_skip_blocks(move_lower + after_start - 1, move_lower);

        // get the insert pos of heat cmd and recalculate time gap and delta temp
        let real_cooling_time = self.time[heating_move] - self.time[move_lower];
        let real_delta_temp = ((real_cooling_time * cooling_rate) as i32).min(curr_temp as i32);
        if real_delta_temp == 0 {
            return;
        }
        let cooling_temp = (ROOM_TEMPERATURE as i32).max(curr_temp as i32 - real_delta_temp);
        self.add_m104_lines(inserted, block, &cool(block.free_lower_gcode_id, cooling_temp, "Multi extruder pre cooling"));
        let heat = Command {
            gcode_id: self.moves[heating_move].gcode_id,
            extruder,
            temp: target_temp as i32,
            filament: block.next_filament_id,
            skippable: true,
            kind: InsertLineType::PreHeating,
            comment: "Multi extruder pre heating",
        };
        self.add_m104_lines(inserted, block, &heat);
    }
}

/// GCodeProcessor.cpp:2199-2206. A single extruder-usage block (or none) means the print stays on one extruder, so the idle
/// windows are between per-filament usages; otherwise the print switches extruders and the idle windows are between
/// per-extruder usages.
fn build_extruder_free_blocks(usage: &UsageBlocks) -> Vec<ExtruderFreeBlock> {
    let mut free_blocks = if usage.extruder_blocks.len() <= 1 { build_by_filament_blocks(usage) } else { build_by_extruder_blocks(usage) };
    free_blocks.sort_by_key(|block| (block.free_lower_gcode_id, block.free_upper_gcode_id));
    free_blocks
}

/// GCodeProcessor.cpp:2429-2475: pre-cooling before the tower is left to the G-code of the printer.
fn build_by_filament_blocks(usage: &UsageBlocks) -> Vec<ExtruderFreeBlock> {
    let start = FilamentUsageBlock::new(-1, -1, -1, 0, usage.machine_start_gcode_end);
    let end = FilamentUsageBlock::new(-1, -1, -1, usage.machine_end_gcode_start, NO_LINE);
    let mut per_extruder: BTreeMap<i32, Vec<FilamentUsageBlock>> = BTreeMap::new();
    for block in &usage.filament_blocks {
        per_extruder.entry(block.extruder_id).or_insert_with(|| vec![start]).push(*block);
    }

    let mut free_blocks = Vec::new();
    for (extruder_id, mut blocks) in per_extruder {
        blocks.push(end);
        free_blocks.extend(blocks.windows(2).map(|pair| ExtruderFreeBlock {
            free_lower_gcode_id: pair[0].upper_gcode_id,
            free_upper_gcode_id: pair[1].lower_gcode_id,
            partial_free_lower_id: pair[0].upper_gcode_id,
            partial_free_upper_id: pair[0].upper_gcode_id,
            last_filament_id: pair[0].filament_id,
            next_filament_id: pair[1].filament_id,
            last_nozzle_id: if pair[0].nozzle_id == -1 { pair[1].nozzle_id } else { pair[0].nozzle_id },
            next_nozzle_id: pair[1].nozzle_id,
            extruder_id,
            idle_chain_key: extruder_id,
            ignore_cooling_before_tower: true,
        }));
    }
    free_blocks
}

/// GCodeProcessor.cpp:2479-2523: with the ranges of the ramming in the tower, in which an extruder is partly free.
fn build_by_extruder_blocks(usage: &UsageBlocks) -> Vec<ExtruderFreeBlock> {
    let mut per_extruder: BTreeMap<i32, Vec<ExtruderUsageBlcok>> = BTreeMap::new();
    for block in &usage.extruder_blocks {
        per_extruder.entry(block.extruder_id).or_default().push(*block);
    }

    let mut free_blocks = Vec::new();
    for (extruder_id, mut blocks) in per_extruder {
        let start_end = usage.machine_start_gcode_end as i32;
        let mut start = ExtruderUsageBlcok::default();
        start.initialize_step_1(extruder_id, 0, -1, -1);
        start.initialize_step_2(start_end);
        start.initialize_step_3(start_end, -1, start_end, -1);
        let mut end = ExtruderUsageBlcok::default();
        end.initialize_step_1(extruder_id, usage.machine_end_gcode_start as i32, -1, -1);
        end.initialize_step_2(i32::MAX);
        end.initialize_step_3(i32::MAX, -1, i32::MAX, -1);
        blocks.insert(0, start);
        blocks.push(end);

        free_blocks.extend(blocks.windows(2).map(|pair| ExtruderFreeBlock {
            free_lower_gcode_id: pair[0].end_id,
            free_upper_gcode_id: pair[1].start_id,
            partial_free_lower_id: pair[0].post_extrusion_start_id,
            partial_free_upper_id: pair[0].post_extrusion_end_id,
            last_filament_id: pair[0].end_filament,
            next_filament_id: pair[1].start_filament,
            last_nozzle_id: if pair[0].end_nozzle_id == -1 { pair[1].start_nozzle_id } else { pair[0].end_nozzle_id },
            next_nozzle_id: pair[1].start_nozzle_id,
            extruder_id,
            idle_chain_key: extruder_id,
            ignore_cooling_before_tower: pair[1].ignore_cooling_before_tower,
        }));
    }
    free_blocks
}

impl GCodeProcessor {
    /// GCodeProcessor.cpp:1962-2125 `run_second_pass_injection`, for the text the first pass returned.
    pub(super) fn run_second_pass_injection(&mut self, gcode: String, usage: &UsageBlocks) -> String {
        let mut inserted = InsertedLinesMap::new();
        if let Some(nozzle_group_result) = &self.m_nozzle_group_result {
            let machines = &self.m_time_processor.machines;
            let valid_machine_id = machines.iter().position(|machine| machine.enabled).unwrap_or(NORMAL);
            // The moves have their own time; the injector reads the time of the print up to them.
            let moves = &self.m_result.moves;
            let time = moves.iter().scan(0.0f32, |acc, vertex| {
                *acc += vertex.time[valid_machine_id];
                Some(*acc)
            });
            let injector = PreCoolingInjector { moves, time: time.collect(), processor: self, nozzle_group_result, usage };
            injector.process_pre_cooling_and_heating(&build_extruder_free_blocks(usage), &mut inserted);
        }
        if inserted.is_empty() {
            return gcode;
        }

        let mut out = String::with_capacity(gcode.len() + 64 * inserted.values().map(Vec::len).sum::<usize>());
        let mut operations = inserted.iter().peekable();
        let mut line_id = 0;
        let mut begin = 0;
        while begin < gcode.len() {
            let line = super::post_process::next_line(&gcode, begin);
            begin += line.len();
            line_id += 1;
            out.push_str(line);
            // The lines of the injector come after the line they are registered at.
            if let Some((_, lines)) = operations.next_if(|(id, _)| **id == line_id) {
                lines.iter().for_each(|(line, _)| out.push_str(line));
            }
        }

        self.m_result.lines_ends = super::post_process::lines_ends(&out);
        self.handle_offsets_of_second_process(&inserted);
        out
    }

    /// GCodeProcessor.cpp:2129-2141: every move at or after an inserted line is pushed down by the lines inserted before it.
    fn handle_offsets_of_second_process(&mut self, inserted: &InsertedLinesMap) {
        let mut total_offset = 0;
        let mut operations = inserted.iter().peekable();
        for vertex in &mut self.m_result.moves {
            while let Some((_, lines)) = operations.next_if(|(id, _)| **id < vertex.gcode_id) {
                total_offset += lines.len() as u32;
            }
            vertex.gcode_id += total_offset;
        }
    }
}
