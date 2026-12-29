//! `GCodeProcessor::run_post_process` (GCodeProcessor.cpp:4030-4769): the second pass over the finished G-code, which
//! writes the remaining time (`M73`), the estimated times, the filament used and the preheating of the next tool.

use super::kinematics::TimeMachine;
use super::pre_cooling_injector::UsageBlocks;
use super::{reserved_tag, sqr_f64, ETags, GCodeProcessor, GCodeProcessorResult, NORMAL, STEALTH};
use crate::g_code_writer::GCodeWriter;
use libslic3r::g_code_reader::{GCodeLine, GCodeReader};
use libslic3r::gcode::g_code_processor::{parse_number, ETimeMode};
use libslic3r::log_crate as log;
use libslic3r::locales_utils::{float_to_string_decimal_point, string_to_double_decimal_point};
use libslic3r::utils::{get_time_dhms, short_time};
use libslic3r::config::printf_f;
use std::collections::VecDeque;
use std::f64::consts::PI;

/// What sets the lines of one time machine apart: GCodeProcessor.cpp:2852-2856 and 1286-1312.
struct ModeText {
    /// `line_m73_main_mask`, the letters of the percentage and the remaining time
    main: [char; 2],
    /// `line_m73_stop_mask`, the letter of the time to the next stop
    stop: char,
    name: &'static str,
}

const MODE_TEXTS: [ModeText; ETimeMode::COUNT] =
    [ModeText { main: ['P', 'R'], stop: 'C', name: "normal" }, ModeText { main: ['Q', 'S'], stop: 'D', name: "silent" }];

/// The times are doubles, and are handed over as floats.
fn time_in_minutes(time_in_seconds: f32) -> i32 {
    ((time_in_seconds + 0.5) / 60.0) as i32
}

fn time_in_last_minute(time_in_seconds: f32) -> f32 {
    time_in_seconds / 60.0
}

fn format_time_float(time: f32) -> String {
    float_to_string_decimal_point(time as f64, 2)
}

/// `ExportLines::Backtrace`
#[derive(Clone, Copy)]
struct Backtrace {
    time: f32,
    steps: i32,
}

impl Backtrace {
    fn time_step(&self) -> f32 {
        self.time / self.steps as f32
    }
}

/// `ExportLines::EWriteType`
#[derive(Clone, Copy, PartialEq, Eq)]
enum EWriteType {
    BySize,
    ByTime,
}

struct LineData {
    line: String,
    times: [f32; ETimeMode::COUNT],
}

/// GCodeProcessor.cpp:903-1167 `class ExportLines`: helper class to modify and export gcode. The lines leave its cache
/// for the text that is returned in the end, not for a file.
struct ExportLines<'a> {
    m_write_type: EWriteType,
    /// Time machines containing g1 times cache
    m_machines: &'a [TimeMachine; ETimeMode::COUNT],
    /// Current time
    m_times: [f32; ETimeMode::COUNT],
    /// Current size in bytes
    m_size: usize,
    /// gcode lines cache
    m_lines: VecDeque<LineData>,
    m_added_lines_counter: usize,
    /// map of gcode line ids from original to final, used to update m_result.moves[].gcode_id
    m_gcode_lines_map: Vec<(usize, usize)>,
    m_times_cache_id: usize,
    out: String,
}

impl<'a> ExportLines<'a> {
    fn new(write_type: EWriteType, machines: &'a [TimeMachine; ETimeMode::COUNT]) -> Self {
        ExportLines {
            m_write_type: write_type,
            m_machines: machines,
            m_times: [0.0; ETimeMode::COUNT],
            m_size: 0,
            m_lines: VecDeque::new(),
            m_added_lines_counter: 0,
            m_gcode_lines_map: Vec::new(),
            m_times_cache_id: 0,
            out: String::new(),
        }
    }

    /// GCodeProcessor.cpp:995-1036: the number of internal G1 lines (from G2/G3 splitting) processed.
    fn update(&mut self, line: &str, lines_counter: usize, g1_lines_counter: usize) -> usize {
        self.m_gcode_lines_map.push((lines_counter, 0));

        if !["G0", "G1", "G2", "G3", "G28"].into_iter().any(|cmd| GCodeLine::cmd_is_str(line, cmd)) {
            return 0;
        }
        let first_g1_line = g1_lines_counter + 1;

        let cache = &self.m_machines[NORMAL].g1_times_cache;
        while cache.get(self.m_times_cache_id).is_some_and(|item| (item.id as usize) < first_g1_line) {
            self.m_times_cache_id += 1;
        }
        if cache.get(self.m_times_cache_id).is_none_or(|item| item.id as usize > first_g1_line) {
            return 0;
        }

        // search for internal G1 lines
        let mut internal_g1_lines = 0;
        if GCodeLine::cmd_is_str(line, "G2") || GCodeLine::cmd_is_str(line, "G3") {
            while cache.get(self.m_times_cache_id).is_some_and(|item| item.remaining_internal_g1_lines > 0) {
                self.m_times_cache_id += 1;
                internal_g1_lines += 1;
            }
        }

        let g1_lines_counter = first_g1_line + internal_g1_lines;
        if let Some(item) = cache.get(self.m_times_cache_id).filter(|item| item.id as usize == g1_lines_counter) {
            self.m_times[NORMAL] = item.elapsed_time;
            if let Some(item) = self.m_machines[STEALTH].g1_times_cache.get(self.m_times_cache_id) {
                self.m_times[STEALTH] = item.elapsed_time;
            }
        }
        internal_g1_lines
    }

    /// add the given gcode line to the cache
    fn append_line(&mut self, line: String, ignore_from_move: bool) {
        if line.is_empty() {
            return;
        }
        self.m_size += line.len();
        self.m_lines.push_back(LineData { line, times: self.m_times });
        self.m_added_lines_counter += 1;
        if !ignore_from_move {
            if let Some(last) = self.m_gcode_lines_map.last_mut() {
                last.1 = self.m_added_lines_counter;
            }
        }
    }

    /// Insert the gcode lines required by the command cmd by backtracing into the cache
    fn insert_lines(
        &mut self,
        backtrace: Backtrace,
        cmd: &str,
        line_inserter: impl Fn(&[f32]) -> String,
        line_replacer: impl Fn(&str) -> Option<String>,
    ) {
        // Orca: find start pos by seaching G28/G29/PRINT_START/START_PRINT commands
        let is_stop = |line: &str| {
            let curr_cmd = GCodeLine::extract_cmd(line);
            curr_cmd == cmd || ["G28", "G29", "PRINT_START", "START_PRINT"].into_iter().any(|start| curr_cmd.eq_ignore_ascii_case(start))
        };
        let time_step = backtrace.time_step();
        let mut rev_it_dist = 0; // distance from the end of the cache of the starting point of the backtrace
        let mut last_time_insertion = 0.0f32; // used to avoid inserting two lines at the same time
        for i in 0..backtrace.steps {
            let backtrace_time_i = (i + 1) as f32 * time_step;
            let time_threshold_i = self.m_times[NORMAL] - backtrace_time_i;

            // backtrace into the cache to find the place where to insert the line: `end` lines are left before the one
            // after the place.
            let start = self.m_lines.len() - rev_it_dist;
            let mut end = start;
            while end > 0 {
                let data = &mut self.m_lines[end - 1];
                if !(data.times[NORMAL] > time_threshold_i) || is_stop(&data.line) {
                    break;
                }
                if let Some(line) = line_replacer(&data.line) {
                    data.line = line;
                }
                end -= 1;
            }
            if end == 0 {
                continue;
            }
            let data = &self.m_lines[end - 1];

            // we met the previous evenience of cmd, or the start position, stop inserting lines
            if is_stop(&data.line) {
                break;
            }

            // insert the line for the current step
            if end != start && data.times[NORMAL] != last_time_insertion {
                let times = data.times;
                last_time_insertion = times[NORMAL];
                let mut time_diffs = vec![self.m_times[NORMAL] - last_time_insertion];
                if !self.m_machines[STEALTH].g1_times_cache.is_empty() {
                    time_diffs.push(self.m_times[STEALTH] - times[STEALTH]);
                }
                let out_line = line_inserter(&time_diffs);
                let lines_after = self.m_lines.len() - end;
                rev_it_dist = lines_after + 1;
                self.m_size += out_line.len();
                self.m_lines.insert(end, LineData { line: out_line, times });
                // synchronize gcode lines map
                for entry in self.m_gcode_lines_map.iter_mut().rev().take(lines_after) {
                    entry.1 += 1;
                }

                self.m_added_lines_counter += 1;
            }
        }
    }

    /// write to file:
    /// m_write_type == EWriteType::ByTime - all lines older than m_time - backtrace_time
    /// m_write_type == EWriteType::BySize - all lines if current size is greater than 65535 bytes
    fn write(&mut self, backtrace_time: f32) {
        match self.m_write_type {
            EWriteType::ByTime => {
                while self.m_lines.front().is_some_and(|data| data.times[NORMAL] < self.m_times[NORMAL] - backtrace_time) {
                    if let Some(data) = self.m_lines.pop_front() {
                        self.m_size = self.m_size.saturating_sub(data.line.len());
                        self.out.push_str(&data.line);
                    }
                }
            }
            EWriteType::BySize => {
                if self.m_size > 65535 {
                    self.flush();
                }
            }
        }
    }

    /// flush the current content of the cache to file
    fn flush(&mut self) {
        for data in self.m_lines.drain(..) {
            self.out.push_str(&data.line);
        }
        self.m_size = 0;
    }

    fn synchronize_moves(map: &[(usize, usize)], result: &mut GCodeProcessorResult) {
        let mut it = map.iter().peekable();
        for vertex in &mut result.moves {
            let gcode_id = vertex.gcode_id as usize;
            while it.next_if(|(original, _)| *original < gcode_id).is_some() {}
            if let Some((_, id)) = it.peek().filter(|(original, _)| *original == gcode_id) {
                vertex.gcode_id = *id as u32;
            }
        }
    }
}

/// The filament used, as the comments of the G-code list it (GCodeProcessor.cpp:1182-1199).
struct UsedFilament {
    /// The text a comment begins with (`PrintStatistics::FilamentUsedMmMask` and so on, Print.cpp:3390-3401), and the
    /// numbers it is to hold.
    comments: [(&'static str, Vec<f64>); 6],
    total_mm: f64,
    total_g: f64,
    total_cost: f64,
}

impl UsedFilament {
    fn new(result: &GCodeProcessorResult) -> Self {
        let count = result.filaments_count;
        let (mut mm, mut cm3, mut g, mut cost) = (vec![0.0; count], vec![0.0; count], vec![0.0; count], vec![0.0; count]);
        let (mut total_g, mut total_cost) = (0.0f64, 0.0f64);
        for (&id, &volume) in &result.print_statistics.total_volumes_per_extruder {
            mm[id] = volume / (PI * sqr_f64(0.5 * result.filament_diameters[id] as f64));
            cm3[id] = volume * 0.001;
            g[id] = cm3[id] * result.filament_densities[id] as f64;
            cost[id] = g[id] * result.filament_costs[id] as f64 * 0.001;
            total_g += g[id];
            total_cost += cost[id];
        }
        UsedFilament {
            total_mm: mm.iter().fold(0.0, |total, mm| total + mm),
            total_g,
            total_cost,
            comments: [
                ("; filament used [mm] =", mm),
                ("; filament used [g] =", g),
                ("; total filament used [g] =", vec![total_g]),
                ("; filament used [cm3] =", cm3),
                ("; filament cost =", cost),
                ("; total filament cost =", vec![total_cost]),
            ],
        }
    }

    /// The function `process_used_filament` (GCodeProcessor.cpp:1328-1356)
    fn comment_for(&self, gcode_line: &str) -> Option<String> {
        let (tag, values) = self.comments.iter().find(|(tag, _)| gcode_line.starts_with(tag))?;
        let mut line = tag.to_string();
        for (i, value) in values.iter().enumerate() {
            let end = if i == values.len() - 1 { "\n" } else { "," };
            line.push_str(&format!(" {}{end}", printf_f(*value, 2)));
        }
        Some(line)
    }
}

/// What the `M73` lines last said (GCodeProcessor.cpp:1242-1252) and where the search for the next one goes on.
struct Exported {
    /// percent, remaining time
    main: (i32, i32),
    /// remaining time to next printer stop
    stop: i32,
    g1_times_cache_it: usize,
}

struct PostProcessor<'a> {
    processor: &'a GCodeProcessor,
    export_lines: ExportLines<'a>,
    exported: [Exported; ETimeMode::COUNT],
    /// Orca: the current layer during the post-processing pass, so that preheat M104s emitted for tool changes on the first
    /// layer use the correct first-layer temperature. 0 before the first layer.
    current_layer_id: u32,
    warnings: Vec<String>,
}

impl PostProcessor<'_> {
    fn format_line_m73_main(&self, mode: usize, percent: i32, time: i32) -> String {
        if self.processor.m_disable_m73 {
            return String::new();
        }
        let [p, r] = MODE_TEXTS[mode].main;
        format!("M73 {p}{percent} {r}{time}\n")
    }

    fn format_line_m73_stop_int(&self, mode: usize, time: i32) -> String {
        if self.processor.m_disable_m73 {
            return String::new();
        }
        format!("M73 {}{time}\n", MODE_TEXTS[mode].stop)
    }

    /// Written also when the M73 lines are switched off.
    fn format_line_m73_stop_float(&self, mode: usize, time: f32) -> String {
        format!("M73 {}{}\n", MODE_TEXTS[mode].stop, format_time_float(time))
    }

    /// GCodeProcessor.cpp:1262-1326: replace placeholder lines with the proper final value
    fn process_placeholders(&mut self, gcode_line: &str) -> bool {
        let processor = self.processor;
        // remove trailing '\n' and the ';' the line begins with
        let bytes = gcode_line.as_bytes();
        if bytes.len() <= 2 {
            return false;
        }
        let line = &bytes[1..bytes.len() - 1];
        let is_tag = |tag: ETags| line == reserved_tag(tag, processor.s_is_bbl_printer).as_bytes();
        let machines = &processor.m_time_processor.machines;

        let is_first_line = is_tag(ETags::FirstLineM73Placeholder);
        if is_first_line || is_tag(ETags::LastLineM73Placeholder) {
            let mut processed = false;
            for (i, machine) in machines.iter().enumerate().filter(|(_, machine)| machine.enabled) {
                // export pair <percent, remaining time>
                let (percent, time) = if is_first_line { (0, time_in_minutes(machine.time as f32)) } else { (100, 0) };
                self.export_lines.append_line(self.format_line_m73_main(i, percent, time), false);
                processed = true;

                // export remaining time to next printer stop
                if let Some(stop_time) = machine.stop_times.first().filter(|_| is_first_line) {
                    let to_export_stop = time_in_minutes(stop_time.elapsed_time);
                    self.export_lines.append_line(self.format_line_m73_stop_int(i, to_export_stop), false);
                    self.exported[i].stop = to_export_stop;
                }
            }
            processed
        } else if is_tag(ETags::EstimatedPrintingTimePlaceholder) {
            let written = || machines.iter().zip(&MODE_TEXTS).enumerate().filter(|(i, (machine, _))| *i == NORMAL || machine.enabled);
            for (_, (machine, text)) in written() {
                let time = get_time_dhms(machine.time as f32);
                let line = if processor.s_is_bbl_printer {
                    let model_time = get_time_dhms((machine.time - machine.prepare_time as f64) as f32);
                    format!("; model printing time: {model_time}; total estimated time: {time}\n")
                } else {
                    // Orca: compatibility with klipper_estimator
                    format!("; estimated printing time ({} mode) = {time}\n", text.name)
                };
                self.export_lines.append_line(line, false);
            }
            for (_, (machine, text)) in written() {
                let time = get_time_dhms(machine.first_layer_time);
                self.export_lines.append_line(format!("; estimated first layer printing time ({} mode) = {time}\n", text.name), false);
            }
            true
        }
        // Orca: write total layer number, this is used by Bambu printers only as of now
        else if is_tag(ETags::TotalLayerNumberPlaceholder) {
            self.export_lines.append_line(format!("; total layer number: {}\n", processor.m_layer_id), false);
            true
        } else {
            false
        }
    }

    /// GCodeProcessor.cpp:1358-1425: the placeholders within a line, for the times and the filament used, and for the print
    /// statistics known only after export.
    fn process_inline_placeholders(&self, gcode_line: &str, used_filament: &UsedFilament) -> String {
        let processor = self.processor;
        let time = processor.get_time(ETimeMode::Normal).max(0.0);
        let total_seconds = time as i32;
        let day_remainder_seconds = total_seconds % 86400;
        let silent_time = if processor.is_stealth_time_estimator_enabled() {
            processor.get_time_dhm(ETimeMode::Stealth)
        } else {
            short_time("N/A")
        };
        let costs = &processor.print_costs;
        let decimal = |value: f64| float_to_string_decimal_point(value, 2);
        let values = [
            (ETags::PrintTimeTotalSecPlaceholder, decimal(time)),
            (ETags::PrintTimeDayPlaceholder, (total_seconds / 86400).to_string()),
            (ETags::PrintTimeHourPlaceholder, (day_remainder_seconds / 3600).to_string()),
            (ETags::PrintTimeMinutePlaceholder, ((day_remainder_seconds % 3600) / 60).to_string()),
            (ETags::PrintTimeSecPlaceholder, (day_remainder_seconds % 60).to_string()),
            (ETags::UsedFilamentLengthPlaceholder, decimal(used_filament.total_mm / 1000.0)),
            (ETags::NormalPrintTimePlaceholder, processor.get_time_dhm(ETimeMode::Normal)),
            (ETags::SilentPrintTimePlaceholder, silent_time),
            (ETags::TotalWeightPlaceholder, decimal(used_filament.total_g)),
            (ETags::TotalCostPlaceholder, decimal(used_filament.total_cost + costs.time_cost * time / 3600.0)),
            (ETags::TotalWipeTowerCostPlaceholder, decimal(costs.total_wipe_tower_cost)),
            (ETags::TotalWipeTowerFilamentPlaceholder, decimal(costs.total_wipe_tower_filament)),
        ];
        values.into_iter().fold(gcode_line.to_string(), |line, (tag, value)| {
            line.replace(reserved_tag(tag, processor.s_is_bbl_printer), &value)
        })
    }

    /// GCodeProcessor.cpp:1444-1511: add lines M73 to exported gcode
    fn process_line_move(&mut self, g1_lines_counter: usize) {
        let processor = self.processor;
        for (i, machine) in processor.m_time_processor.machines.iter().enumerate().filter(|(_, machine)| machine.enabled) {
            // export pair <percent, remaining time>
            // Skip all machine.g1_times_cache below g1_lines_counter.
            let it = &mut self.exported[i].g1_times_cache_it;
            while machine.g1_times_cache.get(*it).is_some_and(|item| (item.id as usize) < g1_lines_counter) {
                *it += 1;
            }
            let next_item = machine.g1_times_cache.get(*it + 1);
            let Some(item) = machine.g1_times_cache.get(*it).filter(|item| item.id as usize == g1_lines_counter) else { continue };

            let to_export_main = (
                ((100.0 * item.elapsed_time) as f64 / machine.time) as i32,
                time_in_minutes((machine.time - item.elapsed_time as f64) as f32),
            );
            if self.exported[i].main != to_export_main {
                self.export_lines.append_line(self.format_line_m73_main(i, to_export_main.0, to_export_main.1), true);
                self.exported[i].main = to_export_main;
            }

            // export remaining time to next printer stop
            let stop_after = |elapsed_time: f32| machine.stop_times.partition_point(|t| !(elapsed_time < t.elapsed_time));
            let it_stop = stop_after(item.elapsed_time);
            let Some(stop_time) = machine.stop_times.get(it_stop) else { continue };
            let to_export_stop = time_in_minutes(stop_time.elapsed_time - item.elapsed_time);
            if self.exported[i].stop == to_export_stop {
                continue;
            }
            if to_export_stop > 0 {
                self.export_lines.append_line(self.format_line_m73_stop_int(i, to_export_stop), true);
                self.exported[i].stop = to_export_stop;
                continue;
            }
            let last_minute = time_in_last_minute(stop_time.elapsed_time - item.elapsed_time);
            let is_last = next_item.is_none_or(|next| {
                let shown = |time: f32| string_to_double_decimal_point(&format_time_float(time)).0;
                stop_after(next.elapsed_time) != it_stop
                    || (shown(last_minute) > 0.0 && shown(time_in_last_minute(stop_time.elapsed_time - next.elapsed_time)) == 0.0)
            });
            if is_last {
                let line = if it_stop == machine.stop_times.len() - 1 {
                    self.format_line_m73_stop_int(i, to_export_stop)
                } else {
                    self.format_line_m73_stop_float(i, last_minute)
                };
                self.export_lines.append_line(line, true);
                self.exported[i].stop = to_export_stop;
            }
        }
    }

    /// GCodeProcessor.cpp:1522-1603: add lines M104 to exported gcode
    fn process_line_t(&mut self, gcode_line: &str, backtrace: Backtrace) {
        let processor = self.processor;
        let cmd = GCodeLine::extract_cmd(gcode_line);

        let mut tool_number = -1;
        if !parse_number(&cmd[1..], &mut tool_number) {
            // invalid T<n> command, such as the "TIMELAPSE_TAKE_FRAME" gcode, just ignore
            return;
        }
        if tool_number == -1 {
            return;
        }
        let count = processor.m_filament_nozzle_temp.len();
        if tool_number < 0 || count as i32 <= tool_number {
            // Found an invalid value. The C++ means to clamp it to a valid one, but hands std::clamp the bounds first and
            // the number last: what comes out is the last extruder.
            tool_number = count as i32 - 1;
            // emit warning
            let warning = format!(
                "The G-code post-processor encountered an invalid tool change, maybe from custom G-code:\n> {gcode_line}Generated M104 lines may be incorrect."
            );
            log::error!("{warning}");
            self.warnings.push(warning);
        }

        let temperatures =
            if self.current_layer_id > 1 { &processor.m_filament_nozzle_temp } else { &processor.m_filament_nozzle_temp_first_layer };
        let temperature = temperatures[tool_number as usize];
        let real_tool = processor.m_physical_extruder_map.get(tool_number as usize).copied().unwrap_or(tool_number);
        let line_inserter = |time_diffs: &[f32]| {
            let seconds = |time: f32| time.round() as i32;
            // Orca: M104.1 for XL printers, I can't find the documentation for this so I copied the C++ comments from
            // Prusa-Firmware-Buddy here
            // M104.1: Early Set Hotend Temperature (preheat, and with stealth mode support)
            //
            // This GCode is used to tell the XL printer the time estimate when a tool will be used next,
            // so that the printer can start preheating the tool in advance.
            //
            // - `P` - <number> - time in seconds till the temperature S is required (in standard mode)
            // - `Q` - <number> - time in seconds till the temperature S is required (in stealth mode)
            // The rest is same as M104
            if processor.m_is_xl_printer {
                let times: String = ['P', 'Q'].iter().zip(time_diffs).map(|(letter, time)| format!(" {letter}{}", seconds(*time))).collect();
                format!("M104.1 T{tool_number}{times} S{temperature}\n")
            } else {
                let comment = format!("preheat T{real_tool} time: {}s", seconds(time_diffs[0]));
                GCodeWriter::set_temperature_flavor(temperature as u32, processor.m_flavor, false, real_tool, &comment)
            }
        };
        let line_replacer = |line: &str| {
            if !GCodeLine::cmd_is_str(line, "M104") {
                return None;
            }
            let mut gline = GCodeLine::new();
            GCodeReader::new().parse_line_str(line, |_, l| gline = l.clone());
            let cools_tool = gline.has_value(b'T').is_some_and(|val| val as i32 == real_tool) && gline.raw().contains("cooldown");
            cools_tool.then(|| "; removed M104\n".to_string())
        };
        self.export_lines.insert_lines(backtrace, &cmd, line_inserter, line_replacer);
    }
}

/// The next line of `gcode` from `begin` on, with its line end: `\r`, `\n` or both.
pub(super) fn next_line(gcode: &str, begin: usize) -> &str {
    let bytes = &gcode.as_bytes()[begin..];
    let mut end = bytes.iter().position(|c| matches!(c, b'\r' | b'\n')).unwrap_or(bytes.len());
    for eol in [b'\r', b'\n'] {
        if bytes.get(end) == Some(&eol) {
            end += 1;
        }
    }
    &gcode[begin..begin + end]
}

/// `GCodeProcessorResult::lines_ends`: the place after each line end.
pub(super) fn lines_ends(gcode: &str) -> Vec<usize> {
    gcode.bytes().enumerate().filter(|(_, c)| *c == b'\n').map(|(i, _)| i + 1).collect()
}

impl GCodeProcessor {
    /// GCodeProcessor.cpp:1169-1951. The C++ rewrites the file it was initialized with; this takes its text and returns
    /// the new one, and what the pass that preheats the next nozzle needs to know, on a printer that has it.
    pub(super) fn run_post_process(&mut self, gcode: &str) -> (String, Option<UsageBlocks>) {
        let used_filament = UsedFilament::new(&self.m_result);
        let backtrace_enabled = self.m_result.backtrace_enabled;
        let machines = &self.m_time_processor.machines;
        let write_type = if backtrace_enabled { EWriteType::ByTime } else { EWriteType::BySize };
        let mut post = PostProcessor {
            processor: self,
            export_lines: ExportLines::new(write_type, machines),
            exported: std::array::from_fn(|i| {
                let time = time_in_minutes(machines[i].time as f32);
                Exported { main: (0, time), stop: time, g1_times_cache_it: 0 }
            }),
            current_layer_id: 0,
            warnings: Vec::new(),
        };

        // Backtrace data for Tx gcode lines
        let backtrace_t = Backtrace { time: self.m_preheat_time, steps: self.m_preheat_steps };
        // In case there are multiple sources of backtracing, keeps track of the longest backtrack time needed
        // to flush the backtrace cache accordingly
        let mut max_backtrace_time = 120.0f32;

        let mut usage_blocks = self.m_enable_pre_heating.then(UsageBlocks::new);
        let nozzle_group_result = self.m_nozzle_group_result.as_deref();

        let mut g1_lines_counter = 0;
        let mut line_id = 0;
        let mut begin = 0;
        while begin < gcode.len() {
            let gcode_line = next_line(gcode, begin);
            begin += gcode_line.len();
            line_id += 1;
            let internal_g1_lines = post.export_lines.update(gcode_line, line_id, g1_lines_counter);
            let is_layer_change = |tag: &str| tag == reserved_tag(ETags::LayerChange, post.processor.s_is_bbl_printer);
            if gcode_line.trim_end_matches(['\r', '\n']).strip_prefix(';').is_some_and(is_layer_change) {
                post.current_layer_id += 1;
            }
            if let Some(blocks) = &mut usage_blocks {
                blocks.read_line(nozzle_group_result, gcode_line, line_id as u32, post.current_layer_id as i32);
            }
            // replace placeholder lines
            if !post.process_placeholders(gcode_line) {
                // Every inline placeholder contains '@', so a line without one has nothing to replace.
                let replaced = gcode_line.contains('@').then(|| post.process_inline_placeholders(gcode_line, &used_filament));
                let gcode_line = replaced.as_deref().unwrap_or(gcode_line);
                let is = |cmd: &str| GCodeLine::cmd_is_str(gcode_line, cmd);
                if let Some(comment) = used_filament.comment_for(gcode_line) {
                    post.export_lines.append_line(comment, false);
                } else if is("G0") || is("G1") || is("G2") || is("G3") {
                    // An arc is as many lines as it has chords.
                    post.export_lines.append_line(gcode_line.to_string(), false);
                    // add lines M73 where needed
                    post.process_line_move(g1_lines_counter + internal_g1_lines);
                    g1_lines_counter += 1 + internal_g1_lines;
                } else {
                    if is("G28") {
                        g1_lines_counter += 1;
                    } else if backtrace_enabled && GCodeLine::cmd_start_with(gcode_line, "T") {
                        // add lines M104 where needed
                        post.process_line_t(gcode_line, backtrace_t);
                        max_backtrace_time = max_backtrace_time.max(backtrace_t.time);
                    }
                    post.export_lines.append_line(gcode_line.to_string(), false);
                }
            }
            post.export_lines.write(1.1 * max_backtrace_time);
        }

        post.export_lines.flush();
        let PostProcessor { export_lines: ExportLines { out, m_gcode_lines_map, .. }, warnings, .. } = post;
        self.print_warnings.extend(warnings);

        if let Some(blocks) = &mut usage_blocks {
            blocks.close(self.m_nozzle_group_result.as_deref());
            blocks.remap(&m_gcode_lines_map);
        }

        self.m_result.lines_ends = lines_ends(&out);
        ExportLines::synchronize_moves(&m_gcode_lines_map, &mut self.m_result);
        (out, usage_blocks)
    }
}
