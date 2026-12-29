//! OrcaSlicer's `GCode/FanMover.cpp`: fan commands are moved ahead by the time the fan needs to speed up.

use libslic3r_snapmaker::c_str::{atof, atoi};
use crate::g_code_writer::{GCodeFormatter, GCodeWriter};
use libslic3r_snapmaker::config_access::ConfigAccess;
use crate::gcode::spiral_vase::reader_config;
use crate::print_config::enums::GCodeFlavor;
use libslic3r::g_code_reader::{Axis, GCodeLine, GCodeReader};
use libslic3r::libslic3r::EPSILON;

/// FanMover.hpp:16-29 `class BufferData`
#[derive(Clone)]
struct BufferData {
    raw: String,
    time: f32,
    fan_speed: i16,
    is_kickstart: bool,
    /// `is_support(role)`
    is_support: bool,
    x: f32,
    y: f32,
    z: f32,
    e: f32,
    dx: f32,
    dy: f32,
    dz: f32,
    de: f32,
}

impl BufferData {
    fn new(raw: String, time: f32, fan_speed: i16, is_kickstart: bool) -> Self {
        BufferData { raw, time, fan_speed, is_kickstart, is_support: false, x: 0.0, y: 0.0, z: 0.0, e: 0.0, dx: 0.0, dy: 0.0, dz: 0.0, de: 0.0 }
    }

    fn is_g1(&self) -> bool {
        self.raw.len() > 2 && self.raw.starts_with("G1 ")
    }
}

/// FanMover.cpp:48-69: not a number when the line has no such word.
fn get_axis_value(line: &str, axis: char) -> f32 {
    line.find([' ', axis].iter().collect::<String>().as_str()).map_or(f32::NAN, |pos| atof(&line[pos + 2..]) as f32)
}

/// FanMover.cpp:71-84
fn change_axis_value(line: &mut String, axis: char, new_value: f32, decimal_digits: usize) {
    let Some(pos) = line.find([' ', axis].iter().collect::<String>().as_str()).map(|pos| pos + 2) else { return };
    let end = line.get(pos + 1..).and_then(|rest| rest.find([' ', ';'])).map_or(line.len(), |i| pos + 1 + i);
    line.replace_range(pos..end, &format!("{new_value:.decimal_digits$}"));
}

/// FanMover.cpp:86-113
fn get_fan_speed(line: &str, flavor: GCodeFlavor) -> i16 {
    if line.starts_with("M106") {
        if matches!(flavor, GCodeFlavor::GcfMach3 | GCodeFlavor::GcfMachinekit) {
            return get_axis_value(line, 'P') as i16;
        }
        // Bambu machines use both M106 P1(not P0!) and M106 for part cooling fan.
        // Non-bambu machines usually use M106 (without P parameter) for part cooling fan.
        // P2 is reserved for auxiliary fan regardless of bambu or not.
        // To keep compatibility with Bambu machines, we accept M106 and M106 P1 as the only two valid form
        // of gcode that control the part cooling fan. Any other command will be ignored!
        let idx = get_axis_value(line, 'P');
        if !idx.is_nan() && idx != 1.0 {
            return -1;
        }
        get_axis_value(line, 'S') as i16
    } else if line.starts_with("M127") || line.starts_with("M107") {
        0
    } else if matches!(flavor, GCodeFlavor::GcfMakerWare | GCodeFlavor::GcfSailfish) && line.starts_with("M126") {
        get_axis_value(line, 'T') as i16
    } else {
        -1
    }
}

/// FanMover.hpp:31-99 `class FanMover`
pub struct FanMover {
    nb_seconds_delay: f32,
    relative_e: bool,
    only_overhangs: bool,
    kickstart: f32,
    flavor: GCodeFlavor,
    part_cooling_fan_min_pwm: u32,
    m_high_precision: bool,
    m_parser: GCodeReader,
    state: State,
}

/// The members of `FanMover` a parsed line changes.
struct State {
    // current value (at the back of the buffer), when parsing a new line
    /// `current_role == erOverhangPerimeter`
    current_role_is_overhang: bool,
    /// `is_support(current_role)`
    current_role_is_support: bool,
    /// in unit/second
    m_current_speed: f64,
    m_is_custom_gcode: bool,

    // variable for when you add a line (front of the buffer)
    m_front_buffer_fan_speed: i32,
    m_back_buffer_fan_speed: i32,
    m_current_kickstart: BufferData,

    m_buffer: Vec<BufferData>,
    m_buffer_time_size: f64,

    /// The output of process_layer()
    m_process_output: String,
}

impl FanMover {
    /// FanMover.hpp:66-74. `with_D_option` is stored by the C++ and never read.
    pub fn new(writer: &GCodeWriter, nb_seconds_delay: f32, relative_e: bool, only_overhangs: bool, kickstart: f32) -> Self {
        let mut m_parser = GCodeReader::new();
        m_parser.apply_config(reader_config(&writer.config));
        FanMover {
            nb_seconds_delay: if nb_seconds_delay > 0.0 { nb_seconds_delay.max(0.01) } else { 0.0 },
            relative_e,
            only_overhangs,
            kickstart,
            flavor: writer.get_gcode_flavor(),
            part_cooling_fan_min_pwm: writer.config.int("part_cooling_fan_min_pwm").max(0) as u32,
            m_high_precision: writer.config.boolean("high_precision_gcode"),
            m_parser,
            state: State {
                current_role_is_overhang: false,
                current_role_is_support: false,
                m_current_speed: 1000.0 / 60.0,
                m_is_custom_gcode: false,
                m_front_buffer_fan_speed: 0,
                m_back_buffer_fan_speed: 0,
                m_current_kickstart: BufferData::new(String::new(), -1.0, 0, false),
                m_buffer: Vec::new(),
                m_buffer_time_size: 0.0,
                m_process_output: String::new(),
            },
        }
    }

    /// FanMover.cpp:21-42. Adds the gcode contained in the given string to the analysis and returns it after removing
    /// the workcodes
    pub fn process_gcode(&mut self, gcode: &str, flush: bool) -> String {
        self.state.m_process_output.clear();

        // recompute buffer time to recover from rounding
        self.state.m_buffer_time_size = self.state.m_buffer.iter().fold(0.0, |size, data| size + f64::from(data.time));

        if !gcode.is_empty() {
            let mut parser = std::mem::take(&mut self.m_parser);
            parser.parse_buffer(gcode, |reader, line| self._process_gcode_line(reader, line));
            self.m_parser = parser;
        }

        if flush {
            for data in std::mem::take(&mut self.state.m_buffer) {
                self.state.m_process_output += &data.raw;
                self.state.m_process_output.push('\n');
                // Orca: Keep the emitted fan state in sync when flushing buffered fan commands.
                if data.fan_speed >= 0 {
                    self.state.m_front_buffer_fan_speed = i32::from(data.fan_speed);
                }
                self.state.m_buffer_time_size -= f64::from(data.time);
            }
        }

        std::mem::take(&mut self.state.m_process_output)
    }

    /// FanMover.cpp:115-176
    fn _put_in_middle_g1(&mut self, item_to_split: usize, nb_sec_since_itemtosplit_start: f32, line_to_write: BufferData) {
        let relative_e = self.relative_e;
        let m_high_precision = self.m_high_precision;
        let buffer = &mut self.state.m_buffer;
        let item = &mut buffer[item_to_split];
        if f64::from(nb_sec_since_itemtosplit_start) > f64::from(item.time) * 0.9 {
            // doesn't really need to be split, print it after
            buffer.insert(item_to_split + 1, line_to_write);
        } else if f64::from(nb_sec_since_itemtosplit_start) < f64::from(item.time) * 0.1 {
            // doesn't really need to be split, print it before
            // will also print before if line_to_split.time == 0
            buffer.insert(item_to_split, line_to_write);
        } else if item.is_g1() {
            let percent = nb_sec_since_itemtosplit_start / item.time;
            let high_precision = m_high_precision && !item.is_support;
            let xyz_digits = GCodeFormatter::xyz_digits(high_precision);
            let e_digits = GCodeFormatter::e_digits(high_precision);
            let mut before = item.clone();
            before.time *= percent;
            item.time *= 1.0 - percent;
            if item.dx != 0.0 {
                before.dx = item.dx * percent;
                item.x += before.dx;
                item.dx *= 1.0 - percent;
                let value = before.x + before.dx;
                change_axis_value(&mut before.raw, 'X', value, xyz_digits);
            }
            if item.dy != 0.0 {
                before.dy = item.dy * percent;
                item.y += before.dy;
                item.dy *= 1.0 - percent;
                let value = before.y + before.dy;
                change_axis_value(&mut before.raw, 'Y', value, xyz_digits);
            }
            if item.dz != 0.0 {
                before.dz = item.dz * percent;
                item.z += before.dz;
                item.dz *= 1.0 - percent;
                let value = before.z + before.dz;
                change_axis_value(&mut before.raw, 'Z', value, xyz_digits);
            }
            if item.de != 0.0 {
                before.de = item.de * percent;
                if relative_e {
                    let value = before.de;
                    change_axis_value(&mut before.raw, 'E', value, e_digits);
                    item.de *= 1.0 - percent;
                    change_axis_value(&mut item.raw, 'E', item.de, e_digits);
                } else {
                    item.e += before.de;
                    item.de *= 1.0 - percent;
                    let value = before.e + before.de;
                    change_axis_value(&mut before.raw, 'E', value, e_digits);
                }
            }
            // add before then line_to_write, then there is the modified data.
            buffer.splice(item_to_split..item_to_split, [before, line_to_write]);
        } else {
            // not a G1, print it before
            buffer.insert(item_to_split, line_to_write);
        }
    }

    /// FanMover.cpp:178-220, with the line at the front of the buffer as `line_to_split`
    fn _print_in_middle_g1(&mut self, nb_sec: f32, line_to_write: &str) {
        let relative_e = self.relative_e;
        let m_high_precision = self.m_high_precision;
        let State { m_buffer, m_process_output, .. } = &mut self.state;
        let line_to_split = &mut m_buffer[0];
        let mut print = |line: &str| {
            *m_process_output += line;
            m_process_output.push('\n');
        };
        let line_to_write = line_to_write.strip_suffix('\n').unwrap_or(line_to_write);
        if f64::from(nb_sec) < f64::from(line_to_split.time) * 0.1 {
            // Doesn't need to be split: the insertion point is at the start.
            print(line_to_write);
            print(&line_to_split.raw);
        } else if f64::from(nb_sec) > f64::from(line_to_split.time) * 0.9 {
            // Doesn't need to be split: the insertion point is at the end.
            print(&line_to_split.raw);
            print(line_to_write);
        } else if line_to_split.is_g1() {
            let percent = nb_sec / line_to_split.time;
            let high_precision = m_high_precision && !line_to_split.is_support;
            let xyz_digits = GCodeFormatter::xyz_digits(high_precision);
            let e_digits = GCodeFormatter::e_digits(high_precision);
            let mut before = line_to_split.raw.clone();
            for (axis, value, delta) in
                [('X', line_to_split.x, line_to_split.dx), ('Y', line_to_split.y, line_to_split.dy), ('Z', line_to_split.z, line_to_split.dz)]
            {
                if delta != 0.0 {
                    change_axis_value(&mut before, axis, delta.mul_add(percent, value), xyz_digits);
                }
            }
            if line_to_split.de != 0.0 {
                if relative_e {
                    change_axis_value(&mut before, 'E', line_to_split.de * percent, e_digits);
                    change_axis_value(&mut line_to_split.raw, 'E', line_to_split.de * (1.0 - percent), e_digits);
                } else {
                    change_axis_value(&mut before, 'E', line_to_split.de.mul_add(percent, line_to_split.e), e_digits);
                }
            }
            print(&before);
            print(line_to_write);
            print(&line_to_split.raw);
        } else {
            // not a G1, print it before
            print(line_to_write);
            print(&line_to_split.raw);
        }
    }

    fn remove_from_buffer(&mut self, idx: usize) {
        let data = self.state.m_buffer.remove(idx);
        self.state.m_buffer_time_size -= f64::from(data.time);
    }

    /// FanMover.cpp:222-238
    fn _remove_slow_fan(&mut self, min_speed: i16, mut past_sec: f32) {
        // erase fan in the buffer -> don't slowdown if you are in the process of step-up.
        // we began at the "recent" side , and remove as long as we don't push past_sec to 0
        let mut it = 0;
        while it < self.state.m_buffer.len() && past_sec > 0.0 {
            past_sec -= self.state.m_buffer[it].time;
            let fan_speed = self.state.m_buffer[it].fan_speed;
            if fan_speed >= 0 && fan_speed < min_speed {
                // found something that is lower than us
                self.remove_from_buffer(it);
            } else {
                it += 1;
            }
        }
    }

    /// FanMover.cpp:240-243
    fn _set_fan(&self, speed: i16) -> String {
        GCodeWriter::set_fan_flavor(self.flavor, i32::from(speed) as u32, self.part_cooling_fan_min_pwm)
    }

    fn print_line(&mut self, line: &str) {
        self.state.m_process_output += line;
        self.state.m_process_output.push('\n');
    }

    /// The print of a fan command ahead of the buffer (FanMover.cpp:364-369 and 403-408).
    fn print_fan_command(&mut self, command: &str, command_line_end: &str) {
        let delay = f64::from(self.nb_seconds_delay);
        let front = self.state.m_buffer.first().map(|data| data.time);
        if front.is_some_and(|time| self.state.m_buffer_time_size - f64::from(time) * 0.1 > delay) {
            self._print_in_middle_g1((self.state.m_buffer_time_size - delay) as f32, command);
            self.remove_from_buffer(0);
        } else {
            self.state.m_process_output += command;
            self.state.m_process_output += command_line_end;
        }
    }

    /// FanMover.cpp:287-569. The current extruder `_process_T` keeps is not read by anything.
    fn _process_gcode_line(&mut self, reader: &GCodeReader, line: &GCodeLine) {
        // processes 'normal' gcode lines
        let mut need_flush = false;
        let cmd = line.cmd();
        let mut time = 0.0_f64;
        let mut fan_speed: i16 = -1;
        if cmd.len() > 1 {
            if line.has_f() {
                self.state.m_current_speed = f64::from(line.f() / 60.0);
            }
            match cmd.as_bytes()[0].to_ascii_uppercase() {
                b'G' => {
                    if matches!(atoi(&cmd[1..]), 0 | 1) {
                        let distx = f64::from(line.dist_x(reader));
                        let disty = f64::from(line.dist_y(reader));
                        let distz = f64::from(line.dist_z(reader));
                        let dist = distz.mul_add(distz, distx.mul_add(distx, disty * disty));
                        if dist > 0.0 {
                            time = dist.sqrt() / self.state.m_current_speed;
                        }
                    }
                }
                b'M' => {
                    fan_speed = get_fan_speed(line.raw(), self.flavor);
                    if fan_speed >= 0 {
                        const FAN_BASELINE: f64 = 255.0;
                        fan_speed = (f64::from(100 * i32::from(fan_speed)) / FAN_BASELINE) as i16;
                        // speed change: stop kickstart reverting if any
                        self.state.m_current_kickstart.time = -1.0;
                        if self.state.m_is_custom_gcode {
                            // have to flush the buffer to avoid erasing a fan command.
                            need_flush = true;
                        } else {
                            // if slow down => put in the queue. if not =>
                            if self.state.m_back_buffer_fan_speed < i32::from(fan_speed) {
                                time = self.speed_up(line, time, fan_speed);
                            }
                            // update back buffer fan speed
                            self.state.m_back_buffer_fan_speed = i32::from(fan_speed);
                        }
                    }
                }
                _ => {}
            }
        } else if let Some(comment) = line.raw().strip_prefix(';') {
            if line.raw().len() > 10 {
                if let Some(extrusion_string) = comment.strip_prefix("TYPE:") {
                    // get the type of the next extrusions
                    self.state.current_role_is_overhang = extrusion_string == "Overhang wall";
                    self.state.current_role_is_support = matches!(extrusion_string, "Support" | "Support interface" | "Support transition");
                }
            }
            if comment.starts_with("_FAN_MOVER_SKIP_") {
                // Internal markers: read here, then dropped from the output.
                self.state.m_is_custom_gcode = comment.starts_with("_FAN_MOVER_SKIP_START");
                time = -1.0;
            }
            if line.raw().len() > 16 && comment.starts_with(" custom gcode") {
                self.state.m_is_custom_gcode = !comment.starts_with(" custom gcode end");
            }
        }

        // puts the line back into the gcode
        if time < 0.0 {
            return;
        }
        let mut new_data = BufferData::new(line.raw().to_string(), time as f32, fan_speed, false);
        new_data.is_support = self.state.current_role_is_support;
        if line.has(Axis::X) {
            new_data.x = reader.x();
            new_data.dx = line.dist_x(reader);
        }
        if line.has(Axis::Y) {
            new_data.y = reader.y();
            new_data.dy = line.dist_y(reader);
        }
        if line.has(Axis::Z) {
            new_data.z = reader.z();
            new_data.dz = line.dist_z(reader);
        }
        if line.has(Axis::E) {
            new_data.e = reader.e();
            new_data.de = if self.relative_e { line.e() } else { line.dist_e(reader) };
        }
        self.state.m_buffer_time_size += f64::from(new_data.time);
        self.state.m_buffer.push(new_data);

        if self.state.m_current_kickstart.time > 0.0 && time > 0.0 {
            let kickstart = &mut self.state.m_current_kickstart;
            kickstart.time = (f64::from(kickstart.time) - time) as f32;
            if kickstart.time < 0.0 {
                let nb_sec = (time + f64::from(kickstart.time)) as f32;
                let data = BufferData::new(kickstart.raw.clone(), 0.0, kickstart.fan_speed, true);
                self._put_in_middle_g1(self.state.m_buffer.len() - 1, nb_sec, data);
            }
        }

        // if buffer too big, flush it.
        while let Some(frontdata) = self.state.m_buffer.first() {
            if !need_flush && self.state.m_buffer_time_size - f64::from(frontdata.time) <= f64::from(self.nb_seconds_delay) - EPSILON {
                break;
            }
            let front_fan_speed = i32::from(frontdata.fan_speed);
            if front_fan_speed < 0 || front_fan_speed != self.state.m_front_buffer_fan_speed || frontdata.is_kickstart {
                if frontdata.is_kickstart && front_fan_speed < self.state.m_front_buffer_fan_speed {
                    // you have to slow down! not kickstart! rewrite the fan speed.
                    let gcode = self._set_fan(frontdata.fan_speed);
                    self.state.m_process_output += &gcode;
                    self.state.m_front_buffer_fan_speed = front_fan_speed;
                } else {
                    let raw = frontdata.raw.clone();
                    self.print_line(&raw);
                    if front_fan_speed >= 0 {
                        // note that this is the only place where the fan_speed is set and we print from the buffer, as if the fan_speed >= 0 => time == 0
                        // and as this flush all time == 0 lines from the back of the queue...
                        self.state.m_front_buffer_fan_speed = front_fan_speed;
                    }
                }
            }
            self.remove_from_buffer(0);
        }
    }

    /// FanMover.cpp:339-466: a fan command that raises the speed. Returns the time of its line, negative when the line
    /// itself is not to be put in the queue.
    fn speed_up(&mut self, line: &GCodeLine, time: f64, fan_speed: i16) -> f64 {
        const FAN_BASELINE: i16 = 255;
        let speed = i32::from(fan_speed);
        if self.nb_seconds_delay > 0.0 && (!self.only_overhangs || self.state.current_role_is_overhang) {
            // this M106 need to go in the past
            // check if we have ( kickstart and not in slowdown )
            if self.kickstart > 0.0 && speed > self.state.m_front_buffer_fan_speed {
                // stop current kickstart , it's not relevant anymore
                if self.state.m_current_kickstart.time > 0.0 {
                    self.state.m_current_kickstart.time = -1.0;
                }

                // if kickstart
                // first erase everything lower that that value
                self._remove_slow_fan(fan_speed, (self.state.m_buffer_time_size + 1.0) as f32);
                // then erase everything lower that kickstart
                self._remove_slow_fan(FAN_BASELINE, self.kickstart);
                // print me
                let full_speed = self._set_fan(100);
                self.print_fan_command(&full_speed, "");
                // write it in the queue if possible
                let mut time_count = self.kickstart * (speed - self.state.m_front_buffer_fan_speed) as f32 / 100.0;
                let mut it = 0;
                while it < self.state.m_buffer.len() && time_count > 0.0 {
                    let item_time = self.state.m_buffer[it].time;
                    time_count -= item_time;
                    if time_count < 0.0 {
                        // found something that is lower than us
                        self._put_in_middle_g1(it, item_time + time_count, BufferData::new(line.raw().to_string(), 0.0, fan_speed, true));
                        // found, stop
                        break;
                    }
                    it += 1;
                }
                if time_count > 0.0 {
                    // can't place it in the buffer, use m_current_kickstart
                    self.start_kickstart(line, fan_speed, time_count);
                }
            } else {
                // first erase everything lower that that value
                self._remove_slow_fan(fan_speed, (self.state.m_buffer_time_size + 1.0) as f32);
                // then write the fan command
                self.print_fan_command(line.raw(), "\n");
            }
            self.state.m_front_buffer_fan_speed = speed;
            // don't put this command in the queue
            return -1.0;
        }
        if self.kickstart <= 0.0 {
            // nothing to do
            // we don't put time = -1; so it will printed in the buffer as other line are done
            return time;
        }
        let kickstart_duration = self.kickstart * (speed - self.state.m_back_buffer_fan_speed) as f32 / 100.0;
        if self.state.m_current_kickstart.time > 0.0 {
            // cherry-pick this one: add some duration to the kickstart and use it for me.
            // i'm printed by the m_current_kickstart
            self.start_kickstart(line, fan_speed, self.state.m_current_kickstart.time + kickstart_duration);
            return -1.0;
        }
        if self.state.m_back_buffer_fan_speed < speed - 10 {
            // only kickstart if more than 10% change
            // if kickstart, write the M106 S[fan_baseline] first
            // set the target speed and set the kickstart flag
            let data = BufferData::new(self._set_fan(100), 0.0, fan_speed, true);
            self.state.m_buffer.push(data);
            // kickstart!
            // add the normal speed line for the future
            self.start_kickstart(line, fan_speed, kickstart_duration);
            // don't write this line, as it will need to be delayed
            return -1.0;
        }
        time
    }

    fn start_kickstart(&mut self, line: &GCodeLine, fan_speed: i16, time: f32) {
        let kickstart = &mut self.state.m_current_kickstart;
        kickstart.fan_speed = fan_speed;
        kickstart.time = time;
        kickstart.raw = line.raw().to_string();
    }
}
