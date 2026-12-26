//! The commands of the G-code (GCodeProcessor.cpp:2861-2950, 4252-4320, 6493-7305), apart from the moves and the changes of
//! the filament.
//!
//! The pressure advance (`M900`, `M572`, `SET_PRESSURE_ADVANCE`) is not read: only the preview shows it.

use super::filament_change::nozzle_of;
use super::moves::G1DiscretizationOrigin;
use super::*;
use libslic3r::locales_utils::string_to_double_decimal_point;

/// GCodeProcessor.hpp `struct KlipperGCodeState`: what `SAVE_GCODE_STATE` keeps under a name.
#[derive(Clone, Copy)]
pub(super) struct KlipperGCodeState {
    origin: AxisCoords,
    axis_origin_known: [bool; 3],
    position: AxisCoords,
    axis_position_known: [bool; 3],
    global_positioning_type: EPositioningType,
    e_local_positioning_type: EPositioningType,
    feedrate: f32,
}

fn is_space(c: u8) -> bool {
    matches!(c, b' ' | b'\t' | b'\n' | b'\r' | 0x0b | 0x0c)
}

/// Klipper cuts the line at the first ';' before it reads the parameters.
fn klipper_command(raw: &str) -> &str {
    raw.split(';').next().unwrap_or_default()
}

/// The `KEY = value` pairs of a Klipper command, each after a space (or at the start of the line, when `at_start`): the
/// key, and the text up to the next space.
fn klipper_params(command: &str, at_start: bool) -> impl Iterator<Item = (&str, &str)> {
    let b = command.as_bytes();
    let mut pos = 0;
    std::iter::from_fn(move || {
        while pos < b.len() {
            let start = pos;
            let begin = if is_space(b[start]) { start + 1 } else { start };
            pos += 1;
            if begin == start && !(at_start && start == 0) {
                continue;
            }
            let run = |from: usize, f: fn(u8) -> bool| from + b[from..].iter().take_while(|c| f(**c)).count();
            let key_end = run(begin, |c| c.is_ascii_alphabetic() || c == b'_');
            let equals = run(key_end, is_space);
            if key_end == begin || b.get(equals) != Some(&b'=') {
                continue;
            }
            let value = run(equals + 1, is_space);
            let end = run(value, |c| !is_space(c));
            if end == value {
                continue;
            }
            pos = end;
            return Some((&command[begin..key_end], &command[value..end]));
        }
        None
    })
}

/// GCodeProcessor.cpp:6782-6791 `klipper_param`: value of a Klipper "KEY=value" parameter, when the line has one.
fn klipper_param<'a>(raw: &'a str, key: &str) -> Option<&'a str> {
    klipper_params(klipper_command(raw), true).find(|(name, _)| name.eq_ignore_ascii_case(key)).map(|(_, value)| value)
}

/// A number as the pattern of `process_SET_VELOCITY_LIMIT` writes it: without a minus, with digits.
fn velocity_limit_value(text: &str) -> Option<f32> {
    let digits = text.strip_prefix('+').unwrap_or(text);
    if !digits.starts_with(|c: char| c.is_ascii_digit() || c == '.') {
        return None;
    }
    digits.parse().ok().filter(|value: &f32| value.is_finite())
}

/// GCodeProcessor.cpp:6578-6618: the axes a G28 names.
fn g28_homed_axes(raw: &str) -> [bool; 3] {
    let mut homed = [false; 3];
    let command = raw.split(';').next().unwrap_or_default();
    // The first word is the command, which is empty when the line begins with a space.
    for word in command.split([' ', '\t']).skip(1).filter(|word| !word.is_empty()) {
        let word = word.as_bytes();
        let axis = |c: u8| matches!(c.to_ascii_uppercase(), b'X' | b'Y' | b'Z').then(|| (c.to_ascii_uppercase() - b'X') as usize);
        if word.iter().all(|c| axis(*c).is_some()) {
            for a in word.iter().filter_map(|c| axis(*c)) {
                homed[a] = true;
            }
        } else if let Some(a) = axis(word[0]) {
            if word.get(1).is_some_and(|c| c.is_ascii_digit() || matches!(c, b'+' | b'-' | b'.')) {
                homed[a] = true;
            }
        }
    }
    homed
}

/// Writes the value into the place of the mode in every slot of an array that holds two modes for each kind of nozzle: a
/// firmware command changes the limits of the whole machine.
fn set_all_slots(option: &mut [f32], mode: usize, value: f32) {
    for slot_base in (0..option.len()).step_by(2) {
        set_option_value(option, slot_base + mode, value);
    }
}

impl GCodeProcessor {
    /// GCodeProcessor.cpp:4252-4318
    pub(super) fn process_gcode_line(&mut self, line: &GCodeLine, producers_enabled: bool) {
        self.m_line_id += 1;

        // update start position
        self.m_start_position = self.m_end_position;

        let cmd = line.cmd();
        if self.m_flavor == GCodeFlavor::GcfKlipper {
            let handlers: [(&str, fn(&mut Self, &GCodeLine)); 4] = [
                ("SET_VELOCITY_LIMIT", Self::process_set_velocity_limit),
                ("SET_PRESSURE_ADVANCE", |_, _| {}),
                ("SAVE_GCODE_STATE", Self::process_save_gcode_state),
                ("RESTORE_GCODE_STATE", Self::process_restore_gcode_state),
            ];
            if let Some((_, handler)) = handlers.iter().find(|(name, _)| cmd.eq_ignore_ascii_case(name)) {
                handler(self, line);
                return;
            }
        }

        if cmd.len() > 1 {
            // process command lines
            self.process_command(line);
        } else {
            // Orca: skip the indentation before the ';', as parse_file() does when a .gcode file is opened, so an
            // indented ";VG1" or tag (e.g. inside a custom G-code {if} block) is processed like an unindented one.
            let comment = line.raw().trim_start_matches([' ', '\t']);
            let Some(content) = comment.strip_prefix(';').filter(|content| content.len() > 1) else { return };
            if content.starts_with(['V', 'v']) {
                let mut new_line = GCodeLine::new();
                GCodeReader::new().parse_line_str(content, |_, gline| new_line = gline.clone());
                self.process_command(&new_line);
            } else {
                // Process tags embedded into comments. Tag comments always start at the start of a line
                // with a comment and continue with a tag without any whitespace separator.
                self.process_tags(content, producers_enabled);
            }
        }
    }

    /// `register_commands` and `CommandProcessor::process_comand` (GCodeProcessor.cpp:2861-2947, 295-316): a command is known
    /// in capitals and in small letters, not in a mix of both.
    fn process_command(&mut self, line: &GCodeLine) {
        let cmd = line.cmd().as_bytes();
        // Every longer command that begins with a T is one.
        if cmd.len() > 1 && matches!(cmd[0], b'T' | b't') {
            self.process_t_line(line); // Select Tool
            return;
        }
        let mut upper = [0u8; 5];
        let Some(upper) = upper.get_mut(..cmd.len()) else { return };
        upper.copy_from_slice(cmd);
        upper.make_ascii_uppercase();
        if cmd != &*upper && cmd.iter().any(u8::is_ascii_uppercase) {
            return;
        }
        match &*upper {
            b"G0" | b"G1" => self.process_g1(line), // Move
            b"G2" => self.process_g2_g3(line, true), // Move
            b"G3" => self.process_g2_g3(line, false), // Move
            b"G4" => self.process_g4(line),         // Delay
            b"G10" => self.process_g10(line),       // Retract, or set tool temperature on RepRapFirmware
            b"G11" => self.process_g11(),           // Unretract
            b"G20" => self.m_units = EUnits::Inches,
            b"G21" => self.m_units = EUnits::Millimeters,
            // Firmware controlled retract: stores retract move
            b"G22" => self.store_move_vertex(EMoveType::Retract),
            // Firmware controlled unretract: stores unretract move
            b"G23" => self.store_move_vertex(EMoveType::Unretract),
            b"G28" => self.process_g28(line), // Move to origin
            b"G29" => self.process_g29(),
            b"G90" => self.m_global_positioning_type = EPositioningType::Absolute,
            b"G91" => self.m_global_positioning_type = EPositioningType::Relative,
            b"G92" => self.process_g92(line), // Set Position
            b"M1" => self.simulate_st_synchronize(0.0, EMoveType::Noop), // Sleep or Conditional stop
            b"M82" => self.m_e_local_positioning_type = EPositioningType::Absolute, // Set extruder to absolute mode
            b"M83" => self.m_e_local_positioning_type = EPositioningType::Relative, // Set extruder to relative mode
            b"M104" | b"VM104" => self.process_m104(line), // Set extruder temperature
            b"M106" => self.process_m106(line), // Set fan speed
            b"M107" => self.m_fan_speed = 0.0, // Disable fan
            b"M108" => self.process_tool_change_line(line, GCodeFlavor::GcfSailfish), // Set tool (Sailfish)
            b"M109" | b"VM109" => self.process_m109(line), // Set extruder temperature and wait
            b"M132" => self.process_m132(line), // Recall stored home offsets
            b"M135" => self.process_tool_change_line(line, GCodeFlavor::GcfMakerWare), // Set tool (MakerWare)
            b"M140" => self.process_m140(line), // Set bed temperature
            b"M190" => self.process_m190(line), // Wait bed temperature
            b"M191" => self.process_m191(line), // Wait chamber temperature
            b"M201" => self.process_m201(line), // Set max printing acceleration
            b"M203" => self.process_m203(line), // Set maximum feedrate
            b"M204" => self.process_m204(line), // Set default acceleration
            b"M205" => self.process_m205(line), // Advanced settings
            b"M221" => self.process_m221(line), // Set extrude factor override percentage
            b"M400" => self.process_m400(line), // BBS delay
            b"M401" => self.process_m401(),   // Repetier: Store x, y and z position
            b"M402" => self.process_m402(line), // Repetier: Go to stored position
            b"M566" => self.process_m566(line), // Set allowable instantaneous speed change
            b"M622" => self.process_m622(line),
            b"M623" => self.m_measure_g29_time = false,
            b"M702" => self.process_m702(line), // Unload the current filament into the MK3 MMU2 unit at the end of print.
            b"M1020" => self.process_m1020(line), // Select Tool
            b"M6211" => self.process_m6211(line),
            b"SYNC" => self.process_sync(line), // SYNC TIME
            b"VG1" => self.process_vg1(line),
            _ => {}
        }
    }

    /// GCodeProcessor.cpp:6493-6501
    fn process_g4(&mut self, line: &GCodeLine) {
        if let Some(time) = delay(line) {
            self.simulate_st_synchronize(time, EMoveType::Noop);
        }
    }

    /// GCodeProcessor.cpp:6504-6514. Firmware may split one bed-leveling sequence across multiple G29 subcommands.
    fn process_g29(&mut self) {
        const G29_TIME: f32 = 260.0;
        let should_add_time = !self.s_is_bbl_printer || self.m_measure_g29_time;
        if should_add_time && !self.m_g29_time_added {
            self.simulate_st_synchronize(G29_TIME, EMoveType::Noop);
            self.m_g29_time_added = true;
        }
    }

    /// GCodeProcessor.cpp:6516-6543
    fn process_g10(&mut self, line: &GCodeLine) {
        // Orca: RepRapFirmware's G10 with parameters sets tool temperatures, offsets or workplaces, only a bare G10 retracts
        let has_parameters = b"PRSL".iter().any(|c| line.has_char(*c)) || line.has_x() || line.has_y() || line.has_z();
        if self.m_flavor == GCodeFlavor::GcfRepRapFirmware && has_parameters {
            if let Some(new_temp) = line.has_value(b'S') {
                let filament_id = line.has_value(b'P').map_or(self.filament_id() as i32, |tool| tool as i32);
                // Orca: RRF turns a heater off with a negative temperature
                if let Some(temp) = usize::try_from(filament_id).ok().and_then(|id| self.m_extruder_temps.get_mut(id)) {
                    *temp = new_temp.max(0.0);
                }
            }
            return;
        }

        let value = |key: &str| self.m_parser_config.float_at(key, self.parser_extruder_id());
        let (e, f) = (-value("retraction_length"), value("retraction_speed") * 60.0);
        self.process_retract_line(e, f);
    }

    /// GCodeProcessor.cpp:6545-6557
    fn process_g11(&mut self) {
        let value = |key: &str| self.m_parser_config.float_at(key, self.parser_extruder_id());
        let (e, f) = (value("retraction_length") + value("retract_restart_extra"), value("deretraction_speed") * 60.0);
        self.process_retract_line(e, f);
    }

    /// `m_extruder_id` as the place in the settings of the reader: before the first filament there is none, which gives the
    /// first value.
    fn parser_extruder_id(&self) -> usize {
        self.m_extruder_id.map_or(u8::MAX as usize, usize::from)
    }

    /// Emulate G1 retract, decrement G1 count as it's will be incremented in process_G1, but it's fake G1
    fn process_retract_line(&mut self, e: f64, f: f64) {
        let mut line = GCodeLine::new();
        line.set(&self.m_parser, Axis::E, e as f32, 3);
        line.set(&self.m_parser, Axis::F, f as f32, 3);
        // Orca: Firmware retract emulation must not change the modal G1 feedrate.
        let feedrate = self.m_feedrate;
        self.m_g1_line_id = self.m_g1_line_id.wrapping_sub(1);
        self.process_g1(&line);
        self.m_feedrate = feedrate;
    }

    /// GCodeProcessor.cpp:6620-6656
    fn process_g28(&mut self, line: &GCodeLine) {
        let mut new_line_raw = line.cmd().to_string();
        let homed = g28_homed_axes(line.raw());
        for (homed, axis) in homed.iter().zip([" X0", " Y0", " Z0"]) {
            if *homed {
                new_line_raw.push_str(axis);
            }
        }
        if !homed.contains(&true) {
            new_line_raw.push_str(" X0  Y0  Z0");
        }

        let mut new_gline = GCodeLine::new();
        GCodeReader::new().parse_line_str(&new_line_raw, |_, gline| new_gline = gline.clone());
        self.m_processing_homing_move = true;
        self.process_g1(&new_gline);
        self.m_processing_homing_move = false;

        // G28's physical endpoint is printer-specific even though the preview uses
        // zero. Wait for a subsequent explicit absolute coordinate before checking
        // a path from any homed axis.
        let homes_all = !homed.contains(&true);
        for axis in (X..=Z).filter(|&axis| homes_all || homed[axis]) {
            self.m_axis_position_known[axis] = false;
            self.m_axis_origin_known[axis] = true;
        }
    }

    /// GCodeProcessor.cpp:6668-6722
    fn process_g92(&mut self, line: &GCodeLine) {
        let lengths_scale_factor = self.lengths_scale_factor();
        let mut any_found = false;

        for (a, axis) in [Axis::X, Axis::Y, Axis::Z].into_iter().enumerate() {
            if line.has(axis) {
                self.m_axis_origin_known[a] = self.m_axis_position_known[a];
                self.m_origin[a] = self.m_end_position[a] - (line.value(axis) * lengths_scale_factor) as f64;
                any_found = true;
            }
        }

        if line.has_e() {
            // extruder coordinate can grow to the point where its float representation does not allow for proper addition with
            // small increments, we set the value taken from the G92 line as the new current position for it
            self.m_end_position[E] = (line.e() * lengths_scale_factor) as f64;
            any_found = true;
        } else {
            self.simulate_st_synchronize(0.0, EMoveType::Noop);
        }

        if !any_found && !line.has_unknown_axis() {
            // The G92 may be called for axes that PrusaSlicer does not recognize, for example see GH issue #3510,
            // where G92 A0 B0 is called although the extruder axis is till E.
            self.m_axis_origin_known = self.m_axis_position_known;
            self.m_origin = self.m_end_position;
        }
    }

    /// GCodeProcessor.cpp:6739-6745
    fn process_m104(&mut self, line: &GCodeLine) {
        if let Some(new_temp) = line.has_value(b'S') {
            let filament_id = self.filament_id();
            self.m_extruder_temps[filament_id] = new_temp;
        }
    }

    /// GCodeProcessor.cpp:6752-6764
    fn process_m106(&mut self, line: &GCodeLine) {
        // BBS: for Bambu machine ,we both use M106 P1 and M106 to indicate the part cooling fan
        // So we must not ignore M106 P1
        if !line.has_char(b'P') || line.p() == 1.0 {
            // The absence of P means the print cooling fan, so ignore anything else.
            self.m_fan_speed = line.has_value(b'S').map_or(100.0, |new_fan_speed| (100.0 / 255.0) * new_fan_speed);
        }
    }

    /// GCodeProcessor.cpp:6793-6804
    fn process_save_gcode_state(&mut self, line: &GCodeLine) {
        let name = klipper_param(line.raw(), "NAME").unwrap_or("default").to_string();
        let state = KlipperGCodeState {
            origin: self.m_origin,
            axis_origin_known: self.m_axis_origin_known,
            position: self.m_end_position,
            axis_position_known: self.m_axis_position_known,
            global_positioning_type: self.m_global_positioning_type,
            e_local_positioning_type: self.m_e_local_positioning_type,
            feedrate: self.m_feedrate,
        };
        self.m_klipper_gcode_states.insert(name, state);
    }

    /// GCodeProcessor.cpp:6806-6845
    fn process_restore_gcode_state(&mut self, line: &GCodeLine) {
        // Klipper reports an error for an unknown name and changes nothing.
        let name = klipper_param(line.raw(), "NAME").unwrap_or("default");
        let Some(state) = self.m_klipper_gcode_states.get(name).copied() else { return };

        // Klipper restores the G92 offsets, so later moves use the coordinates in force at save time.
        self.m_origin[..E].copy_from_slice(&state.origin[..E]);
        self.m_axis_origin_known = state.axis_origin_known;

        // MOVE=1 travels back to the saved position, at MOVE_SPEED (mm/s) or the restored speed.
        if klipper_param(line.raw(), "MOVE").unwrap_or("0") != "0" {
            let move_speed = klipper_param(line.raw(), "MOVE_SPEED").map_or(0.0, |value| string_to_double_decimal_point(value).0 as f32);
            let speed = if move_speed.is_finite() && move_speed > 0.0 { move_speed } else { state.feedrate };

            self.m_global_positioning_type = EPositioningType::Absolute;
            let target = |a: usize| Some(state.position[a] - self.m_origin[a]);
            let axes = [target(X), target(Y), target(Z), None];
            self.process_g1_axes(axes, Some(speed as f64 / MMMIN_TO_MMSEC as f64), G1DiscretizationOrigin::G1, None);
            self.m_axis_position_known = state.axis_position_known;
        }

        self.m_global_positioning_type = state.global_positioning_type;
        self.m_e_local_positioning_type = state.e_local_positioning_type;
        self.m_feedrate = state.feedrate;
        // Klipper keeps the extruder where it is and shifts the E offset, so the G-code E value
        // reads as it did at save time.
        self.m_origin[E] = state.origin[E];
        self.m_end_position[E] = state.position[E];
    }

    /// `process_M108` and `process_M135` (GCodeProcessor.cpp:6852-6864, 6905-6917): these M-codes are used by Sailfish and by
    /// MakerWare to change active tool. They have to be processed otherwise toolchanges will be unrecognised
    fn process_tool_change_line(&mut self, line: &GCodeLine, flavor: GCodeFlavor) {
        if self.m_flavor != flavor {
            return;
        }
        if let Some(pos) = line.raw().find('T') {
            self.process_t(&line.raw()[pos..], None);
        }
    }

    /// GCodeProcessor.cpp:6866-6885
    fn process_m109(&mut self, line: &GCodeLine) {
        self.synchronize_klipper();
        let filament_id = self.filament_id();
        if let Some(new_temp) = line.has_value(b'R') {
            let eid = line.has_value(b'T').map_or(filament_id, |val| val as usize);
            if let Some(temp) = self.m_extruder_temps.get_mut(eid) {
                *temp = new_temp;
            }
        } else if let Some(new_temp) = line.has_value(b'S') {
            self.m_extruder_temps[filament_id] = new_temp;
        }
    }

    /// Klipper waits for the moves before a command that waits for a temperature.
    fn synchronize_klipper(&mut self) {
        if self.m_flavor == GCodeFlavor::GcfKlipper {
            self.simulate_st_synchronize(0.0, EMoveType::Noop);
        }
    }

    /// GCodeProcessor.cpp:6892-6903. This command is used by Makerbot to load the current home position from EEPROM
    /// see: https://github.com/makerbot/s3g/blob/master/doc/GCodeProtocol.md
    fn process_m132(&mut self, line: &GCodeLine) {
        for (a, axis) in b"XYZE".iter().enumerate() {
            if line.has_char(*axis) {
                self.m_origin[a] = 0.0;
            }
        }
    }

    /// GCodeProcessor.cpp:6919-6924
    fn process_m140(&mut self, line: &GCodeLine) {
        if let Some(new_temp) = line.has_value(b'S') {
            self.m_highest_bed_temp = self.m_highest_bed_temp.max(new_temp as i32);
        }
    }

    /// GCodeProcessor.cpp:6926-6934
    fn process_m190(&mut self, line: &GCodeLine) {
        self.synchronize_klipper();
        self.process_m140(line);
    }

    /// GCodeProcessor.cpp:6936-6943. BBS: when chamber_temp>40,caculate time required for heating
    fn process_m191(&mut self, line: &GCodeLine) {
        if line.has_value(b'S').is_some_and(|chamber_temp| chamber_temp > 40.0) {
            self.simulate_st_synchronize(720.0, EMoveType::Noop);
        }
    }

    /// Runs `set` for the time modes the machine limits of the G-code count for: the first one, and the others from the
    /// first move on.
    fn for_each_envelope(&mut self, mut set: impl FnMut(&mut TimeProcessor, usize)) {
        let enabled = self.m_time_processor.machine_envelope_processing_enabled;
        for i in 0..ETimeMode::COUNT {
            if i == NORMAL || enabled {
                set(&mut self.m_time_processor, i);
            }
        }
    }

    /// GCodeProcessor.cpp:6945-6967
    fn process_m201(&mut self, line: &GCodeLine) {
        // see http://reprap.org/wiki/G-code#M201:_Set_max_printing_acceleration
        let inches =
            !matches!(self.m_flavor, GCodeFlavor::GcfRepRapSprinter | GCodeFlavor::GcfRepRapFirmware) && self.m_units == EUnits::Inches;
        let factor = if inches { INCHES_TO_MM } else { 1.0 };
        self.for_each_envelope(|time_processor, i| {
            let l = &mut time_processor.machine_limits;
            let options = [
                &mut l.machine_max_acceleration_x,
                &mut l.machine_max_acceleration_y,
                &mut l.machine_max_acceleration_z,
                &mut l.machine_max_acceleration_e,
            ];
            for (axis, option) in AXES.into_iter().zip(options).filter(|(axis, _)| line.has(*axis)) {
                set_all_slots(option, i, line.value(axis) * factor);
            }
        });
    }

    /// GCodeProcessor.cpp:6969-7001
    fn process_m203(&mut self, line: &GCodeLine) {
        // see http://reprap.org/wiki/G-code#M203:_Set_maximum_feedrate
        if self.m_flavor == GCodeFlavor::GcfRepetier {
            return;
        }

        // see http://reprap.org/wiki/G-code#M203:_Set_maximum_feedrate
        // http://smoothieware.org/supported-g-codes
        use GCodeFlavor::{GcfKlipper, GcfMarlinFirmware, GcfMarlinLegacy, GcfSmoothie};
        let factor =
            if matches!(self.m_flavor, GcfMarlinLegacy | GcfMarlinFirmware | GcfSmoothie | GcfKlipper) { 1.0 } else { MMMIN_TO_MMSEC };
        self.for_each_envelope(|time_processor, i| {
            let l = &mut time_processor.machine_limits;
            let options = [&mut l.machine_max_speed_x, &mut l.machine_max_speed_y, &mut l.machine_max_speed_z, &mut l.machine_max_speed_e];
            for (axis, option) in AXES.into_iter().zip(options).filter(|(axis, _)| line.has(*axis)) {
                set_all_slots(option, i, line.value(axis) * factor);
            }
        });
    }

    /// GCodeProcessor.cpp:7003-7049
    fn process_m204(&mut self, line: &GCodeLine) {
        if self.m_flavor == GCodeFlavor::GcfKlipper {
            let value = line.has_value(b'S').or_else(|| Some(line.has_value(b'P')?.min(line.has_value(b'T')?)));
            // Klipper replaces its single live max_accel for print and travel; the profile-clamping
            // setters would diverge from the firmware when custom G-code raises the limit.
            if let Some(value) = value.filter(|value| *value > 0.0) {
                for machine in &mut self.m_time_processor.machines {
                    machine.acceleration = value;
                    machine.travel_acceleration = value;
                }
            }
            return;
        }

        self.for_each_envelope(|time_processor, i| {
            let machine = &mut time_processor.machines[i];
            if let Some(value) = line.has_value(b'S') {
                // Legacy acceleration format. This format is used by the legacy Marlin, MK2 or MK3 firmware
                // It is also generated by PrusaSlicer to control acceleration per extrusion type
                // (perimeters, first layer etc) when 'Marlin (legacy)' flavor is used.
                machine.set_acceleration(value);
                machine.set_travel_acceleration(value);
                if let Some(value) = line.has_value(b'T') {
                    machine.set_retract_acceleration(value);
                }
            } else {
                // New acceleration format, compatible with the upstream Marlin.
                if let Some(value) = line.has_value(b'P') {
                    machine.set_acceleration(value);
                }
                if let Some(value) = line.has_value(b'R') {
                    machine.set_retract_acceleration(value);
                }
                if let Some(value) = line.has_value(b'T') {
                    // Interpret the T value as the travel acceleration in the new Marlin format.
                    machine.set_travel_acceleration(value);
                }
            }
        });
    }

    /// GCodeProcessor.cpp:7051-7077
    fn process_m205(&mut self, line: &GCodeLine) {
        self.for_each_envelope(|time_processor, i| {
            let limits = &mut time_processor.machine_limits;
            if line.has_x() {
                set_option_value(&mut limits.machine_max_jerk_y, i, line.x());
            }
            set_jerk_values(line, 1.0, i, limits);
            if let Some(value) = line.has_value(b'S') {
                set_option_value(&mut limits.machine_min_extruding_rate, i, value);
            }
            if let Some(value) = line.has_value(b'T') {
                set_option_value(&mut limits.machine_min_travel_rate, i, value);
            }
            if let Some(value) = line.has_value(b'J') {
                set_option_value(&mut time_processor.machine_max_junction_deviation, i, value);
            }
        });
    }

    /// GCodeProcessor.cpp:7079-7132
    fn process_set_velocity_limit(&mut self, line: &GCodeLine) {
        const NAMES: [&str; 5] = ["VELOCITY", "ACCEL", "ACCEL_TO_DECEL", "SQUARE_CORNER_VELOCITY", "MINIMUM_CRUISE_RATIO"];
        let parameters: Vec<(&str, f32)> = klipper_params(klipper_command(line.raw()), false)
            .filter_map(|(name, value)| Some((*NAMES.iter().find(|n| n.eq_ignore_ascii_case(name))?, velocity_limit_value(value)?)))
            .collect();

        // Klipper 0.13 converts ACCEL_TO_DECEL only when the line has no MINIMUM_CRUISE_RATIO, and later
        // releases ignore it, so a line carrying both (as Orca writes) is planned with the cruise ratio.
        let has_cruise_ratio = parameters.iter().any(|(name, value)| *name == "MINIMUM_CRUISE_RATIO" && (0.0..1.0).contains(value));
        let TimeProcessor { machine_limits: limits, machines, .. } = &mut self.m_time_processor;
        for (name, value) in parameters {
            for (i, machine) in machines.iter_mut().enumerate() {
                match name {
                    // Klipper replaces its single live max_accel for print and travel; the profile-clamping
                    // setters would diverge from the firmware when custom G-code raises the limit.
                    "ACCEL" if value > 0.0 => {
                        machine.acceleration = value;
                        machine.travel_acceleration = value;
                    }
                    "MINIMUM_CRUISE_RATIO" if (0.0..1.0).contains(&value) => {
                        if machine.klipper_queue_priming && machine.requested_accel_to_decel >= 0.0 {
                            machine.klipper_junction_flush -= 1.0;
                        }
                        machine.minimum_cruise_ratio = value;
                        machine.requested_accel_to_decel = -1.0;
                    }
                    "ACCEL_TO_DECEL" if value > 0.0 && !has_cruise_ratio => {
                        if machine.klipper_queue_priming && machine.requested_accel_to_decel < 0.0 {
                            machine.klipper_junction_flush += 1.0;
                        }
                        machine.requested_accel_to_decel = value;
                    }
                    "SQUARE_CORNER_VELOCITY" if value >= 0.0 => {
                        set_option_value(&mut limits.machine_max_jerk_x, i, value);
                        set_option_value(&mut limits.machine_max_jerk_y, i, value);
                    }
                    "VELOCITY" if value > 0.0 => {
                        set_option_value(&mut limits.machine_max_speed_x, i, value);
                        set_option_value(&mut limits.machine_max_speed_y, i, value);
                    }
                    _ => {}
                }
            }
        }
    }

    /// GCodeProcessor.cpp:7134-7144
    fn process_m221(&mut self, line: &GCodeLine) {
        if let (Some(value_s), None) = (line.has_value(b'S'), line.has_value(b'T')) {
            for machine in &mut self.m_time_processor.machines {
                machine.extrude_factor_override_percentage = value_s * 0.01;
            }
        }
    }

    /// GCodeProcessor.cpp:7146-7154
    fn process_m622(&mut self, line: &GCodeLine) {
        if line.has_value(b'J').is_some_and(|value_j| value_j.round() as i32 == 1) {
            self.m_measure_g29_time = true;
        }
    }

    /// GCodeProcessor.cpp:7162-7176
    fn process_m400(&mut self, line: &GCodeLine) {
        let delay = delay(line);
        if self.m_flavor != GCodeFlavor::GcfKlipper && delay.is_none() {
            return;
        }
        // Skip post-print end-gcode dwells so they don't inflate the M73 estimate (see
        // m_skip_end_gcode_delays). Only omits dwell time — no state is updated here.
        if self.m_skip_end_gcode_delays && delay.is_some() {
            return;
        }
        self.simulate_st_synchronize(delay.unwrap_or(0.0), EMoveType::Noop);
    }

    /// GCodeProcessor.cpp:7178-7187
    fn process_m401(&mut self) {
        if self.m_flavor != GCodeFlavor::GcfRepetier {
            return;
        }
        self.m_cached_position.position = self.m_start_position;
        self.m_cached_position.feedrate = self.m_feedrate;
    }

    /// GCodeProcessor.cpp:7189-7221
    fn process_m402(&mut self, line: &GCodeLine) {
        if self.m_flavor != GCodeFlavor::GcfRepetier {
            return;
        }

        // see for reference:
        // https://github.com/repetier/Repetier-Firmware/blob/master/src/ArduinoAVR/Repetier/Printer.cpp
        // void Printer::GoToMemoryPosition(bool x, bool y, bool z, bool e, float feed)

        let has_xyz = !(line.has_char(b'X') || line.has_char(b'Y') || line.has_char(b'Z'));

        for a in X..=E {
            let p = self.m_cached_position.position[a] as f32;
            // The C++ looks for an axis named by the byte 0, 1 or 2 in the line.
            if (a == E || has_xyz || line.has_char(a as u8)) && p != f32::MAX {
                self.m_start_position[a] = p as f64;
            }
        }

        // As above, a value after the byte 4.
        let p = line.has_value(4).unwrap_or(self.m_cached_position.feedrate);
        if p != f32::MAX {
            self.m_feedrate = p;
        }
    }

    /// GCodeProcessor.cpp:7223-7238
    fn process_m566(&mut self, line: &GCodeLine) {
        for i in 0..ETimeMode::COUNT {
            set_jerk_values(line, MMMIN_TO_MMSEC, i, &mut self.m_time_processor.machine_limits);
        }
    }

    /// GCodeProcessor.cpp:7240-7250
    fn process_m702(&mut self, line: &GCodeLine) {
        if line.has_char(b'C') {
            // MK3 MMU2 specific M code:
            // M702 C is expected to be sent by the custom end G-code when finalizing a print.
            // The MK3 unit shall unload and park the active filament into the MMU2 unit.
            self.m_time_processor.extruder_unloaded = true;
            self.simulate_st_synchronize(self.get_filament_unload_time(), EMoveType::Noop);
        }
    }

    /// GCodeProcessor.cpp:7252-7258
    fn process_sync(&mut self, line: &GCodeLine) {
        if let Some(time) = line.has_value(b'T') {
            self.simulate_st_synchronize(time, EMoveType::Noop);
        }
    }

    /// GCodeProcessor.cpp:7265-7298. Where the C++ ends the slice with an exception, because no number follows the letter
    /// after the command, the command is ignored.
    fn process_m1020(&mut self, line: &GCodeLine) {
        let raw = line.raw();
        let Some(filament_id) = raw.get(7..).map(str::trim_start).filter(|text| !text.is_empty()) else { return };
        let digits = filament_id.strip_prefix(['+', '-']).unwrap_or(filament_id).bytes().take_while(u8::is_ascii_digit).count();
        let sign = usize::from(filament_id.starts_with(['+', '-']));
        let Ok(eid) = filament_id[..sign + digits].parse::<i32>() else {
            log::error!("Invalid M1020 command ({raw}).");
            return;
        };
        if !(0..=254).contains(&eid) {
            // M1020-1 is a valid gcode line for RepRap Firmwares (used to deselects all tools)
            if !matches!(self.m_flavor, GCodeFlavor::GcfRepRapFirmware | GCodeFlavor::GcfRepRapSprinter) || eid != -1 {
                log::error!("Invalid M1020 command ({raw}).");
            }
        } else if eid as usize >= self.m_result.filaments_count {
            log::error!("Invalid M1020 command ({raw}).");
        } else {
            self.process_filament_change_to_nozzle(eid as usize, nozzle_of(line));
        }
    }
}

/// The wait of a `G4` or `M400`: `S` seconds, or `P` milliseconds, which are only read without an `S`.
fn delay(line: &GCodeLine) -> Option<f32> {
    line.has_value(b'S').or_else(|| line.has_value(b'P').map(|value_p| (value_p as f64 * 0.001) as f32))
}

fn set_jerk_values(line: &GCodeLine, factor: f32, i: usize, limits: &mut MachineLimits) {
    let MachineLimits { machine_max_jerk_x, machine_max_jerk_y, machine_max_jerk_z, machine_max_jerk_e, .. } = limits;
    let options = [machine_max_jerk_x, machine_max_jerk_y, machine_max_jerk_z, machine_max_jerk_e];
    for (axis, option) in AXES.into_iter().zip(options).filter(|(axis, _)| line.has(*axis)) {
        set_option_value(option, i, line.value(axis) * factor);
    }
}
