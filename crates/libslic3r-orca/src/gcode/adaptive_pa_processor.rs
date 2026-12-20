//! OrcaSlicer's `GCode/AdaptivePAProcessor.cpp`: processing G-code layers with adaptive pressure advance.

use libslic3r_snapmaker::gcode::adaptive_pa_interpolator::AdaptivePAInterpolator;
use libslic3r_snapmaker::c_str::{atof, atoi};
use libslic3r_snapmaker::config_access::ConfigAccess;
use crate::g_code_writer::GCodeWriter;
use libslic3r_snapmaker::print_config::flow_variant::{ConfigFlowDomain, FlowValue};
use libslic3r::libslic3r::EPSILON;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use std::collections::HashMap;
use std::fmt::Write;

/// AdaptivePAProcessor.hpp `class AdaptivePAProcessor`
pub struct AdaptivePAProcessor {
    m_adaptive_pa_interpolators: HashMap<u32, AdaptivePAInterpolator>,
    m_last_predicted_pa: f64,
    m_max_next_feedrate: f64,
    m_next_feedrate: f64,
    m_current_feedrate: f64,
    m_last_extruder_id: i32,
}

/// A match of the pattern
/// `; PA_CHANGE:T(\d+) MM3MM:([0-9]*\.[0-9]+) ACCEL:(\d+) BR:(\d+) RC:(\d+) OV:(\d+)`.
struct PaChange {
    extruder_id: i32,
    mm3mm: f64,
    accel: f64,
    is_bridge: bool,
    is_overhang: bool,
}

impl PaChange {
    fn search(line: &str) -> Option<Self> {
        let mut rest = &line[line.find("; PA_CHANGE:T")? + "; PA_CHANGE:T".len()..];
        let mut number = |separator: &str, fraction: bool| -> Option<&str> {
            rest = rest.strip_prefix(separator)?;
            let digits = |text: &str| text.bytes().take_while(u8::is_ascii_digit).count();
            let mut len = digits(rest);
            if fraction {
                let decimals = digits(rest[len..].strip_prefix('.')?);
                if decimals == 0 {
                    return None;
                }
                len += 1 + decimals;
            }
            let (value, tail) = rest.split_at(len);
            rest = tail;
            (!value.is_empty()).then_some(value)
        };
        let extruder_id = atoi(number("", false)?);
        let mm3mm = atof(number(" MM3MM:", true)?);
        let accel = atof(number(" ACCEL:", false)?).trunc();
        let is_bridge = atoi(number(" BR:", false)?) != 0;
        number(" RC:", false)?;
        let is_overhang = atoi(number(" OV:", false)?) > 0;
        Some(PaChange { extruder_id, mm3mm, accel, is_bridge, is_overhang })
    }
}

impl AdaptivePAProcessor {
    /// AdaptivePAProcessor.cpp:29-55
    pub fn new(config: &DynamicPrintConfig, tools_used: &[u32]) -> Self {
        let mut interpolators = HashMap::new();
        for &tool in tools_used {
            // Only enable model for the tool if both PA and adaptive PA options are enabled
            if config.bool_at("adaptive_pressure_advance", tool as usize) && config.flow_bool("enable_pressure_advance", ConfigFlowDomain::Filament, tool) {
                let mut interpolator = AdaptivePAInterpolator::default();
                // Setup the model and store it in the tool-interpolation model map
                interpolator.parse_and_set_data(config.string_at("adaptive_pressure_advance_model", tool as usize));
                interpolators.insert(tool, interpolator);
            }
        }
        AdaptivePAProcessor {
            m_adaptive_pa_interpolators: interpolators,
            m_last_predicted_pa: 0.0,
            m_max_next_feedrate: 0.0,
            m_next_feedrate: 0.0,
            m_current_feedrate: 0.0,
            m_last_extruder_id: -1,
        }
    }

    /// AdaptivePAProcessor.hpp:55
    pub fn reset_previous_pa(&mut self, pa: f64) {
        self.m_last_predicted_pa = pa;
    }

    /// AdaptivePAProcessor.cpp:76-297: the G-code of a layer with the pressure advance of its tags set.
    pub fn process_layer(&mut self, gcode: &str, writer: &GCodeWriter, config: &DynamicPrintConfig) -> String {
        let gcode_comments = config.boolean("gcode_comments");
        let lines: Vec<&str> = gcode.strip_suffix('\n').unwrap_or(gcode).split('\n').collect();
        let lines = if gcode.is_empty() { &[][..] } else { &lines[..] };
        let mut output = String::with_capacity(gcode.len());
        let mut wipe_command = false;

        // Iterate through each line of the layer G-code
        for (i, &line) in lines.iter().enumerate() {
            // If a wipe start command is found, ignore all speed changes till the wipe end part is found
            if line.contains("WIPE_START") {
                wipe_command = true;
            }

            // Update current feed rate (this is preceding an extrude or wipe command only). Ignore any speed changes that
            // are emitted during a wipe move. Travel feedrate is output as part of a G1 X Y (Z) F command
            if !wipe_command {
                if let Some(feedrate) = line.strip_prefix("G1 F") {
                    self.m_current_feedrate = atof(feedrate) / 60.0; // Convert from mm/min to mm/s
                }
            }

            // Wipe end found, continue searching for current feed rate.
            if line.contains("WIPE_END") {
                wipe_command = false;
            }

            // Reset next feedrate to zero enable searching for the first encountered
            // feedrate change command after the PA change tag.
            self.m_next_feedrate = 0.0;

            // Check for PA_CHANGE pattern in the line
            // We will only find this pattern for extruders where adaptive PA is enabled.
            if !line.starts_with("; PA_CHANGE") {
                // Output the current line as this isn't a PA change tag
                output += line;
                output.push('\n');
                continue;
            }
            let Some(change) = PaChange::search(line) else { continue };

            // Check if the extruder ID has changed
            let extruder_changed = change.extruder_id != self.m_last_extruder_id;
            self.m_last_extruder_id = change.extruder_id;

            let temp_feed_rate = self.look_ahead(&lines[i + 1..]);
            // If we found a new maximum feedrate after the PA change command, use it.
            // If we didnt find a new feedrate at all after the PA change command, use the current feedrate.
            self.m_max_next_feedrate = if temp_feed_rate > 0.0 { temp_feed_rate } else { self.m_current_feedrate };

            // Calculate the predicted PA using the upcomming feature maximum feedrate
            let tool = change.extruder_id as u32;
            let default_pa = || {
                if config.flow_bool("enable_pressure_advance", ConfigFlowDomain::Filament, tool) {
                    config.flow_float("pressure_advance", ConfigFlowDomain::Filament, tool)
                } else {
                    0.0
                }
            };
            let bridge_pa = config.float_at("adaptive_pressure_advance_bridges", tool as usize);
            let mut predicted_pa;
            let mut adaptive_pa_speed = 0.0_f64;
            match self.m_adaptive_pa_interpolators.get(&tool) {
                None => {
                    // Tool not found in the PA interpolator to tool map
                    predicted_pa = default_pa();
                    if gcode_comments {
                        output += "; APA: Tool doesnt have APA enabled\n";
                    }
                }
                Some(interpolator) if !interpolator.is_initialised() || !config.bool_at("adaptive_pressure_advance", tool as usize) => {
                    // Model failed or adaptive pressure advance not enabled - use default value from m_config
                    predicted_pa = default_pa();
                    if gcode_comments {
                        output += "; APA: Interpolator setup failed, using default pressure advance\n";
                    }
                }
                Some(interpolator) => {
                    // Proceed to identify the print speed to use to calculate the adaptive PA value
                    adaptive_pa_speed = if change.is_overhang {
                        // If we are in an overhang area, use the minimum between current print speed
                        // and any speed immediately after
                        // In most cases the current speed is the minimum one;
                        // however if slowdown for layer cooling is enabled, the overhang
                        // may be slowed down more than the current speed.
                        if self.m_current_feedrate == 0.0 || self.m_next_feedrate == 0.0 {
                            self.m_current_feedrate.max(self.m_next_feedrate)
                        } else {
                            self.m_current_feedrate.min(self.m_next_feedrate)
                        }
                    } else {
                        // If this is not an overhang area, use the maximum speed from the current and
                        // upcomming speeds for the island.
                        self.m_max_next_feedrate.max(self.m_current_feedrate)
                    };

                    // Calculate the adaptive PA value
                    predicted_pa = interpolator.interpolate(change.mm3mm * adaptive_pa_speed, change.accel);

                    // This is a bridge, use the dedicated PA setting.
                    if change.is_bridge && bridge_pa > EPSILON {
                        predicted_pa = bridge_pa;
                    }

                    if predicted_pa < 0.0 {
                        // If extrapolation fails, fall back to the default PA for the extruder.
                        predicted_pa = default_pa();
                        if gcode_comments {
                            output += "; APA: Interpolation failed, using fallback pressure advance value\n";
                        }
                    }
                }
            }
            if gcode_comments {
                // Output debug GCode comments
                let _ = writeln!(output, "{line}"); // Output PA change command tag
                if change.is_bridge && bridge_pa > EPSILON {
                    output += "; APA Model Override (bridge)\n";
                }
                let _ = writeln!(output, "; APA Current Speed: {:.6}", self.m_current_feedrate);
                let _ = writeln!(output, "; APA Next Speed: {:.6}", self.m_next_feedrate);
                let _ = writeln!(output, "; APA Max Next Speed: {:.6}", self.m_max_next_feedrate);
                let _ = writeln!(output, "; APA Speed Used: {adaptive_pa_speed:.6}");
                let _ = writeln!(output, "; APA Flow rate: {:.6}", change.mm3mm * self.m_max_next_feedrate);
                let _ = writeln!(output, "; APA Prev PA: {:.6} New PA: {predicted_pa:.6}", self.m_last_predicted_pa);
            }
            if extruder_changed || (predicted_pa - self.m_last_predicted_pa).abs() > EPSILON {
                output += &writer.set_pressure_advance(predicted_pa);
                self.m_last_predicted_pa = predicted_pa; // Update the last predicted PA value
            }
        }

        output
    }

    /// AdaptivePAProcessor.cpp:142-216: the highest speed from a PA change to the end of its feature, 0 without any.
    fn look_ahead(&mut self, lines: &[&str]) -> f64 {
        let mut temp_feed_rate = 0.0_f64;
        let mut extrude_move_found = false;

        // Carry on searching on the layer gcode lines to find the print speed
        // If a G1 Fxxxx pattern is found, the new speed is identified
        // Carry on searching for feedrates to find the maximum print speed
        // until a feature change pattern or a wipe command is detected
        for (i, next_line) in lines.iter().enumerate() {
            let moves_xy = next_line.starts_with("G1 ") && next_line.contains('X') && next_line.contains('Y');
            // Found an extrude move, set extrude move found flag and move to the next line
            if !extrude_move_found && moves_xy && next_line.contains('E') {
                extrude_move_found = true;
                continue;
            }

            // Found a travel move after we've found at least one extrude move
            // We now need to stop searching for speeds as we're done printing this island
            if moves_xy && !next_line.contains('E') && extrude_move_found {
                break;
            }

            // Found a WIPE command
            // If we have a wipe command, usually the wipe speed is different (larger) than the max print speed
            // for that feature. So stop searching if a wipe command is found because we do not want to overwrite the
            // speed used for PA calculation by the Wipe speed.
            if next_line.contains("WIPE") {
                break;
            }

            // Found another PA_CHANGE pattern
            // If RC = 1, it means we have a role change, so stop trying to find the max speed for the feature.
            if next_line.starts_with("; PA_CHANGE") {
                if let Some(rc_pos) = next_line.rfind("RC:") {
                    if atoi(&next_line[rc_pos + 3..]) == 1 {
                        break;
                    }
                }
            }

            // Found a Feedrate change command
            // If the new feedrate is greater than any feedrate encountered so far after the PA change command, use that to calculate the PA value
            // Also if this is the first feedrate we encounter, store it as the next feedrate.
            if let Some(feedrate) = next_line.strip_prefix("G1 F") {
                let feedrate = atof(feedrate) / 60.0; // Convert from mm/min to mm/s
                if i == 0 {
                    // this is the first command after the PA change pattern, and hence before any extrusion has happened.
                    // Reset the current speed to this one
                    self.m_current_feedrate = feedrate;
                }
                if temp_feed_rate < feedrate {
                    temp_feed_rate = feedrate;
                }
                if self.m_next_feedrate < EPSILON {
                    // This the first feedrate found after the PA Change command
                    self.m_next_feedrate = feedrate;
                }
            }
        }
        temp_feed_rate
    }
}
