//! OrcaSlicer's `GCode/AdaptivePAProcessor.cpp`: processing G-code layers with adaptive pressure advance.

use libslic3r_snapmaker::gcode::adaptive_pa_interpolator::AdaptivePAInterpolator;
use libslic3r_snapmaker::c_str::{atof, atoi, stod, strtod};
use libslic3r_snapmaker::config_access::ConfigAccess;
use crate::g_code_writer::GCodeWriter;
use libslic3r::libslic3r::EPSILON;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use std::collections::HashMap;
use std::fmt::Write;

/// AdaptivePAProcessor.hpp `class AdaptivePAProcessor`
pub struct AdaptivePAProcessor {
    /// Whether a filament has both pressure advance and adaptive pressure advance on.
    m_enabled: bool,
    /// The model of each column of the filaments' options, none where it is not enabled.
    m_adaptive_pa_interpolators: HashMap<i32, Option<AdaptivePAInterpolator>>,
    m_last_predicted_pa: f64,
    m_max_next_feedrate: f64,
    m_next_feedrate: f64,
    m_current_feedrate: f64,
    /// The feedrate the firmware runs the next move at, in mm/s.
    m_modal_feedrate: f64,
    m_last_config_index: i32,
}

/// A match of the pattern
/// `; PA_CHANGE:T(\d+) MM3MM:([0-9]*\.[0-9]+) ACCEL:(\d+) BR:(\d+) RC:(\d+) OV:(\d+)`.
struct PaChange {
    /// The column of the filaments' options, which selects the settings of the filament's extruder variant.
    config_index: i32,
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
        let config_index = atoi(number("", false)?);
        let mm3mm = atof(number(" MM3MM:", true)?);
        let accel = atof(number(" ACCEL:", false)?).trunc();
        let is_bridge = atoi(number(" BR:", false)?) != 0;
        number(" RC:", false)?;
        let is_overhang = atoi(number(" OV:", false)?) > 0;
        Some(PaChange { config_index, mm3mm, accel, is_bridge, is_overhang })
    }
}

/// AdaptivePAProcessor.cpp:71-79: the feedrate, in mm/s, a G0/G1/G2/G3 line sets with its F word, or 0 when it has none.
fn feedrate_word(line: &str) -> f64 {
    let bytes = line.as_bytes();
    if bytes.len() < 3 || bytes[0] != b'G' || bytes[2] != b' ' || !matches!(bytes[1], b'0'..=b'3') {
        return 0.0;
    }
    let Some(pos) = line.find(" F") else { return 0.0 };
    if !bytes.get(pos + 2).is_some_and(u8::is_ascii_digit) || line.find(';').is_some_and(|comment| comment < pos) {
        return 0.0;
    }
    atof(&line[pos + 2..]) / 60.0
}

/// AdaptivePAProcessor.cpp:334-350 `static std::string trim_adaptive_pa_model_fields(const std::string& line)`: the fields as
/// `std::getline` gives them, so an empty one at the end is none.
fn trim_adaptive_pa_model_fields(line: &str) -> String {
    fields(line).map(|field| field.trim_matches([' ', '\t', '\r'])).collect::<Vec<_>>().join(",")
}

/// The fields `std::getline(stream, field, ',')` reads: nothing follows a last separator.
fn fields(line: &str) -> impl Iterator<Item = &str> {
    line.strip_suffix(',').or((!line.is_empty()).then_some(line)).into_iter().flat_map(|line| line.split(','))
}

/// AdaptivePAProcessor.cpp:352-422 `static std::string validate_adaptive_pa_model(const std::string& model_str)`: what is wrong
/// with the model, empty when it is valid.
pub fn validate_adaptive_pa_model(model_str: &str) -> String {
    for (line_number, line) in model_str.split('\n').enumerate() {
        let line_number = line_number + 1;
        // Whitespace around each value is ignored, as std::stod ignores it when the model is parsed
        let line = trim_adaptive_pa_model_fields(line);
        if line.is_empty() {
            continue; // Skip empty lines
        }
        // Only numbers, commas and dots are allowed (no letters or other characters)
        if !line.bytes().all(|c| c.is_ascii_digit() || c == b',' || c == b'.') {
            return format!("Line {line_number}: only numbers, commas and dots are allowed");
        }
        // Count commas to validate format (should be exactly 2 for 3 values)
        if line.bytes().filter(|&c| c == b',').count() != 2 {
            return format!("Line {line_number}: must contain exactly 3 comma-separated values (PA, flow, acceleration)");
        }
        // Parse and validate the values
        let mut values = fields(&line);
        let mut parsed = [0.; 3];
        for (value, name) in parsed.iter_mut().zip(["PA", "flow", "acceleration"]) {
            let Some(text) = values.next() else { return format!("Line {line_number}: missing {name} value") };
            let Some(number) = stod(text) else { return format!("Line {line_number}: invalid numeric value") };
            *value = number;
        }
        let [pa, flow, accel] = parsed;
        // Validate constraints
        if pa >= 2. {
            return format!("Line {line_number}: PA value must be less than 2");
        }
        if flow <= pa {
            return format!("Line {line_number}: flow value must be greater than PA value");
        }
        if accel <= flow {
            return format!("Line {line_number}: acceleration value must be greater than flow value");
        }
    }
    String::new() // All validations passed
}

/// AdaptivePAProcessor.cpp:424-440 `static bool adaptive_pa_model_has_measurements(const std::string& model_str)`. A field that
/// is not a number is left to [`validate_adaptive_pa_model`].
pub fn adaptive_pa_model_has_measurements(model_str: &str) -> bool {
    model_str.split('\n').flat_map(fields).any(|value| strtod(value).0 != 0.)
}

impl AdaptivePAProcessor {
    /// AdaptivePAProcessor.cpp:40-55
    pub fn new(config: &DynamicPrintConfig) -> Self {
        let indices = config.booleans("adaptive_pressure_advance").len().max(config.booleans("enable_pressure_advance").len());
        AdaptivePAProcessor {
            m_enabled: (0..indices).any(|i| Self::enabled_at(config, i)),
            m_adaptive_pa_interpolators: HashMap::new(),
            m_last_predicted_pa: 0.0,
            m_max_next_feedrate: 0.0,
            m_next_feedrate: 0.0,
            m_current_feedrate: 0.0,
            m_modal_feedrate: 0.0,
            m_last_config_index: -1,
        }
    }

    fn enabled_at(config: &DynamicPrintConfig, config_index: usize) -> bool {
        config.bool_at("adaptive_pressure_advance", config_index) && config.bool_at("enable_pressure_advance", config_index)
    }

    /// AdaptivePAProcessor.cpp:60-68 `getInterpolator`. The model is built the first time an index is requested, as the
    /// indices in use depend on the extruder variant each filament prints with.
    fn prepare_interpolator(&mut self, config: &DynamicPrintConfig, config_index: i32) {
        self.m_adaptive_pa_interpolators.entry(config_index).or_insert_with(|| {
            // Only enable model for the index if both PA and adaptive PA options are enabled
            Self::enabled_at(config, config_index as usize).then(|| {
                let mut interpolator = AdaptivePAInterpolator::default();
                interpolator.parse_and_set_data(config.string_at("adaptive_pressure_advance_model", config_index as usize));
                interpolator
            })
        });
    }

    /// AdaptivePAProcessor.hpp:55
    pub fn reset_previous_pa(&mut self, pa: f64) {
        self.m_last_predicted_pa = pa;
    }

    /// AdaptivePAProcessor.cpp:90-331: the G-code of a layer with the pressure advance of its tags set.
    pub fn process_layer(&mut self, gcode: &str, writer: &GCodeWriter, config: &DynamicPrintConfig) -> String {
        // Without PA_CHANGE tags the loop below would only terminate the layer's last line.
        if !self.m_enabled && !gcode.contains("; PA_CHANGE") {
            let mut gcode = gcode.to_string();
            if !gcode.is_empty() && !gcode.ends_with('\n') {
                gcode.push('\n');
            }
            return gcode;
        }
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
            // Every move with an F word sets the feedrate the firmware runs the following moves at, including travels and wipes.
            let feedrate = feedrate_word(line);
            if feedrate > 0.0 {
                self.m_modal_feedrate = feedrate;
            }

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
            // Check if the filament config index has changed
            let config_index_changed = change.config_index != self.m_last_config_index;
            self.m_last_config_index = change.config_index;

            let temp_feed_rate = self.look_ahead(&lines[i + 1..]);
            // If we found a new maximum feedrate after the PA change command, use it.
            // If we didnt find a new feedrate at all after the PA change command, use the current feedrate.
            self.m_max_next_feedrate = if temp_feed_rate > 0.0 { temp_feed_rate } else { self.m_current_feedrate };

            // Calculate the predicted PA using the upcomming feature maximum feedrate
            let column = change.config_index as usize;
            self.prepare_interpolator(config, change.config_index);
            let default_pa = || {
                if config.bool_at("enable_pressure_advance", column) {
                    config.float_at("pressure_advance", column)
                } else {
                    0.0
                }
            };
            let bridge_pa = config.float_at("adaptive_pressure_advance_bridges", column);
            let mut predicted_pa;
            let mut adaptive_pa_speed = 0.0_f64;
            match self.m_adaptive_pa_interpolators[&change.config_index].as_ref() {
                None => {
                    // Tool not found in the PA interpolator to tool map
                    predicted_pa = default_pa();
                    if gcode_comments {
                        output += "; APA: Tool doesnt have APA enabled\n";
                    }
                }
                Some(interpolator) if !interpolator.is_initialised() || !config.bool_at("adaptive_pressure_advance", column) => {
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
            if config_index_changed || (predicted_pa - self.m_last_predicted_pa).abs() > EPSILON {
                output += &writer.set_pressure_advance(predicted_pa, -1);
                self.m_last_predicted_pa = predicted_pa; // Update the last predicted PA value
            }
        }

        output
    }

    /// AdaptivePAProcessor.cpp:163-251: the highest speed from a PA change to the end of its feature, 0 without any.
    fn look_ahead(&mut self, lines: &[&str]) -> f64 {
        let mut temp_feed_rate = 0.0_f64;
        let mut modal_feedrate = self.m_modal_feedrate;
        let mut extrude_move_found = false;

        // Carry on searching on the layer gcode lines to find the print speed
        // If a G1 Fxxxx pattern is found, the new speed is identified
        // Carry on searching for feedrates to find the maximum print speed
        // until a feature change pattern or a wipe command is detected
        for (i, next_line) in lines.iter().enumerate() {
            // Up to the first extrusion, every move with an F word (a travel, a lift, the extrusion itself) sets the
            // feedrate the extrusion inherits when no G1 F precedes it
            if !extrude_move_found {
                let feedrate = feedrate_word(next_line);
                if feedrate > 0.0 {
                    modal_feedrate = feedrate;
                }
            }
            let moves_xy = next_line.starts_with("G1 ") && next_line.contains('X') && next_line.contains('Y');
            // Found an extrude move, set extrude move found flag and move to the next line
            if !extrude_move_found && moves_xy && next_line.contains('E') {
                extrude_move_found = true;
                // No G1 F preceded the extrusion: the cooling buffer drops a feedrate the preceding travel or wipe
                // already set, so the extrusion runs at that feedrate rather than at the last G1 F seen.
                if temp_feed_rate == 0.0 && modal_feedrate > 0.0 {
                    temp_feed_rate = modal_feedrate;
                    self.m_next_feedrate = modal_feedrate;
                    self.m_current_feedrate = modal_feedrate;
                }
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
