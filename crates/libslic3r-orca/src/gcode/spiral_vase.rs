//! OrcaSlicer's `GCode/SpiralVase.cpp` and `.hpp`.

use crate::g_code_writer::GCodeFormatter;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r::g_code_reader::{Axis, GCodeReader};
use libslic3r::gcode::spiral_vase::spiral_vase_helpers::{add, distance, nearest_point_on_lines, scale};
use libslic3r::gcode::spiral_vase::SpiralPoint;
use libslic3r::libslic3r::EPSILON;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_config::GCodeConfig;

/// The reader's configuration: only `use_relative_e_distances` is read of it.
pub fn reader_config(config: &DynamicPrintConfig) -> GCodeConfig {
    GCodeConfig { use_relative_e_distances: config.boolean("use_relative_e_distances"), ..GCodeConfig::default() }
}

/// SpiralVase.hpp:9-57 `class SpiralVase`
pub struct SpiralVase {
    use_relative_e_distances: bool,
    spiral_starting_flow_ratio: f64,
    spiral_finishing_flow_ratio: f64,
    resolution: f64,
    high_precision_gcode: bool,
    pellet: bool,
    m_reader: GCodeReader,
    m_max_xy_smoothing: f32,
    m_enabled: bool,
    /// First spiral vase layer. Layer height has to be ramped up from zero to the target layer height.
    m_transition_layer: bool,
    /// Whether to interpolate XY coordinates with the previous layer. Results in no seam at layer changes
    m_smooth_spiral: bool,
    m_previous_layer: Option<Vec<SpiralPoint>>,
}

impl SpiralVase {
    pub fn new(config: &DynamicPrintConfig) -> Self {
        let mut reader = GCodeReader::new();
        *reader.z_mut() = config.float("z_offset") as f32;
        reader.apply_config(reader_config(config));
        SpiralVase {
            use_relative_e_distances: config.boolean("use_relative_e_distances"),
            spiral_starting_flow_ratio: config.float("spiral_starting_flow_ratio"),
            spiral_finishing_flow_ratio: config.float("spiral_finishing_flow_ratio"),
            resolution: config.float("resolution"),
            high_precision_gcode: config.boolean("high_precision_gcode"),
            pellet: super::pellet_g_code::is_pellet_printer(config),
            m_reader: reader,
            m_max_xy_smoothing: 0.0,
            m_enabled: false,
            m_transition_layer: false,
            m_smooth_spiral: config.boolean("spiral_mode_smooth"),
            m_previous_layer: None,
        }
    }

    pub fn enable(&mut self, en: bool) {
        self.m_transition_layer = en && !self.m_enabled;
        self.m_enabled = en;
    }

    pub fn set_max_xy_smoothing(&mut self, max: f32) {
        self.m_max_xy_smoothing = max;
    }

    /// SpiralVase.cpp:66-215
    ///
    /// This post-processor relies on several assumptions:
    /// - all layers are processed through it, including those that are not supposed to be transformed, in order to
    ///   update the reader with the XY positions
    /// - each call to this method includes a full layer, with a single Z move at the beginning
    /// - each layer is composed by suitable geometry (i.e. a single complete loop)
    /// - loops were not clipped before calling this method
    pub fn process_layer(&mut self, gcode: &str, last_layer: bool) -> String {
        // If we're not going to modify G-code, just feed it to the reader
        // in order to update positions.
        if !self.m_enabled {
            self.m_reader.parse_buffer_noop(gcode);
            return gcode.to_string();
        }

        // Get total XY length for this layer by summing all extrusion moves.
        let mut total_layer_length = 0.0_f32;
        let mut layer_height = 0.0_f32;
        let mut z = 0.0_f32;
        {
            let mut r = self.m_reader.clone();
            let mut set_z = false;
            r.parse_buffer(gcode, |reader, line| {
                if line.cmd_is("G1") {
                    if line.extruding(reader) {
                        total_layer_length += line.dist_xy(reader);
                    } else if line.has(Axis::Z) {
                        layer_height += line.dist_z(reader);
                        if !set_z {
                            z = line.new_z(reader);
                            set_z = true;
                        }
                    }
                }
            });
        }

        // Remove layer height from initial Z.
        z -= layer_height;

        let mut current_layer: Vec<SpiralPoint> = Vec::new();
        let previous_layer = self.m_previous_layer.take();

        let smooth_spiral = self.m_smooth_spiral;
        let pellet = self.pellet;
        let mut new_gcode = String::new();
        let mut transition_gcode = String::new();
        let max_xy_dist_for_smoothing = self.m_max_xy_smoothing;
        // Tapering the absolute extruder distances requires to process every extrusion value after the first transition
        // layer, so it is switched off for them.
        let transition_in = self.m_transition_layer && self.use_relative_e_distances;
        let transition_out = last_layer && self.use_relative_e_distances;

        let starting_flowrate = self.spiral_starting_flow_ratio as f32;
        let finishing_flowrate = self.spiral_finishing_flow_ratio as f32;
        let min_segment_length = (EPSILON as f32).max(2.0 * self.resolution as f32);

        let xyz_digits = GCodeFormatter::xyz_digits(self.high_precision_gcode);
        let e_digits = GCodeFormatter::e_digits(self.high_precision_gcode);

        let mut len = 0.0_f32;
        let mut last_point = previous_layer.as_ref().and_then(|layer| layer.last().copied()).unwrap_or(SpiralPoint::new(0.0, 0.0));
        self.m_reader.parse_buffer(gcode, |reader, line| {
            let mut line = line.clone();
            if line.cmd_is("G1") {
                // Orca: Filter out retractions at layer change
                if line.retracting(reader) || (line.extruding(reader) && line.dist_xy(reader) < min_segment_length) {
                    return;
                }
                if line.has_z() && !(line.has_x() || line.has_y()) {
                    // If this is the initial Z move of the layer, replace it with a
                    // (redundant) move to the last Z of previous layer.
                    line.set(reader, Axis::Z, z, xyz_digits);
                    new_gcode += line.raw();
                    new_gcode.push('\n');
                    return;
                }
                let dist_xy = line.dist_xy(reader);
                if line.has_x() || line.has_y() {
                    // Sometimes lines have X/Y but the move is to the last position
                    if dist_xy > 0.0 && line.extruding(reader) {
                        // Exclude wipe and retract
                        len += dist_xy;
                        let factor = len / total_layer_length;
                        if transition_in {
                            // Transition layer, interpolate the amount of extrusion starting from spiral_vase_starting_flow_rate to 100%.
                            let starting_e_factor = factor.mul_add(1.0 - starting_flowrate, starting_flowrate);
                            line.set(reader, Axis::E, line.e() * starting_e_factor, e_digits);
                        } else if transition_out {
                            // We want the last layer to ramp down extrusion, but without changing z height!
                            // So clone the line before we mess with its Z and duplicate it into a new layer that ramps down E
                            // We add this new layer at the very end
                            // As with transition_in, the amount is ramped down from 100% to spiral_vase_finishing_flow_rate
                            let mut transition_line = line.clone();
                            let finishing_e_factor = (1.0 - factor).mul_add(1.0 - finishing_flowrate, finishing_flowrate);
                            transition_line.set(reader, Axis::E, line.e() * finishing_e_factor, e_digits);
                            transition_gcode += transition_line.raw();
                            transition_gcode.push('\n');
                        }
                        // This line is the core of Spiral Vase mode, ramp up the Z smoothly
                        line.set(reader, Axis::Z, factor.mul_add(layer_height, z), xyz_digits);
                        if smooth_spiral {
                            // Now we also need to try to interpolate X and Y
                            let p = SpiralPoint::new(line.x(), line.y()); // Get current x/y coordinates
                            current_layer.push(p); // Store that point for later use on the next layer
                            if let Some(previous_layer) = &previous_layer {
                                let mut found = false;
                                let mut dist = 0.0_f32;
                                let nearestp = nearest_point_on_lines(p, previous_layer, &mut found, &mut dist);
                                if found && dist < max_xy_dist_for_smoothing {
                                    // Interpolate between the point on this layer and the point on the previous layer
                                    let target = add(scale(nearestp, 1.0 - factor), scale(p, factor));

                                    // Remove tiny movement
                                    // We need to figure out the distance of this new line!
                                    let modified_dist_xy = distance(last_point, target);
                                    if modified_dist_xy < min_segment_length {
                                        line.clear();
                                    } else {
                                        line.set(reader, Axis::X, target.x, xyz_digits);
                                        line.set(reader, Axis::Y, target.y, xyz_digits);
                                        // Scale the extrusion amount according to change in length
                                        line.set(reader, Axis::E, line.e() * modified_dist_xy / dist_xy, e_digits);
                                        last_point = target;
                                    }
                                } else {
                                    last_point = p;
                                }
                            }
                        }
                        new_gcode += line.raw();
                        new_gcode.push('\n');
                    }
                    // Skip travel moves: the move to first perimeter point will
                    // cause a visible seam when loops are not aligned in XY; by skipping
                    // it we blend the first loop move in the XY plane.
                    return;
                }
            }
            new_gcode += line.raw();
            new_gcode.push('\n');
            // Pellet printers: the transition is the same layer. A second layer tag would halve its time.
            if transition_out && !(pellet && matches!(line.raw(), ";LAYER_CHANGE" | "; CHANGE_LAYER")) {
                transition_gcode += line.raw();
                transition_gcode.push('\n');
            }
        });

        self.m_previous_layer = Some(current_layer);

        new_gcode + &transition_gcode
    }
}
