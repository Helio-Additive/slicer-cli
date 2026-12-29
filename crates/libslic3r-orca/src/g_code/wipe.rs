//! GCode.cpp:481-750: `OozePrevention` and `Wipe`.

use super::{ETags, GCode};
use libslic3r_snapmaker::config_access::ConfigAccess;
use crate::extruder::{cpp_max, cpp_min};
use crate::imex_helpers::imex_physical_heater_for;
use libslic3r::extrusion_entity::ExtrusionPath;
use libslic3r::geometry::Polyline;
use libslic3r::libslic3r::scaling_factor;
use libslic3r::libslic3r::EPSILON;

/// GCode.hpp:42-53
#[derive(Default, Clone)]
pub struct OozePrevention {
    pub enable: bool,
}

/// GCode.hpp:55-71
#[derive(Default, Clone)]
pub struct Wipe {
    pub enable: bool,
    pub path: Polyline,
}

/// GCode.hpp:59-62 `struct RetractionValues`
#[derive(Clone, Copy, Default)]
pub struct RetractionValues {
    pub retract_length_before_wipe: f64,
    pub retract_length_during_wipe: f64,
    /// Orca: not being used explicitly, the retraction that remains after the wipe is of the `GCodeWriter::retract()`
    /// that follows it.
    pub retract_length_after_wipe: f64,
}

impl Wipe {
    pub fn has_path(&self) -> bool {
        !self.path.points.is_empty()
    }

    pub fn reset_path(&mut self) {
        self.path = Polyline::new();
    }

    /// GCode.cpp:662-670. Orca: rebuild the stored wipe path while preserving Polyline's boundary deduplication.
    pub fn update_path<'p>(&mut self, paths: impl IntoIterator<Item = &'p ExtrusionPath>, reverse: bool) {
        self.reset_path();
        for extrusion_path in paths {
            // `Polyline3::to_polyline`: without arcs and heights
            self.path.append(&Polyline::from_points(extrusion_path.polyline.points.clone()));
        }
        if reverse {
            self.path.reverse();
        }
    }
}

impl GCode<'_> {
    /// GCode.cpp:481-514 `OozePrevention::pre_toolchange`
    pub(super) fn ooze_prevention_pre_toolchange(&mut self) -> String {
        let extruder_id = self.filament_id();

        // Check if this tool will ever be used again in this print.
        let mut is_last_use = false;
        let tool_ordering = self.print.tool_ordering();
        if !tool_ordering.empty() {
            let current_z = self.m_layer.map_or(self.m_writer.get_position().z, |layer| layer.print_z);
            let is_imex = self.m_config.boolean("is_imex");
            let physical_extruder_map = self.m_config.ints("physical_extruder_map");
            let heater = imex_physical_heater_for(is_imex, physical_extruder_map, extruder_id as i32);
            is_last_use = tool_ordering.is_last_extrusion_layer(current_z, extruder_id);
            for &f in tool_ordering.all_extruders() {
                if is_last_use && imex_physical_heater_for(is_imex, physical_extruder_map, f as i32) == heater {
                    is_last_use = tool_ordering.is_last_extrusion_layer(current_z, f);
                }
            }
        }

        let mut temp = 0;
        if !is_last_use {
            temp = self.m_config.int_at("idle_temperature", extruder_id as usize);
            if temp == 0 {
                let delta = self.m_config.int("standby_temperature_delta");
                if delta == 0 {
                    return String::new();
                }
                temp = self.ooze_prevention_get_temp() + delta;
            }
        }

        let mut gcode = self.m_writer.set_temperature(temp as u32, false, extruder_id as i32);
        gcode.pop();
        gcode += " ;cooldown\n"; // this is a marker for GCodeProcessor, so it can supress the commands when needed
        gcode
    }

    /// GCode.cpp:516-521 `OozePrevention::post_toolchange`
    pub(super) fn ooze_prevention_post_toolchange(&mut self) -> String {
        if self.m_config.int("standby_temperature_delta") == 0 {
            return String::new();
        }
        self.m_writer.set_temperature(self.ooze_prevention_get_temp() as u32, true, self.filament_id() as i32)
    }

    /// GCode.cpp:523-533 `OozePrevention::_get_temp`
    fn ooze_prevention_get_temp(&self) -> i32 {
        // First layer temperature should be used when on the first layer (obviously) and when
        // "other layers" is set to zero (which means it should not be used).
        let temperature = self.filament_int("nozzle_temperature");
        if self.m_layer.is_none_or(|layer| layer.id() == 0) || temperature == 0 {
            self.filament_int("nozzle_temperature_initial_layer")
        } else {
            temperature
        }
    }

    /// `config.get_abs_value("wipe_speed", config.travel_speed.get_at(get_nozzle_config_index(filament()->id())))`
    fn wipe_speed(&self) -> f64 {
        self.m_config.float_or_percent("wipe_speed").get_abs_value(self.nozzle_float("travel_speed"))
    }

    /// GCode.cpp:538-606 `Wipe::calculateWipeRetractionLengths`. Function to calculate the excess retraction length that
    /// should be retracted either before or after wiping in order for the wipe operation to respect the filament
    /// retraction speed
    pub(super) fn calculate_wipe_retraction_lengths(&self, toolchange: bool) -> RetractionValues {
        let Some(extruder) = self.m_writer.filament() else { return RetractionValues::default() };
        // initialise the remaining retraction amount with the full retraction amount.
        let mut retraction_length_remaining = if toolchange { extruder.retract_length_toolchange() } else { extruder.retraction_length() };

        // nothing to retract - return early
        if retraction_length_remaining <= EPSILON {
            return RetractionValues::default();
        }

        // Calculate retraction before and after wipe distances from the user setting.
        // Keep adding to the for retraction before wipe variable any excess retraction
        // needed to be performed before the wipe.
        let mut retraction_before_wipe = retraction_length_remaining * extruder.retract_before_wipe();
        let retraction_after_wipe = retraction_length_remaining * extruder.retract_after_wipe();
        let values = |before: f64, during: f64| RetractionValues {
            retract_length_before_wipe: before,
            retract_length_during_wipe: during,
            retract_length_after_wipe: retraction_after_wipe,
        };

        // Subtract it from the remaining retraction length
        retraction_length_remaining -= retraction_before_wipe + retraction_after_wipe;

        // All of the retraction is to be done before the wipe
        if retraction_length_remaining <= EPSILON {
            return values(retraction_before_wipe, 0.0);
        }

        // Calculate wipe speed
        let wipe_speed = if self.m_config.boolean("role_based_wipe_speed") { self.m_writer.get_current_speed() / 60.0 } else { self.wipe_speed() };
        let wipe_speed = cpp_max(wipe_speed, 10.0);

        // Process wipe path & calculate wipe path length
        let wipe_dist = self.m_config.float_at("wipe_distance", extruder.config_index() as usize) / scaling_factor();
        let mut wipe_path = Polyline::from_points(vec![self.m_last_pos]);
        wipe_path.append_iter(self.m_wipe.path.points.get(1..).unwrap_or_default());
        let wipe_path_length = cpp_min(wipe_path.length(), wipe_dist);

        // Calculate the maximum retraction amount during wipe
        let retraction_during_wipe =
            self.m_config.float_at("retraction_speed", extruder.config_index() as usize) * (wipe_path_length * scaling_factor()) / wipe_speed;
        // If the maximum retraction amount during wipe is too small, disable wipe-time retraction and leave any remaining
        // retract amount to the subsequent standard retract flow.
        if retraction_during_wipe <= EPSILON {
            return values(retraction_before_wipe, 0.0);
        }

        // If the maximum retraction amount during wipe is greater than any remaining retraction length
        // return the remaining retraction length to be retracted during the wipe
        if retraction_during_wipe - retraction_length_remaining > EPSILON {
            return values(retraction_before_wipe, retraction_length_remaining);
        }

        // We will always proceed with incrementing the retraction amount before wiping with the difference
        // and return the maximum allowed wipe amount to be retracted during the wipe move
        retraction_before_wipe += retraction_length_remaining - retraction_during_wipe;
        values(retraction_before_wipe, retraction_during_wipe)
    }

    /// GCode.cpp:672-750 `Wipe::wipe`
    pub(super) fn wipe(&mut self, length: f64, is_last: bool) -> String {
        let mut gcode = String::new();

        // Reduce feedrate a bit; travel speed is often too high to move on existing material.
        // Too fast = ripping of existing material; too slow = short wipe path, thus more blob.
        let mut wipe_speed = self.wipe_speed();
        if self.m_config.boolean("role_based_wipe_speed") {
            wipe_speed = self.m_writer.get_current_speed() / 60.0;
        }
        if wipe_speed < 10.0 {
            wipe_speed = 10.0;
        }

        // SoftFever: allow 100% retract before wipe
        if length >= 0.0 {
            // Calculate how long we need to travel in order to consume the required
            // amount of retraction. In other words, how far do we move in XY at wipe_speed
            // for the time needed to consume retraction_length at retraction_speed?
            // BBS
            let mut wipe_dist = self.filament_float("wipe_distance") / scaling_factor();

            // Take the stored wipe path and replace first point with the current actual position
            // (they might be different, for example, in case of loop clipping).
            let mut wipe_path = Polyline::new();
            wipe_path.append_point(self.m_last_pos);
            wipe_path.append_iter(self.m_wipe.path.points.get(1..).unwrap_or_default());

            let clip = wipe_path.length() - wipe_dist;
            wipe_path.clip_end(clip);

            // subdivide the retraction in segments
            if !wipe_path.empty() {
                // BBS. Handle short path case.
                if wipe_path.length() < wipe_dist {
                    wipe_dist = wipe_path.length();
                    // BBS: avoid to divide 0
                    wipe_dist = if wipe_dist < EPSILON { EPSILON } else { wipe_dist };
                }

                // add tag for processor
                gcode += &format!(";{}\n", self.tag(ETags::WipeStart));
                // BBS: don't need to enable cooling makers when this is the last wipe. Because no more cooling layer
                // will clean this "_WIPE"
                let cooling_mark = if self.m_enable_cooling_markers && !is_last { ";_WIPE" } else { "" };

                gcode += &self.m_writer.set_speed(wipe_speed * 60.0, "", cooling_mark);
                for line in wipe_path.lines() {
                    let segment_length = line.length();
                    let d_e = length * (segment_length / wipe_dist);
                    let point = self.point_to_gcode(line.b);
                    gcode += &self.m_writer.extrude_to_xy(point, -d_e, "wipe and retract", false);
                }
                // add tag for processor
                gcode += &format!(";{}\n", self.tag(ETags::WipeEnd));
                self.set_last_pos(wipe_path.last_point());
            }

            // prevent wiping again on same path
            self.m_wipe.reset_path();
        }

        gcode
    }
}
