//! GCode.cpp:265-470: `OozePrevention` and `Wipe`.

use super::{ETags, GCode};
use crate::config_access::ConfigAccess;
use crate::extruder::{cpp_max, cpp_min};
use crate::print_config::flow_variant::{ConfigFlowDomain, FlowValue};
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
}

impl Wipe {
    pub fn has_path(&self) -> bool {
        !self.path.points.is_empty()
    }

    pub fn reset_path(&mut self) {
        self.path = Polyline::new();
    }
}

impl GCode<'_> {
    /// GCode.cpp:265-289 `OozePrevention::pre_toolchange`
    pub(super) fn ooze_prevention_pre_toolchange(&mut self) -> String {
        let extruder_id = self.m_writer.extruder_id_or_0();
        let idle_temperature = self.m_config.int_at("idle_temperature", extruder_id as usize);
        let temperature = if idle_temperature == 0 {
            // There is no idle temperature defined in filament settings.
            // Use the delta value from print config.
            let delta = self.m_config.int("standby_temperature_delta");
            if delta == 0 {
                return String::new();
            }
            // we assume that heating is always slower than cooling, so no need to block
            self.ooze_prevention_get_temp() + delta
        } else {
            // Use the value from filament settings. That one is absolute, not delta.
            idle_temperature
        };
        let mut gcode = self.m_writer.set_temperature(temperature as u32, false, extruder_id as i32);
        gcode.pop();
        gcode += " ;cooldown\n"; // this is a marker for GCodeProcessor, so it can supress the commands when needed
        gcode
    }

    /// GCode.cpp:291-297 `OozePrevention::post_toolchange`
    pub(super) fn ooze_prevention_post_toolchange(&mut self) -> String {
        if self.m_config.int("standby_temperature_delta") == 0 {
            return String::new();
        }
        let temperature = self.ooze_prevention_get_temp();
        self.m_writer.set_temperature(temperature as u32, self.m_config.boolean("tool_change_temprature_wait"), self.m_writer.extruder_id_or_0() as i32)
    }

    /// GCode.cpp:299-308 `OozePrevention::_get_temp`
    fn ooze_prevention_get_temp(&self) -> i32 {
        // First layer temperature should be used when on the first layer (obviously) and when
        // "other layers" is set to zero (which means it should not be used).
        let extruder_id = self.m_writer.extruder_id_or_0();
        let temperature = self.m_config.flow_int("nozzle_temperature", ConfigFlowDomain::Filament, extruder_id);
        if self.m_layer.is_none_or(|layer| layer.id() == 0) || temperature == 0 {
            self.m_config.flow_int("nozzle_temperature_initial_layer", ConfigFlowDomain::Filament, extruder_id)
        } else {
            temperature
        }
    }

    /// `config.get_abs_value("wipe_speed")`: a percentage is one of `travel_speed`.
    fn wipe_speed(&self) -> f64 {
        libslic3r::config::ConfigBase::get_abs_value(&self.m_config, "wipe_speed").unwrap_or_else(|e| panic!("wipe_speed: {e}"))
    }

    /// GCode.cpp:378-440 `Wipe::calculateWipeRetractionLengths`. Function to calculate the excess retraction length that
    /// should be retracted either before or after wiping in order for the wipe operation to respect the filament
    /// retraction speed
    pub(super) fn calculate_wipe_retraction_lengths(&self, toolchange: bool) -> RetractionValues {
        let Some(extruder) = self.m_writer.extruder() else { return RetractionValues::default() };
        let values = |before: f64, during: f64| RetractionValues { retract_length_before_wipe: before, retract_length_during_wipe: during };

        // initialise the remaining retraction amount with the full retraction amount.
        let mut retraction_length_remaining = if toolchange { extruder.retract_length_toolchange() } else { extruder.retraction_length() };

        // nothing to retract - return early
        if retraction_length_remaining <= EPSILON {
            return values(0.0, 0.0);
        }

        // calculate retraction before wipe distance from the user setting. Keep adding to this variable any excess
        // retraction needed to be performed before the wipe.
        let mut retraction_before_wipe = retraction_length_remaining * extruder.retract_before_wipe();
        retraction_length_remaining -= retraction_before_wipe; // subtract it from the remaining retraction length

        // all of the retraction is to be done before the wipe
        if retraction_length_remaining <= EPSILON {
            return values(retraction_before_wipe, 0.0);
        }

        // Calculate wipe speed
        let wipe_speed = if self.m_config.boolean("role_based_wipe_speed") { self.m_writer.get_current_speed() / 60.0 } else { self.wipe_speed() };
        let wipe_speed = cpp_max(wipe_speed, 10.0);

        // Process wipe path & calculate wipe path length
        let wipe_dist = self.m_config.flow_float("wipe_distance", ConfigFlowDomain::Filament, extruder.id()) / scaling_factor();
        let mut wipe_path = Polyline::from_points(vec![self.m_last_pos]);
        wipe_path.append_iter(self.m_wipe.path.points.get(1..).unwrap_or_default());
        let wipe_path_length = cpp_min(wipe_path.length(), wipe_dist);

        // Calculate the maximum retraction amount during wipe
        let retraction_during_wipe =
            self.m_config.flow_float("retraction_speed", ConfigFlowDomain::Filament, extruder.id()) * (wipe_path_length * scaling_factor()) / wipe_speed;
        // If the maximum retraction amount during wipe is too small, return 0 and retract everything prior to the wipe.
        if retraction_during_wipe <= EPSILON {
            return values(retraction_before_wipe, 0.0);
        }

        // If the maximum retraction amount during wipe is greater than any remaining retraction length
        // return the remaining retraction length to be retracted during the wipe
        if retraction_during_wipe - retraction_length_remaining > EPSILON {
            return values(retraction_before_wipe, retraction_length_remaining);
        }

        if !crate::pin_e8f1aa0!("GCODE") {
            // We will always proceed with incrementing the retraction amount before wiping with the difference
            // and return the maximum allowed wipe amount to be retracted during the wipe move
            retraction_before_wipe += retraction_length_remaining - retraction_during_wipe;
        }
        values(retraction_before_wipe, retraction_during_wipe)
    }

    /// GCode.cpp:442-515 `Wipe::wipe`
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
            let mut wipe_dist = self.filament_flow_value("wipe_distance") / scaling_factor();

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
