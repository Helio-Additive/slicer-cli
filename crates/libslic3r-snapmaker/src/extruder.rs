//! Snapmaker Orca's `Extruder.cpp` and `Extruder.hpp`: the E axis of one filament.

use crate::config_access::ConfigAccess;
use crate::print_config::flow_variant::{ConfigFlowDomain, FlowValue};
use libslic3r::libslic3r::EPSILON;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use std::cell::Cell;
use std::f64::consts::PI;
use std::rc::Rc;
use std::sync::Arc;

/// `Extruder::m_share_E` and `Extruder::m_share_retracted` (Extruder.cpp:6-7): the extrusion and the retraction the
/// filaments of a single extruder share. Static members in the C++; here the writer that owns the extruders holds them.
#[derive(Default)]
pub struct SharedExtrusion {
    e: Cell<f64>,
    retracted: Cell<f64>,
}

/// Extruder.hpp:11-99 `class Extruder`
#[derive(Clone)]
pub struct Extruder {
    /// Reference to GCodeWriter's configuration.
    m_config: Arc<DynamicPrintConfig>,
    /// Print-wide global ID of this extruder.
    m_id: u32,
    /// Current state of the extruder axis, may be resetted if use_relative_e_distances.
    m_e: f64,
    /// Current state of the extruder tachometer, used to output the extruded_volume() and used_filament() statistics.
    m_absolute_e: f64,
    /// Current positive amount of retraction.
    m_retracted: f64,
    /// When retracted, this value stores the extra amount of priming on deretraction.
    m_restart_extra: f64,
    m_e_per_mm3: f64,
    m_use_relative_e_distances: bool,
    /// Create shared E and retraction data for single extruder multi-material machine
    m_share_extruder: bool,
    m_shared: Rc<SharedExtrusion>,
}

impl Extruder {
    /// Extruder.cpp:9-19 `Extruder(unsigned int id, GCodeConfig *config, bool share_extruder)`
    pub fn new(id: u32, config: Arc<DynamicPrintConfig>, share_extruder: bool, shared: Rc<SharedExtrusion>) -> Self {
        let mut this = Extruder {
            m_use_relative_e_distances: config.boolean("use_relative_e_distances"),
            m_config: config,
            m_id: id,
            m_e: 0.0,
            m_absolute_e: 0.0,
            m_retracted: 0.0,
            m_restart_extra: 0.0,
            m_e_per_mm3: 0.0,
            m_share_extruder: share_extruder,
            m_shared: shared,
        };
        this.reset();
        // cache values that are going to be called often
        this.m_e_per_mm3 = this.filament_flow_ratio();
        this.m_e_per_mm3 /= this.filament_crossection();
        this
    }

    /// Extruder.hpp:17-28
    pub fn reset(&mut self) {
        if self.m_share_extruder {
            self.m_shared.e.set(0.0);
            self.m_shared.retracted.set(0.0);
        } else {
            self.m_e = 0.0;
            self.m_retracted = 0.0;
        }
        self.m_restart_extra = 0.0;
        self.m_absolute_e = 0.0;
    }

    pub fn id(&self) -> u32 {
        self.m_id
    }

    /// Extruder.cpp:21-41
    pub fn extrude(&mut self, d_e: f64) -> f64 {
        if self.m_share_extruder {
            if self.m_use_relative_e_distances {
                self.m_shared.e.set(0.0);
            }
            self.m_shared.e.set(self.m_shared.e.get() + d_e);
            self.m_absolute_e += d_e;
            if d_e < 0.0 {
                self.m_shared.retracted.set(self.m_shared.retracted.get() - d_e);
            }
        } else {
            // in case of relative E distances we always reset to 0 before any output
            if self.m_use_relative_e_distances {
                self.m_e = 0.0;
            }
            self.m_e += d_e;
            self.m_absolute_e += d_e;
            if d_e < 0.0 {
                self.m_retracted -= d_e;
            }
        }
        d_e
    }

    /// Extruder.cpp:43-77: makes sure the extruder is retracted by the specified amount of filament and returns the amount
    /// of filament retracted. If the extruder is already retracted by the same or a greater amount, this method is a no-op.
    /// The restart_extra argument sets the extra length to be used for unretraction.
    pub fn retract(&mut self, length: f64, restart_extra: f64) -> f64 {
        if self.m_share_extruder {
            if self.m_use_relative_e_distances {
                self.m_shared.e.set(0.0);
            }
            let to_retract = cpp_max(0.0, length - self.m_shared.retracted.get());
            self.m_restart_extra = restart_extra;
            if to_retract > 0.0 {
                self.m_shared.e.set(self.m_shared.e.get() - to_retract);
                self.m_absolute_e -= to_retract;
                self.m_shared.retracted.set(self.m_shared.retracted.get() + to_retract);
            }
            to_retract
        } else {
            // in case of relative E distances we always reset to 0 before any output
            if self.m_use_relative_e_distances {
                self.m_e = 0.0;
            }
            let to_retract = cpp_max(0.0, length - self.m_retracted);
            self.m_restart_extra = restart_extra;
            if to_retract > 0.0 {
                self.m_e -= to_retract;
                self.m_absolute_e -= to_retract;
                self.m_retracted += to_retract;
            }
            to_retract
        }
    }

    /// Extruder.cpp:79-95
    pub fn unretract(&mut self) -> f64 {
        if self.m_share_extruder {
            let d_e = self.m_shared.retracted.get() + self.m_restart_extra;
            self.extrude(d_e);
            self.m_shared.retracted.set(0.0);
            self.m_restart_extra = 0.0;
            d_e
        } else {
            let d_e = self.m_retracted + self.m_restart_extra;
            self.extrude(d_e);
            self.m_retracted = 0.0;
            self.m_restart_extra = 0.0;
            d_e
        }
    }

    /// Extruder.hpp:35 `E()`
    pub fn e(&self) -> f64 {
        if self.m_share_extruder {
            self.m_shared.e.get()
        } else {
            self.m_e
        }
    }

    /// Extruder.hpp:36 `reset_E()`
    pub fn reset_e(&mut self) {
        self.m_e = 0.0;
        self.m_shared.e.set(0.0);
    }

    /// Extruder.hpp:38: extrusion_per_mm = geometric volume * (filament flow ratio / cross-sectional area)
    pub fn e_per_mm(&self, mm3_per_mm: f64) -> f64 {
        mm3_per_mm * self.m_e_per_mm3
    }

    /// The configuration of the writer was written to.
    pub(crate) fn set_config(&mut self, config: Arc<DynamicPrintConfig>) {
        self.m_config = config;
    }

    /// Extruder.hpp:40
    pub fn e_per_mm3(&self) -> f64 {
        self.m_e_per_mm3
    }

    /// Extruder.hpp:48: current extruder position, only applicable with absolute extruder addressing.
    pub fn position(&self) -> f64 {
        self.m_e
    }

    /// Extruder.hpp:50
    pub fn retracted(&self) -> f64 {
        self.m_retracted
    }

    /// Extruder.hpp:52
    pub fn restart_extra(&self) -> f64 {
        self.m_restart_extra
    }

    /// Extruder.hpp:55
    pub fn set_position(&mut self, e: f64) {
        self.m_e = e;
    }

    /// Extruder.cpp:97-113: setting the retract state from the script.
    pub fn set_retracted(&mut self, retracted: f64, restart_extra: f64) -> Result<(), String> {
        if retracted < -EPSILON {
            return Err("Custom G-code reports negative z_retracted.".to_string());
        }
        if restart_extra < -EPSILON {
            return Err("Custom G-code reports negative z_restart_extra.".to_string());
        }
        if retracted > EPSILON {
            self.m_retracted = retracted;
            self.m_restart_extra = if restart_extra < EPSILON { 0.0 } else { restart_extra };
        } else {
            self.m_retracted = 0.0;
            self.m_restart_extra = 0.0;
        }
        Ok(())
    }

    /// Extruder.cpp:115-125: used filament volume in mm^3.
    pub fn extruded_volume(&self) -> f64 {
        self.used_filament() * self.filament_crossection()
    }

    /// Extruder.cpp:127-137: used filament length in mm.
    pub fn used_filament(&self) -> f64 {
        if self.m_share_extruder {
            self.m_absolute_e
        } else {
            self.m_absolute_e + self.m_retracted
        }
    }

    /// Extruder.cpp:139-142
    pub fn filament_diameter(&self) -> f64 {
        self.m_config.float_at("filament_diameter", self.m_id as usize)
    }

    /// Extruder.hpp:60
    pub fn filament_crossection(&self) -> f64 {
        self.filament_diameter() * self.filament_diameter() * 0.25 * PI
    }

    /// Extruder.cpp:144-147
    pub fn filament_density(&self) -> f64 {
        self.m_config.float_at("filament_density", self.m_id as usize)
    }

    /// Extruder.cpp:149-152
    pub fn filament_cost(&self) -> f64 {
        self.m_config.float_at("filament_cost", self.m_id as usize)
    }

    /// Extruder.cpp:154-157
    pub fn filament_flow_ratio(&self) -> f64 {
        self.m_config.flow_float("filament_flow_ratio", ConfigFlowDomain::Filament, self.m_id)
    }

    /// Extruder.cpp:159-163: a "retract_before_wipe" percentage as a factor clamped to <0, 1>
    pub fn retract_before_wipe(&self) -> f64 {
        cpp_min(1.0, cpp_max(0.0, self.m_config.float_at("retract_before_wipe", self.m_id as usize) * 0.01))
    }

    /// Extruder.cpp:165-168
    pub fn retraction_length(&self) -> f64 {
        self.m_config.flow_float("retraction_length", ConfigFlowDomain::Filament, self.m_id)
    }

    /// Extruder.cpp:170-173
    pub fn retract_lift(&self) -> f64 {
        self.m_config.float_at("z_hop", self.m_id as usize)
    }

    /// Extruder.cpp:175-178
    pub fn retract_speed(&self) -> i32 {
        (self.m_config.flow_float("retraction_speed", ConfigFlowDomain::Filament, self.m_id) + 0.5).floor() as i32
    }

    /// Extruder.cpp:180-183
    pub fn use_firmware_retraction(&self) -> bool {
        self.m_config.boolean("use_firmware_retraction")
    }

    /// Extruder.cpp:185-189
    pub fn deretract_speed(&self) -> i32 {
        let speed = (self.m_config.flow_float("deretraction_speed", ConfigFlowDomain::Filament, self.m_id) + 0.5).floor() as i32;
        if speed > 0 {
            speed
        } else {
            self.retract_speed()
        }
    }

    /// Extruder.cpp:191-194
    pub fn retract_restart_extra(&self) -> f64 {
        self.m_config.float_at("retract_restart_extra", self.m_id as usize)
    }

    /// Extruder.cpp:196-199
    pub fn retract_length_toolchange(&self) -> f64 {
        if crate::pin_e8f1aa0!("GCODE") {
            self.m_config.flow_float("retract_length_toolchange", ConfigFlowDomain::Filament, self.m_id)
        } else {
            self.m_config.float_at("retract_length_toolchange", self.m_id as usize)
        }
    }

    /// Extruder.cpp:201-204
    pub fn retract_restart_extra_toolchange(&self) -> f64 {
        self.m_config.float_at("retract_restart_extra_toolchange", self.m_id as usize)
    }

    /// Extruder.cpp:206-209
    pub fn travel_slope(&self) -> f64 {
        self.m_config.float_at("travel_slope", self.m_id as usize) * PI / 180.0
    }
}

pub use ::libslic3r::libslic3r::{cpp_max, cpp_min};
