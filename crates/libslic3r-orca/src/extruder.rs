//! OrcaSlicer's `Extruder.cpp` and `Extruder.hpp`: the E axis of one filament.

use libslic3r_snapmaker::config_access::ConfigAccess;
use crate::g_code_writer::GCodeFormatter;
use libslic3r::libslic3r::EPSILON;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use std::cell::RefCell;
use std::f64::consts::PI;
use std::rc::Rc;
use std::sync::Arc;

/// libslic3r.h `MAXIMUM_EXTRUDER_NUMBER`
pub const MAXIMUM_EXTRUDER_NUMBER: usize = 64;

/// `Extruder::m_share_E` and `Extruder::m_share_retracted` (Extruder.cpp:14-15): the extrusion and the retraction the
/// filaments of one extruder share, by extruder. Static members in the C++; here the writer that owns the extruders
/// holds them.
pub struct SharedExtrusion {
    e: RefCell<Vec<f64>>,
    retracted: RefCell<Vec<f64>>,
}

impl Default for SharedExtrusion {
    fn default() -> Self {
        SharedExtrusion { e: RefCell::new(vec![0.0; MAXIMUM_EXTRUDER_NUMBER]), retracted: RefCell::new(vec![0.0; MAXIMUM_EXTRUDER_NUMBER]) }
    }
}

/// Extruder.hpp:11-121 `class Extruder`
#[derive(Clone)]
pub struct Extruder {
    /// Reference to GCodeWriter's configuration.
    m_config: Arc<DynamicPrintConfig>,
    /// Print-wide global ID of this extruder.
    m_id: u32,
    /// Column into the per-variant filament/override arrays; equals m_id unless refreshed.
    m_config_index: i32,
    /// `extruder_id()`, which the map of the configuration gives.
    m_extruder_id: usize,
    /// Current state of the extruder axis, may be resetted if use_relative_e_distances.
    m_e: f64,
    /// Current state of the extruder tachometer, used to output the extruded_volume() and used_filament() statistics.
    m_absolute_e: f64,
    /// Current positive amount of retraction.
    m_retracted: f64,
    /// When retracted, this value stores the extra amount of priming on deretraction.
    m_restart_extra: f64,
    /// Rounding error of the relative E written so far, carried into the next move by E_to_emit().
    m_e_rounding_carry: f64,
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
            m_extruder_id: crate::print_config::get_extruder_index(&config, id),
            m_config: config,
            m_id: id,
            m_config_index: id as i32,
            m_e: 0.0,
            m_absolute_e: 0.0,
            m_retracted: 0.0,
            m_restart_extra: 0.0,
            m_e_rounding_carry: 0.0,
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
            self.m_shared.e.borrow_mut().fill(0.0);
            self.m_shared.retracted.borrow_mut().fill(0.0);
        } else {
            self.m_e = 0.0;
            self.m_retracted = 0.0;
        }
        self.m_restart_extra = 0.0;
        self.m_absolute_e = 0.0;
        self.m_e_rounding_carry = 0.0;
    }

    pub fn id(&self) -> u32 {
        self.m_id
    }

    /// Extruder.hpp:39: column of the per-variant filament/override arrays the getters read. Defaults to the filament id
    /// (one column per filament); the g-code generator refreshes it on layer changes and toolchanges when a per-layer
    /// nozzle grouping gives a filament several variant columns.
    pub fn config_index(&self) -> i32 {
        self.m_config_index
    }

    /// Extruder.cpp:30-36: idx < 0 resets to the filament id. Re-syncs the cached e_per_mm3 flow term.
    pub fn set_config_index(&mut self, idx: i32) {
        self.m_config_index = if idx < 0 { self.m_id as i32 } else { idx };
        // keep the cached flow term reading the same column as the getters
        self.m_e_per_mm3 = self.filament_flow_ratio();
        self.m_e_per_mm3 /= self.filament_crossection();
    }

    /// Extruder.cpp:38-45
    pub fn extruder_id(&self) -> usize {
        self.m_extruder_id
    }

    /// The configuration of the writer was written to: `extruder_id()` reads the maps in it.
    pub(crate) fn set_config(&mut self, config: Arc<DynamicPrintConfig>) {
        self.m_extruder_id = crate::print_config::get_extruder_index(&config, self.m_id);
        self.m_config = config;
    }

    fn share_e(&self) -> f64 {
        self.m_shared.e.borrow()[self.m_extruder_id]
    }

    fn set_share_e(&self, value: f64) {
        self.m_shared.e.borrow_mut()[self.m_extruder_id] = value;
    }

    fn set_share_retracted(&self, value: f64) {
        self.m_shared.retracted.borrow_mut()[self.m_extruder_id] = value;
    }

    /// `config.<key>.get_at(m_config_index)`
    fn float_of_column(&self, key: &str) -> f64 {
        self.m_config.float_at(key, self.m_config_index as usize)
    }

    /// Extruder.cpp:47-68
    pub fn extrude(&mut self, d_e: f64) -> f64 {
        if self.m_share_extruder {
            if self.m_use_relative_e_distances {
                self.set_share_e(0.0);
            }
            self.set_share_e(self.share_e() + d_e);
            self.m_absolute_e += d_e;
            if d_e < 0.0 {
                self.set_share_retracted(self.get_share_retracted_length() - d_e);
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

    /// Extruder.cpp:70-84: E() plus extra, as written to the G-code for the current move. high_precision is the precision
    /// of that move, see GCodeWriter::high_precision().
    pub fn e_to_emit(&mut self, high_precision: bool, extra: f64) -> f64 {
        let e = self.e() + extra;
        if !self.m_use_relative_e_distances || !high_precision {
            return e;
        }
        // Rounding each relative move on its own biases the flow when short moves of about the same length all round
        // the same way. Carrying the rounding error into the next move keeps the written E within half of the last
        // decimal of the extruded length, as with absolute E distances. Moves written with the standard precision
        // (supports) are rounded on their own, as without high precision G-code, and keep the carry for the next move
        // written with high precision.
        let carried = e + self.m_e_rounding_carry;
        let emitted = GCodeFormatter::quantize_e(carried, true);
        self.m_e_rounding_carry = carried - emitted;
        emitted
    }

    /// Extruder.cpp:86-126: makes sure the extruder is retracted by the specified amount of filament and returns the amount
    /// of filament retracted. If the extruder is already retracted by the same or a greater amount, this method is a no-op.
    /// The restart_extra argument sets the extra length to be used for unretraction.
    pub fn retract(&mut self, length: f64, restart_extra: f64) -> f64 {
        if self.m_share_extruder {
            if self.m_use_relative_e_distances {
                self.set_share_e(0.0);
            }
            let to_retract = cpp_max(0.0, length - self.get_share_retracted_length());
            self.m_restart_extra = restart_extra;
            if to_retract > 0.0 {
                self.set_share_e(self.share_e() - to_retract);
                self.m_absolute_e -= to_retract;
                self.set_share_retracted(self.get_share_retracted_length() + to_retract);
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

    /// Extruder.cpp:128-144
    pub fn unretract(&mut self) -> f64 {
        if self.m_share_extruder {
            let d_e = self.get_share_retracted_length() + self.m_restart_extra;
            self.extrude(d_e);
            self.set_share_retracted(0.0);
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
            self.share_e()
        } else {
            self.m_e
        }
    }

    /// Extruder.hpp:36 `reset_E()`
    pub fn reset_e(&mut self) {
        self.m_e = 0.0;
        self.set_share_e(0.0);
    }

    /// Extruder.hpp:38: extrusion_per_mm = geometric volume * (filament flow ratio / cross-sectional area)
    pub fn e_per_mm(&self, mm3_per_mm: f64) -> f64 {
        mm3_per_mm * self.m_e_per_mm3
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

    /// Extruder.hpp:71-73: share-aware retracted-length readers (for extruders shared between filaments), consumed by
    /// GCodeWriter::get_extruder_retracted_length.
    pub fn is_share_extruder(&self) -> bool {
        self.m_share_extruder
    }

    pub fn get_single_retracted_length(&self) -> f64 {
        self.m_retracted
    }

    pub fn get_share_retracted_length(&self) -> f64 {
        self.m_shared.retracted.borrow()[self.m_extruder_id]
    }

    /// Extruder.hpp:76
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

    /// Extruder.cpp:206-209
    pub fn filament_flow_ratio(&self) -> f64 {
        self.float_of_column("filament_flow_ratio")
    }

    /// Extruder.cpp:211-215: a "retract_before_wipe" percentage as a factor clamped to <0, 1>
    pub fn retract_before_wipe(&self) -> f64 {
        cpp_clamp(self.float_of_column("retract_before_wipe") * 0.01, 0.0, 1.0)
    }

    /// Extruder.cpp:217-222: a "retract_after_wipe" percentage as a factor clamped to <0, 1>
    pub fn retract_after_wipe(&self) -> f64 {
        cpp_min(cpp_clamp(self.float_of_column("retract_after_wipe") * 0.01, 0.0, 1.0), 1.0 - self.retract_before_wipe())
    }

    /// Extruder.cpp:224-227
    pub fn retraction_length(&self) -> f64 {
        self.float_of_column("retraction_length")
    }

    /// Extruder.cpp:229-232
    pub fn retract_lift(&self) -> f64 {
        self.float_of_column("z_hop")
    }

    /// Extruder.cpp:234-237
    pub fn retract_speed(&self) -> i32 {
        (self.float_of_column("retraction_speed") + 0.5).floor() as i32
    }

    /// Extruder.cpp:239-242
    pub fn use_firmware_retraction(&self) -> bool {
        self.m_config.boolean("use_firmware_retraction")
    }

    /// Extruder.cpp:244-248
    pub fn deretract_speed(&self) -> i32 {
        let speed = (self.float_of_column("deretraction_speed") + 0.5).floor() as i32;
        if speed > 0 {
            speed
        } else {
            self.retract_speed()
        }
    }

    /// Extruder.cpp:250-253
    pub fn retract_restart_extra(&self) -> f64 {
        self.float_of_column("retract_restart_extra")
    }

    /// Extruder.cpp:255-258
    pub fn retract_length_toolchange(&self) -> f64 {
        self.float_of_column("retract_length_toolchange")
    }

    /// Extruder.cpp:260-263
    pub fn retract_restart_extra_toolchange(&self) -> f64 {
        self.float_of_column("retract_restart_extra_toolchange")
    }

    /// Extruder.cpp:265-270: deliberately keyed by the physical extruder, not the filament column.
    pub fn travel_slope(&self) -> f64 {
        self.m_config.float_at("travel_slope", self.m_extruder_id) * PI / 180.0
    }
}

/// `std::clamp(v, lo, hi)`
pub fn cpp_clamp<T: PartialOrd>(v: T, lo: T, hi: T) -> T {
    if v < lo {
        lo
    } else if hi < v {
        hi
    } else {
        v
    }
}

/// `std::max(a, b)`: `a` unless `a < b`, so `a` when the two are equal or not comparable.
pub fn cpp_max<T: PartialOrd>(a: T, b: T) -> T {
    if a < b {
        b
    } else {
        a
    }
}

/// `std::min(a, b)`: `a` unless `b < a`.
pub fn cpp_min<T: PartialOrd>(a: T, b: T) -> T {
    if b < a {
        b
    } else {
        a
    }
}
