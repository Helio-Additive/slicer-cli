//! OrcaSlicer's `GCodeWriter.cpp` and `GCodeWriter.hpp`: the state of the machine, and the lines that change it.

use libslic3r_snapmaker::config_access::ConfigAccess;
use crate::clipper_utils::intersection;
use crate::extruder::{Extruder, SharedExtrusion, MAXIMUM_EXTRUDER_NUMBER};
use crate::gcode::g_code_processor::{reserved_tag, ETags};
use crate::gcode::machine_kinematics::{CartesianKinematics, MachineKinematics};
use crate::imex_helpers::imex_physical_heater_for;
use crate::print_config::enums::{ArcFittingMode, GCodeFlavor, PowerLossRecoveryMode};
use crate::print_config::get_extruder_index;
use crate::print_config::variants::PRINTER_OPTIONS_WITH_VARIANT_2;
use libslic3r::config::{ConfigBase, ConfigEnum, ConfigOptionFloats, ConfigOptionInts, ConfigOptionPointsGroups, ConfigOptionResolver};
use libslic3r::g_code_writer::{format_g, ostream_double, GCodeG1Formatter, GCodeG2G3Formatter};
use libslic3r::geometry::{Line, Point, Polygon, Vec2d, Vec3d};
use libslic3r::libslic3r::{scaling_factor, EPSILON};
use libslic3r::Coord;
use libslic3r::print_config::config_def::{self, DynamicPrintConfig};
use std::f64::consts::PI;
use std::fmt::Write as _;
use std::rc::Rc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

/// PrintConfig.hpp:429-433 `enum LiftType`
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum LiftType {
    NormalLift,
    SpiralLift,
    SlopeLift,
}

/// GCodeWriter.hpp:177-180
#[derive(Clone, Copy, PartialEq, Eq)]
enum Acceleration {
    Travel,
    Print,
}

/// GCodeWriter.cpp:17 `bool GCodeWriter::full_gcode_comment = true;`
static FULL_GCODE_COMMENT: AtomicBool = AtomicBool::new(true);

pub fn full_gcode_comment() -> bool {
    FULL_GCODE_COMMENT.load(Ordering::Relaxed)
}

pub fn set_full_gcode_comment(value: bool) {
    FULL_GCODE_COMMENT.store(value, Ordering::Relaxed);
}

/// The extrusion type `ConfigOptionEnum<GCodeFlavor>` of the print holds.
pub fn gcode_flavor(config: &DynamicPrintConfig) -> GCodeFlavor {
    <GCodeFlavor as ConfigEnum>::from_int(config.int("gcode_flavor"))
}

/// `is_zero(double)`, `is_approx(a, b)` (libslic3r.h)
pub fn is_zero(value: f64) -> bool {
    value.abs() < 1e-6
}

pub fn is_approx(value: f64, test_value: f64) -> bool {
    (value - test_value).abs() < EPSILON
}

/// GCodeWriter.hpp:207 `using FirstLayerPointTest`
pub type FirstLayerPointTest = Box<dyn Fn(Vec3d, &GCodeWriter) -> bool>;

/// GCodeWriter.hpp:25-323 `class GCodeWriter`
pub struct GCodeWriter {
    pub config: Arc<DynamicPrintConfig>,
    flavor: GCodeFlavor,
    pub multiple_extruders: bool,

    // Extruders are sorted by their ID, so that binary search is possible.
    m_extruders: Vec<Extruder>,
    m_shared_extrusion: Rc<SharedExtrusion>,
    m_single_extruder_multi_material: bool,
    /// The filament each extruder holds: the C++'s pointers into `m_extruders`, as indices.
    m_curr_filament_extruder: Vec<Option<usize>>,
    m_curr_extruder_id: Option<usize>,
    /// Indexes the per-extruder speed options (travel_speed, travel_speed_z, initial_layer_travel_speed). Motion uses the
    /// global/base process variant until a filament becomes active.
    m_cached_extruder_idx: usize,
    m_last_acceleration: u32,
    m_last_travel_acceleration: u32,
    m_max_travel_acceleration: Vec<u32>,
    // Limit for setting the acceleration, to respect the machine limits set for the Marlin firmware.
    // If set to zero, the limit is not in action. Indexed by 0-based physical nozzle id.
    m_max_acceleration: Vec<u32>,
    m_max_jerk_x: Vec<f64>,
    m_max_jerk_y: Vec<f64>,
    m_last_jerk: f64,
    m_max_jerk_z: Vec<f64>,
    m_max_jerk_e: Vec<f64>,
    m_max_junction_deviation: Vec<f64>,
    m_last_bed_temperature: i32,
    m_last_bed_temperature_reached: bool,
    m_lifted: f64,
    m_to_lift: f64,
    m_to_lift_type: LiftType,
    m_pos: Vec3d,
    // This flag is used to indicate whether the m_pos is real. A example that of the first move, the m_pos is zero, but the
    // real position of extruder doesn't. Pos must be clear after the first xyz travel move.
    m_is_current_pos_clear: bool,
    // x, y offset for gcode generated
    m_x_offset: f64,
    m_y_offset: f64,
    m_gcode_label_objects_start: String,
    m_gcode_label_objects_end: String,
    m_is_bbl_printers: bool,
    m_current_speed: f64,
    m_is_first_layer: bool,
    /// Slicing resolution in mm
    m_resolution: f64,
    /// Printable area polygons (scaled, bed coordinates) used to keep spiral lifts from colliding with the print boundary:
    /// of the bed, and the reachable area of each extruder when a printer defines different boundaries per extruder.
    m_bed_printable_area: Polygon,
    m_extruder_printable_areas: Vec<Polygon>,
    m_first_layer_point_test: Option<FirstLayerPointTest>,
    m_force_normal_lift: bool,
    m_force_standard_precision: bool,
    /// The machine frame mapping, and the last configured remap and build volume, which a newly installed one is given.
    m_kinematics: Box<dyn MachineKinematics>,
    m_remap: [i32; 3],
    m_build_vol_max: Vec3d,
    m_high_precision_gcode: bool,
}

/// GCodeWriter.cpp:119-143 `get_machine_limits`: some machine limits are stride-2 (normal, silent) pairs, of which the
/// value of the normal mode is the one that is used.
fn get_machine_limits(config: &DynamicPrintConfig, key: &str) -> Vec<f64> {
    let stride = if PRINTER_OPTIONS_WITH_VARIANT_2.contains(key) { 2 } else { 1 };
    config.floats(key).iter().step_by(stride).copied().collect()
}

fn rounded_limits(config: &DynamicPrintConfig, key: &str) -> Vec<f64> {
    get_machine_limits(config, key).into_iter().map(f64::round).collect()
}

fn uint_limits(config: &DynamicPrintConfig, key: &str) -> Vec<u32> {
    rounded_limits(config, key).into_iter().map(|v| v as u32).collect()
}

/// ArcWelder.hpp:48-70 `size_t arc_discretization_steps(radius, angle, deviation)`
pub fn arc_discretization_steps(radius: f64, angle: f64, deviation: f64) -> usize {
    let d = radius - deviation;
    if d < EPSILON {
        // Radius smaller than deviation.
        if angle < PI || radius * (1.0 + (PI - 0.5 * angle).cos()) < deviation {
            // Single segment is sufficient
            1
        } else {
            // Two segments are necessary, the middle point is at the center of the arc.
            2
        }
    } else {
        (angle / (2.0 * (d / radius).acos())).ceil() as usize
    }
}

impl Default for GCodeWriter {
    fn default() -> Self {
        Self::new()
    }
}

impl GCodeWriter {
    /// GCodeWriter.hpp:30-45
    pub fn new() -> Self {
        GCodeWriter {
            config: Arc::new(config_def::static_print_config_defaults("GCodeConfig").clone()),
            flavor: GCodeFlavor::GcfMarlinLegacy,
            multiple_extruders: false,
            m_extruders: Vec::new(),
            m_shared_extrusion: Rc::new(SharedExtrusion::default()),
            m_single_extruder_multi_material: false,
            m_curr_filament_extruder: vec![None; MAXIMUM_EXTRUDER_NUMBER],
            m_curr_extruder_id: None,
            m_cached_extruder_idx: 0,
            m_last_acceleration: 0,
            m_last_travel_acceleration: 0,
            m_max_travel_acceleration: vec![0],
            m_max_acceleration: vec![0],
            m_max_jerk_x: vec![0.0],
            m_max_jerk_y: vec![0.0],
            m_last_jerk: 0.0,
            m_max_jerk_z: Vec::new(),
            m_max_jerk_e: Vec::new(),
            m_max_junction_deviation: Vec::new(),
            m_last_bed_temperature: 0,
            m_last_bed_temperature_reached: true,
            m_lifted: 0.0,
            m_to_lift: 0.0,
            m_to_lift_type: LiftType::NormalLift,
            m_pos: Vec3d::new(0.0, 0.0, 0.0),
            m_is_current_pos_clear: false,
            m_x_offset: 0.0,
            m_y_offset: 0.0,
            m_gcode_label_objects_start: String::new(),
            m_gcode_label_objects_end: String::new(),
            m_is_bbl_printers: false,
            m_current_speed: 3600.0,
            m_is_first_layer: true,
            m_resolution: 0.01,
            m_bed_printable_area: Polygon::new(),
            m_extruder_printable_areas: Vec::new(),
            m_first_layer_point_test: None,
            m_force_normal_lift: false,
            m_force_standard_precision: false,
            m_kinematics: Box::new(CartesianKinematics::default()),
            m_remap: [0, 1, 2],
            m_build_vol_max: Vec3d::new(0.0, 0.0, 0.0),
            m_high_precision_gcode: false,
        }
    }

    fn flavor_is(&self, flavor: GCodeFlavor) -> bool {
        self.flavor == flavor
    }

    /// GCodeWriter.cpp:45-52: a lift emitted through _travel_to_z() re-emits the stored logical X/Y under a mapping that
    /// must emit every axis. While the position is unknown that X/Y is the uninitialised origin, which maps to a real but
    /// wrong machine point, so the lift has to be skipped rather than commanded.
    fn must_skip_lift_now(&self) -> bool {
        self.m_kinematics.suppress_lift_at_unknown_position() && !self.is_current_position_clear()
    }

    /// GCodeWriter.cpp:54-59
    fn point_on_first_layer(&self, point_logical: Vec3d) -> bool {
        match &self.m_first_layer_point_test {
            Some(test) => test(point_logical, self),
            None => self.m_is_first_layer,
        }
    }

    /// GCodeWriter.cpp:61-67
    pub fn set_axis_remap(&mut self, rx: i32, ry: i32, rz: i32) {
        self.m_remap = [rx, ry, rz];
        self.m_kinematics.set_axis_remap(rx, ry, rz);
    }

    /// GCodeWriter.cpp:69-73
    pub fn set_build_volume_max(&mut self, max: Vec3d) {
        self.m_build_vol_max = max;
        self.m_kinematics.set_build_volume_max(max);
    }

    /// GCodeWriter.cpp:75-83
    pub fn set_kinematics(&mut self, kinematics: Box<dyn MachineKinematics>) {
        self.m_kinematics = kinematics;
        // Replay whatever was configured on the previous strategy so callers may
        // install the kinematics before or after set_axis_remap/set_build_volume_max.
        let [rx, ry, rz] = self.m_remap;
        self.m_kinematics.set_axis_remap(rx, ry, rz);
        self.m_kinematics.set_build_volume_max(self.m_build_vol_max);
    }

    pub fn kinematics(&self) -> &dyn MachineKinematics {
        &*self.m_kinematics
    }

    /// GCodeWriter.cpp:85-89: "this move must emit every axis word".
    pub fn has_axis_remap(&self) -> bool {
        self.m_kinematics.must_emit_all_axes()
    }

    /// GCodeWriter.cpp:91-94
    fn apply_axis_remap(&self, pos: Vec3d) -> Vec3d {
        self.m_kinematics.to_machine(pos)
    }

    /// GCodeWriter.hpp:208
    pub fn set_first_layer_point_test(&mut self, test: FirstLayerPointTest) {
        self.m_first_layer_point_test = Some(test);
    }

    /// GCodeWriter.hpp:213: force every lift to a plain vertical lift.
    pub fn set_force_normal_lift(&mut self, force: bool) {
        self.m_force_normal_lift = force;
    }

    /// GCodeWriter.hpp:218: whether extrusions, XY travels and retractions are written now with high precision G-code.
    /// Travels that change Z always follow high_precision_gcode.
    pub fn high_precision(&self) -> bool {
        self.m_high_precision_gcode && !self.m_force_standard_precision
    }

    /// GCodeWriter.hpp:220: writes the next extrusions, XY travels and retractions with the standard precision. Returns the
    /// previous value.
    pub fn force_standard_precision(&mut self, force: bool) -> bool {
        std::mem::replace(&mut self.m_force_standard_precision, force)
    }

    /// GCodeWriter.hpp:253
    fn uses_pointwise_travel_speed(&self) -> bool {
        self.m_first_layer_point_test.is_some()
    }

    /// GCodeWriter.cpp:96-99
    pub fn supports_separate_travel_acceleration(flavor: GCodeFlavor) -> bool {
        matches!(flavor, GCodeFlavor::GcfRepetier | GCodeFlavor::GcfMarlinFirmware | GCodeFlavor::GcfRepRapFirmware)
    }

    fn current_index(&self) -> Option<usize> {
        self.m_curr_extruder_id.and_then(|id| self.m_curr_filament_extruder[id])
    }

    /// GCodeWriter.hpp:48 `Extruder* filament()`: the filament the current extruder holds.
    pub fn filament(&self) -> Option<&Extruder> {
        self.current_index().map(|i| &self.m_extruders[i])
    }

    pub fn filament_mut(&mut self) -> Option<&mut Extruder> {
        self.current_index().map(|i| &mut self.m_extruders[i])
    }

    /// GCodeWriter.hpp:46 `Extruder* filament(size_t extruder_id)`: the filament this extruder holds.
    pub fn filament_of(&self, extruder_id: usize) -> Option<&Extruder> {
        self.m_curr_filament_extruder[extruder_id].map(|i| &self.m_extruders[i])
    }

    fn current(&self) -> &Extruder {
        self.filament().expect("GCodeWriter: no extruder is selected")
    }

    fn current_mut(&mut self) -> &mut Extruder {
        self.filament_mut().expect("GCodeWriter: no extruder is selected")
    }

    /// `filament() != nullptr ? filament()->id() : 0`
    pub fn filament_id_or_0(&self) -> u32 {
        self.filament().map_or(0, Extruder::id)
    }

    /// GCodeWriter.cpp:101-250
    pub fn apply_print_config(&mut self, print_config: &DynamicPrintConfig) {
        let mut config = (*self.config).clone();
        let keys = config.keys();
        config.apply_only(print_config, &keys, true).unwrap_or_else(|e| panic!("GCodeWriter::apply_print_config(): {e}"));
        self.config = Arc::new(config);
        self.flavor = gcode_flavor(&self.config);
        self.m_high_precision_gcode = self.config.boolean("high_precision_gcode");
        self.m_single_extruder_multi_material = print_config.boolean("single_extruder_multi_material");
        let use_mach_limits = matches!(
            self.flavor,
            GCodeFlavor::GcfMarlinLegacy | GCodeFlavor::GcfMarlinFirmware | GCodeFlavor::GcfKlipper | GCodeFlavor::GcfRepRapFirmware
        );
        self.m_max_acceleration = if use_mach_limits {
            // For Klipper, SET_VELOCITY_LIMIT ACCEL= applies to all moves, so the effective cap
            // is the minimum of the extruding limit and the per-axis X/Y limits.
            let mut extruding_limit = uint_limits(print_config, "machine_max_acceleration_extruding");
            if self.flavor == GCodeFlavor::GcfKlipper {
                let x_limit = uint_limits(print_config, "machine_max_acceleration_x");
                let y_limit = uint_limits(print_config, "machine_max_acceleration_y");
                for (i, limit) in extruding_limit.iter_mut().enumerate() {
                    // The C++ reads both without a check.
                    for axis in [&x_limit, &y_limit] {
                        if let Some(&axis) = axis.get(i).filter(|&&v| v > 0) {
                            *limit = (*limit).min(axis);
                        }
                    }
                }
            }
            extruding_limit
        } else {
            Vec::new()
        };
        self.m_max_travel_acceleration = if use_mach_limits && Self::supports_separate_travel_acceleration(self.flavor) {
            uint_limits(print_config, "machine_max_acceleration_travel")
        } else {
            Vec::new()
        };
        if use_mach_limits {
            self.m_max_jerk_x = rounded_limits(print_config, "machine_max_jerk_x");
            self.m_max_jerk_y = rounded_limits(print_config, "machine_max_jerk_y");
            self.m_max_junction_deviation = get_machine_limits(print_config, "machine_max_junction_deviation");
        } else {
            self.m_max_jerk_x.clear();
            self.m_max_jerk_y.clear();
            self.m_max_junction_deviation.clear();
        }
        self.m_max_jerk_z = get_machine_limits(print_config, "machine_max_jerk_z");
        self.m_max_jerk_e = get_machine_limits(print_config, "machine_max_jerk_e");
        self.m_resolution = print_config.float("resolution");

        // Orca: capture the printable area(s) so a spiral lift can be skipped when its
        // circle would leave the boundary and collide with the print limits. Full polygons
        // are stored (not a bounding box) so the check stays correct for non-rectangular
        // beds, and per-extruder areas are kept so printers with different boundaries per
        // extruder use the right limit for whichever extruder is active.
        let to_scaled_polygon = |pts: &[Vec2d]| {
            let mut poly = Polygon::new();
            poly.points = pts.iter().map(|p| Point::new((p.x / scaling_factor()) as Coord, (p.y / scaling_factor()) as Coord)).collect();
            poly.make_counter_clockwise();
            poly
        };
        let bed = print_config.points("printable_area");
        self.m_bed_printable_area = if bed.len() >= 3 { to_scaled_polygon(bed) } else { Polygon::new() };
        let extruder_areas = print_config.opt::<ConfigOptionPointsGroups>("extruder_printable_area").map_or(&[][..], |o| &o.values);
        self.m_extruder_printable_areas = extruder_areas
            .iter()
            .map(|area| {
                if area.len() < 3 {
                    // No dedicated area for this extruder: it can reach the whole bed.
                    return self.m_bed_printable_area.clone();
                }
                let extruder_poly = to_scaled_polygon(area);
                if self.m_bed_printable_area.points.len() < 3 {
                    return extruder_poly;
                }
                // The reachable area is the extruder area clipped to the bed. Bed shapes are
                // convex in practice, so keep the largest resulting contour.
                let mut largest = None;
                let mut best_area = 0.0;
                for p in intersection(&extruder_poly, &self.m_bed_printable_area) {
                    let a = p.area().abs();
                    if a > best_area {
                        best_area = a;
                        largest = Some(p);
                    }
                }
                largest.unwrap_or(extruder_poly)
            })
            .collect();
    }

    /// GCodeWriter.cpp:252-262: printable area of the active extruder (per-extruder when configured, otherwise the bed).
    /// None when unknown.
    fn active_printable_area(&self) -> Option<&Polygon> {
        self.filament()
            .and_then(|e| self.m_extruder_printable_areas.get(e.extruder_id()))
            .filter(|area| area.points.len() >= 3)
            .or_else(|| (self.m_bed_printable_area.points.len() >= 3).then_some(&self.m_bed_printable_area))
    }

    /// GCodeWriter.cpp:264-284: true if a full spiral-lift circle (center in bed coordinates, mm) fits inside the active
    /// printable area.
    fn spiral_lift_fits_printable_area(&self, center: Vec2d, radius: f64) -> bool {
        let Some(area) = self.active_printable_area() else {
            return true; // Boundary unknown: don't restrict (preserve previous behavior).
        };
        let c = Point::new((center.x / scaling_factor()) as Coord, (center.y / scaling_factor()) as Coord);
        let r_scaled = radius / scaling_factor();
        let r2 = r_scaled * r_scaled;

        // The spiral traces a full circle of `radius` around `center`, so the center must lie
        // inside the printable area and every edge must be at least `radius` away from it.
        if !area.contains(&c) {
            return false;
        }
        let pts = &area.points;
        !(0..pts.len()).any(|i| Line::distance_to_squared(c, pts[i], pts[(i + 1) % pts.len()]) < r2)
    }

    /// GCodeWriter.cpp:286-304
    pub fn set_extruders(&mut self, mut extruder_ids: Vec<u32>) {
        extruder_ids.sort_unstable();
        // Reset current extruder ID and clear pointers to prevent dangling pointers when extruders are recreated.
        self.m_curr_extruder_id = None;
        self.m_cached_extruder_idx = 0;
        self.m_curr_filament_extruder.fill(None);
        let share_extruder = self.config.boolean("single_extruder_multi_material");
        self.m_extruders =
            extruder_ids.iter().map(|&id| Extruder::new(id, self.config.clone(), share_extruder, self.m_shared_extrusion.clone())).collect();

        // we enable support for multiple extruder if any extruder greater than 0 is used
        // (even if prints only uses that one) since we need to output Tx commands
        // first extruder has index 0
        self.multiple_extruders = extruder_ids.last().is_some_and(|&id| id > 0);
    }

    /// `config.filament_map.values = ...` of `GCode::update_layer_related_config` (GCode.cpp:10948-10950): the extruders
    /// read the maps through the configuration of the writer.
    pub fn set_filament_maps(&mut self, filament_map: Vec<i32>, filament_volume_map: Vec<i32>, filament_nozzle_map: Vec<i32>) {
        let maps = [("filament_map", filament_map), ("filament_volume_map", filament_volume_map), ("filament_nozzle_map", filament_nozzle_map)];
        if maps.iter().all(|(key, map)| self.config.option(key).is_some() && self.config.ints(key) == map.as_slice()) {
            return;
        }
        let config = Arc::make_mut(&mut self.config);
        for (key, map) in maps {
            config.set_key_value(key, Box::new(ConfigOptionInts::from_values(map)));
        }
        for extruder in &mut self.m_extruders {
            extruder.set_config(self.config.clone());
        }
    }

    /// `writer().config.apply(_cfg)` of the retraction tower (GCode.cpp:6848-6852): the extruders read the length through the
    /// configuration of the writer.
    pub(crate) fn set_retraction_length(&mut self, length: f64) {
        let config = Arc::make_mut(&mut self.config);
        config.set_key_value("retraction_length", Box::new(ConfigOptionFloats::from_values(vec![length])));
        for extruder in &mut self.m_extruders {
            extruder.set_config(self.config.clone());
        }
    }

    pub fn extruders(&self) -> &[Extruder] {
        &self.m_extruders
    }

    pub fn extruders_mut(&mut self) -> &mut [Extruder] {
        &mut self.m_extruders
    }

    /// GCodeWriter.hpp:37-43
    pub fn extruder_ids(&self) -> Vec<u32> {
        self.m_extruders.iter().map(Extruder::id).collect()
    }

    /// GCodeWriter.cpp:59-85
    pub fn preamble(&mut self) -> String {
        let mut gcode = String::new();
        if !self.flavor_is(GCodeFlavor::GcfMakerWare) {
            gcode.push_str("G90\n");
            gcode.push_str("G21\n");
        }
        if matches!(
            self.flavor,
            GCodeFlavor::GcfRepRapSprinter
                | GCodeFlavor::GcfRepRapFirmware
                | GCodeFlavor::GcfMarlinLegacy
                | GCodeFlavor::GcfMarlinFirmware
                | GCodeFlavor::GcfTeacup
                | GCodeFlavor::GcfRepetier
                | GCodeFlavor::GcfSmoothie
                | GCodeFlavor::GcfKlipper
        ) {
            if self.config.boolean("use_relative_e_distances") {
                gcode.push_str("M83 ; use relative distances for extrusion\n");
            } else {
                gcode.push_str("M82 ; use absolute distances for extrusion\n");
            }
            gcode.push_str(&self.reset_e(true));
        }
        gcode
    }

    /// GCodeWriter.cpp:87-93
    pub fn postamble(&self) -> String {
        if self.flavor_is(GCodeFlavor::GcfMachinekit) {
            "M2 ; end of program\n".to_string()
        } else {
            String::new()
        }
    }

    /// GCodeWriter.cpp:95-135 `static std::string set_temperature(temperature, flavor, wait, tool, comment)`
    pub fn set_temperature_flavor(temperature: u32, flavor: GCodeFlavor, wait: bool, tool: i32, comment: &str) -> String {
        if wait && matches!(flavor, GCodeFlavor::GcfMakerWare | GCodeFlavor::GcfSailfish) {
            return String::new();
        }
        let rep_rap = flavor == GCodeFlavor::GcfRepRapFirmware;
        let (code, default_comment) = if wait && flavor != GCodeFlavor::GcfTeacup && !rep_rap {
            ("M109", "set nozzle temperature and wait for it to be reached")
        } else {
            // M104 is deprecated on RepRapFirmware
            (if rep_rap { "G10" } else { "M104" }, "set nozzle temperature")
        };
        let comment = if comment.is_empty() { default_comment } else { comment };

        let mut gcode = format!("{code} ");
        gcode.push(if matches!(flavor, GCodeFlavor::GcfMach3 | GCodeFlavor::GcfMachinekit) { 'P' } else { 'S' });
        let _ = write!(gcode, "{temperature}");
        if tool != -1 {
            let _ = write!(gcode, " {}{tool}", if rep_rap { 'P' } else { 'T' });
        }
        let _ = writeln!(gcode, " ; {comment}");

        if (flavor == GCodeFlavor::GcfTeacup || rep_rap) && wait {
            gcode.push_str("M116 ; wait for temperature to be reached\n");
        }
        gcode
    }

    /// GCodeWriter.cpp:137-143
    pub fn set_temperature(&self, temperature: u32, wait: bool, tool: i32) -> String {
        // set tool to -1 to make sure we won't emit T parameter for single extruder or SEMM
        let tool = if !self.multiple_extruders || self.m_single_extruder_multi_material {
            -1
        } else {
            // Every caller of this overload addresses filaments by LOGICAL id, but M104/M109
            // name a physical heater -- so translate at the one point they all pass through.
            imex_physical_heater_for(self.config.boolean("is_imex"), self.config.ints("physical_extruder_map"), tool)
        };
        Self::set_temperature_flavor(temperature, self.flavor, wait, tool, "")
    }

    /// GCodeWriter.cpp:146-168
    pub fn set_bed_temperature(&mut self, temperature: i32, wait: bool) -> String {
        if temperature == self.m_last_bed_temperature && (!wait || self.m_last_bed_temperature_reached) {
            return String::new();
        }
        self.m_last_bed_temperature = temperature;
        self.m_last_bed_temperature_reached = wait;
        if wait {
            format!("M190 S{temperature} ; set bed temperature and wait for it to be reached\n")
        } else {
            format!("M140 S{temperature} ; set bed temperature\n")
        }
    }

    /// GCodeWriter.cpp:170-191
    pub fn set_chamber_temperature(&self, temperature: i32, wait: bool) -> String {
        if !wait {
            return format!("M141 S{temperature};set chamber_temperature\n");
        }
        let auxiliary_fan = self.config.boolean("auxiliary_fan");
        let mut gcode = String::new();
        // Orca: should we let the M191 command to turn on the auxiliary fan?
        if auxiliary_fan {
            gcode.push_str("M106 P2 S255 \n");
        }
        let _ = writeln!(gcode, "M191 S{temperature} ;set chamber_temperature and wait for it to be reached");
        if auxiliary_fan {
            gcode.push_str("M106 P2 S0 \n");
        }
        gcode
    }

    /// GCodeWriter.hpp:51
    pub fn set_print_acceleration(&mut self, acceleration: u32) -> String {
        self.set_acceleration_internal(Acceleration::Print, acceleration)
    }

    /// GCodeWriter.hpp:52
    pub fn set_travel_acceleration(&mut self, acceleration: u32) -> String {
        self.set_acceleration_internal(Acceleration::Travel, acceleration)
    }

    /// GCodeWriter.cpp:432-434 `EXTRUDER_LIMIT(OPT)`: the limit of the extruder of the current filament, or the largest one
    /// while no filament is active.
    fn extruder_limit<T: Copy + Default + PartialOrd>(&self, opt: &[T]) -> T {
        match self.filament() {
            Some(filament) => opt.get(filament.extruder_id()).copied().unwrap_or_default(),
            None => opt.iter().copied().reduce(|a, b| if a < b { b } else { a }).unwrap_or_default(),
        }
    }

    /// GCodeWriter.cpp:491-497: Klipper's accel_to_decel limit for `acceleration`, sent as the legacy ACCEL_TO_DECEL and as
    /// the equivalent MINIMUM_CRUISE_RATIO = 1 - ACCEL_TO_DECEL / ACCEL that replaced it.
    pub fn append_klipper_accel_to_decel(gcode: &mut String, acceleration: u32, accel_to_decel_factor: f64) {
        gcode.push_str(" ACCEL_TO_DECEL=");
        gcode.push_str(&ostream_double(f64::from(acceleration) * accel_to_decel_factor / 100.0));
        gcode.push_str(" MINIMUM_CRUISE_RATIO=");
        gcode.push_str(&ostream_double(1.0 - accel_to_decel_factor / 100.0));
    }

    /// GCodeWriter.hpp:216-217
    pub fn invalidate_acceleration(&mut self) {
        self.m_last_acceleration = 0;
        self.m_last_travel_acceleration = 0;
    }

    pub fn invalidate_jerk(&mut self) {
        self.m_last_jerk = 0.0;
    }

    /// GCodeWriter.cpp:436-489
    fn set_acceleration_internal(&mut self, ty: Acceleration, mut acceleration: u32) -> String {
        // Clamp the acceleration to the allowed maximum.
        let limit = self.extruder_limit(match ty {
            Acceleration::Print => &self.m_max_acceleration,
            Acceleration::Travel => &self.m_max_travel_acceleration,
        });
        if limit > 0 && acceleration > limit {
            acceleration = limit;
        }

        // Are we setting travel acceleration for a flavour that supports separate travel and print acc?
        let separate_travel = ty == Acceleration::Travel && Self::supports_separate_travel_acceleration(self.flavor);

        let last_value = if separate_travel { &mut self.m_last_travel_acceleration } else { &mut self.m_last_acceleration };
        if acceleration == 0 || acceleration == *last_value {
            return String::new();
        }
        *last_value = acceleration;

        let mut gcode = match self.flavor {
            GCodeFlavor::GcfRepetier => format!("{}{acceleration} Y{acceleration}", if separate_travel { "M202 X" } else { "M201 X" }),
            GCodeFlavor::GcfRepRapFirmware | GCodeFlavor::GcfMarlinFirmware => {
                format!("{}{acceleration}", if separate_travel { "M204 T" } else { "M204 P" })
            }
            GCodeFlavor::GcfKlipper => {
                let mut gcode = format!("SET_VELOCITY_LIMIT ACCEL={acceleration}");
                if self.config.boolean("accel_to_decel_enable") {
                    Self::append_klipper_accel_to_decel(&mut gcode, acceleration, self.config.float("accel_to_decel_factor"));
                    if full_gcode_comment() {
                        gcode.push_str(" ; adjust ACCEL_TO_DECEL");
                    }
                }
                gcode
            }
            _ => format!("M204 S{acceleration}"),
        };
        if full_gcode_comment() {
            gcode.push_str(" ; adjust acceleration");
        }
        gcode.push('\n');
        gcode
    }

    /// `jerk` within what the X and the Y axis take, one after the other.
    fn clamp_jerk(&self, mut jerk: f64) -> f64 {
        for limit in [self.extruder_limit(&self.m_max_jerk_x), self.extruder_limit(&self.m_max_jerk_y)] {
            if limit > 0.0 && jerk > limit {
                jerk = limit;
            }
        }
        jerk
    }

    /// GCodeWriter.cpp:499-553
    pub fn set_jerk_xy(&mut self, jerk: f64) -> String {
        if jerk < 0.01 || is_approx(jerk, self.m_last_jerk) {
            return String::new();
        }
        self.m_last_jerk = jerk;

        let mut gcode = match self.flavor {
            GCodeFlavor::GcfKlipper => format!("SET_VELOCITY_LIMIT SQUARE_CORNER_VELOCITY={}", ostream_double(self.clamp_jerk(jerk))),
            // Repetier uses M207 for temporary Jerk and combines X/Y into a single 'X' parameter.
            GCodeFlavor::GcfRepetier => format!("M207 X{}", ostream_double(self.clamp_jerk(jerk))),
            _ => {
                // Clamp the axis jerk to the allowed maximum.
                let of_axis = |limits: &[f64]| {
                    let limit = self.extruder_limit(limits);
                    if limit > 0.0 && jerk > limit { limit } else { jerk }
                };
                format!("M205 X{} Y{}", ostream_double(of_axis(&self.m_max_jerk_x)), ostream_double(of_axis(&self.m_max_jerk_y)))
            }
        };
        if self.m_is_bbl_printers {
            let (z, e) = (self.extruder_limit(&self.m_max_jerk_z), self.extruder_limit(&self.m_max_jerk_e));
            let _ = write!(gcode, " Z{} E{}", format_g(z, 2), format_g(e, 2));
        }
        if full_gcode_comment() {
            gcode.push_str(" ; adjust jerk");
        }
        gcode.push('\n');
        gcode
    }

    /// GCodeWriter.cpp:555-601
    ///
    /// # Panics
    /// For a firmware other than Klipper, where the C++ throws.
    pub fn set_accel_and_jerk(&mut self, mut acceleration: u32, jerk: f64) -> String {
        // Only Klipper supports setting acceleration and jerk at the same time. Throw an error if we try to do this on other flavours.
        assert!(self.flavor_is(GCodeFlavor::GcfKlipper), "set_accel_and_jerk() is only supported by Klipper");

        // Clamp the acceleration to the allowed maximum.
        let limit = self.extruder_limit(&self.m_max_acceleration);
        if limit > 0 && acceleration > limit {
            acceleration = limit;
        }
        // Clamp the jerk to the allowed maximum.
        let jerk = self.clamp_jerk(jerk);

        let set_acceleration = acceleration != 0 && acceleration != self.m_last_acceleration;
        let set_jerk = jerk > 0.01 && !is_approx(jerk, self.m_last_jerk);
        if !set_acceleration && !set_jerk {
            return String::new();
        }

        let mut gcode = String::from("SET_VELOCITY_LIMIT");
        if set_acceleration {
            let _ = write!(gcode, " ACCEL={acceleration}");
            if self.config.boolean("accel_to_decel_enable") {
                Self::append_klipper_accel_to_decel(&mut gcode, acceleration, self.config.float("accel_to_decel_factor"));
            }
            self.m_last_acceleration = acceleration;
        }
        if set_jerk {
            let _ = write!(gcode, " SQUARE_CORNER_VELOCITY={}", ostream_double(jerk));
            self.m_last_jerk = jerk;
        }
        if full_gcode_comment() {
            gcode.push_str(" ; adjust VELOCITY_LIMIT(accel/jerk)");
        }
        gcode.push('\n');
        gcode
    }

    /// GCodeWriter.cpp:603-619
    pub fn set_junction_deviation(&self, junction_deviation: f64) -> String {
        let mut gcode = String::new();
        let limit = self.extruder_limit(&self.m_max_junction_deviation);
        if self.flavor_is(GCodeFlavor::GcfMarlinFirmware) && limit > 0.0 && junction_deviation > 0.0 {
            // Clamp the junction deviation to the allowed maximum.
            let value = if junction_deviation <= limit { junction_deviation } else { limit };
            let _ = write!(gcode, "M205 J{value:.3}");
            if full_gcode_comment() {
                gcode.push_str(" ; Junction Deviation");
            }
            gcode.push('\n');
        }
        gcode
    }

    /// GCodeWriter.cpp:621-664. `tool` is -1 for the callers that have none.
    pub fn set_pressure_advance(&self, pa: f64, tool: i32) -> String {
        if pa < 0.0 {
            return String::new();
        }
        let value = format_g(pa, 4);
        if self.m_is_bbl_printers {
            // SoftFever: set L1000 to use linear model
            return format!("M900 K{value} L1000 M10 ; Override pressure advance value\n");
        }
        match self.flavor {
            GCodeFlavor::GcfKlipper => {
                // Klipper routes PA by extruder name, not active tool.
                // Convention: first extruder is "extruder", subsequent are "extruder1", "extruder2", etc.
                let extruder = match tool {
                    1.. => format!(" EXTRUDER=extruder{tool}"),
                    0 => " EXTRUDER=extruder".to_string(),
                    _ => String::new(),
                };
                format!("SET_PRESSURE_ADVANCE ADVANCE={value}{extruder}; Override pressure advance value\n")
            }
            // RRF: M572 D<n> targets a specific extruder; callers with no tool index keep D0.
            GCodeFlavor::GcfRepRapFirmware => format!("M572 D{} S{value}; Override pressure advance value\n", tool.max(0)),
            // Repetier M233: X is quadratic (K), Y is linear (L).
            GCodeFlavor::GcfRepetier => format!("M233 X{value} Y{value} ; Override pressure advance value\n"),
            // Marlin 2.x supports T parameter for per-extruder LA
            GCodeFlavor::GcfMarlinFirmware if tool >= 0 => format!("M900 K{value} T{tool}; Override pressure advance value\n"),
            _ => format!("M900 K{value}; Override pressure advance value\n"),
        }
    }

    /// GCodeWriter.cpp:666-752: input shaping. `axis` is one of `X`, `Y`, `Z` and `A`, which is all.
    pub fn set_input_shaping(&self, mut axis: char, mut damp: f32, mut freq: f32, ty: &str) -> Result<String, String> {
        let mut ty = ty;
        let disable = ty == "Disable";
        if disable {
            freq = 0.0;
            damp = 0.0;
            axis = 'A';
            ty = "Default";
        } else if freq < 0.0 || !(0.0..=1.0).contains(&damp) || !matches!(axis, 'X' | 'Y' | 'Z' | 'A') {
            return Err(format!("Invalid input shaping parameters: axis={axis}, freq={freq:.6}, damp={damp:.6}"));
        }
        let mut params = String::new();
        let command = match self.flavor {
            GCodeFlavor::GcfKlipper => {
                if !ty.is_empty() && ty != "Default" {
                    let _ = write!(params, " SHAPER_TYPE={ty}");
                }
                if axis != 'A' {
                    if freq > 0.0 {
                        let _ = write!(params, " SHAPER_FREQ_{axis}={freq:.2}");
                    }
                    if damp > 0.0 {
                        let _ = write!(params, " DAMPING_RATIO_{axis}={damp:.3}");
                    }
                } else {
                    if freq > 0.0 || disable {
                        let _ = write!(params, " SHAPER_FREQ_X={freq:.2} SHAPER_FREQ_Y={freq:.2}");
                    }
                    if damp > 0.0 || disable {
                        let _ = write!(params, " DAMPING_RATIO_X={damp:.3} DAMPING_RATIO_Y={damp:.3}");
                    }
                }
                "SET_INPUT_SHAPER"
            }
            GCodeFlavor::GcfRepRapFirmware => {
                if !ty.is_empty() && ty != "Default" && ty != "DAA" {
                    let _ = write!(params, " P\"{ty}\"");
                }
                if freq > 0.0 || disable {
                    let _ = write!(params, " F{freq:.2}");
                }
                if damp > 0.0 || disable {
                    let _ = write!(params, " S{damp:.3}");
                }
                "M593"
            }
            GCodeFlavor::GcfMarlinFirmware => {
                if axis != 'A' {
                    let _ = write!(params, " {axis}");
                }
                if freq > 0.0 || disable {
                    let _ = write!(params, " F{freq:.2}");
                }
                if damp > 0.0 || disable {
                    let _ = write!(params, " D{damp:.3}");
                }
                "M593"
            }
            GCodeFlavor::GcfMarlinLegacy => {
                return Err("Input shaping is not supported by Marlin < 2.1.2.\nCheck your firmware version and update your G-code flavor to \u{b4}Marlin 2\u{b4}.".to_string());
            }
            _ => return Err("Input shaping is only supported by Klipper, RepRapFirmware and Marlin 2.".to_string()),
        };
        if params.is_empty() {
            return Ok(String::new());
        }
        let comment = if full_gcode_comment() { " ; Override input shaping" } else { "" };
        Ok(format!("{command}{params}{comment}\n"))
    }

    /// GCodeWriter.cpp:755-782
    pub fn reset_e(&mut self, force: bool) -> String {
        if matches!(self.flavor, GCodeFlavor::GcfMach3 | GCodeFlavor::GcfMakerWare | GCodeFlavor::GcfSailfish) {
            return String::new();
        }
        if let Some(extruder) = self.filament_mut() {
            if is_zero(extruder.e()) && !force {
                return String::new();
            }
            extruder.reset_e();
        }
        if self.config.boolean("use_relative_e_distances") {
            return String::new();
        }
        let mut gcode = String::from("G92 E0");
        if full_gcode_comment() {
            gcode.push_str(" ; reset extrusion distance");
        }
        gcode.push('\n');
        gcode
    }

    /// GCodeWriter.cpp:784-806
    pub fn enable_power_loss_recovery(&self, mode: PowerLossRecoveryMode) -> String {
        if mode == PowerLossRecoveryMode::PrinterConfiguration {
            return String::new();
        }
        let enable = i32::from(mode == PowerLossRecoveryMode::Enable);
        let mut gcode = if self.m_is_bbl_printers {
            format!("M1003 S{enable}")
        } else if self.flavor_is(GCodeFlavor::GcfMarlinFirmware) {
            format!("M413 S{enable}")
        } else {
            return String::new();
        };
        if full_gcode_comment() {
            gcode.push_str(" ; set Power-loss Recovery");
        }
        gcode.push('\n');
        gcode
    }

    /// GCodeWriter.cpp:808-827
    pub fn update_progress(&self, num: u32, tot: u32, allow_100: bool) -> String {
        if !matches!(self.flavor, GCodeFlavor::GcfMakerWare | GCodeFlavor::GcfSailfish) || self.config.boolean("disable_m73") {
            return String::new();
        }
        let mut percent = (100.0 * f64::from(num) / f64::from(tot) + 0.5).floor() as u32;
        if !allow_100 {
            percent = percent.min(99);
        }
        let mut gcode = format!("M73 P{percent}");
        if full_gcode_comment() {
            gcode.push_str(" ; update progress");
        }
        gcode.push('\n');
        gcode
    }

    /// GCodeWriter.cpp:829-837
    pub fn toolchange_prefix(&self) -> String {
        if self.config.boolean("manual_filament_change") {
            // The tag is the same for the printers of Bambu Lab.
            return format!(";{}T", reserved_tag(ETags::ManualToolChange, false));
        }
        match self.flavor {
            GCodeFlavor::GcfMakerWare => "M135 T",
            GCodeFlavor::GcfSailfish => "M108 T",
            _ => "T",
        }
        .to_string()
    }

    /// GCodeWriter.cpp:1666-1669: return false if this extruder was already selected
    pub fn need_toolchange(&self, filament_id: u32) -> bool {
        self.filament().is_none_or(|e| e.id() != filament_id)
    }

    /// `lower_bound_by_predicate(m_filament_extruders, id < filament_id)`
    fn lower_bound(&self, filament_id: u32) -> usize {
        self.m_extruders.partition_point(|e| e.id() < filament_id)
    }

    fn select(&mut self, filament_id: u32) {
        // The C++ only asserts that it has this number, and goes on with the next higher one.
        let it = self.lower_bound(filament_id);
        assert!(it < self.m_extruders.len(), "GCodeWriter: no filament {filament_id}");
        let extruder_id = self.m_extruders[it].extruder_id();
        self.m_curr_extruder_id = Some(extruder_id);
        self.m_curr_filament_extruder[extruder_id] = Some(it);
        self.m_cached_extruder_idx = get_extruder_index(&self.config, filament_id);
    }

    /// GCodeWriter.cpp:1644-1652
    pub fn set_extruder(&mut self, filament_id: u32) -> String {
        if !self.need_toolchange(filament_id) {
            return String::new();
        }
        // Writer-only context (calibration paths) has no nozzle grouping; the
        // filament's own extruder id is the correct degenerate nozzle value.
        let extruder_id = self.m_extruders[self.lower_bound(filament_id)].extruder_id();
        self.toolchange(filament_id, extruder_id as i32)
    }

    /// GCodeWriter.cpp:1654-1664
    pub fn init_extruder(&mut self, filament_id: u32) {
        if self.m_curr_extruder_id.is_none() && filament_id != u32::MAX {
            self.select(filament_id);
        }
    }

    /// GCodeWriter.cpp:839-868
    pub fn toolchange(&mut self, filament_id: u32, nozzle_id: i32) -> String {
        // set the new extruder
        self.select(filament_id);

        // return the toolchange command
        // if we are running a single-extruder setup, just set the extruder and return nothing
        let mut gcode = String::new();
        // Orca: also emit for non-BBL single-extruder multi-filament setups (MMU-style).
        if self.multiple_extruders || (self.config.floats("filament_diameter").len() > 1 && !self.is_bbl_printers()) {
            // Orca: manual filament change keeps its tag line even on BBL machines, so the
            // M1020 form must not shadow it.
            if self.m_is_bbl_printers && !self.config.boolean("manual_filament_change") {
                let _ = write!(gcode, "M1020 S{filament_id} H{nozzle_id}");
            } else {
                let _ = write!(gcode, "{}{filament_id}", self.toolchange_prefix());
            }
            if full_gcode_comment() {
                gcode.push_str(" ; change extruder");
            }
            gcode.push('\n');
            gcode.push_str(&self.reset_e(true));
        }
        gcode
    }

    /// GCodeWriter.cpp:870-888: current parked-retract length of the filament's extruder, share-aware. Unknown filament ids
    /// give 0.
    pub fn get_extruder_retracted_length(&self, filament_id: i32) -> f64 {
        match self.m_extruders.iter().find(|e| e.id() as i32 == filament_id) {
            None => 0.0,
            Some(extruder) if extruder.is_share_extruder() => extruder.get_share_retracted_length(),
            Some(extruder) => extruder.get_single_retracted_length(),
        }
    }

    /// GCodeWriter.cpp:890-909
    pub fn set_speed(&mut self, f: f64, comment: &str, cooling_marker: &str) -> String {
        self.m_current_speed = f;
        let mut w = GCodeFormatter::g1(self.m_high_precision_gcode);
        w.emit_f(f);
        w.emit_comment(full_gcode_comment(), comment);
        w.emit_string(cooling_marker);
        w.string()
    }

    /// GCodeWriter.hpp:72: in mm/minute
    pub fn get_current_speed(&self) -> f64 {
        self.m_current_speed
    }

    fn travel_speed(&self) -> f64 {
        self.config.float_at("travel_speed", self.m_cached_extruder_idx)
    }

    fn initial_layer_travel_speed(&self) -> f64 {
        self.config.get_abs_value_at("initial_layer_travel_speed", self.m_cached_extruder_idx).unwrap_or_else(|e| panic!("{e}"))
    }

    fn travel_speed_at(&self, point_logical: Vec3d) -> f64 {
        if self.point_on_first_layer(point_logical) {
            self.initial_layer_travel_speed()
        } else {
            self.travel_speed()
        }
    }

    /// GCodeWriter.cpp:911-935
    pub fn travel_to_xy(&mut self, point: Vec2d, comment: &str) -> String {
        self.m_pos.x = point.x;
        self.m_pos.y = point.y;
        self.set_current_position_clear(true);
        // take plate offset into consider
        let point_on_plate = Vec3d::new(point.x - self.m_x_offset, point.y - self.m_y_offset, self.m_pos.z);

        let mut w = GCodeFormatter::g1(self.high_precision());
        if self.has_axis_remap() {
            // Axis remap may couple XY with Z; emit full XYZ in machine coordinates.
            w.emit_xyz(self.apply_axis_remap(point_on_plate));
        } else {
            w.emit_xy(Vec2d::new(point_on_plate.x, point_on_plate.y));
        }
        w.emit_f(self.travel_speed_at(point_on_plate) * 60.0);
        w.emit_comment(full_gcode_comment(), comment);
        w.string()
    }

    /// What z_hop the current filament asks for at the current height: the filament's column, as a filament can override the
    /// printer's lift limits.
    fn target_lift(&self) -> f64 {
        let config_index = self.current().config_index() as usize;
        let above = self.config.float_at("retract_lift_above", config_index);
        let below = self.config.float_at("retract_lift_below", config_index);
        if self.m_pos.z >= above && (self.m_pos.z <= below || below == 0.0) {
            self.config.float_at("z_hop", config_index)
        } else {
            0.0
        }
    }

    /// GCodeWriter.cpp:937-975: record a lift request, do the lift in the next travel.
    ///
    /// If this method is called more than once before calling unlift(), it will not perform subsequent lifts, even if Z was
    /// raised manually (i.e. with travel_to_z()) and thus _lifted was reduced.
    pub fn lazy_lift(&mut self, mut lift_type: LiftType, spiral_vase: bool) -> String {
        if self.m_force_normal_lift {
            lift_type = LiftType::NormalLift;
        }
        // check whether the above/below conditions are met
        let target_lift = self.target_lift();
        if self.m_lifted == 0.0 && self.m_to_lift == 0.0 && target_lift > 0.0 {
            if spiral_vase {
                if self.must_skip_lift_now() {
                    // Record no lift, so a later unlift() does not descend from a
                    // height that was never commanded.
                    return String::new();
                }
                self.m_lifted = target_lift;
                return self.travel_to_z_internal(self.m_pos.z + target_lift, "lift Z");
            }
            self.m_to_lift = target_lift;
            self.m_to_lift_type = lift_type;
        }
        String::new()
    }

    /// GCodeWriter.cpp:977-1026: immediately execute an undelayed lift move with a spiral lift pattern
    /// designed specifically for subsequent gcode injection (e.g. timelapse)
    pub fn eager_lift(&mut self, ty: LiftType) -> String {
        let effective_type = if self.m_force_normal_lift { LiftType::NormalLift } else { ty };
        let mut lift_move = String::new();
        let mut target_lift = self.target_lift();

        // BBS: spiral lift only safe with known position
        if effective_type == LiftType::SpiralLift && self.is_current_position_clear() {
            let radius = target_lift / (2.0 * PI * self.current().travel_slope().atan());
            // static spiral alignment when no move in x,y plane.
            // spiral centra is a radius distance to the right (y=0)
            let ij_offset = Vec2d::new(radius, 0.0);
            // Orca: keep the spiral inside the active extruder's printable area, otherwise
            // fall back to a normal lift to avoid colliding with the print boundary.
            let spiral_center = Vec2d::new(self.m_pos.x - self.m_x_offset + ij_offset.x, self.m_pos.y - self.m_y_offset + ij_offset.y);
            if target_lift > 0.0 && self.spiral_lift_fits_printable_area(spiral_center, radius) {
                lift_move = self.spiral_travel_to_z(self.m_pos.z + target_lift, ij_offset, "spiral lift Z");
            } else if target_lift > 0.0 {
                lift_move = self.travel_to_z_internal(self.m_pos.z + target_lift, "normal lift Z");
            }
        }
        // BBS: if position is unknown use normal lift
        else if target_lift > 0.0 {
            if self.must_skip_lift_now() {
                // Skipped, not deferred: leave m_lifted at zero below so unlift()
                // does not descend from a height that was never commanded.
                target_lift = 0.0;
            } else {
                lift_move = self.travel_to_z_internal(self.m_pos.z + target_lift, "normal lift Z");
            }
        }
        self.m_lifted = target_lift;
        self.m_to_lift = 0.0;
        lift_move
    }

    /// GCodeWriter.cpp:1028-1169
    ///
    /// If target Z is lower than current Z but higher than nominal Z we don't perform the Z move but we only move in the XY
    /// plane and adjust the nominal Z by reducing the lift amount that will be used for unlift.
    pub fn travel_to_xyz(&mut self, point: Vec3d, comment: &str, force_z: bool) -> String {
        let comments = full_gcode_comment();
        let z_precision = self.m_high_precision_gcode;
        let mut dest_point = point;
        let travel_speed = self.travel_speed_at(Vec3d::new(point.x - self.m_x_offset, point.y - self.m_y_offset, point.z));
        // The historical path deliberately emits the raw configured speed in the final branch below, ignoring travel_speed.
        let final_travel_speed = if self.uses_pointwise_travel_speed() { travel_speed } else { self.travel_speed() };
        // a z_hop need to be handle when travel
        if self.m_to_lift.abs() > EPSILON {
            // don't need to do real lift if the current position is absolutely same with target.
            // This ususally happens when the last extrusion line is short and the end of wipe position
            // is same with the traget point by chance.
            let pos = self.m_pos;
            if (!self.is_current_position_clear() || pos.x != dest_point.x || pos.y != dest_point.y || pos.z != dest_point.z)
                && self.m_to_lift + self.m_pos.z > point.z
            {
                self.m_lifted = self.m_to_lift + self.m_pos.z - point.z;
                dest_point.z = self.m_to_lift + self.m_pos.z;
            }
            self.m_to_lift = 0.0;

            let mut slop_move = String::new();
            // minus plate offset
            let source = Vec3d::new(self.m_pos.x - self.m_x_offset, self.m_pos.y - self.m_y_offset, self.m_pos.z);
            let target = Vec3d::new(dest_point.x - self.m_x_offset, dest_point.y - self.m_y_offset, dest_point.z);
            let delta = Vec3d::new(target.x - source.x, target.y - source.y, target.z - source.z);
            let delta_no_z_squared_norm = delta.x * delta.x + delta.y * delta.y;
            let delta_no_z_norm = delta_no_z_squared_norm.sqrt();
            // `delta_no_z.normalized()` (Eigen)
            let normalized = || Vec2d::new(delta.x / delta_no_z_norm, delta.y / delta_no_z_norm);
            // don'need slope travel because we don't know where is the source position the first time
            // Also don't need to do slope move or spiral lift if x-y distance is absolute zero
            if delta.z > 0.0 && delta_no_z_norm != 0.0 {
                if self.m_to_lift_type == LiftType::SpiralLift && self.is_current_position_clear() {
                    // SpiralLift
                    let radius = delta.z / (2.0 * PI * self.current().travel_slope().atan());
                    let direction = normalized();
                    let ij_offset = Vec2d::new(radius * direction.x, radius * direction.y);
                    let ij_offset = Vec2d::new(-ij_offset.y, ij_offset.x);
                    // Orca: only perform the spiral lift if its full circle stays inside the
                    // printable area of the active extruder, otherwise fall back to a normal
                    // lift to avoid colliding with the print boundary.
                    let spiral_center = Vec2d::new(source.x + ij_offset.x, source.y + ij_offset.y);
                    slop_move = if self.spiral_lift_fits_printable_area(spiral_center, radius) {
                        self.spiral_travel_to_z(target.z, ij_offset, "spiral lift Z")
                    } else {
                        self.travel_to_z_internal(target.z, "normal lift Z")
                    };
                } else if self.m_to_lift_type == LiftType::SlopeLift
                    && self.is_current_position_clear()
                    && delta.z.atan2(delta_no_z_norm) < self.current().travel_slope()
                {
                    // SlopeLift: check whether we can make a travel like
                    //   _____
                    //  /       to make the z list early to avoid to hit some warping place when travel is long.
                    let direction = normalized();
                    let slope = self.current().travel_slope().tan();
                    let temp = Vec2d::new(direction.x * delta.z / slope, direction.y * delta.z / slope);
                    let slope_top_point = Vec3d::new(temp.x + source.x, temp.y + source.y, delta.z + source.z);
                    let mut w0 = GCodeFormatter::g1(z_precision);
                    w0.emit_xyz(self.apply_axis_remap(slope_top_point));
                    w0.emit_f(travel_speed * 60.0);
                    w0.emit_comment(comments, comment);
                    slop_move = w0.string();
                } else if self.m_to_lift_type == LiftType::NormalLift && !self.must_skip_lift_now() {
                    // Only lift in place when the current position is known, for a mapping
                    // that makes _travel_to_z re-emit logical X/Y.
                    slop_move = self.travel_to_z_internal(target.z, "normal lift Z");
                }
            }

            let mut w0 = GCodeFormatter::g1(z_precision);
            let xy_z_move = if self.has_axis_remap() || self.is_current_position_clear() {
                // Remap may couple XY with Z; emit full XYZ in machine coordinates.
                w0.emit_xyz(self.apply_axis_remap(target));
                w0.emit_f(travel_speed * 60.0);
                w0.emit_comment(comments, comment);
                w0.string()
            } else {
                w0.emit_xy(Vec2d::new(target.x, target.y));
                w0.emit_f(travel_speed * 60.0);
                w0.emit_comment(comments, comment);
                w0.string() + &self.travel_to_z_internal(target.z, comment)
            };
            self.m_pos = dest_point;
            self.set_current_position_clear(true);
            return slop_move + &xy_z_move;
        } else if !force_z && !self.will_move_z(point.z) {
            let nominal_z = self.m_pos.z - self.m_lifted;
            self.m_lifted -= point.z - nominal_z;
            // In case that z_hop == layer_height we could end up with almost zero in_m_lifted
            // and a retract could be skipped
            if self.m_lifted.abs() < EPSILON {
                self.m_lifted = 0.0;
            }
            self.set_current_position_clear(true);
            return self.travel_to_xy(Vec2d::new(point.x, point.y), "");
        }
        // A lifted nozzle that has to end lower travels at the lifted height and descends at the
        // target, so it never sinks while crossing the print.
        let descend_after_xy = self.m_lifted > EPSILON && point.z < self.m_pos.z - EPSILON && self.is_current_position_clear() && {
            let (dx, dy) = (point.x - self.m_pos.x, point.y - self.m_pos.y);
            (dx * dx + dy * dy).sqrt() > EPSILON
        };
        // In all the other cases, we move to the target Z and cancel the lift: in a single XYZ move,
        // or XY first and then Z after a filament change or when coming down from a lift.
        self.m_lifted = 0.0;

        // take plate offset into consider
        let point_on_plate = Vec3d::new(dest_point.x - self.m_x_offset, dest_point.y - self.m_y_offset, dest_point.z);
        let mut w = GCodeFormatter::g1(z_precision);
        let out_string = if (self.has_axis_remap() || self.is_current_position_clear()) && !descend_after_xy {
            w.emit_xyz(self.apply_axis_remap(point_on_plate));
            w.emit_f(final_travel_speed * 60.0);
            w.emit_comment(comments, comment);
            w.string()
        } else {
            // force to move xy first then z after filament change, or when coming down from a lift
            if self.has_axis_remap() {
                w.emit_xyz(self.apply_axis_remap(Vec3d::new(point_on_plate.x, point_on_plate.y, self.m_pos.z)));
            } else {
                w.emit_xy(Vec2d::new(point_on_plate.x, point_on_plate.y));
            }
            w.emit_f(final_travel_speed * 60.0);
            w.emit_comment(comments, comment);
            // The Z move happens at the target, so it is emitted and timed from there.
            self.m_pos = Vec3d::new(dest_point.x, dest_point.y, self.m_pos.z);
            w.string() + &self.travel_to_z_internal(point_on_plate.z, comment)
        };
        self.m_pos = dest_point;
        self.set_current_position_clear(true);
        out_string
    }

    /// GCodeWriter.cpp:1171-1182: physical Z range which travel_to_xyz() will emit without mutating writer state.
    /// This includes an existing lift or a pending lazy lift.
    pub fn planned_travel_z(&self, point: Vec3d, force_z: bool) -> (f64, f64) {
        let pos = self.m_pos;
        let mut destination_z = point.z;
        if self.m_to_lift.abs() > EPSILON {
            if (!self.is_current_position_clear() || pos.x != point.x || pos.y != point.y || pos.z != point.z) && self.m_to_lift + pos.z > point.z {
                destination_z = self.m_to_lift + pos.z;
            }
        } else if !force_z && !self.will_move_z(point.z) {
            destination_z = pos.z;
        }
        (pos.z, destination_z)
    }

    /// GCodeWriter.cpp:1184-1203
    pub fn travel_to_z(&mut self, z: f64, comment: &str, force: bool) -> String {
        // If target Z is lower than current Z but higher than nominal Z we don't perform the move but we only adjust the
        // nominal Z by reducing the lift amount that will be used for unlift.
        if !force && !self.will_move_z(z) {
            let nominal_z = self.m_pos.z - self.m_lifted;
            self.m_lifted -= z - nominal_z;
            if self.m_lifted.abs() < EPSILON {
                self.m_lifted = 0.0;
            }
            return String::new();
        }
        // In all the other cases, we perform an actual Z move and cancel the lift.
        self.m_lifted = 0.0;
        self.travel_to_z_internal(z, comment)
    }

    /// GCodeWriter.cpp:1205-1230 `_travel_to_z`
    fn travel_to_z_internal(&mut self, z: f64, comment: &str) -> String {
        self.m_pos.z = z;
        let logical = Vec3d::new(self.m_pos.x - self.m_x_offset, self.m_pos.y - self.m_y_offset, z);
        let mut speed = self.config.float_at("travel_speed_z", self.m_cached_extruder_idx);
        if speed == 0.0 {
            speed = self.travel_speed_at(logical);
        }
        let mut w = GCodeFormatter::g1(self.m_high_precision_gcode);
        if self.has_axis_remap() {
            // Remap may couple Z with other axes; emit full XYZ.
            w.emit_xyz(self.apply_axis_remap(logical));
        } else {
            w.emit_z(z);
        }
        w.emit_f(speed * 60.0);
        w.emit_comment(full_gcode_comment(), comment);
        w.string()
    }

    /// GCodeWriter.cpp:1232-1311 `_spiral_travel_to_z`
    fn spiral_travel_to_z(&mut self, z: f64, ij_offset: Vec2d, comment: &str) -> String {
        // A circular XY arc / spiral lift cannot be correctly axis-remapped by
        // transforming only its endpoint: when an axis remap is active, fall back to a
        // plain linear lift instead of emitting a possibly-wrong spiral/arc.
        if self.has_axis_remap() {
            return self.travel_to_z_internal(z, comment);
        }
        let high_precision = self.m_high_precision_gcode;
        let mut speed = self.config.float_at("travel_speed_z", self.m_cached_extruder_idx);
        if speed == 0.0 {
            speed = if self.m_is_first_layer { self.initial_layer_travel_speed() } else { self.travel_speed() };
        }

        let mut output;
        if self.config.int("enable_arc_fitting") == ArcFittingMode::Disabled as i32 {
            // Orca: if arc fitting is disabled, approximate the arc with small linear segments
            let z_start = self.m_pos.z; // starting Z height

            let px = self.m_pos.x - self.m_x_offset; // take plate offset into consideration
            let py = self.m_pos.y - self.m_y_offset; // take plate offset into consideration
            let cx = px + ij_offset.x; // center x
            let cy = py + ij_offset.y; // center y
            let radius = (ij_offset.x * ij_offset.x + ij_offset.y * ij_offset.y).sqrt(); // radius

            // Number of linear segments approximating the circle, chosen so that a chord never deviates
            // from the true arc by more than the slicing resolution. A resolution of 0 means "no
            // simplification", which has no finite segment count, so it takes the upper bound.
            const MIN_SEGMENTS: usize = 8; // keep a small spiral visibly round
            const MAX_SEGMENTS: usize = 128; // bound the emitted G-code
            let segments = if self.m_resolution > 0.0 {
                arc_discretization_steps(radius, 2.0 * PI, self.m_resolution).clamp(MIN_SEGMENTS, MAX_SEGMENTS)
            } else {
                MAX_SEGMENTS
            };

            let a0 = (py - cy).atan2(px - cx); // start angle
            let emit_point = |point: Vec3d, output: &mut String| {
                let mut w = GCodeFormatter::g1(high_precision);
                w.emit_xyz(point);
                output.push_str(&w.string());
            };

            // set feedrate
            let mut w = GCodeFormatter::g1(high_precision);
            w.emit_f(speed * 60.0);
            w.emit_comment(full_gcode_comment(), comment);
            output = w.string();

            // approximate the arc with small linear segments (without the last point which is added later to ensure exactness)
            for i in 1..segments {
                let t = i as f64 / segments as f64; // parametric position along arc
                let a = (2.0 * PI).mul_add(t, a0); // CCW arc param, full circle
                let (sin, cos) = libslic3r::clipper::sin_cos(a);
                emit_point(
                    Vec3d::new(radius.mul_add(cos, cx), radius.mul_add(sin, cy), (z - z_start).mul_add(t, z_start)),
                    &mut output,
                );
            }
            emit_point(Vec3d::new(px, py, z), &mut output); // final point to ensure exactness
        } else {
            // Orca: if arc fitting is enabled emit a G2/G3 command for the spiral lift
            output = String::from(if full_gcode_comment() { "G17 ; XY plane for arc\n" } else { "G17\n" });
            let mut w = GCodeFormatter::g2_g3(true, high_precision);
            w.emit_z(z);
            w.emit_ij(ij_offset);
            w.emit_string(" P1 ");
            w.emit_f(speed * 60.0);
            w.emit_comment(full_gcode_comment(), comment);
            output.push_str(&w.string());
        }

        self.m_pos.z = z;
        output
    }

    /// GCodeWriter.cpp:1313-1329
    pub fn will_move_z(&self, z: f64) -> bool {
        // If target Z is lower than current Z but higher than nominal Z we don't perform an actual Z move.
        if self.m_lifted > 0.0 {
            let nominal_z = self.m_pos.z - self.m_lifted;
            if z >= nominal_z && z <= self.m_pos.z {
                return false;
            }
        } else if (self.m_pos.z - z).abs() < EPSILON {
            // Dont move z if it is the same as target z
            return false;
        }
        true
    }

    /// GCodeWriter.cpp:1331-1366
    pub fn extrude_to_xy(&mut self, point: Vec2d, d_e: f64, comment: &str, mut force_no_extrusion: bool) -> String {
        self.m_pos.x = point.x;
        self.m_pos.y = point.y;
        if d_e.abs() <= f64::EPSILON {
            force_no_extrusion = true;
        }
        if !force_no_extrusion {
            self.current_mut().extrude(d_e);
        }

        // take plate offset into consider
        let point_on_plate = Vec2d::new(point.x - self.m_x_offset, point.y - self.m_y_offset);
        let high_precision = self.high_precision();
        let mut w = GCodeFormatter::g1(high_precision);
        if self.has_axis_remap() {
            w.emit_xyz(self.apply_axis_remap(Vec3d::new(point_on_plate.x, point_on_plate.y, self.m_pos.z)));
        } else {
            w.emit_xy(point_on_plate);
        }
        if !force_no_extrusion {
            w.emit_e(self.current_mut().e_to_emit(high_precision, 0.0));
        }
        w.emit_comment(full_gcode_comment(), comment);
        w.string()
    }

    /// GCodeWriter.cpp:1368-1406: approximate an arc with linear extrusions, for machine mappings that cannot express a
    /// G2/G3. center_offset is I/J: the centre relative to the CURRENT position, which is why this must run before m_pos is
    /// updated.
    fn extrude_arc_as_polyline(&mut self, point: Vec2d, center_offset: Vec2d, d_e: f64, is_ccw: bool, comment: &str, force_no_extrusion: bool) -> String {
        let start = Vec2d::new(self.m_pos.x, self.m_pos.y);
        let centre = Vec2d::new(start.x + center_offset.x, start.y + center_offset.y);
        let (rx, ry) = (start.x - centre.x, start.y - centre.y);
        let r = (rx * rx + ry * ry).sqrt();
        if r < EPSILON {
            // Degenerate: no arc to speak of, so a single move is exact.
            return self.extrude_to_xy(point, d_e, comment, force_no_extrusion);
        }

        let a0 = (start.y - centre.y).atan2(start.x - centre.x);
        let a1 = (point.y - centre.y).atan2(point.x - centre.x);
        let mut sweep = a1 - a0;
        if is_ccw {
            while sweep <= 0.0 {
                sweep += 2.0 * PI;
            }
        } else {
            while sweep >= 0.0 {
                sweep -= 2.0 * PI;
            }
        }

        // Segment count from a chord-deviation bound: r*(1-cos(dtheta/2)) <= tol.
        let tol = 0.005; // mm
        let dmax = if tol >= r { PI } else { 2.0 * (1.0 - tol / r).acos() };
        let n = ((sweep.abs() / dmax.max(EPSILON)).ceil() as i32).max(2);

        let mut out = String::new();
        for i in 1..=n {
            let a = sweep.mul_add(f64::from(i) / f64::from(n), a0);
            let (sin, cos) = libslic3r::clipper::sin_cos(a);
            let p = if i == n { point } else { Vec2d::new(r.mul_add(cos, centre.x), r.mul_add(sin, centre.y)) };
            out.push_str(&self.extrude_to_xy(p, d_e / f64::from(n), if i == n { comment } else { "" }, force_no_extrusion));
        }
        out
    }

    /// GCodeWriter.cpp:1408-1459: generate G2 or G3 extrude which moves by arc.
    /// point is end point which means X and Y axis, center_offset is I and J axis
    pub fn extrude_arc_to_xy(&mut self, point: Vec2d, center_offset: Vec2d, d_e: f64, is_ccw: bool, comment: &str, force_no_extrusion: bool) -> String {
        // Arcs emit only X/Y/I/J, so a mapping that moves logical X or Y cannot be
        // expressed as a G2/G3. This check MUST precede every state mutation below.
        if !self.m_kinematics.supports_arc_moves() {
            return self.extrude_arc_as_polyline(point, center_offset, d_e, is_ccw, comment, force_no_extrusion);
        }
        self.m_pos.x = point.x;
        self.m_pos.y = point.y;
        if !force_no_extrusion {
            self.current_mut().extrude(d_e);
        }
        let point_on_plate = Vec2d::new(point.x - self.m_x_offset, point.y - self.m_y_offset);
        let high_precision = self.high_precision();
        let mut w = GCodeFormatter::g2_g3(is_ccw, high_precision);
        w.emit_xy(point_on_plate);
        w.emit_ij(center_offset);
        if !force_no_extrusion {
            w.emit_e(self.current_mut().e_to_emit(high_precision, 0.0));
        }
        w.emit_comment(full_gcode_comment(), comment);
        w.string()
    }

    /// GCodeWriter.cpp:1461-1505
    pub fn extrude_to_xyz(&mut self, point: Vec3d, d_e: f64, comment: &str, force_no_extrusion: bool) -> String {
        // Check if Z actually changes (at export precision) before emitting it.
        // ZAA sloped extrusions call this for every segment, but many consecutive
        // segments share the same quantized Z — emitting it every time is redundant.
        let high_precision = self.high_precision();
        let z_changed = GCodeFormatter::quantize_xyz(point.z, high_precision) != GCodeFormatter::quantize_xyz(self.m_pos.z, high_precision);

        self.m_pos = point;
        self.m_lifted = 0.0;
        if !force_no_extrusion {
            self.current_mut().extrude(d_e);
        }
        // take plate offset into consider
        let point_on_plate = Vec3d::new(point.x - self.m_x_offset, point.y - self.m_y_offset, point.z);
        let mut w = GCodeFormatter::g1(high_precision);
        if self.has_axis_remap() || z_changed {
            // An axis remap can make machine-Z depend on slicing X/Y, so always emit full XYZ whenever a remap is active.
            w.emit_xyz(self.apply_axis_remap(point_on_plate));
        } else {
            w.emit_xy(Vec2d::new(point_on_plate.x, point_on_plate.y));
        }
        if !force_no_extrusion {
            w.emit_e(self.current_mut().e_to_emit(high_precision, 0.0));
        }
        w.emit_comment(full_gcode_comment(), comment);
        w.string()
    }

    /// GCodeWriter.cpp:1507-1516
    pub fn retract(&mut self, before_wipe: bool, retract_length: f64) -> String {
        let extruder = self.current();
        let factor = if before_wipe { extruder.retract_before_wipe() } else { 1.0 };
        let length = if retract_length > EPSILON { retract_length } else { factor * extruder.retraction_length() };
        let restart_extra = factor * extruder.retract_restart_extra();
        self.retract_internal(length, restart_extra, "retract")
    }

    /// GCodeWriter.cpp:1518-1527
    pub fn retract_for_toolchange(&mut self, before_wipe: bool, retract_length: f64) -> String {
        let extruder = self.current();
        let factor = if before_wipe { extruder.retract_before_wipe() } else { 1.0 };
        let length = if retract_length > EPSILON { retract_length } else { factor * extruder.retract_length_toolchange() };
        let restart_extra = factor * extruder.retract_restart_extra_toolchange();
        self.retract_internal(length, restart_extra, "retract for toolchange")
    }

    /// GCodeWriter.cpp:1529-1557 `_retract`
    fn retract_internal(&mut self, mut length: f64, restart_extra: f64, comment: &str) -> String {
        // If firmware retraction is enabled, we use a fake value of 1 since we ignore the actual configured retract_length
        // which might be 0, in which case the retraction logic gets skipped.
        let use_firmware_retraction = self.config.boolean("use_firmware_retraction");
        if use_firmware_retraction {
            length = 1.0;
        }
        let mut gcode = String::new();
        let d_e = self.current_mut().retract(length, restart_extra);
        if !is_zero(d_e) {
            if use_firmware_retraction {
                gcode.push_str(if self.flavor_is(GCodeFlavor::GcfMachinekit) { "G22 ; retract\n" } else { "G10 ; retract\n" });
            } else {
                let high_precision = self.high_precision();
                let mut w = GCodeFormatter::g1(high_precision);
                w.emit_e(self.current_mut().e_to_emit(high_precision, 0.0));
                w.emit_f(f64::from(self.current().retract_speed()) * 60.0);
                w.emit_comment(full_gcode_comment(), comment);
                gcode = w.string();
            }
        }
        if self.flavor_is(GCodeFlavor::GcfMakerWare) {
            gcode.push_str("M103 ; extruder off\n");
        }
        gcode
    }

    /// GCodeWriter.cpp:1559-1589
    pub fn unretract(&mut self, extra_retract: f32) -> String {
        let mut gcode = String::new();
        if self.flavor_is(GCodeFlavor::GcfMakerWare) {
            gcode.push_str("M101 ; extruder on\n");
        }
        let d_e = self.current_mut().unretract();
        if !is_zero(d_e) {
            if self.config.boolean("use_firmware_retraction") {
                gcode.push_str(if self.flavor_is(GCodeFlavor::GcfMachinekit) { "G23 ; unretract\n" } else { "G11 ; unretract\n" });
                gcode.push_str(&self.reset_e(false));
            } else {
                // use G1 instead of G0 because G0 will blend the restart with the previous travel move
                let high_precision = self.high_precision();
                let mut w = GCodeFormatter::g1(high_precision);
                // extra_retract over-extrudes for the PETG pre-extrusion
                w.emit_e(self.current_mut().e_to_emit(high_precision, f64::from(extra_retract)));
                w.emit_f(f64::from(self.current().deretract_speed()) * 60.0);
                w.emit_comment(full_gcode_comment(), " ; unretract");
                gcode.push_str(&w.string());
            }
        }
        gcode
    }

    /// GCodeWriter.cpp:1592-1601
    pub fn unlift(&mut self) -> String {
        let mut gcode = String::new();
        if self.m_lifted > 0.0 {
            gcode = self.travel_to_z_internal(self.m_pos.z - self.m_lifted, "restore layer Z");
            self.m_lifted = 0.0;
        }
        self.m_to_lift = 0.0;
        gcode
    }

    pub fn get_position(&self) -> Vec3d {
        self.m_pos
    }

    pub fn set_position(&mut self, position: Vec3d) {
        self.m_pos = position;
    }

    pub fn get_zhop(&self) -> f64 {
        self.m_lifted
    }

    /// GCodeWriter.hpp:96: set offset for gcode writer
    pub fn set_xy_offset(&mut self, x: f64, y: f64) {
        self.m_x_offset = x;
        self.m_y_offset = y;
    }

    pub fn get_xy_offset(&self) -> (f32, f32) {
        (self.m_x_offset as f32, self.m_y_offset as f32)
    }

    /// GCodeWriter.cpp:1603-1641 `static std::string set_fan(const GCodeFlavor gcode_flavor, unsigned int speed, unsigned int
    /// part_cooling_fan_min_pwm)`: non-zero fan commands are clamped up to the configured PWM floor so fans that can't spool
    /// at low duty cycles still start reliably.
    pub fn set_fan_flavor(gcode_flavor: GCodeFlavor, mut speed: u32, part_cooling_fan_min_pwm: u32) -> String {
        if speed > 0 && part_cooling_fan_min_pwm > 0 && speed < part_cooling_fan_min_pwm {
            speed = part_cooling_fan_min_pwm;
        }
        let maker_ware = matches!(gcode_flavor, GCodeFlavor::GcfMakerWare | GCodeFlavor::GcfSailfish);
        let mut gcode;
        if speed == 0 {
            gcode = String::from(if maker_ware { "M127" } else { "M106 S0" });
            if full_gcode_comment() {
                gcode.push_str(" ; disable fan");
            }
        } else {
            let value = (255.5 * f64::from(speed) / 100.0) as u32;
            gcode = match gcode_flavor {
                _ if maker_ware => "M126".to_string(),
                GCodeFlavor::GcfMach3 | GCodeFlavor::GcfMachinekit => format!("M106 P{value}"),
                _ => format!("M106 S{value}"),
            };
            if full_gcode_comment() {
                gcode.push_str(" ; enable fan");
            }
        }
        gcode.push('\n');
        gcode
    }

    /// GCodeWriter.cpp:1643-1649
    pub fn set_fan(&self, speed: u32) -> String {
        Self::set_fan_flavor(self.flavor, speed, self.config.int("part_cooling_fan_min_pwm").max(0) as u32)
    }

    /// GCodeWriter.cpp:937-951: set additional fan speed for BBS machine only
    pub fn set_additional_fan(speed: u32) -> String {
        let mut gcode = format!("M106 P2 S{}", (255.0 * f64::from(speed) / 100.0) as i32);
        if full_gcode_comment() {
            gcode.push_str(if speed == 0 { " ; disable additional fan " } else { " ; enable additional fan " });
        }
        gcode.push('\n');
        gcode
    }

    /// GCodeWriter.cpp:1667-1681
    pub fn set_exhaust_fan(speed: i32) -> String {
        let mut gcode = format!("M106 P3 S{}", (f64::from(speed) / 100.0 * 255.0) as i32);
        if full_gcode_comment() {
            gcode.push_str(if speed == 0 { " ; disable exhaust fan " } else { " ; enable exhaust fan " });
        }
        gcode.push('\n');
        gcode
    }

    pub fn set_object_start_str(&mut self, start_string: String) {
        self.m_gcode_label_objects_start = start_string;
    }

    pub fn is_object_start_str_empty(&self) -> bool {
        self.m_gcode_label_objects_start.is_empty()
    }

    pub fn set_object_end_str(&mut self, end_string: String) {
        self.m_gcode_label_objects_end = end_string;
    }

    pub fn is_object_end_str_empty(&self) -> bool {
        self.m_gcode_label_objects_end.is_empty()
    }

    /// GCodeWriter.cpp:963-969
    pub fn add_object_start_labels(&mut self, gcode: &mut String) {
        gcode.push_str(&std::mem::take(&mut self.m_gcode_label_objects_start));
    }

    /// GCodeWriter.cpp:971-982
    pub fn add_object_end_labels(&mut self, gcode: &mut String) {
        if !self.m_gcode_label_objects_end.is_empty() {
            gcode.push_str(&std::mem::take(&mut self.m_gcode_label_objects_end));
            // Orca: reset E so that e value remain correct after skipping the object
            if !self.config.boolean("use_relative_e_distances") {
                gcode.push_str(&self.reset_e(true));
            }
        }
    }

    /// GCodeWriter.cpp:984-988
    pub fn add_object_change_labels(&mut self, gcode: &mut String) {
        self.add_object_end_labels(gcode);
        self.add_object_start_labels(gcode);
    }

    pub fn set_current_position_clear(&mut self, clear: bool) {
        self.m_is_current_pos_clear = clear;
    }

    pub fn is_current_position_clear(&self) -> bool {
        self.m_is_current_pos_clear
    }

    pub fn set_is_bbl_machine(&mut self, value: bool) {
        self.m_is_bbl_printers = value;
    }

    pub fn is_bbl_printers(&self) -> bool {
        self.m_is_bbl_printers
    }

    pub fn set_is_first_layer(&mut self, value: bool) {
        self.m_is_first_layer = value;
    }

    pub fn get_gcode_flavor(&self) -> GCodeFlavor {
        self.flavor
    }
}

/// The two lines a move can be: `G1`, and `G2` or `G3`.
enum Line2 {
    G1(GCodeG1Formatter),
    G2G3(GCodeG2G3Formatter),
}

/// GCodeWriter.hpp:325-432 `class GCodeFormatter`, `GCodeG1Formatter` and `GCodeG2G3Formatter`: the formatter writes one
/// more digit for the axes and the extrusion with high precision G-code.
pub struct GCodeFormatter {
    m_high_precision: bool,
    line: Line2,
}

impl GCodeFormatter {
    /// GCodeWriter.hpp:344
    pub const fn xyz_digits(high_precision: bool) -> usize {
        if high_precision { 4 } else { 3 }
    }

    /// GCodeWriter.hpp:345
    pub const fn e_digits(high_precision: bool) -> usize {
        if high_precision { 6 } else { 5 }
    }

    /// GCodeWriter.hpp:351 `quantize`: quantize doubles to a resolution of the G-code.
    pub fn quantize(v: f64, ndigits: usize) -> f64 {
        const POW_10: [f64; 10] = [1., 10., 100., 1000., 10000., 100000., 1000000., 10000000., 100000000., 1000000000.];
        const POW_10_INV: [f64; 10] =
            [1. / 1., 1. / 10., 1. / 100., 1. / 1000., 1. / 10000., 1. / 100000., 1. / 1000000., 1. / 10000000., 1. / 100000000., 1. / 1000000000.];
        (v * POW_10[ndigits]).round() * POW_10_INV[ndigits]
    }

    pub fn quantize_xyz(v: f64, high_precision: bool) -> f64 {
        Self::quantize(v, Self::xyz_digits(high_precision))
    }

    pub fn quantize_e(v: f64, high_precision: bool) -> f64 {
        Self::quantize(v, Self::e_digits(high_precision))
    }

    /// GCodeWriter.hpp:403 `GCodeG1Formatter(bool high_precision)`
    pub fn g1(high_precision: bool) -> Self {
        GCodeFormatter { m_high_precision: high_precision, line: Line2::G1(GCodeG1Formatter::new()) }
    }

    /// GCodeWriter.hpp:418 `GCodeG2G3Formatter(bool is_ccw, bool high_precision)`
    pub fn g2_g3(is_ccw: bool, high_precision: bool) -> Self {
        GCodeFormatter { m_high_precision: high_precision, line: Line2::G2G3(GCodeG2G3Formatter::new(is_ccw)) }
    }

    pub fn emit_axis(&mut self, axis: u8, v: f64, digits: usize) {
        match &mut self.line {
            Line2::G1(w) => w.emit_axis(axis, v, digits),
            Line2::G2G3(w) => w.emit_axis(axis, v, digits),
        }
    }

    pub fn emit_xy(&mut self, point: Vec2d) {
        let digits = Self::xyz_digits(self.m_high_precision);
        self.emit_axis(b'X', point.x, digits);
        self.emit_axis(b'Y', point.y, digits);
    }

    pub fn emit_xyz(&mut self, point: Vec3d) {
        self.emit_xy(Vec2d::new(point.x, point.y));
        self.emit_z(point.z);
    }

    pub fn emit_z(&mut self, z: f64) {
        self.emit_axis(b'Z', z, Self::xyz_digits(self.m_high_precision));
    }

    pub fn emit_e(&mut self, v: f64) {
        self.emit_axis(b'E', v, Self::e_digits(self.m_high_precision));
    }

    pub fn emit_f(&mut self, speed: f64) {
        self.emit_axis(b'F', speed, 3);
    }

    pub fn emit_ij(&mut self, point: Vec2d) {
        let digits = Self::xyz_digits(self.m_high_precision);
        self.emit_axis(b'I', point.x, digits);
        self.emit_axis(b'J', point.y, digits);
    }

    pub fn emit_string(&mut self, s: &str) {
        match &mut self.line {
            Line2::G1(w) => w.emit_string(s),
            Line2::G2G3(w) => w.emit_string(s),
        }
    }

    pub fn emit_comment(&mut self, allow_comments: bool, comment: &str) {
        match &mut self.line {
            Line2::G1(w) => w.emit_comment(allow_comments, comment),
            Line2::G2G3(w) => w.emit_comment(allow_comments, comment),
        }
    }

    pub fn string(&mut self) -> String {
        match &mut self.line {
            Line2::G1(w) => w.string(),
            Line2::G2G3(w) => w.string(),
        }
    }
}
