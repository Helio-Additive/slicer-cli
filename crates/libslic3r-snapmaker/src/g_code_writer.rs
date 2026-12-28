//! Snapmaker Orca's `GCodeWriter.cpp` and `GCodeWriter.hpp`: the state of the machine, and the lines that change it.

use crate::config_access::ConfigAccess;
use crate::extruder::{Extruder, SharedExtrusion};
use crate::gcode::g_code_processor::{reserved_tag, ETags};
use crate::print_config::enums::GCodeFlavor;
use crate::print_config::flow_variant::{ConfigFlowDomain, FlowValue};
use libslic3r::config::{ConfigBase, ConfigEnum, ConfigOptionFloats};
use libslic3r::g_code_writer::{format_g, ostream_double, GCodeG1Formatter, GCodeG2G3Formatter};
use libslic3r::geometry::{Vec2d, Vec3d};
use libslic3r::libslic3r::EPSILON;
use libslic3r::print_config::config_def::{self, DynamicPrintConfig};
use std::f64::consts::PI;
use std::fmt::Write as _;
use std::rc::Rc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

/// PrintConfig.hpp:214-218 `enum LiftType`
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum LiftType {
    NormalLift,
    SpiralLift,
    LazyLift,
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

/// GCodeWriter.hpp:14-187 `class GCodeWriter`
pub struct GCodeWriter {
    pub config: Arc<DynamicPrintConfig>,
    flavor: GCodeFlavor,
    pub multiple_extruders: bool,

    // Extruders are sorted by their ID, so that binary search is possible.
    m_extruders: Vec<Extruder>,
    m_shared_extrusion: Rc<SharedExtrusion>,
    m_single_extruder_multi_material: bool,
    /// The C++'s pointer into `m_extruders`, as an index.
    m_extruder: Option<usize>,
    m_last_acceleration: u32,
    m_last_travel_acceleration: u32,
    m_max_travel_acceleration: u32,
    // Limit for setting the acceleration, to respect the machine limits set for the Marlin firmware.
    // If set to zero, the limit is not in action.
    m_max_acceleration: u32,
    m_max_jerk_x: f64,
    m_max_jerk_y: f64,
    m_last_jerk: f64,
    m_max_jerk_z: f64,
    m_max_jerk_e: f64,
    m_max_junction_deviation: f64,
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
}

impl Default for GCodeWriter {
    fn default() -> Self {
        Self::new()
    }
}

impl GCodeWriter {
    /// GCodeWriter.hpp:19-29
    pub fn new() -> Self {
        GCodeWriter {
            config: Arc::new(config_def::static_print_config_defaults("GCodeConfig").clone()),
            flavor: GCodeFlavor::GcfMarlinLegacy,
            multiple_extruders: false,
            m_extruders: Vec::new(),
            m_shared_extrusion: Rc::new(SharedExtrusion::default()),
            m_single_extruder_multi_material: false,
            m_extruder: None,
            m_last_acceleration: 0,
            m_last_travel_acceleration: 0,
            m_max_travel_acceleration: 0,
            m_max_acceleration: 0,
            m_max_jerk_x: 0.0,
            m_max_jerk_y: 0.0,
            m_last_jerk: 0.0,
            m_max_jerk_z: 0.0,
            m_max_jerk_e: 0.0,
            m_max_junction_deviation: 0.0,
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
        }
    }

    fn flavor_is(&self, flavor: GCodeFlavor) -> bool {
        self.flavor == flavor
    }

    /// GCodeWriter.cpp:19-22
    pub fn supports_separate_travel_acceleration(flavor: GCodeFlavor) -> bool {
        matches!(flavor, GCodeFlavor::GcfRepetier | GCodeFlavor::GcfMarlinFirmware | GCodeFlavor::GcfRepRapFirmware)
    }

    /// `writer().config.apply(_cfg)` of the retraction tower (GCode.cpp:5504-5508): the extruders read the length through the
    /// configuration of the writer.
    pub(crate) fn set_retraction_length(&mut self, length: f64) {
        let config = Arc::make_mut(&mut self.config);
        config.set_key_value("retraction_length", Box::new(ConfigOptionFloats::from_values(vec![length])));
        for extruder in &mut self.m_extruders {
            extruder.set_config(self.config.clone());
        }
    }

    pub fn extruder(&self) -> Option<&Extruder> {
        self.m_extruder.map(|i| &self.m_extruders[i])
    }

    pub fn extruder_mut(&mut self) -> Option<&mut Extruder> {
        self.m_extruder.map(|i| &mut self.m_extruders[i])
    }

    fn current(&self) -> &Extruder {
        self.extruder().expect("GCodeWriter: no extruder is selected")
    }

    fn current_mut(&mut self) -> &mut Extruder {
        self.extruder_mut().expect("GCodeWriter: no extruder is selected")
    }

    /// `m_extruder != nullptr ? m_extruder->id() : 0`
    pub fn extruder_id_or_0(&self) -> u32 {
        self.extruder().map_or(0, Extruder::id)
    }

    /// GCodeWriter.cpp:24-42
    pub fn apply_print_config(&mut self, print_config: &DynamicPrintConfig) {
        let mut config = (*self.config).clone();
        let keys = config.keys();
        config.apply_only(print_config, &keys, true).unwrap_or_else(|e| panic!("GCodeWriter::apply_print_config(): {e}"));
        self.config = Arc::new(config);
        self.flavor = gcode_flavor(&self.config);
        self.m_single_extruder_multi_material = print_config.boolean("single_extruder_multi_material");
        let use_mach_limits = matches!(
            self.flavor,
            GCodeFlavor::GcfMarlinLegacy | GCodeFlavor::GcfMarlinFirmware | GCodeFlavor::GcfKlipper | GCodeFlavor::GcfRepRapFirmware
        );
        let front = |key: &str| print_config.floats(key)[0];
        self.m_max_acceleration = if use_mach_limits { front("machine_max_acceleration_extruding").round_ties_even() as i64 as u32 } else { 0 };
        self.m_max_travel_acceleration = if use_mach_limits && Self::supports_separate_travel_acceleration(self.flavor) {
            front("machine_max_acceleration_travel").round() as u32
        } else {
            0
        };
        if use_mach_limits {
            self.m_max_jerk_x = front("machine_max_jerk_x").round_ties_even();
            self.m_max_jerk_y = front("machine_max_jerk_y").round_ties_even();
            self.m_max_junction_deviation = front("machine_max_junction_deviation");
        }
        self.m_max_jerk_z = front("machine_max_jerk_z");
        self.m_max_jerk_e = front("machine_max_jerk_e");
    }

    /// GCodeWriter.cpp:44-57
    pub fn set_extruders(&mut self, mut extruder_ids: Vec<u32>) {
        extruder_ids.sort_unstable();
        self.m_extruder = None; // this points to object inside `m_extruders`, so should be cleared too
        let share_extruder = self.config.boolean("single_extruder_multi_material");
        self.m_extruders =
            extruder_ids.iter().map(|&id| Extruder::new(id, self.config.clone(), share_extruder, self.m_shared_extrusion.clone())).collect();

        // we enable support for multiple extruder if any extruder greater than 0 is used
        // (even if prints only uses that one) since we need to output Tx commands
        // first extruder has index 0
        self.multiple_extruders = extruder_ids.last().is_some_and(|&id| id > 0);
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
        let tool = if !self.multiple_extruders || self.m_single_extruder_multi_material { -1 } else { tool };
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

    /// `" ACCEL_TO_DECEL=" << acceleration * get_value_at(accel_to_decel_factor) / 100`, when it is enabled.
    fn accel_to_decel(&self, acceleration: u32) -> Option<String> {
        let filament_id = self.extruder_id_or_0();
        self.config.flow_bool("accel_to_decel_enable", ConfigFlowDomain::Process, filament_id).then(|| {
            let factor = self.config.flow_float("accel_to_decel_factor", ConfigFlowDomain::Process, filament_id);
            format!(" ACCEL_TO_DECEL={}", ostream_double(acceleration as f64 * factor / 100.0))
        })
    }

    /// GCodeWriter.cpp:194-232
    fn set_acceleration_internal(&mut self, ty: Acceleration, mut acceleration: u32) -> String {
        // Clamp the acceleration to the allowed maximum.
        if ty == Acceleration::Print && self.m_max_acceleration > 0 && acceleration > self.m_max_acceleration {
            acceleration = self.m_max_acceleration;
        }
        if ty == Acceleration::Travel && self.m_max_travel_acceleration > 0 && acceleration > self.m_max_travel_acceleration {
            acceleration = self.m_max_travel_acceleration;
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
                if let Some(accel_to_decel) = self.accel_to_decel(acceleration) {
                    gcode.push_str(&accel_to_decel);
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

    /// GCodeWriter.cpp:234-270
    pub fn set_jerk_xy(&mut self, mut jerk: f64) -> String {
        if jerk < 0.01 || is_approx(jerk, self.m_last_jerk) {
            return String::new();
        }
        self.m_last_jerk = jerk;

        let mut gcode = if self.flavor_is(GCodeFlavor::GcfKlipper) {
            // Clamp the jerk to the allowed maximum.
            if self.m_max_jerk_x > 0.0 && jerk > self.m_max_jerk_x {
                jerk = self.m_max_jerk_x;
            }
            if self.m_max_jerk_y > 0.0 && jerk > self.m_max_jerk_y {
                jerk = self.m_max_jerk_y;
            }
            format!("SET_VELOCITY_LIMIT SQUARE_CORNER_VELOCITY={}", ostream_double(jerk))
        } else {
            let mut jerk_x = jerk;
            let mut jerk_y = jerk;
            // Clamp the axis jerk to the allowed maximum.
            if self.m_max_jerk_x > 0.0 && jerk > self.m_max_jerk_x {
                jerk_x = self.m_max_jerk_x;
            }
            if self.m_max_jerk_y > 0.0 && jerk > self.m_max_jerk_y {
                jerk_y = self.m_max_jerk_y;
            }
            format!("M205 X{} Y{}", ostream_double(jerk_x), ostream_double(jerk_y))
        };
        if self.m_is_bbl_printers {
            let _ = write!(gcode, " Z{} E{}", format_g(self.m_max_jerk_z, 2), format_g(self.m_max_jerk_e, 2));
        }
        if full_gcode_comment() {
            gcode.push_str(" ; adjust jerk");
        }
        gcode.push('\n');
        gcode
    }

    /// GCodeWriter.cpp:272-315
    ///
    /// # Panics
    /// For a firmware other than Klipper, where the C++ throws.
    pub fn set_accel_and_jerk(&mut self, mut acceleration: u32, mut jerk: f64) -> String {
        // Only Klipper supports setting acceleration and jerk at the same time. Throw an error if we try to do this on other flavours.
        assert!(self.flavor_is(GCodeFlavor::GcfKlipper), "set_accel_and_jerk() is only supported by Klipper");

        // Clamp the acceleration to the allowed maximum.
        if self.m_max_acceleration > 0 && acceleration > self.m_max_acceleration {
            acceleration = self.m_max_acceleration;
        }

        let mut is_empty = true;
        let mut gcode = String::from("SET_VELOCITY_LIMIT");
        if acceleration != 0 && acceleration != self.m_last_acceleration {
            let _ = write!(gcode, " ACCEL={acceleration}");
            if let Some(accel_to_decel) = self.accel_to_decel(acceleration) {
                gcode.push_str(&accel_to_decel);
            }
            self.m_last_acceleration = acceleration;
            is_empty = false;
        }
        // Clamp the jerk to the allowed maximum.
        if self.m_max_jerk_x > 0.0 && jerk > self.m_max_jerk_x {
            jerk = self.m_max_jerk_x;
        }
        if self.m_max_jerk_y > 0.0 && jerk > self.m_max_jerk_y {
            jerk = self.m_max_jerk_y;
        }
        if jerk > 0.01 && !is_approx(jerk, self.m_last_jerk) {
            let _ = write!(gcode, " SQUARE_CORNER_VELOCITY={}", ostream_double(jerk));
            self.m_last_jerk = jerk;
            is_empty = false;
        }

        if is_empty {
            return String::new();
        }
        if full_gcode_comment() {
            gcode.push_str(" ; adjust VELOCITY_LIMIT(accel/jerk)");
        }
        gcode.push('\n');
        gcode
    }

    /// GCodeWriter.cpp:317-333
    pub fn set_junction_deviation(&self, junction_deviation: f64) -> String {
        let mut gcode = String::new();
        if self.flavor_is(GCodeFlavor::GcfMarlinFirmware) && junction_deviation > 0.0 && self.m_max_junction_deviation > 0.0 {
            // Clamp the junction deviation to the allowed maximum.
            let value = if junction_deviation <= self.m_max_junction_deviation { junction_deviation } else { self.m_max_junction_deviation };
            let _ = write!(gcode, "M205 J{value:.3}");
            if full_gcode_comment() {
                gcode.push_str(" ; Junction Deviation");
            }
            gcode.push('\n');
        }
        gcode
    }

    /// GCodeWriter.cpp:335-353
    pub fn set_pressure_advance(&self, pa: f64) -> String {
        if pa < 0.0 {
            return String::new();
        }
        let value = format_g(pa, 4);
        if self.m_is_bbl_printers {
            //SoftFever: set L1000 to use linear model
            return format!("M900 K{value} L1000 M10 ; Override pressure advance value\n");
        }
        match self.flavor {
            GCodeFlavor::GcfKlipper => format!("SET_PRESSURE_ADVANCE ADVANCE={value}; Override pressure advance value\n"),
            GCodeFlavor::GcfRepRapFirmware => format!("M572 D0 S{value}; Override pressure advance value\n"),
            _ => format!("M900 K{value}; Override pressure advance value\n"),
        }
    }

    /// GCodeWriter.cpp:355-400. `axis` is one of `X`, `Y`, `Z` and `A`, which is all.
    pub fn set_input_shaping(&self, axis: char, damp: f32, freq: f32) -> Result<String, String> {
        if freq < 0.0 || !(0.0..=1.0).contains(&damp) || !matches!(axis, 'X' | 'Y' | 'Z' | 'A') {
            return Err(format!("Invalid input shaping parameters: freq={:.6}, damp={:.6}", f64::from(freq), f64::from(damp)));
        }
        let mut gcode;
        if self.flavor_is(GCodeFlavor::GcfKlipper) {
            gcode = String::from("SET_INPUT_SHAPER");
            if axis != 'A' {
                if freq > 0.0 {
                    let _ = write!(gcode, " SHAPER_FREQ_{axis}={freq:.2}");
                }
                if damp > 0.0 {
                    // The stream keeps the two fixed digits of the frequency, when there was one.
                    let damp = if freq > 0.0 { format!("{damp:.2}") } else { ostream_double(f64::from(damp)) };
                    let _ = write!(gcode, " DAMPING_RATIO_{axis}={damp}");
                }
            } else {
                if freq > 0.0 {
                    let _ = write!(gcode, " SHAPER_FREQ_X={freq:.2} SHAPER_FREQ_Y={freq:.2}");
                }
                if damp > 0.0 {
                    let _ = write!(gcode, " DAMPING_RATIO_X={damp:.3} DAMPING_RATIO_Y={damp:.3}");
                }
            }
        } else {
            gcode = String::from("M593");
            if axis != 'A' {
                let _ = write!(gcode, " {axis}");
            }
            if freq > 0.0 {
                let _ = write!(gcode, " F{freq:.2}");
            }
            if damp > 0.0 {
                let _ = write!(gcode, " D{damp:.3}");
            }
        }
        if full_gcode_comment() {
            gcode.push_str(" ; Override input shaping");
        }
        gcode.push('\n');
        Ok(gcode)
    }

    /// GCodeWriter.cpp:403-426
    pub fn reset_e(&mut self, force: bool) -> String {
        if matches!(self.flavor, GCodeFlavor::GcfMach3 | GCodeFlavor::GcfMakerWare | GCodeFlavor::GcfSailfish) {
            return String::new();
        }
        if let Some(extruder) = self.extruder_mut() {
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

    /// GCodeWriter.cpp:428-446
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

    /// GCodeWriter.cpp:448-453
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

    /// GCodeWriter.hpp:62: return false if this extruder was already selected
    pub fn need_toolchange(&self, extruder_id: u32) -> bool {
        self.extruder().is_none_or(|e| e.id() != extruder_id)
    }

    /// GCodeWriter.hpp:64
    pub fn set_extruder(&mut self, extruder_id: u32) -> String {
        if self.need_toolchange(extruder_id) {
            self.toolchange(extruder_id)
        } else {
            String::new()
        }
    }

    /// GCodeWriter.cpp:455-474
    pub fn toolchange(&mut self, extruder_id: u32) -> String {
        // set the new extruder
        //
        // The C++ only asserts that it has this number. Objects printed one after the other give the writer the list of
        // `Print::extruders()`, where a mixed filament has its own number and not those of its components: the writer then
        // goes on with the next higher one, whose options are those of the first filament.
        let it_extruder = self.m_extruders.partition_point(|e| e.id() < extruder_id);
        assert!(it_extruder < self.m_extruders.len(), "GCodeWriter::toolchange(): no extruder {extruder_id}");
        self.m_extruder = Some(it_extruder);

        // return the toolchange command
        // if we are running a single-extruder setup, just set the extruder and return nothing
        let mut gcode = String::new();
        if self.multiple_extruders || (self.config.floats("filament_diameter").len() > 1 && !self.is_bbl_printers()) {
            let _ = write!(gcode, "{}{extruder_id}", self.toolchange_prefix());
            if full_gcode_comment() {
                gcode.push_str(" ; change extruder");
            }
            gcode.push('\n');
            gcode.push_str(&self.reset_e(true));
        }
        gcode
    }

    /// GCodeWriter.cpp:476-488
    pub fn set_speed(&mut self, f: f64, comment: &str, cooling_marker: &str) -> String {
        self.m_current_speed = f;
        let mut w = GCodeG1Formatter::new();
        w.emit_f(f);
        w.emit_comment(full_gcode_comment(), comment);
        w.emit_string(cooling_marker);
        w.string()
    }

    /// GCodeWriter.hpp:72: in mm/minute
    pub fn get_current_speed(&self) -> f64 {
        self.m_current_speed
    }

    /// GCodeWriter.cpp:490-501
    pub fn active_travel_speed(&self, first_layer_aware: bool) -> f64 {
        let extruder_id = self.extruder_id_or_0();
        let speed = self.config.flow_float("travel_speed", ConfigFlowDomain::Process, extruder_id);
        if first_layer_aware && self.m_is_first_layer {
            let ilt_fop = self.config.flow_float_or_percent("initial_layer_travel_speed", ConfigFlowDomain::Process, extruder_id);
            return if ilt_fop.percent { ilt_fop.value * 0.01 * speed } else { ilt_fop.value };
        }
        speed
    }

    /// GCodeWriter.cpp:503-519
    pub fn travel_to_xy(&mut self, point: Vec2d, comment: &str) -> String {
        self.m_pos.x = point.x;
        self.m_pos.y = point.y;
        self.set_current_position_clear(true);
        // take plate offset into consider
        let point_on_plate = Vec2d::new(point.x - self.m_x_offset, point.y - self.m_y_offset);

        let mut w = GCodeG1Formatter::new();
        w.emit_xy(point_on_plate);
        w.emit_f(self.active_travel_speed(true) * 60.0);
        w.emit_comment(full_gcode_comment(), comment);
        w.string()
    }

    /// GCodeWriter.cpp:521-645
    ///
    /// If target Z is lower than current Z but higher than nominal Z we don't perform the Z move but we only move in the XY
    /// plane and adjust the nominal Z by reducing the lift amount that will be used for unlift.
    pub fn travel_to_xyz(&mut self, point: Vec3d, comment: &str, force_z: bool) -> String {
        let comments = full_gcode_comment();
        let mut dest_point = point;
        let travel_speed = self.active_travel_speed(true);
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
                let travel_slope = self.current().travel_slope();
                if self.m_to_lift_type == LiftType::SpiralLift && self.is_current_position_clear() {
                    // SpiralLift
                    let radius = delta.z / (2.0 * PI * travel_slope.atan());
                    let direction = normalized();
                    let ij_offset = Vec2d::new(radius * direction.x, radius * direction.y);
                    let ij_offset = Vec2d::new(-ij_offset.y, ij_offset.x);
                    slop_move = self.spiral_travel_to_z(target.z, ij_offset, "spiral lift Z");
                } else if self.m_to_lift_type == LiftType::LazyLift
                    && self.is_current_position_clear()
                    && delta.z.atan2(delta_no_z_norm) < travel_slope
                {
                    // LazyLift: check whether we can make a travel like
                    //   _____
                    //  /       to make the z list early to avoid to hit some warping place when travel is long.
                    let direction = normalized();
                    let slope = travel_slope.tan();
                    let temp = Vec2d::new(direction.x * delta.z / slope, direction.y * delta.z / slope);
                    let slope_top_point = Vec3d::new(temp.x + source.x, temp.y + source.y, delta.z + source.z);
                    let mut w0 = GCodeG1Formatter::new();
                    w0.emit_xyz(slope_top_point);
                    w0.emit_f(travel_speed * 60.0);
                    w0.emit_comment(comments, comment);
                    slop_move = w0.string();
                } else if self.m_to_lift_type == LiftType::NormalLift {
                    slop_move = self.travel_to_z_internal(target.z, "normal lift Z");
                }
            }

            let mut w0 = GCodeG1Formatter::new();
            let xy_z_move = if self.is_current_position_clear() {
                w0.emit_xyz(target);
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
        // In all the other cases, we perform an actual XYZ move and cancel the lift.
        self.m_lifted = 0.0;

        // take plate offset into consider
        let point_on_plate = Vec3d::new(dest_point.x - self.m_x_offset, dest_point.y - self.m_y_offset, dest_point.z);
        let mut w = GCodeG1Formatter::new();
        let out_string = if !self.is_current_position_clear() {
            // force to move xy first then z after filament change
            w.emit_xy(Vec2d::new(point_on_plate.x, point_on_plate.y));
            w.emit_f(self.active_travel_speed(false) * 60.0);
            w.emit_comment(comments, comment);
            w.string() + &self.travel_to_z_internal(point_on_plate.z, comment)
        } else {
            w.emit_xyz(point_on_plate);
            w.emit_f(self.active_travel_speed(false) * 60.0);
            w.emit_comment(comments, comment);
            w.string()
        };
        self.m_pos = dest_point;
        self.set_current_position_clear(true);
        out_string
    }

    /// GCodeWriter.cpp:647-664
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

    fn travel_speed_z(&self) -> f64 {
        let speed = self.config.float("travel_speed_z");
        if speed == 0.0 {
            self.active_travel_speed(true)
        } else {
            speed
        }
    }

    /// GCodeWriter.cpp:666-680 `_travel_to_z`
    fn travel_to_z_internal(&mut self, z: f64, comment: &str) -> String {
        self.m_pos.z = z;
        let mut w = GCodeG1Formatter::new();
        w.emit_z(z);
        w.emit_f(self.travel_speed_z() * 60.0);
        w.emit_comment(full_gcode_comment(), comment);
        w.string()
    }

    /// GCodeWriter.cpp:682-698 `_spiral_travel_to_z`
    fn spiral_travel_to_z(&mut self, z: f64, ij_offset: Vec2d, comment: &str) -> String {
        self.m_pos.z = z;
        let mut w = GCodeG2G3Formatter::new(true);
        w.emit_z(z);
        w.emit_ij(ij_offset);
        w.emit_string(" P1 ");
        w.emit_f(self.travel_speed_z() * 60.0);
        w.emit_comment(full_gcode_comment(), comment);
        String::from("G17\n") + &w.string()
    }

    /// GCodeWriter.cpp:700-715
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

    /// GCodeWriter.cpp:717-737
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
        let mut w = GCodeG1Formatter::new();
        w.emit_xy(point_on_plate);
        if !force_no_extrusion {
            w.emit_e(self.current().e());
        }
        w.emit_comment(full_gcode_comment(), comment);
        w.string()
    }

    /// GCodeWriter.cpp:739-759: generate G2 or G3 extrude which moves by arc.
    /// point is end point which means X and Y axis, center_offset is I and J axis
    pub fn extrude_arc_to_xy(&mut self, point: Vec2d, center_offset: Vec2d, d_e: f64, is_ccw: bool, comment: &str, force_no_extrusion: bool) -> String {
        self.m_pos.x = point.x;
        self.m_pos.y = point.y;
        if !force_no_extrusion {
            self.current_mut().extrude(d_e);
        }
        let point_on_plate = Vec2d::new(point.x - self.m_x_offset, point.y - self.m_y_offset);
        let mut w = GCodeG2G3Formatter::new(is_ccw);
        w.emit_xy(point_on_plate);
        w.emit_ij(center_offset);
        if !force_no_extrusion {
            w.emit_e(self.current().e());
        }
        w.emit_comment(full_gcode_comment(), comment);
        w.string()
    }

    /// GCodeWriter.cpp:761-778
    pub fn extrude_to_xyz(&mut self, point: Vec3d, d_e: f64, comment: &str, force_no_extrusion: bool) -> String {
        self.m_pos = point;
        self.m_lifted = 0.0;
        if !force_no_extrusion {
            self.current_mut().extrude(d_e);
        }
        // take plate offset into consider
        let point_on_plate = Vec3d::new(point.x - self.m_x_offset, point.y - self.m_y_offset, point.z);
        let mut w = GCodeG1Formatter::new();
        w.emit_xyz(point_on_plate);
        if !force_no_extrusion {
            w.emit_e(self.current().e());
        }
        w.emit_comment(full_gcode_comment(), comment);
        w.string()
    }

    /// GCodeWriter.cpp:780-789
    pub fn retract(&mut self, before_wipe: bool, retract_length: f64) -> String {
        let extruder = self.current();
        let factor = if before_wipe { extruder.retract_before_wipe() } else { 1.0 };
        let length = if retract_length > EPSILON { retract_length } else { factor * extruder.retraction_length() };
        let restart_extra = factor * extruder.retract_restart_extra();
        self.retract_internal(length, restart_extra, "retract")
    }

    /// GCodeWriter.cpp:791-800
    pub fn retract_for_toolchange(&mut self, before_wipe: bool, retract_length: f64) -> String {
        let extruder = self.current();
        let factor = if before_wipe { extruder.retract_before_wipe() } else { 1.0 };
        let length = if retract_length > EPSILON { retract_length } else { factor * extruder.retract_length_toolchange() };
        let restart_extra = factor * extruder.retract_restart_extra_toolchange();
        self.retract_internal(length, restart_extra, "retract for toolchange")
    }

    /// GCodeWriter.cpp:802-830 `_retract`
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
                let extruder = self.current();
                let mut w = GCodeG1Formatter::new();
                w.emit_e(extruder.e());
                w.emit_f(f64::from(extruder.retract_speed()) * 60.0);
                w.emit_comment(full_gcode_comment(), comment);
                gcode = w.string();
            }
        }
        if self.flavor_is(GCodeFlavor::GcfMakerWare) {
            gcode.push_str("M103 ; extruder off\n");
        }
        gcode
    }

    /// GCodeWriter.cpp:832-857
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
                let extruder = self.current();
                let mut w = GCodeG1Formatter::new();
                w.emit_e(extruder.e() + f64::from(extra_retract));
                w.emit_f(f64::from(extruder.deretract_speed()) * 60.0);
                w.emit_comment(full_gcode_comment(), " ; unretract");
                gcode.push_str(&w.string());
            }
        }
        gcode
    }

    /// GCodeWriter.cpp:859-884
    ///
    /// If this method is called more than once before calling unlift(), it will not perform subsequent lifts, even if Z was
    /// raised manually (i.e. with travel_to_z()) and thus _lifted was reduced.
    pub fn lift(&mut self, lift_type: LiftType, spiral_vase: bool) -> String {
        // check whether the above/below conditions are met
        let id = self.current().id() as usize;
        let above = self.config.float_at("retract_lift_above", id);
        let below = self.config.float_at("retract_lift_below", id);
        let mut target_lift = 0.0;
        if self.m_pos.z >= above && (below == 0.0 || self.m_pos.z <= below) {
            target_lift = self.config.float_at("z_hop", id);
        }
        if self.m_lifted == 0.0 && self.m_to_lift == 0.0 && target_lift > 0.0 {
            if spiral_vase {
                self.m_lifted = target_lift;
                return self.travel_to_z_internal(self.m_pos.z + target_lift, "lift Z");
            }
            self.m_to_lift = target_lift;
            self.m_to_lift_type = lift_type;
        }
        String::new()
    }

    /// GCodeWriter.cpp:886-895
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

    /// GCodeWriter.cpp:897-929 `static std::string set_fan(const GCodeFlavor gcode_flavor, unsigned int speed)`
    pub fn set_fan_flavor(gcode_flavor: GCodeFlavor, speed: u32) -> String {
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

    /// GCodeWriter.cpp:931-935
    pub fn set_fan(&self, speed: u32) -> String {
        Self::set_fan_flavor(self.flavor, speed)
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

    /// GCodeWriter.cpp:953-961
    pub fn set_exhaust_fan(speed: i32, add_eol: bool) -> String {
        let mut gcode = format!("M106 P3 S{}", (f64::from(speed) / 100.0 * 255.0) as i32);
        if add_eol {
            gcode.push('\n');
        }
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

/// GCodeWriter.hpp:219-221 `GCodeFormatter::quantize`: quantize doubles to a resolution of the G-code.
fn quantize(v: f64, pow_10: f64, pow_10_inv: f64) -> f64 {
    (v * pow_10).round() * pow_10_inv
}

/// `GCodeFormatter::quantize_xyzf`
pub fn quantize_xyzf(v: f64) -> f64 {
    quantize(v, 1000.0, 1.0 / 1000.0)
}

/// `GCodeFormatter::quantize_e`
pub fn quantize_e(v: f64) -> f64 {
    quantize(v, 100_000.0, 1.0 / 100_000.0)
}
