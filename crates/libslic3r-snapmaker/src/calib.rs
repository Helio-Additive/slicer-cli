//! Snapmaker Orca's `calib.cpp`: the pressure advance line, and the speed it prints with. The drawing itself is the shared
//! crate's (`libslic3r::calib::CalibPressureAdvance`).

use crate::config_access::ConfigAccess;
use crate::g_code::{ExportResult, GCode};
use crate::g_code_writer::GCodeWriter;
use crate::print_config::flow_variant::{ConfigFlowDomain, FlowValue};
use libslic3r::bounding_box::BoundingBoxf;
use libslic3r::calib::{CalibMode, CalibParams, CalibPressureAdvance, CalibWriter, DrawBoxOptArgs, FullDynamicPrintConfig, OrcaDrawing};
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::g_code_writer::format_g;
use libslic3r::geometry::{BoundingBoxF, PointF, Vec2d};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use std::f64::consts::PI;

impl CalibWriter for GCodeWriter {
    fn retract_for_travel(&mut self) -> String {
        self.retract(false, 0.0)
    }
    fn unretract_after_travel(&mut self) -> String {
        self.unretract(0.0)
    }
    fn move_to_xy(&mut self, point: PointF, comment: &str) -> String {
        self.travel_to_xy(Vec2d::new(point.x, point.y), comment)
    }
    fn set_line_speed(&mut self, speed: f64) -> String {
        self.set_speed(speed, "", "")
    }
    fn draw_to_xy(&mut self, point: PointF, d_e: f64, comment: &str) -> String {
        self.extrude_to_xy(Vec2d::new(point.x, point.y), d_e, comment, false)
    }
}

/// Whether a calibration has its lines or its towers drawn with other pressure advance values (GCode.cpp:8422-8423).
pub(crate) fn is_pa_calib(mode: CalibMode) -> bool {
    matches!(mode, CalibMode::PALine | CalibMode::PAPattern | CalibMode::PATower)
}

/// calib.cpp:9-26 `CalibPressureAdvance::find_optimal_PA_speed`, of the first filament.
fn find_optimal_pa_speed(config: &DynamicPrintConfig, mut line_width: f64, layer_height: f64) -> ExportResult<f32> {
    let general_suggested_min_speed = 100.0;
    let filament_max_volumetric_speed = config.flow_float("filament_max_volumetric_speed", ConfigFlowDomain::Filament, 0);
    let nozzle_diameter = config.float_at("nozzle_diameter", 0) as f32;
    if line_width <= 0.0 {
        line_width = Flow::auto_extrusion_width(FlowRole::Perimeter, nozzle_diameter as f64);
    }
    let pattern_line = Flow::new(line_width, layer_height, nozzle_diameter as f64).map_err(|e| e.to_string())?;
    let outer_wall_speed = config.flow_float("outer_wall_speed", ConfigFlowDomain::Process, 0);
    let speed = if general_suggested_min_speed < outer_wall_speed { outer_wall_speed } else { general_suggested_min_speed };
    let volumetric = filament_max_volumetric_speed / pattern_line.mm3_per_mm().map_err(|e| e.to_string())?;
    let pa_speed = if volumetric < speed { volumetric } else { speed };
    Ok(pa_speed.floor() as f32)
}

/// calib.cpp:46-53 `CalibPressureAdvance::e_per_mm`
fn e_per_mm(line_width: f64, layer_height: f64, nozzle_diameter: f32, filament_diameter: f32, print_flow_ratio: f32) -> ExportResult<f64> {
    let line_flow = Flow::new(line_width, layer_height, nozzle_diameter as f64).map_err(|e| e.to_string())?;
    let radius = (filament_diameter / 2.0) as f64;
    let filament_area = PI * (radius * radius);
    Ok(line_flow.mm3_per_mm().map_err(|e| e.to_string())? * print_flow_ratio as f64 / filament_area)
}

/// calib.hpp `class CalibPressureAdvanceLine`
pub(crate) struct CalibPressureAdvanceLine {
    base: CalibPressureAdvance,
    m_nozzle_diameter: f64,
    m_slow_speed: f64,
    m_fast_speed: f64,
    m_height_layer: f64,
    m_line_width: f64,
    m_number_line_width: f64,
    m_space_y: f64,
    m_length_short: f64,
    m_length_long: f64,
    m_draw_numbers: bool,
}

impl CalibPressureAdvanceLine {
    /// calib.cpp:449-455
    fn new(gcodegen: &GCode<'_>) -> Self {
        let nozzle_diameter = gcodegen.m_config.float_at("nozzle_diameter", 0);
        let mut base = CalibPressureAdvance::new(FullDynamicPrintConfig::default());
        base.orca = Some(OrcaDrawing { number_len: 5, line_e_per_mm: 0.0 });
        CalibPressureAdvanceLine {
            base,
            m_nozzle_diameter: nozzle_diameter,
            m_slow_speed: 20.0,
            m_fast_speed: 100.0,
            m_height_layer: gcodegen.m_config.float("initial_layer_print_height"),
            m_line_width: if nozzle_diameter < 0.51 { nozzle_diameter * 1.5 } else { nozzle_diameter * 1.05 },
            m_number_line_width: nozzle_diameter,
            m_space_y: 3.5,
            m_length_short: 20.0,
            m_length_long: 40.0,
            m_draw_numbers: true,
        }
    }

    /// calib.cpp:457-477
    fn generate_test(&mut self, gcodegen: &mut GCode<'_>, start_pa: f64, step_pa: f64, count: i32) -> ExportResult<String> {
        let printable_area = gcodegen.m_config.points("printable_area");
        let bbox = BoundingBoxf::new_from_points_slice(printable_area);
        let mut bed_ext = BoundingBoxF::new();
        bed_ext.merge_point(PointF::new(bbox.min.x, bbox.min.y));
        bed_ext.merge_point(PointF::new(bbox.max.x, bbox.max.y));
        // calib.cpp:479 `is_delta()`
        if printable_area.len() > 4 {
            self.base.delta_scale_bed_ext(&mut bed_ext);
        }
        let w = bed_ext.max.x - bed_ext.min.x;
        let h = bed_ext.max.y - bed_ext.min.y;
        let count = count.min(((h - 10.0) / self.m_space_y) as i32);

        self.m_length_long = 40.0 + if 0.0 < w - 120.0 { 0.0 } else { w - 120.0 };

        let startx = bed_ext.min.x + ((-self.m_length_short).mul_add(2.0, w) - self.m_length_long - 20.0) / 2.0;
        let starty = bed_ext.min.y + (-(count as f64)).mul_add(self.m_space_y, h) / 2.0;
        self.print_pa_lines(gcodegen, startx, starty, start_pa, step_pa, count)
    }

    /// calib.cpp:481-548
    fn print_pa_lines(&mut self, gcodegen: &mut GCode<'_>, start_x: f64, start_y: f64, start_pa: f64, step_pa: f64, num: i32) -> ExportResult<String> {
        let config = &gcodegen.m_config;
        let filament_diameter = config.float_at("filament_diameter", 0) as f32;
        let print_flow_ratio = config.float("print_flow_ratio") as f32;
        let z_offset = config.float("z_offset");
        let nozzle_diameter = self.m_nozzle_diameter as f32;
        let line_e_per_mm = e_per_mm(self.m_line_width, self.m_height_layer, nozzle_diameter, filament_diameter, print_flow_ratio)?;
        let number_e_per_mm = e_per_mm(self.m_number_line_width, self.m_height_layer, nozzle_diameter, filament_diameter, print_flow_ratio)?;
        // calib.cpp:250-256: the lines of the box extrude with the flow ratio of the first filament.
        let filament_flow_ratio = config.flow_float("filament_flow_ratio", ConfigFlowDomain::Filament, 0) as f32;
        let box_e_per_mm = e_per_mm(self.m_line_width, self.m_height_layer, nozzle_diameter, filament_diameter, filament_flow_ratio)?;
        self.base.orca = Some(OrcaDrawing { number_len: 5, line_e_per_mm: box_e_per_mm });

        let fast = self.base.speed_adjust(self.m_fast_speed as i32);
        let slow = self.base.speed_adjust(self.m_slow_speed as i32);
        // `y_pos + i * m_space_y` and `start_pa + i * step_pa` are fused.
        let y_pos = start_y;
        let space_y = self.m_space_y;
        let line_y = |i: i32| (i as f64).mul_add(space_y, y_pos);
        let pa_of = |i: i32| (i as f64).mul_add(step_pa, start_pa);

        let writer = &mut gcodegen.m_writer;
        let mut gcode = writer.travel_to_z(self.m_height_layer + z_offset, "", false);

        // prime line
        gcode += &writer.set_pressure_advance(0.0);
        let prime_x = start_x;
        gcode += &self.base.move_to(PointF::new(prime_x, line_y(num)), writer, "");
        gcode += &writer.set_speed(slow, "", "");
        gcode += &writer.draw_to_xy(PointF::new(prime_x, y_pos), line_e_per_mm * space_y * num as f64 * 1.2, "");

        let x1 = start_x + self.m_length_short;
        let x2 = x1 + self.m_length_long;
        let x3 = x2 + self.m_length_short;
        for i in 0..num {
            let y = line_y(i);
            gcode += &writer.set_pressure_advance(pa_of(i));
            gcode += &self.base.move_to(PointF::new(start_x, y), writer, "");
            gcode += &writer.set_speed(slow, "", "");
            gcode += &writer.draw_to_xy(PointF::new(x1, y), line_e_per_mm * self.m_length_short, "");
            gcode += &writer.set_speed(fast, "", "");
            gcode += &writer.draw_to_xy(PointF::new(x2, y), line_e_per_mm * self.m_length_long, "");
            gcode += &writer.set_speed(slow, "", "");
            gcode += &writer.draw_to_xy(PointF::new(x3, y), line_e_per_mm * self.m_length_short, "");

            if i == 0 {
                // Print extra anchor line
                gcode += &writer.set_pressure_advance(0.0);
                gcode += &writer.draw_to_xy(PointF::new(x3, line_y(num)), line_e_per_mm * space_y * num as f64 * 1.2, "");
            }
        }
        gcode += &writer.set_pressure_advance(0.0);

        if self.m_draw_numbers {
            // Orca: skip drawing indicator lines
            let box_start_x = x3 + self.m_line_width;
            let mut default_box_opt_args = DrawBoxOptArgs::new(2, self.m_height_layer, self.m_line_width, fast);
            default_box_opt_args.is_filled = true;
            let box_size = (self.base.number_spacing() * 8.0, (num + 1) as f64 * space_y);
            gcode += &self
                .base
                .draw_box(writer, box_start_x, start_y - space_y, box_size.0, box_size.1, default_box_opt_args)
                .map_err(|e| e.to_string())?;
            gcode += &writer.travel_to_z(self.m_height_layer.mul_add(2.0, z_offset), "", false);
            let mode = self.base.draw_digit_mode;
            for i in (0..num).step_by(2) {
                let (x, y) = (box_start_x + 3.0 + self.m_line_width, line_y(i) + space_y / 2.0);
                gcode += &self.base.draw_number(x, y, pa_of(i), mode, self.m_number_line_width, number_e_per_mm, 3600.0, writer);
            }
        }
        Ok(gcode)
    }
}

impl GCode<'_> {
    /// `print.calib_mode()`
    pub(crate) fn calib_mode(&self) -> CalibMode {
        self.print.live.calib_params.as_ref().map_or(CalibMode::None, |params| params.mode)
    }

    /// GCode.cpp:3366-3393: the lines that stand in for the objects of the print.
    pub(crate) fn pressure_advance_lines(&mut self, params: &CalibParams) -> ExportResult<String> {
        let mut gcode = String::new();
        let outer_accel = self.process_flow_value("outer_wall_acceleration");
        if outer_accel > 0.0 {
            gcode += &self.m_writer.set_print_acceleration((outer_accel + 0.5).floor() as u32);
        }
        let jerk = self.process_flow_value("outer_wall_jerk");
        if jerk > 0.0 {
            gcode += &self.m_writer.set_jerk_xy(jerk);
        }

        let mut pa_test = CalibPressureAdvanceLine::new(self);

        let mut fast_speed = find_optimal_pa_speed(self.print.full_print_config(), pa_test.m_line_width, pa_test.m_height_layer)?;
        let slow_speed = crate::extruder::cpp_max(10.0, fast_speed as f64 / 10.0);
        if (fast_speed as f64) < slow_speed + 5.0 {
            fast_speed = (slow_speed + 5.0) as f32;
        }
        pa_test.m_fast_speed = fast_speed as f64;
        pa_test.m_slow_speed = slow_speed;
        pa_test.m_draw_numbers = params.print_numbers;
        let count = ((params.end - params.start) / params.step).ceil() as i64 as i32 + 1;
        gcode += &pa_test.generate_test(self, params.start, params.step, count)?;
        Ok(gcode)
    }

    /// GCode.cpp:5483-5512: what a layer of a tower changes. The modes the command line has no name for (5494-5503, 5513-5553)
    /// are left out.
    pub(crate) fn calibration_layer_gcode(&mut self, print_z: f64) -> String {
        let print = self.print;
        let Some(params) = print.live.calib_params.as_ref() else { return String::new() };
        match params.mode {
            CalibMode::PATower => self.m_writer.set_pressure_advance((print_z as i32 as f64).mul_add(params.step, params.start)),
            CalibMode::TempTower => {
                let offset = (print_z / 10.001) as u32 * 5;
                self.m_writer.set_temperature((params.start - offset as f64) as u32, false, -1)
            }
            CalibMode::RetractionTower => {
                let length = crate::extruder::cpp_max(0.0, print_z - 0.4).floor().mul_add(params.step, params.start);
                self.m_writer.set_retraction_length(length);
                format!("; Calib_Retraction_tower: Z_HEIGHT: {}, length:{}\n", format_g(print_z, 6), format_g(length, 6))
            }
            _ => String::new(),
        }
    }
}
