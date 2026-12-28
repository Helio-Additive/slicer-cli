//! OrcaSlicer's `calib.cpp`: the pressure advance line, and the speed it prints with. The drawing itself is the shared crate's
//! (`libslic3r::calib::CalibPressureAdvance`).

use crate::g_code::{ETags, ExportResult, GCode};
use crate::g_code_writer::GCodeWriter;
use crate::gcode::belt_kinematics::install_belt_kinematics;
use libslic3r::bounding_box::BoundingBoxf;
use libslic3r::calib::{CalibMode, CalibParams, CalibPressureAdvance, CalibWriter, DrawBoxOptArgs, FullDynamicPrintConfig, OrcaDrawing};
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::g_code_writer::format_g;
use libslic3r::libslic3r::EPSILON;
use libslic3r::geometry::{BoundingBoxF, PointF, Vec2d};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r_snapmaker::config_access::ConfigAccess;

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

/// Whether a calibration has its lines or its towers drawn with other pressure advance values (GCode.cpp:9829-9831).
pub(crate) fn is_pa_calib(mode: CalibMode) -> bool {
    matches!(mode, CalibMode::PALine | CalibMode::PAPattern | CalibMode::PATower)
}

/// calib.cpp:29-56 `CalibPressureAdvance::find_optimal_PA_speed`
fn find_optimal_pa_speed(config: &DynamicPrintConfig, mut line_width: f64, layer_height: f64, extruder_id: usize, filament_idx: usize) -> ExportResult<f32> {
    let general_suggested_min_speed = 100.0;
    let filament_max_volumetric_speed = config.float_at("filament_max_volumetric_speed", filament_idx);
    let nozzle_diameter = config.float_at("nozzle_diameter", extruder_id) as f32;
    if line_width <= 0.0 {
        line_width = Flow::auto_extrusion_width(FlowRole::Perimeter, nozzle_diameter as f64);
    }
    let pattern_line = Flow::new(line_width, layer_height, nozzle_diameter as f64).map_err(|e| e.to_string())?;
    let outer_wall_speed = config.float_at("outer_wall_speed", extruder_id);
    let speed = if general_suggested_min_speed < outer_wall_speed { outer_wall_speed } else { general_suggested_min_speed };
    let volumetric = filament_max_volumetric_speed / pattern_line.mm3_per_mm().map_err(|e| e.to_string())?;
    let pa_speed = if volumetric < speed { volumetric } else { speed };
    Ok(pa_speed.floor() as f32)
}

/// calib.hpp:263-302 `class CalibPressureAdvanceLine`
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
    /// calib.cpp:475-486
    pub fn new(gcodegen: &GCode<'_>) -> Self {
        // The test prints with the filament the G-code generator has selected, on that filament's extruder.
        let extruder_id = gcodegen.m_writer.filament().map_or(0, |filament| filament.extruder_id());
        let nozzle_diameter = gcodegen.m_config.float_at("nozzle_diameter", extruder_id);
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

    /// The bed the lines are placed on: of a delta printer the square inside of the circle.
    fn adjusted_bed(&self, gcodegen: &GCode<'_>, bed_ext: BoundingBoxf) -> BoundingBoxf {
        let mut bed_ext = bed_ext;
        // calib.cpp:533 `is_delta()`
        if gcodegen.m_config.points("printable_area").len() > 4 {
            let mut scaled = BoundingBoxF::new();
            scaled.merge_point(PointF::new(bed_ext.min.x, bed_ext.min.y));
            scaled.merge_point(PointF::new(bed_ext.max.x, bed_ext.max.y));
            self.base.delta_scale_bed_ext(&mut scaled);
            bed_ext.min = Vec2d::new(scaled.min.x, scaled.min.y);
            bed_ext.max = Vec2d::new(scaled.max.x, scaled.max.y);
        }
        bed_ext
    }

    /// calib.cpp:508-531. The X bounds of the pattern on the given bed.
    pub fn print_extents(&self, gcodegen: &GCode<'_>, bed_ext: BoundingBoxf) -> BoundingBoxf {
        let adjusted_bed = self.adjusted_bed(gcodegen, bed_ext);
        let bed_width = adjusted_bed.max.x - adjusted_bed.min.x;
        // m_length_long adjusts for narrow beds – exactly as in generate_test()
        let line_long = 40.0 + narrower_than_120(bed_width);
        let total_line_len = self.m_length_short.mul_add(2.0, line_long);
        let start_x = adjusted_bed.min.x + ((-2.0f64).mul_add(self.m_length_short, bed_width) - line_long - 20.0) / 2.0;
        let box_width = if self.m_draw_numbers { self.base.number_spacing() * 8.0 } else { 0.0 };

        // Y bounds are the full bed (the caller will inset them by -25)
        let mut extent = adjusted_bed;
        extent.min.x = start_x;
        extent.max.x = start_x + total_line_len + self.m_line_width + box_width;
        extent
    }

    /// calib.cpp:488-506
    pub fn generate_test(&mut self, gcodegen: &mut GCode<'_>, start_pa: f64, step_pa: f64, count: i32) -> ExportResult<String> {
        let bed_ext = self.adjusted_bed(gcodegen, BoundingBoxf::new_from_points_slice(gcodegen.m_config.points("printable_area")));
        let w = bed_ext.max.x - bed_ext.min.x;
        let h = bed_ext.max.y - bed_ext.min.y;
        let count = count.min(((h - 10.0) / self.m_space_y) as i32);

        self.m_length_long = 40.0 + narrower_than_120(w);

        let startx = bed_ext.min.x + ((-self.m_length_short).mul_add(2.0, w) - self.m_length_long - 20.0) / 2.0;
        let starty = bed_ext.min.y + (-(count as f64)).mul_add(self.m_space_y, h) / 2.0;
        self.print_pa_lines(gcodegen, startx, starty, start_pa, step_pa, count)
    }

    /// calib.cpp:535-622
    fn print_pa_lines(&mut self, gcodegen: &mut GCode<'_>, start_x: f64, start_y: f64, start_pa: f64, step_pa: f64, num: i32) -> ExportResult<String> {
        let z_offset = gcodegen.m_config.float("z_offset");
        // Extrude like a regular print with the selected filament: its diameter and flow ratio, times the print flow ratio.
        let print_flow_ratio = gcodegen.m_config.float("print_flow_ratio");
        let line_e_per_mm = |line_width: f64| -> ExportResult<f64> {
            let filament = gcodegen.m_writer.filament().ok_or("the pressure advance test has no filament")?;
            let mm3_per_mm = Flow::new(line_width, self.m_height_layer, self.m_nozzle_diameter).and_then(|flow| flow.mm3_per_mm()).map_err(|e| e.to_string())?;
            Ok(filament.e_per_mm(mm3_per_mm * print_flow_ratio))
        };
        let e_per_mm = line_e_per_mm(self.m_line_width)?;
        let number_e_per_mm = line_e_per_mm(self.m_number_line_width)?;

        let fast = self.base.speed_adjust(self.m_fast_speed as i32);
        let slow = self.base.speed_adjust(self.m_slow_speed as i32);
        let role = |gcodegen: &GCode<'_>, name: &str| format!(";{}{name}\n", gcodegen.tag(ETags::Role));
        let height = |gcodegen: &GCode<'_>, z: f64| format!(";{}{}\n", gcodegen.tag(ETags::Height), format_g(z, 6));
        let (custom, outer_wall) = (role(gcodegen, "Custom"), role(gcodegen, "Outer wall"));
        // `y_pos + i * m_space_y` and `start_pa + i * step_pa` are fused.
        let y_pos = start_y;
        let space_y = self.m_space_y;
        let line_y = |i: i32| (i as f64).mul_add(space_y, y_pos);
        let pa_of = |i: i32| (i as f64).mul_add(step_pa, start_pa);

        let mut gcode = gcodegen.m_writer.travel_to_z(self.m_height_layer + z_offset, "", false);
        gcode += &height(gcodegen, self.m_height_layer + z_offset);
        // Purge/first perimeter - acts as an anchor to the rest of the model
        gcode += &custom;
        let writer = &mut gcodegen.m_writer;
        gcode += &writer.set_pressure_advance(0.0, -1);
        let prime_x = start_x;
        gcode += &self.base.move_to(PointF::new(prime_x, line_y(num)), writer, "");
        gcode += &writer.set_speed(slow, "", "");
        gcode += &writer.draw_to_xy(PointF::new(prime_x, y_pos), e_per_mm * space_y * num as f64 * 1.2, "");

        let x1 = start_x + self.m_length_short;
        let x2 = x1 + self.m_length_long;
        let x3 = x2 + self.m_length_short;
        for i in 0..num {
            let y = line_y(i);
            gcode += &writer.set_pressure_advance(pa_of(i), -1);
            gcode += &self.base.move_to(PointF::new(start_x, y), writer, "");
            gcode += &custom;
            gcode += &writer.set_speed(slow, "", "");
            gcode += &writer.draw_to_xy(PointF::new(x1, y), e_per_mm * self.m_length_short, "");
            gcode += &outer_wall;
            gcode += &writer.set_speed(fast, "", "");
            gcode += &writer.draw_to_xy(PointF::new(x2, y), e_per_mm * self.m_length_long, "");
            gcode += &custom;
            gcode += &writer.set_speed(slow, "", "");
            gcode += &writer.draw_to_xy(PointF::new(x3, y), e_per_mm * self.m_length_short, "");

            if i == 0 {
                // Print extra anchor line
                gcode += &writer.set_pressure_advance(0.0, -1);
                gcode += &writer.draw_to_xy(PointF::new(x3, line_y(num)), e_per_mm * space_y * num as f64 * 1.2, "");
            }
        }
        gcode += &writer.set_pressure_advance(0.0, -1);

        if self.m_draw_numbers {
            // Orca: skip drawing indicator lines
            let box_start_x = x3 + self.m_line_width;
            let mut default_box_opt_args = DrawBoxOptArgs::new(2, self.m_height_layer, self.m_line_width, fast);
            // Draw box
            default_box_opt_args.is_filled = true;
            // same line width and height as the PA lines
            self.base.orca = Some(OrcaDrawing { number_len: 5, line_e_per_mm: e_per_mm });
            gcode += &role(gcodegen, "Bottom surface");
            let box_size = (self.base.number_spacing() * 8.0, (num + 1) as f64 * space_y);
            gcode += &self
                .base
                .draw_box(&mut gcodegen.m_writer, box_start_x, start_y - space_y, box_size.0, box_size.1, default_box_opt_args)
                .map_err(|e| e.to_string())?;
            // Ensure numbers are shown on the next layer in gcode processor, as in reality
            let numbers_z = self.m_height_layer.mul_add(2.0, z_offset);
            gcode += &format!(";{}\n", gcodegen.tag(ETags::LayerChange));
            gcode += &height(gcodegen, numbers_z);
            gcode += &role(gcodegen, "Top surface");
            gcode += &gcodegen.m_writer.travel_to_z(numbers_z, "", false);
            let mode = self.base.draw_digit_mode;
            for i in (0..num).step_by(2) {
                let (x, y) = (box_start_x + 3.0 + self.m_line_width, line_y(i) + space_y / 2.0);
                gcode += &self.base.draw_number(x, y, pa_of(i), mode, self.m_number_line_width, number_e_per_mm, 3600.0, &mut gcodegen.m_writer);
            }
        }
        Ok(gcode)
    }
}

/// `std::min(w - 120.0, 0.0)`
fn narrower_than_120(w: f64) -> f64 {
    if 0.0 < w - 120.0 {
        0.0
    } else {
        w - 120.0
    }
}

impl GCode<'_> {
    /// `print.calib_mode()`
    pub(crate) fn calib_mode(&self) -> CalibMode {
        self.print.live.calib_params.as_ref().map_or(CalibMode::None, |params| params.mode)
    }

    /// GCode.cpp:4617-4661: the lines that stand in for the objects of the print.
    pub(crate) fn pressure_advance_lines(&mut self, params: &CalibParams) -> ExportResult<String> {
        let mut gcode = format!(";{}\n", self.tag(ETags::LayerChange));
        if self.nozzle_float("outer_wall_acceleration") > 0.0 {
            let acceleration = (self.nozzle_float("outer_wall_acceleration") + 0.5).floor() as u32;
            gcode += &self.m_writer.set_print_acceleration(acceleration);
        }
        if self.nozzle_float("outer_wall_jerk") > 0.0 {
            let jerk = self.nozzle_float("outer_wall_jerk");
            gcode += &self.m_writer.set_jerk_xy(jerk);
        }

        let mut pa_test = CalibPressureAdvanceLine::new(self);

        // Cap the speed by the volumetric speed of the filament the test prints with, selected above.
        let filament = self.m_writer.filament().ok_or("the pressure advance test has no filament")?;
        let (extruder_id, config_index) = (filament.extruder_id(), filament.config_index() as usize);
        let mut fast_speed =
            find_optimal_pa_speed(self.print.full_print_config(), pa_test.m_line_width, pa_test.m_height_layer, extruder_id, config_index)?;
        let slow_speed = crate::extruder::cpp_max(10.0, fast_speed as f64 / 10.0);
        if (fast_speed as f64) < slow_speed + 5.0 {
            fast_speed = (slow_speed + 5.0) as f32;
        }
        pa_test.m_fast_speed = fast_speed as f64;
        pa_test.m_slow_speed = slow_speed;
        pa_test.m_draw_numbers = params.print_numbers;

        // ORCA-Belt: the PA line test draws directly on the build surface in logical bed coordinates — on a belt printer that
        // surface is the belt plane, not the slicing plane.
        let config = self.print.config();
        let belt_world_coords = config.boolean("belt_printer");
        if belt_world_coords {
            install_belt_kinematics(&mut self.m_writer, config, true);
        }
        let count = ((params.end - params.start) / params.step).ceil() as i64 as i32 + 1;
        gcode += &pa_test.generate_test(self, params.start, params.step, count)?;
        if belt_world_coords {
            install_belt_kinematics(&mut self.m_writer, config, false);
        }
        Ok(gcode)
    }

    /// GCode.cpp:6792-6856: what a layer of a tower changes. The modes the command line has no name for (6833-6847, 6857-6935)
    /// are left out.
    pub(crate) fn calibration_layer_gcode(&mut self, print_z: f64, layer_object_idx: usize) -> String {
        let print = self.print;
        let Some(params) = print.live.calib_params.as_ref() else { return String::new() };
        let object = &print.objects()[layer_object_idx];
        let belt_printer = self.m_config.boolean("belt_printer");
        // ORCA-Belt: on belt printers the calibration object is counter-rotated to stand upright in slicing space on top of a
        // support wedge, so its first layer starts above Z=0 (at its position along the belt) with support-only layers below
        // it. Reference the per-height calibration bands to the bottom of the object so they keep their designed meaning; on
        // regular printers the object base is at Z=0 and calib_z == print_z.
        let mut calib_z = print_z;
        if belt_printer {
            // Skip empty ghost layers the grid may produce below the object.
            if let Some(l) = object.layers.iter().find(|l| !l.lslices.is_empty()) {
                calib_z = print_z - (l.print_z - l.height);
            }
        }
        match params.mode {
            CalibMode::PATower => {
                let pa = self.interpolate_value_across_layers(params.start as f32, params.end as f32, params.step as f32);
                self.m_writer.set_pressure_advance(pa as f64, -1)
            }
            CalibMode::TempTower => {
                // Name the tool printing the tower: on a multi-tool printer a bare M104 goes to whichever tool the firmware
                // considers active.
                let tool = self.m_writer.filament().map_or(-1, |filament| filament.id() as i32);
                // ORCA-Belt: the sectioned variant prints each temperature as its own object in native belt orientation, with
                // the temperature encoded in the object name ("temp_230") — step per object instead of ramping per layer band.
                let name = || print.instances().iter().find(|instance| instance.object_idx == layer_object_idx).map(|instance| instance.model_object.name.as_str());
                let sectioned_temp = if belt_printer { name().and_then(sectioned_temperature) } else { None };
                let temperature = match sectioned_temp {
                    Some(temperature) => temperature,
                    None => self.interpolate_value_across_layers(params.start as f32, params.end as f32, 5.0) as u32,
                };
                self.m_writer.set_temperature(temperature, false, tool)
            }
            CalibMode::RetractionTower => {
                let length = crate::extruder::cpp_max(0.0, calib_z - 0.4).floor().mul_add(params.step, params.start);
                self.m_writer.set_retraction_length(length);
                format!("; Calib_Retraction_tower: Z_HEIGHT: {}, length:{}\n", format_g(calib_z, 6), format_g(length, 6))
            }
            _ => String::new(),
        }
    }

    /// GCode.cpp:10406-10438. Calculate the interpolated value for the current layer between start_value and end_value.
    /// Step > 0 splits the range into equal-width bands from first to last value (both inclusive).
    /// Step = 0 means gradual interpolation finishing at last value.
    fn interpolate_value_across_layers(&self, start_value: f32, end_value: f32, step: f32) -> f32 {
        // ORCA-Belt: counter-rotated calibration objects stand on a support wedge, so support-only layers below the object would
        // stretch a layer-index interpolation. Use the object's own Z span instead, so the value ramps across the test geometry
        // only.
        let belt_layer = self.m_layer.filter(|_| self.m_config.boolean("belt_printer"));
        let layers = &self.print.objects()[self.m_layer_object_idx].layers;
        let ratio = if let (Some(layer), Some(front), Some(back)) = (belt_layer, layers.first(), layers.last()) {
            // Skip empty ghost layers the grid may produce below the object.
            let z_min = layers.iter().find(|l| !l.lslices.is_empty()).unwrap_or(front).print_z;
            let z_max = back.print_z;
            if layer.print_z <= z_min + EPSILON || z_max - z_min <= EPSILON {
                return start_value;
            }
            crate::extruder::cpp_min(1.0, (layer.print_z - z_min) / (z_max - z_min)) as f32
        } else if self.m_layer_index <= 1 {
            return start_value;
        } else {
            self.m_layer_index as f32 / (self.m_layer_count as f32 - 1.0)
        };
        if step > 0.0 {
            // Discrete equal-width bands. band is clamped to the last band so the result can't overshoot the range:
            // at the top layer ratio * n_bands == n_bands, which would otherwise index one band past the end.
            let n_bands = ((end_value - start_value).abs() / step).round() as i32 + 1;
            let band = (n_bands - 1).min((ratio * n_bands as f32) as i32);
            let sign = if end_value >= start_value { 1.0f32 } else { -1.0 };
            return (sign * band as f32).mul_add(step, start_value);
        }
        ratio.mul_add(end_value - start_value, start_value)
    }
}

/// `sscanf(name, "temp_%d", &sectioned_temp) == 1 && sectioned_temp > 0`
fn sectioned_temperature(name: &str) -> Option<u32> {
    let number = name.strip_prefix("temp_")?.trim_start();
    let digits = number.strip_prefix('+').unwrap_or(number);
    let end = digits.find(|c: char| !c.is_ascii_digit()).unwrap_or(digits.len());
    digits[..end].parse().ok().filter(|&temperature| temperature > 0)
}
