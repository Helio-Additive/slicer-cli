//! `src/calib_args.cpp`: the calibration parameters of the `--calib-*` flags, and the pressure advance pattern.

use libslic3r::calib::{CalibMode, CalibParams, CalibPressureAdvance, CalibPressureAdvancePattern, ExtruderType, SuggestedConfigCalibPAPattern};
use libslic3r::config::{ConfigBase, ConfigOptionFloat, ConfigOptionFloats, ConfigOptionInt, ConfigOptionResolver};
use libslic3r::config_access::ConfigAccess;
use libslic3r::geometry::geometry::Vec3d;
use libslic3r::model::Model;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::triangle_mesh::make_cube;

/// calib_args.hpp 15-26 `CalibOptions`
#[derive(Debug, Clone, PartialEq)]
pub struct CalibOptions {
    /// The text of `--calib-mode`, empty without a calibration.
    pub mode: String,
    pub start: Option<f64>,
    pub end: Option<f64>,
    pub step: Option<f64>,
    pub extruder_id: i32,
    /// `--calib-no-numbers` turns them off.
    pub print_numbers: bool,
}

impl Default for CalibOptions {
    fn default() -> Self {
        Self { mode: String::new(), start: None, end: None, step: None, extruder_id: 0, print_numbers: true }
    }
}

/// calib_args.cpp 16-25 `parse_calib_mode`
fn parse_calib_mode(mode: &str) -> Result<CalibMode, String> {
    Ok(match mode {
        "" | "none" => CalibMode::None,
        "temp_tower" => CalibMode::TempTower,
        "retraction_tower" => CalibMode::RetractionTower,
        "pressure_advance_line" => CalibMode::PALine,
        "pressure_advance_pattern" => CalibMode::PAPattern,
        "pressure_advance_tower" => CalibMode::PATower,
        _ => return Err(format!("unknown --calib-mode '{mode}'")),
    })
}

/// calib_args.cpp 45-65 `default_sweep`: start, end and step of a mode.
fn default_sweep(mode: CalibMode) -> (f64, f64, f64) {
    match mode {
        CalibMode::TempTower => (240., 190., 5.),
        CalibMode::RetractionTower => (0., 2., 0.1),
        CalibMode::PALine | CalibMode::PATower => (0., 0.10, 0.002),
        CalibMode::PAPattern => (0., 0.08, 0.005),
        _ => (0., 0., 0.),
    }
}

/// calib_args.cpp 68-133 `build_calib_params`, or why the flags are refused.
pub fn build_calib_params(options: &CalibOptions) -> Result<CalibParams, String> {
    let mode = parse_calib_mode(&options.mode)?;
    let mut params = CalibParams { mode, ..CalibParams::default() };
    if mode == CalibMode::None {
        return Ok(params);
    }
    let sweep = default_sweep(mode);
    params.start = options.start.unwrap_or(sweep.0);
    params.end = options.end.unwrap_or(sweep.1);
    params.step = options.step.unwrap_or(sweep.2);
    params.extruder_id = options.extruder_id.max(0) as usize;
    params.print_numbers = options.print_numbers;

    let refused = |why: &str| Err(why.to_owned());
    // Only the pattern reads the extruder; the other modes calibrate the filament that prints.
    if params.extruder_id != 0 && mode != CalibMode::PAPattern {
        return refused("--calib-extruder-id is only honored by pressure_advance_pattern; other modes calibrate the model's current extruder");
    }
    if ![params.start, params.end, params.step].iter().all(|v| v.is_finite()) {
        return refused("--calib-start/--calib-end/--calib-step must be finite numbers");
    }
    if params.step <= 0. {
        return refused("--calib-step must be > 0");
    }
    if (params.end - params.start).abs() < params.step {
        return refused("--calib range (|end - start|) must be at least one --calib-step");
    }
    if matches!(mode, CalibMode::PALine | CalibMode::PAPattern | CalibMode::PATower) && params.end <= params.start {
        return refused("pressure-advance --calib-end must be greater than --calib-start (ascending sweep)");
    }
    if mode == CalibMode::TempTower && params.start <= params.end {
        return refused("temp_tower --calib-start must be greater than --calib-end (the tower descends from the start temperature)");
    }
    if mode == CalibMode::RetractionTower && params.start >= params.end {
        return refused("retraction_tower --calib-start must be less than --calib-end (the tower ascends from the start length)");
    }
    Ok(params)
}

/// calib_args.cpp 129-261 `apply_pa_pattern`, a port of BambuStudio's CalibUtils::calib_pa_pattern: the handle of the pattern in place
/// of the model, the settings of the pattern, and its G-code as custom G-code of the layers.
pub(crate) fn apply_pa_pattern(params: &CalibParams, config: &mut DynamicPrintConfig, model: &mut Model, is_bbl_machine: bool) -> anyhow::Result<()> {
    let extruder_id = params.extruder_id;
    let nozzles = if config.option("nozzle_diameter").is_some() { config.floats("nozzle_diameter") } else { &[] };
    let nozzle = f64::from(nozzles.get(extruder_id).or(nozzles.first()).map_or(0.4, |v| *v as f32));

    let suggested = SuggestedConfigCalibPAPattern::default();
    for (key, value) in suggested.float_pairs(nozzle) {
        config.set_key_value(&key, Box::new(ConfigOptionFloat::with_value(value)));
    }
    for (key, values) in &suggested.floats_pairs {
        config.set_key_value(key, Box::new(ConfigOptionFloats::from_values(values.clone())));
    }
    // The widths before the speed, which reads the width the pattern prints with.
    for (key, percent) in &suggested.nozzle_ratio_pairs {
        config.set_key_value(key, Box::new(ConfigOptionFloat::with_value(nozzle * percent / 100.)));
    }
    let (line_width, layer_height) = (config.get_abs_value("line_width")?, config.get_abs_value("layer_height")?);
    let wall_speed = CalibPressureAdvance::find_optimal_pa_speed(config, line_width, layer_height, extruder_id, extruder_id)?;
    let mut speeds = config.floats("outer_wall_speed").to_vec();
    let index = if extruder_id < speeds.len() { extruder_id } else { 0 };
    if let Some(speed) = speeds.get_mut(index) {
        *speed = f64::from(wall_speed);
    }
    config.set_key_value("outer_wall_speed", Box::new(ConfigOptionFloats::from_values(speeds)));
    for (key, value) in &suggested.int_pairs {
        config.set_key_value(key, Box::new(ConfigOptionInt::with_value(*value)));
    }
    config.set_deserialize_strict(&suggested.brim_pair().0, "no_brim", false)?;

    // The pattern is the whole print: the handle takes the place of the loaded model, and its size comes from the pattern.
    model.clear_objects();
    let object = model.add_object_with_mesh("pa_pattern_handle", "", make_cube(1., 1., 1.));
    object.config.set_key_value("extruder", Box::new(ConfigOptionInt::with_value(extruder_id as i32 + 1)));
    object.add_instance();

    let plate_origin = Vec3d::new(0., 0., 0.);
    let mut pattern = CalibPressureAdvancePattern::new(params.clone(), config, is_bbl_machine, model, &plate_origin)?;
    // A Bowden extruder of a Bambu Lab printer takes `M901 P` for `M900 K`.
    let is_bowden = |config: &DynamicPrintConfig| config.ints("extruder_type").get(extruder_id) == Some(&(ExtruderType::Bowden as i32));
    if is_bbl_machine && config.option("extruder_type").is_some() && is_bowden(config) {
        pattern.base.set_bbl_bowden_mode();
    }
    let handle = &mut model.objects[0].instances[0];
    handle.set_scaling_factor(&Vec3d::new(pattern.handle_xy_size(), pattern.handle_xy_size(), pattern.max_layer_z()));

    // The pattern in the middle of the bed, from the bed's first corner on, and the handle below it.
    let bed = if config.option("printable_area").is_some() { config.points("printable_area") } else { &[] };
    if bed.len() >= 4 {
        let middle = |low: f64, high: f64, size: f64| low + (high - low) / 2. - size / 2.;
        let x = middle(bed[0].x, bed[2].x, pattern.print_size_x());
        let y = middle(bed[0].y, bed[2].y, pattern.print_size_y());
        pattern.set_start_offset((x, y, 0.));
        handle.set_offset(&Vec3d::new(x, y - pattern.handle_spacing() - pattern.handle_xy_size(), 0.));
    }
    pattern.generate_custom_gcodes(config, is_bbl_machine, model, &plate_origin)?;
    Ok(())
}
