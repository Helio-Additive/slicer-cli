//! `src/calib_args.cpp`: the calibration parameters of the `--calib-*` flags.
//!
//! `apply_pa_pattern` (calib_args.cpp 135-261) is not here yet: `pressure_advance_pattern` is refused.
use libslic3r::calib::{CalibMode, CalibParams};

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
