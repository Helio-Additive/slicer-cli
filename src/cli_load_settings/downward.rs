//! `--downward-check`: the printers of cli_load_settings.cpp:3405-3645, and what a plate that prints on each has to be like.

use super::{fail, float_value, full_preset_path, load_settings_file, resources_dir, vals, ProjectFacts, StepError, StepResult};
use crate::cli_named_presets::{is_bambu, strings};
use libslic3r::app_slice::{emit_event, plate_checks::PlateRefusal, DownwardPrinters, DownwardTarget};
use libslic3r::config::{ConfigBase, ConfigOptionFloatsNullable, ConfigOptionPoints, ConfigOptionPointsGroups, ConfigOptionResolver};
use libslic3r::geometry::{Vec2d, Vec3d};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::utils::CLI_CONFIG_FILE_ERROR;
use serde_json::{json, Value};
use std::path::Path;

/// cli_load_settings.hpp `DownwardPrinter` (printer_plate_info_t, BambuStudio.hpp 82-105), beyond what [`DownwardTarget`] has.
#[derive(Default)]
struct Printer {
    printable: (i32, i32, i32),
    exclude: (i32, i32),
    wrapping: (i32, i32),
    shared: (f64, f64, f64),
    height_to_lid: f32,
    height_to_rod: f32,
    clearance_radius: f32,
    distance_to_rod: f32,
}

/// cli_load_settings.cpp:3407-3440 `shared_extruder_box`: the shared area of a printer with several extruders, the bed cut by every
/// extruder's printable area, and the lowest extruder height (BambuStudio.cpp 4728-4756, 4258-4280; OrcaSlicer.cpp 4067-4093).
fn shared_extruder_box(config: &DynamicPrintConfig, width: i32, depth: i32, height: f64) -> Option<(f64, f64, f64)> {
    let areas = config.option("extruder_printable_area")?.as_any().downcast_ref::<ConfigOptionPointsGroups>()?;
    let heights = config.option("extruder_printable_height")?.as_any().downcast_ref::<ConfigOptionFloatsNullable>()?;
    if areas.values.is_empty() || heights.values.len() != areas.values.len() {
        return None;
    }
    // `Point(double, double)`: std::lrint in Bambu Studio's Point.hpp, std::round in OrcaSlicer's.
    let whole = |v: f64| if is_bambu() { v.round_ties_even() } else { v.round() } as i64;
    let (mut min, mut max, mut lowest) = ((0, 0), (i64::from(width), i64::from(depth)), height);
    for (area, &extruder_height) in areas.values.iter().zip(&heights.values) {
        let corners = |of: fn(&Vec2d) -> f64| {
            let whole = area.iter().map(|point| whole(of(point)));
            (whole.clone().min().unwrap_or(0), whole.max().unwrap_or(0))
        };
        let ((left, right), (front, back)) = (corners(|p| p.x), corners(|p| p.y));
        min = (min.0.max(left), min.1.max(front));
        max = (max.0.min(right), max.1.min(back));
        if lowest > extruder_height {
            lowest = extruder_height;
        }
    }
    Some(((max.0 - min.0) as f64, (max.1 - min.1) as f64, lowest))
}

/// cli_load_settings.cpp:3442-3464 `downward_list_from_cli_config` (load_downward_settings_list_from_config, BambuStudio.cpp
/// 1440-1488; OrcaSlicer.cpp 1119-1167): the printer's list in cli_config.json.
fn downward_list_from_cli_config(printer_name: &str, printer_model: &str) -> Vec<String> {
    let read = || -> Option<Vec<String>> {
        let text = std::fs::read_to_string(format!("{}/profiles/BBL/cli_config.json", resources_dir())).ok()?;
        let root: Value = serde_json::from_str(&text).ok()?;
        let list = root.get("printer")?.get(printer_model).filter(|_| !printer_model.is_empty())?.get("downward_check")?.get(printer_name)?;
        serde_json::from_value(list.clone()).ok()
    };
    read().unwrap_or_default()
}

/// cli_nozzle_diameter.cpp:133-153 `machine_max_nozzle_count`
fn machine_max_nozzle_count(config: &DynamicPrintConfig) -> usize {
    let counts = vals::<i32>(config, "extruder_max_nozzle_count").map(Vec::as_slice).unwrap_or_default();
    let total: i32 = counts.iter().filter(|&&count| count > 0 && count != i32::MAX).sum();
    if total > 0 {
        return total as usize;
    }
    vals::<f64>(config, "nozzle_diameter").map_or(0, |diameters| diameters.iter().filter(|&&diameter| diameter > 0.).count()).max(1)
}

/// The width and the depth from the first corner to the third, in whole millimetres; `None` for fewer than four corners.
fn corners_size(config: &mut DynamicPrintConfig, key: &str) -> StepResult<Option<(i32, i32)>> {
    let area = config.option_mut(key, true)?.and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionPoints>());
    let Some([first, _, third, _, ..]) = area.map(|area| area.values.as_slice()) else { return Ok(None) };
    Ok(Some(((third.x - first.x) as i32, (third.y - first.y) as i32)))
}

/// cli_load_settings.cpp:3466-3553 `load_downward_printers`: the machine files of `--downward-settings`, or with none the printer's
/// list in cli_config.json read from the machine_full folder.
fn read_downward_printers(given: &[String], facts: &ProjectFacts, profiles_dir: &str) -> StepResult<(Vec<DownwardTarget>, Vec<Printer>)> {
    let (mut targets, mut printers) = (Vec::new(), Vec::new());
    let use_default = given.is_empty();
    let listed = if use_default { downward_list_from_cli_config(&facts.current_printer_system_name, &facts.current_printer_model) } else { given.to_vec() };
    for file in &listed {
        let path = if use_default { full_preset_path("machine_full", file) } else { file.clone() };
        if use_default && !Path::new(&path).exists() {
            emit_event(&json!({"event": "preset_warning", "tag": "SystemPresetFileMissing", "path": path,
                "message": format!("--downward-check: no system file for printer '{file}'; it is left out of the check")}));
            continue;
        }
        let read = load_settings_file(profiles_dir, &path)
            .map_err(|StepError { code, message }| StepError { code, message: format!("--downward-settings: {message}") })?;
        if read.r#type != "machine" || read.from != "system" {
            return fail(
                CLI_CONFIG_FILE_ERROR,
                format!("--downward-settings: {path} is not a system machine file; give a system machine preset from the package's profiles"),
            );
        }
        let mut config = read.config;
        let mut target = DownwardTarget { name: read.name, max_nozzle_count: 1, extruder_count: 1, ..Default::default() };
        let mut printer = Printer::default();
        if is_bambu() {
            target.max_nozzle_count = machine_max_nozzle_count(&config);
            // BambuStudio.cpp 5605-5611 at 7aff212.
            if let Some(nozzles) = vals::<f64>(&config, "nozzle_diameter").filter(|nozzles| !nozzles.is_empty()) {
                target.extruder_count = nozzles.len() as i32;
            }
            target.handle_hotend_as_extruder = super::bool_value(&config, "handle_hotend_as_extruder").unwrap_or(false);
            // machine_supports_tpu285 (BambuStudio.cpp 1550-1566 at 7aff212).
            target.supports_tpu285 = strings(&config, "printer_extruder_variant").iter().any(|variant| variant.contains("TPU285"));
        }
        if let Some((width, depth)) = corners_size(&mut config, "printable_area")? {
            let height = if config.has("printable_height") { float_value(&config, "printable_height").unwrap_or(0.) as i32 } else { 0 };
            printer.printable = (width, depth, height);
        }
        printer.exclude = corners_size(&mut config, "bed_exclude_area")?.unwrap_or_default();
        printer.wrapping = corners_size(&mut config, "wrapping_exclude_area")?.unwrap_or_default();
        let (width, depth, height) = printer.printable;
        printer.shared = shared_extruder_box(&config, width, depth, f64::from(height)).unwrap_or_default();
        if is_bambu() {
            // The clearances, for print-by-object plates (BambuStudio.cpp 4765-4775).
            let clearance = |key: &str| float_value(&config, key).unwrap_or(0.) as f32;
            printer.height_to_lid = clearance("extruder_clearance_height_to_lid");
            printer.height_to_rod = clearance("extruder_clearance_height_to_rod");
            printer.clearance_radius = clearance("extruder_clearance_max_radius");
            printer.distance_to_rod = clearance("extruder_clearance_dist_to_rod");
        }
        targets.push(target);
        printers.push(printer);
    }
    Ok((targets, printers))
}

/// The printers of `--downward-check` for a project whose file states `file`.
pub(crate) fn load_downward_printers(given: &[String], file: &DynamicPrintConfig) -> anyhow::Result<DownwardPrinters> {
    let facts = ProjectFacts::read(file)?;
    let exclude = file.option("bed_exclude_area").and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionPoints>());
    let old_exclude_area_empty = exclude.is_none_or(|area| area.values.is_empty());
    let profiles_dir = crate::cli_named_presets::this_engine_profiles_dir().unwrap_or_default();
    let (targets, printers) = read_downward_printers(given, &facts, &profiles_dir.to_string_lossy())
        .map_err(|StepError { code, message }| PlateRefusal { text: format!("Error: {message}"), sentence: message, code })?;
    let fits = move |number: usize, size: Vec3d, is_sequence: bool, config: &DynamicPrintConfig, has_support: bool| {
        fits(&printers[number], size, is_sequence, config, &facts, old_exclude_area_empty, has_support)
    };
    Ok(DownwardPrinters { targets, fits: Box::new(fits), says_taint: is_bambu() })
}

/// cli_load_settings.cpp:3555-3645 `downward_failures`, for one printer: whether the plate fits it.
fn fits(
    printer: &Printer, size: Vec3d, is_sequence: bool, config: &DynamicPrintConfig, facts: &ProjectFacts, old_exclude_area_empty: bool, has_support: bool,
) -> bool {
    const DOWNWARD_CHECK_MARGIN: i32 = 10; // BambuStudio.hpp 20
    let bambu = is_bambu();
    // This printer's clearances and shared area (BambuStudio.cpp 4227-4280).
    let own = |key: &str| float_value(config, key).unwrap_or(0.);
    let (width, depth) = super::printable_size(config);
    // BambuStudio.cpp 4819-4836.
    if bambu && is_sequence {
        let (radius, to_rod) = (f64::from(printer.clearance_radius), f64::from(printer.height_to_rod));
        let (to_lid, from_rod) = (f64::from(printer.height_to_lid), f64::from(printer.distance_to_rod));
        let known = radius > 0. && to_rod > 0. && to_lid > 0. && from_rod > 0.;
        if !known
            || own("extruder_clearance_max_radius") < radius
            || own("extruder_clearance_height_to_rod") > to_rod
            || own("extruder_clearance_height_to_lid") > to_lid
            || own("extruder_clearance_dist_to_rod") < from_rod
        {
            return false;
        }
    }
    // BambuStudio.cpp 4830-4837; OrcaSlicer.cpp 4125-4134.
    let (printable_width, printable_depth, printable_height) = printer.printable;
    if size.z > f64::from(printable_height) || size.y > f64::from(printable_depth) || size.x > f64::from(printable_width) {
        return false;
    }
    // Single to multiple extruders (BambuStudio.cpp 4838-4847).
    let shared = printer.shared;
    if bambu && shared.0 > 0. && shared.1 > 0. && shared.2 > 0. && (size.z > shared.2 || size.y > shared.1 || size.x > shared.0) {
        let own_shared = shared_extruder_box(config, width, depth, own("printable_height")).map_or(0., |shared| shared.0);
        if own_shared == 0. {
            return false;
        }
    }
    if printer.exclude.0 > 0 {
        let (mut real_width, mut real_depth) = (printable_width - printer.exclude.0, printable_depth - printer.exclude.1);
        let over = |real_width: i32, real_depth: i32| (size.x > f64::from(real_width), size.y > f64::from(real_depth));
        let fails = if bambu {
            // BambuStudio.cpp 4848-4862: either side over, with a margin for a supported plate from a bigger bed without an excluded
            // area. The file's printable size, else this printer's (BambuStudio.cpp 4252-4255).
            let old_width = if facts.old_printable_width > 0 { facts.old_printable_width } else { width };
            let old_depth = if facts.old_printable_depth > 0 { facts.old_printable_depth } else { depth };
            if has_support && old_width > real_width && old_depth > real_depth && old_exclude_area_empty {
                real_width -= DOWNWARD_CHECK_MARGIN;
                real_depth -= DOWNWARD_CHECK_MARGIN;
            }
            let (wide, deep) = over(real_width, real_depth);
            wide || deep
        } else {
            // OrcaSlicer.cpp 4135-4145: both sides over.
            let (wide, deep) = over(real_width, real_depth);
            wide && deep
        };
        if fails {
            return false;
        }
    }
    // BambuStudio.cpp 4863-4875; OrcaSlicer.cpp 4146-4157.
    let wraps = super::bool_value(config, "enable_wrapping_detection").unwrap_or(false);
    !(wraps && printer.wrapping.0 > 0 && size.y > f64::from(printable_depth - printer.wrapping.1))
}
