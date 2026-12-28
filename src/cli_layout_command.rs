//! The two layout commands of the command line (cli_layout_command.cpp): they arrange the models of a request and slice nothing.

use std::path::Path;
use std::rc::Rc;

use libslic3r::app_slice::nlohmann_to_chars::dump;
use libslic3r::app_slice::settings_file::{value_text, PROFILE_METADATA};
use libslic3r::arrange::{ArrangeParams, ArrangePolygons};
use libslic3r::config::{nlohmann_json_parse_strict, ConfigBase, ConfigOptionResolver, ConfigSubstitutionContext, ForwardCompatibilitySubstitutionRule};
use libslic3r::libslic3r::scaling_factor;
use libslic3r::model::Model;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use serde_json::{json, Value};

use crate::layout_plan::{self, outline_center, scaled, LayoutError, ReadStop};
use crate::nlohmann::{bool_of, double_or, float_of, text_of, value};

/// cli_layout_command.cpp:58-146 `run_layout_plan_command`: the request from the input file, or from stdin.
pub(crate) fn run_layout_plan_command(input_file: &str) -> u8 {
    layout_plan::install_cancellation_handler();
    let answer = read_request(Some(input_file).filter(|file| !file.is_empty())).and_then(|request| layout_plan::parse_input(&request));
    match answer {
        Ok(problem) => layout_plan::run_layout_plan(&problem),
        Err(error) => error.report(),
    }
}

fn read_request(input_file: Option<&str>) -> Result<Value, LayoutError> {
    let input_data = layout_plan::read_cancellable(input_file).map_err(|stop| match stop {
        ReadStop::OpenCancelled => LayoutError::cancelled("cancelled during input open"),
        ReadStop::ReadCancelled => LayoutError::cancelled("cancelled during input read"),
        ReadStop::OpenFailed => LayoutError::input("cannot open --input file"),
        ReadStop::ReadFailed => LayoutError::input("failed to read input stream"),
    })?;
    let request = nlohmann_json_parse_strict(&input_data);
    if layout_plan::is_cancelled() {
        return Err(LayoutError::cancelled("cancelled during input read"));
    }
    request.map_err(|what| LayoutError::input(format!("JSON parse error: {what}")))
}

/// cli_layout_command.cpp:148-267 `run_layout_command`: the older form of a request.
pub(crate) fn run_layout_command(layout_json_file: &str) -> u8 {
    match arrange_layout(layout_json_file) {
        Ok(answer) => {
            println!("{}", dump(&answer));
            0
        }
        Err(why) => {
            eprintln!("{why}");
            1
        }
    }
}

/// cli_json_config.cpp:247-291 `load_json_config` and cli_named_presets.cpp:89-150 `apply_file_inherits`, both without a word of what
/// they do: the settings of a profile, and then those of its parents with its own over them.
fn load_profile(path: &str, config: &mut DynamicPrintConfig) -> bool {
    let Ok(text) = std::fs::read(path) else {
        eprintln!("Error: Cannot open config file: {path}");
        return false;
    };
    let json = match nlohmann_json_parse_strict(&text) {
        Ok(json) => json,
        Err(what) => {
            eprintln!("Error parsing JSON config: {what}");
            return false;
        }
    };
    let mut loaded = DynamicPrintConfig::new();
    let mut substitutions = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::EnableSilent);
    let (mut key_values, mut reason) = (std::collections::BTreeMap::new(), String::new());
    loaded.load_from_json_with_context(path, &mut substitutions, false, &mut key_values, &mut reason);
    if reason.is_empty() {
        // As in the C++ programs, a value that does not fit leaves the rest.
        let _ = config.apply(&loaded, true);
    }
    let mut substitutions = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::Enable);
    for (key, value) in json.as_object().into_iter().flatten().filter(|(key, _)| !PROFILE_METADATA.contains(&key.as_str())) {
        let text = value_text(key, value);
        if !text.is_empty() && text != "nil" {
            let _ = config.set_deserialize(key, &text, &mut substitutions, false);
        }
    }
    let profiles = crate::engine_cli::printer::profiles_dir();
    if let Some(with_parents) = profiles.and_then(|root| crate::desktop_presets::inherited_settings(&root, Path::new(path))) {
        let _ = config.apply(&with_parents, true);
    }
    true
}

fn bool_or(j: &Value, key: &str, default: bool) -> Result<bool, String> {
    value(j, key)?.map_or(Ok(default), bool_of)
}

/// A value of the wrong type ends the C++ programs with an exception that nothing catches; here its text is the refusal.
fn arrange_layout(layout_json_file: &str) -> Result<Value, String> {
    let text = std::fs::read(layout_json_file).map_err(|_| format!("Cannot open layout JSON: {layout_json_file}"))?;
    let lj = nlohmann_json_parse_strict(&text).map_err(|what| format!("Failed to parse layout JSON: {what}"))?;
    let profiles_dir = value(&lj, "profilesDir")?.map_or(Ok(""), text_of)?.trim_end_matches('/');

    let mut cfg = DynamicPrintConfig::new();
    if let Some(profiles) = lj.get("profiles") {
        if profiles_dir.is_empty() {
            return Err("profilesDir is required when profiles is specified".to_owned());
        }
        for path in crate::nlohmann::elements(profiles) {
            let path = text_of(path)?;
            if !load_profile(&format!("{profiles_dir}/{path}"), &mut cfg) {
                return Err(format!("Failed to load profile: {path}"));
            }
        }
    }
    let engine = libslic3r::engine::engine();
    let mut params = ArrangeParams::default();
    params.bed_shrink_x = engine.arrange_bed_shrink(false);
    params.bed_shrink_y = params.bed_shrink_x;
    // Arrange.hpp of OrcaSlicer and Snapmaker Orca: the default progress function prints.
    params.progressind = None;
    if engine.arrange_tells_packed_items() {
        params.progressind = Some(Rc::new(|st: u32, name: &str| println!("st={st}, {name}")));
    }
    let stated = cfg.option("extruder_clearance_max_radius").and_then(|option| option.get_float().ok());
    params.cleareance_radius = stated.unwrap_or(1.) as f32;
    if params.cleareance_radius < 1. {
        params.cleareance_radius = value(&lj, "clearanceRadiusMm")?.map_or(Ok(68.), float_of)?;
    }

    // Load all STLs into a single Model (one ModelObject per STL)
    let mut model = Model::new();
    let objects = lj.get("objects").and_then(Value::as_array).ok_or("objects must be a JSON array")?;
    for object in objects {
        if !object.is_object() {
            return Err("each object entry must be a JSON object".to_owned());
        }
        let stl = value(object, "stl")?.map_or(Ok(""), text_of)?;
        if stl.is_empty() {
            continue;
        }
        let loaded = crate::cli_model_load::load_layout_model(stl).map_err(|what| format!("Failed to load {stl}: {what}"))?;
        for object in &loaded.objects {
            let object = model.add_object_clone(object);
            if object.instances.is_empty() {
                object.add_instance();
            }
        }
    }
    params.min_obj_distance = scaled(double_or(&lj, "spacingMm", 10.)?);
    params.allow_rotations = bool_or(&lj, "allowRotations", true)?;
    params.do_final_align = bool_or(&lj, "doFinalAlign", true)?;

    let mut input = engine.get_arrange_polys(&model, &mut Vec::new());
    // The nester passes over an item without a bed.
    for item in &mut input {
        item.bed_idx = 0;
    }
    engine.arrange_update_params(&mut params, &cfg, &input);
    engine.arrange_update_selected_items(&mut input, &cfg, &mut params);
    let bed = engine.arrange_shrunk_bed(&cfg, &params);
    // The box that stands for a bed without an end is as large as the coordinates of the engine allow. OrcaSlicer and Snapmaker Orca
    // have 64-bit ones, and the ported nester counts in Bambu Studio's 32 bits.
    if bed.is_empty() && !input.is_empty() && crate::engine_choice::current().name != "bambu" {
        return Err("slicer_cli-rust does not arrange without a bed on this engine yet: give profilesDir and profiles with a machine profile.".to_owned());
    }
    engine.arrange(&mut input, &ArrangePolygons::new(), &bed, &params);

    let placements: Vec<Value> = input
        .iter()
        .map(|item| {
            let (cx, cy) = outline_center(&item.transformed_poly().contour);
            json!({"name": item.name, "bed_idx": item.bed_idx, "x_mm": item.translation.x as f64 * scaling_factor(),
                "y_mm": item.translation.y as f64 * scaling_factor(), "rotation_deg": item.rotation * 180. / std::f64::consts::PI,
                "cx_mm": cx, "cy_mm": cy})
        })
        .collect();
    Ok(json!({"engine": crate::engine_choice::current().name, "placements": placements}))
}
