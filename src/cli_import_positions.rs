//! src/cli_import_positions.cpp: `--import-positions`, a project's objects and prime towers placed as a positions file of the
//! desktop's arrangement has them. Only Bambu Studio's command line has it.

use std::collections::HashMap;

use libslic3r::app_slice::cli_plate_plan::{ProjectPlates, MAX_PLATE_COUNT};
use libslic3r::app_slice::{emit_event, run_steps::RunStepRefusal};
use libslic3r::config::{nlohmann_json_parse, nlohmann_type_name, ConfigOptionBool, ConfigOptionFloats, ConfigOptionResolver, ConfigOptionString};
use libslic3r::geometry::{geometry::Vec3d, Vec2d};
use libslic3r::model::Model;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::utils::{CLI_DATA_FILE_ERROR, CLI_FILE_NOTFOUND, CLI_INVALID_PARAMS};
use serde_json::{json, Value};

use crate::cli_command_line::PartCOptions;

/// The flags that place the objects themselves.
const CONFLICT_OPTS: [&str; 15] = [
    "arrange", "orient", "rotate", "rotate_x", "rotate_y", "scale", "repetitions", "convert_unit", "assemble", "ensure_on_bed", "clone_objects",
    "load_assemble_list", "allow_rotations", "allow_multicolor_oneplate", "avoid_extrusion_cali_region",
];

/// `json::value(key, default)`: the value under `key`, `None` without one. Only an object has it.
fn value<'a>(j: &'a Value, key: &str) -> Result<Option<&'a Value>, String> {
    match j {
        Value::Object(map) => Ok(map.get(key)),
        _ => Err(format!("[json.exception.type_error.306] cannot use value() with {}", nlohmann_type_name(j))),
    }
}

fn wrong_type(wanted: &str, j: &Value) -> String {
    format!("[json.exception.type_error.302] type must be {wanted}, but is {}", nlohmann_type_name(j))
}

/// `get<std::string>()`
fn text_of(j: &Value) -> Result<&str, String> {
    j.as_str().ok_or_else(|| wrong_type("string", j))
}

/// `get<double>()`
fn double_of(j: &Value) -> Result<f64, String> {
    j.as_f64().ok_or_else(|| wrong_type("number", j))
}

/// `get<int>()`: a number is cut to an int, and a boolean is one too.
fn int_of(j: &Value) -> Result<i32, String> {
    match j {
        Value::Bool(on) => Ok(i32::from(*on)),
        Value::Number(number) => Ok(match number.as_i64().or_else(|| number.as_u64().map(|v| v as i64)) {
            Some(whole) => whole as i32,
            None => number.as_f64().unwrap_or(0.) as i32,
        }),
        _ => Err(wrong_type("number", j)),
    }
}

/// `get<bool>()`
fn bool_of(j: &Value) -> Result<bool, String> {
    j.as_bool().ok_or_else(|| wrong_type("boolean", j))
}

fn int_or(j: &Value, key: &str, default: i32) -> Result<i32, String> {
    value(j, key)?.map_or(Ok(default), int_of)
}

fn double_or(j: &Value, key: &str, default: f64) -> Result<f64, String> {
    value(j, key)?.map_or(Ok(default), double_of)
}

/// The elements a range-based loop over `j` visits.
fn elements(j: &Value) -> Vec<&Value> {
    match j {
        Value::Null => Vec::new(),
        Value::Array(items) => items.iter().collect(),
        Value::Object(map) => map.values().collect(),
        _ => vec![j],
    }
}

/// `import_positions`: the number of plates the run has then, `None` when the flag names no file. `project` holds the plates of a
/// project file.
pub(crate) fn import_positions(
    options: &PartCOptions, project: Option<&ProjectPlates<'_>>, model: &mut Model, config: &mut DynamicPrintConfig,
) -> Result<Option<usize>, RunStepRefusal> {
    let json_path = options.import_positions.as_str();
    if json_path.is_empty() {
        return Ok(None);
    }
    let refuse = |code: i32, message: String| Err(RunStepRefusal::new(code, format!("--import-positions{message}")));
    let Some(project) = project.filter(|project| project.is_bbl_3mf) else {
        return refuse(CLI_INVALID_PARAMS, " places the objects of a Bambu Studio project 3MF; this input is not one".into());
    };
    let given = |key: &str| if key == "allow_rotations" { options.allow_rotations_given } else { options.given_flag(key) };
    if let Some(key) = CONFLICT_OPTS.into_iter().find(|key| given(key)) {
        let flag = key.replace('_', "-");
        return refuse(CLI_INVALID_PARAMS, format!(" cannot be used together with --{flag}: the file gives every object's place; drop one of the two"));
    }
    if !std::path::Path::new(json_path).exists() {
        return refuse(CLI_FILE_NOTFOUND, format!(": cannot find {json_path}; check the file's path"));
    }
    if model.objects.is_empty() {
        return refuse(CLI_INVALID_PARAMS, ": the project has no objects to place".into());
    }
    let Ok(file) = std::fs::File::open(json_path) else {
        return refuse(CLI_DATA_FILE_ERROR, format!(": failed to open the positions file {json_path}"));
    };
    // A stream over a folder opens and gives nothing.
    let mut data = Vec::new();
    let _ = std::io::Read::read_to_end(&mut { file }, &mut data);
    let root = match nlohmann_json_parse(&data) {
        Ok(root) => root,
        Err((_, what)) => return refuse(CLI_DATA_FILE_ERROR, format!(": failed to parse the positions file: {what}")),
    };
    let is_positions = root.get("type").and_then(Value::as_str) == Some("bbs_arrange_config");
    let Some(plates) = root.get("plates").and_then(Value::as_array).filter(|_| is_positions) else {
        return refuse(CLI_DATA_FILE_ERROR, format!(": {json_path} is not a valid arrange positions file (type bbs_arrange_config, with a list of plates)"));
    };
    let printer_model = config.option("printer_model").and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionString>()).map_or("", |opt| opt.value.as_str());
    let json_printer_model = match root.get("printer_model").map(text_of) {
        None => "",
        Some(Ok(text)) => text,
        // The C++ reads it outside of its try: nothing before the plate's own catches the exception.
        Some(Err(what)) => return Err(RunStepRefusal::new(libslic3r::utils::CLI_SLICING_ERROR, what)),
    };
    if !json_printer_model.is_empty() && !printer_model.is_empty() && json_printer_model != printer_model {
        return refuse(
            CLI_INVALID_PARAMS,
            format!(": printer model mismatch: the positions file has '{json_printer_model}', but the current printer model is '{printer_model}'"),
        );
    }
    let (applied, missing, plate_count) = match apply_positions(&root, plates, project.plate_count(), model, config) {
        Ok(done) => done,
        Err(what) => return refuse(CLI_DATA_FILE_ERROR, format!(": failed to read the positions file: {what}")),
    };
    emit_event(&json!({
        "applied": applied,
        "event": "arranged",
        "message": format!("--import-positions placed {applied} instance(s); {missing} entr{} of the file matched no object", if missing == 1 { "y" } else { "ies" }),
        "missing": missing,
        "path": json_path,
        "tag": "PositionsImported",
    }));
    Ok(Some(plate_count))
}

/// cli_import_positions.cpp 79-160: how many instances were placed, how many entries matched none, and the plates of the run.
fn apply_positions(
    root: &Value, plates: &[Value], file_plates: usize, model: &mut Model, config: &mut DynamicPrintConfig,
) -> Result<(i32, i32, usize), String> {
    let wanted = usize::try_from(int_or(root, "plate_count", 1)?).unwrap_or(0);
    let plate_count = file_plates.max(wanted.min(MAX_PLATE_COUNT)).max(1);
    let mut uuid_to_obj = HashMap::new();
    let objects = std::mem::take(&mut model.objects);
    for (index, object) in objects.iter().enumerate() {
        let uuid = object.instances.first().map(|instance| instance.uuid.clone()).filter(|uuid| !uuid.is_empty());
        uuid_to_obj.insert(uuid.unwrap_or_else(|| model.get_object_backup_id(object).to_string()), index);
    }
    model.objects = objects;

    let (mut applied, mut missing) = (0, 0);
    for plate in plates {
        for entry in plate.get("objects").and_then(Value::as_array).into_iter().flatten() {
            let uuid = value(entry, "uuid")?.map_or(Ok(""), text_of)?;
            let object = uuid_to_obj.get(uuid).filter(|_| !uuid.is_empty());
            let (Some(&object), Some(instances)) = (object, entry.get("instances")) else {
                missing += 1;
                continue;
            };
            let object = &mut model.objects[object];
            for placed in elements(instances) {
                let index = int_or(placed, "instance_index", -1)?;
                let Some(instance) = usize::try_from(index).ok().and_then(|index| object.instances.get_mut(index)) else {
                    missing += 1;
                    continue;
                };
                let z = instance.get_offset().z;
                instance.set_offset(&Vec3d::new(double_or(placed, "position_x", 0.)?, double_or(placed, "position_y", 0.)?, z));
                let mut rotation = instance.get_rotation();
                rotation.z = double_or(placed, "rotation_z", 0.)?;
                instance.set_rotation(&rotation);
                instance.arrange_order = int_or(placed, "arrange_order", 0)?;
                if let Some(printable) = placed.get("printable") {
                    instance.printable = bool_of(printable)?;
                }
                object.invalidate_bounding_box();
                applied += 1;
            }
        }
    }

    let mut towers = ["wipe_tower_x", "wipe_tower_y"].map(|key| {
        let option = config.option(key).and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionFloats>());
        let mut places = option.map(|opt| opt.values.clone()).unwrap_or_default();
        let first = places.first().copied().unwrap_or(0.);
        places.resize(plate_count, first);
        places
    });
    let mut enabled = None;
    for plate in plates {
        let index = int_or(plate, "plate_index", -1)?;
        let tower = plate.get("prime_tower").filter(|tower| tower.is_object());
        let (Some(index), Some(tower)) = (usize::try_from(index).ok().filter(|index| *index < plate_count), tower) else {
            continue;
        };
        for (places, key) in towers.iter_mut().zip(["position_x", "position_y"]) {
            if let Some(place) = tower.get(key) {
                places[index] = double_of(place)?;
            }
        }
        if let Some(on) = tower.get("enabled").filter(|_| enabled.is_none()) {
            enabled = Some(bool_of(on)?);
        }
    }
    if let Some(enabled) = enabled {
        config.set_key_value("enable_prime_tower", Box::new(ConfigOptionBool::with_value(enabled)));
    }
    model.wipe_tower.positions = towers[0].iter().zip(&towers[1]).map(|(x, y)| libslic3r::geometry::geometry::Vec2d::new(*x, *y)).collect();
    if let Some(angle) = config.option("wipe_tower_rotation_angle").and_then(|opt| opt.get_float().ok()) {
        model.wipe_tower.rotation = angle;
    }
    for (key, places) in ["wipe_tower_x", "wipe_tower_y"].into_iter().zip(towers) {
        config.set_key_value(key, Box::new(ConfigOptionFloats::from_values(places)));
    }
    Ok((applied, missing, plate_count))
}
