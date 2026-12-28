//! src/layout_plan.cpp: `--layout-plan`, a versioned request for an arrangement without a slice. It reads a layout problem, arranges
//! its models with the engine, and writes the placements to stdout; a failure goes to stderr as JSON. Also `layout capabilities --json`.

use std::collections::HashSet;
use std::io::{Read, Write};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc, OnceLock};

use libslic3r::app_slice::cli_arrange_add_exclude_areas;
use libslic3r::app_slice::nlohmann_to_chars::dump;
use libslic3r::arrange::{ArrangeParams, ArrangePolygon, ArrangePolygons};
use libslic3r::clipper_calls::{intersection_ex, offset_ex};
use libslic3r::config::{
    ConfigBase,
    escape_string_cstyle, nlohmann_json_parse_strict, ConfigOptionPoints, ConfigOptionResolver, ConfigOptionType, ConfigSubstitutionContext,
    ForwardCompatibilitySubstitutionRule,
};
use libslic3r::geometry::{BoundingBox, ExPolygon, Point, Polygon};
use libslic3r::libslic3r::scaling_factor;
use libslic3r::model::Model;
use libslic3r::print_config::config_def::{print_config_def, DynamicPrintConfig};
use libslic3r::Coord;
use serde_json::{json, Map, Value};

use crate::nlohmann::{bool_of, double_or, size, text_of, value};

/// layout_plan.cpp:52 `kMaxBeds`: `MAX_PLATE_COUNT`, the most plates a project holds
const MAX_BEDS: i32 = 36;

/// layout_plan.hpp `LayoutProblemV1::VERSION_MIN` and `VERSION_MAX`
const VERSION_MIN: i32 = 1;
const VERSION_MAX: i32 = 3;

/// The exit codes of the command.
const ENGINE_MISMATCH: u8 = 2;
const INVALID_INPUT: u8 = 3;
const UNFITTABLE: u8 = 4;
const CANCELLED: u8 = 5;
const WRITE_FAILED: u8 = 6;

// ─── Cancellation ────────────────────────────────────────────────────────────

static G_CANCELLED: OnceLock<Arc<AtomicBool>> = OnceLock::new();

/// layout_plan.cpp:58-76 `install_cancellation_handler`. A closed stdout is a write error here, which the Rust runtime sees to.
pub(crate) fn install_cancellation_handler() {
    let flag = G_CANCELLED.get_or_init(Default::default);
    // Without a handler an interrupt ends the program, which leaves no half-written answer either.
    let _ = signal_hook::flag::register(signal_hook::consts::SIGINT, flag.clone());
}

pub(crate) fn is_cancelled() -> bool {
    G_CANCELLED.get().is_some_and(|flag| flag.load(Ordering::SeqCst))
}

/// What stops the reading of a file.
#[derive(Clone, Copy, PartialEq)]
pub(crate) enum ReadStop {
    OpenCancelled,
    OpenFailed,
    ReadCancelled,
    ReadFailed,
}

/// layout_plan.cpp:84-140 `slurp_profile_cancellable`, and cli_layout_command.cpp:29-101 `read_all_cancellable` with the opening of its
/// file: everything a file, or stdin without a path, has. A stream may keep both the opening (a FIFO without a writer) and a read
/// waiting, so they are another thread's, and this one looks at the interrupt.
pub(crate) fn read_cancellable(path: Option<&str>) -> Result<Vec<u8>, ReadStop> {
    let path = path.map(str::to_owned);
    let (opened, is_opened) = mpsc::channel();
    let (read, is_read) = mpsc::channel();
    std::thread::spawn(move || {
        let mut input: Box<dyn Read> = match path.map(std::fs::File::open) {
            None => Box::new(std::io::stdin().lock()),
            Some(Ok(file)) => Box::new(file),
            Some(Err(_)) => return,
        };
        let _ = opened.send(());
        let mut out = Vec::new();
        if input.read_to_end(&mut out).is_ok() {
            let _ = read.send(out);
        }
    });
    wait_cancellable(&is_opened, ReadStop::OpenCancelled, ReadStop::OpenFailed)?;
    wait_cancellable(&is_read, ReadStop::ReadCancelled, ReadStop::ReadFailed)
}

/// What the other thread sends; `failed` when it ends without that.
fn wait_cancellable<T>(from: &mpsc::Receiver<T>, cancelled: ReadStop, failed: ReadStop) -> Result<T, ReadStop> {
    loop {
        if is_cancelled() {
            return Err(cancelled);
        }
        match from.recv_timeout(std::time::Duration::from_millis(50)) {
            Ok(sent) => return Ok(sent),
            Err(mpsc::RecvTimeoutError::Timeout) => {}
            Err(mpsc::RecvTimeoutError::Disconnected) => return Err(failed),
        }
    }
}

// ─── Errors ──────────────────────────────────────────────────────────────────

/// layout_plan.hpp `LayoutErrorV1::Detail`
#[derive(Debug, PartialEq)]
pub(crate) struct LayoutError {
    pub code: &'static str,
    pub message: String,
    pub object_ids: Vec<String>,
}

impl LayoutError {
    fn new(code: &'static str, message: impl Into<String>) -> Self {
        Self { code, message: message.into(), object_ids: Vec::new() }
    }

    pub(crate) fn input(message: impl Into<String>) -> Self {
        Self::new("INVALID_INPUT", message)
    }

    fn of(mut self, id: &str) -> Self {
        self.object_ids = vec![id.to_owned()];
        self
    }

    pub(crate) fn cancelled(message: &str) -> Self {
        Self::new("CANCELLED", message)
    }

    pub(crate) fn exit_code(&self) -> u8 {
        match self.code {
            "ENGINE_MISMATCH" => ENGINE_MISMATCH,
            "UNFITTABLE" => UNFITTABLE,
            "CANCELLED" => CANCELLED,
            "WRITE_FAILED" => WRITE_FAILED,
            _ => INVALID_INPUT,
        }
    }

    /// The error on stderr, and the exit code of the command.
    pub(crate) fn report(&self) -> u8 {
        let mut error = json!({"code": self.code, "message": self.message});
        if !self.object_ids.is_empty() {
            error["object_ids"] = self.object_ids.clone().into();
        }
        eprintln!("{}", dump(&json!({"schemaVersion": 1, "error": error})));
        self.exit_code()
    }
}

pub(crate) type LayoutResult<T> = Result<T, LayoutError>;

fn check_cancelled(message: &str) -> LayoutResult<()> {
    if is_cancelled() {
        Err(LayoutError::cancelled(message))
    } else {
        Ok(())
    }
}

/// layout_plan.cpp:1127-1175 `emit_cancellable`: the answer on stdout, a piece at a time, with a look at the interrupt between them.
fn emit_cancellable(out: &str, what: &str, cancelled: &str) -> LayoutResult<()> {
    let mut stdout = std::io::stdout().lock();
    let failed = |_| if is_cancelled() { LayoutError::cancelled(cancelled) } else { LayoutError::new("WRITE_FAILED", format!("failed to write {what} to stdout")) };
    for chunk in out.as_bytes().chunks(1 << 16) {
        check_cancelled(cancelled)?;
        stdout.write_all(chunk).and_then(|()| stdout.flush()).map_err(failed)?;
    }
    stdout.write_all(b"\n").and_then(|()| stdout.flush()).map_err(failed)?;
    check_cancelled(cancelled)
}

// ─── Capabilities ────────────────────────────────────────────────────────────

/// layout_plan.cpp:283-329 `run_capabilities`
pub(crate) fn run_capabilities() -> u8 {
    let engine = crate::engine_choice::current();
    // The engine's submodule of this repository, as CMake writes it into the C++ programs.
    let engine_commit = match engine.name {
        "bambu" => "7aff212e",
        "orca" => "74449c73",
        _ => "4e2cec3a",
    };
    let capabilities = json!({
        "schemaVersion": 1, "engine": engine.name, "engine_commit": engine_commit, "engine_version": engine.engine.slic3r_version(),
        "min_schema_version": VERSION_MIN, "max_schema_version": VERSION_MAX,
        "capabilities": {
            "within_plate": true, "cross_plate": true, "prime_tower": true, "non_rectangular_beds": true, "locks": true,
            "rotation_constraints": false, "seeded_determinism": true, "cancellation": true, "progress": false,
        },
    });
    match emit_cancellable(&dump(&capabilities), "capabilities", "cancelled") {
        Ok(()) => 0,
        Err(error) => error.report(),
    }
}

// ─── Parser ──────────────────────────────────────────────────────────────────

/// layout_plan.hpp `ModelRef`: a transform the request leaves out is `None`.
#[derive(Default)]
struct ModelRef {
    id: String,
    path: String,
    x_mm: Option<f64>,
    y_mm: Option<f64>,
    z_mm: Option<f64>,
    rot_z_rad: Option<f64>,
    locked: bool,
}

/// layout_plan.hpp `PrimeTower`: a fixed rectangle in bed-local mm, placed on every bed
#[derive(Default)]
struct PrimeTower {
    x_mm: f64,
    y_mm: f64,
    width_mm: f64,
    depth_mm: f64,
    brim_mm: f64,
}

/// layout_plan.hpp `LayoutProblemV1`. The seed is checked and not kept: nothing in an arrangement is random.
pub(crate) struct LayoutProblem {
    schema_version: i32,
    engine: String,
    profiles_dir: String,
    machine: String,
    process: String,
    filament: String,
    min_object_distance_mm: f64,
    clearance_radius_mm: f64,
    allow_rotations: bool,
    models: Vec<ModelRef>,
    all_beds: bool,
    prime_tower: Option<PrimeTower>,
}

impl From<String> for LayoutError {
    /// What nlohmann::json throws, as `parse_input` catches it.
    fn from(what: String) -> Self {
        Self::input(format!("malformed input: {what}"))
    }
}

fn contains(j: &Value, key: &str) -> bool {
    j.get(key).is_some()
}

fn text_or(j: &Value, key: &str, default: &str) -> Result<String, String> {
    value(j, key)?.map_or(Ok(default), text_of).map(str::to_owned)
}

/// `json::value(first, json::value(second, .., default))`: the inner one is read first, whether it is needed or not.
fn first_double(j: &Value, keys: &[&str], default: f64) -> Result<f64, String> {
    keys.iter().rev().try_fold(default, |default, key| double_or(j, key, default))
}

/// layout_plan.cpp:333-370: the `schemaVersion` of the request
fn schema_version(raw: &Value) -> LayoutResult<i32> {
    let Some(Value::Number(version)) = raw.get("schemaVersion") else { return Err(LayoutError::input("schemaVersion must be an integer")) };
    let in_range = |whole: i64| i32::try_from(whole).ok();
    let version = if version.is_f64() {
        let given = version.as_f64().unwrap_or(f64::NAN);
        let whole = given.is_finite() && given.floor() == given && (f64::from(i32::MIN)..=f64::from(i32::MAX)).contains(&given);
        whole.then_some(given as i32).ok_or("schemaVersion out of range (must be integral and fit in a 32-bit int)")
    } else {
        version.as_i64().and_then(in_range).ok_or("schemaVersion out of range (must fit in a 32-bit int)")
    }
    .map_err(LayoutError::input)?;
    if !(VERSION_MIN..=VERSION_MAX).contains(&version) {
        return Err(LayoutError::input(format!(
            "unsupported schemaVersion {version} (supported range: {VERSION_MIN}\u{2013}{VERSION_MAX})"
        )));
    }
    Ok(version)
}

/// layout_plan.cpp:379-407: `primeTower`
fn parse_prime_tower(tower: &Value) -> LayoutResult<PrimeTower> {
    if !tower.is_object() {
        return Err(LayoutError::input("primeTower must be an object"));
    }
    // a missing or non-number field is a typed refusal, not a 0 mm tower
    let num = |key: &str, required: bool| {
        let Some(given) = tower.get(key) else { return (!required).then_some(0.) };
        given.as_f64().filter(|v| v.is_finite() && v.abs() <= 10000.)
    };
    let read = || {
        Some(PrimeTower {
            x_mm: num("x_mm", true)?,
            y_mm: num("y_mm", true)?,
            width_mm: num("width_mm", true)?,
            depth_mm: num("depth_mm", true)?,
            brim_mm: num("brim_mm", false)?,
        })
    };
    let tower = read().ok_or_else(|| {
        LayoutError::input("primeTower needs x_mm, y_mm, width_mm and depth_mm as finite numbers (|v| <= 10000), and brim_mm is optional")
    })?;
    if tower.width_mm <= 0. || tower.depth_mm <= 0. || tower.brim_mm < 0. {
        return Err(LayoutError::input("primeTower width_mm and depth_mm must be above 0, and brim_mm at least 0"));
    }
    Ok(tower)
}

/// The spellings of a transform: v1 has the first of each axis, in the nested object alone.
const V1_SPELLINGS: [&str; 4] = ["x", "y", "z", "rotationZ"];
const V2_SPELLINGS: [&str; 5] = ["x_mm", "y_mm", "z_mm", "rotation_rad", "rot_z_rad"];

/// layout_plan.cpp:440-560: one entry of `models`
fn parse_model(m: &Value, sv: i32, models: &[ModelRef]) -> LayoutResult<ModelRef> {
    if !m.is_object() {
        return Err(LayoutError::input("model entry must be object"));
    }
    if !m.get("id").is_some_and(Value::is_string) {
        return Err(LayoutError::input("model missing/non-string id"));
    }
    if !m.get("path").is_some_and(Value::is_string) {
        return Err(LayoutError::input("model missing/non-string path"));
    }
    let id = text_or(m, "id", "")?;
    let refuse = |message: String| Err(LayoutError::input(message).of(&id));
    if contains(m, "allowed_rotations") {
        return refuse("allowed_rotations not supported (capabilities.rotation_constraints=false)".to_owned());
    }
    let mut model = ModelRef { id: id.clone(), path: text_or(m, "path", "")?, ..Default::default() };
    if let Some(locked) = m.get("locked") {
        if sv < 2 {
            return refuse(format!("model '{id}' locked requires schemaVersion 2"));
        }
        let Some(locked) = locked.as_bool() else { return refuse(format!("model '{id}' locked must be boolean")) };
        model.locked = locked;
    }
    if id.is_empty() {
        return Err(LayoutError::input("model entry missing id"));
    }
    check_cancelled("cancelled during input validation")?;
    if models.iter().any(|other| other.id == id) {
        return refuse(format!("duplicate id '{id}'"));
    }
    if model.path.is_empty() {
        return refuse(format!("model '{id}' missing path; give the model a path"));
    }
    let has_any = |j: &Value, spellings: &[&str]| spellings.iter().any(|key| contains(j, key));
    let flat = has_any(m, &V1_SPELLINGS) || has_any(m, &V2_SPELLINGS);
    let transform = m.get("transform");
    let nested = transform.filter(|transform| transform.is_object());
    if sv < 2 && (flat || nested.is_some_and(|transform| has_any(transform, &V2_SPELLINGS))) {
        return refuse(format!(
            "model '{id}' transform requires schemaVersion 2 (flat spellings and x_mm/y_mm/z_mm/rotation_rad are v2; v1 keeps only the \
             nested {{x,y,z,rotationZ}})"
        ));
    }
    // both forms together: the flat one would be ignored without a word
    if nested.is_some() && flat {
        return refuse(format!("model '{id}' provide transform object OR flat fields, not both"));
    }
    if transform.is_some() && nested.is_none() {
        return refuse(format!("model '{id}' transform must be object"));
    }
    let tx = nested.unwrap_or(m);
    let read = |keys: &[&str]| -> Result<Option<f64>, String> {
        let number = first_double(tx, keys, 0.)?;
        Ok(has_any(tx, keys).then_some(number))
    };
    model.x_mm = read(&["x_mm", "x"])?;
    model.y_mm = read(&["y_mm", "y"])?;
    model.z_mm = read(&["z_mm", "z"])?;
    model.rot_z_rad = read(&["rotationZ", "rotation_rad", "rot_z_rad"])?;
    // v1 applies a transform whole: what it leaves out is 0. v2 keeps the model's own.
    if sv < 2 && [model.x_mm, model.y_mm, model.z_mm, model.rot_z_rad].iter().any(Option::is_some) {
        for part in [&mut model.x_mm, &mut model.y_mm, &mut model.z_mm, &mut model.rot_z_rad] {
            part.get_or_insert(0.);
        }
    }
    // huge values overflow a coordinate, and NaN or inf spoil the geometry
    let bad = |v: Option<f64>| v.is_some_and(|v| !v.is_finite() || v.abs() > 10000.);
    if bad(model.x_mm) || bad(model.y_mm) || bad(model.z_mm) || model.rot_z_rad.is_some_and(|v| !v.is_finite()) {
        return refuse(format!("model '{id}' transform coordinates must be finite (|x_mm/y_mm/z_mm| <= 10000, rotation finite)"));
    }
    Ok(model)
}

/// layout_plan.cpp:345-570 `parse_input`
pub(crate) fn parse_input(raw: &Value) -> LayoutResult<LayoutProblem> {
    if !raw.is_object() {
        return Err(LayoutError::input("root must be JSON object"));
    }
    let sv = schema_version(raw)?;
    if sv < 3 && (contains(raw, "beds") || contains(raw, "primeTower")) {
        return Err(LayoutError::input("fields 'beds' and 'primeTower' require schemaVersion 3"));
    }
    let all_beds = match raw.get("beds").map(Value::as_str) {
        None | Some(Some("first")) => false,
        Some(Some("all")) => true,
        _ => return Err(LayoutError::input("beds must be \"first\" or \"all\"")),
    };
    let prime_tower = raw.get("primeTower").map(parse_prime_tower).transpose()?;
    let engine = text_or(raw, "engine", "")?;
    // Snapmaker Orca's program knows its own name too.
    if !matches!(engine.as_str(), "orca" | "bambu") && !(engine == "snapmaker" && crate::engine_choice::current().name == "snapmaker") {
        return Err(LayoutError::input("unknown engine"));
    }
    let profiles_dir = text_or(raw, "profilesDir", "")?.trim_end_matches('/').to_owned();
    if profiles_dir.is_empty() {
        return Err(LayoutError::input("profilesDir required"));
    }
    let Some(profiles) = raw.get("profiles").filter(|profiles| profiles.is_object()) else {
        return Err(LayoutError::input("profiles must be object"));
    };
    let machine = text_or(profiles, "machine", "")?;
    let process = text_or(profiles, "process", "")?;
    let filament = text_or(profiles, "filament", "")?;
    if machine.is_empty() {
        return Err(LayoutError::input("profiles.machine required"));
    }
    let no_spacing = json!({});
    let spacing = raw.get("spacing").unwrap_or(&no_spacing);
    if sv < 2 && contains(spacing, "min_mm") {
        return Err(LayoutError::input("spacing.min_mm requires schemaVersion 2 (v1 keeps minObjectDistanceMm)"));
    }
    let of_spacing = |keys: &[&str], default: f64| -> LayoutResult<f64> {
        let distance = first_double(spacing, keys, default)?;
        // huge values overflow a coordinate, and NaN or inf spoil the geometry
        if !(0. ..=10000.).contains(&distance) {
            return Err(LayoutError::input(format!("{} must be finite and in [0, 10000] mm", keys[0])));
        }
        Ok(distance)
    };
    let min_object_distance_mm = of_spacing(&["minObjectDistanceMm", "min_mm"], 10.)?;
    let clearance_radius_mm = of_spacing(&["clearanceRadiusMm"], 0.)?;
    let allow_rotations = value(spacing, "allowRotations")?.map_or(Ok(true), bool_of)?;
    if let Some(seed) = raw.get("seed") {
        if sv < 2 {
            return Err(LayoutError::input("field 'seed' requires schemaVersion 2"));
        }
        if !seed.is_u64() {
            return Err(LayoutError::input("seed must be a non-negative integer"));
        }
    }
    let Some(given) = raw.get("models").filter(|models| models.is_array()) else { return Err(LayoutError::input("models must be array")) };
    if size(given) == 0 {
        return Err(LayoutError::input("at least one model required"));
    }
    let mut models = Vec::new();
    for m in crate::nlohmann::elements(given) {
        let model = parse_model(m, sv, &models)?;
        models.push(model);
    }
    Ok(LayoutProblem {
        schema_version: sv,
        engine,
        profiles_dir,
        machine,
        process,
        filament,
        min_object_distance_mm,
        clearance_radius_mm,
        allow_rotations,
        models,
        all_beds,
        prime_tower,
    })
}

// ─── Profiles ────────────────────────────────────────────────────────────────

/// layout_plan.cpp:78 `kMaxInheritsDepth`
const MAX_INHERITS_DEPTH: usize = 16;

/// layout_plan.cpp:205-215: the keys of a profile that are no settings
const PROFILE_METADATA: [&str; 15] = [
    "type", "name", "inherits", "from", "setting_id", "instantiation", "description", "compatible_printers", "compatible_prints", "include",
    "upward_compatible_machine", "printer_model", "printer_variant", "default_filament_profile", "default_print_profile",
];

/// Why a profile did not load.
enum ProfileStop {
    /// The chain of parents is too long.
    TooDeep,
    BadFile,
    Cancelled,
}

impl From<ReadStop> for ProfileStop {
    fn from(stop: ReadStop) -> Self {
        match stop {
            ReadStop::OpenCancelled | ReadStop::ReadCancelled => Self::Cancelled,
            ReadStop::OpenFailed | ReadStop::ReadFailed => Self::BadFile,
        }
    }
}

/// layout_plan.cpp:148-188 `join_profile_array`: a list as the text that both engines' `ConfigBase::load_from_json` makes of it
fn join_profile_array(key: &str, items: &[Value]) -> String {
    let kind = print_config_def().get(key).map(|def| def.r#type);
    let quote = kind == Some(ConfigOptionType::CoStrings);
    let single_sep = match kind {
        Some(ConfigOptionType::CoStrings) => ';',
        // Snapmaker Orca has no option of this kind.
        Some(ConfigOptionType::CoPointsGroups) => '#',
        _ => ',',
    };
    let text = |s: &str| if quote { format!("\"{}\"", escape_string_cstyle(s)) } else { s.to_owned() };
    let mut out = String::new();
    let mut first = true;
    for item in items {
        let (separator, part) = match item {
            Value::Array(inner) => {
                let inner: Vec<String> = inner.iter().filter_map(Value::as_str).map(text).collect();
                ('#', inner.join(&single_sep.to_string()))
            }
            Value::String(s) => (single_sep, text(s)),
            Value::Number(n) => (single_sep, text(&format!("{:.6}", n.as_f64().unwrap_or(0.)))),
            _ => continue,
        };
        if !first {
            out.push(separator);
        }
        out += &part;
        first = false;
    }
    out
}

/// layout_plan.cpp:186-258 `load_profile_json_impl`: the settings of a profile over those of its parents. A chain that goes in a
/// circle ends where it closes. `printer_model` takes the machine profile's own, which the settings leave out.
fn load_profile_json_impl(
    content: &[u8], path: &str, config: &mut DynamicPrintConfig, visited: &mut HashSet<String>, depth: usize, printer_model: &mut String,
) -> Result<(), ProfileStop> {
    if is_cancelled() {
        return Err(ProfileStop::Cancelled);
    }
    if visited.contains(path) {
        return Ok(());
    }
    if depth > MAX_INHERITS_DEPTH {
        return Err(ProfileStop::TooDeep);
    }
    visited.insert(path.to_owned());
    let profile = nlohmann_json_parse_strict(content).map_err(|_| if is_cancelled() { ProfileStop::Cancelled } else { ProfileStop::BadFile })?;
    let empty = Map::new();
    let profile = profile.as_object().unwrap_or(&empty);
    let parent = match profile.get("inherits") {
        Some(Value::Array(names)) => names.first().and_then(Value::as_str),
        Some(name) => name.as_str(),
        None => None,
    };
    if let Some(parent) = parent.filter(|name| !name.is_empty()) {
        let folder = path.rfind(['/', '\\']).map_or(path, |pos| &path[..pos]);
        let mut parent = format!("{folder}/{parent}");
        if parent.len() <= 5 || !parent.ends_with(".json") {
            parent += ".json";
        }
        let content = read_cancellable(Some(&parent))?;
        load_profile_json_impl(&content, &parent, config, visited, depth + 1, printer_model)?;
    }
    let mut substitutions = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::Enable);
    let mut keys: Vec<&String> = profile.keys().collect();
    keys.sort();
    for key in keys {
        let v = &profile[key];
        if let ("printer_model", Value::String(model)) = (key.as_str(), v) {
            printer_model.clone_from(model);
        }
        if PROFILE_METADATA.contains(&key.as_str()) {
            continue;
        }
        let text = match v {
            Value::Array(items) => join_profile_array(key, items),
            Value::String(text) => text.clone(),
            Value::Number(n) if n.is_f64() => format!("{:.6}", n.as_f64().unwrap_or(0.)),
            Value::Number(n) => (n.as_i64().or_else(|| n.as_u64().map(|v| v as i64)).unwrap_or(0) as i32).to_string(),
            Value::Bool(on) => (if *on { "1" } else { "0" }).to_owned(),
            _ => String::new(),
        };
        if !text.is_empty() && text != "nil" {
            // A value the option does not take is left out.
            let _ = config.set_deserialize(key, &text, &mut substitutions, false);
        }
    }
    Ok(())
}

/// The settings of the request's profiles, and the printer model its machine profile names (layout_plan.cpp:606-696).
fn load_profiles(problem: &LayoutProblem) -> LayoutResult<(DynamicPrintConfig, String)> {
    let dir = &problem.profiles_dir;
    let mut config = DynamicPrintConfig::new();
    let common = format!("{dir}/BBL/machine/fdm_bbl_3dp_001_common.json");
    if let Ok(content) = read_cancellable(Some(&common)) {
        let _ = load_profile_json_impl(&content, &common, &mut config, &mut HashSet::new(), 0, &mut String::new());
    }
    let mut machine_model = String::new();
    for (kind, profile) in [("machine ", &problem.machine), ("", &problem.process), ("", &problem.filament)] {
        if profile.is_empty() {
            continue;
        }
        let path = format!("{dir}/{profile}");
        let cancelled = || LayoutError::cancelled("cancelled during profile load");
        let content = read_cancellable(Some(&path)).map_err(|stop| match stop {
            ReadStop::OpenFailed | ReadStop::ReadFailed if !is_cancelled() => LayoutError::input(format!("failed to open {kind}profile: {profile}")),
            _ => cancelled(),
        })?;
        let mut other_model = String::new();
        let model = if kind.is_empty() { &mut other_model } else { &mut machine_model };
        load_profile_json_impl(&content, &path, &mut config, &mut HashSet::new(), 0, model).map_err(|stop| match stop {
            ProfileStop::Cancelled => cancelled(),
            ProfileStop::TooDeep => LayoutError::input(format!("inheritance chain for {kind}profile exceeds depth limit: {profile}")),
            ProfileStop::BadFile => LayoutError::input(format!("failed to load {kind}profile: {profile}")),
        })?;
    }
    Ok((config, machine_model))
}

// ─── Runner ──────────────────────────────────────────────────────────────────

/// `scaled<double>(mm)`
fn scaled_double(mm: f64) -> f64 {
    mm / scaling_factor()
}

/// `scaled<coord_t>(mm)`
pub(crate) fn scaled(mm: f64) -> Coord {
    scaled_double(mm) as Coord
}

fn rectangle(x0: f64, y0: f64, x1: f64, y1: f64) -> Polygon {
    Polygon::from_points([(x0, y0), (x1, y0), (x1, y1), (x0, y1)].map(|(x, y)| Point::new(scaled(x), scaled(y))).to_vec())
}

/// The center of an item's outline, in mm.
pub(crate) fn outline_center(outline: &Polygon) -> (f64, f64) {
    let bb = BoundingBox::from_points(&outline.points);
    let center = |min: Coord, max: Coord| (min as f64 + max as f64) * scaling_factor() / 2.;
    (center(bb.min.x, bb.max.x), center(bb.min.y, bb.max.y))
}

/// layout_plan.cpp:578-589 `fully_inside_bed`: the areas are compared, since the edges of an object may cross a recess of the bed
/// that none of its corners is in.
fn fully_inside_bed(object: &ExPolygon, bed: &Polygon) -> bool {
    let clipped = intersection_ex(object, &ExPolygon { contour: bed.clone(), holes: Vec::new() });
    let clip_area: f64 = clipped.iter().map(|e| e.area().abs()).sum();
    object.area().abs() - clip_area <= scaled_double(0.01) * scaled_double(0.01)
}

/// `offset_ex(shape, float(inflation))`, holes and all; a shape that nothing is left of stays as it is.
fn inflated(shape: &ExPolygon, inflation: f64) -> ExPolygon {
    offset_ex(shape, inflation as f32).into_iter().next().unwrap_or_else(|| shape.clone())
}

/// layout_plan.cpp:701-775: the models of the request, those that move and those that are locked, each with the ids and the number of
/// instances; a locked one also with its rotation.
struct LoadedModels {
    unlocked: Model,
    locked: Model,
    unlocked_counts: Vec<(String, usize)>,
    locked_counts: Vec<(String, usize, f64)>,
}

fn load_models(models: &[ModelRef]) -> LayoutResult<LoadedModels> {
    let cancelled = || check_cancelled("cancelled during model load");
    let mut loaded = LoadedModels { unlocked: Model::new(), locked: Model::new(), unlocked_counts: Vec::new(), locked_counts: Vec::new() };
    for model in models {
        cancelled()?;
        let read = crate::cli_model_load::load_layout_model(&model.path);
        cancelled()?;
        let read = read.map_err(|why| LayoutError::input(format!("failed to load '{}': {why}", model.id)).of(&model.id))?;
        let target = if model.locked { &mut loaded.locked } else { &mut loaded.unlocked };
        let mut n = 0;
        for object in &read.objects {
            let object = target.add_object_clone(object);
            if object.instances.is_empty() {
                object.add_instance();
            }
            for instance in &mut object.instances {
                let mut offset = instance.get_offset();
                offset.x = model.x_mm.unwrap_or(offset.x);
                offset.y = model.y_mm.unwrap_or(offset.y);
                offset.z = model.z_mm.unwrap_or(offset.z);
                if model.x_mm.is_some() || model.y_mm.is_some() || model.z_mm.is_some() || model.rot_z_rad.is_some() {
                    instance.set_offset(&offset);
                }
                if let Some(rotation) = model.rot_z_rad {
                    let mut turned = instance.get_rotation();
                    turned.z = rotation;
                    instance.set_rotation(&turned);
                }
                n += 1;
            }
        }
        if model.locked {
            // Without one in the request, the rotation that the model has.
            let last = loaded.locked.objects.iter().flat_map(|object| &object.instances).last();
            let rotation = model.rot_z_rad.unwrap_or_else(|| last.map_or(0., |instance| instance.get_rotation().z));
            loaded.locked_counts.push((model.id.clone(), n, rotation));
        } else {
            loaded.unlocked_counts.push((model.id.clone(), n));
        }
    }
    Ok(loaded)
}

/// layout_plan.cpp:808-862: every model of the request gives one item, and no item is flat.
fn check_items(loaded: &LoadedModels, unlocked: &ArrangePolygons, locked: &ArrangePolygons) -> LayoutResult<()> {
    let unlocked_ids: Vec<(&str, usize)> = loaded.unlocked_counts.iter().map(|(id, n)| (id.as_str(), *n)).collect();
    let locked_ids: Vec<(&str, usize)> = loaded.locked_counts.iter().map(|(id, n, _)| (id.as_str(), *n)).collect();
    for (kind, ids, items) in [("unlocked", &unlocked_ids, unlocked), ("locked", &locked_ids, locked)] {
        let expected: usize = ids.iter().map(|(_, n)| n).sum();
        if items.len() != expected {
            return Err(LayoutError::input(format!("{kind} polygon count mismatch: expected {expected}, got {} (zero-area model?)", items.len())));
        }
    }
    for (kind, ids, items) in [("locked model", &locked_ids, locked), ("model", &unlocked_ids, unlocked)] {
        for ((id, _), item) in ids.iter().zip(items) {
            check_cancelled("cancelled during validation")?;
            if item.transformed_poly().contour.signed_area().abs() < scaled_double(0.01) * scaled_double(0.01) {
                return Err(LayoutError::input(format!("{kind} '{id}' has zero footprint")).of(id));
            }
        }
    }
    for (kind, ids, more) in [("model", &unlocked_ids, "; multi-object files unsupported"), ("locked model", &locked_ids, "")] {
        if let Some((id, n)) = ids.iter().find(|(_, n)| *n != 1) {
            return Err(LayoutError::input(format!("{kind} '{id}' expands to {n} polygons (expected 1){more}")).of(id));
        }
    }
    Ok(())
}

/// The corners of the bed as the settings state them, for the check of the tower.
fn printable_area(config: &DynamicPrintConfig) -> Polygon {
    let area = config.option("printable_area").and_then(|option| option.as_any().downcast_ref::<ConfigOptionPoints>());
    Polygon::from_points(area.map_or_else(Vec::new, |area| area.values.iter().map(|p| Point::new(scaled(p.x), scaled(p.y))).collect()))
}

/// layout_plan.cpp:952-964: OrcaSlicer and Snapmaker Orca keep the calibration strip clear on a Bambu Lab printer only, one of the
/// models that the vendor's file lists.
fn is_bbl_model(profiles_dir: &str, model: &str) -> bool {
    if model.is_empty() {
        return false;
    }
    let Ok(vendor) = read_cancellable(Some(&format!("{profiles_dir}/BBL.json"))) else { return false };
    let vendor = nlohmann_json_parse_strict(&vendor).unwrap_or_default();
    let models = vendor.get("machine_model_list").and_then(Value::as_array);
    models.is_some_and(|models| models.iter().any(|m| m.get("name").and_then(Value::as_str).unwrap_or_default() == model))
}

/// layout_plan.cpp:885-988, version 3: what the desktop's arrange job keeps fixed besides the locked items, on every bed it may fill:
/// the prime tower, the areas excluded from the bed, and the front strip where the printer calibrates.
fn fixed_regions(problem: &LayoutProblem, config: &DynamicPrintConfig, params: &ArrangeParams, machine_model: &str) -> LayoutResult<ArrangePolygons> {
    let mut extra = ArrangePolygons::new();
    let num_beds = if problem.all_beds { MAX_BEDS } else { 1 };
    if let Some(t) = &problem.prime_tower {
        let outline = rectangle(
            t.x_mm - t.brim_mm,
            t.y_mm - t.brim_mm,
            t.x_mm + t.width_mm + t.brim_mm,
            t.y_mm + t.depth_mm + t.brim_mm,
        );
        // The tower is placed where it will print, so a place it cannot print at is refused.
        let area = printable_area(config);
        let tower_box = ExPolygon { contour: outline.clone(), holes: Vec::new() };
        if area.points.len() < 3 || !fully_inside_bed(&tower_box, &area) {
            return Err(LayoutError::input(
                "primeTower with its brim must lie inside the printer's printable_area; give the position the tower prints at",
            ));
        }
        for bed in 0..num_beds {
            let mut tower = ArrangePolygon { bed_idx: bed, name: format!("WipeTower{bed}"), is_virt_object: true, is_wipe_tower: true, ..Default::default() };
            tower.poly.contour = outline.clone();
            tower.priority += 1;
            extra.push(tower);
        }
    }
    cli_arrange_add_exclude_areas(&mut extra, config, 0, num_beds);
    let scans = config.option("scan_first_layer").and_then(|option| option.get_bool().ok()).unwrap_or(false);
    let of_bambu_lab = || crate::engine_choice::current().name == "bambu" || is_bbl_model(&problem.profiles_dir, machine_model);
    if params.avoid_extrusion_cali_region && scans && of_bambu_lab() {
        // PartPlateList::preprocess_nonprefered_areas (PartPlate.cpp 6191-6221)
        for bed in 0..num_beds {
            let mut strip = ArrangePolygon {
                is_virt_object: true,
                is_extrusion_cali_object: true,
                bed_idx: bed,
                height: 1.,
                name: "NonpreferedRegion0".to_owned(),
                ..Default::default()
            };
            strip.poly.contour = rectangle(18., 0., 240., 15.);
            extra.push(strip);
        }
    }
    libslic3r::engine::engine().arrange_update_unselected_items(&mut extra, config, params);
    Ok(extra)
}

/// layout_plan.hpp `PlacedModel`: the center of the outline in mm, and the rotation in radians
struct PlacedModel {
    id: String,
    bed_idx: i32,
    center: (f64, f64),
    rotation_rad: f64,
}

impl PlacedModel {
    fn to_json(&self) -> Value {
        if self.bed_idx < 0 {
            return json!({"id": self.id, "bed_idx": self.bed_idx});
        }
        let (x, y) = self.center;
        json!({"id": self.id, "bed_idx": self.bed_idx, "x_mm": x, "y_mm": y, "rotation_rad": self.rotation_rad, "bb_cx_mm": x, "bb_cy_mm": y})
    }
}

/// layout_plan.cpp:591-1200 `run_layout_plan`: the exit code of the command
pub(crate) fn run_layout_plan(problem: &LayoutProblem) -> u8 {
    match arrange_problem(problem) {
        Ok(()) => 0,
        Err(error) => error.report(),
    }
}

fn arrange_problem(problem: &LayoutProblem) -> LayoutResult<()> {
    const VALIDATION: &str = "cancelled during validation";
    let this_engine = crate::engine_choice::current().name;
    if problem.engine != this_engine {
        return Err(LayoutError::new("ENGINE_MISMATCH", format!("requested '{}' but built for '{this_engine}'", problem.engine)));
    }
    check_cancelled("cancelled")?;
    let engine = libslic3r::engine::engine();

    let (config, machine_model) = load_profiles(problem)?;
    let loaded = load_models(&problem.models)?;

    // Build params
    let mut params = ArrangeParams::default();
    params.bed_shrink_x = engine.arrange_bed_shrink(false);
    params.bed_shrink_y = params.bed_shrink_x;
    let stated = config.option("extruder_clearance_max_radius").and_then(|option| option.get_float().ok()).filter(|radius| *radius > 0.);
    params.cleareance_radius = stated.unwrap_or(1.) as f32;
    if problem.clearance_radius_mm > 0. {
        params.cleareance_radius = problem.clearance_radius_mm as f32;
    }
    params.progressind = None;
    params.min_obj_distance = scaled(problem.min_object_distance_mm);
    params.allow_rotations = problem.allow_rotations;
    params.do_final_align = true;

    // Extract polygons
    let mut unlocked = engine.get_arrange_polys(&loaded.unlocked, &mut Vec::new());
    let mut locked = engine.get_arrange_polys(&loaded.locked, &mut Vec::new());
    check_cancelled(VALIDATION)?;
    // The nester passes over an item without a bed.
    for item in unlocked.iter_mut().chain(&mut locked) {
        item.bed_idx = 0;
    }
    check_items(&loaded, &unlocked, &locked)?;

    // Arrange
    engine.arrange_update_params(&mut params, &config, &unlocked);
    engine.arrange_update_selected_items(&mut unlocked, &config, &mut params);
    engine.arrange_update_selected_items(&mut locked, &config, &mut params);
    let bed = Polygon::from_points(engine.arrange_shrunk_bed(&config, &params));
    check_cancelled(VALIDATION)?;
    if bed.points.len() < 3 {
        return Err(LayoutError::input("bed degenerate"));
    }
    let bb = BoundingBox::from_points(&bed.points);
    if bb.max.x <= bb.min.x || bb.max.y <= bb.min.y {
        return Err(LayoutError::input("bed zero dims"));
    }
    let mut fixed = locked.clone();
    let mut extra = ArrangePolygons::new();
    if problem.schema_version >= 3 {
        extra = fixed_regions(problem, &config, &params, &machine_model)?;
        cli_arrange_add_exclude_areas(&mut params.excluded_regions, &config, libslic3r::scale(1.0), 1);
        fixed.extend(extra.iter().cloned());
    }
    engine.arrange(&mut unlocked, &fixed, &bed.points, &params);
    check_cancelled("cancelled")?;

    // Build result
    let mut placements = Vec::new();
    let mut unfittable: Vec<String> = Vec::new();
    let mut locked_placed = Vec::new();
    let (mut free_items, mut locked_items) = (unlocked.iter(), locked.iter().zip(&loaded.locked_counts));
    for model in &problem.models {
        let mut placed = PlacedModel { id: model.id.clone(), bed_idx: -1, center: (0., 0.), rotation_rad: 0. };
        if model.locked {
            if let Some((item, (.., rotation))) = locked_items.next() {
                let outline = item.transformed_poly();
                // with its inflation (brim, clearance), which may reach over the edge of the bed
                let grown = inflated(&outline, item.inflation as f64);
                // Neither of two fixed items moves away from the other: a locked one on a region of its bed is not placed.
                let on_region = || {
                    extra.iter().filter(|region| region.bed_idx == 0).any(|region| {
                        let shape = region.transformed_poly();
                        let grown_region = offset_ex(&shape, region.inflation as f32);
                        let grown_region = if grown_region.is_empty() { vec![shape] } else { grown_region };
                        !intersection_ex([grown.clone()].as_slice(), grown_region.as_slice()).is_empty()
                    })
                };
                if fully_inside_bed(&grown, &bed) && !on_region() {
                    (placed.bed_idx, placed.center, placed.rotation_rad) = (0, outline_center(&outline.contour), *rotation);
                    locked_placed.push((model.id.clone(), outline, item.inflation));
                }
            }
        } else if let Some(item) = free_items.next() {
            let outline = item.transformed_poly();
            let on_a_bed = if problem.all_beds { (0..MAX_BEDS).contains(&item.bed_idx) } else { item.bed_idx == 0 };
            if on_a_bed && fully_inside_bed(&outline, &bed) {
                (placed.bed_idx, placed.center, placed.rotation_rad) = (item.bed_idx, outline_center(&outline.contour), item.rotation);
            }
        }
        if placed.bed_idx < 0 {
            unfittable.push(model.id.clone());
        }
        placements.push(placed);
    }
    check_cancelled(VALIDATION)?;

    // Two locked models too close to each other: each is grown by half the distance, or by its own inflation.
    let spacing = scaled_double(problem.min_object_distance_mm) / 2.;
    let grown: Vec<ExPolygon> = locked_placed.iter().map(|(_, outline, inflation)| inflated(outline, spacing.max(*inflation as f64))).collect();
    let mut failed = HashSet::new();
    for a in 0..grown.len() {
        for b in a + 1..grown.len() {
            check_cancelled(VALIDATION)?;
            if !intersection_ex(&grown[a], &grown[b]).is_empty() {
                for k in [a, b] {
                    if failed.insert(k) {
                        unfittable.push(locked_placed[k].0.clone());
                    }
                }
            }
        }
    }
    for placed in &mut placements {
        if unfittable.contains(&placed.id) {
            placed.bed_idx = -1;
        }
    }

    let mut result = json!({"schemaVersion": 1, "engine": this_engine, "placements": placements.iter().map(PlacedModel::to_json).collect::<Vec<_>>()});
    if problem.schema_version >= 3 {
        // the beds 0..beds_used-1
        result["beds_used"] = placements.iter().map(|placed| placed.bed_idx + 1).max().unwrap_or(0).max(0).into();
    }
    check_cancelled(VALIDATION)?;
    emit_cancellable(&dump(&result), "candidate", VALIDATION)?;
    if !unfittable.is_empty() {
        let message = "some objects could not be placed on any bed";
        return Err(LayoutError { object_ids: unfittable, ..LayoutError::new("UNFITTABLE", message) });
    }
    Ok(())
}
