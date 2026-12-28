//! `--engine-info FILE`: what the file is and which program of the package slices it, as JSON (cli_file_info.cpp).

use crate::cli_engine_info::project_objects;
use crate::cli_printer_catalog::{engine_fit_for, preset_printer_model};
use crate::engine_choice;
use crate::engine_cli::{refusal, CLI_ENVIRONMENT_ERROR, CLI_FILE_NOTFOUND, CLI_INVALID_PARAMS};
use libslic3r::app_slice::project_load::model_metadata;
use libslic3r::app_slice::{classify_3mf, cli_error_sentence, count_3mf_plates, json_dump_indented, read_zip_member, ThreeMfKind};
use libslic3r::format::bbs_3mf::LoadStrategy;
use libslic3r::model::{Model, ModelObject};
use libslic3r::semver::Semver;
use libslic3r::utils::CLI_DATA_FILE_ERROR;
use serde_json::{json, Map, Value};
use std::collections::BTreeMap;
use std::path::Path;

/// cli_model_load.cpp 47-64 `kinds()`: the model files the engine's program reads, by their extension.
pub(crate) fn loadable_model_kinds() -> &'static [&'static str] {
    if engine_choice::current().is_bambu() {
        &["stl", "obj", "amf", "3mf", "step", "stp", "glb", "gltf", "fbx"]
    } else {
        &["stl", "obj", "amf", "3mf", "step", "stp", "svg"]
    }
}

/// `is_loadable_model_file`: the kind of a file the engine's program reads, by its extension.
pub(crate) fn model_file_kind(path: &str) -> Option<&'static str> {
    let path = path.to_ascii_lowercase();
    loadable_model_kinds().iter().copied().find(|kind| path.strip_suffix(kind).is_some_and(|rest| rest.ends_with('.')))
}

/// Whether the port has a reader for the kind: STEP (OpenCascade), glTF and FBX (Assimp) and SVG models have none.
fn has_reader(kind: &str) -> bool {
    matches!(kind, "stl" | "obj" | "amf" | "3mf")
}

/// cli_model_load.cpp 724-764 `object_mesh_facts`.
fn object_mesh_facts(object: &ModelObject, file: &str) -> Value {
    let mut mesh = object.raw_mesh();
    let bounds = mesh.bounding_box();
    let size = bounds.size();
    let volume = f64::from(mesh.volume());
    let facets = mesh.facets_count();
    let stats = mesh.stats();
    let mut out = json!({
        "name": object.name,
        "size_x": size.x, "size_y": size.y, "size_z": size.z,
        "min_x": bounds.min.x, "min_y": bounds.min.y, "min_z": bounds.min.z,
        "max_x": bounds.max.x, "max_y": bounds.max.y, "max_z": bounds.max.z,
        "number_of_facets": facets,
        "manifold": stats.manifold() && stats.open_edges == 0,
        "open_edges": stats.open_edges,
        "number_of_parts": stats.number_of_parts,
        "volume": volume,
        "looks_like": if volume < 0.008 { json!("meters") } else if volume < 8.0 { json!("inches") } else { Value::Null },
    });
    if engine_choice::current().is_bambu() {
        out["non_manifold_edges"] = stats.non_manifold_edges.into();
        out["non_manifold_vertices"] = stats.non_manifold_vertices.into();
    }
    let fixed = &stats.repaired_errors;
    let mut removed = fixed.facets_removed;
    // The import drops degenerate and unconnected triangles and does not say so: the file's own count less the mesh's.
    if removed == 0 && file.to_ascii_lowercase().ends_with(".stl") {
        if let Some(stated) = libslic3r::stl::stl_original_num_facets(Path::new(file)) {
            removed = (stated as i64 - facets as i64).max(0) as i32;
        }
    }
    let repairs = [
        ("degenerate_facets", fixed.degenerate_facets),
        ("edges_fixed", fixed.edges_fixed),
        ("facets_removed", removed),
        ("facets_reversed", fixed.facets_reversed),
        ("backwards_edges", fixed.backwards_edges),
    ];
    out["repaired"] = repairs.into_iter().filter(|(_, count)| *count > 0).map(|(name, count)| (name.to_owned(), count.into())).collect::<Map<_, _>>().into();
    out
}

/// The objects of a model file, read as the slice reads it.
fn read_model(path: &str) -> Result<Model, String> {
    use libslic3r::config::{ConfigSubstitutionContext, ForwardCompatibilitySubstitutionRule};
    let mut config = libslic3r::print_config::config_def::DynamicPrintConfig::new();
    let mut substitutions = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::Enable);
    Model::read_from_file(path, Some(&mut config), Some(&mut substitutions), LoadStrategy::LoadModel, None, None, None, None, None, None, None, 0, None)
        .map_err(|e| e.to_string())
}

/// cli_project_archive.cpp 47-68 `zip_member_readable`: the member unpacks with a matching checksum.
fn zip_member_readable(archive: &Path, member: &str) -> bool {
    libslic3r::app_slice::zip_member_unpacks(archive, member)
}

/// cli_project_archive.cpp 120-144 `engine_file_version`: the version of the file this engine's loader reads.
fn engine_file_version(meta: &BTreeMap<String, String>) -> Option<Semver> {
    let engine = engine_choice::current();
    let app = meta.get("Application").map(String::as_str).unwrap_or_default();
    let after = |prefix: &str| app.strip_prefix(prefix).map(Semver::parse);
    if engine.is_snapmaker() {
        return after("BambuStudio-").or_else(|| after("Snapmaker_Orca-")).flatten();
    }
    if engine.is_orca() {
        if let Some(version) = meta.get("OrcaSlicer").and_then(|version| Semver::parse(version)) {
            return Some(version);
        }
        return after("BambuStudio-").or_else(|| after("OrcaSlicer-")).flatten();
    }
    after("BambuStudio-").flatten()
}

/// cli_project_archive.cpp 155-196 `file_version_verdict`: whether the slice refuses a file of this version. A Bambu Studio
/// project newer than an Orca engine's Bambu base is sliced with a warning.
fn file_newer_than_engine(version: &Semver, meta: &BTreeMap<String, String>) -> bool {
    let engine = engine_choice::current();
    let app = meta.get("Application").map(String::as_str).unwrap_or_default();
    let orca_made = meta.contains_key("OrcaSlicer") || app.starts_with("OrcaSlicer-") || engine.is_snapmaker() && app.starts_with("Snapmaker_Orca-");
    if !engine.is_bambu() && !orca_made {
        return false;
    }
    Semver::parse(engine.engine.app_version()).is_some_and(|own| (own.maj(), Semver::min(&own)) < (version.maj(), Semver::min(version)))
}

fn or_null(text: &str) -> Value {
    if text.is_empty() {
        Value::Null
    } else {
        text.into()
    }
}

/// Lines 21-219 `run_info`: the document on stdout and the exit code.
pub fn run_info(path: &str, printer_preset: &str) -> i32 {
    match file_info(path, printer_preset) {
        Ok((document, code)) => {
            println!("{}", json_dump_indented(&document, 2));
            code
        }
        Err(sentence) => {
            eprintln!("{sentence}");
            CLI_INVALID_PARAMS
        }
    }
}

/// The document and the code, or the sentence for a file only the C++ program reads.
fn file_info(path: &str, printer_preset: &str) -> Result<(Value, i32), String> {
    let mut out = json!({"file": path});
    let file = Path::new(path);
    let failed = |mut out: Value, code: i32, why: &str| {
        out["error"] = format!("{}{why}", cli_error_sentence(code)).into();
        Ok((out, code))
    };
    match file.metadata() {
        Ok(_) => {}
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return failed(out, CLI_FILE_NOTFOUND, ""),
        Err(e) => {
            // The system's own words, without the number std adds.
            let words = e.to_string();
            let words = words.split(" (os error").next().unwrap_or_default();
            return failed(out, CLI_ENVIRONMENT_ERROR, &format!(" Cannot check {path}: {words}"));
        }
    }
    let kind = model_file_kind(path);
    out["kind"] = kind.unwrap_or("unknown").into();
    if let Some(kind) = kind.filter(|kind| !has_reader(kind)) {
        return Err(format!("{} It has no reader for a .{kind} file.", refusal("--engine-info")));
    }
    let is_3mf = kind == Some("3mf");
    // The archive must open and its model part must unpack intact, as the slice would refuse it.
    if is_3mf && !zip_member_readable(file, "3D/3dmodel.model") {
        return failed(out, CLI_DATA_FILE_ERROR, &format!(" {path} is not a readable 3MF archive with a 3D/3dmodel.model part."));
    }
    let model = kind.map(|_| read_model(path));
    if let Some(kind) = kind.filter(|_| !is_3mf) {
        if !model.as_ref().is_some_and(|model| model.as_ref().is_ok_and(|model| !model.objects.is_empty())) {
            let kind = if kind == "stl" { "STL" } else { kind };
            return failed(out, CLI_DATA_FILE_ERROR, &format!(" {path} is not a readable {kind} file."));
        }
    }

    let (mut printer_model, mut route_app) = (String::new(), String::new());
    out["plates"] = 1.into();
    if is_3mf {
        let member = |name: &str| read_zip_member(file, name).map(|bytes| String::from_utf8_lossy(&bytes).into_owned());
        let settings = member("Metadata/project_settings.config").and_then(|text| serde_json::from_str::<Value>(&text).ok()).unwrap_or_else(|| json!({}));
        let text = |key: &str| settings.get(key).cloned().unwrap_or(Value::Null);
        printer_model = settings.get("printer_model").and_then(Value::as_str).unwrap_or_default().to_owned();
        out["printer_model"] = or_null(&printer_model);
        out["printer_preset"] = text("printer_settings_id");
        out["process_preset"] = text("print_settings_id");
        out["filament_presets"] = text("filament_settings_id");
        out["nozzle_diameter"] = text("nozzle_diameter");
        // A 3MF with geometry only is one plate, as the slice takes it.
        out["plates"] = if classify_3mf(file) == ThreeMfKind::GeometryOnly { 1 } else { count_3mf_plates(file).max(1) }.into();
        // The placed objects with the ids --skip-objects and --simplify-objects take.
        if let Some(model_settings) = member("Metadata/model_settings.config") {
            out["objects"] = project_objects(&model_settings).into();
        }
        let meta = member("3D/3dmodel.model").map(|xml| model_metadata(&xml)).unwrap_or_default();
        let (app, orca) = (meta.get("Application"), meta.get("OrcaSlicer"));
        let made_by = |prefix: &str| app.is_some_and(|app| app.starts_with(prefix));
        // The app that made the file. OrcaSlicer writes its Bambu base as Application and its own version in its own tag.
        let maker_app = if engine_choice::current().is_snapmaker() && made_by("Snapmaker_Orca-") {
            "Snapmaker Orca"
        } else if orca.is_some() || made_by("OrcaSlicer-") {
            "OrcaSlicer"
        } else {
            app.map_or("", |app| app.split('-').next().unwrap_or_default())
        };
        out["maker"] = json!({"application": app, "orcaslicer": orca, "app": or_null(maker_app)});
        // Every program routes a Snapmaker Orca project to slicer_cli-snapmaker.
        route_app = if made_by("Snapmaker_Orca-") { "Snapmaker Orca" } else { maker_app }.to_owned();
        let mut reads = json!({"version": engine_choice::current().engine.app_version()});
        if let Some(version) = engine_file_version(&meta) {
            reads["file_version"] = version.to_string().into();
            reads["file_newer_than_engine"] = file_newer_than_engine(&version, &meta).into();
        }
        out["this_engine_reads"] = reads;
    }
    // What the official --info says of each object.
    if let Some(model) = model {
        let objects = model.map_or_else(|_| Vec::new(), |model| model.objects.iter().map(|object| object_mesh_facts(object, path)).collect());
        out["models"] = objects.into();
    }
    // A model file with --printer-preset: the printer is the preset's model, from any engine's profiles.
    let exe_dir = std::env::current_exe().ok().and_then(|exe| exe.canonicalize().ok()).and_then(|exe| exe.parent().map(Path::to_path_buf)).unwrap_or_default();
    if printer_model.is_empty() && !printer_preset.is_empty() {
        let fit = engine_fit_for(&exe_dir, "");
        printer_model = [&fit.this_dir, &fit.other_dir, &fit.third_dir].into_iter().map(|dir| preset_printer_model(dir.as_deref(), printer_preset)).find(|model| !model.is_empty()).unwrap_or_default();
        out["printer_preset"] = printer_preset.into();
        out["printer_model"] = or_null(&printer_model);
    }

    let fit = engine_fit_for(&exe_dir, &printer_model);
    let known = !printer_model.is_empty();
    let engines = [
        (&fit.this_app, &fit.this_binary, fit.this_catalog_found, fit.this_has),
        (&fit.other_app, &fit.other_binary, fit.other_catalog_found, fit.other_has),
        (&fit.third_app, &fit.third_binary, fit.third_catalog_found, fit.third_has),
    ];
    let listed = engines.map(|(app, binary, found, has)| {
        json!({"app": app, "binary": binary, "catalog_found": found, "has_printer": if known { Value::from(has) } else { Value::Null }})
    });
    out["engines"] = listed.to_vec().into();
    let fitting: Vec<(&str, &str)> =
        engines.iter().filter(|(_, _, found, has)| if known { *has } else { *found }).map(|(app, binary, ..)| (app.as_str(), binary.as_str())).collect();
    out["fits"] = fitting.iter().map(|(_, binary)| *binary).collect();
    // The engine of the app that made the file, then the maker's own for one of Snapmaker's printers, then the first that
    // fits, the Snapmaker engine only when no other does.
    const SNAPMAKER: &str = "slicer_cli-snapmaker";
    let recommended = fitting
        .iter()
        .rev()
        .find(|(app, _)| *app == route_app)
        .or_else(|| fitting.iter().find(|(_, binary)| fit.snapmaker_own_printer && *binary == SNAPMAKER))
        .or_else(|| fitting.iter().filter(|_| known).find(|(_, binary)| *binary != SNAPMAKER))
        .or_else(|| fitting.first().filter(|_| known));
    out["recommended"] = recommended.map_or(Value::Null, |(_, binary)| (*binary).into());
    Ok((out, 0))
}
