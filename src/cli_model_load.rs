//! src/cli_model_load.cpp: the model files of a run, and where the desktop puts their objects on the bed.

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};

use libslic3r::app_slice::run_steps::{bed_box, note_mesh_state};
use libslic3r::app_slice::{emit_event, other_app_project, read_zip_member, LoadFilamentIds};
use libslic3r::config::{ConfigSubstitutionContext, ForwardCompatibilitySubstitutionRule};
use libslic3r::format::external_mixed_filament::{parse_external_mixed_definitions, ExternalMixedFilamentInfo};
use libslic3r::geometry::geometry::{Vec2d, Vec3d};
use libslic3r::model::{Model, MAX_FILAMENT_COUNT, MAX_MIXED_FILAMENT_COUNT, MAX_PHYSICAL_FILAMENT_COUNT};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::utils::{CLI_DATA_FILE_ERROR, CLI_FILELIST_INVALID_ORDER, CLI_FILE_NOTFOUND, CLI_INVALID_PARAMS, CLI_NO_SUITABLE_OBJECTS};
use serde_json::json;

use crate::cli_command_line::PartCOptions;

/// `MAX_CLONEABLE_SIZE` (BambuStudio.cpp 105; OrcaSlicer.cpp 185)
const MAX_CLONEABLE_SIZE: i32 = 512;

fn has_extension(path: &Path, extension: &str) -> bool {
    path.to_string_lossy().to_ascii_lowercase().ends_with(&format!(".{extension}"))
}

/// cli_model_load.cpp 291-303 `is_loadable_model_file`
pub(crate) fn is_loadable_model_file(path: &Path) -> bool {
    crate::cli_file_info::model_file_kind(&path.to_string_lossy()).is_some()
}

/// cli_model_load.cpp 305-313 `load_layout_model`
pub(crate) fn load_layout_model(path: &str) -> Result<Model, String> {
    let file = Path::new(path);
    if !is_loadable_model_file(file) {
        return Err(format!("Unsupported layout model {path}. Use one of these formats: {}.", loadable_model_extensions()));
    }
    if let Some(library) = needs_library(file) {
        return Err(format!("slicer_cli-rust does not read this format yet: the C++ programs read it with {library}."));
    }
    let strategy = libslic3r::format::bbs_3mf::LoadStrategy::AddDefaultInstances;
    Model::read_from_file(path, None, None, strategy, None, None, None, None, None, None, None, 0, None).map_err(|e| e.to_string())
}

/// cli_model_load.cpp 315-326 `loadable_model_extensions`
pub(crate) fn loadable_model_extensions() -> String {
    crate::cli_file_info::loadable_model_kinds().join(", ")
}

/// A format the C++ programs read through a library that has no port: the library.
fn needs_library(path: &Path) -> Option<&'static str> {
    [("step", "OpenCascade"), ("stp", "OpenCascade"), ("glb", "Assimp"), ("gltf", "Assimp"), ("fbx", "Assimp"), ("svg", "OpenCascade")]
        .into_iter()
        .find(|(extension, _)| has_extension(path, extension))
        .map(|(_, library)| library)
}

pub(crate) fn file_name(path: &Path) -> String {
    path.file_name().map(|name| name.to_string_lossy().into_owned()).unwrap_or_default()
}

/// A file that ends the load: `ModelLoadResult::code` and `message`.
pub(crate) struct LoadRefusal {
    pub code: i32,
    pub message: String,
}

/// The ids a new `Model` takes: its own and its wipe tower's.
const IDS_OF_MODEL: usize = 2;

/// cli_model_load.cpp 328-503 `load_geometry_files`: the files' objects in `model`. `failure_reason` takes what may explain a
/// failure of the slice.
pub(crate) fn load_geometry_files(
    options: &PartCOptions, filaments: LoadFilamentIds<'_>, files: &[PathBuf], first_index: usize, model: &mut Model, failure_reason: &mut Vec<String>,
) -> Result<(), LoadRefusal> {
    let refuse = |code: i32, message: String| Err(LoadRefusal { code, message });
    let mut made_backup_manager = first_index > 0;
    for (n, file) in files.iter().enumerate() {
        let input_index = first_index + n;
        let name = file_name(file);
        let path = file.to_string_lossy().into_owned();
        if !file.exists() {
            return refuse(CLI_FILE_NOTFOUND, format!("No such file: {path}"));
        }
        if !is_loadable_model_file(file) {
            return refuse(CLI_DATA_FILE_ERROR, format!("{name} is not a model file this engine reads (it reads {})", loadable_model_extensions()));
        }
        if let Some(library) = needs_library(file) {
            let program = crate::engine_choice::current().cpp_program;
            return refuse(
                CLI_DATA_FILE_ERROR,
                format!("{name}: slicer_cli-rust does not read this format yet ({program} reads it with {library}); use {program} for it, or give an STL"),
            );
        }
        let mut loaded = read_model_file(file, &path, first_index + files.len())?;
        if loaded.1 && input_index > 0 {
            // A project 3MF goes first: one later in the list is refused.
            return refuse(CLI_FILELIST_INVALID_ORDER, format!("{name} is a project 3MF; give it as the first file."));
        }
        let loaded = &mut loaded.0;

        // The desktop removes objects whose volume is zero, with a notice.
        let removed = loaded.removed_objects_with_zero_volume();
        if removed > 0 {
            emit_event(&json!({"event": "model_loaded", "tag": "ZeroVolumeObjectsRemoved", "path": path, "removed": removed,
                "message": format!("{removed} object(s) with zero volume removed from {name}")}));
        }
        if loaded.objects.is_empty() {
            emit_event(&json!({"event": "model_loaded", "tag": "EmptyModelFileSkipped", "path": path,
                "message": format!("Skipped {name}: it holds no object")}));
            continue;
        }
        for object in &loaded.objects {
            note_mesh_state(object, &path, &name);
        }
        if has_extension(file, "3mf") {
            note_unread_colours(file, &path, &name);
        }
        warn_of_units(options, loaded, &path, &name, failure_reason);

        // --load-filament-ids and --clone-objects, per input file.
        let object_filament = filaments.of_file(input_index).map_err(|message| LoadRefusal { code: CLI_INVALID_PARAMS, message })?;
        let mut clone_count = 1;
        if let Some(&copies) = options.clone_objects.get(input_index).filter(|copies| **copies > 0) {
            if copies > MAX_CLONEABLE_SIZE {
                return refuse(
                    CLI_INVALID_PARAMS,
                    format!(
                        "--clone-objects: {copies} copies for file {} is more than {MAX_CLONEABLE_SIZE}; give {MAX_CLONEABLE_SIZE} copies or fewer",
                        input_index + 1
                    ),
                );
            }
            clone_count = copies;
        }
        if clone_count > 1 {
            for i in 0..loaded.objects.len() {
                // Out of the list while it is copied; its copies stand at the end.
                let mut object = loaded.objects.remove(i);
                for c in 1..clone_count {
                    loaded.add_object_clone(&object).name = format!("{}_{}", object.name, c + 1);
                }
                object.name += "_1";
                loaded.objects.insert(i, object);
            }
        }
        for object in &mut loaded.objects {
            if let Some(filament) = object_filament {
                object.config.set_key_value("extruder", Box::new(libslic3r::config::ConfigOptionInt::with_value(filament)));
            }
            object.ensure_on_bed(false);
        }
        for object in &loaded.objects {
            model.add_object_clone(object).input_file = path.clone();
        }
        if has_extension(file, "3mf") && !made_backup_manager {
            // The destructor of the C++ `loaded` removes the backup of a 3MF (Model.cpp:217-224), which makes the engine's backup
            // manager and the model it holds. A project before these files has made it.
            made_backup_manager = true;
            libslic3r::object_id::take_ids(IDS_OF_MODEL);
        }
        let count = loaded.objects.len();
        emit_event(&json!({"event": "model_loaded", "tag": "ModelFileLoaded", "path": path, "objects": count,
            "message": format!("Loaded {count} object(s) from {name}")}));
    }
    if model.objects.is_empty() {
        return refuse(CLI_NO_SUITABLE_OBJECTS, "The model files hold no object to print; give a file that holds printable objects".to_owned());
    }
    Ok(())
}

/// cli_model_load.cpp 357-418: one file as the desktop loads it, objects without instances, and whether it is a project 3MF.
fn read_model_file(file: &Path, path: &str, input_files: usize) -> Result<(Model, bool), LoadRefusal> {
    let name = file_name(file);
    let failed = |why: String| LoadRefusal { code: CLI_DATA_FILE_ERROR, message: format!("{name}: {why}") };
    // Slic3r::Model loaded;
    #[allow(unused_assignments)]
    let mut loaded = Model::new();
    let mut file_config = DynamicPrintConfig::new();
    let mut subst = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::Enable);
    let mut is_bbl_3mf = false;
    if has_extension(file, "3mf") && libslic3r::format::three_mf::PrusaFileParser::new().check_3mf_from_prusa(path) {
        // A PrusaSlicer project: the desktop reads it with the PrusaSlicer reader, its geometry and colour data only.
        let mut subst = libslic3r::format::bbs_3mf::ConfigSubstitutionContext::new();
        let mut file_config = Default::default();
        match libslic3r::format::three_mf::load_3mf(path, &mut file_config, &mut subst, &mut loaded, true) {
            Ok(true) => {}
            Ok(false) => return Err(failed("Loading of a model file failed.".to_owned())),
            Err(e) => return Err(failed(e.to_string())),
        }
        for object in &mut loaded.objects {
            object.input_file = path.to_owned();
        }
        emit_event(&json!({"event": "model_loaded", "tag": "PrusaSlicerProjectRead", "path": path,
            "message": "The 3MF is a PrusaSlicer project: its geometry, paint and each part's filament are read, as the desktop app reads them; \
                its settings are not"}));
    } else {
        let mut plates = libslic3r::format::bbs_3mf::PlateDataPtrs::new();
        let mut presets = Vec::new();
        let read = Model::read_from_file(
            path,
            Some(&mut file_config),
            Some(&mut subst),
            libslic3r::format::bbs_3mf::LoadStrategy::LoadModel,
            Some(&mut plates),
            Some(&mut presets),
            Some(&mut is_bbl_3mf),
            None,
            None,
            None,
            None,
            -1,
            None,
        )
        .map_err(|e| failed(e.to_string()))?;
        loaded = Model::move_construct(read);
    }
    let app = other_app_project(file);
    if !app.is_empty() {
        note_other_app_project(file, path, &name, &app, &other_app_mixed_filaments(input_files, &loaded, file));
    }
    Ok((loaded, is_bbl_3mf))
}

/// cli_model_load.cpp 435-474: the desktop asks whether a very small model is in meters or inches; a command line says it.
fn warn_of_units(options: &PartCOptions, loaded: &Model, path: &str, name: &str, failure_reason: &mut Vec<String>) {
    if options.given_flag("convert_unit") {
        return;
    }
    let mut unit = if loaded.looks_like_saved_in_meters() {
        Some("meters")
    } else {
        loaded.looks_like_imperial_units().then_some("inches")
    };
    // --scale applies after the load: the same test on the size the run slices.
    if unit.is_some() && options.given_flag("scale") {
        let ratio = options.scale;
        let factor = if ratio > 0. { ratio * ratio * ratio } else { 1. };
        let volumes: Vec<f64> = loaded.objects.iter().map(|object| f64::from(object.get_object_stl_stats().volume) * factor).collect();
        unit = if volumes.iter().any(|volume| *volume < 0.008) {
            Some("meters")
        } else {
            volumes.iter().any(|volume| *volume < 8.).then_some("inches")
        };
    }
    let Some(unit) = unit else { return };
    emit_event(&json!({"event": "model_warning", "tag": "ModelUnitsLookWrong", "path": path, "looks_like": unit,
        "message": format!("Warning: the object from {name} is very small and may be in {unit}; add --convert-unit to scale it to millimeters")}));
    failure_reason.push(format!("The object from {name} is very small and may be in {unit}; add --convert-unit to scale it to millimeters."));
}

/// cli_run_context.hpp 38-52 `OtherAppMixedFilaments`: the filaments and mixes the Bambu Studio engine takes from another app's project
/// it opens alone.
#[derive(Default)]
pub(crate) struct OtherAppMixedFilaments {
    pub info: ExternalMixedFilamentInfo,
    pub mixes: usize,
}

impl OtherAppMixedFilaments {
    pub fn empty(&self) -> bool {
        self.mixes == 0
    }
}

/// cli_model_load.cpp 211-265 `other_app_mixed_filaments`, for a run of `input_files` files.
pub(crate) fn other_app_mixed_filaments(input_files: usize, model: &Model, file: &Path) -> OtherAppMixedFilaments {
    let none = OtherAppMixedFilaments::default;
    if crate::engine_choice::current().name != "bambu" || input_files != 1 || model.objects.is_empty() || other_app_project(file).is_empty() {
        return none();
    }
    let painted = model.objects.iter().flat_map(|object| &object.volumes).any(|volume| volume.is_model_part() && !volume.mmu_segmentation_facets.is_empty());
    // Any triangle with a colour group counts as the app's "colored" part; the app also needs every triangle of that part read.
    if !painted && triangle_colours(file, 1) > 0 {
        return none();
    }
    // The importer's _extract_external_mixed_from_archive (bbs_3mf.cpp 3134-3162): the definitions, and the physical slots' colours and types.
    let Some(settings) = read_zip_member(file, "Metadata/project_settings.config").and_then(|text| serde_json::from_slice::<serde_json::Value>(&text).ok())
    else {
        return none();
    };
    let texts = |key: &str| settings.get(key).and_then(|value| value.as_array()).map(|values| values.iter().map(|value| value.as_str().unwrap_or_default().to_owned()).collect::<Vec<_>>());
    let (Some(definitions), Some(physical_colours)) = (settings.get("mixed_filament_definitions").and_then(|value| value.as_str()), texts("filament_colour")) else {
        return none();
    };
    let info = ExternalMixedFilamentInfo { definitions: definitions.to_owned(), physical_colours, physical_types: texts("filament_type").unwrap_or_default() };
    // apply_external_mixed_filaments (Plater.cpp 9829-9840): what refuses the import before the filament list is touched.
    let physical = info.physical_colours.len();
    if info.empty() || physical > MAX_PHYSICAL_FILAMENT_COUNT {
        return none();
    }
    let mixes = parse_external_mixed_definitions(&info.definitions, physical).len();
    if mixes == 0 || mixes > MAX_MIXED_FILAMENT_COUNT || physical + mixes > MAX_FILAMENT_COUNT {
        return none();
    }
    OtherAppMixedFilaments { info, mixes }
}

/// cli_model_load.cpp 629-668 `note_other_app_project`: what another app's project loses on the Bambu Studio engine.
fn note_other_app_project(file: &Path, path: &str, name: &str, app: &str, mixed: &OtherAppMixedFilaments) {
    let settings = read_zip_member(file, "Metadata/project_settings.config")
        .and_then(|text| serde_json::from_slice::<serde_json::Value>(&text).ok())
        .unwrap_or_else(|| json!({}));
    let stated = |key: &str| settings.get(key).cloned().unwrap_or_default();
    let plates = libslic3r::app_slice::count_3mf_plates(file);
    let mut parts = Vec::new();
    for (key, what) in [("printer_settings_id", "printer"), ("print_settings_id", "process")] {
        if let Some(id) = stated(key).as_str() {
            parts.push(format!("{what} '{id}'"));
        }
    }
    if let Some(filaments) = stated("filament_settings_id").as_array().filter(|filaments| !filaments.is_empty()) {
        parts.push(if mixed.empty() {
            format!("{} filament(s) and their colours", filaments.len())
        } else {
            format!("{} filament preset(s) (their colours and materials are kept, as are its {} mixed filament(s))", filaments.len(), mixed.mixes)
        });
    }
    if plates > 1 {
        parts.push(format!("{plates} plates (every object goes on one plate)"));
    }
    let dropped = if parts.is_empty() { "its settings".to_owned() } else { format!("its {}", parts.join(", ")) };
    emit_event(&json!({"event": "model_loaded", "tag": "ProjectSettingsNotRead", "path": path, "application": app,
        "printer_settings_id": stated("printer_settings_id"), "print_settings_id": stated("print_settings_id"),
        "filament_settings_id": stated("filament_settings_id"), "plates": plates, "mixed_filaments_taken": mixed.mixes,
        "message": format!(
            "{name} is a project saved by {app}. Bambu Studio reads only the geometry, colours and each object's own settings and filament of \
             another app's project{}, so this run slices it with the presets the run names. Not kept: {dropped}.",
            if mixed.empty() { "" } else { ", and the colours, materials and mixed filaments of one it opens alone" }
        )}));
}

/// cli_model_load.cpp 822-850 `triangle_colours`: the colours of the 3MF colour groups on the triangles, up to `enough` of them.
fn triangle_colours(file: &Path, enough: usize) -> usize {
    let Some(xml) = read_zip_member(file, "3D/3dmodel.model") else { return 0 };
    let text = String::from_utf8_lossy(&xml);
    let mut colours = BTreeSet::new();
    let mut rest = &text[..];
    while let Some(at) = rest.find("<triangle ").filter(|_| colours.len() < enough) {
        let Some(length) = rest[at..].find('>') else { break };
        let tag = &rest[at..at + length];
        let value = |key: &str| {
            let start = tag.find(key)?;
            Some(tag[start + key.len()..].split('"').next().unwrap_or_default())
        };
        if let Some(pid) = value(" pid=\"") {
            colours.insert((pid, value(" p1=\"").unwrap_or_default()));
        }
        rest = &rest[at + length + 1..];
    }
    colours.len()
}

/// cli_model_load.cpp 852-877 `note_unread_colours`: colour data in a 3MF that no engine's command line imports.
fn note_unread_colours(file: &Path, path: &str, name: &str) {
    if triangle_colours(file, 2) > 1 {
        emit_event(&json!({"event": "model_warning", "tag": "ColoursNotImported", "path": path, "what": "triangle_colours",
            "message": format!(
                "{name} colours single triangles (3MF colour groups). No engine's command line imports a colour for a triangle, so those faces \
                 print in their object's filament; paint the model in the slicer's desktop app, or give each colour its own part."
            )}));
    }
    let changes = read_zip_member(file, "Metadata/Prusa_Slicer_custom_gcode_per_print_z.xml").unwrap_or_default();
    let count = String::from_utf8_lossy(&changes).matches("<code ").count();
    if count > 0 {
        emit_event(&json!({"event": "model_warning", "tag": "ColoursNotImported", "path": path, "what": "height_changes", "count": count,
            "message": format!(
                "{name} has {count} PrusaSlicer colour change(s) or pause(s) by height. They are not imported: the engines' PrusaSlicer reader \
                 does not read them."
            )}));
    }
}

/// cli_model_load.cpp 666-722 `loader_side_files`: the files the loader of a model reads beside it: the mtllib files of an OBJ and, for a
/// model file of a run (`model_file`) on the Bambu Studio engine, their textures.
pub(crate) fn loader_side_files(path: &str, model_file: bool) -> Vec<String> {
    use libslic3r::format::objparser::{mtlparse, objparse, MtlData, ObjData};
    use libslic3r::format::resource_path_utils::{resolve_existing_path_case_insensitive, resolve_existing_relative_path_case_insensitive};
    let mut out = Vec::new();
    let mut data = ObjData::new();
    if !has_extension(Path::new(path), "obj") || !objparse(Path::new(path), &mut data) {
        return out;
    }
    let dir = Path::new(path).parent().unwrap_or(Path::new(""));
    let resolve = |requested: &Path, what: &str| {
        let found = if requested.is_absolute() {
            resolve_existing_path_case_insensitive(requested, what)
        } else {
            resolve_existing_relative_path_case_insensitive(dir, requested, what)
        };
        Some(found).filter(|found| !found.as_os_str().is_empty())
    };
    let bambu = crate::engine_choice::current().is_bambu();
    for name in data.mtllibs.iter().filter(|name| !name.is_empty()) {
        if !bambu {
            // load_obj (OBJ.cpp 37-66 at 31f6803): the name as given when that exists, else the OBJ's folder + "/" + the name.
            let beside = format!("{}/{name}", dir.display());
            out.extend([name.clone(), beside].into_iter().find(|file| Path::new(file).exists()));
            continue;
        }
        // load_obj (OBJ.cpp 49-76 at 5873b5f): a leading "./" dropped, then resolved case-insensitively, beside the OBJ when relative.
        let Some(mtl) = resolve(Path::new(name.strip_prefix("./").unwrap_or(name)), "export check: mtllib") else { continue };
        out.push(mtl.to_string_lossy().into_owned());
        let mut mtl_data = MtlData::new();
        if !model_file || !mtlparse(&mtl, &mut mtl_data) {
            continue;
        }
        // obj_to_textured_mesh (OBJ.cpp 342-358): each map_Kd, resolved the same way beside the OBJ (Model.cpp 336-339).
        let textures = mtl_data.new_mtl_unmap.values().filter(|material| !material.map_kd.is_empty());
        out.extend(textures.filter_map(|material| resolve(Path::new(&material.map_kd), "export check: map_Kd")).map(|file| file.to_string_lossy().into_owned()));
    }
    out
}

/// cli_model_load.cpp 505-606 `desktop_place_on_bed`
pub(crate) fn desktop_place_on_bed(model: &mut Model, config: &DynamicPrintConfig) {
    let bed = bed_box(config);
    let centre = bed.center();
    let extent = bed.size();
    // The bed without a millimeter on every side.
    let bed_size = (extent.x - 2., extent.y - 2.);
    let mut placed: Vec<libslic3r::Polygon> = Vec::new();
    for object in &mut model.objects {
        // Geometry other than 3MF and AMF is centred on its origin, modifiers left out, and every object is set on the bed.
        let project_kind = [".3mf", ".amf"].iter().any(|kind| object.input_file.to_ascii_lowercase().ends_with(kind));
        if !project_kind {
            object.center_around_origin(false);
        }
        object.ensure_on_bed(false);
        let new_instance = object.instances.is_empty();
        if new_instance {
            object.center_around_origin(true);
            object.add_instance();
        }
        // An object far larger than the bed: the desktop scales it down above 10000 times the bed and asks above 10 times.
        for i in 0..object.instances.len() {
            let size = object.instance_bounding_box(i, false).size();
            let max_ratio = std_max(size.x / bed_size.0, size.y / bed_size.1);
            let name = object.name.clone();
            if max_ratio > 10000. {
                object.scale_mesh_after_creation((1. / max_ratio) as f32);
                object.origin_translation = Vec3d::zeros();
                object.center_around_origin(true);
                emit_event(&json!({"event": "model_loaded", "tag": "ObjectScaledDownToBed", "object": name,
                    "message": format!("'{name}' was {} times the bed and was scaled down to fit", max_ratio as i32)}));
                break;
            } else if max_ratio > 10. {
                emit_event(&json!({"event": "model_warning", "tag": "ObjectLargerThanBed", "object": name,
                    "message": format!("Warning: '{name}' is {} times larger than the bed; --scale scales it", max_ratio as i32)}));
            }
        }
        object.ensure_on_bed(false);
        if new_instance {
            let at = place_beside(&placed, &bed, centre);
            if let Some(instance) = object.instances.last_mut() {
                let z = instance.get_offset().z;
                instance.set_offset(&Vec3d::new(at.x, at.y, z));
            }
            object.invalidate_bounding_box();
        }
        for i in 0..object.instances.len() {
            let trafo = object.instances[i].get_matrix(false, false, false, false);
            placed.push(object.convex_hull_2d(&trafo));
        }
    }
}

/// cli_model_load.cpp 575-600: the bed's centre on an empty plate, else the nearest 10 mm cell outside every object already there
/// (GLCanvas3D::get_empty_cells / get_nearest_empty_cell, GLCanvas3D.cpp 6738-6800).
fn place_beside(placed: &[libslic3r::Polygon], bed: &libslic3r::bounding_box::BoundingBoxf, centre: libslic3r::geometry::Vec2d) -> Vec2d {
    if placed.is_empty() {
        return Vec2d::new(centre.x, centre.y);
    }
    const STEP: f64 = 10.;
    let min_x = centre.x - STEP * f64::from(((centre.x - bed.min.x) / STEP) as i32);
    let min_y = centre.y - STEP * f64::from(((centre.y - bed.min.y) / STEP) as i32);
    let mut cells: Vec<(f64, f64)> = Vec::new();
    let mut x = min_x;
    while x < bed.max.x - STEP / 2. {
        let mut y = min_y;
        while y < bed.max.y - STEP / 2. {
            let point = libslic3r::app_slice::run_steps::scaled_point(x, y);
            if !placed.iter().any(|hull| hull.contains(&point)) {
                cells.push((x, y));
            }
            y += STEP;
        }
        x += STEP;
    }
    let distance = |cell: &(f64, f64)| {
        let (dx, dy) = (cell.0 - centre.x, cell.1 - centre.y);
        (dx * dx + dy * dy).sqrt()
    };
    cells.sort_by(|a, b| distance(a).partial_cmp(&distance(b)).unwrap_or(std::cmp::Ordering::Equal));
    match cells.first() {
        Some(&(x, y)) => Vec2d::new(x, y),
        None => {
            let extent = bed.size();
            let offset = 0.05 * std_max(extent.x, extent.y);
            Vec2d::new(centre.x + offset, centre.y + offset)
        }
    }
}

/// cli_model_load.cpp 670-674 `desktop_center_geometry_3mf`
pub(crate) fn desktop_center_geometry_3mf(model: &mut Model, config: &DynamicPrintConfig) {
    model.objects.iter_mut().for_each(|object| object.ensure_on_bed(false));
    let centre = bed_box(config).center();
    model.center_instances_around_point(&Vec2d::new(centre.x, centre.y));
}

/// C++ `std::max`: the first value unless it is less than the second.
fn std_max(a: f64, b: f64) -> f64 {
    if a < b { b } else { a }
}
