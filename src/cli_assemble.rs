//! src/cli_assemble.cpp: `--load-assemble-list`, the plates of a run built from the list's STL and OBJ files.

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

use libslic3r::app_slice::run_steps::RunStepRefusal;
use libslic3r::color::{color_is_equal, RGBA};
use libslic3r::config::{nlohmann_json_parse, ConfigBase, ConfigOptionInt, ConfigSubstitutionContext, ConfigurationError, ForwardCompatibilitySubstitutionRule};
use libslic3r::format::obj::{load_obj, ObjInfo};
use libslic3r::model::{GlobalFeatureFilaments, Model, ModelConfigObject, ModelMesh, ModelObject, ModelVolume, ModelVolumeType};
use libslic3r::obj_color_utils::{obj_color_deal_algo, QuantKMeans};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::triangle_selector::EnforcerBlockerType;
use libslic3r::utils::{CLI_CONFIG_FILE_ERROR, CLI_DATA_FILE_ERROR, CLI_FILE_NOTFOUND, CLI_INVALID_PARAMS};
use ordered_float::OrderedFloat;
use serde_json::Value;

use crate::nlohmann::{at, bool_of, elements, entry, float_of, int_of, list_of, size, text_of, texts_of};

/// PartPlate.hpp 36 in the three engines.
const MAX_PLATE_COUNT: usize = 36;

fn fail<T>(code: i32, message: String) -> Result<T, RunStepRefusal> {
    Err(RunStepRefusal::new(code, message))
}

/// cli_assemble.hpp `struct AssembleHeightRange`
#[derive(Debug, Clone)]
struct HeightRange {
    min_z: f32,
    max_z: f32,
    range_params: BTreeMap<String, String>,
}

/// cli_assemble.hpp `struct AssembledParams`
#[derive(Debug, Clone, Default)]
struct AssembledParams {
    print_params: BTreeMap<String, String>,
    height_ranges: Vec<HeightRange>,
}

/// cli_assemble.hpp `struct AssembleObject`
#[derive(Debug, Clone)]
struct AssembleObject {
    path: String,
    subtype: ModelVolumeType,
    count: i32,
    filaments: Vec<i32>,
    assemble_index: Vec<i32>,
    /// pos_x, pos_y and pos_z
    pos: [Vec<f32>; 3],
    print_params: BTreeMap<String, String>,
    height_ranges: Vec<HeightRange>,
}

/// cli_assemble.hpp `struct AssemblePlate`
#[derive(Debug, Clone, Default)]
pub(crate) struct AssemblePlate {
    pub plate_name: String,
    pub need_arrange: bool,
    /// The filaments the plate's objects use.
    pub filaments_count: i32,
    /// Each filament number the list gave an object, and the first such object's path.
    asked_filaments: BTreeMap<i32, String>,
    plate_params: BTreeMap<String, String>,
    objects: Vec<AssembleObject>,
    /// The plate's objects in `AssembleList::model`.
    pub loaded_objects: Vec<usize>,
    assembled_params: BTreeMap<i32, AssembledParams>,
}

/// `AssembleList::sources` and `CliRunContext::g_assemble_pending_sources`: the files of the list whose loaders ran, which nothing the run
/// writes may replace.
static SOURCES: std::sync::Mutex<Vec<String>> = std::sync::Mutex::new(Vec::new());

pub(crate) fn sources() -> Vec<String> {
    SOURCES.lock().unwrap_or_else(|poisoned| poisoned.into_inner()).clone()
}

fn read_from(path: &str) {
    SOURCES.lock().unwrap_or_else(|poisoned| poisoned.into_inner()).push(path.to_owned());
}

/// cli_assemble.hpp `struct AssembleList`
#[derive(Default)]
pub(crate) struct AssembleList {
    pub plates: Vec<AssemblePlate>,
    pub model: Model,
    /// Each plate's plate_params.
    pub plate_configs: Vec<DynamicPrintConfig>,
    /// The colours of the OBJ files, as filaments.
    pub colours: Vec<RGBA>,
}

impl AssembleList {
    /// The plates as the engine side slices them.
    pub fn run_plates(&self) -> Vec<libslic3r::app_slice::cli_plate_plan::AssembledPlate> {
        self.plates
            .iter()
            .zip(&self.plate_configs)
            .map(|(plate, config)| libslic3r::app_slice::cli_plate_plan::AssembledPlate {
                name: plate.plate_name.clone(),
                config: config.clone(),
                need_arrange: plate.need_arrange,
                filaments_count: usize::try_from(plate.filaments_count).unwrap_or(0),
                objects: plate.loaded_objects.len(),
            })
            .collect()
    }
}

fn is_bambu() -> bool {
    crate::engine_choice::current().name == "bambu"
}

/// `EnforcerBlockerType::ExtruderMax` (Bambu Studio's Model.hpp 717-720; OrcaSlicer's TriangleSelector.hpp 66; Snapmaker Orca's 44).
fn extruder_max() -> i32 {
    match crate::engine_choice::current().name {
        "bambu" => i32::from(EnforcerBlockerType::extruder_max().0),
        "orca" => 32,
        _ => 255,
    }
}

// The colour distance of the desktop's GUI (GuiColor.cpp 33-40): CIE76 between the two colours in Lab, with RGB2Lab and DeltaE76 of
// slic3r/Utils/ColorSpaceConvert.cpp (22-31, 79-111, 234-237).

fn pivot_rgb(n: f64) -> f64 {
    (if n > 0.04045 { ((n + 0.055) / 1.055).powf(2.4) } else { n / 12.92 }) * 100.
}

fn pivot_xyz(n: f64) -> f64 {
    if n > 0.008856 {
        n.cbrt()
    } else {
        7.787f64.mul_add(n, 16. / 116.)
    }
}

fn rgb_to_lab(colour: &RGBA) -> [f32; 3] {
    let [r, g, b] = [colour[0], colour[1], colour[2]].map(|v| pivot_rgb(f64::from(v)) as f32);
    let row = |of_r: f32, of_g: f32, of_b: f32| of_b.mul_add(b, of_r.mul_add(r, of_g * g));
    let x = pivot_xyz(f64::from(row(0.412453, 0.357580, 0.180423)) / 95.047);
    let y = pivot_xyz(f64::from(row(0.212671, 0.715160, 0.072169)) / 100.);
    let z = pivot_xyz(f64::from(row(0.019334, 0.119193, 0.950227)) / 108.883);
    [116f64.mul_add(y, -16.) as f32, (500. * (x - y)) as f32, (200. * (y - z)) as f32]
}

fn calc_color_distance(c1: &RGBA, c2: &RGBA) -> f32 {
    let (a, b) = (rgb_to_lab(c1), rgb_to_lab(c2));
    let square = |i: usize| f64::from(a[i] - b[i]).powi(2);
    ((square(0) + square(1)) + square(2)).sqrt() as f32
}

fn read_range(j: &Value) -> Result<HeightRange, String> {
    Ok(HeightRange { min_z: float_of(at(j, "min_z")?)?, max_z: float_of(at(j, "max_z")?)?, range_params: texts_of(at(j, "range_params")?)? })
}

fn read_ranges(j: &Value) -> Result<Vec<HeightRange>, String> {
    j.get("height_ranges").map_or(Ok(Vec::new()), |ranges| elements(ranges).into_iter().map(read_range).collect())
}

fn read_params(j: &Value, key: &str) -> Result<BTreeMap<String, String>, String> {
    j.get(key).map_or(Ok(BTreeMap::new()), texts_of)
}

/// `merge_or_add_object` (BambuStudio.cpp 907-937; OrcaSlicer.cpp 747-775)
fn merge_or_add_object(
    plate: &mut AssemblePlate, model: &mut Model, assemble_index: i32, merged_objects: &mut BTreeMap<i32, usize>, ori_object: &ModelObject,
    volume_type: ModelVolumeType,
) {
    if assemble_index <= 0 {
        model.add_object_clone(ori_object);
        plate.loaded_objects.push(model.objects.len() - 1);
        return;
    }
    let bambu = is_bambu();
    let index = *merged_objects.entry(assemble_index).or_insert_with(|| {
        let new_object = model.add_object_new();
        new_object.name = format!("assemble_{assemble_index}");
        if !bambu {
            new_object.config.assign_config_data(ori_object.config.get());
        }
        plate.loaded_objects.push(model.objects.len() - 1);
        model.objects.len() - 1
    });
    let new_object = &mut model.objects[index];
    for volume in &ori_object.volumes {
        if bambu {
            let new_volume = new_object.add_volume_copy(volume, volume_type);
            if matches!(volume_type, ModelVolumeType::ModelPart | ModelVolumeType::ParameterModifier) {
                new_volume.config.apply(&ori_object.config, false);
            }
        } else {
            let new_volume = new_object.add_volume_copy(volume, ModelVolumeType::Invalid);
            // The object's filament; an OBJ whose colours set the filaments per face has none.
            let extruder = if ori_object.config.has("extruder") { ori_object.config.extruder() } else { 0 };
            new_volume.config.set_key_value("extruder", Box::new(ConfigOptionInt::with_value(extruder)));
        }
    }
    new_object.invalidate_bounding_box();
}

/// `convert_obj_cluster_colors` (BambuStudio.cpp 941-1038; OrcaSlicer.cpp 777-831): the OBJ's colours clustered into filaments, a
/// colour seen before keeping its filament (Bambu Studio only), and past the filament limit the nearest filament colour. Returns the
/// filament of each colour and the first filament; `mtl_colors` holds the materials of an OBJ made by MakerLab.
fn convert_obj_cluster_colors(input_colors: &[RGBA], all_colours: &mut Vec<RGBA>, max_filament_count: i32, mtl_colors: Option<&[RGBA]>) -> (Vec<u8>, i32) {
    let mut cluster_colors: Vec<RGBA> = Vec::new();
    let mut cluster_labels: Vec<i32> = Vec::new();
    match (crate::engine_choice::current().name, mtl_colors) {
        ("bambu", Some(mtl_colors)) if (mtl_colors.len() as i32) < extruder_max() => {
            cluster_colors = mtl_colors.to_vec();
            cluster_labels = input_colors.iter().map(|colour| cluster_colors.iter().position(|known| color_is_equal(*colour, known)).unwrap_or(0) as i32).collect();
        }
        (engine @ ("orca" | "snapmaker"), _) => {
            // OrcaSlicer's obj_color_deal_algo is the same call (ObjColorUtils.cpp:3-15). A cv::Exception would leave the outputs as
            // they are.
            let stable_order = engine == "snapmaker";
            let _ = QuantKMeans::new(10).apply_best_count(input_colors, &mut cluster_colors, &mut cluster_labels, -1, extruder_max(), 2, stable_order);
        }
        _ => {
            obj_color_deal_algo(input_colors, &mut cluster_colors, &mut cluster_labels, &mut -1, extruder_max());
        }
    }
    let mut cluster_color_maps = vec![1; cluster_colors.len()];
    let init_size = all_colours.len() as i32;
    let mut first_filament_id = max_filament_count;
    for (i, colour) in cluster_colors.iter().enumerate() {
        let previous = if is_bambu() { all_colours.iter().position(|known| known == colour) } else { None };
        cluster_color_maps[i] = if let Some(previous) = previous {
            previous as i32 + 1
        } else if init_size + i as i32 + 1 <= max_filament_count || all_colours.is_empty() || max_filament_count == 0 {
            all_colours.push(*colour);
            all_colours.len() as i32
        } else {
            let known = all_colours.len().min(max_filament_count as usize);
            let mut distances: Vec<(i32, f32)> = (0..known).map(|j| (j as i32 + 1, calc_color_distance(colour, &all_colours[j]))).collect();
            libcxx_sort::libcxx_sort(&mut distances, |a, b| a.1 < b.1);
            distances[0].0
        };
        first_filament_id = first_filament_id.min(cluster_color_maps[i]);
    }
    (cluster_labels.iter().map(|&label| cluster_color_maps[label as usize] as u8).collect(), first_filament_id)
}

fn apply_params(target: &mut ModelConfigObject, params: &BTreeMap<String, String>, subst: &mut ConfigSubstitutionContext) -> Result<(), ConfigurationError> {
    params.iter().try_for_each(|(key, value)| target.set_deserialize(key, value, subst, false))
}

fn apply_ranges(object: &mut ModelObject, ranges: &[HeightRange], subst: &mut ConfigSubstitutionContext) -> Result<(), ConfigurationError> {
    for range in ranges {
        let mut range_config = DynamicPrintConfig::new();
        for (key, value) in &range.range_params {
            range_config.set_deserialize(key, value, subst, false)?;
        }
        let key = (OrderedFloat(f64::from(range.min_z)), OrderedFloat(f64::from(range.max_z)));
        object.layer_config_ranges.entry(key).or_default().assign_config_data(&range_config);
    }
    Ok(())
}

/// What ends the reading of the list: a refusal of its own, or an exception of the reader.
enum Unread {
    Refused(RunStepRefusal),
    Thrown(String),
}

impl From<String> for Unread {
    fn from(what: String) -> Self {
        Unread::Thrown(what)
    }
}

fn refuse<T>(message: String) -> Result<T, Unread> {
    Err(Unread::Refused(RunStepRefusal::new(CLI_CONFIG_FILE_ERROR, message)))
}

/// `load_assemble_plate_list`
fn load_assemble_plate_list(file: &str) -> Result<Vec<AssemblePlate>, RunStepRefusal> {
    if !Path::new(file).exists() {
        return fail(CLI_FILE_NOTFOUND, format!("The assemble list {file} does not exist; check the path given to --load-assemble-list"));
    }
    // A stream over a folder or a file that cannot be read gives nothing.
    let data = std::fs::read(file).unwrap_or_default();
    read_plates(&data).map_err(|unread| match unread {
        Unread::Refused(refusal) => refusal,
        Unread::Thrown(what) => RunStepRefusal::new(CLI_CONFIG_FILE_ERROR, format!("The assemble list {file} could not be read: {what}; check the file")),
    })
}

fn read_plates(data: &[u8]) -> Result<Vec<AssemblePlate>, Unread> {
    let root = nlohmann_json_parse(data).map_err(|(_, what)| what)?;
    let plates_json = at(&root, "plates")?;
    let plate_count = size(plates_json);
    if plate_count == 0 || plate_count > MAX_PLATE_COUNT {
        return refuse(format!("The assemble list has {plate_count} plates; it takes 1 to {MAX_PLATE_COUNT}."));
    }
    let mut plates = Vec::with_capacity(plate_count);
    for plate_index in 0..plate_count {
        let plate_json = entry(plates_json, plate_index)?;
        let place = format!("plate {}", plate_index + 1);
        let mut plate = AssemblePlate {
            plate_name: text_of(at(plate_json, "plate_name")?)?.to_owned(),
            need_arrange: bool_of(at(plate_json, "need_arrange")?)?,
            plate_params: read_params(plate_json, "plate_params")?,
            ..Default::default()
        };
        let objects_json = at(plate_json, "objects")?;
        let object_count = size(objects_json);
        if object_count == 0 {
            return refuse(format!("The assemble list's {place} has no objects; give the plate at least one object"));
        }
        for object_index in 0..object_count {
            plate.objects.push(read_object(entry(objects_json, object_index)?, &place)?);
        }
        if let Some(entries) = plate_json.get("assembled_params") {
            for entry in elements(entries) {
                let assemble_index = int_of(at(entry, "assemble_index")?)?;
                let params = AssembledParams { print_params: read_params(entry, "print_params")?, height_ranges: read_ranges(entry)? };
                // std::map::emplace keeps the first.
                plate.assembled_params.entry(assemble_index).or_insert(params);
            }
        }
        plates.push(plate);
    }
    Ok(plates)
}

fn read_object(object_json: &Value, place: &str) -> Result<AssembleObject, Unread> {
    let engine = crate::engine_choice::current().name;
    let path = text_of(at(object_json, "path")?)?.to_owned();
    let count = int_of(at(object_json, "count")?)?;
    let what = format!("object {path} on {place}");
    if count <= 0 {
        return refuse(format!("The assemble list's {what} has a count of {count}; it needs 1 or more."));
    }
    let mut subtype = ModelVolumeType::ModelPart;
    if engine == "bambu" {
        // B 802-805; OrcaSlicer's list has no subtype.
        if let Some(word) = object_json.get("subtype") {
            subtype = ModelVolume::type_from_string(text_of(word)?);
        }
    }
    // A per-copy list: `count` values, or one for every copy (B 807-846).
    let check = |key: &str, size: usize| -> Result<(), Unread> {
        if size == 0 || size == 1 || size as i32 == count {
            return Ok(());
        }
        refuse(format!("The assemble list's {what} gives {size} {key} for {count} copies; give one for each copy or one for all."))
    };
    let filaments = list_of(at(object_json, "filaments")?, int_of)?;
    check("filaments", filaments.len())?;
    if engine == "orca" {
        // OrcaSlicer from 2.5 (libslic3r/Format/AssembleList.cpp 99-116): an empty list and a negative id are refused when the list is
        // read. 0 keeps the default filament.
        if filaments.is_empty() {
            return refuse(format!("The assemble list gives {what} no filament; give a filament for it"));
        }
        if filaments.iter().any(|&id| id < 0) {
            return refuse(format!("The assemble list's {what} has a negative filament id; use 1 or more, or 0 for the default filament."));
        }
    }
    let mut assemble_index = Vec::new();
    if let Some(list) = object_json.get("assemble_index") {
        assemble_index = list_of(list, int_of)?;
        check("assemble_index", assemble_index.len())?;
    }
    let mut pos: [Vec<f32>; 3] = Default::default();
    for (key, values) in ["pos_x", "pos_y", "pos_z"].into_iter().zip(&mut pos) {
        if let Some(list) = object_json.get(key) {
            *values = list_of(list, float_of)?;
            check(key, values.len())?;
        }
    }
    Ok(AssembleObject { path, subtype, count, filaments, assemble_index, pos, print_params: read_params(object_json, "print_params")?, height_ranges: read_ranges(object_json)? })
}

/// The object of one part of the list, in a model of its own.
struct LoadedPart {
    object_name: String,
    /// The object's place in the temporary model.
    object: usize,
    /// The colours of an OBJ set its filaments.
    skip_filament: bool,
}

/// `load_assemble_object`
fn load_assemble_object(assemble_object: &AssembleObject, what: &str, temp_model: &mut Model, all_colours: &mut Vec<RGBA>, max_filament_count: i32) -> Result<LoadedPart, RunStepRefusal> {
    let path = assemble_object.path.as_str();
    if !Path::new(path).exists() {
        return fail(CLI_FILE_NOTFOUND, format!("The assemble list names {what}, which does not exist; check the path"));
    }
    let file_name = path.rsplit(std::path::MAIN_SEPARATOR).next().unwrap_or(path);
    let has_extension = |extension: &str| path.to_ascii_lowercase().ends_with(extension);
    let bambu = is_bambu();
    if has_extension(".stl") {
        read_from(path);
        let Ok(mesh) = libslic3r::stl::read_stl_file(Path::new(path)) else {
            return fail(CLI_DATA_FILE_ERROR, format!("The STL {what} could not be read; check the file"));
        };
        if mesh.triangle_count() == 0 {
            return fail(CLI_DATA_FILE_ERROR, format!("The STL {what} holds no mesh; check the file"));
        }
        let object_name = file_name[..file_name.len() - 4].to_owned();
        temp_model.add_object_with_mesh(&format!("{object_name}_1"), path, ModelMesh::from_triangle_mesh(&mesh));
        return Ok(LoadedPart { object_name, object: temp_model.objects.len() - 1, skip_filament: false });
    }
    if !has_extension(".obj") || bambu && assemble_object.subtype != ModelVolumeType::ModelPart {
        return fail(CLI_INVALID_PARAMS, format!("The assemble list names {what}; it takes STL files, and OBJ files as normal parts."));
    }
    let mut message = String::new();
    let mut obj_info = ObjInfo::new();
    read_from(path);
    let Ok(mesh) = load_obj(Path::new(path), &mut obj_info, &mut message, false) else {
        return fail(CLI_DATA_FILE_ERROR, format!("The OBJ {what} holds no usable mesh: {message}; check the file"));
    };
    // The ObjInfo of Snapmaker Orca has no lost_material_name (Format/OBJ.hpp:12-25).
    if !obj_info.lost_material_name.is_empty() && crate::engine_choice::current().name != "snapmaker" {
        return fail(CLI_DATA_FILE_ERROR, format!("The OBJ {what} uses the material {}, which its MTL file lacks; check the file", obj_info.lost_material_name));
    }
    if !obj_info.face_colors.is_empty() && obj_info.face_colors.len() < mesh.triangle_count() {
        return fail(CLI_DATA_FILE_ERROR, format!("The OBJ {what} gives some faces no colour; check its MTL and OBJ files."));
    }
    let object_name = file_name[..file_name.len() - 4].to_owned();
    let mut obj_temp_model = Model::new();
    obj_temp_model.add_object_with_mesh(&format!("{object_name}_1"), path, ModelMesh::from_triangle_mesh(&mesh));
    let per_vertex = !obj_info.vertex_colors.is_empty();
    let skip_filament = per_vertex || !obj_info.face_colors.is_empty() && !obj_info.has_uv_png;
    if skip_filament {
        let (colours, mtl_colors) = if per_vertex {
            (&obj_info.vertex_colors, None)
        } else {
            (&obj_info.face_colors, obj_info.first_time_using_makerlab.then_some(obj_info.mtl_colors.as_slice()))
        };
        let (filament_ids, first_filament_id) = convert_obj_cluster_colors(colours, all_colours, max_filament_count, mtl_colors);
        if let Some(&front) = filament_ids.first() {
            let first = if bambu { first_filament_id as u8 } else { front };
            if !Model::obj_import_color_deal(&filament_ids, Some(first), Some(&mut obj_temp_model), Some(&|_| per_vertex), None) {
                return fail(CLI_DATA_FILE_ERROR, format!("The colours of the OBJ {what} could not be turned into filaments; check the file"));
            }
        }
    }
    temp_model.add_object_clone(&obj_temp_model.objects[0]);
    Ok(LoadedPart { object_name, object: temp_model.objects.len() - 1, skip_filament })
}

/// `ModelVolume::get_extruders()` of the engine, without the global feature filaments: the process settings are not loaded yet.
fn volume_extruders(volume: &ModelVolume, object: &ModelObject) -> Vec<i32> {
    match crate::engine_choice::current().name {
        "bambu" => volume.get_extruders(object, &GlobalFeatureFilaments::default()),
        "orca" => libslic3r_orca::front_end::volume_extruders(volume, object),
        _ => libslic3r_snapmaker::print::volume_extruders(volume, object),
    }
}

/// `construct_assemble_list`
fn construct_assemble_list(list: &mut AssembleList) -> Result<(), RunStepRefusal> {
    let thrown = |e: ConfigurationError| RunStepRefusal::new(CLI_DATA_FILE_ERROR, format!("The assemble list's parts could not be built: {e}; check the file"));
    let mut subst = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::Enable);
    let mut temp_model = Model::new();
    let bambu = is_bambu();
    let AssembleList { plates, model, plate_configs, colours } = list;
    plate_configs.clear();
    for (index, plate) in plates.iter_mut().enumerate() {
        let mut merged_objects = BTreeMap::new();
        let mut used_filaments = BTreeSet::new();
        let place = format!("plate {}", index + 1);
        let mut plate_config = DynamicPrintConfig::new();
        for (key, value) in &plate.plate_params {
            plate_config.set_deserialize(key, value, &mut subst, false).map_err(thrown)?;
        }
        plate_configs.push(plate_config);

        for (obj_index, mut part) in std::mem::take(&mut plate.objects).into_iter().enumerate() {
            let what = format!("{} ({place}, object {})", part.path, obj_index + 1);
            let LoadedPart { object_name, object, skip_filament } = load_assemble_object(&part, &what, &mut temp_model, colours, extruder_max())?;
            let first = &mut temp_model.objects[object];
            let set_filament = |object: &mut ModelObject, id: i32| object.config.set_key_value("extruder", Box::new(ConfigOptionInt::with_value(id)));
            if skip_filament {
                for volume in &first.volumes {
                    used_filaments.extend(volume_extruders(volume, first));
                }
            } else {
                let Some(&filament) = part.filaments.first() else {
                    return fail(CLI_CONFIG_FILE_ERROR, format!("The assemble list gives {what} no filament; give a filament for it"));
                };
                set_filament(first, filament);
                used_filaments.insert(filament);
                plate.asked_filaments.entry(filament).or_insert_with(|| part.path.clone());
            }
            apply_params(&mut first.config, &part.print_params, &mut subst).map_err(thrown)?;
            let normal_part = !bambu || part.subtype == ModelVolumeType::ModelPart;
            if !part.height_ranges.is_empty() {
                if !normal_part {
                    return fail(CLI_INVALID_PARAMS, format!("The assemble list gives {what} height ranges; only a normal part can have them."));
                }
                apply_ranges(first, &part.height_ranges, &mut subst).map_err(thrown)?;
            }
            for values in &mut part.pos {
                if values.is_empty() {
                    values.push(0.);
                }
            }
            if part.assemble_index.is_empty() {
                if !normal_part {
                    return fail(CLI_INVALID_PARAMS, format!("The assemble list gives {what} no assemble_index; only a normal part can stand as its own object."));
                }
                part.assemble_index.push(0);
            }
            if !normal_part && part.assemble_index[0] == 0 {
                return fail(CLI_INVALID_PARAMS, format!("The assemble list gives {what} assemble_index 0; only a normal part can stand as its own object."));
            }
            first.translate(f64::from(part.pos[0][0]), f64::from(part.pos[1][0]), f64::from(part.pos[2][0]));
            merge_or_add_object(plate, model, part.assemble_index[0], &mut merged_objects, first, part.subtype);

            // The entry of a copy in a list with one entry for each copy, or one for all.
            for copy_index in 1..part.count as usize {
                let copy = temp_model.objects.remove(object);
                temp_model.add_object_clone(&copy);
                temp_model.objects.insert(object, copy);
                let copy_obj = temp_model.objects.last_mut().expect("the copy was added");
                copy_obj.name = format!("{object_name}_{}", copy_index + 1);
                // As the official: a copy of the first (already moved) object, moved again by its own position.
                let of_copy = |values: &[f32]| f64::from(values.get(copy_index).copied().unwrap_or(values[0]));
                copy_obj.translate(of_copy(&part.pos[0]), of_copy(&part.pos[1]), of_copy(&part.pos[2]));
                if !skip_filament {
                    let filament = part.filaments.get(copy_index).copied().unwrap_or(part.filaments[0]);
                    set_filament(copy_obj, filament);
                    used_filaments.insert(filament);
                    plate.asked_filaments.entry(filament).or_insert_with(|| part.path.clone());
                }
                let assemble_index = part.assemble_index.get(copy_index).copied().unwrap_or(part.assemble_index[0]);
                if !normal_part && assemble_index == 0 {
                    return fail(
                        CLI_INVALID_PARAMS,
                        format!("The assemble list gives copy {} of {what} assemble_index 0; only a normal part can stand as its own object.", copy_index + 1),
                    );
                }
                merge_or_add_object(plate, model, assemble_index, &mut merged_objects, copy_obj, part.subtype);
            }
        }

        // The settings of each merged object (B 1291-1329; O 1082-1120).
        for (assemble_index, &object) in &merged_objects {
            if let Some(params) = plate.assembled_params.get(assemble_index) {
                apply_params(&mut model.objects[object].config, &params.print_params, &mut subst).map_err(thrown)?;
                apply_ranges(&mut model.objects[object], &params.height_ranges, &mut subst).map_err(thrown)?;
            }
        }
        plate.filaments_count = used_filaments.len() as i32;
        plate.plate_params.clear();
    }
    Ok(())
}

/// `load_assemble_list`
pub(crate) fn load_assemble_list(file: &str) -> Result<AssembleList, RunStepRefusal> {
    let mut list = AssembleList { plates: load_assemble_plate_list(file)?, ..Default::default() };
    construct_assemble_list(&mut list)?;
    list.model.add_default_instances();
    Ok(list)
}

/// `assemble_filament_refusal`: a filament number of the list past the filaments the run has. The highest number asked, so that the
/// sentence names the count that serves the whole list.
pub(crate) fn assemble_filament_refusal(plates: &[AssemblePlate], filament_count: usize) -> Option<String> {
    let mut highest: Option<(i32, &str, usize)> = None;
    for (plate_index, plate) in plates.iter().enumerate() {
        if let Some((&id, path)) = plate.asked_filaments.last_key_value().filter(|(id, _)| **id > highest.map_or(0, |(id, ..)| id)) {
            highest = Some((id, path, plate_index + 1));
        }
    }
    let (highest, path, on_plate) = highest.filter(|(id, ..)| *id as usize > filament_count)?;
    Some(format!(
        "The assemble list gives object {path} on plate {on_plate} filament {highest}, but this run has {filament_count} filament(s); name \
         {highest} filaments with --filament-preset or --load-filaments, or give the object a filament from 1 to {filament_count}."
    ))
}
