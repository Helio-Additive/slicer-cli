//! Print.cpp:5314-5929 `Print::export_cached_data` and `Print::load_cached_data`: the slicing of a plate, one JSON file for each
//! print object, and a print that starts from such files. The (de)serializers of its parts are [`super::print_json`].
//!
//! The layers of a print live in the print objects of `Print::apply` once its G-code is written, and in the live objects before
//! ([`super::export_applied`]).

use super::print_json::{self, FromJson, LayerRegionWithHash, ToJson};
use super::faithful;
use crate::extrusion_entity::{ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionLoopRole, ExtrusionRole};
use crate::layer::{Layer, LayerRegion};
use crate::object_id::ObjectID;
use crate::surface::SurfaceType;
use crate::utils::{
    CLI_EXPORT_CACHE_DIRECTORY_CREATE_FAILED, CLI_IMPORT_CACHE_DATA_CAN_NOT_USE, CLI_IMPORT_CACHE_LOAD_FAILED,
    CLI_IMPORT_CACHE_NOT_FOUND,
};
use rayon::prelude::*;
use serde_json::{Map, Value};
use std::path::Path;

/// What the engines store of a slicing in their own way.
#[derive(Clone, Copy, Debug)]
pub struct CachedDataFormat {
    /// The name of a file has the count and the hash of the print's regions behind the object's id. The others name the object only.
    pub names_regions: bool,
    /// The folder is emptied first.
    pub empties_folder: bool,
    /// A path states its `overhang_degree` and `curve_degree`, a region its `adaptive_merge_patches`.
    pub states_degrees_and_patches: bool,
    /// A support layer states its `support_type`.
    pub states_support_type: bool,
    /// The line of a path has the three coordinates of its points and nothing else, a form `load_cached_data` does not read.
    pub lines_in_space: bool,
    /// The number of an extrusion role is its place here.
    pub roles: &'static [ExtrusionRole],
    /// The number of a surface type is its place here.
    pub surface_types: &'static [SurfaceType],
    /// The bits of a loop: of the default, of the inner wall of a contour, of a skirt, of a hole and of a second wall.
    pub loop_roles: [u8; 5],
    /// The indentation of the file that is written to be read by people.
    pub indent: &'static str,
}

impl CachedDataFormat {
    /// Bambu Studio's. ExtrusionEntity.hpp:45-85, Surface.hpp:9-30.
    pub const BAMBU_STUDIO: Self = Self {
        names_regions: true,
        empties_folder: false,
        states_degrees_and_patches: true,
        states_support_type: false,
        lines_in_space: false,
        roles: {
            use ExtrusionRole::*;
            &[
                None, Perimeter, ExternalPerimeter, OverhangPerimeter, InternalInfill, SolidInfill, FloatingVerticalShell, TopSolidInfill,
                BottomSurface, Ironing, BridgeInfill, GapFill, Skirt, Brim, SupportMaterial, SupportMaterialInterface, SupportTransition,
                SupportIroning, WipeTower, Custom, Flush, Mixed,
            ]
        },
        surface_types: {
            use SurfaceType::*;
            &[Top, Bottom, BottomBridge, Internal, FloatingVerticalShell, InternalSolid, SubTop, InternalBridge, InternalVoid, Perimeter]
        },
        loop_roles: [1, 2, 4, 8, 16],
        indent: "    ",
    };

    /// `enum ExtrusionRole` of OrcaSlicer and Snapmaker Orca (ExtrusionEntity.hpp).
    pub const ORCA_ROLES: &'static [ExtrusionRole] = {
        use ExtrusionRole::*;
        &[
            None, Perimeter, ExternalPerimeter, OverhangPerimeter, InternalInfill, SolidInfill, TopSolidInfill, BottomSurface, Ironing,
            BridgeInfill, InternalBridgeInfill, GapFill, Skirt, Brim, SupportMaterial, SupportMaterialInterface, SupportTransition, WipeTower,
            Custom, Mixed,
        ]
    };

    /// `enum SurfaceType` of OrcaSlicer and Snapmaker Orca (Surface.hpp).
    pub const ORCA_SURFACE_TYPES: &'static [SurfaceType] = {
        use SurfaceType::*;
        &[
            Top, Bottom, BottomBridge, InternalAfterExternalBridge, Internal, InternalSolid, InternalBridge, SecondInternalBridge, InternalVoid,
            Perimeter,
        ]
    };

    /// `enum ExtrusionLoopRole` of OrcaSlicer and Snapmaker Orca (ExtrusionEntity.hpp): the default is no bit, and there is no
    /// second wall.
    pub const ORCA_LOOP_ROLES: [u8; 5] = [0, 2, 4, 1, 0];

    pub(super) fn role_number(&self, role: ExtrusionRole) -> usize {
        self.roles.iter().position(|&of| of == role).unwrap_or_default()
    }

    pub(super) fn role(&self, number: i64) -> ExtrusionRole {
        self.roles.get(number as u8 as usize).copied().unwrap_or(ExtrusionRole::None)
    }

    pub(super) fn surface_type_number(&self, surface_type: SurfaceType) -> usize {
        self.surface_types.iter().position(|&of| of == surface_type).unwrap_or_default()
    }

    pub(super) fn surface_type(&self, number: i64) -> SurfaceType {
        self.surface_types.get(number as u8 as usize).copied().unwrap_or(SurfaceType::Internal)
    }

    pub(super) fn loop_role_number(&self, role: ExtrusionLoopRole) -> u8 {
        LOOP_ROLES.iter().zip(self.loop_roles).filter(|(of, _)| role.contains(**of)).fold(0, |bits, (_, bit)| bits | bit)
    }

    pub(super) fn loop_role(&self, number: i64) -> ExtrusionLoopRole {
        let given = LOOP_ROLES.iter().zip(self.loop_roles).filter(|(_, bit)| number as u8 & bit != 0);
        let bits = given.fold(0, |bits, (of, _)| bits | of.0);
        if bits == 0 && self.loop_roles[0] == 0 { ExtrusionLoopRole::DEFAULT } else { ExtrusionLoopRole(bits) }
    }
}

/// The roles `CachedDataFormat::loop_roles` has the bits of.
const LOOP_ROLES: [ExtrusionLoopRole; 5] = [
    ExtrusionLoopRole::DEFAULT,
    ExtrusionLoopRole::CONTOUR_INTERNAL_PERIMETER,
    ExtrusionLoopRole::SKIRT,
    ExtrusionLoopRole::PERIMETER_HOLE,
    ExtrusionLoopRole::SECOND_PERIMETER,
];

fn format() -> &'static CachedDataFormat {
    crate::engine::engine().cached_data_format()
}

/// The slicing of a print object as its file has it, in the form of the C++: the walls of an island are a collection.
#[derive(Clone)]
pub(crate) struct LoadedSlicing {
    pub layers: Vec<Layer>,
    pub support_layers: Vec<faithful::SupportLayer>,
    pub first_layer_groups: Vec<faithful::groupedVolumeSlices>,
}

/// `json.dump()` of the file: every element on a line of its own, indented by `indent`, and a line end.
fn dump(json: &Value, indent: &str) -> String {
    let mut text = String::new();
    crate::desensitize::nlohmann_dump(json, true, usize::from(!indent.is_empty()), 0, &mut text);
    if indent.is_empty() {
        text.push('\n');
        return text;
    }
    // A string has no line end of its own in it, so the blanks at the start of a line are the indentation.
    let mut out = String::with_capacity(text.len() * 2);
    for line in text.lines() {
        let content = line.trim_start_matches(' ');
        (0..line.len() - content.len()).for_each(|_| out.push_str(indent));
        out.push_str(content);
        out.push('\n');
    }
    out
}

fn array<T: ToJson>(values: &[T]) -> Value {
    Value::Array(values.iter().map(print_json::to_value).collect())
}

/// Print.cpp:5320-5363 `convert_layer_to_json`, the lambda of `export_cached_data`.
fn convert_layer_to_json(layer: &Layer, slices: (&[crate::geometry::ExPolygon], &[crate::geometry::BoundingBox]), hashes: &[u64]) -> Map<String, Value> {
    let regions = layer.regions().iter().map(|layer_region| {
        print_json::to_value(&LayerRegionWithHash { layer_region, config_hash: hashes.get(layer_region.region_id()).copied().unwrap_or_default() })
    });
    let mut json = Map::new();
    json.insert("print_z".into(), layer.print_z.into());
    json.insert("height".into(), layer.height.into());
    json.insert("slice_z".into(), layer.slice_z.into());
    json.insert("layer_id".into(), layer.id().into());
    json.insert(print_json::JSON_LAYER_SLICED_POLYGONS.into(), array(slices.0));
    json.insert(print_json::JSON_LAYER_SLLICED_BBOXES.into(), array(slices.1));
    json.insert(print_json::JSON_LAYER_OVERHANG_POLYGONS.into(), array(&layer.loverhangs));
    json.insert(print_json::JSON_LAYER_OVERHANG_BBOX.into(), print_json::to_value(&layer.loverhangs_bbox));
    json.insert(print_json::JSON_LAYER_REGIONS.into(), Value::Array(regions.collect()));
    json
}

/// Print.cpp:5455-5492: a support layer of the file.
fn convert_support_layer_to_json(support_layer: &faithful::SupportLayer) -> Value {
    let layer = &support_layer.layer;
    // The slices of a support layer that `TreeSupport::draw_circles()` gave it.
    let lslices = if layer.support_lslices.is_empty() { &layer.lslices } else { &layer.support_lslices };
    let mut json = convert_layer_to_json(layer, (lslices, &layer.lslices_bboxes), &[]);
    json.insert("interface_id".into(), support_layer.interface_id().into());
    if format().states_support_type {
        json.insert("support_type".into(), i32::from(layer.support_inner_tree).into());
    }
    json.insert(print_json::JSON_SUPPORT_LAYER_ISLANDS.into(), array(&support_layer.support_islands));
    json.insert(print_json::JSON_SUPPORT_LAYER_FILLS.into(), print_json::collection_to_json(&support_layer.support_fills));
    Value::Object(json)
}

/// Print.cpp:5434-5531: the file of a print object.
fn object_to_json(print: &faithful::Print, object: &faithful::PrintObject, identify_id: usize) -> Value {
    let hashes: Vec<u64> = object.all_regions().iter().map(|region| region.borrow().config_hash()).collect();
    let layers = object.m_layers.par_iter().map(|layer| {
        // Not every engine's live layers carry the boxes; they are the extents of the slices.
        let bboxes: Vec<_> = layer.lslices.iter().map(crate::support::tree_support::get_extents_expolygon).collect();
        Value::Object(convert_layer_to_json(layer, (&layer.lslices, &bboxes), &hashes))
    });
    let support_layers = object.m_support_layers.par_iter().map(convert_support_layer_to_json);
    let layers = layers.collect::<Vec<_>>();
    let support_layers = support_layers.collect::<Vec<_>>();
    let volumes = &object.model_object(print).volumes;
    let groups = object.firstLayerObjGroups().iter().map(|group| {
        // The volumes by their place in the object.
        let mut group = group.clone();
        for id in &mut group.volume_ids {
            if let Some(index) = volumes.iter().position(|volume| volume.id() == *id) {
                *id = ObjectID { id: index };
            }
        }
        print_json::to_value(&group)
    });
    let mut json = Map::new();
    json.insert("name".into(), object.model_object(print).name.clone().into());
    json.insert("identify_id".into(), identify_id.into());
    json.insert("layers".into(), Value::Array(layers));
    json.insert("support_layers".into(), Value::Array(support_layers));
    json.insert("first_layer_groups".into(), Value::Array(groups.collect()));
    Value::Object(json)
}

/// The id of the first instance of a print object: the one its project states, or the instance's own.
fn identify_id(print: &faithful::Print, object: &faithful::PrintObject) -> usize {
    let instance = &object.model_object(print).instances[object.instances()[0].model_instance];
    if instance.loaded_id > 0 { instance.loaded_id } else { instance.id().id }
}

/// The name of the file of a print object.
fn file_name(print: &faithful::Print, directory: &str, identify_id: usize) -> String {
    if !format().names_regions {
        return format!("{directory}/obj_{identify_id}.json");
    }
    let mut hash_values = 0;
    for region in &print.m_print_regions {
        faithful::boost_hash_combine(&mut hash_values, region.borrow().config_hash());
    }
    format!("{directory}/obj_{identify_id}_{}_{hash_values}.json", print.m_print_regions.len())
}

/// The walls of a region as the live objects hold them, one after the other, from the collections of the islands.
fn flatten_perimeters(layerm: &mut LayerRegion) {
    let mut flat = ExtrusionEntityCollection::new();
    flat.no_sort = layerm.perimeters.no_sort;
    layerm.perimeter_islands.clear();
    for entity in std::mem::take(&mut layerm.perimeters.entities) {
        match entity {
            ExtrusionEntityType::Collection(mut island) => {
                let first = flat.entities.len();
                flat.entities.append(&mut island.entities);
                layerm.perimeter_islands.push((first..flat.entities.len(), *island));
            }
            entity => flat.entities.push(entity),
        }
    }
    layerm.entity_cooling_nodes = vec![-1; flat.entities.len()];
    layerm.perimeters = flat;
}

/// Whether an extrusion path is anywhere in `json`.
fn has_path(json: &Value) -> bool {
    match json {
        Value::Object(members) => members.contains_key(print_json::JSON_EXTRUSION_POLYLINE) || members.values().any(has_path),
        Value::Array(values) => values.iter().any(has_path),
        _ => false,
    }
}

/// The layers of the file of `object`, Print.cpp:5703-5900. The error is the code of the C++.
fn read_object(object: &faithful::PrintObject, volumes: &[ObjectID], object_id: usize, json: &Value) -> Result<LoadedSlicing, i32> {
    let hashes: Vec<u64> = object.all_regions().iter().map(|region| region.borrow().config_hash()).collect();
    let member = |json: &Value, key: &str| json.get(key).cloned().unwrap_or(Value::Null);
    let list = |json: &Value, key: &str| json.get(key).and_then(Value::as_array).cloned().unwrap_or_default();
    let number = |json: &Value, key: &str| json.get(key).and_then(Value::as_f64).ok_or(CLI_IMPORT_CACHE_LOAD_FAILED);
    let whole = |json: &Value, key: &str| number(json, key).map(|id| id as usize);
    if !member(json, "name").is_string() || !member(json, "identify_id").is_number() {
        return Err(CLI_IMPORT_CACHE_LOAD_FAILED);
    }

    let layers_json = list(json, "layers");
    let mut layers = Vec::with_capacity(layers_json.len());
    for layer_json in &layers_json {
        let (id, height) = (whole(layer_json, "layer_id")?, number(layer_json, "height")?);
        let mut layer = Layer::new(id, object_id, height, number(layer_json, "print_z")?, number(layer_json, "slice_z")?);
        for region_json in list(layer_json, print_json::JSON_LAYER_REGIONS) {
            let config_hash = region_json.get(print_json::JSON_LAYER_REGION_CONFIG_HASH).and_then(Value::as_u64);
            let region = hashes.iter().position(|&hash| Some(hash) == config_hash).ok_or(CLI_IMPORT_CACHE_DATA_CAN_NOT_USE)?;
            layer.add_region(LayerRegion::new(id, region));
        }
        layers.push(layer);
    }
    if format().lines_in_space && layers_json.iter().any(has_path) {
        // `from_json(const json &j, Polyline &)` asks the array for its member "points": "cannot use operator[] with a string argument".
        return Err(CLI_IMPORT_CACHE_LOAD_FAILED);
    }
    let read = layers.par_iter_mut().zip(&layers_json).try_for_each(|(layer, json)| print_json::extract_layer(json, layer));
    read.map_err(|_| CLI_IMPORT_CACHE_LOAD_FAILED)?;
    link_layers(&mut layers);

    let mut support_layers = Vec::new();
    for support_json in list(json, "support_layers") {
        let (id, interface_id) = (whole(&support_json, "layer_id")?, whole(&support_json, "interface_id")?);
        let (height, print_z) = (number(&support_json, "height")?, number(&support_json, "print_z")?);
        let mut support_layer = faithful::SupportLayer::new(id, interface_id, object_id, height, print_z, -1.);
        print_json::extract_support_layer(&support_json, &mut support_layer).map_err(|_| CLI_IMPORT_CACHE_LOAD_FAILED)?;
        if format().states_support_type {
            support_layer.layer.support_inner_tree = whole(&support_json, "support_type")? != 0;
        }
        support_layer.layer.support_interface_id = interface_id;
        support_layers.push(support_layer);
    }

    let mut first_layer_groups = Vec::new();
    for group_json in list(json, "first_layer_groups") {
        let mut group = faithful::groupedVolumeSlices::default();
        faithful::groupedVolumeSlices::from_json(&group_json, &mut group);
        for id in &mut group.volume_ids {
            *id = *volumes.get(id.id).ok_or(CLI_IMPORT_CACHE_LOAD_FAILED)?;
        }
        first_layer_groups.push(group);
    }
    Ok(LoadedSlicing { layers, support_layers, first_layer_groups })
}

/// `upper_layer` and `lower_layer` of the layers of an object.
fn link_layers(layers: &mut [Layer]) {
    let count = layers.len();
    for (at, layer) in layers.iter_mut().enumerate() {
        layer.lower_layer_id = at.checked_sub(1);
        layer.upper_layer_id = (at + 1 < count).then_some(at + 1);
    }
}

impl LoadedSlicing {
    /// The layers and the support layers as a live object holds them.
    pub(crate) fn live_layers(&self) -> (Vec<Layer>, Vec<Layer>) {
        let mut layers = self.layers.clone();
        layers.iter_mut().flat_map(|layer| layer.regions_mut()).for_each(flatten_perimeters);
        let support_layers = self.support_layers.iter().cloned().map(super::export_applied::live_support_layer).collect();
        (layers, support_layers)
    }
}

/// Print.cpp:5595-5929 `int Print::load_cached_data(const std::string& directory)`: the slicing of the print objects of `print`
/// that have a file in `directory`. The error is the code of the C++.
pub(crate) fn load_cached_data(print: &faithful::Print, directory: &str) -> Result<Vec<Option<LoadedSlicing>>, i32> {
    if !Path::new(directory).exists() {
        return Err(CLI_IMPORT_CACHE_NOT_FOUND);
    }
    // Every file is read before the first is used.
    let mut files = Vec::with_capacity(print.m_objects.len());
    for object in &print.m_objects {
        let file_name = file_name(print, directory, identify_id(print, object));
        if !Path::new(&file_name).exists() {
            // maybe a shared object or not generated before
            files.push(None);
            continue;
        }
        let read = std::fs::read(&file_name).ok().and_then(|text| print_json::parse(&text).ok());
        files.push(Some(read));
    }
    if files.iter().any(|file| matches!(file, Some(None))) {
        return Err(CLI_IMPORT_CACHE_LOAD_FAILED);
    }
    let read = print.m_objects.iter().zip(files).enumerate().map(|(k, (object, file))| {
        let Some(Some(json)) = file else { return Ok(None) };
        let volumes: Vec<ObjectID> = object.model_object(print).volumes.iter().map(|volume| volume.id()).collect();
        read_object(object, &volumes, k, &json).map(Some)
    });
    let mut loaded = read.collect::<Result<Vec<_>, i32>>()?;
    // Print.cpp:2294-2318, 2508-2516: an object without a file of its own shares the layers of an equal one that has layers. An
    // object without either is sliced.
    let own: Vec<usize> = (0..loaded.len()).filter(|&k| loaded[k].as_ref().is_some_and(|slicing| !slicing.layers.is_empty())).collect();
    for k in 0..loaded.len() {
        if !own.contains(&k) {
            let object = &print.m_objects[k];
            loaded[k] = own.iter().find(|&&of| print.is_print_object_the_same(object, &print.m_objects[of])).and_then(|&of| loaded[of].clone());
        }
    }
    Ok(loaded)
}

impl super::Print {
    /// Print.cpp:5314-5593 `int Print::export_cached_data(const std::string& directory, int& obj_cnt_exported, bool with_space)`,
    /// of a print whose G-code is written. The error is the code of the C++.
    pub(crate) fn export_cached_data(&mut self, applied: &mut faithful::Print, directory: &str, with_space: bool) -> Result<(), i32> {
        self.lend_layers_for_good(applied);
        let reversed = std::mem::take(&mut self.reversed_by_export).into_inner().unwrap_or_default();
        for object in &mut applied.m_objects {
            for layerm in object.m_layers.iter_mut().flat_map(|layer| layer.regions_mut()) {
                reversed.turn_in_place(&mut layerm.fills.entities);
            }
            for support_layer in &mut object.m_support_layers {
                reversed.turn_in_place(&mut support_layer.support_fills.entities);
            }
        }
        let path = Path::new(directory);
        if format().empties_folder && path.exists() {
            let _ = if path.is_dir() { std::fs::remove_dir_all(path) } else { std::fs::remove_file(path) };
        }
        if !path.exists() && std::fs::create_dir(path).is_err() {
            return Err(CLI_EXPORT_CACHE_DIRECTORY_CREATE_FAILED);
        }
        let print: &faithful::Print = applied;
        for (k, object) in print.m_objects.iter().enumerate() {
            // An object that shares the layers of an equal one, or whose layers came from a file, has none written.
            if !self.objects_sliced.get(k).copied().unwrap_or(true) {
                continue;
            }
            let identify_id = identify_id(print, object);
            let json = object_to_json(print, object, identify_id);
            let text = dump(&json, if with_space { format().indent } else { "" });
            // `std::ofstream` tells nobody that it could not write.
            let _ = std::fs::write(file_name(print, directory, identify_id), text);
        }
        Ok(())
    }
}
