//! src/cli_plate_report.cpp: what an exported project says of a plate this run sliced. The figures of result.json are
//! `libslic3r::app_slice`'s.

use std::collections::BTreeMap;

use libslic3r::app_slice::run_exports::WrittenPlate;
use libslic3r::bounding_box::BoundingBoxf;
use libslic3r::config::{ConfigBase, ConfigOption, ConfigOptionResolver, ConfigOptionStrings};
use libslic3r::format::bbs_3mf::{ParseFilamentInfoInput, PlateData, PlateMixedFilamentInfo};
use libslic3r::gcode::g_code_processor::{ETimeMode, GCodeProcessorResult};
use libslic3r::gcode::thumbnail_data::{BBoxData, PlateBBoxData};
use libslic3r::print_config::config_def::DynamicPrintConfig;

/// The members of `PlateOutcome` (src/cli_result_json.hpp) that only the exported project reads.
pub(crate) struct PlateRecord {
    pub plate_id: i32,
    pub plate_data: PlateData,
    pub plate_bbox: PlateBBoxData,
    /// `derived_filament_map` and `derived_filament_map_mode`
    pub derived_filament_map: Option<(Vec<i32>, String)>,
}

/// cli_plate_report.cpp:36-65 `bambu_catalog_filament_id`: OrcaSlicer's own id of a filament as a Bambu Lab printer knows it.
fn bambu_catalog_filament_id(orca_filament_id: &str) -> String {
    use std::sync::OnceLock;
    static TO_BAMBU: OnceLock<BTreeMap<String, String>> = OnceLock::new();
    let to_bambu = TO_BAMBU.get_or_init(|| {
        let path = crate::cli_slice_export::resources_dir().join("printers/bambu_filament_ids.json");
        let shown = path.display();
        let Ok(text) = std::fs::read_to_string(&path) else {
            eprintln!(
                "warning: {shown} is missing; filament ids are written as OrcaSlicer names them, which a Bambu Lab printer does not know"
            );
            return BTreeMap::new();
        };
        let read = || -> Result<BTreeMap<String, String>, String> {
            let doc: serde_json::Value = serde_json::from_str(&text).map_err(|e| e.to_string())?;
            let rows = doc["filaments"].as_object().ok_or("no filaments")?;
            rows.iter().map(|(id, row)| Ok((id.clone(), row["bambu_id"].as_str().ok_or("no bambu_id")?.to_owned()))).collect()
        };
        read().unwrap_or_else(|e| {
            eprintln!("warning: {shown} cannot be read ({e}); filament ids are written as OrcaSlicer names them");
            BTreeMap::new()
        })
    });
    to_bambu.get(orca_filament_id).cloned().unwrap_or_else(|| orca_filament_id.to_owned())
}

pub(crate) fn strings<'a>(config: &'a DynamicPrintConfig, key: &str) -> &'a [String] {
    config.option(key).and_then(|option| option.as_any().downcast_ref::<ConfigOptionStrings>()).map_or(&[], |list| &list.values)
}

/// `ConfigOptionVector::get_at`: the first value stands for one that is missing.
fn get_at(values: &[String], index: i32) -> Option<&String> {
    usize::try_from(index).ok().and_then(|index| values.get(index)).or(values.first())
}

/// The input of `PlateData::parse_filament_info` (Format/bbs_3mf.cpp of each engine): OrcaSlicer reads what a filament is used
/// for from its volumes, and Snapmaker Orca's plates say neither that nor the nozzles.
fn filament_info_input(result: &GCodeProcessorResult) -> ParseFilamentInfoInput {
    let engine = crate::engine_choice::current().name;
    let statistics = &result.print_statistics;
    let by_filament = |values: &BTreeMap<usize, f64>| values.iter().map(|(&id, &value)| (id as i32, value)).collect::<BTreeMap<i32, f64>>();
    let total_volumes_per_extruder = by_filament(&statistics.total_volumes_per_extruder);
    let mut input = ParseFilamentInfoInput {
        filament_diameters: result.filament_diameters.clone(),
        filament_densities: result.filament_densities.clone(),
        warnings: result.warnings.clone(),
        ..Default::default()
    };
    if engine != "snapmaker" {
        if let Some(group) = &result.nozzle_group_result {
            input.nozzles_for_filament = total_volumes_per_extruder.keys().map(|&id| (id, group.get_nozzles_for_filament(id))).collect();
            input.layered_nozzle_group_result = Some((**group).clone());
        }
    }
    match engine {
        "bambu" => {
            input.load_time_per_filament = by_filament(&statistics.load_time_per_filament);
            input.unload_time_per_filament = by_filament(&statistics.unload_time_per_filament);
            input.used_filaments = result.used_filaments.iter().map(|used| (used.filament_id, used.use_for_support, used.use_for_object)).collect();
            input.directly_used_filaments = result.directly_used_filaments.clone();
            input.has_used_mixed_filaments = !result.used_mixed_filaments.is_empty();
        }
        "orca" => {
            let printed = |volumes: &BTreeMap<usize, f64>, id: i32| volumes.get(&(id as usize)).is_some_and(|&volume| volume > libslic3r::libslic3r::EPSILON);
            input.used_filaments = total_volumes_per_extruder
                .keys()
                .map(|&id| (id, printed(&statistics.support_volumes_per_extruder, id), printed(&statistics.model_volumes_per_extruder, id)))
                .collect();
        }
        _ => {}
    }
    input.total_volumes_per_extruder = total_volumes_per_extruder;
    input
}

/// `bed_type_to_gcode_string` (PrintConfig.hpp) of the plate type `config` states.
fn bed_type_to_gcode_string(config: &DynamicPrintConfig) -> Option<&'static str> {
    Some(match config.opt_serialize("curr_bed_type").ok()?.as_str() {
        "Supertack Plate" => "supertack_plate",
        "Cool Plate" => "cool_plate",
        "Textured Cool Plate" => "textured_cool_plate",
        "Engineering Plate" => "eng_plate",
        "High Temp Plate" => "hot_plate",
        "Textured PEI Plate" => "textured_plate",
        _ => "unknown",
    })
}

/// cli_plate_report.cpp:361-531 `record_plate_for_export`: the plate as the exported project states it, and its
/// Metadata/plate_N.json.
pub(crate) fn record_plate_for_export(plate: WrittenPlate<'_>, skipped: &[i32], skip_useless_pick: bool) -> PlateRecord {
    let engine = crate::engine_choice::current().name;
    let WrittenPlate { plate_id, gcode_path, exported, config, origin, model, derived_filament_map } = plate;
    let result = &exported.result;
    let mut pd = PlateData::new();
    pd.plate_index = (plate_id - 1).max(0);
    pd.gcode_file = gcode_path.to_string_lossy().into_owned();
    pd.is_sliced_valid = true;
    pd.gcode_prediction = (result.print_statistics.modes[ETimeMode::Normal as usize].time as i32).to_string();
    pd.toolpath_outside = result.toolpath_outside;
    pd.timelapse_warning_code = result.timelapse_warning_code;
    pd.is_label_object_enabled = result.label_object_enabled;
    if engine != "snapmaker" {
        pd.limit_filament_maps = result.limit_filament_maps.clone();
        pd.layer_filaments = result.layer_filaments.clone();
        pd.filament_change_sequence = result.filament_change_sequence.clone();
        pd.nozzle_change_sequence = result.nozzle_change_sequence.clone();
        pd.optimal_assignment = result.optimal_assignment.clone();
        pd.filament_maps = exported.filament_maps.clone();
    }
    if exported.total_weight != 0. {
        pd.gcode_weight = format!("{:.2}", exported.total_weight);
    }
    pd.is_support_used = exported.is_support_used;
    pd.parse_filament_info(Some(&filament_info_input(result)));
    if engine == "orca" {
        // OrcaSlicer from 2.5 (PartPlate.cpp 8485-8523 at f92a7c0).
        pd.first_layer_time = format!("{:.6}", result.initial_layer_time);
        let used_mixed = if result.used_mixed_filaments.is_empty() { &exported.used_mixed_filaments } else { &result.used_mixed_filaments };
        let at = |key: &str, id: u32| strings(&exported.config, key).get(id as usize).cloned().unwrap_or_default();
        for &id in used_mixed {
            pd.mixed_filaments_info.push(PlateMixedFilamentInfo {
                id: id as i32 + 1,
                type_: at("filament_type", id),
                color: at("filament_colour", id),
                components: at("filament_mixed_components", id),
            });
        }
        if let Some(statistics) = &exported.statistics {
            pd.statistics.clone_from(statistics);
        }
    }
    pd.skipped_objects = skipped.iter().map(|&id| id as usize).collect();
    if let Some(nozzles) = config.option("nozzle_diameter") {
        pd.nozzle_diameters = ConfigOption::serialize(nozzles).unwrap_or_default();
    }
    let (colours, ids) = (strings(config, "filament_colour"), strings(config, "filament_ids"));
    let states_types = !strings(config, "filament_type").is_empty();
    let bambu_lab = engine == "orca" && config.opt_serialize("printer_model").is_ok_and(|model| model.starts_with("Bambu Lab"));
    for info in &mut pd.slice_filaments_info {
        info.type_ = if states_types { config.get_filament_type_displayed(&mut String::new(), info.id) } else { String::new() };
        info.color = get_at(colours, info.id).cloned().unwrap_or_else(|| "#FFFFFF".to_owned());
        info.filament_id = get_at(ids, info.id).cloned().unwrap_or_default();
        if bambu_lab {
            info.filament_id = bambu_catalog_filament_id(&info.filament_id);
        }
    }
    // --skip-useless-pick: a plate of one object needs no object labels (BambuStudio.cpp 7486-7498).
    if skip_useless_pick {
        use libslic3r::model::ModelInstanceEPrintVolumeState::ModelInstancePvsInside;
        let instances = model.objects.iter().flat_map(|object| &object.instances);
        if instances.filter(|instance| instance.printable && instance.print_volume_state == ModelInstancePvsInside).count() == 1 {
            pd.is_label_object_enabled = false;
        }
    }
    // The plate's first-layer boxes, Metadata/plate_N.json, on the plate: the objects' boxes come without the plate offset, and
    // the tower's corners take the plate's origin off.
    let mut bbox = PlateBBoxData {
        is_seq_print: config.opt_serialize("print_sequence").is_ok_and(|sequence| sequence == "by object"),
        first_extruder: exported.first_extruder as i32,
        ..Default::default()
    };
    if let Some(bed) = bed_type_to_gcode_string(config) {
        bbox.bed_type = bed.to_owned();
    }
    let nozzles = config.option("nozzle_diameter").and_then(|option| option.vector_values_any()?.downcast_ref::<Vec<f64>>());
    if let Some(&nozzle) = nozzles.and_then(|nozzles| nozzles.get(exported.first_extruder as usize).or(nozzles.first())) {
        bbox.nozzle_diameter = nozzle as f32;
    }
    let scale = libslic3r::libslic3r::scaling_factor();
    let mut bbox_all = BoundingBoxf::new();
    let mut add = |data: BBoxData, bb: BoundingBoxf| {
        bbox_all.merge_bb(&bb);
        bbox.bbox_objs.push(BBoxData { bbox: vec![bb.min.x, bb.min.y, bb.max.x, bb.max.y], ..data });
    };
    for of in &exported.first_layer_boxes {
        let mut bb = BoundingBoxf::new();
        bb.min = libslic3r::geometry::Vec2d::new(of.bbox.min.x as f64 * scale, of.bbox.min.y as f64 * scale);
        bb.max = libslic3r::geometry::Vec2d::new(of.bbox.max.x as f64 * scale, of.bbox.max.y as f64 * scale);
        bb.defined = bb.min.x < bb.max.x && bb.min.y < bb.max.y;
        let area = of.area * (scale * scale) as f32;
        add(BBoxData { id: of.id as i32, name: of.name.clone(), area, layer_height: of.layer_height, bbox: Vec::new() }, bb);
    }
    if let Some((min, max)) = exported.wipe_tower_corners {
        let mut bb = BoundingBoxf::new();
        bb.min = libslic3r::geometry::Vec2d::new(min.x as f64 * scale - origin.0, min.y as f64 * scale - origin.1);
        bb.max = libslic3r::geometry::Vec2d::new(max.x as f64 * scale - origin.0, max.y as f64 * scale - origin.1);
        bb.defined = min.x < max.x && min.y < max.y;
        // The C++ sets neither the area nor the layer height of this box: they hold what the last object's left in their place.
        let (area, layer_height) = exported.first_layer_boxes.last().map_or((0.0, 0.0), |of| (of.area * (scale * scale) as f32, of.layer_height));
        add(BBoxData { id: (plate_id - 1).max(0) + 1000, name: "wipe_tower".to_owned(), area, layer_height, bbox: Vec::new() }, bb);
    }
    bbox.bbox_all = vec![bbox_all.min.x, bbox_all.min.y, bbox_all.max.x, bbox_all.max.y];
    for info in &pd.slice_filaments_info {
        bbox.filament_ids.push(info.id);
        bbox.filament_colors.push(info.color.clone());
    }
    PlateRecord { plate_id, plate_data: pd, plate_bbox: bbox, derived_filament_map }
}
