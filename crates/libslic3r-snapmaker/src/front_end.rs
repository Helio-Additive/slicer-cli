//! The front end's part: what the command line and the start of `Print::apply` change in the loaded settings before the
//! engine's classes are set from them.

use crate::config_access::ConfigAccess;
use crate::print::volume_extruders;
use crate::mixed_filament::mixed_filament_manager;
use crate::print_apply::object_config_from_model_object;
use crate::print::applied::{enable_timelapse_print, has_wipe_tower};
use crate::print_config::enums::{BedType, WipeTowerWallType};
use crate::print_config::{normalize_fdm_1, normalize_fdm_2};
use crate::print_object::object_has_brim;
use crate::print_region::collect_object_printing_extruders;
use libslic3r::print_config::config_def::bed_temp_key_of_engine;
use crate::gcode::g_code_processor::{BED_TEMP_TOO_HIGH_THAN_FILAMENT, NOT_SUPPORT_TRADITIONAL_TIMELAPSE, NOZZLE_HRC_CHECKER};
use crate::high_flow_compat::{HighFlowLists, HighFlowResult};
use libslic3r::app_slice::cli_plate_plan::{set_tower_of_plate, tower_of_plate, towers_from_one_corner, PlacedTower, ProjectTowers};
use libslic3r::app_slice::{cli_arrange_exclude_boxes, cli_arrange_instance_totally_inside, emit_event, ArrangeTower, PrimeTowerBox};
use libslic3r::geometry::{Vec2d, Vec3d};
use libslic3r::app_slice::plate_report::{feature_type_times, PlateTimes};
use libslic3r::gcode::g_code_processor::{ETimeMode, PrintEstimatedStatistics};
use crate::g_code::role_to_string;
use libslic3r::bounding_box::{BoundingBoxf, BoundingBoxf3};
use libslic3r::config::{CfgResult, ConfigBase, ConfigEnum, ConfigOption, ConfigSubstitutionContext, ForwardCompatibilitySubstitutionRule, ConfigOptionEnumsGeneric, ConfigOptionFloat, ConfigOptionFloats, ConfigOptionResolver, ConfigOptionStrings, ConfigurationError};
use libslic3r::config::c_atoi_str;
use libslic3r::custom_g_code::Type;
use libslic3r::desktop_presets::{bed_type_name, offered_bed_types, PickedPrinter};
use libslic3r::engine::{FlowTypeConversion, FrontEndJob, PrintApplySettings};
use libslic3r::geometry::geometry::Transform3d;
use libslic3r::model::{Model, ModelObject, ModelVolumeType};
use libslic3r::model_arrange::first_directory;
use libslic3r::print_apply::{generate_print_object_regions, painting_extruders_of, LayerRanges};
use libslic3r::print_config::config_def::{print_config_def, static_print_config_defaults, DynamicPrintConfig};
use libslic3r::print_config::enums::{PrinterStructure, TimelapseType};
use libslic3r::triangle_mesh::make_cube;
use serde_json::json;
use std::path::{Path, PathBuf};

pub mod applied_plate;
pub mod load_project_archive;
pub mod trim_filaments_for_switch;

/// Preset.cpp:998-1041 `s_Preset_filament_options`
#[rustfmt::skip]
const PRESET_FILAMENT_OPTIONS: [&str; 113] = [
    "default_filament_colour", "required_nozzle_HRC", "filament_diameter", "pellet_flow_coefficient", "filament_type", "filament_soluble",
    "filament_is_support", "filament_max_volumetric_speed", "filament_flow_ratio", "filament_density", "filament_adhesiveness_category",
    "filament_cost", "filament_minimal_purge_on_wipe_tower", "nozzle_temperature", "nozzle_temperature_initial_layer", "cool_plate_temp",
    "textured_cool_plate_temp", "eng_plate_temp", "hot_plate_temp", "textured_plate_temp", "cool_plate_temp_initial_layer",
    "textured_cool_plate_temp_initial_layer", "eng_plate_temp_initial_layer", "hot_plate_temp_initial_layer", "textured_plate_temp_initial_layer",
    "supertack_plate_temp_initial_layer", "supertack_plate_temp", "graphic_effect_plate_temp", "graphic_effect_plate_temp_initial_layer",
    "temperature_vitrification", "filament_is_high_temperature", "reduce_fan_stop_start_freq", "dont_slow_down_outer_wall",
    "slow_down_for_layer_cooling", "cooling_slowdown_logic", "cooling_perimeter_transition_distance", "fan_min_speed", "fan_max_speed", "enable_overhang_bridge_fan", "overhang_fan_speed", "overhang_fan_threshold",
    "overhang_threshold_participating_cooling", "close_fan_the_first_x_layers", "full_fan_speed_layer", "fan_cooling_layer_time", "slow_down_layer_time", "slow_down_min_speed",
    "filament_start_gcode", "filament_end_gcode", "activate_air_filtration", "during_print_exhaust_fan_speed", "complete_print_exhaust_fan_speed",
    "filament_retraction_length", "filament_z_hop", "filament_z_hop_types", "filament_retract_lift_above", "filament_retract_lift_below",
    "filament_retract_lift_enforce", "filament_retraction_speed", "filament_deretraction_speed", "filament_retract_restart_extra",
    "filament_retraction_minimum_travel", "filament_retract_when_changing_layer", "filament_wipe", "filament_retract_before_wipe",
    "filament_retract_length_toolchange", "filament_retract_restart_extra_toolchange", "filament_vendor", "compatible_prints",
    "compatible_prints_condition", "compatible_printers", "compatible_printers_condition", "inherits", "filament_wipe_distance",
    "additional_cooling_fan_speed", "nozzle_temperature_range_low", "nozzle_temperature_range_high", "enable_pressure_advance", "pressure_advance",
    "adaptive_pressure_advance", "adaptive_pressure_advance_model", "adaptive_pressure_advance_overhangs", "adaptive_pressure_advance_bridges",
    "chamber_temperature", "filament_shrink", "filament_shrinkage_compensation_z", "support_material_interface_fan_speed",
    "internal_bridge_fan_speed", "filament_notes", "ironing_fan_speed", "filament_loading_speed", "filament_loading_speed_start",
    "filament_unloading_speed", "filament_unloading_speed_start", "filament_toolchange_delay", "filament_cooling_moves",
    "filament_stamping_loading_speed", "filament_stamping_distance", "filament_cooling_initial_speed", "filament_cooling_final_speed",
    "filament_ramming_parameters", "filament_multitool_ramming", "filament_multitool_ramming_volume", "filament_multitool_ramming_flow",
    "activate_chamber_temp_control", "filament_long_retractions_when_cut", "filament_retraction_distances_when_cut", "idle_temperature",
    "filament_tower_ironing_area", "filament_tower_interface_pre_extrusion_dist", "filament_tower_interface_pre_extrusion_length",
    "filament_tower_interface_print_temp", "filament_flow_support",
];

/// What the command line does with a plate's settings before it hands them to `Print::apply` (the front end's
/// cli_load_settings.cpp and `normalize_plate_before_apply` of its cli_plate_print.cpp), and what `Print::apply`
/// (PrintApply.cpp:1240-1298 and 1792-1825) changes in them.
///
/// `normalize_fdm`, which puts a `wipe_tower_filament` above the number of nozzles to 0, is for settings files that state both
/// (`load_config_file`). The settings of `--config` (`load_json_config`) do not go through it.
pub fn config_before_print_apply(config: &mut DynamicPrintConfig, job: &FrontEndJob<'_>) -> Result<PrintApplySettings, String> {
    (|| -> CfgResult<PrintApplySettings> {
        normalize_filament_config_vectors(config)?;
        if snapmaker_tower_default_applies(config, job.model_file, job.tower_given, job.arranged) {
            assemble_tower_default_corner(config, job.plate_index, WIPE_TOWER_MARGIN + config.float("prime_tower_width") as f32)?;
        }
        sync_filament_volume_types(config, job)?;
        force_u1_bed_type(config, job.plate_id)?;
        normalize_fdm_1(config)?;
        let used_filaments = used_filaments(config, job.model);
        let objects_replaced = second_apply_replaces_objects(config, &used_filaments);
        normalize_fdm_2(config, job.objects as i32, used_filaments.len() as i32)?;
        // PrintApply.cpp:1793-1794: the filaments counted once more before new objects have their regions.
        if objects_replaced {
            normalize_fdm_2(config, job.objects as i32, used_filaments_before_regions(config, job.model).len() as i32)?;
        }
        Ok(PrintApplySettings::default())
    })()
    .map_err(|e| e.to_string())
}

/// cli_snapmaker.cpp:1207-1259 `convert_flow_type_spelling`: "Standard" and "High Flow", the words of Bambu Studio and
/// OrcaSlicer, read as the same flow types in this engine's words. A list with any other word stays as it was substituted.
pub fn convert_flow_type_spelling(config: &mut DynamicPrintConfig, context: &mut ConfigSubstitutionContext) -> Vec<FlowTypeConversion> {
    let word = |value: &str| match value.trim() {
        "Standard" | "standard" => Some("standard"),
        "High Flow" | "high_flow" => Some("high_flow"),
        _ => None,
    };
    let mut conversions = Vec::new();
    context.substitutions.retain(|sub| {
        let key = sub.opt_def.map_or("", |def| def.opt_key.as_str());
        if (key != "nozzle_volume_type" && key != "filament_volume_type") || sub.old_value.is_empty() {
            return true;
        }
        let Some(words) = sub.old_value.split(',').map(word).collect::<Option<Vec<_>>>() else { return true };
        let new_value = words.join(",");
        let mut strict = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::Disable);
        if config.set_deserialize(key, &new_value, &mut strict, false).is_err() {
            return true;
        }
        conversions.push(FlowTypeConversion {
            key: key.to_owned(),
            message: format!(
                "'{key}' is '{}', the way Bambu Studio and OrcaSlicer spell it; read as '{new_value}', the same flow type in Snapmaker Orca's spelling",
                sub.old_value
            ),
            old_value: sub.old_value.clone(),
            new_value,
        });
        false
    });
    conversions
}

/// cli_plate_report.cpp:82-112 `record_plate_statistics`, Snapmaker Orca: the time of the model keeps the purging.
pub fn plate_times(stat: &PrintEstimatedStatistics) -> PlateTimes {
    let mode = &stat.modes[ETimeMode::Normal as usize];
    PlateTimes {
        filament_change_times: stat.total_filament_changes as i32,
        main_predication: mode.time - mode.prepare_time,
        feature_type_times: feature_type_times(stat, role_to_string),
    }
}

/// cli_engine_events.cpp:265-276 `slice_warning_sentence`, Snapmaker Orca's words (Plater.cpp:11377-11389) with the
/// setting each one is about; a key the application has no sentence for is put in words (292-299).
pub fn slice_warning_sentence(key: &str, config: &DynamicPrintConfig, used_extruders: &[usize]) -> String {
    match key {
        BED_TEMP_TOO_HIGH_THAN_FILAMENT => {
            let sentence = "The current hot bed temperature is relatively high. The nozzle may be clogged when printing this filament in a closed enclosure. Please open the front door and/or remove the upper glass.";
            format!("{}{sentence}", bed_temperature_detail(config, used_extruders))
        }
        NOZZLE_HRC_CHECKER => "The nozzle hardness required by the filament is higher than the default nozzle hardness of the printer. Please replace the hardened nozzle or filament, otherwise, the nozzle will be attrited or damaged. (The printer's nozzle_type against the filament's required_nozzle_HRC.)".to_owned(),
        NOT_SUPPORT_TRADITIONAL_TIMELAPSE => "Enabling traditional timelapse photography may cause surface imperfections. It is recommended to change to smooth mode (timelapse_type = 1).".to_owned(),
        _ => libslic3r::app_slice::engine_events::slice_warning_in_words(key),
    }
}

/// cli_engine_events.cpp:286-315 `bed_temperature_detail`: the temperature the bed reaches and the filaments that soften at or
/// under it, with a space after it; empty when none does.
pub fn bed_temperature_detail(config: &DynamicPrintConfig, used_extruders: &[usize]) -> String {
    let bed = config.int("curr_bed_type");
    let (first, other) = (config.ints(&bed_temp_key_of_engine(bed, true)), config.ints(&bed_temp_key_of_engine(bed, false)));
    let soften = config.ints("temperature_vitrification");
    // `ConfigOptionVector::get_at`: the first value past the end.
    let get_at = |values: &[i32], i: usize| values.get(i).or(values.first()).copied().unwrap_or(0);
    let names = config.option("filament_settings_id").and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionStrings>());
    let mut bed_max = 0;
    let mut softened = Vec::new();
    for &extruder in used_extruders {
        let at_bed = get_at(first, extruder).max(get_at(other, extruder));
        let softens = get_at(soften, extruder);
        bed_max = bed_max.max(at_bed);
        if softens > 0 && at_bed >= softens {
            let name = names.and_then(|names| names.values.get(extruder)).filter(|name| !name.is_empty());
            softened.push(format!("filament {}{} softens at {softens} C", extruder + 1, name.map_or(String::new(), |name| format!(" ({name})"))));
        }
    }
    if softened.is_empty() {
        return String::new();
    }
    format!("The bed reaches {bed_max} C on this plate; {}. ", softened.join("; "))
}

/// cli_snapmaker.cpp:1392-1411 `snapmaker_profiles_dir`. From 2.4.2 the engine's source has no Snapmaker presets among its
/// resources: they are in its submodule submodules/Profiles, and `cmake/snapmaker_resources.cmake` makes the whole tree in
/// `resources/snapmaker`. The source's own folder is read for 2.4.1 only.
pub fn snapmaker_profiles_dir(exe_dir: &Path) -> Option<PathBuf> {
    const PLACES: [&str; 4] = [
        "../resources/snapmaker/profiles",
        "resources/snapmaker/profiles",
        "../references/SnapmakerOrca/resources/profiles",
        "../../references/SnapmakerOrca/resources/profiles",
    ];
    first_directory(exe_dir, if crate::pin_e8f1aa0!("RESOURCES") { &PLACES[..2] } else { &PLACES })
}

/// cli_snapmaker.cpp:1299-1315 `snapmaker_resources_root`; the engine's source holds all of them for 2.4.1 only.
pub fn snapmaker_resources_root(exe_dir: &Path) -> Option<PathBuf> {
    const PLACES: [&str; 4] = [
        "../references/SnapmakerOrca/resources",
        "../../references/SnapmakerOrca/resources",
        "../resources/snapmaker",
        "resources/snapmaker",
    ];
    let places = if crate::pin_e8f1aa0!("RESOURCES") { &PLACES[2..] } else { &PLACES };
    let root = places.iter().map(|place| exe_dir.join(place)).find(|root| root.join("info").is_dir())?;
    std::fs::canonicalize(root).ok()
}

/// `Slic3r::resources_dir()` of the program that runs.
fn resources_of_program() -> Option<PathBuf> {
    let exe = std::env::current_exe().and_then(|exe| exe.canonicalize()).ok()?;
    snapmaker_resources_root(exe.parent()?)
}

/// desktop_presets.cpp:442-468 `desktop_bed_type`: the printer's default plate, or the first one of the list when the list
/// has not got it. No printer model excludes a plate type in this engine (Preset.hpp:111).
pub fn desktop_bed_type(printer: &PickedPrinter<'_>) -> (i32, String) {
    let list = offered_bed_types(&[]);
    let wanted = get_default_bed_type(printer);
    if list.contains(&wanted) {
        return (wanted, "the printer's default plate".to_owned());
    }
    let first = list.first().copied().unwrap_or(BedType::BtPC as i32);
    (first, format!("the printer does not offer its default plate ({}); the first plate it offers", bed_type_name(wanted)))
}

/// Preset.cpp:894-919 `BedType Preset::get_default_bed_type(PresetBundle* preset_bundle)`
fn get_default_bed_type(printer: &PickedPrinter<'_>) -> i32 {
    let bed_type_value = c_atoi_str(printer.default_bed_type);
    if bed_type_value != 0 {
        return bed_type_value;
    }
    let bed = match printer.model_id {
        "BL-P001" | "BL-P002" | "C13" => BedType::BtPC,
        "SM_U1" => BedType::BtPTE,
        _ => BedType::BtPEI,
    };
    bed as i32
}

/// libslic3r.h:93
const WIPE_TOWER_MARGIN: f32 = 1.;

/// cli_filament_config.cpp `project_filament_count`
pub fn project_filament_count(config: &DynamicPrintConfig) -> usize {
    ["filament_colour", "filament_settings_id", "filament_ids", "filament_type", "filament_diameter"]
        .iter()
        .filter_map(|key| config.option(key).and_then(|opt| opt.as_vector_base()).map(|vec| vec.size()))
        .max()
        .unwrap_or(0)
}

/// cli_filament_config.cpp `normalize_filament_config_vectors`: a value for every filament in the filaments' options, as
/// `Preset::normalize` (Preset.cpp) has it. A vector that is long enough keeps what it holds.
fn normalize_filament_config_vectors(config: &mut DynamicPrintConfig) -> CfgResult<()> {
    let filament_count = project_filament_count(config);
    let defaults = static_print_config_defaults("FullPrintConfig");
    for key in PRESET_FILAMENT_OPTIONS {
        // Lists of names of presets.
        if key == "compatible_prints" || key == "compatible_printers" {
            continue;
        }
        let Some(fill) = defaults.option(key) else { continue };
        if let Some(vec) = config.option_mut(key, false)?.and_then(|opt| opt.as_vector_base_mut()) {
            if vec.size() < filament_count {
                vec.resize(filament_count, Some(fill))?;
            }
        }
    }
    Ok(())
}

/// cli_snapmaker.cpp `snapmaker_tower_default_applies`: nothing else placed the prime tower of a run from model files.
fn snapmaker_tower_default_applies(config: &DynamicPrintConfig, model_file: bool, tower_given: bool, arrange_given: bool) -> bool {
    let at_engine_default = |key: &str| {
        let values = config.option(key).and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionFloats>());
        let def = print_config_def().get(key).and_then(|def| def.default_value.as_deref()).and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionFloats>());
        match (values, def.and_then(|def| def.values.first())) {
            (Some(values), Some(def)) => values.values.iter().all(|v| v == def),
            _ => true,
        }
    };
    model_file && !tower_given && !arrange_given && at_engine_default("wipe_tower_x") && at_engine_default("wipe_tower_y")
}

/// cli_snapmaker.cpp `snapmaker_tower_default_corner`, the corner of Snapmaker_Orca.cpp:3952-3966.
fn snapmaker_tower_default_corner(config: &DynamicPrintConfig) -> (f64, f64) {
    let bed = BoundingBoxf::new_from_points_slice(config.points("printable_area"));
    let plate_depth = if bed.defined { bed.max.y - bed.min.y } else { 0. };
    let x = if config.int("printer_structure") == PrinterStructure::PsI3 as i32 { 0. } else { 13. };
    (x, plate_depth * 0.5)
}

/// cli_plate_arrange.cpp `assemble_tower_default_corner`: the corner, kept `margin` from the edges.
fn assemble_tower_default_corner(config: &mut DynamicPrintConfig, plate_index: usize, margin: f32) -> CfgResult<()> {
    let (x, y) = snapmaker_tower_default_corner(config);
    for (key, value) in [("wipe_tower_x", x), ("wipe_tower_y", y)] {
        let value = (value as f32).max(margin);
        if let Some(vec) = config.option_mut(key, true)?.and_then(|opt| opt.as_vector_base_mut()) {
            vec.set_at(&ConfigOptionFloat::with_value(f64::from(value)), plate_index, 0)?;
        }
    }
    Ok(())
}

/// cli_snapmaker.cpp:783-878 `sync_filament_volume_types` (`sync_filament_volume_types_for_slice`, FlowTypeHelper.cpp:187-208,
/// and FilamentGroupDialog.cpp): the flow type of each filament follows the nozzles', and a filament that a nozzle with a
/// high flow cannot print is refused.
fn sync_filament_volume_types(config: &mut DynamicPrintConfig, job: &FrontEndJob<'_>) -> CfgResult<()> {
    let mut types = config.ints("nozzle_volume_type").to_vec();
    types.resize(types.len().max(config.floats("nozzle_diameter").len()), 0);
    // `nozzle_volume_types()` (FlowTypeHelper.cpp:161-176) takes a nozzle the printer does not support for a standard one.
    if !config.strings("printer_flow_support").iter().any(|support| support == "high_flow") {
        types.fill(0);
    }
    let mixed = types.windows(2).any(|pair| pair[0] != pair[1]);
    let filament_count = config.strings("filament_type").len().max(1);
    let Some(flow_opt) = config.option_mut("filament_volume_type", true)?.and_then(|opt| opt.as_any_mut().downcast_mut::<ConfigOptionEnumsGeneric>()) else {
        return Ok(());
    };
    if mixed {
        // The dialog's starting mapping: the stored one, Standard for a filament it does not cover
        // (FilamentGroupDialog.cpp:230-231).
        flow_opt.values.resize(filament_count, 0);
        if !job.filament_volume_type_given {
            emit_event(&json!({"event": "warning", "tag": "MixedNozzleFlowTypes", "plate_id": job.plate_id,
                "message": "The nozzles mix standard and high-flow types. The desktop asks which flow type the filaments should use; this run keeps the file's filament_volume_type values."}));
        }
    } else {
        // 1 (nvtBigTraffic) is the high-flow type.
        let wanted = i32::from(types.first() == Some(&1));
        if flow_opt.values.len() != filament_count || flow_opt.values.iter().any(|&v| v != wanted) {
            flow_opt.values = vec![wanted; filament_count];
        }
    }
    if !types.contains(&1) {
        return Ok(());
    }
    // The dialog's check: the filaments the plate uses that go to a nozzle with a high flow.
    let lists = HighFlowLists::load(resources_of_program().as_deref());
    let used_filaments = plate_extruders(config, job.model);
    let (mut unsupported, mut not_recommended): (Vec<String>, Vec<String>) = Default::default();
    for (i, &flow) in config.ints("filament_volume_type").iter().enumerate() {
        if flow != 1 || (!used_filaments.is_empty() && !used_filaments.contains(&(i as i32 + 1))) {
            continue;
        }
        let name = config.option("filament_settings_id").and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionStrings>()).and_then(|opt| opt.values.get(i));
        let material = config.strings("filament_type").get(i).map_or("PLA", String::as_str);
        let (list, what) = match lists.check(material, name.map_or("", String::as_str)) {
            HighFlowResult::Compatible => continue,
            HighFlowResult::NotRecommended(what) => (&mut not_recommended, what),
            HighFlowResult::Unsupported(what) => (&mut unsupported, what),
        };
        if !list.contains(&what) {
            list.push(what);
        }
    }
    let diameter = config.option("printer_variant").map_or(String::new(), |_| config.string("printer_variant").to_owned());
    if !not_recommended.is_empty() {
        let message = format!("Warning:{diameter}mm High Flow nozzles are not recommended for {}", not_recommended.join(", "));
        emit_event(&json!({"event": "warning", "tag": "HighFlowNotRecommended", "plate_id": job.plate_id, "materials": not_recommended, "message": message}));
    }
    if !unsupported.is_empty() {
        return Err(ConfigurationError::new(format!(
            "These filaments cannot be printed with the {diameter}mm high flow nozzle: {}. Give --filament-volume-type with Standard for them and a standard nozzle in --nozzle-volume-type, or another filament.",
            unsupported.join(", ")
        )));
    }
    Ok(())
}

/// cli_arrange_geometry.cpp:161-396 `arrange_plate_extruders` with cli_snapmaker.cpp:1159-1186
/// `snapmaker_object_feature_filaments` (`PartPlate::get_extruders_under_cli`, PartPlate.cpp:1891-1929, 2034-2079): the
/// filaments the plate's objects use, from 1. Without a model the plate has one object with no settings of its own.
fn plate_extruders(config: &DynamicPrintConfig, model: Option<&Model>) -> Vec<i32> {
    let global = |key: &str| config.option(key).or_else(|| static_print_config_defaults("FullPrintConfig").option(key)).and_then(|opt| opt.get_int().ok()).unwrap_or(0);
    let global_support = config.boolean("enable_support") || global("raft_layers") > 0;
    let mut plain = None;
    let objects: Vec<&ModelObject> = match model {
        Some(model) => model.objects.iter().filter(|object| object.instances.iter().any(|instance| instance.printable)).collect(),
        None => vec![plain.insert(plain_object())],
    };
    let mut extruders = Vec::new();
    for object in objects {
        let own = |key: &str| object.config.option(key).and_then(|opt| opt.get_int().ok());
        for volume in &object.volumes {
            extruders.extend(volume_extruders(volume, object));
        }
        extruders.extend(object.layer_config_ranges.values().filter(|range| range.has("extruder")).map(|range| range.opt_int("extruder")).filter(|&id| id > 0));
        let own_support = object.config.option("enable_support").and_then(|opt| opt.get_bool().ok());
        let support = match (own_support, own("raft_layers")) {
            (None, None) => global_support,
            (support, raft) => support.unwrap_or(false) || raft.is_some_and(|layers| layers > 0),
        };
        if support {
            for key in ["support_interface_filament", "support_filament"] {
                let id = own(key).filter(|&id| id != 0).unwrap_or_else(|| global(key));
                extruders.extend((id != 0).then_some(id));
            }
        }
        // Filament 1 is the default of the features: another one is a choice.
        let wall = own("wall_filament").unwrap_or_else(|| global("wall_filament"));
        let sparse = own("sparse_infill_filament").filter(|&id| id > 0).unwrap_or_else(|| global("sparse_infill_filament"));
        let solid = own("solid_infill_filament").filter(|&id| id != 1).unwrap_or_else(|| global("solid_infill_filament"));
        extruders.extend([wall, sparse, solid].into_iter().filter(|&id| id != 1));
    }
    extruders.sort_unstable();
    extruders.dedup();
    extruders
}

/// cli_snapmaker.cpp:1073-1115 `snapmaker_wipe_tower_footprint` (PartPlate.cpp:2177-2248): the width and the depth of the tower for
/// `filaments` filaments. It has no minimum by its height.
fn snapmaker_wipe_tower_footprint(config: &DynamicPrintConfig, width: f64, wipe_volume: f64, filaments: i32, layer_height: f64, rib_width: f64) -> Vec2d {
    let need_wipe_tower = enable_timelapse_print(config);
    let extra_spacing = config.option("wipe_tower_extra_spacing").and_then(|opt| opt.get_float().ok()).map_or(1., |spacing| spacing / 100.);
    let print_defaults = static_print_config_defaults("FullPrintConfig");
    let extra_rib_length = print_defaults.float("wipe_tower_extra_rib_length");
    let change_volumes = print_defaults.floats("filament_multitool_ramming_volume");
    let filament_change_volume = change_volumes.iter().copied().reduce(f64::max).unwrap_or(0.5);
    let volume = wipe_volume.mul_add(filaments as f64, filament_change_volume * (filaments - 1) as f64);
    if config.option("wipe_tower_wall_type").is_some() && config.int("wipe_tower_wall_type") == WipeTowerWallType::WtwRib.to_int() {
        let depth = (volume / layer_height * extra_spacing).sqrt();
        if !need_wipe_tower && filaments <= 1 {
            // The width starts at the wipe volume.
            return Vec2d::new(wipe_volume, 0.);
        }
        let depth = rib_width.min(depth / 2.) + (depth + extra_rib_length).max(depth);
        Vec2d::new(depth, depth)
    } else {
        Vec2d::new(width, volume / (layer_height * wipe_volume) * extra_spacing)
    }
}

/// cli_plate_arrange.cpp:771-821, in `place_arrange_wipe_tower`: the tower that the arranged parts keep clear of.
pub fn arrange_tower(
    model: &Model, config: &DynamicPrintConfig, sliced_filaments: usize, plate_box: &BoundingBoxf3, exclude_boxes: &[BoundingBoxf],
) -> ArrangeTower {
    let filaments = if sliced_filaments > 0 { sliced_filaments } else { plate_extruders(config, Some(model)).len() };
    let size = arrange_estimate_wipe_tower_size(model, config, filaments, &|object| cli_arrange_instance_totally_inside(object, plate_box, exclude_boxes));
    let brim_width = config.option("prime_tower_brim_width").and_then(|opt| opt.get_float().ok()).unwrap_or(0.) as f32;
    ArrangeTower { filaments, size, brim_width: brim_width.max(0.) }
}

/// cli_arrange_geometry.cpp:438-496 `arrange_estimate_wipe_tower_size`: the tower for `filaments` filaments over the objects that
/// `counts` takes.
fn arrange_estimate_wipe_tower_size(model: &Model, config: &DynamicPrintConfig, filaments: usize, counts: &dyn Fn(&ModelObject) -> bool) -> Vec3d {
    let on_plate = model.objects.iter().filter(|object| counts(object));
    // The size of ModelObject::bounding_box_exact(), the box of all instances
    let height = on_plate.map(|object| {
        let boxes: Vec<_> = (0..object.instances.len()).map(|instance| object.instance_bounding_box(instance, false)).collect();
        boxes.iter().map(|bbox| bbox.max.z).fold(f64::MIN, f64::max) - boxes.iter().map(|bbox| bbox.min.z).fold(f64::MAX, f64::min)
    });
    let height = height.fold(0., f64::max);
    let layer_height = config.option("layer_height").and_then(|opt| opt.get_float().ok()).unwrap_or(0.08f32 as f64);
    let or_default = |key: &str| {
        config.option(key).or_else(|| static_print_config_defaults("FullPrintConfig").option(key)).and_then(|opt| opt.get_float().ok()).unwrap_or(0.)
    };
    let (width, volume) = (or_default("prime_tower_width") as f32 as f64, or_default("prime_volume") as f32 as f64);
    let size = snapmaker_wipe_tower_footprint(config, width, volume, filaments as i32, layer_height, or_default("wipe_tower_rib_width"));
    Vec3d::new(size.x, size.y, height)
}

/// A float setting of `config`, or its default (`arrange_opt`).
fn float_or_default(config: &DynamicPrintConfig, key: &str) -> f64 {
    config.option(key).or_else(|| static_print_config_defaults("FullPrintConfig").option(key)).and_then(|opt| opt.get_float().ok()).unwrap_or(0.)
}

/// The margin the default corner keeps where the run arranges (Snapmaker_Orca.cpp:4206-4213, 4296-4303).
fn corner_margin(config: &DynamicPrintConfig) -> f32 {
    (f64::from(WIPE_TOWER_MARGIN) + float_or_default(config, "prime_tower_width")) as f32
}

/// cli_plate_arrange.cpp:1381-1441 `estimate_tower_polygon_global`
fn estimate_tower_global(global_model: &Model, config: &DynamicPrintConfig, plate_index: usize, filaments: usize, plate_size: (i32, i32)) -> PlacedTower {
    let size = arrange_estimate_wipe_tower_size(global_model, config, filaments, &|_| true);
    let margin = (f64::from(WIPE_TOWER_MARGIN) + float_or_default(config, "prime_tower_brim_width")) as f32;
    let brim_width = config.option("prime_tower_brim_width").and_then(|opt| opt.get_float().ok()).unwrap_or(0.) as f32;
    let body = (float_or_default(config, "prime_tower_width") as f32, size.y as f32);
    PlacedTower::clamped(tower_of_plate(config, plate_index), body, brim_width.max(0.), margin, plate_size)
}

/// cli_plate_plan.cpp:290-337, in `arrange_project_polygons` (Snapmaker_Orca.cpp:4206-4213, 4296-4303): the towers of an arrangement
/// over every plate, which only the filaments of `--load-filament-ids` ask for.
pub fn project_towers(job: &ProjectTowers<'_>, config: &mut DynamicPrintConfig) -> Vec<(usize, PlacedTower)> {
    let filaments = job.given_filaments.len();
    if filaments == 0 {
        return Vec::new();
    }
    let corner = snapmaker_tower_default_corner(config);
    let tower_margin = corner_margin(config);
    let corner = ((corner.0 as f32).max(tower_margin), (corner.1 as f32).max(tower_margin));
    towers_from_one_corner(config, job.file_plates, corner, &|config, plate_index| {
        estimate_tower_global(job.model, config, plate_index, filaments, job.plate_size)
    })
}

/// cli_plate_arrange.cpp:1484-1507, in `arrange_assemble_plate`: the tower of a plate of an assemble list.
pub fn assemble_tower(global_model: &Model, config: &mut DynamicPrintConfig, plate_index: usize, filaments: usize, plate_size: (i32, i32)) -> PlacedTower {
    let (corner, margin) = (snapmaker_tower_default_corner(config), corner_margin(config));
    set_tower_of_plate(config, plate_index, ((corner.0 as f32).max(margin), (corner.1 as f32).max(margin)));
    let tower = estimate_tower_global(global_model, config, plate_index, filaments, plate_size);
    set_tower_of_plate(config, plate_index, (tower.x, tower.y));
    tower
}

/// cli_plate_arrange.cpp:1271-1358 `assemble_tower_inside_plate`: the default corner clamped inside the plate, for a tower of two
/// filaments. A negative brim is none.
pub fn assemble_tower_inside_plate(model: &Model, config: &mut DynamicPrintConfig, plate_index: usize) {
    let corner = snapmaker_tower_default_corner(config);
    let (mut x, mut y) = (corner.0 as f32, corner.1 as f32);
    let area = config.points("printable_area").to_vec();
    if area.len() < 3 {
        return;
    }
    // `tower_reach_box`: the plate, without a narrowing by nozzle.
    let plate_bbox = BoundingBoxf::new_from_points_slice(&area);
    let height = config.option("printable_height").and_then(|opt| opt.get_float().ok()).unwrap_or(0.);
    let plate_box = BoundingBoxf3::new_from_points(Vec3d::new(plate_bbox.min.x, plate_bbox.min.y, 0.), Vec3d::new(plate_bbox.max.x, plate_bbox.max.y, height));
    let exclude_boxes = cli_arrange_exclude_boxes(config);
    let tower = arrange_estimate_wipe_tower_size(model, config, 2, &|object| cli_arrange_instance_totally_inside(object, &plate_box, &exclude_boxes));
    let margin = WIPE_TOWER_MARGIN + (float_or_default(config, "prime_tower_brim_width") as f32).max(0.);
    let (width, depth) = (tower.x as f32, tower.y as f32);
    if x + margin + width > plate_bbox.max.x as f32 {
        x = plate_bbox.max.x as f32 - width - margin;
    } else if x < margin + plate_bbox.min.x as f32 {
        x = margin + plate_bbox.min.x as f32;
    }
    if y + margin + depth > plate_bbox.max.y as f32 {
        y = plate_bbox.max.y as f32 - depth - margin;
    } else if y < margin {
        y = margin;
    }
    set_tower_of_plate(config, plate_index, (x, y));
}

/// cli_plate_arrange.cpp:279-332, in `downward_plate_bbox` (check_plate_wipe_tower, Snapmaker_Orca.cpp:3186-3260): the tower of the
/// plate with its brim on the sides only. A tower without all of its settings is none, and a negative brim is none either.
pub fn prime_tower_box(model: &Model, config: &DynamicPrintConfig, plate_index: usize, smooth_timelapse: bool) -> Option<PrimeTowerBox> {
    let filaments = plate_extruders(config, Some(model)).len() as i32;
    let needed = ["prime_tower_width", "prime_tower_brim_width", "prime_volume", "prime_tower_brim_chamfer_max_width", "prime_tower_brim_chamfer"];
    if (filaments <= 1 && !smooth_timelapse) || needed.iter().any(|key| !config.has(key)) {
        return None;
    }
    let (wipe_x, wipe_y) = (config.float_at("wipe_tower_x", plate_index) as f32, config.float_at("wipe_tower_y", plate_index) as f32);
    let brim_width = (config.float("prime_tower_brim_width") as f32).max(0.);
    let layer_height = config.option("layer_height").and_then(|opt| opt.get_float().ok()).unwrap_or(0.08f32 as f64);
    let rib_width = config.option("wipe_tower_rib_width").or_else(|| static_print_config_defaults("FullPrintConfig").option("wipe_tower_rib_width"));
    let rib_width = rib_width.and_then(|opt| opt.get_float().ok()).unwrap_or(0.);
    let tower = snapmaker_wipe_tower_footprint(config, config.float("prime_tower_width"), config.float("prime_volume"), filaments, layer_height, rib_width);
    Some(PrimeTowerBox {
        bbox: BoundingBoxf3::new_from_points(
            Vec3d::new((wipe_x - brim_width) as f64, wipe_y as f64, 0.),
            Vec3d::new(wipe_x as f64 + tower.x + brim_width as f64, wipe_y as f64 + tower.y, 0.),
        ),
        rib_wall: config.option("wipe_tower_wall_type").is_some() && config.int("wipe_tower_wall_type") == WipeTowerWallType::WtwRib.to_int(),
        volume_setting: "prime_volume",
        // This engine checks no toolpath against the bed.
        told_after_slice: has_wipe_tower(config),
    })
}

/// cli_snapmaker.cpp `force_u1_bed_type` (Plater.cpp:3646, 3821-3833): without `support_multi_bed_types` a Snapmaker U1
/// takes three types of plates, and any other becomes the textured one.
fn force_u1_bed_type(config: &mut DynamicPrintConfig, plate_id: i32) -> CfgResult<()> {
    let printer_model = config.string("printer_model").to_lowercase();
    let is_u1 = printer_model.contains("snapmaker") && printer_model.contains("u1");
    if !is_u1 || config.boolean("support_multi_bed_types") {
        return Ok(());
    }
    let current = config.int("curr_bed_type");
    if [BedType::BtPTE as i32, BedType::BtPEI as i32, BedType::BtGESP as i32].contains(&current) {
        return Ok(());
    }
    let before = print_config_def().get("curr_bed_type").and_then(|def| def.enum_labels.get(current as usize)).map_or("(unknown)", String::as_str).to_string();
    if let Some(opt) = config.option_mut("curr_bed_type", true)? {
        opt.set_int(BedType::BtPTE as i32)?;
    }
    let message = format!("Snapmaker U1 without support_multi_bed_types: plate '{before}' is not one of its plate types, so this run uses Textured PEI.");
    emit_event(&json!({"event": "warning", "tag": "BedTypeForcedForU1", "plate_id": plate_id, "was": before, "message": message}));
    Ok(())
}

/// Print.cpp:992-1021 `std::vector<unsigned int> Print::extruders(bool conside_custom_gcode) const` at the end of
/// `Print::apply`, which knows the objects' regions and has no slices yet. Without a model the print is one object with no
/// settings of its own.
fn used_filaments(config: &DynamicPrintConfig, model: Option<&Model>) -> Vec<u32> {
    print_extruders(config, model, true)
}

/// The first `Print::apply` makes objects of the model's size, as `Print::shrinkage_compensation()` has no extruders to read yet.
/// Where the filaments shrink, the second one replaces them (PrintApply.cpp:1709-1779), and the new ones have no regions again.
fn second_apply_replaces_objects(config: &DynamicPrintConfig, used_filaments: &[u32]) -> bool {
    crate::print::applied::shrinkage_compensation(config, used_filaments) != libslic3r::geometry::geometry::Vec3d::new(1., 1., 1.)
}

/// The same in the first `Print::apply`, where the objects have no regions yet: a filament that only a feature prints with does
/// not count.
fn used_filaments_before_regions(config: &DynamicPrintConfig, model: Option<&Model>) -> Vec<u32> {
    print_extruders(config, model, false)
}

fn print_extruders(config: &DynamicPrintConfig, model: Option<&Model>, with_regions: bool) -> Vec<u32> {
    let class = |name: &str| libslic3r::engine_options::EngineOptions::new(name, config).get().clone();
    let (default_object_config, default_region_config) = (class("PrintObjectConfig"), class("PrintRegionConfig"));
    let num_filaments = config.floats("filament_diameter").len();
    let num_total_filaments = mixed_filament_manager(config).total_filaments(num_filaments);

    let mut plain = None;
    let objects: Vec<&ModelObject> = match model {
        Some(model) => model.objects.iter().filter(|object| object.instances.iter().any(|instance| instance.is_printable(object))).collect(),
        None => vec![plain.insert(plain_object())],
    };
    let object_configs: Vec<DynamicPrintConfig> = objects.iter().map(|object| object_config_from_model_object(&default_object_config, object, num_total_filaments)).collect();
    // `Print::has_brim()`
    let has_brim = objects.iter().zip(&object_configs).any(|(object, config)| object_has_brim(config, object));

    let mut extruders: Vec<u32> = Vec::new();
    for object in &objects {
        if with_regions {
            let painted = painting_extruders_of(object, num_filaments, config);
            let trafo = object.instances.first().map_or_else(Transform3d::identity, |instance| {
                let mut trafo = instance.get_matrix(false, false, false, false);
                (trafo[(0, 3)], trafo[(1, 3)]) = (0., 0.);
                trafo
            });
            let regions = generate_print_object_regions(
                None,
                object,
                model,
                &LayerRanges::new(&object.layer_config_ranges),
                &default_region_config,
                &trafo,
                num_total_filaments,
                0.,
                &painted,
                &mut Vec::new(),
                object.is_fuzzy_skin_painted(),
                &[],
            );
            for region in &regions.borrow().all_regions {
                collect_object_printing_extruders(config, region.borrow().config(), has_brim, &mut extruders);
            }
        }
        for volume in &object.volumes {
            extruders.extend(volume_extruders(volume, object).into_iter().map(|extruder| (extruder - 1) as u32));
        }
        for range in object.layer_config_ranges.values().filter(|range| range.has("extruder")) {
            // A height range without a filament of its own has 0.
            extruders.extend(Some(range.opt_int("extruder")).filter(|&value| value > 0).map(|value| (value - 1) as u32));
        }
    }
    sort_remove_duplicates(&mut extruders);

    // `Print::support_material_extruders()`
    let mut support_uses_current_extruder = false;
    let object_extruders = extruders.clone();
    for config in object_configs.iter().filter(|config| config.boolean("enable_support") || config.int("enforce_support_layers") > 0 || config.int("raft_layers") > 0) {
        for key in ["support_filament", "support_interface_filament"] {
            match config.int(key) {
                0 => support_uses_current_extruder = true,
                filament => extruders.push(if filament as usize > num_filaments { 0 } else { filament as u32 - 1 }),
            }
        }
    }
    if support_uses_current_extruder {
        extruders.extend(object_extruders);
    }
    sort_remove_duplicates(&mut extruders);

    if let Some(info) = model.and_then(|model| model.plates_custom_gcodes.get(&model.curr_plate_index)) {
        let num_filaments = mixed_filament_manager(config).total_filaments(config.strings("filament_colour").len()) as i32;
        extruders.extend(info.gcodes.iter().filter(|item| item.gcode_type == Type::ToolChange && item.extruder <= num_filaments).map(|item| (item.extruder - 1) as u32));
    }

    // `Print::has_wipe_tower()`
    let has_wipe_tower =
        config.boolean("enable_prime_tower") && (config.int("timelapse_type") == TimelapseType::TlSmooth as i32 || (!config.boolean("spiral_mode") && num_filaments > 1));
    let wipe_tower_filament = config.int("wipe_tower_filament");
    if has_wipe_tower && wipe_tower_filament != 0 && extruders.len() > 1 {
        extruders.push((wipe_tower_filament - 1) as u32); // the config value is 1-based
    }
    sort_remove_duplicates(&mut extruders);
    extruders
}

pub fn sort_remove_duplicates(extruders: &mut Vec<u32>) {
    extruders.sort_unstable();
    extruders.dedup();
}

/// A model object with one part and no settings. The part's mesh is a cube of 1 mm: the filaments do not depend on it.
pub fn plain_object() -> ModelObject {
    let mut object = ModelObject::new_for_model();
    object.add_volume_mesh(make_cube(1., 1., 1.), ModelVolumeType::ModelPart, false);
    object
}
