//! The front end's part: what the command line and the start of `Print::apply` change in the loaded settings before the
//! engine's classes are set from them.

use crate::print_apply::object_config_from_model_object;
use crate::print_config::variants::{FILAMENT_DEV_OPTIONS, FILAMENT_OPTIONS_WITH_VARIANT};
use crate::print_config::{normalize_fdm_1, normalize_fdm_2};
use crate::print_region::collect_object_printing_extruders;
use libslic3r::config::{CfgResult, ConfigBase, ConfigOptionBools, ConfigOptionInts, ConfigOptionResolver, ConfigOptionStrings, ConfigurationError};
use libslic3r::custom_g_code::Type;
use libslic3r::engine::FrontEndJob;
use libslic3r::geometry::geometry::Transform3d;
use libslic3r::model::{Model, ModelObject, ModelVolume, ModelVolumeType};
use libslic3r::print_apply::{generate_print_object_regions, painting_extruders_of, LayerRanges};
use libslic3r::print_config::config_def::{static_print_config_defaults, DynamicPrintConfig};
use libslic3r::print_config::enums::TimelapseType;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::front_end::{plain_object, project_filament_count, sort_remove_duplicates};
use libslic3r_snapmaker::print_object::object_has_brim;

/// Preset.cpp:1524-1587 `s_Preset_filament_options`
#[rustfmt::skip]
const PRESET_FILAMENT_OPTIONS: [&str; 154] = [
    "filament_colour", "default_filament_colour", "required_nozzle_HRC", "filament_diameter", "pellet_flow_coefficient",
    "volumetric_speed_coefficients", "filament_type", "filament_soluble", "filament_is_support", "filament_printable",
    "filament_extruder_compatibility", "filament_max_volumetric_speed", "filament_adaptive_volumetric_speed", "filament_flow_ratio",
    "filament_density", "filament_adhesiveness_category", "filament_cost", "filament_minimal_purge_on_wipe_tower",
    "filament_tower_interface_pre_extrusion_dist", "filament_tower_interface_pre_extrusion_length", "filament_tower_ironing_area",
    "filament_tower_interface_purge_volume", "filament_tower_interface_print_temp", "nozzle_temperature", "nozzle_temperature_initial_layer",
    "cool_plate_temp", "textured_cool_plate_temp", "eng_plate_temp", "hot_plate_temp", "textured_plate_temp", "cool_plate_temp_initial_layer",
    "textured_cool_plate_temp_initial_layer", "eng_plate_temp_initial_layer", "hot_plate_temp_initial_layer", "textured_plate_temp_initial_layer",
    "supertack_plate_temp_initial_layer", "supertack_plate_temp", "temperature_vitrification", "reduce_fan_stop_start_freq",
    "dont_slow_down_outer_wall", "slow_down_for_layer_cooling", "fan_min_speed", "fan_max_speed", "enable_overhang_bridge_fan", "overhang_fan_speed",
    "overhang_fan_threshold", "close_fan_the_first_x_layers", "close_additional_fan_first_x_layers", "first_x_layer_fan_speed",
    "full_fan_speed_layer", "initial_layer_fan_speed", "additional_fan_full_speed_layer", "fan_cooling_layer_time", "slow_down_layer_time",
    "slow_down_min_speed", "filament_start_gcode", "filament_end_gcode", "filament_change_extrusion_role_gcode", "activate_air_filtration",
    "activate_air_filtration_during_print", "activate_air_filtration_on_completion", "during_print_exhaust_fan_speed",
    "complete_print_exhaust_fan_speed", "filament_deretraction_speed", "filament_retract_after_wipe", "filament_retract_before_wipe",
    "filament_retract_lift_above", "filament_retract_lift_below", "filament_retract_lift_enforce", "filament_retract_restart_extra",
    "filament_retract_when_changing_layer", "filament_retraction_length", "filament_retraction_minimum_travel", "filament_retraction_speed",
    "filament_retract_length_toolchange", "filament_retract_restart_extra_toolchange", "filament_wipe", "filament_z_hop", "filament_z_hop_types",
    "filament_vendor", "compatible_prints", "compatible_prints_condition", "compatible_printers", "compatible_printers_condition", "inherits",
    "filament_wipe_distance", "additional_cooling_fan_speed", "nozzle_temperature_range_low", "nozzle_temperature_range_high",
    "filament_extruder_variant", "enable_pressure_advance", "pressure_advance", "adaptive_pressure_advance", "adaptive_pressure_advance_model",
    "adaptive_pressure_advance_overhangs", "adaptive_pressure_advance_bridges", "chamber_temperature", "filament_shrink",
    "filament_shrinkage_compensation_z", "support_material_interface_fan_speed", "internal_bridge_fan_speed", "filament_notes", "filament_seam_gap",
    "ironing_fan_speed", "filament_ironing_flow", "filament_ironing_spacing", "filament_ironing_inset", "filament_ironing_speed",
    "filament_loading_speed", "filament_loading_speed_start", "filament_unloading_speed", "filament_unloading_speed_start",
    "filament_toolchange_delay", "filament_cooling_moves", "filament_stamping_loading_speed", "filament_stamping_distance",
    "filament_cooling_initial_speed", "filament_cooling_final_speed", "filament_ramming_parameters", "filament_multitool_ramming",
    "filament_multitool_ramming_volume", "filament_multitool_ramming_flow", "activate_chamber_temp_control", "chamber_minimal_temperature",
    "filament_long_retractions_when_cut", "filament_retraction_distances_when_cut", "idle_temperature", "filament_change_length",
    "filament_flush_volumetric_speed", "filament_flush_temp", "filament_flush_temp_fast", "filament_cooling_before_tower",
    "filament_ramming_volumetric_speed", "filament_ramming_volumetric_speed_nc", "filament_ramming_travel_time", "filament_ramming_travel_time_nc",
    "filament_pre_cooling_temperature", "filament_pre_cooling_temperature_nc", "filament_preheat_temperature_delta", "filament_retract_length_nc",
    "filament_change_length_nc", "filament_prime_volume", "filament_prime_volume_nc", "long_retractions_when_ec", "retraction_distances_when_ec",
    "filament_plugin_config_overrides", "filament_dev_ams_drying_ams_limitations", "filament_dev_ams_drying_temperature",
    "filament_dev_ams_drying_time", "filament_dev_ams_drying_heat_distortion_temperature", "filament_dev_chamber_drying_bed_temperature",
    "filament_dev_chamber_drying_time", "filament_dev_drying_softening_temperature", "filament_dev_drying_cooling_temperature",
];

/// What the command line does with a plate's settings before it hands them to `Print::apply` (the front end's
/// `normalize_plate_before_apply` of its cli_plate_print.cpp), and what `Print::apply` (PrintApply.cpp:1348-1500 and
/// 2290-2330) changes in them.
pub fn config_before_print_apply(config: &mut DynamicPrintConfig, job: &FrontEndJob<'_>) -> Result<(), String> {
    refuse_not_ported(config)?;
    (|| -> CfgResult<()> {
        normalize_filament_config_vectors(config)?;
        normalize_fdm_1(config)?;
        filament_map_names_nozzles(config)?;
        let used_filaments = used_filaments(config, job.model);
        normalize_fdm_2(config, job.objects as i32, used_filaments.len() as i32)?;
        Ok(())
    })()
    .map_err(|e: ConfigurationError| e.to_string())
}

/// The printers and settings whose part of OrcaSlicer is not in this program.
fn refuse_not_ported(config: &DynamicPrintConfig) -> Result<(), String> {
    let refuse = |what: &str| Err(format!("{what} not in the Rust program yet; slicer_cli-orcaslicer takes them"));
    if config.boolean("belt_printer") {
        return refuse("belt printers are");
    }
    if config.floats("nozzle_diameter").len() > 1 {
        return refuse("printers with several nozzles are");
    }
    let variants: std::collections::BTreeSet<&str> =
        config.strings("extruder_variant_list").iter().flat_map(|list| list.split(',')).filter(|variant| !variant.is_empty()).collect();
    if variants.len() > 1 || config.strings("filament_extruder_variant").len() > config.floats("filament_diameter").len() {
        return refuse("printers and filaments with several nozzle variants are");
    }
    Ok(())
}

/// cli_filament_config.cpp `normalize_filament_config_vectors`: a value for every filament in the filaments' options, as
/// `Preset::normalize` (Preset.cpp:560-590) has it. A vector that is long enough keeps what it holds. Then what
/// `normalize_plate_before_apply` does with the options of the mixed filaments.
fn normalize_filament_config_vectors(config: &mut DynamicPrintConfig) -> CfgResult<()> {
    let filament_count = project_filament_count(config);
    let defaults = static_print_config_defaults("FullPrintConfig");
    for key in PRESET_FILAMENT_OPTIONS {
        // Lists of names of presets.
        if key == "compatible_prints" || key == "compatible_printers" {
            continue;
        }
        // As long as the variants, or as each preset states.
        if FILAMENT_OPTIONS_WITH_VARIANT.contains(key) || FILAMENT_DEV_OPTIONS.contains(key) {
            continue;
        }
        let Some(fill) = defaults.option(key) else { continue };
        if let Some(vec) = config.option_mut(key, false)?.and_then(|opt| opt.as_vector_base_mut()) {
            if vec.size() < filament_count {
                vec.resize(filament_count, Some(fill))?;
            }
        }
    }
    let presets = config.option("filament_settings_id").and_then(|opt| opt.as_vector_base()).map_or(0, |vec| vec.size());
    let mixed = config.option("filament_is_mixed").and_then(|opt| opt.as_vector_base()).map_or(0, |vec| vec.size());
    if presets > 0 && mixed <= presets {
        resize_mixed_filament_metadata(config, presets, presets)?;
    }
    Ok(())
}

/// PrintConfig.cpp:11448-11461 `void resize_mixed_filament_metadata(DynamicPrintConfig &config, size_t old_slot_count, size_t
/// new_slot_count)`
pub fn resize_mixed_filament_metadata(config: &mut DynamicPrintConfig, old_slot_count: usize, new_slot_count: usize) -> CfgResult<()> {
    for key in ["filament_is_mixed", "filament_mixed_gradient", "filament_mixed_gradient_per_part"] {
        if let Some(opt) = config.option_mut(key, true)?.and_then(|opt| opt.as_any_mut().downcast_mut::<ConfigOptionBools>()) {
            opt.values.truncate(old_slot_count);
            opt.values.resize(new_slot_count, 0);
        }
    }
    for key in ["filament_mixed_components", "filament_mixed_sublayer_ratios", "filament_mixed_gradient_range", "filament_mixed_gradient_curve"] {
        if let Some(opt) = config.option_mut(key, true)?.and_then(|opt| opt.as_any_mut().downcast_mut::<ConfigOptionStrings>()) {
            opt.values.truncate(old_slot_count);
            opt.values.resize(new_slot_count, String::new());
        }
    }
    Ok(())
}

/// PrintApply.cpp:1424-1439, in `Print::apply()`: a value outside [1, nozzle count] means nozzle 1.
fn filament_map_names_nozzles(config: &mut DynamicPrintConfig) -> CfgResult<()> {
    let nozzle_count = (config.floats("nozzle_diameter").len() as i32).max(1);
    if let Some(filament_map) = config.option_mut("filament_map", false)?.and_then(|opt| opt.as_any_mut().downcast_mut::<ConfigOptionInts>()) {
        for nozzle in &mut filament_map.values {
            if *nozzle < 1 || *nozzle > nozzle_count {
                *nozzle = 1;
            }
        }
    }
    Ok(())
}

/// Model.cpp:2713-2743 `std::vector<int> ModelVolume::get_extruders() const`
pub fn volume_extruders(volume: &ModelVolume, object: &ModelObject) -> Vec<i32> {
    if matches!(volume.type_(), ModelVolumeType::Invalid | ModelVolumeType::NegativeVolume | ModelVolumeType::SupportBlocker | ModelVolumeType::SupportEnforcer) {
        return Vec::new();
    }
    let mut volume_extruders = Vec::new();
    if !volume.mmu_segmentation_facets.is_empty() {
        let mut its_per_type = Vec::new();
        volume.mmu_segmentation_facets.get_facets_per_type(volume.mesh(), &mut its_per_type);
        volume_extruders.extend(its_per_type.iter().enumerate().skip(1).filter(|(_, its)| !its.indices.is_empty()).map(|(idx, _)| idx as i32));
    }
    let volume_extruder_id = volume.extruder_id(object);
    if volume_extruder_id > 0 {
        volume_extruders.push(volume_extruder_id);
    }
    volume_extruders
}

/// Print.cpp:706-728 `void Print::append_model_object_extruders(const ModelObject &mo, std::vector<unsigned int> &extruders)`:
/// appends 0-based indices of the filaments assigned to the volumes of model_object (painting included) and to its height
/// ranges.
pub fn append_model_object_extruders(mo: &ModelObject, extruders: &mut Vec<u32>) {
    for mv in &mo.volumes {
        extruders.extend(volume_extruders(mv, mo).into_iter().map(|extruder| (extruder - 1) as u32));
    }
    // layer range
    for range in mo.layer_config_ranges.values().filter(|range| range.has("extruder")) {
        let value = range.opt_int("extruder");
        if value > 0 {
            extruders.push((value - 1) as u32);
        }
    }
}

/// Print.cpp:752-772 `bool Print::append_support_extruders(const PrintObjectConfig &config, unsigned int num_extruders,
/// std::vector<unsigned int> &extruders)`: returns true if support or support interface is printed with the filament of the
/// object.
pub fn append_support_extruders(config: &DynamicPrintConfig, num_extruders: u32, extruders: &mut Vec<u32>) -> bool {
    let mut uses_current_extruder = false;
    for key in ["support_filament", "support_interface_filament"] {
        match config.int(key) {
            0 => uses_current_extruder = true,
            filament => {
                let i = (filament as u32).wrapping_sub(1);
                extruders.push(if i >= num_extruders { 0 } else { i });
            }
        }
    }
    uses_current_extruder
}

/// Print.cpp:788-799 `void Print::append_tool_change_extruders(std::vector<unsigned int> &extruders) const`: appends 0-based
/// indices of the filaments the tool changes of the current plate switch to.
pub fn append_tool_change_extruders(config: &DynamicPrintConfig, model: &Model, extruders: &mut Vec<u32>) {
    let num_extruders = config.strings("filament_colour").len() as i32;
    if let Some(info) = model.plates_custom_gcodes.get(&model.curr_plate_index) {
        extruders.extend(info.gcodes.iter().filter(|item| item.gcode_type == Type::ToolChange && item.extruder <= num_extruders).map(|item| (item.extruder - 1) as u32));
    }
}

/// Print.cpp:801-808 `void Print::append_wipe_tower_extruder(std::vector<unsigned int> &extruders) const`
pub fn append_wipe_tower_extruder(config: &DynamicPrintConfig, extruders: &mut Vec<u32>) {
    // If a wipe tower filament is explicitly set, ensure it participates in tool ordering.
    let wipe_tower_filament = config.int("wipe_tower_filament");
    if has_wipe_tower(config) && wipe_tower_filament != 0 && extruders.len() > 1 {
        extruders.push((wipe_tower_filament - 1) as u32); // config value is 1-based
    }
}

/// Print.cpp:5240-5259 `bool Print::has_wipe_tower() const`
pub fn has_wipe_tower(config: &DynamicPrintConfig) -> bool {
    if config.boolean("belt_printer") {
        return false;
    }
    if config.boolean("enable_prime_tower") {
        if config.boolean("enable_wrapping_detection") && config.points("wrapping_exclude_area").len() > 2 {
            return true;
        }
        // `enable_timelapse_print()`
        if config.int("timelapse_type") == TimelapseType::TlSmooth as i32 {
            return true;
        }
        return !config.boolean("spiral_mode") && config.floats("filament_diameter").len() > 1;
    }
    false
}

/// Print.cpp:776-786 `std::vector<unsigned int> Print::extruders(bool conside_custom_gcode) const` at the end of
/// `Print::apply`, which knows the objects' regions and has no slices yet. Without a model the print is one object with no
/// settings of its own.
fn used_filaments(config: &DynamicPrintConfig, model: Option<&Model>) -> Vec<u32> {
    let class = |name: &str| libslic3r::engine_options::EngineOptions::new(name, config).get().clone();
    let (default_object_config, default_region_config) = (class("PrintObjectConfig"), class("PrintRegionConfig"));
    let num_extruders = config.floats("filament_diameter").len();

    let mut plain = None;
    let objects: Vec<&ModelObject> = match model {
        Some(model) => model.objects.iter().filter(|object| object.instances.iter().any(|instance| instance.is_printable(object))).collect(),
        None => vec![plain.insert(plain_object())],
    };
    let object_configs: Vec<DynamicPrintConfig> = objects.iter().map(|object| object_config_from_model_object(&default_object_config, object, num_extruders, &[])).collect();
    // `Print::has_brim()`
    let has_brim = objects.iter().zip(&object_configs).any(|(object, config)| object_has_brim(config, object));

    // Print.cpp:689-703 `Print::object_extruders()`
    let mut extruders: Vec<u32> = Vec::new();
    for object in &objects {
        let painted = painting_extruders_of(object, num_extruders, config);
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
            num_extruders,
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
    for object in &objects {
        append_model_object_extruders(object, &mut extruders);
    }
    sort_remove_duplicates(&mut extruders);

    // Print.cpp:731-748 `Print::support_material_extruders()`
    let mut support_extruders = Vec::new();
    let mut support_uses_current_extruder = false;
    for config in object_configs.iter().filter(|config| config.boolean("enable_support") || config.int("enforce_support_layers") > 0 || config.int("raft_layers") > 0) {
        if append_support_extruders(config, num_extruders as u32, &mut support_extruders) {
            support_uses_current_extruder = true;
        }
    }
    if support_uses_current_extruder {
        // Add all object extruders to the support extruders as it is not know which one will be used to print supports.
        support_extruders.extend_from_slice(&extruders);
    }
    sort_remove_duplicates(&mut support_extruders);
    extruders.append(&mut support_extruders);

    if let Some(model) = model {
        append_tool_change_extruders(config, model, &mut extruders);
    }
    append_wipe_tower_extruder(config, &mut extruders);
    sort_remove_duplicates(&mut extruders);
    extruders
}
