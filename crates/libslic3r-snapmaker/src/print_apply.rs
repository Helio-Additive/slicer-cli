//! Snapmaker Orca's `PrintApply.cpp` where it is not Bambu Studio's, with the two functions of `PrintObject.cpp` that
//! `Print::apply()` takes the configurations of objects and regions from.

use crate::config_access::ConfigAccess;
use crate::mixed_filament::{
    decode_gradient_component_ids, mixed_filament_manager, normalize_manual_pattern, physical_filament_from_token, split_pattern_group_to_tokens,
    split_pattern_groups,
};
use libslic3r::config::{CfgResult, ConfigBase, ConfigOption, ConfigOptionFloats, ConfigOptionPercent, ConfigOptionResolver};
use libslic3r::model::{Model, ModelConfig, ModelObject, ModelVolume};
use libslic3r::print::faithful::{LayerRangeRegions, PrintRegionConfig};
use libslic3r::print_config::config_def::{print_config_def, DynamicPrintConfig};
use libslic3r::print_config::enums::FuzzySkinType;

/// PrintConfig.hpp `LongRectrationLevel::EnableFilament`
const LONG_RETRACTION_ENABLE_FILAMENT: i32 = 2;

/// PrintApply.cpp:1311-1327, in `Print::apply()`
pub fn model_uses_scarf_seam(model: &Model, config: &DynamicPrintConfig) -> bool {
    let scarf = |opt: Option<&dyn ConfigOption>| opt.and_then(|opt| opt.get_int().ok()).is_some_and(|kind| kind != 0);
    let opt_has_scarf_joint_seam = |c: &ModelConfig| scarf(c.option("seam_slope_type"));
    model.objects.iter().any(|object| {
        scarf(object.get_config_value(config, "seam_slope_type"))
            || object.volumes.iter().any(|volume| opt_has_scarf_joint_seam(&volume.config))
            || object.layer_config_ranges.values().any(opt_has_scarf_joint_seam)
    })
}

/// PrintApply.cpp:223-230 `config_options_equal(const ConfigOption *lhs, const ConfigOption *rhs)`
fn config_options_equal(lhs: &dyn ConfigOption, rhs: &dyn ConfigOption) -> CfgResult<bool> {
    Ok(lhs.r#type() == rhs.r#type() && lhs.operator_eq(rhs)?)
}

/// The plate's value of `wipe_tower_x` and `wipe_tower_y`, which have one for each plate, is another one.
fn plate_value_differs(opt_new: &dyn ConfigOption, opt_old: &dyn ConfigOption, plate_index: usize) -> bool {
    let value = |opt: &dyn ConfigOption| opt.as_any().downcast_ref::<ConfigOptionFloats>().and_then(|opt| opt.values.get(plate_index)).map(|&value| value as f32);
    value(opt_new) != value(opt_old)
}

/// PrintApply.cpp:232-298 `static t_config_option_keys print_config_diffs(const PrintConfig &current_config, const
/// DynamicPrintConfig &new_full_config, DynamicPrintConfig &filament_overrides, int plate_index)`
///
/// Collect changes to print config, account for overrides of extruder retract values by filament presets. The caller
/// applies `new_full_config` and then `filament_overrides` to `current_config` (PrintApply.cpp:1369-1376).
pub fn print_config_diffs(
    current_config: &DynamicPrintConfig,
    new_full_config: &DynamicPrintConfig,
    filament_overrides: &mut DynamicPrintConfig,
    plate_index: usize,
) -> CfgResult<Vec<String>> {
    let extruder_retract_keys = print_config_def().extruder_retract_keys();
    let mut print_diff = Vec::new();
    for opt_key in current_config.keys() {
        let opt_old = current_config.option(&opt_key).expect("a key of the configuration");
        let Some(opt_new) = new_full_config.option(&opt_key) else {
            //FIXME This may happen when executing some test cases.
            continue;
        };
        let opt_new_filament = if extruder_retract_keys.contains(&opt_key) { new_full_config.option(&format!("filament_{opt_key}")) } else { None };
        match opt_new_filament {
            Some(opt_new_filament) if !opt_new_filament.is_nil() => {
                // An extruder retract override is available at some of the filament presets.
                let overriden = opt_new.overriden_by(opt_new_filament)?;
                if overriden || !config_options_equal(opt_old, opt_new)? {
                    // ugly code, remove it later if firmware supports
                    let left_to_the_printer = (opt_key == "long_retractions_when_cut" || opt_key == "retraction_distances_when_cut")
                        && new_full_config.int("enable_long_retraction_when_cut") != LONG_RETRACTION_ENABLE_FILAMENT;
                    let mut opt_copy = ConfigOption::clone(opt_new);
                    if !left_to_the_printer {
                        opt_copy.apply_override(opt_new_filament, &mut Vec::new())?;
                    }
                    let changed = !config_options_equal(opt_old, &*opt_copy)?;
                    if changed {
                        print_diff.push(opt_key.clone());
                    }
                    if (changed || overriden) && !left_to_the_printer {
                        // filament_overrides will be applied to the placeholder parser, which layers these parameters over full_print_config.
                        filament_overrides.set_key_value(&opt_key, opt_copy);
                    }
                }
            }
            _ => {
                if !config_options_equal(opt_new, opt_old)? {
                    //BBS: add plate_index logic for wipe_tower_x/wipe_tower_y
                    if !matches!(opt_key.as_str(), "wipe_tower_x" | "wipe_tower_y") || plate_value_differs(opt_new, opt_old, plate_index) {
                        print_diff.push(opt_key);
                    }
                }
            }
        }
    }
    Ok(print_diff)
}

/// PrintApply.cpp:302-330 `static t_config_option_keys full_print_config_diffs(const DynamicPrintConfig
/// &current_full_config, const DynamicPrintConfig &new_full_config, int plate_index)`
///
/// Prepare for storing of the full print config into new_full_config to be exported into the G-code and to be used by
/// the PlaceholderParser.
pub fn full_print_config_diffs(current_full_config: &DynamicPrintConfig, new_full_config: &DynamicPrintConfig, plate_index: usize) -> CfgResult<Vec<String>> {
    let mut full_config_diff = Vec::new();
    for opt_key in new_full_config.keys() {
        let opt_new = new_full_config.option(&opt_key).expect("a key of the configuration");
        let differs = match current_full_config.option(&opt_key) {
            None => true,
            Some(opt_old) if config_options_equal(opt_new, opt_old)? => false,
            //BBS: add plate_index logic for wipe_tower_x/wipe_tower_y
            Some(opt_old) => !matches!(opt_key.as_str(), "wipe_tower_x" | "wipe_tower_y") || plate_value_differs(opt_new, opt_old, plate_index),
        };
        if differs {
            full_config_diff.push(opt_key);
        }
    }
    Ok(full_config_diff)
}

/// PrintObject.cpp:3214-3219 `static void clamp_exturder_to_default(ConfigOptionInt &opt, size_t num_total_filaments)`
fn clamp_exturder_to_default(config: &mut DynamicPrintConfig, key: &str, num_total_filaments: usize) {
    let opt = config.opt_int_mut(key);
    if *opt > num_total_filaments as i32 {
        // assign the default extruder
        *opt = 1;
    }
}

/// PrintObject.cpp:3221-3233 `PrintObjectConfig PrintObject::object_config_from_model_object(const PrintObjectConfig
/// &default_object_config, const ModelObject &object, size_t num_extruders)`
pub fn object_config_from_model_object(default_object_config: &DynamicPrintConfig, object: &ModelObject, num_extruders: usize) -> DynamicPrintConfig {
    let mut config = default_object_config.clone();
    {
        let mut src_normalized = object.config.get().clone();
        src_normalized.normalize_fdm().expect("an extruder is a number");
        // The static class has its own options only.
        let keys: Vec<String> = src_normalized.keys().into_iter().filter(|key| config.has(key)).collect();
        config.apply_only(&src_normalized, &keys, true).expect("options of the same type");
    }
    // Clamp invalid extruders to the default extruder (with index 1).
    clamp_exturder_to_default(&mut config, "support_filament", num_extruders);
    clamp_exturder_to_default(&mut config, "support_interface_filament", num_extruders);
    config
}

/// PrintObject.cpp:3238-3261 `static void apply_to_print_region_config(PrintRegionConfig &out, const DynamicPrintConfig &in)`
fn apply_to_print_region_config(out: &mut PrintRegionConfig, input: &DynamicPrintConfig) {
    let int = |opt: &dyn ConfigOption| opt.get_int().expect("the number of a filament");
    // 1) Copy the "extruder key to sparse_infill_filament and wall_filament.
    if let Some(extruder) = input.option("extruder").map(int).filter(|&extruder| extruder != 0) {
        // Not a default extruder.
        *out.opt_int_mut("sparse_infill_filament") = extruder;
        *out.opt_int_mut("solid_infill_filament") = extruder;
        *out.opt_int_mut("wall_filament") = extruder;
    }
    // 2) Copy the rest of the values.
    for key in input.keys() {
        if key == "extruder" || !out.has(&key) {
            continue;
        }
        let opt = input.option(&key).expect("a key of the configuration");
        if matches!(key.as_str(), "sparse_infill_filament" | "solid_infill_filament" | "wall_filament") {
            // Ignore "default" extruders.
            let extruder = int(opt);
            if extruder > 0 {
                *out.opt_int_mut(&key) = extruder;
            }
        } else if let Ok(Some(my_opt)) = out.option_mut(&key, false) {
            my_opt.set(opt).expect("options of the same type");
        }
    }
}

/// PrintObject.cpp:3263-3294 `PrintRegionConfig region_config_from_model_volume(const PrintRegionConfig
/// &default_or_parent_region_config, const DynamicPrintConfig *layer_range_config, const ModelVolume &volume, size_t
/// num_extruders)`. `object` is `volume.get_object()`, `model` its model, for the volume's material.
pub fn region_config_from_model_volume(
    default_or_parent_region_config: &PrintRegionConfig,
    layer_range_config: Option<&DynamicPrintConfig>,
    volume: &ModelVolume,
    object: &ModelObject,
    model: Option<&Model>,
    num_extruders: usize,
) -> PrintRegionConfig {
    let mut config = default_or_parent_region_config.clone();
    if volume.is_model_part() {
        // default_or_parent_region_config contains the Print's PrintRegionConfig.
        // Override with ModelObject's PrintRegionConfig values.
        apply_to_print_region_config(&mut config, object.config.get());
    } else {
        // default_or_parent_region_config contains parent PrintRegion config, which already contains ModelVolume's config.
    }
    apply_to_print_region_config(&mut config, volume.config.get());
    if !volume.material_id().is_empty() {
        if let Some(material) = model.and_then(|model| volume.material(model)) {
            apply_to_print_region_config(&mut config, material.config.get());
        }
    }
    if let Some(layer_range_config) = layer_range_config {
        // Not applicable to modifiers.
        debug_assert!(volume.is_model_part());
        apply_to_print_region_config(&mut config, layer_range_config);
    }
    // Clamp invalid extruders to the default extruder (with index 1).
    clamp_exturder_to_default(&mut config, "sparse_infill_filament", num_extruders);
    clamp_exturder_to_default(&mut config, "wall_filament", num_extruders);
    clamp_exturder_to_default(&mut config, "solid_infill_filament", num_extruders);
    limit_values(&mut config);
    config
}

/// The limits at the end of `region_config_from_model_volume()` in a region of the live print.
pub fn limit_region_config(config: &mut libslic3r::region_config::PrintRegionConfig) {
    let mut options = config.engine_options.get().clone();
    limit_values(&mut options);
    for key in ["sparse_infill_density", "fuzzy_skin"] {
        let value = options.opt_serialize(key).expect("an option of a region");
        if config.engine_options.get().opt_serialize(key).as_ref() != Ok(&value) {
            config.set_deserialize(key, &value);
        }
    }
}

/// PrintObject.cpp:3284-3292
fn limit_values(config: &mut DynamicPrintConfig) {
    let density = config.float("sparse_infill_density");
    // Switch of infill for very low infill rates, also avoid division by zero in infill generator for these very low rates.
    // See GH issue #5910.
    let density = if density < f64::from(0.00011f32) { 0. } else { density.min(100.) };
    config.set_key_value("sparse_infill_density", Box::new(ConfigOptionPercent::with_value(density)));
    if config.int("fuzzy_skin") != FuzzySkinType::None as i32 && (config.float("fuzzy_skin_point_distance") < 0.01 || config.float("fuzzy_skin_thickness") < 0.001) {
        if let Ok(Some(fuzzy_skin)) = config.option_mut("fuzzy_skin", false) {
            fuzzy_skin.set_int(FuzzySkinType::None as i32).expect("an enum");
        }
    }
}

/// PrintApply.cpp:717-730 `static const ModelVolume *root_model_part_for_parent_region(const
/// PrintObjectRegions::LayerRangeRegions &layer_range, int parent_region_id)`
fn root_model_part_for_parent_region<'a>(layer_range: &LayerRangeRegions, parent_region_id: i32, object: &'a ModelObject) -> Option<&'a ModelVolume> {
    let region_at = |id: i32| usize::try_from(id).ok().and_then(|id| layer_range.volume_regions.get(id));
    let volume_of = |index: Option<usize>| &object.volumes[index.expect("the volume of a region")];
    let mut region = region_at(parent_region_id)?;
    while !volume_of(region.model_volume).is_model_part() {
        region = region_at(region.parent)?;
    }
    Some(volume_of(region.model_volume))
}

/// PrintApply.cpp:732-736 `static bool mm_paint_applies_to_parent_region(const PrintObjectRegions::LayerRangeRegions
/// &layer_range, int parent_region_id)`
pub fn mm_paint_applies_to_parent_region(layer_range: &LayerRangeRegions, parent_region_id: i32, object: &ModelObject) -> bool {
    root_model_part_for_parent_region(layer_range, parent_region_id, object).is_some_and(ModelVolume::is_mm_painted)
}

/// PrintApply.cpp:1135-1143 `static inline void append_unique_painted_extruder(std::vector<unsigned int> &painting_extruders,
/// unsigned int extruder_id, size_t num_physical_extruders)`
fn append_unique_painted_extruder(painting_extruders: &mut Vec<u32>, extruder_id: u32, num_physical_extruders: usize) {
    if extruder_id < 1 || extruder_id as usize > num_physical_extruders {
        return;
    }
    if !painting_extruders.contains(&extruder_id) {
        painting_extruders.push(extruder_id);
    }
}

/// PrintApply.cpp:1145-1181 `static void append_mixed_component_extruders(const MixedFilamentManager &mixed_mgr, unsigned int
/// state_id, size_t num_physical_extruders, std::vector<unsigned int> &painting_extruders)` of every filament in
/// `painting_extruders`
pub fn append_mixed_component_extruders(painting_extruders: &mut Vec<u32>, num_physical_extruders: usize, config: &DynamicPrintConfig) {
    let mixed_mgr = mixed_filament_manager(config);
    for state_id in painting_extruders.clone() {
        if state_id as usize <= num_physical_extruders {
            continue;
        }
        let Some(mixed_row) = mixed_mgr.mixed_filament_from_id(state_id, num_physical_extruders).filter(|row| row.enabled) else { continue };

        // Pre-create painted target regions for every physical filament a mixed row may resolve to. apply_mm_segmentation can
        // then collapse ordinary mixed channels onto the active physical tool for a layer without losing the destination
        // region.
        let mut append = |extruder_id: u32| append_unique_painted_extruder(painting_extruders, extruder_id, num_physical_extruders);
        append(mixed_row.component_a);
        append(mixed_row.component_b);
        for id in decode_gradient_component_ids(&mixed_row.gradient_component_ids, num_physical_extruders) {
            append(id);
        }
        for group in split_pattern_groups(&normalize_manual_pattern(&mixed_row.manual_pattern)) {
            for token in split_pattern_group_to_tokens(&group) {
                append(physical_filament_from_token(&token, mixed_row, num_physical_extruders));
            }
        }
    }
}
