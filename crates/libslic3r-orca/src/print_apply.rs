//! OrcaSlicer's `PrintApply.cpp` where it is neither Bambu Studio's nor Snapmaker Orca's, with the two functions of
//! `PrintObject.cpp` that `Print::apply()` takes the configurations of objects and regions from.

use crate::print_config::variants::PRINT_OPTIONS_WITH_VARIANT;
use crate::print_config::set_variant_override;
use libslic3r::config::{CfgResult, ConfigBase, ConfigOption, ConfigOptionPercent, ConfigOptionResolver};
use libslic3r::model::{Model, ModelObject, ModelVolume};
use libslic3r::print::faithful::PrintRegionConfig;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_config::enums::FuzzySkinType;
use libslic3r_snapmaker::config_access::ConfigAccess;

/// `print_variant_index` of `Print::apply()` (PrintApply.cpp:1444-1463) for a printer with one extruder, for the callers of
/// the shared crate that do not state it.
fn print_variant_index(variant_index: &[i32]) -> Vec<i32> {
    if variant_index.is_empty() { vec![0] } else { variant_index.to_vec() }
}

/// PrintConfig.cpp:12393-12413 `void update_static_print_config_from_dynamic(ConfigBase& config, const DynamicPrintConfig&
/// dest_config, std::vector<int> variant_index, std::set<std::string>& key_set1, int stride)`
pub fn update_static_print_config_from_dynamic(config: &mut DynamicPrintConfig, dest_config: &DynamicPrintConfig, variant_index: &[i32], stride: i32) -> CfgResult<()> {
    for opt in dest_config.keys() {
        let Some(opt_dest) = dest_config.option(&opt) else { continue };
        // The static class has its own options only.
        if !config.has(&opt) {
            continue;
        }
        let Some(opt_src) = config.option_mut(&opt, false)? else { continue };
        set_option(opt_src, opt_dest, &opt, variant_index, stride)?;
    }
    Ok(())
}

/// What the two functions that take an object's or a part's settings do with an option that is not the same already.
fn set_option(opt_src: &mut dyn ConfigOption, opt_dest: &dyn ConfigOption, key: &str, variant_index: &[i32], stride: i32) -> CfgResult<()> {
    if opt_src.operator_ne(opt_dest)? {
        if opt_dest.is_scalar() || variant_index.is_empty() || !PRINT_OPTIONS_WITH_VARIANT.contains(key) {
            opt_src.set(opt_dest)?;
        } else {
            set_variant_override(opt_src, opt_dest, variant_index, stride)?;
        }
    }
    Ok(())
}

/// PrintObject.cpp:4276-4281 `static void clamp_exturder_to_default(ConfigOptionInt &opt, size_t num_extruders)`
fn clamp_exturder_to_default(config: &mut DynamicPrintConfig, key: &str, num_extruders: usize) {
    let opt = config.opt_int_mut(key);
    if *opt > num_extruders as i32 {
        // assign the default extruder
        *opt = 1;
    }
}

/// PrintObject.cpp:4283-4287 `static void clamp_feature_filament_to_valid(ConfigOptionInt &opt, size_t num_extruders)`
fn clamp_feature_filament_to_valid(config: &mut DynamicPrintConfig, key: &str, num_extruders: usize) {
    let opt = config.opt_int_mut(key);
    if *opt <= 0 || *opt > num_extruders as i32 {
        *opt = 1;
    }
}

/// PrintObject.cpp:4289-4301 `PrintObjectConfig PrintObject::object_config_from_model_object(const PrintObjectConfig
/// &default_object_config, const ModelObject &object, size_t num_extruders, std::vector<int>& variant_index)`
pub fn object_config_from_model_object(default_object_config: &DynamicPrintConfig, object: &ModelObject, num_extruders: usize, variant_index: &[i32]) -> DynamicPrintConfig {
    let mut config = default_object_config.clone();
    {
        let mut src_normalized = object.config.get().clone();
        src_normalized.normalize_fdm().expect("an extruder is a number");
        update_static_print_config_from_dynamic(&mut config, &src_normalized, &print_variant_index(variant_index), 1).expect("options of the same type");
    }
    // Clamp invalid extruders to the default extruder (with index 1).
    clamp_exturder_to_default(&mut config, "support_filament", num_extruders);
    clamp_exturder_to_default(&mut config, "support_interface_filament", num_extruders);
    config
}

/// PrintObject.cpp:4304-4311 `keys_extruders`
const KEYS_EXTRUDERS: [&str; 6] = [
    "sparse_infill_filament_id",
    "internal_solid_filament_id",
    "top_surface_filament_id",
    "bottom_surface_filament_id",
    "outer_wall_filament_id",
    "inner_wall_filament_id",
];

/// PrintObject.cpp:4313-4321 `struct FeatureFilamentOverrideMask`, in the order of [`KEYS_EXTRUDERS`].
type FeatureFilamentOverrideMask = [bool; 6];

/// PrintObject.cpp:4323-4393 `static void apply_to_print_region_config(PrintRegionConfig &out, const DynamicPrintConfig &in,
/// FeatureFilamentOverrideMask &feature_overrides, std::vector<int>& variant_index)`
fn apply_to_print_region_config(out: &mut PrintRegionConfig, input: &DynamicPrintConfig, feature_overrides: &mut FeatureFilamentOverrideMask, variant_index: &[i32]) {
    let int = |opt: &dyn ConfigOption| opt.get_int().expect("the number of a filament");
    // 1) Explicit feature filament values take precedence over base extruder fallback.
    let base_extruder = input.option("extruder").map_or(0, int);

    // 2) Copy the rest of the values.
    for key in input.keys() {
        if key == "extruder" || !out.has(&key) {
            continue;
        }
        let opt = input.option(&key).expect("a key of the configuration");
        if let Some(feature) = KEYS_EXTRUDERS.iter().position(|feature| *feature == key) {
            // "Default" (0) clears explicit override for this scope and lets fallback apply.
            let extruder = int(opt);
            if extruder > 0 {
                *out.opt_int_mut(&key) = extruder;
            }
            feature_overrides[feature] = extruder > 0;
        } else if let Ok(Some(my_opt)) = out.option_mut(&key, false) {
            set_option(my_opt, opt, &key, variant_index, 1).expect("options of the same type");
        }
    }

    // 3) Apply base extruder only to features that were not explicitly overridden.
    if base_extruder > 0 {
        for (key, overridden) in KEYS_EXTRUDERS.iter().zip(feature_overrides) {
            if !*overridden {
                *out.opt_int_mut(key) = base_extruder;
            }
        }
    }
}

/// PrintObject.cpp:4395-4441 `PrintRegionConfig region_config_from_model_volume(const PrintRegionConfig
/// &default_or_parent_region_config, const DynamicPrintConfig *layer_range_config, const ModelVolume &volume, size_t
/// num_extruders, std::vector<int>& variant_index)`. `object` is `volume.get_object()`, `model` its model, for the volume's
/// material.
pub fn region_config_from_model_volume(
    default_or_parent_region_config: &PrintRegionConfig,
    layer_range_config: Option<&DynamicPrintConfig>,
    volume: &ModelVolume,
    object: &ModelObject,
    model: Option<&Model>,
    num_extruders: usize,
    variant_index: &[i32],
) -> PrintRegionConfig {
    let variant_index = print_variant_index(variant_index);
    let mut config = default_or_parent_region_config.clone();
    let mut feature_overrides = FeatureFilamentOverrideMask::default();

    // For model parts, non-zero values coming from the print defaults should stay explicit.
    if volume.is_model_part() {
        for (key, overridden) in KEYS_EXTRUDERS.iter().zip(&mut feature_overrides) {
            *overridden = config.int(key) > 0;
        }
    }

    if volume.is_model_part() {
        // default_or_parent_region_config contains the Print's PrintRegionConfig.
        // Override with ModelObject's PrintRegionConfig values.
        apply_to_print_region_config(&mut config, object.config.get(), &mut feature_overrides, &variant_index);
    } else {
        // default_or_parent_region_config contains parent PrintRegion config, which already contains ModelVolume's config.
    }
    apply_to_print_region_config(&mut config, volume.config.get(), &mut feature_overrides, &variant_index);
    if !volume.material_id().is_empty() {
        if let Some(material) = model.and_then(|model| volume.material(model)) {
            apply_to_print_region_config(&mut config, material.config.get(), &mut feature_overrides, &variant_index);
        }
    }
    if let Some(layer_range_config) = layer_range_config {
        // Not applicable to modifiers.
        debug_assert!(volume.is_model_part());
        apply_to_print_region_config(&mut config, layer_range_config, &mut feature_overrides, &variant_index);
    }
    // Resolve feature defaults and clamp invalid extruders to index 1.
    for key in ["sparse_infill_filament_id", "outer_wall_filament_id", "inner_wall_filament_id", "internal_solid_filament_id", "top_surface_filament_id", "bottom_surface_filament_id"] {
        clamp_feature_filament_to_valid(&mut config, key, num_extruders);
    }
    limit_values(&mut config);
    config
}

/// The limits at the end of `region_config_from_model_volume()` in a region of the live print (PrintObject.cpp:4425-4439).
/// The filament of a feature that is left at "default" (0) is the first one; the live print has no count of filaments here
/// for the other bound of `clamp_feature_filament_to_valid`.
pub fn limit_region_config(config: &mut libslic3r::region_config::PrintRegionConfig) {
    let mut options = config.engine_options.get().clone();
    // Resolve feature defaults and clamp invalid extruders to index 1.
    for key in KEYS_EXTRUDERS {
        let opt = options.opt_int_mut(key);
        if *opt <= 0 {
            *opt = 1;
        }
    }
    limit_values(&mut options);
    for key in KEYS_EXTRUDERS.into_iter().chain(["sparse_infill_density", "fuzzy_skin"]) {
        let value = options.opt_serialize(key).expect("an option of a region");
        if config.engine_options.get().opt_serialize(key).as_ref() != Ok(&value) {
            config.set_deserialize(key, &value);
        }
    }
}

/// PrintObject.cpp:4431-4439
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

/// PrintApply.cpp:284-339 `static t_config_option_keys print_config_diffs(const PrintConfig &current_config, const
/// DynamicPrintConfig &new_full_config, DynamicPrintConfig &filament_overrides, int plate_index, std::vector<int>&
/// filament_maps, const std::vector<int>* dynamic_override_indices)`
///
/// Collect changes to print config, account for overrides of extruder retract values by filament presets. The caller
/// applies `new_full_config` and then `filament_overrides` to `current_config`.
pub fn print_config_diffs(
    current_config: &DynamicPrintConfig,
    new_full_config: &DynamicPrintConfig,
    filament_overrides: &mut DynamicPrintConfig,
    plate_index: usize,
    filament_maps: &[i32],
    dynamic_override_indices: Option<&[i32]>,
) -> CfgResult<Vec<String>> {
    let extruder_retract_keys = libslic3r::print_config::config_def::print_config_def().extruder_retract_keys();
    let mut print_diff = Vec::new();
    for opt_key in current_config.keys() {
        let opt_old = current_config.option(&opt_key).expect("a key of the configuration");
        let Some(opt_new) = new_full_config.option(&opt_key) else {
            //FIXME This may happen when executing some test cases.
            continue;
        };
        let opt_new_filament = if extruder_retract_keys.contains(&opt_key) { new_full_config.option(&format!("filament_{opt_key}")) } else { None };

        if let Some(opt_new_filament) = opt_new_filament {
            let mut filament_map_indices: Vec<i32> = match dynamic_override_indices {
                Some(indices) => indices.to_vec(),
                None => filament_maps.iter().map(|map| map - 1).collect(),
            };
            crate::print_config::compute_filament_override_value(&opt_key, opt_old, opt_new, opt_new_filament, new_full_config, &mut print_diff, filament_overrides, &mut filament_map_indices)?;
        } else if opt_new.operator_ne(opt_old)? {
            //BBS: add plate_index logic for wipe_tower_x/wipe_tower_y
            if opt_key == "wipe_tower_x" || opt_key == "wipe_tower_y" {
                let value = |opt: &dyn ConfigOption| opt.as_any().downcast_ref::<libslic3r::config::ConfigOptionFloats>().and_then(|opt| opt.values.get(plate_index)).map(|&value| value as f32);
                if value(opt_new) != value(opt_old) {
                    print_diff.push(opt_key);
                }
            } else {
                print_diff.push(opt_key);
            }
        }
    }
    Ok(print_diff)
}
