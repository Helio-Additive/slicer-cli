//! PrintConfig.cpp: which settings hold one value per nozzle variant, and the values of the variants in use.

use super::{get_extruder_variant_string, get_index_for_extruder, map_variant_indices, split_compress, ET_DIRECT_DRIVE};
use crate::print_config::enums::NozzleVolumeType;
use libslic3r::config::{
    CfgResult, ConfigBase, ConfigOption, ConfigOptionEnumsGeneric, ConfigOptionFloats, ConfigOptionInts, ConfigOptionResolver, ConfigOptionStrings,
    ConfigurationError, FloatOrPercent,
};
use libslic3r::print_config::config_def::{print_config_def, DynamicPrintConfig};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::LazyLock;

/// PrintConfig.cpp:10105-10153 `std::set<std::string> print_options_with_variant`: of a process.
pub static PRINT_OPTIONS_WITH_VARIANT: LazyLock<BTreeSet<&'static str>> = LazyLock::new(|| {
    BTreeSet::from([
        "bridge_acceleration", "bridge_speed", "default_acceleration", "default_jerk", "default_junction_deviation", "enable_overhang_speed",
        "gap_infill_speed", "infill_jerk", "initial_layer_acceleration", "initial_layer_infill_speed", "initial_layer_jerk", "initial_layer_speed",
        "initial_layer_travel_acceleration", "initial_layer_travel_jerk", "initial_layer_travel_speed", "inner_wall_acceleration", "inner_wall_jerk",
        "inner_wall_speed", "internal_bridge_speed", "internal_solid_infill_acceleration", "internal_solid_infill_speed", "outer_wall_acceleration",
        "outer_wall_jerk", "outer_wall_speed", "overhang_1_4_speed", "overhang_2_4_speed", "overhang_3_4_speed", "overhang_4_4_speed",
        "print_extruder_id", "print_extruder_variant", "slowdown_for_curled_perimeters", "small_perimeter_speed", "small_perimeter_threshold",
        "small_support_perimeter_speed", "small_support_perimeter_threshold", "sparse_infill_acceleration", "sparse_infill_speed",
        "support_interface_speed", "support_speed", "top_solid_infill_flow_ratio", "top_surface_acceleration", "top_surface_jerk",
        "top_surface_speed", "travel_acceleration", "travel_jerk", "travel_speed", "travel_speed_z",
    ])
});

/// PrintConfig.cpp:10155-10226 `std::set<std::string> filament_options_with_variant`: of a filament.
pub static FILAMENT_OPTIONS_WITH_VARIANT: LazyLock<BTreeSet<&'static str>> = LazyLock::new(|| {
    BTreeSet::from([
        "activate_air_filtration", "activate_air_filtration_during_print", "activate_air_filtration_on_completion", "adaptive_pressure_advance",
        "adaptive_pressure_advance_bridges", "adaptive_pressure_advance_model", "adaptive_pressure_advance_overhangs", "additional_cooling_fan_speed",
        "complete_print_exhaust_fan_speed", "during_print_exhaust_fan_speed", "enable_pressure_advance", "fan_max_speed", "fan_min_speed",
        "filament_adaptive_volumetric_speed", "filament_cooling_before_tower", "filament_deretraction_speed", "filament_extruder_variant",
        "filament_flow_ratio", "filament_flush_temp", "filament_flush_volumetric_speed", "filament_ironing_flow", "filament_ironing_inset",
        "filament_ironing_spacing", "filament_ironing_speed", "filament_long_retractions_when_cut", "filament_max_volumetric_speed",
        "filament_minimal_purge_on_wipe_tower", "filament_multitool_ramming", "filament_multitool_ramming_flow", "filament_multitool_ramming_volume",
        "filament_pre_cooling_temperature", "filament_pre_cooling_temperature_nc", "filament_preheat_temperature_delta",
        "filament_ramming_travel_time", "filament_ramming_travel_time_nc", "filament_ramming_volumetric_speed",
        "filament_ramming_volumetric_speed_nc", "filament_retract_after_wipe", "filament_retract_before_wipe", "filament_retract_length_nc",
        "filament_retract_length_toolchange", "filament_retract_lift_above", "filament_retract_lift_below", "filament_retract_lift_enforce",
        "filament_retract_restart_extra", "filament_retract_restart_extra_toolchange", "filament_retract_when_changing_layer",
        "filament_retraction_distances_when_cut", "filament_retraction_length", "filament_retraction_minimum_travel", "filament_retraction_speed",
        "filament_wipe", "filament_wipe_distance", "filament_z_hop", "filament_z_hop_types", "long_retractions_when_ec", "nozzle_temperature",
        "nozzle_temperature_initial_layer", "nozzle_temperature_range_high", "nozzle_temperature_range_low", "pressure_advance",
        "retraction_distances_when_ec", "volumetric_speed_coefficients",
    ])
});

/// PrintConfig.cpp:10241-10272 `std::set<std::string> printer_options_with_variant_1`: of a printer.
pub static PRINTER_OPTIONS_WITH_VARIANT_1: LazyLock<BTreeSet<&'static str>> = LazyLock::new(|| {
    BTreeSet::from([
        "deretraction_speed", "hotend_cooling_rate", "hotend_heating_rate", "long_retractions_when_cut", "nozzle_flush_dataset", "nozzle_type",
        "nozzle_volume", "printer_extruder_id", "printer_extruder_variant", "retract_after_wipe", "retract_before_wipe", "retract_length_toolchange",
        "retract_lift_above", "retract_lift_below", "retract_lift_enforce", "retract_restart_extra", "retract_restart_extra_toolchange",
        "retract_when_changing_layer", "retraction_distances_when_cut", "retraction_length", "retraction_minimum_travel", "retraction_speed",
        "travel_slope", "wipe", "wipe_distance", "z_hop", "z_hop_types",
    ])
});

/// PrintConfig.cpp:10275-10292 `std::set<std::string> printer_options_with_variant_2`: of a printer, two values (normal and silent mode) per variant.
pub static PRINTER_OPTIONS_WITH_VARIANT_2: LazyLock<BTreeSet<&'static str>> = LazyLock::new(|| {
    BTreeSet::from([
        "machine_max_acceleration_e", "machine_max_acceleration_extruding", "machine_max_acceleration_retracting", "machine_max_acceleration_travel",
        "machine_max_acceleration_x", "machine_max_acceleration_y", "machine_max_acceleration_z", "machine_max_jerk_e", "machine_max_jerk_x",
        "machine_max_jerk_y", "machine_max_jerk_z", "machine_max_junction_deviation", "machine_max_speed_e", "machine_max_speed_x",
        "machine_max_speed_y", "machine_max_speed_z",
    ])
});

/// PrintConfig.cpp:10296-10305 `std::set<std::string> filament_dev_options`.
pub static FILAMENT_DEV_OPTIONS: LazyLock<BTreeSet<&'static str>> = LazyLock::new(|| {
    BTreeSet::from([
        "filament_dev_ams_drying_ams_limitations", "filament_dev_ams_drying_heat_distortion_temperature", "filament_dev_ams_drying_temperature",
        "filament_dev_ams_drying_time", "filament_dev_chamber_drying_bed_temperature", "filament_dev_chamber_drying_time",
        "filament_dev_drying_cooling_temperature", "filament_dev_drying_softening_temperature",
    ])
});

/// `dynamic_cast<const ConfigOptionEnumsGeneric*>(config.option(key))`
fn enums_of(config: &DynamicPrintConfig, key: &str) -> Option<Vec<i32>> {
    config.option(key).and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionEnumsGeneric>()).map(|opt| opt.values.clone())
}

/// `dynamic_cast<const ConfigOptionInts*>(config.option(key))`
fn ints_of(config: &DynamicPrintConfig, key: &str) -> Option<Vec<i32>> {
    config.option(key).and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionInts>()).map(|opt| opt.values.clone())
}

/// `ConfigOptionVector::get_at(size_t)`: a place past the end, a negative one too, gives the first value.
fn get_at(values: &[i32], i: i32) -> i32 {
    usize::try_from(i).ok().and_then(|i| values.get(i)).copied().unwrap_or_else(|| values[0])
}

/// `opt->values`, gathered from the places `indices`; a place it has not got gives the first value.
fn gather(opt: &mut dyn ConfigOption, indices: &[usize]) {
    fn rows<T: Clone>(values: &mut Vec<T>, indices: &[usize]) {
        if let Some(first) = values.first().cloned() {
            *values = indices.iter().map(|&index| values.get(index).unwrap_or(&first).clone()).collect();
        }
    }
    let Some(values) = opt.vector_values_any_mut() else { return };
    if let Some(values) = values.downcast_mut::<Vec<f64>>() {
        rows(values, indices);
    } else if let Some(values) = values.downcast_mut::<Vec<i32>>() {
        rows(values, indices);
    } else if let Some(values) = values.downcast_mut::<Vec<u8>>() {
        rows(values, indices);
    } else if let Some(values) = values.downcast_mut::<Vec<FloatOrPercent>>() {
        rows(values, indices);
    } else if let Some(values) = values.downcast_mut::<Vec<String>>() {
        rows(values, indices);
    }
}

/// PrintConfig.cpp:11650-11686 `static void ensure_process_variant_columns(DynamicPrintConfig &config, const DynamicPrintConfig
/// &printer_config)`: `print_extruder_id` and `print_extruder_variant` of a process that has one column, from the printer's
/// `extruder_variant_list`.
fn ensure_process_variant_columns(config: &mut DynamicPrintConfig) -> CfgResult<()> {
    let length = |key: &str| config.option(key).and_then(|opt| opt.as_vector_base()).map(|opt| opt.size());
    let Some(list) = config.option("extruder_variant_list").and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionStrings>()) else { return Ok(()) };
    if length("print_extruder_id") != Some(1) || length("print_extruder_variant") != Some(1) {
        return Ok(());
    }

    let (mut ids, mut variants) = (Vec::new(), Vec::new());
    for (i, list) in list.values.iter().enumerate() {
        for token in split_compress(list) {
            let token = token.trim_matches(|c: char| c.is_ascii_whitespace() || c == '\x0b');
            if !token.is_empty() {
                ids.push(i as i32 + 1);
                variants.push(token.to_string());
            }
        }
    }
    // A single column is the legitimate single-extruder layout, not a degenerate one.
    if ids.len() <= 1 {
        return Ok(());
    }
    super::created_value::<ConfigOptionInts>(config, "print_extruder_id")?.values = ids;
    super::created_value::<ConfigOptionStrings>(config, "print_extruder_variant")?.values = variants;
    Ok(())
}

/// PrintConfig.cpp:11688-11889 `std::vector<int> DynamicPrintConfig::update_values_to_printer_extruders(DynamicPrintConfig&
/// printer_config, int extruder_count, int extruder_nozzle_volume_count, std::vector<std::vector<NozzleVolumeType>>& nv_types,
/// std::set<std::string>& key_set, std::string id_name, std::string variant_name, unsigned int stride, ...)`: every key of
/// `key_set` keeps the values of the variants the extruders have, `stride` values each. Returns the variants' places.
///
/// `printer_config` is the configuration itself, as in `Print::apply`; the values of one filament's extruder (`extruder_id`)
/// belong to `PresetBundle`.
#[allow(clippy::too_many_arguments)]
pub fn update_values_to_printer_extruders(
    this: &mut DynamicPrintConfig,
    extruder_count: i32,
    extruder_nozzle_volume_count: i32,
    nv_types: &[Vec<i32>],
    key_set: &BTreeSet<&'static str>,
    id_name: &str,
    variant_name: &str,
    stride: usize,
) -> CfgResult<Vec<i32>> {
    let mut variant_index = Vec::new();
    let (Some(opt_extruder_type), Some(opt_nozzle_volume_type)) = (enums_of(this, "extruder_type"), enums_of(this, "nozzle_volume_type")) else {
        return Ok(variant_index);
    };

    if id_name == "print_extruder_id" {
        ensure_process_variant_columns(this)?;
    }
    for e_index in 0..extruder_count {
        let extruder_type = get_at(&opt_extruder_type, e_index);
        let nozzle_volume_type = get_at(&opt_nozzle_volume_type, e_index);

        let per_type_slots = extruder_nozzle_volume_count > extruder_count || nozzle_volume_type == NozzleVolumeType::NvtHybrid as i32;
        let own_type = [nozzle_volume_type];
        let volume_types: &[i32] = if per_type_slots { &nv_types[e_index as usize] } else { &own_type };
        for &nozzle_volume_type in volume_types {
            // Expected during transient UI states (e.g. popup windows), fall back to 0 silently.
            variant_index.push(get_index_for_extruder(this, e_index + 1, id_name, extruder_type, nozzle_volume_type, variant_name, 1).max(0));
        }
    }

    let places: Vec<usize> = variant_index.iter().flat_map(|&index| (0..stride).map(move |i| index as usize * stride + i)).collect();
    for key in key_set {
        if print_config_def().get(key).is_none() {
            continue;
        }
        if let Some(opt) = this.option_mut(key, false)? {
            gather(opt, &places);
        }
    }
    Ok(variant_index)
}

/// PrintConfig.cpp:11911-12021 `void DynamicPrintConfig::update_values_to_printer_extruders_for_multiple_filaments(DynamicPrintConfig&
/// printer_config, int extruder_count, int extruder_nozzle_volume_count, std::set<std::string>& key_set, std::string id_name,
/// std::string variant_name)` with the keys, id and variant names every caller gives it (`filament_options_with_variant` and
/// "filament_self_index", "filament_extruder_variant"): one value for each filament, that of the variant of its extruder.
/// `printer_config` is the configuration itself, or a copy of it.
pub fn update_values_to_printer_extruders_for_multiple_filaments(
    this: &mut DynamicPrintConfig,
    extruder_count: i32,
    extruder_nozzle_volume_count: i32,
) -> CfgResult<()> {
    let (id_name, variant_name) = ("filament_self_index", "filament_extruder_variant");
    let Some(mut filament_maps) = ints_of(this, "filament_map") else { return Ok(()) };
    let opt_ids = ints_of(this, id_name);
    // Orca: a map shorter than the filament count must not drop the filaments past its end; they take the first extruder.
    if let Some(&last) = opt_ids.as_ref().and_then(|ids| ids.iter().max()) {
        filament_maps.resize(filament_maps.len().max(usize::try_from(last).unwrap_or(0)), 1);
    }
    let filament_count = filament_maps.len();
    // apply process settings
    let (Some(opt_extruder_type), Some(opt_nozzle_volume_type)) = (enums_of(this, "extruder_type"), enums_of(this, "nozzle_volume_type")) else {
        return Ok(());
    };
    // Orca: honour the per-filament volume map only when a producer sized it to the filament count.
    let filament_volume_maps = ints_of(this, "filament_volume_map").filter(|map| map.len() == filament_count && !map.is_empty());

    let mut variant_index = Vec::with_capacity(filament_count);
    for (f_index, &extruder) in filament_maps.iter().enumerate() {
        let extruder_type = get_at(&opt_extruder_type, extruder - 1);
        let mut nozzle_volume_type = get_at(&opt_nozzle_volume_type, extruder - 1);
        if extruder_nozzle_volume_count > extruder_count || nozzle_volume_type == NozzleVolumeType::NvtHybrid as i32 {
            if let Some(filament_volume_maps) = &filament_volume_maps {
                nozzle_volume_type = filament_volume_maps[f_index];
            }
        }

        let index = get_index_for_extruder(this, f_index as i32 + 1, id_name, extruder_type, nozzle_volume_type, variant_name, 1);
        // Orca: a filament need not define every extruder variant (a Direct Drive filament on a Bowden printer), so this is not
        // an invalid state: the filament's first variant is used.
        variant_index.push(usize::try_from(index).unwrap_or_else(|_| {
            opt_ids.as_ref().and_then(|ids| ids.iter().position(|&id| id == f_index as i32 + 1)).unwrap_or(0)
        }));
    }

    for &key in FILAMENT_OPTIONS_WITH_VARIANT.iter() {
        let Some(optdef) = print_config_def().get(key) else { continue };
        let Some(opt) = this.option_mut(key, false)? else { continue };
        // An empty option has no first value to fall back on; give it one registered default per filament.
        if let (Some(vec), Some(default_value)) = (opt.as_vector_base_mut(), optdef.default_value.as_deref()) {
            if vec.empty() {
                vec.resize(filament_count, Some(default_value))?;
            }
        }
        gather(opt, &variant_index);
    }
    // remap the id list itself last: the lookups above still need the original ids
    if opt_ids.is_some() {
        if let Some(opt) = this.option_mut(id_name, false)? {
            gather(opt, &variant_index);
        }
    }
    Ok(())
}

/// PrintConfig.hpp:895-908 `struct FilamentVariantUse`: a variant that a filament prints through, with the first extruder seen
/// using it (0-based).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FilamentVariantUse {
    pub extruder_type: i32,
    pub nozzle_volume_type: i32,
    pub extruder_id: i32,
}

/// PrintConfig.cpp:12023-12139 `void DynamicPrintConfig::update_filament_config_values_for_multiple_extruders(printer_config,
/// filament_variant_uses, extruder_count, extruder_nozzle_volume_count, key_set, id_name, variant_name, slot_machine_indices)`
/// with the keys and names its callers give it, which are those of the function above: one value for each variant that a
/// filament prints through, and one for a filament without any. `printer_config` is the configuration itself, or a copy of it.
/// Returns `slot_machine_indices`, the place of each value's variant among the printer's.
pub fn update_filament_config_values_for_multiple_extruders(
    this: &mut DynamicPrintConfig,
    filament_variant_uses: &BTreeMap<usize, Vec<FilamentVariantUse>>,
    extruder_count: i32,
    extruder_nozzle_volume_count: i32,
) -> CfgResult<Vec<i32>> {
    let (id_name, variant_name) = ("filament_self_index", "filament_extruder_variant");
    let mut slot_machine_indices = Vec::new();
    let Some(filament_maps) = ints_of(this, "filament_map") else { return Ok(slot_machine_indices) };
    let (Some(opt_extruder_type), Some(opt_nozzle_volume_type)) = (enums_of(this, "extruder_type"), enums_of(this, "nozzle_volume_type")) else {
        return Ok(slot_machine_indices);
    };
    // Orca: same sizing guard as the single-slot rebuild above.
    let filament_volume_maps = ints_of(this, "filament_volume_map").filter(|map| map.len() == filament_maps.len() && !map.is_empty());
    let opt_ids = ints_of(this, id_name);

    let mut slot_param_indices: Vec<usize> = Vec::with_capacity(filament_maps.len() * 2);
    let mut resolve_slot = |f_index: usize, extruder_type: i32, nozzle_volume_type: i32, extruder_id_1based: i32| {
        let param_index = get_index_for_extruder(this, f_index as i32 + 1, id_name, extruder_type, nozzle_volume_type, variant_name, 1);
        slot_param_indices.push(usize::try_from(param_index).unwrap_or_else(|_| {
            opt_ids.as_ref().and_then(|ids| ids.iter().position(|&id| id == f_index as i32 + 1)).unwrap_or(0)
        }));
        // Orca: key each output slot to the machine slot of its own variant (the same
        // derivation the per-filament slot map uses), so the retract-override nil fallback
        // stays aligned when a filament occupies more than one slot.
        let machine_index = get_index_for_extruder(this, extruder_id_1based, "print_extruder_id", extruder_type, nozzle_volume_type, "print_extruder_variant", 1);
        slot_machine_indices.push(machine_index.max(0));
    };
    for (f_index, &extruder) in filament_maps.iter().enumerate() {
        if let Some(uses) = filament_variant_uses.get(&f_index).filter(|uses| !uses.is_empty()) {
            for variant in uses {
                resolve_slot(f_index, variant.extruder_type, variant.nozzle_volume_type, variant.extruder_id + 1);
            }
        } else {
            let extruder_type = get_at(&opt_extruder_type, extruder - 1);
            let mut nozzle_volume_type = get_at(&opt_nozzle_volume_type, extruder - 1);
            if extruder_nozzle_volume_count > extruder_count || nozzle_volume_type == NozzleVolumeType::NvtHybrid as i32 {
                if let Some(filament_volume_maps) = &filament_volume_maps {
                    nozzle_volume_type = filament_volume_maps[f_index];
                }
            }
            resolve_slot(f_index, extruder_type, nozzle_volume_type, extruder);
        }
    }

    // the id list itself last: the slot resolution above still needs the original ids
    for key in FILAMENT_OPTIONS_WITH_VARIANT.iter().copied().chain([id_name]) {
        if print_config_def().get(key).is_none() {
            continue;
        }
        if let Some(opt) = this.option_mut(key, false)? {
            gather(opt, &slot_param_indices);
        }
    }
    Ok(slot_machine_indices)
}

/// PrintConfig.cpp:11453-11465 `void ensure_filament_variant_columns(DynamicPrintConfig &config, size_t filament_count)`
pub fn ensure_filament_variant_columns(config: &mut DynamicPrintConfig, filament_count: usize) -> CfgResult<()> {
    // Anything but 1..N is a multi-variant layout, or one that omits a filament.
    if !ints_of(config, "filament_self_index").is_some_and(|columns| columns.into_iter().eq(1..=filament_count as i32)) {
        return Ok(());
    }
    let variants = super::created_value::<ConfigOptionStrings>(config, "filament_extruder_variant")?;
    if variants.values.len() < filament_count {
        variants.values.resize(filament_count, get_extruder_variant_string(ET_DIRECT_DRIVE, NozzleVolumeType::NvtStandard as i32));
    }
    Ok(())
}

/// PrintConfig.cpp:12143-12181 `static void normalize_stride2_floats(ConfigOptionFloats &opt, size_t expected_size)`
fn normalize_stride2_floats(v: &mut Vec<f64>, expected_size: usize) {
    if expected_size == 0 {
        v.clear();
        return;
    }
    if v.is_empty() {
        // Fallback: keep behavior predictable instead of crashing. This should be rare.
        v.resize(expected_size, 0.0);
        return;
    }
    let first = v[0];
    let second = v.get(1).copied().unwrap_or(first);
    // Ensure we have at least one (normal,silent) pair to replicate, and keep pair alignment if some legacy preset produced odd length.
    if v.len() % 2 != 0 {
        v.push(second);
    }
    v.truncate(expected_size);
    while v.len() < expected_size {
        v.push(if v.len() % 2 == 0 { first } else { second });
    }
}

/// PrintConfig.cpp:12195-12323 `void DynamicPrintConfig::update_non_diff_values_to_base_config(new_config, keys, different_keys,
/// extruder_id_name, extruder_variant_name, key_set1, key_set2)`: `this` takes the values of `base` for the settings that are not
/// among `different_keys`; the others keep their values, laid out over the variants of the base.
#[allow(clippy::too_many_arguments)]
pub fn update_non_diff_values_to_base_config(
    this: &mut DynamicPrintConfig,
    base: &DynamicPrintConfig,
    keys: &[String],
    different_keys: &BTreeSet<String>,
    extruder_id_name: &str,
    extruder_variant_name: &str,
    key_set1: &BTreeSet<&'static str>,
    key_set2: &BTreeSet<&'static str>,
) -> CfgResult<()> {
    let variants_of = |config: &DynamicPrintConfig| {
        config.option(extruder_variant_name).and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionStrings>()).map_or(Vec::new(), |opt| opt.values.clone())
    };
    let ids_of = |config: &DynamicPrintConfig| if extruder_id_name.is_empty() { Vec::new() } else { ints_of(config, extruder_id_name).unwrap_or_default() };
    let (cur_extruder_ids, target_extruder_ids) = (ids_of(this), ids_of(base));
    let (cur_extruder_variants, target_extruder_variants) = (variants_of(this), variants_of(base));
    let (cur_variant_count, target_variant_count) = (cur_extruder_variants.len(), target_extruder_variants.len());

    // A base variant this config does not list (the base gained it after the config was saved, or the
    // config lists none) takes this config's first variant of the same extruder, as a user preset's
    // values do in update_diff_values_to_child_config. Left unmatched, the base's value would silently
    // replace the user's.
    let mut variant_index = vec![-1; target_variant_count];
    if cur_variant_count == 0 {
        if !variant_index.is_empty() {
            // This config's one value belongs to the extruder of the base's first variant.
            let first_id = &target_extruder_ids[..target_extruder_ids.len().min(1)];
            variant_index = map_variant_indices(&target_extruder_variants, &target_extruder_ids, &[], first_id);
        }
    } else if (cur_extruder_ids.is_empty() || cur_variant_count == cur_extruder_ids.len())
        && (target_extruder_ids.is_empty() || target_variant_count == target_extruder_ids.len())
    {
        variant_index = map_variant_indices(&target_extruder_variants, &target_extruder_ids, &cur_extruder_variants, &cur_extruder_ids);
    }

    for opt in keys {
        let Some(opt_target) = base.option(opt) else { continue };
        let Some(opt_src) = this.option_mut(opt, false)? else { continue };
        if !opt_src.operator_ne(opt_target)? {
            continue;
        }
        if !different_keys.contains(opt) {
            opt_src.set(opt_target)?;
            continue;
        }
        let name = opt.as_str();
        if opt_target.is_scalar() || (!key_set1.contains(name) && !key_set2.contains(name)) {
            // nothing to do, keep the original one
            continue;
        }
        // Guard: set_with_restore is parent-shaped and would truncate the child's
        // vector when the child has more extruders than the parent (e.g. an IDEX
        // preset inheriting from a single-nozzle base). The child's saved value is
        // authoritative for its own extruder count, so skip the merge for this key.
        if cur_variant_count > target_variant_count {
            continue;
        }
        // The variant lists are the base's layout itself, which every other value is
        // carried onto: a variant this config lacks keeps its own name and id.
        if name == extruder_id_name || name == extruder_variant_name {
            opt_src.set(opt_target)?;
            continue;
        }
        let stride = if key_set2.contains(name) { 2 } else { 1 };
        let expected_size = variant_index.len() * stride;
        let mut rhs = opt_target.clone();
        if stride == 2 {
            // Options in key_set2 are machine limits stored as (normal,silent) pairs per printer variant.
            for side in [&mut *opt_src, &mut *rhs] {
                let floats = side.as_any_mut().downcast_mut::<ConfigOptionFloats>().ok_or_else(|| {
                    ConfigurationError::new(format!(
                        "update_non_diff_values_to_base_config: key '{name}' is expected to be ConfigOptionFloats for stride=2."
                    ))
                })?;
                normalize_stride2_floats(&mut floats.values, expected_size);
            }
        } else {
            for side in [&mut *opt_src, &mut *rhs] {
                let side = side.as_vector_base_mut().ok_or_else(|| {
                    ConfigurationError::new(format!("update_non_diff_values_to_base_config: key '{name}' is expected to be a vector option."))
                })?;
                if side.size() != expected_size {
                    side.resize(expected_size, Some(opt_target))?;
                }
            }
        }
        opt_src.as_vector_base_mut().expect("a list").set_with_restore(&*rhs, &mut variant_index, stride as i32)?;
    }
    Ok(())
}
