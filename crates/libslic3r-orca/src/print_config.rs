//! OrcaSlicer's `PrintConfig.cpp` and `PrintConfig.hpp` where they are not Bambu Studio's.

pub mod classes;
pub mod enums;
pub mod bed_exclude;
pub mod options;
pub mod variants;

use bed_exclude::{has_bed_exclude_volumes, is_valid_bed_exclude_volumes_string};
use enums::BedExcludeVolumeMode;
use libslic3r::config::{
    ostream_double, BadOptionTypeException, CfgResult, ConfigBase, ConfigEnum, ConfigOption, ConfigOptionBool, ConfigOptionBools, ConfigOptionDef, ConfigOptionEnumsGeneric,
    ConfigOptionEnumsGenericNullable, ConfigOptionFloat, ConfigOptionFloats, ConfigOptionInt, ConfigOptionInts, ConfigOptionPercent, ConfigOptionResolver,
    ConfigOptionStrings, ConfigOptionType, PrinterTechnology, UnknownOptionException,
};
use libslic3r::filament_mixer::{has_any_mixed_filament, validate_mixed_filament_params};
use libslic3r::libslic3r::is_approx;
use libslic3r::print_config::config_def::{
    self, full_print_config_of, std_to_string_f64, validate_emplace, validate_serialize, validate_single, validate_vector, DynamicPrintConfig, PrintConfigDef, L,
};
use libslic3r::print_config::enums::{PrintSequence, TimelapseType};
use libslic3r::print_config::{replace_string, split_string_and_remove_duplicate_element};
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::libslic3r::MAX_LINE_WIDTH_MULTIPLIER;
use std::collections::BTreeMap;

/// Makes Bambu Studio's table of settings this engine's.
pub fn print_config_def(this: &mut PrintConfigDef) {
    for key in options::GONE {
        this.options.remove(key);
    }
    options::changed(this);
    options::added(this);
    // Config.hpp:2601-2602: the limits are floats here, doubles in Bambu Studio, and an option without
    // limits has `min = -FLT_MAX` and `max = FLT_MAX`.
    let float = |v: f64| if v.abs() == f64::MAX { (f32::MAX as f64).copysign(v) } else { v as f32 as f64 };
    for def in this.options.values_mut() {
        def.min = float(def.min);
        def.max = float(def.max);
    }
    this.set_serialization_order(&options::ORDER);
    this.set_option_key_lists(
        &options::EXTRUDER_OPTION_KEYS,
        &options::EXTRUDER_RETRACT_KEYS,
        &options::FILAMENT_OPTION_KEYS,
        &options::FILAMENT_RETRACT_KEYS,
    );
}

/// PrintConfig.hpp:1120-1127, in `StaticPrintConfig::StaticCache::finalize()`: a vector of enums also
/// takes the key map of its definition (Config.hpp:2238-2241), which it does not have in Bambu Studio.
pub fn set_static_default(opt: &mut dyn ConfigOption, def: &ConfigOptionDef) {
    config_def::set_static_default(opt, def);
    if def.default_value.is_some() {
        if let Some(o) = opt.as_any_mut().downcast_mut::<ConfigOptionEnumsGeneric>() {
            o.keys_map = o.keys_map.or(def.enum_keys_map);
        } else if let Some(o) = opt.as_any_mut().downcast_mut::<ConfigOptionEnumsGenericNullable>() {
            o.keys_map = o.keys_map.or(def.enum_keys_map);
        }
    }
}

/// PrintConfig.cpp:9748-10041 `void PrintConfigDef::handle_legacy(t_config_option_key &opt_key, std::string &value)`: both
/// opt_key and value may be modified; an opt_key that is no more valid in this version is cleared.
pub fn handle_legacy(opt_key: &mut String, value: &mut String) {
    fn set(text: &mut String, to: &str) {
        text.clear();
        text.push_str(to);
    }
    // `if (value == "1") value = "0"`: the old default meant the first, active filament; 0 is the default now.
    fn filament_selector(value: &mut String) {
        if value == "1" {
            set(value, "0");
        }
    }
    let key = opt_key.clone();
    let renamed: Option<&str> = match key.as_str() {
        "curr_bed_type" if value == "SuperTack Plate" => {
            set(value, "Supertack Plate");
            None
        }
        "enable_wipe_tower" => Some("enable_prime_tower"),
        "wipe_tower_width" => Some("prime_tower_width"),
        "wiping_volume" => Some("prime_volume"),
        "wipe_tower_brim_width" => Some("prime_tower_brim_width"),
        "tool_change_gcode" => Some("change_filament_gcode"),
        "bridge_fan_speed" => Some("overhang_fan_speed"),
        "tpms_adaptive" => Some("adaptive_infill_mode"),
        "tpms_interior_density" => Some("adaptive_infill_interior_density"),
        "tpms_adaptive_gradient" => Some("adaptive_infill_gradient"),
        "infill_extruder" | "sparse_infill_filament" => {
            filament_selector(value);
            Some("sparse_infill_filament_id")
        }
        "solid_infill_extruder" | "solid_infill_filament" => {
            filament_selector(value);
            Some("internal_solid_filament_id")
        }
        "top_solid_infill_filament" => {
            filament_selector(value);
            Some("top_surface_filament_id")
        }
        "bottom_solid_infill_filament" => {
            filament_selector(value);
            Some("bottom_surface_filament_id")
        }
        "perimeter_extruder" | "wall_filament" | "wall_filament_id" => {
            filament_selector(value);
            Some("outer_wall_filament_id")
        }
        "inner_wall_filament" => {
            filament_selector(value);
            Some("inner_wall_filament_id")
        }
        "outer_wall_filament" => {
            filament_selector(value);
            Some("outer_wall_filament_id")
        }
        "wipe_tower_extruder" => Some("wipe_tower_filament"),
        "support_material_extruder" => Some("support_filament"),
        "support_material_interface_extruder" => Some("support_interface_filament"),
        "support_material_angle" => Some("support_angle"),
        "support_material_enforce_layers" => Some("enforce_support_layers"),
        // BBS: an old profile expresses these in percent; they must be absolute now and go back to the default.
        "initial_layer_print_height" | "initial_layer_speed" | "internal_solid_infill_speed" | "top_surface_speed" | "support_interface_speed"
        | "outer_wall_speed" | "support_object_xy_distance"
            if value.contains('%') =>
        {
            Some("")
        }
        "inherits_cummulative" => Some("inherits_group"),
        "compatible_printers_condition_cummulative" => Some("compatible_machine_expression_group"),
        "compatible_prints_condition_cummulative" => Some("compatible_process_expression_group"),
        "cooling" => Some("slow_down_for_layer_cooling"),
        "timelapse_no_toolhead" => Some("timelapse_type"),
        "timelapse_type" if value == "2" => {
            set(value, "0");
            None
        }
        "support_type" if matches!(value.as_str(), "normal" | "tree" | "hybrid(auto)") => {
            let to = match value.as_str() {
                "normal" => "normal(manual)",
                "tree" => "tree(manual)",
                _ => "tree(auto)",
            };
            set(value, to);
            None
        }
        "support_base_pattern" if value == "none" => {
            set(value, "hollow");
            None
        }
        "tree_support_wall_count" if value == "-1" => {
            set(value, "0");
            None
        }
        "different_settings_to_system" => {
            let copy_value = value.replace('"', ""); // remove '"' in string
            for split_key in split_string_and_remove_duplicate_element(&copy_value, ";") {
                let (mut copy_key, mut copy_value) = (split_key.clone(), String::new());
                handle_legacy(&mut copy_key, &mut copy_value);
                if copy_key != split_key {
                    replace_string(value, &split_key, &copy_key);
                }
            }
            None
        }
        "overhang_fan_threshold" if value == "5%" => {
            set(value, "10%");
            None
        }
        "wall_infill_order" => {
            match value.as_str() {
                "inner wall/outer wall/infill" | "infill/inner wall/outer wall" => set(value, "inner wall/outer wall"),
                "outer wall/inner wall/infill" | "infill/outer wall/inner wall" => set(value, "outer wall/inner wall"),
                "inner-outer-inner wall/infill" => set(value, "inner-outer-inner wall"),
                _ => {}
            }
            Some("wall_sequence")
        }
        "nozzle_volume_type" | "default_nozzle_volume_type" | "printer_extruder_variant" | "print_extruder_variant" | "filament_extruder_variant"
        | "extruder_variant_list" => {
            replace_string(value, "Normal", "Standard");
            replace_string(value, "Big Traffic", "High Flow");
            None
        }
        "extruder_type" => {
            replace_string(value, "DirectDrive", "Direct Drive");
            None
        }
        "enable_power_loss_recovery" => {
            if value == "1" || value.eq_ignore_ascii_case("true") {
                set(value, "enable");
            } else if value == "0" || value.eq_ignore_ascii_case("false") {
                set(value, "disable");
            }
            None
        }
        "enable_arc_fitting" => {
            if value == "1" || value.eq_ignore_ascii_case("true") {
                set(value, "enabled");
            } else if value == "0" || value.eq_ignore_ascii_case("false") {
                set(value, "disabled");
            }
            None
        }
        "ensure_vertical_shell_thickness" => {
            match value.as_str() {
                "1" => set(value, "ensure_all"),
                "0" => set(value, "ensure_moderate"),
                _ => {}
            }
            None
        }
        "rotate_solid_infill_direction" => {
            if value == "1" {
                set(value, "0,90");
            }
            Some("solid_infill_rotate_template")
        }
        "sparse_infill_anchor" => Some("infill_anchor"),
        "sparse_infill_anchor_max" => Some("infill_anchor_max"),
        "chamber_temperatures" => Some("chamber_temperature"),
        "thumbnail_size" => Some("thumbnails"),
        "top_one_wall_type" if value != "none" => {
            set(value, "1");
            Some("only_one_wall_top")
        }
        "initial_layer_flow_ratio" => Some("bottom_solid_infill_flow_ratio"),
        "ironing_direction" => Some("ironing_angle"),
        "ironing_angle" if value.starts_with('-') => {
            set(value, "0");
            None
        }
        "counterbole_hole_bridging" => Some("counterbore_hole_bridging"),
        "draft_shield" if value == "limited" => {
            set(value, "disabled");
            None
        }
        "sparse_infill_pattern" | "top_surface_pattern" | "bottom_surface_pattern" | "internal_solid_infill_pattern" | "ironing_pattern"
        | "support_ironing_pattern"
            if value == "zig-zag" =>
        {
            set(value, "rectilinear");
            None
        }
        "filament_map_mode" => {
            if value == "Auto" {
                set(value, "Auto For Flush");
            }
            None
        }
        "filament_type" => {
            let mut rebuild_value = false;
            let mut type_list: Vec<String> = Vec::new();
            // `std::getline(ss, token, ';')`: nothing after a last separator.
            let mut tokens: Vec<&str> = value.split(';').collect();
            if tokens.last().is_some_and(|last| last.is_empty()) {
                tokens.pop();
            }
            for token in tokens {
                let token = if token.len() >= 2 && token.starts_with('"') && token.ends_with('"') { &token[1..token.len() - 1] } else { token };
                if token == "ASA-Aero" {
                    type_list.push("ASA-AERO".to_string());
                    rebuild_value = true;
                } else {
                    type_list.push(token.to_string());
                }
            }
            if rebuild_value {
                *value = type_list.iter().map(|t| format!("\"{t}\"")).collect::<Vec<_>>().join(";");
            }
            None
        }
        // Orca: Rename wipe tower ribs related options
        "prime_tower_rib_wall" => {
            if value == "1" {
                set(value, "rib");
                Some("wipe_tower_wall_type")
            } else {
                Some("")
            }
        }
        "prime_tower_extra_rib_length" => Some("wipe_tower_extra_rib_length"),
        "prime_tower_rib_width" => Some("wipe_tower_rib_width"),
        "prime_tower_fillet_wall" => Some("wipe_tower_fillet_wall"),
        "extruder_clearance_max_radius" => Some("extruder_clearance_radius"),
        "machine_switch_extruder_time" => Some("machine_tool_change_time"),
        "wall_direction" if value == "auto" => {
            set(value, "ccw");
            None
        }
        // Orca: the parallel printing keys shipped to testers as ixex_* before the feature was renamed IMEX, and the two
        // clearance keys were renamed again to say what they measure.
        "is_ixex" => Some("is_imex"),
        _ => None,
    };
    if let Some(to) = renamed {
        set(opt_key, to);
    } else if let Some(rest) = key.strip_prefix("ixex_") {
        *opt_key = format!("imex_{rest}");
        match opt_key.as_str() {
            "imex_carriage_width_x" => set(opt_key, "imex_nozzle_clearance_x"),
            "imex_carriage_width_y" => set(opt_key, "imex_nozzle_clearance_y"),
            _ => {}
        }
    }

    if IGNORED_KEYS.contains(&opt_key.as_str()) || !config_def::print_config_def().has(opt_key) {
        opt_key.clear();
    }
}

/// PrintConfig.cpp:10003-10029 `ignore`: the obsolete keys.
const IGNORED_KEYS: &[&str] = &[
    "acceleration", "scale", "rotate", "duplicate", "duplicate_grid", "bed_size", "print_center", "g0", "wipe_tower_per_color_wipe",
    "support_sharp_tails", "support_remove_small_overhangs", "support_with_sheath", "tree_support_collision_resolution", "tree_support_with_infill",
    "max_volumetric_speed", "max_print_speed", "support_closing_radius", "remove_freq_sweep", "remove_bed_leveling", "remove_extrusion_calibration",
    "support_transition_line_width", "support_transition_speed", "bed_temperature", "bed_temperature_initial_layer", "can_switch_nozzle_type",
    "can_add_auxiliary_fan", "extra_flush_volume", "spaghetti_detector", "adaptive_layer_height", "z_hop_type", "z_lift_type",
    "bed_temperature_difference", "long_retraction_when_cut", "retraction_distance_when_cut", "internal_bridge_support_thickness",
    "top_area_threshold", "reduce_wall_solid_infill", "filament_load_time", "filament_unload_time", "smooth_coefficient", "overhang_totally_speed",
    "silent_mode", "overhang_speed_classic", "anisotropic_surfaces", "belt_slice_rotation_global", "preslice_remap_x", "preslice_remap_y",
    "preslice_remap_z", "preslice_remap_global", "belt_support_z_offset_mode", "first_layer_plane", "first_layer_plane_offset",
    "belt_preslice_global", "gcode_back_transform", "belt_support_floor_mode", "first_layer_plane_thickness",
];

/// PrintConfig.cpp:10046-10100 `void PrintConfigDef::handle_legacy_composite(DynamicPrintConfig &config)`: called after a
/// config is loaded as a whole, to perform composite conversions. The text is Snapmaker Orca's (7776-7825) but for the end.
pub fn handle_legacy_composite(config: &mut DynamicPrintConfig) -> CfgResult<()> {
    libslic3r_snapmaker::print_config::handle_legacy_composite(config)?;
    // Orca: a config saved before a key joined filament_options_with_variant stores it once per filament
    // rather than once per filament variant, and one exported by an older CLI may store a single value.
    normalize_filament_values_to_variants(config)
}

/// PrintConfig.cpp:798-815 `int find_variant_index(...)`.
pub fn find_variant_index(variant: &str, variant_id_1based: i32, variant_list: &[String], variant_ids_1based: &[i32]) -> i32 {
    let count = if variant_list.is_empty() { variant_ids_1based.len() } else { variant_list.len() };
    if count == 0 {
        return 0;
    }
    let same_id = |index: usize| {
        variant_id_1based < 0 || variant_ids_1based.is_empty() || variant_ids_1based.get(index).is_some_and(|&id| id == variant_id_1based)
    };
    if let Some(index) = (0..variant_list.len()).find(|&index| variant_list[index] == variant && same_id(index)) {
        return index as i32;
    }
    // Without this variant, use the id's own first variant (usually Standard), not variant index 0,
    // which belongs to the first filament or extruder.
    (0..count).find(|&index| same_id(index)).map_or(-1, |index| index as i32)
}

/// PrintConfig.cpp:833-838 `int get_config_index_base(NozzleVolumeType volume_type, ExtruderType extruder_type, int
/// variant_id_1based, const std::vector<std::string>& variant_list, const std::vector<int>& variant_ids_1based)`
pub fn get_config_index_base(volume_type: i32, extruder_type: i32, variant_id_1based: i32, variant_list: &[String], variant_ids_1based: &[i32]) -> i32 {
    let index = find_variant_index(&get_extruder_variant_string(extruder_type, volume_type), variant_id_1based, variant_list, variant_ids_1based);
    index.max(0)
}

/// PrintConfig.cpp:817-831 `std::vector<int> map_variant_indices(...)`.
pub fn map_variant_indices(variants: &[String], ids: &[i32], from_variants: &[String], from_ids: &[i32]) -> Vec<i32> {
    let count = if variants.is_empty() { ids.len() } else { variants.len() };
    (0..count)
        .map(|index| {
            if !ids.is_empty() && index >= ids.len() {
                return -1;
            }
            let variant = variants.get(index).map_or("", String::as_str);
            find_variant_index(variant, if ids.is_empty() { -1 } else { ids[index] }, from_variants, from_ids)
        })
        .collect()
}

/// PrintConfig.cpp:11404-11430 `void normalize_filament_values_to_variants(DynamicPrintConfig &config)`.
pub fn normalize_filament_values_to_variants(config: &mut DynamicPrintConfig) -> CfgResult<()> {
    if config.option("filament_self_index").is_none() {
        return Ok(());
    }
    let self_index = config.ints("filament_self_index").to_vec();
    let Some(&filament_count) = self_index.iter().max() else { return Ok(()) };
    if filament_count <= 0 || filament_count as usize >= self_index.len() {
        return Ok(());
    }
    // The values are one per filament, without variant strings, or a single value for all of them. The
    // variant strings do not change today's mapping; they are passed so a rule that reads them applies here too.
    let variant_list =
        if config.option("filament_extruder_variant").is_some() { config.strings("filament_extruder_variant").to_vec() } else { Vec::new() };
    let variant_list = if variant_list.len() == self_index.len() { variant_list } else { Vec::new() };
    let filament_ids: Vec<i32> = (1..=filament_count).collect();
    let from_filaments = map_variant_indices(&variant_list, &self_index, &[], &filament_ids);
    let from_single = map_variant_indices(&variant_list, &self_index, &[], &[]);
    for key in variants::FILAMENT_OPTIONS_WITH_VARIANT.iter() {
        let Some(opt) = config.option_mut(key, false)? else { continue };
        let source = opt.clone();
        let Some(opt) = opt.as_vector_base_mut() else { continue };
        if opt.size() != filament_count as usize && opt.size() != 1 {
            continue;
        }
        let variant_index = if opt.size() == filament_count as usize { &from_filaments } else { &from_single };
        // -1 and a single-value source both resolve to the first value through get_at()
        for (variant, &from) in variant_index.iter().enumerate() {
            opt.set_at(&*source, variant, from as usize)?;
        }
    }
    Ok(())
}

/// FlushVolCalc.cpp:15 `g_max_flush_volume`
pub const G_MAX_FLUSH_VOLUME: i32 = 20000;

/// PrintConfig.cpp:11467-11500 `void set_filament_dev_options(DynamicPrintConfig &config, const std::vector<const
/// DynamicPrintConfig *> &filament_configs, const std::set<std::string> &preserve)`, with nothing to preserve: each option of
/// `filament_dev_options` joined from the filaments, and how many values each of them gave.
pub fn set_filament_dev_options(config: &mut DynamicPrintConfig, filament_configs: &[&DynamicPrintConfig]) -> CfgResult<()> {
    const COUNTS: &str = "filament_dev_value_count";
    let mut counts = if config.has(COUNTS) { config.strings(COUNTS).to_vec() } else { Vec::new() };
    let def = libslic3r::print_config::config_def::print_config_def();
    for &key in variants::FILAMENT_DEV_OPTIONS.iter() {
        if !filament_configs.iter().any(|filament| filament.has(key)) {
            continue;
        }
        let default = def.options.get(key).and_then(|def| def.default_value.as_deref());
        let Some(dst) = created(config, key)?.as_vector_base_mut() else { continue };
        dst.clear();
        let prefix = format!("{key}:");
        counts.retain(|entry| !entry.starts_with(&prefix));
        let mut sizes = Vec::new();
        for filament in filament_configs {
            // An empty vector is like a missing key: the next filament's first value never shifts into this slot.
            let own = filament.option(key).filter(|opt| opt.as_vector_base().is_some_and(|values| values.size() > 0));
            let Some(src) = own.or(default) else { continue };
            dst.append(src)?;
            sizes.push(src.as_vector_base().map_or(0, |values| values.size()).to_string());
        }
        if filament_configs.len() > 1 && dst.size() > filament_configs.len() {
            counts.push(prefix + &sizes.join(","));
        }
    }
    if counts.is_empty() {
        config.erase(COUNTS);
    } else {
        config.set_key_value(COUNTS, Box::new(ConfigOptionStrings::from_values(counts)));
    }
    Ok(())
}

/// `this->option(key, true)`: the option, with the default of its definition if it was not there.
fn created<'a>(this: &'a mut DynamicPrintConfig, key: &str) -> CfgResult<&'a mut dyn ConfigOption> {
    this.option_mut(key, true)?.ok_or_else(|| UnknownOptionException::with_key(key))
}

/// `this->opt<T>(key, true)->value`
fn created_value<'a, T: ConfigOption>(this: &'a mut DynamicPrintConfig, key: &str) -> CfgResult<&'a mut T> {
    created(this, key)?.as_any_mut().downcast_mut::<T>().ok_or_else(|| BadOptionTypeException::with_message(format!("{key}: conversion to a wrong type")))
}

/// PrintConfig.cpp:10430-10478 `void DynamicPrintConfig::normalize_fdm_1()`, which is also the first part of `normalize_fdm`.
pub fn normalize_fdm_1(this: &mut DynamicPrintConfig) -> CfgResult<()> {
    if let Some(extruder) = this.option("extruder") {
        let extruder = extruder.get_int()?;
        this.erase("extruder");
        if extruder != 0 {
            for key in [
                "sparse_infill_filament_id",
                "outer_wall_filament_id",
                "inner_wall_filament_id",
                "internal_solid_filament_id",
                "top_surface_filament_id",
                "bottom_surface_filament_id",
            ] {
                if this.option(key).map(|opt| opt.get_int()).transpose()?.unwrap_or(0) == 0 {
                    created(this, key)?.set_int(extruder)?;
                }
            }
            // Don't propagate the current extruder to support.
            // For non-soluble supports, the default "0" extruder means to use the active extruder,
            // for soluble supports one certainly does not want to set the extruder to non-soluble.
        }
    }

    if this.has("spiral_mode") && created_value::<ConfigOptionBool>(this, "spiral_mode")?.value {
        // this should be actually done only on the spiral layers instead of all
        // Disable retract on layer change also for filament overrides.
        for key in ["retract_when_changing_layer", "filament_retract_when_changing_layer"] {
            let values = created(this, key)?.vector_values_any_mut().and_then(|values| values.downcast_mut::<Vec<u8>>());
            values.ok_or_else(|| BadOptionTypeException::with_message(format!("{key}: conversion to a wrong type")))?.fill(0);
        }
        created_value::<ConfigOptionInt>(this, "wall_loops")?.value = 1;
        created_value::<ConfigOptionBool>(this, "alternate_extra_wall")?.value = false;
        created_value::<ConfigOptionInt>(this, "top_shell_layers")?.value = 0;
        created_value::<ConfigOptionPercent>(this, "sparse_infill_density")?.value = 0.0;
    }

    if let Some(resolution) = this.option_mut("resolution", false)?.and_then(|opt| opt.as_any_mut().downcast_mut::<ConfigOptionFloat>()) {
        // Resolution will be above 1um.
        if resolution.value < 0.001 {
            resolution.value = 0.001;
        }
    }
    Ok(())
}

fn typed_value(this: &DynamicPrintConfig, key: &str, r#type: ConfigOptionType) -> CfgResult<Option<i32>> {
    this.option(key).filter(|opt| opt.r#type() == r#type).map(|opt| if r#type == ConfigOptionType::CoBool { opt.get_bool().map(i32::from) } else { opt.get_int() }).transpose()
}

/// PrintConfig.cpp:10350-10425 `void DynamicPrintConfig::normalize_fdm(int used_filaments)`
pub fn normalize_fdm(this: &mut DynamicPrintConfig, used_filaments: i32) -> CfgResult<()> {
    normalize_fdm_1(this)?;

    // BBS
    if used_filaments > 0 && typed_value(this, "enable_prime_tower", ConfigOptionType::CoBool)?.is_some() {
        created(this, "independent_support_layer_height")?;
        let is_smooth_timelapse = typed_value(this, "timelapse_type", ConfigOptionType::CoEnum)? == Some(TimelapseType::TlSmooth as i32);
        let by_object = |this: &DynamicPrintConfig| -> CfgResult<bool> {
            Ok(typed_value(this, "print_sequence", ConfigOptionType::CoEnum)?.ok_or_else(|| UnknownOptionException::with_key("print_sequence"))?
                == PrintSequence::ByObject as i32)
        };
        if !is_smooth_timelapse && (used_filaments == 1 || by_object(this)?) {
            created_value::<ConfigOptionBool>(this, "enable_prime_tower")?.value = false;
        }
        if created_value::<ConfigOptionBool>(this, "enable_prime_tower")?.value {
            created_value::<ConfigOptionBool>(this, "independent_support_layer_height")?.value = false;
        }
    }
    Ok(())
}

/// PrintConfig.cpp:10480-10541 `t_config_option_keys DynamicPrintConfig::normalize_fdm_2(int num_objects, int used_filaments)`
pub fn normalize_fdm_2(this: &mut DynamicPrintConfig, num_objects: i32, used_filaments: i32) -> CfgResult<Vec<String>> {
    let mut changed_keys = Vec::new();
    if used_filaments > 0 && typed_value(this, "enable_prime_tower", ConfigOptionType::CoBool)?.is_some() {
        created(this, "independent_support_layer_height")?;
        let is_smooth_timelapse = typed_value(this, "timelapse_type", ConfigOptionType::CoEnum)? == Some(TimelapseType::TlSmooth as i32);
        let enable_wrapping = typed_value(this, "enable_wrapping_detection", ConfigOptionType::CoBool)? == Some(1);
        let has_mixed_filament = this.option("filament_is_mixed").is_some() && has_any_mixed_filament(this.booleans("filament_is_mixed"));
        let by_object = |this: &DynamicPrintConfig| -> CfgResult<bool> {
            Ok(typed_value(this, "print_sequence", ConfigOptionType::CoEnum)?.ok_or_else(|| UnknownOptionException::with_key("print_sequence"))?
                == PrintSequence::ByObject as i32)
        };
        if !is_smooth_timelapse && !enable_wrapping && ((used_filaments == 1 && !has_mixed_filament) || (by_object(this)? && num_objects > 1)) {
            let ept_opt = created_value::<ConfigOptionBool>(this, "enable_prime_tower")?;
            if ept_opt.value {
                ept_opt.value = false;
                changed_keys.push("enable_prime_tower".to_string());
            }
        }

        if created_value::<ConfigOptionBool>(this, "enable_prime_tower")?.value {
            let islh_opt = created_value::<ConfigOptionBool>(this, "independent_support_layer_height")?;
            if islh_opt.value {
                islh_opt.value = false;
                changed_keys.push("independent_support_layer_height".to_string());
            }
        }
    }
    Ok(changed_keys)
}

/// PrintConfig.cpp:10565-10592 `size_t DynamicPrintConfig::get_parameter_size(const std::string& param_name, size_t extruder_nums)`
pub fn get_parameter_size(this: &DynamicPrintConfig, param_name: &str, extruder_nums: usize) -> usize {
    let length = |key: &str| if this.option(key).is_some() { this.strings(key).len() } else { 1 };
    if variants::PRINTER_OPTIONS_WITH_VARIANT_1.contains(param_name) {
        length("printer_extruder_variant")
    } else if variants::PRINTER_OPTIONS_WITH_VARIANT_2.contains(param_name) {
        length("printer_extruder_variant") * 2
    } else if variants::FILAMENT_OPTIONS_WITH_VARIANT.contains(param_name) {
        length("filament_extruder_variant")
    } else if variants::PRINT_OPTIONS_WITH_VARIANT.contains(param_name) {
        length("print_extruder_variant")
    } else {
        extruder_nums
    }
}

/// PrintConfig.cpp:10597-10634 `static void extend_extruder_variant(DynamicPrintConfig& config, const unsigned int num_extruders)`:
/// BBL printers have extruder variants pre-defined in system profiles, however for customized multi-extruder profile,
/// we need to set up these parameters automatically, otherwise per-extruder options won't work properly.
fn extend_extruder_variant(config: &mut DynamicPrintConfig, num_extruders: u32) -> CfgResult<()> {
    // 1. Make sure the `extruder_variant_list` is the same length as extruder cnt
    if !config.has("extruder_variant_list") {
        let variants = vec!["Direct Drive Standard".to_string(); num_extruders as usize];
        config.set_key_value("extruder_variant_list", Box::new(ConfigOptionStrings::from_values(variants)));
    }
    // Use the first option as the default value, so all extruders have the same variant
    let mut extruder_variant = config.strings("extruder_variant_list").to_vec();
    let first = extruder_variant.first().cloned().unwrap_or_default();
    extruder_variant.resize(num_extruders as usize, first);
    config.set_key_value("extruder_variant_list", Box::new(ConfigOptionStrings::from_values(extruder_variant.clone())));

    // 2. Update `printer_extruder_variant` and `printer_extruder_id` based on `extruder_variant_list`
    let (mut ids, mut names) = (Vec::new(), Vec::new());
    for (i, variant) in extruder_variant.iter().enumerate() {
        // `extruder_variant_list` specifies supported variant of each nozzle/extruder,
        // each item is a comma separated list of variants (extruder type + nozzle flow type) this extruder supported
        // `boost::split(.., token_compress_on)`: several commas in a row are one.
        let mut variants_list: Vec<&str> = Vec::new();
        for (n, part) in variant.split(',').enumerate() {
            if n > 0 && part.is_empty() && variants_list.last().is_some_and(|last| last.is_empty()) {
                continue;
            }
            variants_list.push(part);
        }
        let last = variants_list.len() - 1;
        for (n, part) in variants_list.iter().enumerate() {
            if part.is_empty() && n != 0 && n != last {
                continue;
            }
            ids.push(i as i32 + 1);
            names.push(part.to_string());
        }
    }
    config.set_key_value("printer_extruder_id", Box::new(ConfigOptionInts::from_values(ids)));
    config.set_key_value("printer_extruder_variant", Box::new(ConfigOptionStrings::from_values(names)));

    // 3. Size the machine limits to the rebuilt variants, padded with their first value like the other variant keys.
    // They are not extruder option keys, so the resize loop in set_num_extruders skips them.
    let defaults = config_def::static_print_config_defaults("FullPrintConfig");
    for key in variants::PRINTER_OPTIONS_WITH_VARIANT_2.iter() {
        let size = get_parameter_size(config, key, num_extruders as usize);
        if let Some(opt) = config.option_mut(key, false)?.and_then(|opt| opt.as_vector_base_mut()) {
            opt.resize(size, defaults.option(key))?;
        }
    }
    Ok(())
}

/// PrintConfig.cpp:10636-10653 `void DynamicPrintConfig::set_num_extruders(unsigned int num_extruders)`
pub fn set_num_extruders(this: &mut DynamicPrintConfig, num_extruders: u32) -> CfgResult<()> {
    extend_extruder_variant(this, num_extruders)?;

    let defaults = config_def::static_print_config_defaults("FullPrintConfig");
    for key in config_def::print_config_def().extruder_option_keys() {
        if key == "default_filament_profile" {
            // Don't resize this field, as it is presented to the user at the "Dependencies" page of the Printer profile and we don't want to
            // present empty fields there, if not defined by the system profile.
            continue;
        }
        let size = get_parameter_size(this, key, num_extruders as usize);
        if let Some(opt) = this.option_mut(key, false)?.and_then(|opt| opt.as_vector_base_mut()) {
            opt.resize(size, defaults.option(key))?;
        }
    }
    Ok(())
}

/// PrintConfig.cpp:10656-10676 `void DynamicPrintConfig::set_num_filaments(unsigned int num_filaments)`
pub fn set_num_filaments(this: &mut DynamicPrintConfig, num_filaments: u32) -> CfgResult<()> {
    let defaults = config_def::static_print_config_defaults("FullPrintConfig");
    for key in config_def::print_config_def().filament_option_keys() {
        // A variant-bearing key holds one value per (slot, variant): its length is the preset's
        // variant list, not the filament count.
        if key == "default_filament_profile" || variants::FILAMENT_OPTIONS_WITH_VARIANT.contains(key.as_str()) {
            continue;
        }
        if let Some(opt) = this.option_mut(key, false)?.and_then(|opt| opt.as_vector_base_mut()) {
            opt.resize(num_filaments as usize, defaults.option(key))?;
        }
    }
    Ok(())
}

/// PrintConfig.cpp:10678-10696 `std::map<std::string, std::string> DynamicPrintConfig::validate(bool under_cli)`
pub fn validate_dynamic_print_config(config: &DynamicPrintConfig, under_cli: bool) -> CfgResult<BTreeMap<String, String>> {
    // Full print config is initialized from the defaults.
    let printer_technology = match config.option("printer_technology") {
        None => PrinterTechnology::PtFFF,
        Some(opt) => <PrinterTechnology as ConfigEnum>::from_int(opt.get_int()?),
    };
    match printer_technology {
        // Verify this print options through the FullPrintConfig.
        PrinterTechnology::PtFFF => Ok(validate(&full_print_config_of(config)?, under_cli)),
        //FIXME no validation on SLA data?
        _ => Ok(BTreeMap::new()),
    }
}

/// Config.cpp:344-360 `bool ConfigOptionDef::is_value_valid(const double value, const int max_precision /*= 4*/) const`
fn is_value_valid(def: &ConfigOptionDef, value: f64) -> bool {
    // Special handling for the nil values
    // The nil value is a valid one only for nullable options
    if value.is_nan() {
        return def.nullable;
    }

    // Special handling of 0
    if def.min == 0.0 && value < 0.0 {
        return false;
    }

    let ep = 0.1_f64.powi(4);
    if is_approx(value, def.min, Some(ep)) || is_approx(value, def.max, Some(ep)) {
        return true;
    }

    def.min <= value && value <= def.max
}

/// PrintConfig.cpp:12415-12686 `std::map<std::string, std::string> validate(const FullPrintConfig &cfg, bool under_cli)`.
/// `cfg` holds the options of a FullPrintConfig; returns every invalid value by option key, the first finding of a
/// key kept (`std::map::emplace`).
fn validate(cfg: &DynamicPrintConfig, under_cli: bool) -> BTreeMap<String, String> {
    let mut error_message: BTreeMap<String, String> = BTreeMap::new();
    let def = config_def::print_config_def();
    let abs = |key: &str| -> f64 { cfg.get_abs_value(key).unwrap_or_else(|e| panic!("validate(): get_abs_value({key}): {e}")) };
    let int = |key: &str| -> i32 { validate_single::<i32>(cfg, key) };
    let float = |key: &str| -> f64 { validate_single::<f64>(cfg, key) };
    let invalid = L("invalid value ");
    let mut emplace = |key: &str, value: String| validate_emplace(&mut error_message, key, value);

    // --layer-height
    let layer_height = abs("layer_height");
    if layer_height <= 0.0 || (layer_height % crate::libslic3r::SCALING_FACTOR).abs() > 1e-4 {
        emplace("layer_height", invalid.clone() + &std_to_string_f64(layer_height));
    }

    // --first-layer-height
    if float("initial_layer_print_height") <= 0.0 {
        emplace("initial_layer_print_height", invalid.clone() + &std_to_string_f64(float("initial_layer_print_height")));
    }

    // --filament-diameter
    if validate_vector::<f64>(cfg, "filament_diameter").iter().any(|&fd| fd < 1.0) {
        emplace("filament_diameter", invalid.clone() + &validate_serialize(cfg, "filament_diameter"));
    }

    // --nozzle-diameter
    if validate_vector::<f64>(cfg, "nozzle_diameter").iter().any(|&nd| nd < 0.005) {
        emplace("nozzle_diameter", invalid.clone() + &validate_serialize(cfg, "nozzle_diameter"));
    }

    let collision_volumes_enabled = has_bed_exclude_volumes(cfg);
    let bed_exclude_volume_mode = cfg.int("bed_exclude_volume_mode");
    let printable_height = cfg.float("printable_height");
    if bed_exclude_volume_mode != BedExcludeVolumeMode::PerExtruder as i32
        && !cfg.string("bed_exclude_volumes").is_empty()
        && !is_valid_bed_exclude_volumes_string(cfg.string("bed_exclude_volumes"), printable_height)
    {
        emplace("bed_exclude_volumes", L("Invalid collision volume definition."));
    }
    if collision_volumes_enabled
        && bed_exclude_volume_mode == BedExcludeVolumeMode::ToolheadOffset as i32
        && cfg.points("extruder_offset").len() < cfg.floats("nozzle_diameter").len()
    {
        emplace("extruder_offset", L("A nozzle offset is required for every extruder when toolhead-relative collision volumes are enabled."));
    }
    if collision_volumes_enabled
        && bed_exclude_volume_mode == BedExcludeVolumeMode::PerExtruder as i32
        && cfg.strings("extruder_bed_exclude_volumes").iter().any(|entry| !is_valid_bed_exclude_volumes_string(entry, printable_height))
    {
        emplace("extruder_bed_exclude_volumes", L("Invalid per-extruder collision volume definition."));
    }

    // --perimeters, --solid-layers
    for key in ["wall_loops", "top_shell_layers", "bottom_shell_layers"] {
        if int(key) < 0 {
            emplace(key, invalid.clone() + &int(key).to_string());
        }
    }

    // gcfKlipper, gcfSmoothie, gcfRepRapSprinter, gcfRepRapFirmware, gcfMarlinLegacy, gcfMarlinFirmware, gcfMachinekit,
    // gcfRepetier, by their names (s_keys_map_GCodeFlavor, PrintConfig.cpp)
    let gcode_flavor = validate_serialize(cfg, "gcode_flavor");
    let use_firmware_retraction = validate_single::<bool>(cfg, "use_firmware_retraction");
    if use_firmware_retraction
        && !["klipper", "smoothie", "reprap", "reprapfirmware", "marlin", "marlin2", "machinekit", "repetier"].contains(&gcode_flavor.as_str())
    {
        emplace(
            "use_firmware_retraction",
            "--use-firmware-retraction is only supported by Klipper, Marlin, Smoothie, RepRapFirmware, Repetier and Machinekit firmware".to_string(),
        );
    }
    if use_firmware_retraction && validate_vector::<u8>(cfg, "wipe").iter().any(|&wipe| wipe != 0) {
        emplace("use_firmware_retraction", "--use-firmware-retraction is not compatible with --wipe".to_string());
    }

    // --gcode-flavor, --fill-pattern, --top-fill-pattern, --bottom-fill-pattern, --soild-fill-pattern
    for key in ["gcode_flavor", "sparse_infill_pattern", "top_surface_pattern", "bottom_surface_pattern", "internal_solid_infill_pattern"] {
        let value = validate_serialize(cfg, key);
        if !def.get(key).is_some_and(|d| d.has_enum_value(&value)) {
            emplace(key, invalid.clone() + &value);
        }
    }

    // --skirt-height
    if int("skirt_height") < 0 {
        emplace("skirt_height", invalid.clone() + &int("skirt_height").to_string());
    }

    // --bridge-flow-ratio, --internal-bridge-flow-ratio, extruder clearance
    for key in [
        "bridge_flow",
        "internal_bridge_flow",
        "extruder_clearance_radius",
        "extruder_clearance_height_to_rod",
        "extruder_clearance_height_to_lid",
        "nozzle_height",
    ] {
        if float(key) <= 0.0 {
            emplace(key, invalid.clone() + &std_to_string_f64(float(key)));
        }
    }

    // --extrusion-multiplier
    if validate_vector::<f64>(cfg, "filament_flow_ratio").iter().any(|&em| em <= 0.0) {
        emplace("filament_flow_ratio", invalid.clone() + &validate_serialize(cfg, "filament_flow_ratio"));
    }

    // --spiral-vase
    //for non-cli case, we will popup dialog for spiral mode correction
    if validate_single::<bool>(cfg, "spiral_mode") && under_cli {
        let vase = L("Invalid value when spiral vase mode is enabled: ");
        if int("wall_loops") != 1 {
            emplace("wall_loops", vase.clone() + &int("wall_loops").to_string());
        }
        if float("sparse_infill_density") > 0.0 {
            emplace("sparse_infill_density", vase.clone() + &std_to_string_f64(float("sparse_infill_density")));
        }
        if int("top_shell_layers") > 0 {
            emplace("top_shell_layers", vase.clone() + &int("top_shell_layers").to_string());
        }
        if validate_single::<bool>(cfg, "enable_support") {
            emplace("enable_support", vase.clone() + "1");
        }
        if int("enforce_support_layers") > 0 {
            emplace("enforce_support_layers", vase + &int("enforce_support_layers").to_string());
        }
    }

    // extrusion widths
    {
        let nozzle_diameters = validate_vector::<f64>(cfg, "nozzle_diameter");
        let max_nozzle_diameter = nozzle_diameters.iter().fold(0.0, |a: f64, &b| if a < b { b } else { a });
        let min_nozzle_diameter = nozzle_diameters.iter().fold(f64::MAX, |a: f64, &b| if b < a { b } else { a });
        for key in [
            "outer_wall_line_width",
            "inner_wall_line_width",
            "sparse_infill_line_width",
            "internal_solid_infill_line_width",
            "bridge_line_width",
            "top_surface_line_width",
            "support_line_width",
            "initial_layer_line_width",
            "skin_infill_line_width",
            "skeleton_infill_line_width",
        ] {
            let abs_width = cfg.get_abs_value_over(key, max_nozzle_diameter).unwrap_or_else(|e| panic!("validate(): get_abs_value({key}): {e}"));
            let is_bridge = key == "bridge_line_width";
            let allowed_max = if is_bridge { min_nozzle_diameter } else { MAX_LINE_WIDTH_MULTIPLIER as f64 * max_nozzle_diameter };
            if abs_width > allowed_max {
                let text = if is_bridge { L("Bridge line width must not exceed nozzle diameter: ") } else { L("too large line width ") };
                emplace(key, text + &std_to_string_f64(abs_width));
            }
        }
    }

    // Out of range validation of numeric values.
    for opt_key in cfg.keys() {
        let opt = cfg.option(&opt_key).expect("validate(): opt != nullptr");
        let optdef = def.get(&opt_key).expect("validate(): optdef != nullptr");
        let outside = |v: f64| !is_value_valid(optdef, v);
        let out_of_range = match opt.r#type() {
            ConfigOptionType::CoFloat | ConfigOptionType::CoPercent | ConfigOptionType::CoFloatOrPercent => {
                opt.single_value_any().and_then(|a| a.downcast_ref::<f64>()).is_some_and(|&v| outside(v))
            }
            ConfigOptionType::CoFloats | ConfigOptionType::CoPercents => {
                opt.vector_values_any().and_then(|a| a.downcast_ref::<Vec<f64>>()).is_some_and(|v| v.iter().any(|&v| outside(v)))
            }
            ConfigOptionType::CoInt => opt.single_value_any().and_then(|a| a.downcast_ref::<i32>()).is_some_and(|&v| outside(v as f64)),
            ConfigOptionType::CoInts => {
                opt.vector_values_any().and_then(|a| a.downcast_ref::<Vec<i32>>()).is_some_and(|v| v.iter().any(|&v| outside(v as f64)))
            }
            _ => false,
        };
        if out_of_range {
            // `Slic3r::format("%1% not in range [%2%, %3%]", ..)`: the limits are floats.
            emplace(
                &opt_key,
                format!("{} not in range [{}, {}]", opt.serialize().unwrap_or_default(), ostream_double(optdef.min), ostream_double(optdef.max)),
            );
        }
    }

    // Mixed-color parameter validation.
    for (key, message) in validate_mixed_filament_params(
        cfg.booleans("filament_is_mixed"),
        cfg.strings("filament_mixed_components"),
        cfg.strings("filament_mixed_sublayer_ratios"),
        cfg.booleans("filament_mixed_gradient"),
        cfg.strings("filament_mixed_gradient_range"),
        cfg.strings("filament_mixed_gradient_curve"),
    ) {
        emplace(&key, message);
    }

    // The configuration is valid.
    error_message
}

/// PrintConfig.cpp:11394-11402 `void set_variant_override(ConfigOptionVectorBase &target, const ConfigOptionVectorBase
/// &source, const std::vector<int> &variant_index, int stride)`
pub fn set_variant_override(target: &mut dyn ConfigOption, source: &dyn ConfigOption, variant_index: &[i32], stride: i32) -> CfgResult<()> {
    // A single-value object or region override applies to every nozzle variant.
    let mut indices = variant_index.to_vec();
    let values = source.as_vector_base().expect("an option with a value for each variant");
    if values.size() == 1 && !values.is_nil_at(0) {
        indices.fill(0);
    }
    target.as_vector_base_mut().expect("an option with a value for each variant").set_to_index(source, &mut indices, stride)
}

/// Whether the engine's `Print::is_BBL_printer()` is set for this configuration. OrcaSlicer's applications tell it from the
/// vendor of the printer's preset; the command line from the name of the printer (cli_plate_print.cpp:232).
pub fn is_bbl_printer(config: &DynamicPrintConfig) -> bool {
    config.string("printer_model").starts_with("Bambu Lab")
}

/// PrintConfig.cpp:140-146 `size_t get_extruder_index(const GCodeConfig& config, unsigned int filament_id)`
pub fn get_extruder_index(config: &DynamicPrintConfig, filament_id: u32) -> usize {
    match config.ints("filament_map").get(filament_id as usize) {
        Some(&extruder) => (extruder - 1) as usize,
        None => 0,
    }
}

/// PrintConfig.cpp:148-156 `double nozzle_diameter_for_filament(const PrintConfig& config, int filament_id, bool
/// is_bbl_printer)`
pub fn nozzle_diameter_for_filament(config: &DynamicPrintConfig, filament_id: i32, is_bbl_printer: bool) -> f64 {
    let mut extruder = filament_id;
    let filament_map = config.ints("filament_map");
    if is_bbl_printer && config.floats("nozzle_diameter").len() > 1 && filament_id >= 1 && ((filament_id - 1) as usize) < filament_map.len() {
        extruder = filament_map[(filament_id - 1) as usize];
    }
    // `ConfigOptionVector::get_at(size_t)`: a number the vector does not have gives the first value.
    config.float_at("nozzle_diameter", (extruder - 1) as usize)
}

/// PrintConfig.hpp `enum LongRectrationLevel`: `EnableFilament`
const LONG_RETRACTION_ENABLE_FILAMENT: i32 = 2;

/// PrintConfig.cpp:12358-12390 `void compute_filament_override_value(const std::string& opt_key, const ConfigOption
/// *opt_old_machine, const ConfigOption *opt_new_machine, const ConfigOption *opt_new_filament, const DynamicPrintConfig&
/// new_full_config, t_config_option_keys& diff_keys, DynamicPrintConfig& filament_overrides, std::vector<int>&
/// f_map_indices)`
///
/// For "retraction_distances_when_cut" the C++ pushes the nil values into `opt_long_retraction_default`, the option of
/// the other branch, and then reads the still empty `opt_retraction_distance_default`: the empty option is read here too.
#[allow(clippy::too_many_arguments)]
pub fn compute_filament_override_value(
    opt_key: &str,
    opt_old_machine: &dyn ConfigOption,
    opt_new_machine: &dyn ConfigOption,
    opt_new_filament: &dyn ConfigOption,
    new_full_config: &DynamicPrintConfig,
    diff_keys: &mut Vec<String>,
    filament_overrides: &mut DynamicPrintConfig,
    f_map_indices: &mut Vec<i32>,
) -> CfgResult<()> {
    use libslic3r::config::{ConfigOptionBoolsNullable, ConfigOptionFloatsNullable};
    let mut opt_new_filament = opt_new_filament;
    let left_to_the_printer = new_full_config.int("enable_long_retraction_when_cut") != LONG_RETRACTION_ENABLE_FILAMENT;

    // ugly code, for these params, we should ignore the value in filament params
    let mut opt_long_retraction_default = ConfigOptionBoolsNullable::new();
    if opt_key == "long_retractions_when_cut" && left_to_the_printer {
        let ptr = opt_new_filament.as_any().downcast_ref::<ConfigOptionBoolsNullable>().expect("dynamic_cast<const ConfigOptionBoolsNullable*>");
        for _idx in 0..ptr.values.len() {
            opt_long_retraction_default.values.push(ConfigOptionBoolsNullable::nil_value());
        }
        opt_new_filament = &opt_long_retraction_default;
    }

    let opt_retraction_distance_default = ConfigOptionFloatsNullable::new();
    if opt_key == "retraction_distances_when_cut" && left_to_the_printer {
        opt_new_filament = &opt_retraction_distance_default;
    }

    let mut opt_copy = ConfigOption::clone(opt_new_machine);
    opt_copy.apply_override(opt_new_filament, f_map_indices)?;
    let changed = opt_old_machine.operator_ne(&*opt_copy)?;

    if changed {
        diff_keys.push(opt_key.to_string());
        filament_overrides.set_key_value(opt_key, opt_copy);
    }
    Ok(())
}

/// PrintConfig.hpp:680-692 `static std::set<NozzleVolumeType> get_valid_nozzle_volume_type()`
pub fn get_valid_nozzle_volume_type() -> std::collections::BTreeSet<i32> {
    use enums::NozzleVolumeType;
    let mut r#type = std::collections::BTreeSet::new();
    for i in 0..=NVT_MAX_NOZZLE_VOLUME_TYPE {
        // Hybrid is not a physical nozzle variant: presets never define it, so it must not
        // produce a variant string.
        if i == NozzleVolumeType::NvtHybrid as i32 {
            continue;
        }
        // Skip the reserved gap between nvtTPUHighFlow (3) and nvtE3DHighFlow (5).
        if i > NozzleVolumeType::NvtTPUHighFlow as i32 && i < NozzleVolumeType::NvtE3DHighFlow as i32 {
            continue;
        }
        r#type.insert(i);
    }
    r#type
}

/// PrintConfig.hpp:619-631 `nvtMaxNozzleVolumeType = nvtExtraHighFlow`
pub const NVT_MAX_NOZZLE_VOLUME_TYPE: i32 = enums::NozzleVolumeType::NvtExtraHighFlow as i32;

/// PrintConfig.hpp `etDirectDrive`
pub const ET_DIRECT_DRIVE: i32 = 0;

/// PrintConfig.hpp `etMaxExtruderType = etBowden`
pub const ET_MAX_EXTRUDER_TYPE: i32 = 1;

/// PrintConfig.cpp:777-796 `std::string get_extruder_variant_string(ExtruderType extruder_type, NozzleVolumeType
/// nozzle_volume_type)`
pub fn get_extruder_variant_string(extruder_type: i32, nozzle_volume_type: i32) -> String {
    use libslic3r::config::ConfigEnum;
    let mut variant_string = String::new();

    if extruder_type > ET_MAX_EXTRUDER_TYPE {
        return variant_string;
    }
    let nozzle_volume_types = get_valid_nozzle_volume_type();
    if !nozzle_volume_types.contains(&nozzle_volume_type) {
        return variant_string;
    }
    variant_string = libslic3r::print_config::enums::ExtruderType::get_enum_names()[extruder_type as usize].clone();
    variant_string += " ";
    variant_string += &enums::NozzleVolumeType::get_enum_names()[nozzle_volume_type as usize];
    variant_string
}

/// PrintConfig.cpp:926-949 `NozzleVolumeType convert_to_nvt_type(const std::string &variant_str)`
pub fn convert_to_nvt_type(variant_str: &str) -> i32 {
    use libslic3r::config::ConfigEnum;
    let is_blank = |c: char| matches!(c, ' ' | '\t' | '\r' | '\n');
    for ext_type in libslic3r::print_config::enums::ExtruderType::get_enum_names() {
        if !variant_str.contains(ext_type.as_str()) {
            continue;
        }
        let result = variant_str.replacen(ext_type.as_str(), "", 1);
        if let Some(&volume_type) = enums::s_keys_map_NozzleVolumeType.get(result.trim_matches(is_blank)) {
            return volume_type;
        }
    }
    enums::NozzleVolumeType::NvtHybrid as i32
}

/// PrintConfig.cpp:940-973 `std::vector<std::map<NozzleVolumeType, int>> get_extruder_nozzle_stats(const
/// std::vector<std::string> &strs)`. Parses the extruder_nozzle_stats option: one "|"-separated token list per extruder,
/// each token "<volume_type_name>#<count>". Empty string => no per-type stats for that extruder.
pub fn get_extruder_nozzle_stats(strs: &[String]) -> Vec<BTreeMap<i32, i32>> {
    let mut extruder_nozzle_counts = Vec::new();
    for str in strs {
        let mut nozzle_count_map = BTreeMap::new();
        if str.is_empty() {
            extruder_nozzle_counts.push(nozzle_count_map);
            continue;
        }
        for nozzle_info in str.split('|') {
            let attr: Vec<&str> = nozzle_info.split('#').collect();
            // Guard against malformed device/project data: skip tokens without a "<type>#<count>"
            // shape or with an unknown volume-type key instead of throwing (.at) or reading attr[1]
            // out of bounds. Corrupt tokens are dropped and logged; the rest still parse.
            if attr.len() < 2 {
                continue;
            }
            let Some(&volume_type) = enums::s_keys_map_NozzleVolumeType.get(attr[0]) else { continue };
            let nozzle_count = libslic3r_snapmaker::c_str::atoi(attr[1]);
            nozzle_count_map.insert(volume_type, nozzle_count);
        }
        extruder_nozzle_counts.push(nozzle_count_map);
    }
    extruder_nozzle_counts
}

/// PrintConfig.cpp:97-124 `const std::vector<std::string> filament_extruder_override_keys`
const FILAMENT_EXTRUDER_OVERRIDE_KEYS: [&str; 19] = [
    "filament_retraction_length", "filament_z_hop", "filament_z_hop_types", "filament_retract_lift_above", "filament_retract_lift_below",
    "filament_retract_lift_enforce", "filament_retraction_speed", "filament_deretraction_speed", "filament_retract_restart_extra",
    "filament_retraction_minimum_travel", "filament_retract_length_toolchange", "filament_retract_restart_extra_toolchange",
    "filament_wipe_distance", "filament_retract_when_changing_layer", "filament_wipe", "filament_retract_before_wipe",
    "filament_retract_after_wipe", "filament_long_retractions_when_cut", "filament_retraction_distances_when_cut",
];

/// PrintConfig.cpp:130-138 `bool is_filament_extruder_override_key(const std::string &opt_key)`
pub fn is_filament_extruder_override_key(opt_key: &str) -> bool {
    const ELSEWHERE: [&str; 5] =
        ["filament_retract_length_nc", "filament_ironing_flow", "filament_ironing_spacing", "filament_ironing_inset", "filament_ironing_speed"];
    FILAMENT_EXTRUDER_OVERRIDE_KEYS.contains(&opt_key) || ELSEWHERE.contains(&opt_key)
}

/// PrintConfig.cpp:11502-11515 `void resize_mixed_filament_metadata(DynamicPrintConfig &config, size_t old_slot_count, size_t new_slot_count)`
pub fn resize_mixed_filament_metadata(config: &mut DynamicPrintConfig, old_slot_count: usize, new_slot_count: usize) -> CfgResult<()> {
    for key in [
        "filament_is_mixed", "filament_mixed_components", "filament_mixed_sublayer_ratios", "filament_mixed_gradient",
        "filament_mixed_gradient_range", "filament_mixed_gradient_curve", "filament_mixed_gradient_per_part",
    ] {
        let opt = created(config, key)?.as_any_mut();
        if let Some(opt) = opt.downcast_mut::<ConfigOptionBools>() {
            opt.values.truncate(old_slot_count);
            opt.values.resize(new_slot_count, 0);
        } else if let Some(opt) = opt.downcast_mut::<ConfigOptionStrings>() {
            opt.values.truncate(old_slot_count);
            opt.values.resize(new_slot_count, String::new());
        }
    }
    Ok(())
}

/// PrintConfig.cpp:10802-10807 `bool DynamicPrintConfig::has_multi_variant_filament() const`
pub fn has_multi_variant_filament(this: &DynamicPrintConfig) -> bool {
    let variants = this.option("filament_extruder_variant").and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionStrings>());
    let diameters = this.option("filament_diameter").and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionFloats>());
    matches!((variants, diameters), (Some(variants), Some(diameters)) if variants.values.len() > diameters.values.len())
}

/// `boost::split(variants_list, variant, boost::is_any_of(","), boost::token_compress_on)`
fn split_compress(variant: &str) -> Vec<String> {
    let mut variants_list = vec![String::new()];
    let mut last_was_separator = false;
    for c in variant.chars() {
        if c == ',' {
            if !last_was_separator {
                variants_list.push(String::new());
            }
            last_was_separator = true;
        } else {
            variants_list.last_mut().expect("one token at least").push(c);
            last_was_separator = false;
        }
    }
    variants_list
}

/// PrintConfig.cpp:157-169 `ConfigOptionInts effective_physical_extruder_map(const ConfigOptionInts* explicit_pem, int nozzle_count)`
pub fn effective_physical_extruder_map(config: &DynamicPrintConfig, nozzle_count: i32) -> Vec<i32> {
    // One entry per logical extruder, so a profile has authored a map only when its length
    // matches. The single-element PrintConfig default does not, and is replaced rather than
    // treated as a one-extruder machine.
    let explicit_pem = config.option("physical_extruder_map").map(|_| config.ints("physical_extruder_map"));
    match explicit_pem {
        Some(map) if nozzle_count > 0 && map.len() == nozzle_count as usize => map.to_vec(),
        _ => (0..nozzle_count.max(1)).collect(),
    }
}

/// PrintConfig.cpp:10809-10830 `bool DynamicPrintConfig::support_different_extruders(int& extruder_count) const`
pub fn support_different_extruders(this: &DynamicPrintConfig, extruder_count: &mut i32) -> bool {
    let mut variant_set = std::collections::BTreeSet::new();

    if let Some(nozzle_diameters_opt) = this.option("nozzle_diameter").and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionFloats>()) {
        let size = nozzle_diameters_opt.values.len();
        *extruder_count = size as i32;
        if let Some(extruder_variant_opt) = this.option("extruder_variant_list").and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionStrings>()) {
            for index in 0..size {
                let variant = extruder_variant_opt.get_at(index);
                variant_set.extend(split_compress(&variant));
            }
        }
    }

    variant_set.len() > 1
}

/// PrintConfig.cpp:10832-10886 `int DynamicPrintConfig::get_index_for_extruder(int extruder_or_filament_id, std::string
/// id_name, ExtruderType extruder_type, NozzleVolumeType nozzle_volume_type, std::string variant_name, unsigned int stride)
/// const`
pub fn get_index_for_extruder(
    this: &DynamicPrintConfig,
    extruder_or_filament_id: i32,
    id_name: &str,
    extruder_type: i32,
    nozzle_volume_type: i32,
    variant_name: &str,
    stride: u32,
) -> i32 {
    let mut ret = -1;
    let mut nozzle_volume_type = nozzle_volume_type;

    let variant_opt = this.option(variant_name).and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionStrings>());
    let id_opt = if id_name.is_empty() { None } else { this.option(id_name).and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionInts>()) };
    let extruder_variant_list_opt = this.option("extruder_variant_list").and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionStrings>());
    let generated_extruder_id = |target_index: i32| -> i32 {
        let Some(extruder_variant_list_opt) = extruder_variant_list_opt else { return 0 };

        let mut variant_index = 0;
        for extruder_index in 0..extruder_variant_list_opt.values.len() {
            for variant in split_compress(&extruder_variant_list_opt.get_at(extruder_index)) {
                let variant = variant.trim_matches(|c: char| c.is_ascii_whitespace() || c == '\x0b');
                if variant.is_empty() {
                    continue;
                }
                if variant_index == target_index {
                    return extruder_index as i32 + 1;
                }
                variant_index += 1;
            }
        }
        0
    };

    if let Some(variant_opt) = variant_opt {
        let v_size = variant_opt.values.len();
        let has_complete_id_map = id_opt.is_some_and(|id_opt| id_opt.values.len() >= v_size);
        // nvtHybrid not supported in presets, switch to nvtStandard to match the preset values
        if nozzle_volume_type == enums::NozzleVolumeType::NvtHybrid as i32 {
            nozzle_volume_type = enums::NozzleVolumeType::NvtStandard as i32;
        }
        let extruder_variant = get_extruder_variant_string(extruder_type, nozzle_volume_type);
        for index in 0..v_size {
            let variant = variant_opt.get_at(index);
            if extruder_variant == *variant {
                if let Some(id_opt) = id_opt {
                    let id = if has_complete_id_map { *id_opt.get_at(index) } else { generated_extruder_id(index as i32) };
                    if id == extruder_or_filament_id {
                        ret = (index as u32 * stride) as i32;
                        break;
                    }
                } else {
                    ret = (index as u32 * stride) as i32;
                    break;
                }
            }
        }
    }
    ret
}

/// PrintConfig.cpp:11577-11594 `int DynamicPrintConfig::get_extruder_nozzle_volume_count(int extruder_count,
/// std::vector<std::vector<NozzleVolumeType>>& nozzle_volume_types) const`
pub fn get_extruder_nozzle_volume_count(this: &DynamicPrintConfig, extruder_count: i32, nozzle_volume_types: &mut Vec<Vec<i32>>) -> i32 {
    let mut count = extruder_count;
    let opt_extruder_nozzle_stats = this.option("extruder_nozzle_stats").and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionStrings>());
    nozzle_volume_types.resize(extruder_count as usize, Vec::new());
    if let Some(opt_extruder_nozzle_stats) = opt_extruder_nozzle_stats.filter(|opt| opt.values.len() as i32 == extruder_count) {
        let extruder_nozzle_counts = get_extruder_nozzle_stats(&opt_extruder_nozzle_stats.values);
        count = 0;
        for i in 0..extruder_count as usize {
            count += extruder_nozzle_counts[i].len() as i32;
            // std::map iteration order gives the canonical slot order: ascending NozzleVolumeType
            for &volume_type in extruder_nozzle_counts[i].keys() {
                nozzle_volume_types[i].push(volume_type);
            }
        }
    }
    count
}
