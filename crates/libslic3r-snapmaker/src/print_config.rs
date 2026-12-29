//! Snapmaker Orca's `PrintConfig.cpp` and `PrintConfig.hpp` where they are not Bambu Studio's.

pub mod bed_exclude;
pub mod classes;
pub mod enums;
pub mod flow_variant;
pub mod options;
pub mod slicing_states;

use crate::config_access::ConfigAccess;
use crate::gcode::thumbnails::{get_error_string, make_and_check_thumbnail_list};
use crate::libslic3r::MAX_LINE_WIDTH_MULTIPLIER;
use libslic3r::config::{
    ostream_double, BadOptionTypeException, BadOptionValueException, CfgResult, ConfigBase, ConfigEnum, ConfigOption, ConfigOptionBool, ConfigOptionDef, ConfigOptionEnum,
    ConfigOptionFloat, ConfigOptionInt, ConfigOptionPercent, ConfigOptionResolver, ConfigOptionString, ConfigOptionType, PrinterTechnology,
    UnknownOptionException,
};
use libslic3r::libslic3r::is_approx;
use libslic3r::print_config::enums::{PrintSequence, TimelapseType};
use libslic3r::print_config::config_def::{
    self, full_print_config_of, std_to_string_f64, validate_emplace, validate_serialize, validate_single, validate_vector, DynamicPrintConfig, PrintConfigDef, StaticPrintConfigClass, L,
};
use libslic3r::print_config::{replace_string, split_string_and_remove_duplicate_element};
use std::collections::BTreeMap;

/// Makes Bambu Studio's table of settings this engine's.
pub fn print_config_def(this: &mut PrintConfigDef) {
    for key in options::GONE {
        this.options.remove(key);
    }
    options::changed(this);
    options::added(this);
    let new_pin = crate::pin_e8f1aa0!("CONFIG");
    if !new_pin {
        options_of_pin_bac6fd5(this);
    }
    // Config.hpp:1939-1940: an option without limits has `min = INT_MIN` and `max = INT_MAX` here,
    // the limits of a double in Bambu Studio.
    for def in this.options.values_mut() {
        if def.min == ConfigOptionDef::MIN_DEFAULT {
            def.min = i32::MIN as f64;
        }
        if def.max == ConfigOptionDef::MAX_DEFAULT {
            def.max = i32::MAX as f64;
        }
    }
    let order: Vec<&str> = options::ORDER.iter().copied().filter(|key| new_pin || !ADDED_BY_PIN_E8F1AA0.contains(key)).collect();
    this.set_serialization_order(&order);
    this.set_option_key_lists(
        &options::EXTRUDER_OPTION_KEYS,
        &options::EXTRUDER_RETRACT_KEYS,
        &options::FILAMENT_OPTION_KEYS,
        &options::FILAMENT_RETRACT_KEYS,
    );
}

/// The options 2.4.2 has and 2.4.1 has not, PrintConfig.cpp:1080, 1365, 1557, 1572, 2786, 3600 and 5428.
const ADDED_BY_PIN_E8F1AA0: [&str; 7] = [
    "overhang_threshold_participating_cooling",
    "overhang_totally_speed",
    "cooling_slowdown_logic",
    "cooling_perimeter_transition_distance",
    "travel_short_distance_acceleration",
    "external_infill_margin",
    "enable_overlap_area_carving",
];

/// Makes the table of 2.4.2 that of 2.4.1 (PrintConfig.cpp of pin bac6fd5: 1279-1318, 1738, 4516).
fn options_of_pin_bac6fd5(this: &mut PrintConfigDef) {
    for key in ADDED_BY_PIN_E8F1AA0 {
        this.options.remove(key);
    }
    for (key, label) in [
        ("overhang_1_4_speed", "(10%, 25%)"),
        ("overhang_2_4_speed", "[25%, 50%)"),
        ("overhang_3_4_speed", "[50%, 75%)"),
        ("overhang_4_4_speed", "[75%, 100%)"),
    ] {
        let def = this.options.get_mut(key).expect(key);
        def.label = label.to_string();
        def.full_label = label.to_string();
    }
    let def = this.options.get_mut("internal_solid_infill_pattern").expect("internal_solid_infill_pattern");
    def.set_default_value(Box::new(ConfigOptionEnum::<enums::InfillPattern>::with_value(enums::InfillPattern::IpMonotonic)));
    let def = this.options.get_mut("dithering_local_z_direct_multicolor").expect("dithering_local_z_direct_multicolor");
    def.set_default_value(Box::new(ConfigOptionBool::with_value(false)));
}

/// PrintConfig.hpp: the static configuration classes, without the members 2.4.2 added where its gate is off.
pub fn static_print_config_classes() -> &'static [StaticPrintConfigClass] {
    if crate::pin_e8f1aa0!("CONFIG") {
        return classes::STATIC_PRINT_CONFIG_CLASSES;
    }
    static CLASSES: std::sync::OnceLock<Vec<StaticPrintConfigClass>> = std::sync::OnceLock::new();
    CLASSES.get_or_init(|| {
        classes::STATIC_PRINT_CONFIG_CLASSES
            .iter()
            .map(|&(name, parents, members)| {
                let members: Vec<_> = members.iter().copied().filter(|(_, key)| !ADDED_BY_PIN_E8F1AA0.contains(key)).collect();
                (name, parents, &*Box::leak(members.into_boxed_slice()))
            })
            .collect()
    })
}

/// PrintConfig.cpp:7722-7884 `void PrintConfigDef::handle_legacy(t_config_option_key &opt_key, std::string &value)`:
/// verify whether the opt_key has not been obsoleted or renamed. Both opt_key and value may be modified; an
/// opt_key that is no more valid in this version is cleared.
pub fn handle_legacy(opt_key: &mut String, value: &mut String) {
    fn set(text: &mut String, to: &str) {
        text.clear();
        text.push_str(to);
    }
    let renamed = match opt_key.as_str() {
        //BBS: handle legacy options
        "enable_wipe_tower" => Some("enable_prime_tower"),
        "wipe_tower_width" => Some("prime_tower_width"),
        "wiping_volume" => Some("prime_volume"),
        "wipe_tower_brim_width" => Some("prime_tower_brim_width"),
        "tool_change_gcode" => Some("change_filament_gcode"),
        "bridge_fan_speed" => Some("overhang_fan_speed"),
        "infill_extruder" => Some("sparse_infill_filament"),
        "solid_infill_extruder" => Some("solid_infill_filament"),
        "perimeter_extruder" => Some("wall_filament"),
        "wipe_tower_extruder" => Some("wipe_tower_filament"),
        "support_material_extruder" => Some("support_filament"),
        "support_material_interface_extruder" => Some("support_interface_filament"),
        "support_material_angle" => Some("support_angle"),
        "support_material_enforce_layers" => Some("enforce_support_layers"),
        //BBS: this is old profile in which value is expressed as percentage.
        //But now these key-value must be absolute value.
        //Reset to default value by erasing these key to avoid parsing error.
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
            // old file "0" is None, "2" is Traditional
            // new file "0" is Traditional, erase "2"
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
        _ => None,
    };
    if let Some(to) = renamed {
        set(opt_key, to);
    }

    // Ignore the following obsolete configuration keys:
    if IGNORED_KEYS.contains(&opt_key.as_str()) || !config_def::print_config_def().has(opt_key) {
        opt_key.clear();
    }
}

/// PrintConfig.cpp:7851-7870 `ignore`
const IGNORED_KEYS: [&str; 43] = [
    "acceleration", "scale", "rotate", "duplicate", "duplicate_grid", "bed_size", "print_center", "g0",
    "wipe_tower_per_color_wipe", "support_sharp_tails", "support_remove_small_overhangs", "support_with_sheath",
    "tree_support_collision_resolution", "tree_support_with_infill", "max_volumetric_speed", "max_print_speed",
    "support_closing_radius", "remove_freq_sweep", "remove_bed_leveling", "remove_extrusion_calibration",
    "support_transition_line_width", "bed_temperature", "bed_temperature_initial_layer", "can_switch_nozzle_type",
    "can_add_auxiliary_fan", "extra_flush_volume", "spaghetti_detector", "adaptive_layer_height", "z_hop_type",
    "z_lift_type", "bed_temperature_difference", "long_retraction_when_cut", "retraction_distance_when_cut",
    "extruder_type", "internal_bridge_support_thickness", "extruder_clearance_max_radius", "top_area_threshold",
    "reduce_wall_solid_infill", "filament_load_time", "filament_unload_time", "smooth_coefficient",
    "overhang_totally_speed", "silent_mode",
];

/// PrintConfig.cpp:7886-7938 `void PrintConfigDef::handle_legacy_composite(DynamicPrintConfig &config)`: called after a
/// config is loaded as a whole, to perform composite conversions, for example merging multiple keys into one key. Single
/// options are converted in [`handle_legacy`].
pub fn handle_legacy_composite(config: &mut DynamicPrintConfig) -> CfgResult<()> {
    if config.has("thumbnails") {
        let mut extention = String::new();
        if let Some(thumbnails_format) = config.option("thumbnails_format") {
            if let Some(opt) = config.def().and_then(|def| def.get("thumbnails_format")) {
                extention = opt.enum_values[thumbnails_format.get_int()? as usize].clone();
            }
        }

        let mut thumbnails_str = config.opt_string("thumbnails").clone();
        let (thumbnails_list, errors) = make_and_check_thumbnail_list(&thumbnails_str, &extention);

        if !errors.is_empty() {
            let mut error_str = format!("\nInvalid value provided for parameter thumbnails: {thumbnails_str}");
            error_str += &get_error_string(&errors);
            return Err(BadOptionValueException::with_message(error_str));
        }

        if !thumbnails_list.is_empty() {
            let extentions = <enums::GCodeThumbnailsFormat as ConfigEnum>::get_enum_names();
            thumbnails_str.clear();
            for (ext, size) in &thumbnails_list {
                thumbnails_str += &format!("{}x{}/{}, ", ostream_double(size[0]), ostream_double(size[1]), extentions[ext.to_int() as usize]);
            }
            thumbnails_str.truncate(thumbnails_str.len() - 2);

            config.set_key_value("thumbnails", Box::new(ConfigOptionString::with_value(thumbnails_str)));
        }
    }

    if config.has("wiping_volumes_matrix") && !config.has("wiping_volumes_use_custom_matrix") {
        // This is apparently some pre-2.7.3 config, where the wiping_volumes_matrix was always used.
        // The 2.7.3 introduced an option to use defaults derived from config. In case the matrix
        // contains only default values, switch it to default behaviour. The default values
        // were zeros on the diagonal and 140 otherwise.
        let matrix = config.floats("wiping_volumes_matrix").to_vec();
        let num_of_extruders = ((matrix.len() as f64).sqrt() + 0.5) as i32;
        let mut i = -1;
        let mut custom = false;
        for (j, &volume) in matrix.iter().enumerate() {
            let j = j as i32;
            if j % num_of_extruders == 0 {
                i += 1;
            }
            if i != j % num_of_extruders && !is_approx(volume, 140.0, None) {
                custom = true;
                break;
            }
        }
        config.set_key_value("wiping_volumes_use_custom_matrix", Box::new(ConfigOptionBool::with_value(custom)));
    }
    Ok(())
}

/// The first block of `normalize_fdm` and `normalize_fdm_1`: the filament of an object or a part, as that of its walls and its
/// infill.
fn normalize_extruder(this: &mut DynamicPrintConfig) -> CfgResult<()> {
    let Some(extruder) = this.option("extruder") else { return Ok(()) };
    let extruder = extruder.get_int()?;
    this.erase("extruder");
    if extruder != 0 {
        // Don't propagate the current extruder to support.
        // For non-soluble supports, the default "0" extruder means to use the active extruder,
        // for soluble supports one certainly does not want to set the extruder to non-soluble.
        for key in ["sparse_infill_filament", "wall_filament"] {
            if !this.has(key) {
                created(this, key)?.set_int(extruder)?;
            }
        }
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

/// The blocks of `normalize_fdm` and `normalize_fdm_1` that follow that of `extruder` (and of `wipe_tower_filament`).
fn normalize_infill_spiral_resolution(this: &mut DynamicPrintConfig) -> CfgResult<()> {
    if !this.has("solid_infill_filament") {
        if let Some(sparse) = this.option("sparse_infill_filament") {
            let sparse = sparse.get_int()?;
            created(this, "solid_infill_filament")?.set_int(sparse)?;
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

/// The last block of `normalize_fdm`, which is `normalize_fdm_2`: no prime tower where it has nothing to do, no independent
/// support layers beside one. `by_object`: whether a print of one object after the other has no tower. Returns the keys it
/// changed.
fn normalize_prime_tower(this: &mut DynamicPrintConfig, used_filaments: i32, by_object: bool) -> CfgResult<Vec<String>> {
    let mut changed_keys = Vec::new();
    let is_on = |this: &DynamicPrintConfig, key: &str| this.option(key).filter(|opt| opt.r#type() == ConfigOptionType::CoBool).map(|opt| opt.get_bool());
    let Some(ept_opt) = is_on(this, "enable_prime_tower").filter(|_| used_filaments > 0) else { return Ok(changed_keys) };
    let mut ept_opt = ept_opt?;
    created(this, "independent_support_layer_height")?;

    let enum_value = |this: &DynamicPrintConfig, key: &str| this.option(key).filter(|opt| opt.r#type() == ConfigOptionType::CoEnum).map(|opt| opt.get_int());
    let is_smooth_timelapse = enum_value(this, "timelapse_type").transpose()? == Some(TimelapseType::TlSmooth as i32);
    let prints_by_object = || -> CfgResult<bool> {
        Ok(enum_value(this, "print_sequence").ok_or_else(|| UnknownOptionException::with_key("print_sequence"))?? == PrintSequence::ByObject as i32)
    };
    if !is_smooth_timelapse && (used_filaments == 1 || (prints_by_object()? && by_object)) && ept_opt {
        ept_opt = false;
        created_value::<ConfigOptionBool>(this, "enable_prime_tower")?.value = false;
        changed_keys.push("enable_prime_tower".to_string());
    }

    if ept_opt && is_on(this, "independent_support_layer_height").transpose()? == Some(true) {
        created_value::<ConfigOptionBool>(this, "independent_support_layer_height")?.value = false;
        changed_keys.push("independent_support_layer_height".to_string());
    }
    Ok(changed_keys)
}

/// PrintConfig.cpp:7988-8067 `void DynamicPrintConfig::normalize_fdm(int used_filaments)`
pub fn normalize_fdm(this: &mut DynamicPrintConfig, used_filaments: i32) -> CfgResult<()> {
    normalize_extruder(this)?;

    if let Some(extruder) = this.option("wipe_tower_filament") {
        // If invalid, replace with 0.
        let extruder = extruder.get_int()?;
        let nozzle_diameter = this.option("nozzle_diameter").and_then(|opt| opt.as_vector_base());
        // PrintConfig.cpp:8008-8015: partial presets may lack printer settings; the upper bound is then checked when
        // they are merged. 2.4.1 reads a null pointer without `nozzle_diameter`.
        let num_extruders = match nozzle_diameter {
            Some(nozzle_diameter) => nozzle_diameter.size() as i32,
            None if crate::pin_e8f1aa0!("CONFIG") => i32::MAX,
            None => return Err(UnknownOptionException::with_key("nozzle_diameter")),
        };
        if extruder < 0 || extruder > num_extruders {
            created(this, "wipe_tower_filament")?.set_int(0)?;
        }
    }

    normalize_infill_spiral_resolution(this)?;
    normalize_prime_tower(this, used_filaments, true)?;
    Ok(())
}

/// PrintConfig.cpp:8070-8115 `void DynamicPrintConfig::normalize_fdm_1()`
//BBS:divide normalize_fdm to 2 steps and call them one by one in Print::Apply
pub fn normalize_fdm_1(this: &mut DynamicPrintConfig) -> CfgResult<()> {
    normalize_extruder(this)?;
    normalize_infill_spiral_resolution(this)
}

/// PrintConfig.cpp:8117-8166 `t_config_option_keys DynamicPrintConfig::normalize_fdm_2(int num_objects, int used_filaments)`
pub fn normalize_fdm_2(this: &mut DynamicPrintConfig, num_objects: i32, used_filaments: i32) -> CfgResult<Vec<String>> {
    normalize_prime_tower(this, used_filaments, num_objects > 1)
}

/// PrintConfig.cpp:8190-8204 `void DynamicPrintConfig::set_num_extruders(unsigned int num_extruders)`
pub fn set_num_extruders(this: &mut DynamicPrintConfig, num_extruders: u32) -> CfgResult<()> {
    let defaults = config_def::static_print_config_defaults("FullPrintConfig");
    for key in config_def::print_config_def().extruder_option_keys() {
        if key == "default_filament_profile" {
            // Don't resize this field, as it is presented to the user at the "Dependencies" page of the Printer profile and we don't want to present
            // empty fields there, if not defined by the system profile.
            continue;
        }
        if let Some(opt) = this.option_mut(key, false)?.and_then(|opt| opt.as_vector_base_mut()) {
            opt.resize(num_extruders as usize, defaults.option(key))?;
        }
    }
    Ok(())
}

/// PrintConfig.cpp:8207-8222 `void DynamicPrintConfig::set_num_filaments(unsigned int num_filaments)`
pub fn set_num_filaments(this: &mut DynamicPrintConfig, num_filaments: u32) -> CfgResult<()> {
    let defaults = config_def::static_print_config_defaults("FullPrintConfig");
    for key in config_def::print_config_def().filament_option_keys() {
        if matches!(key.as_str(), "default_filament_profile" | "filament_flow_support" | "filament_flow_step_size")
            || flow_variant::is_filament_flow_variant_option(key)
        {
            // Flow-variant options use declaration-driven segmented storage and are
            // normalized separately by Preset::normalize().
            continue;
        }
        if let Some(opt) = this.option_mut(key, false)?.and_then(|opt| opt.as_vector_base_mut()) {
            opt.resize(num_filaments as usize, defaults.option(key))?;
        }
    }
    Ok(())
}

/// PrintConfig.cpp:8224-8242 `std::map<std::string, std::string> DynamicPrintConfig::validate(bool under_cli)`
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

/// PrintConfig.cpp:8321-8552 `std::map<std::string, std::string> validate(const FullPrintConfig &cfg, bool under_cli)`.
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

    // --perimeters, --solid-layers
    // Negative penetration wraps to SIZE_MAX in the MMU loop; reject like the shell keys.
    for key in ["wall_loops", "top_shell_layers", "bottom_shell_layers", "top_color_penetration_layers", "bottom_color_penetration_layers"] {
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

    // --bridge-flow-ratio
    if float("bridge_flow") <= 0.0 {
        emplace("bridge_flow", invalid.clone() + &std_to_string_f64(float("bridge_flow")));
        emplace("internal_bridge_flow", invalid.clone() + &std_to_string_f64(float("internal_bridge_flow")));
    }

    // extruder clearance
    for key in ["extruder_clearance_radius", "extruder_clearance_height_to_rod", "extruder_clearance_height_to_lid", "nozzle_height"] {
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
        let max_nozzle_diameter = validate_vector::<f64>(cfg, "nozzle_diameter").into_iter().fold(0.0, |a: f64, b| if a < b { b } else { a });
        for key in [
            "outer_wall_line_width",
            "inner_wall_line_width",
            "sparse_infill_line_width",
            "internal_solid_infill_line_width",
            "top_surface_line_width",
            "support_line_width",
            "initial_layer_line_width",
            "skin_infill_line_width",
            "skeleton_infill_line_width",
        ] {
            let width = cfg.get_abs_value_over(key, max_nozzle_diameter).unwrap_or_else(|e| panic!("validate(): get_abs_value({key}): {e}"));
            if width > MAX_LINE_WIDTH_MULTIPLIER as f64 * max_nozzle_diameter {
                emplace(key, L("too large line width ") + &std_to_string_f64(abs(key)));
            }
        }
    }

    // Out of range validation of numeric values.
    for opt_key in cfg.keys() {
        let opt = cfg.option(&opt_key).expect("validate(): opt != nullptr");
        let optdef = def.get(&opt_key).expect("validate(): optdef != nullptr");
        let outside = |v: f64| v < optdef.min || v > optdef.max;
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
            emplace(
                &opt_key,
                // Config.hpp:1939-1940: the limits are `int` here.
                opt.serialize().unwrap_or_default() + &L(" not in range ") + &format!("[{},{}]", optdef.min as i32, optdef.max as i32),
            );
        }
    }

    // The configuration is valid.
    error_message
}
