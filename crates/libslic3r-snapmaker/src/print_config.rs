//! Snapmaker Orca's `PrintConfig.cpp` and `PrintConfig.hpp` where they are not Bambu Studio's.

pub mod classes;
pub mod enums;
pub mod options;

use crate::libslic3r::MAX_LINE_WIDTH_MULTIPLIER;
use libslic3r::config::{CfgResult, ConfigBase, ConfigEnum, ConfigOptionDef, ConfigOptionResolver, ConfigOptionType, PrinterTechnology};
use libslic3r::print_config::config_def::{
    self, full_print_config_of, std_to_string_f64, validate_emplace, validate_serialize, validate_single, validate_vector, DynamicPrintConfig, PrintConfigDef, L,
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
    this.set_serialization_order(&options::ORDER);
    this.set_option_key_lists(
        &options::EXTRUDER_OPTION_KEYS,
        &options::EXTRUDER_RETRACT_KEYS,
        &options::FILAMENT_OPTION_KEYS,
        &options::FILAMENT_RETRACT_KEYS,
    );
}

/// PrintConfig.cpp:7609-7771 `void PrintConfigDef::handle_legacy(t_config_option_key &opt_key, std::string &value)`:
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

/// PrintConfig.cpp:7738-7757 `ignore`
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

/// PrintConfig.cpp:8107-8125 `std::map<std::string, std::string> DynamicPrintConfig::validate(bool under_cli)`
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

/// PrintConfig.cpp:8204-8435 `std::map<std::string, std::string> validate(const FullPrintConfig &cfg, bool under_cli)`.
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
