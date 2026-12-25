//! The variables that custom G-code reads and writes besides the settings, as Snapmaker Orca's PrintConfig.cpp:9058-9434
//! defines them: what `GCode.cpp` hands to the placeholder parser. Bambu Studio has no such definitions. The slicer reads
//! them only to check itself (GCode.cpp:3823-3856, `ORCA_CHECK_GCODE_PLACEHOLDERS`); no value depends on them.

use libslic3r::config::{ConfigDef, ConfigOptionType, ConfigOptionType::*};
use std::collections::BTreeMap;
use std::sync::LazyLock;

/// PrintConfig.cpp:9062 `new_def(OPT_KEY, TYPE, LABEL, TOOLTIP)`, for every row.
fn config_def(rows: &[(&str, ConfigOptionType, &str, &str)]) -> ConfigDef {
    let mut this = ConfigDef::new();
    for &(opt_key, r#type, label, tooltip) in rows {
        let def = this.add(opt_key, r#type);
        def.label = label.to_string();
        def.tooltip = tooltip.to_string();
    }
    this
}

/// PrintConfig.cpp:9067 `ReadOnlySlicingStatesConfigDef` (PrintConfig.hpp:1844)
pub fn read_only_slicing_states_config_def() -> ConfigDef {
    config_def(&[
        ("zhop", CoFloat, "Current Z-hop", "Contains Z-hop present at the beginning of the custom G-code block."),
    ])
}

/// PrintConfig.cpp:9076 `ReadWriteSlicingStatesConfigDef` (PrintConfig.hpp:1850)
pub fn read_write_slicing_states_config_def() -> ConfigDef {
    config_def(&[
        (
            "position",
            CoFloats,
            "Position",
            "Position of the extruder at the beginning of the custom G-code block. If the custom G-code travels somewhere else, it should write to this variable so Snapmaker Orca knows where it travels from when it gets control back.",
        ),
        (
            "e_retracted",
            CoFloats,
            "Retraction",
            "Retraction state at the beginning of the custom G-code block. If the custom G-code moves the extruder axis, it should write to this variable so Snapmaker Orca de-retracts correctly when it gets control back.",
        ),
        ("e_restart_extra", CoFloats, "Extra de-retraction", "Currently planned extra extruder priming after de-retraction."),
        ("e_position", CoFloats, "Absolute E position", "Current position of the extruder axis. Only used with absolute extruder addressing."),
    ])
}

/// PrintConfig.cpp:9099 `OtherSlicingStatesConfigDef` (PrintConfig.hpp:1856)
pub fn other_slicing_states_config_def() -> ConfigDef {
    config_def(&[
        ("current_extruder", CoInt, "Current extruder", "Zero-based index of currently used extruder."),
        ("current_object_idx", CoInt, "Current object index", "Specific for sequential printing. Zero-based index of currently printed object."),
        ("has_wipe_tower", CoBool, "Has wipe tower", "Whether or not wipe tower is being generated in the print."),
        ("initial_extruder", CoInt, "Initial extruder", "Zero-based index of the first extruder used in the print. Same as initial_tool."),
        ("initial_tool", CoInt, "Initial tool", "Zero-based index of the first extruder used in the print. Same as initial_extruder."),
        ("is_extruder_used", CoBools, "Is extruder used?", "Vector of booleans stating whether a given extruder is used in the print."),
        (
            "has_single_extruder_multi_material_priming",
            CoBool,
            "Has single extruder MM priming",
            "Are the extra multi-material priming regions used in this print?",
        ),
        (
            "initial_no_support_extruder",
            CoInt,
            "Initial no support extruder",
            "Zero-based index of the first extruder used for printing without support. Same as initial_no_support_tool.",
        ),
        ("in_head_wrap_detect_zone", CoBool, "In head wrap detect zone", "Indicates if the first layer overlaps with the head wrap zone."),
    ])
}

/// PrintConfig.cpp:9140 `PrintStatisticsConfigDef` (PrintConfig.hpp:1862)
pub fn print_statistics_config_def() -> ConfigDef {
    config_def(&[
        ("extruded_volume", CoFloats, "Volume per extruder", "Total filament volume extruded per extruder during the entire print."),
        ("total_toolchanges", CoInt, "Total tool changes", "Number of tool changes during the print."),
        ("extruded_volume_total", CoFloat, "Total volume", "Total volume of filament used during the entire print."),
        (
            "extruded_weight",
            CoFloats,
            "Weight per extruder",
            "Weight per extruder extruded during the entire print. Calculated from filament_density value in Filament Settings.",
        ),
        ("extruded_weight_total", CoFloat, "Total weight", "Total weight of the print. Calculated from filament_density value in Filament Settings."),
        ("total_layer_count", CoInt, "Total layer count", "Number of layers in the entire print."),
    ])
}

/// PrintConfig.cpp:9210 `ObjectsInfoConfigDef` (PrintConfig.hpp:1868)
pub fn objects_info_config_def() -> ConfigDef {
    config_def(&[
        ("num_objects", CoInt, "Number of objects", "Total number of objects in the print."),
        ("num_instances", CoInt, "Number of instances", "Total number of object instances in the print, summed over all objects."),
        (
            "scale",
            CoStrings,
            "Scale per object",
            "Contains a string with the information about what scaling was applied to the individual objects. Indexing of the objects is zero-based (first object has index 0).\nExample: 'x:100% y:50% z:100'.",
        ),
        ("input_filename_base", CoString, "Input filename without extension", "Source filename of the first object, without extension."),
        ("input_filename", CoString, "Full input filename", "Source filename of the first object."),
        ("plate_name", CoString, "Plate name", "Name of the plate sliced."),
    ])
}

/// PrintConfig.cpp:9236 `DimensionsConfigDef` (PrintConfig.hpp:1874)
pub fn dimensions_config_def() -> ConfigDef {
    config_def(&[
        (
            "first_layer_print_convex_hull",
            CoPoints,
            "First layer convex hull",
            "Vector of points of the first layer convex hull. Each element has the following format:'[x, y]' (x and y are floating-point numbers in mm).",
        ),
        (
            "first_layer_print_min",
            CoFloats,
            "Bottom-left corner of first layer bounding box",
            "The vector has two elements: x and y coordinate of the point. Values in mm.",
        ),
        (
            "first_layer_print_max",
            CoFloats,
            "Top-right corner of first layer bounding box",
            "The vector has two elements: x and y coordinate of the point. Values in mm.",
        ),
        (
            "first_layer_print_size",
            CoFloats,
            "Size of the first layer bounding box",
            "The vector has two elements: x and y dimension of the bounding box. Values in mm.",
        ),
        (
            "print_bed_min",
            CoFloats,
            "Bottom-left corner of print bed bounding box",
            "The vector has two elements: x and y coordinate of the point. Values in mm.",
        ),
        (
            "print_bed_max",
            CoFloats,
            "Top-right corner of print bed bounding box",
            "The vector has two elements: x and y coordinate of the point. Values in mm.",
        ),
        (
            "print_bed_size",
            CoFloats,
            "Size of the print bed bounding box",
            "The vector has two elements: x and y dimension of the bounding box. Values in mm.",
        ),
        (
            "first_layer_center_no_wipe_tower",
            CoFloats,
            "First layer center without wipe tower",
            "The vector has two elements: x and y coordinate of the point. Values in mm.",
        ),
        ("first_layer_height", CoFloat, "First layer height", "Height of the first layer."),
    ])
}

/// PrintConfig.cpp:9276 `TemperaturesConfigDef` (PrintConfig.hpp:1880)
pub fn temperatures_config_def() -> ConfigDef {
    config_def(&[
        ("bed_temperature", CoInts, "Bed temperature", "Vector of bed temperatures for each extruder/filament."),
        (
            "bed_temperature_initial_layer",
            CoInts,
            "Initial layer bed temperature",
            "Vector of initial layer bed temperatures for each extruder/filament. Provides the same value as first_layer_bed_temperature.",
        ),
        (
            "bed_temperature_initial_layer_single",
            CoInt,
            "Initial layer bed temperature (max of used filaments)",
            "Initial layer bed temperature for a mixed print. This value is the maximum initial layer bed temperature over all used extruders/filaments.",
        ),
        ("chamber_temperature", CoInts, "Chamber temperature", "Vector of chamber temperatures for each extruder/filament."),
        (
            "overall_chamber_temperature",
            CoInt,
            "Overall chamber temperature",
            "Overall chamber temperature. This value is the maximum chamber temperature of any extruder/filament used.",
        ),
        (
            "first_layer_bed_temperature",
            CoInts,
            "First layer bed temperature",
            "Vector of first layer bed temperatures for each extruder/filament. Provides the same value as bed_temperature_initial_layer.",
        ),
        ("first_layer_temperature", CoInts, "First layer temperature", "Vector of first layer temperatures for each extruder/filament."),
    ])
}

/// PrintConfig.cpp:9290 `TimestampsConfigDef` (PrintConfig.hpp:1886)
pub fn timestamps_config_def() -> ConfigDef {
    config_def(&[
        ("timestamp", CoString, "Timestamp", "String containing current time in yyyyMMdd-hhmmss format."),
        ("year", CoInt, "Year", ""),
        ("month", CoInt, "Month", ""),
        ("day", CoInt, "Day", ""),
        ("hour", CoInt, "Hour", ""),
        ("minute", CoInt, "Minute", ""),
        ("second", CoInt, "Second", ""),
    ])
}

/// PrintConfig.cpp:9317 `OtherPresetsConfigDef` (PrintConfig.hpp:1892)
pub fn other_presets_config_def() -> ConfigDef {
    config_def(&[
        ("print_preset", CoString, "Print preset name", "Name of the print preset used for slicing."),
        (
            "filament_preset",
            CoString,
            "Filament preset name",
            "Names of the filament presets used for slicing. The variable is a vector containing one name for each extruder.",
        ),
        ("printer_preset", CoString, "Printer preset name", "Name of the printer preset used for slicing."),
        ("physical_printer_preset", CoString, "Physical printer name", "Name of the physical printer used for slicing."),
        ("num_extruders", CoInt, "Number of extruders", "Total number of extruders, regardless of whether they are used in the current print."),
    ])
}

/// PrintConfig.cpp:9372 `CustomGcodeSpecificConfigDef` (PrintConfig.hpp:1899)
pub fn custom_gcode_specific_config_def() -> ConfigDef {
    config_def(&[
        ("layer_num", CoInt, "Layer number", "Index of the current layer. One-based (i.e. first layer is number 1)."),
        ("layer_z", CoFloat, "Layer Z", "Height of the current layer above the print bed, measured to the top of the layer."),
        ("max_layer_z", CoFloat, "Maximal layer Z", "Height of the last layer above the print bed."),
        ("filament_extruder_id", CoInt, "Filament extruder ID", "The current extruder ID. The same as current_extruder."),
        (
            "previous_extruder",
            CoInt,
            "Previous extruder",
            "Index of the extruder that is being unloaded. The index is zero based (first extruder has index 0).",
        ),
        (
            "next_extruder",
            CoInt,
            "Next extruder",
            "Index of the extruder that is being loaded. The index is zero based (first extruder has index 0).",
        ),
        ("relative_e_axis", CoBool, "Relative e-axis", "Indicates if relative positioning is being used."),
        ("toolchange_count", CoInt, "Toolchange count", "The number of toolchanges throught the print."),
        ("fan_speed", CoNone, "", ""),
        ("old_retract_length", CoFloat, "Old retract length", "The retraction length of the previous filament"),
        ("new_retract_length", CoFloat, "New retract length", "The retraction lenght of the new filament"),
        ("old_retract_length_toolchange", CoFloat, "Old retract length toolchange", "The toolchange retraction length of the previous filament"),
        ("new_retract_length_toolchange", CoFloat, "New retract length toolchange", "The toolchange retraction length of the new filament"),
        ("old_filament_temp", CoInt, "Old filament temp", "The old filament temp"),
        ("new_filament_temp", CoInt, "New filament temp", "The new filament temp"),
        ("x_after_toolchange", CoFloat, "X after toolchange", "The x pos after toolchange"),
        ("y_after_toolchange", CoFloat, "Y after toolchange", "The y pos after toolchange"),
        ("z_after_toolchange", CoFloat, "Z after toolchange", "The z pos after toolchange"),
        ("first_flush_volume", CoFloat, "First flush volume", "The first flush volume"),
        ("second_flush_volume", CoFloat, "Second flush volume", "The second flush volume"),
        ("old_filament_e_feedrate", CoInt, "Old filament e feedrate", "The old filament extruder feedrate"),
        ("new_filament_e_feedrate", CoInt, "New filament e feedrate", "The new filament extruder feedrate"),
        ("travel_point_1_x", CoFloat, "Travel point 1 x", "The travel point 1 x"),
        ("travel_point_1_y", CoFloat, "Travel point 1 y", "The travel point 1 y"),
        ("travel_point_2_x", CoFloat, "Travel point 2 x", "The travel point 2 x"),
        ("travel_point_2_y", CoFloat, "Travel point 2 y", "The travel point 2 y"),
        ("travel_point_3_x", CoFloat, "Travel point 3 x", "The travel point 3 x"),
        ("travel_point_3_y", CoFloat, "Travel point 3 y", "The travel point 3 y"),
        ("flush_length_1", CoFloat, "Flush Length 1", "The first flush length"),
        ("flush_length_2", CoFloat, "Flush Length 2", "The second flush length"),
        ("flush_length_3", CoFloat, "Flush Length 3", "The third flush length"),
        ("flush_length_4", CoFloat, "Flush Length 4", "The fourth flush length"),
        ("next_wipe_x", CoFloat, "Next Wipe X", "For Snapmaker Artision, next x after toolchange"),
        ("next_wipe_y", CoFloat, "Next Wipe Y", "For Snapmaker Artision, next y after toolchange"),
        (
            "extrusion_role",
            CoString,
            "Extrusion role",
            "The new extrusion role/type that is going to be used\nPossible Values:\n[\"Perimeter\", \"ExternalPerimeter\", \"OverhangPerimeter\", \"InternalInfill\", \"SolidInfill\", \"TopSolidInfill\", \"BottomSurface\", \"BridgeInfill\", \"GapFill\", \"Ironing\", \"Skirt\", \"Brim\", \"SupportMaterial\", \"SupportMaterialInterface\", \"SupportTransition\", \"WipeTower\", \"Mixed\"]",
        ),
        (
            "last_extrusion_role",
            CoString,
            "Last extrusion role",
            "The previously used extrusion role/type\nPossible Values:\nPossible Values:\n[\"Perimeter\", \"ExternalPerimeter\", \"OverhangPerimeter\", \"InternalInfill\", \"SolidInfill\", \"TopSolidInfill\", \"BottomSurface\", \"BridgeInfill\", \"GapFill\", \"Ironing\", \"Skirt\", \"Brim\", \"SupportMaterial\", \"SupportMaterialInterface\", \"SupportTransition\", \"WipeTower\", \"Mixed\"]",
        ),
    ])
}

/// PrintConfig.cpp:9344-9370 `const std::map<t_custom_gcode_key, t_config_option_keys>& custom_gcode_specific_placeholders()`
pub fn custom_gcode_specific_placeholders() -> &'static BTreeMap<&'static str, Vec<&'static str>> {
    static S_CUSTOM_GCODE_SPECIFIC_PLACEHOLDERS: LazyLock<BTreeMap<&str, Vec<&str>>> = LazyLock::new(|| {
        BTreeMap::from([
            ("machine_start_gcode", vec![]),
            ("machine_end_gcode", vec!["layer_num", "layer_z", "max_layer_z", "filament_extruder_id"]),
            ("before_layer_change_gcode", vec!["layer_num", "layer_z", "max_layer_z"]),
            ("layer_change_gcode", vec!["layer_num", "layer_z", "max_layer_z"]),
            ("timelapse_gcode", vec!["layer_num", "layer_z", "max_layer_z"]),
            (
                "change_filament_gcode",
                vec![
                    "layer_num", "layer_z", "max_layer_z", "next_extruder", "previous_extruder", "fan_speed", "first_flush_volume",
                    "flush_length_1", "flush_length_2", "flush_length_3", "flush_length_4", "new_filament_e_feedrate", "new_filament_temp",
                    "new_retract_length", "new_retract_length_toolchange", "old_filament_e_feedrate", "old_filament_temp",
                    "old_retract_length", "old_retract_length_toolchange", "relative_e_axis", "second_flush_volume", "toolchange_count",
                    "toolchange_z", "travel_point_1_x", "travel_point_1_y", "travel_point_2_x", "travel_point_2_y", "travel_point_3_x",
                    "travel_point_3_y", "x_after_toolchange", "y_after_toolchange", "z_after_toolchange", "next_wipe_x", "next_wipe_y",
                ],
            ),
            ("change_extrusion_role_gcode", vec!["layer_num", "layer_z", "extrusion_role", "last_extrusion_role"]),
            ("printing_by_object_gcode", vec![]),
            ("machine_pause_gcode", vec![]),
            ("template_custom_gcode", vec![]),
            ("filament_start_gcode", vec!["filament_extruder_id"]),
            ("filament_end_gcode", vec!["layer_num", "layer_z", "max_layer_z", "filament_extruder_id"]),
        ])
    });
    &S_CUSTOM_GCODE_SPECIFIC_PLACEHOLDERS
}

/// PrintConfig.cpp:9434 `const CustomGcodeSpecificConfigDef custom_gcode_specific_config_def;`
pub static CUSTOM_GCODE_SPECIFIC_CONFIG_DEF: LazyLock<ConfigDef> = LazyLock::new(custom_gcode_specific_config_def);
