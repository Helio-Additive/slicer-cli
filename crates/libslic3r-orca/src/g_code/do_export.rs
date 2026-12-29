//! GCode.cpp:99-220, 2800-5663 and 8267-8415: the file as a whole, from its header to its last line.
//!
//! FIDELITY-NOTE: the C++ runs the filters of a layer (spiral vase, pressure equalizer, cooling, fan mover, adaptive
//! pressure advance) in a pipeline of threads, where a later layer may be made before an earlier one is filtered. Here
//! each layer goes through all of them before the next one is made.

use super::nozzle_placeholders::{
    first_hotend_id_for_gcode_placeholder, first_nozzle_id_for_gcode_placeholder, get_nozzle_diameters_by_nozzle_id, get_nozzle_volume_types_by_nozzle_id,
    nozzle_id_for_gcode_placeholder,
};
use super::belt::belt_object_layer_prints_something;
use super::process_layer::chain_print_object_instances;
use super::{
    role_to_string, support_layer_has_extrusions, sort_object_instances_by_model_order, unscale_point, ETags, ExportResult, Thrown, GCode, GCodeOutputStream, LayerResult, LayerToPrint,
    PrintStatistics, WipeTowerIntegration, MAXIMUM_EXTRUDER_NUMBER,
};
use crate::belt_brim::belt_brim_prologue;
use crate::calib::{is_pa_calib, CalibPressureAdvanceLine};
use crate::imex_helpers::{
    find_imex_mode, imex_secondary_logical_slots, is_parallel_mode, parse_imex_active_tools, parse_imex_head_filament_map, physical_head_of,
    resolve_filament_for_head, ImexMode, IMEX_PRIMARY_MODE,
};
use libslic3r::print_base::{SlicingNotificationType, WarningLevel};
use libslic3r_snapmaker::config_access::ConfigAccess;
use crate::extruder::{cpp_max, cpp_min};
use crate::g_code_writer::{gcode_flavor, set_full_gcode_comment, GCodeWriter};
use crate::gcode::adaptive_pa_processor::AdaptivePAProcessor;
use crate::gcode::cooling_buffer::CoolingBuffer;
use crate::gcode::fan_mover::FanMover;
use crate::gcode::ordering_strategies::{chain_instances_best_of, chain_instances_snake};
use crate::gcode::g_code_processor::{
    contains_reserved_tags, GCodeProcessor, GCodeProcessorResult, PositionState, PrintCosts, MACHINE_END_GCODE_START_TAG, MACHINE_START_GCODE_END_TAG,
};
use crate::gcode::pellet_g_code::{has_zones, is_pellet_printer, is_pellet_setting, zone_temperatures};
use crate::gcode::pellet_pressure_equalizer::PelletPressureEqualizer;
use crate::gcode::pressure_equalizer::PressureEqualizer;
use crate::gcode::small_area_infill_flow_compensator::SmallAreaInfillFlowCompensator;
use crate::gcode::spiral_vase::SpiralVase;
use crate::gcode::tool_ordering::{ToolOrdering, NO_EXTRUDER};
use crate::gcode::wipe_tower::Vec2f;
use crate::print::{object_config, Print, PrintInstance, TL_SMOOTH};
use crate::gcode::timelapse_pos_picker::TimelapsePosPicker;
use crate::print_config::enums::{BedType, GCodeFlavor, InputShaperType, PowerLossRecoveryMode, PrintOrder, WipeTowerType};
use crate::print_config::variants::PRINTER_OPTIONS_WITH_VARIANT_2;
use libslic3r::bounding_box::BoundingBoxf;
use libslic3r::calib::CalibMode;
use libslic3r::config::{printf_f,
    ConfigBase, ConfigEnum, ConfigOption, ConfigOptionBool, ConfigOptionBools, ConfigOptionFloats, ConfigOptionInt, ConfigOptionInts,
    ConfigOptionPoints, ConfigOptionStrings, DynamicConfig,
};
use libslic3r::extrusion_entity::ExtrusionRole;
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::gcode::g_code_processor::{get_gcode_last_filament, FilamentPrintableResult};
use libslic3r::geometry::{get_extents_polygons, Point, Polygon, Vec2d, Vec3d};
use libslic3r::libslic3r::{scaling_factor, EPSILON};
use libslic3r::placeholder_parser::PlaceholderValue;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_config::enums::{BedTempFormula, PrintSequence, PrinterStructure};
use libslic3r::print_object::PrintObject;
use libslic3r::time::{time2str_now, TimeFormat, TimeZone};
use std::fmt::Write;

/// PrintConfig.hpp:656-660 `PrimeVolumeMode::pvmFast`
const PVM_FAST: i32 = 2;

/// GCode.cpp:3404-3426 `static std::vector<int> get_imex_active_tools(const Print& print)`: the PHYSICAL tool indices the active
/// IMEX mode drives, its primary head too, none in primary mode.
pub(super) fn get_imex_active_tools(print: &Print) -> Vec<i32> {
    let config = print.config();
    let Some(object) = print.objects().first().filter(|_| config.boolean("is_imex")) else { return Vec::new() };
    let active_mode = object_config(object).string("imex_parallel_mode");
    if !is_parallel_mode(active_mode) {
        return Vec::new();
    }
    let active_tools = find_imex_mode(config, active_mode).map(|mode| mode.active_tools).unwrap_or_default();
    parse_imex_active_tools(&active_tools).into_iter().map(|(phys, _)| phys).collect()
}

/// What `GCode::do_export()` leaves: the text of the file, the processor's result and `Print::m_print_statistics`.
pub struct Exported {
    pub gcode: String,
    pub result: GCodeProcessorResult,
    pub print_statistics: PrintStatistics,
    /// `GCodeProcessorResult::label_object_enabled`
    pub label_object_enabled: bool,
    /// `GCodeProcessorResult::filament_printable_reuslt`
    pub filament_printable: FilamentPrintableResult,
}

/// PrintConfig.hpp:457-481
pub fn get_bed_temp_key(bed_type: i32) -> &'static str {
    match BedType::from_int(bed_type) {
        BedType::BtSuperTack => "supertack_plate_temp",
        BedType::BtPC => "cool_plate_temp",
        BedType::BtPCT => "textured_cool_plate_temp",
        BedType::BtEP => "eng_plate_temp",
        BedType::BtPEI => "hot_plate_temp",
        BedType::BtPTE => "textured_plate_temp",
        _ => "",
    }
}

/// PrintConfig.hpp:483-507
pub fn get_bed_temp_1st_layer_key(bed_type: i32) -> &'static str {
    match BedType::from_int(bed_type) {
        BedType::BtSuperTack => "supertack_plate_temp_initial_layer",
        BedType::BtPC => "cool_plate_temp_initial_layer",
        BedType::BtPCT => "textured_cool_plate_temp_initial_layer",
        BedType::BtEP => "eng_plate_temp_initial_layer",
        BedType::BtPEI => "hot_plate_temp_initial_layer",
        BedType::BtPTE => "textured_plate_temp_initial_layer",
        _ => "",
    }
}

/// PrintConfig.hpp:701-730
fn bed_type_to_gcode_string(bed_type: i32) -> &'static str {
    match BedType::from_int(bed_type) {
        BedType::BtSuperTack => "supertack_plate",
        BedType::BtPC => "cool_plate",
        BedType::BtPCT => "textured_cool_plate",
        BedType::BtEP => "eng_plate",
        BedType::BtPEI => "hot_plate",
        BedType::BtPTE => "textured_plate",
        _ => "unknown",
    }
}

/// GCode.cpp:103-222
fn get_path_of_change_filament(print: &Print<'_>) -> [Vec2d; 3] {
    // give safe value in case there is no start_end_points in config
    let default_points = [Vec2d::new(54.0, 0.0), Vec2d::new(54.0, 0.0), Vec2d::new(54.0, 245.0)];

    // get the start_end_points from config (20, -3) (54, 245)
    let points = print.config().points("start_end_points");
    if points.len() != 2 {
        return default_points;
    }
    let (start_point, end_point) = (points[0], points[1]);

    // the cutter area size(18, 28)
    let exclude_area = print.config().points("bed_exclude_area");
    if exclude_area.len() != 4 {
        return default_points;
    }

    let cutter_area_y = exclude_area[2].y + 2.0;

    let start_x_position = start_point.x;
    let end_x_position = end_point.x;
    let end_y_position = end_point.y;

    let mut can_travel_form_left = true;

    // step 1: get the x-range intervals of all objects
    let mut object_intervals: Vec<(f64, f64)> = Vec::new();
    for instance in print.instances() {
        let mut bounding_box = libslic3r::bounding_box::BoundingBoxf3::new();
        for model_instance in &instance.model_object.instances {
            bounding_box.merge_bb(&instance.model_object.instance_bounding_box_of(model_instance, false));
        }

        if bounding_box.min.x < start_x_position && bounding_box.min.y < cutter_area_y {
            can_travel_form_left = false;
        }

        let object_scope = (bounding_box.min.x - 2.0, bounding_box.max.x + 2.0);
        if object_intervals.is_empty() {
            object_intervals.push(object_scope);
            continue;
        }
        let mut new_object_intervals = Vec::new();
        let mut new_merged_scope: Option<(f64, f64)> = None;
        for &object_interval in &object_intervals {
            if object_interval.1 >= object_scope.0 && object_interval.0 <= object_scope.1 {
                // The first intersection is merged with the object, the next ones with what is merged already.
                let merged = new_merged_scope.unwrap_or(object_scope);
                new_merged_scope = Some((cpp_min(object_interval.0, merged.0), cpp_max(object_interval.1, merged.1)));
            } else {
                new_object_intervals.push(object_interval);
            }
        }

        if let Some(new_merged_scope) = new_merged_scope {
            new_object_intervals.push(new_merged_scope);
            object_intervals = new_object_intervals;
        } else {
            object_intervals.push(object_scope);
        }
    }

    // step 2: get the available x-range
    libslic3r::clipper::libcxx_sort(&mut object_intervals, |left: &(f64, f64), right: &(f64, f64)| left.0 < right.0);
    let mut available_intervals = Vec::new();
    let mut start_position = 0.0;
    for object_interval in object_intervals {
        if object_interval.0 > start_position {
            available_intervals.push((start_position, object_interval.0));
        }
        start_position = object_interval.1;
    }
    available_intervals.push((start_position, 255.0));

    // step 3: get the nearest path
    let mut new_path = 255.0;
    for available_interval in available_intervals {
        if available_interval.0 > end_x_position {
            let distance = available_interval.0 - end_x_position;
            new_path = if (end_x_position - new_path).abs() < distance { new_path } else { available_interval.0 };
            break;
        }
        if available_interval.1 >= end_x_position {
            new_path = end_x_position;
            break;
        }
        if !can_travel_form_left && available_interval.1 < start_x_position {
            continue;
        }
        new_path = available_interval.1;
    }

    // step 4: generate path points  (new_path == start_x_position means not need to change path)
    if new_path < start_x_position {
        [Vec2d::new(start_x_position, cutter_area_y), Vec2d::new(new_path, cutter_area_y), Vec2d::new(new_path, end_y_position)]
    } else {
        [Vec2d::new(new_path, 0.0), Vec2d::new(new_path, 0.0), Vec2d::new(new_path, end_y_position)]
    }
}

/// GCode.cpp:2072-2143. If any reserved keyword is found, returns the first five of them with the G-code they are in.
fn validate_custom_gcode(print: &Print<'_>) -> Vec<(&'static str, String)> {
    const MAX_TAGS_COUNT: usize = 5;
    let mut ret: Vec<(&'static str, String)> = Vec::new();
    let mut check = |source: &'static str, gcode: &str| {
        let mut tags = Vec::new();
        if ret.len() < MAX_TAGS_COUNT && contains_reserved_tags(gcode, MAX_TAGS_COUNT, &mut tags, print.is_bbl_printer()) {
            let room = MAX_TAGS_COUNT - ret.len();
            ret.extend(tags.into_iter().take(room).map(|tag| (source, tag)));
        }
    };

    let config = print.config();
    for (source, key) in [
        ("Machine start G-code", "machine_start_gcode"),
        ("Machine end G-code", "machine_end_gcode"),
        ("Before layer change G-code", "before_layer_change_gcode"),
        ("Layer change G-code", "layer_change_gcode"),
        ("Timelapse G-code", "time_lapse_gcode"),
        ("Change filament G-code", "change_filament_gcode"),
        ("Printing by object G-code", "printing_by_object_gcode"),
        // Orca
        ("Change extrusion role G-code", "change_extrusion_role_gcode"),
        ("Pause G-code", "machine_pause_gcode"),
        ("Template Custom G-code", "template_custom_gcode"),
    ] {
        check(source, config.string(key));
    }
    for (source, key) in [("Filament start G-code", "filament_start_gcode"), ("Filament end G-code", "filament_end_gcode")] {
        for value in config.strings(key) {
            check(source, value);
        }
    }
    ret
}

/// Flow.cpp:214-223
fn support_material_flow(print: &Print<'_>, object: &PrintObject) -> Result<Flow, String> {
    let config = object_config(object);
    let support_line_width = config.float_or_percent("support_line_width");
    crate::flow::new_from_config_width(
        FlowRole::SupportMaterial,
        // The width parameter accepted by new_from_config_width is of type ConfigOptionFloatOrPercent, the Flow class takes
        // care of the percent to value substitution.
        if support_line_width.value > 0.0 { support_line_width } else { config.float_or_percent("line_width") },
        // if object->config().support_filament == 0 (which means to not trigger tool change, but use the current extruder
        // instead), get_at will return the 0th component.
        print.config().float_at("nozzle_diameter", (config.int("support_filament") - 1) as usize) as f32,
        config.float("layer_height") as f32,
    )
    .map_err(|e| e.to_string())
}

/// `strtol(text, &endptr, 10)`: the number and the bytes it takes, or none.
fn strtol(text: &[u8]) -> Option<(i64, usize)> {
    let blank = text.iter().take_while(|c| matches!(c, b' ' | b'\t' | b'\n' | 0x0b | 0x0c | b'\r')).count();
    let sign = usize::from(matches!(text.get(blank), Some(b'+' | b'-')));
    let digits = text[blank + sign..].iter().take_while(|c| c.is_ascii_digit()).count();
    if digits == 0 {
        return None;
    }
    let value = text[blank + sign..][..digits].iter().fold(0_i64, |v, c| v.saturating_mul(10).saturating_add((c - b'0') as i64));
    Some((if text.get(blank) == Some(&b'-') { -value } else { value }, blank + sign + digits))
}

/// GCode.cpp:3882-3950. Parse the custom G-code, try to find mcode_set_temp_dont_wait and mcode_set_temp_and_wait or
/// optionally G10 with temperature inside the custom G-code. Returns true if one of the temp commands are found, and try
/// to parse the target temperature value into temp_out.
fn custom_gcode_sets_temperature(gcode: &str, mcode_set_temp_dont_wait: i64, mcode_set_temp_and_wait: i64, include_g10: bool) -> (bool, i32) {
    let mut temp_out = -1;
    let mut temp_set_by_gcode = false;
    let is_blank = |c: u8| c == b' ' || c == b'\t';
    let is_eol = |c: u8| c == b'\r' || c == b'\n';
    for line in gcode.as_bytes().split(|&c| is_eol(c)) {
        // Skip whitespaces.
        let line = &line[line.iter().take_while(|&&c| is_blank(c)).count()..];
        // Line starts with 'M'. It is a machine command. Only check for G10 if requested
        let is_gcode = match line.first() {
            Some(b'M') => false,
            Some(b'G') if include_g10 => true,
            _ => continue,
        };
        // Parse the M or G code value.
        let rest = &line[1..];
        let parsed = strtol(rest);
        let mgcode = parsed.map_or(0, |(value, _)| value as i32 as i64);
        let found = if parsed.is_some() && is_gcode {
            // G10 found
            mgcode == 10
        } else {
            // M104/M109 or M140/M190 found.
            mgcode == mcode_set_temp_dont_wait || mgcode == mcode_set_temp_and_wait
        };
        if !found {
            continue;
        }
        let mut rest = &rest[parsed.map_or(0, |(_, len)| len)..];
        if !is_gcode {
            // Let the caller know that the custom M-code sets the temperature.
            temp_set_by_gcode = true;
        }
        // Now try to parse the temperature value.
        // While not at the end of the line:
        while rest.first().is_some_and(|&c| c != b';') {
            // Skip whitespaces.
            rest = &rest[rest.iter().take_while(|&&c| is_blank(c)).count()..];
            if rest.first() == Some(&b'S') {
                // Skip whitespaces.
                rest = &rest[1..];
                rest = &rest[rest.iter().take_while(|&&c| is_blank(c)).count()..];
                // Parse an int.
                if let Some((temp_parsed, len)) = strtol(rest) {
                    rest = &rest[len..];
                    temp_out = temp_parsed as i32;
                    // Let the caller know that the custom G-code sets the temperature
                    // Only do this after successfully parsing temperature since G10
                    // can be used for other reasons
                    temp_set_by_gcode = true;
                }
            } else {
                // Skip this word.
                rest = &rest[rest.iter().take_while(|&&c| !is_blank(c) && c != b';').count()..];
            }
        }
    }
    (temp_set_by_gcode, temp_out)
}

/// GCode.cpp:8299-8415
fn append_full_config(print: &Print<'_>, out: &mut String) -> ExportResult<()> {
    let mut config = print.full_print_config().clone();
    let set = |config: &mut DynamicPrintConfig, key: &str, option: Box<dyn ConfigOption>| config.set_key_value(key, option);
    {
        // correct the flush_volumes_matrix with flush_multiplier values
        // Fast purge mode uses flush_multiplier_fast; Default is inert.
        let fast = print.config().int("prime_volume_mode") == PVM_FAST;
        let flush_multiplier = config.floats(if fast { "flush_multiplier_fast" } else { "flush_multiplier" }).to_vec();
        let mut flush_volumes_matrix = config.floats("flush_volumes_matrix").to_vec();
        let heads_count = flush_multiplier.len();
        let matrix_value_count = flush_volumes_matrix.len() / heads_count;
        let filament_count = config.strings("filament_colour").len();
        if filament_count * filament_count * heads_count == flush_volumes_matrix.len() {
            for (idx, multiplier) in flush_multiplier.iter().enumerate() {
                for value in &mut flush_volumes_matrix[idx * matrix_value_count..(idx + 1) * matrix_value_count] {
                    *value = (*value * multiplier).round();
                }
            }
            set(&mut config, "flush_volumes_matrix", floats(&flush_volumes_matrix));
        } else if filament_count != 1 {
            // flush_volumes_matrix value count error?
            return Err(Thrown::slicing_error("Flush volumes matrix do not match to the correct size!"));
        }
    }
    // filament_map_2 (the per-filament (extruder x volume-type) slot map) is computed during apply /
    // write-back and lives in the applied print config only; the pre-expansion snapshot this dump is
    // built from still carries the registered default. Copy the real values so the header line is
    // diagnostic (nothing parses it back).
    set(&mut config, "filament_map_2", ints(print.config().ints("filament_map_2")));
    // Config keys, which shall not be stored into the G-code.
    const BANNED_KEYS: [&str; 33] = [
        "filament_extruder_compatibility",
        "filament_dev_value_count", // Slot boundaries belong to the project, not the G-code.
        "prime_volume_mode",
        "flush_multiplier_fast",
        "filament_flush_temp_fast",
        "support_fast_purge_mode",
        "deretract_speed_extruder_change",
        "farthest_point_timelapse",
        "is_imex",
        "imex_firmware_managed_zones",
        "imex_gantry_count",
        "imex_tools_per_gantry",
        "imex_tool_layout",
        "imex_nozzle_clearance_x",
        "imex_nozzle_clearance_y",
        "imex_carriage_margin",
        "imex_viz_theme",
        "imex_mode_names",
        "imex_mode_active_tools",
        "imex_mode_gcodes",
        "imex_parallel_mode",
        "imex_head_filament_map",
        "compatible_printers",
        "compatible_prints",
        "filament_colour_type",
        "print_host",
        "print_host_webui",
        "printhost_apikey",
        "printhost_cafile",
        "printhost_user",
        "printhost_password",
        "printhost_port",
        // Orca: firmware that scans this block for "bed_temperature" (Anycubic Kobra) shows the enum name as the bed
        // temperature.
        "bed_temperature_formula",
    ];
    let pellet_printer = is_pellet_printer(&config);
    for key in ConfigBase::keys(&config) {
        let is_banned = BANNED_KEYS.contains(&key.as_str()) && !(key == "bed_temperature_formula" && print.is_bbl_printer());
        if is_banned || (!pellet_printer && is_pellet_setting(&key)) || config.member(&key).is_nil() {
            continue;
        }
        if key == "wipe_tower_x" || key == "wipe_tower_y" {
            let _ = writeln!(out, "; {key} = {:.3}", config.float_at(&key, print.get_plate_index()));
        }
        let value = config.opt_serialize(if key == "extruder_colour" { "filament_colour" } else { &key });
        let _ = writeln!(out, "; {key} = {}", value.map_err(|e| e.to_string())?);
    }
    Ok(())
}

/// GCode.cpp:3518-3575: how many times will change_layer() be called?
fn layer_count(print: &Print<'_>) -> u32 {
    let count = |mut zs: Vec<f64>| -> u32 {
        zs.sort_by(f64::total_cmp);
        // BBS: merge numerically very close Z values.
        zs.dedup();
        let close = zs.windows(2).filter(|pair| (pair[0] - pair[1]).abs() < EPSILON).count();
        (zs.len() - close) as u32
    };
    // On a belt, collect_layers_to_print() drops the layers that print nothing (an object's empty lead-in), so they are not
    // counted here either.
    let belt = print.config().boolean("belt_printer");
    let zs = |object: &PrintObject| -> Vec<f64> {
        let layers = object.layers.iter().filter(|layer| !belt || belt_object_layer_prints_something(object, layer));
        let support_layers = object.support_layers.iter().filter(|layer| !belt || support_layer_has_extrusions(layer));
        // Belt brim apron bands each get their own change_layer() call.
        layers.chain(support_layers).map(|layer| layer.print_z).chain(belt_brim_prologue(object).iter().map(|band| band.print_z)).collect()
    };
    if print.config().int("print_sequence") == PrintSequence::ByObject.to_int() {
        // Add each of the object's layers separately.
        print.objects().iter().enumerate().map(|(idx, object)| print.instances_of(idx).len() as u32 * count(zs(object))).sum()
    } else {
        // Print all objects with the same print_z together.
        count(print.objects().iter().flat_map(zs).collect())
    }
}

/// What `_do_export` finds out about the filaments the print begins with (3594-3608).
struct StartFilaments {
    initial_extruder_id: u32,
    /// BBS: first non-support filament extruder
    initial_non_support_extruder_id: u32,
    first_filaments: Vec<i32>,
    first_non_support_filaments: Vec<i32>,
    max_additional_fan: f32,
}

impl StartFilaments {
    fn new(num_extruders: usize) -> Self {
        StartFilaments {
            initial_extruder_id: NO_EXTRUDER,
            initial_non_support_extruder_id: NO_EXTRUDER,
            first_filaments: vec![-1; num_extruders],
            first_non_support_filaments: vec![-1; num_extruders],
            max_additional_fan: 0.0,
        }
    }

    fn cal_non_support_filaments(&mut self, tool_ordering: &ToolOrdering, config: &DynamicPrintConfig) -> bool {
        tool_ordering.cal_non_support_filaments(
            config,
            &mut self.initial_non_support_extruder_id,
            &mut self.first_non_support_filaments,
            &mut self.first_filaments,
        )
    }
}

/// GCode.cpp:3216-3230. Count tool/filament changes across the print from the tool ordering. Used as a fallback when no
/// wipe tower populated WipeTowerData::number_of_toolchanges (left at -1). Covers non-sequential
/// prints without a wipe tower (manual swaps, toolchanger/IDEX). Note: sequential (by-object) prints
/// leave print.tool_ordering() empty, so total_toolchanges stays 0 there (unchanged from before).
fn total_toolchanges_from_ordering(tool_ordering: &ToolOrdering) -> i32 {
    let mut changes = 0;
    let mut last = None;
    for &extruder in tool_ordering.layer_tools().iter().flat_map(|lt| &lt.extruders) {
        if last.is_some_and(|last| extruder != last) {
            changes += 1;
        }
        last = Some(extruder);
    }
    changes
}

/// GCode.cpp:3232-3241. Total tool changes for the print, preferring the wipe-tower count and falling back to the tool
/// ordering when no wipe tower populated it (number_of_toolchanges < 0).
fn resolve_total_toolchanges(print: &Print<'_>) -> i32 {
    let mut changes = print.wipe_tower_data().number_of_toolchanges;
    if changes < 0 {
        changes = total_toolchanges_from_ordering(print.tool_ordering());
    }
    changes.max(0)
}

/// GCode.cpp:3745-3757: match the filament to the physical extruder
fn match_physical_extruder_for_each_filament(filaments: &[i32], config: &DynamicPrintConfig) -> Vec<i32> {
    let mut physical_first_filaments = vec![0; filaments.len()];
    for (extruder_id, &filament) in filaments.iter().enumerate() {
        // The map value is a firmware tool number, so it may legitimately fall outside this table.
        let physical_id = config.int_at("physical_extruder_map", extruder_id);
        if let Some(first_filament) = usize::try_from(physical_id).ok().and_then(|id| physical_first_filaments.get_mut(id)) {
            *first_filament = filament;
        }
    }
    physical_first_filaments
}

/// GCode.cpp:2396-2458. Fill in print_statistics and return formatted string containing filament statistics to be
/// inserted into G-code comment section.
fn update_print_stats_and_format_filament_stats(has_wipe_tower: bool, print: &Print<'_>, writer: &GCodeWriter) -> (String, PrintStatistics) {
    let wipe_tower_data = print.wipe_tower_data();
    let mut print_statistics = PrintStatistics { total_toolchanges: resolve_total_toolchanges(print), ..Default::default() };
    let extruders = writer.extruders();
    if extruders.is_empty() {
        return (String::new(), print_statistics);
    }

    let mut out_filament_used_mm = ("; filament used [mm] = ".to_string(), 0_u32);
    let mut out_filament_used_cm3 = ("; filament used [cm3] = ".to_string(), 0_u32);
    let mut out_filament_used_g = ("; filament used [g] = ".to_string(), 0_u32);
    let mut out_filament_cost = ("; filament cost = ".to_string(), 0_u32);
    for extruder in extruders {
        let tower_filament = if has_wipe_tower { wipe_tower_data.used_filament[extruder.id() as usize] } else { 0.0 };
        let used_filament = extruder.used_filament() + tower_filament as f64;
        let extruded_volume = extruder.extruded_volume() + (tower_filament * 2.4052_f32) as f64; // assumes 1.75mm filament diameter
        let filament_weight = extruded_volume * extruder.filament_density() * 0.001;
        let filament_cost = filament_weight * extruder.filament_cost() * 0.001;
        let append = |dst: &mut (String, u32), value: f64| {
            while dst.1 < extruder.id() {
                // Fill in the non-printing extruders with zeros.
                dst.0 += if dst.1 > 0 { ", 0" } else { "0" };
                dst.1 += 1;
            }
            if dst.1 > 0 {
                dst.0 += ", ";
            }
            dst.0 += &printf_f(value, 2);
            dst.1 += 1;
        };
        append(&mut out_filament_used_mm, used_filament);
        append(&mut out_filament_used_cm3, extruded_volume * 0.001);
        if filament_weight > 0.0 {
            print_statistics.total_weight += filament_weight;
            append(&mut out_filament_used_g, filament_weight);
            if filament_cost > 0.0 {
                print_statistics.total_cost += filament_cost;
                append(&mut out_filament_cost, filament_cost);
            }
        }
        print_statistics.total_used_filament += used_filament;
        print_statistics.total_extruded_volume += extruded_volume;
        if has_wipe_tower {
            print_statistics.total_wipe_tower_filament += used_filament - extruder.used_filament();
            print_statistics.total_wipe_tower_cost +=
                (extruded_volume - extruder.extruded_volume()) * extruder.filament_density() * 0.001 * extruder.filament_cost() * 0.001;
        }
    }

    let mut filament_stats = format!("{}\n{}", out_filament_used_mm.0, out_filament_used_cm3.0);
    for (text, count) in [out_filament_used_g, out_filament_cost] {
        if count > 0 {
            filament_stats += "\n";
            filament_stats += &text;
        }
    }
    filament_stats += "\n";
    (filament_stats, print_statistics)
}

fn floats(values: &[f64]) -> Box<dyn ConfigOption> {
    Box::new(ConfigOptionFloats::from_values(values.to_vec()))
}

fn ints(values: &[i32]) -> Box<dyn ConfigOption> {
    Box::new(ConfigOptionInts::from_values(values.to_vec()))
}

fn bools(values: &[u8]) -> Box<dyn ConfigOption> {
    Box::new(ConfigOptionBools::from_values(values.to_vec()))
}

/// What the export of one layer reads besides its own layer.
struct LayersToPrint<'p, 'a> {
    tool_ordering: &'p ToolOrdering,
    layers: &'p [(f64, Vec<LayerToPrint<'a>>)],
    /// The order of the instances, none when a single one is printed.
    ordering: Option<&'p [PrintInstance<'a>]>,
    single_object_instance_idx: Option<usize>,
}

/// GCode.cpp:3143-3157 `DoExport::init_gcode_processor`
fn init_gcode_processor(print: &Print<'_>) -> GCodeProcessor {
    let mut processor = GCodeProcessor::new(print.is_bbl_printer());
    processor.initialize("");
    processor.reset();
    processor.initialize_from_context(print.get_layered_nozzle_group_result().cloned());
    processor.initialize_result_moves();
    processor.apply_config(print.config());
    processor.configure_exclusion_volume_path_check(print.config());
    processor
}

impl<'a> GCode<'a> {
    /// GCode.cpp:3824-3839. Position where the nozzle waits to heat, just outside the wipe tower. The tower side is chosen from
    /// the full-bed midpoint, then X is clamped to the region every extruder can reach.
    fn wipe_tower_wait_pos(&self) -> Vec2f {
        let mut bbx = self.print.wipe_tower_data().bbx;
        let pos = self.print.fake_wipe_tower_pos();
        bbx.translate(pos.x as f64, pos.y as f64);
        let printer_bed_bbx = BoundingBoxf::new_from_points_slice(self.m_config.points("printable_area"));
        let center = bbx.center();
        let x = if center.x < printer_bed_bbx.center().x { bbx.max.x + 2. } else { bbx.min.x - 2. };
        let mut wait_pos = Vec2f::new(x as f32, center.y as f32);
        let printer_bbx = get_extents_polygons(&self.print.get_extruder_shared_printable_polygon());
        let (min_x, max_x) = (super::unscale_point(printer_bbx.min).x, super::unscale_point(printer_bbx.max).x);
        if (wait_pos.x as f64) < min_x {
            wait_pos.x = min_x as f32;
        }
        if wait_pos.x as f64 > max_x {
            wait_pos.x = max_x as f32;
        }
        wait_pos
    }

    /// GCode.cpp:2153-2318. The C++ writes to a file, has its text read by the processor on the way, and has the processor
    /// rewrite the file at the end. Here the text is kept.
    pub fn do_export(print: &'a Print<'a>) -> ExportResult<Exported> {
        let mut this = GCode::new(print)?;
        // Print.cpp:4097-4099 `gcode->set_gcode_offset_with_imex_shift(..)`: the processor keeps the origin of the plate.
        let (origin, imex_off) = (print.get_plate_origin(), print.get_imex_slice_offset());
        this.m_writer.set_xy_offset(origin.x + imex_off.x, origin.y + imex_off.y);
        set_full_gcode_comment(print.config().boolean("gcode_comments"));

        // check if any custom gcode contains keywords used by the gcode processor to
        // produce time estimation and gcode toolpaths
        let validation_res = validate_custom_gcode(print);
        if !validation_res.is_empty() {
            let reports: String = validation_res.iter().map(|(source, keyword)| format!("{source}: \"{keyword}\"\n")).collect();
            eprintln!("Dangerous keywords in custom Gcode: {reports}\nThis may cause problems in g-code visualization and printing time estimation.");
        }

        let mut processor = init_gcode_processor(print);
        // GCode.cpp:3442 `set_mass_locator`
        if print.live.keeps_exported_plate.is_some_and(|keeps| keeps.statistics) {
            processor.keep_object_masses();
        }
        let mut file = GCodeOutputStream::default();
        this._do_export(&mut file)?;
        processor.process_buffer(&file.text);

        this.check_placeholder_parser_failed()?;

        // Post-process the G-code to update time stamps.
        this.m_timelapse_warning_code = 0;
        if this.m_config.int("printer_structure") == PrinterStructure::PsI3.to_int() {
            if this.m_spiral_vase.is_some() {
                this.m_timelapse_warning_code += 1;
            }
            if print.config().int("print_sequence") == PrintSequence::ByObject.to_int() {
                this.m_timelapse_warning_code += 1 << 1;
            }
        }
        if this.m_config.int("timelapse_type") == TL_SMOOTH && !this.m_config.boolean("enable_prime_tower") {
            this.m_timelapse_warning_code += 1 << 2;
        }
        let activate_long_retraction_when_cut =
            this.m_writer.extruder_ids().into_iter().map(|id| this.get_filament_config_index(id as i32)).any(|fi| {
                this.m_config.bool_at("long_retractions_when_cut", fi) && this.m_config.float_at("retraction_distances_when_cut", fi) > 0.0
            });
        let result = processor.result();
        result.timelapse_warning_code = this.m_timelapse_warning_code;
        result.support_traditional_timelapse = this.m_support_traditional_timelapse;
        result.long_retraction_when_cut = activate_long_retraction_when_cut;
        result.nozzle_group_result = print.get_layered_nozzle_group_result().cloned();
        processor.print_costs = PrintCosts {
            time_cost: print.config().float("time_cost"),
            total_wipe_tower_cost: this.m_print_statistics.total_wipe_tower_cost,
            total_wipe_tower_filament: this.m_print_statistics.total_wipe_tower_filament,
        };

        // GCode.cpp:3029-3040. BBS:check bed and filament compatible
        let curr_bed_type = this.m_config.int("curr_bed_type");
        let bed_temp_key = get_bed_temp_1st_layer_key(curr_bed_type);
        let conflict_filament = this.m_initial_layer_extruders.iter().filter(|&&id| this.m_config.int_at(bed_temp_key, id as usize) == 0);
        let filament_printable =
            FilamentPrintableResult::with_conflicts(conflict_filament.map(|&id| id as i32).collect(), bed_type_to_gcode_string(curr_bed_type).to_string());
        // GCode.cpp:3041-3048. check gcode is valid in machine printabele area and multi_extruder printabele area
        processor.check_multi_extruder_gcode_valid(
            print.config().floats("nozzle_diameter").len(),
            print.config().points("printable_area"),
            print.config().float("printable_height"),
            &print.get_extruder_unprintable_polygons(),
            print.config().floats("extruder_printable_height"),
            &print.get_filament_maps(),
            &print.get_physical_unprintable_filaments(print.get_slice_used_filaments(false)),
        );

        let gcode = processor.finalize(Some(&file.text)).ok_or("the G-code processor gave no text back")?;
        // GCodeProcessor.cpp:1540-1545
        for warning in processor.print_warnings.drain(..) {
            print.active_step_add_warning(WarningLevel::Critical, warning, SlicingNotificationType::SlicingDefaultNotification);
        }
        this.update_print_estimated_stats(&processor);
        this.warn_of_exclusion_volume_conflict(&processor);
        this.check_printed_mass(&mut processor);

        // Orca: label_object_enabled reflects whether objects are labeled in the g-code (EXCLUDE_OBJECT /
        // M486), which is driven by exclude_object for every printer
        let label_object_enabled = this.m_enable_exclude_object;
        let mut result = processor.into_result();
        // Print.cpp:4101
        this.export_layer_filaments(&mut result);
        Ok(Exported { gcode, result, print_statistics: this.m_print_statistics, label_object_enabled, filament_printable })
    }

    /// GCode.cpp:4993-5066 `void GCode::export_layer_filaments(GCodeProcessorResult* result)`: export info requested for
    /// filament change.
    fn export_layer_filaments(&self, result: &mut GCodeProcessorResult) {
        let filament_map = self.m_config.ints("filament_map"); // 1 based
        let extruder_of = |filament: u32| filament_map.get(filament as usize).filter(|&&extruder| extruder > 0).map(|&extruder| extruder - 1);
        let mut prev_filament = vec![-1; self.m_config.floats("nozzle_diameter").len()];
        for (idx, sorted_filaments) in self.m_sorted_layer_filaments.iter().enumerate() {
            for &filament in sorted_filaments {
                let Some(prev) = extruder_of(filament).and_then(|extruder| prev_filament.get_mut(extruder as usize)) else { continue };
                if *prev != -1 && filament as i32 != *prev {
                    *result.filament_change_count_map.entry((*prev, filament as i32)).or_insert(0) += 1;
                }
                *prev = filament as i32;
            }

            // now we do not need sorted data, so we sort the filaments in id order
            let mut layer_filaments = sorted_filaments.clone();
            layer_filaments.sort_unstable();
            let idx = idx as i32;
            let ranges = result.layer_filaments.entry(layer_filaments).or_default();
            match ranges.last_mut() {
                // if layer id is sequential, expand the range
                Some(range) if range.1 == idx - 1 => range.1 = idx,
                _ => ranges.push((idx, idx)),
            }
        }

        result.filament_change_sequence.clear();
        result.nozzle_change_sequence.clear();
        let mut prev_sequence = None;
        for &filament in self.m_sorted_layer_filaments.iter().flatten() {
            let nozzle = extruder_of(filament).unwrap_or(0);
            if prev_sequence != Some((nozzle, filament)) {
                result.nozzle_change_sequence.push(nozzle as u32);
                result.filament_change_sequence.push(filament);
                prev_sequence = Some((nozzle, filament));
            }
        }

        result.optimal_assignment = filament_map.iter().map(|&nozzle| if nozzle > 0 { nozzle - 1 } else { 0 }).collect();
    }

    /// GCode.cpp:3057-3075
    fn warn_of_exclusion_volume_conflict(&self, processor: &GCodeProcessor) {
        let Some(conflict) = &processor.get_result().exclusion_volume_conflict else { return };
        let mut warning = if conflict.extruder_id >= 0 {
            format!("A G-code move intersects a collision volume for extruder {}. This may cause a printer collision.", conflict.extruder_id + 1)
        } else {
            "A G-code move intersects a collision volume. This may cause a printer collision.".to_string()
        };
        if conflict.used_unknown_z {
            warning += &format!(
                "\nThe intersecting move is at G-code line {}. Its Z position is unknown after homing, so Orca checked it against every height.",
                conflict.gcode_id
            );
        }
        self.print.active_step_add_warning(WarningLevel::Critical, warning, SlicingNotificationType::SlicingExclusionVolumeToolpath);
    }

    /// GCode.cpp:4586-4599. Preserve the startup
    /// endpoint before the generator establishes its first model-space point,
    /// so that first travel can be planned from the position the G-code actually
    /// left the machine at rather than the default last_pos value.
    /// The C++ reads the file while it is written; here what is written so far is read once more, where the position is needed.
    fn set_pending_start_gcode_position(&mut self, file: &GCodeOutputStream) {
        self.m_pending_start_gcode_position = None;
        if self.m_exclusion_volume_travel_avoidance.is_empty() || self.m_last_pos_defined {
            return;
        }
        let mut processor = init_gcode_processor(self.print);
        processor.process_buffer(&file.text);
        let mut startup_position = processor.get_current_position();
        let plate_offset = self.m_writer.get_xy_offset();
        startup_position.position.x += plate_offset.0 as f64;
        startup_position.position.y += plate_offset.1 as f64;
        self.m_pending_start_gcode_position = Some(startup_position).filter(PositionState::has_known_xy);
    }

    /// GCode.cpp:2027-2070
    fn update_print_estimated_stats(&mut self, processor: &GCodeProcessor) {
        let result = processor.get_result();
        let normal_print_time = result.times[0];

        // update filament statictics
        let mut total_extruded_volume = 0.0;
        let mut total_used_filament = 0.0;
        let mut total_weight = 0.0;
        let mut total_cost = 0.0;
        for (&extruder_id, &volume) in &result.print_statistics.total_volumes_per_extruder {
            total_extruded_volume += volume;

            let Some(extruder) = self.m_writer.extruders().iter().find(|extruder| extruder.id() as usize == extruder_id) else { continue };
            let half_diameter = 0.5 * extruder.filament_diameter();
            let s = std::f64::consts::PI * (half_diameter * half_diameter);
            let weight = volume * extruder.filament_density() * 0.001;
            total_used_filament += volume / s;
            total_weight += weight;
            total_cost = (weight * extruder.filament_cost()).mul_add(0.001, total_cost);
        }
        total_cost = self.print.config().float("time_cost").mul_add(normal_print_time / 3600.0, total_cost);

        self.m_print_statistics.total_extruded_volume = total_extruded_volume;
        self.m_print_statistics.total_used_filament = total_used_filament;
        self.m_print_statistics.total_weight = total_weight;
        self.m_print_statistics.total_cost = total_cost;
    }

    /// GCode.cpp:3074-3091: printed-mass safety check. Flushed filament leaves the bed, so subtract it from the total to get the
    /// mass actually resting on the plate. Gated on machine_max_printed_mass (>0 only for A2L machines).
    fn check_printed_mass(&self, processor: &mut GCodeProcessor) {
        let machine_max_printed_mass = self.print.config().float("machine_max_printed_mass");
        if machine_max_printed_mass <= EPSILON {
            return;
        }
        let mut mass_on_bed_total = self.m_print_statistics.total_weight;
        for (&extruder_id, &volume) in &processor.get_result().print_statistics.flush_per_filament {
            let Some(extruder) = self.m_writer.extruders().iter().find(|extruder| extruder.id() as usize == extruder_id) else { continue };
            // one expression of the C++, fused
            mass_on_bed_total = (-(volume * extruder.filament_density())).mul_add(0.001, mass_on_bed_total);
        } // flushed weight will not be keeped on the hot bed, exclude it
        if mass_on_bed_total > machine_max_printed_mass {
            processor.result().gcode_check_result.error_code |= 1 << 11; // printed weight over limit
        }
    }

    /// GCode.cpp:7119-7149
    fn apply_print_config(&mut self, print_config: &DynamicPrintConfig) -> ExportResult<()> {
        self.m_writer.apply_print_config(print_config);
        self.m_config.apply(print_config, false).map_err(|e| e.to_string())?;
        self.m_scaled_resolution = print_config.float("resolution") / scaling_factor();
        self.m_enable_exclude_object = self.m_config.boolean("exclude_object");
        Ok(())
    }

    fn set_placeholder<V: PlaceholderValue>(&mut self, key: &str, value: V) {
        self.m_placeholder_parser_integration.parser.set(key, value);
    }

    /// The line of a tag that stands alone.
    fn tag_only(&self, tag: ETags) -> String {
        format!(";{}\n", self.tag(tag))
    }

    /// GCode.cpp:3425-4990
    fn _do_export(&mut self, file: &mut GCodeOutputStream) -> ExportResult<()> {
        let print = self.print;
        let config = print.config();
        let (x, y) = self.m_writer.get_xy_offset();
        self.m_timelapse_pos_picker = Some(TimelapsePosPicker::new(print, Point::new(x as i64, y as i64)));
        // Runs the costly per-layer snapshot picker only for a template that names its results.
        let templ = config.string("time_lapse_gcode");
        self.m_timelapse_uses_pos = templ.contains("timelapse_pos") || templ.contains("has_timelapse_safe_pos");
        self.m_timelapse_uses_clear_to_x0 = templ.contains("clear_to_x0");
        // init as filament map
        self.update_layer_related_config(0);

        let is_bbl_printers = print.is_bbl_printer();
        let skip_config_block = config.boolean("gcode_skip_config_block");
        let wipe_tower_type = print.wipe_tower_type();
        let by_object = config.int("print_sequence") == PrintSequence::ByObject.to_int();

        // Belt printer: initialize belt-specific writer.
        let belt = config.boolean("belt_printer");
        if belt {
            self.init_belt_writer();
        }
        self.m_writer.set_is_bbl_machine(is_bbl_printers);

        // Only belt printers get a G-code axis remap: one left in a profile must not change another print.
        let [rx, ry, rz] = if belt { ["gcode_remap_x", "gcode_remap_y", "gcode_remap_z"].map(|key| config.int(key)) } else { [0, 1, 2] };
        self.m_writer.set_axis_remap(rx, ry, rz);
        let bbox_bed = BoundingBoxf::new_from_points_slice(config.points("printable_area"));
        self.m_writer.set_build_volume_max(Vec3d::new(bbox_bed.max.x, bbox_bed.max.y, config.float("printable_height")));

        // Belt writers only: travel-speed selection becomes per-point, which must not change for non-belt printers.
        if belt {
            self.set_belt_point_test();
        }

        self.m_calib_config.clear();
        // Orca: Calibration overrides are reapplied after object/region settings in _extrude().
        // Keep inward wiping from masking retraction and pressure advance artifacts.
        let calib_mode = self.calib_mode();
        if is_pa_calib(calib_mode) || matches!(calib_mode, CalibMode::AutoPALine | CalibMode::RetractionTower) {
            self.m_calib_config.set_key_value("wipe_inward", Box::new(ConfigOptionBool::with_value(false)));
        }

        // How many times will be change_layer() called?
        // change_layer() in turn increments the progress bar status.
        self.m_layer_count = layer_count(print);

        self.m_enable_cooling_markers = true;
        self.apply_print_config(config)?;
        self.m_config.apply(print.default_object_config(), false).map_err(|e| e.to_string())?;
        self.m_config.apply(print.default_region_config(), false).map_err(|e| e.to_string())?;

        if config.boolean("spiral_mode") {
            self.m_spiral_vase = Some(SpiralVase::new(config));
        }

        self.m_enable_extrusion_role_markers = config.float("max_volumetric_extrusion_rate_slope") > 0.0;
        if self.m_enable_extrusion_role_markers && is_pellet_printer(config) && config.boolean("pellet_ers_mode") {
            self.m_pellet_pressure_equalizer = Some(PelletPressureEqualizer::new(config));
        } else if self.m_enable_extrusion_role_markers {
            self.m_pressure_equalizer = Some(PressureEqualizer::new(config));
        }

        if self.m_config.boolean("small_area_infill_flow_compensation") && !self.m_config.strings("small_area_infill_flow_compensation_model").is_empty() {
            self.m_small_area_infill_flow_compensator = Some(SmallAreaInfillFlowCompensator::new(config)?);
        }

        // Prepare the helper object for replacing placeholders in custom G-code and output filename.
        {
            let parser = &mut self.m_placeholder_parser_integration.parser;
            parser.update_timestamp();
            // PlaceholderParser.cpp:103-107 `update_user_name()`
            let user = std::env::var("USER").or_else(|_| std::env::var("USERNAME")).unwrap_or_else(|_| "unknown".to_string());
            parser.set("user", user);
            print.update_object_placeholders(parser.config_writable(), ".gcode");
        }

        // Get optimal tool ordering to minimize tool switches of a multi-exruder print.
        // For a print by objects, find the 1st printing object.
        let mut tool_ordering = ToolOrdering::default();
        let mut start = StartFilaments::new(config.floats("nozzle_diameter").len());
        let mut final_extruder_id = NO_EXTRUDER;
        let has_wipe_tower;
        let print_object_instances_ordering: Vec<PrintInstance<'a>>;
        let mut first_has_extrude_print_object = 0;
        const NOTHING_TO_PRINT: &str = "No object can be printed. It may be too small.";
        if by_object {
            // Order object instances for sequential print.
            print_object_instances_ordering = sort_object_instances_by_model_order(print);
            // Find the 1st printing object, find its tool ordering and the initial extruder ID.
            let mut find_first_non_support_filament = false;
            for (idx, instance) in print_object_instances_ordering.iter().enumerate() {
                tool_ordering = print.tool_ordering_of_object(instance.object_idx, start.initial_extruder_id)?;
                start.max_additional_fan = cpp_max(start.max_additional_fan, tool_ordering.cal_max_additional_fan(config));
                if !find_first_non_support_filament && tool_ordering.first_extruder() != NO_EXTRUDER {
                    // BBS: try to find the non-support filament extruder if is multi color and initial_extruder is support filament
                    if start.initial_extruder_id == NO_EXTRUDER {
                        start.initial_extruder_id = tool_ordering.first_extruder();
                        first_has_extrude_print_object = idx;
                    }
                    find_first_non_support_filament = start.cal_non_support_filaments(&tool_ordering, config);
                }
            }
            if start.initial_extruder_id == NO_EXTRUDER {
                // No object to print was found, cancel the G-code export.
                return Err(Thrown::slicing_error(NOTHING_TO_PRINT));
            }
            // We don't allow switching of extruders per layer by Model::custom_gcode_per_print_z in sequential mode.
            // Use the extruder IDs collected from Regions.
            self.set_extruders(&print.extruders(false));

            has_wipe_tower = print.has_wipe_tower() && tool_ordering.has_wipe_tower();
        } else {
            // Find tool ordering for all the objects at once, and the initial extruder ID.
            // If the tool ordering has been pre-calculated by Print class for wipe tower already, reuse it.
            tool_ordering = print.tool_ordering().clone();
            tool_ordering.assign_custom_gcodes(print);
            start.max_additional_fan = cpp_max(start.max_additional_fan, tool_ordering.cal_max_additional_fan(config));
            let Some(&last_extruder) = tool_ordering.all_extruders().last() else {
                // No object to print was found, cancel the G-code export.
                return Err(Thrown::slicing_error(NOTHING_TO_PRINT));
            };
            has_wipe_tower = print.has_wipe_tower() && tool_ordering.has_wipe_tower();
            // Orca: support all extruder priming
            start.initial_extruder_id =
                if wipe_tower_type == WipeTowerType::Type2 && has_wipe_tower && !config.boolean("single_extruder_multi_material_priming") {
                    // The priming towers will be skipped.
                    last_extruder
                } else {
                    // Don't skip the priming towers.
                    tool_ordering.first_extruder()
                };

            // BBS: try to find the non-support filament extruder if is multi color and initial_extruder is support filament
            if start.initial_extruder_id != NO_EXTRUDER {
                // check if has non support filaments
                start.cal_non_support_filaments(&tool_ordering, config);
            }

            // In non-sequential print, the printing extruders may have been modified by the extruder switches stored in
            // Model::custom_gcode_per_print_z. Therefore initialize the printing extruders from there.
            self.set_extruders(tool_ordering.all_extruders());
            let instances = print.instances();
            let ordered = |strategy: fn(&[Point], Option<&Point>) -> Vec<usize>| {
                let centers: Vec<Point> = instances.iter().map(|instance| instance.shift).collect();
                strategy(&centers, None).into_iter().map(|idx| instances[idx]).collect()
            };
            print_object_instances_ordering = match PrintOrder::from_int(config.int("print_order")) {
                // By default, order object instances using nearest-neighbor chaining plus
                // 2-opt and crossing-removal post-processing.
                PrintOrder::Default => chain_print_object_instances(instances, None),
                // Snake: serpentine row traversal + 2-opt
                PrintOrder::Snake => ordered(chain_instances_snake),
                // Best of all: run every strategy, pick the shortest total path
                PrintOrder::BestOfStrategies => ordered(chain_instances_best_of),
                // Otherwise same order as the object list
                _ => sort_object_instances_by_model_order(print),
            };
        }
        if start.initial_extruder_id == NO_EXTRUDER {
            // Nothing to print!
            start.initial_extruder_id = 0;
            start.initial_non_support_extruder_id = 0;
        }

        // could not find non support filmanet, use fisrt print filament
        if start.initial_non_support_extruder_id == NO_EXTRUDER {
            start.initial_non_support_extruder_id = start.initial_extruder_id;
        }
        let mut initial_extruder_id = start.initial_extruder_id;
        let initial_non_support_extruder_id = start.initial_non_support_extruder_id;

        // Taken before the object loop, which reassigns initial_extruder_id when printing by object.
        let compat_first_layer_bed_temp = self.first_layer_bed_temperature(initial_extruder_id);
        let compat_first_layer_nozzle_temp =
            config.int_at("nozzle_temperature_initial_layer", self.get_filament_config_index(initial_extruder_id as i32));

        let mut cooling_buffer = CoolingBuffer::new(&self.m_writer, &self.m_config);
        cooling_buffer.set_current_extruder(initial_extruder_id, self.get_extruder_id(initial_extruder_id));
        self.m_cooling_buffer = Some(cooling_buffer);

        // Orca: Initialise AdaptivePA processor filter
        self.m_pa_processor = Some(AdaptivePAProcessor::new(&self.m_config));

        self.set_start_placeholders(&tool_ordering, &start, has_wipe_tower)?;

        let imex_processed_gcode = self.set_imex_mode(initial_extruder_id);

        // Orca: the filament's "activate_chamber_temp_control" only takes effect when the printer supports chamber
        // temperature control. The filament option is hidden when the printer option is off, but keeps its stored value.
        let extruder_ids = self.m_writer.extruder_ids();
        let activate_chamber_temp_control = extruder_ids.iter().any(|&id| self.m_config.bool_at("activate_chamber_temp_control", id as usize))
            && self.m_config.boolean("support_chamber_temp_control");
        let max_chamber_temp = extruder_ids.iter().map(|&id| self.m_config.int_at("chamber_temperature", id as usize)).fold(0, i32::max);

        // Expand the file header only after the start-up placeholders and writer state are ready.
        // Use the regular custom G-code path so invalid placeholders report the template name.
        let file_start_gcode = config.string("file_start_gcode");
        if !file_start_gcode.is_empty() {
            file.writeln(&self.placeholder_parser_process("file_start_gcode", file_start_gcode, initial_extruder_id, None));
        }

        self.write_header(file, compat_first_layer_bed_temp, compat_first_layer_nozzle_temp)?;

        // Emit machine envelope limits for the Marlin firmware.
        self.print_machine_envelope(file)?;

        // Disable fan.
        if self.m_config.boolean("auxiliary_fan") && config.int_at("close_fan_the_first_x_layers", initial_extruder_id as usize) != 0 {
            file.write(&self.m_writer.set_fan(0));
            // BBS: disable additional fan
            file.write(&GCodeWriter::set_additional_fan(0));
        }

        let machine_start_gcode = self.placeholder_parser_process("machine_start_gcode", config.string("machine_start_gcode"), initial_extruder_id, None);
        if gcode_flavor(config) != GCodeFlavor::GcfKlipper {
            // Set bed temperature if the start G-code does not contain any bed temp control G-codes.
            self._print_first_layer_bed_temperature(file, &machine_start_gcode, initial_extruder_id, true);
            // Set extruder(s) temperature before and after start G-code.
            self._print_first_layer_extruder_temperatures(file, &machine_start_gcode, initial_extruder_id, false);
        }

        // adds tag for processor
        file.write(&self.tag_line(ETags::Role, role_to_string(ExtrusionRole::Custom)));

        // Orca: set chamber temperature at the beginning of gcode file
        if activate_chamber_temp_control && max_chamber_temp > 0 && !custom_gcode_sets_temperature(&machine_start_gcode, 141, 191, false).0 {
            file.write(&self.m_writer.set_chamber_temperature(max_chamber_temp, true)); // set chamber_temperature
        }

        // Write IMEX mode G-code first (processed above), then machine_start_gcode.
        if !imex_processed_gcode.is_empty() {
            file.writeln(&imex_processed_gcode);
        }

        // Write the custom start G-code
        file.writeln(&machine_start_gcode);
        // Mark the end of the machine start g-code so the GCodeProcessor usage-block builder knows where user
        // g-code ends and can start attributing filament/extruder usage.
        if config.boolean("enable_pre_heating") {
            file.write(&format!(";{MACHINE_START_GCODE_END_TAG}\n"));
        }

        // BBS: gcode writer doesn't know where the real position of extruder is after inserting custom gcode
        self.m_writer.set_current_position_clear(false);
        self.m_start_gcode_filament = get_gcode_last_filament(&machine_start_gcode);

        if is_bbl_printers {
            self.m_writer.init_extruder(initial_non_support_extruder_id);
            // add the missing filament start gcode in machine start gcode
            {
                let id = initial_non_support_extruder_id;
                let mut start_config = self.filament_gcode_config(id as i32);
                let extruder_id = self.get_extruder_id(id) as i32;
                self.set_nozzle_keys(&mut start_config, id as i32, extruder_id, first_nozzle_id_for_gcode_placeholder(print, id as i32, extruder_id));
                let filament_start_gcode =
                    self.placeholder_parser_process("filament_start_gcode", config.string_at("filament_start_gcode", id as usize), id, Some(&start_config));
                file.writeln(&filament_start_gcode);
                // Mark the first filament used in print. Multi-nozzle printers (H2C) get ";VT%d H%d" where
                // H = dynamic ? nozzle_id : -1; existing single-nozzle printers keep the bare ";VT%d".
                if self.m_config.ints("extruder_max_nozzle_count").iter().any(|&count| count > 1) {
                    let initial_nozzle_id = print
                        .get_layered_nozzle_group_result()
                        .filter(|group_result| group_result.is_support_dynamic_nozzle_map())
                        .and_then(|group_result| group_result.get_first_nozzle_for_filament(initial_extruder_id as i32))
                        .map_or(-1, |initial_nozzle| initial_nozzle.group_id);
                    file.write(&format!(";VT{initial_extruder_id} H{initial_nozzle_id}\n"));
                } else {
                    file.write(&format!(";VT{initial_extruder_id}\n"));
                }
            }
            // Orca: add missing PA settings for initial filament
            file.write(&self.set_filament_pressure_advance(initial_non_support_extruder_id));
        }

        // Process filament-specific gcode.
        if is_bbl_printers {
            self._print_first_layer_extruder_temperatures(file, &machine_start_gcode, initial_extruder_id, true);
        }

        // Orca: when air filtration is supported, check if it needs to be activated during printing and set the exhaust fan speed accordingly
        if let Some(speed) = self.exhaust_fan_speed("activate_air_filtration_during_print", "during_print_exhaust_fan_speed") {
            file.write(&GCodeWriter::set_exhaust_fan(speed));
        }

        // Set other general things.
        file.write(&self.preamble());

        // Calculate wiping points if needed
        self.m_ooze_prevention.enable = config.boolean("ooze_prevention") && !config.boolean("single_extruder_multi_material");

        // Collect custom seam data from all objects.
        self.m_seam_placer.init(print)?;
        // Precise Seam: init() only prepares its warning; issue it here, inside the active export step.
        let precise_seam_warning = self.m_seam_placer.precise_seam_warning();
        if !precise_seam_warning.is_empty() {
            print.active_step_add_warning(WarningLevel::NonCritical, precise_seam_warning.to_string(), SlicingNotificationType::SlicingPreciseSeamWarning);
        }

        // BBS: get path for change filament
        if self.m_writer.multiple_extruders {
            self.m_travel_points = get_path_of_change_filament(print);
        }

        // Orca: support extruder priming
        if wipe_tower_type != WipeTowerType::Type2 || !(has_wipe_tower && config.boolean("single_extruder_multi_material_priming")) {
            // Set initial extruder only after custom start G-code.
            // Ugly hack: Do not set the initial extruder if the extruder is primed using the MMU priming towers at the edge
            // of the print bed.
            file.write(&self.set_extruder(initial_extruder_id, 0.0, false, -1, false)?);
            // IMEX parallel modes only: emit PA for all secondary active tools.
            file.write(&self.imex_pressure_advance(initial_extruder_id));
        }

        self.set_pending_start_gcode_position(file);

        self.m_brim_done = false;
        // Orca: Track brims by instance. When a combined brim is printed, all of
        // its instances are marked done together.
        self.m_objs_with_brim = print
            .skirt_brim_groups()
            .iter()
            .flat_map(|group| &group.brims)
            .filter(|brim| !brim.brim.entities.is_empty())
            .flat_map(|brim| brim.instances.iter().copied())
            .collect();
        if self.m_objs_with_brim.is_empty() {
            self.m_brim_done = true;
        }

        // SoftFever: calib
        let pa_line = print.live.calib_params.as_ref().filter(|params| params.mode == CalibMode::PALine);
        // BBS: open spaghetti detector
        if is_bbl_printers && pa_line.is_none() {
            file.write("M981 S1 P20000 ;open spaghetti detector\n");
        }

        // Do all objects for each layer.
        if let Some(params) = pa_line {
            file.write(&self.pressure_advance_lines(params)?);
        } else if by_object && !has_wipe_tower {
            let mut finished_objects = 0;
            let mut prev_object = print_object_instances_ordering[first_has_extrude_print_object].object_idx;
            for instance in &print_object_instances_ordering[first_has_extrude_print_object..] {
                let object = instance.object_idx;
                if object != prev_object || tool_ordering.first_extruder() != final_extruder_id {
                    tool_ordering = print.tool_ordering_of_object(object, final_extruder_id)?;
                    let new_extruder_id = tool_ordering.first_extruder();
                    if new_extruder_id == NO_EXTRUDER {
                        // Skip this object.
                        continue;
                    }
                    initial_extruder_id = new_extruder_id;
                    final_extruder_id = tool_ordering.last_extruder();
                }
                self.set_origin(unscale_point(instance.shift));
                self.on_set_origin();

                if finished_objects > 0 {
                    self.move_to_next_object(file, instance, finished_objects, initial_extruder_id)?;
                }
                // Reset the cooling buffer internal state (the current position, feed rate, accelerations).
                let position = self.m_writer.get_position();
                let extruder_id = self.get_extruder_id(initial_extruder_id);
                if let Some(cooling_buffer) = &mut self.m_cooling_buffer {
                    cooling_buffer.set_current_extruder(initial_extruder_id, extruder_id);
                    cooling_buffer.reset(position, &self.m_config);
                }
                // The belt first-layer band is tracked per object as well: if the previous
                // object ended inside the band, this one has to open its own.
                self.m_belt_in_band = false;
                // Process all layers of a single object instance (sequential mode) with a parallel pipeline:
                // Generate G-code, run the filters (vase mode, cooling buffer), run the G-code analyser
                // and export G-code into file.
                tool_ordering.cal_most_used_extruder(config);
                self.m_printed_objects.push(object);
                let layers: Vec<_> = Self::collect_layers_to_print(print, object)?.into_iter().map(|layer| (layer.print_z(), vec![layer])).collect();
                self.process_layers(
                    &LayersToPrint {
                        tool_ordering: &tool_ordering,
                        layers: &layers,
                        ordering: None,
                        single_object_instance_idx: Some(instance.id),
                    },
                    file,
                )?;
                // save sorted filament sequences
                self.m_sorted_layer_filaments.extend(tool_ordering.layer_tools().iter().map(|lt| lt.extruders.clone()));
                self.disable_power_loss_recovery(file);
                finished_objects += 1;
                // Flag indicating whether the nozzle temperature changes from 1st to 2nd layer were performed.
                // Reset it when starting another object from 1st layer.
                self.m_second_layer_things_done = false;
                prev_object = object;
            }
        } else {
            // Sort layers by Z.
            // All extrusion moves with the same top layer height are extruded uninterrupted.
            let layers_to_print = Self::collect_all_layers_to_print(print)?;
            // Prusa Multi-Material wipe tower.
            if has_wipe_tower && !layers_to_print.is_empty() {
                self.m_wipe_tower = Some(WipeTowerIntegration::new(print));
                // BBS
                let z = config.float("initial_layer_print_height") + self.m_config.float("z_offset");
                file.write(&self.m_writer.travel_to_z(z, "Move to the first layer height", false));

                if wipe_tower_type == WipeTowerType::Type2 && config.boolean("single_extruder_multi_material_priming") {
                    self.prime_extruders(file, &layers_to_print)?;
                }
            }

            tool_ordering.cal_most_used_extruder(config);

            // Process all layers of all objects (non-sequential mode) with a parallel pipeline:
            // Generate G-code, run the filters (vase mode, cooling buffer), run the G-code analyser
            // and export G-code into file.
            self.process_layers(
                &LayersToPrint {
                    tool_ordering: &tool_ordering,
                    layers: &layers_to_print,
                    ordering: Some(&print_object_instances_ordering),
                    single_object_instance_idx: None,
                },
                file,
            )?;
            // save sorted filament sequences
            self.m_sorted_layer_filaments.extend(tool_ordering.layer_tools().iter().map(|lt| lt.extruders.clone()));
            self.disable_power_loss_recovery(file);
            if self.m_wipe_tower.is_some() {
                // Purge the extruder, pull out the active filament.
                file.write(&self.wipe_tower_finalize()?);
            }
        }

        // BBS: the last retraction
        //  Write end commands to file.
        file.write(&self.retract(false, true, crate::g_code_writer::LiftType::NormalLift, false, ExtrusionRole::None));

        // if needed, write the gcode_label_objects_end
        {
            let mut gcode = String::new();
            self.m_writer.add_object_change_labels(&mut gcode);
            file.write(&gcode);
        }

        file.write(&self.m_writer.set_fan(0));
        // BBS: make sure the additional fan is closed when end
        if self.m_config.boolean("auxiliary_fan") {
            file.write(&GCodeWriter::set_additional_fan(0));
        }
        if is_bbl_printers {
            // BBS: close spaghetti detector
            // Note: M981 is also used to tell xcam the last layer is finished, so we need always send it even if spaghetti
            // option is disabled.
            file.write("M981 S0 P20000 ; close spaghetti detector\n");
        }

        // adds tag for processor
        file.write(&self.tag_line(ETags::Role, role_to_string(ExtrusionRole::Custom)));

        // Mark the start of the machine end g-code so the usage-block builder closes its open blocks here and
        // ignores filament changes inside the end g-code.
        if config.boolean("enable_pre_heating") {
            file.write(&format!(";{MACHINE_END_GCODE_START_TAG}\n"));
        }

        // Process filament-specific gcode in extruder order.
        {
            let active_extruder_id = self.m_writer.filament().ok_or("no filament is active at the end of the print")?.id();
            let filaments: Vec<u32> = if config.boolean("single_extruder_multi_material") {
                // Process the filament_end_gcode for the active filament only.
                vec![active_extruder_id]
            } else {
                (0..config.strings("filament_end_gcode").len() as u32).collect()
            };
            let mut end_config = DynamicConfig::default();
            for filament_id in filaments {
                let id = filament_id as i32;
                end_config = self.filament_gcode_config(id);
                let extruder_id = self.get_extruder_id(filament_id) as i32;
                let nozzle_id = nozzle_id_for_gcode_placeholder(print, id, extruder_id, self.m_layer_index);
                self.set_nozzle_keys(&mut end_config, id, extruder_id, nozzle_id);
                let end_gcode = config.string_at("filament_end_gcode", filament_id as usize);
                file.writeln(&self.placeholder_parser_process("filament_end_gcode", end_gcode, filament_id, Some(&end_config)));
            }
            file.writeln(&self.placeholder_parser_process("machine_end_gcode", config.string("machine_end_gcode"), active_extruder_id, Some(&end_config)));
        }
        file.write(&self.m_writer.update_progress(self.m_layer_count, self.m_layer_count, true)); // 100%
        file.write(&self.m_writer.postamble());

        if activate_chamber_temp_control && max_chamber_temp > 0 {
            file.write(&self.m_writer.set_chamber_temperature(0, false)); // close chamber_temperature
        }

        // Orca: when air filtration is supported, check if it needs to be activated after print completion and set the exhaust fan speed accordingly
        if let Some(speed) = self.exhaust_fan_speed("activate_air_filtration_on_completion", "complete_print_exhaust_fan_speed") {
            file.write(&GCodeWriter::set_exhaust_fan(speed));
        }

        // adds tags for time estimators
        file.write(&self.tag_only(ETags::LastLineM73Placeholder));
        file.write("; EXECUTABLE_BLOCK_END\n\n");

        // Some firmwares only scan the last N lines for the time estimate, so the stats are written
        // after the config block.
        if !is_bbl_printers && !skip_config_block {
            file.write("; CONFIG_BLOCK_START\n");
            append_full_config(print, &mut file.text)?;

            // SoftFever: write compatiple info
            file.write(&format!("; first_layer_bed_temperature = {compat_first_layer_bed_temp}\n"));
            file.write(&format!("; bed_shape = {}\n", print.full_print_config().opt_serialize("printable_area").map_err(|e| e.to_string())?));
            file.write(&format!("; first_layer_temperature = {compat_first_layer_nozzle_temp}\n"));
            file.write(&format!("; first_layer_height = {:.3}\n", config.float("initial_layer_print_height")));

            file.write("; CONFIG_BLOCK_END\n\n");
        }

        // Get filament stats.
        let (filament_stats, print_statistics) = update_print_stats_and_format_filament_stats(has_wipe_tower, print, &self.m_writer);
        file.write(&filament_stats);
        self.m_print_statistics = print_statistics;
        self.m_print_statistics.initial_tool = initial_extruder_id;
        self.m_print_statistics.initial_no_support_tool = initial_non_support_extruder_id;
        if !is_bbl_printers {
            file.write(&format!("; total filament used [g] = {}\n", printf_f(self.m_print_statistics.total_weight, 2)));
            file.write(&format!("; total filament cost = {}\n", printf_f(self.m_print_statistics.total_cost, 2)));
            if self.m_print_statistics.total_toolchanges > 0 {
                file.write(&format!("; total filament change = {}\n", self.m_print_statistics.total_toolchanges));
            }
            file.write(&format!("; total layers count = {}\n", self.m_layer_count));
            file.write(&self.tag_only(ETags::EstimatedPrintingTimePlaceholder));
            file.write("\n");
        }
        file.write("\n");
        Ok(())
    }

    /// The keys of `filament_start_gcode` and `filament_end_gcode` that name the nozzle (4447-4455, 4867-4889).
    fn set_nozzle_keys(&self, config: &mut DynamicConfig, filament_id: i32, extruder_id: i32, nozzle_id: i32) {
        for (key, value) in [("current_filament_id", filament_id), ("current_extruder_id", extruder_id), ("current_nozzle_id", nozzle_id)] {
            config.set_key_value(key, Box::new(ConfigOptionInt::with_value(value)));
        }
        config.set_key_value("nozzle_diameter_at_nozzle_id", floats(&get_nozzle_diameters_by_nozzle_id(self.print)));
        config.set_key_value("nozzle_volume_types", Box::new(ConfigOptionStrings::from_values(get_nozzle_volume_types_by_nozzle_id(self.print))));
    }

    /// GCode.cpp:4499-4517, 4906-4923: when activate_air_filtration is set on any extruder, find the highest fan speed.
    fn exhaust_fan_speed(&self, activate_key: &str, speed_key: &str) -> Option<i32> {
        if !self.m_config.boolean("support_air_filtration") {
            return None;
        }
        self.m_writer
            .extruder_ids()
            .into_iter()
            .map(|id| self.get_filament_config_index(id as i32))
            .filter(|&fi| self.m_config.bool_at("activate_air_filtration", fi) && self.m_config.bool_at(activate_key, fi))
            .map(|fi| self.m_config.int_at(speed_key, fi).max(0))
            .max()
    }

    /// GCode.cpp:4248-4393
    fn write_header(&mut self, file: &mut GCodeOutputStream, compat_first_layer_bed_temp: i32, compat_first_layer_nozzle_temp: i32) -> ExportResult<()> {
        let print = self.print;
        let config = print.config();
        let is_bbl_printers = print.is_bbl_printer();

        // Orca: Don't output Header block if BTT thumbnail is identified in the list
        if !config.string("thumbnails").contains("BTT_TFT") {
            file.write("; HEADER_BLOCK_START\n");
            // Write information on the generator.
            file.write(&format!("; generated by {} on {}\n", libslic3r::utils::header_slic3r_generated(), local_timestamp()));
            if is_bbl_printers {
                file.write(&self.tag_only(ETags::EstimatedPrintingTimePlaceholder));
            }
            // BBS: total layer number
            file.write(&self.tag_only(ETags::TotalLayerNumberPlaceholder));
            // Orca: extra check for bbl printer
            if is_bbl_printers && self.calib_mode() != CalibMode::None {
                // Don't support skipping in cali mode
                self.m_enable_exclude_object = false;
                self.m_label_objects_ids.clear();
            } else if is_bbl_printers {
                // list all label_object_id with sorted order here
                self.m_enable_exclude_object = true;
                self.m_label_objects_ids = print.instances().iter().map(|instance| instance.get_labeled_id()).collect();
                self.m_label_objects_ids.sort_unstable();

                let ids: Vec<String> = self.m_label_objects_ids.iter().map(usize::to_string).collect();
                file.writeln(&format!("; model label id: {}\n", ids.join(",")));
            }

            for key in ["filament_density", "filament_diameter"] {
                file.writeln(&format!("; {key}: {}\n", self.m_config.member(key).serialize().map_err(|e| e.to_string())?));
            }

            let mut max_height_z = -1.0;
            for object in print.objects() {
                max_height_z = cpp_max(object.layers.last().ok_or("an object of the print has no layers")?.print_z, max_height_z);
            }
            file.writeln(&format!("; max_z_height: {max_height_z:.2}\n"));

            let used_filaments: Vec<String> = print.get_slice_used_filaments(false).iter().map(|filament| (filament + 1).to_string()).collect();
            file.writeln(&format!("; filament: {}", used_filaments.join(",")));

            file.write("; HEADER_BLOCK_END\n\n");
        }

        // BBS: write global config at the beginning of gcode file because printer
        // need these config information
        // Append full config, delimited by two 'phony' configuration keys
        // CONFIG_BLOCK_START and CONFIG_BLOCK_END. The delimiters are structured
        // as configuration key / value pairs to be parsable by older versions of
        // PrusaSlicer G-code viewer.
        if is_bbl_printers && !config.boolean("gcode_skip_config_block") {
            file.write("; CONFIG_BLOCK_START\n");
            append_full_config(print, &mut file.text)?;

            // SoftFever: write compatiple image
            file.write(&format!("; first_layer_bed_temperature = {compat_first_layer_bed_temp}\n"));
            file.write(&format!("; first_layer_temperature = {compat_first_layer_nozzle_temp}\n"));
            file.write("; CONFIG_BLOCK_END\n\n");
        }

        // Belt printer: the tilt and transform settings the G-code viewer reads back, whether or not the header block is written.
        if self.is_belt() {
            self.write_belt_header(file)?;
        }

        // Write some terse information on the slicing parameters.
        let first_object = print.objects().first().ok_or("the print has no object")?;
        let layer_height = object_config(first_object).float("layer_height");
        let initial_layer_print_height = config.float("initial_layer_print_height");
        for region_id in 0..print.num_print_regions() {
            let region = print.get_print_region(region_id);
            let width = |role: FlowRole, height: f64, first_layer: bool| region.flow(first_object, role, height, first_layer).map(|flow| flow.width());
            for (name, role) in [
                ("external perimeters", FlowRole::ExternalPerimeter),
                ("perimeters", FlowRole::Perimeter),
                ("infill", FlowRole::Infill),
                ("solid infill", FlowRole::SolidInfill),
                ("top infill", FlowRole::TopSolidInfill),
            ] {
                file.write(&format!("; {name} extrusion width = {:.2}mm\n", width(role, layer_height, false)?));
            }
            if print.has_support_material() {
                file.write(&format!("; support material extrusion width = {:.2}mm\n", support_material_flow(print, first_object)?.width()));
            }
            if config.float_or_percent("initial_layer_line_width").value > 0.0 {
                file.write(&format!("; first layer extrusion width = {:.2}mm\n", width(FlowRole::Perimeter, initial_layer_print_height, true)?));
            }
            file.write("\n");
        }

        file.write("; EXECUTABLE_BLOCK_START\n");

        // SoftFever
        if self.m_enable_exclude_object {
            file.write(&self.set_object_info());
        }

        // adds tags for time estimators
        file.write(&self.tag_only(ETags::FirstLineM73Placeholder));
        Ok(())
    }

    /// GCode.cpp:3737-4243. Update output variables after the extruders were initialized.
    /// FIDELITY-NOTE: partial. The placeholders a value of the post-processing stands for (`set_deferred`, 4128-4143) hold the
    /// text of its tag; the error the C++ gives when a template computes with one is missing.
    fn set_start_placeholders(&mut self, tool_ordering: &ToolOrdering, start: &StartFilaments, has_wipe_tower: bool) -> ExportResult<()> {
        let print = self.print;
        let config = print.config();
        let (initial_extruder_id, initial_non_support_extruder_id) = (start.initial_extruder_id, start.initial_non_support_extruder_id);
        let (initial_id, initial_non_support_id) = (initial_extruder_id as i32, initial_non_support_extruder_id as i32);
        let extruder_id = self.get_extruder_id(initial_extruder_id) as i32;
        self.m_placeholder_parser_integration.init(&self.m_writer);

        // Let the start-up script prime the 1st printing tool.
        let first_filaments = match_physical_extruder_for_each_filament(&start.first_filaments, &self.m_config);
        self.set_placeholder("first_tools", ints(&first_filaments));
        self.set_placeholder("first_filaments", ints(&first_filaments));
        self.set_placeholder("initial_tool", initial_extruder_id);
        self.set_placeholder("initial_extruder", initial_extruder_id);
        // BBS
        let first_non_support_filaments = match_physical_extruder_for_each_filament(&start.first_non_support_filaments, &self.m_config);
        let first_non_support_hotends: Vec<i32> = first_non_support_filaments
            .iter()
            .map(|&id| if id < 0 { -1 } else { first_hotend_id_for_gcode_placeholder(print, id, self.get_extruder_id(id as u32) as i32) })
            .collect();
        self.set_placeholder("first_non_support_tools", ints(&first_non_support_filaments));
        self.set_placeholder("first_non_support_filaments", ints(&first_non_support_filaments));
        self.set_placeholder("first_non_support_hotend", ints(&first_non_support_hotends));
        self.set_placeholder("initial_no_support_tool", initial_non_support_extruder_id);
        self.set_placeholder("initial_no_support_extruder", initial_non_support_extruder_id);
        let non_support_extruder = self.get_extruder_id(initial_non_support_extruder_id);
        self.set_placeholder("initial_no_support_hotend", first_hotend_id_for_gcode_placeholder(print, initial_non_support_id, non_support_extruder as i32));
        self.set_placeholder("current_extruder", initial_extruder_id);
        self.set_placeholder("current_hotend", first_hotend_id_for_gcode_placeholder(print, initial_id, extruder_id));
        self.set_placeholder("current_filament_id", initial_id);
        self.set_placeholder("current_extruder_id", extruder_id);
        let initial_nozzle_id = first_nozzle_id_for_gcode_placeholder(print, initial_id, extruder_id);
        self.set_placeholder("current_nozzle_id", initial_nozzle_id);
        // Initial filament/nozzle vocabulary
        self.set_placeholder("initial_filament_id", initial_id);
        self.set_placeholder("initial_no_support_filament_id", initial_non_support_id);
        self.set_placeholder("initial_nozzle_id", initial_nozzle_id);
        self.set_placeholder("nozzle_diameter_at_nozzle_id", floats(&get_nozzle_diameters_by_nozzle_id(print)));
        self.set_placeholder("nozzle_volume_types", get_nozzle_volume_types_by_nozzle_id(print));
        // Orca: set the key for compatibilty, scalar values for the initial extruder (variant-aware)
        let fi = self.get_filament_config_index(initial_id);
        self.set_placeholder("retraction_distance_when_cut", self.m_config.float_at("retraction_distances_when_cut", fi));
        self.set_placeholder("long_retraction_when_cut", self.m_config.bool_at("long_retractions_when_cut", fi));
        self.set_placeholder("retraction_distance_when_ec", self.m_config.float_at("retraction_distances_when_ec", fi));
        self.set_placeholder("long_retraction_when_ec", self.m_config.bool_at("long_retractions_when_ec", fi));
        self.set_placeholder("temperature", ints(config.ints("nozzle_temperature")));

        // retraction_distances_when_cut (array), flush_volumetric_speeds, flush_temperatures and
        // filament_cooling_before_tower are set by update_placeholder_parser_with_variant_params()
        // with variant-aware remapping.
        for key in ["long_retractions_when_cut", "retraction_distances_when_ec", "long_retractions_when_ec"] {
            self.set_placeholder(key, ConfigOption::clone(self.m_config.member(key)));
        }

        self.set_placeholder("max_additional_fan", start.max_additional_fan as f64);
        for key in ["first_x_layer_fan_speed", "close_additional_fan_first_x_layers", "additional_fan_full_speed_layer"] {
            self.set_placeholder(key, ConfigOption::clone(self.m_config.member(key)));
        }

        // Set variable for total layer count so it can be used in custom gcode.
        self.set_placeholder("total_layer_count", self.m_layer_count);
        // Useful for sequential prints.
        self.set_placeholder("current_object_idx", 0);
        // For the start / end G-code to do the priming and final filament pull in case there is no wipe tower provided.
        self.set_placeholder("has_wipe_tower", has_wipe_tower);

        // Position where the nozzle waits to heat, just outside the wipe tower.
        let wait_pos = if has_wipe_tower { self.wipe_tower_wait_pos() } else { Vec2f::new(0., 0.) };
        // The second name of each is Bambu Studio's for the wait position, used by its profiles.
        for name in ["wipe_tower_wait_pos", "wipe_tower_center_pos"] {
            self.set_placeholder(&format!("{name}_x"), wait_pos.x as f64);
            self.set_placeholder(&format!("{name}_y"), wait_pos.y as f64);
            self.set_placeholder(&format!("{name}_valid"), has_wipe_tower);
        }
        self.set_placeholder(
            "has_single_extruder_multi_material_priming",
            print.wipe_tower_type() == WipeTowerType::Type2 && has_wipe_tower && config.boolean("single_extruder_multi_material_priming"),
        );
        self.set_placeholder("total_toolchanges", resolve_total_toolchanges(print));
        self.set_placeholder("num_extruders", config.floats("nozzle_diameter").len() as i32);
        self.set_placeholder("retract_length", ConfigOption::clone(config.member("retraction_length")));

        // Orca: support max MAXIMUM_EXTRUDER_NUMBER extruders/filaments
        let mut is_extruder_used = vec![0_u8; MAXIMUM_EXTRUDER_NUMBER.max(config.floats("filament_diameter").len())];
        for &extruder in tool_ordering.all_extruders() {
            is_extruder_used[extruder as usize] = 1;
        }
        // Orca IMEX: mark the LOGICAL filament slot each active SECONDARY carriage will load during the print. The primary is
        // intentionally SKIPPED here: its filament is already covered by tool_ordering.all_extruders() above.
        if config.boolean("is_imex") {
            if let Some(object) = print.objects().first() {
                let plate_head_map = parse_imex_head_filament_map(object_config(object).string("imex_head_filament_map"));
                let pem = config.ints("physical_extruder_map");
                let primary_physical = physical_head_of(pem, initial_extruder_id);
                for logical in imex_secondary_logical_slots(&get_imex_active_tools(print), primary_physical, &plate_head_map, pem) {
                    if let Some(used) = is_extruder_used.get_mut(logical as usize) {
                        *used = 1;
                    }
                }
            }
        }
        self.set_placeholder("is_extruder_used", bools(&is_extruder_used));

        self.set_bed_placeholders()?;

        let extruder_ids: Vec<usize> = self.m_writer.extruder_ids().into_iter().map(|id| id as usize).collect();
        let max_chamber_temp = extruder_ids.iter().map(|&id| self.m_config.int_at("chamber_temperature", id)).fold(0, i32::max);
        {
            let curr_bed_type = self.m_config.int("curr_bed_type");
            let min_temperature_vitrification = extruder_ids.iter().map(|&id| self.m_config.int_at("temperature_vitrification", id)).fold(i32::MAX, i32::min);

            let first_bed_temp = self.m_config.ints(get_bed_temp_1st_layer_key(curr_bed_type)).to_vec();
            let bed_temp = self.m_config.ints(get_bed_temp_key(curr_bed_type)).to_vec();
            self.set_placeholder("bbl_bed_temperature_gcode", false);
            self.set_placeholder("bed_temperature_initial_layer", ints(&first_bed_temp));
            self.set_placeholder("bed_temperature", ints(&bed_temp));
            self.set_placeholder("bed_temperature_initial_layer_single", self.first_layer_bed_temperature(initial_extruder_id));
            self.set_placeholder("bed_temperature_initial_layer_vector", "");
            self.set_placeholder("chamber_temperature", ConfigOption::clone(self.m_config.member("chamber_temperature")));
            self.set_placeholder("overall_chamber_temperature", max_chamber_temp);
            self.set_placeholder("chamber_minimal_temperature", ConfigOption::clone(self.m_config.member("chamber_minimal_temperature")));
            self.set_placeholder("enable_high_low_temp_mix", !print.need_check_multi_filaments_compatibility());
            self.set_placeholder("min_vitrification_temperature", min_temperature_vitrification);

            // SoftFever: support variables `first_layer_temperature` and `first_layer_bed_temperature`
            self.set_placeholder("first_layer_bed_temperature", ints(&first_bed_temp));
            self.set_placeholder("first_layer_temperature", ConfigOption::clone(self.m_config.member("nozzle_temperature_initial_layer")));
            self.set_placeholder("max_print_height", self.m_config.float("printable_height") as i32);
            self.set_placeholder("z_offset", self.m_config.float("z_offset"));
            self.set_placeholder("model_name", print.get_model_name());
            self.set_placeholder("plate_number", print.get_plate_number_formatted());
            self.set_placeholder("plate_name", print.get_plate_name());
            self.set_placeholder("first_layer_height", self.m_config.float("initial_layer_print_height"));

            let filament_is =
                |key: &str, filament: &u32, value: &str| self.m_config.string_at(key, *filament as usize) == value;
            let is_all_bbl_filament = print.get_slice_used_filaments(false).iter().all(|filament| filament_is("filament_vendor", filament, "Bambu Lab"));
            let has_tpu_in_first_layer = print.get_slice_used_filaments(true).iter().any(|filament| filament_is("filament_type", filament, "TPU"));
            self.set_placeholder("is_all_bbl_filament", is_all_bbl_filament);

            // add during_print_exhaust_fan_speed
            let during_print_exhaust_fan_speed_num: Vec<i32> =
                self.m_config.ints("during_print_exhaust_fan_speed").iter().map(|&item| (item as f64 / 100.0 * 255.0) as i32).collect();
            self.set_placeholder("during_print_exhaust_fan_speed_num", ints(&during_print_exhaust_fan_speed_num));

            // BBS: calculate the volumetric speed of outer wall. Ignore pre-object setting and multi-filament, and just use the default setting
            let outer_wall_volumetric_speed = self.get_outer_wall_volumetric_speed(
                initial_non_support_extruder_id as usize,
                self.get_filament_config_index(initial_non_support_id),
                non_support_extruder,
            )?;
            self.set_placeholder("outer_wall_volumetric_speed", outer_wall_volumetric_speed as f64);
            self.set_placeholder("has_tpu_in_first_layer", has_tpu_in_first_layer);
            if self.calib_mode() == CalibMode::PALine {
                self.set_placeholder("scan_first_layer", false);
            }
        }
        self.set_placeholder("hold_chamber_temp_for_flat_print", self.hold_chamber_temp_for_flat_print());

        for (key, tag) in [
            ("print_time_total_sec", ETags::PrintTimeTotalSecPlaceholder),
            ("print_time_day", ETags::PrintTimeDayPlaceholder),
            ("print_time_hour", ETags::PrintTimeHourPlaceholder),
            ("print_time_minute", ETags::PrintTimeMinutePlaceholder),
            ("print_time_sec", ETags::PrintTimeSecPlaceholder),
            ("used_filament_length", ETags::UsedFilamentLengthPlaceholder),
            // The final print statistics are known only after the whole G-code is generated, so they are filled in during
            // post-processing too.
            ("used_filament", ETags::UsedFilamentLengthPlaceholder),
            ("print_time", ETags::NormalPrintTimePlaceholder),
            ("normal_print_time", ETags::NormalPrintTimePlaceholder),
            ("silent_print_time", ETags::SilentPrintTimePlaceholder),
            ("total_weight", ETags::TotalWeightPlaceholder),
            ("total_cost", ETags::TotalCostPlaceholder),
            ("total_wipe_tower_cost", ETags::TotalWipeTowerCostPlaceholder),
            ("total_wipe_tower_filament", ETags::TotalWipeTowerFilamentPlaceholder),
        ] {
            let tag = self.tag(tag);
            self.m_placeholder_parser_integration.parser.set_deferred(key, &tag);
        }

        // Sync variant-mapped params into placeholder_parser before processing start gcode
        self.update_placeholder_parser_with_variant_params();

        Ok(())
    }

    /// GCode.cpp:4155-4251: the mode of independent carriages the plate prints in, its placeholders and its G-code. An unresolved
    /// mode name, and a mode without tools, fall back to Primary.
    fn set_imex_mode(&mut self, initial_extruder_id: u32) -> String {
        let print = self.print;
        let config = print.config();
        self.m_imex_parallel_mode.clear();
        self.m_imex_head_filament_map.clear();
        let mut mode = ImexMode::default();
        if let Some(object) = print.objects().first().filter(|_| config.boolean("is_imex")) {
            let object_config = object_config(object);
            let raw = object_config.string("imex_parallel_mode");
            let active_mode = if raw.is_empty() { IMEX_PRIMARY_MODE } else { raw };
            self.m_imex_head_filament_map = parse_imex_head_filament_map(object_config.string("imex_head_filament_map"));
            let resolved = find_imex_mode(config, active_mode);
            if active_mode != IMEX_PRIMARY_MODE && resolved.as_ref().map_or(true, |mode| mode.active_tools.is_empty()) {
                let message = if resolved.is_some() {
                    format!(
                        "The IDEX/IQEX mode \"{active_mode}\" has no tools assigned on the selected printer. Printing in Primary mode instead. Assign \
                         the mode's tools in Printer Settings, or pick another mode from the plate's IDEX/IQEX button."
                    )
                } else {
                    format!(
                        "This plate is set to the IDEX/IQEX mode \"{active_mode}\", which the selected printer does not define. Printing in Primary \
                         mode instead. Pick a mode from the plate's IDEX/IQEX button, or restore the mode in Printer Settings."
                    )
                };
                print.active_step_add_warning(WarningLevel::NonCritical, message, SlicingNotificationType::SlicingDefaultNotification);
                // Primary is a real row in the table (always the first one), so it may carry its own setup script.
                mode = find_imex_mode(config, IMEX_PRIMARY_MODE).unwrap_or_default();
                self.m_imex_parallel_mode = IMEX_PRIMARY_MODE.to_string();
            } else {
                self.m_imex_parallel_mode = active_mode.to_string();
                mode = resolved.unwrap_or_default();
            }
        }
        let active_mode = self.m_imex_parallel_mode.clone();
        self.set_placeholder("imex_mode", active_mode.as_str());
        self.set_placeholder("imex_mode_index", mode.index);
        self.set_placeholder("imex_mode_gcode", mode.gcode.as_str());

        // IDEX/IQEX: process mode G-code BEFORE machine_start_gcode so that any
        // {global abc = 1} declarations in the mode script are visible to machine_start_gcode.
        if mode.gcode.is_empty() {
            return String::new();
        }
        self.placeholder_parser_process("imex_mode_gcode", &mode.gcode, initial_extruder_id, None)
    }

    /// GCode.cpp:4546-4588: the pressure advance of the secondary tools of a parallel mode, which no tool change tells.
    fn imex_pressure_advance(&self, initial_extruder_id: u32) -> String {
        let pem = self.m_config.ints("physical_extruder_map");
        if !is_parallel_mode(&self.m_imex_parallel_mode) || pem.is_empty() {
            return String::new();
        }
        let config = self.print.config();
        let initial_physical = physical_head_of(pem, initial_extruder_id);
        // filament_diameter is one entry per slot and is never variant-expanded, so it is the slot-space bound
        let num_pa_filament_slots = config.floats("filament_diameter").len() as i32;
        let mut gcode = String::new();
        for tool_idx in get_imex_active_tools(self.print) {
            // Unlike the second-layer temperature loop, the primary is skipped here:
            // set_extruder() already emitted its PA with the pem tool qualifier.
            if tool_idx == initial_physical {
                continue;
            }
            let logical = resolve_filament_for_head(&self.m_imex_head_filament_map, pem, tool_idx);
            if logical < 0 || logical >= num_pa_filament_slots {
                continue;
            }
            let pa_fi = self.get_filament_config_index(logical);
            if config.bool_at("enable_pressure_advance", pa_fi) {
                gcode += &self.m_writer.set_pressure_advance(config.float_at("pressure_advance", pa_fi), tool_idx);
            }
        }
        gcode
    }

    /// GCode.cpp:4090-4126: hold chamber temp for flat print
    fn hold_chamber_temp_for_flat_print(&self) -> bool {
        let print = self.print;
        const PRINT_AREA_SUM_THRESHOLD: f64 = 40000.0; // thresholds in mm^2 and mm as units
        const PRINT_HEIGHT_THRESHOLD: f64 = 0.3;

        let mut area_sum = 0.0;
        let mut max_height = -1.0;
        let first_layer_top = print.config().float("initial_layer_print_height") + EPSILON;
        for (object_idx, object) in print.objects().iter().enumerate() {
            // object hight
            if let Some(layer) = object.layers.last() {
                if layer.print_z > max_height {
                    max_height = layer.print_z;
                }
            }
            // object area, and suport area: the live support layer keeps `support_islands` in `lslices`, a layer of
            // TreeSupport.cpp has none and keeps its base areas there
            let support_layer = object.support_layers.first().filter(|layer| !layer.support_inner_tree);
            for layer in [object.layers.first(), support_layer].into_iter().flatten() {
                if layer.print_z < first_layer_top {
                    for expoly in &layer.lslices {
                        area_sum += expoly.area();
                    }
                }
            }
            // brim area
            let mut polygons: Vec<Polygon> = Vec::new();
            print.brim(object_idx).polygons_covered_by_spacing(&mut polygons, 0.0);
            for polygon in &polygons {
                area_sum += polygon.area();
            }
        }
        max_height > 0.0 && max_height < PRINT_HEIGHT_THRESHOLD && area_sum > PRINT_AREA_SUM_THRESHOLD * 1.0e10
    }

    /// GCode.cpp:3909-4038
    fn set_bed_placeholders(&mut self) -> ExportResult<()> {
        let print = self.print;
        let config = print.config();
        let bbox_bed = BoundingBoxf::new_from_points_slice(config.points("printable_area"));
        let plate_offset = self.m_writer.get_xy_offset();
        let size = |bbox: &BoundingBoxf| Vec2d::new(bbox.max.x - bbox.min.x, bbox.max.y - bbox.min.y);
        let pair = |v: Vec2d| floats(&[v.x, v.y]);
        self.set_placeholder("print_bed_min", pair(bbox_bed.min));
        self.set_placeholder("print_bed_max", pair(bbox_bed.max));
        self.set_placeholder("print_bed_size", pair(size(&bbox_bed)));

        // Convex hull of the 1st layer extrusions, for bed leveling and placing the initial purge line.
        // It encompasses the object extrusions, support extrusions, skirt, brim, wipe tower.
        // It does NOT encompass user extrusions generated by custom G-code,
        // therefore it does NOT encompass the initial purge line.
        // It does NOT encompass MMU/MMU2 starting (wipe) areas.
        let (pts, bbox) = if self.calib_mode() == CalibMode::PALine {
            // Derive X bounds from the actual calibration geometry.
            let pattern_extents = CalibPressureAdvanceLine::new(self).print_extents(self, bbox_bed.clone());
            let mut bbox = bbox_bed.clone();
            bbox.offset(-25.0);
            bbox.min.x = cpp_max(pattern_extents.min.x, bbox.min.x);
            bbox.max.x = cpp_min(pattern_extents.max.x, bbox.max.x);
            let (min, max) = (bbox.min, bbox.max);
            (vec![Vec2d::new(min.x, min.y), Vec2d::new(max.x, min.y), Vec2d::new(max.x, max.y), Vec2d::new(min.x, max.y)], bbox)
        } else {
            let pts: Vec<Vec2d> = print.first_layer_convex_hull().points.iter().map(|pt| print.translate_point_to_print_space(pt)).collect();
            let bbox = BoundingBoxf::new_from_points_slice(&pts);
            (pts, bbox)
        };
        let mut hull = ConfigOptionPoints::new();
        hull.values = pts;
        self.set_placeholder("first_layer_print_convex_hull", Box::new(hull) as Box<dyn ConfigOption>);
        self.set_placeholder("first_layer_print_min", pair(bbox.min));
        self.set_placeholder("first_layer_print_max", pair(bbox.max));
        self.set_placeholder("first_layer_print_size", pair(size(&bbox)));

        {
            // use first layer convex_hull union with each object's bbox to check whether in head detect zone
            let scale = |v: f64| (v / scaling_factor()) as i64;
            let mut object_projections: Vec<Polygon> = Vec::new();
            for instance in print.instances() {
                let bbox = instance.get_bounding_box();
                let (min_p, max_p) = (Point::new(scale(bbox.min.x), scale(bbox.min.y)), Point::new(scale(bbox.max.x), scale(bbox.max.y)));
                object_projections.push(Polygon { points: vec![min_p, Point::new(max_p.x, min_p.y), max_p, Point::new(min_p.x, max_p.y)] });
            }
            object_projections.push(print.first_layer_convex_hull().clone());

            let project_polys = libslic3r_snapmaker::clipper_utils::union_(&object_projections[..]);
            let (offset_x, offset_y) = (scale(plate_offset.0 as f64), scale(plate_offset.1 as f64));
            let head_wrap_detect_zone = Polygon {
                points: config.points("head_wrap_detect_zone").iter().map(|point| Point::new(scale(point.x) + offset_x, scale(point.y) + offset_y)).collect(),
            };
            let in_zone = !libslic3r_snapmaker::clipper_utils::intersection_pl(&project_polys[..], &[head_wrap_detect_zone][..]).is_empty();
            self.set_placeholder("in_head_wrap_detect_zone", in_zone);
        }

        let max_print_z = print.objects().iter().flat_map(|object| &object.layers).map(|layer| layer.print_z).fold(0.0, cpp_max);
        self.set_placeholder("max_print_z", max_print_z.ceil() as i32);

        let (mut mesh_min, mut mesh_max) = (self.m_config.point("bed_mesh_min"), self.m_config.point("bed_mesh_max"));
        let mesh_margin = self.m_config.float("adaptive_bed_mesh_margin");
        mesh_min = Vec2d::new(cpp_max(mesh_min.x, bbox.min.x - mesh_margin), cpp_max(mesh_min.y, bbox.min.y - mesh_margin));
        mesh_max = Vec2d::new(cpp_min(mesh_max.x, bbox.max.x + mesh_margin), cpp_min(mesh_max.y, bbox.max.y + mesh_margin));
        self.set_placeholder("adaptive_bed_mesh_min", pair(mesh_min));
        self.set_placeholder("adaptive_bed_mesh_max", pair(mesh_max));

        let probe_distance = self.m_config.point("bed_mesh_probe_distance");
        let probe_count = |size: f64, distance: f64| ((size / cpp_max(1.0, distance)).ceil() as i32 + 1).max(3);
        let mut probe_count_x = probe_count(mesh_max.x - mesh_min.x, probe_distance.x);
        let mut probe_count_y = probe_count(mesh_max.y - mesh_min.y, probe_distance.y);
        let mut bed_mesh_algo = "bicubic";
        if probe_count_x * probe_count_y <= 6 {
            // lagrange needs up to a total of 6 mesh points
            bed_mesh_algo = "lagrange";
        } else if gcode_flavor(config) == GCodeFlavor::GcfKlipper {
            // bicubic needs 4 probe points per axis
            probe_count_x = probe_count_x.max(4);
            probe_count_y = probe_count_y.max(4);
        }
        self.set_placeholder("bed_mesh_probe_count", ints(&[probe_count_x, probe_count_y]));
        self.set_placeholder("bed_mesh_algo", bed_mesh_algo);
        // get center without wipe tower
        let mut bbox_wo_wt = BoundingBoxf::new(); // bounding box without wipe tower
        for object_idx in 0..print.objects().len() {
            let bbox = print.get_first_layer_bbox(object_idx);
            if bbox.defined {
                bbox_wo_wt.merge_bb(&BoundingBoxf { min: unscale_point(bbox.min), max: unscale_point(bbox.max), defined: true });
            }
        }
        self.set_placeholder("first_layer_center_no_wipe_tower", pair(bbox_wo_wt.center()));
        Ok(())
    }

    /// GCode.cpp:4685-4730: from an object that is finished to the one printed next.
    fn move_to_next_object(&mut self, file: &mut GCodeOutputStream, instance: &PrintInstance<'a>, finished_objects: i32, initial_extruder_id: u32) -> ExportResult<()> {
        let config = self.print.config();
        let mut prime_extruder = false;
        // Move to the origin position for the copy we're going to print.
        // This happens before Z goes down to layer 0 again, so that no collision happens hopefully.
        self.m_enable_cooling_markers = false; // we're not filtering these moves through CoolingBuffer
        self.m_avoid_crossing_perimeters.use_external_mp_once();
        // BBS. change tool before moving to origin point.
        if self.m_writer.need_toolchange(initial_extruder_id) {
            if self.m_enable_exclude_object && config.boolean("support_object_skip_flush") {
                self.m_filament_instances_code = self._encode_label_ids_to_base64(&[instance.get_labeled_id()])?;
            }
            file.write(&self.set_extruder(initial_extruder_id, config.float("initial_layer_print_height"), true, -1, false)?);
            prime_extruder = true;
        } else {
            file.write(&self.retract_default());
        }
        let mut travel_z = self.m_max_layer_z as f64 + self.m_writer.config.float_at("z_hop", self.get_filament_config_index(initial_extruder_id as i32));
        // Travel no lower than the change filament G-code left the nozzle, so purge on it doesn't hit the finished objects.
        if prime_extruder {
            travel_z = cpp_max(travel_z, self.m_writer.get_position().z);
        }
        // The change filament G-code can leave the nozzle at a different Z than the writer parsed from it, so write the Z
        // after a filament change.
        file.write(&self.m_writer.travel_to_z(travel_z, "", prime_extruder));
        file.write(&self.travel_to(Point::new(0, 0), ExtrusionRole::None, "move to origin position for next object", None));
        self.m_enable_cooling_markers = true;
        // Disable motion planner when traveling to first object point.
        self.m_avoid_crossing_perimeters.disable_once();
        // Ff we are printing the bottom layer of an object, and we have already finished
        // another one, set first layer temperatures. This happens before the Z move
        // is triggered, so machine has more time to reach such temperatures.
        self.set_placeholder("current_object_idx", finished_objects);
        let gcode = self.placeholder_parser_process("printing_by_object_gcode", config.string("printing_by_object_gcode"), initial_extruder_id, None);
        // Set first layer bed and extruder temperatures, don't wait for it to reach the temperature.
        self._print_first_layer_bed_temperature(file, &gcode, initial_extruder_id, false);
        self._print_first_layer_extruder_temperatures(file, &gcode, initial_extruder_id, false);
        file.writeln(&gcode);
        Ok(())
    }

    /// GCode.cpp:4759-4765, 4835-4838: disable power loss recovery if it was enabled earlier
    fn disable_power_loss_recovery(&self, file: &mut GCodeOutputStream) {
        let enabled = self.print.config().int("enable_power_loss_recovery") == PowerLossRecoveryMode::Enable.to_int();
        if self.m_second_layer_things_done && enabled {
            file.write(&self.m_writer.enable_power_loss_recovery(PowerLossRecoveryMode::Disable));
        }
    }

    /// GCode.cpp:5189-5380, both `process_layers`: generate the G-code of each layer, run the filters.
    /// OrcaSlicer's `process_layer()` takes `prime_extruder`, whether the filament changed before the object, and never reads it.
    fn process_layers(&mut self, what: &LayersToPrint<'_, 'a>, file: &mut GCodeOutputStream) -> ExportResult<()> {
        let layers_to_print = what.layers;
        if self.m_spiral_vase.is_some() {
            // The writer has no filament yet when the tower's priming sets it.
            let extruder = self.m_writer.filament().map_or(0, |filament| filament.extruder_id());
            let nozzle_diameter = self.m_config.float_at("nozzle_diameter", extruder) as f32;
            let max_xy_smoothing = self.m_config.float_or_percent("spiral_mode_max_xy_smoothing").get_abs_value(nozzle_diameter as f64) as f32;
            if let Some(spiral_vase) = &mut self.m_spiral_vase {
                spiral_vase.set_max_xy_smoothing(max_xy_smoothing);
            }
        }

        for (idx, (print_z, layers)) in layers_to_print.iter().enumerate() {
            let layer_tools = what.tool_ordering.tools_for_layer(*print_z);
            // GCode.cpp:5206, 5310
            self.print.live.set_status(80, &format!("Generating G-code: layer {}", idx + 1));
            // A layer that joined the tower layer below continues it.
            if what.ordering.is_some() && layer_tools.has_wipe_tower {
                if let Some(wipe_tower) = &mut self.m_wipe_tower {
                    if layer_tools.joins_wipe_tower_layer_below() {
                        wipe_tower.join_layer();
                    } else {
                        wipe_tower.next_layer();
                    }
                }
            }
            // BBS
            self.check_placeholder_parser_failed()?;
            self.print.live.throw_if_canceled().map_err(|e| e.to_string())?;
            let last_layer = idx + 1 == layers_to_print.len();
            let most_used_extruder = what.tool_ordering.most_used_extruder;
            let result = self.process_layer(layers, layer_tools, last_layer, what.ordering, most_used_extruder, what.single_object_instance_idx)?;
            self.filter_layer(result, layers_to_print.len(), file)?;
        }
        if self.m_pressure_equalizer.is_some() || self.m_pellet_pressure_equalizer.is_some() {
            // Pressure equalizer need insert empty input. Because it returns one layer back.
            // Insert NOP (no operation) layer;
            self.filter_layer(LayerResult::make_nop_layer_result(), layers_to_print.len(), file)?;
        }
        Ok(())
    }

    /// The filters of `GCode::process_layers` after the generator.
    fn filter_layer(&mut self, mut layer: LayerResult, num_layers: usize, file: &mut GCodeOutputStream) -> ExportResult<()> {
        if !layer.nop_layer_result {
            if let Some(spiral_mode) = &mut self.m_spiral_vase {
                spiral_mode.enable(layer.spiral_vase_enable);
                let last_layer = layer.layer_id == num_layers - 1;
                layer.gcode = spiral_mode.process_layer(&layer.gcode, last_layer);
            }
        }
        if let Some(pressure_equalizer) = &mut self.m_pellet_pressure_equalizer {
            layer = pressure_equalizer.process_layer(layer)?;
        } else if let Some(pressure_equalizer) = &mut self.m_pressure_equalizer {
            layer = pressure_equalizer.process_layer(layer)?;
        }
        let mut gcode = layer.gcode;
        if !layer.nop_layer_result {
            if let Some(cooling_buffer) = &mut self.m_cooling_buffer {
                let print = self.print;
                let config_index = |filament: u32, layer_id: usize| print.get_filament_config_indx(filament as i32, layer_id as i32) as usize;
                gcode = cooling_buffer.process_layer(gcode, layer.layer_id, layer.cooling_buffer_flush, &self.m_config, &config_index);
            }
        }
        let fan_speedup_time = self.m_config.float("fan_speedup_time");
        let fan_kickstart = self.m_config.float("fan_kickstart");
        if fan_speedup_time != 0.0 || fan_kickstart > 0.0 {
            let fan_mover = self.m_fan_mover.get_or_insert_with(|| {
                FanMover::new(
                    &self.m_writer,
                    (fan_speedup_time as f32).abs(),
                    self.m_config.boolean("use_relative_e_distances"),
                    self.m_config.boolean("fan_speedup_overhangs"),
                    fan_kickstart as f32,
                )
            });
            // flush as it's a whole layer
            gcode = fan_mover.process_gcode(&gcode, true);
        }
        if self.m_spiral_vase.is_none() {
            if let Some(pa_processor) = &mut self.m_pa_processor {
                gcode = pa_processor.process_layer(&gcode, &self.m_writer, &self.m_config);
            }
        }
        file.write(&gcode);
        Ok(())
    }

    /// GCode.cpp:5468-5562. Print the machine envelope G-code for the Marlin firmware based on the "machine_max_xxx"
    /// parameters. Do not process this piece of G-code by the time estimator, it already knows the values through another
    /// sources.
    fn print_machine_envelope(&mut self, file: &mut GCodeOutputStream) -> ExportResult<()> {
        let config = self.print.config();
        let flavor = gcode_flavor(config);
        let is_reprap = flavor == GCodeFlavor::GcfRepRapFirmware;
        if !(matches!(flavor, GCodeFlavor::GcfMarlinLegacy | GCodeFlavor::GcfMarlinFirmware) || is_reprap) || !config.boolean("emit_machine_limits_to_gcode") {
            return Ok(());
        }
        // Get all physical tool ids current print will use
        let used_extruders: Vec<usize> = self.m_writer.extruders().iter().map(|extruder| extruder.extruder_id()).collect();
        // Get the max limit value among used extruders
        let max_limit = |name: &str| {
            let key = format!("machine_max_{name}");
            let stride = if PRINTER_OPTIONS_WITH_VARIANT_2.contains(key.as_str()) { 2 } else { 1 };
            let values = config.floats(&key);
            // The C++ reads past a list that a printer's variants left too short, whatever lies there; here the first value stands in.
            let limit = |extruder: &usize| values.get(extruder * stride).or(values.first()).copied().unwrap_or(0.0);
            used_extruders.iter().map(limit).fold(f64::MIN, cpp_max)
        };

        let factor = if is_reprap { 60.0 } else { 1.0 }; // RRF M203 and M566 are in mm/min
        let acceleration = |name: &str| (max_limit(&format!("acceleration_{name}")) + 0.5) as i32;
        let speed = |name: &str| max_limit(&format!("speed_{name}")).mul_add(factor, 0.5) as i32;
        let jerk = |name: &str| max_limit(&format!("jerk_{name}")) * factor;
        file.write(&format!("M201 X{} Y{} Z{} E{}\n", acceleration("x"), acceleration("y"), acceleration("z"), acceleration("e")));
        file.write(&format!("M203 X{} Y{} Z{} E{}\n", speed("x"), speed("y"), speed("z"), speed("e")));

        // Now M204 - acceleration. This one is quite hairy thanks to how Marlin guys care about
        // Legacy Marlin should export travel acceleration the same as printing acceleration.
        // MarlinFirmware has the two separated.
        let travel_acc = acceleration(if flavor == GCodeFlavor::GcfMarlinLegacy { "extruding" } else { "travel" });
        let extruding = acceleration("extruding");
        let retracting = acceleration("retracting");
        file.write(&match flavor {
            GCodeFlavor::GcfRepRapFirmware => format!("M204 P{extruding} T{travel_acc} ; sets acceleration (P, T), mm/sec^2\n"),
            // New Marlin uses M204 P[print] R[retract] T[travel]
            GCodeFlavor::GcfMarlinFirmware => {
                format!("M204 P{extruding} R{retracting} T{travel_acc} ; sets acceleration (P, T) and retract acceleration (R), mm/sec^2\n")
            }
            _ => format!("M204 P{extruding} R{retracting} T{travel_acc}\n"),
        });

        let (code, unit) = if is_reprap { ("M566", "mm/min") } else { ("M205", "mm/sec") };
        file.write(&format!(
            "{code} X{:.2} Y{:.2} Z{:.2} E{:.2} ; sets the jerk limits, {unit}\n",
            jerk("x"),
            jerk("y"),
            jerk("z"),
            jerk("e")
        ));

        // New Marlin uses M205 J[mm] for junction deviation (only apply if it is > 0)
        file.write(&self.m_writer.set_junction_deviation(max_limit("junction_deviation")));

        // Orca: Override input shaping values
        if config.boolean("input_shaping_emit") && flavor != GCodeFlavor::GcfMarlinLegacy {
            let input_shaping_disable = config.int("input_shaping_type") == InputShaperType::Disable.to_int();
            let value = |key: &str| config.float(key) as f32;
            let shaper = config.opt_serialize("input_shaping_type").map_err(|e| e.to_string())?;
            file.write(&self.m_writer.set_input_shaping('X', value("input_shaping_damp_x"), value("input_shaping_freq_x"), &shaper)?);
            if !is_reprap && !input_shaping_disable {
                file.write(&self.m_writer.set_input_shaping('Y', value("input_shaping_damp_y"), value("input_shaping_freq_y"), "")?);
            }
        }
        Ok(())
    }

    /// GCode.cpp:5565-5571
    pub(super) fn get_bed_temperature(&self, extruder_id: u32, is_first_layer: bool, bed_type: i32) -> i32 {
        let bed_temp_key = if is_first_layer { get_bed_temp_1st_layer_key(bed_type) } else { get_bed_temp_key(bed_type) };
        self.m_config.int_at(bed_temp_key, extruder_id as usize)
    }

    /// GCode.cpp:5573-5584. Only the filaments printed on the first layer touch the bed, so a filament that starts higher up,
    /// such as a support interface, must not raise the bed temperature for the rest of the print.
    pub(super) fn get_highest_bed_temperature(&self, is_first_layer: bool) -> i32 {
        let bed_type = self.m_config.int("curr_bed_type");
        self.print.get_slice_used_filaments(true).iter().map(|&id| self.get_bed_temperature(id, is_first_layer, bed_type)).fold(0, i32::max)
    }

    /// The bed temperature of the first layer by `bed_temperature_formula` (3721-3723, 4025-4029, 5596-5601).
    fn first_layer_bed_temperature(&self, first_printing_extruder_id: u32) -> i32 {
        if self.m_config.int("bed_temperature_formula") == BedTempFormula::BtfHighestTemp.to_int() {
            self.get_highest_bed_temperature(true)
        } else {
            self.get_bed_temperature(first_printing_extruder_id, true, self.print.config().int("curr_bed_type"))
        }
    }

    /// GCode.cpp:5586-5618. Write 1st layer bed temperatures into the G-code.
    /// Only do that if the start G-code does not already contain any M-code controlling an extruder temperature.
    /// M140 - Set Extruder Temperature
    /// M190 - Set Extruder Temperature and Wait
    fn _print_first_layer_bed_temperature(&mut self, file: &mut GCodeOutputStream, gcode: &str, first_printing_extruder_id: u32, wait: bool) {
        // Initial bed temperature based on the first extruder.
        let bed_temp = self.first_layer_bed_temperature(first_printing_extruder_id);

        // Is the bed temperature set by the provided custom G-code?
        let (temp_set_by_gcode, _) = custom_gcode_sets_temperature(gcode, 140, 190, false);

        // Always call m_writer.set_bed_temperature() so it will set the internal "current" state of the bed temp as if
        // the custom start G-code emited these.
        let set_temp_gcode = self.m_writer.set_bed_temperature(bed_temp, wait);
        if !temp_set_by_gcode {
            file.write(&set_temp_gcode);
        }
    }

    /// GCode.cpp:5620-5663. Write 1st layer extruder temperatures into the G-code.
    /// Only do that if the start G-code does not already contain any M-code controlling an extruder temperature.
    /// M104 - Set Extruder Temperature
    /// M109 - Set Extruder Temperature and Wait
    /// RepRapFirmware: G10 Sxx
    fn _print_first_layer_extruder_temperatures(&mut self, file: &mut GCodeOutputStream, gcode: &str, first_printing_extruder_id: u32, wait: bool) {
        let config = self.print.config();
        let first_layer_temperature = |id: u32| config.int_at("nozzle_temperature_initial_layer", self.get_filament_config_index(id as i32));
        // Is the bed temperature set by the provided custom G-code?
        let include_g10 = gcode_flavor(config) == GCodeFlavor::GcfRepRapFirmware;
        let (temp_set_by_gcode, _) = custom_gcode_sets_temperature(gcode, 104, 109, include_g10);
        if temp_set_by_gcode {
            // The C++ asks the writer for the line of this temperature and throws it away; the writer keeps nothing of it.
            return;
        }
        // Custom G-code does not set the extruder temperature. Do it now.
        if has_zones(config) {
            // The same extruders as below, every zone of each.
            let one_filament = config.boolean("single_extruder_multi_material");
            let one_tool = !self.m_writer.multiple_extruders || one_filament;
            for tool_id in self.print.extruders(false) {
                if !one_filament || tool_id == first_printing_extruder_id {
                    file.write(&zone_temperatures(config, tool_id, if one_tool { -1 } else { tool_id as i32 }, true, wait, true));
                }
            }
            return;
        }
        if config.boolean("single_extruder_multi_material") {
            // Set temperature of the first printing extruder only.
            let temp = first_layer_temperature(first_printing_extruder_id);
            if temp > 0 {
                file.write(&self.m_writer.set_temperature(temp as u32, wait, first_printing_extruder_id as i32));
            }
            return;
        }
        // Set temperatures of all the printing extruders.
        for tool_id in self.print.extruders(false) {
            let mut temp = first_layer_temperature(tool_id);
            if self.m_ooze_prevention.enable && tool_id != first_printing_extruder_id {
                let idle_temperature = config.int_at("idle_temperature", tool_id as usize);
                if idle_temperature == 0 {
                    temp += config.int("standby_temperature_delta");
                } else {
                    temp = idle_temperature;
                }
            }
            if temp > 0 {
                file.write(&self.m_writer.set_temperature(temp as u32, wait, tool_id as i32));
            }
        }
    }
}

/// Time.hpp:35-37
fn local_timestamp() -> String {
    time2str_now(TimeZone::Local, TimeFormat::GCode)
}
