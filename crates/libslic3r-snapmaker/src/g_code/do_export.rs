//! GCode.cpp:99-220 and 2026-4117: the file as a whole, from its header to its last line.
//!
//! FIDELITY-NOTE: the C++ runs the filters of a layer (spiral vase, pressure equalizer, cooling, fan mover, adaptive
//! pressure advance) in a pipeline of threads, where a later layer may be made before an earlier one is filtered. Here
//! each layer goes through all of them before the next one is made.

use super::process_layer::chain_print_object_instances;
use super::travel::check_add_eol;
use super::Thrown;
use super::{
    role_to_string, sort_object_instances_by_model_order, unscale_point, ETags, ExportResult, GCode, GCodeOutputStream, LayerResult, LayerToPrint,
    PrintStatistics, WipeTowerIntegration, MAXIMUM_EXTRUDER_NUMBER,
};
use crate::config_access::ConfigAccess;
use crate::extruder::{cpp_max, cpp_min};
use crate::g_code_writer::{gcode_flavor, set_full_gcode_comment, GCodeWriter};
use crate::gcode::adaptive_pa_processor::AdaptivePAProcessor;
use crate::gcode::cooling_buffer::CoolingBuffer;
use crate::gcode::fan_mover::FanMover;
use crate::gcode::g_code_processor::{contains_reserved_tags, GCodeProcessor, GCodeProcessorResult};
use crate::gcode::pressure_equalizer::PressureEqualizer;
use crate::gcode::small_area_infill_flow_compensator::SmallAreaInfillFlowCompensator;
use crate::gcode::spiral_vase::SpiralVase;
use crate::gcode::tool_ordering::{ToolOrdering, NO_EXTRUDER};
use crate::print::{object_config, region_config, Print, PrintInstance};
use crate::print_config::enums::{BedType, GCodeFlavor, PrintOrder};
use crate::print_config::flow_variant::{get_config_idx, is_filament_flow_variant_option, ConfigFlowDomain, FlowValue};
use libslic3r::bounding_box::BoundingBoxf;
use libslic3r::calib::CalibMode;
use libslic3r::config::{printf_f,
    CfgResult, ConfigBase, ConfigEnum, ConfigOption, ConfigOptionBools, ConfigOptionFloat, ConfigOptionFloats, ConfigOptionInt, ConfigOptionInts,
    ConfigOptionPoints, ConfigOptionResolver, DynamicConfig,
};
use libslic3r::extrusion_entity::ExtrusionRole;
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::gcode::g_code_processor::get_gcode_last_filament;
use libslic3r::geometry::{Point, Polygon, Vec2d};
use libslic3r::libslic3r::{scaling_factor, EPSILON};
use libslic3r::placeholder_parser::PlaceholderValue;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_config::enums::{PrintSequence, PrinterStructure};
use libslic3r::print_object::PrintObject;
use libslic3r::time::{time2str_now, TimeFormat, TimeZone};
use std::fmt::Write;

/// What `GCode::do_export()` leaves: the text of the file, the processor's result and `Print::m_print_statistics`.
pub struct Exported {
    pub gcode: String,
    pub result: GCodeProcessorResult,
    pub print_statistics: PrintStatistics,
    /// `GCodeProcessorResult::label_object_enabled`
    pub label_object_enabled: bool,
    /// The extrusions of the print that the C++ has turned around.
    pub reversed: libslic3r::shortest_path::ReversedEntities,
}

/// PrintConfig.hpp:474-498
pub fn get_bed_temp_key(bed_type: i32) -> &'static str {
    match BedType::from_int(bed_type) {
        BedType::BtSuperTack => "supertack_plate_temp",
        BedType::BtPC => "cool_plate_temp",
        BedType::BtPCT => "textured_cool_plate_temp",
        BedType::BtEP => "eng_plate_temp",
        BedType::BtPEI => "hot_plate_temp",
        BedType::BtPTE => "textured_plate_temp",
        BedType::BtGESP => "graphic_effect_plate_temp",
        _ => "",
    }
}

/// PrintConfig.hpp:500-524
pub fn get_bed_temp_1st_layer_key(bed_type: i32) -> &'static str {
    match BedType::from_int(bed_type) {
        BedType::BtSuperTack => "supertack_plate_temp_initial_layer",
        BedType::BtPC => "cool_plate_temp_initial_layer",
        BedType::BtPCT => "textured_cool_plate_temp_initial_layer",
        BedType::BtEP => "eng_plate_temp_initial_layer",
        BedType::BtPEI => "hot_plate_temp_initial_layer",
        BedType::BtPTE => "textured_plate_temp_initial_layer",
        BedType::BtGESP => "graphic_effect_plate_temp_initial_layer",
        _ => "",
    }
}

/// The key of the temperatures of `bed_type`, those of PEI for a bed without its own.
fn bed_temp_key(bed_type: i32, is_first_layer: bool) -> &'static str {
    let key = if is_first_layer { get_bed_temp_1st_layer_key } else { get_bed_temp_key };
    match key(bed_type) {
        "" => key(BedType::BtPEI.to_int()),
        own => own,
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

/// GCode.cpp:2081-2152. If any reserved keyword is found, returns the first five of them with the G-code they are in.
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
fn support_material_flow(print: &Print<'_>, object: &PrintObject) -> ExportResult<Flow> {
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
    .map_err(|e| e.to_string().into())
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

/// GCode.cpp:3900-3968. Parse the custom G-code, try to find mcode_set_temp_dont_wait and mcode_set_temp_and_wait or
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

/// GCode.cpp:7197-7246
fn serialize_gcode_config_option(config: &DynamicPrintConfig, key: &str) -> CfgResult<String> {
    if matches!(key, "filament_flow_support" | "process_flow_support" | "printer_flow_support") {
        return Ok(config.strings(key).join(","));
    }

    let Some(source) = config.option(key) else { return config.opt_serialize(key) };
    if source.is_scalar() || !is_filament_flow_variant_option(key) {
        return config.opt_serialize(key);
    }

    let count = |key: &str| config.option(key).map(|_| config.ints(key).len());
    let filament_count = match count("filament_volume_type") {
        Some(count) if count > 0 => count,
        _ => count("filament_flow_step_size").unwrap_or(0),
    };
    let source_vector = source.as_vector_base();
    let source_size = source_vector.map_or(0, |vector| vector.size());
    if filament_count == 0 || source_size == 0 {
        return config.opt_serialize(key);
    }

    let selected_indices: Vec<usize> = (0..filament_count).map(|id| get_config_idx(config, ConfigFlowDomain::Filament, id as u32)).collect();
    if selected_indices.iter().any(|&index| index >= source_size) {
        return config.opt_serialize(key);
    }

    let mut selected = ConfigOption::clone(source);
    if let Some(selected_vector) = selected.as_vector_base_mut() {
        selected_vector.resize(filament_count, None)?;
        for (filament_id, &index) in selected_indices.iter().enumerate() {
            selected_vector.set_at(source, filament_id, index)?;
        }
    }
    selected.serialize()
}

/// GCode.cpp:7248-7270
fn append_full_config(print: &Print<'_>, out: &mut String) -> ExportResult<()> {
    let config = print.full_print_config();
    // Sorted list of config keys, which shall not be stored into the G-code.
    const BANNED_KEYS: [&str; 9] = [
        "compatible_printers",
        "compatible_prints",
        "print_host",
        "print_host_webui",
        "printhost_apikey",
        "printhost_cafile",
        "printhost_user",
        "printhost_password",
        "printhost_port",
    ];
    for key in ConfigBase::keys(config) {
        if BANNED_KEYS.contains(&key.as_str()) || config.member(&key).is_nil() {
            continue;
        }
        if key == "wipe_tower_x" || key == "wipe_tower_y" {
            let _ = writeln!(out, "; {key} = {:.3}", config.float_at(&key, print.get_plate_index()));
        }
        let value = if key == "extruder_colour" { config.opt_serialize("filament_colour") } else { serialize_gcode_config_option(config, &key) };
        let _ = writeln!(out, "; {key} = {}", value.map_err(|e| e.to_string())?);
    }
    Ok(())
}

/// GCode.cpp:2584-2623: how many times will change_layer() be called?
fn layer_count(print: &Print<'_>) -> u32 {
    let count = |mut zs: Vec<f64>| -> u32 {
        zs.sort_by(f64::total_cmp);
        // BBS: merge numerically very close Z values.
        zs.dedup();
        let close = zs.windows(2).filter(|pair| (pair[0] - pair[1]).abs() < EPSILON).count();
        (zs.len() - close) as u32
    };
    let zs = |object: &PrintObject| -> Vec<f64> { object.layers.iter().chain(&object.support_layers).map(|layer| layer.print_z).collect() };
    if print.config().int("print_sequence") == PrintSequence::ByObject.to_int() {
        // Add each of the object's layers separately.
        print.objects().iter().enumerate().map(|(idx, object)| print.instances_of(idx).len() as u32 * count(zs(object))).sum()
    } else {
        // Print all objects with the same print_z together.
        count(print.objects().iter().flat_map(zs).collect())
    }
}

/// GCode.cpp:2795-2817, 2846-2870: the non-support filament extruder, if the print is multi color and the initial extruder
/// is a support filament.
fn initial_non_support_extruder(config: &DynamicPrintConfig, tool_ordering: &ToolOrdering, initial_extruder_id: u32) -> u32 {
    let is_support = |extruder: u32| config.bool_at("filament_is_support", extruder as usize);
    let mut initial_non_support_extruder_id = initial_extruder_id;
    if tool_ordering.all_extruders().len() > 1 && is_support(initial_extruder_id) {
        // BBS: find the non-support filament extruder of object
        if tool_ordering.all_extruders().iter().any(|&extruder| !is_support(extruder)) {
            for layer_tools in tool_ordering.layer_tools().iter().filter(|lt| lt.has_object) {
                // The last layer with such an extruder decides.
                if let Some(&extruder) = layer_tools.extruders.iter().find(|&&extruder| !is_support(extruder)) {
                    initial_non_support_extruder_id = extruder;
                }
            }
        }
    }
    initial_non_support_extruder_id
}

/// GCode.cpp:2405-2467. Fill in print_statistics and return formatted string containing filament statistics to be
/// inserted into G-code comment section.
fn update_print_stats_and_format_filament_stats(has_wipe_tower: bool, print: &Print<'_>, writer: &GCodeWriter) -> (String, PrintStatistics) {
    let wipe_tower_data = print.wipe_tower_data();
    let mut print_statistics = PrintStatistics { total_toolchanges: wipe_tower_data.number_of_toolchanges.max(0), ..Default::default() };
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

impl<'a> GCode<'a> {
    /// GCode.cpp:2162-2327. The C++ writes to a file, has its text read by the processor on the way, and has the processor
    /// rewrite the file at the end. Here the text is kept.
    pub fn do_export(print: &'a Print<'a>) -> ExportResult<Exported> {
        let mut this = GCode::new(print)?;
        // Print.cpp 2609-2612: an object that is the same as another has the layers of that one.
        for (at, object) in print.live.objects().iter().enumerate() {
            if let Some(base) = print.live.shares_extrusions_with(at).map(|base| &print.live.objects()[base]) {
                this.m_reversed.share_layers(object.exported_extrusions(), base.exported_extrusions());
            }
        }
        this.refuse_what_is_not_ported()?;
        set_full_gcode_comment(print.config().boolean("gcode_comments"));

        // check if any custom gcode contains keywords used by the gcode processor to
        // produce time estimation and gcode toolpaths
        let validation_res = validate_custom_gcode(print);
        if !validation_res.is_empty() {
            let reports: String = validation_res.iter().map(|(source, keyword)| format!("{source}: \"{keyword}\"\n")).collect();
            eprintln!("Dangerous keywords in custom Gcode: {reports}\nThis may cause problems in g-code visualization and printing time estimation.");
        }

        // GCode.cpp:2331-2338 `DoExport::init_gcode_processor`
        let flavor = gcode_flavor(print.config());
        this.m_silent_time_estimator_enabled =
            matches!(flavor, GCodeFlavor::GcfMarlinLegacy | GCodeFlavor::GcfMarlinFirmware) && print.config().boolean("silent_mode");
        let mut processor = GCodeProcessor::new(print.is_bbl_printer());
        processor.initialize("");
        processor.reset();
        processor.apply_config(print.config());
        processor.enable_stealth_time_estimator(this.m_silent_time_estimator_enabled);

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
        let activate_long_retraction_when_cut = this.m_writer.extruder_ids().into_iter().any(|id| {
            this.m_config.bool_at("long_retractions_when_cut", id as usize) && this.m_config.float_at("retraction_distances_when_cut", id as usize) > 0.0
        });
        let result = processor.result();
        result.timelapse_warning_code = this.m_timelapse_warning_code;
        result.support_traditional_timelapse = this.m_support_traditional_timelapse;
        result.long_retraction_when_cut = activate_long_retraction_when_cut;

        // FIDELITY-NOTE: `bed_match_result` (GCode.cpp:2278-2296) is not filled in, nothing of a command line reads it.

        let gcode = processor.finalize(Some(&file.text)).ok_or("the G-code processor gave no text back")?;
        // GCodeProcessor.cpp:4900-4905
        for message in processor.print_warnings.drain(..) {
            print.live.step_warnings.add(libslic3r::print_base::StepWarning {
                message,
                message_type: libslic3r::print_base::SlicingNotificationType::SlicingDefaultNotification,
                warning_level: libslic3r::print_base::WarningLevel::Critical,
                step: print.active_step(),
                object: None,
            });
        }
        this.update_print_estimated_stats(&processor);

        let label_object_enabled = print.is_bbl_printer() && this.m_enable_exclude_object;
        Ok(Exported { gcode, result: processor.into_result(), print_statistics: this.m_print_statistics, label_object_enabled, reversed: this.m_reversed })
    }

    /// What of the C++ is not here yet: the export says so instead of writing another file than the C++ would.
    fn refuse_what_is_not_ported(&self) -> ExportResult<()> {
        let config = self.print.config();
        // The C++ gives the G-code writer a tool it does not have and stops with a memory error.
        let num_physical = config.floats("filament_diameter").len() as i32;
        for object in self.print.objects().iter().filter(|object| !object.support_layers.is_empty()) {
            let object_config = object_config(object);
            if ["support_filament", "support_interface_filament"].into_iter().any(|key| object_config.int(key) > num_physical) {
                return Err("Snapmaker Orca cannot print supports with a mixed filament: choose a loaded one for support_filament and support_interface_filament".into());
            }
        }
        Ok(())
    }

    /// GCode.cpp:2036-2079
    fn update_print_estimated_stats(&mut self, processor: &GCodeProcessor) {
        let result = processor.get_result();
        let normal_print_time = result.print_statistics.modes[0].time as f64;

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

    /// GCode.cpp:7165-7195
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

    /// GCode.cpp:2559-3550
    fn _do_export(&mut self, file: &mut GCodeOutputStream) -> ExportResult<()> {
        let print = self.print;
        let config = print.config();
        let is_bbl_printers = print.is_bbl_printer();
        let by_object = config.int("print_sequence") == PrintSequence::ByObject.to_int();

        self.m_writer.set_is_bbl_machine(is_bbl_printers);

        self.m_calib_config.clear();
        // How many times will be change_layer() called?
        // change_layer() in turn increments the progress bar status.
        self.m_layer_count = layer_count(print);

        self.m_enable_cooling_markers = true;
        self.apply_print_config(config)?;

        if config.boolean("spiral_mode") {
            self.m_spiral_vase = Some(SpiralVase::new(config));
        }

        self.m_enable_extrusion_role_markers = self.process_flow_value("max_volumetric_extrusion_rate_slope") > 0.0;
        if self.m_enable_extrusion_role_markers {
            self.m_pressure_equalizer = Some(PressureEqualizer::new(config));
        }

        if self.m_config.boolean("small_area_infill_flow_compensation") && !self.m_config.strings("small_area_infill_flow_compensation_model").is_empty() {
            self.m_small_area_infill_flow_compensator = Some(SmallAreaInfillFlowCompensator::new(config));
        }

        self.write_header(file)?;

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
        let mut initial_extruder_id = NO_EXTRUDER;
        let has_wipe_tower;
        let print_object_instances_ordering;
        let mut sequential_active = 0;
        const NOTHING_TO_PRINT: &str = "No object can be printed. Maybe too small";
        if by_object {
            // Order object instances for sequential print.
            print_object_instances_ordering = sort_object_instances_by_model_order(print);
            // Find the 1st printing object, find its tool ordering and the initial extruder ID.
            while let Some(instance) = print_object_instances_ordering.get(sequential_active) {
                tool_ordering = ToolOrdering::new_for_object(print, instance.object_idx, initial_extruder_id, false);
                tool_ordering.refuse_support_without_filament()?;
                initial_extruder_id = tool_ordering.first_extruder();
                if initial_extruder_id != NO_EXTRUDER {
                    break;
                }
                sequential_active += 1;
            }
            if initial_extruder_id == NO_EXTRUDER {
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
            tool_ordering.refuse_support_without_filament()?;
            tool_ordering.assign_custom_gcodes(print);
            let Some(&last_extruder) = tool_ordering.all_extruders().last() else {
                // No object to print was found, cancel the G-code export.
                return Err(Thrown::slicing_error(NOTHING_TO_PRINT));
            };
            has_wipe_tower = print.has_wipe_tower() && tool_ordering.has_wipe_tower();
            // Orca: support all extruder priming
            initial_extruder_id = if !is_bbl_printers && has_wipe_tower && !config.boolean("single_extruder_multi_material_priming") {
                // The priming towers will be skipped.
                last_extruder
            } else {
                // Don't skip the priming towers.
                tool_ordering.first_extruder()
            };

            // In non-sequential print, the printing extruders may have been modified by the extruder switches stored in
            // Model::custom_gcode_per_print_z. Therefore initialize the printing extruders from there.
            self.set_extruders(tool_ordering.all_extruders());
            print_object_instances_ordering = if config.int("print_order") == PrintOrder::Default.to_int() {
                // By default, order object instances using a nearest neighbor search.
                chain_print_object_instances(print.instances(), None)
            } else {
                // Otherwise same order as the object list
                sort_object_instances_by_model_order(print)
            };
        }
        let initial_non_support_extruder_id;
        let mut final_extruder_id;
        if initial_extruder_id == NO_EXTRUDER {
            // Nothing to print!
            initial_extruder_id = 0;
            initial_non_support_extruder_id = 0;
            final_extruder_id = 0;
        } else {
            // BBS: try to find the non-support filament extruder if is multi color and initial_extruder is support filament
            initial_non_support_extruder_id = initial_non_support_extruder(config, &tool_ordering, initial_extruder_id);
            final_extruder_id = tool_ordering.last_extruder();
        }

        let mut cooling_buffer = CoolingBuffer::new(&self.m_writer, &self.m_config);
        cooling_buffer.set_current_extruder(initial_extruder_id);
        self.m_cooling_buffer = Some(cooling_buffer);

        // Orca: Initialise AdaptivePA processor filter
        self.m_pa_processor = Some(AdaptivePAProcessor::new(&self.m_config, tool_ordering.all_extruders()));

        // Emit machine envelope limits for the Marlin firmware.
        self.print_machine_envelope(file);

        // Disable fan.
        if self.m_config.boolean("auxiliary_fan") && config.int_at("close_fan_the_first_x_layers", initial_extruder_id as usize) != 0 {
            file.write(&self.m_writer.set_fan(0));
            // BBS: disable additional fan
            file.write(&GCodeWriter::set_additional_fan(0));
        }

        self.set_start_placeholders(&tool_ordering, initial_extruder_id, initial_non_support_extruder_id, has_wipe_tower)?;

        let extruder_ids = self.m_writer.extruder_ids();
        let activate_chamber_temp_control = extruder_ids.iter().any(|&id| self.m_config.bool_at("activate_chamber_temp_control", id as usize));
        let max_chamber_temp = extruder_ids.iter().map(|&id| self.m_config.int_at("chamber_temperature", id as usize)).fold(0, i32::max);

        let machine_start_gcode = self.placeholder_parser_process("machine_start_gcode", config.string("machine_start_gcode"), initial_extruder_id, None);
        if gcode_flavor(config) != GCodeFlavor::GcfKlipper {
            // Set bed temperature if the start G-code does not contain any bed temp control G-codes.
            self._print_first_layer_bed_temperature(file, &machine_start_gcode, true);
            // Set extruder(s) temperature before and after start G-code.
            self._print_first_layer_extruder_temperatures(file, &machine_start_gcode, initial_extruder_id, false);
        }

        // adds tag for processor
        file.write(&self.tag_line(ETags::Role, role_to_string(ExtrusionRole::Custom)));

        // Orca: set chamber temperature at the beginning of gcode file
        if activate_chamber_temp_control && max_chamber_temp > 0 {
            file.write(&self.m_writer.set_chamber_temperature(max_chamber_temp, true)); // set chamber_temperature
        }

        // Write the custom start G-code
        file.writeln(&machine_start_gcode);

        // BBS: gcode writer doesn't know where the real position of extruder is after inserting custom gcode
        self.m_writer.set_current_position_clear(false);
        self.m_start_gcode_filament = get_gcode_last_filament(&machine_start_gcode);

        // Process filament-specific gcode.
        if is_bbl_printers {
            self._print_first_layer_extruder_temperatures(file, &machine_start_gcode, initial_extruder_id, true);
        }
        // Orca: when activate_air_filtration is set on any extruder, find and set the highest during_print_exhaust_fan_speed
        let filtered_extruders: Vec<usize> =
            extruder_ids.iter().map(|&id| id as usize).filter(|&id| self.m_config.bool_at("activate_air_filtration", id)).collect();
        let exhaust_fan_speed =
            |this: &Self, key: &str| filtered_extruders.iter().map(|&id| this.m_config.int_at(key, id)).fold(0, i32::max);
        if !filtered_extruders.is_empty() {
            file.write(&GCodeWriter::set_exhaust_fan(exhaust_fan_speed(self, "during_print_exhaust_fan_speed"), true));
        }

        // Set other general things.
        file.write(&self.preamble());

        // Calculate wiping points if needed
        self.m_ooze_prevention.enable = config.boolean("ooze_prevention") && !config.boolean("single_extruder_multi_material");

        // Collect custom seam data from all objects.
        self.m_seam_placer.init(print)?;

        // BBS: get path for change filament
        if self.m_writer.multiple_extruders {
            self.m_travel_points = get_path_of_change_filament(print);
        }

        // Orca: support extruder priming
        if is_bbl_printers || !(has_wipe_tower && config.boolean("single_extruder_multi_material_priming")) {
            // Set initial extruder only after custom start G-code.
            // Ugly hack: Do not set the initial extruder if the extruder is primed using the MMU priming towers at the edge
            // of the print bed.
            file.write(&self.set_extruder(initial_extruder_id, 0.0, false));
        }
        // BBS: set that indicates objs with brim
        self.m_object_skirt_done.clear();
        self.m_objs_with_brim = (0..print.objects().len()).filter(|&idx| !print.brim(idx).entities.is_empty()).collect();
        self.m_obj_supports_with_brim = (0..print.objects().len()).filter(|&idx| !print.support_brim(idx).entities.is_empty()).collect();
        if self.m_objs_with_brim.is_empty() && self.m_obj_supports_with_brim.is_empty() {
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
            let mut prev_object = print_object_instances_ordering[sequential_active].object_idx;
            for instance in &print_object_instances_ordering[sequential_active..] {
                let object = instance.object_idx;
                if object != prev_object || tool_ordering.first_extruder() != final_extruder_id {
                    tool_ordering = ToolOrdering::new_for_object(print, object, final_extruder_id, false);
                    tool_ordering.refuse_support_without_filament()?;
                    let new_extruder_id = tool_ordering.first_extruder();
                    if new_extruder_id == NO_EXTRUDER {
                        // Skip this object.
                        continue;
                    }
                    initial_extruder_id = new_extruder_id;
                    final_extruder_id = tool_ordering.last_extruder();
                }
                self.set_origin(unscale_point(instance.shift));

                if finished_objects > 0 {
                    self.move_to_next_object(file, finished_objects, initial_extruder_id);
                }
                // Reset the cooling buffer internal state (the current position, feed rate, accelerations).
                let position = self.m_writer.get_position();
                if let Some(cooling_buffer) = &mut self.m_cooling_buffer {
                    cooling_buffer.reset(position, &self.m_config);
                    cooling_buffer.set_current_extruder(initial_extruder_id);
                }
                // Process all layers of a single object instance (sequential mode) with a parallel pipeline:
                // Generate G-code, run the filters (vase mode, cooling buffer), run the G-code analyser
                // and export G-code into file.
                let layers: Vec<_> = Self::collect_layers_to_print(print, object)?.into_iter().map(|layer| (layer.print_z(), vec![layer])).collect();
                self.process_layers(
                    &LayersToPrint { tool_ordering: &tool_ordering, layers: &layers, ordering: None, single_object_instance_idx: Some(instance.id) },
                    file,
                )?;
                self.close_powerlost_recovery(file);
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

                if !is_bbl_printers && config.boolean("single_extruder_multi_material_priming") {
                    self.prime_extruders(file, &layers_to_print)?;
                }
            }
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
            self.close_powerlost_recovery(file);
            if self.m_wipe_tower.is_some() {
                // Purge the extruder, pull out the active filament.
                file.write(&self.wipe_tower_finalize()?);
            }
        }

        // BBS: the last retraction
        //  Write end commands to file.
        file.write(&self.retract(false, true, crate::g_code_writer::LiftType::NormalLift, ExtrusionRole::None));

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

        // Process filament-specific gcode in extruder order.
        {
            let mut end_config = DynamicConfig::default();
            end_config.set_key_value("layer_num", Box::new(ConfigOptionInt::with_value(self.m_layer_index)));
            // BBS
            end_config.set_key_value("layer_z", Box::new(ConfigOptionFloat::with_value(self.m_writer.get_position().z - self.m_config.float("z_offset"))));
            end_config.set_key_value("max_layer_z", Box::new(ConfigOptionFloat::with_value(self.m_max_layer_z as f64)));
            let active_extruder_id = self.m_writer.extruder().ok_or("no extruder is active at the end of the print")?.id();
            let end_gcodes = config.strings("filament_end_gcode");
            let filaments: Vec<u32> = if config.boolean("single_extruder_multi_material") {
                // Process the filament_end_gcode for the active filament only.
                vec![active_extruder_id]
            } else {
                (0..end_gcodes.len() as u32).collect()
            };
            for extruder_id in filaments {
                end_config.set_key_value("filament_extruder_id", Box::new(ConfigOptionInt::with_value(extruder_id as i32)));
                let end_gcode = config.string_at("filament_end_gcode", extruder_id as usize);
                file.writeln(&self.placeholder_parser_process("filament_end_gcode", end_gcode, extruder_id, Some(&end_config)));
            }
            file.writeln(&self.placeholder_parser_process("machine_end_gcode", config.string("machine_end_gcode"), active_extruder_id, Some(&end_config)));
        }
        file.write(&self.m_writer.update_progress(self.m_layer_count, self.m_layer_count, true)); // 100%
        file.write(&self.m_writer.postamble());

        if activate_chamber_temp_control && max_chamber_temp > 0 {
            file.write(&self.m_writer.set_chamber_temperature(0, false)); // close chamber_temperature
        }

        if !filtered_extruders.is_empty() {
            file.write(&GCodeWriter::set_exhaust_fan(exhaust_fan_speed(self, "complete_print_exhaust_fan_speed"), true));
        }
        // adds tags for time estimators
        file.write(&self.tag_only(ETags::LastLineM73Placeholder));
        file.write("; EXECUTABLE_BLOCK_END\n\n");

        // Get filament stats.
        let (filament_stats, print_statistics) = update_print_stats_and_format_filament_stats(has_wipe_tower, print, &self.m_writer);
        file.write(&filament_stats);
        self.m_print_statistics = print_statistics;
        self.m_print_statistics.initial_tool = initial_extruder_id;
        if !is_bbl_printers {
            file.write(&format!("; total filament used [g] = {}\n", printf_f(self.m_print_statistics.total_weight, 2)));
            file.write(&format!("; total filament cost = {}\n", printf_f(self.m_print_statistics.total_cost, 2)));
            if self.m_print_statistics.total_toolchanges > 0 {
                file.write(&format!("; total filament change = {}\n", self.m_print_statistics.total_toolchanges));
            }
            // m_layer_count is a pre-export estimate that still counts empty layers the exporter
            // skips (e.g. a cone tip landing exactly on a layer boundary), so it can overshoot;
            // m_layer_index+1 is the real number of layers written to the file.
            let layers = if crate::pin_e8f1aa0!("GCODE") { (self.m_layer_index + 1) as i64 } else { self.m_layer_count as i64 };
            file.write(&format!("; total layers count = {layers}\n"));
            file.write(&self.tag_only(ETags::EstimatedPrintingTimePlaceholder));
            file.write("\n");
            file.write("; CONFIG_BLOCK_START\n");
            append_full_config(print, &mut file.text)?;

            // SoftFever: write compatiple info
            file.write(&format!("; first_layer_bed_temperature = {}\n", self.get_bed_temperature_max(true)));
            file.write(&format!("; bed_shape = {}\n", print.full_print_config().opt_serialize("printable_area").map_err(|e| e.to_string())?));
            file.write(&format!("; first_layer_temperature = {}\n", config.flow_int("nozzle_temperature_initial_layer", ConfigFlowDomain::Filament, 0)));
            file.write(&format!("; first_layer_height = {:.3}\n", config.float("initial_layer_print_height")));

            file.write("; CONFIG_BLOCK_END\n\n");
        }
        file.write("\n");
        Ok(())
    }

    /// GCode.cpp:2644-2765
    fn write_header(&mut self, file: &mut GCodeOutputStream) -> ExportResult<()> {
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

            file.write("; HEADER_BLOCK_END\n\n");
        }

        // BBS: write global config at the beginning of gcode file because printer
        // need these config information
        // Append full config, delimited by two 'phony' configuration keys
        // CONFIG_BLOCK_START and CONFIG_BLOCK_END. The delimiters are structured
        // as configuration key / value pairs to be parsable by older versions of
        // PrusaSlicer G-code viewer.
        if is_bbl_printers {
            file.write("; CONFIG_BLOCK_START\n");
            append_full_config(print, &mut file.text)?;

            // SoftFever: write compatiple image
            file.write(&format!("; first_layer_bed_temperature = {}\n", self.get_bed_temperature_max(true)));
            file.write(&format!("; first_layer_temperature = {}\n", config.flow_int("nozzle_temperature_initial_layer", ConfigFlowDomain::Filament, 0)));
            file.write("; CONFIG_BLOCK_END\n\n");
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

    /// GCode.cpp:2909-3158. Update output variables after the extruders were initialized.
    fn set_start_placeholders(
        &mut self,
        tool_ordering: &ToolOrdering,
        initial_extruder_id: u32,
        initial_non_support_extruder_id: u32,
        has_wipe_tower: bool,
    ) -> ExportResult<()> {
        let print = self.print;
        let config = print.config();
        self.m_placeholder_parser_integration.init(&self.m_writer);
        // Let the start-up script prime the 1st printing tool.
        self.set_placeholder("initial_tool", initial_extruder_id);
        self.set_placeholder("initial_extruder", initial_extruder_id);
        // BBS
        self.set_placeholder("initial_no_support_tool", initial_non_support_extruder_id);
        self.set_placeholder("initial_no_support_extruder", initial_non_support_extruder_id);
        self.set_placeholder("current_extruder", initial_extruder_id);
        // Orca: set the key for compatibilty
        self.set_placeholder("retraction_distance_when_cut", self.m_config.float_at("retraction_distances_when_cut", initial_extruder_id as usize));
        // `ConfigOptionBools::get_at()` is an unsigned char, which takes `set(const std::string &key, int value)`.
        self.set_placeholder("long_retraction_when_cut", i32::from(self.m_config.bool_at("long_retractions_when_cut", initial_extruder_id as usize)));
        let filament_count = config.strings("filament_type").len() as u32;
        let of_filaments = |key: &str| -> Vec<i32> { (0..filament_count).map(|id| config.flow_int(key, ConfigFlowDomain::Filament, id)).collect() };
        let temperature = of_filaments("nozzle_temperature");
        let first_layer_temperature = of_filaments("nozzle_temperature_initial_layer");
        self.set_placeholder("temperature", ints(&temperature));
        self.set_placeholder("nozzle_temperature", ints(&temperature));

        self.set_placeholder("retraction_distances_when_cut", ConfigOption::clone(self.m_config.member("retraction_distances_when_cut")));
        self.set_placeholder("long_retractions_when_cut", ConfigOption::clone(self.m_config.member("long_retractions_when_cut")));
        // Set variable for total layer count so it can be used in custom gcode.
        self.set_placeholder("total_layer_count", self.m_layer_count);
        // Useful for sequential prints.
        self.set_placeholder("current_object_idx", 0);
        // For the start / end G-code to do the priming and final filament pull in case there is no wipe tower provided.
        self.set_placeholder("has_wipe_tower", has_wipe_tower);
        self.set_placeholder(
            "has_single_extruder_multi_material_priming",
            !print.is_bbl_printer() && has_wipe_tower && config.boolean("single_extruder_multi_material_priming"),
        );
        // Check for negative toolchanges (single extruder mode) and set to 0 (no tool change).
        self.set_placeholder("total_toolchanges", print.wipe_tower_data().number_of_toolchanges.max(0));
        self.set_placeholder("num_extruders", config.floats("nozzle_diameter").len() as i32);
        self.set_placeholder("retract_length", ConfigOption::clone(config.member("retraction_length")));

        // Orca: support max MAXIMUM_EXTRUDER_NUMBER extruders/filaments
        let mut is_extruder_used = vec![0_u8; MAXIMUM_EXTRUDER_NUMBER.max(config.floats("filament_diameter").len())];
        for &extruder in tool_ordering.all_extruders() {
            is_extruder_used[extruder as usize] = 1;
        }
        self.set_placeholder("is_extruder_used", bools(&is_extruder_used));

        self.set_bed_placeholders()?;

        {
            let curr_bed_type = self.m_config.int("curr_bed_type");
            // Some bed types (for example newly added btGESP) may not have dedicated temp options in old presets.
            // Fallback to PEI temps to avoid null-dereference during slicing placeholder setup.
            let first_bed_temp = self.m_config.ints(bed_temp_key(curr_bed_type, true)).to_vec();
            let bed_temp = self.m_config.ints(bed_temp_key(curr_bed_type, false)).to_vec();
            self.set_placeholder("bbl_bed_temperature_gcode", false);
            self.set_placeholder("bed_temperature_initial_layer", ints(&first_bed_temp));
            self.set_placeholder("bed_temperature", ints(&bed_temp));
            // BBS: the single bed temperature value accommodates the highest-temperature filament of the print
            // (max over all used extruders instead of the initial extruder only).
            let first_bed_temp_at = |id: u32| *first_bed_temp.get(id as usize).unwrap_or(&first_bed_temp[0]);
            let bed_temp_single = print.extruders(false).into_iter().map(first_bed_temp_at).fold(0, i32::max);
            self.set_placeholder("bed_temperature_initial_layer_single", bed_temp_single);
            self.set_placeholder("bed_temperature_initial_layer_vector", "");
            self.set_placeholder("chamber_temperature", ConfigOption::clone(self.m_config.member("chamber_temperature")));
            let extruder_ids = self.m_writer.extruder_ids();
            let max_chamber_temp = extruder_ids.into_iter().map(|id| self.m_config.int_at("chamber_temperature", id as usize)).fold(0, i32::max);
            self.set_placeholder("overall_chamber_temperature", max_chamber_temp);

            // SoftFever: support variables `first_layer_temperature` and `first_layer_bed_temperature`
            self.set_placeholder("first_layer_bed_temperature", ints(&first_bed_temp));
            self.set_placeholder("first_layer_temperature", ints(&first_layer_temperature));
            self.set_placeholder("nozzle_temperature_initial_layer", ints(&first_layer_temperature));
            self.set_placeholder("max_print_height", self.m_config.float("printable_height") as i32);
            self.set_placeholder("z_offset", self.m_config.float("z_offset"));
            self.set_placeholder("model_name", print.get_model_name());
            self.set_placeholder("plate_number", print.get_plate_number_formatted());
            self.set_placeholder("plate_name", print.get_plate_name());
            self.set_placeholder("first_layer_height", self.m_config.float("initial_layer_print_height"));

            // add during_print_exhaust_fan_speed
            let during_print_exhaust_fan_speed_num: Vec<i32> =
                self.m_config.ints("during_print_exhaust_fan_speed").iter().map(|&item| (item as f64 / 100.0 * 255.0) as i32).collect();
            self.set_placeholder("during_print_exhaust_fan_speed_num", ints(&during_print_exhaust_fan_speed_num));

            // calculate the volumetric speed of outer wall. Ignore per-object setting and multi-filament, and just use the
            // default setting
            let filament_max_volumetric_speed =
                self.m_config.flow_float("filament_max_volumetric_speed", ConfigFlowDomain::Filament, initial_non_support_extruder_id) as f32;
            let nozzle_diameter = self.m_config.float_at("nozzle_diameter", initial_non_support_extruder_id as usize);
            let width = |config: &DynamicPrintConfig, key: &str| config.float_or_percent(key).get_abs_value(nozzle_diameter) as f32;
            let mut outer_wall_line_width = width(print.default_region_config(), "outer_wall_line_width");
            if outer_wall_line_width == 0.0 {
                let default_line_width = width(print.default_object_config(), "line_width");
                outer_wall_line_width = if default_line_width == 0.0 { nozzle_diameter as f32 } else { default_line_width };
            }
            let outer_wall_flow =
                Flow::new(outer_wall_line_width as f64, self.m_config.float("layer_height") as f32 as f64, nozzle_diameter as f32 as f64)?;
            let process_idx = get_config_idx(&self.m_config, ConfigFlowDomain::Process, initial_non_support_extruder_id);
            let outer_wall_speed = print.default_region_config().float_at("outer_wall_speed", process_idx) as f32;
            let mut outer_wall_volumetric_speed = (outer_wall_speed as f64 * outer_wall_flow.mm3_per_mm()?) as f32;
            if outer_wall_volumetric_speed > filament_max_volumetric_speed {
                outer_wall_volumetric_speed = filament_max_volumetric_speed;
            }
            self.set_placeholder("outer_wall_volumetric_speed", outer_wall_volumetric_speed as f64);
        }
        if self.calib_mode() == CalibMode::PALine {
            self.set_placeholder("scan_first_layer", false);
        }

        // Compute chamber cooling mode based on all filaments used on this plate.
        const CHAMBER_COOLING_KEEP_WARM: i32 = 0;
        const CHAMBER_COOLING_WEAK: i32 = 1;
        const CHAMBER_COOLING_STRONG: i32 = 2;
        const VITRIFICATION_STRONG_COOL: i32 = 50; // <= 50: trigger strong cooling
        const VITRIFICATION_WEAK_COOL: i32 = 70; // <= 70: trigger weak cooling (and > 50)
        let mut chamber_cooling_mode = CHAMBER_COOLING_KEEP_WARM;
        for &extruder in tool_ordering.all_extruders() {
            if !self.m_config.bool_at("filament_is_high_temperature", extruder as usize) {
                let vitrification = self.m_config.int_at("temperature_vitrification", extruder as usize);
                if vitrification <= VITRIFICATION_STRONG_COOL {
                    chamber_cooling_mode = CHAMBER_COOLING_STRONG;
                    break;
                } else if vitrification <= VITRIFICATION_WEAK_COOL {
                    chamber_cooling_mode = CHAMBER_COOLING_WEAK;
                }
            }
        }
        self.set_placeholder("chamber_cooling_mode", chamber_cooling_mode);
        Ok(())
    }

    /// GCode.cpp:2964-3053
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
            let mut bbox = bbox_bed.clone();
            bbox.offset(-25.0);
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

            let project_polys = crate::clipper_utils::union_(&object_projections[..]);
            let (offset_x, offset_y) = (scale(plate_offset.0 as f64), scale(plate_offset.1 as f64));
            let head_wrap_detect_zone = Polygon {
                points: config.points("head_wrap_detect_zone").iter().map(|point| Point::new(scale(point.x) + offset_x, scale(point.y) + offset_y)).collect(),
            };
            let in_zone = !crate::clipper_utils::intersection_pl(&project_polys[..], &[head_wrap_detect_zone][..]).is_empty();
            self.set_placeholder("in_head_wrap_detect_zone", in_zone);
        }

        let (mut mesh_min, mut mesh_max) = (self.m_config.point("bed_mesh_min"), self.m_config.point("bed_mesh_max"));
        let mesh_margin = self.m_config.float("adaptive_bed_mesh_margin");
        mesh_min = Vec2d::new(cpp_max(mesh_min.x, bbox.min.x - mesh_margin), cpp_max(mesh_min.y, bbox.min.y - mesh_margin));
        mesh_max = Vec2d::new(cpp_min(mesh_max.x, bbox.max.x + mesh_margin), cpp_min(mesh_max.y, bbox.max.y + mesh_margin));
        self.set_placeholder("adaptive_bed_mesh_min", pair(mesh_min));
        self.set_placeholder("adaptive_bed_mesh_max", pair(mesh_max));

        let probe_distance = self.m_config.point("bed_mesh_probe_distance");
        let probe_count = |size: f64, distance: f64| ((size / cpp_max(1.0, distance)).ceil() as i32).max(3);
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

    /// GCode.cpp:3315-3345: from an object that is finished to the one printed next.
    fn move_to_next_object(&mut self, file: &mut GCodeOutputStream, finished_objects: i32, initial_extruder_id: u32) {
        let config = self.print.config();
        // Move to the origin position for the copy we're going to print.
        // This happens before Z goes down to layer 0 again, so that no collision happens hopefully.
        self.m_enable_cooling_markers = false; // we're not filtering these moves through CoolingBuffer
        self.m_avoid_crossing_perimeters.use_external_mp_once();
        // BBS. change tool before moving to origin point.
        if self.m_writer.need_toolchange(initial_extruder_id) {
            file.write(&self.set_extruder(initial_extruder_id, config.float("initial_layer_print_height"), true));
        } else {
            file.write(&self.retract_default());
        }
        file.write(&self.m_writer.travel_to_z(self.m_max_layer_z as f64, "", false));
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
        self._print_first_layer_bed_temperature(file, &gcode, false);
        self._print_first_layer_extruder_temperatures(file, &gcode, initial_extruder_id, false);
        file.writeln(&gcode);
    }

    /// GCode.cpp:3354-3360, 3426-3432
    fn close_powerlost_recovery(&self, file: &mut GCodeOutputStream) {
        if self.is_bbl_printer() && self.m_second_layer_things_done {
            file.write("; close powerlost recovery\n");
            file.write("M1003 S0\n");
        }
    }

    /// GCode.cpp:3568-3768, both `process_layers`: generate the G-code of each layer, run the filters.
    fn process_layers(&mut self, what: &LayersToPrint<'_, 'a>, file: &mut GCodeOutputStream) -> ExportResult<()> {
        let layers_to_print = what.layers;
        if self.m_spiral_vase.is_some() {
            let nozzle_diameter = self.m_config.float_at("nozzle_diameter", self.m_writer.extruder_id_or_0() as usize) as f32;
            let max_xy_smoothing = self.m_config.float_or_percent("spiral_mode_max_xy_smoothing").get_abs_value(nozzle_diameter as f64) as f32;
            if let Some(spiral_vase) = &mut self.m_spiral_vase {
                spiral_vase.set_max_xy_smoothing(max_xy_smoothing);
            }
        }

        for (idx, (print_z, layers)) in layers_to_print.iter().enumerate() {
            let layer_tools = what.tool_ordering.tools_for_layer(*print_z);
            self.print.live.set_status(80, &format!("Generating G-code: layer {}", idx + 1));
            if what.ordering.is_some() && layer_tools.has_wipe_tower {
                if let Some(wipe_tower) = &mut self.m_wipe_tower {
                    wipe_tower.next_layer();
                }
            }
            // BBS
            self.check_placeholder_parser_failed()?;
            self.print.live.throw_if_canceled().map_err(|e| e.to_string())?;
            let result = self.process_layer(layers, layer_tools, idx + 1 == layers_to_print.len(), what.ordering, what.single_object_instance_idx)?;
            self.filter_layer(result, layers_to_print.len(), file)?;
        }
        if self.m_pressure_equalizer.is_some() {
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
        if let Some(pressure_equalizer) = &mut self.m_pressure_equalizer {
            layer = pressure_equalizer.process_layer(layer)?;
        }
        let mut gcode = layer.gcode;
        if !layer.nop_layer_result {
            if let Some(cooling_buffer) = &mut self.m_cooling_buffer {
                gcode = cooling_buffer.process_layer(gcode, layer.layer_id, layer.cooling_buffer_flush, &self.m_config);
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

    /// GCode.cpp:3970-4016. Print the machine envelope G-code for the Marlin firmware based on the "machine_max_xxx"
    /// parameters. Do not process this piece of G-code by the time estimator, it already knows the values through another
    /// sources.
    fn print_machine_envelope(&mut self, file: &mut GCodeOutputStream) {
        let config = self.print.config();
        let flavor = gcode_flavor(config);
        let is_reprap = flavor == GCodeFlavor::GcfRepRapFirmware;
        if !(matches!(flavor, GCodeFlavor::GcfMarlinLegacy | GCodeFlavor::GcfMarlinFirmware) || is_reprap) || !config.boolean("emit_machine_limits_to_gcode") {
            return;
        }
        let factor = if is_reprap { 60.0 } else { 1.0 }; // RRF M203 and M566 are in mm/min
        let front = |name: &str| config.floats(&format!("machine_max_{name}"))[0];
        let acceleration = |name: &str| (front(&format!("acceleration_{name}")) + 0.5) as i32;
        let speed = |name: &str| front(&format!("speed_{name}")).mul_add(factor, 0.5) as i32;
        let jerk = |name: &str| front(&format!("jerk_{name}")) * factor;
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
        file.write(&self.m_writer.set_junction_deviation(self.m_config.floats("machine_max_junction_deviation")[0]));
    }

    /// GCode.cpp:4018-4028
    pub(super) fn get_bed_temperature(&self, extruder_id: u32, is_first_layer: bool, bed_type: i32) -> i32 {
        // Fall back to PEI temps for bed types without dedicated temp options (e.g. btDefault),
        // mirroring the placeholder setup in _do_export.
        self.m_config.int_at(bed_temp_key(bed_type, is_first_layer), extruder_id as usize)
    }

    /// GCode.cpp:4030-4041. Max bed temperature over all used extruders (object/support/wipe tower/brim-introduced
    /// extruders), so a compatible mixed print (e.g. PLA 65C + TPU 35C) always runs the highest bed temperature.
    /// A value of 0 means the filament does not support the current bed type, and is naturally skipped by max().
    pub(super) fn get_bed_temperature_max(&self, is_first_layer: bool) -> i32 {
        let bed_type = self.print.config().int("curr_bed_type");
        self.print.extruders(false).into_iter().map(|id| self.get_bed_temperature(id, is_first_layer, bed_type)).fold(0, i32::max)
    }

    /// GCode.cpp:4043-4063. Write 1st layer bed temperatures into the G-code.
    /// Only do that if the start G-code does not already contain any M-code controlling an extruder temperature.
    /// M140 - Set Extruder Temperature
    /// M190 - Set Extruder Temperature and Wait
    fn _print_first_layer_bed_temperature(&mut self, file: &mut GCodeOutputStream, gcode: &str, wait: bool) {
        // BBS: bed temperature accommodates the highest-temperature filament of the print
        // (max over all used extruders instead of the first printing extruder only).
        let bed_temp = self.get_bed_temperature_max(true);

        // Is the bed temperature set by the provided custom G-code?
        let (temp_set_by_gcode, _) = custom_gcode_sets_temperature(gcode, 140, 190, false);

        // Always call m_writer.set_bed_temperature() so it will set the internal "current" state of the bed temp as if
        // the custom start G-code emited these.
        let set_temp_gcode = self.m_writer.set_bed_temperature(bed_temp, wait);
        if !temp_set_by_gcode {
            file.write(&set_temp_gcode);
        }
    }

    /// GCode.cpp:4065-4117. Write 1st layer extruder temperatures into the G-code.
    /// Only do that if the start G-code does not already contain any M-code controlling an extruder temperature.
    /// M104 - Set Extruder Temperature
    /// M109 - Set Extruder Temperature and Wait
    /// RepRapFirmware: G10 Sxx
    fn _print_first_layer_extruder_temperatures(&mut self, file: &mut GCodeOutputStream, gcode: &str, first_printing_extruder_id: u32, wait: bool) {
        let config = self.print.config();
        let first_layer_temperature = |tool_id: u32| config.flow_int("nozzle_temperature_initial_layer", ConfigFlowDomain::Filament, tool_id);
        // Is the bed temperature set by the provided custom G-code?
        let include_g10 = gcode_flavor(config) == GCodeFlavor::GcfRepRapFirmware;
        let (temp_set_by_gcode, _) = custom_gcode_sets_temperature(gcode, 104, 109, include_g10);
        if temp_set_by_gcode {
            // The C++ asks the writer for the line of this temperature and throws it away; the writer keeps nothing of it.
            return;
        }
        // Custom G-code does not set the extruder temperature. Do it now.
        if config.boolean("single_extruder_multi_material") {
            // Set temperature of the first printing extruder only.
            let temp = first_layer_temperature(first_printing_extruder_id);
            if temp > 0 {
                file.write(&self.m_writer.set_temperature(temp as u32, wait, first_printing_extruder_id as i32));
            }
            return;
        }
        // Set temperatures of all the printing extruders.
        let mut target = None;
        for tool_id in self.print.extruders(false) {
            let mut is_active = true;
            let mut temp = first_layer_temperature(tool_id);
            if config.boolean("ooze_prevention") && tool_id != first_printing_extruder_id {
                is_active = false;
                let idle_temperature = config.int_at("idle_temperature", tool_id as usize);
                if idle_temperature == 0 {
                    temp += config.int("standby_temperature_delta");
                } else {
                    temp = idle_temperature;
                }
            }
            if temp > 0 {
                if is_active {
                    target = Some((temp, tool_id));
                } else {
                    file.write(&self.m_writer.set_temperature(temp as u32, wait, tool_id as i32));
                }
            }
        }
        if let Some((temp, tool_id)) = target {
            file.write(&self.m_writer.set_temperature(temp as u32, wait, tool_id as i32));
        }
    }
}

/// Time.hpp:35-37
fn local_timestamp() -> String {
    time2str_now(TimeZone::Local, TimeFormat::GCode)
}
