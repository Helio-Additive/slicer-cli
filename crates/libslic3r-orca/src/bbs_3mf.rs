//! Format/bbs_3mf.cpp of OrcaSlicer: what its `_BBS_3MF_Exporter` writes in its own way. The writer itself is
//! `libslic3r::format::bbs_3mf`.
#![allow(non_snake_case)]
use crate::g_code::sanitize_instance_name;
use crate::g_code_writer::gcode_flavor;
use crate::imex_helpers::IMEX_PRIMARY_MODE;
use crate::libslic3r_version::{SLIC3R_VERSION, SOFTFEVER_VERSION};
use crate::preset_bundle::PresetBundle;
use crate::print_config::enums::{s_keys_names_NozzleVolumeType, GCodeFlavor};
use crate::print_config::is_bbl_printer;
use libslic3r::app_slice::list_changed_over_presets;
use libslic3r::config::{ConfigOption, ConfigOptionFloat, ConfigOptionInts, ConfigOptionResolver, ConfigOptionString};
use libslic3r::config_access::ConfigAccess;
use libslic3r::engine::{engine, ProjectWriter};
use libslic3r::format::bbs_3mf::*;
use libslic3r::locales_utils::float_to_string_decimal_point;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::utils::{convert_to_full_version, xml_escape_double_quotes_attribute_value};
use libslic3r_snapmaker::preset::text;
use std::collections::BTreeSet;

/// bbs_3mf.cpp:6550-9100, src/cli_slice_export.cpp:202-229
pub static PROJECT_WRITER: ProjectWriter = ProjectWriter {
    record_changed_settings: |path, project, _embedded, given| record_changed_settings(path, project, given),
    other_content_types: concat!(
        " <Default Extension=\"jpg\" ContentType=\"image/jpeg\"/>\n",
        " <Default Extension=\"jpeg\" ContentType=\"image/jpeg\"/>\n",
        " <Default Extension=\"json\" ContentType=\"application/json\"/>\n"
    ),
    refers_to_written_pictures_only: true,
    private_metadata: true,
    application: || format!("BambuStudio-{SLIC3R_VERSION}"),
    version_after_application: Some(("OrcaSlicer", SOFTFEVER_VERSION)),
    object_file_name: |name, backup_id| format!("3D/Objects/{name}_{backup_id}.model"),
    bambu_object_data: false,
    states_auto_drop: true,
    escapes_part_settings: true,
    emboss_shape_element: "   <slic3rpe:shape",
    states_print_host: true,
    settings_indent: "\t",
    settings_version: || SLIC3R_VERSION,
    names_embedded_presets_as_the_file: false,
    filament_map_lines: plate_setting_lines,
    slice_info: Some(slice_info),
    ..ProjectWriter::BAMBU_STUDIO
};

/// src/cli_slice_export.cpp:202-229 and src/desktop_presets.cpp:806-850 `record_changed_settings`, the OrcaSlicer build: the
/// settings the project changes of the engine's own presets it names. A project whose presets the engine does not ship keeps
/// its list.
fn record_changed_settings(path: &str, project: &mut DynamicPrintConfig, given: Option<&BTreeSet<String>>) -> Result<(), String> {
    let program = std::env::current_exe().and_then(|exe| exe.canonicalize()).ok();
    let profiles = program.as_deref().and_then(|exe| engine().engine_profiles_dir(exe.parent()?));
    let profiles = profiles.ok_or("No profiles tree was found beside this binary.")?;
    let mut bundle = PresetBundle::new(&profiles).map_err(|e| e.to_string())?;
    // `project_presets_shipped` (src/cli_named_presets.cpp:206-219)
    let (printer, process) = (text(project, "printer_settings_id"), text(project, "print_settings_id"));
    let shipped = !printer.is_empty()
        && !process.is_empty()
        && bundle.printers.find_preset(&printer, false).map_err(|e| e.to_string())?.is_some()
        && bundle.prints.find_preset(&process, false).map_err(|e| e.to_string())?.is_some();
    if !shipped {
        return Ok(());
    }
    list_changed_over_presets(project, given, |copy| {
        bundle.load_config_model(path, copy)?;
        Ok(bundle.full_config()?)
    })
    .map_err(|e| e.to_string())
}

/// bbs_3mf.cpp:8498-8549, `_add_model_config_file_to_archive`: the settings of a plate no other engine's projects have, before
/// its filament map.
fn plate_setting_lines(stream: &mut String, plate_config: &DynamicPrintConfig, project_config: Option<&DynamicPrintConfig>) {
    // plate override of the skirt start point, written with a decimal point in every locale
    if let Some(angle) = plate_config.option("skirt_start_angle").and_then(|option| option.as_any().downcast_ref::<ConfigOptionFloat>()) {
        plate_metadata_line(stream, "skirt_start_angle", float_to_string_decimal_point(angle.value, -1));
    }
    let string = |key: &str| {
        plate_config.option(key).and_then(|option| option.as_any().downcast_ref::<ConfigOptionString>()).map(|option| option.value.as_str()).filter(|value| !value.is_empty())
    };
    // Mode names are user supplied free text, so the value has to be escaped for an attribute.
    if let Some(mode) = string("imex_parallel_mode").filter(|mode| *mode != IMEX_PRIMARY_MODE) {
        plate_metadata_line(stream, "imex_parallel_mode", xml_escape_double_quotes_attribute_value(mode));
    }
    if let Some(map) = string("imex_head_filament_map") {
        plate_metadata_line(stream, "imex_head_filament_map", xml_escape_double_quotes_attribute_value(map));
    }
    filament_map_lines(stream, plate_config, project_config);
}

/// PrintConfig.cpp:874-881
fn get_nozzle_volume_type_string(nozzle_volume_type: i32) -> String {
    usize::try_from(nozzle_volume_type).ok().and_then(|at| s_keys_names_NozzleVolumeType.get(at)).cloned().unwrap_or_default()
}

/// The value of an extruder, the first one's where it has none.
fn of_extruder<T: Copy>(values: &[T], extruder: i32) -> Option<T> {
    usize::try_from(extruder).ok().and_then(|at| values.get(at)).or(values.first()).copied()
}

/// bbs_3mf.cpp:8729-9018 `bool _BBS_3MF_Exporter::_add_slice_info_config_file_to_archive(...)`: the text of the file.
fn slice_info(params: &SliceInfoParams<'_>) -> Result<String, Bbs3mfException> {
    let config = params.config;
    let mut stream = String::new();
    // save slice header for debug
    slice_header_lines(
        &mut stream,
        &[
            ("X-BBL-Client-Type", "slicer"),
            ("X-BBL-Client-Version", &convert_to_full_version(SLIC3R_VERSION)),
            ("OrcaSlicer-Version", SOFTFEVER_VERSION),
        ],
    );
    let joined = |values: &[i32]| {
        let mut joined = String::new();
        add_vector(&mut joined, values);
        joined
    };
    let nozzle_diameters = config.floats("nozzle_diameter");
    let nozzle_volume_types = config.ints("nozzle_volume_type");
    let get_nozzle_diameter = |extruder: i32| of_extruder(nozzle_diameters, extruder).unwrap_or(0.);
    // `std::defaultfloat`
    let get_nozzle_diameter_str = |extruder: i32| float_to_string_decimal_point(get_nozzle_diameter(extruder), -1);
    let get_nozzle_volume_type = |extruder: i32| {
        // a type out of range is nvtStandard
        of_extruder(nozzle_volume_types, extruder).map_or(String::new(), |kind| get_nozzle_volume_type_string(if (0..=6).contains(&kind) { kind } else { 0 }))
    };
    // True when any extruder carries a cluster of interchangeable nozzles (max nozzle count > 1). Such an extruder's
    // per-nozzle diameters are not expressible in the per-extruder nozzle_diameter config, so the saved <filament>/<nozzle>
    // diameters must come from the grouping result.
    let has_multi_nozzle_extruder = config
        .option("extruder_max_nozzle_count")
        .and_then(|option| option.as_any().downcast_ref::<ConfigOptionInts>())
        .is_some_and(|counts| counts.values.iter().any(|&count| count > 1));

    for plate_data in params.plate_data_list.iter().filter(|plate_data| plate_data.is_sliced_valid) {
        stream.push_str(&format!("  <{PLATE_TAG}>\n"));
        let timelapse_type = plate_timelapse_type(plate_data, config)?;
        let filament_maps = if plate_data.filament_maps.is_empty() { config.ints("filament_map") } else { &plate_data.filament_maps };
        let dynamic_map = plate_data.nozzle_group_result.as_ref().is_some_and(|result| result.is_support_dynamic_nozzle_map());
        let has_filament_switcher = config.has("has_filament_switcher") && config.opt_bool("has_filament_switcher");
        for (key, value) in [
            (PLATE_IDX_ATTR, (plate_data.plate_index + 1).to_string()),
            (EXTRUDER_TYPE_ATTR, joined(config.ints("extruder_type"))),
            (NOZZLE_VOLUME_TYPE_ATTR, joined(nozzle_volume_types)),
            (PRINTER_MODEL_ID_ATTR, plate_data.printer_model_id.clone()),
            (NOZZLE_DIAMETERS_ATTR, config.member("nozzle_diameter").serialize().map_err(|e| Bbs3mfException(e.to_string()))?),
            (TIMELAPSE_TYPE_ATTR, timelapse_type.to_string()),
            (SLICE_PREDICTION_ATTR, plate_data.get_gcode_prediction_str()),
            (SLICE_WEIGHT_ATTR, plate_data.get_gcode_weight_str()),
            (FIRST_LAYER_TIME_ATTR, plate_data.first_layer_time.clone()),
            (OUTSIDE_ATTR, stream_boolalpha(plate_data.toolpath_outside).into()),
            (SUPPORT_USED_ATTR, stream_boolalpha(plate_data.is_support_used).into()),
            (LABEL_OBJECT_ENABLED_ATTR, stream_boolalpha(plate_data.is_label_object_enabled).into()),
            (ENABLE_FILAMENT_DYNAMIC_MAP_ATTR, stream_boolalpha(dynamic_map).into()),
            (HAS_FILAMENT_SWITCHER_ATTR, stream_boolalpha(has_filament_switcher).into()),
            (FILAMENT_MAP_ATTR, joined(filament_maps)),
        ] {
            plate_metadata_line(&mut stream, key, value);
        }
        if !plate_data.limit_filament_maps.is_empty() {
            plate_metadata_line(&mut stream, LIMIT_FILAMENT_MAP_ATTR, joined(&plate_data.limit_filament_maps));
        }

        // Orca: for non-BambuLab printers that label objects in the g-code (Klipper/Marlin/RRF via EXCLUDE_OBJECT / M486),
        // write the per-instance g-code object name so the printer can correlate objects between the 3MF and the g-code.
        let use_gcode_object_name = !is_bbl_printer(config)
            && matches!(
                gcode_flavor(config),
                GCodeFlavor::GcfKlipper | GCodeFlavor::GcfMarlinLegacy | GCodeFlavor::GcfMarlinFirmware | GCodeFlavor::GcfRepRapFirmware
            );
        let (mut gcode_object_index, mut gcode_copy_index, mut last_object_id) = (-1, 0, -1);
        for (obj_id, object, identify_id) in params.instances_of(plate_data) {
            // Advance the per-plate g-code object/copy index. objects_and_instances is sorted, so all instances of the same
            // object are contiguous.
            if obj_id != last_object_id {
                gcode_object_index += 1;
                gcode_copy_index = 0;
                last_object_id = obj_id;
            } else {
                gcode_copy_index += 1;
            }
            let object_name = if use_gcode_object_name {
                // Matches GCode::get_instance_name()
                sanitize_instance_name(&format!("{}_id_{gcode_object_index}_copy_{gcode_copy_index}", sanitize_instance_name(&object.name)))
            } else {
                object.name.clone()
            };
            slice_object_line(&mut stream, plate_data, identify_id, &object_name);
        }

        let get_nozzle_group_id = |filament_id: i32| {
            usize::try_from(filament_id).ok().and_then(|at| filament_maps.get(at)).filter(|&&extruder| extruder > 0).map_or(0, |extruder| extruder - 1)
        };
        let mut used_nozzle_groups: Vec<i32> = Vec::new();
        for it in &plate_data.slice_filaments_info {
            let nozzle_group_id = get_nozzle_group_id(it.id);
            if !used_nozzle_groups.contains(&nozzle_group_id) {
                used_nozzle_groups.push(nozzle_group_id);
            }
            let filament_nozzle_group_id = if it.group_id.is_empty() { nozzle_group_id.to_string() } else { join_int_list_comma(&it.group_id) };
            // Single-nozzle extruders: exact config diameter; clusters keep the result's rounded value.
            let diameter = if has_multi_nozzle_extruder && it.nozzle_diameter > 0. { it.nozzle_diameter } else { get_nozzle_diameter(nozzle_group_id) };
            let volume_type = if it.nozzle_volume_type.is_empty() { get_nozzle_volume_type(nozzle_group_id) } else { it.nozzle_volume_type.clone() };
            stream.push_str(&format!(
                "    <{FILAMENT_TAG} {FILAMENT_ID_TAG}=\"{}\" {FILAMENT_TRAY_INFO_ID_TAG}=\"{}\" {FILAMENT_TYPE_TAG}=\"{}\" {FILAMENT_COLOR_TAG}=\"{}\" \
                 {FILAMENT_USED_M_TAG}=\"{}\" {FILAMENT_USED_G_TAG}=\"{}\" {FILAMENT_NOZZLE_GROUP_ID_TAG}=\"{filament_nozzle_group_id}\" \
                 {FILAMENT_NOZZLE_DIAMETER_TAG}=\"{}\" {FILAMENT_NOZZLE_VOLUME_TYPE_TAG}=\"{volume_type}\" {FILAMENT_USED_FOR_OBJECT}=\"{}\" \
                 {FILAMENT_USED_FOR_SUPPORT}=\"{}\"/>\n",
                it.id + 1,
                it.filament_id,
                it.type_,
                it.color,
                stream_fixed(it.used_m as f64, 2),
                stream_fixed(it.used_g as f64, 2),
                stream_fixed(diameter, 2),
                stream_boolalpha(it.used_for_object),
                stream_boolalpha(it.used_for_support),
            ));
        }
        mixed_filament_lines(&mut stream, plate_data);
        slice_warning_lines(&mut stream, plate_data);

        // Emit the <nozzle> tags from the grouping result. Single-nozzle-per-extruder printers override the diameter with the
        // exact config value; the else is a defensive fallback for a missing result.
        let mut nozzle_line = |id: i32, extruder_id: i32, diameter: &str, volume_type: &str| {
            stream.push_str(&format!(
                "    <{NOZZLE_TAG} id=\"{id}\" extruder_id=\"{}\" nozzle_diameter=\"{diameter}\" volume_type=\"{volume_type}\"/>\n",
                extruder_id + 1
            ));
        };
        if let Some(result) = &plate_data.nozzle_group_result {
            for used_nozzle in result.get_used_nozzles_in_extruder(-1) {
                let of_config = !has_multi_nozzle_extruder && (0..nozzle_diameters.len() as i32).contains(&used_nozzle.extruder_id);
                let diameter = if of_config { get_nozzle_diameter_str(used_nozzle.extruder_id) } else { used_nozzle.diameter.clone() };
                nozzle_line(used_nozzle.group_id, used_nozzle.extruder_id, &diameter, &get_nozzle_volume_type_string(used_nozzle.volume_type as i32));
            }
        } else {
            for &group in &used_nozzle_groups {
                nozzle_line(group, group, &get_nozzle_diameter_str(group), &get_nozzle_volume_type(group));
            }
        }
        layer_filament_lines(&mut stream, plate_data);
        stream.push_str(&format!("  </{PLATE_TAG}>\n"));
    }
    stream.push_str(&format!("</{CONFIG_TAG}>\n"));
    Ok(stream)
}
