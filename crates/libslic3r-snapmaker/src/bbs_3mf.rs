//! Format/bbs_3mf.cpp of Snapmaker Orca: what its `_BBS_3MF_Exporter` writes in its own way. The writer itself is
//! `libslic3r::format::bbs_3mf`.
use crate::libslic3r_version::{snapmaker_version, SLIC3R_VERSION};
use crate::preset::text;
use crate::preset_bundle::PresetBundle;
use libslic3r::app_slice::list_changed_over_presets;
use libslic3r::config_access::ConfigAccess;
use libslic3r::engine::{engine, ProjectWriter};
use libslic3r::format::bbs_3mf::*;
use libslic3r::geometry::geometry::{eigen, Transform3d, Vec3d};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::semver::Semver;
use libslic3r::utils::convert_to_full_version;
use std::collections::BTreeSet;

/// bbs_3mf.cpp:5770-8060, src/cli_slice_export.cpp:202-229
pub static PROJECT_WRITER: ProjectWriter = ProjectWriter {
    record_changed_settings: |path, project, _embedded, given| record_changed_settings(path, project, given),
    no_light_picture_counts_as_main: true,
    cover_thumbnail_types: [
        "http://schemas.snapmaker.com/package/2026/cover-thumbnail-middle",
        "http://schemas.snapmaker.com/package/2026/cover-thumbnail-small",
    ],
    gcode_type: "http://schemas.snapmaker.com/package/2026/gcode",
    own_namespace: "",
    private_metadata: true,
    drops_metadata_of: &["BambuStudio:", "bamboo_slicer:"],
    application: || format!("Snapmaker_Orca-{}", snapmaker_version()),
    version_key: "Snapmaker_Orca:3mfVersion",
    object_file_name: |name, backup_id| format!("3D/Objects/{name}_{backup_id}.model"),
    bambu_object_data: false,
    source_paths_as_stated: true,
    emboss_shape_element: "   <slic3rpe:shape",
    layer_heights_by_object_id: true,
    states_print_host: true,
    plate_states_first_layer_time: false,
    settings_version: snapmaker_version,
    names_embedded_presets_as_the_file: false,
    may_store_assembly,
    filament_map_lines,
    slice_info: Some(slice_info),
    writes_filament_sequence: false,
    ..ProjectWriter::BAMBU_STUDIO
};

/// src/cli_slice_export.cpp:202-229 and src/desktop_presets.cpp:806-850 `record_changed_settings`, the Snapmaker Orca build:
/// the settings the project changes of the engine's own presets it names. A project whose presets the engine does not ship
/// keeps its list.
fn record_changed_settings(path: &str, project: &mut DynamicPrintConfig, given: Option<&BTreeSet<String>>) -> Result<(), String> {
    let program = std::env::current_exe().and_then(|exe| exe.canonicalize()).ok();
    let profiles = program.as_deref().and_then(|exe| engine().engine_profiles_dir(exe.parent()?));
    let profiles = profiles.ok_or("No profiles tree was found beside this binary.")?;
    let mut bundle = PresetBundle::new(&profiles).map_err(|e| e.to_string())?;
    // `project_presets_shipped` (src/cli_named_presets.cpp:206-213)
    let (printer, process) = (text(project, "printer_settings_id"), text(project, "print_settings_id"));
    let shipped = !printer.is_empty()
        && !process.is_empty()
        && bundle.printers.shipped_or_renamed(&printer).map_err(|e| e.to_string())?
        && bundle.prints.shipped_or_renamed(&process).map_err(|e| e.to_string())?;
    if !shipped {
        return Ok(());
    }
    list_changed_over_presets(project, given, |copy| {
        bundle.load_config_model(path, copy, &Semver::parse(SLIC3R_VERSION).unwrap_or_default())?;
        Ok(bundle.full_config()?)
    })
    .map_err(|e| e.to_string())
}

/// Model.cpp:507-520 `bool assemble_transform_is_sane(const Transform3d& transform)` with bbs_3mf.cpp:7888-7903: never persist
/// corrupted assemble data.
pub(crate) fn may_store_assembly(transform: &Transform3d, offset: &Vec3d) -> bool {
    /// Model.hpp
    const ASSEMBLY_TRANSFORM_SANITY_LIMIT: f64 = 1e6;
    let within = |values: &Vec3d| values.iter().all(|value| value.abs() <= ASSEMBLY_TRANSFORM_SANITY_LIMIT);
    let (linear, translation) = (eigen::linear(transform), eigen::translation(transform));
    if !linear.iter().chain(translation.iter()).all(|value| value.is_finite()) || !within(&translation) {
        return false;
    }
    // Bound the overall scale before decomposition, then reject collapsed axes and linearly dependent columns.
    let linear_norm = linear.iter().map(|value| value * value).sum::<f64>().sqrt();
    if linear_norm <= 1e-6 || linear_norm >= 1e6 {
        return false;
    }
    let (_, _, singular_values) = eigen::jacobi_svd3(&linear);
    singular_values.iter().all(|&value| value > 1e-6) && within(offset)
}

/// Orca hack: for now, all filaments are mapped to extruder 1
fn every_filament_on_extruder_one(config: &DynamicPrintConfig) -> String {
    vec!["1"; config.strings("filament_colour").len()].join(" ")
}

/// bbs_3mf.cpp:7784-7798, `_add_model_config_file_to_archive`.
fn filament_map_lines(stream: &mut String, _plate_config: &DynamicPrintConfig, project_config: Option<&DynamicPrintConfig>) {
    plate_metadata_line(stream, FILAMENT_MAP_MODE_ATTR, "Auto For Flush");
    plate_metadata_line(stream, FILAMENT_MAP_ATTR, project_config.map(every_filament_on_extruder_one).unwrap_or_default());
}

/// bbs_3mf.cpp:7940-8049 `bool _BBS_3MF_Exporter::_add_slice_info_config_file_to_archive(...)`: the text of the file.
fn slice_info(params: &SliceInfoParams<'_>) -> Result<String, Bbs3mfException> {
    let config = params.config;
    let mut stream = String::new();
    // save slice header for debug
    slice_header_lines(&mut stream, &[("X-SM-Client-Type", "slicer"), ("X-SM-Client-Version", &convert_to_full_version(snapmaker_version()))]);
    for plate_data in params.plate_data_list.iter().filter(|plate_data| plate_data.is_sliced_valid) {
        stream.push_str(&format!("  <{PLATE_TAG}>\n"));
        for (key, value) in [
            (PLATE_IDX_ATTR, (plate_data.plate_index + 1).to_string()),
            (PRINTER_MODEL_ID_ATTR, plate_data.printer_model_id.clone()),
            (NOZZLE_DIAMETERS_ATTR, plate_data.nozzle_diameters.clone()),
            (TIMELAPSE_TYPE_ATTR, plate_timelapse_type(plate_data, config)?.to_string()),
            (SLICE_PREDICTION_ATTR, plate_data.get_gcode_prediction_str()),
            (SLICE_WEIGHT_ATTR, plate_data.get_gcode_weight_str()),
            (OUTSIDE_ATTR, stream_boolalpha(plate_data.toolpath_outside).into()),
            (SUPPORT_USED_ATTR, stream_boolalpha(plate_data.is_support_used).into()),
            (LABEL_OBJECT_ENABLED_ATTR, stream_boolalpha(plate_data.is_label_object_enabled).into()),
            (FILAMENT_MAP_ATTR, every_filament_on_extruder_one(config)),
        ] {
            plate_metadata_line(&mut stream, key, value);
        }
        for (_, object, identify_id) in params.instances_of(plate_data) {
            slice_object_line(&mut stream, plate_data, identify_id, &object.name);
        }
        for it in &plate_data.slice_filaments_info {
            stream.push_str(&format!(
                "    <{FILAMENT_TAG} {FILAMENT_ID_TAG}=\"{}\" {FILAMENT_TRAY_INFO_ID_TAG}=\"{}\" {FILAMENT_TYPE_TAG}=\"{}\" {FILAMENT_COLOR_TAG}=\"{}\" \
                 {FILAMENT_USED_M_TAG}=\"{}\" {FILAMENT_USED_G_TAG}=\"{}\" />\n",
                it.id + 1,
                it.filament_id,
                it.type_,
                it.color,
                stream_fixed(it.used_m as f64, 2),
                stream_fixed(it.used_g as f64, 2),
            ));
        }
        slice_warning_lines(&mut stream, plate_data);
        stream.push_str(&format!("  </{PLATE_TAG}>\n"));
    }
    stream.push_str(&format!("</{CONFIG_TAG}>\n"));
    Ok(stream)
}
