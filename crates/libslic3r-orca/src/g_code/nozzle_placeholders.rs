//! GCode.cpp:213-319: what the placeholders of the hotends and nozzles say.

use crate::print::Print;
use crate::print_config::enums::NozzleVolumeType;
use libslic3r::multi_nozzle_utils::LayeredNozzleGroupResult;
use libslic3r::print_config::config_def::get_nozzle_volume_type_string;

fn group_result<'p>(print: &'p Print<'_>) -> Option<&'p LayeredNozzleGroupResult> {
    print.get_layered_nozzle_group_result().map(|result| result.as_ref())
}

/// GCode.cpp:229-237 `hotend_id_for_gcode_placeholder`
pub(super) fn hotend_id_for_gcode_placeholder(print: &Print<'_>, filament_id: i32, extruder_id: i32, layer_id: i32) -> i32 {
    if !print.is_bbl_printer() {
        return extruder_id;
    }
    match group_result(print) {
        Some(result) if result.is_support_dynamic_nozzle_map() && filament_id >= 0 => result.get_nozzle_id(filament_id, layer_id),
        _ => -1,
    }
}

/// GCode.cpp:241-247 `nozzle_id_for_gcode_placeholder`
pub(super) fn nozzle_id_for_gcode_placeholder(print: &Print<'_>, filament_id: i32, extruder_id: i32, layer_id: i32) -> i32 {
    match group_result(print) {
        Some(result) if filament_id >= 0 => result.get_nozzle_id(filament_id, layer_id),
        _ => extruder_id,
    }
}

/// GCode.cpp:254-265 `first_hotend_id_for_gcode_placeholder`
pub(super) fn first_hotend_id_for_gcode_placeholder(print: &Print<'_>, filament_id: i32, extruder_id: i32) -> i32 {
    if !print.is_bbl_printer() {
        return extruder_id;
    }
    match group_result(print) {
        Some(result) if result.is_support_dynamic_nozzle_map() && filament_id >= 0 => {
            result.get_first_nozzle_for_filament(filament_id).map_or(-1, |nozzle| nozzle.group_id)
        }
        _ => -1,
    }
}

/// GCode.cpp:267-276 `first_nozzle_id_for_gcode_placeholder`
pub(super) fn first_nozzle_id_for_gcode_placeholder(print: &Print<'_>, filament_id: i32, extruder_id: i32) -> i32 {
    match group_result(print) {
        Some(result) if filament_id >= 0 => result.get_first_nozzle_for_filament(filament_id).map_or(extruder_id, |nozzle| nozzle.group_id),
        _ => extruder_id,
    }
}

/// GCode.cpp:280-292 `get_nozzle_diameters_by_nozzle_id`
pub(super) fn get_nozzle_diameters_by_nozzle_id(print: &Print<'_>) -> Vec<f64> {
    let Some(result) = group_result(print) else { return Vec::new() };
    (0..).map_while(|id| result.get_nozzle_from_id(id)).map(|nozzle| nozzle.diameter.trim().parse().unwrap_or(0.0)).collect()
}

/// GCode.cpp:296-319 `get_nozzle_volume_types_by_nozzle_id`
pub(super) fn get_nozzle_volume_types_by_nozzle_id(print: &Print<'_>) -> Vec<String> {
    let Some(result) = group_result(print) else { return Vec::new() };
    let used = result.get_used_filaments();
    let max_nozzle_id = used.iter().flat_map(|&id| result.get_nozzles_for_filament(id as i32)).map(|nozzle| nozzle.group_id).max().unwrap_or(0).max(0);
    (0..=max_nozzle_id)
        .map(|id| get_nozzle_volume_type_string(result.get_nozzle_from_id(id).map_or(NozzleVolumeType::NvtStandard, |nozzle| nozzle.volume_type)).to_string())
        .collect()
}
