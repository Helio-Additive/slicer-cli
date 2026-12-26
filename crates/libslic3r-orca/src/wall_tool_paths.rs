//! Arachne/WallToolPaths.cpp: the parameters of the Arachne walls. The walls themselves are shared, what OrcaSlicer does
//! differently in them is asked of the engine.

use libslic3r::arachne::wall_tool_paths::WallToolPathsParams;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::libslic3r::scale_;

/// WallToolPaths.cpp:47-87 `WallToolPathsParams make_paths_params(const int layer_id, const PrintObjectConfig
/// &print_object_config, const PrintConfig &print_config)`: Snapmaker Orca's and the two limits of the simplification,
/// which a zero leaves at their defaults.
pub fn make_paths_params(layer_id: i32, print_object_config: &DynamicPrintConfig, print_config: &DynamicPrintConfig) -> WallToolPathsParams {
    let mut input_params = libslic3r_snapmaker::perimeter_generator_arachne::make_paths_params(layer_id, print_object_config, print_config);

    let wall_maximum_resolution = print_object_config.float("wall_maximum_resolution");
    if wall_maximum_resolution != 0. {
        input_params.wall_maximum_resolution = scale_(wall_maximum_resolution) as i64;
    }

    let wall_maximum_deviation = print_object_config.float("wall_maximum_deviation");
    if wall_maximum_deviation != 0. {
        input_params.wall_maximum_deviation = scale_(wall_maximum_deviation) as i64;
    }
    input_params
}
