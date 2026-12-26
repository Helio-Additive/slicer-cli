//! OrcaSlicer's `GCode/WipeTower.cpp` and `WipeTower.hpp`: the result type which both prime towers hand to the G-code
//! writer, and the rules both follow. The prime tower of Bambu Lab's printers itself, `class WipeTower`, is not ported
//! yet.

use crate::print::TL_SMOOTH;
use crate::print_config::enums::GCodeFlavor;
use libslic3r::libslic3r::EPSILON;
use libslic3r::locales_utils::float_to_string_decimal_point;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r_snapmaker::config_access::ConfigAccess;

pub use libslic3r_snapmaker::gcode::wipe_tower::{BoxCoordinates, Extrusion, Vec2f};

/// WipeTower.hpp:111-185 `struct ToolChangeResult`
///
/// FIDELITY-NOTE: the C++ leaves `print_z`, `layer_height`, `elapsed_time`, `priming`, `initial_tool`, `new_tool` and
/// the positions of a default-constructed result without a value. Here they start at zero.
#[derive(Debug, Clone, Default)]
pub struct ToolChangeResult {
    /// Print height of this tool change.
    pub print_z: f32,
    pub layer_height: f32,
    /// G-code section to be directly included into the output G-code.
    pub gcode: String,
    /// For path preview.
    pub extrusions: Vec<Extrusion>,
    /// Initial position, at which the prime tower starts its action. The extruder is loaded and there is no Z-hop applied.
    pub start_pos: Vec2f,
    /// Last point, at which the normal G-code generator shall continue.
    pub end_pos: Vec2f,
    /// Time elapsed over this tool change.
    pub elapsed_time: f32,
    /// Is this a priming extrusion? If so, the tower's rotation and translation are not applied later.
    pub priming: bool,
    pub is_tool_change: bool,
    pub tool_change_start_pos: Vec2f,
    /// The polyline with which the normal G-code generator wipes.
    pub wipe_path: Vec<Vec2f>,
    pub purge_volume: f32,
    pub initial_tool: i32,
    pub new_tool: i32,
    pub is_finish_first: bool,
    pub is_contact: bool,
    /// Folded into a later, thicker layer, so the emitter drops it. Set by the tower, so the two cannot disagree about
    /// which layers print.
    pub combined_away: bool,
    /// Set by `WipeTower2` to force a travel to the tower even when the previous position is unknown.
    pub force_travel: bool,
}

impl ToolChangeResult {
    /// WipeTower.hpp:167-178: the total length of the extrusions.
    pub fn total_extrusion_length_in_plane(&self) -> f32 {
        let mut e_length = 0.;
        for pair in self.extrusions.windows(2) {
            if pair[1].width > 0. {
                e_length += (pair[1].pos - pair[0].pos).norm();
            }
        }
        e_length
    }
}

/// WipeTower.cpp:53-57
pub fn wipe_tower_sparse_layers_skipped(config: &DynamicPrintConfig) -> bool {
    config.boolean("wipe_tower_no_sparse_layers")
        && config.int("timelapse_type") != TL_SMOOTH
        && !config.boolean("enable_wrapping_detection")
}

/// WipeTower.cpp:59-62: a planned layer prints no tower at all when its only toolchange keeps the same filament.
pub fn wipe_tower_layer_is_sparse(layer_tool_changes: &[ToolChangeResult]) -> bool {
    matches!(layer_tool_changes, [only] if only.initial_tool == only.new_tool)
}

/// WipeTower.cpp:64-75: the print z the compacted tower reaches on every planned layer.
pub fn compute_compacted_wipe_tower_z(tool_changes: &[Vec<ToolChangeResult>], base_z: f32) -> Vec<f32> {
    let mut last = base_z;
    tool_changes
        .iter()
        .map(|layer| {
            if !layer.is_empty() && !wipe_tower_layer_is_sparse(layer) {
                last += layer[0].layer_height;
            }
            last
        })
        .collect()
}

/// WipeTower.cpp:77-81
pub fn wipe_tower_sparse_layers_combined(config: &DynamicPrintConfig) -> bool {
    config.boolean("wipe_tower_sparse_layers_combination")
        && !wipe_tower_sparse_layers_skipped(config)
        && config.int("timelapse_type") != TL_SMOOTH
        && !config.boolean("enable_wrapping_detection")
}

/// WipeTower.cpp:83-86
pub fn wipe_tower_layer_is_combined_away(layer_tool_changes: &[ToolChangeResult]) -> bool {
    layer_tool_changes.first().is_some_and(|tcr| tcr.combined_away)
}

/// WipeTower.cpp:88-117: folds runs of sparse layers into one. The height is raised in place on the layer that prints a
/// run, always its last, and the returned mask marks the layers that now print nothing. `first_layer_idx` and below
/// never combine: the tower's first layer carries the brim.
pub fn combine_sparse_wipe_tower_layers(
    layer_height: &mut [f32],
    layer_is_sparse: &[bool],
    max_layer_height: &[f32],
    first_layer_idx: Option<usize>,
) -> Vec<bool> {
    let mut combined_away = vec![false; layer_height.len()];
    let mut pending_height = 0.; // what the layers folded away so far add up to
    for i in 0..layer_height.len() {
        // A toolchange has to purge at its own z, so it neither folds away nor takes over the run below it - and a run
        // always flushes on its own last layer, so nothing is ever pending here. (`size_t(-1)` is no first layer.)
        if !layer_is_sparse[i] || first_layer_idx.map_or(true, |first| i <= first) {
            pending_height = 0.;
            continue;
        }
        let merged = pending_height + layer_height[i];
        // Hand the run on only if the next layer can swallow the whole thing; a layer already past the cap is left alone
        // rather than shrunk.
        let next_takes_it =
            i + 1 < layer_height.len() && layer_is_sparse[i + 1] && merged + layer_height[i + 1] <= max_layer_height[i + 1] + EPSILON as f32;
        if next_takes_it {
            combined_away[i] = true;
            pending_height = merged;
        } else {
            layer_height[i] = merged;
            pending_height = 0.;
        }
    }
    combined_away
}

/// WipeTower.cpp:719-722: finishes the queued moves, e.g. around M104/M109.
pub fn flush_planner_queue_command(flavor: GCodeFlavor) -> &'static str {
    if flavor == GCodeFlavor::GcfKlipper {
        "M400\n"
    } else {
        "G4 S0\n"
    }
}

/// WipeTower.cpp:724-729: pauses for `seconds`.
pub fn wait_command(flavor: GCodeFlavor, seconds: f32) -> String {
    if flavor == GCodeFlavor::GcfKlipper {
        return format!("G4 P{}\n", (seconds * 1000.).round() as i64);
    }
    format!("G4 S{}\n", float_to_string_decimal_point(seconds as f64, 3))
}
