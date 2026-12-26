//! VariableWidth.cpp: OrcaSlicer writes every polyline it is given. Snapmaker Orca leaves out gap fill loops that lie
//! on one another and gives a closed one its average width.

use libslic3r::extrusion_entity::{ExtrusionEntityType, ExtrusionLoop, ExtrusionLoopRole, ExtrusionRole};
use libslic3r::flow::Flow;
use libslic3r::geometry::ThickPolylines;
use libslic3r_snapmaker::libslic3r::scale_;
use libslic3r_snapmaker::variable_width::thick_polyline_to_extrusion_paths_2;

/// VariableWidth.cpp:228-246 `void variable_width(const ThickPolylines& polylines, ExtrusionRole role, const Flow& flow,
/// std::vector<ExtrusionEntity*>& out)`. `thick_polyline_to_extrusion_paths_2` (111-226) is Snapmaker Orca's text.
pub fn variable_width(polylines: &ThickPolylines, role: ExtrusionRole, flow: &Flow, out: &mut Vec<ExtrusionEntityType>) {
    // This value determines granularity of adaptive width, as G-code does not allow
    // variable extrusion within a single move; this value shall only affect the amount
    // of segments, and any pruning shall be performed before we apply this tolerance.
    let tolerance = scale_(0.05) as f32;
    for p in polylines {
        let paths = thick_polyline_to_extrusion_paths_2(p, role, flow, tolerance);
        // Append paths to collection.
        if !paths.is_empty() {
            if paths[0].first_point() == paths[paths.len() - 1].last_point() {
                out.push(ExtrusionEntityType::Loop(ExtrusionLoop::new(paths, ExtrusionLoopRole::DEFAULT)));
            } else {
                out.extend(paths.into_iter().map(ExtrusionEntityType::Path));
            }
        }
    }
}
