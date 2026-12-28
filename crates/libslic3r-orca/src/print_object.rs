//! OrcaSlicer's PrintObject.cpp.

mod adaptive_infill;
mod bridge_over_infill;
mod detect_surfaces_type;
mod discover_vertical_shells;
mod extruder_unprintables;
mod polyholes;
mod prepare_infill;

pub use extruder_unprintables::detect_extruder_geometric_unprintables;
pub use polyholes::transform_hole_to_polyholes;
pub use prepare_infill::prepare_infill;

use libslic3r_snapmaker::print::region_config;
use libslic3r_snapmaker::config_access::ConfigAccess;

/// PrintObject.cpp:1031-1056 `void PrintObject::estimate_curled_extrusions()` of every object (Print.cpp:3654-3660).
pub fn estimate_curled_extrusions(print: &mut libslic3r::print::Print) -> libslic3r::Result<()> {
    let any_region_enables =
        |key: &str| (0..print.num_print_regions()).any(|i| region_config(print.get_print_region(i)).booleans(key).iter().any(|&enabled| enabled != 0));
    // Only the slowdown for curled perimeters reads the curled lines, and they stay empty unless some region has overhang speed on.
    let estimates = any_region_enables("enable_overhang_speed") && any_region_enables("slowdown_for_curled_perimeters");
    for object in print.objects_mut().iter_mut().filter(|object| !object.loaded_slicing) {
        if estimates {
            libslic3r_snapmaker::support::support_spots_generator::estimate_malformations(object.layers_mut())?;
        } else {
            object.layers_mut().iter_mut().for_each(|layer| layer.curled_lines.clear());
        }
    }
    Ok(())
}
