//! OrcaSlicer's PrintObject.cpp.

mod adaptive_infill;
mod bridge_over_infill;
mod detect_surfaces_type;
mod discover_vertical_shells;
mod polyholes;
mod prepare_infill;

pub use polyholes::transform_hole_to_polyholes;
pub use prepare_infill::prepare_infill;
