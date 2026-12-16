//! OrcaSlicer's PrintObjectSlice.cpp.

use crate::elephant_foot_compensation::elephant_foot_compensation;
use crate::interlocking_generator::generate_interlocking_structure;
use crate::print_object::transform_hole_to_polyholes;
use libslic3r::print_object::PrintObject;
use libslic3r::{Error, Result};
use libslic3r_snapmaker::print_object_slice::make_slices_compensated;

/// The steps of `void PrintObject::slice()` (PrintObjectSlice.cpp:892-1067) after the slices are assigned to the regions: the
/// end of `slice_volumes()` (PrintObjectSlice.cpp:1445-1583, Snapmaker Orca's text with OrcaSlicer's Elephant foot
/// compensation), then the polyholes. `mm_painted` is `num_extruders > 1 && this->is_mm_painted()`. OrcaSlicer does not run
/// `fix_slicing_errors()`.
pub fn finish_slices(this: &mut PrintObject, mm_painted: bool) -> Result<()> {
    generate_interlocking_structure(this)?;
    make_slices_compensated(this, mm_painted, elephant_foot_compensation)?;

    // Detect and process holes that should be converted to polyholes
    transform_hole_to_polyholes(this);

    if this.layers().is_empty() {
        return Err(Error::Slicing(
            "No layers were detected. You might want to repair the model or check its size or thickness and retry.\n".into(),
        ));
    }
    Ok(())
}
