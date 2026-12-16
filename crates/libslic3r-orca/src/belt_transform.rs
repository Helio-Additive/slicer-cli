//! OrcaSlicer's `BeltTransform.hpp`: what the rest of the engine asks of it for a printer without a belt. The
//! transform of the mesh and of the G-code of a belt printer is not ported, and such a printer is refused.

use crate::print_config::enums::BeltRotationAxis;

/// BeltTransform.hpp:74 `struct PhysicalTilt`: the tilt of the belt in degrees, split onto the two tilt axes of the bed.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PhysicalTilt {
    pub tilt_x_deg: f64,
    pub tilt_y_deg: f64,
}

/// BeltTransform.hpp:45 `class BeltTransformPipeline`
pub struct BeltTransformPipeline;

impl BeltTransformPipeline {
    /// BeltTransform.hpp:76-86 `static PhysicalTilt physical_tilt(BeltRotationAxis axis, double angle_deg)`: a rotation
    /// about X tilts the bed about X, one about Y about Y, and one about Z does not tilt it. The size is the
    /// absolute angle, so a negative rotation still gives a positive tilt.
    pub fn physical_tilt(axis: i32, angle_deg: f64) -> PhysicalTilt {
        let mut t = PhysicalTilt::default();
        let mag = angle_deg.abs();
        if axis == BeltRotationAxis::X as i32 {
            t.tilt_x_deg = mag;
        } else if axis == BeltRotationAxis::Y as i32 {
            t.tilt_y_deg = mag;
        }
        t
    }
}
