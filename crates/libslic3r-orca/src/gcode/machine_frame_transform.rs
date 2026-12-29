//! OrcaSlicer's `GCode/MachineFrameTransform.cpp` and `.hpp`: maps Cartesian, axis-permuted G-code coordinates into the physical
//! frame of a belt printer, after the back-transform and the `gcode_remap_*` axis remap: a shear that couples the height to the
//! feed of the belt (cot a) and a scale of the axis of the gantry (1/sin a), both from the one tilt of the belt.

use crate::belt_transform::deg2rad;
use crate::print_config::enums::BeltRotationAxis;
use libslic3r::geometry::geometry::eigen::{is_approx3, linear, mat3_mul, transform_from_linear, transform_inverse, transform_mul_vec};
use libslic3r::geometry::geometry::eigen::Matrix3d;
use libslic3r::geometry::geometry::{Transform3d, Vec3d};
use libslic3r::libslic3r::EPSILON;
use libslic3r_snapmaker::config_access::ConfigAccess;

/// MachineFrameTransform.hpp:21-51 `class MachineFrameTransform`; `None` when it is not active.
#[derive(Default)]
pub struct MachineFrameTransform(Option<Transform3d>);

impl MachineFrameTransform {
    /// MachineFrameTransform.cpp:10-73 `init_from_config()`
    pub fn new<C: ConfigAccess + ?Sized>(config: &C) -> Self {
        Self(Self::transform(config))
    }

    fn transform<C: ConfigAccess + ?Sized>(config: &C) -> Option<Transform3d> {
        let axis = config.int("belt_slice_rotation");
        // Z is an in-plane spin: no machine-frame tilt.
        let tilts = axis == BeltRotationAxis::X as i32 || axis == BeltRotationAxis::Y as i32;
        if !config.boolean("belt_printer") || !tilts {
            return None;
        }
        let decoupled = config.boolean("belt_frame_tilt_decouple");
        let angle_deg = config.float(if decoupled { "belt_frame_tilt_angle" } else { "belt_slice_rotation_angle" });
        if angle_deg.abs() <= EPSILON {
            return None;
        }
        let (sin_a, cos_a) = deg2rad(angle_deg).sin_cos();
        if sin_a.abs() <= EPSILON {
            return None;
        }
        let cot_a = cos_a / sin_a;
        let inv_sin = 1.0 / sin_a.abs();

        // This stage runs after the conventional belt axis swap. For an X-axis slicing rotation, remapped Y is model height and
        // remapped Z is travel along the belt:
        //   machine gantry = model height / sin(a)
        //   machine belt   = model belt + model height * cot(a)
        // The Y-rotation case is the same mapping on X/Z, with the rotation sign.
        let mut shear = Matrix3d::identity();
        let mut scale = Matrix3d::identity();
        if axis == BeltRotationAxis::X as i32 {
            shear[(2, 1)] = cot_a; // Z from Y
            scale[(1, 1)] = inv_sin; // Y
        } else {
            shear[(2, 0)] = -cot_a; // Z from X
            scale[(0, 0)] = inv_sin; // X
        }
        let combined = transform_from_linear(&mat3_mul(&scale, &shear));
        (!is_approx3(&linear(&combined), &Matrix3d::identity())).then_some(combined)
    }

    pub fn is_active(&self) -> bool {
        self.0.is_some()
    }

    /// Apply the transform to a point.
    pub fn apply(&self, pos: Vec3d) -> Vec3d {
        self.0.as_ref().map_or(pos, |transform| transform_mul_vec(transform, &pos))
    }

    /// Apply the inverse transform: for the checks that compare emitted coordinates with the bounds of the build volume.
    pub fn apply_inverse(&self, pos: Vec3d) -> Vec3d {
        self.0.as_ref().map_or(pos, |transform| transform_mul_vec(&transform_inverse(transform), &pos))
    }
}
