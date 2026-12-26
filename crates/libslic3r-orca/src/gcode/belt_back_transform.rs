//! OrcaSlicer's `GCode/BeltBackTransform.cpp` and `.hpp`: reverses the rotation of the mesh before slicing, so a point of the
//! G-code goes from the frame of the slices back to the machine's real coordinate space.

use crate::belt_transform::BeltTransformPipeline;
use libslic3r::geometry::geometry::eigen::{is_approx3, linear, transform_inverse, transform_mul_vec};
use libslic3r::geometry::geometry::eigen::Matrix3d;
use libslic3r::geometry::geometry::{Transform3d, Vec3d};
use libslic3r_snapmaker::config_access::ConfigAccess;

/// BeltBackTransform.hpp:21-36 `class BeltBackTransform`; `None` when it is not active.
#[derive(Default)]
pub struct BeltBackTransform(Option<Transform3d>);

impl BeltBackTransform {
    /// BeltBackTransform.cpp:8-25 `init_from_config()`
    pub fn new<C: ConfigAccess + ?Sized>(config: &C) -> Self {
        if !config.boolean("belt_printer") {
            return Self::default();
        }
        let forward = BeltTransformPipeline::build_forward_transform(config);
        BeltBackTransform(forward.filter(|forward| !is_approx3(&linear(forward), &Matrix3d::identity())).map(|forward| transform_inverse(&forward)))
    }

    /// Apply the inverse transform to a point.
    pub fn apply(&self, pos: Vec3d) -> Vec3d {
        self.0.as_ref().map_or(pos, |inverse| transform_mul_vec(inverse, &pos))
    }
}
