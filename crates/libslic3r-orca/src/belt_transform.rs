//! OrcaSlicer's `BeltTransform.cpp` and `.hpp`: the transform math that a belt printer's slice, supports and G-code share.
//!
//! The rotation by the tilt of the belt is the only transform of the mesh; shear and scale are applied to the G-code
//! ([`crate::gcode::machine_frame_transform`]). The lift that brings a rotated object above Z = 0 depends on the object and is
//! not part of [`BeltTransformPipeline::build_forward_transform`]. `build_gcode_back_transform` serves the G-code viewer and is
//! not here.

use crate::print_config::enums::BeltRotationAxis;
use libslic3r::bounding_box::BoundingBoxf3;
use libslic3r::config::ConfigOptionResolver;
use libslic3r::engine::Belt;
use libslic3r::geometry::geometry::eigen::{linear, mat3_mul_vec, transform_from_linear, AngleAxisd};
use libslic3r::geometry::geometry::{Transform3d, Vec3d};
use libslic3r::libslic3r::EPSILON;
use libslic3r::model::ModelVolume;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::slicing::BeltFloorParams;
use libslic3r_snapmaker::config_access::ConfigAccess;

/// BeltTransform.hpp:74 `struct PhysicalTilt`: the tilt of the belt in degrees, split onto the two tilt axes of the bed.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PhysicalTilt {
    pub tilt_x_deg: f64,
    pub tilt_y_deg: f64,
}

/// BeltTransform.cpp:139-142 `belt_floor_z()`: Z of the belt floor directly under a point of the rotated (unshifted) frame.
pub fn belt_floor_z(floor: &BeltFloorParams, pt: &Vec3d) -> f64 {
    floor.shear_factor * if floor.from_axis == 0 { pt.x } else { pt.y }
}

/// BeltTransform.hpp:138: how far below the lowest belt-floor point under the footprint the slicing frame starts, in slicing Z:
/// 10 mm along the belt.
pub fn frame_margin(floor: &BeltFloorParams) -> f64 {
    10.0 * floor.shear_factor.abs()
}

/// The belt printer of these settings, for the shared slicing.
pub fn belt(print_config: &DynamicPrintConfig) -> Option<&'static dyn Belt> {
    // `Print::apply()` asks before the configuration has every option.
    (print_config.option("belt_printer").is_some() && print_config.boolean("belt_printer")).then_some(&OrcaBelt as &dyn Belt)
}

struct OrcaBelt;

impl Belt for OrcaBelt {
    fn has_rotation(&self, print_config: &DynamicPrintConfig) -> bool {
        BeltTransformPipeline::has_rotation(print_config)
    }

    fn rotate(&self, print_config: &DynamicPrintConfig, v: &Vec3d) -> Vec3d {
        BeltTransformPipeline::build_forward_transform(print_config).map_or(*v, |forward| mat3_mul_vec(&linear(&forward), v))
    }

    fn apply_preslice_transforms(&self, print_config: &DynamicPrintConfig, trafo: &mut Transform3d, model_volumes: &[ModelVolume]) -> f64 {
        crate::belt_slice_strategy::apply_preslice_transforms(trafo, print_config, model_volumes).unwrap_or(0.)
    }

    fn compute_belt_height_and_floor(&self, print_config: &DynamicPrintConfig, bb: &BoundingBoxf3, original_height: f64) -> (f64, BeltFloorParams) {
        let corner = |v: &libslic3r::geometry::Vec3d| Vec3d::new(v.x, v.y, v.z);
        BeltTransformPipeline::compute_belt_height_and_floor(print_config, (corner(&bb.min), corner(&bb.max)), original_height)
    }

    fn physical_tilt(&self, print_config: &DynamicPrintConfig) -> (f64, f64) {
        let tilt = BeltTransformPipeline::physical_tilt(print_config.int("belt_slice_rotation"), print_config.float("belt_slice_rotation_angle"));
        (tilt.tilt_x_deg, tilt.tilt_y_deg)
    }
}

/// BeltTransform.hpp:45 `class BeltTransformPipeline`
pub struct BeltTransformPipeline;

/// The axis and the angle of `belt_slice_rotation*`; `None` when they do not rotate the mesh.
fn slice_rotation<C: ConfigAccess + ?Sized>(config: &C) -> Option<(i32, f64)> {
    let axis = config.int("belt_slice_rotation");
    let angle = config.float("belt_slice_rotation_angle");
    (axis != BeltRotationAxis::None as i32 && angle.abs() > EPSILON).then_some((axis, angle))
}

/// `Geometry::deg2rad()`
pub(crate) fn deg2rad(angle: f64) -> f64 {
    std::f64::consts::PI * angle / 180.0
}

impl BeltTransformPipeline {
    /// BeltTransform.hpp:54-58
    pub fn has_rotation<C: ConfigAccess + ?Sized>(config: &C) -> bool {
        slice_rotation(config).is_some()
    }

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

    /// BeltTransform.cpp:20-51 `build_rotation_matrix()` and `build_forward_transform()`; `None` when the mesh is not rotated.
    pub fn build_forward_transform<C: ConfigAccess + ?Sized>(config: &C) -> Option<Transform3d> {
        let (axis, angle_deg) = slice_rotation(config)?;
        let unit_axis = match axis {
            _ if axis == BeltRotationAxis::X as i32 => Vec3d::new(1.0, 0.0, 0.0),
            _ if axis == BeltRotationAxis::Y as i32 => Vec3d::new(0.0, 1.0, 0.0),
            _ => Vec3d::new(0.0, 0.0, 1.0),
        };
        Some(transform_from_linear(&AngleAxisd::new(deg2rad(angle_deg), unit_axis).to_rotation_matrix()))
    }

    /// BeltTransform.cpp:218-228 `floor_shear()` with `belt_floor_shear()` (108-137): the image of Z = 0 of the machine under the
    /// rotation; `None` when the config has no tilt.
    pub fn floor_shear<C: ConfigAccess + ?Sized>(config: &C) -> Option<BeltFloorParams> {
        let (axis, angle) = slice_rotation(config)?;
        Some(belt_floor_shear(axis, deg2rad(angle))).filter(|floor| floor.shear_factor.abs() > EPSILON)
    }

    /// BeltTransform.cpp:145-216 `compute_belt_height_and_floor()`: the height of the object after the rotation, and the belt under
    /// it, from the object's bounding box (`min`, `max`).
    pub fn compute_belt_height_and_floor<C: ConfigAccess + ?Sized>(config: &C, bb: (Vec3d, Vec3d), original_height: f64) -> (f64, BeltFloorParams) {
        let Some((axis, angle)) = slice_rotation(config) else { return (original_height, BeltFloorParams::default()) };
        // Rotation path: sweep the 8 bbox corners through R to get the rotated height, then derive the belt floor (the image of
        // machine-Z = 0 under R).
        let rotation = Self::build_forward_transform(config).expect("the mesh is rotated");
        let rotation = linear(&rotation);
        let mut floor_params = belt_floor_shear(axis, deg2rad(angle));
        // The slicing frame starts at the lowest point of the support region: the lowest belt-floor point under the footprint, not
        // the lowest vertex.
        let mut min_rz = f64::MAX;
        let mut max_rz = f64::MIN;
        let (min, max) = bb;
        for i in 0..8 {
            let c = Vec3d::new(if i & 1 != 0 { max.x } else { min.x }, if i & 2 != 0 { max.y } else { min.y }, if i & 4 != 0 { max.z } else { min.z });
            let rc = mat3_mul_vec(&rotation, &c);
            min_rz = min_rz.min(rc.z);
            max_rz = max_rz.max(rc.z);
            min_rz = min_rz.min(belt_floor_z(&floor_params, &rc));
        }
        min_rz -= frame_margin(&floor_params);
        floor_params.z_shift = min.z + if min_rz < 0.0 { -min_rz } else { 0.0 };
        (max_rz - min_rz, floor_params)
    }
}

/// BeltTransform.cpp:108-137
/// ```text
/// R(+a, X): point (., y, 0) -> (., cos a * y, sin a * y)  => z =  tan(a) * y_s
/// R(+a, Y): point (x, ., 0) -> (cos a * x, ., -sin a * x) => z = -tan(a) * x_s
/// R(+a, Z): point (., ., 0) -> (., ., 0); no tilt         => no floor
/// ```
fn belt_floor_shear(axis: i32, angle_rad: f64) -> BeltFloorParams {
    let (sin_a, cos_a) = angle_rad.sin_cos();
    let mut out = BeltFloorParams::default();
    if axis == BeltRotationAxis::X as i32 {
        out.shear_factor = if cos_a.abs() > EPSILON { sin_a / cos_a } else { 0.0 };
    } else if axis == BeltRotationAxis::Y as i32 {
        out.shear_factor = if cos_a.abs() > EPSILON { -sin_a / cos_a } else { 0.0 };
        out.from_axis = 0;
    }
    out
}
