//! OrcaSlicer's `BeltSliceStrategy.cpp` and `.hpp`: the transforms of the mesh before it is sliced on a belt printer: the rotation
//! by the tilt of the belt, then the lift that starts the frame of the slices at the belt below the object's footprint.

use crate::belt_transform::{belt_floor_z, frame_margin, BeltTransformPipeline};
use libslic3r::geometry::geometry::eigen::{transform_mul, transform_mul_vec};
use libslic3r::geometry::geometry::{Transform3d, Vec3d};
use libslic3r::model::ModelVolume;
use libslic3r_snapmaker::config_access::ConfigAccess;

/// BeltSliceStrategy.cpp:11-80 `apply_preslice_transforms()`. Returns the lowest Z of the support region after the rotation
/// (`out_belt_min_z`), `None` when the config rotates nothing.
pub fn apply_preslice_transforms<C: ConfigAccess + ?Sized>(trafo: &mut Transform3d, config: &C, model_volumes: &[ModelVolume]) -> Option<f64> {
    // 1. Belt rotation: the sole mesh-side belt transform. Only active in belt-printer mode.
    if !config.boolean("belt_printer") {
        return None;
    }
    *trafo = transform_mul(&BeltTransformPipeline::build_forward_transform(config)?, trafo);

    // 2. Z-shift: detect if the mesh clips below the build plate after the transforms and lift it.
    // The lift is measured to the lowest point of the SUPPORT region, not of the mesh: the belt floor runs below every vertex, and
    // under the leading end of an overhang it lies below the lowest vertex by up to the overhang's length times the shear. Supports
    // have to reach that floor, and every support generator works in layers at z >= 0.
    let floor = BeltTransformPipeline::floor_shear(config);
    let mut min_z = f64::MAX;
    for mv in model_volumes.iter().filter(|mv| mv.is_model_part()) {
        let vol_trafo = transform_mul(trafo, &mv.get_matrix(false, false, false, false));
        for v in &mv.mesh().its.vertices {
            let pt = transform_mul_vec(&vol_trafo, &Vec3d::new(v.x as f64, v.y as f64, v.z as f64));
            min_z = min_z.min(pt.z);
            if let Some(floor) = &floor {
                min_z = min_z.min(belt_floor_z(floor, &pt));
            }
        }
    }
    if min_z == f64::MAX {
        return Some(0.0);
    }
    if let Some(floor) = &floor {
        min_z -= frame_margin(floor);
    }
    if min_z < 0.0 {
        let mut z_shift = Transform3d::identity();
        z_shift[(2, 3)] = -min_z;
        *trafo = transform_mul(&z_shift, trafo);
    }
    Some(min_z)
}
