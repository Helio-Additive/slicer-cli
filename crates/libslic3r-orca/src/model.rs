//! Model.cpp of OrcaSlicer at 74449c7: what differs from Bambu Studio.

use ::libslic3r::bounding_box::BoundingBoxf;
use ::libslic3r::build_volume::{BuildVolume, ObjectState, SCENE_EPSILON};
use ::libslic3r::geometry::geometry::Transform3d;
use ::libslic3r::geometry::Vec2d;
use ::libslic3r::model::{volume_print_state_bambu, ModelVolume};

/// Model.cpp 4000-4023 `ModelInstance::calc_print_volume_state`: a part whose box does not meet the bed's is outside; then
/// the box on a rectangular bed and the mesh on any other.
pub fn volume_print_state(vol: &ModelVolume, matrix: &Transform3d, build_volume: &BuildVolume) -> ObjectState {
    let bboxt = vol.get_convex_hull().transformed_bounding_box(matrix);
    let bbox2d = BoundingBoxf::new_from_points(Vec2d::new(bboxt.min.x, bboxt.min.y), Vec2d::new(bboxt.max.x, bboxt.max.y));
    if !build_volume.bounding_volume2d().inflated(SCENE_EPSILON).overlap(&bbox2d) {
        ObjectState::Outside
    } else {
        volume_print_state_bambu(vol, matrix, build_volume)
    }
}
