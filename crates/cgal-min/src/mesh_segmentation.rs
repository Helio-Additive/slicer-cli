//! CGAL 5.4 mesh_segmentation.h, as far as ported: `sdf_values_postprocessing`. Open: `sdf_values`
//! (SDF_calculation.h) and `segmentation_from_sdf_values` (the soft clustering and the graph cut).

use crate::surface_mesh::Surface_mesh;
use crate::surface_mesh_segmentation::internal::surface_mesh_segmentation::Postprocess_sdf_values;

/// mesh_segmentation.h 133-141, `sdf_values_postprocessing(triangle_mesh, sdf_values_map)`: the
/// values indexed by face; returns the (min, max) before the normalisation
pub fn sdf_values_postprocessing(triangle_mesh: &Surface_mesh, sdf_values_map: &mut [f64]) -> (f64, f64) {
    Postprocess_sdf_values::postprocess(triangle_mesh, sdf_values_map)
}
