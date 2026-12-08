//! CGAL/Surface_mesh_segmentation/internal/, as far as ported: the disk samplers, the filters, the
//! SDF postprocessing and SDF_calculation's outlier removal. Open: SDF_calculation.h's ray casting
//! through the AABB tree, the clustering (Expectation_maximization.h, K_means_clustering.h) and
//! the graph cut (Alpha_expansion, auxiliary/graph.h).

pub mod disk_samplers;
pub mod filters;
pub mod sdf_calculation;
pub mod surface_mesh_segmentation;
