//! CGAL 5.4 Surface_mesh_segmentation/internal/Surface_mesh_segmentation.h, as far as ported:
//! `Postprocess_sdf_values` (the missing values filled, the bilateral filter, the linear
//! normalisation).

use crate::surface_mesh::Surface_mesh;
use crate::surface_mesh_segmentation::internal::filters::bilateral_filtering;

/// `(std::min)(a, b)`: `(b < a) ? b : a`
fn std_min(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

/// `(std::max)(a, b)`: `(a < b) ? b : a`
fn std_max(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}

/// Surface_mesh_segmentation.h 51-160, `Postprocess_sdf_values<Polyhedron>`
pub struct Postprocess_sdf_values;

impl Postprocess_sdf_values {
    /// Surface_mesh_segmentation.h 59-71, `postprocess<Default_filter = Bilateral_filtering>(mesh,
    /// sdf_pmap)`: returns the (min, max) before normalisation
    pub fn postprocess(mesh: &Surface_mesh, sdf_pmap: &mut [f64]) -> (f64, f64) {
        Self::check_missing_sdf_values(mesh, sdf_pmap);
        bilateral_filtering(mesh, Self::get_window_size(mesh), sdf_pmap, None, None);
        Self::linear_normalize_sdf_values(mesh, sdf_pmap)
    }

    /// Surface_mesh_segmentation.h 78-123, `check_missing_sdf_values(mesh, sdf_values)`: a value
    /// of -1 takes the mean of its edge neighbours that have one, or else the smallest value
    pub fn check_missing_sdf_values(mesh: &Surface_mesh, sdf_values: &mut [f64]) {
        let mut still_missing_facets = Vec::new();
        let mut min_sdf = f64::MAX;
        for facet in mesh.faces() {
            let sdf_value = sdf_values[facet.idx() as usize];
            if sdf_value != -1.0 {
                min_sdf = std_min(sdf_value, min_sdf);
                continue;
            }
            let start = mesh.halfedge(facet);
            let mut h = start;
            let mut total_neighbor_sdf = 0.0f64;
            let mut nb_valid_neighbors = 0usize;
            loop {
                let of = mesh.face(mesh.opposite(h));
                if of != Surface_mesh::null_face() {
                    let neighbor_sdf = sdf_values[of.idx() as usize];
                    if neighbor_sdf != -1.0 {
                        total_neighbor_sdf += neighbor_sdf;
                        nb_valid_neighbors += 1;
                    }
                }
                h = mesh.next(h);
                if h == start {
                    break;
                }
            }
            if nb_valid_neighbors == 0 {
                still_missing_facets.push(facet);
            } else {
                sdf_values[facet.idx() as usize] = total_neighbor_sdf / nb_valid_neighbors as f64;
            }
        }
        for f in still_missing_facets {
            sdf_values[f.idx() as usize] = min_sdf;
        }
    }

    /// Surface_mesh_segmentation.h 125-137, `min_max_value(mesh, sdf_values)`
    pub fn min_max_value(mesh: &Surface_mesh, sdf_values: &[f64]) -> (f64, f64) {
        let mut min_sdf = f64::MAX;
        let mut max_sdf = -min_sdf;
        for facet in mesh.faces() {
            let sdf_value = sdf_values[facet.idx() as usize];
            max_sdf = std_max(sdf_value, max_sdf);
            min_sdf = std_min(sdf_value, min_sdf);
        }
        (min_sdf, max_sdf)
    }

    /// Surface_mesh_segmentation.h 142-158, `linear_normalize_sdf_values(mesh, sdf_values)`
    pub fn linear_normalize_sdf_values(mesh: &Surface_mesh, sdf_values: &mut [f64]) -> (f64, f64) {
        let (min_sdf, max_sdf) = Self::min_max_value(mesh, sdf_values);
        if min_sdf == max_sdf {
            // CGAL_warning_msg: "Linear normalization is not applicable!"
            return (min_sdf, max_sdf);
        }
        let max_min_dif = max_sdf - min_sdf;
        for facet in mesh.faces() {
            let i = facet.idx() as usize;
            sdf_values[i] = (sdf_values[i] - min_sdf) / max_min_dif;
        }
        (min_sdf, max_sdf)
    }

    /// Surface_mesh_segmentation.h 163-166, `get_window_size(mesh)`
    pub fn get_window_size(mesh: &Surface_mesh) -> usize {
        let facet_sqrt = (mesh.number_of_faces() as f64 / 2000.0).sqrt();
        facet_sqrt as usize + 1
    }
}
