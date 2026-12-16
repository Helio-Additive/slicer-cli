//! OrcaSlicer's ElephantFootCompensation.cpp, where it differs: only a contour that is compensated is simplified, so a tiny
//! one and one that cannot be compensated stay as they are. The steps on the simplified contour are the shared ones.

use crate::ex_polygon::simplify;
use libslic3r::elephant_foot_compensation::compensate_resampled;
use libslic3r::flow::Flow;
use libslic3r::geometry::{BoundingBox, ExPolygon, ExPolygons};
use libslic3r::libslic3r::{scaled_epsilon, scaling_factor};

/// ElephantFootCompensation.cpp:551-626 `ExPolygon elephant_foot_compensation(const ExPolygon &input_expoly, double
/// min_contour_width, const double compensation)`
fn elephant_foot_compensation_with_width(input_expoly: &ExPolygon, min_contour_width: f64, compensation: f64) -> ExPolygon {
    let scaled_compensation = compensation / scaling_factor();
    let min_contour_width = min_contour_width / scaling_factor();
    let min_contour_width_compensated = min_contour_width + 2. * scaled_compensation;
    // Make the search radius a bit larger for the averaging in contour_distance over a fan of rays to work.
    let search_radius = min_contour_width.mul_add(0.5, min_contour_width_compensated);

    let bbox_size = BoundingBox::from_points(&input_expoly.contour.points).size();
    if (bbox_size.x as f64) < min_contour_width_compensated + scaled_epsilon()
        || (bbox_size.y as f64) < min_contour_width_compensated + scaled_epsilon()
        || input_expoly.area() < min_contour_width_compensated * min_contour_width_compensated * 5.
    {
        // The contour is tiny. Don't correct it.
        return input_expoly.clone();
    }
    // `.front()` of the C++ is undefined for an expolygon that is gone after the simplification: nothing to compensate.
    let Some(simplified) = simplify(input_expoly, scaled_epsilon()).into_iter().next() else { return input_expoly.clone() };
    let mut out_vec = compensate_resampled(&simplified, scaled_compensation, min_contour_width, min_contour_width_compensated, search_radius);
    if out_vec.len() == 1 {
        out_vec.remove(0)
    } else {
        // Something went wrong, don't compensate.
        input_expoly.clone()
    }
}

/// ElephantFootCompensation.cpp:628-642, the two functions `elephant_foot_compensation()` that take a flow.
pub fn elephant_foot_compensation(input: &ExPolygons, external_perimeter_flow: &Flow, compensation: f64) -> ExPolygons {
    // The contour shall be wide enough to apply the external perimeter plus compensation on both sides.
    let min_contour_width = f64::from(external_perimeter_flow.width() as f32 + external_perimeter_flow.spacing() as f32);
    input.iter().map(|expoly| elephant_foot_compensation_with_width(expoly, min_contour_width, compensation)).collect()
}
