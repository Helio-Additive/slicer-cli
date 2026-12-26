//! CGAL/centroid.h: `CGAL::centroid` of points. Moved here in R1037 from libslic3r's `texture_to_color/cgal_utils.rs` (written there from the CGAL
//! 6.1.1 source; re-checking against 5.4 is open), which re-exports it; verified there by
//! `tests/texture_to_color_cgal_utils_native_parity.rs` and the TextureToColor tests.

use crate::surface_mesh::{Point_3, Vector_3};

/// `CGAL::centroid(begin, end)` of points (CGAL/centroid.h): the sum of the points, taken as
/// vectors, divided by their number
pub fn centroid(points: &[Point_3]) -> Point_3 {
    let mut v: Vector_3 = [0.0, 0.0, 0.0];
    let mut nb_pts: u32 = 0;
    for p in points.iter() {
        v = [v[0] + p[0], v[1] + p[1], v[2] + p[2]];
        nb_pts += 1;
    }
    let n = nb_pts as f64;
    [v[0] / n, v[1] / n, v[2] / n]
}
