//! OrcaSlicer's ExPolygon.cpp. Its simplification is the text of Bambu Studio's over the polygon operations of Clipper2.

use crate::clipper_utils::union_ex_polygons;
use libslic3r::geometry::{ExPolygon, ExPolygons};
use libslic3r::perimeter_generator::pgcu::simplify_p;

/// ExPolygon.cpp:259-262 `ExPolygons ExPolygon::simplify(double tolerance) const`
pub fn simplify(expolygon: &ExPolygon, tolerance: f64) -> ExPolygons {
    union_ex_polygons(&simplify_p(expolygon, tolerance))
}
