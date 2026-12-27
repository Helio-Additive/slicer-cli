//! OrcaSlicer's ExPolygon.cpp. Its simplification is the text of Bambu Studio's over the polygon operations of Clipper2.

use crate::clipper_utils::union_ex_polygons;
use libslic3r::geometry::polygon::contains_polygon;
use libslic3r::geometry::{ExPolygon, ExPolygons, Point};
use libslic3r::perimeter_generator::pgcu::simplify_p;

/// ExPolygon.cpp:259-262 `ExPolygons ExPolygon::simplify(double tolerance) const`
pub fn simplify(expolygon: &ExPolygon, tolerance: f64) -> ExPolygons {
    union_ex_polygons(&simplify_p(expolygon, tolerance))
}

/// ExPolygon.cpp:115-125 `bool ExPolygon::contains(const Point &point, bool border_result) const`
pub fn contains(expolygon: &ExPolygon, point: Point, border_result: bool) -> bool {
    contains_polygon(&expolygon.contour, &point, border_result) && !expolygon.holes.iter().any(|hole| contains_polygon(hole, &point, !border_result))
}
