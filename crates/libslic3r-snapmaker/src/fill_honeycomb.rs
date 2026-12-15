//! Fill/FillHoneycomb.cpp. The hexagons are the shared crate's, the lines are joined by `chain_or_connect_infill`.

use crate::clipper_utils::*;
use crate::fill_base::{Fill, FillParams};
use libslic3r::fill::fill_honeycomb::FillHoneycomb;
use libslic3r::geometry::{ExPolygon, Point, Polylines};

/// FillHoneycomb.cpp:9-80 `FillHoneycomb::_fill_surface_single`
pub(crate) fn fill_surface_single(this: &Fill, params: &FillParams, direction: (f32, Point), expolygon: ExPolygon, polylines_out: &mut Polylines) {
    let all_polylines = FillHoneycomb::new(this.base.spacing).hexagons(&params.shared(), &direction, &expolygon);
    let all_polylines = intersection_pl(all_polylines.as_slice(), &expolygon);
    Fill::chain_or_connect_infill(all_polylines, &expolygon, polylines_out, this.base.spacing, params);
}
