//! Fill/FillHoneycomb.cpp. The hexagons are the shared crate's, the lines are joined by `chain_or_connect_infill`.

use crate::clipper_utils::*;
use crate::fill_base::{Fill, FillParams};
use crate::libslic3r::scale_;
use libslic3r::fill::fill_honeycomb::FillHoneycomb;
use libslic3r::geometry::{ExPolygon, Point, Polylines};

/// FillHoneycomb.cpp:9-85 `FillHoneycomb::_fill_surface_single`
pub(crate) fn fill_surface_single(this: &Fill, params: &FillParams, direction: (f32, Point), expolygon: ExPolygon, polylines_out: &mut Polylines) {
    // FillHoneycomb.cpp:34-38. Degenerate pattern (zero filler spacing): every step below collapses to zero,
    // the generation loops would never advance / align_to_grid() would divide by
    // zero. Emit no infill instead of hanging or crashing.
    let distance = (scale_(this.base.spacing) as i64 * params.multiline as i64) as f32 / params.density;
    if crate::pin_e8f1aa0!("FILL") && distance < 1. {
        return;
    }
    let all_polylines = FillHoneycomb::new(this.base.spacing).hexagons(&params.shared(), &direction, &expolygon);
    let all_polylines = intersection_pl(all_polylines.as_slice(), &expolygon);
    Fill::chain_or_connect_infill(all_polylines, &expolygon, polylines_out, this.base.spacing, params);
}
