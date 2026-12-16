//! Fill/FillLine.cpp: the shared crate's, but the lines are put out when they are not to be connected as well.

use crate::fill_base::{Fill, FillParams};
use libslic3r::fill::fill_line::FillLine;
use libslic3r::geometry::{ExPolygon, Point, Polylines};

/// FillLine.cpp:22-132 `FillLine::_fill_surface_single`
pub(crate) fn fill_surface_single(this: &mut Fill, params: &FillParams, direction: (f32, Point), expolygon: ExPolygon, polylines_out: &mut Polylines) {
    let mut lines = FillLine { spacing: this.base.spacing, ..Default::default() };
    // FillLine.cpp:91 `if (! polylines.empty())`
    lines.fill_surface_single(&params.shared(), &direction, expolygon, polylines_out, true);
    this.base.spacing = lines.spacing;
}
