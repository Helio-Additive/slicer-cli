//! Fill/FillPlanePath.cpp. The paths in the plane are the shared crate's; a top surface of a flow rate calibration has its
//! own order.

use crate::fill_base::{Fill, FillParams};
use crate::infill_pattern::InfillPattern;
use libslic3r::extrusion_entity::ExtrusionRole;
use libslic3r::fill::fill_base::Fill as SharedFill;
use libslic3r::fill::fill_plane_path::{FillPlanePath, PlanPathPattern};
use libslic3r::geometry::{ExPolygon, Point, Polylines};
use libslic3r::shortest_path::chain_polylines;

/// FillPlanePath.cpp:69-154 `FillPlanePath::_fill_surface_single`
pub(crate) fn fill_surface_single(this: &Fill, params: &FillParams, direction: (f32, Point), expolygon: ExPolygon, polylines_out: &mut Polylines) {
    let mut path = FillPlanePath::new(match this.pattern {
        InfillPattern::ArchimedeanChords => PlanPathPattern::ArchimedeanChords,
        InfillPattern::HilbertCurve => PlanPathPattern::HilbertCurve,
        _ => PlanPathPattern::OctagramSpiral,
    });
    path.spacing = this.base.spacing;
    path.bounding_box = this.base.bounding_box;

    let Some((mut polylines, expolygon, shift)) = path.clipped_path(&params.shared(), &direction, expolygon) else { return };
    if polylines.is_empty() {
        return;
    }
    let mut chained = Polylines::new();
    if params.dont_connect() || params.density as f64 > 0.5 {
        // ORCA: special flag for flow rate calibration
        let is_flow_calib = params.extrusion_role == ExtrusionRole::TopSolidInfill
            && this.calib_flowrate_topinfill_special_order()
            && this.pattern == InfillPattern::ArchimedeanChords;
        if is_flow_calib {
            // We want the spiral part to be printed inside-out
            // Find the center spiral line first, by looking for the longest one
            let mut longest = 0;
            for i in 1..polylines.len() {
                if polylines[longest].length() < polylines[i].length() {
                    longest = i;
                }
            }
            let mut center_spiral = polylines.remove(longest);

            // Ensure the spiral is printed from inside to out
            // (`squaredNorm()` of the whole coordinates, which keeps every digit.)
            let squared_norm = |p: Point| p.x * p.x + p.y * p.y;
            if squared_norm(center_spiral.first_point()) > squared_norm(center_spiral.last_point()) {
                center_spiral.reverse();
            }

            // Chain the other polylines
            chained = chain_polylines(polylines, None);

            // Then add the center spiral back
            chained.push(center_spiral);
        } else {
            chained = chain_polylines(polylines, None);
        }
    } else {
        SharedFill::connect_infill_expolygon(polylines, &expolygon, &mut chained, this.base.spacing, &params.shared());
    }
    // paths must be repositioned and rotated back
    for pl in &mut chained {
        pl.translate(shift);
        pl.rotate(direction.0 as f64);
    }
    polylines_out.extend(chained);
}
