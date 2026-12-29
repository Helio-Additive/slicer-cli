//! Fill/FillPlanePath.cpp. The paths in the plane are the shared crate's. OrcaSlicer aligns them by the role of the fill and
//! the option for the center of a surface, rounds their corners, draws several lines along them and can print them outwards or
//! inwards.

use crate::clipper_utils::*;
use crate::fill_base::{connect_infill_expolygon, join_cut_outlines, multiline_fill, Fill, FillParams};
use crate::fill_corner_smoothing::{corner_smoothing_tolerance, sanitize_smooth_factor, CornerSmoother, CornerSmoothing};
use crate::infill_pattern::{CenterOfSurfacePattern, InfillPattern, SurfaceFillOrder};
use crate::libslic3r::SCALING_FACTOR;
use libslic3r::extrusion_entity::ExtrusionRole;
use libslic3r::fill::fill_plane_path::{
    generate_archimedean_chords, generate_hilbert_curve, generate_octagram_spiral, InfillPolylineOutput, PlanePathOutput,
};
use libslic3r::geometry::{ExPolygon, Point, PointF, Polyline, Polylines};
use libslic3r::libslic3r::EPSILON;
use libslic3r::shortest_path::chain_polylines;
use libslic3r::Coord;
use libslic3r_snapmaker::libslic3r::scale_;

/// FillPlanePath.cpp:302-334 `class SmoothingPolylineOutput`. Rounds the corners of the generated path on its way to the infill
/// output.
struct SmoothingPolylineOutput<'o> {
    output: &'o mut InfillPolylineOutput,
    smoother: CornerSmoother<'o>,
    last_snapped: Option<Point>,
}

impl SmoothingPolylineOutput<'_> {
    /// Close vertices of a rounded corner may round to the very same output point. Drop those, they
    /// would be zero length extrusions.
    fn emit(output: &mut InfillPolylineOutput, last_snapped: &mut Option<Point>, pt: [f64; 2]) {
        let pt = PointF::new(pt[0], pt[1]);
        let snapped = output.scaled(pt);
        if *last_snapped == Some(snapped) {
            return;
        }
        *last_snapped = Some(snapped);
        output.add_point(pt);
    }

    /// The smoother holds back the last point of the path until it knows there is no corner left to round.
    fn finish(self) {
        let Self { output, mut smoother, mut last_snapped } = self;
        smoother.flush(&mut |pt| Self::emit(output, &mut last_snapped, pt));
    }
}

impl PlanePathOutput for SmoothingPolylineOutput<'_> {
    fn reserve(&mut self, n: usize) {
        self.output.reserve(n);
    }

    fn add_point(&mut self, pt: PointF) {
        let Self { output, smoother, last_snapped } = self;
        smoother.push([pt.x, pt.y], &mut |pt| Self::emit(output, last_snapped, pt));
    }
}

/// The box of the lines of a path, `min_x`, `min_y`, `max_x`, `max_y`.
type Extents = (Coord, Coord, Coord, Coord);

/// FillHilbertCurve::generate and FillOctagramSpiral::generate, with the output they were given.
fn generate_cornered(pattern: InfillPattern, (min_x, min_y, max_x, max_y): Extents, output: &mut impl PlanePathOutput) {
    if pattern == InfillPattern::HilbertCurve {
        generate_hilbert_curve(min_x, min_y, max_x, max_y, output);
    } else {
        generate_octagram_spiral(min_x, min_y, max_x, max_y, output);
    }
}

/// `FillPlanePath::generate(min_x, min_y, max_x, max_y, resolution, params, output)` of the three classes and `generate_path`,
/// FillPlanePath.cpp:336-363. Runs the path generator against the concrete output type, optionally through the corner smoother.
fn generate(pattern: InfillPattern, extents: Extents, resolution: f64, scale_out: f64, params: &FillParams, output: &mut InfillPolylineOutput) {
    if pattern == InfillPattern::ArchimedeanChords {
        let (min_x, min_y, max_x, max_y) = extents;
        generate_archimedean_chords(min_x, min_y, max_x, max_y, resolution, output);
        return;
    }
    // The path runs in units of the line spacing, as the resolution passed in does.
    let unit = scale_out * SCALING_FACTOR;
    let smoothing = CornerSmoothing { factor: params.smooth_factor, tolerance: corner_smoothing_tolerance(resolution * unit) / unit };
    if sanitize_smooth_factor(smoothing.factor) == 0. {
        generate_cornered(pattern, extents, output);
    } else {
        let mut smoothing_output = SmoothingPolylineOutput { output, smoother: CornerSmoother::new(smoothing, 0., None), last_snapped: None };
        generate_cornered(pattern, extents, &mut smoothing_output);
        smoothing_output.finish();
    }
}

/// FillPlanePath.cpp:84-207 `FillPlanePath::_fill_surface_single`
pub(crate) fn fill_surface_single(this: &Fill, params: &FillParams, direction: (f32, Point), mut expolygon: ExPolygon, polylines_out: &mut Polylines) {
    let direction = direction.0 as f64;
    expolygon.rotate(-direction);

    //FIXME Vojtech: We are not sure whether the user expects the fill patterns on visible surfaces to be aligned across all the islands of a single layer.
    // One may align for this->centered() to align the patterns for Archimedean Chords and Octagram Spiral patterns.
    // Orca: the old implementation became obsolete when it became possible to change the density of the top and bottom surfaces
    let align = params.extrusion_role == ExtrusionRole::InternalInfill;
    let mut snug_bounding_box = expolygon.contour.bounding_box().inflated(EPSILON / SCALING_FACTOR);

    // Expand the bounding box to avoid artifacts at the edges
    snug_bounding_box.offset(this.scaled_spacing() * params.multiline as f64);

    // Sparse infill (or Internal where align == true) needs to be aligned across layers. Align infill across layers using the object's bounding box.
    // Solid infill does not need to be aligned across layers, generate the infill pattern around the clipping expolygon only.
    let mut bounding_box = if align {
        this.base.bounding_box.rotated(-direction)
    } else {
        match params.center_of_surface_pattern {
            CenterOfSurfacePattern::EachSurface => snug_bounding_box,
            CenterOfSurfacePattern::EachModel => this.base.bounding_box.rotated(-direction),
            CenterOfSurfacePattern::EachAssembly => this.extended_object_bounding_box(),
        }
    };

    // `centered()`: all but the Hilbert curve
    let shift = if this.pattern != InfillPattern::HilbertCurve { bounding_box.center() } else { bounding_box.min };
    let back = Point::new(-shift.x, -shift.y);
    expolygon.translate(back);
    bounding_box.translate(back);

    // Filling in a bounding box over the whole object, clip generated polyline against the snug bounding box. Filling in a snug
    // bounding box, no need to clip.
    let distance_between_lines = this.scaled_spacing() * params.multiline as f64 / params.density as f64;
    let lines = |v: Coord| (v as f64 / distance_between_lines).ceil() as Coord;
    let extents = (lines(bounding_box.min.x), lines(bounding_box.min.y), lines(bounding_box.max.x), lines(bounding_box.max.y));
    let resolution = scale_(params.resolution) / distance_between_lines;
    let mut output = if align {
        snug_bounding_box.translate(back);
        InfillPolylineOutput::new_clipper(snug_bounding_box, distance_between_lines)
    } else {
        InfillPolylineOutput::new(distance_between_lines)
    };
    generate(this.pattern, extents, resolution, distance_between_lines, params, &mut output);
    let polyline = Polyline::from_points(output.result());

    let mut polylines = vec![polyline.clone()];

    // Apply multiline offset if needed
    multiline_fill(&mut polylines, params, this.base.spacing as f32);

    if polyline.points.len() < 2 {
        return;
    }
    let mut polylines = intersection_pl(polylines.as_slice(), &expolygon);
    join_cut_outlines(&mut polylines, params);
    if polylines.is_empty() {
        return;
    }
    let mut chained = Polylines::new();
    if params.dont_connect() || params.density as f64 > 0.5 {
        // ORCA: special flag for flow rate calibration. The chords chained ahead of the
        // inside-out center spiral collide with it in opposing directions, raising a
        // tactile lip that the calibration reads. Only applies while the fill order is
        // Default, so it can be overridden from the calibration objects.
        let is_flow_calib = params.fill_order == SurfaceFillOrder::Default
            && params.extrusion_role == ExtrusionRole::TopSolidInfill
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
        } else if params.fill_order != SurfaceFillOrder::Default {
            // Orca: print the fragments in the order they appear along the generated
            // path, which runs from the center outwards. The Euclidean distance from
            // the center cannot be used for this: along the Octagram Spiral the radius
            // oscillates by far more than the ring spacing, so fragments of different
            // rings would interleave.
            restore_source_path_order(&polyline, &mut polylines);
            chained = polylines;
            if params.fill_order == SurfaceFillOrder::Inward {
                // The source path runs from the center outwards; flip everything for inward.
                chained.reverse();
                chained.iter_mut().for_each(|pl| pl.reverse());
            }
        } else {
            chained = chain_polylines(polylines, None);
        }
    } else {
        connect_infill_expolygon(polylines, &expolygon, &mut chained, this.base.spacing, params);
    }
    // paths must be repositioned and rotated back
    for pl in &mut chained {
        pl.translate(shift);
        pl.rotate(direction);
    }
    polylines_out.extend(chained);
}
