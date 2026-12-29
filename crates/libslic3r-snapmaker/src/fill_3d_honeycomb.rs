//! Fill/Fill3DHoneycomb.cpp. The slices of the truncated octahedrons are the shared crate's; the lines are joined by
//! `chain_or_connect_infill`.

use crate::clipper_utils::*;
use crate::fill_base::{remove_short, rotate_back, Fill, FillParams};
use crate::libslic3r::scale_;
use libslic3r::fill::fill3_d_honeycomb::make_grid;
use libslic3r::fill::fill_base::multiline_fill;
use libslic3r::geometry::{align_to_grid_point, ExPolygon, Point, Polylines};
use libslic3r::libslic3r::{PointRound, EPSILON};

/// Fill3DHoneycomb.cpp:190-297 `Fill3DHoneycomb::_fill_surface_single`
pub(crate) fn fill_surface_single(this: &Fill, params: &FillParams, thickness_layers: usize, mut expolygon: ExPolygon, polylines_out: &mut Polylines) {
    let spacing = this.base.spacing;
    // no rotation is supported for this infill pattern
    // Support infill angle
    let infill_angle = this.base.angle;
    if infill_angle.abs() as f64 >= EPSILON {
        expolygon.rotate(-infill_angle as f64);
    }
    let mut bb = expolygon.contour.bounding_box();

    // Note: with equally-scaled X/Y/Z, the pattern will create a vertically-stretched
    // truncated octahedron; so Z is pre-adjusted first by scaling by sqrt(2)
    let mut z_scale = 2f64.sqrt();

    // adjustment to account for the additional distance of octagram curves
    // note: this only strictly applies for a rectangular area where the total
    //       Z travel distance is a multiple of the spacing... but it should
    //       be at least better than the prevous estimate which assumed straight
    //       lines
    // = 4 * integrate(func=4*x(sqrt(2) - 1) + 1, from=0, to=0.25)
    // = (sqrt(2) + 1) / 2 [... I think]
    // make a first guess at the preferred grid Size
    let preferred_grid_size = |scale: f64| scale_(spacing) * scale * params.multiline as f64 / params.density as f64;
    let mut grid_size = preferred_grid_size((z_scale + 1.) / 2.);

    // This density calculation is incorrect for many values > 25%, possibly
    // due to quantisation error, so this value is used as a first guess, then the
    // Z scale is adjusted to make the layer patterns consistent / symmetric
    // This means that the resultant infill won't be an ideal truncated octahedron,
    // but it should look better than the equivalent quantised version

    let layer_height = scale_(thickness_layers as f64);
    // ceiling to an integer value of layers per Z
    // (with a little nudge in case it's close to perfect)
    let mut layers_per_module = ((grid_size * 2.) / (z_scale * layer_height) + 0.05).floor();
    if params.density as f64 > 0.42 {
        // exact layer pattern for >42% density
        layers_per_module = 2.;
        // re-adjust the grid size for a partial octahedral path
        // (scale of 1.1 guessed based on modeling)
        grid_size = preferred_grid_size(1.1);
        // re-adjust zScale to make layering consistent
        z_scale = (grid_size * 2.) / (layers_per_module * layer_height);
    } else {
        if layers_per_module < 2. {
            layers_per_module = 2.;
        }
        // re-adjust zScale to make layering consistent
        z_scale = (grid_size * 2.) / (layers_per_module * layer_height);
        // re-adjust the grid size to account for the new zScale
        grid_size = preferred_grid_size((z_scale + 1.) / 2.);
        // re-calculate layersPerModule and zScale
        layers_per_module = ((grid_size * 2.) / (z_scale * layer_height) + 0.05).floor();
        if layers_per_module < 2. {
            layers_per_module = 2.;
        }
        z_scale = (grid_size * 2.) / (layers_per_module * layer_height);
    }

    // align bounding box to a multiple of our honeycomb grid module
    // (a module is 2*$gridSize since one $gridSize half-module is
    // growing while the other $gridSize half-module is shrinking)
    let module = (grid_size * 4.).point_round() as i64;
    bb.merge_point(align_to_grid_point(bb.min, Point::new(module, module)));

    // generate pattern
    let size = bb.size();
    let mut polylines = make_grid(scale_(this.base.z) * z_scale, grid_size, size.x as f64, size.y as f64, !params.dont_adjust);

    // move pattern in place
    for pl in &mut polylines {
        pl.translate(bb.min);
        pl.simplify(5. * spacing); // simplify to 5x line width
    }

    // Apply multiline offset if needed
    multiline_fill(&mut polylines, &params.shared(), spacing as f32);

    // clip pattern to boundaries, chain the clipped polylines
    let mut polylines = intersection_pl(polylines.as_slice(), expolygon.to_polygons().as_slice());
    remove_short(this, &mut polylines);

    // copy from fliplines
    if !polylines.is_empty() {
        let infill_start_idx = polylines_out.len(); // only rotate what belongs to us.
        // connect lines
        Fill::chain_or_connect_infill(polylines, &expolygon, polylines_out, spacing, params);

        // rotate back
        rotate_back(infill_angle, &mut polylines_out[infill_start_idx..]);
    }
}
