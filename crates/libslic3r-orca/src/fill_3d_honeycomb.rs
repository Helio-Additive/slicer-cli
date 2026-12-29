//! Fill/Fill3DHoneycomb.cpp: horizontal slices of the edges of a space filling truncated octahedron tesselation, with the
//! connectors at the ends of the waves, several lines to a wave and closed tops.

use crate::clipper_utils::*;
use crate::fill_base::{remove_short, rotate_back, Fill, FillParams};
use crate::fill_corner_smoothing::smooth_polyline_corners;
use libslic3r::fill::fill3_d_honeycomb::{sgn, tri_wave, troct_wave};
use libslic3r::geometry::{align_to_grid_point, ExPolygon, Point, Polyline, Polylines};
use libslic3r::libslic3r::{PointRound, EPSILON};
use libslic3r::Coord;
use libslic3r_snapmaker::libslic3r::scale_;

/// `Point(double, double)`
fn point(x: f64, y: f64) -> Point {
    Point::new(x.point_round() as Coord, y.point_round() as Coord)
}

/// Where in the period of the pattern a height is, from 0 to 1.
fn z_cycle(z_pos: f64, grid_size: f64) -> f64 {
    ((z_pos + grid_size / 2.) % (grid_size * 2.)) / (grid_size * 2.)
}

/// Fill3DHoneycomb.cpp:75-88. The important points of curve change within a truncated octahedron wave.
fn get_critical_points(z_pos: f64, grid_size: f64) -> Vec<f64> {
    let perp_offset = (tri_wave(z_pos, grid_size) / 2.).abs();
    let normalised_offset = perp_offset / grid_size;
    if normalised_offset > 0. {
        vec![
            grid_size * (0. + normalised_offset),
            grid_size * (1. - normalised_offset),
            grid_size * (1. + normalised_offset),
            grid_size * (2. - normalised_offset),
        ]
    } else {
        Vec::new()
    }
}

/// Fill3DHoneycomb.cpp:92-178. Add additional dense fill in line with the pattern direction to cover the top squares of the
/// pattern.
fn add_tops(z_pos: f64, grid_size: f64, length_x: f64, length_y: f64, mut spacing: f64, multiline_count: usize, top_distance: usize) -> Polylines {
    let count = multiline_count as f64;
    let print_vert = z_cycle(z_pos, grid_size) < 0.5;
    let offset_x = count;
    let offset_y = count;
    let perp_offset = (tri_wave(z_pos, grid_size) / 2.).abs();
    let grid_point = grid_size * (0. + perp_offset / grid_size);
    let top_offset = grid_size / 2.0 - troct_wave(grid_point, grid_size, z_pos).abs();
    let multiline_adjust = (2f64.sqrt() - 1.0) / 2.;
    let mut lines = Polylines::new();
    let mut grid_start_l = grid_size * 0.5 - top_offset;
    let mut grid_end_l = grid_size * 0.5 + top_offset;
    if top_distance == 0 && multiline_count == 1 {
        // extend out a little bit on the first layer to help fuse the cover
        grid_start_l -= spacing;
        grid_end_l += spacing;
    } else if multiline_count > 1 {
        // match start point to the corner edge
        grid_start_l = (-(spacing * count)).mul_add(multiline_adjust, grid_start_l);
        grid_end_l = (spacing * count).mul_add(multiline_adjust, grid_end_l);
    }
    // top cover extents perpendicular to the direction of travel
    let mut grid_start_p = grid_size * 0.5 - top_offset + spacing * count / 2. + spacing / 2.;
    let mut grid_end_p = grid_size * 0.5 + top_offset - spacing * count / 2. - spacing / 2.;
    // if the print direction needs to be rotated, then swap the extents
    if top_distance % 2 == 0 {
        std::mem::swap(&mut grid_start_l, &mut grid_start_p);
        std::mem::swap(&mut grid_end_l, &mut grid_end_p);
    }
    // adjust spacing so that it starts and ends on exactly the right place
    // and increase fill density slightly to reduce gaps
    let region_count = ((grid_end_p - grid_start_p) / (spacing / 2f64.sqrt())).floor();
    if region_count <= 0. {
        return lines;
    }
    spacing = (grid_end_p - grid_start_p) / region_count;
    let end_margin = count * (spacing + 1.) / 2.;
    let mut x = offset_x;
    let mut xm = 0;
    while x <= length_x {
        let mut y = offset_y;
        let mut ym = 0;
        while y <= length_y {
            if ((xm ^ ym) == 1) != print_vert {
                let mut new_points = Polyline::new();
                let mut dir_mod = xm ^ ym;
                if print_vert as usize == top_distance % 2 {
                    if y < (-(spacing * count)).mul_add(1.5, length_y) {
                        let end_p_mod = (length_x - end_margin).min(x + grid_end_p) - x;
                        let end_l_mod = (length_y - end_margin).min(y + grid_end_l) - y;
                        let mut xi = grid_start_p;
                        while xi < end_p_mod + EPSILON {
                            let ends = [point(x + xi, y + grid_start_l), point(x + xi, y + end_l_mod)];
                            new_points.points.extend(if dir_mod == 0 { ends } else { [ends[1], ends[0]] });
                            xi += spacing;
                            dir_mod ^= 1;
                        }
                    }
                } else if x < (-(spacing * count)).mul_add(1.5, length_x) {
                    let end_p_mod = (length_y - end_margin).min(y + grid_end_p) - y;
                    let end_l_mod = (length_x - end_margin).min(x + grid_end_l) - x;
                    let mut yi = grid_start_p;
                    while yi < end_p_mod + EPSILON {
                        let ends = [point(x + grid_start_l, y + yi), point(x + end_l_mod, y + yi)];
                        new_points.points.extend(if dir_mod == 0 { ends } else { [ends[1], ends[0]] });
                        yi += spacing;
                        dir_mod ^= 1;
                    }
                }
                lines.push(new_points);
            }
            y += grid_size;
            ym ^= 1;
        }
        x += grid_size;
        xm ^= 1;
    }
    lines
}

/// `(li - ((multiline_count - 1) / 2.)) * spacing`: how far a line of a wave is from the middle of the wave
fn line_offset(li: usize, multiline_count: usize, spacing: f64) -> f64 {
    (li as f64 - ((multiline_count - 1) as f64 / 2.)) * spacing
}

/// `ceil((length - EPSILON) / gridSize) * gridSize`
fn grid_max(length: f64, grid_size: f64) -> f64 {
    ((length - EPSILON) / grid_size).ceil() * grid_size
}

/// Fill3DHoneycomb.cpp:182-241. Generate a set of polylines that complete octahedron curves on the extremities of a pattern.
fn make_end_points(z_pos: f64, grid_size: f64, crit_points: &[f64], length_x: f64, length_y: f64, spacing: f64, multiline_count: usize) -> Polylines {
    let mut lines = Polylines::new();
    let z_cycle = z_cycle(z_pos, grid_size);
    let print_vert = z_cycle < 0.5;
    let print_horiz = z_cycle >= 0.5;
    let z_flip_offset = if (sgn(z_cycle % 0.5 - 0.25) > 0) == print_vert { 0. } else { 1. };
    // `printHoriz ? Point(across, along) : Point(along, across)`
    let at = |across: f64, along: f64| if print_horiz { point(across, along) } else { point(along, across) };
    // create templates for copying
    let mut start_lines = Polylines::new();
    let mut end_lines = Polylines::new();
    for li in 0..multiline_count {
        let o_adj = line_offset(li, multiline_count, spacing); // orthogonal line adjustment
        let d_adj = o_adj * 2f64.sqrt(); // diagonal line adjustment
        let mut start_line = Polyline::new();
        let mut end_line = Polyline::new();
        // Left Bottom; Bottom Left
        start_line.points.push(at(o_adj, -d_adj));
        // Right Bottom; Top Left
        end_line.points.push(at(-o_adj, -d_adj));
        for pi in 0..2 {
            let p_dir = pi as f64 * 2. - 1.;
            let p_adj = p_dir * (2f64.sqrt() - 1.) * o_adj;
            let troct_offset = troct_wave(crit_points[pi], grid_size, z_pos).abs();
            start_line.points.push(at(-troct_offset, crit_points[pi] + p_adj));
            end_line.points.push(at(troct_offset, crit_points[pi] + p_adj));
        }
        // Left Top; Bottom Right
        start_line.points.push(at(o_adj, grid_size + d_adj));
        // Right Top; Top Right
        end_line.points.push(at(-o_adj, grid_size + d_adj));
        start_lines.push(start_line);
        end_lines.push(end_line);
    }
    let grid_max_x = grid_max(length_x, grid_size);
    let grid_max_y = grid_max(length_y, grid_size);
    for li in 0..multiline_count {
        let ml_factor = line_offset(li, multiline_count, spacing);
        let mut c_loc = z_flip_offset * grid_size;
        while c_loc < (if print_horiz { grid_max_y } else { grid_max_x }) - EPSILON {
            let mut ts_line = start_lines[li].clone();
            let mut te_line = end_lines[li].clone();
            ts_line.translate(if print_vert { point(c_loc, -ml_factor) } else { point(-ml_factor, c_loc) });
            te_line.translate(if print_vert { point(c_loc, grid_max_y + ml_factor) } else { point(grid_max_x + ml_factor, c_loc) });
            lines.push(ts_line);
            lines.push(te_line);
            c_loc += grid_size * 2.;
        }
    }
    lines
}

/// Fill3DHoneycomb.cpp:246-276. Generate a polyline that describes a single path segment through the infill in the same
/// direction as the basic printing line (i.e. X points for columns, Y points for rows).
fn pattern_points(z_pos: f64, grid_size: f64, crit_points: &[f64], grid_length: f64, perp_dir: f64, print_dir: i32, o_adj: f64) -> Polyline {
    let mut line = Polyline::new();
    let d_adj = o_adj * (2f64.sqrt() - 1.); // additional diagonal adjustment
    let z_flip_direction = sgn(z_cycle(z_pos, grid_size) % 0.5 - 0.25) as f64;
    let mut pi_ofs = 0;
    line.points.push(if print_dir == 1 { point(d_adj, 0.) } else { point(0., d_adj) });
    let grid_max = grid_max(grid_length, grid_size);
    let mut c_loc = 0.;
    while c_loc < grid_max {
        for pi in pi_ofs..pi_ofs + 2 {
            let offset = troct_wave(crit_points[pi], grid_size, z_pos);
            let pos_flip = (((pi + 1) % 4) / 2) as f64 * 2. - 1.;
            let pos_lin = c_loc - (pi_ofs as f64 * grid_size / 2.) + crit_points[pi];
            let pos_perp = offset * perp_dir;
            let along = pos_lin + pos_flip * d_adj * perp_dir * z_flip_direction * print_dir as f64;
            line.points.push(if print_dir == 1 { point(pos_perp, along) } else { point(along, pos_perp) });
        }
        c_loc += grid_size;
        pi_ofs = (pi_ofs + 2) % 4;
    }
    line.points.push(if print_dir == 1 { point(d_adj, grid_max) } else { point(grid_max, d_adj) });
    line
}

/// Fill3DHoneycomb.cpp:280-309. Generate a set of curves (array of array of 2d points) that describe a horizontal slice of a
/// truncated regular octahedron.
fn make_zig_zag(z_pos: f64, grid_size: f64, length_x: f64, length_y: f64, spacing: f64, multiline_count: usize) -> Polylines {
    let mut lines = Polylines::new();
    let crit_points = get_critical_points(z_pos, grid_size);
    let print_vert = z_cycle(z_pos, grid_size) < 0.5;
    let mut perp_dir = -1;
    let mut perp_dir_pattern = -1.;
    let (along, print_dir) = if print_vert { (length_y, 1) } else { (length_x, -1) };
    let grid_max = grid_max(if print_vert { length_x } else { length_y }, grid_size);
    let mut p_pos = 0.;
    while p_pos < grid_max {
        for li in 0..multiline_count {
            let o_adj = line_offset(li, multiline_count, spacing); // orthogonal line adjustment
            let mut new_points = pattern_points(z_pos, grid_size, &crit_points, along, perp_dir_pattern, print_dir, o_adj);
            if perp_dir == 1 {
                new_points.points.reverse();
            }
            new_points.translate(if print_vert { point(p_pos + o_adj, 0.) } else { point(0., p_pos + o_adj) });
            lines.push(new_points);
            perp_dir *= -1;
        }
        p_pos += grid_size;
        perp_dir_pattern *= -1.;
    }
    lines
}

/// Fill3DHoneycomb.cpp:318-350. Generate a set of curves (array of array of 2d points) that describe a horizontal slice of a
/// truncated regular octahedron with a specified grid square size. `complete_tops` encloses the square tops.
#[allow(clippy::too_many_arguments)]
fn make_grid(z: f64, z_last: f64, grid_size: f64, length_x: f64, length_y: f64, complete_tops: bool, spacing: f64, multiline_count: usize, layer_count: usize) -> Polylines {
    let print_vert = z_cycle(z, grid_size) < 0.5;
    let print_vert_last = z_cycle(z_last, grid_size) < 0.5;
    let mut result = make_zig_zag(z, grid_size, length_x, length_y, spacing, multiline_count);
    // add end connectors
    let crit_points = get_critical_points(z, grid_size);
    result.extend(make_end_points(z, grid_size, &crit_points, length_x, length_y, spacing, multiline_count));
    // add tops for the first <multiline_count> layers in each cycle
    if complete_tops && print_vert != print_vert_last {
        let layer_height = (z - z_last) / (multiline_count * layer_count) as f64;
        let mut top_distance = 0;
        let mut z_check = z;
        while z_check >= z_last + EPSILON {
            if print_vert != (z_cycle(z_check, grid_size) < 0.5) {
                break;
            }
            z_check = (-layer_height).mul_add(layer_count as f64, z_check);
            top_distance += 1;
        }
        result.extend(add_tops(z, grid_size, length_x, length_y, spacing, multiline_count, top_distance));
    }
    result
}

/// Fill3DHoneycomb.cpp:361-435 `Fill3DHoneycomb::_fill_surface_single`
pub(crate) fn fill_surface_single(this: &Fill, params: &FillParams, thickness_layers: usize, mut expolygon: ExPolygon, polylines_out: &mut Polylines) {
    // Support infill angle
    let infill_angle = this.base.angle;
    if infill_angle.abs() as f64 >= EPSILON {
        expolygon.rotate(-infill_angle as f64);
    }
    let mut bb = expolygon.contour.bounding_box();

    // Increase the bounding box outwards to avoid edge clipping artefacts
    let expand_size = (5. * this.scaled_spacing()) as Coord;
    bb.offset(expand_size as f64);

    // Adjustment for combining infill setting
    let layers_per_slice = thickness_layers.max(1);

    // Note: with equally-scaled X/Y/Z, the pattern will create a vertically-stretched
    // truncated octahedron; so Z is pre-adjusted first by scaling by sqrt(2)
    let mut z_scale = 2f64.sqrt();

    // Density adjustment to account for the additional distance of
    // octagram curves. [This only strictly applies for a rectangular
    // area where the total Z travel distance is a multiple of the
    // spacing]
    // = 4 * integrate(func=4*x(sqrt(2) - 1) + 1, from=0, to=0.25)
    // = (sqrt(2) + 1) / 2 [... I think]
    // make a first guess at the preferred grid Size (in unscaled units)
    let preferred_grid_size = |scale: f64| this.scaled_spacing() * scale * params.multiline as f64 / params.density as f64;
    let mut grid_size = preferred_grid_size((z_scale + 1.) / 2.);
    let layer_height = scale_(params.layer_height);
    let mut layers_per_module = ((grid_size * 2.) / (z_scale * layer_height) + 0.05).floor();
    // If a density over 42% is requested, set an exact layer pattern
    if params.density as f64 > 0.42 || layers_per_module < 2. {
        layers_per_module = 2.;
        // re-adjust the grid size for a partial octahedral path
        // (scale of 1.1 guessed based on modeling)
        grid_size = preferred_grid_size(1.1);
        // re-adjust zScale to make layering consistent
        z_scale = (grid_size * 2.) / (layers_per_module * layer_height);
    }

    // align bounding box to a multiple of the octahedron grid so that
    // layers with different starting points have matching origins
    bb.merge_point(align_to_grid_point(bb.min, point(grid_size * 2., grid_size * 2.)));

    // Z adjustment to start at the widest point for the lowest layer
    let start_offset = grid_size / 2. + scale_(params.layer_height / 2.);
    let z = this.base.z;
    let z_last = (-(params.layer_height * params.multiline as f64)).mul_add(layers_per_slice as f64, z);
    let size = bb.size();
    // generate pattern
    let mut polylines = make_grid(
        scale_(z).mul_add(z_scale, start_offset),
        scale_(z_last).mul_add(z_scale, start_offset),
        grid_size,
        size.x as f64,
        size.y as f64,
        params.infill_complete_top,
        this.scaled_spacing(),
        params.multiline as usize,
        layers_per_slice,
    );

    // move pattern in place
    for pl in &mut polylines {
        pl.translate(bb.min);
        // Orca: round the corners of the octahedral wave. The layers where the wave degenerates to a
        // straight line have no corner to round.
        smooth_polyline_corners(pl, params.corner_smoothing(), 0., None);
    }

    // Note: multiline fill adjustment is carried out in this code,
    // rather than using the multiline_fill function

    // clip pattern to boundaries, chain the clipped polylines
    let mut polylines = intersection_pl(polylines.as_slice(), expolygon.to_polygons().as_slice());
    remove_short(this, &mut polylines);

    // copy from fliplines
    if !polylines.is_empty() {
        let infill_start_idx = polylines_out.len(); // only rotate what belongs to us.
        // connect lines
        Fill::chain_or_connect_infill(polylines, &expolygon, polylines_out, this.base.spacing, params);
        // rotate back
        rotate_back(infill_angle, &mut polylines_out[infill_start_idx..]);
    }
}
