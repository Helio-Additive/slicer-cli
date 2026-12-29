//! Fill/FillSpiralInset.cpp: the loops of a concentric fill joined into as few continuous spirals as the surface allows.

use crate::clipper_utils::*;
use crate::fill_base::{Fill, FillParams};
use crate::fill_concentric::wall_tool_paths_params;
use crate::infill_pattern::SurfaceFillOrder;
use libslic3r::arachne::utils::extrusion_line::{to_thick_polyline, ExtrusionLine};
use libslic3r::arachne::wall_tool_paths::WallToolPaths;
use libslic3r::clipper_utils::cpp::union_pt_chained_outside_in;
use libslic3r::fill::fill_base::Fill as SharedFill;
use libslic3r::fill::fill_concentric::to_thick_polylines;
use libslic3r::geometry::{get_extents_expoly, BoundingBox, ExPolygon, Point, Points, Polygon, Polygons, Polyline, Polylines, ThickPolyline, ThickPolylines};
use libslic3r::{Coord, Result};
use libslic3r_snapmaker::fill_concentric::{all_extrusions, start_at_index};
use libslic3r_snapmaker::libslic3r::unscale_;
use std::f64::consts::PI;

/// `(a - b).cast<double>()`
fn diff_f64(a: Point, b: Point) -> (f64, f64) {
    ((a.x - b.x) as f64, (a.y - b.y) as f64)
}

/// `v.norm()`
fn norm(v: (f64, f64)) -> f64 {
    (v.0 * v.0 + v.1 * v.1).sqrt()
}

/// `a.x() * b.y() - a.y() * b.x()` as clang fuses it
fn cross(a: (f64, f64), b: (f64, f64)) -> f64 {
    a.0.mul_add(b.1, -(a.1 * b.0))
}

/// `a.dot(b)`
fn dot(a: (f64, f64), b: (f64, f64)) -> f64 {
    a.0 * b.0 + a.1 * b.1
}

/// FillSpiralInset.cpp:43-93 `static int find_spiral_start_corner(const Polygon& loop)`
///
/// Index of the corner the spiral should start at. Every following loop is split at the point nearest
/// the end of the one before it, so this choice propagates inwards and decides where the whole spiral
/// hands over from ring to ring. A tight corner is the worst place for it: there the next ring
/// retreats along the bisector by spacing/sin(angle), so the spiral has to strike out several spacings
/// to reach it instead of stepping across to a ring running parallel one spacing away.
///
/// A right angle is taken first when the loop has one. It clips cleanly, since the trimming below
/// scales with 1/sin(angle) and so is at its shortest and least sensitive there, and it holds its
/// shape as the loop is offset inwards, which keeps the handover in the same place ring after ring.
/// Failing that the widest corner is the flattest stretch on offer, which is the next best handover.
/// A straight point is no corner at all and only turns up as an artefact of the offsetting, so it is
/// skipped.
fn find_spiral_start_corner(loop_: &Polygon) -> i32 {
    let n = loop_.points.len();
    if n < 3 {
        return 0;
    }

    // cos(85 deg): a corner within five degrees of square counts as a right angle.
    let right_angle_cos = 0.08716;
    // cos(179 deg): anything flatter than this counts as a straight point rather than a corner.
    let straight_cos = -0.99985;

    // Only convex corners qualify. A reflex corner spans the same angle between its two edges but
    // bulges the other way, so the next ring in steps away from it along the bisector instead of
    // hugging it, and starting there hands over across a long diagonal on every single ring. Loops
    // arrive counter-clockwise, in which case a convex corner turns left, but check the winding
    // rather than trust it. A closed loop always has at least one convex corner.
    let convex_turn = if loop_.is_counter_clockwise() { 1.0 } else { -1.0 };

    let mut best_right_cos = right_angle_cos;
    let mut best_right = -1;
    let mut best_wide_cos = 1.0;
    let mut best_wide = -1;
    for i in 0..n {
        let p_prev = loop_.points[(i + n - 1) % n];
        let p = loop_.points[i];
        let p_next = loop_.points[(i + 1) % n];

        let e_in = diff_f64(p, p_prev);
        let e_out = diff_f64(p_next, p);
        let len1 = norm(e_in);
        let len2 = norm(e_out);
        if len1 < 1e-6 || len2 < 1e-6 {
            continue;
        }
        if convex_turn * cross(e_in, e_out) <= 0.0 {
            continue;
        }

        // Cosine of the angle the two edges span at the corner: 1 at a spike, 0 square, -1 straight.
        let cos_val = -dot(e_in, e_out) / (len1 * len2);
        if cos_val.abs() < best_right_cos {
            best_right_cos = cos_val.abs();
            best_right = i as i32;
        }
        if cos_val > straight_cos && cos_val < best_wide_cos {
            best_wide_cos = cos_val;
            best_wide = i as i32;
        }
    }
    if best_right >= 0 {
        return best_right;
    }
    // A loop smooth enough to have no corner at all, a circle say, hands over equally well anywhere.
    best_wide.max(0)
}

/// FillSpiralInset.cpp:95-111 `static double loop_clip_length(const Polyline& loop_path, const double gap)`
///
/// Length to trim off the end of a loop so that it does not overlap the start of the next one.
/// The theoretical gap is distance/sin(alpha), alpha being the angle between the last segment of the
/// loop and the first segment of the next one.
fn loop_clip_length(points: &Points, gap: f64) -> f64 {
    let p_prev = points[points.len() - 2];
    let p_last = points[points.len() - 1];
    let p_next = points[1];
    let v1 = diff_f64(p_last, p_prev);
    let v2 = diff_f64(p_next, p_last);
    if norm(v1) < 1e-6 || norm(v2) < 1e-6 {
        return gap;
    }

    let alpha = cross(v1, v2).abs().atan2(dot(v1, v2));
    // Outside 45deg < alpha < 120deg the 1/sin(alpha) term would clip far too much, so fall back to the plain gap.
    if alpha > PI / 4. && alpha < 2. * PI / 3. {
        gap / alpha.sin()
    } else {
        gap
    }
}

/// The path of one spiral, `PathType` of the C++: what differs between the plain and the variable width one. Widths run
/// two per segment, so every point added or removed takes a pair with it. (FillSpiralInset.cpp:113-197)
trait SpiralPath: Default {
    fn points(&self) -> &Points;
    fn reverse(&mut self);
    fn clip_path_end(&mut self, distance: f64);
    fn append_path(&mut self, src: Self);
    fn append_path_point(&mut self, point: Point);

    fn last_point(&self) -> Point {
        self.points()[self.points().len() - 1]
    }
}

/// A closed loop to chain, `LoopType` of the C++.
trait SpiralLoop {
    type Path: SpiralPath;

    /// FillSpiralInset.cpp:181-187 `leaves_a_centre_hole`. The classic loops all carry the same width, so the innermost one of
    /// an island can still ring an unfilled pin hole, which the spiral plugs by running into the middle. Arachne's walls widen
    /// to take up whatever is left over, so there is nothing there to plug and the stub would only double back over the wall
    /// that just filled it.
    const LEAVES_A_CENTRE_HOLE: bool;

    fn open_loop(&self, start_index: i32) -> Self::Path;
}

impl SpiralPath for Polyline {
    fn points(&self) -> &Points {
        &self.points
    }

    fn reverse(&mut self) {
        Polyline::reverse(self);
    }

    fn clip_path_end(&mut self, distance: f64) {
        self.clip_end(distance);
    }

    fn append_path(&mut self, src: Self) {
        self.append_move(src);
    }

    fn append_path_point(&mut self, point: Point) {
        self.points.push(point);
    }
}

impl SpiralLoop for Polygon {
    type Path = Polyline;
    const LEAVES_A_CENTRE_HOLE: bool = true;

    fn open_loop(&self, start_index: i32) -> Polyline {
        self.split_at_index(start_index)
    }
}

impl SpiralPath for ThickPolyline {
    fn points(&self) -> &Points {
        &self.points
    }

    fn reverse(&mut self) {
        ThickPolyline::reverse(self);
    }

    fn clip_path_end(&mut self, mut distance: f64) {
        // Polyline::clip_end() knows nothing about the widths, so walk back trimming the two together.
        while distance > 0. && self.points.len() >= 2 {
            let (Some(last), Some(w_end), Some(w_start)) = (self.points.pop(), self.widths.pop(), self.widths.pop()) else { break };

            let v = diff_f64(self.points[self.points.len() - 1], last);
            let len = norm(v);
            if len > distance {
                let t = distance / len;
                self.points.push(Point::new((last.x as f64 + v.0 * t) as Coord, (last.y as f64 + v.1 * t) as Coord));
                self.widths.push(w_start);
                self.widths.push((w_end - w_start).mul_add(1.0 - t, w_start));
                return;
            }
            distance -= len;
        }
        *self = ThickPolyline::default();
    }

    fn append_path(&mut self, mut src: Self) {
        if self.points.is_empty() {
            *self = src;
            return;
        }
        if self.points.last() == src.points.first() {
            // Carrying straight on from the same point, so there is no run across to give a width to.
            src.points.remove(0);
            src.widths.drain(..2);
        } else {
            // The run across to the next loop tapers between the two ends it joins.
            let w_from = self.widths[self.widths.len() - 1];
            let w_to = src.widths[0];
            self.widths.push(w_from);
            self.widths.push(w_to);
        }
        self.points.append(&mut src.points);
        self.widths.append(&mut src.widths);
    }

    fn append_path_point(&mut self, point: Point) {
        let w = self.widths[self.widths.len() - 1];
        self.points.push(point);
        self.widths.push(w);
        self.widths.push(w);
    }
}

impl SpiralLoop for ExtrusionLine {
    type Path = ThickPolyline;
    const LEAVES_A_CENTRE_HOLE: bool = false;

    fn open_loop(&self, start_index: i32) -> ThickPolyline {
        let mut path = to_thick_polyline(self);
        // start_at_index() rotates a closed path, and wants it closed with a matching width at both ends.
        if path.points.first() != path.points.last() {
            let (w_first, w_last) = (path.widths[0], path.widths[path.widths.len() - 1]);
            path.points.push(path.points[0]);
            path.widths.push(w_last);
            path.widths.push(w_first);
        }
        start_at_index(&mut path, start_index);
        path
    }
}

/// ExPolygon.cpp:82-96 `bool ExPolygon::contains(const Line &line) const`
fn contains_line(this: &ExPolygon, a: Point, b: Point) -> bool {
    let bbox1 = get_extents_expoly(this);
    let mut bbox2 = BoundingBox::new();
    bbox2.merge_point(a);
    bbox2.merge_point(b);
    if !bbox1.overlap(&bbox2) {
        return false;
    }
    diff_pl(std::slice::from_ref(&Polyline::from_points(vec![a, b])), this).is_empty()
}

/// FillSpiralInset.cpp:199-309 `generate_spiral_insets`
///
/// Chain the loops of one surface into as few continuous spirals as its shape allows. The loops arrive
/// ordered outside in, depth first, each paired with its outline in loop_outlines; every decision here
/// is made on those outlines, so the two kinds of loop take exactly the same route.
fn generate_spiral_insets<L: SpiralLoop>(params: &FillParams, loops: &[&L], loop_outlines: &[Polygon], distance: Coord, original_expoly: &ExPolygon) -> Vec<L::Path> {
    let mut output: Vec<L::Path> = Vec::new();
    let mut spiral = L::Path::default();
    let mut current_pos = Point::new(0, 0);
    // Index into loops of the innermost loop appended to the spiral currently being built.
    let mut innermost_loop: Option<usize> = None;

    // Whether the spiral can run straight from one point to the other. The run across is extruded,
    // not travelled, so it has to be a genuine step over to the ring alongside:
    //  - up to a ring spacing and a half it cannot leave the material, and needs no check at all,
    //    which covers all but a few of the loops;
    //  - beyond that it is tested against the surface, which catches the points that are close in a
    //    straight line but separated by a hole or a notch;
    //  - past four spacings it is refused outright. A handover does stretch at a corner, where the
    //    next ring retreats along the bisector by spacing/sin(angle), but four spacings is already a
    //    fifteen degree wedge, and down a wedge that tight the run across would trace the bisector,
    //    which is where the tail is filled from anyway. Anything longer is a traverse across the
    //    surface that prints over what it crosses. Breaking the spiral leaves the G-code to travel it.
    let free_hop = 1.5 * distance as f64;
    let max_hop = 4.0 * distance as f64;
    let reachable = |from: Point, to: Point| {
        let hop = from.distance_to(&to);
        hop <= max_hop && (hop <= free_hop || contains_line(original_expoly, from, to))
    };

    // The centre point plugs the pin hole left in the middle of an island, it is not meant to
    // traverse it, so it is only worth adding when the innermost loop has shrunk to about a ring.
    let max_center_stub = 2.0 * distance as f64;

    // Emit the spiral built so far as one path and start over on a fresh island.
    let flush_spiral = |spiral: &mut L::Path, innermost_loop: &mut Option<usize>, current_pos: &mut Point, output: &mut Vec<L::Path>| {
        if spiral.points().is_empty() {
            return;
        }
        // Run into the middle of the innermost loop so the island's centre is filled instead of being
        // left as a pin hole. Only where there is a hole to fill: the loop has to still enclose open
        // space once its own bead is accounted for, or the stub just runs back over that bead. And
        // the point has to sit inside the loop and be reachable, or it runs off across the surface.
        if let (Some(innermost_loop), true) = (*innermost_loop, L::LEAVES_A_CENTRE_HOLE) {
            let innermost = &loop_outlines[innermost_loop];
            let centroid = innermost.centroid();
            if !offset(innermost, -((0.5 * distance as f64) as f32)).is_empty()
                && centroid != spiral.last_point()
                && spiral.last_point().distance_to(&centroid) <= max_center_stub
                && innermost.contains(&centroid)
                && reachable(spiral.last_point(), centroid)
            {
                spiral.append_path_point(centroid);
            }
        }
        output.push(std::mem::take(spiral));
        *innermost_loop = None;
        *current_pos = Point::new(0, 0);
    };

    for i in 0..loops.len() {
        let outline = &loop_outlines[i];
        if outline.points.is_empty() {
            continue;
        }

        // The loop is opened into a path with the split point repeated at both ends, so a usable one
        // has at least 3 points. Both kinds of loop share the outline's indices, hence its start point.
        let start = if spiral.points().is_empty() { find_spiral_start_corner(outline) } else { current_pos.nearest_point_index(&outline.points) };
        let mut loop_path = loops[i].open_loop(start);
        if loop_path.points().len() < 3 {
            continue;
        }

        // Island jumping: the loops are ordered by their nesting, depth first, so the next one
        // continues the current spiral exactly when it lies inside the one just laid down. Distance
        // cannot stand in for that test: at a sharp corner the next ring retreats along the bisector
        // by spacing/sin(angle), which leaves it several spacings away while still being the very
        // next ring in, and the spiral would break off at every spike.
        let same_island = innermost_loop.is_some_and(|innermost_loop| loop_outlines[innermost_loop].contains(&loop_path.points()[0]));
        if !spiral.points().is_empty() && (!same_island || !reachable(spiral.last_point(), loop_path.points()[0])) {
            flush_spiral(&mut spiral, &mut innermost_loop, &mut current_pos, &mut output);
            loop_path = loops[i].open_loop(find_spiral_start_corner(outline));
            if loop_path.points().len() < 3 {
                continue;
            }
        }

        // Clip the end of the loop to leave room for the run into the next one. The last loop of the
        // surface has no successor, so it only gives up half of the gap.
        let gap = if i + 1 == loops.len() { 0.5 } else { 1.0 } * distance as f64;
        let length = loop_clip_length(loop_path.points(), gap);
        loop_path.clip_path_end(length);
        // Clipping empties the path when the loop is shorter than the clipping length, which happens
        // on the degenerate slivers that offsetting leaves behind. Such a loop carries no extrusion.
        if loop_path.points().len() < 2 {
            continue;
        }

        spiral.append_path(loop_path);
        innermost_loop = Some(i);
        current_pos = spiral.last_point();
    }

    flush_spiral(&mut spiral, &mut innermost_loop, &mut current_pos, &mut output);

    // An outward fill order runs every spiral from its centre to its outer edge, innermost island first.
    if params.fill_order != SurfaceFillOrder::Inward {
        output.iter_mut().for_each(|path| path.reverse());
        output.reverse();
    }

    output
}

/// FillSpiralInset.cpp:311-346 `FillSpiralInset::_fill_surface_single(..., Polylines &)`
pub(crate) fn fill_surface_single(this: &mut Fill, params: &FillParams, _direction: (f32, Point), expolygon: ExPolygon, polylines_out: &mut Polylines) {
    let bounding_box = expolygon.contour.bounding_box();

    let min_spacing = this.scaled_spacing() as Coord;
    let mut distance = (min_spacing as f32 / params.density) as Coord;

    if params.density > 0.9999f32 && !params.dont_adjust {
        distance = SharedFill::_adjust_solid_spacing(bounding_box.size().x, distance);
        this.base.spacing = unscale_(distance as f64);
    }

    let mut loops: Polygons = expolygon.to_polygons();

    // (The C++ moves the expolygon from here on, so the spirals below are tested against an empty one.)
    let mut last = vec![expolygon];
    while !last.is_empty() {
        last = offset2_ex(last.as_slice(), -(distance + min_spacing / 2) as f32, (min_spacing / 2) as f32);
        loops.extend(to_polygons(last.as_slice()));
    }

    // Orders the loops outside in, depth first, which is the order the chaining below expects.
    let loops = union_pt_chained_outside_in(&loops);

    let loop_refs: Vec<&Polygon> = loops.iter().collect();
    polylines_out.extend(generate_spiral_insets(params, &loop_refs, &loops, distance, &ExPolygon::default()));
}

/// FillSpiralInset.cpp:348-494 `FillSpiralInset::_fill_surface_single(..., ThickPolylines &)`
pub(crate) fn fill_surface_single_arachne(this: &mut Fill, params: &FillParams, expolygon: ExPolygon, thick_polylines_out: &mut ThickPolylines) -> Result<()> {
    // Only a solid surface is worth the variable width walls; a sparse one falls back to plain loops.
    if params.density <= 0.9999f32 || params.dont_adjust {
        let mut polylines = Polylines::new();
        fill_surface_single(this, params, (0., Point::new(0, 0)), expolygon, &mut polylines);
        thick_polylines_out.extend(to_thick_polylines(polylines, (this.scaled_spacing() as Coord) as f64));
        return Ok(());
    }

    // no rotation is supported for this infill pattern
    let bbox_size = expolygon.contour.bounding_box().size();
    let min_spacing = this.scaled_spacing() as Coord;

    let loops_count = bbox_size.x.max(bbox_size.y) / min_spacing + 1;
    let polygons: Polygons = offset(&expolygon, min_spacing as f32 / 2.);

    let input_params = wall_tool_paths_params(this, |min_nozzle_diameter| (1.0 * min_nozzle_diameter) as f32);
    let mut wall_tool_paths = WallToolPaths::new(polygons, min_spacing, min_spacing, loops_count as usize, 0, params.layer_height, input_params);
    let all_extrusions = all_extrusions(&mut wall_tool_paths);

    // Open walls are the thin features Arachne fits between the closed ones. They cannot join a
    // spiral, so they go out as they are; leaving them behind is what would put the gaps back.
    let mut walls: Vec<&ExtrusionLine> = Vec::new();
    let mut wall_outlines = Polygons::new();
    let mut open_walls = ThickPolylines::new();
    for wall in &all_extrusions {
        if wall.is_closed {
            walls.push(wall);
            wall_outlines.push(wall.to_polygon());
        } else {
            open_walls.push(to_thick_polyline(wall));
        }
    }

    // Arachne hands the walls back grouped by inset, which is not their nesting: around a hole the
    // wall of a given inset lies inside the wall of that same inset around the contour. Nest them by
    // containment instead, so the spiral follows one island all the way in before starting the next,
    // the same order union_pt_chained_outside_in gives the classic path above.
    let wall_count = walls.len();
    let mut nesting_depth = vec![0; wall_count];
    let mut parent: Vec<Option<usize>> = vec![None; wall_count];
    let mut inside = vec![false; wall_count * wall_count];
    for i in 0..wall_count {
        for j in 0..wall_count {
            if i != j && wall_outlines[j].contains(&walls[i].junctions[0].p) {
                inside[i * wall_count + j] = true;
                nesting_depth[i] += 1;
            }
        }
    }
    // The innermost of the walls containing this one, which is the deepest of them, is its parent.
    for i in 0..wall_count {
        for j in 0..wall_count {
            if inside[i * wall_count + j] && parent[i].is_none_or(|parent| nesting_depth[parent] < nesting_depth[j]) {
                parent[i] = Some(j);
            }
        }
    }

    fn descend(idx: usize, parent: &[Option<usize>], order: &mut Vec<usize>) {
        order.push(idx);
        for k in 0..parent.len() {
            if parent[k] == Some(idx) {
                descend(k, parent, order);
            }
        }
    }
    let mut order: Vec<usize> = Vec::with_capacity(wall_count);
    for i in 0..wall_count {
        if parent[i].is_none() {
            descend(i, &parent, &mut order);
        }
    }
    let ordered: Vec<&ExtrusionLine> = order.iter().map(|&idx| walls[idx]).collect();
    let outlines: Polygons = order.iter().map(|&idx| wall_outlines[idx].clone()).collect();

    let spirals = generate_spiral_insets(params, &ordered, &outlines, min_spacing, &expolygon);
    if spirals.is_empty() {
        thick_polylines_out.extend(open_walls);
        return Ok(());
    }

    // The open walls lie mostly down the middle of an island, so each one prints at the centre end
    // of the nearest spiral, before an outward spiral and after an inward one, rather than after
    // every spiral, which brought the nozzle back across the surface for them.
    let outward = params.fill_order != SurfaceFillOrder::Inward;
    let first_point = |path: &ThickPolyline| path.points[0];
    let last_point = |path: &ThickPolyline| path.points[path.points.len() - 1];
    let centre = |spiral: &ThickPolyline| if outward { first_point(spiral) } else { last_point(spiral) };
    let dist2 = |a: Point, b: Point| {
        let d = diff_f64(a, b);
        d.0 * d.0 + d.1 * d.1
    };
    let mut beside: Vec<ThickPolylines> = vec![ThickPolylines::new(); spirals.len()];
    for wall in open_walls {
        let mut nearest = 0;
        let mut best = f64::MAX;
        for (k, spiral) in spirals.iter().enumerate() {
            let c = centre(spiral);
            let d = dist2(first_point(&wall), c).min(dist2(last_point(&wall), c));
            if d < best {
                best = d;
                nearest = k;
            }
        }
        beside[nearest].push(wall);
    }

    for (spiral, mut walls) in spirals.into_iter().zip(beside) {
        // Chain the walls away from the centre end, nearest end first.
        let mut pos = centre(&spiral);
        for i in 0..walls.len() {
            let mut next = i;
            let mut flip = false;
            let mut best = f64::MAX;
            for (j, wall) in walls.iter().enumerate().skip(i) {
                for f in [false, true] {
                    let d = dist2(if f { last_point(wall) } else { first_point(wall) }, pos);
                    if d < best {
                        best = d;
                        next = j;
                        flip = f;
                    }
                }
            }
            walls.swap(i, next);
            if flip {
                walls[i].reverse();
            }
            pos = last_point(&walls[i]);
        }
        if outward {
            // Printed backwards, the chain ends at the centre, where the spiral starts.
            walls.reverse();
            walls.iter_mut().for_each(|wall| wall.reverse());
            thick_polylines_out.extend(walls);
            thick_polylines_out.push(spiral);
        } else {
            thick_polylines_out.push(spiral);
            thick_polylines_out.extend(walls);
        }
    }
    Ok(())
}
