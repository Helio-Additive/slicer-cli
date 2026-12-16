//! Fill/FillCornerSmoothing.hpp and Fill/FillCornerSmoothing.cpp: the sharp vertices of an infill path replaced with curves
//! that join the adjoining straight legs. A file of OrcaSlicer's own.

use libslic3r::geometry::{Point, Points, Polygon, Polyline};
use libslic3r::libslic3r::EPSILON;
use libslic3r::multi_point::remove_duplicate_points;
use std::cell::RefCell;
use std::collections::HashMap;
use std::rc::Rc;

type Vec2d = [f64; 2];

// The operations of Eigen's vectors: none of them is fused.
fn add(a: Vec2d, b: Vec2d) -> Vec2d {
    [a[0] + b[0], a[1] + b[1]]
}

fn sub(a: Vec2d, b: Vec2d) -> Vec2d {
    [a[0] - b[0], a[1] - b[1]]
}

fn mul(s: f64, a: Vec2d) -> Vec2d {
    [s * a[0], s * a[1]]
}

fn div(a: Vec2d, s: f64) -> Vec2d {
    [a[0] / s, a[1] / s]
}

fn dot(a: Vec2d, b: Vec2d) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

fn norm(a: Vec2d) -> f64 {
    dot(a, a).sqrt()
}

/// Point.hpp `cross2()`, also where the C++ writes the two products out.
fn cross2(a: Vec2d, b: Vec2d) -> f64 {
    a[0].mul_add(b[1], -(a[1] * b[0]))
}

/// FillCornerSmoothing.hpp:18-21. NaN or infinite factors disable the smoothing, everything else is clamped to <0, 1>.
pub fn sanitize_smooth_factor(smooth_factor: f64) -> f64 {
    if smooth_factor.is_finite() {
        smooth_factor.clamp(0., 1.)
    } else {
        0.
    }
}

/// FillCornerSmoothing.hpp:26-34 `struct CornerSmoothing`. How the corners of an infill path are rounded. The tolerance is
/// in the units of the points the smoother is fed.
#[derive(Clone, Copy, Debug, Default)]
pub struct CornerSmoothing {
    /// Fraction of the shorter adjoining leg a curve may reach along it, relative to half of that leg.
    pub factor: f64,
    /// corner_smoothing_tolerance() of the G-code resolution: a rounded corner keeps within it of its curve, and its
    /// vertices stand out of the path by at least it, so that simplifying the path to the resolution keeps them.
    pub tolerance: f64,
}

/// FillCornerSmoothing.hpp:36-39 `CornerFilter`. Decides whether a corner may be replaced by the curve that leaves the path
/// at `from` and rejoins it at `to`, both in the coordinate system of the pushed points.
pub type CornerFilter<'a> = Box<dyn Fn(Vec2d, Vec2d) -> bool + 'a>;

/// Turns sharper than this are left untouched: both ends of the curve replacing such a corner nearly coincide, so the corner
/// would be rounded into a degenerate loop instead of a hairpin.
const MIN_SMOOTHED_TURN_COSINE: f64 = -0.9;
/// Spacing of the control points of the corner curve along each leg, as a fraction of the reach.
const CONTROL_SPACING: f64 = 0.3;
/// Bounds the vertices of a corner whatever the tolerance.
const MAX_CORNER_VERTICES: usize = 256;
/// Bounds the corners a smoother keeps, for paths turning by ever new angles.
const MAX_CACHED_CORNERS: usize = 4096;
/// Finer corners turn unevenly on the 0.001 mm grid of the G-code and send more moves than printer hosts plan in time.
const MIN_CORNER_TOLERANCE: f64 = 0.005;

/// The control points of the quintic Bezier corner curve.
type ControlPoints = [Vec2d; 6];

/// FillCornerSmoothing.cpp:35-44. The control points of the corner curve in a frame where the incoming leg runs along +x
/// into the corner at the origin and the outgoing leg leaves it turning left.
fn bezier_control_points(reach: f64, outgoing: Vec2d) -> ControlPoints {
    let spacing = CONTROL_SPACING * reach;
    let second = (-2f64).mul_add(spacing, reach);
    [
        [-reach, 0.],
        [-(reach - spacing), 0.],
        [-second, 0.],
        mul(second, outgoing),
        mul(reach - spacing, outgoing),
        mul(reach, outgoing),
    ]
}

/// One step of de Casteljau over the first `count` points.
fn casteljau(work: &mut ControlPoints, count: usize, t: f64) {
    for i in 0..count - 1 {
        work[i] = add(mul(1. - t, work[i]), mul(t, work[i + 1]));
    }
}

/// FillCornerSmoothing.cpp:46-56. The first and second derivatives of the curve, by de Casteljau down to its last three
/// points.
fn bezier_derivatives(control: &ControlPoints, t: f64) -> (Vec2d, Vec2d) {
    let mut work = *control;
    for count in (4..=work.len()).rev() {
        casteljau(&mut work, count, t);
    }
    let degree = (work.len() - 1) as f64;
    (
        mul(degree, add(mul(1. - t, sub(work[1], work[0])), mul(t, sub(work[2], work[1])))),
        mul(degree * (degree - 1.), add(sub(work[2], mul(2., work[1])), work[0])),
    )
}

/// FillCornerSmoothing.cpp:58-65
fn bezier_point(control: &ControlPoints, t: f64) -> Vec2d {
    let mut work = *control;
    for count in (2..=work.len()).rev() {
        casteljau(&mut work, count, t);
    }
    work[0]
}

/// FillCornerSmoothing.cpp:67-73 `struct UnitCorner`. A rounded corner of unit reach: its vertices in the (incoming,
/// outgoing) basis of the corner, relative to it, and how far they stray from the curve.
struct UnitCorner {
    vertices: Vec<Vec2d>,
    deviation: f64,
}

/// FillCornerSmoothing.cpp:75-82 `struct CornerShapes`. The corner shapes built on a thread. They depend on the turn and the
/// vertex count only, so all the smoothers of the thread share them.
#[derive(Default)]
struct CornerShapes {
    corners: HashMap<(u64, usize), Rc<UnitCorner>>,
    peak_curvatures: HashMap<u64, f64>,
}

thread_local! {
    static CORNER_SHAPES: RefCell<CornerShapes> = RefCell::default();
}

/// FillCornerSmoothing.cpp:84-105. The peak curvature of the corner curve times its reach, which depends on the turn only.
fn peak_curvature_by_reach(cosine: f64) -> f64 {
    CORNER_SHAPES.with_borrow_mut(|shapes| {
        let cache = &mut shapes.peak_curvatures;
        if let Some(peak) = cache.get(&cosine.to_bits()) {
            return *peak;
        }

        let turn = cosine.clamp(-1., 1.).acos();
        let control = bezier_control_points(1., [cosine, turn.sin()]);
        const SAMPLES: usize = 256;
        let mut peak = 0f64;
        for i in 0..=SAMPLES {
            let (first, second) = bezier_derivatives(&control, i as f64 / SAMPLES as f64);
            let speed = norm(first);
            if speed > EPSILON {
                peak = peak.max(cross2(first, second).abs() / (speed * speed * speed));
            }
        }
        if cache.len() >= MAX_CACHED_CORNERS {
            cache.clear();
        }
        cache.insert(cosine.to_bits(), peak);
        peak
    })
}

/// FillCornerSmoothing.cpp:107-158. The polygon of `count` vertices of the corner of unit reach, and how far it strays from
/// the curve.
fn tangent_polygon(cosine: f64, count: usize) -> UnitCorner {
    let turn = cosine.clamp(-1., 1.).acos();
    let sine = turn.sin();
    let outgoing = [cosine, sine];

    // The lines tangent to the curve at equal steps of direction, both legs included, and halfway between them.
    // Each vertex of the rounded corner is where two consecutive steps cross, so each turns by the same step.
    let mut tangents: Vec<(Vec2d, Vec2d)> = Vec::with_capacity(2 * count + 1);
    tangents.push(([-1., 0.], [1., 0.]));
    let control = bezier_control_points(1., outgoing);
    let mut from = 0.;
    for i in 1..2 * count {
        // The direction of the tangent grows monotonically along the curve, so Newton steps on it converge
        // within the bracket of the parameter; a step leaving the bracket is replaced by a bisection.
        let angle = 0.5 * turn * i as f64 / count as f64;
        let (mut low, mut high) = (from, 1.);
        let mut t = 0.5 * (low + high);
        let mut iteration = 0;
        while iteration < 64 && high - low > 1e-15 {
            let (first, second) = bezier_derivatives(&control, t);
            let error = first[1].atan2(first[0]) - angle;
            if error.abs() < 1e-14 {
                break;
            }
            if error < 0. {
                low = t;
            } else {
                high = t;
            }
            let rate = cross2(first, second) / dot(first, first);
            let next = if rate > 0. { t - error / rate } else { low };
            t = if next > low && next < high { next } else { 0.5 * (low + high) };
            iteration += 1;
        }
        from = low;
        let first = bezier_derivatives(&control, t).0;
        let squared_norm = dot(first, first);
        let direction = if squared_norm > 0. { div(first, squared_norm.sqrt()) } else { first };
        tangents.push((bezier_point(&control, t), direction));
    }
    tangents.push((outgoing, outgoing));

    let mut vertices = Vec::with_capacity(count);
    let mut deviation = 0f64;
    for i in 0..count {
        let (point, direction) = tangents[2 * i];
        let (next_point, next_direction) = tangents[2 * i + 2];
        let vertex = add(point, mul(cross2(sub(next_point, point), next_direction) / cross2(direction, next_direction), direction));
        // The curve passes closest to the vertex about where it heads halfway between the two tangents.
        deviation = deviation.max(norm(sub(vertex, tangents[2 * i + 1].0)));
        // In the (incoming, outgoing) basis, which is not orthonormal for turns other than a right angle.
        let along_outgoing = vertex[1] / sine;
        vertices.push([(-along_outgoing).mul_add(cosine, vertex[0]), along_outgoing]);
    }
    UnitCorner { vertices, deviation }
}

/// FillCornerSmoothing.cpp:160-172
fn unit_corner(cosine: f64, count: usize) -> Rc<UnitCorner> {
    let key = (cosine.to_bits(), count);
    CORNER_SHAPES.with_borrow_mut(|shapes| {
        let cache = &mut shapes.corners;
        if let Some(corner) = cache.get(&key) {
            return corner.clone();
        }
        if cache.len() >= MAX_CACHED_CORNERS {
            cache.clear();
        }
        let corner = Rc::new(tangent_polygon(cosine, count));
        cache.insert(key, corner.clone());
        corner
    })
}

/// FillCornerSmoothing.hpp:41-127 `class CornerSmoother`. Replaces the sharp vertices of an infill path with curves joining
/// the adjoining straight legs, so the toolhead does not have to slow down to a stop in every corner. A curve is printed as
/// the polygon of its tangents taken at equal steps of direction, so every vertex of a rounded corner turns by the same
/// angle. Points are pushed one by one, and every point of the smoothed path is handed over to the emit callback.
pub struct CornerSmoother<'a> {
    smoothing: CornerSmoothing,
    /// Fraction of the shorter adjoining leg consumed on each side of a corner. Half of a leg is the
    /// maximum, otherwise the curves of two adjacent corners would overlap.
    corner_distance_ratio: f64,
    max_corner_distance: f64,
    corner_filter: Option<CornerFilter<'a>>,
    /// The corners seen last, kept free of vertices that merely split a straight leg. The middle one
    /// is rounded once the third arrives, which is what makes its outgoing leg final.
    window: [Vec2d; 3],
    /// How many of them are filled in.
    held: usize,
}

impl<'a> CornerSmoother<'a> {
    /// `max_corner_distance` caps how far a curve may reach along a leg, in the units of the pushed points; it
    /// bounds how far a rounded corner moves away from the original path, which matters where the legs are
    /// much longer than the spacing of the pattern. Zero leaves the reach uncapped.
    pub fn new(smoothing: CornerSmoothing, max_corner_distance: f64, corner_filter: Option<CornerFilter<'a>>) -> Self {
        Self {
            smoothing,
            corner_distance_ratio: 0.5 * sanitize_smooth_factor(smoothing.factor),
            max_corner_distance,
            corner_filter,
            window: [[0.; 2]; 3],
            held: 0,
        }
    }

    pub fn enabled(&self) -> bool {
        self.corner_distance_ratio > 0.
    }

    pub fn push(&mut self, point: Vec2d, emit: &mut impl FnMut(Vec2d)) {
        if self.held == 0 {
            // The first point of a path is an end, not a corner, and stays where it is.
            emit(point);
            self.window[0] = point;
            self.held = 1;
            return;
        }
        if self.held > 1 && Self::is_on_straight_run(self.window[self.held - 2], self.window[self.held - 1], point) {
            // The newest vertex only splits a straight leg, so the leg runs on to this point instead.
            self.window[self.held - 1] = point;
            return;
        }
        if self.held < 3 {
            self.window[self.held] = point;
            self.held += 1;
            return;
        }
        // Both legs of the middle vertex are complete now, so its curve can no longer grow.
        self.emit_corner(emit);
        self.window = [self.window[1], self.window[2], point];
    }

    /// Emits the last point of the path and prepares the smoother for a new one.
    pub fn flush(&mut self, emit: &mut impl FnMut(Vec2d)) {
        if self.held > 2 {
            self.emit_corner(emit);
        }
        if self.held > 1 {
            emit(self.window[self.held - 1]);
        }
        self.held = 0;
    }

    fn emit_corner(&self, emit: &mut impl FnMut(Vec2d)) {
        let [previous, corner, next] = self.window;
        self.round_corner(previous, corner, next, emit);
    }

    /// FillCornerSmoothing.cpp:174-194. The vertices of the rounded corner of unit reach in the (incoming, outgoing) basis of
    /// the corner, relative to it, or none if the sharp corner keeps within the tolerance.
    fn corner_vertices(&self, reach: f64, cosine: f64) -> Option<Rc<UnitCorner>> {
        let tolerance = if self.smoothing.tolerance > 0. && self.smoothing.tolerance.is_finite() { self.smoothing.tolerance } else { EPSILON };
        let turn = cosine.clamp(-1., 1.).acos();
        let curvature = peak_curvature_by_reach(cosine) / reach;
        // Simplifying the path to the tolerance drops a vertex standing out of the chord of its neighbours by less,
        // which the sharpest vertex of the curve does at finer steps than this.
        let most = (MAX_CORNER_VERTICES as f64).min(turn / (2. * curvature * tolerance).sqrt()) as usize;
        // The count an arc of the peak curvature takes; the flatter parts of the curve may need more.
        let mut count = most.min((turn / (8. * curvature * tolerance).sqrt() - EPSILON).ceil() as usize);
        if count < 2 {
            return None;
        }
        loop {
            let corner = unit_corner(cosine, count);
            let deviation = reach * corner.deviation;
            if deviation <= tolerance || count >= most {
                return Some(corner);
            }
            // The deviation falls about with the square of the count.
            count = most.min((count + 1).max((count as f64 * (deviation / tolerance).sqrt()).ceil() as usize));
        }
    }

    /// FillCornerSmoothing.cpp:196-210. Tells a vertex that only continues a straight leg (or repeats its predecessor) from a
    /// corner. A path doubling back on itself is not one, that vertex is a hairpin and stays where it is.
    fn is_on_straight_run(previous: Vec2d, vertex: Vec2d, next: Vec2d) -> bool {
        let incoming_leg = sub(vertex, previous);
        let outgoing_leg = sub(next, vertex);
        let incoming_length = norm(incoming_leg);
        let outgoing_length = norm(outgoing_leg);
        // A vertex repeating one of its neighbours carries no direction of its own.
        if incoming_length < EPSILON || outgoing_length < EPSILON {
            return true;
        }

        let incoming = div(incoming_leg, incoming_length);
        let outgoing = div(outgoing_leg, outgoing_length);
        dot(incoming, outgoing) > 0. && cross2(incoming, outgoing).abs() < EPSILON
    }

    /// FillCornerSmoothing.cpp:212-250. Emits the points replacing the corner vertex.
    fn round_corner(&self, previous: Vec2d, corner: Vec2d, next: Vec2d, emit: &mut impl FnMut(Vec2d)) {
        let incoming_leg = sub(corner, previous);
        let outgoing_leg = sub(next, corner);
        let incoming_length = norm(incoming_leg);
        let outgoing_length = norm(outgoing_leg);
        if incoming_length < EPSILON || outgoing_length < EPSILON {
            emit(corner);
            return;
        }

        let incoming = div(incoming_leg, incoming_length);
        let outgoing = div(outgoing_leg, outgoing_length);
        let cross = cross2(incoming, outgoing);
        // Snapped, so that the corners of one turn share the cached shapes whatever rounding their legs carry.
        let cosine = (dot(incoming, outgoing) * 1e12).round() * 1e-12;
        // A collinear vertex is no corner at all, and a hairpin cannot be rounded, see above.
        if cross.abs() < EPSILON || cosine < MIN_SMOOTHED_TURN_COSINE {
            emit(corner);
            return;
        }

        // Consuming at most half of the shorter leg keeps the curves of two adjacent corners apart.
        let mut reach = self.corner_distance_ratio * incoming_length.min(outgoing_length);
        if self.max_corner_distance > 0. {
            reach = reach.min(self.max_corner_distance);
        }

        let vertices = self.corner_vertices(reach, cosine).filter(|_| {
            self.corner_filter.as_ref().is_none_or(|filter| filter(sub(corner, mul(reach, incoming)), add(corner, mul(reach, outgoing))))
        });
        match vertices {
            None => emit(corner),
            Some(unit) => {
                for vertex in &unit.vertices {
                    emit(add(corner, mul(reach, add(mul(vertex[0], incoming), mul(vertex[1], outgoing)))));
                }
            }
        }
    }
}

fn to_vec2d(point: &Point) -> Vec2d {
    [point.x as f64, point.y as f64]
}

/// FillCornerSmoothing.cpp:252-284. Rounds the corners of a scaled point sequence. A polygon closes implicitly, so all of its
/// vertices are corners; a polyline is an open path that keeps both of its ends, even where they coincide - a path returning
/// to where it started retraces its way back and is not a loop.
fn smooth_corners(points: &Points, polygon: bool, smoother: &mut CornerSmoother) -> Points {
    // A polygon has no free ends, so its first vertex is a corner like any other. Rounding it takes
    // feeding the smoother the last vertex first, whose own output point is then dropped again.
    let mut skip = usize::from(polygon);

    let mut smoothed = Points::with_capacity(2 * points.len());
    let mut emit = |point: Vec2d| {
        if skip > 0 {
            skip -= 1;
            return;
        }
        smoothed.push(Point::new((point[0] + 0.5).floor() as i64, (point[1] + 0.5).floor() as i64));
    };

    if polygon {
        smoother.push(to_vec2d(&points[points.len() - 1]), &mut emit);
    }
    for point in points {
        smoother.push(to_vec2d(point), &mut emit);
    }
    if polygon {
        // Wrap the first vertex around, so that the last one is a corner as well.
        smoother.push(to_vec2d(&points[0]), &mut emit);
    }
    smoother.flush(&mut emit);

    if polygon {
        // The flushed point is the wrapped first vertex, which a polygon does not store.
        smoothed.pop();
    }
    smoothed
}

/// FillCornerSmoothing.cpp:286-289. The tolerance of rounded corners for a G-code resolution, both in mm: the resolution,
/// down to 5 microns.
pub fn corner_smoothing_tolerance(resolution: f64) -> f64 {
    MIN_CORNER_TOLERANCE.max(resolution)
}

/// FillCornerSmoothing.cpp:291-301. Rounds the corners of an already scaled path in place. Both ends of a polyline are kept
/// where they are, even when they coincide.
pub fn smooth_polyline_corners(polyline: &mut Polyline, smoothing: CornerSmoothing, max_corner_distance: f64, corner_filter: Option<CornerFilter>) {
    let mut smoother = CornerSmoother::new(smoothing, max_corner_distance, corner_filter);
    if !smoother.enabled() || polyline.points.len() < 3 {
        return;
    }

    polyline.points = smooth_corners(&polyline.points, false, &mut smoother);
    // Rounding back to the integer grid may collapse neighbouring vertices of a corner.
    remove_duplicate_points(&mut polyline.points);
}

/// FillCornerSmoothing.cpp:303-310
pub fn smooth_polylines_corners(polylines: &mut [Polyline], smoothing: CornerSmoothing, max_corner_distance: f64) {
    if sanitize_smooth_factor(smoothing.factor) == 0. {
        return;
    }
    for polyline in polylines {
        smooth_polyline_corners(polyline, smoothing, max_corner_distance, None);
    }
}

/// FillCornerSmoothing.cpp:312-329. Polygons close implicitly, so every one of their vertices is a corner.
pub fn smooth_polygons_corners(polygons: &mut [Polygon], smoothing: CornerSmoothing, max_corner_distance: f64, corner_filter: Option<CornerFilter>) {
    let mut smoother = CornerSmoother::new(smoothing, max_corner_distance, corner_filter);
    if !smoother.enabled() {
        return;
    }

    for polygon in polygons {
        if polygon.points.len() < 3 {
            continue;
        }
        polygon.points = smooth_corners(&polygon.points, true, &mut smoother);
        remove_duplicate_points(&mut polygon.points);
        // The vertices of the first and of the last corner may meet on the leg they share. A polygon closes
        // implicitly, so it must not repeat its first vertex at the end.
        if polygon.points.len() > 1 && polygon.points[0] == polygon.points[polygon.points.len() - 1] {
            polygon.points.pop();
        }
    }
}
