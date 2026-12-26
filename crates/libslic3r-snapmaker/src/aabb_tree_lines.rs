//! `AABBTreeLines.hpp` for unscaled lines: `AABBTreeLines::LinesDistancer<Linef>`.
//!
//! The shared `libslic3r::aabb_tree_lines::LinesDistancer` is the class for `Line`; the tree is the same.

use libslic3r::aabb_tree_lines::tree2d;
use libslic3r::geometry::{Line, Point, Vec2d};
use libslic3r::libslic3r::EPSILON;

/// Line.hpp `class Linef`
#[derive(Clone, Copy, Debug)]
pub struct Linef {
    pub a: Vec2d,
    pub b: Vec2d,
}

struct InputType {
    idx: usize,
    bbox: tree2d::BoundingBox,
    centroid: [f64; 2],
}

impl tree2d::SourceNode for InputType {
    fn idx(&self) -> usize {
        self.idx
    }
    fn centroid(&self) -> [f64; 2] {
        self.centroid
    }
    fn bbox(&self) -> tree2d::BoundingBox {
        self.bbox
    }
}

fn line_bounding_box(line: &Linef) -> tree2d::BoundingBox {
    let mut bbox = tree2d::BoundingBox::from_point([line.a.x, line.a.y]);
    bbox.extend_point([line.b.x, line.b.y]);
    bbox
}

/// Line.hpp:43-69 `line_alg::distance_to_squared` without the closest point.
fn distance_to_squared(line: &Linef, point: Vec2d) -> f64 {
    let v = Vec2d::new(line.b.x - line.a.x, line.b.y - line.a.y);
    let va = Vec2d::new(point.x - line.a.x, point.y - line.a.y);
    let l2 = v.x * v.x + v.y * v.y;
    if l2 == 0.0 {
        return va.x * va.x + va.y * va.y;
    }
    let t = (va.x * v.x + va.y * v.y) / l2;
    if t <= 0.0 {
        va.x * va.x + va.y * va.y
    } else if t >= 1.0 {
        let d = Vec2d::new(point.x - line.b.x, point.y - line.b.y);
        d.x * d.x + d.y * d.y
    } else {
        let d = Vec2d::new(t * v.x - va.x, t * v.y - va.y);
        d.x * d.x + d.y * d.y
    }
}

/// Line.hpp:82-86 `line_alg::distance_to`
pub fn distance_to_segment(line: &Linef, point: Vec2d) -> f64 {
    distance_to_squared(line, point).sqrt()
}

/// Line.hpp:123-148 `line_alg::intersection`: the point and its place on the first line, from 0 to 1.
fn intersection(l1: &Linef, l2: &Linef) -> Option<(Vec2d, f64)> {
    let v1 = Vec2d::new(l1.b.x - l1.a.x, l1.b.y - l1.a.y);
    let v2 = Vec2d::new(l2.b.x - l2.a.x, l2.b.y - l2.a.y);
    // Point.hpp `cross2`, whose first product is fused into the difference
    let cross2 = |a: Vec2d, b: Vec2d| a.x.mul_add(b.y, -(a.y * b.x));
    let denom = cross2(v1, v2);
    if denom.abs() < EPSILON {
        return None;
    }
    let v12 = Vec2d::new(l1.a.x - l2.a.x, l1.a.y - l2.a.y);
    let nume_a = cross2(v2, v12);
    let nume_b = cross2(v1, v12);
    let t1 = nume_a / denom;
    let t2 = nume_b / denom;
    // Get the intersection point.
    ((0.0..=1.0).contains(&t1) && (0.0..=1.0).contains(&t2)).then(|| (Vec2d::new(l1.a.x + t1 * v1.x, l1.a.y + t1 * v1.y), t1))
}

/// AABBTreeLines.hpp:299-363 `class LinesDistancer`
pub struct LinesDistancer {
    lines: Vec<Linef>,
    tree: tree2d::Tree,
}

impl Default for LinesDistancer {
    fn default() -> Self {
        LinesDistancer { lines: Vec::new(), tree: tree2d::Tree::new() }
    }
}

impl LinesDistancer {
    pub fn new(lines: Vec<Linef>) -> Self {
        // AABBTreeLines.hpp:170-203 `build_aabb_tree_over_indexed_lines`
        let input: Vec<InputType> = lines
            .iter()
            .enumerate()
            .map(|(idx, line)| InputType {
                idx,
                bbox: line_bounding_box(line),
                centroid: [(line.a.x + line.b.x) * 0.5, (line.a.y + line.b.y) * 0.5],
            })
            .collect();
        let mut tree = tree2d::Tree::new();
        tree.build(input);
        LinesDistancer { lines, tree }
    }

    /// AABBTreeLines.hpp:239-267 `point_outside_closed_contours`: 1 true, -1 false, 0 cannot determine
    pub fn outside(&self, point: Vec2d) -> i32 {
        if self.tree.empty() {
            return 1;
        }
        let point = [point.x, point.y];
        // this should not happen with closed contours. lets check it in Y direction
        [0, 1].into_iter().find_map(|coordinate| {
            let (above, below) = self.ray_hit_count(0, point, coordinate).unwrap_or((-1, -1));
            match (above < 0 || below < 0, above % 2 == 1, below % 2 == 1) {
                (true, _, _) => Some(0),
                (_, true, true) => Some(-1),
                (_, false, false) => Some(1),
                _ => None,
            }
        }).unwrap_or(0)
    }

    /// AABBTreeLines.hpp:40-119 `detail::coordinate_aligned_ray_hit_count`; `None` when the origin is on a line.
    fn ray_hit_count(&self, node_idx: usize, origin: [f64; 2], coordinate: usize) -> Option<(i32, i32)> {
        let other = (coordinate + 1) % 2;
        let node = self.tree.node(node_idx);
        if node.is_leaf() {
            let line = &self.lines[node.idx];
            let (a, b) = ([line.a.x, line.a.y], [line.b.x, line.b.y]);
            if origin[other] < a[other].min(b[other]) || origin[other] >= a[other].max(b[other]) {
                return Some((0, 0));
            }
            let line_max = a[coordinate].max(b[coordinate]);
            let line_min = a[coordinate].min(b[coordinate]);
            if origin[coordinate] > line_max {
                return Some((1, 0));
            }
            if origin[coordinate] < line_min {
                return Some((0, 1));
            }
            // find intersection of ray with line
            let distance_oc = b[other] - a[other];
            let t = (origin[other] - a[other]) / distance_oc;
            let val_c = t.mul_add(b[coordinate] - a[coordinate], a[coordinate]);
            if origin[coordinate] > val_c {
                Some((1, 0))
            } else if origin[coordinate] < val_c {
                Some((0, 1))
            } else {
                // ray origin is on boundary
                None
            }
        } else {
            let mut hits = (0, 0);
            for child_idx in [node_idx * 2 + 1, node_idx * 2 + 2] {
                let bbox = &self.tree.node(child_idx).bbox;
                if bbox.min[other] <= origin[other] && bbox.max[other] >= origin[other] {
                    let (above, below) = self.ray_hit_count(child_idx, origin, coordinate)?;
                    hits.0 += above;
                    hits.1 += below;
                }
            }
            Some(hits)
        }
    }

    /// AABBTreeIndirect.hpp:551-632 `detail::squared_distance_to_indexed_primitives_recursive`, the distance alone.
    fn squared_distance(&self, node_idx: usize, origin: Vec2d, mut up_sqr_d: f64) -> f64 {
        let node = self.tree.node(node_idx);
        if node.is_leaf() {
            let sqr_dist = distance_to_squared(&self.lines[node.idx], origin);
            return if sqr_dist < up_sqr_d { sqr_dist } else { up_sqr_d };
        }
        let point = [origin.x, origin.y];
        let children = [node_idx * 2 + 1, node_idx * 2 + 2];
        let mut looked = [false; 2];
        // must look left or right if in box
        for side in 0..2 {
            if self.tree.node(children[side]).bbox.contains(point) {
                up_sqr_d = self.squared_distance(children[side], origin, up_sqr_d);
                looked[side] = true;
            }
        }
        // if haven't looked left and could be less than current min, then look
        let exterior = children.map(|child| self.tree.node(child).bbox.squared_exterior_distance(point));
        let order = if exterior[0] < exterior[1] { [0, 1] } else { [1, 0] };
        for side in order {
            if !looked[side] && exterior[side] < up_sqr_d {
                up_sqr_d = self.squared_distance(children[side], origin, up_sqr_d);
            }
        }
        up_sqr_d
    }

    /// AABBTreeLines.hpp:322-342 `distance_from_lines_extra`, the distance alone; negative sign means inside
    pub fn distance_from_lines<const SIGNED_DISTANCE: bool>(&self, point: Vec2d) -> f64 {
        if self.tree.empty() {
            return f64::INFINITY;
        }
        let mut distance = self.squared_distance(0, point, f64::INFINITY).sqrt();
        if SIGNED_DISTANCE {
            distance *= self.outside(point) as f64;
        }
        distance
    }

    /// The square of the distance to the nearest line, nothing without lines.
    pub fn squared_distance_from_lines(&self, point: Vec2d) -> Option<f64> {
        (!self.tree.empty()).then(|| self.squared_distance(0, point, f64::INFINITY))
    }

    /// AABBTreeLines.hpp:361-364 `all_lines_in_radius`
    pub fn all_lines_in_radius(&self, point: Vec2d, radius: f64) -> Vec<usize> {
        let mut found_lines = Vec::new();
        if !self.tree.empty() {
            self.lines_within_distance_squared(0, point, radius * radius, &mut found_lines);
        }
        found_lines
    }

    /// AABBTreeIndirect.hpp `detail::indexed_primitives_within_distance_squared_recurisve`
    fn lines_within_distance_squared(&self, node_idx: usize, origin: Vec2d, squared_distance_limit: f64, found: &mut Vec<usize>) {
        let node = self.tree.node(node_idx);
        if node.is_leaf() {
            if distance_to_squared(&self.lines[node.idx], origin) < squared_distance_limit {
                found.push(node.idx);
            }
            return;
        }
        for child in [node_idx * 2 + 1, node_idx * 2 + 2] {
            if self.tree.node(child).bbox.squared_exterior_distance([origin.x, origin.y]) < squared_distance_limit {
                self.lines_within_distance_squared(child, origin, squared_distance_limit, found);
            }
        }
    }

    /// AABBTreeLines.hpp:269-297 `get_intersections_with_line<false>`: the intersection points and their places on the line.
    pub fn intersections_with_line_at(&self, line: &Linef) -> Vec<(Vec2d, f64)> {
        let mut intersections = Vec::new();
        if !self.tree.empty() {
            self.intersections_recursive(0, line, &line_bounding_box(line), &mut intersections);
        }
        intersections
    }

    /// AABBTreeLines.hpp:269-297 `get_intersections_with_line<true>`: the intersection points from `line.a` on.
    pub fn sorted_intersections_with_line(&self, line: &Linef) -> Vec<Vec2d> {
        let mut intersections: Vec<Vec2d> = self.intersections_with_line_at(line).into_iter().map(|(point, _)| point).collect();
        let squared_distance = |p: &Vec2d| {
            let d = Vec2d::new(p.x - line.a.x, p.y - line.a.y);
            d.x * d.x + d.y * d.y
        };
        intersections.sort_by(|left, right| squared_distance(left).total_cmp(&squared_distance(right)));
        intersections
    }

    /// AABBTreeLines.hpp:121-161 `detail::get_intersections_with_line`
    fn intersections_recursive(&self, node_idx: usize, line: &Linef, line_bb: &tree2d::BoundingBox, out: &mut Vec<(Vec2d, f64)>) {
        let node = self.tree.node(node_idx);
        if node.is_leaf() {
            out.extend(intersection(line, &self.lines[node.idx]));
            return;
        }
        for child_idx in [node_idx * 2 + 1, node_idx * 2 + 2] {
            if self.tree.node(child_idx).bbox.intersects(line_bb) {
                self.intersections_recursive(child_idx, line, line_bb, out);
            }
        }
    }
}

/// A `Vec2f`.
pub type Vec2f = [f32; 2];

/// A line in single precision, the scalar of SupportSpotsGenerator.cpp's `ExtrusionLine`.
#[derive(Clone, Copy, Debug)]
pub struct Linef32 {
    pub a: Vec2f,
    pub b: Vec2f,
}

struct InputType32(InputType);

impl tree2d::SourceNode for InputType32 {
    fn idx(&self) -> usize {
        self.0.idx
    }
    fn centroid(&self) -> [f64; 2] {
        self.0.centroid
    }
    fn bbox(&self) -> tree2d::BoundingBox {
        self.0.bbox
    }
    fn diagonal(bbox: &tree2d::BoundingBox) -> [f64; 2] {
        bbox.size().map(|size| size as f32 as f64)
    }
}

/// Line.hpp:43-69 `line_alg::distance_to_squared` of a line in single precision.
fn distance_to_squared_f32(line: &Linef32, point: Vec2f) -> f64 {
    let sub = |a: Vec2f, b: Vec2f| Vec2d::new((a[0] - b[0]) as f64, (a[1] - b[1]) as f64);
    let v = sub(line.b, line.a);
    let va = sub(point, line.a);
    let l2 = v.x * v.x + v.y * v.y;
    if l2 == 0.0 {
        return va.x * va.x + va.y * va.y;
    }
    let t = (va.x * v.x + va.y * v.y) / l2;
    if t <= 0.0 {
        va.x * va.x + va.y * va.y
    } else if t >= 1.0 {
        let d = sub(point, line.b);
        d.x * d.x + d.y * d.y
    } else {
        let d = Vec2d::new(t * v.x - va.x, t * v.y - va.y);
        d.x * d.x + d.y * d.y
    }
}

/// Line.hpp:123-148 `line_alg::intersection` in single precision
fn intersection_f32(l1: &Linef32, l2: &Linef32) -> Option<Vec2f> {
    let sub = |a: Vec2f, b: Vec2f| [a[0] - b[0], a[1] - b[1]];
    let cross2 = |a: Vec2f, b: Vec2f| a[0].mul_add(b[1], -(a[1] * b[0]));
    let v1 = sub(l1.b, l1.a);
    let v2 = sub(l2.b, l2.a);
    let denom = cross2(v1, v2);
    if (denom.abs() as f64) < EPSILON {
        return None;
    }
    let v12 = sub(l1.a, l2.a);
    let t1 = cross2(v2, v12) / denom;
    let t2 = cross2(v1, v12) / denom;
    ((0.0..=1.0).contains(&t1) && (0.0..=1.0).contains(&t2)).then(|| [l1.a[0] + t1 * v1[0], l1.a[1] + t1 * v1[1]])
}

fn line_bounding_box_f32(line: &Linef32) -> tree2d::BoundingBox {
    let mut bbox = tree2d::BoundingBox::from_point(line.a.map(f64::from));
    bbox.extend_point(line.b.map(f64::from));
    bbox
}

/// AABBTreeLines.hpp:299-363 `class LinesDistancer` over lines in single precision, which also computes in it.
pub struct LinesDistancer32 {
    lines: Vec<Linef32>,
    tree: tree2d::Tree,
}

impl LinesDistancer32 {
    pub fn new(lines: Vec<Linef32>) -> Self {
        let input = lines
            .iter()
            .enumerate()
            .map(|(idx, line)| {
                let centroid = [0, 1].map(|k| ((line.a[k] + line.b[k]) * 0.5) as f64);
                InputType32(InputType { idx, bbox: line_bounding_box_f32(line), centroid })
            })
            .collect();
        let mut tree = tree2d::Tree::new();
        tree.build(input);
        LinesDistancer32 { lines, tree }
    }

    /// Eigen's `AlignedBox::squaredExteriorDistance`
    fn squared_exterior_distance(bbox: &tree2d::BoundingBox, point: Vec2f) -> f32 {
        let mut dist2 = 0.0_f32;
        for k in 0..2 {
            let (min, max) = (bbox.min[k] as f32, bbox.max[k] as f32);
            let aux = if min > point[k] {
                min - point[k]
            } else if point[k] > max {
                point[k] - max
            } else {
                continue;
            };
            dist2 = aux.mul_add(aux, dist2);
        }
        dist2
    }

    /// AABBTreeIndirect.hpp:551-632 `detail::squared_distance_to_indexed_primitives_recursive`: `nearest` has the smallest
    /// squared distance and its line, as far as they are known.
    fn nearest_line(&self, node_idx: usize, origin: Vec2f, nearest: &mut (f32, usize)) {
        let node = self.tree.node(node_idx);
        if node.is_leaf() {
            let sqr_dist = distance_to_squared_f32(&self.lines[node.idx], origin) as f32;
            if sqr_dist < nearest.0 {
                *nearest = (sqr_dist, node.idx);
            }
            return;
        }
        let children = [node_idx * 2 + 1, node_idx * 2 + 2];
        let mut looked = [false; 2];
        for side in 0..2 {
            if self.tree.node(children[side]).bbox.contains(origin.map(f64::from)) {
                self.nearest_line(children[side], origin, nearest);
                looked[side] = true;
            }
        }
        let exterior = children.map(|child| Self::squared_exterior_distance(&self.tree.node(child).bbox, origin));
        let order = if exterior[0] < exterior[1] { [0, 1] } else { [1, 0] };
        for side in order {
            if !looked[side] && exterior[side] < nearest.0 {
                self.nearest_line(children[side], origin, nearest);
            }
        }
    }

    /// AABBTreeLines.hpp:322-342 `distance_from_lines_extra<false>`: the distance and the nearest line. Without lines the
    /// distance is infinite and there is no line.
    pub fn distance_from_lines_extra(&self, point: Vec2f) -> (f32, Option<usize>) {
        if self.tree.empty() {
            return (f32::INFINITY, None);
        }
        let mut nearest = (f32::INFINITY, usize::MAX);
        self.nearest_line(0, point, &mut nearest);
        (nearest.0.sqrt(), (nearest.1 != usize::MAX).then_some(nearest.1))
    }

    /// AABBTreeLines.hpp:269-297 `get_intersections_with_line<true>`: the intersection points from `line.a` on.
    pub fn sorted_intersections_with_line(&self, line: &Linef32) -> Vec<Vec2f> {
        if self.tree.empty() {
            return Vec::new();
        }
        let mut intersections = Vec::new();
        self.intersections_recursive(0, line, &line_bounding_box_f32(line), &mut intersections);
        let squared_distance = |p: &Vec2f| {
            let d = [p[0] - line.a[0], p[1] - line.a[1]];
            d[0] * d[0] + d[1] * d[1]
        };
        intersections.sort_by(|left, right| squared_distance(left).total_cmp(&squared_distance(right)));
        intersections
    }

    /// AABBTreeLines.hpp:121-161 `detail::get_intersections_with_line`
    fn intersections_recursive(&self, node_idx: usize, line: &Linef32, line_bb: &tree2d::BoundingBox, out: &mut Vec<Vec2f>) {
        let node = self.tree.node(node_idx);
        if node.is_leaf() {
            out.extend(intersection_f32(line, &self.lines[node.idx]));
            return;
        }
        for child_idx in [node_idx * 2 + 1, node_idx * 2 + 2] {
            if self.tree.node(child_idx).bbox.intersects(line_bb) {
                self.intersections_recursive(child_idx, line, line_bb, out);
            }
        }
    }
}

/// Line.hpp:43-87 `line_alg::distance_to(const CurledLine &, const Point &)`
pub fn distance_to(line: &Line, point: Point) -> f64 {
    let f = |p: Point, q: Point| Vec2d::new((p.x - q.x) as f64, (p.y - q.y) as f64);
    distance_to_squared(&Linef { a: Vec2d::new(0.0, 0.0), b: f(line.b, line.a) }, f(point, line.a)).sqrt()
}
