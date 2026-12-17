//! `AABBTreeLines.hpp` for unscaled lines: `AABBTreeLines::LinesDistancer<Linef>`.
//!
//! The shared `libslic3r::aabb_tree_lines::LinesDistancer` is the class for `Line`; the tree is the same.

use libslic3r::aabb_tree_lines::tree2d;
use libslic3r::geometry::Vec2d;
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

/// Line.hpp:123-148 `line_alg::intersection`
fn intersection(l1: &Linef, l2: &Linef) -> Option<Vec2d> {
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
    ((0.0..=1.0).contains(&t1) && (0.0..=1.0).contains(&t2)).then(|| Vec2d::new(l1.a.x + t1 * v1.x, l1.a.y + t1 * v1.y))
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

    /// AABBTreeLines.hpp:269-297 `get_intersections_with_line<true>`: the intersection points from `line.a` on.
    pub fn sorted_intersections_with_line(&self, line: &Linef) -> Vec<Vec2d> {
        if self.tree.empty() {
            return Vec::new();
        }
        let mut intersections = Vec::new();
        self.intersections_recursive(0, line, &line_bounding_box(line), &mut intersections);
        let squared_distance = |p: &Vec2d| {
            let d = Vec2d::new(p.x - line.a.x, p.y - line.a.y);
            d.x * d.x + d.y * d.y
        };
        intersections.sort_by(|left, right| squared_distance(left).total_cmp(&squared_distance(right)));
        intersections
    }

    /// AABBTreeLines.hpp:121-161 `detail::get_intersections_with_line`
    fn intersections_recursive(&self, node_idx: usize, line: &Linef, line_bb: &tree2d::BoundingBox, out: &mut Vec<Vec2d>) {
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
