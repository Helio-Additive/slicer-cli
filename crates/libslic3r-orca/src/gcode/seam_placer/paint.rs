//! SeamPlacer.cpp: the painted parts of `GlobalModelInfo` and the exact ends of the paint on a loop.

use libslic3r::aabb_tree_indirect::{self as aabb, TreeF};
use libslic3r::gcode::seam_placer::{Vec2d, Vec3d, Vec3f, Vec3i};
use libslic3r::geometry::{BoundingBox3F, Point3F};
use libslic3r::print_object::PrintObject;
use libslic3r::triangle_mesh::indexed_triangle_set as MeshSet;
use std::collections::HashMap;

/// SeamPlacer.cpp:553-554: two loop positions closer than this (1 um) are one point, mm.
pub const ENFORCED_END_TOLERANCE: f64 = 1e-3;

/// SeamPlacer.cpp:546-551 `struct PaintedInterval`: painted range of a loop along its length from its first vertex; `end`
/// exceeds the loop length if the range passes the first vertex.
#[derive(Clone, Copy, Debug)]
pub struct PaintedInterval {
    pub begin: f64,
    pub end: f64,
}

/// SeamPlacer.cpp:324-344 `struct PaintedContour`: a paint boundary uses the same geometry for green preferences and red
/// exclusions.
pub struct PaintedContour {
    edges: Vec<(Vec3d, Vec3d)>,
    inward: Vec<Vec3d>,
    tree: aabb::Tree,
}

/// AABBTreeLines.hpp:180-199 `struct InputType`
struct LineNode {
    idx: usize,
    bbox: BoundingBox3F,
    centroid: Point3F,
}

impl aabb::SourceNode for LineNode {
    fn idx(&self) -> usize {
        self.idx
    }
    fn centroid(&self) -> Point3F {
        self.centroid
    }
    fn bbox(&self) -> BoundingBox3F {
        self.bbox
    }
}

/// `Vec3d::cross`, one contracted expression for each coordinate
fn cross(u: &Vec3d, w: &Vec3d) -> Vec3d {
    Vec3d::new(u.y.mul_add(w.z, -(u.z * w.y)), u.z.mul_add(w.x, -(u.x * w.z)), u.x.mul_add(w.y, -(u.y * w.x)))
}

/// `Vec3d::squaredNorm`
fn squared_norm(v: &Vec3d) -> f64 {
    (v.x * v.x + v.y * v.y) + v.z * v.z
}

impl PaintedContour {
    /// SeamPlacer.cpp:1077-1096 `append_painted_contour()` over the painted triangles of each part, then the tree over the
    /// edges (1171-1172). The triangles have no T-joints (shared vertices): their edges used by one triangle only. Paint
    /// lies to the left of an edge in the triangle's counterclockwise order.
    fn new(parts: &[MeshSet]) -> Self {
        let mut edges = Vec::new();
        let mut inwards = Vec::new();
        for painted in parts {
            let edge_key = |a: i32, b: i32| (a.min(b), a.max(b));
            let mut uses: HashMap<(i32, i32), i32> = HashMap::new();
            for face in &painted.indices {
                let face = [face.x, face.y, face.z];
                for i in 0..3 {
                    *uses.entry(edge_key(face[i], face[(i + 1) % 3])).or_default() += 1;
                }
            }
            for face in &painted.indices {
                let face = [face.x, face.y, face.z];
                let v = face.map(|i| {
                    let p = &painted.vertices[i as usize];
                    Vec3d::new(p.x as f64, p.y as f64, p.z as f64)
                });
                let normal = cross(&(v[1] - v[0]), &(v[2] - v[0]));
                for i in 0..3 {
                    let inward = cross(&normal, &(v[(i + 1) % 3] - v[i]));
                    if uses[&edge_key(face[i], face[(i + 1) % 3])] == 1 && squared_norm(&inward) > 0.0 {
                        edges.push((v[i], v[(i + 1) % 3]));
                        inwards.push(inward / squared_norm(&inward).sqrt());
                    }
                }
            }
        }
        let nodes: Vec<LineNode> = edges
            .iter()
            .enumerate()
            .map(|(idx, (a, b))| LineNode {
                idx,
                bbox: BoundingBox3F::from_points_minmax(Point3F::new(a.x.min(b.x), a.y.min(b.y), a.z.min(b.z)), Point3F::new(a.x.max(b.x), a.y.max(b.y), a.z.max(b.z))),
                centroid: Point3F::new((a.x + b.x) * 0.5, (a.y + b.y) * 0.5, (a.z + b.z) * 0.5),
            })
            .collect();
        let mut tree = aabb::Tree::new();
        tree.build(nodes);
        PaintedContour { edges, inward: inwards, tree }
    }

    /// SeamPlacer.cpp:330-343: where the boundary crosses the height `z` inside the box, with the direction into the paint.
    fn crossings(&self, z: f64, min: &Vec2d, max: &Vec2d) -> Vec<(Vec2d, Vec2d)> {
        let mut result = Vec::new();
        let bbox = BoundingBox3F::from_points_minmax(Point3F::new(min.x, min.y, z), Point3F::new(max.x, max.y, z));
        aabb::traverse(&self.tree, aabb::intersecting(bbox), |node| {
            let (a, b) = &self.edges[node.idx];
            // Half-open in z counts a contour vertex on the plane once.
            if (a.z < z) != (b.z < z) {
                // Line.cpp:133-138 `Linef3::intersect_plane`
                let v = b - a;
                let t = (z - a.z) / v.z;
                result.push((Vec2d::new(v.x.mul_add(t, a.x), v.y.mul_add(t, a.y)), self.inward[node.idx].xy()));
            }
            true
        });
        result
    }
}

/// Triangles and the `Tree<3, float>` over them.
struct Surface {
    vertices: Vec<Vec3f>,
    indices: Vec<Vec3i>,
    tree: TreeF,
}

impl Surface {
    fn new(its: &MeshSet) -> Self {
        let vertices: Vec<Vec3f> = its.vertices.iter().map(|v| Vec3f::new(v.x, v.y, v.z)).collect();
        let indices: Vec<Vec3i> = its.indices.iter().map(|t| Vec3i::new(t.x, t.y, t.z)).collect();
        let tree = aabb::build_aabb_tree_over_indexed_triangle_set_f(&vertices, &indices, 0.0);
        Surface { vertices, indices, tree }
    }

    fn is_empty(&self) -> bool {
        self.indices.is_empty()
    }

    fn any_in_radius(&self, position: &Vec3f, radius: f32) -> bool {
        !self.is_empty() && aabb::is_any_triangle_in_radius_f(&self.vertices, &self.indices, &self.tree, position, radius * radius)
    }
}

/// SeamPlacer.cpp:347-391: the painted parts of `struct GlobalModelInfo`.
pub struct PaintInfo {
    enforcers: Surface,
    blockers: Surface,
    /// Non-green surface proves that missing paint ends do not mean full coverage.
    non_enforcers: Surface,
    /// Contour of the painted enforcer region: edges of one enforcer triangle only, with the unit direction from each edge
    /// into the paint.
    pub enforcer_contour: PaintedContour,
    pub blocker_contour: PaintedContour,
}

impl PaintInfo {
    /// SeamPlacer.cpp:374-381
    pub fn is_enforced(&self, position: &Vec3f, radius: f32) -> bool {
        self.enforcers.any_in_radius(position, radius)
    }

    /// SeamPlacer.cpp:383-390
    pub fn is_blocked(&self, position: &Vec3f, radius: f32) -> bool {
        self.blockers.any_in_radius(position, radius)
    }
}

/// SeamPlacer.cpp:1098-1176 `gather_enforcers_blockers()`: `None` for an object without a painted seam.
pub fn gather_enforcers_blockers(po: &PrintObject) -> Result<Option<PaintInfo>, String> {
    let Some(painting) = &po.seam_painting else {
        return if po.seam_facets.is_some() {
            Err("a painted seam needs a project that is sliced from its model, which this engine does not do yet".to_string())
        } else {
            Ok(None)
        };
    };
    Ok(Some(PaintInfo {
        enforcers: Surface::new(&painting.enforcers),
        blockers: Surface::new(&painting.blockers),
        non_enforcers: Surface::new(&painting.non_enforcers),
        enforcer_contour: PaintedContour::new(&painting.enforcers_strict),
        blocker_contour: PaintedContour::new(&painting.blockers_strict),
    }))
}

/// The bounding box of a loop: `min` and `max` of its points.
fn extents(points: &[Vec2d]) -> (Vec2d, Vec2d) {
    points.iter().fold((points[0], points[0]), |(min, max), p| (min.inf(p), max.sup(p)))
}

/// SeamPlacer.cpp:556-596 `fully_enforced_loop()`: prove complete coverage before sampling candidates; proximity at
/// vertices alone can miss paint gaps.
pub fn fully_enforced_loop(points: &[Vec2d], z: f64, reach: f64, info: &PaintInfo) -> bool {
    if points.len() < 3 || info.enforcers.is_empty() {
        return false;
    }
    if info.non_enforcers.is_empty() {
        return true; // Every relevant model surface is green, so paint adds no seam information.
    }
    if reach <= ENFORCED_END_TOLERANCE {
        return false;
    }
    let (min, max) = extents(points);
    // A conservative box also rejects tiny gaps and a nearby opposite unpainted wall.
    let bbox = aabb::BoundingBox3f {
        min: Vec3f::new((min.x - reach) as f32, (min.y - reach) as f32, (z - reach) as f32),
        max: Vec3f::new((max.x + reach) as f32, (max.y + reach) as f32, (z + reach) as f32),
    };
    let mut non_green_nearby = false;
    aabb::traverse_f(&info.non_enforcers.tree, aabb::intersecting_f(bbox), |_| {
        non_green_nearby = true;
        false // Stop on the first uncertain surface rather than infer a full painted ring.
    });
    if non_green_nearby {
        return false;
    }
    fn covered(info: &PaintInfo, reach: f64, a: &Vec3d, b: &Vec3d, depth: u32) -> bool {
        let middle = 0.5 * (a + b);
        // A paint point this close to the midpoint covers the entire segment by the triangle inequality.
        let radius = (-0.5f64).mul_add(squared_norm(&(b - a)).sqrt(), reach) - ENFORCED_END_TOLERANCE;
        if radius > 0.0 && info.is_enforced(&middle.map(|c| c as f32), radius as f32) {
            return true;
        }
        if depth == 8 {
            return false; // A bounded proof failure preserves the existing conservative paint behavior.
        }
        covered(info, reach, a, &middle, depth + 1) && covered(info, reach, &middle, b, depth + 1)
    }
    (0..points.len()).all(|i| {
        let (a, b) = (&points[i], &points[(i + 1) % points.len()]);
        covered(info, reach, &Vec3d::new(a.x, a.y, z), &Vec3d::new(b.x, b.y, z), 0)
    })
}

/// SeamPlacer.cpp:598-668 `exact_painted_intervals()`: painted ranges of a counterclockwise loop at height z, bounded exactly
/// where the paint contour crosses the layer: each crossing within `reach` of the loop is moved to its closest loop point,
/// and paint lies ahead of it or behind it along the loop. `arc` holds the length from the first vertex to each vertex, the
/// loop length last. Empty if the contour does not cross near the loop or its crossings do not pair up into ranges.
pub fn exact_painted_intervals(points: &[Vec2d], arc: &[f64], z: f64, reach: f64, contour: &PaintedContour) -> Vec<PaintedInterval> {
    let count = points.len();
    if count < 3 || contour.edges.is_empty() {
        return Vec::new();
    }
    let (min, max) = extents(points);
    let crossings = contour.crossings(z, &(min - Vec2d::repeat(reach)), &(max + Vec2d::repeat(reach)));
    // Direction of the first edge from edge i on, forward or backward, that is longer than the tolerance: loops
    // repeat their first point and the shared ends of their paths.
    let direction = |mut i: usize, forward: bool| {
        for _ in 0..count {
            let d = points[(i + 1) % count] - points[i];
            if d.norm() >= ENFORCED_END_TOLERANCE {
                return d / d.norm();
            }
            i = if forward { (i + 1) % count } else { (i + count - 1) % count };
        }
        Vec2d::zeros()
    };
    let mut ends: Vec<(f64, bool)> = Vec::new(); // Position along the loop; true if paint lies ahead.
    for (point, inward) in crossings {
        let mut best = f64::MAX;
        let mut position = 0.0;
        let mut tangent = Vec2d::zeros();
        for i in 0..count {
            let a = points[i];
            let ab = points[(i + 1) % count] - a;
            let length2 = ab.norm_squared();
            let t = if length2 > 0.0 { ((point - a).dot(&ab) / length2).clamp(0.0, 1.0) } else { 0.0 };
            let distance2 = (a + t * ab - point).norm_squared();
            if distance2 < best {
                best = distance2;
                let along = t * (arc[i + 1] - arc[i]);
                position = arc[i] + along;
                // At a vertex the loop turns, so its direction there is the mean of the two edges; a crossing at a
                // corner may land a rounding error off the vertex, on either edge.
                let vertex = if along < ENFORCED_END_TOLERANCE {
                    i
                } else if arc[i + 1] - position < ENFORCED_END_TOLERANCE {
                    (i + 1) % count
                } else {
                    count
                };
                tangent = if vertex < count { direction((vertex + count - 1) % count, false) + direction(vertex, true) } else { direction(i, true) };
            }
        }
        if best > reach * reach {
            continue;
        }
        let side = inward.dot(&tangent);
        if side.abs() < 1e-6 {
            return Vec::new(); // The contour runs along the loop here: no clear end.
        }
        ends.push((position, side > 0.0));
    }
    if ends.is_empty() || ends.len() % 2 != 0 {
        return Vec::new();
    }
    ends.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    if (0..ends.len()).any(|i| ends[i].1 == ends[(i + 1) % ends.len()].1) {
        return Vec::new(); // Paint must start and stop in turn along the loop.
    }
    let first = if ends[0].1 { 0 } else { 1 };
    (first..first + ends.len())
        .step_by(2)
        .map(|i| {
            let begin = ends[i % ends.len()].0;
            let mut end = ends[(i + 1) % ends.len()].0;
            if end < begin {
                end += arc[count];
            }
            PaintedInterval { begin, end }
        })
        .collect()
}
