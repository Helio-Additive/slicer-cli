//! Algorithm/LineSplit.cpp: splits a path where it enters and leaves a region. Bambu Studio does not have it.

use crate::libslic3r::scaled_epsilon;
use libslic3r::aabb_tree_lines::LinesDistancer;
use libslic3r::clipper::libcxx_sort;
use libslic3r::clipper_lib_z::{cInt, poly_tree_to_paths, ClipType, Clipper, IntPoint, Path, Paths, PolyFillType, PolyTree, PolyType, ZFillCallback};
use libslic3r::geometry::{ExPolygon, Line, Point};

/// LineSplit.hpp:9-35 `struct SplitLineJunction`
#[derive(Debug, Clone, PartialEq)]
pub struct SplitLineJunction {
    pub p: Point,

    /// true if the line between this point and the next point is inside the clip polygon (or on the edge of the clip polygon)
    pub clipped: bool,

    /// Index from the original input.
    /// - If this junction is presented in the source polygon/polyline, this is the index of the point with in the source;
    /// - if this point in a new point that caused by the intersection, this will be -(1+index of the first point of the source line involved in this intersection);
    /// - if this junction came from the clip polygon, it will be treated as new point.
    pub src_idx: i64,
}

impl SplitLineJunction {
    pub fn is_src(&self) -> bool {
        self.src_idx >= 0
    }
    pub fn get_src_index(&self) -> usize {
        if self.is_src() {
            self.src_idx as usize
        } else {
            (-self.src_idx - 1) as usize
        }
    }
}

pub type SplittedLine = Vec<SplitLineJunction>;

/// Z for points from clip polygon
const CLIP_IDX: cInt = cInt::MAX;

/// LineSplit.cpp:20-29
fn cb_split_line(e1bot: &IntPoint, e1top: &IntPoint, e2bot: &IntPoint, e2top: &IntPoint, pt: &mut IntPoint) {
    let least = e1bot.z.min(e1top.z).min(e2bot.z).min(e2top.z);
    pt.z = least.wrapping_add(1).wrapping_neg();
}

fn is_src(p: &IntPoint) -> bool {
    p.z >= 0 && p.z != CLIP_IDX
}
fn is_clip(p: &IntPoint) -> bool {
    p.z == CLIP_IDX
}
fn is_new(p: &IntPoint) -> bool {
    p.z < 0
}
fn to_src_idx(p: &IntPoint) -> usize {
    if is_src(p) {
        p.z as usize
    } else {
        (-p.z - 1) as usize
    }
}
fn to_point(p: &IntPoint) -> Point {
    Point::new(p.x as i64, p.y as i64)
}
/// `(a - b).squaredNorm()` of the two first coordinates.
fn squared_norm(a: &IntPoint, b: &IntPoint) -> i64 {
    let (x, y) = (a.x as i64 - b.x as i64, a.y as i64 - b.y as i64);
    x * x + y * y
}

/// LineSplit.cpp:48-62. Note: p cannot be one of the line end
fn point_on_line(p: &Point, l: &Line) -> bool {
    // Check collinear
    let d1 = Point::new(l.b.x - l.a.x, l.b.y - l.a.y);
    let d2 = Point::new(p.x - l.a.x, p.y - l.a.y);
    if d1.x * d2.y != d1.y * d2.x {
        return false;
    }

    // Make sure p is in between line.a and line.b
    if l.a.x != l.b.x {
        (p.x > l.a.x) == (p.x < l.b.x)
    } else {
        (p.y > l.a.y) == (p.y < l.b.y)
    }
}

/// LineSplit.cpp:64-319 `SplittedLine do_split_line(const ClipperZUtils::ZPath& path, const ExPolygons& clip, bool closed)`
fn do_split_line(path: &Path, clip: &[ExPolygon], closed: bool) -> SplittedLine {
    debug_assert!(path.len() > 1);

    let mut intersections = Paths::new();
    // Perform an intersection
    {
        // Convert clip polygon to closed contours
        let to_zpath = |points: &[Point]| -> Path { points.iter().map(|p| IntPoint::new_xyz(p.x as cInt, p.y as cInt, CLIP_IDX)).collect() };
        let mut clip_path = Paths::new();
        for exp in clip {
            clip_path.push(to_zpath(&exp.contour.points));
            clip_path.extend(exp.holes.iter().map(|hole| to_zpath(&hole.points)));
        }

        let mut zclipper = Clipper::new(0);
        zclipper.base.m_preserve_collinear = true;
        zclipper.z_fill_function(ZFillCallback::new(cb_split_line));
        zclipper.add_paths(&clip_path, PolyType::ptClip, true);
        zclipper.add_path(path, PolyType::ptSubject, false);
        let mut polytree = PolyTree::new();
        zclipper.execute_poly_tree(ClipType::ctIntersection, &mut polytree, PolyFillType::pftNonZero, PolyFillType::pftNonZero);
        poly_tree_to_paths(&polytree, &mut intersections);
    }
    if intersections.is_empty() {
        return Vec::new();
    }

    // Connect the intersection back to the remaining loop. A `SplitNode` is a list of segments, by index here.
    let mut split_chain: Vec<Vec<usize>> = vec![Vec::new(); path.len()];
    {
        // AABBTree over source paths.
        // Only built if necessary, that is if any of the clipped segment has first point came from clip polygon,
        // and we need to find out which source edge that point came from.
        let mut aabb_tree: Option<LinesDistancer> = None;
        let mut resolve_clip_point = |zp: &mut IntPoint| {
            if !is_clip(zp) {
                return;
            }

            let aabb_tree = aabb_tree.get_or_insert_with(|| LinesDistancer::new(path.windows(2).map(|w| Line::new(to_point(&w[0]), to_point(&w[1]))).collect()));

            let p = to_point(zp);
            let possible_edges = aabb_tree.all_lines_in_radius(p, scaled_epsilon());
            for &l in &possible_edges {
                // Check if the point is on the line
                let line = Line::new(to_point(&path[l]), to_point(&path[l + 1]));
                if p == line.a {
                    zp.z = path[l].z;
                    break;
                }
                if p == line.b {
                    zp.z = path[l + 1].z;
                    break;
                }
                if point_on_line(&p, &line) {
                    zp.z = -(path[l].z + 1);
                    break;
                }
            }
            if is_clip(zp) {
                // Too bad! Couldn't find the src edge, so we just pick the first one and hope it works
                zp.z = -(path[possible_edges[0]].z + 1);
            }
        };

        for segment_idx in 0..intersections.len() {
            // Resolve all clip points
            intersections[segment_idx].iter_mut().for_each(&mut resolve_clip_point);

            // Ensure the point order in segment
            libcxx_sort(&mut intersections[segment_idx], |a: &IntPoint, b: &IntPoint| -> bool {
                if is_new(a) && is_new(b) && a.z == b.z {
                    // Make sure a point is closer to the src point than b
                    let src = &path[(-a.z - 1) as usize];
                    return squared_norm(a, src) < squared_norm(b, src);
                }
                let a_idx = to_src_idx(a);
                let b_idx = to_src_idx(b);
                if a_idx == b_idx {
                    // On same line, prefer the src point first
                    is_src(a)
                } else {
                    a_idx < b_idx
                }
            });

            // Chain segment back to the original path
            let front = intersections[segment_idx][0];
            let mut previous_src_point: cInt;
            if is_src(&front) {
                // The segment starts with a point from src path, which means apart from the last point,
                // all other points on this segment should come from the src path or the clip polygon

                // Connect the segment to the src path
                split_chain[front.z as usize].insert(0, segment_idx);

                previous_src_point = front.z;
            } else {
                let id = (-front.z - 1) as usize; // Get the src path index
                let src_p = path[id]; // Get the corresponding src point
                let dist2 = squared_norm(&front, &src_p); // Distance between the src point and current point
                // Find the place on the src line that current point should lie on
                let node = &mut split_chain[id];
                let it = node
                    .iter()
                    .position(|p| {
                        let p_front = &intersections[*p][0];
                        if is_src(p_front) {
                            return false;
                        }
                        squared_norm(p_front, &src_p) > dist2
                    })
                    .unwrap_or(node.len());
                // Insert this split
                node.insert(it, segment_idx);

                previous_src_point = src_p.z;
            }

            // Once we figured out the start point, we can then normalize the remaining points on the segment
            for p in intersections[segment_idx].iter_mut() {
                if is_src(p) {
                    previous_src_point = p.z;
                } else if is_clip(p) {
                    // Treat point from clip polygon as new point
                    p.z = -(previous_src_point + 1);
                }
            }
        }
    }

    // Now we reconstruct the final path by connecting splits
    let mut result: SplittedLine = Vec::new();
    let mut idx = 0usize;
    while idx < split_chain.len() {
        let p = &path[idx];
        let node = &split_chain[idx];
        if node.is_empty() {
            result.push(SplitLineJunction { p: to_point(p), clipped: false, src_idx: idx as i64 });
            idx += 1;
        } else {
            if !is_src(&intersections[node[0]][0]) && result.last().map_or(true, |last| last.get_src_index() != to_src_idx(p)) {
                result.push(SplitLineJunction { p: to_point(p), clipped: false, src_idx: idx as i64 });
            }
            for segment in node {
                for sp in &intersections[*segment] {
                    result.push(SplitLineJunction { p: to_point(sp), clipped: true, src_idx: sp.z as i64 });
                }
                result.last_mut().expect("a segment has points").clipped = false; // Mark the end of the clipped line
            }

            // Determine the next start point
            let back = result.last().expect("a segment has points").src_idx;
            if back < 0 {
                let mut next_idx = (-back - 1) as usize;
                if next_idx == idx || split_chain[next_idx].is_empty() {
                    next_idx += 1;
                }
                idx = next_idx;
            } else {
                result.pop();
                idx = back as usize;
            }
        }
    }

    if closed {
        // Remove last point which was duplicated
        result.pop();
    }

    result
}

/// LineSplit.hpp:42-64 `SplittedLine split_line(const PathType& path, const ExPolygons& clip, bool closed)`: return the
/// splitted line, or empty if no intersection found.
pub fn split_line(path: &[Point], clip: &[ExPolygon], closed: bool) -> SplittedLine {
    if path.is_empty() {
        return Vec::new();
    }

    // Convert the input path into an open ZPath
    let mut p: Path = path.iter().enumerate().map(|(z, point)| IntPoint::new_xyz(point.x as cInt, point.y as cInt, z as cInt)).collect();
    if closed {
        // duplicate the first point at the end to make a closed path open
        let mut back = p[0];
        back.z = p.len() as cInt;
        p.push(back);
    }

    do_split_line(&p, clip, closed)
}
