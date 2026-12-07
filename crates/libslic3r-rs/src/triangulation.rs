//! Constrained Delaunay triangulation for 2D polygons
//!
//! 1:1 line-by-line port of `Triangulation.cpp` / `Triangulation.hpp`.
//!
//! C++ Reference:
//! - Triangulation.hpp (71 lines)
//! - Triangulation.cpp (329 lines)
//!
//! The core `triangulate(points, half_edges)` (Triangulation.cpp:86-206) runs on CGAL's
//! `Constrained_Delaunay_triangulation_2<Epick, Tds, Exact_predicates_tag>` with vertex info and
//! `CGAL::spatial_sort`; here on `crates/cgal-min`, the faithful port of exactly that CGAL 5.4
//! (the same insertion order, predicates, face storage order and flips, so the same index
//! triples), behind the faithful gate `TRIANGULATION_CGAL_CDT` (=0: the earlier arm, no
//! triangles). Verified against the pin's `Triangulation::triangulate` for every overload
//! (tests/triangulation_native_parity.rs). Constraints that cross (outside Triangulation.cpp:100's
//! precondition) go through CGAL's `intersect` with `Exact_predicates_tag` as in C++; the vertices it
//! adds have info 0 here where CGAL leaves the info uninitialised.
//!
//! Sole on-path C++ callers of the blocked symbol: `WipeTower.cpp` (rib-tower /
//! rib-brim cap meshes via `its_make_rib_tower` / `its_make_rib_brim`) and
//! `Emboss.cpp` (text-on-mesh, off the slicing path). The wipe-tower extrusion
//! G-code itself comes from the 2D fill logic, not from these triangulated caps.

use crate::geometry::{
    collect_duplicates, count_points, to_points, ExPolygon, ExPolygons, Point, Points, Polygon,
    Polygons,
};
use crate::intersection_points::get_intersections_lines;
use crate::Result;
use cgal_min::constrained_delaunay_triangulation_2::Constrained_Delaunay_triangulation_2;
use cgal_min::exact_predicates_inexact_constructions_kernel::Point_2;
use cgal_min::spatial_sort::spatial_sort;
use cgal_min::triangulation_data_structure_2::{Vertex_handle, NULL_HANDLE};

/// Half-edge definition: oriented connection of 2 vertices (by index)
/// Triangulation.hpp:18
pub type HalfEdge = (u32, u32);

/// Vector of half-edges
/// Triangulation.hpp:19
pub type HalfEdges = Vec<HalfEdge>;

/// Triangle indices (3 vertex indices per triangle)
/// `Vec3i32` in C++.
/// Triangulation.hpp:20
pub type Indices = Vec<[i32; 3]>;

/// Map for convert original index to set without duplication
///              from_index<to_index>
/// Triangulation.hpp:40
pub type Changes = Vec<u32>;

// ============================================================================
// namespace priv { ... }  (Triangulation.cpp:10-68)
// ============================================================================

/// Triangulation.cpp: the overload with the changes map; a second overload of a name lives in a
/// small module named after what it takes, and the earlier name forwards to it.
pub mod of_changes {
    use super::*;

    /// Triangulation.cpp:11-24
    #[inline]
    pub fn insert_edges(
        edges: &mut HalfEdges,
        offset: &mut u32,
        polygon: &Polygon,
        changes: &Changes,
    ) {
        // Triangulation.cpp:12
        let pts = &polygon.points;
        // Triangulation.cpp:13
        let size = pts.len() as u32;
        // Triangulation.cpp:14
        let last_index = *offset + size - 1;
        // Triangulation.cpp:15
        let mut prev_index = changes[last_index as usize];
        // Triangulation.cpp:16
        for i in 0..size {
            // Triangulation.cpp:17
            let index = changes[(*offset + i) as usize];
            // when duplicit points are neighbor
            // Triangulation.cpp:19
            if prev_index == index {
                continue;
            }
            // Triangulation.cpp:20
            edges.push((prev_index, index));
            // Triangulation.cpp:21
            prev_index = index;
        }
        // Triangulation.cpp:23
        *offset += size;
    }
}

/// Triangulation.cpp:11-24
#[inline]
fn insert_edges_with_changes(
    edges: &mut HalfEdges,
    offset: &mut u32,
    polygon: &Polygon,
    changes: &Changes,
) {
    of_changes::insert_edges(edges, offset, polygon, changes)
}

/// Triangulation.cpp:26-36
#[inline]
fn insert_edges(edges: &mut HalfEdges, offset: &mut u32, polygon: &Polygon) {
    // Triangulation.cpp:27
    let pts = &polygon.points;
    // Triangulation.cpp:28
    let size = pts.len() as u32;
    // Triangulation.cpp:29
    let mut prev_index = *offset + size - 1;
    // Triangulation.cpp:30
    for i in 0..size {
        // Triangulation.cpp:31
        let index = *offset + i;
        // Triangulation.cpp:32
        edges.push((prev_index, index));
        // Triangulation.cpp:33
        prev_index = index;
    }
    // Triangulation.cpp:35
    *offset += size;
}

/// Triangulation.cpp:38-48
#[inline]
pub fn has_bidirectional_constrained(constrained: &HalfEdges) -> bool {
    // Triangulation.cpp:41
    for c in constrained {
        // Triangulation.cpp:42
        let key = (c.1, c.0);
        // Triangulation.cpp:43-44: std::lower_bound on the sorted vector
        let idx = constrained.partition_point(|&e| e < key);
        // Triangulation.cpp:45
        if idx != constrained.len() && constrained[idx] == key {
            return true;
        }
    }
    // Triangulation.cpp:47
    false
}

/// Triangulation.cpp:50-55
#[inline]
pub fn is_unique(points: &Points) -> bool {
    // Triangulation.cpp:51: Points pts = points; // copy
    let mut pts = points.clone();
    // Triangulation.cpp:52
    pts.sort();
    // Triangulation.cpp:53: auto it = std::adjacent_find(pts.begin(), pts.end());
    // Triangulation.cpp:54: return it == pts.end();
    for i in 1..pts.len() {
        if pts[i - 1] == pts[i] {
            return false;
        }
    }
    true
}

/// Triangulation.cpp:57-66
#[inline]
pub fn has_self_intersection(points: &Points, constrained_half_edges: &HalfEdges) -> bool {
    // Triangulation.cpp:61
    let mut lines = crate::geometry::Lines::new();
    // Triangulation.cpp:62
    lines.reserve(constrained_half_edges.len());
    // Triangulation.cpp:63-64
    for he in constrained_half_edges {
        lines.push(crate::geometry::Line::new(
            points[he.0 as usize],
            points[he.1 as usize],
        ));
    }
    // Triangulation.cpp:65
    !get_intersections_lines(&lines).is_empty()
}

// ============================================================================
// class Triangulation  (Triangulation.cpp:86-329)
// ============================================================================

/// Whether Triangulation.cpp 89-100's input `assert`s run. The pin's build defines NDEBUG, so
/// they never run there and a release build of this crate never runs them either; a build with
/// debug assertions runs them unless `TRIANGULATION_NDEBUG=1` (set by tests that compare with the
/// pin's output on inputs outside those preconditions, e.g. tests/emboss_native_parity.rs).
pub fn input_asserts() -> bool {
    cfg!(debug_assertions) && std::env::var_os("TRIANGULATION_NDEBUG").map_or(true, |v| v != "1")
}

/// Connect points by triangulation to create filled surface by triangles.
/// Input points have to be unique.
///
/// Triangulation.cpp:86-206
///
/// The triangulation runs on crates/cgal-min's `Constrained_Delaunay_triangulation_2` (a port
/// of CGAL 5.4's), behind the faithful gate TRIANGULATION_CGAL_CDT. The C++ `assert`s are
/// compiled out in the pin's build (NDEBUG); here they run only in a build with debug assertions
/// (see [`input_asserts`]).
pub fn triangulate(points: &Points, constrained_half_edges: &HalfEdges) -> Result<Indices> {
    if input_asserts() {
        // Triangulation.cpp:89
        debug_assert!(!points.is_empty());
        // Triangulation.cpp:90
        debug_assert!(!constrained_half_edges.is_empty());
        // constrained must be sorted
        // Triangulation.cpp:92-93
        debug_assert!(constrained_half_edges.windows(2).all(|w| w[0] <= w[1]));
        // check that there is no duplicit constrained edge
        // Triangulation.cpp:95
        debug_assert!(constrained_half_edges
            .windows(2)
            .all(|w| w[0] != w[1]));
        // edges can NOT contain bidirectional constrained
        // Triangulation.cpp:97
        debug_assert!(!has_bidirectional_constrained(constrained_half_edges));
        // check that there is only unique poistion of points
        // Triangulation.cpp:99
        debug_assert!(is_unique(points));
        // Triangulation.cpp:100
        debug_assert!(!has_self_intersection(points, constrained_half_edges));
    }

    // TRIANGULATION_CGAL_CDT=0 keeps the earlier arm: no triangles (the CGAL triangulation was
    // not ported then).
    if !crate::faithful_gate("TRIANGULATION_CGAL_CDT") {
        return Ok(Vec::new());
    }

    // Triangulation.cpp:102-106: K = Epick, Vb = Triangulation_vertex_base_with_info_2<uint32_t, K>,
    // Fb = Constrained_triangulation_face_base_2<K>, CDT with Exact_predicates_tag (cgal-min).
    // Triangulation.cpp:108
    let mut cdt = Constrained_Delaunay_triangulation_2::new();
    {
        // Triangulation.cpp:111
        let mut vertices_handle: Vec<Vertex_handle> = vec![NULL_HANDLE; points.len()]; // for constriants
        // Triangulation.cpp:112-114: Point_with_ord = pair<CDT::Point, size_t>, SearchTrait =
        // Spatial_sort_traits_adapter_2<K, First_of_pair_property_map<Point_with_ord>>
        // Triangulation.cpp:116-120
        let mut cdt_points: Vec<(Point_2, usize)> = Vec::with_capacity(points.len());
        for (ord, p) in points.iter().enumerate() {
            cdt_points.push((Point_2::new(p.x as f64, p.y as f64), ord));
        }
        // Triangulation.cpp:122-123
        spatial_sort(&mut cdt_points, |p: &(Point_2, usize)| p.0);
        // Triangulation.cpp:124
        let mut f = NULL_HANDLE;
        // Triangulation.cpp:125-130
        for p in &cdt_points {
            let handle = cdt.insert(p.0, f);
            cdt.vm(handle).info = p.1 as u32;
            vertices_handle[p.1] = handle;
            f = cdt.v(handle).face();
        }
        // Triangulation.cpp:133-134
        for edge in constrained_half_edges {
            cdt.insert_constraint(vertices_handle[edge.0 as usize], vertices_handle[edge.1 as usize]);
        }
    }

    // Triangulation.cpp:137
    let faces = cdt.finite_face_handles();

    // Unmark constrained edges of outside faces.
    // Triangulation.cpp:139-154
    let mut num_faces: usize = 0;
    for &fh in &faces {
        for i in 0..3 {
            if !cdt.f(fh).is_constrained(i) {
                continue;
            }
            let key = (cdt.v(cdt.f(fh).vertex((i + 2) % 3)).info, cdt.v(cdt.f(fh).vertex((i + 1) % 3)).info);
            let it = constrained_half_edges.partition_point(|e| *e < key);
            if it == constrained_half_edges.len() || constrained_half_edges[it] != key {
                continue;
            }
            // This face is outside, as there is a constrained edge in it, but in the wrong direction.
            for j in 0..3 {
                cdt.fm(fh).set_constraint(j, false);
            }
            num_faces = num_faces.wrapping_sub(1);
            break;
        }
        num_faces = num_faces.wrapping_add(1);
    }

    // Triangulation.cpp:156-161
    let inside = |cdt: &Constrained_Delaunay_triangulation_2, fh: usize| -> bool {
        let f = cdt.f(fh);
        f.neighbor(0) != fh && (f.is_constrained(0) || f.is_constrained(1) || f.is_constrained(2))
    };

    // Triangulation.cpp:172-193
    let mut queue: Vec<usize> = Vec::with_capacity(num_faces);
    for &seed in &faces {
        if !inside(&cdt, seed) {
            continue;
        }
        queue.push(seed);
        while let Some(fh) = queue.pop() {
            for i in 0..3 {
                if cdt.f(fh).is_constrained(i) {
                    continue;
                }
                cdt.fm(fh).set_constraint(i, true);
                let nh = cdt.f(fh).neighbor(i);
                let was_inside = inside(&cdt, nh);
                let ni = cdt.f(nh).index_of_neighbor(fh);
                cdt.fm(nh).set_constraint(ni, true);
                if !was_inside {
                    queue.push(nh);
                }
            }
        }
    }

    // Triangulation.cpp:195-199
    let mut indices: Indices = Vec::with_capacity(num_faces);
    for &fh in &faces {
        if inside(&cdt, fh) {
            let f = cdt.f(fh);
            indices.push([cdt.v(f.vertex(0)).info as i32, cdt.v(f.vertex(1)).info as i32, cdt.v(f.vertex(2)).info as i32]);
        }
    }

    // Triangulation.cpp:205
    Ok(indices)
}

/// Triangulation.cpp: the overload of a Polygon; a second overload of a name lives in a
/// small module named after what it takes, and the earlier name forwards to it.
pub mod of_polygon {
    use super::*;

    /// Triangulation.cpp:208-217
    pub fn triangulate(polygon: &Polygon) -> Result<Indices> {
        // Triangulation.cpp:210
        let pts = &polygon.points;
        // Triangulation.cpp:211
        let mut edges: HalfEdges = HalfEdges::new();
        // Triangulation.cpp:212
        edges.reserve(pts.len());
        // Triangulation.cpp:213
        let mut offset: u32 = 0;
        // Triangulation.cpp:214
        insert_edges(&mut edges, &mut offset, polygon);
        // Triangulation.cpp:215
        edges.sort();
        // Triangulation.cpp:216
        super::triangulate(pts, &edges)
    }
}

/// Triangulation.cpp:208-217
pub fn triangulate_polygon(polygon: &Polygon) -> Result<Indices> {
    of_polygon::triangulate(polygon)
}

/// Triangulation.cpp: the overload of Polygons; a second overload of a name lives in a
/// small module named after what it takes, and the earlier name forwards to it.
pub mod of_polygons {
    use super::*;

    /// Triangulation.cpp:219-236
    pub fn triangulate(polygons: &Polygons) -> Result<Indices> {
        // Triangulation.cpp:221: size_t count = count_points(polygons);
        let count: usize = polygons.iter().map(|p| p.points.len()).sum();
        // Triangulation.cpp:222
        let mut points: Points = Points::new();
        // Triangulation.cpp:223
        points.reserve(count);

        // Triangulation.cpp:225
        let mut edges: HalfEdges = HalfEdges::new();
        // Triangulation.cpp:226
        edges.reserve(count);
        // Triangulation.cpp:227
        let mut offset: u32 = 0;

        // Triangulation.cpp:229
        for polygon in polygons {
            // Triangulation.cpp:230: Slic3r::append(points, polygon.points);
            points.extend_from_slice(&polygon.points);
            // Triangulation.cpp:231
            insert_edges(&mut edges, &mut offset, polygon);
        }

        // Triangulation.cpp:234
        edges.sort();
        // Triangulation.cpp:235
        super::triangulate(&points, &edges)
    }
}

/// Triangulation.cpp:219-236
pub fn triangulate_polygons(polygons: &Polygons) -> Result<Indices> {
    of_polygons::triangulate(polygons)
}

/// Triangulation.cpp: the overload of an ExPolygon; a second overload of a name lives in a
/// small module named after what it takes, and the earlier name forwards to it.
pub mod of_expolygon {
    use super::*;

    /// Triangulation.cpp:238-241
    pub fn triangulate(expolygon: &ExPolygon) -> Result<Indices> {
        // Triangulation.cpp:239: ExPolygons expolys({expolygon});
        let expolys: ExPolygons = vec![expolygon.clone()];
        // Triangulation.cpp:240
        triangulate_expolygons(&expolys)
    }
}

/// Triangulation.cpp:238-241
pub fn triangulate_expolygon(expolygon: &ExPolygon) -> Result<Indices> {
    of_expolygon::triangulate(expolygon)
}

/// Triangulation.cpp: the overload of ExPolygons; a second overload of a name lives in a
/// small module named after what it takes, and the earlier name forwards to it.
pub mod of_expolygons {
    use super::*;

    /// Triangulation.cpp:243-260
    pub fn triangulate(expolygons: &ExPolygons) -> Result<Indices> {
        // Triangulation.cpp:244
        let pts: Points = to_points(expolygons);
        // Triangulation.cpp:245
        let d_pts: Points = collect_duplicates(pts.clone());
        // Triangulation.cpp:246
        if d_pts.is_empty() {
            return triangulate_expolygons_with_points(expolygons, &pts);
        }

        // Triangulation.cpp:248
        let changes: Changes = create_changes(&pts, &d_pts);
        // Triangulation.cpp:249
        let mut indices: Indices = triangulate_expolygons_with_changes(expolygons, &pts, &changes)?;
        // reverse map for changes
        // Triangulation.cpp:251: Changes changes2(changes.size(), numeric_limits<uint32_t>::max());
        let mut changes2: Changes = vec![u32::MAX; changes.len()];
        // Triangulation.cpp:252-253
        for i in 0..changes.len() {
            changes2[changes[i] as usize] = i as u32;
        }

        // convert indices into expolygons indicies
        // Triangulation.cpp:256-257
        for t in indices.iter_mut() {
            for ti in 0..3 {
                t[ti] = changes2[t[ti] as usize] as i32;
            }
        }

        // Triangulation.cpp:259
        Ok(indices)
    }
}

/// Triangulation.cpp:243-260
pub fn triangulate_expolygons(expolygons: &ExPolygons) -> Result<Indices> {
    of_expolygons::triangulate(expolygons)
}

/// Triangulation.cpp: the overload of ExPolygons and their Points; a second overload of a name lives in a
/// small module named after what it takes, and the earlier name forwards to it.
pub mod of_expolygons_points {
    use super::*;

    /// Triangulation.cpp:262-278
    pub fn triangulate(
        expolygons: &ExPolygons,
        points: &Points,
    ) -> Result<Indices> {
        // Triangulation.cpp:264
        debug_assert!(count_points(expolygons) == points.len());
        // when contain duplicit coordinate in points will not work properly
        // Triangulation.cpp:266
        debug_assert!(collect_duplicates(points.clone()).is_empty());

        // Triangulation.cpp:268
        let mut edges: HalfEdges = HalfEdges::new();
        // Triangulation.cpp:269
        edges.reserve(points.len());
        // Triangulation.cpp:270
        let mut offset: u32 = 0;
        // Triangulation.cpp:271
        for expolygon in expolygons {
            // Triangulation.cpp:272
            insert_edges(&mut edges, &mut offset, &expolygon.contour);
            // Triangulation.cpp:273
            for hole in &expolygon.holes {
                insert_edges(&mut edges, &mut offset, hole);
            }
        }
        // Triangulation.cpp:276
        edges.sort();
        // Triangulation.cpp:277
        super::triangulate(points, &edges)
    }
}

/// Triangulation.cpp:262-278
pub fn triangulate_expolygons_with_points(expolygons: &ExPolygons, points: &Points) -> Result<Indices> {
    of_expolygons_points::triangulate(expolygons, points)
}

/// Triangulation.cpp: the overload of ExPolygons, Points and Changes; a second overload of a name lives in a
/// small module named after what it takes, and the earlier name forwards to it.
pub mod of_expolygons_changes {
    use super::*;

    /// Triangulation.cpp:280-302
    pub fn triangulate(
        expolygons: &ExPolygons,
        points: &Points,
        changes: &Changes,
    ) -> Result<Indices> {
        // Triangulation.cpp:282
        debug_assert!(!points.is_empty());
        // Triangulation.cpp:283
        debug_assert!(count_points(expolygons) == points.len());
        // Triangulation.cpp:284
        debug_assert!(changes.len() == points.len());
        // IMPROVE: search from end and somehow distiquish that value is not a change
        // Triangulation.cpp:286: uint32_t count_points = *std::max_element(changes...)+1;
        let count_points: u32 = *changes.iter().max().unwrap() + 1;
        // Triangulation.cpp:287: Points pts(count_points);
        let mut pts: Points = vec![Point::new(0, 0); count_points as usize];
        // Triangulation.cpp:288-289
        for i in 0..changes.len() {
            pts[changes[i] as usize] = points[i];
        }

        // Triangulation.cpp:291
        let mut edges: HalfEdges = HalfEdges::new();
        // Triangulation.cpp:292
        edges.reserve(points.len());
        // Triangulation.cpp:293
        let mut offset: u32 = 0;
        // Triangulation.cpp:294
        for expolygon in expolygons {
            // Triangulation.cpp:295
            insert_edges_with_changes(&mut edges, &mut offset, &expolygon.contour, changes);
            // Triangulation.cpp:296
            for hole in &expolygon.holes {
                insert_edges_with_changes(&mut edges, &mut offset, hole, changes);
            }
        }

        // Triangulation.cpp:300
        edges.sort();
        // Triangulation.cpp:301
        super::triangulate(&pts, &edges)
    }
}

/// Triangulation.cpp:280-302
pub fn triangulate_expolygons_with_changes(expolygons: &ExPolygons, points: &Points, changes: &Changes) -> Result<Indices> {
    of_expolygons_changes::triangulate(expolygons, points, changes)
}

/// Triangulation.cpp:304-329
pub fn create_changes(points: &Points, duplicits: &Points) -> Changes {
    // Triangulation.cpp:306
    debug_assert!(!duplicits.is_empty());
    // Triangulation.cpp:307
    debug_assert!(duplicits.len() < points.len() / 2);
    // Triangulation.cpp:308: duplicit_indices(duplicits.size(), numeric_limits<uint32_t>::max())
    let mut duplicit_indices: Vec<u32> = vec![u32::MAX; duplicits.len()];
    // Triangulation.cpp:309
    let mut changes: Changes = Changes::new();
    // Triangulation.cpp:310
    changes.reserve(points.len());
    // Triangulation.cpp:311
    let mut index: u32 = 0;
    // Triangulation.cpp:312
    for p in points {
        // Triangulation.cpp:313: std::lower_bound(duplicits.begin(), duplicits.end(), p)
        let it = duplicits.partition_point(|d| d < p);
        // Triangulation.cpp:314
        if it == duplicits.len() || duplicits[it] != *p {
            // Triangulation.cpp:315
            changes.push(index);
            // Triangulation.cpp:316
            index += 1;
            // Triangulation.cpp:317
            continue;
        }
        // Triangulation.cpp:319: uint32_t &d_index = duplicit_indices[it - duplicits.begin()];
        let d_index = &mut duplicit_indices[it];
        // Triangulation.cpp:320
        if *d_index == u32::MAX {
            // Triangulation.cpp:321
            *d_index = index;
            // Triangulation.cpp:322
            changes.push(index);
            // Triangulation.cpp:323
            index += 1;
        } else {
            // Triangulation.cpp:325
            changes.push(*d_index);
        }
    }
    // Triangulation.cpp:328
    changes
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_halfedge_type() {
        let edge: HalfEdge = (0, 1);
        assert_eq!(edge.0, 0);
        assert_eq!(edge.1, 1);
    }

    #[test]
    fn test_has_bidirectional_constrained() {
        // sorted lexicographically (precondition of the function)
        let edges = vec![(0u32, 1u32), (1, 2), (2, 0)];
        assert!(!has_bidirectional_constrained(&edges));

        let edges_with_bidir = vec![(0u32, 1u32), (1, 0), (1, 2)];
        assert!(has_bidirectional_constrained(&edges_with_bidir));
    }

    #[test]
    fn test_is_unique() {
        let points = vec![Point::new(0, 0), Point::new(1, 1), Point::new(2, 2)];
        assert!(is_unique(&points));

        let points_with_dup = vec![Point::new(0, 0), Point::new(1, 1), Point::new(0, 0)];
        assert!(!is_unique(&points_with_dup));
    }

    #[test]
    fn test_has_self_intersection() {
        // Two crossing constrained edges: (0,0)-(2,2) and (0,2)-(2,0)
        let points = vec![
            Point::new(0, 0),
            Point::new(2, 2),
            Point::new(0, 2),
            Point::new(2, 0),
        ];
        // Two edges only: get_intersections returns nothing for fewer than three lines
        // (IntersectionPoints.cpp:9-10), so the pin's has_self_intersection is false here even
        // though they cross (a generator calling get_intersections on these two lines).
        let edges = vec![(0u32, 1u32), (2, 3)];
        assert!(!has_self_intersection(&points, &edges));

        // With a third edge the crossing of the first two is found (from the second edge's side).
        let edges3 = vec![(0u32, 1u32), (2, 3), (1, 2)];
        assert!(has_self_intersection(&points, &edges3));

        // Non-crossing edges
        let edges_ok = vec![(0u32, 3u32), (1, 2)];
        assert!(!has_self_intersection(&points, &edges_ok));
    }

    #[test]
    fn test_create_changes_no_remap_for_unique() {
        // points with one duplicate coordinate (index 0 and 3 both (0,0))
        let points = vec![
            Point::new(0, 0),
            Point::new(10, 0),
            Point::new(0, 10),
            Point::new(0, 0),
            Point::new(5, 5),
            Point::new(7, 7),
        ];
        let duplicits = collect_duplicates(points.clone());
        assert_eq!(duplicits, vec![Point::new(0, 0)]);
        let changes = create_changes(&points, &duplicits);
        // index 3 must map back to the first occurrence's new index (0)
        assert_eq!(changes[0], changes[3]);
        assert_eq!(changes.len(), points.len());
    }
}
