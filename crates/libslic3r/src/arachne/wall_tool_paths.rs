// Copyright (c) 2022 Ultimaker B.V.
// CuraEngine is released under the terms of the AGPLv3 or higher.
//
//! WallToolPaths - generates variable-width wall toolpaths using the Arachne algorithm.
//!
//! C++ Reference:
//! - Arachne/WallToolPaths.cpp
//! - Arachne/WallToolPaths.hpp
//!
//! 1:1 line-by-line port. `coord_t` -> `i64` (`Coord`), `coordf_t` -> `f64` (`CoordF`).
//!
//! BLOCKED symbols (see module notes at the bottom for details):
//! - `WallToolPaths::generate` central call `wall_maker.generateToolpaths(toolpaths)` —
//!   `SkeletalTrapezoidation` is not yet a working port (it has no `generate_toolpaths`).
//! - `WallToolPaths::stitch_tool_paths` PolylineStitcher call — the
//!   `PolylineStitcher<VariableWidthLines, ExtrusionLine, ExtrusionJunction>` instantiation
//!   is not yet available in the Rust port.

use crate::arachne::beading_strategy::beading_strategy::{
    FIRST_WALL_CONTOUR_MARKED_WIDTH, WALL_CONTOUR_MARKED_WIDTH,
};
use crate::arachne::beading_strategy::beading_strategy_factory::BeadingStrategyFactory;
use crate::arachne::utils::extrusion_junction::ExtrusionJunction;
use crate::arachne::utils::extrusion_line::{ExtrusionLine, VariableWidthLines};
use crate::arachne::utils::linear_alg2d;
use crate::arachne::utils::polyline_stitcher::PolylineStitcher;
use crate::arachne::utils::sparse_line_grid::{LineLocatorTrait, SparseLineGrid};
use crate::arachne::utils::sparse_point_grid::{LocatorTrait, SparsePointGrid};
use crate::clipper_utils;
use crate::flow::Flow;
use crate::geometry::{
    area_polygons as geom_area_polygons, deg2rad, shorter_then, ExPolygon, Line, Point, Polygon,
    Polygons,
};
use crate::{scaled, unscale, unscaled, Coord, CoordF};

// ===========================================================================
// Constants — WallToolPaths.hpp:18-21
// ===========================================================================

// WallToolPaths.hpp:18  constexpr bool fill_outline_gaps = true;
pub const FILL_OUTLINE_GAPS: bool = true;

// WallToolPaths.hpp:19  constexpr coord_t meshfix_maximum_resolution = scaled<coord_t>(0.5);
#[inline]
pub fn meshfix_maximum_resolution() -> Coord {
    scaled_c(0.5)
}

// WallToolPaths.hpp:20  constexpr coord_t meshfix_maximum_deviation = scaled<coord_t>(0.025);
#[inline]
pub fn meshfix_maximum_deviation() -> Coord {
    scaled_c(0.025)
}

// WallToolPaths.hpp:21  constexpr coord_t meshfix_maximum_extrusion_area_deviation = scaled<coord_t>(2.);
#[inline]
pub fn meshfix_maximum_extrusion_area_deviation() -> Coord {
    scaled_c(2.0)
}

/// `const`-context `scaled<coord_t>(mm)` — multiply by `SCALING_FACTOR` (100_000) and round.
/// Used for the `constexpr` constants above. `crate::scaled` is not `const fn`.
fn scaled_c(mm: f64) -> Coord {
    // R803 — native `scaled<coord_t>(mm)` = `coord_t(mm / SCALING_FACTOR)`
    // (Point.hpp:540): DIVISION by the double 1e-5, then truncation. That is
    // one unit BELOW `mm * 1e5` for 0.5 (49999), 2.0 (199999), 0.02 (1999),
    // 0.005 (499), 0.01 (999) — see crate::scaled.
    (mm / crate::libslic3r::scaling_factor()) as Coord
}

/// `Slic3r::sqr(x)` — square helper.
#[inline]
fn sqr_i64(x: i64) -> i64 {
    x * x
}

#[inline]
fn sqr_f64(x: f64) -> f64 {
    x * x
}

/// Point.hpp:536-541 `scaled<coord_t>(v)` of a `float` (WallToolPaths.cpp:34, 35, 37, 495: the members of
/// WallToolPathsParams are floats): `coord_t(v / float(SCALING_FACTOR))`, a division of floats. 0.24f comes
/// out as 24000 where the division of the double gives 23999 (R922, found by the whole-layer comparison of
/// PerimeterGenerator::process_arachne with a 60% min_bead_width). `ARACHNE_SCALED_FLOAT=0` divides the
/// double, as the port did.
fn scaled_float(v: f32) -> Coord {
    if crate::faithful_gate("ARACHNE_SCALED_FLOAT") {
        (v / (crate::libslic3r::scaling_factor() as f32)) as Coord
    } else {
        scaled(v as f64)
    }
}

/// WallToolPaths.hpp:23-32  class WallToolPathsParams
#[derive(Debug, Clone, Copy)]
pub struct WallToolPathsParams {
    // WallToolPaths.hpp:26
    pub min_bead_width: f32,
    // WallToolPaths.hpp:27
    pub min_feature_size: f32,
    // WallToolPaths.hpp:28
    pub wall_transition_length: f32,
    // WallToolPaths.hpp:29
    pub wall_transition_angle: f32,
    // WallToolPaths.hpp:30
    pub wall_transition_filter_deviation: f32,
    // WallToolPaths.hpp:31
    pub wall_distribution_count: i32,
    /// OrcaSlicer's: an odd open line shorter than its least width times this is removed. Read only where
    /// `is_top_or_bottom_layer` is false.
    pub min_length_factor: f32,
    /// OrcaSlicer's: the limit is half the least width, whatever `min_length_factor` says. That is Bambu Studio's
    /// limit, so it is true there always.
    pub is_top_or_bottom_layer: bool,
    /// OrcaSlicer's `wall_maximum_resolution`: the outline and the walls lose the vertices of segments shorter than this.
    /// Elsewhere it is the constant `meshfix_maximum_resolution`.
    pub wall_maximum_resolution: Coord,
    /// OrcaSlicer's `wall_maximum_deviation`: ... that move the line by less than this. Elsewhere it is the constant
    /// `meshfix_maximum_deviation`.
    pub wall_maximum_deviation: Coord,
}

/// What `simplify(Polygon &, ...)` (WallToolPaths.cpp) takes for nothing, which the engines state differently.
#[derive(Debug, Clone, Copy)]
pub struct SimplifyTolerances {
    /// A segment whose squared length is below this goes.
    pub smallest_length_squared: i64,
    /// The squared height of the area cut off by a vertex that is as good as colinear.
    pub colinear_height_squared: i64,
    /// The distance from such a vertex to the line through its neighbours.
    pub colinear_distance: f64,
    /// Whether the distance from the point that replaces a vertex to its neighbours is squared in double, not in int64.
    pub intersection_distance_in_double: bool,
}

impl SimplifyTolerances {
    /// Bambu Studio's and Snapmaker Orca's: `length2 < scaled<int64_t>(25.)`, `height_2 <= sqr(scaled<coord_t>(0.005))` and
    /// `distance_to_infinite(...) <= scaled<double>(0.005)`.
    pub fn of_bambu() -> Self {
        Self {
            smallest_length_squared: scaled(25.0),
            colinear_height_squared: sqr_i64(scaled(0.005)),
            colinear_distance: crate::scaled_f(0.005),
            intersection_distance_in_double: false,
        }
    }
}

impl Default for WallToolPathsParams {
    fn default() -> Self {
        Self {
            min_bead_width: 0.34,
            min_feature_size: 0.1,
            wall_transition_length: 0.4,
            // R549: this field holds DEGREES -- `deg2rad` is applied to it at
            // WallToolPaths.cpp:456 (mirrored below). The old default stored
            // 0.174533 (10 degrees already in radians), so the conversion ran
            // twice and yielded 0.0030462 rad, making `cap = sin(angle/2)` 57.3x
            // too small in `updateIsCentral`. C++ has no default: every C++ site
            // assigns degrees (PerimeterGenerator.cpp:1551 passes
            // `object_config->wall_transition_angle.value`, FillConcentric.cpp:89
            // assigns literal 10).
            wall_transition_angle: if crate::faithful_gate("ARACHNE_WTP_ANGLE_DEG") {
                10.0
            } else {
                0.174533
            },
            wall_transition_filter_deviation: 0.025,
            wall_distribution_count: 1,
            min_length_factor: 0.5,
            is_top_or_bottom_layer: true,
            wall_maximum_resolution: meshfix_maximum_resolution(),
            wall_maximum_deviation: meshfix_maximum_deviation(),
        }
    }
}

/// WallToolPaths.hpp:34-148  class WallToolPaths
pub struct WallToolPaths {
    // WallToolPaths.hpp:129  const Polygons& outline;
    outline: Polygons,
    // WallToolPaths.hpp:130  coord_t bead_width_0;
    bead_width_0: Coord,
    // WallToolPaths.hpp:131  coord_t bead_width_x;
    bead_width_x: Coord,
    // WallToolPaths.hpp:132  size_t inset_count;
    inset_count: usize,
    // WallToolPaths.hpp:133  coord_t wall_0_inset;
    wall_0_inset: Coord,
    // WallToolPaths.hpp:134  coordf_t layer_height;
    layer_height: CoordF,
    // WallToolPaths.hpp:135  bool print_thin_walls;
    print_thin_walls: bool,
    // WallToolPaths.hpp:136  coord_t min_feature_size;
    min_feature_size: Coord,
    // WallToolPaths.hpp:137  coord_t min_bead_width;
    min_bead_width: Coord,
    // WallToolPaths.hpp:138  double small_area_length;
    small_area_length: f64,
    // WallToolPaths.hpp:139  coord_t wall_transition_filter_deviation;
    wall_transition_filter_deviation: Coord,
    // WallToolPaths.hpp:140  bool toolpaths_generated;
    toolpaths_generated: bool,
    // WallToolPaths.hpp:141  std::vector<VariableWidthLines> toolpaths;
    toolpaths: Vec<VariableWidthLines>,
    // WallToolPaths.hpp:142  Polygons inner_contour;
    inner_contour: Polygons,
    // WallToolPaths.hpp:143  Polygons first_wall_contour;
    first_wall_contour: Polygons,
    // WallToolPaths.hpp:144  const WallToolPathsParams m_params;
    m_params: WallToolPathsParams,
    // WallToolPaths.hpp:146  bool enable_hole_compensation{ false };
    enable_hole_compensation: bool,
    // WallToolPaths.hpp:147  std::vector<int> hole_indices;
    hole_indices: Vec<i32>,
}

// ===========================================================================
// Free functions — WallToolPaths.cpp:50-439
// ===========================================================================

/// WallToolPaths.cpp:50  void simplify(Polygon &thiss, const int64_t smallest_line_segment_squared,
///                                      const int64_t allowed_error_distance_squared)
pub fn simplify_polygon(
    thiss: &mut Polygon,
    smallest_line_segment_squared: i64,
    allowed_error_distance_squared: i64,
) {
    // WallToolPaths.cpp:52-55
    if thiss.len() < 3 {
        thiss.points.clear();
        return;
    }
    // WallToolPaths.cpp:56-57
    if thiss.len() == 3 {
        return;
    }

    let tolerances = crate::engine::engine().wall_tool_paths_simplify_tolerances();

    // WallToolPaths.cpp:59
    let mut new_path = Polygon::new();
    // WallToolPaths.cpp:60
    let mut previous = *thiss.points.last().unwrap();
    // WallToolPaths.cpp:61
    let mut previous_previous = thiss.points[thiss.points.len() - 2];
    // WallToolPaths.cpp:62
    let mut current = thiss.points[0];

    /* When removing a vertex, we check the height of the triangle of the area
     being removed from the original polygon by the simplification. However,
     when consecutively removing multiple vertices the height of the previously
     removed vertices w.r.t. the shortcut path changes.
     In order to not recompute the new height value of previously removed
     vertices we compute the height of a representative triangle, which covers
     the same amount of area as the area being cut off. We use the Shoelace
     formula to accumulate the area under the removed segments. This works by
     computing the area in a 'fan' where each of the blades of the fan go from
     the origin to one of the segments. While removing vertices the area in
     this fan accumulates. By subtracting the area of the blade connected to
     the short-cutting segment we obtain the total area of the cutoff region.
     From this area we compute the height of the representative triangle using
     the standard formula for a triangle area: A = .5*b*h
     */
    // WallToolPaths.cpp:79  Twice the Shoelace formula for area of polygon per line segment.
    let mut accumulated_area_removed: i64 = (previous.x as i64) * (current.y as i64)
        - (previous.y as i64) * (current.x as i64);

    // WallToolPaths.cpp:81
    for point_idx in 0..thiss.points.len() {
        // WallToolPaths.cpp:82
        current = thiss.points[point_idx % thiss.points.len()];

        // Check if the accumulated area doesn't exceed the maximum.
        // WallToolPaths.cpp:85-92
        let next: Point;
        if point_idx + 1 < thiss.points.len() {
            next = thiss.points[point_idx + 1];
        } else if point_idx + 1 == thiss.points.len() && new_path.len() > 1 {
            // don't spill over if the [next] vertex will then be equal to [previous]
            next = new_path[0]; // Spill over to new polygon for checking removed area.
        } else {
            next = thiss.points[(point_idx + 1) % thiss.points.len()];
        }
        // WallToolPaths.cpp:93  Twice the Shoelace formula for area of polygon per line segment.
        let removed_area_next: i64 =
            (current.x as i64) * (next.y as i64) - (current.y as i64) * (next.x as i64);
        // WallToolPaths.cpp:94  area between the origin and the short-cutting segment
        let negative_area_closing: i64 =
            (next.x as i64) * (previous.y as i64) - (next.y as i64) * (previous.x as i64);
        accumulated_area_removed += removed_area_next;

        // WallToolPaths.cpp:97
        let length2: i64 = (current - previous).length_squared() as i64;
        let awst = AWST_ON.with(|c| c.get());
        if length2 < tolerances.smallest_length_squared {
            // We're allowed to always delete segments of less than 5 micron.
            // WallToolPaths.cpp:99-100
            if awst {
                eprintln!("SIMP {} {},{} len2={} br=tiny", point_idx, current.x, current.y, length2);
            }
            continue;
        }

        // WallToolPaths.cpp:103  close the shortcut area polygon
        let area_removed_so_far: i64 = accumulated_area_removed + negative_area_closing;
        // WallToolPaths.cpp:104
        let base_length_2: i64 = (next - previous).length_squared() as i64;

        // WallToolPaths.cpp:106-107  Two line segments form a line back and forth with no area.
        if base_length_2 == 0 {
            if awst {
                eprintln!("SIMP {} {},{} len2={} br=base0", point_idx, current.x, current.y, length2);
            }
            continue; // Remove the vertex.
        }
        // We want to check if the height of the triangle formed by previous, current and next vertices
        // is less than allowed_error_distance_squared.
        //1/2 L = A           [actual area is half of the computed shoelace value]
        //A = 1/2 * b * h     [triangle area formula]
        //L = b * h           [apply above two and take out the 1/2]
        //h = L / b           [divide by b]
        //h^2 = (L / b)^2     [square it]
        //h^2 = L^2 / b^2     [factor the divisor]
        // WallToolPaths.cpp:115
        let height_2: i64 = (area_removed_so_far as f64 * area_removed_so_far as f64
            / base_length_2 as f64) as i64;
        // WallToolPaths.cpp:116-118
        let awst_d = if awst { Line::distance_to_infinite(current, previous, next) } else { 0.0 };
        if height_2 <= tolerances.colinear_height_squared // Almost exactly colinear (barring rounding errors).
            && Line::distance_to_infinite(current, previous, next) <= tolerances.colinear_distance
        {
            // make sure that height_2 is not small because of cancellation of positive and negative areas
            if awst {
                eprintln!("SIMP {} {},{} len2={} h2={} d={:.9} br=colin", point_idx, current.x, current.y, length2, height_2, awst_d);
            }
            continue;
        }

        // WallToolPaths.cpp:120-122
        if length2 < smallest_line_segment_squared && height_2 <= allowed_error_distance_squared
        // removing the vertex doesn't introduce too much error.
        {
            // WallToolPaths.cpp:123
            let next_length2: i64 = (current - next).length_squared() as i64;
            if next_length2 > 4 * smallest_line_segment_squared {
                // Special case; The next line is long. If we were to remove this, it could happen that we get quite noticeable artifacts.
                // We should instead move this point to a location where both edges are kept and then remove the previous point that we wanted to keep.
                // By taking the intersection of these two lines, we get a point that preserves the direction (so it makes the corner a bit more pointy).
                // We just need to be sure that the intersection point does not introduce an artifact itself.
                // WallToolPaths.cpp:130
                let intersection =
                    Line::new(previous_previous, previous).intersection_infinite(&Line::new(current, next));
                let within_segment = |v: Point| {
                    if tolerances.intersection_distance_in_double {
                        let (x, y) = (v.x as f64, v.y as f64);
                        x * x + y * y <= smallest_line_segment_squared as f64
                    } else {
                        v.length_squared() as i64 <= smallest_line_segment_squared
                    }
                };
                // WallToolPaths.cpp:131-138
                match intersection {
                    Some(intersection_point)
                        if Line::distance_to_infinite_squared(intersection_point, previous, current)
                            <= allowed_error_distance_squared as f64
                            && within_segment(intersection_point - previous)
                            && within_segment(intersection_point - next) =>
                    {
                        // New point seems like a valid one.
                        // WallToolPaths.cpp:140-141
                        if awst {
                            eprintln!("SIMP {} {},{} len2={} h2={} d={:.9} br=isect-ok ip={},{}", point_idx, current.x, current.y, length2, height_2, awst_d, intersection_point.x, intersection_point.y);
                        }
                        current = intersection_point;
                        // If there was a previous point added, remove it.
                        // WallToolPaths.cpp:143-146
                        if !new_path.is_empty() {
                            new_path.points.pop();
                            previous = previous_previous;
                        }
                    }
                    _ => {
                        // We can't find a better spot for it, but the size of the line is more than 5 micron.
                        // So the only thing we can do here is leave it in...
                        // WallToolPaths.cpp:135-138
                        if awst {
                            eprintln!("SIMP {} {},{} len2={} h2={} d={:.9} br=isect-no has={} ip={:?}", point_idx, current.x, current.y, length2, height_2, awst_d, intersection.is_some(), intersection.map(|p| (p.x, p.y)));
                        }
                    }
                }
            } else {
                // WallToolPaths.cpp:148-149
                if awst {
                    eprintln!("SIMP {} {},{} len2={} h2={} d={:.9} br=remove", point_idx, current.x, current.y, length2, height_2, awst_d);
                }
                continue; // Remove the vertex.
            }
        }
        // Don't remove the vertex.
        // WallToolPaths.cpp:152-156
        if awst {
            eprintln!("SIMP {} {},{} len2={} h2={} d={:.9} br=keep", point_idx, current.x, current.y, length2, height_2, awst_d);
        }
        accumulated_area_removed = removed_area_next; // so that in the next iteration it's the area between the origin, [previous] and [current]
        previous_previous = previous;
        previous = current; // Note that "previous" is only updated if we don't remove the vertex.
        new_path.points.push(current);
    }

    // WallToolPaths.cpp:159
    *thiss = new_path;
}

/// The two `simplify` overloads of WallToolPaths.cpp under the C++ name, one implementation per
/// argument type: `simplify(&mut Polygon, smallest_line_segment_squared, allowed_error_distance_squared)`
/// (:50, [`simplify_polygon`]) and `simplify(&mut Polygons, smallest_line_segment, allowed_error_distance)`
/// (:191, [`simplify_polygons`]).
pub trait Simplify {
    fn simplify(&mut self, a: i64, b: i64);
}

impl Simplify for Polygon {
    /// WallToolPaths.cpp:50-160
    fn simplify(&mut self, smallest_line_segment_squared: i64, allowed_error_distance_squared: i64) {
        simplify_polygon(self, smallest_line_segment_squared, allowed_error_distance_squared);
    }
}

impl Simplify for Polygons {
    /// WallToolPaths.cpp:191-204
    fn simplify(&mut self, smallest_line_segment: i64, allowed_error_distance: i64) {
        simplify_polygons(self, smallest_line_segment, allowed_error_distance);
    }
}

/// `simplify(...)` (WallToolPaths.cpp:50 and :191) as a free function of the C++ name.
pub fn simplify<T: Simplify + ?Sized>(thiss: &mut T, a: i64, b: i64) {
    thiss.simplify(a, b);
}

/// WallToolPaths.cpp:191  void simplify(Polygons &thiss, smallest_line_segment, allowed_error_distance)
pub fn simplify_polygons(thiss: &mut Polygons, smallest_line_segment: i64, allowed_error_distance: i64) {
    // WallToolPaths.cpp:193
    let allowed_error_distance_squared: i64 =
        (allowed_error_distance as i64) * (allowed_error_distance as i64);
    // WallToolPaths.cpp:194
    let smallest_line_segment_squared: i64 =
        (smallest_line_segment as i64) * (smallest_line_segment as i64);
    // WallToolPaths.cpp:195
    let mut p = 0usize;
    while p < thiss.len() {
        // WallToolPaths.cpp:197
        simplify_polygon(
            &mut thiss[p],
            smallest_line_segment_squared,
            allowed_error_distance_squared,
        );
        // WallToolPaths.cpp:198-202
        if thiss[p].len() < 3 {
            thiss.remove(p);
            // p-- then loop p++ -> stay at same index. Emulate with `continue` w/o increment.
            continue;
        }
        p += 1;
    }
}

/// `LocToLineGrid` element. C++ stores a `PolygonsPointIndex` (which itself is a `(polygons*, poly_idx, point_idx)`).
/// Because the Rust `PolygonsPointIndex` carries a borrow of the source `Polygons`, and
/// `fixSelfIntersections` mutates the source while querying the grid, we store the indices and
/// resolve the segment against the live polygons via the locator. This is numerically identical to
/// the C++ behaviour: the grid cells are computed once (before any mutation) from the original
/// vertex positions, and the segment endpoints used by `getNearby` are read from the live array.
/// WallToolPaths.cpp:206
#[derive(Debug, Clone, Copy)]
pub struct PolyPointLoc {
    pub poly_idx: usize,
    pub point_idx: usize,
    // Cached vertex position at insertion time, used by the line-grid locator.
    pub p: Point,
    // Cached next vertex position at insertion time, used by the line-grid locator.
    pub p_next: Point,
}

/// Locator returning the line segment for a `PolyPointLoc`, mirroring
/// `PolygonsPointIndexSegmentLocator` (WallToolPaths.cpp:206 type alias).
#[derive(Debug, Clone, Copy, Default)]
pub struct PolyPointLocSegmentLocator;

impl LineLocatorTrait<PolyPointLoc> for PolyPointLocSegmentLocator {
    fn locate(&self, elem: &PolyPointLoc) -> (Point, Point) {
        (elem.p, elem.p_next)
    }
}

pub type LocToLineGrid = SparseLineGrid<PolyPointLoc, PolyPointLocSegmentLocator>;

/// WallToolPaths.cpp:207  std::unique_ptr<LocToLineGrid> createLocToLineGrid(const Polygons &polygons, int square_size)
pub fn create_loc_to_line_grid(polygons: &Polygons, square_size: i64) -> LocToLineGrid {
    // WallToolPaths.cpp:209-211
    let mut n_points: usize = 0;
    for poly in polygons.iter() {
        n_points += poly.len();
    }

    // WallToolPaths.cpp:213
    let mut ret: LocToLineGrid = SparseLineGrid::new(square_size, n_points, 1.0);

    // WallToolPaths.cpp:215-217
    for poly_idx in 0..polygons.len() {
        for point_idx in 0..polygons[poly_idx].len() {
            let poly = &polygons[poly_idx];
            let next_point_idx = (point_idx + 1) % poly.len();
            ret.insert(PolyPointLoc {
                poly_idx,
                point_idx,
                p: poly[point_idx],
                p_next: poly[next_point_idx],
            });
        }
    }
    ret
}

/* Note: Also tries to solve for near-self intersections, when epsilon >= 1
 */
/// WallToolPaths.cpp:223  void fixSelfIntersections(const coord_t epsilon, Polygons &thiss)
pub fn fix_self_intersections(epsilon: Coord, thiss: &mut Polygons) {
    // WallToolPaths.cpp:225-228
    if epsilon < 1 {
        // ClipperLib::SimplifyPolygons(ClipperUtils::PolygonsProvider(thiss));
        *thiss = clipper_simplify_polygons(thiss);
        return;
    }

    // WallToolPaths.cpp:230
    let half_epsilon: i64 = (epsilon + 1) / 2;

    // Points too close to line segments should be moved a little away from those line segments,
    // but less than epsilon, so at least half-epsilon distance between points can still be guaranteed.
    // WallToolPaths.cpp:234
    #[inline]
    fn grid_size() -> Coord {
        scaled_c(2.0)
    }
    // WallToolPaths.cpp:235
    let query_grid = create_loc_to_line_grid(thiss, grid_size());

    // WallToolPaths.cpp:237
    let move_dist: i64 = std::cmp::max(2i64, half_epsilon - 2);
    // WallToolPaths.cpp:238
    let half_epsilon_sqrd: i64 = half_epsilon * half_epsilon;

    // R946: faithful_gate ARACHNE_FIXSELF_PIN (on unless `=0`). Two things as the pin does them:
    // `Point &pt` (WallToolPaths.cpp:244) is a reference, so a move made for one nearby segment is
    // seen by the distance test of the next one (the same segment can come twice, once per grid
    // cell it crosses); and the closest point is `Line::distance_to_squared(pt, &closest)`
    // (WallToolPaths.cpp:251-252, Line.hpp:168 -> line_alg::distance_to_squared, Line.hpp:41-68:
    // `(a + t * v).cast<coord_t>()`), not Point::projection_onto. With `=0`: the copy of `pt`
    // taken once and `project_onto_segment`, the arm until R945.
    let fixself_pin = crate::faithful_gate("ARACHNE_FIXSELF_PIN");
    // WallToolPaths.cpp:240
    let n = thiss.len();
    // WallToolPaths.cpp:241
    for poly_idx in 0..n {
        // WallToolPaths.cpp:242
        let pathlen = thiss[poly_idx].len();
        // WallToolPaths.cpp:243
        for point_idx in 0..pathlen {
            // WallToolPaths.cpp:244  Point &pt = thiss[poly_idx][point_idx];
            let pt0 = thiss[poly_idx][point_idx];
            // WallToolPaths.cpp:245  for (const auto &line : query_grid->getNearby(pt, epsilon))
            let nearby = query_grid.get_nearby(pt0, epsilon);
            for line in nearby.iter() {
                // WallToolPaths.cpp:244: `pt` is the live point (a reference)
                let pt = if fixself_pin { thiss[poly_idx][point_idx] } else { pt0 };
                // WallToolPaths.cpp:246
                let line_next_idx = (line.point_idx + 1) % thiss[line.poly_idx].len();
                // WallToolPaths.cpp:247-248
                if poly_idx == line.poly_idx && (point_idx == line.point_idx || point_idx == line_next_idx) {
                    continue;
                }

                // WallToolPaths.cpp:250  const Line segment(thiss[line.poly_idx][line.point_idx], thiss[line.poly_idx][line_next_idx]);
                let seg_a = thiss[line.poly_idx][line.point_idx];
                let seg_b = thiss[line.poly_idx][line_next_idx];
                // WallToolPaths.cpp:251-252  segment.distance_to_squared(pt, &segment_closest_point);
                let segment_closest_point = if fixself_pin {
                    let mut closest = Point::new(0, 0);
                    crate::geometry::line_alg::distance_to_squared(
                        &crate::geometry::Line::new(seg_a, seg_b),
                        &pt,
                        &mut closest,
                    );
                    closest
                } else {
                    pt.project_onto_segment(seg_a, seg_b)
                };

                // WallToolPaths.cpp:254
                if half_epsilon_sqrd as i128 >= (pt - segment_closest_point).length_squared() {
                    // WallToolPaths.cpp:255  const Point &other = thiss[poly_idx][(point_idx + 1) % pathlen];
                    let other = thiss[poly_idx][(point_idx + 1) % pathlen];
                    // WallToolPaths.cpp:256
                    let vec = if linear_alg2d::point_is_left_of_line(other, seg_a, seg_b) > 0 {
                        seg_b - seg_a
                    } else {
                        seg_a - seg_b
                    };
                    // WallToolPaths.cpp:257-258  asserts on overflow (no-op in release)
                    debug_assert!(sqr_f64(vec.x as f64) < i64::MAX as f64);
                    debug_assert!(sqr_f64(vec.y as f64) < i64::MAX as f64);
                    // WallToolPaths.cpp:259  const int64_t len = vec.norm();
                    let len: i64 = vec.length() as i64;
                    // WallToolPaths.cpp:260-261
                    let mpt = &mut thiss[poly_idx][point_idx];
                    if fixself_pin && len == 0 {
                        // A segment of two equal points (a repeated vertex) gives `len == 0`: the
                        // pin's int64 division by zero is undefined, and the oracle (clang, arm64)
                        // compiles it to `sdiv`, which yields 0, so the point does not move.
                        continue;
                    }
                    mpt.x += (-(vec.y as i64) * move_dist) / len;
                    mpt.y += ((vec.x as i64) * move_dist) / len;
                }
            }
        }
    }

    // WallToolPaths.cpp:267  ClipperLib::SimplifyPolygons(ClipperUtils::PolygonsProvider(thiss));
    *thiss = clipper_simplify_polygons(thiss);
}

/*
 * Removes overlapping consecutive line segments which don't delimit a positive area.
 */
/// WallToolPaths.cpp:273  void removeDegenerateVerts(Polygons &thiss)
pub fn remove_degenerate_verts(thiss: &mut Polygons) {
    // isDegenerate lambda — WallToolPaths.cpp:279-283
    let is_degenerate = |last: Point, now: Point, next: Point| -> bool {
        let last_line = now - last;
        let next_line = next - now;
        last_line.dot(&next_line) == -1 * (last_line.length() as i128 * next_line.length() as i128) as i128
    };

    // WallToolPaths.cpp:275
    let mut poly_idx = 0usize;
    while poly_idx < thiss.len() {
        // WallToolPaths.cpp:277
        let mut result = Polygon::new();
        // WallToolPaths.cpp:284
        let mut is_changed = false;
        // WallToolPaths.cpp:285
        let poly_size = thiss[poly_idx].len();
        for idx in 0..poly_size {
            // WallToolPaths.cpp:286
            let last = if result.len() == 0 {
                *thiss[poly_idx].points.last().unwrap()
            } else {
                *result.points.last().unwrap()
            };
            // WallToolPaths.cpp:287-288
            if idx + 1 == poly_size && result.len() == 0 {
                break;
            }

            // WallToolPaths.cpp:290
            let next = if idx + 1 == poly_size {
                result[0]
            } else {
                thiss[poly_idx][idx + 1]
            };
            // WallToolPaths.cpp:291
            if is_degenerate(last, thiss[poly_idx][idx], next) {
                // lines are in the opposite direction
                // don't add vert to the result
                // WallToolPaths.cpp:293
                is_changed = true;
                // WallToolPaths.cpp:294-295
                while result.len() > 1
                    && is_degenerate(result[result.len() - 2], *result.points.last().unwrap(), next)
                {
                    result.points.pop();
                }
            } else {
                // WallToolPaths.cpp:297
                result.points.push(thiss[poly_idx][idx]);
            }
        }

        // WallToolPaths.cpp:301-308
        if is_changed {
            if result.len() > 2 {
                thiss[poly_idx] = result;
            } else {
                thiss.remove(poly_idx);
                continue; // effectively the next iteration has the same poly_idx
            }
        }
        poly_idx += 1;
    }
}

/// WallToolPaths.cpp:312  void removeSmallAreas(Polygons &thiss, const double min_area_size, const bool remove_holes)
pub fn remove_small_areas(thiss: &mut Polygons, min_area_size: f64, remove_holes: bool) {
    // to_path lambda + ClipperLib::Area == signed polygon area. Polygon::area() returns the same.
    // WallToolPaths.cpp:314-319

    // WallToolPaths.cpp:321  auto new_end = thiss.end();
    let mut new_end = thiss.len();
    if remove_holes {
        // WallToolPaths.cpp:322-331
        let mut it = 0usize;
        while it < new_end {
            // All polygons smaller than target are removed by replacing them with a polygon from the back of the vector.
            if thiss[it].area().abs() < min_area_size {
                new_end -= 1;
                thiss[it] = thiss[new_end].clone();
                continue; // Don't increment the iterator such that the polygon just swapped in is checked next.
            }
            it += 1;
        }
    } else {
        // For each polygon, computes the signed area, move small outlines at the end of the vector and keep pointer on small holes
        // WallToolPaths.cpp:334
        let mut small_holes: Vec<Polygon> = Vec::new();
        // WallToolPaths.cpp:335
        let mut it = 0usize;
        while it < new_end {
            let area = thiss[it].area();
            // WallToolPaths.cpp:336
            if area.abs() < min_area_size {
                // WallToolPaths.cpp:337
                if area >= 0.0 {
                    // WallToolPaths.cpp:338-344
                    new_end -= 1;
                    if it < new_end {
                        thiss.swap(new_end, it);
                        continue;
                    } else {
                        // Don't self-swap the last Path
                        break;
                    }
                } else {
                    // WallToolPaths.cpp:346
                    small_holes.push(thiss[it].clone());
                }
            }
            it += 1;
        }

        // Removes small holes that have their first point inside one of the removed outlines
        // Iterating in reverse ensures that unprocessed small holes won't be moved
        // WallToolPaths.cpp:354
        let removed_outlines_start = new_end;
        // WallToolPaths.cpp:355  for (auto hole_it = small_holes.rbegin(); hole_it < small_holes.rend(); hole_it++)
        for hole_it in (0..small_holes.len()).rev() {
            // WallToolPaths.cpp:356  for (auto outline_it = removed_outlines_start; outline_it < thiss.end(); outline_it++)
            for outline_it in removed_outlines_start..thiss.len() {
                // WallToolPaths.cpp:357  if (Polygon(*outline_it).contains(*hole_it->begin()))
                if thiss[outline_it].contains(&small_holes[hole_it].points[0]) {
                    // WallToolPaths.cpp:358-360
                    new_end -= 1;
                    small_holes[hole_it] = thiss[new_end].clone();
                    break;
                }
            }
        }
    }
    // WallToolPaths.cpp:363  thiss.resize(new_end-thiss.begin());
    thiss.truncate(new_end);
}

/// WallToolPaths.cpp:366  void removeColinearEdges(Polygon &poly, const double max_deviation_angle)
pub fn remove_colinear_edges_polygon(poly: &mut Polygon, max_deviation_angle: f64) {
    // TODO: Can be made more efficient (for example, use pointer-types for process-/skip-indices, so we can swap them without copy).
    // WallToolPaths.cpp:369
    let mut num_removed_in_iteration: usize;
    // WallToolPaths.cpp:370  do {
    loop {
        // WallToolPaths.cpp:371
        num_removed_in_iteration = 0;
        // WallToolPaths.cpp:372
        let mut process_indices: Vec<bool> = vec![true; poly.points.len()];

        // WallToolPaths.cpp:374
        let mut go = true;
        // WallToolPaths.cpp:375
        while go {
            // WallToolPaths.cpp:376
            go = false;

            // WallToolPaths.cpp:378-379
            let pathlen = poly.len();
            // WallToolPaths.cpp:380-381
            if pathlen <= 3 {
                return;
            }

            // WallToolPaths.cpp:383
            let mut skip_indices: Vec<bool> = vec![false; poly.points.len()];

            // WallToolPaths.cpp:385
            let mut new_path = Polygon::new();
            // WallToolPaths.cpp:386
            let mut point_idx = 0usize;
            while point_idx < pathlen {
                // Don't iterate directly over process-indices, but do it this way, because there are points _in_ process-indices that should nonetheless be skipped:
                // WallToolPaths.cpp:389-392
                if !process_indices[point_idx] {
                    new_path.points.push(poly[point_idx]);
                    point_idx += 1;
                    continue;
                }

                // Should skip the last point for this iteration if the old first was removed (which can be seen from the fact that the new first was skipped):
                // WallToolPaths.cpp:395-400
                if point_idx == (pathlen - 1) && skip_indices[0] {
                    skip_indices[new_path.len()] = true;
                    go = true;
                    new_path.points.push(poly[point_idx]);
                    break;
                }

                // WallToolPaths.cpp:402-404
                let prev = poly[(point_idx + pathlen - 1) % pathlen];
                let pt = poly[point_idx];
                let next = poly[(point_idx + 1) % pathlen];

                // WallToolPaths.cpp:406  [0 : 2 * pi]
                // R945/R946: faithful_gate ARACHNE_COLINEAR_ANGLE_F32 (on unless `=0`; an opt-in gate in R945,
                // byte-neutral on the three fixtures in R946). `angle` is a `float` and the pin maps it with
                // `float(M_PI)` in single precision (`angle -= float(M_PI)`, WallToolPaths.cpp:406-407), then
                // compares the float with the double limits; `=0` subtracts the double pi, the arm until R944.
                let colinear_f32 = crate::faithful_gate("ARACHNE_COLINEAR_ANGLE_F32");
                let mut angle = if colinear_f32 {
                    let mut angle_f = linear_alg2d::get_angle_left(prev, pt, next);
                    let pi_f = std::f64::consts::PI as f32;
                    if angle_f >= pi_f {
                        angle_f -= pi_f;
                    }
                    angle_f as f64
                } else {
                    linear_alg2d::get_angle_left(prev, pt, next) as f64
                };
                // WallToolPaths.cpp:407  map [pi : 2 * pi] to [0 : pi]
                if !colinear_f32 && angle >= std::f64::consts::PI {
                    angle -= std::f64::consts::PI;
                }

                // Check if the angle is within limits for the point to 'make sense', given the maximum deviation.
                // If the angle indicates near-parallel segments ignore the point 'pt'
                // WallToolPaths.cpp:411-419
                if angle > max_deviation_angle && angle < std::f64::consts::PI - max_deviation_angle {
                    new_path.points.push(pt);
                } else if point_idx != (pathlen - 1) {
                    // Skip the next point, since the current one was removed:
                    skip_indices[new_path.len()] = true;
                    go = true;
                    new_path.points.push(next);
                    point_idx += 1;
                }
                point_idx += 1;
            }
            // WallToolPaths.cpp:421
            let old_len = pathlen;
            *poly = new_path;
            // WallToolPaths.cpp:422
            num_removed_in_iteration += old_len - poly.points.len();

            // WallToolPaths.cpp:424-425
            process_indices.clear();
            process_indices.extend_from_slice(&skip_indices);
        }

        // WallToolPaths.cpp:427  } while (num_removed_in_iteration > 0);
        if num_removed_in_iteration == 0 {
            break;
        }
    }
}

/// WallToolPaths.cpp:430  void removeColinearEdges(Polygons &thiss, const double max_deviation_angle = 0.0005)
pub fn remove_colinear_edges(thiss: &mut Polygons, max_deviation_angle: f64) {
    // WallToolPaths.cpp:432
    let mut p: i64 = 0;
    while p < thiss.len() as i64 {
        // WallToolPaths.cpp:433
        remove_colinear_edges_polygon(&mut thiss[p as usize], max_deviation_angle);
        // WallToolPaths.cpp:434-437
        if thiss[p as usize].len() < 3 {
            thiss.remove(p as usize);
            p -= 1;
        }
        p += 1;
    }
}

/// WallToolPaths.cpp:650  template<typename T> bool shorterThan(const T &shape, const coord_t check_length)
/// Instantiated for `ExtrusionLine` in `removeSmallLines`.
fn shorter_than(shape: &ExtrusionLine, check_length: Coord) -> bool {
    // WallToolPaths.cpp:652
    if shape.junctions.is_empty() {
        return true;
    }
    let mut p0 = &shape.junctions[shape.junctions.len() - 1].p;
    // WallToolPaths.cpp:653
    let mut length: i64 = 0;
    // WallToolPaths.cpp:654
    for p1 in shape.junctions.iter() {
        // WallToolPaths.cpp:655
        length += (*p0 - p1.p).length() as i64;
        // WallToolPaths.cpp:656-657
        if length >= check_length {
            return false;
        }
        p0 = &p1.p;
    }
    // WallToolPaths.cpp:660
    true
}

// ===========================================================================
// ClipperLib::SimplifyPolygons port. Used by fix_self_intersections.
// ===========================================================================

/// `ClipperLib::SimplifyPolygons(ClipperUtils::PolygonsProvider(thiss))` — performs a union of the
/// polygons with itself under the default (non-zero/even-odd-agnostic) fill rule, returning the
/// simplified `Polygons`. The crate's clipper backend exposes this via `union_polygons_ex` →
/// flatten to `Polygons`.
/// FIDELITY-NOTE(F1): geo-clipper approximation vs C++ ClipperLib — ClipperLib uses EvenOdd fill
/// internally for SimplifyPolygons, but the crate's `union_polygons_ex` uses the geo backend
/// (non-zero, fixed scale 1000) rather than ClipperLib at coord_t integer precision.
fn clipper_simplify_polygons(thiss: &Polygons) -> Polygons {
    // ARACHNE_FIXSELF_DISCARD (on): WallToolPaths.cpp:225 and 265 call
    // `ClipperLib::SimplifyPolygons(PolygonsProvider(thiss));` and drop what it
    // returns — the function hands back new Paths (clipper.hpp:559-566) and
    // does not touch its argument. So fixSelfIntersections leaves the polygons
    // as its point moves left them: same rings, same order, same start points.
    // =0 replaces them by their union, as before.
    if crate::faithful_gate("ARACHNE_FIXSELF_DISCARD") {
        return thiss.clone();
    }
    // R725 — with the prep offset on the coord_t path, `p0`/`p1` become
    // bit-identical (92/94) and the 1 um snap is RE-INTRODUCED here, at `p2`
    // (0/94): `fixSelfIntersections` is pure integer arithmetic apart from this
    // trailing SimplifyPolygons. Native calls ClipperLib::SimplifyPolygons at
    // coord_t precision; `union_polygons_ex` is the geo backend at fixed scale
    // 1000, exactly as the FIDELITY-NOTE above says.
    if crate::faithful_gate("ARACHNE_PREP_CLIB") {
        // fill_type 0 = EvenOdd, which is what ClipperLib::SimplifyPolygons uses.
        return expolygons_to_polygons(&clipper_utils::union_ex_clib(thiss, 0));
    }
    let ex = clipper_utils::union_polygons_ex(thiss);
    expolygons_to_polygons(&ex)
}

/// Flatten `ExPolygons` into `Polygons` (contour followed by holes), matching
/// `to_polygons(const ExPolygons&)` in ClipperUtils.
fn expolygons_to_polygons(ex: &[ExPolygon]) -> Polygons {
    let mut out: Polygons = Vec::new();
    for e in ex.iter() {
        out.push(e.contour.clone());
        for h in e.holes.iter() {
            out.push(h.clone());
        }
    }
    out
}

thread_local! {
    /// R943 probe (PA_L, diagnostic only): the layer process_arachne is on when its PA_L range names it,
    /// else -1; set by perimeter_generator.rs, read by pa_wc / pa_wcr below.
    pub static PA_LAYER: std::cell::Cell<i64> = const { std::cell::Cell::new(-1) };
}
/// R943 probe: the WallContourMarkedWidth lines of `toolpaths` (lines, junctions, sums, closed count), in
/// the format of the pin's twin (target/parity-work/d/pa/WallToolPaths_pa.cpp).
fn pa_wc(tag: &str, tps: &[VariableWidthLines]) {
    let l = PA_LAYER.with(|c| c.get());
    if l < 0 {
        return;
    }
    let (mut n, mut np, mut nc, mut sx, mut sy) = (0usize, 0usize, 0usize, 0i64, 0i64);
    for inset in tps {
        for line in inset {
            if line.junctions.first().map(|j| j.w != WALL_CONTOUR_MARKED_WIDTH).unwrap_or(true) {
                continue;
            }
            n += 1;
            if line.is_closed {
                nc += 1;
            }
            for j in &line.junctions {
                np += 1;
                sx += j.p.x;
                sy += j.p.y;
            }
        }
    }
    eprintln!("BOI {} L={} n={} np={} sx={} sy={} x={:.9}", tag, l, n, np, sx, sy, nc as f64);
}
/// R943 probe: the other (non-contour) lines of `toolpaths`: lines, junctions, sums, sum of widths.
fn pa_wa(tag: &str, tps: &[VariableWidthLines]) {
    let l = PA_LAYER.with(|c| c.get());
    if l < 0 {
        return;
    }
    let (mut n, mut np, mut sx, mut sy, mut sw) = (0usize, 0usize, 0i64, 0i64, 0i64);
    for inset in tps {
        for line in inset {
            if line.junctions.first().map(|j| j.w == WALL_CONTOUR_MARKED_WIDTH).unwrap_or(true) {
                continue;
            }
            n += 1;
            for j in &line.junctions {
                np += 1;
                sx += j.p.x;
                sy += j.p.y;
                sw += j.w as i64;
            }
        }
    }
    eprintln!("BOI {} L={} n={} np={} sx={} sy={} x={}", tag, l, n, np, sx, sy, sw);
}
fn pa_wcr(tag: &str, pp: &Polygons) {
    let l = PA_LAYER.with(|c| c.get());
    if l < 0 {
        return;
    }
    let (mut np, mut sx, mut sy) = (0usize, 0i64, 0i64);
    for p in pp {
        for q in p.points() {
            np += 1;
            sx += q.x;
            sy += q.y;
        }
    }
    eprintln!("BOI {} L={} n={} np={} sx={} sy={} x=0", tag, l, pp.len(), np, sx, sy);
    if std::env::var("PAP").ok().as_deref() == Some(format!("{}:{}", tag, l).as_str()) {
        for (i, p) in pp.iter().enumerate() {
            for q in p.points() {
                eprintln!("PAP {} {} {}", i, q.x, q.y);
            }
        }
    }
}

/// `union_(const Polygons&)` — NonZero fill. ClipperUtils.cpp.
fn union_polygons(subject: &Polygons) -> Polygons {
    // ARACHNE_UNION_FLAT (on): `union_(const Polygons &)` is one
    // clipper_do<Paths>(ctUnion, …, pftNonZero) with the paths as Clipper
    // returns them (ClipperUtils.cpp `_clipper`), not union_ex flattened: no
    // second union and no PolyTree order. =0 keeps the latter.
    if crate::faithful_gate("ARACHNE_UNION_FLAT") {
        return clipper_utils::union_flat_clib(subject);
    }
    // R725 — same class as `clipper_simplify_polygons`: native `union_()` is
    // ClipperLib NonZero at coord_t precision, not the geo backend.
    if crate::faithful_gate("ARACHNE_PREP_CLIB") {
        return expolygons_to_polygons(&clipper_utils::union_ex_clib(subject, 1));
    }
    expolygons_to_polygons(&clipper_utils::union_polygons_ex(subject))
}

/// `area(const Polygons&)` — Polygon.hpp:132.
fn area_polygons(polys: &Polygons) -> f64 {
    geom_area_polygons(polys)
}

/// `offset(const Polygons&, const float)` — ClipperUtils. Default jtMiter, mitre-limit 3.
/// FIDELITY-NOTE(F1): geo-clipper approximation vs C++ ClipperLib — offset is computed via the
/// geo backend (fixed scale 1000) rather than ClipperLib at coord_t integer precision.
fn offset_polygons(polygons: &Polygons, delta: Coord) -> Polygons {
    // R724 — this is where the Arachne fill divergence is CREATED. The AGEN
    // bisect fingerprinted all seven stages of `generate()` on both engines:
    // `prepared_outline` already differs on 93/93 shared-input records (0%
    // coordinate agreement) before the Voronoi runs. On the 4-vertex reproducer
    // C++ returns the outline UNCHANGED through the epsilon round-trip
    // (sx=4543154, sy=12 — exactly the input) while the geo backend returned
    // sx=4543000, sy=0: every vertex snapped to the 1 um grid the FIDELITY-NOTE
    // below names. Native runs ClipperOffset at coord_t (10 nm) precision and
    // does NOT pre-union.
    // SHIPPED ON @R725. R724 measured this arm ALONE as insufficient and parked
    // it; R725 split the prep chain into its nine steps and found why — the
    // offset fix IS correct (p0/p1 go 0/94 -> 92/94), and the 1 um snap is
    // RE-INTRODUCED at p2 by the trailing SimplifyPolygons inside
    // fixSelfIntersections, then again by the final union_. With all three on
    // the coord_t path the whole chain is bit-identical: p0-p7 92/94 and
    // `prepared_outline` 91/93, against 0/94 and 0/93 before.
    // R803 — the ring START matters. AGEN's Σx/Σy fingerprints are rotation-
    // invariant, so R725 could not see that the raw-paths arm below returns the
    // native point SET rotated (lid-4 benchy-arachne: rotation 94 of 153). The
    // next step, `simplify`, walks from index 0 and keeps a different vertex
    // subset (70 v 71), which then feeds a different Voronoi diagram — the
    // "arachne first-order fork" R772-R781 chased. Native `offset(Polygons)`
    // is raw_offset + clipper_union<Paths>/shrink_paths<Paths>, whose
    // BuildResult decides the start vertex; run exactly that.
    if crate::faithful_gate("ARACHNE_PREP_OFFSET_PATHS") {
        return clipper_utils::offset_polygons_clib(
            polygons,
            (delta as f32) as f64,
            clipper_utils::OffsetJoinType::Miter,
        );
    }
    if crate::faithful_gate("ARACHNE_PREP_CLIB") {
        // native: `Polygons offset(const Polygons&, const float delta)` —
        // ClipperOffset, jtMiter/ML3, raw paths out, no union reconstruction.
        // Each input path is offset independently, so each Polygon becomes its
        // own single-contour ExPolygon rather than being unioned first.
        let exs: Vec<crate::geometry::ExPolygon> = polygons
            .iter()
            .map(|p| crate::geometry::ExPolygon {
                contour: p.clone(),
                holes: Vec::new(),
            })
            .collect();
        return clipper_utils::offset_expolygons_clib_raw_scaled(
            &exs,
            delta as CoordF,
            clipper_utils::OffsetJoinType::Miter,
        );
    }
    // FIDELITY-NOTE(F1): geo-clipper approximation — offset via the geo backend
    // (fixed scale 1000) rather than ClipperLib at coord_t integer precision.
    let ex = clipper_utils::union_polygons_ex(polygons);
    let off = clipper_utils::offset_expolygons(
        &ex,
        delta as CoordF * crate::libslic3r::scaling_factor(),
        clipper_utils::OffsetJoinType::Miter,
    );
    expolygons_to_polygons(&off)
}

// ===========================================================================
// LineLoc grid types for getRegionOrder — WallToolPaths.cpp:847-866
// ===========================================================================

/// WallToolPaths.cpp:847-851  struct LineLoc { ExtrusionJunction j; const ExtrusionLine *line; };
/// The `line` pointer is represented as an index into the `input` slice to stay borrow-safe.
#[derive(Debug, Clone, Copy)]
pub struct LineLoc {
    pub j: ExtrusionJunction,
    pub line_idx: usize,
}

/// WallToolPaths.cpp:852-855  struct Locator { Point operator()(const LineLoc &elem) { return elem.j.p; } };
#[derive(Debug, Clone, Copy, Default)]
pub struct LineLocLocator;

impl LocatorTrait<LineLoc> for LineLocLocator {
    fn locate(&self, elem: &LineLoc) -> Point {
        elem.j.p
    }
}

impl WallToolPaths {
    /// WallToolPaths.cpp:26-42  WallToolPaths::WallToolPaths(...)
    pub fn new(
        outline: Polygons,
        bead_width_0: Coord,
        bead_width_x: Coord,
        inset_count: usize,
        wall_0_inset: Coord,
        layer_height: CoordF,
        params: WallToolPathsParams,
    ) -> Self {
        Self {
            // WallToolPaths.cpp:28
            outline,
            // WallToolPaths.cpp:29
            bead_width_0,
            // WallToolPaths.cpp:30
            bead_width_x,
            // WallToolPaths.cpp:31
            inset_count,
            // WallToolPaths.cpp:32
            wall_0_inset,
            // WallToolPaths.cpp:33
            layer_height,
            // WallToolPaths.cpp:34
            print_thin_walls: FILL_OUTLINE_GAPS,
            // WallToolPaths.cpp:35  min_feature_size(scaled<coord_t>(params.min_feature_size))
            min_feature_size: scaled_float(params.min_feature_size),
            // WallToolPaths.cpp:36  min_bead_width(scaled<coord_t>(params.min_bead_width))
            min_bead_width: scaled_float(params.min_bead_width),
            // WallToolPaths.cpp:37  small_area_length(static_cast<double>(bead_width_0) / 2.)
            small_area_length: bead_width_0 as f64 / 2.0,
            // WallToolPaths.cpp:38  wall_transition_filter_deviation(scaled<coord_t>(params.wall_transition_filter_deviation))
            wall_transition_filter_deviation: scaled_float(params.wall_transition_filter_deviation),
            // WallToolPaths.cpp:39
            toolpaths_generated: false,
            toolpaths: Vec::new(),
            inner_contour: Vec::new(),
            first_wall_contour: Vec::new(),
            // WallToolPaths.cpp:40
            m_params: params,
            // WallToolPaths.hpp:146
            enable_hole_compensation: false,
            // WallToolPaths.hpp:147
            hole_indices: Vec::new(),
        }
    }

    /// WallToolPaths.cpp:44-48  void WallToolPaths::EnableHoleCompensation(bool enable_, const std::vector<int>& hole_indices_)
    pub fn enable_hole_compensation(&mut self, enable: bool, hole_indices: Vec<i32>) {
        // WallToolPaths.cpp:46
        self.enable_hole_compensation = enable;
        // WallToolPaths.cpp:47
        self.hole_indices = hole_indices;
    }

    /// WallToolPaths.cpp:441-550  const std::vector<VariableWidthLines> &WallToolPaths::generate()
    pub fn generate(&mut self) -> &Vec<VariableWidthLines> {
        // WallToolPaths.cpp:443-444
        if self.inset_count < 1 {
            return &self.toolpaths;
        }

        // R724 — fingerprint the ctor's outline ONCE, before any borrow of
        // self.toolpaths, so every AGEN line self-identifies and joins exactly
        // to the ARWTP records (which key on the same iv/ix/iy).
        let agen_orig = if crate::probe_enabled("AGEN") || crate::probe_enabled("PA_PRS") {
            agen_fp(&self.outline)
        } else {
            (0usize, 0i64, 0i64)
        };
        let agen_ic = self.inset_count;
        // R803 AWST_SX=<Σx of the ctor outline>: full junction dump after every
        // post-processing stage for ONE signature-matched call (cpp twin: same name).
        let awst: bool = std::env::var("AWST_SX")
            .ok()
            .and_then(|v| v.parse::<i64>().ok())
            .is_some_and(|want| want == agen_fp(&self.outline).1);
        AWST_ON.with(|c| c.set(awst));

        // R774 AWIN — per-call WTP INPUT checksum (mirrors [CPP-AWIN]): pins
        // the surfaces where the pre-WTP chain forks despite byte-exact
        // perimeter inputs.
        if crate::probe_enabled("AWIN") {
            let (n, sx, sy) = agen_fp(&self.outline);
            eprintln!(
                "AWIN np={} pts={} sx={} sy={} bw0={} bwx={} ic={}",
                self.outline.len(),
                n,
                sx,
                sy,
                self.bead_width_0,
                self.bead_width_x,
                self.inset_count
            );
            // R775 — full-coordinate dump of a signature-matched outline, for
            // standalone repro of ST crashes (AWINDUMP=<sx> match).
            if let Ok(want) = std::env::var("AWINDUMP") {
                if want.parse::<i64>() == Ok(sx) {
                    for p in &self.outline {
                        let pts: Vec<String> =
                            p.points.iter().map(|q| format!("{},{}", q.x(), q.y())).collect();
                        eprintln!("AWINDUMP {}", pts.join(";"));
                    }
                }
            }
            // R775 — on-panic dump of the outline the CRASHING thread was
            // processing (a plain "last AWIN line" is scrambled by rayon).
            {
                use std::cell::RefCell;
                use std::sync::Once;
                thread_local! {
                    static LAST_OUTLINE: RefCell<String> = const { RefCell::new(String::new()) };
                }
                let mut s = format!("bw0={} bwx={} ic={} w0i={} lh={}", self.bead_width_0, self.bead_width_x, self.inset_count, self.wall_0_inset, self.layer_height);
                for p in &self.outline {
                    s.push(' ');
                    let pts: Vec<String> =
                        p.points.iter().map(|q| format!("{},{}", q.x(), q.y())).collect();
                    s.push_str(&pts.join(";"));
                }
                LAST_OUTLINE.with(|l| *l.borrow_mut() = s);
                static HOOK: Once = Once::new();
                HOOK.call_once(|| {
                    let prev = std::panic::take_hook();
                    std::panic::set_hook(Box::new(move |info| {
                        LAST_OUTLINE.with(|l| {
                            eprintln!("AWINPANIC {}", l.borrow());
                        });
                        prev(info);
                    }));
                });
            }
        }

        // WallToolPaths.cpp:446
        let original_outline_size = self.outline.len();
        // WallToolPaths.cpp:447
        let mut outline_size_change = false;
        // Lambda for checking size changes — WallToolPaths.cpp:449-451
        // (inlined below where used)

        // WallToolPaths.cpp:453
        let smallest_segment: Coord = self.m_params.wall_maximum_resolution;
        // WallToolPaths.cpp:454
        let allowed_distance: Coord = self.m_params.wall_maximum_deviation;
        // WallToolPaths.cpp:455
        let epsilon_offset: Coord = (allowed_distance / 2) - 1;
        // WallToolPaths.cpp:456
        // R945: faithful_gate ARACHNE_TRANSITION_ANGLE_F32 (on unless `=0`). `wall_transition_angle`
        // is a `float` (WallToolPaths.hpp:29), so the call is `deg2rad<float>` (Geometry.hpp:295):
        // `float(PI) * angle / float(180.0)` in single precision, widened to the `double`
        // `transitioning_angle`. For 10 degrees that is 0.17453293502 against the double 0.17453292520,
        // which moves the markings of discretize_parabola (VoronoiUtils.cpp:140-146) by a unit. With
        // `=0`: the double conversion, the arm until R944.
        let transitioning_angle: f64 = if crate::faithful_gate("ARACHNE_TRANSITION_ANGLE_F32") {
            ((std::f64::consts::PI as f32) * self.m_params.wall_transition_angle / 180.0f32) as f64
        } else {
            deg2rad(self.m_params.wall_transition_angle as f64)
        };
        // R550: the six resolved params, deduped, mirroring [CPP-WTPPARAMS].
        if crate::probe_enabled("WTPPARAMS") {
            use std::collections::BTreeSet;
            use std::sync::Mutex;
            static SEEN: Mutex<Option<BTreeSet<String>>> = Mutex::new(None);
            let line = format!(
                "min_bead_width={:.6} min_feature_size={:.6} wall_transition_length={:.6} \
                 wall_transition_angle={:.6}(deg) -> {:.9}(rad) \
                 wall_transition_filter_deviation={:.6} wall_distribution_count={}",
                self.m_params.min_bead_width,
                self.m_params.min_feature_size,
                self.m_params.wall_transition_length,
                self.m_params.wall_transition_angle,
                transitioning_angle,
                self.m_params.wall_transition_filter_deviation,
                self.m_params.wall_distribution_count,
            );
            if let Ok(mut g) = SEEN.lock() {
                if g.get_or_insert_with(BTreeSet::new).insert(line.clone()) {
                    eprintln!("[WTPPARAMS] {line}");
                }
            }
        }
        // WallToolPaths.cpp:457  (consumed by the blocked SkeletalTrapezoidation wall_maker)
        #[inline]
        fn _discretization_step_size() -> Coord {
            scaled_c(0.8)
        }

        // Simplify outline for boost::voronoi consumption. Absolutely no self intersections or near-self intersections allowed:
        // WallToolPaths.cpp:461
        polyprobe("0 outline", &self.outline);
        // R562 AREAPROBE: R561 found that 49.6% of our `generate()` calls end at
        // the `area <= 0` return below against C++'s 18.3%. Record the area after
        // EVERY step of this chain so a failure can be attributed to the step that
        // zeroes it (R536), and so "arrived empty" can be separated from "a step
        // killed it" (R511). Off by default; the area calls are not free.
        let ap = crate::probe_enabled("AREAPROBE");
        let mut areas: Vec<f64> = Vec::new();
        // R563: time the chain, split by whether the input was empty, so the
        // ~25,400 calls R562 found arriving empty can be PRICED rather than
        // assumed cheap (R560). Only ticks when the probe is on.
        let ap_t0 = if ap { Some(std::time::Instant::now()) } else { None };
        if ap {
            areas.push(area_polygons(&self.outline));
        }
        polyprobe("0 input outline", &self.outline);
        let wtp_on = crate::probe_enabled("WTP");
        let wtp_key = if wtp_on {
            let (mut np, mut sx, mut sy) = (0usize, 0i64, 0i64);
            for p in &self.outline {
                for q in p.points() {
                    np += 1;
                    sx += q.x;
                    sy += q.y;
                }
            }
            let k = format!("k={}:{}:{}:{}", np, sx, sy, self.inset_count);
            eprintln!(
                "WTP {} in bw0={} bwx={} w0i={} lh={:.6} mfs={} mbw={} sal={:.3} wtfd={}",
                k, self.bead_width_0, self.bead_width_x, self.wall_0_inset, self.layer_height,
                self.min_feature_size, self.min_bead_width, self.small_area_length,
                self.wall_transition_filter_deviation
            );
            k
        } else {
            String::new()
        };
        let wtp_poly = |tag: &str, pp: &Polygons| {
            if !wtp_on {
                return;
            }
            let (mut np, mut sx, mut sy) = (0usize, 0i64, 0i64);
            let mut h: u64 = 1469598103934665603;
            for p in pp {
                h ^= 0xffff;
                h = h.wrapping_mul(1099511628211);
                for q in p.points() {
                    np += 1;
                    sx += q.x;
                    sy += q.y;
                    h ^= q.x as u64;
                    h = h.wrapping_mul(1099511628211);
                    h ^= q.y as u64;
                    h = h.wrapping_mul(1099511628211);
                }
            }
            eprintln!("WTP {} {} n={} np={} sx={} sy={} h={:x}", wtp_key, tag, pp.len(), np, sx, sy, h);
        };
        let wtp_tp = |tag: &str, tp: &Vec<VariableWidthLines>| {
            if !wtp_on {
                return;
            }
            let (mut nl, mut nj, mut jx, mut jy, mut jw) = (0i64, 0i64, 0i64, 0i64, 0i64);
            let mut h: u64 = 1469598103934665603;
            for ls in tp {
                for l in ls {
                    nl += 1;
                    h ^= 0xffff;
                    h = h.wrapping_mul(1099511628211);
                    for j in &l.junctions {
                        nj += 1;
                        jx += j.p.x;
                        jy += j.p.y;
                        jw += j.w as i64;
                        h ^= j.p.x as u64;
                        h = h.wrapping_mul(1099511628211);
                        h ^= j.p.y as u64;
                        h = h.wrapping_mul(1099511628211);
                        h ^= (j.w as i64) as u64;
                        h = h.wrapping_mul(1099511628211);
                    }
                }
            }
            eprintln!("WTP {} {} nl={} nj={} jx={} jy={} jw={} h={:x}", wtp_key, tag, nl, nj, jx, jy, jw, h);
        };
        let mut prepared_outline = offset_polygons(
            &offset_polygons(
                &offset_polygons(&self.outline, -epsilon_offset),
                epsilon_offset * 2,
            ),
            -epsilon_offset,
        );
        polyprobe("1 after triple offset", &prepared_outline);
        wtp_poly("p0", &prepared_outline);
        agen_dump_poly("p0", agen_orig, &prepared_outline, agen_ic);
        awst_poly("p0", awst, &prepared_outline);
        if ap {
            areas.push(area_polygons(&prepared_outline));
        }
        // WallToolPaths.cpp:462  update_outline_size_change(prepared_outline);
        outline_size_change |= original_outline_size != prepared_outline.len();

        // WallToolPaths.cpp:470-477  process_with_size_check(...) — operation then size check.
        simplify_polygons(&mut prepared_outline, smallest_segment, allowed_distance);
        polyprobe("2 after simplify", &prepared_outline);
        agen_dump_poly("p1", agen_orig, &prepared_outline, agen_ic);
        awst_poly("p1", awst, &prepared_outline);
        if ap {
            areas.push(area_polygons(&prepared_outline));
        }
        outline_size_change |= original_outline_size != prepared_outline.len();

        fix_self_intersections(epsilon_offset, &mut prepared_outline);
        polyprobe("3 after fixSelfIntersections", &prepared_outline);
        agen_dump_poly("p2", agen_orig, &prepared_outline, agen_ic);
        awst_poly("p2", awst, &prepared_outline);
        if ap {
            areas.push(area_polygons(&prepared_outline));
        }
        outline_size_change |= original_outline_size != prepared_outline.len();

        remove_degenerate_verts(&mut prepared_outline);
        polyprobe("4 after removeDegenerateVerts", &prepared_outline);
        agen_dump_poly("p3", agen_orig, &prepared_outline, agen_ic);
        awst_poly("p3", awst, &prepared_outline);
        if ap {
            areas.push(area_polygons(&prepared_outline));
        }
        outline_size_change |= original_outline_size != prepared_outline.len();

        remove_colinear_edges(&mut prepared_outline, 0.005);
        polyprobe("5 after removeColinearEdges", &prepared_outline);
        agen_dump_poly("p4", agen_orig, &prepared_outline, agen_ic);
        awst_poly("p4", awst, &prepared_outline);
        if ap {
            areas.push(area_polygons(&prepared_outline));
        }
        outline_size_change |= original_outline_size != prepared_outline.len();

        // Removing collinear edges may introduce self intersections, so we need to fix them again
        fix_self_intersections(epsilon_offset, &mut prepared_outline);
        polyprobe("3 after fixSelfIntersections", &prepared_outline);
        agen_dump_poly("p5", agen_orig, &prepared_outline, agen_ic);
        awst_poly("p5", awst, &prepared_outline);
        if ap {
            areas.push(area_polygons(&prepared_outline));
        }
        outline_size_change |= original_outline_size != prepared_outline.len();

        remove_degenerate_verts(&mut prepared_outline);
        polyprobe("4 after removeDegenerateVerts", &prepared_outline);
        agen_dump_poly("p6", agen_orig, &prepared_outline, agen_ic);
        awst_poly("p6", awst, &prepared_outline);
        if ap {
            areas.push(area_polygons(&prepared_outline));
        }
        outline_size_change |= original_outline_size != prepared_outline.len();

        remove_small_areas(
            &mut prepared_outline,
            self.small_area_length * self.small_area_length,
            false,
        );
        agen_dump_poly("p7", agen_orig, &prepared_outline, agen_ic);
        awst_poly("p7", awst, &prepared_outline);
        if ap {
            areas.push(area_polygons(&prepared_outline));
        }
        outline_size_change |= original_outline_size != prepared_outline.len();

        // The functions above could produce intersecting polygons that could cause a crash inside Arachne.
        // Applying Clipper union should be enough to get rid of this issue.
        // WallToolPaths.cpp:483
        wtp_poly("p7", &prepared_outline);
        prepared_outline = union_polygons(&prepared_outline);
        wtp_poly("p8", &prepared_outline);
        polyprobe("3 final prepared_outline", &prepared_outline);
        agen_dump_poly("p8", agen_orig, &prepared_outline, agen_ic);
        awst_poly("p8", awst, &prepared_outline);
        if ap {
            areas.push(area_polygons(&prepared_outline));
            let ns = ap_t0.map_or(0, |t| t.elapsed().as_nanos() as u64);
            areaprobe(&areas, self.outline.len(), ns);
        }
        // WallToolPaths.cpp:484
        outline_size_change |= original_outline_size != prepared_outline.len();

        // WallToolPaths.cpp:486-489
        if area_polygons(&prepared_outline) <= 0.0 {
            debug_assert!(self.toolpaths.is_empty());
            return &self.toolpaths;
        }

        // WallToolPaths.cpp:491  (consumed by the blocked SkeletalTrapezoidation wall_maker)
        let _apply_hole_compensation = self.enable_hole_compensation && !outline_size_change;

        // WallToolPaths.cpp:493
        let external_perimeter_extrusion_width = Flow::rounded_rectangle_extrusion_width_from_spacing(
            // `unscale<float>(bead_width_0)`: float(v) * float(SCALING_FACTOR).
            if crate::faithful_gate("UNSCALE_FLOAT") {
                crate::variable_width::unscale_float(self.bead_width_0 as f64) as f64
            } else {
                unscale(self.bead_width_0)
            },
            self.layer_height,
        );
        // WallToolPaths.cpp:494
        let _perimeter_extrusion_width = Flow::rounded_rectangle_extrusion_width_from_spacing(
            // `unscale<float>(bead_width_x)`: float(v) * float(SCALING_FACTOR).
            if crate::faithful_gate("UNSCALE_FLOAT") {
                crate::variable_width::unscale_float(self.bead_width_x as f64) as f64
            } else {
                unscale(self.bead_width_x)
            },
            self.layer_height,
        );

        // WallToolPaths.cpp:496
        let wall_transition_length: Coord = scaled_float(self.m_params.wall_transition_length);

        // WallToolPaths.cpp:498
        let wall_split_middle_threshold: f64 = (2.0 * unscaled(self.min_bead_width)
            / external_perimeter_extrusion_width
            - 1.0)
            .clamp(0.01, 0.99);
        // WallToolPaths.cpp:499
        let wall_add_middle_threshold: f64 =
            (unscaled(self.min_bead_width) / _perimeter_extrusion_width).clamp(0.01, 0.99);

        // WallToolPaths.cpp:501
        let wall_distribution_count = self.m_params.wall_distribution_count;
        // WallToolPaths.cpp:502
        let max_bead_count: Coord = if self.inset_count < (Coord::MAX / 2) as usize {
            (2 * self.inset_count) as Coord
        } else {
            Coord::MAX
        };
        // WallToolPaths.cpp:503-517
        let beading_strat = BeadingStrategyFactory::make_strategy(
            self.bead_width_0,
            self.bead_width_x,
            wall_transition_length,
            transitioning_angle,
            self.print_thin_walls,
            self.min_bead_width,
            self.min_feature_size,
            wall_split_middle_threshold,
            wall_add_middle_threshold,
            max_bead_count,
            self.wall_0_inset,
            wall_distribution_count,
            // minimum_variable_line_ratio (extra arg present in this crate's factory; C++ default).
            0.5,
        );
        // WallToolPaths.cpp:518
        let transition_filter_dist: Coord = scaled(100.0);
        // WallToolPaths.cpp:519
        let allowed_filter_deviation: Coord = self.wall_transition_filter_deviation;

        // WallToolPaths.cpp:520-532
        //   SkeletalTrapezoidation wall_maker(prepared_outline, *beading_strat, ...);
        //   wall_maker.generateToolpaths(toolpaths);
        // The Rust SkeletalTrapezoidation::new does not call construct_from_polygons
        // in its ctor (see skeletal_trapezoidation.rs), so the graph is built
        // explicitly after construction, mirroring the C++ ctor body
        // (constructFromPolygons(polys)).
        {
            use crate::arachne::skeletal_trapezoidation::SkeletalTrapezoidation;
            let mut wall_maker = SkeletalTrapezoidation::new(
                // WallToolPaths.cpp:524 *beading_strat
                &*beading_strat,
                // WallToolPaths.cpp:525 beading_strat->getTransitioningAngle()
                beading_strat.get_transitioning_angle(),
                // WallToolPaths.cpp:526 discretization_step_size
                _discretization_step_size(),
                // WallToolPaths.cpp:527 transition_filter_dist
                transition_filter_dist,
                // WallToolPaths.cpp:528 allowed_filter_deviation
                allowed_filter_deviation,
                // WallToolPaths.cpp:529 wall_transition_length (beading_propagation_transition_dist)
                wall_transition_length,
                // WallToolPaths.cpp:530 apply_hole_compensation
                _apply_hole_compensation,
                // WallToolPaths.cpp:531 hole_indices
                self.hole_indices.clone(),
            );
            // C++ ctor body: constructFromPolygons(polys) — here `polys` is the
            // prepared_outline argument the C++ ctor receives at WallToolPaths.cpp:522.
            agen_dump_poly("prep", agen_orig, &prepared_outline, agen_ic);
            agenpts_poly("prep", agen_orig, &prepared_outline, agen_ic);
            // R1023 probe ARA_CASE (with PA_L, diagnostic only): the inputs of this
            // SkeletalTrapezoidation in the format the generator
            // tests/data/skeletal_trapezoidation_toolpaths/gen.cpp reads.
            if crate::probe_enabled("ARA_CASE") && PA_LAYER.with(|c| c.get()) >= 0 {
                let mut s = format!(
                    "ARAC case {}\nARAC params {} {} {} {:016x} {} {} {} {:016x} {:016x} {} {} {} {} {} {} {} {}",
                    PA_LAYER.with(|c| c.get()),
                    self.bead_width_0,
                    self.bead_width_x,
                    wall_transition_length,
                    transitioning_angle.to_bits(),
                    self.print_thin_walls as i32,
                    self.min_bead_width,
                    self.min_feature_size,
                    wall_split_middle_threshold.to_bits(),
                    wall_add_middle_threshold.to_bits(),
                    max_bead_count,
                    self.wall_0_inset,
                    wall_distribution_count,
                    _discretization_step_size(),
                    transition_filter_dist,
                    allowed_filter_deviation,
                    _apply_hole_compensation as i32,
                    self.hole_indices.len(),
                );
                for h in &self.hole_indices {
                    s.push_str(&format!(" {}", h));
                }
                s.push_str(&format!("\nARAC polys {}", prepared_outline.len()));
                for p in &prepared_outline {
                    s.push_str(&format!("\nARAC poly {}", p.points().len()));
                    for q in p.points() {
                        s.push_str(&format!(" {} {}", q.x, q.y));
                    }
                }
                eprintln!("{}", s);
            }
            wall_maker.construct_from_polygons(&prepared_outline);
            // WallToolPaths.cpp:634 wall_maker.generateToolpaths(toolpaths);
            //
            // R559 — the comment that used to sit here said "generateToolpaths
            // defaults filter_outermost_central_edges = true", and we passed
            // `true` on its authority. The header says otherwise:
            //
            //   SkeletalTrapezoidation.hpp:135
            //   void generateToolpaths(std::vector<VariableWidthLines> &generated_toolpaths,
            //                          bool filter_outermost_central_edges = false);
            //
            // and C++'s only call site passes one argument, so `filterOuterCentral()`
            // NEVER RUNS in BambuStudio. We ran it on every wall.
            //
            // `filterOuterCentral` (SkeletalTrapezoidation.cpp:692-698) clears
            // `isCentral` on every edge with no `prev` — the whole outer boundary —
            // and on its twin. `updateBeadCount` then assigns beads only to central
            // edges, and `filterNoncentralRegions` prunes what is left, so the graph
            // reaching `generateSegments` was much smaller than C++'s: 272.9 edges
            // per call against 382.5 (GRAPHPROBE, R559).
            //
            // That matters because ExtrusionLines scale EXACTLY with graph edges —
            // total edge ratio 2.228 against the stage-0 line ratio 2.230 (R559).
            // The `; LINE_WIDTH:` frequency gap chased since R538 is downstream of
            // this: fewer lines carry fewer width values.
            //
            // Gate OFF restores the old (unfaithful) `true`.
            let filter_outermost_central_edges =
                !crate::faithful_gate("ARACHNE_NO_FILTER_OUTER_CENTRAL");
            wall_maker.generate_toolpaths(&mut self.toolpaths, filter_outermost_central_edges);
        }

        // R544 probe (STAGEPROBE=1): bracket EVERY post-processing stage (R543's
        // method). The width variation is intact at junction creation (28,419
        // distinct) and 98% flat per loop by the time the perimeter generator sees
        // it, so exactly one of these five stages flattens it.
        stageprobe("0 after generate_toolpaths", &self.toolpaths);
        pa_wc("pa_wc0", &self.toolpaths);
        pa_wa("pa_wa0", &self.toolpaths);
        wtp_tp("t0gen", &self.toolpaths);
        if std::env::var("WTPD").ok().as_deref() == Some(wtp_key.as_str()) {
            let mut li = 0;
            for ls in &self.toolpaths {
                for l in ls {
                    for j in &l.junctions {
                        eprintln!("WTPD {} {} {} {}", li, j.p.x, j.p.y, j.w as i64);
                    }
                    li += 1;
                }
            }
        }
        awst_dump("0", awst, &self.toolpaths);
        agen_dump_tp("gen", agen_orig, &self.toolpaths, agen_ic);
        agenpts_tp("gen", agen_orig, &self.toolpaths, agen_ic);

        // WallToolPaths.cpp:534
        Self::stitch_tool_paths(&mut self.toolpaths, self.bead_width_x);
        stageprobe("1 after stitch_tool_paths", &self.toolpaths);
        pa_wc("pa_wc1", &self.toolpaths);
        wtp_tp("t1stitch", &self.toolpaths);
        awst_dump("1", awst, &self.toolpaths);
        agen_dump_tp("stitch", agen_orig, &self.toolpaths, agen_ic);

        // WallToolPaths.cpp:536
        Self::remove_small_lines(&mut self.toolpaths, &self.m_params);
        stageprobe("2 after remove_small_lines", &self.toolpaths);
        pa_wc("pa_wc2", &self.toolpaths);
        awst_dump("2", awst, &self.toolpaths);
        agen_dump_tp("small", agen_orig, &self.toolpaths, agen_ic);

        // WallToolPaths.cpp:538
        self.separate_out_inner_contour();
        stageprobe("3 after separate_out_inner_contour", &self.toolpaths);
        pa_wa("pa_wsep", &self.toolpaths);
        awst_dump("3", awst, &self.toolpaths);
        agen_dump_tp("sep", agen_orig, &self.toolpaths, agen_ic);

        // WallToolPaths.cpp:540
        Self::simplify_tool_paths(&mut self.toolpaths, &self.m_params);
        stageprobe("4 after simplify_tool_paths", &self.toolpaths);
        pa_wa("pa_ws", &self.toolpaths);
        awst_dump("4", awst, &self.toolpaths);
        agen_dump_tp("simp", agen_orig, &self.toolpaths, agen_ic);

        // WallToolPaths.cpp:542
        Self::remove_empty_tool_paths(&mut self.toolpaths);
        stageprobe("5 after remove_empty_tool_paths", &self.toolpaths);
        // R803 AWOUT — per-call INPUT fingerprint + OUTPUT checksum, so the
        // divergent WallToolPaths calls can be listed directly (cpp twin: same
        // line), independent of which surface / speculative pass they belong to.
        if crate::probe_enabled("AWOUT") {
            let (n, sx, sy) = agen_fp(&self.outline);
            let (mut nl, mut nj, mut jx, mut jy, mut jw) = (0i64, 0i64, 0i64, 0i64, 0i64);
            for lines in &self.toolpaths {
                for line in lines {
                    nl += 1;
                    for j in &line.junctions {
                        nj += 1;
                        jx = jx.wrapping_add(j.p.x);
                        jy = jy.wrapping_add(j.p.y);
                        jw = jw.wrapping_add(j.w);
                    }
                }
            }
            eprintln!("AWOUT pts={} sx={} sy={} ic={} nl={} nj={} jx={} jy={} jw={}", n, sx, sy, self.inset_count, nl, nj, jx, jy, jw);
        }
        awst_dump("5", awst, &self.toolpaths);
        wtp_tp("t5final", &self.toolpaths);
        agen_dump_tp("empty", agen_orig, &self.toolpaths, agen_ic);
        // WallToolPaths.cpp:543-547  assert sorted by inset_idx (debug-only)
        debug_assert!(self
            .toolpaths
            .windows(2)
            .all(|w| w[0][0].inset_idx <= w[1][0].inset_idx));
        // WallToolPaths.cpp:548
        self.toolpaths_generated = true;
        // R659 — does the variable-width solution leave THIS function varied?
        // R658 isolated 40 Majora layers whose outer wall reaches gcode at
        // exactly one width with C++'s path count. The question is whether the
        // flattening is here (beading resolves to one bead) or downstream. This
        // bins each `generate()` call by the number of DISTINCT junction widths
        // in its result and prints one summary at the end (R654: a probe that
        // prints every N calls prints nothing when N is never reached).
        if crate::probe_enabled("WTPWIDTH") {
            use std::collections::BTreeSet;
            use std::sync::Mutex;
            static BINS: Mutex<Option<Vec<u64>>> = Mutex::new(None);
            static CALLS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
            let mut widths: BTreeSet<u64> = BTreeSet::new();
            let mut junctions = 0usize;
            for lines in &self.toolpaths {
                for line in lines {
                    for j in &line.junctions {
                        junctions += 1;
                        widths.insert((j.w as f32).to_bits() as u64);
                    }
                }
            }
            let d = widths.len();
            if let Ok(mut g) = BINS.lock() {
                let v = g.get_or_insert_with(|| vec![0u64; 8]);
                let bin = match d {
                    0 => 0,
                    1 => 1,
                    2 => 2,
                    3..=4 => 3,
                    5..=8 => 4,
                    9..=16 => 5,
                    17..=64 => 6,
                    _ => 7,
                };
                v[bin] += 1;
                let n = CALLS.fetch_add(1, std::sync::atomic::Ordering::Relaxed) + 1;
                // Print a running summary rarely, and the caller can read the
                // last one as the final tally.
                if n % 5000 == 0 || n == 200 {
                    eprintln!(
                        "[WTPWIDTH] calls={n} distinct-width bins 0/1/2/3-4/5-8/9-16/17-64/65+ = {:?} (last call: {} junctions, {} distinct)",
                        v, junctions, d
                    );
                }
            }
        }
        // WallToolPaths.cpp:549
        &self.toolpaths
    }

    /// WallToolPaths.cpp:552-648  void WallToolPaths::stitchToolPaths(std::vector<VariableWidthLines> &toolpaths, const coord_t bead_width_x)
    pub fn stitch_tool_paths(toolpaths: &mut Vec<VariableWidthLines>, bead_width_x: Coord) {
        // WallToolPaths.cpp:554  In 0-width contours, junctions can cause up to 1-line-width gaps.
        let stitch_distance: Coord = bead_width_x - 1;

        // WallToolPaths.cpp:556
        for wall_idx in 0..toolpaths.len() {
            // WallToolPaths.cpp:559-560
            let mut stitched_polylines: VariableWidthLines = Vec::new();
            let mut closed_polygons: VariableWidthLines = Vec::new();
            // WallToolPaths.cpp:561
            // PolylineStitcher<VariableWidthLines, ExtrusionLine, ExtrusionJunction>::stitch(
            //     wall_lines, stitched_polylines, closed_polygons, stitch_distance)
            // (snap_distance takes the C++ default scaled(0.01), PolylineStitcher.hpp:53.)
            let wall_lines = std::mem::take(&mut toolpaths[wall_idx]);
            PolylineStitcher::stitch_extrusion(
                &wall_lines,
                &mut stitched_polylines,
                &mut closed_polygons,
                stitch_distance,
                scaled(0.01),
            );

            // WallToolPaths.cpp:622  wall_lines = stitched_polylines;
            toolpaths[wall_idx] = stitched_polylines;

            // WallToolPaths.cpp:624
            for mut wall_polygon in closed_polygons.into_iter() {
                // WallToolPaths.cpp:626-629
                if wall_polygon.junctions.is_empty() {
                    continue;
                }

                // PolylineStitcher, in some cases, produced closed extrusion (polygons),
                // but the endpoints differ by a small distance. So we reconnect them.
                // WallToolPaths.cpp:634-637
                if wall_polygon.junctions.first().unwrap().p != wall_polygon.junctions.last().unwrap().p
                    && (wall_polygon.junctions.last().unwrap().p
                        - wall_polygon.junctions.first().unwrap().p)
                        .length()
                        < stitch_distance as f64
                {
                    let front = *wall_polygon.junctions.first().unwrap();
                    wall_polygon.junctions.push(front);
                }
                // WallToolPaths.cpp:638
                wall_polygon.is_closed = true;
                // WallToolPaths.cpp:639  add stitched polygons to result
                toolpaths[wall_idx].push(wall_polygon);
            }
        }
    }

    /// WallToolPaths.cpp:663-678  void WallToolPaths::removeSmallLines(std::vector<VariableWidthLines> &toolpaths)
    ///
    /// The limit of OrcaSlicer's `m_params.min_length_factor` is a product of floats, truncated.
    pub fn remove_small_lines(toolpaths: &mut Vec<VariableWidthLines>, m_params: &WallToolPathsParams) {
        // WallToolPaths.cpp:665
        for inset in toolpaths.iter_mut() {
            // WallToolPaths.cpp:666
            let mut line_idx = 0usize;
            while line_idx < inset.len() {
                // WallToolPaths.cpp:667-670
                let mut min_width: Coord = Coord::MAX;
                for j in inset[line_idx].junctions.iter() {
                    min_width = std::cmp::min(min_width, j.w);
                }
                // WallToolPaths.cpp:671
                let line = &inset[line_idx];
                let check_length =
                    if m_params.is_top_or_bottom_layer { min_width / 2 } else { (min_width as f32 * m_params.min_length_factor) as Coord };
                if line.is_odd && !line.is_closed && shorter_than(line, check_length) {
                    // remove line — WallToolPaths.cpp:672-674
                    let last = inset.len() - 1;
                    inset[line_idx] = inset[last].clone();
                    inset.pop();
                    // line_idx-- then loop ++ -> reconsider current position.
                    continue;
                }
                line_idx += 1;
            }
        }
    }

    /// WallToolPaths.cpp:680-692  void WallToolPaths::simplifyToolPaths(std::vector<VariableWidthLines> &toolpaths)
    pub fn simplify_tool_paths(toolpaths: &mut Vec<VariableWidthLines>, params: &WallToolPathsParams) {
        // WallToolPaths.cpp:682
        for toolpaths_idx in 0..toolpaths.len() {
            // WallToolPaths.cpp:684
            let maximum_resolution: i64 = params.wall_maximum_resolution;
            // WallToolPaths.cpp:685
            let maximum_deviation: i64 = params.wall_maximum_deviation;
            // WallToolPaths.cpp:686  unit: μm²
            let maximum_extrusion_area_deviation: i64 = meshfix_maximum_extrusion_area_deviation();
            // WallToolPaths.cpp:687
            for line in toolpaths[toolpaths_idx].iter_mut() {
                // WallToolPaths.cpp:689
                line.simplify(
                    maximum_resolution * maximum_resolution,
                    maximum_deviation * maximum_deviation,
                    maximum_extrusion_area_deviation,
                );
            }
        }
    }

    /// WallToolPaths.cpp:694-699  const std::vector<VariableWidthLines> &WallToolPaths::getToolPaths()
    pub fn get_tool_paths(&mut self) -> &Vec<VariableWidthLines> {
        // WallToolPaths.cpp:696-697
        if !self.toolpaths_generated {
            return self.generate();
        }
        // WallToolPaths.cpp:698
        &self.toolpaths
    }

    /// WallToolPaths.cpp:701-770  void WallToolPaths::separateOutInnerContour()
    pub fn separate_out_inner_contour(&mut self) {
        // enum PathType { ActualPath, WallContour, FirstWallContour } — WallToolPaths.cpp:703-707

        // We'll remove all 0-width paths from the original toolpaths and store them separately as polygons.
        // WallToolPaths.cpp:710-711
        let mut actual_toolpaths: Vec<VariableWidthLines> = Vec::with_capacity(self.toolpaths.len());
        // WallToolPaths.cpp:712-713  wall_contour_paths (reserved, unused for output)
        // WallToolPaths.cpp:714  first_wall_contour_paths (unused for output)

        // WallToolPaths.cpp:715-716
        self.inner_contour.clear();
        self.first_wall_contour.clear();

        // WallToolPaths.cpp:717
        for inset in self.toolpaths.iter() {
            // WallToolPaths.cpp:718-719
            if inset.is_empty() {
                continue;
            }
            // WallToolPaths.cpp:720
            // `type` is determined from the first junction of the (last) line — matches C++ which
            // overwrites `type` for every line but `break`s after the first junction of each.
            #[derive(PartialEq)]
            enum PathType {
                ActualPath,
                WallContour,
                FirstWallContour,
            }
            let mut path_type = PathType::ActualPath;
            // WallToolPaths.cpp:721-731
            for line in inset.iter() {
                for j in line.junctions.iter() {
                    if j.w == WALL_CONTOUR_MARKED_WIDTH {
                        path_type = PathType::WallContour;
                    } else if j.w == FIRST_WALL_CONTOUR_MARKED_WIDTH {
                        path_type = PathType::FirstWallContour;
                    } else {
                        path_type = PathType::ActualPath;
                    }
                    break;
                }
            }

            // WallToolPaths.cpp:733
            if path_type == PathType::WallContour {
                // WallToolPaths.cpp:739-744
                for line in inset.iter() {
                    if line.is_odd {
                        continue; // odd lines don't contribute to the contour
                    } else if line.is_closed {
                        // sometimes an very small even polygonal wall is not stitched into a polygon
                        self.inner_contour.push(line.to_polygon());
                    }
                }
            } else if path_type == PathType::FirstWallContour {
                // WallToolPaths.cpp:746-753
                for line in inset.iter() {
                    if line.is_odd {
                        continue;
                    } else if line.is_closed {
                        self.first_wall_contour.push(line.to_polygon());
                    }
                }
            } else {
                // WallToolPaths.cpp:755
                actual_toolpaths.push(inset.clone());
            }
        }
        // WallToolPaths.cpp:758-761
        if !actual_toolpaths.is_empty() {
            self.toolpaths = actual_toolpaths; // Filtered out the 0-width paths.
        } else {
            self.toolpaths.clear();
        }

        // The output walls from the skeletal trapezoidation have no known winding order...
        // The even-odd rule would be incorrect if the polygon self-intersects, but that should never be generated by the skeletal trapezoidation.
        // WallToolPaths.cpp:768  inner_contour = union_(inner_contour, ClipperLib::PolyFillType::pftEvenOdd);
        // FIDELITY-NOTE(F1): geo-clipper approximation vs C++ ClipperLib — the crate clipper
        // backend (union_polygons_ex) only offers a non-zero union; the even-odd fill rule used
        // here by C++ for self-overlapping wall contours is not available at coord_t precision.
        // ARACHNE_INNER_CONTOUR_EVENODD (R943, faithful, on): `union_(const Polygons&, PolyFillType)`
        // (ClipperUtils.cpp:725-726) with pftEvenOdd: one clipper_do<Paths> on the pure-Rust ClipperLib,
        // as the pin does for both contours (WallToolPaths.cpp:767-768). =0 keeps the non-zero union.
        pa_wcr("pa_wcr", &self.inner_contour);
        if crate::faithful_gate("ARACHNE_INNER_CONTOUR_EVENODD") {
            use crate::clipper_utils::cpp::Union_;
            self.inner_contour = Union_::union_(self.inner_contour.as_slice(), crate::clipper::PolyFillType::pftEvenOdd);
            self.first_wall_contour = Union_::union_(self.first_wall_contour.as_slice(), crate::clipper::PolyFillType::pftEvenOdd);
            return;
        }
        self.inner_contour = union_polygons(&self.inner_contour);
        // WallToolPaths.cpp:769
        self.first_wall_contour = union_polygons(&self.first_wall_contour);
    }

    /// WallToolPaths.cpp:772-783  const Polygons& WallToolPaths::getInnerContour()
    pub fn get_inner_contour(&mut self) -> &Polygons {
        // WallToolPaths.cpp:774-777
        if !self.toolpaths_generated && self.inset_count > 0 {
            self.generate();
        } else if self.inset_count == 0 {
            // WallToolPaths.cpp:778-781
            return &self.outline;
        }
        // WallToolPaths.cpp:782
        &self.inner_contour
    }

    /// WallToolPaths.cpp:785-796  const Polygons& WallToolPaths::getFirstWallContour()
    pub fn get_first_wall_contour(&mut self) -> &Polygons {
        // WallToolPaths.cpp:787-790
        if !self.toolpaths_generated && self.inset_count > 0 {
            self.generate();
        } else if self.inset_count == 0 {
            // WallToolPaths.cpp:784,793  static `Polygons EmptyPolygons;` returned by const-ref.
            // Faithfully return a separate empty `Polygons` rather than mutating the member.
            static EMPTY_POLYGONS: std::sync::OnceLock<Polygons> = std::sync::OnceLock::new();
            return EMPTY_POLYGONS.get_or_init(Vec::new);
        }
        // WallToolPaths.cpp:795
        &self.first_wall_contour
    }

    /// WallToolPaths.cpp:799-806  bool WallToolPaths::removeEmptyToolPaths(std::vector<VariableWidthLines> &toolpaths)
    pub fn remove_empty_tool_paths(toolpaths: &mut Vec<VariableWidthLines>) -> bool {
        // WallToolPaths.cpp:801-804
        toolpaths.retain(|lines| !lines.is_empty());
        // WallToolPaths.cpp:805
        toolpaths.is_empty()
    }

    /// WallToolPaths.cpp:816-901  WallToolPaths::getRegionOrder(...)
    ///
    /// Returns the set of ordered pairs (a, b) of line indices into `input`, where `a` must be
    /// printed before `b`. C++ returns pointer pairs; here we return index pairs into `input`
    /// (a pointer-pair would not be hashable/portable across the FFI boundary).
    pub fn get_region_order(
        input: &[&ExtrusionLine],
        outer_to_inner: bool,
    ) -> std::collections::HashSet<(usize, usize)> {
        // WallToolPaths.cpp:818
        let mut order_requirements: std::collections::HashSet<(usize, usize)> =
            std::collections::HashSet::new();

        // WallToolPaths.cpp:840-843  compute max_line_w
        let mut max_line_w: Coord = 0;
        for line in input.iter() {
            for junction in line.junctions.iter() {
                max_line_w = std::cmp::max(max_line_w, junction.w);
            }
        }
        // WallToolPaths.cpp:844-845
        if max_line_w == 0 {
            return order_requirements;
        }

        // Whether a line in the middle of a thin place only has to wait for the walls around it.
        let odd_lines_wait = crate::engine::engine().region_order_lets_odd_lines_wait();

        // How much farther two verts may be apart due to corners.
        // WallToolPaths.cpp:863
        const DIAGONAL_EXTENSION: f32 = 1.9;
        // WallToolPaths.cpp:864
        let searching_radius: Coord = (max_line_w as f32 * DIAGONAL_EXTENSION) as Coord;
        // WallToolPaths.cpp:865-866
        let mut grid: SparsePointGrid<LineLoc, LineLocLocator> =
            SparsePointGrid::new(searching_radius, 0, 1.0);

        // WallToolPaths.cpp:868-869
        for (line_idx, line) in input.iter().enumerate() {
            for junction in line.junctions.iter() {
                grid.insert(LineLoc {
                    j: *junction,
                    line_idx,
                });
            }
        }
        // WallToolPaths.cpp:870  for (const std::pair<const SquareGrid::GridPoint, LineLoc> &pair : grid)
        // Iterating `input`'s junctions yields exactly the same set of `lineloc_here` as iterating
        // the grid (every junction was inserted exactly once).
        for (here_idx, here_line) in input.iter().enumerate() {
            for junction in here_line.junctions.iter() {
                // WallToolPaths.cpp:871-873
                let here = here_idx;
                let loc_here = junction.p;
                let w_here = junction.w;
                // WallToolPaths.cpp:874
                let nearby_verts = grid.get_nearby(loc_here, searching_radius);
                // WallToolPaths.cpp:875
                for lineloc_nearby in nearby_verts.iter() {
                    // WallToolPaths.cpp:876
                    let nearby = lineloc_nearby.line_idx;
                    // WallToolPaths.cpp:877-878
                    if nearby == here {
                        continue;
                    }
                    let here_inset = input[here].inset_idx;
                    let nearby_inset = input[nearby].inset_idx;
                    // WallToolPaths.cpp:879-880
                    if nearby_inset == here_inset {
                        continue;
                    }
                    // WallToolPaths.cpp:881-882  not directly adjacent
                    if nearby_inset > here_inset + 1 {
                        continue;
                    }
                    // WallToolPaths.cpp:883-884  not directly adjacent
                    if here_inset > nearby_inset + 1 {
                        continue;
                    }
                    // WallToolPaths.cpp:885-886  points are too far away from each other
                    let dvec = loc_here - lineloc_nearby.j.p;
                    let thresh: Coord = (((w_here + lineloc_nearby.j.w) / 2) as f32
                        * DIAGONAL_EXTENSION) as Coord;
                    if !shorter_then(&dvec, thresh) {
                        continue;
                    }
                    let here_is_odd = input[here].is_odd;
                    let nearby_is_odd = input[nearby].is_odd;
                    // WallToolPaths.cpp:887-897
                    if odd_lines_wait && (here_is_odd || nearby_is_odd) {
                        // WallToolPaths.cpp:888-889
                        if here_is_odd && !nearby_is_odd && nearby_inset < here_inset {
                            order_requirements.insert((nearby, here));
                        }
                        // WallToolPaths.cpp:890-891
                        if nearby_is_odd && !here_is_odd && here_inset < nearby_inset {
                            order_requirements.insert((here, nearby));
                        }
                    } else if (nearby_inset < here_inset) == outer_to_inner {
                        // WallToolPaths.cpp:892-893
                        order_requirements.insert((nearby, here));
                    } else {
                        // WallToolPaths.cpp:894-896
                        debug_assert!((nearby_inset > here_inset) == outer_to_inner);
                        order_requirements.insert((here, nearby));
                    }
                }
            }
        }
        // WallToolPaths.cpp:900
        order_requirements
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_wall_tool_paths_params_default() {
        let params = WallToolPathsParams::default();
        assert!(params.min_bead_width > 0.0);
        assert!(params.min_feature_size > 0.0);
        assert!(params.wall_transition_angle > 0.0);
    }

    #[test]
    fn test_meshfix_constants() {
        // WallToolPaths.hpp:19 `scaled<coord_t>(0.5)` is `coord_t(0.5 / 0.00001)`, and
        // the quotient is 49999.99999999999 in double: 49_999, not 50_000.
        assert_eq!(meshfix_maximum_resolution(), 49_999);
        assert_eq!(meshfix_maximum_deviation(), 2_500);
        // WallToolPaths.hpp:21 `scaled<coord_t>(2.)`: 2. / 0.00001 is 199999.99999999997.
        assert_eq!(meshfix_maximum_extrusion_area_deviation(), 199_999);
    }

    #[test]
    fn test_wall_tool_paths_creation() {
        let outline = Polygons::new();
        let params = WallToolPathsParams::default();
        let wall_paths = WallToolPaths::new(outline, 400, 400, 3, 0, 0.2, params);

        assert_eq!(wall_paths.bead_width_0, 400);
        assert_eq!(wall_paths.bead_width_x, 400);
        assert_eq!(wall_paths.inset_count, 3);
        assert!(!wall_paths.toolpaths_generated);
    }

    #[test]
    fn test_enable_hole_compensation() {
        let outline = Polygons::new();
        let params = WallToolPathsParams::default();
        let mut wall_paths = WallToolPaths::new(outline, 400, 400, 3, 0, 0.2, params);

        assert!(!wall_paths.enable_hole_compensation);

        wall_paths.enable_hole_compensation(true, vec![0, 1, 2]);
        assert!(wall_paths.enable_hole_compensation);
        assert_eq!(wall_paths.hole_indices, vec![0, 1, 2]);
    }

    #[test]
    fn test_remove_empty_tool_paths() {
        let mut toolpaths = vec![vec![], vec![ExtrusionLine::new(0, false)], vec![]];

        // returns true iff the result is empty
        let all_empty = WallToolPaths::remove_empty_tool_paths(&mut toolpaths);
        assert!(!all_empty);
        assert_eq!(toolpaths.len(), 1);
    }

    #[test]
    fn test_remove_empty_tool_paths_all_empty() {
        let mut toolpaths: Vec<VariableWidthLines> = vec![vec![], vec![], vec![]];

        let all_empty = WallToolPaths::remove_empty_tool_paths(&mut toolpaths);
        assert!(all_empty);
        assert_eq!(toolpaths.len(), 0);
    }
}

/// R544 probe (STAGEPROBE=1): per-stage width-variation accounting inside
/// `WallToolPaths::generate`'s post-processing chain.
///
/// Reports, per stage: number of ExtrusionLines, total junctions, and the share
/// of lines whose junction widths are all equal ("flat"). The stage where the
/// flat share jumps is the one that discards the variation.
#[allow(dead_code)]
thread_local! {
    /// R803 — set by `generate()` for the AWST_SX-matched call so the
    /// SkeletalTrapezoidation stages can dump their graph for that call only.
    pub(crate) static AWST_ON: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// R803 — keyed ring dump of the prepared-outline chain (cpp twin: awst_poly).
pub(crate) fn awst_poly(stage: &str, on: bool, polys: &[crate::geometry::Polygon]) {
    if !on {
        return;
    }
    for (i, poly) in polys.iter().enumerate() {
        let pts: Vec<String> = poly.points.iter().map(|q| format!("{},{}", q.x(), q.y())).collect();
        eprintln!("AWPOLY {} {} n={} {}", stage, i, poly.points.len(), pts.join(";"));
    }
}

/// R803 — keyed full-junction dump of one WallToolPaths call, per stage.
pub(crate) fn awst_dump(stage: &str, on: bool, toolpaths: &[VariableWidthLines]) {
    if !on {
        return;
    }
    use std::fmt::Write as _;
    let mut o = String::new();
    for (li, lines) in toolpaths.iter().enumerate() {
        for (lj, line) in lines.iter().enumerate() {
            let _ = write!(o, "AWST {} {}/{} inset={} odd={} closed={} n={}", stage, li, lj, line.inset_idx, line.is_odd as i32, line.is_closed as i32, line.junctions.len());
            for j in &line.junctions {
                let _ = write!(o, " {},{},{}", j.p.x, j.p.y, j.w);
            }
            o.push('\n');
        }
    }
    eprint!("{}", o);
}

pub(crate) fn stageprobe(stage: &str, toolpaths: &[VariableWidthLines]) {
    if !crate::probe_enabled("STAGEPROBE") {
        return;
    }
    use std::collections::HashMap;
    use std::sync::Mutex;
    type Cell = (usize, usize, usize, usize, usize, usize, usize, usize);
    static ACC: Mutex<Option<HashMap<String, Cell>>> = Mutex::new(None);
    let mut lines = 0usize;
    let mut juncs = 0usize;
    let mut flat = 0usize;
    let mut distinct_total = 0usize;
    // R583: width CHANGES, not just distinct widths. The five stages were cleared
    // on junction and line counts (R544/R547/R558), never on change density -- and
    // change density is what the 2.62x tags-per-line term is made of. Between
    // assembly and the ZPath we retain 17.7% of changes against C++'s 25.3%, while
    // retaining MORE points, so some stage here is collapsing widths width-blind.
    let mut changes = 0usize;
    // R583b: split out inset 0. All-inset change density narrows through these
    // stages (1.314x -> 1.203x) yet the outer wall arriving at the ZPath is 2.10x
    // adrift, so the outer wall must behave unlike the average. Same six stages,
    // restricted to the population the G-code outer wall is built from.
    let (mut l0, mut j0, mut c0) = (0usize, 0usize, 0usize);
    for vwl in toolpaths {
        for line in vwl.iter() {
            if line.junctions.is_empty() {
                continue;
            }
            lines += 1;
            juncs += line.junctions.len();
            let ch = (1..line.junctions.len())
                .filter(|&k| line.junctions[k].w != line.junctions[k - 1].w)
                .count();
            changes += ch;
            if line.inset_idx == 0 {
                l0 += 1;
                j0 += line.junctions.len();
                c0 += ch;
            }
            let mut ws: Vec<i64> = line.junctions.iter().map(|j| j.w).collect();
            ws.sort_unstable();
            ws.dedup();
            distinct_total += ws.len();
            if ws.len() <= 1 {
                flat += 1;
            }
        }
    }
    if let Ok(mut g) = ACC.lock() {
        let m = g.get_or_insert_with(HashMap::new);
        let e = m.entry(stage.to_string()).or_insert((0, 0, 0, 0, 0, 0, 0, 0));
        e.0 += lines;
        e.1 += juncs;
        e.2 += flat;
        e.3 += distinct_total;
        e.4 += changes;
        e.5 += l0;
        e.6 += j0;
        e.7 += c0;
        // Print a full table every time stage 5 has accumulated a round number of
        // lines, so the stages are always compared on the same population.
        if stage.starts_with('5') && e.0 > 0 && e.0 % 20_000 < lines.max(1) {
            let mut keys: Vec<&String> = m.keys().collect();
            keys.sort();
            eprintln!("[STAGEPROBE] ---- cumulative ----");
            for k in keys {
                let (l, j, f, d, c, l0, j0, c0) = m[k];
                eprintln!(
                    "  {k:38} lines={l:8} juncs={j:9} flat={:5.1}% distinct_w/line={:.2} \
                     ch={c:8} ch/line={:.4} ch/junc={:.5} | \
                     i0_lines={l0:7} i0_juncs={j0:9} i0_ch={c0:8} i0_ch/junc={:.5}",
                    100.0 * f as f64 / l.max(1) as f64,
                    d as f64 / l.max(1) as f64,
                    c as f64 / l.max(1) as f64,
                    c as f64 / j.max(1) as f64,
                    c0 as f64 / j0.max(1) as f64,
                );
            }
        }
    }
}

/// R552: polygon and point counts through the `prepared_outline` preparation
/// chain, mirroring `[CPP-POLYPROBE]`. Brackets the 2.33x graph-edge gap at its
/// source: if the point counts already differ here, the cause is the offset /
/// simplify chain rather than Voronoi or discretisation.
/// R562: classify one `generate()` call by what happened to its outline area
/// through the preparation chain. `areas[k]` is the area after step k:
///   0 input, 1 triple offset, 2 simplify, 3 fixSelfIntersections,
///   4 removeDegenerateVerts, 5 removeColinearEdges, 6 fixSelfIntersections,
///   7 removeDegenerateVerts, 8 removeSmallAreas, 9 union_
/// Mirrored by `areaprobe` in scripts/inject-arachne-probes.py so the two
/// histograms are directly comparable. Reports the FIRST step at which the area
/// stops being positive, which separates "the surface arrived empty" (input
/// fragmentation, R557 territory) from "a step in this chain killed it" (a port
/// defect in that step) — different bugs (R511).
fn areaprobe(areas: &[f64], n_input_polys: usize, elapsed_ns: u64) {
    use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering::Relaxed};
    // R563: nanoseconds spent in the preparation chain, split by input emptiness.
    static NS_EMPTY: AtomicU64 = AtomicU64::new(0);
    static NS_NONEMPTY: AtomicU64 = AtomicU64::new(0);
    if n_input_polys == 0 {
        NS_EMPTY.fetch_add(elapsed_ns, Relaxed);
    } else {
        NS_NONEMPTY.fetch_add(elapsed_ns, Relaxed);
    }
    const STEPS: [&str; 10] = [
        "0 input outline",
        "1 triple offset",
        "2 simplify",
        "3 fixSelfIntersections",
        "4 removeDegenerateVerts",
        "5 removeColinearEdges",
        "6 fixSelfIntersections",
        "7 removeDegenerateVerts",
        "8 removeSmallAreas",
        "9 union_",
    ];
    static CALLS: AtomicUsize = AtomicUsize::new(0);
    static SURVIVED: AtomicUsize = AtomicUsize::new(0);
    static FIRST_ZERO: [AtomicUsize; 10] = [
        AtomicUsize::new(0), AtomicUsize::new(0), AtomicUsize::new(0), AtomicUsize::new(0),
        AtomicUsize::new(0), AtomicUsize::new(0), AtomicUsize::new(0), AtomicUsize::new(0),
        AtomicUsize::new(0), AtomicUsize::new(0),
    ];
    // Splits "we passed no polygons at all" from "we passed polygons whose signed
    // area is <= 0" — the latter would mean holes without their contour, or a
    // reversed orientation, which is a different defect entirely.
    static EMPTY_IN: AtomicUsize = AtomicUsize::new(0);
    static NEG_AREA_IN: AtomicUsize = AtomicUsize::new(0);
    let n = CALLS.fetch_add(1, Relaxed) + 1;
    let final_area = *areas.last().unwrap_or(&0.0);
    if final_area > 0.0 {
        SURVIVED.fetch_add(1, Relaxed);
    } else if let Some(k) = areas.iter().position(|a| *a <= 0.0) {
        FIRST_ZERO[k.min(9)].fetch_add(1, Relaxed);
        if k == 0 {
            if n_input_polys == 0 {
                EMPTY_IN.fetch_add(1, Relaxed);
            } else {
                NEG_AREA_IN.fetch_add(1, Relaxed);
            }
        }
    }
    if n == 1 || n % 5_000 == 0 {
        let surv = SURVIVED.load(Relaxed);
        let failed = n - surv;
        eprintln!(
            "[AREAPROBE] calls={n} survived={surv} failed={failed} ({:.1}%) | \
             input_empty={} input_nonempty_but_area<=0={} | \
             chain_ms empty={:.1} nonempty={:.1}",
            100.0 * failed as f64 / n as f64,
            EMPTY_IN.load(Relaxed),
            NEG_AREA_IN.load(Relaxed),
            NS_EMPTY.load(Relaxed) as f64 / 1e6,
            NS_NONEMPTY.load(Relaxed) as f64 / 1e6
        );
        for (k, s) in STEPS.iter().enumerate() {
            let c = FIRST_ZERO[k].load(Relaxed);
            if c > 0 {
                eprintln!(
                    "    first_zero_at {s:<26} {c:>8}  ({:.1}% of failures)",
                    100.0 * c as f64 / failed.max(1) as f64
                );
            }
        }
    }
}

/// R724 — exact-integer fingerprint of one stage of `WallToolPaths::generate()`,
/// mirroring the C++ `agen_dump_*` injected at the same statements. R723 proved
/// that 89 of 90 bit-identical inputs produce different Arachne output, with
/// loop and line counts matching 100% and junction counts only 53.3%; this
/// bisects `generate()` the way R722 bisected the fill boundary.
///
/// Every line carries the ORIGINAL outline's fingerprint so a record joins
/// exactly to the `ARWTP` data and the fill-path calls can be separated from
/// the wall-path calls (R718: match the population, not just the placement).
fn agen_fp(polys: &crate::geometry::Polygons) -> (usize, i64, i64) {
    let mut v = 0usize;
    let mut sx: i64 = 0;
    let mut sy: i64 = 0;
    for p in polys.iter() {
        v += p.points.len();
        for pt in p.points.iter() {
            sx = sx.wrapping_add(pt.x() as i64);
            sy = sy.wrapping_add(pt.y() as i64);
        }
    }
    (v, sx, sy)
}

/// AGENPTS (R742, default OFF): dump the ACTUAL points, not a fingerprint, for
/// the small calls that make good reproducers. R741 localised the `gen`
/// divergence to junction POSITIONS on a FOUR-vertex outline
/// (`ov=4 osx=4220748 osy=0 ic=30`), which is small enough to trace by hand —
/// but only if we can see the coordinates. Gated on outline size so the dump
/// stays readable: AGENPTS_MAXOV (default 6).
fn agenpts_max_ov() -> usize {
    crate::env_f64("AGENPTS_MAXOV").map(|v| v as usize).unwrap_or(6)
}

fn agenpts_poly(stage: &str, orig: (usize, i64, i64), v: &crate::geometry::Polygons, ic: usize) {
    if !crate::probe_enabled("AGENPTS") || orig.0 > agenpts_max_ov() {
        return;
    }
    for (pi, poly) in v.iter().enumerate() {
        let pts: Vec<String> = poly
            .points()
            .iter()
            .map(|p| format!("({},{})", p.x, p.y))
            .collect();
        eprintln!(
            "[AGENPTS] stage={} ov={} osx={} osy={} ic={} poly={} n={} pts={}",
            stage, orig.0, orig.1, orig.2, ic, pi, pts.len(), pts.join(" ")
        );
    }
}

fn agenpts_tp(stage: &str, orig: (usize, i64, i64), tp: &[VariableWidthLines], ic: usize) {
    if !crate::probe_enabled("AGENPTS") || orig.0 > agenpts_max_ov() {
        return;
    }
    for (li, lp) in tp.iter().enumerate() {
        for (ei, line) in lp.iter().enumerate() {
            let js: Vec<String> = line
                .junctions
                .iter()
                .map(|j| format!("({},{},w{})", j.p.x(), j.p.y(), j.w))
                .collect();
            eprintln!(
                "[AGENPTS] stage={} ov={} osx={} osy={} ic={} path={} line={} jn={} js={}",
                stage, orig.0, orig.1, orig.2, ic, li, ei, js.len(), js.join(" ")
            );
        }
    }
}

/// R946 probe PA_PRS (with PA_L, diagnostic only): the prepared outline after each step of
/// WallToolPaths.cpp:461-484 (stages p0..p8), keyed by the input outline's sums; with
/// `PA_PRP=<input sx>` every point of that call, in the format of a copy of the pin's
/// WallToolPaths.cpp printing the same after each step.
fn pa_prs(stage: &str, orig: (usize, i64, i64), v: &crate::geometry::Polygons) {
    if !crate::probe_enabled("PA_PRS") || PA_LAYER.with(|c| c.get()) < 0 {
        return;
    }
    let (ov, osx, osy) = orig;
    let (nv, sx, sy) = agen_fp(v);
    eprintln!("PRS {ov} {osx} {osy} {stage} n={} np={nv} sx={sx} sy={sy}", v.len());
    if std::env::var("PA_PRP").ok().and_then(|s| s.parse::<i64>().ok()) == Some(osx) {
        for (pi, p) in v.iter().enumerate() {
            for q in p.points.iter() {
                eprintln!("PRP {stage} {pi} {} {}", q.x(), q.y());
            }
        }
    }
}

fn agen_dump_poly(stage: &str, orig: (usize, i64, i64), v: &crate::geometry::Polygons, ic: usize) {
    pa_prs(stage, orig, v);
    if !crate::probe_enabled("AGEN") {
        return;
    }
    let (ov, osx, osy) = orig;
    let (nv, sx, sy) = agen_fp(v);
    eprintln!(
        "[AGEN] stage={} ov={} osx={} osy={} ic={} n={} el=0 jn={} sx={} sy={} w=0",
        stage,
        ov,
        osx,
        osy,
        ic,
        v.len(),
        nv,
        sx,
        sy
    );
}

fn agen_dump_tp(
    stage: &str,
    orig: (usize, i64, i64),
    tp: &[VariableWidthLines],
    ic: usize,
) {
    if !crate::probe_enabled("AGEN") {
        return;
    }
    let (ov, osx, osy) = orig;
    let mut el = 0usize;
    let mut jn = 0usize;
    let mut sx: i64 = 0;
    let mut sy: i64 = 0;
    let mut w: i64 = 0;
    for lp in tp.iter() {
        for line in lp.iter() {
            el += 1;
            jn += line.junctions.len();
            for j in line.junctions.iter() {
                sx = sx.wrapping_add(j.p.x() as i64);
                sy = sy.wrapping_add(j.p.y() as i64);
                w = w.wrapping_add(j.w as i64);
            }
        }
    }
    eprintln!(
        "[AGEN] stage={} ov={} osx={} osy={} ic={} n={} el={} jn={} sx={} sy={} w={}",
        stage,
        ov,
        osx,
        osy,
        ic,
        tp.len(),
        el,
        jn,
        sx,
        sy,
        w
    );
}

fn polyprobe(stage: &str, polys: &crate::geometry::Polygons) {
    use std::collections::BTreeMap;
    use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
    use std::sync::Mutex;
    if !crate::probe_enabled("POLYPROBE") {
        return;
    }
    #[derive(Default, Clone, Copy)]
    struct Acc {
        calls: usize,
        polys: usize,
        points: usize,
    }
    static ACC: Mutex<Option<BTreeMap<String, Acc>>> = Mutex::new(None);
    static ROUNDS: AtomicUsize = AtomicUsize::new(0);
    let pts: usize = polys.iter().map(|p| p.points.len()).sum();
    let Ok(mut g) = ACC.lock() else { return };
    let m = g.get_or_insert_with(BTreeMap::new);
    let a = m.entry(stage.to_string()).or_default();
    a.calls += 1;
    a.polys += polys.len();
    a.points += pts;
    // R561: was `% 4_000`, which capped the last print at 48,000 calls on BOTH
    // engines and so never showed a TOTAL. R560 therefore compared them at a
    // matched call INDEX, which is not a matched surface set, because C++ calls
    // generate() ~twice per surface (one speculative). 200 puts the last print
    // within 200 calls of the true total, making totals/calls a sound
    // per-surface mean on both sides.
    if stage.starts_with('3') && ROUNDS.fetch_add(1, Relaxed) % 200 == 199 {
        eprintln!("[POLYPROBE] ---- cumulative ----");
        for (k, v) in m.iter() {
            eprintln!(
                "  {k:<30} calls={:7} polys={:9} points={:10}",
                v.calls, v.polys, v.points
            );
        }
    }
}
