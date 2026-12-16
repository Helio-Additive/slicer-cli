//! OrcaSlicer's Algorithm/RegionExpansion.cpp, on Clipper2. The merging of the expansions is Snapmaker Orca's.

use crate::clipper_utils::{clip_near, intersection_fill, union_ex_polygons, OrcaClipperUtils};
use crate::clipper_z_utils::{clip_zpaths, expolygons_to_zpaths, from_zpath, to_zpath, zpoint_lower, ClipperZIntersectionVisitor, ZPath, ZPaths, ZPoint};
use libslic3r::clipper::{libcxx_sort, EndType, JoinType, PolyFillType};
use libslic3r::clipper2::clipper2_z::ClipType;
use libslic3r::clipper_utils::cpp::{to_path64, Clipper2Utils, DEFAULT_MITER_LIMIT};
use libslic3r::geometry::{BoundingBox, ExPolygon, Point, Polygon, Polygons};
use libslic3r::region_expansion::{build_aabb_tree_over_expolygons, sample_in_expolygons};
use libslic3r_snapmaker::libslic3r::std_sort;
use libslic3r_snapmaker::region_expansion::lower_by_boundary_and_src;

pub use libslic3r_snapmaker::region_expansion::{
    lower_by_src_and_boundary, merge_expansions_into_expolygons, RegionExpansion, RegionExpansionEx, RegionExpansionParameters, WaveSeed,
};

/// RegionExpansion.cpp:90-110: similar to expolygons_to_zpaths(), but each contour is expanded before converted to zpath.
/// The expanded contours are then opened (the first point is repeated at the end).
fn expolygons_to_zpaths_expanded_opened(src: &[ExPolygon], expansion: f32, base_idx: &mut i64) -> ZPaths {
    let mut out = ZPaths::new();
    for expoly in src {
        for (icontour, contour) in std::iter::once(&expoly.contour).chain(&expoly.holes).enumerate() {
            // Orient CCW, then grow the contour and shrink the holes. The output contours are CCW.
            let mut contour = contour.clone();
            if !contour.is_counter_clockwise() {
                contour.reverse();
            }
            let delta = if icontour == 0 { expansion } else { -expansion };
            for expanded in OrcaClipperUtils.offset_polygon(&to_path64(&contour.points), delta, JoinType::jtSquare, DEFAULT_MITER_LIMIT) {
                out.push(to_zpath(&expanded.points, *base_idx, true));
            }
        }
        *base_idx += 1;
    }
    out
}

/// Polyline.hpp `polylines_merge()`
fn polylines_merge(dst: &mut ZPath, dst_first: bool, mut src: ZPath, src_first: bool) {
    if dst_first {
        if src_first {
            dst.reverse();
        } else {
            std::mem::swap(dst, &mut src);
        }
    } else if !src_first {
        src.reverse();
    }
    dst.append(&mut src);
}

/// RegionExpansion.cpp:112-164 `merge_splits()`: paths were created by splitting closed polygons into open paths and then
/// by clipping them. Thus some pieces of the clipped polygons may now become split at the ends of the source polygons.
/// Those ends are sorted lexicographically in "splits". Reconnect those split pieces.
fn merge_splits(paths: &mut ZPaths, splits: &mut [(ZPoint, i32)]) {
    let mut it_path = 0;
    while it_path < paths.len() {
        let mut merged = false;
        if paths[it_path].len() >= 2 {
            let front = paths[it_path][0];
            let back = paths[it_path][paths[it_path].len() - 1];
            // The path before clipping was supposed to cross the clipping boundary or be fully out of it.
            // Thus the clipped contour is supposed to become open, with one exception: The anchor expands into a closed
            // hole.
            if front.x != back.x || front.y != back.y {
                // Look up the ends in "splits", possibly join the contours.
                // "splits" maps into the other piece connected to the same end point.
                let find_end = |pt: &ZPoint| -> Option<usize> {
                    let it = splits.partition_point(|l| zpoint_lower(&l.0, pt));
                    (it < splits.len() && same(&splits[it].0, pt)).then_some(it)
                };
                let mut end = find_end(&front);
                let mut end_front = true;
                if end.is_none() {
                    end_front = false;
                    end = find_end(&back);
                }
                if let Some(end) = end {
                    // This segment ends at a split point of the source closed contour before clipping.
                    if splits[end].1 == -1 {
                        // Open end was found, not matched yet.
                        splits[end].1 = it_path as i32;
                    } else {
                        // Open end was found and matched with end->second
                        let path = std::mem::take(&mut paths[it_path]);
                        let other_path = &mut paths[splits[end].1 as usize];
                        let other_first = same(&other_path[0], &splits[end].0);
                        polylines_merge(other_path, other_first, path, end_front);
                        if it_path + 1 == paths.len() {
                            paths.pop();
                            break;
                        }
                        paths.swap_remove(it_path);
                        merged = true;
                    }
                }
            }
        }
        if !merged {
            it_path += 1;
        }
    }
}

/// `ZPoint::operator==`, which compares the three numbers.
fn same(l: &ZPoint, r: &ZPoint) -> bool {
    l.x == r.x && l.y == r.y && l.z == r.z
}

/// RegionExpansion.cpp:206-363 `wave_seeds()`: expands src slightly outwards to intersect boundaries, trims the offsetted
/// src polylines by the boundaries. Returns the trimmed paths annotated with their origin (source of the path, index of
/// the boundary region), sorted by the boundary and the source when `sorted`.
pub fn wave_seeds(src: &[ExPolygon], boundary: &[ExPolygon], tiny_expansion: f32, sorted: bool) -> Vec<WaveSeed> {
    debug_assert!(tiny_expansion > 0.);
    if src.is_empty() || boundary.is_empty() {
        return Vec::new();
    }

    let visitor = ClipperZIntersectionVisitor::new();
    let idx_boundary_begin = 1i64;
    let mut idx_boundary_end = idx_boundary_begin;
    // as closed contours
    let zboundary = expolygons_to_zpaths(boundary, &mut idx_boundary_end, false);
    // as open contours
    let mut idx_src_end = idx_boundary_end;
    let zsrc = expolygons_to_zpaths_expanded_opened(src, tiny_expansion, &mut idx_src_end);
    let mut zsrc_splits: Vec<(ZPoint, i32)> = zsrc.iter().map(|path| (path[0], -1)).collect();
    libcxx_sort(&mut zsrc_splits, &mut |l: &(ZPoint, i32), r: &(ZPoint, i32)| zpoint_lower(&l.0, &r.0));
    let mut segments = clip_zpaths(ClipType::Intersection, &zsrc, true, &zboundary, Some(visitor.clipper_callback()), false);
    merge_splits(&mut segments, &mut zsrc_splits);
    let intersections = visitor.intersections();

    // AABBTree over bounding boxes of boundaries.
    // Only built if necessary, that is if any of the seed contours is closed, thus there is no intersection point
    // with the boundary and all Z coordinates of the closed contour point to the source contour.
    let mut aabb_tree = None;
    // The boundary region a point lies in, -1 for none.
    let mut boundary_of = |point: &ZPoint| {
        let aabb_tree = aabb_tree.get_or_insert_with(|| build_aabb_tree_over_expolygons(boundary));
        sample_in_expolygons(aabb_tree, boundary, &Point::new(point.x, point.y))
    };

    // Sort paths into their respective islands.
    // Each src x boundary will be processed (wave expanded) independently.
    // Multiple pieces of a single src may intersect the same boundary.
    let mut out = Vec::with_capacity(segments.len());
    for path in &segments {
        let mut front = path[0];
        let mut back = path[path.len() - 1];
        // Both ends of a seed segment are supposed to be inside a single boundary expolygon.
        // Thus as long as the seed contour is not closed, it should be open at a boundary point.
        // However, with complex geometry, both endpoints may coincide with existing polygon
        // vertices (z >= 0), which is handled below.
        if !same(&front, &back) && front.z >= 0 && back.z >= 0 {
            // Both endpoints coincide with existing polygon vertices, so the
            // ZFillFunction callback was never called.  With complex geometry
            // this is common because source and boundary contours share many
            // vertices.  Determine src_id / boundary_id from Z coordinates
            // (and fall back to an AABB-tree point-in-polygon test when a
            // boundary ID is not directly available).
            let src_z = path.iter().map(|p| p.z).find(|z| (idx_boundary_end..idx_src_end).contains(z));
            let boundary_z = path.iter().map(|p| p.z).find(|z| (idx_boundary_begin..idx_boundary_end).contains(z));
            // Unable to determine source ID: drop the segment.
            if let Some(src_z) = src_z {
                let boundary_id = match boundary_z {
                    Some(boundary_z) => (boundary_z - 1) as i32,
                    // Source ID known but boundary unknown: use AABB tree.
                    None => boundary_of(&front),
                };
                if boundary_id >= 0 {
                    out.push(WaveSeed { src: (src_z - idx_boundary_end) as u32, boundary: boundary_id as u32, path: from_zpath(path) });
                }
            }
            continue;
        } else if same(&front, &back) && front.z < idx_boundary_end {
            // This should be a very rare exception. Segment is open, yet its first point seems to be part of boundary
            // polygon. Take the first point with src polygon index.
            for point in path {
                if point.z >= idx_boundary_end {
                    front = *point;
                    back = *point;
                }
            }
        }

        let intersection_point_valid =
            |is: &&(i64, i64)| is.0 >= 1 && is.0 < idx_boundary_end && is.1 >= idx_boundary_end && is.1 < idx_src_end;
        let mut intersection = None;
        if front.z < 0 {
            intersection = Some(&intersections[(-front.z - 1) as usize]).filter(intersection_point_valid);
        }
        if intersection.is_none() && back.z < 0 {
            intersection = Some(&intersections[(-back.z - 1) as usize]).filter(intersection_point_valid);
        }
        if let Some(intersection) = intersection {
            // The path intersects the boundary contour at least at one side.
            out.push(WaveSeed {
                src: (intersection.1 - idx_boundary_end) as u32,
                boundary: (intersection.0 - 1) as u32,
                path: from_zpath(path),
            });
        } else {
            // This should be a closed contour.
            // Find a source boundary expolygon of one sample of this closed path.
            let boundary_id = boundary_of(&front);
            // Boundary that contains the sample point was found.
            if boundary_id >= 0 {
                out.push(WaveSeed { src: (front.z - idx_boundary_end) as u32, boundary: boundary_id as u32, path: from_zpath(path) });
            }
        }
    }

    if sorted {
        // Sort the seeds by their intersection boundary and source contour.
        std_sort(&mut out, lower_by_boundary_and_src);
    }
    out
}

/// RegionExpansion.cpp:365-374 `wavefront_initial()`: offset a polyline with a rounded offset.
fn wavefront_initial(polylines: &[&[Point]], offset: f32, arc_tolerance: f64) -> Polygons {
    polylines
        .iter()
        .flat_map(|path| {
            let end_type = if path.first() == path.last() { EndType::etClosedLine } else { EndType::etOpenRound };
            OrcaClipperUtils.offset_lines(&vec![to_path64(path)], offset, JoinType::jtRound, arc_tolerance, end_type, 0.)
        })
        .collect()
}

/// RegionExpansion.cpp:376-387 `wavefront_step()`: input polygons may consist of multiple expolygons, even nested
/// expolygons. After inflation some polygons may thus overlap, however the overlap is being resolved during the successive
/// clipping operation, thus it is not being done here.
fn wavefront_step(polygons: &[Polygon], offset: f32, arc_tolerance: f64) -> Polygons {
    // CCW contours grow, CW holes shrink.
    polygons
        .iter()
        .flat_map(|polygon| OrcaClipperUtils.offset_polygon(&to_path64(&polygon.points), offset, JoinType::jtRound, arc_tolerance))
        .collect()
}

/// RegionExpansion.cpp:389-392 `wavefront_clip()`
fn wavefront_clip(wavefront: &[Polygon], clipping: &[Polygon]) -> Polygons {
    intersection_fill(wavefront, clipping, PolyFillType::pftPositive)
}

/// RegionExpansion.cpp:394-418 `propagate_wave_from_boundary()`: `seed` are open polylines very close to the boundary.
fn propagate_wave_from_boundary(seed: &[&[Point]], boundary: &ExPolygon, params: &RegionExpansionParameters) -> Polygons {
    let mut bbox = BoundingBox::new();
    for p in seed.iter().copied().flatten() {
        bbox.merge_point(*p);
    }
    let clipping = clip_near(boundary, &bbox.inflated(params.max_inflation as f64));
    let mut polygons = wavefront_clip(&wavefront_initial(seed, params.initial_step, params.arc_tolerance), &clipping);
    // Now offset the remaining
    for _ioffset in 0..params.num_other_steps {
        polygons = wavefront_clip(&wavefront_step(&polygons, params.other_step, params.arc_tolerance), &clipping);
    }
    polygons
}

/// RegionExpansion.cpp:420-439 `propagate_waves(const WaveSeeds &, const ExPolygons &, const RegionExpansionParameters &)`:
/// resulting regions are sorted by boundary id and source id.
pub fn propagate_waves_of_seeds(seeds: &[WaveSeed], boundary: &[ExPolygon], params: &RegionExpansionParameters) -> Vec<RegionExpansion> {
    let mut out = Vec::new();
    for group in seeds.chunk_by(|l, r| l.boundary == r.boundary && l.src == r.src) {
        let (src_id, boundary_id) = (group[0].src, group[0].boundary);
        let paths: Vec<&[Point]> = group.iter().map(|seed| seed.path.as_slice()).collect();
        // Propagate the wavefront while clipping it with the trimmed boundary.
        // Collect the expanded polygons, merge them with the source polygons.
        for polygon in propagate_wave_from_boundary(&paths, &boundary[boundary_id as usize], params) {
            out.push(RegionExpansion { polygon, src_id, boundary_id });
        }
    }
    out
}

/// RegionExpansion.cpp:441-444 `propagate_waves(const ExPolygons &, const ExPolygons &, const RegionExpansionParameters &)`
pub fn propagate_waves(src: &[ExPolygon], boundary: &[ExPolygon], params: &RegionExpansionParameters) -> Vec<RegionExpansion> {
    propagate_waves_of_seeds(&wave_seeds(src, boundary, params.tiny_expansion, true), boundary, params)
}

/// RegionExpansion.cpp:457-481 `propagate_waves_ex()`: returns regions per source ExPolygon expanded into boundary.
pub fn propagate_waves_ex(seeds: &[WaveSeed], boundary: &[ExPolygon], params: &RegionExpansionParameters) -> Vec<RegionExpansionEx> {
    let mut out = Vec::new();
    for group in propagate_waves_of_seeds(seeds, boundary, params).chunk_by(|l, r| l.boundary_id == r.boundary_id && l.src_id == r.src_id) {
        let (src_id, boundary_id) = (group[0].src_id, group[0].boundary_id);
        if group.len() == 1 {
            out.push(RegionExpansionEx { expolygon: ExPolygon::new(group[0].polygon.clone()), src_id, boundary_id });
        } else {
            let acc: Polygons = group.iter().map(|re| re.polygon.clone()).collect();
            out.extend(union_ex_polygons(&acc).into_iter().map(|expolygon| RegionExpansionEx { expolygon, src_id, boundary_id }));
        }
    }
    out
}
