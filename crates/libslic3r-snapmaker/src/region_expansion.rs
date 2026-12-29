//! Snapmaker Orca's `Algorithm/RegionExpansion.cpp`. It finds the seeds of the waves with ClipperLib and its Z
//! coordinate, where Bambu Studio has moved on to Clipper2; what the two share comes from the shared crate.

use std::cell::RefCell;
use std::rc::Rc;

use libslic3r::clipper::{self, libcxx_sort};
use libslic3r::clipper_lib_z::{self, cInt, poly_tree_to_paths, ClipType, IntPoint, PolyFillType, PolyTree, PolyType, ZFillCallback};
use libslic3r::clipper_utils::clip_clipper_polygons_with_subject_bbox_expolygon;
use libslic3r::geometry::{BoundingBox, ExPolygon, ExPolygons, Point, Polygon, Polygons};
use libslic3r::region_expansion::{
    build_aabb_tree_over_expolygons, propagate_wave_from_boundary, sample_in_expolygons, CLIPPER_OFFSET_SHORTEST_EDGE_FACTOR,
};

use crate::clipper_utils::{union_ex_polygons, union_safety_offset_ex};
use crate::libslic3r::{std_sort, SCALING_FACTOR};

/// RegionExpansion.hpp:12-36 `struct RegionExpansionParameters`, all lengths scaled.
#[derive(Debug, Clone, Copy)]
pub struct RegionExpansionParameters {
    /// Initial expansion of src to make the source regions intersect with boundary regions just a bit.
    pub tiny_expansion: f32,
    /// How much to inflate the seed lines to produce the first wave area.
    pub initial_step: f32,
    /// How much to inflate the first wave area and the successive wave areas in each step.
    pub other_step: f32,
    /// Number of inflate steps after the initial step.
    pub num_other_steps: usize,
    /// Maximum inflation of seed contours over the boundary. Used to trim boundary to speed up clipping during wave
    /// propagation.
    pub max_inflation: f32,
    /// Accuracy of the offsetter for wave propagation.
    pub arc_tolerance: f64,
    pub shortest_edge_length: f64,
}

impl RegionExpansionParameters {
    /// RegionExpansion.cpp:27-74 `RegionExpansionParameters::build()`: waves of `expansion_step`, but no more than
    /// `max_nr_expansion_steps`.
    pub fn build(full_expansion: f32, expansion_step: f32, max_nr_expansion_steps: usize) -> Self {
        debug_assert!(full_expansion > 0. && expansion_step > 0. && max_nr_expansion_steps > 0);
        // The expansion should not be too tiny, but also small enough, so the following expansion will compensate for
        // tiny_expansion and bring the wave back to the boundary without producing ugly cusps where it touches the
        // boundary.
        let mut tiny_expansion = (0.25f32 * full_expansion).min(0.05f32 / SCALING_FACTOR as f32);
        let mut nsteps = ((full_expansion - tiny_expansion) / expansion_step).ceil() as usize;
        if max_nr_expansion_steps > 0 {
            nsteps = nsteps.min(max_nr_expansion_steps);
        }
        let mut initial_step = (full_expansion - tiny_expansion) / nsteps as f32;
        if nsteps > 1 && 0.25 * (initial_step as f64) < tiny_expansion as f64 {
            // Decrease the step size by lowering number of steps.
            nsteps = (((full_expansion - tiny_expansion) as f64 / (4. * tiny_expansion as f64)).floor() as usize).max(1);
            initial_step = (full_expansion - tiny_expansion) / nsteps as f32;
        }
        if 0.25 * (initial_step as f64) < tiny_expansion as f64 || nsteps == 1 {
            tiny_expansion = 0.2f32 * full_expansion;
            initial_step = 0.8f32 * full_expansion;
        }
        Self {
            tiny_expansion,
            initial_step,
            other_step: initial_step,
            num_other_steps: nsteps - 1,
            // Needs to be in sync with the offsetter accuracy. Clipper positive round offset should rather offset less
            // than more. Still a little bit of additional offset was added.
            max_inflation: ((nsteps as f32).mul_add(initial_step, tiny_expansion) as f64 * 1.1) as f32,
            arc_tolerance: 0.1 / SCALING_FACTOR,
            shortest_edge_length: initial_step as f64 * CLIPPER_OFFSET_SHORTEST_EDGE_FACTOR,
        }
    }
}

/// RegionExpansion.hpp:38-42 `struct WaveSeed`
#[derive(Debug, Clone, PartialEq)]
pub struct WaveSeed {
    pub src: u32,
    pub boundary: u32,
    pub path: Vec<Point>,
}

/// RegionExpansion.hpp:45-48
pub fn lower_by_boundary_and_src(l: &WaveSeed, r: &WaveSeed) -> bool {
    (l.boundary, l.src) < (r.boundary, r.src)
}

/// RegionExpansion.hpp:50-53
pub fn lower_by_src_and_boundary(l: &WaveSeed, r: &WaveSeed) -> bool {
    (l.src, l.boundary) < (r.src, r.boundary)
}

/// RegionExpansion.hpp:68-73 `struct RegionExpansion`
#[derive(Debug, Clone, PartialEq)]
pub struct RegionExpansion {
    pub polygon: Polygon,
    pub src_id: u32,
    pub boundary_id: u32,
}

/// RegionExpansion.hpp:87-92 `struct RegionExpansionEx`
#[derive(Debug, Clone, PartialEq)]
pub struct RegionExpansionEx {
    pub expolygon: ExPolygon,
    pub src_id: u32,
    pub boundary_id: u32,
}

fn z(p: &IntPoint) -> i64 {
    p.z as i64
}

/// ClipperZUtils.hpp:21-24 `zpoint_lower()`
fn zpoint_lower(l: &IntPoint, r: &IntPoint) -> bool {
    (l.x, l.y, l.z) < (r.x, r.y, r.z)
}

/// ClipperZUtils.hpp:55-70 `expolygons_to_zpaths()`: the index of an ExPolygon is the Z of its points.
fn expolygons_to_zpaths(src: &[ExPolygon], base_idx: &mut i64) -> clipper_lib_z::Paths {
    let mut out = clipper_lib_z::Paths::new();
    for expoly in src {
        let to_zpath = |points: &[Point]| -> clipper_lib_z::Path {
            points.iter().map(|p| IntPoint::new_xyz(p.x as cInt, p.y as cInt, *base_idx as cInt)).collect()
        };
        out.push(to_zpath(&expoly.contour.points));
        out.extend(expoly.holes.iter().map(|hole| to_zpath(&hole.points)));
        *base_idx += 1;
    }
    out
}

/// RegionExpansion.cpp:76-103: similar to expolygons_to_zpaths(), but each contour is expanded before converted to zpath.
/// The expanded contours are then opened (the first point is repeated at the end).
fn expolygons_to_zpaths_expanded_opened(src: &[ExPolygon], expansion: f32, base_idx: &mut i64) -> clipper_lib_z::Paths {
    let mut out = clipper_lib_z::Paths::new();
    let mut offsetter = clipper::ClipperOffset::default();
    offsetter.shortest_edge_length = expansion as f64 * CLIPPER_OFFSET_SHORTEST_EDGE_FACTOR;
    let mut expansion_cache = clipper::Paths::new();
    for expoly in src {
        for (icontour, contour) in std::iter::once(&expoly.contour).chain(expoly.holes.iter()).enumerate() {
            // Execute reorients the contours so that the outer most contour has a positive area. Thus the output
            // contours will be CCW oriented even though the input paths are CW oriented.
            // Offset is applied after contour reorientation, thus the signum of the offset value is reversed.
            offsetter.clear();
            let path: clipper::Path = contour.points.iter().map(|p| clipper::IntPoint::new(p.x as i32, p.y as i32)).collect();
            offsetter.add_path(&path, clipper::JoinType::jtSquare, clipper::EndType::etClosedPolygon);
            expansion_cache.clear();
            offsetter.execute(&mut expansion_cache, if icontour == 0 { expansion as f64 } else { -expansion as f64 });
            for path in &expansion_cache {
                let mut zpath: clipper_lib_z::Path = path.iter().map(|p| IntPoint::new_xyz(p.x, p.y, *base_idx as cInt)).collect();
                if let Some(first) = zpath.first().copied() {
                    zpath.push(first);
                }
                out.push(zpath);
            }
        }
        *base_idx += 1;
    }
    out
}

/// Polyline.hpp:234-246 `polylines_merge()`
fn polylines_merge(dst: &mut clipper_lib_z::Path, dst_first: bool, mut src: clipper_lib_z::Path, src_first: bool) {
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

/// RegionExpansion.cpp:105-155 `merge_splits()`: paths were created by splitting closed polygons into open paths and then
/// by clipping them. Thus some pieces of the clipped polygons may now become split at the ends of the source polygons.
/// Those ends are sorted lexicographically in "splits". Reconnect those split pieces.
fn merge_splits(paths: &mut clipper_lib_z::Paths, splits: &mut [(IntPoint, i32)]) {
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
                let find_end = |pt: &IntPoint| -> Option<usize> {
                    let it = splits.partition_point(|l| zpoint_lower(&l.0, pt));
                    (it < splits.len() && splits[it].0 == *pt).then_some(it)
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
                        let other_first = other_path.first() == Some(&splits[end].0);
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

/// RegionExpansion.cpp:196-324 `wave_seeds()`: expands src slightly outwards to intersect boundaries, trims the offsetted
/// src polylines by the boundaries. Returns the trimmed paths annotated with their origin (source of the path, index of
/// the boundary region), sorted by the boundary and the source when `sorted`.
pub fn wave_seeds(src: &[ExPolygon], boundary: &[ExPolygon], tiny_expansion: f32, sorted: bool) -> Vec<WaveSeed> {
    debug_assert!(tiny_expansion > 0.);
    if src.is_empty() || boundary.is_empty() {
        return Vec::new();
    }

    let mut segments = clipper_lib_z::Paths::new();
    let intersections: Rc<RefCell<Vec<(i64, i64)>>> = Rc::default();

    let idx_boundary_begin = 1i64;
    let mut idx_boundary_end = idx_boundary_begin;
    let mut idx_src_end;
    {
        let mut zclipper = clipper_lib_z::Clipper::new(0);
        // ClipperZUtils.hpp:97-115 `ClipperZIntersectionVisitor::operator()`
        let visited = intersections.clone();
        zclipper.z_fill_function(ZFillCallback::new(move |e1bot, e1top, e2bot, e2top, pt| {
            let mut srcs = [e1bot.z, e1top.z, e2bot.z, e2top.z];
            srcs.sort_unstable();
            let mut unique: Vec<cInt> = srcs.to_vec();
            unique.dedup();
            if unique.len() == 1 {
                pt.z = unique[0];
            } else {
                debug_assert!(unique.len() == 2);
                let mut intersections = visited.borrow_mut();
                intersections.push((unique[0] as i64, unique[1] as i64));
                pt.z = -(intersections.len() as cInt);
            }
        }));
        // as closed contours
        zclipper.add_paths(&expolygons_to_zpaths(boundary, &mut idx_boundary_end), PolyType::ptClip, true);
        // as open contours
        idx_src_end = idx_boundary_end;
        let zsrc = expolygons_to_zpaths_expanded_opened(src, tiny_expansion, &mut idx_src_end);
        zclipper.add_paths(&zsrc, PolyType::ptSubject, false);
        let mut zsrc_splits: Vec<(IntPoint, i32)> = zsrc.iter().map(|path| (path[0], -1)).collect();
        libcxx_sort(&mut zsrc_splits, &mut |l: &(IntPoint, i32), r: &(IntPoint, i32)| zpoint_lower(&l.0, &r.0));
        let mut polytree = PolyTree::new();
        zclipper.execute_poly_tree(ClipType::ctIntersection, &mut polytree, PolyFillType::pftNonZero, PolyFillType::pftNonZero);
        poly_tree_to_paths(&polytree, &mut segments);
        merge_splits(&mut segments, &mut zsrc_splits);
    }
    let intersections = intersections.borrow();

    // AABBTree over bounding boxes of boundaries.
    // Only built if necessary, that is if any of the seed contours is closed, thus there is no intersection point
    // with the boundary and all Z coordinates of the closed contour point to the source contour.
    let mut aabb_tree = None;

    // Sort paths into their respective islands.
    // Each src x boundary will be processed (wave expanded) independently.
    // Multiple pieces of a single src may intersect the same boundary.
    let mut out = Vec::with_capacity(segments.len());
    for path in &segments {
        let mut front = path[0];
        let mut back = path[path.len() - 1];
        // Both ends of a seed segment are supposed to be inside a single boundary expolygon.
        // Thus as long as the seed contour is not closed, it should be open at a boundary point.
        if front != back && front.z >= 0 && back.z >= 0 {
            // Very rare case when both endpoints intersect boundary ExPolygons in existing points.
            // So the ZFillFunction callback hasn't been called.
            continue;
        } else if front == back && z(&front) < idx_boundary_end {
            // This should be a very rare exception. Segment is open, yet its first point seems to be part of boundary
            // polygon. Take the first point with src polygon index.
            for point in path {
                if z(point) >= idx_boundary_end {
                    front = *point;
                    back = *point;
                }
            }
        }

        let intersection_point_valid = |is: &&(i64, i64)| {
            is.0 >= 1 && is.0 < idx_boundary_end && is.1 >= idx_boundary_end && is.1 < idx_src_end
        };
        let mut intersection = None;
        if front.z < 0 {
            intersection = Some(&intersections[(-z(&front) - 1) as usize]).filter(intersection_point_valid);
        }
        if intersection.is_none() && back.z < 0 {
            intersection = Some(&intersections[(-z(&back) - 1) as usize]).filter(intersection_point_valid);
        }
        let from_zpath = || path.iter().map(|p| Point::new(p.x as i64, p.y as i64)).collect();
        if let Some(intersection) = intersection {
            // The path intersects the boundary contour at least at one side.
            out.push(WaveSeed {
                src: (intersection.1 - idx_boundary_end) as u32,
                boundary: (intersection.0 - 1) as u32,
                path: from_zpath(),
            });
        } else {
            // This should be a closed contour.
            // Find a source boundary expolygon of one sample of this closed path.
            let aabb_tree = aabb_tree.get_or_insert_with(|| build_aabb_tree_over_expolygons(boundary));
            let boundary_id = sample_in_expolygons(aabb_tree, boundary, &Point::new(front.x as i64, front.y as i64));
            // Boundary that contains the sample point was found.
            if boundary_id >= 0 {
                out.push(WaveSeed { src: (z(&front) - idx_boundary_end) as u32, boundary: boundary_id as u32, path: from_zpath() });
            }
        }
    }

    if sorted {
        // Sort the seeds by their intersection boundary and source contour.
        std_sort(&mut out, lower_by_boundary_and_src);
    }
    out
}

/// RegionExpansion.cpp:404-426 `propagate_waves(const WaveSeeds &, const ExPolygons &, const RegionExpansionParameters &)`:
/// resulting regions are sorted by boundary id and source id.
pub fn propagate_waves_of_seeds(seeds: &[WaveSeed], boundary: &[ExPolygon], params: &RegionExpansionParameters) -> Vec<RegionExpansion> {
    let mut out = Vec::new();
    let mut co = clipper::ClipperOffset::default();
    co.arc_tolerance = params.arc_tolerance;
    co.shortest_edge_length = params.shortest_edge_length;
    for group in seeds.chunk_by(|l, r| l.boundary == r.boundary && l.src == r.src) {
        let (src_id, boundary_id) = (group[0].src, group[0].boundary);
        let to_path = |points: &[Point]| -> clipper::Path { points.iter().map(|p| clipper::IntPoint::new(p.x as i32, p.y as i32)).collect() };
        let paths: clipper::Paths = group.iter().map(|seed| to_path(&seed.path)).collect();
        // Propagate the wavefront while clipping it with the trimmed boundary, which is what
        // propagate_wave_from_boundary() (RegionExpansion.cpp:379-402) begins with.
        let mut bbox = BoundingBox::new();
        for seed in group {
            for p in &seed.path {
                bbox.merge_point(*p);
            }
        }
        use libslic3r::libslic3r::PointRound;
        let inflated = bbox.expanded((params.max_inflation as f64).point_round() as i64);
        let clipping: clipper::Paths = clip_clipper_polygons_with_subject_bbox_expolygon(&boundary[boundary_id as usize], &inflated, false)
            .iter()
            .map(|polygon| to_path(&polygon.points))
            .collect();
        // Collect the expanded polygons, merge them with the source polygons.
        for path in propagate_wave_from_boundary(
            &mut co,
            &paths,
            &clipping,
            params.initial_step as f64,
            params.other_step as f64,
            params.num_other_steps as i32,
        ) {
            let polygon = Polygon::from_points(path.iter().map(|p| Point::new(p.x as i64, p.y as i64)).collect());
            out.push(RegionExpansion { polygon, src_id, boundary_id });
        }
    }
    out
}

/// RegionExpansion.cpp:428-431 `propagate_waves(const ExPolygons &, const ExPolygons &, const RegionExpansionParameters &)`
pub fn propagate_waves(src: &[ExPolygon], boundary: &[ExPolygon], params: &RegionExpansionParameters) -> Vec<RegionExpansion> {
    propagate_waves_of_seeds(&wave_seeds(src, boundary, params.tiny_expansion, true), boundary, params)
}

/// RegionExpansion.cpp:444-470 `propagate_waves_ex()`: returns regions per source ExPolygon expanded into boundary.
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

/// RegionExpansion.cpp:502-553 `merge_expansions_into_expolygons()`: merges src with expansions, returns the merged
/// expolygons.
pub fn merge_expansions_into_expolygons(src: ExPolygons, mut expanded: Vec<RegionExpansion>) -> ExPolygons {
    // expanded regions will be merged into source regions, thus they will be re-sorted by source id.
    std_sort(&mut expanded, |l, r| l.src_id < r.src_id);
    let mut out = ExPolygons::with_capacity(src.len());
    let mut src = src.into_iter();
    let mut last = 0u32;
    for group in expanded.chunk_by(|l, r| l.src_id == r.src_id) {
        while last < group[0].src_id {
            out.extend(src.next());
            last += 1;
        }
        let mut acc: Polygons = group.iter().map(|re| re.polygon.clone()).collect();
        let Some(src_ex) = src.next() else { break };
        last += 1;
        let sample = src_ex.contour.points[0];
        acc.push(src_ex.contour);
        acc.extend(src_ex.holes);
        let mut merged = union_safety_offset_ex(&acc[..]);
        // Expanding one expolygon by waves should not change connectivity of the source expolygon:
        // Single expolygon should be produced possibly with increased number of holes.
        if merged.len() > 1 {
            // There is something wrong with the initial waves. Most likely the bridge was not valid at all
            // or the boundary region was very close to some bridge edge, but not really touching.
            // Pick only a single merged expolygon, which contains one sample point of the source expolygon.
            let aabb_tree = build_aabb_tree_over_expolygons(&merged);
            let id = sample_in_expolygons(&aabb_tree, &merged, &sample);
            if id != -1 {
                out.push(merged.swap_remove(id as usize));
            }
        } else {
            out.append(&mut merged);
        }
    }
    out.extend(src);
    out
}
