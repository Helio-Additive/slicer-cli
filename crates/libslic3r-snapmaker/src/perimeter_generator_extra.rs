//! PerimeterGenerator.cpp:659-1093: "extra perimeters on overhangs". PrusaSlicer's, which Bambu Studio does not have.

use crate::clipper_utils::*;
use crate::config_access::ConfigAccess;
use crate::libslic3r::*;
use crate::perimeter_generator::{bbox_offset_scaled_epsilon, PerimeterGenerator};
use libslic3r::aabb_tree_lines::LinesDistancer;
use libslic3r::clipper::JoinType;
use libslic3r::clipper_utils::clip_clipper_polygons_with_subject_bbox_polygons;
use libslic3r::clipper_utils::cpp::{Expand, Union_};
use libslic3r::extrusion_entity::{ExtrusionEntityType, ExtrusionPath, ExtrusionRole};
use libslic3r::flow::Flow;
use libslic3r::geometry::{get_extents, total_length, ExPolygon, ExPolygons, Point, Polygon, Polygons, Polyline, Polylines};
use libslic3r::overhang_detector::extrusion_paths_append;
use std::collections::BTreeSet;

pub type ExtrusionPaths = Vec<ExtrusionPath>;

/// `(a - b).cast<double>().squaredNorm()`
fn squared_norm(a: &Point, b: &Point) -> f64 {
    let (x, y) = ((a.x - b.x) as f64, (a.y - b.y) as f64);
    x * x + y * y
}

/// PerimeterGenerator.cpp:660-671 `bool paths_touch(const ExtrusionPath &path_one, const ExtrusionPath &path_two, double
/// limit_distance)`: find out if paths touch - at least one point of one path is within limit distance of second path.
fn paths_touch(path_one: &ExtrusionPath, path_two: &ExtrusionPath, limit_distance: f64) -> bool {
    let lines_two = LinesDistancer::new(path_two.polyline.lines());
    if path_one.polyline.points.iter().any(|p| lines_two.distance_from_lines::<false>(*p) < limit_distance) {
        return true;
    }
    let lines_one = LinesDistancer::new(path_one.polyline.lines());
    path_two.polyline.points.iter().any(|p| lines_one.distance_from_lines::<false>(*p) < limit_distance)
}

/// PerimeterGenerator.cpp:673-723 `Polylines reconnect_polylines(const Polylines &polylines, double limit_distance)`
fn reconnect_polylines(polylines: &[Polyline], limit_distance: f64) -> Polylines {
    if polylines.is_empty() {
        return Polylines::new();
    }

    let mut connected: Vec<Option<Polyline>> = polylines.iter().map(|p| if p.is_empty() { None } else { Some(p.clone()) }).collect();
    let limit = limit_distance * limit_distance;
    for a in 0..polylines.len() {
        let Some(mut base) = connected[a].take() else { continue };
        for b in a + 1..polylines.len() {
            let Some(next) = &mut connected[b] else { continue };
            if squared_norm(&base.last_point(), &next.first_point()) < limit {
                base.append(next);
                connected[b] = None;
            } else if squared_norm(&base.last_point(), &next.last_point()) < limit {
                base.points.extend(next.points.iter().rev());
                connected[b] = None;
            } else if squared_norm(&base.first_point(), &next.last_point()) < limit {
                next.append(&base);
                base = connected[b].take().expect("it was there");
                base.reverse();
            } else if squared_norm(&base.first_point(), &next.first_point()) < limit {
                base.reverse();
                base.append(next);
                base.reverse();
                connected[b] = None;
            }
        }
        connected[a] = Some(base);
    }

    // The C++ iterates an `std::unordered_map<size_t, Polyline>` reserved for all the indices. With libc++ an index has a
    // bucket of its own, and a node put into an empty bucket goes to the front of the list: the last index comes first.
    connected.into_iter().rev().flatten().collect()
}

/// PerimeterGenerator.cpp:725-854 `ExtrusionPaths sort_extra_perimeters(const ExtrusionPaths& extra_perims, int
/// index_of_first_unanchored, double extrusion_spacing)`
fn sort_extra_perimeters(extra_perims: &[ExtrusionPath], index_of_first_unanchored: usize, extrusion_spacing: f64) -> ExtrusionPaths {
    if extra_perims.is_empty() {
        return Vec::new();
    }

    let mut dependencies: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); extra_perims.len()];
    for path_idx in 0..extra_perims.len() {
        for prev_path_idx in 0..path_idx {
            if paths_touch(&extra_perims[path_idx], &extra_perims[prev_path_idx], extrusion_spacing * 1.5) {
                dependencies[path_idx].insert(prev_path_idx);
            }
        }
    }

    let mut processed = vec![false; extra_perims.len()];
    processed[..index_of_first_unanchored].fill(true);

    for _ in index_of_first_unanchored..extra_perims.len() {
        let mut change = false;
        for path_idx in index_of_first_unanchored..extra_perims.len() {
            if processed[path_idx] {
                continue;
            }
            if dependencies[path_idx].iter().any(|dep| processed[*dep]) {
                let unprocessed: Vec<usize> = dependencies[path_idx].iter().copied().filter(|dep| !processed[*dep]).collect();
                for dep in unprocessed {
                    dependencies[dep].insert(path_idx);
                    dependencies[path_idx].remove(&dep);
                }
                processed[path_idx] = true;
                change = true;
            }
        }
        if !change {
            break;
        }
    }

    let mut current_point = extra_perims[0].first_point();

    let mut sorted_paths: ExtrusionPaths = Vec::new();
    let null_idx = usize::MAX;
    let mut next_idx = null_idx;
    let mut reverse = false;
    // The path without dependencies that starts or ends nearest to `current_point`, and that squared distance.
    let find_next = |dependencies: &[BTreeSet<usize>], current_point: &Point, next_idx: &mut usize, reverse: &mut bool| -> f64 {
        let mut dist = f64::MAX;
        for path_idx in 0..extra_perims.len() {
            if !dependencies[path_idx].is_empty() {
                continue;
            }
            let path = &extra_perims[path_idx];
            let dist_a = squared_norm(&path.first_point(), current_point);
            if dist_a < dist {
                dist = dist_a;
                *next_idx = path_idx;
                *reverse = false;
            }
            let dist_b = squared_norm(&path.last_point(), current_point);
            if dist_b < dist {
                dist = dist_b;
                *next_idx = path_idx;
                *reverse = true;
            }
        }
        dist
    };
    loop {
        if next_idx == null_idx {
            // find next pidx to print
            find_next(&dependencies, &current_point, &mut next_idx, &mut reverse);
            if next_idx == null_idx {
                break;
            }
        } else {
            // we have valid next_idx, add it to the sorted paths, update dependencies, update current point and potentialy set new next_idx
            let mut path = extra_perims[next_idx].clone();
            if reverse {
                path.reverse();
            }
            current_point = path.last_point();
            sorted_paths.push(path);
            dependencies[next_idx].insert(null_idx);
            for deps in &mut dependencies {
                deps.remove(&next_idx);
            }
            next_idx = null_idx;

            // The C++ starts at `next_idx + 1`, which is 0 here. The distance is squared, the limit is not.
            let dist = find_next(&dependencies, &current_point, &mut next_idx, &mut reverse);
            if dist > (5.0 / SCALING_FACTOR) as i64 as f64 {
                next_idx = null_idx;
            }
        }
    }

    let mut reconnected: ExtrusionPaths = Vec::with_capacity(sorted_paths.len());
    for path in sorted_paths {
        match reconnected.last_mut() {
            Some(back) if squared_norm(&back.last_point(), &path.first_point()) < extrusion_spacing * extrusion_spacing * 4.0 => {
                back.polyline.points.extend(path.polyline.points.iter());
            }
            _ => reconnected.push(path),
        }
    }

    reconnected.retain(|p| p.length() > 3. * extrusion_spacing);
    reconnected
}

/// `expand(x, delta, EXTRA_PERIMETER_OFFSET_PARAMETERS)` (PerimeterGenerator.cpp:856)
fn expand_extra(x: &Polygons, delta: f64) -> Polygons {
    x.as_slice().expand(delta as f32, JoinType::jtSquare, 0.)
}

/// `to_expolygons(const Polygons &)` (ExPolygon.hpp): every ring becomes a contour.
fn to_expolygons(polys: Polygons) -> ExPolygons {
    polys.into_iter().map(|contour| ExPolygon { contour, holes: Vec::new() }).collect()
}

/// `area(const Polygons &)` (Polygon.hpp)
fn area(polys: &[Polygon]) -> f64 {
    polys.iter().fold(0., |s, p| s + p.area())
}

/// PerimeterGenerator.cpp:860-1059 `generate_extra_perimeters_over_overhangs(ExPolygons infill_area, const Polygons
/// &lower_slices_polygons, int perimeter_count, const Flow &overhang_flow, double scaled_resolution, const
/// PrintObjectConfig &object_config, const PrintConfig &print_config, float external_infill_margin)`. Function will generate extra perimeters clipped
/// over nonbridgeable areas of the provided surface and returns both the new perimeters and Polygons filled by those
/// clipped perimeters. `scaled_resolution`, `object_config` and `print_config` of the C++ are not read there.
pub fn generate_extra_perimeters_over_overhangs(
    infill_area: &ExPolygons,
    lower_slices_polygons: &Polygons,
    perimeter_count: i32,
    overhang_flow: &Flow,
    external_infill_margin: f64,
) -> (Vec<ExtrusionPaths>, Polygons) {
    let scaled_spacing = overhang_flow.scaled_spacing();
    let spacing = scaled_spacing as f64;
    let scaled_width = overhang_flow.scaled_width() as f64;
    let anchors_size = i64::min(scale_(external_infill_margin) as i64, scaled_spacing * (perimeter_count + 1) as i64);

    let mut infill_area_bb = get_extents(infill_area);
    bbox_offset_scaled_epsilon(&mut infill_area_bb);
    let optimized_lower_slices = clip_clipper_polygons_with_subject_bbox_polygons(lower_slices_polygons, &infill_area_bb);
    let overhangs = diff(infill_area.as_slice(), optimized_lower_slices.as_slice());

    if overhangs.is_empty() {
        return (Vec::new(), Polygons::new());
    }

    let lower_layer_aabb_tree = LinesDistancer::new(libslic3r::geometry::polygon::to_lines_polygons(&optimized_lower_slices));
    let anchors = intersection(infill_area.as_slice(), optimized_lower_slices.as_slice());
    let inset_anchors = diff(anchors.as_slice(), expand_extra(&overhangs, 0.1f64.mul_add(scaled_width, anchors_size as f64)).as_slice());
    let inset_overhang_area = diff(infill_area.as_slice(), inset_anchors.as_slice());

    let mut inset_overhang_area_left_unfilled = Polygons::new();

    let append = |region: &mut ExtrusionPaths, polylines: &[Polyline]| {
        extrusion_paths_append(
            region,
            reconnect_polylines(polylines, spacing),
            0.,
            0,
            ExtrusionRole::OverhangPerimeter,
            overhang_flow.mm3_per_mm().expect("Flow::mm3_per_mm()"),
            overhang_flow.width() as f32,
            overhang_flow.height() as f32,
        );
    };

    let mut extra_perims: Vec<ExtrusionPaths> = Vec::new(); // overhang region -> extrusion paths
    for overhang in &union_ex(to_expolygons(inset_overhang_area.clone()).as_slice()) {
        let overhang_to_cover: Polygons = to_polygons(std::slice::from_ref(overhang));
        let expanded_overhang_to_cover = expand(overhang_to_cover.as_slice(), (1.1 * spacing) as f32);
        let shrinked_overhang_to_cover = offset(overhang_to_cover.as_slice(), -((0.1 * spacing) as f32));

        let real_overhang = intersection(overhang_to_cover.as_slice(), overhangs.as_slice());
        if real_overhang.is_empty() {
            inset_overhang_area_left_unfilled.extend(overhang_to_cover);
            continue;
        }
        let mut overhang_region: ExtrusionPaths = Vec::new();

        let anchoring = intersection(expanded_overhang_to_cover.as_slice(), inset_anchors.as_slice());
        let mut perimeter_polygon = offset(
            expand(overhang_to_cover.as_slice(), (0.1 * spacing) as f32).as_slice().union_(anchoring.as_slice()).as_slice(),
            ((-scaled_spacing) as f64 * 0.6) as f32,
        );

        let anchoring_convex_hull = libslic3r::geometry::convex_hull_polygons(&anchoring);
        let unbridgeable_area = area(&diff(real_overhang.as_slice(), std::slice::from_ref(&anchoring_convex_hull)));

        let (_dir, unsupp_dist) = libslic3r::bridge_detector::detect_bridging_direction_areas(&real_overhang, &anchors);

        if unbridgeable_area < 0.2 * area(&real_overhang) && unsupp_dist < total_length(&real_overhang) * 0.2 {
            inset_overhang_area_left_unfilled.extend(overhang_to_cover);
            perimeter_polygon.clear();
        } else {
            //  fill the overhang with perimeters
            let mut continuation_loops = 2;
            while continuation_loops >= 0 {
                let prev = perimeter_polygon.clone();
                // prepare next perimeter lines
                let perimeter =
                    intersection_pl(libslic3r::geometry::polygon::to_polylines(&perimeter_polygon).as_slice(), shrinked_overhang_to_cover.as_slice());

                // do not add the perimeter to result yet, first check if perimeter_polygon is not empty after shrinking - this would mean
                //  that the polygon was possibly too small for full perimeter loop and in that case try gap fill first
                perimeter_polygon = perimeter_polygon.as_slice().union_(anchoring.as_slice());
                perimeter_polygon =
                    intersection(offset(perimeter_polygon.as_slice(), (-scaled_spacing) as f32).as_slice(), expanded_overhang_to_cover.as_slice());

                if perimeter_polygon.is_empty() {
                    // fill possible gaps of single extrusion width
                    let shrinked =
                        intersection(offset(prev.as_slice(), (-0.3 * spacing) as f32).as_slice(), expanded_overhang_to_cover.as_slice());
                    if !shrinked.is_empty() {
                        append(&mut overhang_region, &perimeter);
                    }

                    let mut fills = Polylines::new();
                    let gap = if shrinked.is_empty() { offset_ex(prev.as_slice(), (spacing * 0.5) as f32) } else { to_expolygons(shrinked) };

                    for ep in &gap {
                        ep.medial_axis_into_polylines(0.75 * scaled_width, 3.0 * spacing, &mut fills);
                    }
                    if !fills.is_empty() {
                        fills = intersection_pl(fills.as_slice(), shrinked_overhang_to_cover.as_slice());
                        append(&mut overhang_region, &fills);
                    }
                    break;
                } else {
                    append(&mut overhang_region, &perimeter);
                }

                if intersection(perimeter_polygon.as_slice(), real_overhang.as_slice()).is_empty() {
                    continuation_loops -= 1;
                }

                if prev == perimeter_polygon {
                    break;
                }
            }

            perimeter_polygon = expand(perimeter_polygon.as_slice(), (0.5 * spacing) as f32);
            perimeter_polygon = perimeter_polygon.as_slice().union_(anchoring.as_slice());
            inset_overhang_area_left_unfilled.extend(perimeter_polygon);

            overhang_region.retain(|p| !p.polyline.is_empty());

            if !overhang_region.is_empty() {
                // there is a special case, where the first (or last) generated overhang perimeter eats all anchor space.
                // When this happens, the first overhang perimeter is also a closed loop, and needs special check
                // instead of the following simple is_anchored lambda, which checks only the first and last point (not very useful on closed
                // polyline)
                let first_overhang_is_closed_and_anchored = overhang_region[0].first_point() == overhang_region[0].last_point()
                    && !intersection_pl(&overhang_region[0].polyline, optimized_lower_slices.as_slice()).is_empty();

                let is_anchored = |path: &ExtrusionPath| {
                    lower_layer_aabb_tree.distance_from_lines::<true>(path.first_point()) <= 0.
                        || lower_layer_aabb_tree.distance_from_lines::<true>(path.last_point()) <= 0.
                };
                if !first_overhang_is_closed_and_anchored {
                    overhang_region.reverse();
                } else {
                    let mut min_dist_idx = 0usize;
                    let mut min_dist = f64::MAX;
                    for (i, p) in overhang_region[0].polyline.points.iter().enumerate() {
                        // `if (double d = lower_layer_aabb_tree.distance_from_lines<true>(p) < min_dist)`: `d` is the
                        // comparison, so `min_dist` becomes 1.
                        if lower_layer_aabb_tree.distance_from_lines::<true>(*p) < min_dist {
                            min_dist = 1.;
                            min_dist_idx = i;
                        }
                    }
                    overhang_region[0].polyline.points.rotate_left(min_dist_idx);
                }
                let (anchored, unanchored): (ExtrusionPaths, ExtrusionPaths) = overhang_region.into_iter().partition(is_anchored);
                let index_of_first_unanchored = anchored.len();
                overhang_region = anchored;
                overhang_region.extend(unanchored);
                overhang_region = sort_extra_perimeters(&overhang_region, index_of_first_unanchored, spacing);
            }
        }
        extra_perims.push(overhang_region);
    }

    inset_overhang_area_left_unfilled = union_(inset_overhang_area_left_unfilled.as_slice());

    let filled = diff(inset_overhang_area.as_slice(), inset_overhang_area_left_unfilled.as_slice());
    (extra_perims, filled)
}

impl PerimeterGenerator<'_> {
    /// PerimeterGenerator.cpp:1061-1099 `void PerimeterGenerator::apply_extra_perimeters(ExPolygons &infill_area)`
    pub(crate) fn apply_extra_perimeters(&mut self, infill_area: &ExPolygons) {
        if !self.m_spiral_vase
            && self.lower_slices.is_some()
            && self.config.boolean("detect_overhang_wall")
            && self.config.boolean("extra_perimeters_on_overhangs")
            && self.config.int("wall_loops") > 0
            && self.above_first_object_layer()
        {
            // Generate extra perimeters on overhang areas, and cut them to these parts only, to save print time and material
            let wall_loops = self.config.int("wall_loops");
            let external_infill_margin = if crate::pin_e8f1aa0!("INFILL_MARGIN") {
                // PerimeterGenerator.cpp:1070-1080
                let perimeter_spacing = self.perimeter_flow.scaled_spacing();
                let ext_perimeter_width = self.ext_perimeter_flow.scaled_width();
                let max_perimeters_width = unscale_((ext_perimeter_width + perimeter_spacing * (wall_loops - 1) as i64) as f64);
                self.config.float_or_percent("external_infill_margin").get_abs_value(max_perimeters_width) as f32 as f64
            } else {
                EXTERNAL_INFILL_MARGIN
            };
            let (extra_perimeters, filled_area) =
                generate_extra_perimeters_over_overhangs(infill_area, &self.m_lower_slices_polygons, wall_loops, &self.overhang_flow, external_infill_margin);
            if !extra_perimeters.is_empty() {
                let this_islands_perimeters = self.loops.last_mut().expect("an island has walls");
                let mut new_perimeters: Vec<ExtrusionEntityType> = extra_perimeters.into_iter().flatten().map(ExtrusionEntityType::Path).collect();
                new_perimeters.append(&mut this_islands_perimeters.entities);
                this_islands_perimeters.entities = new_perimeters;

                for surface in std::mem::take(&mut self.fill_surfaces) {
                    for expolygon in diff_ex(&surface.expolygon, filled_area.as_slice()) {
                        let mut new_surface = surface.clone();
                        new_surface.expolygon = expolygon;
                        self.fill_surfaces.push(new_surface);
                    }
                }
            }
        }
    }
}
