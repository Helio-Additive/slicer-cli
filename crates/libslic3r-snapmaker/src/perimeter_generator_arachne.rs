//! PerimeterGenerator.cpp: the Arachne walls. Arachne itself (Arachne/*) is shared.

use crate::clipper_utils::*;
use crate::config_access::ConfigAccess;
use crate::fuzzy_skin::group_region_by_fuzzify;
use crate::libslic3r::*;
use crate::perimeter_generator::{
    bbox_offset_scaled_epsilon, clip_to_bbox, detect_steep_overhang, percent_abs_value, reorient_perimeters, union_ex_2, wall_sequence, Entity,
    PerimeterGenerator,
};
use crate::print_config::enums::WallDirection;
use libslic3r::arachne::utils::extrusion_line::{extrusion_paths_append_line, extrusion_paths_append_zpaths, ExtrusionLine, VariableWidthLines};
use libslic3r::arachne::wall_tool_paths::{WallToolPaths, WallToolPathsParams};
use libslic3r::clipper::libcxx_sort;
use libslic3r::clipper_utils::clip_clipper_polygon_with_subject_bbox;
use libslic3r::clipper_utils::cpp::UnionEx;
use libslic3r::clipper_z::{clip_extrusion, ClipType};
use libslic3r::clipper_z_utils::{ZPath, ZPaths};
use libslic3r::extrusion_entity::{
    ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionLoop, ExtrusionLoopRole, ExtrusionMultiPath, ExtrusionPath, ExtrusionRole,
};
use libslic3r::geometry::{get_extents, BoundingBox, ExPolygons, Point, Polygons, Polylines};
use libslic3r::libslic3r::PointRound;
use libslic3r::perimeter_generator::{pgcu::simplify_p, LibcxxUnorderedPointMap};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::surface::Surface;

/// WallToolPaths.cpp:26-61 `WallToolPathsParams make_paths_params(const int layer_id, const PrintObjectConfig
/// &print_object_config, const PrintConfig &print_config)`.
///
/// FIDELITY-NOTE: the C++ struct has no initialisers: a size whose option is zero keeps an indeterminate value there,
/// and is zero here.
pub fn make_paths_params(layer_id: i32, print_object_config: &DynamicPrintConfig, print_config: &DynamicPrintConfig) -> WallToolPathsParams {
    let min_nozzle_diameter = print_config.floats("nozzle_diameter").iter().copied().fold(f64::INFINITY, f64::min);
    let of_nozzle = |key: &str| (print_object_config.float(key) * 0.01 * min_nozzle_diameter) as f32;
    let min_length_factor = print_object_config.float("min_length_factor");
    WallToolPathsParams {
        min_feature_size: of_nozzle("min_feature_size"),
        min_length_factor: if min_length_factor != 0. { min_length_factor as f32 } else { 0.5 },
        min_bead_width: of_nozzle(if layer_id == 0 { "initial_layer_min_bead_width" } else { "min_bead_width" }),
        wall_transition_filter_deviation: of_nozzle("wall_transition_filter_deviation"),
        wall_transition_length: of_nozzle("wall_transition_length"),
        wall_transition_angle: print_object_config.float("wall_transition_angle") as f32,
        wall_distribution_count: print_object_config.int("wall_distribution_count"),
        is_top_or_bottom_layer: false, // Set to default value
        ..Default::default()
    }
}

/// PerimeterGenerator.cpp:347-355 `struct PerimeterGeneratorArachneExtrusion`: the extrusion is named by its index in
/// `all_extrusions`.
#[derive(Debug, Clone, Copy)]
pub struct PerimeterGeneratorArachneExtrusion {
    pub extrusion: usize,
    /// Indicates if closed ExtrusionLine is a contour or a hole. Used it only when ExtrusionLine is a closed loop.
    pub is_contour: bool,
}

/// An `std::unordered_set<int>` that is only inserted into, with the order libc++ iterates it in. `std::hash<int>` is the
/// number itself; the map of points beneath hashes `(89 * 31 + x) * 31 + y`.
pub struct UnorderedSetOfInt(LibcxxUnorderedPointMap);

impl UnorderedSetOfInt {
    #[allow(clippy::new_without_default)]
    pub fn new() -> Self {
        Self(LibcxxUnorderedPointMap::new())
    }
    pub fn insert(&mut self, value: usize) {
        self.0.entry(Point::new(-89 * 31, value as i64));
    }
    pub fn in_order(&self) -> Vec<usize> {
        self.0.in_order().into_iter().map(|(p, _)| p.y as usize).collect()
    }
}

/// MultiPoint.cpp:382-395 `double MultiPoint::squaredDistanceToLineSegment(const Point& p, const Point& v, const Point& w)`
fn squared_distance_to_line_segment(p: &Point, v: &Point, w: &Point) -> f64 {
    let squared_norm = |a: &Point, b: &Point| ((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y)) as f64;
    // Calculate the squared length of the line segment
    let l2 = squared_norm(v, w);
    // If the segment is a single point, return the squared distance to that point
    if l2 == 0.0 {
        return squared_norm(p, v);
    }
    // Project point p onto the line defined by v and w, and clamp the projection to the segment
    let dot = (p.x - v.x) * (w.x - v.x) + (p.y - v.y) * (w.y - v.y);
    let t = f64::max(0.0, f64::min(1.0, dot as f64 / l2));
    // Compute the projection point
    let projection = Point::new(
        t.mul_add((w.x - v.x) as f64, v.x as f64).point_round() as i64,
        t.mul_add((w.y - v.y) as f64, v.y as f64).point_round() as i64,
    );
    // Return the squared distance between the point and the projection
    squared_norm(p, &projection)
}

/// MultiPoint.cpp:403-423 `double MultiPoint::minimumDistanceBetweenLinesDefinedByPoints(const Points& A, const Points& B)`
fn minimum_distance_between_lines_defined_by_points(a: &[Point], b: &[Point]) -> f64 {
    let mut min_distance = f64::INFINITY;
    // Calculate the minimum distance between segments in A and points in B, then between segments in B and points in A
    for (lines, points) in [(a, b), (b, a)] {
        for line in lines.windows(2) {
            for p in points {
                min_distance = f64::min(min_distance, squared_distance_to_line_segment(p, &line[0], &line[1]).sqrt());
            }
        }
    }
    min_distance
}

fn to_points(line: &ExtrusionLine) -> Vec<Point> {
    line.junctions.iter().map(|j| j.p).collect()
}

/// PerimeterGenerator.cpp:1956-1987 `findAllTouchingPerimeters(entities, referenceIndices, threshold_external,
/// threshold_internal, considered_inset_idx)`: finds all perimeters touching a given set of reference lines, given as
/// indexes.
fn find_all_touching_perimeters(
    lines: &[ExtrusionLine],
    entities: &[PerimeterGeneratorArachneExtrusion],
    reference_indices: &[usize],
    threshold_external: i64,
    threshold_internal: i64,
    considered_inset_idx: usize,
) -> Vec<usize> {
    let mut touching_indices = UnorderedSetOfInt::new();
    for &ref_idx in reference_indices {
        let reference = &lines[entities[ref_idx].extrusion];
        let reference_points = to_points(reference);
        for (i, entity) in entities.iter().enumerate() {
            // Skip already considered references and the reference entity
            if reference_indices.contains(&i) {
                continue;
            }
            let extrusion = &lines[entity.extrusion];
            if extrusion.inset_idx == 0 {
                continue; // Ignore inset index 0 (external) perimeters from the re-ordering even if they are touching
            }
            if extrusion.inset_idx != considered_inset_idx {
                // Find Inset index perimeters that match the requested inset index
                continue; // skip if they dont match
            }

            let distance = minimum_distance_between_lines_defined_by_points(&reference_points, &to_points(extrusion));
            // Add to touchingIndices if within threshold distance
            let threshold = if reference.inset_idx == 0 { threshold_external } else { threshold_internal };
            if distance <= threshold as u64 as f64 {
                touching_indices.insert(i);
            }
        }
    }
    touching_indices.in_order()
}

/// PerimeterGenerator.cpp:2000-2083 `reorderPerimetersByProximity(entities, threshold_external, threshold_internal)`.
/// This approach finds all perimeters touching the external perimeter first and then finds all perimeters touching these
/// new ones until none are left. It ensures a level-by-level traversal, similar to BFS in graph theory.
fn reorder_perimeters_by_proximity(
    lines: &[ExtrusionLine],
    entities: &[PerimeterGeneratorArachneExtrusion],
    threshold_external: i64,
    threshold_internal: i64,
) -> Vec<PerimeterGeneratorArachneExtrusion> {
    let mut reordered: Vec<PerimeterGeneratorArachneExtrusion> = Vec::new();
    let mut included = vec![false; entities.len()];
    let length = |idx: usize| lines[entities[idx].extrusion].get_length();
    // `std::max_element`: the first of the longest.
    let longest = |indices: &[usize]| (0..indices.len()).fold(0, |best, i| if length(indices[best]) < length(indices[i]) { i } else { best });

    // Loop through all perimeters and reorder starting from each inset index 0 perimeter
    for ref_idx in 0..entities.len() {
        if lines[entities[ref_idx].extrusion].inset_idx != 0 || included[ref_idx] {
            continue;
        }

        // Find first level touching perimeters
        let mut first_level_touching_indices = find_all_touching_perimeters(lines, entities, &[ref_idx], threshold_external, threshold_internal, 1);
        // Bring the largest first level perimeter to the front
        // The longest first neighbour is most likely the dominant proximate perimeter
        // hence printing it immediately after the external perimeter should speed things up
        if !first_level_touching_indices.is_empty() {
            let max_it = longest(&first_level_touching_indices);
            let last = first_level_touching_indices.len() - 1;
            first_level_touching_indices.swap(max_it, last);
        }
        // Insert first level perimeters into reordered list
        reordered.push(entities[ref_idx]);
        included[ref_idx] = true;

        for &idx in &first_level_touching_indices {
            if !included[idx] {
                reordered.push(entities[idx]);
                included[idx] = true;
            }
        }

        // Loop through all inset indices above 1
        let mut current_inset_index = 2;
        loop {
            let mut current_level_indices = UnorderedSetOfInt::new();
            first_level_touching_indices.iter().for_each(|idx| current_level_indices.insert(*idx));
            let mut current_level_touching_indices =
                find_all_touching_perimeters(lines, entities, &current_level_indices.in_order(), threshold_external, threshold_internal, current_inset_index);

            // Break if no more touching perimeters are found
            if current_level_touching_indices.is_empty() {
                break;
            }

            // Exclude any already included indices from the current level touching indices
            current_level_touching_indices.retain(|idx| !included[*idx]);

            // Bring the largest current level perimeter to the end
            if !current_level_touching_indices.is_empty() {
                let max_it = longest(&current_level_touching_indices);
                current_level_touching_indices.swap(max_it, 0);
            }

            // Insert current level perimeters into reordered list
            for &idx in &current_level_touching_indices {
                if !included[idx] {
                    reordered.push(entities[idx]);
                    included[idx] = true;
                }
            }

            // Prepare for the next level
            first_level_touching_indices = current_level_touching_indices;
            current_inset_index += 1;
        }
    }

    // Append any remaining entities that were not included
    reordered.extend(entities.iter().zip(&included).filter(|(_, included)| !**included).map(|(e, _)| *e));
    reordered
}

/// PerimeterGenerator.cpp:2093-2097 `void bringContoursToFront(ordered_extrusions)`: moves all external perimeter contour
/// elements to the front of the vector, while maintaining the relative order of non-contour elements.
pub fn bring_contours_to_front(lines: &[ExtrusionLine], ordered_extrusions: &mut Vec<PerimeterGeneratorArachneExtrusion>) {
    let (front, back): (Vec<_>, Vec<_>) =
        ordered_extrusions.iter().partition(|e| lines[e.extrusion].is_contour() && lines[e.extrusion].inset_idx == 0);
    *ordered_extrusions = front;
    ordered_extrusions.extend(back);
}

impl PerimeterGenerator<'_> {
    /// PerimeterGenerator.cpp:357-557 `static ExtrusionEntityCollection traverse_extrusions(const PerimeterGenerator&
    /// perimeter_generator, std::vector<PerimeterGeneratorArachneExtrusion>& pg_extrusions, bool &steep_overhang_contour,
    /// bool &steep_overhang_hole)`
    fn traverse_extrusions(
        &self,
        all_extrusions: &mut [ExtrusionLine],
        pg_extrusions: &[PerimeterGeneratorArachneExtrusion],
        steep_overhang_contour: &mut bool,
        steep_overhang_hole: &mut bool,
    ) -> Vec<Entity> {
        // Detect steep overhangs
        let overhangs_reverse = self.config.boolean("overhang_reverse") && self.layer_id % 2 == 1; // Only calculate overhang degree on even (from GUI POV) layers

        let mut extrusion_coll: Vec<Entity> = Vec::new();
        for pg_extrusion in pg_extrusions {
            let extrusion = &mut all_extrusions[pg_extrusion.extrusion];
            if extrusion.junctions.is_empty() {
                continue;
            }

            let is_external = extrusion.inset_idx == 0;
            let role = if is_external { ExtrusionRole::ExternalPerimeter } else { ExtrusionRole::Perimeter };
            let flow = if is_external { &self.ext_perimeter_flow } else { &self.perimeter_flow };

            let is_contour = !extrusion.is_closed || pg_extrusion.is_contour;
            crate::fuzzy_skin::apply_fuzzy_skin_extrusion(extrusion, self, is_contour);

            let mut paths: Vec<ExtrusionPath> = Vec::new();
            // detect overhanging/bridging perimeters
            if self.config.boolean("detect_overhang_wall") && self.above_first_object_layer() {
                let extrusion_path: ZPath = extrusion.junctions.iter().map(|ej| (ej.p.x, ej.p.y, ej.w)).collect();
                let mut extrusion_path_bbox = BoundingBox::new();
                for ej in &extrusion.junctions {
                    extrusion_path_bbox.merge_point(ej.p);
                }

                let mut lower_slices_paths = ZPaths::new();
                bbox_offset_scaled_epsilon(&mut extrusion_path_bbox);
                for poly in &self.m_lower_slices_polygons {
                    let clipped = clip_clipper_polygon_with_subject_bbox(poly, &extrusion_path_bbox, false);
                    if !clipped.points.is_empty() {
                        lower_slices_paths.push(clipped.points.iter().map(|pt| (pt.x, pt.y, 0)).collect());
                    }
                }

                // get non-overhang paths by intersecting this loop with the grown lower slices
                extrusion_paths_append_zpaths(&mut paths, &clip_extrusion(&extrusion_path, &lower_slices_paths, ClipType::Intersection), role, flow, 0.);

                // Always reverse extrusion if use fuzzy skin: https://github.com/SoftFever/OrcaSlicer/pull/2413#issuecomment-1769735357
                if overhangs_reverse && self.has_fuzzy_skin {
                    if pg_extrusion.is_contour {
                        *steep_overhang_contour = true;
                    } else if self.has_fuzzy_hole {
                        *steep_overhang_hole = true;
                    }
                }
                // Detect steep overhang
                // Skip the check if we already found steep overhangs
                let found_steep_overhang = if pg_extrusion.is_contour { *steep_overhang_contour } else { *steep_overhang_hole };
                if overhangs_reverse && !found_steep_overhang {
                    // `std::map<double, ExtrusionPaths> recognization_paths`: the paths by their width.
                    let mut recognization_paths: Vec<(f64, Polylines)> = Vec::new();
                    for path in &paths {
                        match recognization_paths.iter_mut().find(|(width, _)| *width == path.width) {
                            Some((_, polylines)) => polylines.push(path.polyline.clone()),
                            None => recognization_paths.push((path.width, vec![path.polyline.clone()])),
                        }
                    }
                    recognization_paths.sort_by(|a, b| a.0.total_cmp(&b.0));
                    for (width, be_clipped) in &recognization_paths {
                        let mut extrusion_bboxs = BoundingBox::new();
                        for p in be_clipped.iter().flat_map(|p| &p.points) {
                            extrusion_bboxs.merge_point(*p);
                        }

                        if detect_steep_overhang(
                            self.config,
                            pg_extrusion.is_contour,
                            &extrusion_bboxs,
                            *width,
                            &|limiton_polygons| !diff_pl(be_clipped.as_slice(), limiton_polygons.as_slice()).is_empty(),
                            self.lower_slices,
                            steep_overhang_contour,
                            steep_overhang_hole,
                        ) {
                            break;
                        }
                    }
                }

                // get overhang paths by checking what parts of this loop fall
                // outside the grown lower slices (thus where the distance between
                // the loop centerline and original lower slices is >= half nozzle diameter
                extrusion_paths_append_zpaths(
                    &mut paths,
                    &clip_extrusion(&extrusion_path, &lower_slices_paths, ClipType::Difference),
                    ExtrusionRole::OverhangPerimeter,
                    &self.overhang_flow,
                    0.,
                );

                // Reapply the nearest point search for starting point.
                // We allow polyline reversal because Clipper may have randomly reversed polylines during clipping.
                // Arachne sometimes creates extrusion with zero-length (just two same endpoints);
                if !paths.is_empty() {
                    let mut start_point = paths[0].first_point();
                    if !extrusion.is_closed {
                        // Especially for open extrusion, we need to select a starting point that is at the start
                        // or the end of the extrusions to make one continuous line. Also, we prefer a non-overhang
                        // starting point.
                        let mut point_occurrence = LibcxxUnorderedPointMap::new();
                        for path in &paths {
                            point_occurrence.entry(path.polyline.first_point()).0 += 1;
                            point_occurrence.entry(path.polyline.last_point()).0 += 1;
                            if path.role == ExtrusionRole::OverhangPerimeter {
                                point_occurrence.entry(path.polyline.first_point()).1 = true;
                                point_occurrence.entry(path.polyline.last_point()).1 = true;
                            }
                        }

                        // Prefer non-overhang point as a starting point.
                        for (pt, (occurrence, is_overhang)) in point_occurrence.in_order() {
                            if occurrence == 1 {
                                start_point = pt;
                                if !is_overhang {
                                    break;
                                }
                            }
                        }
                    }

                    libslic3r::shortest_path::chain_and_reorder_extrusion_paths(&mut paths, Some(&start_point));

                    if overhangs_reverse && paths.iter().any(|path| path.role == ExtrusionRole::OverhangPerimeter) {
                        if pg_extrusion.is_contour {
                            *steep_overhang_contour = true;
                        } else {
                            *steep_overhang_hole = true;
                        }
                    }
                }
            } else {
                if overhangs_reverse && self.above_first_object_layer() {
                    // Always reverse if detect overhang wall is not enabled
                    *steep_overhang_contour = true;
                    *steep_overhang_hole = true;
                }

                extrusion_paths_append_line(&mut paths, extrusion, role, flow, 0.);
            }

            // Append paths to collection.
            if !paths.is_empty() {
                let inset_idx = extrusion.inset_idx as i32;
                if extrusion.is_closed {
                    let mut extrusion_loop =
                        ExtrusionLoop::new(paths, if pg_extrusion.is_contour { ExtrusionLoopRole::DEFAULT } else { ExtrusionLoopRole::PERIMETER_HOLE });
                    extrusion_loop.make_counter_clockwise();
                    extrusion_coll.push(Entity { entity: ExtrusionEntityType::Loop(extrusion_loop), inset_idx });
                } else {
                    // Because we are processing one ExtrusionLine all ExtrusionPaths should form one connected path.
                    // But there is possibility that due to numerical issue there is poss
                    let mut push = |multi_path: ExtrusionMultiPath| extrusion_coll.push(Entity { entity: ExtrusionEntityType::MultiPath(multi_path), inset_idx });
                    let mut multi_path = ExtrusionMultiPath::new();
                    for path in paths {
                        if multi_path.paths.last().is_some_and(|back| back.last_point() != path.first_point()) {
                            push(std::mem::replace(&mut multi_path, ExtrusionMultiPath::new()));
                        }
                        multi_path.paths.push(path);
                    }
                    push(multi_path);
                }
            }
        }

        extrusion_coll
    }

    /// PerimeterGenerator.cpp:2103-2552 `void PerimeterGenerator::process_arachne()`. Thanks, Cura developers, for
    /// implementing an algorithm for generating perimeters with variable width (Arachne) that is based on the paper "A
    /// framework for adaptive width control of dense contour-parallel toolpaths in fused deposition modeling".
    pub fn process_arachne(&mut self) {
        group_region_by_fuzzify(self);

        // other perimeters
        self.m_mm3_per_mm = self.perimeter_flow.mm3_per_mm_or_throw();
        let perimeter_spacing = self.perimeter_flow.scaled_spacing();

        // external perimeters
        self.m_ext_mm3_per_mm = self.ext_perimeter_flow.mm3_per_mm_or_throw();
        let ext_perimeter_width = self.ext_perimeter_flow.scaled_width();
        let ext_perimeter_spacing = self.ext_perimeter_flow.scaled_spacing();
        let ext_perimeter_spacing2 = scaled_coord_of_float(0.5f32 * (self.ext_perimeter_flow.spacing() as f32 + self.perimeter_flow.spacing() as f32));

        // overhang perimeters
        self.m_mm3_per_mm_overhang = self.overhang_flow.mm3_per_mm_or_throw();

        // solid infill
        let solid_infill_spacing = self.solid_infill_flow.scaled_spacing();

        // prepare grown lower layer slices for overhang detection
        self.prepare_lower_slices_polygons();

        let mut all_surfaces: Vec<Surface> = self.slices.to_vec();

        self.process_no_bridge(&mut all_surfaces, perimeter_spacing, ext_perimeter_width);
        let surface_simplify_resolution = self.surface_simplify_resolution();
        let wall_sequence = self.config.int("wall_sequence");
        let only_one_wall_top = self.config.boolean("only_one_wall_top");
        // we need to process each island separately because we might have different
        // extra perimeters for each one
        for surface in &all_surfaces {
            let bead_width_0 = ext_perimeter_spacing;
            // detect how many perimeters must be generated for this island
            let mut loop_number = self.config.int("wall_loops") + surface.extra_perimeters as i32 - 1; // 0-indexed loops
            let sparse_infill_density = self.config.float("sparse_infill_density") as i32;
            if self.config.boolean("alternate_extra_wall") && self.layer_id % 2 == 1 && !self.m_spiral_vase && sparse_infill_density > 0 {
                // add alternating extra wall
                loop_number += 1;
            }

            // Set the bottommost layer to be one wall
            let is_bottom_layer = self.layer_id == self.object_config.int("raft_layers");
            if is_bottom_layer && self.config.boolean("only_one_wall_first_layer") {
                loop_number = 0;
            }

            // Orca: set the topmost layer to be one wall according to the config
            let is_topmost_layer = self.upper_slices.is_none();
            if is_topmost_layer && loop_number > 0 && only_one_wall_top {
                loop_number = 0;
            }

            let apply_precise_outer_wall = self.config.boolean("precise_outer_wall") && wall_sequence == wall_sequence::INNER_OUTER;
            // Orca: properly adjust offset for the outer wall if precise_outer_wall is enabled.
            let last: ExPolygons = offset_ex(
                simplify_p(&surface.expolygon, surface_simplify_resolution).as_slice(),
                if apply_precise_outer_wall {
                    -((ext_perimeter_width - ext_perimeter_spacing) as f32)
                } else {
                    -((ext_perimeter_width as f64 / 2. - ext_perimeter_spacing as f64 / 2.) as f32)
                },
            );

            let mut input_params = make_paths_params(self.layer_id, self.object_config, self.print_config);
            // Set params is_top_or_bottom_layer for adjusting short-wall removal sensitivity.
            input_params.is_top_or_bottom_layer = is_bottom_layer || is_topmost_layer;

            let mut wall_0_inset = 0i64;
            if apply_precise_outer_wall {
                wall_0_inset = -(ext_perimeter_width / 2 - ext_perimeter_spacing / 2);
            }

            //PS: One wall top surface for Arachne
            let mut top_expolygons = ExPolygons::new();
            // Calculate how many inner loops remain when TopSurfaces is selected.
            let inner_loop_number = if only_one_wall_top && self.upper_slices.is_some() { loop_number - 1 } else { -1 };

            // Set one perimeter when TopSurfaces is selected.
            if only_one_wall_top && loop_number > 0 {
                loop_number = 0;
            }

            let last_p: Polygons = to_polygons(&last);
            let wall_tool_paths = |outline: Polygons, bead_width_0: i64, inset_count: i32, wall_0_inset: i64| {
                WallToolPaths::new(outline, bead_width_0, perimeter_spacing, inset_count as usize, wall_0_inset, self.layer_height, input_params)
            };
            let mut paths = wall_tool_paths(last_p.clone(), bead_width_0, loop_number + 1, wall_0_inset);
            let mut perimeters: Vec<VariableWidthLines> = paths.get_tool_paths().clone();
            let mut infill_contour: ExPolygons = union_ex_polygons(paths.get_inner_contour());

            // Check if there are some remaining perimeters to generate (the number of perimeters
            // is greater than one together with enabled the single perimeter on top surface feature).
            if inner_loop_number >= 0 {
                // Infill contour bounding box.
                let mut infill_contour_bbox = get_extents(&infill_contour);
                bbox_offset_scaled_epsilon(&mut infill_contour_bbox);

                let perimeter_width = self.perimeter_flow.scaled_width();

                // Get top ExPolygons from current infill contour.
                let upper_slices_clipped = self.upper_slices_clipped(&infill_contour_bbox);

                top_expolygons = diff_ex(infill_contour.as_slice(), upper_slices_clipped.as_slice());

                if !top_expolygons.is_empty() {
                    if let Some(lower_slices) = self.lower_slices {
                        let bridge_offset = i64::max(ext_perimeter_spacing, perimeter_width) as f32;
                        let lower_slices_clipped = clip_to_bbox(lower_slices, &infill_contour_bbox);
                        let current_slices_bridges = offset_ex(diff_ex(top_expolygons.as_slice(), lower_slices_clipped.as_slice()).as_slice(), bridge_offset);

                        // Remove bridges from top surface polygons.
                        top_expolygons = diff_ex(top_expolygons.as_slice(), current_slices_bridges.as_slice());
                    }

                    // Filter out areas that are too thin and expand top surface polygons a bit to hide the wall line.
                    // ORCA: skip if the top surface area is smaller than "min_width_top_surface"
                    let top_surface_min_width = f32::max(
                        ext_perimeter_spacing as f32 / 4. + scale_(0.00001) as f32,
                        scale_(self.config.float_or_percent("min_width_top_surface").get_abs_value(unscale_(perimeter_width as f64))) as f32 / 4.,
                    );
                    // Shrink the polygon to remove the small areas, then expand it back out plus a maragin to hide the wall line a little.
                    // ORCA: Expand the polygon with half the perimeter width in addition to the contracted amount,
                    // not the full perimeter width as PS does, to enable thin lettering to print on the top surface without nozzle collisions
                    // due to thin lines being generated
                    // PerimeterGenerator.cpp:2122-2124: external infill margin
                    let offset_top_surface = if crate::pin_e8f1aa0!("INFILL_MARGIN") {
                        let wall_loops = self.config.int("wall_loops") as i64;
                        let max_perimeters_width = unscale_((ext_perimeter_width + perimeter_spacing * (wall_loops - 1)) as f64);
                        scale_(self.config.float_or_percent("external_infill_margin").get_abs_value(if wall_loops == 0 { 0. } else { max_perimeters_width })) as i64
                    } else {
                        0
                    };
                    top_expolygons = offset2_ex(
                        top_expolygons.as_slice(),
                        -top_surface_min_width,
                        offset_top_surface as f32 + top_surface_min_width + (perimeter_width as f64 * 0.85) as f32,
                    );

                    // Get the not-top ExPolygons (including bridges) from current slices and expanded real top ExPolygons (without bridges).
                    let not_top_expolygons = diff_ex(infill_contour.as_slice(), top_expolygons.as_slice());

                    // Get final top ExPolygons.
                    top_expolygons = intersection_ex(top_expolygons.as_slice(), infill_contour.as_slice());

                    let not_top_polygons = to_polygons(&offset_ex(not_top_expolygons.as_slice(), wall_0_inset as f32));
                    let mut inner_wall_tool_paths = wall_tool_paths(not_top_polygons, perimeter_spacing, inner_loop_number + 1, 0);
                    let mut inner_perimeters: Vec<VariableWidthLines> = inner_wall_tool_paths.get_tool_paths().clone();

                    // Recalculate indexes of inner perimeters before merging them.
                    if !perimeters.is_empty() {
                        for el in inner_perimeters.iter_mut().flatten() {
                            el.inset_idx += 1;
                        }
                    }

                    perimeters.extend(inner_perimeters);
                    infill_contour = top_expolygons.as_slice().union_ex(inner_wall_tool_paths.get_inner_contour().as_slice());
                } else {
                    // There is no top surface ExPolygon, so we call Arachne again with parameters
                    // like when the single perimeter feature is disabled.
                    let mut no_single_perimeter_tool_paths = wall_tool_paths(last_p, bead_width_0, inner_loop_number + 2, wall_0_inset);
                    perimeters = no_single_perimeter_tool_paths.get_tool_paths().clone();
                    infill_contour = union_ex_polygons(no_single_perimeter_tool_paths.get_inner_contour());
                }
            }
            //PS

            let loop_number = perimeters.len() as i32 - 1;

            // disable inner outer inner algorithm after the first layer
            let is_outer_wall_first = wall_sequence == wall_sequence::OUTER_INNER || (self.layer_id != 0 && wall_sequence == wall_sequence::INNER_OUTER_INNER);

            let perimeters_len = perimeters.len();
            let mut all_extrusions: Vec<ExtrusionLine> =
                if is_outer_wall_first { perimeters.into_iter().flatten().collect() } else { perimeters.into_iter().rev().flatten().collect() };

            let mut ordered_extrusions = order_extrusions(&all_extrusions, is_outer_wall_first);

            if wall_sequence == wall_sequence::INNER_OUTER_INNER && ordered_extrusions.len() > 2 {
                // 3 walls minimum needed to do inner outer inner ordering
                self.sandwich_order_arachne(&all_extrusions, &mut ordered_extrusions, apply_precise_outer_wall);
            }

            let wall_direction = self.config.int("wall_direction");
            // Skip steep overhang detection if wall direction is specified
            let mut steep_overhang_contour = wall_direction != WallDirection::Auto as i32;
            let mut steep_overhang_hole = steep_overhang_contour;
            let mut extrusion_coll = self.traverse_extrusions(&mut all_extrusions, &ordered_extrusions, &mut steep_overhang_contour, &mut steep_overhang_hole);
            if !extrusion_coll.is_empty() {
                // All walls are counter-clockwise initially, so we don't need to reorient it if that's what we want
                if wall_direction != WallDirection::CounterClockwise as i32 {
                    reorient_perimeters(
                        &mut extrusion_coll,
                        steep_overhang_contour,
                        steep_overhang_hole,
                        // Reverse internal only if the wall direction is auto
                        self.config.boolean("overhang_reverse_internal_only") && wall_direction == WallDirection::Auto as i32,
                    );
                }
                let mut collection = ExtrusionEntityCollection::new();
                collection.entities = extrusion_coll.into_iter().map(Entity::into_wall).collect();
                self.loops.push(collection);
            }

            let spacing = if perimeters_len == 1 { ext_perimeter_spacing2 } else { perimeter_spacing };

            if offset_ex(infill_contour.as_slice(), -((spacing as f64 / 2.) as f32)).is_empty() {
                infill_contour.clear(); // Infill region is too small, so let's filter it out.
            }

            // create one more offset to be used as boundary for fill
            // we offset by half the perimeter spacing (to get to the actual infill boundary)
            // and then we offset back and forth by half the infill spacing to only consider the
            // non-collapsing regions
            let mut inset = if loop_number < 0 {
                0
            } else if loop_number == 0 {
                // one loop
                ext_perimeter_spacing
            } else {
                // two or more loops?
                perimeter_spacing
            };
            let overlap = |key: &str| scale_(percent_abs_value(self.config.float(key), unscale_(inset as f64))) as i64;
            let top_inset = overlap("top_bottom_infill_wall_overlap");
            inset = if is_topmost_layer || is_bottom_layer { overlap("top_bottom_infill_wall_overlap") } else { overlap("infill_wall_overlap") };

            // simplify infill contours according to resolution
            let mut pp = Polygons::new();
            for ex in &infill_contour {
                pp.extend(simplify_p(ex, self.m_scaled_resolution));
            }
            let not_filled_exp = union_ex_polygons(&pp);
            // collapse too narrow infill areas
            let min_perimeter_infill_spacing = (solid_infill_spacing as f64 * (1. - INSET_OVERLAP_TOLERANCE)) as i64;

            let mut infill_exp = offset2_ex(
                not_filled_exp.as_slice(),
                ((-min_perimeter_infill_spacing) as f64 / 2.) as f32,
                (inset as f64 + min_perimeter_infill_spacing as f64 / 2.) as f32,
            );
            // append infill areas to fill_surfaces
            if !top_expolygons.is_empty() {
                infill_exp = union_ex_2(&infill_exp, &offset_ex(top_expolygons.as_slice(), top_inset as f64 as f32));
            }
            self.append_fill_surfaces(&infill_exp);

            self.apply_extra_perimeters(&infill_exp);

            // BBS: get the no-overlap infill expolygons
            {
                let mut poly_without_overlap = offset2_ex(
                    not_filled_exp.as_slice(),
                    ((-min_perimeter_infill_spacing) as f64 / 2.) as f32,
                    (min_perimeter_infill_spacing as f64 / 2.) as f32,
                );
                if !top_expolygons.is_empty() {
                    poly_without_overlap = union_ex_2(&poly_without_overlap, &top_expolygons);
                }
                self.fill_no_overlap.extend(poly_without_overlap);
            }
        }
    }

    /// PerimeterGenerator.cpp:2386-2476: the inner-outer-inner order of the walls of an island.
    fn sandwich_order_arachne(&self, lines: &[ExtrusionLine], ordered_extrusions: &mut Vec<PerimeterGeneratorArachneExtrusion>, apply_precise_outer_wall: bool) {
        // To address any remaining scenarios where the outer perimeter contour is not first on the list as arachne sometimes reorders the perimeters when clustering
        // for OI mode that is used the basis for IOI
        bring_contours_to_front(lines, ordered_extrusions);

        // Get searching thresholds. For an external perimeter we take the external perimeter spacing/2 plus the internal perimeter spacing/2 and expand by the factor
        // rounding errors. When precise wall is enabled, the external perimeter full spacing is used.
        let ext_spacing = self.ext_perimeter_flow.scaled_spacing() as f64;
        let half_spacing = self.perimeter_flow.scaled_spacing() as f64 / 2.0;
        // Precise outer wall: use "full external spacing". Normal: half ext spacing + half int spacing
        let threshold_external = (if apply_precise_outer_wall { ext_spacing + half_spacing } else { ext_spacing / 2.0 + half_spacing }) as i64;

        // For the intenal perimeter threshold, the distance is the internal perimeter spacing expanded by the factor to cover rounding errors.
        let threshold_internal = self.perimeter_flow.scaled_spacing();

        // Re-order extrusions based on distance
        // Alorithm will aggresively optimise for the appearance of the outermost perimeter
        *ordered_extrusions = reorder_perimeters_by_proximity(lines, ordered_extrusions, threshold_external, threshold_internal);
        sandwich_order_islands(lines, ordered_extrusions);
    }
}

/// PerimeterGenerator.cpp:2401-2465: the inner-outer-inner order within each island of `ordered_extrusions`, whose walls
/// are in the order of their distance from the outer wall.
pub fn sandwich_order_islands(lines: &[ExtrusionLine], ordered_extrusions: &mut [PerimeterGeneratorArachneExtrusion]) {
    let reordered_extrusions = ordered_extrusions.to_vec(); // copy them into the reordered extrusions vector to allow for IOI operations to be performed below without altering the base ordered extrusions list.

    // Now start the sandwich mode wall re-ordering using the reordered_extrusions as the basis
    // scan to find the external perimeter, first internal, second internal and last perimeter in the island.
    // We then advance the position index to move to the second island and continue until there are no more
    // perimeters left.
    let size = reordered_extrusions.len() as i32;
    let mut position = 0i32; // index to run the re-ordering for multiple external perimeters in a single island.
    while position < size {
        // initialise all index values to -1
        let mut outer = -1i32;
        let mut first_internal = -1i32;
        let mut second_internal = -1i32;
        let mut max_internal = size - 1; // initialise the maximum internal perimeter to the last perimeter on the extrusion list
        // run through the walls to get the index values that need re-ordering until the first one for each
        // is found. Start at "position" index to enable the for loop to iterate for multiple external
        // perimeters in a single island
        let mut arr_i = position;
        while arr_i < size {
            let inset_idx = lines[reordered_extrusions[arr_i as usize].extrusion].inset_idx;
            match inset_idx {
                // external perimeter
                0 if outer == -1 => outer = arr_i,
                // first internal wall
                1 if first_internal == -1 && arr_i > outer && outer != -1 => first_internal = arr_i,
                // second internal wall
                2 if second_internal == -1 && arr_i > first_internal && outer != -1 => second_internal = arr_i,
                _ => {}
            }
            if outer > -1 && first_internal > -1 && inset_idx == 0 {
                // found a new external perimeter after we've found at least a first internal perimeter to re-order.
                // This means we entered a new island.
                arr_i -= 1; //step back one perimeter
                max_internal = arr_i; // new maximum internal perimeter is now this as we have found a new external perimeter, hence a new island.
                break; // exit the for loop
            }
            arr_i += 1;
        }

        if outer > -1 && first_internal > -1 && second_internal > -1 {
            // found all three perimeters to re-order? If not the perimeters will be processed outside in.
            // go inside out towards the external perimeter (perimeters in reverse order) and store all internal perimeters until the first one identified with inset index 2
            let inside_out = (position..=max_internal).rev().filter(|arr_j| *arr_j >= second_internal);
            // go outside in and map the remaining perimeters (external and first internal wall(s)) using the outside in wall order
            let inner_outer_extrusions: Vec<_> = inside_out.chain(position..second_internal).map(|arr_j| reordered_extrusions[arr_j as usize]).collect();

            // replace perimeter array with the new re-ordered array
            ordered_extrusions[position as usize..=max_internal as usize].copy_from_slice(&inner_outer_extrusions);
        }
        // go to the next perimeter from the current position to continue scanning for external walls in the same island
        position = arr_i + 1;
    }
}

/// PerimeterGenerator.cpp:2300-2384: the order of the extrusions of an island, by their constraints and by the distance.
pub fn order_extrusions(all_extrusions: &[ExtrusionLine], is_outer_wall_first: bool) -> Vec<PerimeterGeneratorArachneExtrusion> {
    // Find topological order with constraints from extrusions_constrains.
    let mut blocked = vec![0usize; all_extrusions.len()]; // Value indicating how many extrusions it is blocking (preceding extrusions) an extrusion.
    let mut blocking: Vec<Vec<usize>> = vec![Vec::new(); all_extrusions.len()]; // Each extrusion contains a vector of extrusions that are blocked by this extrusion.

    // The constraints are counted and walked as a whole: their own order does not matter.
    let refs: Vec<&ExtrusionLine> = all_extrusions.iter().collect();
    for (before, after) in WallToolPaths::get_region_order(&refs, is_outer_wall_first) {
        blocked[after] += 1;
        blocking[before].push(after);
    }

    let mut processed = vec![false; all_extrusions.len()]; // Indicate that the extrusion was already processed.
    let mut current_position = all_extrusions.first().and_then(|e| e.junctions.first()).map_or(Point::new(0, 0), |j| j.p); // Some starting position.
    let mut ordered_extrusions: Vec<PerimeterGeneratorArachneExtrusion> = Vec::with_capacity(all_extrusions.len()); // To store our result in. At the end we'll std::swap.

    while ordered_extrusions.len() < all_extrusions.len() {
        let mut best_candidate = 0usize;
        let mut best_distance_sqr = f64::MAX;
        let mut is_best_closed = false;

        let mut available_candidates: Vec<usize> = (0..all_extrusions.len()).filter(|c| !processed[*c] && blocked[*c] == 0).collect();

        libcxx_sort(&mut available_candidates, |a_idx: &usize, b_idx: &usize| -> bool {
            !all_extrusions[*a_idx].is_closed & all_extrusions[*b_idx].is_closed
        });

        for &candidate_path_idx in &available_candidates {
            let path = &all_extrusions[candidate_path_idx];

            if path.junctions.is_empty() {
                // No vertices in the path. Can't find the start position then or really plan it in. Put that at the end.
                if best_distance_sqr == f64::MAX {
                    best_candidate = candidate_path_idx;
                    is_best_closed = path.is_closed;
                }
                continue;
            }

            let candidate_position = path.junctions[0].p;
            let (dx, dy) = ((current_position.x - candidate_position.x) as f64, (current_position.y - candidate_position.y) as f64);
            let distance_sqr = (dx * dx + dy * dy).sqrt();
            if distance_sqr < best_distance_sqr {
                // Closer than the best candidate so far.
                if path.is_closed || best_distance_sqr != f64::MAX || !is_best_closed {
                    best_candidate = candidate_path_idx;
                    best_distance_sqr = distance_sqr;
                    is_best_closed = path.is_closed;
                }
            }
        }

        let best_path = &all_extrusions[best_candidate];
        ordered_extrusions.push(PerimeterGeneratorArachneExtrusion { extrusion: best_candidate, is_contour: best_path.is_contour() });
        processed[best_candidate] = true;
        for &unlocked_idx in &blocking[best_candidate] {
            blocked[unlocked_idx] = blocked[unlocked_idx].wrapping_sub(1);
        }

        if !best_path.junctions.is_empty() {
            //If all paths were empty, the best path is still empty. We don't upate the current position then.
            current_position = if best_path.is_closed {
                best_path.junctions[0].p //We end where we started.
            } else {
                best_path.junctions[best_path.junctions.len() - 1].p //Pick the other end from where we started.
            };
        }
    }
    ordered_extrusions
}
