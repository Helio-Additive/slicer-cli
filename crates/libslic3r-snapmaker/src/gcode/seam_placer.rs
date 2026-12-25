//! Snapmaker Orca's `GCode/SeamPlacer.cpp` and `.hpp`.
//!
//! The parts that read the same in Bambu Studio's file (the sampled visibility of the mesh, the painted triangles, the
//! angles of a polygon, the corner penalty) are the shared `libslic3r::gcode::seam_placer`.

use crate::aabb_tree_lines::LinesDistancer;
use crate::config_access::ConfigAccess;
use crate::extrusion_entity::get_closest_path_and_point;
use crate::g_code::entity_role;
use crate::gcode::extrusion_processor::{to_unscaled_linesf, unscaled};
use crate::print::{layer_object_config, object_config, raft_layers, Print};
use libslic3r::extrusion_entity::{ClosestPathPoint, ExtrusionEntityType, ExtrusionLoop, ExtrusionRole};
use libslic3r::flow::FlowRole;
use libslic3r::gcode::seam_placer::{
    calculate_polygon_angles_at_vertices, compute_angle_penalty, compute_global_occlusion_from, eigen_normalized_2f, eigen_normalized_3f,
    gather_enforcers_blockers, gauss, seam_find_nearby_points, EnforcedBlockedSeamPoint, GlobalModelInfo, Vec2f, Vec3f, ANGLE_IMPORTANCE_ALIGNED,
    ANGLE_IMPORTANCE_NEAREST, ENFORCER_OVERSAMPLING_DISTANCE, OVERHANG_ANGLE_THRESHOLD, SEAM_ALIGN_MINIMUM_STRING_SEAMS, SEAM_ALIGN_MM_PER_SEGMENT,
    SEAM_ALIGN_SCORE_TOLERANCE, SEAM_ALIGN_TOLERABLE_DIST_FACTOR, SHARP_ANGLE_SNAPPING_THRESHOLD,
};
use libslic3r::geometry::bicubic::CubicBSplineKernel;
use libslic3r::geometry::curves::fit_cubic_bspline;
use libslic3r::geometry::{Point, Polygon, Vec2d};
use libslic3r::kd_tree_indirect::{find_closest_point_eps, KDTreeIndirect};
use libslic3r::layer::{Layer, LayerRegion};
use libslic3r::libslic3r::{scaling_factor, EPSILON};
use libslic3r::print_object::PrintObject;
use libslic3r::triangle_set_sampling::{eigen_dot3f, eigen_squared_norm3f};
use libslic3r::utils::next_idx_modulo;
use std::collections::VecDeque;
use std::sync::Arc;

/// PrintConfig.hpp:179-181 `enum SeamPosition`
#[allow(non_camel_case_types)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SeamPosition {
    spNearest,
    spAligned,
    spAlignedBack,
    spRear,
    spRandom,
}

impl SeamPosition {
    fn from_config(value: i32) -> Self {
        match value {
            0 => SeamPosition::spNearest,
            1 => SeamPosition::spAligned,
            2 => SeamPosition::spAlignedBack,
            3 => SeamPosition::spRear,
            _ => SeamPosition::spRandom,
        }
    }
}

/// SeamPlacer.hpp:42-53 `struct Perimeter`
#[derive(Clone, Debug)]
struct Perimeter {
    start_index: usize,
    end_index: usize,
    seam_index: usize,
    flow_width: f32,
    /// During alignment, a final position may be stored here. In that case, finalized is set to true.
    finalized: bool,
    final_seam_position: Vec3f,
}

/// SeamPlacer.hpp:58-77 `struct SeamCandidate`
#[derive(Clone, Debug)]
struct SeamCandidate {
    position: Vec3f,
    /// The index of the loop of this point in the layer's perimeters.
    perimeter: usize,
    /// `perimeter.flow_width`
    flow_width: f32,
    visibility: f32,
    overhang: f32,
    /// FIDELITY-NOTE: the C++ leaves the value of the first layer uninitialized.
    unsupported_dist: f32,
    /// distance inside the merged layer regions, for detecting perimeter points which are hidden inside the print
    embedded_distance: f32,
    local_ccw_angle: f32,
    r#type: EnforcedBlockedSeamPoint,
    /// marks this candidate as central point of enforced segment on the perimeter - important for alignment
    central_enforcer: bool,
}

/// SeamPlacer.hpp:79-87 and 92: the tree reads the positions of the candidates.
type SeamCandidatesTree = KDTreeIndirect<3, f32, Box<dyn Fn(usize, usize) -> f32 + Send + Sync>>;

/// SeamPlacer.hpp:94-99 `struct LayerSeams`
#[derive(Default)]
struct LayerSeams {
    perimeters: Vec<Perimeter>,
    points: Vec<SeamCandidate>,
    points_tree: Option<SeamCandidatesTree>,
}

impl LayerSeams {
    fn perimeter(&self, point_index: usize) -> &Perimeter {
        &self.perimeters[self.points[point_index].perimeter]
    }

    fn points_tree(&self) -> &SeamCandidatesTree {
        self.points_tree.as_ref().expect("gather_seam_candidates built the tree")
    }
}

/// SeamPlacer.cpp:406-450 `Polygons extract_perimeter_polygons(const Layer *layer, std::vector<const LayerRegion*>
/// &corresponding_regions_out)`
fn extract_perimeter_polygons<'l>(print: &Print<'_>, layer: &'l Layer) -> Vec<(Polygon, Option<&'l LayerRegion>)> {
    let mut polygons = Vec::new();
    for layer_region in layer.regions() {
        for ex_entity in &print.perimeters(layer_region).entities {
            let mut p = Vec::new();
            if let ExtrusionEntityType::Collection(collection) = ex_entity {
                // collection of inner, outer, and overhang perimeters
                for perimeter in &collection.entities {
                    let mut role = entity_role(perimeter);
                    if let ExtrusionEntityType::Loop(extrusion_loop) = perimeter {
                        if extrusion_loop.paths.iter().any(|path| path.role == ExtrusionRole::ExternalPerimeter) {
                            role = ExtrusionRole::ExternalPerimeter;
                        }
                    }
                    if role == ExtrusionRole::ExternalPerimeter {
                        let mut p = Vec::new();
                        collect_points(perimeter, &mut p);
                        polygons.push((Polygon::from_points(p), Some(layer_region)));
                    }
                }
                if polygons.is_empty() {
                    collect_points(ex_entity, &mut p);
                    polygons.push((Polygon::from_points(p), Some(layer_region)));
                }
            } else {
                collect_points(ex_entity, &mut p);
                polygons.push((Polygon::from_points(p), Some(layer_region)));
            }
        }
    }

    if polygons.is_empty() {
        // If there are no perimeter polygons for whatever reason (disabled perimeters .. ) insert dummy point
        // it is easier than checking everywhere if the layer is not emtpy, no seam will be placed to this layer anyway
        polygons.push((Polygon::from_points(vec![Point::new(0, 0)]), None));
    }
    polygons
}

/// ExtrusionEntity.hpp `collect_points` of the entity classes
fn collect_points(entity: &ExtrusionEntityType, dst: &mut Vec<Point>) {
    match entity {
        ExtrusionEntityType::Path(path) => dst.extend_from_slice(path.polyline.points()),
        ExtrusionEntityType::MultiPath(multi) => multi.paths.iter().for_each(|path| dst.extend_from_slice(path.polyline.points())),
        ExtrusionEntityType::Loop(l) => l.paths.iter().for_each(|path| dst.extend_from_slice(path.polyline.points())),
        ExtrusionEntityType::Collection(collection) => collection.entities.iter().for_each(|e| collect_points(e, dst)),
    }
}

/// `unscale(a) - unscale(b)`, its norm
fn unscaled_distance(a: &Point, b: &Point) -> f64 {
    let (a, b) = (unscaled(a), unscaled(b));
    let d = Vec2d::new(a.x - b.x, a.y - b.y);
    (d.x * d.x + d.y * d.y).sqrt()
}

/// SeamPlacer.cpp:452-598 `void process_perimeter_polygon(const Polygon &orig_polygon, float z_coord, const LayerRegion
/// *region, const GlobalModelInfo &global_model_info, PrintObjectSeamData::LayerSeams &result)`
fn process_perimeter_polygon(
    orig_polygon: &Polygon,
    z_coord: f32,
    region: Option<&LayerRegion>,
    layer_height: f64,
    global_model_info: &GlobalModelInfo,
    result: &mut LayerSeams,
) -> Result<(), String> {
    if orig_polygon.len() == 0 {
        return Ok(());
    }
    let mut polygon = orig_polygon.clone();
    let was_clockwise = polygon.make_counter_clockwise();
    let flow = region.map(|region| region.flow(FlowRole::ExternalPerimeter, layer_height)).transpose().map_err(|e| e.to_string())?;
    let angle_arm_len = flow.as_ref().map_or(0.5f32, |flow| flow.nozzle_diameter() as f32);

    let points = polygon.points();
    let mut lengths: Vec<f32> = points.windows(2).map(|pair| unscaled_distance(&pair[0], &pair[1]) as f32).collect();
    lengths.push(unscaled_distance(&points[0], &points[points.len() - 1]).max(0.1) as f32);
    let polygon_angles = calculate_polygon_angles_at_vertices(&polygon, &lengths, angle_arm_len);

    let perimeter_index = result.perimeters.len();
    let start_index = result.points.len();
    let flow_width = flow.as_ref().map_or(0.0f32, |flow| flow.width() as f32);

    let mut orig_polygon_points: VecDeque<Vec3f> = points
        .iter()
        .map(|p| {
            let unscaled_p = unscaled(p);
            Vec3f::new(unscaled_p.x as f32, unscaled_p.y as f32, z_coord)
        })
        .collect();
    let first = orig_polygon_points[0];
    let mut oversampled_points: VecDeque<Vec3f> = VecDeque::new();
    let mut orig_angle_index = 0;
    let mut some_point_enforced = false;
    while !orig_polygon_points.is_empty() || !oversampled_points.is_empty() {
        let mut r#type = EnforcedBlockedSeamPoint::Neutral;
        let mut local_ccw_angle = 0.0f32;
        let mut orig_point = false;
        let position = if let Some(position) = oversampled_points.pop_front() {
            position
        } else {
            let position = orig_polygon_points.pop_front().expect("one of the two queues holds a point");
            local_ccw_angle = if was_clockwise { -polygon_angles[orig_angle_index] } else { polygon_angles[orig_angle_index] };
            orig_angle_index += 1;
            orig_point = true;
            position
        };

        if global_model_info.is_enforced(&position, flow_width) {
            r#type = EnforcedBlockedSeamPoint::Enforced;
        }
        if global_model_info.is_blocked(&position, flow_width) {
            r#type = EnforcedBlockedSeamPoint::Blocked;
        }
        some_point_enforced = some_point_enforced || r#type == EnforcedBlockedSeamPoint::Enforced;

        if orig_point {
            let pos_of_next = orig_polygon_points.front().copied().unwrap_or(first);
            let distance_to_next = norm3f(&(position - pos_of_next));
            if global_model_info.is_enforced(&position, distance_to_next) {
                let vec_to_next = eigen_normalized_3f(pos_of_next - position);
                let step_size = ENFORCER_OVERSAMPLING_DISTANCE;
                let mut step = step_size;
                while step < distance_to_next {
                    oversampled_points.push_back(position + vec_to_next * step);
                    step += step_size;
                }
            }
        }

        result.points.push(SeamCandidate {
            position,
            perimeter: perimeter_index,
            flow_width,
            visibility: 0.0,
            overhang: 0.0,
            unsupported_dist: 0.0,
            embedded_distance: 0.0,
            local_ccw_angle,
            r#type,
            central_enforcer: false,
        });
    }

    let end_index = result.points.len();
    result.perimeters.push(Perimeter { start_index, end_index, seam_index: 0, flow_width, finalized: false, final_seam_position: Vec3f::new(0.0, 0.0, 0.0) });

    if some_point_enforced {
        choose_central_enforcer(&mut result.points, start_index, end_index);
    }
    Ok(())
}

/// SeamPlacer.cpp:531-596: choose the longest patch (a continuous section of enforced points) and select the middle point
/// or sharp point (depending on the angle). This point will have high priority on this perimeter.
fn choose_central_enforcer(points: &mut [SeamCandidate], start_index: usize, end_index: usize) {
    let perimeter_size = end_index - start_index;
    let next_index = |idx: usize| start_index + next_idx_modulo(idx - start_index, perimeter_size);
    let enforced = |points: &[SeamCandidate], i: usize| points[i].r#type == EnforcedBlockedSeamPoint::Enforced;

    // a point at which the type changes is the start or the end of a patch
    let mut patches_starts_ends: Vec<usize> =
        (start_index..end_index).filter(|i| enforced(points, *i) != enforced(points, next_index(*i))).map(next_index).collect();
    // if patches_starts_ends are empty, it means that the whole perimeter is enforced.. don't do anything in that case
    if patches_starts_ends.is_empty() {
        return;
    }
    // if the first point in the patches is not enforced, it marks a patch end. in that case, put it to the end and start on next
    // to simplify the processing
    let mut start_on_second = false;
    if !enforced(points, patches_starts_ends[0]) {
        start_on_second = true;
        patches_starts_ends.push(patches_starts_ends[0]);
    }
    // now pick the longest patch
    let mut longest_patch = (0usize, 0usize);
    let patch_len = |start_end: (usize, usize)| {
        if start_end.1 < start_end.0 {
            start_end.0.wrapping_add(perimeter_size.wrapping_sub(start_end.1))
        } else {
            start_end.1 - start_end.0
        }
    };
    for patch_idx in (start_on_second as usize..patches_starts_ends.len()).step_by(2) {
        let current_patch = (patches_starts_ends[patch_idx], patches_starts_ends[patch_idx + 1]);
        if patch_len(longest_patch) < patch_len(current_patch) {
            longest_patch = current_patch;
        }
    }
    let mut viable_points_indices = Vec::new();
    let mut large_angle_points_indices = Vec::new();
    let mut point_idx = longest_patch.0;
    while point_idx != longest_patch.1 {
        viable_points_indices.push(point_idx);
        if points[point_idx].local_ccw_angle.abs() > SHARP_ANGLE_SNAPPING_THRESHOLD {
            large_angle_points_indices.push(point_idx);
        }
        point_idx = next_index(point_idx);
    }
    let chosen = if large_angle_points_indices.is_empty() { &viable_points_indices } else { &large_angle_points_indices };
    points[chosen[chosen.len() / 2]].central_enforcer = true;
}

/// SeamPlacer.cpp:738-850 `struct SeamComparator`
#[derive(Clone, Copy)]
struct SeamComparator {
    setup: SeamPosition,
    angle_importance: f32,
}

impl SeamComparator {
    fn new(setup: SeamPosition) -> Self {
        SeamComparator { setup, angle_importance: if setup == SeamPosition::spNearest { ANGLE_IMPORTANCE_NEAREST } else { ANGLE_IMPORTANCE_ALIGNED } }
    }

    /// `overhang + visibility + angle_importance * compute_angle_penalty(local_ccw_angle)`, one expression, fused
    fn penalty(&self, c: &SeamCandidate) -> f32 {
        self.angle_importance.mul_add(compute_angle_penalty(c.local_ccw_angle), c.overhang + c.visibility)
    }

    fn prefers_central_enforcer(&self) -> bool {
        self.setup == SeamPosition::spAligned || self.setup == SeamPosition::spAlignedBack
    }

    /// SeamPlacer.cpp:747-793. Standard comparator, must respect the requirements of comparators (e.g. give same result on
    /// same inputs) for sorting usage. Should return if a is better seamCandidate than b.
    fn is_first_better(&self, a: &SeamCandidate, b: &SeamCandidate, preffered_location: &Vec2f) -> bool {
        if self.prefers_central_enforcer() && a.central_enforcer != b.central_enforcer {
            return a.central_enforcer;
        }

        // Blockers/Enforcers discrimination, top priority
        if a.r#type != b.r#type {
            return a.r#type as i32 > b.r#type as i32;
        }

        // avoid overhangs
        if a.overhang > 0.0 || b.overhang > 0.0 {
            return a.overhang < b.overhang;
        }

        // prefer hidden points (more than 0.5 mm inside)
        if a.embedded_distance < -0.5 && b.embedded_distance > -0.5 {
            return true;
        }
        if b.embedded_distance < -0.5 && a.embedded_distance > -0.5 {
            return false;
        }

        if self.setup == SeamPosition::spRear && a.position.y != b.position.y {
            return a.position.y > b.position.y;
        }

        let distance_penalty = |c: &SeamCandidate| {
            if self.setup == SeamPosition::spNearest {
                1.0f32 - gauss((c.position.xy() - preffered_location).norm(), 0.0, 1.0, 0.005)
            } else {
                0.0
            }
        };

        // the penalites are kept close to range [0-1.x] however, it should not be relied upon
        self.penalty(a) + distance_penalty(a) < self.penalty(b) + distance_penalty(b)
    }

    /// SeamPlacer.cpp:795-845. Comparator used during alignment. If there is close potential aligned point, it is compared
    /// to the current seam point of the perimeter, to find out if the aligned point is not much worse than the current
    /// seam. Also used by the random seam generator.
    fn is_first_not_much_worse(&self, a: &SeamCandidate, b: &SeamCandidate) -> bool {
        // Blockers/Enforcers discrimination, top priority
        if self.prefers_central_enforcer() && a.central_enforcer != b.central_enforcer {
            // Prefer centers of enforcers.
            return a.central_enforcer;
        }
        if a.r#type == EnforcedBlockedSeamPoint::Enforced {
            return true;
        }
        if a.r#type == EnforcedBlockedSeamPoint::Blocked {
            return false;
        }
        if a.r#type != b.r#type {
            return a.r#type as i32 > b.r#type as i32;
        }

        // avoid overhangs
        if (a.overhang > 0.0 || b.overhang > 0.0) && (a.overhang - b.overhang).abs() > 0.1 * a.flow_width {
            return a.overhang < b.overhang;
        }

        // prefer hidden points (more than 0.5 mm inside)
        if a.embedded_distance < -0.5 && b.embedded_distance > -0.5 {
            return true;
        }
        if b.embedded_distance < -0.5 && a.embedded_distance > -0.5 {
            return false;
        }

        if self.setup == SeamPosition::spRandom {
            return true;
        }
        if self.setup == SeamPosition::spRear {
            return a.position.y + SEAM_ALIGN_SCORE_TOLERANCE * 5.0 > b.position.y;
        }

        let (penalty_a, penalty_b) = (self.penalty(a), self.penalty(b));
        penalty_a <= penalty_b || penalty_a - penalty_b < SEAM_ALIGN_SCORE_TOLERANCE
    }

    fn are_similar(&self, a: &SeamCandidate, b: &SeamCandidate) -> bool {
        self.is_first_not_much_worse(a, b) && self.is_first_not_much_worse(b, a)
    }
}

/// SeamPlacer.cpp:912-938 `pick_seam_point` and `pick_nearest_seam_point_index`: the best point of the perimeter that
/// starts at `start_index`.
fn best_seam_point_index(layer: &LayerSeams, start_index: usize, comparator: &SeamComparator, preffered_location: &Vec2f) -> usize {
    let end_index = layer.perimeter(start_index).end_index;
    let mut seam_index = start_index;
    for index in start_index..end_index {
        if comparator.is_first_better(&layer.points[index], &layer.points[seam_index], preffered_location) {
            seam_index = index;
        }
    }
    seam_index
}

/// SeamPlacer.cpp:940-1003 `void pick_random_seam_point(const std::vector<SeamCandidate> &perimeter_points, size_t
/// start_index)`: picks random seam point uniformly, respecting enforcers blockers and overhang avoidance.
fn pick_random_seam_point(layer: &mut LayerSeams, start_index: usize) {
    let comparator = SeamComparator::new(SeamPosition::spRandom);
    let perimeter_points = &layer.points;

    // algorithm keeps a list of viable points and their lengths. If it finds a point
    // that is much better than the viable_example_index (e.g. better type, no overhang; see is_first_not_much_worse)
    // then it throws away stored lists and starts from start
    // in the end, the list should contain points with same type (Enforced > Neutral > Blocked) and also only those which are not
    // big overhang.
    let mut viable_example_index = start_index;
    let end_index = layer.perimeter(start_index).end_index;
    struct Viable {
        /// Candidate seam point index.
        index: usize,
        edge_length: f32,
        edge: Vec3f,
    }
    let viable = |index: usize| {
        let edge = perimeter_points[if index == end_index - 1 { start_index } else { index + 1 }].position - perimeter_points[index].position;
        Viable { index, edge_length: norm3f(&edge), edge }
    };
    let mut viables: Vec<Viable> = Vec::new();

    let pseudornd_seed = perimeter_points[viable_example_index].position;
    let mut rand = (eigen_dot3f(&pseudornd_seed, &Vec3f::new(12.9898, 78.233, 133.3333)).sin() * 43758.547f32).abs();
    rand -= rand as i32 as f32;

    for index in start_index..end_index {
        if comparator.are_similar(&perimeter_points[index], &perimeter_points[viable_example_index]) {
            // index ok, push info into viables
            viables.push(viable(index));
        } else if comparator.is_first_not_much_worse(&perimeter_points[viable_example_index], &perimeter_points[index]) {
            // index is worse then viable_example_index, skip this point
        } else {
            // index is better than viable example index, update example, clear gathered info, start again
            viable_example_index = index;
            viables.clear();
            viables.push(viable(index));
        }
    }

    // now pick random point from the stored options
    let len_sum = viables.iter().fold(0.0f32, |acc, v| acc + v.edge_length);
    let mut picked_len = len_sum * rand;

    let mut point_idx = 0;
    while picked_len - viables[point_idx].edge_length > 0.0 {
        picked_len -= viables[point_idx].edge_length;
        point_idx += 1;
    }

    let seam_index = viables[point_idx].index;
    let final_seam_position = perimeter_points[seam_index].position + eigen_normalized_3f(viables[point_idx].edge) * picked_len;
    let perimeter_index = perimeter_points[start_index].perimeter;
    let perimeter = &mut layer.perimeters[perimeter_index];
    perimeter.seam_index = seam_index;
    perimeter.final_seam_position = final_seam_position;
    perimeter.finalized = true;
}

/// `tbb::parallel_for` over the layers: each thread takes a run of them.
fn for_each_layer(layers: &mut [LayerSeams], f: impl Fn(usize, &mut LayerSeams) -> Result<(), String> + Sync) -> Result<(), String> {
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
    let chunk = layers.len().div_ceil(threads).max(1);
    std::thread::scope(|scope| {
        let f = &f;
        let handles: Vec<_> = layers
            .chunks_mut(chunk)
            .enumerate()
            .map(|(chunk_idx, layers)| {
                scope.spawn(move || layers.iter_mut().enumerate().try_for_each(|(i, layer)| f(chunk_idx * chunk + i, layer)))
            })
            .collect();
        handles.into_iter().try_for_each(|handle| handle.join().unwrap_or_else(|panic| std::panic::resume_unwind(panic)))
    })
}

/// SeamPlacer.cpp:1007-1036 `void SeamPlacer::gather_seam_candidates(const PrintObject *po, const
/// SeamPlacerImpl::GlobalModelInfo &global_model_info)`
fn gather_seam_candidates(print: &Print<'_>, po: &PrintObject, global_model_info: &GlobalModelInfo) -> Result<Vec<LayerSeams>, String> {
    let object_layers = po.layers();
    let polygons: Vec<_> = object_layers.iter().map(|layer| extract_perimeter_polygons(print, layer)).collect();
    let mut layers: Vec<LayerSeams> = Vec::new();
    layers.resize_with(object_layers.len(), LayerSeams::default);
    for_each_layer(&mut layers, |layer_idx, layer_seams| {
        let layer = &object_layers[layer_idx];
        let unscaled_z = layer.slice_z;
        for (polygon, region) in &polygons[layer_idx] {
            process_perimeter_polygon(polygon, unscaled_z as f32, *region, layer.height, global_model_info, layer_seams)?;
        }
        let positions: Arc<[Vec3f]> = layer_seams.points.iter().map(|point| point.position).collect();
        let functor: Box<dyn Fn(usize, usize) -> f32 + Send + Sync> = Box::new(move |index, dim| positions[index][dim]);
        layer_seams.points_tree = Some(KDTreeIndirect::with_indices(functor, layer_seams.points.len()));
        Ok(())
    })?;
    Ok(layers)
}

/// SeamPlacer.cpp:1038-1052 `SeamPlacer::calculate_candidates_visibility`
fn calculate_candidates_visibility(layers: &mut [LayerSeams], global_model_info: &GlobalModelInfo) -> Result<(), String> {
    let mesh_samples_tree = global_model_info.build_mesh_samples_tree();
    for_each_layer(layers, |_, layer| {
        for perimeter_point in &mut layer.points {
            perimeter_point.visibility = global_model_info.calculate_point_visibility(&mesh_samples_tree, &perimeter_point.position);
        }
        Ok(())
    })
}

/// SeamPlacer.cpp:1054-1101 `SeamPlacer::calculate_overhangs_and_layer_embedding`
fn calculate_overhangs_and_layer_embedding(po: &PrintObject, layers: &mut [LayerSeams]) -> Result<(), String> {
    let object_layers = po.layers();
    for_each_layer(layers, |layer_idx, layer_seams| {
        let layer = &object_layers[layer_idx];
        let distancer_of = |layer: &Layer| LinesDistancer::new(to_unscaled_linesf(&layer.lslices));
        let prev_layer_distancer = layer_idx.checked_sub(1).map(|prev| distancer_of(&object_layers[prev]));
        let regions_with_perimeter = layer.regions().iter().filter(|region| !region.perimeters.entities.is_empty()).count();
        // search for embedded perimeter points (points hidden inside the print, e.g. multimaterial join, best position for seam)
        let current_layer_distancer = (regions_with_perimeter > 1).then(|| distancer_of(layer));
        for perimeter_point in &mut layer_seams.points {
            let point = Vec2d::new(perimeter_point.position.x as f64, perimeter_point.position.y as f64);
            let flow_width = perimeter_point.flow_width;
            if let Some(prev_layer_distancer) = &prev_layer_distancer {
                let dist = prev_layer_distancer.distance_from_lines::<true>(point);
                // `_dist + 0.65f * flow_width - tan(overhang_angle_threshold) * height`, the last product fused
                perimeter_point.overhang = (-(OVERHANG_ANGLE_THRESHOLD.tan() as f64)).mul_add(layer.height, dist + (0.65f32 * flow_width) as f64) as f32;
                perimeter_point.overhang = if perimeter_point.overhang < 0.0 { 0.0 } else { perimeter_point.overhang };
                perimeter_point.unsupported_dist = (dist + (0.4f32 * flow_width) as f64) as f32;
            }
            if let Some(current_layer_distancer) = &current_layer_distancer {
                perimeter_point.embedded_distance = (current_layer_distancer.distance_from_lines::<true>(point) + (0.65f32 * flow_width) as f64) as f32;
            }
        }
        Ok(())
    })
}

/// SeamPlacer.cpp:1103-1172 `SeamPlacer::find_next_seam_in_layer`: estimates, if there is good seam point in the layer_idx
/// which is close to last_point_pos.
fn find_next_seam_in_layer(
    layers: &[LayerSeams],
    projected_position: &Vec3f,
    layer_idx: usize,
    max_distance: f32,
    comparator: &SeamComparator,
) -> Option<(usize, usize)> {
    let layer = &layers[layer_idx];
    let nearby_points_indices =
        seam_find_nearby_points(layer.points_tree(), |index, dim| layer.points[index].position[dim], projected_position, max_distance, |_| true);

    let mut best_nearby_point_index = *nearby_points_indices.first()?;
    let mut nearest_point_index = best_nearby_point_index;
    let projected_xy = projected_position.xy();
    let squared_distance = |index: usize| eigen_squared_norm3f(&(layer.points[index].position - projected_position));

    // Now find best nearby point, nearest point, and corresponding indices
    for &nearby_point_index in &nearby_points_indices {
        let point = &layer.points[nearby_point_index];
        if layer.perimeter(nearby_point_index).finalized {
            continue; // skip over finalized perimeters, try to find some that is not finalized
        }
        if comparator.is_first_better(point, &layer.points[best_nearby_point_index], &projected_xy) || layer.perimeter(best_nearby_point_index).finalized {
            best_nearby_point_index = nearby_point_index;
        }
        if squared_distance(nearby_point_index) < squared_distance(nearest_point_index) || layer.perimeter(nearest_point_index).finalized {
            nearest_point_index = nearby_point_index;
        }
    }

    if layer.perimeter(nearest_point_index).finalized {
        // all points are from already finalized perimeter, skip
        return None;
    }

    // from the nearest_point, deduce index of seam in the next layer
    let next_layer_seam_index = layer.perimeter(nearest_point_index).seam_index;
    let next_layer_seam = &layer.points[next_layer_seam_index];

    // First try to pick central enforcer if any present
    if next_layer_seam.central_enforcer && squared_distance(next_layer_seam_index) < (3.0 * max_distance) * (3.0 * max_distance) {
        return Some((layer_idx, next_layer_seam_index));
    }

    // First try to align the nearest, then try the best nearby
    if comparator.is_first_not_much_worse(&layer.points[nearest_point_index], next_layer_seam) {
        return Some((layer_idx, nearest_point_index));
    }
    // If nearest point is not good enough, try it with the best nearby point.
    if comparator.is_first_not_much_worse(&layer.points[best_nearby_point_index], next_layer_seam) {
        return Some((layer_idx, best_nearby_point_index));
    }
    None
}

/// SeamPlacer.cpp:1174-1226 `SeamPlacer::find_seam_string`
fn find_seam_string(po: &PrintObject, layers: &[LayerSeams], start_seam: (usize, usize), comparator: &SeamComparator) -> Vec<(usize, usize)> {
    let layer_idx = start_seam.0 as i32;

    // initialize searching for seam string - cluster of nearby seams on previous and next layers
    let mut next_layer = layer_idx + 1;
    let mut step = 1;
    let mut prev_point_index = start_seam;
    let mut seam_string = vec![start_seam];

    while next_layer >= 0 {
        if next_layer >= layers.len() as i32 {
            // reverse_lookup_direction
            (step, prev_point_index, next_layer) = (-1, start_seam, layer_idx - 1);
            if next_layer < 0 {
                break;
            }
        }
        let max_distance = SEAM_ALIGN_TOLERABLE_DIST_FACTOR * layers[start_seam.0].points[start_seam.1].flow_width;
        let mut projected_position = layers[prev_point_index.0].points[prev_point_index.1].position;
        projected_position.z = po.layers()[next_layer as usize].slice_z as f32;

        if let Some(next_seam) = find_next_seam_in_layer(layers, &projected_position, next_layer as usize, max_distance, comparator) {
            // String added, prev_point_index updated
            seam_string.push(next_seam);
            prev_point_index = next_seam;
        } else if step == 1 {
            // reverse_lookup_direction
            (step, prev_point_index, next_layer) = (-1, start_seam, layer_idx - 1);
            if next_layer < 0 {
                break;
            }
        } else {
            break;
        }
        next_layer += step;
    }
    seam_string
}

/// SeamPlacer.cpp:1228-1421 `SeamPlacer::align_seam_points`: clusters already chosen seam points into strings across
/// multiple layers, and then aligns the strings via polynomial fit. Does not change the positions of the SeamCandidates
/// themselves, instead stores the new aligned position into the shared Perimeter structure of each perimeter. Note that
/// this position does not necesarilly lay on the perimeter.
fn align_seam_points(po: &PrintObject, layers: &mut [LayerSeams], comparator: &SeamComparator) {
    // gather vector of all seams on the print_object - pair of layer_index and seam__index within that layer
    let mut seams: Vec<(usize, usize)> = Vec::new();
    for (layer_idx, layer) in layers.iter().enumerate() {
        seams.extend(layer.perimeters.iter().map(|perimeter| (layer_idx, perimeter.seam_index)));
    }

    // sort them before alignment. Alignment is sensitive to initializaion, this gives it better chance to choose something nice
    {
        let no_preference = Vec2f::new(0.0, 0.0);
        let better = |l: &(usize, usize), r: &(usize, usize)| comparator.is_first_better(&layers[l.0].points[l.1], &layers[r.0].points[r.1], &no_preference);
        seams.sort_by(|l, r| {
            if better(l, r) {
                std::cmp::Ordering::Less
            } else if better(r, l) {
                std::cmp::Ordering::Greater
            } else {
                std::cmp::Ordering::Equal
            }
        });
    }

    // align the seam points - start with the best, and check if they are aligned, if yes, skip, else start alignment
    let mut global_index = 0;
    while global_index < seams.len() {
        let (layer_idx, seam_index) = seams[global_index];
        global_index += 1;
        if layers[layer_idx].perimeter(seam_index).finalized {
            // This perimeter is already aligned, skip seam
            continue;
        }
        let mut seam_string = find_seam_string(po, layers, (layer_idx, seam_index), comparator);
        let step_size = 1 + seam_string.len() / 20;
        let mut alternative_start = 0;
        while alternative_start < seam_string.len() {
            let (start_layer_idx, point_idx) = seam_string[alternative_start];
            let seam_idx = layers[start_layer_idx].perimeter(point_idx).seam_index;
            let alternative_seam_string = find_seam_string(po, layers, (start_layer_idx, seam_idx), comparator);
            if alternative_seam_string.len() > seam_string.len() {
                seam_string = alternative_seam_string;
            }
            alternative_start += step_size;
        }
        if seam_string.len() < SEAM_ALIGN_MINIMUM_STRING_SEAMS {
            // string NOT long enough to be worth aligning, skip
            continue;
        }

        // String is long enough, all string seams and potential string seams gathered, now do the alignment
        // sort by layer index
        seam_string.sort_by_key(|seam| seam.0);

        // repeat the alignment for the current seam, since it could be skipped due to alternative path being aligned.
        global_index -= 1;

        // gather all positions of seams and their weights
        let mut observations: Vec<Vec<f32>> = Vec::with_capacity(seam_string.len());
        let mut observation_points: Vec<f32> = Vec::with_capacity(seam_string.len());
        let mut weights: Vec<f32> = Vec::with_capacity(seam_string.len());

        let angle_3d = |a: Vec3f, b: Vec3f| eigen_dot3f(&eigen_normalized_3f(a), &eigen_normalized_3f(b)).acos().abs();
        let angle_weight = |angle: f32| 1.0f32 / (0.1f32 + compute_angle_penalty(angle));

        // gather points positions and weights
        let candidate = |index: usize| &layers[seam_string[index].0].points[seam_string[index].1];
        let mut total_length = 0.0f32;
        let mut last_point_pos = candidate(0).position;
        for index in 0..seam_string.len() {
            let current = candidate(index);
            let mut layer_angle = 0.0f32;
            if index > 0 && index < seam_string.len() - 1 {
                layer_angle = angle_3d(current.position - candidate(index - 1).position, candidate(index + 1).position - current.position);
            }
            observations.push(vec![current.position.x, current.position.y]);
            observation_points.push(current.position.z);
            let mut weight = angle_weight(current.local_ccw_angle);
            let mut curling_influence = if layer_angle as f64 > 2.0 * current.local_ccw_angle.abs() as f64 { -0.8f32 } else { 1.0f32 };
            if current.r#type == EnforcedBlockedSeamPoint::Enforced {
                curling_influence = 1.0;
                weight += 3.0;
            }
            weights.push(weight);
            total_length = curling_influence.mul_add(norm3f(&(last_point_pos - current.position)), total_length);
            last_point_pos = current.position;
        }

        if comparator.setup == SeamPosition::spRear {
            total_length *= 0.3f32;
        }

        // Curve Fitting
        let number_of_segments = 1.max((total_length.max(0.0) / SEAM_ALIGN_MM_PER_SEGMENT) as usize);
        let curve = fit_cubic_bspline(&observations, &observation_points, &weights, number_of_segments, 0, 2);

        // Do alignment - compute fitted point for each point in the string from its Z coord, and store the position into
        // Perimeter structure of the point; also set flag aligned to true
        for pair in &seam_string {
            let point = &layers[pair.0].points[pair.1];
            let mut t = (point.local_ccw_angle.abs() / SHARP_ANGLE_SNAPPING_THRESHOLD).powf(3.0).min(1.0);
            if point.r#type == EnforcedBlockedSeamPoint::Enforced {
                t = t.max(0.4);
            }

            let current_pos = point.position;
            let fitted_pos = curve.get_fitted_value::<CubicBSplineKernel>(current_pos.z);

            // interpolate between current and fitted position, prefer current pos for large weights.
            let final_position = t * current_pos + (1.0f32 - t) * Vec3f::new(fitted_pos[0], fitted_pos[1], current_pos.z);

            let perimeter_index = point.perimeter;
            let perimeter = &mut layers[pair.0].perimeters[perimeter_index];
            perimeter.seam_index = pair.1;
            perimeter.final_seam_position = final_position;
            perimeter.finalized = true;
        }
    }
}

/// `Vec3f::norm()`
fn norm3f(v: &Vec3f) -> f32 {
    eigen_squared_norm3f(v).sqrt()
}

/// `Point::new_scale(p.x(), p.y())`
fn new_scale(p: Vec2f) -> Point {
    Point::new((p.x as f64 / scaling_factor()) as i64, (p.y as f64 / scaling_factor()) as i64)
}

/// `unscaled<float>(p)`: the coordinate is rounded to `float` first (Point.hpp:564-584)
fn unscaled_f(p: &Point) -> Vec2f {
    Vec2f::new(p.x as f32 * scaling_factor() as f32, p.y as f32 * scaling_factor() as f32)
}

/// SeamPlacer.hpp:111-161 `class SeamPlacer`
#[derive(Default)]
pub struct SeamPlacer {
    /// The layers of each object.
    m_seam_per_object: Vec<Vec<LayerSeams>>,
}

impl SeamPlacer {
    /// SeamPlacer.cpp:1423-1494 `void SeamPlacer::init(const Print &print, std::function<void(void)> throw_if_canceled_func)`
    pub fn init(&mut self, print: &Print<'_>) -> Result<(), String> {
        self.m_seam_per_object.clear();
        for po in print.objects() {
            let configured_seam_preference = SeamPosition::from_config(object_config(po).int("seam_position"));
            let comparator = SeamComparator::new(configured_seam_preference);
            let uses_visibility = matches!(configured_seam_preference, SeamPosition::spAligned | SeamPosition::spNearest | SeamPosition::spAlignedBack);

            let mut global_model_info = if uses_visibility {
                // SeamPlacer.cpp:165-168
                compute_global_occlusion_from(po, &|normal| {
                    if configured_seam_preference == SeamPosition::spAlignedBack {
                        let front_adjustment = ((eigen_dot3f(normal, &Vec3f::new(0.0, -1.0, 0.0)) + 1.2f32) * 0.5f32).clamp(0.0, 1.0);
                        1.0f32 + front_adjustment
                    } else {
                        1.0f32
                    }
                })
            } else {
                GlobalModelInfo::default()
            };
            gather_enforcers_blockers(&mut global_model_info, po);
            let mut layers = gather_seam_candidates(print, po, &global_model_info)?;
            if uses_visibility {
                calculate_candidates_visibility(&mut layers, &global_model_info)?;
            }
            drop(global_model_info); // large structure, no longer needed
            calculate_overhangs_and_layer_embedding(po, &mut layers)?;
            if configured_seam_preference != SeamPosition::spNearest {
                // For spNearest, the seam is picked in the place_seam method with actual nozzle position information
                // pick seam point
                for_each_layer(&mut layers, |_, layer| {
                    let mut current = 0;
                    while current < layer.points.len() {
                        if configured_seam_preference == SeamPosition::spRandom {
                            pick_random_seam_point(layer, current);
                        } else {
                            let seam_index = best_seam_point_index(layer, current, &comparator, &Vec2f::new(0.0, 0.0));
                            let perimeter_index = layer.points[current].perimeter;
                            layer.perimeters[perimeter_index].seam_index = seam_index;
                        }
                        current = layer.perimeter(current).end_index;
                    }
                    Ok(())
                })?;
            }
            if matches!(configured_seam_preference, SeamPosition::spAligned | SeamPosition::spRear | SeamPosition::spAlignedBack) {
                align_seam_points(po, &mut layers, &comparator);
            }
            self.m_seam_per_object.push(layers);
        }
        Ok(())
    }

    /// SeamPlacer.cpp:1496-1626 `void SeamPlacer::place_seam(const Layer *layer, ExtrusionLoop &loop, const Point &last_pos,
    /// float& overhang) const`. `object` is the object of `layer`, the one at `object_idx`.
    pub fn place_seam(&self, object: &PrintObject, object_idx: usize, layer: &Layer, extrusion_loop: &mut ExtrusionLoop, last_pos: Point, overhang: &mut f32) {
        // Object layer IDs are incremented by the number of raft layers.
        let layer_index = layer.id() - raft_layers(object);
        let unscaled_z = layer.slice_z;
        let config = layer_object_config(layer);

        fn get_next_loop_point(extrusion_loop: &ExtrusionLoop, mut current: ClosestPathPoint) -> ClosestPathPoint {
            current.segment_idx += 1;
            if current.segment_idx >= extrusion_loop.paths[current.path_idx].polyline.points().len() {
                current.path_idx = next_idx_modulo(current.path_idx, extrusion_loop.paths.len());
                current.segment_idx = 0;
            }
            current.foot_pt = extrusion_loop.paths[current.path_idx].polyline.points()[current.segment_idx];
            current
        }

        let layer_perimeters = &self.m_seam_per_object[object_idx][layer_index];

        // Find the closest perimeter in the SeamPlacer to this loop.
        // Repeat search until two consecutive points of the loop are found, that result in the same closest_perimeter
        // This is beacuse with arachne, T-Junctions may exist and sometimes the wrong perimeter was chosen
        let mut closest_perimeter_point_index = 0;
        {
            let mut closest_perimeter = None;
            let mut closest_point = ClosestPathPoint { path_idx: 0, segment_idx: 0, foot_pt: extrusion_loop.paths[0].polyline.points()[0] };
            let points_count: usize = extrusion_loop.paths.iter().map(|p| p.polyline.points().len()).sum();
            for _ in 0..points_count {
                let unscaled_p = unscaled_f(&closest_point.foot_pt);
                let query = Vec3f::new(unscaled_p.x, unscaled_p.y, unscaled_z as f32);
                closest_perimeter_point_index = find_closest_point_eps(layer_perimeters.points_tree(), &query, EPSILON as f32, f32::MAX, |_| true);
                let perimeter = layer_perimeters.points[closest_perimeter_point_index].perimeter;
                if closest_perimeter != Some(perimeter) {
                    closest_perimeter = Some(perimeter);
                    closest_point = get_next_loop_point(extrusion_loop, closest_point);
                } else {
                    break;
                }
            }
        }

        let perimeter = layer_perimeters.perimeter(closest_perimeter_point_index);
        let (seam_position, seam_index) = if perimeter.finalized {
            (perimeter.final_seam_position, perimeter.seam_index)
        } else {
            let seam_index = if SeamPosition::from_config(config.int("seam_position")) == SeamPosition::spNearest {
                best_seam_point_index(layer_perimeters, perimeter.start_index, &SeamComparator::new(SeamPosition::spNearest), &unscaled_f(&last_pos))
            } else {
                perimeter.seam_index
            };
            (layer_perimeters.points[seam_index].position, seam_index)
        };

        let mut seam_point = new_scale(seam_position.xy());
        *overhang = layer_perimeters.points[seam_index].unsupported_dist;

        if extrusion_loop.role() == ExtrusionRole::Perimeter {
            // Hopefully inner perimeter
            let perimeter_point = &layer_perimeters.points[seam_index];
            let mut projected_point = get_closest_path_and_point(extrusion_loop, &seam_point);
            // determine depth of the seam point.
            let unscaled_norm = |p: Point| {
                let p = unscaled(&p);
                (p.x * p.x + p.y * p.y).sqrt() as f32
            };
            let mut depth = unscaled_norm(Point::new(seam_point.x - projected_point.foot_pt.x, seam_point.y - projected_point.foot_pt.y));
            let beta_angle = (perimeter_point.local_ccw_angle / 2.0f32).cos();
            let perimeter = layer_perimeters.perimeter(seam_index);
            let index_of_prev = if seam_index == perimeter.start_index { perimeter.end_index - 1 } else { seam_index - 1 };
            let index_of_next = if seam_index == perimeter.end_index - 1 { perimeter.start_index } else { seam_index + 1 };

            // seam is on perimeter point, in concave angles
            if eigen_squared_norm3f(&(seam_position - perimeter_point.position)) < depth && (perimeter_point.local_ccw_angle as f64) < -EPSILON {
                // In this case, we are at internal perimeter, where the external perimeter has seam in concave angle. We want to align
                // the internal seam into the concave corner, and not on the perpendicular projection on the closest edge (which is
                // what the split_at function does)
                let dir_to_middle = (eigen_normalized_2f((perimeter_point.position - layer_perimeters.points[index_of_prev].position).xy())
                    + eigen_normalized_2f((perimeter_point.position - layer_perimeters.points[index_of_next].position).xy()))
                    * 0.5f32;
                depth = (1.4142f64 * depth as f64 / beta_angle as f64) as f32;
                // There are some nice geometric identities in determination of the correct depth of new seam point.
                // overshoot the target depth, in concave angles it will correctly snap to the corner; TODO: find out why such big
                // overshoot is needed.
                let final_pos = perimeter_point.position.xy() + depth * dir_to_middle;
                projected_point = get_closest_path_and_point(extrusion_loop, &new_scale(final_pos));
            } else {
                // not concave angle, in that case the nearest point is the good candidate
                // but for staggering, we also need to recompute depth of the inner perimter, because in convex corners, the distance is
                // larger than layer width we want the perpendicular depth, not distance to nearest point
                depth = ((depth * beta_angle) as f64 / 1.4142f64) as f32;
            }

            seam_point = projected_point.foot_pt;

            // lastly, for internal perimeters, do the staggering if requested
            if config.boolean("staggered_inner_seams") && extrusion_loop.length() > 0.0 {
                // fix depth, it is sometimes strongly underestimated
                let width = extrusion_loop.paths[projected_point.path_idx].width as f32;
                depth = if width < depth { depth } else { width };

                while depth > 0.0 {
                    let mut next_point = get_next_loop_point(extrusion_loop, projected_point);
                    let unscaled_to_f = |p: &Point| {
                        let p = unscaled(p);
                        Vec2f::new(p.x as f32, p.y as f32)
                    };
                    let a = unscaled_to_f(&projected_point.foot_pt);
                    let b = unscaled_to_f(&next_point.foot_pt);
                    let dist = (a - b).norm();
                    if dist > depth {
                        let final_pos = a + (b - a) * depth / dist;
                        next_point.foot_pt = new_scale(final_pos);
                    }
                    depth -= dist;
                    projected_point = next_point;
                }
                seam_point = projected_point.foot_pt;
            }
        }

        // Because the G-code export has 1um resolution, don't generate segments shorter than 1.5 microns,
        // thus empty path segments will not be produced by G-code export.
        if !extrusion_loop.split_at_vertex(&seam_point, 0.0015 / scaling_factor()) {
            // The point is not in the original loop.
            // Insert it.
            extrusion_loop.split_at(&seam_point, true, 0.0);
        }
    }
}
