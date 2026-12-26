//! TreeSupport.cpp:2901-3502 of OrcaSlicer: the nodes of the trees go down layer by layer.

use super::{belt_floor, belt_node_landed, belt_polygon_landed, scale_};
use crate::support::belt_floor_context::BeltFloorContext;
use libslic3r::geometry::{ExPolygon, ExPolygons, Line, Point, Polygons};
use libslic3r::libslic3r::{scaling_factor, EPSILON};
use libslic3r::support::tree_support::{
    diff_clipped, intersection_ln, is_inside_ex, is_inside_ex_poly, is_line_cut_by_contour, move_out_expolys, point_div, point_mul, point_norm, polygon_centroid, polygon_closest_vertex,
    projection_onto, vsize2_with_unscale, MinimumSpanningTree, NodeId, SupportNode, TreeNodeType, TreeSupport,
};
use libslic3r::Coord;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::support::tree_support::{calc_radius, get_max_move_dist, get_radius, normal, precalculate_avoidance, prune_unsupported_branches, LibcxxPointMap};
use std::collections::{HashMap, VecDeque};

fn sub(a: Point, b: Point) -> Point {
    Point::new(a.x - b.x, a.y - b.y)
}

fn add(a: Point, b: Point) -> Point {
    Point::new(a.x + b.x, a.y + b.y)
}

/// TreeSupport.cpp:3218-3231 `struct PendingNode`: a node of the layer below, made after the second pass.
struct PendingNode {
    position: Point,
    to_buildplate: bool,
    /// The overhang of a node of a polygon.
    overhang: Option<ExPolygon>,
    /// `clamp_radius`: `parent_radius` and `dist_to_outer`
    radius: Option<(f64, f64)>,
}

/// TreeSupport.cpp:3232-3236 `struct PassTwoResult`
#[derive(Default)]
struct PassTwoResult {
    invalidate: bool,
    unsupported_leaf: bool,
    pending: Vec<PendingNode>,
}

/// What drop_nodes() computes once, and what it computes for a layer.
struct DropNodes {
    support_extrusion_width: f64,
    tan_angle: f64,
    max_move_distance: f64,
    support_on_buildplate_only: bool,
    /// `DO_NOT_MOVER_UNDER_MM`: do not move contact points under 5mm
    do_not_mover_under_mm: f64,
    height_next: f64,
    print_z_next: f64,
    obj_layer_nr: usize,
    obj_layer_nr_next: usize,
    layer_nr_next: usize,
    layer_contours: Polygons,
    mst_line_x_layer_contour_cache: HashMap<(Point, Point), bool>,
    /// The belt of a belt printer: a node ends once it is in the belt, as it does on the surface of the object and not as on the
    /// build plate. The areas of its layers are clipped to the belt after, so the branch tapers to a tip on it.
    belt: Option<BeltFloorContext>,
}

impl DropNodes {
    fn max_move_dist(&self, this: &mut TreeSupport<'_>, node: NodeId, power: i32) -> f64 {
        get_max_move_dist(this, node, self.tan_angle, self.support_extrusion_width, power)
    }

    /// TreeSupport.cpp:3001-3019 `is_line_cut_by_contour`
    fn is_line_cut_by_contour(&mut self, a: Point, b: Point) -> bool {
        is_line_cut_by_contour(&mut self.mst_line_x_layer_contour_cache, &self.layer_contours, a, b)
    }

    /// `100 micron extra for rounding errors.`
    fn max_move_between_samples(&self, this: &TreeSupport<'_>) -> f64 {
        self.max_move_distance + this.m_ts_data.m_radius_sample_resolution + EPSILON
    }

    /// A node of the layer below, under `parent`.
    fn next_node(&self, this: &mut TreeSupport<'_>, position: Point, to_buildplate: bool, parent: NodeId) -> NodeId {
        let (distance_to_top, roof_layers) = {
            let parent = &this.m_ts_data.contact_nodes[parent];
            (parent.distance_to_top, parent.support_roof_layers_below)
        };
        this.m_ts_data.create_node(
            position,
            distance_to_top + 1,
            self.obj_layer_nr_next as i32,
            roof_layers - if distance_to_top >= 0 { 1 } else { 0 },
            to_buildplate,
            Some(parent),
            self.print_z_next,
            self.height_next,
            0.,
            0.,
        )
    }

    /// TreeSupport.cpp:3022-3072 the part of the layer a node belongs to: 0 outside of the object, else the part + 1.
    fn group_of(&self, this: &TreeSupport<'_>, node: NodeId, parts: &ExPolygons) -> usize {
        let node = &this.m_ts_data.contact_nodes[node];
        if node.to_buildplate || parts.is_empty() {
            return 0; //It's outside, so make it go towards the build plate.
        }
        // Here we consider a node to be inside the part that is closest.
        let mut closest_part_distance2 = f64::MAX;
        let mut closest_part = usize::MAX;
        for (part_index, part) in parts.iter().enumerate() {
            //If it's inside, the distance is 0 and this part is considered the best.
            if is_inside_ex_poly(part, &node.position) {
                closest_part = part_index;
                break;
            }
            let closest_point = polygon_closest_vertex(&part.contour, &node.position).expect("a part has points");
            let distance2 = vsize2_with_unscale(sub(node.position, closest_point));
            if distance2 < closest_part_distance2 {
                closest_part_distance2 = distance2;
                closest_part = part_index;
            }
        }
        closest_part.wrapping_add(1) //Index + 1 because the 0th index is the outside part.
    }

    /// TreeSupport.cpp:3100-3212 the first pass, of one node: merge all nodes that are close together.
    fn merge_neighbours(&self, this: &mut TreeSupport<'_>, p_node: NodeId, nodes_this_part: &LibcxxPointMap, mst: &MinimumSpanningTree, outside: bool) {
        macro_rules! n {
            ($id:expr) => {
                this.m_ts_data.contact_nodes[$id]
            };
        }
        if !n!(p_node).valid {
            return; //Delete this node (don't create a new node for it on the next layer).
        }
        // node.merged_neighbours takes the neighbour and those the neighbour took
        let merge = |this: &mut TreeSupport<'_>, neighbour_node: NodeId| {
            let nodes = &mut this.m_ts_data.contact_nodes;
            let merged = nodes[neighbour_node].merged_neighbours.clone();
            nodes[p_node].merged_neighbours.insert(0, neighbour_node);
            nodes[p_node].merged_neighbours.extend(merged);
            nodes[neighbour_node].valid = false;
        };
        let position = n!(p_node).position;
        let neighbours = mst.adjacent_nodes(position);
        if n!(p_node).type_ == TreeNodeType::EPolygon {
            // Remove all circle neighbours that are completely inside the polygon and merge them into this node.
            for neighbour in &neighbours {
                let neighbour_node = nodes_this_part.at(neighbour);
                if !n!(neighbour_node).valid || n!(neighbour_node).type_ == TreeNodeType::EPolygon {
                    continue;
                }
                let radius = scale_(n!(neighbour_node).radius) as Coord;
                let overhang = &n!(p_node).overhang;
                if [(0, 0), (0, radius), (0, -radius), (-radius, 0), (radius, 0)].iter().all(|&(x, y)| is_inside_ex_poly(overhang, &Point::new(neighbour.x + x, neighbour.y + y))) {
                    let (distance_to_top, roof_layers, dist_mm_to_top) =
                        (n!(neighbour_node).distance_to_top, n!(neighbour_node).support_roof_layers_below, n!(neighbour_node).dist_mm_to_top);
                    let node = &mut n!(p_node);
                    node.distance_to_top = node.distance_to_top.max(distance_to_top);
                    node.support_roof_layers_below = node.support_roof_layers_below.max(roof_layers);
                    node.dist_mm_to_top = node.dist_mm_to_top.max(dist_mm_to_top);
                    merge(this, neighbour_node);
                }
            }
        } else if neighbours.len() == 1
            && vsize2_with_unscale(sub(neighbours[0], position)) < self.max_move_dist(this, p_node, 2)
            && mst.adjacent_nodes(neighbours[0]).len() == 1
            && n!(nodes_this_part.at(&neighbours[0])).type_ != TreeNodeType::EPolygon
        {
            // We have just two nodes left, and they're very close, and the only neighbor is not ePolygon
            //Insert a completely new node and let both original nodes fade.
            let mut next_position = point_div(add(position, neighbours[0]), 2); //Average position of the two nodes.
            let next_radius = calc_radius(this, n!(p_node).dist_mm_to_top + self.height_next);
            let avoid_layer = this.get_avoidance(next_radius, self.obj_layer_nr_next);
            if outside {
                //Avoid collisions.
                move_out_expolys(&avoid_layer, &mut next_position, this.m_ts_data.m_radius_sample_resolution + EPSILON, self.max_move_between_samples(this));
            }

            let neighbour = nodes_this_part.at(&neighbours[0]);
            let node_parent = if n!(p_node).parent.is_some() && n!(neighbour).parent.is_some() {
                if n!(p_node).dist_mm_to_top >= n!(neighbour).dist_mm_to_top {
                    p_node
                } else {
                    neighbour
                }
            } else if n!(p_node).parent.is_some() {
                p_node
            } else {
                neighbour
            };
            // Make sure the next pass doesn't drop down either of these (since that already happened).
            n!(node_parent).merged_neighbours.insert(0, if node_parent == p_node { neighbour } else { p_node });
            let radius = n!(p_node).radius.max(n!(neighbour).radius);
            if self.belt.as_ref().is_some_and(|belt| belt_node_landed(belt, next_position, radius, self.print_z_next)) {
                n!(node_parent).to_buildplate = false;
            } else {
                let to_buildplate = !is_inside_ex(&this.get_collision(0., self.obj_layer_nr_next), &next_position);
                let next_node = self.next_node(this, next_position, to_buildplate, node_parent);
                self.max_move_dist(this, next_node, 1);
                this.contact_nodes[self.layer_nr_next].push(next_node);
            }
            n!(neighbour).valid = false;
            n!(p_node).valid = false;
        } else if neighbours.len() > 1 {
            //Don't merge leaf nodes because we would then incur movement greater than the maximum move distance.
            //Remove all neighbours that are too close and merge them into this node.
            for neighbour in &neighbours {
                if vsize2_with_unscale(sub(*neighbour, position)) < self.max_move_dist(this, p_node, 2) {
                    let neighbour_node = nodes_this_part.at(neighbour);
                    // only allow bigger node to merge smaller nodes. See STUDIO-6326
                    if n!(neighbour_node).type_ != TreeNodeType::EPolygon && !(n!(p_node).dist_mm_to_top < n!(neighbour_node).dist_mm_to_top) {
                        merge(this, neighbour_node);
                    }
                }
            }
        }
    }

    /// TreeSupport.cpp:3239-3429 `pass2_body`, of one node: move all middle nodes. It only reads other nodes.
    fn move_node(&mut self, this: &mut TreeSupport<'_>, p_node: NodeId, nodes_this_part: &LibcxxPointMap, mst: &MinimumSpanningTree, outside: bool) -> PassTwoResult {
        macro_rules! n {
            ($id:expr) => {
                this.m_ts_data.contact_nodes[$id]
            };
        }
        let mut out = PassTwoResult::default();
        if !n!(p_node).valid {
            return out;
        }
        if n!(p_node).type_ == TreeNodeType::EPolygon {
            // polygon node do not merge or move
            // keep only the part that won't be removed by the next layer
            let overhangs_next = diff_clipped(std::slice::from_ref(&n!(p_node).overhang), &this.get_collision(0., self.obj_layer_nr_next));
            for overhang in overhangs_next {
                if self.belt.as_ref().is_some_and(|belt| belt_polygon_landed(belt, &overhang, self.print_z_next)) {
                    n!(p_node).to_buildplate = false;
                    continue;
                }
                out.pending.push(PendingNode { position: polygon_centroid(&overhang.contour), to_buildplate: true, overhang: Some(overhang), radius: None });
            }
            return out;
        }

        let position = n!(p_node).position;
        //If the branch falls completely inside a collision area (the entire branch would be removed by the X/Y offset), delete it.
        let collision = this.get_collision(0., self.obj_layer_nr);
        if !outside && is_inside_ex(&collision, &position) {
            let branch_radius_node = get_radius(this, p_node);
            let to_outside = projection_onto(&collision, &position);
            let dist2_to_outside = vsize2_with_unscale(sub(position, to_outside));
            if dist2_to_outside >= branch_radius_node * branch_radius_node {
                //Too far inside.
                if self.support_on_buildplate_only {
                    out.unsupported_leaf = true;
                } else {
                    out.invalidate = true;
                }
                return out;
            }
            // if the link between parent and current is cut by contours, mark current as bottom contact node
            if let Some(parent) = n!(p_node).parent {
                if !intersection_ln(&Line::new(position, n!(parent).position), &self.layer_contours).is_empty() {
                    out.invalidate = true;
                    return out;
                }
            }
        }

        let mut move_to_neighbor_center = Point::new(0, 0);
        let neighbours = mst.adjacent_nodes(position);
        // 1. do not merge neighbors under 5mm
        // 2. Only merge node with single neighbor in distance between [max_move_distance, 10mm/layer_height]
        let dist2_to_first_neighbor = neighbours.first().map_or(0., |&neighbour| vsize2_with_unscale(sub(neighbour, position)) as f32);
        let (print_z, dist_mm_to_top) = (n!(p_node).print_z, n!(p_node).dist_mm_to_top);
        // Only nodes that aren't about to collapse.
        if print_z > self.do_not_mover_under_mm
            && (neighbours.len() > 1 || (neighbours.len() == 1 && dist2_to_first_neighbor as f64 >= self.max_move_dist(this, p_node, 2)))
        {
            // Move towards the average position of all neighbours.
            let mut sum_direction = Point::new(0, 0);
            for neighbour in &neighbours {
                // do not move to the neighbor to be deleted
                let neighbour_node = nodes_this_part.at(neighbour);
                if !n!(neighbour_node).valid {
                    continue;
                }

                let direction = sub(*neighbour, position);
                // do not move to neighbor that's too far away
                let dist2_to_neighbor = vsize2_with_unscale(direction) as f32;

                let branch_bottom_radius = calc_radius(this, dist_mm_to_top + print_z);
                let neighbour_bottom_radius = calc_radius(this, n!(neighbour_node).dist_mm_to_top + n!(neighbour_node).print_z);
                let max_converge_distance = self.tan_angle.mul_add(print_z - self.do_not_mover_under_mm, branch_bottom_radius.max(neighbour_bottom_radius));
                if dist2_to_neighbor as f64 > max_converge_distance * max_converge_distance {
                    continue;
                }

                if self.is_line_cut_by_contour(position, *neighbour) {
                    continue;
                }

                sum_direction = add(sum_direction, if this.is_strong { direction } else { point_mul(direction, (1.0f32 / dist2_to_neighbor) as f64) });
            }

            move_to_neighbor_center = if !this.is_strong || vsize2_with_unscale(sum_direction) <= self.max_move_dist(this, p_node, 2) {
                sum_direction
            } else {
                normal(sum_direction, scale_(self.max_move_dist(this, p_node, 1)))
            };
        }

        let next_radius = calc_radius(this, dist_mm_to_top + self.height_next);
        let avoidance_next = this.get_avoidance(next_radius, self.obj_layer_nr_next);

        let to_outside = projection_onto(&avoidance_next, &position);
        let mut direction_to_outer = sub(to_outside, position);
        let mut dist2_to_outer = vsize2_with_unscale(direction_to_outer);
        // don't move if
        // 1) line of node and to_outside is cut by contour (means supports may intersect with object)
        // 2) it's impossible to move to build plate
        if self.is_line_cut_by_contour(position, to_outside)
            || dist2_to_outer > self.max_move_distance * self.max_move_distance * (self.obj_layer_nr * self.obj_layer_nr) as f64
            || !is_inside_ex(&avoidance_next, &position)
        {
            // try move to outside of lower layer instead
            let mut candidate_vertex = position;
            let max_move_between_samples = self.max_move_between_samples(this);
            // use get_collision instead of get_avoidance here (See STUDIO-4252)
            let is_outside = move_out_expolys(&this.get_collision(next_radius, self.obj_layer_nr_next), &mut candidate_vertex, max_move_between_samples, max_move_between_samples);
            if is_outside {
                direction_to_outer = sub(candidate_vertex, position);
                dist2_to_outer = vsize2_with_unscale(direction_to_outer);
            } else {
                direction_to_outer = Point::new(0, 0);
                dist2_to_outer = 0.;
            }
        }
        // The averaged direction of 3375-3383 is overwritten before it is read.
        let direction = if n!(p_node).is_sharp_tail && dist_mm_to_top < 3. {
            n!(p_node).skin_direction
        } else if dist2_to_outer > 0. {
            direction_to_outer
        } else {
            move_to_neighbor_center
        };
        let next_layer_vertex = add(position, normal(direction, scale_(self.max_move_dist(this, p_node, 1))));

        if self.belt.as_ref().is_some_and(|belt| belt_node_landed(belt, next_layer_vertex, n!(p_node).radius, self.print_z_next)) {
            n!(p_node).to_buildplate = false;
            return out;
        }

        let next_collision = this.get_collision(0., self.obj_layer_nr_next);
        let to_buildplate = !is_inside_ex(&next_collision, &next_layer_vertex);
        // don't increase radius if next node will collide partially with the object (STUDIO-7883)
        let to_outside = projection_onto(&next_collision, &next_layer_vertex);
        let dist_to_outer = point_norm(sub(to_outside, position)) * scaling_factor();
        out.pending.push(PendingNode { position: next_layer_vertex, to_buildplate, overhang: None, radius: Some((n!(p_node).radius, dist_to_outer)) });
        out
    }
}

/// TreeSupport.cpp:2901-3502 `void TreeSupport::drop_nodes()`
///
/// FIDELITY-NOTE: the second pass runs in order: it only reads other nodes and its results are applied after it, as in
/// the C++.
pub(super) fn drop_nodes(this: &mut TreeSupport<'_>) {
    let config = this.m_object.config();
    // Use Minimum Spanning Tree to connect the points on each layer and move them while dropping them down.
    let layer_height = config.float("layer_height");
    let angle = config.float("tree_support_branch_angle") * std::f64::consts::PI / 180.;
    let wall_count = config.int("tree_support_wall_count").max(1);
    let tan_angle = angle.tan(); // when nodes are thick, they can move further. this is the max angle
    let mut drop = DropNodes {
        support_extrusion_width: this.m_support_params.support_extrusion_width,
        tan_angle,
        max_move_distance: if angle < std::f64::consts::PI / 2. { tan_angle * layer_height * wall_count as f64 } else { f64::MAX },
        support_on_buildplate_only: config.boolean("support_on_build_plate_only"),
        do_not_mover_under_mm: if this.is_slim { 0. } else { 5. },
        height_next: 0.,
        print_z_next: 0.,
        obj_layer_nr: 0,
        obj_layer_nr_next: 0,
        layer_nr_next: 0,
        layer_contours: Vec::new(),
        mst_line_x_layer_contour_cache: HashMap::new(),
        belt: belt_floor(this),
    };
    SupportNode::set_diameter_angle_scale_factor(this.diameter_angle_scale_factor);

    if this.m_ts_data.layer_heights.is_empty() {
        return;
    }

    precalculate_avoidance(this);

    // Skip layer 0, since we can't drop down the vertices there.
    for layer_nr in (1..this.contact_nodes.len()).rev() {
        if (this.canceled)() {
            break;
        }
        if this.contact_nodes[layer_nr].is_empty() {
            continue;
        }

        drop.layer_nr_next = layer_nr - 1;
        drop.obj_layer_nr = this.m_ts_data.layer_heights[layer_nr].obj_layer_nr;
        let next = &this.m_ts_data.layer_heights[layer_nr - 1];
        (drop.print_z_next, drop.height_next, drop.obj_layer_nr_next) = (next.print_z, next.height, next.obj_layer_nr);
        // All nodes that are leaves on this layer that would result in unsupported ('mid-air') branches.
        let mut unsupported_branch_leaves: VecDeque<(usize, NodeId)> = VecDeque::new();

        let progress = 60 + (10. * (1. - layer_nr as f32 / this.contact_nodes.len() as f32)) as i32;
        this.m_print.base.base.set_status(progress, "Generating support", 0, -1);

        drop.layer_contours = this.m_ts_data.get_contours_with_holes(drop.obj_layer_nr);
        drop.mst_line_x_layer_contour_cache.clear();

        //Group together all nodes for each part.
        let parts = this.m_ts_data.m_layer_outlines_below[drop.obj_layer_nr].clone();
        //All nodes that aren't inside a part get grouped together in the 0th part.
        let mut nodes_per_part: Vec<LibcxxPointMap> = (0..1 + parts.len()).map(|_| LibcxxPointMap::new()).collect();
        for &p_node in &this.contact_nodes[layer_nr] {
            let node = &this.m_ts_data.contact_nodes[p_node];
            if drop.support_on_buildplate_only && !node.to_buildplate {
                //Can't rest on model and unable to reach the build plate. Then we must drop the node and leave parts unsupported.
                unsupported_branch_leaves.push_front((layer_nr, p_node));
                continue;
            }
            *nodes_per_part[drop.group_of(this, p_node, &parts)].entry(node.position) = Some(p_node);
        }

        for (group_index, nodes_this_part) in nodes_per_part.iter().enumerate() {
            let outside = group_index == 0;
            let nodes_vec = nodes_this_part.in_order();
            //Create a MST for every part.
            let mst = MinimumSpanningTree::from_vertices(nodes_vec.iter().map(|entry| entry.0).collect());
            //In the first pass, merge all nodes that are close together.
            for &(_, p_node) in &nodes_vec {
                drop.merge_neighbours(this, p_node, nodes_this_part, &mst, outside);
            }

            //In the second pass, move all middle nodes.
            let results: Vec<PassTwoResult> = nodes_vec.iter().map(|&(_, p_node)| drop.move_node(this, p_node, nodes_this_part, &mst, outside)).collect();
            // Apply the recorded side effects in node order.
            for (&(_, p_node), result) in nodes_vec.iter().zip(results) {
                for pending in result.pending {
                    let next_node = drop.next_node(this, pending.position, pending.to_buildplate, p_node);
                    let node = &mut this.m_ts_data.contact_nodes[next_node];
                    if let Some(overhang) = pending.overhang {
                        node.max_move_dist = 0.;
                        node.overhang = overhang;
                    }
                    if let Some((parent_radius, dist_to_outer)) = pending.radius {
                        node.radius = parent_radius.max(node.radius.min(dist_to_outer));
                        drop.max_move_dist(this, next_node, 1);
                    }
                    this.contact_nodes[drop.layer_nr_next].push(next_node);
                }
                if result.unsupported_leaf {
                    unsupported_branch_leaves.push_front((layer_nr, p_node));
                }
                if result.invalidate {
                    this.m_ts_data.contact_nodes[p_node].valid = false;
                }
            }
        }

        prune_unsupported_branches(this, unsupported_branch_leaves);
    }
}
