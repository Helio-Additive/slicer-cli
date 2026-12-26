//! TreeSupport.cpp of OrcaSlicer: the support layers of the raft (1332-1378), the contact points (3701-3939) and the
//! heights of the support layers (3565-3699).

use super::{belt_floor, offset_ex, offset_ex_of, overhang_type, scale_, MIN_BRANCH_RADIUS};
use crate::print_config::enums::SupportMaterialStyle;
use crate::support::belt_floor_context::BeltFloorContext;
use libslic3r::geometry::{get_extents_expoly, ExPolygon, ExPolygons, Point};
use libslic3r::libslic3r::{scaling_factor, EPSILON};
use libslic3r::support::tree_support::{
    bbox_radius, cx, is_inside_ex, point_div, point_from_f64, point_rotate, std_clamp, vec2d_normalized, LayerHeightData, MapKeyF64, NodeId, SupportNode, TreeNodeType, TreeSupport,
};
use libslic3r::Coord;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::support::tree_support::EdgeCache;
use std::collections::{BTreeMap, HashSet};

/// TreeSupport.cpp:1332-1378 `void TreeSupport::create_tree_support_layers()`: create support layers for raft and tree
/// support; if support is disabled, only raft layers are created.
pub(super) fn create_tree_support_layers(this: &mut TreeSupport<'_>) {
    if this.m_raft_layers == 0 {
        return;
    }
    let mut layer_id: i32 = 0;
    let mut raft_print_z = 0.;
    let mut add_layer = |this: &mut TreeSupport<'_>, height: f64| {
        raft_print_z += height;
        let raft_slice_z = raft_print_z - height / 2.;
        this.m_object.add_tree_support_layer(layer_id, height, raft_print_z, raft_slice_z);
        layer_id += 1;
        raft_print_z
    };
    // Do not add the raft contact layer, 1st layer should use first_print_layer_height
    let mut print_z = add_layer(this, this.m_slicing_params.first_print_layer_height);
    // Insert the base layers.
    for _ in 1..this.m_slicing_params.base_raft_layers {
        print_z = add_layer(this, this.m_slicing_params.base_raft_layer_height);
    }
    // Insert the interface layers.
    for _ in 0..this.m_slicing_params.interface_raft_layers {
        print_z = add_layer(this, this.m_slicing_params.interface_raft_layer_height);
    }

    // Layers between the raft contacts and bottom of the object.
    let dist_to_go = this.m_slicing_params.object_print_z_min - print_z;
    // ORCA: Guard tiny residual raft-to-object gaps so the EPSILON-biased ceil() below cannot turn them into zero steps
    // after floating-point accumulation.
    if dist_to_go > EPSILON {
        // ORCA: Bias by EPSILON so near-equal gaps do not get an extra split from FP noise.
        let nsteps = ((dist_to_go - EPSILON) / this.m_slicing_params.max_suport_layer_height).ceil() as i32;
        let height = dist_to_go / nsteps as f64;
        for _ in 0..nsteps {
            add_layer(this, height);
        }
    }
    this.m_raft_layers = layer_id as usize;
}

/// What the lambda `insert_point` of generate_contact_points() captures (TreeSupport.cpp:3785-3816).
struct ContactPoints {
    layer_nr: usize,
    curr_nodes: Vec<NodeId>,
    already_inserted: HashSet<Point>,
    bottom_z: f64,
    is_sharp_tail: bool,
    radius_scaled: Coord,
    support_roof_layers: i32,
    gap_layers: i32,
    z_distance_top: f64,
    belt: Option<BeltFloorContext>,
}

impl ContactPoints {
    /// TreeSupport.cpp:3790-3816 `insert_point`
    fn insert_point(&mut self, this: &mut TreeSupport<'_>, pt: Point, overhang: &ExPolygon, radius: f64, force_add: bool, add_interface: bool) -> Option<NodeId> {
        // Belt floor: skip contact points whose overhang rests on the belt.
        if self.belt.as_ref().is_some_and(|belt| self.bottom_z <= belt.floor_print_z(pt)) {
            return None;
        }
        let hash_pos = point_div(pt, self.radius_scaled + 1);
        if !force_add && self.already_inserted.contains(&hash_pos) {
            return None;
        }
        self.already_inserted.insert(hash_pos);
        let to_buildplate = true;
        let roof_layers = if add_interface { self.support_roof_layers } else { 0 };
        // add a new node as a virtual node which acts as the invisible gap between support and object
        // distance_to_top=-1: it's virtual
        // print_z=object_layer->bottom_z: it directly contacts the bottom
        // height=z_distance_top: it's height is exactly the gap distance
        // dist_mm_to_top=0: it directly contacts the bottom
        let node = this.m_ts_data.create_node(
            pt,
            -self.gap_layers,
            self.layer_nr as i32 - 1,
            roof_layers,
            to_buildplate,
            SupportNode::NO_PARENT,
            self.bottom_z,
            self.z_distance_top,
            0.,
            radius,
        );
        let contact_node = &mut this.m_ts_data.contact_nodes[node];
        contact_node.overhang = overhang.clone();
        contact_node.is_sharp_tail = self.is_sharp_tail;
        self.curr_nodes.push(node);
        Some(node)
    }
}

/// ExPolygon.hpp `double area(const ExPolygons &expolys)`
fn area(expolys: &[ExPolygon]) -> f64 {
    expolys.iter().fold(0., |sum, expoly| sum + expoly.area())
}

/// TreeSupport.cpp:3701-3939 `void TreeSupport::generate_contact_points()`
///
/// FIDELITY-NOTE: the tbb::parallel_for over the layers runs in order; every layer fills its own
/// `contact_nodes[layer_nr - 1]`, and `all_nodes` (a concurrent vector whose order the threads decide) is filled in
/// layer order.
pub(super) fn generate_contact_points(this: &mut TreeSupport<'_>) {
    let config = this.m_object.config();
    let point_spread = scale_(config.float("tree_support_branch_distance"));
    let max_bridge_length = scale_(config.float("max_bridge_length"));
    let radius_scaled = scale_(this.base_radius) as Coord;
    let belt = belt_floor(this);

    //First generate grid points to cover the entire area of the print.
    let bounding_box = this.m_object.bounding_box();
    let bounding_box_size = Point::new(bounding_box.max.x - bounding_box.min.x, bounding_box.max.y - bounding_box.min.y);
    let rotate_angle = 22.0 / 180.0 * std::f64::consts::PI;

    let center = point_div(Point::new(bounding_box.max.x + bounding_box.min.x, bounding_box.max.y + bounding_box.min.y), 2);
    let sin_angle = rotate_angle.sin();
    let cos_angle = rotate_angle.cos();
    let rotated_dims = point_div(
        point_from_f64(
            (bounding_box_size.x as f64).mul_add(cos_angle, bounding_box_size.y as f64 * sin_angle),
            (bounding_box_size.x as f64).mul_add(sin_angle, bounding_box_size.y as f64 * cos_angle),
        ),
        2,
    );

    let mut grid_points: Vec<Point> = Vec::new();
    let sample_step = point_spread.max(max_bridge_length / 2.);
    // `auto x = -rotated_dims(0)` is a coord_t: `x += sample_step` truncates every step.
    let mut x = -rotated_dims.x;
    while x < rotated_dims.x {
        let mut y = -rotated_dims.y;
        while y < rotated_dims.y {
            let pt = point_rotate(Point::new(x, y), cos_angle, sin_angle);
            let pt = Point::new(pt.x + center.x, pt.y + center.y);
            if bounding_box.contains_point(&pt) {
                grid_points.push(pt);
            }
            y = (y as f64 + sample_step) as Coord;
        }
        x = (x as f64 + sample_step) as Coord;
    }

    let layer_height = config.float("layer_height");
    let z_distance_top = this.top_z_distance as f64;
    //Support must always be 1 layer below overhang.
    // round_up_divide<double>: (dividend + divisor - 1) / divisor
    let z_distance_top_layers = {
        let (dividend, divisor) = (scale_(z_distance_top), scale_(layer_height));
        ((dividend + divisor - 1.) / divisor + 1.) as i32
    };
    let gap_layers = if z_distance_top == 0. { 0 } else { 1 };
    let support_roof_layers = config.int("support_interface_top_layers");
    // thresh_angle and half_overhang_distance are not read.

    // fix bug of generating support for very thin objects
    let n_layers = this.m_object.layers().len();
    if n_layers <= (z_distance_top_layers + 1) as usize {
        return;
    }

    this.contact_nodes.clear();
    this.contact_nodes.resize(n_layers, Vec::new());

    // add vertical enforcer points
    // Layer.hpp zs_from_layers(): `(float)l->slice_z`
    let zs: Vec<f32> = this.m_object.layers().iter().map(|l| l.slice_z as f32).collect();
    let mut vertical_enforcer_points_by_layers: Vec<Vec<(Point, Point)>> = vec![Vec::new(); this.m_object.layer_count()];
    for (pt, normal) in &this.m_vertical_enforcer_points {
        // normal seems useless
        let layer_nr = zs.partition_point(|&z| z < pt[2]);
        if layer_nr > 0 && layer_nr < zs.len() && layer_nr < this.contact_nodes.len() {
            // { to_2d(pt).cast<coord_t>(), scaled(to_2d(normal)) }
            let scaled = |v: f32| (v / scaling_factor() as f32) as Coord;
            vertical_enforcer_points_by_layers[layer_nr].push((Point::new(pt[0] as Coord, pt[1] as Coord), Point::new(scaled(normal[0]), scaled(normal[1]))));
        }
    }

    let mut nonempty_layers = 0;
    let mut all_nodes: Vec<[f32; 3]> = Vec::new();
    let hybrid = this.m_support_params.support_style == SupportMaterialStyle::SmsTreeHybrid as i32;
    let thresh_big_overhang = this.m_support_params.thresh_big_overhang;
    for layer_nr in 1..n_layers {
        if (this.canceled)() {
            break;
        }
        let layer = this.m_object.get_layer(layer_nr as i32);
        let overhangs_with_type = layer.loverhangs_with_type.clone();
        let mut points = ContactPoints {
            layer_nr,
            curr_nodes: std::mem::take(&mut this.contact_nodes[layer_nr - 1]),
            already_inserted: HashSet::new(),
            bottom_z: layer.bottom_z(),
            is_sharp_tail: false,
            radius_scaled,
            support_roof_layers,
            gap_layers,
            z_distance_top,
            belt,
        };
        // `relevant_forbidden` is not read.

        for (overhang_part, overhang_type) in &overhangs_with_type {
            points.is_sharp_tail = *overhang_type == overhang_type::SHARP_TAIL;
            let part = std::slice::from_ref(overhang_part);
            let mut overhangs_regular: ExPolygons = part.to_vec();
            if hybrid && overhang_part.area() > thresh_big_overhang && !points.is_sharp_tail {
                let regular = offset_ex(&cx::intersection_ex(part, &this.m_ts_data.m_layer_outlines_below[layer_nr - 1]), radius_scaled as f64);
                let overhangs_normal = cx::diff_ex(part, &regular);
                // otherwise, all nodes should be circle nodes
                if area(&overhangs_normal) > thresh_big_overhang {
                    overhangs_regular = regular;
                    // if the outside area is still big, we can need normal nodes
                    for overhang in &overhangs_normal {
                        let overhang_bounds = get_extents_expoly(overhang);
                        let radius = bbox_radius(&overhang_bounds) * scaling_factor();
                        let candidate = point_div(Point::new(overhang_bounds.min.x + overhang_bounds.max.x, overhang_bounds.min.y + overhang_bounds.max.y), 2);
                        if let Some(contact_node) = points.insert_point(this, candidate, overhang, radius, true, true) {
                            this.m_ts_data.contact_nodes[contact_node].type_ = TreeNodeType::EPolygon;
                            points.curr_nodes.push(contact_node);
                        }
                    }
                }
            }

            for overhang in &overhangs_regular {
                let add_interface = overhang.area() > this.minimum_roof_area && !points.is_sharp_tail;
                let overhang_bounds = get_extents_expoly(overhang);
                let radius = std_clamp(bbox_radius(&overhang_bounds) * scaling_factor(), MIN_BRANCH_RADIUS, this.base_radius);
                // add supports at corners for both auto and manual overhangs, github #2008
                let contour = &overhang.contour.points;
                let n_size = contour.len();
                for (i, &pt) in contour.iter().enumerate() {
                    let v1 = vec2d_normalized(pt, contour[(i + n_size - 1) % n_size]);
                    let v2 = vec2d_normalized(pt, contour[(i + 1) % n_size]);
                    // angle smaller than 135 degrees
                    if v1.0 * v2.0 + v1.1 * v2.1 > -0.7 {
                        if let Some(contact_node) = points.insert_point(this, pt, overhang, radius, false, add_interface) {
                            this.m_ts_data.contact_nodes[contact_node].is_corner = true;
                        }
                    }
                }

                // add supports along contours
                let mut closed_overhang = overhang.clone(); // make a copy to add closing point for edge cache
                for polygon in std::iter::once(&mut closed_overhang.contour).chain(&mut closed_overhang.holes) {
                    if polygon.points.len() > 1 {
                        polygon.points.push(polygon.points[0]);
                    }
                }
                let edge_cache = EdgeCache::new(&closed_overhang);
                for i in 0..edge_cache.hole_count() + 1 {
                    let step = point_spread / (if i == 0 { edge_cache.circumference() } else { edge_cache.circumference_hole(i - 1) });
                    let mut distance = 0.;
                    while distance < 1. {
                        let pt = if i == 0 { edge_cache.coords(distance) } else { edge_cache.coords_hole(i - 1, distance) };
                        points.insert_point(this, pt, overhang, radius, false, add_interface);
                        distance += step;
                    }
                }

                // don't add inner supports for sharp tails
                if points.is_sharp_tail {
                    continue;
                }

                // add inner supports
                // overhang_bounds.inflated(-radius_scaled);  (the inflated copy is dropped)
                let overhang_inner = offset_ex_of(overhang, -radius_scaled as f64);
                for &candidate in &grid_points {
                    // BBS: move_inside_expoly shouldn't be used if candidate is already inside, as it moves point to boundary and the inside is not well supported!
                    if overhang_bounds.contains_point(&candidate) && is_inside_ex(&overhang_inner, &candidate) {
                        points.insert_point(this, candidate, overhang, radius, false, add_interface);
                    }
                }
            }
        }
        for &(vertical_enforcer_point, normal) in &vertical_enforcer_points_by_layers[layer_nr] {
            points.is_sharp_tail = true; // fake it as sharp tail point so the contact distance will be 0
            // insert_point(vertical_enforcer_point, ExPolygon(), false): the radius is `false`, 0
            if let Some(node) = points.insert_point(this, vertical_enforcer_point, &ExPolygon::default(), 0., false, true) {
                this.m_ts_data.contact_nodes[node].skin_direction = normal;
            }
        }
        if !points.curr_nodes.is_empty() {
            nonempty_layers += 1;
        }
        for &node in &points.curr_nodes {
            let node = &this.m_ts_data.contact_nodes[node];
            all_nodes.push([node.position.x as f32, node.position.y as f32, scale_(node.print_z) as f32]);
        }
        this.contact_nodes[layer_nr - 1] = points.curr_nodes;
    }

    let n_nodes = all_nodes.len() as i32;
    this.avg_node_per_layer = 0;
    this.nodes_angle = 0.;
    if n_nodes > 0 {
        this.avg_node_per_layer = n_nodes / nonempty_layers;
        // get orientation of nodes by line fitting
        // line: y=kx+b, where
        //       k=tan(nodes_angle)=(n\sum{xy}-\sum{x}\sum{y})/(n\sum{x^2}-\sum{x}^2)
        let (mut mx, mut my, mut mxy, mut mx2) = (0.0_f32, 0.0_f32, 0.0_f32, 0.0_f32);
        for pt in &all_nodes {
            // `unscale_(pt(0))`: the float times the double SCALING_FACTOR
            let x = (pt[0] as f64 * scaling_factor()) as f32;
            let y = (pt[1] as f64 * scaling_factor()) as f32;
            mx += x;
            my += y;
            mxy = x.mul_add(y, mxy);
            mx2 = x.mul_add(x, mx2);
        }
        let n = n_nodes as f32;
        this.nodes_angle = n.mul_add(mxy, -(mx * my)).atan2(n.mul_add(mx2, -(mx * mx)));
    }
}

/// TreeSupport.cpp:3565-3699 `std::vector<LayerHeightData> TreeSupport::plan_layer_heights()`
pub(super) fn plan_layer_heights(this: &mut TreeSupport<'_>) -> Vec<LayerHeightData> {
    let mut layer_heights: Vec<LayerHeightData> = Vec::new();
    if !this.m_support_params.independent_layer_height {
        for (layer_nr, layer) in this.m_object.layers().iter().enumerate() {
            layer_heights.push(LayerHeightData::from_values(layer.print_z, layer.height, layer_nr));
        }
    } else {
        let max_layer_height = this.m_slicing_params.max_suport_layer_height;
        let min_layer_height = this.m_slicing_params.min_layer_height;
        let (min_print_z, layer0_height) = {
            let layer = this.m_object.get_layer(0);
            (layer.print_z, layer.height)
        };
        // Keep first layer still
        let mut bounds: BTreeMap<MapKeyF64, f64> = BTreeMap::from([(MapKeyF64(min_print_z), layer0_height)]); // print_z: height
        let mut z_heights: BTreeMap<MapKeyF64, f64> = bounds.clone(); // print_z:height
        let obj_layer_zs: Vec<f32> = this.m_object.layers().iter().map(|l| l.print_z as f32).collect();
        // Collect top contact layers
        for nodes in this.contact_nodes.iter().skip(1) {
            if let Some(&front) = nodes.first() {
                let front = &this.m_ts_data.contact_nodes[front];
                // insertion will fail if there is already a key of print_z, so no need to check
                bounds.entry(MapKeyF64(front.print_z)).or_insert(front.height);
                let bottom_z = front.print_z - front.height;
                // the bottom_z of the layer
                bounds.entry(MapKeyF64(if min_print_z < bottom_z { bottom_z } else { min_print_z })).or_insert(0.);
            }
        }

        let bounds: Vec<f64> = bounds.keys().map(|k| k.0).collect();
        let mut z1 = bounds[0];
        for &z2 in &bounds[1..] {
            let dist = z2 - z1;
            if dist < min_layer_height - EPSILON {
                continue;
            }

            // Insert intermediate layers.
            let n_layers_extra = (dist / max_layer_height).ceil() as usize;
            let step = dist / n_layers_extra as f64;
            let mut print_z = z1 + step;
            for _ in 0..n_layers_extra {
                z_heights.insert(MapKeyF64(print_z), step);
                print_z += step;
            }
            z1 = z2;
        }

        // map z_heights to layer_heights
        let mut obj_layer_nr = 0;
        for (&MapKeyF64(print_z), &height) in &z_heights {
            while obj_layer_nr < obj_layer_zs.len() && (obj_layer_zs[obj_layer_nr] as f64) < print_z - height / 2. {
                obj_layer_nr += 1;
            }
            layer_heights.push(LayerHeightData::from_values(print_z, height, obj_layer_nr));
        }
    }

    // add support layers according to layer_heights
    let mut support_layer_nr = this.m_raft_layers;
    for layer in &layer_heights {
        // ORCA: add_tree_support_layer() argument order is (id, height, print_z, slice_z).
        let id = this.m_object.add_tree_support_layer(support_layer_nr as i32, layer.height, layer.print_z, layer.print_z).layer.id();
        let n = this.m_object.m_support_layers.len();
        if id > this.m_raft_layers && id <= n {
            this.m_object.m_support_layers[id - 1].layer.upper_layer_id = Some(n - 1);
            this.m_object.m_support_layers[n - 1].layer.lower_layer_id = Some(id - 1);
        }
        support_layer_nr += 1;
    }

    // re-distribute contact_nodes to support layers
    let mut contact_nodes2: Vec<Vec<NodeId>> = vec![Vec::new(); support_layer_nr];
    for nodes in &this.contact_nodes {
        let Some(&node1) = nodes.first() else { continue };
        let node1_print_z = this.m_ts_data.contact_nodes[node1].print_z;
        // std::min_element: the first of the smallest
        let mut layer_nr2 = 0;
        for (l, layer) in layer_heights.iter().enumerate().skip(1) {
            if (layer.print_z - node1_print_z).abs() < (layer_heights[layer_nr2].print_z - node1_print_z).abs() {
                layer_nr2 = l;
            }
        }
        contact_nodes2[layer_nr2].extend(nodes);
    }
    this.contact_nodes = contact_nodes2;

    // adjust contact nodes' distance_to_top and support_roof_layers_below according to layer_heights
    // In case of very large top z distance, one gap layer is not enough, we need to split it into multiple layers
    for layer_nr in 0..this.contact_nodes.len() {
        let Some(&node1) = this.contact_nodes[layer_nr].first() else { continue };
        let node1_height = this.m_ts_data.contact_nodes[node1].height;
        let new_height = layer_heights[layer_nr].height;
        if (node1_height - new_height).abs() < EPSILON {
            continue;
        }
        if (this.top_z_distance as f64) < EPSILON && node1_height < EPSILON {
            continue; // top_z_distance==0, this is soluable interface
        }
        let mut accum_height = 0.;
        let mut num_layers = 0;
        for layer in layer_heights[..=layer_nr].iter().rev() {
            if layer.height > EPSILON {
                accum_height += layer.height;
                num_layers += 1;
                if accum_height > node1_height - EPSILON {
                    break;
                }
            }
        }
        for &node in &this.contact_nodes[layer_nr] {
            let node = &mut this.m_ts_data.contact_nodes[node];
            node.height = new_height;
            node.distance_to_top = -num_layers;
        }
    }
    layer_heights
}
