//! OrcaSlicer's ConnectedBodies.cpp.

use crate::clipper_utils::intersection_ex;
use libslic3r::bounding_box::BoundingBox as IntegerBox;
use libslic3r::geometry::{BoundingBox, ExPolygon, Point};

/// ConnectedBodies.cpp:27-91 `std::vector<std::vector<size_t>> connected_bodies(const std::vector<const ExPolygons *> &layers,
/// size_t &count, ..)`: the connected body of each island of each layer, and how many there are. Islands of adjacent layers
/// whose slices overlap are one body. Bodies are numbered from 0 in the order of their first island.
pub fn connected_bodies(layers: &[&[ExPolygon]]) -> (Vec<Vec<usize>>, usize) {
    // Union-find over the islands of all layers, numbered layer after layer.
    let mut first = vec![0; layers.len() + 1];
    for (l, layer) in layers.iter().enumerate() {
        first[l + 1] = first[l] + layer.len();
    }
    let mut parent: Vec<usize> = (0..first[layers.len()]).collect();
    fn find(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }

    let boxes: Vec<Vec<BoundingBox>> = layers.iter().map(|layer| layer.iter().map(|island| island.contour.bounding_box()).collect()).collect();
    for l in 0..layers.len().saturating_sub(1) {
        // The C++ finds the boxes that overlap with a tree, over the smaller of the two layers.
        let (mut a_layer, mut b_layer) = (l, l + 1);
        if layers[a_layer].len() < layers[b_layer].len() {
            std::mem::swap(&mut a_layer, &mut b_layer);
        }
        for a in 0..boxes[a_layer].len() {
            for b in 0..boxes[b_layer].len() {
                // Islands already joined need no clipping.
                if boxes[a_layer][a].overlap(&boxes[b_layer][b]) {
                    let a_body = find(&mut parent, first[a_layer] + a);
                    let b_body = find(&mut parent, first[b_layer] + b);
                    if a_body != b_body && !intersection_ex(&layers[a_layer][a], &layers[b_layer][b]).is_empty() {
                        parent[a_body] = b_body;
                    }
                }
            }
        }
    }

    let mut body = vec![None; parent.len()];
    let mut count = 0;
    let mut out = Vec::with_capacity(layers.len());
    for (l, layer) in layers.iter().enumerate() {
        let ids = (0..layer.len()).map(|i| {
            *body[find(&mut parent, first[l] + i)].get_or_insert_with(|| {
                count += 1;
                count - 1
            })
        });
        out.push(ids.collect());
    }
    (out, count)
}

/// ConnectedBodies.hpp:24-46 `class IslandLocator`: finds the island of a layer that a point lies in, testing the polygons only
/// where the boxes of several islands hold it.
pub struct IslandLocator<'a> {
    m_islands: &'a [ExPolygon],
    m_boxes: Vec<IntegerBox>,
    m_alone: Vec<bool>,
}

impl<'a> IslandLocator<'a> {
    /// ConnectedBodies.cpp:120-139. The boxes of the islands are widened by the margin, for points reaching past an outline.
    /// A caller that needs only to know that some island holds a point, not which one, need not tell them apart: then the
    /// box of every island vouches for it unless the call is strict.
    pub fn new(islands: &'a [ExPolygon], margin: libslic3r::Coord, tell_apart: bool) -> Self {
        let m_boxes: Vec<IntegerBox> =
            islands.iter().map(|island| IntegerBox::new_from_points_slice(&island.contour.points).inflated(margin as f64)).collect();
        let mut m_alone = vec![true; islands.len()];
        if tell_apart {
            // Sweep the boxes along x, so that only those reaching each other are compared.
            let mut order: Vec<usize> = (0..m_boxes.len()).collect();
            order.sort_by_key(|&i| m_boxes[i].min.x);
            for (at, &a) in order.iter().enumerate() {
                for &b in order[at + 1..].iter().take_while(|&&b| m_boxes[b].min.x <= m_boxes[a].max.x) {
                    if m_boxes[a].overlap(&m_boxes[b]) {
                        (m_alone[a], m_alone[b]) = (false, false);
                    }
                }
            }
        }
        Self { m_islands: islands, m_boxes, m_alone }
    }

    /// ConnectedBodies.cpp:141-144: whether the island holds the point, or its box does where no other box reaches unless
    /// strict.
    pub fn holds(&self, island: usize, point: &Point, strict: bool) -> bool {
        self.m_boxes[island].contains_point(*point) && (self.m_alone[island] && !strict || self.m_islands[island].contains(point, true))
    }

    /// ConnectedBodies.cpp:146-162: the island holding the point as above, else the nearest one whose box holds it, with the
    /// squared distance to it.
    pub fn find(&self, point: &Point, strict: bool) -> Option<(usize, f64)> {
        let mut nearest = None;
        let mut distance = f64::MAX;
        for i in (0..self.m_boxes.len()).filter(|&i| self.m_boxes[i].contains_point(*point)) {
            if self.m_alone[i] && !strict || self.m_islands[i].contains(point, true) {
                return Some((i, 0.));
            }
            let projection = self.m_islands[i].point_projection(point);
            let (dx, dy) = ((projection.x - point.x) as f64, (projection.y - point.y) as f64);
            let d = dx * dx + dy * dy;
            if d < distance {
                distance = d;
                nearest = Some((i, d));
            }
        }
        nearest
    }

    pub fn boxes(&self) -> &[IntegerBox] {
        &self.m_boxes
    }
}
