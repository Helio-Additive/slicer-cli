//! OrcaSlicer's ConnectedBodies.cpp.

use crate::clipper_utils::intersection_ex;
use libslic3r::geometry::{BoundingBox, ExPolygon};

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
