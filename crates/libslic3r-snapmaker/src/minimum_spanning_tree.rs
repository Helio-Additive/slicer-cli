//! MinimumSpanningTree.cpp of Snapmaker Orca: the tree of the nodes of one part that TreeSupport.cpp's drop_nodes()
//! moves together. Bambu Studio's copy (`libslic3r::support::tree_support::MinimumSpanningTree`) breaks a tie of two
//! equal distances by the coordinates of the points (its MinimumSpanningTree.cpp:66-70); Snapmaker Orca's compares the
//! distances only, so a tie goes to whichever vertex the walk of its `std::unordered_map<const Point*, coordf_t>` meets
//! first, an order of the addresses' hashes.
//!
//! FIDELITY-NOTE: an order of hashes of addresses changes from run to run. A tie here goes to the vertex that comes
//! first in `vertices`, the vertex of the lower address, which is what a run of the C++ gives when its comparator
//! takes the address as the second key.

use libslic3r::geometry::Point;
use libslic3r::CoordF;
use std::collections::HashMap;

/// MinimumSpanningTree.cpp:12-20 `dot_with_unscale` and `vsize2_with_unscale`: one expression, whose left product
/// clang contracts with the sum.
fn vsize2_with_unscale(pt: Point) -> f64 {
    let s = libslic3r::libslic3r::scaling_factor();
    let (x, y) = (pt.x as f64 * s, pt.y as f64 * s);
    x.mul_add(x, y * y)
}

/// MinimumSpanningTree.hpp `struct Edge`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Edge {
    start: Point,
    end: Point,
}

/// MinimumSpanningTree.hpp `class MinimumSpanningTree`. `adjacency_graph` is a `std::unordered_map<Point,
/// std::vector<Edge>, PointHash>`, which nothing in TreeSupport.cpp walks but its debug drawings.
#[derive(Debug, Clone, Default)]
pub struct MinimumSpanningTree {
    adjacency_graph: HashMap<Point, Vec<Edge>>,
}

impl MinimumSpanningTree {
    /// MinimumSpanningTree.cpp:22-25 `MinimumSpanningTree::MinimumSpanningTree(std::vector<Point> vertices)`
    pub fn new(vertices: Vec<Point>) -> Self {
        Self { adjacency_graph: Self::prim(vertices) }
    }

    /// MinimumSpanningTree.cpp:27-99 `auto MinimumSpanningTree::prim(std::vector<Point> vertices) const ->
    /// AdjacencyGraph_t`. The maps of the C++ are keyed by the address of a vertex in `vertices_list`: here by its
    /// index.
    fn prim(vertices: Vec<Point>) -> HashMap<Point, Vec<Edge>> {
        let mut result: HashMap<Point, Vec<Edge>> = HashMap::new();
        if vertices.is_empty() {
            return result; //No vertices, so we can't create edges either.
        }
        // If there's only one vertex, we can't go creating any edges so just add the point to the adjacency list with no
        // edges
        if vertices.len() == 1 {
            result.entry(vertices[0]).or_default();
            return result;
        }
        let vertices_list: Vec<Point> = vertices;

        let mut smallest_distance: Vec<Option<CoordF>> = vec![None; vertices_list.len()]; //The shortest distance to the current tree.
        let mut smallest_distance_to: Vec<usize> = vec![0; vertices_list.len()]; //Which point the shortest distance goes towards.
        for vertex_index in 1..vertices_list.len() {
            let vert = vertices_list[vertex_index];
            smallest_distance[vertex_index] = Some(vsize2_with_unscale(Point::new(vert.x - vertices_list[0].x, vert.y - vertices_list[0].y)));
            smallest_distance_to[vertex_index] = 0;
        }

        while result.len() < vertices_list.len() {
            //All of the vertices need to be in the tree at the end.
            //Choose the closest vertex to connect to that is not yet in the tree.
            let mut closest: Option<usize> = None;
            for (index, distance) in smallest_distance.iter().enumerate() {
                let Some(distance) = *distance else { continue };
                if closest.is_none_or(|best| distance < smallest_distance[best].unwrap()) {
                    closest = Some(index);
                }
            }
            // `std::min_element` of an empty map is end(), which the C++ dereferences: the vertices were not distinct.
            let Some(closest) = closest else { break };

            //Add this point to the graph and remove it from the candidates.
            let closest_point = vertices_list[closest];
            let other_end = vertices_list[smallest_distance_to[closest]];
            result.entry(closest_point).or_default().push(Edge { start: closest_point, end: other_end });
            result.entry(other_end).or_default().push(Edge { start: other_end, end: closest_point });
            smallest_distance[closest] = None; //Remove it so we don't check for these points again.

            //Update the distances of all points that are not in the graph.
            for index in 0..vertices_list.len() {
                let Some(old_distance) = smallest_distance[index] else { continue };
                let p = vertices_list[index];
                let new_distance: CoordF = vsize2_with_unscale(Point::new(closest_point.x - p.x, closest_point.y - p.y));
                if new_distance < old_distance {
                    //New point is closer.
                    smallest_distance[index] = Some(new_distance);
                    smallest_distance_to[index] = closest;
                }
            }
        }
        result
    }

    /// MinimumSpanningTree.cpp:101-112 `std::vector<Point> MinimumSpanningTree::adjacent_nodes(Point node) const`
    pub fn adjacent_nodes(&self, node: Point) -> Vec<Point> {
        let mut result: Vec<Point> = Vec::new();
        if let Some(edges) = self.adjacency_graph.get(&node) {
            for e in edges {
                result.push(if e.start == node { e.end } else { e.start });
            }
        }
        result
    }
}
