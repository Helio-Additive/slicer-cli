//Copyright (c) 2020 Ultimaker B.V.
//CuraEngine is released under the terms of the AGPLv3 or higher.
//
//! Faithful 1:1 port of Arachne/utils/HalfEdgeGraph.hpp
//!
//! C++ Reference: Arachne/utils/HalfEdgeGraph.hpp (header-only template class)

use std::collections::VecDeque;

use super::half_edge::{EdgeHandle, HalfEdge};
use super::half_edge_node::{HalfEdgeNode, NodeHandle};

/// A slot number usable as a `HandleList` handle.
pub trait ArenaHandle: Copy {
    fn from_slot(slot: usize) -> Self;
    fn slot(self) -> usize;
}

impl ArenaHandle for EdgeHandle {
    fn from_slot(slot: usize) -> Self {
        EdgeHandle(slot)
    }
    fn slot(self) -> usize {
        self.0
    }
}

impl ArenaHandle for NodeHandle {
    fn from_slot(slot: usize) -> Self {
        NodeHandle(slot)
    }
    fn slot(self) -> usize {
        self.0
    }
}

/// The C++ `std::list<T>` of the graph (HalfEdgeGraph.hpp:24-25): the elements live in
/// `arena` slots that never move and are never reused, so a handle (the C++ pointer or
/// iterator) stays valid while other elements are inserted or erased; `order` is the
/// list order. `push_front` / `push_back` are `emplace_front` / `emplace_back`, `iter`
/// walks the list from `begin()` to `end()`, and `retain` erases elements without
/// changing the order of the others, as `std::list::erase` does.
#[derive(Debug)]
pub struct HandleList<T, H> {
    arena: Vec<T>,
    order: VecDeque<H>,
}

impl<T, H: ArenaHandle> HandleList<T, H> {
    pub fn new() -> Self {
        Self { arena: Vec::new(), order: VecDeque::new() }
    }
    /// `std::list::emplace_front`.
    pub fn push_front(&mut self, value: T) -> H {
        let h = H::from_slot(self.arena.len());
        self.arena.push(value);
        self.order.push_front(h);
        h
    }
    /// `std::list::emplace_back`.
    pub fn push_back(&mut self, value: T) -> H {
        let h = H::from_slot(self.arena.len());
        self.arena.push(value);
        self.order.push_back(h);
        h
    }
    /// `&std::list::front()`.
    pub fn front(&self) -> Option<H> {
        self.order.front().copied()
    }
    /// `&std::list::back()`.
    pub fn back(&self) -> Option<H> {
        self.order.back().copied()
    }
    /// The handles in list order.
    pub fn iter(&self) -> impl Iterator<Item = H> + '_ {
        self.order.iter().copied()
    }
    /// The elements in list order.
    pub fn values(&self) -> impl Iterator<Item = &T> + '_ {
        self.order.iter().map(move |h| &self.arena[h.slot()])
    }
    /// `std::list::size()`.
    pub fn len(&self) -> usize {
        self.order.len()
    }
    pub fn is_empty(&self) -> bool {
        self.order.is_empty()
    }
    /// Erase every element `keep` rejects; the others keep their order.
    pub fn retain(&mut self, mut keep: impl FnMut(H) -> bool) {
        self.order.retain(|h| keep(*h));
    }
    pub fn get(&self, h: H) -> &T {
        &self.arena[h.slot()]
    }
    pub fn get_mut(&mut self, h: H) -> &mut T {
        &mut self.arena[h.slot()]
    }
}

impl<T, H: ArenaHandle> Default for HandleList<T, H> {
    fn default() -> Self {
        Self::new()
    }
}


// HalfEdgeGraph.hpp:18 template<class node_data_t, class edge_data_t, class derived_node_t, class derived_edge_t> // types of data contained in nodes and edges
// HalfEdgeGraph.hpp:19 class HalfEdgeGraph
//
// The C++ class is templated on four parameters: `node_data_t`, `edge_data_t`,
// `derived_node_t` and `derived_edge_t`. In C++ the `derived_*` parameters allow
// CRTP-style derivation (e.g. `SkeletalTrapezoidationGraph`) where the stored
// `edge_t`/`node_t` are the *derived* types. In this port we mirror the sibling
// `HalfEdge<EdgeData, NodeData>` / `HalfEdgeNode<EdgeData, NodeData>` types, which
// already carry the node/edge data; the `derived_*` distinction collapses because
// Rust has no implicit upcasting and the concrete graph uses these directly.
//
// HalfEdgeGraph.hpp:22 using edge_t = derived_edge_t;
// HalfEdgeGraph.hpp:23 using node_t = derived_node_t;
//
// Container choice: the C++ members are `std::list`, NOT `std::vector`: the C++
// `HalfEdge`/`HalfEdgeNode` hold pointers (`twin`/`next`/`prev`/`from`/`to`/
// `incident_edge`) into other elements of these lists, which `std::list` keeps valid
// across insertion/removal of *other* elements. In this port the links are
// `EdgeHandle`/`NodeHandle` slot numbers into `HandleList`s, whose arena slots never
// move and are never reused, so a handle stays valid the same way; `graph[handle]`
// resolves it.
#[derive(Debug)]
pub struct HalfEdgeGraph<EdgeData, NodeData> {
    // HalfEdgeGraph.hpp:24 std::list<edge_t> edges;
    pub edges: HandleList<HalfEdge<EdgeData, NodeData>, EdgeHandle>,

    // HalfEdgeGraph.hpp:25 std::list<node_t> nodes;
    pub nodes: HandleList<HalfEdgeNode<EdgeData, NodeData>, NodeHandle>,
}

impl<EdgeData, NodeData> HalfEdgeGraph<EdgeData, NodeData> {
    // HalfEdgeGraph.hpp:19 class HalfEdgeGraph (implicit default constructor;
    // both std::list members are default-constructed empty)
    pub fn new() -> Self {
        Self {
            edges: HandleList::new(),
            nodes: HandleList::new(),
        }
    }
}

impl<EdgeData, NodeData> Default for HalfEdgeGraph<EdgeData, NodeData> {
    fn default() -> Self {
        Self::new()
    }
}

// `graph[edge]` is the C++ `*edge` (an `edge_t*` dereference), `graph[node]` the C++ `*node`.
impl<EdgeData, NodeData> std::ops::Index<EdgeHandle> for HalfEdgeGraph<EdgeData, NodeData> {
    type Output = HalfEdge<EdgeData, NodeData>;
    fn index(&self, edge: EdgeHandle) -> &Self::Output {
        self.edges.get(edge)
    }
}

impl<EdgeData, NodeData> std::ops::IndexMut<EdgeHandle> for HalfEdgeGraph<EdgeData, NodeData> {
    fn index_mut(&mut self, edge: EdgeHandle) -> &mut Self::Output {
        self.edges.get_mut(edge)
    }
}

impl<EdgeData, NodeData> std::ops::Index<NodeHandle> for HalfEdgeGraph<EdgeData, NodeData> {
    type Output = HalfEdgeNode<EdgeData, NodeData>;
    fn index(&self, node: NodeHandle) -> &Self::Output {
        self.nodes.get(node)
    }
}

impl<EdgeData, NodeData> std::ops::IndexMut<NodeHandle> for HalfEdgeGraph<EdgeData, NodeData> {
    fn index_mut(&mut self, node: NodeHandle) -> &mut Self::Output {
        self.nodes.get_mut(node)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::Point;

    #[derive(Debug, Clone, PartialEq)]
    struct TestEdgeData {
        weight: i32,
    }

    #[derive(Debug, Clone, PartialEq)]
    struct TestNodeData {
        id: usize,
    }

    #[test]
    fn test_half_edge_graph_creation() {
        // Test basic HalfEdgeGraph creation
        // C++ Reference: Arachne/utils/HalfEdgeGraph.hpp:19 (implicit constructor)
        let graph = HalfEdgeGraph::<TestEdgeData, TestNodeData>::new();

        assert_eq!(graph.edges.len(), 0);
        assert_eq!(graph.nodes.len(), 0);
    }

    #[test]
    fn test_push_node_and_edge() {
        // The C++ class has no member functions; callers manipulate the public
        // `edges` / `nodes` std::list members directly. Mirror that here.
        let mut graph = HalfEdgeGraph::<TestEdgeData, TestNodeData>::new();

        graph
            .nodes
            .push_back(HalfEdgeNode::new(TestNodeData { id: 1 }, Point::new(0, 0)));
        graph.nodes.push_back(HalfEdgeNode::new(
            TestNodeData { id: 2 },
            Point::new(100, 100),
        ));
        graph
            .edges
            .push_back(HalfEdge::new(TestEdgeData { weight: 10 }));

        assert_eq!(graph.nodes.len(), 2);
        assert_eq!(graph.edges.len(), 1);
        assert_eq!(graph[graph.nodes.front().unwrap()].data.id, 1);
        assert_eq!(graph[graph.nodes.back().unwrap()].data.id, 2);
        assert_eq!(graph[graph.edges.front().unwrap()].data.weight, 10);
    }

    #[test]
    fn test_handle_list_keeps_std_list_order() {
        // std::list semantics the graph relies on (HalfEdgeGraph.hpp:24-25): emplace_front /
        // emplace_back, iteration from begin() to end(), erase keeping the others' order, and
        // handles (the C++ pointers) staying valid across the insertions and erasures.
        let mut graph = HalfEdgeGraph::<TestEdgeData, TestNodeData>::new();
        let b = graph.nodes.push_back(HalfEdgeNode::new(TestNodeData { id: 2 }, Point::new(0, 0)));
        let a = graph.nodes.push_front(HalfEdgeNode::new(TestNodeData { id: 1 }, Point::new(0, 0)));
        let c = graph.nodes.push_back(HalfEdgeNode::new(TestNodeData { id: 3 }, Point::new(0, 0)));
        let ids: Vec<usize> = graph.nodes.values().map(|n| n.data.id).collect();
        assert_eq!(ids, vec![1, 2, 3]);
        graph.nodes.retain(|h| h != b);
        assert_eq!(graph.nodes.iter().collect::<Vec<_>>(), vec![a, c]);
        assert_eq!(graph[c].data.id, 3);
        let d = graph.nodes.push_front(HalfEdgeNode::new(TestNodeData { id: 4 }, Point::new(0, 0)));
        assert_eq!(graph.nodes.iter().collect::<Vec<_>>(), vec![d, a, c]);
        assert_eq!(graph[a].data.id, 1);
        assert_eq!(graph.nodes.len(), 3);
    }

    #[test]
    fn test_default() {
        // Test Default trait implementation
        let graph: HalfEdgeGraph<TestEdgeData, TestNodeData> = Default::default();

        assert_eq!(graph.edges.len(), 0);
        assert_eq!(graph.nodes.len(), 0);
    }
}
