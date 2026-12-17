//! Half-edge data structure for Arachne wall generation
//!
//! C++ Reference:
//! - Arachne/utils/HalfEdge.hpp
//!
//! **STATUS:** ✅ COMPLETE - Full implementation with C++ parity

/// Handle of a half-edge: its slot in the owning graph's edge arena. This is the
/// C++ `edge_t*` (HalfEdge.hpp:24-26): a reference into the graph's `std::list<edge_t>`
/// that stays valid while other elements are inserted or erased. The graph resolves
/// it (`graph[handle]`), so no raw pointer is dereferenced.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct EdgeHandle(pub usize);

/// Half-edge structure for representing a directed edge in a graph
///
/// This is the Rust equivalent of C++ template class HalfEdge<node_data_t, edge_data_t, derived_node_t, derived_edge_t>
///
/// C++ Reference: Arachne/utils/HalfEdge.hpp:17-36 (template class HalfEdge)
///
/// HalfEdge.hpp:13 template<typename node_data_t, typename edge_data_t, typename derived_node_t, typename derived_edge_t>
/// HalfEdge.hpp:18 class HalfEdge
/// HalfEdge.hpp:20   using edge_t = derived_edge_t;
/// HalfEdge.hpp:21   using node_t = derived_node_t;
///
/// The four C++ template parameters allow CRTP-style derivation where the stored
/// edge_t/node_t are the *derived* types. This port mirrors the sibling
/// HalfEdgeNode<EdgeData, NodeData> / HalfEdgeGraph<EdgeData, NodeData> types, so
/// the derived_* distinction collapses (Rust has no implicit upcasting and the
/// concrete graph uses these types directly).
///
/// The half-edge data structure represents edges as pairs of directed half-edges.
/// Each half-edge points to its twin (the opposite direction), the next/previous edges
/// in the face, and the nodes it connects.
#[derive(Debug)]
pub struct HalfEdge<EdgeData, NodeData> {
    /// Data associated with this edge
    /// HalfEdge.hpp:23   edge_data_t data;
    pub data: EdgeData,

    /// Twin half-edge (opposite direction)
    /// HalfEdge.hpp:24   edge_t* twin = nullptr;
    pub twin: Option<EdgeHandle>,

    /// Next half-edge in the face
    /// HalfEdge.hpp:25   edge_t* next = nullptr;
    pub next: Option<EdgeHandle>,

    /// Previous half-edge in the face
    /// HalfEdge.hpp:26   edge_t* prev = nullptr;
    pub prev: Option<EdgeHandle>,

    /// Source node (from)
    /// HalfEdge.hpp:27   node_t* from = nullptr;
    pub from: Option<NodeHandle>,

    /// Target node (to)
    /// HalfEdge.hpp:28   node_t* to = nullptr;
    pub to: Option<NodeHandle>,

    /// The node data type the C++ template carries (HalfEdge.hpp:13); no field stores it.
    _node: std::marker::PhantomData<fn() -> NodeData>,
}

use super::half_edge_node::NodeHandle;

impl<EdgeData, NodeData> HalfEdge<EdgeData, NodeData> {
    /// Create a new HalfEdge with the given data
    /// C++ Reference: Arachne/utils/HalfEdge.hpp:29-31
    /// HalfEdge.hpp:29   HalfEdge(edge_data_t data)
    /// HalfEdge.hpp:30   : data(data)
    /// HalfEdge.hpp:31   {}
    pub fn new(data: EdgeData) -> Self {
        Self {
            data,
            twin: None,
            next: None,
            prev: None,
            from: None,
            to: None,
            _node: std::marker::PhantomData,
        }
    }

    /// Check if this edge equals another edge (pointer equality)
    /// C++ Reference: Arachne/utils/HalfEdge.hpp:32-35
    /// HalfEdge.hpp:32   bool operator==(const edge_t& other)
    /// HalfEdge.hpp:33   {
    /// HalfEdge.hpp:34       return this == &other;
    /// HalfEdge.hpp:35   }
    pub fn ptr_eq(&self, other: &HalfEdge<EdgeData, NodeData>) -> bool {
        std::ptr::eq(self, other)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Debug, Clone, PartialEq)]
    struct TestEdgeData {
        value: i32,
    }

    #[derive(Debug, Clone, PartialEq)]
    struct TestNodeData {
        id: usize,
    }

    #[test]
    fn test_half_edge_creation() {
        /// Test basic HalfEdge creation
        /// C++ Reference: Arachne/utils/HalfEdge.hpp:29-31
        let edge_data = TestEdgeData { value: 42 };
        let edge = HalfEdge::<TestEdgeData, TestNodeData>::new(edge_data.clone());

        assert_eq!(edge.data.value, 42);
        assert!(edge.twin.is_none());
        assert!(edge.next.is_none());
        assert!(edge.prev.is_none());
        assert!(edge.from.is_none());
        assert!(edge.to.is_none());
    }

    #[test]
    fn test_half_edge_ptr_eq() {
        /// Test pointer equality
        /// C++ Reference: Arachne/utils/HalfEdge.hpp:32-35
        let edge1 = HalfEdge::<TestEdgeData, TestNodeData>::new(TestEdgeData { value: 1 });
        let edge2 = HalfEdge::<TestEdgeData, TestNodeData>::new(TestEdgeData { value: 1 });

        assert!(edge1.ptr_eq(&edge1));
        assert!(!edge1.ptr_eq(&edge2));
    }

    #[test]
    fn test_half_edge_data_mutation() {
        /// Test that edge data can be mutated
        let mut edge = HalfEdge::<TestEdgeData, TestNodeData>::new(TestEdgeData { value: 10 });

        edge.data.value = 20;
        assert_eq!(edge.data.value, 20);
    }
}
