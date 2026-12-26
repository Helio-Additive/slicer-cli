//! libqhullcpp QhullVertex.h (qhull 2020.2): `orgQhull::QhullVertex`, a vertex of a Qhull run.
use crate::libqhull_r::{VertexId, VertexT};
use crate::qhull::Qhull;
use crate::qhull_point::QhullPoint;

/// `orgQhull::QhullVertex`: a `vertexT *` with its qhull context.
#[derive(Clone, Copy, Debug)]
pub struct QhullVertex<'a> {
    qhull: &'a Qhull,
    qh_vertex: VertexId,
}

impl<'a> QhullVertex<'a> {
    /// `QhullVertex(const Qhull &q, vertexT *v)` (QhullVertex.cpp 42-46).
    pub fn new(qhull: &'a Qhull, qh_vertex: VertexId) -> Self {
        QhullVertex { qhull, qh_vertex }
    }

    /// `getBaseT()` (QhullVertex.h): the vertexT.
    pub fn get_base_t(&self) -> &'a VertexT {
        &self.qhull.qh().vertices[self.qh_vertex]
    }

    /// `id()` (QhullVertex.h): `qh_vertex->id` as a countT.
    pub fn id(&self) -> i32 {
        self.get_base_t().id as i32
    }

    /// `point()` (QhullVertex.h): `QhullPoint(qh_qh, qh_vertex->point)`, the vertex's input coordinates.
    pub fn point(&self) -> QhullPoint<'a> {
        let dim = self.qhull.qh().hull_dim as usize;
        let p = self.get_base_t().point.expect("vertex point");
        QhullPoint::new(&self.qhull.points()[p..p + dim])
    }
}
