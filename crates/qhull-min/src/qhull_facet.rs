//! libqhullcpp QhullFacet.h (qhull 2020.2): `orgQhull::QhullFacet`, a facet of a Qhull run.
use crate::libqhull_r::{FacetId, FacetT};
use crate::qhull::Qhull;
use crate::qhull_vertex::QhullVertex;

/// `orgQhull::QhullFacet`: a `facetT *` with its qhull context.
#[derive(Clone, Copy, Debug)]
pub struct QhullFacet<'a> {
    qhull: &'a Qhull,
    qh_facet: FacetId,
}

impl<'a> QhullFacet<'a> {
    /// `QhullFacet(const Qhull &q, facetT *f)` (QhullFacet.cpp 44-50).
    pub fn new(qhull: &'a Qhull, qh_facet: FacetId) -> Self {
        QhullFacet { qhull, qh_facet }
    }

    /// `getBaseT()` (QhullFacet.h): the facetT.
    pub fn get_base_t(&self) -> &'a FacetT {
        &self.qhull.qh().facets[self.qh_facet]
    }

    /// `id()` (QhullFacet.h): `qh_facet ? qh_facet->id : qh_IDunknown`.
    pub fn id(&self) -> u32 {
        self.get_base_t().id
    }

    /// `vertices()` (QhullFacet.cpp 145-148): `QhullVertexSet(qh_qh, qh_facet->vertices)`, in set order.
    pub fn vertices(&self) -> Vec<QhullVertex<'a>> {
        self.get_base_t().vertices.as_ref().map(|s| s.elements()).unwrap_or_default().into_iter().map(|v| QhullVertex::new(self.qhull, v)).collect()
    }
}
