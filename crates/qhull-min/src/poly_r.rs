//! poly_r.c (qhull 2020.2): the facet, vertex and ridge lists. A pointer is an index into `QhT`'s arenas (0 is
//! NULL); trace output (`trace4`) and statistics (`zinc_`) change no result and are not kept.
use crate::libqhull_r::{FacetId, FacetT, QhT, RidgeId, RidgeT, VertexId};

/// `qh_appendfacet(qh, facet)` (poly_r.c 38-58): appends facet to the end of qh.facet_list (before facet_tail),
/// updating qh.newfacet_list, qh.visible_list and qh.facet_next when they were at the tail.
pub fn qh_appendfacet(qh: &mut QhT, facet: FacetId) {
    let tail = qh.facet_tail;
    if tail == qh.newfacet_list {
        qh.newfacet_list = facet;
        if tail == qh.visible_list {
            // visible_list is at or before newfacet_list
            qh.visible_list = facet;
        }
    }
    if tail == qh.facet_next {
        qh.facet_next = facet;
    }
    let tail_previous = qh.facets[tail].previous;
    qh.facets[facet].previous = tail_previous;
    qh.facets[facet].next = tail;
    if tail_previous != 0 {
        qh.facets[tail_previous].next = facet;
    } else {
        qh.facet_list = facet;
    }
    qh.facets[tail].previous = facet;
    qh.num_facets += 1;
}

/// `qh_appendvertex(qh, vertex)` (poly_r.c 75-91): appends vertex to the end of qh.vertex_list (before
/// vertex_tail), sets v.newfacet, updates qh.newvertex_list when it was at the tail.
pub fn qh_appendvertex(qh: &mut QhT, vertex: VertexId) {
    let tail = qh.vertex_tail;
    if tail == qh.newvertex_list {
        qh.newvertex_list = vertex;
    }
    qh.vertices[vertex].newfacet = true;
    let tail_previous = qh.vertices[tail].previous;
    qh.vertices[vertex].previous = tail_previous;
    qh.vertices[vertex].next = tail;
    if tail_previous != 0 {
        qh.vertices[tail_previous].next = vertex;
    } else {
        qh.vertex_list = vertex;
    }
    qh.vertices[tail].previous = vertex;
    qh.num_vertices += 1;
}

/// `qh_newfacet(qh)` (poly_r.c 1088-1112): a new facet (zeroed) with the next facet id, a neighbor set of hull_dim,
/// maxoutside qh.DISTround (or qh.MINoutside with 'Po' and 'Wn'), simplicial, good and newfacet.
pub fn qh_newfacet(qh: &mut QhT) -> FacetId {
    let facet = qh.facets.len();
    qh.facets.push(FacetT::default()); // qh_memalloc_ then memset 0
    if qh.facet_id == qh.tracefacet_id {
        qh.tracefacet = facet;
    }
    qh.facets[facet].id = qh.facet_id;
    qh.facet_id = qh.facet_id.wrapping_add(1);
    let hull_dim = qh.hull_dim;
    qh.facets[facet].neighbors = Some(crate::qset_r::qh_setnew(&mut qh.qhmem, hull_dim));
    // #if !qh_COMPUTEfurthest
    qh.facets[facet].furthestdist = 0.0;
    // #if qh_MAXoutside
    qh.facets[facet].maxoutside = if qh.FORCEoutput && qh.APPROXhull { qh.MINoutside } else { qh.DISTround };
    qh.facets[facet].simplicial = true;
    qh.facets[facet].good = true;
    qh.facets[facet].newfacet = true;
    facet
}

/// `qh_newridge(qh)` (poly_r.c 1123-1137): a new ridge (zeroed) with the next ridge id.
pub fn qh_newridge(qh: &mut QhT) -> RidgeId {
    let ridge = qh.ridges.len();
    qh.ridges.push(RidgeT::default());
    // zinc_(Ztotridges);
    if qh.ridge_id == u32::MAX {
        eprintln!("qhull warning: more than 2^32 ridges.  Qhull results are OK.  Since the ridge ID wraps around to 0, two ridges may have the same identifier.");
    }
    qh.ridges[ridge].id = qh.ridge_id;
    qh.ridge_id = qh.ridge_id.wrapping_add(1);
    ridge
}

/// `qh_removefacet(qh, facet)` (poly_r.c 1188-1208): unlinks facet from qh.facet_list, updating qh.newfacet_list,
/// qh.facet_next and qh.visible_list.
pub fn qh_removefacet(qh: &mut QhT, facet: FacetId) {
    let next = qh.facets[facet].next; // next is always defined
    let previous = qh.facets[facet].previous;
    if facet == qh.newfacet_list {
        qh.newfacet_list = next;
    }
    if facet == qh.facet_next {
        qh.facet_next = next;
    }
    if facet == qh.visible_list {
        qh.visible_list = next;
    }
    if previous != 0 {
        qh.facets[previous].next = next;
        qh.facets[next].previous = previous;
    } else {
        // 1st facet in qh->facet_list
        qh.facet_list = next;
        let first = qh.facet_list;
        qh.facets[first].previous = 0;
    }
    qh.num_facets -= 1;
}

/// `qh_removevertex(qh, vertex)` (poly_r.c 1219-1235): unlinks vertex from qh.vertex_list, updating
/// qh.newvertex_list.
pub fn qh_removevertex(qh: &mut QhT, vertex: VertexId) {
    let next = qh.vertices[vertex].next; // next is always defined
    let previous = qh.vertices[vertex].previous;
    if vertex == qh.newvertex_list {
        qh.newvertex_list = next;
    }
    if previous != 0 {
        qh.vertices[previous].next = next;
        qh.vertices[next].previous = previous;
    } else {
        // 1st vertex in qh->vertex_list
        qh.vertex_list = next;
        let first = qh.vertex_list;
        qh.vertices[first].previous = 0;
    }
    qh.num_vertices -= 1;
}

/// `qh_checkflipped(qh, facet, distp, allerror)` (poly_r.c): false (and facet flipped) if qh.interior_point is not
/// clearly below facet's hyperplane (`dist >= -qh.DISTround` with allerror, else `dist > 0`); a flipped facet past the
/// initial simplex may restart qhull. `distp` receives the distance.
pub fn qh_checkflipped(qh: &mut QhT, facet: FacetId, distp: Option<&mut crate::libqhull_r::RealT>, allerror: bool) -> Result<bool, crate::libqhull_r::QhRestart> {
    if qh.facets[facet].flipped && distp.is_none() {
        return Ok(false);
    }
    // zzinc_(Zdistcheck);
    let interior = qh.interior_point.clone();
    let dist = crate::geom_r::qh_distplane(qh, &interior, 0, facet);
    if let Some(d) = distp {
        *d = dist;
    }
    if (allerror && dist >= -qh.DISTround) || (!allerror && dist > 0.0) {
        qh.facets[facet].flipped = true;
        if qh.num_facets > qh.hull_dim + 1 {
            // qh_initialhull reverses orientation if !qh_checkflipped; zzinc_(Zflippedfacets)
            crate::libqhull_r::qh_joggle_restart(qh, "flipped facet")?;
        }
        return Ok(false);
    }
    Ok(true)
}
