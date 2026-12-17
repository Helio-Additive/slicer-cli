//! poly2_r.c (qhull 2020.2): more facet and vertex list functions. A pointer is an index into `QhT`'s arenas (0 is
//! NULL); trace output and statistics change no result and are not kept.
use crate::libqhull_r::{FacetId, QhT, VertexId, VertexT};

/// `qh_newvertex(qh, point)` (poly2_r.c 2924-2942): a new vertex (zeroed) with the next vertex id at point.
pub fn qh_newvertex(qh: &mut QhT, point: Option<usize>) -> VertexId {
    // zinc_(Ztotvertices);
    let vertex = qh.vertices.len();
    qh.vertices.push(VertexT::default()); // qh_memalloc then memset 0
    if qh.vertex_id == u32::MAX {
        qh.vertices.pop(); // qh_memfree
        panic!("qhull error: 2^32 or more vertices.  vertexT.id field overflows.  Vertices would not be sorted correctly.");
    }
    if qh.vertex_id == qh.tracevertex_id {
        qh.tracevertex = vertex;
    }
    qh.vertices[vertex].id = qh.vertex_id;
    qh.vertex_id = qh.vertex_id.wrapping_add(1);
    qh.vertices[vertex].point = point;
    vertex
}

/// `qh_prependfacet(qh, facet, facetlist)` (poly2_r.c 3220-3243): prepends facet to *facetlist (qh.facet_tail when
/// NULL), updating qh.facet_list and qh.facet_next when they were the list's head; *facetlist becomes facet.
pub fn qh_prependfacet(qh: &mut QhT, facet: FacetId, facetlist: &mut FacetId) {
    if *facetlist == 0 {
        *facetlist = qh.facet_tail;
    }
    let list = *facetlist;
    let prevfacet = qh.facets[list].previous;
    qh.facets[facet].previous = prevfacet;
    if prevfacet != 0 {
        qh.facets[prevfacet].next = facet;
    }
    qh.facets[list].previous = facet;
    qh.facets[facet].next = *facetlist;
    if qh.facet_list == list {
        // this may change *facetlist
        qh.facet_list = facet;
    }
    if qh.facet_next == list {
        qh.facet_next = facet;
    }
    *facetlist = facet;
    qh.num_facets += 1;
}

/// `qh_createsimplex(qh, vertices)` (poly2_r.c 1491-1521): the facets of a simplex on `vertices` (a set of vertex
/// handles), appended to qh.facet_list: facet k has every vertex but the kth (`qh_setnew_delnthsorted`), top
/// orientation alternating from the first, and every other new facet as neighbors; the vertices are appended to
/// qh.vertex_list.
pub fn qh_createsimplex(qh: &mut QhT, vertices: &crate::qset_r::SetT) {
    use crate::poly_r::{qh_appendfacet, qh_appendvertex, qh_newfacet};
    use crate::qset_r::{qh_setappend, qh_setnew_delnthsorted, qh_settemp, qh_settempfree, qh_settruncate};
    let mut toporient = true;
    let hull_dim = qh.hull_dim;
    let mut newfacets = Some(qh_settemp(&mut qh.qhmem, hull_dim + 1));
    // FOREACHvertex_i_(qh, vertices)
    let vertex_n = vertices.returnsize();
    for vertex_i in 0..vertex_n {
        let vertex = vertices.e[vertex_i as usize];
        if vertex == 0 {
            break;
        }
        let newfacet = qh_newfacet(qh);
        qh.facets[newfacet].vertices = Some(qh_setnew_delnthsorted(&mut qh.qhmem, vertices, vertex_n, vertex_i, 0));
        if toporient {
            qh.facets[newfacet].toporient = true;
        }
        qh_appendfacet(qh, newfacet);
        qh.facets[newfacet].newfacet = true;
        qh_appendvertex(qh, vertex);
        qh_setappend(&mut qh.qhmem, &mut newfacets, newfacet);
        toporient ^= true;
    }
    // FORALLnew_facets
    let mut newfacet = qh.newfacet_list;
    while newfacet != 0 && qh.facets[newfacet].next != 0 {
        let mut nth = 0usize;
        // FORALLfacet_(qh->newfacet_list)
        let mut facet = qh.newfacet_list;
        while facet != 0 && qh.facets[facet].next != 0 {
            if facet != newfacet {
                // SETelem_(newfacet->neighbors, nth++)= facet;
                qh.facets[newfacet].neighbors.as_mut().expect("neighbors").e[nth] = facet;
                nth += 1;
            }
            facet = qh.facets[facet].next;
        }
        qh_settruncate(qh.facets[newfacet].neighbors.as_mut().expect("neighbors"), hull_dim);
        newfacet = qh.facets[newfacet].next;
    }
    qh_settempfree(&mut qh.qhmem, &mut newfacets);
}

/// `qh_point(qh, id)` (poly2_r.c 3089-3098): the point of id (a handle: coordinate offset + 1), from qh.first_point
/// or qh.other_points; NULL (0) if none.
pub fn qh_point(qh: &QhT, id: i32) -> usize {
    if id < 0 {
        return 0;
    }
    if id < qh.num_points {
        return qh.first_point + id as usize * qh.hull_dim as usize + 1;
    }
    let id = id - qh.num_points;
    if id < crate::qset_r::qh_setsize(qh.other_points.as_ref()) {
        return qh.other_points.as_ref().expect("other_points").e[id as usize];
    }
    0
}

/// `qh_INITIALmax` (user_r.h 461): if dim >= qh_INITIALmax, use min/max coordinate points for the initial simplex.
pub const QH_INITIALMAX: i32 = 8;
/// `qh_INITIALsearch` (user_r.h 449): if qh_INITIALmax, search points up to this dimension.
pub const QH_INITIALSEARCH: usize = 6;

/// `qh_initialvertices(qh, dim, maxpoints, points, numpoints)` (poly2_r.c 2348-2443): the dim+1 vertices of the
/// initial simplex (a temporary set, new vertices in descending id order): from qh_maxsimplex over all points ('Qs'),
/// random points ('Qr'), the min / max coordinate points first in dimension qh_INITIALmax or more, else
/// qh_maxsimplex. `maxpoints` (point handles) may be compacted.
pub fn qh_initialvertices(
    qh: &mut QhT,
    coords: &[crate::libqhull_r::RealT],
    dim: usize,
    maxpoints: &mut crate::qset_r::SetT,
    points: usize,
    numpoints: usize,
) -> Result<crate::qset_r::SetT, crate::libqhull_r::QhRestart> {
    use crate::geom2_r::{qh_detsimplex, qh_maxsimplex};
    use crate::qset_r::{qh_setaddnth, qh_setappend, qh_setcompact, qh_setin, qh_setsize, qh_settemp, qh_settempfree};
    let mut nearzero = false;
    let mut vertices = Some(qh_settemp(&mut qh.qhmem, dim as i32 + 1));
    let mut simplex = Some(qh_settemp(&mut qh.qhmem, dim as i32 + 1));
    if qh.ALLpoints {
        qh_maxsimplex(qh, coords, dim, None, points, numpoints, &mut simplex)?;
    } else if qh.RANDOMoutside {
        while qh_setsize(simplex.as_ref()) != dim as i32 + 1 {
            let mut randr = crate::random_r::qh_rand(qh) as f64;
            randr /= crate::random_r::QH_RANDOMMAX + 1.0;
            randr = (qh.num_points as f64 * randr).floor();
            let mut idx = randr as i32;
            while qh_setin(simplex.as_ref(), qh_point(qh, idx)) != 0 {
                idx += 1; // in case qh_RANDOMint always returns the same value
                idx = if idx < qh.num_points { idx } else { 0 };
            }
            let p = qh_point(qh, idx);
            qh_setappend(&mut qh.qhmem, &mut simplex, p);
        }
    } else if qh.hull_dim >= QH_INITIALMAX {
        let mut tested = Some(qh_settemp(&mut qh.qhmem, dim as i32 + 1));
        let (first, second) = (maxpoints.e[0], maxpoints.e[1]);
        qh_setappend(&mut qh.qhmem, &mut simplex, first); // max and min X coord
        qh_setappend(&mut qh.qhmem, &mut simplex, second);
        qh_maxsimplex(qh, coords, QH_INITIALSEARCH.min(dim), Some(&*maxpoints), points, numpoints, &mut simplex)?;
        let mut k = qh_setsize(simplex.as_ref()) as usize;
        // FOREACHpoint_i_(qh, maxpoints): first try up to dim, max. coord. points, then the min. coord points
        for parity in [1usize, 0usize] {
            let n = maxpoints.returnsize() as usize;
            // FOREACHsetelement_i_ runs point_i over 0..qh_setsize (not stopping at a NULL)
            for point_i in 0..n {
                let point = maxpoints.e[point_i];
                if k >= dim {
                    break; // qh_maxsimplex for last point
                }
                if point_i & 0x1 == parity && qh_setin(simplex.as_ref(), point) == 0 && qh_setin(tested.as_ref(), point) == 0 {
                    qh_detsimplex(qh, coords, point - 1, simplex.as_ref().expect("simplex"), k, &mut nearzero)?;
                    if nearzero {
                        qh_setappend(&mut qh.qhmem, &mut tested, point);
                    } else {
                        qh_setappend(&mut qh.qhmem, &mut simplex, point);
                        k += 1;
                    }
                }
            }
        }
        // remove tested points from maxpoints
        let n = maxpoints.returnsize() as usize;
        for point_i in 0..n {
            let point = maxpoints.e[point_i];
            if qh_setin(simplex.as_ref(), point) != 0 || qh_setin(tested.as_ref(), point) != 0 {
                maxpoints.e[point_i] = 0;
            }
        }
        qh_setcompact(Some(&mut *maxpoints));
        let mut idx = 0;
        while k < dim {
            let point = qh_point(qh, idx);
            idx += 1;
            if point == 0 {
                break;
            }
            if qh_setin(simplex.as_ref(), point) == 0 && qh_setin(tested.as_ref(), point) == 0 {
                qh_detsimplex(qh, coords, point - 1, simplex.as_ref().expect("simplex"), k, &mut nearzero)?;
                if !nearzero {
                    qh_setappend(&mut qh.qhmem, &mut simplex, point);
                    k += 1;
                }
            }
        }
        qh_settempfree(&mut qh.qhmem, &mut tested);
        qh_maxsimplex(qh, coords, dim, Some(&*maxpoints), points, numpoints, &mut simplex)?;
    } else {
        // qh.hull_dim < qh_INITIALmax
        qh_maxsimplex(qh, coords, dim, Some(&*maxpoints), points, numpoints, &mut simplex)?;
    }
    for point in simplex.as_ref().expect("simplex").elements() {
        let v = qh_newvertex(qh, Some(point - 1));
        qh_setaddnth(&mut qh.qhmem, &mut vertices, 0, v); // descending order
    }
    qh_settempfree(&mut qh.qhmem, &mut simplex);
    Ok(vertices.expect("vertices"))
}

/// `qh_pointid(qh, point)` (poly_r.c): the id of a point (the offset of its first coordinate): its index in
/// qh.first_point, else qh.num_points + its index in qh.other_points, else qh_IDunknown; qh_IDnone for NULL. (C also
/// answers qh_IDinterior for qh.interior_point, which is its own array here and never a vertex's point.)
pub fn qh_pointid(qh: &QhT, point: Option<usize>) -> i32 {
    use crate::libqhull_r::{QH_IDNONE, QH_IDUNKNOWN};
    let Some(point) = point else { return QH_IDNONE };
    let first = qh.first_point;
    let dim = qh.hull_dim as usize;
    if point >= first && point < first + qh.num_points as usize * dim {
        return ((point - first) / dim) as i32;
    }
    let id = crate::qset_r::qh_setindex(qh.other_points.as_ref(), point + 1);
    if id != -1 {
        return id + qh.num_points;
    }
    QH_IDUNKNOWN
}

/// `qh_resetlists(qh, stats, resetVisible)` (poly2_r.c): clears v.newfacet, f.newfacet and f.dupridge on the new
/// lists, f.replace and f.visible on the visible list (with resetVisible), and empties qh.newvertex_list,
/// qh.newfacet_list and qh.visible_list. The statistics of `stats` are not kept.
pub fn qh_resetlists(qh: &mut QhT, _stats: bool, reset_visible: bool) {
    // FORALLvertex_(qh->newvertex_list)
    let mut vertex = qh.newvertex_list;
    while vertex != 0 && qh.vertices[vertex].next != 0 {
        qh.vertices[vertex].newfacet = false;
        vertex = qh.vertices[vertex].next;
    }
    qh.newvertex_list = 0;
    qh.first_newfacet = 0;
    // FORALLnew_facets
    let mut newfacet = qh.newfacet_list;
    while newfacet != 0 && qh.facets[newfacet].next != 0 {
        qh.facets[newfacet].newfacet = false;
        qh.facets[newfacet].dupridge = false;
        newfacet = qh.facets[newfacet].next;
    }
    qh.newfacet_list = 0;
    if reset_visible {
        // FORALLvisible_facets
        let mut visible = qh.visible_list;
        while visible != 0 && qh.facets[visible].visible {
            qh.facets[visible].f = 0; // visible->f.replace= NULL
            qh.facets[visible].visible = false;
            visible = qh.facets[visible].next;
        }
        qh.num_visible = 0;
    }
    qh.visible_list = 0;
    qh.NEWfacets = false;
    qh.NEWtentative = false;
}

/// `qh_vertexneighbors(qh)` (poly2_r.c): the neighbor facets of every vertex of the non-visible facets, once.
pub fn qh_vertexneighbors(qh: &mut QhT) {
    if qh.VERTEXneighbors {
        return;
    }
    qh.vertex_visit = qh.vertex_visit.wrapping_add(1);
    let mut facet = qh.facet_list;
    while facet != 0 && qh.facets[facet].next != 0 {
        if !qh.facets[facet].visible {
            for vertex in qh.facets[facet].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
                if qh.vertices[vertex].visitid != qh.vertex_visit {
                    qh.vertices[vertex].visitid = qh.vertex_visit;
                    let hull_dim = qh.hull_dim;
                    qh.vertices[vertex].neighbors = Some(crate::qset_r::qh_setnew(&mut qh.qhmem, hull_dim));
                }
                let mut nb = qh.vertices[vertex].neighbors.take();
                crate::qset_r::qh_setappend(&mut qh.qhmem, &mut nb, facet);
                qh.vertices[vertex].neighbors = nb;
            }
        }
        facet = qh.facets[facet].next;
    }
    qh.VERTEXneighbors = true;
}

/// `qh_vertexintersect_new(qh, vertexsetA, vertexsetB)` (poly2_r.c): the vertices of both inverse-sorted sets (a
/// new set).
pub fn qh_vertexintersect_new(qh: &mut QhT, vertexset_a: &crate::qset_r::SetT, vertexset_b: &crate::qset_r::SetT) -> crate::qset_r::SetT {
    let hull_dim = qh.hull_dim;
    let mut intersection = Some(crate::qset_r::qh_setnew(&mut qh.qhmem, hull_dim - 1));
    let (mut a, mut b) = (0usize, 0usize);
    while vertexset_a.e[a] != 0 && vertexset_b.e[b] != 0 {
        if vertexset_a.e[a] == vertexset_b.e[b] {
            crate::qset_r::qh_setappend(&mut qh.qhmem, &mut intersection, vertexset_a.e[a]);
            a += 1;
            b += 1;
        } else if qh.vertices[vertexset_a.e[a]].id > qh.vertices[vertexset_b.e[b]].id {
            a += 1;
        } else {
            b += 1;
        }
    }
    intersection.expect("intersection")
}

/// `qh_checklists(qh, facetlist)` (poly2_r.c): the facet list and qh.vertex_list are well linked (ids below the
/// next ids, previous links, the sentinels, qh.facet_next / newfacet_list / visible_list / newvertex_list on their
/// lists), marking each facet with a new qh.visit_id and each vertex with a new qh.vertex_visit. On an error qhull
/// reports and ends (the caller's qh_errexit2): here, false.
pub fn qh_checklists(qh: &mut QhT, facetlist: FacetId) -> bool {
    let vertexlist = qh.vertex_list;
    let mut previousvertex: VertexId = 0;
    if facetlist != 0 {
        let tail = qh.facet_tail;
        if tail == 0 || qh.facets[tail].id != 0 || qh.facets[tail].next != 0 {
            panic!("qhull internal error (qh_checklists): either qh.facet_tail f{} is NULL, or its id is not 0, or its next is not NULL", qh.facets[tail].id);
        }
        let mut previousfacet = if facetlist == qh.facet_list { 0 } else { qh.facets[facetlist].previous };
        qh.visit_id = qh.visit_id.wrapping_add(1);
        let (mut newseen, mut nextseen, mut visibleseen) = (false, false, false);
        let mut facet = facetlist;
        while facet != 0 && qh.facets[facet].next != 0 {
            if qh.facets[facet].visitid >= qh.visit_id || qh.facets[facet].id >= qh.facet_id {
                return false;
            }
            qh.facets[facet].visitid = qh.visit_id;
            if qh.facets[facet].previous != previousfacet {
                return false;
            }
            previousfacet = facet;
            if facetlist == qh.facet_list {
                if facet == qh.visible_list {
                    if newseen {
                        return false;
                    }
                    visibleseen = true;
                }
                if facet == qh.newfacet_list {
                    newseen = true;
                }
                if facet == qh.facet_next {
                    nextseen = true;
                }
            }
            facet = qh.facets[facet].next;
        }
        if facetlist == qh.facet_list {
            let nonempty = |f: FacetId| f != 0 && qh.facets[f].next != 0;
            if (!nextseen && nonempty(qh.facet_next)) || (!newseen && nonempty(qh.newfacet_list)) || (!visibleseen && nonempty(qh.visible_list)) {
                return false;
            }
        }
    }
    if vertexlist != 0 {
        let tail = qh.vertex_tail;
        if tail == 0 || qh.vertices[tail].id != 0 || qh.vertices[tail].next != 0 {
            panic!("qhull internal error (qh_checklists): either qh.vertex_tail v{} is NULL, or its id is not 0, or its next is not NULL", qh.vertices[tail].id);
        }
        qh.vertex_visit = qh.vertex_visit.wrapping_add(1);
        let mut newvertexseen = false;
        let mut vertex = vertexlist;
        while vertex != 0 && qh.vertices[vertex].next != 0 {
            if qh.vertices[vertex].visitid >= qh.vertex_visit || qh.vertices[vertex].id >= qh.vertex_id {
                return false;
            }
            qh.vertices[vertex].visitid = qh.vertex_visit;
            if qh.vertices[vertex].previous != previousvertex {
                return false;
            }
            previousvertex = vertex;
            if vertex == qh.newvertex_list {
                newvertexseen = true;
            }
            vertex = qh.vertices[vertex].next;
        }
        if !newvertexseen && qh.newvertex_list != 0 && qh.vertices[qh.newvertex_list].next != 0 {
            return false;
        }
    }
    true
}

/// `qh_checkvertex(qh, vertex, allchecks, waserrorp)` (poly2_r.c): a known point, an id below qh.vertex_id, a visit
/// id not past qh.vertex_visit, and (allchecks) every neighbor holding the vertex; an error ends qhull (a panic).
pub fn qh_checkvertex(qh: &QhT, vertex: VertexId, allchecks: bool) {
    let v = &qh.vertices[vertex];
    if qh_pointid(qh, v.point) == crate::libqhull_r::QH_IDUNKNOWN {
        panic!("qhull internal error (qh_checkvertex): unknown point id for v{}", v.id);
    }
    if v.id >= qh.vertex_id {
        panic!("qhull internal error (qh_checkvertex): unknown vertex v{} >= qh.vertex_id {}", v.id, qh.vertex_id);
    }
    if v.visitid > qh.vertex_visit {
        panic!("qhull internal error (qh_checkvertex): expecting v{}.visitid <= qh.vertex_visit", v.id);
    }
    if allchecks && !v.deleted && crate::qset_r::qh_setsize(v.neighbors.as_ref()) != 0 {
        for neighbor in v.neighbors.as_ref().expect("neighbors").elements() {
            if crate::qset_r::qh_setin(qh.facets[neighbor].vertices.as_ref(), vertex) == 0 {
                panic!("qhull internal error (qh_checkvertex): neighbor f{} does not contain v{}", qh.facets[neighbor].id, v.id);
            }
        }
    }
}

/// `qh_checkfacet(qh, facet, newmerge, waserrorp)` (poly2_r.c): the consistency of a facet (ids, flags, sets,
/// vertex order, neighbor and ridge counts, mutual neighbors, ridges, and for a non-simplicial facet the vertices it
/// shares with each neighbor); an error ends qhull (a panic). Leaves f.seen of the neighbors, r.seen of the ridges and
/// (non-simplicial) v.seen / v.seen2 as C does.
pub fn qh_checkfacet(qh: &mut QhT, facet: FacetId, newmerge: bool) {
    use crate::libqhull_r::{QH_DUPLICATERIDGE, QH_MERGERIDGE};
    use crate::qset_r::{qh_setcheck, qh_setequal_skip, qh_setin, qh_setindex, qh_setsize};
    let fid = qh.facets[facet].id;
    let err = |msg: &str| -> ! { panic!("qhull internal error (qh_checkfacet): f{fid}: {msg}") };
    let f = &qh.facets[facet];
    if f.id >= qh.facet_id {
        err("unknown facet id");
    }
    if f.visitid > qh.visit_id {
        err("visitid > qh.visit_id");
    }
    if f.visible && !qh.NEWtentative {
        err("facet is visible (on qh.visible_list)");
    }
    if f.redundant && !f.visible && qh_setsize(qh.degen_mergeset.as_ref()) == 0 {
        err("redundant facet with empty qh.degen_mergeset");
    }
    if f.degenerate && !f.visible && qh_setsize(qh.degen_mergeset.as_ref()) == 0 {
        err("degenerate facet with empty qh.degen_mergeset");
    }
    if f.normal.is_empty() {
        err("facet has no normal");
    }
    if !f.newfacet && (f.dupridge || f.newmerge) {
        err("f.dupridge or f.newmerge not on qh.newfacet_list");
    }
    qh_setcheck(f.vertices.as_ref(), "vertices for f", fid);
    qh_setcheck(f.ridges.as_ref(), "ridges for f", fid);
    qh_setcheck(f.outsideset.as_ref(), "outsideset for f", fid);
    qh_setcheck(f.coplanarset.as_ref(), "coplanarset for f", fid);
    qh_setcheck(f.neighbors.as_ref(), "neighbors for f", fid);
    let mut previousid = i32::MAX as u32;
    let vertices = f.vertices.as_ref().map(|s| s.elements()).unwrap_or_default();
    for &vertex in &vertices {
        if qh.vertices[vertex].deleted {
            err("deleted vertex");
        }
        if qh.vertices[vertex].id >= previousid {
            err("vertices not in descending order");
        }
        previousid = qh.vertices[vertex].id;
    }
    let numneighbors = qh_setsize(f.neighbors.as_ref());
    let numvertices = qh_setsize(f.vertices.as_ref());
    let numridges = qh_setsize(f.ridges.as_ref());
    if f.simplicial {
        if numvertices + numneighbors != 2 * qh.hull_dim && !f.degenerate && !f.redundant {
            err("simplicial facet with the wrong number of vertices and neighbors");
        }
    } else {
        if !newmerge && (numvertices < qh.hull_dim || numneighbors < qh.hull_dim) && !f.degenerate && !f.redundant {
            err("non-simplicial facet with too few vertices or neighbors");
        }
        if (numridges < numneighbors || (qh.hull_dim == 3 && numvertices > numridges && !qh.NEWfacets) || (qh.hull_dim == 2 && numridges + numvertices + numneighbors != 6))
            && !f.degenerate
            && !f.redundant
        {
            err("wrong number of ridges");
        }
    }
    let neighbors = f.neighbors.as_ref().map(|s| s.elements()).unwrap_or_default();
    let ridges = f.ridges.as_ref().map(|s| s.elements()).unwrap_or_default();
    let (simplicial, degenerate, fnewfacet) = (f.simplicial, f.degenerate, f.newfacet);
    for &neighbor in &neighbors {
        if neighbor == QH_MERGERIDGE || neighbor == QH_DUPLICATERIDGE {
            err("qh_MERGEridge or qh_DUPLICATEridge as a neighbor");
        }
        if qh.facets[neighbor].visible {
            err("visible neighbor");
        }
        qh.facets[neighbor].seen = true;
    }
    for &neighbor in &neighbors {
        if qh_setin(qh.facets[neighbor].neighbors.as_ref(), facet) == 0 {
            err("neighbor does not have this facet as a neighbor");
        }
        if !qh.facets[neighbor].seen {
            err("neighbor is a duplicate");
        }
        qh.facets[neighbor].seen = false;
    }
    for &ridge in &ridges {
        qh_setcheck(qh.ridges[ridge].vertices.as_ref(), "vertices for r", qh.ridges[ridge].id);
        qh.ridges[ridge].seen = false;
    }
    for &ridge in &ridges {
        if qh.ridges[ridge].seen {
            err("duplicate ridge");
        }
        qh.ridges[ridge].seen = true;
        if qh_setsize(qh.ridges[ridge].vertices.as_ref()) != qh.hull_dim - 1 {
            err("ridge with the wrong number of vertices");
        }
        let r = &qh.ridges[ridge];
        let neighbor = if r.top == facet { r.bottom } else { r.top }; // otherfacet_
        qh.facets[neighbor].seen = true;
        if qh_setin(qh.facets[facet].neighbors.as_ref(), neighbor) == 0 {
            err("ridge's neighbor is not a neighbor");
        }
        let r = &qh.ridges[ridge];
        if !fnewfacet && !qh.facets[neighbor].newfacet && (!r.tested || r.nonconvex || r.mergevertex) {
            err("ridge not tested, or nonconvex, or mergevertex");
        }
    }
    if !simplicial {
        for &neighbor in &neighbors {
            if !qh.facets[neighbor].seen {
                err("neighbor without a ridge");
            }
            let fv = qh.facets[facet].vertices.clone().expect("vertices");
            let nv = qh.facets[neighbor].vertices.clone().expect("vertices");
            let intersection = qh_vertexintersect_new(qh, &fv, &nv);
            crate::qset_r::qh_settemppush(&mut qh.qhmem, Some(&intersection));
            for &vertex in &vertices {
                qh.vertices[vertex].seen = false;
                qh.vertices[vertex].seen2 = false;
            }
            for vertex in intersection.elements() {
                qh.vertices[vertex].seen = true;
            }
            for &ridge in &ridges {
                let r = &qh.ridges[ridge];
                if neighbor != (if r.top == facet { r.bottom } else { r.top }) {
                    continue;
                }
                for vertex in r.vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
                    if !qh.vertices[vertex].seen {
                        err("ridge vertex not shared with the neighbor");
                    }
                    qh.vertices[vertex].seen2 = true;
                }
            }
            if !newmerge {
                for vertex in intersection.elements() {
                    if !qh.vertices[vertex].seen2 && !qh.MERGING && !qh.FORCEoutput {
                        panic!("qhull topology error (qh_checkfacet): vertex v{} in f{fid} intersect f{} but not in a ridge", qh.vertices[vertex].id, qh.facets[neighbor].id);
                    }
                }
            }
            let mut intersection = Some(intersection);
            crate::qset_r::qh_settempfree(&mut qh.qhmem, &mut intersection);
        }
    } else {
        for &neighbor in &neighbors {
            if qh.facets[neighbor].simplicial && !degenerate && !qh.facets[neighbor].degenerate {
                let skip_a = qh_setindex(qh.facets[facet].neighbors.as_ref(), neighbor); // SETindex_
                let skip_b = qh_setindex(qh.facets[neighbor].neighbors.as_ref(), facet);
                if skip_a < 0
                    || skip_b < 0
                    || qh_setequal_skip(qh.facets[facet].vertices.as_ref().unwrap(), skip_a, qh.facets[neighbor].vertices.as_ref().unwrap(), skip_b) == 0
                {
                    err("facet and neighbor do not share the vertices of their ridge");
                }
            }
        }
    }
    if !newmerge && qh.CHECKduplicates && qh.hull_dim < 5 && (qh.IStracing > 2 || qh.CHECKfrequently) {
        let last_v = (qh.hull_dim - 2) as usize;
        for (ridge_i, &ridge) in ridges.iter().enumerate() {
            if !qh.ridges[ridge].mergevertex {
                for &ridge2 in &ridges[ridge_i + 1..] {
                    let (a, b) = (qh.ridges[ridge].vertices.as_ref().unwrap(), qh.ridges[ridge2].vertices.as_ref().unwrap());
                    if a.e[last_v] == b.e[last_v] && a.e[0] == b.e[0] && crate::qset_r::qh_setequal(Some(a), Some(b)) != 0 {
                        err("duplicate ridges");
                    }
                }
            }
        }
    }
}

/// `qh_checkpolygon(qh, facetlist)` (poly2_r.c): checks the lists, every facet (qh_checkfacet), every vertex
/// (qh_checkvertex), and the counts of facets, vertices, ridges and vertex neighbors; an error ends qhull (a panic).
/// Leaves v.seen false and v.visitid the number of facets holding the vertex, and moves qh.vertex_visit on, as C.
pub fn qh_checkpolygon(qh: &mut QhT, facetlist: FacetId) {
    use crate::qset_r::{qh_setcheck, qh_setsize};
    let mut numfacets = 0i32;
    let mut numvertices = 0i32;
    let mut numridges = 0i32;
    if !qh_checklists(qh, facetlist) {
        panic!("qhull internal error: qh_checklists failed in qh_checkpolygon");
    }
    let mut nextseen = facetlist != qh.facet_list || qh.ONLYgood; // allow f.outsideset
    let (mut newseen, mut visibleseen) = (false, false);
    let mut facet = facetlist;
    while facet != 0 && qh.facets[facet].next != 0 {
        if facet == qh.visible_list {
            visibleseen = true;
        }
        if facet == qh.newfacet_list {
            newseen = true;
        }
        let f = &qh.facets[facet];
        if f.newfacet && !newseen && !visibleseen {
            panic!("qhull internal error (qh_checkpolygon): f{} is 'newfacet' but it is not on qh.newfacet_list or visible_list", f.id);
        }
        if !f.newfacet && newseen {
            panic!("qhull internal error (qh_checkpolygon): f{} is on qh.newfacet_list but it is not 'newfacet'", f.id);
        }
        if f.visible != (visibleseen & !newseen) {
            panic!("qhull internal error (qh_checkpolygon): f{} 'visible' does not match qh.visible_list", f.id);
        }
        let checkfacet = if qh.NEWtentative { !f.newfacet } else { !f.visible };
        if checkfacet {
            if !nextseen {
                if facet == qh.facet_next {
                    nextseen = true; // previous facets do not have outsideset
                } else if qh_setsize(f.outsideset.as_ref()) != 0 && (!qh.NARROWhull || f.furthestdist >= qh.MINoutside) {
                    panic!("qhull internal error (qh_checkpolygon): f{} has outside points before qh.facet_next", f.id);
                }
            }
            numfacets += 1;
            qh_checkfacet(qh, facet, false);
        } else if f.visible && qh.NEWfacets && (qh_setsize(f.neighbors.as_ref()) != 0 || qh_setsize(f.ridges.as_ref()) != 0) {
            panic!("qhull internal error (qh_checkpolygon): expecting empty f.neighbors and f.ridges for visible facet f{}", f.id);
        }
        facet = qh.facets[facet].next;
    }
    let vertexlist = if facetlist == qh.facet_list {
        qh.vertex_list
    } else if facetlist == qh.newfacet_list {
        qh.newvertex_list
    } else {
        0
    };
    let mut newvertexseen = false;
    let mut vertex = vertexlist;
    while vertex != 0 && qh.vertices[vertex].next != 0 {
        qh_checkvertex(qh, vertex, false);
        if vertex == qh.newvertex_list {
            newvertexseen = true;
        }
        qh.vertices[vertex].seen = false;
        qh.vertices[vertex].visitid = 0;
        let v = &qh.vertices[vertex];
        if v.newfacet && !newvertexseen && !v.deleted {
            panic!("qhull internal error (qh_checkpolygon): v{} is 'newfacet' but it is not on new vertex list", v.id);
        }
        vertex = qh.vertices[vertex].next;
    }
    let mut facet = facetlist;
    while facet != 0 && qh.facets[facet].next != 0 {
        if !qh.facets[facet].visible {
            if qh.facets[facet].simplicial {
                numridges += qh.hull_dim;
            } else {
                numridges += qh_setsize(qh.facets[facet].ridges.as_ref());
            }
            for vertex in qh.facets[facet].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
                qh.vertices[vertex].visitid = qh.vertices[vertex].visitid.wrapping_add(1);
                if !qh.vertices[vertex].seen {
                    qh.vertices[vertex].seen = true;
                    numvertices += 1;
                    if qh_pointid(qh, qh.vertices[vertex].point) == crate::libqhull_r::QH_IDUNKNOWN {
                        panic!("qhull internal error (qh_checkpolygon): unknown point for vertex v{}", qh.vertices[vertex].id);
                    }
                }
            }
        }
        facet = qh.facets[facet].next;
    }
    qh.vertex_visit = qh.vertex_visit.wrapping_add(numfacets as u32);
    if facetlist == qh.facet_list {
        if numfacets != qh.num_facets - qh.num_visible {
            panic!("qhull internal error (qh_checkpolygon): actual number of facets is {numfacets}, cumulative facet count is {} - {} visible facets", qh.num_facets, qh.num_visible);
        }
        qh.vertex_visit = qh.vertex_visit.wrapping_add(1);
        if qh.VERTEXneighbors {
            let mut totvneighbors = 0;
            let mut totfacetvertices = 0;
            let mut vertex = qh.vertex_list;
            while vertex != 0 && qh.vertices[vertex].next != 0 {
                let v = &qh.vertices[vertex];
                if v.neighbors.is_none() {
                    panic!("qhull internal error (qh_checkpolygon): missing vertex neighbors for v{}", v.id);
                }
                qh_setcheck(v.neighbors.as_ref(), "neighbors for v", v.id);
                if !v.deleted {
                    totvneighbors += qh_setsize(v.neighbors.as_ref());
                }
                vertex = v.next;
            }
            let mut facet = facetlist;
            while facet != 0 && qh.facets[facet].next != 0 {
                if !qh.facets[facet].visible {
                    totfacetvertices += qh_setsize(qh.facets[facet].vertices.as_ref());
                }
                facet = qh.facets[facet].next;
            }
            if totvneighbors != totfacetvertices {
                panic!("qhull internal error (qh_checkpolygon): vertex neighbors inconsistent (tot_vneighbors {totvneighbors} != tot_facetvertices {totfacetvertices})");
            }
        }
        if numvertices != qh.num_vertices - qh_setsize(qh.del_vertices.as_ref()) {
            panic!("qhull internal error (qh_checkpolygon): actual number of vertices is {numvertices}, cumulative vertex count is {}", qh.num_vertices - qh_setsize(qh.del_vertices.as_ref()));
        }
        if qh.hull_dim == 2 && numvertices != numfacets {
            panic!("qhull internal error (qh_checkpolygon): #vertices {numvertices} != #facets {numfacets}");
        }
        if qh.hull_dim == 3 && numvertices + numfacets - numridges / 2 != 2 {
            eprintln!(
                "qhull warning: #vertices {numvertices} + #facets {numfacets} - #edges {} != 2.  A vertex appears twice in a edge list.  May occur during merging.",
                numridges / 2
            );
        }
    }
}

/// `qh_ALGORITHMfault` / `qh_DATAfault` (poly_r.h 27 / 35): the `fault` argument of `qh_checkconvex`.
pub const QH_ALGORITHMFAULT: i32 = 0;
/// `qh_DATAfault`
pub const QH_DATAFAULT: i32 = 1;

/// `qh_checkconvex(qh, facetlist, fault)` (poly2_r.c): every pair of neighbor facets is convex: for simplicial
/// facets the opposite vertex is below the neighbor, otherwise the centrum; a precision error restarts qhull with
/// joggle and else ends it (unless 'Po'; with qh_DATAfault a non-convex initial simplex ends it). The statistics it
/// resets (Zconcaveridges, Zcoplanarridges) are not kept.
pub fn qh_checkconvex(qh: &mut QhT, coords: &[crate::libqhull_r::RealT], facetlist: FacetId, fault: i32) -> Result<(), crate::libqhull_r::QhRestart> {
    use crate::libqhull_r::{qh_joggle_restart, QH_ASCENTRUM};
    let mut waserror = false;
    let mut centrum_warning = false;
    let mut first_nonsimplicial = qh.ZEROcentrum || !qh.MERGING;
    // else if (!qh->RERUN) { zzval_(Zconcaveridges)= 0; zzval_(Zcoplanarridges)= 0; }
    let mut facet = facetlist;
    while facet != 0 && qh.facets[facet].next != 0 {
        let next = qh.facets[facet].next;
        if qh.facets[facet].flipped {
            qh_joggle_restart(qh, "flipped facet")?; // also tested by qh_checkflipped
            eprintln!("qhull precision error: f{} is flipped (interior point is outside)", qh.facets[facet].id);
            waserror = true;
            facet = next;
            continue;
        }
        if qh.facets[facet].tricoplanar {
            facet = next;
            continue;
        }
        let (allsimplicial, tested_simplicial);
        if qh.MERGING && (!qh.ZEROcentrum || !qh.facets[facet].simplicial) {
            allsimplicial = false;
            tested_simplicial = false;
        } else {
            let mut all = true;
            tested_simplicial = true;
            let neighbors = qh.facets[facet].neighbors.clone().expect("neighbors");
            let n = crate::qset_r::qh_setsize(Some(&neighbors)) as usize;
            for neighbor_i in 0..n {
                let neighbor = neighbors.e[neighbor_i];
                if qh.facets[neighbor].tricoplanar {
                    continue;
                }
                if !qh.facets[neighbor].simplicial {
                    all = false;
                    continue;
                }
                let vertex = qh.facets[facet].vertices.as_ref().expect("vertices").e[neighbor_i];
                let point = qh.vertices[vertex].point.expect("point");
                let dist = crate::geom_r::qh_distplane(qh, coords, point, neighbor);
                if dist >= -qh.DISTround {
                    if fault == QH_DATAFAULT {
                        qh_joggle_restart(qh, "non-convex initial simplex")?;
                        // QH6114 / QH6379 "qhull precision error: initial simplex is not convex" (poly2_r.c 587-594)
                        return Err(crate::libqhull_r::qh_errexit(qh, crate::libqhull_r::QH_ERRSINGULAR));
                    }
                    if dist > qh.DISTround {
                        qh_joggle_restart(qh, "concave ridge")?;
                        eprintln!("qhull precision error: f{} is concave to f{}", qh.facets[facet].id, qh.facets[neighbor].id);
                        waserror = true;
                    } else if qh.ZEROcentrum {
                        if dist > 0.0 {
                            qh_joggle_restart(qh, "coplanar ridge")?;
                            eprintln!("qhull precision error: f{} is clearly not convex to f{}", qh.facets[facet].id, qh.facets[neighbor].id);
                            waserror = true;
                        }
                    } else {
                        qh_joggle_restart(qh, "coplanar ridge")?;
                    }
                }
            }
            allsimplicial = all;
        }
        if !allsimplicial {
            if first_nonsimplicial {
                first_nonsimplicial = false;
            }
            let centrum;
            if qh.CENTERtype == QH_ASCENTRUM {
                if qh.facets[facet].center.is_none() {
                    let c = crate::geom_r::qh_getcentrum(qh, coords, facet);
                    qh.facets[facet].center = Some(std::rc::Rc::new(c));
                }
                centrum = qh.facets[facet].center.as_ref().expect("center").to_vec();
            } else {
                if !centrum_warning && !qh.facets[facet].simplicial {
                    centrum_warning = true;
                    eprintln!("qhull warning: recomputing centrums for convexity test.  This may lead to false, precision errors.");
                }
                centrum = crate::geom_r::qh_getcentrum(qh, coords, facet);
            }
            for neighbor in qh.facets[facet].neighbors.clone().expect("neighbors").elements() {
                if qh.facets[neighbor].simplicial && tested_simplicial {
                    continue; // tested above since f.simplicial
                }
                if qh.facets[neighbor].tricoplanar {
                    continue;
                }
                let dist = crate::geom_r::qh_distplane(qh, &centrum, 0, neighbor);
                if dist > qh.DISTround {
                    qh_joggle_restart(qh, "concave ridge")?;
                    eprintln!("qhull precision error: f{} is concave to f{}", qh.facets[facet].id, qh.facets[neighbor].id);
                    waserror = true;
                } else if dist >= 0.0 {
                    qh_joggle_restart(qh, "coplanar ridge")?;
                    eprintln!("qhull precision error: f{} is coplanar or concave to f{}", qh.facets[facet].id, qh.facets[neighbor].id);
                    waserror = true;
                }
            }
        }
        facet = next;
    }
    if waserror && !qh.FORCEoutput {
        // qh_errexit2(qh, qh_ERRprec, errfacet1, errfacet2) (poly2_r.c 668-672)
        return Err(crate::libqhull_r::qh_errexit(qh, crate::libqhull_r::QH_ERRPREC));
    }
    Ok(())
}

/// `qh_MAXnarrow` (user_r.h 919): a narrow hull if the minimum angle between neighbors' normals is below this.
pub const QH_MAXNARROW: f64 = -0.99999999;
/// `qh_WARNnarrow` (user_r.h 931)
pub const QH_WARNNARROW: f64 = -0.999999999999999;

/// `qh_initialhull(qh, vertices)` (poly2_r.c 2244-2346): the initial simplex on `vertices`: qh_createsimplex, the
/// lists reset, qh.interior_point the vertices' center, every facet's hyperplane (all orientations reversed when the
/// interior point is clearly above the first facet, or above any facet), the flipped check (a flat simplex restarts
/// qhull with joggle, else ends it), the minimum angle between neighbors ('_narrow-hull'), then qh_checkpolygon and
/// qh_checkconvex. Trace output is not kept.
pub fn qh_initialhull(qh: &mut QhT, coords: &[crate::libqhull_r::RealT], vertices: &crate::qset_r::SetT) -> Result<(), crate::libqhull_r::QhRestart> {
    use crate::geom2_r::qh_orientoutside;
    use crate::geom_r::{minimize_, qh_distplane, qh_getangle, qh_getcenter, qh_setfacetplane};
    use crate::libqhull_r::{qh_joggle_restart, REAL_MAX};
    let mut minangle = REAL_MAX;
    qh_createsimplex(qh, vertices); // qh.facet_list
    qh_resetlists(qh, false, true); // qh_RESETvisible
    qh.facet_next = qh.facet_list; // advance facet when processed
    qh.interior_point = qh_getcenter(qh, coords, vertices);
    let firstfacet = qh.facet_list;
    qh_setfacetplane(qh, coords, firstfacet)?; // qh_joggle_restart if flipped
    if qh.facets[firstfacet].flipped {
        qh.facets[firstfacet].flipped = false;
    }
    // zzinc_(Zdistcheck);
    let interior = qh.interior_point.clone();
    let dist = qh_distplane(qh, &interior, 0, firstfacet);
    let for_all = |qh: &QhT| -> Vec<FacetId> {
        let mut out = Vec::new();
        let mut f = qh.facet_list;
        while f != 0 && qh.facets[f].next != 0 {
            out.push(f);
            f = qh.facets[f].next;
        }
        out
    };
    if dist > qh.DISTround {
        // clearly flipped
        for f in for_all(qh) {
            qh.facets[f].toporient ^= true;
        }
        qh_setfacetplane(qh, coords, firstfacet)?;
    }
    for f in for_all(qh) {
        if f != firstfacet {
            qh_setfacetplane(qh, coords, f)?; // qh_joggle_restart if flipped
        }
    }
    for f in for_all(qh) {
        if qh.facets[f].flipped {
            qh.facets[f].flipped = false;
        }
        let dist = qh_distplane(qh, &interior, 0, f); // duplicates qh_setfacetplane
        if dist > qh.DISTround {
            // clearly flipped, due to axis-parallel facet or coplanar firstfacet
            for g in for_all(qh) {
                qh.facets[g].flipped = false;
                qh.facets[g].toporient ^= true;
                qh_orientoutside(qh, g); // force outside orientation for f.normal
            }
            break;
        }
    }
    for f in for_all(qh) {
        if !crate::poly_r::qh_checkflipped(qh, f, None, true)? {
            if qh.DELAUNAY && !qh.ATinfinity {
                qh_joggle_restart(qh, "initial Delaunay cocircular or cospherical")?;
                // QH6239 / QH6240 (poly2_r.c 2294-2301)
                return Err(crate::libqhull_r::qh_errexit(qh, crate::libqhull_r::QH_ERRINPUT));
            } else {
                qh_joggle_restart(qh, "initial simplex is flat")?;
                // QH6154 "Qhull precision error: Initial simplex is flat" (poly2_r.c 2302-2306)
                return Err(crate::libqhull_r::qh_errexit(qh, crate::libqhull_r::QH_ERRSINGULAR));
            }
        }
        let normal = qh.facets[f].normal.clone();
        for neighbor in qh.facets[f].neighbors.clone().expect("neighbors").elements() {
            let nn = qh.facets[neighbor].normal.clone();
            let angle = qh_getangle(qh, &normal, &nn);
            minimize_(&mut minangle, angle);
        }
    }
    if minangle < QH_MAXNARROW && !qh.NOnarrow {
        let diff = 1.0 + minangle;
        qh.NARROWhull = true;
        crate::global_r::qh_option(qh, "_narrow-hull", None, Some(diff));
        // minangle < qh_WARNnarrow && !qh->RERUN && qh->PRINTprecision: qh_printhelp_narrowhull (output only)
    }
    qh.zprocessed = qh.hull_dim + 1; // zzval_(Zprocessed)
    qh_checkpolygon(qh, qh.facet_list);
    qh_checkconvex(qh, coords, qh.facet_list, QH_DATAFAULT)?;
    Ok(())
}

/// `qh_nearvertex(qh, facet, point, bestdistp)` (poly2_r.c 2843-2881): the facet's vertex nearest the point (for a
/// tricoplanar facet, the vertices of the facets sharing its centrum) and its distance.
pub fn qh_nearvertex(qh: &mut QhT, coords: &[crate::libqhull_r::RealT], facet: FacetId, point: &[crate::libqhull_r::RealT]) -> (VertexId, crate::libqhull_r::RealT) {
    let mut bestdist = crate::libqhull_r::REAL_MAX;
    let mut bestvertex = 0;
    let mut dim = qh.hull_dim;
    if qh.DELAUNAY {
        dim -= 1;
    }
    let tricoplanar = qh.facets[facet].tricoplanar;
    let vertices = if tricoplanar {
        if !qh.VERTEXneighbors || qh.facets[facet].center.is_none() {
            panic!("qhull internal error (qh_nearvertex): qh.VERTEXneighbors and facet->center required for tricoplanar facets");
        }
        let t = qh.TEMPsize;
        let mut vs = Some(crate::qset_r::qh_settemp(&mut qh.qhmem, t));
        let apex = qh.facets[facet].vertices.as_ref().expect("vertices").e[0];
        let center = qh.facets[facet].center.clone().expect("center");
        for neighbor in qh.vertices[apex].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default() {
            if qh.facets[neighbor].center.as_ref().is_some_and(|c| std::rc::Rc::ptr_eq(c, &center)) {
                for vertex in qh.facets[neighbor].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
                    crate::qset_r::qh_setappend(&mut qh.qhmem, &mut vs, vertex);
                }
            }
        }
        vs.expect("vertices")
    } else {
        qh.facets[facet].vertices.clone().expect("vertices")
    };
    for vertex in vertices.elements() {
        let p = qh.vertices[vertex].point.expect("point");
        let dist = crate::geom2_r::qh_pointdist(&coords[p..], point, -dim);
        if dist < bestdist {
            bestdist = dist;
            bestvertex = vertex;
        }
    }
    if tricoplanar {
        let mut vs = Some(vertices);
        crate::qset_r::qh_settempfree(&mut qh.qhmem, &mut vs);
    }
    if bestvertex == 0 {
        panic!("qhull internal error (qh_nearvertex): did not find bestvertex for f{}", qh.facets[facet].id);
    }
    (bestvertex, bestdist.sqrt())
}

/// `qh_findfacet_all(qh, point, noupper, bestdist, isoutside, numpart)` (poly2_r.c 1761-1789): the facet of the list
/// farthest below the point, stopping at the first one the point is outside of; (facet, bestdist, isoutside,
/// numpart).
pub fn qh_findfacet_all(qh: &mut QhT, point: &[crate::libqhull_r::RealT], noupper: bool) -> (FacetId, crate::libqhull_r::RealT, bool, i32) {
    let mut bestfacet = 0;
    let mut bestdist = -crate::libqhull_r::REAL_MAX;
    let mut isoutside = false;
    let mut totpart = 0;
    let mut facet = qh.facet_list;
    while facet != 0 && qh.facets[facet].next != 0 {
        let next = qh.facets[facet].next;
        let f = &qh.facets[facet];
        if f.flipped || f.normal.is_empty() || f.visible || (noupper && f.upperdelaunay) {
            facet = next;
            continue;
        }
        totpart += 1;
        let dist = crate::geom_r::qh_distplane(qh, point, 0, facet);
        if dist > bestdist {
            bestdist = dist;
            bestfacet = facet;
            if dist > qh.MINoutside {
                isoutside = true;
                break;
            }
        }
        facet = next;
    }
    (bestfacet, bestdist, isoutside, totpart)
}

/// `qh_findbestlower(qh, upperfacet, point, bestdistp, numpart)` (poly2_r.c 1689-1739): the lower (not upperdelaunay)
/// neighbor of an upperdelaunay facet farthest below the point, else of its vertex nearest the point, else any facet.
pub fn qh_findbestlower(qh: &mut QhT, coords: &[crate::libqhull_r::RealT], upperfacet: FacetId, point: usize, numpart: &mut i32) -> (FacetId, crate::libqhull_r::RealT) {
    let mut bestfacet = 0;
    let mut bestdist = -crate::libqhull_r::REAL_MAX / 2.0; // avoid underflow
    for neighbor in qh.facets[upperfacet].neighbors.clone().map(|s| s.elements()).unwrap_or_default() {
        if qh.facets[neighbor].upperdelaunay || qh.facets[neighbor].flipped {
            continue;
        }
        *numpart += 1;
        let dist = crate::geom_r::qh_distplane(qh, coords, point, neighbor);
        if dist > bestdist {
            bestfacet = neighbor;
            bestdist = dist;
        }
    }
    if bestfacet == 0 {
        // rarely called, numpart does not count nearvertex computations
        let (vertex, _dist) = qh_nearvertex(qh, coords, upperfacet, &coords[point..]);
        qh_vertexneighbors(qh);
        for neighbor in qh.vertices[vertex].neighbors.clone().map(|s| s.elements()).unwrap_or_default() {
            if qh.facets[neighbor].upperdelaunay || qh.facets[neighbor].flipped {
                continue;
            }
            *numpart += 1;
            let dist = crate::geom_r::qh_distplane(qh, coords, point, neighbor);
            if dist > bestdist {
                bestfacet = neighbor;
                bestdist = dist;
            }
        }
    }
    if bestfacet == 0 {
        // rarely called
        let (f, d, _isoutside, np) = qh_findfacet_all(qh, &coords[point..], true);
        bestfacet = f;
        bestdist = d;
        *numpart = np;
    }
    (bestfacet, bestdist)
}

/// `qh_sharpnewfacets(qh)` (poly2_r.c): true if the new facets' normals are not all in one orthant.
pub fn qh_sharpnewfacets(qh: &QhT) -> bool {
    let dim = qh.hull_dim as usize;
    let mut issharp = false;
    let mut quadrant = vec![false; dim];
    let mut facet = qh.newfacet_list;
    while facet != 0 && qh.facets[facet].next != 0 {
        let normal = &qh.facets[facet].normal;
        if facet == qh.newfacet_list {
            for k in (0..dim).rev() {
                quadrant[k] = normal[k] > 0.0;
            }
        } else {
            for k in (0..dim).rev() {
                if quadrant[k] != (normal[k] > 0.0) {
                    issharp = true;
                    break;
                }
            }
        }
        if issharp {
            break;
        }
        facet = qh.facets[facet].next;
    }
    issharp
}

/// `qh_delridge(qh, ridge)` (poly2_r.c 1530-1536): frees a ridge (its vertex set; the ridge itself stays in the arena,
/// unreferenced).
pub fn qh_delridge(qh: &mut QhT, ridge: crate::libqhull_r::RidgeId) {
    if ridge == qh.traceridge {
        qh.traceridge = 0;
    }
    let mut vs = qh.ridges[ridge].vertices.take();
    crate::qset_r::qh_setfree(&mut qh.qhmem, &mut vs); // qh_memfree(qh, ridge, sizeof(ridgeT))
}

/// `qh_makenewfacets(qh, point)` (poly2_r.c): the cone of new facets from the point (a new vertex, the apex) to the
/// horizon of qh.visible_list (qh_makenew_nonsimplicial / qh_makenew_simplicial per visible facet); each visible
/// facet's f.replace and (unless qh.NEWtentative) its neighbors and ridges cleared. Returns the apex.
pub fn qh_makenewfacets(qh: &mut QhT, point: usize) -> VertexId {
    use crate::poly_r::{qh_appendvertex, qh_makenew_nonsimplicial, qh_makenew_simplicial};
    let mut newfacet = 0;
    let mut newfacet2 = 0;
    let mut numnew = 0;
    if qh.CHECKfrequently {
        crate::merge_r::qh_checkdelridge(qh);
    }
    qh.newfacet_list = qh.facet_tail;
    qh.newvertex_list = qh.vertex_tail;
    let apex = qh_newvertex(qh, Some(point));
    qh_appendvertex(qh, apex);
    qh.visit_id = qh.visit_id.wrapping_add(1);
    let mut visible = qh.visible_list;
    while visible != 0 && qh.facets[visible].visible {
        for neighbor in qh.facets[visible].neighbors.clone().map(|s| s.elements()).unwrap_or_default() {
            qh.facets[neighbor].seen = false;
        }
        if qh.facets[visible].ridges.is_some() {
            qh.facets[visible].visitid = qh.visit_id;
            newfacet2 = qh_makenew_nonsimplicial(qh, visible, apex, &mut numnew);
        }
        if qh.facets[visible].simplicial {
            newfacet = qh_makenew_simplicial(qh, visible, apex, &mut numnew);
        }
        if !qh.NEWtentative {
            if newfacet2 != 0 {
                // newfacet is null if all ridges defined
                newfacet = newfacet2;
            }
            if newfacet != 0 {
                qh.facets[visible].f = newfacet as u64; // f.replace
            } // else zinc_(Zinsidevisible)
            if let Some(r) = qh.facets[visible].ridges.as_mut() {
                r.e[0] = 0; // ridges and neighbors are no longer valid for visible facet
            }
            qh.facets[visible].neighbors.as_mut().expect("neighbors").e[0] = 0;
        }
        visible = qh.facets[visible].next;
    }
    if !qh.NEWtentative {
        qh.NEWfacets = true;
    }
    apex
}

/// `qh_addhash(newelem, hashtable, hashsize, hash)` (poly2_r.c 57-69): adds newelem at the first free slot from hash
/// (nop if it is there).
pub fn qh_addhash(newelem: usize, hashtable: &mut crate::qset_r::SetT, hashsize: i32, hash: i32) {
    let mut scan = hash as usize;
    loop {
        let elem = hashtable.e[scan];
        if elem == 0 || elem == newelem {
            if elem == 0 {
                hashtable.e[scan] = newelem;
            }
            return;
        }
        scan += 1;
        if scan >= hashsize as usize {
            scan = 0;
        }
    }
}

/// `qh_newhashtable(qh, newsize)` (poly2_r.c 2899-2918): qh.hash_table, zeroed, of an odd size at least
/// (newsize+1)*qh_HASHfactor not divisible by 3 or 5; returns the size.
pub fn qh_newhashtable(qh: &mut QhT, newsize: i32) -> i32 {
    let mut size = ((newsize + 1) * 2) | 0x1; // qh_HASHfactor 2, odd number
    loop {
        if newsize < 0 || size < 0 {
            panic!("qhull error (qh_newhashtable): negative request ({newsize}) or size ({size}).  Did int overflow due to high-D?");
        }
        if size % 3 != 0 && size % 5 != 0 {
            break;
        }
        size += 2; // loop terminates because there is an infinite number of primes
    }
    let mut table = crate::qset_r::qh_setnew(&mut qh.qhmem, size);
    crate::qset_r::qh_setzero(&mut table, 0, size);
    qh.hash_table = Some(table);
    size
}

/// `qh_WIDEdupridge` (user_r.h 970)
pub const QH_WIDEDUPRIDGE: f64 = 50.0;

/// `qh_matchdupridge(qh, atfacet, atskip, hashsize, hashcount)` (poly2_r.c 2575-2756): resolves the duplicate ridge of
/// atfacet opposite atskip: a first pass picks a good match (flipped facets, distances below qh_WIDEdupridge times
/// ONEmerge + DISTround) or the farthest-apart pair (qh_getdistance), and pairs it; a second pass marks the other
/// facets' ridges qh_MERGEridge. Returns the match's distance. (The scan follows qh.hash_table, whose order is
/// qh_gethash's: see there.)
pub fn qh_matchdupridge(qh: &mut QhT, coords: &[crate::libqhull_r::RealT], atfacet: FacetId, atskip: i32, hashsize: i32, hashcount: &mut i32) -> Result<crate::libqhull_r::RealT, crate::libqhull_r::QhRestart> {
    use crate::geom_r::{minimize_, qh_getdistance, qh_setfacetplane};
    use crate::libqhull_r::{QH_DUPLICATERIDGE, QH_MERGERIDGE, REAL_MAX};
    use crate::poly_r::{qh_gethash, qh_matchvertices};
    let mut isduplicate = false;
    let (mut maxmatch, mut maxmatch2, mut goodmatch, mut goodmatch2) = (0usize, 0usize, 0usize, 0usize);
    let (mut maxskip, mut maxskip2, mut goodskip, mut goodskip2) = (0i32, 0i32, 0i32, 0i32);
    let mut maxdist = -REAL_MAX;
    let mut maxdist2: f64 = 0.0;
    let mut gooddist: f64 = 0.0;
    let maxgood = QH_WIDEDUPRIDGE * (qh.ONEmerge + qh.DISTround);
    let av = qh.facets[atfacet].vertices.clone().expect("vertices");
    let hash = qh_gethash(hashsize, &av, qh.hull_dim, 1, av.e[atskip as usize]);
    let nb = |qh: &QhT, f: FacetId, k: i32| qh.facets[f].neighbors.as_ref().expect("neighbors").e[k as usize];
    let set_nb = |qh: &mut QhT, f: FacetId, k: i32, v: usize| qh.facets[f].neighbors.as_mut().expect("neighbors").e[k as usize] = v;
    for makematch in 0..2 {
        // makematch is false on the first pass and 1 on the second
        qh.visit_id = qh.visit_id.wrapping_add(1);
        let (mut newfacet, mut newskip) = (atfacet, atskip);
        let mut nextskip = 0;
        while newfacet != 0 {
            // zinc_(Zhashlookup);
            let mut nextfacet = 0; // exit when ismatch found
            qh.facets[newfacet].visitid = qh.visit_id;
            let mut scan = hash as usize;
            loop {
                let facet = qh.hash_table.as_ref().expect("hash_table").e[scan];
                if facet == 0 {
                    break;
                }
                let mut broke = false;
                if qh.facets[facet].dupridge && qh.facets[facet].visitid != qh.visit_id {
                    // zinc_(Zhashtests);
                    let nv = qh.facets[newfacet].vertices.clone().expect("vertices");
                    let fv = qh.facets[facet].vertices.clone().expect("vertices");
                    if let Some((skip, same)) = qh_matchvertices(1, &nv, newskip, &fv) {
                        if nv.e[newskip as usize] == fv.e[skip as usize] {
                            isduplicate = true;
                        }
                        let ismatch = same == (qh.facets[newfacet].toporient ^ qh.facets[facet].toporient);
                        if nb(qh, facet, skip) != QH_DUPLICATERIDGE {
                            if makematch == 0 {
                                panic!(
                                    "qhull topology error (qh_matchdupridge): missing qh_DUPLICATEridge at f{} skip {skip} for new f{} skip {newskip} hash {hash} ismatch {}.  Set by qh_matchneighbor",
                                    qh.facets[facet].id, qh.facets[newfacet].id, ismatch as i32
                                );
                            }
                        } else if !ismatch {
                            nextfacet = facet;
                            nextskip = skip;
                        } else if nb(qh, newfacet, newskip) == QH_DUPLICATERIDGE {
                            if makematch != 0 {
                                if qh.facets[newfacet].tricoplanar {
                                    set_nb(qh, facet, skip, newfacet);
                                    set_nb(qh, newfacet, newskip, facet);
                                    *hashcount -= 2; // removed two unmatched facets
                                } else if goodmatch != 0 && goodmatch2 != 0 {
                                    set_nb(qh, goodmatch2, goodskip2, QH_MERGERIDGE); // undo selection of goodmatch
                                    set_nb(qh, facet, skip, newfacet);
                                    set_nb(qh, newfacet, newskip, facet);
                                    *hashcount -= 2;
                                    goodmatch2 = 0;
                                } else {
                                    set_nb(qh, facet, skip, newfacet);
                                    set_nb(qh, newfacet, newskip, QH_MERGERIDGE); // resolved by qh_mark_dupridges
                                    *hashcount -= 2;
                                }
                            } else {
                                // !makematch
                                if qh.facets[facet].normal.is_empty() {
                                    qh_setfacetplane(qh, coords, facet)?; // qh_mergecycle will ignore 'mergehorizon' facets with normals
                                }
                                if qh.facets[newfacet].normal.is_empty() {
                                    qh_setfacetplane(qh, coords, newfacet)?;
                                }
                                let mut dupdist = qh_getdistance(qh, coords, facet, newfacet).0; // ignore low/high
                                let dupdist2 = qh_getdistance(qh, coords, newfacet, facet).0;
                                let (ff, nf) = (qh.facets[facet].flipped, qh.facets[newfacet].flipped);
                                if isduplicate {
                                    goodmatch = 0;
                                    minimize_(&mut dupdist, dupdist2);
                                    maxdist = dupdist;
                                    maxdist2 = REAL_MAX / 2.0;
                                    maxmatch = facet;
                                    maxskip = skip;
                                    maxmatch2 = newfacet;
                                    maxskip2 = newskip;
                                    broke = true; // force maxmatch
                                } else if ff && !nf && dupdist < maxgood {
                                    if goodmatch == 0 || !qh.facets[goodmatch].flipped || dupdist < gooddist {
                                        goodmatch = facet;
                                        goodskip = skip;
                                        goodmatch2 = newfacet;
                                        goodskip2 = newskip;
                                        gooddist = dupdist;
                                    }
                                } else if nf && !ff && dupdist2 < maxgood {
                                    if goodmatch == 0 || !qh.facets[goodmatch].flipped || dupdist2 < gooddist {
                                        goodmatch = newfacet;
                                        goodskip = newskip;
                                        goodmatch2 = facet;
                                        goodskip2 = skip;
                                        gooddist = dupdist2;
                                    }
                                } else if dupdist < maxgood && (!nf || ff) {
                                    // disallow not-flipped->flipped
                                    if goodmatch == 0 || (!qh.facets[goodmatch].flipped && dupdist < gooddist) {
                                        goodmatch = facet;
                                        goodskip = skip;
                                        goodmatch2 = newfacet;
                                        goodskip2 = newskip;
                                        gooddist = dupdist;
                                    }
                                } else if dupdist2 < maxgood && (!ff || nf) {
                                    if goodmatch == 0 || (!qh.facets[goodmatch].flipped && dupdist2 < gooddist) {
                                        goodmatch = newfacet;
                                        goodskip = newskip;
                                        goodmatch2 = facet;
                                        goodskip2 = skip;
                                        gooddist = dupdist2;
                                    }
                                } else if goodmatch == 0 {
                                    // otherwise match the furthest apart facets
                                    if !nf || ff {
                                        minimize_(&mut dupdist, dupdist2);
                                    }
                                    if dupdist > maxdist {
                                        maxdist2 = maxdist;
                                        maxdist = dupdist;
                                        maxmatch = facet;
                                        maxskip = skip;
                                        maxmatch2 = newfacet;
                                        maxskip2 = newskip;
                                    } else if dupdist > maxdist2 {
                                        maxdist2 = dupdist;
                                    }
                                }
                            }
                        }
                    }
                }
                if broke {
                    break;
                }
                scan += 1;
                if scan >= hashsize as usize {
                    scan = 0;
                }
            }
            if makematch != 0 && nb(qh, newfacet, newskip) == QH_DUPLICATERIDGE {
                panic!("qhull internal error (qh_matchdupridge): no MERGEridge match for dupridge new f{} skip {newskip} at hash {hash}..{scan}", qh.facets[newfacet].id);
            }
            newfacet = nextfacet;
            newskip = nextskip;
        }
        if makematch == 0 {
            if maxmatch == 0 && goodmatch == 0 {
                panic!("qhull internal error (qh_matchdupridge): no maximum or good match for dupridge new f{} skip {atskip} at hash {hash}", qh.facets[atfacet].id);
            }
            if goodmatch != 0 {
                set_nb(qh, goodmatch, goodskip, goodmatch2);
                set_nb(qh, goodmatch2, goodskip2, goodmatch);
                *hashcount -= 2; // removed two unmatched facets; zzinc_(Zflipridge / Zflipridge2)
            } else {
                set_nb(qh, maxmatch, maxskip, maxmatch2); // maxmatch!=NULL by QH6157
                set_nb(qh, maxmatch2, maxskip2, maxmatch);
                *hashcount -= 2; // zzinc_(Zmultiridge)
            }
        }
    }
    if goodmatch != 0 {
        return Ok(gooddist);
    }
    Ok(maxdist2)
}

/// `qh_delvertex(qh, vertex)` (poly2_r.c 1548-1561): unlinks vertex from qh.vertex_list and frees its neighbor set;
/// a deleted vertex not partitioned ends qhull (a panic).
pub fn qh_delvertex(qh: &mut QhT, vertex: VertexId) {
    if qh.vertices[vertex].deleted && !qh.vertices[vertex].partitioned && !qh.NOerrexit {
        panic!("qhull internal error (qh_delvertex): vertex v{} was deleted but it was not partitioned as a coplanar point", qh.vertices[vertex].id);
    }
    if vertex == qh.tracevertex {
        qh.tracevertex = 0;
    }
    crate::poly_r::qh_removevertex(qh, vertex);
    let mut nb = qh.vertices[vertex].neighbors.take();
    crate::qset_r::qh_setfree(&mut qh.qhmem, &mut nb); // qh_memfree(qh, vertex, sizeof(vertexT))
}

/// `qh_point_add(qh, set, point, elem)` (poly2_r.c 3113-3127): sets the element of set at point's id to elem (an
/// unknown point is skipped with a warning); an id past the set ends qhull (a panic).
pub fn qh_point_add(qh: &QhT, set: &mut crate::qset_r::SetT, point: Option<usize>, elem: usize) {
    let size = set.returnsize();
    let id = qh_pointid(qh, point);
    if id < 0 {
        // qhull internal warning QH7067 (printed only)
    } else if id >= size {
        panic!("qhull internal error (point_add): point p{id} is out of bounds({size})");
    } else {
        set.e[id as usize] = elem;
    }
}

/// `qh_pointfacet(qh)` (poly2_r.c 3156-3178): a temporary set indexed by point id of one facet per point (a vertex's
/// first facet, else the facet whose coplanar or outside set holds it), 0 for none.
pub fn qh_pointfacet(qh: &mut QhT) -> crate::qset_r::SetT {
    let numpoints = qh.num_points + crate::qset_r::qh_setsize(qh.other_points.as_ref());
    let mut facets = crate::qset_r::qh_settemp(&mut qh.qhmem, numpoints);
    crate::qset_r::qh_setzero(&mut facets, 0, numpoints);
    qh.vertex_visit += 1;
    let mut facet = qh.facet_list;
    while facet != 0 && qh.facets[facet].next != 0 {
        for vertex in qh.facets[facet].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
            if qh.vertices[vertex].visitid != qh.vertex_visit {
                qh.vertices[vertex].visitid = qh.vertex_visit;
                let point = qh.vertices[vertex].point;
                qh_point_add(qh, &mut facets, point, facet);
            }
        }
        for point in qh.facets[facet].coplanarset.as_ref().map(|s| s.elements()).unwrap_or_default() {
            qh_point_add(qh, &mut facets, Some(point - 1), facet);
        }
        for point in qh.facets[facet].outsideset.as_ref().map(|s| s.elements()).unwrap_or_default() {
            qh_point_add(qh, &mut facets, Some(point - 1), facet);
        }
        facet = qh.facets[facet].next;
    }
    facets
}

/// `qh_pointvertex(qh)` (poly2_r.c 3193-3204): a temporary set of the vertices indexed by point id, 0 for none.
pub fn qh_pointvertex(qh: &mut QhT) -> crate::qset_r::SetT {
    let numpoints = qh.num_points + crate::qset_r::qh_setsize(qh.other_points.as_ref());
    let mut vertices = crate::qset_r::qh_settemp(&mut qh.qhmem, numpoints);
    crate::qset_r::qh_setzero(&mut vertices, 0, numpoints);
    let mut vertex = qh.vertex_list;
    while vertex != 0 && qh.vertices[vertex].next != 0 {
        let point = qh.vertices[vertex].point;
        qh_point_add(qh, &mut vertices, point, vertex);
        vertex = qh.vertices[vertex].next;
    }
    vertices
}

/// `qh_nearcoplanar(qh)` (poly2_r.c 2793-2827): without 'Qc' and 'Qi', frees every coplanar set; with one of them,
/// drops the coplanar points on the other side of the hull's inner plane.
pub fn qh_nearcoplanar(qh: &mut QhT, coords: &[crate::libqhull_r::RealT]) {
    if !qh.KEEPcoplanar && !qh.KEEPinside {
        let mut facet = qh.facet_list;
        while facet != 0 && qh.facets[facet].next != 0 {
            if qh.facets[facet].coplanarset.is_some() {
                let mut cs = qh.facets[facet].coplanarset.take();
                crate::qset_r::qh_setfree(&mut qh.qhmem, &mut cs);
            }
            facet = qh.facets[facet].next;
        }
    } else if !qh.KEEPcoplanar || !qh.KEEPinside {
        let mut innerplane = 0.0;
        crate::geom2_r::qh_outerinner(qh, coords, 0, None, Some(&mut innerplane));
        if qh.JOGGLEmax < crate::libqhull_r::REAL_MAX / 2.0 {
            innerplane = (-qh.JOGGLEmax).mul_add((qh.hull_dim as crate::libqhull_r::RealT).sqrt(), innerplane); // contracted -=
        }
        let mut facet = qh.facet_list;
        while facet != 0 && qh.facets[facet].next != 0 {
            if let Some(points) = qh.facets[facet].coplanarset.as_ref().map(|s| s.elements()) {
                for (k, point) in points.into_iter().enumerate() {
                    let dist = crate::geom_r::qh_distplane(qh, coords, point - 1, facet);
                    let cs = qh.facets[facet].coplanarset.as_mut().expect("coplanarset");
                    if dist < innerplane {
                        if !qh.KEEPinside {
                            cs.e[k] = 0; // SETref_(point)= NULL
                        }
                    } else if !qh.KEEPcoplanar {
                        cs.e[k] = 0;
                    }
                }
                crate::qset_r::qh_setcompact(qh.facets[facet].coplanarset.as_mut());
            }
            facet = qh.facets[facet].next;
        }
    }
}

/// `qh_check_maxout(qh)` (poly2_r.c 198-331): after the hull is built, qh.min_vertex from the vertices' distances to
/// their neighbors (with qh.VERTEXneighbors and an option that reports it) and qh.max_outside from each point's best
/// facet by qh_findbesthorizon (and f.maxoutside without 'Qc'); then qh_nearcoplanar and qh.maxoutdone. Without 'Q12',
/// a wide qh.max_outside or qh.min_vertex ends qhull (a panic). Warnings and traces are printed only.
pub fn qh_check_maxout(qh: &mut QhT, coords: &[crate::libqhull_r::RealT]) -> Result<(), crate::libqhull_r::QhRestart> {
    use crate::geom2_r::{QH_WIDEMAXOUTSIDE, QH_WIDEMAXOUTSIDE2};
    use crate::geom_r::{fmax_, fmin_};
    let minvertex_base = fmin_(qh.min_vertex, -(qh.ONEmerge + qh.DISTround));
    let mut maxoutside = 0.0;
    let mut mindist = 0.0;
    let mut minvertex = qh.vertex_list;
    let (mut maxfacet, mut minfacet, mut maxpointfacet) = (qh.facet_list, qh.facet_list, qh.facet_list);
    let mut maxbestfacet: FacetId = 0;
    let mut maxpoint: Option<usize> = None;
    let mut numpart = 0;
    let mut notgood = 0;
    if qh.VERTEXneighbors
        && (qh.PRINTsummary
            || qh.KEEPinside
            || qh.KEEPcoplanar
            || qh.TRACElevel != 0
            || qh.PRINTstatistics
            || qh.VERIFYoutput
            || qh.CHECKfrequently
            || qh.PRINTout[0] == crate::libqhull_r::QH_PRINTSUMMARY
            || qh.PRINTout[0] == crate::libqhull_r::QH_PRINTNONE)
    {
        let mut vertices = Some(qh_pointvertex(qh));
        let mut vertex = qh.vertex_list;
        while vertex != 0 && qh.vertices[vertex].next != 0 {
            let point = qh.vertices[vertex].point.expect("vertex point");
            for neighbor in qh.vertices[vertex].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default() {
                let dist = crate::geom_r::qh_distplane(qh, coords, point, neighbor);
                if dist < mindist {
                    // Qhull precision warning QH7083 (printed only)
                    mindist = dist;
                    minvertex = vertex;
                    minfacet = neighbor;
                }
                // trace QH8093 (printed only)
            }
            vertex = qh.vertices[vertex].next;
        }
        qh.min_vertex = mindist;
        crate::qset_r::qh_settempfree(&mut qh.qhmem, &mut vertices);
    }
    let maxoutside_base = fmax_(qh.max_outside, qh.ONEmerge + qh.DISTround);
    let mut facets = Some(qh_pointfacet(qh));
    let size = facets.as_ref().expect("facets").returnsize();
    for facet_i in 0..size {
        let facet = facets.as_ref().expect("facets").e[facet_i as usize];
        if facet == 0 {
            continue;
        }
        let point = qh_point(qh, facet_i) - 1;
        if Some(point) == qh.GOODpointp {
            continue;
        }
        let mut dist = crate::geom_r::qh_distplane(qh, coords, point, facet);
        numpart += 1;
        let mut bestfacet = crate::geom_r::qh_findbesthorizon(qh, true, coords, point, facet, false, &mut dist, &mut numpart);
        if bestfacet != 0 && dist >= maxoutside {
            let notgoodcase = qh.ONLYgood && !qh.facets[bestfacet].good && {
                let mut facetlist = 0;
                bestfacet = crate::geom2_r::qh_findgooddist(qh, coords, point, bestfacet, &mut dist, &mut facetlist);
                !(bestfacet != 0 && dist > maxoutside)
            };
            if notgoodcase {
                notgood += 1;
            } else if dist / maxoutside_base > QH_WIDEMAXOUTSIDE && (qh.PRINTprecision || !qh.ALLOWwide) {
                // Qhull precision warning QH7087 / QH7088 (printed only)
                maxbestfacet = bestfacet;
            }
            maxoutside = dist;
            maxfacet = bestfacet;
            maxpoint = Some(point);
            maxpointfacet = facet;
        }
        // trace QH8094 (printed only)
    }
    crate::qset_r::qh_settempfree(&mut qh.qhmem, &mut facets);
    if !qh.APPROXhull && maxoutside > qh.DISTround {
        // initial value for f.maxoutside
        let mut facet = qh.facet_list;
        while facet != 0 && qh.facets[facet].next != 0 {
            if maxoutside < qh.facets[facet].maxoutside {
                if !qh.KEEPcoplanar {
                    maxoutside = qh.facets[facet].maxoutside;
                } else if maxoutside + qh.DISTround < qh.facets[facet].maxoutside {
                    // Qhull precision warning QH7082 (printed only)
                }
            }
            facet = qh.facets[facet].next;
        }
    }
    qh.max_outside = maxoutside;
    qh_nearcoplanar(qh, coords);
    qh.maxoutdone = true;
    let _ = (minvertex, maxfacet, minfacet, maxpointfacet, maxpoint, notgood, maxbestfacet); // trace 1 only
    // QH6297 / QH6298 / QH6354 / QH6380: qh_errexit(qh, qh_ERRwide, ..) (poly2_r.c 309-330), the error value (R1050)
    if !qh.ALLOWwide {
        if maxoutside / maxoutside_base > QH_WIDEMAXOUTSIDE {
            return Err(crate::libqhull_r::qh_errexit(qh, crate::libqhull_r::QH_ERRWIDE));
        } else if !qh.APPROXhull && maxoutside_base > (qh.ONEmerge * QH_WIDEMAXOUTSIDE2) {
            if maxoutside > (qh.ONEmerge * QH_WIDEMAXOUTSIDE2) {
                // wide facets may have been deleted
                return Err(crate::libqhull_r::qh_errexit(qh, crate::libqhull_r::QH_ERRWIDE));
            }
        } else if qh.min_vertex / minvertex_base > QH_WIDEMAXOUTSIDE {
            return Err(crate::libqhull_r::qh_errexit(qh, crate::libqhull_r::QH_ERRWIDE));
        } else if minvertex_base < -(qh.ONEmerge * QH_WIDEMAXOUTSIDE2) && qh.min_vertex < -(qh.ONEmerge * QH_WIDEMAXOUTSIDE2) {
            // wide facets may have been deleted
            let _ = (minvertex, minfacet, mindist);
            return Err(crate::libqhull_r::qh_errexit(qh, crate::libqhull_r::QH_ERRWIDE));
        }
    }
    Ok(())
}

/// `qh_addfacetvertex(qh, facet, newvertex)` (poly2_r.c 33-49): inserts newvertex into facet's vertices (sorted by
/// decreasing id) unless it is there; true if added.
pub fn qh_addfacetvertex(qh: &mut QhT, facet: FacetId, newvertex: VertexId) -> bool {
    let mut isnew = true;
    let vertices = qh.facets[facet].vertices.as_ref().map(|s| s.elements()).unwrap_or_default();
    let mut vertex_i = vertices.len();
    for (k, &vertex) in vertices.iter().enumerate() {
        if qh.vertices[vertex].id < qh.vertices[newvertex].id {
            vertex_i = k;
            break;
        } else if qh.vertices[vertex].id == qh.vertices[newvertex].id {
            vertex_i = k;
            isnew = false;
            break;
        }
    }
    if isnew {
        let mut vs = qh.facets[facet].vertices.take();
        crate::qset_r::qh_setaddnth(&mut qh.qhmem, &mut vs, vertex_i as i32, newvertex);
        qh.facets[facet].vertices = vs;
    }
    isnew
}

/// `qh_vertexintersect(qh, vertexsetA, vertexsetB)` (poly2_r.c): *vertexsetA (a temporary set on top of the stack)
/// becomes its intersection with vertexsetB, pushed as a temporary set.
pub fn qh_vertexintersect(qh: &mut QhT, vertexset_a: &mut Option<crate::qset_r::SetT>, vertexset_b: &crate::qset_r::SetT) {
    let intersection = qh_vertexintersect_new(qh, vertexset_a.as_ref().expect("vertexsetA"), vertexset_b);
    crate::qset_r::qh_settempfree(&mut qh.qhmem, vertexset_a);
    crate::qset_r::qh_settemppush(&mut qh.qhmem, Some(&intersection));
    *vertexset_a = Some(intersection);
}

/// `qh_clearcenters(qh, type)` (poly2_r.c 1449-1470): drops every facet's center (a tricoplanar facet's is its
/// owner's) when switching qh.CENTERtype to type.
pub fn qh_clearcenters(qh: &mut QhT, ctype: i32) {
    if qh.CENTERtype != ctype {
        let mut facet = qh.facet_list;
        while facet != 0 && qh.facets[facet].next != 0 {
            qh.facets[facet].center = None; // owned by the ->keepcentrum facet, or qh_memfree
            facet = qh.facets[facet].next;
        }
        qh.CENTERtype = ctype;
    }
}

/// `qh_update_vertexneighbors(qh)` (poly_r.c 1279-1340): with qh.VERTEXneighbors, drops the visible facets from the
/// neighbors of qh.newvertex_list, adds the new facets to their vertices' neighbors (qh_setunique for facets older
/// than qh.first_newfacet), and deletes the vertices of visible facets left without other neighbors; without it,
/// deletes the old vertices of the visible facets.
pub fn qh_update_vertexneighbors(qh: &mut QhT) {
    if qh.VERTEXneighbors {
        let mut vertex = qh.newvertex_list;
        while vertex != 0 && qh.vertices[vertex].next != 0 {
            let nbs = qh.vertices[vertex].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default();
            let mut neighborcount = 0;
            for (k, &neighbor) in nbs.iter().enumerate() {
                if qh.facets[neighbor].visible {
                    neighborcount += 1;
                    qh.vertices[vertex].neighbors.as_mut().expect("neighbors").e[k] = 0;
                }
            }
            if neighborcount > 0 {
                crate::qset_r::qh_setcompact(qh.vertices[vertex].neighbors.as_mut());
            }
            vertex = qh.vertices[vertex].next;
        }
        let mut newfacet = qh.newfacet_list;
        while newfacet != 0 && qh.facets[newfacet].next != 0 {
            let fresh = qh.first_newfacet != 0 && qh.facets[newfacet].id >= qh.first_newfacet;
            for v in qh.facets[newfacet].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
                let mut nb = qh.vertices[v].neighbors.take();
                if fresh {
                    crate::qset_r::qh_setappend(&mut qh.qhmem, &mut nb, newfacet);
                } else {
                    crate::qset_r::qh_setunique(&mut qh.qhmem, &mut nb, newfacet);
                }
                qh.vertices[v].neighbors = nb;
            }
            newfacet = qh.facets[newfacet].next;
        }
        let mut visible = qh.visible_list;
        while visible != 0 && qh.facets[visible].visible {
            for v in qh.facets[visible].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
                if !qh.vertices[v].newfacet && !qh.vertices[v].deleted {
                    let anynot = qh.vertices[v].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default().into_iter().any(|n| !qh.facets[n].visible);
                    if anynot {
                        crate::qset_r::qh_setdel(qh.vertices[v].neighbors.as_mut(), visible);
                    } else {
                        qh.vertices[v].deleted = true;
                        crate::qset_r::qh_setappend(&mut qh.qhmem, &mut qh.del_vertices, v);
                    }
                }
            }
            visible = qh.facets[visible].next;
        }
    } else {
        let mut visible = qh.visible_list;
        while visible != 0 && qh.facets[visible].visible {
            for v in qh.facets[visible].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
                if !qh.vertices[v].newfacet && !qh.vertices[v].deleted {
                    qh.vertices[v].deleted = true;
                    crate::qset_r::qh_setappend(&mut qh.qhmem, &mut qh.del_vertices, v);
                }
            }
            visible = qh.facets[visible].next;
        }
    }
}

/// `qh_triangulate_link(qh, oldfacetA, facetA, oldfacetB, facetB)` (poly2_r.c 3745-3772): links facetA and facetB in
/// place of the null or mirrored facets they bordered, appending MRGmirror if they already were neighbors.
pub fn qh_triangulate_link(qh: &mut QhT, oldfacet_a: FacetId, facet_a: FacetId, oldfacet_b: FacetId, facet_b: FacetId) {
    use crate::qset_r::qh_setin;
    let mut errmirror = false;
    if qh_setin(qh.facets[facet_a].neighbors.as_ref(), facet_b) != 0 {
        if qh_setin(qh.facets[facet_b].neighbors.as_ref(), facet_a) == 0 {
            errmirror = true;
        } else if !qh.facets[facet_a].redundant
            || !qh.facets[facet_b].redundant
            || !crate::merge_r::qh_hasmerge(qh, qh.degen_mergeset.as_ref(), crate::merge_r::MRGMIRROR, facet_a, facet_b)
        {
            crate::merge_r::qh_appendmergeset(qh, facet_a, facet_b, crate::merge_r::MRGMIRROR, 0.0, 1.0);
        }
    } else if qh_setin(qh.facets[facet_b].neighbors.as_ref(), facet_a) != 0 {
        errmirror = true;
    }
    if errmirror {
        panic!(
            "qhull internal error (qh_triangulate_link): neighbors f{} and f{} do not match for null facet or mirrored facets f{} and f{}",
            qh.facets[facet_a].id,
            qh.facets[facet_b].id,
            qh.facets[oldfacet_a].id,
            qh.facets[oldfacet_b].id
        );
    }
    crate::qset_r::qh_setreplace(qh.facets[facet_b].neighbors.as_mut().expect("neighbors"), oldfacet_b, facet_a);
    crate::qset_r::qh_setreplace(qh.facets[facet_a].neighbors.as_mut().expect("neighbors"), oldfacet_a, facet_b);
}

/// `qh_triangulate_mirror(qh, facetA, facetB)` (poly2_r.c 3781-3800): deletes two mirrored facets, linking their
/// neighbors pairwise.
pub fn qh_triangulate_mirror(qh: &mut QhT, facet_a: FacetId, facet_b: FacetId) {
    let nbs = qh.facets[facet_a].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default();
    for (neighbor_i, &neighbor) in nbs.iter().enumerate() {
        let neighbor_b = qh.facets[facet_b].neighbors.as_ref().expect("neighbors").e[neighbor_i];
        if neighbor == facet_b && neighbor_b == facet_a {
            continue; // occurs twice
        } else if qh.facets[neighbor].redundant
            && qh.facets[neighbor_b].redundant
            && crate::merge_r::qh_hasmerge(qh, qh.degen_mergeset.as_ref(), crate::merge_r::MRGMIRROR, neighbor, neighbor_b)
        {
            continue; // also mirrored facets (D5+)
        }
        if qh.facets[neighbor].visible && qh.facets[neighbor_b].visible {
            continue; // previously deleted as mirrored facets
        }
        qh_triangulate_link(qh, facet_a, neighbor, facet_b, neighbor_b);
    }
    crate::merge_r::qh_willdelete(qh, facet_a, 0);
    crate::merge_r::qh_willdelete(qh, facet_b, 0);
}

/// `qh_triangulate_null(qh, facetA)` (poly2_r.c 3816-3824): deletes a null facet (two equal vertices), linking its
/// first two neighbors.
pub fn qh_triangulate_null(qh: &mut QhT, facet_a: FacetId) {
    let (neighbor, otherfacet) = {
        let n = qh.facets[facet_a].neighbors.as_ref().expect("neighbors");
        (n.e[0], n.e[1])
    };
    qh_triangulate_link(qh, facet_a, neighbor, facet_a, otherfacet);
    crate::merge_r::qh_willdelete(qh, facet_a, 0);
}

/// `qh_triangulate_facet(qh, facetA, first_vertex)` (poly2_r.c 3671-3735): replaces a non-simplicial facet by a fan
/// of tricoplanar simplicial facets from its first vertex (qh_makenew_nonsimplicial), sharing its hyperplane (copies
/// with 'Q11'), matched to one another (qh_matchnewfacets); *first_vertex is the first triangulated vertex list.
pub fn qh_triangulate_facet(qh: &mut QhT, coords: &[crate::libqhull_r::RealT], facet_a: FacetId, first_vertex: &mut VertexId) -> Result<(), crate::libqhull_r::QhRestart> {
    let mut numnew = 0;
    qh.first_newfacet = qh.facet_id;
    for neighbor in qh.facets[facet_a].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default() {
        qh.facets[neighbor].seen = false;
        qh.facets[neighbor].coplanarhorizon = false;
    }
    if qh.CENTERtype == crate::libqhull_r::QH_ASVORONOI
        && qh.facets[facet_a].center.is_none()
        && crate::geom_r::fabs_(qh.facets[facet_a].normal[qh.hull_dim as usize - 1]) >= qh.ANGLEround * crate::geom_r::QH_ZERODELAUNAY
    {
        // matches upperdelaunay in qh_setfacetplane()
        let vs = qh.facets[facet_a].vertices.clone().expect("vertices");
        let c = crate::geom2_r::qh_facetcenter(qh, coords, &vs)?;
        qh.facets[facet_a].center = Some(std::rc::Rc::new(c));
    }
    qh.visible_list = qh.facet_tail;
    qh.newfacet_list = qh.facet_tail;
    qh.facets[facet_a].visitid = qh.visit_id;
    let apex = qh.facets[facet_a].vertices.as_ref().expect("vertices").e[0];
    crate::poly_r::qh_makenew_nonsimplicial(qh, facet_a, apex, &mut numnew);
    crate::merge_r::qh_willdelete(qh, facet_a, 0);
    let mut newfacet = qh.newfacet_list;
    while newfacet != 0 && qh.facets[newfacet].next != 0 {
        let (upper, good, offset, maxoutside) = {
            let a = &qh.facets[facet_a];
            (a.upperdelaunay, a.good, a.offset, a.maxoutside)
        };
        {
            let nf = &mut qh.facets[newfacet];
            nf.tricoplanar = true;
            nf.f = facet_a as u64; // f.trivisible
            nf.degenerate = false;
            nf.upperdelaunay = upper;
            nf.good = good;
        }
        if qh.TRInormals {
            // 'Q11' triangulate duplicates ->normal and ->center
            qh.facets[newfacet].keepcentrum = true;
            if !qh.facets[facet_a].normal.is_empty() {
                qh.facets[newfacet].normal = qh.facets[facet_a].normal.clone();
            }
            if qh.CENTERtype == crate::libqhull_r::QH_ASCENTRUM {
                let c = crate::geom_r::qh_getcentrum(qh, coords, newfacet);
                qh.facets[newfacet].center = Some(std::rc::Rc::new(c));
            } else if qh.CENTERtype == crate::libqhull_r::QH_ASVORONOI && qh.facets[facet_a].center.is_some() {
                let c = qh.facets[facet_a].center.as_ref().expect("center").to_vec();
                qh.facets[newfacet].center = Some(std::rc::Rc::new(c));
            }
        } else {
            // one facet will have keepcentrum=True at end of qh_triangulate
            qh.facets[newfacet].keepcentrum = false;
            qh.facets[newfacet].normal = qh.facets[facet_a].normal.clone(); // shares facetA->normal in C
            qh.facets[newfacet].center = qh.facets[facet_a].center.clone();
        }
        qh.facets[newfacet].offset = offset;
        qh.facets[newfacet].maxoutside = maxoutside; // qh_MAXoutside
        newfacet = qh.facets[newfacet].next;
    }
    crate::poly_r::qh_matchnewfacets(qh, coords)?; // ignore returned value, maxdupdist
    if *first_vertex == 0 {
        *first_vertex = qh.newvertex_list;
    }
    qh.newvertex_list = 0;
    qh.visible_list = 0;
    // only update v.neighbors for qh.newfacet_list.  qh.visible_list and qh.newvertex_list are NULL
    qh_update_vertexneighbors(qh);
    qh_resetlists(qh, false, false);
    Ok(())
}

/// `qh_triangulate(qh)` (poly2_r.c 3482-3660): 'Qt': triangulates every non-simplicial facet into tricoplanar facets
/// (qh_triangulate_facet), deletes null and mirrored facets, marks degenerate tricoplanar facets, makes one
/// tricoplanar facet of each original the owner of its hyperplane and point sets (f.keepcentrum) and deletes the
/// originals. Once (qh.hasTriangulation), not in 2-d.
pub fn qh_triangulate(qh: &mut QhT, coords: &[crate::libqhull_r::RealT]) -> Result<(), crate::libqhull_r::QhRestart> {
    let mut triangulated_facet_list: FacetId = 0;
    let mut triangulated_vertex_list: VertexId = 0;
    let onlygood = qh.ONLYgood;
    if qh.hasTriangulation || qh.hull_dim == 2 {
        return Ok(());
    }
    if qh.VORONOI {
        // otherwise lose Voronoi centers [could rebuild vertex set from tricoplanar]
        qh_clearcenters(qh, crate::libqhull_r::QH_ASVORONOI);
        qh_vertexneighbors(qh);
    }
    qh.ONLYgood = false; // for makenew_nonsimplicial
    qh.visit_id += 1;
    crate::merge_r::qh_initmergesets(qh);
    qh.newvertex_list = qh.vertex_tail;
    let mut facet = qh.facet_list;
    while facet != 0 && qh.facets[facet].next != 0 {
        // non-simplicial facets moved to end
        let nextfacet = qh.facets[facet].next;
        if qh.facets[facet].visible || qh.facets[facet].simplicial {
            facet = nextfacet;
            continue;
        }
        if triangulated_facet_list == 0 {
            triangulated_facet_list = facet; // will be first triangulated facet
        }
        qh_triangulate_facet(qh, coords, facet, &mut triangulated_vertex_list)?; // qh_resetlists !
        facet = nextfacet;
    }
    // qh_checkpolygon invalid due to f.visible without qh.visible_list
    let mut facet = triangulated_facet_list;
    while facet != 0 && qh.facets[facet].next != 0 {
        let nextfacet = qh.facets[facet].next;
        if qh.facets[facet].visible {
            facet = nextfacet;
            continue;
        }
        if qh.facets[facet].ridges.is_some() {
            if crate::qset_r::qh_setsize(qh.facets[facet].ridges.as_ref()) > 0 {
                panic!("qhull internal error (qh_triangulate): ridges still defined for f{}", qh.facets[facet].id);
            }
            let mut r = qh.facets[facet].ridges.take();
            crate::qset_r::qh_setfree(&mut qh.qhmem, &mut r);
        }
        let vs = qh.facets[facet].vertices.as_ref().expect("vertices");
        if vs.e[0] == vs.e[1] {
            qh_triangulate_null(qh, facet); // will delete facet
        }
        facet = nextfacet;
    }
    qh.visible_list = qh.facet_tail;
    loop {
        let merge = crate::qset_r::qh_setdellast(qh.degen_mergeset.as_mut());
        if merge == 0 {
            break;
        }
        let (facet1, facet2, mergetype) = (qh.merges[merge].facet1, qh.merges[merge].facet2, qh.merges[merge].mergetype);
        if mergetype == crate::merge_r::MRGMIRROR {
            qh_triangulate_mirror(qh, facet1, facet2); // will delete both facets
        }
    }
    crate::merge_r::qh_freemergesets(qh);
    qh.newvertex_list = triangulated_vertex_list; // all vertices of triangulated facets
    qh.visible_list = 0;
    qh_update_vertexneighbors(qh);
    qh_resetlists(qh, false, false);
    let triowner = |qh: &QhT, f: FacetId| if qh.facets[f].tricoplanar { qh.facets[f].f as usize } else { f };
    let mut facet = triangulated_facet_list;
    while facet != 0 && qh.facets[facet].next != 0 {
        if qh.facets[facet].tricoplanar && !qh.facets[facet].visible {
            let mut orig_neighbor = 0;
            for (neighbor_i, neighbor) in qh.facets[facet].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default().into_iter().enumerate() {
                if neighbor_i == 0 {
                    orig_neighbor = triowner(qh, neighbor);
                } else if orig_neighbor == triowner(qh, neighbor) {
                    qh.facets[facet].degenerate = true;
                    break;
                }
            }
        }
        facet = qh.facets[facet].next;
    }
    let mut owner: FacetId = 0;
    let mut visible: FacetId = 0;
    let mut facet = triangulated_facet_list;
    while facet != 0 && qh.facets[facet].next != 0 {
        // deleting facets, triangulated_facet_list is no longer valid
        let mut nextfacet = qh.facets[facet].next;
        if qh.facets[facet].visible {
            if qh.facets[facet].tricoplanar {
                // a null or mirrored facet
                crate::poly_r::qh_delfacet(qh, facet);
                qh.num_visible -= 1;
            } else {
                // a non-simplicial facet followed by its tricoplanars
                if visible != 0 && owner == 0 {
                    crate::poly_r::qh_delfacet(qh, visible);
                    qh.num_visible -= 1;
                }
                visible = facet;
                owner = 0;
            }
        } else if qh.facets[facet].tricoplanar {
            if qh.facets[facet].f as usize != visible || visible == 0 {
                panic!(
                    "qhull internal error (qh_triangulate): tricoplanar facet f{} not owned by its visible, non-simplicial facet f{}",
                    qh.facets[facet].id,
                    if visible == 0 { -1 } else { qh.facets[visible].id as i64 }
                );
            }
            if owner != 0 {
                qh.facets[facet].f = owner as u64; // f.triowner
            } else if !qh.facets[facet].degenerate {
                owner = facet;
                nextfacet = qh.facets[visible].next; // rescan tricoplanar facets with owner, visible!=0 by QH6162
                qh.facets[facet].keepcentrum = true; // one facet owns ->normal, etc.
                let cs = qh.facets[visible].coplanarset.take();
                let os = qh.facets[visible].outsideset.take();
                qh.facets[facet].coplanarset = cs;
                qh.facets[facet].outsideset = os;
                if !qh.TRInormals {
                    // center and normal copied to tricoplanar facets
                    qh.facets[visible].center = None;
                    qh.facets[visible].normal = Vec::new();
                }
                crate::poly_r::qh_delfacet(qh, visible);
                qh.num_visible -= 1;
            }
        }
        qh.facets[facet].degenerate = false; // reset f.degenerate set by qh_triangulate
        facet = nextfacet;
    }
    if visible != 0 && owner == 0 {
        crate::poly_r::qh_delfacet(qh, visible);
        qh.num_visible -= 1;
    }
    qh.ONLYgood = onlygood; // restore value
    if qh.CHECKfrequently {
        let fl = qh.facet_list;
        qh_checkpolygon(qh, fl);
    }
    qh.hasTriangulation = true;
    Ok(())
}

/// `qh_replacefacetvertex(qh, facet, oldvertex, newvertex)` (poly2_r.c): in a simplicial facet, replaces oldvertex by
/// newvertex keeping the vertices sorted, moves the opposite neighbor with it and flips f.toporient for an odd shift.
pub fn qh_replacefacetvertex(qh: &mut QhT, facet: FacetId, oldvertex: VertexId, newvertex: VertexId) {
    if !qh.facets[facet].simplicial {
        panic!("qhull internal error (qh_replacefacetvertex): f{} is not simplicial", qh.facets[facet].id);
    }
    let (mut old_i, mut new_i) = (-1i32, -1i32);
    let vs = qh.facets[facet].vertices.as_ref().map(|s| s.elements()).unwrap_or_default();
    let vertex_n = vs.len() as i32;
    let newid = qh.vertices[newvertex].id;
    for (vertex_i, &vertex) in vs.iter().enumerate() {
        let id = qh.vertices[vertex].id;
        if new_i == -1 && id < newid {
            new_i = vertex_i as i32;
        } else if id == newid {
            panic!("qhull internal error (qh_replacefacetvertex): f{} already contains new v{}", qh.facets[facet].id, newid);
        }
        if id == qh.vertices[oldvertex].id {
            old_i = vertex_i as i32;
        }
    }
    if old_i == -1 {
        panic!("qhull internal error (qh_replacefacetvertex): f{} does not contain old v{}", qh.facets[facet].id, qh.vertices[oldvertex].id);
    }
    if new_i == -1 {
        new_i = vertex_n;
    }
    if old_i < new_i {
        new_i -= 1;
    }
    if (old_i & 0x1) != (new_i & 0x1) {
        qh.facets[facet].toporient ^= true;
    }
    crate::qset_r::qh_setdelnthsorted(qh.facets[facet].vertices.as_mut().expect("vertices"), old_i);
    let mut v = qh.facets[facet].vertices.take();
    crate::qset_r::qh_setaddnth(&mut qh.qhmem, &mut v, new_i, newvertex);
    qh.facets[facet].vertices = v;
    let neighbor = qh.facets[facet].neighbors.as_ref().expect("neighbors").e[old_i as usize];
    crate::qset_r::qh_setdelnthsorted(qh.facets[facet].neighbors.as_mut().expect("neighbors"), old_i);
    let mut n = qh.facets[facet].neighbors.take();
    crate::qset_r::qh_setaddnth(&mut qh.qhmem, &mut n, new_i, neighbor);
    qh.facets[facet].neighbors = n;
}

/// `qh_isvertex(point, vertices)` (poly2_r.c): the vertex of point in vertices, 0 if none.
pub fn qh_isvertex(qh: &QhT, point: Option<usize>, vertices: Option<&crate::qset_r::SetT>) -> VertexId {
    vertices.map(|s| s.elements()).unwrap_or_default().into_iter().find(|&v| qh.vertices[v].point == point).unwrap_or(0)
}

/// `qh_findgood(qh, facetlist, goodhorizon)` (poly2_r.c 1825-1898): marks the good facets of facetlist for 'QVn' (no
/// merging), 'QGn' and 'Pd' / 'PD' (keeping the closest facet, qh.GOODclosest, when none is within the thresholds);
/// the number of good facets (goodhorizon for 'QVn' without one).
pub fn qh_findgood(qh: &mut QhT, coords: &[crate::libqhull_r::RealT], facetlist: FacetId, goodhorizon: i32) -> i32 {
    let mut numgood = 0;
    let mut bestfacet = 0;
    let mut bestangle = crate::libqhull_r::REAL_MAX;
    let list = |qh: &QhT| {
        let mut v = Vec::new();
        let mut f = facetlist;
        while f != 0 && qh.facets[f].next != 0 {
            v.push(f);
            f = qh.facets[f].next;
        }
        v
    };
    for f in list(qh) {
        if qh.facets[f].good {
            numgood += 1;
        }
    }
    if qh.GOODvertex > 0 && !qh.MERGING {
        for f in list(qh) {
            if qh.facets[f].good && qh_isvertex(qh, qh.GOODvertexp, qh.facets[f].vertices.as_ref()) == 0 {
                qh.facets[f].good = false;
                numgood -= 1;
            }
        }
    }
    if qh.GOODpoint != 0 && numgood != 0 {
        for f in list(qh) {
            if qh.facets[f].good && !qh.facets[f].normal.is_empty() {
                let dist = crate::geom_r::qh_distplane(qh, coords, qh.GOODpointp.expect("GOODpointp"), f);
                if (qh.GOODpoint > 0) ^ (dist > 0.0) {
                    qh.facets[f].good = false;
                    numgood -= 1;
                }
            }
        }
    }
    if qh.GOODthreshold && (numgood != 0 || goodhorizon != 0 || qh.GOODclosest != 0) {
        for f in list(qh) {
            if qh.facets[f].good && !qh.facets[f].normal.is_empty() {
                let mut angle = 0.0;
                if !crate::geom2_r::qh_inthresholds(qh, &qh.facets[f].normal, Some(&mut angle)) {
                    qh.facets[f].good = false;
                    numgood -= 1;
                    if angle < bestangle {
                        bestangle = angle;
                        bestfacet = f;
                    }
                }
            }
        }
        if numgood == 0 && (goodhorizon == 0 || qh.GOODclosest != 0) {
            if qh.GOODclosest != 0 {
                if qh.facets[qh.GOODclosest].visible {
                    qh.GOODclosest = 0;
                } else {
                    let mut angle = 0.0;
                    crate::geom2_r::qh_inthresholds(qh, &qh.facets[qh.GOODclosest].normal, Some(&mut angle));
                    if angle < bestangle {
                        bestfacet = qh.GOODclosest;
                    }
                }
            }
            if bestfacet != 0 && bestfacet != qh.GOODclosest {
                // numgood == 0
                if qh.GOODclosest != 0 {
                    let gc = qh.GOODclosest;
                    qh.facets[gc].good = false;
                }
                qh.GOODclosest = bestfacet;
                qh.facets[bestfacet].good = true;
                numgood += 1;
                return numgood;
            }
        } else if qh.GOODclosest != 0 {
            // numgood > 0
            let gc = qh.GOODclosest;
            qh.facets[gc].good = false;
            qh.GOODclosest = 0;
        }
    }
    if numgood == 0 && qh.GOODvertex > 0 && !qh.MERGING {
        return goodhorizon;
    }
    numgood
}

/// `qh_outcoplanar(qh)` (poly2_r.c 3060-3076): for a narrow hull, moves every outside point to a coplanar set
/// ('Qc' or near-inside) or drops it.
pub fn qh_outcoplanar(qh: &mut QhT, coords: &[crate::libqhull_r::RealT]) -> Result<(), crate::libqhull_r::QhRestart> {
    let mut facet = qh.facet_list;
    while facet != 0 && qh.facets[facet].next != 0 {
        for point in qh.facets[facet].outsideset.as_ref().map(|s| s.elements()).unwrap_or_default() {
            qh.num_outside -= 1;
            if qh.KEEPcoplanar || qh.KEEPnearinside {
                let mut dist = crate::geom_r::qh_distplane(qh, coords, point - 1, facet);
                let allnew = qh.findbestnew;
                crate::libqhull_r::qh_partitioncoplanar(qh, coords, point - 1, facet, Some(&mut dist), allnew)?;
            }
        }
        let mut os = qh.facets[facet].outsideset.take();
        crate::qset_r::qh_setfree(&mut qh.qhmem, &mut os);
        facet = qh.facets[facet].next;
    }
    Ok(())
}

/// `qh_PRINTgeom` (libqhull_r.h 154): 'G' output.
pub const QH_PRINTGEOM: i32 = 7;

/// `qh_initbuild(qh)` (poly2_r.c 2271-2366): the start of a build: counters reset, the 'QGn' / 'QVn' points,
/// qh_maxmin (and 'Qbb' scaling), qh_detroundoff, the Delaunay threshold, the facet and vertex lists, the initial
/// simplex (qh_initialvertices, qh_initialhull), qh_partitionall, qh.facet_next and its furthest facet, the premerge
/// radius, and for 'Qg' the good facets (a 'QVn' point added first without merging). Errors in the 'QGn' / 'QVn' / 'Qg'
/// options end qhull (a panic). The statistics and option reports are printed only.
pub fn qh_initbuild(qh: &mut QhT, coords: &mut [crate::libqhull_r::RealT]) -> Result<(), crate::libqhull_r::QhRestart> {
    use crate::libqhull_r::{QH_IDUNKNOWN, REAL_MAX};
    qh.furthest_id = QH_IDUNKNOWN;
    qh.lastreport = 0; // lastfacets, lastmerges, lastplanes, lastdist: tracing only
    qh.facet_id = 0;
    qh.vertex_id = 0;
    qh.ridge_id = 0;
    qh.visit_id = 0;
    qh.vertex_visit = 0;
    qh.maxoutdone = false;
    let handle_to_offset = |h: usize| if h == 0 { None } else { Some(h - 1) };
    if qh.GOODpoint > 0 {
        qh.GOODpointp = handle_to_offset(qh_point(qh, qh.GOODpoint - 1));
    } else if qh.GOODpoint < 0 {
        qh.GOODpointp = handle_to_offset(qh_point(qh, -qh.GOODpoint - 1));
    }
    if qh.GOODvertex > 0 {
        qh.GOODvertexp = handle_to_offset(qh_point(qh, qh.GOODvertex - 1));
    } else if qh.GOODvertex < 0 {
        qh.GOODvertexp = handle_to_offset(qh_point(qh, -qh.GOODvertex - 1));
    }
    let last = handle_to_offset(qh_point(qh, qh.num_points - 1));
    let out_of_range = |p: Option<usize>| match (p, last) {
        (None, _) => true,
        (Some(p), Some(l)) => p < qh.first_point || p > l,
        (Some(_), None) => true,
    };
    if (qh.GOODpoint != 0 && out_of_range(qh.GOODpointp)) || (qh.GOODvertex != 0 && out_of_range(qh.GOODvertexp)) {
        panic!("qhull input error: either QGn or QVn point is > p{}", qh.num_points - 1);
    }
    let (fp, np, dim) = (qh.first_point, qh.num_points as usize, qh.hull_dim as usize);
    let mut maxpoints = Some(crate::geom2_r::qh_maxmin(qh, coords, fp, np, dim));
    if qh.SCALElast {
        let (lo, hi, nh) = (qh.MINlastcoord, qh.MAXlastcoord, qh.MAXabs_coord);
        crate::geom2_r::qh_scalelast(qh, coords, fp, np, dim, lo, hi, nh);
    }
    crate::geom2_r::qh_detroundoff(qh);
    if qh.DELAUNAY && qh.upper_threshold[dim - 1] > REAL_MAX / 2.0 && qh.lower_threshold[dim - 1] < -REAL_MAX / 2.0 {
        let geom = (0..crate::libqhull_r::QH_PRINTEND).rev().any(|i| qh.PRINTout[i] == QH_PRINTGEOM && qh.DROPdim < 0 && !qh.GOODthreshold && !qh.SPLITthresholds);
        if !geom {
            // in that case, don't set upper_threshold
            if qh.UPPERdelaunay {
                // matches qh.upperdelaunay in qh_setfacetplane
                qh.lower_threshold[dim - 1] = qh.ANGLEround * crate::geom_r::QH_ZERODELAUNAY;
                qh.GOODthreshold = true;
            } else {
                qh.upper_threshold[dim - 1] = -qh.ANGLEround * crate::geom_r::QH_ZERODELAUNAY;
                if !qh.GOODthreshold {
                    qh.SPLITthresholds = true; // build upper-convex hull even if Qg
                }
            }
        }
    }
    let tail = crate::poly_r::qh_newfacet(qh);
    qh.facet_list = tail;
    qh.newfacet_list = tail;
    qh.facet_tail = tail;
    qh.num_facets = 0;
    qh.num_vertices = 0;
    qh.num_visible = 0;
    let vtail = qh_newvertex(qh, None);
    qh.vertex_list = vtail;
    qh.newvertex_list = vtail;
    qh.vertex_tail = vtail;
    let vertices = qh_initialvertices(qh, coords, dim, maxpoints.as_mut().expect("maxpoints"), fp, np)?;
    qh_initialhull(qh, coords, &vertices)?; // initial qh->facet_list
    crate::libqhull_r::qh_partitionall(qh, coords, &vertices, fp, np)?;
    // options report printed only
    qh_resetlists(qh, false, true);
    qh.facet_next = qh.facet_list;
    crate::libqhull_r::qh_furthestnext(qh);
    if qh.PREmerge {
        qh.cos_max = qh.premerge_cos;
        qh.centrum_radius = qh.premerge_centrum; // overwritten by qh_premerge
    }
    let mut vertices = Some(vertices);
    if qh.ONLYgood {
        if qh.GOODvertex > 0 && qh.MERGING {
            panic!("qhull input error: 'Qg QVn' (only good vertex) does not work with merging.");
        }
        if !(qh.GOODthreshold || qh.GOODpoint != 0 || (!qh.MERGEexact && !qh.PREmerge && qh.GOODvertexp.is_some())) {
            panic!("qhull input error: 'Qg' (ONLYgood) needs a good threshold('Pd0D0'), a good point(QGn or QG-n), or a good vertex with 'QJ' or 'Q0' (QVn).");
        }
        if qh.GOODvertex > 0 && !qh.MERGING && qh_isvertex(qh, qh.GOODvertexp, vertices.as_ref()) == 0 {
            let gv = qh.GOODvertexp.expect("GOODvertexp");
            let mut isoutside = false;
            let mut numpart = 0;
            let fl = qh.facet_list;
            let (facet, _dist) = crate::geom_r::qh_findbestnew(qh, coords, gv, fl, false, Some(&mut isoutside), &mut numpart);
            if !isoutside {
                panic!("qhull input error: point for QV{} is inside initial simplex.  It can not be made a vertex.", qh_pointid(qh, Some(gv)));
            }
            if !crate::libqhull_r::qh_addpoint(qh, coords, gv, facet, false)? {
                crate::qset_r::qh_settempfree(&mut qh.qhmem, &mut vertices);
                crate::qset_r::qh_settempfree(&mut qh.qhmem, &mut maxpoints);
                return Ok(());
            }
        }
        let fl = qh.facet_list;
        qh_findgood(qh, coords, fl, 0);
    }
    crate::qset_r::qh_settempfree(&mut qh.qhmem, &mut vertices);
    crate::qset_r::qh_settempfree(&mut qh.qhmem, &mut maxpoints);
    Ok(())
}

/// `qh_findgood_all(qh, facetlist)` (poly2_r.c 1927-1990): with 'QVn', 'QGn', 'Pd' / 'PD' or split thresholds, the
/// good facets of the whole hull (qh_findgood unless 'Qg'; the 'QVn' vertex; the thresholds keeping the closest facet;
/// qh.GOODclosest dropped when alone); sets qh.num_good. Warnings are printed only.
pub fn qh_findgood_all(qh: &mut QhT, coords: &[crate::libqhull_r::RealT], facetlist: FacetId) {
    let mut bestfacet = 0;
    let mut bestangle = crate::libqhull_r::REAL_MAX;
    let mut numgood = 0;
    if qh.GOODvertex == 0 && !qh.GOODthreshold && qh.GOODpoint == 0 && !qh.SPLITthresholds {
        return;
    }
    if !qh.ONLYgood {
        let fl = qh.facet_list;
        qh_findgood(qh, coords, fl, 0);
    }
    let list = |qh: &QhT| {
        let mut v = Vec::new();
        let mut f = facetlist;
        while f != 0 && qh.facets[f].next != 0 {
            v.push(f);
            f = qh.facets[f].next;
        }
        v
    };
    for f in list(qh) {
        if qh.facets[f].good {
            numgood += 1;
        }
    }
    if qh.GOODvertex < 0 || (qh.GOODvertex > 0 && qh.MERGING) {
        for f in list(qh) {
            if qh.facets[f].good && ((qh.GOODvertex > 0) ^ (qh_isvertex(qh, qh.GOODvertexp, qh.facets[f].vertices.as_ref()) != 0)) {
                numgood -= 1;
                if numgood == 0 && qh.ONLYgood {
                    return; // warning QH7064 printed only
                } // else warnings QH7065 / QH7066 printed only
                qh.facets[f].good = false;
            }
        }
    }
    let startgood = numgood;
    let _ = startgood;
    if qh.SPLITthresholds {
        for f in list(qh) {
            if qh.facets[f].good {
                let mut angle = 0.0;
                if !crate::geom2_r::qh_inthresholds(qh, &qh.facets[f].normal, Some(&mut angle)) {
                    qh.facets[f].good = false;
                    numgood -= 1;
                    if angle < bestangle {
                        bestangle = angle;
                        bestfacet = f;
                    }
                }
            }
        }
        if numgood == 0 && bestfacet != 0 {
            qh.facets[bestfacet].good = true;
            return;
        }
    }
    if numgood == 1 && !qh.PRINTgood && qh.GOODclosest != 0 && qh.facets[qh.GOODclosest].good {
        let gc = qh.GOODclosest;
        qh.facets[gc].good = false;
        numgood = 0;
    }
    qh.num_good = numgood;
}

/// `qh_checkflipped_all(qh, facetlist)` (poly2_r.c 972-995): a facet with a normal that qh_checkflipped finds
/// flipped (QH6136) is a precision error unless 'Po' (qh_errexit qh_ERRprec after the list).
pub fn qh_checkflipped_all(qh: &mut QhT, facetlist: FacetId) -> Result<(), crate::libqhull_r::QhRestart> {
    let mut waserror = false;
    // if (facetlist == qh->facet_list) zzval_(Zflippedfacets)= 0: statistics are not kept
    let mut facet = facetlist;
    while facet != 0 && qh.facets[facet].next != 0 {
        let mut dist = 0.0;
        if !qh.facets[facet].normal.is_empty() && !crate::poly_r::qh_checkflipped(qh, facet, Some(&mut dist), false)? && !qh.FORCEoutput {
            waserror = true; // QH6136 "qhull precision error: facet f%d is flipped, distance= %6.12g"
        }
        facet = qh.facets[facet].next;
    }
    if waserror {
        return Err(crate::libqhull_r::qh_errexit(qh, crate::libqhull_r::QH_ERRPREC)); // 8101
    }
    Ok(())
}

/// `qh_check_output(qh)` (poly2_r.c 346-359): with 'Tv' ('VERIFYoutput'), tracing or 'Tc', checks the polygon,
/// the flipped facets and convexity. NOT PORTED (a panic): the arm without merging that first asks qh_newstats
/// whether a precision statistic was counted (qhull-min keeps no statistics); qh_initqhull_globals sets merging
/// for "Qt" (the engine's options), so that arm needs 'Q0', 'QJ' or 'Qx' in more than 4-d.
pub fn qh_check_output(qh: &mut QhT, coords: &[crate::libqhull_r::RealT]) -> Result<(), crate::libqhull_r::QhRestart> {
    if qh.STOPcone != 0 {
        return Ok(());
    }
    if qh.VERIFYoutput || qh.IStracing != 0 || qh.CHECKfrequently {
        let fl = qh.facet_list;
        qh_checkpolygon(qh, fl);
        qh_checkflipped_all(qh, fl)?;
        qh_checkconvex(qh, coords, fl, QH_ALGORITHMFAULT)?;
    } else if !qh.MERGING {
        panic!("qhull-min: qh_check_output without merging needs qh_newstats (statistics are not ported)");
    }
    Ok(())
}
