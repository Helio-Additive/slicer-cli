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
