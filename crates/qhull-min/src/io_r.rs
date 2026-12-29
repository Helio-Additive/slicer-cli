//! io_r.c (qhull 2020.2): the output preparation that changes the hull's state (printing is not ported).
use crate::libqhull_r::{FacetId, QhRestart, QhT, RealT};

/// `qh_compare_facetarea(p1, p2)` (io_r.c 131-143): facets without an area first, then by increasing area.
pub fn qh_compare_facetarea(qh: &QhT, a: FacetId, b: FacetId) -> i32 {
    let (fa, fb) = (&qh.facets[a], &qh.facets[b]);
    if !fa.isarea {
        return -1;
    }
    if !fb.isarea {
        return 1;
    }
    let (x, y) = (f64::from_bits(fa.f), f64::from_bits(fb.f));
    if x > y {
        1
    } else if x == y {
        0
    } else {
        -1
    }
}

/// `qh_compare_nummerge(p1, p2)` (io_r.c 171-175): by increasing f.nummerge.
pub fn qh_compare_nummerge(qh: &QhT, a: FacetId, b: FacetId) -> i32 {
    qh.facets[a].nummerge as i32 - qh.facets[b].nummerge as i32
}

/// The `qsort` of qh_markkeep: equal keys follow the C library's qsort, which is not ported; an insertion sort (the
/// C library's below 7 elements), counted in qh.qsort_ties when 7+ facets have equal keys.
fn qsort_facets(qh: &mut QhT, v: &mut [FacetId], cmp: fn(&QhT, FacetId, FacetId) -> i32) {
    let n = v.len();
    let tie = |qh: &QhT, a: FacetId, b: FacetId| {
        let (x, y) = (cmp(qh, a, b), cmp(qh, b, a));
        x == 0 || (x < 0 && y < 0)
    };
    if n >= 7 && (0..n).any(|a| (a + 1..n).any(|b| tie(qh, v[a], v[b]))) {
        qh.qsort_ties += 1;
    }
    for m in 1..n {
        let mut l = m;
        while l > 0 && cmp(qh, v[l - 1], v[l]) > 0 {
            v.swap(l, l - 1);
            l -= 1;
        }
    }
}

/// `qh_markkeep(qh, facetlist)` (io_r.c 890-940): 'PAn' keeps the n largest good facets, 'PMn' the n with most merges,
/// 'PFn' those of area at least n; sets qh.num_good.
pub fn qh_markkeep(qh: &mut QhT, facetlist: FacetId) {
    let mut facets: Vec<FacetId> = Vec::new(); // qh_settemp(qh, qh->num_facets)
    let mut f = facetlist;
    while f != 0 && qh.facets[f].next != 0 {
        if !qh.facets[f].visible && qh.facets[f].good {
            facets.push(f);
        }
        f = qh.facets[f].next;
    }
    let size = facets.len() as i32;
    if qh.KEEParea != 0 {
        qsort_facets(qh, &mut facets, qh_compare_facetarea);
        let mut count = size - qh.KEEParea;
        if count > 0 {
            for &f in &facets {
                qh.facets[f].good = false;
                count -= 1;
                if count == 0 {
                    break;
                }
            }
        }
    }
    if qh.KEEPmerge != 0 {
        qsort_facets(qh, &mut facets, qh_compare_nummerge);
        let mut count = size - qh.KEEPmerge;
        if count > 0 {
            for &f in &facets {
                qh.facets[f].good = false;
                count -= 1;
                if count == 0 {
                    break;
                }
            }
        }
    }
    if qh.KEEPminArea < crate::libqhull_r::REAL_MAX / 2.0 {
        for &f in &facets {
            if !qh.facets[f].isarea || f64::from_bits(qh.facets[f].f) < qh.KEEPminArea {
                qh.facets[f].good = false;
            }
        }
    }
    let mut count = 0;
    let mut f = facetlist;
    while f != 0 && qh.facets[f].next != 0 {
        if qh.facets[f].good {
            count += 1;
        }
        f = qh.facets[f].next;
    }
    qh.num_good = count;
}

/// `qh_prepare_output(qh)` (io_r.c 1103-1120): before output: Voronoi centers, 'Qt' (qh_triangulate), the good
/// facets (qh_findgood_all), areas for 'FA' / 'PAn' / 'PFn' (qh_getarea) and the kept facets (qh_markkeep). The
/// statistics (qh_collectstatistics) are not kept.
pub fn qh_prepare_output(qh: &mut QhT, coords: &[RealT]) -> Result<(), QhRestart> {
    if qh.VORONOI {
        crate::poly2_r::qh_clearcenters(qh, crate::libqhull_r::QH_ASVORONOI); // must be before qh_triangulate
        crate::poly2_r::qh_vertexneighbors(qh);
    }
    if qh.TRIangulate && !qh.hasTriangulation {
        crate::poly2_r::qh_triangulate(qh, coords)?;
        if qh.VERIFYoutput && !qh.CHECKfrequently {
            let fl = qh.facet_list;
            crate::poly2_r::qh_checkpolygon(qh, fl);
        }
    }
    let fl = qh.facet_list;
    crate::poly2_r::qh_findgood_all(qh, coords, fl);
    if qh.GETarea {
        crate::geom2_r::qh_getarea(qh, coords, fl)?;
    }
    if qh.KEEParea != 0 || qh.KEEPmerge != 0 || qh.KEEPminArea < crate::libqhull_r::REAL_MAX / 2.0 {
        qh_markkeep(qh, fl);
    }
    Ok(())
}
