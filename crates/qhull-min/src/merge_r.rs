//! merge_r.c (qhull 2020.2): merging of facets (only what the ported functions call so far).
use crate::libqhull_r::{FacetId, MergeT, QhT, RealT};

/// `qh_checkdelridge(qh)` (merge_r.c 717-747): with 'Tc', no vertex merges are pending and no ridge of a new or a
/// visible facet is nonconvex (else qh_delridge_merge would be needed); an error ends qhull (a panic).
pub fn qh_checkdelridge(qh: &mut QhT) {
    if crate::qset_r::qh_setsize(qh.vertex_mergeset.as_ref()) != 0 {
        panic!(
            "qhull internal error (qh_checkdelridge): expecting empty qh.vertex_mergeset in order to avoid calling qh_delridge_merge.  Got {} merges",
            crate::qset_r::qh_setsize(qh.vertex_mergeset.as_ref())
        );
    }
    let mut newfacet = qh.newfacet_list;
    while newfacet != 0 && qh.facets[newfacet].next != 0 {
        for ridge in qh.facets[newfacet].ridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
            if qh.ridges[ridge].nonconvex {
                panic!("qhull internal error (qh_checkdelridge): unexpected 'nonconvex' flag for ridge r{} in newfacet f{}", qh.ridges[ridge].id, qh.facets[newfacet].id);
            }
        }
        newfacet = qh.facets[newfacet].next;
    }
    let mut visible = qh.visible_list;
    while visible != 0 && qh.facets[visible].visible {
        for ridge in qh.facets[visible].ridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
            if qh.ridges[ridge].nonconvex {
                panic!("qhull internal error (qh_checkdelridge): unexpected 'nonconvex' flag for ridge r{} in visible facet f{}", qh.ridges[ridge].id, qh.facets[visible].id);
            }
        }
        visible = qh.facets[visible].next;
    }
}

/// `qh_checkdelfacet(qh, facet, mergeset)` (merge_r.c 693-702): no merge of the set references facet; else qhull ends
/// (a panic).
pub fn qh_checkdelfacet(qh: &QhT, facet: crate::libqhull_r::FacetId, mergeset: Option<&crate::qset_r::SetT>) {
    for merge in mergeset.map(|s| s.elements()).unwrap_or_default() {
        let m = &qh.merges[merge];
        if m.facet1 == facet || m.facet2 == facet {
            panic!(
                "qhull internal error (qh_checkdelfacet): cannot delete f{}.  It is referenced by merge f{} f{} mergetype {}",
                qh.facets[facet].id,
                qh.facets[m.facet1].id,
                if m.facet2 == 0 { -1 } else { qh.facets[m.facet2].id as i64 },
                m.mergetype
            );
        }
    }
}

/// `qh_ANGLEnone` (merge_r.h 28): the angle of a merge without one.
pub const QH_ANGLENONE: RealT = 2.0;
/// `mergeType` (merge_r.h 37-62).
pub const MRGNONE: i32 = 0;
/// `MRGcoplanar` (1): centrum coplanar if centrum ('Cn') or vertex not clearly above or below neighbor
pub const MRGCOPLANAR: i32 = 1;
/// `MRGanglecoplanar` (2): angle coplanar if angle ('An') is coplanar
pub const MRGANGLECOPLANAR: i32 = 2;
/// `MRGconcave` (3): concave ridge
pub const MRGCONCAVE: i32 = 3;
/// `MRGconcavecoplanar` (4): concave and coplanar ridge, one side concave, other side coplanar
pub const MRGCONCAVECOPLANAR: i32 = 4;
/// `MRGtwisted` (5): twisted ridge, both concave and convex, facet1 is wider
pub const MRGTWISTED: i32 = 5;
/// `MRGflip` (6): flipped facet if qh.interior_point is above facet, w/ facet1 == facet2
pub const MRGFLIP: i32 = 6;
/// `MRGdupridge` (7): dupridge if more than two neighbors
pub const MRGDUPRIDGE: i32 = 7;
/// `MRGsubridge` (8): merge pinched vertex to remove the subridge of a MRGdupridge
pub const MRGSUBRIDGE: i32 = 8;
/// `MRGvertices` (9): merge pinched vertex to remove a facet's ridges with the same vertices
pub const MRGVERTICES: i32 = 9;
/// `MRGdegen` (10): degenerate facet (!enough neighbors) facet1 == facet2
pub const MRGDEGEN: i32 = 10;
/// `MRGredundant` (11): redundant facet (vertex subset)
pub const MRGREDUNDANT: i32 = 11;
/// `MRGmirror` (12): mirror facets: same vertices due to null facets in qh_triangulate
pub const MRGMIRROR: i32 = 12;
/// `MRGcoplanarhorizon` (13): new facet coplanar with the horizon (qh_mergecycle_all)
pub const MRGCOPLANARHORIZON: i32 = 13;
/// `qh_RATIOconcavehorizon` (user_r.h 786)
pub const QH_RATIOCONCAVEHORIZON: RealT = 20.0;
/// `qh_RATIOconvexmerge` (user_r.h 797)
pub const QH_RATIOCONVEXMERGE: RealT = 10.0;
/// `qh_MAXcoplanarcentrum` (user_r.h 753)
pub const QH_MAXCOPLANARCENTRUM: i32 = 10;

/// `qh_initmergesets(qh)` (merge_r.c 2034-2045): new temporary sets for qh.degen_mergeset, qh.vertex_mergeset and
/// qh.facet_mergeset (last); a set already there ends qhull (a panic).
pub fn qh_initmergesets(qh: &mut QhT) {
    if qh.facet_mergeset.is_some() || qh.degen_mergeset.is_some() || qh.vertex_mergeset.is_some() {
        panic!("qhull internal error (qh_initmergesets): expecting NULL mergesets");
    }
    let t = qh.TEMPsize;
    qh.degen_mergeset = Some(crate::qset_r::qh_settemp(&mut qh.qhmem, t));
    qh.vertex_mergeset = Some(crate::qset_r::qh_settemp(&mut qh.qhmem, t));
    qh.facet_mergeset = Some(crate::qset_r::qh_settemp(&mut qh.qhmem, t)); // last temporary set for qh_forcedmerges
}

/// `qh_freemergesets(qh)` (merge_r.c 1654-1669): frees the three empty merge sets; a missing or non-empty one ends
/// qhull (a panic).
pub fn qh_freemergesets(qh: &mut QhT) {
    if qh.facet_mergeset.is_none() || qh.degen_mergeset.is_none() || qh.vertex_mergeset.is_none() {
        panic!("qhull internal error (qh_freemergesets): expecting mergesets.  Got a NULL mergeset");
    }
    let empty = |s: &Option<crate::qset_r::SetT>| s.as_ref().map_or(true, |s| s.e[0] == 0); // SETempty_
    if !empty(&qh.facet_mergeset) || !empty(&qh.degen_mergeset) || !empty(&qh.vertex_mergeset) {
        panic!(
            "qhull internal error (qh_freemergesets): expecting empty mergesets.  Got qh.facet_mergeset ({} merges), qh.degen_mergeset ({} merges), qh.vertex_mergeset ({} merges)",
            crate::qset_r::qh_setsize(qh.facet_mergeset.as_ref()),
            crate::qset_r::qh_setsize(qh.degen_mergeset.as_ref()),
            crate::qset_r::qh_setsize(qh.vertex_mergeset.as_ref())
        );
    }
    let mut s = qh.facet_mergeset.take();
    crate::qset_r::qh_settempfree(&mut qh.qhmem, &mut s);
    let mut s = qh.vertex_mergeset.take();
    crate::qset_r::qh_settempfree(&mut qh.qhmem, &mut s);
    let mut s = qh.degen_mergeset.take();
    crate::qset_r::qh_settempfree(&mut qh.qhmem, &mut s);
}

/// `qh_appendmergeset(qh, facet, neighbor, mergetype, dist, angle)` (merge_r.c 414-492): a new merge on
/// qh.facet_mergeset (types below MRGdegen) or qh.degen_mergeset (MRGdegen first unless the last is MRGdegen, then
/// MRGredundant / MRGmirror at the end), marking f.degenerate / f.redundant; skipped for a redundant facet (except
/// MRGmirror) or neighbor, or a degenerate facet's second MRGdegen.
pub fn qh_appendmergeset(qh: &mut QhT, facet: FacetId, neighbor: FacetId, mergetype: i32, dist: RealT, angle: RealT) {
    if (qh.facets[facet].redundant && mergetype != MRGMIRROR) || qh.facets[neighbor].redundant {
        return;
    }
    if qh.facets[facet].degenerate && mergetype == MRGDEGEN {
        return;
    }
    if qh.facet_mergeset.is_none() || qh.degen_mergeset.is_none() {
        panic!("qhull internal error (qh_appendmergeset): expecting temp set defined for qh.facet_mergeset and qh.degen_mergeset.  Got NULL");
    }
    if qh.facets[neighbor].flipped && !qh.facets[facet].flipped && mergetype != MRGDUPRIDGE {
        panic!(
            "qhull internal error (qh_appendmergeset): except for MRGdupridge, cannot merge a non-flipped facet f{} into flipped f{}, mergetype {mergetype}, dist {dist}",
            qh.facets[facet].id,
            qh.facets[neighbor].id
        );
    }
    let merge = qh.merges.len(); // qh_memalloc_
    qh.merges.push(MergeT { angle, distance: dist, facet1: facet, facet2: neighbor, vertex1: 0, vertex2: 0, ridge1: 0, ridge2: 0, mergetype });
    if mergetype < MRGDEGEN {
        crate::qset_r::qh_setappend(&mut qh.qhmem, &mut qh.facet_mergeset, merge);
    } else if mergetype == MRGDEGEN {
        qh.facets[facet].degenerate = true;
        let lastmerge = crate::qset_r::qh_setlast(qh.degen_mergeset.as_ref());
        if lastmerge == 0 || qh.merges[lastmerge].mergetype == MRGDEGEN {
            crate::qset_r::qh_setappend(&mut qh.qhmem, &mut qh.degen_mergeset, merge);
        } else {
            crate::qset_r::qh_setaddnth(&mut qh.qhmem, &mut qh.degen_mergeset, 0, merge); // merged last
        }
    } else if mergetype == MRGREDUNDANT {
        qh.facets[facet].redundant = true;
        crate::qset_r::qh_setappend(&mut qh.qhmem, &mut qh.degen_mergeset, merge);
    } else {
        // mergetype == MRGmirror
        if qh.facets[facet].redundant || qh.facets[neighbor].redundant {
            panic!("qhull internal error (qh_appendmergeset): facet f{} or f{} is already a mirrored facet (i.e., 'redundant')", qh.facets[facet].id, qh.facets[neighbor].id);
        }
        if crate::qset_r::qh_setequal(qh.facets[facet].vertices.as_ref(), qh.facets[neighbor].vertices.as_ref()) == 0 {
            panic!("qhull internal error (qh_appendmergeset): mirrored facets f{} and f{} do not have the same vertices", qh.facets[facet].id, qh.facets[neighbor].id);
        }
        qh.facets[facet].redundant = true;
        qh.facets[neighbor].redundant = true;
        crate::qset_r::qh_setappend(&mut qh.qhmem, &mut qh.degen_mergeset, merge);
    }
}

/// The facet's centrum (qh_getcentrum when missing, kept in f.center).
fn centrum_of(qh: &mut QhT, coords: &[RealT], facet: FacetId) -> std::rc::Rc<Vec<RealT>> {
    if qh.facets[facet].center.is_none() {
        let c = crate::geom_r::qh_getcentrum(qh, coords, facet);
        qh.facets[facet].center = Some(std::rc::Rc::new(c));
    }
    qh.facets[facet].center.clone().expect("center")
}

/// `qh_test_appendmerge(qh, facet, neighbor, simplicial)` (merge_r.c 4839-4858): appends an angle-coplanar merge
/// ('An' unless pre-merging with 'Qx'), else tests the centrums (simplicial or 2-d/3-d) or centrums and vertices; true if
/// a merge was appended.
pub fn qh_test_appendmerge(qh: &mut QhT, coords: &[RealT], facet: FacetId, neighbor: FacetId, simplicial: bool) -> bool {
    let mut angle = -crate::libqhull_r::REAL_MAX;
    let mut okangle = false;
    if qh.SKIPconvex && !qh.POSTmerging {
        return false;
    }
    if qh.cos_max < crate::libqhull_r::REAL_MAX / 2.0 && (!qh.MERGEexact || qh.POSTmerging) {
        let (n1, n2) = (qh.facets[facet].normal.clone(), qh.facets[neighbor].normal.clone());
        angle = crate::geom_r::qh_getangle(qh, &n1, &n2);
        okangle = true;
        if angle > qh.cos_max {
            qh_appendmergeset(qh, facet, neighbor, MRGANGLECOPLANAR, 0.0, angle);
            return true;
        }
    }
    if simplicial || qh.hull_dim <= 3 {
        qh_test_centrum_merge(qh, coords, facet, neighbor, angle, okangle)
    } else {
        qh_test_nonsimplicial_merge(qh, coords, facet, neighbor, angle, okangle)
    }
}

/// `qh_test_centrum_merge(qh, facet, neighbor, angle, okangle)` (merge_r.c 4895-4946): appends a concave-coplanar,
/// concave or coplanar merge when either centrum is above, or not below, the other facet by qh.centrum_radius.
pub fn qh_test_centrum_merge(qh: &mut QhT, coords: &[RealT], facet: FacetId, neighbor: FacetId, mut angle: RealT, okangle: bool) -> bool {
    let (mut isconcave, mut iscoplanar) = (false, false);
    let c = centrum_of(qh, coords, facet);
    let dist = crate::geom_r::qh_distplane(qh, &c, 0, neighbor);
    if dist > qh.centrum_radius {
        isconcave = true;
    } else if dist >= -qh.centrum_radius {
        iscoplanar = true;
    }
    let c2 = centrum_of(qh, coords, neighbor);
    let dist2 = crate::geom_r::qh_distplane(qh, &c2, 0, facet);
    if dist2 > qh.centrum_radius {
        isconcave = true;
    } else if !iscoplanar && dist2 >= -qh.centrum_radius {
        iscoplanar = true;
    }
    if !isconcave && (!iscoplanar || (qh.MERGEexact && !qh.POSTmerging)) {
        return false;
    }
    if !okangle && qh.ANGLEmerge {
        let (n1, n2) = (qh.facets[facet].normal.clone(), qh.facets[neighbor].normal.clone());
        angle = crate::geom_r::qh_getangle(qh, &n1, &n2);
    }
    if isconcave && iscoplanar {
        if dist > dist2 {
            qh_appendmergeset(qh, facet, neighbor, MRGCONCAVECOPLANAR, dist, angle);
        } else {
            qh_appendmergeset(qh, neighbor, facet, MRGCONCAVECOPLANAR, dist2, angle);
        }
    } else if isconcave {
        let mergedist = crate::geom_r::fmax_(dist, dist2);
        qh_appendmergeset(qh, facet, neighbor, MRGCONCAVE, mergedist, angle);
    } else {
        // iscoplanar
        let mergedist = crate::geom_r::fmin_(crate::geom_r::fabs_(dist), crate::geom_r::fabs_(dist2));
        qh_appendmergeset(qh, facet, neighbor, MRGCOPLANAR, mergedist, angle);
    }
    true
}

/// `qh_test_nonsimplicial_merge(qh, facet, neighbor, angle, okangle)` (merge_r.c 5032-5168): the centrum and vertex
/// convexity test of a non-simplicial facet in 4-d and higher; appends a concave, redundant, twisted,
/// concave-coplanar or coplanar merge.
pub fn qh_test_nonsimplicial_merge(qh: &mut QhT, coords: &[RealT], facet: FacetId, neighbor: FacetId, mut angle: RealT, okangle: bool) -> bool {
    use crate::geom_r::fmax_;
    let (mut isconcave, mut iscoplanar, mut maybeconvex, mut isredundant) = (false, false, false, false);
    let mut maxoutside = fmax_(qh.facets[neighbor].maxoutside, qh.ONEmerge + qh.DISTround);
    maxoutside = fmax_(maxoutside, qh.facets[facet].maxoutside);
    let clearlyconcave = QH_RATIOCONCAVEHORIZON * maxoutside;
    let minvertex = fmax_(-qh.min_vertex, qh.MAXcoplanar); // non-negative, not available per facet, not used for iscoplanar
    let clearlyconvex = QH_RATIOCONVEXMERGE * minvertex; // must be convex for MRGtwisted
    let coplanarcentrum = if qh.MERGEexact
        && !qh.POSTmerging
        && (qh.facets[facet].nummerge as i32 > QH_MAXCOPLANARCENTRUM || qh.facets[neighbor].nummerge as i32 > QH_MAXCOPLANARCENTRUM)
    {
        maxoutside
    } else {
        qh.centrum_radius
    };
    let c = centrum_of(qh, coords, facet);
    let dist = crate::geom_r::qh_distplane(qh, &c, 0, neighbor);
    if dist > coplanarcentrum {
        isconcave = true;
    } else if dist >= -qh.centrum_radius {
        iscoplanar = true;
    } else if dist < -clearlyconvex {
        maybeconvex = true;
    }
    let c2 = centrum_of(qh, coords, neighbor);
    let dist2 = crate::geom_r::qh_distplane(qh, &c2, 0, facet);
    if dist2 > coplanarcentrum {
        isconcave = true;
    } else if dist2 >= -qh.centrum_radius {
        iscoplanar = true;
    } else if dist2 < -clearlyconvex {
        if maybeconvex {
            return false; // both centrums clearly convex
        }
        maybeconvex = true;
    }
    if isconcave {
        if !okangle && qh.ANGLEmerge {
            let (n1, n2) = (qh.facets[facet].normal.clone(), qh.facets[neighbor].normal.clone());
            angle = crate::geom_r::qh_getangle(qh, &n1, &n2);
        }
        let mergedist = fmax_(dist, dist2);
        qh_appendmergeset(qh, facet, neighbor, MRGCONCAVE, mergedist, angle);
        return true;
    }
    // neither clearly convex nor clearly concave, test vertices as well as centrums
    let (mut maxdist, mut mindist, mut maxdist2, mut mindist2) = (0.0, 0.0, 0.0, 0.0);
    if maybeconvex {
        if dist < -clearlyconvex {
            maxdist = dist; // facet centrum clearly convex, no need to test its vertex distance
            mindist = dist;
            let maxvertex2 = crate::geom2_r::qh_furthestvertex(qh, coords, neighbor, facet, &mut maxdist2, &mut mindist2);
            if maxvertex2 == 0 {
                qh_appendmergeset(qh, neighbor, facet, MRGREDUNDANT, maxdist2, QH_ANGLENONE);
                isredundant = true;
            }
        } else {
            // dist2 < -clearlyconvex
            maxdist2 = dist2; // neighbor centrum clearly convex, no need to test its vertex distance
            mindist2 = dist2;
            let maxvertex = crate::geom2_r::qh_furthestvertex(qh, coords, facet, neighbor, &mut maxdist, &mut mindist);
            if maxvertex == 0 {
                qh_appendmergeset(qh, facet, neighbor, MRGREDUNDANT, maxdist, QH_ANGLENONE);
                isredundant = true;
            }
        }
    } else {
        let maxvertex = crate::geom2_r::qh_furthestvertex(qh, coords, facet, neighbor, &mut maxdist, &mut mindist);
        if maxvertex != 0 {
            let maxvertex2 = crate::geom2_r::qh_furthestvertex(qh, coords, neighbor, facet, &mut maxdist2, &mut mindist2);
            if maxvertex2 == 0 {
                qh_appendmergeset(qh, neighbor, facet, MRGREDUNDANT, maxdist2, QH_ANGLENONE);
                isredundant = true;
            } else if mindist < -clearlyconvex || mindist2 < -clearlyconvex {
                maybeconvex = true;
            }
        } else {
            // !maxvertex
            qh_appendmergeset(qh, facet, neighbor, MRGREDUNDANT, maxdist, QH_ANGLENONE);
            isredundant = true;
        }
    }
    if isredundant {
        return true;
    }
    if maxdist > clearlyconcave || maxdist2 > clearlyconcave {
        isconcave = true;
    } else if maybeconvex && (maxdist > maxoutside || maxdist2 > maxoutside) {
        isconcave = true; // MRGtwisted
    }
    if !isconcave && qh.MERGEexact && !qh.POSTmerging {
        return false;
    }
    if isconcave && !iscoplanar {
        // (-qh->MAXcoplanar || ...): the C tests -qh.MAXcoplanar as a truth value
        if maxdist < maxoutside && (-qh.MAXcoplanar != 0.0 || (maxdist2 < maxoutside && mindist2 >= -qh.MAXcoplanar)) {
            iscoplanar = true; // MRGconcavecoplanar
        }
    } else if !iscoplanar && (mindist >= -qh.MAXcoplanar || mindist2 >= -qh.MAXcoplanar) {
        iscoplanar = true; // MRGcoplanar
    }
    if !isconcave && !iscoplanar {
        return false;
    }
    if !okangle && qh.ANGLEmerge {
        let (n1, n2) = (qh.facets[facet].normal.clone(), qh.facets[neighbor].normal.clone());
        angle = crate::geom_r::qh_getangle(qh, &n1, &n2);
    }
    if isconcave && maybeconvex {
        if maxdist > maxdist2 {
            qh_appendmergeset(qh, facet, neighbor, MRGTWISTED, maxdist, angle);
        } else {
            qh_appendmergeset(qh, neighbor, facet, MRGTWISTED, maxdist2, angle);
        }
    } else if isconcave && iscoplanar {
        if maxdist > maxdist2 {
            qh_appendmergeset(qh, facet, neighbor, MRGCONCAVECOPLANAR, maxdist, angle);
        } else {
            qh_appendmergeset(qh, neighbor, facet, MRGCONCAVECOPLANAR, maxdist2, angle);
        }
    } else if isconcave {
        let mergedist = fmax_(maxdist, maxdist2);
        qh_appendmergeset(qh, facet, neighbor, MRGCONCAVE, mergedist, angle);
    } else {
        // iscoplanar
        let mergedist = fmax_(fmax_(maxdist, maxdist2), fmax_(-mindist, -mindist2));
        qh_appendmergeset(qh, facet, neighbor, MRGCOPLANAR, mergedist, angle);
    }
    true
}

/// `qh_compare_anglemerge(mergeA, mergeB)` (merge_r.c 874-881): lower merge types last (taken first by
/// qh_setdellast); same type, larger angle last. Never 0.
pub fn qh_compare_anglemerge(qh: &QhT, p1: usize, p2: usize) -> i32 {
    let (a, b) = (&qh.merges[p1], &qh.merges[p2]);
    if a.mergetype != b.mergetype {
        if a.mergetype < b.mergetype { 1 } else { -1 }
    } else if a.angle > b.angle {
        1
    } else {
        -1
    }
}

/// `qh_compare_facetmerge(mergeA, mergeB)` (merge_r.c 895-904): lower merge types last; same type, larger angle
/// (MRGanglecoplanar) or smaller distance last. Never 0.
pub fn qh_compare_facetmerge(qh: &QhT, p1: usize, p2: usize) -> i32 {
    let (a, b) = (&qh.merges[p1], &qh.merges[p2]);
    if a.mergetype != b.mergetype {
        if a.mergetype < b.mergetype { 1 } else { -1 }
    } else if a.mergetype == MRGANGLECOPLANAR {
        if a.angle > b.angle { 1 } else { -1 }
    } else if a.distance < b.distance {
        1
    } else {
        -1
    }
}

/// The `qsort` of qh_getmergeset_initial over the first n merges of a set. The comparators never return 0, so the
/// order of equal keys is the C library's qsort's, which is not ported: macOS's and glibc's differ, and neither
/// matched a Bentley-McIlroy port on 1,500 tie-heavy sets. This insertion sort keeps equal keys in set order; it
/// agrees with the C wherever no two merges have equal keys.
fn qsort_merges(qh: &QhT, set: &mut crate::qset_r::SetT, n: usize, cmp: fn(&QhT, usize, usize) -> i32) {
    for m in 1..n {
        let mut l = m;
        while l > 0 && cmp(qh, set.e[l - 1], set.e[l]) > 0 {
            set.e.swap(l, l - 1);
            l -= 1;
        }
    }
}

/// `qh_getmergeset_initial(qh, facetlist)` (merge_r.c 1775-1815): tests every facet of facetlist against each
/// neighbor not yet visited (qh_test_appendmerge, simplicial when both are), marks one ridge of an appended pair
/// nonconvex, marks the facets and their ridges tested, and sorts qh.facet_mergeset (qh_compare_anglemerge with 'Q1',
/// else qh_compare_facetmerge).
pub fn qh_getmergeset_initial(qh: &mut QhT, coords: &[RealT], facetlist: FacetId) {
    qh.visit_id += 1;
    let mut facet = facetlist;
    while facet != 0 && qh.facets[facet].next != 0 {
        qh.facets[facet].visitid = qh.visit_id;
        for neighbor in qh.facets[facet].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default() {
            if qh.facets[neighbor].visitid != qh.visit_id {
                let simplicial = qh.facets[facet].simplicial && qh.facets[neighbor].simplicial; // ignores r.simplicialtop/simplicialbot
                if qh_test_appendmerge(qh, coords, facet, neighbor, simplicial) {
                    for ridge in qh.facets[neighbor].ridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
                        let r = &qh.ridges[ridge];
                        let other = if r.top == neighbor { r.bottom } else { r.top }; // otherfacet_
                        if facet == other {
                            qh.ridges[ridge].nonconvex = true;
                            break; // only one ridge is marked nonconvex
                        }
                    }
                }
            }
        }
        qh.facets[facet].tested = true;
        for ridge in qh.facets[facet].ridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
            qh.ridges[ridge].tested = true;
        }
        facet = qh.facets[facet].next;
    }
    let nummerges = crate::qset_r::qh_setsize(qh.facet_mergeset.as_ref()) as usize;
    let mut set = qh.facet_mergeset.take().expect("facet_mergeset");
    if qh.ANGLEmerge {
        qsort_merges(qh, &mut set, nummerges, qh_compare_anglemerge);
    } else {
        qsort_merges(qh, &mut set, nummerges, qh_compare_facetmerge);
    }
    qh.facet_mergeset = Some(set);
    // zadd_ / zmax_ statistics
}

/// `qh_makeridges(qh, facet)` (merge_r.c 2074-2150): explicit ridges between a simplicial facet and each neighbor
/// that has none with it yet (the facet's vertices without the neighbor's index, top / bottom by
/// `facet->toporient ^ (neighbor_i & 1)`, tested if the facet was and no qh_MERGEridge was seen); clears
/// f.simplicial and deletes the qh_MERGEridge neighbors.
pub fn qh_makeridges(qh: &mut QhT, facet: FacetId) {
    use crate::libqhull_r::QH_MERGERIDGE;
    if !qh.facets[facet].simplicial {
        return;
    }
    qh.facets[facet].simplicial = false;
    let mut mergeridge = false;
    let neighbors: Vec<FacetId> = qh.facets[facet].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default();
    for &neighbor in &neighbors {
        if neighbor == QH_MERGERIDGE {
            mergeridge = true;
        } else {
            qh.facets[neighbor].seen = false;
        }
    }
    for ridge in qh.facets[facet].ridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
        let r = &qh.ridges[ridge];
        let other = if r.top == facet { r.bottom } else { r.top }; // otherfacet_(ridge, facet)
        qh.facets[other].seen = true;
    }
    for (neighbor_i, &neighbor) in neighbors.iter().enumerate() {
        if neighbor == QH_MERGERIDGE {
            continue; // fixed by qh_mark_dupridges
        } else if !qh.facets[neighbor].seen {
            // no current ridges
            let ridge = crate::poly_r::qh_newridge(qh);
            let hull_dim = qh.hull_dim;
            let vertices = crate::qset_r::qh_setnew_delnthsorted(&mut qh.qhmem, qh.facets[facet].vertices.as_ref().expect("vertices"), hull_dim, neighbor_i as i32, 0);
            qh.ridges[ridge].vertices = Some(vertices);
            let toporient = qh.facets[facet].toporient ^ (neighbor_i & 0x1 == 1);
            let nsimplicial = qh.facets[neighbor].simplicial;
            let r = &mut qh.ridges[ridge];
            if toporient {
                r.top = facet;
                r.bottom = neighbor;
                r.simplicialtop = true;
                r.simplicialbot = nsimplicial;
            } else {
                r.top = neighbor;
                r.bottom = facet;
                r.simplicialtop = nsimplicial;
                r.simplicialbot = true;
            }
            if qh.facets[facet].tested && !mergeridge {
                qh.ridges[ridge].tested = true;
            }
            let mut fr = qh.facets[facet].ridges.take();
            crate::qset_r::qh_setappend(&mut qh.qhmem, &mut fr, ridge);
            qh.facets[facet].ridges = fr;
            let mut nr = qh.facets[neighbor].ridges.take();
            crate::qset_r::qh_setappend(&mut qh.qhmem, &mut nr, ridge);
            qh.facets[neighbor].ridges = nr;
            if qh.ridge_id == qh.traceridge_id {
                qh.traceridge = ridge;
            }
        }
    }
    if mergeridge {
        while crate::qset_r::qh_setdel(qh.facets[facet].neighbors.as_mut(), QH_MERGERIDGE) != 0 {} // delete each one
    }
}

/// `qh_MAXnewcentrum` (user_r.h 766): if <= dim+n vertices (n approximates the number of merges), reset the centrum
/// in qh_updatetested().
pub const QH_MAXNEWCENTRUM: i32 = 5;

/// `qh_test_degen_neighbors(qh, facet)` (merge_r.c 4958-4977): appends each neighbor of facet with fewer than
/// hull_dim neighbors to qh.degen_mergeset (MRGdegen), skipping degenerate, redundant and dupridge ones; a visible
/// neighbor ends qhull (a panic).
pub fn qh_test_degen_neighbors(qh: &mut QhT, facet: FacetId) {
    for neighbor in qh.facets[facet].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default() {
        if qh.facets[neighbor].visible {
            panic!("qhull internal error (qh_test_degen_neighbors): facet f{} has deleted neighbor f{} (qh.visible_list)", qh.facets[facet].id, qh.facets[neighbor].id);
        }
        let n = &qh.facets[neighbor];
        if n.degenerate || n.redundant || n.dupridge {
            continue; // will merge or delete
        }
        // merge flipped-degenerate facet before flipped facets
        if crate::qset_r::qh_setsize(qh.facets[neighbor].neighbors.as_ref()) < qh.hull_dim {
            qh_appendmergeset(qh, neighbor, neighbor, MRGDEGEN, 0.0, 1.0);
        }
    }
}

/// `qh_test_redundant_neighbors(qh, facet)` (merge_r.c 5196-5232): a facet with fewer than hull_dim neighbors goes on
/// qh.degen_mergeset (MRGdegen); otherwise each neighbor whose vertices are all facet's (and not degenerate,
/// redundant, dupridge, or non-flipped next to a flipped facet) is appended as MRGredundant into facet; bumps
/// qh.vertex_visit.
pub fn qh_test_redundant_neighbors(qh: &mut QhT, facet: FacetId) {
    if crate::qset_r::qh_setsize(qh.facets[facet].neighbors.as_ref()) < qh.hull_dim {
        qh_appendmergeset(qh, facet, facet, MRGDEGEN, 0.0, 1.0);
    } else {
        qh.vertex_visit += 1;
        for vertex in qh.facets[facet].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
            qh.vertices[vertex].visitid = qh.vertex_visit;
        }
        for neighbor in qh.facets[facet].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default() {
            if qh.facets[neighbor].visible {
                panic!("qhull internal error (qh_test_redundant_neighbors): facet f{} has deleted neighbor f{} (qh.visible_list)", qh.facets[facet].id, qh.facets[neighbor].id);
            }
            let n = &qh.facets[neighbor];
            if n.degenerate || n.redundant || n.dupridge {
                continue; // will merge or delete
            }
            if qh.facets[facet].flipped && !qh.facets[neighbor].flipped {
                continue; // do not merge non-flipped into flipped
            }
            // merge redundant-flipped facet first; uses early out instead of checking vertex count
            let all_visited = qh.facets[neighbor]
                .vertices
                .as_ref()
                .map(|s| s.elements())
                .unwrap_or_default()
                .into_iter()
                .all(|v| qh.vertices[v].visitid == qh.vertex_visit);
            if all_visited {
                qh_appendmergeset(qh, neighbor, facet, MRGREDUNDANT, 0.0, 1.0);
            }
        }
    }
}

/// `qh_updatetested(qh, facet1, facet2)` (merge_r.c 5396-5420): before merging facet1 into facet2, clears
/// facet2->tested and facet1's ridges' tested; keeps facet2's centrum (keepcentrum) only for more than
/// hull_dim + qh_MAXnewcentrum vertices, else frees it and clears its ridges' tested.
pub fn qh_updatetested(qh: &mut QhT, facet1: FacetId, facet2: FacetId) {
    qh.facets[facet2].tested = false;
    for ridge in qh.facets[facet1].ridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
        qh.ridges[ridge].tested = false;
    }
    if qh.facets[facet2].center.is_none() {
        return;
    }
    let size = crate::qset_r::qh_setsize(qh.facets[facet2].vertices.as_ref());
    if !qh.facets[facet2].keepcentrum {
        if size > qh.hull_dim + QH_MAXNEWCENTRUM {
            qh.facets[facet2].keepcentrum = true;
        }
    } else if size <= qh.hull_dim + QH_MAXNEWCENTRUM && (size == qh.hull_dim || qh.POSTmerging) {
        // center and keepcentrum was set; if many merges need to recompute centrum
        qh.facets[facet2].keepcentrum = false;
    }
    if !qh.facets[facet2].keepcentrum {
        qh.facets[facet2].center = None; // qh_memfree
        for ridge in qh.facets[facet2].ridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
            qh.ridges[ridge].tested = false;
        }
    }
}

/// `qh_willdelete(qh, facet, replace)` (merge_r.c 5524-5541): moves facet to the front of qh.visible_list as visible
/// with f.replace, and NULLs the first element of its ridges and neighbors; a NULL qh.visible_list with a
/// qh.newfacet_list ends qhull (a panic).
pub fn qh_willdelete(qh: &mut QhT, facet: FacetId, replace: FacetId) {
    if qh.visible_list == 0 && qh.newfacet_list != 0 {
        panic!("qhull internal error (qh_willdelete): expecting qh.visible_list at before qh.newfacet_list f{}.   Got NULL", qh.facets[qh.newfacet_list].id);
    }
    crate::poly_r::qh_removefacet(qh, facet);
    let mut vl = qh.visible_list;
    crate::poly2_r::qh_prependfacet(qh, facet, &mut vl);
    qh.visible_list = vl;
    qh.num_visible += 1;
    qh.facets[facet].visible = true;
    qh.facets[facet].f = replace as u64; // f.replace
    if let Some(r) = qh.facets[facet].ridges.as_mut() {
        r.e[0] = 0; // SETfirst_(facet->ridges)= NULL
    }
    if let Some(n) = qh.facets[facet].neighbors.as_mut() {
        n.e[0] = 0;
    }
}

/// `qh_copynonconvex(qh, atridge)` (merge_r.c 937-955): moves the nonconvex flag of atridge to another ridge of its
/// top facet with the same bottom facet, if any.
pub fn qh_copynonconvex(qh: &mut QhT, atridge: crate::libqhull_r::RidgeId) {
    let facet = qh.ridges[atridge].top;
    let otherfacet = qh.ridges[atridge].bottom;
    qh.ridges[atridge].nonconvex = false;
    for ridge in qh.facets[facet].ridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
        if (otherfacet == qh.ridges[ridge].top || otherfacet == qh.ridges[ridge].bottom) && ridge != atridge {
            qh.ridges[ridge].nonconvex = true;
            break;
        }
    }
}

/// `qh_delridge_merge(qh, ridge)` (merge_r.c 1028-1052): deletes a ridge during a merge: its nonconvex flag copied
/// (qh_copynonconvex), its vertices marked delridge, the vertex merges of qh.vertex_mergeset that name it dropped
/// (clearing the other ridge's mergevertex), then unlinked from both facets and freed.
pub fn qh_delridge_merge(qh: &mut QhT, ridge: crate::libqhull_r::RidgeId) {
    if qh.ridges[ridge].nonconvex {
        qh_copynonconvex(qh, ridge);
    }
    for vertex in qh.ridges[ridge].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
        qh.vertices[vertex].delridge = true;
    }
    let mut merge_i = 0i32;
    loop {
        let Some(set) = qh.vertex_mergeset.as_ref() else { break };
        let merge = set.e[merge_i as usize];
        if merge == 0 {
            break;
        }
        let (r1, r2) = (qh.merges[merge].ridge1, qh.merges[merge].ridge2);
        if r1 == ridge || r2 == ridge {
            if r1 == ridge {
                qh.ridges[r2].mergevertex = false;
            } else {
                qh.ridges[r1].mergevertex = false;
            }
            crate::qset_r::qh_setdelnth(qh.vertex_mergeset.as_mut().expect("vertex_mergeset"), merge_i);
            // merge_i--: next merge after deleted
        } else {
            merge_i += 1;
        }
    }
    let (top, bottom) = (qh.ridges[ridge].top, qh.ridges[ridge].bottom);
    crate::qset_r::qh_setdel(qh.facets[top].ridges.as_mut(), ridge);
    crate::qset_r::qh_setdel(qh.facets[bottom].ridges.as_mut(), ridge);
    crate::poly2_r::qh_delridge(qh, ridge);
}

/// `qh_mergeneighbors(qh, facet1, facet2)` (merge_r.c 3622-3649): facet1's neighbors become facet2's (a shared
/// neighbor drops facet1, keeping a new facet's horizon first; a simplicial shared neighbor gets its ridges first),
/// and the two drop each other.
pub fn qh_mergeneighbors(qh: &mut QhT, facet1: FacetId, facet2: FacetId) {
    qh.visit_id += 1;
    for neighbor in qh.facets[facet2].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default() {
        qh.facets[neighbor].visitid = qh.visit_id;
    }
    for neighbor in qh.facets[facet1].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default() {
        if qh.facets[neighbor].visitid == qh.visit_id {
            if qh.facets[neighbor].simplicial {
                qh_makeridges(qh, neighbor); // is degen, needs ridges
            }
            let first = qh.facets[neighbor].neighbors.as_ref().map_or(0, |s| s.e[0]);
            if first != facet1 {
                // keep newfacet->horizon
                crate::qset_r::qh_setdel(qh.facets[neighbor].neighbors.as_mut(), facet1);
            } else {
                crate::qset_r::qh_setdel(qh.facets[neighbor].neighbors.as_mut(), facet2);
                crate::qset_r::qh_setreplace(qh.facets[neighbor].neighbors.as_mut().expect("neighbors"), facet1, facet2);
            }
        } else if neighbor != facet2 {
            let mut nb = qh.facets[facet2].neighbors.take();
            crate::qset_r::qh_setappend(&mut qh.qhmem, &mut nb, neighbor);
            qh.facets[facet2].neighbors = nb;
            crate::qset_r::qh_setreplace(qh.facets[neighbor].neighbors.as_mut().expect("neighbors"), facet1, facet2);
        }
    }
    crate::qset_r::qh_setdel(qh.facets[facet1].neighbors.as_mut(), facet2); // here for makeridges
    crate::qset_r::qh_setdel(qh.facets[facet2].neighbors.as_mut(), facet1);
}

/// `qh_mergeridges(qh, facet1, facet2)` (merge_r.c 3670-3692): deletes the ridges between the two facets
/// (qh_delridge_merge) and moves facet1's other ridges to facet2 (no longer simplicial on that side).
pub fn qh_mergeridges(qh: &mut QhT, facet1: FacetId, facet2: FacetId) {
    let mut k = 0usize;
    loop {
        let Some(set) = qh.facets[facet2].ridges.as_ref() else { break };
        let ridge = set.e[k];
        if ridge == 0 {
            break;
        }
        if qh.ridges[ridge].top == facet1 || qh.ridges[ridge].bottom == facet1 {
            // ridge.nonconvex is irrelevant due to merge
            qh_delridge_merge(qh, ridge); // ridgep--: repeat with the next ridge, now at k
        } else {
            k += 1;
        }
    }
    for ridge in qh.facets[facet1].ridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
        if qh.ridges[ridge].top == facet1 {
            qh.ridges[ridge].top = facet2;
            qh.ridges[ridge].simplicialtop = false;
        } else {
            // ridge.bottom is facet1
            qh.ridges[ridge].bottom = facet2;
            qh.ridges[ridge].simplicialbot = false;
        }
        let mut r = qh.facets[facet2].ridges.take();
        crate::qset_r::qh_setappend(&mut qh.qhmem, &mut r, ridge);
        qh.facets[facet2].ridges = r;
    }
}

/// `qh_mergevertex_del(qh, vertex, facet1, facet2)` (merge_r.c 3852-3862): deletes vertex from facet2 and puts it
/// on qh.del_vertices.
pub fn qh_mergevertex_del(qh: &mut QhT, vertex: crate::libqhull_r::VertexId, _facet1: FacetId, facet2: FacetId) {
    crate::qset_r::qh_setdelsorted(qh.facets[facet2].vertices.as_mut(), vertex);
    qh.vertices[vertex].deleted = true;
    crate::qset_r::qh_setappend(&mut qh.qhmem, &mut qh.del_vertices, vertex);
}

/// `qh_mergevertex_neighbors(qh, facet1, facet2)` (merge_r.c 3878-3900): in the neighbors of facet1's vertices,
/// facet1 becomes facet2 (or is dropped for a vertex of facet2, marked by qh.vertex_visit; one left with a single
/// neighbor is deleted, qh_mergevertex_del). Trace output is not kept.
pub fn qh_mergevertex_neighbors(qh: &mut QhT, facet1: FacetId, facet2: FacetId) {
    for vertex in qh.facets[facet1].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
        if qh.vertices[vertex].visitid != qh.vertex_visit {
            crate::qset_r::qh_setreplace(qh.vertices[vertex].neighbors.as_mut().expect("neighbors"), facet1, facet2);
        } else {
            crate::qset_r::qh_setdel(qh.vertices[vertex].neighbors.as_mut(), facet1);
            let second = qh.vertices[vertex].neighbors.as_ref().map_or(0, |s| s.e[1]); // SETsecond_
            if second == 0 {
                qh_mergevertex_del(qh, vertex, facet1, facet2);
            }
        }
    }
}

/// `qh_mergevertices(qh, vertices1, vertices2)` (merge_r.c 3916-3946): merges the vertex set of facet1 into
/// facet2's (both sorted by decreasing id); more than size1 + size2 - hull_dim + 1 vertices ends qhull (a panic).
pub fn qh_mergevertices(qh: &mut QhT, facet1: FacetId, facet2: FacetId) {
    let v1 = qh.facets[facet1].vertices.as_ref().map(|s| s.elements()).unwrap_or_default();
    let v2 = qh.facets[facet2].vertices.as_ref().map(|s| s.elements()).unwrap_or_default();
    let newsize = v1.len() as i32 + v2.len() as i32 - qh.hull_dim + 1;
    let mut mergedvertices = Some(crate::qset_r::qh_settemp(&mut qh.qhmem, newsize));
    let id = |qh: &QhT, v: usize| qh.vertices[v].id;
    let mut k2 = 0usize;
    for &vertex in &v1 {
        if k2 >= v2.len() || id(qh, vertex) > id(qh, v2[k2]) {
            crate::qset_r::qh_setappend(&mut qh.qhmem, &mut mergedvertices, vertex);
        } else {
            while k2 < v2.len() && id(qh, v2[k2]) > id(qh, vertex) {
                crate::qset_r::qh_setappend(&mut qh.qhmem, &mut mergedvertices, v2[k2]);
                k2 += 1;
            }
            if k2 >= v2.len() || id(qh, v2[k2]) < id(qh, vertex) {
                crate::qset_r::qh_setappend(&mut qh.qhmem, &mut mergedvertices, vertex);
            } else {
                crate::qset_r::qh_setappend(&mut qh.qhmem, &mut mergedvertices, v2[k2]);
                k2 += 1;
            }
        }
    }
    while k2 < v2.len() {
        crate::qset_r::qh_setappend(&mut qh.qhmem, &mut mergedvertices, v2[k2]);
        k2 += 1;
    }
    if newsize < crate::qset_r::qh_setsize(mergedvertices.as_ref()) {
        panic!("qhull internal error (qh_mergevertices): facets did not share a ridge");
    }
    let mut old = qh.facets[facet2].vertices.take();
    crate::qset_r::qh_setfree(&mut qh.qhmem, &mut old);
    qh.facets[facet2].vertices = mergedvertices;
    crate::qset_r::qh_settemppop(&mut qh.qhmem);
}

/// `qh_newvertices(qh, vertices)` (merge_r.c 4133-4142): moves each vertex of the set that is not new to the end of
/// qh.vertex_list (qh.newvertex_list).
pub fn qh_newvertices(qh: &mut QhT, vertices: &[crate::libqhull_r::VertexId]) {
    for &vertex in vertices {
        if !qh.vertices[vertex].newfacet {
            crate::poly_r::qh_removevertex(qh, vertex);
            crate::poly_r::qh_appendvertex(qh, vertex);
        }
    }
}
