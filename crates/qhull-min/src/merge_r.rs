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
fn qsort_merges(qh: &mut QhT, set: &mut crate::qset_r::SetT, n: usize, cmp: fn(&QhT, usize, usize) -> i32) {
    if n >= 7 && (0..n).any(|a| (a + 1..n).any(|b| cmp(qh, set.e[a], set.e[b]) < 0 && cmp(qh, set.e[b], set.e[a]) < 0)) {
        qh.qsort_ties += 1; // equal keys: the C library's order is not reproduced
    }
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

/// `qh_MAXnummerge` (libqhull_r.h 321): 2^9-1, the limit of f.nummerge.
pub const QH_MAXNUMMERGE: u32 = 511;

/// `qh_appendvertexmerge(qh, vertex, destination, mergetype, distance, ridge1, ridge2)` (merge_r.c 510-548): a vertex
/// merge on qh.vertex_mergeset; MRGvertices needs two distinct ridges (else qhull ends, a panic).
pub fn qh_appendvertexmerge(
    qh: &mut QhT,
    vertex: crate::libqhull_r::VertexId,
    destination: crate::libqhull_r::VertexId,
    mergetype: i32,
    distance: RealT,
    ridge1: crate::libqhull_r::RidgeId,
    ridge2: crate::libqhull_r::RidgeId,
) {
    if qh.vertex_mergeset.is_none() {
        panic!("qhull internal error (qh_appendvertexmerge): expecting temp set defined for qh.vertex_mergeset.  Got NULL");
    }
    let merge = qh.merges.len(); // qh_memalloc_
    qh.merges.push(MergeT { angle: QH_ANGLENONE, distance, facet1: 0, facet2: 0, vertex1: vertex, vertex2: destination, ridge1, ridge2, mergetype });
    if mergetype == MRGVERTICES && (ridge1 == 0 || ridge2 == 0 || ridge1 == ridge2) {
        panic!("qhull internal error (qh_appendvertexmerge): expecting two distinct ridges for MRGvertices.");
    }
    crate::qset_r::qh_setappend(&mut qh.qhmem, &mut qh.vertex_mergeset, merge);
}

/// `qh_findbest_ridgevertex(qh, ridge, pinchedp, distp)` (merge_r.c 1308-1316): the closest pair of the ridge's
/// vertices (qh_vertex_bestdist2): (best vertex, pinched vertex, distance).
pub fn qh_findbest_ridgevertex(qh: &QhT, coords: &[RealT], ridge: crate::libqhull_r::RidgeId) -> (crate::libqhull_r::VertexId, crate::libqhull_r::VertexId, RealT) {
    let (dist, bestvertex, pinched) = crate::geom2_r::qh_vertex_bestdist2(qh, coords, qh.ridges[ridge].vertices.as_ref().expect("vertices"));
    (bestvertex, pinched, dist)
}

/// `qh_maybe_duplicateridge(qh, ridgeA)` (merge_r.c 2285-2320): a ridge of a merged non-simplicial neighbor of ridgeA
/// with ridgeA's vertices becomes a vertex merge (MRGvertices) of its closest vertex pair.
pub fn qh_maybe_duplicateridge(qh: &mut QhT, coords: &[RealT], ridge_a: crate::libqhull_r::RidgeId) {
    if qh.hull_dim < 3 {
        return;
    }
    let last = (qh.hull_dim - 2) as usize;
    for i in 0..2 {
        let neighbor = if i == 0 { qh.ridges[ridge_a].top } else { qh.ridges[ridge_a].bottom };
        if !qh.facets[neighbor].simplicial && qh.facets[neighbor].nummerge > 0 {
            // skip degenerate neighbors with both new and old vertices that will be merged
            for ridge in qh.facets[neighbor].ridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
                let (rv, ra) = (qh.ridges[ridge].vertices.as_ref().expect("vertices"), qh.ridges[ridge_a].vertices.as_ref().expect("vertices"));
                if ridge != ridge_a && rv.e[0] == ra.e[0] && rv.e[last] == ra.e[last] {
                    let k = (1..last).find(|&k| rv.e[k] != ra.e[k]).unwrap_or(last);
                    if k == last {
                        let (vertex, pinched, dist) = qh_findbest_ridgevertex(qh, coords, ridge);
                        qh_appendvertexmerge(qh, pinched, vertex, MRGVERTICES, dist, ridge_a, ridge);
                        qh.ridges[ridge].mergevertex = true; // disables check for duplicate vertices in qh_checkfacet
                        qh.ridges[ridge_a].mergevertex = true;
                    }
                }
            }
        }
    }
}

/// `qh_maybe_duplicateridges(qh, facet)` (merge_r.c 2341-2392): with 'Q15', two ridges of facet with the same vertices
/// become a vertex merge (MRGvertices) of their closest vertex pair, skipping neighbors that will merge.
pub fn qh_maybe_duplicateridges(qh: &mut QhT, coords: &[RealT], facet: FacetId) {
    if qh.hull_dim < 3 || !qh.CHECKduplicates {
        return;
    }
    let last_v = (qh.hull_dim - 2) as usize;
    let ridges = qh.facets[facet].ridges.as_ref().map(|s| s.elements()).unwrap_or_default();
    let will_merge = |qh: &QhT, r: usize| {
        let rr = &qh.ridges[r];
        let other = if rr.top == facet { rr.bottom } else { rr.top };
        let o = &qh.facets[other];
        o.degenerate || o.redundant || o.dupridge || o.flipped
    };
    let ridge_n = ridges.len();
    for ridge_i in 0..ridge_n {
        let ridge = ridges[ridge_i];
        if will_merge(qh, ridge) {
            continue;
        }
        for &ridge2 in ridges.iter().take(ridge_n).skip(ridge_i + 1) {
            if will_merge(qh, ridge2) {
                continue;
            }
            let (rv, r2v) = (qh.ridges[ridge].vertices.as_ref().expect("vertices"), qh.ridges[ridge2].vertices.as_ref().expect("vertices"));
            // optimize qh_setequal(ridge->vertices, ridge2->vertices)
            if rv.e[last_v] == r2v.e[last_v] && rv.e[0] == r2v.e[0] {
                let k = (1..last_v).find(|&k| rv.e[k] != r2v.e[k]).unwrap_or(last_v);
                if k == last_v {
                    let (vertex, pinched, dist) = qh_findbest_ridgevertex(qh, coords, ridge);
                    qh_appendvertexmerge(qh, pinched, vertex, MRGVERTICES, dist, ridge, ridge2);
                    qh.ridges[ridge].mergevertex = true; // disables check for duplicate vertices in qh_checkfacet
                    qh.ridges[ridge2].mergevertex = true;
                }
            }
        }
    }
}

/// `qh_degen_redundant_facet(qh, facet)` (merge_r.c 973-1001): a non-flipped facet whose vertices are all in a
/// non-flipped neighbor is appended as MRGredundant into it; else one with fewer than hull_dim neighbors as MRGdegen.
pub fn qh_degen_redundant_facet(qh: &mut QhT, facet: FacetId) {
    if qh.facets[facet].flipped {
        return;
    }
    for neighbor in qh.facets[facet].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default() {
        if qh.facets[neighbor].flipped {
            continue; // disallow merge of non-flipped into flipped, neighbor will be merged later
        }
        if qh.facets[neighbor].visible {
            panic!("qhull internal error (qh_degen_redundant_facet): facet f{} has deleted neighbor f{} (qh.visible_list)", qh.facets[facet].id, qh.facets[neighbor].id);
        }
        qh.vertex_visit += 1;
        for vertex in qh.facets[neighbor].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
            qh.vertices[vertex].visitid = qh.vertex_visit;
        }
        let all = qh.facets[facet].vertices.as_ref().map(|s| s.elements()).unwrap_or_default().into_iter().all(|v| qh.vertices[v].visitid == qh.vertex_visit);
        if all {
            qh_appendmergeset(qh, facet, neighbor, MRGREDUNDANT, 0.0, 1.0);
            return;
        }
    }
    if crate::qset_r::qh_setsize(qh.facets[facet].neighbors.as_ref()) < qh.hull_dim {
        qh_appendmergeset(qh, facet, facet, MRGDEGEN, 0.0, 1.0);
    }
}

/// `qh_mergefacet2d(qh, facet1, facet2)` (merge_r.c 3545-3604): in 2-d, facet2 takes facet1's other vertex and
/// neighbor (vertices kept sorted, toporient flipped as needed), and that neighbor points to facet2.
pub fn qh_mergefacet2d(qh: &mut QhT, facet1: FacetId, facet2: FacetId) {
    let fv = |qh: &QhT, f: usize, k: usize| qh.facets[f].vertices.as_ref().expect("vertices").e[k];
    let fnb = |qh: &QhT, f: usize, k: usize| qh.facets[f].neighbors.as_ref().expect("neighbors").e[k];
    let (vertex1a, vertex1b, vertex2a, vertex2b) = (fv(qh, facet1, 0), fv(qh, facet1, 1), fv(qh, facet2, 0), fv(qh, facet2, 1));
    let (neighbor1a, neighbor1b, neighbor2a, neighbor2b) = (fnb(qh, facet1, 0), fnb(qh, facet1, 1), fnb(qh, facet2, 0), fnb(qh, facet2, 1));
    let (vertex_a, vertex_b, neighbor_a, neighbor_b) = if vertex1a == vertex2a {
        (vertex1b, vertex2b, neighbor2a, neighbor1a)
    } else if vertex1a == vertex2b {
        (vertex1b, vertex2a, neighbor2b, neighbor1a)
    } else if vertex1b == vertex2a {
        (vertex1a, vertex2b, neighbor2a, neighbor1b)
    } else {
        // 1B == 2B
        (vertex1a, vertex2a, neighbor2b, neighbor1b)
    };
    // vertexB always from facet2, neighborB always from facet1
    if qh.vertices[vertex_a].id > qh.vertices[vertex_b].id {
        let vs = qh.facets[facet2].vertices.as_mut().expect("vertices");
        vs.e[0] = vertex_a;
        vs.e[1] = vertex_b;
        if vertex_b == vertex2a {
            qh.facets[facet2].toporient = !qh.facets[facet2].toporient;
        }
        let ns = qh.facets[facet2].neighbors.as_mut().expect("neighbors");
        ns.e[0] = neighbor_a;
        ns.e[1] = neighbor_b;
    } else {
        let vs = qh.facets[facet2].vertices.as_mut().expect("vertices");
        vs.e[0] = vertex_b;
        vs.e[1] = vertex_a;
        if vertex_b == vertex2b {
            qh.facets[facet2].toporient = !qh.facets[facet2].toporient;
        }
        let ns = qh.facets[facet2].neighbors.as_mut().expect("neighbors");
        ns.e[0] = neighbor_b;
        ns.e[1] = neighbor_a;
    }
    // qh_makeridges not needed since neighborB is not degenerate
    crate::qset_r::qh_setreplace(qh.facets[neighbor_b].neighbors.as_mut().expect("neighbors"), facet1, facet2);
}

/// `qh_mergesimplex(qh, facet1, facet2, mergeapex)` (merge_r.c 3738-3836): merges simplicial facet1 into facet2:
/// facet2 gains the vertex of facet1 opposite facet2 (its apex with mergeapex), the vertex neighbors are updated
/// (a vertex left with one neighbor is deleted), the shared ridges are deleted and facet1's other ridges and
/// neighbors move to facet2.
pub fn qh_mergesimplex(qh: &mut QhT, facet1: FacetId, facet2: FacetId, mergeapex: bool) {
    let mut isnew = false;
    let opposite;
    if mergeapex {
        opposite = qh.facets[facet1].vertices.as_ref().expect("vertices").e[0]; // apex is opposite facet2, the last vertex id
        if !qh.facets[facet2].newfacet {
            let vs = qh.facets[facet2].vertices.as_ref().map(|s| s.elements()).unwrap_or_default();
            qh_newvertices(qh, &vs); // apex, the first vertex, is already new
        }
        if qh.facets[facet2].vertices.as_ref().map_or(0, |s| s.e[0]) != opposite {
            let mut vs = qh.facets[facet2].vertices.take();
            crate::qset_r::qh_setaddnth(&mut qh.qhmem, &mut vs, 0, opposite);
            qh.facets[facet2].vertices = vs;
            isnew = true;
        }
    } else {
        let v1 = qh.facets[facet1].vertices.as_ref().map(|s| s.elements()).unwrap_or_default();
        for &vertex in &v1 {
            qh.vertices[vertex].seen = false;
        }
        for ridge in qh.facets[facet1].ridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
            let r = &qh.ridges[ridge];
            let other = if r.top == facet1 { r.bottom } else { r.top };
            if other == facet2 {
                for vertex in r.vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
                    qh.vertices[vertex].seen = true;
                    qh.vertices[vertex].delridge = true;
                }
                break;
            }
        }
        // must occur; NULL (0) past the end as the C loop leaves it
        opposite = v1.iter().copied().find(|&v| !qh.vertices[v].seen).unwrap_or(0);
        isnew = crate::poly2_r::qh_addfacetvertex(qh, facet2, opposite);
        if !qh.facets[facet2].newfacet {
            let vs = qh.facets[facet2].vertices.as_ref().map(|s| s.elements()).unwrap_or_default();
            qh_newvertices(qh, &vs);
        } else if !qh.vertices[opposite].newfacet {
            crate::poly_r::qh_removevertex(qh, opposite);
            crate::poly_r::qh_appendvertex(qh, opposite);
        }
    }
    for vertex in qh.facets[facet1].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
        if vertex == opposite && isnew {
            crate::qset_r::qh_setreplace(qh.vertices[vertex].neighbors.as_mut().expect("neighbors"), facet1, facet2);
        } else {
            crate::qset_r::qh_setdel(qh.vertices[vertex].neighbors.as_mut(), facet1);
            if qh.vertices[vertex].neighbors.as_ref().map_or(0, |s| s.e[1]) == 0 {
                qh_mergevertex_del(qh, vertex, facet1, facet2);
            }
        }
    }
    qh.visit_id += 1;
    for neighbor in qh.facets[facet2].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default() {
        qh.facets[neighbor].visitid = qh.visit_id;
    }
    let mut k = 0usize;
    loop {
        let Some(set) = qh.facets[facet1].ridges.as_ref() else { break };
        let ridge = set.e[k];
        if ridge == 0 {
            break;
        }
        let r = &qh.ridges[ridge];
        let otherfacet = if r.top == facet1 { r.bottom } else { r.top };
        if otherfacet == facet2 {
            // ridge.nonconvex is irrelevant due to merge
            qh_delridge_merge(qh, ridge); // ridgep--: repeat with the next ridge, now at k
            crate::qset_r::qh_setdel(qh.facets[facet2].neighbors.as_mut(), facet1); // a simplicial facet may have duplicate neighbors
            continue;
        } else if qh.facets[otherfacet].dupridge && crate::qset_r::qh_setin(qh.facets[otherfacet].neighbors.as_ref(), facet1) == 0 {
            panic!(
                "qhull topology error (qh_mergesimplex): f{} is a dupridge of f{}, cannot merge f{} into f{}",
                qh.facets[facet1].id,
                qh.facets[otherfacet].id,
                qh.facets[facet1].id,
                qh.facets[facet2].id
            );
        } else {
            let mut fr = qh.facets[facet2].ridges.take();
            crate::qset_r::qh_setappend(&mut qh.qhmem, &mut fr, ridge);
            qh.facets[facet2].ridges = fr;
            if qh.facets[otherfacet].visitid != qh.visit_id {
                let mut nb = qh.facets[facet2].neighbors.take();
                crate::qset_r::qh_setappend(&mut qh.qhmem, &mut nb, otherfacet);
                qh.facets[facet2].neighbors = nb;
                crate::qset_r::qh_setreplace(qh.facets[otherfacet].neighbors.as_mut().expect("neighbors"), facet1, facet2);
                qh.facets[otherfacet].visitid = qh.visit_id;
            } else {
                if qh.facets[otherfacet].simplicial {
                    qh_makeridges(qh, otherfacet); // is degen, needs ridges
                }
                if qh.facets[otherfacet].neighbors.as_ref().map_or(0, |s| s.e[0]) == facet1 {
                    // keep new, otherfacet->neighbors->horizon
                    crate::qset_r::qh_setdel(qh.facets[otherfacet].neighbors.as_mut(), facet2);
                    crate::qset_r::qh_setreplace(qh.facets[otherfacet].neighbors.as_mut().expect("neighbors"), facet1, facet2);
                } else {
                    // facet2 is already a neighbor of otherfacet, by f.visitid
                    crate::qset_r::qh_setdel(qh.facets[otherfacet].neighbors.as_mut(), facet1);
                }
            }
            if qh.ridges[ridge].top == facet1 {
                // wait until after qh_makeridges
                qh.ridges[ridge].top = facet2;
                qh.ridges[ridge].simplicialtop = false;
            } else {
                qh.ridges[ridge].bottom = facet2;
                qh.ridges[ridge].simplicialbot = false;
            }
        }
        k += 1;
    }
}

/// `qh_tracemerging(qh)` (merge_r.c 5351-5371): the progress report of merging ('TFn'); only qh.mergereport is kept
/// (the report is printed only).
pub fn qh_tracemerging(qh: &mut QhT) {
    qh.mergereport = qh.ztotmerge;
}

/// `qh_tracemerge(qh, facet1, facet2, mergetype)` (merge_r.c 5296-5333): with 'Tc' (or tracing), checks facet2
/// (qh_checkfacet, newmerge); the trace vertex and facet are checked when set. Printing is not kept.
pub fn qh_tracemerge(qh: &mut QhT, _facet1: FacetId, facet2: FacetId, _mergetype: i32) {
    if qh.tracevertex != 0 && !qh.vertices[qh.tracevertex].deleted {
        let tv = qh.tracevertex;
        crate::poly2_r::qh_checkvertex(qh, tv, true);
    }
    if qh.tracefacet != 0 && !qh.facets[qh.tracefacet].normal.is_empty() && !qh.facets[qh.tracefacet].visible {
        let tf = qh.tracefacet;
        crate::poly2_r::qh_checkfacet(qh, tf, true);
    }
    if qh.CHECKfrequently || qh.IStracing >= 4 {
        // can't check polygon here
        crate::poly2_r::qh_checkfacet(qh, facet2, true);
    }
}

/// `qh_mergefacet(qh, facet1, facet2, mergetype, mindist, maxdist, mergeapex)` (merge_r.c 3362-3520): merges facet1
/// into facet2 (qh_mergesimplex for a simplex in 3-d and up, else neighbors, vertices, ridges and vertex neighbors;
/// qh_mergefacet2d in 2-d), updates max_outside / min_vertex from the merge's distances, moves facet2 to the end of
/// qh.facet_list as a new facet, tests its neighbors for redundant / degenerate merges (except
/// MRGcoplanarhorizon) and deletes facet1 (qh_willdelete). A wide merge without 'Q12', a self or visible merge, or
/// too few facets ends qhull (a panic). Traces are not printed.
pub fn qh_mergefacet(qh: &mut QhT, coords: &[RealT], facet1: FacetId, facet2: FacetId, mergetype: i32, dists: Option<(RealT, RealT)>, mergeapex: bool) {
    if qh.facets[facet1].tricoplanar || qh.facets[facet2].tricoplanar {
        if !qh.TRInormals {
            panic!(
                "qhull internal error (qh_mergefacet): merge f{} into f{} for mergetype {mergetype} does not work for tricoplanar facets.  Use option 'Q11'",
                qh.facets[facet1].id,
                qh.facets[facet2].id
            );
        }
        if qh.facets[facet2].tricoplanar {
            qh.facets[facet2].tricoplanar = false;
            qh.facets[facet2].keepcentrum = false;
        }
    }
    qh.ztotmerge += 1; // zzinc_(Ztotmerge)
    if qh.REPORTfreq2 != 0 && qh.POSTmerging && qh.ztotmerge > qh.mergereport + qh.REPORTfreq2 {
        qh_tracemerging(qh);
    }
    let mut traceonce = false;
    let mut tracerestore = 0;
    if qh.build_cnt >= qh.RERUN {
        if let Some((mindist, maxdist)) = dists.filter(|&(mn, mx)| -mn > qh.TRACEdist || mx > qh.TRACEdist) {
            let _ = (mindist, maxdist);
            tracerestore = 0;
            qh.IStracing = qh.TRACElevel;
            traceonce = true;
        } else if facet1 == qh.tracefacet || facet2 == qh.tracefacet {
            tracerestore = qh.IStracing;
            qh.IStracing = 4;
            traceonce = true;
        }
    }
    if let (false, Some((mindist, maxdist))) = (qh.ALLOWwide, dists) {
        let mut mintwisted = crate::geom2_r::QH_WIDEMAXOUTSIDE * qh.ONEmerge; // same as qh_merge_twisted and qh_check_maxout
        crate::geom_r::maximize_(&mut mintwisted, qh.facets[facet1].maxoutside);
        crate::geom_r::maximize_(&mut mintwisted, qh.facets[facet2].maxoutside);
        if maxdist > mintwisted || -mindist > mintwisted {
            let vertexdist = crate::geom2_r::qh_vertex_bestdist(qh, coords, qh.facets[facet1].vertices.as_ref().expect("vertices"));
            let kind = if vertexdist > mintwisted { "" } else { "pinched " };
            panic!(
                "qhull precision error (qh_mergefacet): wide merge for {kind}facet f{} into f{} for mergetype {mergetype}.  maxdist {maxdist} mindist {mindist} vertexdist {vertexdist}  Allow with 'Q12' (allow-wide)",
                qh.facets[facet1].id,
                qh.facets[facet2].id
            );
        }
    }
    if facet1 == facet2 || qh.facets[facet1].visible || qh.facets[facet2].visible {
        panic!(
            "qhull internal error (qh_mergefacet): either f{} and f{} are the same or one is a visible facet, mergetype {mergetype}",
            qh.facets[facet1].id,
            qh.facets[facet2].id
        );
    }
    if qh.num_facets - qh.num_visible <= qh.hull_dim + 1 {
        panic!("qhull topology error: Only {} facets remain.  The input is too degenerate or the convexity constraints are too strong.", qh.hull_dim + 1);
    }
    if !qh.VERTEXneighbors {
        crate::poly2_r::qh_vertexneighbors(qh);
    }
    qh_makeridges(qh, facet1);
    qh_makeridges(qh, facet2);
    if let Some((mindist, maxdist)) = dists {
        crate::geom_r::maximize_(&mut qh.max_outside, maxdist);
        crate::geom_r::maximize_(&mut qh.max_vertex, maxdist);
        crate::geom_r::maximize_(&mut qh.facets[facet2].maxoutside, maxdist); // qh_MAXoutside
        crate::geom_r::minimize_(&mut qh.min_vertex, mindist);
        if !qh.facets[facet2].keepcentrum && (maxdist > qh.WIDEfacet || mindist < -qh.WIDEfacet) {
            qh.facets[facet2].keepcentrum = true;
        }
    }
    let nummerge = qh.facets[facet1].nummerge + qh.facets[facet2].nummerge + 1;
    qh.facets[facet2].nummerge = if nummerge >= QH_MAXNUMMERGE { QH_MAXNUMMERGE } else { nummerge };
    qh.facets[facet2].newmerge = true;
    qh.facets[facet2].dupridge = false;
    qh_updatetested(qh, facet1, facet2);
    if qh.hull_dim > 2 && crate::qset_r::qh_setsize(qh.facets[facet1].vertices.as_ref()) == qh.hull_dim {
        qh_mergesimplex(qh, facet1, facet2, mergeapex);
    } else {
        qh.vertex_visit += 1;
        for vertex in qh.facets[facet2].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
            qh.vertices[vertex].visitid = qh.vertex_visit;
        }
        if qh.hull_dim == 2 {
            qh_mergefacet2d(qh, facet1, facet2);
        } else {
            qh_mergeneighbors(qh, facet1, facet2);
            qh_mergevertices(qh, facet1, facet2);
        }
        qh_mergeridges(qh, facet1, facet2);
        qh_mergevertex_neighbors(qh, facet1, facet2);
        if !qh.facets[facet2].newfacet {
            let vs = qh.facets[facet2].vertices.as_ref().map(|s| s.elements()).unwrap_or_default();
            qh_newvertices(qh, &vs);
        }
    }
    // statistics by facet2's coplanarhorizon / newfacet (zinc_ only)
    crate::poly_r::qh_removefacet(qh, facet2); // append as a newfacet to end of qh->facet_list
    crate::poly_r::qh_appendfacet(qh, facet2);
    qh.facets[facet2].newfacet = true;
    qh.facets[facet2].tested = false;
    qh_tracemerge(qh, facet1, facet2, mergetype);
    if traceonce {
        qh.IStracing = tracerestore;
    }
    if mergetype != MRGCOPLANARHORIZON {
        qh_test_redundant_neighbors(qh, facet2);
        qh_test_degen_neighbors(qh, facet1); // after qh_test_redundant_neighbors, before qh_willdelete clears facet1.neighbors
        qh_degen_redundant_facet(qh, facet2); // may occur in qh_merge_pinchedvertices
        qh_maybe_duplicateridges(qh, coords, facet2);
    }
    qh_willdelete(qh, facet1, facet2);
}

/// `qh_BESTcentrum` (user_r.h 661): if > 2*dim+n vertices, qh_findbestneighbor tests centrums (faster)
pub const QH_BESTCENTRUM: i32 = 20;
/// `qh_BESTcentrum2` (user_r.h 662): if qh_BESTcentrum2 * DIM3 + BESTcentrum < #vertices tests centrums
pub const QH_BESTCENTRUM2: i32 = 2;
/// `qh_BESTnonconvex` (user_r.h 673): if > dim+n neighbors, qh_findbestneighbor tests nonconvex ridges
pub const QH_BESTNONCONVEX: i32 = 15;
/// `qh_RATIOtwisted` (user_r.h 874): maximum ratio for a twisted merge
pub const QH_RATIOTWISTED: RealT = 20.0;
/// `qh_DIMreduceBuild` (user_r.h 700): max dimension for vertex reduction during build
pub const QH_DIMREDUCEBUILD: i32 = 5;
/// `qh_MAXnewmerges` (user_r.h 777): if >n newmerges, qh_merge_nonconvex calls qh_reducevertices_centrums
pub const QH_MAXNEWMERGES: i32 = 2;

/// `TRACEmerge`: start tracing at the merge before qh.TRACEmerge (`qh->qhmem.IStracing= qh->IStracing= qh->TRACElevel`).
fn trace_merge_start(qh: &mut QhT) {
    if qh.TRACEmerge - 1 == qh.ztotmerge {
        qh.IStracing = qh.TRACElevel;
        qh.qhmem.IStracing = qh.TRACElevel;
    }
}

/// `FORALLsame_cycle_(newfacet)` (poly_r.h 138-140): the facets of a samecycle, from newfacet->f.samecycle along
/// f.samecycle, ending with newfacet itself.
fn same_cycle(qh: &QhT, cycle: FacetId) -> Vec<FacetId> {
    let mut v = Vec::new();
    let mut same = qh.facets[cycle].f as usize;
    while same != 0 {
        v.push(same);
        same = if same == cycle { 0 } else { qh.facets[same].f as usize };
    }
    v
}

/// `qh_infiniteloop(qh, facet)` (global_r.c): qhull ends (a panic).
fn qh_infiniteloop(qh: &QhT, facet: FacetId) -> ! {
    panic!("qhull internal error (qh_infiniteloop): potential infinite loop detected.  If visible, f.replace.  If newfacet, f.samecycle (f{})", if facet == 0 { 0 } else { qh.facets[facet].id });
}

/// `qh_basevertices(qh, samecycle)` (merge_r.c 568-590): a temporary set of the vertices of the samecycle (except
/// mergeridge facets) other than its apex, with v.seen cleared; bumps qh.vertex_visit.
pub fn qh_basevertices(qh: &mut QhT, samecycle: FacetId) -> crate::qset_r::SetT {
    let t = qh.TEMPsize;
    let mut vertices = Some(crate::qset_r::qh_settemp(&mut qh.qhmem, t));
    let apex = qh.facets[samecycle].vertices.as_ref().expect("vertices").e[0];
    qh.vertex_visit += 1;
    qh.vertices[apex].visitid = qh.vertex_visit;
    for same in same_cycle(qh, samecycle) {
        if qh.facets[same].mergeridge {
            continue;
        }
        for vertex in qh.facets[same].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
            if qh.vertices[vertex].visitid != qh.vertex_visit {
                crate::qset_r::qh_setappend(&mut qh.qhmem, &mut vertices, vertex);
                qh.vertices[vertex].visitid = qh.vertex_visit;
                qh.vertices[vertex].seen = false;
            }
        }
    }
    vertices.expect("vertices")
}

/// `qh_findbest_test(qh, testcentrum, facet, neighbor, bestfacet, distp, mindistp, maxdistp)` (merge_r.c 1336-1370):
/// keeps neighbor as the best facet if facet's vertices (or its centrum, times hull_dim) are closer to it.
#[allow(clippy::too_many_arguments)]
pub fn qh_findbest_test(qh: &mut QhT, coords: &[RealT], testcentrum: bool, facet: FacetId, neighbor: FacetId, bestfacet: &mut FacetId, distp: &mut RealT, mindistp: &mut RealT, maxdistp: &mut RealT) {
    if qh.facets[facet].flipped && qh.facets[neighbor].flipped && *bestfacet != 0 && !qh.facets[*bestfacet].flipped {
        return; // do not merge flipped into flipped facets
    }
    let (dist, mindist, maxdist);
    if testcentrum {
        let c = qh.facets[facet].center.clone().expect("center");
        let mut d = crate::geom_r::qh_distplane(qh, &c, 0, neighbor);
        d *= qh.hull_dim as RealT; // estimate furthest vertex
        if d < 0.0 {
            maxdist = 0.0;
            mindist = d;
            d = -d;
        } else {
            mindist = 0.0;
            maxdist = d;
        }
        dist = d;
    } else {
        let (d, mn, mx) = crate::geom_r::qh_getdistance(qh, coords, facet, neighbor);
        dist = d;
        mindist = mn;
        maxdist = mx;
    }
    if dist < *distp {
        *bestfacet = neighbor;
        *mindistp = mindist;
        *maxdistp = maxdist;
        *distp = dist;
    }
}

/// `qh_findbestneighbor(qh, facet, distp, mindistp, maxdistp)` (merge_r.c 1391-1440): the neighbor to merge facet
/// into: over the nonconvex ridges' neighbors for a facet with many vertices, else over all neighbors, by the
/// vertices' distances (the centrum's for many vertices, then the vertices' distances to the best);
/// (best, dist, mindist, maxdist).
pub fn qh_findbestneighbor(qh: &mut QhT, coords: &[RealT], facet: FacetId) -> (FacetId, RealT, RealT, RealT) {
    let mut bestfacet = 0;
    let mut testcentrum = false;
    let size = crate::qset_r::qh_setsize(qh.facets[facet].vertices.as_ref());
    if qh.CENTERtype == crate::libqhull_r::QH_ASVORONOI {
        panic!("qhull internal error: cannot call qh_findbestneighor for f{} while qh.CENTERtype is qh_ASvoronoi", qh.facets[facet].id);
    }
    let (mut dist, mut mindist, mut maxdist) = (crate::libqhull_r::REAL_MAX, 0.0, 0.0);
    if size > QH_BESTCENTRUM2 * qh.hull_dim + QH_BESTCENTRUM {
        testcentrum = true;
        if qh.facets[facet].center.is_none() {
            let c = crate::geom_r::qh_getcentrum(qh, coords, facet);
            qh.facets[facet].center = Some(std::rc::Rc::new(c));
        }
    }
    if size > qh.hull_dim + QH_BESTNONCONVEX {
        for ridge in qh.facets[facet].ridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
            if qh.ridges[ridge].nonconvex {
                let r = &qh.ridges[ridge];
                let neighbor = if r.top == facet { r.bottom } else { r.top };
                qh_findbest_test(qh, coords, testcentrum, facet, neighbor, &mut bestfacet, &mut dist, &mut mindist, &mut maxdist);
            }
        }
    }
    if bestfacet == 0 {
        for neighbor in qh.facets[facet].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default() {
            qh_findbest_test(qh, coords, testcentrum, facet, neighbor, &mut bestfacet, &mut dist, &mut mindist, &mut maxdist);
        }
    }
    if bestfacet == 0 {
        panic!("qhull internal error (qh_findbestneighbor): no neighbors for f{}", qh.facets[facet].id);
    }
    if testcentrum {
        let (_, mn, mx) = crate::geom_r::qh_getdistance(qh, coords, facet, bestfacet);
        mindist = mn;
        maxdist = mx;
    }
    (bestfacet, dist, mindist, maxdist)
}

/// `qh_merge_nonconvex(qh, facet1, facet2, mergetype)` (merge_r.c 2585-2650): merges whichever of the pair (a new
/// facet first) is closer to its best neighbor ('Q4' keeps an old facet when the new one is ok) into that neighbor.
pub fn qh_merge_nonconvex(qh: &mut QhT, coords: &[RealT], facet1: FacetId, facet2: FacetId, mergetype: i32) {
    if !(MRGCOPLANAR..=MRGCONCAVECOPLANAR).contains(&mergetype) {
        panic!(
            "qhull internal error (qh_merge_nonconvex): expecting mergetype MRGcoplanar..MRGconcavecoplanar.  Got merge f{} and f{} type {mergetype}",
            qh.facets[facet1].id,
            qh.facets[facet2].id
        );
    }
    trace_merge_start(qh);
    let (mut facet1, mut facet2) = (facet1, facet2);
    let bestfacet;
    if !qh.facets[facet1].newfacet {
        bestfacet = facet2; // avoid merging old facet if new is ok
        facet2 = facet1;
        facet1 = bestfacet;
    } else {
        bestfacet = facet1;
    }
    let _ = facet1;
    let (bestneighbor, dist, mindist, maxdist) = qh_findbestneighbor(qh, coords, bestfacet);
    let (neighbor, dist2, mindist2, maxdist2) = qh_findbestneighbor(qh, coords, facet2);
    let (merging, merged, mn, mx);
    if dist < dist2 {
        merging = bestfacet;
        merged = bestneighbor;
        mn = mindist;
        mx = maxdist;
    } else if qh.AVOIDold && !qh.facets[facet2].newfacet && ((mindist >= -qh.MAXcoplanar && maxdist <= qh.max_outside) || dist * 1.5 < dist2) {
        merging = bestfacet;
        merged = bestneighbor;
        mn = mindist;
        mx = maxdist;
    } else {
        merging = facet2;
        merged = neighbor;
        mn = mindist2;
        mx = maxdist2;
    }
    qh_mergefacet(qh, coords, merging, merged, mergetype, Some((mn, mx)), false);
    // caller merges qh_degenredundant; statistics only
}

/// `qh_merge_twisted(qh, facet1, facet2)` (merge_r.c 2737-2786): merges whichever twisted facet is closer to its best
/// neighbor; both too wide (beyond qh_RATIOtwisted * qh.ONEmerge) ends qhull (a panic).
pub fn qh_merge_twisted(qh: &mut QhT, coords: &[RealT], facet1: FacetId, facet2: FacetId) {
    trace_merge_start(qh);
    let (neighbor, dist, mindist, maxdist) = qh_findbestneighbor(qh, coords, facet1);
    let (neighbor2, dist2, mindist2, maxdist2) = qh_findbestneighbor(qh, coords, facet2);
    let mut mintwisted = QH_RATIOTWISTED * qh.ONEmerge;
    crate::geom_r::maximize_(&mut mintwisted, qh.facets[facet1].maxoutside);
    crate::geom_r::maximize_(&mut mintwisted, qh.facets[facet2].maxoutside);
    if dist > mintwisted && dist2 > mintwisted {
        let (bestdist, _, _) = crate::geom2_r::qh_vertex_bestdist2(qh, coords, qh.facets[facet1].vertices.as_ref().expect("vertices"));
        panic!(
            "qhull precision error (qh_merge_twisted): twisted facet f{} too wide to merge into neighbor.  mindist {mindist} maxdist {maxdist} vertexdist {bestdist} neighbor f{} mindist {mindist2} maxdist {maxdist2}",
            qh.facets[facet1].id,
            qh.facets[facet2].id
        );
    }
    let (merging, merged, mn, mx) = if dist < dist2 { (facet1, neighbor, mindist, maxdist) } else { (facet2, neighbor2, mindist2, maxdist2) }; // ignores 'Q4'
    qh_mergefacet(qh, coords, merging, merged, MRGTWISTED, Some((mn, mx)), false);
}

/// `qh_merge_degenredundant(qh)` (merge_r.c 2490-2564): processes qh.degen_mergeset from its end: a redundant facet
/// merges into its (replacement) neighbor, a facet without neighbors is deleted (and vertices left without neighbors),
/// a degenerate one merges into its best neighbor; returns the number of merges.
pub fn qh_merge_degenredundant(qh: &mut QhT, coords: &[RealT]) -> i32 {
    let mut nummerges = 0;
    let t = qh.TEMPsize;
    let mut mergedfacets = Some(crate::qset_r::qh_settemp(&mut qh.qhmem, t));
    loop {
        let merge = crate::qset_r::qh_setdellast(qh.degen_mergeset.as_mut());
        if merge == 0 {
            break;
        }
        let (facet1, facet2, mergetype) = (qh.merges[merge].facet1, qh.merges[merge].facet2, qh.merges[merge].mergetype);
        // qh_memfree(merge)
        if qh.facets[facet1].visible {
            continue;
        }
        qh.facets[facet1].degenerate = false;
        qh.facets[facet1].redundant = false;
        trace_merge_start(qh);
        if mergetype == MRGREDUNDANT {
            let facet3 = crate::poly_r::qh_getreplacement(qh, facet2); // the same facet if !facet2.visible
            if facet3 == 0 {
                panic!("qhull internal error (qh_merge_degenredunant): f{} is redundant but visible f{} has no replacement", qh.facets[facet1].id, qh.facets[facet2].id);
            }
            crate::qset_r::qh_setunique(&mut qh.qhmem, &mut mergedfacets, facet3);
            if facet1 == facet3 {
                continue;
            }
            qh_mergefacet(qh, coords, facet1, facet3, mergetype, None, false);
            // merge distance is already accounted for
            nummerges += 1;
        } else {
            // mergetype == MRGdegen or MRGmirror, other merges may have fixed
            let size = crate::qset_r::qh_setsize(qh.facets[facet1].neighbors.as_ref());
            if size == 0 {
                qh_willdelete(qh, facet1, 0);
                for vertex in qh.facets[facet1].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
                    crate::qset_r::qh_setdel(qh.vertices[vertex].neighbors.as_mut(), facet1);
                    if qh.vertices[vertex].neighbors.as_ref().map_or(0, |s| s.e[0]) == 0 {
                        qh.vertices[vertex].deleted = true;
                        crate::qset_r::qh_setappend(&mut qh.qhmem, &mut qh.del_vertices, vertex);
                    }
                }
                nummerges += 1;
            } else if size < qh.hull_dim {
                let (bestneighbor, _dist, mindist, maxdist) = qh_findbestneighbor(qh, coords, facet1);
                qh_mergefacet(qh, coords, facet1, bestneighbor, mergetype, Some((mindist, maxdist)), false);
                nummerges += 1;
                // Wdegentot / Wdegenmax statistics
            } // else, another merge fixed the degeneracy and redundancy tested
        }
    }
    crate::qset_r::qh_settempfree(&mut qh.qhmem, &mut mergedfacets);
    nummerges
}

/// `qh_getmergeset(qh, facetlist)` (merge_r.c 1698-1749): tests the untested ridges (and nonconvex ones) of the
/// untested facets of facetlist, one ridge per facet-neighbor pair, appending merges (qh_test_appendmerge) and marking
/// nonconvex ridges, then sorts qh.facet_mergeset.
pub fn qh_getmergeset(qh: &mut QhT, coords: &[RealT], facetlist: FacetId) {
    qh.visit_id += 1;
    let mut facet = facetlist;
    while facet != 0 && qh.facets[facet].next != 0 {
        if qh.facets[facet].tested {
            facet = qh.facets[facet].next;
            continue;
        }
        qh.facets[facet].visitid = qh.visit_id;
        for neighbor in qh.facets[facet].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default() {
            qh.facets[neighbor].seen = false;
        }
        // facet must be non-simplicial due to merge to qh.facet_newlist
        for ridge in qh.facets[facet].ridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
            if qh.ridges[ridge].tested && !qh.ridges[ridge].nonconvex {
                continue;
            }
            // if r.tested & r.nonconvex, need to retest and append merge
            let r = &qh.ridges[ridge];
            let neighbor = if r.top == facet { r.bottom } else { r.top };
            if qh.facets[neighbor].seen {
                // another ridge for this facet-neighbor pair was already tested in this loop
                qh.ridges[ridge].tested = true;
                qh.ridges[ridge].nonconvex = false; // only one ridge is marked nonconvex per facet-neighbor pair
            } else if qh.facets[neighbor].visitid != qh.visit_id {
                qh.facets[neighbor].seen = true;
                qh.ridges[ridge].nonconvex = false;
                let simplicial = qh.ridges[ridge].simplicialbot && qh.ridges[ridge].simplicialtop;
                if qh_test_appendmerge(qh, coords, facet, neighbor, simplicial) {
                    qh.ridges[ridge].nonconvex = true;
                }
                qh.ridges[ridge].tested = true;
            }
        }
        qh.facets[facet].tested = true;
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
}

/// `qh_mergecycle_facets(qh, samecycle, newfacet)` (merge_r.c 3004-3031): moves newfacet to the end of
/// qh.facet_list as a new, merged, non-simplicial facet, deletes the samecycle (qh_willdelete) and drops newfacet's
/// centrum when it has few vertices.
pub fn qh_mergecycle_facets(qh: &mut QhT, samecycle: FacetId, newfacet: FacetId) {
    crate::poly_r::qh_removefacet(qh, newfacet); // append as a newfacet to end of qh->facet_list
    crate::poly_r::qh_appendfacet(qh, newfacet);
    qh.facets[newfacet].newfacet = true;
    qh.facets[newfacet].simplicial = false;
    qh.facets[newfacet].newmerge = true;
    let mut same = qh.facets[samecycle].f as usize;
    while same != 0 {
        let next = qh.facets[same].f as usize; // reused by willdelete
        qh_willdelete(qh, same, newfacet);
        same = if same == samecycle { 0 } else { next };
    }
    if qh.facets[newfacet].center.is_some() && crate::qset_r::qh_setsize(qh.facets[newfacet].vertices.as_ref()) <= qh.hull_dim + QH_MAXNEWCENTRUM {
        qh.facets[newfacet].center = None; // qh_memfree
    }
}

/// `qh_mergecycle_neighbors(qh, samecycle, newfacet)` (merge_r.c 3062-3135): the samecycle's neighbors become
/// newfacet's (a simplicial neighbor met twice gets its ridges), and newfacet drops the samecycle; bumps qh.visit_id
/// twice (samevisitid, then newfacet's).
pub fn qh_mergecycle_neighbors(qh: &mut QhT, samecycle: FacetId, newfacet: FacetId) {
    qh.visit_id += 1;
    let samevisitid = qh.visit_id;
    let cycle = same_cycle(qh, samecycle);
    for &same in &cycle {
        if qh.facets[same].visitid == samevisitid || qh.facets[same].visible {
            qh_infiniteloop(qh, samecycle);
        }
        qh.facets[same].visitid = samevisitid;
    }
    qh.visit_id += 1;
    qh.facets[newfacet].visitid = qh.visit_id;
    let nbs = qh.facets[newfacet].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default();
    for (k, &neighbor) in nbs.iter().enumerate() {
        if qh.facets[neighbor].visitid == samevisitid {
            qh.facets[newfacet].neighbors.as_mut().expect("neighbors").e[k] = 0; // samecycle neighbors deleted
        } else {
            qh.facets[neighbor].visitid = qh.visit_id;
        }
    }
    crate::qset_r::qh_setcompact(qh.facets[newfacet].neighbors.as_mut());
    for &same in &cycle {
        for neighbor in qh.facets[same].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default() {
            if qh.facets[neighbor].visitid == samevisitid {
                continue;
            }
            if qh.facets[neighbor].simplicial {
                if qh.facets[neighbor].visitid != qh.visit_id {
                    let mut nb = qh.facets[newfacet].neighbors.take();
                    crate::qset_r::qh_setappend(&mut qh.qhmem, &mut nb, neighbor);
                    qh.facets[newfacet].neighbors = nb;
                    crate::qset_r::qh_setreplace(qh.facets[neighbor].neighbors.as_mut().expect("neighbors"), same, newfacet);
                    qh.facets[neighbor].visitid = qh.visit_id;
                    for ridge in qh.facets[neighbor].ridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
                        // update ridge in case of qh_makeridges
                        if qh.ridges[ridge].top == same {
                            qh.ridges[ridge].top = newfacet;
                            break;
                        } else if qh.ridges[ridge].bottom == same {
                            qh.ridges[ridge].bottom = newfacet;
                            break;
                        }
                    }
                } else {
                    qh_makeridges(qh, neighbor);
                    crate::qset_r::qh_setdel(qh.facets[neighbor].neighbors.as_mut(), same);
                    // same can't be horizon facet for neighbor
                }
            } else {
                // non-simplicial neighbor
                crate::qset_r::qh_setdel(qh.facets[neighbor].neighbors.as_mut(), same);
                if qh.facets[neighbor].visitid != qh.visit_id {
                    let mut nb = qh.facets[neighbor].neighbors.take();
                    crate::qset_r::qh_setappend(&mut qh.qhmem, &mut nb, newfacet);
                    qh.facets[neighbor].neighbors = nb;
                    let mut nb = qh.facets[newfacet].neighbors.take();
                    crate::qset_r::qh_setappend(&mut qh.qhmem, &mut nb, neighbor);
                    qh.facets[newfacet].neighbors = nb;
                    qh.facets[neighbor].visitid = qh.visit_id;
                }
            }
        }
    }
}

/// `qh_mergecycle_ridges(qh, samecycle, newfacet)` (merge_r.c 3160-3240): newfacet's ridges with the samecycle and the
/// samecycle's ridges with one another are freed, the samecycle's other ridges move to newfacet, and each simplicial
/// samecycle facet gets new ridges with its simplicial neighbors.
pub fn qh_mergecycle_ridges(qh: &mut QhT, samecycle: FacetId, newfacet: FacetId) {
    let samevisitid = qh.visit_id - 1;
    let rs = qh.facets[newfacet].ridges.as_ref().map(|s| s.elements()).unwrap_or_default();
    for (k, &ridge) in rs.iter().enumerate() {
        let r = &qh.ridges[ridge];
        let neighbor = if r.top == newfacet { r.bottom } else { r.top };
        if qh.facets[neighbor].visitid == samevisitid {
            qh.facets[newfacet].ridges.as_mut().expect("ridges").e[k] = 0; // ridge free'd below
        }
    }
    crate::qset_r::qh_setcompact(qh.facets[newfacet].ridges.as_mut());
    for same in same_cycle(qh, samecycle) {
        for ridge in qh.facets[same].ridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
            let neighbor;
            if qh.ridges[ridge].top == same {
                qh.ridges[ridge].top = newfacet;
                neighbor = qh.ridges[ridge].bottom;
            } else if qh.ridges[ridge].bottom == same {
                qh.ridges[ridge].bottom = newfacet;
                neighbor = qh.ridges[ridge].top;
            } else if qh.ridges[ridge].top == newfacet || qh.ridges[ridge].bottom == newfacet {
                let mut fr = qh.facets[newfacet].ridges.take();
                crate::qset_r::qh_setappend(&mut qh.qhmem, &mut fr, ridge);
                qh.facets[newfacet].ridges = fr;
                continue; // already set by qh_mergecycle_neighbors
            } else {
                panic!("qhull internal error (qh_mergecycle_ridges): bad ridge r{}", qh.ridges[ridge].id);
            }
            if neighbor == newfacet {
                if qh.traceridge == ridge {
                    qh.traceridge = 0;
                }
                let mut v = qh.ridges[ridge].vertices.take();
                crate::qset_r::qh_setfree(&mut qh.qhmem, &mut v); // qh_memfree_(ridge)
            } else if qh.facets[neighbor].visitid == samevisitid {
                crate::qset_r::qh_setdel(qh.facets[neighbor].ridges.as_mut(), ridge);
                if qh.traceridge == ridge {
                    qh.traceridge = 0;
                }
                let mut v = qh.ridges[ridge].vertices.take();
                crate::qset_r::qh_setfree(&mut qh.qhmem, &mut v);
            } else {
                let mut fr = qh.facets[newfacet].ridges.take();
                crate::qset_r::qh_setappend(&mut qh.qhmem, &mut fr, ridge);
                qh.facets[newfacet].ridges = fr;
            }
        }
        if let Some(r) = qh.facets[same].ridges.as_mut() {
            crate::qset_r::qh_settruncate(r, 0);
        }
        if !qh.facets[same].simplicial {
            continue;
        }
        let nbs = qh.facets[same].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default();
        for (neighbor_i, &neighbor) in nbs.iter().enumerate() {
            // note: !newfact->simplicial
            if qh.facets[neighbor].visitid != samevisitid && qh.facets[neighbor].simplicial {
                let ridge = crate::poly_r::qh_newridge(qh);
                let hull_dim = qh.hull_dim;
                let vs = crate::qset_r::qh_setnew_delnthsorted(&mut qh.qhmem, qh.facets[same].vertices.as_ref().expect("vertices"), hull_dim, neighbor_i as i32, 0);
                qh.ridges[ridge].vertices = Some(vs);
                let toporient = qh.facets[same].toporient ^ (neighbor_i & 0x1 == 1);
                if toporient {
                    qh.ridges[ridge].top = newfacet;
                    qh.ridges[ridge].bottom = neighbor;
                    qh.ridges[ridge].simplicialbot = true;
                } else {
                    qh.ridges[ridge].top = neighbor;
                    qh.ridges[ridge].bottom = newfacet;
                    qh.ridges[ridge].simplicialtop = true;
                }
                let mut fr = qh.facets[newfacet].ridges.take();
                crate::qset_r::qh_setappend(&mut qh.qhmem, &mut fr, ridge);
                qh.facets[newfacet].ridges = fr;
                let mut nr = qh.facets[neighbor].ridges.take();
                crate::qset_r::qh_setappend(&mut qh.qhmem, &mut nr, ridge);
                qh.facets[neighbor].ridges = nr;
                if qh.ridge_id == qh.traceridge_id {
                    qh.traceridge = ridge;
                }
            }
        }
    }
}

/// `qh_mergecycle_vneighbors(qh, samecycle, newfacet)` (merge_r.c 3270-3310): in the neighbors of the samecycle's
/// vertices (base vertices and apex) the samecycle and newfacet are replaced by newfacet; a vertex left with one
/// neighbor is deleted from newfacet.
pub fn qh_mergecycle_vneighbors(qh: &mut QhT, samecycle: FacetId, newfacet: FacetId) {
    let mergeid = qh.visit_id - 1;
    qh.facets[newfacet].visitid = mergeid;
    let mut vertices = Some(qh_basevertices(qh, samecycle)); // temp
    let apex = qh.facets[samecycle].vertices.as_ref().expect("vertices").e[0];
    crate::qset_r::qh_setappend(&mut qh.qhmem, &mut vertices, apex);
    for vertex in vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
        qh.vertices[vertex].delridge = true;
        let nbs = qh.vertices[vertex].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default();
        for (k, &neighbor) in nbs.iter().enumerate() {
            if qh.facets[neighbor].visitid == mergeid {
                qh.vertices[vertex].neighbors.as_mut().expect("neighbors").e[k] = 0;
            }
        }
        crate::qset_r::qh_setcompact(qh.vertices[vertex].neighbors.as_mut());
        let mut nb = qh.vertices[vertex].neighbors.take();
        crate::qset_r::qh_setappend(&mut qh.qhmem, &mut nb, newfacet);
        qh.vertices[vertex].neighbors = nb;
        if qh.vertices[vertex].neighbors.as_ref().map_or(0, |s| s.e[1]) == 0 {
            crate::qset_r::qh_setdelsorted(qh.facets[newfacet].vertices.as_mut(), vertex);
            qh.vertices[vertex].deleted = true;
            crate::qset_r::qh_setappend(&mut qh.qhmem, &mut qh.del_vertices, vertex);
        }
    }
    crate::qset_r::qh_settempfree(&mut qh.qhmem, &mut vertices);
}

/// `qh_mergecycle(qh, samecycle, newfacet)` (merge_r.c 2810-2880): merges the samecycle of new facets (coplanar with
/// their horizon facet newfacet) into newfacet: its ridges and neighbors, vertex neighbors, the apex as newfacet's
/// first vertex, then the facets (qh_mergecycle_facets). Traces are not printed.
pub fn qh_mergecycle(qh: &mut QhT, samecycle: FacetId, newfacet: FacetId) {
    let mut traceonce = false;
    let mut tracerestore = 0;
    qh.ztotmerge += 1; // zzinc_(Ztotmerge)
    if qh.REPORTfreq2 != 0 && qh.POSTmerging && qh.ztotmerge > qh.mergereport + qh.REPORTfreq2 {
        qh_tracemerging(qh);
    }
    if qh.TRACEmerge == qh.ztotmerge {
        qh.IStracing = qh.TRACElevel;
        qh.qhmem.IStracing = qh.TRACElevel;
    }
    if newfacet == qh.tracefacet {
        tracerestore = qh.IStracing;
        qh.IStracing = 4;
        traceonce = true;
    }
    if qh.facets[newfacet].tricoplanar {
        if !qh.TRInormals {
            panic!("qhull internal error (qh_mergecycle): does not work for tricoplanar facets.  Use option 'Q11'");
        }
        qh.facets[newfacet].tricoplanar = false;
        qh.facets[newfacet].keepcentrum = false;
    }
    if qh.CHECKfrequently {
        qh_checkdelridge(qh);
    }
    if !qh.VERTEXneighbors {
        crate::poly2_r::qh_vertexneighbors(qh);
    }
    let apex = qh.facets[samecycle].vertices.as_ref().expect("vertices").e[0];
    qh_makeridges(qh, newfacet);
    qh_mergecycle_neighbors(qh, samecycle, newfacet);
    qh_mergecycle_ridges(qh, samecycle, newfacet);
    qh_mergecycle_vneighbors(qh, samecycle, newfacet);
    if qh.facets[newfacet].vertices.as_ref().map_or(0, |s| s.e[0]) != apex {
        let mut vs = qh.facets[newfacet].vertices.take();
        crate::qset_r::qh_setaddnth(&mut qh.qhmem, &mut vs, 0, apex); // apex has last id
        qh.facets[newfacet].vertices = vs;
    }
    if !qh.facets[newfacet].newfacet {
        let vs = qh.facets[newfacet].vertices.as_ref().map(|s| s.elements()).unwrap_or_default();
        qh_newvertices(qh, &vs);
    }
    qh_mergecycle_facets(qh, samecycle, newfacet);
    qh_tracemerge(qh, samecycle, newfacet, MRGCOPLANARHORIZON);
    // check for degen_redundant_neighbors after qh_forcedmerges()
    if traceonce {
        qh.IStracing = tracerestore;
    }
}

/// `qh_mergecycle_all(qh, facetlist, wasmerge)` (merge_r.c 2903-2980): merges each new facet without a normal
/// (f.mergehorizon) into its horizon facet: alone (qh_mergefacet with the apex) or as a samecycle (qh_mergecycle);
/// then tests the coplanar-horizon facets for redundant neighbors and merges degenerate / redundant facets. Returns
/// wasmerge (unchanged if no cycle).
pub fn qh_mergecycle_all(qh: &mut QhT, coords: &[RealT], facetlist: FacetId, wasmerge: &mut bool) {
    let mut cycles = 0;
    let mut facet = facetlist;
    while facet != 0 {
        let mut nextfacet = qh.facets[facet].next;
        if nextfacet == 0 {
            break;
        }
        if !qh.facets[facet].normal.is_empty() {
            facet = nextfacet;
            continue;
        }
        if !qh.facets[facet].mergehorizon {
            panic!("qhull internal error (qh_mergecycle_all): f{} without normal", qh.facets[facet].id);
        }
        let horizon = qh.facets[facet].neighbors.as_ref().expect("neighbors").e[0];
        if qh.facets[facet].f as usize == facet {
            if qh.TRACEmerge - 1 == qh.ztotmerge {
                qh.IStracing = qh.TRACElevel;
                qh.qhmem.IStracing = qh.TRACElevel;
            }
            // merge distance done in qh_findhorizon
            let apex = qh.facets[facet].vertices.as_ref().expect("vertices").e[0];
            for vertex in qh.facets[facet].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
                if vertex != apex {
                    qh.vertices[vertex].delridge = true;
                }
            }
            qh.facets[horizon].f = 0; // horizon->f.newcycle= NULL
            qh_mergefacet(qh, coords, facet, horizon, MRGCOPLANARHORIZON, None, true);
        } else {
            let samecycle = facet;
            let mut facets = 0u32;
            let mut prev = facet;
            let mut same = qh.facets[facet].f as usize;
            while same != 0 {
                // FORALLsame_cycle_(facet), ends at facet
                let nextsame = qh.facets[same].f as usize;
                if qh.facets[same].cycledone || qh.facets[same].visible {
                    qh_infiniteloop(qh, same);
                }
                qh.facets[same].cycledone = true;
                if !qh.facets[same].normal.is_empty() {
                    qh.facets[prev].f = qh.facets[same].f; // unlink ->mergeridge
                    qh.facets[same].f = 0;
                } else {
                    prev = same;
                    facets += 1;
                }
                same = if same == facet { 0 } else { nextsame };
            }
            while nextfacet != 0 && qh.facets[nextfacet].cycledone {
                // will delete samecycle
                nextfacet = qh.facets[nextfacet].next;
            }
            qh.facets[horizon].f = 0; // horizon->f.newcycle= NULL
            qh_mergecycle(qh, samecycle, horizon);
            let nummerge = qh.facets[horizon].nummerge + facets;
            qh.facets[horizon].nummerge = if nummerge > QH_MAXNUMMERGE { QH_MAXNUMMERGE } else { nummerge };
        }
        cycles += 1;
        facet = nextfacet;
    }
    if cycles > 0 {
        let mut newfacet = qh.newfacet_list;
        while newfacet != 0 && qh.facets[newfacet].next != 0 {
            // qh_maybe_duplicateridges postponed since qh_mergecycle_ridges deletes ridges without calling qh_delridge_merge
            if qh.facets[newfacet].coplanarhorizon {
                qh_test_redundant_neighbors(qh, newfacet);
                qh_maybe_duplicateridges(qh, coords, newfacet);
                qh.facets[newfacet].coplanarhorizon = false;
            }
            newfacet = qh.facets[newfacet].next;
        }
        qh_merge_degenredundant(qh, coords);
        *wasmerge = true;
    }
}

/// `qh_WIDEduplicate` (user_r.h 959): merge ratio for errexit from qh_check_dupridge
pub const QH_WIDEDUPLICATE: RealT = 100.0;
/// `qh_WIDEdupridge` (user_r.h 970): merge ratio for preferring the merge of a flipped facet in qh_forcedmerges
pub const QH_WIDEDUPRIDGE: RealT = 50.0;
/// `qh_WIDEpinched` (user_r.h 1010): merge ratio for errexit from qh_next_vertexmerge
pub const QH_WIDEPINCHED: RealT = 100.0;

/// `qh_remove_extravertices(qh, facet)` (merge_r.c 4403-4437): drops the vertices of a non-simplicial facet that are in
/// none of its ridges (a vertex left without neighbors is deleted); true if any. Keeps the C loop's skip of the
/// element after a vertex deleted for lack of neighbors.
pub fn qh_remove_extravertices(qh: &mut QhT, facet: FacetId) -> bool {
    if qh.facets[facet].simplicial {
        return false;
    }
    let mut foundrem = false;
    for vertex in qh.facets[facet].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
        qh.vertices[vertex].seen = false;
    }
    for ridge in qh.facets[facet].ridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
        for vertex in qh.ridges[ridge].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
            qh.vertices[vertex].seen = true;
        }
    }
    let mut k = 0usize;
    loop {
        let vertex = qh.facets[facet].vertices.as_ref().map_or(0, |s| s.e[k]);
        if vertex == 0 {
            break;
        }
        k += 1; // vertexp++
        if !qh.vertices[vertex].seen {
            foundrem = true;
            crate::qset_r::qh_setdelsorted(qh.facets[facet].vertices.as_mut(), vertex);
            crate::qset_r::qh_setdel(qh.vertices[vertex].neighbors.as_mut(), facet);
            if crate::qset_r::qh_setsize(qh.vertices[vertex].neighbors.as_ref()) == 0 {
                qh.vertices[vertex].deleted = true;
                crate::qset_r::qh_setappend(&mut qh.qhmem, &mut qh.del_vertices, vertex);
            } else {
                k -= 1; // vertexp--: repeat
            }
        }
    }
    foundrem
}

/// `qh_maydropneighbor(qh, facet)` (merge_r.c 2415-2465): drops the neighbors of a non-simplicial facet that share no
/// ridge with it (both ways), appending MRGdegen for a facet left with fewer than hull_dim neighbors.
pub fn qh_maydropneighbor(qh: &mut QhT, facet: FacetId) {
    qh.visit_id += 1;
    if qh.facets[facet].simplicial {
        panic!("qhull internal error (qh_maydropneighbor): not valid for simplicial f{} while adding furthest p{}", qh.facets[facet].id, qh.furthest_id);
    }
    for ridge in qh.facets[facet].ridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
        let (top, bottom) = (qh.ridges[ridge].top, qh.ridges[ridge].bottom);
        qh.facets[top].visitid = qh.visit_id;
        qh.facets[bottom].visitid = qh.visit_id;
    }
    let mut k = 0usize;
    loop {
        let neighbor = qh.facets[facet].neighbors.as_ref().map_or(0, |s| s.e[k]);
        if neighbor == 0 {
            break;
        }
        if qh.facets[neighbor].visible {
            panic!("qhull internal error (qh_maydropneighbor): facet f{} has deleted neighbor f{} (qh.visible_list)", qh.facets[facet].id, qh.facets[neighbor].id);
        }
        if qh.facets[neighbor].visitid != qh.visit_id {
            if qh.facets[neighbor].simplicial {
                panic!(
                    "qhull internal error (qh_maydropneighbor): not valid for simplicial neighbor f{} of f{} while adding furthest p{}",
                    qh.facets[neighbor].id,
                    qh.facets[facet].id,
                    qh.furthest_id
                );
            }
            crate::qset_r::qh_setdel(qh.facets[neighbor].neighbors.as_mut(), facet);
            if crate::qset_r::qh_setsize(qh.facets[neighbor].neighbors.as_ref()) < qh.hull_dim {
                qh_appendmergeset(qh, neighbor, neighbor, MRGDEGEN, 0.0, QH_ANGLENONE);
            }
            crate::qset_r::qh_setdel(qh.facets[facet].neighbors.as_mut(), neighbor);
            // neighborp--: repeat, deleted a neighbor
        } else {
            k += 1;
        }
    }
    if crate::qset_r::qh_setsize(qh.facets[facet].neighbors.as_ref()) < qh.hull_dim {
        qh_appendmergeset(qh, facet, facet, MRGDEGEN, 0.0, QH_ANGLENONE);
    }
}

/// `qh_vertexridges_facet(qh, vertex, facet, ridges)` (merge_r.c 5484-5522): appends facet's ridges with vertex
/// whose other facet is a neighbor of vertex (visit_id), then marks facet visited (visit_id - 1).
pub fn qh_vertexridges_facet(qh: &mut QhT, vertex: crate::libqhull_r::VertexId, facet: FacetId, ridges: &mut Option<crate::qset_r::SetT>) {
    let last_i = (qh.hull_dim - 2) as usize;
    for ridge in qh.facets[facet].ridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
        let r = &qh.ridges[ridge];
        let neighbor = if r.top == facet { r.bottom } else { r.top };
        if qh.facets[neighbor].visitid == qh.visit_id {
            let rv = r.vertices.as_ref().expect("vertices");
            if rv.e[0] == vertex {
                crate::qset_r::qh_setappend(&mut qh.qhmem, ridges, ridge);
            } else if last_i > 2 {
                let (second, last) = (rv.e[1], rv.e[last_i]);
                if qh.vertices[second].id >= qh.vertices[vertex].id && qh.vertices[last].id <= qh.vertices[vertex].id {
                    // vertices inverse sorted by id
                    if second == vertex || last == vertex || crate::qset_r::qh_setin(Some(rv), vertex) != 0 {
                        crate::qset_r::qh_setappend(&mut qh.qhmem, ridges, ridge);
                    }
                }
            } else if rv.e[last_i] == vertex || (last_i > 1 && rv.e[1] == vertex) {
                crate::qset_r::qh_setappend(&mut qh.qhmem, ridges, ridge);
            }
        }
    }
    qh.facets[facet].visitid = qh.visit_id - 1;
}

/// `qh_vertexridges(qh, vertex, allneighbors)` (merge_r.c 5443-5462): a temporary set of the ridges with vertex
/// (each once), from all its neighbors but the last unless allneighbors; bumps qh.visit_id by 2.
pub fn qh_vertexridges(qh: &mut QhT, vertex: crate::libqhull_r::VertexId, allneighbors: bool) -> crate::qset_r::SetT {
    let t = qh.TEMPsize;
    let mut ridges = Some(crate::qset_r::qh_settemp(&mut qh.qhmem, t));
    qh.visit_id += 2; // visit_id for vertex neighbors, visit_id-1 for facets of visited ridges
    let nbs = qh.vertices[vertex].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default();
    for &neighbor in &nbs {
        qh.facets[neighbor].visitid = qh.visit_id;
    }
    for (k, &neighbor) in nbs.iter().enumerate() {
        if k + 1 < nbs.len() || allneighbors {
            // no new ridges in last neighbor
            qh_vertexridges_facet(qh, vertex, neighbor, &mut ridges);
        }
    }
    ridges.expect("ridges")
}

/// `qh_neighbor_intersections(qh, vertex)` (merge_r.c 3971-4002): the vertices shared by all of vertex's
/// (non-simplicial) neighbors, without vertex, as a temporary set; None if a neighbor is simplicial, vertex has no
/// neighbor, or the intersection is empty.
pub fn qh_neighbor_intersections(qh: &mut QhT, vertex: crate::libqhull_r::VertexId) -> Option<crate::qset_r::SetT> {
    let nbs = qh.vertices[vertex].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default();
    if nbs.iter().any(|&n| qh.facets[n].simplicial) {
        return None;
    }
    let neighbor_a = nbs.first().copied().unwrap_or(0);
    let neighbor_b = nbs.get(1).copied().unwrap_or(0);
    if neighbor_a == 0 {
        return None;
    }
    let intersect = if neighbor_b == 0 {
        crate::qset_r::qh_setcopy(&mut qh.qhmem, qh.facets[neighbor_a].vertices.as_ref().expect("vertices"), 0)
    } else {
        let (va, vb) = (qh.facets[neighbor_a].vertices.clone().expect("vertices"), qh.facets[neighbor_b].vertices.clone().expect("vertices"));
        crate::poly2_r::qh_vertexintersect_new(qh, &va, &vb)
    };
    crate::qset_r::qh_settemppush(&mut qh.qhmem, Some(&intersect));
    let mut intersect = Some(intersect);
    crate::qset_r::qh_setdelsorted(intersect.as_mut(), vertex);
    for (neighbor_i, &neighbor) in nbs.iter().enumerate() {
        if neighbor_i >= 2 {
            let nv = qh.facets[neighbor].vertices.clone().expect("vertices");
            crate::poly2_r::qh_vertexintersect(qh, &mut intersect, &nv);
            if intersect.as_ref().map_or(0, |s| s.e[0]) == 0 {
                crate::qset_r::qh_settempfree(&mut qh.qhmem, &mut intersect);
                return None;
            }
        }
    }
    intersect
}

/// `qh_hashridge(qh, hashtable, hashsize, ridge, oldvertex)` (merge_r.c 1956-1975): puts ridge in qh.hash_table at its
/// hash without oldvertex (linear probing), unless there.
pub fn qh_hashridge(qh: &mut QhT, hashsize: i32, ridge: crate::libqhull_r::RidgeId, oldvertex: crate::libqhull_r::VertexId) {
    let mut hash = crate::poly_r::qh_gethash(hashsize, qh.ridges[ridge].vertices.as_ref().expect("vertices"), qh.hull_dim - 1, 0, oldvertex);
    let table = qh.hash_table.as_mut().expect("hash_table");
    loop {
        let ridge_a = table.e[hash as usize];
        if ridge_a == 0 {
            table.e[hash as usize] = ridge;
            break;
        } else if ridge_a == ridge {
            break;
        }
        hash += 1;
        if hash == hashsize {
            hash = 0;
        }
    }
}

/// `qh_hashridge_find(qh, hashtable, hashsize, ridge, vertex, oldvertex, hashslot)` (merge_r.c 1999-2025): a ridge of
/// qh.hash_table equal to ridge with vertex for oldvertex (0 if none); (ridge, hashslot).
pub fn qh_hashridge_find(qh: &QhT, hashsize: i32, ridge: crate::libqhull_r::RidgeId, vertex: crate::libqhull_r::VertexId, oldvertex: crate::libqhull_r::VertexId) -> (crate::libqhull_r::RidgeId, i32) {
    let mut hashslot = 0;
    let rv = qh.ridges[ridge].vertices.as_ref().expect("vertices");
    let mut hash = crate::poly_r::qh_gethash(hashsize, rv, qh.hull_dim - 1, 0, vertex);
    let table = qh.hash_table.as_ref().expect("hash_table");
    loop {
        let ridge_a = table.e[hash as usize];
        if ridge_a == 0 {
            break;
        }
        if ridge_a == ridge {
            hashslot = -1;
        } else if crate::qset_r::qh_setequal_except(rv, vertex, qh.ridges[ridge_a].vertices.as_ref().expect("vertices"), oldvertex) != 0 {
            return (ridge_a, hashslot);
        }
        hash += 1;
        if hash == hashsize {
            hash = 0;
        }
    }
    if hashslot == 0 {
        hashslot = hash;
    }
    (0, hashslot)
}

/// `qh_find_newvertex(qh, oldvertex, vertices, ridges)` (merge_r.c 1109-1190): the vertex of `vertices` (kept: those
/// in some of the ridges, sorted by that count, `qsort` with qh_comparevisit) that can replace oldvertex in all its
/// ridges without duplicating another ridge (qh_hashridge / qh_hashridge_find over qh_vertexridges); 0 if none.
/// The comparator never returns 0, so equal counts follow the C library's qsort; this is an insertion sort (the C
/// library's for fewer than 7 elements).
pub fn qh_find_newvertex(qh: &mut QhT, oldvertex: crate::libqhull_r::VertexId, vertices: &mut crate::qset_r::SetT, ridges: &crate::qset_r::SetT) -> crate::libqhull_r::VertexId {
    let rl = ridges.elements();
    for &ridge in &rl {
        for vertex in qh.ridges[ridge].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
            qh.vertices[vertex].seen = false;
        }
    }
    for vertex in vertices.elements() {
        qh.vertices[vertex].visitid = 0; // v.visitid will be number of ridges
        qh.vertices[vertex].seen = true;
    }
    for &ridge in &rl {
        for vertex in qh.ridges[ridge].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
            if qh.vertices[vertex].seen {
                qh.vertices[vertex].visitid += 1;
            }
        }
    }
    let mut k = 0usize;
    loop {
        let vertex = vertices.e[k];
        if vertex == 0 {
            break;
        }
        if qh.vertices[vertex].visitid == 0 {
            let nth = crate::qset_r::qh_setindex(Some(vertices), vertex);
            crate::qset_r::qh_setdelnth(vertices, nth); // vertexp--: repeat since deleted this vertex
        } else {
            k += 1;
        }
    }
    let maxvisit = crate::qset_r::qh_setsize(Some(ridges)) as u32;
    if qh.vertex_visit < maxvisit {
        qh.vertex_visit = maxvisit;
    }
    let n = crate::qset_r::qh_setsize(Some(vertices)) as usize;
    if n == 0 {
        return 0;
    }
    // qsort(..., qh_comparevisit): visitid ascending, never 0
    if n >= 7 && (0..n).any(|a| (a + 1..n).any(|b| qh.vertices[vertices.e[a]].visitid == qh.vertices[vertices.e[b]].visitid)) {
        qh.qsort_ties += 1; // equal keys: the C library's order is not reproduced
    }
    for m in 1..n {
        let mut l = m;
        while l > 0 && qh.vertices[vertices.e[l - 1]].visitid > qh.vertices[vertices.e[l]].visitid {
            vertices.e.swap(l, l - 1);
            l -= 1;
        }
    }
    // can now use qh->vertex_visit
    let hashsize = crate::poly2_r::qh_newhashtable(qh, rl.len() as i32);
    for &ridge in &rl {
        qh_hashridge(qh, hashsize, ridge, oldvertex);
    }
    let mut found = 0;
    for vertex in vertices.elements() {
        let mut newridges = Some(qh_vertexridges(qh, vertex, false));
        let mut matched = false;
        for ridge in newridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
            if qh_hashridge_find(qh, hashsize, ridge, vertex, oldvertex).0 != 0 {
                matched = true;
                break;
            }
        }
        crate::qset_r::qh_settempfree(&mut qh.qhmem, &mut newridges);
        if !matched {
            found = vertex; // found a rename
            break;
        }
    }
    let mut ht = qh.hash_table.take();
    crate::qset_r::qh_setfree(&mut qh.qhmem, &mut ht);
    found
}

/// `qh_renameridgevertex(qh, ridge, oldvertex, newvertex)` (merge_r.c 4659-4700): replaces oldvertex by newvertex in
/// ridge (sorted; top and bottom swapped for an odd shift); a ridge that already has newvertex is deleted
/// (qh_delridge_merge) and false returned.
pub fn qh_renameridgevertex(qh: &mut QhT, ridge: crate::libqhull_r::RidgeId, oldvertex: crate::libqhull_r::VertexId, newvertex: crate::libqhull_r::VertexId) -> bool {
    let oldnth = crate::qset_r::qh_setindex(qh.ridges[ridge].vertices.as_ref(), oldvertex);
    if oldnth < 0 {
        panic!(
            "qhull internal error (qh_renameridgevertex): oldvertex v{} not found in r{}.  Cannot rename to v{}",
            qh.vertices[oldvertex].id,
            qh.ridges[ridge].id,
            qh.vertices[newvertex].id
        );
    }
    crate::qset_r::qh_setdelnthsorted(qh.ridges[ridge].vertices.as_mut().expect("vertices"), oldnth);
    let mut nth = 0i32;
    for vertex in qh.ridges[ridge].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
        if vertex == newvertex {
            if qh.ridges[ridge].nonconvex {
                qh_copynonconvex(qh, ridge); // only one ridge has nonconvex set
            }
            qh_delridge_merge(qh, ridge); // ridge.vertices deleted
            return false;
        }
        if qh.vertices[vertex].id < qh.vertices[newvertex].id {
            break;
        }
        nth += 1;
    }
    let mut vs = qh.ridges[ridge].vertices.take();
    crate::qset_r::qh_setaddnth(&mut qh.qhmem, &mut vs, nth, newvertex);
    qh.ridges[ridge].vertices = vs;
    qh.ridges[ridge].simplicialtop = false;
    qh.ridges[ridge].simplicialbot = false;
    if (oldnth - nth).abs() % 2 != 0 {
        let r = &mut qh.ridges[ridge];
        std::mem::swap(&mut r.top, &mut r.bottom);
    }
    true
}

/// `qh_renamevertex(qh, oldvertex, newvertex, ridges, oldfacet, neighborA)` (merge_r.c 4735-4818): renames oldvertex to
/// newvertex in ridges (maybe duplicating a ridge), then: without oldfacet, in every neighbor (dropping neighbors and
/// extra vertices, testing degenerate / redundant facets) and deletes oldvertex; with two neighbors, deletes it from
/// both; else unpinches it from oldfacet. Traces are not printed.
pub fn qh_renamevertex(
    qh: &mut QhT,
    coords: &[RealT],
    oldvertex: crate::libqhull_r::VertexId,
    newvertex: crate::libqhull_r::VertexId,
    ridges: &[crate::libqhull_r::RidgeId],
    oldfacet: FacetId,
    neighbor_a: FacetId,
) {
    for &ridge in ridges {
        if qh_renameridgevertex(qh, ridge, oldvertex, newvertex) {
            // ridge is deleted if False, invalidating ridges
            let (top, bottom) = (qh.ridges[ridge].top, qh.ridges[ridge].bottom);
            let topsize = crate::qset_r::qh_setsize(qh.facets[top].vertices.as_ref());
            let bottomsize = crate::qset_r::qh_setsize(qh.facets[bottom].vertices.as_ref());
            if topsize < qh.hull_dim || (topsize == qh.hull_dim && !qh.facets[top].simplicial && crate::qset_r::qh_setin(qh.facets[top].vertices.as_ref(), newvertex) != 0) {
                // trace only
            } else if bottomsize < qh.hull_dim || (bottomsize == qh.hull_dim && !qh.facets[bottom].simplicial && crate::qset_r::qh_setin(qh.facets[bottom].vertices.as_ref(), newvertex) != 0) {
                // trace only
            } else {
                qh_maybe_duplicateridge(qh, coords, ridge);
            }
        }
    }
    if oldfacet == 0 {
        // stat Zrenameall or Zpinchduplicate
        let mut k = 0usize;
        loop {
            let neighbor = qh.vertices[oldvertex].neighbors.as_ref().map_or(0, |s| s.e[k]);
            if neighbor == 0 {
                break;
            }
            k += 1;
            if qh.facets[neighbor].simplicial {
                qh_degen_redundant_facet(qh, neighbor);
            } else {
                qh_maydropneighbor(qh, neighbor);
                crate::qset_r::qh_setdelsorted(qh.facets[neighbor].vertices.as_mut(), oldvertex);
                if qh_remove_extravertices(qh, neighbor) {
                    k -= 1; // neighbor deleted from oldvertex neighborset
                }
                qh_degen_redundant_facet(qh, neighbor);
                qh_test_redundant_neighbors(qh, neighbor);
                qh_test_degen_neighbors(qh, neighbor);
            }
        }
        if !qh.vertices[oldvertex].deleted {
            qh.vertices[oldvertex].deleted = true;
            crate::qset_r::qh_setappend(&mut qh.qhmem, &mut qh.del_vertices, oldvertex);
        }
    } else if crate::qset_r::qh_setsize(qh.vertices[oldvertex].neighbors.as_ref()) == 2 {
        for neighbor in qh.vertices[oldvertex].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default() {
            crate::qset_r::qh_setdelsorted(qh.facets[neighbor].vertices.as_mut(), oldvertex);
            qh_degen_redundant_facet(qh, neighbor);
        }
        qh.vertices[oldvertex].deleted = true;
        crate::qset_r::qh_setappend(&mut qh.qhmem, &mut qh.del_vertices, oldvertex);
    } else {
        crate::qset_r::qh_setdelsorted(qh.facets[oldfacet].vertices.as_mut(), oldvertex);
        crate::qset_r::qh_setdel(qh.vertices[oldvertex].neighbors.as_mut(), oldfacet);
        if qh_remove_extravertices(qh, neighbor_a) {
            qh_degen_redundant_facet(qh, neighbor_a);
        }
    }
    if oldfacet != 0 {
        qh_degen_redundant_facet(qh, oldfacet);
    }
}

/// `qh_rename_sharedvertex(qh, vertex, facet)` (merge_r.c 4588-4640): renames a vertex shared by facet and one
/// neighbor (2 neighbors; in 4-d and up, one neighbor of facet among its neighbors) to a vertex they share
/// (qh_find_newvertex over facet's ridges with it); the new vertex or 0.
pub fn qh_rename_sharedvertex(qh: &mut QhT, coords: &[RealT], vertex: crate::libqhull_r::VertexId, facet: FacetId) -> crate::libqhull_r::VertexId {
    let mut neighbor_a = 0;
    let vn = qh.vertices[vertex].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default();
    if vn.len() == 2 {
        neighbor_a = vn[0];
        if neighbor_a == facet {
            neighbor_a = vn[1];
        }
    } else if qh.hull_dim == 3 {
        return 0;
    } else {
        qh.visit_id += 1;
        for neighbor in qh.facets[facet].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default() {
            qh.facets[neighbor].visitid = qh.visit_id;
        }
        for &neighbor in &vn {
            if qh.facets[neighbor].visitid == qh.visit_id {
                if neighbor_a != 0 {
                    return 0;
                }
                neighbor_a = neighbor;
            }
        }
    }
    if neighbor_a == 0 {
        panic!("qhull internal error (qh_rename_sharedvertex): v{}'s neighbors not in f{}", qh.vertices[vertex].id, qh.facets[facet].id);
    }
    // the vertex is shared by facet and neighborA
    let t = qh.TEMPsize;
    let mut ridges = Some(crate::qset_r::qh_settemp(&mut qh.qhmem, t));
    qh.visit_id += 1;
    qh.facets[neighbor_a].visitid = qh.visit_id;
    qh_vertexridges_facet(qh, vertex, facet, &mut ridges);
    let (fv, nv) = (qh.facets[facet].vertices.clone().expect("vertices"), qh.facets[neighbor_a].vertices.clone().expect("vertices"));
    let mut vertices = crate::poly2_r::qh_vertexintersect_new(qh, &fv, &nv);
    crate::qset_r::qh_setdel(Some(&mut vertices), vertex);
    crate::qset_r::qh_settemppush(&mut qh.qhmem, Some(&vertices));
    let rset = ridges.clone().expect("ridges");
    let newvertex = qh_find_newvertex(qh, vertex, &mut vertices, &rset);
    if newvertex != 0 {
        qh_renamevertex(qh, coords, vertex, newvertex, &rset.elements(), facet, neighbor_a); // ridges invalidated
    }
    let mut vs = Some(vertices);
    crate::qset_r::qh_settempfree(&mut qh.qhmem, &mut vs);
    crate::qset_r::qh_settempfree(&mut qh.qhmem, &mut ridges);
    newvertex
}

/// `qh_redundant_vertex(qh, vertex)` (merge_r.c 4363-4378): in 4-d and up, renames a vertex whose neighbors share
/// other vertices to one of them (qh_find_newvertex over its ridges); the new vertex or 0.
pub fn qh_redundant_vertex(qh: &mut QhT, coords: &[RealT], vertex: crate::libqhull_r::VertexId) -> crate::libqhull_r::VertexId {
    let mut newvertex = 0;
    if let Some(mut vertices) = qh_neighbor_intersections(qh, vertex) {
        let mut ridges = Some(qh_vertexridges(qh, vertex, false));
        let rset = ridges.clone().expect("ridges");
        newvertex = qh_find_newvertex(qh, vertex, &mut vertices, &rset);
        if newvertex != 0 {
            qh_renamevertex(qh, coords, vertex, newvertex, &rset.elements(), 0, 0); // ridges invalidated
        }
        crate::qset_r::qh_settempfree(&mut qh.qhmem, &mut ridges);
        let mut vs = Some(vertices);
        crate::qset_r::qh_settempfree(&mut qh.qhmem, &mut vs);
    }
    newvertex
}

/// `qh_reducevertices(qh)` (merge_r.c 4279-4340): after merges (3-d and up), drops extra vertices of newly merged
/// facets, renames shared vertices ('Q3' off) and in 4-d and up redundant vertices, merging degenerate and redundant
/// facets as they appear (restarting); true if a degenerate / redundant merge occurred.
pub fn qh_reducevertices(qh: &mut QhT, coords: &[RealT]) -> bool {
    let mut degenredun = false;
    if qh.hull_dim == 2 {
        return false;
    }
    if qh_merge_degenredundant(qh, coords) != 0 {
        degenredun = true;
    }
    'restart: loop {
        let mut newfacet = qh.newfacet_list;
        while newfacet != 0 && qh.facets[newfacet].next != 0 {
            if qh.facets[newfacet].newmerge {
                if !qh.MERGEvertices {
                    qh.facets[newfacet].newmerge = false;
                }
                if qh_remove_extravertices(qh, newfacet) {
                    qh_degen_redundant_facet(qh, newfacet);
                    if qh_merge_degenredundant(qh, coords) != 0 {
                        degenredun = true;
                        continue 'restart;
                    }
                }
            }
            newfacet = qh.facets[newfacet].next;
        }
        if !qh.MERGEvertices {
            return false;
        }
        let mut newfacet = qh.newfacet_list;
        while newfacet != 0 && qh.facets[newfacet].next != 0 {
            if qh.facets[newfacet].newmerge {
                qh.facets[newfacet].newmerge = false;
                let mut k = 0usize;
                loop {
                    let vertex = qh.facets[newfacet].vertices.as_ref().map_or(0, |s| s.e[k]);
                    if vertex == 0 {
                        break;
                    }
                    k += 1;
                    if qh.vertices[vertex].delridge && qh_rename_sharedvertex(qh, coords, vertex, newfacet) != 0 {
                        if qh_merge_degenredundant(qh, coords) != 0 {
                            degenredun = true;
                            continue 'restart;
                        }
                        k -= 1; // repeat since deleted vertex
                    }
                }
            }
            newfacet = qh.facets[newfacet].next;
        }
        let mut vertex = qh.newvertex_list;
        while vertex != 0 && qh.vertices[vertex].next != 0 {
            if qh.vertices[vertex].delridge && !qh.vertices[vertex].deleted {
                qh.vertices[vertex].delridge = false;
                if qh.hull_dim >= 4 && qh_redundant_vertex(qh, coords, vertex) != 0 && qh_merge_degenredundant(qh, coords) != 0 {
                    degenredun = true;
                    continue 'restart;
                }
            }
            vertex = qh.vertices[vertex].next;
        }
        return degenredun;
    }
}

/// `qh_checkzero(qh, testall)` (merge_r.c 785-860): true if the new facets (all facets with testall) are clearly
/// convex: no vertex of a facet (but the horizon's apex side) within -2 * qh.DISTround of its neighbor, and the horizon
/// facet's first vertex not in the facet clearly below it; with 'Qx' and !testall, only concave or flipped facets
/// fail. Clears qh.ZEROall_ok on a problem. Traces are not printed.
pub fn qh_checkzero(qh: &mut QhT, coords: &[RealT], testall: bool) -> bool {
    let facetlist;
    if testall {
        facetlist = qh.facet_list;
    } else {
        facetlist = qh.newfacet_list;
        let mut facet = facetlist;
        while facet != 0 && qh.facets[facet].next != 0 {
            let horizon = qh.facets[facet].neighbors.as_ref().expect("neighbors").e[0];
            let f = &qh.facets[facet];
            if !qh.facets[horizon].simplicial || f.flipped || f.dupridge || f.normal.is_empty() {
                qh.ZEROall_ok = false; // LABELproblem
                return false;
            }
            facet = qh.facets[facet].next;
        }
        if qh.MERGEexact && qh.ZEROall_ok {
            return true;
        }
    }
    let mut facet = facetlist;
    while facet != 0 && qh.facets[facet].next != 0 {
        qh.vertex_visit += 1;
        let mut horizon = 0;
        let nbs = qh.facets[facet].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default();
        for (neighbor_i, &neighbor) in nbs.iter().enumerate() {
            if neighbor_i == 0 && !testall {
                horizon = neighbor;
                continue; // horizon facet tested in qh_findhorizon
            }
            let vertex = qh.facets[facet].vertices.as_ref().expect("vertices").e[neighbor_i];
            qh.vertices[vertex].visitid = qh.vertex_visit;
            let point = qh.vertices[vertex].point.expect("point");
            let dist = crate::geom_r::qh_distplane(qh, coords, point, neighbor);
            if dist >= -2.0 * qh.DISTround {
                // need 2x for qh_distround and 'Rn' for qh_checkconvex, same as qh.premerge_centrum
                qh.ZEROall_ok = false;
                if !qh.MERGEexact || testall || dist > qh.DISTround {
                    return false; // LABELnonconvex
                }
            }
        }
        if !testall && horizon != 0 {
            for vertex in qh.facets[horizon].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
                if qh.vertices[vertex].visitid != qh.vertex_visit {
                    let point = qh.vertices[vertex].point.expect("point");
                    let dist = crate::geom_r::qh_distplane(qh, coords, point, facet);
                    if dist >= -2.0 * qh.DISTround {
                        qh.ZEROall_ok = false;
                        if !qh.MERGEexact || dist > qh.DISTround {
                            return false; // LABELnonconvexhorizon
                        }
                    }
                    break;
                }
            }
        }
        facet = qh.facets[facet].next;
    }
    true
}

/// `qh_check_dupridge(qh, facet1, dist1, facet2, dist2)` (merge_r.c 606-648): a dupridge merge wider than
/// qh_WIDEduplicate times the larger of the outer / inner planes ends qhull without 'Q12' (a panic). The vertex pairs
/// are tested once each (the C orders them by address; an unordered pair either way).
pub fn qh_check_dupridge(qh: &mut QhT, coords: &[RealT], facet1: FacetId, dist1: RealT, facet2: FacetId, dist2: RealT) {
    let mut minvertex = crate::libqhull_r::REAL_MAX;
    let mergedist = crate::geom_r::fmin_(dist1, dist2);
    let (mut outerplane, mut innerplane) = (0.0, 0.0);
    crate::geom2_r::qh_outerinner(qh, coords, 0, Some(&mut outerplane), Some(&mut innerplane)); // ratio from qh_printsummary
    let vs = qh.facets[facet1].vertices.as_ref().map(|s| s.elements()).unwrap_or_default();
    let dim = qh.hull_dim as usize;
    for &vertex in &vs {
        for &vertex_a in &vs {
            if vertex > vertex_a {
                // test each pair once
                let (p, pa) = (qh.vertices[vertex].point.expect("point"), qh.vertices[vertex_a].point.expect("point"));
                let dist = crate::geom2_r::qh_pointdist(&coords[p..p + dim], &coords[pa..pa + dim], qh.hull_dim);
                crate::geom_r::minimize_(&mut minvertex, dist);
            }
        }
    }
    let mut prevdist = crate::geom_r::fmax_(outerplane, innerplane);
    crate::geom_r::maximize_(&mut prevdist, qh.ONEmerge + qh.DISTround);
    crate::geom_r::maximize_(&mut prevdist, qh.MINoutside + qh.DISTround);
    let ratio = mergedist / prevdist;
    if ratio > QH_WIDEDUPLICATE && !qh.ALLOWwide {
        panic!(
            "qhull topology error (qh_check_dupridge): wide merge ({ratio}x wider) due to dupridge between f{} and f{} (vertex dist {minvertex}), merge dist {mergedist}, while processing p{}",
            qh.facets[facet1].id,
            qh.facets[facet2].id,
            qh.furthest_id
        );
    }
}

/// `qh_mark_dupridges(qh, facetlist, allmerges)` (merge_r.c 2192-2265): appends a MRGdupridge for each pair of
/// dupridge facets marked by qh_MERGEridge (f.mergeridge / f.mergeridge2); with allmerges, makes their ridges and
/// restores the missing neighbors.
pub fn qh_mark_dupridges(qh: &mut QhT, facetlist: FacetId, allmerges: bool) {
    use crate::libqhull_r::QH_MERGERIDGE;
    let mut nummerge = 0;
    let mut facet = facetlist;
    while facet != 0 && qh.facets[facet].next != 0 {
        qh.facets[facet].mergeridge2 = false;
        qh.facets[facet].mergeridge = false;
        facet = qh.facets[facet].next;
    }
    let mut facet = facetlist;
    while facet != 0 && qh.facets[facet].next != 0 {
        if qh.facets[facet].dupridge {
            for neighbor in qh.facets[facet].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default() {
                if neighbor == QH_MERGERIDGE {
                    qh.facets[facet].mergeridge = true;
                    continue;
                }
                if qh.facets[neighbor].dupridge {
                    if crate::qset_r::qh_setin(qh.facets[neighbor].neighbors.as_ref(), facet) == 0 {
                        // i.e., it is qh_MERGEridge, neighbors are distinct
                        qh_appendmergeset(qh, facet, neighbor, MRGDUPRIDGE, 0.0, 1.0);
                        qh.facets[facet].mergeridge2 = true;
                        qh.facets[facet].mergeridge = true;
                        nummerge += 1;
                    } else if crate::qset_r::qh_setequal(qh.facets[facet].vertices.as_ref(), qh.facets[neighbor].vertices.as_ref()) != 0 {
                        // neighbors are the same except for horizon and qh_MERGEridge, see QH7085
                        qh_appendmergeset(qh, facet, neighbor, MRGDUPRIDGE, 0.0, 1.0);
                        qh.facets[facet].mergeridge2 = true;
                        qh.facets[facet].mergeridge = true;
                        nummerge += 1;
                        break; // same for all neighbors
                    }
                }
            }
        }
        facet = qh.facets[facet].next;
    }
    if nummerge == 0 || !allmerges {
        return;
    }
    // make ridges in preparation for merging
    let mut facet = facetlist;
    while facet != 0 && qh.facets[facet].next != 0 {
        if qh.facets[facet].mergeridge && !qh.facets[facet].mergeridge2 {
            qh_makeridges(qh, facet);
        }
        facet = qh.facets[facet].next;
    }
    for merge in qh.facet_mergeset.as_ref().map(|s| s.elements()).unwrap_or_default() {
        // restore the missing neighbors
        if qh.merges[merge].mergetype == MRGDUPRIDGE {
            // only between simplicial facets
            let (f1, f2) = (qh.merges[merge].facet1, qh.merges[merge].facet2);
            if qh.facets[f2].mergeridge2 && crate::qset_r::qh_setin(qh.facets[f2].neighbors.as_ref(), f1) != 0 {
                panic!("qhull topological error (qh_mark_dupridges): multiple dupridges for f{} and f{}, including reverse", qh.facets[f1].id, qh.facets[f2].id);
            }
            let mut nb = qh.facets[f2].neighbors.take();
            crate::qset_r::qh_setappend(&mut qh.qhmem, &mut nb, f1);
            qh.facets[f2].neighbors = nb;
            qh_makeridges(qh, f1); // and the missing ridges
        }
    }
}

/// Pops qh.facet_mergeset from the temp stack, replaces it by a new temp set and pushes the old one back on top
/// (qh_forcedmerges / qh_flippedmerges); returns the old set.
fn swap_out_facet_mergeset(qh: &mut QhT, who: &str) -> crate::qset_r::SetT {
    let popped = crate::qset_r::qh_settemppop(&mut qh.qhmem);
    let othermerges = qh.facet_mergeset.take().expect("facet_mergeset");
    if othermerges.id != popped {
        panic!("qhull internal error ({who}): facet_mergeset not at top of tempstack");
    }
    let t = qh.TEMPsize;
    qh.facet_mergeset = Some(crate::qset_r::qh_settemp(&mut qh.qhmem, t));
    crate::qset_r::qh_settemppush(&mut qh.qhmem, Some(&othermerges));
    othermerges
}

/// `qh_forcedmerges(qh, wasmerge)` (merge_r.c 1542-1636): merges each MRGdupridge pair (by replacement) the
/// narrower way (a flipped facet first when not too wide), merging degenerate / redundant facets after each; other
/// merges go back to qh.facet_mergeset; dupridge new facets are reset (MRGdegen if too few neighbors).
pub fn qh_forcedmerges(qh: &mut QhT, coords: &[RealT], wasmerge: &mut bool) {
    let (mut nummerge, mut numflip) = (0, 0);
    let mut wasdupridge = false;
    trace_merge_start(qh);
    let othermerges = swap_out_facet_mergeset(qh, "qh_forcedmerges");
    for merge in othermerges.elements() {
        if qh.merges[merge].mergetype != MRGDUPRIDGE {
            continue;
        }
        wasdupridge = true;
        trace_merge_start(qh);
        let facet1 = crate::poly_r::qh_getreplacement(qh, qh.merges[merge].facet1); // must exist, no qh_merge_degenredunant
        let facet2 = crate::poly_r::qh_getreplacement(qh, qh.merges[merge].facet2); // previously merged facet, if any
        if facet1 == facet2 {
            continue;
        }
        if crate::qset_r::qh_setin(qh.facets[facet2].neighbors.as_ref(), facet1) == 0 {
            panic!(
                "qhull internal error (qh_forcedmerges): f{} and f{} had a dupridge but as f{} and f{} they are no longer neighbors",
                qh.facets[qh.merges[merge].facet1].id,
                qh.facets[qh.merges[merge].facet2].id,
                qh.facets[facet1].id,
                qh.facets[facet2].id
            );
        }
        let (mut dist, mut mindist, mut maxdist) = crate::geom_r::qh_getdistance(qh, coords, facet1, facet2);
        let (dist2, mindist2, maxdist2) = crate::geom_r::qh_getdistance(qh, coords, facet2, facet1);
        qh_check_dupridge(qh, coords, facet1, dist, facet2, dist2);
        let wide = QH_WIDEDUPRIDGE * (qh.ONEmerge + qh.DISTround);
        let (merging, merged);
        if dist < dist2 {
            if qh.facets[facet2].flipped && !qh.facets[facet1].flipped && dist2 < wide {
                // prefer merge of flipped facet
                merging = facet2;
                merged = facet1;
                dist = dist2;
                mindist = mindist2;
                maxdist = maxdist2;
            } else {
                merging = facet1;
                merged = facet2;
            }
        } else if qh.facets[facet1].flipped && !qh.facets[facet2].flipped && dist < wide {
            // prefer merge of flipped facet
            merging = facet1;
            merged = facet2;
        } else {
            merging = facet2;
            merged = facet1;
            dist = dist2;
            mindist = mindist2;
            maxdist = maxdist2;
        }
        let _ = dist;
        let mt = qh.merges[merge].mergetype;
        qh_mergefacet(qh, coords, merging, merged, mt, Some((mindist, maxdist)), false);
        qh_merge_degenredundant(qh, coords); // better here than at end
        if qh.facets[facet1].flipped {
            numflip += 1;
        } else {
            nummerge += 1;
        }
    }
    for merge in othermerges.elements() {
        if qh.merges[merge].mergetype != MRGDUPRIDGE {
            crate::qset_r::qh_setappend(&mut qh.qhmem, &mut qh.facet_mergeset, merge);
        } // else qh_memfree
    }
    let mut om = Some(othermerges);
    crate::qset_r::qh_settempfree(&mut qh.qhmem, &mut om);
    if wasdupridge {
        let mut newfacet = qh.newfacet_list;
        while newfacet != 0 && qh.facets[newfacet].next != 0 {
            if qh.facets[newfacet].dupridge {
                qh.facets[newfacet].dupridge = false;
                qh.facets[newfacet].mergeridge = false;
                qh.facets[newfacet].mergeridge2 = false;
                if crate::qset_r::qh_setsize(qh.facets[newfacet].neighbors.as_ref()) < qh.hull_dim {
                    // not tested for MRGdupridge
                    qh_appendmergeset(qh, newfacet, newfacet, MRGDEGEN, 0.0, 1.0);
                }
            }
            newfacet = qh.facets[newfacet].next;
        }
        qh_merge_degenredundant(qh, coords);
    }
    if nummerge != 0 || numflip != 0 {
        *wasmerge = true;
    }
}

/// `qh_flippedmerges(qh, facetlist, wasmerge)` (merge_r.c 1459-1520): merges each flipped facet of facetlist into its
/// best neighbor (other merges go back to qh.facet_mergeset), then merges degenerate / redundant facets.
pub fn qh_flippedmerges(qh: &mut QhT, coords: &[RealT], facetlist: FacetId, wasmerge: &mut bool) {
    let mut nummerge = 0;
    let mut facet = facetlist;
    while facet != 0 && qh.facets[facet].next != 0 {
        if qh.facets[facet].flipped && !qh.facets[facet].visible {
            qh_appendmergeset(qh, facet, facet, MRGFLIP, 0.0, 1.0);
        }
        facet = qh.facets[facet].next;
    }
    let othermerges = swap_out_facet_mergeset(qh, "qh_flippedmerges");
    for merge in othermerges.elements() {
        let facet1 = qh.merges[merge].facet1;
        if qh.merges[merge].mergetype != MRGFLIP || qh.facets[facet1].visible {
            continue;
        }
        trace_merge_start(qh);
        let (neighbor, _dist, mindist, maxdist) = qh_findbestneighbor(qh, coords, facet1);
        let mt = qh.merges[merge].mergetype;
        qh_mergefacet(qh, coords, facet1, neighbor, mt, Some((mindist, maxdist)), false);
        nummerge += 1;
    }
    for merge in othermerges.elements() {
        let (f1, f2) = (qh.merges[merge].facet1, qh.merges[merge].facet2);
        if !(qh.facets[f1].visible || qh.facets[f2].visible) {
            crate::qset_r::qh_setappend(&mut qh.qhmem, &mut qh.facet_mergeset, merge);
        } // else qh_memfree
    }
    let mut om = Some(othermerges);
    crate::qset_r::qh_settempfree(&mut qh.qhmem, &mut om);
    qh_merge_degenredundant(qh, coords);
    if nummerge != 0 {
        *wasmerge = true;
    }
}

/// `qh_test_vneighbors(qh)` (merge_r.c 5260-5290): tests each new facet against the vertex neighbors it does not
/// border (qh_test_appendmerge, not simplicial); true if a merge was appended ('Qv' post-merging).
pub fn qh_test_vneighbors(qh: &mut QhT, coords: &[RealT]) -> bool {
    let mut nummerges = 0;
    if !qh.VERTEXneighbors {
        crate::poly2_r::qh_vertexneighbors(qh);
    }
    let mut newfacet = qh.newfacet_list;
    while newfacet != 0 && qh.facets[newfacet].next != 0 {
        qh.facets[newfacet].seen = false;
        newfacet = qh.facets[newfacet].next;
    }
    let mut newfacet = qh.newfacet_list;
    while newfacet != 0 && qh.facets[newfacet].next != 0 {
        qh.facets[newfacet].seen = true;
        qh.facets[newfacet].visitid = qh.visit_id;
        qh.visit_id += 1;
        for neighbor in qh.facets[newfacet].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default() {
            let _ = neighbor;
            qh.facets[newfacet].visitid = qh.visit_id; // FOREACHneighbor_(newfacet) newfacet->visitid= qh->visit_id
        }
        for vertex in qh.facets[newfacet].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
            for neighbor in qh.vertices[vertex].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default() {
                if qh.facets[neighbor].seen || qh.facets[neighbor].visitid == qh.visit_id {
                    continue;
                }
                if qh_test_appendmerge(qh, coords, newfacet, neighbor, false) {
                    nummerges += 1;
                }
            }
        }
        newfacet = qh.facets[newfacet].next;
    }
    nummerges > 0
}

/// `qh_all_merges(qh, othermerge, vneighbors)` (merge_r.c 223-334): processes qh.degen_mergeset and qh.facet_mergeset
/// (from its end: twisted or non-convex merges, then degenerate / redundant ones) until none is left, re-testing the
/// new facets (qh_getmergeset); reduces vertices (qh_reducevertices) as merges occurred, and with vneighbors tests the
/// vertex neighbors; finally clears f.newmerge and with 'Tc' checks convexity.
pub fn qh_all_merges(qh: &mut QhT, coords: &[RealT], othermerge: bool, vneighbors: bool) -> Result<(), crate::libqhull_r::QhRestart> {
    let mut othermerge = othermerge;
    let mut wasmerge;
    let mut numnewmerges = 0;
    loop {
        wasmerge = false;
        while crate::qset_r::qh_setsize(qh.facet_mergeset.as_ref()) > 0 || crate::qset_r::qh_setsize(qh.degen_mergeset.as_ref()) > 0 {
            if crate::qset_r::qh_setsize(qh.degen_mergeset.as_ref()) > 0 {
                qh_merge_degenredundant(qh, coords);
                wasmerge = true;
            }
            loop {
                let merge = crate::qset_r::qh_setdellast(qh.facet_mergeset.as_mut());
                if merge == 0 {
                    break;
                }
                let m = qh.merges[merge].clone(); // qh_memfree_: 'merge' is invalid
                let (facet1, facet2, mergetype) = (m.facet1, m.facet2, m.mergetype);
                if qh.facets[facet1].visible || qh.facets[facet2].visible {
                    continue;
                } else if (mergetype == MRGCOPLANAR || mergetype == MRGANGLECOPLANAR)
                    && qh.MERGEindependent
                    && ((!qh.facets[facet1].tested && qh.facets[facet1].newfacet) || (!qh.facets[facet2].tested && qh.facets[facet2].newfacet))
                {
                    continue;
                }
                if mergetype == MRGTWISTED {
                    qh_merge_twisted(qh, coords, facet1, facet2);
                } else {
                    qh_merge_nonconvex(qh, coords, facet1, facet2, mergetype);
                }
                numnewmerges += 1;
                qh_merge_degenredundant(qh, coords);
                wasmerge = true;
                if !(mergetype == MRGCONCAVE || mergetype == MRGCONCAVECOPLANAR || mergetype == MRGTWISTED || mergetype == MRGCOPLANAR || mergetype == MRGANGLECOPLANAR) {
                    panic!("qhull internal error (qh_all_merges): expecting concave, coplanar, or twisted merge.  Got merge f{} f{} mergetype {mergetype}", qh.facets[facet1].id, qh.facets[facet2].id);
                }
            }
            if qh.POSTmerging && qh.hull_dim <= QH_DIMREDUCEBUILD && numnewmerges > QH_MAXNEWMERGES {
                numnewmerges = 0;
                wasmerge = false;
                othermerge = false;
                qh_reducevertices(qh, coords); // otherwise large post merges too slow
            }
            let nl = qh.newfacet_list;
            qh_getmergeset(qh, coords, nl); // qh.facet_mergeset
        }
        if qh.VERTEXneighbors {
            // at least one merge
            let mut isreduce = false;
            if qh.POSTmerging && qh.hull_dim >= 4 {
                isreduce = true;
            } else if (qh.POSTmerging || !qh.MERGEexact) && (wasmerge || othermerge) && qh.hull_dim > 2 && qh.hull_dim <= QH_DIMREDUCEBUILD {
                isreduce = true;
            }
            if isreduce {
                wasmerge = false;
                othermerge = false;
                if qh_reducevertices(qh, coords) {
                    let nl = qh.newfacet_list;
                    qh_getmergeset(qh, coords, nl); // facet_mergeset
                    continue;
                }
            }
        }
        if vneighbors && qh_test_vneighbors(qh, coords) {
            continue;
        }
        break;
    }
    if wasmerge || othermerge {
        let mut newfacet = qh.newfacet_list;
        while newfacet != 0 && qh.facets[newfacet].next != 0 {
            qh.facets[newfacet].newmerge = false;
            newfacet = qh.facets[newfacet].next;
        }
    }
    if qh.CHECKfrequently && !qh.MERGEexact {
        qh.old_randomdist = qh.RANDOMdist;
        qh.RANDOMdist = false;
        let nl = qh.newfacet_list;
        crate::poly2_r::qh_checkconvex(qh, coords, nl, crate::poly2_r::QH_ALGORITHMFAULT)?;
        qh.RANDOMdist = qh.old_randomdist;
    }
    Ok(())
}

/// `qh_premerge(qh, apexpointid, maxcentrum, maxangle)` (merge_r.c 75-115): the merges after a new cone: none if
/// 'C-0' finds the cone clearly convex (qh_checkzero); else dupridges, coplanar-horizon cycles and forced merges (3-d
/// and up), flipped facets, then the non-convex merges (qh_getmergeset_initial, qh_all_merges) unless 'Qx' found no
/// merge.
pub fn qh_premerge(qh: &mut QhT, coords: &[RealT], _apexpointid: i32, maxcentrum: RealT, maxangle: RealT) -> Result<(), crate::libqhull_r::QhRestart> {
    let mut othermerge = false;
    if qh.ZEROcentrum && qh_checkzero(qh, coords, false) {
        return Ok(());
    }
    qh.centrum_radius = maxcentrum;
    qh.cos_max = maxangle;
    let nl = qh.newfacet_list;
    if qh.hull_dim >= 3 {
        qh_mark_dupridges(qh, nl, true); // facet_mergeset
        qh_mergecycle_all(qh, coords, nl, &mut othermerge);
        qh_forcedmerges(qh, coords, &mut othermerge); // qh.facet_mergeset
    } else {
        qh_mergecycle_all(qh, coords, nl, &mut othermerge);
    }
    let nl = qh.newfacet_list;
    qh_flippedmerges(qh, coords, nl, &mut othermerge);
    if !qh.MERGEexact || qh.ztotmerge != 0 {
        qh.POSTmerging = false;
        let nl = qh.newfacet_list;
        qh_getmergeset_initial(qh, coords, nl);
        qh_all_merges(qh, coords, othermerge, false)?;
    }
    Ok(())
}

/// `qh_hasmerge(mergeset, type, facetA, facetB)` (merge_r.c 1929-1940): true if mergeset holds a merge of the type
/// between the two facets, either way.
pub fn qh_hasmerge(qh: &QhT, mergeset: Option<&crate::qset_r::SetT>, mergetype: i32, facet_a: FacetId, facet_b: FacetId) -> bool {
    mergeset.map(|s| s.elements()).unwrap_or_default().into_iter().any(|m| {
        let mx = &qh.merges[m];
        mx.mergetype == mergetype && ((mx.facet1 == facet_a && mx.facet2 == facet_b) || (mx.facet1 == facet_b && mx.facet2 == facet_a))
    })
}

/// `qh_RATIOcoplanarapex` (user_r.h 808): prefer a coplanar apex by this ratio in qh_getpinchedmerges
pub const QH_RATIOCOPLANARAPEX: RealT = 3.0;
/// `qh_RATIOpinchedsubridge` (user_r.h 857): ratio for a pinched vertex in qh_findbest_pinchedvertex
pub const QH_RATIOPINCHEDSUBRIDGE: RealT = 10.0;
/// `qh_RATIOtrypinched` (user_r.h 866): try qh_getpinchedmerges above this ratio of the dupridge distance
pub const QH_RATIOTRYPINCHED: RealT = 4.0;

/// `qh_drop_mergevertex(qh, merge)` (merge_r.c 1064-1080): a dropped MRGvertices merge clears its ridges'
/// mergevertex (setting mergevertex2).
pub fn qh_drop_mergevertex(qh: &mut QhT, merge: usize) {
    if qh.merges[merge].mergetype == MRGVERTICES {
        let (r1, r2) = (qh.merges[merge].ridge1, qh.merges[merge].ridge2);
        qh.ridges[r1].mergevertex = false;
        qh.ridges[r1].mergevertex2 = true;
        qh.ridges[r2].mergevertex = false;
        qh.ridges[r2].mergevertex2 = true;
    }
}

/// `qh_remove_mergetype(qh, mergeset, type)` (merge_r.c 4447-4462): removes the merges of the type from
/// qh.vertex_mergeset (the only set it is called with).
pub fn qh_remove_mergetype(qh: &mut QhT, mergetype: i32) {
    let mut merge_i = 0i32;
    loop {
        let merge = qh.vertex_mergeset.as_ref().map_or(0, |s| s.e[merge_i as usize]);
        if merge == 0 {
            break;
        }
        if qh.merges[merge].mergetype == mergetype {
            crate::qset_r::qh_setdelnth(qh.vertex_mergeset.as_mut().expect("vertex_mergeset"), merge_i); // repeat with next merge
        } else {
            merge_i += 1;
        }
    }
}

/// `qh_next_vertexmerge(qh)` (merge_r.c 4157-4205): removes and returns the closest vertex merge of
/// qh.vertex_mergeset (dropping those with a deleted vertex); 0 if none. A closest merge wider than qh_WIDEpinched
/// times qh.ONEmerge ends qhull (a panic).
pub fn qh_next_vertexmerge(qh: &mut QhT) -> usize {
    let mut best_i = -1i32;
    let mut bestdist = crate::libqhull_r::REAL_MAX;
    let mut merge_i = 0i32;
    loop {
        let merge = qh.vertex_mergeset.as_ref().map_or(0, |s| s.e[merge_i as usize]);
        if merge == 0 {
            break;
        }
        let (v1, v2) = (qh.merges[merge].vertex1, qh.merges[merge].vertex2);
        if v1 == 0 || v2 == 0 {
            panic!("qhull internal error (qh_next_vertexmerge): expecting two vertices for vertex merge.");
        }
        if qh.vertices[v1].deleted || qh.vertices[v2].deleted {
            qh_drop_mergevertex(qh, merge);
            crate::qset_r::qh_setdelnth(qh.vertex_mergeset.as_mut().expect("vertex_mergeset"), merge_i);
            // merge_i--; merge_n--; qh_memfree
        } else {
            if qh.merges[merge].distance < bestdist {
                bestdist = qh.merges[merge].distance;
                best_i = merge_i;
            }
            merge_i += 1;
        }
    }
    if best_i < 0 {
        return 0;
    }
    let merge = qh.vertex_mergeset.as_ref().expect("vertex_mergeset").e[best_i as usize];
    if bestdist / qh.ONEmerge > QH_WIDEPINCHED {
        panic!(
            "qhull topology error (qh_next_vertexmerge): no nearly adjacent vertices to resolve the merge of v{} and v{}.  dist {bestdist} ({}x)",
            qh.vertices[qh.merges[merge].vertex1].id,
            qh.vertices[qh.merges[merge].vertex2].id,
            bestdist / qh.ONEmerge
        );
    }
    crate::qset_r::qh_setdelnth(qh.vertex_mergeset.as_mut().expect("vertex_mergeset"), best_i);
    merge
}

/// `qh_neighbor_vertices_facet(qh, vertexA, facet, vertices)` (merge_r.c 4067-4120): appends the unvisited vertices of
/// a simplicial facet, or of facet's ridges with vertexA towards visited neighbors.
pub fn qh_neighbor_vertices_facet(qh: &mut QhT, vertex_a: crate::libqhull_r::VertexId, facet: FacetId, vertices: &mut Option<crate::qset_r::SetT>) {
    let last_i = (qh.hull_dim - 2) as usize;
    if qh.facets[facet].simplicial {
        for vertex in qh.facets[facet].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
            if qh.vertices[vertex].visitid != qh.vertex_visit {
                qh.vertices[vertex].visitid = qh.vertex_visit;
                crate::qset_r::qh_setappend(&mut qh.qhmem, vertices, vertex);
            }
        }
    } else {
        for ridge in qh.facets[facet].ridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
            let r = &qh.ridges[ridge];
            let neighbor = if r.top == facet { r.bottom } else { r.top };
            if qh.facets[neighbor].visitid == qh.visit_id {
                let rv = r.vertices.as_ref().expect("vertices");
                let mut isridge = false;
                if rv.e[0] == vertex_a {
                    isridge = true;
                } else if last_i > 2 {
                    let (second, last) = (rv.e[1], rv.e[last_i]);
                    if qh.vertices[second].id >= qh.vertices[vertex_a].id && qh.vertices[last].id <= qh.vertices[vertex_a].id {
                        // vertices inverse sorted by id
                        if second == vertex_a || last == vertex_a || crate::qset_r::qh_setin(Some(rv), vertex_a) != 0 {
                            isridge = true;
                        }
                    }
                } else if rv.e[last_i] == vertex_a || (last_i > 1 && rv.e[1] == vertex_a) {
                    isridge = true;
                }
                if isridge {
                    for vertex in rv.elements() {
                        if qh.vertices[vertex].visitid != qh.vertex_visit {
                            qh.vertices[vertex].visitid = qh.vertex_visit;
                            crate::qset_r::qh_setappend(&mut qh.qhmem, vertices, vertex);
                        }
                    }
                }
            }
        }
    }
    qh.facets[facet].visitid = qh.visit_id - 1;
}

/// `qh_neighbor_vertices(qh, vertexA, subridge)` (merge_r.c 4022-4045): a temporary set of the vertices adjacent to
/// vertexA by a facet or ridge, other than vertexA and subridge; bumps qh.visit_id and qh.vertex_visit.
pub fn qh_neighbor_vertices(qh: &mut QhT, vertex_a: crate::libqhull_r::VertexId, subridge: &crate::qset_r::SetT) -> crate::qset_r::SetT {
    let t = qh.TEMPsize;
    let mut vertices = Some(crate::qset_r::qh_settemp(&mut qh.qhmem, t));
    qh.visit_id += 1;
    let nbs = qh.vertices[vertex_a].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default();
    for &neighbor in &nbs {
        qh.facets[neighbor].visitid = qh.visit_id;
    }
    qh.vertex_visit += 1;
    qh.vertices[vertex_a].visitid = qh.vertex_visit;
    for vertex in subridge.elements() {
        qh.vertices[vertex].visitid = qh.vertex_visit;
    }
    for (k, &neighbor) in nbs.iter().enumerate() {
        if k + 1 < nbs.len() {
            // no new ridges in last neighbor
            qh_neighbor_vertices_facet(qh, vertex_a, neighbor, &mut vertices);
        }
    }
    vertices.expect("vertices")
}

/// `qh_findbest_pinchedvertex(qh, merge, apex, nearestp, distp)` (merge_r.c 1219-1296): for a dupridge of two
/// simplicial new facets, the closest vertex pair to merge: duplicated vertices, else the apex or a subridge vertex
/// with its nearest subridge or neighbor vertex; (pinched, nearest, dist).
pub fn qh_findbest_pinchedvertex(qh: &mut QhT, coords: &[RealT], merge: usize, apex: crate::libqhull_r::VertexId) -> (crate::libqhull_r::VertexId, crate::libqhull_r::VertexId, RealT) {
    let (f1, f2) = (qh.merges[merge].facet1, qh.merges[merge].facet2);
    let (mut bestvertex, mut bestpinched) = (0, 0);
    let mut bestdist = crate::libqhull_r::REAL_MAX;
    let pincheddist = (qh.ONEmerge + qh.DISTround) * QH_RATIOPINCHEDSUBRIDGE;
    if !qh.facets[f1].simplicial || !qh.facets[f2].simplicial {
        panic!("qhull internal error (qh_findbest_pinchedvertex): expecting merge of adjacent, simplicial new facets.  f{} or f{} is not simplicial", qh.facets[f1].id, qh.facets[f2].id);
    }
    let dim = qh.hull_dim as usize;
    let pd = |qh: &QhT, a: usize, b: usize| {
        let (pa, pb) = (qh.vertices[a].point.expect("point"), qh.vertices[b].point.expect("point"));
        crate::geom2_r::qh_pointdist(&coords[pa..pa + dim], &coords[pb..pb + dim], qh.hull_dim)
    };
    let (v1, v2) = (qh.facets[f1].vertices.clone().expect("vertices"), qh.facets[f2].vertices.clone().expect("vertices"));
    let mut subridge = Some(crate::poly2_r::qh_vertexintersect_new(qh, &v1, &v2)); // new setT
    if crate::qset_r::qh_setsize(subridge.as_ref()) == qh.hull_dim {
        // duplicate vertices
        let (d, bv, bp) = crate::geom2_r::qh_vertex_bestdist2(qh, coords, subridge.as_ref().expect("subridge"));
        bestdist = d;
        bestvertex = bv;
        bestpinched = bp;
        if bestvertex == apex {
            bestvertex = bestpinched;
            bestpinched = apex;
        }
    } else {
        crate::qset_r::qh_setdel(subridge.as_mut(), apex);
        if crate::qset_r::qh_setsize(subridge.as_ref()) != qh.hull_dim - 2 {
            panic!(
                "qhull internal error (qh_findbest_pinchedvertex): expecting subridge of qh.hull_dim-2 vertices for the intersection of new facets f{} and f{} minus their apex.  Got {} vertices",
                qh.facets[f1].id,
                qh.facets[f2].id,
                crate::qset_r::qh_setsize(subridge.as_ref())
            );
        }
        let sr = subridge.as_ref().expect("subridge").elements();
        for &vertex in &sr {
            let dist = pd(qh, vertex, apex);
            if dist < bestdist {
                bestpinched = apex;
                bestvertex = vertex;
                bestdist = dist;
            }
        }
        if bestdist > pincheddist {
            for &vertex in &sr {
                for &vertex_a in &sr {
                    if qh.vertices[vertex_a].id > qh.vertices[vertex].id {
                        // once per vertex pair, do not compare addresses
                        let dist = pd(qh, vertex_a, vertex);
                        if dist < bestdist {
                            bestpinched = vertex_a;
                            bestvertex = vertex;
                            bestdist = dist;
                        }
                    }
                }
            }
        }
        if bestdist > pincheddist {
            let srset = subridge.clone().expect("subridge");
            for &vertex_a in &sr {
                let mut maybepinched = Some(qh_neighbor_vertices(qh, vertex_a, &srset)); // subridge and apex tested above
                for vertex in maybepinched.as_ref().map(|s| s.elements()).unwrap_or_default() {
                    let dist = pd(qh, vertex, vertex_a);
                    if dist < bestdist {
                        bestvertex = vertex;
                        bestpinched = vertex_a;
                        bestdist = dist;
                    }
                }
                crate::qset_r::qh_settempfree(&mut qh.qhmem, &mut maybepinched);
            }
        }
    }
    crate::qset_r::qh_setfree(&mut qh.qhmem, &mut subridge);
    if bestvertex == 0 {
        panic!("qhull internal error (qh_findbest_pinchedvertex): did not find best vertex for subridge of dupridge between f{} and f{}, while processing p{}", qh.facets[f1].id, qh.facets[f2].id, qh.furthest_id);
    }
    (bestpinched, bestvertex, bestdist)
}

/// `qh_rename_adjacentvertex(qh, oldvertex, newvertex, dist)` (merge_r.c 4478-4570): merges a pinched vertex into an
/// adjacent one: replaces it in its simplicial neighbors (or makes ridges where both occur), adds newvertex to the
/// non-simplicial ones, renames it in its ridges (qh_renamevertex) and partitions its point as coplanar. Traces are not
/// printed.
pub fn qh_rename_adjacentvertex(qh: &mut QhT, coords: &[RealT], oldvertex: crate::libqhull_r::VertexId, newvertex: crate::libqhull_r::VertexId, _dist: RealT) -> Result<(), crate::libqhull_r::QhRestart> {
    let oldsize = crate::qset_r::qh_setsize(qh.vertices[oldvertex].neighbors.as_ref());
    let newsize = crate::qset_r::qh_setsize(qh.vertices[newvertex].neighbors.as_ref());
    let mut maxdist2 = -crate::libqhull_r::REAL_MAX;
    let mut maxfacet = 0;
    qh.ztotmerge += 1; // zzinc_(Ztotmerge)
    if qh.vertices[oldvertex].deleted || qh.vertices[newvertex].deleted {
        return Ok(());
    }
    if oldsize == 0 || newsize == 0 {
        panic!(
            "qhull internal error (qh_rename_adjacentvertex): expecting neighbor facets for v{} and v{}.  Got {oldsize} and {newsize} neighbors resp.",
            qh.vertices[oldvertex].id,
            qh.vertices[newvertex].id
        );
    }
    for neighbor in qh.vertices[oldvertex].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default() {
        if qh.facets[neighbor].simplicial {
            if crate::qset_r::qh_setin(qh.facets[neighbor].vertices.as_ref(), newvertex) != 0 {
                qh_makeridges(qh, neighbor); // no longer simplicial, nummerge==0, skipped by qh_maybe_duplicateridge
            } else {
                crate::poly2_r::qh_replacefacetvertex(qh, neighbor, oldvertex, newvertex);
                let mut nb = qh.vertices[newvertex].neighbors.take();
                crate::qset_r::qh_setunique(&mut qh.qhmem, &mut nb, neighbor);
                qh.vertices[newvertex].neighbors = nb;
                let vs = qh.facets[neighbor].vertices.as_ref().map(|s| s.elements()).unwrap_or_default();
                qh_newvertices(qh, &vs); // for qh_update_vertexneighbors of vertex neighbors
            }
        }
    }
    let mut ridges = Some(qh_vertexridges(qh, oldvertex, true));
    for neighbor in qh.vertices[oldvertex].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default() {
        if !qh.facets[neighbor].simplicial {
            crate::poly2_r::qh_addfacetvertex(qh, neighbor, newvertex);
            let mut nb = qh.vertices[newvertex].neighbors.take();
            crate::qset_r::qh_setunique(&mut qh.qhmem, &mut nb, neighbor);
            qh.vertices[newvertex].neighbors = nb;
            let vs = qh.facets[neighbor].vertices.as_ref().map(|s| s.elements()).unwrap_or_default();
            qh_newvertices(qh, &vs); // for qh_update_vertexneighbors of vertex neighbors
            if qh.newfacet_list == qh.facet_tail {
                crate::poly_r::qh_removefacet(qh, neighbor); // add a neighbor to newfacet_list so that qh_partitionvisible has a newfacet
                crate::poly_r::qh_appendfacet(qh, neighbor);
                qh.facets[neighbor].newfacet = true;
            }
        }
    }
    let rl = ridges.as_ref().map(|s| s.elements()).unwrap_or_default();
    qh_renamevertex(qh, coords, oldvertex, newvertex, &rl, 0, 0); // ridges invalidated
    if qh.vertices[oldvertex].deleted && !qh.vertices[oldvertex].partitioned {
        let point = qh.vertices[oldvertex].point.expect("point");
        for neighbor in qh.vertices[newvertex].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default() {
            if !qh.facets[neighbor].visible {
                let dist2 = crate::geom_r::qh_distplane(qh, coords, point, neighbor);
                if dist2 > maxdist2 {
                    maxdist2 = dist2;
                    maxfacet = neighbor;
                }
            }
        }
        crate::libqhull_r::qh_partitioncoplanar(qh, coords, point, maxfacet, None, false)?; // !qh_ALL
        qh.vertices[oldvertex].partitioned = true;
    }
    crate::qset_r::qh_settempfree(&mut qh.qhmem, &mut ridges);
    Ok(())
}

/// `qh_merge_pinchedvertices(qh, apexpointid)` (merge_r.c 2668-2722): merges the vertex merges of
/// qh.vertex_mergeset one at a time, closest first (qh_rename_adjacentvertex; a MRGsubridge drops the others of its
/// type), then degenerate / redundant facets, with the visible, new facet and new vertex lists started empty.
pub fn qh_merge_pinchedvertices(qh: &mut QhT, coords: &[RealT], _apexpointid: i32) -> Result<(), crate::libqhull_r::QhRestart> {
    crate::poly2_r::qh_vertexneighbors(qh);
    if qh.visible_list != 0 || qh.newfacet_list != 0 || qh.newvertex_list != 0 {
        panic!("qhull internal error (qh_merge_pinchedvertices): qh.visible_list, newfacet_list, or newvertex_list not empty");
    }
    qh.visible_list = qh.facet_tail;
    qh.newfacet_list = qh.facet_tail;
    qh.newvertex_list = qh.vertex_tail;
    qh.isRenameVertex = true; // disable duplicate ridge vertices check in qh_checkfacet
    loop {
        let merge = qh_next_vertexmerge(qh); // only one at a time from qh_getpinchedmerges
        if merge == 0 {
            break;
        }
        trace_merge_start(qh);
        if qh.merges[merge].mergetype == MRGSUBRIDGE {
            qh_remove_mergetype(qh, MRGSUBRIDGE);
        }
        let (vertex, vertex2, dist) = (qh.merges[merge].vertex1, qh.merges[merge].vertex2, qh.merges[merge].distance);
        // qh_memfree(merge)
        qh_rename_adjacentvertex(qh, coords, vertex, vertex2, dist)?;
        qh_merge_degenredundant(qh, coords); // simplicial facets with both old and new vertices
    }
    qh.isRenameVertex = false;
    Ok(())
}

/// `qh_all_vertexmerges(qh, apexpointid, facet, retryfacet)` (merge_r.c 358-395): while vertex merges are pending,
/// merges the pinched vertices, updates the vertex neighbors, merges the non-convex facets (qh_getmergeset,
/// qh_all_merges), partitions the visible points and deletes the visible facets; returns the replacement of facet.
pub fn qh_all_vertexmerges(qh: &mut QhT, coords: &[RealT], apexpointid: i32, facet: FacetId) -> Result<FacetId, crate::libqhull_r::QhRestart> {
    let mut retryfacet = facet;
    while crate::qset_r::qh_setsize(qh.vertex_mergeset.as_ref()) > 0 {
        qh_merge_pinchedvertices(qh, coords, apexpointid)?;
        crate::poly2_r::qh_update_vertexneighbors(qh); // update neighbors of qh.newvertex_list from qh_newvertices for deleted facets on qh.visible_list
        let nl = qh.newfacet_list;
        qh_getmergeset(qh, coords, nl); // test ridges and merge non-convex facets
        qh_all_merges(qh, coords, true, false)?; // calls qh_reducevertices
        if qh.CHECKfrequently {
            let fl = qh.facet_list;
            crate::poly2_r::qh_checkpolygon(qh, fl);
        }
        crate::libqhull_r::qh_partitionvisible(qh, coords, false)?; // qh.visible_list qh.del_vertices
        if retryfacet != 0 {
            retryfacet = crate::poly_r::qh_getreplacement(qh, retryfacet);
        }
        crate::poly_r::qh_deletevisible(qh);
        crate::poly2_r::qh_resetlists(qh, false, true);
    }
    Ok(retryfacet)
}

/// `qh_getpinchedmerges(qh, apex, maxdupdist, iscoplanar)` (merge_r.c 1851-1925): for the dupridges of the new cone
/// (qh_mark_dupridges, not all merges), the closest pinched vertex pair: a coplanar apex (qh.coplanar_apex) or a
/// MRGsubridge vertex merge, when narrower than maxdupdist and not too wide; (found, iscoplanar). The dupridge merges
/// are deleted. The precision warning is printed only.
pub fn qh_getpinchedmerges(qh: &mut QhT, coords: &[RealT], apex: crate::libqhull_r::VertexId, maxdupdist: RealT) -> (bool, bool) {
    let (mut bestmerge, mut bestvertex, mut bestpinched) = (0usize, 0, 0);
    let mut bestdist = crate::libqhull_r::REAL_MAX / (QH_RATIOCOPLANARAPEX + 1.0); // allow *3.0
    let mut iscoplanar = false;
    let mut prevdist = crate::geom_r::fmax_(qh.ONEmerge + qh.DISTround, qh.MINoutside + qh.DISTround);
    crate::geom_r::maximize_(&mut prevdist, qh.max_outside);
    crate::geom_r::maximize_(&mut prevdist, -qh.min_vertex);
    let nl = qh.newfacet_list;
    qh_mark_dupridges(qh, nl, false); // qh.facet_mergeset, creates ridges
    for merge in qh.facet_mergeset.as_ref().map(|s| s.elements()).unwrap_or_default() {
        if qh.merges[merge].mergetype != MRGDUPRIDGE {
            panic!("qhull internal error (qh_getpinchedmerges): expecting MRGdupridge from qh_mark_dupridges.  Got mergetype {}", qh.merges[merge].mergetype);
        }
        // dist is distance between vertices
        let (pinched, nearest, dist) = qh_findbest_pinchedvertex(qh, coords, merge, apex);
        if pinched == apex && dist < QH_RATIOCOPLANARAPEX * bestdist {
            // prefer coplanar apex since it always works
            bestdist = dist / QH_RATIOCOPLANARAPEX;
            bestmerge = merge;
            bestpinched = pinched;
            bestvertex = nearest;
        } else if dist < bestdist {
            bestdist = dist;
            bestmerge = merge;
            bestpinched = pinched;
            bestvertex = nearest;
        }
    }
    let mut result = false;
    if bestmerge != 0 && bestdist < maxdupdist {
        let ratio = bestdist / prevdist;
        if ratio > QH_WIDEPINCHED {
            // trace, or precision warning QH7081 (printed only): will merge dupridge instead
        } else if bestpinched == apex {
            qh.coplanar_apex = qh.vertices[apex].point;
            iscoplanar = true;
            result = true;
        } else {
            // pinched in one facet but not the other facet, or in both: a MRGsubridge either way
            qh_appendvertexmerge(qh, bestpinched, bestvertex, MRGSUBRIDGE, bestdist, 0, 0);
            result = true;
        }
    }
    // delete MRGdupridge, qh_mark_dupridges is called a second time in qh_premerge
    while crate::qset_r::qh_setdellast(qh.facet_mergeset.as_mut()) != 0 {}
    (result, iscoplanar)
}

/// `qh_postmerge(qh, reason, maxcentrum, maxangle, vneighbors)` (merge_r.c 139-205): after the build, every facet is a
/// new facet; merges the non-convex ones (with 'Qx', reducing vertices first; flipped facets without premerge), and
/// with vneighbors tests vertex neighbors. The report is printed only.
pub fn qh_postmerge(qh: &mut QhT, coords: &[RealT], _reason: &str, maxcentrum: RealT, maxangle: RealT, vneighbors: bool) -> Result<(), crate::libqhull_r::QhRestart> {
    let mut othermerges = false;
    if qh.REPORTfreq != 0 || qh.IStracing != 0 {
        crate::libqhull_r::qh_buildtracing(qh, None, 0); // reports printed only
    }
    qh.centrum_radius = maxcentrum;
    qh.cos_max = maxangle;
    qh.POSTmerging = true;
    if qh.visible_list != qh.facet_list {
        // first call due to qh_buildhull, multiple calls if qh.POSTmerge
        qh.NEWfacets = true;
        qh.visible_list = qh.facet_list;
        qh.newfacet_list = qh.facet_list;
        let mut newfacet = qh.newfacet_list;
        while newfacet != 0 && qh.facets[newfacet].next != 0 {
            // all facets are new facets for qh_postmerge
            qh.facets[newfacet].newfacet = true;
            if !qh.facets[newfacet].simplicial {
                qh.facets[newfacet].newmerge = true; // test f.vertices for 'delridge'
            }
            newfacet = qh.facets[newfacet].next;
        }
        qh.newvertex_list = qh.vertex_list;
        let mut vertex = qh.vertex_list;
        while vertex != 0 && qh.vertices[vertex].next != 0 {
            qh.vertices[vertex].newfacet = true;
            vertex = qh.vertices[vertex].next;
        }
        if qh.VERTEXneighbors && qh.MERGEexact && qh.hull_dim <= QH_DIMREDUCEBUILD {
            qh_reducevertices(qh, coords); // qh_all_merges did not call qh_reducevertices for v.delridge
        }
        if !qh.PREmerge && !qh.MERGEexact {
            let nl = qh.newfacet_list;
            qh_flippedmerges(qh, coords, nl, &mut othermerges);
        }
    }
    let nl = qh.newfacet_list;
    qh_getmergeset_initial(qh, coords, nl);
    qh_all_merges(qh, coords, false, vneighbors)?; // calls qh_reducevertices before exiting
    let mut newfacet = qh.newfacet_list;
    while newfacet != 0 && qh.facets[newfacet].next != 0 {
        qh.facets[newfacet].newmerge = false; // was True if no vertex in f.vertices was 'delridge'
        newfacet = qh.facets[newfacet].next;
    }
    Ok(())
}
