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

/// `qh_facetintersect(qh, facetA, facetB, skipA, skipB, prepend)` (poly_r.c 374-418): the vertices of facetA without
/// the one opposite facetB (a new set with `prepend` empty slots first), and the indices of each facet in the other's
/// neighbors; (set, skipA, skipB).
pub fn qh_facetintersect(qh: &mut QhT, facet_a: FacetId, facet_b: FacetId, prepend: i32) -> (crate::qset_r::SetT, i32, i32) {
    let dim = qh.hull_dim as usize;
    let na = qh.facets[facet_a].neighbors.as_ref().expect("neighbors").e.clone();
    let nb = qh.facets[facet_b].neighbors.as_ref().expect("neighbors").e.clone();
    let (mut i, mut j) = (0usize, 0usize);
    let (mut skip_a, mut skip_b) = (-1i32, -1i32);
    if facet_b == na[0] {
        skip_a = 0;
    } else if facet_b == na[1] {
        skip_a = 1;
    } else if facet_b == na[2] {
        skip_a = 2;
    } else {
        i = 3;
        while i < dim {
            if facet_b == na[i] {
                skip_a = i as i32;
                break;
            }
            i += 1;
        }
    }
    if facet_a == nb[0] {
        skip_b = 0;
    } else if facet_a == nb[1] {
        skip_b = 1;
    } else if facet_a == nb[2] {
        skip_b = 2;
    } else {
        j = 3;
        while j < dim {
            if facet_a == nb[j] {
                skip_b = j as i32;
                break;
            }
            j += 1;
        }
    }
    if i >= dim || j >= dim {
        panic!("qhull internal error (qh_facetintersect): f{} or f{} not in other's neighbors", qh.facets[facet_a].id, qh.facets[facet_b].id);
    }
    let va = qh.facets[facet_a].vertices.clone().expect("vertices");
    let hull_dim = qh.hull_dim;
    let intersect = crate::qset_r::qh_setnew_delnthsorted(&mut qh.qhmem, &va, hull_dim, skip_a, prepend);
    (intersect, skip_a, skip_b)
}

/// `qh_makenewfacet(qh, vertices, toporient, horizon)` (poly_r.c 531-552): a new facet on `vertices` (moved to the
/// end of qh.vertex_list unless already new), with horizon as its first neighbor, appended to qh.facet_list.
pub fn qh_makenewfacet(qh: &mut QhT, vertices: crate::qset_r::SetT, toporient: bool, horizon: FacetId) -> FacetId {
    for vertex in vertices.elements() {
        if !qh.vertices[vertex].newfacet {
            qh_removevertex(qh, vertex);
            qh_appendvertex(qh, vertex);
        }
    }
    let newfacet = qh_newfacet(qh);
    qh.facets[newfacet].vertices = Some(vertices);
    if toporient {
        qh.facets[newfacet].toporient = true;
    }
    if horizon != 0 {
        let mut set = qh.facets[newfacet].neighbors.take();
        crate::qset_r::qh_setappend(&mut qh.qhmem, &mut set, horizon);
        qh.facets[newfacet].neighbors = set;
    }
    qh_appendfacet(qh, newfacet);
    newfacet
}

/// `qh_makenew_nonsimplicial(qh, visible, apex, numnew)` (poly_r.c 621-693, with merging): a new facet for each ridge
/// of the visible facet to a horizon facet (apex and the ridge's vertices), its f.samecycle for a coplanar horizon,
/// and (unless qh.NEWtentative) the horizon's neighbors and ridges updated; ridges between two visible facets are
/// deleted on their second visit. Returns the last new facet (0 if none).
pub fn qh_makenew_nonsimplicial(qh: &mut QhT, visible: FacetId, apex: crate::libqhull_r::VertexId, numnew: &mut i32) -> FacetId {
    use crate::qset_r::{qh_setappend, qh_setappend_set, qh_setdel, qh_setnew, qh_setreplace};
    let mut newfacet = 0;
    for ridge in qh.facets[visible].ridges.clone().map(|s| s.elements()).unwrap_or_default() {
        let r = &qh.ridges[ridge];
        let neighbor = if r.top == visible { r.bottom } else { r.top }; // otherfacet_
        if qh.facets[neighbor].visible {
            if !qh.NEWtentative && qh.facets[neighbor].visitid == qh.visit_id {
                if qh.traceridge == ridge {
                    qh.traceridge = 0;
                }
                let mut vs = qh.ridges[ridge].vertices.take(); // delete on 2nd visit
                crate::qset_r::qh_setfree(&mut qh.qhmem, &mut vs); // qh_memfree_(ridge)
            }
        } else {
            // neighbor is an horizon facet
            let toporient = qh.ridges[ridge].top == visible;
            let hull_dim = qh.hull_dim;
            let mut vertices = Some(qh_setnew(&mut qh.qhmem, hull_dim)); // makes sure this is quick
            qh_setappend(&mut qh.qhmem, &mut vertices, apex);
            let rv = qh.ridges[ridge].vertices.clone();
            qh_setappend_set(&mut qh.qhmem, &mut vertices, rv.as_ref());
            newfacet = qh_makenewfacet(qh, vertices.expect("vertices"), toporient, neighbor);
            *numnew += 1;
            if qh.facets[neighbor].coplanarhorizon {
                qh.facets[newfacet].mergehorizon = true;
                if !qh.facets[neighbor].seen {
                    qh.facets[newfacet].f = newfacet as u64; // f.samecycle
                    qh.facets[neighbor].f = newfacet as u64; // f.newcycle
                } else {
                    let samecycle = qh.facets[neighbor].f as usize; // f.newcycle
                    qh.facets[newfacet].f = qh.facets[samecycle].f; // samecycle->f.samecycle
                    qh.facets[samecycle].f = newfacet as u64;
                }
            }
            if qh.NEWtentative {
                if !qh.facets[neighbor].simplicial {
                    let mut set = qh.facets[newfacet].ridges.take();
                    qh_setappend(&mut qh.qhmem, &mut set, ridge);
                    qh.facets[newfacet].ridges = set;
                }
            } else {
                // qh_attachnewfacets
                if qh.facets[neighbor].seen {
                    if qh.facets[neighbor].simplicial {
                        panic!("qhull internal error (qh_makenew_nonsimplicial): simplicial f{} sharing two ridges with f{}", qh.facets[neighbor].id, qh.facets[visible].id);
                    }
                    let mut set = qh.facets[neighbor].neighbors.take();
                    qh_setappend(&mut qh.qhmem, &mut set, newfacet);
                    qh.facets[neighbor].neighbors = set;
                } else {
                    qh_setreplace(qh.facets[neighbor].neighbors.as_mut().expect("neighbors"), visible, newfacet);
                }
                if qh.facets[neighbor].simplicial {
                    qh_setdel(qh.facets[neighbor].ridges.as_mut(), ridge);
                    crate::poly2_r::qh_delridge(qh, ridge);
                } else {
                    let mut set = qh.facets[newfacet].ridges.take();
                    qh_setappend(&mut qh.qhmem, &mut set, ridge);
                    qh.facets[newfacet].ridges = set;
                    if toporient {
                        qh.ridges[ridge].top = newfacet;
                        qh.ridges[ridge].simplicialtop = true;
                    } else {
                        qh.ridges[ridge].bottom = newfacet;
                        qh.ridges[ridge].simplicialbot = true;
                    }
                }
            }
        }
        qh.facets[neighbor].seen = true;
    }
    newfacet
}

/// `qh_makenew_simplicial(qh, visible, apex, numnew)` (poly_r.c 726-761): a new facet for each horizon neighbor of a
/// simplicial visible facet (apex and the shared vertices, the orientation from the skip indices), its f.samecycle
/// for a coplanar horizon with premerge, and (unless qh.NEWtentative) the horizon's neighbor replaced. Returns the
/// last new facet (0 if none).
pub fn qh_makenew_simplicial(qh: &mut QhT, visible: FacetId, apex: crate::libqhull_r::VertexId, numnew: &mut i32) -> FacetId {
    let mut newfacet = 0;
    for neighbor in qh.facets[visible].neighbors.clone().map(|s| s.elements()).unwrap_or_default() {
        if !qh.facets[neighbor].seen && !qh.facets[neighbor].visible {
            let (mut vertices, horizonskip, visibleskip) = qh_facetintersect(qh, neighbor, visible, 1);
            vertices.e[0] = apex; // SETfirst_(vertices)= apex
            let _flip = (horizonskip & 0x1) ^ (visibleskip & 0x1);
            let toporient = if qh.facets[neighbor].toporient { horizonskip & 0x1 != 0 } else { (horizonskip & 0x1) ^ 0x1 != 0 };
            newfacet = qh_makenewfacet(qh, vertices, toporient, neighbor);
            *numnew += 1;
            if qh.facets[neighbor].coplanarhorizon && (qh.PREmerge || qh.MERGEexact) {
                // #ifndef qh_NOmerge
                qh.facets[newfacet].f = newfacet as u64; // f.samecycle
                qh.facets[newfacet].mergehorizon = true;
            }
            if !qh.NEWtentative {
                qh.facets[neighbor].neighbors.as_mut().expect("neighbors").e[horizonskip as usize] = newfacet;
            }
        }
    }
    newfacet
}

/// `qh_gethash(qh, hashsize, set, size, firstindex, skipelem)` (poly_r.c): the hash of set's elements from firstindex
/// but skipelem. C sums (or, past 6 elements, xors shifted) the elements' addresses; a vertex's address here is its
/// arena index, so the slots differ from C's, and only what does not depend on the slot order is C's (a ridge shared by
/// two new facets is matched the same way whatever the order; the order among duplicate ridges depends on C's heap
/// addresses).
pub fn qh_gethash(hashsize: i32, set: &crate::qset_r::SetT, size: i32, firstindex: i32, skipelem: usize) -> i32 {
    let e = |k: usize| set.e[firstindex as usize + k] as i64;
    let skip = skipelem as i64;
    let hash: i64 = match size - firstindex {
        1 => e(0).wrapping_sub(skip),
        2 => e(0).wrapping_add(e(1)).wrapping_sub(skip),
        3 => e(0).wrapping_add(e(1)).wrapping_add(e(2)).wrapping_sub(skip),
        4 => e(0).wrapping_add(e(1)).wrapping_add(e(2)).wrapping_add(e(3)).wrapping_sub(skip),
        5 => e(0).wrapping_add(e(1)).wrapping_add(e(2)).wrapping_add(e(3)).wrapping_add(e(4)).wrapping_sub(skip),
        6 => e(0).wrapping_add(e(1)).wrapping_add(e(2)).wrapping_add(e(3)).wrapping_add(e(4)).wrapping_add(e(5)).wrapping_sub(skip),
        _ => {
            let mut hash: i64 = 0;
            let mut i: u32 = 3;
            let mut k = 0usize;
            loop {
                let elem = e(k);
                k += 1;
                if elem != skip {
                    hash ^= (elem.wrapping_shl(i)).wrapping_add(elem.wrapping_shr(32 - i));
                    i += 3;
                    if i >= 32 {
                        i -= 32;
                    }
                }
                if set.e[firstindex as usize + k] == 0 {
                    break;
                }
            }
            hash
        }
    };
    if hashsize < 0 {
        panic!("qhull internal error: negative hashsize {hashsize} passed to qh_gethash [poly_r.c]");
    }
    let uresult = (hash as u32) % (hashsize as u32);
    uresult as i32
}

/// `qh_matchvertices(qh, firstindex, verticesA, skipA, verticesB, skipB, same)` (poly2_r.c): whether the vertices
/// of A from firstindex but skipA are those of B but one; (skipB, same) when they are.
pub fn qh_matchvertices(firstindex: i32, vertices_a: &crate::qset_r::SetT, skip_a: i32, vertices_b: &crate::qset_r::SetT) -> Option<(i32, bool)> {
    let mut a = firstindex as usize;
    let mut b = firstindex as usize;
    let skip_ap = skip_a as usize;
    let mut skip_bp: Option<usize> = None;
    loop {
        if a != skip_ap {
            loop {
                let eb = vertices_b.e[b];
                b += 1;
                if vertices_a.e[a] == eb {
                    break;
                }
                if skip_bp.is_some() {
                    return None;
                }
                skip_bp = Some(b); // one extra like FOREACH
            }
        }
        a += 1;
        if vertices_a.e[a] == 0 {
            break;
        }
    }
    let skip_bp = match skip_bp {
        Some(p) => p,
        None => {
            b += 1;
            b
        }
    };
    let skip_b = skip_bp as i32 - 1; // SETindex_(verticesB, skipB)
    let same = ((skip_a & 0x1) ^ (skip_b & 0x1)) == 0;
    Some((skip_b, same))
}

/// `qh_matchneighbor(qh, newfacet, newskip, hashsize, hashcount)` (poly_r.c): matches the ridge of newfacet opposite
/// newskip with a facet in qh.hash_table (the two become neighbors), else marks qh_DUPLICATEridge for a ridge of more
/// than two facets (with premerge or 'Qx'), else adds newfacet to the table.
pub fn qh_matchneighbor(qh: &mut QhT, newfacet: FacetId, newskip: i32, hashsize: i32, hashcount: &mut i32) -> Result<(), crate::libqhull_r::QhRestart> {
    use crate::libqhull_r::{qh_joggle_restart, QH_DUPLICATERIDGE};
    let mut newfound = false;
    let nv = qh.facets[newfacet].vertices.clone().expect("vertices");
    let hash = qh_gethash(hashsize, &nv, qh.hull_dim, 1, nv.e[newskip as usize]);
    // zinc_(Zhashlookup);
    let mut scan = hash as usize;
    loop {
        let facet = qh.hash_table.as_ref().expect("hash_table").e[scan];
        if facet == 0 {
            break;
        }
        if facet == newfacet {
            newfound = true;
        } else {
            // zinc_(Zhashtests);
            let fv = qh.facets[facet].vertices.clone().expect("vertices");
            if let Some((skip, same)) = qh_matchvertices(1, &nv, newskip, &fv) {
                if nv.e[newskip as usize] == fv.e[skip as usize] {
                    qh_joggle_restart(qh, "two new facets with the same vertices")?;
                    eprintln!(
                        "qhull topology warning (qh_matchneighbor): will merge vertices to undo new facets -- f{} and f{} have the same vertices (skip {skip}, skip {newskip})",
                        qh.facets[facet].id, qh.facets[newfacet].id
                    );
                }
                let ismatch = same == (qh.facets[newfacet].toporient ^ qh.facets[facet].toporient);
                let matchfacet = qh.facets[facet].neighbors.as_ref().expect("neighbors").e[skip as usize];
                if ismatch && matchfacet == 0 {
                    qh.facets[facet].neighbors.as_mut().expect("neighbors").e[skip as usize] = newfacet;
                    qh.facets[newfacet].neighbors.as_mut().expect("neighbors").e[newskip as usize] = facet;
                    *hashcount -= 1;
                    return Ok(());
                }
                if !qh.PREmerge && !qh.MERGEexact {
                    qh_joggle_restart(qh, "a ridge with more than two neighbors")?;
                    panic!(
                        "qhull topology error: facets f{}, f{} and f{} meet at a ridge with more than 2 neighbors.  Can not continue due to no qh.PREmerge and no 'Qx' (MERGEexact)",
                        qh.facets[facet].id,
                        qh.facets[newfacet].id,
                        if matchfacet == 0 { -1 } else { qh.facets[matchfacet].id as i64 }
                    );
                }
                qh.facets[newfacet].neighbors.as_mut().expect("neighbors").e[newskip as usize] = QH_DUPLICATERIDGE;
                qh.facets[newfacet].dupridge = true;
                crate::poly2_r::qh_addhash(newfacet, qh.hash_table.as_mut().expect("hash_table"), hashsize, hash);
                *hashcount += 1;
                if matchfacet != QH_DUPLICATERIDGE {
                    qh.facets[facet].neighbors.as_mut().expect("neighbors").e[skip as usize] = QH_DUPLICATERIDGE;
                    qh.facets[facet].dupridge = true;
                    if matchfacet != 0 {
                        let matchskip = crate::qset_r::qh_setindex(qh.facets[matchfacet].neighbors.as_ref(), facet);
                        if matchskip < 0 {
                            panic!("qhull topology error (qh_matchneighbor): matchfacet f{} is in f{} neighbors but not vice versa.  Can not continue.", qh.facets[matchfacet].id, qh.facets[facet].id);
                        }
                        qh.facets[matchfacet].neighbors.as_mut().expect("neighbors").e[matchskip as usize] = QH_DUPLICATERIDGE;
                        qh.facets[matchfacet].dupridge = true;
                        crate::poly2_r::qh_addhash(matchfacet, qh.hash_table.as_mut().expect("hash_table"), hashsize, hash);
                        *hashcount += 2;
                    }
                }
                return Ok(()); // end of duplicate ridge
            }
        }
        scan += 1;
        if scan >= hashsize as usize {
            scan = 0;
        }
    }
    if !newfound {
        qh.hash_table.as_mut().expect("hash_table").e[scan] = newfacet; // same as qh_addhash
    }
    *hashcount += 1;
    Ok(())
}

/// `qh_matchnewfacets(qh)` (poly_r.c 937-1031): the neighbors of the new (simplicial) facets among themselves through
/// a hash table of their ridges (qh_matchneighbor), duplicate ridges resolved by qh_matchdupridge (which may restart
/// qhull with joggle); returns the largest distance of a duplicate ridge's match.
pub fn qh_matchnewfacets(qh: &mut QhT, coords: &[crate::libqhull_r::RealT]) -> Result<crate::libqhull_r::RealT, crate::libqhull_r::QhRestart> {
    use crate::libqhull_r::{qh_joggle_restart, QH_DUPLICATERIDGE};
    let mut numnew = 0;
    let mut hashcount = 0;
    let mut maxdupdist: crate::libqhull_r::RealT = 0.0;
    let dim = qh.hull_dim;
    let mut newfacet = qh.newfacet_list;
    while newfacet != 0 && qh.facets[newfacet].next != 0 {
        numnew += 1;
        // inline qh_setzero(qh, newfacet->neighbors, 1, qh->hull_dim);
        let neighbors = qh.facets[newfacet].neighbors.as_mut().expect("neighbors");
        let m = neighbors.maxsize as usize;
        neighbors.e[m] = (dim + 1) as usize; // may be overwritten
        for k in 1..=(dim as usize) {
            neighbors.e[k] = 0;
        }
        newfacet = qh.facets[newfacet].next;
    }
    crate::poly2_r::qh_newhashtable(qh, numnew * (qh.hull_dim - 1)); // twice what is normally needed
    let hashsize = crate::qset_r::qh_setsize(qh.hash_table.as_ref());
    let mut newfacet = qh.newfacet_list;
    while newfacet != 0 && qh.facets[newfacet].next != 0 {
        if !qh.facets[newfacet].simplicial {
            panic!("qhull internal error (qh_matchnewfacets): expecting simplicial facets on qh.newfacet_list f{} for qh_matchneighbors, qh_matchneighbor, and qh_matchdupridge.  Got non-simplicial f{}", qh.facets[qh.newfacet_list].id, qh.facets[newfacet].id);
        }
        for newskip in 1..qh.hull_dim {
            // furthest/horizon already matched
            qh_matchneighbor(qh, newfacet, newskip, hashsize, &mut hashcount)?;
        }
        newfacet = qh.facets[newfacet].next;
    }
    if hashcount != 0 {
        // all neighbors matched, except for qh_DUPLICATEridge neighbors
        qh_joggle_restart(qh, "ridge with multiple neighbors")?;
        if hashcount != 0 {
            let mut newfacet = qh.newfacet_list;
            while newfacet != 0 && qh.facets[newfacet].next != 0 {
                if qh.facets[newfacet].dupridge {
                    // FOREACHneighbor_i_(qh, newfacet)
                    let n = crate::qset_r::qh_setsize(qh.facets[newfacet].neighbors.as_ref()) as usize;
                    for neighbor_i in 0..n {
                        let neighbor = qh.facets[newfacet].neighbors.as_ref().expect("neighbors").e[neighbor_i];
                        if neighbor == QH_DUPLICATERIDGE {
                            let maxdist2 = crate::poly2_r::qh_matchdupridge(qh, coords, newfacet, neighbor_i as i32, hashsize, &mut hashcount)?;
                            crate::geom_r::maximize_(&mut maxdupdist, maxdist2);
                        }
                    }
                }
                newfacet = qh.facets[newfacet].next;
            }
        }
    }
    if hashcount != 0 {
        panic!("qhull internal error (qh_matchnewfacets): {hashcount} neighbors did not match up");
    }
    // qh->IStracing >= 3: the unused hash entries (trace output)
    let mut table = qh.hash_table.take();
    crate::qset_r::qh_setfree(&mut qh.qhmem, &mut table);
    Ok(maxdupdist)
}

/// `qh_getreplacement(qh, visible)` (poly_r.c 505-515): follows f.replace from a visible facet to a facet that is not
/// visible (0 if none); an infinite loop ends qhull (a panic).
pub fn qh_getreplacement(qh: &QhT, visible: FacetId) -> FacetId {
    let mut count: u32 = 0;
    let mut result = visible;
    while result != 0 && qh.facets[result].visible {
        result = qh.facets[result].f as usize; // f.replace
        let c = count;
        count += 1;
        if c > qh.facet_id {
            panic!("qhull internal error (qh_infiniteloop): potential infinite loop detected.  If visible, f.replace.  If newfacet, f.samecycle");
        }
    }
    result
}

/// `qh_delfacet(qh, facet)` (poly_r.c): unlinks facet from qh.facet_list and frees its sets (with 'Tc' or 'Tv',
/// checks first that no pending merge references it).
pub fn qh_delfacet(qh: &mut QhT, facet: FacetId) {
    if (qh.CHECKfrequently || qh.VERIFYoutput) && !qh.NOerrexit {
        crate::merge_r::qh_checkdelfacet(qh, facet, qh.facet_mergeset.as_ref());
        crate::merge_r::qh_checkdelfacet(qh, facet, qh.degen_mergeset.as_ref());
        crate::merge_r::qh_checkdelfacet(qh, facet, qh.vertex_mergeset.as_ref());
    }
    if facet == qh.tracefacet {
        qh.tracefacet = 0;
    }
    if facet == qh.GOODclosest {
        qh.GOODclosest = 0;
    }
    qh_removefacet(qh, facet);
    let f = &mut qh.facets[facet];
    if !f.tricoplanar || f.keepcentrum {
        // qh_memfree_ of facet->normal and facet->center
        f.normal = Vec::new();
        f.center = None;
    }
    let mut sets = [f.neighbors.take(), f.ridges.take(), f.vertices.take(), f.outsideset.take(), f.coplanarset.take()];
    for s in sets.iter_mut() {
        if s.is_some() {
            crate::qset_r::qh_setfree(&mut qh.qhmem, s);
        }
    }
    // qh_memfree_(qh, facet, sizeof(facetT)): the arena entry stays, unreferenced
}

/// `qh_makenewplanes(qh)` (poly_r.c 566-577): the hyperplanes of the new facets that will not merge into the horizon; with
/// joggle, qh.min_vertex lowered to -Wnewvertexmax.
pub fn qh_makenewplanes(qh: &mut QhT, coords: &[crate::libqhull_r::RealT]) -> Result<(), crate::libqhull_r::QhRestart> {
    let mut newfacet = qh.newfacet_list;
    while newfacet != 0 && qh.facets[newfacet].next != 0 {
        if !qh.facets[newfacet].mergehorizon {
            crate::geom_r::qh_setfacetplane(qh, coords, newfacet)?; // updates Wnewvertexmax
        }
        newfacet = qh.facets[newfacet].next;
    }
    if qh.JOGGLEmax < crate::libqhull_r::REAL_MAX / 2.0 {
        let w = -qh.wnewvertexmax;
        crate::geom_r::minimize_(&mut qh.min_vertex, w);
    }
    Ok(())
}

/// `qh_deletevisible(qh)` (poly_r.c 323-349): deletes the visible facets and the vertices of qh.del_vertices.
pub fn qh_deletevisible(qh: &mut QhT) {
    let mut numvisible = 0;
    let mut visible = qh.visible_list;
    while visible != 0 && qh.facets[visible].visible {
        let nextfacet = qh.facets[visible].next;
        numvisible += 1;
        qh_delfacet(qh, visible); // f.ridges deleted or moved elsewhere, deleted f.vertices on qh.del_vertices
        visible = nextfacet;
    }
    if numvisible != qh.num_visible {
        panic!("qhull internal error (qh_deletevisible): qh->num_visible {} is not number of visible facets {numvisible}", qh.num_visible);
    }
    qh.num_visible = 0;
    // zadd_ / zmax_ statistics
    for vertex in qh.del_vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
        crate::poly2_r::qh_delvertex(qh, vertex);
    }
    if let Some(dv) = qh.del_vertices.as_mut() {
        crate::qset_r::qh_settruncate(dv, 0);
    }
}

/// `qh_update_vertexneighbors_cone(qh)` (poly_r.c 1387-1446): with qh.VERTEXneighbors, drops the visible facets from
/// the neighbors of the new vertices and adds the new facets to their vertices' neighbors; a vertex of a visible facet
/// that is not new, not deleted and has only visible neighbors (every one without qh.VERTEXneighbors) goes on
/// qh.del_vertices.
pub fn qh_update_vertexneighbors_cone(qh: &mut QhT) {
    if qh.VERTEXneighbors {
        let mut vertex = qh.newvertex_list;
        while vertex != 0 && qh.vertices[vertex].next != 0 {
            let mut nb = qh.vertices[vertex].neighbors.take();
            if let Some(set) = nb.as_mut() {
                let mut k = 0i32;
                while (k as usize) < set.e.len() && set.e[k as usize] != 0 {
                    let neighbor = set.e[k as usize];
                    if qh.facets[neighbor].visible {
                        crate::qset_r::qh_setdelnth(set, k); // neighborp--: repeat
                    } else {
                        k += 1;
                    }
                }
            }
            qh.vertices[vertex].neighbors = nb;
            vertex = qh.vertices[vertex].next;
        }
        let mut newfacet = qh.newfacet_list;
        while newfacet != 0 && qh.facets[newfacet].next != 0 {
            for v in qh.facets[newfacet].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
                let mut nb = qh.vertices[v].neighbors.take();
                crate::qset_r::qh_setappend(&mut qh.qhmem, &mut nb, newfacet);
                qh.vertices[v].neighbors = nb;
            }
            newfacet = qh.facets[newfacet].next;
        }
        let mut visible = qh.visible_list;
        while visible != 0 && qh.facets[visible].visible {
            for v in qh.facets[visible].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
                if !qh.vertices[v].newfacet && !qh.vertices[v].deleted {
                    let anynotvisible = qh.vertices[v]
                        .neighbors
                        .as_ref()
                        .map(|s| s.elements())
                        .unwrap_or_default()
                        .into_iter()
                        .any(|n| !qh.facets[n].visible);
                    if anynotvisible {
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

/// `qh_attachnewfacets(qh)` (poly_r.c 136-215): attaches the tentative new facets to the horizon: deletes the visible
/// facets' ridges with each other and with simplicial horizon facets, points each horizon facet at its new facet in
/// place of the visible one (f.replace), NULLs the visible facets' first ridge and neighbor, and clears
/// qh.NEWtentative (qh.NEWfacets set).
pub fn qh_attachnewfacets(qh: &mut QhT) {
    if qh.CHECKfrequently {
        crate::merge_r::qh_checkdelridge(qh);
    }
    qh.visit_id += 1;
    let mut visible = qh.visible_list;
    while visible != 0 && qh.facets[visible].visible {
        qh.facets[visible].visitid = qh.visit_id;
        for ridge in qh.facets[visible].ridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
            let r = &qh.ridges[ridge];
            let neighbor = if r.top == visible { r.bottom } else { r.top };
            if qh.facets[neighbor].visitid == qh.visit_id || (!qh.facets[neighbor].visible && qh.facets[neighbor].simplicial) {
                if !qh.facets[neighbor].visible {
                    crate::qset_r::qh_setdel(qh.facets[neighbor].ridges.as_mut(), ridge); // delete ridge for simplicial horizon
                }
                crate::poly2_r::qh_delridge(qh, ridge); // delete on second visit
            }
        }
        visible = qh.facets[visible].next;
    }
    let mut newfacet = qh.newfacet_list;
    while newfacet != 0 && qh.facets[newfacet].next != 0 {
        let horizon = qh.facets[newfacet].neighbors.as_ref().expect("neighbors").e[0];
        if qh.facets[horizon].simplicial {
            let mut vis = 0;
            for neighbor in qh.facets[horizon].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default() {
                // may have more than one horizon ridge
                if qh.facets[neighbor].visible {
                    if vis != 0 {
                        let idx = crate::qset_r::qh_setindex(qh.facets[horizon].neighbors.as_ref(), neighbor);
                        if crate::qset_r::qh_setequal_skip(qh.facets[newfacet].vertices.as_ref().expect("vertices"), 0, qh.facets[horizon].vertices.as_ref().expect("vertices"), idx) != 0 {
                            vis = neighbor;
                            break;
                        }
                    } else {
                        vis = neighbor;
                    }
                }
            }
            if vis != 0 {
                qh.facets[vis].f = newfacet as u64; // f.replace
                crate::qset_r::qh_setreplace(qh.facets[horizon].neighbors.as_mut().expect("neighbors"), vis, newfacet);
            } else {
                panic!("qhull internal error (qh_attachnewfacets): could not find visible facet for horizon f{} of newfacet f{}", qh.facets[horizon].id, qh.facets[newfacet].id);
            }
        } else {
            // non-simplicial, with a ridge for newfacet
            let mut k = 0usize;
            loop {
                let neighbor = qh.facets[horizon].neighbors.as_ref().map_or(0, |s| s.e[k]);
                if neighbor == 0 {
                    break;
                }
                if qh.facets[neighbor].visible {
                    qh.facets[neighbor].f = newfacet as u64; // may hold for many new facets
                    let idx = crate::qset_r::qh_setindex(qh.facets[horizon].neighbors.as_ref(), neighbor);
                    crate::qset_r::qh_setdelnth(qh.facets[horizon].neighbors.as_mut().expect("neighbors"), idx); // repeat
                } else {
                    k += 1;
                }
            }
            let mut nb = qh.facets[horizon].neighbors.take();
            crate::qset_r::qh_setappend(&mut qh.qhmem, &mut nb, newfacet);
            qh.facets[horizon].neighbors = nb;
            let ridge = qh.facets[newfacet].ridges.as_ref().expect("ridges").e[0];
            if qh.ridges[ridge].top == horizon {
                qh.ridges[ridge].bottom = newfacet;
                qh.ridges[ridge].simplicialbot = true;
            } else {
                qh.ridges[ridge].top = newfacet;
                qh.ridges[ridge].simplicialtop = true;
            }
        }
        newfacet = qh.facets[newfacet].next;
    }
    let mut visible = qh.visible_list;
    while visible != 0 && qh.facets[visible].visible {
        if let Some(r) = qh.facets[visible].ridges.as_mut() {
            r.e[0] = 0;
        }
        if let Some(n) = qh.facets[visible].neighbors.as_mut() {
            n.e[0] = 0;
        }
        visible = qh.facets[visible].next;
    }
    qh.NEWtentative = false;
    qh.NEWfacets = true;
}
