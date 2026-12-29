//! CGAL/boost/graph/Euler_operations.h (CGAL 5.4): the Euler operations the corefinement calls, on
//! `Surface_mesh`, with the helpers of CGAL/boost/graph/internal/helpers.h they use.

use crate::surface_mesh::{SM_Halfedge_index, Surface_mesh};

/// internal/helpers.h:52-56 `set_vertex_halfedge(h, g)`
fn set_vertex_halfedge(h: SM_Halfedge_index, g: &Surface_mesh) {
    g.set_halfedge_v(g.target(h), h);
}

/// internal/helpers.h:116-125 `insert_halfedge(h, f, g)`: `h` after `f` in `f`'s face
fn insert_halfedge(h: SM_Halfedge_index, f: SM_Halfedge_index, g: &Surface_mesh) {
    g.set_next(h, g.next(f));
    g.set_next(f, h);
    g.set_face(h, g.face(f));
}

/// Euler_operations.h:186-219 `split_vertex(h1, h2, g)`: a new vertex and a new edge between the
/// targets of `h1` and `h2` (the same vertex); returns the new halfedge whose target is the old
/// vertex
pub fn split_vertex(h1: SM_Halfedge_index, h2: SM_Halfedge_index, g: &mut Surface_mesh) -> SM_Halfedge_index {
    debug_assert!(h1 != h2);
    debug_assert!(g.target(h1) == g.target(h2));

    let hnew = g.add_edge_empty();
    let mut hnewopp = g.opposite(hnew);
    let vnew = g.add_vertex_empty();
    insert_halfedge(hnew, h2, g);
    insert_halfedge(hnewopp, h1, g);
    g.set_target(hnew, g.target(h1));

    let end = hnewopp;
    loop {
        g.set_target(hnewopp, vnew);
        hnewopp = g.opposite(g.next(hnewopp));
        if hnewopp == end {
            break;
        }
    }

    set_vertex_halfedge(hnew, g);
    // internal::set_constant_vertex_is_border(g, target(hnew, g));
    set_vertex_halfedge(hnewopp, g);
    // internal::set_constant_vertex_is_border(g, target(hnewopp, g));
    hnew
}

/// Euler_operations.h:226-229 `split_edge(h, g)`: `opposite(split_vertex(prev(h), opposite(h)))`,
/// the new halfedge pointing to the inserted vertex, followed by `h`
pub fn split_edge(h: SM_Halfedge_index, g: &mut Surface_mesh) -> SM_Halfedge_index {
    let p = g.prev(h);
    let o = g.opposite(h);
    let r = split_vertex(p, o, g);
    g.opposite(r)
}

// ---- R1045: the Euler operations `PMP::remove_degenerate_faces` / `remove_degenerate_edges` call
// (repair_degeneracies.h, CGAL 5.4), with the internal helpers they use ----

use crate::surface_mesh::{SM_Edge_index, SM_Face_index, SM_Vertex_index};

/// internal/helpers.h:30-34 `set_border(h, g)`: `set_face(h, null_face())`
fn set_border(h: SM_Halfedge_index, g: &Surface_mesh) {
    g.set_face(h, Surface_mesh::null_face());
}

/// internal/helpers.h:68-77 `close_tip(h, v, g)`: `opposite(h)` after `h`, `h` pointing to `v`
fn close_tip_v(h: SM_Halfedge_index, v: SM_Vertex_index, g: &Surface_mesh) {
    g.set_next(h, g.opposite(h));
    g.set_target(h, v);
    g.set_halfedge_v(v, h);
}

/// internal/helpers.h:80-88 `insert_tip(h, h2, g)`
fn insert_tip(h: SM_Halfedge_index, h2: SM_Halfedge_index, g: &Surface_mesh) {
    g.set_next(h, g.next(h2));
    g.set_next(h2, g.opposite(h));
    g.set_target(h, g.target(h2));
}

/// internal/helpers.h:91-96 `remove_tip(h, g)`
fn remove_tip(h: SM_Halfedge_index, g: &Surface_mesh) {
    g.set_next(h, g.next(g.opposite(g.next(h))));
}

/// internal/helpers.h:99-109 `set_face_in_face_loop(h, f, g)`
fn set_face_in_face_loop(mut h: SM_Halfedge_index, f: SM_Face_index, g: &Surface_mesh) {
    let end = h;
    loop {
        g.set_face(h, f);
        h = g.next(h);
        if h == end {
            break;
        }
    }
}

/// helpers.h:762-777 `internal::swap_vertices(p, q, g)`: the two vertices exchange their
/// halfedges (and the variables their values)
fn swap_vertices(p: &mut SM_Vertex_index, q: &mut SM_Vertex_index, g: &Surface_mesh) {
    let hq = g.halfedge_v(*q);
    let hp = g.halfedge_v(*p);
    for h in g.halfedges_around_target(hq) {
        g.set_target(h, *p);
    }
    for h in g.halfedges_around_target(hp) {
        g.set_target(h, *q);
    }
    g.set_halfedge_v(*p, hq);
    g.set_halfedge_v(*q, hp);
}

/// graph_traits_Surface_mesh.h:362-366 `add_edge(sm)` then `halfedge(e, g)`: the even halfedge
/// of the new edge
fn halfedge_of_new_edge(g: &mut Surface_mesh) -> SM_Halfedge_index {
    let h = g.add_edge_empty();
    g.halfedge_e(g.edge(h))
}

/// Euler_operations.h:36-80 `EulerImpl::join_face(h, g)`
pub fn join_face(h: SM_Halfedge_index, g: &mut Surface_mesh) -> SM_Halfedge_index {
    let hop = g.opposite(h);
    let hprev = g.prev(h);
    let gprev = g.prev(hop);
    let f = g.face(h);
    let f2 = g.face(hop);

    remove_tip(hprev, g);

    remove_tip(gprev, g);

    if !g.is_border_h(hop) {
        g.remove_face(f2);
    }
    let fnull = g.is_border_h(h);

    let mut hprev2 = hprev;
    while hprev2 != gprev {
        hprev2 = g.next(hprev2);
        g.set_face(hprev2, f);
    }

    if !fnull {
        g.set_halfedge_f(f, hprev);
    }
    g.set_halfedge_v(g.target(hprev), hprev);
    g.set_halfedge_v(g.target(gprev), gprev);

    let e = g.edge(h);
    g.remove_edge(e);
    hprev
}

/// Euler_operations.h:110-155 `join_vertex(h, g)`: joins `source(h)` into `target(h)`; returns
/// `prev(opposite(h))`
pub fn join_vertex(h: SM_Halfedge_index, g: &mut Surface_mesh) -> SM_Halfedge_index {
    let hop = g.opposite(h);
    let hprev = g.prev(hop);
    let gprev = g.prev(h);
    let hnext = g.next(hop);
    let gnext = g.next(h);
    let v_to_remove = g.target(hop);
    let v = g.target(h);

    for ieb in g.halfedges_around_target(hop) {
        g.set_target(ieb, v);
    }

    g.set_next(hprev, hnext);
    g.set_next(gprev, gnext);
    g.set_halfedge_v(v, gprev);

    if !g.is_border_h(gprev) {
        g.set_halfedge_f(g.face(gprev), gprev);
    }
    if !g.is_border_h(hprev) {
        g.set_halfedge_f(g.face(hprev), hprev);
    }
    let e = g.edge(h);
    g.remove_edge(e);
    g.remove_vertex(v_to_remove);

    hprev
}

/// Euler_operations.h:287-305 `split_face(h1, h2, g)`: a new edge from `target(h1)` to
/// `target(h2)` splits their face; returns the new halfedge `hnew` (after `h2`, in `face(h1)`'s
/// loop)
pub fn split_face(h1: SM_Halfedge_index, h2: SM_Halfedge_index, g: &mut Surface_mesh) -> SM_Halfedge_index {
    let hnew = halfedge_of_new_edge(g);
    let fnew = g.add_face_empty();
    insert_tip(hnew, h2, g);
    insert_tip(g.opposite(hnew), h1, g);
    g.set_face(hnew, g.face(h1));
    set_face_in_face_loop(g.opposite(hnew), fnew, g);
    g.set_halfedge_f(g.face(hnew), hnew);
    g.set_halfedge_f(g.face(g.opposite(hnew)), g.opposite(hnew));
    hnew
}

/// Euler_operations.h:503-546 `Euler::remove_face(h, g)`: removes `face(h)`, and the edges and
/// vertices that become isolated
pub fn remove_face(mut h: SM_Halfedge_index, g: &mut Surface_mesh) {
    debug_assert!(!g.is_border_h(h));
    let f = g.face(h);

    let end = h;
    loop {
        set_border(h, g);
        let nh = g.next(h);
        let h_border = g.is_border_h(g.opposite(h));
        let nh_bborder = g.is_border_h(g.opposite(nh));

        if h_border && nh_bborder && g.next(g.opposite(nh)) == g.opposite(h) {
            let t = g.target(h);
            g.remove_vertex(t);
            if h != end {
                let e = g.edge(h);
                g.remove_edge(e);
            }
        } else {
            if nh_bborder {
                set_vertex_halfedge(g.opposite(g.next(g.opposite(nh))), g);
                remove_tip(h, g);
            }
            if h_border {
                set_vertex_halfedge(g.opposite(g.next(h)), g);
                remove_tip(g.prev(g.opposite(h)), g);
                if h != end {
                    let e = g.edge(h);
                    g.remove_edge(e);
                }
            }
        }
        h = nh;
        if h == end {
            break;
        }
    }
    g.remove_face(f);

    if g.is_border_h(g.opposite(h)) {
        let e = g.edge(h);
        g.remove_edge(e);
    }
}

/// Euler_operations.h:1137-1149 `fill_hole(h, g)`: a new face on the border cycle of `h`
pub fn fill_hole(h: SM_Halfedge_index, g: &mut Surface_mesh) {
    let f = g.add_face_empty();
    for hd in g.halfedges_around_face(h) {
        g.set_face(hd, f);
    }
    g.set_halfedge_f(f, h);
}

/// Euler_operations.h:1175-1203 `add_center_vertex(h, g)`: a new vertex inside `face(h)` joined
/// to each of its vertices; returns `next(h)` after the operation, a halfedge to the new vertex
pub fn add_center_vertex(h: SM_Halfedge_index, g: &mut Surface_mesh) -> SM_Halfedge_index {
    let hnew = halfedge_of_new_edge(g);
    let vnew = g.add_vertex_empty();
    close_tip_v(hnew, vnew, g);
    insert_tip(g.opposite(hnew), h, g);
    g.set_face(hnew, g.face(h));
    g.set_halfedge_f(g.face(h), h);
    let mut h2 = g.next(g.opposite(hnew));
    while g.next(h2) != hnew {
        let gnew = halfedge_of_new_edge(g);
        insert_tip(gnew, hnew, g);
        insert_tip(g.opposite(gnew), h2, g);
        let fnew = g.add_face_empty();
        g.set_face(h2, fnew);
        g.set_face(gnew, fnew);
        g.set_face(g.next(gnew), fnew);
        g.set_halfedge_f(g.face(h2), h2);
        h2 = g.next(g.opposite(gnew));
    }
    g.set_face(g.next(hnew), g.face(hnew));
    set_vertex_halfedge(hnew, g);
    hnew
}

/// Euler_operations.h:1234-1260 `remove_center_vertex(h, g)`: removes `target(h)` and merges its
/// faces; returns `prev(h)`
pub fn remove_center_vertex(h: SM_Halfedge_index, g: &mut Surface_mesh) -> SM_Halfedge_index {
    // h points to the vertex that gets removed
    let mut h2 = g.opposite(g.next(h));
    let hret = g.prev(h);
    while h2 != h {
        let gprev = g.prev(h2);
        set_vertex_halfedge(gprev, g);
        remove_tip(gprev, g);

        let f = g.face(h2);
        g.remove_face(f);

        let gnext = g.opposite(g.next(h2));
        let e = g.edge(h2);
        g.remove_edge(e);
        h2 = gnext;
    }
    set_vertex_halfedge(hret, g);
    remove_tip(hret, g);
    let t = g.target(h);
    g.remove_vertex(t);
    let e = g.edge(h);
    g.remove_edge(e);
    set_face_in_face_loop(hret, g.face(hret), g);
    g.set_halfedge_f(g.face(hret), hret);
    hret
}

/// Euler_operations.h:1406-1501 `collapse_edge(e, g)`: collapses `e` into the target `v1` of
/// `halfedge(e, g)` (the halfedge the edge descriptor keeps); returns `v1`
pub fn collapse_edge(e: SM_Edge_index, g: &mut Surface_mesh) -> SM_Vertex_index {
    let pq = g.halfedge_e(e);
    let qp = g.opposite(pq);
    let pt = g.opposite(g.prev(pq));
    let qb = g.opposite(g.prev(qp));

    let l_top_face_exists = !g.is_border_h(pq);
    let l_bottom_face_exists = !g.is_border_h(qp);
    let l_top_left_face_exists = l_top_face_exists && !g.is_border_h(pt);
    let l_bottom_right_face_exists = l_bottom_face_exists && !g.is_border_h(qb);

    let mut q = g.target(pq);
    let mut p = g.source(pq);

    let mut l_p_erased = false;

    if l_top_face_exists {
        if l_top_left_face_exists {
            join_face(pt, g);
        } else {
            remove_face(g.opposite(pt), g);

            if !l_bottom_face_exists {
                l_p_erased = true;
            }
        }
    }

    if l_bottom_face_exists {
        if l_bottom_right_face_exists {
            join_face(qb, g);
        } else {
            if !l_top_face_exists {
                l_p_erased = true;

                // q will be removed, swap p and q
                swap_vertices(&mut p, &mut q, g);
            }

            remove_face(g.opposite(qb), g);
        }
    }

    if !l_p_erased {
        join_vertex(pq, g);
    }

    q
}

/// Euler_operations.h:1662-1697 `flip_edge(h, g)`: rotates the edge of `h` by one vertex in the
/// direction of the face orientation
pub fn flip_edge(h: SM_Halfedge_index, g: &mut Surface_mesh) {
    let s = g.source(h);
    let t = g.target(h);
    let nh = g.next(h);
    let nnh = g.next(nh);
    let oh = g.opposite(h);
    let noh = g.next(oh);
    let nnoh = g.next(noh);
    let s2 = g.target(nh);
    let t2 = g.target(noh);
    let fh = g.face(h);
    let foh = g.face(oh);

    if g.halfedge_v(s) == oh {
        g.set_halfedge_v(s, nnh);
    }
    if g.halfedge_v(t) == h {
        g.set_halfedge_v(t, nnoh);
    }
    g.set_next(h, nnoh);
    g.set_next(oh, nnh);
    g.set_target(h, t2);
    g.set_target(oh, s2);
    g.set_next(nh, h);
    g.set_next(noh, oh);
    g.set_next(nnoh, nh);
    g.set_next(nnh, noh);
    g.set_face(nnoh, fh);
    g.set_face(nnh, foh);
    g.set_halfedge_f(fh, h);
    g.set_halfedge_f(foh, oh);
}

/// Euler_operations.h:1702-1797 `does_satisfy_link_condition(e, g)`: the collapse of `e` keeps
/// the surface a 2-manifold
pub fn does_satisfy_link_condition(e: SM_Edge_index, g: &Surface_mesh) -> bool {
    use crate::boost::graph::helpers::{is_border_vertex, is_tetrahedron};

    let v0_v1 = g.halfedge_e(e);
    let v1_v0 = g.opposite(v0_v1);

    let v0 = g.target(v1_v0);
    let v1 = g.target(v0_v1);

    let v_l = g.target(g.next(v0_v1));
    let v_r = g.target(g.next(v1_v0));

    // halfedges_around_source(v, g) is halfedges_around_source(halfedge(v, g)) of
    // opposite(halfedge(v, g)) (iterator.h 779-785)
    for v0_k in g.halfedges_around_source(g.opposite(g.halfedge_v(v0))) {
        if v0_k != v0_v1 {
            let k = g.target(v0_k);

            for k_v1 in g.halfedges_around_source(g.opposite(g.halfedge_v(k))) {
                if g.target(k_v1) == v1 {
                    let l_is_face = (v_l == k && !g.is_border_h(v0_v1)) || (v_r == k && !g.is_border_h(v1_v0));

                    if !l_is_face {
                        return false;
                    }
                }
            }
        }
    }

    // detect isolated triangle (or triangle attached to a mesh with non-manifold vertices)
    if !g.is_border_h(v0_v1) && g.is_border_h(g.opposite(g.next(v0_v1))) && g.is_border_h(g.opposite(g.prev(v0_v1))) {
        return false;
    }
    if !g.is_border_h(v1_v0) && g.is_border_h(g.opposite(g.next(v1_v0))) && g.is_border_h(g.opposite(g.prev(v1_v0))) {
        return false;
    }

    if !g.is_border_h(v0_v1) && !g.is_border_h(v1_v0) {
        if is_border_vertex(v0, g).is_some() && is_border_vertex(v1, g).is_some() {
            return false;
        } else {
            if is_tetrahedron(v0_v1, g) {
                return false;
            }
            if g.next(v0_v1) == g.opposite(g.prev(v1_v0)) && g.prev(v0_v1) == g.opposite(g.next(v1_v0)) {
                return false;
            }
        }
    }

    true
}

/// Euler_operations.h:1340-1382 `add_face_to_border(h1, h2, g)`: a new face on the border between
/// `h1` and `h2` closed by a new edge from `target(h1)` to `target(h2)`; returns the new halfedge
/// that is in the new face
pub fn add_face_to_border(h1: SM_Halfedge_index, h2: SM_Halfedge_index, g: &mut Surface_mesh) -> SM_Halfedge_index {
    let f = g.add_face_empty();
    let newh = halfedge_of_new_edge(g);
    let newhop = g.opposite(newh);

    g.set_next(newhop, g.next(h2));

    g.set_next(h2, newh);

    g.set_next(newh, g.next(h1));

    g.set_next(h1, newhop);

    g.set_target(newh, g.target(h1));
    g.set_target(newhop, g.target(h2));

    // make the vertices point to the border halfedge
    g.set_halfedge_v(g.target(h2), newhop);
    set_border(newhop, g);

    for hafib in g.halfedges_around_face(newh) {
        g.set_face(hafib, f);
    }

    g.set_halfedge_f(f, newh);

    newh
}
