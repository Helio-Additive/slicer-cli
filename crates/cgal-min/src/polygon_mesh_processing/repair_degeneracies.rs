//! CGAL/Polygon_mesh_processing/repair_degeneracies.h (CGAL 5.4): `remove_degenerate_faces` and
//! the `remove_degenerate_edges` / `remove_a_border_edge` it calls, on `Surface_mesh<Epick::Point_3>`
//! with the default named parameters, as libslic3r calls them (TextureToColor/Repair.hpp 100 and
//! 178: `PMP::remove_degenerate_faces(cgal_mesh)`).
//!
//! The `std::set`s of the C++ are ordered sets here with the same order: faces, vertices and
//! halfedges by index; an edge set (`Edge_set`) by the edge's index, keeping the descriptor that was
//! inserted first, since a `SM_Edge_index` keeps the halfedge it was made from and
//! `halfedge(e, tm)` (which `collapse_edge` starts from) reads that halfedge.
//!
//! Not ported: the debug output under `CGAL_PMP_REMOVE_DEGENERATE_FACES_DEBUG`; the
//! `preserve_genus(false)` arm of `remove_degenerate_edges` is ported (libslic3r keeps the default,
//! true).

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use crate::boost::graph::euler_operations as euler;
use crate::boost::graph::helpers::{is_border_vertex, is_triangle};
use crate::boost::graph::selection::is_selection_a_topological_disk;
use crate::kernel::function_objects::compare_distance_3;
use crate::polygon_mesh_processing::shape_predicates::{degenerate_edges, degenerate_faces, is_degenerate_edge, is_degenerate_triangle_face};
use crate::surface_mesh::{size_type, Point_3, SM_Edge_index, SM_Face_index, SM_Halfedge_index, SM_Vertex_index, Surface_mesh};
use crate::union_find::Union_find;

type vertex_descriptor = SM_Vertex_index;
type halfedge_descriptor = SM_Halfedge_index;
type edge_descriptor = SM_Edge_index;
type face_descriptor = SM_Face_index;

/// `std::set<edge_descriptor>`: ordered by the edge's index; an insert of an edge already in the
/// set keeps the descriptor (and so the halfedge) that is there
#[derive(Debug, Clone, Default)]
pub struct Edge_set {
    map: BTreeMap<size_type, SM_Edge_index>,
}

impl Edge_set {
    pub fn new() -> Self {
        Edge_set { map: BTreeMap::new() }
    }
    /// `insert(e).second`
    pub fn insert(&mut self, e: SM_Edge_index) -> bool {
        match self.map.entry(e.idx()) {
            std::collections::btree_map::Entry::Vacant(v) => {
                v.insert(e);
                true
            }
            std::collections::btree_map::Entry::Occupied(_) => false,
        }
    }
    /// `erase(e)`: the number removed
    pub fn erase(&mut self, e: SM_Edge_index) -> usize {
        usize::from(self.map.remove(&e.idx()).is_some())
    }
    /// `count(e)`
    pub fn count(&self, e: SM_Edge_index) -> usize {
        usize::from(self.map.contains_key(&e.idx()))
    }
    /// `*begin()`
    pub fn first(&self) -> Option<SM_Edge_index> {
        self.map.values().next().copied()
    }
    /// the element after the one of index `idx` (`++it`)
    fn next_after(&self, idx: size_type) -> Option<SM_Edge_index> {
        use std::ops::Bound::{Excluded, Unbounded};
        self.map.range((Excluded(idx), Unbounded)).next().map(|(_, e)| *e)
    }
    pub fn is_empty(&self) -> bool {
        self.map.is_empty()
    }
    pub fn len(&self) -> usize {
        self.map.len()
    }
    /// the descriptors in the set's order
    pub fn iter(&self) -> impl Iterator<Item = &SM_Edge_index> + Clone {
        self.map.values()
    }
}

/// `std::set<Point_3>`'s order: `Epick::Point_3`'s `operator<`, `Less_xyz_3` (lexicographic)
#[derive(Debug, Clone, Copy)]
struct Xyz(Point_3);

impl PartialEq for Xyz {
    fn eq(&self, other: &Self) -> bool {
        self.cmp(other) == std::cmp::Ordering::Equal
    }
}
impl Eq for Xyz {}
impl PartialOrd for Xyz {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}
impl Ord for Xyz {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        for i in 0..3 {
            if self.0[i] < other.0[i] {
                return std::cmp::Ordering::Less;
            }
            if other.0[i] < self.0[i] {
                return std::cmp::Ordering::Greater;
            }
        }
        std::cmp::Ordering::Equal
    }
}

/// `Point_3 < Point_3` (`Less_xyz_3`)
fn point_less(p: &Point_3, q: &Point_3) -> bool {
    Xyz(*p) < Xyz(*q)
}

/// `Point_3 == Point_3` (`Equal_3`)
fn point_eq(p: &Point_3, q: &Point_3) -> bool {
    p[0] == q[0] && p[1] == q[1] && p[2] == q[2]
}

/// repair_degeneracies.h:955-970 `internal::Less_vertex_point`: `Less_xyz_3` of the vertices'
/// points
#[allow(non_camel_case_types)]
struct Less_vertex_point<'a> {
    m_vpmap: &'a Surface_mesh,
}

impl Less_vertex_point<'_> {
    fn call(&self, v1: vertex_descriptor, v2: vertex_descriptor) -> bool {
        point_less(&self.m_vpmap.point(v1), &self.m_vpmap.point(v2))
    }
}

/// boost/algorithm/minmax_element.hpp 57-119 `detail::basic_minmax_element(first, last, comp)`
/// (`boost::minmax_element` with a predicate): the positions of a minimum and a maximum, with
/// boost's own comparison order
fn boost_minmax_element<T: Copy>(v: &[T], comp: impl Fn(T, T) -> bool) -> (usize, usize) {
    let last = v.len();
    if last == 0 {
        return (last, last);
    }
    let mut first = 0usize;
    let mut min_result = first;
    let mut max_result = first;

    // if only one element
    let mut second = first + 1;
    if second == last {
        return (min_result, max_result);
    }

    // treat first pair separately (only one comparison for first two elements)
    let mut potential_min_result = last;
    if comp(v[first], v[second]) {
        max_result = second;
    } else {
        min_result = second;
        potential_min_result = first;
    }

    // then each element by pairs, with at most 3 comparisons per pair
    second += 1;
    first = second;
    if first != last {
        second += 1;
    }
    while second != last {
        if comp(v[first], v[second]) {
            if comp(v[first], v[min_result]) {
                min_result = first;
                potential_min_result = last;
            }
            if comp(v[max_result], v[second]) {
                max_result = second;
            }
        } else {
            if comp(v[second], v[min_result]) {
                min_result = second;
                potential_min_result = first;
            }
            if comp(v[max_result], v[first]) {
                max_result = first;
            }
        }
        second += 1;
        first = second;
        if first != last {
            second += 1;
        }
    }

    // if odd number of elements, treat last element
    if first != last {
        if comp(v[first], v[min_result]) {
            min_result = first;
            potential_min_result = last;
        } else if comp(v[max_result], v[first]) {
            max_result = first;
        }
    }

    // resolve min_result being incorrect with one extra comparison
    // (in which case potential_min_result is necessarily the correct result)
    if potential_min_result != last && !comp(v[min_result], v[potential_min_result]) {
        min_result = potential_min_result;
    }

    (min_result, max_result)
}

/// repair_degeneracies.h:974-1214 `remove_a_border_edge(ed, tm, input_range, edge_set, face_set)`:
/// removes a border edge even if it does not satisfy the link condition; the null vertex when the
/// removal would change the topology
pub fn remove_a_border_edge(ed: edge_descriptor, tm: &mut Surface_mesh, input_range: &mut Edge_set, edge_set: &mut Edge_set, face_set: &mut BTreeSet<face_descriptor>) -> vertex_descriptor {
    let mut h = tm.halfedge_e(ed);

    if tm.is_border_h(h) {
        h = tm.opposite(h);
    }

    let opp_h = tm.opposite(h);

    if euler::does_satisfy_link_condition(tm.edge(h), tm) {
        edge_set.erase(ed);
        input_range.erase(ed);
        let mut h = tm.halfedge_e(ed);
        if tm.is_border_h(h) {
            h = tm.opposite(h);
        }

        let prev_e = tm.edge(tm.prev(h));
        edge_set.erase(prev_e);
        input_range.erase(prev_e);
        face_set.remove(&tm.face(h));

        return euler::collapse_edge(ed, tm);
    }

    // collect edges that have one vertex in the link of
    // the vertices of h and one of the vertex of h as other vertex
    let mut common_incident_edges = Edge_set::new();
    for hos in tm.halfedges_around_source(h) {
        for hot in tm.halfedges_around_target(h) {
            if tm.target(hos) == tm.source(hot) {
                common_incident_edges.insert(tm.edge(hot));
                common_incident_edges.insert(tm.edge(hos));
            }
        }
    }

    // in the following loop, we visit define a connected component of
    // faces bounded by edges in common_incident_edges and h. We look
    // for the maximal one. This set of faces is the one that will
    // disappear while collapsing ed
    let mut marked_faces: BTreeSet<face_descriptor> = BTreeSet::new();

    let mut queue: Vec<halfedge_descriptor> = Vec::new();
    queue.push(tm.opposite(tm.next(h)));
    queue.push(tm.opposite(tm.prev(h)));
    marked_faces.insert(tm.face(h));

    loop {
        let mut boundary: Vec<halfedge_descriptor> = Vec::new();
        while let Some(back) = queue.pop() {
            let fback = tm.face(back);
            if common_incident_edges.count(tm.edge(back)) != 0 {
                boundary.push(back);
                continue;
            }

            if fback == Surface_mesh::null_face() || !marked_faces.insert(fback) {
                continue;
            }

            queue.push(tm.opposite(tm.next(back)));
            if tm.is_border_h(*queue.last().expect("pushed")) {
                return Surface_mesh::null_vertex();
            }

            queue.push(tm.opposite(tm.prev(back)));
            if tm.is_border_h(*queue.last().expect("pushed")) {
                return Surface_mesh::null_vertex();
            }
        }

        debug_assert!(boundary.len() == 2);
        common_incident_edges.erase(tm.edge(boundary[0]));
        common_incident_edges.erase(tm.edge(boundary[1]));
        if !tm.is_border_h(boundary[0]) || common_incident_edges.is_empty() {
            queue.push(boundary[0]);
        }
        if !tm.is_border_h(boundary[1]) || common_incident_edges.is_empty() {
            queue.push(boundary[1]);
        }
        if common_incident_edges.is_empty() {
            break;
        }
    }

    // hk1 and hk2 are bounding the region that will be removed.
    // The edge of hk2 will be removed and hk2 will be replaced
    // by the opposite edge of hk1
    let mut hk1 = queue[0];
    let mut hk2 = *queue.last().expect("non-empty");
    if tm.target(hk1) != tm.source(hk2) {
        std::mem::swap(&mut hk1, &mut hk2);
    }

    if !is_selection_a_topological_disk(&marked_faces, tm) {
        return Surface_mesh::null_vertex();
    }

    if tm.is_border_h(hk1) && tm.is_border_h(hk2) {
        return Surface_mesh::null_vertex();
    }

    // collect vertices and edges to remove and do remove faces
    let mut edges_to_remove = Edge_set::new();
    let mut vertices_to_remove: BTreeSet<vertex_descriptor> = BTreeSet::new();
    for &fd in marked_faces.iter() {
        let mut hd = tm.halfedge_f(fd);
        for _ in 0..3 {
            edges_to_remove.insert(tm.edge(hd));
            vertices_to_remove.insert(tm.target(hd));
            hd = tm.next(hd);
        }
    }

    let vkept = tm.source(hk1);

    //back-up next, prev halfedge pointers to be restored after removal
    let hp = tm.prev(opp_h);
    let hn = tm.next(opp_h);
    let hk1_opp_next = tm.next(hk2);
    let hk1_opp_prev = tm.prev(hk2);
    let hk1_opp_face = tm.face(hk2);

    // we will remove the target of hk2, update vertex pointers
    for hot in tm.halfedges_around_target(hk2) {
        tm.set_target(hot, vkept);
    }

    // update halfedge pointers since hk2 will be removed
    tm.set_halfedge_v(vkept, tm.opposite(hk1));
    tm.set_halfedge_v(tm.target(hk1), hk1);

    // do not remove hk1 and its vertices
    vertices_to_remove.remove(&vkept);
    vertices_to_remove.remove(&tm.target(hk1));
    edges_to_remove.erase(tm.edge(hk1));

    let hk2_equals_hp = hk2 == hp;

    // remove vertices
    for &vd in vertices_to_remove.iter() {
        tm.remove_vertex(vd);
    }

    // remove edges
    for &ed in edges_to_remove.iter() {
        edge_set.erase(ed);
        input_range.erase(ed);
        tm.remove_edge(ed);
    }

    // remove faces
    for &fd in marked_faces.iter() {
        face_set.remove(&fd);
        tm.remove_face(fd);
    }

    // now update pointers
    tm.set_face(tm.opposite(hk1), hk1_opp_face);
    if !hk2_equals_hp {
        tm.set_next(hp, hn);
        tm.set_next(tm.opposite(hk1), hk1_opp_next);
        tm.set_next(hk1_opp_prev, tm.opposite(hk1));
        tm.set_halfedge_f(hk1_opp_face, tm.opposite(hk1));
    } else {
        tm.set_next(hk1_opp_prev, tm.opposite(hk1));
        tm.set_next(tm.opposite(hk1), hn);
    }

    vkept
}

/// The named parameters of `remove_degenerate_edges` / `remove_degenerate_faces` libslic3r's
/// path can reach: `preserve_genus` (default true). The vertex point map is the mesh's points and
/// the traits `Epick`, the defaults.
#[derive(Debug, Clone, Copy)]
pub struct Remove_degenerate_parameters {
    pub preserve_genus: bool,
}

impl Default for Remove_degenerate_parameters {
    /// `parameters::all_default()`
    fn default() -> Self {
        Remove_degenerate_parameters { preserve_genus: true }
    }
}

/// repair_degeneracies.h:1228-1729 `remove_degenerate_edges(edge_range, tmesh, face_set, np)`:
/// collapses the edges of length zero of the range; `face_set` is kept up to date (faces removed
/// leave it, new degenerate faces enter it). True if every such edge was removed.
pub fn remove_degenerate_edges_in(edge_range: &Edge_set, tmesh: &mut Surface_mesh, face_set: &mut BTreeSet<face_descriptor>, np: &Remove_degenerate_parameters) -> bool {
    let vpmap_point = |tm: &Surface_mesh, v: vertex_descriptor| tm.point(v);

    let mut _nb_deg_faces: usize = 0;
    let mut all_removed = false;
    let mut some_removed = true;
    let preserve_genus = np.preserve_genus;

    // The input edge range needs to be kept up-to-date
    let mut local_edge_range = edge_range.clone();

    // collect edges of length 0
    while some_removed && !all_removed {
        some_removed = false;
        all_removed = true;
        let mut degenerate_edges_to_remove = Edge_set::new();
        degenerate_edges(local_edge_range.iter(), tmesh, &mut |e| {
            degenerate_edges_to_remove.insert(e);
        });

        // first try to remove all collapsable edges
        let mut it = degenerate_edges_to_remove.first();
        while let Some(e) = it {
            if euler::does_satisfy_link_condition(e, tmesh) {
                let h = tmesh.halfedge_e(e);
                local_edge_range.erase(e);
                degenerate_edges_to_remove.erase(e);

                // remove edges that could also be set for removal
                if tmesh.face(h) != Surface_mesh::null_face() {
                    _nb_deg_faces += 1;
                    let prev_e = tmesh.edge(tmesh.prev(h));
                    degenerate_edges_to_remove.erase(prev_e);
                    local_edge_range.erase(prev_e);
                    face_set.remove(&tmesh.face(h));
                }

                if tmesh.face(tmesh.opposite(h)) != Surface_mesh::null_face() {
                    _nb_deg_faces += 1;
                    let prev_opp_e = tmesh.edge(tmesh.prev(tmesh.opposite(h)));
                    degenerate_edges_to_remove.erase(prev_opp_e);
                    local_edge_range.erase(prev_opp_e);
                    face_set.remove(&tmesh.face(tmesh.opposite(h)));
                }

                //now remove the edge
                euler::collapse_edge(e, tmesh);

                // some_removed is not updated on purpose because if nothing
                //  happens below then nothing can be done
                it = degenerate_edges_to_remove.first();
            } else {
                // link condition not satisfied
                it = degenerate_edges_to_remove.next_after(e.idx());
            }
        }

        while let Some(ed) = degenerate_edges_to_remove.first() {
            degenerate_edges_to_remove.erase(ed);
            local_edge_range.erase(ed);

            let h = tmesh.halfedge_e(ed);

            if euler::does_satisfy_link_condition(ed, tmesh) {
                // remove edges that could also be set for removal
                if tmesh.face(h) != Surface_mesh::null_face() {
                    _nb_deg_faces += 1;
                    let prev_e = tmesh.edge(tmesh.prev(h));
                    degenerate_edges_to_remove.erase(prev_e);
                    local_edge_range.erase(prev_e);
                    face_set.remove(&tmesh.face(h));
                }

                if tmesh.face(tmesh.opposite(h)) != Surface_mesh::null_face() {
                    _nb_deg_faces += 1;
                    let prev_opp_e = tmesh.edge(tmesh.prev(tmesh.opposite(h)));
                    degenerate_edges_to_remove.erase(prev_opp_e);
                    local_edge_range.erase(prev_opp_e);
                    face_set.remove(&tmesh.face(tmesh.opposite(h)));
                }

                //now remove the edge
                euler::collapse_edge(ed, tmesh);
                some_removed = true;
            } else {
                // link condition not satisfied
                // handle the case when the edge is incident to a triangle hole
                // we first fill the hole and try again
                if tmesh.is_border_e(ed) {
                    let mut hd = tmesh.halfedge_e(ed);
                    if !tmesh.is_border_h(hd) {
                        hd = tmesh.opposite(hd);
                    }

                    if is_triangle(hd, tmesh) {
                        if !preserve_genus {
                            euler::fill_hole(hd, tmesh);
                            degenerate_edges_to_remove.insert(ed); // reinsert the edge for future processing
                            local_edge_range.insert(ed);
                        } else {
                            all_removed = false;
                        }

                        continue;
                    }

                    let vd = remove_a_border_edge(ed, tmesh, &mut local_edge_range, &mut degenerate_edges_to_remove, face_set);
                    if vd == Surface_mesh::null_vertex() {
                        all_removed = false;
                    } else {
                        some_removed = true;
                    }

                    continue;
                } else {
                    let hd = tmesh.halfedge_e(ed);
                    // if both vertices are boundary vertices we can't do anything
                    let mut impossible = false;
                    for h in tmesh.halfedges_around_target(hd) {
                        if tmesh.is_border_h(h) {
                            impossible = true;
                            break;
                        }
                    }

                    if impossible {
                        impossible = false;
                        for h in tmesh.halfedges_around_source(hd) {
                            if tmesh.is_border_h(h) {
                                impossible = true;
                                break;
                            }
                        }

                        if impossible {
                            all_removed = false;
                            continue;
                        }
                    }
                }

                //backup central point
                let pt = vpmap_point(tmesh, tmesh.source(tmesh.halfedge_e(ed)));

                // mark faces of the link of each endpoints of the edge which collapse is not topologically valid
                let mut marked_faces: BTreeSet<face_descriptor> = BTreeSet::new();

                //   first endpoint
                for hd in tmesh.halfedges_around_target(tmesh.halfedge_e(ed)) {
                    if !tmesh.is_border_h(hd) {
                        marked_faces.insert(tmesh.face(hd));
                    }
                }

                //   second endpoint
                for hd in tmesh.halfedges_around_target(tmesh.opposite(tmesh.halfedge_e(ed))) {
                    if !tmesh.is_border_h(hd) {
                        marked_faces.insert(tmesh.face(hd));
                    }
                }

                // extract the halfedges on the boundary of the marked region
                let mut border: Vec<halfedge_descriptor> = Vec::new();
                for &fd in marked_faces.iter() {
                    for hd in tmesh.halfedges_around_face(tmesh.halfedge_f(fd)) {
                        let hd_opp = tmesh.opposite(hd);
                        if tmesh.is_border_h(hd_opp) || !marked_faces.contains(&tmesh.face(hd_opp)) {
                            border.push(hd);
                        }
                    }
                }

                if border.is_empty() {
                    // a whole connected component (without boundary) got selected and will disappear (not handled for now)
                    all_removed = false;
                    continue;
                }

                // define cc of border halfedges: two halfedges are in the same cc
                // if they are on the border of the cc of non-marked faces.
                let mut uf: Union_find<halfedge_descriptor> = Union_find::new();
                let mut handles: BTreeMap<halfedge_descriptor, usize> = BTreeMap::new();

                // one cc per border halfedge
                for &hd in border.iter() {
                    if let std::collections::btree_map::Entry::Vacant(v) = handles.entry(hd) {
                        v.insert(uf.make_set(hd));
                    } else {
                        // std::map::insert of an existing key does nothing, but make_set ran
                        uf.make_set(hd);
                    }
                }

                // join cc's
                for &hd in border.iter() {
                    let mut candidate = hd;

                    loop {
                        candidate = tmesh.prev(tmesh.opposite(candidate));
                        if marked_faces.contains(&tmesh.face(tmesh.opposite(candidate))) {
                            break;
                        }
                    }

                    let a = handles[&hd];
                    let b = handles[&tmesh.opposite(candidate)];
                    uf.unify_sets(a, b);
                }

                let nb_cc = uf.number_of_sets();
                if nb_cc != 1 {
                    // if more than one connected component is found then the patch
                    // made of marked faces contains "non-manifold" vertices.
                    // The smallest components need to be marked so that the patch
                    // made of marked faces is a topological disk

                    // we will explore in parallel the connected components and will stop
                    // when all but one connected component have been entirely explored.
                    // We add one face at a time for each cc in order to not explore a
                    // potentially very large cc.
                    let mut stacks_per_cc: Vec<Vec<halfedge_descriptor>> = vec![Vec::new(); nb_cc];
                    let mut faces_per_cc: Vec<BTreeSet<face_descriptor>> = vec![BTreeSet::new(); nb_cc];
                    let mut exploration_finished: Vec<bool> = vec![false; nb_cc];

                    // init the stacks of halfedges using the cc of the boundary
                    let mut index: usize = 0;
                    let mut ccs: BTreeMap<halfedge_descriptor, usize> = BTreeMap::new();

                    for (&first, &second) in handles.iter() {
                        let opp_hedge = tmesh.opposite(first);
                        if tmesh.is_border_h(opp_hedge) {
                            continue; // nothing to do on the boundary
                        }

                        let root = uf.find(second);
                        let key = uf.value(root);
                        let slot = match ccs.entry(key) {
                            std::collections::btree_map::Entry::Vacant(v) => {
                                v.insert(index);
                                index += 1;
                                index - 1
                            }
                            std::collections::btree_map::Entry::Occupied(o) => *o.get(),
                        };

                        stacks_per_cc[slot].push(tmesh.prev(opp_hedge));
                        stacks_per_cc[slot].push(tmesh.next(opp_hedge));
                        faces_per_cc[slot].insert(tmesh.face(opp_hedge));
                    }

                    if index != nb_cc {
                        // most probably, one cc is a cycle of border edges
                        all_removed = false;
                        continue;
                    }

                    let mut nb_ccs_to_be_explored = nb_cc;
                    index = 0;
                    //explore the cc's
                    loop {
                        // try to extract one more face for a given cc
                        loop {
                            let mut hd = stacks_per_cc[index].pop().expect("the stack of an unfinished cc is not empty");
                            hd = tmesh.opposite(hd);

                            if !tmesh.is_border_h(hd) && !marked_faces.contains(&tmesh.face(hd)) && faces_per_cc[index].insert(tmesh.face(hd)) {
                                stacks_per_cc[index].push(tmesh.next(hd));
                                stacks_per_cc[index].push(tmesh.prev(hd));
                                break;
                            }

                            if stacks_per_cc[index].is_empty() {
                                break;
                            }
                        }

                        // the exploration of a cc is finished when its stack is empty
                        exploration_finished[index] = stacks_per_cc[index].is_empty();
                        if exploration_finished[index] {
                            nb_ccs_to_be_explored -= 1;
                        }

                        if nb_ccs_to_be_explored == 1 {
                            break;
                        }

                        loop {
                            index += 1;
                            if !exploration_finished[index % nb_cc] {
                                break;
                            }
                        }

                        index %= nb_cc;
                    }

                    // @todo use the area criteria? this means maybe continue exploration of larger cc
                    // mark faces of completetly explored cc
                    for index in 0..nb_cc {
                        if exploration_finished[index] {
                            for &fd in faces_per_cc[index].iter() {
                                marked_faces.insert(fd);
                            }
                        }
                    }
                }

                // make sure the selection is a topological disk (otherwise we need another treatment)
                if !is_selection_a_topological_disk(&marked_faces, tmesh) {
                    all_removed = false;
                    continue;
                }

                some_removed = true;

                // collect simplices to be removed
                let mut vertices_to_keep: BTreeSet<vertex_descriptor> = BTreeSet::new();
                let mut halfedges_to_keep: BTreeSet<halfedge_descriptor> = BTreeSet::new();
                for &hd in border.iter() {
                    if !marked_faces.contains(&tmesh.face(tmesh.opposite(hd))) {
                        halfedges_to_keep.insert(hd);
                        vertices_to_keep.insert(tmesh.target(hd));
                    }
                }

                // backup next,prev relationships to set after patch removal
                let mut next_prev_halfedge_pairs: Vec<(halfedge_descriptor, halfedge_descriptor)> = Vec::new();
                let first_border_hd = *halfedges_to_keep.iter().next().expect("a border halfedge is kept");
                let mut current_border_hd = first_border_hd;
                loop {
                    let prev_border_hd = current_border_hd;
                    current_border_hd = tmesh.next(current_border_hd);

                    while marked_faces.contains(&tmesh.face(tmesh.opposite(current_border_hd))) {
                        current_border_hd = tmesh.next(tmesh.opposite(current_border_hd));
                    }

                    next_prev_halfedge_pairs.push((prev_border_hd, current_border_hd));
                    if current_border_hd == first_border_hd {
                        break;
                    }
                }

                // collect vertices and edges to remove and do remove faces
                let mut edges_to_remove = Edge_set::new();
                let mut vertices_to_remove: BTreeSet<vertex_descriptor> = BTreeSet::new();
                for &fd in marked_faces.iter() {
                    let mut hd = tmesh.halfedge_f(fd);
                    for _ in 0..3 {
                        if !halfedges_to_keep.contains(&hd) {
                            edges_to_remove.insert(tmesh.edge(hd));
                        }

                        if !vertices_to_keep.contains(&tmesh.target(hd)) {
                            vertices_to_remove.insert(tmesh.target(hd));
                        }

                        hd = tmesh.next(hd);
                    }

                    tmesh.remove_face(fd);
                    face_set.remove(&fd);
                }

                // remove vertices
                for &vd in vertices_to_remove.iter() {
                    tmesh.remove_vertex(vd);
                }

                // remove edges
                for &ed in edges_to_remove.iter() {
                    degenerate_edges_to_remove.erase(ed);
                    local_edge_range.erase(ed);
                    tmesh.remove_edge(ed);
                }

                // add a new face, set all border edges pointing to it
                // and update halfedge vertex of patch boundary vertices
                let new_face = tmesh.add_face_empty();
                for &(first, second) in next_prev_halfedge_pairs.iter() {
                    tmesh.set_face(first, new_face);
                    tmesh.set_next(first, second);
                    tmesh.set_halfedge_v(tmesh.target(first), first);
                }

                tmesh.set_halfedge_f(new_face, first_border_hd);

                // triangulate the new face and update the coordinate of the central vertex
                let new_hd = euler::add_center_vertex(first_border_hd, tmesh);
                tmesh.set_point(tmesh.target(new_hd), pt);

                for hd in tmesh.halfedges_around_target(new_hd) {
                    let inc_e = tmesh.edge(hd);
                    if is_degenerate_edge(inc_e, tmesh) {
                        degenerate_edges_to_remove.insert(inc_e);
                        local_edge_range.insert(inc_e);
                    }

                    if tmesh.face(hd) != Surface_mesh::null_face() && is_degenerate_triangle_face(tmesh.face(hd), tmesh) {
                        face_set.insert(tmesh.face(hd));
                    }
                }
            }
        }
    }

    all_removed
}

/// repair_degeneracies.h:1731-1738 `remove_degenerate_edges(edge_range, tmesh, np)`
pub fn remove_degenerate_edges_range(edge_range: &Edge_set, tmesh: &mut Surface_mesh, np: &Remove_degenerate_parameters) -> bool {
    let mut face_set = BTreeSet::new();
    remove_degenerate_edges_in(edge_range, tmesh, &mut face_set, np)
}

/// repair_degeneracies.h:1740-1761 `remove_degenerate_edges(tmesh[, np])`: over `edges(tmesh)`
pub fn remove_degenerate_edges(tmesh: &mut Surface_mesh, np: &Remove_degenerate_parameters) -> bool {
    let mut edge_range = Edge_set::new();
    for e in tmesh.edges() {
        edge_range.insert(e);
    }
    let mut face_set = BTreeSet::new();
    remove_degenerate_edges_in(&edge_range, tmesh, &mut face_set, np)
}

/// repair_degeneracies.h:1804-2618 `remove_degenerate_faces(face_range, tmesh, np)`: removes the
/// degenerate faces (two vertices at the same place, or three collinear vertices) of the range;
/// true if every one was removed
pub fn remove_degenerate_faces_range(face_range: &[face_descriptor], tmesh: &mut Surface_mesh, np: &Remove_degenerate_parameters) -> bool {
    let mut degenerate_face_set: BTreeSet<face_descriptor> = BTreeSet::new();
    degenerate_faces(face_range.iter().copied(), tmesh, &mut |f| {
        degenerate_face_set.insert(f);
    });

    let faces_size = tmesh.number_of_faces() as usize;

    if degenerate_face_set.is_empty() {
        return true;
    }

    if degenerate_face_set.len() == faces_size {
        // CGAL::clear(tmesh): Surface_mesh has a member clear() (helpers.h 742-747)
        tmesh.clear();
        return true;
    }

    // Sanitize the face range by adding adjacent degenerate faces
    let range_size = face_range.len();
    let is_range_full_mesh = range_size == faces_size;
    if !is_range_full_mesh {
        let mut faces_to_visit: VecDeque<face_descriptor> = degenerate_face_set.iter().copied().collect();

        while let Some(fd) = faces_to_visit.pop_front() {
            for hd in tmesh.halfedges_around_face(tmesh.halfedge_f(fd)) {
                for inc_hd in tmesh.halfedges_around_target(hd) {
                    let adj_fd = tmesh.face(inc_hd);
                    if adj_fd == Surface_mesh::null_face() || adj_fd == fd {
                        continue;
                    }

                    if is_degenerate_triangle_face(adj_fd, tmesh) && degenerate_face_set.insert(adj_fd) {
                        // successful insertion means we did not know about this face before
                        faces_to_visit.push_back(adj_fd);
                    }
                }
            }
        }
    }

    // Note that there can't be any null edge incident to the degenerate faces range,
    // otherwise we would have a null face incident to the face range, and that is not possible
    // after the sanitization above
    let mut edge_range = Edge_set::new();
    for &fd in degenerate_face_set.iter() {
        for hd in tmesh.halfedges_around_face(tmesh.halfedge_f(fd)) {
            edge_range.insert(tmesh.edge(hd));
        }
    }

    // First remove edges of length 0
    let mut all_removed = remove_degenerate_edges_in(&edge_range, tmesh, &mut degenerate_face_set, np);

    // Then, remove triangles made of 3 collinear points

    // start by filtering out border faces
    let mut border_deg_faces: BTreeSet<face_descriptor> = BTreeSet::new();
    for &f in degenerate_face_set.iter() {
        let mut h = tmesh.halfedge_f(f);
        for _ in 0..3 {
            if tmesh.is_border_h(tmesh.opposite(h)) {
                border_deg_faces.insert(f);
                break;
            }

            h = tmesh.next(h);
        }
    }

    while let Some(f_to_rm) = border_deg_faces.pop_first() {
        let mut h = tmesh.halfedge_f(f_to_rm);
        for _ in 0..3 {
            let f = tmesh.face(tmesh.opposite(h));
            if f != Surface_mesh::null_face() && is_degenerate_triangle_face(f, tmesh) {
                border_deg_faces.insert(f);
            }

            h = tmesh.next(h);
        }

        while !tmesh.is_border_h(tmesh.opposite(h)) {
            h = tmesh.next(h);
        }

        degenerate_face_set.remove(&f_to_rm);
        euler::remove_face(h, tmesh);
    }

    // Ignore faces with null edges
    if !all_removed {
        let snapshot: Vec<face_descriptor> = degenerate_face_set.iter().copied().collect();
        for f in snapshot {
            for hd in tmesh.halfedges_around_face(tmesh.halfedge_f(f)) {
                let ed = tmesh.edge(hd);
                if is_degenerate_edge(ed, tmesh) {
                    degenerate_face_set.remove(&f);
                    break;
                }
            }
        }
    }

    // first remove degree 3 vertices that are part of a cap
    // (only the vertex in the middle of the opposite edge)
    // This removal does not change the shape of the mesh.
    while !degenerate_face_set.is_empty() {
        let mut vertices_to_remove: BTreeSet<vertex_descriptor> = BTreeSet::new();
        for &fd in degenerate_face_set.iter() {
            for hd in tmesh.halfedges_around_face(tmesh.halfedge_f(fd)) {
                let vd = tmesh.target(hd);
                // `is_border(vd, tmesh) == GT::null_halfedge()` compares the boost::optional that
                // helpers.h 59-73 returns with a halfedge: true only for an engaged optional that
                // holds the null halfedge, which is never returned. The test is false for every
                // vertex in CGAL 5.4, and so here.
                if tmesh.degree_v(vd) == 3 && is_border_vertex(vd, tmesh) == Some(Surface_mesh::null_halfedge()) {
                    vertices_to_remove.insert(vd);
                    break;
                }
            }
        }

        for &vd in vertices_to_remove.iter() {
            for hd2 in tmesh.halfedges_around_target(tmesh.halfedge_v(vd)) {
                degenerate_face_set.remove(&tmesh.face(hd2));
            }

            // remove the central vertex and check if the new face is degenerated
            let hd = euler::remove_center_vertex(tmesh.halfedge_v(vd), tmesh);
            if is_degenerate_triangle_face(tmesh.face(hd), tmesh) {
                degenerate_face_set.insert(tmesh.face(hd));
            }
        }

        if vertices_to_remove.is_empty() {
            break;
        }
    }

    while let Some(&fd) = degenerate_face_set.iter().next() {
        // look whether an incident triangle is also degenerate
        let mut detect_cc_of_degenerate_triangles = false;
        for hd in tmesh.halfedges_around_face(tmesh.halfedge_f(fd)) {
            let adjacent_face = tmesh.face(tmesh.opposite(hd));
            if adjacent_face != Surface_mesh::null_face() && degenerate_face_set.contains(&adjacent_face) {
                detect_cc_of_degenerate_triangles = true;
                break;
            }
        }

        if !detect_cc_of_degenerate_triangles {
            degenerate_face_set.remove(&fd);

            // flip the longest edge of the triangle
            let p1 = tmesh.point(tmesh.target(tmesh.halfedge_f(fd)));
            let p2 = tmesh.point(tmesh.target(tmesh.next(tmesh.halfedge_f(fd))));
            let p3 = tmesh.point(tmesh.source(tmesh.halfedge_f(fd)));

            // `Compare_distance_3()(p, q, r, s)`: |pq| against |rs|, exactly; with a shared point it
            // is `compare_distance_3(shared, other1, other2)` of the same exact squared distances
            use std::cmp::Ordering::Less as SMALLER;
            let edge_to_flip: halfedge_descriptor;
            if compare_distance_3(&p1, &p2, &p3) != SMALLER {
                // p1p2 > p1p3
                if compare_distance_3(&p2, &p1, &p3) != SMALLER {
                    // p1p2 > p2p3
                    // flip p1p2
                    edge_to_flip = tmesh.next(tmesh.halfedge_f(fd));
                } else {
                    // flip p2p3
                    edge_to_flip = tmesh.prev(tmesh.halfedge_f(fd));
                }
            } else if compare_distance_3(&p3, &p1, &p2) != SMALLER {
                // p1p3>p2p3
                //flip p3p1
                edge_to_flip = tmesh.halfedge_f(fd);
            } else {
                //flip p2p3
                edge_to_flip = tmesh.prev(tmesh.halfedge_f(fd));
            }

            let opposite_face = tmesh.face(tmesh.opposite(edge_to_flip));
            if opposite_face == Surface_mesh::null_face() {
                // simply remove the face
                euler::remove_face(edge_to_flip, tmesh);
            } else {
                // condition for the flip to be valid (the edge to be created do not already exists)
                if tmesh.halfedge_vv(tmesh.target(tmesh.next(edge_to_flip)), tmesh.target(tmesh.next(tmesh.opposite(edge_to_flip)))) == Surface_mesh::null_halfedge() {
                    euler::flip_edge(edge_to_flip, tmesh);
                } else {
                    all_removed = false;
                }
            }
        } else {
            // Process a connected component of degenerate faces
            // get all the faces from the connected component
            // and the boundary edges
            let mut cc_faces: BTreeSet<face_descriptor> = BTreeSet::new();
            let mut queue: Vec<face_descriptor> = Vec::new();
            let mut boundary_hedges: Vec<halfedge_descriptor> = Vec::new();
            let mut inside_hedges: Vec<halfedge_descriptor> = Vec::new();
            queue.push(fd);
            cc_faces.insert(fd);

            while let Some(top) = queue.pop() {
                for hd in tmesh.halfedges_around_face(tmesh.halfedge_f(top)) {
                    let adjacent_face = tmesh.face(tmesh.opposite(hd));
                    if adjacent_face == Surface_mesh::null_face() || !degenerate_face_set.contains(&adjacent_face) {
                        boundary_hedges.push(hd);
                    } else {
                        if cc_faces.insert(adjacent_face) {
                            queue.push(adjacent_face);
                        }

                        if hd < tmesh.opposite(hd) {
                            inside_hedges.push(hd);
                        }
                    }
                }
            }

            // find vertices strictly inside the cc
            let mut boundary_vertices: BTreeSet<vertex_descriptor> = BTreeSet::new();
            for &hd in boundary_hedges.iter() {
                boundary_vertices.insert(tmesh.target(hd));
            }

            let mut inside_vertices: BTreeSet<vertex_descriptor> = BTreeSet::new();
            for &hd in inside_hedges.iter() {
                if !boundary_vertices.contains(&tmesh.target(hd)) {
                    inside_vertices.insert(tmesh.target(hd));
                }
                if !boundary_vertices.contains(&tmesh.source(hd)) {
                    inside_vertices.insert(tmesh.source(hd));
                }
            }

            // v-e+f = 1 for a topological disk and e = (3f+#boundary_edges)/2
            // (std::size_t arithmetic: the subtraction wraps as in C++)
            if (boundary_vertices.len() + inside_vertices.len()).wrapping_sub((cc_faces.len() + boundary_hedges.len()) / 2) != 1 {
                //cc_faces does not define a topological disk
                for f in cc_faces.iter() {
                    degenerate_face_set.remove(f);
                }

                continue;
            }

            // preliminary step to check if the operation is possible
            // sort the boundary points along the common supporting line
            //    we first need a reference point
            let less_vertex = Less_vertex_point { m_vpmap: tmesh };
            let bv: Vec<vertex_descriptor> = boundary_vertices.iter().copied().collect();
            let (ref_min, ref_max) = boost_minmax_element(&bv, |a, b| less_vertex.call(a, b));
            let ref_vertices = (bv[ref_min], bv[ref_max]);

            //    and then we sort the vertices using this reference point
            let mut sorted_points: BTreeSet<Xyz> = BTreeSet::new();
            for &v in boundary_vertices.iter() {
                sorted_points.insert(Xyz(tmesh.point(v)));
            }
            let sorted_points: Vec<Point_3> = sorted_points.into_iter().map(|x| x.0).collect();

            let xtrm1 = sorted_points[0];
            let xtrm2 = *sorted_points.last().expect("non-empty");

            // recover halfedges on the hole, bounded by the reference vertices
            let mut side_one: Vec<halfedge_descriptor> = Vec::new();
            let mut side_two: Vec<halfedge_descriptor> = Vec::new();

            // look for the outgoing border halfedge of the first extreme point
            for &hd in boundary_hedges.iter() {
                if point_eq(&tmesh.point(tmesh.source(hd)), &xtrm1) {
                    side_one.push(hd);
                    break;
                }
            }

            let mut non_monotone_border = false;

            while !point_eq(&tmesh.point(tmesh.target(*side_one.last().expect("one halfedge"))), &xtrm2) {
                let prev_vertex = tmesh.target(*side_one.last().expect("one halfedge"));
                for &hd in boundary_hedges.iter() {
                    if tmesh.source(hd) == prev_vertex {
                        if point_less(&tmesh.point(tmesh.target(hd)), &tmesh.point(prev_vertex)) {
                            non_monotone_border = true;
                        }

                        side_one.push(hd);
                        break;
                    }
                }

                if non_monotone_border {
                    break;
                }
            }

            if non_monotone_border {
                for f in cc_faces.iter() {
                    degenerate_face_set.remove(f);
                }

                continue;
            }

            // look for the outgoing border halfedge of second extreme vertex
            for &hd in boundary_hedges.iter() {
                if tmesh.source(hd) == tmesh.target(*side_one.last().expect("one halfedge")) {
                    side_two.push(hd);
                    break;
                }
            }

            while tmesh.target(*side_two.last().expect("one halfedge")) != tmesh.source(side_one[0]) {
                let prev_vertex = tmesh.target(*side_two.last().expect("one halfedge"));
                for &hd in boundary_hedges.iter() {
                    if tmesh.source(hd) == prev_vertex {
                        if point_less(&tmesh.point(prev_vertex), &tmesh.point(tmesh.target(hd))) {
                            non_monotone_border = true;
                        }

                        side_two.push(hd);
                        break;
                    }
                }

                if non_monotone_border {
                    break;
                }
            }

            if non_monotone_border {
                for f in cc_faces.iter() {
                    degenerate_face_set.remove(f);
                }

                continue;
            }

            // reverse the order of the second side so as to follow
            // the same order than side one
            side_two.reverse();
            for h in side_two.iter_mut() {
                *h = tmesh.opposite(*h);
            }

            //make sure the points of the vertices along side_one are correctly sorted
            let mut side_points: Vec<Point_3> = Vec::with_capacity(side_one.len() + 1);
            side_points.push(tmesh.point(tmesh.source(side_one[0])));

            for &h in side_one.iter() {
                side_points.push(tmesh.point(tmesh.target(h)));
            }

            // std::sort of values: equal points are equal values, the order of the result does
            // not depend on the sort
            side_points.sort_by(|a, b| Xyz(*a).cmp(&Xyz(*b)));

            for i in 0..side_one.len() - 1 {
                tmesh.set_point(tmesh.target(side_one[i]), side_points[i + 1]);
            }

            //same thing for side_two
            side_points.clear();
            side_points.reserve(side_two.len() + 1);
            side_points.push(tmesh.point(tmesh.source(side_two[0])));

            for &h in side_two.iter() {
                side_points.push(tmesh.point(tmesh.target(h)));
            }

            side_points.sort_by(|a, b| Xyz(*a).cmp(&Xyz(*b)));

            for i in 0..side_two.len() - 1 {
                tmesh.set_point(tmesh.target(side_two[i]), side_points[i + 1]);
            }

            let mut non_collapsable = false;
            let mut side_one_it = 0usize;
            let mut side_two_it = 0usize;
            for it_pt in &sorted_points[1..sorted_points.len() - 1] {
                // check if it_pt is the point of the target of one or two halfedges
                let target_of_side_one = point_eq(&tmesh.point(tmesh.target(side_one[side_one_it])), it_pt);
                let target_of_side_two = point_eq(&tmesh.point(tmesh.target(side_two[side_two_it])), it_pt);

                if target_of_side_one && target_of_side_two {
                    for h in tmesh.halfedges_around_target(side_one[side_one_it]) {
                        if tmesh.source(h) == tmesh.target(side_two[side_two_it]) {
                            non_collapsable = true;
                            break;
                        }
                    }
                } else {
                    let v1 = if target_of_side_one { tmesh.target(side_one[side_one_it]) } else { tmesh.target(side_two[side_two_it]) };
                    let v2 = if target_of_side_two {
                        tmesh.target(tmesh.next(tmesh.opposite(side_one[side_one_it])))
                    } else {
                        tmesh.target(tmesh.next(side_two[side_two_it]))
                    };
                    for h in tmesh.halfedges_around_target(tmesh.halfedge_v(v1)) {
                        if tmesh.source(h) == v2 {
                            non_collapsable = true;
                            break;
                        }
                    }
                }

                if non_collapsable {
                    break;
                }
                if target_of_side_one {
                    side_one_it += 1;
                }
                if target_of_side_two {
                    side_two_it += 1;
                }
            }

            if non_collapsable {
                for f in cc_faces.iter() {
                    degenerate_face_set.remove(f);
                }

                continue;
            }

            // now proceed to the fix
            // update the face and halfedge vertex pointers on the boundary
            for &h in boundary_hedges.iter() {
                tmesh.set_face(h, Surface_mesh::null_face());
                tmesh.set_halfedge_v(tmesh.target(h), h);
            }

            // update next/prev pointers of boundary_hedges
            for &h in boundary_hedges.iter() {
                let mut next_candidate = tmesh.next(h);
                while tmesh.face(next_candidate) != Surface_mesh::null_face() {
                    next_candidate = tmesh.next(tmesh.opposite(next_candidate));
                }

                tmesh.set_next(h, next_candidate);
            }

            // remove degenerate faces
            for &f in cc_faces.iter() {
                degenerate_face_set.remove(&f);
                tmesh.remove_face(f);
            }

            // remove interior edges
            for &h in inside_hedges.iter() {
                let e = tmesh.edge(h);
                tmesh.remove_edge(e);
            }

            // remove interior vertices
            for &v in inside_vertices.iter() {
                tmesh.remove_vertex(v);
            }

            // now split each side to contains the same sequence of points
            //    first side
            let mut hi: usize = 0;

            for it in &sorted_points[1..] {
                if !point_eq(it, &tmesh.point(tmesh.target(side_one[hi]))) {
                    // split the edge and update the point
                    let h1 = tmesh.next(tmesh.opposite(side_one[hi]));
                    let hs = euler::split_edge(side_one[hi], tmesh);
                    tmesh.set_point(tmesh.target(hs), *it);

                    // split_edge updates the halfedge of the source vertex of h,
                    // since we reuse later the halfedge of the first refernce vertex
                    // we must set it as we need.
                    if tmesh.source(h1) == ref_vertices.0 {
                        tmesh.set_halfedge_v(ref_vertices.0, tmesh.prev(tmesh.prev(side_one[hi])));
                    }

                    // retriangulate the opposite face
                    if tmesh.face(h1) != Surface_mesh::null_face() {
                        euler::split_face(h1, tmesh.opposite(side_one[hi]), tmesh);
                    }
                } else {
                    hi += 1;
                }
            }

            //    second side
            hi = 0;
            for it in &sorted_points[1..] {
                if !point_eq(it, &tmesh.point(tmesh.target(side_two[hi]))) {
                    // split the edge and update the point
                    let h2 = euler::split_edge(side_two[hi], tmesh);
                    tmesh.set_point(tmesh.target(h2), *it);

                    // split_edge updates the halfedge of the source vertex of h,
                    // since we reuse later the halfedge of the first refernce vertex
                    // we must set it as we need.
                    if tmesh.source(h2) == ref_vertices.0 {
                        tmesh.set_halfedge_v(ref_vertices.0, tmesh.opposite(h2));
                    }

                    // retriangulate the face
                    if tmesh.face(h2) != Surface_mesh::null_face() {
                        euler::split_face(h2, tmesh.next(side_two[hi]), tmesh);
                    }
                } else {
                    hi += 1;
                }
            }

            // remove side1 and replace its opposite hedges by those of side2
            let mut h_side2 = tmesh.halfedge_v(ref_vertices.0);
            let mut h_side1 = tmesh.next(h_side2);
            loop {
                // backup target vertex
                let vertex_to_remove = tmesh.target(h_side1);
                if vertex_to_remove != ref_vertices.1 {
                    let replacement_vertex = tmesh.source(h_side2);
                    // replace the incident vertex
                    for hd in tmesh.halfedges_around_target(h_side1) {
                        tmesh.set_target(hd, replacement_vertex);
                    }
                }

                // prev side2 hedge for next loop
                let h_side2_for_next_turn = tmesh.prev(h_side2);

                // replace the opposite of h_side1 by h_side2
                let opposite_h_side1 = tmesh.opposite(h_side1);
                let the_face = tmesh.face(opposite_h_side1);
                tmesh.set_face(h_side2, the_face);

                if the_face != Surface_mesh::null_face() {
                    tmesh.set_halfedge_f(the_face, h_side2);
                }

                tmesh.set_next(h_side2, tmesh.next(opposite_h_side1));
                tmesh.set_next(tmesh.prev(opposite_h_side1), h_side2);

                // take the next hedges
                let edge_to_remove = tmesh.edge(h_side1);
                h_side1 = tmesh.next(h_side1);

                // now remove the extra edge
                tmesh.remove_edge(edge_to_remove);

                // ... and the extra vertex if it's not the second reference
                if vertex_to_remove == ref_vertices.1 {
                    // update the halfedge pointer of the last vertex (others were already from side 2)
                    tmesh.set_halfedge_v(vertex_to_remove, tmesh.opposite(h_side2));
                    break;
                } else {
                    tmesh.remove_vertex(vertex_to_remove);
                }

                h_side2 = h_side2_for_next_turn;
            }
        }
    }

    all_removed
}

/// repair_degeneracies.h:2627-2638 `remove_degenerate_faces(tmesh[, np])`: over `faces(tmesh)`,
/// as TextureToColor/Repair.hpp 100 and 178 call it
pub fn remove_degenerate_faces(tmesh: &mut Surface_mesh, np: &Remove_degenerate_parameters) -> bool {
    let face_range: Vec<face_descriptor> = tmesh.faces().collect();
    remove_degenerate_faces_range(&face_range, tmesh, np)
}
