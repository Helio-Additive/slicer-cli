//! CGAL/Polygon_mesh_processing/stitch_borders.h (CGAL 5.4): `PMP::stitch_borders(pmesh)`, the
//! call TextureToColor/Repair.hpp (89, 197) and MeshBoolean.cpp (389) make: first every boundary
//! cycle is stitched on its own (`stitch_boundary_cycles`: zipping, then the duplicated edges of the
//! cycle), then the duplicated boundary edges of the whole mesh, then the cycles again.
//!
//! Only what `stitch_borders(pmesh)` with the default named parameters runs is here: the vertex
//! point map of the mesh, `Default_halfedges_keeper`, `apply_per_connected_component = false` and
//! `Dummy_cycle_rep_maintainer` (all cycles are considered, so no representative is maintained).
//! The overloads on a range of cycles (`Boundary_cycle_rep_maintainer`,
//! `Halfedges_keeper_with_marked_edge_priority`) and the per-connected-component collection are not
//! here; no libslic3r unit calls them.
//!
//! The containers whose order C++ iterates are kept: `std::map` with `Less_for_halfedge` (only
//! looked up), the vectors of halfedge pairs in insertion order. The `std::unordered_map` /
//! `boost::unordered_map` / `std::unordered_set` of `filter_stitchable_pairs` are only looked up or
//! filled in an order that does not change what they hold (the size of each vector of
//! `halfedges_after_stitching` and the members of `unstitchable_vertices`), so hash containers stand
//! for them.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use crate::polygon_mesh_processing::border::extract_boundary_cycles;
use crate::surface_mesh::{Point_3, SM_Halfedge_index, SM_Vertex_index, Surface_mesh};
use crate::union_find::{Handle, Union_find};

type halfedge_descriptor = SM_Halfedge_index;
type vertex_descriptor = SM_Vertex_index;
type halfedges_pair = (halfedge_descriptor, halfedge_descriptor);

/// `Epick::Point_3::operator<` (`Less_xyz_3`): x, then y, then z
fn point_less(a: &Point_3, b: &Point_3) -> bool {
    if a[0] < b[0] {
        return true;
    }
    if b[0] < a[0] {
        return false;
    }
    if a[1] < b[1] {
        return true;
    }
    if b[1] < a[1] {
        return false;
    }
    a[2] < b[2]
}

/// `Epick::Point_3::operator==` (`Equal_3`)
fn point_eq(a: &Point_3, b: &Point_3) -> bool {
    a[0] == b[0] && a[1] == b[1] && a[2] == b[2]
}

/// The key `Less_for_halfedge` (stitch_borders.h:64-89) orders halfedges by: the pair of its
/// endpoints' points, the smaller point first; `std::pair`'s `<` on it. Two halfedges are the same
/// key of the map when neither is less than the other.
#[derive(Clone, Copy)]
struct Less_for_halfedge_key {
    a: Point_3,
    b: Point_3,
}

impl Less_for_halfedge_key {
    // stitch_borders.h:75-85 `operator()`
    fn of(pmesh: &Surface_mesh, h: halfedge_descriptor) -> Self {
        let s = pmesh.point(pmesh.target(pmesh.opposite(h)));
        let t = pmesh.point(pmesh.target(h));
        if point_less(&s, &t) {
            Less_for_halfedge_key { a: s, b: t }
        } else {
            Less_for_halfedge_key { a: t, b: s }
        }
    }
    // `std::pair<Point, Point>::operator<`
    fn less(&self, o: &Self) -> bool {
        if point_less(&self.a, &o.a) {
            return true;
        }
        if point_less(&o.a, &self.a) {
            return false;
        }
        point_less(&self.b, &o.b)
    }
}

impl PartialEq for Less_for_halfedge_key {
    fn eq(&self, o: &Self) -> bool {
        !self.less(o) && !o.less(self)
    }
}
impl Eq for Less_for_halfedge_key {}
impl PartialOrd for Less_for_halfedge_key {
    fn partial_cmp(&self, o: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Less_for_halfedge_key {
    fn cmp(&self, o: &Self) -> std::cmp::Ordering {
        if self.less(o) {
            std::cmp::Ordering::Less
        } else if o.less(self) {
            std::cmp::Ordering::Greater
        } else {
            std::cmp::Ordering::Equal
        }
    }
}

/// stitch_borders.h:91-101 `Default_halfedges_keeper::operator()`: the halfedge kept of a pair
fn default_halfedges_keeper(h1: halfedge_descriptor, h2: halfedge_descriptor) -> halfedge_descriptor {
    if h1 < h2 {
        h1
    } else {
        h2
    } // Arbitrary preference
}

/// CGAL/boost/graph/helpers.h `is_border_edge(halfedge_descriptor hd, g)`: `hd` or its opposite is
/// a border halfedge
fn is_border_edge_h(pmesh: &Surface_mesh, hd: halfedge_descriptor) -> bool {
    pmesh.is_border(hd) || pmesh.is_border(pmesh.opposite(hd))
}

/// shape_predicates.h:69-92 `is_degenerate_edge(e, pm)`: its two endpoints are at the same point
fn is_degenerate_edge(pmesh: &Surface_mesh, h: halfedge_descriptor) -> bool {
    point_eq(&pmesh.point(pmesh.source(h)), &pmesh.point(pmesh.target(h)))
}

/// The map of `collect_duplicated_stitchable_boundary_edges` (stitch_borders.h:398-399
/// `Border_halfedge_map`): per key the halfedge first met with it, its multiplicity and the id of
/// its pair.
type Border_halfedge_map = BTreeMap<Less_for_halfedge_key, (halfedge_descriptor, (i32, usize))>;

/// stitch_borders.h:319-361 `fill_pairs`: adds a pair of border halfedges to be stitched; says in
/// `manifold_halfedge_pairs` whether they are manifold
fn fill_pairs(
    he: halfedge_descriptor,
    border_halfedge_map: &mut Border_halfedge_map,
    halfedge_pairs: &mut Vec<halfedges_pair>,
    manifold_halfedge_pairs: &mut Vec<bool>,
    pmesh: &Surface_mesh,
) {
    let key = Less_for_halfedge_key::of(pmesh, he);
    match border_halfedge_map.get_mut(&key) {
        None => {
            border_halfedge_map.insert(key, (he, (1, 0)));
        }
        Some(set_it) => {
            // there is already a halfedge with the points
            set_it.1 .0 += 1; // increase the multiplicity
            if set_it.1 .0 == 2 {
                let other_he = set_it.0;
                set_it.1 .1 = halfedge_pairs.len(); // set the id of the pair in the vector
                halfedge_pairs.push((other_he, he));
                if point_eq(&pmesh.point(pmesh.source(he)), &pmesh.point(pmesh.target(other_he)))
                    && point_eq(&pmesh.point(pmesh.target(he)), &pmesh.point(pmesh.source(other_he)))
                {
                    // Even if the halfedges are compatible, refuse to stitch if that would break the graph
                    if pmesh.face(pmesh.opposite(he)) == pmesh.face(pmesh.opposite(other_he)) {
                        manifold_halfedge_pairs.push(false);
                    } else {
                        manifold_halfedge_pairs.push(true);
                    }
                } else {
                    manifold_halfedge_pairs.push(false);
                }
            } else if set_it.1 .0 > 2 {
                manifold_halfedge_pairs[set_it.1 .1] = false;
            }
        }
    }
}

/// stitch_borders.h:365-501 `collect_duplicated_stitchable_boundary_edges` with
/// `per_cc == false`: the pairs of border halfedges of `halfedge_range` on the same two points,
/// only where exactly two meet there, opposite, on different faces; the kept halfedge first
fn collect_duplicated_stitchable_boundary_edges(halfedge_range: &[halfedge_descriptor], pmesh: &Surface_mesh) -> Vec<halfedges_pair> {
    let mut out = Vec::new();
    let mut border_halfedge_map: Border_halfedge_map = BTreeMap::new();
    let mut halfedge_pairs: Vec<halfedges_pair> = Vec::new();
    let mut manifold_halfedge_pairs: Vec<bool> = Vec::new();

    for &he in halfedge_range {
        if !pmesh.is_border(he) {
            continue;
        }
        fill_pairs(he, &mut border_halfedge_map, &mut halfedge_pairs, &mut manifold_halfedge_pairs, pmesh);
    }

    // put in `out` only manifold edges from the set of edges to stitch.
    // We choose not to allow only a pair out of the whole set to be stitched
    // as we can produce inconsistent stitching along a sequence of non-manifold edges
    let nb_pairs = halfedge_pairs.len();
    for i in 0..nb_pairs {
        if manifold_halfedge_pairs[i] {
            // the first halfedge of the pair is kept
            if default_halfedges_keeper(halfedge_pairs[i].0, halfedge_pairs[i].1) == halfedge_pairs[i].1 {
                let p = halfedge_pairs[i];
                halfedge_pairs[i] = (p.1, p.0);
            }
            out.push(halfedge_pairs[i]);
        }
    }
    out
}

/// stitch_borders.h:503-515 `update_target_vertex`: `v_kept` is the target of every halfedge
/// around the target of `h`
fn update_target_vertex(h: halfedge_descriptor, v_kept: vertex_descriptor, pmesh: &Surface_mesh) {
    let start = h;
    let mut h = h;
    loop {
        pmesh.set_target(h, v_kept);
        h = pmesh.opposite(pmesh.next(h));
        if h == start {
            break;
        }
    }
}

/// The `Union_find<vertex_descriptor>` and its handles (`std::unordered_map<vertex_descriptor,
/// handle>`, stitch_borders.h:807-809)
struct Uf {
    uf_vertices: Union_find<vertex_descriptor>,
    uf_handles: HashMap<vertex_descriptor, Handle>,
}

impl Uf {
    fn new() -> Self {
        Uf { uf_vertices: Union_find::new(), uf_handles: HashMap::new() }
    }
    /// stitch_borders.h:517-529 `uf_get_handle`
    fn uf_get_handle(&mut self, v: vertex_descriptor) -> Handle {
        if let Some(h) = self.uf_handles.get(&v) {
            return *h;
        }
        let h = self.uf_vertices.make_set(v);
        self.uf_handles.insert(v, h);
        h
    }
    /// stitch_borders.h:531-541 `uf_join_vertices`
    fn uf_join_vertices(&mut self, v1: vertex_descriptor, v2: vertex_descriptor) {
        let h1 = self.uf_get_handle(v1);
        let h2 = self.uf_get_handle(v2);
        self.uf_vertices.unify_sets(h1, h2);
    }
    /// `*uf_vertices.find(uf_get_handle(v, ...))`
    fn representative(&mut self, v: vertex_descriptor) -> vertex_descriptor {
        let h = self.uf_get_handle(v);
        let r = self.uf_vertices.find(h);
        self.uf_vertices.value(r)
    }
    fn clear(&mut self) {
        self.uf_vertices.clear();
        self.uf_handles.clear();
    }
}

/// stitch_borders.h:543-662 `run_stitch_borders`: the stitching itself (vertices to keep selected
/// and halfedge pairs filtered)
fn run_stitch_borders(pmesh: &mut Surface_mesh, to_stitch: &[halfedges_pair], uf: &mut Uf) {
    let mut vertices_to_delete: Vec<vertex_descriptor> = Vec::new();
    for hk in to_stitch {
        let h1 = hk.0;
        let h2 = hk.1;

        let h1_tgt = pmesh.target(h1);
        let h2_src = pmesh.source(h2);

        // update vertex pointers: target of h1 vs source of h2
        let mut v_to_keep = uf.representative(h1_tgt);

        if v_to_keep != h1_tgt {
            vertices_to_delete.push(h1_tgt);
            update_target_vertex(h1, v_to_keep, pmesh);
        }

        if v_to_keep != h2_src && h1_tgt != h2_src {
            vertices_to_delete.push(h2_src);
            update_target_vertex(pmesh.opposite(h2), v_to_keep, pmesh);
        }
        pmesh.set_halfedge(v_to_keep, h1);

        let h1_src = pmesh.source(h1);
        let h2_tgt = pmesh.target(h2);

        // update vertex pointers: target of h1 vs source of h2
        v_to_keep = uf.representative(h2_tgt);
        if v_to_keep != h2_tgt {
            vertices_to_delete.push(h2_tgt);
            update_target_vertex(h2, v_to_keep, pmesh);
        }

        if v_to_keep != h1_src && h1_src != h2_tgt {
            vertices_to_delete.push(h1_src);
            update_target_vertex(pmesh.opposite(h1), v_to_keep, pmesh);
        }

        pmesh.set_halfedge(v_to_keep, pmesh.opposite(h1));
    }

    // Update next/prev of neighbor halfedges (that are not set for stiching)
    for hk in to_stitch {
        let h1 = hk.0;
        let h2 = hk.1;

        // link h2->prev() to h1->next()
        let mut pr = pmesh.prev(h2);
        let mut nx = pmesh.next(h1);
        pmesh.set_next(pr, nx);

        // link h1->prev() to h2->next()
        pr = pmesh.prev(h1);
        nx = pmesh.next(h2);
        pmesh.set_next(pr, nx);
    }

    // update HDS connectivity, removing the second halfedge
    // of each the pair and its opposite
    for hk in to_stitch {
        let h1 = hk.0;
        let h2 = hk.1;

        // Set face-halfedge relationship
        // h2 and its opposite will be removed
        pmesh.set_face(h1, pmesh.face(pmesh.opposite(h2)));
        pmesh.set_halfedge(pmesh.face(h1), h1);
        // update next/prev pointers
        let mut tmp = pmesh.prev(pmesh.opposite(h2));
        pmesh.set_next(tmp, h1);
        tmp = pmesh.next(pmesh.opposite(h2));
        pmesh.set_next(h1, tmp);

        // remove the extra halfedges
        let e = pmesh.edge(h2);
        pmesh.remove_edge(e);
    }

    // remove the extra vertices
    for vd in vertices_to_delete {
        pmesh.remove_vertex(vd);
    }
}

/// stitch_borders.h:664-789 `filter_stitchable_pairs`: the pairs whose stitching makes no edge
/// appear twice; the union-find holds the merged vertices of the pairs returned
fn filter_stitchable_pairs(pmesh: &Surface_mesh, to_stitch: &[halfedges_pair], uf: &mut Uf) -> Vec<halfedges_pair> {
    // Merge the vertices
    for hk in to_stitch {
        let h1 = hk.0;
        let h2 = hk.1;
        let (tgt1, src1) = (pmesh.target(h1), pmesh.source(h1));
        let (src2, tgt2) = (pmesh.source(h2), pmesh.target(h2));
        uf.uf_join_vertices(tgt1, src2);
        uf.uf_join_vertices(src1, tgt2);
    }

    // detect vertices that cannot be stitched because it would produce a non-manifold edge
    // We look for vertex to be stitched and collect all incident edges with another endpoint
    // to be stitched (that is not an edge scheduled for stitching). That way we can detect
    // if more that one edge will share the same two "master" endpoints.
    let mut halfedges_after_stitching: HashMap<(vertex_descriptor, vertex_descriptor), Vec<halfedge_descriptor>> = HashMap::new();

    let handled: Vec<(vertex_descriptor, Handle)> = uf.uf_handles.iter().map(|(v, h)| (*v, *h)).collect();
    for (vd, hvd) in handled {
        let tgt_root = uf.uf_vertices.find(hvd);
        let tgt_v = uf.uf_vertices.value(tgt_root);
        for hd in pmesh.halfedges_around_target(pmesh.halfedge(vd)) {
            let other_vd = pmesh.source(hd);

            if let Some(&it_res) = uf.uf_handles.get(&other_vd) {
                // if the other vertex is also involved in a merge
                if other_vd < vd {
                    continue; // avoid reporting twice the same edge
                }
                let src_root = uf.uf_vertices.find(it_res);
                let src_v = uf.uf_vertices.value(src_root);
                halfedges_after_stitching.entry(make_sorted_pair(tgt_v, src_v)).or_default().push(hd);
            } else {
                halfedges_after_stitching.entry(make_sorted_pair(tgt_v, other_vd)).or_default().push(hd);
            }
        }
    }

    // look for edges that will be present more than once after the stitching
    // (no edges scheduled for stitching involved)
    let mut unstitchable_vertices: HashSet<vertex_descriptor> = HashSet::new();
    for hs in halfedges_after_stitching.values() {
        match hs.len() {
            1 => {} // nothing to do
            n => {
                if n == 2 && is_border_edge_h(pmesh, hs[0]) && is_border_edge_h(pmesh, hs[hs.len() - 1]) {
                    continue; // these are edges that are most possibly scheduled for stitching or will create a two halfedge loop
                }
                // this is a bit extreme as maybe some could be stitched
                // (but safer because the master could be one of them)
                for &hd in hs {
                    unstitchable_vertices.insert(pmesh.source(hd));
                    unstitchable_vertices.insert(pmesh.target(hd));
                }
            }
        }
    }

    // filter halfedges to stitch
    if !unstitchable_vertices.is_empty() {
        let mut to_stitch_filtered: Vec<halfedges_pair> = Vec::with_capacity(to_stitch.len());
        for hk in to_stitch {
            // We test both halfedges because the previous test
            // might involve only one of the two halfedges
            if !unstitchable_vertices.contains(&pmesh.source(hk.0))
                && !unstitchable_vertices.contains(&pmesh.target(hk.0))
                && !unstitchable_vertices.contains(&pmesh.source(hk.1))
                && !unstitchable_vertices.contains(&pmesh.target(hk.1))
            {
                to_stitch_filtered.push(*hk);
            }
        }

        // redo union find as some "master" vertex might be unstitchable
        uf.clear();
        for hk in &to_stitch_filtered {
            let h1 = hk.0;
            let h2 = hk.1;
            let (tgt1, src1) = (pmesh.target(h1), pmesh.source(h1));
            let (src2, tgt2) = (pmesh.source(h2), pmesh.target(h2));
            uf.uf_join_vertices(tgt1, src2);
            uf.uf_join_vertices(src1, tgt2);
        }
        return to_stitch_filtered;
    }
    to_stitch.to_vec()
}

/// `CGAL::make_sorted_pair(a, b)`: the smaller first
fn make_sorted_pair(a: vertex_descriptor, b: vertex_descriptor) -> (vertex_descriptor, vertex_descriptor) {
    if a < b {
        (a, b)
    } else {
        (b, a)
    }
}

/// stitch_borders.h:791-833 `stitch_halfedge_range` with `Dummy_cycle_rep_maintainer` (its
/// `update_representatives` does nothing): the number of pairs stitched
fn stitch_halfedge_range(to_stitch: &[halfedges_pair], pmesh: &mut Surface_mesh) -> usize {
    // The first step of the algorithm is to filter halfedges to be stitched so that
    // after stitching no edges will be present more than once.
    let mut uf = Uf::new();
    let to_stitch_filtered = filter_stitchable_pairs(pmesh, to_stitch, &mut uf);

    // Actually stitching
    run_stitch_borders(pmesh, &to_stitch_filtered, &mut uf);

    to_stitch_filtered.len()
}

/// stitch_borders.h:867-1027 `zip_boundary_cycle` with `Default_halfedges_keeper`: stitches the
/// consecutive compatible halfedges of the boundary cycle of `bh` ("zipping"); `bh` becomes the null
/// halfedge when the whole cycle is stitched, else a border halfedge no stitching touched
fn zip_boundary_cycle(bh: &mut halfedge_descriptor, pmesh: &mut Surface_mesh) -> usize {
    let mut stitched_boundary_cycles_n = 0usize;

    // not everything is always stitchable
    let mut unstitchable_halfedges: BTreeSet<halfedge_descriptor> = BTreeSet::new();

    let null_h = Surface_mesh::null_halfedge();
    loop {
        // until there is nothing to stitch anymore
        if *bh == null_h {
            // the complete boundary cycle is stitched
            break;
        }

        let mut hn = pmesh.next(*bh);
        let mut start_h = null_h;
        loop {
            let hnn = pmesh.next(hn);

            if point_eq(&pmesh.point(pmesh.source(hn)), &pmesh.point(pmesh.target(hnn))) && !is_degenerate_edge(pmesh, hn) {
                if !unstitchable_halfedges.contains(&hn) {
                    start_h = hn;
                    break;
                }
            }

            hn = hnn;
            if hn == *bh {
                break;
            }
        }

        if start_h == null_h {
            // nothing to be stitched on this boundary cycle
            break;
        }

        // Associate as many consecutive halfedge pairs as possible ("zipping")
        let mut hedges_to_stitch: Vec<halfedges_pair> = Vec::new();

        let mut curr_h = start_h;
        let mut curr_hn = pmesh.next(curr_h);
        loop {
            // while we can expand the zipping range
            // Don't create an invalid polygon mesh, even if the geometry allows it
            if pmesh.face(pmesh.opposite(curr_h)) == pmesh.face(pmesh.opposite(curr_hn)) {
                unstitchable_halfedges.insert(curr_h);
                *bh = curr_hn;
                break;
            }

            if default_halfedges_keeper(curr_h, curr_hn) == curr_h {
                hedges_to_stitch.push((curr_h, curr_hn));
            } else {
                hedges_to_stitch.push((curr_hn, curr_h));
            }

            // check if we have reached the end of the boundary cycle
            if pmesh.prev(curr_h) == curr_hn || pmesh.prev(curr_h) == pmesh.next(curr_hn) {
                *bh = null_h;
                break;
            }

            curr_h = pmesh.prev(curr_h);
            curr_hn = pmesh.next(curr_hn);

            // check if the next two halfedges are not geometrically compatible
            if !point_eq(&pmesh.point(pmesh.source(curr_h)), &pmesh.point(pmesh.target(curr_hn))) || is_degenerate_edge(pmesh, curr_hn) {
                *bh = curr_hn;
                break;
            }
        }

        if !hedges_to_stitch.is_empty() {
            let local_stitches = stitch_halfedge_range(&hedges_to_stitch, pmesh);
            stitched_boundary_cycles_n += local_stitches;

            if local_stitches == 0 {
                // refused to stitch this halfedge pair range due to manifold issue
                for hp in &hedges_to_stitch {
                    unstitchable_halfedges.insert(hp.0);
                    unstitchable_halfedges.insert(hp.1);
                }
            }
        }
    }

    stitched_boundary_cycles_n
}

/// stitch_borders.h:1029-1087 `internal::stitch_boundary_cycle` with `Dummy_cycle_rep_maintainer`:
/// zips the cycle of `h`, then stitches the duplicated edges of what is left of it
fn stitch_boundary_cycle(h: halfedge_descriptor, pmesh: &mut Surface_mesh) -> usize {
    let mut bh = h;

    let mut cycle_halfedges: Vec<halfedge_descriptor> = pmesh.halfedges_around_face(bh);

    let mut res = zip_boundary_cycle(&mut bh, pmesh);
    if bh == Surface_mesh::null_halfedge() {
        // stitched everything
        return res;
    }

    // Re-compute the range if something was stitched
    if res != 0 {
        cycle_halfedges = pmesh.halfedges_around_face(bh);
    }

    let to_stitch = collect_duplicated_stitchable_boundary_edges(&cycle_halfedges, pmesh);

    res += stitch_halfedge_range(&to_stitch, pmesh);

    res
}

/// stitch_borders.h:1138-1156 `internal::stitch_boundary_cycles`
fn stitch_boundary_cycles(boundary_cycle_representatives: &[halfedge_descriptor], pmesh: &mut Surface_mesh) -> usize {
    let mut stitched_boundary_cycles_n = 0usize;
    for &h in boundary_cycle_representatives {
        stitched_boundary_cycles_n += stitch_boundary_cycle(h, pmesh);
    }
    stitched_boundary_cycles_n
}

/// stitch_borders.h:1290-1355 `internal::stitch_borders(boundary_cycle_representatives, pmesh,
/// cycle_maintainer, np)` with `Dummy_cycle_rep_maintainer`
fn stitch_borders_of(boundary_cycle_representatives: &[halfedge_descriptor], pmesh: &mut Surface_mesh) -> usize {
    if boundary_cycle_representatives.is_empty() {
        return 0;
    }

    let mut res = stitch_boundary_cycles(boundary_cycle_representatives, pmesh);

    // `Dummy_cycle_rep_maintainer::halfedges_to_consider()`: `halfedges(pmesh)`, read now
    let to_consider: Vec<halfedge_descriptor> = pmesh.halfedges().collect();

    let to_stitch = collect_duplicated_stitchable_boundary_edges(&to_consider, pmesh);
    res += stitch_halfedge_range(&to_stitch, pmesh);

    // `Dummy_cycle_rep_maintainer::cycle_representatives()`: the boundary cycles as they are now
    let new_representatives = extract_boundary_cycles(pmesh);

    // Don't care about keeping track of the sub-cycles as this is the last pass
    res += stitch_boundary_cycles(&new_representatives, pmesh);

    res
}

/// stitch_borders.h:1436-1456 `stitch_borders(pmesh)` (with `parameters::all_default()`): stitches
/// the boundary cycles of the mesh and its duplicated boundary edges; the number of halfedge pairs
/// stitched
pub fn stitch_borders(pmesh: &mut Surface_mesh) -> usize {
    let boundary_cycle_representatives = extract_boundary_cycles(pmesh);

    // We are working on all boundary cycles, so there is no need to keep track of any subset
    stitch_borders_of(&boundary_cycle_representatives, pmesh)
}
