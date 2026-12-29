//! CGAL/Polygon_mesh_processing/manifoldness.h (CGAL 5.4): `PMP::duplicate_non_manifold_vertices(pm)`,
//! which TextureToColor/Repair.hpp:90, 101 and 198 call on a `Surface_mesh<Epick::Point_3>`, with
//! the default named parameters (no output iterator, `vertex_is_constrained` the static `false`
//! map, whose `put` does nothing).

use std::collections::BTreeMap;

use crate::surface_mesh::{SM_Halfedge_index, SM_Vertex_index, Surface_mesh};

/// manifoldness.h:92-123, `internal::Vertex_collector<G>`: `std::map<vertex, std::vector<vertex>>`
#[derive(Default)]
pub struct Vertex_collector {
    collections: BTreeMap<SM_Vertex_index, Vec<SM_Vertex_index>>,
}

impl Vertex_collector {
    /// manifoldness.h:96
    fn has_old_vertex(&self, v: SM_Vertex_index) -> bool {
        self.collections.contains_key(&v)
    }
    /// manifoldness.h:97-101
    fn tag_old_vertex(&mut self, v: SM_Vertex_index) {
        debug_assert!(!self.has_old_vertex(v));
        self.collections.entry(v).or_default();
    }
    /// manifoldness.h:103-109
    fn collect_vertices(&mut self, v1: SM_Vertex_index, v2: SM_Vertex_index) {
        let verts = self.collections.entry(v1).or_default();
        if verts.is_empty() {
            verts.push(v1);
        }
        verts.push(v2);
    }
}

/// manifoldness.h:125-157, `internal::create_new_vertex_for_sector`
fn create_new_vertex_for_sector(sector_begin_h: SM_Halfedge_index, sector_last_h: SM_Halfedge_index, pm: &mut Surface_mesh) -> SM_Vertex_index {
    let old_vd = pm.target(sector_begin_h);
    // add_vertex(pm); put(vpm, new_vd, get(vpm, old_vd)); put(cmap, new_vd, true) (a no-op)
    let p = pm.point(old_vd);
    let new_vd = pm.add_vertex(p);
    pm.set_halfedge_v(new_vd, sector_begin_h);
    let mut h = sector_begin_h;
    loop {
        pm.set_target(h, new_vd);
        if h == sector_last_h {
            break;
        } else {
            h = pm.prev(pm.opposite(h));
        }
        if h == sector_begin_h {
            break; // for safety
        }
    }
    debug_assert!(h != sector_begin_h);
    new_vd
}

/// manifoldness.h:159-299, `internal::make_umbrella_manifold(h, pm, dmap, np)`
fn make_umbrella_manifold(h: SM_Halfedge_index, pm: &mut Surface_mesh, dmap: &mut Vertex_collector) -> usize {
    let mut nb_new_vertices = 0usize;
    let old_v = pm.target(h);
    // put(cmap, old_v, true): a no-op with the default map
    let mut border_counter = 0;
    let mut ih = h;
    let done = ih;
    let mut border_h = h;
    loop {
        if pm.is_border_h(ih) {
            border_h = ih;
            border_counter += 1;
        }
        ih = pm.prev(pm.opposite(ih));
        if ih == done {
            break;
        }
    }
    let is_non_manifold_within_umbrella = border_counter > 1;
    if !is_non_manifold_within_umbrella {
        // manifoldness.h:210-226
        let first_time_meeting_v = !dmap.has_old_vertex(old_v);
        if first_time_meeting_v {
            pm.set_halfedge_v(old_v, h);
            dmap.tag_old_vertex(old_v);
        } else {
            let last_h = pm.opposite(pm.next(h));
            let new_v = create_new_vertex_for_sector(h, last_h, pm);
            dmap.collect_vertices(old_v, new_v);
            nb_new_vertices = 1;
        }
    } else {
        // manifoldness.h:228-296: one sector per border halfedge
        let mut sector_start_h = border_h;
        debug_assert!(pm.is_border_h(border_h));
        let mut is_main_sector = true;
        loop {
            debug_assert!(pm.is_border_h(sector_start_h));
            let mut sector_last_h = sector_start_h;
            loop {
                let next_h = pm.prev(pm.opposite(sector_last_h));
                if pm.is_border_h(next_h) {
                    break;
                }
                sector_last_h = next_h;
                if sector_last_h == sector_start_h {
                    break;
                }
            }
            debug_assert!(!pm.is_border_h(sector_last_h));
            debug_assert!(sector_last_h != sector_start_h);
            let next_start_h = pm.prev(pm.opposite(sector_last_h));
            let must_create_new_vertex = !is_main_sector || dmap.has_old_vertex(old_v);
            let o = pm.opposite(sector_last_h);
            pm.set_next(sector_start_h, o);
            if must_create_new_vertex {
                let new_v = create_new_vertex_for_sector(sector_start_h, sector_last_h, pm);
                dmap.collect_vertices(old_v, new_v);
                nb_new_vertices += 1;
            } else {
                pm.set_halfedge_v(old_v, sector_start_h);
            }
            is_main_sector = false;
            sector_start_h = next_start_h;
            if sector_start_h == border_h {
                break;
            }
        }
    }
    nb_new_vertices
}

/// manifoldness.h:302-387, `non_manifold_vertices(pm, out)`: one halfedge of every umbrella of a
/// non-manifold vertex, in the order of the halfedges.
pub fn non_manifold_vertices(pm: &Surface_mesh) -> Vec<SM_Halfedge_index> {
    let mut out = Vec::new();
    let nv = pm.num_vertices() as usize;
    let nh = pm.num_halfedges() as usize;
    let mut known_nm_vertices = vec![false; nv];
    let mut visited_vertices = vec![SM_Halfedge_index::null(); nv];
    let mut visited_halfedges = vec![false; nh];
    for h in pm.halfedges() {
        if !visited_halfedges[h.idx() as usize] {
            visited_halfedges[h.idx() as usize] = true;
            let mut is_non_manifold = false;
            let v = pm.target(h);
            if visited_vertices[v.idx() as usize] != SM_Halfedge_index::null() {
                // already seen this vertex, but not from this star
                is_non_manifold = true;
                if !known_nm_vertices[v.idx() as usize] {
                    out.push(visited_vertices[v.idx() as usize]);
                }
            } else {
                visited_vertices[v.idx() as usize] = h;
            }
            let mut ih = h;
            let done = ih;
            let mut border_counter = 0;
            loop {
                visited_halfedges[ih.idx() as usize] = true;
                if pm.is_border_h(ih) {
                    border_counter += 1;
                }
                ih = pm.prev(pm.opposite(ih));
                if ih == done {
                    break;
                }
            }
            if border_counter > 1 {
                is_non_manifold = true;
            }
            if is_non_manifold {
                out.push(h);
                known_nm_vertices[v.idx() as usize] = true;
            }
        }
    }
    out
}

/// manifoldness.h:430-466, `duplicate_non_manifold_vertices(pm)`: the number of vertices created.
pub fn duplicate_non_manifold_vertices(pm: &mut Surface_mesh) -> usize {
    let non_manifold_cones = non_manifold_vertices(pm);
    let mut dmap = Vertex_collector::default();
    let mut nb_new_vertices = 0usize;
    if !non_manifold_cones.is_empty() {
        for h in non_manifold_cones {
            nb_new_vertices += make_umbrella_manifold(h, pm, &mut dmap);
        }
        // dmap.dump(Emptyset_iterator): nothing
    }
    nb_new_vertices
}
