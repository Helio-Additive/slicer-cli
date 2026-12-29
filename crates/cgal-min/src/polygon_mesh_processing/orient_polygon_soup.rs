//! CGAL/Polygon_mesh_processing/orient_polygon_soup.h (CGAL 5.4): `PMP::orient_polygon_soup(points,
//! polygons)`, which MeshBoolean.cpp:148 and TextureToColor/Repair.hpp:156 call, with the default
//! visitor (`Default_orientation_visitor`, orient_polygon_soup.h:47-54, whose callbacks do nothing).
//!
//! `Edge_map` is `std::vector<boost::container::flat_map<V_ID, flat_set<P_ID>>>` and `Marked_edges`
//! a `std::set<std::pair<V_ID, V_ID>>`: sorted containers, kept as `BTreeMap` / `BTreeSet` with the
//! same order (`begin()` is the smallest element).

use std::collections::{BTreeMap, BTreeSet};

use crate::surface_mesh::Point_3;

type V_ID = usize;
type P_ID = usize;
type Marked_edges = BTreeSet<(V_ID, V_ID)>;
type Edge_map = Vec<BTreeMap<V_ID, BTreeSet<P_ID>>>;

/// orient_polygon_soup.h:123, 125 (`300612`): the polygon id returned when the walk around a vertex
/// stops at a border or a marked edge.
const NO_POLYGON: P_ID = 300612;

/// orient_polygon_soup.h:59-478, `internal::Polygon_soup_orienter`
pub struct Polygon_soup_orienter<'a> {
    points: &'a mut Vec<Point_3>,
    polygons: &'a mut Vec<Vec<V_ID>>,
    edges: Edge_map,
    marked_edges: Marked_edges,
}

impl<'a> Polygon_soup_orienter<'a> {
    /// orient_polygon_soup.h:91-94, `canonical_edge`
    fn canonical_edge(i: V_ID, j: V_ID) -> (V_ID, V_ID) {
        if i < j {
            (i, j)
        } else {
            (j, i)
        }
    }

    /// orient_polygon_soup.h:96-99, `is_edge_marked`
    fn is_edge_marked(i: V_ID, j: V_ID, marked_edges: &Marked_edges) -> bool {
        marked_edges.contains(&Self::canonical_edge(i, j))
    }

    /// orient_polygon_soup.h:101-104, `set_edge_marked`
    fn set_edge_marked(i: V_ID, j: V_ID, marked_edges: &mut Marked_edges) {
        marked_edges.insert(Self::canonical_edge(i, j));
    }

    /// orient_polygon_soup.h:107-118, `get_neighbor_vertices`: (prev, v_id, next) in the polygon
    fn get_neighbor_vertices(v_id: V_ID, polygon_index: P_ID, polygons: &[Vec<V_ID>]) -> [V_ID; 3] {
        let poly = &polygons[polygon_index];
        let nbv = poly.len();
        let mut pvid = 0;
        while pvid != nbv {
            if v_id == poly[pvid] {
                break;
            }
            pvid += 1;
        }
        debug_assert!(pvid != nbv);
        let prev = poly[(pvid + nbv - 1) % nbv];
        let next = poly[(pvid + 1) % nbv];
        [prev, v_id, next]
    }

    /// orient_polygon_soup.h:119-129, `next_cw_vertex_around_source`
    fn next_cw_vertex_around_source(src: V_ID, tgt: V_ID, polygons: &[Vec<V_ID>], edges: &Edge_map, marked_edges: &Marked_edges) -> (V_ID, P_ID) {
        if Self::is_edge_marked(src, tgt, marked_edges) {
            return (src, NO_POLYGON);
        }
        match edges[tgt].get(&src) {
            // the vertex is on the border
            None => (src, NO_POLYGON),
            Some(set) => {
                debug_assert!(set.len() == 1);
                let p_id = *set.iter().next().expect("one polygon");
                (Self::get_neighbor_vertices(src, p_id, polygons)[2], p_id)
            }
        }
    }

    /// orient_polygon_soup.h:131-141, `next_ccw_vertex_around_target`
    fn next_ccw_vertex_around_target(src: V_ID, tgt: V_ID, polygons: &[Vec<V_ID>], edges: &Edge_map, marked_edges: &Marked_edges) -> (V_ID, P_ID) {
        if Self::is_edge_marked(src, tgt, marked_edges) {
            return (tgt, NO_POLYGON);
        }
        match edges[tgt].get(&src) {
            None => (tgt, NO_POLYGON),
            Some(set) => {
                debug_assert!(set.len() == 1);
                let p_id = *set.iter().next().expect("one polygon");
                (Self::get_neighbor_vertices(tgt, p_id, polygons)[0], p_id)
            }
        }
    }

    /// orient_polygon_soup.h:143-146, `inverse_orientation`
    fn inverse_orientation(&mut self, index: usize) {
        self.polygons[index].reverse();
    }

    /// orient_polygon_soup.h:148-158, `replace_vertex_index_in_polygon`
    fn replace_vertex_index_in_polygon(&mut self, polygon_id: usize, old_index: V_ID, new_index: V_ID) {
        for i in self.polygons[polygon_id].iter_mut() {
            if *i == old_index {
                *i = new_index;
            }
        }
    }

    /// orient_polygon_soup.h:160-170, `fill_incident_polygons_per_vertex`
    fn fill_incident_polygons_per_vertex(polygons: &[Vec<V_ID>], incident_polygons_per_vertex: &mut [Vec<P_ID>]) {
        for (ip, poly) in polygons.iter().enumerate() {
            for &iv in poly {
                incident_polygons_per_vertex[iv].push(ip);
            }
        }
    }

    /// orient_polygon_soup.h:172-175, the constructor: `edges(points.size())`
    pub fn new(points: &'a mut Vec<Point_3>, polygons: &'a mut Vec<Vec<V_ID>>) -> Self {
        let n = points.len();
        Polygon_soup_orienter { points, polygons, edges: vec![BTreeMap::new(); n], marked_edges: BTreeSet::new() }
    }

    /// orient_polygon_soup.h:177-220, `fill_edge_map()`
    pub fn fill_edge_map(&mut self) {
        let polygons = &*self.polygons;
        // orient_polygon_soup.h:179-187
        for (i, poly) in polygons.iter().enumerate() {
            let size = poly.len();
            for j in 0..size {
                let i0 = poly[j];
                let i1 = poly[(j + 1) % size];
                self.edges[i0].entry(i1).or_default().insert(i);
            }
        }
        // orient_polygon_soup.h:189-209: mark the edges shared by more than two polygons
        self.marked_edges.clear();
        for poly in polygons.iter() {
            let size = poly.len();
            for j in 0..size {
                let i0 = poly[j];
                let i1 = poly[(j + 1) % size];
                let mut nb_edges = 0usize;
                if let Some(s) = self.edges[i0].get(&i1) {
                    nb_edges += s.len();
                }
                if let Some(s) = self.edges[i1].get(&i0) {
                    nb_edges += s.len();
                }
                if nb_edges > 2 {
                    Self::set_edge_marked(i0, i1, &mut self.marked_edges);
                }
            }
        }
    }

    /// orient_polygon_soup.h:232-338, `orient()`
    pub fn orient(&mut self) {
        let mut oriented = vec![false; self.polygons.len()];
        let mut stack: Vec<usize> = Vec::new();
        let mut polygon_index: P_ID = 0;
        while polygon_index != self.polygons.len() {
            while polygon_index != self.polygons.len() && oriented[polygon_index] {
                polygon_index += 1;
            }
            if polygon_index == self.polygons.len() {
                break;
            }
            oriented[polygon_index] = true;
            stack.push(polygon_index);
            while let Some(to_be_oriented_index) = stack.pop() {
                let size = self.polygons[to_be_oriented_index].len();
                for ih in 0..size {
                    let ihp1 = (ih + 1) % size;
                    let i1 = self.polygons[to_be_oriented_index][ih];
                    let i2 = self.polygons[to_be_oriented_index][ihp1];
                    if Self::is_edge_marked(i1, i2, &self.marked_edges) {
                        continue;
                    }
                    // orient_polygon_soup.h:272-279
                    let same: Vec<P_ID> = self.edges[i1].get(&i2).expect("the polygon's own edge").iter().copied().collect();
                    let other: Option<P_ID> = self.edges[i2].get(&i1).map(|s| *s.iter().next().expect("non-empty"));
                    if same.len() > 1 {
                        // orient_polygon_soup.h:282-317: another polygon has the edge in the same
                        // orientation: reverse it if it is not oriented yet
                        let mut index = same[0];
                        if index == to_be_oriented_index {
                            index = same[1];
                        }
                        if oriented[index] {
                            Self::set_edge_marked(i1, i2, &mut self.marked_edges);
                            continue;
                        }
                        let psize = self.polygons[index].len();
                        for j in 0..psize {
                            let i0 = self.polygons[index][j];
                            let i1b = self.polygons[index][(j + 1) % psize];
                            let set = self.edges[i0].get_mut(&i1b).expect("the edge of the polygon");
                            let r = set.remove(&index);
                            debug_assert!(r);
                            if set.is_empty() {
                                self.edges[i0].remove(&i1b);
                            }
                        }
                        self.inverse_orientation(index);
                        for j in 0..psize {
                            let i0 = self.polygons[index][j];
                            let i1b = self.polygons[index][(j + 1) % psize];
                            self.edges[i0].entry(i1b).or_default().insert(index);
                        }
                        oriented[index] = true;
                        stack.push(index);
                    } else if let Some(index) = other {
                        // orient_polygon_soup.h:319-328
                        if oriented[index] {
                            continue;
                        }
                        oriented[index] = true;
                        stack.push(index);
                    }
                }
            }
        }
    }

    /// orient_polygon_soup.h:340-422, `duplicate_singular_vertices()` (the default visitor: the
    /// `link_connected_polygons` branch of line 367 is not taken)
    pub fn duplicate_singular_vertices(&mut self) {
        let mut incident_polygons_per_vertex: Vec<Vec<P_ID>> = vec![Vec::new(); self.points.len()];
        Self::fill_incident_polygons_per_vertex(self.polygons, &mut incident_polygons_per_vertex);
        let mut vertices_to_duplicate: Vec<(V_ID, Vec<P_ID>)> = Vec::new();
        let nbv = self.points.len();
        for v_id in 0..nbv {
            let incident_polygons = &incident_polygons_per_vertex[v_id];
            if incident_polygons.is_empty() {
                continue; // isolated vertex
            }
            let mut visited_polygons: BTreeSet<P_ID> = BTreeSet::new();
            let mut nb_link_ccs = 0usize;
            for &p_id in incident_polygons {
                if !visited_polygons.insert(p_id) {
                    continue; // already visited
                }
                nb_link_ccs += 1;
                if nb_link_ccs != 1 {
                    vertices_to_duplicate.push((v_id, Vec::new()));
                }
                let neighbors = Self::get_neighbor_vertices(v_id, p_id, self.polygons);
                let mut next = neighbors[2];
                if nb_link_ccs != 1 {
                    vertices_to_duplicate.last_mut().expect("pushed").1.push(p_id);
                }
                // orient_polygon_soup.h:379-389: turn around the vertex one way
                loop {
                    let (n, other_p_id) = Self::next_cw_vertex_around_source(v_id, next, self.polygons, &self.edges, &self.marked_edges);
                    next = n;
                    if next == v_id {
                        break;
                    }
                    visited_polygons.insert(other_p_id);
                    if nb_link_ccs != 1 {
                        vertices_to_duplicate.last_mut().expect("pushed").1.push(other_p_id);
                    }
                    if next == neighbors[0] {
                        break;
                    }
                }
                // orient_polygon_soup.h:391-403: a border was met, turn the other way
                if next == v_id {
                    next = neighbors[0];
                    loop {
                        let (n, other_p_id) = Self::next_ccw_vertex_around_target(next, v_id, self.polygons, &self.edges, &self.marked_edges);
                        next = n;
                        if next == v_id {
                            break;
                        }
                        visited_polygons.insert(other_p_id);
                        if nb_link_ccs != 1 {
                            vertices_to_duplicate.last_mut().expect("pushed").1.push(other_p_id);
                        }
                    }
                }
            }
        }
        // orient_polygon_soup.h:411-421
        let n_dup = vertices_to_duplicate.len();
        self.edges.resize(self.edges.len() + n_dup, BTreeMap::new());
        for (v, pids) in vertices_to_duplicate {
            let new_index = self.points.len();
            let p = self.points[v];
            self.points.push(p);
            for polygon_id in pids {
                self.replace_vertex_index_in_polygon(polygon_id, v, new_index);
            }
        }
    }
}

/// orient_polygon_soup.h:525-547, `orient_polygon_soup(points, polygons, np)` with the default
/// named parameters (orient_polygon_soup.h:549-555): whether no point had to be duplicated.
pub fn orient_polygon_soup(points: &mut Vec<Point_3>, polygons: &mut Vec<Vec<usize>>) -> bool {
    let inital_nb_pts = points.len();
    let mut orienter = Polygon_soup_orienter::new(points, polygons);
    orienter.fill_edge_map();
    orienter.orient();
    orienter.duplicate_singular_vertices();
    inital_nb_pts == orienter.points.len()
}
