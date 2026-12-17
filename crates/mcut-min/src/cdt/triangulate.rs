//! mcut's include/mcut/internal/cdt/triangulate.h: `triangulator_t<double, locator_kdtree_t>`.
//! Ported: the constructors without a locator argument; vertex insertion (`insert_vertices` in
//! both orders with libc++'s `std::mt19937`, the super-triangle or a custom super-geometry, the
//! walking search from the k-d tree's near point, the splits of a triangle or an edge, the
//! Delaunay flips); constraints (`insert_edges` and `conform_to_edges` with the IGNORE and RESOLVE
//! strategies and the distance tolerance: `insert_edge`, `conform_to_edge`,
//! `get_intersected_triangle`, `get_intersection_point_coords`, the pseudo-polygon triangulation,
//! `insert_vertex_and_flip_fixed_edges`, `fixEdge`, `make_dummies`, `erase_dummies`); the
//! finalisation (`erase_outer_triangles`, `eraseSuperTriangle`, `erase_outer_triangles_and_holes`
//! with `calculate_triangle_depths` / `peel_layer`, `finalise_triangulation`, `remove_triangles`).
//! `fixedEdges`, `overlapCount` and `pieceToOriginals` keep libc++'s iteration order
//! (`libcxx_hash_table`): frontend.cpp reads `fixedEdges` in that order, and the depth peeling's
//! seed order depends on it. `std::stack` is a `Vec` (top = last). The C++ `std::runtime_error`s
//! are `Err` with the same text. Not ported: the constructor taking a locator object.

use std::collections::{HashMap, HashSet};

use crate::cdt::kdtree::locator_kdtree_t;
use crate::cdt::utils::*;
use crate::libcxx_hash_table::libcxx_hash_table;

/// `std::hash<std::uint32_t>` (the identity in libc++)
fn hash_u32(x: &u32) -> usize {
    *x as usize
}

/// `std::hash<cdt::edge_t>` as a `size_t`
fn hash_edge_usize(e: &edge_t) -> usize {
    hash_edge_t(e) as usize
}
use crate::math::Vec2;

/// triangulate.h 30-35, `vertex_insertion_order_t::Enum`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum vertex_insertion_order_t {
    /// vertices will be inserted in random order
    RANDOM,
    /// vertices will be inserted in the same order as provided
    AS_GIVEN,
}

/// triangulate.h 44-49, `action_on_intersecting_constraint_edges_t::Enum`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum action_on_intersecting_constraint_edges_t {
    /// constraint edge intersections are not checked
    IGNORE,
    /// constraint edge intersections are resolved
    RESOLVE,
}

/// triangulate.h 1307-1311, `detail::lerp(a, b, t)`: `(1 - t) * a + t * b`, the left product fused
pub fn lerp(a: f64, b: f64, t: f64) -> f64 {
    (1.0 - t).mul_add(a, t * b)
}

/// triangulate.h 1313-1337, `detail::get_intersection_point_coords(a, b, c, d)`: the crossing of
/// segments ab and cd, interpolated on the shorter one
pub fn get_intersection_point_coords(a: &Vec2, b: &Vec2, c: &Vec2, d: &Vec2) -> Vec2 {
    if get_square_distance(a, b) < get_square_distance(c, d) {
        let a_cd = crate::shewchuk::orient2d(c, d, a);
        let b_cd = crate::shewchuk::orient2d(c, d, b);
        let t = a_cd / (a_cd - b_cd);
        [lerp(a[0], b[0], t), lerp(a[1], b[1], t)]
    } else {
        let c_ab = crate::shewchuk::orient2d(a, b, c);
        let d_ab = crate::shewchuk::orient2d(a, b, d);
        let t = c_ab / (c_ab - d_ab);
        [lerp(c[0], d[0], t), lerp(c[1], d[1], t)]
    }
}

/// triangulate.h 37-42, `super_geometry_type_t::Enum`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum super_geometry_type_t {
    SUPER_TRIANGLE,
    CUSTOM,
}

/// libc++'s `std::mt19937` (the 32-bit Mersenne Twister): triangulate.h 897's
/// `detail::randGenerator`
#[derive(Debug, Clone)]
pub struct mt19937 {
    mt: [u32; 624],
    index: usize,
}

impl mt19937 {
    /// `std::mt19937(seed)`
    pub fn new(seed: u32) -> Self {
        let mut g = mt19937 { mt: [0; 624], index: 624 };
        g.seed(seed);
        g
    }
    /// `seed(value)`
    pub fn seed(&mut self, value: u32) {
        self.mt[0] = value;
        for i in 1..624 {
            self.mt[i] = 1_812_433_253u32.wrapping_mul(self.mt[i - 1] ^ (self.mt[i - 1] >> 30)).wrapping_add(i as u32);
        }
        self.index = 624;
    }
    /// `operator()()`
    pub fn next_u32(&mut self) -> u32 {
        if self.index >= 624 {
            for i in 0..624 {
                let y = (self.mt[i] & 0x8000_0000) | (self.mt[(i + 1) % 624] & 0x7fff_ffff);
                let mut v = self.mt[(i + 397) % 624] ^ (y >> 1);
                if y & 1 != 0 {
                    v ^= 0x9908_b0df;
                }
                self.mt[i] = v;
            }
            self.index = 0;
        }
        let mut y = self.mt[self.index];
        self.index += 1;
        y ^= y >> 11;
        y ^= (y << 7) & 0x9d2c_5680;
        y ^= (y << 15) & 0xefc6_0000;
        y ^= y >> 18;
        y
    }
}

/// triangulate.h 896-907, `detail::random_shuffle(first, last)`
pub fn random_shuffle(rand_generator: &mut mt19937, v: &mut [u32]) {
    let n = v.len() as i64;
    let mut i = n - 1;
    while i > 0 {
        let j = (rand_generator.next_u32() as u64 % (i as u64 + 1)) as usize;
        v.swap(i as usize, j);
        i -= 1;
    }
}

/// triangulate.h 135-890, `triangulator_t<double, locator_kdtree_t<double>>` (the members the
/// vertex insertion uses). `rand_generator` is the header's `static` generator of the translation
/// unit; `insert_vertices` reseeds it with 9001 on every call (triangulate.h 931).
#[derive(Debug, Clone)]
pub struct triangulator_t {
    /// triangulation's vertices
    pub vertices: Vec<Vec2>,
    /// triangulation's triangles
    pub triangles: Vec<triangle_t>,
    /// triangulation's constraints (fixed edges), in libc++'s `std::unordered_set<edge_t>` order
    pub fixed_edges: libcxx_hash_table<edge_t, ()>,
    pub vert_tris: Vec<Vec<u32>>,
    /// `overlapCount`: how many more times a fixed edge was given (libc++'s order)
    pub overlap_count: libcxx_hash_table<edge_t, u16>,
    /// `pieceToOriginals`: the original constraint edges of an edge piece (libc++'s order)
    pub piece_to_originals: libcxx_hash_table<edge_t, Vec<edge_t>>,
    m_dummy_tris: Vec<u32>,
    m_near_pt_locator: locator_kdtree_t,
    m_n_target_verts: usize,
    m_super_geom_type: super_geometry_type_t,
    m_vertex_insertion_order: vertex_insertion_order_t,
    m_intersecting_edges_strategy: action_on_intersecting_constraint_edges_t,
    m_min_dist_to_constraint_edge: f64,
    pub rand_generator: mt19937,
}

impl triangulator_t {
    /// triangulate.h 1044-1053, `triangulator_t(vertexInsertionOrder)` (the other defaults:
    /// IGNORE intersecting edges, no minimum distance)
    pub fn new(vertex_insertion_order: vertex_insertion_order_t) -> Self {
        triangulator_t {
            vertices: Vec::new(),
            triangles: Vec::new(),
            fixed_edges: libcxx_hash_table::new(hash_edge_usize),
            vert_tris: Vec::new(),
            overlap_count: libcxx_hash_table::new(hash_edge_usize),
            piece_to_originals: libcxx_hash_table::new(hash_edge_usize),
            m_dummy_tris: Vec::new(),
            m_near_pt_locator: locator_kdtree_t::default(),
            m_n_target_verts: 0,
            m_super_geom_type: super_geometry_type_t::SUPER_TRIANGLE,
            m_vertex_insertion_order: vertex_insertion_order,
            m_intersecting_edges_strategy: action_on_intersecting_constraint_edges_t::IGNORE,
            m_min_dist_to_constraint_edge: 0.0,
            rand_generator: mt19937::new(9001),
        }
    }

    /// triangulate.h 1055-1065, `triangulator_t(vertexInsertionOrder, intersectingEdgesStrategy,
    /// minDistToConstraintEdge)`
    pub fn with_options(vertex_insertion_order: vertex_insertion_order_t, intersecting_edges_strategy: action_on_intersecting_constraint_edges_t, min_dist_to_constraint_edge: f64) -> Self {
        let mut t = Self::new(vertex_insertion_order);
        t.m_intersecting_edges_strategy = intersecting_edges_strategy;
        t.m_min_dist_to_constraint_edge = min_dist_to_constraint_edge;
        t
    }

    /// triangulate.h 2111-2115, `is_finalized()`
    pub fn is_finalized(&self) -> bool {
        self.vert_tris.is_empty() && !self.vertices.is_empty()
    }

    /// triangulate.h 915-969, `insert_vertices(first, last, get_x, get_y)`; the C++ throws
    /// `std::runtime_error` (an `Err` here) on a finalised triangulation or a point no triangle holds
    pub fn insert_vertices(&mut self, new_vertices: &[Vec2]) -> Result<(), &'static str> {
        if self.is_finalized() {
            return Err("triangulator_t was finalized with 'erase...' method. Inserting new vertices is not possible");
        }
        self.rand_generator.seed(9001); // ensure deterministic behavior
        if self.vertices.is_empty() {
            self.add_super_triangle(&expand_with_points(new_vertices));
        }
        let n_existing_verts = self.vertices.len();
        self.vertices.reserve(new_vertices.len());
        for it in new_vertices {
            self.create_vertex([get_x_coord_vec2d(it), get_y_coord_vec2d(it)], Vec::new());
        }
        match self.m_vertex_insertion_order {
            vertex_insertion_order_t::AS_GIVEN => {
                for k in 0..new_vertices.len() {
                    self.insert_vertex((n_existing_verts + k) as u32)?;
                }
            }
            vertex_insertion_order_t::RANDOM => {
                let mut ii: Vec<u32> = (0..new_vertices.len()).map(|k| (n_existing_verts + k) as u32).collect();
                random_shuffle(&mut self.rand_generator, &mut ii);
                for it in ii {
                    self.insert_vertex(it)?;
                }
            }
        }
        Ok(())
    }

    /// triangulate.h 1082-1090, `change_neighbour(iT, iVedge1, iVedge2, newNeighbor)`
    pub fn change_neighbour_edge(&mut self, i_t: u32, i_vedge1: u32, i_vedge2: u32, new_neighbor: u32) -> Result<(), &'static str> {
        let t = &mut self.triangles[i_t as usize];
        let k = opposite_triangle_index_edge(t, i_vedge1, i_vedge2)?;
        t.neighbors[k as usize] = new_neighbor;
        Ok(())
    }

    /// triangulate.h 1262-1273, `add_triangle(t)`: a dummy slot first
    pub fn add_triangle_with(&mut self, t: triangle_t) -> u32 {
        if self.m_dummy_tris.is_empty() {
            self.triangles.push(t);
            return (self.triangles.len() - 1) as u32;
        }
        let nxt_dummy = self.m_dummy_tris.pop().unwrap();
        self.triangles[nxt_dummy as usize] = t;
        nxt_dummy
    }

    /// triangulate.h 1275-1289, `add_triangle()`: a dummy triangle (or a dummy slot)
    pub fn add_triangle(&mut self) -> u32 {
        if self.m_dummy_tris.is_empty() {
            let dummy = triangle_t { vertices: [NULL_VERTEX; 3], neighbors: [NULL_NEIGHBOUR; 3] };
            self.triangles.push(dummy);
            return (self.triangles.len() - 1) as u32;
        }
        self.m_dummy_tris.pop().unwrap()
    }

    /// triangulate.h 1599-1626, `add_super_triangle(box)`: an equilateral triangle around the box's
    /// circumscribed circle enlarged by 10%
    pub fn add_super_triangle(&mut self, b: &box2d_t) {
        self.m_n_target_verts = 3;
        self.m_super_geom_type = super_geometry_type_t::SUPER_TRIANGLE;

        let center: Vec2 = [(b.min[0] + b.max[0]) / 2.0, (b.min[1] + b.max[1]) / 2.0];
        let w = b.max[0] - b.min[0];
        let h = b.max[1] - b.min[1];
        // std::sqrt(w * w + h * h): the left product fused
        let mut r = w.mul_add(w, h * h).sqrt() / 2.0; // incircle radius
        r *= 1.1;
        let big_r = 2.0 * r; // excircle radius
        let shift_x = big_r * 3.0f64.sqrt() / 2.0; // R * cos(30 deg)
        let pos_v1: Vec2 = [center[0] - shift_x, center[1] - r];
        let pos_v2: Vec2 = [center[0] + shift_x, center[1] - r];
        let pos_v3: Vec2 = [center[0], center[1] + big_r];
        self.create_vertex(pos_v1, vec![0]);
        self.create_vertex(pos_v2, vec![0]);
        self.create_vertex(pos_v3, vec![0]);
        let super_tri = triangle_t { vertices: [0, 1, 2], neighbors: [NULL_NEIGHBOUR; 3] };
        self.add_triangle_with(super_tri);
        let vs = self.vertices.clone();
        self.m_near_pt_locator.initialize(&vs);
    }

    /// triangulate.h 1628-1635, `create_vertex(pos, tris)`
    pub fn create_vertex(&mut self, pos: Vec2, tris: Vec<u32>) {
        self.vertices.push(pos);
        self.vert_tris.push(tris);
    }

    /// triangulate.h 1693-1707, `insert_vertex(iVert)`
    pub fn insert_vertex(&mut self, i_vert: u32) -> Result<(), &'static str> {
        let v = self.vertices[i_vert as usize];
        let tris_at = self.walking_search_triangle_at(&v)?;
        let mut tri_stack = if tris_at[1] == NULL_NEIGHBOUR {
            self.insert_point_in_triangle(i_vert, tris_at[0])?
        } else {
            self.insert_point_on_edge(i_vert, tris_at[0], tris_at[1])?
        };
        self.enforce_delaunay_property_using_edge_flips(&v, i_vert, &mut tri_stack)?;
        let vs = std::mem::take(&mut self.vertices);
        self.m_near_pt_locator.add_point(i_vert, &vs);
        self.vertices = vs;
        Ok(())
    }

    /// triangulate.h 1709-1736, `enforce_delaunay_property_using_edge_flips(v, iVert, triStack)`
    pub fn enforce_delaunay_property_using_edge_flips(&mut self, v: &Vec2, i_vert: u32, tri_stack: &mut Vec<u32>) -> Result<(), &'static str> {
        while let Some(i_t) = tri_stack.pop() {
            let t = self.triangles[i_t as usize];
            let i_topo = get_opposite_triangle_index(&t, i_vert)?;
            if i_topo == NULL_NEIGHBOUR {
                continue;
            }
            if self.check_is_edgeflip_needed_tri(v, i_t, i_topo, i_vert)? {
                self.do_edgeflip(i_t, i_topo)?;
                tri_stack.push(i_t);
                tri_stack.push(i_topo);
            }
        }
        Ok(())
    }

    /// triangulate.h 1760-1801, `check_is_edgeflip_needed(v, iV, iV1, iV2, iV3)`: the
    /// super-triangle's vertices handled by orientation, the others by the circumcircle test
    pub fn check_is_edgeflip_needed(&self, v: &Vec2, i_v: u32, i_v1: u32, i_v2: u32, i_v3: u32) -> bool {
        let v1 = &self.vertices[i_v1 as usize];
        let v2 = &self.vertices[i_v2 as usize];
        let v3 = &self.vertices[i_v3 as usize];
        let l = |p: &Vec2, a: &Vec2, b: &Vec2| locate_point_wrt_line(p, a, b, 0.0);
        if self.m_super_geom_type == super_geometry_type_t::SUPER_TRIANGLE {
            if i_v < 3 {
                // flip-candidate edge touches super-triangle
                if i_v1 < 3 {
                    return l(v1, v2, v3) == l(v, v2, v3);
                }
                if i_v3 < 3 {
                    return l(v3, v1, v2) == l(v, v1, v2);
                }
                return false; // original edge does not touch super-triangle
            }
            if i_v2 < 3 {
                // flip-candidate edge touches super-triangle
                if i_v1 < 3 {
                    return l(v1, v, v3) == l(v2, v, v3);
                }
                if i_v3 < 3 {
                    return l(v3, v1, v) == l(v2, v1, v);
                }
                return false; // original edge does not touch super-triangle
            }
            // flip-candidate edge does not touch super-triangle
            if i_v1 < 3 {
                return l(v1, v2, v3) == l(v, v2, v3);
            }
            if i_v3 < 3 {
                return l(v3, v1, v2) == l(v, v1, v2);
            }
        }
        check_is_in_circumcircle(v, v1, v2, v3)
    }

    /// triangulate.h 1803-1834, `check_is_edgeflip_needed(v, iT, iTopo, iV)`: never across a fixed edge
    pub fn check_is_edgeflip_needed_tri(&self, v: &Vec2, i_t: u32, i_topo: u32, i_v: u32) -> Result<bool, &'static str> {
        let t_opo = &self.triangles[i_topo as usize];
        let i = get_opposite_vertex_index(t_opo, i_t)?;
        let i_v2 = t_opo.vertices[i as usize];
        let i_v1 = t_opo.vertices[cw(i) as usize];
        let i_v3 = t_opo.vertices[ccw(i) as usize];
        if self.fixed_edges.count(&edge_t::new(i_v1, i_v3)) != 0 {
            return Ok(false);
        }
        Ok(self.check_is_edgeflip_needed(v, i_v, i_v1, i_v2, i_v3))
    }

    /// triangulate.h 1836-1872, `walk_triangles(startVertex, pos)`: from the vertex's first
    /// triangle across the first edge (from a random offset) that has the point on its right,
    /// never into a triangle already visited
    pub fn walk_triangles(&mut self, start_vertex: u32, pos: &Vec2) -> u32 {
        let mut curr_tri = self.vert_tris[start_vertex as usize][0];
        let mut visited: HashSet<u32> = HashSet::new();
        let mut found = false;
        while !found {
            let t = self.triangles[curr_tri as usize];
            found = true;
            // stochastic offset to randomize which edge we check first
            let offset = self.rand_generator.next_u32() % 3;
            for i_ in 0..3u32 {
                let i = (i_ + offset) % 3;
                let v_start = &self.vertices[t.vertices[i as usize] as usize];
                let v_end = &self.vertices[t.vertices[ccw(i) as usize] as usize];
                let edge_check = locate_point_wrt_line(pos, v_start, v_end, 0.0);
                if edge_check == point_to_line_location_t::RIGHT_SIDE && t.neighbors[i as usize] != NULL_NEIGHBOUR && visited.insert(t.neighbors[i as usize]) {
                    found = false;
                    curr_tri = t.neighbors[i as usize];
                    break;
                }
            }
        }
        curr_tri
    }

    /// triangulate.h 456-478 (inline), `walking_search_triangle_at(pos)`
    pub fn walking_search_triangle_at(&mut self, pos: &Vec2) -> Result<[u32; 2], &'static str> {
        let mut out = [NULL_NEIGHBOUR, NULL_NEIGHBOUR];
        let start_vertex = self.m_near_pt_locator.near_point(pos, &self.vertices);
        let i_t = self.walk_triangles(start_vertex, pos);
        let t = &self.triangles[i_t as usize];
        let v1 = &self.vertices[t.vertices[0] as usize];
        let v2 = &self.vertices[t.vertices[1] as usize];
        let v3 = &self.vertices[t.vertices[2] as usize];
        let loc = locate_point_wrt_triangle(pos, v1, v2, v3);
        if loc == point_to_triangle_location_t::OUTSIDE {
            return Err("No triangle was found at position");
        }
        out[0] = i_t;
        if check_on_edge(loc) {
            out[1] = t.neighbors[edge_neighbour(loc) as usize];
        }
        Ok(out)
    }

    /// triangulate.h 386-418 (inline), `trianglesAt(pos)`: the first triangle holding the point
    pub fn triangles_at(&self, pos: &Vec2) -> Result<[u32; 2], &'static str> {
        let mut out = [NULL_NEIGHBOUR, NULL_NEIGHBOUR];
        for (i, t) in self.triangles.iter().enumerate() {
            let v1 = &self.vertices[t.vertices[0] as usize];
            let v2 = &self.vertices[t.vertices[1] as usize];
            let v3 = &self.vertices[t.vertices[2] as usize];
            let loc = locate_point_wrt_triangle(pos, v1, v2, v3);
            if loc == point_to_triangle_location_t::OUTSIDE {
                continue;
            }
            out[0] = i as u32;
            if check_on_edge(loc) {
                out[1] = t.neighbors[edge_neighbour(loc) as usize];
            }
            return Ok(out);
        }
        Err("No triangle was found at position")
    }

    /// triangulate.h 503-546 (inline), `insert_point_in_triangle(v, iT)`: two new triangles and the
    /// old one reused; returns the stack (iT, iNewT1, iNewT2)
    pub fn insert_point_in_triangle(&mut self, v: u32, i_t: u32) -> Result<Vec<u32>, &'static str> {
        let i_new_t1 = self.add_triangle();
        let i_new_t2 = self.add_triangle();

        let t = self.triangles[i_t as usize];
        let vv = t.vertices;
        let nn = t.neighbors;
        let (v1, v2, v3) = (vv[0], vv[1], vv[2]);
        let (n1, n2, n3) = (nn[0], nn[1], nn[2]);
        // make two new triangles and convert current triangle to 3rd new triangle
        self.triangles[i_new_t1 as usize] = triangle_t::make([v2, v3, v], [n2, i_new_t2, i_t]);
        self.triangles[i_new_t2 as usize] = triangle_t::make([v3, v1, v], [n3, i_t, i_new_t1]);
        self.triangles[i_t as usize] = triangle_t::make([v1, v2, v], [n1, i_new_t1, i_new_t2]);
        // make and add a new vertex
        self.add_adjacent_triangles3(v, i_t, i_new_t1, i_new_t2);
        // adjust lists of adjacent triangles for v1, v2, v3
        self.add_adjacent_triangle(v1, i_new_t2);
        self.add_adjacent_triangle(v2, i_new_t1);
        self.remove_adjacent_triangle(v3, i_t);
        self.add_adjacent_triangle(v3, i_new_t1);
        self.add_adjacent_triangle(v3, i_new_t2);
        // change triangle neighbor's neighbors to new triangles
        self.change_neighbour(n2, i_t, i_new_t1)?;
        self.change_neighbour(n3, i_t, i_new_t2)?;
        Ok(vec![i_t, i_new_t1, i_new_t2])
    }

    /// triangulate.h 330-384 (inline), `insert_point_on_edge(v, iT1, iT2)`: returns the stack
    /// (iT1, iTnew2, iT2, iTnew1)
    pub fn insert_point_on_edge(&mut self, v: u32, i_t1: u32, i_t2: u32) -> Result<Vec<u32>, &'static str> {
        let i_tnew1 = self.add_triangle();
        let i_tnew2 = self.add_triangle();

        let t1 = self.triangles[i_t1 as usize];
        let t2 = self.triangles[i_t2 as usize];
        let mut i = get_opposite_vertex_index(&t1, i_t2)?;
        let v1 = t1.vertices[i as usize];
        let v2 = t1.vertices[ccw(i) as usize];
        let n1 = t1.neighbors[i as usize];
        let n4 = t1.neighbors[cw(i) as usize];
        i = get_opposite_vertex_index(&t2, i_t1)?;
        let v3 = t2.vertices[i as usize];
        let v4 = t2.vertices[ccw(i) as usize];
        let n3 = t2.neighbors[i as usize];
        let n2 = t2.neighbors[cw(i) as usize];
        // add new triangles and change existing ones
        self.triangles[i_t1 as usize] = triangle_t::make([v1, v2, v], [n1, i_tnew2, i_tnew1]);
        self.triangles[i_t2 as usize] = triangle_t::make([v3, v4, v], [n3, i_tnew1, i_tnew2]);
        self.triangles[i_tnew1 as usize] = triangle_t::make([v1, v, v4], [i_t1, i_t2, n4]);
        self.triangles[i_tnew2 as usize] = triangle_t::make([v3, v, v2], [i_t2, i_t1, n2]);
        // add new vertex
        self.add_adjacent_triangles4(v, i_t1, i_tnew2, i_t2, i_tnew1);
        // adjust neighboring triangles and vertices
        self.change_neighbour(n4, i_t1, i_tnew1)?;
        self.change_neighbour(n2, i_t2, i_tnew2)?;
        self.add_adjacent_triangle(v1, i_tnew1);
        self.add_adjacent_triangle(v3, i_tnew2);
        self.remove_adjacent_triangle(v2, i_t2);
        self.add_adjacent_triangle(v2, i_tnew2);
        self.remove_adjacent_triangle(v4, i_t1);
        self.add_adjacent_triangle(v4, i_tnew1);
        Ok(vec![i_t1, i_tnew2, i_t2, i_tnew1])
    }

    /// triangulate.h 1887-1935, `do_edgeflip(iT, iTopo)`
    pub fn do_edgeflip(&mut self, i_t: u32, i_topo: u32) -> Result<(), &'static str> {
        let t = self.triangles[i_t as usize];
        let t_opo = self.triangles[i_topo as usize];
        let tri_ns = t.neighbors;
        let tri_opo_ns = t_opo.neighbors;
        let tri_vs = t.vertices;
        let tri_opo_vs = t_opo.vertices;
        // find vertices and neighbors
        let mut i = get_opposite_vertex_index(&t, i_topo)?;
        let v1 = tri_vs[i as usize];
        let v2 = tri_vs[ccw(i) as usize];
        let n1 = tri_ns[i as usize];
        let n3 = tri_ns[cw(i) as usize];
        i = get_opposite_vertex_index(&t_opo, i_t)?;
        let v3 = tri_opo_vs[i as usize];
        let v4 = tri_opo_vs[ccw(i) as usize];
        let n4 = tri_opo_ns[i as usize];
        let n2 = tri_opo_ns[cw(i) as usize];
        // change vertices and neighbors
        self.triangles[i_t as usize] = triangle_t::make([v4, v1, v3], [n3, i_topo, n4]);
        self.triangles[i_topo as usize] = triangle_t::make([v2, v3, v1], [n2, i_t, n1]);
        // adjust neighboring triangles and vertices
        self.change_neighbour(n1, i_t, i_topo)?;
        self.change_neighbour(n4, i_topo, i_t)?;
        // only adjust adjacent triangles if triangulation is not finalized:
        // can happen when called from outside on an already finalized triangulation
        if !self.is_finalized() {
            self.add_adjacent_triangle(v1, i_topo);
            self.add_adjacent_triangle(v3, i_t);
            self.remove_adjacent_triangle(v2, i_t);
            self.remove_adjacent_triangle(v4, i_topo);
        }
        Ok(())
    }

    /// triangulate.h 1937-1950, `change_neighbour(iT, oldNeighbor, newNeighbor)`
    pub fn change_neighbour(&mut self, i_t: u32, old_neighbor: u32, new_neighbor: u32) -> Result<(), &'static str> {
        if i_t == NULL_NEIGHBOUR {
            return Ok(());
        }
        let t = &mut self.triangles[i_t as usize];
        let k = get_neighbour_index(t, old_neighbor)?;
        t.neighbors[k as usize] = new_neighbor;
        Ok(())
    }

    /// triangulate.h 1952-1958, `add_adjacent_triangle(iVertex, iTriangle)`
    pub fn add_adjacent_triangle(&mut self, i_vertex: u32, i_triangle: u32) {
        self.vert_tris[i_vertex as usize].push(i_triangle);
    }

    /// triangulate.h 1960-1974, `add_adjacent_triangles(iVertex, iT1, iT2, iT3)`
    pub fn add_adjacent_triangles3(&mut self, i_vertex: u32, i_t1: u32, i_t2: u32, i_t3: u32) {
        let v_tris = &mut self.vert_tris[i_vertex as usize];
        v_tris.push(i_t1);
        v_tris.push(i_t2);
        v_tris.push(i_t3);
    }

    /// triangulate.h 1976-1992, `add_adjacent_triangles(iVertex, iT1, iT2, iT3, iT4)`
    pub fn add_adjacent_triangles4(&mut self, i_vertex: u32, i_t1: u32, i_t2: u32, i_t3: u32, i_t4: u32) {
        let v_tris = &mut self.vert_tris[i_vertex as usize];
        v_tris.push(i_t1);
        v_tris.push(i_t2);
        v_tris.push(i_t3);
        v_tris.push(i_t4);
    }

    /// triangulate.h 1994-2001, `remove_adjacent_triangle(iVertex, iTriangle)` (the C++ erases
    /// `find`'s result; the triangle is always in the list here)
    pub fn remove_adjacent_triangle(&mut self, i_vertex: u32, i_triangle: u32) {
        let tris = &mut self.vert_tris[i_vertex as usize];
        if let Some(p) = tris.iter().position(|x| *x == i_triangle) {
            tris.remove(p);
        }
    }


    /// triangulate.h 969-993, `insert_edges(first, last, getStart, getEnd)`: each edge shifted past
    /// the super-triangle's vertices, then the dummy triangles erased
    pub fn insert_edges(&mut self, edges: &[edge_t]) -> Result<(), &'static str> {
        if self.is_finalized() {
            return Err("triangulator_t was finalized with 'erase...' method. Inserting new edges is not possible");
        }
        for e in edges {
            // +3 to account for super-triangle vertices
            let edge = edge_t::new(e.v1() + self.m_n_target_verts as u32, e.v2() + self.m_n_target_verts as u32);
            self.insert_edge(edge, edge)?;
        }
        self.erase_dummies();
        Ok(())
    }

    /// triangulate.h 756-762, `fixEdge(edge)`: a repeated edge counts one more overlap
    pub fn fix_edge(&mut self, edge: &edge_t) {
        if !self.fixed_edges.insert(edge, ()) {
            *self.overlap_count.entry(edge) += 1; // if edge is already fixed increment the counter
        }
    }

    /// triangulate.h 771-777, `fixEdge(edge, originalEdge)`
    pub fn fix_edge_original(&mut self, edge: &edge_t, original_edge: &edge_t) {
        self.fix_edge(edge);
        if edge != original_edge {
            let v = self.piece_to_originals.entry(edge);
            if !v.contains(original_edge) {
                v.push(*original_edge);
            }
        }
    }

    /// triangulate.h 785-798 (inline), `make_dummies(iT)`
    pub fn make_dummies(&mut self, i_t: u32) -> Result<(), &'static str> {
        let t = self.triangles[i_t as usize];
        for i_v in t.vertices.iter() {
            self.remove_adjacent_triangle(*i_v, i_t);
        }
        for i_tn in t.neighbors.iter() {
            self.change_neighbour(*i_tn, i_t, NULL_NEIGHBOUR)?;
        }
        self.m_dummy_tris.push(i_t);
        Ok(())
    }

    /// triangulate.h 804-834 (inline), `erase_dummies()`: the dummy triangles removed and every
    /// index remapped (`triIndMap[x]` of an index not in the map inserts and gives 0, as
    /// `std::unordered_map::operator[]` does)
    pub fn erase_dummies(&mut self) {
        if self.m_dummy_tris.is_empty() {
            return;
        }
        let dummy_set: HashSet<u32> = self.m_dummy_tris.iter().copied().collect();
        let mut tri_ind_map: HashMap<u32, u32> = HashMap::new();
        tri_ind_map.insert(NULL_NEIGHBOUR, NULL_NEIGHBOUR);
        let mut i_tnew = 0u32;
        for i_t in 0..self.triangles.len() as u32 {
            if dummy_set.contains(&i_t) {
                continue;
            }
            tri_ind_map.insert(i_t, i_tnew);
            self.triangles[i_tnew as usize] = self.triangles[i_t as usize];
            i_tnew += 1;
        }
        let new_len = self.triangles.len() - dummy_set.len();
        self.triangles.truncate(new_len);
        for v_tris in self.vert_tris.iter_mut() {
            for i_t in v_tris.iter_mut() {
                *i_t = *tri_ind_map.entry(*i_t).or_insert(0);
            }
        }
        for t in self.triangles.iter_mut() {
            for i_n in t.neighbors.iter_mut() {
                *i_n = *tri_ind_map.entry(*i_n).or_insert(0);
            }
        }
        self.m_dummy_tris = Vec::new();
    }

    /// triangulate.h 276-327 (inline), `get_intersected_triangle(iA, candidates, a, b, tolerance)`:
    /// the first triangle at `iA` that the edge a-b leaves through, or (null, iP, iP) for a vertex
    /// on the edge
    pub fn get_intersected_triangle(&self, i_a: u32, candidates: &[u32], a: &Vec2, b: &Vec2, orientation_tolerance: f64) -> Result<(u32, u32, u32), &'static str> {
        for it in candidates.iter() {
            let i_t = *it;
            let t = self.triangles[i_t as usize];
            let i = get_vertex_index(&t, i_a)?;
            let i_p2 = t.vertices[ccw(i) as usize];
            let orient_p2 = crate::shewchuk::orient2d(&self.vertices[i_p2 as usize], a, b);
            let loc_p2 = classify_orientation(orient_p2, 0.0);
            if loc_p2 == point_to_line_location_t::RIGHT_SIDE {
                let i_p1 = t.vertices[cw(i) as usize];
                let orient_p1 = crate::shewchuk::orient2d(&self.vertices[i_p1 as usize], a, b);
                let loc_p1 = classify_orientation(orient_p1, 0.0);
                if loc_p1 == point_to_line_location_t::COLLINEAR {
                    return Ok((NULL_NEIGHBOUR, i_p1, i_p1));
                }
                if loc_p1 == point_to_line_location_t::LEFT_SIDE {
                    if orientation_tolerance != 0.0 {
                        let (closest_orient, i_closest_p) = if orient_p1.abs() <= orient_p2.abs() { (orient_p1, i_p1) } else { (orient_p2, i_p2) };
                        if classify_orientation(closest_orient, orientation_tolerance) == point_to_line_location_t::COLLINEAR {
                            return Ok((NULL_NEIGHBOUR, i_closest_p, i_closest_p));
                        }
                    }
                    return Ok((i_t, i_p1, i_p2));
                }
            }
        }
        Err("Could not find vertex triangle intersected by edge. Note: can be caused by duplicate points.")
    }

    /// triangulate.h 1341-1456, `insert_edge(edge, originalEdge)`
    pub fn insert_edge(&mut self, edge: edge_t, original_edge: edge_t) -> Result<(), &'static str> {
        let i_a = edge.v1();
        let mut i_b = edge.v2();
        if i_a == i_b {
            // edge connects a vertex to itself
            return Ok(());
        }
        let a = self.vertices[i_a as usize];
        let b = self.vertices[i_b as usize];
        if check_vertices_share_edge(&self.vert_tris[i_a as usize], &self.vert_tris[i_b as usize]) {
            self.fix_edge_original(&edge, &original_edge);
            return Ok(());
        }
        let distance_tolerance = if self.m_min_dist_to_constraint_edge == 0.0 { 0.0 } else { self.m_min_dist_to_constraint_edge * distance(&a, &b) };

        let a_tris = self.vert_tris[i_a as usize].clone();
        let (mut i_t, mut i_vleft, mut i_vright) = self.get_intersected_triangle(i_a, &a_tris, &a, &b, distance_tolerance)?;
        // if one of the triangle vertices is on the edge, move edge start
        if i_t == NULL_NEIGHBOUR {
            let edge_part = edge_t::new(i_a, i_vleft);
            self.fix_edge_original(&edge_part, &original_edge);
            return self.insert_edge(edge_t::new(i_vleft, i_b), original_edge);
        }
        let mut intersected: Vec<u32> = vec![i_t];
        let mut pts_left: Vec<u32> = vec![i_vleft];
        let mut pts_right: Vec<u32> = vec![i_vright];
        let mut i_v = i_a;
        let mut t = self.triangles[i_t as usize];
        while !t.vertices.contains(&i_b) {
            let i_topo = get_opposite_triangle_index(&t, i_v)?;
            let t_opo = self.triangles[i_topo as usize];
            let i_vopo = get_opposed_vertex_index(&t_opo, i_t)?;
            let v_opo = self.vertices[i_vopo as usize];
            // RESOLVE intersection between two constraint edges if needed
            if self.m_intersecting_edges_strategy == action_on_intersecting_constraint_edges_t::RESOLVE && self.fixed_edges.count(&edge_t::new(i_vleft, i_vright)) != 0 {
                let (i_new_vert, _) = self.split_fixed_edge(i_a, i_b, i_vleft, i_vright, i_t, i_topo)?;
                self.insert_edge(edge_t::new(i_a, i_new_vert), original_edge)?;
                self.insert_edge(edge_t::new(i_new_vert, i_b), original_edge)?;
                return Ok(());
            }
            intersected.push(i_topo);
            i_t = i_topo;
            t = self.triangles[i_t as usize];
            let loc = locate_point_wrt_line(&v_opo, &a, &b, distance_tolerance);
            if loc == point_to_line_location_t::LEFT_SIDE {
                pts_left.push(i_vopo);
                i_v = i_vleft;
                i_vleft = i_vopo;
            } else if loc == point_to_line_location_t::RIGHT_SIDE {
                pts_right.push(i_vopo);
                i_v = i_vright;
                i_vright = i_vopo;
            } else {
                // encountered point on the edge
                i_b = i_vopo;
            }
        }
        // Remove intersected triangles
        for it in intersected.iter() {
            self.make_dummies(*it)?;
        }
        // Triangulate pseudo-polygons on both sides
        let i_tleft = self.triangulate_pseudo_polygon(i_a, i_b, &pts_left)?;
        pts_right.reverse();
        let i_tright = self.triangulate_pseudo_polygon(i_b, i_a, &pts_right)?;
        self.change_neighbour(i_tleft, NULL_NEIGHBOUR, i_tright)?;
        self.change_neighbour(i_tright, NULL_NEIGHBOUR, i_tleft)?;

        if i_b != edge.v2() {
            // encountered point on the edge: fix edge part
            let edge_part = edge_t::new(i_a, i_b);
            self.fix_edge_original(&edge_part, &original_edge);
            self.insert_edge(edge_t::new(i_b, edge.v2()), original_edge)
        } else {
            self.fix_edge_original(&edge, &original_edge);
            Ok(())
        }
    }

    /// triangulate.h 2003-2047, `triangulate_pseudo_polygon(ia, ib, pointsFirst, pointsLast)`
    pub fn triangulate_pseudo_polygon(&mut self, ia: u32, ib: u32, points: &[u32]) -> Result<u32, &'static str> {
        if points.is_empty() {
            return Ok(self.pseudo_polygon_outer_triangle(ia, ib));
        }
        let ic = self.find_delaunay_point(ia, ib, points);
        let mut new_last = 0usize;
        while points[new_last] != ic {
            new_last += 1;
        }
        let new_first = new_last + 1;
        let i_t2 = self.triangulate_pseudo_polygon(ic, ib, &points[new_first..])?;
        let i_t1 = self.triangulate_pseudo_polygon(ia, ic, &points[..new_last])?;
        let t = triangle_t { vertices: [ia, ib, ic], neighbors: [NULL_NEIGHBOUR, i_t2, i_t1] };
        let i_t = self.add_triangle_with(t);

        // adjust neighbors' neighbors
        if i_t1 != NULL_NEIGHBOUR {
            if new_last == 0 {
                self.change_neighbour_edge(i_t1, ia, ic, i_t)?;
            } else {
                self.triangles[i_t1 as usize].neighbors[0] = i_t;
            }
        }
        if i_t2 != NULL_NEIGHBOUR {
            if new_first == points.len() {
                self.change_neighbour_edge(i_t2, ic, ib, i_t)?;
            } else {
                self.triangles[i_t2 as usize].neighbors[0] = i_t;
            }
        }
        // adjust vertices' adjacent triangles
        self.add_adjacent_triangle(ia, i_t);
        self.add_adjacent_triangle(ib, i_t);
        self.add_adjacent_triangle(ic, i_t);
        Ok(i_t)
    }

    /// triangulate.h 2049-2079, `find_delaunay_point(ia, ib, pointsFirst, pointsLast)`: the last
    /// point inside the circle through a, b and the current choice
    pub fn find_delaunay_point(&self, ia: u32, ib: u32, points: &[u32]) -> u32 {
        let a = &self.vertices[ia as usize];
        let b = &self.vertices[ib as usize];
        let mut ic = points[0];
        let mut c = self.vertices[ic as usize];
        for it in points[1..].iter() {
            let v = self.vertices[*it as usize];
            if !check_is_in_circumcircle(&v, a, b, &c) {
                continue;
            }
            ic = *it;
            c = self.vertices[ic as usize];
        }
        ic
    }

    /// triangulate.h 2081-2101, `pseudo_polygon_outer_triangle(ia, ib)`: a triangle at both vertices
    pub fn pseudo_polygon_outer_triangle(&self, ia: u32, ib: u32) -> u32 {
        let a_tris = &self.vert_tris[ia as usize];
        let b_tris = &self.vert_tris[ib as usize];
        for it in a_tris.iter() {
            if b_tris.contains(it) {
                return *it;
            }
        }
        NULL_NEIGHBOUR
    }


    /// triangulate.h 1093-1108, `eraseSuperTriangle()`: every triangle at a super-triangle vertex
    pub fn erase_super_triangle(&mut self) {
        if self.m_super_geom_type != super_geometry_type_t::SUPER_TRIANGLE {
            return;
        }
        let mut to_erase: HashSet<u32> = HashSet::new();
        for (i_t, t) in self.triangles.iter().enumerate() {
            if t.vertices[0] < 3 || t.vertices[1] < 3 || t.vertices[2] < 3 {
                to_erase.insert(i_t as u32);
            }
        }
        self.finalise_triangulation(&to_erase);
    }

    /// triangulate.h 1110-1117, `erase_outer_triangles()`: everything reachable from the first
    /// triangle of super-triangle vertex 0 without crossing a fixed edge
    pub fn erase_outer_triangles(&mut self) {
        let seed = vec![self.vert_tris[0][0]];
        let to_erase = self.grow_to_boundary(seed);
        self.finalise_triangulation(&to_erase);
    }

    /// triangulate.h 1240-1260, `grow_to_boundary(seeds)`
    pub fn grow_to_boundary(&self, mut seeds: Vec<u32>) -> HashSet<u32> {
        let mut traversed: HashSet<u32> = HashSet::new();
        while let Some(i_t) = seeds.pop() {
            traversed.insert(i_t);
            let t = &self.triangles[i_t as usize];
            for i in 0..3u32 {
                let op_edge = edge_t::new(t.vertices[ccw(i) as usize], t.vertices[cw(i) as usize]);
                if self.fixed_edges.count(&op_edge) != 0 {
                    continue;
                }
                let i_n = t.neighbors[get_opposite_neighbour_from_vertex(i).expect("i < 3") as usize];
                if i_n != NULL_NEIGHBOUR && !traversed.contains(&i_n) {
                    seeds.push(i_n);
                }
            }
        }
        traversed
    }

    /// triangulate.h 1136-1139, `remap_no_supertriangle(e)`
    pub fn remap_no_supertriangle(e: &edge_t) -> edge_t {
        edge_t::new(e.v1().wrapping_sub(3), e.v2().wrapping_sub(3))
    }

    /// triangulate.h 1141-1171, `remove_triangles(removedTriangles)`: the triangles compacted, the
    /// neighbours remapped (a removed one becomes null), the vertex lists dropped (finalised)
    pub fn remove_triangles(&mut self, removed_triangles: &HashSet<u32>) {
        if removed_triangles.is_empty() {
            return;
        }
        let mut tri_ind_map: HashMap<u32, u32> = HashMap::new();
        let mut i_tnew = 0u32;
        for i_t in 0..self.triangles.len() as u32 {
            if removed_triangles.contains(&i_t) {
                continue;
            }
            tri_ind_map.insert(i_t, i_tnew);
            self.triangles[i_tnew as usize] = self.triangles[i_t as usize];
            i_tnew += 1;
        }
        let new_len = self.triangles.len() - removed_triangles.len();
        self.triangles.truncate(new_len);
        self.vert_tris = Vec::new();
        for t in self.triangles.iter_mut() {
            for n in t.neighbors.iter_mut() {
                if removed_triangles.contains(n) {
                    *n = NULL_NEIGHBOUR;
                } else if *n != NULL_NEIGHBOUR {
                    *n = *tri_ind_map.entry(*n).or_insert(0);
                }
            }
        }
    }

    /// triangulate.h 1173-1227, `finalise_triangulation(removedTriangles)`: the dummies erased, the
    /// super-triangle's vertices dropped and every edge and vertex index shifted down by three
    pub fn finalise_triangulation(&mut self, removed_triangles: &HashSet<u32>) {
        self.erase_dummies();
        // remove super-triangle
        if self.m_super_geom_type == super_geometry_type_t::SUPER_TRIANGLE {
            self.vertices.drain(0..3);
            if removed_triangles.is_empty() {
                self.vert_tris.drain(0..3);
            }
            // fixed edges: a new set filled in the old one's order, then copy-assigned
            let mut updated_fixed_edges = libcxx_hash_table::<edge_t, ()>::new(hash_edge_usize);
            for e in self.fixed_edges.keys() {
                updated_fixed_edges.insert(&Self::remap_no_supertriangle(&e), ());
            }
            self.fixed_edges.assign_from(&updated_fixed_edges);
            // overlap count
            let mut updated_overlap_count = libcxx_hash_table::<edge_t, u16>::new(hash_edge_usize);
            for (k, v) in self.overlap_count.items() {
                updated_overlap_count.insert(&Self::remap_no_supertriangle(&k), v);
            }
            self.overlap_count.assign_from(&updated_overlap_count);
            // split edges mapping
            let mut updated_piece_to_originals = libcxx_hash_table::<edge_t, Vec<edge_t>>::new(hash_edge_usize);
            for (k, v) in self.piece_to_originals.items() {
                let ee: Vec<edge_t> = v.iter().map(Self::remap_no_supertriangle).collect();
                updated_piece_to_originals.insert(&Self::remap_no_supertriangle(&k), ee);
            }
            self.piece_to_originals.assign_from(&updated_piece_to_originals);
        }
        // remove other triangles
        self.remove_triangles(removed_triangles);
        // adjust triangle vertices: account for removed super-triangle
        if self.m_super_geom_type == super_geometry_type_t::SUPER_TRIANGLE {
            for t in self.triangles.iter_mut() {
                for v in t.vertices.iter_mut() {
                    *v = v.wrapping_sub(3);
                }
            }
        }
    }


    /// the implicit copy constructor: the vectors copied, the unordered containers by their copy
    /// constructors (`libcxx_hash_table::copy_construct`), whose order can differ from the source's
    pub fn copy_construct(&self) -> Self {
        let mut t = self.clone();
        t.fixed_edges = libcxx_hash_table::copy_construct(&self.fixed_edges);
        t.overlap_count = libcxx_hash_table::copy_construct(&self.overlap_count);
        t.piece_to_originals = libcxx_hash_table::copy_construct(&self.piece_to_originals);
        t
    }


    /// triangulate.h 1119-1133, `erase_outer_triangles_and_holes()`: every triangle of even depth
    pub fn erase_outer_triangles_and_holes(&mut self) {
        let tri_depths = self.calculate_triangle_depths();
        let mut to_erase: HashSet<u32> = HashSet::new();
        for (i_t, d) in tri_depths.iter().enumerate() {
            if d % 2 == 0 {
                to_erase.insert(i_t as u32);
            }
        }
        self.finalise_triangulation(&to_erase);
    }

    /// triangulate.h 611-640 (inline), `calculate_triangle_depths()`: layers peeled from the first
    /// triangle of super-triangle vertex 0; the next layer's seeds are taken in the iteration order
    /// of libc++'s `std::unordered_set<std::uint32_t>` that collects them (the outer
    /// `std::unordered_map` is only looked up)
    pub fn calculate_triangle_depths(&self) -> Vec<u16> {
        let mut tri_depths: Vec<u16> = vec![u16::MAX; self.triangles.len()];
        let mut seeds: Vec<u32> = vec![self.vert_tris[0][0]];
        let mut layer_depth: u16 = 0;
        let mut deepest_seed_depth: u16 = 0;
        let mut seeds_by_depth: HashMap<u16, libcxx_hash_table<u32, ()>> = HashMap::new();
        loop {
            let new_seeds = self.peel_layer(seeds, layer_depth, &mut tri_depths);
            seeds_by_depth.remove(&layer_depth);
            for (k, v) in new_seeds.items() {
                deepest_seed_depth = deepest_seed_depth.max(v);
                seeds_by_depth.entry(v).or_insert_with(|| libcxx_hash_table::new(hash_u32)).insert(&k, ());
            }
            let next_layer_seeds = seeds_by_depth.entry(layer_depth.wrapping_add(1)).or_insert_with(|| libcxx_hash_table::new(hash_u32));
            // std::stack(std::deque(begin, end)): the last element on top
            seeds = next_layer_seeds.keys();
            layer_depth = layer_depth.wrapping_add(1);
            if !(!seeds.is_empty() || deepest_seed_depth > layer_depth) {
                break;
            }
        }
        tri_depths
    }

    /// triangulate.h 842-875 (inline), `peel_layer(seeds, layerDepth, triDepths)`: the flood fill of
    /// one layer; triangles across a fixed edge are returned with their depth (one more, plus the
    /// edge's overlap count), the last assignment winning
    pub fn peel_layer(&self, mut seeds: Vec<u32>, layer_depth: u16, tri_depths: &mut [u16]) -> libcxx_hash_table<u32, u16> {
        let mut behind_boundary = libcxx_hash_table::<u32, u16>::new(hash_u32);
        while let Some(i_t) = seeds.pop() {
            tri_depths[i_t as usize] = layer_depth;
            behind_boundary.erase(&i_t);
            let t = &self.triangles[i_t as usize];
            for i in 0..3u32 {
                let op_edge = edge_t::new(t.vertices[ccw(i) as usize], t.vertices[cw(i) as usize]);
                let i_n = t.neighbors[get_opposite_neighbour_from_vertex(i).expect("i < 3") as usize];
                if i_n == NULL_NEIGHBOUR || tri_depths[i_n as usize] <= layer_depth {
                    continue;
                }
                if self.fixed_edges.count(&op_edge) != 0 {
                    let tri_depth = match self.overlap_count.get(&op_edge) {
                        None => layer_depth.wrapping_add(1),
                        Some(c) => layer_depth.wrapping_add(*c).wrapping_add(1),
                    };
                    *behind_boundary.entry(&i_n) = tri_depth;
                    continue;
                }
                seeds.push(i_n);
            }
        }
        behind_boundary
    }


    /// triangulate.h 750-754, `fixEdge(edge, overlaps)`: the overlap counter overridden
    pub fn fix_edge_overlaps(&mut self, edge: &edge_t, overlaps: u16) {
        self.fixed_edges.insert(edge, ());
        *self.overlap_count.entry(edge) = overlaps; // override overlap counter
    }

    /// The RESOLVE arm shared by `insert_edge` (triangulate.h 1383-1424) and `conform_to_edge`
    /// (1501-1532): the fixed edge (iVleft, iVright) split at its crossing with a-b; returns the
    /// new vertex and the split edge's overlap count (the block's local `overlaps`)
    fn split_fixed_edge(&mut self, i_a: u32, i_b: u32, i_vleft: u32, i_vright: u32, i_t: u32, i_topo: u32) -> Result<(u32, u16), &'static str> {
        let i_new_vert = self.vertices.len() as u32;
        // split constraint edge that already exists in triangulation
        let split_edge = edge_t::new(i_vleft, i_vright);
        let half1 = edge_t::new(i_vleft, i_new_vert);
        let half2 = edge_t::new(i_new_vert, i_vright);
        let overlaps = *self.overlap_count.entry(&split_edge);
        // remove the edge that will be split
        self.fixed_edges.erase(&split_edge);
        self.overlap_count.erase(&split_edge);
        // add split edge's halves
        self.fix_edge_overlaps(&half1, overlaps);
        self.fix_edge_overlaps(&half2, overlaps);
        // maintain piece-to-original mapping
        let mut new_originals: Vec<edge_t> = vec![split_edge];
        if let Some(v) = self.piece_to_originals.get(&split_edge).cloned() {
            // edge being split was split before: pass-through originals
            new_originals = v;
            self.piece_to_originals.erase(&split_edge);
        }
        for h in [half1, half2] {
            let to = self.piece_to_originals.entry(&h);
            for e in new_originals.iter() {
                if !to.contains(e) {
                    to.push(*e);
                }
            }
        }
        // add a new point at the intersection of two constraint edges
        let new_v = get_intersection_point_coords(&self.vertices[i_a as usize], &self.vertices[i_b as usize], &self.vertices[i_vleft as usize], &self.vertices[i_vright as usize]);
        self.create_vertex(new_v, Vec::new());
        let mut tri_stack = self.insert_point_on_edge(i_new_vert, i_t, i_topo)?;
        self.enforce_delaunay_property_using_edge_flips(&new_v, i_new_vert, &mut tri_stack)?;
        Ok((i_new_vert, overlaps))
    }

    /// triangulate.h 999-1019, `conform_to_edges(first, last, getStart, getEnd)`
    pub fn conform_to_edges(&mut self, edges: &[edge_t]) -> Result<(), &'static str> {
        if self.is_finalized() {
            return Err("triangulator_t was finalized with 'erase...' method. Conforming to new edges is not possible");
        }
        for e0 in edges {
            // +3 to account for super-triangle vertices
            let e = edge_t::new(e0.v1() + self.m_n_target_verts as u32, e0.v2() + self.m_n_target_verts as u32);
            self.conform_to_edge(e, vec![e], 0)?;
        }
        self.erase_dummies();
        Ok(())
    }

    /// triangulate.h 1637-1691, `insert_vertex_and_flip_fixed_edges(iVert)`: inserts the vertex
    /// with flips allowed across fixed edges; returns the fixed edges flipped away
    pub fn insert_vertex_and_flip_fixed_edges(&mut self, i_vert: u32) -> Result<Vec<edge_t>, &'static str> {
        let mut flipped_fixed_edges: Vec<edge_t> = Vec::new();
        let v = self.vertices[i_vert as usize];
        let tris_at = self.walking_search_triangle_at(&v)?;
        let mut tri_stack = if tris_at[1] == NULL_NEIGHBOUR {
            self.insert_point_in_triangle(i_vert, tris_at[0])?
        } else {
            self.insert_point_on_edge(i_vert, tris_at[0], tris_at[1])?
        };
        while let Some(i_t) = tri_stack.pop() {
            let t = self.triangles[i_t as usize];
            let i_topo = get_opposite_triangle_index(&t, i_vert)?;
            if i_topo == NULL_NEIGHBOUR {
                continue;
            }
            let t_opo = self.triangles[i_topo as usize];
            let i = get_opposite_vertex_index(&t_opo, i_t)?;
            let i_v2 = t_opo.vertices[i as usize];
            let i_v1 = t_opo.vertices[cw(i) as usize];
            let i_v3 = t_opo.vertices[ccw(i) as usize];
            if self.check_is_edgeflip_needed(&v, i_vert, i_v1, i_v2, i_v3) {
                // if flipped edge is fixed, remember it
                let flipped_edge = edge_t::new(i_v1, i_v3);
                if self.fixed_edges.count(&flipped_edge) != 0 {
                    flipped_fixed_edges.push(flipped_edge);
                }
                self.do_edgeflip(i_t, i_topo)?;
                tri_stack.push(i_t);
                tri_stack.push(i_topo);
            }
        }
        let vs = std::mem::take(&mut self.vertices);
        self.m_near_pt_locator.add_point(i_vert, &vs);
        self.vertices = vs;
        Ok(flipped_fixed_edges)
    }

    /// triangulate.h 1461-1597, `conform_to_edge(edge, originalEdges, overlaps)`: midpoints added
    /// recursively until the edge is made of triangulation edges
    pub fn conform_to_edge(&mut self, edge: edge_t, original_edges: Vec<edge_t>, overlaps: u16) -> Result<(), &'static str> {
        let i_a = edge.v1();
        let mut i_b = edge.v2();
        if i_a == i_b {
            // edge connects a vertex to itself
            return Ok(());
        }
        let a = self.vertices[i_a as usize];
        let b = self.vertices[i_b as usize];
        let insert_unique_all = |to: &mut Vec<edge_t>, from: &[edge_t]| {
            for e in from {
                if !to.contains(e) {
                    to.push(*e);
                }
            }
        };
        if check_vertices_share_edge(&self.vert_tris[i_a as usize], &self.vert_tris[i_b as usize]) {
            if overlaps > 0 {
                self.fix_edge_overlaps(&edge, overlaps);
            } else {
                self.fix_edge(&edge);
            }
            // avoid marking edge as a part of itself
            if !original_edges.is_empty() && edge != original_edges[0] {
                insert_unique_all(self.piece_to_originals.entry(&edge), &original_edges);
            }
            return Ok(());
        }
        let distance_tolerance = if self.m_min_dist_to_constraint_edge == 0.0 { 0.0 } else { self.m_min_dist_to_constraint_edge * distance(&a, &b) };
        let a_tris = self.vert_tris[i_a as usize].clone();
        let (mut i_t, mut i_vleft, mut i_vright) = self.get_intersected_triangle(i_a, &a_tris, &a, &b, distance_tolerance)?;
        // if one of the triangle vertices is on the edge, move edge start
        if i_t == NULL_NEIGHBOUR {
            let edge_part = edge_t::new(i_a, i_vleft);
            if overlaps > 0 {
                self.fix_edge_overlaps(&edge_part, overlaps);
            } else {
                self.fix_edge(&edge_part);
            }
            insert_unique_all(self.piece_to_originals.entry(&edge_part), &original_edges);
            return self.conform_to_edge(edge_t::new(i_vleft, i_b), original_edges, overlaps);
        }
        let mut i_v = i_a;
        let mut t = self.triangles[i_t as usize];
        while !t.vertices.contains(&i_b) {
            let i_topo = get_opposite_triangle_index(&t, i_v)?;
            let t_opo = self.triangles[i_topo as usize];
            let i_vopo = get_opposed_vertex_index(&t_opo, i_t)?;
            let v_opo = self.vertices[i_vopo as usize];
            if self.m_intersecting_edges_strategy == action_on_intersecting_constraint_edges_t::RESOLVE && self.fixed_edges.count(&edge_t::new(i_vleft, i_vright)) != 0 {
                // the block's own `overlaps` (the split edge's count, triangulate.h 1507) shadows the
                // parameter and is what the two calls pass (1529-1530)
                let (i_new_vert, split_overlaps) = self.split_fixed_edge(i_a, i_b, i_vleft, i_vright, i_t, i_topo)?;
                self.conform_to_edge(edge_t::new(i_a, i_new_vert), original_edges.clone(), split_overlaps)?;
                self.conform_to_edge(edge_t::new(i_new_vert, i_b), original_edges, split_overlaps)?;
                return Ok(());
            }
            i_t = i_topo;
            t = self.triangles[i_t as usize];
            let loc = locate_point_wrt_line(&v_opo, &a, &b, distance_tolerance);
            if loc == point_to_line_location_t::LEFT_SIDE {
                i_v = i_vleft;
                i_vleft = i_vopo;
            } else if loc == point_to_line_location_t::RIGHT_SIDE {
                i_v = i_vright;
                i_vright = i_vopo;
            } else {
                // encountered point on the edge
                i_b = i_vopo;
            }
        }
        // add mid-point to triangulation
        let i_mid = self.vertices.len() as u32;
        let start = self.vertices[i_a as usize];
        let end = self.vertices[i_b as usize];
        self.create_vertex([(start[0] + end[0]) / 2.0, (start[1] + end[1]) / 2.0], Vec::new());
        let flipped_fixed_edges = self.insert_vertex_and_flip_fixed_edges(i_mid)?;

        self.conform_to_edge(edge_t::new(i_a, i_mid), original_edges.clone(), overlaps)?;
        self.conform_to_edge(edge_t::new(i_mid, i_b), original_edges.clone(), overlaps)?;
        // re-introduce fixed edges that were flipped and make sure overlap count is preserved
        for it in flipped_fixed_edges.iter() {
            self.fixed_edges.erase(it);
            let mut prev_overlaps: u16 = 0;
            if let Some(o) = self.overlap_count.get(it).copied() {
                prev_overlaps = o;
                self.overlap_count.erase(it);
            }
            // override overlapping boundaries count when re-inserting an edge
            let mut prev_originals: Vec<edge_t> = vec![*it];
            if let Some(v) = self.piece_to_originals.get(it) {
                prev_originals = v.clone();
            }
            self.conform_to_edge(*it, prev_originals, prev_overlaps)?;
        }
        if i_b != edge.v2() {
            self.conform_to_edge(edge_t::new(i_b, edge.v2()), original_edges, overlaps)?;
        }
        Ok(())
    }


    /// triangulate.h 1229-1235, `initialise_with_custom_supergeometry()`: the caller's vertices and
    /// triangles (and vertex lists) are the super-geometry
    pub fn initialise_with_custom_supergeometry(&mut self) {
        let vs = self.vertices.clone();
        self.m_near_pt_locator.initialize(&vs);
        self.m_n_target_verts = self.vertices.len();
        self.m_super_geom_type = super_geometry_type_t::CUSTOM;
    }

    /// m_nTargetVerts, for tests
    pub fn n_target_verts(&self) -> usize {
        self.m_n_target_verts
    }
}
