//! mcut's include/mcut/internal/cdt/utils.h: the CDT's types (edges, triangles, locations, the box)
//! and its small predicates and index helpers, for `T = double`.

use crate::math::{max_f64, min_f64, Vec2};
use crate::shewchuk;

/// utils.h 26-29, `get_x_coord_vec2d(v)`
pub fn get_x_coord_vec2d(v: &Vec2) -> f64 {
    v[0]
}

/// utils.h 33-36, `get_y_coord_vec2d(v)`
pub fn get_y_coord_vec2d(v: &Vec2) -> f64 {
    v[1]
}

/// utils.h 40-43, `operator==(vec2, vec2)`: exact equality
pub fn vec2_eq(lhs: &Vec2, rhs: &Vec2) -> bool {
    lhs[0] == rhs[0] && lhs[1] == rhs[1]
}

/// utils.h 46, `null_neighbour`
pub const NULL_NEIGHBOUR: u32 = u32::MAX;
/// utils.h 48, `null_vertex`
pub const NULL_VERTEX: u32 = u32::MAX;

/// utils.h 51-69, `box2d_t<double>`
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct box2d_t {
    /// min box corner
    pub min: Vec2,
    /// max box corner
    pub max: Vec2,
}

impl box2d_t {
    /// utils.h 57-60, `expand_with_point(p)`
    pub fn expand_with_point(&mut self, p: &Vec2) {
        self.expand_with_point_xy(p[0], p[1]);
    }
    /// utils.h 62-68, `expand_with_point(x, y)`: `std::min(x, min.x())` etc.
    pub fn expand_with_point_xy(&mut self, x: f64, y: f64) {
        self.min[0] = min_f64(x, self.min[0]);
        self.max[0] = max_f64(x, self.max[0]);
        self.min[1] = min_f64(y, self.min[1]);
        self.max[1] = max_f64(y, self.max[1]);
    }
}

/// utils.h 72-90 and 211-216, `expand_with_points(vertices)`: from `{{max, max}, {-max, -max}}`
pub fn expand_with_points(vertices: &[Vec2]) -> box2d_t {
    let max = f64::MAX;
    let mut b = box2d_t { min: [max, max], max: [-max, -max] };
    for v in vertices {
        b.expand_with_point_xy(get_x_coord_vec2d(v), get_y_coord_vec2d(v));
    }
    b
}

/// utils.h 98-133, `edge_t`: the vertex with the smaller index first
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct edge_t {
    m_vertices: (u32, u32),
}

impl edge_t {
    /// utils.h 100-104
    pub fn new(i_v1: u32, i_v2: u32) -> Self {
        edge_t { m_vertices: if i_v1 < i_v2 { (i_v1, i_v2) } else { (i_v2, i_v1) } }
    }
    /// utils.h 116-119
    pub fn v1(&self) -> u32 {
        self.m_vertices.0
    }
    /// utils.h 121-124
    pub fn v2(&self) -> u32 {
        self.m_vertices.1
    }
    /// utils.h 126-129
    pub fn verts(&self) -> &(u32, u32) {
        &self.m_vertices
    }
}

/// utils.h 136-139
pub fn edge_get_v1(e: &edge_t) -> u32 {
    e.v1()
}
/// utils.h 142-145
pub fn edge_get_v2(e: &edge_t) -> u32 {
    e.v2()
}
/// utils.h 148-151
pub fn edge_make(i_v1: u32, i_v2: u32) -> edge_t {
    edge_t::new(i_v1, i_v2)
}

/// utils.h 457-483, `std::hash<cdt::edge_t>`: the smaller of the two boost-style combinations of
/// the vertex pair in both orders (`std::hash<uint32_t>` is the identity in libc++)
pub fn hash_edge_t(e: &edge_t) -> u64 {
    fn combine_hash_values(seed: &mut u64, key: u32) {
        *seed ^= (key as u64).wrapping_add(0x9e37_79b9).wrapping_add(*seed << 6).wrapping_add(*seed >> 2);
    }
    let vv = e.verts();
    let mut seed1 = 0u64;
    combine_hash_values(&mut seed1, vv.0);
    combine_hash_values(&mut seed1, vv.1);
    let mut seed2 = 0u64;
    combine_hash_values(&mut seed2, vv.1);
    combine_hash_values(&mut seed2, vv.0);
    seed1.min(seed2)
}

/// utils.h 160-176, `triangle_t` (counter-clockwise; neighbour i is across vertices i and i+1)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct triangle_t {
    pub vertices: [u32; 3],
    pub neighbors: [u32; 3],
}

impl triangle_t {
    /// utils.h 170-175, `make(vertices, neighbors)`
    pub fn make(vertices: [u32; 3], neighbors: [u32; 3]) -> Self {
        triangle_t { vertices, neighbors }
    }
}

/// utils.h 179-188, `point_to_triangle_location_t::Enum`
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum point_to_triangle_location_t {
    INSIDE = 0,
    OUTSIDE = 1,
    ON_1ST_EDGE = 2,
    ON_2ND_EDGE = 3,
    ON_3RD_EDGE = 4,
}

/// utils.h 191-198, `point_to_line_location_t::Enum`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum point_to_line_location_t {
    LEFT_SIDE = 0,
    RIGHT_SIDE = 1,
    COLLINEAR = 2,
}

/// utils.h 223-226, `ccw(i)`
pub fn ccw(i: u32) -> u32 {
    (i.wrapping_add(1)) % 3
}

/// utils.h 229-232, `cw(i)`
pub fn cw(i: u32) -> u32 {
    (i.wrapping_add(2)) % 3
}

/// utils.h 235-238, `check_on_edge(location)`
pub fn check_on_edge(location: point_to_triangle_location_t) -> bool {
    location > point_to_triangle_location_t::OUTSIDE
}

/// utils.h 242-246, `edge_neighbour(location)` (only for a location on an edge)
pub fn edge_neighbour(location: point_to_triangle_location_t) -> u32 {
    (location as u32).wrapping_sub(point_to_triangle_location_t::ON_1ST_EDGE as u32)
}

/// utils.h 258-267, `classify_orientation(orientation, tolerance)`
pub fn classify_orientation(orientation: f64, orientation_tolerance: f64) -> point_to_line_location_t {
    if orientation < -orientation_tolerance {
        return point_to_line_location_t::RIGHT_SIDE;
    }
    if orientation > orientation_tolerance {
        return point_to_line_location_t::LEFT_SIDE;
    }
    point_to_line_location_t::COLLINEAR
}

/// utils.h 270-278, `locate_point_wrt_line(p, v1, v2, tolerance)`: mcut's `orient2d(p, v1, v2)`
pub fn locate_point_wrt_line(p: &Vec2, v1: &Vec2, v2: &Vec2, orientation_tolerance: f64) -> point_to_line_location_t {
    classify_orientation(shewchuk::orient2d(p, v1, v2), orientation_tolerance)
}

/// utils.h 281-305, `locate_point_wrt_triangle(p, v1, v2, v3)`
pub fn locate_point_wrt_triangle(p: &Vec2, v1: &Vec2, v2: &Vec2, v3: &Vec2) -> point_to_triangle_location_t {
    let mut result = point_to_triangle_location_t::INSIDE;
    let mut edge_check = locate_point_wrt_line(p, v1, v2, 0.0);
    if edge_check == point_to_line_location_t::RIGHT_SIDE {
        return point_to_triangle_location_t::OUTSIDE;
    }
    if edge_check == point_to_line_location_t::COLLINEAR {
        result = point_to_triangle_location_t::ON_1ST_EDGE;
    }
    edge_check = locate_point_wrt_line(p, v2, v3, 0.0);
    if edge_check == point_to_line_location_t::RIGHT_SIDE {
        return point_to_triangle_location_t::OUTSIDE;
    }
    if edge_check == point_to_line_location_t::COLLINEAR {
        result = point_to_triangle_location_t::ON_2ND_EDGE;
    }
    edge_check = locate_point_wrt_line(p, v3, v1, 0.0);
    if edge_check == point_to_line_location_t::RIGHT_SIDE {
        return point_to_triangle_location_t::OUTSIDE;
    }
    if edge_check == point_to_line_location_t::COLLINEAR {
        result = point_to_triangle_location_t::ON_3RD_EDGE;
    }
    result
}

/// utils.h 308-319, `get_opposite_neighbour_from_vertex(vertIndex)` (the C++ throws
/// `std::runtime_error("Invalid vertex index")` past 2: an `Err` here)
pub fn get_opposite_neighbour_from_vertex(vert_index: u32) -> Result<u32, &'static str> {
    match vert_index {
        0 => Ok(1),
        1 => Ok(2),
        2 => Ok(0),
        _ => Err("Invalid vertex index"),
    }
}

/// utils.h 321-330, `opposite_vertex_from_neighbour(neighborIndex)`
pub fn opposite_vertex_from_neighbour(neighbor_index: u32) -> Result<u32, &'static str> {
    match neighbor_index {
        0 => Ok(2),
        1 => Ok(0),
        2 => Ok(1),
        _ => Err("Invalid neighbor index"),
    }
}

/// utils.h 333-340, `opposite_triangle_index(tri, iVert)`
pub fn opposite_triangle_index(tri: &triangle_t, i_vert: u32) -> Result<u32, &'static str> {
    for vi in 0..3u32 {
        if i_vert == tri.vertices[vi as usize] {
            return get_opposite_neighbour_from_vertex(vi);
        }
    }
    Err("Could not find opposed triangle index")
}

/// utils.h 343-354, `opposite_triangle_index(tri, iVedge1, iVedge2)`
pub fn opposite_triangle_index_edge(tri: &triangle_t, i_vedge1: u32, i_vedge2: u32) -> Result<u32, &'static str> {
    for vi in 0..3u32 {
        let i_vert = tri.vertices[vi as usize];
        if i_vert != i_vedge1 && i_vert != i_vedge2 {
            return get_opposite_neighbour_from_vertex(vi);
        }
    }
    Err("Could not find opposed-to-edge triangle index")
}

/// utils.h 357-364, `get_opposite_vertex_index(tri, iTopo)`
pub fn get_opposite_vertex_index(tri: &triangle_t, i_topo: u32) -> Result<u32, &'static str> {
    for ni in 0..3u32 {
        if i_topo == tri.neighbors[ni as usize] {
            return opposite_vertex_from_neighbour(ni);
        }
    }
    Err("Could not find opposed vertex index")
}

/// utils.h 367-374, `get_neighbour_index(tri, iTnbr)`
pub fn get_neighbour_index(tri: &triangle_t, i_tnbr: u32) -> Result<u32, &'static str> {
    for ni in 0..3u32 {
        if i_tnbr == tri.neighbors[ni as usize] {
            return Ok(ni);
        }
    }
    Err("Could not find neighbor triangle index")
}

/// utils.h 377-383, `get_vertex_index(tri, iV)`
pub fn get_vertex_index(tri: &triangle_t, i_v: u32) -> Result<u32, &'static str> {
    for i in 0..3u32 {
        if i_v == tri.vertices[i as usize] {
            return Ok(i);
        }
    }
    Err("Could not find vertex index in triangle")
}

/// utils.h 386-390, `get_opposite_triangle_index(tri, iVert)`
pub fn get_opposite_triangle_index(tri: &triangle_t, i_vert: u32) -> Result<u32, &'static str> {
    Ok(tri.neighbors[opposite_triangle_index(tri, i_vert)? as usize])
}

/// utils.h 393-397, `get_opposed_vertex_index(tri, iTopo)`
pub fn get_opposed_vertex_index(tri: &triangle_t, i_topo: u32) -> Result<u32, &'static str> {
    Ok(tri.vertices[get_opposite_vertex_index(tri, i_topo)? as usize])
}

/// utils.h 400-413, `check_is_in_circumcircle(p, v1, v2, v3)`: `incircle(v1, v2, v3, p) > 0`
pub fn check_is_in_circumcircle(p: &Vec2, v1: &Vec2, v2: &Vec2, v3: &Vec2) -> bool {
    shewchuk::incircle(v1, v2, v3, p) > 0.0
}

/// utils.h 416-422, `check_vertices_share_edge(aTris, bTris)`
pub fn check_vertices_share_edge(a_tris: &[u32], b_tris: &[u32]) -> bool {
    a_tris.iter().any(|it| b_tris.contains(it))
}

/// utils.h 424-430, `get_square_distance(ax, ay, bx, by)`: `dx * dx + dy * dy`, the left product fused
pub fn get_square_distance_xy(ax: f64, ay: f64, bx: f64, by: f64) -> f64 {
    let dx = bx - ax;
    let dy = by - ay;
    dx.mul_add(dx, dy * dy)
}

/// utils.h 432-436, `distance(ax, ay, bx, by)`
pub fn distance_xy(ax: f64, ay: f64, bx: f64, by: f64) -> f64 {
    get_square_distance_xy(ax, ay, bx, by).sqrt()
}

/// utils.h 438-442, `distance(a, b)`
pub fn distance(a: &Vec2, b: &Vec2) -> f64 {
    distance_xy(a[0], a[1], b[0], b[1])
}

/// utils.h 444-448, `get_square_distance(a, b)`
pub fn get_square_distance(a: &Vec2, b: &Vec2) -> f64 {
    get_square_distance_xy(a[0], a[1], b[0], b[1])
}
