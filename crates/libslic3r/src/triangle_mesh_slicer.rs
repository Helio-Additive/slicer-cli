//! Faithful 1:1 port of BambuStudio `src/libslic3r/TriangleMeshSlicer.cpp`.
//!
//! Triangle-plane intersection slicing: for each triangle, find the slicing
//! planes that intersect it, compute the intersection line segment, then chain
//! the segments into closed loops by triangle connectivity (edge / vertex IDs),
//! and finally build `ExPolygons` via Clipper union.
//!
//! Type mapping (per port rules): `coord_t -> i64`, `coordf_t -> f64`,
//! `stl_vertex -> StlVertex` (`Vec3f`, f32), `stl_triangle_vertex_indices ->
//! StlTriangleVertexIndices` (`Vec3i`), `Point -> geometry::Point`,
//! `Polygon -> geometry::Polygon`, `indexed_triangle_set ->
//! crate::normal_utils::indexed_triangle_set`.
//!
//! Divergences from C++ (see `divergences` in the port report):
//! - `tbb::parallel_for` loops are run sequentially (wasm-safe; no native TBB).
//!   The per-bucket `std::array<std::mutex, 64>` become no-ops. Results are
//!   semantically identical because each triangle / layer writes disjoint data.
//! - `make_expolygons()` uses the crate's `union_polygons_ex` (geo-clipper, NonZero
//!   semantics) instead of `ClipperLib::union_ex(loops, fill_type)` with the
//!   selectable `pftEvenOdd / pftPositive / pftNonZero` rule, and the
//!   `offset2_ex / offset_ex` closing offset, which are not available with the
//!   crate's geo-based Clipper layer. The default `Regular` mode matches NonZero.
//! - Slab / cut functions (`slice_mesh_slabs`, `slice_facet_with_slabs`,
//!   `make_slab_loops`, `project_mesh`, `cut_mesh`, `triangulate_slice`) are
//!   deferred — they depend on TBB-free slab chaining + `MeshBoolean` (native
//!   CGAL) + `triangulate_expolygons_3d` Result threading not yet wired here.
//! - The public API kept for callers (`slicer.rs`) is `slice_mesh(&TriangleMesh,
//!   &[f64])` and `slice_mesh_at_z(&TriangleMesh, f64)`; the faithful C++-shaped
//!   functions operate on `indexed_triangle_set` and are exposed alongside.

use crate::geometry::{ExPolygon, ExPolygons, Point, Polygon, Polygons};
use crate::normal_utils::{indexed_triangle_set, StlTriangleVertexIndices, StlVertex};
use crate::triangle_mesh::{its_face_edge_ids, Vec3i};
use crate::triangle_mesh::TriangleMesh;
use crate::{scale, unscale, CoordF};

// TriangleMeshSlicer.cpp:44
const EPSON: f32 = 1e-3;
// TriangleMeshSlicer.cpp:45-48
fn is_equal(lh: f32, rh: f32) -> bool {
    (lh - rh).abs() <= EPSON
}

/// The two `is_equal` overloads of TriangleMeshSlicer.cpp:45-56 under the C++ name, one implementation per
/// argument type (`float`, `Vec3f`).
pub trait IsEqual {
    fn is_equal(&self, rh: &Self) -> bool;
}

// TriangleMeshSlicer.cpp:45-48 bool is_equal(float lh, float rh) { return abs(lh - rh) <= epson; }
impl IsEqual for f32 {
    fn is_equal(&self, rh: &f32) -> bool {
        is_equal(*self, *rh)
    }
}

// TriangleMeshSlicer.cpp:54-56
// bool is_equal(const Vec3f &lh, const Vec3f &rh) { return is_equal(lh[0], rh[0]) && is_equal(lh[1], rh[1]) && is_equal(lh[2], rh[2]); }
impl IsEqual for StlVertex {
    fn is_equal(&self, rh: &StlVertex) -> bool {
        is_equal(self.x, rh.x) && is_equal(self.y, rh.y) && is_equal(self.z, rh.z)
    }
}

// TriangleMeshSlicer.cpp:58-69
/// Where is this intersection point located? On mesh vertex or mesh edge?
/// Only one of the following will be set, the other will remain set to -1.
#[derive(Clone, Copy, Debug)]
struct IntersectionReference {
    // Index of the mesh vertex.
    point_id: i32,
    // Index of the mesh edge.
    edge_id: i32,
}

impl IntersectionReference {
    // TriangleMeshSlicer.cpp:61
    fn default() -> Self {
        Self {
            point_id: -1,
            edge_id: -1,
        }
    }
    // TriangleMeshSlicer.cpp:62
    fn new(point_id: i32, edge_id: i32) -> Self {
        Self { point_id, edge_id }
    }
}

// TriangleMeshSlicer.cpp:71-78
/// `class IntersectionPoint : public Point, public IntersectionReference`
#[derive(Clone, Copy, Debug)]
struct IntersectionPoint {
    // Inherits coord_t x, y
    point: Point,
    point_id: i32,
    edge_id: i32,
}

impl IntersectionPoint {
    // TriangleMeshSlicer.cpp:74
    fn default() -> Self {
        Self {
            point: Point::new(0, 0),
            point_id: -1,
            edge_id: -1,
        }
    }
}

// TriangleMeshSlicer.cpp:102-117
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum FacetEdgeType {
    // A general case, the cutting plane intersect a face at two different edges.
    General,
    // Two vertices are aligned with the cutting plane, the third vertex is below the cutting plane.
    Top,
    // Two vertices are aligned with the cutting plane, the third vertex is above the cutting plane.
    Bottom,
    // Two vertices are aligned with the cutting plane, the edge is shared by two triangles, where one
    // triangle is below or at the cutting plane and the other is above or at the cutting plane (only one
    // vertex may lie on the plane).
    #[allow(dead_code)]
    TopBottom,
    // All three vertices of a face are aligned with the cutting plane.
    Horizontal,
    // Edge
    #[allow(dead_code)]
    Slab,
}

// TriangleMeshSlicer.cpp:80-145
/// `class IntersectionLine : public Line`
#[derive(Clone, Debug)]
struct IntersectionLine {
    // Inherits Point a, b
    a: Point,
    b: Point,
    // For each line end point, either {a,b}_id or {a,b}edge_a_id is set, the other is left to -1.
    // Vertex indices of the line end points.
    a_id: i32,
    b_id: i32,
    // Source mesh edges of the line end points.
    edge_a_id: i32,
    edge_b_id: i32,
    // feGeneral, feTop, feBottom, feHorizontal
    edge_type: FacetEdgeType,
    flags: u32,
}

impl IntersectionLine {
    // TriangleMeshSlicer.cpp:122-134 — flag bit constants
    // Triangle edge added, because it has no neighbor.
    #[allow(dead_code)]
    const EDGE0_NO_NEIGHBOR: u32 = 0x001;
    #[allow(dead_code)]
    const EDGE1_NO_NEIGHBOR: u32 = 0x002;
    #[allow(dead_code)]
    const EDGE2_NO_NEIGHBOR: u32 = 0x004;
    // Triangle edge added, because it makes a fold with another horizontal edge.
    #[allow(dead_code)]
    const EDGE0_FOLD: u32 = 0x010;
    #[allow(dead_code)]
    const EDGE1_FOLD: u32 = 0x020;
    #[allow(dead_code)]
    const EDGE2_FOLD: u32 = 0x040;
    // The edge cannot be a seed of a greedy loop extraction (folds are not safe to become seeds).
    const NO_SEED: u32 = 0x100;
    const SKIP: u32 = 0x200;

    // TriangleMeshSlicer.cpp:83
    fn default() -> Self {
        Self {
            a: Point::new(0, 0),
            b: Point::new(0, 0),
            a_id: -1,
            b_id: -1,
            edge_a_id: -1,
            edge_b_id: -1,
            edge_type: FacetEdgeType::General,
            flags: 0,
        }
    }

    // TriangleMeshSlicer.cpp:85
    fn skip(&self) -> bool {
        (self.flags & Self::SKIP) != 0
    }
    // TriangleMeshSlicer.cpp:86
    fn set_skip(&mut self) {
        self.flags |= Self::SKIP;
    }

    // TriangleMeshSlicer.cpp:88
    fn is_seed_candidate(&self) -> bool {
        (self.flags & Self::NO_SEED) == 0 && !self.skip()
    }
    // TriangleMeshSlicer.cpp:89
    #[allow(dead_code)]
    fn set_no_seed(&mut self, set: bool) {
        if set {
            self.flags |= Self::NO_SEED;
        } else {
            self.flags &= !Self::NO_SEED;
        }
    }

    // TriangleMeshSlicer.cpp:91
    #[allow(dead_code)]
    fn reverse(&mut self) {
        std::mem::swap(&mut self.a, &mut self.b);
        std::mem::swap(&mut self.a_id, &mut self.b_id);
        std::mem::swap(&mut self.edge_a_id, &mut self.edge_b_id);
    }
}

// TriangleMeshSlicer.cpp:147
type IntersectionLines = Vec<IntersectionLine>;

// TriangleMeshSlicer.cpp:149-153
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum FacetSliceType {
    NoSlice = 0,
    Slicing = 1,
    Cutting = 2,
}

// TriangleMeshSlicer.cpp:155-320
// Return the slice type; if Slicing/Cutting, line_out has been filled.
fn slice_facet(
    // Z height of the slice in XY plane. Scaled or unscaled (same as vertices[].z()).
    slice_z: f32,
    // 3 vertices of the triangle, XY scaled. Z scaled or unscaled (same as slice_z).
    vertices: &[StlVertex; 3],
    indices: &Vec3i,
    edge_ids: &Vec3i,
    idx_vertex_lowest: i32,
    horizontal: bool,
    line_out: &mut IntersectionLine,
) -> FacetSliceType {
    // TriangleMeshSlicer.cpp:167-169
    let mut points: [IntersectionPoint; 3] =
        [IntersectionPoint::default(), IntersectionPoint::default(), IntersectionPoint::default()];
    let mut num_points: usize = 0;
    // size_t(-1) sentinel
    let mut point_on_layer: usize = usize::MAX;

    // Reorder vertices so that the first one is the one with lowest Z.
    // This is needed to get all intersection lines in a consistent order
    // (external on the right of the line)
    // TriangleMeshSlicer.cpp:174 — loop through facet edges
    for j in 0..3 {
        // TriangleMeshSlicer.cpp:178-187
        let k = ((idx_vertex_lowest + j) % 3) as usize;
        let l = (k + 1) % 3;
        let edge_id = edge_ids[k];
        let mut a_id = indices[k];
        let mut a = vertices[k];
        let mut b_id = indices[l];
        let mut b = vertices[l];
        let _c = vertices[(k + 2) % 3];

        // Is edge or face aligned with the cutting plane?
        // TriangleMeshSlicer.cpp:190
        if a.z == slice_z && b.z == slice_z {
            // Edge is horizontal and belongs to the current layer.
            // TriangleMeshSlicer.cpp:193-195
            let v0 = vertices[0];
            let v1 = vertices[1];
            let v2 = vertices[2];
            // We may ignore this edge for slicing purposes, but we may still use it for object cutting.
            // TriangleMeshSlicer.cpp:197
            let mut result = FacetSliceType::Slicing;
            if horizontal {
                // All three vertices are aligned with slice_z.
                // TriangleMeshSlicer.cpp:200-207
                line_out.edge_type = FacetEdgeType::Horizontal;
                result = FacetSliceType::Cutting;
                // The vertices are `float`, and so is the expression before it is stored in a `double`.
                let normal = crate::libslic3r::fused_f32(v1.x - v0.x, v2.y - v1.y, -((v1.y - v0.y) * (v2.x - v1.x)));
                if normal < 0.0 {
                    // If normal points downwards this is a bottom horizontal facet so we reverse its point order.
                    std::mem::swap(&mut a, &mut b);
                    std::mem::swap(&mut a_id, &mut b_id);
                }
            } else {
                // Two vertices are aligned with the cutting plane, the third vertex is below or above the cutting plane.
                // Is the third vertex below the cutting plane?
                // TriangleMeshSlicer.cpp:211
                let third_below = v0.z < slice_z || v1.z < slice_z || v2.z < slice_z;
                // Two vertices on the cutting plane, the third vertex is below the plane. Consider the edge to be part of the slice
                // only if it is the upper edge.
                // TriangleMeshSlicer.cpp:216-222
                result = if third_below {
                    FacetSliceType::Slicing
                } else {
                    FacetSliceType::Cutting
                };
                if third_below {
                    line_out.edge_type = FacetEdgeType::Top;
                    std::mem::swap(&mut a, &mut b);
                    std::mem::swap(&mut a_id, &mut b_id);
                } else {
                    line_out.edge_type = FacetEdgeType::Bottom;
                }
            }
            // TriangleMeshSlicer.cpp:224-229
            line_out.a.x = a.x as i64;
            line_out.a.y = a.y as i64;
            line_out.b.x = b.x as i64;
            line_out.b.y = b.y as i64;
            line_out.a_id = a_id;
            line_out.b_id = b_id;
            debug_assert!(line_out.a != line_out.b);
            return result;
        }

        // TriangleMeshSlicer.cpp:234
        if a.z == slice_z {
            // Only point a alings with the cutting plane.
            // TriangleMeshSlicer.cpp:236-242
            if point_on_layer == usize::MAX || points[point_on_layer].point_id != a_id {
                point_on_layer = num_points;
                let point = &mut points[num_points];
                num_points += 1;
                point.point.x = a.x as i64;
                point.point.y = a.y as i64;
                point.point_id = a_id;
            }
        } else if b.z == slice_z {
            // Only point b alings with the cutting plane.
            // TriangleMeshSlicer.cpp:245-251
            if point_on_layer == usize::MAX || points[point_on_layer].point_id != b_id {
                point_on_layer = num_points;
                let point = &mut points[num_points];
                num_points += 1;
                point.point.x = b.x as i64;
                point.point.y = b.y as i64;
                point.point_id = b_id;
            }
        } else if (a.z < slice_z && b.z > slice_z) || (b.z < slice_z && a.z > slice_z) {
            // A general case. The face edge intersects the cutting plane. Calculate the intersection point.
            // TriangleMeshSlicer.cpp:254
            debug_assert!(a_id != b_id);
            // Sort the edge to give a consistent answer.
            // TriangleMeshSlicer.cpp:256-259
            if a_id > b_id {
                std::mem::swap(&mut a_id, &mut b_id);
                std::mem::swap(&mut a, &mut b);
            }
            // TriangleMeshSlicer.cpp:261
            let t = (slice_z as f64 - b.z as f64) / (a.z as f64 - b.z as f64);
            if t <= 0.0 {
                // TriangleMeshSlicer.cpp:262-268
                if point_on_layer == usize::MAX || points[point_on_layer].point_id != a_id {
                    let point = &mut points[num_points];
                    point.point.x = a.x as i64;
                    point.point.y = a.y as i64;
                    point_on_layer = num_points;
                    num_points += 1;
                    point.point_id = a_id;
                }
            } else if t >= 1.0 {
                // TriangleMeshSlicer.cpp:269-275
                if point_on_layer == usize::MAX || points[point_on_layer].point_id != b_id {
                    let point = &mut points[num_points];
                    point.point.x = b.x as i64;
                    point.point.y = b.y as i64;
                    point_on_layer = num_points;
                    num_points += 1;
                    point.point_id = b_id;
                }
            } else {
                // TriangleMeshSlicer.cpp:277-280
                let point = &mut points[num_points];
                point.point.x = slice_facet_intersection_coord(a.x, b.x, t).floor() as i64;
                point.point.y = slice_facet_intersection_coord(a.y, b.y, t).floor() as i64;
                point.edge_id = edge_id;
                num_points += 1;
            }
        }
    }

    // Facets must intersect each plane 0 or 2 times, or it may touch the plane at a single vertex only.
    // TriangleMeshSlicer.cpp:286
    debug_assert!(num_points < 3);
    if num_points == 2 {
        // TriangleMeshSlicer.cpp:288-294
        line_out.edge_type = FacetEdgeType::General;
        line_out.a = points[1].point;
        line_out.b = points[0].point;
        line_out.a_id = points[1].point_id;
        line_out.b_id = points[0].point_id;
        line_out.edge_a_id = points[1].edge_id;
        line_out.edge_b_id = points[0].edge_id;
        // The plane cuts at least one edge in a general position.
        debug_assert!(line_out.a_id == -1 || line_out.b_id == -1);
        debug_assert!(line_out.edge_a_id != -1 || line_out.edge_b_id != -1);
        // General slicing position, use the segment for both slicing and object cutting.
        // TriangleMeshSlicer.cpp:317
        return FacetSliceType::Slicing;
    }
    // TriangleMeshSlicer.cpp:319
    FacetSliceType::NoSlice
}

// TriangleMeshSlicer.cpp:475-508
// template<typename TransformVertex> void slice_facet_at_zs(const std::vector<stl_vertex> &mesh_vertices,
//     const TransformVertex &transform_vertex_fn, const stl_triangle_vertex_indices &indices, const Vec3i &edge_ids,
//     const std::vector<float> &zs, std::vector<IntersectionLines> &lines, std::array<std::mutex, 64> &lines_mutex)
// The mutexes guard the appends of the pin's parallel face loop; the loop here is sequential.
fn slice_facet_at_zs(
    // Scaled or unscaled vertices.
    mesh_vertices: &[StlVertex],
    // Transform and optionally scale the vertices.
    transform_vertex_fn: &dyn Fn(&StlVertex) -> StlVertex,
    indices: &Vec3i,
    edge_ids: &Vec3i,
    // Scaled or unscaled zs.
    zs: &[f32],
    lines: &mut [IntersectionLines],
) {
    // TriangleMeshSlicer.cpp:487
    let vertices: [StlVertex; 3] = [
        transform_vertex_fn(&mesh_vertices[indices[0] as usize]),
        transform_vertex_fn(&mesh_vertices[indices[1] as usize]),
        transform_vertex_fn(&mesh_vertices[indices[2] as usize]),
    ];

    // find facet extents
    // TriangleMeshSlicer.cpp:490-491
    let min_z = vertices[0].z.min(vertices[1].z.min(vertices[2].z));
    let max_z = vertices[0].z.max(vertices[1].z.max(vertices[2].z));

    // find layer extents
    // TriangleMeshSlicer.cpp:494 — first layer whose slice_z is >= min_z
    let min_layer = lower_bound(zs, min_z);
    // TriangleMeshSlicer.cpp:495 — first layer (from min_layer) whose slice_z is > max_z
    let max_layer = min_layer + upper_bound(&zs[min_layer..], max_z);
    // TriangleMeshSlicer.cpp:496
    let idx_vertex_lowest: i32 = if vertices[1].z == min_z {
        1
    } else if vertices[2].z == min_z {
        2
    } else {
        0
    };

    // TriangleMeshSlicer.cpp:498
    for slice_id in min_layer..max_layer {
        let mut il = IntersectionLine::default();
        // Ignore horizontal triangles.
        // TriangleMeshSlicer.cpp:501
        if min_z != max_z
            && slice_facet(zs[slice_id], &vertices, indices, edge_ids, idx_vertex_lowest, false, &mut il)
                == FacetSliceType::Slicing
        {
            debug_assert!(il.edge_type != FacetEdgeType::Horizontal);
            // TriangleMeshSlicer.cpp:503-505 (mutex sequentialized)
            lines[slice_id].push(il);
        }
    }
}

// `std::lower_bound`: first index i with zs[i] >= value.
fn lower_bound(zs: &[f32], value: f32) -> usize {
    zs.partition_point(|&z| z < value)
}

// `std::upper_bound`: first index i with zs[i] > value.
fn upper_bound(zs: &[f32], value: f32) -> usize {
    zs.partition_point(|&z| z <= value)
}

// TriangleMeshSlicer.cpp:510-535 — vector-of-zs variant of slice_make_lines:
// template<typename TransformVertex, typename ThrowOnCancel> static inline std::vector<IntersectionLines> slice_make_lines(
//     const std::vector<stl_vertex> &vertices, const TransformVertex &transform_vertex_fn,
//     const std::vector<stl_triangle_vertex_indices> &indices, const std::vector<Vec3i> &face_edge_ids,
//     const std::vector<float> &zs, const ThrowOnCancel throw_on_cancel_fn)
// The pin runs the faces through tbb::parallel_for and appends under 64 mutexes, so the order of a layer's lines
// follows the thread schedule; on one thread it is the face order, which is the order here.
// Verified by tests/triangle_mesh_slicer_native_parity.rs (slice_mesh_native_parity, the 'lines' stage).
fn slice_make_lines(
    vertices: &[StlVertex],
    transform_vertex_fn: &dyn Fn(&StlVertex) -> StlVertex,
    indices: &[Vec3i],
    face_edge_ids: &[Vec3i],
    zs: &[f32],
    throw_on_cancel_fn: &dyn Fn(),
) -> Vec<IntersectionLines> {
    // TriangleMeshSlicer.cpp:519
    let mut lines: Vec<IntersectionLines> = vec![IntersectionLines::new(); zs.len()];
    // TriangleMeshSlicer.cpp:521-530 (tbb::parallel_for over faces -> sequential)
    for face_idx in 0..indices.len() {
        // TriangleMeshSlicer.cpp:525
        if (face_idx & 0x0ffff) == 0 {
            throw_on_cancel_fn();
        }
        slice_facet_at_zs(vertices, transform_vertex_fn, &indices[face_idx], &face_edge_ids[face_idx], zs, &mut lines);
    }
    sort_canonically(&mut lines);
    lines
}

/// TriangleMeshSlicer.cpp:623-633 and 1079-1093 of OrcaSlicer: the lines of each layer in an order that does not depend on the
/// one the faces were sliced in. `edge_type` and `flags` only break ties.
fn sort_canonically(lines_per_layer: &mut [IntersectionLines]) {
    if !crate::engine::engine().triangle_mesh_slicer_sorts_lines() {
        return;
    }
    for lines in lines_per_layer {
        lines.sort_by_key(|l| (l.edge_a_id, l.edge_b_id, l.a_id, l.b_id, l.a.x, l.a.y, l.b.x, l.b.y, l.edge_type as i32, l.flags));
    }
}

/// The edges of `mesh` whose points `slice_mesh()` leaves out of its loops: none unless the engine looks for them.
/// `trafo` is the matrix of `params.trafo`, row after row.
fn coplanar_edges(mesh: &indexed_triangle_set, face_edge_ids: &[Vec3i], trafo: &[f64; 16]) -> Vec<bool> {
    crate::engine::engine().triangle_mesh_slicer_coplanar_edges().map_or_else(Vec::new, |coplanar_edges| coplanar_edges(mesh, face_edge_ids, trafo))
}

// TriangleMeshSlicer.cpp:534-561 — single-plane variant with a face filter, over vertices that are already
// transformed (the transform is the identity).
fn slice_make_lines_single(
    mesh_vertices: &[StlVertex],
    mesh_faces: &[Vec3i],
    face_edge_ids: &[Vec3i],
    plane_z: f32,
    face_filter: &dyn Fn(usize) -> bool,
) -> IntersectionLines {
    SliceMakeLines::slice_make_lines(mesh_vertices, &|p: &StlVertex| *p, mesh_faces, face_edge_ids, plane_z, face_filter)
}

/// The single-plane overload of `slice_make_lines` (TriangleMeshSlicer.cpp:537-561) under the C++ name, as a method of
/// the vertex list; the vector-of-zs overload (510-532) is the free function [`slice_make_lines`].
trait SliceMakeLines {
    fn slice_make_lines(
        &self,
        transform_vertex_fn: &dyn Fn(&StlVertex) -> StlVertex,
        mesh_faces: &[Vec3i],
        face_edge_ids: &[Vec3i],
        plane_z: f32,
        face_filter: &dyn Fn(usize) -> bool,
    ) -> IntersectionLines;
}

// TriangleMeshSlicer.cpp:537-561
// template<typename TransformVertex, typename FaceFilter>
// static inline IntersectionLines slice_make_lines(const std::vector<stl_vertex> &mesh_vertices, const TransformVertex &transform_vertex_fn,
//     const std::vector<stl_triangle_vertex_indices> &mesh_faces, const std::vector<Vec3i> &face_edge_ids, const float plane_z, FaceFilter face_filter)
impl SliceMakeLines for [StlVertex] {
    fn slice_make_lines(
        &self,
        transform_vertex_fn: &dyn Fn(&StlVertex) -> StlVertex,
        mesh_faces: &[Vec3i],
        face_edge_ids: &[Vec3i],
        plane_z: f32,
        face_filter: &dyn Fn(usize) -> bool,
    ) -> IntersectionLines {
        let mesh_vertices = self;
        let mut lines = IntersectionLines::new();
        for face_idx in 0..mesh_faces.len() {
            if face_filter(face_idx) {
                let indices = &mesh_faces[face_idx];
                let vertices: [StlVertex; 3] = [
                    transform_vertex_fn(&mesh_vertices[indices[0] as usize]),
                    transform_vertex_fn(&mesh_vertices[indices[1] as usize]),
                    transform_vertex_fn(&mesh_vertices[indices[2] as usize]),
                ];
                // find facet extents (fminf / fmaxf)
                let min_z = vertices[0].z.min(vertices[1].z.min(vertices[2].z));
                let max_z = vertices[0].z.max(vertices[1].z.max(vertices[2].z));
                // assert(min_z <= plane_z && max_z >= plane_z): compiled out in the pin's -DNDEBUG build, and the
                // callers here may pass every face, so it is not checked.
                let idx_vertex_lowest: i32 = if vertices[1].z == min_z {
                    1
                } else if vertices[2].z == min_z {
                    2
                } else {
                    0
                };
                let mut il = IntersectionLine::default();
                // Ignore horizontal triangles. Any valid horizontal triangle must have a vertical triangle connected, otherwise the part has zero volume.
                if min_z != max_z
                    && slice_facet(plane_z, &vertices, indices, &face_edge_ids[face_idx], idx_vertex_lowest, false, &mut il)
                        == FacetSliceType::Slicing
                {
                    debug_assert!(il.edge_type != FacetEdgeType::Horizontal);
                    lines.push(il);
                }
            }
        }
        lines
    }
}

// TriangleMeshSlicer.cpp:1043-1056
struct OpenPolyline {
    start: IntersectionReference,
    end: IntersectionReference,
    points: Vec<Point>,
    length: f64,
    consumed: bool,
}

impl OpenPolyline {
    // TriangleMeshSlicer.cpp:1045-1046
    fn new(start: IntersectionReference, end: IntersectionReference, points: Vec<Point>) -> Self {
        let length = crate::multi_point::length(&points);
        Self {
            start,
            end,
            points,
            length,
            consumed: false,
        }
    }
    // TriangleMeshSlicer.cpp:1047-1050
    fn reverse(&mut self) {
        std::mem::swap(&mut self.start, &mut self.end);
        self.points.reverse();
    }
}

// TriangleMeshSlicer.cpp:1060-1161
// called by make_loops() to connect sliced triangles into closed loops and open polylines by the triangle connectivity.
// Only connects segments crossing triangles of the same orientation.
// `coplanar_edges` is OrcaSlicer's: the points on these edges, by their IDs, are left out (empty for the other engines).
fn chain_lines_by_triangle_connectivity(
    lines: &mut [IntersectionLine],
    coplanar_edges: &[bool],
    loops: &mut Polygons,
    open_polylines: &mut Vec<OpenPolyline>,
) {
    // Build a map of lines by edge_a_id and a_id.
    // TriangleMeshSlicer.cpp:1063-1078 — vectors of indices sorted by key.
    let on_coplanar_edge = |line: &IntersectionLine| usize::try_from(line.edge_a_id).is_ok_and(|id| coplanar_edges.get(id) == Some(&true));
    let mut by_edge_a_id: Vec<usize> = Vec::with_capacity(lines.len());
    let mut by_a_id: Vec<usize> = Vec::with_capacity(lines.len());
    for (idx, line) in lines.iter().enumerate() {
        if !line.skip() {
            if line.edge_a_id != -1 {
                by_edge_a_id.push(idx);
            }
            if line.a_id != -1 {
                by_a_id.push(idx);
            }
        }
    }
    // by_edge_lower / by_vertex_lower
    // R941 TMS_CHAIN_LIBCXX_SORT (faithful since R1049, when the Majora and H2D references became
    // the one-thread slicer_cli's; opt-in until then because the kept multi-threaded run emits the
    // slab lines from a parallel loop, so its tie order is not this input order):
    // TriangleMeshSlicer.cpp:1079-1080 sort with
    // `std::sort`, which is not stable: lines sharing an edge or a vertex (the slab projection
    // of mmu_segmentation_top_and_bottom_layers chains through shared vertices) come out in
    // libc++'s introsort order, and the first unskipped one is taken (1107-1130). Unset/=0 keeps
    // the earlier stable sort.
    if crate::faithful_gate("TMS_CHAIN_LIBCXX_SORT") {
        crate::clipper::libcxx_sort(&mut by_edge_a_id, |&a, &b| lines[a].edge_a_id < lines[b].edge_a_id);
        crate::clipper::libcxx_sort(&mut by_a_id, |&a, &b| lines[a].a_id < lines[b].a_id);
    } else {
        by_edge_a_id.sort_by_key(|&i| lines[i].edge_a_id);
        by_a_id.sort_by_key(|&i| lines[i].a_id);
    }

    // Chain the segments with a greedy algorithm, collect the loops and unclosed polylines.
    // TriangleMeshSlicer.cpp:1080
    let mut it_line_seed: usize = 0;
    loop {
        // take first spare line and start a new loop
        // TriangleMeshSlicer.cpp:1083-1091
        let mut first_line: Option<usize> = None;
        while it_line_seed < lines.len() {
            if lines[it_line_seed].is_seed_candidate() {
                first_line = Some(it_line_seed);
                it_line_seed += 1;
                break;
            }
            it_line_seed += 1;
        }
        let first_idx = match first_line {
            Some(i) => i,
            None => break,
        };
        // TriangleMeshSlicer.cpp:1092
        lines[first_idx].set_skip();
        // TriangleMeshSlicer.cpp:1093-1095
        let mut loop_pts: Vec<Point> = Vec::new();
        loop_pts.push(lines[first_idx].a);
        let mut last_idx = first_idx;

        // TriangleMeshSlicer.cpp:1104
        loop {
            // find a line starting where last one finishes
            // TriangleMeshSlicer.cpp:1106
            let mut next_line: Option<usize> = None;
            // TriangleMeshSlicer.cpp:1107-1118
            let last_edge_b_id = lines[last_idx].edge_b_id;
            if last_edge_b_id != -1 {
                let key = last_edge_b_id;
                if let Some(found) =
                    find_first_unskipped(&by_edge_a_id, lines, key, |l| l.edge_a_id)
                {
                    next_line = Some(found);
                }
            }
            // TriangleMeshSlicer.cpp:1119-1130
            let last_b_id = lines[last_idx].b_id;
            if next_line.is_none() && last_b_id != -1 {
                let key = last_b_id;
                if let Some(found) = find_first_unskipped(&by_a_id, lines, key, |l| l.a_id) {
                    next_line = Some(found);
                }
            }
            // TriangleMeshSlicer.cpp:1131
            if next_line.is_none() {
                // Check whether we closed this loop.
                // TriangleMeshSlicer.cpp:1133-1134
                let first_edge_a_id = lines[first_idx].edge_a_id;
                let first_a_id = lines[first_idx].a_id;
                let last_edge_b_id = lines[last_idx].edge_b_id;
                let last_b_id = lines[last_idx].b_id;
                if (first_edge_a_id != -1 && first_edge_a_id == last_edge_b_id)
                    || (first_a_id != -1 && first_a_id == last_b_id)
                {
                    // The current loop is complete. Add it to the output.
                    // TriangleMeshSlicer.cpp:1136-1137
                    debug_assert!(lines[first_idx].a == lines[last_idx].b);
                    // Orca: The seed point is also a triangle junction. Handle it explicitly because it
                    // is never visited through the next_line branch below when the loop closes.
                    if on_coplanar_edge(&lines[first_idx]) {
                        loop_pts.remove(0);
                    }
                    loops.push(Polygon::from_points(std::mem::take(&mut loop_pts)));
                } else {
                    // This is an open polyline. Add it to the list of open polylines.
                    // TriangleMeshSlicer.cpp:1143-1146
                    loop_pts.push(lines[last_idx].b);
                    open_polylines.push(OpenPolyline::new(
                        IntersectionReference::new(
                            lines[first_idx].a_id,
                            lines[first_idx].edge_a_id,
                        ),
                        IntersectionReference::new(lines[last_idx].b_id, lines[last_idx].edge_b_id),
                        std::mem::take(&mut loop_pts),
                    ));
                }
                break;
            }
            let next_idx = next_line.unwrap();
            // TriangleMeshSlicer.cpp:1155-1158
            debug_assert!(lines[last_idx].b == lines[next_idx].a);
            // Orca: Skip only junctions introduced by triangulating one planar face. Unlike a generic
            // collinearity cleanup, this preserves intentional shallow corners used when comparing
            // adjacent layers for bridges and overhang perimeters.
            if !on_coplanar_edge(&lines[next_idx]) {
                loop_pts.push(lines[next_idx].a);
            }
            last_idx = next_idx;
            lines[next_idx].set_skip();
        }
    }
}

// Helper for the lower_bound/upper_bound + first non-skipped lookup in
// chain_lines_by_triangle_connectivity (TriangleMeshSlicer.cpp:1109-1116, 1121-1128).
fn find_first_unskipped(
    sorted: &[usize],
    lines: &[IntersectionLine],
    key: i32,
    key_fn: impl Fn(&IntersectionLine) -> i32,
) -> Option<usize> {
    // std::lower_bound by key
    let begin = sorted.partition_point(|&i| key_fn(&lines[i]) < key);
    let mut it = begin;
    while it < sorted.len() && key_fn(&lines[sorted[it]]) == key {
        if !lines[sorted[it]].skip() {
            return Some(sorted[it]);
        }
        it += 1;
    }
    None
}

// TriangleMeshSlicer.cpp:1163-1175
fn open_polylines_sorted(open_polylines: &mut [OpenPolyline], update_lengths: bool) -> Vec<usize> {
    let mut out: Vec<usize> = Vec::with_capacity(open_polylines.len());
    for (i, opl) in open_polylines.iter_mut().enumerate() {
        if !opl.consumed {
            if update_lengths {
                opl.length = crate::multi_point::length(&opl.points);
            }
            out.push(i);
        }
    }
    // sort by length descending
    // R941 TMS_CHAIN_LIBCXX_SORT: TriangleMeshSlicer.cpp:1174 `std::sort` (not stable).
    if crate::faithful_gate("TMS_CHAIN_LIBCXX_SORT") {
        crate::clipper::libcxx_sort(&mut out, |&a, &b| open_polylines[a].length > open_polylines[b].length);
    } else {
        out.sort_by(|&a, &b| {
            open_polylines[b]
                .length
                .partial_cmp(&open_polylines[a].length)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
    }
    out
}

// TriangleMeshSlicer.cpp:1179-1273
// called by make_loops() to connect remaining open polylines across shared triangle edges and vertices.
fn chain_open_polylines_exact(
    open_polylines: &mut Vec<OpenPolyline>,
    loops: &mut Polygons,
    try_connect_reversed: bool,
) {
    // Store the end points of open_polylines into vectors sorted.
    // OpenPolylineEnd: (polyline index, start flag). id() = point_id>=0 ? point_id : -edge_id.
    // TriangleMeshSlicer.cpp:1182-1201
    #[derive(Clone, Copy)]
    struct OpenPolylineEnd {
        polyline: usize,
        start: bool,
    }
    let ipref = |opls: &[OpenPolyline], e: OpenPolylineEnd| -> IntersectionReference {
        if e.start {
            opls[e.polyline].start
        } else {
            opls[e.polyline].end
        }
    };
    let id_of = |opls: &[OpenPolyline], e: OpenPolylineEnd| -> i32 {
        let r = ipref(opls, e);
        if r.point_id >= 0 {
            r.point_id
        } else {
            -r.edge_id
        }
    };

    let mut by_id: Vec<OpenPolylineEnd> = Vec::with_capacity(2 * open_polylines.len());
    for (i, opl) in open_polylines.iter().enumerate() {
        if opl.start.point_id != -1 || opl.start.edge_id != -1 {
            by_id.push(OpenPolylineEnd {
                polyline: i,
                start: true,
            });
        }
        if try_connect_reversed && (opl.end.point_id != -1 || opl.end.edge_id != -1) {
            by_id.push(OpenPolylineEnd {
                polyline: i,
                start: false,
            });
        }
    }
    // TriangleMeshSlicer.cpp:1202 `std::sort` (not stable; R941 TMS_CHAIN_LIBCXX_SORT).
    if crate::faithful_gate("TMS_CHAIN_LIBCXX_SORT") {
        crate::clipper::libcxx_sort(&mut by_id, |&a, &b| id_of(open_polylines, a) < id_of(open_polylines, b));
    } else {
        by_id.sort_by_key(|&e| id_of(open_polylines, e));
    }

    // TriangleMeshSlicer.cpp:1204-1210 — find an iterator into by_id for a given end.
    let find_polyline_end = |by_id: &[OpenPolylineEnd],
                             open_polylines: &[OpenPolyline],
                             end: OpenPolylineEnd|
     -> Option<usize> {
        let end_id = id_of(open_polylines, end);
        let mut it = by_id.partition_point(|&e| id_of(open_polylines, e) < end_id);
        while it < by_id.len() && id_of(open_polylines, by_id[it]) == end_id {
            if by_id[it].polyline == end.polyline && by_id[it].start == end.start {
                return Some(it);
            }
            it += 1;
        }
        None
    };

    // Try to connect the loops.
    // TriangleMeshSlicer.cpp:1212
    let sorted_by_length = open_polylines_sorted(open_polylines, false);
    // TriangleMeshSlicer.cpp:1213
    for opl_idx in sorted_by_length {
        if open_polylines[opl_idx].consumed {
            continue;
        }
        // TriangleMeshSlicer.cpp:1216
        open_polylines[opl_idx].consumed = true;
        // TriangleMeshSlicer.cpp:1217 — end(opl, false)
        let mut end = OpenPolylineEnd {
            polyline: opl_idx,
            start: false,
        };
        // TriangleMeshSlicer.cpp:1218
        loop {
            // find a line starting where last one finishes
            // TriangleMeshSlicer.cpp:1220-1226
            let end_id = id_of(open_polylines, end);
            let mut it_next_start =
                by_id.partition_point(|&e| id_of(open_polylines, e) < end_id);
            let mut found: Option<usize> = None;
            while it_next_start < by_id.len()
                && id_of(open_polylines, by_id[it_next_start]) == end_id
            {
                if !open_polylines[by_id[it_next_start].polyline].consumed {
                    found = Some(it_next_start);
                    break;
                }
                it_next_start += 1;
            }
            let it_next_start = match found {
                Some(i) => i,
                None => {
                    // The current loop could not be closed. Unmark the segment.
                    // TriangleMeshSlicer.cpp:1225-1226
                    open_polylines[opl_idx].consumed = false;
                    break;
                }
            };
            // found:
            let next_end = by_id[it_next_start];
            let next_poly = next_end.polyline;
            // Attach this polyline to the end of the initial polyline.
            // TriangleMeshSlicer.cpp:1229-1235
            if next_end.start {
                let pts = open_polylines[next_poly].points.clone();
                open_polylines[opl_idx].points.extend_from_slice(&pts[1..]);
            } else {
                let mut pts = open_polylines[next_poly].points.clone();
                pts.reverse();
                open_polylines[opl_idx].points.extend_from_slice(&pts[1..]);
            }
            // TriangleMeshSlicer.cpp:1236
            open_polylines[opl_idx].length += open_polylines[next_poly].length;
            // Mark the next polyline as consumed.
            // TriangleMeshSlicer.cpp:1238-1240
            open_polylines[next_poly].points.clear();
            open_polylines[next_poly].length = 0.0;
            open_polylines[next_poly].consumed = true;
            if try_connect_reversed {
                // Update the end point lookup structure after the end point of the current polyline was extended.
                // TriangleMeshSlicer.cpp:1244-1249
                let it_end = find_polyline_end(&by_id, open_polylines, end);
                let it_next_end = find_polyline_end(
                    &by_id,
                    open_polylines,
                    OpenPolylineEnd {
                        polyline: next_poly,
                        start: !next_end.start,
                    },
                );
                // Swap the end points of the current and next polyline, but keep the polyline ptr and the start flag.
                // std::swap(opl->end, it_next_end->start ? it_next_end->polyline->start : it_next_end->polyline->end);
                if let Some(it_next_end) = it_next_end {
                    let target = by_id[it_next_end];
                    let new_opl_end = if target.start {
                        open_polylines[target.polyline].start
                    } else {
                        open_polylines[target.polyline].end
                    };
                    let old_opl_end = open_polylines[opl_idx].end;
                    open_polylines[opl_idx].end = new_opl_end;
                    if target.start {
                        open_polylines[target.polyline].start = old_opl_end;
                    } else {
                        open_polylines[target.polyline].end = old_opl_end;
                    }
                    // Swap the positions of OpenPolylineEnd structures in the sorted array.
                    if let Some(it_end) = it_end {
                        by_id.swap(it_end, it_next_end);
                    }
                }
            }
            // Check whether we closed this loop.
            // TriangleMeshSlicer.cpp:1252-1253
            let start_ref = open_polylines[opl_idx].start;
            let end_ref = open_polylines[opl_idx].end;
            if (start_ref.edge_id != -1 && start_ref.edge_id == end_ref.edge_id)
                || (start_ref.point_id != -1 && start_ref.point_id == end_ref.point_id)
            {
                // The current loop is complete. Add it to the output.
                // TriangleMeshSlicer.cpp:1258 — remove the duplicate last point.
                open_polylines[opl_idx].points.pop();
                // TriangleMeshSlicer.cpp:1259
                if open_polylines[opl_idx].points.len() >= 3 {
                    // TriangleMeshSlicer.cpp:1260-1264
                    if try_connect_reversed
                        && Polygon::area_of(&open_polylines[opl_idx].points) < 0.0
                    {
                        open_polylines[opl_idx].points.reverse();
                    }
                    loops.push(Polygon::from_points(std::mem::take(
                        &mut open_polylines[opl_idx].points,
                    )));
                }
                open_polylines[opl_idx].points.clear();
                break;
            }
            // Continue with the current loop.
            end = OpenPolylineEnd {
                polyline: opl_idx,
                start: false,
            };
        }
    }
}

// Point.hpp:378-473 — ClosestPointInRadiusLookup, specialized for OpenPolylineEnd.
// Grid-bucketed spatial lookup over polyline end points.
struct ClosestPointLookup {
    search_radius: i64,
    grid_log2: u32,
    // map: grid cell (x,y) -> list of (polyline index, start flag)
    map: std::collections::HashMap<(i64, i64), Vec<(usize, bool)>>,
}

impl ClosestPointLookup {
    // Point.hpp:381-411
    fn new(search_radius: i64) -> Self {
        // Resolution of a grid, twice the search radius + some epsilon.
        let gridres = 2 * search_radius + 4;
        let mut grid_resolution = gridres;
        let mut grid_log2: u32 = 0;
        if grid_resolution > 32767 {
            grid_resolution >>= 16;
            grid_log2 += 16;
        }
        if grid_resolution > 127 {
            grid_resolution >>= 8;
            grid_log2 += 8;
        }
        if grid_resolution > 7 {
            grid_resolution >>= 4;
            grid_log2 += 4;
        }
        if grid_resolution > 1 {
            grid_resolution >>= 2;
            grid_log2 += 2;
        }
        if grid_resolution > 0 {
            grid_log2 += 1;
        }
        Self {
            search_radius,
            grid_log2,
            map: std::collections::HashMap::new(),
        }
    }

    fn point_of(open_polylines: &[OpenPolyline], value: (usize, bool)) -> Option<Point> {
        // OpenPolylineEndAccessor: consumed -> nullptr.
        let opl = &open_polylines[value.0];
        if opl.consumed {
            None
        } else if value.1 {
            Some(*opl.points.first().unwrap())
        } else {
            Some(*opl.points.last().unwrap())
        }
    }

    // Point.hpp:413-417
    fn insert(&mut self, open_polylines: &[OpenPolyline], value: (usize, bool)) {
        if let Some(pt) = Self::point_of(open_polylines, value) {
            let key = (pt.x >> self.grid_log2, pt.y >> self.grid_log2);
            self.map.entry(key).or_default().push(value);
        }
    }

    // Point.hpp:427-441
    fn erase(&mut self, open_polylines: &[OpenPolyline], value: (usize, bool)) -> bool {
        if let Some(pt) = Self::point_of(open_polylines, value) {
            let key = (pt.x >> self.grid_log2, pt.y >> self.grid_log2);
            if let Some(bucket) = self.map.get_mut(&key) {
                if let Some(pos) = bucket.iter().position(|&v| v == value) {
                    bucket.remove(pos);
                    return true;
                }
            }
        }
        false
    }

    // Point.hpp:444-473 — Return a pair of <value, distance_squared>.
    fn find(&self, open_polylines: &[OpenPolyline], pt: Point) -> (Option<(usize, bool)>, f64) {
        let mut value_min: Option<(usize, bool)> = None;
        let mut dist_min = f64::MAX;
        let grid_resolution: i64 = 1 << self.grid_log2;
        // Round pt to a closest grid_cell corner.
        let grid_corner = (
            (pt.x + (grid_resolution >> 1)) >> self.grid_log2,
            (pt.y + (grid_resolution >> 1)) >> self.grid_log2,
        );
        for neighbor_y in -1..1 {
            for neighbor_x in -1..1 {
                let key = (grid_corner.0 + neighbor_x, grid_corner.1 + neighbor_y);
                if let Some(bucket) = self.map.get(&key) {
                    for &value in bucket {
                        if let Some(pt2) = Self::point_of(open_polylines, value) {
                            let dx = (pt.x - pt2.x) as f64;
                            let dy = (pt.y - pt2.y) as f64;
                            let d2 = dx * dx + dy * dy;
                            if d2 < dist_min {
                                dist_min = d2;
                                value_min = Some(value);
                            }
                        }
                    }
                }
            }
        }
        if value_min.is_some()
            && dist_min < self.search_radius as f64 * self.search_radius as f64
        {
            (value_min, dist_min)
        } else {
            (None, f64::MAX)
        }
    }
}

// TriangleMeshSlicer.cpp:1278-1381
// called by make_loops() to connect remaining open polylines across shared triangle edges and vertices,
// possibly closing small gaps.
fn chain_open_polylines_close_gaps(
    open_polylines: &mut Vec<OpenPolyline>,
    loops: &mut Polygons,
    max_gap: f64,
    try_connect_reversed: bool,
) {
    // TriangleMeshSlicer.cpp:1280
    let max_gap_scaled = crate::scaled(max_gap);

    // Sort the open polylines by their length, update lengths, return only not yet consumed.
    // TriangleMeshSlicer.cpp:1284
    let sorted_by_length = open_polylines_sorted(open_polylines, true);

    // Store the end points of open_polylines into ClosestPointInRadiusLookup.
    // TriangleMeshSlicer.cpp:1299-1304
    let mut closest_end_point_lookup = ClosestPointLookup::new(max_gap_scaled);
    for &opl in &sorted_by_length {
        closest_end_point_lookup.insert(open_polylines, (opl, true));
        if try_connect_reversed {
            closest_end_point_lookup.insert(open_polylines, (opl, false));
        }
    }
    // Try to connect the loops.
    // TriangleMeshSlicer.cpp:1306
    for opl_idx in sorted_by_length {
        if open_polylines[opl_idx].consumed {
            continue;
        }
        // TriangleMeshSlicer.cpp:1309-1313
        if try_connect_reversed {
            // The end point of this polyline will be modified, remove it.
            closest_end_point_lookup.erase(open_polylines, (opl_idx, false));
        }
        open_polylines[opl_idx].consumed = true;
        // TriangleMeshSlicer.cpp:1314
        let mut n_segments_joined: usize = 1;
        loop {
            // Find a line starting where last one finishes.
            // TriangleMeshSlicer.cpp:1317-1318
            let end_point = *open_polylines[opl_idx].points.last().unwrap();
            let (next_start, next_dist) = closest_end_point_lookup.find(open_polylines, end_point);
            // Check whether we closed this loop.
            // TriangleMeshSlicer.cpp:1320-1321
            let front = *open_polylines[opl_idx].points.first().unwrap();
            let back = *open_polylines[opl_idx].points.last().unwrap();
            let dx = (back.x - front.x) as f64;
            let dy = (back.y - front.y) as f64;
            let current_loop_closing_distance2 = dx * dx + dy * dy;
            let mut loop_closed = current_loop_closing_distance2
                < max_gap_scaled as f64 * max_gap_scaled as f64;
            // TriangleMeshSlicer.cpp:1322-1326
            if next_start.is_some() && loop_closed && current_loop_closing_distance2 < next_dist {
                loop_closed = current_loop_closing_distance2.sqrt()
                    < 0.3 * crate::multi_point::length(&open_polylines[opl_idx].points);
            }
            // TriangleMeshSlicer.cpp:1327
            if loop_closed {
                // Remove the start point of the current polyline from the lookup.
                // TriangleMeshSlicer.cpp:1330-1331
                open_polylines[opl_idx].consumed = false;
                closest_end_point_lookup.erase(open_polylines, (opl_idx, true));
                // TriangleMeshSlicer.cpp:1332-1337
                if current_loop_closing_distance2 == 0.0 {
                    // Remove the duplicate last point.
                    open_polylines[opl_idx].points.pop();
                } else {
                    // The end points are different, keep both of them.
                }
                // TriangleMeshSlicer.cpp:1338
                if open_polylines[opl_idx].points.len() >= 3 {
                    // TriangleMeshSlicer.cpp:1339-1343
                    if try_connect_reversed
                        && n_segments_joined > 1
                        && Polygon::area_of(&open_polylines[opl_idx].points) < 0.0
                    {
                        open_polylines[opl_idx].points.reverse();
                    }
                    loops.push(Polygon::from_points(std::mem::take(
                        &mut open_polylines[opl_idx].points,
                    )));
                }
                open_polylines[opl_idx].points.clear();
                open_polylines[opl_idx].consumed = true;
                break;
            }
            // TriangleMeshSlicer.cpp:1350
            let next_start = match next_start {
                Some(v) => v,
                None => {
                    // The current loop could not be closed. Unmark the segment.
                    // TriangleMeshSlicer.cpp:1352-1355
                    open_polylines[opl_idx].consumed = false;
                    if try_connect_reversed {
                        closest_end_point_lookup.insert(open_polylines, (opl_idx, false));
                    }
                    break;
                }
            };
            // Attach this polyline to the end of the initial polyline.
            // TriangleMeshSlicer.cpp:1358-1369
            let next_poly = next_start.0;
            let back = *open_polylines[opl_idx].points.last().unwrap();
            if next_start.1 {
                let pts = open_polylines[next_poly].points.clone();
                let mut start = 0usize;
                if pts.first() == Some(&back) {
                    start = 1;
                }
                open_polylines[opl_idx].points.extend_from_slice(&pts[start..]);
            } else {
                let mut pts = open_polylines[next_poly].points.clone();
                pts.reverse();
                let mut start = 0usize;
                if pts.first() == Some(&back) {
                    start = 1;
                }
                open_polylines[opl_idx].points.extend_from_slice(&pts[start..]);
            }
            // TriangleMeshSlicer.cpp:1370
            n_segments_joined += 1;
            // Remove the end points of the consumed polyline segment from the lookup.
            // TriangleMeshSlicer.cpp:1372-1377
            closest_end_point_lookup.erase(open_polylines, (next_poly, true));
            if try_connect_reversed {
                closest_end_point_lookup.erase(open_polylines, (next_poly, false));
            }
            open_polylines[next_poly].points.clear();
            open_polylines[next_poly].consumed = true;
            // Continue with the current loop.
        }
    }
}

// TriangleMeshSlicer.cpp:1383-1481
fn make_loops_single(lines: &mut IntersectionLines, coplanar_edges: &[bool]) -> Polygons {
    let mut loops: Polygons = Polygons::new();

    // TriangleMeshSlicer.cpp:1414-1415
    let mut open_polylines: Vec<OpenPolyline> = Vec::new();
    chain_lines_by_triangle_connectivity(lines, coplanar_edges, &mut loops, &mut open_polylines);

    // Now process the open polylines.
    // Do it in two rounds, first try to connect in the same direction only,
    // then try to connect the open polylines in reversed order as well.
    // TriangleMeshSlicer.cpp:1431-1432
    chain_open_polylines_exact(&mut open_polylines, &mut loops, false);
    chain_open_polylines_exact(&mut open_polylines, &mut loops, true);

    // Try to close gaps.
    // TriangleMeshSlicer.cpp:1459-1461
    let max_gap = 2.0; //mm
    chain_open_polylines_close_gaps(&mut open_polylines, &mut loops, max_gap, false);
    chain_open_polylines_close_gaps(&mut open_polylines, &mut loops, max_gap, true);

    loops
}

// TriangleMeshSlicer.cpp:1483-1533 — vector-of-layers make_loops, applying SlicingMode.
fn make_loops_layers(
    lines: &mut [IntersectionLines],
    coplanar_edges: &[bool],
    params: &MeshSlicingParams,
    throw_on_cancel: &dyn Fn(),
) -> Vec<Polygons> {
    // TriangleMeshSlicer.cpp:1490-1491
    // TriangleMeshSlicer.cpp:1492 — tbb::parallel_for, restored via rayon (R398).
    // Each layer's loops are assembled independently: make_loops_single mutates
    // only lines[line_idx] and the result is written only to layers[line_idx], so
    // the parallel map is byte-identical to the serial loop. throw_on_cancel is a
    // &dyn Fn() (not Sync) and all callers pass a no-op → checked once here.
    throw_on_cancel();
    use rayon::prelude::*;
    let layers: Vec<Polygons> = lines
        .par_iter_mut()
        .enumerate()
        .map(|(line_idx, layer_lines)| {
        // TriangleMeshSlicer.cpp:1499-1500
        let polygons = make_loops_single(layer_lines, coplanar_edges);
        let mut polygons = polygons;


        // TriangleMeshSlicer.cpp:1502
        let this_mode = if line_idx < params.slicing_mode_normal_below_layer {
            params.mode_below
        } else {
            params.mode
        };
        if !polygons.is_empty() {
            if this_mode == SlicingMode::Positive {
                // Reorient all loops to be CCW.
                // TriangleMeshSlicer.cpp:1506-1507
                for p in polygons.iter_mut() {
                    p.make_counter_clockwise();
                }
            } else if this_mode == SlicingMode::PositiveLargestContour {
                // Keep just the largest polygon, make it CCW.
                // TriangleMeshSlicer.cpp:1511-1525
                let mut max_area = 0.0_f64;
                let mut max_area_idx: Option<usize> = None;
                for (i, p) in polygons.iter().enumerate() {
                    let a = p.area();
                    if a.abs() > max_area.abs() {
                        max_area = a;
                        max_area_idx = Some(i);
                    }
                }
                debug_assert!(max_area_idx.is_some());
                if let Some(idx) = max_area_idx {
                    if max_area < 0.0 {
                        polygons[idx].reverse();
                    }
                    let p = std::mem::replace(&mut polygons[idx], Polygon::from_points(Vec::new()));
                    polygons.clear();
                    polygons.push(p);
                }
            }
        }
        polygons
        })
        .collect();
    layers
}

// TriangleMeshSlicer.cpp:1663-1736
// Used to cut the mesh into two halves.
#[allow(dead_code)]
fn make_expolygons_simple(lines: &mut IntersectionLines) -> ExPolygons {
    let mut slices: ExPolygons = ExPolygons::new();
    let mut holes: Polygons = Polygons::new();

    // TriangleMeshSlicer.cpp:1669-1673
    for loop_poly in make_loops_single(lines, &[]) {
        if loop_poly.area() >= 0.0 {
            slices.push(ExPolygon::new(loop_poly));
        } else {
            holes.push(loop_poly);
        }
    }

    // If there are holes, then there should also be outer contours.
    // TriangleMeshSlicer.cpp:1676
    debug_assert!(holes.is_empty() || !slices.is_empty());
    if !slices.is_empty() {
        // Assign holes to outer contours.
        // TriangleMeshSlicer.cpp:1680-1698
        for hole in holes {
            // Find an outer contour to a hole.
            let mut slice_idx: i32 = -1;
            let mut current_contour_area = f64::MAX;
            for (i, slice) in slices.iter().enumerate() {
                if slice.contour.contains(&hole.points[0]) {
                    let area = slice.contour.area();
                    if area < current_contour_area {
                        slice_idx = i as i32;
                        current_contour_area = area;
                    }
                }
            }
            if slice_idx == -1 {
                // Ignore this hole.
                continue;
            }
            slices[slice_idx as usize].holes.push(hole);
        }
    }

    slices
}

// TriangleMeshSlicer.cpp:1738-1824
// Build ExPolygons from raw loops.
//
// FIDELITY-NOTE(F1): the crate's geo-based Clipper layer does not expose
// `ClipperLib::union_ex(loops, fill_type)` with a selectable fill rule (EvenOdd/
// Positive/NonZero). We use `union_polygons_ex` (NonZero-like) regardless of
// `fill_type`; the default Regular/NonZero path matches. The closing-offset
// branch structure (offset_out / offset_in) below mirrors the C++ exactly,
// using `offset_expolygons` (jtMiter == C++ DefaultJoinType) and the same
// `offset2_ex(out, in)` order (grow then shrink) — geo-clipper offset is an
// approximation of ClipperLib's at coord_t precision.
fn make_expolygons(
    loops: &[Polygon],
    closing_radius: f32,
    extra_offset: f32,
    fill_type: ClipperPolyFillType,
    slices: &mut ExPolygons,
) {
    use crate::clipper_utils::{offset_expolygons, OffsetJoinType};

    // TriangleMeshSlicer.cpp:1793
    debug_assert!(closing_radius >= 0.0);
    // Allowing negative extra_offset for shrinking a contour.
    // TriangleMeshSlicer.cpp:1796-1804
    // UNIT-NOTE: C++ uses ClipperLib in SCALED coords, so it offsets by
    // `scale_(closing_radius)`. This crate's `offset_expolygons` (geo-clipper)
    // operates in UNSCALED (mm) space — it `unscale()`s the polygon coords and
    // passes the delta through verbatim (see clipper_utils.rs:85,108). The
    // faithful equivalent therefore passes the radius in mm, NOT scaled (a
    // `scale()` here would offset by ~radius*100000 mm and collapse the slice).
    let offset_out: f64;
    let offset_in: f64;
    if closing_radius >= extra_offset {
        offset_out = closing_radius as f64;
        offset_in = -((closing_radius - extra_offset) as f64);
    } else {
        offset_out = extra_offset as f64;
        offset_in = 0.0;
    }

    // union_ex(loops, fill_type) (TriangleMeshSlicer.cpp:1819-1823).
    // F1_UNION (R84, gated): route the slice-stage union through the vertex-exact
    // vendored ClipperLib (clipper-z-sys @ native 1e5) instead of geo-clipper @
    // scale-1000 which re-quantizes the slice coords to a coarse grid (R83 residual
    // blocking slice byte-match). fill_type maps the slicing mode (NonZero default).
    let mut unioned = if crate::faithful_gate("F1_UNION") {
        let ft = match fill_type {
            ClipperPolyFillType::EvenOdd => 0,
            ClipperPolyFillType::NonZero => 1,
            ClipperPolyFillType::Positive => 2,
        };
        crate::clipper_utils::union_ex_clib(loops, ft)
    } else {
        crate::clipper_utils::union_polygons_ex(loops)
    };
    // TriangleMeshSlicer.cpp:1934-1935 `if (offset_out > 0 && offset_in < 0) remove_short_backtracks(unioned,
    // closing_radius);` before the closing. R923, behind SLICER_CLOSING_PIN (SLICER_CLOSING_PIN=0: without it,
    // as before R923). Bambu Studio's alone ([`crate::engine::Engine::triangle_mesh_slicer_removes_short_backtracks`]).
    if offset_out > 0.0
        && offset_in < 0.0
        && crate::faithful_gate("SLICER_CLOSING_PIN")
        && crate::engine::engine().triangle_mesh_slicer_removes_short_backtracks()
    {
        remove_short_backtracks(&mut unioned, closing_radius);
    }

    // append to the supplied collection.
    // TriangleMeshSlicer.cpp:1819-1823
    let result = if offset_out > 0.0 && offset_in < 0.0 {
        // offset2_ex(union, offset_out, offset_in): grow by out, then shrink by |in|.
        // R96 (gated F1_UNION): route the close through the vertex-exact ClipperLib
        // offset2_ex @1e5 (clipper-z-sys) so it byte-matches C++; the default path
        // keeps geo-clipper (scale-1000).
        if crate::faithful_gate("F1_UNION") {
            crate::clipper_utils::offset2_ex_clib(
                &unioned,
                offset_out,
                offset_in,
                OffsetJoinType::Miter,
            )
        } else {
            let grown = offset_expolygons(&unioned, offset_out, OffsetJoinType::Miter);
            offset_expolygons(&grown, offset_in, OffsetJoinType::Miter)
        }
    } else if offset_out > 0.0 {
        offset_expolygons(&unioned, offset_out, OffsetJoinType::Miter)
    } else if offset_in < 0.0 {
        offset_expolygons(&unioned, offset_in, OffsetJoinType::Miter)
    } else {
        unioned
    };
    slices.extend(result);
}

/// TriangleMeshSlicer.cpp:1789-1830 `static bool remove_short_backtracks(Polygon &polygon, coord_t max_path_length,
/// coord_t endpoint_tolerance)`: a path of 2 to 8 edges no longer than `max_path_length` that comes back to within
/// `endpoint_tolerance` of its start is cut out, the start point kept. `coord_t` is `int32_t` at the pin.
/// The two `norm()`s are of integer differences: the ones that can pass the two comparisons are exact in a
/// double whether the sum of squares is fused or not.
fn remove_short_backtracks_polygon(polygon: &mut Polygon, max_path_length: i32, endpoint_tolerance: i32) -> bool {
    RemoveShortBacktracks::remove_short_backtracks(polygon, max_path_length, endpoint_tolerance)
}

/// The `Polygon` overload of `remove_short_backtracks` (TriangleMeshSlicer.cpp:1790-1830) under the C++ name; the
/// `ExPolygons` overload (1832-1850) is the free function [`remove_short_backtracks`].
trait RemoveShortBacktracks {
    fn remove_short_backtracks(&mut self, max_path_length: i32, endpoint_tolerance: i32) -> bool;
}

// TriangleMeshSlicer.cpp:1790-1830
// static bool remove_short_backtracks(Polygon &polygon, coord_t max_path_length, coord_t endpoint_tolerance)
// Verified through the ExPolygons overload by tests/tree_support_3d_native_parity.rs (slice_mesh_ex).
impl RemoveShortBacktracks for Polygon {
    fn remove_short_backtracks(&mut self, max_path_length: i32, endpoint_tolerance: i32) -> bool {
    let polygon = self;
    const MAX_EDGES: usize = 8;
    let norm = |a: &Point, b: &Point| -> f64 {
        let dx = (a.x - b.x) as f64;
        let dy = (a.y - b.y) as f64;
        (dx * dx + dy * dy).sqrt()
    };
    let mut removed = false;
    let mut changed = true;

    while changed && polygon.points.len() >= 4 {
        changed = false;
        let n = polygon.points.len();

        let mut start_idx = 0usize;
        while start_idx < n && !changed {
            let mut path_length = 0.0f64;
            let mut prev_idx = start_idx;

            let mut edge_count = 1usize;
            while edge_count <= MAX_EDGES.min(n - 1) {
                let end_idx = (start_idx + edge_count) % n;
                path_length += norm(&polygon.points[end_idx], &polygon.points[prev_idx]);
                if path_length > max_path_length as f64 {
                    break;
                }

                if edge_count >= 2
                    && n - edge_count >= 3
                    && norm(&polygon.points[end_idx], &polygon.points[start_idx]) <= endpoint_tolerance as f64
                {
                    // Keep the start point and remove the short path through the near-duplicate end point.
                    if start_idx < end_idx {
                        polygon.points.drain(start_idx + 1..end_idx + 1);
                    } else {
                        let kept: Vec<Point> = polygon.points[end_idx + 1..start_idx + 1].to_vec();
                        polygon.points = kept;
                    }
                    removed = true;
                    changed = true;
                    break;
                }

                prev_idx = end_idx;
                edge_count += 1;
            }
            start_idx += 1;
        }
    }

    removed
    }
}

/// TriangleMeshSlicer.cpp:1832-1850 `static bool remove_short_backtracks(ExPolygons &expolygons, float
/// closing_radius)`. `scale_(v)` is `v / SCALING_FACTOR` in double, stored into the `int32_t` `coord_t` by
/// truncation.
fn remove_short_backtracks(expolygons: &mut ExPolygons, closing_radius: f32) -> bool {
    let sf = crate::libslic3r::scaling_factor();
    // std::min<coord_t>(scale_(0.002), coord_t(scale_(closing_radius) * 0.05))
    let max_path_length: i32 = ((0.002_f64 / sf) as i32).min(((closing_radius as f64 / sf) * 0.05) as i32);
    if max_path_length <= 0 {
        return false;
    }

    // std::min<coord_t>(scale_(0.0001), std::max<coord_t>(1, max_path_length / 20))
    let endpoint_tolerance: i32 = ((0.0001_f64 / sf) as i32).min(1.max(max_path_length / 20));
    let mut removed = false;

    for expolygon in expolygons.iter_mut() {
        removed |= remove_short_backtracks_polygon(&mut expolygon.contour, max_path_length, endpoint_tolerance);
        for hole in expolygon.holes.iter_mut() {
            removed |= remove_short_backtracks_polygon(hole, max_path_length, endpoint_tolerance);
        }
    }

    removed
}

// ClipperLib::PolyFillType (recorded for fidelity; behavior NonZero-only here).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ClipperPolyFillType {
    EvenOdd,
    NonZero,
    Positive,
}

// TriangleMeshSlicer.hpp:11-36
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SlicingMode {
    // Regular slicing, maintain all contours and their orientation.
    Regular,
    // For slicing 3DLabPrints plane models.
    EvenOdd,
    // Maintain all contours, orient all contours CCW.
    Positive,
    // Orient all contours CCW and keep only the contour with the largest area.
    PositiveLargestContour,
}

// TriangleMeshSlicer.hpp:11-36
#[derive(Clone, Debug)]
pub struct MeshSlicingParams {
    pub mode: SlicingMode,
    // For vase mode: below this layer a different slicing mode will be used.
    pub slicing_mode_normal_below_layer: usize,
    // Mode to apply below slicing_mode_normal_below_layer.
    pub mode_below: SlicingMode,
    // NOTE: Transform3d trafo is not threaded through here yet (identity only).
    // R85 slice-frame centering (mm, unscaled): the C++ `trafo_centered` XY
    // center_offset applied INSIDE the fused f32 slice-time transform
    // (make_trafo_for_slicing). (0,0) = no centering (raw frame, historic default).
    // When set, the per-vertex scale is the fused f32 matmul
    //   v_xy = f32(s) * (v_xy - center_offset)   [s = 1/SCALING_FACTOR]
    // matching transform_mesh_vertices_for_slicing's non-identity path
    // (TriangleMeshSlicer.cpp:1853-1860). Z untouched (R65 preserved).
    pub center_offset: (f64, f64),
    /// R805 — exact per-volume slicing transform (trafo_centered * volume matrix, 4x4
    /// row-major f64) applied by the Eigen shim to VOLUME-LOCAL vertices; when set,
    /// the FRAME_UNIFY bbox derivation and center_offset are bypassed.
    pub frame_trafo: Option<[f64; 16]>,
}

impl Default for MeshSlicingParams {
    // TriangleMeshSlicer.hpp:28-35 — defaults.
    fn default() -> Self {
        Self {
            mode: SlicingMode::Regular,
            slicing_mode_normal_below_layer: 0,
            mode_below: SlicingMode::Regular,
            center_offset: (0.0, 0.0),
            frame_trafo: None,
        }
    }
}

// TriangleMeshSlicer.hpp:38-47
#[derive(Clone, Debug)]
pub struct MeshSlicingParamsEx {
    pub base: MeshSlicingParams,
    // Morphological closing operation when creating output expolygons, unscaled.
    pub closing_radius: f32,
    // Positive offset applied when creating output expolygons, unscaled.
    pub extra_offset: f32,
    // Resolution for contour simplification, unscaled. 0 = don't simplify.
    pub resolution: f64,
    // R85 slice-frame centering (mm): the trafo_centered XY center_offset applied
    // in the fused f32 slice transform. (0,0) = raw frame (historic default).
    pub center_offset: (f64, f64),
}

impl Default for MeshSlicingParamsEx {
    fn default() -> Self {
        Self {
            base: MeshSlicingParams::default(),
            closing_radius: 0.0,
            extra_offset: 0.0,
            resolution: 0.0,
            center_offset: (0.0, 0.0),
        }
    }
}

// TriangleMeshSlicer.cpp:1864-1938 (identity-trafo path only)
// `std::vector<Polygons> slice_mesh(...)`.
fn slice_mesh_its(
    mesh: &indexed_triangle_set,
    // Unscaled Zs
    zs: &[f32],
    params: &MeshSlicingParams,
    throw_on_cancel: &dyn Fn(),
) -> Vec<Polygons> {
    let lines;
    let coplanar;
    {
        // TriangleMeshSlicer.cpp:1880
        let face_edge_ids = its_face_edge_ids(mesh);
        // TriangleMeshSlicer.cpp:1885 / 1894-1896.
        // R86: when params.center_offset != 0, slice through C++'s exact
        // make_trafo_for_slicing fused f32 transform via the EIGEN FFI SHIM (calls
        // the real Eigen `Affine3f * Vector3f` → bit-exact, sidesteps the pure-rust
        // 1-ULP wall of R85). Z untouched by the transform (linear row2=(0,0,1),
        // trans=0 → z passes through bit-exact) → R65 preserved. (0,0) = historic
        // identity path (v.x*=s, v.y*=s).
        let (cx, cy) = params.center_offset;
        let scaled_vertices: Vec<StlVertex> = if let (true, Some(t16)) = (crate::faithful_gate("FRAME_UNIFY"), params.frame_trafo) {
            // R805 — Majora: the main volume carries a real 3D rotation
            // (R785), which native applies INSIDE the f32 slicing transform
            // (make_trafo_for_slicing(trafo_centered * get_matrix)). Slicing the
            // pre-placed f64 mesh reproduced 55% of the slice points 1 unit off
            // (layer 100: 714/1,293). Apply the exact composed trafo to the raw
            // volume-local vertices through the Eigen shim instead (voff = 0).
            coplanar = coplanar_edges(mesh, &face_edge_ids, &t16);
            let mut flat_in: Vec<f32> = Vec::with_capacity(mesh.vertices.len() * 3);
            for p in &mesh.vertices {
                flat_in.push(p.x);
                flat_in.push(p.y);
                flat_in.push(p.z);
            }
            let flat_out = transform_verts_unified(
                &t16,
                crate::libslic3r::scaling_factor(),
                (0.0, 0.0, 0.0),
                &flat_in,
            );
            flat_out
                .chunks_exact(3)
                .map(|c| StlVertex::new(c[0], c[1], c[2]))
                .collect()
        } else if crate::faithful_gate("FRAME_UNIFY") {
            // R87 frame-unification (GENERALIZED, R386): slice rust's PLACED verts
            // through C++'s exact `params2.trafo` after subtracting the volume offset,
            // via the Eigen shim (bit-exact, R85 1-ULP wall). Derived from the mesh bbox
            // for the single-volume CLI object instead of the benchy dump:
            //   C++ stores the ModelVolume mesh centered on its bbox; volume.get_matrix()
            //   translates it back (= +bbox_center), and trafo_centered() (Print.hpp:376)
            //   subtracts the XY center. So
            //     voff (volume.get_matrix translation) = mesh bbox center (x,y,z), and
            //     params2.trafo = trafo_centered() * get_matrix()
            //                   = translate(-cx,-cy,0) * translate(cx,cy,cz)
            //                   = translate(0, 0, center_z)   [XY cancels exactly in f64].
            //   The Z term forces the f32 (v.z - cz)+cz round trip that reproduces C++'s
            //   on-plane slice quantization (the benchy cabin floor, R63-R65); XY nets to
            //   the same -center shift SLICE_CENTER applies (so the painted lines, which
            //   are centered by the MMS center_offset thread, stay aligned).
            // "XY cancels" holds only in exact arithmetic — see the residue derivation
            // below; for benchy it reproduces the dumped trafo16 X≈8.39e-08 exactly
            // (0.82450008392 - 0.82450), and the whole chain matches the old hardcode
            // byte-for-byte on the emitted gcode.
            let (mut xlo, mut ylo, mut zlo) = (f32::MAX, f32::MAX, f32::MAX);
            let (mut xhi, mut yhi, mut zhi) = (f32::MIN, f32::MIN, f32::MIN);
            for p in &mesh.vertices {
                xlo = xlo.min(p.x);
                xhi = xhi.max(p.x);
                ylo = ylo.min(p.y);
                yhi = yhi.max(p.y);
                zlo = zlo.min(p.z);
                zhi = zhi.max(p.z);
            }
            // Bbox center computed in f32 (matches C++'s f32 volume-centering), widened
            // to f64 for the trafo/voff the shim consumes.
            let center_x = ((xlo + xhi) * 0.5) as f64;
            let center_y = ((ylo + yhi) * 0.5) as f64;
            let center_z = ((zlo + zhi) * 0.5) as f64;
            // params2.trafo.translation.xy is NOT exactly zero: trafo_centered()
            // pretranslates by -unscale(new_scale(center)) (Print.hpp:376) while
            // get_matrix() carries the raw center, so the XY term is the scaled-grid
            // quantization residue `center - unscale(new_scale(center))`. C++ new_scale
            // is coord_t(mm / SCALING_FACTOR) — a truncating cast, SCALING_FACTOR = 1e-5
            // (libslic3r convention, so `mm / sf`, NOT `mm * sf`). (This ~8e-8 mm residue
            // is sub-grid but flips slice-plane rounding on boundary verts; dropping it
            // diverged benchy by 1273 lines.)
            let sf = crate::libslic3r::scaling_factor();
            let quantize = |v: f64| -> f64 { ((v / sf) as i64) as f64 * sf };
            let res_x = center_x - quantize(center_x);
            let res_y = center_y - quantize(center_y);
            let trafo16: [f64; 16] = [
                1.0, 0.0, 0.0, res_x,
                0.0, 1.0, 0.0, res_y,
                0.0, 0.0, 1.0, center_z,
                0.0, 0.0, 0.0, 1.0,
            ];
            let voff = (center_x, center_y, center_z);
            coplanar = if crate::engine::engine().triangle_mesh_slicer_coplanar_edges().is_some() {
                // The mesh of the ModelVolume, centered on its bbox.
                let (ox, oy, oz) = (voff.0 as f32, voff.1 as f32, voff.2 as f32);
                let local = indexed_triangle_set {
                    vertices: mesh.vertices.iter().map(|p| StlVertex::new(p.x - ox, p.y - oy, p.z - oz)).collect(),
                    indices: mesh.indices.clone(),
                    ..Default::default()
                };
                coplanar_edges(&local, &face_edge_ids, &trafo16)
            } else {
                Vec::new()
            };
            let mut flat_in: Vec<f32> = Vec::with_capacity(mesh.vertices.len() * 3);
            for p in &mesh.vertices {
                flat_in.push(p.x);
                flat_in.push(p.y);
                flat_in.push(p.z);
            }
            let flat_out = transform_verts_unified(
                &trafo16,
                crate::libslic3r::scaling_factor(),
                voff,
                &flat_in,
            );
            flat_out
                .chunks_exact(3)
                .map(|c| StlVertex::new(c[0], c[1], c[2]))
                .collect()
        } else if cx != 0.0 || cy != 0.0 {
            coplanar = coplanar_edges(mesh, &face_edge_ids, &TRAFO16_IDENTITY);
            // Flatten verts (x,y,z interleaved f32) for the shim.
            let mut flat_in: Vec<f32> = Vec::with_capacity(mesh.vertices.len() * 3);
            for p in &mesh.vertices {
                flat_in.push(p.x);
                flat_in.push(p.y);
                flat_in.push(p.z);
            }
            let flat_out = transform_verts_for_slicing(
                crate::libslic3r::scaling_factor(),
                cx,
                cy,
                &flat_in,
            );
            flat_out
                .chunks_exact(3)
                .map(|c| StlVertex::new(c[0], c[1], c[2]))
                .collect()
        } else if zs.len() > 1 && crate::faithful_gate("SLICER_SCALE_MUL") {
            // TriangleMeshSlicer.cpp:2010-2015 with :1958-1971: for more than one z the pin copies the vertices
            // through transform_mesh_vertices_for_slicing(), which for the identity MULTIPLIES x and y by
            // `float(s)`, `s = 1. / SCALING_FACTOR` (:1962, :1968-1969); only for a single z it divides by
            // `float(SCALING_FACTOR)` (`scaled<float>`, :2003). The two differ in the last bit of the float.
            // Same expression as `slice_mesh_its_identity` below, which the 'slice_mesh' lines of
            // tests/tree_support_3d_native_parity.rs compare with the pin. SLICER_SCALE_MUL=0: the division.
            let s: f32 = (1. / crate::libslic3r::scaling_factor()) as f32;
            coplanar = coplanar_edges(mesh, &face_edge_ids, &TRAFO16_IDENTITY);
            mesh.vertices
                .iter()
                .map(|p| StlVertex::new(p.x * s, p.y * s, p.z))
                .collect()
        } else {
            coplanar = coplanar_edges(mesh, &face_edge_ids, &TRAFO16_IDENTITY);
            mesh.vertices
                .iter()
                .map(|p| StlVertex::new(scaled_f32(p.x), scaled_f32(p.y), p.z))
                .collect()
        };
        // TriangleMeshSlicer.cpp:1884 / 1894
        lines = slice_make_lines(&scaled_vertices, &|p: &StlVertex| *p, &mesh.indices, &face_edge_ids, zs, throw_on_cancel);
    }

    // TriangleMeshSlicer.cpp:1900
    throw_on_cancel();

    // TriangleMeshSlicer.cpp:1902
    let mut lines = lines;
    make_loops_layers(&mut lines, &coplanar, params, throw_on_cancel)
}

fn slice_facet_intersection_fma() -> bool {
    static G: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *G.get_or_init(|| crate::faithful_gate("SLICE_FACET_INTERSECTION_FMA"))
}

/// TriangleMeshSlicer.cpp 277-278 before the floor: `double(b->x()) + (double(a->x()) - double(b->x())) * t + 0.5`.
/// R1043: the engine compiles the product and the first sum fused (measured: `fmla.2d` then `fadd.2d` and
/// `frintm.2d` in its slice_facet), fma(a - b, t, b) + 0.5. Faithful gate SLICE_FACET_INTERSECTION_FMA; =0 the
/// earlier unfused sum. Tested by tests/slice_facet_intersection_native_parity.rs.
#[inline]
pub fn slice_facet_intersection_coord(a: f32, b: f32, t: f64) -> f64 {
    if slice_facet_intersection_fma() {
        (a as f64 - b as f64).mul_add(t, b as f64) + 0.5
    } else {
        b as f64 + (a as f64 - b as f64) * t + 0.5
    }
}

// `scaled<float>(p)` == Tout(v / Tin(SCALING_FACTOR)) (Point.hpp:529): plain f32
// division, NO floor/+0.5 rounding — rounding to coord_t happens later at the
// i64 casts in slice_facet. SCALING_FACTOR = 1e-5 (libslic3r.h:58).
fn scaled_f32(v: f32) -> f32 {
    v / (crate::libslic3r::scaling_factor() as f32)
}

/// TriangleMeshSlicer.cpp:1864-1938 `std::vector<Polygons> slice_mesh(const indexed_triangle_set &mesh, const
/// std::vector<float> &zs, const MeshSlicingParams &params, std::function<void()> throw_on_cancel)` with
/// `params.trafo` the identity (the vertices scaled up in XY, nothing else): a mesh that is already in
/// the frame it is sliced in, as the organic tree supports slice the meshes of their branches
/// (TreeSupport3D.cpp:5706). Added in R922 beside `slice_mesh_its`, whose FRAME_UNIFY arm derives the frame of a
/// model volume from the bounding box of the mesh; nothing else calls it.
pub fn slice_mesh_its_identity(mesh: &indexed_triangle_set, zs: &[f32], params: &MeshSlicingParams, throw_on_cancel: &dyn Fn()) -> Vec<Polygons> {
    // TriangleMeshSlicer.cpp:1880
    let face_edge_ids = its_face_edge_ids(mesh);
    let coplanar = coplanar_edges(mesh, &face_edge_ids, &TRAFO16_IDENTITY);
    let scaled_vertices: Vec<StlVertex> = if zs.len() <= 1 {
        // `Vec3f(scaled<float>(p.x()), scaled<float>(p.y()), p.z())`: a division by `float(SCALING_FACTOR)`.
        mesh.vertices.iter().map(|p| StlVertex::new(scaled_f32(p.x), scaled_f32(p.y), p.z)).collect()
    } else {
        // transform_mesh_vertices_for_slicing() with the identity: `v.x() *= float(s); v.y() *= float(s);` with
        // `s = 1. / SCALING_FACTOR`, a multiplication (the two differ in the last bit of the float).
        let s: f32 = (1. / crate::libslic3r::scaling_factor()) as f32;
        mesh.vertices.iter().map(|p| StlVertex::new(p.x * s, p.y * s, p.z)).collect()
    };
    let mut lines = slice_make_lines(&scaled_vertices, &|p: &StlVertex| *p, &mesh.indices, &face_edge_ids, zs, throw_on_cancel);
    // TriangleMeshSlicer.cpp:1900
    throw_on_cancel();
    // TriangleMeshSlicer.cpp:1902
    make_loops_layers(&mut lines, &coplanar, params, throw_on_cancel)
}

/// TriangleMeshSlicer.cpp:2003-2050 `std::vector<ExPolygons> slice_mesh_ex(const indexed_triangle_set &mesh, const
/// std::vector<float> &zs, const MeshSlicingParamsEx &params, std::function<void()> throw_on_cancel)` with
/// `params.trafo` the identity: `slice_mesh_ex_its` over `slice_mesh_its_identity`, the layers in their order
/// (TreeSupport3D.cpp:4324). Added in R922; nothing else calls it.
pub fn slice_mesh_ex_its_identity(mesh: &indexed_triangle_set, zs: &[f32], params: &MeshSlicingParamsEx, throw_on_cancel: &dyn Fn()) -> Vec<ExPolygons> {
    // TriangleMeshSlicer.cpp:2009-2017
    let layers_p;
    {
        let mut slicing_params = params.base.clone();
        if params.base.mode == SlicingMode::PositiveLargestContour {
            slicing_params.mode = SlicingMode::Positive;
        }
        if params.base.mode_below == SlicingMode::PositiveLargestContour {
            slicing_params.mode_below = SlicingMode::Positive;
        }
        layers_p = slice_mesh_its_identity(mesh, zs, &slicing_params, throw_on_cancel);
    }
    // TriangleMeshSlicer.cpp:2020-2046
    let mut layers: Vec<ExPolygons> = Vec::with_capacity(layers_p.len());
    for layer_id in 0..layers_p.len() {
        throw_on_cancel();
        let this_mode = if layer_id < params.base.slicing_mode_normal_below_layer { params.base.mode_below } else { params.base.mode };
        // TriangleMeshSlicer.cpp:2030-2034
        let fill_type = match this_mode {
            SlicingMode::EvenOdd => ClipperPolyFillType::EvenOdd,
            SlicingMode::PositiveLargestContour => ClipperPolyFillType::Positive,
            _ => ClipperPolyFillType::NonZero,
        };
        let mut expolygons = ExPolygons::new();
        make_expolygons(&layers_p[layer_id], params.closing_radius, params.extra_offset, fill_type, &mut expolygons);
        // TriangleMeshSlicer.cpp:2036-2037
        if this_mode == SlicingMode::PositiveLargestContour {
            crate::geometry::keep_largest_contour_only(&mut expolygons);
        }
        // TriangleMeshSlicer.cpp:2038-2044
        let resolution_scaled = scale(params.resolution) as f64;
        if resolution_scaled != 0.0 {
            let mut simplified = ExPolygons::with_capacity(expolygons.len());
            for ex in &expolygons {
                simplified.extend(expolygon_simplify(ex, resolution_scaled));
            }
            expolygons = simplified;
        }
        layers.push(expolygons);
    }
    layers
}

// TriangleMeshSlicer.cpp:1941-2001 — single-plane slice_mesh.
fn slice_mesh_plane_its(
    mesh: &indexed_triangle_set,
    // Unscaled Z
    plane_z: f32,
    params: &MeshSlicingParams,
) -> Polygons {
    let mut lines: Vec<IntersectionLines> = Vec::new();
    let coplanar;
    {
        // 1) Mark vertices as below or above the slicing plane.
        // TriangleMeshSlicer.cpp:1956-1962 (identity trafo)
        let mut vertex_side: Vec<i8> = vec![0; mesh.vertices.len()];
        for i in 0..mesh.vertices.len() {
            let z = mesh.vertices[i].z;
            let s: i8 = if z < plane_z {
                -1
            } else if z == plane_z {
                0
            } else {
                1
            };
            vertex_side[i] = s;
        }

        // 2) Mark faces crossing the plane.
        // TriangleMeshSlicer.cpp:1974-1978
        let mut face_mask: Vec<bool> = vec![false; mesh.indices.len()];
        for i in 0..mesh.indices.len() {
            let face = &mesh.indices[i];
            let sides = [
                vertex_side[face[0] as usize],
                vertex_side[face[1] as usize],
                vertex_side[face[2] as usize],
            ];
            face_mask[i] = sides[0] * sides[1] <= 0
                || sides[1] * sides[2] <= 0
                || sides[0] * sides[2] <= 0;
        }

        // 3) Calculate face neighbors for just the faces in face_mask.
        // TriangleMeshSlicer.cpp:1982
        let face_edge_ids = crate::triangle_mesh::its_face_edge_ids_mask(mesh, &face_mask);
        // The translation by the centre offset moves every plane alike.
        coplanar = coplanar_edges(mesh, &face_edge_ids, &TRAFO16_IDENTITY);

        // 4) Slice "face_mask" triangles, collect line segments.
        // TriangleMeshSlicer.cpp:1986-1989.
        // R85: when params.center_offset != 0, slice through the FUSED f32
        // make_trafo_for_slicing (transform_mesh_vertices_for_slicing non-identity
        // path, TriangleMeshSlicer.cpp:1853-1860): tf = (trafo_centered.prescale(s)).cast<float>(),
        // v = tf*v. For benchy (no rotation) trafo_centered = Translate(-c_mm), and
        // Eigen prescale PRE-multiplies the scale → t = Scale(s)*Translate(-c_mm) →
        // matrix linear=diag(s,s,1), translation=(-s*cx, -s*cy, 0). Each matrix
        // element is cast f64->f32 ONCE, then v_out = linear_f32*v + translation_f32
        // in f32 (FMA-eligible, matching Eigen's f32 matmul). Z linear=1,trans=0 → Z
        // untouched (R65). The historic identity path stays the (0,0) default.
        let (cx, cy) = params.center_offset;
        let scaled_vertices: Vec<StlVertex> = if cx != 0.0 || cy != 0.0 {
            let s = 1.0f64 / crate::libslic3r::scaling_factor();
            // tf matrix elements (f64 t = Scale(s)*Translate(-c)), cast to f32.
            let lin_x = s as f32; // tf.linear()(0,0)
            let lin_y = s as f32; // tf.linear()(1,1)
            let trans_x = (-(s * cx)) as f32; // tf.translation()(0)
            let trans_y = (-(s * cy)) as f32; // tf.translation()(1)
            mesh.vertices
                .iter()
                .map(|p| {
                    // Eigen f32 Transform*Vector: linear*v + translation (FMA-eligible).
                    let x = lin_x * p.x + trans_x;
                    let y = lin_y * p.y + trans_y;
                    StlVertex::new(x, y, p.z)
                })
                .collect()
        } else {
            mesh.vertices
                .iter()
                .map(|p| StlVertex::new(scaled_f32(p.x), scaled_f32(p.y), p.z))
                .collect()
        };
        let fm = &face_mask;
        lines.push(slice_make_lines_single(
            &scaled_vertices,
            &mesh.indices,
            &face_edge_ids,
            plane_z,
            &|face_idx| fm[face_idx],
        ));
    }

    // 5) Chain the line segments.
    // TriangleMeshSlicer.cpp:1998-2000
    let mut layers = make_loops_layers(&mut lines, &coplanar, params, &|| {});
    debug_assert!(layers.len() == 1);
    layers.remove(0)
}

// ---------------------------------------------------------------------------
// Faithful slice-contour simplification (TriangleMeshSlicer.cpp:2038-2044 →
// ExPolygon::simplify, ExPolygon.cpp:231-256). The C++ slicer simplifies every
// output ExPolygon at `scaled(params.resolution)` (=scaled(0.0025) for benchy,
// PrintObjectSlice.cpp:144). rust omitted it → ~6x more slice vertices → cascades
// to perimeters/fills/gcode (R82). This is the faithful port, gated behind the
// caller passing resolution != 0.
// ---------------------------------------------------------------------------

/// f64 squared distance from `p` to the SEGMENT (a,b). Bit-faithful to
/// `Slic3r::line_alg::distance_to_squared` (Line.hpp:43-69): all arithmetic in
/// f64, t clamped to [0,1], returns the f64 squared norm (NOT re-quantized).
#[inline]
fn dp_distance_to_squared(p: Point, a: Point, b: Point) -> f64 {
    let vx = (b.x - a.x) as f64;
    let vy = (b.y - a.y) as f64;
    let vax = (p.x - a.x) as f64;
    let vay = (p.y - a.y) as f64;
    let l2 = vx * vx + vy * vy;
    if l2 == 0.0 {
        return vax * vax + vay * vay;
    }
    let t = (vax * vx + vay * vy) / l2;
    if t <= 0.0 {
        vax * vax + vay * vay
    } else if t >= 1.0 {
        let dx = (p.x - b.x) as f64;
        let dy = (p.y - b.y) as f64;
        dx * dx + dy * dy
    } else {
        // (t*v - va) squaredNorm
        let ex = t * vx - vax;
        let ey = t * vy - vay;
        ex * ex + ey * ey
    }
}

/// Faithful `MultiPoint::_douglas_peucker` (MultiPoint.cpp:179-225). `tolerance`
/// is ALREADY SCALED (coord units). Preserves C++'s exact keep/drop decisions and
/// emission order (anchor first, then floaters as the stack unwinds).
fn dp_douglas_peucker(pts: &[Point], tolerance: f64) -> Vec<Point> {
    let mut result_pts: Vec<Point> = Vec::new();
    let tolerance_sq = tolerance * tolerance;
    if pts.is_empty() {
        return result_pts;
    }
    let mut anchor_idx: usize = 0;
    let mut floater_idx: usize = pts.len() - 1;
    result_pts.reserve(pts.len());
    result_pts.push(pts[anchor_idx]);
    if anchor_idx != floater_idx {
        let mut dp_stack: Vec<usize> = Vec::with_capacity(pts.len());
        dp_stack.push(floater_idx);
        loop {
            let mut max_dist_sq = 0.0_f64;
            let mut furthest_idx = anchor_idx;
            let mut i = anchor_idx + 1;
            while i < floater_idx {
                let dist_sq = dp_distance_to_squared(pts[i], pts[anchor_idx], pts[floater_idx]);
                if dist_sq > max_dist_sq {
                    max_dist_sq = dist_sq;
                    furthest_idx = i;
                }
                i += 1;
            }
            if max_dist_sq <= tolerance_sq {
                result_pts.push(pts[floater_idx]);
                anchor_idx = floater_idx;
                // dp_stack.back() == floater_idx
                dp_stack.pop();
                match dp_stack.last() {
                    None => break,
                    Some(&top) => floater_idx = top,
                }
            } else {
                floater_idx = furthest_idx;
                dp_stack.push(floater_idx);
            }
        }
    }
    result_pts
}

/// Douglas-Peucker one ring: close (push first to end) → DP(tolerance) → reopen
/// (pop last). Mirrors ExPolygon.cpp:236-249 per-ring handling.
fn dp_simplify_ring(ring: &Polygon, tolerance: f64) -> Polygon {
    if ring.points.is_empty() {
        return Polygon::new();
    }
    let mut closed = ring.points.clone();
    closed.push(closed[0]);
    let mut simplified = dp_douglas_peucker(&closed, tolerance);
    simplified.pop(); // reopen
    Polygon::from_points(simplified)
}

/// Faithful `ExPolygon::simplify(tolerance)` = union_ex(simplify_p(tolerance))
/// (ExPolygon.cpp:231-256). `tolerance` is ALREADY SCALED. simplify_p DP-simplifies
/// each ring then runs `simplify_polygons` (ClipperLib SimplifyPolygons, pftNonZero),
/// then union_ex re-nests into ExPolygons.
/// FIDELITY-NOTE(F1): the simplify_polygons + union_ex steps go through the crate's
/// geo-clipper backend (approximation of ClipperLib at coord precision); the DP
/// reduction is exact.
fn expolygon_simplify(ex: &ExPolygon, tolerance: f64) -> ExPolygons {
    // simplify_p: DP each ring (contour + holes) → Polygons.
    let mut pp: Polygons = Vec::with_capacity(ex.holes.len() + 1);
    pp.push(dp_simplify_ring(&ex.contour, tolerance));
    for hole in &ex.holes {
        pp.push(dp_simplify_ring(hole, tolerance));
    }
    // simplify_polygons(pp) == ClipperLib::SimplifyPolygons(pp, pftNonZero).
    // SLICE_DP_ONLY: skip the geo-clipper simplify_polygons+union_ex (F1 quantizes
    // coords to the 1000-scale grid) and reassemble the DP'd rings directly into
    // one ExPolygon, preserving EXACT integer coords. For clean non-self-
    // intersecting slices this is geometrically equivalent to C++'s
    // SimplifyPolygons+union_ex but bit-faithful in coordinates.
    if std::env::var("SLICE_DP_ONLY").is_ok() {
        let contour = pp.remove(0);
        if contour.points.len() < 3 {
            return ExPolygons::new();
        }
        let holes: Vec<Polygon> = pp.into_iter().filter(|h| h.points.len() >= 3).collect();
        return vec![ExPolygon::with_holes(contour, holes)];
    }
    // F1_UNION (R84/R91): faithful C++ `ExPolygon::simplify` = union_ex(simplify_p(tol)),
    // simplify_p = DP each ring (above) → `simplify_polygons(pp)` (ClipperLib
    // SimplifyPolygons, StrictlySimple=true) → then `union_ex`. R91: the SimplifyPolygons
    // step (StrictlySimple=true) is NOT the same as a plain ctUnion — it retains
    // different vertices; routing through it (not a direct union_ex_clib) is what
    // closes the lslices residual (rust simplify 1368 vs C++ 1528 → match). Both via
    // the vertex-exact vendored ClipperLib (exact i32 coords).
    if crate::faithful_gate("F1_UNION") {
        let simplified = crate::clipper_utils::simplify_polygons_clib(&pp, 1);
        return crate::clipper_utils::union_ex_clib(&simplified, 1);
    }
    let simplified = crate::geometry::polygon::simplify_polygons_clipper(&pp);
    // union_ex(simplified) re-nests contours/holes.
    crate::clipper_utils::union_polygons_ex(&simplified)
}

// TriangleMeshSlicer.cpp:2003-2050
// `std::vector<ExPolygons> slice_mesh_ex(...)`.
pub fn slice_mesh_ex_its(
    mesh: &indexed_triangle_set,
    zs: &[f32],
    params: &MeshSlicingParamsEx,
    throw_on_cancel: &dyn Fn(),
) -> Vec<ExPolygons> {
    // TriangleMeshSlicer.cpp:2009-2017
    let layers_p;
    {
        let mut slicing_params = params.base.clone();
        // R85: thread the slice-frame centering into the per-plane slicer.
        slicing_params.center_offset = params.center_offset;
        if params.base.mode == SlicingMode::PositiveLargestContour {
            slicing_params.mode = SlicingMode::Positive;
        }
        if params.base.mode_below == SlicingMode::PositiveLargestContour {
            slicing_params.mode_below = SlicingMode::Positive;
        }
        layers_p = slice_mesh_its(mesh, zs, &slicing_params, throw_on_cancel);
    }

    // TriangleMeshSlicer.cpp:2020-2046 — tbb::parallel_for, restored via rayon
    // (R396). Each layer's make_expolygons is independent (reads layers_p[id],
    // writes its own output), so the parallel map is byte-identical to the serial
    // loop. throw_on_cancel is a &dyn Fn() (not Sync) and all callers pass a no-op,
    // so it is checked once here rather than per-layer inside the parallel body.
    throw_on_cancel();
    use rayon::prelude::*;
    let layers: Vec<ExPolygons> = (0..layers_p.len())
        .into_par_iter()
        .map(|layer_id| {
        let this_mode = if layer_id < params.base.slicing_mode_normal_below_layer {
            params.base.mode_below
        } else {
            params.base.mode
        };
        // TriangleMeshSlicer.cpp:2030-2034
        let fill_type = match this_mode {
            SlicingMode::EvenOdd => ClipperPolyFillType::EvenOdd,
            SlicingMode::PositiveLargestContour => ClipperPolyFillType::Positive,
            _ => ClipperPolyFillType::NonZero,
        };
        // F2RAW: dump RAW LOOPS (slice_facet/make_loops output) BEFORE union/make_expolygons,
        // at the Benchy cabin-floor layers (z<=0.55 = li 0/1/2). Decides whether the 8 spurious
        // li=1 holes are born here (F2 facet classification) or in the union (F1).
        if std::env::var("F2RAW").is_ok() && zs.get(layer_id).copied().unwrap_or(99.0) < 0.55 {
            let sf = crate::units_per_mm() as f64;
            let sf2 = 1.0 / (sf * sf);
            let loops = &layers_p[layer_id];
            eprintln!(
                "F2RAW RUST li={} z={:.4} nloops={}",
                layer_id,
                zs.get(layer_id).copied().unwrap_or(-1.0),
                loops.len()
            );
            for (k, lp) in loops.iter().enumerate() {
                let a2 = crate::multi_point::area(&lp.points);
                let amm2 = a2.abs() / 2.0 * sf2;
                let (mut xmn, mut ymn, mut xmx, mut ymx) = (i64::MAX, i64::MAX, i64::MIN, i64::MIN);
                for p in &lp.points {
                    xmn = xmn.min(p.x);
                    ymn = ymn.min(p.y);
                    xmx = xmx.max(p.x);
                    ymx = ymx.max(p.y);
                }
                eprintln!(
                    "F2RAW RUST   loop{} npts={} {} area={:.3}mm2 bbox=[{:.2},{:.2}]-[{:.2},{:.2}]",
                    k,
                    lp.points.len(),
                    if a2 > 0.0 { "CCW" } else { "CW " },
                    amm2,
                    xmn as f64 / sf,
                    ymn as f64 / sf,
                    xmx as f64 / sf,
                    ymx as f64 / sf,
                );
            }
        }
        if let Ok(w) = std::env::var("SLICEDUMP_LI") {
            if w.parse::<usize>().ok() == Some(layer_id) {
                use std::fmt::Write as _;
                for (pi, poly) in layers_p[layer_id].iter().enumerate() {
                    let mut o = format!("SLICEDUMP li={} poly={} n={}", layer_id, pi, poly.points.len());
                    for (k, pt) in poly.points.iter().enumerate() { let _ = write!(o, "{}{},{}", if k > 0 { ";" } else { " " }, pt.x(), pt.y()); }
                    eprintln!("{o}");
                }
            }
        }
        let mut expolygons = ExPolygons::new();
        make_expolygons(
            &layers_p[layer_id],
            params.closing_radius,
            params.extra_offset,
            fill_type,
            &mut expolygons,
        );
        // TriangleMeshSlicer.cpp:2036-2037
        if this_mode == SlicingMode::PositiveLargestContour {
            crate::geometry::keep_largest_contour_only(&mut expolygons);
        }
        // Resolution simplification (TriangleMeshSlicer.cpp:2038-2044).
        // C++: auto resolution = scaled<float>(params.resolution);
        //      if (resolution != 0.) { for each ex: append(simplified, ex.simplify(resolution)); }
        // The caller sets params.resolution = print_config.resolution<=0.001 ? 0 : 0.0025
        // (PrintObjectSlice.cpp:144). R82: rust had omitted this → ~6x slice vertices.
        let resolution_scaled = scale(params.resolution) as f64;
        let slicedbg = crate::probe_enabled("SLICEDBG");
        let (mut raw_n, mut raw_pts) = (0usize, 0usize);
        if slicedbg { for ex in &expolygons { raw_n += 1 + ex.holes.len(); raw_pts += ex.contour.points.len() + ex.holes.iter().map(|h| h.points.len()).sum::<usize>(); } }
        if resolution_scaled != 0.0 {
            let mut simplified = ExPolygons::with_capacity(expolygons.len());
            for ex in &expolygons {
                simplified.extend(expolygon_simplify(ex, resolution_scaled));
            }
            expolygons = simplified;
        }
        if slicedbg {
            let (mut sn, mut sp) = (0usize, 0usize);
            for ex in &expolygons { sn += 1 + ex.holes.len(); sp += ex.contour.points.len() + ex.holes.iter().map(|h| h.points.len()).sum::<usize>(); }
            eprintln!("SLICEDBG li={} res={:.3} raw_n={} raw_pts={} n={} pts={} closing={:.4}", layer_id, resolution_scaled, raw_n, raw_pts, sn, sp, params.closing_radius);
        }
        expolygons
        })
        .collect();

    layers
}

// ---------------------------------------------------------------------------
// Public API kept for existing callers (slicer.rs). These build an
// `indexed_triangle_set` view from the crate's `TriangleMesh` and run the
// faithful slicing path above with default (Regular) params.
// ---------------------------------------------------------------------------

fn its_from_triangle_mesh(mesh: &TriangleMesh) -> indexed_triangle_set {
    use crate::normal_utils::{StlTriangleVertexIndices, StlVertex as ItsVertex};
    let vertices: Vec<ItsVertex> = mesh
        .vertices()
        .iter()
        .map(|p| ItsVertex::new(p.x as f32, p.y as f32, p.z as f32))
        .collect();
    let indices: Vec<StlTriangleVertexIndices> = (0..mesh.triangle_count())
        .map(|i| {
            let t = mesh.triangle_indices(i);
            StlTriangleVertexIndices::new(t[0] as i32, t[1] as i32, t[2] as i32)
        })
        .collect();
    indexed_triangle_set { vertices, indices, ..Default::default() }
}

/// Slice a mesh at a single Z height, returning ExPolygons.
/// R704 — [`slice_mesh_at_z`] with the slice-frame XY `center_offset` applied,
/// so a second mesh can be sliced into the SAME frame as the object's layers.
/// The offset enters the fused f32 transform exactly as in the multi-Z path
/// (`v_xy = f32(s) * (v_xy - center_offset)`).
/// R804 — [`slice_mesh_at_z_ex`] plus the per-volume post-processing native's
/// `slice_mesh_ex` applies to EVERY volume (TriangleMeshSlicer.cpp:2028-2044):
/// `make_expolygons(closing_radius, extra_offset)` and the
/// `ExPolygon::simplify(scaled(resolution))` pass. Same frame as
/// `slice_mesh_at_z_ex` (per-plane FRAME_UNIFY centering), which is what keeps a
/// negative volume aligned with the model-part slices.
pub fn slice_mesh_at_z_params(mesh: &TriangleMesh, z: CoordF, params: &MeshSlicingParamsEx) -> ExPolygons {
    if mesh.is_empty() {
        return ExPolygons::new();
    }
    let its = its_from_triangle_mesh(mesh);
    let mut plane_params = MeshSlicingParams::default();
    plane_params.center_offset = params.center_offset;
    let loops = slice_mesh_plane_its(&its, z as f32, &plane_params);
    let mut slices = ExPolygons::new();
    make_expolygons(&loops, params.closing_radius, params.extra_offset, ClipperPolyFillType::NonZero, &mut slices);
    let resolution_scaled = scale(params.resolution) as f64;
    if resolution_scaled != 0.0 {
        let mut simplified = ExPolygons::with_capacity(slices.len());
        for ex in &slices {
            simplified.extend(expolygon_simplify(ex, resolution_scaled));
        }
        slices = simplified;
    }
    slices
}

pub fn slice_mesh_at_z_ex(mesh: &TriangleMesh, z: CoordF, center_offset: (f64, f64)) -> ExPolygons {
    if mesh.is_empty() {
        return ExPolygons::new();
    }
    let its = its_from_triangle_mesh(mesh);
    let mut params = MeshSlicingParams::default();
    params.center_offset = center_offset;
    let loops = slice_mesh_plane_its(&its, z as f32, &params);
    let mut slices = ExPolygons::new();
    make_expolygons(&loops, 0.0, 0.0, ClipperPolyFillType::NonZero, &mut slices);
    slices
}

pub fn slice_mesh_at_z(mesh: &TriangleMesh, z: CoordF) -> ExPolygons {
    if mesh.is_empty() {
        return ExPolygons::new();
    }
    let its = its_from_triangle_mesh(mesh);
    let params = MeshSlicingParams::default();
    let loops = slice_mesh_plane_its(&its, z as f32, &params);
    let mut slices = ExPolygons::new();
    make_expolygons(&loops, 0.0, 0.0, ClipperPolyFillType::NonZero, &mut slices);
    slices
}

/// Slice a mesh at multiple Z heights, returning ExPolygons for each height.
pub fn slice_mesh(mesh: &TriangleMesh, zs: &[CoordF]) -> Vec<ExPolygons> {
    if mesh.is_empty() || zs.is_empty() {
        return vec![ExPolygons::new(); zs.len()];
    }
    let its = its_from_triangle_mesh(mesh);
    let zs_f32: Vec<f32> = zs.iter().map(|&z| z as f32).collect();
    let params = MeshSlicingParamsEx::default();
    slice_mesh_ex_its(&its, &zs_f32, &params, &|| {})
}

/// Slice a `TriangleMesh` at multiple unscaled Zs with the given
/// `MeshSlicingParamsEx`, returning ExPolygons for each height.
///
/// This is the `&TriangleMesh` front-end for the faithful
/// `std::vector<ExPolygons> slice_mesh_ex(const indexed_triangle_set &, ...)`
/// (TriangleMeshSlicer.cpp:2003) path. It exists so callers that hold a
/// `TriangleMesh` (e.g. CSG slicing) can supply custom slicing params and a
/// cancellation callback without duplicating the `indexed_triangle_set`
/// conversion.
///
/// NOTE: `params.base` does NOT carry a `Transform3d trafo`; the underlying
/// slicer applies an identity transform only (see `MeshSlicingParams`). Any
/// caller-side trafo composition is therefore not reflected here yet.
pub fn slice_mesh_ex(
    mesh: &TriangleMesh,
    zs: &[f32],
    params: &MeshSlicingParamsEx,
    throw_on_cancel: &dyn Fn(),
) -> Vec<ExPolygons> {
    if mesh.is_empty() || zs.is_empty() {
        return vec![ExPolygons::new(); zs.len()];
    }
    let its = its_from_triangle_mesh(mesh);
    slice_mesh_ex_its(&its, zs, params, throw_on_cancel)
}

// ===========================================================================
// Slab slicing (R768) — `slice_mesh_slabs` and helpers, the projection of
// painted triangle sets onto slice slabs used by
// `mmu_segmentation_top_and_bottom_layers` (MultiMaterialSegmentation.cpp:1321).
// TriangleMeshSlicer.cpp:563-1005 + 1535-1660 + 2058-2160.
// ===========================================================================

// TriangleMeshSlicer.cpp:565-576 — for projecting triangle sets onto slice slabs.
/// Intersection lines of a slice with a triangle set (`at_slice`, CCW oriented)
/// plus projections of triangle-set boundary lines into the layer below (top
/// projection) or above (bottom projection) (`between_slices`, CCW oriented).
struct SlabLines {
    at_slice: Vec<IntersectionLines>,
    between_slices: Vec<IntersectionLines>,
}

// TriangleMeshSlicer.cpp:578-590 — orientation of the face normal w.r.t. an
// upwards-pointing XY plane.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum FaceOrientation {
    Up,
    Down,
    Vertical,
    // Degenerate triangles are still sliced for the connectivity info they carry.
    Degenerate,
}

// `to_2d(v).cast<coord_t>()` — Eigen's float->int64 cast truncates toward zero.
fn to_2d_coord(v: &StlVertex) -> Point {
    Point::new(v.x as i64, v.y as i64)
}

// TriangleMeshSlicer.cpp:586-905 — `template<bool ProjectionFromTop> slice_facet_with_slabs`.
// The template parameter becomes the runtime `projection_from_top` flag; the
// `std::array<std::mutex, 64>` bucket locks are no-ops (sequential execution).
#[allow(clippy::too_many_arguments)]
fn slice_facet_with_slabs(
    projection_from_top: bool,
    // Scaled XY / unscaled Z vertices (transform already applied by the caller).
    mesh_vertices: &[StlVertex],
    mesh_triangles: &[StlTriangleVertexIndices],
    facet_idx: usize,
    facet_neighbors: &Vec3i,
    facet_edge_ids: &Vec3i,
    // Edge IDs at the top plane of the slab are increased by num_edges to allow
    // chaining from the bottom plane of the slab to the top plane and vice versa.
    num_edges: i32,
    zs: &[f32],
    lines: &mut SlabLines,
) {
    let indices = &mesh_triangles[facet_idx];
    let vertices: [StlVertex; 3] = [
        mesh_vertices[indices[0] as usize],
        mesh_vertices[indices[1] as usize],
        mesh_vertices[indices[2] as usize],
    ];

    // find facet extents — TriangleMeshSlicer.cpp:606-609
    let min_z = vertices[0].z.min(vertices[1].z.min(vertices[2].z));
    let max_z = vertices[0].z.max(vertices[1].z.max(vertices[2].z));
    let horizontal = min_z == max_z;

    // find layer extents — TriangleMeshSlicer.cpp:611-615
    let min_layer = lower_bound(zs, min_z);
    let max_layer = min_layer + upper_bound(&zs[min_layer..], max_z);

    // TriangleMeshSlicer.cpp:617-623
    let emit_slab_edge =
        |lines: &mut SlabLines, mut il: IntersectionLine, slab_id: usize, reverse: bool| {
            if reverse {
                il.reverse();
            }
            lines.between_slices[slab_id].push(il);
        };

    if min_layer == max_layer || horizontal {
        // Horizontal face or a nearly horizontal face that fits between two layers
        // or below the bottom-most or above the top-most layer.
        // TriangleMeshSlicer.cpp:625-629
        if horizontal && min_layer != zs.len() && zs[min_layer] == min_z {
            // Slicing a horizontal triangle with a slicing plane.
            // TriangleMeshSlicer.cpp:630-661
            let slice_id = min_layer;
            // Project the coplanar bottom facing triangles to the plane ABOVE the
            // slicing plane to match slice_mesh() / slice_mesh_ex() (which slice top
            // facing surfaces on-plane but miss bottom facing surfaces).
            let line_id = if projection_from_top { slice_id } else { slice_id + 1 };
            if projection_from_top || line_id < lines.at_slice.len() {
                for iedge in 0..3usize {
                    if facet_neighbors[iedge] == -1 {
                        let i = iedge;
                        let j = (i + 1) % 3;
                        let il = IntersectionLine {
                            a: to_2d_coord(&vertices[i]),
                            b: to_2d_coord(&vertices[j]),
                            a_id: indices[i],
                            b_id: indices[j],
                            edge_a_id: -1,
                            edge_b_id: -1,
                            edge_type: if projection_from_top {
                                FacetEdgeType::Bottom
                            } else {
                                FacetEdgeType::Top
                            },
                            flags: 0,
                        };
                        // Don't flip the Top edge, it will be flipped when chaining.
                        lines.at_slice[line_id].push(il);
                    }
                }
            }
        } else {
            // Triangle is completely between two slicing planes.
            // TriangleMeshSlicer.cpp:662-698
            let mut slab_id: usize;
            if projection_from_top {
                if max_layer == 0 {
                    // Below the lowest layer.
                    return;
                }
                slab_id = max_layer;
            } else {
                if min_layer == zs.len() {
                    // Above the highest layer.
                    return;
                }
                slab_id = min_layer;
            }
            if projection_from_top {
                slab_id -= 1;
            }
            for iedge in 0..3usize {
                if facet_neighbors[iedge] == -1 {
                    let i = iedge;
                    let j = (i + 1) % 3;
                    emit_slab_edge(
                        lines,
                        IntersectionLine {
                            a: to_2d_coord(&vertices[i]),
                            b: to_2d_coord(&vertices[j]),
                            a_id: indices[i],
                            b_id: indices[j],
                            edge_a_id: -1,
                            edge_b_id: -1,
                            edge_type: FacetEdgeType::Slab,
                            flags: 0,
                        },
                        slab_id,
                        !projection_from_top,
                    );
                }
            }
        }
    } else {
        // The triangle is not horizontal and at least one slicing plane intersects it.
        // TriangleMeshSlicer.cpp:699-701
        let idx_vertex_lowest: i32 = if vertices[1].z == min_z {
            1
        } else if vertices[2].z == min_z {
            2
        } else {
            0
        };
        let mut il_prev = IntersectionLine::default();
        for it in min_layer..max_layer {
            // TriangleMeshSlicer.cpp:703-705
            let mut il = IntersectionLine::default();
            let mut typ = slice_facet(
                zs[it],
                &vertices,
                indices,
                facet_edge_ids,
                idx_vertex_lowest,
                false,
                &mut il,
            );
            if typ != FacetSliceType::NoSlice {
                if il.edge_type == FacetEdgeType::Top || il.edge_type == FacetEdgeType::Bottom {
                    // The non-horizontal triangle is being sliced at one of its edges.
                    // TriangleMeshSlicer.cpp:710-767
                    let edge_id: usize = if typ == FacetSliceType::Cutting {
                        // The edge is oriented CCW along the face perimeter.
                        if il.a_id == indices[0] {
                            0
                        } else if il.a_id == indices[1] {
                            1
                        } else {
                            2
                        }
                    } else {
                        // Slicing — the edge is oriented CW along the face perimeter.
                        if il.b_id == indices[0] {
                            0
                        } else if il.b_id == indices[1] {
                            1
                        } else {
                            2
                        }
                    };
                    let neighbor_idx = facet_neighbors[edge_id];
                    if neighbor_idx == -1 {
                        // Open edge — save it for sure.
                        typ = FacetSliceType::Slicing;
                    } else if il.edge_type == FacetEdgeType::Top {
                        // The edge belongs to both the slab below and above the plane.
                        il.edge_type = FacetEdgeType::TopBottom;
                    } else {
                        // The neighbor triangle will add the same edge as TopBottom
                        // (type == Cutting, edge_type == Bottom): don't add it here.
                    }
                }
                if typ == FacetSliceType::Slicing {
                    // TriangleMeshSlicer.cpp:769-776
                    if !projection_from_top {
                        il.reverse();
                    }
                    lines.at_slice[it].push(il.clone());
                }
            }
            // Try to project unbound edges. TriangleMeshSlicer.cpp:777-866
            if !projection_from_top || it != 0 {
                let slab_id = if projection_from_top { it - 1 } else { it };
                for iedge in 0..3usize {
                    if facet_neighbors[iedge] == -1 {
                        // Unbound edge.
                        let edge_id = facet_edge_ids[iedge];
                        let intersects_this = il.edge_a_id == edge_id || il.edge_b_id == edge_id;
                        let intersects_prev =
                            il_prev.edge_a_id == edge_id || il_prev.edge_b_id == edge_id;
                        let i = iedge;
                        let j = (i + 1) % 3;
                        let edge_up = vertices[j].z > vertices[i].z;
                        if intersects_this && intersects_prev {
                            // Intersects both planes: the segment between the intersections.
                            let a = if il_prev.edge_a_id == edge_id { il_prev.a } else { il_prev.b };
                            let b = if il.edge_a_id == edge_id { il.a } else { il.b };
                            emit_slab_edge(
                                lines,
                                IntersectionLine {
                                    a,
                                    b,
                                    a_id: -1,
                                    b_id: -1,
                                    edge_a_id: edge_id,
                                    edge_b_id: edge_id + num_edges,
                                    edge_type: FacetEdgeType::Slab,
                                    flags: 0,
                                },
                                slab_id,
                                projection_from_top != edge_up,
                            );
                        } else if intersects_this {
                            // Intersects just the top plane, may touch the bottom plane.
                            let a = to_2d_coord(if edge_up { &vertices[i] } else { &vertices[j] });
                            let b = if il.edge_a_id == edge_id { il.a } else { il.b };
                            emit_slab_edge(
                                lines,
                                IntersectionLine {
                                    a,
                                    b,
                                    a_id: if edge_up { indices[i] } else { indices[j] },
                                    b_id: -1,
                                    edge_a_id: -1,
                                    edge_b_id: edge_id + num_edges,
                                    edge_type: FacetEdgeType::Slab,
                                    flags: 0,
                                },
                                slab_id,
                                projection_from_top != edge_up,
                            );
                        } else if intersects_prev {
                            // Intersects just the bottom plane, may touch the top vertex.
                            let a = if il_prev.edge_a_id == edge_id { il_prev.a } else { il_prev.b };
                            let b = to_2d_coord(if edge_up { &vertices[j] } else { &vertices[i] });
                            emit_slab_edge(
                                lines,
                                IntersectionLine {
                                    a,
                                    b,
                                    a_id: -1,
                                    b_id: if edge_up { indices[j] } else { indices[i] },
                                    edge_a_id: edge_id,
                                    edge_b_id: -1,
                                    edge_type: FacetEdgeType::Slab,
                                    flags: 0,
                                },
                                slab_id,
                                projection_from_top != edge_up,
                            );
                        } else {
                            let zi = vertices[i].z;
                            let zj = vertices[j].z;
                            if zi < zs[it] || zj < zs[it] {
                                // The edge intersects neither the current nor the previous
                                // plane; both points have to be inside the slab.
                                let mut inside_slab = true;
                                if it != min_layer {
                                    let z_prev = zs[it - 1];
                                    // One point may touch the plane below, the other must not.
                                    inside_slab = zi > z_prev || zj > z_prev;
                                }
                                if inside_slab {
                                    emit_slab_edge(
                                        lines,
                                        IntersectionLine {
                                            a: to_2d_coord(&vertices[i]),
                                            b: to_2d_coord(&vertices[j]),
                                            a_id: indices[i],
                                            b_id: indices[j],
                                            edge_a_id: -1,
                                            edge_b_id: -1,
                                            edge_type: FacetEdgeType::Slab,
                                            flags: 0,
                                        },
                                        slab_id,
                                        !projection_from_top,
                                    );
                                }
                            }
                        }
                    }
                }
            }
            il_prev = il;
        }
        // Try to project unbound edges above the last slicing plane to the last slab.
        // TriangleMeshSlicer.cpp:867-903
        if projection_from_top || max_layer != zs.len() {
            let it = max_layer - 1;
            let slab_id = if projection_from_top { max_layer - 1 } else { max_layer };
            for iedge in 0..3usize {
                if facet_neighbors[iedge] == -1 {
                    // Unbound edge.
                    let edge_id = facet_edge_ids[iedge];
                    let i = iedge;
                    let j = (i + 1) % 3;
                    if il_prev.edge_a_id == edge_id || il_prev.edge_b_id == edge_id {
                        // Intersects just the bottom plane, may touch the top vertex.
                        let edge_up = vertices[j].z > vertices[i].z;
                        let a = if il_prev.edge_a_id == edge_id { il_prev.a } else { il_prev.b };
                        let b = to_2d_coord(if edge_up { &vertices[j] } else { &vertices[i] });
                        emit_slab_edge(
                            lines,
                            IntersectionLine {
                                a,
                                b,
                                a_id: -1,
                                b_id: if edge_up { indices[j] } else { indices[i] },
                                edge_a_id: edge_id,
                                edge_b_id: -1,
                                edge_type: FacetEdgeType::Slab,
                                flags: 0,
                            },
                            slab_id,
                            projection_from_top != edge_up,
                        );
                    } else {
                        let zi = vertices[i].z;
                        let zj = vertices[j].z;
                        if zi > zs[it] || zj > zs[it] {
                            // Both points inside the (top-most open) slab.
                            emit_slab_edge(
                                lines,
                                IntersectionLine {
                                    a: to_2d_coord(&vertices[i]),
                                    b: to_2d_coord(&vertices[j]),
                                    a_id: indices[i],
                                    b_id: indices[j],
                                    edge_a_id: -1,
                                    edge_b_id: -1,
                                    edge_type: FacetEdgeType::Slab,
                                    flags: 0,
                                },
                                slab_id,
                                !projection_from_top,
                            );
                        }
                    }
                }
            }
        }
    }
}

// TriangleMeshSlicer.cpp:907-976 — produce on-slice and between-slices lines,
// returning (top, bottom) SlabLines. Sequential (no TBB).
#[allow(clippy::too_many_arguments)]
fn slice_slabs_make_lines(
    vertices: &[StlVertex],
    indices: &[StlTriangleVertexIndices],
    face_neighbors: &[Vec3i],
    face_edge_ids: &[Vec3i],
    // Total number of edges; all face_edge_ids are lower. Used to distinguish
    // intersections with the top and bottom plane.
    num_edges: i32,
    face_orientation: &[FaceOrientation],
    zs: &[f32],
    top: bool,
    bottom: bool,
) -> (SlabLines, SlabLines) {
    let mut lines_top = SlabLines { at_slice: Vec::new(), between_slices: Vec::new() };
    let mut lines_bottom = SlabLines { at_slice: Vec::new(), between_slices: Vec::new() };
    if top {
        lines_top.at_slice = vec![IntersectionLines::new(); zs.len()];
        lines_top.between_slices = vec![IntersectionLines::new(); zs.len()];
    }
    if bottom {
        lines_bottom.at_slice = vec![IntersectionLines::new(); zs.len()];
        lines_bottom.between_slices = vec![IntersectionLines::new(); zs.len()];
    }

    for face_idx in 0..indices.len() {
        let fo = face_orientation[face_idx];
        let edge_ids = face_edge_ids[face_idx];
        if top && (fo == FaceOrientation::Up || fo == FaceOrientation::Degenerate) {
            let mut neighbors = face_neighbors[face_idx];
            // Reset neighborship of this triangle in case the other triangle is
            // oriented backwards from this one.
            for i in 0..3 {
                if neighbors[i] != -1 {
                    let fo2 = face_orientation[neighbors[i] as usize];
                    if fo2 != FaceOrientation::Up && fo2 != FaceOrientation::Degenerate {
                        neighbors[i] = -1;
                    }
                }
            }
            slice_facet_with_slabs(
                true, vertices, indices, face_idx, &neighbors, &edge_ids, num_edges, zs,
                &mut lines_top,
            );
        }
        if bottom && (fo == FaceOrientation::Down || fo == FaceOrientation::Degenerate) {
            let mut neighbors = face_neighbors[face_idx];
            for i in 0..3 {
                if neighbors[i] != -1 {
                    let fo2 = face_orientation[neighbors[i] as usize];
                    if fo2 != FaceOrientation::Down && fo2 != FaceOrientation::Degenerate {
                        neighbors[i] = -1;
                    }
                }
            }
            slice_facet_with_slabs(
                false, vertices, indices, face_idx, &neighbors, &edge_ids, num_edges, zs,
                &mut lines_bottom,
            );
        }
    }

    for slab_lines in [&mut lines_top, &mut lines_bottom] {
        sort_canonically(&mut slab_lines.at_slice);
        sort_canonically(&mut slab_lines.between_slices);
    }
    (lines_top, lines_bottom)
}

// TriangleMeshSlicer.cpp:1535-1660 — produce loops from on-slice lines and
// between-slices lines. Lines have their flags modified.
fn make_slab_loops(
    projection_from_top: bool,
    lines: &mut SlabLines,
    // To differentiate edge IDs of the top plane from the edge IDs of the bottom
    // plane for chaining.
    num_edges: i32,
) -> Vec<Polygons> {
    debug_assert!(lines.at_slice.len() == lines.between_slices.len());
    let num = lines.at_slice.len();
    let mut layers: Vec<Polygons> = vec![Polygons::new(); num];
    for line_idx in 0..num {
        let mut in_lines: IntersectionLines = Vec::new();
        let slice_below: i64 = if projection_from_top { line_idx as i64 } else { line_idx as i64 - 1 };
        let slice_above = if projection_from_top { line_idx + 1 } else { line_idx };
        let has_slice_below = projection_from_top || line_idx > 0;
        let has_slice_above = !projection_from_top || line_idx + 1 < num;
        if has_slice_below {
            for l in &lines.at_slice[slice_below as usize] {
                if l.edge_type != FacetEdgeType::Top {
                    in_lines.push(l.clone());
                }
            }
        }
        // Edges in between slice_below and slice_above. Edge IDs of end points on
        // in-between lines that touch the layer above are already increased by num_edges.
        in_lines.extend(lines.between_slices[line_idx].iter().cloned());
        if has_slice_above {
            for lsrc in &lines.at_slice[slice_above] {
                if lsrc.edge_type != FacetEdgeType::Bottom {
                    let mut l = lsrc.clone();
                    l.reverse();
                    // Differentiate edge IDs of the top plane from the bottom plane.
                    if l.edge_a_id >= 0 {
                        l.edge_a_id += num_edges;
                    }
                    if l.edge_b_id >= 0 {
                        l.edge_b_id += num_edges;
                    }
                    in_lines.push(l);
                }
            }
        }
        if !in_lines.is_empty() {
            let n_in = in_lines.len();
            let mut open_polylines: Vec<OpenPolyline> = Vec::new();
            chain_lines_by_triangle_connectivity(
                &mut in_lines,
                &[],
                &mut layers[line_idx],
                &mut open_polylines,
            );
            // C++ only logs when chaining leaves open polylines behind.
            if !open_polylines.is_empty() && crate::probe_enabled("TBPROBE4") {
                let open_pts: usize = open_polylines.iter().map(|p| p.points.len()).sum();
                eprintln!(
                    "TBPROBE4 slab-chain-open {} line_idx={} in={} loops={} open={} open_pts={}",
                    if projection_from_top { "top" } else { "bottom" },
                    line_idx,
                    n_in,
                    layers[line_idx].len(),
                    open_polylines.len(),
                    open_pts
                );
            }
        }
    }
    layers
}

// TriangleMeshSlicer.cpp:2058-2160 — `slice_mesh_slabs`.
//
// Project the upwards-pointing triangles onto the slicing planes (top) and the
// downwards-pointing triangles (bottom). DIVERGENCE from the C++ signature: the
// caller passes the transformed vertices (XY scaled by 1/SCALING_FACTOR, Z in
// mm — the exact `transform_mesh_vertices_for_slicing` output, e.g. via the
// Eigen shim) plus the `mirrored` flag (trafo determinant < 0) instead of a
// `Transform3d`; `vertical_points` (BBS overhang wall detection) is not needed
// by any Tier-1 caller and is omitted.
pub fn slice_mesh_slabs(
    mesh: &indexed_triangle_set,
    // Unscaled Zs
    zs: &[f32],
    vertices_transformed: &[StlVertex],
    mirrored: bool,
    want_top: bool,
    want_bottom: bool,
) -> (Vec<Polygons>, Vec<Polygons>) {
    // TriangleMeshSlicer.cpp:2115-2144 — face orientation from the signed area
    // of the XY-projected (scaled, coord_t-truncated) triangle.
    let mirrored_sign: i64 = if mirrored { -1 } else { 1 };
    let mut face_orientation: Vec<FaceOrientation> =
        vec![FaceOrientation::Up; mesh.indices.len()];
    for (tri_idx, tri) in mesh.indices.iter().enumerate() {
        let fa = &vertices_transformed[tri[0] as usize];
        let fb = &vertices_transformed[tri[1] as usize];
        let fc = &vertices_transformed[tri[2] as usize];
        let a = to_2d_coord(fa);
        let b = to_2d_coord(fb);
        let c = to_2d_coord(fc);
        let d = ((b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x)) * mirrored_sign;
        face_orientation[tri_idx] = if d > 0 {
            FaceOrientation::Up
        } else if d < 0 {
            FaceOrientation::Down
        } else if fa == fb || fa == fc || fb == fc {
            FaceOrientation::Degenerate
        } else {
            FaceOrientation::Vertical
        };
    }

    // TriangleMeshSlicer.cpp:2146-2151
    let face_neighbors = crate::triangle_mesh::its_face_neighbors_par(mesh);
    let mut num_edges: i32 = 0;
    let face_edge_ids = crate::triangle_mesh::its_face_edge_ids_neighbors(
        mesh,
        &face_neighbors,
        true,
        Some(&mut num_edges),
    );
    let (mut lines_top, mut lines_bottom) = slice_slabs_make_lines(
        vertices_transformed,
        &mesh.indices,
        &face_neighbors,
        &face_edge_ids,
        num_edges,
        &face_orientation,
        zs,
        want_top,
        want_bottom,
    );

    // TriangleMeshSlicer.cpp:2155-2158
    let out_top = if want_top {
        make_slab_loops(true, &mut lines_top, num_edges)
    } else {
        Vec::new()
    };
    let out_bottom = if want_bottom {
        make_slab_loops(false, &mut lines_bottom, num_edges)
    } else {
        Vec::new()
    };
    (out_top, out_bottom)
}

/// Single-plane raw-`Polygons` slice of pre-transformed vertices — the
/// `slice_mesh(mesh, zs[0], slicing_params)` call of the sinking-volume branch
/// (MultiMaterialSegmentation.cpp:1378). Runs the plain make-lines + make-loops
/// pipeline (TriangleMeshSlicer.cpp:1864-1902 for a single z, mode Regular).
pub fn slice_mesh_at_z_transformed(
    mesh: &indexed_triangle_set,
    vertices_transformed: &[StlVertex],
    z: f32,
) -> Polygons {
    let face_edge_ids = its_face_edge_ids(mesh);
    let mut lines_layers = slice_make_lines(
        vertices_transformed,
        &|p: &StlVertex| *p,
        &mesh.indices,
        &face_edge_ids,
        &[z],
        &|| {},
    );
    make_loops_single(&mut lines_layers[0], &[])
}

// ---------------------------------------------------------------------------
// R946: the C++-named overloads of make_loops, slice_mesh and slice_mesh_ex with the pin's slicing transform
// `params.trafo`, which is `MeshSlicingParams::frame_trafo` here (the row-major 4x4 of the Transform3d; None is
// the identity). The Rust-only `center_offset` fields play no part in them. Nothing live calls them;
// tests/triangle_mesh_slicer_native_parity.rs (slice_mesh_native_parity) holds them equal to the pin.
// ---------------------------------------------------------------------------

const TRAFO16_IDENTITY: [f64; 16] = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];

/// The two `make_loops` overloads of TriangleMeshSlicer.cpp:1433-1530 and 1534-1584, one implementation per
/// argument list of the C++; `Args` holds the arguments after the lines.
trait MakeLoops<Args> {
    type Output;
    fn make_loops(&mut self, args: Args) -> Self::Output;
}

// TriangleMeshSlicer.cpp:1433-1530
// static Polygons make_loops(IntersectionLines &lines)
// The lines are chained by triangle connectivity, then the open polylines exactly (same direction, then reversed),
// then the gaps up to 2 mm are closed (same direction, then reversed). [`make_loops_single`] is the body.
impl MakeLoops<()> for IntersectionLines {
    type Output = Polygons;
    fn make_loops(&mut self, _args: ()) -> Polygons {
        make_loops_single(self, &[])
    }
}

// TriangleMeshSlicer.cpp:1534-1584
// template<typename ThrowOnCancel> static std::vector<Polygons> make_loops(std::vector<IntersectionLines> &lines,
//     const MeshSlicingParams &params, ThrowOnCancel throw_on_cancel)
// Every layer through the single-layer make_loops, then oriented by the layer's slicing mode. [`make_loops_layers`]
// is the body (the layers are independent, so the parallel loop gives the order of the serial one).
impl<'a> MakeLoops<(&'a [bool], &'a MeshSlicingParams, &'a dyn Fn())> for [IntersectionLines] {
    type Output = Vec<Polygons>;
    fn make_loops(&mut self, (coplanar_edges, params, throw_on_cancel): (&'a [bool], &'a MeshSlicingParams, &'a dyn Fn())) -> Vec<Polygons> {
        make_loops_layers(self, coplanar_edges, params, throw_on_cancel)
    }
}

/// The two `slice_mesh` overloads of TriangleMeshSlicer.hpp:60-69 (TriangleMeshSlicer.cpp:1982-2056 and 2059-2119),
/// one implementation per argument list of the C++; `Args` holds the arguments after the mesh.
pub trait SliceMesh<Args> {
    type Output;
    fn slice_mesh(&self, args: Args) -> Self::Output;
}

// TriangleMeshSlicer.cpp:1982-2056
// std::vector<Polygons> slice_mesh(const indexed_triangle_set &mesh, const std::vector<float> &zs,
//     const MeshSlicingParams &params, std::function<void()> throw_on_cancel)
// Verified by tests/triangle_mesh_slicer_native_parity.rs (slice_mesh_native_parity).
impl<'a> SliceMesh<(&'a [f32], &'a MeshSlicingParams, &'a dyn Fn())> for indexed_triangle_set {
    type Output = Vec<Polygons>;
    fn slice_mesh(&self, (zs, params, throw_on_cancel): (&'a [f32], &'a MeshSlicingParams, &'a dyn Fn())) -> Vec<Polygons> {
        let mesh = self;
        let trafo: [f64; 16] = params.frame_trafo.unwrap_or(TRAFO16_IDENTITY);
        let mut lines: Vec<IntersectionLines>;
        let coplanar;
        {
            // TriangleMeshSlicer.cpp:1997
            let face_edge_ids = its_face_edge_ids(mesh);
            coplanar = coplanar_edges(mesh, &face_edge_ids, &trafo);
            if zs.len() <= 1 {
                // It likely is not worthwile to copy the vertices. Apply the transformation in place.
                if is_identity(&trafo) {
                    // TriangleMeshSlicer.cpp:2001-2003: Vec3f(scaled<float>(p.x()), scaled<float>(p.y()), p.z())
                    lines = slice_make_lines(
                        &mesh.vertices,
                        &|p: &StlVertex| StlVertex::new(scaled_f32(p.x), scaled_f32(p.y), p.z),
                        &mesh.indices,
                        &face_edge_ids,
                        zs,
                        throw_on_cancel,
                    );
                } else {
                    // Transform the vertices, scale up in XY, not in Z. TriangleMeshSlicer.cpp:2006-2007
                    let tf = make_trafo_for_slicing(&trafo, crate::libslic3r::scaling_factor());
                    lines = slice_make_lines(
                        &mesh.vertices,
                        &|p: &StlVertex| {
                            let w = transform3f_mul_vec3f(&tf, [p.x, p.y, p.z]);
                            StlVertex::new(w[0], w[1], w[2])
                        },
                        &mesh.indices,
                        &face_edge_ids,
                        zs,
                        throw_on_cancel,
                    );
                }
            } else {
                // Copy and scale vertices in XY, don't scale in Z. Possibly apply the transformation.
                // TriangleMeshSlicer.cpp:2010-2014
                lines = slice_make_lines(
                    &transform_mesh_vertices_for_slicing(mesh, &trafo),
                    &|p: &StlVertex| *p,
                    &mesh.indices,
                    &face_edge_ids,
                    zs,
                    throw_on_cancel,
                );
            }
        }
        // TriangleMeshSlicer.cpp:2018
        throw_on_cancel();
        // TriangleMeshSlicer.cpp:2020
        MakeLoops::make_loops(lines.as_mut_slice(), (coplanar.as_slice(), params, throw_on_cancel))
    }
}

// TriangleMeshSlicer.cpp:2058-2119
// Specialized version for a single slicing plane only, running on a single thread.
// Polygons slice_mesh(const indexed_triangle_set &mesh, const float plane_z, const MeshSlicingParams &params)
// Verified by tests/triangle_mesh_slicer_native_parity.rs (slice_mesh_native_parity).
impl<'a> SliceMesh<(f32, &'a MeshSlicingParams)> for indexed_triangle_set {
    type Output = Polygons;
    fn slice_mesh(&self, (plane_z, params): (f32, &'a MeshSlicingParams)) -> Polygons {
        let mesh = self;
        let trafo: [f64; 16] = params.frame_trafo.unwrap_or(TRAFO16_IDENTITY);
        let mut lines: Vec<IntersectionLines> = Vec::new();
        let coplanar;
        {
            let trafo_identity = is_identity(&trafo);
            // `Transform3f tf;` is only read on the non-identity branches, which assign it first.
            let mut tf: Transform3f = [[0.0f32; 4]; 3];
            let mut face_mask: Vec<bool> = vec![false; mesh.indices.len()];
            {
                // 1) Mark vertices as below or above the slicing plane. TriangleMeshSlicer.cpp:2073-2089
                let mut vertex_side: Vec<i8> = vec![0; mesh.vertices.len()];
                if trafo_identity {
                    for i in 0..mesh.vertices.len() {
                        let z = mesh.vertices[i].z;
                        let s: i8 = if z < plane_z { -1 } else if z == plane_z { 0 } else { 1 };
                        vertex_side[i] = s;
                    }
                } else {
                    tf = make_trafo_for_slicing(&trafo, crate::libslic3r::scaling_factor());
                    for i in 0..mesh.vertices.len() {
                        //FIXME don't need to transform x & y, just Z.
                        let v = &mesh.vertices[i];
                        let z = transform3f_mul_vec3f(&tf, [v.x, v.y, v.z])[2];
                        let s: i8 = if z < plane_z { -1 } else if z == plane_z { 0 } else { 1 };
                        vertex_side[i] = s;
                    }
                }

                // 2) Mark faces crossing the plane. TriangleMeshSlicer.cpp:2091-2096
                for i in 0..mesh.indices.len() {
                    let face = &mesh.indices[i];
                    let sides: [i32; 3] = [
                        vertex_side[face[0] as usize] as i32,
                        vertex_side[face[1] as usize] as i32,
                        vertex_side[face[2] as usize] as i32,
                    ];
                    face_mask[i] = sides[0] * sides[1] <= 0 || sides[1] * sides[2] <= 0 || sides[0] * sides[2] <= 0;
                }
            }

            // 3) Calculate face neighbors for just the faces in face_mask. TriangleMeshSlicer.cpp:2099-2100
            let face_edge_ids = crate::triangle_mesh::its_face_edge_ids_mask(mesh, &face_mask);
            coplanar = coplanar_edges(mesh, &face_edge_ids, &trafo);

            // 4) Slice "face_mask" triangles, collect line segments. TriangleMeshSlicer.cpp:2102-2112
            // It likely is not worthwile to copy the vertices. Apply the transformation in place.
            let fm = &face_mask;
            if trafo_identity {
                lines.push(SliceMakeLines::slice_make_lines(
                    mesh.vertices.as_slice(),
                    &|p: &StlVertex| StlVertex::new(scaled_f32(p.x), scaled_f32(p.y), p.z),
                    &mesh.indices,
                    &face_edge_ids,
                    plane_z,
                    &|face_idx: usize| fm[face_idx],
                ));
            } else {
                // Transform the vertices, scale up in XY, not in Z.
                lines.push(SliceMakeLines::slice_make_lines(
                    mesh.vertices.as_slice(),
                    &|p: &StlVertex| {
                        let w = transform3f_mul_vec3f(&tf, [p.x, p.y, p.z]);
                        StlVertex::new(w[0], w[1], w[2])
                    },
                    &mesh.indices,
                    &face_edge_ids,
                    plane_z,
                    &|face_idx: usize| fm[face_idx],
                ));
            }
        }

        // 5) Chain the line segments. TriangleMeshSlicer.cpp:2115-2118
        let mut layers: Vec<Polygons> = MakeLoops::make_loops(lines.as_mut_slice(), (coplanar.as_slice(), params, &(|| {}) as &dyn Fn()));
        debug_assert!(layers.len() == 1);
        layers.swap_remove(0)
    }
}

/// The three `slice_mesh_ex` overloads of TriangleMeshSlicer.hpp:71-95 (the main one TriangleMeshSlicer.cpp:2121-2170
/// and the two inline ones of the header), one implementation per argument list of the C++.
pub trait SliceMeshEx<Args> {
    type Output;
    fn slice_mesh_ex(&self, args: Args) -> Self::Output;
}

// TriangleMeshSlicer.cpp:2121-2170
// std::vector<ExPolygons> slice_mesh_ex(const indexed_triangle_set &mesh, const std::vector<float> &zs,
//     const MeshSlicingParamsEx &params, std::function<void()> throw_on_cancel)
// Verified by tests/triangle_mesh_slicer_native_parity.rs (slice_mesh_native_parity).
impl<'a> SliceMeshEx<(&'a [f32], &'a MeshSlicingParamsEx, &'a dyn Fn())> for indexed_triangle_set {
    type Output = Vec<ExPolygons>;
    fn slice_mesh_ex(&self, (zs, params, throw_on_cancel): (&'a [f32], &'a MeshSlicingParamsEx, &'a dyn Fn())) -> Vec<ExPolygons> {
        let layers_p: Vec<Polygons>;
        {
            // MeshSlicingParams slicing_params(params); TriangleMeshSlicer.cpp:2128-2133
            let mut slicing_params = params.base.clone();
            if params.base.mode == SlicingMode::PositiveLargestContour {
                slicing_params.mode = SlicingMode::Positive;
            }
            if params.base.mode_below == SlicingMode::PositiveLargestContour {
                slicing_params.mode_below = SlicingMode::Positive;
            }
            layers_p = SliceMesh::slice_mesh(self, (zs, &slicing_params, throw_on_cancel));
        }

        // TriangleMeshSlicer.cpp:2136-2163 (tbb::parallel_for over independent layers).
        let mut layers: Vec<ExPolygons> = vec![ExPolygons::new(); layers_p.len()];
        for layer_id in 0..layers_p.len() {
            throw_on_cancel();
            let expolygons = &mut layers[layer_id];
            let this_mode = if layer_id < params.base.slicing_mode_normal_below_layer { params.base.mode_below } else { params.base.mode };
            make_expolygons(
                &layers_p[layer_id],
                params.closing_radius,
                params.extra_offset,
                match this_mode {
                    SlicingMode::EvenOdd => ClipperPolyFillType::EvenOdd,
                    SlicingMode::PositiveLargestContour => ClipperPolyFillType::Positive,
                    _ => ClipperPolyFillType::NonZero,
                },
                expolygons,
            );
            //FIXME simplify
            if this_mode == SlicingMode::PositiveLargestContour {
                crate::geometry::keep_largest_contour_only(expolygons);
            }
            // auto resolution = scaled<float>(params.resolution): the double division, then the cast to float.
            let resolution: f32 = (params.resolution / crate::libslic3r::scaling_factor()) as f32;
            if resolution != 0.0 {
                let mut simplified = ExPolygons::with_capacity(expolygons.len());
                for ex in expolygons.iter() {
                    simplified.extend(expolygon_simplify(ex, resolution as f64));
                }
                *expolygons = simplified;
            }
        }
        layers
    }
}

// TriangleMeshSlicer.hpp:78-84
// inline std::vector<ExPolygons> slice_mesh_ex(const indexed_triangle_set &mesh, const std::vector<float> &zs,
//     std::function<void()> throw_on_cancel = []{})
impl<'a> SliceMeshEx<(&'a [f32], &'a dyn Fn())> for indexed_triangle_set {
    type Output = Vec<ExPolygons>;
    fn slice_mesh_ex(&self, (zs, throw_on_cancel): (&'a [f32], &'a dyn Fn())) -> Vec<ExPolygons> {
        SliceMeshEx::slice_mesh_ex(self, (zs, &MeshSlicingParamsEx::default(), throw_on_cancel))
    }
}

// TriangleMeshSlicer.hpp:86-95
// inline std::vector<ExPolygons> slice_mesh_ex(const indexed_triangle_set &mesh, const std::vector<float> &zs,
//     float closing_radius, std::function<void()> throw_on_cancel = []{})
impl<'a> SliceMeshEx<(&'a [f32], f32, &'a dyn Fn())> for indexed_triangle_set {
    type Output = Vec<ExPolygons>;
    fn slice_mesh_ex(&self, (zs, closing_radius, throw_on_cancel): (&'a [f32], f32, &'a dyn Fn())) -> Vec<ExPolygons> {
        let mut params = MeshSlicingParamsEx::default();
        params.closing_radius = closing_radius;
        SliceMeshEx::slice_mesh_ex(self, (zs, &params, throw_on_cancel))
    }
}

/// Test access (R946, tests/triangle_mesh_slicer_native_parity.rs): the vector-of-zs `slice_make_lines`
/// (TriangleMeshSlicer.cpp:511-535) as `slice_mesh` calls it for more than one z (the vertices through
/// transform_mesh_vertices_for_slicing, an identity transform_vertex_fn), each line as
/// `[a.x, a.y, b.x, b.y, a_id, b_id, edge_a_id, edge_b_id, edge_type, flags]`.
#[doc(hidden)]
pub fn slice_make_lines_raw(mesh: &indexed_triangle_set, trafo16: &[f64; 16], zs: &[f32]) -> Vec<Vec<[i64; 10]>> {
    let face_edge_ids = its_face_edge_ids(mesh);
    let lines = slice_make_lines(
        &transform_mesh_vertices_for_slicing(mesh, trafo16),
        &|p: &StlVertex| *p,
        &mesh.indices,
        &face_edge_ids,
        zs,
        &|| {},
    );
    lines
        .iter()
        .map(|layer| {
            layer
                .iter()
                .map(|l| {
                    [
                        l.a.x as i64,
                        l.a.y as i64,
                        l.b.x as i64,
                        l.b.y as i64,
                        l.a_id as i64,
                        l.b_id as i64,
                        l.edge_a_id as i64,
                        l.edge_b_id as i64,
                        l.edge_type as i64,
                        l.flags as i64,
                    ]
                })
                .collect()
        })
        .collect()
}

/// Test access (R946, tests/triangle_mesh_slicer_native_parity.rs): `make_expolygons_simple`
/// (TriangleMeshSlicer.cpp:1716-1750) over the single-plane lines (537-561) of the faces that reach `plane_z`, the
/// vertices scaled in XY with `scaled<float>` (the identity of slice_mesh, 2102-2105).
#[doc(hidden)]
pub fn make_expolygons_simple_at_plane(mesh: &indexed_triangle_set, plane_z: f32) -> ExPolygons {
    let face_edge_ids = its_face_edge_ids(mesh);
    let mut lines = SliceMakeLines::slice_make_lines(
        mesh.vertices.as_slice(),
        &|p: &StlVertex| StlVertex::new(scaled_f32(p.x), scaled_f32(p.y), p.z),
        &mesh.indices,
        &face_edge_ids,
        plane_z,
        &|face_idx: usize| {
            let t = &mesh.indices[face_idx];
            let (a, b, c) = (mesh.vertices[t[0] as usize].z, mesh.vertices[t[1] as usize].z, mesh.vertices[t[2] as usize].z);
            a.min(b.min(c)) <= plane_z && a.max(b.max(c)) >= plane_z
        },
    );
    make_expolygons_simple(&mut lines)
}

#[allow(dead_code)]
fn _unscale_marker(v: i64) -> f64 {
    unscale(v)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::triangle_mesh::TriangleMesh;

    #[test]
    fn test_slice_cube() {
        // Create a simple cube centered at origin, 10mm on each side
        let mesh = TriangleMesh::cube(10.0);

        // Slice at the middle
        let result = slice_mesh_at_z(&mesh, 0.0);

        // Should produce a single square contour
        assert_eq!(result.len(), 1, "Expected 1 contour for cube slice");

        let expoly = &result[0];
        assert!(expoly.holes.is_empty(), "Cube slice should have no holes");
    }

    #[test]
    fn test_slice_cube_multiple_layers() {
        let mesh = TriangleMesh::cube(10.0);

        // Slice at multiple heights
        let zs: Vec<f64> = (-4..=4).map(|i| i as f64).collect();
        let results = slice_mesh(&mesh, &zs);

        assert_eq!(results.len(), zs.len());

        // All slices through the cube should have exactly one contour
        for (i, result) in results.iter().enumerate() {
            assert_eq!(
                result.len(),
                1,
                "Layer {} at z={} should have 1 contour",
                i,
                zs[i]
            );
        }
    }

    #[test]
    fn test_slice_empty_mesh() {
        let mesh = TriangleMesh::new();
        let result = slice_mesh_at_z(&mesh, 0.0);
        assert!(result.is_empty());
    }

    #[test]
    fn test_slice_no_intersection() {
        let mesh = TriangleMesh::cube(10.0);

        // Slice above the cube (cube is at z=-5 to z=5)
        let result = slice_mesh_at_z(&mesh, 10.0);
        assert!(result.is_empty(), "Slice above cube should be empty");

        // Slice below the cube
        let result = slice_mesh_at_z(&mesh, -10.0);
        assert!(result.is_empty(), "Slice below cube should be empty");
    }
}

// ---------------------------------------------------------------------------
// The float transform of the mesh vertices, in Rust.
//
// `make_trafo_for_slicing` (TriangleMeshSlicer.cpp:1945-1951) and the
// `tf * p` it is used for (:2007-2008) are Eigen
// expressions. Until R873 they ran through `eigen-transform-sys`; the functions
// below compute the same floats (tests/vertex_transform_native_parity.rs holds
// them equal to the C++ bit for bit).
// ---------------------------------------------------------------------------

pub use eigen_transform::{
    transform3d_cast_float, transform3f_mul_transform3f, transform3f_mul_vec3f, Transform3f,
};

/// TriangleMeshSlicer.cpp:1945-1951
/// C++: auto t = trafo; t.prescale(Vec3d(s, s, 1.)); return t.cast<float>();
/// with `s = 1. / SCALING_FACTOR`. `prescale` multiplies the rows of the affine
/// part by the factors, in double, before the cast.
pub fn make_trafo_for_slicing(trafo16: &[f64; 16], scaling_factor: f64) -> Transform3f {
    let s = 1.0 / scaling_factor;
    // t.prescale(Vec3d(s, s, 1.)) (eigen-min geometry/transform.rs `prescale`: row r of the affine part times
    // other(r), R1046), then t.cast<float>()
    let mut m: [[f64; 4]; 4] = std::array::from_fn(|r| std::array::from_fn(|c| trafo16[r * 4 + c]));
    eigen_min::geometry::transform::prescale(&mut m, &[s, s, 1.0]);
    let mut t = *trafo16;
    for r in 0..3 {
        for c in 0..4 {
            t[r * 4 + c] = m[r][c];
        }
    }
    transform3d_cast_float(&t)
}

fn transform_flat(tf: &Transform3f, verts_in: &[f32], offset: [f32; 3]) -> Vec<f32> {
    let mut out = vec![0.0f32; verts_in.len()];
    for i in 0..verts_in.len() / 3 {
        let v = [
            verts_in[3 * i] - offset[0],
            verts_in[3 * i + 1] - offset[1],
            verts_in[3 * i + 2] - offset[2],
        ];
        let w = transform3f_mul_vec3f(tf, v);
        out[3 * i..3 * i + 3].copy_from_slice(&w);
    }
    out
}

/// The slice transform of vertices given in the placed frame: the volume offset
/// is subtracted in f32, then `make_trafo_for_slicing(trafo)` is applied.
pub fn transform_verts_unified(
    trafo16: &[f64; 16],
    scaling_factor: f64,
    voff: (f64, f64, f64),
    verts_in: &[f32],
) -> Vec<f32> {
    let tf = make_trafo_for_slicing(trafo16, scaling_factor);
    transform_flat(&tf, verts_in, [voff.0 as f32, voff.1 as f32, voff.2 as f32])
}

// TriangleMeshSlicer.cpp:1953-1956
// static inline bool is_identity(const Transform3d &trafo) { return trafo.matrix() == Transform3d::Identity().matrix(); }
// `trafo16` is the row-major 4x4 of the Transform3d (this file's convention for slicing trafos); Eigen's
// `==` compares every coefficient with the double `==`.
pub fn is_identity(trafo16: &[f64; 16]) -> bool {
    const IDENTITY: [f64; 16] = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
    trafo16.iter().zip(IDENTITY.iter()).all(|(a, b)| a == b)
}

// TriangleMeshSlicer.cpp:1958-1980
// static std::vector<stl_vertex> transform_mesh_vertices_for_slicing(const indexed_triangle_set &mesh, const Transform3d &trafo)
// Verified by tests/triangle_mesh_slicer_native_parity.rs (project_mesh_native_parity).
pub fn transform_mesh_vertices_for_slicing(mesh: &indexed_triangle_set, trafo16: &[f64; 16]) -> Vec<StlVertex> {
    // Copy and scale vertices in XY, don't scale in Z.
    // Possibly apply the transformation.
    // libslic3r.h:58 SCALING_FACTOR = 0.00001 (the crate-root `SCALING_FACTOR` is 1e5).
    let s: f64 = 1.0 / crate::libslic3r::scaling_factor();
    let mut out: Vec<StlVertex> = mesh.vertices.clone();
    if is_identity(trafo16) {
        // Identity.
        for v in out.iter_mut() {
            // Scale just XY, leave Z unscaled.
            v.x *= s as f32;
            v.y *= s as f32;
        }
    } else {
        // Transform the vertices, scale up in XY, not in Y.
        // auto t = trafo; t.prescale(Vec3d(s, s, 1.)); auto tf = t.cast<float>();
        let tf = make_trafo_for_slicing(trafo16, crate::libslic3r::scaling_factor());
        for v in out.iter_mut() {
            let w = transform3f_mul_vec3f(&tf, [v.x, v.y, v.z]);
            *v = StlVertex::new(w[0], w[1], w[2]);
        }
    }
    out
}

// TriangleMeshSlicer.cpp:2233-2234: the entry of `slice_mesh_slabs(mesh, zs, trafo, out_top, out_bottom,
// vertical_points = nullptr, throw_on_cancel)`: the vertices through transform_mesh_vertices_for_slicing and
// the mirrored sign from `trafo.matrix().block(0, 0, 3, 3).determinant() < 0`, then the body of
// [`slice_mesh_slabs`] (2236-2280; `throw_on_cancel()` at 2272). Eigen takes the determinant of the
// dynamic-size block through a partial-pivot LU; only its sign is used, which the cofactor expansion
// gives for any matrix that is not (nearly) singular.
pub fn slice_mesh_slabs_trafo(
    mesh: &indexed_triangle_set,
    zs: &[f32],
    trafo16: &[f64; 16],
    want_top: bool,
    want_bottom: bool,
    throw_on_cancel: &dyn Fn(),
) -> (Vec<Polygons>, Vec<Polygons>) {
    let vertices_transformed = transform_mesh_vertices_for_slicing(mesh, trafo16);
    let m = trafo16;
    let det = m[0] * (m[5] * m[10] - m[6] * m[9]) - m[1] * (m[4] * m[10] - m[6] * m[8]) + m[2] * (m[4] * m[9] - m[5] * m[8]);
    let out = slice_mesh_slabs(mesh, zs, &vertices_transformed, det < 0.0, want_top, want_bottom);
    throw_on_cancel();
    out
}

/// `(fb - fa).cross(fc - fa).normalized()` of `Vec3f`, as Eigen computes it: every coordinate of the cross product is one
/// fused expression, and the squares add as `x + (y + z)` (Redux.h, the unrolled sum without packets).
fn vertical_face_normal(fa: [f32; 3], fb: [f32; 3], fc: [f32; 3]) -> [f32; 3] {
    let u: [f32; 3] = std::array::from_fn(|i| fb[i] - fa[i]);
    let v: [f32; 3] = std::array::from_fn(|i| fc[i] - fa[i]);
    let n = [
        u[1].mul_add(v[2], -(u[2] * v[1])),
        u[2].mul_add(v[0], -(u[0] * v[2])),
        u[0].mul_add(v[1], -(u[1] * v[0])),
    ];
    let z = n[0] * n[0] + (n[1] * n[1] + n[2] * n[2]);
    if z > 0. {
        let norm = z.sqrt();
        n.map(|c| c / norm)
    } else {
        n
    }
}

/// TriangleMeshSlicer.cpp:2236-2262, the part of `slice_mesh_slabs` that fills `vertical_points`: the middle and the
/// normal of every face that is vertical in the frame of the slices (XY scaled, Z in millimetres).
pub fn append_vertical_points(mesh: &indexed_triangle_set, trafo16: &[f64; 16], vertical_points: &mut Vec<([f32; 3], [f32; 3])>) {
    let vertices = transform_mesh_vertices_for_slicing(mesh, trafo16);
    for tri in &mesh.indices {
        let [fa, fb, fc] = [tri[0], tri[1], tri[2]].map(|i| {
            let v = &vertices[i as usize];
            [v.x, v.y, v.z]
        });
        let [a, b, c] = [fa, fb, fc].map(|f| (f[0] as i64, f[1] as i64));
        // The sign of the mirroring does not matter for 0.
        let d = (b.0 - a.0) * (c.1 - b.1) - (b.1 - a.1) * (c.0 - b.0);
        let degenerate = fa == fb || fa == fc || fb == fc;
        if d == 0 && !degenerate {
            vertical_points.push((std::array::from_fn(|i| (fa[i] + fb[i] + fc[i]) / 3.), vertical_face_normal(fa, fb, fc)));
        }
    }
}

/// The two `project_mesh` overloads of TriangleMeshSlicer.cpp:2403-2427 (TriangleMeshSlicer.hpp:131-141), one
/// implementation per argument list of the C++; `Args` holds the arguments after the mesh.
pub trait ProjectMesh<Args> {
    type Output;
    fn project_mesh(&self, args: Args) -> Self::Output;
}

// TriangleMeshSlicer.cpp:2403-2417
// void project_mesh(const indexed_triangle_set &mesh, const Transform3d &trafo, Polygons *out_top, Polygons *out_bottom,
//     std::function<void()> throw_on_cancel)
// Verified by tests/triangle_mesh_slicer_native_parity.rs (project_mesh_native_parity).
impl<'a> ProjectMesh<(&'a [f64; 16], Option<&'a mut Polygons>, Option<&'a mut Polygons>, &'a dyn Fn())> for indexed_triangle_set {
    type Output = ();
    fn project_mesh(
        &self,
        (trafo, out_top, out_bottom, throw_on_cancel): (&'a [f64; 16], Option<&'a mut Polygons>, Option<&'a mut Polygons>, &'a dyn Fn()),
    ) {
        let zs: [f32; 2] = [-1e10, 1e10];
        let (mut top, mut bottom) =
            slice_mesh_slabs_trafo(self, &zs, trafo, out_top.is_some(), out_bottom.is_some(), throw_on_cancel);
        if let Some(out_top) = out_top {
            *out_top = std::mem::take(&mut top[0]);
        }
        if let Some(out_bottom) = out_bottom {
            let last = bottom.len() - 1;
            *out_bottom = std::mem::take(&mut bottom[last]);
        }
    }
}

// TriangleMeshSlicer.cpp:2419-2427
// Polygons project_mesh(const indexed_triangle_set &mesh, const Transform3d &trafo, std::function<void()> throw_on_cancel)
// Verified by tests/triangle_mesh_slicer_native_parity.rs (project_mesh_native_parity).
impl<'a> ProjectMesh<(&'a [f64; 16], &'a dyn Fn())> for indexed_triangle_set {
    type Output = Polygons;
    fn project_mesh(&self, (trafo, throw_on_cancel): (&'a [f64; 16], &'a dyn Fn())) -> Polygons {
        let zs: [f32; 2] = [-1e10, 1e10];
        let (top, bottom) = slice_mesh_slabs_trafo(self, &zs, trafo, true, true, throw_on_cancel);
        crate::clipper_utils::cpp::Union_::union_(top[0].as_slice(), bottom[bottom.len() - 1].as_slice())
    }
}

/// `make_trafo_for_slicing(Identity.pretranslate(-cx, -cy, 0))` applied to the vertices.
pub fn transform_verts_for_slicing(scaling_factor: f64, cx: f64, cy: f64, verts_in: &[f32]) -> Vec<f32> {
    let mut trafo = [0f64; 16];
    trafo[0] = 1.0;
    trafo[5] = 1.0;
    trafo[10] = 1.0;
    trafo[15] = 1.0;
    trafo[3] = -cx;
    trafo[7] = -cy;
    trafo[11] = 0.0;
    let tf = make_trafo_for_slicing(&trafo, scaling_factor);
    transform_flat(&tf, verts_in, [0.0; 3])
}

/// MultiMaterialSegmentation.cpp:2303 — `tr = trafo().cast<float>() * get_matrix().cast<float>()`,
/// then `tr * v` per vertex.
pub fn transform_verts_affine_f32_pair(a16: &[f64; 16], b16: &[f64; 16], verts_in: &[f32]) -> Vec<f32> {
    let tr = transform3f_mul_transform3f(&transform3d_cast_float(a16), &transform3d_cast_float(b16));
    transform_flat(&tr, verts_in, [0.0; 3])
}

/// `trafo.cast<float>() * v` per vertex.
pub fn transform_verts_affine_f32(trafo: &[f64; 16], verts_in: &[f32]) -> Vec<f32> {
    transform_flat(&transform3d_cast_float(trafo), verts_in, [0.0; 3])
}

// ---------------------------------------------------------------------------
// Cutting a mesh into two halves: TriangleMeshSlicer.cpp:50-56, 323-473,
// 1386-1431, 2279-2401, 2430-2788.
// ---------------------------------------------------------------------------

/// `Vec2f`.
type Vec2f = nalgebra::Vector2<f32>;

/// TriangleMeshSlicer.cpp:50-52 `bool is_equal_for_sort(float lh, float rh)`: the float
/// difference against the double `1e-8`.
pub fn is_equal_for_sort(lh: f32, rh: f32) -> bool {
    ((lh - rh).abs() as f64) <= 1e-8
}

/// TriangleMeshSlicer.cpp:54-56 `bool is_equal(const Vec3f &lh, const Vec3f &rh)`
pub fn is_equal_vec3f(lh: &StlVertex, rh: &StlVertex) -> bool {
    is_equal(lh[0], rh[0]) && is_equal(lh[1], rh[1]) && is_equal(lh[2], rh[2])
}

/// `to_2d(const Vec3f&)`
#[inline]
fn to_2d_f(v: &StlVertex) -> Vec2f {
    Vec2f::new(v.x, v.y)
}

// TriangleMeshSlicer.cpp:322-473
// Return true, if the facet has been sliced and line_out has been filled.
// `slice_facet` with the tolerant `is_equal` comparisons of the cut and the third vertex of the
// edge (`c`) deciding the side of an edge on the plane.
fn slice_facet_for_cut_mesh(
    // Z height of the slice in XY plane. Scaled or unscaled (same as vertices[].z()).
    slice_z: f32,
    // 3 vertices of the triangle, XY scaled. Z scaled or unscaled (same as slice_z).
    vertices: &[StlVertex; 3],
    indices: &StlTriangleVertexIndices,
    edge_ids: &Vec3i,
    idx_vertex_lowest: i32,
    horizontal: bool,
    line_out: &mut IntersectionLine,
) -> FacetSliceType {
    let mut points: [IntersectionPoint; 3] =
        [IntersectionPoint::default(), IntersectionPoint::default(), IntersectionPoint::default()];
    let mut num_points: usize = 0;
    let mut point_on_layer: usize = usize::MAX;

    // Reorder vertices so that the first one is the one with lowest Z.
    // This is needed to get all intersection lines in a consistent order
    // (external on the right of the line)
    for j in 0..3 {
        // loop through facet edges
        let edge_id;
        let (mut a, mut b, c): (usize, usize, usize);
        let (mut a_id, mut b_id): (i32, i32);
        {
            let k = ((idx_vertex_lowest + j) % 3) as usize;
            let l = (k + 1) % 3;
            edge_id = edge_ids[k];
            a_id = indices[k];
            a = k;
            b_id = indices[l];
            b = l;
            c = (k + 2) % 3;
        }

        // Is edge or face aligned with the cutting plane?
        if is_equal(vertices[a].z, slice_z) && is_equal(vertices[b].z, slice_z) {
            // Edge is horizontal and belongs to the current layer.
            // The following rotation of the three vertices may not be efficient, but this branch happens rarely.
            let v0 = &vertices[0];
            let v1 = &vertices[1];
            let v2 = &vertices[2];
            // We may ignore this edge for slicing purposes, but we may still use it for object cutting.
            let result;
            if horizontal {
                // All three vertices are aligned with slice_z.
                line_out.edge_type = FacetEdgeType::Horizontal;
                result = FacetSliceType::Cutting;
                // float differences and products in one expression (the first product fused under
                // -ffp-contract=on), then double
                let normal = (v1.x - v0.x).mul_add(v2.y - v1.y, -((v1.y - v0.y) * (v2.x - v1.x))) as f64;
                if normal < 0.0 {
                    // If normal points downwards this is a bottom horizontal facet so we reverse its point order.
                    std::mem::swap(&mut a, &mut b);
                    std::mem::swap(&mut a_id, &mut b_id);
                }
            } else {
                // Two vertices are aligned with the cutting plane, the third vertex is below or above the cutting plane.
                // Is the third vertex below the cutting plane?
                let third_below = vertices[c].z < slice_z;
                // Two vertices on the cutting plane, the third vertex is below the plane. Consider the edge to be part of the slice
                // only if it is the upper edge.
                // (the bottom most edge resp. vertex of a triangle is not owned by the triangle, but the top most edge resp. vertex is part of the triangle
                // in respect to the cutting plane).
                result = if third_below { FacetSliceType::Slicing } else { FacetSliceType::Cutting };
                if third_below {
                    line_out.edge_type = FacetEdgeType::Top;
                    std::mem::swap(&mut a, &mut b);
                    std::mem::swap(&mut a_id, &mut b_id);
                } else {
                    line_out.edge_type = FacetEdgeType::Bottom;
                }
            }
            // float -> coord_t
            line_out.a.x = vertices[a].x as i64;
            line_out.a.y = vertices[a].y as i64;
            line_out.b.x = vertices[b].x as i64;
            line_out.b.y = vertices[b].y as i64;
            line_out.a_id = a_id;
            line_out.b_id = b_id;
            debug_assert!(line_out.a != line_out.b);
            return result;
        }

        if is_equal(vertices[a].z, slice_z) {
            // Only point a alings with the cutting plane.
            if point_on_layer == usize::MAX || points[point_on_layer].point_id != a_id {
                point_on_layer = num_points;
                let point = &mut points[num_points];
                num_points += 1;
                point.point.x = vertices[a].x as i64;
                point.point.y = vertices[a].y as i64;
                point.point_id = a_id;
            }
        } else if is_equal(vertices[b].z, slice_z) {
            // Only point b alings with the cutting plane.
            if point_on_layer == usize::MAX || points[point_on_layer].point_id != b_id {
                point_on_layer = num_points;
                let point = &mut points[num_points];
                num_points += 1;
                point.point.x = vertices[b].x as i64;
                point.point.y = vertices[b].y as i64;
                point.point_id = b_id;
            }
        } else if (vertices[a].z < slice_z && vertices[b].z > slice_z) || (vertices[b].z < slice_z && vertices[a].z > slice_z) {
            // A general case. The face edge intersects the cutting plane. Calculate the intersection point.
            debug_assert!(a_id != b_id);
            // Sort the edge to give a consistent answer.
            if a_id > b_id {
                std::mem::swap(&mut a_id, &mut b_id);
                std::mem::swap(&mut a, &mut b);
            }
            let (pa, pb) = (vertices[a], vertices[b]);
            let t = (slice_z as f64 - pb.z as f64) / (pa.z as f64 - pb.z as f64);
            if t <= 0.0 {
                if point_on_layer == usize::MAX || points[point_on_layer].point_id != a_id {
                    let point = &mut points[num_points];
                    point.point.x = pa.x as i64;
                    point.point.y = pa.y as i64;
                    point_on_layer = num_points;
                    num_points += 1;
                    point.point_id = a_id;
                }
            } else if t >= 1.0 {
                if point_on_layer == usize::MAX || points[point_on_layer].point_id != b_id {
                    let point = &mut points[num_points];
                    point.point.x = pb.x as i64;
                    point.point.y = pb.y as i64;
                    point_on_layer = num_points;
                    num_points += 1;
                    point.point_id = b_id;
                }
            } else {
                let point = &mut points[num_points];
                // `double(b->x()) + (double(a->x()) - double(b->x())) * t + 0.5`: the product
                // and the first sum are one expression (fused under -ffp-contract=on).
                point.point.x = ((pa.x as f64 - pb.x as f64).mul_add(t, pb.x as f64) + 0.5).floor() as i64;
                point.point.y = ((pa.y as f64 - pb.y as f64).mul_add(t, pb.y as f64) + 0.5).floor() as i64;
                point.edge_id = edge_id;
                num_points += 1;
            }
        }
    }

    // Facets must intersect each plane 0 or 2 times, or it may touch the plane at a single vertex only.
    debug_assert!(num_points < 3);
    if num_points == 2 {
        line_out.edge_type = FacetEdgeType::General;
        line_out.a = points[1].point;
        line_out.b = points[0].point;
        line_out.a_id = points[1].point_id;
        line_out.b_id = points[0].point_id;
        line_out.edge_a_id = points[1].edge_id;
        line_out.edge_b_id = points[0].edge_id;
        // Not a zero lenght edge.
        // FIXME slice_facet() may create zero length edges due to rounding of doubles into coord_t.
        // assert(line_out.a != line_out.b);
        // The plane cuts at least one edge in a general position.
        debug_assert!(line_out.a_id == -1 || line_out.b_id == -1);
        debug_assert!(line_out.edge_a_id != -1 || line_out.edge_b_id != -1);
        // General slicing position, use the segment for both slicing and object cutting.

        return FacetSliceType::Slicing;
    }
    FacetSliceType::NoSlice
}

// Several mesh indices may sit at one position of the cut plane: the intersection vertices
// inserted while splitting the facets, plus the original vertices the plane happens to pass
// through (CAD models often stack a few of those). Shell faces and cap triangles have to agree
// on a single index per position, otherwise the cap does not close the shell and the cut leaves
// open edges behind.
/// TriangleMeshSlicer.cpp:1393-1396
fn cut_plane_xy_equal(l: &Vec2f, r: &Vec2f) -> bool {
    is_equal(l.x, r.x) && is_equal(l.y, r.y)
}

/// libslic3r.h:219-238 `lower_bound_by_predicate(first, last, lower_than_key)`: the binary search
/// of `std::lower_bound` with a one-argument predicate.
fn lower_bound_by_predicate<T>(v: &[T], lower_than_key: impl Fn(&T) -> bool) -> usize {
    let mut first = 0usize;
    let mut count = v.len();
    while count > 0 {
        let mut it = first;
        let step = count / 2;
        it += step;
        if lower_than_key(&v[it]) {
            it += 1;
            first = it;
            count -= step + 1;
        } else {
            count = step;
        }
    }
    first
}

// Index the welded map holds for a cut plane position, -1 when the position is not in the map.
// The accepted distance is much wider than the rounding the cap coordinates went through, so the
// closest entry is taken rather than the first one hit: several distinct positions may be within
// the tolerance and only the closest one is the vertex the shell uses here.
/// TriangleMeshSlicer.cpp:1402-1429
fn find_cut_plane_vertex_index(map_vertex_to_index: &[(Vec2f, i32)], v: &Vec2f) -> i32 {
    let mut best_idx: i32 = -1;
    let mut best_dist: f32 = 0.0;
    let mut consider = |e: &(Vec2f, i32)| {
        if !cut_plane_xy_equal(&e.0, v) {
            return;
        }
        // `(e.first - v).squaredNorm()` of a Vec2f: the redux of the two squares.
        let d = e.0 - v;
        let dist = d.x * d.x + d.y * d.y;
        if best_idx == -1 || dist < best_dist || (dist == best_dist && e.1 < best_idx) {
            best_idx = e.1;
            best_dist = dist;
        }
    };
    let it = lower_bound_by_predicate(map_vertex_to_index, |l: &(Vec2f, i32)| {
        l.0.x < v.x || (is_equal_for_sort(l.0.x, v.x) && l.0.y < v.y)
    });
    // is_equal() accepts a wider distance than the sort key, so candidates sit on either side.
    let mut cur = it;
    while cur < map_vertex_to_index.len() && is_equal(map_vertex_to_index[cur].0.x, v.x) {
        consider(&map_vertex_to_index[cur]);
        cur += 1;
    }
    let mut cur = it;
    while cur != 0 {
        cur -= 1;
        if !is_equal(map_vertex_to_index[cur].0.x, v.x) {
            break;
        }
        consider(&map_vertex_to_index[cur]);
    }
    best_idx
}

// Remove duplicates of slice_vertices, optionally triangulate the cut.
/// TriangleMeshSlicer.cpp:2279-2401 `triangulate_slice`
///
/// FIDELITY-NOTE: the cap triangles come from `tesselate::triangulate_expolygons_3d`, which runs
/// earcut where the C++ runs the GLU tesselator (see tesselate.rs): the caps of a cut cover the
/// same region with other triangles. Everything else (the welding of the cut plane vertices, the
/// shell faces) follows the C++.
fn triangulate_slice(
    its: &mut indexed_triangle_set,
    lines: &mut IntersectionLines,
    slice_vertices: &mut Vec<i32>,
    // Z height of the slice.
    z: f32,
    triangulate: bool,
    normals_down: bool,
    mut src_faces: Option<&mut Vec<i32>>,
    section_vertices_map: &std::collections::BTreeMap<i32, StlVertex>,
) {
    // libslic3r.h:205-209 sort_remove_duplicates
    slice_vertices.sort();
    slice_vertices.dedup();

    // 1) Create map of the cut plane vertices from positions to mesh indices.
    // As the caller will likely add duplicate points when intersecting triangle edges, there will be duplicates.
    // The original vertices the plane passes through are registered as well, so that a stack of
    // coincident vertices ends up in a single group of step 2 instead of forking shell and cap.
    let mut map_vertex_to_index: Vec<(Vec2f, i32)> = Vec::with_capacity(slice_vertices.len() + section_vertices_map.len());
    for &i in slice_vertices.iter() {
        map_vertex_to_index.push((to_2d_f(&its.vertices[i as usize]), i));
    }
    for (&kvp_first, _) in section_vertices_map.iter() {
        if kvp_first >= 0 && kvp_first < its.vertices.len() as i32 && is_equal(its.vertices[kvp_first as usize].z, z) {
            map_vertex_to_index.push((to_2d_f(&its.vertices[kvp_first as usize]), kvp_first));
        }
    }
    crate::clipper::libcxx_sort(&mut map_vertex_to_index, |l: &(Vec2f, i32), r: &(Vec2f, i32)| {
        l.0.x < r.0.x || (is_equal_for_sort(l.0.x, r.0.x) && (l.0.y < r.0.y || (is_equal_for_sort(l.0.y, r.0.y) && l.1 < r.1)))
    });

    // 2) Discover duplicate points on the slice. Remap duplicate vertices to a vertex with a lowest index.
    //    Remove denegerate triangles, if they happen to be created by merging duplicate vertices.
    //    Every entry lies on the cut plane, so entries sharing a position describe the same point
    //    and the lowest index becomes the one index both the shell and the cap below refer to.
    {
        let mut map_duplicate_vertex: Vec<i32> = vec![-1; its.vertices.len()];
        let mut grouped: Vec<u8> = vec![0; map_vertex_to_index.len()];
        let mut i: i32 = 0;
        while i < map_vertex_to_index.len() as i32 {
            let iu = i as usize;
            if grouped[iu] != 0 {
                i += 1;
                continue;
            }
            let ipos = map_vertex_to_index[iu].0;
            // The entries are ordered by x alone, so the ones describing this position are not
            // necessarily adjacent: another vertex of the same x band but of a far away y may sit
            // between them. Walk the whole band and collect what is close to this anchor, rather
            // than stopping at the first neighbour that does not match.
            let mut band_end = iu;
            while band_end < map_vertex_to_index.len() && is_equal(ipos.x, map_vertex_to_index[band_end].0.x) {
                band_end += 1;
            }
            let mut iidx = map_vertex_to_index[iu].1;
            for t in iu + 1..band_end {
                if grouped[t] == 0 && cut_plane_xy_equal(&ipos, &map_vertex_to_index[t].0) {
                    iidx = iidx.min(map_vertex_to_index[t].1);
                }
            }
            for t in iu..band_end {
                if grouped[t] != 0 || !cut_plane_xy_equal(&ipos, &map_vertex_to_index[t].0) {
                    continue;
                }
                grouped[t] = 1;
                if map_vertex_to_index[t].1 != iidx {
                    map_duplicate_vertex[map_vertex_to_index[t].1 as usize] = iidx;
                }
                // Keep every registered position pointing at the canonical index instead of keeping
                // the group representative alone: the tolerant comparison is not transitive, so a cap
                // vertex may well match one member of the group while missing that representative.
                map_vertex_to_index[t].1 = iidx;
            }
            i += 1;
        }
        debug_assert!(src_faces.as_ref().map_or(true, |s| s.len() == its.indices.len()));
        let mut i: usize = 0;
        while i < its.indices.len() {
            {
                let f = &mut its.indices[i];
                // Remap the face vertices that lost against another index of the same position.
                for k in 0..3 {
                    if f[k] >= 0 && f[k] < map_duplicate_vertex.len() as i32 && map_duplicate_vertex[f[k] as usize] >= 0 {
                        f[k] = map_duplicate_vertex[f[k] as usize];
                    }
                }
            }
            let f = its.indices[i];
            if f[0] == f[1] || f[0] == f[2] || f[1] == f[2] {
                // Remove degenerate face.
                let back = *its.indices.last().unwrap();
                its.indices[i] = back;
                its.indices.pop();
                if let Some(src_faces) = src_faces.as_deref_mut() {
                    let back = *src_faces.last().unwrap();
                    src_faces[i] = back;
                    src_faces.pop();
                }
            } else {
                // Keep the face.
                i += 1;
            }
        }
    }

    if triangulate {
        let idx_vertex_new_first = its.vertices.len();
        let triangles =
            crate::tesselate::triangulate_expolygons_3d(&make_expolygons_simple(lines), z as f64, normals_down).unwrap_or_default();
        let mut i = 0usize;
        while i < triangles.len() {
            let mut facet = StlTriangleVertexIndices::new(0, 0, 0);
            for j in 0..3 {
                let t = triangles[i];
                i += 1;
                let v = StlVertex::new(t.x as f32, t.y as f32, t.z as f32);
                // The cap lies on the cut plane, so the map welded above yields the very index the shell uses.
                let mut idx = find_cut_plane_vertex_index(&map_vertex_to_index, &to_2d_f(&v));
                if idx == -1 {
                    // Try to find the vertex in the list of newly added vertices. Those vertices are not matched on the cut and they shall be rare.
                    for k in idx_vertex_new_first..its.vertices.len() {
                        if its.vertices[k] == v {
                            idx = k as i32;
                            break;
                        }
                    }
                    if idx == -1 {
                        idx = its.vertices.len() as i32;
                        its.vertices.push(v);
                    }
                }
                facet[j] = idx;
            }
            if facet[0] != facet[1] && facet[0] != facet[2] && facet[1] != facet[2] {
                its.indices.push(facet);
            }
        }
    }

    // Remove vertices, which are not referenced by any face.
    crate::triangle_mesh::its_compactify_vertices(its, true);

    // Degenerate faces should not be created.
    // its_remove_degenerate_faces(its);
}

/// Tesselate.hpp:13-14
const NORMALS_UP: bool = false;
const NORMALS_DOWN: bool = true;

/// TriangleMeshSlicer.cpp:2430-2714 `cut_mesh(mesh, z, upper, lower, triangulate_caps,
/// upper_src_faces, lower_src_faces, progress, cancel)`: the faces above `z` into `upper`, those
/// below into `lower`, the faces the plane crosses split, the caps triangulated when asked
/// (`triangulate_caps` defaults to true in the C++). `None` is the C++ `nullptr`.
#[allow(clippy::too_many_arguments)]
pub fn cut_mesh(
    mesh: &indexed_triangle_set,
    z: f32,
    mut upper: Option<&mut indexed_triangle_set>,
    mut lower: Option<&mut indexed_triangle_set>,
    triangulate_caps: bool,
    mut upper_src_faces: Option<&mut Vec<i32>>,
    mut lower_src_faces: Option<&mut Vec<i32>>,
    progress: Option<&dyn Fn(i32)>,
    cancel: Option<&dyn Fn() -> bool>,
) {
    debug_assert!(upper.is_some() || lower.is_some());
    if upper.is_none() && lower.is_none() {
        return;
    }

    // BOOST_LOG_TRIVIAL(trace) << "slicing object";

    if let Some(upper) = upper.as_deref_mut() {
        *upper = indexed_triangle_set::default();
        upper.vertices = mesh.vertices.clone();
        upper.indices.reserve(mesh.indices.len());
        if let Some(upper_src_faces) = upper_src_faces.as_deref_mut() {
            upper_src_faces.clear();
            upper_src_faces.reserve(mesh.indices.len());
        }
    }

    if let Some(lower) = lower.as_deref_mut() {
        *lower = indexed_triangle_set::default();
        lower.vertices = mesh.vertices.clone();
        lower.indices.reserve(mesh.indices.len());
        if let Some(lower_src_faces) = lower_src_faces.as_deref_mut() {
            lower_src_faces.clear();
            lower_src_faces.reserve(mesh.indices.len());
        }
    }

    // To triangulate the caps after slicing.
    let mut upper_lines: IntersectionLines = Vec::new();
    let mut lower_lines: IntersectionLines = Vec::new();
    let mut upper_slice_vertices: Vec<i32> = Vec::new();
    let mut lower_slice_vertices: Vec<i32> = Vec::new();
    let facets_edge_ids: Vec<Vec3i> = its_face_edge_ids(mesh);
    // std::map<int, Vec3f*>: the keys are what is read.
    let mut section_vertices_map: std::collections::BTreeMap<i32, StlVertex> = std::collections::BTreeMap::new();

    // Report / poll in chunks: the callbacks reach a mutex and a condition variable, so
    // doing it per facet would cost more than the slicing itself. One chunk of a large
    // mesh takes single-digit milliseconds, which is short enough for a responsive Cancel.
    const PROGRESS_CHUNK_FACETS: i32 = 8192;
    // Leave the last 20% of the range to the two cap triangulations below.
    const SLICE_PERCENT_SPAN: i32 = 80;
    let facet_count = mesh.indices.len() as i32;
    let mut canceled = false;

    // libslic3r.h:52 EPSILON
    const EPSILON: f64 = 1e-4;

    for facet_idx in 0..facet_count {
        if facet_idx % PROGRESS_CHUNK_FACETS == 0 {
            if let Some(cancel) = cancel {
                if cancel() {
                    canceled = true;
                    break;
                }
            }
            // Widened: facet_idx * 80 overflows int past ~2.7e7 facets, which large scans reach.
            if let Some(progress) = progress {
                progress((facet_idx as i64 * SLICE_PERCENT_SPAN as i64 / facet_count as i64) as i32);
            }
        }
        let facet = mesh.indices[facet_idx as usize];
        let vertices: [StlVertex; 3] =
            [mesh.vertices[facet[0] as usize], mesh.vertices[facet[1] as usize], mesh.vertices[facet[2] as usize]];
        let min_z = vertices[0].z.min(vertices[1].z.min(vertices[2].z));
        let max_z = vertices[0].z.max(vertices[1].z.max(vertices[2].z));

        for i in 0..3 {
            if is_equal(z, vertices[i].z) && !section_vertices_map.contains_key(&facet[i]) {
                section_vertices_map.insert(facet[i], StlVertex::new(vertices[i].x, vertices[i].y, vertices[i].z));
            }
        }
        // intersect facet with cutting plane
        let mut line = IntersectionLine::default();
        let idx_vertex_lowest: i32 = if is_equal(vertices[1].z, min_z) {
            1
        } else if is_equal(vertices[2].z, min_z) {
            2
        } else {
            0
        };
        let mut slice_type = FacetSliceType::NoSlice;
        if (z as f64) > min_z as f64 - EPSILON && (z as f64) < max_z as f64 + EPSILON {
            let mut vertices_scaled: [StlVertex; 3] = [StlVertex::zeros(); 3];
            for i in 0..3 {
                let src = &vertices[i];
                let dst = &mut vertices_scaled[i];
                // scale_(val) = ((val) / SCALING_FACTOR), stored as float
                dst.x = (src.x as f64 / crate::libslic3r::scaling_factor()) as f32;
                dst.y = (src.y as f64 / crate::libslic3r::scaling_factor()) as f32;
                dst.z = src.z;
            }
            slice_type = slice_facet_for_cut_mesh(
                z,
                &vertices_scaled,
                &mesh.indices[facet_idx as usize],
                &facets_edge_ids[facet_idx as usize],
                idx_vertex_lowest,
                is_equal(min_z, max_z),
                &mut line,
            );
        }

        if slice_type != FacetSliceType::NoSlice {
            // Save intersection lines for generating correct triangulations.
            if line.edge_type == FacetEdgeType::Top {
                lower_lines.push(line.clone());
                lower_slice_vertices.push(line.a_id);
                lower_slice_vertices.push(line.b_id);
            } else if line.edge_type == FacetEdgeType::Bottom {
                upper_lines.push(line.clone());
                upper_slice_vertices.push(line.a_id);
                upper_slice_vertices.push(line.b_id);
            } else if line.edge_type == FacetEdgeType::General {
                lower_lines.push(line.clone());
                upper_lines.push(line.clone());
            }
        }

        if min_z > z || (is_equal(min_z, z) && max_z > z) {
            // facet is above the cut plane and does not belong to it
            if let Some(upper) = upper.as_deref_mut() {
                upper.indices.push(facet);
                if let Some(upper_src_faces) = upper_src_faces.as_deref_mut() {
                    upper_src_faces.push(facet_idx);
                }
            }
        } else if max_z < z || (is_equal(max_z, z) && min_z < z) {
            // facet is below the cut plane and does not belong to it
            if let Some(lower) = lower.as_deref_mut() {
                lower.indices.push(facet);
                if let Some(lower_src_faces) = lower_src_faces.as_deref_mut() {
                    lower_src_faces.push(facet_idx);
                }
            }
        } else if min_z < z && max_z > z {
            // Facet is cut by the slicing plane.
            debug_assert!(slice_type == FacetSliceType::Slicing);
            debug_assert!(line.edge_type == FacetEdgeType::General);
            debug_assert!(line.edge_a_id != -1);
            debug_assert!(line.edge_b_id != -1);

            // look for the vertex on whose side of the slicing plane there are no other vertices
            let isolated_vertex: i32;
            let mut isolated_vertex_option: i32 = -1;
            let list: [i32; 3] = [0, 1, 2];
            let get_third = |isolated_vertex: i32, temp: i32| -> i32 {
                // not use vertex data
                for i in 0..list.len() {
                    if list[i] != isolated_vertex && list[i] != temp {
                        return list[i];
                    }
                }
                -1
            };
            if is_equal(vertices[0].z, z) {
                isolated_vertex = if vertices[1].z > z { 1 } else { 2 };
                isolated_vertex_option = get_third(isolated_vertex, 0);
            } else if is_equal(vertices[1].z, z) {
                isolated_vertex = if vertices[2].z > z { 2 } else { 0 };
                isolated_vertex_option = get_third(isolated_vertex, 1);
            } else if is_equal(vertices[2].z, z) {
                isolated_vertex = if vertices[0].z > z { 0 } else { 1 };
                isolated_vertex_option = get_third(isolated_vertex, 2);
            } else {
                isolated_vertex = if (vertices[0].z > z) == (vertices[1].z > z) {
                    2
                } else if (vertices[1].z > z) == (vertices[2].z > z) {
                    0
                } else {
                    1
                };
            }
            // get vertices starting from the isolated one
            let mut v0v1 = StlVertex::zeros();
            let mut v2v0 = StlVertex::zeros();
            // Unscale to doubles first, then to floats to reach the same accuracy as triangulate_expolygons_2d().
            let unscaled_3d = |p: &Point| -> StlVertex {
                StlVertex::new((p.x as f64 * crate::libslic3r::scaling_factor()) as f32, (p.y as f64 * crate::libslic3r::scaling_factor()) as f32, z)
            };
            let mut calc_isolated_vertex = |iv: i32, is_find: &mut bool| {
                debug_assert!(
                    facets_edge_ids[facet_idx as usize][iv as usize] == line.edge_a_id
                        || facets_edge_ids[facet_idx as usize][iv as usize] == line.edge_b_id
                );
                *is_find = true;
                if facets_edge_ids[facet_idx as usize][iv as usize] == line.edge_a_id {
                    v0v1 = unscaled_3d(&line.a);
                    v2v0 = unscaled_3d(&line.b);
                } else if facets_edge_ids[facet_idx as usize][iv as usize] == line.edge_b_id {
                    v0v1 = unscaled_3d(&line.b);
                    v2v0 = unscaled_3d(&line.a);
                } else {
                    *is_find = false;
                }
            };
            let mut find_isolated_vertex = false;
            let mut iv: i32;
            calc_isolated_vertex(isolated_vertex, &mut find_isolated_vertex);
            if !find_isolated_vertex && isolated_vertex_option != -1 {
                calc_isolated_vertex(isolated_vertex_option, &mut find_isolated_vertex);
                if !find_isolated_vertex {
                    // BOOST_LOG_TRIVIAL(trace) << "error:could not find isolated_vertex";
                    continue;
                }
                iv = isolated_vertex_option;
            } else {
                iv = isolated_vertex;
            }
            let v0 = vertices[iv as usize];
            let iv0 = facet[iv as usize];
            iv += 1;
            if iv == 3 {
                iv = 0;
            }
            let v1 = vertices[iv as usize];
            let iv1 = facet[iv as usize];
            iv += 1;
            if iv == 3 {
                iv = 0;
            }
            let v2 = vertices[iv as usize];
            let iv2 = facet[iv as usize];

            // intersect v0-v1 and v2-v0 with cutting plane and make new vertices
            let mut new_vertex = |a: &StlVertex,
                                  ia: i32,
                                  b: &StlVertex,
                                  ib: i32,
                                  c: &StlVertex,
                                  ic: i32,
                                  new_pt: &StlVertex,
                                  is_new_vertex: &mut bool|
             -> (i32, i32) {
                let mut iupper: i32 = -1;
                let mut ilower: i32 = -1;
                *is_new_vertex = false;
                if is_equal_vec3f(new_pt, a) {
                    iupper = ia;
                    ilower = ia;
                } else if is_equal_vec3f(new_pt, b) {
                    iupper = ib;
                    ilower = ib;
                } else if is_equal_vec3f(new_pt, c) {
                    iupper = ic;
                    ilower = ic;
                } else {
                    // Insert a new vertex into upper / lower.
                    *is_new_vertex = true;
                    if let Some(upper) = upper.as_deref_mut() {
                        iupper = upper.vertices.len() as i32;
                        upper.vertices.push(*new_pt);
                        upper_slice_vertices.push(iupper);
                    }
                    if let Some(lower) = lower.as_deref_mut() {
                        ilower = lower.vertices.len() as i32;
                        lower.vertices.push(*new_pt);
                        lower_slice_vertices.push(ilower);
                    }
                }
                (iupper, ilower)
            };
            let mut is_new_vertex_v0v1 = false;
            let mut is_new_vertex_v2v0 = false;
            let (iv0v1_upper, iv0v1_lower) = new_vertex(&v1, iv1, &v0, iv0, &v2, iv2, &v0v1, &mut is_new_vertex_v0v1);
            let (iv2v0_upper, iv2v0_lower) = new_vertex(&v2, iv2, &v0, iv0, &v1, iv1, &v2v0, &mut is_new_vertex_v2v0);
            // `new_face(its, i, j, k)`: `its == upper` / `its == lower` pick the source face list.
            fn new_face(its: Option<&mut indexed_triangle_set>, src_faces: Option<&mut Vec<i32>>, facet_idx: i32, i: i32, j: i32, k: i32) {
                if let Some(its) = its {
                    if i != j && i != k && j != k {
                        its.indices.push(StlTriangleVertexIndices::new(i, j, k));
                        if let Some(src_faces) = src_faces {
                            src_faces.push(facet_idx);
                        }
                    }
                }
            }
            macro_rules! new_face_upper {
                ($i:expr, $j:expr, $k:expr) => {
                    new_face(upper.as_deref_mut(), upper_src_faces.as_deref_mut(), facet_idx, $i, $j, $k)
                };
            }
            macro_rules! new_face_lower {
                ($i:expr, $j:expr, $k:expr) => {
                    new_face(lower.as_deref_mut(), lower_src_faces.as_deref_mut(), facet_idx, $i, $j, $k)
                };
            }
            if is_new_vertex_v0v1 && is_new_vertex_v2v0 {
                if v0.z > z {
                    new_face_upper!(iv0, iv0v1_upper, iv2v0_upper);
                    new_face_lower!(iv1, iv2, iv0v1_lower);
                    new_face_lower!(iv2, iv2v0_lower, iv0v1_lower);
                } else {
                    new_face_upper!(iv1, iv2, iv0v1_upper);
                    new_face_upper!(iv2, iv2v0_upper, iv0v1_upper);
                    new_face_lower!(iv0, iv0v1_lower, iv2v0_lower);
                }
            } else if is_new_vertex_v0v1 {
                if v0.z > z {
                    new_face_upper!(iv0, iv0v1_upper, iv2);
                    new_face_lower!(iv1, iv2, iv0v1_lower);
                } else {
                    new_face_lower!(iv0, iv0v1_lower, iv2);
                    new_face_upper!(iv1, iv2, iv0v1_upper);
                }
            } else if is_new_vertex_v2v0 {
                if v0.z > z {
                    new_face_upper!(iv0, iv1, iv2v0_upper);
                    new_face_lower!(iv1, iv2, iv2v0_lower);
                } else {
                    new_face_lower!(iv0, iv1, iv2v0_lower);
                    new_face_upper!(iv1, iv2, iv2v0_upper);
                }
            }
        }
    }

    if !canceled {
        if let Some(upper) = upper.as_deref_mut() {
            if let Some(progress) = progress {
                progress(SLICE_PERCENT_SPAN);
            }
            triangulate_slice(
                upper,
                &mut upper_lines,
                &mut upper_slice_vertices,
                z,
                triangulate_caps,
                NORMALS_DOWN,
                upper_src_faces.as_deref_mut(),
                &section_vertices_map,
            );
            if let Some(upper_src_faces) = upper_src_faces.as_deref_mut() {
                debug_assert!(upper_src_faces.len() <= upper.indices.len());
                upper_src_faces.resize(upper.indices.len(), -1);
                debug_assert!(upper_src_faces.len() == upper.indices.len());
            }
        }
    }

    if !canceled {
        if let Some(lower) = lower.as_deref_mut() {
            if let Some(progress) = progress {
                progress(90);
            }
            triangulate_slice(
                lower,
                &mut lower_lines,
                &mut lower_slice_vertices,
                z,
                triangulate_caps,
                NORMALS_UP,
                lower_src_faces.as_deref_mut(),
                &section_vertices_map,
            );
            if let Some(lower_src_faces) = lower_src_faces.as_deref_mut() {
                debug_assert!(lower_src_faces.len() <= lower.indices.len());
                lower_src_faces.resize(lower.indices.len(), -1);
                debug_assert!(lower_src_faces.len() == lower.indices.len());
            }
        }
    }
    if !canceled {
        if let Some(progress) = progress {
            progress(100);
        }
    }
    // The map owns these; triangulate_slice() above only reads them.
}

// BBS: implement plane cut with cgal
/// TriangleMeshSlicer.cpp:2717-2725 `calc_plane_normal(const std::array<Vec3d, 4>& plane_points)`
fn calc_plane_normal(plane_points: &[crate::geometry::geometry::Vec3d; 4]) -> crate::geometry::geometry::Vec3d {
    use crate::geometry::geometry::eigen;
    let v01 = plane_points[1] - plane_points[0];
    let v12 = plane_points[2] - plane_points[1];

    let mut plane_normal = eigen::cross3(&v01, &v12);
    eigen::normalize3(&mut plane_normal);
    plane_normal
}

/// The `cut_mesh` overload by the plane of four points (TriangleMeshSlicer.hpp:142-148,
/// TriangleMeshSlicer.cpp:2727-2788) under the C++ name, as a method of the mesh; the overload by a height z
/// (2430-2715) is the free function [`cut_mesh`].
pub trait CutMesh<Args> {
    fn cut_mesh(&self, args: Args);
}

// TriangleMeshSlicer.cpp:2727-2788
// void cut_mesh(const indexed_triangle_set& mesh, std::array<Vec3d, 4> plane_points, indexed_triangle_set* upper,
//     indexed_triangle_set* lower, bool triangulate_caps)
// The body is [`cut_mesh_plane_points`].
impl<'a> CutMesh<([crate::geometry::geometry::Vec3d; 4], Option<&'a mut indexed_triangle_set>, Option<&'a mut indexed_triangle_set>, bool)>
    for indexed_triangle_set
{
    fn cut_mesh(
        &self,
        (plane_points, upper, lower, triangulate_caps): (
            [crate::geometry::geometry::Vec3d; 4],
            Option<&'a mut indexed_triangle_set>,
            Option<&'a mut indexed_triangle_set>,
            bool,
        ),
    ) {
        cut_mesh_plane_points(self, plane_points, upper, lower, triangulate_caps)
    }
}

/// TriangleMeshSlicer.cpp:2727-2788 `cut_mesh(mesh, std::array<Vec3d, 4> plane_points, upper,
/// lower, triangulate_caps)`: the cut by the plane of four points (model object coordinates): the
/// mesh is moved to put the plane at z = 0, cut there, and moved back. As in the C++, the cuts it
/// makes triangulate their caps whatever `triangulate_caps` says.
pub fn cut_mesh_plane_points(
    mesh: &indexed_triangle_set,
    mut plane_points: [crate::geometry::geometry::Vec3d; 4],
    mut upper: Option<&mut indexed_triangle_set>,
    mut lower: Option<&mut indexed_triangle_set>,
    _triangulate_caps: bool,
) {
    use crate::geometry::geometry::{eigen, Vec3d};
    // libslic3r.h:52 EPSILON
    const EPSILON: f64 = 1e-4;

    debug_assert!(upper.is_some() || lower.is_some());
    if upper.is_none() && lower.is_none() {
        return;
    }

    // BOOST_LOG_TRIVIAL(trace) << "slicing object";

    let mut plane_normal = calc_plane_normal(&plane_points);
    if plane_normal[0].abs() < EPSILON && plane_normal[1].abs() < EPSILON {
        cut_mesh(mesh, plane_points[0][2] as f32, upper, lower, true, None, None, None, None);
        return;
    }

    // BBS
    if plane_normal[2].abs() < EPSILON {
        // keep the side on the normal direction
    } else if plane_normal[2] < 0.0 {
        plane_points.reverse();
    }
    plane_normal = calc_plane_normal(&plane_points);

    let mut mid_point = Vec3d::new(0.0, 0.0, 0.0);
    for pt in plane_points.iter() {
        mid_point += pt;
    }
    mid_point /= plane_points.len() as f64;
    let mut movement = -mid_point;

    let mut axis = Vec3d::new(0.0, 0.0, 0.0);
    let mut phi = 0.0;
    let mut matrix = nalgebra::Matrix3::<f64>::identity();
    crate::geometry::geometry::rotation_from_two_vectors(plane_normal, Vec3d::new(0.0, 0.0, 1.0), &mut axis, &mut phi, Some(&mut matrix));
    let angles = crate::geometry::geometry::extract_euler_angles_from_matrix(&matrix);

    movement = eigen::mat3_mul_vec(&matrix, &movement);
    let mut transfo = eigen::identity();
    eigen::translate(&mut transfo, &movement);
    let rot = eigen::mat3_mul(
        &eigen::mat3_mul(
            &crate::model::eigen_angle_axis_matrix3(angles[2], &Vec3d::new(0.0, 0.0, 1.0)),
            &crate::model::eigen_angle_axis_matrix3(angles[1], &Vec3d::new(0.0, 1.0, 0.0)),
        ),
        &crate::model::eigen_angle_axis_matrix3(angles[0], &Vec3d::new(1.0, 0.0, 0.0)),
    );
    eigen::rotate(&mut transfo, &rot);

    // admesh/stl.h its_transform(its, const Transform3d&): `(t * v.cast<double>()).cast<float>()`
    let its_transform = |its: &mut indexed_triangle_set, t: &crate::geometry::geometry::Transform3d| {
        for v in its.vertices.iter_mut() {
            let p = eigen::transform_mul_vec(t, &Vec3d::new(v.x as f64, v.y as f64, v.z as f64));
            *v = StlVertex::new(p.x as f32, p.y as f32, p.z as f32);
        }
    };
    let mut mesh_temp = mesh.clone();
    its_transform(&mut mesh_temp, &transfo);
    cut_mesh(&mesh_temp, 0.0, upper.as_deref_mut(), lower.as_deref_mut(), true, None, None, None, None);

    let transfo_inv = eigen::transform_inverse(&transfo);
    if let Some(upper) = upper.as_deref_mut() {
        its_transform(upper, &transfo_inv);
    }

    if let Some(lower) = lower.as_deref_mut() {
        its_transform(lower, &transfo_inv);
    }
}
