//! Faithful 1:1 port of BambuStudio `src/libslic3r/MultiMaterialSegmentation.cpp`.
//!
//! Returns MMU segmentation based on painting in the MMU segmentation gizmo, and
//! the fuzzy-skin variant.
//!
//! coord_t -> i64, coordf_t -> f64. Voronoi access goes through the `boostvoronoi`
//! crate (same backend as `geometry::voronoi_diagram`).
//!
//! PORTING STATUS (see report): the self-contained graph + painted-line + colorize
//! algorithms are ported line-by-line, including the EdgeGrid-driven
//! `PaintedLineVisitor` / `post_process_painted_lines` / `colorize_contour(s)` and the
//! Clipper-driven `cut_segmented_layers` / `merge_segmented_layers`. The top-level
//! entry points `multi_material_segmentation_by_painting` /
//! `fuzzy_skin_segmentation_by_painting`, plus `mmu_segmentation_top_and_bottom_layers`,
//! remain BLOCKED on ModelVolume::mmu_segmentation_facets / fuzzy_skin_facets (facet
//! annotations are not stored on the Rust ModelVolume) and `slice_mesh_slabs` (not
//! ported); those are documented as BLOCKED below and not faked.

use crate::libslic3r::PointRound;
use boostvoronoi::prelude as bv;

use crate::clipper_utils::{
    closing, difference, offset_expolygons, union_ex, union_polygons_ex, OffsetJoinType,
};
use crate::edge_grid::{Contour, EdgeGrid};
use crate::boost_polygon_voronoi::{SOURCE_CATEGORY_SEGMENT_START_POINT, SOURCE_CATEGORY_SINGLE_POINT};
use crate::geometry::voronoi_diagram::VoronoiDiagram;
use crate::geometry::voronoi_utils::{VdColors, VoronoiSegment};
use crate::geometry::{
    BoundingBox, BoundingBoxF, ExPolygon, ExPolygons, Line, LineF, Point, PointF, Polygon,
};
use crate::libslic3r::{EPSILON, scaled_epsilon};
use crate::normal_utils::{indexed_triangle_set, Vec3f};
use crate::{scale, Coord};

use std::collections::HashMap;
use std::collections::HashSet;
use std::f64::consts::PI;

// In MultiMaterialSegmentation.cpp, `Vec2d` is a *scaled* double (a scaled-integer Point
// widened to double via Eigen `.cast<double>()`, WITHOUT applying SCALING_FACTOR), and the
// inverse `.cast<coord_t>()` is a plain numeric truncation back to i64. The crate's PointF
// conversions (`to_f64`/`From`) instead apply SCALING_FACTOR (unscaled-mm convention), which
// would corrupt this algorithm. So we cast numerically inline here, matching C++ exactly.

// Mirrors `point.cast<double>()` for a scaled-integer Point (no SCALING_FACTOR applied).
#[inline]
fn pt_to_vec2d(p: Point) -> PointF {
    PointF::new(p.x as f64, p.y as f64)
}

// Mirrors `vec2d.cast<coord_t>()` (truncation toward zero, like Eigen's cast to integer).
#[inline]
fn vec2d_to_pt(v: PointF) -> Point {
    Point::new(v.x as Coord, v.y as Coord)
}

// scale_(mm) — C++ macro `scale_` rounds mm * SCALING_FACTOR to coord_t. We keep it as f64
// where the C++ result feeds a double comparison (e.g. `scale_(0.1f)` against a length).
#[inline]
fn scale_(mm: f64) -> Coord {
    scale(mm)
}

// `scaled<coord_t>(0.01)` of `remove_duplicates(..., scaled<coord_t>(0.01), PI/6)` on the segmentation's input
// (MultiMaterialSegmentation.cpp:2205, 2259, 2520): Point.hpp:537-541 divides by the double SCALING_FACTOR and
// converts by truncation, and 0.01 / 0.00001 is 999.9999999999999 in double, so the length is 999 and a point
// 999.3 units after its predecessor stays. Gate MMS_DEDUP_EPS_TRUNC (faithful); `=0` keeps the earlier rounded 1000.
fn pin_dedup_eps_0_01() -> Coord {
    if crate::faithful_gate("MMS_DEDUP_EPS_TRUNC") {
        (0.01 / crate::libslic3r::scaling_factor()) as Coord
    } else {
        scale_(0.01)
    }
}

// `coord_t(scale_(10.))`, the cell size of the edge grids the painted triangles are projected on
// (MultiMaterialSegmentation.cpp:2288): the macro `scale_(val) = val / SCALING_FACTOR` (libslic3r.h:58, 81) in
// double, converted by truncation, and 10 / 0.00001 is 999999.9999999999 in double, so a cell is 999999 units
// wide, not 1000000. The cells decide which contour segments a painted line is tested against
// (EdgeGrid.hpp:291-366), so one more or one fewer painted line can result. Gate MMS_GRID_RES_TRUNC (faithful);
// `=0` keeps the earlier rounded 1000000.
fn pin_edge_grid_resolution() -> Coord {
    if crate::faithful_gate("MMS_GRID_RES_TRUNC") {
        (10. / crate::libslic3r::scaling_factor()) as Coord
    } else {
        scale_(10.)
    }
}

// `Slic3r::sqr(scale_(0.1f))` (MultiMaterialSegmentation.cpp:1436-1437, 2195): the macro
// `scale_(val) = val / SCALING_FACTOR` (libslic3r.h:58, 81) on the FLOAT 0.1f, in double, not
// rounded to an integer: 10000.000149011612^2 = 100000002.98.... Gate MMS_MIN_AREA_PIN (faithful;
// R940: the three fixtures are byte-identical on and off and the Majora segmentation dump against
// the pin is unchanged); `=0` keeps the earlier rounded `scale_(0.1)^2 = 1e8`.
fn pin_min_area_0_1f() -> f64 {
    if crate::faithful_gate("MMS_MIN_AREA_PIN") {
        // libslic3r.h:58 SCALING_FACTOR = 0.00001 (the crate-root `SCALING_FACTOR` is 1e5).
        sqr_f64((0.1f32 as f64) / crate::libslic3r::scaling_factor())
    } else {
        sqr_f64(scale_(0.1) as f64)
    }
}

// MultiMaterialSegmentation.hpp:13
/// `ColoredLine` — a contour `Line` tagged with a color (extruder index) and the
/// polygon/local-line indices it belongs to.
#[derive(Clone, Copy, Debug, Default)]
pub struct ColoredLine {
    // MultiMaterialSegmentation.hpp:15
    pub line: Line,
    // MultiMaterialSegmentation.hpp:16
    pub color: i32,
    // MultiMaterialSegmentation.hpp:17
    pub poly_idx: i32,
    // MultiMaterialSegmentation.hpp:18
    pub local_line_idx: i32,
}

impl ColoredLine {
    pub fn new(line: Line, color: i32) -> Self {
        Self {
            line,
            color,
            poly_idx: -1,
            local_line_idx: -1,
        }
    }
}

// MultiMaterialSegmentation.hpp:21
pub type ColoredLines = Vec<ColoredLine>;

// ---------------------------------------------------------------------------
// mk_point helpers
// ---------------------------------------------------------------------------

// MultiMaterialSegmentation.cpp:44
// static inline Point mk_point(const Vec2d &point) { return {coord_t(round(x)), coord_t(round(y))}; }
#[inline]
fn mk_point_vec2d(point: PointF) -> Point {
    Point::new(point.x.round() as Coord, point.y.round() as Coord)
}

// Slic3r::cross2 for a scaled-double Vec2d (a.x*b.y - a.y*b.x).
#[inline]
fn cross2f(a: PointF, b: PointF) -> f64 {
    crate::geometry::cross2f(a, b)
}

// MultiMaterialSegmentation.cpp:38-42 mk_point() from Voronoi vertices and
// MultiMaterialSegmentation.cpp:46 mk_vec2() are implemented inline at call sites
// against the boostvoronoi vertex coordinates (which are f64).

/// The `mk_point` overloads of MultiMaterialSegmentation.cpp:39-45, one implementation per argument
/// type of the C++.
#[allow(dead_code)]
trait MkPoint {
    fn mk_point(self) -> Point;
}

// MultiMaterialSegmentation.cpp:39
// static inline Point mk_point(const Voronoi::VD::vertex_type *point) { return {coord_t(point->x()), coord_t(point->y())}; }
impl MkPoint for &crate::boost_polygon_voronoi::VoronoiVertex {
    #[inline]
    fn mk_point(self) -> Point {
        Point::new(self.x() as Coord, self.y() as Coord)
    }
}

/// `Voronoi::Internal::point_type` (`boost::polygon::point_data<double>`, VoronoiVisualUtils.hpp).
#[allow(dead_code)]
#[derive(Clone, Copy, Debug, PartialEq)]
struct VoronoiInternalPoint {
    x: f64,
    y: f64,
}

// MultiMaterialSegmentation.cpp:41
// static inline Point mk_point(const Voronoi::Internal::point_type &point) { return {coord_t(point.x()), coord_t(point.y())}; }
impl MkPoint for &VoronoiInternalPoint {
    #[inline]
    fn mk_point(self) -> Point {
        Point::new(self.x as Coord, self.y as Coord)
    }
}

// MultiMaterialSegmentation.cpp:43
// static inline Point mk_point(const voronoi_diagram<double>::vertex_type &point) { return {coord_t(point.x()), coord_t(point.y())}; }
impl MkPoint for crate::boost_polygon_voronoi::VoronoiVertex {
    #[inline]
    fn mk_point(self) -> Point {
        Point::new(self.x() as Coord, self.y() as Coord)
    }
}

// MultiMaterialSegmentation.cpp:45
// static inline Point mk_point(const Vec2d &point) { return {coord_t(std::round(point.x())), coord_t(std::round(point.y()))}; }
impl MkPoint for &PointF {
    #[inline]
    fn mk_point(self) -> Point {
        Point::new(self.x.round() as Coord, self.y.round() as Coord)
    }
}

// MultiMaterialSegmentation.cpp:47
// static inline Vec2d mk_vec2(const voronoi_diagram<double>::vertex_type *point) { return {point->x(), point->y()}; }
#[allow(dead_code)]
#[inline]
fn mk_vec2(point: &crate::boost_polygon_voronoi::VoronoiVertex) -> PointF {
    PointF::new(point.x(), point.y())
}

// MultiMaterialSegmentation.hpp:37-46 — `boost::polygon::segment_traits<Slic3r::ColoredLine>`:
// `get(line, dir)` is `dir.to_int() ? line.line.b : line.line.a`.
impl VoronoiSegment for ColoredLine {
    fn low(&self) -> Point {
        self.line.a
    }
    fn high(&self) -> Point {
        self.line.b
    }
}

// ---------------------------------------------------------------------------
// MMU_Graph
// ---------------------------------------------------------------------------

// MultiMaterialSegmentation.cpp:63
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ArcType {
    Border,
    NonBorder,
}

// MultiMaterialSegmentation.cpp:65
#[derive(Clone, Copy, Debug)]
pub struct Arc {
    // MultiMaterialSegmentation.cpp:67-70
    pub from_idx: usize,
    pub to_idx: usize,
    pub color: i32,
    pub r#type: ArcType,
}

impl PartialEq for Arc {
    // MultiMaterialSegmentation.cpp:72
    fn eq(&self, rhs: &Arc) -> bool {
        self.from_idx == rhs.from_idx
            && self.to_idx == rhs.to_idx
            && self.color == rhs.color
            && self.r#type == rhs.r#type
    }
}

// MultiMaterialSegmentation.cpp:76
#[derive(Clone, Default, Debug)]
pub struct Node {
    // MultiMaterialSegmentation.cpp:78-79
    pub point: PointF,
    pub arc_idxs: Vec<usize>,
}

// MultiMaterialSegmentation.cpp:61
#[derive(Default, Debug)]
pub struct MmuGraph {
    // MultiMaterialSegmentation.cpp:94-96
    pub nodes: Vec<Node>,
    pub arcs: Vec<Arc>,
    pub all_border_points: usize,

    // MultiMaterialSegmentation.cpp:98-99
    pub polygon_idx_offset: Vec<usize>,
    pub polygon_sizes: Vec<usize>,
}

impl Node {
    // MultiMaterialSegmentation.cpp:82-91
    // void remove_edge(const size_t to_idx, MMU_Graph &graph)
    // `graph` is read only for its arcs, which are passed alone (the node is borrowed out of `graph.nodes`).
    pub fn remove_edge(&mut self, to_idx: usize, graph_arcs: &[Arc]) {
        for pos in 0..self.arc_idxs.len() {
            let arc = &graph_arcs[self.arc_idxs[pos]];
            if arc.to_idx == to_idx {
                debug_assert!(arc.r#type != ArcType::Border);
                self.arc_idxs.remove(pos);
                break;
            }
        }
    }
}

impl MmuGraph {
    // MultiMaterialSegmentation.cpp:82-91 (Node::remove_edge), kept for the callers of the earlier name.
    #[allow(dead_code)]
    fn node_remove_edge(&mut self, node_idx: usize, to_idx: usize) {
        self.nodes[node_idx].remove_edge(to_idx, &self.arcs);
    }

    // MultiMaterialSegmentation.cpp:102-106
    pub fn remove_edge(&mut self, from_idx: usize, to_idx: usize) {
        self.nodes[from_idx].remove_edge(to_idx, &self.arcs);
        self.nodes[to_idx].remove_edge(from_idx, &self.arcs);
    }

    // MultiMaterialSegmentation.cpp:107
    #[inline]
    pub fn get_global_index(&self, poly_idx: usize, point_idx: usize) -> usize {
        self.polygon_idx_offset[poly_idx] + point_idx
    }

    // MultiMaterialSegmentation.cpp:109
    pub fn append_edge(&mut self, from_idx: usize, to_idx: usize, color: i32, r#type: ArcType) {
        // Don't append duplicate edges between the same nodes.
        // MultiMaterialSegmentation.cpp:112-113
        for &arc_idx in &self.nodes[from_idx].arc_idxs {
            if self.arcs[arc_idx].to_idx == to_idx {
                return;
            }
        }
        // MultiMaterialSegmentation.cpp:114-115
        for &arc_idx in &self.nodes[to_idx].arc_idxs {
            if self.arcs[arc_idx].to_idx == from_idx {
                return;
            }
        }

        // MultiMaterialSegmentation.cpp:117-118
        self.nodes[from_idx].arc_idxs.push(self.arcs.len());
        self.arcs.push(Arc {
            from_idx,
            to_idx,
            color,
            r#type,
        });

        // Always insert only one directed arc for the input polygons.
        // Two directed arcs in both directions are inserted if arcs aren't between points of the input polygons.
        // MultiMaterialSegmentation.cpp:122-125
        if r#type == ArcType::NonBorder {
            self.nodes[to_idx].arc_idxs.push(self.arcs.len());
            self.arcs.push(Arc {
                from_idx: to_idx,
                to_idx: from_idx,
                color,
                r#type,
            });
        }
    }

    // It assumes that between points of the input polygons is always only one directed arc,
    // with the same direction as lines of the input polygon.
    // MultiMaterialSegmentation.cpp:130
    #[inline]
    pub fn get_border_arc(&self, idx: usize) -> Arc {
        debug_assert!(idx < self.all_border_points);
        self.arcs[idx]
    }

    // MultiMaterialSegmentation.cpp:136
    #[inline]
    pub fn nodes_count(&self) -> usize {
        self.nodes.len()
    }

    // MultiMaterialSegmentation.cpp:138
    pub fn remove_nodes_with_one_arc(&mut self) {
        let mut update_queue: std::collections::VecDeque<usize> = std::collections::VecDeque::new();
        // MultiMaterialSegmentation.cpp:141-145
        for node_idx in 0..self.nodes.len() {
            let node = &self.nodes[node_idx];
            // Skip nodes that represent points of input polygons.
            if node.arc_idxs.len() == 1 && node_idx >= self.all_border_points {
                update_queue.push_back(node_idx);
            }
        }

        // MultiMaterialSegmentation.cpp:147-158
        while let Some(node_from_idx) = update_queue.pop_front() {
            if self.nodes[node_from_idx].arc_idxs.is_empty() {
                continue;
            }

            debug_assert!(self.nodes[node_from_idx].arc_idxs.len() == 1);
            let node_to_idx = self.arcs[self.nodes[node_from_idx].arc_idxs[0]].to_idx;
            self.remove_edge(node_from_idx, node_to_idx);
            if self.nodes[node_to_idx].arc_idxs.len() == 1 && node_to_idx >= self.all_border_points {
                update_queue.push_back(node_to_idx);
            }
        }
    }

    // MultiMaterialSegmentation.cpp:161
    pub fn add_contours(&mut self, color_poly: &[Vec<ColoredLine>]) {
        // MultiMaterialSegmentation.cpp:163-170
        self.all_border_points = self.nodes.len();
        self.polygon_sizes = vec![0usize; color_poly.len()];
        for polygon_idx in 0..color_poly.len() {
            self.polygon_sizes[polygon_idx] = color_poly[polygon_idx].len();
        }
        self.polygon_idx_offset = vec![0usize; color_poly.len()];
        self.polygon_idx_offset[0] = 0;
        for polygon_idx in 1..color_poly.len() {
            self.polygon_idx_offset[polygon_idx] =
                self.polygon_idx_offset[polygon_idx - 1] + color_poly[polygon_idx - 1].len();
        }

        // MultiMaterialSegmentation.cpp:172-182
        let mut poly_idx = 0usize;
        for color_lines in color_poly {
            let mut line_idx = 0usize;
            for color_line in color_lines {
                let from_idx = self.get_global_index(poly_idx, line_idx);
                let to_idx = self.get_global_index(poly_idx, (line_idx + 1) % color_lines.len());
                self.append_edge(from_idx, to_idx, color_line.color, ArcType::Border);
                line_idx += 1;
            }
            poly_idx += 1;
        }
    }

    // Nodes 0..all_border_points are only the ones on the contour. Other vertices are
    // considered as not on the contour. So we check based on the attached index.
    // MultiMaterialSegmentation.cpp:186
    // (Only reachable from the BLOCKED build_graph VD path; kept for parity.)
    #[inline]
    fn is_vertex_on_contour(&self, vertex_color: usize) -> bool {
        vertex_color < self.all_border_points
    }

    // MultiMaterialSegmentation.hpp:192 — is_edge_attach_to_contour.
    // `edge_iterator->vertex0/vertex1` colors carry the graph node index that
    // `append_voronoi_vertices` assigned; a "contour vertex" is any node index below
    // `all_border_points`. We take the two vertex colors directly instead of the edge
    // iterator so the caller reads them once from the diagram.
    #[inline]
    #[allow(dead_code)]
    fn is_edge_attach_to_contour_colors(&self, v0_color: usize, v1_color: usize) -> bool {
        self.is_vertex_on_contour(v0_color) || self.is_vertex_on_contour(v1_color)
    }

    // MultiMaterialSegmentation.hpp:197 — is_edge_connecting_two_contour_vertices.
    #[inline]
    #[allow(dead_code)]
    fn is_edge_connecting_two_contour_vertices_colors(&self, v0_color: usize, v1_color: usize) -> bool {
        self.is_vertex_on_contour(v0_color) && self.is_vertex_on_contour(v1_color)
    }

    // MultiMaterialSegmentation.cpp:193-196
    // [[nodiscard]] inline bool is_edge_attach_to_contour(const voronoi_diagram<double>::const_edge_iterator &edge_iterator) const
    // { return this->is_vertex_on_contour(edge_iterator->vertex0()) || this->is_vertex_on_contour(edge_iterator->vertex1()); }
    // The edge is `edge` of `diagram`; called on finite edges only (both vertices exist).
    #[inline]
    fn is_edge_attach_to_contour<D: VdColors>(&self, diagram: &D, edge: usize) -> bool {
        self.is_vertex_on_contour(diagram.vertex_color(diagram.edge_vertex0(edge).unwrap()))
            || self.is_vertex_on_contour(diagram.vertex_color(diagram.edge_vertex1(edge).unwrap()))
    }

    // MultiMaterialSegmentation.cpp:198-201
    // [[nodiscard]] inline bool is_edge_connecting_two_contour_vertices(const voronoi_diagram<double>::const_edge_iterator &edge_iterator) const
    // { return this->is_vertex_on_contour(edge_iterator->vertex0()) && this->is_vertex_on_contour(edge_iterator->vertex1()); }
    #[inline]
    fn is_edge_connecting_two_contour_vertices<D: VdColors>(&self, diagram: &D, edge: usize) -> bool {
        self.is_vertex_on_contour(diagram.vertex_color(diagram.edge_vertex0(edge).unwrap()))
            && self.is_vertex_on_contour(diagram.vertex_color(diagram.edge_vertex1(edge).unwrap()))
    }

    // MultiMaterialSegmentation.hpp:109 — `append_edge(from, to, color = -1, NON_BORDER)`.
    // C++ relies on the default arguments in build_graph's many two-argument calls; Rust
    // has no default arguments, so this thin wrapper reproduces the C++ default.
    #[inline]
    pub fn append_edge_default(&mut self, from_idx: usize, to_idx: usize) {
        self.append_edge(from_idx, to_idx, -1, ArcType::NonBorder);
    }

    // MultiMaterialSegmentation.cpp:202-281 — append_voronoi_vertices.
    // All Voronoi vertices are post-processed to merge very close vertices to a single
    // node (which eliminates issues with intersecting edges). Voronoi vertices outside
    // the bounding box of the input polygons are left unassigned (they keep C++'s
    // `vertex.color(-1)`, `VdColors::color_unset()`).
    //
    // C++ takes `const Geometry::VoronoiDiagram &vd` and stores the graph node index in
    // the vertex's `color`, a `mutable` member; here the diagram is `&mut`. It is either of
    // the crate's two diagrams (`VdColors`, geometry/voronoi_utils.rs).
    pub fn append_voronoi_vertices<D: VdColors>(
        &mut self,
        diagram: &mut D,
        color_poly_tmp: &[Polygon],
        mut bbox: BoundingBox,
    ) {
        // MultiMaterialSegmentation.cpp:206 — bbox.offset(SCALED_EPSILON).
        bbox.expand(scaled_epsilon() as Coord);

        // MultiMaterialSegmentation.cpp:232-235 — the two closest-point lookups plus the
        // seeding of every contour point into `closest_contour_point`.
        let mut closest_voronoi_point = CPointLookup::new(scaled_epsilon() as Coord);
        let mut closest_contour_point = CPointLookup::new(3 * scaled_epsilon() as Coord);
        for (contour_idx, polygon) in color_poly_tmp.iter().enumerate() {
            for (point_idx, pt) in polygon.points.iter().enumerate() {
                closest_contour_point.insert(CPoint::with_contour(
                    PointF::new(pt.x as f64, pt.y as f64),
                    contour_idx,
                    point_idx,
                ));
            }
        }

        // MultiMaterialSegmentation.cpp:237 — iterate all Voronoi vertices, in the
        // diagram's container order.
        for vertex_id in 0..diagram.num_vertices() {
            // MultiMaterialSegmentation.cpp:238-240.
            diagram.set_vertex_color(vertex_id, D::color_unset());
            let (vx, vy) = (diagram.vertex_x(vertex_id), diagram.vertex_y(vertex_id));
            let vertex_point_double = PointF::new(vx, vy);
            // mk_point(vertex) truncates toward zero (coord_t(vertex.x())).
            let vertex_point = vec2d_to_pt(vertex_point_double);

            // MultiMaterialSegmentation.cpp:242-243 — the two contour endpoints of the
            // cells incident to this vertex (via its incident edge and that edge's twin).
            let incident_edge = match diagram.vertex_incident_edge(vertex_id) {
                Some(e) => e,
                None => continue,
            };
            let inc_cell_src = edge_cell_source_index(diagram, incident_edge);
            let inc_twin = diagram.edge_twin(incident_edge);
            let inc_twin_cell_src = edge_cell_source_index(diagram, inc_twin);
            let first_point_double = self.nodes[self.get_border_arc(inc_cell_src).from_idx].point;
            let second_point_double =
                self.nodes[self.get_border_arc(inc_twin_cell_src).from_idx].point;

            // MultiMaterialSegmentation.cpp:245-252.
            if vertex_equal_to_point(vx, vy, first_point_double) {
                diagram.set_vertex_color(vertex_id, self.get_border_arc(inc_cell_src).from_idx);
            } else if vertex_equal_to_point(vx, vy, second_point_double) {
                diagram.set_vertex_color(vertex_id, self.get_border_arc(inc_twin_cell_src).from_idx);
            } else if bbox.contains_point(&vertex_point) {
                // MultiMaterialSegmentation.cpp:254-255 — snap to a contour point.
                let (contour_pt, c_dist_sqr) = closest_contour_point.find(vertex_point);
                if let Some(contour_pt) = contour_pt {
                    if c_dist_sqr < sqr_f64(3.0 * scaled_epsilon()) {
                        diagram.set_vertex_color(
                            vertex_id,
                            self.get_global_index(contour_pt.contour_idx, contour_pt.point_idx),
                        );
                        continue;
                    }
                }

                // MultiMaterialSegmentation.cpp:256-259 — otherwise a fresh Voronoi node,
                // unless a previous node is within SCALED_EPSILON/10 of it.
                let (voronoi_pt, v_dist_sqr) = closest_voronoi_point.find(vertex_point);
                if voronoi_pt.is_none() || v_dist_sqr >= sqr_f64(scaled_epsilon() / 10.0) {
                    let new_idx = self.nodes_count();
                    closest_voronoi_point.insert(CPoint::new(vertex_point_double, new_idx));
                    diagram.set_vertex_color(vertex_id, new_idx);
                    self.nodes.push(Node {
                        point: vertex_point_double,
                        arc_idxs: Vec::new(),
                    });
                } else {
                    // MultiMaterialSegmentation.cpp:260-278 — Boost sometimes emits two very
                    // close points instead of one; merge into an EPSILON-equal existing one.
                    let all_close = closest_voronoi_point.find_all(vertex_point);
                    let mut merge_to_point: i64 = -1;
                    for c_point in &all_close {
                        // vertex_point_double / point_double are already scaled doubles
                        // (Vec2d), so squaredNorm applies directly (no pt_to_vec2d).
                        if (vertex_point_double - c_point.0.point_double).length_squared()
                            <= sqr_f64(EPSILON)
                        {
                            merge_to_point = c_point.0.point_idx as i64;
                            break;
                        }
                    }

                    if merge_to_point != -1 {
                        diagram.set_vertex_color(vertex_id, merge_to_point as usize);
                    } else {
                        let new_idx = self.nodes_count();
                        closest_voronoi_point.insert(CPoint::new(vertex_point_double, new_idx));
                        diagram.set_vertex_color(vertex_id, new_idx);
                        self.nodes.push(Node {
                            point: vertex_point_double,
                            arc_idxs: Vec::new(),
                        });
                    }
                }
            }
        }
    }

    // MultiMaterialSegmentation.cpp:283
    pub fn garbage_collect(&mut self) {
        // MultiMaterialSegmentation.cpp:285-292
        let mut nodes_map: Vec<i32> = vec![-1; self.nodes.len()];
        let mut nodes_count: i32 = 0;
        let mut arcs_count: usize = 0;
        for node_idx in 0..self.nodes.len() {
            if !self.nodes[node_idx].arc_idxs.is_empty() {
                nodes_map[node_idx] = nodes_count;
                nodes_count += 1;
                arcs_count += self.nodes[node_idx].arc_idxs.len();
            }
        }

        // MultiMaterialSegmentation.cpp:294-306
        let mut new_nodes: Vec<Node> = Vec::with_capacity(nodes_count as usize);
        let mut new_arcs: Vec<Arc> = Vec::with_capacity(arcs_count);
        for node_idx in 0..self.nodes.len() {
            if nodes_map[node_idx] >= 0 {
                let mut new_node = Node {
                    point: self.nodes[node_idx].point,
                    arc_idxs: Vec::new(),
                };
                for &arc_idx in &self.nodes[node_idx].arc_idxs {
                    let arc = self.arcs[arc_idx];
                    new_node.arc_idxs.push(new_arcs.len());
                    new_arcs.push(Arc {
                        from_idx: nodes_map[arc.from_idx] as usize,
                        to_idx: nodes_map[arc.to_idx] as usize,
                        color: arc.color,
                        r#type: arc.r#type,
                    });
                }
                new_nodes.push(new_node);
            }
        }

        // MultiMaterialSegmentation.cpp:308-309
        self.nodes = new_nodes;
        self.arcs = new_arcs;
    }
}

/// The two `colored_points_to_polygon` overloads of MultiMaterialSegmentation.cpp:314-328, one implementation per
/// argument type of the C++.
pub trait ColoredPointsToPolygon {
    type Output;
    fn colored_points_to_polygon(&self) -> Self::Output;
}

// MultiMaterialSegmentation.cpp:314-320
// static Polygon colored_points_to_polygon(const std::vector<ColoredLine> &lines)
impl ColoredPointsToPolygon for [ColoredLine] {
    type Output = Polygon;
    fn colored_points_to_polygon(&self) -> Polygon {
        colored_points_to_polygon_one(self)
    }
}

// MultiMaterialSegmentation.cpp:322-328
// static Polygons colored_points_to_polygon(const std::vector<std::vector<ColoredLine>> &lines)
impl ColoredPointsToPolygon for [Vec<ColoredLine>] {
    type Output = Vec<Polygon>;
    fn colored_points_to_polygon(&self) -> Vec<Polygon> {
        colored_points_to_polygon(self)
    }
}

// MultiMaterialSegmentation.cpp:313
fn colored_points_to_polygon_one(lines: &[ColoredLine]) -> Polygon {
    let mut out = Polygon::default();
    out.points.reserve(lines.len());
    for l in lines {
        out.points.push(l.line.a);
    }
    out
}

// MultiMaterialSegmentation.cpp:321
fn colored_points_to_polygon(lines: &[Vec<ColoredLine>]) -> Vec<Polygon> {
    let mut out: Vec<Polygon> = Vec::with_capacity(lines.len());
    for l in lines {
        out.push(colored_points_to_polygon_one(l));
    }
    out
}

// MultiMaterialSegmentation.cpp:329
// Returns, for each candidate continuation, a one-element vector with the arc index.
fn get_all_next_arcs(
    graph: &MmuGraph,
    used_arcs: &[bool],
    process_line: &LineF,
    original_arc: &Arc,
    color: i32,
) -> Vec<Vec<usize>> {
    let mut all_next_arcs: Vec<Vec<usize>> = Vec::new();
    // MultiMaterialSegmentation.cpp:333-346
    for &arc_idx in &graph.nodes[original_arc.to_idx].arc_idxs {
        let mut next_continue_arc: Vec<usize> = Vec::new();

        let arc = &graph.arcs[arc_idx];
        if graph.nodes[arc.to_idx].point == process_line.a || used_arcs[arc_idx] {
            continue;
        }

        if original_arc.r#type == ArcType::Border && original_arc.color != color {
            continue;
        }

        if arc.r#type == ArcType::Border && arc.color != color {
            continue;
        }

        // Vec2d arc_line = graph.nodes[arc.to_idx].point - graph.nodes[arc.from_idx].point;
        // (Computed but unused in C++; preserved here for fidelity but elided.)
        let _arc_line = graph.nodes[arc.to_idx].point - graph.nodes[arc.from_idx].point;
        next_continue_arc.push(arc_idx);
        all_next_arcs.push(next_continue_arc);
    }
    all_next_arcs
}

// MultiMaterialSegmentation.cpp:350
fn get_next_arc(
    graph: &MmuGraph,
    used_arcs: &[bool],
    process_line: &LineF,
    original_arc_idx: usize,
    color: i32,
) -> Vec<usize> {
    let original_arc = &graph.arcs[original_arc_idx];
    let mut res: Vec<usize> = Vec::new();

    // MultiMaterialSegmentation.cpp:355-359
    let all_next_arcs = get_all_next_arcs(graph, used_arcs, process_line, original_arc, color);
    if all_next_arcs.is_empty() {
        res.push(original_arc_idx);
        return res;
    }

    // MultiMaterialSegmentation.cpp:361-372
    let mut sorted_arcs: Vec<(Vec<usize>, f64)> = Vec::new();
    for next_arc in all_next_arcs {
        if next_arc.is_empty() {
            continue;
        }

        let back_arc = &graph.arcs[*next_arc.last().unwrap()];
        let process_line_vec_n = (process_line.a - process_line.b).normalize();
        let neighbour_line_vec_n =
            (graph.nodes[back_arc.to_idx].point - graph.nodes[back_arc.from_idx].point).normalize();

        let mut angle = neighbour_line_vec_n
            .dot(&process_line_vec_n)
            .clamp(-1.0, 1.0)
            .acos();
        if cross2f(neighbour_line_vec_n, process_line_vec_n) < 0.0 {
            angle = 2.0 * PI - angle;
        }

        sorted_arcs.push((next_arc, angle));
    }

    // MultiMaterialSegmentation.cpp:374-375
    sorted_arcs.sort_by(|l, r| l.1.partial_cmp(&r.1).unwrap_or(std::cmp::Ordering::Equal));

    // Try to return left most edge which is unused
    // MultiMaterialSegmentation.cpp:378-380
    for sorted_arc in &sorted_arcs {
        let arc_idx = *sorted_arc.0.last().unwrap();
        if !used_arcs[arc_idx] {
            return sorted_arc.0.clone();
        }
    }

    // MultiMaterialSegmentation.cpp:382-385
    if sorted_arcs.is_empty() {
        res.push(original_arc_idx);
        return res;
    }

    // MultiMaterialSegmentation.cpp:387
    sorted_arcs[0].0.clone()
}

// MultiMaterialSegmentation.cpp:390
fn is_profile_self_interaction(poly: &Polygon) -> bool {
    let lines = poly.lines();
    // MultiMaterialSegmentation.cpp:394-398
    let n = lines.len() as isize;
    for i in 0..n {
        let upper = (n).min(n + i - 1);
        let mut j = i + 2;
        while j < upper {
            if lines[i as usize].intersection(&lines[j as usize]).is_some() {
                return true;
            }
            j += 1;
        }
    }
    false
}

// MultiMaterialSegmentation.cpp:402
fn to_polygon(id_to_lines: &[(usize, LineF)]) -> Polygon {
    // MultiMaterialSegmentation.cpp:404-405
    let mut lines: Vec<LineF> = Vec::new();
    for id_to_line in id_to_lines {
        lines.push(id_to_line.1);
    }

    // MultiMaterialSegmentation.cpp:407-410
    let mut poly_out = Polygon::default();
    poly_out.points.reserve(lines.len());
    for line in &lines {
        poly_out.points.push(mk_point_vec2d(line.a));
    }
    poly_out
}

// MultiMaterialSegmentation.cpp:413
// Returns list of ExPolygons for each extruder + 1 for default unpainted regions.
// (Polygon-level output here; ExPolygon union happens at the caller layer.)
/// MMS_DEBUG face accounting (R453): how many traced faces are accepted outright,
/// salvaged by the C++ backtracking recovery (cpp:466-477), or lost entirely. A large
/// DISCARDED count means the area shortfall originates in graph quality upstream
/// (Voronoi construction / edge cleanup), not in this extraction.
/// R454: contour length per colour after colorization, in micrometres (index = colour,
/// 0 = unpainted/default). Populated only under MMS_DEBUG.
pub const COLOR_LEN_BUCKETS: usize = 17;
#[allow(clippy::declare_interior_mutable_const)]
pub static COLORIZED_LEN: [std::sync::atomic::AtomicUsize; COLOR_LEN_BUCKETS] =
    [const { std::sync::atomic::AtomicUsize::new(0) }; COLOR_LEN_BUCKETS];

/// R454: painted-line length (micrometres) at each stage, plus the total contour
/// length available, so coverage loss can be attributed to projection vs
/// post_process_painted_lines vs colorize. Populated only under MMS_DEBUG.
pub static PAINTED_LEN_RAW: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
pub static PAINTED_LEN_POST: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
pub static CONTOUR_LEN_TOTAL: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

pub static FACES_OK: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
pub static FACES_RECOVERED: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
pub static FACES_DISCARDED: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

pub fn extract_colored_segments(graph: &MmuGraph, num_extruders: usize) -> Vec<Vec<Polygon>> {
    use std::sync::atomic::Ordering::Relaxed;
    let mut used_arcs: Vec<bool> = vec![false; graph.arcs.len()];

    // MultiMaterialSegmentation.cpp:417-419
    let all_arc_used = |node: &Node, used_arcs: &[bool]| -> bool {
        node.arc_idxs.iter().all(|&arc_idx| used_arcs[arc_idx])
    };

    // MultiMaterialSegmentation.cpp:421
    let mut expolygons_segments: Vec<Vec<Polygon>> = vec![Vec::new(); num_extruders + 1];
    for node_idx in 0..graph.all_border_points {
        // MultiMaterialSegmentation.cpp:425
        let node_arc_idxs = graph.nodes[node_idx].arc_idxs.clone();
        for arc_idx in node_arc_idxs {
            let arc = graph.arcs[arc_idx];
            // MultiMaterialSegmentation.cpp:427
            if arc.r#type == ArcType::NonBorder || used_arcs[arc_idx] {
                continue;
            }

            // MultiMaterialSegmentation.cpp:429-434
            let process_line = LineF::new(graph.nodes[arc.from_idx].point, graph.nodes[arc.to_idx].point);
            used_arcs[arc_idx] = true;

            let mut arc_id_to_face_lines: Vec<(usize, LineF)> = Vec::new();
            arc_id_to_face_lines.push((arc_idx, process_line));
            let start_p = process_line.a;

            // MultiMaterialSegmentation.cpp:436-460
            let mut p_vec = process_line;
            let mut p_arc_idx = arc_idx;
            let mut flag = false;
            loop {
                let nexts = get_next_arc(graph, &used_arcs, &p_vec, p_arc_idx, arc.color);
                for &next_arc_idx in &nexts {
                    if used_arcs[next_arc_idx] {
                        flag = true;
                        break;
                    }
                }

                if flag {
                    break;
                }

                for &next_arc_idx in &nexts {
                    let next = graph.arcs[next_arc_idx];
                    arc_id_to_face_lines.push((
                        next_arc_idx,
                        LineF::new(graph.nodes[next.from_idx].point, graph.nodes[next.to_idx].point),
                    ));
                    used_arcs[next_arc_idx] = true;
                }

                let last_next_idx = *nexts.last().unwrap();
                let last_next = graph.arcs[last_next_idx];
                p_vec = LineF::new(
                    graph.nodes[last_next.from_idx].point,
                    graph.nodes[last_next.to_idx].point,
                );
                p_arc_idx = last_next_idx;

                // while (graph.nodes[p_arc->to_idx].point != start_p || !all_arc_used(graph.nodes[p_arc->to_idx]));
                let p_arc = graph.arcs[p_arc_idx];
                if graph.nodes[p_arc.to_idx].point == start_p
                    && all_arc_used(&graph.nodes[p_arc.to_idx], &used_arcs)
                {
                    break;
                }
            }

            // MultiMaterialSegmentation.cpp:462-478
            let poly = to_polygon(&arc_id_to_face_lines);
            if poly.is_counter_clockwise() && poly.is_valid() {
                FACES_OK.fetch_add(1, Relaxed);
                expolygons_segments[arc.color as usize].push(poly);
            } else {
                let mut recovered = false;
                while arc_id_to_face_lines.len() > 1 {
                    let id_to_line = *arc_id_to_face_lines.last().unwrap();
                    used_arcs[id_to_line.0] = false;
                    arc_id_to_face_lines.pop();
                    let add_line = LineF::new(
                        arc_id_to_face_lines.last().unwrap().1.b,
                        arc_id_to_face_lines.first().unwrap().1.a,
                    );
                    // Note: C++ pushes pair(-1, add_line); size_t(-1) is the sentinel.
                    arc_id_to_face_lines.push((usize::MAX, add_line));
                    let poly = to_polygon(&arc_id_to_face_lines);
                    if !is_profile_self_interaction(&poly)
                        && poly.is_counter_clockwise()
                        && poly.is_valid()
                    {
                        FACES_RECOVERED.fetch_add(1, Relaxed);
                        recovered = true;
                        expolygons_segments[arc.color as usize].push(poly);
                        break;
                    }
                    arc_id_to_face_lines.pop();
                }
                if !recovered {
                    FACES_DISCARDED.fetch_add(1, Relaxed);
                }
            }
        }
    }
    expolygons_segments
}

// MultiMaterialSegmentation.cpp:484
pub fn is_equal(left: f32, right: f32) -> bool {
    is_equal_eps(left, right, 1e-3)
}

fn is_equal_eps(left: f32, right: f32, eps: f32) -> bool {
    (left - right).abs() <= eps
}

// MultiMaterialSegmentation.cpp:488
pub fn is_less(left: f32, right: f32) -> bool {
    is_less_eps(left, right, 1e-3)
}

fn is_less_eps(left: f32, right: f32, eps: f32) -> bool {
    left + eps < right
}

// Assumes that is at most same projected_l length or below than projection_l
// MultiMaterialSegmentation.cpp:493
pub fn project_line_on_line(projection_l: &Line, projected_l: &Line, new_projected: &mut Line) -> bool {
    // Plain double, as the C++ build evaluates it: no step is fused and the
    // products of coordinate differences are exact
    // (tests/project_line_on_line_native_parity.rs).
    // MultiMaterialSegmentation.cpp:495-498
    let v1x = (projection_l.b.x - projection_l.a.x) as f64;
    let v1y = (projection_l.b.y - projection_l.a.y) as f64;
    let vax = (projected_l.a.x - projection_l.a.x) as f64;
    let vay = (projected_l.a.y - projection_l.a.y) as f64;
    let vbx = (projected_l.b.x - projection_l.a.x) as f64;
    let vby = (projected_l.b.y - projection_l.a.y) as f64;
    let l2 = v1x * v1x + v1y * v1y; // avoid a sqrt
    if l2 == 0.0 {
        return false;
    }
    // MultiMaterialSegmentation.cpp:501-508
    let mut t1 = (vax * v1x + vay * v1y) / l2;
    let mut t2 = (vbx * v1x + vby * v1y) / l2;
    t1 = t1.clamp(0.0, 1.0);
    t2 = t2.clamp(0.0, 1.0);

    // MultiMaterialSegmentation.cpp:510-512 — `.cast<coord_t>()` truncates.
    let p1 = Point::new(
        projection_l.a.x + (t1 * v1x) as crate::Coord,
        projection_l.a.y + (t1 * v1y) as crate::Coord,
    );
    let p2 = Point::new(
        projection_l.a.x + (t2 * v1x) as crate::Coord,
        projection_l.a.y + (t2 * v1y) as crate::Coord,
    );
    *new_projected = Line::new(p1, p2);
    true
}

// MultiMaterialSegmentation.cpp:516
#[derive(Clone, Copy, Debug)]
pub struct PaintedLine {
    // MultiMaterialSegmentation.cpp:518-521
    pub contour_idx: usize,
    pub line_idx: usize,
    pub projected_line: Line,
    pub color: i32,
}

// Line.hpp:42-69 — line_alg::distance_to_squared (squared distance to the closest point
// of the segment), computed in scaled doubles exactly as the Eigen code does. (The
// crate-level `Line::distance_to_squared` rounds the projection to an integer Point
// first, which is not what the C++ does here.)
#[allow(dead_code)]
fn line_distance_to_squared(line: &Line, point: &Point) -> f64 {
    // Line.hpp:45-47
    let v = pt_to_vec2d(line.b - line.a);
    let va = pt_to_vec2d(*point - line.a);
    let l2 = v.length_squared(); // avoid a sqrt
    if l2 == 0.0 {
        // a == b case
        // Line.hpp:48-52
        return va.length_squared();
    }
    // Consider the line extending the segment, parameterized as a + t (b - a).
    // We find projection of this point onto the line.
    // It falls where t = [(this-a) . (b-a)] / |b-a|^2
    // Line.hpp:56
    let t = va.dot(&v) / l2;
    if t <= 0.0 {
        // beyond the 'a' end of the segment
        // Line.hpp:57-60
        va.length_squared()
    } else if t >= 1.0 {
        // beyond the 'b' end of the segment
        // Line.hpp:61-65
        pt_to_vec2d(*point - line.b).length_squared()
    } else {
        // Line.hpp:67-68
        (v * t - va).length_squared()
    }
}

// MultiMaterialSegmentation.cpp:524
// (The C++ visitor also carries a `std::mutex` guarding `painted_lines` for tbb; the
// Rust port runs serially, so `painted_lines` is a plain mutable borrow instead.)
#[allow(dead_code)]
pub struct PaintedLineVisitor<'a> {
    // MultiMaterialSegmentation.cpp:579-584
    pub grid: &'a EdgeGrid,
    pub painted_lines: &'a mut Vec<PaintedLine>,
    pub line_to_test: Line,
    pub painted_lines_set: HashSet<(usize, usize)>,
    pub color: i32,
}

#[allow(dead_code)]
impl<'a> PaintedLineVisitor<'a> {
    // MultiMaterialSegmentation.cpp:526-529
    pub fn new(grid: &'a EdgeGrid, painted_lines: &'a mut Vec<PaintedLine>, reserve: usize) -> Self {
        Self {
            grid,
            painted_lines,
            line_to_test: Line::default(),
            painted_lines_set: HashSet::with_capacity(reserve),
            color: -1,
        }
    }

    // MultiMaterialSegmentation.cpp:531
    pub fn reset(&mut self) {
        self.painted_lines_set.clear();
    }

    // MultiMaterialSegmentation.cpp:533 — bool operator()(coord_t iy, coord_t ix)
    pub fn visit(&mut self, iy: usize, ix: usize) -> bool {
        // Called with a row and column of the grid cell, which is intersected by a line.
        // MultiMaterialSegmentation.cpp:536-539
        let grid = self.grid;
        let cell_data_range = grid.cell_data_range_at(iy, ix);
        let v1 = pt_to_vec2d(self.line_to_test.vector());
        let v1_sqr_norm = v1.length_squared();
        let heuristic_thr_part = self.line_to_test.length() + append_threshold();
        for it_contour_and_segment in cell_data_range {
            // MultiMaterialSegmentation.cpp:541-543
            let grid_line = grid.segment(*it_contour_and_segment);
            let v2 = pt_to_vec2d(grid_line.vector());
            let heuristic_thr_sqr = sqr_f64(heuristic_thr_part + grid_line.length());

            // An inexpensive heuristic to test whether line_to_test and grid_line can be somewhere close enough to each other.
            // This helps filter out cases when the following expensive calculations are useless.
            // MultiMaterialSegmentation.cpp:545-551
            if pt_to_vec2d(grid_line.a - self.line_to_test.a).length_squared() > heuristic_thr_sqr
                || pt_to_vec2d(grid_line.b - self.line_to_test.a).length_squared() > heuristic_thr_sqr
                || pt_to_vec2d(grid_line.a - self.line_to_test.b).length_squared() > heuristic_thr_sqr
                || pt_to_vec2d(grid_line.b - self.line_to_test.b).length_squared() > heuristic_thr_sqr
            {
                continue;
            }

            // When lines have too different length, it is necessary to normalize them
            // MultiMaterialSegmentation.cpp:553-555
            if sqr_f64(v1.dot(&v2)) > cos_threshold2() * v1_sqr_norm * v2.length_squared() {
                // The two vectors are nearly collinear (their mutual angle is lower than 30 degrees)
                if !self.painted_lines_set.contains(it_contour_and_segment) {
                    // MultiMaterialSegmentation.cpp:557-560
                    if line_distance_to_squared(&grid_line, &self.line_to_test.a) < append_threshold2()
                        || line_distance_to_squared(&grid_line, &self.line_to_test.b) < append_threshold2()
                        || line_distance_to_squared(&self.line_to_test, &grid_line.a) < append_threshold2()
                        || line_distance_to_squared(&self.line_to_test, &grid_line.b) < append_threshold2()
                    {
                        // MultiMaterialSegmentation.cpp:561-562
                        let mut line_to_test_projected = Line::default();
                        project_line_on_line(&grid_line, &self.line_to_test, &mut line_to_test_projected);

                        // MultiMaterialSegmentation.cpp:564-565
                        if pt_to_vec2d(line_to_test_projected.a - grid_line.a).length_squared()
                            > pt_to_vec2d(line_to_test_projected.b - grid_line.a).length_squared()
                        {
                            line_to_test_projected.reverse_mut();
                        }

                        // MultiMaterialSegmentation.cpp:567-571
                        self.painted_lines_set.insert(*it_contour_and_segment);
                        self.painted_lines.push(PaintedLine {
                            contour_idx: it_contour_and_segment.0,
                            line_idx: it_contour_and_segment.1,
                            projected_line: line_to_test_projected,
                            color: self.color,
                        });
                    }
                }
            }
        }
        // Continue traversing the grid along the edge.
        // MultiMaterialSegmentation.cpp:576
        true
    }
}

/// `edge_grid_bbox.overlap(BoundingBox(Points{a, b}))` (MultiMaterialSegmentation.cpp 2522, 2778): `overlap` compares the
/// corners and does not ask whether the box is defined, which the box of a line along an axis is not (BoundingBox.hpp 88-102).
///
/// Gate PAINTED_LINE_ALONG_AXIS (faithful). `=0`: such a line that ends outside the grid is left out.
pub fn painted_line_box_overlaps(edge_grid_bbox: &BoundingBox, line_bbox: &BoundingBox) -> bool {
    if crate::faithful_gate("PAINTED_LINE_ALONG_AXIS") {
        return edge_grid_bbox.overlap(line_bbox);
    }
    edge_grid_bbox.intersects(line_bbox)
}

// ---------------------------------------------------------------------------
// Painted-line thresholds (MultiMaterialSegmentation.cpp:587-589)
// ---------------------------------------------------------------------------

#[inline]
fn cos_threshold2() -> f64 {
    sqr_f64((PI * 30.0 / 180.0).cos())
}

#[inline]
fn append_threshold() -> f64 {
    50.0 * scaled_epsilon()
}

#[inline]
fn append_threshold2() -> f64 {
    sqr_f64(append_threshold())
}

// MultiMaterialSegmentation.cpp:592
fn get_extents(colored_polygons: &[ColoredLines]) -> BoundingBox {
    let mut bbox = BoundingBox::empty();
    for colored_lines in colored_polygons {
        for colored_line in colored_lines {
            bbox.merge_point(colored_line.line.a);
            bbox.merge_point(colored_line.line.b);
        }
    }
    bbox
}

// Flatten the vector of vectors into a vector.
// MultiMaterialSegmentation.cpp:604
fn to_lines(c_lines: &[ColoredLines]) -> ColoredLines {
    let mut n_lines = 0usize;
    for c_line in c_lines {
        n_lines += c_line.len();
    }
    let mut lines: ColoredLines = Vec::with_capacity(n_lines);
    for c_line in c_lines {
        lines.extend_from_slice(c_line);
    }
    lines
}

// MultiMaterialSegmentation.cpp:616
fn get_segments(polygon: &[ColoredLine]) -> Vec<(usize, usize)> {
    let mut segments: Vec<(usize, usize)> = Vec::new();

    // MultiMaterialSegmentation.cpp:620-625
    let mut segment_end = 0usize;
    while segment_end + 1 < polygon.len() && polygon[segment_end].color == polygon[segment_end + 1].color
    {
        segment_end += 1;
    }

    if segment_end == polygon.len() - 1 {
        return vec![(0, polygon.len() - 1)];
    }

    // MultiMaterialSegmentation.cpp:627-637
    let first_different_color = (segment_end + 1) % polygon.len();
    let mut line_offset_idx = 0usize;
    while line_offset_idx < polygon.len() {
        let start_s = (first_different_color + line_offset_idx) % polygon.len();
        let mut end_s = start_s;

        while line_offset_idx + 1 < polygon.len()
            && polygon[start_s].color
                == polygon[(first_different_color + line_offset_idx + 1) % polygon.len()].color
        {
            end_s = (first_different_color + line_offset_idx + 1) % polygon.len();
            line_offset_idx += 1;
        }
        segments.push((start_s, end_s));
        line_offset_idx += 1;
    }
    segments
}

// MultiMaterialSegmentation.cpp:641
pub fn filter_painted_lines(
    line_to_process: &Line,
    start_idx: usize,
    end_idx: usize,
    painted_lines: &[PaintedLine],
) -> Vec<PaintedLine> {
    // MultiMaterialSegmentation.cpp:643-645
    let filter_eps_value = scale_(0.1) as f64;
    let mut filtered_lines: Vec<PaintedLine> = Vec::new();
    filtered_lines.push(painted_lines[start_idx]);
    // MultiMaterialSegmentation.cpp:646-677
    for line_idx in (start_idx + 1)..=end_idx {
        // line_to_process is already all colored. Skip another possible duplicate coloring.
        if filtered_lines.last().unwrap().projected_line.b == line_to_process.b {
            break;
        }

        let curr = painted_lines[line_idx];

        let prev_length = filtered_lines.last().unwrap().projected_line.length();
        let curr_dist_start =
            pt_to_vec2d(curr.projected_line.a - filtered_lines.last().unwrap().projected_line.a)
                .length();
        let dist_between_lines = curr_dist_start - prev_length;

        if dist_between_lines >= 0.0 {
            if filtered_lines.last().unwrap().color == curr.color {
                if dist_between_lines <= filter_eps_value {
                    filtered_lines.last_mut().unwrap().projected_line.b = curr.projected_line.b;
                } else {
                    filtered_lines.push(curr);
                }
            } else {
                filtered_lines.push(curr);
            }
        } else {
            let curr_dist_end =
                pt_to_vec2d(curr.projected_line.b - filtered_lines.last().unwrap().projected_line.a)
                    .length();
            if curr_dist_end > prev_length {
                if filtered_lines.last().unwrap().color == curr.color {
                    filtered_lines.last_mut().unwrap().projected_line.b = curr.projected_line.b;
                } else {
                    let prev_b = filtered_lines.last().unwrap().projected_line.b;
                    filtered_lines.push(PaintedLine {
                        contour_idx: curr.contour_idx,
                        line_idx: curr.line_idx,
                        projected_line: Line::new(prev_b, curr.projected_line.b),
                        color: curr.color,
                    });
                }
            }
        }
    }

    // MultiMaterialSegmentation.cpp:679-683
    let dist_to_start =
        pt_to_vec2d(filtered_lines.first().unwrap().projected_line.a - line_to_process.a).length();
    if dist_to_start <= filter_eps_value {
        filtered_lines.first_mut().unwrap().projected_line.a = line_to_process.a;
    }

    let dist_to_end =
        pt_to_vec2d(filtered_lines.last().unwrap().projected_line.b - line_to_process.b).length();
    if dist_to_end <= filter_eps_value {
        filtered_lines.last_mut().unwrap().projected_line.b = line_to_process.b;
    }

    filtered_lines
}

// MultiMaterialSegmentation.cpp:688
// `painted_lines` is taken by value (the C++ takes `std::vector<PaintedLine> &&`).
#[allow(dead_code)]
pub fn post_process_painted_lines(
    contours: &[Contour],
    mut painted_lines: Vec<PaintedLine>,
) -> Vec<Vec<PaintedLine>> {
    // MultiMaterialSegmentation.cpp:690-691
    if painted_lines.is_empty() {
        return Vec::new();
    }

    // MultiMaterialSegmentation.cpp:693-703
    let comp = |first: &PaintedLine, second: &PaintedLine| -> bool {
        let first_start_p = *contours[first.contour_idx].segment_start(first.line_idx);
        first.contour_idx < second.contour_idx
            || (first.contour_idx == second.contour_idx
                && (first.line_idx < second.line_idx
                    || (first.line_idx == second.line_idx
                        && (pt_to_vec2d(first.projected_line.a - first_start_p).length_squared()
                            < pt_to_vec2d(second.projected_line.a - first_start_p).length_squared()
                            || (pt_to_vec2d(first.projected_line.a - first_start_p).length_squared()
                                == pt_to_vec2d(second.projected_line.a - first_start_p)
                                    .length_squared()
                                && pt_to_vec2d(first.projected_line.b - first.projected_line.a)
                                    .length_squared()
                                    < pt_to_vec2d(second.projected_line.b - second.projected_line.a)
                                        .length_squared())))))
    };
    // MultiMaterialSegmentation.cpp:704 — std::sort with the strict-weak-order comparator.
    // R942 (gate MMS_PAINTED_LIBCXX_SORT): std::sort is libc++'s introsort, NOT stable;
    // painted lines that tie on (contour, line, start distance, length) — the same contour
    // segment painted by two colors, or duplicates — come out in libc++'s order, which then
    // decides which one filter_painted_lines keeps. Off: the earlier stable sort_by.
    if crate::faithful_gate("MMS_PAINTED_LIBCXX_SORT") {
        crate::clipper::libcxx_sort(&mut painted_lines, |a, b| comp(a, b));
    } else {
    painted_lines.sort_by(|a, b| {
        if comp(a, b) {
            std::cmp::Ordering::Less
        } else if comp(b, a) {
            std::cmp::Ordering::Greater
        } else {
            std::cmp::Ordering::Equal
        }
    });
    }

    filter_sorted_painted_lines(contours, &painted_lines)
}

/// The end of `post_process_painted_lines()` (MultiMaterialSegmentation.cpp:706-716): what `filter_painted_lines()` keeps of the
/// painted lines of each segment, the lines being sorted.
pub fn filter_sorted_painted_lines(contours: &[Contour], painted_lines: &[PaintedLine]) -> Vec<Vec<PaintedLine>> {
    // MultiMaterialSegmentation.cpp:706-716
    let mut filtered_painted_lines: Vec<Vec<PaintedLine>> = vec![Vec::new(); contours.len()];
    let mut prev_painted_line_idx = 0usize;
    for curr_painted_line_idx in 0..painted_lines.len() {
        let next_painted_line_idx = curr_painted_line_idx + 1;
        if next_painted_line_idx >= painted_lines.len()
            || painted_lines[curr_painted_line_idx].contour_idx
                != painted_lines[next_painted_line_idx].contour_idx
            || painted_lines[curr_painted_line_idx].line_idx
                != painted_lines[next_painted_line_idx].line_idx
        {
            // MultiMaterialSegmentation.cpp:711-713
            let start_line = &painted_lines[prev_painted_line_idx];
            let line_to_process = contours[start_line.contour_idx].segment(start_line.line_idx);
            let contour_idx = painted_lines[curr_painted_line_idx].contour_idx;
            let filtered = filter_painted_lines(
                &line_to_process,
                prev_painted_line_idx,
                curr_painted_line_idx,
                painted_lines,
            );
            filtered_painted_lines[contour_idx].extend(filtered);
            prev_painted_line_idx = next_painted_line_idx;
        }
    }

    filtered_painted_lines
}

// MultiMaterialSegmentation.cpp:721
#[allow(dead_code)]
fn are_lines_connected(colored_lines: &[ColoredLine]) -> bool {
    for line_idx in 1..colored_lines.len() {
        if colored_lines[line_idx - 1].line.b != colored_lines[line_idx].line.a {
            return false;
        }
    }
    true
}

// MultiMaterialSegmentation.cpp:730
pub fn colorize_line(
    line_to_process: &Line,
    start_idx: usize,
    end_idx: usize,
    painted_contour: &[PaintedLine],
) -> ColoredLines {
    debug_assert!(
        start_idx < painted_contour.len() && end_idx < painted_contour.len() && start_idx <= end_idx
    );

    // MultiMaterialSegmentation.cpp:738-743
    let filter_eps_value = scale_(0.1) as f64;
    let mut final_lines: ColoredLines = Vec::new();
    let first_line = painted_contour[start_idx];
    let dist_to_start = pt_to_vec2d(first_line.projected_line.a - line_to_process.a).length();
    if dist_to_start > filter_eps_value {
        final_lines.push(ColoredLine::new(
            Line::new(line_to_process.a, first_line.projected_line.a),
            0,
        ));
    }
    final_lines.push(ColoredLine::new(first_line.projected_line, first_line.color));

    // MultiMaterialSegmentation.cpp:745-761
    for line_idx in (start_idx + 1)..=end_idx {
        let curr = painted_contour[line_idx];
        let prev_color = final_lines.last().unwrap().color;
        let prev_b = final_lines.last().unwrap().line.b;

        let line_dist = pt_to_vec2d(curr.projected_line.a - prev_b).length();
        if line_dist <= filter_eps_value {
            if prev_color == curr.color {
                final_lines.last_mut().unwrap().line.b = curr.projected_line.b;
            } else {
                final_lines.last_mut().unwrap().line.b = curr.projected_line.a;
                final_lines.push(ColoredLine::new(curr.projected_line, curr.color));
            }
        } else {
            final_lines.push(ColoredLine::new(Line::new(prev_b, curr.projected_line.a), 0));
            final_lines.push(ColoredLine::new(curr.projected_line, curr.color));
        }
    }

    // If there is non-painted space, then inserts line painted by a default color.
    // MultiMaterialSegmentation.cpp:764-765
    let dist_to_end = pt_to_vec2d(final_lines.last().unwrap().line.b - line_to_process.b).length();
    if dist_to_end > filter_eps_value {
        let last_b = final_lines.last().unwrap().line.b;
        final_lines.push(ColoredLine::new(Line::new(last_b, line_to_process.b), 0));
    }

    // Make sure all the lines are connected.
    // MultiMaterialSegmentation.cpp:768
    debug_assert!(are_lines_connected(&final_lines));

    // MultiMaterialSegmentation.cpp:770-777
    for line_idx in 2..final_lines.len() {
        let line_0 = final_lines[line_idx - 2];
        let line_2 = final_lines[line_idx];
        let line_1 = &mut final_lines[line_idx - 1];

        if line_0.color == line_2.color && line_0.color != line_1.color {
            if line_1.line.length() <= crate::libslic3r::scale_macro(0.2) {
                line_1.color = line_0.color;
            }
        }
    }

    // MultiMaterialSegmentation.cpp:779-790
    let mut colored_lines_simple: ColoredLines = Vec::new();
    colored_lines_simple.push(final_lines[0]);
    for line_idx in 1..final_lines.len() {
        let line_0 = final_lines[line_idx];

        if colored_lines_simple.last().unwrap().color == line_0.color {
            colored_lines_simple.last_mut().unwrap().line.b = line_0.line.b;
        } else {
            colored_lines_simple.push(line_0);
        }
    }

    let mut final_lines = colored_lines_simple;

    // MultiMaterialSegmentation.cpp:792-796
    if final_lines.len() > 1
        && final_lines[0].color != final_lines[1].color
        && final_lines[0].line.length() <= crate::libslic3r::scale_macro(0.2)
    {
        final_lines[1].line.a = final_lines[0].line.a;
        final_lines.remove(0);
    }

    // MultiMaterialSegmentation.cpp:798-802
    if final_lines.len() > 1 {
        let n = final_lines.len();
        if final_lines[n - 1].color != final_lines[n - 2].color
            && final_lines[n - 1].line.length() <= crate::libslic3r::scale_macro(0.2)
        {
            let last_b = final_lines[n - 1].line.b;
            final_lines[n - 2].line.b = last_b;
            final_lines.pop();
        }
    }

    final_lines
}

// MultiMaterialSegmentation.cpp:807
pub fn filter_colorized_polygon(mut new_lines: ColoredLines) -> ColoredLines {
    // MultiMaterialSegmentation.cpp:808-816
    for line_idx in 2..new_lines.len() {
        let line_0 = new_lines[line_idx - 2];
        let line_2 = new_lines[line_idx];
        let line_1 = &mut new_lines[line_idx - 1];

        if line_0.color == line_2.color && line_0.color != line_1.color && line_0.color >= 1 {
            if line_1.line.length() <= crate::libslic3r::scale_macro(0.5) {
                line_1.color = line_0.color;
            }
        }
    }

    // MultiMaterialSegmentation.cpp:818-830
    for line_idx in 3..new_lines.len() {
        let line_0 = new_lines[line_idx - 3];
        let line_3 = new_lines[line_idx];
        let line_1_color = new_lines[line_idx - 2].color;
        let line_2_color = new_lines[line_idx - 1].color;

        if line_0.color == line_3.color
            && (line_0.color != line_1_color || line_0.color != line_2_color)
            && line_0.color >= 1
            && line_3.color >= 1
        {
            let line_1_len = new_lines[line_idx - 2].line.length();
            let line_2_len = new_lines[line_idx - 1].line.length();
            if (line_1_len + line_2_len) <= crate::libslic3r::scale_macro(0.5) {
                new_lines[line_idx - 2].color = line_0.color;
                new_lines[line_idx - 1].color = line_0.color;
            }
        }
    }

    // MultiMaterialSegmentation.cpp:832-839
    let segment_length = |segment: &(usize, usize), new_lines: &ColoredLines| -> f64 {
        let mut total_length = 0.0;
        let mut seg_start_idx = segment.0;
        while seg_start_idx != segment.1 {
            total_length += new_lines[seg_start_idx].line.length();
            seg_start_idx = if seg_start_idx + 1 < new_lines.len() {
                seg_start_idx + 1
            } else {
                0
            };
        }
        total_length += new_lines[segment.1].line.length();
        total_length
    };

    // MultiMaterialSegmentation.cpp:832 / 841-857
    let segments = get_segments(&new_lines);
    if segments.len() >= 2 {
        for curr_idx in 0..segments.len() {
            let next_idx = next_idx_modulo(curr_idx, segments.len());
            debug_assert!(curr_idx != next_idx);

            let color0 = new_lines[segments[curr_idx].0].color;
            let color1 = new_lines[segments[next_idx].0].color;

            let seg0l = segment_length(&segments[curr_idx], &new_lines);
            let seg1l = segment_length(&segments[next_idx], &new_lines);

            if color0 != color1 && seg0l >= crate::libslic3r::scale_macro(0.1) && seg1l <= crate::libslic3r::scale_macro(0.2) {
                let mut seg_start_idx = segments[next_idx].0;
                while seg_start_idx != segments[next_idx].1 {
                    new_lines[seg_start_idx].color = color0;
                    seg_start_idx = if seg_start_idx + 1 < new_lines.len() {
                        seg_start_idx + 1
                    } else {
                        0
                    };
                }
                new_lines[segments[next_idx].1].color = color0;
            }
        }
    }

    // MultiMaterialSegmentation.cpp:859-874
    let segments = get_segments(&new_lines);
    if segments.len() >= 2 {
        for curr_idx in 0..segments.len() {
            let next_idx = next_idx_modulo(curr_idx, segments.len());
            debug_assert!(curr_idx != next_idx);

            let color0 = new_lines[segments[curr_idx].0].color;
            let color1 = new_lines[segments[next_idx].0].color;
            let seg1l = segment_length(&segments[next_idx], &new_lines);

            if color0 >= 1 && color0 != color1 && seg1l <= crate::libslic3r::scale_macro(0.2) {
                let mut seg_start_idx = segments[next_idx].0;
                while seg_start_idx != segments[next_idx].1 {
                    new_lines[seg_start_idx].color = color0;
                    seg_start_idx = if seg_start_idx + 1 < new_lines.len() {
                        seg_start_idx + 1
                    } else {
                        0
                    };
                }
                new_lines[segments[next_idx].1].color = color0;
            }
        }
    }

    // MultiMaterialSegmentation.cpp:876-891
    let segments = get_segments(&new_lines);
    if segments.len() >= 3 {
        for curr_idx in 0..segments.len() {
            let next_idx = next_idx_modulo(curr_idx, segments.len());
            let next_next_idx = next_idx_modulo(next_idx, segments.len());

            let color0 = new_lines[segments[curr_idx].0].color;
            let color1 = new_lines[segments[next_idx].0].color;
            let color2 = new_lines[segments[next_next_idx].0].color;

            if color0 > 0
                && color0 == color2
                && color0 != color1
                && segment_length(&segments[next_idx], &new_lines) <= crate::libslic3r::scale_macro(0.5)
            {
                let mut seg_start_idx = segments[next_next_idx].0;
                while seg_start_idx != segments[next_next_idx].1 {
                    new_lines[seg_start_idx].color = color0;
                    seg_start_idx = if seg_start_idx + 1 < new_lines.len() {
                        seg_start_idx + 1
                    } else {
                        0
                    };
                }
                new_lines[segments[next_next_idx].1].color = color0;
            }
        }
    }

    new_lines
}

// MultiMaterialSegmentation.cpp:896
#[allow(dead_code)]
pub fn colorize_contour(contour: &Contour, painted_contour: &[PaintedLine]) -> ColoredLines {
    // MultiMaterialSegmentation.cpp:897
    debug_assert!(
        painted_contour.is_empty()
            || painted_contour
                .iter()
                .all(|p_line| painted_contour[0].contour_idx == p_line.contour_idx)
    );

    // MultiMaterialSegmentation.cpp:899-906
    let mut colorized_contour: ColoredLines = Vec::new();
    if painted_contour.is_empty() {
        // Appends contour with default color for lines before the first PaintedLine.
        colorized_contour.reserve(contour.num_segments());
        for line in contour.segments() {
            colorized_contour.push(ColoredLine::new(line, 0));
        }
        return colorized_contour;
    }

    // MultiMaterialSegmentation.cpp:908-910
    colorized_contour.reserve(contour.num_segments() + painted_contour.len());
    for idx in 0..painted_contour.first().unwrap().line_idx {
        colorized_contour.push(ColoredLine::new(contour.segment(idx), 0));
    }

    // MultiMaterialSegmentation.cpp:912-927
    let mut prev_painted_line_idx = 0usize;
    for curr_painted_line_idx in 0..painted_contour.len() {
        let next_painted_line_idx = curr_painted_line_idx + 1;
        if next_painted_line_idx >= painted_contour.len()
            || painted_contour[curr_painted_line_idx].line_idx
                != painted_contour[next_painted_line_idx].line_idx
        {
            // MultiMaterialSegmentation.cpp:916-917
            colorized_contour.extend(colorize_line(
                &contour.segment(painted_contour[prev_painted_line_idx].line_idx),
                prev_painted_line_idx,
                curr_painted_line_idx,
                painted_contour,
            ));

            // Appends contour with default color for lines between the current and the next PaintedLine.
            // MultiMaterialSegmentation.cpp:919-922
            if next_painted_line_idx < painted_contour.len() {
                for idx in (painted_contour[curr_painted_line_idx].line_idx + 1)
                    ..painted_contour[next_painted_line_idx].line_idx
                {
                    colorized_contour.push(ColoredLine::new(contour.segment(idx), 0));
                }
            }

            prev_painted_line_idx = next_painted_line_idx;
        }
    }

    // Appends contour with default color for lines after the last PaintedLine.
    // MultiMaterialSegmentation.cpp:929-931
    for idx in (painted_contour.last().unwrap().line_idx + 1)..contour.num_segments() {
        colorized_contour.push(ColoredLine::new(contour.segment(idx), 0));
    }

    debug_assert!(!colorized_contour.is_empty());
    // MultiMaterialSegmentation.cpp:934
    filter_colorized_polygon(colorized_contour)
}

// MultiMaterialSegmentation.cpp:937
#[allow(dead_code)]
pub fn colorize_contours(
    contours: &[Contour],
    painted_contours: &[Vec<PaintedLine>],
) -> Vec<ColoredLines> {
    // MultiMaterialSegmentation.cpp:939-944
    debug_assert!(contours.len() == painted_contours.len());
    let mut colorized_contours: Vec<ColoredLines> = vec![Vec::new(); contours.len()];
    for contour_idx in 0..painted_contours.len() {
        colorized_contours[contour_idx] =
            colorize_contour(&contours[contour_idx], &painted_contours[contour_idx]);
    }

    // R454 accounting: contour LENGTH that ends up colour-0 (unpainted) vs each painted
    // colour, AFTER colorize_line + filter_colorized_polygon. The MMU partition is a
    // nearest-boundary Voronoi over these colours, so the colour-0 share here is the
    // upstream cause of the partition's colour-0 AREA share (MMS_PARTITION leftover).
    if crate::probe_enabled("MMS_DEBUG") {
        use std::sync::atomic::Ordering::Relaxed;
        for color_lines in &colorized_contours {
            for cl in color_lines {
                let d = cl.line.a - cl.line.b;
                let len = ((d.x as f64).hypot(d.y as f64)) * crate::libslic3r::scaling_factor();
                let c = (cl.color.max(0) as usize).min(COLOR_LEN_BUCKETS - 1);
                COLORIZED_LEN[c].fetch_add((len * 1000.0) as usize, Relaxed);
            }
        }
    }

    // MultiMaterialSegmentation.cpp:946-955
    let mut poly_idx = 0usize;
    for color_lines in &mut colorized_contours {
        let mut line_idx = 0usize;
        for color_line_idx in 0..color_lines.len() {
            color_lines[color_line_idx].poly_idx = poly_idx as i32;
            color_lines[color_line_idx].local_line_idx = line_idx as i32;
            line_idx += 1;
        }
        poly_idx += 1;
    }

    colorized_contours
}

// MultiMaterialSegmentation.cpp:960
// Determines if the line points from the point between two contour lines is pointing inside polygon or outside.
fn points_inside(contour_first: &Line, contour_second: &Line, new_point: &Point) -> bool {
    // MultiMaterialSegmentation.cpp:963-967
    // The pin's `assert`s here are compiled out (Release, -DNDEBUG): on a degenerate corner
    // (`left == middle`, reached on a diagram with a NaN Voronoi vertex) it goes on with a zero
    // vector, which `normalized()` returns unchanged. MMS_NDEBUG_ASSERTS_PIN=0 restores the
    // debug-build assertions of the earlier arm.
    let check = cfg!(debug_assertions) && !crate::faithful_gate("MMS_NDEBUG_ASSERTS_PIN");
    let three_points_inward_normal = |left: &Point, middle: &Point, right: &Point| -> PointF {
        if check {
            debug_assert!(left != middle);
            debug_assert!(middle != right);
        }
        (pt_to_vec2d(perp(*middle - *left)).normalize()
            + pt_to_vec2d(perp(*right - *middle)).normalize())
        .normalize()
    };

    // MultiMaterialSegmentation.cpp:969-974
    if check {
        debug_assert!(contour_first.b == contour_second.a);
    }
    let inward_normal =
        three_points_inward_normal(&contour_first.a, &contour_first.b, &contour_second.b);
    let edge_norm = pt_to_vec2d(*new_point - contour_first.b).normalize();
    let side = inward_normal.dot(&edge_norm);
    side > 0.0
}

// MultiMaterialSegmentation.cpp:978-981
// enum VD_ANNOTATION : Voronoi::VD::cell_type::color_type { VERTEX_ON_CONTOUR = 1, DELETED = 2 };
#[allow(non_snake_case, dead_code)]
pub mod VD_ANNOTATION {
    pub const VERTEX_ON_CONTOUR: usize = 1;
    pub const DELETED: usize = 2;
}

/// `Voronoi::VD` of the functions below: the port of `boost::polygon::voronoi_diagram<double>`. A
/// vertex and an edge are indices into `vertices()` and `edges()`; `color` is `mutable` in boost, so
/// the functions that colour take the diagram as `&mut`.
#[allow(dead_code)]
pub type VD = crate::boost_polygon_voronoi::VoronoiDiagram;

// MultiMaterialSegmentation.cpp:984-1012 (MM_SEGMENTATION_DEBUG_GRAPH)
// static void export_graph_to_svg(const std::string &path, const Voronoi::VD& vd, const std::vector<ColoredLines>& colored_polygons)
#[allow(dead_code)]
fn export_graph_to_svg(path: &str, vd: &VD, colored_polygons: &[ColoredLines]) {
    // scaled<coordf_t>(0.05f): the division is in float (Point.hpp `scaled`).
    let stroke_width: f64 = (0.05f32 / (crate::libslic3r::scaling_factor() as f32)) as f64;
    let bbox: BoundingBox = get_extents(colored_polygons);

    let mut svg = crate::svg::SVG::new_bbox_default(path, &bbox);
    for colored_lines in colored_polygons {
        for colored_line in colored_lines {
            svg.draw_line(&colored_line.line, "black", stroke_width);
        }
    }

    // Geometry::VoronoiUtils::is_in_range<coord_t>(double value) (VoronoiUtils.hpp:99-102)
    let is_in_range_value = |value: f64| -> bool { (Coord::MIN as f64) <= value && value <= (Coord::MAX as f64) };
    // Geometry::VoronoiUtils::is_in_range<coord_t>(const VD::vertex_type &vertex) (VoronoiUtils.hpp:104-107)
    let is_in_range_vertex = |vertex: usize| -> bool {
        let v = &vd.vertices()[vertex];
        v.x().is_finite() && v.y().is_finite() && is_in_range_value(v.x()) && is_in_range_value(v.y())
    };

    for vertex in 0..vd.num_vertices() {
        if is_in_range_vertex(vertex) {
            let pt = Point::new(vd.vertices()[vertex].x() as Coord, vd.vertices()[vertex].y() as Coord);
            if vd.vertex_color(vertex) == VD_ANNOTATION::VERTEX_ON_CONTOUR {
                svg.draw_point(&pt, "blue", stroke_width as Coord);
            } else if vd.vertex_color(vertex) != VD_ANNOTATION::DELETED {
                svg.draw_point(&pt, "green", stroke_width as Coord);
            }
        }
    }

    for edge in 0..vd.num_edges() {
        // Geometry::VoronoiUtils::is_in_range<coord_t>(const VD::edge_type &edge) (VoronoiUtils.hpp:109-115)
        let is_in_range_edge = match (vd.edges()[edge].vertex0(), vd.vertex1(edge)) {
            (Some(v0), Some(v1)) => is_in_range_vertex(v0) && is_in_range_vertex(v1),
            _ => false,
        };
        if vd.is_infinite(edge) || !is_in_range_edge {
            continue;
        }

        let v0 = &vd.vertices()[vd.edges()[edge].vertex0().unwrap()];
        let v1 = &vd.vertices()[vd.vertex1(edge).unwrap()];
        let from = Point::new(v0.x() as Coord, v0.y() as Coord);
        let to = Point::new(v1.x() as Coord, v1.y() as Coord);

        if vd.edge_color(edge) != VD_ANNOTATION::DELETED {
            svg.draw_line(&Line::new(from, to), "red", stroke_width);
        }
    }
}

/// `edge->prev()->twin()` (voronoi_diagram.hpp:196-197 `rot_next`), the step of the walks around a vertex.
#[allow(dead_code)]
#[inline]
fn vd_prev_twin(vd: &VD, edge: usize) -> usize {
    vd.edges()[vd.edges()[edge].prev().expect("voronoi_edge::prev")].twin().expect("voronoi_edge::twin")
}

// MultiMaterialSegmentation.cpp:1016-1025
// static size_t non_deleted_edge_count(const VD::vertex_type &vertex)
#[allow(dead_code)]
pub fn non_deleted_edge_count(vd: &VD, vertex: usize) -> usize {
    let mut non_deleted_edge_cnt: usize = 0;
    let incident_edge = vd.vertices()[vertex].incident_edge().expect("voronoi_vertex::incident_edge");
    let mut edge = incident_edge;
    loop {
        if vd.edge_color(edge) != VD_ANNOTATION::DELETED {
            non_deleted_edge_cnt += 1;
        }
        edge = vd_prev_twin(vd, edge);
        if edge == incident_edge {
            break;
        }
    }

    non_deleted_edge_cnt
}

// MultiMaterialSegmentation.cpp:1027-1032
// static bool can_vertex_be_deleted(const VD::vertex_type &vertex)
#[allow(dead_code)]
pub fn can_vertex_be_deleted(vd: &VD, vertex: usize) -> bool {
    if vd.vertex_color(vertex) == VD_ANNOTATION::VERTEX_ON_CONTOUR || vd.vertex_color(vertex) == VD_ANNOTATION::DELETED {
        return false;
    }

    non_deleted_edge_count(vd, vertex) <= 1
}

// MultiMaterialSegmentation.cpp:1034-1052
// static void delete_vertex_deep(const VD::vertex_type &vertex)
#[allow(dead_code)]
pub fn delete_vertex_deep(vd: &mut VD, vertex: usize) {
    let mut vertices_to_delete: std::collections::VecDeque<usize> = std::collections::VecDeque::new();
    vertices_to_delete.push_back(vertex);

    while !vertices_to_delete.is_empty() {
        let vertex_to_delete = *vertices_to_delete.front().unwrap();
        vertices_to_delete.pop_front();
        vd.set_vertex_color(vertex_to_delete, VD_ANNOTATION::DELETED);

        let incident_edge = vd.vertices()[vertex_to_delete].incident_edge().expect("voronoi_vertex::incident_edge");
        let mut edge = incident_edge;
        loop {
            vd.set_edge_color(edge, VD_ANNOTATION::DELETED);
            let twin = vd.edges()[edge].twin().expect("voronoi_edge::twin");
            vd.set_edge_color(twin, VD_ANNOTATION::DELETED);

            if vd.is_finite(edge) && can_vertex_be_deleted(vd, vd.vertex1(edge).unwrap()) {
                vertices_to_delete.push_back(vd.vertex1(edge).unwrap());
            }
            edge = vd_prev_twin(vd, edge);
            if edge == incident_edge {
                break;
            }
        }
    }
}

/// The functions of MultiMaterialSegmentation.cpp:1054-1072 on the Voronoi diagram. `mk_point_vec2d`
/// is here the C++ function of that name (a vertex as a `Vec2d`); the `mk_point_vec2d` at the top of
/// this file is `mk_point(const Vec2d &)`.
#[allow(dead_code)]
mod vd_vectors {
    use super::{PointF, VD};

    // MultiMaterialSegmentation.cpp:1054-1057
    // static inline Vec2d mk_point_vec2d(const VD::vertex_type *point)
    #[inline]
    pub(super) fn mk_point_vec2d(vd: &VD, point: Option<usize>) -> PointF {
        let point = point.expect("mk_point_vec2d: point != nullptr");
        PointF::new(vd.vertices()[point].x(), vd.vertices()[point].y())
    }

    // MultiMaterialSegmentation.cpp:1059-1062
    // static inline Vec2d mk_vector_vec2d(const VD::edge_type *edge)
    #[inline]
    pub(super) fn mk_vector_vec2d(vd: &VD, edge: usize) -> PointF {
        let v1 = mk_point_vec2d(vd, vd.vertex1(edge));
        let v0 = mk_point_vec2d(vd, vd.edges()[edge].vertex0());
        PointF::new(v1.x - v0.x, v1.y - v0.y)
    }

    // MultiMaterialSegmentation.cpp:1064-1067
    // static inline Vec2d mk_flipped_vector_vec2d(const VD::edge_type *edge)
    #[inline]
    pub(super) fn mk_flipped_vector_vec2d(vd: &VD, edge: usize) -> PointF {
        let v0 = mk_point_vec2d(vd, vd.edges()[edge].vertex0());
        let v1 = mk_point_vec2d(vd, vd.vertex1(edge));
        PointF::new(v0.x - v1.x, v0.y - v1.y)
    }

    // MultiMaterialSegmentation.cpp:1069-1072
    // static double edge_length(const VD::edge_type &edge)
    pub(super) fn edge_length(vd: &VD, edge: usize) -> f64 {
        debug_assert!(vd.is_finite(edge));
        let v = mk_vector_vec2d(vd, edge);
        // Eigen `norm()` of a Vec2d: the square root of the sum of the two squares.
        (v.x * v.x + v.y * v.y).sqrt()
    }

    /// Eigen `normalized()` of a Vec2d (Dot.h): divided by the square root of its squared norm when
    /// that is positive, itself otherwise.
    #[inline]
    pub(super) fn normalized(v: PointF) -> PointF {
        let z = v.x * v.x + v.y * v.y;
        if z > 0.0 {
            let n = z.sqrt();
            PointF::new(v.x / n, v.y / n)
        } else {
            v
        }
    }
}

// MultiMaterialSegmentation.cpp:1069-1072
// static double edge_length(const VD::edge_type &edge)
/// The function of `vd_vectors`, for tests/multi_material_segmentation_native_parity.rs.
pub fn edge_length(vd: &VD, edge: usize) -> f64 {
    vd_vectors::edge_length(vd, edge)
}

// Used in remove_multiple_edges_in_vertices()
// Returns length of edge with is connected to contour. To this length is include other edges with follows it if they are almost straight (with the
// tolerance of 15) And also if node between two subsequent edges is connected only to these two edges.
// MultiMaterialSegmentation.cpp:1077-1113
// static inline double calc_total_edge_length(const VD::edge_type &starting_edge)
#[allow(dead_code)]
pub fn calc_total_edge_length(vd: &VD, starting_edge: usize) -> f64 {
    use vd_vectors::{edge_length, mk_flipped_vector_vec2d, mk_vector_vec2d, normalized};
    let mut total_edge_length: f64 = edge_length(vd, starting_edge);
    let mut prev: usize = starting_edge;
    loop {
        if vd.is_finite(prev) && non_deleted_edge_count(vd, vd.vertex1(prev).unwrap()) > 2 {
            break;
        }

        let mut found_next_edge = false;
        let mut current: usize = vd.edges()[prev].next().expect("voronoi_edge::next");
        loop {
            // The body of the C++ inner do-while; `continue` there goes to its condition.
            'body: {
                if vd.edge_color(current) == VD_ANNOTATION::DELETED {
                    break 'body;
                }

                let first_line_vec_n = normalized(mk_flipped_vector_vec2d(vd, prev));
                let second_line_vec_n = normalized(mk_vector_vec2d(vd, current));
                let mut angle: f64 =
                    (first_line_vec_n.x * second_line_vec_n.x + first_line_vec_n.y * second_line_vec_n.y).clamp(-1.0, 1.0).acos();
                // Slic3r::cross2(first_line_vec_n, second_line_vec_n) < 0.0
                if first_line_vec_n.x.mul_add(second_line_vec_n.y, -(first_line_vec_n.y * second_line_vec_n.x)) < 0.0 {
                    angle = 2.0f64.mul_add(PI, -angle);
                }

                if (angle - PI).abs() >= (PI / 12.0) {
                    break 'body;
                }

                prev = current;
                found_next_edge = true;
                total_edge_length += edge_length(vd, current);
            }
            if found_next_edge {
                break;
            }
            current = vd_prev_twin(vd, current);
            if current == vd.edges()[prev].next().expect("voronoi_edge::next") {
                break;
            }
        }

        if !found_next_edge {
            break;
        }

        if prev == starting_edge {
            break;
        }
    }

    total_edge_length
}

// When a Voronoi vertex has more than one Voronoi edge (for example, in concave parts of a polygon),
// we leave just one Voronoi edge in the Voronoi vertex.
// This Voronoi edge is selected based on a heuristic.
// MultiMaterialSegmentation.cpp:1118-1145
// static void remove_multiple_edges_in_vertex(const VD::vertex_type &vertex)
#[allow(dead_code)]
pub fn remove_multiple_edges_in_vertex(vd: &mut VD, vertex: usize) {
    if non_deleted_edge_count(vd, vertex) <= 1 {
        return;
    }

    let mut edges_to_check: Vec<(usize, f64)> = Vec::new();
    let incident_edge = vd.vertices()[vertex].incident_edge().expect("voronoi_vertex::incident_edge");
    let mut edge = incident_edge;
    loop {
        if vd.edge_color(edge) != VD_ANNOTATION::DELETED {
            edges_to_check.push((edge, calc_total_edge_length(vd, edge)));
        }
        edge = vd_prev_twin(vd, edge);
        if edge == incident_edge {
            break;
        }
    }

    crate::clipper::libcxx_sort(&mut edges_to_check, |l, r| l.1 > r.1);

    while edges_to_check.len() > 1 {
        let edge_to_check = edges_to_check.last().unwrap().0;
        vd.set_edge_color(edge_to_check, VD_ANNOTATION::DELETED);
        let twin = vd.edges()[edge_to_check].twin().expect("voronoi_edge::twin");
        vd.set_edge_color(twin, VD_ANNOTATION::DELETED);

        let vertex_to_delete = vd.vertex1(edge_to_check).expect("voronoi_edge::vertex1");
        if can_vertex_be_deleted(vd, vertex_to_delete) {
            delete_vertex_deep(vd, vertex_to_delete);
        }

        edges_to_check.pop();
    }
}

// For every ColoredLine in lines_colored_out, assign the index of the polygon to which it belongs
// and also the index of this line inside of the polygon.
// MultiMaterialSegmentation.cpp:1617
fn init_polygon_indices(
    graph: &MmuGraph,
    color_poly: &[Vec<ColoredLine>],
    lines_colored_out: &mut [ColoredLine],
) {
    let mut poly_idx = 0usize;
    for color_lines in color_poly {
        let mut line_idx = 0usize;
        for _color_line_idx in 0..color_lines.len() {
            let from_idx = graph.get_global_index(poly_idx, line_idx);
            lines_colored_out[from_idx].poly_idx = poly_idx as i32;
            lines_colored_out[from_idx].local_line_idx = line_idx as i32;
            line_idx += 1;
        }
        poly_idx += 1;
    }
}

// MultiMaterialSegmentation.cpp:1632
fn line_intersection_with_epsilon(
    line_to_extend: &Line,
    other: &Line,
    intersection: &mut Point,
) -> bool {
    let mut extended_line = *line_to_extend;
    extended_line.extend(15.0 * scaled_epsilon());
    match extended_line.intersection(other) {
        Some(p) => {
            *intersection = p;
            true
        }
        None => false,
    }
}

// MultiMaterialSegmentation.cpp:1717-1720
// static inline bool is_point_closer_to_beginning_of_line(const Line &line, const Point &p)
// { return (p - line.a).cast<double>().squaredNorm() < (p - line.b).cast<double>().squaredNorm(); }
// `p - line.a` is a difference of the pin's int32 coord_t points (libslic3r.h:38-40), which wraps at 32 bits
// before the cast to double; squaredNorm is `x*x + y*y`, not fused (the products and the sum are separate
// functors of Eigen's reduction). Gate MMS_POINT_CLOSER_I32_PIN (faithful); `=0` keeps the i64 difference.
fn is_point_closer_to_beginning_of_line(line: &Line, p: &Point) -> bool {
    if crate::engine::engine().coord_t_is_int32() && crate::faithful_gate("MMS_POINT_CLOSER_I32_PIN") {
        let sq = |a: &Point| -> f64 {
            let x = (p.x as i32).wrapping_sub(a.x as i32) as f64;
            let y = (p.y as i32).wrapping_sub(a.y as i32) as f64;
            x * x + y * y
        };
        return sq(&line.a) < sq(&line.b);
    }
    pt_to_vec2d(*p - line.a).length_squared() < pt_to_vec2d(*p - line.b).length_squared()
}

// MultiMaterialSegmentation.cpp:1668
#[inline]
fn has_same_color(cl1: &ColoredLine, cl2: &ColoredLine) -> bool {
    cl1.color == cl2.color
}

// ---------------------------------------------------------------------------
// build_graph and its Voronoi helpers (MultiMaterialSegmentation.cpp:1650-1885)
// ---------------------------------------------------------------------------
//
// `build_graph` and its callees (`append_voronoi_vertices`, `clip_finite_voronoi_edge`,
// `Voronoi::Internal::clip_infinite_edge`, `mark_processed`, `is_edge_attach_to_contour` /
// `is_edge_connecting_two_contour_vertices`) are written over `VdColors`
// (geometry/voronoi_utils.rs), the part of boost's diagram interface they use, so they run
// on either of the crate's two diagrams. C++ stores the graph node index in each Voronoi
// vertex's `color()` and a processed flag in each edge's `color()`; so does this.
//
// The diagram (MultiMaterialSegmentation.cpp:1768-1769): C++ calls
// `Voronoi::VD::construct_voronoi(colored_lines.begin(), colored_lines.end(), true, ...)`,
// boost's builder followed by `detect_known_issues` and, on an issue, the repair by
// rotation (Voronoi.cpp:20-75). With `MMSEG_VORONOI_PORT` (on unless `=0`) that is what
// runs, on the port of boost::polygon's builder
// (`geometry::voronoi_diagram::boost_polygon::VoronoiDiagram`). With `=0` the diagram is
// the `boostvoronoi` crate's, built without detection or repair, as it was until R900; if
// that build fails, the contour-only graph is returned.
//
// C++ `vertex.color(-1)` marks "this Voronoi vertex was not assigned a graph node". What
// `color()` then returns is `VdColors::color_unset()`: far above every node index, so the
// `color >= nodes_count()` / `is_vertex_on_contour` tests behave as in C++.

// MultiMaterialSegmentation.cpp:208-224 — the `CPoint` value stored in
// `ClosestPointInRadiusLookup`. `point` is the grid key (mk_point-rounded), `point_double`
// the exact scaled-double coordinate, and `point_idx` / `contour_idx` the payload
// (graph node index for Voronoi points, or contour+point index for contour points).
#[derive(Clone, Copy, Debug)]
struct CPoint {
    point_double: PointF,
    point: Point,
    point_idx: usize,
    contour_idx: usize,
}

impl CPoint {
    // MultiMaterialSegmentation.cpp:211 — CPoint(point, contour_idx, point_idx).
    #[inline]
    fn with_contour(point_double: PointF, contour_idx: usize, point_idx: usize) -> Self {
        Self {
            point_double,
            point: mk_point_vec2d(point_double),
            point_idx,
            contour_idx,
        }
    }

    // MultiMaterialSegmentation.cpp:213 — CPoint(point, point_idx) (contour_idx = 0).
    #[inline]
    fn new(point_double: PointF, point_idx: usize) -> Self {
        Self {
            point_double,
            point: mk_point_vec2d(point_double),
            point_idx,
            contour_idx: 0,
        }
    }
}

// Point.hpp:378 — ClosestPointInRadiusLookup, specialized to `CPoint`/`CPointAccessor`.
// A spatial hash over grid cells sized ~2*search_radius; `find` returns the closest entry
// within `search_radius`, `find_all` every entry within it. Ported faithfully (only the
// `insert`/`find`/`find_all` used by `append_voronoi_vertices`; `erase` is not needed).
struct CPointLookup {
    map: HashMap<(Coord, Coord), Vec<CPoint>>,
    search_radius: Coord,
    grid_resolution: Coord,
    grid_log2: Coord,
}

impl CPointLookup {
    // Point.hpp:381-410 — constructor computing m_grid_log2 = ceil(log2(2*radius+4)).
    fn new(search_radius: Coord) -> Self {
        let gridres = 2 * search_radius + 4;
        let mut grid_resolution = gridres;
        let mut grid_log2: Coord = 0;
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
        let grid_resolution = 1 << grid_log2;
        Self {
            map: HashMap::new(),
            search_radius,
            grid_resolution,
            grid_log2,
        }
    }

    // Point.hpp:412-416 — insert value keyed by (pt >> grid_log2).
    fn insert(&mut self, value: CPoint) {
        let key = (value.point.x >> self.grid_log2, value.point.y >> self.grid_log2);
        self.map.entry(key).or_default().push(value);
    }

    // Point.hpp:433-458 — closest value within search_radius (or None).
    fn find(&self, pt: Point) -> (Option<CPoint>, f64) {
        let mut value_min: Option<CPoint> = None;
        let mut dist_min = f64::MAX;
        let grid_corner = (
            (pt.x + (self.grid_resolution >> 1)) >> self.grid_log2,
            (pt.y + (self.grid_resolution >> 1)) >> self.grid_log2,
        );
        for neighbor_y in -1..1 {
            for neighbor_x in -1..1 {
                if let Some(bucket) =
                    self.map.get(&(grid_corner.0 + neighbor_x, grid_corner.1 + neighbor_y))
                {
                    for value in bucket {
                        let d2 = pt_to_vec2d(pt - value.point).length_squared();
                        if d2 < dist_min {
                            dist_min = d2;
                            value_min = Some(*value);
                        }
                    }
                }
            }
        }
        if value_min.is_some() && dist_min < self.search_radius as f64 * self.search_radius as f64 {
            (value_min, dist_min)
        } else {
            (None, f64::MAX)
        }
    }

    // Point.hpp:461-483 — every value within search_radius (squared distances).
    fn find_all(&self, pt: Point) -> Vec<(CPoint, f64)> {
        let mut out: Vec<(CPoint, f64)> = Vec::new();
        let r2 = self.search_radius as f64 * self.search_radius as f64;
        let grid_corner = (
            (pt.x + (self.grid_resolution >> 1)) >> self.grid_log2,
            (pt.y + (self.grid_resolution >> 1)) >> self.grid_log2,
        );
        for neighbor_y in -1..1 {
            for neighbor_x in -1..1 {
                if let Some(bucket) =
                    self.map.get(&(grid_corner.0 + neighbor_x, grid_corner.1 + neighbor_y))
                {
                    for value in bucket {
                        let d2 = pt_to_vec2d(pt - value.point).length_squared();
                        if d2 <= r2 {
                            out.push((*value, d2));
                        }
                    }
                }
            }
        }
        out
    }
}

// MultiMaterialSegmentation.cpp:48-56 — vertex_equal_to_point. C++ forces the FPU
// temporary to 64-bit then compares with boost::polygon's ULP comparison
// (`vertex_equality_predicate_type::ULPS` = 128). `ulp_eq` reproduces that ULP distance.
#[inline]
fn vertex_equal_to_point(vx: f64, vy: f64, ipt: PointF) -> bool {
    ulp_eq(vx, ipt.x, 128) && ulp_eq(vy, ipt.y, 128)
}

/// The two `vertex_equal_to_point` overloads of MultiMaterialSegmentation.cpp:49-58, one implementation per
/// argument type of the C++ (a vertex by reference and by pointer), as `MkPoint`.
#[allow(dead_code)]
trait VertexEqualToPoint {
    fn vertex_equal_to_point(self, ipt: &PointF) -> bool;
}

// MultiMaterialSegmentation.cpp:49-56
// static bool vertex_equal_to_point(const Voronoi::VD::vertex_type &vertex, const Vec2d &ipt)
// boost::polygon's ulp_comparison with vertex_equality_predicate_type::ULPS (128) on both coordinates.
impl VertexEqualToPoint for crate::boost_polygon_voronoi::VoronoiVertex {
    #[inline]
    fn vertex_equal_to_point(self, ipt: &PointF) -> bool {
        vertex_equal_to_point(self.x(), self.y(), *ipt)
    }
}

// MultiMaterialSegmentation.cpp:58
// static inline bool vertex_equal_to_point(const Voronoi::VD::vertex_type *vertex, const Vec2d &ipt) { return vertex_equal_to_point(*vertex, ipt); }
impl VertexEqualToPoint for &crate::boost_polygon_voronoi::VoronoiVertex {
    #[inline]
    fn vertex_equal_to_point(self, ipt: &PointF) -> bool {
        vertex_equal_to_point(self.x(), self.y(), *ipt)
    }
}

// boost::polygon::detail::ulp_comparison<double>: EQUAL iff the two doubles are within
// `ulps` representable steps of each other (same logic as `geometry::voronoi_annotation`).
fn ulp_eq(a: f64, b: f64, ulps: i64) -> bool {
    if a == b {
        return true;
    }
    if a.is_nan() || b.is_nan() {
        return false;
    }
    if a.is_infinite() || b.is_infinite() {
        return a == b;
    }
    let a_bits = a.to_bits() as i64;
    let b_bits = b.to_bits() as i64;
    if (a_bits ^ b_bits) < 0 {
        return a.abs() < f64::EPSILON && b.abs() < f64::EPSILON;
    }
    (a_bits - b_bits).abs() <= ulps
}

// `edge->cell()->source_index()`: the source (input-segment) index of the cell an edge
// belongs to. Because build_graph constructs the Voronoi diagram from exactly the flat
// `to_lines(color_poly)` segment list, this index maps 1:1 onto `lines_colored` and the
// graph's border arcs.
#[inline]
fn edge_cell_source_index<D: VdColors>(diagram: &D, edge_id: usize) -> usize {
    diagram.cell_source_index(diagram.edge_cell(edge_id))
}

// VoronoiVisualUtils.hpp:233-241 — Voronoi::Internal::retrieve_point. For our segment-only
// input a point cell is a segment endpoint, so SEGMENT_START_POINT → low (a), anything
// else → high (b); SINGLE_POINT falls back to the point list (unused here, kept for fidelity).
#[inline]
fn retrieve_point_vd(
    points: &[Point],
    segments: &[(PointF, PointF)],
    src_index: usize,
    src_cat: usize,
) -> PointF {
    if src_cat == SOURCE_CATEGORY_SINGLE_POINT {
        PointF::new(points[src_index].x as f64, points[src_index].y as f64)
    } else if src_cat == SOURCE_CATEGORY_SEGMENT_START_POINT {
        segments[src_index].0
    } else {
        segments[src_index].1
    }
}

// VoronoiVisualUtils.hpp:243-279 — Voronoi::Internal::clip_infinite_edge. Returns the two
// clipped sample points of an infinite edge (empty on the degenerate two-segment case).
//
// `contract`: the two coordinates of the far point are each one source expression,
// `vertex->x() + direction.x() * koef`, which the reference build (Apple clang arm64,
// -ffp-contract=on) fuses. The walk over the `boostvoronoi` crate's diagram never fused
// them and keeps that (`false`), so that its output stays what it was.
fn clip_infinite_edge<D: VdColors>(
    diagram: &D,
    points: &[Point],
    segments: &[(PointF, PointF)],
    edge_id: usize,
    bbox_max_size: f64,
    contract: bool,
) -> Vec<PointF> {
    // VoronoiVisualUtils.hpp:245-246 — assert is_infinite() and exactly one null vertex.
    let v0 = diagram.edge_vertex0(edge_id);
    let v1 = diagram.edge_vertex1(edge_id);

    // VoronoiVisualUtils.hpp:248-249
    let cell1 = diagram.edge_cell(edge_id);
    let cell2 = diagram.edge_cell(diagram.edge_twin(edge_id));
    let (c1_point, c1_seg, c1_src, c1_cat) = (
        diagram.cell_contains_point(cell1),
        diagram.cell_contains_segment(cell1),
        diagram.cell_source_index(cell1),
        diagram.cell_source_category(cell1),
    );
    let (c2_point, c2_src, c2_cat) =
        (diagram.cell_contains_point(cell2), diagram.cell_source_index(cell2), diagram.cell_source_category(cell2));

    // VoronoiVisualUtils.hpp:251-255 — infinite edges cannot separate two segment cells.
    if !c1_point && !c2_point {
        return Vec::new();
    }

    // VoronoiVisualUtils.hpp:256-270 — the direction the infinite ray travels.
    let direction: PointF = if c1_point && c2_point {
        // Point-Point bisector (primary edge).
        let mut p1 = retrieve_point_vd(points, segments, c1_src, c1_cat);
        let mut p2 = retrieve_point_vd(points, segments, c2_src, c2_cat);
        if v0.is_none() {
            std::mem::swap(&mut p1, &mut p2);
        }
        PointF::new(p1.y - p2.y, p2.x - p1.x)
    } else {
        // Point-Segment bisector (secondary edge): perpendicular to the segment.
        let seg = if c1_seg {
            segments[c1_src]
        } else {
            segments[c2_src]
        };
        // direction.x = high(seg).y - low(seg).y; direction.y = low(seg).x - high(seg).x.
        PointF::new(seg.1.y - seg.0.y, seg.0.x - seg.1.x)
    };

    // VoronoiVisualUtils.hpp:271-278 — extend the finite endpoint along `direction`.
    let koef = bbox_max_size / direction.x.abs().max(direction.y.abs());
    let far = |vx: f64, vy: f64| -> PointF {
        if contract {
            PointF::new(direction.x.mul_add(koef, vx), direction.y.mul_add(koef, vy))
        } else {
            PointF::new(vx + direction.x * koef, vy + direction.y * koef)
        }
    };
    let mut clipped: Vec<PointF> = Vec::new();
    if v0.is_none() {
        let v1 = match v1 {
            Some(v) => v,
            None => return Vec::new(),
        };
        let (vx, vy) = (diagram.vertex_x(v1), diagram.vertex_y(v1));
        clipped.push(far(vx, vy));
        clipped.push(PointF::new(vx, vy));
    } else {
        let v0 = v0.unwrap();
        let (vx, vy) = (diagram.vertex_x(v0), diagram.vertex_y(v0));
        clipped.push(PointF::new(vx, vy));
        clipped.push(far(vx, vy));
    }
    clipped
}

// MultiMaterialSegmentation.cpp:1650-1666 — clip_finite_voronoi_edge. `v0`/`v1` are the
// two vertex coordinates as scaled doubles (mk_vec2). All Point conversions truncate
// toward zero (mk_point(vertex) / Vec2d::cast<coord_t>()).
fn clip_finite_voronoi_edge(v0: PointF, v1: PointF, bbox: &BoundingBoxF) -> Line {
    let contains_v0 = bbox.contains_point(&v0);
    let contains_v1 = bbox.contains_point(&v1);
    if (contains_v0 && contains_v1) || (!contains_v0 && !contains_v1) {
        // MultiMaterialSegmentation.cpp:1728 `{mk_point(edge.vertex0()), mk_point(edge.vertex1())}`.
        // The pin's coord_t is int32_t (libslic3r.h:38-40): a vertex beyond +-2^31 (a far vertex
        // of a diagram the pin logs as "missing Voronoi vertex even after the rotation") comes out
        // of clang arm64's code here as the low 32 bits of the int64 conversion (measured in a
        // probe of the pin: 41916504716 -> -1033168244). Gate MMS_CLIP_EDGE_I32_PIN (faithful).
        if crate::engine::engine().coord_t_is_int32() && crate::faithful_gate("MMS_CLIP_EDGE_I32_PIN") {
            let wrap = |v: f64| -> Coord { ((v as i64) as i32) as Coord };
            return Line::new(Point::new(wrap(v0.x), wrap(v0.y)), Point::new(wrap(v1.x), wrap(v1.y)));
        }
        return Line::new(vec2d_to_pt(v0), vec2d_to_pt(v1));
    }

    let vector = (v1 - v0).normalize() * bbox.size().length();
    let (nv0, nv1) = if !contains_v0 {
        (v1 - vector, v1)
    } else {
        (v0, v0 + vector)
    };
    Line::new(vec2d_to_pt(nv0), vec2d_to_pt(nv1))
}

// MultiMaterialSegmentation.cpp:1638-1643 — mark_processed: set the processed flag on the
// half-edge AND its twin (C++ `edge->color(true)`).
#[inline]
fn mark_processed<D: VdColors>(diagram: &mut D, edge_id: usize) {
    diagram.set_edge_color(edge_id, 1);
    let twin = diagram.edge_twin(edge_id);
    diagram.set_edge_color(twin, 1);
}

// MultiMaterialSegmentation.cpp:1711-1717 — get_prev_contour_line lambda.
#[inline]
fn prev_contour_line(
    lines_colored: &[ColoredLine],
    color_poly: &[Vec<ColoredLine>],
    graph: &MmuGraph,
    source_index: usize,
) -> ColoredLine {
    let cl = lines_colored[source_index];
    let local = cl.local_line_idx as usize;
    let size = color_poly[cl.poly_idx as usize].len();
    let prev = graph.get_global_index(cl.poly_idx as usize, if local > 0 { local - 1 } else { size - 1 });
    lines_colored[prev]
}

// MultiMaterialSegmentation.cpp:1719-1724 — get_next_contour_line lambda.
#[inline]
fn next_contour_line(
    lines_colored: &[ColoredLine],
    color_poly: &[Vec<ColoredLine>],
    graph: &MmuGraph,
    source_index: usize,
) -> ColoredLine {
    let cl = lines_colored[source_index];
    let local = cl.local_line_idx as usize;
    let size = color_poly[cl.poly_idx as usize].len();
    let next = graph.get_global_index(cl.poly_idx as usize, (local + 1) % size);
    lines_colored[next]
}

// MultiMaterialSegmentation.cpp:1774-1788 — append_edge_if_intersects_with_contour lambda.
// `vertex_color` is the resolved graph node index of vertex0 or vertex1 (C++ selects it
// via the `Vertex` enum). `edge_line`/`contour_line` are captured from the caller.
#[allow(clippy::too_many_arguments)]
fn append_edge_if_intersects_with_contour<D: VdColors>(
    graph: &mut MmuGraph,
    diagram: &mut D,
    lines_colored: &[ColoredLine],
    edge_line: &Line,
    contour_line: &Line,
    edge_id: usize,
    cell_src: usize,
    twin_cell_src: usize,
    vertex_color: usize,
) {
    let contour_line_twin = lines_colored[twin_cell_src].line;
    let mut intersection = Point::default();
    if line_intersection_with_epsilon(&contour_line_twin, edge_line, &mut intersection) {
        let graph_arc = graph.get_border_arc(twin_cell_src);
        let to_idx_l = if is_point_closer_to_beginning_of_line(&contour_line_twin, &intersection) {
            graph_arc.from_idx
        } else {
            graph_arc.to_idx
        };
        graph.append_edge_default(vertex_color, to_idx_l);
    } else if line_intersection_with_epsilon(contour_line, edge_line, &mut intersection) {
        let graph_arc = graph.get_border_arc(cell_src);
        let to_idx_l = if is_point_closer_to_beginning_of_line(contour_line, &intersection) {
            graph_arc.from_idx
        } else {
            graph_arc.to_idx
        };
        graph.append_edge_default(vertex_color, to_idx_l);
    }
    mark_processed(diagram, edge_id);
}

// MultiMaterialSegmentation.cpp:1670-1885 — build_graph. The C++ `throw_on_cancel`
// parameter is dropped (the Rust port runs serially).
pub fn build_graph(_layer_idx: usize, color_poly: &[Vec<ColoredLine>]) -> MmuGraph {
    // MultiMaterialSegmentation.cpp:1673-1675.
    let color_poly_tmp = colored_points_to_polygon(color_poly);
    // to_points(color_poly_tmp) / to_lines(color_poly_tmp): the flat contour point and
    // line lists. Derived from the same source as the Voronoi segments below so cell
    // source indices line up with `lines_colored` and the graph border arcs.
    let mut points: Vec<Point> = Vec::new();
    let mut lines: Vec<Line> = Vec::new();
    for polygon in &color_poly_tmp {
        for pt in &polygon.points {
            points.push(*pt);
        }
        for line in polygon.lines() {
            lines.push(line);
        }
    }

    // MultiMaterialSegmentation.cpp:1682-1693 — force_edge_adding: true for each polygon
    // that is coloured entirely with a single colour (so at least one edge is still added).
    let mut force_edge_adding: Vec<bool> = vec![false; color_poly.len()];
    for (poly_idx, c_poly) in color_poly.iter().enumerate() {
        let first_color = match c_poly.first() {
            Some(l) => l.color,
            None => continue,
        };
        let mut force_edge = true;
        for c_line in c_poly {
            if c_line.color != first_color {
                force_edge = false;
                break;
            }
        }
        force_edge_adding[poly_idx] = force_edge;
    }

    // MultiMaterialSegmentation.cpp:1765-1766 — the flat colored-line segment list (the
    // diagram is built from a copy of it, so cell source_index maps to it).
    let mut lines_colored = to_lines(color_poly);
    let colored_lines = lines_colored.clone();

    // MultiMaterialSegmentation.cpp:1770-1778 — seed the graph with one node per contour
    // point, then add the border arcs and per-line polygon indices.
    let mut graph = MmuGraph::default();
    let seed = |graph: &mut MmuGraph, lines_colored: &mut ColoredLines, num_vertices: usize| {
        graph.nodes.reserve(points.len() + num_vertices);
        for point in &points {
            graph.nodes.push(Node {
                point: PointF::new(point.x as f64, point.y as f64),
                arc_idxs: Vec::new(),
            });
        }
        graph.add_contours(color_poly);
        init_polygon_indices(graph, color_poly, lines_colored);
        debug_assert!(graph.nodes.len() == lines_colored.len());
    };

    // MultiMaterialSegmentation.cpp:1768-1769 Voronoi::VD vd;
    // vd.construct_voronoi(colored_lines.begin(), colored_lines.end(), true, throw_on_cancel);
    if crate::faithful_gate("MMSEG_VORONOI_PORT") {
        let mut vd = crate::geometry::voronoi_diagram::boost_polygon::VoronoiDiagram::new();
        vd.construct_voronoi(&colored_lines, true);
        seed(&mut graph, &mut lines_colored, vd.diagram().num_vertices());
        build_graph_from_voronoi_diagram(
            vd.diagram_mut(),
            &mut graph,
            color_poly,
            &color_poly_tmp,
            &points,
            &lines,
            &lines_colored,
            &mut force_edge_adding,
            true,
        );
    } else {
        // MMSEG_VORONOI_PORT=0, the engine's output until R900: the `boostvoronoi` crate's
        // diagram, built from the segments without detection or repair.
        let bv_segments: Vec<bv::Line<i64>> = colored_lines
            .iter()
            .map(|cl| {
                bv::Line::new(
                    bv::Point {
                        x: cl.line.a.x,
                        y: cl.line.a.y,
                    },
                    bv::Point {
                        x: cl.line.b.x,
                        y: cl.line.b.y,
                    },
                )
            })
            .collect();
        crate::geometry::voronoi_diagram::bv_reach_probe("multi_material_segmentation::bv::Builder");
        let diagram_opt = bv::Builder::<i64>::default()
            .with_segments(bv_segments.iter())
            .and_then(|b| b.build())
            .ok();
        seed(&mut graph, &mut lines_colored, diagram_opt.as_ref().map(|d| d.vertices().len()).unwrap_or(0));
        // If the raw Voronoi build failed, the contour graph is what is left.
        if let Some(mut diagram) = diagram_opt {
            build_graph_from_voronoi_diagram(
                &mut diagram,
                &mut graph,
                color_poly,
                &color_poly_tmp,
                &points,
                &lines,
                &lines_colored,
                &mut force_edge_adding,
                false,
            );
        }
    }

    // MultiMaterialSegmentation.cpp:1954-1955.
    graph.remove_nodes_with_one_arc();
    graph
}

// MultiMaterialSegmentation.cpp:1779-1952 — what `build_graph` does with the diagram: the
// Voronoi vertices become graph nodes and the Voronoi edges graph arcs. A function of its
// own so that it is written once for both diagrams. `contract` is `clip_infinite_edge`'s.
#[allow(clippy::too_many_arguments)]
fn build_graph_from_voronoi_diagram<D: VdColors>(
    diagram: &mut D,
    graph: &mut MmuGraph,
    color_poly: &[Vec<ColoredLine>],
    color_poly_tmp: &[Polygon],
    points: &[Point],
    lines: &[Line],
    lines_colored: &[ColoredLine],
    force_edge_adding: &mut [bool],
    contract: bool,
) {
    // MultiMaterialSegmentation.cpp:1708-1709 — append the interior Voronoi vertices.
    let bbox = polygons_extents(color_poly_tmp);
    graph.append_voronoi_vertices(diagram, color_poly_tmp, bbox);

    // MultiMaterialSegmentation.cpp:1726-1733 — the clip bbox (bbox grown by scale_(10)),
    // the max bbox dimension, and the double-typed input segments for clip_infinite_edge.
    let mut clip_bbox = bbox;
    clip_bbox.expand(scale_(10.0));
    let bbox_clip = BoundingBoxF::from_points_minmax(
        PointF::new(clip_bbox.min.x as f64, clip_bbox.min.y as f64),
        PointF::new(clip_bbox.max.x as f64, clip_bbox.max.y as f64),
    );
    let bbox_dim_max = (clip_bbox.size().x.max(clip_bbox.size().y)) as f64;
    let segments: Vec<(PointF, PointF)> = lines
        .iter()
        .map(|l| {
            (
                PointF::new(l.a.x as f64, l.a.y as f64),
                PointF::new(l.b.x as f64, l.b.y as f64),
            )
        })
        .collect();

    let num_edges = diagram.num_edges();

    // MultiMaterialSegmentation.cpp:1805-1936 — first edge pass (special cases first).
    for edge_id in 0..num_edges {
        let cell_src = edge_cell_source_index(diagram, edge_id);
        let twin_cell_src = edge_cell_source_index(diagram, diagram.edge_twin(edge_id));

        // MultiMaterialSegmentation.cpp:1807 — skip the second half-edge and processed edges.
        let processed = diagram.edge_color(edge_id) != 0;
        if cell_src > twin_cell_src || processed {
            continue;
        }

        let v0_id = diagram.edge_vertex0(edge_id);
        let v1_id = diagram.edge_vertex1(edge_id);
        // An edge is finite iff both endpoints exist.
        let is_finite = v0_id.is_some() && v1_id.is_some();

        if !is_finite && (v0_id.is_some() || v1_id.is_some()) {
            // MultiMaterialSegmentation.cpp:1739-1761 — infinite edge through a contour point.
            let samples = clip_infinite_edge(diagram, points, &segments, edge_id, bbox_dim_max, contract);
            if samples.is_empty() {
                continue;
            }
            let edge_line = Line::new(vec2d_to_pt(samples[0]), vec2d_to_pt(samples[1]));
            let contour_line = lines_colored[cell_src];
            let mut contour_intersection = Point::default();
            if line_intersection_with_epsilon(&contour_line.line, &edge_line, &mut contour_intersection)
            {
                let graph_arc = graph.get_border_arc(cell_src);
                let from_idx = match (v1_id, v0_id) {
                    (Some(v1), _) => diagram.vertex_color(v1),
                    (None, Some(v0)) => diagram.vertex_color(v0),
                    (None, None) => D::color_unset(),
                };
                let to_idx = if pt_to_vec2d(contour_line.line.a - contour_intersection).length_squared()
                    < pt_to_vec2d(contour_line.line.b - contour_intersection).length_squared()
                {
                    graph_arc.from_idx
                } else {
                    graph_arc.to_idx
                };
                if from_idx != to_idx
                    && from_idx < graph.nodes_count()
                    && to_idx < graph.nodes_count()
                {
                    graph.append_edge_default(from_idx, to_idx);
                    mark_processed(diagram, edge_id);
                }
            }
        } else if is_finite {
            let v0_id = v0_id.unwrap();
            let v1_id = v1_id.unwrap();
            let v0_color = diagram.vertex_color(v0_id);
            let v1_color = diagram.vertex_color(v1_id);
            let v0_idx = v0_color;
            let v1_idx = v1_color;

            // MultiMaterialSegmentation.cpp:1763-1764 — both on contour, or a merged
            // duplicate vertex (same color): skip.
            if graph.is_edge_connecting_two_contour_vertices(&*diagram, edge_id)
                || v0_color == v1_color
            {
                continue;
            }

            // MultiMaterialSegmentation.cpp:1766-1770.
            let (v0x, v0y) = (diagram.vertex_x(v0_id), diagram.vertex_y(v0_id));
            let (v1x, v1y) = (diagram.vertex_x(v1_id), diagram.vertex_y(v1_id));
            let edge_line =
                clip_finite_voronoi_edge(PointF::new(v0x, v0y), PointF::new(v1x, v1y), &bbox_clip);
            let contour_line = lines_colored[cell_src].line;
            let colored_line = lines_colored[cell_src];
            let contour_line_prev = prev_contour_line(lines_colored, color_poly, graph, cell_src);
            let contour_line_next = next_contour_line(lines_colored, color_poly, graph, cell_src);
            let poly_idx = colored_line.poly_idx as usize;
            let nodes_count = graph.nodes_count();

            if v0_idx >= nodes_count || v1_idx >= nodes_count {
                // MultiMaterialSegmentation.cpp:1772-1794 — one endpoint is an interior
                // (non-contour) vertex; add an edge where the ray meets a contour line.
                if v0_idx < nodes_count && !graph.is_vertex_on_contour(v0_color) {
                    append_edge_if_intersects_with_contour(
                        graph,
                        diagram,
                        lines_colored,
                        &edge_line,
                        &contour_line,
                        edge_id,
                        cell_src,
                        twin_cell_src,
                        v0_idx,
                    );
                }
                if v1_idx < nodes_count && !graph.is_vertex_on_contour(v1_color) {
                    append_edge_if_intersects_with_contour(
                        graph,
                        diagram,
                        lines_colored,
                        &edge_line,
                        &contour_line,
                        edge_id,
                        cell_src,
                        twin_cell_src,
                        v1_idx,
                    );
                }
            } else if graph.is_edge_attach_to_contour(&*diagram, edge_id) {
                // MultiMaterialSegmentation.cpp:1795-1831.
                mark_processed(diagram, edge_id);
                if graph.is_edge_connecting_two_contour_vertices(&*diagram, edge_id) {
                    continue;
                }
                let from_idx = v0_idx;
                let to_idx = v1_idx;
                if graph.is_vertex_on_contour(v0_color) {
                    if is_point_closer_to_beginning_of_line(&contour_line, &edge_line.a) {
                        if (!has_same_color(&contour_line_prev, &colored_line)
                            || force_edge_adding[poly_idx])
                            && points_inside(&contour_line_prev.line, &contour_line, &edge_line.b)
                        {
                            graph.append_edge_default(from_idx, to_idx);
                            force_edge_adding[poly_idx] = false;
                        }
                    } else if (!has_same_color(&contour_line_next, &colored_line)
                        || force_edge_adding[poly_idx])
                        && points_inside(&contour_line, &contour_line_next.line, &edge_line.b)
                    {
                        graph.append_edge_default(from_idx, to_idx);
                        force_edge_adding[poly_idx] = false;
                    }
                } else {
                    // is_vertex_on_contour(vertex1)
                    debug_assert!(graph.is_vertex_on_contour(v1_color));
                    if is_point_closer_to_beginning_of_line(&contour_line, &edge_line.b) {
                        if (!has_same_color(&contour_line_prev, &colored_line)
                            || force_edge_adding[poly_idx])
                            && points_inside(&contour_line_prev.line, &contour_line, &edge_line.a)
                        {
                            graph.append_edge_default(from_idx, to_idx);
                            force_edge_adding[poly_idx] = false;
                        }
                    } else if (!has_same_color(&contour_line_next, &colored_line)
                        || force_edge_adding[poly_idx])
                        && points_inside(&contour_line, &contour_line_next.line, &edge_line.a)
                    {
                        graph.append_edge_default(from_idx, to_idx);
                        force_edge_adding[poly_idx] = false;
                    }
                }
            } else {
                // MultiMaterialSegmentation.cpp:1832-1863 — both endpoints interior; split
                // the contour line at the intersection and connect the visible side(s).
                let mut intersection = Point::default();
                if line_intersection_with_epsilon(&contour_line, &edge_line, &mut intersection) {
                    mark_processed(diagram, edge_id);
                    let real_v0 = vec2d_to_pt(graph.nodes[v0_idx].point);
                    let real_v1 = vec2d_to_pt(graph.nodes[v1_idx].point);

                    if is_point_closer_to_beginning_of_line(&contour_line, &intersection) {
                        let first_part = Line::new(intersection, real_v0);
                        let second_part = Line::new(intersection, real_v1);
                        if !has_same_color(&contour_line_prev, &colored_line) {
                            let arc_from = graph.get_border_arc(cell_src).from_idx;
                            if points_inside(&contour_line_prev.line, &contour_line, &first_part.b) {
                                graph.append_edge_default(v0_idx, arc_from);
                            }
                            if points_inside(&contour_line_prev.line, &contour_line, &second_part.b) {
                                graph.append_edge_default(v1_idx, arc_from);
                            }
                        }
                    } else {
                        let int_point_idx = graph.get_border_arc(cell_src).to_idx;
                        // int_point (truncated) is computed in C++ but only the index feeds
                        // append_edge; the `first_part`/`second_part` endpoints tested below
                        // are real_v0/real_v1.
                        let int_point = vec2d_to_pt(graph.nodes[int_point_idx].point);
                        let first_part = Line::new(int_point, real_v0);
                        let second_part = Line::new(int_point, real_v1);
                        if !has_same_color(&contour_line_next, &colored_line) {
                            if points_inside(&contour_line, &contour_line_next.line, &first_part.b) {
                                graph.append_edge_default(v0_idx, int_point_idx);
                            }
                            if points_inside(&contour_line, &contour_line_next.line, &second_part.b) {
                                graph.append_edge_default(v1_idx, int_point_idx);
                            }
                        }
                    }
                }
            }
        }
    }

    // MultiMaterialSegmentation.cpp:1868-1881 — second pass: all remaining finite interior
    // edges, then mark every edge processed.
    for edge_id in 0..num_edges {
        let cell_src = edge_cell_source_index(diagram, edge_id);
        let twin_cell_src = edge_cell_source_index(diagram, diagram.edge_twin(edge_id));
        let processed = diagram.edge_color(edge_id) != 0;
        if cell_src > twin_cell_src || processed {
            continue;
        }

        let v0_id = diagram.edge_vertex0(edge_id);
        let v1_id = diagram.edge_vertex1(edge_id);
        let is_finite = v0_id.is_some() && v1_id.is_some();
        if is_finite {
            let v0_color = diagram.vertex_color(v0_id.unwrap());
            let v1_color = diagram.vertex_color(v1_id.unwrap());
            if v0_color < graph.nodes_count() && v1_color < graph.nodes_count() {
                // Skip edges between two merged-to-same vertices.
                if v0_color == v1_color {
                    continue;
                }
                graph.append_edge_default(v0_color, v1_color);
            }
        }
        mark_processed(diagram, edge_id);
    }
}

// Extents of a set of polygons (mirrors `get_extents(const Polygons &)` over the contour
// points), used to seed build_graph's Voronoi-vertex bounding box.
fn polygons_extents(polygons: &[Polygon]) -> BoundingBox {
    let mut bbox = BoundingBox::empty();
    for polygon in polygons {
        for pt in &polygon.points {
            bbox.merge_point(*pt);
        }
    }
    bbox
}

// MultiMaterialSegmentation.cpp:1887
fn get_all_segments(color_poly: &[Vec<ColoredLine>]) -> Vec<Vec<(usize, usize)>> {
    let mut all_segments: Vec<Vec<(usize, usize)>> = vec![Vec::new(); color_poly.len()];
    for poly_idx in 0..color_poly.len() {
        let c_polygon = &color_poly[poly_idx];
        all_segments[poly_idx] = get_segments(c_polygon);
    }
    all_segments
}

// MultiMaterialSegmentation.cpp:1897
fn compute_edge_length(graph: &MmuGraph, start_idx: usize, start_arc_idx: usize) -> f64 {
    debug_assert!(start_arc_idx < graph.arcs.len());
    let mut used_arcs: Vec<bool> = vec![false; graph.arcs.len()];

    // MultiMaterialSegmentation.cpp:1902-1905
    used_arcs[start_arc_idx] = true;
    let mut arc_idx = start_arc_idx;
    let mut idx = start_idx;
    let mut line_total_length =
        (graph.nodes[graph.arcs[arc_idx].to_idx].point - graph.nodes[idx].point).length();

    // MultiMaterialSegmentation.cpp:1906-1932
    while graph.nodes[graph.arcs[arc_idx].to_idx].arc_idxs.len() == 2 {
        let mut found = false;
        let arc_to_idx = graph.arcs[arc_idx].to_idx;
        let neighbour_arcs = graph.nodes[arc_to_idx].arc_idxs.clone();
        for &arc_n_idx in &neighbour_arcs {
            let arc_n = graph.arcs[arc_n_idx];
            if arc_n.r#type == ArcType::NonBorder && !used_arcs[arc_n_idx] && arc_n.to_idx != idx {
                let first_line = LineF::new(graph.nodes[idx].point, graph.nodes[arc_to_idx].point);
                let second_line = LineF::new(graph.nodes[arc_to_idx].point, graph.nodes[arc_n.to_idx].point);

                let first_line_vec = first_line.a - first_line.b;
                let second_line_vec = second_line.b - second_line.a;
                let first_line_vec_n = first_line_vec.normalize();
                let second_line_vec_n = second_line_vec.normalize();
                let mut angle = first_line_vec_n
                    .dot(&second_line_vec_n)
                    .clamp(-1.0, 1.0)
                    .acos();
                if cross2f(first_line_vec_n, second_line_vec_n) < 0.0 {
                    angle = 2.0 * PI - angle;
                }

                if (angle - PI).abs() >= (PI / 12.0) {
                    continue;
                }

                idx = arc_to_idx;
                arc_idx = arc_n_idx;

                line_total_length +=
                    (graph.nodes[graph.arcs[arc_idx].to_idx].point - graph.nodes[idx].point).length();
                used_arcs[arc_n_idx] = true;
                found = true;
                break;
            }
        }
        if !found {
            break;
        }
    }

    line_total_length
}

// MultiMaterialSegmentation.cpp:1937
pub fn remove_multiple_edges_in_vertices(graph: &mut MmuGraph, color_poly: &[Vec<ColoredLine>]) {
    let colored_segments = get_all_segments(color_poly);
    // MultiMaterialSegmentation.cpp:1940-1965
    for poly_idx in 0..colored_segments.len() {
        let colored_segment_p = colored_segments[poly_idx].clone();
        for colored_segment in &colored_segment_p {
            let first_idx = graph.get_global_index(poly_idx, colored_segment.0);
            let _second_idx =
                graph.get_global_index(poly_idx, (colored_segment.1 + 1) % graph.polygon_sizes[poly_idx]);
            // Linef seg_line(nodes[first_idx].point, nodes[second_idx].point); (unused beyond this point)

            if graph.nodes[first_idx].arc_idxs.len() >= 3 {
                // arc_to_check: (arc_to_idx, total_len)
                let mut arc_to_check: Vec<(usize, f64)> = Vec::new();
                let first_arc_idxs = graph.nodes[first_idx].arc_idxs.clone();
                for &arc_idx in &first_arc_idxs {
                    let n_arc = graph.arcs[arc_idx];
                    if n_arc.r#type == ArcType::NonBorder {
                        let total_len = compute_edge_length(graph, first_idx, arc_idx);
                        arc_to_check.push((n_arc.to_idx, total_len));
                    }
                }
                arc_to_check.sort_by(|l, r| {
                    r.1.partial_cmp(&l.1).unwrap_or(std::cmp::Ordering::Equal)
                });

                while arc_to_check.len() > 1 {
                    graph.remove_edge(first_idx, arc_to_check.last().unwrap().0);
                    arc_to_check.pop();
                }
            }
        }
    }
}

// MultiMaterialSegmentation.cpp:2083-2099 (MM_SEGMENTATION_DEBUG_REGIONS)
// static void export_regions_to_svg(const std::string &path, const std::vector<ExPolygons> &regions, const ExPolygons &lslices)
#[allow(dead_code)]
fn export_regions_to_svg(path: &str, regions: &[ExPolygons], lslices: &ExPolygons) {
    let colors: Vec<&str> = vec!["blue", "cyan", "red", "orange", "magenta", "pink", "purple", "yellow"];
    let stroke_width: f64 = 0.05 / crate::libslic3r::scaling_factor();
    let mut bbox: BoundingBox = crate::ex_polygon::get_extents(lslices);
    bbox.expand((1.0 / crate::libslic3r::scaling_factor()) as Coord);
    let mut svg = crate::svg::SVG::new_bbox_default(path, &bbox);

    svg.draw_outline_expolygons(lslices, "green", "lime", stroke_width);
    for (extrude_idx, by_extruder) in regions.iter().enumerate() {
        if extrude_idx < colors.len() {
            svg.draw_expolygons(by_extruder, colors[extrude_idx], 1.0);
        } else {
            svg.draw_expolygons(by_extruder, "black", 1.0);
        }
    }
}

// MultiMaterialSegmentation.cpp:2103-2116 (MM_SEGMENTATION_DEBUG_INPUT)
// void export_processed_input_expolygons_to_svg(const std::string &path, const LayerRegionPtrs &regions, const ExPolygons &processed_input_expolygons)
#[allow(dead_code)]
fn export_processed_input_expolygons_to_svg(path: &str, regions: &[crate::layer::LayerRegion], processed_input_expolygons: &ExPolygons) {
    let stroke_width: f64 = 0.05 / crate::libslic3r::scaling_factor();
    let mut bbox: BoundingBox = crate::layer::get_extents_layer_regions(regions);
    bbox.merge(&crate::ex_polygon::get_extents(processed_input_expolygons));
    bbox.expand((1.0 / crate::libslic3r::scaling_factor()) as Coord);
    let mut svg = crate::svg::SVG::new_bbox_default(path, &bbox);

    for region in regions {
        for surface in &region.slices.surfaces {
            svg.draw_outline_surface(surface, "blue", "cyan", stroke_width);
        }
    }

    svg.draw_outline_expolygons(processed_input_expolygons, "red", "pink", stroke_width);
}

// MultiMaterialSegmentation.cpp:2120-2134 (MM_SEGMENTATION_DEBUG_PAINTED_LINES)
// static void export_painted_lines_to_svg(const std::string &path, const std::vector<std::vector<PaintedLine>> &all_painted_lines, const ExPolygons &lslices)
#[allow(dead_code)]
fn export_painted_lines_to_svg(path: &str, all_painted_lines: &[Vec<PaintedLine>], lslices: &ExPolygons) {
    let colors: Vec<&str> = vec!["blue", "cyan", "red", "orange", "magenta", "pink", "purple", "yellow"];
    let stroke_width: f64 = 0.05 / crate::libslic3r::scaling_factor();
    let mut bbox: BoundingBox = crate::ex_polygon::get_extents(lslices);
    bbox.expand((1.0 / crate::libslic3r::scaling_factor()) as Coord);
    let mut svg = crate::svg::SVG::new_bbox_default(path, &bbox);

    for line in &crate::geometry::to_lines(lslices) {
        svg.draw_line(line, "green", stroke_width);
    }

    for painted_lines in all_painted_lines {
        for painted_line in painted_lines {
            svg.draw_line(
                &painted_line.projected_line,
                if painted_line.color < colors.len() as i32 { colors[painted_line.color as usize] } else { "black" },
                stroke_width,
            );
        }
    }
}

// MultiMaterialSegmentation.cpp:2138-2149 (MM_SEGMENTATION_DEBUG_COLORIZED_POLYGONS)
// static void export_colorized_polygons_to_svg(const std::string &path, const std::vector<ColoredLines> &colorized_polygons, const ExPolygons &lslices)
#[allow(dead_code)]
fn export_colorized_polygons_to_svg(path: &str, colorized_polygons: &[ColoredLines], lslices: &ExPolygons) {
    let colors: Vec<&str> = vec!["blue", "cyan", "red", "orange", "magenta", "pink", "purple", "green", "yellow"];
    let stroke_width: f64 = 0.05 / crate::libslic3r::scaling_factor();
    let mut bbox: BoundingBox = crate::ex_polygon::get_extents(lslices);
    bbox.expand((1.0 / crate::libslic3r::scaling_factor()) as Coord);
    let mut svg = crate::svg::SVG::new_bbox_default(path, &bbox);

    for colorized_polygon in colorized_polygons {
        for colorized_line in colorized_polygon {
            svg.draw_line(
                &colorized_line.line,
                if colorized_line.color < colors.len() as i32 { colors[colorized_line.color as usize] } else { "black" },
                stroke_width,
            );
        }
    }
}

// Check if all ColoredLine representing a single layer uses the same color.
// MultiMaterialSegmentation.cpp:2082
pub fn has_layer_only_one_color(colored_polygons: &[ColoredLines]) -> bool {
    debug_assert!(!colored_polygons.is_empty());
    debug_assert!(!colored_polygons.first().unwrap().is_empty());
    let first_line_color = colored_polygons.first().unwrap().first().unwrap().color;
    for colored_polygon in colored_polygons {
        for colored_line in colored_polygon {
            if first_line_color != colored_line.color {
                return false;
            }
        }
    }
    true
}

// ---------------------------------------------------------------------------
// Segmented-layer post-processing (MultiMaterialSegmentation.cpp:1284, 1968)
// ---------------------------------------------------------------------------

// MultiMaterialSegmentation.cpp:1284
// `cut_width` / `interlocking_depth` are *scaled* floats (the C++ caller passes
// `scale_(...)` values). The tbb::parallel_for runs serially and the
// `throw_on_cancel_callback` parameter is omitted, per crate convention. The crate
// clipper offsets take mm, hence the `/ SCALING_FACTOR` at the offset call site.
#[allow(dead_code)]
fn cut_segmented_layers(
    input_expolygons: &[ExPolygons],
    segmented_regions: &mut [Vec<ExPolygons>],
    cut_width: f32,
    interlocking_depth: f32,
) {
    // MultiMaterialSegmentation.cpp:1291 (computed but never read in the C++ loop;
    // kept for parity)
    let _interlocking_cut_width: f32 = if interlocking_depth > 0.0 {
        (cut_width - interlocking_depth).max(0.0)
    } else {
        0.0
    };
    // MultiMaterialSegmentation.cpp:1292-1306
    for layer_idx in 0..segmented_regions.len() {
        // MultiMaterialSegmentation.cpp:1296-1297
        let region_cut_width: f32 = if layer_idx % 2 == 0 && interlocking_depth != 0.0 {
            interlocking_depth
        } else {
            cut_width
        };
        let num_extruders_plus_one = segmented_regions[layer_idx].len();
        if region_cut_width > 0.0 {
            // MultiMaterialSegmentation.cpp:1299-1304
            // Indexed by extruder_id
            let mut segmented_regions_cuts: Vec<ExPolygons> =
                vec![Vec::new(); num_extruders_plus_one];
            for extruder_idx in 0..num_extruders_plus_one {
                let ex_polygons = &segmented_regions[layer_idx][extruder_idx];
                if !ex_polygons.is_empty() {
                    // diff_ex(ex_polygons, offset_ex(input_expolygons[layer_idx], -region_cut_width))
                    // R765 (MMSEG_CLIB): native runs ClipperLib @1e5; the geo
                    // route re-grids every boundary at 1um (the Majora content
                    // noise class). Same mm deltas, exact backend.
                    segmented_regions_cuts[extruder_idx] = if crate::faithful_gate("MMSEG_CLIB") {
                        crate::clipper_utils::difference_clib(
                            ex_polygons,
                            &crate::clipper_utils::offset_expolygons_clib(
                                &input_expolygons[layer_idx],
                                -(region_cut_width as f64) * crate::libslic3r::scaling_factor(),
                                OffsetJoinType::Miter,
                            ),
                        )
                    } else {
                        difference(
                            ex_polygons,
                            &offset_expolygons(
                                &input_expolygons[layer_idx],
                                -(region_cut_width as f64) * crate::libslic3r::scaling_factor(),
                                OffsetJoinType::Miter,
                            ),
                        )
                    };
                }
            }
            segmented_regions[layer_idx] = segmented_regions_cuts;
        }
    }
}

// ---------------------------------------------------------------------------
// Top / bottom painted-surface propagation (R768).
// MultiMaterialSegmentation.cpp:1313-1615.
// ---------------------------------------------------------------------------

/// Per-print-region config snapshot for `layer_color_stat`
/// (MultiMaterialSegmentation.cpp:1489-1519). One entry per printing region —
/// every layer carries LayerRegions for ALL printing regions at this stage, so
/// the per-layer walk reduces to a walk over the region configs (only
/// `layer.height` varies per layer).
pub struct TopBottomRegionCfg {
    /// 1-based wall filament (C++ `wall_filament`).
    pub wall_filament: usize,
    pub outer_wall_line_width: f64,
    pub top_color_penetration_layers: i32,
    pub bottom_color_penetration_layers: i32,
    /// C++ `gap_infill_speed.get_at(...)` — gap fill enabled iff > 0.
    pub gap_fill_speed: f64,
}

/// Caller-prepared inputs for [`mmu_segmentation_top_and_bottom_layers_tier1`]
/// (no `PrintObject` in Tier-1).
pub struct TopBottomCtx<'a> {
    /// One `(state, strict sub-mesh)` per `EnforcerBlockerType` state
    /// 0..=num_extruders (state 0 = unpainted), from
    /// `TriangleSelector::get_facets_strict` over the PLACED mesh
    /// (MMS.cpp:1356). Empty sub-meshes are omitted.
    pub strict_submeshes: &'a [(u8, indexed_triangle_set)],
    /// `zs_from_layers` — float(layer->slice_z), mm.
    pub zs: Vec<f32>,
    /// Per-layer `layer.height`, mm.
    pub layer_heights: &'a [f64],
    pub region_configs: &'a [TopBottomRegionCfg],
    /// Object config `line_width` (C++ `default_line_width`).
    pub default_line_width: f64,
    /// Scalar `nozzle_diameter` (single-nozzle Tier-1 stands in for `get_at`).
    pub nozzle_diameter: f64,
    /// C++ `volume_trafo = object_trafo * mv->get_matrix()`, row-major 4x4 —
    /// the FRAME_UNIFY derivation (see `slice_mesh_its`): XY = scaled-grid
    /// quantization residue, Z = volume bbox center.
    pub trafo16: [f64; 16],
    /// Volume offset subtracted from the placed verts before the trafo
    /// (= the OBJECT mesh bbox center, f32-summed like C++'s volume centering).
    pub voff: (f64, f64, f64),
}

// MultiMaterialSegmentation.cpp:1441-1520 — LayerColorStat.
#[derive(Default, Clone, Copy)]
struct LayerColorStat {
    num_regions: i32,
    // Scaled f32, like the C++ (`scaled<float>` applied after the loop).
    extrusion_width: f32,
    small_region_threshold: f32,
    top_color_penetration_layers: i32,
    bottom_color_penetration_layers: i32,
    extrusion_spacing: f32,
}

// `scaled<float>(v)` — f32 division by float(SCALING_FACTOR), no rounding
// (Point.hpp:529; matches triangle_mesh_slicer::scaled_f32).
fn tb_scaled_f32(v: f32) -> f32 {
    v / (crate::libslic3r::scaling_factor() as f32)
}

// Scaled-f32 delta -> the mm convention of the clib offset helpers (they
// multiply by 1e5 internally, so this round-trips to the C++ double(f32) delta
// up to f64 rounding).
fn tb_mm(scaled: f32) -> f64 {
    (scaled as f64) * crate::libslic3r::scaling_factor()
}

// C++ `union_ex(const ExPolygons &)` via the vendored ClipperLib: flatten to
// loops (holes keep their stored CW orientation) + NonZero union.
fn tb_union_ex(ex: &[ExPolygon]) -> ExPolygons {
    if ex.is_empty() {
        return ExPolygons::new();
    }
    crate::clipper_utils::union_ex_clib(&crate::geometry::to_polygons(ex), 1)
}

// C++ `opening_ex(ex, delta)` = offset2_ex(ex, -delta, +delta) with the default
// jtMiter / miterLimit 3 (ClipperUtils.hpp:428).
fn tb_opening_ex(ex: &[ExPolygon], delta_scaled: f32) -> ExPolygons {
    crate::clipper_utils::offset2_ex_clib(
        ex,
        -tb_mm(delta_scaled),
        tb_mm(delta_scaled),
        OffsetJoinType::Miter,
    )
}

// MultiMaterialSegmentation.cpp:1311-1317
// static bool is_volume_sinking(const indexed_triangle_set &its, const Transform3d &trafo)
//
// `trafo_f * vertex` is Eigen's `Transform<float, 3, Affine> * Vector3f`: the translation, plus the
// product of the linear part and the vertex, whose row is summed as `a0*b0 + (a1*b1 + a2*b2)` (the
// unrolled reduction of three coefficients) in float.
pub(crate) fn is_volume_sinking(its: &indexed_triangle_set, trafo: &crate::geometry::geometry::Transform3d) -> bool {
    let trafo_f: [f32; 4] = [trafo[(2, 0)] as f32, trafo[(2, 1)] as f32, trafo[(2, 2)] as f32, trafo[(2, 3)] as f32];
    for vertex in &its.vertices {
        let z: f32 = trafo_f[3] + (trafo_f[0] * vertex.x + (trafo_f[1] * vertex.y + trafo_f[2] * vertex.z));
        if z < crate::model::SINKING_Z_THRESHOLD {
            return true;
        }
    }
    false
}

// MultiMaterialSegmentation.cpp:1321-1326
// struct EffectiveColorPenetrationLayers
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EffectiveColorPenetrationLayers {
    pub top: i32,
    pub bottom: i32,
    pub band_size: i32,
}

// MultiMaterialSegmentation.cpp:1328-1353
// static EffectiveColorPenetrationLayers effective_color_penetration_layers(const PrintObject &object, const PrintRegionConfig &config)
//
// `object.print()` is the `print` argument.
pub fn effective_color_penetration_layers(
    print: &crate::print::faithful::Print,
    object: &crate::print::faithful::PrintObject,
    config: &crate::print::faithful::PrintRegionConfig,
    filament_override: u32,
) -> EffectiveColorPenetrationLayers {
    use crate::config::ConfigOptionResolver;
    use crate::print_config::config_def::{
        layer_grid_nozzle_diameter, multi_nozzle_bottom_color_penetration_layers, multi_nozzle_diameter_mode_enabled,
        multi_nozzle_top_color_penetration_layers, throw_configuration_error,
    };
    let cfg_int = |key: &str| -> i32 { config.option(key).and_then(|o| o.get_int().ok()).unwrap_or(0) };
    let mut out = EffectiveColorPenetrationLayers {
        top: cfg_int("top_color_penetration_layers"),
        bottom: cfg_int("bottom_color_penetration_layers"),
        band_size: 1,
    };
    if !multi_nozzle_diameter_mode_enabled(print.full_print_config()) {
        return out;
    }

    let wall_filament = if filament_override > 0 { filament_override } else { cfg_int("wall_filament") as u32 };
    let nozzle_diameter: f64 = crate::print::faithful::nozzle_diameter_for_filament(print.config(), wall_filament) as f64;
    // MultiMaterialSegmentation.cpp 1343-1344 (7aff212): the lookups take `object.print()->full_print_config()`.
    out.top = throw_configuration_error(multi_nozzle_top_color_penetration_layers(print.full_print_config(), nozzle_diameter, out.top));
    out.bottom = throw_configuration_error(multi_nozzle_bottom_color_penetration_layers(print.full_print_config(), nozzle_diameter, out.bottom));
    // A plate sliced for a single diameter is already on that nozzle's band height, one layer per extrusion.
    out.band_size = if print.single_diameter_layering_nozzle() > EPSILON {
        1
    } else {
        crate::adaptive_layer_merge::adaptive_layer_band_size(
            nozzle_diameter,
            layer_grid_nozzle_diameter(print.full_print_config()),
            object.slicing_parameters().layer_height,
        ) as i32
    };
    let band_size = out.band_size;
    let scale_layers = |layers: i32| -> i32 { if layers > 0 { 1 + (layers - 1) * band_size } else { 0 } };
    out.top = scale_layers(out.top);
    out.bottom = scale_layers(out.bottom);
    out
}

// MultiMaterialSegmentation.cpp:1310-1318 — is_volume_sinking. The C++ checks
// `(trafo_f * vertex).z() < SINKING_Z_THRESHOLD` on the volume-local verts; our
// verts are PLACED, so local = placed - voff (f32, as the Eigen shim does), and
// the translation-only trafo contributes tz = trafo16[11] to z.
fn tb_is_volume_sinking(its: &indexed_triangle_set, trafo16: &[f64; 16], voff: (f64, f64, f64)) -> bool {
    const SINKING_Z_THRESHOLD: f32 = -0.001; // Model.hpp:1839
    // Native: (trafo.cast<float>() * vertex).z() < threshold (MMS.cpp:1311-15).
    // General f32 z-row apply; the old translation-only trafo (m8=m9=0, m10=1)
    // reduces to (z - oz) + tz.
    let (ox, oy, oz) = (voff.0 as f32, voff.1 as f32, voff.2 as f32);
    let (m8, m9, m10, m11) = (
        trafo16[8] as f32,
        trafo16[9] as f32,
        trafo16[10] as f32,
        trafo16[11] as f32,
    );
    its.vertices
        .iter()
        .any(|v| m8 * (v.x - ox) + m9 * (v.y - oy) + m10 * (v.z - oz) + m11 < SINKING_Z_THRESHOLD)
}

/// Faithful Tier-1 port of `mmu_segmentation_top_and_bottom_layers`
/// (MultiMaterialSegmentation.cpp:1321-1615): project upwards-pointing painted
/// triangles over top surfaces and downwards-pointing ones over bottom
/// surfaces, then propagate them `top/bottom_color_penetration_layers` deep
/// with a per-layer shrinking offset. Returns `[extruder 0..=num_extruders][layer]`
/// (0 = "don't know"), the shape `merge_segmented_layers` consumes.
///
/// Clipper ops run on the vendored ClipperLib (the MMSEG_CLIB backend — this
/// chain is new code, so there is no geo fallback arm). The tbb::parallel_for
/// loops run sequentially; the granularity-group `layer_idx_offset` split into
/// `[0, num_layers)` / `[num_layers, 2*num_layers)` halves is reproduced
/// deterministically from `layer_idx / granularity` (both halves are unioned in
/// the merge step, so TBB's actual range partitioning cannot alter the result).
pub fn mmu_segmentation_top_and_bottom_layers_tier1(
    input_expolygons: &[ExPolygons],
    ctx: &TopBottomCtx,
    num_extruders: usize,
) -> Vec<Vec<ExPolygons>> {
    // BBS: the C++ `num_extruders` inside this function is filament count + 1
    // (MMS.cpp:1326).
    let ne1 = num_extruders + 1;
    let num_layers = input_expolygons.len();
    debug_assert!(ctx.zs.len() == num_layers && ctx.layer_heights.len() == num_layers);

    // MMS.cpp:1330-1339
    let mut max_top_layers: i32 = 0;
    let mut max_bottom_layers: i32 = 0;
    let mut granularity: i32 = 1;
    for cfg in ctx.region_configs {
        max_top_layers = max_top_layers.max(cfg.top_color_penetration_layers);
        max_bottom_layers = max_bottom_layers.max(cfg.bottom_color_penetration_layers);
        granularity = granularity.max(
            cfg.top_color_penetration_layers.max(cfg.bottom_color_penetration_layers) - 1,
        );
    }

    // MMS.cpp:1341-1408 — project painted triangles over top/bottom surfaces.
    let mut top_raw: Vec<Vec<crate::geometry::Polygons>> = vec![Vec::new(); ne1];
    let mut bottom_raw: Vec<Vec<crate::geometry::Polygons>> = vec![Vec::new(); ne1];
    if max_top_layers > 0 || max_bottom_layers > 0 {
        for (state, painted) in ctx.strict_submeshes {
            let extruder_idx = *state as usize;
            if extruder_idx >= ne1 || painted.indices.is_empty() {
                continue;
            }
            // R940 probe MMSDUMP (diagnostic only): the painted submesh (get_facets_strict).
            if crate::probe_enabled("MMSDUMP") {
                let mut h: u64 = 1469598103934665603;
                let mut eat = |v: u32| {
                    for b in v.to_le_bytes() {
                        h ^= b as u64;
                        h = h.wrapping_mul(1099511628211);
                    }
                };
                for v in &painted.vertices {
                    eat(v.x.to_bits());
                    eat(v.y.to_bits());
                    eat(v.z.to_bits());
                }
                for t in &painted.indices {
                    eat(t[0] as u32);
                    eat(t[1] as u32);
                    eat(t[2] as u32);
                }
                eprintln!("MMSITS {} nv={} nt={} h={:016x}", extruder_idx, painted.vertices.len(), painted.indices.len(), h);
            }
            // transform_mesh_vertices_for_slicing(painted, volume_trafo) via the
            // Eigen shim (XY scaled, Z mm) — the FRAME_UNIFY vertex prep.
            let mut flat_in: Vec<f32> = Vec::with_capacity(painted.vertices.len() * 3);
            for p in &painted.vertices {
                flat_in.push(p.x);
                flat_in.push(p.y);
                flat_in.push(p.z);
            }
            let flat_out = crate::triangle_mesh_slicer::transform_verts_unified(
                &ctx.trafo16,
                crate::libslic3r::scaling_factor(),
                ctx.voff,
                &flat_in,
            );
            let verts: Vec<Vec3f> = flat_out
                .chunks_exact(3)
                .map(|c| Vec3f::new(c[0], c[1], c[2]))
                .collect();
            // R940 probe MMSDUMP (diagnostic only): the transformed vertices.
            if crate::probe_enabled("MMSDUMP") {
                let mut h: u64 = 1469598103934665603;
                for v in &flat_out {
                    for b in v.to_bits().to_le_bytes() {
                        h ^= b as u64;
                        h = h.wrapping_mul(1099511628211);
                    }
                }
                eprintln!(
                    "MMSVTX {} h={:016x} trafo={:?} voff={:?} v0={:?}",
                    extruder_idx, h, ctx.trafo16, ctx.voff, &flat_out[..3.min(flat_out.len())]
                );
            }

            let want_top = max_top_layers > 0;
            let want_bottom = max_bottom_layers > 0;
            let (mut top, mut bottom);
            if !ctx.zs.is_empty() && tb_is_volume_sinking(painted, &ctx.trafo16, ctx.voff) {
                // MMS.cpp:1366-1381 — sinking volume: prepend z=0, slice, then
                // drop the extra plane (bottom keeps a union with the zs[0] slice).
                let mut zs_sinking: Vec<f32> = vec![0.0];
                zs_sinking.extend_from_slice(&ctx.zs);
                let (t, b) = crate::triangle_mesh_slicer::slice_mesh_slabs(
                    painted, &zs_sinking, &verts, false, want_top, want_bottom,
                );
                top = t;
                bottom = b;
                if !top.is_empty() {
                    top.remove(0);
                }
                if bottom.len() > 1 {
                    let bottom_slice = crate::triangle_mesh_slicer::slice_mesh_at_z_transformed(
                        painted, &verts, ctx.zs[0],
                    );
                    bottom.remove(0);
                    let mut merged = std::mem::take(&mut bottom[0]);
                    merged.extend(bottom_slice);
                    bottom[0] = crate::clipper_utils::union_flat_clib(&merged);
                }
            } else {
                let (t, b) = crate::triangle_mesh_slicer::slice_mesh_slabs(
                    painted, &ctx.zs, &verts, false, want_top, want_bottom,
                );
                top = t;
                bottom = b;
            }
            // R940 probe MMSDUMP (diagnostic only): the slab output itself.
            if crate::probe_enabled("MMSDUMP") {
                for (l, ps) in top.iter().enumerate() {
                    mmsdump_polys("slt", l, extruder_idx, ps);
                }
                for (l, ps) in bottom.iter().enumerate() {
                    mmsdump_polys("slb", l, extruder_idx, ps);
                }
            }
            // MMS.cpp:1385-1403 — merge into the per-extruder raw stacks.
            let merge = |src: Vec<crate::geometry::Polygons>, dst: &mut Vec<crate::geometry::Polygons>| {
                if let Some(first) = src.iter().position(|p| !p.is_empty()) {
                    if dst.is_empty() {
                        *dst = src;
                    } else {
                        debug_assert!(src.len() == dst.len());
                        for (idx, s) in src.into_iter().enumerate() {
                            if idx >= first && !s.is_empty() {
                                if dst[idx].is_empty() {
                                    dst[idx] = s;
                                } else {
                                    dst[idx].extend(s);
                                }
                            }
                        }
                    }
                }
            };
            merge(top, &mut top_raw[extruder_idx]);
            merge(bottom, &mut bottom_raw[extruder_idx]);
        }
    }

    // MMS.cpp:1410-1420 — filter out polygons under 0.1mm^2 (unprintable,
    // caused dimples on outer perimeters, BBS #7104). remove_small keeps
    // |area| >= min_area (Polygon.cpp:600).
    let min_area = pin_min_area_0_1f();
    let mut filter_out_small_polygons = |raw_surfaces: &mut Vec<Vec<crate::geometry::Polygons>>| {
        for by_extruder in raw_surfaces.iter_mut() {
            for polys in by_extruder.iter_mut() {
                polys.retain(|p| p.area().abs() >= min_area);
            }
        }
    };
    filter_out_small_polygons(&mut top_raw);
    filter_out_small_polygons(&mut bottom_raw);

    // MMS.cpp:1446-1459 — an occluded upper surface is no longer an upper surface.
    for extruder_idx in 0..ne1 {
        for layer_idx in 0..num_layers {
            if !top_raw[extruder_idx].is_empty()
                && !top_raw[extruder_idx][layer_idx].is_empty()
                && layer_idx + 1 < num_layers
            {
                top_raw[extruder_idx][layer_idx] = crate::clipper_utils::difference_polygons_clib(
                    &top_raw[extruder_idx][layer_idx],
                    &input_expolygons[layer_idx + 1],
                );
            }
            if !bottom_raw[extruder_idx].is_empty()
                && !bottom_raw[extruder_idx][layer_idx].is_empty()
                && layer_idx > 0
            {
                bottom_raw[extruder_idx][layer_idx] =
                    crate::clipper_utils::difference_polygons_clib(
                        &bottom_raw[extruder_idx][layer_idx],
                        &input_expolygons[layer_idx - 1],
                    );
            }
        }
    }

    // R940 probe MMSDUMP (diagnostic only): the raw projections after the occlusion trim.
    if crate::probe_enabled("MMSDUMP") {
        for e in 0..ne1 {
            for (l, ps) in top_raw[e].iter().enumerate() {
                mmsdump_polys("rawt", l, e, ps);
            }
            for (l, ps) in bottom_raw[e].iter().enumerate() {
                mmsdump_polys("rawb", l, e, ps);
            }
        }
    }
    // R769 stage probe: raw projections after the occlusion trim.
    if crate::probe_enabled("TBPROBE2") {
        for e in 0..ne1 {
            for lid in 0..num_layers.min(4) {
                for (tag, raw) in [("top", &top_raw), ("bot", &bottom_raw)] {
                    if !raw[e].is_empty() && !raw[e][lid].is_empty() {
                        let a: f64 = raw[e][lid].iter().map(|p| p.area().abs()).sum();
                        eprintln!(
                            "TBPROBE2 raw{} e={} lid={} n={} area={:.0}",
                            tag,
                            e,
                            lid,
                            raw[e][lid].len(),
                            a
                        );
                    }
                }
            }
        }
    }

    // MMS.cpp:1461-1472 — double-length (granularity-group split) accumulators.
    let mut triangles_by_color_top: Vec<Vec<ExPolygons>> =
        vec![vec![ExPolygons::new(); num_layers * 2]; ne1];
    let mut triangles_by_color_bottom: Vec<Vec<ExPolygons>> =
        vec![vec![ExPolygons::new(); num_layers * 2]; ne1];
    let mut shell_triangles_by_color_top: Vec<Vec<ExPolygons>> =
        vec![vec![ExPolygons::new(); num_layers * 2]; ne1];
    let mut shell_triangles_by_color_bottom: Vec<Vec<ExPolygons>> =
        vec![vec![ExPolygons::new(); num_layers * 2]; ne1];

    // MMS.cpp:1489-1519 — layer_color_stat. All-f32 like the C++ floats.
    let layer_color_stat = |layer_idx: usize, color_idx: usize| -> LayerColorStat {
        let mut out = LayerColorStat::default();
        let layer_height = ctx.layer_heights[layer_idx];
        for cfg in ctx.region_configs {
            // color_idx == 0 means "don't know" aka the underlying extruder; as
            // this region may split existing regions, collect over all regions.
            if color_idx == 0 || cfg.wall_filament == color_idx {
                let nozzle_diameter = ctx.nozzle_diameter as f32;
                let cfg_width = cfg.outer_wall_line_width as f32;
                let default_line_width = ctx.default_line_width as f32;
                let outer_wall_line_width = if cfg_width == 0.0 {
                    if default_line_width == 0.0 { nozzle_diameter } else { default_line_width }
                } else {
                    cfg_width
                };
                out.extrusion_width = out.extrusion_width.max(outer_wall_line_width);
                out.top_color_penetration_layers =
                    out.top_color_penetration_layers.max(cfg.top_color_penetration_layers);
                out.bottom_color_penetration_layers = out
                    .bottom_color_penetration_layers
                    .max(cfg.bottom_color_penetration_layers);
                let spacing = crate::flow::Flow::rounded_rectangle_extrusion_spacing(
                    outer_wall_line_width as f64,
                    layer_height,
                )
                .unwrap_or(0.0) as f32;
                out.small_region_threshold = if cfg.gap_fill_speed > 0.0 {
                    // Gap fill enabled: a single line of 1/2 extrusion width.
                    0.5 * outer_wall_line_width
                } else {
                    // Gap fill disabled: two lines slightly overlapping.
                    outer_wall_line_width + 0.7 * spacing
                };
                out.small_region_threshold = tb_scaled_f32(out.small_region_threshold * 0.5);
                out.extrusion_spacing = spacing;
                out.num_regions += 1;
            }
        }
        out.extrusion_width = tb_scaled_f32(out.extrusion_width);
        out.extrusion_spacing = tb_scaled_f32(out.extrusion_spacing);
        out
    };

    // MMS.cpp:1521-1565 — propagate top/bottom projections down/up with a
    // shrinking offset, `granularity`-grouped into the two array halves.
    let granularity = granularity as usize;
    let tbprobe3 = crate::probe_enabled("TBPROBE3");
    for layer_idx in 0..num_layers {
        let group_idx = layer_idx / granularity;
        let layer_idx_offset = (group_idx & 1) * num_layers;
        for color_idx in 0..ne1 {
            let stat = layer_color_stat(layer_idx, color_idx);
            if tbprobe3 && layer_idx < 4 {
                eprintln!(
                    "TBPROBE3 lid={} c={} nreg={} w={:.3} srt={:.3} sp={:.3} top={} bot={}",
                    layer_idx,
                    color_idx,
                    stat.num_regions,
                    stat.extrusion_width,
                    stat.small_region_threshold,
                    stat.extrusion_spacing,
                    stat.top_color_penetration_layers,
                    stat.bottom_color_penetration_layers
                );
            }
            if !top_raw[color_idx].is_empty() && !top_raw[color_idx][layer_idx].is_empty() {
                // union_ex(Polygons) — NonZero union of the raw loops (MMS.cpp:1526).
                let top_ex =
                    crate::clipper_utils::union_ex_clib(&top_raw[color_idx][layer_idx], 1);
                if !top_ex.is_empty() {
                    // Clean up thin projections; they are not printable anyway.
                    let top_ex = tb_opening_ex(&top_ex, stat.small_region_threshold);
                    if !top_ex.is_empty() {
                        triangles_by_color_top[color_idx][layer_idx + layer_idx_offset]
                            .extend(top_ex.iter().cloned());
                        let mut offset: f32 = 0.0;
                        let mut layer_slices_trimmed = input_expolygons[layer_idx].clone();
                        let lower =
                            (layer_idx as i64 - stat.top_color_penetration_layers as i64).max(0);
                        let mut last_idx = layer_idx as i64 - 1;
                        while last_idx > lower {
                            // BBS: offset by spacing+width to avoid overlap of wall lines.
                            offset -= stat.extrusion_spacing + stat.extrusion_width;
                            layer_slices_trimmed = crate::clipper_utils::intersection_clib(
                                &layer_slices_trimmed,
                                &input_expolygons[last_idx as usize],
                            );
                            let last = tb_opening_ex(
                                &crate::clipper_utils::intersection_clib(
                                    &top_ex,
                                    &crate::clipper_utils::offset_expolygons_clib(
                                        &layer_slices_trimmed,
                                        tb_mm(offset),
                                        OffsetJoinType::Miter,
                                    ),
                                ),
                                stat.small_region_threshold,
                            );
                            if last.is_empty() {
                                break;
                            }
                            shell_triangles_by_color_top[color_idx]
                                [last_idx as usize + layer_idx_offset]
                                .extend(last);
                            last_idx -= 1;
                        }
                    }
                }
            }
            if !bottom_raw[color_idx].is_empty() && !bottom_raw[color_idx][layer_idx].is_empty() {
                let bottom_ex =
                    crate::clipper_utils::union_ex_clib(&bottom_raw[color_idx][layer_idx], 1);
                if !bottom_ex.is_empty() {
                    let bottom_ex = tb_opening_ex(&bottom_ex, stat.small_region_threshold);
                    if !bottom_ex.is_empty() {
                        triangles_by_color_bottom[color_idx][layer_idx + layer_idx_offset]
                            .extend(bottom_ex.iter().cloned());
                        let mut offset: f32 = 0.0;
                        let mut layer_slices_trimmed = input_expolygons[layer_idx].clone();
                        let upper = (layer_idx + stat.bottom_color_penetration_layers.max(0) as usize)
                            .min(num_layers);
                        for last_idx in (layer_idx + 1)..upper {
                            offset -= stat.extrusion_spacing + stat.extrusion_width;
                            layer_slices_trimmed = crate::clipper_utils::intersection_clib(
                                &layer_slices_trimmed,
                                &input_expolygons[last_idx],
                            );
                            let shrunk = crate::clipper_utils::offset_expolygons_clib(
                                &layer_slices_trimmed,
                                tb_mm(offset),
                                OffsetJoinType::Miter,
                            );
                            let isect = crate::clipper_utils::intersection_clib(&bottom_ex, &shrunk);
                            let last = tb_opening_ex(&isect, stat.small_region_threshold);
                            if tbprobe3 && layer_idx == 0 && color_idx <= 1 {
                                let a = |ex: &ExPolygons| -> f64 { ex.iter().map(|e| e.area()).sum() };
                                eprintln!(
                                    "TBPROBE5 c={} last={} off={:.1} bex={:.0} trim={:.0} shrunk={:.0} isect={:.0} open={:.0}",
                                    color_idx, last_idx, offset,
                                    a(&bottom_ex), a(&layer_slices_trimmed), a(&shrunk), a(&isect), a(&last)
                                );
                            }
                            if last.is_empty() {
                                break;
                            }
                            shell_triangles_by_color_bottom[color_idx][last_idx + layer_idx_offset]
                                .extend(last);
                        }
                    }
                }
            }
        }
    }

    // R769 stage probe: direct projections vs propagated shells (halves summed).
    if crate::probe_enabled("TBPROBE2") {
        for c in 0..ne1 {
            for lid in 0..num_layers.min(4) {
                for (tag, arr) in [
                    ("dbot", &triangles_by_color_bottom),
                    ("dtop", &triangles_by_color_top),
                    ("sbot", &shell_triangles_by_color_bottom),
                    ("stop", &shell_triangles_by_color_top),
                ] {
                    let n = arr[c][lid].len() + arr[c][lid + num_layers].len();
                    if n > 0 {
                        let a: f64 = arr[c][lid]
                            .iter()
                            .chain(arr[c][lid + num_layers].iter())
                            .map(|e| e.area())
                            .sum();
                        eprintln!("TBPROBE2 {} c={} lid={} n={} area={:.0}", tag, c, lid, n, a);
                    }
                }
            }
        }
    }

    // R940 probe MMSDUMP (diagnostic only): the propagated projections and shells.
    if crate::probe_enabled("MMSDUMP") {
        for e in 0..ne1 {
            for l in 0..2 * num_layers {
                mmsdump_line("ctop", l, e, &triangles_by_color_top[e][l]);
                mmsdump_line("cbot", l, e, &triangles_by_color_bottom[e][l]);
                mmsdump_line("stop", l, e, &shell_triangles_by_color_top[e][l]);
                mmsdump_line("sbot", l, e, &shell_triangles_by_color_bottom[e][l]);
            }
        }
    }
    // MMS.cpp:1567-1613 — merge the two halves, the shells, and trim overlaps.
    let mut triangles_by_color_merged: Vec<Vec<ExPolygons>> =
        vec![vec![ExPolygons::new(); num_layers]; ne1];
    for layer_idx in 0..num_layers {
        let mut painted_exploys = ExPolygons::new();
        for color_idx in 0..ne1 {
            let mut own = std::mem::take(&mut triangles_by_color_merged[color_idx][layer_idx]);
            own.extend(std::mem::take(&mut triangles_by_color_bottom[color_idx][layer_idx]));
            own.extend(std::mem::take(
                &mut triangles_by_color_bottom[color_idx][layer_idx + num_layers],
            ));
            own.extend(std::mem::take(&mut triangles_by_color_top[color_idx][layer_idx]));
            own.extend(std::mem::take(
                &mut triangles_by_color_top[color_idx][layer_idx + num_layers],
            ));
            let own = tb_union_ex(&own);
            painted_exploys.extend(own.iter().cloned());
            triangles_by_color_merged[color_idx][layer_idx] = own;
        }

        let painted_exploys = tb_union_ex(&painted_exploys);

        // BBS: merge the top and bottom shell layers.
        for color_idx in 0..ne1 {
            let mut shell_top = std::mem::take(&mut shell_triangles_by_color_top[color_idx][layer_idx]);
            shell_top.extend(std::mem::take(
                &mut shell_triangles_by_color_top[color_idx][layer_idx + num_layers],
            ));
            let top_area =
                crate::clipper_utils::difference_clib(&tb_union_ex(&shell_top), &painted_exploys);
            let mut shell_bottom =
                std::mem::take(&mut shell_triangles_by_color_bottom[color_idx][layer_idx]);
            shell_bottom.extend(std::mem::take(
                &mut shell_triangles_by_color_bottom[color_idx][layer_idx + num_layers],
            ));
            let bottom_area = crate::clipper_utils::difference_clib(
                &tb_union_ex(&shell_bottom),
                &painted_exploys,
            );
            let own = &mut triangles_by_color_merged[color_idx][layer_idx];
            own.extend(top_area);
            own.extend(bottom_area);
            *own = tb_union_ex(own);
        }

        // Trim one region by the other if some of the regions overlap.
        let mut painted_regions = ExPolygons::new();
        for color_idx in 1..ne1 {
            triangles_by_color_merged[color_idx][layer_idx] = crate::clipper_utils::difference_clib(
                &triangles_by_color_merged[color_idx][layer_idx],
                &painted_regions,
            );
            painted_regions
                .extend(triangles_by_color_merged[color_idx][layer_idx].iter().cloned());
        }
        triangles_by_color_merged[0][layer_idx] = crate::clipper_utils::difference_clib(
            &triangles_by_color_merged[0][layer_idx],
            &painted_regions,
        );
    }

    // R769 census probe: per-(layer, color) island count + scaled² area of the
    // top/bottom output, low layers only (the bottom-penetration overshoot zone).
    if crate::probe_enabled("TBPROBE") {
        for layer_idx in 0..num_layers.min(6) {
            for (color_idx, per_layer) in triangles_by_color_merged.iter().enumerate() {
                let ex = &per_layer[layer_idx];
                if !ex.is_empty() {
                    let area: f64 = ex.iter().map(|e| e.area()).sum();
                    eprintln!(
                        "TBPROBE lid={} color={} n={} area={:.0}",
                        layer_idx,
                        color_idx,
                        ex.len(),
                        area
                    );
                }
            }
        }
    }

    triangles_by_color_merged
}

/// What `mmu_segmentation_top_and_bottom_layers` (MultiMaterialSegmentation.cpp:1356-1636) reads of its
/// `const PrintObject &print_object`, one method per C++ expression. The pieces that depend on how a
/// volume's transformation is represented (`object_trafo * mv->get_matrix()` fed to `is_volume_sinking`,
/// `slice_mesh_slabs` and `slice_mesh`) are methods of the object, so the body below is the C++ body.
pub trait MmuTopBottomPrintObject {
    /// MMS.cpp:1361 `print_object.print()->config().filament_colour.size() + 1`.
    fn num_extruders(&self) -> usize;
    /// MMS.cpp:1364 `multi_nozzle_diameter_mode_enabled(print_object.print()->full_print_config())`.
    fn multi_diameter_mode(&self) -> bool;
    /// MMS.cpp:1370 `print_object.num_printing_regions()`.
    fn num_printing_regions(&self) -> usize;
    /// MMS.cpp:1371 `print_object.printing_region(i).config()`.
    fn printing_region_config(&self, i: usize) -> &TopBottomRegionCfg;
    /// MMS.cpp:1372 `effective_color_penetration_layers(print_object, config, filament_override)` (MMS.cpp:1328-1353).
    fn effective_color_penetration_layers(&self, config: &TopBottomRegionCfg, filament_override: usize) -> EffectiveColorPenetrationLayers;
    /// The regions with surfaces of `layers[layer_idx]->regions()`: the config and the slices of each.
    fn layer_region_slices(&self, layer_idx: usize) -> Vec<(&TopBottomRegionCfg, ExPolygons)>;
    /// MMS.cpp:1413-1419 `print_object.limits_color_penetration(*mv)` and, for a part it holds for, `find_part_slices()`.
    fn part_limiting_color_penetration(&self, volume_idx: usize) -> Option<&[ExPolygons]>;
    /// MMS.cpp:1381 `zs_from_layers(layers)`.
    fn zs_from_layers(&self) -> Vec<f32>;
    /// MMS.cpp:1363 `layers.size()`.
    fn layers_size(&self) -> usize;
    /// `layers[layer_idx]->height`.
    fn layer_height(&self, layer_idx: usize) -> f64;
    /// `layers[layer_idx]->regions()`, as the configs of their print regions.
    fn layer_region_configs(&self, layer_idx: usize) -> Vec<&TopBottomRegionCfg>;
    /// MMS.cpp:1389-1390 the model parts of `print_object.model_object()->volumes`, counted.
    fn model_part_volumes(&self) -> usize;
    /// MMS.cpp:1393 `mv->mmu_segmentation_facets.get_facets_strict(*mv, EnforcerBlockerType(extruder_idx))`.
    fn get_facets_strict(&self, volume_idx: usize, extruder_idx: usize) -> indexed_triangle_set;
    /// MMS.cpp:1402 `is_volume_sinking(painted, volume_trafo)` (MMS.cpp:1311-1317).
    fn is_volume_sinking(&self, volume_idx: usize, painted: &indexed_triangle_set) -> bool;
    /// MMS.cpp:1405/1418 `slice_mesh_slabs(painted, zs, volume_trafo, want_top ? &top : nullptr,
    /// want_bottom ? &bottom : nullptr, nullptr, throw_on_cancel_callback)` (TriangleMeshSlicer.cpp:2096-).
    fn slice_mesh_slabs(
        &self,
        volume_idx: usize,
        painted: &indexed_triangle_set,
        zs: &[f32],
        want_top: bool,
        want_bottom: bool,
    ) -> (Vec<crate::geometry::Polygons>, Vec<crate::geometry::Polygons>);
    /// MMS.cpp:1411-1413 `slice_mesh(painted, z, MeshSlicingParams{ trafo = volume_trafo })`.
    fn slice_mesh(&self, volume_idx: usize, painted: &indexed_triangle_set, z: f32) -> crate::geometry::Polygons;
    /// MMS.cpp:1509 `nozzle_diameter_for_filament(print_config, config.wall_filament)`.
    fn nozzle_diameter_for_filament(&self, wall_filament: usize) -> f32;
    /// MMS.cpp:1500 `print_object.config().line_width`.
    fn default_line_width_opt(&self) -> f64;
    /// MMS.cpp:1501 `float(primary_nozzle_diameter(print_object.print()->full_print_config()))`.
    fn preset_nozzle_diameter(&self) -> f32;
    /// MMS.cpp:1563 `config.gap_infill_speed.get_at(print_object.print()->get_process_config_idx(config.wall_filament - 1))`.
    fn gap_infill_speed(&self, config: &TopBottomRegionCfg) -> f64;
}

// MultiMaterialSegmentation.cpp:1356-1636
// static inline std::vector<std::vector<ExPolygons>> mmu_segmentation_top_and_bottom_layers(const PrintObject &print_object,
//     const std::vector<ExPolygons> &input_expolygons, const std::function<void()> &throw_on_cancel_callback)
//
// Returns `[extruder 0..num_extruders)[layer]`. The two `tbb::parallel_for` loops run in order on one
// thread; the first one's `group_idx = range.begin() / granularity` is taken per layer as
// `layer_idx / granularity` (the two halves it selects are unioned in the merge loop, so the split does not
// change what is merged, only the order of the appended pieces, which the port takes in layer order).
// Clipper operations are those of the Tier-1 port (`_tier1`), which equals the pin's twin on Majora.
pub fn mmu_segmentation_top_and_bottom_layers(
    print_object: &dyn MmuTopBottomPrintObject,
    input_expolygons: &[ExPolygons],
    throw_on_cancel_callback: &dyn Fn(),
) -> Vec<Vec<ExPolygons>> {
    // BBS
    let num_extruders = print_object.num_extruders();
    let num_layers = input_expolygons.len();
    let layers_size = print_object.layers_size();
    let multi_diameter_mode = print_object.multi_diameter_mode();

    // Maximum number of top / bottom layers accounts for maximum overlap of one thread group into a neighbor thread group.
    let mut max_top_layers: i32 = 0;
    let mut max_bottom_layers: i32 = 0;
    let mut granularity: i32 = 1;
    for i in 0..print_object.num_printing_regions() {
        let config = print_object.printing_region_config(i);
        let penetration = print_object.effective_color_penetration_layers(config, 0);
        max_top_layers = max_top_layers.max(penetration.top);
        max_bottom_layers = max_bottom_layers.max(penetration.bottom);
        granularity = granularity.max(penetration.top.max(penetration.bottom) - 1);
    }

    // Project upwards pointing painted triangles over top surfaces,
    // project downards pointing painted triangles over bottom surfaces.
    let mut top_raw: Vec<Vec<crate::geometry::Polygons>> = vec![Vec::new(); num_extruders];
    let mut bottom_raw: Vec<Vec<crate::geometry::Polygons>> = vec![Vec::new(); num_extruders];
    // MMS.cpp:1357-1365 `struct PartLimitedPaintProjection`: what a part that keeps its colours to itself is painted with.
    struct PartLimitedPaintProjection<'p> {
        color_idx: usize,
        part_slices: &'p [ExPolygons],
        top: Vec<crate::geometry::Polygons>,
        bottom: Vec<crate::geometry::Polygons>,
    }
    let mut part_limited_projections: Vec<PartLimitedPaintProjection> = Vec::new();
    let zs: Vec<f32> = print_object.zs_from_layers();

    if max_top_layers > 0 || max_bottom_layers > 0 {
        for volume_idx in 0..print_object.model_part_volumes() {
            let limited_to = print_object.part_limiting_color_penetration(volume_idx);
            for extruder_idx in 0..num_extruders {
                let painted = print_object.get_facets_strict(volume_idx, extruder_idx);
                if !painted.indices.is_empty() {
                    let mut top: Vec<crate::geometry::Polygons>;
                    let mut bottom: Vec<crate::geometry::Polygons>;
                    if !zs.is_empty() && print_object.is_volume_sinking(volume_idx, &painted) {
                        let mut zs_sinking: Vec<f32> = vec![0.0];
                        zs_sinking.extend_from_slice(&zs);
                        let (t, b) = print_object.slice_mesh_slabs(
                            volume_idx,
                            &painted,
                            &zs_sinking,
                            max_top_layers > 0,
                            max_bottom_layers > 0,
                        );
                        top = t;
                        bottom = b;

                        if !top.is_empty() {
                            top.remove(0);
                        }

                        if bottom.len() > 1 {
                            let bottom_slice = print_object.slice_mesh(volume_idx, &painted, zs[0]);

                            bottom.remove(0);
                            // union_(bottom[0], bottom_slice)
                            let mut merged = std::mem::take(&mut bottom[0]);
                            merged.extend(bottom_slice);
                            bottom[0] = crate::clipper_utils::union_flat_clib(&merged);
                        }
                    } else {
                        let (t, b) = print_object.slice_mesh_slabs(
                            volume_idx,
                            &painted,
                            &zs,
                            max_top_layers > 0,
                            max_bottom_layers > 0,
                        );
                        top = t;
                        bottom = b;
                    }
                    // R940 probe MMSDUMP (diagnostic only): the slab output itself.
                    if crate::probe_enabled("MMSDUMP") {
                        for (l, ps) in top.iter().enumerate() {
                            mmsdump_polys("slt", l, extruder_idx, ps);
                        }
                        for (l, ps) in bottom.iter().enumerate() {
                            mmsdump_polys("slb", l, extruder_idx, ps);
                        }
                    }
                    let merge = |src: Vec<crate::geometry::Polygons>, dst: &mut Vec<crate::geometry::Polygons>| {
                        if let Some(it_src) = src.iter().position(|p| !p.is_empty()) {
                            if dst.is_empty() {
                                *dst = src;
                            } else {
                                debug_assert!(src.len() == dst.len());
                                for (idx, s) in src.into_iter().enumerate().skip(it_src) {
                                    if !s.is_empty() {
                                        if dst[idx].is_empty() {
                                            dst[idx] = s;
                                        } else {
                                            dst[idx].extend(s);
                                        }
                                    }
                                }
                            }
                        }
                    };
                    match limited_to {
                        // Fail closed: without this part's slices the projection must not fall back to object-wide penetration.
                        Some([]) => {}
                        Some(part_slices) => {
                            part_limited_projections.push(PartLimitedPaintProjection { color_idx: extruder_idx, part_slices, top, bottom })
                        }
                        None => {
                            merge(top, &mut top_raw[extruder_idx]);
                            merge(bottom, &mut bottom_raw[extruder_idx]);
                        }
                    }
                }
            }
        }
    }

    // Filter out polygons less than 0.1mm^2, because they are unprintable and causing dimples on outer primers (#7104)
    let min_small_area = pin_min_area_0_1f();
    let filter_out_small_polygons = |surfaces: &mut Vec<crate::geometry::Polygons>| {
        // remove_small (Polygon.cpp:600): keeps |area| >= min_area.
        surfaces.iter_mut().for_each(|layer_polygons| layer_polygons.retain(|p| p.area().abs() >= min_small_area));
    };
    // When the upper surface of an object is occluded, it should no longer be considered the upper surface
    let apply_occlusion = |top: &mut Vec<crate::geometry::Polygons>, bottom: &mut Vec<crate::geometry::Polygons>| {
        for layer_idx in 0..layers_size {
            if layer_idx < top.len() && !top[layer_idx].is_empty() && layer_idx + 1 < layers_size {
                top[layer_idx] = crate::clipper_utils::difference_polygons_clib(&top[layer_idx], &input_expolygons[layer_idx + 1]);
            }
            if layer_idx < bottom.len() && !bottom[layer_idx].is_empty() && layer_idx > 0 {
                bottom[layer_idx] = crate::clipper_utils::difference_polygons_clib(&bottom[layer_idx], &input_expolygons[layer_idx - 1]);
            }
        }
    };
    let projections = top_raw.iter_mut().zip(bottom_raw.iter_mut());
    for (top, bottom) in projections.chain(part_limited_projections.iter_mut().map(|projection| (&mut projection.top, &mut projection.bottom))) {
        filter_out_small_polygons(top);
        filter_out_small_polygons(bottom);
        apply_occlusion(top, bottom);
    }

    // R940 probe MMSDUMP (diagnostic only): the raw projections after the occlusion trim.
    if crate::probe_enabled("MMSDUMP") {
        for e in 0..num_extruders {
            for (l, ps) in top_raw[e].iter().enumerate() {
                mmsdump_polys("rawt", l, e, ps);
            }
            for (l, ps) in bottom_raw[e].iter().enumerate() {
                mmsdump_polys("rawb", l, e, ps);
            }
        }
    }

    let mut triangles_by_color_bottom: Vec<Vec<ExPolygons>> = vec![vec![ExPolygons::new(); num_layers * 2]; num_extruders];
    let mut triangles_by_color_top: Vec<Vec<ExPolygons>> = vec![vec![ExPolygons::new(); num_layers * 2]; num_extruders];

    // BBS: use shell_triangles_by_color_bottom & shell_triangles_by_color_top to save the top and bottom embedded layers's color information
    let mut shell_triangles_by_color_bottom: Vec<Vec<ExPolygons>> = vec![vec![ExPolygons::new(); num_layers * 2]; num_extruders];
    let mut shell_triangles_by_color_top: Vec<Vec<ExPolygons>> = vec![vec![ExPolygons::new(); num_layers * 2]; num_extruders];

    // MMS.cpp:1475-1494 struct LayerColorStat
    #[derive(Default, Clone, Copy)]
    struct LayerColorStat {
        // Number of regions for a queried color.
        num_regions: i32,
        // Maximum perimeter extrusion width for a queried color.
        extrusion_width: f32,
        // Minimum radius of a region to be printable. Used to filter regions by morphological opening.
        small_region_threshold: f32,
        // Maximum number of top layers for a queried color.
        top_color_penetration_layers: i32,
        // Maximum number of bottom layers for a queried color.
        bottom_color_penetration_layers: i32,
        extrusion_spacing: f32,
        top_color_penetration_inset_step: f32,
        bottom_color_penetration_inset_step: f32,
    }
    let default_line_width_opt = crate::config::ConfigOptionFloat { value: print_object.default_line_width_opt() };
    let preset_nozzle_diameter: f32 = print_object.preset_nozzle_diameter();
    // MMS.cpp:1502-1576
    let layer_color_stat = |layer_idx: usize, color_idx: usize| -> LayerColorStat {
        let mut out = LayerColorStat::default();
        let layer_height = print_object.layer_height(layer_idx);
        for config in print_object.layer_region_configs(layer_idx) {
            // color_idx == 0 means "don't know" extruder aka the underlying extruder.
            // As this region may split existing regions, we collect statistics over all regions for color_idx == 0.
            if color_idx == 0 || config.wall_filament == color_idx {
                //BBS: the extrusion line width is outer wall rather than inner wall
                let nozzle_diamter: f32 = print_object.nozzle_diameter_for_filament(config.wall_filament);
                let default_line_width: f32 = crate::flow::Flow::extrusion_width_for_nozzle(
                    &default_line_width_opt,
                    preset_nozzle_diameter,
                    nozzle_diamter,
                    multi_diameter_mode,
                ) as f32;
                let outer_wall_line_width_cfg: f32 = crate::flow::Flow::extrusion_width_for_nozzle(
                    &crate::config::ConfigOptionFloat { value: config.outer_wall_line_width },
                    preset_nozzle_diameter,
                    nozzle_diamter,
                    multi_diameter_mode,
                ) as f32;
                let outer_wall_line_width: f32 = if outer_wall_line_width_cfg == 0.0 {
                    if default_line_width == 0.0 { nozzle_diamter } else { default_line_width }
                } else {
                    outer_wall_line_width_cfg
                };
                out.extrusion_width = out.extrusion_width.max(outer_wall_line_width);
                let penetration = print_object.effective_color_penetration_layers(config, 0);
                // Flow::rounded_rectangle_extrusion_spacing(float, float) throws FlowErrorNegativeSpacing on a
                // non-positive spacing (Flow.cpp:191-199); the port takes 0 there, as the Tier-1 port does.
                let extrusion_spacing: f32 =
                    crate::flow::Flow::rounded_rectangle_extrusion_spacing(outer_wall_line_width as f64, layer_height as f32 as f64)
                        .unwrap_or(0.0) as f32;
                let penetration_inset_step: f32 = (outer_wall_line_width + extrusion_spacing) / (penetration.band_size as f32);
                if multi_diameter_mode {
                    let select_penetration = |candidate_layers: i32,
                                              candidate_inset_step: f32,
                                              selected_layers: &mut i32,
                                              selected_inset_step: &mut f32| {
                        if candidate_layers > *selected_layers
                            || (candidate_layers == *selected_layers && candidate_inset_step > *selected_inset_step)
                        {
                            *selected_layers = candidate_layers;
                            *selected_inset_step = candidate_inset_step;
                        }
                    };
                    select_penetration(
                        penetration.top,
                        penetration_inset_step,
                        &mut out.top_color_penetration_layers,
                        &mut out.top_color_penetration_inset_step,
                    );
                    select_penetration(
                        penetration.bottom,
                        penetration_inset_step,
                        &mut out.bottom_color_penetration_layers,
                        &mut out.bottom_color_penetration_inset_step,
                    );
                } else {
                    out.top_color_penetration_layers = out.top_color_penetration_layers.max(config.top_color_penetration_layers);
                    out.bottom_color_penetration_layers =
                        out.bottom_color_penetration_layers.max(config.bottom_color_penetration_layers);
                    out.extrusion_spacing = extrusion_spacing;
                }
                out.small_region_threshold = if print_object.gap_infill_speed(config) > 0.0 {
                    // Gap fill enabled. Enable a single line of 1/2 extrusion width.
                    0.5 * outer_wall_line_width
                } else {
                    // Gap fill disabled. Enable two lines slightly overlapping.
                    crate::libslic3r::fused_f32(0.7, extrusion_spacing, outer_wall_line_width)
                };
                out.small_region_threshold = tb_scaled_f32(out.small_region_threshold * 0.5);
                out.num_regions += 1;
            }
        }
        debug_assert!(out.num_regions > 0);
        out.extrusion_width = tb_scaled_f32(out.extrusion_width);
        out.extrusion_spacing = tb_scaled_f32(out.extrusion_spacing);
        out.top_color_penetration_inset_step = tb_scaled_f32(out.top_color_penetration_inset_step);
        out.bottom_color_penetration_inset_step = tb_scaled_f32(out.bottom_color_penetration_inset_step);
        out
    };

    // Clip the surface projection to the LayerRegions on layer_idx whose penetration layers still
    // cover layers_from_source, so regions with different penetration settings do not all use max.
    let region_slices: Vec<Vec<(&TopBottomRegionCfg, ExPolygons)>> = if crate::pin_7aff212!("COLOR_PENETRATION") {
        (0..num_layers).map(|layer_idx| print_object.layer_region_slices(layer_idx)).collect()
    } else {
        vec![Vec::new(); num_layers]
    };
    let clip_by_penetration_depth = |ex: &mut ExPolygons, layer_idx: usize, color_idx: usize, layers_from_source: i32, is_top: bool| -> bool {
        let (covering, not_covering): (Vec<_>, Vec<_>) = region_slices[layer_idx].iter().partition(|(config, _)| {
            let penetration = print_object.effective_color_penetration_layers(config, color_idx);
            (if is_top { penetration.top } else { penetration.bottom }) > layers_from_source
        });
        if not_covering.is_empty() {
            return true;
        }
        if covering.is_empty() {
            ex.clear();
            return false;
        }
        let slices: ExPolygons = covering.into_iter().flat_map(|(_, slices)| slices.iter().cloned()).collect();
        let grown = crate::clipper_utils::offset_expolygons_clib(&tb_union_ex(&slices), tb_mm((10. * crate::libslic3r::scaled_epsilon()) as f32), OffsetJoinType::Miter);
        *ex = crate::clipper_utils::intersection_clib(ex, &grown);
        !ex.is_empty()
    };

    // One painted surface of a layer and what it gives the layers below a top (above a bottom): MMS.cpp:1629-1694, and
    // 1717-1794 for a part that keeps its colours to itself, whose slices (`part_slices`) every layer is clipped to.
    let project = |raw: &[crate::geometry::Polygon], layer_idx: usize, color_idx: usize, is_top: bool, part_slices: Option<&[ExPolygons]>| {
        let intersection = crate::clipper_utils::intersection_clib;
        let stat = layer_color_stat(layer_idx, color_idx);
        let mut shells: Vec<(usize, ExPolygons)> = Vec::new();
        let mut surface = crate::clipper_utils::union_ex_clib(raw, 1);
        if let Some(part_slices) = part_slices {
            // Clip the painted surface layer itself to this part's slice, so a slanted or
            // thin feature crossing the layer slab cannot paint a neighbouring part.
            surface = intersection(&surface, &part_slices[layer_idx]);
        }
        // Clean up thin projections. They are not printable anyways.
        let mut surface = if surface.is_empty() { surface } else { tb_opening_ex(&surface, stat.small_region_threshold) };
        let painted = surface.clone();
        if surface.is_empty() {
            return (painted, shells);
        }
        let mut offset: f32 = 0.0;
        let mut layer_slices_trimmed = input_expolygons[layer_idx].clone();
        if let Some(part_slices) = part_slices {
            layer_slices_trimmed = intersection(&layer_slices_trimmed, &part_slices[layer_idx]);
        }
        // `std::max(int(layer_idx - stat.top_color_penetration_layers), int(0))` and
        // `std::min(layer_idx + stat.bottom_color_penetration_layers, num_layers)`, in size_t.
        let lower = ((layer_idx as u64).wrapping_sub(stat.top_color_penetration_layers as i64 as u64) as u32 as i32).max(0);
        let upper = (layer_idx as u64).wrapping_add(stat.bottom_color_penetration_layers as i64 as u64).min(num_layers as u64) as i64;
        for from_source in 1.. {
            let last_idx = layer_idx as i64 + if is_top { -from_source } else { from_source };
            if (is_top && last_idx <= lower as i64) || (!is_top && last_idx >= upper) {
                break;
            }
            let last_idx = last_idx as usize;
            if part_slices.is_some_and(|slices| last_idx >= slices.len())
                || !clip_by_penetration_depth(&mut surface, layer_idx, color_idx, from_source as i32, is_top)
            {
                break;
            }
            //BBS: offset width should be 2*spacing to avoid too narrow area which has overlap of wall line
            offset -= match (multi_diameter_mode, is_top) {
                (true, true) => stat.top_color_penetration_inset_step,
                (true, false) => stat.bottom_color_penetration_inset_step,
                (false, _) => stat.extrusion_spacing + stat.extrusion_width,
            };
            layer_slices_trimmed = intersection(&layer_slices_trimmed, &input_expolygons[last_idx]);
            if let Some(part_slices) = part_slices {
                layer_slices_trimmed = intersection(&layer_slices_trimmed, &part_slices[last_idx]);
            }
            let inset = crate::clipper_utils::offset_expolygons_clib(&layer_slices_trimmed, tb_mm(offset), OffsetJoinType::Miter);
            let last = tb_opening_ex(&intersection(&surface, &inset), stat.small_region_threshold);
            if last.is_empty() {
                break;
            }
            shells.push((last_idx, last));
        }
        (painted, shells)
    };

    // The first tbb::parallel_for
    let granularity = granularity as usize;
    for layer_idx in 0..num_layers {
        let group_idx = layer_idx / granularity;
        let layer_idx_offset = (group_idx & 1) * num_layers;
        for color_idx in 0..num_extruders {
            throw_on_cancel_callback();
            for (raw, triangles, shells_of_color, is_top) in [
                (&top_raw, &mut triangles_by_color_top, &mut shell_triangles_by_color_top, true),
                (&bottom_raw, &mut triangles_by_color_bottom, &mut shell_triangles_by_color_bottom, false),
            ] {
                if !raw[color_idx].is_empty() && !raw[color_idx][layer_idx].is_empty() {
                    let (painted, shells) = project(&raw[color_idx][layer_idx], layer_idx, color_idx, is_top, None);
                    triangles[color_idx][layer_idx + layer_idx_offset].extend(painted);
                    for (last_idx, last) in shells {
                        shells_of_color[color_idx][last_idx + layer_idx_offset].extend(last);
                    }
                }
            }
        }
    }

    // Keep projections from an opted-in part inside that part's own slices.
    for projection in &part_limited_projections {
        let (color_idx, part_slices) = (projection.color_idx, projection.part_slices);
        for layer_idx in 0..num_layers.min(part_slices.len()) {
            throw_on_cancel_callback();
            for (raw, triangles, shells_of_color, is_top) in [
                (&projection.top, &mut triangles_by_color_top, &mut shell_triangles_by_color_top, true),
                (&projection.bottom, &mut triangles_by_color_bottom, &mut shell_triangles_by_color_bottom, false),
            ] {
                if raw.get(layer_idx).is_some_and(|polygons| !polygons.is_empty()) {
                    let (painted, shells) = project(&raw[layer_idx], layer_idx, color_idx, is_top, Some(part_slices));
                    triangles[color_idx][layer_idx].extend(painted);
                    for (last_idx, last) in shells {
                        shells_of_color[color_idx][last_idx].extend(last);
                    }
                }
            }
        }
    }

    // R940 probe MMSDUMP (diagnostic only): the propagated projections and shells.
    if crate::probe_enabled("MMSDUMP") {
        for e in 0..num_extruders {
            for l in 0..2 * num_layers {
                mmsdump_line("ctop", l, e, &triangles_by_color_top[e][l]);
                mmsdump_line("cbot", l, e, &triangles_by_color_bottom[e][l]);
                mmsdump_line("stop", l, e, &shell_triangles_by_color_top[e][l]);
                mmsdump_line("sbot", l, e, &shell_triangles_by_color_bottom[e][l]);
            }
        }
    }

    // MMS.cpp:1636-1690 (second tbb::parallel_for)
    let mut triangles_by_color_merged: Vec<Vec<ExPolygons>> = vec![vec![ExPolygons::new(); num_layers]; num_extruders];
    for layer_idx in 0..num_layers {
        throw_on_cancel_callback();
        let mut painted_exploys = ExPolygons::new();
        for color_idx in 0..triangles_by_color_merged.len() {
            let mut own = std::mem::take(&mut triangles_by_color_merged[color_idx][layer_idx]);
            own.extend(std::mem::take(&mut triangles_by_color_bottom[color_idx][layer_idx]));
            own.extend(std::mem::take(&mut triangles_by_color_bottom[color_idx][layer_idx + num_layers]));
            own.extend(std::mem::take(&mut triangles_by_color_top[color_idx][layer_idx]));
            own.extend(std::mem::take(&mut triangles_by_color_top[color_idx][layer_idx + num_layers]));
            let own = tb_union_ex(&own);

            painted_exploys.extend(own.iter().cloned());
            triangles_by_color_merged[color_idx][layer_idx] = own;
        }

        let painted_exploys = tb_union_ex(&painted_exploys);

        //BBS: merge the top and bottom shell layers
        for color_idx in 0..triangles_by_color_merged.len() {
            let mut shell_top = std::mem::take(&mut shell_triangles_by_color_top[color_idx][layer_idx]);
            shell_top.extend(std::mem::take(&mut shell_triangles_by_color_top[color_idx][layer_idx + num_layers]));
            let top_area = crate::clipper_utils::difference_clib(&tb_union_ex(&shell_top), &painted_exploys);

            let mut shell_bottom = std::mem::take(&mut shell_triangles_by_color_bottom[color_idx][layer_idx]);
            shell_bottom.extend(std::mem::take(&mut shell_triangles_by_color_bottom[color_idx][layer_idx + num_layers]));
            let bottom_area = crate::clipper_utils::difference_clib(&tb_union_ex(&shell_bottom), &painted_exploys);

            let own = &mut triangles_by_color_merged[color_idx][layer_idx];
            own.extend(top_area);
            own.extend(bottom_area);
            *own = tb_union_ex(own);
        }
        // Trim one region by the other if some of the regions overlap.
        let mut painted_regions = ExPolygons::new();
        for color_idx in 1..triangles_by_color_merged.len() {
            triangles_by_color_merged[color_idx][layer_idx] =
                crate::clipper_utils::difference_clib(&triangles_by_color_merged[color_idx][layer_idx], &painted_regions);
            painted_regions.extend(triangles_by_color_merged[color_idx][layer_idx].iter().cloned());
        }
        triangles_by_color_merged[0][layer_idx] =
            crate::clipper_utils::difference_clib(&triangles_by_color_merged[0][layer_idx], &painted_regions);
    }

    triangles_by_color_merged
}

/// The live (Tier-1) segmentation's view of the print object for [`mmu_segmentation_top_and_bottom_layers`]:
/// one model part (the merged volume) whose strict painted sub-meshes and FRAME_UNIFY trafo come in a
/// [`TopBottomCtx`]; `num_filaments` is the filament count (`filament_colour.size()`). Single-nozzle-diameter:
/// the context carries one scalar `nozzle_diameter`, so `multi_nozzle_diameter_mode_enabled` is false for it,
/// and `effective_color_penetration_layers` (MMS.cpp:1328-1336) returns the region's own counts with band 1.
pub struct TopBottomCtxPrintObject<'a> {
    pub ctx: &'a TopBottomCtx<'a>,
    pub num_filaments: usize,
}

/// What the segmentation reads the painted tops and bottoms from: the live object's one merged volume, or a print
/// object with its volumes (MMS.cpp:1356 `const PrintObject &print_object`).
pub enum TopBottomSource<'a> {
    Merged(&'a TopBottomCtx<'a>),
    PrintObject(&'a dyn MmuTopBottomPrintObject),
}

impl<'a> TopBottomCtxPrintObject<'a> {
    // transform_mesh_vertices_for_slicing(painted, volume_trafo) through the FRAME_UNIFY trafo (XY scaled, Z mm).
    fn vertices_for_slicing(&self, painted: &indexed_triangle_set) -> Vec<Vec3f> {
        let mut flat_in: Vec<f32> = Vec::with_capacity(painted.vertices.len() * 3);
        for p in &painted.vertices {
            flat_in.push(p.x);
            flat_in.push(p.y);
            flat_in.push(p.z);
        }
        let flat_out = crate::triangle_mesh_slicer::transform_verts_unified(
            &self.ctx.trafo16,
            crate::libslic3r::scaling_factor(),
            self.ctx.voff,
            &flat_in,
        );
        flat_out.chunks_exact(3).map(|c| Vec3f::new(c[0], c[1], c[2])).collect()
    }
}

impl<'a> MmuTopBottomPrintObject for TopBottomCtxPrintObject<'a> {
    fn num_extruders(&self) -> usize {
        self.num_filaments + 1
    }
    fn multi_diameter_mode(&self) -> bool {
        false
    }
    fn num_printing_regions(&self) -> usize {
        self.ctx.region_configs.len()
    }
    fn printing_region_config(&self, i: usize) -> &TopBottomRegionCfg {
        &self.ctx.region_configs[i]
    }
    fn layer_region_slices(&self, _layer_idx: usize) -> Vec<(&TopBottomRegionCfg, ExPolygons)> {
        Vec::new()
    }
    fn part_limiting_color_penetration(&self, _volume_idx: usize) -> Option<&[ExPolygons]> {
        None
    }
    fn effective_color_penetration_layers(&self, config: &TopBottomRegionCfg, _filament_override: usize) -> EffectiveColorPenetrationLayers {
        // MMS.cpp:1330-1336 (`!multi_nozzle_diameter_mode_enabled`).
        EffectiveColorPenetrationLayers {
            top: config.top_color_penetration_layers,
            bottom: config.bottom_color_penetration_layers,
            band_size: 1,
        }
    }
    fn zs_from_layers(&self) -> Vec<f32> {
        self.ctx.zs.clone()
    }
    fn layers_size(&self) -> usize {
        self.ctx.layer_heights.len()
    }
    fn layer_height(&self, layer_idx: usize) -> f64 {
        self.ctx.layer_heights[layer_idx]
    }
    fn layer_region_configs(&self, _layer_idx: usize) -> Vec<&TopBottomRegionCfg> {
        // Every layer carries a LayerRegion for every printing region at this stage.
        self.ctx.region_configs.iter().collect()
    }
    fn model_part_volumes(&self) -> usize {
        1
    }
    fn get_facets_strict(&self, _volume_idx: usize, extruder_idx: usize) -> indexed_triangle_set {
        self.ctx
            .strict_submeshes
            .iter()
            .find(|(state, _)| *state as usize == extruder_idx)
            .map(|(_, its)| its.clone())
            .unwrap_or_default()
    }
    fn is_volume_sinking(&self, _volume_idx: usize, painted: &indexed_triangle_set) -> bool {
        tb_is_volume_sinking(painted, &self.ctx.trafo16, self.ctx.voff)
    }
    fn slice_mesh_slabs(
        &self,
        _volume_idx: usize,
        painted: &indexed_triangle_set,
        zs: &[f32],
        want_top: bool,
        want_bottom: bool,
    ) -> (Vec<crate::geometry::Polygons>, Vec<crate::geometry::Polygons>) {
        let verts = self.vertices_for_slicing(painted);
        crate::triangle_mesh_slicer::slice_mesh_slabs(painted, zs, &verts, false, want_top, want_bottom)
    }
    fn slice_mesh(&self, _volume_idx: usize, painted: &indexed_triangle_set, z: f32) -> crate::geometry::Polygons {
        let verts = self.vertices_for_slicing(painted);
        crate::triangle_mesh_slicer::slice_mesh_at_z_transformed(painted, &verts, z)
    }
    fn nozzle_diameter_for_filament(&self, _wall_filament: usize) -> f32 {
        self.ctx.nozzle_diameter as f32
    }
    fn default_line_width_opt(&self) -> f64 {
        self.ctx.default_line_width
    }
    fn preset_nozzle_diameter(&self) -> f32 {
        self.ctx.nozzle_diameter as f32
    }
    fn gap_infill_speed(&self, config: &TopBottomRegionCfg) -> f64 {
        config.gap_fill_speed
    }
}

// MultiMaterialSegmentation.cpp:2039-2079 (the line numbers in the body below are those of an
// earlier pin; verified by tests/multi_material_segmentation_native_parity.rs, merge_segmented_layers_native_parity)
// `top_and_bottom_layers` is taken by value (the C++ takes
// `std::vector<std::vector<ExPolygons>> &&`). The tbb::parallel_for runs serially and
// the `throw_on_cancel_callback` parameter is omitted, per crate convention.
pub fn merge_segmented_layers(
    segmented_regions: &[Vec<ExPolygons>],
    top_and_bottom_layers: Vec<Vec<ExPolygons>>,
    num_extruders: usize,
) -> Vec<Vec<ExPolygons>> {
    // MultiMaterialSegmentation.cpp:1974-1977
    let num_layers = segmented_regions.len();
    let mut segmented_regions_merged: Vec<Vec<ExPolygons>> =
        vec![vec![ExPolygons::new(); num_extruders]; num_layers];
    debug_assert!(num_extruders + 1 == top_and_bottom_layers.len());

    // MultiMaterialSegmentation.cpp:1980-2006
    for layer_idx in 0..num_layers {
        debug_assert!(segmented_regions[layer_idx].len() == num_extruders + 1);
        // Zero is skipped because it is the default color of the volume
        for extruder_id in 1..(num_extruders + 1) {
            // MultiMaterialSegmentation.cpp:1987-1994
            if !segmented_regions[layer_idx][extruder_id].is_empty() {
                let mut segmented_regions_trimmed: ExPolygons =
                    segmented_regions[layer_idx][extruder_id].clone();
                for top_and_bottom_by_extruder in &top_and_bottom_layers {
                    if !top_and_bottom_by_extruder[layer_idx].is_empty()
                        && !segmented_regions_trimmed.is_empty()
                    {
                        segmented_regions_trimmed = if crate::faithful_gate("MMSEG_CLIB") {
                            crate::clipper_utils::difference_clib(
                                &segmented_regions_trimmed,
                                &top_and_bottom_by_extruder[layer_idx],
                            )
                        } else {
                            difference(
                                &segmented_regions_trimmed,
                                &top_and_bottom_by_extruder[layer_idx],
                            )
                        };
                    }
                }

                segmented_regions_merged[layer_idx][extruder_id - 1] = segmented_regions_trimmed;
            }

            // MultiMaterialSegmentation.cpp:1996-2004
            if !top_and_bottom_layers[extruder_id][layer_idx].is_empty() {
                let was_top_and_bottom_empty =
                    segmented_regions_merged[layer_idx][extruder_id - 1].is_empty();
                segmented_regions_merged[layer_idx][extruder_id - 1]
                    .extend_from_slice(&top_and_bottom_layers[extruder_id][layer_idx]);

                // Remove dimples (#7235) appearing after merging side segmentation of the model with tops and bottoms painted layers.
                // offset2_ex(union_ex(...), float(SCALED_EPSILON), -float(SCALED_EPSILON))
                // grows then shrinks by SCALED_EPSILON == crate `closing` with the
                // equivalent mm distance.
                if !was_top_and_bottom_empty {
                    segmented_regions_merged[layer_idx][extruder_id - 1] = if crate::faithful_gate("MMSEG_CLIB") {
                        // native offset2_ex(union_ex(..), +SCALED_EPSILON, -SCALED_EPSILON)
                        crate::clipper_utils::offset2_ex_clib(
                            &crate::clipper_utils::union_ex_clib(
                                &crate::geometry::to_polygons(
                                    &segmented_regions_merged[layer_idx][extruder_id - 1],
                                ),
                                1,
                            ),
                            scaled_epsilon() * crate::libslic3r::scaling_factor(),
                            -(scaled_epsilon() * crate::libslic3r::scaling_factor()),
                            OffsetJoinType::Miter,
                        )
                    } else {
                        closing(
                            &union_ex(&segmented_regions_merged[layer_idx][extruder_id - 1]),
                            scaled_epsilon() * crate::libslic3r::scaling_factor(),
                            OffsetJoinType::Miter,
                        )
                    };
                }
            }
        }
    }

    segmented_regions_merged
}

// ---------------------------------------------------------------------------
// Tier-1 orchestrator: multi_material_segmentation_by_painting
// (MultiMaterialSegmentation.cpp:2095-2409)
// ---------------------------------------------------------------------------

/// upper_bound over an ascending `f64` slice: first index `i` with `zs[i] > value`.
/// Mirrors `std::upper_bound(begin, end, value, [](float z, const Layer *l){ return z < l->slice_z; })`
/// (MultiMaterialSegmentation.cpp:2257-2260) — returns the first position where the
/// comparator `value < zs[i]` holds.
fn upper_bound_f64(zs: &[f64], value: f64) -> usize {
    let mut lo = 0usize;
    let mut hi = zs.len();
    while lo < hi {
        let mid = lo + (hi - lo) / 2;
        if value < zs[mid] {
            hi = mid;
        } else {
            lo = mid + 1;
        }
    }
    lo
}

/// Flatten an `ExPolygons` into the closed contours an `EdgeGrid` rasterizes, in the exact
/// order of `EdgeGrid::Grid::create(const ExPolygons&, ...)` (EdgeGrid.cpp:117-139): per
/// expolygon, the outer contour first, then each (non-empty) hole. All are closed polygons.
pub fn expolygons_to_edge_grid_contours(exs: &[ExPolygon]) -> Vec<Polygon> {
    let mut polys: Vec<Polygon> = Vec::new();
    for ex in exs {
        // EdgeGrid.cpp:131-132
        if !ex.contour.points().is_empty() {
            polys.push(ex.contour.clone());
        }
        // EdgeGrid.cpp:133-135
        for hole in &ex.holes {
            if !hole.points().is_empty() {
                polys.push(hole.clone());
            }
        }
    }
    polys
}

/// Tier-1 port of `multi_material_segmentation_by_painting` (MultiMaterialSegmentation.cpp:2095).
///
/// The C++ takes a `PrintObject` and pulls everything off it (layers, regions, model
/// volumes, painted facet annotations, print config). The Tier-1 caller instead passes the
/// already-prepared inputs directly:
///   * `layer_slices[l]`   — the merged region slices for layer `l` (scaled coords), i.e. the
///                           C++ `layers[l]->regions()...surface.expolygon` union.
///   * `layer_slice_zs[l]` — that layer's `slice_z` in mm (ascending).
///   * `painted_submeshes` — one `(extruder_slot, sub-mesh)` per painted extruder, where the
///                           sub-mesh is the C++ `mv.mmu_segmentation_facets.get_facets(slot)`
///                           result (mm coords, `f32` verts). `extruder_slot` is 1-based and
///                           becomes the painted `color`.
///   * `num_extruders`     — total filament slots.
///   * `segmented_max_width` / `segmented_interlocking_depth` — the two `cut_segmented_layers`
///                           knobs, already *scaled* (`scale_(mmu_segmented_region_*)`); `0.0`
///                           skips the cut (matching the C++ gate `max_width > 0 || depth > 0`).
///
/// Returns `merge_segmented_layers`' output: `[layer][extruder]`, `num_extruders` slots per
/// layer, indexed by 0-based extruder (slot `j` == painted filament slot `j + 1`). The
/// unpainted/default color (0) is NOT a slot — it is dropped by the merge exactly as C++ does,
/// matching the consumer `PrintObjectSlice.cpp:877-879` which indexes `segmentation[l][0..num_extruders]`.
///
/// TIER-1 DEVIATIONS FROM THE C++ (each also noted inline):
///   * No `PrintObject`/`ModelVolume`; inputs are passed in. `trafo` is identity (mesh
///     pre-placed) and `center_offset` is `(0,0)`, so `line_to_test.translate(-center_offset)`
///     is a no-op (kept as a comment).
///   * Negative volumes are dropped by the Tier-1 loader, so the `input_expolygons_filled`
///     branch (cpp:2143-2197), the clip-back (cpp:2369-2383) and the `input_for_edge_grid`
///     alias are all omitted — `input_expolygons` is used everywhere.
///   * No TBB — plain sequential loops.
///   * FIDELITY-NOTE: `expolygons_simplify` + `remove_duplicates` in the input prep (cpp:2134)
///     are not ported (they guard Voronoi robustness against self-intersections / near-duplicate
///     points; acceptable Tier-1 risk).
///   * FIDELITY-NOTE (R454 — now the PRIME SUSPECT for the multicolour gap, not a minor gap):
///     `mmu_segmentation_top_and_bottom_layers` (cpp:2393) is stubbed to the empty "no
///     top/bottom overrides" structure; horizontal painted-surface propagation (the only
///     `slice_mesh_slabs` consumer) is not ported. It is ACTIVE for Majora
///     (`top_color_penetration_layers = 5`, `bottom_color_penetration_layers = 3`), and
///     `merge_segmented_layers` (cpp:1986-1999) both TRIMS the side segmentation by it
///     (`diff_ex`) and APPENDS it, so it takes precedence over contour projection. Painted
///     triangles that face up/down project onto the slice CONTOUR only marginally — this is
///     the path that turns them into real AREA — which is consistent with our projected
///     painted coverage being only 61.6% of contour length while every downstream stage
///     (post_process, colorize, partition) was measured to lose nothing.
///   * FIDELITY-NOTE (R446 — NOT harmless, contrary to the original note): the crate's
///     `EdgeGrid::create` recomputes its bbox from contour extents (+16 eps) and IGNORES the
///     pre-set bbox, so the clip at cpp:2293-2303 uses the contour-derived bbox rather than the
///     C++ merged-adjacent-layer bbox. When a painted facet lies on the object's own silhouette
///     edge, its projected line can land a few scaled units OUTSIDE that tighter bbox and be
///     dropped entirely: measured on painted_cube with `THREEMF_NO_CENTER=1`, every extruder-2
///     line is discarded here (painted_lines per_color loses colour 2 completely), the split
///     degenerates to one region and 50 tool changes become 0. Grid bbox min was -999916
///     (= contour min -999900 - 16) while the projected line sat at -999999.
///   * RESOLVED (R454): the `need_consider_eps=true` extension that cpp:2254 passes is now
///     ported as `EdgeGrid::visit_cells_intersecting_line_eps` and used here. MEASURED
///     NEGATIVE on Majora: projected painted-line length is unchanged to the millimetre
///     (164591mm, 61.6% of contour) and all three baselines stay byte-identical, because
///     eps = scale_(10*EPSILON) = 100 scaled units is far smaller than the grid resolution,
///     so an endpoint almost never falls near enough to a cell boundary to matter. Kept
///     because it is what C++ does; it is NOT the cause of the colour-0 share.
pub fn multi_material_segmentation_by_painting_tier1(
    layer_slices: &[ExPolygons],
    layer_slice_zs: &[f64],
    painted_submeshes: &[(u8, indexed_triangle_set)],
    num_extruders: usize,
    segmented_max_width: f32,
    segmented_interlocking_depth: f32,
    // MMS.cpp:2291 — `line_to_test.translate(-print_object.center_offset())`. SCALED
    // XY shift that maps the painted lines (built in the placed mesh frame) into the
    // slice frame. When the slices are centered (SLICE_CENTER: trafo_centered subtracts
    // the bbox XY center), the painted lines must be shifted by the SAME center or they
    // no longer overlap the slices and every painted region — hence every toolchange —
    // vanishes. `(0,0)` reproduces the historic placed-frame behavior byte-for-byte.
    center_offset: Point,
    // R768 — inputs for `mmu_segmentation_top_and_bottom_layers` (MMS.cpp:2393);
    // `None` reproduces the pre-R768 empty stub.
    topbot_ctx: Option<TopBottomSource<'_>>,
    // R770 — raw per-layer negative-volume slices (cpp `neg_slices`,
    // MMS.cpp:2217): with negative volumes the side chain segments FILLED
    // geometry (holes filled back so painted lines can match all contour
    // edges) and the result is clipped back to the holed input (cpp:2369-83).
    // None = no negative volumes.
    negative_slices: Option<&[ExPolygons]>,
) -> Vec<Vec<ExPolygons>> {
    // MultiMaterialSegmentation.cpp:2098-2105
    let num_layers = layer_slices.len();
    debug_assert!(layer_slice_zs.len() == num_layers);
    let mut segmented_regions: Vec<Vec<ExPolygons>> =
        vec![vec![ExPolygons::new(); num_extruders + 1]; num_layers];
    let mut painted_lines: Vec<Vec<PaintedLine>> = vec![Vec::new(); num_layers];
    let mut edge_grids: Vec<EdgeGrid> = Vec::with_capacity(num_layers);

    // SLICE_PHASE_TIMING sub-section timing (R392): input_prep / bbox+edgegrid /
    // projection / segmentation. Isolates which serial MMS pass dominates.
    let __mms_t = crate::probe_enabled("SLICE_PHASE_TIMING");
    let __m0 = std::time::Instant::now();

    // Merge all regions and remove small holes. MultiMaterialSegmentation.cpp:2113-2141.
    // Tier-1: `layer_slices[l]` is already the merged region slices, so it stands in for the
    // C++ `for region: for surface: append(offset_ex(surface.expolygon, 10*SCALED_EPSILON))`.
    // `offset_ex` deltas are in mm here (the crate's `offset_expolygons` takes mm), so the
    // scaled `10 * SCALED_EPSILON` is converted via `/ SCALING_FACTOR`.
    let grow_mm = (10.0 * scaled_epsilon()) * crate::libslic3r::scaling_factor();
    // remove_small_and_small_holes(..., Slic3r::sqr(scale_(0.1f))). MultiMaterialSegmentation.cpp:2126.
    let min_area = pin_min_area_0_1f();
    let mut input_expolygons: Vec<ExPolygons> = Vec::with_capacity(num_layers);
    for layer_idx in 0..num_layers {
        // cpp:2121 offset_ex(+10*SCALED_EPSILON) then cpp:2124 union_ex.
        let clib = crate::faithful_gate("MMSEG_CLIB");
        // MMSEG_OFFSET_PER_SURFACE (on unless =0): the C++ appends `offset_ex()` of one surface after another, so the
        // polygons of the regions are united here for the first time. =0 grows all of them in one call, which unites them
        // before and gives the islands in another order.
        let per_surface = crate::faithful_gate("MMSEG_OFFSET_PER_SURFACE");
        let grown = if clib && per_surface {
            let delta = (10. * scaled_epsilon()) as f32;
            layer_slices[layer_idx].iter().flat_map(|surface| crate::clipper_calls::offset_ex(surface, delta)).collect()
        } else if clib {
            crate::clipper_utils::offset_expolygons_clib(
                &layer_slices[layer_idx],
                grow_mm,
                OffsetJoinType::Miter,
            )
        } else {
            offset_expolygons(&layer_slices[layer_idx], grow_mm, OffsetJoinType::Miter)
        };
        let mut ex = if clib {
            crate::clipper_utils::union_ex_clib(&crate::geometry::to_polygons(&grown), 1)
        } else {
            union_ex(&grown)
        };
        // cpp:2126
        crate::ex_polygon::remove_small_and_small_holes(&mut ex, min_area);
        // cpp:2134 — remove_duplicates(expolygons_simplify(offset_ex(ex, -10*SCALED_EPSILON),
        // 5*SCALED_EPSILON), scaled(0.01), PI/6). The C++ comment warns that skipping these
        // leaves self-intersections / near-duplicate points that break the Voronoi diagram
        // and downstream segment extraction — and in practice the un-simplified input also
        // explodes the segmentation output into fragment soup (first Majora run spent
        // >30min of release-mode clipper time in Layer::make_slices on it).
        let shrunk = if clib {
            crate::clipper_utils::offset_expolygons_clib(&ex, -grow_mm, OffsetJoinType::Miter)
        } else {
            offset_expolygons(&ex, -grow_mm, OffsetJoinType::Miter)
        };
        // expolygons_simplify(…, 5*SCALED_EPSILON) — tolerance in scaled units.
        //
        // R769 (gate MMSEG_SIMPLIFY_DP): the faithful chain is per-expolygon
        // `union_ex(simplify_polygons(DP rings))` (ExPolygon.hpp:451 →
        // ExPolygon.cpp:231-261). The previous stand-in, `clipper_utils::simplify`,
        // runs a NAIVE chord-deviation filter (`Polygon::simplify_in_place`) that
        // collapses dense smooth rings — Majora's five 1,073-point negative-connector
        // hole circles (sagitta ~2.6 scaled < tol 50) lose EVERY point and the <3-pt
        // holes are dropped, so the mm-seg input lost its connector holes (+37.7mm²
        // vs native at lids 0-2, amplified through the top/bottom shells into the
        // base-layer island overshoot). DP + SimplifyPolygons keeps them.
        let simplified = if crate::faithful_gate("MMSEG_SIMPLIFY_DP") {
            // simplify_p_dp_rings routes through geometry::douglas_peucker, which
            // takes MM and scales internally (units trap: check the helper).
            let tol_mm = (5.0 * scaled_epsilon()) * crate::libslic3r::scaling_factor();
            let mut out = ExPolygons::new();
            for e in &shrunk {
                // ExPolygon::simplify_p (DP rings) + simplify_polygons + union_ex,
                // routed through the vertex-exact ClipperLib (the R91 chain).
                let rings = e.simplify_p_dp_rings(tol_mm);
                let cleaned = crate::clipper_utils::simplify_polygons_clib(&rings, 1);
                out.extend(crate::clipper_utils::union_ex_clib(&cleaned, 1));
            }
            out
        } else {
            crate::clipper_utils::simplify(&shrunk, (5.0 * scaled_epsilon()) * crate::libslic3r::scaling_factor())
        };
        // remove_duplicates(…, scaled(0.01), PI/6)
        let mmsin_dbg = std::env::var("MMSIN_LID").ok().and_then(|w| w.parse::<usize>().ok()) == Some(layer_idx);
        let simplified_dbg = if mmsin_dbg { Some(simplified.clone()) } else { None };
        let deduped = crate::mutable_polygon::remove_duplicates_expolygons(
            simplified,
            pin_dedup_eps_0_01(),
            std::f64::consts::PI / 6.0,
        );
        if mmsin_dbg {
            let simplified = simplified_dbg.as_ref().unwrap();
            let pr = |tag: &str, eps: &ExPolygons| {
                let (mut n, mut pts, mut sx, mut sy) = (0usize, 0usize, 0i64, 0i64);
                for e in eps { n += 1 + e.holes.len(); for q in &e.contour.points { pts += 1; sx += q.x(); sy += q.y(); } for h in &e.holes { for q in &h.points { pts += 1; sx += q.x(); sy += q.y(); } } }
                eprintln!("MMSIN {} n={} pts={} sx={} sy={}", tag, n, pts, sx, sy);
            };
            pr("S2", &ex); pr("S3", &shrunk); pr("S4", simplified); pr("S5", &deduped);
            use std::fmt::Write as _;
            for (i, e) in deduped.iter().enumerate() { let mut o = format!("MMSINR {} n={}", i, e.contour.points.len()); for q in &e.contour.points { let _ = write!(o, " {},{}", q.x(), q.y()); } eprintln!("{o}"); }
            for (i, e) in simplified.iter().enumerate() { let mut o = format!("MMSINR4 {} n={}", i, e.contour.points.len()); for q in &e.contour.points { let _ = write!(o, " {},{}", q.x(), q.y()); } eprintln!("{o}"); }
            for (i, e) in shrunk.iter().enumerate() { let mut o = format!("MMSINR3 {} n={}", i, e.contour.points.len()); for q in &e.contour.points { let _ = write!(o, " {},{}", q.x(), q.y()); } eprintln!("{o}"); }
        }
        input_expolygons.push(deduped);
    }

    // R769: dump the raw lid-0 layer_slices for offline chain debugging.
    if let Ok(path) = std::env::var("TBDUMP") {
        use std::io::Write;
        if let Ok(mut f) = std::fs::File::create(path) {
            let mut ring = |tag: &str, i: usize, idx: usize, p: &crate::geometry::Polygon| {
                let pts: Vec<String> =
                    p.points().iter().map(|q| format!("{},{}", q.x, q.y)).collect();
                let _ = writeln!(f, "{} {} {} {}", tag, i, idx, pts.join(";"));
            };
            for (i, ex) in layer_slices[0].iter().enumerate() {
                ring("contour", i, 0, &ex.contour);
                for (hi, h) in ex.holes.iter().enumerate() {
                    ring("hole", i, hi, h);
                }
            }
        }
    }

    // R769: hole census at the prepared mm-seg input (compare against the cpp
    // probe at the same spot; the negative-connector holes must survive prep).
    if crate::probe_enabled("TBPROBE3") {
        for lid in 0..num_layers.min(4) {
            let ex = &input_expolygons[lid];
            let nh: usize = ex.iter().map(|e| e.holes.len()).sum();
            let net: f64 = ex.iter().map(|e| e.area()).sum();
            let hole_abs: f64 = ex
                .iter()
                .flat_map(|e| e.holes.iter())
                .map(|h| h.area().abs())
                .sum();
            eprintln!(
                "TBPROBE6 lid={} n={} holes={} net={:.0} hole_abs={:.0}",
                lid,
                ex.len(),
                nh,
                net,
                hole_abs
            );
        }
        // And the raw layer_slices feeding prep.
        for lid in 0..num_layers.min(4) {
            let ex = &layer_slices[lid];
            let nh: usize = ex.iter().map(|e| e.holes.len()).sum();
            let net: f64 = ex.iter().map(|e| e.area()).sum();
            eprintln!("TBPROBE6raw lid={} n={} holes={} net={:.0}", lid, ex.len(), nh, net);
        }
    }

    let __m1 = std::time::Instant::now();

    // R770 — negative-volume fill (cpp:2202-2255). With negative volumes the
    // painted-line projection, edge grids, and the whole side-segmentation
    // chain run on FILLED geometry (holes filled back), and the segmented
    // regions are clipped back to the holed `input_expolygons` afterwards
    // (cpp:2369-83). Gate MMSEG_NEGFILL.
    let has_negative_volumes = crate::faithful_gate("MMSEG_NEGFILL")
        && negative_slices.map_or(false, |ns| {
            // A negative volume that cuts no layer still has the regions clipped by the input below, which starts their
            // rings elsewhere. MMSEG_NEGATIVE_WITHOUT_SLICES (on unless =0): =0 leaves them as they are.
            crate::faithful_gate("MMSEG_NEGATIVE_WITHOUT_SLICES") || ns.iter().any(|s| !s.is_empty())
        });
    let input_expolygons_filled: Vec<ExPolygons> = if has_negative_volumes {
        let ns = negative_slices.unwrap();
        let mut filled: Vec<ExPolygons> = Vec::with_capacity(num_layers);
        for i in 0..num_layers {
            if ns.get(i).map_or(true, |s| s.is_empty()) {
                // cpp:2233-2234
                filled.push(input_expolygons[i].clone());
                continue;
            }
            // cpp:2236-2246 — merged = offset_ex(input, +10eps) ++ neg; union_ex;
            // remove_small_and_small_holes; then the same prep tail as the input
            // (shrink −10eps, expolygons_simplify(DP), remove_duplicates).
            let grown = crate::clipper_utils::offset_expolygons_clib(
                &input_expolygons[i],
                grow_mm,
                OffsetJoinType::Miter,
            );
            let mut loops = crate::geometry::to_polygons(&grown);
            loops.extend(crate::geometry::to_polygons(&ns[i]));
            let mut merged = crate::clipper_utils::union_ex_clib(&loops, 1);
            crate::ex_polygon::remove_small_and_small_holes(&mut merged, min_area);
            let shrunk = crate::clipper_utils::offset_expolygons_clib(
                &merged,
                -grow_mm,
                OffsetJoinType::Miter,
            );
            let tol_mm = (5.0 * scaled_epsilon()) * crate::libslic3r::scaling_factor();
            let mut simplified = ExPolygons::new();
            for e in &shrunk {
                let rings = e.simplify_p_dp_rings(tol_mm);
                let cleaned = crate::clipper_utils::simplify_polygons_clib(&rings, 1);
                simplified.extend(crate::clipper_utils::union_ex_clib(&cleaned, 1));
            }
            filled.push(crate::mutable_polygon::remove_duplicates_expolygons(
                simplified,
                pin_dedup_eps_0_01(),
                std::f64::consts::PI / 6.0,
            ));
        }
        filled
    } else {
        Vec::new()
    };
    // R942 probe MMSDUMP (diagnostic only): negative-volume slices and the filled input.
    if crate::probe_enabled("MMSDUMP") && has_negative_volumes {
        let ns = negative_slices.unwrap();
        for i in 0..num_layers {
            if let Some(n) = ns.get(i) {
                mmsdump_line("neg", i, 0, n);
            }
            mmsdump_line("fill", i, 0, &input_expolygons_filled[i]);
        }
    }
    // cpp:2257 — const &input_for_edge_grid = has_negative_volumes ? filled : input.
    let input_for_edge_grid: &[ExPolygons] = if has_negative_volumes {
        &input_expolygons_filled
    } else {
        &input_expolygons
    };

    // Per-layer bounding boxes. MultiMaterialSegmentation.cpp:2199-2204.
    let mut layer_bboxes: Vec<BoundingBox> = Vec::with_capacity(num_layers);
    for layer_idx in 0..num_layers {
        let mut bbox = crate::ex_polygon::get_extents(&layer_slices[layer_idx]);
        bbox.merge(&crate::ex_polygon::get_extents(&input_for_edge_grid[layer_idx]));
        layer_bboxes.push(bbox);
    }

    // Build one EdgeGrid per layer. MultiMaterialSegmentation.cpp:2206-2218.
    for layer_idx in 0..num_layers {
        let mut bbox = layer_bboxes[layer_idx];
        // cpp:2212-2213 — merge with the previous/next layer (note the C++ `> 1`, not `> 0`).
        if layer_idx > 1 {
            bbox.merge(&layer_bboxes[layer_idx - 1]);
        }
        if layer_idx < num_layers - 1 {
            bbox.merge(&layer_bboxes[layer_idx + 1]);
        }
        // cpp:2215 — bbox.offset(30 * SCALED_EPSILON).
        bbox.expand((30.0 * scaled_epsilon()) as Coord);
        // cpp:2216-2217 — set_bbox then create at resolution scale_(10.).
        // FIDELITY-NOTE (see doc-comment): the crate's create recomputes the bbox from contour
        // extents, so this set_bbox only mirrors the C++ order; the clip below reads back the
        // grid's own (contour-derived) bbox.
        let mut grid = EdgeGrid::new();
        grid.set_bbox(bbox);
        let contours = expolygons_to_edge_grid_contours(&input_for_edge_grid[layer_idx]);
        grid.create_from_polygons(&contours, pin_edge_grid_resolution());
        edge_grids.push(grid);
    }

    let __m2 = std::time::Instant::now();

    // Projection of painted triangles onto the layers. MultiMaterialSegmentation.cpp:2220-2322.
    // Tier-1: the C++ loops `for mv: for extruder_idx in 1..=num_extruders:
    // mv.mmu_segmentation_facets.get_facets(extruder_idx)`. Here each submesh is already the
    // per-slot painted facet set, so we iterate the submeshes directly; `color` = its slot.
    for (extruder_slot, custom_facets) in painted_submeshes {
        // cpp:2229-2231 — skip volumes with no painted facets for this slot.
        if custom_facets.indices.is_empty() {
            continue;
        }
        // cpp:2310 — the painted color is the (1-based) extruder slot.
        let color = *extruder_slot as i32;
        // cpp:2233 — Tier-1 trafo is identity (mesh pre-placed), so `facet[p] = vertices[idx]`.
        for facet_idx in 0..custom_facets.indices.len() {
            // cpp:2240-2248
            let mut min_z = f32::MAX;
            let mut max_z = f32::MIN; // std::numeric_limits<float>::lowest()
            let mut facet: [Vec3f; 3] = [Vec3f::zeros(); 3];
            for p_idx in 0..3usize {
                let vidx = custom_facets.indices[facet_idx][p_idx] as usize;
                facet[p_idx] = custom_facets.vertices[vidx]; // identity trafo
                max_z = max_z.max(facet[p_idx].z);
                min_z = min_z.min(facet[p_idx].z);
            }

            // cpp:2250-2251
            if is_equal(min_z, max_z) {
                continue;
            }

            // cpp:2254 — sort the vertices by z.
            facet.sort_by(|a, b| a.z.partial_cmp(&b.z).unwrap_or(std::cmp::Ordering::Equal));

            // cpp:2256-2261 — first/last layer via upper_bound over slice_z, then `--last_layer`.
            // R942 (gate MMS_LAYER_RANGE_F32, faithful): the pin searches with
            // `float(min_z - EPSILON)` / `float(max_z + EPSILON)` (MMS.cpp:2328-2331): the
            // double difference rounded to float, then compared with the double slice_z.
            let (first_key, last_key) = if crate::faithful_gate("MMS_LAYER_RANGE_F32") {
                (((min_z as f64 - EPSILON) as f32) as f64, ((max_z as f64 + EPSILON) as f32) as f64)
            } else {
                (min_z as f64 - EPSILON, max_z as f64 + EPSILON)
            };
            let first_layer = upper_bound_f64(layer_slice_zs, first_key);
            let last_ub = upper_bound_f64(layer_slice_zs, last_key);
            if last_ub == 0 {
                continue;
            }
            let last_layer = last_ub - 1;

            // cpp:2263-2312 — `for (layer_it = first_layer; layer_it != last_layer + 1; ++layer_it)`.
            for layer_idx in first_layer..=last_layer {
                let slice_z = layer_slice_zs[layer_idx]; // coordf_t (double)
                let slice_z_f = slice_z as f32; // C++ `float(layer->slice_z)`

                // cpp:2266
                if input_for_edge_grid[layer_idx].is_empty()
                    || is_less(slice_z_f, facet[0].z)
                    || is_less(facet[2].z, slice_z_f)
                {
                    continue;
                }

                // cpp:2270-2271
                let t = (slice_z_f - facet[0].z) / (facet[2].z - facet[0].z);
                // R783 NOTE: an FMA-fused variant of these lerps (mul_add per
                // component, matching a hypothetical clang fp-contract of the
                // Eigen expression) was A/B'd and was BYTE-INERT — the projection
                // lerp is NOT the source of the 1-30 unit colored-boundary vertex
                // drift (TBPROBE8V lid385). The drift enters later in the painted
                // -line chain (post_process/colorize discrete decisions).
                let line_start_f = if crate::opt_in_gate("MMS_PAINT_FMA") {
                    // clang arm64 default fp-contract fuses Eigen's v0 + t*(v2-v0)
                    // into per-component fma (R783 retest against exact-frame verts).
                    Vec3f::new(
                        t.mul_add(facet[2].x - facet[0].x, facet[0].x),
                        t.mul_add(facet[2].y - facet[0].y, facet[0].y),
                        t.mul_add(facet[2].z - facet[0].z, facet[0].z),
                    )
                } else {
                    facet[0] + (facet[2] - facet[0]) * t
                };

                // cpp:2274-2287
                let line_end_f: Vec3f = if (is_equal(facet[0].z, facet[1].z)
                    && is_equal(facet[1].z, slice_z_f))
                    || (is_equal(facet[1].z, facet[2].z) && is_equal(facet[1].z, slice_z_f))
                {
                    // BBS: one side of the triangle coincides with slice_z.
                    facet[1]
                } else if (facet[1].z as f64) > slice_z {
                    // [P0, P2] and [P0, P1]
                    let t1 = (slice_z_f - facet[0].z) / (facet[1].z - facet[0].z);
                    if crate::opt_in_gate("MMS_PAINT_FMA") {
                        Vec3f::new(
                            t1.mul_add(facet[1].x - facet[0].x, facet[0].x),
                            t1.mul_add(facet[1].y - facet[0].y, facet[0].y),
                            t1.mul_add(facet[1].z - facet[0].z, facet[0].z),
                        )
                    } else {
                        facet[0] + (facet[1] - facet[0]) * t1
                    }
                } else {
                    // [P0, P2] and [P1, P2]
                    let t2 = (slice_z_f - facet[1].z) / (facet[2].z - facet[1].z);
                    if crate::opt_in_gate("MMS_PAINT_FMA") {
                        Vec3f::new(
                            t2.mul_add(facet[2].x - facet[1].x, facet[1].x),
                            t2.mul_add(facet[2].y - facet[1].y, facet[1].y),
                            t2.mul_add(facet[2].z - facet[1].z, facet[1].z),
                        )
                    } else {
                        facet[1] + (facet[2] - facet[1]) * t2
                    }
                };

                // cpp:2289-2291
                // R942 (gate MMS_PAINT_LRINT, faithful): `Point(scale_(x), scale_(y))` is the
                // Point(double, double) constructor (Point.hpp:178): lrint (ties to even) of
                // `x / SCALING_FACTOR` (libslic3r.h:58, a division by 1e-5). The arms below
                // (crate::scale = round(x * 1e5), or the truncation) differ by an ulp / a unit.
                let pin_lrint = crate::faithful_gate("MMS_PAINT_LRINT");
                let lrint_pt = |v: Vec3f| -> Point {
                    Point::new(
                        (v.x as f64 / crate::libslic3r::scaling_factor()).point_round() as Coord,
                        (v.y as f64 / crate::libslic3r::scaling_factor()).point_round() as Coord,
                    )
                };
                let mut line_to_test = if pin_lrint {
                    Line::new(lrint_pt(line_start_f), lrint_pt(line_end_f))
                } else {
                    Line::new(
                    // R784 (gate MMS_PAINT_TRUNC): native `Point(scale_(f32))` runs the
                    // implicit double->coord_t conversion = TRUNCATION toward zero;
                    // crate::scale ROUNDS. ±1-unit endpoint flips on ~88% of painted
                    // lines (PLDUMP lid385: 296/2425 common).
                    if crate::opt_in_gate("MMS_PAINT_TRUNC") {
                        Point::new(
                            (line_start_f.x as f64 / crate::libslic3r::scaling_factor()) as Coord,
                            (line_start_f.y as f64 / crate::libslic3r::scaling_factor()) as Coord,
                        )
                    } else {
                        Point::new(scale_(line_start_f.x as f64), scale_(line_start_f.y as f64))
                    },
                    if crate::opt_in_gate("MMS_PAINT_TRUNC") {
                        Point::new(
                            (line_end_f.x as f64 / crate::libslic3r::scaling_factor()) as Coord,
                            (line_end_f.y as f64 / crate::libslic3r::scaling_factor()) as Coord,
                        )
                    } else {
                        Point::new(scale_(line_end_f.x as f64), scale_(line_end_f.y as f64))
                    },
                    )
                };
                // cpp:2291 — line_to_test.translate(-center_offset). When the slices are
                // centered, `center_offset` is the scaled bbox-XY center that centers the
                // painted lines onto them; `(0,0)` (mesh pre-placed) leaves them unmoved.
                line_to_test = line_to_test.translate(-center_offset);
                if let Ok(ptd) = std::env::var("PTDUMP") {
                    if ptd.parse::<usize>() == Ok(layer_idx) {
                        eprintln!(
                            "PTDUMP c={} {},{} {},{}",
                            color, line_to_test.a.x, line_to_test.a.y, line_to_test.b.x, line_to_test.b.y
                        );
                    }
                }

                // Clip the painted line against the EdgeGrid's bbox. MultiMaterialSegmentation.cpp:2293-2303.
                let edge_grid_bbox = *edge_grids[layer_idx].bbox();
                if !edge_grid_bbox.contains_point(&line_to_test.a)
                    || !edge_grid_bbox.contains_point(&line_to_test.b)
                {
                    // BoundingBox(Points{a, b}).overlap(edge_grid_bbox) — cpp:2300.
                    let line_bbox = BoundingBox::from_points(&[line_to_test.a, line_to_test.b]);
                    if !painted_line_box_overlaps(&edge_grid_bbox, &line_bbox)
                        || !line_to_test.clip_with_bbox(&edge_grid_bbox)
                    {
                        continue;
                    }
                }

                // Run the painted-line visitor over the grid. MultiMaterialSegmentation.cpp:2305-2311.
                // (No mutex / `mutex_idx` — the Tier-1 port is sequential.)
                let grid = &edge_grids[layer_idx];
                let mut visitor = PaintedLineVisitor::new(grid, &mut painted_lines[layer_idx], 16);
                visitor.line_to_test = line_to_test;
                visitor.color = color;
                let a = line_to_test.a;
                let b = line_to_test.b;
                // cpp:2254 passes need_consider_eps = TRUE here (R454). Without the eps
                // band, a projected painted line whose endpoint grazes a cell boundary
                // never visits the neighbouring cell holding the contour segment it
                // belongs to, and the painted line is silently dropped.
                if crate::faithful_gate("MMS_EPS_CELLS") {
                    grid.visit_cells_intersecting_line_eps(a, b, |iy, ix| visitor.visit(iy, ix));
                } else {
                    grid.visit_cells_intersecting_line(a, b, |iy, ix| visitor.visit(iy, ix));
                }
            }
        }
    }

    if crate::probe_enabled("MMS_DEBUG") {
        // How many painted lines survived projection+clip, per color? This
        // separates "the line was never projected / got clipped away" from
        // "colorize/merge dropped it later".
        let mut per_color: std::collections::BTreeMap<i32, usize> =
            std::collections::BTreeMap::new();
        let mut layers_with: std::collections::BTreeMap<i32, usize> =
            std::collections::BTreeMap::new();
        for layer in painted_lines.iter() {
            let mut seen: std::collections::BTreeSet<i32> = Default::default();
            for pl in layer.iter() {
                *per_color.entry(pl.color).or_insert(0) += 1;
                seen.insert(pl.color);
            }
            for c in seen {
                *layers_with.entry(c).or_insert(0) += 1;
            }
        }
        eprintln!(
            "MMS_DEBUG painted_lines after projection+clip: per_color={:?} layers_with_color={:?}",
            per_color, layers_with
        );
    }

    // R784 — per-line dump of the raw projected painted lines at one layer
    // (PLDUMP=<layer_idx>), sorted for cross-engine diff.
    if let Ok(want) = std::env::var("PLDUMP") {
        if let Ok(lid) = want.parse::<usize>() {
            if lid < painted_lines.len() {
                let mut rows: Vec<String> = painted_lines[lid]
                    .iter()
                    .map(|pl| {
                        format!(
                            "PLDUMP ci={} li={} c={} {},{} {},{}",
                            pl.contour_idx,
                            pl.line_idx,
                            pl.color,
                            pl.projected_line.a.x,
                            pl.projected_line.a.y,
                            pl.projected_line.b.x,
                            pl.projected_line.b.y
                        )
                    })
                    .collect();
                rows.sort();
                for r in rows {
                    eprintln!("{r}");
                }
            }
        }
    }

    let __m3 = std::time::Instant::now();

    // Per-layer segmentation. MultiMaterialSegmentation.cpp:2326-2366.
    // C++: tbb::parallel_for(tbb::blocked_range<size_t>(0, num_layers),
    // C++:     [&edge_grids, &input_expolygons, &painted_lines, &segmented_regions, ...]
    // C++:     (const tbb::blocked_range<size_t> &range) {
    // C++:         for (size_t layer_idx = range.begin(); layer_idx < range.end(); ++layer_idx) {
    // rayon stands in for tbb: zip the per-layer inputs (painted_lines moved in,
    // exactly the C++ std::move at cpp:2335) with mutable slots of
    // segmented_regions — same per-index writes the C++ lambda performs.
    {
        use rayon::prelude::*;
        let input_for_edge_grid = &input_for_edge_grid;
        painted_lines
            .par_drain(..)
            .zip(segmented_regions.par_iter_mut())
            .zip(edge_grids.par_iter())
            .enumerate()
            .for_each(|(layer_idx, ((taken, segmented_slot), edge_grid))| {
                // cpp:2330
                if taken.is_empty() {
                    return;
                }
                // cpp:2335 — post_process_painted_lines(std::move(painted_lines[layer_idx])).
                let contours = edge_grid.contours();
                // R454: length accounting across the three stages that can lose painted
                // coverage — raw projected lines, post_process_painted_lines, then
                // colorize_contours (counted inside colorize_contours itself).
                if crate::probe_enabled("MMS_DEBUG") {
                    use std::sync::atomic::Ordering::Relaxed;
                    let sum = |v: &[PaintedLine]| -> f64 {
                        v.iter()
                            .map(|p| {
                                let d = p.projected_line.a - p.projected_line.b;
                                (d.x as f64).hypot(d.y as f64) * crate::libslic3r::scaling_factor()
                            })
                            .sum()
                    };
                    PAINTED_LEN_RAW.fetch_add((sum(&taken) * 1000.0) as usize, Relaxed);
                    // Total contour length available on this layer, for the denominator.
                    let mut cl = 0.0f64;
                    for c in contours.iter() {
                        for s in c.segments() {
                            let d = s.a - s.b;
                            cl += (d.x as f64).hypot(d.y as f64) * crate::libslic3r::scaling_factor();
                        }
                    }
                    CONTOUR_LEN_TOTAL.fetch_add((cl * 1000.0) as usize, Relaxed);
                }
                let ppd = std::env::var("PPDUMP_LID").ok().and_then(|w| w.parse::<usize>().ok()) == Some(layer_idx); // R806
                if ppd {
                    for pl in &taken {
                        eprintln!("PPRAW ci={} li={} {},{} {},{} c={}", pl.contour_idx, pl.line_idx, pl.projected_line.a.x, pl.projected_line.a.y, pl.projected_line.b.x, pl.projected_line.b.y, pl.color);
                    }
                }
                // R942 probe MMSDUMP (diagnostic only): raw painted lines per color.
                if crate::probe_enabled("MMSDUMP") {
                    let v: Vec<(i32, Line)> = taken.iter().map(|p| (p.color, p.projected_line)).collect();
                    mmsdump_colored_lines("pl", layer_idx, &v);
                }
                let post_processed = post_process_painted_lines(contours, taken);
                if crate::probe_enabled("MMSDUMP") {
                    let v: Vec<(i32, Line)> = post_processed.iter().flat_map(|c| c.iter()).map(|p| (p.color, p.projected_line)).collect();
                    mmsdump_colored_lines("ppl", layer_idx, &v);
                    // R942: full lines of one layer (MMSL_LAYER), as the pin twin prints them.
                    if std::env::var("MMSL_LAYER").ok().and_then(|v| v.parse::<usize>().ok()) == Some(layer_idx) {
                        let mut o = String::new();
                        for (ci, c) in post_processed.iter().enumerate() {
                            for (k, p) in c.iter().enumerate() {
                                o += &format!("MMSL ppl {} {} {} {} {} {} {} c={} li={}\n", layer_idx, ci, k, p.projected_line.a.x, p.projected_line.a.y, p.projected_line.b.x, p.projected_line.b.y, p.color, p.line_idx);
                            }
                        }
                        eprint!("{o}");
                    }
                }
                if ppd {
                    for (ci, v) in post_processed.iter().enumerate() {
                        for pl in v {
                            eprintln!("PPOST ci={} li={} {},{} {},{} c={}", pl.contour_idx, pl.line_idx, pl.projected_line.a.x, pl.projected_line.a.y, pl.projected_line.b.x, pl.projected_line.b.y, pl.color);
                        }
                        let _ = ci;
                    }
                }
                if crate::probe_enabled("MMS_DEBUG") {
                    use std::sync::atomic::Ordering::Relaxed;
                    let s: f64 = post_processed
                        .iter()
                        .flat_map(|v| v.iter())
                        .map(|p| {
                            let d = p.projected_line.a - p.projected_line.b;
                            (d.x as f64).hypot(d.y as f64) * crate::libslic3r::scaling_factor()
                        })
                        .sum();
                    PAINTED_LEN_POST.fetch_add((s * 1000.0) as usize, Relaxed);
                }
                // cpp:2341
                let color_poly = colorize_contours(contours, &post_processed);
                if crate::probe_enabled("MMSDUMP") {
                    let v: Vec<(i32, Line)> = color_poly.iter().flat_map(|c| c.iter()).map(|cl| (cl.color, cl.line)).collect();
                    mmsdump_colored_lines("cp", layer_idx, &v);
                    if std::env::var("MMSL_LAYER").ok().and_then(|v| v.parse::<usize>().ok()) == Some(layer_idx) {
                        let mut o = String::new();
                        for (ci, c) in color_poly.iter().enumerate() {
                            for (k, cl) in c.iter().enumerate() {
                                o += &format!("MMSL cp {} {} {} {} {} {} {} c={}\n", layer_idx, ci, k, cl.line.a.x, cl.line.a.y, cl.line.b.x, cl.line.b.y, cl.color);
                            }
                        }
                        eprint!("{o}");
                    }
                }
                if let Ok(w) = std::env::var("CPDUMP_LID") {
                    if w.parse::<usize>().ok() == Some(layer_idx) {
                        use std::fmt::Write as _;
                        for (pi, poly) in color_poly.iter().enumerate() {
                            let mut o = format!("CPDUMP lid={} poly={} n={}", layer_idx, pi, poly.len());
                            for (k, cl) in poly.iter().enumerate() { let _ = write!(o, "{}{},{},{},{},{}", if k > 0 { ";" } else { " " }, cl.line.a.x(), cl.line.a.y(), cl.line.b.x(), cl.line.b.y(), cl.color); }
                            eprintln!("{o}");
                        }
                    }
                }
                // cpp:2347-2348
                debug_assert!(!color_poly.is_empty());
                debug_assert!(!color_poly.first().unwrap().is_empty());
                if color_poly.is_empty() || color_poly.first().map_or(true, |c| c.is_empty()) {
                    return;
                }

                if has_layer_only_one_color(&color_poly) {
                    // cpp:2349-2351 — whole layer one color: assign the input directly to that slot.
                    let one_color = color_poly.first().unwrap().first().unwrap().color as usize;
                    segmented_slot[one_color] = input_for_edge_grid[layer_idx].clone();
                } else {
                    // cpp:2352-2357
                    let mut graph = build_graph(layer_idx, &color_poly);
                    remove_multiple_edges_in_vertices(&mut graph, &color_poly);
                    graph.remove_nodes_with_one_arc();
                    // extract_colored_segments returns polygon buckets (num_extruders + 1).
                    // R771 (gate MMSEG_RAW_EXTRACT): the COMPILED C++ variant (the
                    // MMU_Graph one, MMS.cpp:413-481) stores each accepted walk polygon
                    // DIRECTLY as its own ExPolygon — NO union (the union_ex belongs to
                    // the other, commented-out variant at cpp:1150). The old rust union
                    // WELDED adjacent walk polygons that native keeps as separate
                    // surfaces (measured lid=385 c=1: rust 8 pieces vs native 17, same
                    // total area to 1e-5) — piece structure feeds per-surface perimeter
                    // generation, so the weld reshapes walls wholesale.
                    let poly_buckets = extract_colored_segments(&graph, num_extruders);
                    if crate::probe_enabled("TBPROBE9")
                        && (layer_idx == 385 || layer_idx == 12)
                    {
                        for (c, polys) in poly_buckets.iter().enumerate() {
                            if !polys.is_empty() {
                                let pts: usize = polys.iter().map(|p| p.points().len()).sum();
                                eprintln!(
                                    "TBPROBE9 lid={} c={} cells={} pts={}",
                                    layer_idx,
                                    c,
                                    polys.len(),
                                    pts
                                );
                            }
                        }
                    }
                    *segmented_slot = poly_buckets
                        .iter()
                        .map(|polys| {
                            if crate::faithful_gate("MMSEG_RAW_EXTRACT") {
                                polys
                                    .iter()
                                    .map(|p| ExPolygon {
                                        contour: p.clone(),
                                        holes: Vec::new(),
                                    })
                                    .collect()
                            } else if crate::faithful_gate("MMSEG_CLIB") {
                                crate::clipper_utils::union_ex_clib(polys, 1)
                            } else {
                                union_polygons_ex(polys)
                            }
                        })
                        .collect();
                }
            });
    }

    // R771 census: side-segmentation output per (layer, color) — n/pts/area —
    // to localize the 0.01-0.05mm boundary drift class (island near-misses).
    if crate::probe_enabled("TBPROBE7") {
        for &lid in &[12usize, 23, 80, 385] {
            if lid >= num_layers {
                continue;
            }
            for (c, ex) in segmented_regions[lid].iter().enumerate() {
                if !ex.is_empty() {
                    let pts: usize = ex
                        .iter()
                        .map(|e| {
                            e.contour.points().len()
                                + e.holes.iter().map(|h| h.points().len()).sum::<usize>()
                        })
                        .sum();
                    let a: f64 = ex.iter().map(|e| e.area()).sum();
                    eprintln!("TBPROBE7 lid={} c={} n={} pts={} area={:.0}", lid, c, ex.len(), pts, a);
                }
            }
        }
    }

    // R771 per-piece census on the structurally-divergent slots.
    if crate::probe_enabled("TBPROBE8") {
        for &(lid, c) in &[(385usize, 1usize), (12, 0), (12, 5)] {
            if lid >= num_layers || c >= segmented_regions[lid].len() {
                continue;
            }
            for (i, e) in segmented_regions[lid][c].iter().enumerate() {
                eprintln!(
                    "TBPROBE8 lid={} c={} i={} pts={} holes={} area={:.0}",
                    lid,
                    c,
                    i,
                    e.contour.points().len(),
                    e.holes.len(),
                    e.area()
                );
                if crate::probe_enabled("TBPROBE8V") {
                    let pts: Vec<String> = e
                        .contour
                        .points()
                        .iter()
                        .map(|p| format!("{},{}", p.x, p.y))
                        .collect();
                    eprintln!("TBPROBE8V lid={} c={} i={} {}", lid, c, i, pts.join(";"));
                }
            }
        }
    }

    // R942 probe MMSDUMP (diagnostic only): the side segmentation per (layer, color).
    if crate::probe_enabled("MMSDUMP") {
        for (layer_idx, per) in segmented_regions.iter().enumerate() {
            for (c, ex) in per.iter().enumerate() {
                mmsdump_line("side", layer_idx, c, ex);
            }
        }
    }

    // R770 — clip segmented regions back to the actual (holed) geometry
    // (cpp:2369-2383): the segmentation ran on filled geometry, subtract the
    // negative-volume holes back out.
    if has_negative_volumes {
        for layer_idx in 0..num_layers {
            for region in segmented_regions[layer_idx].iter_mut() {
                if !region.is_empty() {
                    *region = if crate::faithful_gate("MMSEG_CLIB") {
                        crate::clipper_utils::intersection_clib(
                            region,
                            &input_expolygons[layer_idx],
                        )
                    } else {
                        crate::clipper_utils::intersection(region, &input_expolygons[layer_idx])
                    };
                }
            }
        }
    }

    // Interlocking / cut. MultiMaterialSegmentation.cpp:2385-2390.
    // Tier-1: `interlocking_beam` is always false; the gate reduces to `max_width > 0 ||
    // interlocking_depth > 0`. Both knobs arrive already-scaled, matching the C++
    // `float(scale_(...))` arguments.
    if segmented_max_width > 0.0 || segmented_interlocking_depth > 0.0 {
        cut_segmented_layers(
            &input_expolygons,
            &mut segmented_regions,
            segmented_max_width,
            segmented_interlocking_depth,
        );
    }

    // Top/bottom painted-surface propagation. MultiMaterialSegmentation.cpp:2393.
    // R768 — the real `mmu_segmentation_top_and_bottom_layers` port when the caller
    // supplies the ctx (gate MMS_TOPBOT in print_object.rs); `None` keeps the historic
    // empty "no top/bottom overrides" structure.
    // Shape expected by merge_segmented_layers is [extruder 0..=num_extruders][layer].
    let top_and_bottom_layers: Vec<Vec<ExPolygons>> = match topbot_ctx {
        // Gate MMS_TOP_BOTTOM_PIN (faithful): the C++-named port (MMS.cpp:1356-1636) over the
        // context's print-object view; `=0` keeps the Tier-1 function.
        Some(TopBottomSource::PrintObject(print_object)) => {
            mmu_segmentation_top_and_bottom_layers(print_object, &input_expolygons, &|| {})
        }
        Some(TopBottomSource::Merged(ctx)) if crate::faithful_gate("MMS_TOP_BOTTOM_PIN") => mmu_segmentation_top_and_bottom_layers(
            &TopBottomCtxPrintObject { ctx, num_filaments: num_extruders },
            &input_expolygons,
            &|| {},
        ),
        Some(TopBottomSource::Merged(ctx)) => {
            mmu_segmentation_top_and_bottom_layers_tier1(&input_expolygons, ctx, num_extruders)
        }
        None => vec![vec![ExPolygons::new(); num_layers]; num_extruders + 1],
    };

    if __mms_t {
        let __m4 = std::time::Instant::now();
        eprintln!(
            "      MMS sub-phases (s): input_prep {:.2}  bbox+edgegrid {:.2}  projection {:.2}  segmentation+merge {:.2}  [{} layers]",
            (__m1 - __m0).as_secs_f64(),
            (__m2 - __m1).as_secs_f64(),
            (__m3 - __m2).as_secs_f64(),
            (__m4 - __m3).as_secs_f64(),
            num_layers,
        );
    }

    // R940 probe MMSDUMP (diagnostic only, never changes output): the same lines the
    // pin-side dump generator writes (target/parity-tools/twin/mmsdump), per stage, layer and
    // extruder: input_expolygons (cpp:2186-2205), mmu_segmentation_top_and_bottom_layers
    // (cpp:1356) and the merged result (cpp:2396).
    let mmsdump = crate::probe_enabled("MMSDUMP");
    if mmsdump {
        for (layer_idx, ex) in input_expolygons.iter().enumerate() {
            mmsdump_line("in", layer_idx, 0, ex);
        }
        for (extruder_idx, per_layer) in top_and_bottom_layers.iter().enumerate() {
            for (layer_idx, ex) in per_layer.iter().enumerate() {
                mmsdump_line("tb", layer_idx, extruder_idx, ex);
            }
        }
    }
    // cpp:2396 — returns [layer][num_extruders] (0-based extruder; default color dropped).
    let merged = merge_segmented_layers(&segmented_regions, top_and_bottom_layers, num_extruders);
    if mmsdump {
        for (layer_idx, per_extruder) in merged.iter().enumerate() {
            for (extruder_idx, ex) in per_extruder.iter().enumerate() {
                mmsdump_line("seg", layer_idx, extruder_idx, ex);
            }
        }
    }
    merged
}

// R942 probe MMSDUMP (diagnostic only): lines grouped by color, each line a two-point
// contour, in their order; one MMSDUMP line per color (the pin twin writes the same).
fn mmsdump_colored_lines(stage: &str, layer_idx: usize, lines: &[(i32, Line)]) {
    let mut colors: Vec<i32> = lines.iter().map(|l| l.0).collect();
    colors.sort();
    colors.dedup();
    for c in colors {
        let ps: Vec<Polygon> = lines
            .iter()
            .filter(|l| l.0 == c)
            .map(|l| Polygon::from_points(vec![l.1.a, l.1.b]))
            .collect();
        mmsdump_polys(stage, layer_idx, c.max(0) as usize, &ps);
    }
}

// R940 probe MMSDUMP line of Polygons: every polygon as a contour without holes.
fn mmsdump_polys(stage: &str, layer_idx: usize, extruder_idx: usize, ps: &[Polygon]) {
    let ex: Vec<ExPolygon> = ps
        .iter()
        .map(|p| {
            let mut e = ExPolygon::default();
            e.contour = p.clone();
            e
        })
        .collect();
    mmsdump_line(stage, layer_idx, extruder_idx, &ex);
}

// R940 probe MMSDUMP line: count, points, area, bbox and the FNV-1a hash of the scaled points
// ("C x y ..." per contour, " H x y ..." per hole), as the pin-side dump writes it.
pub(crate) fn mmsdump_line(stage: &str, layer_idx: usize, extruder_idx: usize, ex: &[ExPolygon]) {
    if ex.is_empty() {
        return;
    }
    let mut body = String::new();
    let mut npts = 0usize;
    let mut area = 0.0f64;
    let (mut x0, mut y0, mut x1, mut y1) = (i64::MAX, i64::MAX, i64::MIN, i64::MIN);
    for e in ex {
        area += e.area();
        body.push('C');
        for p in &e.contour.points {
            body.push_str(&format!(" {} {}", p.x, p.y));
            npts += 1;
            x0 = x0.min(p.x as i64);
            y0 = y0.min(p.y as i64);
            x1 = x1.max(p.x as i64);
            y1 = y1.max(p.y as i64);
        }
        for h in &e.holes {
            body.push_str(" H");
            for p in &h.points {
                body.push_str(&format!(" {} {}", p.x, p.y));
                npts += 1;
            }
        }
        body.push('\n');
    }
    let mut h: u64 = 1469598103934665603;
    for c in body.bytes() {
        h ^= c as u64;
        h = h.wrapping_mul(1099511628211);
    }
    // Order-free hash: the sorted multiset of every point.
    let mut all: Vec<(i64, i64)> = Vec::with_capacity(npts);
    for e in ex {
        for p in e.contour.points.iter().chain(e.holes.iter().flat_map(|h| h.points.iter())) {
            all.push((p.x as i64, p.y as i64));
        }
    }
    all.sort();
    let mut hs: u64 = 1469598103934665603;
    for (x, y) in all {
        for c in format!("{} {} ", x, y).bytes() {
            hs ^= c as u64;
            hs = hs.wrapping_mul(1099511628211);
        }
    }
    eprintln!(
        "MMSDUMP {} {} {} n={} pts={} area={:.0} bbox={},{},{},{} h={:016x} s={:016x}",
        stage, layer_idx, extruder_idx, ex.len(), npts, area, x0, y0, x1, y1, h, hs
    );
}

// ---------------------------------------------------------------------------
// Public API (MultiMaterialSegmentation.hpp:24-27)
// ---------------------------------------------------------------------------
//
// The Tier-1 orchestrator `multi_material_segmentation_by_painting_tier1` (above) ports the
// full pipeline of the PrintObject-driven `multi_material_segmentation_by_painting` against
// caller-prepared inputs (see its doc-comment). The original PrintObject-driven entry points
// remain BLOCKED for the reasons below.
//
// BLOCKED: `multi_material_segmentation_by_painting` (cpp:2012) and
// `fuzzy_skin_segmentation_by_painting`, plus their helpers
// `mmu_segmentation_top_and_bottom_layers` (cpp:1321) and `is_volume_sinking`
// (cpp:1311), require:
//   - model_object().volumes with ModelVolume::mmu_segmentation_facets /
//     fuzzy_skin_facets — per-volume facet annotations (EnforcerBlockerType) are not
//     stored on the Rust ModelVolume (see print_apply.rs notes), so there is no
//     painting data to segment;
//   - slice_mesh_slabs (TriangleMeshSlicer slab functions, deliberately excluded from
//     the Rust triangle_mesh_slicer port) to project painted facets onto layers;
//   - PrintObject trafo()/trafo_centered()/center_offset() composition for the
//     painted-mesh transform;
//   - PrintConfig::filament_colour (still missing from the Rust PrintConfig).
// The config-hierarchy wiring (print()->config()), the Layer/LayerRegion accessors,
// and the EdgeGrid surface (create / contours / cell_data_range /
// visit_cells_intersecting_line) ARE now available; everything those entry points call
// into that is self-contained is ported above (graph build/colorize,
// PaintedLineVisitor, post_process_painted_lines, colorize_contour(s),
// cut_segmented_layers, merge_segmented_layers). The remaining gap is the
// facet-annotation + slab-slicing infrastructure, which is documented and not faked.

// ---------------------------------------------------------------------------
// Small math helpers (mirrors Slic3r::sqr / cross2 / perp)
// ---------------------------------------------------------------------------

#[inline]
fn sqr_f64(x: f64) -> f64 {
    x * x
}

// perp() of an integer point: (-y, x).
#[inline]
fn perp(p: Point) -> Point {
    Point::new(-p.y, p.x)
}

// next_idx_modulo (Slic3r utility used by filter_colorized_polygon).
#[inline]
fn next_idx_modulo(idx: usize, count: usize) -> usize {
    let next = idx + 1;
    if next < count {
        next
    } else {
        0
    }
}

// Silence unused-import / unused-helper warnings for symbols that are only exercised by
// the BLOCKED entry points or the disabled VD-extraction path.
#[allow(dead_code)]
fn _parity_anchors() {
    let _ = (
        is_equal as fn(f32, f32) -> bool,
        is_equal_eps as fn(f32, f32, f32) -> bool,
        is_less as fn(f32, f32) -> bool,
        is_less_eps as fn(f32, f32, f32) -> bool,
        project_line_on_line as fn(&Line, &Line, &mut Line) -> bool,
        points_inside as fn(&Line, &Line, &Point) -> bool,
        init_polygon_indices as fn(&MmuGraph, &[Vec<ColoredLine>], &mut [ColoredLine]),
        line_intersection_with_epsilon as fn(&Line, &Line, &mut Point) -> bool,
        is_point_closer_to_beginning_of_line as fn(&Line, &Point) -> bool,
        has_same_color as fn(&ColoredLine, &ColoredLine) -> bool,
        colorize_line as fn(&Line, usize, usize, &[PaintedLine]) -> ColoredLines,
        filter_colorized_polygon as fn(ColoredLines) -> ColoredLines,
        filter_painted_lines as fn(&Line, usize, usize, &[PaintedLine]) -> Vec<PaintedLine>,
        get_extents as fn(&[ColoredLines]) -> BoundingBox,
        to_lines as fn(&[ColoredLines]) -> ColoredLines,
        colored_points_to_polygon as fn(&[Vec<ColoredLine>]) -> Vec<Polygon>,
        cos_threshold2 as fn() -> f64,
        append_threshold2 as fn() -> f64,
    );
    let _ = (VoronoiDiagram::new(), bv::Point { x: 0i64, y: 0i64 });
}

// ---------------------------------------------------------------------------
// build_graph tests
// ---------------------------------------------------------------------------
//
// NOTE: the crate's `--lib` test target is pre-existingly broken (compile errors in
// unrelated modules), so these unit tests do not currently run under `cargo test --lib`.
// The equivalent coverage that DOES run lives in the integration test
// `tests/mms_build_graph.rs`.
#[cfg(test)]
mod build_graph_tests {
    use super::*;

    fn colored_line(a: Point, b: Point, color: i32, local_line_idx: i32) -> ColoredLine {
        let mut cl = ColoredLine::new(Line::new(a, b), color);
        cl.poly_idx = 0;
        cl.local_line_idx = local_line_idx;
        cl
    }

    // Closed CCW square, two adjacent sides colour 1 and two colour 2. The pipeline must
    // build a non-trivial graph and run to completion without panicking.
    #[test]
    fn build_graph_two_color_square() {
        let p0 = Point::new(-5_000_000, -5_000_000);
        let p1 = Point::new(5_000_000, -5_000_000);
        let p2 = Point::new(5_000_000, 5_000_000);
        let p3 = Point::new(-5_000_000, 5_000_000);

        let color_poly = vec![vec![
            colored_line(p0, p1, 1, 0),
            colored_line(p1, p2, 1, 1),
            colored_line(p2, p3, 2, 2),
            colored_line(p3, p0, 2, 3),
        ]];

        let mut graph = build_graph(0, &color_poly);
        assert_eq!(graph.all_border_points, 4);
        assert!(graph.nodes_count() >= 4);

        remove_multiple_edges_in_vertices(&mut graph, &color_poly);
        graph.remove_nodes_with_one_arc();

        let segments = extract_colored_segments(&graph, 2);
        assert_eq!(segments.len(), 3);

        let interior_arc = graph.arcs.iter().any(|a| a.r#type == ArcType::NonBorder);
        let any_segment = segments.iter().any(|bucket| !bucket.is_empty());
        assert!(interior_arc || any_segment);
    }
}
