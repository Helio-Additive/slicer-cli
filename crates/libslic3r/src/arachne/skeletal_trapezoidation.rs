//Copyright (c) 2021 Ultimaker B.V.
//CuraEngine is released under the terms of the AGPLv3 or higher.
//
//! Faithful 1:1 port of Arachne/SkeletalTrapezoidation.{hpp,cpp}
//!
//! C++ Reference:
//! - Arachne/SkeletalTrapezoidation.hpp
//! - Arachne/SkeletalTrapezoidation.cpp
//!
//! Main class of the dynamic beading strategies.
//!
//! The input polygon region is decomposed into trapezoids and represented as a
//! half-edge data-structure. We determine which edges are 'central' according to
//! the transitioning_angle of the beading strategy, and determine the bead count
//! for these central regions and apply them outward when generating toolpaths.
//!
//! Handle model: like `skeletal_trapezoidation_graph.rs`, the C++ `edge_t*` /
//! `node_t*` cross-references are `EdgePtr` / `NodePtr` handles into the graph's
//! arenas, dereferenced by indexing the graph (`self.graph[edge]`), and the
//! traversal logic is replayed verbatim on them.
//!
//! The Voronoi diagram: `construct_from_polygons` and what walks the diagram
//! (`make_node`, `transfer_edge`, `discretize`, `compute_point_cell_range`) are
//! written over `geometry::voronoi_utils::VdAccess`, the part of boost's diagram
//! interface they read. With `ARACHNE_VORONOI_PORT` (on unless `=0`) the diagram is
//! `Geometry::VoronoiDiagram` over the port of boost::polygon's builder
//! (`geometry::voronoi_diagram::boost_polygon::VoronoiDiagram`, with the issue
//! detection and the repair by rotation of Voronoi.cpp); with `=0` it is the
//! `boostvoronoi` crate's diagram, built without repair, as it was until R900.
//! Everything downstream of `construct_from_polygons` (transitioning + toolpath
//! generation, plus `separate_pointy_quad_end_nodes`) operates purely on the
//! already-built `graph` + `beading_strategy`.

use crate::libslic3r::PointRound;
use crate::arachne::beading_strategy::beading_strategy::{Beading, BeadingStrategy};
use crate::arachne::skeletal_trapezoidation_edge::{
    EdgeType, TransitionEnd, TransitionMiddle,
};
use crate::arachne::skeletal_trapezoidation_graph::{
    EdgePtr, NodePtr, SkeletalTrapezoidationGraph,
};
use crate::arachne::skeletal_trapezoidation_joint::BeadingPropagation;
use crate::arachne::utils::extrusion_junction::{ExtrusionJunction, LineJunctions};
use crate::arachne::utils::extrusion_line::{ExtrusionLine, VariableWidthLines};
use crate::arachne::skeletal_trapezoidation_graph::STHalfEdgeNode;
use crate::arachne::utils::linear_alg2d::is_inside_corner;
use crate::arachne::utils::polygons_point_index::PolygonsPointIndex;
use crate::arachne::utils::polygons_segment_index::PolygonsSegmentIndex;
use crate::boost_polygon_voronoi::{SOURCE_CATEGORY_SEGMENT_END_POINT, SOURCE_CATEGORY_SEGMENT_START_POINT, SOURCE_CATEGORY_SINGLE_POINT};
use crate::geometry::voronoi_diagram::VoronoiDiagram;
use crate::geometry::voronoi_utils::{compute_segment_cell_range, get_source_point, get_source_segment, VdAccess};
use crate::geometry::{perp, shorter_then, Line, Point, Polygons};
use crate::{scaled, Coord};
use parking_lot::RwLock;
use std::collections::BinaryHeap;
use std::sync::Arc;

// SkeletalTrapezoidation.cpp:22
// #define SKELETAL_TRAPEZOIDATION_BEAD_SEARCH_MAX 1000 //A limit to how long it'll
// keep searching for adjacent beads.
const SKELETAL_TRAPEZOIDATION_BEAD_SEARCH_MAX: Coord = 1000;

/// `scaled<coord_t>(mm)` — multiply by SCALING_FACTOR and round.
/// `crate::scaled` is not a `const fn`, so the `static constexpr` members below are
/// expressed as `const fn` for use in `const`-contexts.
fn scaled_c(mm: f64) -> Coord {
    // R803 — native `scaled<coord_t>(mm)` = `coord_t(mm / SCALING_FACTOR)`
    // (Point.hpp:540): DIVISION by the double 1e-5, then truncation. That is
    // one unit BELOW `mm * 1e5` for 0.5 (49999), 2.0 (199999), 0.02 (1999),
    // 0.005 (499), 0.01 (999) — see crate::scaled.
    (mm / crate::libslic3r::scaling_factor()) as Coord
}

// SkeletalTrapezoidation.hpp:70 static constexpr coord_t central_filter_dist = scaled<coord_t>(0.02);
#[inline]
fn central_filter_dist() -> Coord {
    scaled_c(0.02)
}
// SkeletalTrapezoidation.hpp:71 static constexpr coord_t snap_dist = scaled<coord_t>(0.02);
#[inline]
fn snap_dist() -> Coord {
    scaled_c(0.02)
}

// SkeletalTrapezoidation.hpp:145-153 struct TransitionMidRef
//
// References one transition along an edge which may contain multiple transitions.
// In C++ this holds `edge_t* edge` and a `std::list<TransitionMiddle>::iterator`.
// Here, the transition list is an `Arc<RwLock<Vec<TransitionMiddle>>>` reached via
// the edge's `getTransitions()`, so we hold the edge pointer plus the *index* into
// that vector (the analogue of the list iterator that the dissolve code erases).
#[derive(Clone)]
pub struct TransitionMidRef {
    // SkeletalTrapezoidation.hpp:147 edge_t* edge;
    pub edge: EdgePtr,
    // SkeletalTrapezoidation.hpp:148 std::list<TransitionMiddle>::iterator transition_it;
    pub transition_idx: usize,
}

impl TransitionMidRef {
    // SkeletalTrapezoidation.hpp:149-152
    pub fn new(edge: EdgePtr, transition_idx: usize) -> Self {
        Self {
            edge,
            transition_idx,
        }
    }
}

// SkeletalTrapezoidation.hpp:50 class SkeletalTrapezoidation
pub struct SkeletalTrapezoidation<'a> {
    // SkeletalTrapezoidation.hpp:63 bool enable_hole_compensation;
    pub enable_hole_compensation: bool,
    // SkeletalTrapezoidation.hpp:64 std::vector<int> hole_indices;
    pub hole_indices: Vec<i32>,
    // SkeletalTrapezoidation.hpp:65 double transitioning_angle;
    pub transitioning_angle: f64,
    // SkeletalTrapezoidation.hpp:66 coord_t discretization_step_size;
    pub discretization_step_size: Coord,
    // SkeletalTrapezoidation.hpp:67 coord_t transition_filter_dist;
    pub transition_filter_dist: Coord,
    // SkeletalTrapezoidation.hpp:68 coord_t allowed_filter_deviation;
    pub allowed_filter_deviation: Coord,
    // SkeletalTrapezoidation.hpp:69 coord_t beading_propagation_transition_dist;
    pub beading_propagation_transition_dist: Coord,

    // SkeletalTrapezoidation.hpp:81 const BeadingStrategy& beading_strategy;
    pub beading_strategy: &'a dyn BeadingStrategy,

    // SkeletalTrapezoidation.hpp:125 graph_t graph;
    pub graph: SkeletalTrapezoidationGraph,

    // SkeletalTrapezoidation.hpp:181 std::vector<VariableWidthLines>* p_generated_toolpaths;
    // The C++ member points at the caller's output vector while generateToolpaths runs.
    // Here the caller's vector itself is moved into this member for that time (swapped in
    // at SkeletalTrapezoidation.cpp:551 and back after generateSegments, line 592, the only
    // step that writes it), so the writers reach it without a pointer.
    p_generated_toolpaths: Vec<VariableWidthLines>,

    // SkeletalTrapezoidation.hpp:87-88, 174-175
    // using EdgeMap = ankerl::unordered_dense::map<const VD::edge_type *, edge_t *>;
    // using NodeMap = ankerl::unordered_dense::map<const VD::vertex_type *, node_t *>;
    // EdgeMap vd_edge_to_he_edge; NodeMap vd_node_to_he_node;
    //
    // The C++ keys are pointers into the diagram's vertex and edge vectors; here the key
    // is the index into the same vector. The C++ only ever looks a key up (`find`,
    // `emplace`, `operator[]`: SkeletalTrapezoidation.cpp:93, 98, 108, 113, 214, 476) and
    // never iterates either map, so the order a hash of pointers would give plays no part.
    // Populated by `construct_from_polygons` (the graph builder).
    vd_node_to_he_node: std::collections::HashMap<usize, NodePtr>,
    vd_edge_to_he_edge: std::collections::HashMap<usize, EdgePtr>,
}

impl<'a> SkeletalTrapezoidation<'a> {
    // SkeletalTrapezoidation.cpp:374-389
    // SkeletalTrapezoidation::SkeletalTrapezoidation(const Polygons& polys, const BeadingStrategy& beading_strategy, ...)
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        beading_strategy: &'a dyn BeadingStrategy,
        transitioning_angle: f64,
        discretization_step_size: Coord,
        transition_filter_dist: Coord,
        allowed_filter_deviation: Coord,
        beading_propagation_transition_dist: Coord,
        enable_hole_compensation: bool,
        hole_indices: Vec<i32>,
    ) -> Self {
        // NOTE: the C++ constructor body calls `constructFromPolygons(polys)`, which is
        // blocked on the boost VD layer (see module docs). The caller must build
        // `graph` via the (not-yet-ported) VD path before invoking `generate_toolpaths`.
        Self {
            // SkeletalTrapezoidation.cpp:379
            transitioning_angle,
            // SkeletalTrapezoidation.cpp:380
            discretization_step_size,
            // SkeletalTrapezoidation.cpp:381
            transition_filter_dist,
            // SkeletalTrapezoidation.cpp:382
            allowed_filter_deviation,
            // SkeletalTrapezoidation.cpp:383
            beading_propagation_transition_dist,
            // SkeletalTrapezoidation.cpp:384
            beading_strategy,
            // SkeletalTrapezoidation.cpp:385
            enable_hole_compensation,
            // SkeletalTrapezoidation.cpp:386
            hole_indices,
            graph: SkeletalTrapezoidationGraph::new(),
            p_generated_toolpaths: Vec::new(),
            vd_node_to_he_node: std::collections::HashMap::new(),
            vd_edge_to_he_edge: std::collections::HashMap::new(),
        }
    }

    // =====================================================================
    //    GRAPH CONSTRUCTION (VD -> half-edge graph)
    //
    // Faithful 1:1 port of SkeletalTrapezoidation.cpp:92-504 (makeNode,
    // transferEdge, discretize, computePointCellRange, constructFromPolygons),
    // The C++ keys its `vd_*_to_he_*` maps on boost::polygon VD pointers; here the key
    // is the index into the diagram's vertex/edge vector. The VD navigation
    // (`twin`/`next`/`vertex0`/`vertex1`/`cell`) goes through `VdAccess`, which both
    // diagrams implement (geometry/voronoi_utils.rs). The half-edge graph mutators
    // (`make_node`, `graph.make_rib`, `graph.nodes/edges` allocation) are unchanged
    // from C++.
    // =====================================================================

    // SkeletalTrapezoidation.cpp:91-105
    // SkeletalTrapezoidation::node_t &SkeletalTrapezoidation::makeNode(const VD::vertex_type &vd_node, Point p)
    //
    // `vd_node` is the vertex's index in the diagram (the map key).
    fn make_node(&mut self, vd_node: usize, p: Point) -> NodePtr {
        // SkeletalTrapezoidation.cpp:93
        if let Some(&node) = self.vd_node_to_he_node.get(&vd_node) {
            // SkeletalTrapezoidation.cpp:103 return *he_node_it->second;
            node
        } else {
            // SkeletalTrapezoidation.cpp:96 graph.nodes.emplace_front(SkeletalTrapezoidationJoint(), p);
            self.graph
                .nodes
                .push_front(STHalfEdgeNode::new(crate::arachne::skeletal_trapezoidation_joint::SkeletalTrapezoidationJoint::new(), p));
            // SkeletalTrapezoidation.cpp:97 node_t& node = graph.nodes.front();
            let node = self.graph.nodes.front().unwrap();
            // SkeletalTrapezoidation.cpp:98 vd_node_to_he_node.emplace(&vd_node, &node);
            self.vd_node_to_he_node.insert(vd_node, node);
            // SkeletalTrapezoidation.cpp:99 return node;
            node
        }
    }

    // SkeletalTrapezoidation.cpp:107-217
    // void SkeletalTrapezoidation::transferEdge(Point from, Point to, const VD::edge_type &vd_edge, edge_t *&prev_edge, Point &start_source_point, Point &end_source_point, const std::vector<Segment> &segments, const bool hole_compensation_flag)
    #[allow(clippy::too_many_arguments)]
    fn transfer_edge<D: VdAccess>(
        &mut self,
        diagram: &D,
        from: Point,
        to: Point,
        vd_edge: usize,
        prev_edge: &mut Option<EdgePtr>,
        start_source_point: Point,
        end_source_point: Point,
        segments: &[PolygonsSegmentIndex],
        hole_compensation_flag: bool,
    ) {
        // SkeletalTrapezoidation.cpp:108 auto he_edge_it = vd_edge_to_he_edge.find(vd_edge.twin());
        let vd_twin = diagram.edge_twin(vd_edge);
        let he_edge = self.vd_edge_to_he_edge.get(&vd_twin).copied();
        if let Some(source_twin) = he_edge {
            // SkeletalTrapezoidation.cpp:110-111 Twin segment(s) have already been made
            {
                // SkeletalTrapezoidation.cpp:114 auto end_node_it = vd_node_to_he_node.find(vd_edge.vertex1());
                let vd_v1 = diagram.edge_vertex1(vd_edge).unwrap();
                // SkeletalTrapezoidation.cpp:116 node_t* end_node = end_node_it->second;
                let end_node = *self.vd_node_to_he_node.get(&vd_v1).unwrap();
                // SkeletalTrapezoidation.cpp:117 for (edge_t* twin = source_twin; ; twin = twin->prev->twin->prev)
                let mut twin = Some(source_twin);
                loop {
                    // SkeletalTrapezoidation.cpp:119-124 if(!twin){ warning; continue; }
                    // (a None twin can only arise if the chain is malformed; the C++
                    //  `continue` re-loops on the same broken state — guard against an
                    //  infinite loop by breaking.)
                    let twin_p = match twin {
                        Some(t) => t,
                        None => {
                            log::warn!("Encountered a voronoi edge without twin.");
                            break;
                        }
                    };

                    // SkeletalTrapezoidation.cpp:126 graph.edges.emplace_front(SkeletalTrapezoidationEdge());
                    self.graph.edges.push_front(
                        crate::arachne::skeletal_trapezoidation_graph::STHalfEdge::new(
                            crate::arachne::skeletal_trapezoidation_edge::SkeletalTrapezoidationEdge::new(),
                        )
                    );
                    // SkeletalTrapezoidation.cpp:127 edge_t* edge = &graph.edges.front();
                    let edge = self.graph.edges.front().unwrap();
                    {
                        // SkeletalTrapezoidation.cpp:128 edge->from = twin->to;
                        self.graph[edge].from = self.graph[twin_p].to;
                        // SkeletalTrapezoidation.cpp:129 edge->to = twin->from;
                        self.graph[edge].to = self.graph[twin_p].from;
                        // SkeletalTrapezoidation.cpp:130 edge->twin = twin;
                        self.graph[edge].twin = Some(twin_p);
                    }
                    // SkeletalTrapezoidation.cpp:131 twin->twin = edge;
                    self.graph[twin_p].twin = Some(edge);
                    // SkeletalTrapezoidation.cpp:132 edge->from->incident_edge = edge;
                    let target = self.graph[edge].from.unwrap();
                    self.graph[target].incident_edge = Some(edge);
                    // SkeletalTrapezoidation.cpp:133 edge->data.setHoleCompensationFlag(hole_compensation_flag);
                    self.graph[edge].data.set_hole_compensation_flag(hole_compensation_flag);
                    // SkeletalTrapezoidation.cpp:134-138 if (prev_edge) { edge->prev = prev_edge; prev_edge->next = edge; }
                    if let Some(prev) = *prev_edge {
                        self.graph[edge].prev = Some(prev);
                        self.graph[prev].next = Some(edge);
                    }
                    // SkeletalTrapezoidation.cpp:140 prev_edge = edge;
                    *prev_edge = Some(edge);

                    // SkeletalTrapezoidation.cpp:142-145 if (prev_edge->to == end_node) return;
                    if self.graph[edge].to == Some(end_node) {
                        return;
                    }

                    // SkeletalTrapezoidation.cpp:147-151 if (!twin->prev || !twin->prev->twin || !twin->prev->twin->prev) { error; return; }
                    let twin_prev = self.graph[twin_p].prev;
                    let twin_prev_twin = twin_prev.and_then(|tp| self.graph[tp].twin);
                    let twin_prev_twin_prev = twin_prev_twin.and_then(|tpt| self.graph[tpt].prev);
                    if twin_prev.is_none() || twin_prev_twin.is_none() || twin_prev_twin_prev.is_none() {
                        log::error!("Discretized segment behaves oddly!");
                        return;
                    }

                    // SkeletalTrapezoidation.cpp:161 graph.makeRib(prev_edge, start_source_point, end_source_point, is_not_next_to_start_or_end);
                    let mut pe = edge;
                    self.graph.make_rib(&mut pe, start_source_point, end_source_point, false);
                    *prev_edge = Some(pe);

                    // SkeletalTrapezoidation.cpp:117 twin = twin->prev->twin->prev
                    twin = twin_prev_twin_prev;
                }
            }
        } else {
            // SkeletalTrapezoidation.cpp:162 Points discretized = discretize(vd_edge, segments);
            let discretized = self.discretize(diagram, vd_edge, segments);
            // R945 probe PA_VD (diagnostic only): the discretized edges of the calls `pa_vd_dump` dumps.
            let dd = PA_DISC_DUMP.with(|c| c.get());
            if dd > 0 {
                use std::fmt::Write as _;
                let mut o = format!(
                    "DSC {dd} {} {} {} n={}",
                    diagram.cell_contains_point(diagram.edge_cell(vd_edge)) as i32,
                    diagram.cell_contains_point(diagram.edge_cell(diagram.edge_twin(vd_edge))) as i32,
                    diagram.edge_is_secondary(vd_edge) as i32,
                    discretized.len()
                );
                for q in &discretized {
                    let _ = write!(o, " {},{}", q.x, q.y);
                }
                eprintln!("{o}");
            }
            if crate::probe_enabled("GBUILD") {
                gbuild_disc(discretized.len());
            }
            // SkeletalTrapezoidation.cpp:163-167 assert/warn discretized.size() >= 2
            debug_assert!(discretized.len() >= 2);
            if discretized.len() < 2 {
                log::warn!("Discretized Voronoi edge is degenerate.");
            }

            {
                // SkeletalTrapezoidation.cpp:169-173 assert/warn prev_edge->to
                // SkeletalTrapezoidation.cpp:174 node_t* v0 = (prev_edge)? prev_edge->to : &makeNode(*vd_edge.vertex0(), from);
                let mut v0: NodePtr = if let Some(prev) = *prev_edge {
                    self.graph[prev].to.unwrap()
                } else {
                    let vd_v0 = diagram.edge_vertex0(vd_edge).unwrap();
                    self.make_node(vd_v0, from)
                };
                // SkeletalTrapezoidation.cpp:175 Point p0 = discretized.front();
                // (p0 is only used by C++ to advance; we index discretized directly.)
                // SkeletalTrapezoidation.cpp:176 for (size_t p1_idx = 1; ...)
                for p1_idx in 1..discretized.len() {
                    // SkeletalTrapezoidation.cpp:178 Point p1 = discretized[p1_idx];
                    let p1 = discretized[p1_idx];
                    // SkeletalTrapezoidation.cpp:179-189 node_t* v1
                    let v1: NodePtr = if p1_idx < discretized.len() - 1 {
                        // SkeletalTrapezoidation.cpp:182-183 graph.nodes.emplace_front(..., p1); v1 = &graph.nodes.front();
                        self.graph.nodes.push_front(STHalfEdgeNode::new(
                            crate::arachne::skeletal_trapezoidation_joint::SkeletalTrapezoidationJoint::new(),
                            p1,
                        ));
                        self.graph.nodes.front().unwrap()
                    } else {
                        // SkeletalTrapezoidation.cpp:187 v1 = &makeNode(*vd_edge.vertex1(), to);
                        let vd_v1 = diagram.edge_vertex1(vd_edge).unwrap();
                        self.make_node(vd_v1, to)
                    };

                    // SkeletalTrapezoidation.cpp:191 graph.edges.emplace_front(SkeletalTrapezoidationEdge());
                    self.graph.edges.push_front(
                        crate::arachne::skeletal_trapezoidation_graph::STHalfEdge::new(
                            crate::arachne::skeletal_trapezoidation_edge::SkeletalTrapezoidationEdge::new(),
                        )
                    );
                    // SkeletalTrapezoidation.cpp:192 edge_t* edge = &graph.edges.front();
                    let edge = self.graph.edges.front().unwrap();
                    {
                        // SkeletalTrapezoidation.cpp:193 edge->from = v0;
                        self.graph[edge].from = Some(v0);
                        // SkeletalTrapezoidation.cpp:194 edge->to = v1;
                        self.graph[edge].to = Some(v1);
                    }
                    // SkeletalTrapezoidation.cpp:195 edge->from->incident_edge = edge;
                    self.graph[v0].incident_edge = Some(edge);
                    // SkeletalTrapezoidation.cpp:196 edge->data.setHoleCompensationFlag(hole_compensation_flag);
                    self.graph[edge].data.set_hole_compensation_flag(hole_compensation_flag);

                    // SkeletalTrapezoidation.cpp:198-202 if (prev_edge) { edge->prev = prev_edge; prev_edge->next = edge; }
                    if let Some(prev) = *prev_edge {
                        self.graph[edge].prev = Some(prev);
                        self.graph[prev].next = Some(edge);
                    }

                    // SkeletalTrapezoidation.cpp:204 prev_edge = edge;
                    *prev_edge = Some(edge);
                    // SkeletalTrapezoidation.cpp:205-206 p0 = p1; v0 = v1;
                    v0 = v1;

                    // SkeletalTrapezoidation.cpp:208-212 if (p1_idx < discretized.size() - 1) { makeRib }
                    if p1_idx < discretized.len() - 1 {
                        let mut pe = edge;
                        self.graph.make_rib(&mut pe, start_source_point, end_source_point, false);
                        *prev_edge = Some(pe);
                    }
                }
                // SkeletalTrapezoidation.cpp:214 assert(prev_edge);
                // SkeletalTrapezoidation.cpp:215 vd_edge_to_he_edge.emplace(&vd_edge, prev_edge);
                self.vd_edge_to_he_edge.insert(vd_edge, prev_edge.unwrap());
            }
        }
    }

    // SkeletalTrapezoidation.cpp:219-329
    // Points SkeletalTrapezoidation::discretize(const VD::edge_type& vd_edge, const std::vector<Segment>& segments)
    /// R803 DISC — wrapper that dumps every discretize() result for the
    /// AWST_SX-matched call (cpp twin prints the same line). Public for the native
    /// parity test (tests/skeletal_trapezoidation_construct_native_parity.rs).
    pub fn discretize<D: VdAccess>(
        &self,
        diagram: &D,
        vd_edge: usize,
        segments: &[PolygonsSegmentIndex],
    ) -> Vec<Point> {
        let r = self.discretize_inner(diagram, vd_edge, segments);
        if Self::awst_on_inner() {
            use std::fmt::Write as _;
            let lc = diagram.cell_contains_point(diagram.edge_cell(vd_edge));
            let rc = diagram.cell_contains_point(diagram.edge_cell(diagram.edge_twin(vd_edge)));
            let kind = if (!lc && !rc) || diagram.edge_is_secondary(vd_edge) { 0 } else if lc != rc { 1 } else { 2 };
            let mut o = format!("DISC kind={} n={}", kind, r.len());
            for q in &r { let _ = write!(o, " {},{}", q.x, q.y); }
            eprintln!("{o}");
        }
        r
    }

    fn discretize_inner<D: VdAccess>(
        &self,
        diagram: &D,
        vd_edge: usize,
        segments: &[PolygonsSegmentIndex],
    ) -> Vec<Point> {
        // SkeletalTrapezoidation.cpp:223 const VD::cell_type *left_cell = vd_edge.cell();
        let left_cell = diagram.edge_cell(vd_edge);
        // SkeletalTrapezoidation.cpp:224 const VD::cell_type *right_cell = vd_edge.twin()->cell();
        let right_cell = diagram.edge_cell(diagram.edge_twin(vd_edge));

        // SkeletalTrapezoidation.cpp:226 Point start = ...vertex0()...; SkeletalTrapezoidation.cpp:227 Point end = ...vertex1()...;
        let v0 = diagram.edge_vertex0(vd_edge).unwrap();
        let v1 = diagram.edge_vertex1(vd_edge).unwrap();
        let start = crate::geometry::voronoi_utils::to_point(diagram.vertex_x(v0), diagram.vertex_y(v0));
        let end = crate::geometry::voronoi_utils::to_point(diagram.vertex_x(v1), diagram.vertex_y(v1));

        // SkeletalTrapezoidation.cpp:229 bool point_left = left_cell->contains_point();
        let point_left = diagram.cell_contains_point(left_cell);
        // SkeletalTrapezoidation.cpp:230 bool point_right = right_cell->contains_point();
        let point_right = diagram.cell_contains_point(right_cell);
        let is_secondary = diagram.edge_is_secondary(vd_edge);

        // SkeletalTrapezoidation.cpp:231-234 if ((!point_left && !point_right) || vd_edge.is_secondary())
        if (!point_left && !point_right) || is_secondary {
            // SkeletalTrapezoidation.cpp:233 return Points({ start, end });
            vec![start, end]
        } else if point_left != point_right {
            // SkeletalTrapezoidation.cpp:235-241 parabolic edge between a point and a line.
            // SkeletalTrapezoidation.cpp:237 Point p = get_source_point(*(point_left ? left_cell : right_cell), ...);
            let p = get_source_point(diagram, if point_left { left_cell } else { right_cell }, segments);
            // SkeletalTrapezoidation.cpp:238 const Segment& s = get_source_segment(*(point_left ? right_cell : left_cell), ...);
            let s = get_source_segment(diagram, if point_left { right_cell } else { left_cell }, segments);
            // SkeletalTrapezoidation.cpp:239 return discretize_parabola(p, s, start, end, discretization_step_size, transitioning_angle);
            crate::geometry::voronoi_utils::discretize_parabola(
                p,
                s.from(),
                s.to(),
                start,
                end,
                self.discretization_step_size,
                // C++ `transitioning_angle` is `double`; the crate's
                // discretize_parabola takes `f32` (the C++ callee likewise narrows).
                self.transitioning_angle as f32,
            )
        } else {
            // SkeletalTrapezoidation.cpp:242-328 straight edge between two points.
            // SkeletalTrapezoidation.cpp:248 Point left_point = get_source_point(*left_cell, ...);
            let left_point = get_source_point(diagram, left_cell, segments);
            // SkeletalTrapezoidation.cpp:249 Point right_point = get_source_point(*right_cell, ...);
            let right_point = get_source_point(diagram, right_cell, segments);
            // SkeletalTrapezoidation.cpp:250 coord_t d = (right_point - left_point).cast<int64_t>().norm();
            let d = ((right_point - left_point).length()) as i64;
            // SkeletalTrapezoidation.cpp:251 Point middle = (left_point + right_point) / 2;
            let middle = Point::new((left_point.x + right_point.x) / 2, (left_point.y + right_point.y) / 2);
            // SkeletalTrapezoidation.cpp:252 Point x_axis_dir = perp(Point(right_point - left_point));
            let x_axis_dir = perp(right_point - left_point);
            // SkeletalTrapezoidation.cpp:253 coord_t x_axis_length = x_axis_dir.cast<int64_t>().norm();
            let x_axis_length = (x_axis_dir.length()) as i64;

            // SkeletalTrapezoidation.cpp:255-261 projected_x lambda
            let projected_x = |fromp: Point| -> i64 {
                let vec = fromp - middle;
                // coord_t x = vec.dot(x_axis_dir) / x_axis_length;
                (vec.x as i64 * x_axis_dir.x as i64 + vec.y as i64 * x_axis_dir.y as i64) / x_axis_length
            };

            // SkeletalTrapezoidation.cpp:263 coord_t start_x = projected_x(start);
            let start_x = projected_x(start);
            // SkeletalTrapezoidation.cpp:264 coord_t end_x = projected_x(end);
            let end_x = projected_x(end);

            // SkeletalTrapezoidation.cpp:267 float bound = 0.5 / tan((M_PI - transitioning_angle) * 0.5);
            let bound = 0.5 / ((std::f64::consts::PI - self.transitioning_angle) * 0.5).tan();
            // R945: faithful_gate ARACHNE_DISCRETIZE_BOUND_F32 (on unless `=0`). `bound` is a `float`
            // at the pin, so `- int64_t(d) * bound` is `float(-d) * bound` in single precision,
            // truncated to int64 (SkeletalTrapezoidation.cpp:267-269). With `=0` the products are
            // taken in double with the unrounded bound, the arm until R944.
            let (mut marking_start_x, mut marking_end_x) = if crate::faithful_gate("ARACHNE_DISCRETIZE_BOUND_F32") {
                let bound_f = bound as f32;
                // SkeletalTrapezoidation.cpp:268 int64_t marking_start_x = - int64_t(d) * bound;
                // SkeletalTrapezoidation.cpp:269 int64_t marking_end_x = int64_t(d) * bound;
                (((-d) as f32 * bound_f) as i64, ((d as f32) * bound_f) as i64)
            } else {
                // SkeletalTrapezoidation.cpp:268 int64_t marking_start_x = - int64_t(d) * bound;
                // SkeletalTrapezoidation.cpp:269 int64_t marking_end_x = int64_t(d) * bound;
                ((-(d as f64) * bound) as i64, ((d as f64) * bound) as i64)
            };

            // SkeletalTrapezoidation.cpp:275-276
            // Point marking_start = middle + (x_axis_dir * marking_start_x / x_axis_length).cast<coord_t>();
            let mut marking_start = Point::new(
                middle.x + (x_axis_dir.x as i64 * marking_start_x / x_axis_length),
                middle.y + (x_axis_dir.y as i64 * marking_start_x / x_axis_length),
            );
            // Point marking_end = middle + (x_axis_dir * marking_end_x / x_axis_length).cast<coord_t>();
            let mut marking_end = Point::new(
                middle.x + (x_axis_dir.x as i64 * marking_end_x / x_axis_length),
                middle.y + (x_axis_dir.y as i64 * marking_end_x / x_axis_length),
            );
            // SkeletalTrapezoidation.cpp:277 int64_t direction = 1;
            let mut direction: i64 = 1;

            // SkeletalTrapezoidation.cpp:279-284 if (start_x > end_x) { direction = -1; swap... }
            if start_x > end_x {
                direction = -1;
                std::mem::swap(&mut marking_start, &mut marking_end);
                std::mem::swap(&mut marking_start_x, &mut marking_end_x);
            }

            // SkeletalTrapezoidation.cpp:287-289 Point a = start; Point b = end; Points ret; ret.emplace_back(a);
            let a = start;
            let b = end;
            let mut ret: Vec<Point> = Vec::new();
            ret.push(a);

            // SkeletalTrapezoidation.cpp:292-293
            let mut add_marking_start = marking_start_x * direction > start_x * direction;
            let mut add_marking_end = marking_end_x * direction > start_x * direction;

            // SkeletalTrapezoidation.cpp:296 Point ab = b - a;
            let ab = b - a;
            // SkeletalTrapezoidation.cpp:297 coord_t ab_size = ab.cast<int64_t>().norm();
            let ab_size = (ab.length()) as i64;
            // SkeletalTrapezoidation.cpp:298 coord_t step_count = (ab_size + discretization_step_size / 2) / discretization_step_size;
            let mut step_count = (ab_size + self.discretization_step_size / 2) / self.discretization_step_size;
            // SkeletalTrapezoidation.cpp:299-302 if (step_count % 2 == 1) step_count++;
            if step_count % 2 == 1 {
                step_count += 1;
            }
            // SkeletalTrapezoidation.cpp:303-318
            for step in 1..step_count {
                // SkeletalTrapezoidation.cpp:305 Point here = a + (ab * step / step_count).cast<coord_t>();
                let here = Point::new(
                    a.x + (ab.x as i64 * step / step_count),
                    a.y + (ab.y as i64 * step / step_count),
                );
                // SkeletalTrapezoidation.cpp:306 coord_t x_here = projected_x(here);
                let x_here = projected_x(here);
                // SkeletalTrapezoidation.cpp:307-311
                if add_marking_start && marking_start_x * direction < x_here * direction {
                    ret.push(marking_start);
                    add_marking_start = false;
                }
                // SkeletalTrapezoidation.cpp:312-316
                if add_marking_end && marking_end_x * direction < x_here * direction {
                    ret.push(marking_end);
                    add_marking_end = false;
                }
                // SkeletalTrapezoidation.cpp:317 ret.emplace_back(here);
                ret.push(here);
            }
            // SkeletalTrapezoidation.cpp:319-322 if (add_marking_end && marking_end_x*direction < end_x*direction) ret.emplace_back(marking_end);
            if add_marking_end && marking_end_x * direction < end_x * direction {
                ret.push(marking_end);
            }
            // SkeletalTrapezoidation.cpp:323 ret.emplace_back(b);
            ret.push(b);
            // SkeletalTrapezoidation.cpp:324 return ret;
            ret
        }
    }

    // SkeletalTrapezoidation.cpp:330-371
    // bool SkeletalTrapezoidation::computePointCellRange(const VD::cell_type &cell, Point &start_source_point, Point &end_source_point, const VD::edge_type *&starting_vd_edge, const VD::edge_type *&ending_vd_edge, const std::vector<Segment> &segments)
    //
    // Returns `Some((start_source_point, end_source_point, starting_vd_edge, ending_vd_edge))`
    // when the cell should be copied, `None` otherwise (the C++ `return false`).
    fn compute_point_cell_range<D: VdAccess>(
        &self,
        diagram: &D,
        cell: usize,
        segments: &[PolygonsSegmentIndex],
    ) -> Option<(Point, Point, usize, usize)> {
        // SkeletalTrapezoidation.cpp:331-332 if (cell.incident_edge()->is_infinite()) return false;
        let incident_edge = diagram.cell_incident_edge(cell).unwrap();
        if diagram.edge_is_infinite(incident_edge) {
            return None;
        }

        // SkeletalTrapezoidation.cpp:338-341 If incident_edge->vertex0() doesn't fit in Vec2i64, bail.
        let inc_v0 = diagram.edge_vertex0(incident_edge).unwrap();
        let (inc_v0_x, inc_v0_y) = (diagram.vertex_x(inc_v0), diagram.vertex_y(inc_v0));
        if inc_v0_x >= i64::MAX as f64
            || inc_v0_x <= i64::MIN as f64
            || inc_v0_y >= i64::MAX as f64
            || inc_v0_y <= i64::MIN as f64
        {
            return None;
        }

        // SkeletalTrapezoidation.cpp:343 const Point source_point = get_source_point(cell, ...);
        let source_point = get_source_point(diagram, cell, segments);
        // SkeletalTrapezoidation.cpp:344 const PolygonsPointIndex source_point_index = get_source_point_index(cell, ...);
        let source_point_index = get_source_point_index(diagram, cell, segments);
        // SkeletalTrapezoidation.cpp:345 Vec2i64 some_point = to_point(cell.incident_edge()->vertex0());
        let mut some_point = (inc_v0_x.round() as i64, inc_v0_y.round() as i64);
        // SkeletalTrapezoidation.cpp:346-347 if (some_point == source_point) some_point = to_point(cell.incident_edge()->vertex1());
        if some_point == (source_point.x, source_point.y) {
            let inc_v1 = diagram.edge_vertex1(incident_edge).unwrap();
            some_point = (diagram.vertex_x(inc_v1).round() as i64, diagram.vertex_y(inc_v1).round() as i64);
        }

        // SkeletalTrapezoidation.cpp:352-353
        // if (!LinearAlg2D::isInsideCorner(source_point_index.prev().p(), source_point_index.p(), source_point_index.next().p(), some_point)) return false;
        if !is_inside_corner(
            source_point_index.prev().p(),
            source_point_index.p(),
            source_point_index.next().p(),
            Point::new(some_point.0, some_point.1),
        ) {
            return None;
        }

        // SkeletalTrapezoidation.cpp:355 const VD::edge_type* vd_edge = cell.incident_edge();
        let mut starting_vd_edge: Option<usize> = None;
        let mut ending_vd_edge: Option<usize> = None;
        let mut start_source_point = Point::new(0, 0);
        let mut end_source_point = Point::new(0, 0);
        let mut vd_edge = incident_edge;
        // SkeletalTrapezoidation.cpp:356-368 do { ... } while (vd_edge = vd_edge->next(), vd_edge != cell.incident_edge());
        loop {
            // SkeletalTrapezoidation.cpp:359 if (Vec2i64 p1 = to_point(vd_edge->vertex1()); p1 == source_point)
            let v1 = diagram.edge_vertex1(vd_edge).unwrap();
            let p1 = (diagram.vertex_x(v1).round() as i64, diagram.vertex_y(v1).round() as i64);
            if p1 == (source_point.x, source_point.y) {
                // SkeletalTrapezoidation.cpp:360-363
                start_source_point = source_point;
                end_source_point = source_point;
                starting_vd_edge = Some(diagram.edge_next(vd_edge));
                ending_vd_edge = Some(vd_edge);
            }
            // SkeletalTrapezoidation.cpp:368 while (vd_edge = vd_edge->next(), vd_edge != cell.incident_edge());
            vd_edge = diagram.edge_next(vd_edge);
            if vd_edge == incident_edge {
                break;
            }
        }
        // SkeletalTrapezoidation.cpp:369-370 assert(starting_vd_edge && ending_vd_edge); assert(starting_vd_edge != ending_vd_edge);
        let s = starting_vd_edge?;
        let e = ending_vd_edge?;
        debug_assert!(s != e);
        // SkeletalTrapezoidation.cpp:371 return true;
        Some((start_source_point, end_source_point, s, e))
    }

    // SkeletalTrapezoidation.cpp:391-504
    // void SkeletalTrapezoidation::constructFromPolygons(const Polygons& polys)
    pub fn construct_from_polygons(&mut self, polys: &Polygons) {
        // ARACHNE_VORONOI_PORT (on unless `=0`): the diagram is `Geometry::VoronoiDiagram`
        // over the port of boost::polygon's builder, as the C++ has it; `=0` is the
        // `boostvoronoi` crate's diagram, the engine's output until R900.
        self.construct_from_polygons_with(polys, crate::faithful_gate("ARACHNE_VORONOI_PORT"));
    }

    /// `construct_from_polygons` over the diagram `voronoi_port` names: the port of
    /// boost::polygon's builder behind `Geometry::VoronoiDiagram` (`true`), or the
    /// `boostvoronoi` crate's diagram (`false`). The engine goes through
    /// `construct_from_polygons`; the choice is a parameter so that a test can run both
    /// in one process.
    pub fn construct_from_polygons_with(&mut self, polys: &Polygons, voronoi_port: bool) {
        use std::collections::HashSet;

        // SkeletalTrapezoidation.cpp:397 std::set<int> hole_indices_(...);
        let hole_indices_: HashSet<i32> = self.hole_indices.iter().copied().collect();

        // SkeletalTrapezoidation.cpp:416-417 vd_edge_to_he_edge.clear(); vd_node_to_he_node.clear();
        self.vd_edge_to_he_edge.clear();
        self.vd_node_to_he_node.clear();

        // SkeletalTrapezoidation.cpp:419-422 std::vector<Segment> segments; for poly,point: segments.emplace_back(&polys, poly_idx, point_idx);
        // Build the parallel (`Line` for VD construction) + (`PolygonsSegmentIndex`
        // for source lookup) arrays in identical order so cell.source_index() maps
        // to the right segment (the crate's VD is built from `&[Line]`).
        // R803 AWVIN — the exact Voronoi input rings for the AWST_SX-matched
        // call, in examples/voronoi_ab.rs format ("TAG i s x,y;x,y;...").
        if Self::awst_on_inner() {
            for (i, poly) in polys.iter().enumerate() {
                let pts: Vec<String> = poly.points.iter().map(|q| format!("{},{}", q.x(), q.y())).collect();
                eprintln!("AWVIN {} - {}", i, pts.join(";"));
            }
        }
        let mut segments: Vec<PolygonsSegmentIndex> = Vec::new();
        let mut lines: Vec<Line> = Vec::new();
        for poly_idx in 0..polys.len() {
            for point_idx in 0..polys[poly_idx].points.len() {
                let seg = PolygonsSegmentIndex::with_indices(polys, poly_idx, point_idx);
                lines.push(Line::new(seg.from(), seg.to()));
                segments.push(seg);
            }
        }

        // SkeletalTrapezoidation.cpp:423-424 VD voronoi_diagram; voronoi_diagram.construct_voronoi(segments.cbegin(), segments.cend());
        // `VD` is `Geometry::VoronoiDiagram` (SkeletalTrapezoidation.hpp:29) and the call
        // leaves `try_to_repair_if_needed` at its default, `true` (Voronoi.hpp:84): boost's
        // builder, then `detect_known_issues` and, on an issue, the repair by rotation
        // (Voronoi.cpp:20-75).
        if voronoi_port {
            let mut voronoi_diagram = crate::geometry::voronoi_diagram::boost_polygon::VoronoiDiagram::new();
            voronoi_diagram.construct_voronoi(&segments, true);
            if !voronoi_diagram.is_valid() && crate::engine::engine().invalid_voronoi_diagram_has_no_walls() {
                return;
            }
            Self::pa_vd_dump(polys, &voronoi_diagram);
            self.construct_from_voronoi_diagram(voronoi_diagram.diagram(), polys, &segments, &hole_indices_);
            PA_DISC_DUMP.with(|cc| cc.set(0));
        } else {
            // The `boostvoronoi` crate's diagram, built from the segments without detection
            // or repair.
            crate::geometry::voronoi_diagram::bv_reach_probe("arachne::SkeletalTrapezoidation (voronoi_port off)");
            let mut vd = VoronoiDiagram::new();
            if vd.construct_voronoi(&lines, false).is_err() {
                return;
            }
            self.construct_from_voronoi_diagram(vd.diagram(), polys, &segments, &hole_indices_);
        }

        // CONV (R590): three edge counts decide whether the 1.25x density gap comes
        // from CREATING fewer half-edges or REMOVING more. Creation is transfer_edge
        // plus make_rib (2 EXTRA_VD edges per call); removal is collapse_small_edges.
        if crate::probe_enabled("CONV") {
            conv_stage(0, self.graph.edges.len(), self.graph.nodes.len());
        }

        // SkeletalTrapezoidation.cpp:507 separatePointyQuadEndNodes();
        if Self::awst_on_inner() {
            self.tbarach_dump("cA");
        }
        self.separate_pointy_quad_end_nodes();
        if Self::awst_on_inner() {
            self.tbarach_dump("cB");
        }
        if crate::probe_enabled("CONV") {
            conv_stage(1, self.graph.edges.len(), self.graph.nodes.len());
        }

        // SkeletalTrapezoidation.cpp:509 graph.collapseSmallEdges();
        //
        // R590: C++ has TWO distinct snap distances and this port conflated them.
        // `SkeletalTrapezoidation::snap_dist` (hpp:71) is scaled<coord_t>(0.02) =
        // 2000 and is used ONLY for transition ends -- "Only used to determine
        // whether a transition really needs to insert an extra edge". The collapse
        // uses a SEPARATE parameter, `collapseSmallEdges(coord_t snap_dist = 5)`
        // (SkeletalTrapezoidationGraph.hpp:84), and C++ calls it with NO argument,
        // i.e. 5. Passing SNAP_DIST here made our snap distance 400x C++'s, which
        // is why collapse kept only 67.7% of our edges against C++'s 77.8% and left
        // our skeletal graph ~25% sparser (R588/R589).
        let collapse_snap_dist = if crate::faithful_gate("ARACHNE_COLLAPSE_SNAP_5") {
            5
        } else {
            snap_dist()
        };
        self.graph.collapse_small_edges(collapse_snap_dist);
        if Self::awst_on_inner() {
            self.tbarach_dump("c0");
        }
        if crate::probe_enabled("CONV") {
            conv_stage(2, self.graph.edges.len(), self.graph.nodes.len());
        }

        // SkeletalTrapezoidation.cpp:513-515 for (edge_t& edge : graph.edges) if (!edge.prev) edge.from->incident_edge = &edge;
        {
            let edges: Vec<EdgePtr> = self
                .graph
                .edges
                .iter()
                .collect();
            for edge in edges {
                if self.graph[edge].prev.is_none() {
                    let target = self.graph[edge].from.unwrap();
                    self.graph[target].incident_edge = Some(edge);
                }
            }
        }
    }

    // SkeletalTrapezoidation.cpp:434-490, the loop of constructFromPolygons over the
    // diagram's cells: `for (const VD::cell_type &cell : voronoi_diagram.cells())`.
    // It is a function of its own so that it can be written once for both diagrams.
    fn construct_from_voronoi_diagram<D: VdAccess>(
        &mut self,
        diagram: &D,
        polys: &Polygons,
        segments: &[PolygonsSegmentIndex],
        hole_indices_: &std::collections::HashSet<i32>,
    ) {
        // GBUILD (R589): bracket where the 1.25x graph density (R588) appears --
        // Voronoi INPUT (one segment per polygon point) versus raw Voronoi OUTPUT
        // before any filtering. If the input already differs the cause is upstream
        // outline discretisation, not the skeleton.
        if crate::probe_enabled("GBUILD") {
            gbuild_tick(
                polys.len(),
                segments.len(),
                diagram.num_vertices(),
                diagram.num_edges(),
                diagram.num_cells(),
            );
        }

        // SkeletalTrapezoidation.cpp:443 for (const VD::cell_type &cell : voronoi_diagram.cells())
        for cell in 0..diagram.num_cells() {
            if crate::probe_enabled("CONV") {
                conv_cell(diagram.cell_incident_edge(cell).is_none());
            }
            // SkeletalTrapezoidation.cpp:444-445 if (!cell.incident_edge()) continue;
            if diagram.cell_incident_edge(cell).is_none() {
                continue;
            }

            // SkeletalTrapezoidation.cpp:447-450 local vars
            let start_source_point;
            let end_source_point;
            let starting_voronoi_edge;
            let ending_voronoi_edge;

            // SkeletalTrapezoidation.cpp:452 bool apply_hole_compensation = this->enable_hole_compensation;
            let mut apply_hole_compensation = self.enable_hole_compensation;

            // SkeletalTrapezoidation.cpp:454-475 if (cell.contains_point()) { ... } else { ... }
            if diagram.cell_contains_point(cell) {
                // SkeletalTrapezoidation.cpp:455-457 if (!computePointCellRange(...)) continue;
                match self.compute_point_cell_range(diagram, cell, segments) {
                    Some((ssp, esp, s, e)) => {
                        start_source_point = ssp;
                        end_source_point = esp;
                        starting_voronoi_edge = Some(s);
                        ending_voronoi_edge = Some(e);
                    }
                    None => continue,
                }
                // SkeletalTrapezoidation.cpp:459-460
                // const PolygonsPointIndex source_point_idx = get_source_point_index(cell, ...);
                // apply_hole_compensation &= hole_indices_.find(source_point_idx.poly_idx) != end();
                let source_point_idx = get_source_point_index(diagram, cell, segments);
                apply_hole_compensation &= hole_indices_.contains(&(source_point_idx.poly_idx as i32));
            } else {
                // SkeletalTrapezoidation.cpp:462 assert(cell.contains_segment());
                debug_assert!(diagram.cell_contains_segment(cell));
                // SkeletalTrapezoidation.cpp:463 SegmentCellRange cell_range = compute_segment_cell_range(cell, ...);
                let cell_range = compute_segment_cell_range(diagram, cell, segments);
                // SkeletalTrapezoidation.cpp:464 assert(cell_range.is_valid());
                debug_assert!(cell_range.is_valid());
                // SkeletalTrapezoidation.cpp:465-468
                start_source_point = cell_range.segment_start_point;
                end_source_point = cell_range.segment_end_point;
                starting_voronoi_edge = cell_range.edge_begin;
                ending_voronoi_edge = cell_range.edge_end;

                // SkeletalTrapezoidation.cpp:470-471
                // const Segment& source_segment = get_source_segment(cell, ...);
                // apply_hole_compensation &= hole_indices_.find(source_segment.poly_idx) != end();
                let source_segment = get_source_segment(diagram, cell, segments);
                apply_hole_compensation &= hole_indices_.contains(&(source_segment.poly_idx() as i32));
            }

            // SkeletalTrapezoidation.cpp:477-481 if (!starting_voronoi_edge || !ending_voronoi_edge) { assert(false); continue; }
            let (starting_voronoi_edge, ending_voronoi_edge) =
                match (starting_voronoi_edge, ending_voronoi_edge) {
                    (Some(s), Some(e)) => (s, e),
                    _ => continue,
                };

            // SkeletalTrapezoidation.cpp:484-487 Copy start to end edge to graph
            let mut prev_edge: Option<EdgePtr> = None;
            // SkeletalTrapezoidation.cpp:486 transferEdge(start_source_point, to_point(starting_voronoi_edge->vertex1()), *starting_voronoi_edge, prev_edge, ...);
            let s_v1 = diagram.edge_vertex1(starting_voronoi_edge).unwrap();
            let s_v1_pt = crate::geometry::voronoi_utils::to_point(diagram.vertex_x(s_v1), diagram.vertex_y(s_v1));
            self.transfer_edge(
                diagram,
                start_source_point,
                s_v1_pt,
                starting_voronoi_edge,
                &mut prev_edge,
                start_source_point,
                end_source_point,
                segments,
                apply_hole_compensation,
            );
            {
                // SkeletalTrapezoidation.cpp:487 node_t* starting_node = vd_node_to_he_node[starting_voronoi_edge->vertex0()];
                let s_v0 = diagram.edge_vertex0(starting_voronoi_edge).unwrap();
                let starting_node = *self.vd_node_to_he_node.get(&s_v0).unwrap();
                // SkeletalTrapezoidation.cpp:488 starting_node->data.distance_to_boundary = 0;
                self.graph[starting_node].data.distance_to_boundary = 0;
            }

            // SkeletalTrapezoidation.cpp:490-491 makeRib(prev_edge, start_source_point, end_source_point, true);
            {
                let mut pe = prev_edge.unwrap();
                self.graph.make_rib(&mut pe, start_source_point, end_source_point, true);
                prev_edge = Some(pe);
            }
            // SkeletalTrapezoidation.cpp:492-498 for (vd_edge = starting->next(); vd_edge != ending; vd_edge = vd_edge->next())
            let mut vd_edge = diagram.edge_next(starting_voronoi_edge);
            while vd_edge != ending_voronoi_edge {
                // SkeletalTrapezoidation.cpp:496-497
                let ve_v0 = diagram.edge_vertex0(vd_edge).unwrap();
                let ve_v1 = diagram.edge_vertex1(vd_edge).unwrap();
                let v1pt = crate::geometry::voronoi_utils::to_point(diagram.vertex_x(ve_v0), diagram.vertex_y(ve_v0));
                let v2pt = crate::geometry::voronoi_utils::to_point(diagram.vertex_x(ve_v1), diagram.vertex_y(ve_v1));
                self.transfer_edge(
                    diagram,
                    v1pt,
                    v2pt,
                    vd_edge,
                    &mut prev_edge,
                    start_source_point,
                    end_source_point,
                    segments,
                    apply_hole_compensation,
                );
                // SkeletalTrapezoidation.cpp:498 makeRib(prev_edge, ..., vd_edge->next() == ending_voronoi_edge);
                let next_is_ending = diagram.edge_next(vd_edge) == ending_voronoi_edge;
                {
                    let mut pe = prev_edge.unwrap();
                    self.graph.make_rib(&mut pe, start_source_point, end_source_point, next_is_ending);
                    prev_edge = Some(pe);
                }
                vd_edge = diagram.edge_next(vd_edge);
            }

            // SkeletalTrapezoidation.cpp:500-501 transferEdge(to_point(ending->vertex0()), end_source_point, *ending, ...);
            let e_v0 = diagram.edge_vertex0(ending_voronoi_edge).unwrap();
            let e_v0_pt = crate::geometry::voronoi_utils::to_point(diagram.vertex_x(e_v0), diagram.vertex_y(e_v0));
            self.transfer_edge(
                diagram,
                e_v0_pt,
                end_source_point,
                ending_voronoi_edge,
                &mut prev_edge,
                start_source_point,
                end_source_point,
                segments,
                apply_hole_compensation,
            );
            // SkeletalTrapezoidation.cpp:501 prev_edge->to->data.distance_to_boundary = 0;
            {
                let target = self.graph[prev_edge.unwrap()].to.unwrap();
                self.graph[target].data.distance_to_boundary = 0;
            }
        }
    }

    // SkeletalTrapezoidation.cpp:510-533
    // void SkeletalTrapezoidation::separatePointyQuadEndNodes()
    pub fn separate_pointy_quad_end_nodes(&mut self) {
        {
            // SkeletalTrapezoidation.cpp:512 NodeSet visited_nodes;
            let mut visited_nodes: std::collections::HashSet<NodePtr> =
                std::collections::HashSet::new();
            // SkeletalTrapezoidation.cpp:513 for (edge_t& edge : graph.edges)
            //
            // The body may `nodes.emplace_back(...)` (line 526) which appends to the same
            // list; collecting the quad-start edge pointers up front then iterating
            // reproduces the C++ traversal order without invalidating an in-flight
            // iterator (walking the list itself would borrow `self.graph`).
            let edges: Vec<EdgePtr> = self
                .graph
                .edges
                .iter()
                .collect();
            for edge in edges {
                // SkeletalTrapezoidation.cpp:515 if (edge.prev)
                if self.graph[edge].prev.is_some() {
                    // SkeletalTrapezoidation.cpp:517 continue;
                    continue;
                }
                // SkeletalTrapezoidation.cpp:519 edge_t* quad_start = &edge;
                let quad_start = edge;
                let quad_start_from = self.graph[quad_start].from.unwrap();
                // SkeletalTrapezoidation.cpp:520 if (visited_nodes.find(quad_start->from) == visited_nodes.end())
                if !visited_nodes.contains(&(quad_start_from)) {
                    // SkeletalTrapezoidation.cpp:522 visited_nodes.emplace(quad_start->from);
                    visited_nodes.insert(quad_start_from);
                } else {
                    // SkeletalTrapezoidation.cpp:524-531 Needs to be duplicated
                    // SkeletalTrapezoidation.cpp:526 graph.nodes.emplace_back(*quad_start->from);
                    let dup = self.graph.st_node(quad_start_from).clone_node();
                    self.graph.nodes.push_back(dup);
                    // SkeletalTrapezoidation.cpp:527 node_t* new_node = &graph.nodes.back();
                    let new_node = self.graph.nodes.back().unwrap();
                    // SkeletalTrapezoidation.cpp:528 new_node->incident_edge = quad_start;
                    self.graph[new_node].incident_edge = Some(quad_start);
                    // SkeletalTrapezoidation.cpp:529 quad_start->from = new_node;
                    self.graph[quad_start].from = Some(new_node);
                    // SkeletalTrapezoidation.cpp:530 quad_start->twin->to = new_node;
                    let target = self.graph[quad_start].twin.unwrap();
                    self.graph[target].to = Some(new_node);
                }
            }
        }
    }

    //
    // ^^^^^^^^^^^^^^^^^^^^^
    //    INITIALIZATION
    // =====================
    //
    // =====================
    //    TRANSTISIONING
    // vvvvvvvvvvvvvvvvvvvvv
    //

    // SkeletalTrapezoidation.cpp:545-601
    // void SkeletalTrapezoidation::generateToolpaths(std::vector<VariableWidthLines>& generated_toolpaths, bool filter_outermost_central_edges)
    pub fn generate_toolpaths(
        &mut self,
        generated_toolpaths: &mut Vec<VariableWidthLines>,
        filter_outermost_central_edges: bool,
    ) {
        // SkeletalTrapezoidation.cpp:551 p_generated_toolpaths = &generated_toolpaths;
        std::mem::swap(&mut self.p_generated_toolpaths, generated_toolpaths);

        self.pa_st("pa_st0");
        // SkeletalTrapezoidation.cpp:553 updateIsCentral();
        self.update_is_central();
        self.central_census("0 after updateIsCentral");
        // R773 TBARACH — dump the (deterministic) 72-node surface's full graph
        // state after key stages, mirroring the cpp probe.
        let tbarach = Self::awst_on_inner() || crate::probe_enabled("TBARACH")
            && self
                .graph
                .nodes
                .values()
                .any(|n| n.base.p.x == 1062038 && n.base.p.y == 857217)
            && {
                use std::sync::atomic::{AtomicBool, Ordering};
                static ONCE: AtomicBool = AtomicBool::new(false);
                !ONCE.swap(true, Ordering::Relaxed)
            };
        if tbarach {
            self.tbarach_dump("s0");
        }

        // SkeletalTrapezoidation.cpp:559 filterCentral(central_filter_dist);
        self.filter_central(central_filter_dist());
        self.central_census("1 after filterCentral");

        // SkeletalTrapezoidation.cpp:565 if (filter_outermost_central_edges)
        if filter_outermost_central_edges {
            // SkeletalTrapezoidation.cpp:566 filterOuterCentral();
            self.filter_outer_central();
        }

        // SkeletalTrapezoidation.cpp:568 updateBeadCount();
        self.update_bead_count();
        self.central_census("2 after updateBeadCount");
        if tbarach {
            self.tbarach_dump("s2");
        }

        // SkeletalTrapezoidation.cpp:574 filterNoncentralRegions();
        self.filter_noncentral_regions(());
        self.central_census("3 after filterNoncentralRegions");
        if tbarach {
            self.tbarach_dump("s3");
        }

        // SkeletalTrapezoidation.cpp:580 generateTransitioningRibs();
        self.generate_transitioning_ribs();
        self.pa_st("pa_st4");
        self.central_census("4 after generateTransitioningRibs");
        if tbarach {
            self.tbarach_dump("s4");
        }

        // SkeletalTrapezoidation.cpp:586 generateExtraRibs();
        self.generate_extra_ribs();
        self.pa_st("pa_st5");
        if tbarach {
            self.tbarach_dump("s5");
        }

        // SkeletalTrapezoidation.cpp:592 generateSegments();
        self.generate_segments();
        // The caller's vector goes back to the caller (see `p_generated_toolpaths`).
        std::mem::swap(&mut self.p_generated_toolpaths, generated_toolpaths);

        // LINEPROBE2 (R573) — per-ASSEMBLED-LINE width variety, measured here
        // because the beading is out of scope at every assembly point
        // (add_toolpath_segment receives only junctions). This is the earliest
        // per-loop measurement possible without tagging ExtrusionJunction.
        if crate::probe_enabled("LINEPROBE2") {
            use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
            static LINES: AtomicU64 = AtomicU64::new(0);
            static JUNCS: AtomicU64 = AtomicU64::new(0);
            static DISTINCT: AtomicU64 = AtomicU64::new(0);
            static FLAT: AtomicU64 = AtomicU64::new(0);
            static CHANGES: AtomicU64 = AtomicU64::new(0);
            static O_LINES: AtomicU64 = AtomicU64::new(0);
            static O_JUNCS: AtomicU64 = AtomicU64::new(0);
            static O_DISTINCT: AtomicU64 = AtomicU64::new(0);
            static O_FLAT: AtomicU64 = AtomicU64::new(0);
            static O_CHANGES: AtomicU64 = AtomicU64::new(0);
            // R584: decompose the outer-wall width changes by MECHANISM. Within one
            // graph edge every junction draws from a single beading (edge->to's)
            // with junction_idx descending, so a change between consecutive
            // junctions is either an index step or the SAME index resolving to a
            // different beading on the next edge. R583 put the 1.378x change-density
            // gap at birth here; this says which mechanism supplies it.
            static M_PAIRS: AtomicU64 = AtomicU64::new(0);
            static M_CH_IDX: AtomicU64 = AtomicU64::new(0);
            static M_CH_BEAD: AtomicU64 = AtomicU64::new(0);
            static M_IDX_SAME_W: AtomicU64 = AtomicU64::new(0);
            for (inset, lines) in generated_toolpaths.iter().enumerate() {
                for line in lines.iter() {
                    let n = line.junctions.len() as u64;
                    if n == 0 {
                        continue;
                    }
                    let mut w: Vec<i64> = line.junctions.iter().map(|j| j.w).collect();
                    let changes =
                        (1..w.len()).filter(|&k| w[k] != w[k - 1]).count() as u64;
                    w.sort_unstable();
                    w.dedup();
                    let d = w.len() as u64;
                    LINES.fetch_add(1, Relaxed);
                    JUNCS.fetch_add(n, Relaxed);
                    DISTINCT.fetch_add(d, Relaxed);
                    CHANGES.fetch_add(changes, Relaxed);
                    if d == 1 {
                        FLAT.fetch_add(1, Relaxed);
                    }
                    if inset == 0 {
                        O_LINES.fetch_add(1, Relaxed);
                        O_JUNCS.fetch_add(n, Relaxed);
                        O_DISTINCT.fetch_add(d, Relaxed);
                        O_CHANGES.fetch_add(changes, Relaxed);
                        if d == 1 {
                            O_FLAT.fetch_add(1, Relaxed);
                        }
                        for k in 1..line.junctions.len() {
                            let a = &line.junctions[k - 1];
                            let b = &line.junctions[k];
                            M_PAIRS.fetch_add(1, Relaxed);
                            if b.w != a.w {
                                if b.perimeter_index != a.perimeter_index {
                                    M_CH_IDX.fetch_add(1, Relaxed);
                                } else {
                                    M_CH_BEAD.fetch_add(1, Relaxed);
                                }
                            } else if b.perimeter_index != a.perimeter_index {
                                M_IDX_SAME_W.fetch_add(1, Relaxed);
                            }
                        }
                    }
                }
            }
            let l = LINES.load(Relaxed);
            if l > 0 {
                eprintln!(
                    "[LINEPROBE2] lines={} juncs={} distinct={} flat={} changes={} | OUTER lines={} juncs={} distinct={} flat={} changes={} | MECH pairs={} ch_idx={} ch_bead={} idx_same_w={}",
                    l, JUNCS.load(Relaxed), DISTINCT.load(Relaxed), FLAT.load(Relaxed), CHANGES.load(Relaxed),
                    O_LINES.load(Relaxed), O_JUNCS.load(Relaxed), O_DISTINCT.load(Relaxed),
                    O_FLAT.load(Relaxed), O_CHANGES.load(Relaxed),
                    M_PAIRS.load(Relaxed), M_CH_IDX.load(Relaxed), M_CH_BEAD.load(Relaxed),
                    M_IDX_SAME_W.load(Relaxed),
                );
            }
        }
    }

    // SkeletalTrapezoidation.cpp:603-651
    // void SkeletalTrapezoidation::updateIsCentral()
    pub fn update_is_central(&mut self) {
        {
            // SkeletalTrapezoidation.cpp:618 coord_t outer_edge_filter_length = beading_strategy.getTransitionThickness(0) / 2;
            let outer_edge_filter_length = self.beading_strategy.get_transition_thickness(0) / 2;

            // SkeletalTrapezoidation.cpp:620 float cap = sin(beading_strategy.getTransitioningAngle() * 0.5);
            let cap = (self.beading_strategy.get_transitioning_angle() * 0.5).sin();
            let central_in_float = crate::faithful_gate("ARACHNE_CENTRAL_F32");
            // SkeletalTrapezoidation.cpp:621 for (edge_t& edge: graph.edges)
            // The body never inserts or erases, so a copy of the handles walks the same list.
            let edges_in_order: Vec<EdgePtr> = self.graph.edges.iter().collect();
            for edge in edges_in_order {
                let twin = self.graph[edge].twin;
                // SkeletalTrapezoidation.cpp:623 assert(edge.twin); if(!edge.twin) { ...; continue; }
                if twin.is_none() {
                    log::warn!("Encountered a Voronoi edge without twin!");
                    continue;
                }
                let twin = twin.unwrap();
                // SkeletalTrapezoidation.cpp:629 if(edge.twin->data.centralIsSet())
                if self.graph[twin].data.central_is_set() {
                    // SkeletalTrapezoidation.cpp:631 edge.data.setIsCentral(edge.twin->data.isCentral());
                    let twin_central = self.graph[twin].data.is_central();
                    self.graph[edge].data.set_is_central(twin_central);
                    iscprobe(0, twin_central, outer_edge_filter_length, cap);
                }
                // SkeletalTrapezoidation.cpp:633 else if(edge.data.type == EdgeType::EXTRA_VD)
                else if self.graph[edge].data.edge_type == EdgeType::ExtraVd {
                    // SkeletalTrapezoidation.cpp:635 edge.data.setIsCentral(false);
                    self.graph[edge].data.set_is_central(false);
                    iscprobe(1, false, outer_edge_filter_length, cap);
                }
                // SkeletalTrapezoidation.cpp:637 else if(std::max(edge.from->...dtb, edge.to->...dtb) < outer_edge_filter_length)
                else {
                    let from_dtb = self.graph[self.graph[edge].from.unwrap()].data.distance_to_boundary;
                    let to_dtb = self.graph[self.graph[edge].to.unwrap()].data.distance_to_boundary;
                    if std::cmp::max(from_dtb, to_dtb) < outer_edge_filter_length {
                        // SkeletalTrapezoidation.cpp:639 edge.data.setIsCentral(false);
                        self.graph[edge].data.set_is_central(false);
                        iscprobe(2, false, outer_edge_filter_length, cap);
                    } else {
                        // SkeletalTrapezoidation.cpp:643 Point a = edge.from->p;
                        let a = self.graph[self.graph[edge].from.unwrap()].p;
                        // SkeletalTrapezoidation.cpp:644 Point b = edge.to->p;
                        let b = self.graph[self.graph[edge].to.unwrap()].p;
                        // SkeletalTrapezoidation.cpp:645 Point ab = b - a;
                        let ab = b - a;
                        // SkeletalTrapezoidation.cpp:646 coord_t dR = std::abs(edge.to->...dtb - edge.from->...dtb);
                        let d_r = (to_dtb - from_dtb).abs();
                        // SkeletalTrapezoidation.cpp:647 coord_t dD = ab.cast<int64_t>().norm();
                        let d_d = ab.length() as Coord;
                        // SkeletalTrapezoidation.cpp:648 edge.data.setIsCentral(dR < dD * cap);
                        // `cap` is a float, and so is what a coord_t is multiplied and compared with
                        let central = if central_in_float {
                            (d_r as f32) < (d_d as f32) * (cap as f32)
                        } else {
                            (d_r as f64) < (d_d as f64) * cap
                        };
                        self.graph[edge].data.set_is_central(central);
                        iscprobe(
                            3,
                            central,
                            outer_edge_filter_length,
                            cap,
                        );
                        geomprobe(d_r, d_d, cap);
                    }
                }
            }
        }
    }



    // SkeletalTrapezoidation.cpp:690-700
    // void SkeletalTrapezoidation::filterOuterCentral()
    pub fn filter_outer_central(&mut self) {
        {
            // SkeletalTrapezoidation.cpp:692 for (edge_t& edge : graph.edges)
            // The body never inserts or erases, so a copy of the handles walks the same list.
            let edges_in_order: Vec<EdgePtr> = self.graph.edges.iter().collect();
            for edge in edges_in_order {
                // SkeletalTrapezoidation.cpp:694 if (!edge.prev)
                if self.graph[edge].prev.is_none() {
                    // SkeletalTrapezoidation.cpp:696 edge.data.setIsCentral(false);
                    self.graph[edge].data.set_is_central(false);
                    // SkeletalTrapezoidation.cpp:697 edge.twin->data.setIsCentral(false);
                    let target = self.graph[edge].twin.unwrap();
                    self.graph[target].data.set_is_central(false);
                }
            }
        }
    }

    // SkeletalTrapezoidation.cpp:702-731
    // void SkeletalTrapezoidation::updateBeadCount()
    pub fn update_bead_count(&mut self) {
        {
            // SkeletalTrapezoidation.cpp:704 for (edge_t& edge : graph.edges)
            // The body never inserts or erases, so a copy of the handles walks the same list.
            let edges_in_order: Vec<EdgePtr> = self.graph.edges.iter().collect();
            for edge in edges_in_order {
                // SkeletalTrapezoidation.cpp:706 if (edge.data.isCentral())
                if self.graph[edge].data.is_central() {
                    let to = self.graph[edge].to.unwrap();
                    let dtb = self.graph[to].data.distance_to_boundary;
                    // SkeletalTrapezoidation.cpp:708 edge.to->data.bead_count = beading_strategy.getOptimalBeadCount(edge.to->data.distance_to_boundary * 2);
                    self.graph[to].data.bead_count =
                        self.beading_strategy.get_optimal_bead_count(dtb * 2);
                }
            }

            // SkeletalTrapezoidation.cpp:712-730 Fix bead count at locally maximal R
            let nodes: Vec<NodePtr> = self
                .graph
                .nodes
                .iter()
                .collect();
            // SkeletalTrapezoidation.cpp:713 for (node_t& node : graph.nodes)
            for node in nodes {
                // SkeletalTrapezoidation.cpp:715 if (node.isLocalMaximum())
                if self.graph.st_node(node).is_local_maximum(&self.graph, false) {
                    // SkeletalTrapezoidation.cpp:717 if (node.data.distance_to_boundary < 0)
                    if self.graph[node].data.distance_to_boundary < 0 {
                        log::warn!("Distance to boundary not yet computed for local maximum!");
                        // SkeletalTrapezoidation.cpp:720 node.data.distance_to_boundary = std::numeric_limits<coord_t>::max();
                        self.graph[node].data.distance_to_boundary = Coord::MAX;
                        // SkeletalTrapezoidation.cpp:721 edge_t* edge = node.incident_edge;
                        let incident_edge = self.graph[node].incident_edge;
                        let mut edge = incident_edge;
                        // SkeletalTrapezoidation.cpp:722-725 do { ... } while (edge = edge->twin->next, edge != node.incident_edge);
                        loop {
                            let e = edge.unwrap();
                            // SkeletalTrapezoidation.cpp:724 node.data.distance_to_boundary = std::min(..., edge->to->data.distance_to_boundary + coord_t((edge->from->p - edge->to->p).cast<int64_t>().norm()));
                            let edge_to_dtb = self.graph[self.graph[e].to.unwrap()].data.distance_to_boundary;
                            let seg_len = (self.graph[self.graph[e].from.unwrap()].p
                                - self.graph[self.graph[e].to.unwrap()].p)
                                .length() as Coord;
                            let cur = self.graph[node].data.distance_to_boundary;
                            self.graph[node].data.distance_to_boundary =
                                std::cmp::min(cur, edge_to_dtb + seg_len);
                            edge = self.graph[self.graph[e].twin.unwrap()].next;
                            if edge == incident_edge {
                                break;
                            }
                        }
                    }
                    // SkeletalTrapezoidation.cpp:727 coord_t bead_count = beading_strategy.getOptimalBeadCount(node.data.distance_to_boundary * 2);
                    let bead_count = self
                        .beading_strategy
                        .get_optimal_bead_count(self.graph[node].data.distance_to_boundary * 2);
                    // SkeletalTrapezoidation.cpp:728 node.data.bead_count = bead_count;
                    self.graph[node].data.bead_count = bead_count;
                }
            }
        }
    }



    // SkeletalTrapezoidation.cpp:795-830
    // void SkeletalTrapezoidation::generateTransitioningRibs()
    pub fn generate_transitioning_ribs(&mut self) {
        // SkeletalTrapezoidation.cpp:799 ptr_vector_t<std::list<TransitionMiddle>> edge_transitions;
        let mut edge_transitions: Vec<Arc<RwLock<Vec<TransitionMiddle>>>> = Vec::new();
        // SkeletalTrapezoidation.cpp:800 generateTransitionMids(edge_transitions);
        self.generate_transition_mids(&mut edge_transitions);
        self.transition_census("0 after generateTransitionMids");

        {
            // SkeletalTrapezoidation.cpp:802 for (edge_t& edge : graph.edges)
            for edge in self.graph.edges.values() {
                // SkeletalTrapezoidation.cpp:804 if (edge.data.isCentral() && edge.from->data.bead_count != edge.to->data.bead_count)
                if edge.base.data.is_central()
                    && self.graph[edge.base.from.unwrap()].data.bead_count
                        != self.graph[edge.base.to.unwrap()].data.bead_count
                {
                    // SkeletalTrapezoidation.cpp:806 assert(edge.data.hasTransitions() || edge.twin->data.hasTransitions());
                    debug_assert!(
                        edge.base.data.has_transitions(false)
                            || self.graph[edge.base.twin.unwrap()].data.has_transitions(false)
                    );
                }
            }
        }

        // SkeletalTrapezoidation.cpp:810 filterTransitionMids();
        self.filter_transition_mids();
        self.transition_census("1 after filterTransitionMids");

        // SkeletalTrapezoidation.cpp:817 ptr_vector_t<std::list<TransitionEnd>> edge_transition_ends;
        let mut edge_transition_ends: Vec<Arc<RwLock<Vec<TransitionEnd>>>> = Vec::new();
        // SkeletalTrapezoidation.cpp:818 generateAllTransitionEnds(edge_transition_ends);
        self.generate_all_transition_ends(&mut edge_transition_ends);
        self.transition_census("2 after generateAllTransitionEnds");

        // SkeletalTrapezoidation.cpp:824 applyTransitions(edge_transition_ends);
        self.apply_transitions(&mut edge_transition_ends);
        self.transition_census("3 after applyTransitions");
        // SkeletalTrapezoidation.cpp:825 Note: the shared pointer lists go out of scope and are destroyed here.
        drop(edge_transitions);
    }

    // SkeletalTrapezoidation.cpp:833-911
    // void SkeletalTrapezoidation::generateTransitionMids(ptr_vector_t<std::list<TransitionMiddle>>& edge_transitions)
    pub fn generate_transition_mids(
        &mut self,
        edge_transitions: &mut Vec<Arc<RwLock<Vec<TransitionMiddle>>>>,
    ) {
        {
            // SkeletalTrapezoidation.cpp:835 for (edge_t& edge : graph.edges)
            // The body never inserts or erases, so a copy of the handles walks the same list.
            let edges_in_order: Vec<EdgePtr> = self.graph.edges.iter().collect();
            for edge in edges_in_order {
                // SkeletalTrapezoidation.cpp:837 assert(edge.data.centralIsSet());
                debug_assert!(self.graph[edge].data.central_is_set());
                // SkeletalTrapezoidation.cpp:838 if (!edge.data.isCentral())
                if !self.graph[edge].data.is_central() {
                    // SkeletalTrapezoidation.cpp:840 continue;
                    continue;
                }
                let from = self.graph[edge].from.unwrap();
                let to = self.graph[edge].to.unwrap();
                // SkeletalTrapezoidation.cpp:842 coord_t start_R = edge.from->data.distance_to_boundary;
                let start_r = self.graph[from].data.distance_to_boundary;
                // SkeletalTrapezoidation.cpp:843 coord_t end_R = edge.to->data.distance_to_boundary;
                let end_r = self.graph[to].data.distance_to_boundary;
                // SkeletalTrapezoidation.cpp:844 int start_bead_count = edge.from->data.bead_count;
                let start_bead_count = self.graph[from].data.bead_count;
                // SkeletalTrapezoidation.cpp:845 int end_bead_count = edge.to->data.bead_count;
                let end_bead_count = self.graph[to].data.bead_count;

                // SkeletalTrapezoidation.cpp:847 if (start_R == end_R)
                if start_r == end_r {
                    // SkeletalTrapezoidation.cpp:849 assert(edge.from->data.bead_count == edge.to->data.bead_count);
                    debug_assert!(start_bead_count == end_bead_count);
                    // SkeletalTrapezoidation.cpp:850 if(edge.from->data.bead_count != edge.to->data.bead_count)
                    if start_bead_count != end_bead_count {
                        log::warn!(
                            "Bead count {} is different from {} even though distance to boundary is the same.",
                            start_bead_count,
                            end_bead_count
                        );
                    }
                    // SkeletalTrapezoidation.cpp:854 continue;
                    continue;
                }
                // SkeletalTrapezoidation.cpp:856 else if (start_R > end_R)
                else if start_r > end_r {
                    // SkeletalTrapezoidation.cpp:858 continue;
                    continue;
                }

                // SkeletalTrapezoidation.cpp:861 if (edge.from->data.bead_count == edge.to->data.bead_count)
                if start_bead_count == end_bead_count {
                    // SkeletalTrapezoidation.cpp:863 continue;
                    continue;
                }

                // SkeletalTrapezoidation.cpp:866 if (start_bead_count > beading_strategy.getOptimalBeadCount(start_R * 2) || end_bead_count > beading_strategy.getOptimalBeadCount(end_R * 2))
                if start_bead_count > self.beading_strategy.get_optimal_bead_count(start_r * 2)
                    || end_bead_count > self.beading_strategy.get_optimal_bead_count(end_r * 2)
                {
                    // SkeletalTrapezoidation.cpp:869 BOOST_LOG_TRIVIAL(error) << "transitioning segment overlap! (?)";
                    log::error!("transitioning segment overlap! (?)");
                }
                // SkeletalTrapezoidation.cpp:871 assert(start_R < end_R);
                debug_assert!(start_r < end_r);
                // SkeletalTrapezoidation.cpp:872 if(start_R >= end_R)
                if start_r >= end_r {
                    log::warn!(
                        "Transitioning the wrong way around! This function expects to transition from small R to big R, but was transitioning from {} to {}",
                        start_r,
                        end_r
                    );
                }
                // SkeletalTrapezoidation.cpp:876 coord_t edge_size = (edge.from->p - edge.to->p).cast<int64_t>().norm();
                let edge_size = (self.graph[from].p - self.graph[to].p).length() as Coord;
                // SkeletalTrapezoidation.cpp:877 for (int transition_lower_bead_count = start_bead_count; transition_lower_bead_count < end_bead_count; transition_lower_bead_count++)
                let mut transition_lower_bead_count = start_bead_count;
                while transition_lower_bead_count < end_bead_count {
                    // SkeletalTrapezoidation.cpp:879 coord_t mid_R = beading_strategy.getTransitionThickness(transition_lower_bead_count) / 2;
                    let mut mid_r =
                        self.beading_strategy.get_transition_thickness(transition_lower_bead_count) / 2;
                    // SkeletalTrapezoidation.cpp:880 if (mid_R > end_R)
                    if mid_r > end_r {
                        // SkeletalTrapezoidation.cpp:882 BOOST_LOG_TRIVIAL(error) << "transition on segment lies outside of segment!";
                        log::error!("transition on segment lies outside of segment!");
                        // SkeletalTrapezoidation.cpp:883 mid_R = end_R;
                        mid_r = end_r;
                    }
                    // SkeletalTrapezoidation.cpp:885 if (mid_R < start_R)
                    if mid_r < start_r {
                        // SkeletalTrapezoidation.cpp:887 BOOST_LOG_TRIVIAL(error) << "transition on segment lies outside of segment!";
                        log::error!("transition on segment lies outside of segment!");
                        // SkeletalTrapezoidation.cpp:888 mid_R = start_R;
                        mid_r = start_r;
                    }
                    // SkeletalTrapezoidation.cpp:890 coord_t mid_pos = int64_t(edge_size) * int64_t(mid_R - start_R) / int64_t(end_R - start_R);
                    let mid_pos = (edge_size as i64) * ((mid_r - start_r) as i64)
                        / ((end_r - start_r) as i64);

                    // SkeletalTrapezoidation.cpp:892 assert(mid_pos >= 0);
                    debug_assert!(mid_pos >= 0);
                    // SkeletalTrapezoidation.cpp:893 assert(mid_pos <= edge_size);
                    debug_assert!(mid_pos <= edge_size);
                    // SkeletalTrapezoidation.cpp:894 if(mid_pos < 0 || mid_pos > edge_size)
                    if mid_pos < 0 || mid_pos > edge_size {
                        log::warn!("Transition mid is out of bounds of the edge.");
                    }
                    // SkeletalTrapezoidation.cpp:898 auto transitions = edge.data.getTransitions();
                    let mut transitions = self.graph[edge].data.get_transitions();
                    // SkeletalTrapezoidation.cpp:899 constexpr bool ignore_empty = true;
                    let ignore_empty = true;
                    // SkeletalTrapezoidation.cpp:900 assert((! edge.data.hasTransitions(ignore_empty)) || mid_pos >= transitions->back().pos);
                    debug_assert!(
                        !self.graph[edge].data.has_transitions(ignore_empty)
                            || mid_pos
                                >= transitions.as_ref()
                                    .map(|t| t.read().last().map(|m| m.pos).unwrap_or(0))
                                    .unwrap_or(0)
                    );
                    // SkeletalTrapezoidation.cpp:901 if (! edge.data.hasTransitions(ignore_empty))
                    if !self.graph[edge].data.has_transitions(ignore_empty) {
                        // SkeletalTrapezoidation.cpp:903 edge_transitions.emplace_back(std::make_shared<std::list<TransitionMiddle>>());
                        let new_list = Arc::new(RwLock::new(Vec::<TransitionMiddle>::new()));
                        edge_transitions.push(new_list.clone());
                        // SkeletalTrapezoidation.cpp:904 edge.data.setTransitions(edge_transitions.back());
                        self.graph[edge]
                            .data
                            .set_transitions(new_list);
                        // SkeletalTrapezoidation.cpp:905 transitions = edge.data.getTransitions();
                        transitions = self.graph[edge].data.get_transitions();
                    }
                    // SkeletalTrapezoidation.cpp:907 transitions->emplace_back(mid_pos, transition_lower_bead_count, mid_R);
                    transitions.unwrap().write().push(TransitionMiddle::new(
                        mid_pos,
                        transition_lower_bead_count as i32,
                        mid_r,
                    ));

                    transition_lower_bead_count += 1;
                }
                // SkeletalTrapezoidation.cpp:909 assert((edge.from->data.bead_count == edge.to->data.bead_count) || edge.data.hasTransitions());
                debug_assert!(
                    start_bead_count == end_bead_count || self.graph[edge].data.has_transitions(false)
                );
            }
        }
    }

    // SkeletalTrapezoidation.cpp:913-980
    // void SkeletalTrapezoidation::filterTransitionMids()
    pub fn filter_transition_mids(&mut self) {
        {
            // SkeletalTrapezoidation.cpp:915 for (edge_t& edge : graph.edges)
            let edges: Vec<EdgePtr> = self
                .graph
                .edges
                .iter()
                .collect();
            for edge in edges {
                // SkeletalTrapezoidation.cpp:917 if (! edge.data.hasTransitions())
                if !self.graph[edge].data.has_transitions(false) {
                    // SkeletalTrapezoidation.cpp:919 continue;
                    continue;
                }
                // SkeletalTrapezoidation.cpp:921 auto& transitions = *edge.data.getTransitions();
                let transitions_arc = self.graph[edge].data.get_transitions().unwrap();

                // SkeletalTrapezoidation.cpp:924 assert(transitions.front().lower_bead_count <= transitions.back().lower_bead_count);
                // SkeletalTrapezoidation.cpp:925 assert(edge.from->data.distance_to_boundary <= edge.to->data.distance_to_boundary);
                debug_assert!(
                    self.graph[self.graph[edge].from.unwrap()].data.distance_to_boundary
                        <= self.graph[self.graph[edge].to.unwrap()].data.distance_to_boundary
                );

                // SkeletalTrapezoidation.cpp:927 const Point a = edge.from->p;
                let a = self.graph[self.graph[edge].from.unwrap()].p;
                // SkeletalTrapezoidation.cpp:928 const Point b = edge.to->p;
                let b = self.graph[self.graph[edge].to.unwrap()].p;
                // SkeletalTrapezoidation.cpp:929 Point ab = b - a;
                let ab = b - a;
                // SkeletalTrapezoidation.cpp:930 coord_t ab_size = ab.cast<int64_t>().norm();
                let ab_size = ab.length() as Coord;

                // Snapshot of the back/front transition (pos + lower_bead_count) is taken before the
                // dissolve walks, mirroring the C++ which holds `transitions.back()` by reference.
                // SkeletalTrapezoidation.cpp:932 bool going_up = true;
                let mut going_up = true;
                let back = {
                    let t = transitions_arc.read();
                    t.last().cloned().unwrap()
                };
                // SkeletalTrapezoidation.cpp:933 std::list<TransitionMidRef> to_be_dissolved_back = dissolveNearbyTransitions(&edge, transitions.back(), ab_size - transitions.back().pos, transition_filter_dist, going_up);
                let to_be_dissolved_back = self.dissolve_nearby_transitions(
                    edge,
                    &back,
                    ab_size - back.pos,
                    self.transition_filter_dist,
                    going_up,
                );
                // SkeletalTrapezoidation.cpp:934 bool should_dissolve_back = !to_be_dissolved_back.empty();
                let mut should_dissolve_back = !to_be_dissolved_back.is_empty();
                // SkeletalTrapezoidation.cpp:935 for (TransitionMidRef& ref : to_be_dissolved_back)
                for r in &to_be_dissolved_back {
                    // SkeletalTrapezoidation.cpp:937 dissolveBeadCountRegion(&edge, transitions.back().lower_bead_count + 1, transitions.back().lower_bead_count);
                    self.dissolve_bead_count_region(
                        edge,
                        (back.lower_bead_count + 1) as Coord,
                        back.lower_bead_count as Coord,
                    );
                    // SkeletalTrapezoidation.cpp:938 ref.edge->data.getTransitions()->erase(ref.transition_it);
                    self.graph[r.edge].data.get_transitions().unwrap().write().remove(r.transition_idx);
                }

                {
                    // SkeletalTrapezoidation.cpp:942 coord_t trans_bead_count = transitions.back().lower_bead_count;
                    let trans_bead_count = back.lower_bead_count as Coord;
                    // SkeletalTrapezoidation.cpp:943 coord_t upper_transition_half_length = (1.0 - beading_strategy.getTransitionAnchorPos(trans_bead_count)) * beading_strategy.getTransitioningLength(trans_bead_count);
                    let upper_transition_half_length = ((1.0
                        - self.beading_strategy.get_transition_anchor_pos(trans_bead_count) as f64)
                        * self.beading_strategy.get_transitioning_length(trans_bead_count) as f64)
                        as Coord;
                    // SkeletalTrapezoidation.cpp:944 should_dissolve_back |= filterEndOfCentralTransition(&edge, ab_size - transitions.back().pos, upper_transition_half_length, trans_bead_count);
                    should_dissolve_back |= self.filter_end_of_central_transition(
                        edge,
                        ab_size - back.pos,
                        upper_transition_half_length,
                        trans_bead_count,
                    );
                }

                // SkeletalTrapezoidation.cpp:947 if (should_dissolve_back)
                if should_dissolve_back {
                    // SkeletalTrapezoidation.cpp:949 transitions.pop_back();
                    transitions_arc.write().pop();
                }
                // SkeletalTrapezoidation.cpp:951 if (transitions.empty())
                if transitions_arc.read().is_empty() {
                    // SkeletalTrapezoidation.cpp:953 continue;
                    continue;
                }

                // SkeletalTrapezoidation.cpp:956 going_up = false;
                going_up = false;
                let front = {
                    let t = transitions_arc.read();
                    t.first().cloned().unwrap()
                };
                // SkeletalTrapezoidation.cpp:957 std::list<TransitionMidRef> to_be_dissolved_front = dissolveNearbyTransitions(edge.twin, transitions.front(), transitions.front().pos, transition_filter_dist, going_up);
                let to_be_dissolved_front = self.dissolve_nearby_transitions(
                    self.graph[edge].twin.unwrap(),
                    &front,
                    front.pos,
                    self.transition_filter_dist,
                    going_up,
                );
                // SkeletalTrapezoidation.cpp:958 bool should_dissolve_front = !to_be_dissolved_front.empty();
                let mut should_dissolve_front = !to_be_dissolved_front.is_empty();
                // SkeletalTrapezoidation.cpp:959 for (TransitionMidRef& ref : to_be_dissolved_front)
                for r in &to_be_dissolved_front {
                    // SkeletalTrapezoidation.cpp:961 dissolveBeadCountRegion(edge.twin, transitions.front().lower_bead_count, transitions.front().lower_bead_count + 1);
                    self.dissolve_bead_count_region(
                        self.graph[edge].twin.unwrap(),
                        front.lower_bead_count as Coord,
                        (front.lower_bead_count + 1) as Coord,
                    );
                    // SkeletalTrapezoidation.cpp:962 ref.edge->data.getTransitions()->erase(ref.transition_it);
                    self.graph[r.edge].data.get_transitions().unwrap().write().remove(r.transition_idx);
                }

                {
                    // SkeletalTrapezoidation.cpp:966 coord_t trans_bead_count = transitions.front().lower_bead_count;
                    let trans_bead_count = front.lower_bead_count as Coord;
                    // SkeletalTrapezoidation.cpp:967 coord_t lower_transition_half_length = beading_strategy.getTransitionAnchorPos(trans_bead_count) * beading_strategy.getTransitioningLength(trans_bead_count);
                    let lower_transition_half_length = (self
                        .beading_strategy
                        .get_transition_anchor_pos(trans_bead_count)
                        * self.beading_strategy.get_transitioning_length(trans_bead_count) as f32)
                        as Coord;
                    // SkeletalTrapezoidation.cpp:968 should_dissolve_front |= filterEndOfCentralTransition(edge.twin, transitions.front().pos, lower_transition_half_length, trans_bead_count + 1);
                    should_dissolve_front |= self.filter_end_of_central_transition(
                        self.graph[edge].twin.unwrap(),
                        front.pos,
                        lower_transition_half_length,
                        trans_bead_count + 1,
                    );
                }

                // SkeletalTrapezoidation.cpp:971 if (should_dissolve_front)
                if should_dissolve_front {
                    // SkeletalTrapezoidation.cpp:973 transitions.pop_front();
                    transitions_arc.write().remove(0);
                }
                // SkeletalTrapezoidation.cpp:975 if (transitions.empty())
                if transitions_arc.read().is_empty() {
                    // SkeletalTrapezoidation.cpp:977 continue;
                    continue;
                }
            }
        }
    }

    // SkeletalTrapezoidation.cpp:982-1039
    // std::list<SkeletalTrapezoidation::TransitionMidRef> SkeletalTrapezoidation::dissolveNearbyTransitions(edge_t* edge_to_start, TransitionMiddle& origin_transition, coord_t traveled_dist, coord_t max_dist, bool going_up)
    pub fn dissolve_nearby_transitions(
        &mut self,
        edge_to_start: EdgePtr,
        origin_transition: &TransitionMiddle,
        traveled_dist: Coord,
        max_dist: Coord,
        going_up: bool,
    ) -> Vec<TransitionMidRef> {
        {
            // SkeletalTrapezoidation.cpp:984 std::list<TransitionMidRef> to_be_dissolved;
            let mut to_be_dissolved: Vec<TransitionMidRef> = Vec::new();
            // SkeletalTrapezoidation.cpp:985 if (traveled_dist > max_dist)
            if traveled_dist > max_dist {
                // SkeletalTrapezoidation.cpp:986 return to_be_dissolved;
                return to_be_dissolved;
            }

            // SkeletalTrapezoidation.cpp:988 bool should_dissolve = true;
            let mut should_dissolve = true;
            // SkeletalTrapezoidation.cpp:989 for (edge_t* edge = edge_to_start->next; edge && edge != edge_to_start->twin; edge = edge->twin->next)
            let twin = self.graph[edge_to_start].twin;
            let mut edge_opt = self.graph[edge_to_start].next;
            while edge_opt.is_some() && edge_opt != twin {
                let edge = edge_opt.unwrap();
                // advance pointer is computed at loop end
                // SkeletalTrapezoidation.cpp:990 if (!edge->data.isCentral())
                if !self.graph[edge].data.is_central() {
                    // SkeletalTrapezoidation.cpp:991 continue;
                    edge_opt = self.graph[self.graph[edge].twin.unwrap()].next;
                    continue;
                }

                // SkeletalTrapezoidation.cpp:993 Point a = edge->from->p;
                let a = self.graph[self.graph[edge].from.unwrap()].p;
                // SkeletalTrapezoidation.cpp:994 Point b = edge->to->p;
                let b = self.graph[self.graph[edge].to.unwrap()].p;
                // SkeletalTrapezoidation.cpp:995 Point ab = b - a;
                let ab = b - a;
                // SkeletalTrapezoidation.cpp:996 coord_t ab_size = ab.cast<int64_t>().norm();
                let ab_size = ab.length() as Coord;
                // SkeletalTrapezoidation.cpp:997 bool is_aligned = edge->isUpward();
                let is_aligned = self.graph.st_edge(edge).is_upward(&self.graph);
                // SkeletalTrapezoidation.cpp:998 edge_t* aligned_edge = is_aligned? edge : edge->twin;
                let aligned_edge = if is_aligned { edge } else { self.graph[edge].twin.unwrap() };
                // SkeletalTrapezoidation.cpp:999 bool seen_transition_on_this_edge = false;
                let mut seen_transition_on_this_edge = false;

                // SkeletalTrapezoidation.cpp:1001 const coord_t origin_radius = origin_transition.feature_radius;
                let origin_radius = origin_transition.feature_radius;
                // SkeletalTrapezoidation.cpp:1002 const coord_t radius_here = edge->from->data.distance_to_boundary;
                let radius_here = self.graph[self.graph[edge].from.unwrap()].data.distance_to_boundary;
                // SkeletalTrapezoidation.cpp:1003 const bool dissolve_result_is_odd = bool(origin_transition.lower_bead_count % 2) == going_up;
                let dissolve_result_is_odd =
                    (origin_transition.lower_bead_count % 2 != 0) == going_up;
                // SkeletalTrapezoidation.cpp:1004 const coord_t width_deviation = std::abs(origin_radius - radius_here) * 2;
                let width_deviation = (origin_radius - radius_here).abs() * 2;
                // SkeletalTrapezoidation.cpp:1005 const coord_t line_width_deviation = dissolve_result_is_odd ? width_deviation : width_deviation / 2;
                let line_width_deviation = if dissolve_result_is_odd {
                    width_deviation
                } else {
                    width_deviation / 2
                };
                // SkeletalTrapezoidation.cpp:1006 if (line_width_deviation > allowed_filter_deviation)
                if line_width_deviation > self.allowed_filter_deviation {
                    // SkeletalTrapezoidation.cpp:1007 should_dissolve = false;
                    should_dissolve = false;
                }

                // SkeletalTrapezoidation.cpp:1009 if (should_dissolve && aligned_edge->data.hasTransitions())
                if should_dissolve && self.graph[aligned_edge].data.has_transitions(false) {
                    // SkeletalTrapezoidation.cpp:1010 auto& transitions = *aligned_edge->data.getTransitions();
                    let transitions_arc = self.graph[aligned_edge].data.get_transitions().unwrap();
                    let transitions = transitions_arc.read();
                    // SkeletalTrapezoidation.cpp:1011 for (auto transition_it = transitions.begin(); transition_it != transitions.end(); ++transition_it)
                    for (transition_idx, transition_it) in transitions.iter().enumerate() {
                        // SkeletalTrapezoidation.cpp:1013 coord_t pos = is_aligned? transition_it->pos : ab_size - transition_it->pos;
                        let pos = if is_aligned {
                            transition_it.pos
                        } else {
                            ab_size - transition_it.pos
                        };
                        // SkeletalTrapezoidation.cpp:1014 if (traveled_dist + pos < max_dist && transition_it->lower_bead_count == origin_transition.lower_bead_count)
                        if traveled_dist + pos < max_dist
                            && transition_it.lower_bead_count == origin_transition.lower_bead_count
                        {
                            // SkeletalTrapezoidation.cpp:1015 if (traveled_dist + pos < beading_strategy.getTransitioningLength(transition_it->lower_bead_count))
                            if traveled_dist + pos
                                < self
                                    .beading_strategy
                                    .get_transitioning_length(transition_it.lower_bead_count as Coord)
                            {
                                // SkeletalTrapezoidation.cpp:1017 assert(going_up != is_aligned || transition_it->lower_bead_count == 0);
                                debug_assert!(
                                    going_up != is_aligned || transition_it.lower_bead_count == 0
                                );
                            }
                            // SkeletalTrapezoidation.cpp:1019 to_be_dissolved.emplace_back(aligned_edge, transition_it);
                            to_be_dissolved
                                .push(TransitionMidRef::new(aligned_edge, transition_idx));
                            // SkeletalTrapezoidation.cpp:1020 seen_transition_on_this_edge = true;
                            seen_transition_on_this_edge = true;
                        }
                    }
                }
                // SkeletalTrapezoidation.cpp:1024 if (should_dissolve && !seen_transition_on_this_edge)
                if should_dissolve && !seen_transition_on_this_edge {
                    // SkeletalTrapezoidation.cpp:1025 std::list<...> to_be_dissolved_here = dissolveNearbyTransitions(edge, origin_transition, traveled_dist + ab_size, max_dist, going_up);
                    let mut to_be_dissolved_here = self.dissolve_nearby_transitions(
                        edge,
                        origin_transition,
                        traveled_dist + ab_size,
                        max_dist,
                        going_up,
                    );
                    // SkeletalTrapezoidation.cpp:1026 if (to_be_dissolved_here.empty())
                    if to_be_dissolved_here.is_empty() {
                        // SkeletalTrapezoidation.cpp:1027 to_be_dissolved.clear();
                        to_be_dissolved.clear();
                        // SkeletalTrapezoidation.cpp:1028 return to_be_dissolved;
                        return to_be_dissolved;
                    }
                    // SkeletalTrapezoidation.cpp:1030 to_be_dissolved.splice(to_be_dissolved.end(), to_be_dissolved_here);
                    to_be_dissolved.append(&mut to_be_dissolved_here);
                    // SkeletalTrapezoidation.cpp:1031 should_dissolve = should_dissolve && !to_be_dissolved.empty();
                    should_dissolve = should_dissolve && !to_be_dissolved.is_empty();
                }

                edge_opt = self.graph[self.graph[edge].twin.unwrap()].next;
            }

            // SkeletalTrapezoidation.cpp:1035 if (!should_dissolve)
            if !should_dissolve {
                // SkeletalTrapezoidation.cpp:1036 to_be_dissolved.clear();
                to_be_dissolved.clear();
            }

            // SkeletalTrapezoidation.cpp:1038 return to_be_dissolved;
            to_be_dissolved
        }
    }

    // SkeletalTrapezoidation.cpp:1042-1057
    // void SkeletalTrapezoidation::dissolveBeadCountRegion(edge_t* edge_to_start, coord_t from_bead_count, coord_t to_bead_count)
    pub fn dissolve_bead_count_region(
        &mut self,
        edge_to_start: EdgePtr,
        from_bead_count: Coord,
        to_bead_count: Coord,
    ) {
        {
            // SkeletalTrapezoidation.cpp:1044 assert(from_bead_count != to_bead_count);
            debug_assert!(from_bead_count != to_bead_count);
            let to = self.graph[edge_to_start].to.unwrap();
            // SkeletalTrapezoidation.cpp:1045 if (edge_to_start->to->data.bead_count != from_bead_count)
            if self.graph[to].data.bead_count != from_bead_count {
                // SkeletalTrapezoidation.cpp:1046 return;
                return;
            }

            // SkeletalTrapezoidation.cpp:1048 edge_to_start->to->data.bead_count = to_bead_count;
            self.graph[to].data.bead_count = to_bead_count;
            // SkeletalTrapezoidation.cpp:1049 for (edge_t* edge = edge_to_start->next; edge && edge != edge_to_start->twin; edge = edge->twin->next)
            let twin = self.graph[edge_to_start].twin;
            let mut edge_opt = self.graph[edge_to_start].next;
            while edge_opt.is_some() && edge_opt != twin {
                let edge = edge_opt.unwrap();
                // SkeletalTrapezoidation.cpp:1051 if (!edge->data.isCentral())
                if !self.graph[edge].data.is_central() {
                    // SkeletalTrapezoidation.cpp:1053 continue;
                    edge_opt = self.graph[self.graph[edge].twin.unwrap()].next;
                    continue;
                }
                // SkeletalTrapezoidation.cpp:1055 dissolveBeadCountRegion(edge, from_bead_count, to_bead_count);
                self.dissolve_bead_count_region(edge, from_bead_count, to_bead_count);
                edge_opt = self.graph[self.graph[edge].twin.unwrap()].next;
            }
        }
    }

    // SkeletalTrapezoidation.cpp:1059-1087
    // bool SkeletalTrapezoidation::filterEndOfCentralTransition(edge_t* edge_to_start, coord_t traveled_dist, coord_t max_dist, coord_t replacing_bead_count)
    pub fn filter_end_of_central_transition(
        &mut self,
        edge_to_start: EdgePtr,
        traveled_dist: Coord,
        max_dist: Coord,
        replacing_bead_count: Coord,
    ) -> bool {
        {
            // SkeletalTrapezoidation.cpp:1061 if (traveled_dist > max_dist)
            if traveled_dist > max_dist {
                // SkeletalTrapezoidation.cpp:1063 return false;
                return false;
            }

            // SkeletalTrapezoidation.cpp:1066 bool is_end_of_central = true;
            let mut is_end_of_central = true;
            // SkeletalTrapezoidation.cpp:1067 bool should_dissolve = false;
            let mut should_dissolve = false;
            // SkeletalTrapezoidation.cpp:1068 for (edge_t* next_edge = edge_to_start->next; next_edge && next_edge != edge_to_start->twin; next_edge = next_edge->twin->next)
            let twin = self.graph[edge_to_start].twin;
            let mut next_edge_opt = self.graph[edge_to_start].next;
            while next_edge_opt.is_some() && next_edge_opt != twin {
                let next_edge = next_edge_opt.unwrap();
                // SkeletalTrapezoidation.cpp:1070 if (next_edge->data.isCentral())
                if self.graph[next_edge].data.is_central() {
                    // SkeletalTrapezoidation.cpp:1072 coord_t length = (next_edge->to->p - next_edge->from->p).cast<int64_t>().norm();
                    let length = (self.graph[self.graph[next_edge].to.unwrap()].p
                        - self.graph[self.graph[next_edge].from.unwrap()].p)
                        .length() as Coord;
                    // SkeletalTrapezoidation.cpp:1073 should_dissolve |= filterEndOfCentralTransition(next_edge, traveled_dist + length, max_dist, replacing_bead_count);
                    should_dissolve |= self.filter_end_of_central_transition(
                        next_edge,
                        traveled_dist + length,
                        max_dist,
                        replacing_bead_count,
                    );
                    // SkeletalTrapezoidation.cpp:1074 is_end_of_central = false;
                    is_end_of_central = false;
                }
                next_edge_opt = self.graph[self.graph[next_edge].twin.unwrap()].next;
            }
            // SkeletalTrapezoidation.cpp:1077 if (is_end_of_central && traveled_dist < max_dist)
            if is_end_of_central && traveled_dist < max_dist {
                // SkeletalTrapezoidation.cpp:1079 should_dissolve = true;
                should_dissolve = true;
            }

            // SkeletalTrapezoidation.cpp:1082 if (should_dissolve)
            if should_dissolve {
                // SkeletalTrapezoidation.cpp:1084 edge_to_start->to->data.bead_count = replacing_bead_count;
                let target = self.graph[edge_to_start].to.unwrap();
                self.graph[target].data.bead_count =
                    replacing_bead_count;
            }
            // SkeletalTrapezoidation.cpp:1086 return should_dissolve;
            should_dissolve
        }
    }

    // SkeletalTrapezoidation.cpp:1089-1107
    // void SkeletalTrapezoidation::generateAllTransitionEnds(ptr_vector_t<std::list<TransitionEnd>>& edge_transition_ends)
    pub fn generate_all_transition_ends(
        &mut self,
        edge_transition_ends: &mut Vec<Arc<RwLock<Vec<TransitionEnd>>>>,
    ) {
        {
            // SkeletalTrapezoidation.cpp:1091 for (edge_t& edge : graph.edges)
            let edges: Vec<EdgePtr> = self
                .graph
                .edges
                .iter()
                .collect();
            for edge in edges {
                // SkeletalTrapezoidation.cpp:1093 if (! edge.data.hasTransitions())
                if !self.graph[edge].data.has_transitions(false) {
                    // SkeletalTrapezoidation.cpp:1095 continue;
                    continue;
                }
                // SkeletalTrapezoidation.cpp:1097 auto& transition_positions = *edge.data.getTransitions();
                let transition_positions_arc = self.graph[edge].data.get_transitions().unwrap();

                // SkeletalTrapezoidation.cpp:1099 assert(edge.from->data.distance_to_boundary <= edge.to->data.distance_to_boundary);
                debug_assert!(
                    self.graph[self.graph[edge].from.unwrap()].data.distance_to_boundary
                        <= self.graph[self.graph[edge].to.unwrap()].data.distance_to_boundary
                );
                // SkeletalTrapezoidation.cpp:1100 for (TransitionMiddle& transition_middle : transition_positions)
                //
                // Snapshot the list because generateTransitionEnds appends to *other*
                // edges' transition-end lists, not this transition-mid list, but the
                // recursion must observe a stable view of the mids.
                let mids: Vec<TransitionMiddle> = transition_positions_arc.read().clone();
                let front_pos = mids.first().map(|m| m.pos).unwrap_or(0);
                let back_pos = mids.last().map(|m| m.pos).unwrap_or(0);
                for transition_middle in &mids {
                    // SkeletalTrapezoidation.cpp:1102 assert(transition_positions.front().pos <= transition_middle.pos);
                    debug_assert!(front_pos <= transition_middle.pos);
                    // SkeletalTrapezoidation.cpp:1103 assert(transition_middle.pos <= transition_positions.back().pos);
                    debug_assert!(transition_middle.pos <= back_pos);
                    // SkeletalTrapezoidation.cpp:1104 generateTransitionEnds(edge, transition_middle.pos, transition_middle.lower_bead_count, edge_transition_ends);
                    self.generate_transition_ends(
                        edge,
                        transition_middle.pos,
                        transition_middle.lower_bead_count as Coord,
                        edge_transition_ends,
                    );
                }
            }
        }
    }

    // SkeletalTrapezoidation.cpp:1109-1144
    // void SkeletalTrapezoidation::generateTransitionEnds(edge_t& edge, coord_t mid_pos, coord_t lower_bead_count, ptr_vector_t<std::list<TransitionEnd>>& edge_transition_ends)
    pub fn generate_transition_ends(
        &mut self,
        edge: EdgePtr,
        mid_pos: Coord,
        lower_bead_count: Coord,
        edge_transition_ends: &mut Vec<Arc<RwLock<Vec<TransitionEnd>>>>,
    ) {
        {
            // SkeletalTrapezoidation.cpp:1111 const Point a = edge.from->p;
            let a = self.graph[self.graph[edge].from.unwrap()].p;
            // SkeletalTrapezoidation.cpp:1112 const Point b = edge.to->p;
            let b = self.graph[self.graph[edge].to.unwrap()].p;
            // SkeletalTrapezoidation.cpp:1113 const Point ab = b - a;
            let ab = b - a;
            // SkeletalTrapezoidation.cpp:1114 const coord_t ab_size = ab.cast<int64_t>().norm();
            let ab_size = ab.length() as Coord;

            // SkeletalTrapezoidation.cpp:1116 const coord_t transition_length = beading_strategy.getTransitioningLength(lower_bead_count);
            let transition_length = self.beading_strategy.get_transitioning_length(lower_bead_count);
            // SkeletalTrapezoidation.cpp:1117 const float transition_mid_position = beading_strategy.getTransitionAnchorPos(lower_bead_count);
            let transition_mid_position = self.beading_strategy.get_transition_anchor_pos(lower_bead_count);
            // SkeletalTrapezoidation.cpp:1118 constexpr float inner_bead_width_ratio_after_transition = 1.0;
            let inner_bead_width_ratio_after_transition: f32 = 1.0;

            // SkeletalTrapezoidation.cpp:1120 constexpr coord_t start_rest = 0;
            let start_rest: f64 = 0.0;
            // SkeletalTrapezoidation.cpp:1121 const float mid_rest = transition_mid_position * inner_bead_width_ratio_after_transition;
            let mid_rest = (transition_mid_position * inner_bead_width_ratio_after_transition) as f64;
            // SkeletalTrapezoidation.cpp:1122 constexpr float end_rest = inner_bead_width_ratio_after_transition;
            let end_rest = inner_bead_width_ratio_after_transition as f64;

            // SkeletalTrapezoidation.cpp:1124 { // Lower bead count transition end
                // SkeletalTrapezoidation.cpp:1125 const coord_t start_pos = ab_size - mid_pos;
                let start_pos = ab_size - mid_pos;
                // SkeletalTrapezoidation.cpp:1126 const coord_t transition_half_length = transition_mid_position * int64_t(transition_length);
                // A float times an integer is a float product in C++, not a double one.
                let transition_half_length =
                    (transition_mid_position * transition_length as f32) as Coord;
                // SkeletalTrapezoidation.cpp:1127 const coord_t end_pos = start_pos + transition_half_length;
                let end_pos = start_pos + transition_half_length;
                // SkeletalTrapezoidation.cpp:1128 generateTransitionEnd(*edge.twin, start_pos, end_pos, transition_half_length, mid_rest, start_rest, lower_bead_count, edge_transition_ends);
                self.generate_transition_end(
                    self.graph[edge].twin.unwrap(),
                    start_pos,
                    end_pos,
                    transition_half_length,
                    mid_rest,
                    start_rest,
                    lower_bead_count,
                    edge_transition_ends,
                );
            // SkeletalTrapezoidation.cpp:1129 }

            // SkeletalTrapezoidation.cpp:1131 { // Upper bead count transition end
                // SkeletalTrapezoidation.cpp:1132 const coord_t start_pos = mid_pos;
                let start_pos = mid_pos;
                // SkeletalTrapezoidation.cpp:1133 const coord_t transition_half_length = (1.0 - transition_mid_position) * transition_length;
                let transition_half_length =
                    ((1.0 - transition_mid_position as f64) * transition_length as f64) as Coord;
                // SkeletalTrapezoidation.cpp:1134 const coord_t end_pos = mid_pos + transition_half_length;
                let end_pos = mid_pos + transition_half_length;
                // SkeletalTrapezoidation.cpp:1141 generateTransitionEnd(edge, start_pos, end_pos, transition_half_length, mid_rest, end_rest, lower_bead_count, edge_transition_ends);
                self.generate_transition_end(
                    edge,
                    start_pos,
                    end_pos,
                    transition_half_length,
                    mid_rest,
                    end_rest,
                    lower_bead_count,
                    edge_transition_ends,
                );
            // SkeletalTrapezoidation.cpp:1143 }
        }
    }

    // SkeletalTrapezoidation.cpp:1146-1249
    // bool SkeletalTrapezoidation::generateTransitionEnd(edge_t& edge, coord_t start_pos, coord_t end_pos, coord_t transition_half_length, double start_rest, double end_rest, coord_t lower_bead_count, ptr_vector_t<std::list<TransitionEnd>>& edge_transition_ends)
    #[allow(clippy::too_many_arguments)]
    pub fn generate_transition_end(
        &mut self,
        edge: EdgePtr,
        start_pos: Coord,
        end_pos: Coord,
        transition_half_length: Coord,
        start_rest: f64,
        end_rest: f64,
        lower_bead_count: Coord,
        edge_transition_ends: &mut Vec<Arc<RwLock<Vec<TransitionEnd>>>>,
    ) -> bool {
        {
            // SkeletalTrapezoidation.cpp:1148 Point a = edge.from->p;
            let a = self.graph[self.graph[edge].from.unwrap()].p;
            // SkeletalTrapezoidation.cpp:1149 Point b = edge.to->p;
            let b = self.graph[self.graph[edge].to.unwrap()].p;
            // SkeletalTrapezoidation.cpp:1150 Point ab = b - a;
            let ab = b - a;
            // SkeletalTrapezoidation.cpp:1151 coord_t ab_size = ab.cast<int64_t>().norm();
            let ab_size = ab.length() as Coord;

            // SkeletalTrapezoidation.cpp:1153 assert(start_pos <= ab_size);
            debug_assert!(start_pos <= ab_size);
            // SkeletalTrapezoidation.cpp:1154 if(start_pos > ab_size)
            if start_pos > ab_size {
                log::warn!("Start position of edge is beyond edge range.");
            }

            // SkeletalTrapezoidation.cpp:1159 bool going_up = end_rest > start_rest;
            let going_up = end_rest > start_rest;

            // SkeletalTrapezoidation.cpp:1161 assert(edge.data.isCentral());
            debug_assert!(self.graph[edge].data.is_central());
            // SkeletalTrapezoidation.cpp:1162 if (!edge.data.isCentral())
            if !self.graph[edge].data.is_central() {
                log::warn!("This function shouldn't generate ends in or beyond non-central regions.");
                // SkeletalTrapezoidation.cpp:1165 return false;
                return false;
            }

            // SkeletalTrapezoidation.cpp:1168 if (end_pos > ab_size)
            if end_pos > ab_size {
                // SkeletalTrapezoidation.cpp:1170 float rest = end_rest - (start_rest - end_rest) * (end_pos - ab_size) / (start_pos - end_pos);
                // C++ `rest` is `float`: the RHS is evaluated in double then truncated to f32.
                let rest: f64 = (end_rest
                    - (start_rest - end_rest) * (end_pos - ab_size) as f64
                        / (start_pos - end_pos) as f64) as f32 as f64;
                // SkeletalTrapezoidation.cpp:1171-1173 asserts
                debug_assert!(rest >= 0.0);
                debug_assert!(rest <= end_rest.max(start_rest));
                debug_assert!(rest >= end_rest.min(start_rest));

                // SkeletalTrapezoidation.cpp:1175 coord_t central_edge_count = 0;
                let mut central_edge_count: Coord = 0;
                // SkeletalTrapezoidation.cpp:1176 for (edge_t* outgoing = edge.next; outgoing && outgoing != edge.twin; outgoing = outgoing->twin->next)
                let twin = self.graph[edge].twin;
                let mut outgoing_opt = self.graph[edge].next;
                while outgoing_opt.is_some() && outgoing_opt != twin {
                    let outgoing = outgoing_opt.unwrap();
                    // SkeletalTrapezoidation.cpp:1178 if (!outgoing->data.isCentral()) continue;
                    if !self.graph[outgoing].data.is_central() {
                        outgoing_opt = self.graph[self.graph[outgoing].twin.unwrap()].next;
                        continue;
                    }
                    // SkeletalTrapezoidation.cpp:1179 central_edge_count++;
                    central_edge_count += 1;
                    outgoing_opt = self.graph[self.graph[outgoing].twin.unwrap()].next;
                }

                // SkeletalTrapezoidation.cpp:1182 bool is_only_going_down = true;
                let mut is_only_going_down = true;
                // SkeletalTrapezoidation.cpp:1183 bool has_recursed = false;
                let mut has_recursed = false;
                // SkeletalTrapezoidation.cpp:1184 for (edge_t* outgoing = edge.next; outgoing && outgoing != edge.twin;)
                let mut outgoing_opt = self.graph[edge].next;
                while outgoing_opt.is_some() && outgoing_opt != twin {
                    let outgoing = outgoing_opt.unwrap();
                    // SkeletalTrapezoidation.cpp:1186 edge_t* next = outgoing->twin->next;
                    let next = self.graph[self.graph[outgoing].twin.unwrap()].next;
                    // SkeletalTrapezoidation.cpp:1187 if (!outgoing->data.isCentral())
                    if !self.graph[outgoing].data.is_central() {
                        // SkeletalTrapezoidation.cpp:1189 outgoing = next; continue;
                        outgoing_opt = next;
                        continue;
                    }
                    // SkeletalTrapezoidation.cpp:1192 if (central_edge_count > 1 && going_up && isGoingDown(outgoing, 0, end_pos - ab_size + transition_half_length, lower_bead_count))
                    if central_edge_count > 1
                        && going_up
                        && self.is_going_down(
                            outgoing,
                            0,
                            end_pos - ab_size + transition_half_length,
                            lower_bead_count,
                        )
                    {
                        // SkeletalTrapezoidation.cpp:1196 outgoing = next; continue;
                        outgoing_opt = next;
                        continue;
                    }
                    // SkeletalTrapezoidation.cpp:1199 bool is_going_down = generateTransitionEnd(*outgoing, 0, end_pos - ab_size, transition_half_length, rest, end_rest, lower_bead_count, edge_transition_ends);
                    let is_going_down = self.generate_transition_end(
                        outgoing,
                        0,
                        end_pos - ab_size,
                        transition_half_length,
                        rest,
                        end_rest,
                        lower_bead_count,
                        edge_transition_ends,
                    );
                    // SkeletalTrapezoidation.cpp:1200 is_only_going_down &= is_going_down;
                    is_only_going_down &= is_going_down;
                    // SkeletalTrapezoidation.cpp:1201 outgoing = next;
                    outgoing_opt = next;
                    // SkeletalTrapezoidation.cpp:1202 has_recursed = true;
                    has_recursed = true;
                }
                // SkeletalTrapezoidation.cpp:1204 if (!going_up || (has_recursed && !is_only_going_down))
                if !going_up || (has_recursed && !is_only_going_down) {
                    // SkeletalTrapezoidation.cpp:1206 edge.to->data.transition_ratio = rest;
                    let target = self.graph[edge].to.unwrap();
                    self.graph[target].data.transition_ratio =
                        rest as f32;
                    // SkeletalTrapezoidation.cpp:1207 edge.to->data.bead_count = lower_bead_count;
                    let target = self.graph[edge].to.unwrap();
                    self.graph[target].data.bead_count =
                        lower_bead_count;
                }
                // SkeletalTrapezoidation.cpp:1209 return is_only_going_down;
                is_only_going_down
            }
            // SkeletalTrapezoidation.cpp:1211 else // end_pos < ab_size
            else {
                // SkeletalTrapezoidation.cpp:1213 bool is_lower_end = end_rest == 0;
                let is_lower_end = end_rest == 0.0;
                // SkeletalTrapezoidation.cpp:1214 coord_t pos = -1;
                let pos: Coord;

                // SkeletalTrapezoidation.cpp:1216 edge_t* upward_edge = nullptr;
                let upward_edge: EdgePtr;
                // SkeletalTrapezoidation.cpp:1217 if (edge.isUpward())
                if self.graph.st_edge(edge).is_upward(&self.graph) {
                    // SkeletalTrapezoidation.cpp:1219 upward_edge = &edge;
                    upward_edge = edge;
                    // SkeletalTrapezoidation.cpp:1220 pos = end_pos;
                    pos = end_pos;
                } else {
                    // SkeletalTrapezoidation.cpp:1224 upward_edge = edge.twin;
                    upward_edge = self.graph[edge].twin.unwrap();
                    // SkeletalTrapezoidation.cpp:1225 pos = ab_size - end_pos;
                    pos = ab_size - end_pos;
                }

                // SkeletalTrapezoidation.cpp:1228 if(!upward_edge->data.hasTransitionEnds())
                if !self.graph[upward_edge].data.has_transition_ends(false) {
                    // SkeletalTrapezoidation.cpp:1231 edge_transition_ends.emplace_back(std::make_shared<std::list<TransitionEnd>>());
                    let new_list = Arc::new(RwLock::new(Vec::<TransitionEnd>::new()));
                    edge_transition_ends.push(new_list.clone());
                    // SkeletalTrapezoidation.cpp:1232 upward_edge->data.setTransitionEnds(edge_transition_ends.back());
                    self.graph[upward_edge].data.set_transition_ends(new_list);
                }
                // SkeletalTrapezoidation.cpp:1234 auto transitions = upward_edge->data.getTransitionEnds();
                let transitions = self.graph[upward_edge].data.get_transition_ends().unwrap();

                // SkeletalTrapezoidation.cpp:1238 assert(pos <= ab_size);
                debug_assert!(pos <= ab_size);
                // SkeletalTrapezoidation.cpp:1239 if (transitions->empty() || pos < transitions->front().pos)
                let front_pos = transitions.read().first().map(|t| t.pos);
                if front_pos.is_none() || pos < front_pos.unwrap() {
                    // SkeletalTrapezoidation.cpp:1241 transitions->emplace_front(pos, lower_bead_count, is_lower_end);
                    transitions.write().insert(
                        0,
                        TransitionEnd::new(pos, lower_bead_count as i32, is_lower_end),
                    );
                } else {
                    // SkeletalTrapezoidation.cpp:1245 transitions->emplace_back(pos, lower_bead_count, is_lower_end);
                    transitions
                        .write()
                        .push(TransitionEnd::new(pos, lower_bead_count as i32, is_lower_end));
                }
                // SkeletalTrapezoidation.cpp:1247 return false;
                false
            }
        }
    }

    // SkeletalTrapezoidation.cpp:1252-1308
    // bool SkeletalTrapezoidation::isGoingDown(edge_t* outgoing, coord_t traveled_dist, coord_t max_dist, coord_t lower_bead_count) const
    pub fn is_going_down(
        &self,
        outgoing: EdgePtr,
        traveled_dist: Coord,
        max_dist: Coord,
        lower_bead_count: Coord,
    ) -> bool {
        {
            let to = self.graph[outgoing].to.unwrap();
            let from = self.graph[outgoing].from.unwrap();
            // SkeletalTrapezoidation.cpp:1256 if (outgoing->to->data.distance_to_boundary == 0)
            if self.graph[to].data.distance_to_boundary == 0 {
                // SkeletalTrapezoidation.cpp:1258 return true;
                return true;
            }
            // SkeletalTrapezoidation.cpp:1260 bool is_upward = outgoing->to->data.distance_to_boundary >= outgoing->from->data.distance_to_boundary;
            let is_upward =
                self.graph[to].data.distance_to_boundary >= self.graph[from].data.distance_to_boundary;
            // SkeletalTrapezoidation.cpp:1261 edge_t* upward_edge = is_upward? outgoing : outgoing->twin;
            let upward_edge = if is_upward {
                outgoing
            } else {
                self.graph[outgoing].twin.unwrap()
            };
            // SkeletalTrapezoidation.cpp:1262 if (outgoing->to->data.bead_count > lower_bead_count + 1)
            if self.graph[to].data.bead_count > lower_bead_count + 1 {
                // SkeletalTrapezoidation.cpp:1264 assert(upward_edge->data.hasTransitions() ...);
                debug_assert!(
                    self.graph[upward_edge].data.has_transitions(false),
                    "If the bead count is going down there has to be a transition mid!"
                );
                // SkeletalTrapezoidation.cpp:1265 if(!upward_edge->data.hasTransitions())
                if !self.graph[upward_edge].data.has_transitions(false) {
                    log::warn!("If the bead count is going down there has to be a transition mid!");
                }
                // SkeletalTrapezoidation.cpp:1269 return false;
                return false;
            }
            // SkeletalTrapezoidation.cpp:1271 coord_t length = (outgoing->to->p - outgoing->from->p).cast<int64_t>().norm();
            let length = (self.graph[to].p - self.graph[from].p).length() as Coord;
            // SkeletalTrapezoidation.cpp:1272 if (upward_edge->data.hasTransitions())
            if self.graph[upward_edge].data.has_transitions(false) {
                // SkeletalTrapezoidation.cpp:1274 auto& transition_mids = *upward_edge->data.getTransitions();
                let transition_mids_arc = self.graph[upward_edge].data.get_transitions().unwrap();
                let transition_mids = transition_mids_arc.read();
                // SkeletalTrapezoidation.cpp:1275 TransitionMiddle& mid = is_upward? transition_mids.front() : transition_mids.back();
                let mid = if is_upward {
                    transition_mids.first().unwrap()
                } else {
                    transition_mids.last().unwrap()
                };
                // SkeletalTrapezoidation.cpp:1276-1281
                if mid.lower_bead_count as Coord == lower_bead_count
                    && ((is_upward && mid.pos + traveled_dist < max_dist)
                        || (!is_upward && length - mid.pos + traveled_dist < max_dist))
                {
                    // SkeletalTrapezoidation.cpp:1282 return true;
                    return true;
                }
            }
            // SkeletalTrapezoidation.cpp:1285 if (traveled_dist + length > max_dist)
            if traveled_dist + length > max_dist {
                // SkeletalTrapezoidation.cpp:1287 return false;
                return false;
            }
            // SkeletalTrapezoidation.cpp:1289 if (outgoing->to->data.bead_count <= lower_bead_count && !(outgoing->to->data.bead_count == lower_bead_count && outgoing->to->data.transition_ratio > 0.0))
            if self.graph[to].data.bead_count <= lower_bead_count
                && !(self.graph[to].data.bead_count == lower_bead_count
                    && self.graph[to].data.transition_ratio > 0.0)
            {
                // SkeletalTrapezoidation.cpp:1292 return true;
                return true;
            }

            // SkeletalTrapezoidation.cpp:1295 bool is_only_going_down = true;
            let mut is_only_going_down = true;
            // SkeletalTrapezoidation.cpp:1296 bool has_recursed = false;
            let mut has_recursed = false;
            // SkeletalTrapezoidation.cpp:1297 for (edge_t* next = outgoing->next; next && next != outgoing->twin; next = next->twin->next)
            let twin = self.graph[outgoing].twin;
            let mut next_opt = self.graph[outgoing].next;
            while next_opt.is_some() && next_opt != twin {
                let next = next_opt.unwrap();
                // SkeletalTrapezoidation.cpp:1299 if (!next->data.isCentral())
                if !self.graph[next].data.is_central() {
                    // SkeletalTrapezoidation.cpp:1301 continue;
                    next_opt = self.graph[self.graph[next].twin.unwrap()].next;
                    continue;
                }
                // SkeletalTrapezoidation.cpp:1303 bool is_going_down = isGoingDown(next, traveled_dist + length, max_dist, lower_bead_count);
                let is_going_down = self.is_going_down(next, traveled_dist + length, max_dist, lower_bead_count);
                // SkeletalTrapezoidation.cpp:1304 is_only_going_down &= is_going_down;
                is_only_going_down &= is_going_down;
                // SkeletalTrapezoidation.cpp:1305 has_recursed = true;
                has_recursed = true;
                next_opt = self.graph[self.graph[next].twin.unwrap()].next;
            }
            // SkeletalTrapezoidation.cpp:1307 return has_recursed && is_only_going_down;
            has_recursed && is_only_going_down
        }
    }

    // SkeletalTrapezoidation.cpp:1318-1382
    // void SkeletalTrapezoidation::applyTransitions(ptr_vector_t<std::list<TransitionEnd>>& edge_transition_ends)
    pub fn apply_transitions(
        &mut self,
        edge_transition_ends: &mut Vec<Arc<RwLock<Vec<TransitionEnd>>>>,
    ) {
        {
            // SkeletalTrapezoidation.cpp:1320 for (edge_t& edge : graph.edges)
            let edges: Vec<EdgePtr> = self
                .graph
                .edges
                .iter()
                .collect();
            for edge in &edges {
                let edge = *edge;
                let twin = self.graph[edge].twin.unwrap();
                // SkeletalTrapezoidation.cpp:1322 if (edge.twin->data.hasTransitionEnds())
                if self.graph[twin].data.has_transition_ends(false) {
                    // SkeletalTrapezoidation.cpp:1324 coord_t length = (edge.from->p - edge.to->p).cast<int64_t>().norm();
                    let length = (self.graph[self.graph[edge].from.unwrap()].p - self.graph[self.graph[edge].to.unwrap()].p)
                        .length() as Coord;
                    // SkeletalTrapezoidation.cpp:1325 auto& twin_transition_ends = *edge.twin->data.getTransitionEnds();
                    let twin_transition_ends = self.graph[twin].data.get_transition_ends().unwrap();
                    // SkeletalTrapezoidation.cpp:1326 if (! edge.data.hasTransitionEnds())
                    if !self.graph[edge].data.has_transition_ends(false) {
                        // SkeletalTrapezoidation.cpp:1328 edge_transition_ends.emplace_back(std::make_shared<std::list<TransitionEnd>>());
                        let new_list = Arc::new(RwLock::new(Vec::<TransitionEnd>::new()));
                        edge_transition_ends.push(new_list.clone());
                        // SkeletalTrapezoidation.cpp:1329 edge.data.setTransitionEnds(edge_transition_ends.back());
                        self.graph[edge].data.set_transition_ends(new_list);
                    }
                    // SkeletalTrapezoidation.cpp:1331 auto& transition_ends = *edge.data.getTransitionEnds();
                    let transition_ends = self.graph[edge].data.get_transition_ends().unwrap();
                    // SkeletalTrapezoidation.cpp:1332 for (TransitionEnd& end : twin_transition_ends)
                    let twin_ends: Vec<TransitionEnd> = twin_transition_ends.read().clone();
                    for end in &twin_ends {
                        // SkeletalTrapezoidation.cpp:1334 transition_ends.emplace_back(length - end.pos, end.lower_bead_count, end.is_lower_end);
                        transition_ends.write().push(TransitionEnd::new(
                            length - end.pos,
                            end.lower_bead_count,
                            end.is_lower_end,
                        ));
                    }
                    // SkeletalTrapezoidation.cpp:1336 twin_transition_ends.clear();
                    twin_transition_ends.write().clear();
                }
            }

            // SkeletalTrapezoidation.cpp:1340 for (edge_t& edge : graph.edges)
            //
            // insertNode appends to graph.edges / graph.nodes, so snapshot the edge
            // set up front (matches the C++ which iterates the pre-existing list while
            // the new edges are appended after `end()`).
            for edge in &edges {
                let edge = *edge;
                // SkeletalTrapezoidation.cpp:1342 if (! edge.data.hasTransitionEnds())
                if !self.graph[edge].data.has_transition_ends(false) {
                    // SkeletalTrapezoidation.cpp:1344 continue;
                    continue;
                }

                // SkeletalTrapezoidation.cpp:1347 assert(edge.data.isCentral());
                debug_assert!(self.graph[edge].data.is_central());

                // SkeletalTrapezoidation.cpp:1349 auto& transitions = *edge.data.getTransitionEnds();
                let transitions_arc = self.graph[edge].data.get_transition_ends().unwrap();
                // SkeletalTrapezoidation.cpp:1350 transitions.sort([](const TransitionEnd& a, const TransitionEnd& b) { return a.pos < b.pos; });
                transitions_arc.write().sort_by(|a, b| a.pos.cmp(&b.pos));

                // SkeletalTrapezoidation.cpp:1352 node_t* from = edge.from;
                let from = self.graph[edge].from.unwrap();
                // SkeletalTrapezoidation.cpp:1353 node_t* to = edge.to;
                let to = self.graph[edge].to.unwrap();
                // SkeletalTrapezoidation.cpp:1354 Point a = from->p;
                let a = self.graph[from].p;
                // SkeletalTrapezoidation.cpp:1355 Point b = to->p;
                let b = self.graph[to].p;
                // SkeletalTrapezoidation.cpp:1356 Point ab = b - a;
                let ab = b - a;
                // SkeletalTrapezoidation.cpp:1357 coord_t ab_size = (ab).cast<int64_t>().norm();
                let ab_size = ab.length() as Coord;

                // SkeletalTrapezoidation.cpp:1359 edge_t* last_edge_replacing_input = &edge;
                let mut last_edge_replacing_input = edge;
                // SkeletalTrapezoidation.cpp:1360 for (TransitionEnd& transition_end : transitions)
                let transitions: Vec<TransitionEnd> = transitions_arc.read().clone();
                for transition_end in &transitions {
                    // SkeletalTrapezoidation.cpp:1362 coord_t new_node_bead_count = transition_end.is_lower_end? transition_end.lower_bead_count : transition_end.lower_bead_count + 1;
                    let new_node_bead_count: Coord = if transition_end.is_lower_end {
                        transition_end.lower_bead_count as Coord
                    } else {
                        transition_end.lower_bead_count as Coord + 1
                    };
                    // SkeletalTrapezoidation.cpp:1363 coord_t end_pos = transition_end.pos;
                    let end_pos = transition_end.pos;
                    // SkeletalTrapezoidation.cpp:1364 node_t* close_node = (end_pos < ab_size / 2)? from : to;
                    let close_node = if end_pos < ab_size / 2 { from } else { to };
                    // SkeletalTrapezoidation.cpp:1365 if ((end_pos < snap_dist || end_pos > ab_size - snap_dist) && close_node->data.bead_count == new_node_bead_count)
                    if (end_pos < snap_dist() || end_pos > ab_size - snap_dist())
                        && self.graph[close_node].data.bead_count == new_node_bead_count
                    {
                        // SkeletalTrapezoidation.cpp:1369 assert(end_pos <= ab_size);
                        debug_assert!(end_pos <= ab_size);
                        // SkeletalTrapezoidation.cpp:1370 close_node->data.transition_ratio = 0;
                        self.graph[close_node].data.transition_ratio = 0.0;
                        // SkeletalTrapezoidation.cpp:1371 continue;
                        continue;
                    }
                    // SkeletalTrapezoidation.cpp:1373 Point mid = a + normal(ab, end_pos);
                    let mid = a + normal(ab, end_pos);

                    // SkeletalTrapezoidation.cpp:1375-1379 asserts + insertNode
                    debug_assert!(self.graph[last_edge_replacing_input].data.is_central());
                    debug_assert!(
                        self.graph[last_edge_replacing_input].data.edge_type != EdgeType::ExtraVd
                    );
                    // SkeletalTrapezoidation.cpp:1377 last_edge_replacing_input = graph.insertNode(last_edge_replacing_input, mid, new_node_bead_count);
                    last_edge_replacing_input =
                        self.graph.insert_node(last_edge_replacing_input, mid, new_node_bead_count);
                    debug_assert!(
                        self.graph[last_edge_replacing_input].data.edge_type != EdgeType::ExtraVd
                    );
                    debug_assert!(self.graph[last_edge_replacing_input].data.is_central());
                }
            }
        }
    }

    // SkeletalTrapezoidation.cpp:1384-1403
    // bool SkeletalTrapezoidation::isEndOfCentral(const edge_t& edge_to) const
    pub fn is_end_of_central(&self, edge_to: EdgePtr) -> bool {
        {
            // SkeletalTrapezoidation.cpp:1386 if (!edge_to.data.isCentral())
            if !self.graph[edge_to].data.is_central() {
                // SkeletalTrapezoidation.cpp:1388 return false;
                return false;
            }
            // SkeletalTrapezoidation.cpp:1390 if (!edge_to.next)
            if self.graph[edge_to].next.is_none() {
                // SkeletalTrapezoidation.cpp:1392 return true;
                return true;
            }
            // SkeletalTrapezoidation.cpp:1394 for (const edge_t* edge = edge_to.next; edge && edge != edge_to.twin; edge = edge->twin->next)
            let twin = self.graph[edge_to].twin;
            let mut edge_opt = self.graph[edge_to].next;
            while edge_opt.is_some() && edge_opt != twin {
                let edge = edge_opt.unwrap();
                // SkeletalTrapezoidation.cpp:1396 if (edge->data.isCentral())
                if self.graph[edge].data.is_central() {
                    // SkeletalTrapezoidation.cpp:1398 return false;
                    return false;
                }
                // SkeletalTrapezoidation.cpp:1400 assert(edge->twin);
                debug_assert!(self.graph[edge].twin.is_some());
                edge_opt = self.graph[self.graph[edge].twin.unwrap()].next;
            }
            // SkeletalTrapezoidation.cpp:1402 return true;
            true
        }
    }

    //
    // ^^^^^^^^^^^^^^^^^^^^^
    //    TRANSTISIONING
    // =====================
    //  TOOLPATH GENERATION
    // vvvvvvvvvvvvvvvvvvvvv
    //

    // SkeletalTrapezoidation.cpp:1477-1581
    // void SkeletalTrapezoidation::generateSegments()
    pub fn generate_segments(&mut self) {
        {
            // R547: graph size at the same point as the C++ GRAPHPROBE, to test
            // whether our ~5x deficit in `compute` calls is a smaller skeleton or
            // a different share of nodes carrying a bead count.
            if crate::probe_enabled("GRAPHPROBE") {
                let n_up = self
                    .graph
                    .edges
                    .values()
                    .filter(|e| e.base.prev.is_some() && e.base.next.is_some() && e.is_upward(&self.graph))
                    .count();
                let n_bead = self
                    .graph
                    .nodes
                    .values()
                    .filter(|n| n.base.data.bead_count > 0)
                    .count();
                graphprobe(self.graph.nodes.len(), self.graph.edges.len(), n_up, n_bead);
            }
            // SkeletalTrapezoidation.cpp:1479 std::vector<edge_t*> upward_quad_mids;
            let mut upward_quad_mids: Vec<EdgePtr> = Vec::new();
            // SkeletalTrapezoidation.cpp:1480 for (edge_t& edge : graph.edges)
            for edge in self.graph.edges.iter() {
                // SkeletalTrapezoidation.cpp:1482 if (edge.prev && edge.next && edge.isUpward())
                if self.graph[edge].prev.is_some() && self.graph[edge].next.is_some() && self.graph.st_edge(edge).is_upward(&self.graph) {
                    // SkeletalTrapezoidation.cpp:1484 upward_quad_mids.emplace_back(&edge);
                    upward_quad_mids.push(edge);
                }
            }

            // SkeletalTrapezoidation.cpp:1488 std::sort(upward_quad_mids.begin(), upward_quad_mids.end(), [](edge_t* a, edge_t* b) { ... });
            //
            // R691 — the C++ lambda is a STRICT WEAK ORDERING passed to std::sort.
            // Two elements are EQUIVALENT when neither less(a,b) nor less(b,a), and
            // the lambda has an explicit "Ordering is not important" branch at
            // :1510, so equivalents certainly occur. Translating `less` as
            // `if less(a,b) { Less } else { Greater }` — as this comparator did
            // before R691 — never yields `Equal`, so compare(a,b) and compare(b,a)
            // BOTH report Greater. That is an INCONSISTENT comparator: `sort_by`
            // documents the resulting order as unspecified for such a comparator,
            // and because the merge takes the right-hand element whenever the left
            // is not <=, every equivalent run comes out REVERSED. Stability is not
            // the issue and never was — a stable sort preserves input order only
            // for pairs the comparator calls Equal, and this one called none.
            //
            // The consumers are order-sensitive and self-affecting:
            // propagateBeadingsUpward walks this array in REVERSE (:1610) and
            // propagateBeadingsDownward walks it FORWARD (:1639), each seeding
            // beadings that change later `hasBeading()` tests.
            let uqm_less = |a: EdgePtr, b: EdgePtr| -> bool {
                let a_to_dtb = self.graph[self.graph[a].to.unwrap()].data.distance_to_boundary;
                let b_to_dtb = self.graph[self.graph[b].to.unwrap()].data.distance_to_boundary;
                let a_from_dtb = self.graph[self.graph[a].from.unwrap()].data.distance_to_boundary;
                let b_from_dtb = self.graph[self.graph[b].from.unwrap()].data.distance_to_boundary;
                // The C++ comparator returns a `bool` (a<b ordering). The `less` body:
                let less = || -> bool {
                    // SkeletalTrapezoidation.cpp:1490 if (a->to->...dtb == b->to->...dtb)
                    if a_to_dtb == b_to_dtb {
                        // SkeletalTrapezoidation.cpp:1492-1493 if (a->from==a->to && b->from==b->to)
                        if a_from_dtb == a_to_dtb && b_from_dtb == b_to_dtb {
                            // SkeletalTrapezoidation.cpp:1495 coord_t max = std::numeric_limits<coord_t>::max();
                            let max = Coord::MAX;
                            // SkeletalTrapezoidation.cpp:1496 a_dist_from_up = std::min(a->distToGoUp(max), a->twin->distToGoUp(max)) - (a->to->p - a->from->p).norm();
                            let a_seg = (self.graph[self.graph[a].to.unwrap()].p
                                - self.graph[self.graph[a].from.unwrap()].p)
                                .length() as Coord;
                            let a_dist_from_up = std::cmp::min(
                                self.graph.st_edge(a).dist_to_go_up(&self.graph).unwrap_or(max),
                                self.graph.st_edge(self.graph[a].twin.unwrap()).dist_to_go_up(&self.graph).unwrap_or(max),
                            ) - a_seg;
                            // SkeletalTrapezoidation.cpp:1497 b_dist_from_up similarly
                            let b_seg = (self.graph[self.graph[b].to.unwrap()].p
                                - self.graph[self.graph[b].from.unwrap()].p)
                                .length() as Coord;
                            let b_dist_from_up = std::cmp::min(
                                self.graph.st_edge(b).dist_to_go_up(&self.graph).unwrap_or(max),
                                self.graph.st_edge(self.graph[b].twin.unwrap()).dist_to_go_up(&self.graph).unwrap_or(max),
                            ) - b_seg;
                            // SkeletalTrapezoidation.cpp:1498 return a_dist_from_up < b_dist_from_up;
                            a_dist_from_up < b_dist_from_up
                        }
                        // SkeletalTrapezoidation.cpp:1500 else if (a->from==a->to)
                        else if a_from_dtb == a_to_dtb {
                            // SkeletalTrapezoidation.cpp:1502 return true;
                            true
                        }
                        // SkeletalTrapezoidation.cpp:1504 else if (b->from==b->to)
                        else if b_from_dtb == b_to_dtb {
                            // SkeletalTrapezoidation.cpp:1506 return false;
                            false
                        } else {
                            // SkeletalTrapezoidation.cpp:1510 Ordering is not important -> falls through to line 1513
                            a_to_dtb > b_to_dtb
                        }
                    } else {
                        // SkeletalTrapezoidation.cpp:1513 return a->to->...dtb > b->to->...dtb;
                        a_to_dtb > b_to_dtb
                    }
                };
                less()
            };

            // R946: opt_in_gate ARACHNE_UQM_LIBCXX_SORT (off unless `=1`). The pin sorts with
            // `std::sort` (SkeletalTrapezoidation.cpp:1488), libc++'s introsort, which is not
            // stable: equivalent edges (the "Ordering is not important" branch, :1508-1511, and
            // equal flat distances) come out in introsort's order, not in the input order a stable
            // sort keeps. Faithful: with it (and ARACHNE_FIXSELF_PIN) every Arachne dump of Majora's
            // layers 0-3 equals a single-thread twin of the pin. Faithful since R1049, when the
            // Majora and H2D references became the one-thread slicer_cli's (it was opt-in because
            // it lowered Majora by 126 lines against the kept multi-threaded run, all on the first
            // layer, where two runs of that program differ). =0: the stable `sort_by` below, the
            // arm until R945.
            if crate::faithful_gate("ARACHNE_UQM_LIBCXX_SORT") {
                crate::clipper::libcxx_sort(&mut upward_quad_mids, |a, b| uqm_less(*a, *b));
            } else {
            upward_quad_mids.sort_by(|&a, &b| {
                if uqm_less(a, b) {
                    std::cmp::Ordering::Less
                } else if !crate::faithful_gate("UQM_STRICT_WEAK") {
                    // Pre-R691 behaviour: report Greater even for equivalents.
                    std::cmp::Ordering::Greater
                } else if uqm_less(b, a) {
                    std::cmp::Ordering::Greater
                } else {
                    std::cmp::Ordering::Equal
                }
            });
            }

            // R691 — count how often the comparator reports EQUIVALENT among the
            // pairs the SORTED array actually places next to each other. This is
            // what bounds how much the equivalence handling can matter: near-zero
            // adjacent ties would mean the ordering of equivalents is inert.
            if crate::probe_enabled("TIEDENS") {
                let mut t = 0u64;
                for w in upward_quad_mids.windows(2) {
                    if !uqm_less(w[0], w[1]) && !uqm_less(w[1], w[0]) {
                        t += 1;
                    }
                }
                tiedens_tick(upward_quad_mids.len() as u64, t);
            }

            // SkeletalTrapezoidation.cpp:1516 ptr_vector_t<BeadingPropagation> node_beadings;
            let mut node_beadings: Vec<Arc<RwLock<BeadingPropagation>>> = Vec::new();
            // SkeletalTrapezoidation.cpp:1517 { // Store beading
                // SkeletalTrapezoidation.cpp:1518 for (node_t& node : graph.nodes)
                let nodes: Vec<NodePtr> = self
                    .graph
                    .nodes
                    .iter()
                    .collect();
                for node in nodes {
                    let node_data_bead_count = self.graph[node].data.bead_count;
                    // SkeletalTrapezoidation.cpp:1520 if (node.data.bead_count <= 0)
                    if node_data_bead_count <= 0 {
                        // SkeletalTrapezoidation.cpp:1522 continue;
                        continue;
                    }
                    let dtb = self.graph[node].data.distance_to_boundary;
                    // SkeletalTrapezoidation.cpp:1524 if (node.data.transition_ratio == 0)
                    if self.graph[node].data.transition_ratio == 0.0 {
                        // SkeletalTrapezoidation.cpp:1526 node_beadings.emplace_back(new BeadingPropagation(beading_strategy.compute(node.data.distance_to_boundary * 2, node.data.bead_count)));
                        let _c = self.beading_strategy.compute(dtb * 2, node_data_bead_count);
                        if crate::probe_enabled("BEADPROBE") {
                            beadprobe(dtb * 2, node_data_bead_count, &_c.bead_widths);
                        }
                        let bp = Arc::new(RwLock::new(BeadingPropagation::new(_c)));
                        node_beadings.push(bp.clone());
                        // SkeletalTrapezoidation.cpp:1527 node.data.setBeading(node_beadings.back());
                        self.graph[node].data.set_beading(bp.clone());
                        // SkeletalTrapezoidation.cpp:1528 assert(node_beadings.back()->beading.total_thickness == node.data.distance_to_boundary * 2);
                        debug_assert!(bp.read().beading.total_thickness == dtb * 2);
                        // SkeletalTrapezoidation.cpp:1529 if(node_beadings.back()->beading.total_thickness != node.data.distance_to_boundary * 2)
                        if bp.read().beading.total_thickness != dtb * 2 {
                            log::warn!("If transitioning to an endpoint (ratio 0), the node should be exactly in the middle.");
                        }
                    } else {
                        // SkeletalTrapezoidation.cpp:1536 Beading low_count_beading = beading_strategy.compute(node.data.distance_to_boundary * 2, node.data.bead_count);
                        let low_count_beading = self.beading_strategy.compute(dtb * 2, node_data_bead_count);
                        // SkeletalTrapezoidation.cpp:1537 Beading high_count_beading = beading_strategy.compute(node.data.distance_to_boundary * 2, node.data.bead_count + 1);
                        let high_count_beading =
                            self.beading_strategy.compute(dtb * 2, node_data_bead_count + 1);
                        // SkeletalTrapezoidation.cpp:1538 Beading merged = interpolate(low_count_beading, 1.0 - node.data.transition_ratio, high_count_beading);
                        let merged = self.interpolate((
                            &low_count_beading,
                            1.0 - self.graph[node].data.transition_ratio as f64,
                            &high_count_beading,
                        ));
                        // SkeletalTrapezoidation.cpp:1539 node_beadings.emplace_back(new BeadingPropagation(merged));
                        let bp = Arc::new(RwLock::new(BeadingPropagation::new(merged.clone())));
                        node_beadings.push(bp.clone());
                        // SkeletalTrapezoidation.cpp:1540 node.data.setBeading(node_beadings.back());
                        self.graph[node].data.set_beading(bp);
                        // SkeletalTrapezoidation.cpp:1541 assert(merged.total_thickness == node.data.distance_to_boundary * 2);
                        debug_assert!(merged.total_thickness == dtb * 2);
                        // SkeletalTrapezoidation.cpp:1542 if(merged.total_thickness != node.data.distance_to_boundary * 2)
                        if merged.total_thickness != dtb * 2 {
                            log::warn!("If merging two beads, the new bead must be exactly in the middle.");
                        }
                    }
                }
            // SkeletalTrapezoidation.cpp:1548 }

            // R662 — UQM. `UPPROBE` measures the `to->bead_count >= 0` skip DURING the
            // upward walk (69.97% ours vs 64.71% C++), but the walk SEEDS as it goes, so
            // that figure mixes two causes: members whose target already had a bead_count
            // before the pass started, and members whose target was seeded by an EARLIER
            // member of the same list. This census separates them by reading the list
            // once, here, after the sort and before the pass mutates anything.
            //   n_list      list size per generate() call
            //   pre_bc      members whose `to.bead_count >= 0` ALREADY, pre-pass
            //   distinct_to distinct `to` nodes across the list -- if several edges share
            //               a target, the first seeds it and the rest necessarily skip,
            //               which is an ORDERING/multiplicity effect, not composition
            //   graph nodes / nodes with bead_count >= 0, for the R588 baseline
            if crate::probe_enabled("UQM") {
                use std::collections::BTreeSet;
                use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
                static CALLS: AtomicU64 = AtomicU64::new(0);
                static N_LIST: AtomicU64 = AtomicU64::new(0);
                static PRE_BC: AtomicU64 = AtomicU64::new(0);
                static DISTINCT_TO: AtomicU64 = AtomicU64::new(0);
                static DISTINCT_TO_BC: AtomicU64 = AtomicU64::new(0);
                static G_NODES: AtomicU64 = AtomicU64::new(0);
                static G_NODES_BC: AtomicU64 = AtomicU64::new(0);
                static SURV: AtomicU64 = AtomicU64::new(0);
                static SURV_FROM_HAS: AtomicU64 = AtomicU64::new(0);
                #[allow(clippy::declare_interior_mutable_const)]
                const Z: AtomicU64 = AtomicU64::new(0);
                static SURV_BIN: [AtomicU64; 10] = [Z; 10];
                static SURV_BIN_HAS: [AtomicU64; 10] = [Z; 10];
                static DTB_MAX: AtomicU64 = AtomicU64::new(0);
                static DTB_SUM: AtomicU64 = AtomicU64::new(0);
                static G_SHALLOW: AtomicU64 = AtomicU64::new(0);
                static GE_SHALLOW: AtomicU64 = AtomicU64::new(0);
                static GE_SHALLOW_UP: AtomicU64 = AtomicU64::new(0);
                {
                    let mut tos: BTreeSet<usize> = BTreeSet::new();
                    let mut tos_bc: BTreeSet<usize> = BTreeSet::new();
                    let mut pre = 0u64;
                    // R663 — the `from` side, pre-pass. R662 factored the seed deficit
                    // into 1.17x (guard 1, list composition) x 1.44x (guard 2,
                    // `!from.hasBeading()`), and guard 2 is the order-sensitive one.
                    // Split it: FROM_HAS_PRE is what the walk starts with, and any
                    // excess seeds beyond that came from the pass feeding itself.
                    // Restricted to members that SURVIVE guard 1, since that is the
                    // population guard 2 actually sees.
                    for &e in upward_quad_mids.iter() {
                        let to = self.graph[e].to.unwrap();
                        let key = to.0;
                        tos.insert(key);
                        if self.graph[to].data.bead_count >= 0 {
                            pre += 1;
                            tos_bc.insert(key);
                        } else {
                            SURV.fetch_add(1, Relaxed);
                            // R665 — decompose the static base by DEPTH. The base is a
                            // conditional rate, so a gap in it is either a different
                            // depth MIX or a different rate AT a given depth. Bucket
                            // `from.distance_to_boundary` in 0.2 mm steps (crate scale
                            // is 1e5 units/mm, so 20_000 per bucket; the C++ probe uses
                            // 200_000 for its 1e6 scale — same millimetres).
                            let f = self.graph[e].from.unwrap();
                            let b = ((self.graph[f].data.distance_to_boundary.max(0) as i64
                                / 20_000) as usize)
                                .min(9);
                            SURV_BIN[b].fetch_add(1, Relaxed);
                            // R665 — RAW max, to rule out a scale error before the
                            // depth rows are read as a finding (R633's 1e5/1e6 trap).
                            let raw = self.graph[f].data.distance_to_boundary.max(0) as u64;
                            DTB_MAX.fetch_max(raw, Relaxed);
                            DTB_SUM.fetch_add(raw, Relaxed);
                            if self.graph[f].data.has_beading() {
                                SURV_FROM_HAS.fetch_add(1, Relaxed);
                                SURV_BIN_HAS[b].fetch_add(1, Relaxed);
                            }
                        }
                    }
                    N_LIST.fetch_add(upward_quad_mids.len() as u64, Relaxed);
                    PRE_BC.fetch_add(pre, Relaxed);
                    DISTINCT_TO.fetch_add(tos.len() as u64, Relaxed);
                    DISTINCT_TO_BC.fetch_add(tos_bc.len() as u64, Relaxed);
                }
                let mut gn = 0u64;
                let mut gbc = 0u64;
                let mut gshallow = 0u64;
                for nd in self.graph.nodes.values() {
                    gn += 1;
                    if nd.base.data.bead_count >= 0 {
                        gbc += 1;
                    }
                    // R666 — whole-graph near-boundary counts. R665 localised the base
                    // gap to a single depth bucket (<0.2mm), where C++ has 3.0x our
                    // count of survivor edges. Shares cannot say whether that is fewer
                    // such EDGES in our graph or a filter dropping them, so count both
                    // absolutely: nodes under 0.2mm, edges with BOTH endpoints under it,
                    // and how many of those pass `prev && next && isUpward()`.
                    if nd.base.data.distance_to_boundary < 20_000 {
                        gshallow += 1;
                    }
                }
                let mut ge_shallow = 0u64;
                let mut ge_shallow_up = 0u64;
                for eg in self.graph.edges.values() {
                    let (f, t) = (eg.base.from, eg.base.to);
                    if let (Some(f), Some(t)) = (f, t) {
                        if self.graph[f].data.distance_to_boundary < 20_000
                            && self.graph[t].data.distance_to_boundary < 20_000
                        {
                            ge_shallow += 1;
                            if eg.base.prev.is_some() && eg.base.next.is_some() && eg.is_upward(&self.graph) {
                                ge_shallow_up += 1;
                            }
                        }
                    }
                }
                G_SHALLOW.fetch_add(gshallow, Relaxed);
                GE_SHALLOW.fetch_add(ge_shallow, Relaxed);
                GE_SHALLOW_UP.fetch_add(ge_shallow_up, Relaxed);
                G_NODES.fetch_add(gn, Relaxed);
                G_NODES_BC.fetch_add(gbc, Relaxed);
                let c = CALLS.fetch_add(1, Relaxed) + 1;
                if c % 2_000 == 0 {
                    let (nl, pb) = (N_LIST.load(Relaxed), PRE_BC.load(Relaxed));
                    let (dt, dtb) = (DISTINCT_TO.load(Relaxed), DISTINCT_TO_BC.load(Relaxed));
                    let (gn2, gb2) = (G_NODES.load(Relaxed), G_NODES_BC.load(Relaxed));
                    eprintln!(
                        "[UQM] calls={c} list/call={:.2} PRE bead_count>=0 in list={:.4} ({}/{}) |                          distinct_to/call={:.2} edges_per_to={:.4} distinct_to with bc>=0={:.4} |                          GRAPH nodes/call={:.2} node bc>=0={:.4} | PRE-PASS survivors={} from.hasBeading={:.4}",
                        nl as f64 / c as f64,
                        pb as f64 / nl.max(1) as f64, pb, nl,
                        dt as f64 / c as f64,
                        nl as f64 / dt.max(1) as f64,
                        dtb as f64 / dt.max(1) as f64,
                        gn2 as f64 / c as f64,
                        gb2 as f64 / gn2.max(1) as f64,
                        SURV.load(Relaxed),
                        SURV_FROM_HAS.load(Relaxed) as f64 / SURV.load(Relaxed).max(1) as f64,
                    );
                    eprintln!(
                        "[UQMSHALLOW] per generate() call: nodes<0.2mm={:.3} edges(both<0.2mm)={:.3} \
                         of those isUpward+prev+next={:.3} (pass rate {:.4}) | all nodes/call={:.2}",
                        G_SHALLOW.load(Relaxed) as f64 / c as f64,
                        GE_SHALLOW.load(Relaxed) as f64 / c as f64,
                        GE_SHALLOW_UP.load(Relaxed) as f64 / c as f64,
                        GE_SHALLOW_UP.load(Relaxed) as f64 / GE_SHALLOW.load(Relaxed).max(1) as f64,
                        gn2 as f64 / c as f64,
                    );
                    let mix: Vec<f64> = (0..10)
                        .map(|i| SURV_BIN[i].load(Relaxed) as f64 / SURV.load(Relaxed).max(1) as f64)
                        .collect();
                    let rate: Vec<f64> = (0..10)
                        .map(|i| {
                            SURV_BIN_HAS[i].load(Relaxed) as f64
                                / SURV_BIN[i].load(Relaxed).max(1) as f64
                        })
                        .collect();
                    eprintln!(
                        "[UQMDEPTH] raw dtb max={} mean={:.0} (crate scale 1e5/mm => {:.3}mm / {:.3}mm)\n  bucket = 0.2mm each, 0..9\n  mix ={}\n  rate={}",
                        DTB_MAX.load(Relaxed),
                        DTB_SUM.load(Relaxed) as f64 / SURV.load(Relaxed).max(1) as f64,
                        DTB_MAX.load(Relaxed) as f64 * crate::libslic3r::scaling_factor(),
                        DTB_SUM.load(Relaxed) as f64 / SURV.load(Relaxed).max(1) as f64 * crate::libslic3r::scaling_factor(),
                        mix.iter().map(|v| format!(" {:.4}", v)).collect::<String>(),
                        rate.iter().map(|v| format!(" {:.4}", v)).collect::<String>(),
                    );
                }
            }

            // SkeletalTrapezoidation.cpp:1555 propagateBeadingsUpward(upward_quad_mids, node_beadings);
            self.propagate_beadings_upward(&mut upward_quad_mids, &mut node_beadings);

            // SkeletalTrapezoidation.cpp:1561 propagateBeadingsDownward(upward_quad_mids, node_beadings);
            self.propagate_beadings_downward((upward_quad_mids.as_mut_slice(), &mut node_beadings));

            // SkeletalTrapezoidation.cpp:1567 ptr_vector_t<LineJunctions> edge_junctions;
            let mut edge_junctions: Vec<Arc<RwLock<LineJunctions>>> = Vec::new();
            // SkeletalTrapezoidation.cpp:1568 generateJunctions(node_beadings, edge_junctions);
            self.generate_junctions(&mut node_beadings, &mut edge_junctions);

            // SkeletalTrapezoidation.cpp:1574 connectJunctions(edge_junctions);
            self.connect_junctions(&mut edge_junctions);

            // SkeletalTrapezoidation.cpp:1576 generateLocalMaximaSingleBeads();
            self.generate_local_maxima_single_beads();
        }
    }

    // SkeletalTrapezoidation.cpp:1583-1606
    // SkeletalTrapezoidation::edge_t* SkeletalTrapezoidation::getQuadMaxRedgeTo(edge_t* quad_start_edge)
    pub fn get_quad_max_redge_to(&self, quad_start_edge: EdgePtr) -> EdgePtr {
        {
            // SkeletalTrapezoidation.cpp:1585 assert(quad_start_edge->prev == nullptr);
            debug_assert!(self.graph[quad_start_edge].prev.is_none());
            // SkeletalTrapezoidation.cpp:1586 assert(quad_start_edge->from->data.distance_to_boundary == 0);
            debug_assert!(
                self.graph[self.graph[quad_start_edge].from.unwrap()].data.distance_to_boundary == 0
            );
            // SkeletalTrapezoidation.cpp:1587 coord_t max_R = -1;
            let mut max_r: Coord = -1;
            // SkeletalTrapezoidation.cpp:1588 edge_t* ret = nullptr;
            let mut ret: Option<EdgePtr> = None;
            // SkeletalTrapezoidation.cpp:1589 for (edge_t* edge = quad_start_edge; edge; edge = edge->next)
            let mut edge_opt = Some(quad_start_edge);
            while let Some(edge) = edge_opt {
                // SkeletalTrapezoidation.cpp:1591 coord_t r = edge->to->data.distance_to_boundary;
                let r = self.graph[self.graph[edge].to.unwrap()].data.distance_to_boundary;
                // SkeletalTrapezoidation.cpp:1592 if (r > max_R)
                if r > max_r {
                    // SkeletalTrapezoidation.cpp:1594 max_R = r;
                    max_r = r;
                    // SkeletalTrapezoidation.cpp:1595 ret = edge;
                    ret = Some(edge);
                }
                edge_opt = self.graph[edge].next;
            }

            let mut ret = ret.unwrap();
            // SkeletalTrapezoidation.cpp:1599 if (!ret->next && ret->to->data.distance_to_boundary - scaled<coord_t>(0.005) < ret->from->data.distance_to_boundary)
            if self.graph[ret].next.is_none()
                && self.graph[self.graph[ret].to.unwrap()].data.distance_to_boundary - scaled(0.005)
                    < self.graph[self.graph[ret].from.unwrap()].data.distance_to_boundary
            {
                // SkeletalTrapezoidation.cpp:1601 ret = ret->prev;
                ret = self.graph[ret].prev.unwrap();
            }
            // SkeletalTrapezoidation.cpp:1603 assert(ret);
            // SkeletalTrapezoidation.cpp:1604 assert(ret->next);
            debug_assert!(self.graph[ret].next.is_some());
            // SkeletalTrapezoidation.cpp:1605 return ret;
            ret
        }
    }

    // SkeletalTrapezoidation.cpp:1608-1635
    // void SkeletalTrapezoidation::propagateBeadingsUpward(std::vector<edge_t*>& upward_quad_mids, ptr_vector_t<BeadingPropagation>& node_beadings)
    pub fn propagate_beadings_upward(
        &mut self,
        upward_quad_mids: &mut [EdgePtr],
        node_beadings: &mut Vec<Arc<RwLock<BeadingPropagation>>>,
    ) {
        // CENSUS (R588): the per-NODE `bead_count >= 0` share is what the upward
        // guard actually tests, and the per-EDGE central share is R587's handoff.
        // Measured directly on the graph here, once per generate() call, so both are
        // order-independent rates over the whole population.
        if crate::probe_enabled("CENSUS") {
            let mut cs_nodes = 0usize;
            let mut cs_bc = 0usize;
            let mut cs_hasb = 0usize;
            for nd in self.graph.nodes.values() {
                cs_nodes += 1;
                if nd.base.data.bead_count >= 0 {
                    cs_bc += 1;
                }
                if nd.base.data.has_beading() {
                    cs_hasb += 1;
                }
            }
            let mut cs_edges = 0usize;
            let mut cs_central = 0usize;
            for eg in self.graph.edges.values() {
                cs_edges += 1;
                if eg.base.data.is_central() {
                    cs_central += 1;
                }
            }
            census_tick(cs_nodes, cs_bc, cs_hasb, cs_edges, cs_central);
        }

        {
            // SkeletalTrapezoidation.cpp:1610 for (auto upward_quad_mids_it = upward_quad_mids.rbegin(); ...; ++it)
            for &upward_edge in upward_quad_mids.iter().rev() {
                let to = self.graph[upward_edge].to.unwrap();
                let from = self.graph[upward_edge].from.unwrap();
                if crate::probe_enabled("UPPROBE") {
                    upprobe_tick(
                        self.graph[to].data.bead_count >= 0,
                        !self.graph[from].data.has_beading(),
                        self.graph[to].data.has_beading(),
                    );
                }
                // SkeletalTrapezoidation.cpp:1613 if (upward_edge->to->data.bead_count >= 0)
                if self.graph[to].data.bead_count >= 0 {
                    // SkeletalTrapezoidation.cpp:1615 continue;
                    continue;
                }
                // SkeletalTrapezoidation.cpp:1617 if (! upward_edge->from->data.hasBeading())
                if !self.graph[from].data.has_beading() {
                    // SkeletalTrapezoidation.cpp:1619 continue;
                    continue;
                }
                // SkeletalTrapezoidation.cpp:1621 BeadingPropagation& lower_beading = *upward_edge->from->data.getBeading();
                let lower_beading_arc = self.graph[from].data.get_beading().unwrap();
                // SkeletalTrapezoidation.cpp:1622 if (upward_edge->to->data.hasBeading())
                if self.graph[to].data.has_beading() {
                    // SkeletalTrapezoidation.cpp:1624 continue;
                    continue;
                }
                // R663 — the DYNAMIC term, measured with no new state. C++ already
                // marks every beading this pass creates (`is_upward_propagated_only =
                // true`, cpp:1630) and the initial store leaves it false
                // (BeadingPropagation's constructor, Joint.hpp:24-29). So at a seed,
                // that flag on the SOURCE says whether the chain is feeding itself.
                if crate::probe_enabled("UQM") {
                    use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
                    static SEEDS: AtomicU64 = AtomicU64::new(0);
                    static FROM_PASS: AtomicU64 = AtomicU64::new(0);
                    let chained = lower_beading_arc.read().is_upward_propagated_only;
                    let n = SEEDS.fetch_add(1, Relaxed) + 1;
                    if chained {
                        FROM_PASS.fetch_add(1, Relaxed);
                    }
                    // 5,000, not 20,000: total seeds are only ~31,800, so a 20,000
                    // modulus put the last print 63% through the run (R660's rule).
                    if n % 5_000 == 0 {
                        eprintln!(
                            "[UQMSEED] seeds={n} source_created_by_this_pass={} ({:.4})",
                            FROM_PASS.load(Relaxed),
                            FROM_PASS.load(Relaxed) as f64 / n as f64,
                        );
                    }
                }
                // SkeletalTrapezoidation.cpp:1627 coord_t length = (upward_edge->to->p - upward_edge->from->p).cast<int64_t>().norm();
                let length = (self.graph[to].p - self.graph[from].p).length() as Coord;
                // SkeletalTrapezoidation.cpp:1628 BeadingPropagation upper_beading = lower_beading;
                let mut upper_beading = lower_beading_arc.read().clone();
                // SkeletalTrapezoidation.cpp:1629 upper_beading.dist_to_bottom_source += length;
                upper_beading.dist_to_bottom_source += length;
                // SkeletalTrapezoidation.cpp:1630 upper_beading.is_upward_propagated_only = true;
                upper_beading.is_upward_propagated_only = true;
                // SkeletalTrapezoidation.cpp:1631 node_beadings.emplace_back(new BeadingPropagation(upper_beading));
                let total_thickness = upper_beading.beading.total_thickness;
                let bp = Arc::new(RwLock::new(upper_beading));
                node_beadings.push(bp.clone());
                // SkeletalTrapezoidation.cpp:1632 upward_edge->to->data.setBeading(node_beadings.back());
                self.graph[to].data.set_beading(bp);
                // SkeletalTrapezoidation.cpp:1633 assert(upper_beading.beading.total_thickness <= upward_edge->to->data.distance_to_boundary * 2);
                debug_assert!(total_thickness <= self.graph[to].data.distance_to_boundary * 2);
            }
        }
    }



    // SkeletalTrapezoidation.cpp:1773-1850
    // void SkeletalTrapezoidation::generateJunctions(ptr_vector_t<BeadingPropagation>& node_beadings, ptr_vector_t<LineJunctions>& edge_junctions)
    pub fn generate_junctions(
        &mut self,
        node_beadings: &mut Vec<Arc<RwLock<BeadingPropagation>>>,
        edge_junctions: &mut Vec<Arc<RwLock<LineJunctions>>>,
    ) {
        {
            // SkeletalTrapezoidation.cpp:1775 for (edge_t& edge_ : graph.edges)
            let edges: Vec<EdgePtr> = self
                .graph
                .edges
                .iter()
                .collect();
            for edge in edges {
                // SkeletalTrapezoidation.cpp:1777 edge_t* edge = &edge_;
                let from = self.graph[edge].from.unwrap();
                let to = self.graph[edge].to.unwrap();
                // SkeletalTrapezoidation.cpp:1778 if (edge->from->data.distance_to_boundary > edge->to->data.distance_to_boundary)
                if self.graph[from].data.distance_to_boundary > self.graph[to].data.distance_to_boundary {
                    // SkeletalTrapezoidation.cpp:1780 continue;
                    continue;
                }

                // SkeletalTrapezoidation.cpp:1783 coord_t start_R = edge->to->data.distance_to_boundary;
                let start_r = self.graph[to].data.distance_to_boundary;
                // SkeletalTrapezoidation.cpp:1784 coord_t end_R = edge->from->data.distance_to_boundary;
                let end_r = self.graph[from].data.distance_to_boundary;

                // SkeletalTrapezoidation.cpp:1786-1787 if ((edge->from->data.bead_count == edge->to->data.bead_count && edge->from->data.bead_count >= 0) || end_R >= start_R)
                if (self.graph[from].data.bead_count == self.graph[to].data.bead_count
                    && self.graph[from].data.bead_count >= 0)
                    || end_r >= start_r
                {
                    // SkeletalTrapezoidation.cpp:1789 continue;
                    continue;
                }

                // SkeletalTrapezoidation.cpp:1792 bool apply_hole_compensation = edge->data.getHoleCompensationFlag();
                let apply_hole_compensation = self.graph[edge].data.get_hole_compensation_flag();

                // SkeletalTrapezoidation.cpp:1794 Beading* beading = &getOrCreateBeading(edge->to, node_beadings)->beading;
                let beading_arc = self.get_or_create_beading(to, node_beadings);
                let beading = beading_arc.read().beading.clone();
                // SkeletalTrapezoidation.cpp:1795 edge_junctions.emplace_back(std::make_shared<LineJunctions>());
                let ret_arc = Arc::new(RwLock::new(LineJunctions::new()));
                edge_junctions.push(ret_arc.clone());
                // SkeletalTrapezoidation.cpp:1796 edge_.data.setExtrusionJunctions(edge_junctions.back());
                self.graph[edge].data.set_extrusion_junctions(ret_arc.clone());
                // SkeletalTrapezoidation.cpp:1797 LineJunctions& ret = *edge_junctions.back();
                let mut ret = ret_arc.write();

                // R584: count edges that emit junctions. Every outer-wall width
                // change happens at an edge boundary (LINEPROBE2 MECH: ch_idx=0),
                // so junctions-per-edge is the denominator of the 1.378x gap.
                if crate::probe_enabled("BEADPROBE") {
                    crate::arachne::skeletal_trapezoidation::EP_EDGES
                        .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                }

                // BEADPAIR (R585): P(adjacent beadings differ in bead_widths[0]).
                // R584 showed junctions-per-edge is at parity (1.022x) while the
                // outer-wall change density is 1.378x, and that every change is one
                // bead index resolving to a different beading at an edge boundary --
                // so the whole gap must live in this probability. A per-edge
                // Bernoulli rate is ORDER-INDEPENDENT, unlike the prefix distinct
                // count R584 had to retract. Read-only: `get_beading` never creates,
                // so this cannot perturb the run.
                if crate::probe_enabled("BEADPAIR") {
                    let w_to = beading.bead_widths.first().copied();
                    let w_from = self.graph[from]
                        .data
                        .get_beading()
                        .and_then(|fb| fb.read().beading.bead_widths.first().copied());
                    let t_from = self.graph[from]
                        .data
                        .get_beading()
                        .map(|fb| fb.read().beading.total_thickness);
                    let same_obj = self.graph[from]
                        .data
                        .get_beading()
                        .map(|fb| std::sync::Arc::ptr_eq(&fb, &beading_arc))
                        .unwrap_or(false);
                    // R687 — the quantity R686's fallback named. `compute` is driven by
                    // `distance_to_boundary * 2`, so two adjacent nodes can only get
                    // different beadings if they present different dtb. Reported as a
                    // RATE over the same fixed denominator as `differ`, not as a growing
                    // distinct-set (R686's instrument was order-dependent).
                    let dtb_to = self.graph[to].data.distance_to_boundary;
                    let dtb_from = self.graph[from].data.distance_to_boundary;
                    // R688 — `compute(thickness, bead_count)`; R687 showed
                    // `bead_widths[0]` is PINNED to `optimal_width_outer` whenever
                    // bead_count > 2 (RedistributeBeadingStrategy.cpp:83), so the
                    // width can only differ when the pair straddles that boundary.
                    let bc_to = self.graph[to].data.bead_count;
                    let bc_from = self.graph[from].data.bead_count;
                    beadpair(
                        w_to,
                        w_from,
                        t_from,
                        beading.total_thickness,
                        same_obj,
                        dtb_to,
                        dtb_from,
                        bc_to,
                        bc_from,
                    );
                }

                // SkeletalTrapezoidation.cpp:1799 assert(beading->total_thickness >= edge->to->data.distance_to_boundary * 2);
                debug_assert!(beading.total_thickness >= self.graph[to].data.distance_to_boundary * 2);
                // SkeletalTrapezoidation.cpp:1800 if(beading->total_thickness < edge->to->data.distance_to_boundary * 2)
                if beading.total_thickness < self.graph[to].data.distance_to_boundary * 2 {
                    log::warn!("Generated junction is beyond the center of total width.");
                }

                // SkeletalTrapezoidation.cpp:1805 Point a = edge->to->p;
                let a = self.graph[to].p;
                // SkeletalTrapezoidation.cpp:1806 Point b = edge->from->p;
                let b = self.graph[from].p;
                // SkeletalTrapezoidation.cpp:1807 Point ab = b - a;
                let ab = b - a;

                // SkeletalTrapezoidation.cpp:1809 const size_t num_junctions = beading->toolpath_locations.size();
                let num_junctions = beading.toolpath_locations.len();
                // SkeletalTrapezoidation.cpp:1810 size_t junction_idx;
                // SkeletalTrapezoidation.cpp:1812 for (junction_idx = (std::max(size_t(1), beading->toolpath_locations.size()) - 1) / 2; junction_idx < num_junctions; junction_idx--)
                //
                // `junction_idx` is `size_t`: decrement underflows to a huge value which is
                // `>= num_junctions`, terminating the loop — exactly as in C++.
                let mut junction_idx: usize =
                    (std::cmp::max(1, beading.toolpath_locations.len()) - 1) / 2;
                while junction_idx < num_junctions {
                    // SkeletalTrapezoidation.cpp:1814 coord_t bead_R = beading->toolpath_locations[junction_idx];
                    let bead_r = beading.toolpath_locations[junction_idx];
                    // SkeletalTrapezoidation.cpp:1818 if (bead_R <= start_R + 1)
                    if bead_r <= start_r + 1 {
                        // SkeletalTrapezoidation.cpp:1820 break;
                        break;
                    }
                    junction_idx = junction_idx.wrapping_sub(1);
                }

                // SkeletalTrapezoidation.cpp:1826-1829 if (junction_idx + 1 < num_junctions && beading->toolpath_locations[junction_idx + 1] <= start_R + scaled<coord_t>(0.005) && beading->total_thickness < start_R + scaled<coord_t>(0.005))
                // C++ `junction_idx` is size_t; the prior loop may leave it at
                // SIZE_MAX (unsigned underflow), in which case `junction_idx + 1`
                // wraps to 0 — matching the index used here. Use wrapping_add for
                // both the bound check and the index to avoid a debug overflow.
                if junction_idx.wrapping_add(1) < num_junctions
                    && beading.toolpath_locations[junction_idx.wrapping_add(1)]
                        <= start_r + scaled(0.005)
                    && beading.total_thickness < start_r + scaled(0.005)
                {
                    // SkeletalTrapezoidation.cpp:1831 junction_idx++;
                    junction_idx += 1;
                }

                // SkeletalTrapezoidation.cpp:1834 for (; junction_idx < num_junctions; junction_idx--)
                while junction_idx < num_junctions {
                    // SkeletalTrapezoidation.cpp:1836 coord_t bead_R = beading->toolpath_locations[junction_idx];
                    let bead_r = beading.toolpath_locations[junction_idx];
                    // SkeletalTrapezoidation.cpp:1837 assert(bead_R >= 0);
                    debug_assert!(bead_r >= 0);
                    // SkeletalTrapezoidation.cpp:1838 if (bead_R < end_R)
                    if bead_r < end_r {
                        // SkeletalTrapezoidation.cpp:1840 break;
                        break;
                    }
                    // SkeletalTrapezoidation.cpp:1842 Point junction(a + (ab.cast<int64_t>() * int64_t(bead_R - start_R) / int64_t(end_R - start_R)).cast<coord_t>());
                    let mut junction = a
                        + Point::new(
                            (ab.x as i64) * ((bead_r - start_r) as i64) / ((end_r - start_r) as i64),
                            (ab.y as i64) * ((bead_r - start_r) as i64) / ((end_r - start_r) as i64),
                        );
                    // SkeletalTrapezoidation.cpp:1843 if (bead_R > start_R - scaled<coord_t>(0.005))
                    if bead_r > start_r - scaled(0.005) {
                        // SkeletalTrapezoidation.cpp:1845 junction = a;
                        junction = a;
                    }
                    // SkeletalTrapezoidation.cpp:1847 ret.emplace_back(ExtrusionJunction(junction, beading->bead_widths[junction_idx], junction_idx, apply_hole_compensation));
                    if crate::probe_enabled("BEADPROBE") {
                        junctionprobe(
                            beading.bead_widths[junction_idx],
                            beading.total_thickness,
                            junction_idx,
                        );
                    }
                    ret.push(ExtrusionJunction::with_hole_compensation(
                        junction,
                        beading.bead_widths[junction_idx],
                        junction_idx,
                        apply_hole_compensation,
                    ));
                    junction_idx = junction_idx.wrapping_sub(1);
                }
            }
        }
    }

    // SkeletalTrapezoidation.cpp:1852-1892
    // std::shared_ptr<SkeletalTrapezoidationJoint::BeadingPropagation> SkeletalTrapezoidation::getOrCreateBeading(node_t* node, ptr_vector_t<BeadingPropagation>& node_beadings)
    pub fn get_or_create_beading(
        &mut self,
        node: NodePtr,
        node_beadings: &mut Vec<Arc<RwLock<BeadingPropagation>>>,
    ) -> Arc<RwLock<BeadingPropagation>> {
        {
            if self.graph[node].data.has_beading() {
                gnbprobe(true, false, false);
            }
            // SkeletalTrapezoidation.cpp:1854 if (! node->data.hasBeading())
            if !self.graph[node].data.has_beading() {
                // SkeletalTrapezoidation.cpp:1856 if (node->data.bead_count == -1)
                if self.graph[node].data.bead_count == -1 {
                    // SkeletalTrapezoidation.cpp:1858 constexpr coord_t nearby_dist = scaled<coord_t>(0.1);
                    let nearby_dist: Coord = scaled(0.1);
                    // SkeletalTrapezoidation.cpp:1859 auto nearest_beading = getNearestBeading(node, nearby_dist);
                    let nearest_beading = self.get_nearest_beading(node, nearby_dist);
                    gnbprobe(false, true, nearest_beading.is_some());
                    // SkeletalTrapezoidation.cpp:1860 if (nearest_beading)
                    if let Some(nearest_beading) = nearest_beading {
                        // SkeletalTrapezoidation.cpp:1862 return nearest_beading;
                        return nearest_beading;
                    }

                    // SkeletalTrapezoidation.cpp:1866 bool has_central_edge = false;
                    let mut has_central_edge = false;
                    // SkeletalTrapezoidation.cpp:1867 bool first = true;
                    let mut first = true;
                    // SkeletalTrapezoidation.cpp:1868 coord_t dist = std::numeric_limits<coord_t>::max();
                    let mut dist = Coord::MAX;
                    // SkeletalTrapezoidation.cpp:1869 for (edge_t* edge = node->incident_edge; edge && (first || edge != node->incident_edge); edge = edge->twin->next)
                    let incident_edge = self.graph[node].incident_edge;
                    let mut edge_opt = incident_edge;
                    while edge_opt.is_some() && (first || edge_opt != incident_edge) {
                        let edge = edge_opt.unwrap();
                        // SkeletalTrapezoidation.cpp:1871 if (edge->data.isCentral())
                        if self.graph[edge].data.is_central() {
                            // SkeletalTrapezoidation.cpp:1873 has_central_edge = true;
                            has_central_edge = true;
                        }
                        // SkeletalTrapezoidation.cpp:1875 assert(edge->to->data.distance_to_boundary >= 0);
                        debug_assert!(self.graph[self.graph[edge].to.unwrap()].data.distance_to_boundary >= 0);
                        // SkeletalTrapezoidation.cpp:1876 dist = std::min(dist, edge->to->data.distance_to_boundary + coord_t((edge->to->p - edge->from->p).cast<int64_t>().norm()));
                        let seg = (self.graph[self.graph[edge].to.unwrap()].p
                            - self.graph[self.graph[edge].from.unwrap()].p)
                            .length() as Coord;
                        dist = std::cmp::min(
                            dist,
                            self.graph[self.graph[edge].to.unwrap()].data.distance_to_boundary + seg,
                        );
                        // SkeletalTrapezoidation.cpp:1877 first = false;
                        first = false;
                        edge_opt = self.graph[self.graph[edge].twin.unwrap()].next;
                    }
                    // SkeletalTrapezoidation.cpp:1879 if (!has_central_edge)
                    if !has_central_edge {
                        log::error!("Unknown beading for non-central node!");
                    }
                    // SkeletalTrapezoidation.cpp:1883 assert(dist != std::numeric_limits<coord_t>::max());
                    debug_assert!(dist != Coord::MAX);
                    // SkeletalTrapezoidation.cpp:1884 node->data.bead_count = beading_strategy.getOptimalBeadCount(dist * 2);
                    self.graph[node].data.bead_count =
                        self.beading_strategy.get_optimal_bead_count(dist * 2);
                }
                // SkeletalTrapezoidation.cpp:1886 assert(node->data.bead_count != -1);
                debug_assert!(self.graph[node].data.bead_count != -1);
                // SkeletalTrapezoidation.cpp:1887 node_beadings.emplace_back(new BeadingPropagation(beading_strategy.compute(node->data.distance_to_boundary * 2, node->data.bead_count)));
                propclass_tick(0);
                let _computed = self.beading_strategy.compute(
                    self.graph[node].data.distance_to_boundary * 2,
                    self.graph[node].data.bead_count,
                );
                if crate::probe_enabled("BEADPROBE") {
                    beadprobe(
                        self.graph[node].data.distance_to_boundary * 2,
                        self.graph[node].data.bead_count,
                        &_computed.bead_widths,
                    );
                }
                let bp = Arc::new(RwLock::new(BeadingPropagation::new(_computed)));
                node_beadings.push(bp.clone());
                // SkeletalTrapezoidation.cpp:1888 node->data.setBeading(node_beadings.back());
                self.graph[node].data.set_beading(bp);
            }
            // SkeletalTrapezoidation.cpp:1890 assert(node->data.hasBeading());
            debug_assert!(self.graph[node].data.has_beading());
            // SkeletalTrapezoidation.cpp:1891 return node->data.getBeading();
            self.graph[node].data.get_beading().unwrap()
        }
    }

    // SkeletalTrapezoidation.cpp:1894-1933
    // std::shared_ptr<SkeletalTrapezoidationJoint::BeadingPropagation> SkeletalTrapezoidation::getNearestBeading(node_t* node, coord_t max_dist)
    pub fn get_nearest_beading(
        &mut self,
        node: NodePtr,
        max_dist: Coord,
    ) -> Option<Arc<RwLock<BeadingPropagation>>> {
        {
            // SkeletalTrapezoidation.cpp:1896-1903 struct DistEdge { edge_t* edge_to; coord_t dist; };
            // SkeletalTrapezoidation.cpp:1905 auto compare = [](const DistEdge& l, const DistEdge& r) -> bool { return l.dist > r.dist; };
            // SkeletalTrapezoidation.cpp:1906 std::priority_queue<DistEdge, ..., decltype(compare)> further_edges(compare);
            //
            // C++'s priority_queue with `l.dist > r.dist` pops the *smallest* dist first.
            // We use a BinaryHeap on `Reverse(dist)` (min-heap) keyed by dist; ties pop in
            // an unspecified order in both, matching the C++ behaviour.
            #[derive(Eq, PartialEq)]
            struct DistEdge {
                dist: Coord,
                edge_to: EdgePtr,
            }
            impl Ord for DistEdge {
                fn cmp(&self, other: &Self) -> std::cmp::Ordering {
                    // min-heap on dist: reverse the natural ordering
                    other.dist.cmp(&self.dist)
                }
            }
            impl PartialOrd for DistEdge {
                fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
                    Some(self.cmp(other))
                }
            }
            let mut further_edges: BinaryHeap<DistEdge> = BinaryHeap::new();
            // SkeletalTrapezoidation.cpp:1907 bool first = true;
            let mut first = true;
            // SkeletalTrapezoidation.cpp:1908 for (edge_t* outgoing = node->incident_edge; outgoing && (first || outgoing != node->incident_edge); outgoing = outgoing->twin->next)
            let incident_edge = self.graph[node].incident_edge;
            let mut outgoing_opt = incident_edge;
            while outgoing_opt.is_some() && (first || outgoing_opt != incident_edge) {
                let outgoing = outgoing_opt.unwrap();
                // SkeletalTrapezoidation.cpp:1910 further_edges.emplace(outgoing, (outgoing->to->p - outgoing->from->p).cast<int64_t>().norm());
                let d = (self.graph[self.graph[outgoing].to.unwrap()].p
                    - self.graph[self.graph[outgoing].from.unwrap()].p)
                    .length() as Coord;
                further_edges.push(DistEdge { dist: d, edge_to: outgoing });
                // SkeletalTrapezoidation.cpp:1911 first = false;
                first = false;
                outgoing_opt = self.graph[self.graph[outgoing].twin.unwrap()].next;
            }

            // SkeletalTrapezoidation.cpp:1914 for (coord_t counter = 0; counter < SKELETAL_TRAPEZOIDATION_BEAD_SEARCH_MAX; counter++)
            let mut counter: Coord = 0;
            while counter < SKELETAL_TRAPEZOIDATION_BEAD_SEARCH_MAX {
                // SkeletalTrapezoidation.cpp:1916 if (further_edges.empty()) return nullptr;
                if further_edges.is_empty() {
                    return None;
                }
                // SkeletalTrapezoidation.cpp:1917 DistEdge here = further_edges.top();
                // SkeletalTrapezoidation.cpp:1918 further_edges.pop();
                let here = further_edges.pop().unwrap();
                // SkeletalTrapezoidation.cpp:1919 if (here.dist > max_dist) return nullptr;
                if here.dist > max_dist {
                    return None;
                }
                // SkeletalTrapezoidation.cpp:1920 if (here.edge_to->to->data.hasBeading())
                if self.graph[self.graph[here.edge_to].to.unwrap()].data.has_beading() {
                    // SkeletalTrapezoidation.cpp:1922 return here.edge_to->to->data.getBeading();
                    return self.graph[self.graph[here.edge_to].to.unwrap()].data.get_beading();
                } else {
                    // SkeletalTrapezoidation.cpp:1926 for (edge_t* further_edge = here.edge_to->next; further_edge && further_edge != here.edge_to->twin; further_edge = further_edge->twin->next)
                    let twin = self.graph[here.edge_to].twin;
                    let mut further_edge_opt = self.graph[here.edge_to].next;
                    while further_edge_opt.is_some() && further_edge_opt != twin {
                        let further_edge = further_edge_opt.unwrap();
                        // SkeletalTrapezoidation.cpp:1928 further_edges.emplace(further_edge, here.dist + (further_edge->to->p - further_edge->from->p).cast<int64_t>().norm());
                        let seg = (self.graph[self.graph[further_edge].to.unwrap()].p
                            - self.graph[self.graph[further_edge].from.unwrap()].p)
                            .length() as Coord;
                        further_edges.push(DistEdge {
                            dist: here.dist + seg,
                            edge_to: further_edge,
                        });
                        further_edge_opt = self.graph[self.graph[further_edge].twin.unwrap()].next;
                    }
                }
                counter += 1;
            }
            // SkeletalTrapezoidation.cpp:1932 return nullptr;
            None
        }
    }

    // SkeletalTrapezoidation.cpp:1935-1980
    // void SkeletalTrapezoidation::addToolpathSegment(const ExtrusionJunction& from, const ExtrusionJunction& to, bool is_odd, bool force_new_path, bool from_is_3way, bool to_is_3way)
    #[allow(clippy::too_many_arguments)]
    pub fn add_toolpath_segment(
        &mut self,
        from: &ExtrusionJunction,
        to: &ExtrusionJunction,
        is_odd: bool,
        mut force_new_path: bool,
        from_is_3way: bool,
        to_is_3way: bool,
    ) {
        {
            // SkeletalTrapezoidation.cpp:1937 if (from == to) return;
            if from == to {
                return;
            }

            // SkeletalTrapezoidation.cpp:1939 std::vector<VariableWidthLines>& generated_toolpaths = *p_generated_toolpaths;
            let generated_toolpaths = &mut self.p_generated_toolpaths;

            // SkeletalTrapezoidation.cpp:1941 size_t inset_idx = from.perimeter_index;
            let inset_idx = from.perimeter_index;
            // SkeletalTrapezoidation.cpp:1942 if (inset_idx >= generated_toolpaths.size())
            if inset_idx >= generated_toolpaths.len() {
                // SkeletalTrapezoidation.cpp:1944 generated_toolpaths.resize(inset_idx + 1);
                generated_toolpaths.resize(inset_idx + 1, VariableWidthLines::new());
            }
            // SkeletalTrapezoidation.cpp:1946 assert((generated_toolpaths[inset_idx].empty() || !generated_toolpaths[inset_idx].back().junctions.empty()) && ...);
            debug_assert!(
                generated_toolpaths[inset_idx].is_empty()
                    || !generated_toolpaths[inset_idx].last().unwrap().junctions.is_empty()
            );
            // NEWLINEPROBE (R576) — which condition starts each new ExtrusionLine?
            // C++ assembles 1.96x more outer-wall lines than we do (R574); this
            // attributes every new-line decision to its cause. Outer wall only.
            let nlp = crate::probe_enabled("NEWLINEPROBE") && inset_idx == 0;
            let nlp_caller = force_new_path;
            let nlp_empty = generated_toolpaths[inset_idx].is_empty();
            let nlp_odd = !nlp_empty
                && generated_toolpaths[inset_idx].last().unwrap().is_odd != is_odd;
            let nlp_perim = !nlp_empty
                && !nlp_odd
                && generated_toolpaths[inset_idx]
                    .last().unwrap()
                    .junctions
                    .last().unwrap()
                    .perimeter_index
                    != inset_idx;

            // ODDPROBE (R577) — the `odd` new-line cause is 3.21x (R576, 41.5% of
            // factor 1). This counts EVERY segment reaching this function at inset
            // 0, split by `is_odd`, plus alternations in the call sequence. That
            // distinguishes "C++ generates more odd walls" (share differs) from
            // "C++ interleaves them differently" (share matches, alternations differ).
            if crate::probe_enabled("ODDPROBE") && inset_idx == 0 {
                use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
                static CALLS: AtomicU64 = AtomicU64::new(0);
                static ODD: AtomicU64 = AtomicU64::new(0);
                static ALT: AtomicU64 = AtomicU64::new(0);
                static PREV: AtomicU64 = AtomicU64::new(2); // 2 = unset
                let cur = u64::from(is_odd);
                if PREV.swap(cur, Relaxed) != cur {
                    ALT.fetch_add(1, Relaxed);
                }
                if is_odd {
                    ODD.fetch_add(1, Relaxed);
                }
                let n = CALLS.fetch_add(1, Relaxed) + 1;
                if n % 5_000 == 0 {
                    eprintln!(
                        "[ODDPROBE] segments={} odd={} even={} alternations={}",
                        n,
                        ODD.load(Relaxed),
                        n - ODD.load(Relaxed),
                        ALT.load(Relaxed),
                    );
                }
            }

            // SkeletalTrapezoidation.cpp:1947-1950 if (empty || back().is_odd != is_odd || back().junctions.back().perimeter_index != inset_idx)
            if generated_toolpaths[inset_idx].is_empty()
                || generated_toolpaths[inset_idx].last().unwrap().is_odd != is_odd
                || generated_toolpaths[inset_idx]
                    .last().unwrap()
                    .junctions
                    .last().unwrap()
                    .perimeter_index
                    != inset_idx
            {
                // SkeletalTrapezoidation.cpp:1952 force_new_path = true;
                force_new_path = true;
            }
            // SkeletalTrapezoidation.cpp:1954-1958 if (!force_new_path && shorter_then(back().junctions.back().p - from.p, scaled<coord_t>(0.010)) && std::abs(back().junctions.back().w - from.w) < scaled<coord_t>(0.010) && ! from_is_3way)
            if !force_new_path
                && shorter_then(
                    &(generated_toolpaths[inset_idx].last().unwrap().junctions.last().unwrap().p - from.p),
                    scaled(0.010),
                )
                && (generated_toolpaths[inset_idx].last().unwrap().junctions.last().unwrap().w - from.w)
                    .abs()
                    < scaled(0.010)
                && !from_is_3way
            {
                // SkeletalTrapezoidation.cpp:1960 generated_toolpaths[inset_idx].back().junctions.push_back(to);
                generated_toolpaths[inset_idx].last_mut().unwrap().junctions.push(to.clone());
            }
            // SkeletalTrapezoidation.cpp:1962-1966 else if (!force_new_path && shorter_then(back().junctions.back().p - to.p, ...) && std::abs(...w - to.w) < ... && ! to_is_3way)
            else if !force_new_path
                && shorter_then(
                    &(generated_toolpaths[inset_idx].last().unwrap().junctions.last().unwrap().p - to.p),
                    scaled(0.010),
                )
                && (generated_toolpaths[inset_idx].last().unwrap().junctions.last().unwrap().w - to.w)
                    .abs()
                    < scaled(0.010)
                && !to_is_3way
            {
                // SkeletalTrapezoidation.cpp:1968 if ( ! is_odd)
                if !is_odd {
                    log::error!("Reversing even wall line causes it to be printed CCW instead of CW!");
                }
                // SkeletalTrapezoidation.cpp:1972 generated_toolpaths[inset_idx].back().junctions.push_back(from);
                generated_toolpaths[inset_idx].last_mut().unwrap().junctions.push(from.clone());
            } else {
                // NEWLINEPROBE (R576) — classify the cause of this new line.
                if nlp {
                    use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
                    static N: AtomicU64 = AtomicU64::new(0);
                    static EMPTY: AtomicU64 = AtomicU64::new(0);
                    static ODD: AtomicU64 = AtomicU64::new(0);
                    static PERIM: AtomicU64 = AtomicU64::new(0);
                    static CALLER: AtomicU64 = AtomicU64::new(0);
                    static GAP: AtomicU64 = AtomicU64::new(0);
                    static WIDTH: AtomicU64 = AtomicU64::new(0);
                    static THREEWAY: AtomicU64 = AtomicU64::new(0);
                    if nlp_empty {
                        EMPTY.fetch_add(1, Relaxed);
                    } else if nlp_odd {
                        ODD.fetch_add(1, Relaxed);
                    } else if nlp_perim {
                        PERIM.fetch_add(1, Relaxed);
                    } else if nlp_caller {
                        CALLER.fetch_add(1, Relaxed);
                    } else {
                        // Neither continuation test passed. Attribute to the first
                        // failing sub-condition of the `from` test (cpp:1954-1958).
                        let last = generated_toolpaths[inset_idx]
                            .last().unwrap()
                            .junctions
                            .last().unwrap()
                            .clone();
                        let gap_ok = shorter_then(&(last.p - from.p), scaled(0.010));
                        let w_ok = (last.w - from.w).abs() < scaled(0.010);
                        if !gap_ok {
                            GAP.fetch_add(1, Relaxed);
                        } else if !w_ok {
                            WIDTH.fetch_add(1, Relaxed);
                        } else {
                            THREEWAY.fetch_add(1, Relaxed);
                        }
                    }
                    let n = N.fetch_add(1, Relaxed) + 1;
                    if n % 2_000 == 0 {
                        eprintln!(
                            "[NEWLINEPROBE] newlines={} empty={} odd={} perim={} caller={} gap={} width={} threeway={}",
                            n,
                            EMPTY.load(Relaxed),
                            ODD.load(Relaxed),
                            PERIM.load(Relaxed),
                            CALLER.load(Relaxed),
                            GAP.load(Relaxed),
                            WIDTH.load(Relaxed),
                            THREEWAY.load(Relaxed),
                        );
                    }
                }
                // SkeletalTrapezoidation.cpp:1976 generated_toolpaths[inset_idx].emplace_back(inset_idx, is_odd);
                generated_toolpaths[inset_idx].push(ExtrusionLine::new(inset_idx, is_odd));
                // SkeletalTrapezoidation.cpp:1977 generated_toolpaths[inset_idx].back().junctions.push_back(from);
                generated_toolpaths[inset_idx].last_mut().unwrap().junctions.push(from.clone());
                // SkeletalTrapezoidation.cpp:1978 generated_toolpaths[inset_idx].back().junctions.push_back(to);
                generated_toolpaths[inset_idx].last_mut().unwrap().junctions.push(to.clone());
            }
        }
    }

    // SkeletalTrapezoidation.cpp:1982-2100
    // void SkeletalTrapezoidation::connectJunctions(ptr_vector_t<LineJunctions>& edge_junctions)
    /// R743 — faithful stand-in for native's `EdgeSet`
    /// (`SkeletalTrapezoidation.hpp:86`: `ankerl::unordered_dense::set<edge_t*>`).
    ///
    /// `unordered_dense` keeps its elements in a DENSE VECTOR IN INSERTION ORDER
    /// and erases by moving the LAST element into the vacated slot, so
    /// `*set.begin()` is fully deterministic — driven by `graph.edges` order and
    /// that swap-remove pattern, NOT by pointer addresses.
    ///
    /// R99's comment at the call site assumed `std::unordered_set` and replaced
    /// the choice with a geometric min-key to escape ASLR/RandomState. That made
    /// US deterministic, but it picks a DIFFERENT loop start than native — which
    /// R742 measured on a 4-vertex reproducer as a pure ROTATION of the emitted
    /// junction loop (same 11 points, different first element).
    fn quadstart_dense_new() -> (
        Vec<EdgePtr>,
        std::collections::HashMap<EdgePtr, usize>,
    ) {
        (Vec::new(), std::collections::HashMap::new())
    }

    pub fn connect_junctions(&mut self, edge_junctions: &mut Vec<Arc<RwLock<LineJunctions>>>) {
        {
            // SkeletalTrapezoidation.cpp:1984 EdgeSet unprocessed_quad_starts(graph.edges.size() * 5 / 2);
            let mut unprocessed_quad_starts: std::collections::HashSet<EdgePtr> =
                std::collections::HashSet::new();
            // R743: parallel dense/insertion-ordered view of the same set, mirroring
            // native's `ankerl::unordered_dense::set` (see quadstart_dense_new).
            // SHIPPED ON @R743. Emulating native's container took `gen` from
            // 1/95 to 76/95 bit-identical against the C++ AGEN fingerprints, and
            // scored +9,525 in-order across the four fixtures (benchy +2,972,
            // arachne +2,359, majora +4,193, cube +1) at 0.986x/1.007x — free.
            // It is also DETERMINISTIC (the order derives from `graph.edges`, not
            // from pointer values), so it satisfies R99's original concern
            // properly rather than by substituting a different rule.
            // ARACHNE_QUADSTART_DENSE=0 restores R99's geometric min-key.
            let quadstart_dense = crate::faithful_gate("ARACHNE_QUADSTART_DENSE");
            let (mut qs_dense, mut qs_index) = Self::quadstart_dense_new();
            // SkeletalTrapezoidation.cpp:1985 for (edge_t& edge : graph.edges)
            for edge in self.graph.edges.iter() {
                // SkeletalTrapezoidation.cpp:1987 if (!edge.prev)
                if self.graph[edge].prev.is_none() {
                    // SkeletalTrapezoidation.cpp:1989 unprocessed_quad_starts.emplace(&edge);
                    let __p = edge;
                    if unprocessed_quad_starts.insert(__p) && quadstart_dense {
                        qs_index.insert(__p, qs_dense.len());
                        qs_dense.push(__p);
                    }
                }
            }

            // SkeletalTrapezoidation.cpp:1993 EdgeSet passed_odd_edges;
            let mut passed_odd_edges: std::collections::HashSet<EdgePtr> =
                std::collections::HashSet::new();

            // SkeletalTrapezoidation.cpp:1995 while (!unprocessed_quad_starts.empty())
            while !unprocessed_quad_starts.is_empty() {
                // SkeletalTrapezoidation.cpp:1997 edge_t* poly_domain_start = *unprocessed_quad_starts.begin();
                let poly_domain_start: EdgePtr = {
                    // R99 determinism: the set is POINTER-keyed → its iteration order
                    // leaks ASLR + RandomState per run (C++ `*unordered_set.begin()`,
                    // SkeletalTrapezoidation.cpp:1997, is stable-per-run). Pick the
                    // unprocessed start by a stable GEOMETRIC key (min endpoint coords);
                    // min is order-invariant, so the ptr iteration order is irrelevant.
                    let p = if quadstart_dense {
                        // native: `*unprocessed_quad_starts.begin()` — the front of the
                        // insertion-ordered dense storage.
                        qs_dense[0]
                    } else {
                        *unprocessed_quad_starts
                            .iter()
                            .min_by_key(|&&e| {
                                let f = self.graph[self.graph[e].from.unwrap()].p;
                                let t = self.graph[self.graph[e].to.unwrap()].p;
                                (f.x, f.y, t.x, t.y)
                            }).unwrap()
                    };
                    p
                };
                // SkeletalTrapezoidation.cpp:1998 edge_t* quad_start = poly_domain_start;
                let mut quad_start = poly_domain_start;
                // SkeletalTrapezoidation.cpp:1999 bool new_domain_start = true;
                let mut new_domain_start = true;
                // SkeletalTrapezoidation.cpp:2000 do { ... } while(quad_start = quad_start->getNextUnconnected(), quad_start != poly_domain_start);
                loop {
                    // SkeletalTrapezoidation.cpp:2002 edge_t* quad_end = quad_start;
                    let mut quad_end = quad_start;
                    // SkeletalTrapezoidation.cpp:2003 while (quad_end->next) quad_end = quad_end->next;
                    while let Some(next) = self.graph[quad_end].next {
                        quad_end = next;
                    }

                    // SkeletalTrapezoidation.cpp:2008 edge_t* edge_to_peak = getQuadMaxRedgeTo(quad_start);
                    let edge_to_peak = self.get_quad_max_redge_to(quad_start);
                    // SkeletalTrapezoidation.cpp:2010 edge_t* edge_from_peak = edge_to_peak->next; assert(edge_from_peak);
                    let edge_from_peak = self.graph[edge_to_peak].next.unwrap();

                    // SkeletalTrapezoidation.cpp:2012 unprocessed_quad_starts.erase(quad_start);
                    let __rp = quad_start;
                    unprocessed_quad_starts.remove(&__rp);
                    if quadstart_dense {
                        // `unordered_dense::erase`: move the LAST element into the hole.
                        if let Some(i) = qs_index.remove(&__rp) {
                            let last = qs_dense.pop().unwrap();
                            if i < qs_dense.len() {
                                qs_dense[i] = last;
                                qs_index.insert(last, i);
                            }
                        }
                    }

                    // SkeletalTrapezoidation.cpp:2014 if (! edge_to_peak->data.hasExtrusionJunctions())
                    if !self.graph[edge_to_peak].data.has_extrusion_junctions(false) {
                        // SkeletalTrapezoidation.cpp:2016 edge_junctions.emplace_back(std::make_shared<LineJunctions>());
                        let lj = Arc::new(RwLock::new(LineJunctions::new()));
                        edge_junctions.push(lj.clone());
                        // SkeletalTrapezoidation.cpp:2017 edge_to_peak->data.setExtrusionJunctions(edge_junctions.back());
                        self.graph[edge_to_peak].data.set_extrusion_junctions(lj);
                    }
                    // SkeletalTrapezoidation.cpp:2020 LineJunctions from_junctions = *edge_to_peak->data.getExtrusionJunctions();
                    let mut from_junctions: LineJunctions =
                        self.graph[edge_to_peak].data.get_extrusion_junctions().unwrap().read().clone();
                    // SkeletalTrapezoidation.cpp:2021 if (! edge_from_peak->twin->data.hasExtrusionJunctions())
                    let edge_from_peak_twin = self.graph[edge_from_peak].twin.unwrap();
                    if !self.graph[edge_from_peak_twin].data.has_extrusion_junctions(false) {
                        // SkeletalTrapezoidation.cpp:2023 edge_junctions.emplace_back(std::make_shared<LineJunctions>());
                        let lj = Arc::new(RwLock::new(LineJunctions::new()));
                        edge_junctions.push(lj.clone());
                        // SkeletalTrapezoidation.cpp:2024 edge_from_peak->twin->data.setExtrusionJunctions(edge_junctions.back());
                        self.graph[edge_from_peak_twin].data.set_extrusion_junctions(lj);
                    }
                    // SkeletalTrapezoidation.cpp:2027 LineJunctions to_junctions = *edge_from_peak->twin->data.getExtrusionJunctions();
                    let mut to_junctions: LineJunctions =
                        self.graph[edge_from_peak_twin].data.get_extrusion_junctions().unwrap().read().clone();
                    // SkeletalTrapezoidation.cpp:2028 if (edge_to_peak->prev)
                    if let Some(edge_to_peak_prev) = self.graph[edge_to_peak].prev {
                        // SkeletalTrapezoidation.cpp:2030 LineJunctions from_prev_junctions = *edge_to_peak->prev->data.getExtrusionJunctions();
                        let from_prev_junctions: LineJunctions =
                            self.graph[edge_to_peak_prev].data.get_extrusion_junctions().unwrap().read().clone();
                        // SkeletalTrapezoidation.cpp:2031 while (!from_junctions.empty() && !from_prev_junctions.empty() && from_junctions.back().perimeter_index <= from_prev_junctions.front().perimeter_index)
                        while !from_junctions.is_empty()
                            && !from_prev_junctions.is_empty()
                            && from_junctions.last().unwrap().perimeter_index
                                <= from_prev_junctions.first().unwrap().perimeter_index
                        {
                            // SkeletalTrapezoidation.cpp:2033 from_junctions.pop_back();
                            from_junctions.pop();
                        }
                        // SkeletalTrapezoidation.cpp:2035-2036 from_junctions.insert(end, from_prev_junctions.begin(), from_prev_junctions.end());
                        from_junctions.extend(from_prev_junctions.iter().cloned());
                        // SkeletalTrapezoidation.cpp:2037 assert(!edge_to_peak->prev->prev);
                        // SkeletalTrapezoidation.cpp:2038 if(edge_to_peak->prev->prev)
                        if self.graph[edge_to_peak_prev].prev.is_some() {
                            log::warn!("The edge we're about to connect is already connected.");
                        }
                    }
                    // SkeletalTrapezoidation.cpp:2043 if (edge_from_peak->next)
                    if let Some(edge_from_peak_next) = self.graph[edge_from_peak].next {
                        // SkeletalTrapezoidation.cpp:2045 LineJunctions to_next_junctions = *edge_from_peak->next->twin->data.getExtrusionJunctions();
                        let to_next_junctions: LineJunctions = self.graph[self.graph[edge_from_peak_next].twin.unwrap()]
                            .data
                            .get_extrusion_junctions().unwrap()
                            .read()
                            .clone();
                        // SkeletalTrapezoidation.cpp:2046 while (!to_junctions.empty() && !to_next_junctions.empty() && to_junctions.back().perimeter_index <= to_next_junctions.front().perimeter_index)
                        while !to_junctions.is_empty()
                            && !to_next_junctions.is_empty()
                            && to_junctions.last().unwrap().perimeter_index
                                <= to_next_junctions.first().unwrap().perimeter_index
                        {
                            // SkeletalTrapezoidation.cpp:2048 to_junctions.pop_back();
                            to_junctions.pop();
                        }
                        // SkeletalTrapezoidation.cpp:2050-2051 to_junctions.insert(end, to_next_junctions.begin(), to_next_junctions.end());
                        to_junctions.extend(to_next_junctions.iter().cloned());
                        // SkeletalTrapezoidation.cpp:2052 assert(!edge_from_peak->next->next);
                        // SkeletalTrapezoidation.cpp:2053 if(edge_from_peak->next->next)
                        if self.graph[edge_from_peak_next].next.is_some() {
                            log::warn!("The edge we're about to connect is already connected!");
                        }
                    }
                    // SkeletalTrapezoidation.cpp:2058 assert(std::abs(int(from_junctions.size()) - int(to_junctions.size())) <= 1);
                    // SkeletalTrapezoidation.cpp:2059 if(std::abs(int(from_junctions.size()) - int(to_junctions.size())) > 1)
                    if (from_junctions.len() as i64 - to_junctions.len() as i64).abs() > 1 {
                        log::warn!(
                            "Can't create a transition when connecting two perimeters where the number of beads differs too much! {} vs. {}",
                            from_junctions.len(),
                            to_junctions.len()
                        );
                    }

                    // SkeletalTrapezoidation.cpp:2064 size_t segment_count = std::min(from_junctions.size(), to_junctions.size());
                    let segment_count = std::cmp::min(from_junctions.len(), to_junctions.len());
                    // SkeletalTrapezoidation.cpp:2065 for (size_t junction_rev_idx = 0; junction_rev_idx < segment_count; junction_rev_idx++)
                    for junction_rev_idx in 0..segment_count {
                        // SkeletalTrapezoidation.cpp:2067 ExtrusionJunction& from = from_junctions[from_junctions.size() - 1 - junction_rev_idx];
                        let from_j = from_junctions[from_junctions.len() - 1 - junction_rev_idx].clone();
                        // SkeletalTrapezoidation.cpp:2068 ExtrusionJunction& to = to_junctions[to_junctions.size() - 1 - junction_rev_idx];
                        let to_j = to_junctions[to_junctions.len() - 1 - junction_rev_idx].clone();
                        // R545 probe (CJPROBE=1): does connect_junctions RECEIVE width
                        // variation? Each segment pairs a `from` junction (this quad's
                        // peak side) with a `to` junction (the other side). If the two
                        // ends of a segment already carry the same width, the flatness
                        // is upstream of this function; if they differ, something here
                        // drops it. Probe the input, not the transform (R541).
                        if crate::probe_enabled("CJPROBE") {
                            cjprobe(from_j.w, to_j.w);
                        }
                        // SkeletalTrapezoidation.cpp:2069 assert(from.perimeter_index == to.perimeter_index);
                        // SkeletalTrapezoidation.cpp:2070 if(from.perimeter_index != to.perimeter_index)
                        if from_j.perimeter_index != to_j.perimeter_index {
                            log::warn!(
                                "Connecting two perimeters with different indices! Perimeter {} and {}",
                                from_j.perimeter_index,
                                to_j.perimeter_index
                            );
                        }
                        // SkeletalTrapezoidation.cpp:2074-2078 const bool from_is_odd = ...;
                        let quad_start_to = self.graph[quad_start].to.unwrap();
                        let from_is_odd = self.graph[quad_start_to].data.bead_count > 0
                            && self.graph[quad_start_to].data.bead_count % 2 == 1
                            && self.graph[quad_start_to].data.transition_ratio == 0.0
                            && junction_rev_idx == segment_count - 1
                            && shorter_then(&(from_j.p - self.graph[quad_start_to].p), scaled(0.005));
                        // SkeletalTrapezoidation.cpp:2079-2083 const bool to_is_odd = ...;
                        let quad_end_from = self.graph[quad_end].from.unwrap();
                        let to_is_odd = self.graph[quad_end_from].data.bead_count > 0
                            && self.graph[quad_end_from].data.bead_count % 2 == 1
                            && self.graph[quad_end_from].data.transition_ratio == 0.0
                            && junction_rev_idx == segment_count - 1
                            && shorter_then(&(to_j.p - self.graph[quad_end_from].p), scaled(0.005));
                        // SkeletalTrapezoidation.cpp:2084 const bool is_odd_segment = from_is_odd && to_is_odd;
                        let is_odd_segment = from_is_odd && to_is_odd;
                        // SkeletalTrapezoidation.cpp:2085-2086 if (is_odd_segment && passed_odd_edges.count(quad_start->next->twin) > 0)
                        if is_odd_segment
                            && passed_odd_edges.contains(
                                &self.graph[self.graph[quad_start].next.unwrap()].twin.unwrap(),
                            )
                        {
                            // SkeletalTrapezoidation.cpp:2088 continue;
                            continue;
                        }
                        // SkeletalTrapezoidation.cpp:2090 bool from_is_3way = from_is_odd && quad_start->to->isMultiIntersection();
                        let from_is_3way =
                            from_is_odd && self.graph.st_node(quad_start_to).is_multi_intersection(&self.graph);
                        // SkeletalTrapezoidation.cpp:2091 bool to_is_3way = to_is_odd && quad_end->from->isMultiIntersection();
                        let to_is_3way = to_is_odd && self.graph.st_node(quad_end_from).is_multi_intersection(&self.graph);
                        // SkeletalTrapezoidation.cpp:2092 passed_odd_edges.emplace(quad_start->next);
                        passed_odd_edges.insert(self.graph[quad_start].next.unwrap());

                        // SkeletalTrapezoidation.cpp:2094 addToolpathSegment(from, to, is_odd_segment, new_domain_start, from_is_3way, to_is_3way);
                        self.add_toolpath_segment(
                            &from_j,
                            &to_j,
                            is_odd_segment,
                            new_domain_start,
                            from_is_3way,
                            to_is_3way,
                        );
                    }
                    // SkeletalTrapezoidation.cpp:2096 new_domain_start = false;
                    new_domain_start = false;

                    // SkeletalTrapezoidation.cpp:2098 while(quad_start = quad_start->getNextUnconnected(), quad_start != poly_domain_start);
                    match crate::arachne::skeletal_trapezoidation_graph::STHalfEdge::get_next_unconnected(quad_start, &self.graph) {
                        Some(next) if next != poly_domain_start => {
                            quad_start = next;
                        }
                        _ => break,
                    }
                }
            }
        }
    }

    // SkeletalTrapezoidation.cpp:2102-2136
    // void SkeletalTrapezoidation::generateLocalMaximaSingleBeads()
    pub fn generate_local_maxima_single_beads(&mut self) {
        {
            // SkeletalTrapezoidation.cpp:2104 std::vector<VariableWidthLines>& generated_toolpaths = *p_generated_toolpaths;
            let generated_toolpaths = &mut self.p_generated_toolpaths;

            // SkeletalTrapezoidation.cpp:2106 for (auto& node : graph.nodes)
            for node in self.graph.nodes.values() {
                // SkeletalTrapezoidation.cpp:2108 if (! node.data.hasBeading())
                if !node.base.data.has_beading() {
                    // SkeletalTrapezoidation.cpp:2110 continue;
                    continue;
                }
                // SkeletalTrapezoidation.cpp:2112 Beading& beading = node.data.getBeading()->beading;
                let beading_arc = node.base.data.get_beading().unwrap();
                let beading = beading_arc.read().beading.clone();
                // SkeletalTrapezoidation.cpp:2113 if (beading.bead_widths.size() % 2 == 1 && node.isLocalMaximum(true) && !node.isCentral())
                if beading.bead_widths.len() % 2 == 1
                    && node.is_local_maximum(&self.graph, true)
                    && !node.is_central(&self.graph)
                {
                    // SkeletalTrapezoidation.cpp:2115 const size_t inset_index = beading.bead_widths.size() / 2;
                    let inset_index = beading.bead_widths.len() / 2;
                    // SkeletalTrapezoidation.cpp:2116 constexpr bool is_odd = true;
                    let is_odd = true;
                    // SkeletalTrapezoidation.cpp:2117 if (inset_index >= generated_toolpaths.size())
                    if inset_index >= generated_toolpaths.len() {
                        // SkeletalTrapezoidation.cpp:2119 generated_toolpaths.resize(inset_index + 1);
                        generated_toolpaths.resize(inset_index + 1, VariableWidthLines::new());
                    }
                    // SkeletalTrapezoidation.cpp:2121 generated_toolpaths[inset_index].emplace_back(inset_index, is_odd);
                    generated_toolpaths[inset_index].push(ExtrusionLine::new(inset_index, is_odd));
                    // SkeletalTrapezoidation.cpp:2122 ExtrusionLine& line = generated_toolpaths[inset_index].back();
                    let line = generated_toolpaths[inset_index].last_mut().unwrap();
                    // SkeletalTrapezoidation.cpp:2123 const coord_t width = beading.bead_widths[inset_index];
                    let width = beading.bead_widths[inset_index];
                    // SkeletalTrapezoidation.cpp:2128 const coord_t r = width / 8;
                    let r = width / 8;
                    // SkeletalTrapezoidation.cpp:2129 constexpr coord_t n_segments = 6;
                    let n_segments: Coord = 6;
                    // SkeletalTrapezoidation.cpp:2130 for (coord_t segment = 0; segment < n_segments; segment++)
                    for segment in 0..n_segments {
                        // SkeletalTrapezoidation.cpp:2131 float a = 2.0 * M_PI / n_segments * segment;
                        // C++ `a` is `float`: the double expression is truncated to f32, then
                        // `cos(a)`/`sin(a)` use the float overloads and `r * cos(a)` is f32.
                        let a: f32 =
                            (2.0_f64 * std::f64::consts::PI / n_segments as f64 * segment as f64) as f32;
                        // SkeletalTrapezoidation.cpp:2132 line.junctions.emplace_back(ExtrusionJunction(node.p + Point(r * cos(a), r * sin(a)), width, inset_index, false));
                        line.junctions.push(ExtrusionJunction::with_hole_compensation(
                            node.base.p
                                // SINGLE_BEAD_CIRCLE_LRINT (on): the two floats go to
                                // `Point(double, double)`, which rounds with lrint
                                // (Point.hpp:179). =0 truncates them.
                                + if crate::faithful_gate("SINGLE_BEAD_CIRCLE_LRINT") {
                                    Point::new(
                                        ((r as f32 * a.cos()) as f64).point_round() as Coord,
                                        ((r as f32 * a.sin()) as f64).point_round() as Coord,
                                    )
                                } else {
                                    Point::new(
                                        (r as f32 * a.cos()) as Coord,
                                        (r as f32 * a.sin()) as Coord,
                                    )
                                },
                            width,
                            inset_index,
                            false,
                        ));
                    }
                }
            }
        }
    }

    // SkeletalTrapezoidation.cpp:1405-1467
    // void SkeletalTrapezoidation::generateExtraRibs()
    pub fn generate_extra_ribs(&mut self) {
        {
            // SkeletalTrapezoidation.cpp:1407 for (auto edge_it = graph.edges.begin(); edge_it != graph.edges.end(); ++edge_it)
            //
            // insertNode appends new edges after `end()`; snapshot the original edge set.
            let edges: Vec<EdgePtr> = self
                .graph
                .edges
                .iter()
                .collect();
            for edge in edges {
                // SkeletalTrapezoidation.cpp:1409 edge_t& edge = *edge_it;
                let from = self.graph[edge].from.unwrap();
                let to = self.graph[edge].to.unwrap();

                // SkeletalTrapezoidation.cpp:1411-1414 if (!edge.data.isCentral() || shorter_then(edge.to->p - edge.from->p, discretization_step_size) || edge.from->data.distance_to_boundary >= edge.to->data.distance_to_boundary)
                if !self.graph[edge].data.is_central()
                    || shorter_then(&(self.graph[to].p - self.graph[from].p), self.discretization_step_size)
                    || self.graph[from].data.distance_to_boundary >= self.graph[to].data.distance_to_boundary
                {
                    // SkeletalTrapezoidation.cpp:1415 continue;
                    continue;
                }

                // SkeletalTrapezoidation.cpp:1419 std::vector<coord_t> rib_thicknesses = beading_strategy.getNonlinearThicknesses(edge.from->data.bead_count);
                let rib_thicknesses = self
                    .beading_strategy
                    .get_nonlinear_thicknesses(self.graph[from].data.bead_count);

                // SkeletalTrapezoidation.cpp:1421 if (rib_thicknesses.empty()) continue;
                if rib_thicknesses.is_empty() {
                    continue;
                }

                // SkeletalTrapezoidation.cpp:1424 node_t* from = edge.from;
                // SkeletalTrapezoidation.cpp:1425 node_t* to = edge.to;
                // SkeletalTrapezoidation.cpp:1426 Point a = from->p;
                let a = self.graph[from].p;
                // SkeletalTrapezoidation.cpp:1427 Point b = to->p;
                let b = self.graph[to].p;
                // SkeletalTrapezoidation.cpp:1428 Point ab = b - a;
                let ab = b - a;
                // SkeletalTrapezoidation.cpp:1429 coord_t ab_size = ab.cast<int64_t>().norm();
                let ab_size = ab.length() as Coord;
                // SkeletalTrapezoidation.cpp:1430 coord_t a_R = edge.from->data.distance_to_boundary;
                let a_r = self.graph[from].data.distance_to_boundary;
                // SkeletalTrapezoidation.cpp:1431 coord_t b_R = edge.to->data.distance_to_boundary;
                let b_r = self.graph[to].data.distance_to_boundary;

                // SkeletalTrapezoidation.cpp:1433 edge_t* last_edge_replacing_input = &edge;
                let mut last_edge_replacing_input = edge;
                // SkeletalTrapezoidation.cpp:1434 for (coord_t rib_thickness : rib_thicknesses)
                for rib_thickness in rib_thicknesses {
                    // SkeletalTrapezoidation.cpp:1436 if (rib_thickness / 2 <= a_R)
                    if rib_thickness / 2 <= a_r {
                        // SkeletalTrapezoidation.cpp:1438 continue;
                        continue;
                    }
                    // SkeletalTrapezoidation.cpp:1440 if (rib_thickness / 2 >= b_R)
                    if rib_thickness / 2 >= b_r {
                        // SkeletalTrapezoidation.cpp:1442 break;
                        break;
                    }

                    // SkeletalTrapezoidation.cpp:1445 coord_t new_node_bead_count = std::min(edge.from->data.bead_count, edge.to->data.bead_count);
                    let new_node_bead_count = std::cmp::min(
                        self.graph[from].data.bead_count,
                        self.graph[to].data.bead_count,
                    );
                    // SkeletalTrapezoidation.cpp:1446 coord_t end_pos = int64_t(ab_size) * int64_t(rib_thickness / 2 - a_R) / int64_t(b_R - a_R);
                    let end_pos =
                        (ab_size as i64) * ((rib_thickness / 2 - a_r) as i64) / ((b_r - a_r) as i64);
                    // SkeletalTrapezoidation.cpp:1447 assert(end_pos > 0);
                    debug_assert!(end_pos > 0);
                    // SkeletalTrapezoidation.cpp:1448 assert(end_pos < ab_size);
                    debug_assert!(end_pos < ab_size);
                    // SkeletalTrapezoidation.cpp:1449 node_t* close_node = (end_pos < ab_size / 2)? from : to;
                    let close_node = if end_pos < ab_size / 2 { from } else { to };
                    // SkeletalTrapezoidation.cpp:1450 if ((end_pos < snap_dist || end_pos > ab_size - snap_dist) && close_node->data.bead_count == new_node_bead_count)
                    if (end_pos < snap_dist() || end_pos > ab_size - snap_dist())
                        && self.graph[close_node].data.bead_count == new_node_bead_count
                    {
                        // SkeletalTrapezoidation.cpp:1454 assert(end_pos <= ab_size);
                        debug_assert!(end_pos <= ab_size);
                        // SkeletalTrapezoidation.cpp:1455 close_node->data.transition_ratio = 0;
                        self.graph[close_node].data.transition_ratio = 0.0;
                        // SkeletalTrapezoidation.cpp:1456 continue;
                        continue;
                    }
                    // SkeletalTrapezoidation.cpp:1458 Point mid = a + normal(ab, end_pos);
                    let mid = a + normal(ab, end_pos);

                    // SkeletalTrapezoidation.cpp:1460-1464 asserts + insertNode
                    debug_assert!(self.graph[last_edge_replacing_input].data.is_central());
                    debug_assert!(
                        self.graph[last_edge_replacing_input].data.edge_type != EdgeType::ExtraVd
                    );
                    // SkeletalTrapezoidation.cpp:1462 last_edge_replacing_input = graph.insertNode(last_edge_replacing_input, mid, new_node_bead_count);
                    last_edge_replacing_input =
                        self.graph.insert_node(last_edge_replacing_input, mid, new_node_bead_count);
                    debug_assert!(
                        self.graph[last_edge_replacing_input].data.edge_type != EdgeType::ExtraVd
                    );
                    debug_assert!(self.graph[last_edge_replacing_input].data.is_central());
                }
            }
        }
    }
}

/// The two `filterCentral` overloads of SkeletalTrapezoidation.hpp (`void filterCentral(coord_t
/// max_length)` and `bool filterCentral(edge_t* starting_edge, coord_t traveled_dist, coord_t
/// max_length)`), one implementation per argument list.
pub trait FilterCentral<A> {
    type Output;
    fn filter_central(&mut self, args: A) -> Self::Output;
}

impl FilterCentral<Coord> for SkeletalTrapezoidation<'_> {
    type Output = ();
    // SkeletalTrapezoidation.cpp:653-662
    // void SkeletalTrapezoidation::filterCentral(coord_t max_length)
    fn filter_central(&mut self, max_length: Coord) {
        {
            // SkeletalTrapezoidation.cpp:655 for (edge_t& edge : graph.edges)
            let edges: Vec<EdgePtr> = self
                .graph
                .edges
                .iter()
                .collect();
            for edge in edges {
                let edge_st = self.graph.st_edge(edge);
                let to = self.graph[edge].to.unwrap();
                // SkeletalTrapezoidation.cpp:657 if (isEndOfCentral(edge) && edge.to->isLocalMaximum() && !edge.to->isLocalMaximum())
                if self.is_end_of_central(edge)
                    && self.graph.st_node(to).is_local_maximum(&self.graph, false)
                    && !self.graph.st_node(to).is_local_maximum(&self.graph, false)
                {
                    // SkeletalTrapezoidation.cpp:659 filterCentral(edge.twin, 0, max_length);
                    let _ = edge_st; // edge_st unused except as readability anchor
                    self.filter_central((self.graph[edge].twin.unwrap(), 0, max_length));
                }
            }
        }
    }
}

impl FilterCentral<(EdgePtr, Coord, Coord)> for SkeletalTrapezoidation<'_> {
    type Output = bool;
    // SkeletalTrapezoidation.cpp:664-688
    // bool SkeletalTrapezoidation::filterCentral(edge_t* starting_edge, coord_t traveled_dist, coord_t max_length)
    fn filter_central(
        &mut self,
        (starting_edge, traveled_dist, max_length): (EdgePtr, Coord, Coord),
    ) -> bool {
        {
            // SkeletalTrapezoidation.cpp:666 coord_t length = (starting_edge->from->p - starting_edge->to->p).cast<int64_t>().norm();
            let length = (self.graph[self.graph[starting_edge].from.unwrap()].p - self.graph[self.graph[starting_edge].to.unwrap()].p).length() as Coord;
            // SkeletalTrapezoidation.cpp:667 if (traveled_dist + length > max_length)
            if traveled_dist + length > max_length {
                // SkeletalTrapezoidation.cpp:669 return false;
                return false;
            }

            // SkeletalTrapezoidation.cpp:672 bool should_dissolve = true;
            let mut should_dissolve = true;
            // SkeletalTrapezoidation.cpp:673 for (edge_t* next_edge = starting_edge->next; next_edge && next_edge != starting_edge->twin; next_edge = next_edge->twin->next)
            let twin = self.graph[starting_edge].twin;
            let mut next_edge = self.graph[starting_edge].next;
            while next_edge.is_some() && next_edge != twin {
                let ne = next_edge.unwrap();
                // SkeletalTrapezoidation.cpp:675 if (next_edge->data.isCentral())
                if self.graph[ne].data.is_central() {
                    // SkeletalTrapezoidation.cpp:677 should_dissolve &= filterCentral(next_edge, traveled_dist + length, max_length);
                    should_dissolve &= self.filter_central((ne, traveled_dist + length, max_length));
                }
                next_edge = self.graph[self.graph[ne].twin.unwrap()].next;
            }

            // SkeletalTrapezoidation.cpp:681 should_dissolve &= !starting_edge->to->isLocalMaximum();
            should_dissolve &= !self.graph.st_node(self.graph[starting_edge].to.unwrap()).is_local_maximum(&self.graph, false);
            // SkeletalTrapezoidation.cpp:682 if (should_dissolve)
            if should_dissolve {
                // SkeletalTrapezoidation.cpp:684 starting_edge->data.setIsCentral(false);
                self.graph[starting_edge].data.set_is_central(false);
                // SkeletalTrapezoidation.cpp:685 starting_edge->twin->data.setIsCentral(false);
                let target = self.graph[starting_edge].twin.unwrap();
                self.graph[target].data.set_is_central(false);
            }
            // SkeletalTrapezoidation.cpp:687 return should_dissolve;
            should_dissolve
        }
    }
}

/// The two `filterNoncentralRegions` overloads of SkeletalTrapezoidation.hpp (`void
/// filterNoncentralRegions()` and `bool filterNoncentralRegions(edge_t* to_edge, coord_t bead_count,
/// coord_t traveled_dist, coord_t max_dist)`), one implementation per argument list (`()` for none).
pub trait FilterNoncentralRegions<A> {
    type Output;
    fn filter_noncentral_regions(&mut self, args: A) -> Self::Output;
}

impl FilterNoncentralRegions<()> for SkeletalTrapezoidation<'_> {
    type Output = ();
    // SkeletalTrapezoidation.cpp:733-749
    // void SkeletalTrapezoidation::filterNoncentralRegions()
    fn filter_noncentral_regions(&mut self, (): ()) {
        {
            // SkeletalTrapezoidation.cpp:735 for (edge_t& edge : graph.edges)
            let edges: Vec<EdgePtr> = self
                .graph
                .edges
                .iter()
                .collect();
            for edge in edges {
                // SkeletalTrapezoidation.cpp:737 if (!isEndOfCentral(edge))
                if !self.is_end_of_central(edge) {
                    // SkeletalTrapezoidation.cpp:739 continue;
                    continue;
                }
                let to = self.graph[edge].to.unwrap();
                let bead_count = self.graph[to].data.bead_count;
                let dtb = self.graph[to].data.distance_to_boundary;
                // SkeletalTrapezoidation.cpp:741 if(edge.to->data.bead_count < 0 && edge.to->data.distance_to_boundary != 0)
                if bead_count < 0 && dtb != 0 {
                    log::warn!("Encountered an uninitialized bead at the boundary!");
                }
                // SkeletalTrapezoidation.cpp:745 assert(edge.to->data.bead_count >= 0 || edge.to->data.distance_to_boundary == 0);
                debug_assert!(bead_count >= 0 || dtb == 0);
                // SkeletalTrapezoidation.cpp:746 constexpr coord_t max_dist = scaled<coord_t>(0.4);
                let max_dist: Coord = scaled(0.4);
                // SkeletalTrapezoidation.cpp:747 filterNoncentralRegions(&edge, edge.to->data.bead_count, 0, max_dist);
                self.filter_noncentral_regions((edge, bead_count, 0, max_dist));
            }
        }
    }
}

impl FilterNoncentralRegions<(EdgePtr, Coord, Coord, Coord)> for SkeletalTrapezoidation<'_> {
    type Output = bool;
    // SkeletalTrapezoidation.cpp:751-793
    // bool SkeletalTrapezoidation::filterNoncentralRegions(edge_t* to_edge, coord_t bead_count, coord_t traveled_dist, coord_t max_dist)
    fn filter_noncentral_regions(
        &mut self,
        (to_edge, bead_count, traveled_dist, max_dist): (EdgePtr, Coord, Coord, Coord),
    ) -> bool {
        {
            // SkeletalTrapezoidation.cpp:753 coord_t r = to_edge->to->data.distance_to_boundary;
            let r = self.graph[self.graph[to_edge].to.unwrap()].data.distance_to_boundary;

            // SkeletalTrapezoidation.cpp:755 edge_t* next_edge = to_edge->next;
            let mut next_edge = self.graph[to_edge].next;
            let twin = self.graph[to_edge].twin;
            // SkeletalTrapezoidation.cpp:756 for (; next_edge && next_edge != to_edge->twin; next_edge = next_edge->twin->next)
            while next_edge.is_some() && next_edge != twin {
                let ne = next_edge.unwrap();
                let ne_to_dtb = self.graph[self.graph[ne].to.unwrap()].data.distance_to_boundary;
                let seg = self.graph[self.graph[ne].to.unwrap()].p - self.graph[self.graph[ne].from.unwrap()].p;
                // SkeletalTrapezoidation.cpp:758 if (next_edge->to->data.distance_to_boundary >= r || shorter_then(..., scaled<coord_t>(0.01)))
                if ne_to_dtb >= r || shorter_then(&seg, scaled(0.01)) {
                    // SkeletalTrapezoidation.cpp:760 break;
                    break;
                }
                next_edge = self.graph[self.graph[ne].twin.unwrap()].next;
            }
            // SkeletalTrapezoidation.cpp:763 if (next_edge == to_edge->twin || ! next_edge)
            if next_edge == twin || next_edge.is_none() {
                // SkeletalTrapezoidation.cpp:765 return false;
                return false;
            }
            let next_edge = next_edge.unwrap();

            // SkeletalTrapezoidation.cpp:768 const coord_t length = (next_edge->to->p - next_edge->from->p).cast<int64_t>().norm();
            let length = (self.graph[self.graph[next_edge].to.unwrap()].p
                - self.graph[self.graph[next_edge].from.unwrap()].p)
                .length() as Coord;

            // SkeletalTrapezoidation.cpp:770 bool dissolve = false;
            let dissolve;
            let next_to = self.graph[next_edge].to.unwrap();
            let next_bead_count = self.graph[next_to].data.bead_count;
            // SkeletalTrapezoidation.cpp:771 if (next_edge->to->data.bead_count == bead_count)
            if next_bead_count == bead_count {
                // SkeletalTrapezoidation.cpp:773 dissolve = true;
                dissolve = true;
            }
            // SkeletalTrapezoidation.cpp:775 else if (next_edge->to->data.bead_count < 0)
            else if next_bead_count < 0 {
                // SkeletalTrapezoidation.cpp:777 dissolve = filterNoncentralRegions(next_edge, bead_count, traveled_dist + length, max_dist);
                dissolve = self.filter_noncentral_regions((
                    next_edge,
                    bead_count,
                    traveled_dist + length,
                    max_dist,
                ));
            }
            // SkeletalTrapezoidation.cpp:779 else // Upward bead count is different
            else {
                // SkeletalTrapezoidation.cpp:782 dissolve = (traveled_dist + length < max_dist) && std::abs(next_edge->to->data.bead_count - bead_count) == 1;
                dissolve =
                    (traveled_dist + length < max_dist) && (next_bead_count - bead_count).abs() == 1;
            }

            // SkeletalTrapezoidation.cpp:785 if (dissolve)
            if dissolve {
                // SkeletalTrapezoidation.cpp:787 next_edge->data.setIsCentral(true);
                self.graph[next_edge].data.set_is_central(true);
                // SkeletalTrapezoidation.cpp:788 next_edge->twin->data.setIsCentral(true);
                let target = self.graph[next_edge].twin.unwrap();
                self.graph[target].data.set_is_central(true);
                // SkeletalTrapezoidation.cpp:789 next_edge->to->data.bead_count = beading_strategy.getOptimalBeadCount(next_edge->to->data.distance_to_boundary * 2);
                let dtb = self.graph[next_to].data.distance_to_boundary;
                self.graph[next_to].data.bead_count =
                    self.beading_strategy.get_optimal_bead_count(dtb * 2);
                // SkeletalTrapezoidation.cpp:790 next_edge->to->data.transition_ratio = 0;
                self.graph[next_to].data.transition_ratio = 0.0;
            }
            // SkeletalTrapezoidation.cpp:792 return dissolve;
            dissolve
        }
    }
}

/// The two `propagateBeadingsDownward` overloads of SkeletalTrapezoidation.hpp (over
/// `std::vector<edge_t*>& upward_quad_mids` and over `edge_t* edge_to_peak`, both with
/// `ptr_vector_t<BeadingPropagation>& node_beadings`), one implementation per argument list.
pub trait PropagateBeadingsDownward<A> {
    fn propagate_beadings_downward(&mut self, args: A);
}

impl<'b> PropagateBeadingsDownward<(&'b mut [EdgePtr], &'b mut Vec<Arc<RwLock<BeadingPropagation>>>)>
    for SkeletalTrapezoidation<'_>
{
    // SkeletalTrapezoidation.cpp:1637-1658
    // void SkeletalTrapezoidation::propagateBeadingsDownward(std::vector<edge_t*>& upward_quad_mids, ptr_vector_t<BeadingPropagation>& node_beadings)
    fn propagate_beadings_downward(
        &mut self,
        (upward_quad_mids, node_beadings): (&'b mut [EdgePtr], &'b mut Vec<Arc<RwLock<BeadingPropagation>>>),
    ) {
        {
            // SkeletalTrapezoidation.cpp:1639 for (edge_t* upward_quad_mid : upward_quad_mids)
            for &upward_quad_mid in upward_quad_mids.iter() {
                if crate::probe_enabled("UPPROBE") {
                    let dn_central = self.graph[upward_quad_mid].data.is_central();
                    let f = self.graph[upward_quad_mid].from.unwrap();
                    let t = self.graph[upward_quad_mid].to.unwrap();
                    let dn_equi = !dn_central
                        && self.graph[f].data.distance_to_boundary
                            == self.graph[t].data.distance_to_boundary
                        && self.graph[f].data.has_beading()
                        && !self.graph[t].data.has_beading();
                    dnprobe_tick(dn_central, dn_equi);
                }
                // SkeletalTrapezoidation.cpp:1642 if (!upward_quad_mid->data.isCentral())
                if !self.graph[upward_quad_mid].data.is_central() {
                    let from = self.graph[upward_quad_mid].from.unwrap();
                    let to = self.graph[upward_quad_mid].to.unwrap();
                    // SkeletalTrapezoidation.cpp:1645-1647 if (from->...dtb == to->...dtb && from->hasBeading() && !to->hasBeading())
                    if self.graph[from].data.distance_to_boundary == self.graph[to].data.distance_to_boundary
                        && self.graph[from].data.has_beading()
                        && !self.graph[to].data.has_beading()
                    {
                        // SkeletalTrapezoidation.cpp:1650 propagateBeadingsDownward(upward_quad_mid->twin, node_beadings);
                        self.propagate_beadings_downward((
                            self.graph[upward_quad_mid].twin.unwrap(),
                            &mut *node_beadings,
                        ));
                    } else {
                        // SkeletalTrapezoidation.cpp:1654 propagateBeadingsDownward(upward_quad_mid, node_beadings);
                        self.propagate_beadings_downward((upward_quad_mid, &mut *node_beadings));
                    }
                }
            }
        }
    }
}

impl<'b> PropagateBeadingsDownward<(EdgePtr, &'b mut Vec<Arc<RwLock<BeadingPropagation>>>)> for SkeletalTrapezoidation<'_> {
    // SkeletalTrapezoidation.cpp:1660-1706
    // void SkeletalTrapezoidation::propagateBeadingsDownward(edge_t* edge_to_peak, ptr_vector_t<BeadingPropagation>& node_beadings)
    fn propagate_beadings_downward(
        &mut self,
        (edge_to_peak, node_beadings): (EdgePtr, &'b mut Vec<Arc<RwLock<BeadingPropagation>>>),
    ) {
        {
            let to = self.graph[edge_to_peak].to.unwrap();
            let from = self.graph[edge_to_peak].from.unwrap();
            // SkeletalTrapezoidation.cpp:1662 coord_t length = (edge_to_peak->to->p - edge_to_peak->from->p).cast<int64_t>().norm();
            let length = (self.graph[to].p - self.graph[from].p).length() as Coord;
            // SkeletalTrapezoidation.cpp:1663 BeadingPropagation& top_beading = *getOrCreateBeading(edge_to_peak->to, node_beadings);
            let top_beading_arc = self.get_or_create_beading(to, node_beadings);
            // SkeletalTrapezoidation.cpp:1664 assert(top_beading.beading.total_thickness >= edge_to_peak->to->data.distance_to_boundary * 2);
            debug_assert!(
                top_beading_arc.read().beading.total_thickness >= self.graph[to].data.distance_to_boundary * 2
            );
            // SkeletalTrapezoidation.cpp:1665 if(top_beading.beading.total_thickness < edge_to_peak->to->data.distance_to_boundary * 2)
            if top_beading_arc.read().beading.total_thickness < self.graph[to].data.distance_to_boundary * 2 {
                log::warn!("Top bead is beyond the center of the total width.");
            }
            // SkeletalTrapezoidation.cpp:1669 assert(!top_beading.is_upward_propagated_only);
            debug_assert!(!top_beading_arc.read().is_upward_propagated_only);

            // SkeletalTrapezoidation.cpp:1671 if(!edge_to_peak->from->data.hasBeading())
            if !self.graph[from].data.has_beading() {
                // SkeletalTrapezoidation.cpp:1673 BeadingPropagation propagated_beading = top_beading;
                let mut propagated_beading = top_beading_arc.read().clone();
                // SkeletalTrapezoidation.cpp:1674 propagated_beading.dist_from_top_source += length;
                propagated_beading.dist_from_top_source += length;
                propclass_tick(1);
                // SkeletalTrapezoidation.cpp:1675 node_beadings.emplace_back(new BeadingPropagation(propagated_beading));
                let total_thickness = propagated_beading.beading.total_thickness;
                let bp = Arc::new(RwLock::new(propagated_beading));
                node_beadings.push(bp.clone());
                // SkeletalTrapezoidation.cpp:1676 edge_to_peak->from->data.setBeading(node_beadings.back());
                self.graph[from].data.set_beading(bp);
                // SkeletalTrapezoidation.cpp:1677 assert(propagated_beading.beading.total_thickness >= edge_to_peak->from->data.distance_to_boundary * 2);
                debug_assert!(total_thickness >= self.graph[from].data.distance_to_boundary * 2);
                // SkeletalTrapezoidation.cpp:1678 if(propagated_beading.beading.total_thickness < edge_to_peak->from->data.distance_to_boundary * 2)
                if total_thickness < self.graph[from].data.distance_to_boundary * 2 {
                    log::warn!("Propagated bead is beyond the center of the total width.");
                }
            } else {
                // SkeletalTrapezoidation.cpp:1685 BeadingPropagation& bottom_beading = *edge_to_peak->from->data.getBeading();
                let bottom_beading_arc = self.graph[from].data.get_beading().unwrap();
                // SkeletalTrapezoidation.cpp:1686 coord_t total_dist = top_beading.dist_from_top_source + length + bottom_beading.dist_to_bottom_source;
                let total_dist = top_beading_arc.read().dist_from_top_source
                    + length
                    + bottom_beading_arc.read().dist_to_bottom_source;
                // SkeletalTrapezoidation.cpp:1687 double ratio_of_top = static_cast<float>(bottom_beading.dist_to_bottom_source) / std::min(total_dist, beading_propagation_transition_dist);
                // C++ evaluates `float / int` in f32 (the int operand is promoted to float),
                // then widens the f32 result to the `double` target.
                let mut ratio_of_top = ((bottom_beading_arc.read().dist_to_bottom_source as f32)
                    / std::cmp::min(total_dist, self.beading_propagation_transition_dist) as f32)
                    as f64;
                // SkeletalTrapezoidation.cpp:1688 ratio_of_top = std::max(0.0, ratio_of_top);
                ratio_of_top = ratio_of_top.max(0.0);
                // R546 probe (PROPPROBE=1): which branch runs? `ratio_of_top >= 1.0`
                // is a PURE COPY of the top beading onto the bottom node (:1691),
                // which is exactly the sharing R545 identified by exact equality.
                // The `else` interpolates. Measure the split and the ratio, plus the
                // runtime value of `beading_propagation_transition_dist` (R490/R525:
                // read the constant, do not assume it).
                if crate::probe_enabled("PROPPROBE") {
                    propprobe(ratio_of_top, self.beading_propagation_transition_dist, total_dist);
                }
                // SkeletalTrapezoidation.cpp:1689 if (ratio_of_top >= 1.0)
                if ratio_of_top >= 1.0 {
                    propclass_tick(2);
                    // SkeletalTrapezoidation.cpp:1691 bottom_beading = top_beading;
                    let mut new_bottom = top_beading_arc.read().clone();
                    // SkeletalTrapezoidation.cpp:1692 bottom_beading.dist_from_top_source += length;
                    new_bottom.dist_from_top_source += length;
                    *bottom_beading_arc.write() = new_bottom;
                } else {
                    // SkeletalTrapezoidation.cpp:1696 Beading merged_beading = interpolate(top_beading.beading, ratio_of_top, bottom_beading.beading, edge_to_peak->from->data.distance_to_boundary);
                    let top_beading_b = top_beading_arc.read().beading.clone();
                    let bottom_beading_b = bottom_beading_arc.read().beading.clone();
                    let pc_w_before = bottom_beading_b.bead_widths.first().copied();
                    let merged_beading = self.interpolate((
                        &top_beading_b,
                        ratio_of_top,
                        &bottom_beading_b,
                        self.graph[from].data.distance_to_boundary,
                    ));
                    if crate::probe_enabled("PROPCLASS") {
                        if let (Some(wb), Some(wa)) =
                            (pc_w_before, merged_beading.bead_widths.first().copied())
                        {
                            propclass_interp_delta((wa - wb).abs());
                        }
                    }
                    propclass_tick(3);
                    // SkeletalTrapezoidation.cpp:1697 bottom_beading = BeadingPropagation(merged_beading);
                    let mut new_bottom = BeadingPropagation::new(merged_beading.clone());
                    // SkeletalTrapezoidation.cpp:1698 bottom_beading.is_upward_propagated_only = false;
                    new_bottom.is_upward_propagated_only = false;
                    *bottom_beading_arc.write() = new_bottom;
                    // SkeletalTrapezoidation.cpp:1699 assert(merged_beading.total_thickness >= edge_to_peak->from->data.distance_to_boundary * 2);
                    debug_assert!(
                        merged_beading.total_thickness >= self.graph[from].data.distance_to_boundary * 2
                    );
                    // SkeletalTrapezoidation.cpp:1700 if(merged_beading.total_thickness < edge_to_peak->from->data.distance_to_boundary * 2)
                    if merged_beading.total_thickness < self.graph[from].data.distance_to_boundary * 2 {
                        log::warn!("Merged bead is beyond the center of the total width.");
                    }
                }
            }
        }
    }
}

/// The two `interpolate` overloads of SkeletalTrapezoidation.hpp (`Beading interpolate(const Beading&
/// left, double ratio_left_to_whole, const Beading& right, coord_t switching_radius) const` and
/// `Beading interpolate(const Beading& left, double ratio_left_to_whole, const Beading& right) const`),
/// one implementation per argument list: `st.interpolate((left, ratio, right))` and
/// `st.interpolate((left, ratio, right, switching_radius))`.
pub trait Interpolate<A> {
    fn interpolate(&self, args: A) -> Beading;
}

impl<'b> Interpolate<(&'b Beading, f64, &'b Beading, Coord)> for SkeletalTrapezoidation<'_> {
    // SkeletalTrapezoidation.cpp:1709-1749
    // SkeletalTrapezoidation::Beading SkeletalTrapezoidation::interpolate(const Beading& left, double ratio_left_to_whole, const Beading& right, coord_t switching_radius) const
    fn interpolate(
        &self,
        (left, ratio_left_to_whole, right, switching_radius): (&'b Beading, f64, &'b Beading, Coord),
    ) -> Beading {
        // SkeletalTrapezoidation.cpp:1711 assert(ratio_left_to_whole >= 0.0 && ratio_left_to_whole <= 1.0);
        debug_assert!((0.0..=1.0).contains(&ratio_left_to_whole));
        // SkeletalTrapezoidation.cpp:1712 Beading ret = interpolate(left, ratio_left_to_whole, right);
        let ret = self.interpolate((left, ratio_left_to_whole, right));

        // SkeletalTrapezoidation.cpp:1716 coord_t next_inset_idx;
        let mut next_inset_idx: i64;
        // SkeletalTrapezoidation.cpp:1717 for (next_inset_idx = left.toolpath_locations.size() - 1; next_inset_idx >= 0; next_inset_idx--)
        next_inset_idx = left.toolpath_locations.len() as i64 - 1;
        while next_inset_idx >= 0 {
            // SkeletalTrapezoidation.cpp:1719 if (switching_radius > left.toolpath_locations[next_inset_idx])
            if switching_radius > left.toolpath_locations[next_inset_idx as usize] {
                // SkeletalTrapezoidation.cpp:1721 break;
                break;
            }
            next_inset_idx -= 1;
        }
        // SkeletalTrapezoidation.cpp:1724 if (next_inset_idx < 0)
        if next_inset_idx < 0 {
            // SkeletalTrapezoidation.cpp:1726 assert(left.toolpath_locations.empty() || left.toolpath_locations.front() >= switching_radius);
            debug_assert!(
                left.toolpath_locations.is_empty()
                    || left.toolpath_locations[0] >= switching_radius
            );
            // SkeletalTrapezoidation.cpp:1727 return ret;
            return ret;
        }
        // SkeletalTrapezoidation.cpp:1729 if (next_inset_idx + 1 == coord_t(left.toolpath_locations.size()))
        if next_inset_idx + 1 == left.toolpath_locations.len() as i64 {
            // SkeletalTrapezoidation.cpp:1731 return ret;
            return ret;
        }
        // OrcaSlicer's SkeletalTrapezoidation.cpp:1701-1705: `ret` follows the thicker of left/right, which can hold fewer
        // insets than left when bead count and thickness disagree. The other two engines read past its end there.
        if next_inset_idx >= ret.toolpath_locations.len() as i64 {
            return ret;
        }
        // SkeletalTrapezoidation.cpp:1733-1735 asserts
        debug_assert!(next_inset_idx < left.toolpath_locations.len() as i64);
        debug_assert!(left.toolpath_locations[next_inset_idx as usize] <= switching_radius);
        debug_assert!(left.toolpath_locations[(next_inset_idx + 1) as usize] >= switching_radius);
        // SkeletalTrapezoidation.cpp:1736 if (ret.toolpath_locations[next_inset_idx] > switching_radius)
        if ret.toolpath_locations[next_inset_idx as usize] > switching_radius {
            // SkeletalTrapezoidation.cpp:1744 float new_ratio = static_cast<float>(switching_radius - right.toolpath_locations[next_inset_idx]) / static_cast<float>(left.toolpath_locations[next_inset_idx] - right.toolpath_locations[next_inset_idx]);
            let new_ratio = (switching_radius - right.toolpath_locations[next_inset_idx as usize])
                as f32
                / (left.toolpath_locations[next_inset_idx as usize]
                    - right.toolpath_locations[next_inset_idx as usize]) as f32;
            // SkeletalTrapezoidation.cpp:1745 new_ratio = std::min(1.0, new_ratio + 0.1);
            // C++ `new_ratio` is `float`: the std::min result (double) is truncated back to f32.
            let new_ratio: f32 = (new_ratio as f64 + 0.1_f64).min(1.0) as f32;
            // SkeletalTrapezoidation.cpp:1746 return interpolate(left, new_ratio, right);
            return self.interpolate((left, new_ratio as f64, right));
        }
        // SkeletalTrapezoidation.cpp:1748 return ret;
        ret
    }
}

impl<'b> Interpolate<(&'b Beading, f64, &'b Beading)> for SkeletalTrapezoidation<'_> {
    // SkeletalTrapezoidation.cpp:1752-1771
    // SkeletalTrapezoidation::Beading SkeletalTrapezoidation::interpolate(const Beading& left, double ratio_left_to_whole, const Beading& right) const
    fn interpolate(&self, (left, ratio_left_to_whole, right): (&'b Beading, f64, &'b Beading)) -> Beading {
        // SkeletalTrapezoidation.cpp:1754 assert(ratio_left_to_whole >= 0.0 && ratio_left_to_whole <= 1.0);
        debug_assert!((0.0..=1.0).contains(&ratio_left_to_whole));
        // SkeletalTrapezoidation.cpp:1755 float ratio_right_to_whole = 1.0 - ratio_left_to_whole;
        // C++ `ratio_right_to_whole` is `float`: the double subtraction is truncated to f32.
        let ratio_right_to_whole: f32 = (1.0 - ratio_left_to_whole) as f32;

        // SkeletalTrapezoidation.cpp:1757 Beading ret = (left.total_thickness > right.total_thickness)? left : right;
        let mut ret = if left.total_thickness > right.total_thickness {
            left.clone()
        } else {
            right.clone()
        };
        // SkeletalTrapezoidation.cpp:1758 for (size_t inset_idx = 0; inset_idx < std::min(left.bead_widths.size(), right.bead_widths.size()); inset_idx++)
        let n = std::cmp::min(left.bead_widths.len(), right.bead_widths.len());
        // R944: faithful_gate ARACHNE_INTERPOLATE_FMA (the pin's two sums are fused multiply-adds).
        let fma = crate::faithful_gate("ARACHNE_INTERPOLATE_FMA");
        // R944 probe ST_INTERP_DUMP (diagnostic only, never changes output): the inputs of the calls whose
        // two sums truncate differently fused and unfused, for tests/data/skeletal_trapezoidation/gen.cpp.
        if crate::probe_enabled("ST_INTERP_DUMP") {
            let sens = |l: Coord, r: Coord| {
                let rhs = (ratio_right_to_whole * r as f32) as f64;
                (ratio_left_to_whole * l as f64 + rhs) as Coord != ratio_left_to_whole.mul_add(l as f64, rhs) as Coord
            };
            let hit = (0..n).any(|i| {
                (left.bead_widths[i] != 0 && right.bead_widths[i] != 0 && sens(left.bead_widths[i], right.bead_widths[i]))
                    || sens(left.toolpath_locations[i], right.toolpath_locations[i])
            });
            if hit {
                let fmt = |b: &Beading| {
                    let mut t = format!("{} {} {}", b.total_thickness, b.left_over, b.bead_widths.len());
                    for w in &b.bead_widths {
                        t += &format!(" {w}");
                    }
                    for w in &b.toolpath_locations {
                        t += &format!(" {w}");
                    }
                    t
                };
                eprintln!("STI {:016x} L {} R {}", ratio_left_to_whole.to_bits(), fmt(left), fmt(right));
            }
        }
        for inset_idx in 0..n {
            // SkeletalTrapezoidation.cpp:1760 if(left.bead_widths[inset_idx] == 0 || right.bead_widths[inset_idx] == 0)
            if left.bead_widths[inset_idx] == 0 || right.bead_widths[inset_idx] == 0 {
                // SkeletalTrapezoidation.cpp:1762 ret.bead_widths[inset_idx] = 0;
                ret.bead_widths[inset_idx] = 0;
            } else {
                // SkeletalTrapezoidation.cpp:1766 ret.bead_widths[inset_idx] = ratio_left_to_whole * left.bead_widths[inset_idx] + ratio_right_to_whole * right.bead_widths[inset_idx];
                // Left term is `double * int -> double`; right term is `float * int -> float`,
                // promoted to double for the sum, then truncated to coord_t.
                // clang -ffp-contract=on fuses the left (double) product into the add:
                // fmuladd(ratio_left_to_whole, double(left), double(float product)).
                let rhs = (ratio_right_to_whole * right.bead_widths[inset_idx] as f32) as f64;
                ret.bead_widths[inset_idx] = if fma {
                    ratio_left_to_whole.mul_add(left.bead_widths[inset_idx] as f64, rhs) as Coord
                } else {
                    (ratio_left_to_whole * left.bead_widths[inset_idx] as f64 + rhs) as Coord
                };
            }
            // SkeletalTrapezoidation.cpp:1768 ret.toolpath_locations[inset_idx] = ratio_left_to_whole * left.toolpath_locations[inset_idx] + ratio_right_to_whole * right.toolpath_locations[inset_idx];
            // Same contraction as the bead width above (SkeletalTrapezoidation.cpp:1768).
            let rhs = (ratio_right_to_whole * right.toolpath_locations[inset_idx] as f32) as f64;
            ret.toolpath_locations[inset_idx] = if fma {
                ratio_left_to_whole.mul_add(left.toolpath_locations[inset_idx] as f64, rhs) as Coord
            } else {
                (ratio_left_to_whole * left.toolpath_locations[inset_idx] as f64 + rhs) as Coord
            };
        }
        // SkeletalTrapezoidation.cpp:1770 return ret;
        ret
    }
}

thread_local! {
    /// R945 probe PA_VD (diagnostic only): the number of the call whose discretized edges are dumped, 0 for none.
    static PA_DISC_DUMP: std::cell::Cell<i32> = const { std::cell::Cell::new(0) };
}

// SkeletalTrapezoidation.cpp:1310-1316
// static inline Point normal(const Point& p0, coord_t len)
#[inline]
fn normal(p0: Point, len: Coord) -> Point {
    // SkeletalTrapezoidation.cpp:1312 int64_t _len = p0.cast<int64_t>().norm();
    let _len = p0.length() as i64;
    // SkeletalTrapezoidation.cpp:1313 if (_len < 1)
    if _len < 1 {
        // SkeletalTrapezoidation.cpp:1314 return Point(len, 0);
        return Point::new(len, 0);
    }
    // SkeletalTrapezoidation.cpp:1315 return (p0.cast<int64_t>() * int64_t(len) / _len).cast<coord_t>();
    Point::new(p0.x * len / _len, p0.y * len / _len)
}

// ---------------------------------------------------------------------------
// `VoronoiUtils::get_source_point_index`, which only exists for Arachne's
// `PolygonsSegmentIndex` (== C++ `Segment`). `get_source_segment`, `get_source_point`
// and `compute_segment_cell_range` are in geometry/voronoi_utils.rs.
// ---------------------------------------------------------------------------

// VoronoiUtils.cpp:78-99  VoronoiUtils::get_source_point_index: the `PolygonsPointIndex`
// of the cell's source point.
fn get_source_point_index<'a, D: VdAccess>(
    diagram: &D,
    cell: usize,
    segments: &[PolygonsSegmentIndex<'a>],
) -> PolygonsPointIndex<'a> {
    // VoronoiUtils.cpp:86-87 if (!cell.contains_point()) throw ...
    assert!(diagram.cell_contains_point(cell), "Voronoi cell doesn't contain a source point!");
    let source_index = diagram.cell_source_index(cell);
    let source_category = diagram.cell_source_category(cell);
    if source_category == SOURCE_CATEGORY_SEGMENT_START_POINT {
        // VoronoiUtils.cpp:89-92 SEGMENT_START_POINT -> the segment's own point index
        debug_assert!(source_index < segments.len());
        *segments[source_index].point_index()
    } else if source_category == SOURCE_CATEGORY_SEGMENT_END_POINT {
        // VoronoiUtils.cpp:93-96 SEGMENT_END_POINT -> the next point index
        debug_assert!(source_index < segments.len());
        segments[source_index].point_index().next()
    } else if source_category == SOURCE_CATEGORY_SINGLE_POINT {
        // VoronoiUtils.cpp:97-98
        panic!("Voronoi diagram is always constructed using segments, so cell.source_category() shouldn't be SOURCE_CATEGORY_SINGLE_POINT!");
    } else {
        // VoronoiUtils.cpp:99-100
        panic!("Function get_source_point_index() should only be called on point cells!");
    }
}

/// R543 probe (BEADPROBE=1): the input side of `BeadingStrategy::compute`.
///
/// R541/R542 established that the path builder is faithful and that our
/// per-loop bead widths are 98% flat while C++ varies them along the wall.
/// Applying R541's own lesson one level further up: measure what `compute` is
/// being ASKED for before suspecting what it returns.
#[allow(dead_code)]
pub(crate) fn beadprobe(thickness: i64, bead_count: i64, widths: &[i64]) {
    use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
    use std::sync::Mutex;
    static CALLS: AtomicUsize = AtomicUsize::new(0);
    static THICK: Mutex<Vec<i64>> = Mutex::new(Vec::new());
    static W0: Mutex<Vec<i64>> = Mutex::new(Vec::new());
    static FLATW: AtomicUsize = AtomicUsize::new(0);
    let n = CALLS.fetch_add(1, Relaxed) + 1;
    if widths.len() > 1 {
        let mn = widths.iter().min().copied().unwrap_or(0);
        let mx = widths.iter().max().copied().unwrap_or(0);
        if mn == mx {
            FLATW.fetch_add(1, Relaxed);
        }
    }
    // R686 — the QUANTISATION census, mirroring the C++ `r686_note` helper exactly:
    // bucket the input thickness into 0.05 mm bins (5000 scaled units) and collect
    // the set of distinct `bead_widths[0]` the strategy returns in each bin. A
    // coarser quantisation on our side shows up as fewer distinct values per bucket,
    // which is what would make adjacent nodes resolve to equal widths. Global
    // distinct counts (below) cannot separate that from a narrower thickness range.
    static HIST: Mutex<Option<std::collections::BTreeMap<i64, std::collections::BTreeSet<i64>>>> =
        Mutex::new(None);
    if let Some(&w0) = widths.first() {
        if let Ok(mut h) = HIST.lock() {
            h.get_or_insert_with(std::collections::BTreeMap::new)
                .entry(thickness / 5000)
                .or_default()
                .insert(w0);
        }
    }
    if let (Ok(mut t), Ok(mut w)) = (THICK.lock(), W0.lock()) {
        t.push(thickness);
        if let Some(&w0) = widths.first() {
            w.push(w0);
        }
        if n % 20_000 == 0 || n == 2_000 {
            if let Ok(h) = HIST.lock() {
                if let Some(m) = h.as_ref() {
                    let buckets = m.len();
                    let tot: usize = m.values().map(|s| s.len()).sum();
                    let head: String = m
                        .iter()
                        .take(10)
                        .map(|(k, v)| format!(" b{}={}", k, v.len()))
                        .collect();
                    eprintln!(
                        "[R686] stores={n} buckets={buckets} distinct_total={tot} per_bucket={:.2} |{head}",
                        tot as f64 / buckets.max(1) as f64
                    );
                }
            }
            let mut td: Vec<i64> = t.clone();
            td.sort_unstable();
            td.dedup();
            let mut wd: Vec<i64> = w.clone();
            wd.sort_unstable();
            wd.dedup();
            let tmin = t.iter().min().copied().unwrap_or(0);
            let tmax = t.iter().max().copied().unwrap_or(0);
            let wmin = w.iter().min().copied().unwrap_or(0);
            let wmax = w.iter().max().copied().unwrap_or(0);
            eprintln!(
                "[BEADPROBE] compute calls={n} | thickness distinct={} range={:.3}..{:.3}mm | \
                 bead_widths[0] distinct={} range={:.3}..{:.3}mm | multi-bead beadings with all-equal widths={}",
                td.len(), tmin as f64 * crate::libslic3r::scaling_factor(), tmax as f64 * crate::libslic3r::scaling_factor(),
                wd.len(), wmin as f64 * crate::libslic3r::scaling_factor(), wmax as f64 * crate::libslic3r::scaling_factor(),
                FLATW.load(Relaxed),
            );
        }
    }
}

/// R543 probe (BEADPROBE=1): the width actually stamped on each ExtrusionJunction
/// at creation, i.e. AFTER propagation/interpolation but BEFORE WallToolPaths
/// post-processing. Compare against `beadprobe` (what `compute` produced) and
/// `ARACHWIDTH` (what the perimeter generator finally sees).
#[allow(dead_code)]
// R571: the junction site is the FORK. `bead_widths[idx]` comes from a Beading
// whose input is `total_thickness`. Counting DISTINCT values of each (order-
// independent, so safe under rayon — R559) says which side is flat:
//   many thicknesses, few widths  -> compute/interpolate flattens
//   few thicknesses               -> the skeleton is flat, upstream of compute
pub(crate) static EP_EDGES: std::sync::atomic::AtomicUsize =
    std::sync::atomic::AtomicUsize::new(0);

/// R585 probe (BEADPAIR=1): the fraction of graph edges whose two endpoints carry
/// beadings that DISAGREE on `bead_widths[0]`, plus the size distribution of the
/// disagreement and a quantisation histogram of `bead_widths[0] % 100`.
///
/// R584 reduced the outer-wall change-density gap to exactly this quantity:
/// junctions-per-edge is at parity (1.022x) and every width change is one bead
/// index resolving to a different beading at an edge boundary, so
/// `changes/junction ~ P(differ) / (junctions per edge)`. A per-edge Bernoulli
/// rate is order-independent, so it is safe to compare across engines -- the
/// prefix distinct-count R584 retracted was not.
///
/// The `% 100` histogram is the side-check: coord_t is 1e-5 mm, so 100 units is
/// one micron. If our widths land on a coarser grid than C++'s, neighbouring
/// beadings collapse to equal and P(differ) falls with everything structural at
/// parity.
pub(crate) fn beadpair(
    w_to: Option<i64>,
    w_from: Option<i64>,
    t_from: Option<i64>,
    t_to: i64,
    same_obj: bool,
    dtb_to: i64,
    dtb_from: i64,
    bc_to: i64,
    bc_from: i64,
) {
    use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
    use std::sync::Mutex;
    // R687 — `distance_to_boundary` on the two endpoints. `compute` is driven by
    // dtb*2, so equal dtb forces equal beadings regardless of the strategy (which
    // R686 exonerated). All three counters are RATES over the edge count N, so the
    // print modulus cannot change the answer the way R686's distinct-set did.
    // R688 — bead-count regimes. `bead_widths[0]` is pinned for bead_count > 2, so
    // BOTH_PINNED edges CANNOT differ in it; STRADDLE edges are the only ones that
    // can. Rates over the same edge denominator N.
    static BC_EQ: AtomicUsize = AtomicUsize::new(0);
    static BC_BOTH_PINNED: AtomicUsize = AtomicUsize::new(0);
    static BC_STRADDLE: AtomicUsize = AtomicUsize::new(0);
    {
        if bc_to == bc_from {
            BC_EQ.fetch_add(1, Relaxed);
        }
        let p_to = bc_to > 2;
        let p_from = bc_from > 2;
        if p_to && p_from {
            BC_BOTH_PINNED.fetch_add(1, Relaxed);
        } else if p_to != p_from {
            BC_STRADDLE.fetch_add(1, Relaxed);
        }
    }
    static DTB_EQ: AtomicUsize = AtomicUsize::new(0);
    static DTB_D1: AtomicUsize = AtomicUsize::new(0);
    static DTB_D10: AtomicUsize = AtomicUsize::new(0);
    static DTB_DBIG: AtomicUsize = AtomicUsize::new(0);
    {
        let d = (dtb_to - dtb_from).abs();
        if d == 0 {
            DTB_EQ.fetch_add(1, Relaxed);
        } else if d < 100 {
            DTB_D1.fetch_add(1, Relaxed);
        } else if d < 1000 {
            DTB_D10.fetch_add(1, Relaxed);
        } else {
            DTB_DBIG.fetch_add(1, Relaxed);
        }
    }
    static N: AtomicUsize = AtomicUsize::new(0);
    static BOTH: AtomicUsize = AtomicUsize::new(0);
    static DIFF: AtomicUsize = AtomicUsize::new(0);
    static TDIFF: AtomicUsize = AtomicUsize::new(0);
    static D1: AtomicUsize = AtomicUsize::new(0);
    static D10: AtomicUsize = AtomicUsize::new(0);
    static D100: AtomicUsize = AtomicUsize::new(0);
    static DBIG: AtomicUsize = AtomicUsize::new(0);
    static MOD: Mutex<[usize; 100]> = Mutex::new([0; 100]);
    // SAME: the two endpoints resolve to the SAME BeadingPropagation object, so
    // their widths are identical by construction rather than by computation. If we
    // share beadings across neighbouring nodes more than C++ does, that alone
    // depresses P(differ).
    static SAME: AtomicUsize = AtomicUsize::new(0);
    let n = N.fetch_add(1, Relaxed) + 1;
    if let Some(wt) = w_to {
        if let Ok(mut m) = MOD.lock() {
            m[(wt.rem_euclid(100)) as usize] += 1;
        }
        if let Some(wf) = w_from {
            BOTH.fetch_add(1, Relaxed);
            if same_obj {
                SAME.fetch_add(1, Relaxed);
            }
            let d = (wt - wf).abs();
            if d != 0 {
                DIFF.fetch_add(1, Relaxed);
            }
            if t_from.map(|tf| tf != t_to).unwrap_or(false) {
                TDIFF.fetch_add(1, Relaxed);
            }
            // coord_t is 1e-5 mm, so 100 units == 1 micron.
            if d == 0 {
            } else if d < 100 {
                D1.fetch_add(1, Relaxed);
            } else if d < 1000 {
                D10.fetch_add(1, Relaxed);
            } else if d < 10000 {
                D100.fetch_add(1, Relaxed);
            } else {
                DBIG.fetch_add(1, Relaxed);
            }
        }
    }
    if n % 500_000 == 0 {
        let both = BOTH.load(Relaxed).max(1);
        let nz = MOD
            .lock()
            .map(|m| m.iter().filter(|&&c| c > 0).count())
            .unwrap_or(0);
        eprintln!(
            "[BEADPAIR] edges={n} both={} differ={} ({:.4}) tdiff={} ({:.4}) same_obj={} ({:.4}) | d<1um={} 1-10um={} 10-100um={} >100um={} | dtb_eq={} ({:.4}) dtb<1um={} dtb1-10um={} dtb>10um={} | bc_eq={} ({:.4}) bc_both_pinned={} ({:.4}) bc_straddle={} ({:.4}) | w0_mod100_nonzero={}/100",
            BOTH.load(Relaxed), DIFF.load(Relaxed),
            DIFF.load(Relaxed) as f64 / both as f64,
            TDIFF.load(Relaxed), TDIFF.load(Relaxed) as f64 / both as f64,
            SAME.load(Relaxed), SAME.load(Relaxed) as f64 / both as f64,
            D1.load(Relaxed), D10.load(Relaxed), D100.load(Relaxed), DBIG.load(Relaxed),
            DTB_EQ.load(Relaxed), DTB_EQ.load(Relaxed) as f64 / n as f64,
            DTB_D1.load(Relaxed), DTB_D10.load(Relaxed), DTB_DBIG.load(Relaxed),
            BC_EQ.load(Relaxed), BC_EQ.load(Relaxed) as f64 / n as f64,
            BC_BOTH_PINNED.load(Relaxed), BC_BOTH_PINNED.load(Relaxed) as f64 / n as f64,
            BC_STRADDLE.load(Relaxed), BC_STRADDLE.load(Relaxed) as f64 / n as f64, nz,
        );
    }
}

pub(crate) fn junctionprobe(w: i64, total_thickness: i64, idx: usize) {
    use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
    use std::sync::Mutex;
    static N: AtomicUsize = AtomicUsize::new(0);
    static W: Mutex<Vec<i64>> = Mutex::new(Vec::new());
    static T: Mutex<Vec<i64>> = Mutex::new(Vec::new());
    static PAIRS: Mutex<Vec<(i64, i64)>> = Mutex::new(Vec::new());
    static IDX0: AtomicUsize = AtomicUsize::new(0);
    // R584: the outer wall draws every junction from bead_widths[0], so the global
    // distinct count (mixed across all bead indices) does not speak to its spread.
    static W0: Mutex<Vec<i64>> = Mutex::new(Vec::new());
    if idx == 0 {
        IDX0.fetch_add(1, Relaxed);
        if let Ok(mut v0) = W0.lock() {
            v0.push(w);
        }
    }
    let n = N.fetch_add(1, Relaxed) + 1;
    if let (Ok(mut v), Ok(mut t), Ok(mut pr)) = (W.lock(), T.lock(), PAIRS.lock()) {
        v.push(w);
        t.push(total_thickness);
        pr.push((total_thickness, w));
        // R584: was 20_000; the dedup sorts grow with the vector, so frequent
        // checkpoints made this quadratic and stalled the C++ run past 9 minutes.
        if n % 500_000 == 0 {
            let mut d = v.clone();
            d.sort_unstable();
            d.dedup();
            let mut dt = t.clone();
            dt.sort_unstable();
            dt.dedup();
            let mut dp = pr.clone();
            dp.sort_unstable();
            dp.dedup();
            let mn = v.iter().min().copied().unwrap_or(0);
            let mx = v.iter().max().copied().unwrap_or(0);
            let tmn = t.iter().min().copied().unwrap_or(0);
            let tmx = t.iter().max().copied().unwrap_or(0);
            let d0len = W0
                .lock()
                .map(|v0| {
                    let mut d0 = v0.clone();
                    d0.sort_unstable();
                    d0.dedup();
                    d0.len()
                })
                .unwrap_or(0);
            eprintln!(
                "[JUNCPROBE] junctions={n} idx0={} | distinct_width={} distinct_thick={} distinct_pairs={} | w_range={:.3}..{:.3}mm t_range={:.3}..{:.3}mm | edges={} juncs/edge={:.4} distinct_w0={} w0_per_idx0={:.6}",
                IDX0.load(Relaxed), d.len(), dt.len(), dp.len(),
                mn as f64 * crate::libslic3r::scaling_factor(), mx as f64 * crate::libslic3r::scaling_factor(), tmn as f64 * crate::libslic3r::scaling_factor(), tmx as f64 * crate::libslic3r::scaling_factor(),
                EP_EDGES.load(Relaxed),
                n as f64 / EP_EDGES.load(Relaxed).max(1) as f64,
                d0len,
                d0len as f64 / IDX0.load(Relaxed).max(1) as f64,
            );
        }
    }
}

/// R545 probe (CJPROBE=1): width agreement across each segment `connect_junctions`
/// builds. Reports how often the two ends of a segment carry equal widths and the
/// distribution of their difference.
#[allow(dead_code)]
pub(crate) fn cjprobe(from_w: i64, to_w: i64) {
    use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
    static N: AtomicUsize = AtomicUsize::new(0);
    static EQ: AtomicUsize = AtomicUsize::new(0);
    static D1: AtomicUsize = AtomicUsize::new(0);
    static D10: AtomicUsize = AtomicUsize::new(0);
    static DBIG: AtomicUsize = AtomicUsize::new(0);
    let n = N.fetch_add(1, Relaxed) + 1;
    let d = (from_w - to_w).abs();
    if d == 0 {
        EQ.fetch_add(1, Relaxed);
    } else if d < 100 {
        D1.fetch_add(1, Relaxed);
    } else if d < 1000 {
        D10.fetch_add(1, Relaxed);
    } else {
        DBIG.fetch_add(1, Relaxed);
    }
    if n == 1 || n % 500_000 == 0 {
        eprintln!(
            "[CJPROBE] segments={n} | from.w==to.w: {} ({:.1}%) | diff<1um: {} | 1-10um: {} | >10um: {}",
            EQ.load(Relaxed),
            100.0 * EQ.load(Relaxed) as f64 / n as f64,
            D1.load(Relaxed),
            D10.load(Relaxed),
            DBIG.load(Relaxed),
        );
    }
}

/// R546 probe (PROPPROBE=1): the copy-vs-interpolate split in
/// `propagate_beadings_downward_edge` (SkeletalTrapezoidation.cpp:1687-1704).
#[allow(dead_code)]
pub(crate) fn propprobe(ratio_of_top: f64, transition_dist: i64, total_dist: i64) {
    use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
    static N: AtomicUsize = AtomicUsize::new(0);
    static COPY: AtomicUsize = AtomicUsize::new(0);
    static CLAMPED: AtomicUsize = AtomicUsize::new(0);
    static TDLT: AtomicUsize = AtomicUsize::new(0);
    let n = N.fetch_add(1, Relaxed) + 1;
    if ratio_of_top >= 1.0 {
        COPY.fetch_add(1, Relaxed);
    }
    // how often is total_dist the binding term vs the transition dist?
    if total_dist < transition_dist {
        TDLT.fetch_add(1, Relaxed);
    }
    if ratio_of_top == 0.0 {
        CLAMPED.fetch_add(1, Relaxed);
    }
    if n == 1 || n % 5_000 == 0 {
        eprintln!(
            "[PROPPROBE] calls={n} | ratio>=1.0 (pure COPY)={} ({:.1}%) | ratio==0={} | \
             total_dist<transition_dist={} | transition_dist={:.3}mm",
            COPY.load(Relaxed),
            100.0 * COPY.load(Relaxed) as f64 / n as f64,
            CLAMPED.load(Relaxed),
            TDLT.load(Relaxed),
            transition_dist as f64 * crate::libslic3r::scaling_factor(),
        );
    }
}

/// R547: skeleton size at the head of `generate_segments`, mirroring the C++
/// `[CPP-GRAPHPROBE]` counter. Tests whether our ~5x deficit in
/// `BeadingStrategy::compute` calls comes from a smaller graph or from a
/// different share of nodes carrying a bead count.
pub(crate) fn graphprobe(nodes: usize, edges: usize, upward: usize, beaded: usize) {
    use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
    static CALLS: AtomicUsize = AtomicUsize::new(0);
    static N: AtomicUsize = AtomicUsize::new(0);
    static E: AtomicUsize = AtomicUsize::new(0);
    static U: AtomicUsize = AtomicUsize::new(0);
    static B: AtomicUsize = AtomicUsize::new(0);
    let c = CALLS.fetch_add(1, Relaxed) + 1;
    let n = N.fetch_add(nodes, Relaxed) + nodes;
    let e = E.fetch_add(edges, Relaxed) + edges;
    let u = U.fetch_add(upward, Relaxed) + upward;
    let b = B.fetch_add(beaded, Relaxed) + beaded;
    if c == 1 || c % 200 == 0 {
        eprintln!(
            "[GRAPHPROBE] generate_segments calls={c} | nodes={n} | edges={e} | \
             upward_quad_mids={u} | nodes with bead_count>0={b}"
        );
    }
}

impl SkeletalTrapezoidation<'_> {
    /// R548: census of central marking and `bead_count` after each marking stage,
    /// mirroring the C++ `[CPP-CENTRALPROBE]` counter. `bead_count` is assigned to
    /// `edge.to` of every central edge (`update_bead_count`), so this separates
    /// "we mark fewer edges central" from "we mark the same edges and assign
    /// `bead_count <= 0` more often".
    // R773 — full-graph state dump for the TBARACH first-surface drill;
    // sorted so both engines' outputs diff line-by-line.
    /// R803 — true on the thread running the AWST_SX-matched WallToolPaths call.
    fn awst_on_inner() -> bool {
        crate::arachne::wall_tool_paths::AWST_ON.with(|c| c.get())
    }

    /// R944 probe (PA_L, diagnostic only): graph node/edge counts and sums after a stage, in the format of
    /// a copy of the pin's SkeletalTrapezoidation.cpp with the same sums printed after each stage.
    pub(crate) fn pa_st(&self, tag: &str) {
        let l = crate::arachne::wall_tool_paths::PA_LAYER.with(|c| c.get());
        if l < 0 {
            return;
        }
        let (mut n, mut sx, mut sy, mut sd, mut sb) = (0i64, 0i64, 0i64, 0i64, 0i64);
        for nd in self.graph.nodes.values() {
            n += 1;
            sx += nd.base.p.x;
            sy += nd.base.p.y;
            sd += nd.base.data.distance_to_boundary;
            sb += nd.base.data.bead_count;
        }
        let ne = self.graph.edges.iter().count();
        eprintln!("BOI {tag} L={l} n={n} ne={ne} sx={sx} sy={sy} sd={sd} sb={sb}");
        thread_local! { static CALLS: std::cell::Cell<i32> = const { std::cell::Cell::new(0) }; }
        if crate::probe_enabled("PA_STN") && tag == "pa_st0" {
            let c = CALLS.with(|c| { c.set(c.get() + 1); c.get() });
            if c <= 2 {
                for nd in self.graph.nodes.values() {
                    eprintln!("STN {c} {} {} {}", nd.base.p.x, nd.base.p.y, nd.base.data.distance_to_boundary);
                }
            }
        }
    }

    /// R945 probe (PA_VD with PA_L, diagnostic only): the Voronoi input points and the diagram's
    /// vertex doubles of the first two calls on the PA_L thread, in the format of a copy of the
    /// pin's SkeletalTrapezoidation.cpp printing the same after `construct_voronoi` (:423-424).
    fn pa_vd_dump(polys: &Polygons, vd: &crate::geometry::voronoi_diagram::boost_polygon::VoronoiDiagram) {
        if !crate::probe_enabled("PA_VD") || crate::arachne::wall_tool_paths::PA_LAYER.with(|c| c.get()) < 0 {
            return;
        }
        thread_local! { static VD_CALLS: std::cell::Cell<i32> = const { std::cell::Cell::new(0) }; }
        let c = VD_CALLS.with(|c| c.get());
        if c >= 2 {
            return;
        }
        let c = c + 1;
        VD_CALLS.with(|cc| cc.set(c));
        PA_DISC_DUMP.with(|cc| cc.set(c));
        for (pi, poly) in polys.iter().enumerate() {
            for q in poly.points.iter() {
                eprintln!("VIN {c} {pi} {} {}", q.x, q.y);
            }
        }
        let d = vd.diagram();
        eprintln!(
            "VDH {c} issue={:?} nv={} ne={} nc={}",
            vd.get_issue_type(),
            VdAccess::num_vertices(d),
            VdAccess::num_edges(d),
            VdAccess::num_cells(d)
        );
        for vi in 0..VdAccess::num_vertices(d) {
            let (x, y) = (VdAccess::vertex_x(d, vi), VdAccess::vertex_y(d, vi));
            let r = crate::geometry::voronoi_utils::to_point(x, y);
            eprintln!("VDV {c} {vi} {:?} {:?} {} {}", x, y, r.x, r.y);
        }
    }

    pub(crate) fn tbarach_dump(&self, stage: &str) {
        let mut lines: Vec<String> = Vec::new();
        for n in self.graph.nodes.values() {
            lines.push(format!(
                "TBARACH N {} {} {} bc={}",
                stage, n.base.p.x, n.base.p.y, n.base.data.bead_count
            ));
        }
        for e in self.graph.edges.values() {
            let (fx, fy, tx, ty) = {
                let f = &self.graph[e.base.from.unwrap()];
                let t = &self.graph[e.base.to.unwrap()];
                (f.p.x, f.p.y, t.p.x, t.p.y)
            };
            let c = if e.base.data.central_is_set() {
                if e.base.data.is_central() {
                    1
                } else {
                    0
                }
            } else {
                -1
            };
            lines.push(format!("TBARACH E {} {} {} {} {} c={}", stage, fx, fy, tx, ty, c));
        }
        lines.sort();
        for l in lines {
            eprintln!("{l}");
        }
    }

    pub(crate) fn central_census(&self, stage: &str) {
        if !crate::probe_enabled("CENTRALPROBE") {
            return;
        }
        let mut central_set = 0usize;
        let mut central = 0usize;
        for e in self.graph.edges.values() {
            if e.base.data.central_is_set() {
                central_set += 1;
                if e.base.data.is_central() {
                    central += 1;
                }
            }
        }
        let mut bc = [0usize; 6];
        for n in self.graph.nodes.values() {
            let c = n.base.data.bead_count;
            let slot = if c < 0 {
                0
            } else if c > 3 {
                5
            } else {
                (c + 1) as usize
            };
            bc[slot] += 1;
        }
        centralprobe(
            stage,
            self.graph.edges.len(),
            central_set,
            central,
            self.graph.nodes.len(),
            &bc,
        );
    }
}

fn centralprobe(
    stage: &str,
    edges: usize,
    central_set: usize,
    central: usize,
    nodes: usize,
    bc: &[usize; 6],
) {
    use std::collections::BTreeMap;
    use std::sync::Mutex;
    #[derive(Default, Clone, Copy)]
    struct Acc {
        edges: usize,
        central_set: usize,
        central: usize,
        nodes: usize,
        bc: [usize; 6],
    }
    static ACC: Mutex<Option<BTreeMap<String, Acc>>> = Mutex::new(None);
    static ROUNDS: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
    let Ok(mut g) = ACC.lock() else { return };
    let m = g.get_or_insert_with(BTreeMap::new);
    let e = m.entry(stage.to_string()).or_default();
    e.edges += edges;
    e.central_set += central_set;
    e.central += central;
    e.nodes += nodes;
    for i in 0..6 {
        e.bc[i] += bc[i];
    }
    if stage.starts_with('4')
        && ROUNDS.fetch_add(1, std::sync::atomic::Ordering::Relaxed) % 4_000 == 3_999
    {
        eprintln!("[CENTRALPROBE] ---- cumulative ----");
        for (k, a) in m.iter() {
            eprintln!(
                "  {k:<28} edges={:9} central={:9} ({:5.1}%) set={:9} | nodes={:9} \
                 bc[-1]={:8} bc[0]={:8} bc[1]={:8} bc[2]={:8} bc[3]={:8} bc[4+]={:8}",
                a.edges,
                a.central,
                100.0 * a.central as f64 / a.edges.max(1) as f64,
                a.central_set,
                a.nodes,
                a.bc[0],
                a.bc[1],
                a.bc[2],
                a.bc[3],
                a.bc[4],
                a.bc[5],
            );
        }
    }
}

/// R548: which branch of `update_is_central` decides each edge, and the two
/// constants the last two branches turn on. Mirrors `[CPP-ISCPROBE]`.
fn iscprobe(branch: usize, central: bool, oefl: Coord, cap: f64) {
    use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
    if !crate::probe_enabled("ISCPROBE") {
        return;
    }
    static N: AtomicUsize = AtomicUsize::new(0);
    static TAKEN: [AtomicUsize; 4] = [
        AtomicUsize::new(0),
        AtomicUsize::new(0),
        AtomicUsize::new(0),
        AtomicUsize::new(0),
    ];
    static YES: [AtomicUsize; 4] = [
        AtomicUsize::new(0),
        AtomicUsize::new(0),
        AtomicUsize::new(0),
        AtomicUsize::new(0),
    ];
    let n = N.fetch_add(1, Relaxed) + 1;
    TAKEN[branch].fetch_add(1, Relaxed);
    if central {
        YES[branch].fetch_add(1, Relaxed);
    }
    if n == 1 || n % 2_000_000 == 0 {
        eprintln!(
            "[ISCPROBE] edges={n} | twin-copy={}(central {}) extra_vd={} short={} \
             geom={}(central {}) | outer_edge_filter_length={:.4}mm cap={:.6}",
            TAKEN[0].load(Relaxed),
            YES[0].load(Relaxed),
            TAKEN[1].load(Relaxed),
            TAKEN[2].load(Relaxed),
            TAKEN[3].load(Relaxed),
            YES[3].load(Relaxed),
            oefl as f64 * crate::libslic3r::scaling_factor(),
            cap,
        );
    }
}

/// R549: self-checking version of R548's removed GEOMPROBE. R548's histogram and
/// its direct comparison disagreed on inputs where that is arithmetically
/// impossible (`dR/dD < cap/2` implies `dR < dD*cap`), so this counts the
/// violation itself and dumps the offending values rather than reporting either
/// number on trust.
fn geomprobe(d_r: Coord, d_d: Coord, cap: f64) {
    use std::sync::Mutex;
    if !crate::probe_enabled("ISCPROBE") {
        return;
    }
    struct G {
        n: usize,
        half: usize,     // ratio < cap/2
        direct: usize,   // d_r < d_d * cap
        violations: usize,
        samples: Vec<(i64, i64, f64, bool)>,
    }
    static ACC: Mutex<Option<G>> = Mutex::new(None);
    let Ok(mut guard) = ACC.lock() else { return };
    let g = guard.get_or_insert(G {
        n: 0,
        half: 0,
        direct: 0,
        violations: 0,
        samples: Vec::new(),
    });
    g.n += 1;
    let ratio = if d_d > 0 { d_r as f64 / d_d as f64 } else { f64::INFINITY };
    let in_half = ratio < cap / 2.0;
    let direct = (d_r as f64) < (d_d as f64) * cap;
    if in_half {
        g.half += 1;
    }
    if direct {
        g.direct += 1;
    }
    // The invariant: in_half implies direct. Any violation is a probe or type bug.
    if in_half && !direct {
        g.violations += 1;
        if g.samples.len() < 5 {
            g.samples.push((d_r as i64, d_d as i64, ratio, direct));
        }
    }
    if g.n == 1 || g.n % 500_000 == 0 {
        eprintln!(
            "[GEOMPROBE2] n={} ratio<cap/2={} direct(dR<dD*cap)={} VIOLATIONS={} cap={:.9}",
            g.n, g.half, g.direct, g.violations, cap
        );
        for (r, d, ratio, direct) in g.samples.iter() {
            eprintln!("   violation sample: d_r={r} d_d={d} ratio={ratio:.6} direct={direct}");
        }
    }
}

impl SkeletalTrapezoidation<'_> {
    /// R551: transition census after each stage of `generate_transitioning_ribs`,
    /// mirroring the C++ `[CPP-TRANSPROBE]` counter. This is the direct analogue
    /// of the failing G-code metric: how often the bead width changes along a wall.
    pub(crate) fn transition_census(&self, stage: &str) {
        if !crate::probe_enabled("TRANSPROBE") {
            return;
        }
        let mut edges_with = 0usize;
        let mut items = 0usize;
        for e in self.graph.edges.values() {
            if e.base.data.has_transitions(true) {
                edges_with += 1;
                if let Some(t) = e.base.data.get_transitions() {
                    items += t.read().len();
                }
            }
        }
        transprobe(stage, edges_with, items);
    }
}

fn transprobe(stage: &str, edges_with: usize, items: usize) {
    use std::collections::BTreeMap;
    use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
    use std::sync::Mutex;
    #[derive(Default, Clone, Copy)]
    struct Acc {
        calls: usize,
        edges_with: usize,
        items: usize,
    }
    static ACC: Mutex<Option<BTreeMap<String, Acc>>> = Mutex::new(None);
    static ROUNDS: AtomicUsize = AtomicUsize::new(0);
    let Ok(mut g) = ACC.lock() else { return };
    let m = g.get_or_insert_with(BTreeMap::new);
    let a = m.entry(stage.to_string()).or_default();
    a.calls += 1;
    a.edges_with += edges_with;
    a.items += items;
    if stage.starts_with('3') && ROUNDS.fetch_add(1, Relaxed) % 4_000 == 3_999 {
        eprintln!("[TRANSPROBE] ---- cumulative ----");
        for (k, v) in m.iter() {
            eprintln!(
                "  {k:<34} calls={:7} edges_with_transitions={:9} items={:9}",
                v.calls, v.edges_with, v.items
            );
        }
    }
}

/// R551: how often `get_or_create_beading` reuses a NEIGHBOUR's beading object
/// instead of computing a fresh one. A high reuse rate means adjacent nodes
/// SHARE a beading -> uniform width along the wall. Mirrors `[CPP-GNBPROBE]`.
fn gnbprobe(had_beading: bool, bead_count_minus_one: bool, nearest_hit: bool) {
    use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
    if !crate::probe_enabled("GNBPROBE") {
        return;
    }
    static N: AtomicUsize = AtomicUsize::new(0);
    static ALREADY: AtomicUsize = AtomicUsize::new(0);
    static BC_M1: AtomicUsize = AtomicUsize::new(0);
    static HITS: AtomicUsize = AtomicUsize::new(0);
    let n = N.fetch_add(1, Relaxed) + 1;
    if had_beading {
        ALREADY.fetch_add(1, Relaxed);
    }
    if bead_count_minus_one {
        BC_M1.fetch_add(1, Relaxed);
    }
    if nearest_hit {
        HITS.fetch_add(1, Relaxed);
    }
    if n == 1 || n % 200_000 == 0 {
        eprintln!(
            "[GNBPROBE] calls={n} | already_had_beading={} | bead_count==-1={} | \
             getNearestBeading HIT={}",
            ALREADY.load(Relaxed),
            BC_M1.load(Relaxed),
            HITS.load(Relaxed),
        );
    }
}

/// R586 probe (PROPCLASS=1): how a node's beading comes to exist.
///
/// R585 proved a node's beading is NOT a pure function of its thickness -- it is
/// propagated -- and that C++ injects ~2x the width variation per unit of
/// thickness variation. There are exactly four creation sites:
///
///   0 fresh       `get_or_create_beading` -> `beading_strategy.compute()`
///   1 copy_new    `propagate_beadings_downward_edge`, `from` had no beading
///   2 copy_ratio  same, `ratio_of_top >= 1.0`: straight copy of the top beading
///   3 interp      same, else: `interpolate4`
///
/// A COPY is bit-identical to its source and so cannot produce a width change
/// between neighbours; only fresh and interp can. The mix is the whole question.
/// Mirrors `propclass_tick` in scripts/inject-arachne-probes.py.
pub(crate) fn propclass_tick(cls: usize) {
    use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
    static PC: [AtomicUsize; 4] = [
        AtomicUsize::new(0),
        AtomicUsize::new(0),
        AtomicUsize::new(0),
        AtomicUsize::new(0),
    ];
    if !crate::probe_enabled("PROPCLASS") {
        return;
    }
    // Increment the class counter, then take the checkpoint off a SINGLE atomic.
    // Summing four separate loads is racy under rayon and skips the exact
    // multiple, which is why the first attempt printed nothing at all.
    static TOTAL: AtomicUsize = AtomicUsize::new(0);
    PC[cls].fetch_add(1, Relaxed);
    let n = TOTAL.fetch_add(1, Relaxed) + 1;
    if n == 1 || n % 100_000 == 0 {
        let f = PC[0].load(Relaxed);
        let c1 = PC[1].load(Relaxed);
        let c2 = PC[2].load(Relaxed);
        let ip = PC[3].load(Relaxed);
        let tot = n as f64;
        let (z, sm, bg) = interp_delta_counts();
        eprintln!(
            "[PROPCLASS] total={n} fresh={f} ({:.4}) copy_new={c1} ({:.4}) copy_ratio={c2} ({:.4}) interp={ip} ({:.4}) | copies={:.4} | interp_zero={z} interp_small={sm} interp_big={bg}",
            f as f64 / tot, c1 as f64 / tot, c2 as f64 / tot, ip as f64 / tot,
            (c1 + c2) as f64 / tot,
        );
    }
}

use std::sync::atomic::AtomicUsize as PcAtomic;
static PC_INTERP_ZERO: PcAtomic = PcAtomic::new(0);
static PC_INTERP_SMALL: PcAtomic = PcAtomic::new(0);
static PC_INTERP_BIG: PcAtomic = PcAtomic::new(0);

fn interp_delta_counts() -> (usize, usize, usize) {
    use std::sync::atomic::Ordering::Relaxed;
    (
        PC_INTERP_ZERO.load(Relaxed),
        PC_INTERP_SMALL.load(Relaxed),
        PC_INTERP_BIG.load(Relaxed),
    )
}

/// R586: did `interpolate4` actually move `bead_widths[0]`? coord_t is 1e-5 mm, so
/// 100 units is one micron. An interpolation that returns the incoming width is
/// indistinguishable from a copy as far as neighbour disagreement is concerned.
pub(crate) fn propclass_interp_delta(d: i64) {
    use std::sync::atomic::Ordering::Relaxed;
    if d == 0 {
        PC_INTERP_ZERO.fetch_add(1, Relaxed);
    } else if d < 100 {
        PC_INTERP_SMALL.fetch_add(1, Relaxed);
    } else {
        PC_INTERP_BIG.fetch_add(1, Relaxed);
    }
}

/// R587 probe (UPPROBE=1): why does C++ reach the has-beading branch 2.25x more
/// often than we do (R586: 14.25% vs 6.33%)? Two candidates, both per-item rates.
///
/// `upprobe_tick` classifies every `propagate_beadings_upward` iteration by the
/// FIRST guard that skips it, in source order, so it says how many nodes the
/// upward pass actually SEEDS. `dnprobe_tick` classifies every downward-dispatcher
/// iteration into central-skip / equidistant-twin / normal, so it says whether the
/// two engines walk the same set of edges.
///
/// Both take the checkpoint off a single atomic (R586: summing several atomic
/// loads is racy under rayon and silently skips the `% N` boundary).
pub(crate) fn upprobe_tick(s1: bool, s2: bool, s3: bool) {
    use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
    static TOTAL: AtomicUsize = AtomicUsize::new(0);
    static SKIP_BC: AtomicUsize = AtomicUsize::new(0);
    static SKIP_NOFROM: AtomicUsize = AtomicUsize::new(0);
    static SKIP_TOHAS: AtomicUsize = AtomicUsize::new(0);
    static SEED: AtomicUsize = AtomicUsize::new(0);
    let n = TOTAL.fetch_add(1, Relaxed) + 1;
    if s1 {
        SKIP_BC.fetch_add(1, Relaxed);
    } else if s2 {
        SKIP_NOFROM.fetch_add(1, Relaxed);
    } else if s3 {
        SKIP_TOHAS.fetch_add(1, Relaxed);
    } else {
        SEED.fetch_add(1, Relaxed);
    }
    if n == 1 || n % 100_000 == 0 {
        let d = n as f64;
        eprintln!(
            "[UPPROBE] up_total={n} skip_beadcount={} ({:.4}) skip_no_from={} ({:.4}) skip_to_has={} ({:.4}) SEEDED={} ({:.4})",
            SKIP_BC.load(Relaxed), SKIP_BC.load(Relaxed) as f64 / d,
            SKIP_NOFROM.load(Relaxed), SKIP_NOFROM.load(Relaxed) as f64 / d,
            SKIP_TOHAS.load(Relaxed), SKIP_TOHAS.load(Relaxed) as f64 / d,
            SEED.load(Relaxed), SEED.load(Relaxed) as f64 / d,
        );
    }
}

/// R691 — `TIEDENS`: how many ADJACENT pairs of the sorted `upward_quad_mids`
/// the comparator calls EQUIVALENT (neither less(a,b) nor less(b,a)).
///
/// Bounds how much the equivalence handling can matter. Before R691 the
/// comparator reported `Greater` for these pairs instead of `Equal`, making it
/// inconsistent — so this rate is the share of adjacencies whose relative order
/// was previously unspecified rather than determined by the C++ ordering.
pub(crate) fn tiedens_tick(len: u64, ties: u64) {
    use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
    static CALLS: AtomicUsize = AtomicUsize::new(0);
    static PAIRS: AtomicUsize = AtomicUsize::new(0);
    static TIES: AtomicUsize = AtomicUsize::new(0);
    let n = CALLS.fetch_add(1, Relaxed) + 1;
    PAIRS.fetch_add(len.saturating_sub(1) as usize, Relaxed);
    TIES.fetch_add(ties as usize, Relaxed);
    if n == 1 || n % 2_000 == 0 {
        let p = PAIRS.load(Relaxed).max(1) as f64;
        eprintln!(
            "[TIEDENS] calls={n} adj_pairs={} tied={} ({:.4})",
            PAIRS.load(Relaxed),
            TIES.load(Relaxed),
            TIES.load(Relaxed) as f64 / p,
        );
    }
}

pub(crate) fn dnprobe_tick(central: bool, equi: bool) {
    use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
    static TOTAL: AtomicUsize = AtomicUsize::new(0);
    static CENTRAL: AtomicUsize = AtomicUsize::new(0);
    static TWIN: AtomicUsize = AtomicUsize::new(0);
    static NORMAL: AtomicUsize = AtomicUsize::new(0);
    let n = TOTAL.fetch_add(1, Relaxed) + 1;
    if central {
        CENTRAL.fetch_add(1, Relaxed);
    } else if equi {
        TWIN.fetch_add(1, Relaxed);
    } else {
        NORMAL.fetch_add(1, Relaxed);
    }
    if n == 1 || n % 100_000 == 0 {
        let d = n as f64;
        eprintln!(
            "[DNPROBE] dn_total={n} central_skip={} ({:.4}) twin={} ({:.4}) normal={} ({:.4})",
            CENTRAL.load(Relaxed), CENTRAL.load(Relaxed) as f64 / d,
            TWIN.load(Relaxed), TWIN.load(Relaxed) as f64 / d,
            NORMAL.load(Relaxed), NORMAL.load(Relaxed) as f64 / d,
        );
    }
}

/// R588 probe (CENSUS=1): the two quantities R587 left open, measured directly on
/// the graph at the moment `propagate_beadings_upward` runs.
///
/// R587 showed the upward pass seeds half as many nodes as C++'s, with the entire
/// deficit in the `to->bead_count >= 0` guard, and that our dispatcher sees more
/// central edges (60.10% vs 56.67%). Those were per-ITERATION rates; these are
/// per-NODE and per-EDGE rates over the whole graph, which is the population the
/// guard actually tests. Summed across generate() calls, so order-independent.
/// Mirrors `census_tick` in scripts/inject-arachne-probes.py.
pub(crate) fn census_tick(
    nodes: usize,
    bc: usize,
    hasb: usize,
    edges: usize,
    central: usize,
) {
    use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
    static CALLS: AtomicUsize = AtomicUsize::new(0);
    static NODES: AtomicUsize = AtomicUsize::new(0);
    static BC: AtomicUsize = AtomicUsize::new(0);
    static HASB: AtomicUsize = AtomicUsize::new(0);
    static EDGES: AtomicUsize = AtomicUsize::new(0);
    static CENTRAL: AtomicUsize = AtomicUsize::new(0);
    NODES.fetch_add(nodes, Relaxed);
    BC.fetch_add(bc, Relaxed);
    HASB.fetch_add(hasb, Relaxed);
    EDGES.fetch_add(edges, Relaxed);
    CENTRAL.fetch_add(central, Relaxed);
    let n = CALLS.fetch_add(1, Relaxed) + 1;
    if n == 1 || n % 2000 == 0 {
        let nn = NODES.load(Relaxed).max(1) as f64;
        let ne = EDGES.load(Relaxed).max(1) as f64;
        eprintln!(
            "[CENSUS] calls={n} nodes={} bead_count>=0={} ({:.4}) hasBeading={} ({:.4}) | edges={} central={} ({:.4})",
            NODES.load(Relaxed), BC.load(Relaxed), BC.load(Relaxed) as f64 / nn,
            HASB.load(Relaxed), HASB.load(Relaxed) as f64 / nn,
            EDGES.load(Relaxed), CENTRAL.load(Relaxed), CENTRAL.load(Relaxed) as f64 / ne,
        );
    }
}

/// R589 probe (GBUILD=1): where does the 1.25x skeletal-graph density come from?
///
/// R588 found C++ builds 1.254x the nodes and 1.256x the edges per `generate()`
/// call while every per-item rate inside the graph matches -- there is simply more
/// graph. This brackets the build: the Voronoi INPUT (one segment per polygon
/// point), the raw Voronoi OUTPUT before any filtering, and how many points
/// `discretize` emits per Voronoi edge. Input already 1.25x => upstream outline
/// discretisation. Input matched but output 1.25x => Voronoi construction.
/// Both matched => the discretise/filter chain.
/// Mirrors `gbuild_tick`/`gbuild_disc` in scripts/inject-arachne-probes.py.
pub(crate) fn gbuild_disc(n: usize) {
    use std::sync::atomic::Ordering::Relaxed;
    GB_DISC_CALLS.fetch_add(1, Relaxed);
    GB_DISC_PTS.fetch_add(n, Relaxed);
}

static GB_DISC_CALLS: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
static GB_DISC_PTS: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

pub(crate) fn gbuild_tick(polys: usize, segs: usize, vv: usize, ve: usize, vc: usize) {
    use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
    static CALLS: AtomicUsize = AtomicUsize::new(0);
    static POLYS: AtomicUsize = AtomicUsize::new(0);
    static SEGS: AtomicUsize = AtomicUsize::new(0);
    static VV: AtomicUsize = AtomicUsize::new(0);
    static VE: AtomicUsize = AtomicUsize::new(0);
    static VC: AtomicUsize = AtomicUsize::new(0);
    POLYS.fetch_add(polys, Relaxed);
    SEGS.fetch_add(segs, Relaxed);
    VV.fetch_add(vv, Relaxed);
    VE.fetch_add(ve, Relaxed);
    VC.fetch_add(vc, Relaxed);
    let n = CALLS.fetch_add(1, Relaxed) + 1;
    if n == 1 || n % 2000 == 0 {
        let d = n as f64;
        let dc = GB_DISC_CALLS.load(Relaxed);
        eprintln!(
            "[GBUILD] calls={n} polys/call={:.3} segs/call={:.3} | vd_verts/call={:.3} vd_edges/call={:.3} vd_cells/call={:.3} | disc_calls={dc} disc_pts/call={:.3} pts_per_disc={:.4}",
            POLYS.load(Relaxed) as f64 / d,
            SEGS.load(Relaxed) as f64 / d,
            VV.load(Relaxed) as f64 / d,
            VE.load(Relaxed) as f64 / d,
            VC.load(Relaxed) as f64 / d,
            GB_DISC_PTS.load(Relaxed) as f64 / d,
            GB_DISC_PTS.load(Relaxed) as f64 / dc.max(1) as f64,
        );
    }
}

/// R590 probe (CONV=1): does the 1.25x graph-density gap come from CREATING fewer
/// half-edges or from REMOVING more?
///
/// R589 localised the gap to the Voronoi->half-edge conversion (graph edges per
/// Voronoi edge: 0.9333 for us against 1.0878 for C++). Creation happens in
/// `transfer_edge` (from discretized points) plus `make_rib` (two EXTRA_VD edges
/// per call); removal happens in `collapse_small_edges`. Edge counts at three
/// points -- after the cell loop, after `separate_pointy_quad_end_nodes`, after
/// `collapse_small_edges` -- separate the two. Also counts cells seen vs skipped
/// for want of an incident edge. Mirrors `conv_cell`/`conv_stage` in the injector.
pub(crate) fn conv_cell(skipped: bool) {
    use std::sync::atomic::Ordering::Relaxed;
    CV_CELLS.fetch_add(1, Relaxed);
    if skipped {
        CV_CELLS_SKIPPED.fetch_add(1, Relaxed);
    }
}

static CV_CELLS: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
static CV_CELLS_SKIPPED: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

pub(crate) fn conv_stage(stage: usize, edges: usize, nodes: usize) {
    use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
    static CALLS: AtomicUsize = AtomicUsize::new(0);
    static E0: AtomicUsize = AtomicUsize::new(0);
    static E1: AtomicUsize = AtomicUsize::new(0);
    static E2: AtomicUsize = AtomicUsize::new(0);
    static N0: AtomicUsize = AtomicUsize::new(0);
    static N2: AtomicUsize = AtomicUsize::new(0);
    match stage {
        0 => {
            E0.fetch_add(edges, Relaxed);
            N0.fetch_add(nodes, Relaxed);
        }
        1 => {
            E1.fetch_add(edges, Relaxed);
        }
        _ => {
            E2.fetch_add(edges, Relaxed);
            N2.fetch_add(nodes, Relaxed);
            let n = CALLS.fetch_add(1, Relaxed) + 1;
            if n == 1 || n % 2000 == 0 {
                let d = n as f64;
                eprintln!(
                    "[CONV] calls={n} cells/call={:.3} skipped/call={:.3} | e_after_cells/call={:.3} e_after_separate/call={:.3} e_after_collapse/call={:.3} | n_after_cells/call={:.3} n_after_collapse/call={:.3} | collapse_keep={:.4}",
                    CV_CELLS.load(Relaxed) as f64 / d,
                    CV_CELLS_SKIPPED.load(Relaxed) as f64 / d,
                    E0.load(Relaxed) as f64 / d,
                    E1.load(Relaxed) as f64 / d,
                    E2.load(Relaxed) as f64 / d,
                    N0.load(Relaxed) as f64 / d,
                    N2.load(Relaxed) as f64 / d,
                    E2.load(Relaxed) as f64 / E1.load(Relaxed).max(1) as f64,
                );
            }
        }
    }
}
