//! CGAL/AABB_tree.h, AABB_traits.h, AABB_tree/internal/AABB_node.h, AABB_traversal_traits.h,
//! Filtered_kernel/internal/Static_filters/Do_intersect_3.h: the tree of the faces of a
//! `Surface_mesh` and its `closest_point`. Moved here in R1037 from libslic3r's `texture_to_color/cgal_utils.rs` (written there from the CGAL
//! 6.1.1 source; re-checking against 5.4 is open), which re-exports it; verified there by
//! `tests/texture_to_color_cgal_utils_native_parity.rs` and the TextureToColor tests.

use crate::kernel::function_objects::*;
use crate::libcxx_nth_element::libcxx_nth_element;
use crate::surface_mesh::*;

/// `CGAL::Bbox_3`: xmin, ymin, zmin, xmax, ymax, zmax
pub type Bbox_3 = [f64; 6];

/// A child of a node of the tree: another node or a face (CGAL/AABB_tree/internal/AABB_node.h
/// keeps both behind one pointer and tells them apart by the number of faces below the node)
#[derive(Debug, Clone, Copy)]
pub enum AABB_child {
    Node(usize),
    Primitive(SM_Face_index),
}

/// CGAL/AABB_tree/internal/AABB_node.h, `class AABB_node`
#[derive(Debug, Clone, Copy)]
pub struct AABB_node {
    m_bbox: Bbox_3,
    m_p_left_child: AABB_child,
    m_p_right_child: AABB_child,
}

/// `CGAL::AABB_tree<AABB_traits<Kernel, AABB_face_graph_triangle_primitive<Surface_mesh>>>` over the
/// faces of a mesh, as far as `closest_point` goes (ColorUtils.cpp:80-82, 308-309): CGAL/AABB_tree.h,
/// CGAL/AABB_traits_3.h, CGAL/AABB_tree/internal/AABB_node.h and AABB_traversal_traits.h.
///
/// A primitive is a face; its triangle and its reference point are read from the mesh whenever
/// they are needed (`AABB_face_graph_triangle_primitive` does not cache them), so the mesh is an
/// argument of every member that reads it. The boxes of the nodes are those of the mesh at the
/// first query, when CGAL builds the tree, and are not updated when vertices move afterwards:
/// `smooth_region_geom_boundary` moves vertices between queries and gets what this gives.
///
/// FIDELITY-NOTE: the first candidate of a query (`best_hint`) is the nearest of the faces'
/// reference points as they were at `accelerate_distance_queries`. CGAL finds it with a k-d tree
/// (`Orthogonal_k_neighbor_search`), the crate has no port of that: here all the points are
/// compared, and of several at the same computed distance the first in the order of the faces is
/// taken, where CGAL takes the one its k-d tree meets first. The candidate only starts the search
/// (it is replaced by the projection on any face that is not farther), so the point returned is
/// the same unless a box is within rounding of the sphere through the candidate.
#[derive(Debug, Clone)]
pub struct Tree {
    /// `m_primitives`, put in the order of the tree by `build`
    m_primitives: Vec<SM_Face_index>,
    /// `m_nodes`; the root is the first
    m_nodes: Vec<AABB_node>,
    m_need_build: bool,
    /// the points of the search tree
    m_search_points: Vec<Point_3>,
    m_search_tree_constructed: bool,
}

/// CGAL/AABB_tree.h 681-686, `AABB_tree(const AABBTraits& traits = AABBTraits())`: the empty
/// tree (`m_need_build` is false, AABB_tree.h 672)
impl Default for Tree {
    fn default() -> Self {
        Tree { m_primitives: Vec::new(), m_nodes: Vec::new(), m_need_build: false, m_search_points: Vec::new(), m_search_tree_constructed: false }
    }
}

impl Tree {
    /// `Tree(mesh.faces().begin(), mesh.faces().end(), mesh)`: the faces are inserted, nothing is built
    pub fn new(mesh: &Surface_mesh) -> Self {
        Tree { m_primitives: mesh.faces().collect(), m_nodes: Vec::new(), m_need_build: true, m_search_points: Vec::new(), m_search_tree_constructed: false }
    }

    /// CGAL/AABB_tree.h 729-746, `AABB_tree::insert(first, beyond, mesh)`: the faces are appended
    /// to the primitives and the tree has to be built again. (The search tree of the distance
    /// queries is cleared there too: `clear_search_tree`.)
    pub fn insert(&mut self, faces: impl Iterator<Item = SM_Face_index>) {
        let before = self.m_primitives.len();
        self.m_primitives.extend(faces);
        if self.m_primitives.len() != before {
            // if (m_use_default_search_tree && first != beyond) clear_search_tree();
            self.m_search_points.clear();
            self.m_search_tree_constructed = false;
        }
        self.m_need_build = true;
    }

    /// `AABB_tree::empty()`
    pub fn empty(&self) -> bool {
        self.m_primitives.is_empty()
    }

    /// CGAL/AABB_tree.h, `AABB_tree::traversal(query, traits)` for the segment from `source` to
    /// `target` with the traversal traits of Surface_mesh_segmentation
    /// (internal/AABB_traversal_traits.h, `Listing_intersection_traits_ray_or_segment_triangle`):
    /// a node is entered when `AABB_traits_SDF::Do_intersect(segment, node.bbox())` says so
    /// (`do_intersect_bbox_segment_aux` in doubles), `go_further()` is always true, and
    /// `intersection` is the traits' `intersection(query, primitive)`, called for every face
    /// reached, in the order of the traversal. The tree is built at the first query.
    pub fn traversal_segment_sdf(&mut self, mesh: &Surface_mesh, source: &Point_3, target: &Point_3, intersection: &mut dyn FnMut(SM_Face_index)) {
        match self.m_primitives.len() {
            0 => {}
            1 => intersection(self.m_primitives[0]),
            n => {
                // root_node() builds the tree when it is needed
                if self.m_need_build {
                    self.build(mesh);
                }
                self.segment_sdf_traversal(0, source, target, intersection, n);
            }
        }
    }

    /// CGAL/AABB_tree/internal/AABB_node.h, `AABB_node::traversal(query, traits, nb_primitives)`
    /// with those traits
    fn segment_sdf_traversal(&self, node: usize, source: &Point_3, target: &Point_3, intersection: &mut dyn FnMut(SM_Face_index), nb_primitives: usize) {
        use crate::intersections_3::bbox_3_segment_3_do_intersect::do_intersect_bbox_segment_aux;
        let (left, right) = (self.m_nodes[node].m_p_left_child, self.m_nodes[node].m_p_right_child);
        let data = |c: AABB_child| -> SM_Face_index {
            match c {
                AABB_child::Primitive(f) => f,
                AABB_child::Node(_) => unreachable!("a face is expected here"),
            }
        };
        let child = |c: AABB_child| -> usize {
            match c {
                AABB_child::Node(n) => n,
                AABB_child::Primitive(_) => unreachable!("a node is expected here"),
            }
        };
        let do_intersect = |n: usize| -> bool { do_intersect_bbox_segment_aux(source, target, &self.m_nodes[n].m_bbox, true, true) };
        // Recursive traversal
        match nb_primitives {
            2 => {
                intersection(data(left));
                intersection(data(right));
            }
            3 => {
                intersection(data(left));
                if do_intersect(child(right)) {
                    self.segment_sdf_traversal(child(right), source, target, intersection, 2);
                }
            }
            _ => {
                if do_intersect(child(left)) {
                    self.segment_sdf_traversal(child(left), source, target, intersection, nb_primitives / 2);
                    if do_intersect(child(right)) {
                        self.segment_sdf_traversal(child(right), source, target, intersection, nb_primitives - nb_primitives / 2);
                    }
                } else if do_intersect(child(right)) {
                    self.segment_sdf_traversal(child(right), source, target, intersection, nb_primitives - nb_primitives / 2);
                }
            }
        }
    }

    /// CGAL/AABB_tree.h 205-212, `AABB_tree::bbox()`: the box of the whole tree, the root's when
    /// there is more than one primitive (`root_node()` builds the tree when it is needed), else
    /// the one primitive's. The tree must not be empty (`CGAL_precondition(!empty())`).
    pub fn bbox(&mut self, mesh: &Surface_mesh) -> Bbox_3 {
        assert!(!self.empty());
        if self.m_primitives.len() > 1 {
            if self.m_need_build {
                self.build(mesh);
            }
            self.m_nodes[0].m_bbox
        } else {
            self.compute_bbox(mesh, 0, self.m_primitives.len())
        }
    }

    /// `One_point_from_face_descriptor_map` (CGAL/boost/graph/property_maps.h): the reference
    /// point of a face
    fn reference_point(mesh: &Surface_mesh, f: SM_Face_index) -> Point_3 {
        mesh.point(mesh.target(mesh.halfedge_f(f)))
    }

    /// `Triangle_from_face_descriptor_map` (CGAL/boost/graph/property_maps.h): the triangle of a face
    fn datum(mesh: &Surface_mesh, f: SM_Face_index) -> [Point_3; 3] {
        let h = mesh.halfedge_f(f);
        [mesh.point(mesh.target(h)), mesh.point(mesh.target(mesh.next(h))), mesh.point(mesh.source(h))]
    }

    /// `AABB_tree::accelerate_distance_queries()` (`build_kd_tree`): the reference points of the
    /// faces are collected for the hints
    pub fn accelerate_distance_queries(&mut self, mesh: &Surface_mesh) -> bool {
        if self.m_primitives.is_empty() {
            return true;
        }
        self.m_search_points = self.m_primitives.iter().map(|&f| Self::reference_point(mesh, f)).collect();
        self.m_search_tree_constructed = true;
        true
    }

    /// `AABB_traits::Compute_bbox` over `[first, beyond)`: the box of the triangles of the faces
    fn compute_bbox(&self, mesh: &Surface_mesh, first: usize, beyond: usize) -> Bbox_3 {
        let mut bbox: Bbox_3 = [f64::INFINITY, f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
        for &f in self.m_primitives[first..beyond].iter() {
            for p in Self::datum(mesh, f).iter() {
                for i in 0..3 {
                    // (std::min)(xmin(), b.xmin()), (std::max)(xmax(), b.xmax())
                    if p[i] < bbox[i] {
                        bbox[i] = p[i];
                    }
                    if bbox[i + 3] < p[i] {
                        bbox[i + 3] = p[i];
                    }
                }
            }
        }
        bbox
    }

    /// `AABB_traits::longest_axis`
    fn longest_axis(bbox: &Bbox_3) -> usize {
        let dx = bbox[3] - bbox[0];
        let dy = bbox[4] - bbox[1];
        let dz = bbox[5] - bbox[2];

        if dx >= dy {
            if dx >= dz {
                0
            } else {
                // dz>dx and dx>=dy
                2
            }
        } else {
            // dy>dx
            if dy >= dz {
                1
            } else {
                // dz>dy and dy>dx
                2
            }
        }
    }

    /// `AABB_tree::expand(node, first, beyond, range, compute_bbox, split_primitives)`
    fn expand(&mut self, mesh: &Surface_mesh, node: usize, first: usize, beyond: usize, range: usize) {
        let bbox = self.compute_bbox(mesh, first, beyond);
        self.m_nodes[node].m_bbox = bbox;

        // sort primitives along longest axis aabb: AABB_traits::Split_primitives
        let middle = first + (beyond - first) / 2;
        let axis = Self::longest_axis(&bbox);
        let mut less = |p1: &SM_Face_index, p2: &SM_Face_index| -> bool { Self::reference_point(mesh, *p1)[axis] < Self::reference_point(mesh, *p2)[axis] };
        libcxx_nth_element(&mut self.m_primitives, first, middle, beyond, &mut less);

        match range {
            2 => {
                self.m_nodes[node].m_p_left_child = AABB_child::Primitive(self.m_primitives[first]);
                self.m_nodes[node].m_p_right_child = AABB_child::Primitive(self.m_primitives[first + 1]);
            }
            3 => {
                let right = self.new_node();
                self.m_nodes[node].m_p_left_child = AABB_child::Primitive(self.m_primitives[first]);
                self.m_nodes[node].m_p_right_child = AABB_child::Node(right);
                self.expand(mesh, right, first + 1, beyond, 2);
            }
            _ => {
                let new_range = range / 2;
                let left = self.new_node();
                let right = self.new_node();
                self.m_nodes[node].m_p_left_child = AABB_child::Node(left);
                self.m_nodes[node].m_p_right_child = AABB_child::Node(right);
                self.expand(mesh, left, first, first + new_range, new_range);
                self.expand(mesh, right, first + new_range, beyond, range - new_range);
            }
        }
    }

    /// `AABB_tree::new_node()`
    fn new_node(&mut self) -> usize {
        self.m_nodes.push(AABB_node {
            m_bbox: [0.0; 6],
            m_p_left_child: AABB_child::Primitive(SM_Face_index::null()),
            m_p_right_child: AABB_child::Primitive(SM_Face_index::null()),
        });
        self.m_nodes.len() - 1
    }

    /// `AABB_tree::build()`
    pub fn build(&mut self, mesh: &Surface_mesh) {
        self.m_nodes.clear();

        if self.m_primitives.len() > 1 {
            // constructs the tree
            let root = self.new_node();
            let n = self.m_primitives.len();
            self.expand(mesh, root, 0, n, n);
        }
        self.m_need_build = false;
    }

    /// `AABB_tree::best_hint(query)`: see the FIDELITY-NOTE of the type
    fn best_hint(&mut self, mesh: &Surface_mesh, query: &Point_3) -> Point_3 {
        if !self.m_search_tree_constructed {
            self.accelerate_distance_queries(mesh);
        }
        // Euclidean_distance::interruptible_transformed_distance: `distance += diff*diff` per coordinate
        let dist = |p: &Point_3| -> f64 {
            let mut distance = 0.0f64;
            for i in 0..3 {
                let diff = query[i] - p[i];
                distance = diff.mul_add(diff, distance);
            }
            distance
        };
        let mut best = self.m_search_points[0];
        let mut best_dist = dist(&best);
        for p in self.m_search_points.iter().skip(1) {
            let d = dist(p);
            if d < best_dist {
                best_dist = d;
                best = *p;
            }
        }
        best
    }

    /// `Projection_traits::intersection(query, primitive)` with `AABB_traits::Closest_point`:
    /// the projection of the query on the face replaces the closest point unless it is farther
    fn projection_intersection(mesh: &Surface_mesh, query: &Point_3, primitive: SM_Face_index, m_closest_point: &mut Point_3) {
        let closest_point = construct_projected_point_3(&Self::datum(mesh, primitive), query);
        let new_closest_point =
            if compare_distance_3(query, &closest_point, m_closest_point) == std::cmp::Ordering::Greater { *m_closest_point } else { closest_point };
        if new_closest_point != *m_closest_point {
            *m_closest_point = new_closest_point;
        }
    }

    /// `Projection_traits::do_intersect(query, node)`: `AABB_traits::Compare_distance(query,
    /// node.bbox(), m_closest_point) == SMALLER`, which is whether the sphere around the query
    /// through the closest point meets the box
    fn projection_do_intersect(&self, query: &Point_3, node: usize, m_closest_point: &Point_3) -> bool {
        do_intersect_sphere_bbox(query, squared_distance(query, m_closest_point), &self.m_nodes[node].m_bbox, true)
    }

    /// `AABB_node::traversal(query, traits, nb_primitives)` with `Projection_traits`
    fn traversal(&self, mesh: &Surface_mesh, node: usize, query: &Point_3, m_closest_point: &mut Point_3, nb_primitives: usize) {
        let left = self.m_nodes[node].m_p_left_child;
        let right = self.m_nodes[node].m_p_right_child;
        let data = |c: AABB_child| -> SM_Face_index {
            match c {
                AABB_child::Primitive(f) => f,
                AABB_child::Node(_) => unreachable!("a face is expected here"),
            }
        };
        let child = |c: AABB_child| -> usize {
            match c {
                AABB_child::Node(n) => n,
                AABB_child::Primitive(_) => unreachable!("a node is expected here"),
            }
        };
        // Recursive traversal
        match nb_primitives {
            2 => {
                Self::projection_intersection(mesh, query, data(left), m_closest_point);
                // traits.go_further() is true
                Self::projection_intersection(mesh, query, data(right), m_closest_point);
            }
            3 => {
                Self::projection_intersection(mesh, query, data(left), m_closest_point);
                if self.projection_do_intersect(query, child(right), m_closest_point) {
                    self.traversal(mesh, child(right), query, m_closest_point, 2);
                }
            }
            _ => {
                if self.projection_do_intersect(query, child(left), m_closest_point) {
                    self.traversal(mesh, child(left), query, m_closest_point, nb_primitives / 2);
                    if self.projection_do_intersect(query, child(right), m_closest_point) {
                        self.traversal(mesh, child(right), query, m_closest_point, nb_primitives - nb_primitives / 2);
                    }
                } else if self.projection_do_intersect(query, child(right), m_closest_point) {
                    self.traversal(mesh, child(right), query, m_closest_point, nb_primitives - nb_primitives / 2);
                }
            }
        }
    }

    /// `Listing_primitive_traits` / `Do_intersect_traits`'s sibling of AABB_traversal_traits.h used by
    /// `number_of_intersected_primitives`: `AABB_traits::Do_intersect(query, node.bbox())` of a ray
    fn counting_do_intersect(&self, source: &Point_3, second_point: &Point_3, node: usize) -> bool {
        do_intersect_ray_3_bbox_3(source, second_point, &self.m_nodes[node].m_bbox)
    }

    /// The same traits' `intersection(query, primitive)`: `if (do_intersect(query, datum)) ++count`
    fn counting_intersection(mesh: &Surface_mesh, source: &Point_3, second_point: &Point_3, primitive: SM_Face_index, count: &mut usize) {
        if do_intersect_triangle_3_ray_3(&Self::datum(mesh, primitive), source, second_point) {
            *count += 1;
        }
    }

    /// CGAL/AABB_tree/internal/AABB_node.h, `AABB_node::traversal(query, traits, nb_primitives)`
    /// with the counting traits (`go_further()` is true)
    fn counting_traversal(&self, mesh: &Surface_mesh, node: usize, source: &Point_3, second_point: &Point_3, count: &mut usize, nb_primitives: usize) {
        let left = self.m_nodes[node].m_p_left_child;
        let right = self.m_nodes[node].m_p_right_child;
        let data = |c: AABB_child| -> SM_Face_index {
            match c {
                AABB_child::Primitive(f) => f,
                AABB_child::Node(_) => unreachable!("a face is expected here"),
            }
        };
        let child = |c: AABB_child| -> usize {
            match c {
                AABB_child::Node(n) => n,
                AABB_child::Primitive(_) => unreachable!("a node is expected here"),
            }
        };
        // Recursive traversal
        match nb_primitives {
            2 => {
                Self::counting_intersection(mesh, source, second_point, data(left), count);
                Self::counting_intersection(mesh, source, second_point, data(right), count);
            }
            3 => {
                Self::counting_intersection(mesh, source, second_point, data(left), count);
                if self.counting_do_intersect(source, second_point, child(right)) {
                    self.counting_traversal(mesh, child(right), source, second_point, count, 2);
                }
            }
            _ => {
                if self.counting_do_intersect(source, second_point, child(left)) {
                    self.counting_traversal(mesh, child(left), source, second_point, count, nb_primitives / 2);
                    if self.counting_do_intersect(source, second_point, child(right)) {
                        self.counting_traversal(mesh, child(right), source, second_point, count, nb_primitives - nb_primitives / 2);
                    }
                } else if self.counting_do_intersect(source, second_point, child(right)) {
                    self.counting_traversal(mesh, child(right), source, second_point, count, nb_primitives - nb_primitives / 2);
                }
            }
        }
    }

    /// CGAL/AABB_tree.h, `AABB_tree::number_of_intersected_primitives(query)` for a `Ray_3` from
    /// `source` through `second_point` (CutSurface.cpp 2900-2901): the number of faces the ray
    /// meets. The tree is built at the first query.
    pub fn number_of_intersected_primitives(&mut self, mesh: &Surface_mesh, source: &Point_3, second_point: &Point_3) -> usize {
        let mut count = 0usize;
        match self.m_primitives.len() {
            0 => {}
            1 => Self::counting_intersection(mesh, source, second_point, self.m_primitives[0], &mut count),
            n => {
                // root_node() builds the tree when it is needed
                if self.m_need_build {
                    self.build(mesh);
                }
                self.counting_traversal(mesh, 0, source, second_point, &mut count, n);
            }
        }
        count
    }

    /// `AABB_tree::closest_point(query)`: the point of the mesh's faces nearest to `query`. The
    /// tree must not be empty. The tree is built at the first query.
    pub fn closest_point(&mut self, mesh: &Surface_mesh, query: &Point_3) -> Point_3 {
        let hint = self.best_hint(mesh, query);
        // closest_point(query, hint): Projection_traits projection_traits(hint, ...); traversal(query, projection_traits)
        let mut m_closest_point = hint;
        match self.m_primitives.len() {
            0 => {}
            1 => Self::projection_intersection(mesh, query, self.m_primitives[0], &mut m_closest_point),
            n => {
                // root_node() builds the tree when it is needed
                if self.m_need_build {
                    self.build(mesh);
                }
                self.traversal(mesh, 0, query, &mut m_closest_point, n);
            }
        }
        m_closest_point
    }
}

/// `Do_intersect_3(Sphere_3(center, ssr), Bbox_3, overestimate)` of the kernel's static filters
/// (CGAL/Filtered_kernel/internal/Static_filters/Do_intersect_3.h): whether the sphere of squared
/// radius `ssr` meets the box. With `overestimate` the answer is true whenever the doubles cannot
/// tell; without it, and for a radius outside the range of the filter, the exact predicate
/// answers (CGAL/Intersections_3/internal/Bbox_3_Sphere_3_do_intersect.h: the squared distance of
/// the center to the box is at most `ssr`).
pub fn do_intersect_sphere_bbox(c: &Point_3, ssr: f64, b: &Bbox_3, overestimate: bool) -> bool {
    let (scx, scy, scz) = (c[0], c[1], c[2]);
    let (bxmin, bymin, bzmin, bxmax, bymax, bzmax) = (b[0], b[1], b[2], b[3], b[4], b[5]);

    if ssr < 1.11261183279326254436e-293 || ssr > 2.80889552322236673473e+306 {
        return do_intersect_sphere_bbox_exact(c, ssr, b);
    }
    let mut distance = 0.0f64;
    let mut max1 = 0.0f64;
    let mut double_tmp_result = 0.0f64;
    let mut eps = 0.0f64;
    // one coordinate: `Some(answer)` when the filter stops there
    let mut step = |sc: f64, bmin: f64, bmax: f64, first: bool| -> Option<bool> {
        let d;
        if sc < bmin {
            d = bmin - sc;
        } else if sc > bmax {
            d = sc - bmax;
        } else {
            return None;
        }
        if first {
            max1 = d;
            distance = d * d;
        } else {
            if max1 < d {
                max1 = d;
            }
            let sq = d * d;
            distance += sq;
        }
        double_tmp_result = distance - ssr;

        if max1 < 3.33558365626356687717e-147 || max1 > 1.67597599124282407923e+153 {
            if overestimate {
                return Some(true);
            } else {
                return Some(do_intersect_sphere_bbox_exact(c, ssr, b));
            }
        }

        let m = max1 * max1;
        eps = 1.99986535548615598560e-15 * (if ssr < m { m } else { ssr });

        if double_tmp_result > eps {
            return Some(false);
        }
        None
    };
    if let Some(r) = step(scx, bxmin, bxmax, true) {
        return r;
    }
    if let Some(r) = step(scy, bymin, bymax, false) {
        return r;
    }
    if let Some(r) = step(scz, bzmin, bzmax, false) {
        return r;
    }

    // double_tmp_result and eps were growing all the time
    // no need to test for > eps as done earlier in at least one case
    if double_tmp_result < -eps {
        true
    } else {
        if overestimate {
            return true;
        }
        do_intersect_sphere_bbox_exact(c, ssr, b)
    }
}

/// CGAL/Intersections_3/internal/Bbox_3_Sphere_3_do_intersect.h, `do_intersect_sphere_box_3`,
/// evaluated exactly: `distance <= sphere.squared_radius()`, `distance` the sum of the squares
/// of what the center is outside the box by in each coordinate
pub fn do_intersect_sphere_bbox_exact(c: &Point_3, ssr: f64, b: &Bbox_3) -> bool {
    let mut terms: Vec<f64> = Vec::with_capacity(19);
    for i in 0..3 {
        let (s, t) = if c[i] < b[i] {
            two_sum(b[i], -c[i])
        } else if c[i] > b[i + 3] {
            two_sum(c[i], -b[i + 3])
        } else {
            continue;
        };
        for (x, y) in [(s, s), (2.0 * s, t), (t, t)] {
            let (p, e) = two_product(x, y);
            terms.push(p);
            terms.push(e);
        }
    }
    terms.push(-ssr);
    sign_of_sum(&terms) != std::cmp::Ordering::Greater
}

/// `Do_intersect_3(Ray_3(source, second_point), Bbox_3)` of the kernel (Epick: a filtered
/// predicate, so the answer is the exact one): whether the closed box holds a point
/// `source + t (second_point - source)` with `t >= 0`. CGAL evaluates
/// Intersections_3/internal/Bbox_3_Ray_3_do_intersect.h in doubles behind a semi-static filter and
/// in exact numbers where that is not certain; here the slabs' parameter interval is computed in
/// rationals straight away (any exact evaluation gives the same answer).
pub fn do_intersect_ray_3_bbox_3(source: &Point_3, second_point: &Point_3, b: &Bbox_3) -> bool {
    use crate::gmpq::Gmpq;
    use crate::r#enum::Sign;

    let zero = Gmpq::from_i32(0);
    // the ray's parameters inside every slab so far: [tmin, tmax], tmax unbounded while `None`
    let mut tmin = Gmpq::from_i32(0);
    let mut tmax: Option<Gmpq> = None;
    for i in 0..3 {
        let p = Gmpq::from_f64(source[i]);
        let d = Gmpq::from_f64(second_point[i]).sub(&p);
        let lo = Gmpq::from_f64(b[i]).sub(&p);
        let hi = Gmpq::from_f64(b[i + 3]).sub(&p);
        match Gmpq::compare(&d, &zero) {
            Sign::ZERO => {
                // parallel to the slab: the source has to lie in it
                if Gmpq::compare(&lo, &zero) == Sign::POSITIVE || Gmpq::compare(&hi, &zero) == Sign::NEGATIVE {
                    return false;
                }
            }
            sign => {
                let (near, far) = if sign == Sign::POSITIVE { (lo.div(&d), hi.div(&d)) } else { (hi.div(&d), lo.div(&d)) };
                if Gmpq::compare(&near, &tmin) == Sign::POSITIVE {
                    tmin = near;
                }
                let closer = match &tmax {
                    None => true,
                    Some(t) => Gmpq::compare(&far, t) == Sign::NEGATIVE,
                };
                if closer {
                    tmax = Some(far);
                }
            }
        }
        if let Some(t) = &tmax {
            if Gmpq::compare(&tmin, t) == Sign::POSITIVE {
                return false;
            }
        }
    }
    true
}
