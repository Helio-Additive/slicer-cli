//! `boost::geometry::index::rtree<Value, bgi::rstar<16, 4>>` as the pin's boost (1.90, the headers the
//! slicer_cli build compiles) builds and queries it, for Arrange.cpp's spatial indexes
//! (`using SpatIndex = bgi::rtree<std::pair<Box, unsigned>, bgi::rstar<16, 4>>`, Arrange.cpp 76-77) over
//! libnest2d's `_Box<Slic3r::Point>`, whose coordinate is `coord_t` = `int32_t` in this build (libslic3r.h 39).
//!
//! What is ported (insertion one value at a time and the spatial query, the operations Arrange.cpp runs):
//! - `rtree::insert` / `raw_insert` (rtree.hpp) with the R*-tree insert visitor
//!   (`visitors::insert<Element, MembersHolder, insert_reinsert_tag>`, rstar/insert.hpp 553-679): the
//!   `level_insert` specialisations (rstar/insert.hpp 235-545), forced reinsertion
//!   (`remove_elements_to_reinsert`, rstar/insert.hpp 51-180, with libc++'s `std::partial_sort`) and
//!   `recursive_reinsert` (rstar/insert.hpp 634-667);
//! - the base insert visitor's traversal and split (visitors/insert.hpp 228-493), the default split
//!   (visitors/insert.hpp 139-222);
//! - `choose_next_node<choose_by_overlap_diff_tag>` (rstar/choose_next_node.hpp 38-263);
//! - `redistribute_elements<rstar_tag>` (rstar/redistribute_elements.hpp 39-508), with libc++'s `std::sort`
//!   and `std::nth_element`;
//! - `spatial_query` with an `intersects(Box)` predicate (visitors/spatial_query.hpp), `bounds()`, `clear()`.
//!
//! Arithmetic follows the headers on `int32_t` coordinates: box contents and margins are `double`
//! (`select_most_precise<int, double>`, algorithms/content.hpp, margin.hpp), the content of a box is
//! `double(max0 - min0) * (max1 - min1)`, the margin `double(max0 - min0) + max1 - min1`, a box's centroid
//! is `(min + max) / 2` in `int` (algorithms/centroid.hpp 110-128), and the comparable distance of two
//! points is `d1 * d1 + (d0 * d0 + 0)` in double, which clang contracts (`-ffp-contract=on`) into
//! `fma(d1, d1, d0 * d0)` (strategies/cartesian/distance_pythagoras.hpp, `compute_pythagoras`).

use crate::clipper::libcxx_sort;
use crate::texture_to_color::cgal_utils::libcxx_nth_element;

/// `coord_t` of this build (libslic3r.h 39: `using coord_t = int32_t;`).
pub type Coord = i32;

/// `geometry::model::box` of a 2D `int32_t` point: `min_corner`, `max_corner`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct RBox {
    pub min: [Coord; 2],
    pub max: [Coord; 2],
}

impl RBox {
    pub fn new(min: [Coord; 2], max: [Coord; 2]) -> Self {
        RBox { min, max }
    }

    /// `geometry::assign_inverse`: the box an empty element range gives (`elements_box` of nothing).
    pub fn inverse() -> Self {
        RBox { min: [Coord::MAX, Coord::MAX], max: [Coord::MIN, Coord::MIN] }
    }

    /// `geometry::get<Corner, Axis>(box)`: corner 0 is `min_corner`, 1 `max_corner`.
    #[inline]
    fn get(&self, corner: usize, axis: usize) -> Coord {
        if corner == MIN_CORNER {
            self.min[axis]
        } else {
            self.max[axis]
        }
    }
}

const MIN_CORNER: usize = 0;
const MAX_CORNER: usize = 1;

/// `index::detail::disjoint_box_box` (geometry's `disjoint::box_box`): disjoint when on some axis
/// `max1 < min2` or `min1 > max2`; touching boxes are not disjoint.
#[inline]
fn disjoint_box_box(b1: &RBox, b2: &RBox) -> bool {
    for d in 0..2 {
        if b1.max[d] < b2.min[d] {
            return true;
        }
        if b1.min[d] > b2.max[d] {
            return true;
        }
    }
    false
}

/// `index::detail::content(box)` (algorithms/content.hpp `content_box`): `double(max0 - min0) * (max1 - min1)`.
#[inline]
fn content(b: &RBox) -> f64 {
    (b.max[0].wrapping_sub(b.min[0]) as f64) * (b.max[1].wrapping_sub(b.min[1]) as f64)
}

/// `index::detail::comparable_margin(box)` (algorithms/margin.hpp `simple_margin_for_each_dimension`):
/// `(double(max0 - min0) + max1) - min1`.
#[inline]
fn comparable_margin(b: &RBox) -> f64 {
    ((b.max[0].wrapping_sub(b.min[0]) as f64) + b.max[1] as f64) - b.min[1] as f64
}

/// `index::detail::intersection_content(box1, box2)` (algorithms/intersection_content.hpp): the content of
/// the intersection box (`intersection_box_box`), 0 when the boxes are disjoint.
#[inline]
fn intersection_content(b1: &RBox, b2: &RBox) -> f64 {
    if !disjoint_box_box(b1, b2) {
        let mut bi = RBox::default();
        for d in 0..2 {
            // intersection_box_box: `if (max1 < min2 || max2 < min1) return false;` (not reached: not disjoint)
            if b1.max[d] < b2.min[d] || b2.max[d] < b1.min[d] {
                return 0.0;
            }
            bi.min[d] = if b1.min[d] < b2.min[d] { b2.min[d] } else { b1.min[d] };
            bi.max[d] = if b1.max[d] > b2.max[d] { b2.max[d] } else { b1.max[d] };
        }
        return content(&bi);
    }
    0.0
}

/// `index::detail::expand(box, box)`: grow `b` to contain `other`.
#[inline]
fn expand(b: &mut RBox, other: &RBox) {
    for d in 0..2 {
        if other.min[d] < b.min[d] {
            b.min[d] = other.min[d];
        }
        if other.max[d] > b.max[d] {
            b.max[d] = other.max[d];
        }
    }
}

/// `geometry::centroid(box)` (algorithms/centroid.hpp 110-128 `centroid_indexed`): `(c1 + c2) / 2` in `int`.
#[inline]
fn centroid(b: &RBox) -> [Coord; 2] {
    [b.min[0].wrapping_add(b.max[0]) / 2, b.min[1].wrapping_add(b.max[1]) / 2]
}

/// `geometry::comparable_distance(p1, p2)` of two `int` points: `compute_pythagoras<2, double>`,
/// `d1 * d1 + (d0 * d0 + 0)`, the outer product and sum contracted into one fma.
#[inline]
fn comparable_distance(p1: &[Coord; 2], p2: &[Coord; 2]) -> f64 {
    let d0 = p1[0] as f64 - p2[0] as f64;
    let d1 = p1[1] as f64 - p2[1] as f64;
    d1.mul_add(d1, d0.mul_add(d0, 0.0))
}

/// What an element of a node holds: a value (leaf) or a child node (internal node, `node_pointer`).
#[derive(Clone, Copy, Debug)]
enum Slot<T: Copy> {
    Value(T),
    Child(usize),
}

type Elem<T> = (RBox, Slot<T>);

/// `rtree::elements_box` / `values_box` (node/node_elements.hpp): the box of the elements' boxes.
fn elements_box<T: Copy>(elems: &[Elem<T>]) -> RBox {
    match elems.split_first() {
        None => RBox::inverse(),
        Some((first, rest)) => {
            let mut result = first.0;
            for e in rest {
                expand(&mut result, &e.0);
            }
            result
        }
    }
}

#[derive(Clone, Debug)]
struct Node<T: Copy> {
    leaf: bool,
    elems: Vec<Elem<T>>,
}

/// `bgi::rtree<std::pair<Box, T>, bgi::rstar<16, 4>>` (the `node_variant_static_tag` nodes are arrays in
/// insertion order; here nodes live in an arena and are never freed before `clear`).
#[derive(Clone, Debug)]
pub struct RStarTree<T: Copy> {
    nodes: Vec<Node<T>>,
    root: Option<usize>,
    leafs_level: usize,
    max_elements: usize,
    min_elements: usize,
    reinserted_elements: usize,
    overlap_cost_threshold: usize,
    count: usize,
}

impl<T: Copy> Default for RStarTree<T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T: Copy> RStarTree<T> {
    /// `bgi::rstar<16, 4>`: MaxElements 16, MinElements 4, ReinsertedElements
    /// `default_rstar_reinserted_elements_s<16>` = (16 * 3) / 10 = 4, OverlapCostThreshold 32
    /// (parameters.hpp).
    pub fn new() -> Self {
        RStarTree {
            nodes: Vec::new(),
            root: None,
            leafs_level: 0,
            max_elements: 16,
            min_elements: 4,
            reinserted_elements: (16 * 3) / 10,
            overlap_cost_threshold: 32,
            count: 0,
        }
    }

    /// `rtree::size()`.
    pub fn size(&self) -> usize {
        self.count
    }

    /// `rtree::empty()`.
    pub fn empty(&self) -> bool {
        self.count == 0
    }

    /// `rtree::clear()`: no root, leafs level 0.
    pub fn clear(&mut self) {
        self.nodes.clear();
        self.root = None;
        self.leafs_level = 0;
        self.count = 0;
    }

    /// `rtree::bounds()`: the box of the root's elements (`children_box`), the inverse box of an empty tree.
    pub fn bounds(&self) -> RBox {
        match self.root {
            Some(r) => elements_box(&self.nodes[r].elems),
            None => RBox::inverse(),
        }
    }

    fn new_node(&mut self, leaf: bool, elems: Vec<Elem<T>>) -> usize {
        self.nodes.push(Node { leaf, elems });
        self.nodes.len() - 1
    }

    /// `rtree::insert(value)` (rtree.hpp `insert` / `raw_create` / `raw_insert`) with the R*-tree insert
    /// visitor (rstar/insert.hpp 553-631).
    pub fn insert(&mut self, b: RBox, value: T) {
        if self.root.is_none() {
            // raw_create: a leaf root at level 0
            let r = self.new_node(true, Vec::new());
            self.root = Some(r);
            self.leafs_level = 0;
        }
        let element: Elem<T> = (b, Slot::Value(value));
        // rstar/insert.hpp 587-597 (internal root) / 614-622 (leaf root): reinserted elements > 0
        let mut lins = LevelInsert::new(self, 0, element, 0);
        let root = self.root.expect("root");
        lins.apply(self, root);
        if !lins.result_elements.is_empty() {
            let (elements, level) = (std::mem::take(&mut lins.result_elements), lins.result_relative_level);
            self.recursive_reinsert(elements, level);
        }
        self.count += 1;
    }

    /// rstar/insert.hpp 634-667 `recursive_reinsert`: reinsert children starting from the minimum distance.
    fn recursive_reinsert(&mut self, elements: Vec<Elem<T>>, relative_level: usize) {
        for e in elements.iter().rev() {
            let mut lins = LevelInsert::new(self, 1, *e, relative_level);
            let root = self.root.expect("root");
            lins.apply(self, root);
            debug_assert_eq!(relative_level + 1, lins.result_relative_level, "unexpected level");
            // non-root relative level
            if lins.result_relative_level < self.leafs_level && !lins.result_elements.is_empty() {
                let (els, level) = (std::mem::take(&mut lins.result_elements), lins.result_relative_level);
                self.recursive_reinsert(els, level);
            }
        }
    }

    /// `rtree::query(bgi::intersects(box), out)` (visitors/spatial_query.hpp `spatial_query::apply`): the
    /// values whose box intersects `q`, in the order the tree's nodes hold them.
    pub fn query_intersects(&self, q: &RBox) -> Vec<(RBox, T)> {
        let mut out = Vec::new();
        if let Some(r) = self.root {
            self.spatial_query(r, self.leafs_level, q, &mut out);
        }
        out
    }

    fn spatial_query(&self, n: usize, reverse_level: usize, q: &RBox, out: &mut Vec<(RBox, T)>) {
        if reverse_level > 0 {
            for e in &self.nodes[n].elems {
                if !disjoint_box_box(&e.0, q) {
                    if let Slot::Child(c) = e.1 {
                        self.spatial_query(c, reverse_level - 1, q, out);
                    }
                }
            }
        } else {
            for e in &self.nodes[n].elems {
                if !disjoint_box_box(&e.0, q) {
                    if let Slot::Value(v) = e.1 {
                        out.push((e.0, v));
                    }
                }
            }
        }
    }

    /// rstar/choose_next_node.hpp 54-77 `choose_next_node<choose_by_overlap_diff_tag>::apply`.
    fn choose_next_node(&self, n: usize, indexable: &RBox, node_relative_level: usize) -> usize {
        let children = &self.nodes[n].elems;
        if node_relative_level <= 1 {
            // children are leafs
            self.choose_by_minimum_overlap_cost(children, indexable, self.overlap_cost_threshold)
        } else {
            // children are internal nodes
            choose_by_minimum_content_cost(children, indexable)
        }
    }

    /// rstar/choose_next_node.hpp 94-155 `choose_by_minimum_overlap_cost`.
    fn choose_by_minimum_overlap_cost(&self, children: &[Elem<T>], indexable: &RBox, overlap_cost_threshold: usize) -> usize {
        let children_count = children.len();
        let mut min_content_diff = f64::MAX;
        let mut min_content = f64::MAX;
        let mut chosen_index = 0usize;
        // (content_diff, content, i): `child_contents`
        let mut children_contents: Vec<(f64, f64, usize)> = vec![(0.0, 0.0, 0); children_count];
        for i in 0..children_count {
            let ch_i = &children[i];
            let mut box_exp = ch_i.0;
            expand(&mut box_exp, indexable);
            let c = content(&box_exp);
            let content_diff = c - content(&ch_i.0);
            children_contents[i] = (content_diff, c, i);
            if content_diff < min_content_diff || (content_diff == min_content_diff && c < min_content) {
                min_content_diff = content_diff;
                min_content = c;
                chosen_index = i;
            }
        }
        if min_content_diff < -f64::EPSILON || f64::EPSILON < min_content_diff {
            let mut first_n_children_count = children_count;
            if 0 < overlap_cost_threshold && overlap_cost_threshold < children.len() {
                first_n_children_count = overlap_cost_threshold;
                // rearrange by content_diff in order to calculate nearly minimum overlap cost
                let len = children_contents.len();
                libcxx_nth_element(&mut children_contents, 0, first_n_children_count, len, &mut |p1: &(f64, f64, usize), p2: &(f64, f64, usize)| {
                    p1.0 < p2.0 || (p1.0 == p2.0 && p1.1 < p2.1)
                });
            }
            chosen_index = choose_by_minimum_overlap_cost_first_n(children, indexable, first_n_children_count, children_count, &children_contents);
        }
        chosen_index
    }

    /// rstar/insert.hpp 51-180 `remove_elements_to_reinsert::apply`: sort the node's elements by the
    /// comparable distance of their centroids to the centroid of the node's box in its parent, move the
    /// `reinserted` farthest (the first after `std::partial_sort` by descending distance) out, keep the rest
    /// in the order the partial sort left them.
    fn remove_elements_to_reinsert(&mut self, n: usize, parent: usize, current_child_index: usize) -> Vec<Elem<T>> {
        let elements_count = self.max_elements + 1;
        let reinserted_elements_count = self.reinserted_elements.min(elements_count - self.min_elements);
        debug_assert_eq!(self.nodes[n].elems.len(), elements_count, "unexpected elements number");
        let node_center = centroid(&self.nodes[parent].elems[current_child_index].0);
        let mut sorted_elements: Vec<(f64, Elem<T>)> =
            self.nodes[n].elems.iter().map(|e| (comparable_distance(&node_center, &centroid(&e.0)), *e)).collect();
        libcxx_partial_sort(&mut sorted_elements, reinserted_elements_count, &mut |d1: &(f64, Elem<T>), d2: &(f64, Elem<T>)| d1.0 > d2.0);
        let result: Vec<Elem<T>> = sorted_elements[..reinserted_elements_count].iter().map(|p| p.1).collect();
        self.nodes[n].elems = sorted_elements[reinserted_elements_count..].iter().map(|p| p.1).collect();
        result
    }

    /// visitors/insert.hpp 398-475 `insert::split` with the default split (139-222) and
    /// `redistribute_elements<rstar_tag>` (rstar/redistribute_elements.hpp 405-508).
    fn split(&mut self, n: usize, parent: Option<(usize, usize)>) {
        let (box1, box2, elems2) = self.redistribute_elements(n);
        let leaf = self.nodes[n].leaf;
        let n2 = self.new_node(leaf, elems2);
        match parent {
            Some((p, ci)) => {
                // node is not the root - just add the new node
                self.nodes[p].elems[ci].0 = box1;
                self.nodes[p].elems.push((box2, Slot::Child(n2)));
            }
            None => {
                // node is the root - add level
                let old_root = self.root.expect("root");
                debug_assert_eq!(old_root, n, "node should be the root");
                let new_root = self.new_node(false, vec![(box1, Slot::Child(old_root)), (box2, Slot::Child(n2))]);
                self.root = Some(new_root);
                self.leafs_level += 1;
            }
        }
    }

    /// rstar/redistribute_elements.hpp 422-507: choose the split axis (smallest sum of margins), corner and
    /// index (smallest overlap, then content), `nth_element` the original order at the index, and split.
    fn redistribute_elements(&mut self, n: usize) -> (RBox, RBox, Vec<Elem<T>>) {
        let mut elements_copy: Vec<Elem<T>> = self.nodes[n].elems.clone();
        // redistribute_elements.hpp 445-450 initialise split_axis 0, split_corner 0, split_index MinElements and
        // the three smallest values to the maximum; choose_split_axis_and_index<Box, 2> (275-358) first runs
        // <Box, 1>, which sets them all from axis 0, then tries axis 1.
        let mut split_axis = 0usize;
        let (mut split_corner, mut split_index, mut smallest_sum_of_margins, mut smallest_overlap, mut smallest_content) =
            self.choose_split_axis_and_index_for_axis(&elements_copy, 0);
        {
            let (corner, index, sum_of_margins, overlap_val, content_val) = self.choose_split_axis_and_index_for_axis(&elements_copy, 1);
            if sum_of_margins < smallest_sum_of_margins {
                split_axis = 1;
                split_corner = corner;
                split_index = index;
                smallest_sum_of_margins = sum_of_margins;
                smallest_overlap = overlap_val;
                smallest_content = content_val;
            }
        }
        let _ = (smallest_sum_of_margins, smallest_overlap, smallest_content);
        debug_assert!(self.min_elements <= split_index && split_index <= self.max_elements - self.min_elements + 1);
        // rstar::nth_element<Corner, 2>::apply: element_axis_corner_less at the chosen corner and axis
        let len = elements_copy.len();
        let (corner, axis) = (split_corner, split_axis);
        libcxx_nth_element(&mut elements_copy, 0, split_index, len, &mut |e1: &Elem<T>, e2: &Elem<T>| e1.0.get(corner, axis) < e2.0.get(corner, axis));
        let elems2: Vec<Elem<T>> = elements_copy[split_index..].to_vec();
        self.nodes[n].elems = elements_copy[..split_index].to_vec();
        let box1 = elements_box(&self.nodes[n].elems);
        let box2 = elements_box(&elems2);
        (box1, box2, elems2)
    }

    /// rstar/redistribute_elements.hpp 195-248 `choose_split_axis_and_index_for_axis` (box indexables):
    /// returns (corner, index, sum of margins of both corners, overlap, content).
    fn choose_split_axis_and_index_for_axis(&self, elements: &[Elem<T>], axis: usize) -> (usize, usize, f64, f64, f64) {
        let (index1, som1, ovl1, con1) = self.choose_split_axis_and_index_for_corner(elements, MIN_CORNER, axis);
        let (index2, som2, ovl2, con2) = self.choose_split_axis_and_index_for_corner(elements, MAX_CORNER, axis);
        let sum_of_margins = som1 + som2;
        if ovl1 < ovl2 || (ovl1 == ovl2 && con1 <= con2) {
            (MIN_CORNER, index1, sum_of_margins, ovl1, con1)
        } else {
            (MAX_CORNER, index2, sum_of_margins, ovl2, con2)
        }
    }

    /// rstar/redistribute_elements.hpp 109-187 `choose_split_axis_and_index_for_corner`: `std::sort` a copy
    /// by the corner's coordinate on the axis, then for every distribution from MinElements to
    /// MaxElements - MinElements + 1 sum the margins and keep the smallest overlap (then content, `<=`).
    fn choose_split_axis_and_index_for_corner(&self, elements: &[Elem<T>], corner: usize, axis: usize) -> (usize, f64, f64, f64) {
        debug_assert_eq!(elements.len(), self.max_elements + 1, "wrong number of elements");
        let mut elements_copy: Vec<Elem<T>> = elements.to_vec();
        let index_first = self.min_elements;
        let index_last = self.max_elements - self.min_elements + 2;
        libcxx_sort(&mut elements_copy, |e1: &Elem<T>, e2: &Elem<T>| e1.0.get(corner, axis) < e2.0.get(corner, axis));
        let mut chosen_index = index_first;
        let mut sum_of_margins = 0.0f64;
        let mut smallest_overlap = f64::MAX;
        let mut smallest_content = f64::MAX;
        for i in index_first..index_last {
            let box1 = elements_box(&elements_copy[..i]);
            let box2 = elements_box(&elements_copy[i..]);
            sum_of_margins += comparable_margin(&box1) + comparable_margin(&box2);
            let ovl = intersection_content(&box1, &box2);
            let con = content(&box1) + content(&box2);
            if ovl < smallest_overlap || (ovl == smallest_overlap && con <= smallest_content) {
                chosen_index = i;
                smallest_overlap = ovl;
                smallest_content = con;
            }
        }
        (chosen_index, sum_of_margins, smallest_overlap, smallest_content)
    }
}

/// rstar/choose_next_node.hpp 163-224 `choose_by_minimum_overlap_cost_first_n`.
fn choose_by_minimum_overlap_cost_first_n<T: Copy>(
    children: &[Elem<T>],
    indexable: &RBox,
    first_n_children_count: usize,
    children_count: usize,
    children_contents: &[(f64, f64, usize)],
) -> usize {
    debug_assert!(first_n_children_count <= children_count);
    let mut chosen_index = 0usize;
    let mut smallest_overlap_diff = f64::MAX;
    let mut smallest_content_diff = f64::MAX;
    let mut smallest_content = f64::MAX;
    for first_i in 0..first_n_children_count {
        let (content_diff, c, i) = children_contents[first_i];
        let ch_i = &children[i];
        let mut box_exp = ch_i.0;
        expand(&mut box_exp, indexable);
        let mut overlap_diff = 0.0f64;
        for j in 0..children_count {
            if i != j {
                let ch_j = &children[j];
                let overlap_exp = intersection_content(&box_exp, &ch_j.0);
                if overlap_exp < -f64::EPSILON || f64::EPSILON < overlap_exp {
                    overlap_diff += overlap_exp - intersection_content(&ch_i.0, &ch_j.0);
                }
            }
        }
        if overlap_diff < smallest_overlap_diff
            || (overlap_diff == smallest_overlap_diff && (content_diff < smallest_content_diff || (content_diff == smallest_content_diff && c < smallest_content)))
        {
            smallest_overlap_diff = overlap_diff;
            smallest_content_diff = content_diff;
            smallest_content = c;
            chosen_index = i;
        }
    }
    chosen_index
}

/// rstar/choose_next_node.hpp 226-262 `choose_by_minimum_content_cost`.
fn choose_by_minimum_content_cost<T: Copy>(children: &[Elem<T>], indexable: &RBox) -> usize {
    let mut chosen_index = 0usize;
    let mut smallest_content_diff = f64::MAX;
    let mut smallest_content = f64::MAX;
    for (i, ch_i) in children.iter().enumerate() {
        let mut box_exp = ch_i.0;
        expand(&mut box_exp, indexable);
        let c = content(&box_exp);
        let content_diff = c - content(&ch_i.0);
        if content_diff < smallest_content_diff || (content_diff == smallest_content_diff && c < smallest_content) {
            smallest_content_diff = content_diff;
            smallest_content = c;
            chosen_index = i;
        }
    }
    chosen_index
}

/// `rstar::level_insert<InsertIndex, Element, MembersHolder>` (rstar/insert.hpp 235-545) on top of
/// `visitors::detail::insert` (visitors/insert.hpp 270-493): the element, its bounds, the level it goes
/// to, the traverse data and the elements a forced reinsertion removed.
struct LevelInsert<T: Copy> {
    insert_index: usize,
    element: Elem<T>,
    is_value: bool,
    element_bounds: RBox,
    /// `m_level = leafs_level - relative_level`
    level: usize,
    // insert_traverse_data
    parent: Option<usize>,
    current_child_index: usize,
    current_level: usize,
    result_relative_level: usize,
    result_elements: Vec<Elem<T>>,
}

impl<T: Copy> LevelInsert<T> {
    fn new(tree: &RStarTree<T>, insert_index: usize, element: Elem<T>, relative_level: usize) -> Self {
        debug_assert!(relative_level <= tree.leafs_level, "unexpected level value");
        LevelInsert {
            insert_index,
            element,
            is_value: matches!(element.1, Slot::Value(_)),
            element_bounds: element.0,
            level: tree.leafs_level - relative_level,
            parent: None,
            current_child_index: 0,
            current_level: 0,
            result_relative_level: 0,
            result_elements: Vec::new(),
        }
    }

    /// `rtree::apply_visitor(visitor, node)`.
    fn apply(&mut self, t: &mut RStarTree<T>, n: usize) {
        if t.nodes[n].leaf {
            self.visit_leaf(t, n)
        } else {
            self.visit_internal(t, n)
        }
    }

    fn visit_internal(&mut self, t: &mut RStarTree<T>, n: usize) {
        if self.is_value {
            if self.insert_index == 0 {
                // rstar/insert.hpp 518-529
                self.traverse(t, n);
                self.recalculate_aabb_if_necessary(t, n);
            } else {
                // rstar/insert.hpp 459-475
                self.traverse(t, n);
                if self.current_level == self.level - 1 {
                    self.handle_possible_reinsert_or_split_of_root(t, n);
                }
                self.recalculate_aabb_if_necessary(t, n);
            }
        } else {
            // rstar/insert.hpp 371-424
            if self.current_level < self.level {
                self.traverse(t, n);
                if 0 < self.insert_index && self.current_level == self.level - 1 {
                    self.handle_possible_reinsert_or_split_of_root(t, n);
                }
            } else {
                debug_assert_eq!(self.level, self.current_level, "unexpected level");
                t.nodes[n].elems.push(self.element);
                if self.insert_index == 0 {
                    self.handle_possible_reinsert_or_split_of_root(t, n);
                } else {
                    self.handle_possible_split(t, n);
                }
            }
            self.recalculate_aabb_if_necessary(t, n);
        }
    }

    fn visit_leaf(&mut self, t: &mut RStarTree<T>, n: usize) {
        assert!(self.is_value, "this visitor can't be used for a leaf");
        t.nodes[n].elems.push(self.element);
        if self.insert_index == 0 {
            // rstar/insert.hpp 531-544
            self.handle_possible_reinsert_or_split_of_root(t, n);
            self.recalculate_aabb_if_necessary(t, n);
        } else {
            // rstar/insert.hpp 477-488
            self.handle_possible_split(t, n);
        }
    }

    /// visitors/insert.hpp 342-394 `traverse` / `traverse_apply_visitor`.
    fn traverse(&mut self, t: &mut RStarTree<T>, n: usize) {
        let indexable = self.element.0;
        let chosen_node_index = t.choose_next_node(n, &indexable, t.leafs_level - self.current_level);
        // expand the node to contain value
        expand(&mut t.nodes[n].elems[chosen_node_index].0, &self.element_bounds);
        // save previous traverse inputs and set new ones
        let backup = (self.parent, self.current_child_index, self.current_level);
        self.parent = Some(n);
        self.current_child_index = chosen_node_index;
        self.current_level += 1;
        let child = match t.nodes[n].elems[chosen_node_index].1 {
            Slot::Child(c) => c,
            Slot::Value(_) => unreachable!("an internal node holds children"),
        };
        self.apply(t, child);
        // restore previous traverse inputs
        (self.parent, self.current_child_index, self.current_level) = backup;
    }

    /// rstar/insert.hpp 269-296.
    fn handle_possible_reinsert_or_split_of_root(&mut self, t: &mut RStarTree<T>, n: usize) {
        debug_assert!(self.result_elements.is_empty(), "reinsert should be handled only once for level");
        self.result_relative_level = t.leafs_level - self.current_level;
        // overflow
        if t.max_elements < t.nodes[n].elems.len() {
            match self.parent {
                // node isn't root node
                Some(p) => self.result_elements = t.remove_elements_to_reinsert(n, p, self.current_child_index),
                // node is root node
                None => t.split(n, None),
            }
        }
    }

    /// rstar/insert.hpp 298-306.
    fn handle_possible_split(&self, t: &mut RStarTree<T>, n: usize) {
        if t.max_elements < t.nodes[n].elems.len() {
            t.split(n, self.parent.map(|p| (p, self.current_child_index)));
        }
    }

    /// rstar/insert.hpp 308-333: after a reinsertion removed elements below, the node's box in its parent
    /// is recomputed from its elements.
    fn recalculate_aabb_if_necessary(&self, t: &mut RStarTree<T>, n: usize) {
        if !self.result_elements.is_empty() {
            if let Some(p) = self.parent {
                let b = elements_box(&t.nodes[n].elems);
                t.nodes[p].elems[self.current_child_index].0 = b;
            }
        }
    }
}

// libc++'s `std::partial_sort` (`<__algorithm/partial_sort.h>` `__partial_sort_impl`, LLVM 17 and later)
// with the heap helpers it calls (make_heap.h, sift_down.h, sort_heap.h, pop_heap.h, push_heap.h), as
// the crate's libcxx-sort ports them for the introsort fallback. Iterators are indices into the slice.

/// sift_down.h `__sift_down` on the heap `s[..len]` from `start`.
fn libcxx_sift_down<E: Copy, F: FnMut(&E, &E) -> bool>(s: &mut [E], c: &mut F, len: usize, mut start: usize) {
    let mut child = start;
    if len < 2 || (len - 2) / 2 < child {
        return;
    }
    child = 2 * child + 1;
    if child + 1 < len && c(&s[child], &s[child + 1]) {
        child += 1;
    }
    if c(&s[child], &s[start]) {
        return;
    }
    let top = s[start];
    loop {
        s[start] = s[child];
        start = child;
        if (len - 2) / 2 < child {
            break;
        }
        child = 2 * child + 1;
        if child + 1 < len && c(&s[child], &s[child + 1]) {
            child += 1;
        }
        if c(&s[child], &top) {
            break;
        }
    }
    s[start] = top;
}

/// sift_down.h `__floyd_sift_down` on the heap `s[..len]`; returns the hole.
fn libcxx_floyd_sift_down<E: Copy, F: FnMut(&E, &E) -> bool>(s: &mut [E], c: &mut F, len: usize) -> usize {
    let mut hole = 0usize;
    let mut child = 0usize;
    loop {
        child = 2 * child + 1;
        if child + 1 < len && c(&s[child], &s[child + 1]) {
            child += 1;
        }
        s[hole] = s[child];
        hole = child;
        if child > (len - 2) / 2 {
            return hole;
        }
    }
}

/// push_heap.h `__sift_up` on `s[..last]` with `len == last`.
fn libcxx_sift_up<E: Copy, F: FnMut(&E, &E) -> bool>(s: &mut [E], mut last: usize, c: &mut F, mut len: usize) {
    if len > 1 {
        len = (len - 2) / 2;
        let mut ptr = len;
        last -= 1;
        if c(&s[ptr], &s[last]) {
            let t = s[last];
            loop {
                s[last] = s[ptr];
                last = ptr;
                if len == 0 {
                    break;
                }
                len = (len - 1) / 2;
                ptr = len;
                if !c(&s[ptr], &t) {
                    break;
                }
            }
            s[last] = t;
        }
    }
}

/// pop_heap.h `__pop_heap` on the heap `s[..last]` with `len == last`.
fn libcxx_pop_heap<E: Copy, F: FnMut(&E, &E) -> bool>(s: &mut [E], mut last: usize, c: &mut F, len: usize) {
    if len > 1 {
        let top = s[0];
        let mut hole = libcxx_floyd_sift_down(s, c, len);
        last -= 1;
        if hole == last {
            s[hole] = top;
        } else {
            s[hole] = s[last];
            hole += 1;
            s[last] = top;
            libcxx_sift_up(s, hole, c, hole);
        }
    }
}

/// partial_sort.h `__partial_sort_impl(first, first + middle, last, comp)`: `__make_heap` of the first
/// `middle`, sift in every smaller element of the rest, then `__sort_heap`.
fn libcxx_partial_sort<E: Copy, F: FnMut(&E, &E) -> bool>(s: &mut [E], middle: usize, c: &mut F) {
    if middle == 0 {
        return;
    }
    let len = middle;
    // make_heap.h `__make_heap`
    if len > 1 {
        let mut start = (len - 2) / 2;
        loop {
            libcxx_sift_down(s, c, len, start);
            if start == 0 {
                break;
            }
            start -= 1;
        }
    }
    for i in middle..s.len() {
        if c(&s[i], &s[0]) {
            s.swap(i, 0);
            libcxx_sift_down(s, c, len, 0);
        }
    }
    // sort_heap.h `__sort_heap`
    let mut last = middle;
    let mut n = middle;
    while n > 1 {
        libcxx_pop_heap(s, last, c, n);
        last -= 1;
        n -= 1;
    }
}
