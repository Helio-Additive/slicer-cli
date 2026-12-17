//! CGAL/box_intersection_d.h (CGAL 5.4): all pairs of intersecting boxes between two sequences
//! (`box_intersection_d`) or within one (`box_self_intersection_d`), on the segment tree of
//! [`segment_tree`], sequential (`Sequential_tag`, the default every libslic3r path takes: PMP's
//! `does_self_intersect` and the corefinement's `Intersection_of_triangle_meshes`).
//!
//! The callback receives the box handles in the order CGAL reports them; it answers
//! `ControlFlow::Break` to stop the enumeration (CGAL's callers throw for that). Both ranges are
//! permuted in place, as CGAL permutes the caller's iterators' ranges, and the second pass of the
//! bipartite setting runs on the order the first pass left.

pub mod box_d;
pub mod box_limits;
pub mod box_traits_d;
pub mod segment_tree;

use std::ops::ControlFlow;


pub use box_traits_d::{Box_traits_d, Predicate_traits_d, Setting, Topology};

type Flow = ControlFlow<()>;

pub mod internal {
    use super::*;

    /// box_intersection_d.h:46-206, `internal::box_intersection_segment_tree_d<Sequential_tag>(begin1,
    /// end1, begin2, end2, callback, traits, cutoff, in_order)`: the segment tree over the whole
    /// line in the last dimension
    pub fn box_intersection_segment_tree_d<BT: Box_traits_d, C: FnMut(BT::Box_parameter, BT::Box_parameter) -> Flow>(
        r1: &mut [BT::Box_parameter],
        r2: &mut [BT::Box_parameter],
        callback: &mut C,
        traits: Predicate_traits_d<BT>,
        cutoff: isize,
        in_order: bool,
    ) -> Flow {
        assert!(traits.dimension() > 0);
        let dim = traits.dimension() - 1;

        let inf = box_limits::box_limits::inf();
        let sup = box_limits::box_limits::sup();

        segment_tree::segment_tree(r1, r2, inf, sup, callback, traits, cutoff, dim, in_order)
    }
}

/// box_intersection_d.h:211-225, `box_intersection_custom_predicates_d(begin1, end1, begin2, end2,
/// callback, traits, cutoff = 10, setting = BIPARTITE)`
pub fn box_intersection_custom_predicates_d<BT: Box_traits_d, C: FnMut(BT::Box_parameter, BT::Box_parameter) -> Flow>(
    r1: &mut [BT::Box_parameter],
    r2: &mut [BT::Box_parameter],
    callback: &mut C,
    traits: Predicate_traits_d<BT>,
    cutoff: isize,
    setting: Setting,
) -> Flow {
    internal::box_intersection_segment_tree_d(r1, r2, callback, traits, cutoff, true)?;
    if setting == Setting::BIPARTITE {
        internal::box_intersection_segment_tree_d(r2, r1, callback, traits, cutoff, false)?;
    }
    ControlFlow::Continue(())
}

/// box_intersection_d.h:229-250, `box_intersection_d(begin1, end1, begin2, end2, callback,
/// box_traits, cutoff, topology, setting)` (the overloads of 252-347 fill in `cutoff = 10`,
/// `CLOSED`, `BIPARTITE`)
#[allow(clippy::too_many_arguments)]
pub fn box_intersection_d<BT: Box_traits_d, C: FnMut(BT::Box_parameter, BT::Box_parameter) -> Flow>(
    r1: &mut [BT::Box_parameter],
    r2: &mut [BT::Box_parameter],
    callback: &mut C,
    box_traits: &BT,
    cutoff: isize,
    topology: Topology,
    setting: Setting,
) -> Flow {
    let traits = Predicate_traits_d::new(box_traits, topology == Topology::CLOSED);
    box_intersection_custom_predicates_d(r1, r2, callback, traits, cutoff, setting)
}

/// box_intersection_d.h:351-369, `box_self_intersection_d(begin, end, callback, box_traits, cutoff,
/// topology)`: the range against a copy of itself, `COMPLETE` (the overloads of 371-427 fill in
/// `cutoff = 10` and `CLOSED`)
pub fn box_self_intersection_d<BT: Box_traits_d, C: FnMut(BT::Box_parameter, BT::Box_parameter) -> Flow>(
    r: &mut [BT::Box_parameter],
    callback: &mut C,
    box_traits: &BT,
    cutoff: isize,
    topology: Topology,
) -> Flow {
    let mut i: Vec<BT::Box_parameter> = r.to_vec();
    box_intersection_d(r, &mut i, callback, box_traits, cutoff, topology, Setting::COMPLETE)
}

/// box_intersection_d.h:443-462, `box_intersection_all_pairs_d(begin1, end1, begin2, end2, callback,
/// box_traits, topology, setting)`
pub fn box_intersection_all_pairs_d<BT: Box_traits_d, C: FnMut(BT::Box_parameter, BT::Box_parameter) -> Flow>(
    r1: &[BT::Box_parameter],
    r2: &[BT::Box_parameter],
    callback: &mut C,
    box_traits: &BT,
    topology: Topology,
    setting: Setting,
) -> Flow {
    let complete_case = setting != Setting::BIPARTITE;
    let traits = Predicate_traits_d::new(box_traits, topology == Topology::CLOSED);
    segment_tree::all_pairs(r1, r2, callback, traits, complete_case)
}

/// box_intersection_d.h:529-541, `box_self_intersection_all_pairs_d(begin, end, callback,
/// box_traits, topology)`
pub fn box_self_intersection_all_pairs_d<BT: Box_traits_d, C: FnMut(BT::Box_parameter, BT::Box_parameter) -> Flow>(
    r: &[BT::Box_parameter],
    callback: &mut C,
    box_traits: &BT,
    topology: Topology,
) -> Flow {
    let traits = Predicate_traits_d::new(box_traits, topology == Topology::CLOSED);
    segment_tree::all_pairs_self(r, callback, traits)
}

/// `Box_traits_d<const Box_with_info_d<Info, N>*>` (Box_traits_d.h:60-71) for boxes held in one
/// slice: the handle is the box's index, its id the same index (`ID_FROM_BOX_ADDRESS` on one
/// vector, see [`box_d`])
pub struct Boxes_by_index<'a, Info: Copy, const N: usize> {
    pub boxes: &'a [box_d::Box_with_info_d<Info, N>],
}

impl<'a, Info: Copy, const N: usize> Box_traits_d for Boxes_by_index<'a, Info, N> {
    type Box_parameter = usize;
    fn min_coord(&self, b: usize, dim: i32) -> f64 {
        self.boxes[b].base.min_coord(dim)
    }
    fn max_coord(&self, b: usize, dim: i32) -> f64 {
        self.boxes[b].base.max_coord(dim)
    }
    fn id(&self, b: usize) -> usize {
        self.boxes[b].id
    }
    fn dimension(&self) -> i32 {
        N as i32
    }
}
