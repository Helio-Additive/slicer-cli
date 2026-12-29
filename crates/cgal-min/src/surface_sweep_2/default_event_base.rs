//! Surface_sweep_2/Default_event_base.h and No_overlap_event_base.h (CGAL 5.4): the sweep's event.
//! Every event here is closed and in the interior of the parameter space (`Arr_segment_traits_2`
//! is oblivious on all sides). The curve containers are `std::list<Subcurve*>`; the right list
//! keeps a node id per entry so an iterator into it survives insertions as a list iterator does
//! (`get_curve_after_on_right`).

use super::default_subcurve::Default_subcurve;
use super::ScId;
use crate::arr_segment_traits_2::Arr_segment_traits_2;
use crate::exact_predicates_exact_constructions_kernel::Point_2;
use crate::r#enum::{EQUAL, LARGER};

/// No_overlap_event_base.h 133-143, `enum Attribute`.
pub const DEFAULT: u8 = 0;
pub const LEFT_END: u8 = 1;
pub const RIGHT_END: u8 = 2;
pub const ACTION: u8 = 4;
pub const QUERY: u8 = 8;
pub const INTERSECTION: u8 = 16;
pub const WEAK_INTERSECTION: u8 = 32;
pub const OVERLAP: u8 = 64;

/// A position in the right-curve list: the node id of an entry, or `None` for `end()`.
pub type RightIter = Option<u32>;

/// `Default_event<Gt2, Allocator>` (Default_event_base.h 47-230 + No_overlap_event_base.h 100-513).
#[derive(Debug, Clone)]
pub struct Default_event {
    /// m_point
    pub(crate) point: Point_2,
    /// m_left_curves
    pub(crate) left_curves: Vec<ScId>,
    /// m_right_curves: (list node, subcurve)
    pub(crate) right_curves: Vec<(u32, ScId)>,
    next_node: u32,
    /// m_type
    pub(crate) type_: u8,
    /// Default_event_base.h 229, `overlaps_on_right`.
    pub(crate) overlaps_on_right: Vec<(ScId, ScId)>,
}

impl Default_event {
    /// No_overlap_event_base.h 186-194, `init(point, type, ps_x, ps_y)` (both interior; closed).
    pub(crate) fn init(point: Point_2, type_: u8) -> Default_event {
        Default_event { point, left_curves: Vec::new(), right_curves: Vec::new(), next_node: 0, type_, overlaps_on_right: Vec::new() }
    }

    fn new_node(&mut self) -> u32 {
        let n = self.next_node;
        self.next_node += 1;
        n
    }

    fn right_pos(&self, it: RightIter) -> usize {
        match it {
            None => self.right_curves.len(),
            Some(n) => self.right_curves.iter().position(|e| e.0 == n).expect("a live right-curve iterator"),
        }
    }

    /// The subcurve at a right-list iterator.
    pub fn right_at(&self, it: RightIter) -> ScId {
        self.right_curves[self.right_pos(it)].1
    }

    /// `std::prev(it)` in the right list.
    pub fn right_prev(&self, it: RightIter) -> RightIter {
        let p = self.right_pos(it);
        Some(self.right_curves[p - 1].0)
    }

    /// No_overlap_event_base.h 366-370, `point()`.
    pub fn point(&self) -> &Point_2 {
        &self.point
    }

    /// No_overlap_event_base.h 220-221, `push_back_curve_to_left(curve)`.
    pub fn push_back_curve_to_left(&mut self, curve: ScId) {
        self.left_curves.push(curve);
    }

    /// No_overlap_event_base.h 224-225, `push_back_curve_to_right(curve)`.
    pub fn push_back_curve_to_right(&mut self, curve: ScId) {
        let n = self.new_node();
        self.right_curves.push((n, curve));
    }

    /// Default_event_base.h 77-121, `add_curve_to_left(curve)`.
    pub fn add_curve_to_left(&mut self, scs: &[Default_subcurve], curve: ScId) {
        let mut curve_added = false;
        let mut left_curves_to_remove: Vec<usize> = Vec::new();
        // Look for the subcurve.
        let mut i = 0;
        while i < self.left_curves.len() {
            let iter = self.left_curves[i];
            // Do nothing if the curve exists.
            if curve == iter || Default_subcurve::is_inner_node(scs, iter, curve) {
                return;
            }

            // Replace the existing curve in case of overlap.
            // EBEB 2011-10-27: Fixed to detect overlaps correctly
            if Default_subcurve::has_common_leaf(scs, curve, iter) {
                if Default_subcurve::number_of_original_curves(scs, curve) > Default_subcurve::number_of_original_curves(scs, iter) {
                    if Default_subcurve::are_all_leaves_contained(scs, curve, iter) {
                        if curve_added {
                            left_curves_to_remove.push(i);
                            i += 1;
                            continue;
                        }

                        self.left_curves[i] = curve;
                        curve_added = true;
                    }
                } else {
                    if Default_subcurve::are_all_leaves_contained(scs, iter, curve) {
                        return;
                    }
                }
            }
            i += 1;
        }

        // std::list::erase of each saved iterator: the positions go from the back so the earlier
        // ones stay valid.
        for &p in left_curves_to_remove.iter().rev() {
            self.left_curves.remove(p);
        }

        if curve_added {
            return;
        }

        // The curve does not exist - insert it to the container.
        self.push_back_curve_to_left(curve);
    }

    /// Default_event_base.h 124-160, `add_curve_to_right(curve, tr)`: (overlap found, iterator).
    pub fn add_curve_to_right(&mut self, scs: &[Default_subcurve], curve: ScId, tr: &Arr_segment_traits_2) -> (bool, RightIter) {
        if self.right_curves.is_empty() {
            self.push_back_curve_to_right(curve);
            return (false, Some(self.right_curves[0].0));
        }

        // (`! is_closed()` is never true here.)
        let mut iter = 0usize;
        let mut res;
        loop {
            res = tr.compare_y_at_x_right_2(&scs[curve].last_curve, &scs[self.right_curves[iter].1].last_curve, &self.point);
            if res != LARGER {
                break;
            }
            iter += 1;
            if iter == self.right_curves.len() {
                let n = self.new_node();
                self.right_curves.insert(iter, (n, curve));
                return (false, Some(n));
            }
        }

        // Overlap:
        if res == EQUAL {
            return (true, Some(self.right_curves[iter].0));
        }

        let n = self.new_node();
        self.right_curves.insert(iter, (n, curve));
        (false, Some(n))
    }

    /// No_overlap_event_base.h 267-276, `add_curve_pair_to_right(sc1, sc2)`.
    pub fn add_curve_pair_to_right(&mut self, sc1: ScId, sc2: ScId) -> (bool, RightIter) {
        self.push_back_curve_to_right(sc1);
        self.push_back_curve_to_right(sc2);
        (false, Some(self.right_curves[self.right_curves.len() - 1].0))
    }

    /// Default_event_base.h 162-175, `get_curve_after_on_right(curve)`.
    pub fn get_curve_after_on_right(&self, scs: &[Default_subcurve], curve: ScId) -> RightIter {
        let mut iter = 0usize;
        while iter < self.right_curves.len() {
            let c = self.right_curves[iter].1;
            if Default_subcurve::is_leaf(scs, c, curve) || Default_subcurve::is_leaf(scs, curve, c) || Default_subcurve::has_common_leaf(scs, curve, c) {
                break;
            }
            iter += 1;
        }
        iter += 1;
        if iter >= self.right_curves.len() {
            None
        } else {
            Some(self.right_curves[iter].0)
        }
    }

    /// Default_event_base.h 178-188, `remove_curve_from_left(curve)`.
    pub fn remove_curve_from_left(&mut self, curve: ScId) {
        if let Some(p) = self.left_curves.iter().position(|&c| c == curve) {
            self.left_curves.remove(p);
        }
    }

    /// Default_event_base.h 192-203, `remove_curve_from_right(curve)`.
    pub fn remove_curve_from_right(&mut self, scs: &[Default_subcurve], curve: ScId) {
        let mut i = 0;
        while i < self.right_curves.len() {
            let c = self.right_curves[i].1;
            if curve == c || Default_subcurve::are_all_leaves_contained(scs, curve, c) {
                self.right_curves.remove(i);
                return;
            }
            i += 1;
        }
    }

    /// Default_event_base.h 206-227, `is_right_curve_bigger(c1, c2, tr)`.
    pub fn is_right_curve_bigger(&self, scs: &[Default_subcurve], c1: ScId, c2: ScId, tr: &Arr_segment_traits_2) -> bool {
        let mut found_c1 = false;
        let mut found_c2 = false;
        for &(_, iter) in &self.right_curves {
            if !found_c1 && (iter == c1 || Default_subcurve::are_all_leaves_contained(scs, iter, c1)) {
                if found_c2 {
                    return true;
                } else {
                    found_c1 = true;
                }
            }

            if !found_c2 && (iter == c2 || Default_subcurve::are_all_leaves_contained(scs, iter, c2)) {
                if found_c1 {
                    return false;
                } else {
                    found_c2 = true;
                }
            }
        }

        tr.compare_y_at_x_right_2(&scs[c1].last_curve, &scs[c2].last_curve, &self.point) == LARGER
    }

    /// No_overlap_event_base.h 355, `has_left_curves()`.
    pub fn has_left_curves(&self) -> bool {
        !self.left_curves.is_empty()
    }

    /// No_overlap_event_base.h 358, `has_right_curves()`.
    pub fn has_right_curves(&self) -> bool {
        !self.right_curves.is_empty()
    }

    /// No_overlap_event_base.h 479-485, `replace_left_curves(begin, end)`.
    pub fn replace_left_curves(&mut self, curves: &[ScId]) {
        let mut left_iter = 0usize;
        for &c in curves {
            self.left_curves[left_iter] = c;
            left_iter += 1;
        }
        self.left_curves.truncate(left_iter);
    }

    /// No_overlap_event_base.h 488-508, `are_left_neighbours(c1, c2)`.
    pub fn are_left_neighbours(&self, c1: ScId, c2: ScId) -> bool {
        for i in 0..self.left_curves.len() {
            if self.left_curves[i] == c1 {
                return i + 1 < self.left_curves.len() && self.left_curves[i + 1] == c2;
            }
            if self.left_curves[i] == c2 {
                return i + 1 < self.left_curves.len() && self.left_curves[i + 1] == c1;
            }
        }
        false
    }

    pub fn is_intersection(&self) -> bool {
        (self.type_ & INTERSECTION) != 0
    }
    pub fn is_action(&self) -> bool {
        (self.type_ & ACTION) != 0
    }
    pub fn is_query(&self) -> bool {
        (self.type_ & QUERY) != 0
    }
    pub fn is_weak_intersection(&self) -> bool {
        (self.type_ & WEAK_INTERSECTION) != 0
    }
    /// No_overlap_event_base.h 462, `is_closed()`: always here.
    pub fn is_closed(&self) -> bool {
        true
    }
    pub fn set_intersection(&mut self) {
        self.type_ |= INTERSECTION;
    }
    pub fn set_weak_intersection(&mut self) {
        self.type_ |= WEAK_INTERSECTION;
    }
    pub fn set_overlap(&mut self) {
        self.type_ |= OVERLAP;
    }
    pub fn set_attribute(&mut self, type_: u8) {
        self.type_ |= type_;
    }
}
