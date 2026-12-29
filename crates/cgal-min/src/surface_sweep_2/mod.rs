//! `CGAL::Surface_sweep_2::Surface_sweep_2` (Surface_sweep_2.h, No_intersection_surface_sweep_2.h
//! and their `_impl.h`, CGAL 5.4) with the `Intersection_points_visitor`, over
//! `Arr_segment_traits_2<Epeck>`: the sweep `compute_intersection_points` runs
//! (Surface_sweep_2_algorithms.h 110-139). Every curve end is closed and in the interior of the
//! parameter space (the segment traits are oblivious on all sides), so the boundary branches of
//! the sweep are not reached and not written.
//!
//! Events and subcurves live in arenas; an `Event*` / `Subcurve*` is an index. The C++ compares
//! subcurve pointers in three places: `_intersect`'s `c1 < c2` (which of the two keeps the
//! "already intersected" mark; either keeps the same pairs), the sort of overlap leaves (leaves
//! are input curves, one array, so pointer order is index order), and the `std::map` keyed by
//! subcurve in `_handle_overlaps_in_right_curves`, whose overlap subcurves are allocated one by one
//! (heap order); here they order after the input curves, in creation order.

pub mod default_event_base;
pub mod default_subcurve;
pub mod do_interior_intersect_visitor;
pub mod intersection_points_visitor;
pub mod no_intersection_surface_sweep_2_impl;
pub mod surface_sweep_2_impl;

use crate::arr_segment_traits_2::Arr_segment_traits_2;
use crate::compact_container::Compact_container;
use crate::multiset::Multiset;
use default_event_base::Default_event;
use default_subcurve::Default_subcurve;
use intersection_points_visitor::Intersection_points_visitor;
use std::collections::VecDeque;

/// `Event*`
pub type EventId = usize;
/// `Subcurve*`
pub type ScId = usize;
/// `Status_line_iterator` (`None`: `end()`).
pub type SlIter = Option<usize>;

/// Surface_sweep_2/Default_visitor_base.h 82-140 (CGAL 5.4): the notifications a sweep sends its
/// visitor, empty by default; `after_handle_event` (100-103) returns true (deallocate the event).
/// `stop_sweep_requested` stands for a visitor calling `surface_sweep()->stop_sweep()` from
/// `after_handle_event` (Default_visitor_base.h 177): the sweep asks it right after
/// `after_handle_event` and stops itself (No_intersection_surface_sweep_2_impl.h 88-112).
pub trait Default_visitor_base {
    fn before_sweep(&mut self) {}
    fn after_sweep(&mut self) {}
    fn before_handle_event(&mut self, _event: EventId) {}
    fn after_handle_event(&mut self, _event: &Default_event, _iter: SlIter, _flag: bool) -> bool {
        true
    }
    fn add_subcurve(&mut self, _sc: ScId) {}
    fn update_event_point(&mut self, _e: EventId, _is_new: bool) {}
    fn update_event_curve_end(&mut self, _e: EventId, _is_new: bool) {}
    fn update_event_intersection(&mut self, _e: EventId, _sc1: ScId, _sc2: ScId, _is_new: bool) {}
    fn update_event_subcurve(&mut self, _e: EventId, _sc: ScId) {}
    fn found_overlap(&mut self, _sc1: ScId, _sc2: ScId, _ov_sc: ScId) {}
    fn stop_sweep_requested(&self) -> bool {
        false
    }
}

/// `Surface_sweep_2<Visitor>` over `Arr_segment_traits_2<Epeck>`, with `Intersection_points_visitor`
/// (`compute_intersection_points`) or `Do_interior_intersect_visitor` (`do_curves_intersect`).
pub struct Surface_sweep_2<'a, V: Default_visitor_base = Intersection_points_visitor> {
    /// m_traits
    pub(crate) traits: &'a Arr_segment_traits_2,
    /// m_allocated_events (`Compact_container<Event>`, No_intersection_surface_sweep_2.h 179): an
    /// `Event*` is its slot. An event is freed right after it is handled
    /// (`Intersection_points_visitor::after_handle_event` returns true) and its slot is reused by
    /// the next event allocated, while subcurves still hold the old pointer as their left event:
    /// `is_start_point` then compares equal for the new event at that address, as in the pin.
    pub(crate) events: Compact_container<Default_event>,
    /// m_queue (`Multiset<Event*, Event_comparer>`): ascending, `begin()` at the front.
    pub(crate) queue: VecDeque<EventId>,
    /// m_currentEvent
    pub(crate) current_event: Option<EventId>,
    /// m_statusLine
    pub(crate) status_line: Multiset<ScId>,
    /// m_status_line_insert_hint
    pub(crate) status_line_insert_hint: SlIter,
    /// m_is_event_on_above
    pub(crate) is_event_on_above: bool,
    /// m_subCurves (the first `num_of_sub_curves`) and the overlap subcurves after them.
    pub(crate) sub_curves: Vec<Default_subcurve>,
    /// m_num_of_subCurves
    pub(crate) num_of_sub_curves: usize,
    /// m_overlap_subCurves
    pub(crate) overlap_sub_curves: Vec<ScId>,
    /// m_visitor
    pub(crate) visitor: V,
}

impl<'a, V: Default_visitor_base> Surface_sweep_2<'a, V> {
    /// No_intersection_surface_sweep_2_impl.h 51-72 / Surface_sweep_2.h: the constructor with the
    /// traits and the visitor.
    pub fn new(traits: &'a Arr_segment_traits_2, visitor: V) -> Surface_sweep_2<'a, V> {
        Surface_sweep_2 {
            traits,
            events: Compact_container::new(),
            queue: VecDeque::new(),
            current_event: None,
            status_line: Multiset::new(),
            status_line_insert_hint: None,
            is_event_on_above: false,
            sub_curves: Vec::new(),
            num_of_sub_curves: 0,
            overlap_sub_curves: Vec::new(),
            visitor,
        }
    }

    pub(crate) fn cur(&self) -> EventId {
        self.current_event.expect("a current event")
    }
}
