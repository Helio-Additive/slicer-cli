//! Surface_sweep_2/Do_interior_intersect_visitor.h (CGAL 5.4): the visitor `do_curves_intersect`
//! sweeps with. It records whether two curves meet in their interiors (an intersection event, a
//! curve through an event point, an overlap) and stops the sweep after the event where it found one.

use super::default_event_base::Default_event;
use super::{Default_visitor_base, EventId, ScId, SlIter};

/// `Do_interior_intersect_visitor<Traits>`.
#[derive(Debug, Clone, Default)]
pub struct Do_interior_intersect_visitor {
    /// m_found_x: have we found an intersection so far.
    pub found_x: bool,
}

impl Do_interior_intersect_visitor {
    /// Do_interior_intersect_visitor.h 64 `Do_interior_intersect_visitor()`
    pub fn new() -> Self {
        Do_interior_intersect_visitor { found_x: false }
    }

    /// Do_interior_intersect_visitor.h 138 `found_intersection()`
    pub fn found_intersection(&self) -> bool {
        self.found_x
    }
}

impl Default_visitor_base for Do_interior_intersect_visitor {
    /// Do_interior_intersect_visitor.h 83-87 `update_event(e, sc1, sc2, is_new)`
    fn update_event_intersection(&mut self, _e: EventId, _sc1: ScId, _sc2: ScId, _is_new: bool) {
        self.found_x = true;
    }
    /// Do_interior_intersect_visitor.h 89-91 `update_event(e, sc1)`
    fn update_event_subcurve(&mut self, _e: EventId, _sc: ScId) {
        self.found_x = true;
    }
    // Do_interior_intersect_visitor.h 93-108: the curve-end and point notifications are empty.
    /// Do_interior_intersect_visitor.h 117-121 `found_overlap(sc1, sc2, ov_sc)`
    fn found_overlap(&mut self, _sc1: ScId, _sc2: ScId, _ov_sc: ScId) {
        self.found_x = true;
    }
    /// Do_interior_intersect_visitor.h 123-132 `after_handle_event(event, iter, flag)`: the sweep is
    /// stopped once an intersection was found (`stop_sweep_requested`), and the event deallocated
    fn after_handle_event(&mut self, _event: &Default_event, _iter: SlIter, _flag: bool) -> bool {
        true
    }
    fn stop_sweep_requested(&self) -> bool {
        self.found_x
    }
}
