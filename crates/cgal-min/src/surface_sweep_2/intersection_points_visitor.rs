//! Surface_sweep_2/Intersection_points_visitor.h (CGAL 5.4) on Default_visitor_base.h's empty
//! notifications: the visitor `compute_intersection_points` sweeps with. It reports the point of
//! every closed event that is an intersection or a weak intersection (or every event when
//! `report_endpoints`), in the order the sweep handles them (xy-lexicographic).

use super::default_event_base::Default_event;
use super::{Default_visitor_base, SlIter};
use crate::exact_predicates_exact_constructions_kernel::Point_2;

/// `Intersection_points_visitor<Traits, OutputIterator>`.
#[derive(Debug, Clone, Default)]
pub struct Intersection_points_visitor {
    /// m_out (the output points).
    pub out: Vec<Point_2>,
    /// m_includeEndPoints
    pub include_end_points: bool,
}

impl Intersection_points_visitor {
    /// Intersection_points_visitor.h 74-77.
    pub fn new(endpoints: bool) -> Intersection_points_visitor {
        Intersection_points_visitor { out: Vec::new(), include_end_points: endpoints }
    }

}

impl Default_visitor_base for Intersection_points_visitor {
    /// Intersection_points_visitor.h 97-109, `after_handle_event(event, iter, flag)`.
    fn after_handle_event(&mut self, event: &Default_event, _iter: SlIter, _flag: bool) -> bool {
        if (self.include_end_points || event.is_intersection() || event.is_weak_intersection()) && event.is_closed() {
            self.out.push(event.point().clone());
        }
        true
    }
    // Default_visitor_base.h 82-140: the other notifications are left empty.
}
