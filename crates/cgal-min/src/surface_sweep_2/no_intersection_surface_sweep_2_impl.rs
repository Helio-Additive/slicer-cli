//! Surface_sweep_2/No_intersection_surface_sweep_2_impl.h and No_intersection_surface_sweep_2.h
//! (CGAL 5.4): the members of the base sweep that `Surface_sweep_2` does not override, for curve
//! ends in the interior (`Arr_all_sides_oblivious_tag`).

use super::default_event_base::{Default_event, LEFT_END, RIGHT_END};
use super::default_subcurve::Default_subcurve;
use super::{EventId, ScId, Surface_sweep_2};
use crate::arr_segment_traits_2::X_monotone_curve_2;
use crate::exact_predicates_exact_constructions_kernel::Point_2;
use crate::r#enum::{EQUAL, LARGER};

/// `Arr_curve_end`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Arr_curve_end {
    ARR_MIN_END,
    ARR_MAX_END,
}

impl<'a, V: super::Default_visitor_base> Surface_sweep_2<'a, V> {
    /// No_intersection_surface_sweep_2.h 269-281, `sweep(curves, action points)`.
    pub fn sweep(&mut self, curves: &[X_monotone_curve_2], action_points: &[Point_2]) {
        self.visitor.before_sweep();
        self._init_sweep(curves);
        self._init_points(action_points, super::default_event_base::ACTION);
        self._sweep();
        self._complete_sweep();
        self.visitor.after_sweep();
    }

    /// No_intersection_surface_sweep_2.h `_init_sweep` (num of subcurves, structures, curves).
    fn _init_sweep(&mut self, curves: &[X_monotone_curve_2]) {
        self.num_of_sub_curves = curves.len();
        self._init_structures();
        self._init_curves(curves); // initialize the curves
    }

    /// No_intersection_surface_sweep_2.h `_init_points`.
    fn _init_points(&mut self, points: &[Point_2], type_: u8) {
        for pt in points {
            self._init_point(pt, type_);
        }
    }

    /// No_intersection_surface_sweep_2.h `_init_curves`.
    fn _init_curves(&mut self, curves: &[X_monotone_curve_2]) {
        for (index, cv) in curves.iter().enumerate() {
            self._init_curve(cv, index);
        }
    }

    /// No_intersection_surface_sweep_2_impl.h 128-183, `_sweep()`.
    pub(crate) fn _sweep(&mut self) {
        // Looping over the events in the queue.
        while let Some(&event) = self.queue.front() {
            // Get the next event from the queue.
            self.current_event = Some(event);

            // Handle the subcurves that are to the left of the event point (i.e.,
            // subcurves that we are done with).
            self._handle_left_curves();

            // Handle the subcurves to the right of the event point, reorder them
            // and test for intersections between them and their immediate neighbors
            // on the status line.
            self._handle_right_curves();

            // Inform the visitor about the event. The visitor also determines
            // whether it is possible to deallocate the event now, or will it be
            // deallocated later (at the end of the sweep).
            let deallocate = self.visitor.after_handle_event(&self.events[event], self.status_line_insert_hint, self.is_event_on_above);
            if self.visitor.stop_sweep_requested() {
                self.stop_sweep();
            }
            if deallocate {
                // No_intersection_surface_sweep_2_impl.h 116-122, `deallocate_event(event)`.
                self.events.erase(event);
            }

            // Erase the current event from the queue.
            match self.queue.iter().position(|&e| e == event) {
                Some(p) => {
                    self.queue.remove(p);
                }
                None => unreachable!("the current event is in the queue"),
            }
        }
        self.current_event = None;
    }

    /// No_intersection_surface_sweep_2_impl.h 88-112, `stop_sweep()`: every event but the current
    /// one (the first in the queue) deallocated and dropped from the queue, the status line cleared
    pub(crate) fn stop_sweep(&mut self) {
        // Clear the event queue, deallocating all events but the current one
        // (the first event in the queue).
        let rest: Vec<EventId> = self.queue.iter().skip(1).copied().collect();
        for e in rest {
            self.events.erase(e);
        }

        // Clear the status line.
        self.status_line.clear();
        self.status_line_insert_hint = self.status_line.begin();

        // Empty the event queue, and leave only the first event there.
        self.queue.truncate(1);
    }

    /// No_intersection_surface_sweep_2_impl.h 188-198 / Surface_sweep_2_impl.h 31-36, `_init_structures()`.
    fn _init_structures(&mut self) {
        // Allocate all of the Subcurve objects as one block.
        self.sub_curves.clear();
        self.sub_curves.reserve(self.num_of_sub_curves);
    }

    /// No_intersection_surface_sweep_2_impl.h 221-238, `_init_point(pt, type)`.
    fn _init_point(&mut self, pt: &Point_2, type_: u8) {
        let (e, is_new) = self._push_event(pt.clone(), type_, None);
        self.visitor.update_event_point(e, is_new);
    }

    /// No_intersection_surface_sweep_2_impl.h 244-258, `_init_curve(curve, index)`.
    fn _init_curve(&mut self, curve: &X_monotone_curve_2, index: usize) {
        // Construct an initialize a subcurve object.
        debug_assert_eq!(self.sub_curves.len(), index);
        self.sub_curves.push(Default_subcurve::new(index, curve.clone()));
        self.sub_curves[index].hint = self.status_line.end();

        // Create two events associated with the curve ends.
        self._init_curve_end(curve, Arr_curve_end::ARR_MAX_END, index);
        self._init_curve_end(curve, Arr_curve_end::ARR_MIN_END, index);
    }

    /// No_intersection_surface_sweep_2_impl.h 264-284, `_init_curve_end(cv, ind, sc, Arr_all_sides_oblivious_tag)`.
    fn _init_curve_end(&mut self, cv: &X_monotone_curve_2, ind: Arr_curve_end, sc: ScId) {
        // Get the curve end that corresponds to the event.
        let end_attr = if ind == Arr_curve_end::ARR_MIN_END { LEFT_END } else { RIGHT_END };
        let pt = if ind == Arr_curve_end::ARR_MIN_END { self.traits.construct_min_vertex_2(cv).clone() } else { self.traits.construct_max_vertex_2(cv).clone() };

        // Create the corresponding event and push it into the event queue.
        let (e, is_new) = self._push_event(pt, end_attr, Some(sc));
        self.visitor.update_event_curve_end(e, is_new);
    }

    /// No_intersection_surface_sweep_2_impl.h 437-445, `_handle_event_without_left_curves(Arr_all_sides_oblivious_tag)`.
    pub(crate) fn _handle_event_without_left_curves(&mut self) {
        // Check if the event lies on any of the curves in the status line.
        let ce = self.cur();
        let point = &self.events[ce].point;
        let traits = self.traits;
        let scs = &self.sub_curves;
        let (it, eq) = self.status_line.find_lower(|&sc| traits.compare_y_at_x_2(point, &scs[sc].last_curve));
        self.status_line_insert_hint = it;
        self.is_event_on_above = eq;
    }

    /// No_intersection_surface_sweep_2_impl.h 536-595, `_sort_left_curves()`.
    pub(crate) fn _sort_left_curves(&mut self) {
        let ce = self.cur();
        let curve = self.events[ce].left_curves[0];
        let mut sl_iter = self.sub_curves[curve].hint;
        debug_assert!(sl_iter.is_some());

        let contains = |this: &Self, it: super::SlIter| this.events[ce].left_curves.contains(this.status_line.get(it));
        let collect = |this: &Self, from: super::SlIter, to: super::SlIter| {
            let mut v = Vec::new();
            let mut i = from;
            while i != to {
                v.push(*this.status_line.get(i));
                i = this.status_line.next(i);
            }
            v
        };

        // Look for the first curve in the vertical ordering that is also in the
        // left curves of the event.
        let mut end = self.status_line.next(sl_iter);
        while end != self.status_line.end() {
            if !contains(self, end) {
                break;
            }
            end = self.status_line.next(end);
        }

        if sl_iter == self.status_line.begin() {
            // In case the lowest subcurve in the status line is associated with the
            // current event, we have the range of (sorted) subcurves ready. We
            // associate this range with the event, so the curves are now sorted
            // according to their vertical positions immediately to the left of the
            // event.
            let v = collect(self, sl_iter, end);
            self.events[ce].replace_left_curves(&v);
            return;
        }

        // Go down from sl_iter and look for the lowest subcurve in the status line
        // that is associated with the current event.
        sl_iter = self.status_line.prev(sl_iter);
        while sl_iter != self.status_line.begin() {
            if !contains(self, sl_iter) {
                // Associate the sorted range of subcurves with the event.
                let from = self.status_line.next(sl_iter);
                let v = collect(self, from, end);
                self.events[ce].replace_left_curves(&v);
                return;
            }
            sl_iter = self.status_line.prev(sl_iter);
        }

        // Check if the subcurve associated with sl_iter is also associated with
        // the current event.
        if !contains(self, sl_iter) {
            let from = self.status_line.next(sl_iter);
            let v = collect(self, from, end);
            self.events[ce].replace_left_curves(&v);
        } else {
            let v = collect(self, sl_iter, end);
            self.events[ce].replace_left_curves(&v);
        }
    }

    /// No_intersection_surface_sweep_2_impl.h 718-768, `_push_event(pt, type, ps_x, ps_y, sc)` with
    /// both parameter spaces interior.
    pub(crate) fn _push_event(&mut self, pt: Point_2, type_: u8, sc: Option<ScId>) -> (EventId, bool) {
        // Look for the point in the event queue.
        let traits = self.traits;
        let events = &self.events;
        let pos = self.queue.partition_point(|&e| traits.compare_xy_2(&pt, &events[e].point) == LARGER);
        let exist = pos < self.queue.len() && traits.compare_xy_2(&pt, &events[self.queue[pos]].point) == EQUAL;
        let e;
        if !exist {
            // The point is not found in the event queue - create a new event and
            // insert it into the queue.
            e = self._allocate_event(pt, type_);
        } else {
            // The event associated with the given point already exists in the queue,
            // so we just have to update it.
            e = self.queue[pos];
            self.events[e].set_attribute(type_);
        }

        // If we are given a subcurve that the event represents one of its
        // endpoints, update the event and the subcurve records accordingly.
        // Note that this must be done before we actually insert the new event
        // into the event queue.
        self._add_curve(e, sc, type_);

        if !exist {
            // Insert the new event into the queue using the hint we got when we
            // looked for it.
            let traits = self.traits;
            let events = &self.events;
            let pt = &events[e].point;
            let pos = self.queue.partition_point(|&q| traits.compare_xy_2(pt, &events[q].point) == LARGER);
            self.queue.insert(pos, e);
        }
        (e, !exist)
    }

    /// No_intersection_surface_sweep_2_impl.h 688-698, `_allocate_event(pt, type, ps_x, ps_y)`.
    fn _allocate_event(&mut self, pt: Point_2, type_: u8) -> EventId {
        // Event* e = &*m_allocated_events.emplace(); e->init(pt, type, ps_x, ps_y);
        self.events.insert(Default_event::init(pt, type_))
    }
}
