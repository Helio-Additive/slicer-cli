//! Surface_sweep_2/Surface_sweep_2_impl.h (CGAL 5.4): the members `Surface_sweep_2` overrides or
//! adds to the base sweep (intersections and overlaps), for curve ends in the interior.

use super::default_event_base::{DEFAULT, LEFT_END};
use super::default_subcurve::Default_subcurve;
use super::{EventId, ScId, Surface_sweep_2};
use crate::arr_segment_traits_2::{Intersection_result, Multiplicity, X_monotone_curve_2};
use crate::exact_predicates_exact_constructions_kernel::Point_2;
use crate::r#enum::LARGER;
use std::collections::BTreeMap;

impl<'a, V: super::Default_visitor_base> Surface_sweep_2<'a, V> {
    /// Surface_sweep_2_impl.h 41-60, `_complete_sweep()`: frees the subcurves (nothing to do here).
    pub(crate) fn _complete_sweep(&mut self) {
        self.overlap_sub_curves.clear();
    }

    /// Surface_sweep_2_impl.h 66-182, `_handle_left_curves()`.
    pub(crate) fn _handle_left_curves(&mut self) {
        // Handling overlapping curves on the right of the current event
        self._handle_overlaps_in_right_curves();

        self.is_event_on_above = false;
        let ce = self.cur();

        if !self.events[ce].has_left_curves() {
            // In case the current event has no left subcurves associated with it, we
            // have to locate a place for it in the status line.
            self._handle_event_without_left_curves();

            if self.is_event_on_above {
                // The current event is on the interior of existing curve on the
                // status line. Since the event has no left subcurves, we should
                // split the curve.
                let sc = *self.status_line.get(self.status_line_insert_hint);

                if !self.events[ce].has_right_curves() {
                    // The event is an isolated point.
                    if self.events[ce].is_query() {
                        // In case of a query point, just notify the visitor about it.
                        self.is_event_on_above = true;
                        self.visitor.before_handle_event(ce);
                        return;
                    }

                    // In case of an isolated action point, mark the point at a "weak"
                    // intersection.
                    debug_assert!(self.events[ce].is_action());
                    self.events[ce].set_weak_intersection();
                    self.visitor.update_event_subcurve(ce, sc);
                    // add the curve to the left of the current event (to be split)
                    self.events[ce].add_curve_to_left(&self.sub_curves, sc);
                    self.events[ce].push_back_curve_to_right(sc);
                } else {
                    // In case the event also has right curves associated with it, add
                    // the curve on which it lies as a left curve and also as a right
                    // curve and compute the intersection of the new right curve with
                    // its neighbors.
                    self.events[ce].push_back_curve_to_left(sc);
                    self.events[ce].set_weak_intersection();
                    self.visitor.update_event_subcurve(ce, sc);
                    self._add_curve_to_right(ce, sc);
                }
            } else {
                // The event is not located on any subcurve.
                self.visitor.before_handle_event(ce);
                return;
            }
        }

        // Use the status line to sort all left subcurves incident to the current
        // event (no geometric comparisons are needed).
        self._sort_left_curves();
        self.visitor.before_handle_event(ce);

        // Remove all left subcurves from the status line, and inform the visitor
        // that we are done handling these subcurves.
        let mut remove_for_good = false;

        let mut left_iter = 0usize;
        while left_iter < self.events[ce].left_curves.len() {
            let left_curve = self.events[ce].left_curves[left_iter];

            if self.sub_curves[left_curve].right_event == Some(ce) {
                // The subcurve ends at the current event point, and it should be removed
                // from the status line for good.
                remove_for_good = true;
                self.visitor.add_subcurve(left_curve);
            } else {
                // The subcurve does not end at the current event point, so we split it
                // there and inform the visitor on the part of the curve that we are done with.
                let (_sub_cv1, sub_cv2) = self.traits.split_2(&self.sub_curves[left_curve].last_curve, &self.events[ce].point);
                self.visitor.add_subcurve(left_curve);
                self.sub_curves[left_curve].last_curve = sub_cv2;
            }
            left_iter += 1;

            // Remove the curve from the status line.
            self._remove_curve_from_status_line(left_curve, remove_for_good);
        }
    }

    /// Surface_sweep_2_impl.h 187-208, `_clip_non_active_curve_at_current_event(subcurve)`.
    fn _clip_non_active_curve_at_current_event(&mut self, subcurve: ScId) {
        // an active curve does not need to be split
        if self.sub_curves[subcurve].hint.is_some() {
            return;
        }

        let ce = self.cur();
        // an inactive curve must be split
        if !self.sub_curves[subcurve].is_start_point(ce) {
            let (_sub_cv1, sub_cv2) = self.traits.split_2(&self.sub_curves[subcurve].last_curve, &self.events[ce].point);
            self.sub_curves[subcurve].last_curve = sub_cv2;

            self.events[ce].set_weak_intersection();
            self.visitor.update_event_subcurve(ce, subcurve);
        }
    }

    /// Surface_sweep_2_impl.h 213-293, `_handle_overlaps_in_right_curves()`.
    fn _handle_overlaps_in_right_curves(&mut self) {
        let ce = self.cur();
        let subcurve_pairs = self.events[ce].overlaps_on_right.clone();

        if !subcurve_pairs.is_empty() {
            let nb_p = subcurve_pairs.len();

            // std::map<Subcurve*, std::vector<Subcurve*>> (see the module comment on its order).
            let mut tests_per_subcurve_on_right: BTreeMap<ScId, Vec<ScId>> = BTreeMap::new();
            for i in 0..nb_p {
                tests_per_subcurve_on_right.entry(subcurve_pairs[i].0).or_default().push(subcurve_pairs[i].1);
            }

            for (first, mut second) in tests_per_subcurve_on_right {
                let mut nbc = second.len();
                if nbc > 1 {
                    // remove possible duplicates
                    second.sort();
                    second.dedup();
                    nbc = second.len();
                }

                // clip curves to the left of the current event
                self._clip_non_active_curve_at_current_event(second[0]);

                if nbc == 1 {
                    self._intersect(second[0], first, Some(ce));
                } else {
                    let next_after = self.events[ce].get_curve_after_on_right(&self.sub_curves, first);
                    for i in 0..nbc {
                        let prev = self.events[ce].right_prev(next_after);
                        let prev_sc = self.events[ce].right_at(prev);
                        self._intersect(second[i], prev_sc, Some(ce));
                    }
                }
            }
        }

        // clip curves to the left of the current event
        let mut it = self.events[ce].right_curves.first().map(|e| e.0);
        while let Some(n) = it {
            let sc = self.events[ce].right_at(Some(n));
            self._clip_non_active_curve_at_current_event(sc);
            let ev = &self.events[ce];
            let p = ev.right_curves.iter().position(|e| e.0 == n).expect("a live right-curve iterator");
            it = ev.right_curves.get(p + 1).map(|e| e.0);
        }
    }

    fn right_next(&self, e: EventId, n: u32) -> Option<u32> {
        let ev = &self.events[e];
        let p = ev.right_curves.iter().position(|x| x.0 == n).expect("a live right-curve iterator");
        ev.right_curves.get(p + 1).map(|x| x.0)
    }

    /// Surface_sweep_2_impl.h 299-366, `_handle_right_curves()`.
    pub(crate) fn _handle_right_curves(&mut self) {
        let ce = self.cur();
        if !self.events[ce].has_right_curves() {
            return;
        }

        // Loop over the curves to the right of the status line and handle them:
        // - If we are at the beginning of the curve, we insert it to the status
        //   line, then we look if it intersects any of its neighbors.
        // - If we are at an intersection point between two curves, we add them
        //   to the status line and attempt to intersect them with their neighbors
        // - We also check to see if the two intersect again to the right of the
        //   point.
        let mut current_one = self.events[ce].right_curves[0].0;
        let sc = self.events[ce].right_at(Some(current_one));
        let mut sl_iter = self.status_line.insert_before(self.status_line_insert_hint, sc);
        self.sub_curves[sc].hint = Some(sl_iter);

        if Some(sl_iter) != self.status_line.begin() {
            let prev = self.status_line.prev(Some(sl_iter));
            let (a, b) = (*self.status_line.get(prev), *self.status_line.get(Some(sl_iter)));
            self._intersect(a, b, None);
        }

        let mut prev_one = current_one;
        let mut next = self.right_next(ce, current_one);
        while let Some(n) = next {
            current_one = n;
            let sc = self.events[ce].right_at(Some(current_one));
            sl_iter = self.status_line.insert_before(self.status_line_insert_hint, sc);
            self.sub_curves[sc].hint = Some(sl_iter);

            // If the two curves used to be neighbours before, we do not need to
            // intersect them again.
            let cur_sc = self.events[ce].right_at(Some(current_one));
            let prev_sc = self.events[ce].right_at(Some(prev_one));
            if !self.events[ce].are_left_neighbours(cur_sc, prev_sc) {
                self._intersect(prev_sc, cur_sc, None);
            }

            prev_one = current_one;
            next = self.right_next(ce, current_one);
        }

        // Intersect the uppermost curve with its upper neighbour.
        let after = self.status_line.next(Some(sl_iter));
        if after != self.status_line.end() {
            let prev_sc = self.events[ce].right_at(Some(prev_one));
            let up = *self.status_line.get(after);
            self._intersect(prev_sc, up, None);
        }
    }

    /// Surface_sweep_2_impl.h 372-450, `_add_curve_to_right(event, curve)`.
    pub(crate) fn _add_curve_to_right(&mut self, event: EventId, curve: ScId) -> bool {
        let mut i = 0usize;
        while i < self.events[event].right_curves.len() {
            let (node, iter_sc) = self.events[event].right_curves[i];
            if iter_sc == curve {
                return false;
            }

            if Default_subcurve::are_all_leaves_contained(&self.sub_curves, iter_sc, curve) {
                if self.sub_curves[iter_sc].right_event != self.sub_curves[curve].right_event {
                    let re = self.sub_curves[iter_sc].right_event.expect("a right event");
                    self._add_curve_to_right(re, curve); // WARNING recursive
                } else {
                    let re = self.sub_curves[iter_sc].right_event.expect("a right event");
                    self.events[re].remove_curve_from_left(curve);
                }
                return false;
            }

            if Default_subcurve::are_all_leaves_contained(&self.sub_curves, curve, iter_sc) {
                if self.sub_curves[iter_sc].right_event != self.sub_curves[curve].right_event {
                    let re = self.sub_curves[curve].right_event.expect("a right event");
                    self._add_curve_to_right(re, iter_sc); // WARNING recursive
                } else {
                    let re = self.sub_curves[iter_sc].right_event.expect("a right event");
                    self.events[re].remove_curve_from_left(iter_sc);
                }

                // replace the current curve with the new one.
                let ev = &mut self.events[event];
                let p = ev.right_curves.iter().position(|x| x.0 == node).expect("a live right-curve iterator");
                ev.right_curves[p].1 = curve;
                return false;
            }
            i += 1;
        }

        let (overlap, it) = self.events[event].add_curve_to_right(&self.sub_curves, curve, self.traits);

        if !overlap {
            return false;
        }

        // a new overlap needs to be computed
        let existing = self.events[event].right_at(it);
        if Some(event) != self.current_event {
            self.events[event].overlaps_on_right.push((existing, curve));
        } else {
            self._intersect(curve, existing, Some(event));
        }

        true
    }

    /// Surface_sweep_2_impl.h 456-497, `_remove_curve_from_status_line(leftCurve, remove_for_good)`.
    fn _remove_curve_from_status_line(&mut self, left_curve: ScId, remove_for_good: bool) {
        let sliter = self.sub_curves[left_curve].hint;
        self.status_line_insert_hint = self.status_line.next(sliter);
        self.sub_curves[left_curve].hint = self.status_line.end();

        let sliter = sliter.expect("a curve in the status line");
        if !remove_for_good {
            // the subcurve is not removed for good, so we do not need to intersect
            // its neighbors after its removal.
            self.status_line.erase(sliter);
            return;
        }

        // The subcurve is removed for good from the status line. We need
        // therefore to intersect its two neighbors that are now becoming adjacent
        // to each other.
        let last_one = self.status_line.prev(self.status_line.end());

        if Some(sliter) != self.status_line.begin() && Some(sliter) != last_one {
            let prev = self.status_line.prev(Some(sliter));
            let next = self.status_line.next(Some(sliter));

            // intersect *next with *prev
            let (a, b) = (*self.status_line.get(prev), *self.status_line.get(next));
            self._intersect(a, b, None);
        }
        self.status_line.erase(sliter);
    }

    /// Surface_sweep_2_impl.h 502-769, `_intersect(c1, c2, event_for_overlap)`.
    pub(crate) fn _intersect(&mut self, mut c1: ScId, mut c2: ScId, event_for_overlap: Option<EventId>) {
        debug_assert!(c1 != c2);

        // look up for (c1,c2) in the table and insert if doesnt exist
        let exists = if c1 < c2 { self.sub_curves[c1].intersection_exists(c2) } else { self.sub_curves[c2].intersection_exists(c1) };
        if exists {
            return; //the curves have already been checked for intersection
        }

        // handle overlapping curves with common ancesters
        let mut all_leaves_diff: Vec<ScId> = Vec::new();
        let mut first_parent: Option<ScId> = None;
        if self.sub_curves[c1].orig_subcurve1.is_some() || self.sub_curves[c2].orig_subcurve2.is_some() {
            let mut fp = c1;
            let mut second_parent = c2;

            let mut all_leaves_first = Vec::new();
            let mut all_leaves_second = Vec::new();
            Default_subcurve::all_leaves(&self.sub_curves, fp, &mut all_leaves_first);
            Default_subcurve::all_leaves(&self.sub_curves, second_parent, &mut all_leaves_second);
            if all_leaves_second.len() > all_leaves_first.len() {
                std::mem::swap(&mut fp, &mut second_parent);
                std::mem::swap(&mut all_leaves_first, &mut all_leaves_second);
            }

            all_leaves_first.sort();
            all_leaves_second.sort();

            // std::set_difference(second, first)
            let mut j = 0usize;
            for &x in &all_leaves_second {
                while j < all_leaves_first.len() && all_leaves_first[j] < x {
                    j += 1;
                }
                if j < all_leaves_first.len() && all_leaves_first[j] == x {
                    j += 1;
                } else {
                    all_leaves_diff.push(x);
                }
            }
            first_parent = Some(fp);

            if all_leaves_second.len() == all_leaves_diff.len() {
                all_leaves_diff.clear(); // clear so that it is not used by _create_overlapping_curve()
            } else if all_leaves_diff.is_empty() {
                // first_parent contains all the leaves of second_parent (second_parent is a duplicate)
                let left_event = self.sub_curves[fp].left_event.expect("a left event");
                let right_event = self.sub_curves[fp].right_event.expect("a right event");

                if !self.sub_curves[second_parent].is_start_point(left_event) {
                    self.events[left_event].add_curve_to_left(&self.sub_curves, second_parent);
                } else {
                    self.events[left_event].remove_curve_from_right(&self.sub_curves, second_parent);
                }

                if self.sub_curves[second_parent].is_end_point(right_event) {
                    self.events[right_event].remove_curve_from_left(second_parent);
                } else {
                    self._add_curve_to_right(right_event, second_parent);
                }

                self.events[right_event].add_curve_to_left(&self.sub_curves, fp);
                self._add_curve_to_right(left_event, fp);

                self.visitor.found_overlap(c1, c2, fp);

                return;
            } else {
                // create an overlapping curve
                let mut xc = self.sub_curves[fp].last_curve.clone();
                for &sc_it in &all_leaves_diff {
                    // TODO: this is nasty, we must not use this object but the original
                    // subcurve instead
                    let mut xections = Vec::new();
                    self.traits.intersect_2(&xc, &self.sub_curves[sc_it].last_curve, &mut xections);
                    // CGAL_assertion(xections.size() == 1)
                    xc = match xections.into_iter().next() {
                        Some(Intersection_result::Curve(c)) => c,
                        _ => panic!("Surface_sweep_2_impl.h 564: the leaves of an overlap overlap"),
                    };
                }

                self._create_overlapping_curve(xc, &mut c1, &mut c2, &all_leaves_diff, first_parent, event_for_overlap);
                return;
            }
        }

        let mut x_objects: Vec<Intersection_result> = Vec::new();
        self.traits.intersect_2(&self.sub_curves[c1].last_curve, &self.sub_curves[c2].last_curve, &mut x_objects);

        let mut vi = 0usize;
        let mut vi_end = x_objects.len();
        if vi == vi_end {
            return; // no intersection at all
        }

        // The two subcurves may start at the same point; the boundary case of that test
        // (582-595) needs an end on the boundary, which a segment does not have.

        // If both subcurves have a common right-event, and the last intersection
        // object is a point, we can ignore last intersection (it is the common
        // right endpoint).
        if self.sub_curves[c1].right_event == self.sub_curves[c2].right_event {
            let vi_last = vi_end - 1;
            if let Intersection_result::Point(..) = x_objects[vi_last] {
                vi_end -= 1;
            }
        }
        // else: the boundary case of the common right end (620-640) does not arise.

        // Skip the first intersection point if it is not to the right of the
        // current event.
        if vi != vi_end {
            if let Intersection_result::Point(p, _) = &x_objects[vi] {
                let ce = self.cur();
                if self.traits.compare_xy_2(p, &self.events[ce].point) != LARGER {
                    vi += 1;
                }
            }
        }

        let mut first_i = true;
        while vi != vi_end {
            match x_objects[vi].clone() {
                Intersection_result::Point(xp, multiplicity) => {
                    self._create_intersection_point(xp, multiplicity, &mut c1, &mut c2);
                }
                Intersection_result::Curve(icv) => {
                    // CGAL_assertion(xp_point == nullptr)
                    self._create_overlapping_curve(icv, &mut c1, &mut c2, &all_leaves_diff, first_parent, if first_i { event_for_overlap } else { None });
                }
            }
            first_i = false;
            vi += 1;
        }
    }

    /// Surface_sweep_2_impl.h 775-871, `_create_intersection_point(xp, multiplicity, c1, c2)`.
    fn _create_intersection_point(&mut self, xp: Point_2, multiplicity: Multiplicity, c1: &mut ScId, c2: &mut ScId) {
        // insert the event and check if an event at this point already exists.
        let (e, is_new) = self._push_event(xp, DEFAULT, None);
        if is_new {
            // a new event is created, which indicates that the intersection point
            // cannot be one of the end-points of two curves
            self.events[e].set_intersection();

            self.visitor.update_event_intersection(e, *c1, *c2, true);
            self.events[e].push_back_curve_to_left(*c1);
            self.events[e].push_back_curve_to_left(*c2);

            // Act according to the multiplicity:
            if multiplicity == 0 {
                // The multiplicity of the intersection point is unknown or undefined:
                self._add_curve_to_right(e, *c1);
                self._add_curve_to_right(e, *c2);
                if self.events[e].is_right_curve_bigger(&self.sub_curves, *c1, *c2, self.traits) {
                    std::mem::swap(c1, c2);
                }
            } else {
                if (multiplicity % 2) == 1 {
                    // The mutliplicity of the intersection point is odd: Swap their
                    // order to the right of this point.
                    std::mem::swap(c1, c2);
                    self.events[e].add_curve_pair_to_right(*c1, *c2);
                } else {
                    // The mutliplicity of the intersection point is even, so they
                    // maintain their order to the right of this point.
                    self.events[e].add_curve_pair_to_right(*c1, *c2);
                }
            }
        } else {
            // The event already exists, so we need to update it accordingly
            if Some(e) == self.current_event {
                // it can happen when c1 starts at the interior of c2 (or the opposite)
                return;
            }

            if !self.sub_curves[*c1].is_start_point(e) {
                self.events[e].add_curve_to_left(&self.sub_curves, *c1);
            }
            if !self.sub_curves[*c2].is_start_point(e) {
                self.events[e].add_curve_to_left(&self.sub_curves, *c2);
            }

            if !self.sub_curves[*c1].is_end_point(e) && !self.sub_curves[*c2].is_end_point(e) {
                self._add_curve_to_right(e, *c1);
                self._add_curve_to_right(e, *c2);
                self.events[e].set_intersection();
                self.visitor.update_event_intersection(e, *c1, *c2, false);

                if multiplicity == 0 {
                    if self.events[e].is_right_curve_bigger(&self.sub_curves, *c1, *c2, self.traits) {
                        std::mem::swap(c1, c2);
                    }
                } else {
                    if multiplicity % 2 == 1 {
                        std::mem::swap(c1, c2);
                    }
                }
            } else {
                if !self.sub_curves[*c1].is_end_point(e) && self.sub_curves[*c2].is_end_point(e) {
                    self._add_curve_to_right(e, *c1);
                    self.events[e].set_weak_intersection();
                    self.visitor.update_event_subcurve(e, *c1);
                } else {
                    if self.sub_curves[*c1].is_end_point(e) && !self.sub_curves[*c2].is_end_point(e) {
                        self._add_curve_to_right(e, *c2);
                        self.events[e].set_weak_intersection();
                        self.visitor.update_event_subcurve(e, *c2);
                    }
                }
            }
        }
    }

    /// Surface_sweep_2_impl.h 877-1044, `_create_overlapping_curve(overlap_cv, c1, c2, all_leaves_diff, first_parent, event_on_overlap)`.
    fn _create_overlapping_curve(
        &mut self,
        overlap_cv: X_monotone_curve_2,
        c1: &mut ScId,
        c2: &mut ScId,
        all_leaves_diff: &[ScId],
        first_parent: Option<ScId>,
        event_on_overlap: Option<EventId>,
    ) {
        // An overlap occurs:
        let left_event = match event_on_overlap {
            Some(ev) => ev,
            None => {
                // Get the left end of overlap_cv (in the interior here).
                let left_end = self.traits.construct_min_vertex_2(&overlap_cv).clone();
                self._push_event(left_end, DEFAULT, None).0
            }
        };

        // Get the right end of overlap_cv (in the interior here).
        let right_end = self.traits.construct_max_vertex_2(&overlap_cv).clone();
        let right_event = self._push_event(right_end, DEFAULT, None).0;

        if !self.sub_curves[*c1].is_start_point(left_event) {
            // here we do not add a curve on the left if there wasn't a curve before
            // it happens when the overlap starts at the event point (left of the curves
            // are processed when the overlap is discovered)
            if !self.sub_curves[*c2].is_start_point(left_event) || self.events[left_event].has_left_curves() {
                self.events[left_event].add_curve_to_left(&self.sub_curves, *c1);
            }
        } else {
            self.events[left_event].remove_curve_from_right(&self.sub_curves, *c1);
        }

        if !self.sub_curves[*c2].is_start_point(left_event) {
            if !self.sub_curves[*c1].is_start_point(left_event) || self.events[left_event].has_left_curves() {
                self.events[left_event].add_curve_to_left(&self.sub_curves, *c2);
            }
        } else {
            self.events[left_event].remove_curve_from_right(&self.sub_curves, *c2);
        }

        // Allocate a new Subcurve for the overlap
        let mut overlap_sc: Option<ScId> = None;
        if all_leaves_diff.is_empty() {
            // first check that an equivalent curve is not already in left_event
            for &(_, it) in &self.events[left_event].right_curves {
                if Default_subcurve::has_same_leaves2(&self.sub_curves, it, *c1, *c2) {
                    overlap_sc = Some(it);
                    break;
                }
            }

            if overlap_sc.is_none() {
                let id = self.sub_curves.len();
                let mut sc = Default_subcurve::new(id, overlap_cv.clone());
                sc.hint = self.status_line.end();
                sc.left_event = Some(left_event);
                sc.right_event = Some(right_event);
                sc.orig_subcurve1 = Some(*c1);
                sc.orig_subcurve2 = Some(*c2);
                self.sub_curves.push(sc);
                self.overlap_sub_curves.push(id);
                overlap_sc = Some(id);
            }
        } else {
            let mut fp = first_parent.expect("a first parent");
            for &sc_it in all_leaves_diff {
                let id = self.sub_curves.len();
                let mut sc = Default_subcurve::new(id, overlap_cv.clone());
                sc.hint = self.status_line.end();
                sc.left_event = Some(left_event);
                sc.right_event = Some(right_event);
                sc.orig_subcurve1 = Some(fp);
                sc.orig_subcurve2 = Some(sc_it);
                self.sub_curves.push(sc);
                self.overlap_sub_curves.push(id);
                fp = id;
                overlap_sc = Some(id);
            }
        }
        let overlap_sc = overlap_sc.expect("an overlap subcurve");

        // Set the event attribute
        self.events[left_event].set_overlap();

        // Remove curves from the left curves of the right end and add them on the
        // right otherwise
        if self.sub_curves[*c1].is_end_point(right_event) {
            self.events[right_event].remove_curve_from_left(*c1);
        } else {
            self._add_curve_to_right(right_event, *c1);
        }

        if self.sub_curves[*c2].is_end_point(right_event) {
            self.events[right_event].remove_curve_from_left(*c2);
        } else {
            self._add_curve_to_right(right_event, *c2);
        }

        // add the overlapping curve kept of the right of the left end
        self.events[right_event].add_curve_to_left(&self.sub_curves, overlap_sc);
        self._add_curve_to_right(left_event, overlap_sc);

        self.visitor.found_overlap(*c1, *c2, overlap_sc);

        // Swap c1 and c2 if needed
        if !self.sub_curves[*c1].is_end_point(right_event) && !self.sub_curves[*c2].is_end_point(right_event) {
            if self.events[right_event].is_right_curve_bigger(&self.sub_curves, *c1, *c2, self.traits) {
                std::mem::swap(c1, c2);
            }
        }
    }

    /// Surface_sweep_2_impl.h 1050-1065, `_add_curve(e, sc, type)`.
    pub(crate) fn _add_curve(&mut self, e: EventId, sc: Option<ScId>, type_: u8) {
        let sc = match sc {
            None => return,
            Some(s) => s,
        };

        if type_ == LEFT_END {
            self.sub_curves[sc].left_event = Some(e);
            self._add_curve_to_right(e, sc);
            return;
        }

        // CGAL_assertion(type == Event::RIGHT_END)
        self.sub_curves[sc].right_event = Some(e);
        self.events[e].add_curve_to_left(&self.sub_curves, sc);
    }
}
