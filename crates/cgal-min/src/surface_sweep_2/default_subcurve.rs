//! Surface_sweep_2/Default_subcurve.h and No_overlap_subcurve.h (CGAL 5.4): the sweep's subcurve
//! with the overlap hierarchy. Subcurves live in the sweep's arena (`Vec<Default_subcurve>`); a
//! `Subcurve*` is an index into it. The input curves are the first indices (`m_subCurves`, one
//! array, so their pointer order is their index order); the overlap subcurves follow in the order
//! they are created.

use super::{EventId, ScId, SlIter};
use crate::arr_segment_traits_2::X_monotone_curve_2;
use std::collections::BTreeSet;

/// `Default_subcurve<Gt2, Event, Allocator>` (Default_subcurve.h 66-286 + No_overlap_subcurve.h 60-201).
#[derive(Debug, Clone)]
pub struct Default_subcurve {
    /// `this`
    pub(crate) id: ScId,
    /// No_overlap_subcurve_base::m_hint (`None` is `end()` or a singular iterator).
    pub(crate) hint: SlIter,
    /// m_left_event
    pub(crate) left_event: Option<EventId>,
    /// m_right_event
    pub(crate) right_event: Option<EventId>,
    /// No_overlap_subcurve::m_last_curve
    pub(crate) last_curve: X_monotone_curve_2,
    /// m_orig_subcurve1
    pub(crate) orig_subcurve1: Option<ScId>,
    /// m_orig_subcurve2
    pub(crate) orig_subcurve2: Option<ScId>,
    /// m_intersected (`Small_unordered_set<Self*, 8>`: only membership is read).
    pub(crate) intersected: BTreeSet<ScId>,
}

impl Default_subcurve {
    /// `init(curve)` on a copy of `m_masterSubcurve` (No_overlap_subcurve.h 183).
    pub(crate) fn new(id: ScId, curve: X_monotone_curve_2) -> Default_subcurve {
        Default_subcurve { id, hint: None, left_event: None, right_event: None, last_curve: curve, orig_subcurve1: None, orig_subcurve2: None, intersected: BTreeSet::new() }
    }

    /// No_overlap_subcurve.h 86-88, `is_start_point(event)`.
    pub fn is_start_point(&self, event: EventId) -> bool {
        self.left_event == Some(event)
    }

    /// No_overlap_subcurve.h 92-94, `is_end_point(event)`.
    pub fn is_end_point(&self, event: EventId) -> bool {
        self.right_event == Some(event)
    }

    /// `this`.
    pub fn id(&self) -> ScId {
        self.id
    }

    /// No_overlap_subcurve.h 189, `last_curve()`.
    pub fn last_curve(&self) -> &X_monotone_curve_2 {
        &self.last_curve
    }

    /// Default_subcurve.h 116, `intersection_exists(other)`: `!m_intersected.insert(other)`.
    pub fn intersection_exists(&mut self, other: ScId) -> bool {
        !self.intersected.insert(other)
    }
}

/// The hierarchy queries need the whole arena; they are free functions over it with `this`.
impl Default_subcurve {
    /// Default_subcurve.h 125-137, `all_leaves(oi)`.
    pub fn all_leaves(scs: &[Default_subcurve], this: ScId, oi: &mut Vec<ScId>) {
        let s = &scs[this];
        match (s.orig_subcurve1, s.orig_subcurve2) {
            (Some(o1), Some(o2)) => {
                Default_subcurve::all_leaves(scs, o1, oi);
                Default_subcurve::all_leaves(scs, o2, oi);
            }
            _ => oi.push(this),
        }
    }

    /// Default_subcurve.h 141-147, `is_inner_node(s)`.
    pub fn is_inner_node(scs: &[Default_subcurve], this: ScId, s: ScId) -> bool {
        if this == s {
            return true;
        }
        match (scs[this].orig_subcurve1, scs[this].orig_subcurve2) {
            (Some(o1), Some(o2)) => Default_subcurve::is_inner_node(scs, o1, s) || Default_subcurve::is_inner_node(scs, o2, s),
            _ => false,
        }
    }

    /// Default_subcurve.h 151-156, `is_leaf(s)`.
    pub fn is_leaf(scs: &[Default_subcurve], this: ScId, s: ScId) -> bool {
        match (scs[this].orig_subcurve1, scs[this].orig_subcurve2) {
            (Some(o1), Some(o2)) => Default_subcurve::is_leaf(scs, o1, s) || Default_subcurve::is_leaf(scs, o2, s),
            _ => this == s,
        }
    }

    /// Default_subcurve.h 161-175, `are_all_leaves_contained(other)`.
    pub fn are_all_leaves_contained(scs: &[Default_subcurve], this: ScId, other: ScId) -> bool {
        let mut v = Vec::new();
        Default_subcurve::all_leaves(scs, this, &mut v);
        let leaves_of_this: BTreeSet<ScId> = v.into_iter().collect();
        let mut leaves_of_other = Vec::new();
        Default_subcurve::all_leaves(scs, other, &mut leaves_of_other);
        if leaves_of_other.len() > leaves_of_this.len() {
            return false;
        }
        for it in &leaves_of_other {
            if !leaves_of_this.contains(it) {
                return false;
            }
        }
        true
    }

    /// Default_subcurve.h 178-200, `has_same_leaves(s)`.
    pub fn has_same_leaves(scs: &[Default_subcurve], this: ScId, s: ScId) -> bool {
        let mut my_leaves = Vec::new();
        let mut other_leaves = Vec::new();
        Default_subcurve::all_leaves(scs, this, &mut my_leaves);
        Default_subcurve::all_leaves(scs, s, &mut other_leaves);
        my_leaves.iter().all(|x| other_leaves.contains(x)) && other_leaves.iter().all(|x| my_leaves.contains(x))
    }

    /// Default_subcurve.h 205-228, `has_same_leaves(s1, s2)`.
    pub fn has_same_leaves2(scs: &[Default_subcurve], this: ScId, s1: ScId, s2: ScId) -> bool {
        let mut my_leaves = Vec::new();
        let mut other_leaves = Vec::new();
        Default_subcurve::all_leaves(scs, this, &mut my_leaves);
        Default_subcurve::all_leaves(scs, s1, &mut other_leaves);
        Default_subcurve::all_leaves(scs, s2, &mut other_leaves);
        my_leaves.iter().all(|x| other_leaves.contains(x)) && other_leaves.iter().all(|x| my_leaves.contains(x))
    }

    /// Default_subcurve.h 231-246, `has_common_leaf(s)`.
    pub fn has_common_leaf(scs: &[Default_subcurve], this: ScId, s: ScId) -> bool {
        let mut my_leaves = Vec::new();
        let mut other_leaves = Vec::new();
        Default_subcurve::all_leaves(scs, this, &mut my_leaves);
        Default_subcurve::all_leaves(scs, s, &mut other_leaves);
        my_leaves.iter().any(|x| other_leaves.contains(x))
    }

    /// Default_subcurve.h 279-285, `number_of_original_curves()`.
    pub fn number_of_original_curves(scs: &[Default_subcurve], this: ScId) -> u32 {
        match (scs[this].orig_subcurve1, scs[this].orig_subcurve2) {
            (Some(o1), Some(o2)) => Default_subcurve::number_of_original_curves(scs, o1) + Default_subcurve::number_of_original_curves(scs, o2),
            _ => 1,
        }
    }
}
