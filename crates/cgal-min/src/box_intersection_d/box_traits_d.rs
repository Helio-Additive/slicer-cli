//! CGAL/Box_intersection_d/Box_traits_d.h (CGAL 5.4): the settings, the traits that read a box,
//! and `Predicate_traits_d`, the comparisons the segment tree is made of.

/// Box_traits_d.h:32, `enum Setting { COMPLETE, BIPARTITE }`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Setting {
    COMPLETE,
    BIPARTITE,
}

/// Box_traits_d.h:33, `enum Topology { HALF_OPEN, CLOSED }`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Topology {
    HALF_OPEN,
    CLOSED,
}

/// Box_traits_d.h:37-71, `Box_traits_d<BoxHandle>` (and its pointer specialisations): what the
/// algorithm reads of a box through the handle it sorts (`Box_parameter`, a `const Box*` in
/// libslic3r's calls). The number type is `double`.
pub trait Box_traits_d {
    type Box_parameter: Copy;
    /// Box_traits_d.h:42, `min_coord(b, dim)`
    fn min_coord(&self, b: Self::Box_parameter, dim: i32) -> f64;
    /// Box_traits_d.h:43, `max_coord(b, dim)`
    fn max_coord(&self, b: Self::Box_parameter, dim: i32) -> f64;
    /// Box_traits_d.h:44, `id(b)`
    fn id(&self, b: Self::Box_parameter) -> usize;
    /// Box_traits_d.h:45, `dimension()`
    fn dimension(&self) -> i32;
}

/// Box_traits_d.h:75-161, `Predicate_traits_d<BoxTraits, closed>`
pub struct Predicate_traits_d<'a, BT: Box_traits_d> {
    pub traits: &'a BT,
    pub closed: bool,
}

impl<'a, BT: Box_traits_d> Clone for Predicate_traits_d<'a, BT> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<'a, BT: Box_traits_d> Copy for Predicate_traits_d<'a, BT> {}

impl<'a, BT: Box_traits_d> Predicate_traits_d<'a, BT> {
    pub fn new(traits: &'a BT, closed: bool) -> Self {
        Predicate_traits_d { traits, closed }
    }

    pub fn min_coord(&self, b: BT::Box_parameter, dim: i32) -> f64 {
        self.traits.min_coord(b, dim)
    }

    pub fn max_coord(&self, b: BT::Box_parameter, dim: i32) -> f64 {
        self.traits.max_coord(b, dim)
    }

    pub fn id(&self, b: BT::Box_parameter) -> usize {
        self.traits.id(b)
    }

    pub fn dimension(&self) -> i32 {
        self.traits.dimension()
    }

    /// Box_traits_d.h:81-85, `hi_greater(hi, val)`: `hi >= val` for closed boxes, `hi > val` for
    /// half-open ones
    pub fn hi_greater(&self, hi: f64, val: f64) -> bool {
        if self.closed {
            hi >= val
        } else {
            hi > val
        }
    }

    /// Box_traits_d.h:87-96, `Compare(dim)`: `is_lo_less_lo(a, b, dim)`
    pub fn compare(&self, a: BT::Box_parameter, b: BT::Box_parameter, dim: i32) -> bool {
        self.is_lo_less_lo(a, b, dim)
    }

    /// Box_traits_d.h:98-106, `Lo_less(value, dim)(box)`: `min_coord(box, dim) < value`
    pub fn lo_less(&self, value: f64, dim: i32, b: BT::Box_parameter) -> bool {
        self.traits.min_coord(b, dim) < value
    }

    /// Box_traits_d.h:108-116, `Hi_greater(value, dim)(box)`: `hi_greater(max_coord(box, dim), value)`
    pub fn hi_greater_box(&self, value: f64, dim: i32, b: BT::Box_parameter) -> bool {
        self.hi_greater(self.traits.max_coord(b, dim), value)
    }

    /// Box_traits_d.h:119-128, `Spanning(lo, hi, dim)(box)`: `min_coord < lo && max_coord > hi`
    pub fn spanning(&self, lo: f64, hi: f64, dim: i32, b: BT::Box_parameter) -> bool {
        self.traits.min_coord(b, dim) < lo && self.traits.max_coord(b, dim) > hi
    }

    /// Box_traits_d.h:141-145, `is_lo_less_lo(a, b, dim)`: the low ends compared, ties broken by
    /// the ids
    pub fn is_lo_less_lo(&self, a: BT::Box_parameter, b: BT::Box_parameter, dim: i32) -> bool {
        let t = self.traits;
        t.min_coord(a, dim) < t.min_coord(b, dim) || (t.min_coord(a, dim) == t.min_coord(b, dim) && t.id(a) < t.id(b))
    }

    /// Box_traits_d.h:147-150, `is_lo_less_hi(a, b, dim)`: `hi_greater(max_coord(b), min_coord(a))`
    pub fn is_lo_less_hi(&self, a: BT::Box_parameter, b: BT::Box_parameter, dim: i32) -> bool {
        self.hi_greater(self.traits.max_coord(b, dim), self.traits.min_coord(a, dim))
    }

    /// Box_traits_d.h:151-153, `does_intersect(a, b, dim)`
    pub fn does_intersect(&self, a: BT::Box_parameter, b: BT::Box_parameter, dim: i32) -> bool {
        self.is_lo_less_hi(a, b, dim) && self.is_lo_less_hi(b, a, dim)
    }

    /// Box_traits_d.h:154-156, `contains_lo_point(a, b, dim)`
    pub fn contains_lo_point(&self, a: BT::Box_parameter, b: BT::Box_parameter, dim: i32) -> bool {
        self.is_lo_less_lo(a, b, dim) && self.is_lo_less_hi(b, a, dim)
    }
}
