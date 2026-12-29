//! CGAL/Box_intersection_d/box_limits.h (CGAL 5.4): the sentinels of the number type the boxes
//! use; libslic3r's boxes are `double` (self_intersections.h:248, Corefinement/intersection_impl.h:195).

/// box_limits.h:47-50, `box_limits<double>`
pub struct box_limits;

impl box_limits {
    /// box_limits.h:48, `inf()`: `-sup()`
    pub fn inf() -> f64 {
        -Self::sup()
    }

    /// box_limits.h:49, `sup()`: `numeric_limits<double>::max()`
    pub fn sup() -> f64 {
        f64::MAX
    }
}
