//! CGAL/Bbox_2.h (CGAL 5.4): the box `Constrained_triangulation_2`'s intersection snaps with.

use crate::exact_predicates_inexact_constructions_kernel::Point_2;

/// Bbox_2.h:31-74, `class Bbox_2`: xmin, ymin, xmax, ymax
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Bbox_2 {
    pub rep: [f64; 4],
}

/// boost/math/special_functions/next.hpp `float_advance(x, n)`: n ulps up (down when negative),
/// through zero and the subnormals as `nextafter` steps.
fn float_advance(mut x: f64, n: i32) -> f64 {
    if n > 0 {
        for _ in 0..n {
            x = x.next_up();
        }
    } else {
        for _ in 0..(-n) {
            x = x.next_down();
        }
    }
    x
}

impl Bbox_2 {
    /// Cartesian/function_objects.h `Construct_bbox_2` of a point of doubles: `to_interval` of each
    /// coordinate, the point itself.
    pub fn of_point(p: &Point_2) -> Self {
        Bbox_2 { rep: [p.x, p.y, p.x, p.y] }
    }
    pub fn xmin(&self) -> f64 {
        self.rep[0]
    }
    pub fn ymin(&self) -> f64 {
        self.rep[1]
    }
    pub fn xmax(&self) -> f64 {
        self.rep[2]
    }
    pub fn ymax(&self) -> f64 {
        self.rep[3]
    }
    /// Bbox_2.h:162-170, `dilate(dist)`: each bound `dist` ulps outwards (boost::math::float_advance).
    pub fn dilate(&mut self, dist: i32) {
        self.rep[0] = float_advance(self.rep[0], -dist);
        self.rep[1] = float_advance(self.rep[1], -dist);
        self.rep[2] = float_advance(self.rep[2], dist);
        self.rep[3] = float_advance(self.rep[3], dist);
    }
}

/// Bbox_2.h:172-184, `do_overlap(bb1, bb2)`
pub fn do_overlap(bb1: &Bbox_2, bb2: &Bbox_2) -> bool {
    // check for emptiness ??
    if bb1.xmax() < bb2.xmin() || bb2.xmax() < bb1.xmin() {
        return false;
    }
    if bb1.ymax() < bb2.ymin() || bb2.ymax() < bb1.ymin() {
        return false;
    }
    true
}
