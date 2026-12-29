//! CGAL/Intersections_2/Segment_2_Segment_2.h (CGAL 5.4) for Epick: `do_intersect_with_info` and
//! `Segment_2_Segment_2_pair::intersection_type()` / `intersection()`, the filtered predicates of
//! Epick for the decisions and double arithmetic for the point.

use crate::exact_predicates_inexact_constructions_kernel::{compare_xy_2, orientation_2, Point_2};
use crate::r#enum::{COLLINEAR, EQUAL, LARGER, LEFT_TURN, RIGHT_TURN, SMALLER};

/// Segment_2_Segment_2.h:41-61, `struct S2S2_inter_info`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct S2S2_inter_info {
    pub inter: bool,
    pub dim: bool,
    pub pt_ids: [i32; 2],
}

impl S2S2_inter_info {
    fn b(inter: bool) -> Self {
        S2S2_inter_info { inter, dim: false, pt_ids: [-1, -1] }
    }
    fn id(id: i32) -> Self {
        S2S2_inter_info { inter: true, dim: false, pt_ids: [id, -1] }
    }
    fn ids(id1: i32, id2: i32) -> Self {
        S2S2_inter_info { inter: true, dim: true, pt_ids: [id1, id2] }
    }
}

fn less_xy(p: &Point_2, q: &Point_2) -> bool {
    compare_xy_2(p, q) == SMALLER
}

fn collinear(p: &Point_2, q: &Point_2, r: &Point_2) -> bool {
    orientation_2(p, q, r) == COLLINEAR
}

/// Segment_2_Segment_2.h:74-117, `seg_seg_do_intersect_crossing(p1, p2, p3, p4, i1, i2, i3, i4, k, extra_test)`
#[allow(clippy::too_many_arguments)]
pub fn seg_seg_do_intersect_crossing(p1: &Point_2, p2: &Point_2, p3: &Point_2, p4: &Point_2, _i1: i32, i2: i32, i3: i32, _i4: i32, extra_test: bool) -> S2S2_inter_info {
    let o = orientation_2(p1, p2, p3);
    if o == LEFT_TURN {
        let o2 = orientation_2(p3, p4, p2);
        if o2 == COLLINEAR {
            S2S2_inter_info::id(i2)
        } else if o2 == RIGHT_TURN {
            S2S2_inter_info::b(false)
        } else {
            S2S2_inter_info::b(true)
        }
    } else if o == RIGHT_TURN {
        let o2 = orientation_2(p3, p4, p2);
        if o2 == COLLINEAR {
            S2S2_inter_info::id(i2)
        } else if o2 == RIGHT_TURN {
            S2S2_inter_info::b(true)
        } else {
            S2S2_inter_info::b(false)
        }
    } else {
        if extra_test && collinear(p3, p4, p2) {
            return S2S2_inter_info::ids(i3, i2);
        }
        S2S2_inter_info::id(i3)
    }
}

/// Segment_2_Segment_2.h:135-178, `seg_seg_do_intersect_contained(p1, p2, p3, p4, i1, i2, i3, i4, k, extra_test)`
#[allow(clippy::too_many_arguments)]
pub fn seg_seg_do_intersect_contained(p1: &Point_2, p2: &Point_2, p3: &Point_2, p4: &Point_2, _i1: i32, _i2: i32, i3: i32, i4: i32, extra_test: bool) -> S2S2_inter_info {
    let o = orientation_2(p1, p2, p3);
    if o == LEFT_TURN {
        let o2 = orientation_2(p1, p2, p4);
        if o2 == COLLINEAR {
            S2S2_inter_info::id(i4)
        } else if o2 == RIGHT_TURN {
            S2S2_inter_info::b(true)
        } else {
            S2S2_inter_info::b(false)
        }
    } else if o == RIGHT_TURN {
        let o2 = orientation_2(p1, p2, p4);
        if o2 == COLLINEAR {
            S2S2_inter_info::id(i4)
        } else if o2 == RIGHT_TURN {
            S2S2_inter_info::b(false)
        } else {
            S2S2_inter_info::b(true)
        }
    } else {
        if extra_test && collinear(p3, p4, p2) {
            return S2S2_inter_info::ids(i3, i4);
        }
        S2S2_inter_info::id(i3)
    }
}

/// Segment_2_Segment_2.h:194-300, `do_intersect_with_info(seg1, seg2, k, extra_test)`; a segment is
/// its two points.
pub fn do_intersect_with_info(seg1: &[Point_2; 2], seg2: &[Point_2; 2], extra_test: bool) -> S2S2_inter_info {
    let seg1_is_left_to_right = less_xy(&seg1[0], &seg1[1]);
    let seg2_is_left_to_right = less_xy(&seg2[0], &seg2[1]);
    let a1_id = if seg1_is_left_to_right { 0 } else { 1 };
    let a2_id = if seg1_is_left_to_right { 1 } else { 0 };
    let b1_id = if seg2_is_left_to_right { 0 } else { 1 };
    let b2_id = if seg2_is_left_to_right { 1 } else { 0 };
    let a1 = &seg1[a1_id as usize];
    let a2 = &seg1[a2_id as usize];
    let b1 = &seg2[b1_id as usize];
    let b2 = &seg2[b2_id as usize];
    // first try to filter using the bbox of the segments
    if less_xy(a2, b1) || less_xy(b2, a1) {
        return S2S2_inter_info::b(false);
    }
    let c = compare_xy_2(a1, b1);
    if c == SMALLER {
        let c2 = compare_xy_2(a2, b1);
        if c2 == SMALLER {
            return S2S2_inter_info::b(false);
        }
        if c2 == EQUAL {
            return S2S2_inter_info::id(a2_id);
        }
        let c3 = compare_xy_2(a2, b2);
        if c3 == SMALLER {
            return seg_seg_do_intersect_crossing(a1, a2, b1, b2, a1_id, a2_id, b1_id + 2, b2_id + 2, extra_test);
        }
        if c3 == EQUAL {
            // A1 < B1 < B2 = A1
            if extra_test && collinear(a1, a2, b1) {
                return S2S2_inter_info::ids(b1_id + 2, b2_id + 2);
            }
            return S2S2_inter_info::id(a2_id);
        }
        return seg_seg_do_intersect_contained(a1, a2, b1, b2, a1_id, a2_id, b1_id + 2, b2_id + 2, extra_test);
    }
    if c == EQUAL {
        if extra_test {
            let c2 = compare_xy_2(a2, b2);
            if c2 == SMALLER {
                // A1 = B1 < A2 < B2
                if collinear(a1, a2, b2) {
                    return S2S2_inter_info::ids(a1_id, a2_id);
                }
            } else if c2 == EQUAL {
                // A1 = B1 < A2 = B2
                return S2S2_inter_info::ids(a1_id, a2_id);
            } else {
                // A1 = B1 < B2 < A2
                if collinear(a1, a2, b2) {
                    return S2S2_inter_info::ids(b1_id + 2, b2_id + 2);
                }
            }
        }
        return S2S2_inter_info::id(a1_id);
    }
    debug_assert!(c == LARGER);
    let c2 = compare_xy_2(b2, a1);
    if c2 == SMALLER {
        return S2S2_inter_info::b(false);
    }
    if c2 == EQUAL {
        return S2S2_inter_info::id(a1_id);
    }
    let c3 = compare_xy_2(b2, a2);
    if c3 == SMALLER {
        return seg_seg_do_intersect_crossing(b1, b2, a1, a2, b1_id + 2, b2_id + 2, a1_id, a2_id, extra_test);
    }
    if c3 == EQUAL {
        // B1 < A1 < A2 = B2
        if extra_test && collinear(b1, a1, b2) {
            return S2S2_inter_info::ids(a1_id, a2_id);
        }
        return S2S2_inter_info::id(a2_id);
    }
    seg_seg_do_intersect_contained(b1, b2, a1, a2, b1_id + 2, b2_id + 2, a1_id, a2_id, extra_test)
}

/// What `intersection(seg1, seg2)` returns (Segment_2_Segment_2.h:405-424)
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Segment_2_Segment_2_result {
    None,
    Point(Point_2),
    Segment(Point_2, Point_2),
}

/// Segment_2_Segment_2.h:328-381 (`Segment_2_Segment_2_pair::intersection_type()`) and 405-424
/// (`intersection(seg1, seg2)`). The interior point: `alpha = (lx*s2_dy - ly*s2_dx) /
/// (s1_dx*s2_dy - s1_dy*s2_dx)` (each side's first product fused) and
/// `construct_barycenter_2(p0, alpha, p1)` = kernel_ftC2.h `barycenterC2`: `w2 = 1 - w1`,
/// `x = w1*p1x + w2*p2x` (the first product fused).
pub fn intersection(seg1: &[Point_2; 2], seg2: &[Point_2; 2]) -> Segment_2_Segment_2_result {
    let inter_info = do_intersect_with_info(seg1, seg2, true);
    if !inter_info.inter {
        return Segment_2_Segment_2_result::None;
    }
    let point_of = |id: i32| -> Point_2 {
        if id > 1 {
            seg2[(id - 2) as usize]
        } else {
            seg1[id as usize]
        }
    };
    // check if intersection is a segment
    if inter_info.dim {
        return Segment_2_Segment_2_result::Segment(point_of(inter_info.pt_ids[0]), point_of(inter_info.pt_ids[1]));
    }
    // check if intersection is an input endpoint
    if inter_info.pt_ids[0] >= 0 {
        return Segment_2_Segment_2_result::Point(point_of(inter_info.pt_ids[0]));
    }
    // segments intersect in their interiors
    let s1_dx = seg1[0].x - seg1[1].x;
    let s1_dy = seg1[0].y - seg1[1].y;
    let s2_dx = seg2[1].x - seg2[0].x;
    let s2_dy = seg2[1].y - seg2[0].y;
    let lx = seg2[1].x - seg1[1].x;
    let ly = seg2[1].y - seg1[1].y;
    let alpha = lx.mul_add(s2_dy, -(ly * s2_dx)) / s1_dx.mul_add(s2_dy, -(s1_dy * s2_dx));
    let w2 = 1.0 - alpha;
    let x = alpha.mul_add(seg1[0].x, w2 * seg1[1].x);
    let y = alpha.mul_add(seg1[0].y, w2 * seg1[1].y);
    Segment_2_Segment_2_result::Point(Point_2::new(x, y))
}
