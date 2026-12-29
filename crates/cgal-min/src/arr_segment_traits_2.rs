//! `CGAL::Arr_segment_traits_2<Epeck>` (Arr_segment_traits_2.h, CGAL 5.4): the segment with its
//! cached supporting line (`_Segment_cached_2`, `Arr_segment_2`) and the traits functors the
//! surface sweep calls (VoronoiUtilsCgal.cpp 149: `Arr_segment_traits_2<Epeck>::Curve_2`).
//!
//! The bounding-box test in `Intersect_2` (683-690) compares the boxes of the points' interval
//! approximations; those contain the exact boxes, and `do_intersect` (exact) decides whenever they
//! overlap, so comparing the exact boxes returns the same.

use crate::exact_predicates_exact_constructions_kernel as k;
use crate::exact_predicates_exact_constructions_kernel::{Line_2, Line_2_Line_2_result, Point_2};
use crate::gmpq::Gmpq;
use crate::r#enum::{Comparison_result, COLLINEAR, EQUAL, LARGER, LEFT_TURN, RIGHT_TURN, SMALLER};
use std::cell::OnceCell;

/// `Arr_segment_traits_2::Multiplicity`.
pub type Multiplicity = u32;

/// `Arr_segment_2<Epeck>` = `_Segment_cached_2` (Arr_segment_traits_2.h 78-160).
#[derive(Debug, Clone)]
pub struct Arr_segment_2 {
    /// `m_l`, `m_is_vert`, `m_is_computed` (mutable; computed on first use, 1289-1299).
    line: OnceCell<(Line_2, bool)>,
    /// `m_ps`
    ps: Point_2,
    /// `m_pt`
    pt: Point_2,
    /// `m_is_directed_right`
    is_directed_right: bool,
    /// `m_is_degen`
    is_degen: bool,
}

impl Arr_segment_2 {
    /// Arr_segment_traits_2.h 1201-1214, `_Segment_cached_2(const Point_2& source, const Point_2& target)`.
    /// The precondition `! m_is_degen` is compiled out in the pin's build (NDEBUG).
    pub fn new(source: Point_2, target: Point_2) -> Arr_segment_2 {
        let res = k::compare_xy_2(&source, &target);
        Arr_segment_2 { line: OnceCell::new(), ps: source, pt: target, is_directed_right: res == SMALLER, is_degen: res == EQUAL }
    }

    /// Arr_segment_traits_2.h 1217-1241, `_Segment_cached_2(const Line_2& line, const Point_2& source, const Point_2& target)`.
    pub fn from_line(line: Line_2, source: Point_2, target: Point_2) -> Arr_segment_2 {
        let is_vert = k::is_vertical_2(&line);
        let cell = OnceCell::new();
        let _ = cell.set((line, is_vert));
        let res = k::compare_xy_2(&source, &target);
        Arr_segment_2 { line: cell, ps: source, pt: target, is_directed_right: res == SMALLER, is_degen: res == EQUAL }
    }

    fn computed(&self) -> &(Line_2, bool) {
        // 1289-1299: m_l = construct_line_2(m_ps, m_pt); m_is_vert = is_vertical_2(m_l);
        self.line.get_or_init(|| {
            let l = k::construct_line_2(&self.ps, &self.pt);
            let v = k::is_vertical_2(&l);
            (l, v)
        })
    }

    /// Arr_segment_traits_2.h 1288-1299, `line()`.
    pub fn line(&self) -> &Line_2 {
        &self.computed().0
    }

    /// Arr_segment_traits_2.h 1302-1307, `is_vertical()`.
    pub fn is_vertical(&self) -> bool {
        self.computed().1
    }

    /// `is_degenerate()`.
    pub fn is_degenerate(&self) -> bool {
        self.is_degen
    }

    /// `is_directed_right()`.
    pub fn is_directed_right(&self) -> bool {
        self.is_directed_right
    }

    /// `source()`.
    pub fn source(&self) -> &Point_2 {
        &self.ps
    }

    /// `target()`.
    pub fn target(&self) -> &Point_2 {
        &self.pt
    }

    /// Arr_segment_traits_2.h 1334-1338, `left()`.
    pub fn left(&self) -> &Point_2 {
        if self.is_directed_right {
            &self.ps
        } else {
            &self.pt
        }
    }

    /// Arr_segment_traits_2.h 1340-1344, `right()`.
    pub fn right(&self) -> &Point_2 {
        if self.is_directed_right {
            &self.pt
        } else {
            &self.ps
        }
    }

    /// Arr_segment_traits_2.h 1347-1358, `set_left(p)` (preconditions compiled out).
    pub fn set_left(&mut self, p: Point_2) {
        if self.is_directed_right {
            self.ps = p;
        } else {
            self.pt = p;
        }
    }

    /// Arr_segment_traits_2.h 1361-1372, `set_right(p)`.
    pub fn set_right(&mut self, p: Point_2) {
        if self.is_directed_right {
            self.pt = p;
        } else {
            self.ps = p;
        }
    }
}

/// `Arr_segment_traits_2::X_monotone_curve_2`.
pub type X_monotone_curve_2 = Arr_segment_2;
/// `Arr_segment_traits_2::Curve_2`.
pub type Curve_2 = Arr_segment_2;

/// One object of `Intersect_2`'s output: `std::pair<Point_2, Multiplicity>` or an overlapping
/// `X_monotone_curve_2`.
#[derive(Debug, Clone)]
pub enum Intersection_result {
    Point(Point_2, Multiplicity),
    Curve(X_monotone_curve_2),
}

/// `Arr_segment_traits_2<Epeck>` (stateless).
#[derive(Debug, Clone, Copy, Default)]
pub struct Arr_segment_traits_2;

impl Arr_segment_traits_2 {
    /// Compare_xy_2 (271-292): `kernel.compare_xy_2_object()(p1, p2)`.
    pub fn compare_xy_2(&self, p1: &Point_2, p2: &Point_2) -> Comparison_result {
        k::compare_xy_2(p1, p2)
    }

    /// Construct_min_vertex_2 (303-313).
    pub fn construct_min_vertex_2<'a>(&self, cv: &'a X_monotone_curve_2) -> &'a Point_2 {
        cv.left()
    }

    /// Construct_max_vertex_2 (316-326).
    pub fn construct_max_vertex_2<'a>(&self, cv: &'a X_monotone_curve_2) -> &'a Point_2 {
        cv.right()
    }

    /// Is_vertical_2 (331-338).
    pub fn is_vertical_2(&self, cv: &X_monotone_curve_2) -> bool {
        cv.is_vertical()
    }

    /// Compare_y_at_x_2 (344-380).
    pub fn compare_y_at_x_2(&self, p: &Point_2, cv: &X_monotone_curve_2) -> Comparison_result {
        if !cv.is_vertical() {
            // Compare p with the segment supporting line.
            return k::orientation_2(cv.left(), cv.right(), p);
        }

        // Compare with the vertical segment endpoints.
        let res1 = k::compare_y_2(p, cv.left());
        let res2 = k::compare_y_2(p, cv.right());
        if res1 == res2 {
            res1
        } else {
            EQUAL
        }
    }

    /// Compare_y_at_x_left_2 (395-431): `compare_slope(cv2.line(), cv1.line())`.
    pub fn compare_y_at_x_left_2(&self, cv1: &X_monotone_curve_2, cv2: &X_monotone_curve_2, _p: &Point_2) -> Comparison_result {
        k::compare_slope_2(cv2.line(), cv1.line())
    }

    /// Compare_y_at_x_right_2 (447-485): `compare_slope(cv1.line(), cv2.line())`.
    pub fn compare_y_at_x_right_2(&self, cv1: &X_monotone_curve_2, cv2: &X_monotone_curve_2, _p: &Point_2) -> Comparison_result {
        k::compare_slope_2(cv1.line(), cv2.line())
    }

    /// Equal_2 on curves (499-525).
    pub fn equal_2_curves(&self, cv1: &X_monotone_curve_2, cv2: &X_monotone_curve_2) -> bool {
        k::equal_2(cv1.left(), cv2.left()) && k::equal_2(cv1.right(), cv2.right())
    }

    /// Equal_2 on points (527-534).
    pub fn equal_2(&self, p1: &Point_2, p2: &Point_2) -> bool {
        k::equal_2(p1, p2)
    }

    /// Make_x_monotone_2 (550-570): a segment is x-monotone; it is output as it is.
    pub fn make_x_monotone_2(&self, cv: &Curve_2, oi: &mut Vec<X_monotone_curve_2>) {
        oi.push(cv.clone());
    }

    /// Split_2 (579-617).
    pub fn split_2(&self, cv: &X_monotone_curve_2, p: &Point_2) -> (X_monotone_curve_2, X_monotone_curve_2) {
        // Do the split.
        let mut c1 = cv.clone();
        c1.set_right(p.clone());

        let mut c2 = cv.clone();
        c2.set_left(p.clone());
        (c1, c2)
    }

    /// Intersect_2::do_intersect (636-676).
    fn do_intersect(&self, a1: &Point_2, a2: &Point_2, b1: &Point_2, b2: &Point_2) -> bool {
        match k::compare_xy_2(a1, b1) {
            SMALLER => match k::compare_xy_2(a2, b1) {
                SMALLER => false,
                EQUAL => true,
                // LARGER
                _ => match k::compare_xy_2(a2, b2) {
                    SMALLER => seg_seg_do_intersect_crossing(a1, a2, b1, b2),
                    EQUAL => true,
                    // LARGER
                    _ => seg_seg_do_intersect_contained(a1, a2, b1, b2),
                },
            },
            EQUAL => true,
            // LARGER
            _ => match k::compare_xy_2(b2, a1) {
                SMALLER => false,
                EQUAL => true,
                // LARGER
                _ => match k::compare_xy_2(b2, a2) {
                    SMALLER => seg_seg_do_intersect_crossing(b1, b2, a1, a2),
                    EQUAL => true,
                    // LARGER
                    _ => seg_seg_do_intersect_contained(b1, b2, a1, a2),
                },
            },
        }
    }

    /// Intersect_2::do_bboxes_overlap (683-690), on the exact boxes (see the module comment).
    fn do_bboxes_overlap(&self, cv1: &X_monotone_curve_2, cv2: &X_monotone_curve_2) -> bool {
        fn bbox(cv: &X_monotone_curve_2) -> (Gmpq, Gmpq, Gmpq, Gmpq) {
            let (s, t) = (cv.source(), cv.target());
            let (xmin, xmax) = if Gmpq::compare(s.x(), t.x()) == LARGER { (t.x(), s.x()) } else { (s.x(), t.x()) };
            let (ymin, ymax) = if Gmpq::compare(s.y(), t.y()) == LARGER { (t.y(), s.y()) } else { (s.y(), t.y()) };
            (xmin.clone(), xmax.clone(), ymin.clone(), ymax.clone())
        }
        let b1 = bbox(cv1);
        let b2 = bbox(cv2);
        // Bbox_2.h do_overlap: xmax1 >= xmin2 && xmax2 >= xmin1 && (same in y)
        Gmpq::compare(&b1.1, &b2.0) != SMALLER
            && Gmpq::compare(&b2.1, &b1.0) != SMALLER
            && Gmpq::compare(&b1.3, &b2.2) != SMALLER
            && Gmpq::compare(&b2.3, &b1.2) != SMALLER
    }

    /// Intersect_2::operator() (703-760).
    pub fn intersect_2(&self, cv1: &X_monotone_curve_2, cv2: &X_monotone_curve_2, oi: &mut Vec<Intersection_result>) {
        // Early ending with false if the bounding boxes do not overlap.
        if !self.do_bboxes_overlap(cv1, cv2) {
            return;
        }

        // Early ending with false if the segments do not intersect.
        if !self.do_intersect(cv1.left(), cv1.right(), cv2.left(), cv2.right()) {
            return;
        }

        // The supporting line are intersecting.
        let res = k::intersect_2_line_line(cv1.line(), cv2.line());
        // CGAL_assertion(bool(res)): the segments intersect, so the lines do.
        let res = match res {
            Some(r) => r,
            None => return,
        };
        if let Line_2_Line_2_result::Point(ip) = res {
            oi.push(Intersection_result::Point(ip, 1));
            return;
        }

        // In this case, the two supporting lines overlap.
        // The overlapping segment is therefore [p_l,p_r], where p_l is the
        // rightmost of the two left endpoints and p_r is the leftmost of the
        // two right endpoints.
        let p_l = if k::compare_xy_2(cv1.left(), cv2.left()) == SMALLER { cv2.left() } else { cv1.left() };
        let p_r = if k::compare_xy_2(cv1.right(), cv2.right()) == SMALLER { cv1.right() } else { cv2.right() };

        // Check if the overlapping segment is actually a single point.
        let cmp_res = k::compare_xy_2(p_l, p_r);
        if cmp_res == EQUAL {
            oi.push(Intersection_result::Point(p_r.clone(), 0));
            return;
        }

        // Output the overlapping segment.
        if cv1.is_directed_right() == cv2.is_directed_right() {
            if cv1.is_directed_right() {
                oi.push(Intersection_result::Curve(Arr_segment_2::from_line(cv1.line().clone(), p_l.clone(), p_r.clone())));
                return;
            }
            oi.push(Intersection_result::Curve(Arr_segment_2::from_line(cv1.line().clone(), p_r.clone(), p_l.clone())));
            return;
        }
        oi.push(Intersection_result::Curve(Arr_segment_2::from_line(cv1.line().clone(), p_l.clone(), p_r.clone())));
    }
}

/// Intersections_2/Segment_2_Segment_2.h 76-122 / 125-131, `seg_seg_do_intersect_crossing(p1, p2, p3, p4, k)`:
/// the `.inter` of the info form (an id means an intersection).
pub fn seg_seg_do_intersect_crossing(p1: &Point_2, p2: &Point_2, p3: &Point_2, p4: &Point_2) -> bool {
    match k::orientation_2(p1, p2, p3) {
        LEFT_TURN => match k::orientation_2(p3, p4, p2) {
            COLLINEAR => true,
            RIGHT_TURN => false,
            _ => true,
        },
        RIGHT_TURN => match k::orientation_2(p3, p4, p2) {
            COLLINEAR => true,
            RIGHT_TURN => true,
            _ => false,
        },
        // COLLINEAR
        _ => true,
    }
}

/// Intersections_2/Segment_2_Segment_2.h 137-183 / 186-192, `seg_seg_do_intersect_contained(p1, p2, p3, p4, k)`.
pub fn seg_seg_do_intersect_contained(p1: &Point_2, p2: &Point_2, p3: &Point_2, p4: &Point_2) -> bool {
    match k::orientation_2(p1, p2, p3) {
        LEFT_TURN => match k::orientation_2(p1, p2, p4) {
            COLLINEAR => true,
            RIGHT_TURN => true,
            _ => false,
        },
        RIGHT_TURN => match k::orientation_2(p1, p2, p4) {
            COLLINEAR => true,
            RIGHT_TURN => false,
            _ => true,
        },
        // COLLINEAR
        _ => true,
    }
}
